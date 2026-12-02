/*
 * kb-esb half (peripheral) state machine. See include/kb_esb/core.h.
 *
 * Link policy: the half transmits whenever it has a new key state or event,
 * and otherwise once per keep-alive. A missed acknowledgement is retried
 * after a random gap; the first retry is staggered by peripheral id and the
 * later ones spread wider, so two halves that collided once do not keep
 * colliding.
 *
 * Where to retry: the dongle stays on its channel while both halves are
 * heard, and when it moves it moves one step along the list. Most misses are
 * noise or a collision, so the half keeps to its home channel (where it was
 * last acknowledged), with every third attempt one step ahead in case the
 * dongle just moved. Only after `NEAR_ATTEMPTS` misses does it sweep the
 * whole list, `retries_per_channel` attempts per channel. After
 * `burst_sweeps` sweeps without an answer the dongle is considered gone, and
 * the half waits (doubling up to backoff_max_ms) before the next burst,
 * unless a new key press asks for one sooner.
 */
#include <errno.h>
#include <string.h>

#include <kb_esb/core.h>

#define NEAR_ATTEMPTS 12

/* After a key change, this many failed bursts are retried after only
 * backoff_min_ms instead of the growing backoff (up to 1 s, 5 s while idle),
 * so a key pressed while the link is flaky, or right after a long idle,
 * is not held back for seconds. Bounded so a half whose dongle is really
 * gone does not keep its radio busy. */
#define QUICK_BURSTS 10

void kb_esb_periph_init(struct kb_esb_periph *p, const struct kb_esb_periph_cfg *cfg,
                        uint32_t seed) {
    memset(p, 0, sizeof(*p));
    p->cfg = *cfg;
    if (p->cfg.n_channels == 0) {
        p->cfg.n_channels = 1;
    }
    if (p->cfg.retries_per_channel == 0) {
        p->cfg.retries_per_channel = 1;
    }
    if (p->cfg.burst_sweeps == 0) {
        p->cfg.burst_sweeps = 1;
    }
    if (p->cfg.retry_max_us < p->cfg.retry_min_us) {
        p->cfg.retry_max_us = p->cfg.retry_min_us;
    }
    p->rng = kb_esb_mix(seed) ? kb_esb_mix(seed) : 1;
    do {
        p->session = (uint8_t)kb_esb_rand(&p->rng);
    } while (p->session == 0);
    p->next_evt_seq = 1;
    p->backoff_ms = p->cfg.backoff_min_ms;
}

bool kb_esb_periph_set_key(struct kb_esb_periph *p, unsigned pos, bool pressed,
                           uint32_t now_us) {
    if (pos >= KB_ESB_MAX_POSITIONS || kb_esb_key_get(p->keys, pos) == pressed) {
        return false;
    }

    kb_esb_key_set(p->keys, pos, pressed);
    p->keys_t = now_us;
    p->quick_bursts = 0;

    if (p->snap_count < KB_ESB_SNAPSHOT_QUEUE) {
        uint8_t tail = (uint8_t)((p->snap_head + p->snap_count) % KB_ESB_SNAPSHOT_QUEUE);
        memcpy(p->snaps[tail], p->keys, KB_ESB_KEY_BYTES);
        p->snap_t[tail] = now_us;
        p->snap_count++;
    } else {
        /* Full: fold this change into the newest queued snapshot. If that one
         * is also the one in flight, the dongle still gets the final state on
         * the packet after it. */
        uint8_t tail = (uint8_t)((p->snap_head + p->snap_count - 1) % KB_ESB_SNAPSHOT_QUEUE);
        memcpy(p->snaps[tail], p->keys, KB_ESB_KEY_BYTES);
        p->snap_t[tail] = now_us;
        p->stats.snapshot_overflows++;
    }
    return true;
}

int kb_esb_periph_push_event(struct kb_esb_periph *p, uint8_t type, const void *body,
                             uint8_t len) {
    if (len > KB_ESB_EVT_MAX) {
        return -EINVAL;
    }
    if (p->evt_count >= KB_ESB_EVENT_QUEUE) {
        p->stats.event_drops++;
        return -ENOSPC;
    }

    struct kb_esb_queued_evt *e =
        &p->evts[(p->evt_head + p->evt_count) % KB_ESB_EVENT_QUEUE];
    e->type = type;
    e->len = len;
    e->seq = p->next_evt_seq++;
    memcpy(e->body, body, len);
    p->evt_count++;
    return 0;
}

void kb_esb_periph_set_idle(struct kb_esb_periph *p, bool idle) { p->idle = idle; }

bool kb_esb_periph_has_pending(const struct kb_esb_periph *p) {
    return p->snap_count > 0 || p->evt_count > 0 || p->more;
}

int kb_esb_periph_build(struct kb_esb_periph *p, uint8_t *buf, size_t cap, uint32_t now_us) {
    struct kb_esb_uplink ul = {
        .flags = p->idle ? KB_ESB_UL_IDLE : 0,
        .session = p->session,
        .cs_echo = p->cs,
        .cmd_ack = p->cmd_last,
    };

    p->inflight_snap = p->snap_count > 0;
    memcpy(ul.keys, p->inflight_snap ? p->snaps[p->snap_head] : p->keys, KB_ESB_KEY_BYTES);
    if (p->snap_count > 1) {
        ul.flags |= KB_ESB_UL_MORE;
    }
    /* Measured at every attempt, so a retransmission still says how old
     * the state is now. */
    uint32_t age = (now_us - (p->inflight_snap ? p->snap_t[p->snap_head] : p->keys_t)) /
                   KB_ESB_AGE_UNIT_US;
    if ((int32_t)(now_us - (p->inflight_snap ? p->snap_t[p->snap_head] : p->keys_t)) < 0) {
        age = 0;
    }
    ul.age = (uint16_t)(age > KB_ESB_AGE_MAX ? KB_ESB_AGE_MAX : age);

    p->inflight_evt = p->evt_count > 0;
    if (p->inflight_evt) {
        const struct kb_esb_queued_evt *e = &p->evts[p->evt_head];
        ul.flags |= KB_ESB_UL_EVT;
        ul.evt_seq = e->seq;
        ul.evt_type = e->type;
        ul.evt_len = e->len;
        memcpy(ul.evt, e->body, e->len);
    }

    return kb_esb_uplink_encode(&ul, buf, cap);
}

/* Keep-alive interval with +-12.5% jitter. Without it, two halves that once
 * collided and then succeeded back to back keep the same phase, and collide
 * again on every keep-alive. */
static uint32_t keepalive_ms(struct kb_esb_periph *p) {
    uint32_t ka = p->idle ? p->cfg.idle_keepalive_ms : p->cfg.keepalive_ms;
    uint32_t jitter = ka / 4;
    return jitter ? ka - jitter / 2 + kb_esb_rand(&p->rng) % (jitter + 1) : ka;
}

struct kb_esb_next kb_esb_periph_idle_next(struct kb_esb_periph *p) {
    if (kb_esb_periph_has_pending(p)) {
        return (struct kb_esb_next){KB_ESB_NEXT_NOW, 0};
    }
    if (!p->connected) {
        return (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, p->backoff_ms};
    }
    return (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, keepalive_ms(p)};
}

static void handle_downlink(struct kb_esb_periph *p, const uint8_t *ack, size_t ack_len,
                            kb_esb_cmd_cb cmd_cb, void *ctx) {
    struct kb_esb_downlink dl;

    p->more = false;
    if (ack == NULL || kb_esb_downlink_decode(ack, ack_len, &dl) < 0) {
        return;
    }

    if (dl.session != p->cs) {
        /* New dongle session (first contact or the dongle rebooted): its
         * command numbering starts over. */
        p->cs = dl.session;
        p->cmd_last = 0;
    }

    if ((dl.flags & KB_ESB_DL_CMD) && dl.cmd_seq != 0 && dl.cmd_seq != p->cmd_last) {
        p->cmd_last = dl.cmd_seq;
        /* Report the ack on the next packet even if there is nothing else. */
        p->more = true;
        if (cmd_cb) {
            cmd_cb(ctx, dl.cmd_type, dl.cmd, dl.cmd_len);
        }
    }

    if (dl.flags & KB_ESB_DL_MORE) {
        p->more = true;
    }

    /* The dongle announces a move before it makes it. Stay put (it may
     * still be waiting to tell the other half) but make the announced
     * channel the first place to look after a miss. */
    p->hop_pending = (dl.flags & KB_ESB_DL_HOP) && KB_ESB_DL_HOP_TO(dl.flags) < p->cfg.n_channels;
    if (p->hop_pending) {
        p->hop_to = KB_ESB_DL_HOP_TO(dl.flags);
    }
}

struct kb_esb_next kb_esb_periph_result(struct kb_esb_periph *p, bool acked, const uint8_t *ack,
                                        size_t ack_len, kb_esb_cmd_cb cmd_cb, void *ctx) {
    p->stats.attempts++;

    if (acked) {
        p->stats.acked++;
        if (p->inflight_snap && p->snap_count > 0) {
            p->snap_head = (uint8_t)((p->snap_head + 1) % KB_ESB_SNAPSHOT_QUEUE);
            p->snap_count--;
        }
        if (p->inflight_evt && p->evt_count > 0) {
            p->evt_head = (uint8_t)((p->evt_head + 1) % KB_ESB_EVENT_QUEUE);
            p->evt_count--;
        }
        p->inflight_snap = p->inflight_evt = false;
        p->connected = true;
        p->home = p->ch_idx;
        p->burst_fails = 0;
        p->backoff_ms = p->cfg.backoff_min_ms;
        p->quick_bursts = 0;

        handle_downlink(p, ack, ack_len, cmd_cb, ctx);
        return kb_esb_periph_idle_next(p);
    }

    p->inflight_snap = p->inflight_evt = false;

    uint32_t k = ++p->burst_fails;
    uint32_t sweep = (uint32_t)p->cfg.retries_per_channel * p->cfg.n_channels;
    uint32_t burst_limit = NEAR_ATTEMPTS + sweep * p->cfg.burst_sweeps;

    if (k < burst_limit) {
        uint8_t ch;
        if (p->hop_pending && k < NEAR_ATTEMPTS && k % 2 == 1) {
            ch = p->hop_to;
        } else if (k < NEAR_ATTEMPTS) {
            ch = (uint8_t)((p->home + (k % 4 == 3 ? 1 : 0)) % p->cfg.n_channels);
        } else {
            uint32_t offset = (k - NEAR_ATTEMPTS) / p->cfg.retries_per_channel;
            ch = (uint8_t)((p->home + offset) % p->cfg.n_channels);
        }
        if (ch != p->ch_idx) {
            p->stats.hops++;
        }
        p->ch_idx = ch;

        uint32_t span = (uint32_t)p->cfg.retry_max_us - p->cfg.retry_min_us + 1;
        uint32_t gap;
        if (k == 1) {
            /* First retry: staggered by peripheral id. A miss right after
             * the other half started is most likely a collision with it,
             * and with both retrying over the same range they collide again
             * about half the time; staggered, they rarely do. */
            gap = p->cfg.slot * span + kb_esb_rand(&p->rng) % (span / 2 + 1);
        } else {
            gap = kb_esb_rand(&p->rng) % (2 * span);
        }
        return (struct kb_esb_next){KB_ESB_NEXT_AFTER_US, p->cfg.retry_min_us + gap};
    }

    /* A whole burst went unanswered: the dongle is unplugged, out of range,
     * or on a channel we cannot hear. Back off. */
    p->burst_fails = 0;
    p->connected = false;
    p->ch_idx = p->home;
    if (p->snap_count > 0 && p->quick_bursts < QUICK_BURSTS) {
        p->quick_bursts++;
        return (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, p->cfg.backoff_min_ms};
    }
    uint32_t wait = p->backoff_ms;
    uint32_t max = p->idle ? 5u * p->cfg.backoff_max_ms : p->cfg.backoff_max_ms;
    p->backoff_ms = (uint16_t)(p->backoff_ms * 2u > max ? max : p->backoff_ms * 2u);
    if (p->backoff_ms == 0) {
        p->backoff_ms = 1;
    }
    return (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, wait};
}
