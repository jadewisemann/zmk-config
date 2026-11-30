/*
 * kb-esb dongle (central) state machine. See include/kb_esb/core.h.
 */
#include <errno.h>
#include <string.h>

#include <kb_esb/core.h>

void kb_esb_central_init(struct kb_esb_central *c, const struct kb_esb_central_cfg *cfg,
                         const struct kb_esb_central_ops *ops, uint8_t session, uint32_t now) {
    memset(c, 0, sizeof(*c));
    c->cfg = *cfg;
    if (c->cfg.n_sources > KB_ESB_MAX_SOURCES) {
        c->cfg.n_sources = KB_ESB_MAX_SOURCES;
    }
    if (c->cfg.n_channels == 0) {
        c->cfg.n_channels = 1;
    }
    c->ops = *ops;
    c->session = session ? session : 1;
    c->ch_since = now;
    for (int i = 0; i < KB_ESB_MAX_SOURCES; i++) {
        c->src[i].next_cmd_seq = 1;
    }
}

uint8_t kb_esb_central_connected_mask(const struct kb_esb_central *c) {
    uint8_t mask = 0;
    for (int i = 0; i < c->cfg.n_sources; i++) {
        if (c->src[i].connected) {
            mask |= KB_ESB_BIT(i);
        }
    }
    return mask;
}

/* Raise the difference between what the dongle believes and `keys`:
 * releases first, then presses, each in position order. */
static void apply_keys(struct kb_esb_central *c, uint8_t src, const uint8_t *keys) {
    struct kb_esb_central_src *s = &c->src[src];

    for (int pass = 0; pass < 2; pass++) {
        bool want = pass == 1;
        for (unsigned i = 0; i < KB_ESB_KEY_BYTES; i++) {
            uint8_t changed = s->keys[i] ^ keys[i];
            while (changed) {
                unsigned bit = (unsigned)__builtin_ctz(changed);
                changed &= (uint8_t)(changed - 1);
                bool pressed = (keys[i] >> bit) & 1u;
                if (pressed != want) {
                    continue;
                }
                kb_esb_key_set(s->keys, i * 8 + bit, pressed);
                if (c->ops.key) {
                    c->ops.key(c->ops.ctx, src, (uint8_t)(i * 8 + bit), pressed);
                }
            }
        }
    }
}

static int enqueue(struct kb_esb_central_src *s, uint8_t type, const void *body, uint8_t len) {
    if (s->cmd_count >= KB_ESB_CMD_QUEUE) {
        return -ENOSPC;
    }
    struct kb_esb_queued_cmd *q = &s->cmds[(s->cmd_head + s->cmd_count) % KB_ESB_CMD_QUEUE];
    q->type = type;
    q->len = len;
    q->seq = s->next_cmd_seq;
    memcpy(q->body, body, len);
    s->cmd_count++;
    /* Never 0: the half reports 0 when it has executed nothing yet. */
    s->next_cmd_seq = (uint8_t)(s->next_cmd_seq + 1) ? (uint8_t)(s->next_cmd_seq + 1) : 1;
    return 0;
}

static void connect_src(struct kb_esb_central *c, uint8_t src) {
    struct kb_esb_central_src *s = &c->src[src];

    s->connected = true;
    for (int i = 0; i < KB_ESB_STICKY_SLOTS; i++) {
        if (s->sticky[i].valid) {
            (void)enqueue(s, s->sticky[i].type, s->sticky[i].body, s->sticky[i].len);
        }
    }
    if (c->ops.status) {
        c->ops.status(c->ops.ctx, src, true);
    }
}

static void disconnect_src(struct kb_esb_central *c, uint8_t src) {
    struct kb_esb_central_src *s = &c->src[src];
    static const uint8_t none[KB_ESB_KEY_BYTES];

    /* Release everything the half was holding: a key that was down when the
     * link dropped must not stay down. The half's next packet presses again
     * whatever is still held. */
    apply_keys(c, src, none);
    s->connected = false;
    s->cmd_head = s->cmd_count = 0;
    if (c->ops.status) {
        c->ops.status(c->ops.ctx, src, false);
    }
}

int kb_esb_central_on_uplink(struct kb_esb_central *c, uint8_t src, const uint8_t *buf,
                             size_t len, uint32_t now) {
    struct kb_esb_uplink ul;

    if (src >= c->cfg.n_sources || kb_esb_uplink_decode(buf, len, &ul) < 0) {
        c->stats.rx_invalid++;
        return -EINVAL;
    }
    c->stats.rx_packets++;

    struct kb_esb_central_src *s = &c->src[src];

    if (ul.session != s->session) {
        /* First contact, or the half rebooted: its event numbering restarts.
         * The key state needs no reset, the bitmap below is authoritative. */
        s->session = ul.session;
        s->evt_seen = false;
    }

    s->last_rx = now;
    s->idle = ul.flags & KB_ESB_UL_IDLE;

    if (!s->connected) {
        connect_src(c, src);
    }
    if (c->hop_announced) {
        c->hop_told |= KB_ESB_BIT(src);
    }

    if (ul.cs_echo == c->session && s->cmd_count > 0 && s->cmds[s->cmd_head].seq == ul.cmd_ack) {
        s->cmd_head = (uint8_t)((s->cmd_head + 1) % KB_ESB_CMD_QUEUE);
        s->cmd_count--;
    }

    apply_keys(c, src, ul.keys);

    if (ul.flags & KB_ESB_UL_EVT) {
        if (s->evt_seen && ul.evt_seq == s->evt_last) {
            c->stats.dup_events++;
        } else {
            s->evt_seen = true;
            s->evt_last = ul.evt_seq;
            if (c->ops.event) {
                c->ops.event(c->ops.ctx, src, ul.evt_type, ul.evt, ul.evt_len);
            }
        }
    }
    return 0;
}

int kb_esb_central_build_ack(const struct kb_esb_central *c, uint8_t src, uint8_t *buf,
                             size_t cap) {
    struct kb_esb_downlink dl = {.session = c->session};

    if (c->hop_announced) {
        uint8_t to = (uint8_t)((c->ch_idx + 1) % c->cfg.n_channels);
        dl.flags |= KB_ESB_DL_HOP | (uint8_t)(to << KB_ESB_DL_HOP_SHIFT);
    }

    if (src < c->cfg.n_sources) {
        const struct kb_esb_central_src *s = &c->src[src];
        if (s->cmd_count > 0) {
            const struct kb_esb_queued_cmd *q = &s->cmds[s->cmd_head];
            dl.flags |= KB_ESB_DL_CMD;
            dl.cmd_seq = q->seq;
            dl.cmd_type = q->type;
            dl.cmd_len = q->len;
            memcpy(dl.cmd, q->body, q->len);
        }
        if (s->cmd_count > 1) {
            dl.flags |= KB_ESB_DL_MORE;
        }
    }
    return kb_esb_downlink_encode(&dl, buf, cap);
}

int kb_esb_central_queue_cmd(struct kb_esb_central *c, uint8_t src, uint8_t type,
                             const void *body, uint8_t len, bool sticky) {
    if (src >= c->cfg.n_sources || len > KB_ESB_CMD_MAX) {
        return -EINVAL;
    }
    struct kb_esb_central_src *s = &c->src[src];

    if (sticky) {
        struct kb_esb_sticky_cmd *slot = NULL;
        for (int i = 0; i < KB_ESB_STICKY_SLOTS && !slot; i++) {
            if (s->sticky[i].valid && s->sticky[i].type == type) {
                slot = &s->sticky[i];
            }
        }
        for (int i = 0; i < KB_ESB_STICKY_SLOTS && !slot; i++) {
            if (!s->sticky[i].valid) {
                slot = &s->sticky[i];
            }
        }
        if (slot) {
            slot->valid = true;
            slot->type = type;
            slot->len = len;
            memcpy(slot->body, body, len);
        }
        if (!s->connected) {
            return 0; /* sent on connect */
        }
    } else if (!s->connected) {
        return -ENOTCONN;
    }
    return enqueue(s, type, body, len);
}

bool kb_esb_central_tick(struct kb_esb_central *c, uint32_t now) {
    uint8_t connected = 0, healthy = 0;

    for (uint8_t i = 0; i < c->cfg.n_sources; i++) {
        struct kb_esb_central_src *s = &c->src[i];
        if (!s->connected) {
            continue;
        }
        uint32_t timeout = s->idle ? c->cfg.idle_timeout_ms : c->cfg.link_timeout_ms;
        if (kb_esb_time_reached(now, s->last_rx + timeout)) {
            c->stats.timeouts++;
            disconnect_src(c, i);
            continue;
        }
        connected++;
        /* An active half sends a keep-alive several times per link timeout;
         * half a timeout of silence means it probably cannot reach us. */
        if (s->idle || !kb_esb_time_reached(now, s->last_rx + c->cfg.link_timeout_ms / 2)) {
            healthy++;
        }
    }

    if (healthy == c->cfg.n_sources || c->cfg.n_channels < 2) {
        c->ch_since = now;
        c->was_healthy = true;
        c->hop_announced = false;
        return false;
    }

    /* Someone is missing or going quiet. They may be unable to hear us on
     * this channel (interference here, not where they are), so walk the
     * list: a half that can still hear us follows within one retry burst.
     * The first move is immediate, so a jammed channel costs a fraction of
     * the link timeout rather than all of it. */
    uint32_t dwell = connected ? c->cfg.dwell_some_ms : c->cfg.dwell_none_ms;
    if (!c->hop_announced && !c->was_healthy && !kb_esb_time_reached(now, c->ch_since + dwell)) {
        return false;
    }
    c->was_healthy = false;

    /* Halves that are fine get told first (in their acks) where we are
     * going, so the move costs them nothing. Move once each has had an ack
     * since the announcement, or after half a link timeout regardless. */
    uint8_t fine = 0;
    for (uint8_t i = 0; i < c->cfg.n_sources; i++) {
        const struct kb_esb_central_src *s = &c->src[i];
        if (s->connected &&
            (s->idle || !kb_esb_time_reached(now, s->last_rx + c->cfg.link_timeout_ms / 2))) {
            fine |= KB_ESB_BIT(i);
        }
    }
    if (fine) {
        if (!c->hop_announced) {
            c->hop_announced = true;
            c->hop_told = 0;
            c->hop_announced_at = now;
            return false;
        }
        if ((c->hop_told & fine) != fine &&
            !kb_esb_time_reached(now, c->hop_announced_at + c->cfg.link_timeout_ms / 2)) {
            return false;
        }
    }

    c->hop_announced = false;
    c->ch_since = now;
    c->ch_idx = (uint8_t)((c->ch_idx + 1) % c->cfg.n_channels);
    c->stats.hops++;
    return true;
}
