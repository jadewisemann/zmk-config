/*
 * kb-esb protocol state machines, one for a half (peripheral) and one for the
 * dongle (central).
 *
 * Portable C with no clock, radio or RTOS of its own: the caller passes in
 * the time and the bytes that went over the air, and gets back what to send
 * and when. src/peripheral.c and src/central.c drive these on the real radio;
 * tests/host drives the very same code over a simulated lossy channel.
 *
 * Nothing here is thread-safe; each instance must be driven from one thread.
 */
#ifndef KB_ESB_CORE_H
#define KB_ESB_CORE_H

#include <kb_esb/proto.h>

#ifdef CONFIG_KB_ESB_SNAPSHOT_QUEUE
#define KB_ESB_SNAPSHOT_QUEUE CONFIG_KB_ESB_SNAPSHOT_QUEUE
#else
#define KB_ESB_SNAPSHOT_QUEUE 16
#endif

#ifdef CONFIG_KB_ESB_EVENT_QUEUE
#define KB_ESB_EVENT_QUEUE CONFIG_KB_ESB_EVENT_QUEUE
#else
#define KB_ESB_EVENT_QUEUE 8
#endif

#ifdef CONFIG_KB_ESB_CMD_QUEUE
#define KB_ESB_CMD_QUEUE CONFIG_KB_ESB_CMD_QUEUE
#else
#define KB_ESB_CMD_QUEUE 8
#endif

#ifdef CONFIG_KB_ESB_REORDER_SLOTS
#define KB_ESB_REORDER_SLOTS CONFIG_KB_ESB_REORDER_SLOTS
#else
#define KB_ESB_REORDER_SLOTS 32
#endif

#define KB_ESB_MAX_SOURCES 8
#define KB_ESB_MAX_CHANNELS 8
#define KB_ESB_STICKY_SLOTS 4

/* ── half ─────────────────────────────────────────────────────────────── */

struct kb_esb_periph_cfg {
    uint8_t slot; /* peripheral id: staggers the first retry */
    uint8_t n_channels;
    uint8_t retries_per_channel; /* attempts on a channel before hopping */
    uint8_t burst_sweeps;        /* channel sweeps before giving up for a while */
    uint16_t keepalive_ms;
    uint16_t idle_keepalive_ms;
    uint16_t backoff_min_ms;
    uint16_t backoff_max_ms;
    uint16_t retry_min_us; /* random gap between attempts, so the two */
    uint16_t retry_max_us; /* halves never retry in lockstep */
};

struct kb_esb_queued_evt {
    uint8_t type;
    uint8_t len;
    uint8_t seq;
    uint8_t body[KB_ESB_EVT_MAX];
};

enum kb_esb_next_kind {
    KB_ESB_NEXT_NOW,      /* exchange again right away */
    KB_ESB_NEXT_AFTER_US, /* retry after `value` microseconds */
    KB_ESB_NEXT_SLEEP_MS, /* nothing to send: wake after `value` ms or on new data */
};

struct kb_esb_next {
    enum kb_esb_next_kind kind;
    uint32_t value;
};

typedef void (*kb_esb_cmd_cb)(void *ctx, uint8_t type, const uint8_t *body, uint8_t len);

struct kb_esb_periph_stats {
    uint32_t attempts;
    uint32_t acked;
    uint32_t hops;
    uint32_t snapshot_overflows; /* intermediate key states merged away */
    uint32_t event_drops;
};

struct kb_esb_periph {
    struct kb_esb_periph_cfg cfg;
    uint32_t rng;
    uint8_t session;

    uint8_t keys[KB_ESB_KEY_BYTES]; /* newest state */
    uint32_t keys_t;                /* when it came about (us) */
    uint8_t snaps[KB_ESB_SNAPSHOT_QUEUE][KB_ESB_KEY_BYTES];
    uint32_t snap_t[KB_ESB_SNAPSHOT_QUEUE];
    uint8_t snap_head, snap_count;

    struct kb_esb_queued_evt evts[KB_ESB_EVENT_QUEUE];
    uint8_t evt_head, evt_count, next_evt_seq;

    bool inflight_snap, inflight_evt;

    uint8_t cs;       /* dongle session last heard, 0 = none */
    uint8_t cmd_last; /* last command sequence executed (0 = none) */
    bool more;        /* the dongle has more for us, or we owe it a cmd ack */
    bool idle;

    uint8_t home;   /* channel index of the last acknowledged exchange */
    uint8_t ch_idx; /* channel index of the next exchange */
    uint8_t hop_to; /* channel the dongle announced it is moving to */
    bool hop_pending;
    uint16_t burst_fails;
    uint16_t backoff_ms;
    uint8_t quick_bursts; /* bursts retried without backoff since the last key change */
    bool connected;

    struct kb_esb_periph_stats stats;
};

void kb_esb_periph_init(struct kb_esb_periph *p, const struct kb_esb_periph_cfg *cfg,
                        uint32_t seed);

/* Record a key transition that happened at `now_us` (the half's own
 * microsecond clock; only differences matter). Returns true if the state
 * changed (then call kb_esb_periph_build/exchange soon). Never fails: if the
 * snapshot queue is full the newest snapshot is updated in place, so the
 * final state is always right even if a tap made during a long outage is
 * merged away. */
bool kb_esb_periph_set_key(struct kb_esb_periph *p, unsigned pos, bool pressed,
                           uint32_t now_us);

/* Queue a non-key event (body is opaque). -ENOSPC if full, -EINVAL if too big. */
int kb_esb_periph_push_event(struct kb_esb_periph *p, uint8_t type, const void *body,
                             uint8_t len);

void kb_esb_periph_set_idle(struct kb_esb_periph *p, bool idle);

bool kb_esb_periph_has_pending(const struct kb_esb_periph *p);

/* Build the next packet, right before it goes on air (`now_us` on the same
 * clock as kb_esb_periph_set_key; the packet says how long ago its key state
 * came about). Returns its length. */
int kb_esb_periph_build(struct kb_esb_periph *p, uint8_t *buf, size_t cap, uint32_t now_us);

/* Result of the exchange of the packet from the last kb_esb_periph_build.
 * `ack`/`ack_len` is the dongle's payload when acked. Commands it carries are
 * handed to `cmd_cb`. Returns what to do next. */
struct kb_esb_next kb_esb_periph_result(struct kb_esb_periph *p, bool acked, const uint8_t *ack,
                                        size_t ack_len, kb_esb_cmd_cb cmd_cb, void *ctx);

/* What to do when there was no exchange yet (start-up, or woken by new data). */
struct kb_esb_next kb_esb_periph_idle_next(struct kb_esb_periph *p);

static inline uint8_t kb_esb_periph_channel_index(const struct kb_esb_periph *p) {
    return p->ch_idx;
}

/* ── dongle ───────────────────────────────────────────────────────────── */

struct kb_esb_central_cfg {
    uint8_t n_sources;
    uint8_t n_channels;
    uint16_t link_timeout_ms; /* a half that is active and silent this long is gone */
    uint16_t idle_timeout_ms; /* same, for a half that said it is idle */
    uint16_t dwell_some_ms;   /* channel dwell while some but not all halves are up */
    uint16_t dwell_none_ms;   /* channel dwell while no half is up */
    /* Longest a key transition is held back while the other halves might
     * still deliver an earlier one (0: hand each over as it arrives). */
    uint32_t reorder_window_us;
    /* From a half building a packet to the dongle timestamping its arrival
     * (ramp-up and air time); an upper bound is right. */
    uint16_t tx_latency_us;
    /* An active half silent this long has missed a keep-alive: it is
     * probably retrying with older transitions queued, so the others' keys
     * wait for it instead of only for reorder_window_us. 0 = never. */
    uint32_t lag_us;
    /* How much longer than reorder_window_us a key may wait for a lagging
     * half. A half that keeps dropping out must not hold the other one's
     * keys back for a whole link timeout. */
    uint32_t lag_max_us;
};

struct kb_esb_central_ops {
    /* `t_us`: when it happened, on the dongle's microsecond clock (the one
     * passed to on_uplink / flush). Calls come in that order across all
     * halves; `t_us` never goes backwards. */
    void (*key)(void *ctx, uint8_t src, uint8_t pos, bool pressed, uint32_t t_us);
    void (*event)(void *ctx, uint8_t src, uint8_t type, const uint8_t *body, uint8_t len);
    void (*status)(void *ctx, uint8_t src, bool connected);
    void *ctx;
};

struct kb_esb_queued_cmd {
    uint8_t type;
    uint8_t len;
    uint8_t seq;
    uint8_t body[KB_ESB_CMD_MAX];
};

struct kb_esb_sticky_cmd {
    bool valid;
    uint8_t type;
    uint8_t len;
    uint8_t body[KB_ESB_CMD_MAX];
};

struct kb_esb_central_src {
    bool connected;
    bool idle;
    uint8_t session; /* 0 = never heard */
    uint8_t keys[KB_ESB_KEY_BYTES];
    bool evt_seen;
    uint8_t evt_last;
    uint32_t last_rx;
    uint32_t last_rx_us;

    /* Every transition of this half up to `cover_us` has been received. */
    bool cover_valid;
    uint32_t cover_us;
    uint32_t last_t_us; /* time of its newest transition, keeps its own order */

    struct kb_esb_queued_cmd cmds[KB_ESB_CMD_QUEUE];
    uint8_t cmd_head, cmd_count, next_cmd_seq;
    struct kb_esb_sticky_cmd sticky[KB_ESB_STICKY_SLOTS];
};

struct kb_esb_pending_key {
    uint32_t t_us;
    uint8_t src;
    uint8_t pos;
    bool pressed;
};

struct kb_esb_central_stats {
    uint32_t forced; /* let go when the reorder window ran out */
    uint32_t lag_waits; /* held for a half that missed its keep-alive */
    uint32_t late;   /* arrived after a later one of another half was raised */
    uint32_t rx_packets;
    uint32_t rx_invalid;
    uint32_t dup_events;
    uint32_t hops;
    uint32_t timeouts;
};

struct kb_esb_central {
    struct kb_esb_central_cfg cfg;
    struct kb_esb_central_ops ops;
    uint8_t session;
    struct kb_esb_central_src src[KB_ESB_MAX_SOURCES];
    uint8_t ch_idx;
    uint32_t ch_since;
    bool was_healthy; /* every half was up and talking at the last tick */
    bool hop_announced;  /* acks tell the halves where we are about to go */
    uint8_t hop_told;    /* halves heard from since the announcement */
    uint32_t hop_announced_at;

    /* Key transitions waiting to be raised, sorted by time. */
    struct kb_esb_pending_key pend[KB_ESB_REORDER_SLOTS];
    uint8_t n_pend;
    bool raised_valid;
    uint32_t raised_t_us; /* time of the last transition raised */

    struct kb_esb_central_stats stats;
};

#define KB_ESB_NO_DEADLINE UINT32_MAX

void kb_esb_central_init(struct kb_esb_central *c, const struct kb_esb_central_cfg *cfg,
                         const struct kb_esb_central_ops *ops, uint8_t session, uint32_t now);

/* A packet from half `src` arrived (the radio already acknowledged it) at
 * `rx_us` on the dongle's microsecond clock. Key transitions it carries are
 * queued: call kb_esb_central_flush afterwards. */
int kb_esb_central_on_uplink(struct kb_esb_central *c, uint8_t src, const uint8_t *buf,
                             size_t len, uint32_t now, uint32_t rx_us);

/* Raise the queued key transitions that are due, oldest first: one is due
 * once every other connected half is known to have nothing older in flight,
 * or once it has waited reorder_window_us (longer while another half lags,
 * see lag_us). Returns the microseconds until it should be called again, or
 * KB_ESB_NO_DEADLINE when nothing is waiting. */
uint32_t kb_esb_central_flush(struct kb_esb_central *c, uint32_t now_us);

/* The acknowledgement payload to give half `src` on its next packet. */
int kb_esb_central_build_ack(const struct kb_esb_central *c, uint8_t src, uint8_t *buf,
                             size_t cap);

/* Queue a command for half `src`. A sticky command (HID indicators, physical
 * layout) is remembered per type and sent again whenever the half
 * (re)connects. -ENOTCONN for a non-sticky command to a half that is not
 * connected, -ENOSPC when full, -EINVAL when too big. */
int kb_esb_central_queue_cmd(struct kb_esb_central *c, uint8_t src, uint8_t type,
                             const void *body, uint8_t len, bool sticky);

/* Run timeouts and channel dwell. Returns true when the dongle should move to
 * kb_esb_central_channel_index(). Call it periodically and also after each
 * uplink: an announced move happens as soon as every half has been told. */
bool kb_esb_central_tick(struct kb_esb_central *c, uint32_t now);

static inline uint8_t kb_esb_central_channel_index(const struct kb_esb_central *c) {
    return c->ch_idx;
}

uint8_t kb_esb_central_connected_mask(const struct kb_esb_central *c);

#endif /* KB_ESB_CORE_H */
