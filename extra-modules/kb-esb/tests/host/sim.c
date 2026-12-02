/*
 * kb-esb testbed: two halves and a dongle running the real protocol core over
 * a simulated 2.4 GHz channel, with scripted typing.
 *
 * The channel model has packet loss in each direction, collisions between
 * the halves, channels that can be jammed, and devices that can lose power.
 * Each scenario checks what matters on the keyboard:
 *
 *   - every press/release reaches the dongle once, in order (no lost taps)
 *   - nothing stays pressed on the dongle that is not pressed on the half
 *   - events (battery) and commands (HID indicators, behaviors) arrive once
 *   - latency, reconnect time and radio duty stay within bounds
 *
 *   sim [--seeds N] [--only NAME] [--window US] [--summary] [-v]
 *
 * --window sets the dongle's reorder window (default REORDER_WINDOW_US).
 */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <kb_esb/core.h>

#include "check.h"

#define N_HALVES 2
#define N_CH 5
#define EXCH_US 400u        /* packet + turnaround + ack window, upper bound */
#define AIR_US 250u         /* packet + ack on air: two starts closer than this collide */
#define PROC_US 30u         /* half's turnaround between exchanges */
#define TICK_US 20000u      /* dongle housekeeping period (src/central.c) */
#define MAX_LOG 20000
#define MAX_ACTIONS 20000
#define KEYS_PER_HALF 17
#define BATT_TYPE 3
#define CMD_INVOKE 1
#define CMD_LEDS 3

typedef uint64_t usec;

static const struct kb_esb_periph_cfg PCFG = {
    .n_channels = N_CH,
    .retries_per_channel = 3,
    .burst_sweeps = 3,
    .keepalive_ms = 100,
    .idle_keepalive_ms = 1000,
    .backoff_min_ms = 20,
    .backoff_max_ms = 1000,
    .retry_min_us = 150,
    .retry_max_us = 650,
};

/* Default for --window: CONFIG_KB_ESB_REORDER_WINDOW_US. */
#define REORDER_WINDOW_US 3000

static struct kb_esb_central_cfg CCFG = {
    .n_sources = N_HALVES,
    .n_channels = N_CH,
    .link_timeout_ms = 4 * 100 + 100,
    .idle_timeout_ms = 3 * 1000 + 500,
    .dwell_some_ms = 1000,
    .dwell_none_ms = 200,
    .reorder_window_us = REORDER_WINDOW_US,
    .tx_latency_us = EXCH_US, /* packets are processed at the end of the exchange */
    .lag_us = 125000,         /* a 100 ms keep-alive (+12.5% jitter) missed */
    .lag_max_us = 20000,      /* CONFIG_KB_ESB_LAG_WAIT_MAX_US */
};

enum episode_kind { EP_NAV, EP_NUM, EP_STICKY, EP_ROLL, EP_THUMBS, EP_HRM, EP_KINDS };

enum script_kind {
    SCRIPT_RANDOM, /* each half types on its own */
    SCRIPT_KEYMAP, /* both halves together, patterns from config/keymap */
};

/* ── scenario description ─────────────────────────────────────────────── */

enum action_kind {
    A_JAM_DONGLE_CH, /* jam whatever channel the dongle is on now, for arg ms */
    A_HALF_OFF,
    A_HALF_ON,
    A_DONGLE_OFF,
    A_DONGLE_ON,
    A_LOSS, /* set uplink and downlink loss to arg percent */
    A_EXPECT_RELEASED, /* the dongle must hold no key of half arg by now */
};

struct action {
    usec at;
    enum action_kind kind;
    int arg;
};

struct scenario {
    const char *name;
    const char *what;
    usec duration;     /* typing stops 3 s before the end, then quiet */
    double ul_loss, dl_loss;
    double half_loss[N_HALVES]; /* extra loss, both ways, for one half only */
    usec max_p99_right;  /* p99 latency of the right half's keys alone (0 = unchecked) */
    double typing_rate; /* 0 = no typing (idle); episodes/s for SCRIPT_KEYMAP */
    enum script_kind script;
    bool dongle_starts_off;
    bool exact;          /* every transition must arrive, in order */
    usec max_p99;        /* latency bounds, on top of the reorder window (0 = unchecked) */
    usec max_latency;
    /* Keymap episodes whose left/right order may come out swapped, per
     * thousand (checked at the default reorder window or wider; -1 = no
     * check). */
    int max_bad_episodes_permille;
    usec max_recovery;   /* after the last disruption, until both halves are heard */
    double max_attempts_per_s; /* radio duty per half (0 = unchecked) */
    struct action actions[8];
    int n_actions;
};

/* ── state ────────────────────────────────────────────────────────────── */

struct trans {
    uint8_t pos;
    bool pressed;
    usec t;
    int ep;   /* truth: keymap episode it belongs to (-1 = none) */
    int seq;  /* raised: position in the dongle's overall output order */
};

struct key_action {
    usec t;
    uint8_t pos;
    bool pressed;
    int ep;
};


struct half {
    int id;
    bool on;
    struct kb_esb_periph p;
    uint32_t seed;

    usec next_at;
    enum kb_esb_next_kind waiting;

    bool busy;
    usec start_at, end_at;
    uint8_t ch;
    bool collided;
    uint8_t pkt[KB_ESB_PDU_MAX];
    int len;

    struct key_action script[MAX_ACTIONS];
    int n_script, script_i;

    struct trans truth[MAX_LOG]; /* transitions the half accepted */
    int n_truth;
    int matched;                 /* how many of them the dongle has raised */

    int batt;                    /* last battery value pushed */
    usec next_batt;

    int invoke_rx[MAX_LOG];
    int n_invoke_rx;
    int leds;                    /* last LED state received */

    double clk_offset, clk_drift; /* its own clock: offset (us) and rate error */

    unsigned long attempts;
    usec last_heard; /* last time the dongle got a packet from it */
    usec recovered_at; /* first time it was heard after the last disruption */
};

struct dongle {
    bool on;
    struct kb_esb_central c;
    uint8_t session;
    usec next_tick;
    usec next_flush;
    double clk_offset, clk_drift;

    struct trans raised[N_HALVES][MAX_LOG];
    int n_raised[N_HALVES];
    int n_raised_all;
    int batt_rx[N_HALVES][MAX_LOG];
    int n_batt_rx[N_HALVES];

    int invoke_tx, leds_tx;
    usec next_invoke, next_leds;
};

struct sim {
    const struct scenario *sc;
    uint32_t rng;
    usec now;
    double ul_loss, dl_loss;
    int jam_ch; /* -1 = none */
    usec jam_until;
    usec last_disruption;
    struct half h[N_HALVES];
    struct dongle d;
    int verbose;

    usec worst_recovery;

    /* latency of matched transitions */
    usec *lat;
    int n_lat;
    usec *lat_right;
    int n_lat_right;

    /* raised timestamp minus when the key really changed */
    usec *ts_err;
    int n_ts_err;

    /* order across the halves (exact scenarios) */
    long cross_pairs, cross_inv;
    usec cross_inv_max_gap;
    int ep_total[EP_KINDS], ep_bad[EP_KINDS];
};

static struct sim S;

static double frand(void) { return (kb_esb_rand(&S.rng) & 0xFFFFFF) / (double)0x1000000; }

static uint32_t now_ms(void) { return (uint32_t)(S.now / 1000); }

/* A device clock as the firmware sees it: k_uptime_ticks() at 32768 Hz in
 * microseconds, with its own offset and a crystal off by up to 50 ppm. */
static uint32_t device_us(double offset, double drift) {
    double us = (double)S.now * (1.0 + drift) + offset;
    double ticks = floor(us * 32768.0 / 1e6);
    return (uint32_t)(uint64_t)(ticks * 1e6 / 32768.0);
}

static uint32_t dongle_us(void) { return device_us(S.d.clk_offset, S.d.clk_drift); }

/* ── dongle callbacks ─────────────────────────────────────────────────── */

static void d_key(void *ctx, uint8_t src, uint8_t pos, bool pressed, uint32_t t_us) {
    struct dongle *d = &S.d;
    struct half *h = &S.h[src];

    /* The dongle's timestamp, back on the simulation's clock. */
    usec ts = S.now - (usec)(int32_t)(dongle_us() - t_us);
    if (d->n_raised[src] < MAX_LOG) {
        d->raised[src][d->n_raised[src]++] =
            (struct trans){pos, pressed, ts, -1, d->n_raised_all++};
    }
    /* Latency: match against the half's next unmatched transition. */
    if (h->matched < h->n_truth && h->truth[h->matched].pos == pos &&
        h->truth[h->matched].pressed == pressed) {
        S.lat[S.n_lat++] = S.now - h->truth[h->matched].t;
        if (src == 1) {
            S.lat_right[S.n_lat_right++] = S.now - h->truth[h->matched].t;
        }

        if (S.verbose > 2 && S.now - h->truth[h->matched].t > 3000) {
            printf("  slow: half %u pos %u %s took %llu us, queue %u, fails %u, ch %u/%u\n", src,
                   pos, pressed ? "down" : "up",
                   (unsigned long long)(S.now - h->truth[h->matched].t), h->p.snap_count,
                   h->p.burst_fails, h->p.ch_idx, kb_esb_central_channel_index(&d->c));
        }
        h->matched++;
    }
}

static void d_event(void *ctx, uint8_t src, uint8_t type, const uint8_t *body, uint8_t len) {
    if (type == BATT_TYPE && len == 1 && S.d.n_batt_rx[src] < MAX_LOG) {
        S.d.batt_rx[src][S.d.n_batt_rx[src]++] = body[0];
    }
}

static void d_status(void *ctx, uint8_t src, bool up) {
    if (S.verbose > 1) {
        printf("  %8.3f ms  dongle: half %u %s\n", S.now / 1000.0, src, up ? "up" : "LOST");
    }
}

static const struct kb_esb_central_ops OPS = {.key = d_key, .event = d_event, .status = d_status};

static void dongle_boot(void) {
    S.d.on = true;
    S.d.session = (uint8_t)(S.d.session + 37) ? (uint8_t)(S.d.session + 37) : 1;
    kb_esb_central_init(&S.d.c, &CCFG, &OPS, S.d.session, now_ms());
    S.d.next_tick = S.now + TICK_US;
    S.d.next_flush = UINT64_MAX;
}

/* ── half callbacks ───────────────────────────────────────────────────── */

static struct half *cmd_target;

static void h_cmd(void *ctx, uint8_t type, const uint8_t *body, uint8_t len) {
    struct half *h = cmd_target;
    if (type == CMD_INVOKE && len >= 1 && h->n_invoke_rx < MAX_LOG) {
        h->invoke_rx[h->n_invoke_rx++] = body[0];
    } else if (type == CMD_LEDS && len >= 1) {
        h->leds = body[0];
    }
}

static void half_boot(struct half *h) {
    h->on = true;
    h->seed = h->seed * 1664525u + 1013904223u;
    struct kb_esb_periph_cfg cfg = PCFG;
    cfg.slot = (uint8_t)h->id;
    kb_esb_periph_init(&h->p, &cfg, h->seed);
    h->busy = false;
    h->waiting = KB_ESB_NEXT_NOW;
    h->next_at = S.now;
}

static void half_set_key(struct half *h, uint8_t pos, bool pressed, int ep) {
    if (!h->on) {
        return;
    }
    uint32_t t = device_us(h->clk_offset, h->clk_drift);
    if (kb_esb_periph_set_key(&h->p, pos, pressed, t) && h->n_truth < MAX_LOG) {
        h->truth[h->n_truth++] = (struct trans){pos, pressed, S.now, ep, 0};
        if (h->waiting == KB_ESB_NEXT_SLEEP_MS && !h->busy) {
            h->next_at = S.now; /* the semaphore kick in src/peripheral.c */
        }
    }
}

/* ── typing script ────────────────────────────────────────────────────── */

static int cmp_action(const void *a, const void *b) {
    const struct key_action *x = a, *y = b;
    return x->t < y->t ? -1 : x->t > y->t ? 1 : 0;
}

/* Key positions of each half, as in config/keymap/base.keymap:
 *
 *    0  1  2  3  4 |  5  6  7  8  9
 *   10 11 12 13 14 | 15 16 17 18 19
 *   20 21 22 23 24 | 25 26 27 28 29
 *            30 31 | 32 33
 */
static const uint8_t HALF_KEYS[N_HALVES][KEYS_PER_HALF] = {
    {0, 1, 2, 3, 4, 10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31},
    {5, 6, 7, 8, 9, 15, 16, 17, 18, 19, 25, 26, 27, 28, 29, 32, 33},
};

static int half_of(uint8_t pos) {
    for (int i = 0; i < N_HALVES; i++) {
        for (int k = 0; k < KEYS_PER_HALF; k++) {
            if (HALF_KEYS[i][k] == pos) {
                return i;
            }
        }
    }
    return -1;
}

static void add_action(struct half *h, usec t, uint8_t pos, bool pressed, int ep) {
    if (h->n_script < MAX_ACTIONS) {
        h->script[h->n_script++] = (struct key_action){t, pos, pressed, ep};
    }
}

static void sort_script(struct half *h) {
    qsort(h->script, (size_t)h->n_script, sizeof(h->script[0]), cmp_action);
}

static void make_script(struct half *h, usec until, double rate_hz) {
    h->n_script = 0;
    if (rate_hz <= 0) {
        return;
    }
    usec held_until[KEYS_PER_HALF] = {0};
    usec t = 200000 + (usec)(frand() * 100000);
    while (t < until && h->n_script < MAX_ACTIONS - 2) {
        uint8_t k = (uint8_t)(kb_esb_rand(&S.rng) % KEYS_PER_HALF);
        if (held_until[k] < t) {
            double r = frand();
            usec hold = r < 0.7   ? 40000 + (usec)(frand() * 80000)
                        : r < 0.95 ? 120000 + (usec)(frand() * 280000)
                                   : 500000 + (usec)(frand() * 1500000);
            if (t + hold > until) {
                hold = until - t;
            }
            uint8_t pos = HALF_KEYS[h->id][k];
            add_action(h, t, pos, true, -1);
            add_action(h, t + hold, pos, false, -1);
            held_until[k] = t + hold + 1000;
        }
        /* Exponential gaps, sometimes very short (rolls, chords). */
        double gap = -1.0 / rate_hz * log(1.0 - frand() * 0.999);
        t += (usec)(gap * 1e6) + 500;
    }
    sort_script(h);
}

/* ── keymap-driven typing ─────────────────────────────────────────────────
 *
 * Episodes built from what config/keymap actually does across the halves.
 * In each one the result depends on the order in which presses and releases
 * of the two halves reach the dongle:
 *
 *   nav     &lt NAV on left thumb 30 held, arrows on the right tapped
 *           (an arrow seen before 30 types a letter instead)
 *   num     &lang_num NUM on right thumb 33 held, digits on the left
 *   sticky  &sk LSHFT on right thumb 32, then a left letter, sometimes
 *           pressed before 32 is released
 *   roll    fast alternating-hand rolls, presses 5-60 ms apart, overlapping
 *   thumbs  the outer_thumb combo, 31 (left) + 32 (right) within 30 ms
 *   hrm     on NAV, a left home-row mod (&hml, triggered by right-hand
 *           positions) held, then a right key tapped and released inside it
 */

static const char *const EP_NAMES[EP_KINDS] = {"nav", "num", "sticky", "roll", "thumbs", "hrm"};

static const uint8_t RIGHT_ARROWS[] = {16, 17, 18, 19, 6, 7, 8, 9, 15};
static const uint8_t LEFT_DIGITS[] = {1, 2, 3, 11, 12, 13, 21, 22, 23, 10};
static const uint8_t LEFT_LETTERS[] = {0, 1, 2, 3, 4, 10, 11, 12, 13, 14, 20, 21, 22, 23, 24};
static const uint8_t RIGHT_LETTERS[] = {5, 6, 7, 8, 9, 15, 16, 17, 18, 19, 25, 26, 27, 28, 29};

#define PICK(arr) (arr[kb_esb_rand(&S.rng) % (sizeof(arr) / sizeof(arr[0]))])

static usec urange(usec lo_ms_x1000, usec hi_ms_x1000) {
    return lo_ms_x1000 + (usec)(frand() * (double)(hi_ms_x1000 - lo_ms_x1000));
}

static int n_episodes;
static enum episode_kind episode_kind_of[MAX_ACTIONS];

static void key_tap(usec t, uint8_t pos, usec hold, int ep) {
    struct half *h = &S.h[half_of(pos)];
    add_action(h, t, pos, true, ep);
    add_action(h, t + hold, pos, false, ep);
}

/* Returns when the episode is over (last release). */
static usec make_episode(enum episode_kind kind, usec t, int ep) {
    usec end = t;
    switch (kind) {
    case EP_NAV:
    case EP_NUM: {
        uint8_t layer = kind == EP_NAV ? 30 : 33;
        const uint8_t *keys = kind == EP_NAV ? RIGHT_ARROWS : LEFT_DIGITS;
        size_t n_keys = kind == EP_NAV ? sizeof(RIGHT_ARROWS) : sizeof(LEFT_DIGITS);
        int taps = 1 + (int)(kb_esb_rand(&S.rng) % 4);
        usec at = t + urange(15000, 150000);
        usec last_down = at, last_up = at;
        for (int i = 0; i < taps; i++) {
            usec hold = urange(30000, 90000);
            key_tap(at, keys[kb_esb_rand(&S.rng) % n_keys], hold, ep);
            last_down = at;
            last_up = at + hold;
            at = last_up + urange(15000, 80000);
        }
        /* Usually the layer key comes up after the last tap; sometimes the
         * thumb rolls off while the last key is still down. */
        usec up = frand() < 0.2 ? last_down + urange(5000, 25000) : last_up + urange(5000, 60000);
        if (up <= last_down) {
            up = last_down + 1000;
        }
        add_action(&S.h[half_of(layer)], t, layer, true, ep);
        add_action(&S.h[half_of(layer)], up, layer, false, ep);
        end = up > last_up ? up : last_up;
        break;
    }
    case EP_STICKY: {
        bool right_shift = frand() < 0.5; /* 32 = &sk LSHFT, 31 = &sk LGUI */
        uint8_t sk = right_shift ? 32 : 31;
        uint8_t letter = right_shift ? PICK(LEFT_LETTERS) : PICK(RIGHT_LETTERS);
        usec hold = urange(25000, 80000);
        key_tap(t, sk, hold, ep);
        /* 30%: letter pressed before the sticky key is released. */
        usec at = frand() < 0.3 ? t + hold - urange(1000, 20000) : t + hold + urange(5000, 150000);
        usec lhold = urange(30000, 100000);
        key_tap(at, letter, lhold, ep);
        end = at + lhold;
        break;
    }
    case EP_ROLL: {
        int n = 3 + (int)(kb_esb_rand(&S.rng) % 6);
        int side = (int)(kb_esb_rand(&S.rng) % 2);
        usec at = t;
        uint8_t used[8];
        int n_used = 0;
        for (int i = 0; i < n; i++) {
            uint8_t pos;
            bool dup;
            do {
                pos = side ? PICK(RIGHT_LETTERS) : PICK(LEFT_LETTERS);
                dup = false;
                for (int k = 0; k < n_used; k++) {
                    dup |= used[k] == pos;
                }
            } while (dup);
            used[n_used++] = pos;
            usec hold = urange(40000, 120000);
            key_tap(at, pos, hold, ep);
            end = at + hold > end ? at + hold : end;
            if (frand() < 0.75) {
                side = !side;
            }
            /* Mostly 10-40 ms apart, now and then nearly together. */
            at += frand() < 0.15 ? urange(500, 5000) : urange(5000, 60000);
        }
        break;
    }
    case EP_THUMBS: {
        usec a = t, b = t + urange(0, 30000);
        if (frand() < 0.5) {
            usec x = a;
            a = b;
            b = x;
        }
        usec hold = urange(100000, 300000);
        usec ua = a + hold, ub = a + hold + urange(0, 30000);
        add_action(&S.h[0], a, 31, true, ep);
        add_action(&S.h[1], b, 32, true, ep);
        add_action(&S.h[0], ua, 31, false, ep);
        add_action(&S.h[1], ub, 32, false, ep);
        end = ua > ub ? ua : ub;
        break;
    }
    case EP_HRM: {
        uint8_t mod = 11 + (uint8_t)(kb_esb_rand(&S.rng) % 3); /* &hml on NAV */
        usec mod_down = t + urange(20000, 100000);
        usec key_down = mod_down + urange(10000, 80000);
        usec key_hold = urange(30000, 80000);
        usec mod_up = key_down + key_hold + urange(5000, 50000);
        usec up = mod_up + urange(5000, 60000);
        add_action(&S.h[0], t, 30, true, ep);
        add_action(&S.h[0], mod_down, mod, true, ep);
        key_tap(key_down, PICK(RIGHT_ARROWS), key_hold, ep);
        add_action(&S.h[0], mod_up, mod, false, ep);
        add_action(&S.h[0], up, 30, false, ep);
        end = up;
        break;
    }
    default:
        break;
    }
    return end;
}

static void make_keymap_script(usec until, double episodes_per_s) {
    n_episodes = 0;
    for (int i = 0; i < N_HALVES; i++) {
        S.h[i].n_script = 0;
    }
    usec t = 200000 + (usec)(frand() * 100000);
    while (t < until && S.h[0].n_script < MAX_ACTIONS - 32 && S.h[1].n_script < MAX_ACTIONS - 32) {
        enum episode_kind kind = (enum episode_kind)(kb_esb_rand(&S.rng) % EP_KINDS);
        int ep = n_episodes++;
        episode_kind_of[ep] = kind;
        usec end = make_episode(kind, t, ep);
        /* Next episode after a pause. */
        double gap = -1.0 / episodes_per_s * log(1.0 - frand() * 0.999);
        t = end + (usec)(gap * 1e6) / 2 + 20000;
    }
    for (int i = 0; i < N_HALVES; i++) {
        sort_script(&S.h[i]);
    }
}

/* ── radio ────────────────────────────────────────────────────────────── */

static bool jammed(uint8_t ch) { return S.jam_ch == ch && S.now < S.jam_until; }

static void start_exchange(struct half *h) {
    h->len = kb_esb_periph_build(&h->p, h->pkt, sizeof(h->pkt),
                                 device_us(h->clk_offset, h->clk_drift));
    CHECK(h->len > 0, "[%s] build", S.sc->name);
    h->busy = true;
    h->start_at = S.now;
    h->end_at = S.now + EXCH_US;
    h->ch = kb_esb_periph_channel_index(&h->p);
    h->collided = false;
    h->attempts++;

    for (int i = 0; i < N_HALVES; i++) {
        struct half *o = &S.h[i];
        if (o != h && o->busy && o->ch == h->ch && S.now - o->start_at < AIR_US) {
            o->collided = h->collided = true;
        }
    }
}

static void dongle_flush(void) {
    uint32_t wait = kb_esb_central_flush(&S.d.c, dongle_us());
    S.d.next_flush = wait == KB_ESB_NO_DEADLINE ? UINT64_MAX : S.now + wait + 1;
}

static void finish_exchange(struct half *h) {
    struct dongle *d = &S.d;
    uint8_t ack[KB_ESB_PDU_MAX];
    int ack_len = 0;
    bool acked = false;

    h->busy = false;
    bool heard = d->on && kb_esb_central_channel_index(&d->c) == h->ch && !jammed(h->ch) &&
                 !h->collided && frand() >= S.ul_loss && frand() >= S.sc->half_loss[h->id];
    if (heard) {
        /* The dongle acknowledges with what it had prepared before this
         * packet, then processes it (as the ISR / workqueue split does). */
        ack_len = kb_esb_central_build_ack(&d->c, (uint8_t)h->id, ack, sizeof(ack));
        CHECK(kb_esb_central_on_uplink(&d->c, (uint8_t)h->id, h->pkt, (size_t)h->len, now_ms(),
                                       dongle_us()) == 0,
              "[%s] dongle rejected a valid packet", S.sc->name);
        kb_esb_central_tick(&d->c, now_ms()); /* as src/central.c does */
        dongle_flush();
        h->last_heard = S.now;
        if (h->recovered_at < S.last_disruption) {
            h->recovered_at = S.now;
        }
        acked = !jammed(h->ch) && frand() >= S.dl_loss && frand() >= S.sc->half_loss[h->id];
    }

    cmd_target = h;
    struct kb_esb_next n = kb_esb_periph_result(&h->p, acked, ack, (size_t)ack_len, h_cmd, NULL);
    h->waiting = n.kind;
    switch (n.kind) {
    case KB_ESB_NEXT_NOW:
        h->next_at = S.now + PROC_US;
        break;
    case KB_ESB_NEXT_AFTER_US:
        h->next_at = S.now + n.value;
        break;
    case KB_ESB_NEXT_SLEEP_MS:
        h->next_at = S.now + (usec)n.value * 1000;
        break;
    }
}

/* ── scenario actions ─────────────────────────────────────────────────── */

static void run_action(const struct action *a) {
    switch (a->kind) {
    case A_JAM_DONGLE_CH:
        S.jam_ch = kb_esb_central_channel_index(&S.d.c);
        S.jam_until = S.now + (usec)a->arg * 1000;
        S.last_disruption = S.now;
        break;
    case A_HALF_OFF:
        S.h[a->arg].on = false;
        S.h[a->arg].busy = false;
        S.last_disruption = S.now;
        break;
    case A_HALF_ON: {
        struct half *h = &S.h[a->arg];
        /* A reboot forgets every held key: that is the truth now. */
        for (unsigned pos = 0; pos < KB_ESB_MAX_POSITIONS; pos++) {
            if (kb_esb_key_get(h->p.keys, pos) && h->n_truth < MAX_LOG) {
                h->truth[h->n_truth++] = (struct trans){(uint8_t)pos, false, S.now, -1, 0};
            }
        }
        half_boot(h);
        S.last_disruption = S.now;
        break;
    }
    case A_DONGLE_OFF:
        S.d.on = false;
        S.last_disruption = S.now;
        break;
    case A_DONGLE_ON:
        /* Its idea of every half's keys starts empty again. */
        dongle_boot();
        S.last_disruption = S.now;
        break;
    case A_LOSS:
        S.ul_loss = S.dl_loss = a->arg / 100.0;
        S.last_disruption = S.now;
        break;
    case A_EXPECT_RELEASED: {
        static const uint8_t none[KB_ESB_KEY_BYTES];
        CHECK(memcmp(S.d.c.src[a->arg].keys, none, KB_ESB_KEY_BYTES) == 0,
              "[%s] half %d went silent but the dongle still holds its keys at %llu ms",
              S.sc->name, a->arg, (unsigned long long)(S.now / 1000));
        break;
    }
    }
}

/* ── main loop ────────────────────────────────────────────────────────── */

static usec min_u(usec a, usec b) { return a < b ? a : b; }

static int cmp_usec(const void *a, const void *b) {
    usec x = *(const usec *)a, y = *(const usec *)b;
    return x < y ? -1 : x > y ? 1 : 0;
}

static void run(const struct scenario *sc, uint32_t seed, int verbose) {
    memset(&S, 0, sizeof(S));
    static usec lat_buf[N_HALVES * MAX_LOG];
    static usec ts_buf[N_HALVES * MAX_LOG];
    static usec lat_right_buf[MAX_LOG];
    S.lat = lat_buf;
    S.lat_right = lat_right_buf;
    S.ts_err = ts_buf;
    S.sc = sc;
    S.rng = seed * 2654435761u + 1;
    S.ul_loss = sc->ul_loss;
    S.dl_loss = sc->dl_loss;
    S.jam_ch = -1;
    S.verbose = verbose;

    usec typing_end = sc->duration - 3000000;
    for (int i = 0; i < N_HALVES; i++) {
        struct half *h = &S.h[i];
        h->id = i;
        h->seed = seed * 31u + (uint32_t)i;
        h->clk_offset = frand() * 4e9;
        h->clk_drift = (frand() - 0.5) * 100e-6;
        if (sc->script == SCRIPT_RANDOM) {
            make_script(h, typing_end, sc->typing_rate);
        }
        half_boot(h);
        h->next_batt = 1000000 + (usec)i * 300000;
    }
    if (sc->script == SCRIPT_KEYMAP) {
        make_keymap_script(typing_end, sc->typing_rate);
    }
    S.d.session = (uint8_t)seed;
    S.d.clk_offset = frand() * 4e9;
    S.d.clk_drift = (frand() - 0.5) * 100e-6;
    if (!sc->dongle_starts_off) {
        dongle_boot();
    }
    S.d.next_invoke = 700000;
    S.d.next_leds = 1100000;

    int ai = 0;
    while (S.now < sc->duration) {
        /* Next thing that happens. */
        usec t = sc->duration;
        if (ai < sc->n_actions) {
            t = min_u(t, sc->actions[ai].at);
        }
        if (S.d.on) {
            t = min_u(t, S.d.next_tick);
            t = min_u(t, S.d.next_flush);
            if (S.now < typing_end) {
                t = min_u(t, min_u(S.d.next_invoke, S.d.next_leds));
            }
        }
        for (int i = 0; i < N_HALVES; i++) {
            struct half *h = &S.h[i];
            if (h->script_i < h->n_script) {
                t = min_u(t, h->script[h->script_i].t);
            }
            if (!h->on) {
                continue;
            }
            t = min_u(t, h->busy ? h->end_at : h->next_at);
            t = min_u(t, h->next_batt);
        }
        S.now = t;

        while (ai < sc->n_actions && sc->actions[ai].at <= S.now) {
            run_action(&sc->actions[ai++]);
        }

        for (int i = 0; i < N_HALVES; i++) {
            struct half *h = &S.h[i];
            while (h->script_i < h->n_script && h->script[h->script_i].t <= S.now) {
                half_set_key(h, h->script[h->script_i].pos, h->script[h->script_i].pressed,
                             h->script[h->script_i].ep);
                h->script_i++;
            }
            if (h->on && h->next_batt <= S.now) {
                h->next_batt = S.now + 2000000;
                uint8_t v = (uint8_t)(++h->batt);
                if (kb_esb_periph_push_event(&h->p, BATT_TYPE, &v, 1) == 0 &&
                    h->waiting == KB_ESB_NEXT_SLEEP_MS && !h->busy) {
                    h->next_at = S.now;
                }
            }
            /* Idle after 30 s without keys, as ZMK does. */
            bool idle = h->n_truth == 0 ? S.now > 30000000
                                        : S.now - h->truth[h->n_truth - 1].t > 30000000;
            kb_esb_periph_set_idle(&h->p, idle);
        }

        if (S.d.on && S.d.next_tick <= S.now) {
            S.d.next_tick = S.now + TICK_US;
            kb_esb_central_tick(&S.d.c, now_ms());
            dongle_flush();
        }
        if (S.d.on && S.d.next_flush <= S.now) {
            dongle_flush();
        }
        if (S.d.on && S.d.next_invoke <= S.now && S.now < typing_end) {
            S.d.next_invoke = S.now + 1700000;
            uint8_t v = (uint8_t)(++S.d.invoke_tx);
            for (int i = 0; i < N_HALVES; i++) {
                (void)kb_esb_central_queue_cmd(&S.d.c, (uint8_t)i, CMD_INVOKE, &v, 1, false);
            }
        }
        if (S.d.on && S.d.next_leds <= S.now && S.now < typing_end) {
            S.d.next_leds = S.now + 3000000;
            uint8_t v = (uint8_t)(++S.d.leds_tx);
            for (int i = 0; i < N_HALVES; i++) {
                (void)kb_esb_central_queue_cmd(&S.d.c, (uint8_t)i, CMD_LEDS, &v, 1, true);
            }
        }

        /* Exchanges ending now first, then the ones starting. */
        for (int i = 0; i < N_HALVES; i++) {
            if (S.h[i].on && S.h[i].busy && S.h[i].end_at <= S.now) {
                finish_exchange(&S.h[i]);
            }
        }
        for (int i = 0; i < N_HALVES; i++) {
            if (S.h[i].on && !S.h[i].busy && S.h[i].next_at <= S.now) {
                start_exchange(&S.h[i]);
            }
        }
    }
}

/* ── checks ───────────────────────────────────────────────────────────── */

/* Pairs of transitions on different halves closer than this are taken as
 * simultaneous: each half debounces in 1 ms scan steps (ZMK's default
 * debounce-scan-period-ms), so a finer order is lost before the radio. */
#define SIMULTANEOUS_US 1000
#define CROSS_WINDOW_US 1000000

struct ordered {
    usec t;
    int seq, src, ep;
};

static int cmp_ordered(const void *a, const void *b) {
    const struct ordered *x = a, *y = b;
    return x->t < y->t ? -1 : x->t > y->t ? 1 : 0;
}

/* How often the dongle's output order across the two halves differs from
 * the order the keys were actually pressed in. Needs every transition
 * matched (exact scenarios). */
static void cross_order(void) {
    static struct ordered all[N_HALVES * MAX_LOG];
    static bool bad[MAX_ACTIONS];
    int n = 0;

    for (int i = 0; i < N_HALVES; i++) {
        int m = S.d.n_raised[i] < S.h[i].n_truth ? S.d.n_raised[i] : S.h[i].n_truth;
        for (int k = 0; k < m; k++) {
            all[n++] = (struct ordered){S.h[i].truth[k].t, S.d.raised[i][k].seq, i,
                                        S.h[i].truth[k].ep};
            usec a = S.d.raised[i][k].t, b = S.h[i].truth[k].t;
            S.ts_err[S.n_ts_err++] = a > b ? a - b : b - a;
        }
    }
    qsort(all, (size_t)n, sizeof(all[0]), cmp_ordered);
    memset(bad, 0, sizeof(bad[0]) * (size_t)(n_episodes > 0 ? n_episodes : 1));

    for (int a = 0; a < n; a++) {
        for (int b = a + 1; b < n && all[b].t - all[a].t <= CROSS_WINDOW_US; b++) {
            usec gap = all[b].t - all[a].t;
            if (all[a].src == all[b].src || gap < SIMULTANEOUS_US) {
                continue;
            }
            S.cross_pairs++;
            if (all[b].seq < all[a].seq) {
                S.cross_inv++;
                if (gap > S.cross_inv_max_gap) {
                    S.cross_inv_max_gap = gap;
                }
                if (S.verbose > 1) {
                    printf("  order: half %d at %.3f ms raised after half %d at %.3f ms\n",
                           all[a].src, all[a].t / 1000.0, all[b].src, all[b].t / 1000.0);
                }
                if (all[a].ep >= 0 && all[a].ep == all[b].ep) {
                    bad[all[a].ep] = true;
                }
            }
        }
    }
    for (int e = 0; e < n_episodes; e++) {
        S.ep_total[episode_kind_of[e]]++;
        S.ep_bad[episode_kind_of[e]] += bad[e];
    }
}

static void check_scenario(const struct scenario *sc, uint32_t seed) {
    char tag[64];
    snprintf(tag, sizeof(tag), "%s seed %u", sc->name, seed);

    for (int i = 0; i < N_HALVES; i++) {
        struct half *h = &S.h[i];
        const uint8_t *dk = S.d.c.src[i].keys;
        static const uint8_t none[KB_ESB_KEY_BYTES];

        /* A half on a link that barely works (flaky-left) is still retrying
         * when the run ends; only its effect on the other half is checked. */
        bool settles = sc->half_loss[i] < 0.5;

        /* No stuck keys, no missing keys. */
        if (!settles) {
            /* skip */
        } else if (h->on && S.d.on) {
            CHECK(memcmp(dk, h->p.keys, KB_ESB_KEY_BYTES) == 0,
                  "[%s] half %d: dongle key state differs from the half at the end", tag, i);
        } else {
            CHECK(memcmp(dk, none, KB_ESB_KEY_BYTES) == 0,
                  "[%s] half %d is gone but the dongle still holds keys", tag, i);
        }

        if (sc->exact) {
            CHECK(S.d.n_raised[i] == h->n_truth,
                  "[%s] half %d: %d transitions typed, %d raised", tag, i, h->n_truth,
                  S.d.n_raised[i]);
            int n = S.d.n_raised[i] < h->n_truth ? S.d.n_raised[i] : h->n_truth;
            for (int k = 0; k < n; k++) {
                if (S.d.raised[i][k].pos != h->truth[k].pos ||
                    S.d.raised[i][k].pressed != h->truth[k].pressed) {
                    CHECK(0, "[%s] half %d: transition %d out of order or wrong", tag, i, k);
                    break;
                }
            }
            CHECK(h->p.stats.snapshot_overflows == 0, "[%s] half %d: snapshot queue overflowed",
                  tag, i);
        }

        /* Battery events: each value at most once, in order; all of them
         * when nothing disruptive happened. */
        int prev = 0;
        for (int k = 0; k < S.d.n_batt_rx[i]; k++) {
            CHECK(S.d.batt_rx[i][k] > prev || (S.d.batt_rx[i][k] <= 3 && sc->n_actions),
                  "[%s] half %d: battery %d after %d (duplicate or reordered)", tag, i,
                  S.d.batt_rx[i][k], prev);
            prev = S.d.batt_rx[i][k];
        }
        if (sc->exact) {
            int pending = h->p.evt_count;
            CHECK(S.d.n_batt_rx[i] + pending == h->batt,
                  "[%s] half %d: %d battery events sent, %d received, %d pending", tag, i,
                  h->batt, S.d.n_batt_rx[i], pending);
        }

        /* Commands: each behavior once, in order; LEDs end up current. */
        prev = 0;
        for (int k = 0; k < h->n_invoke_rx; k++) {
            CHECK(h->invoke_rx[k] > prev || sc->n_actions,
                  "[%s] half %d: command %d after %d (duplicate or reordered)", tag, i,
                  h->invoke_rx[k], prev);
            prev = h->invoke_rx[k];
        }
        if (settles && h->on && S.d.on && S.d.leds_tx) {
            CHECK(h->leds == (uint8_t)S.d.leds_tx, "[%s] half %d: LEDs %d, dongle sent %d", tag,
                  i, h->leds, S.d.leds_tx);
        }

        if (h->on && S.d.on && sc->max_recovery) {
            usec took = h->recovered_at - S.last_disruption;
            CHECK(h->recovered_at >= S.last_disruption && took <= sc->max_recovery,
                  "[%s] half %d: heard again %llu ms after the disruption (limit %llu)", tag, i,
                  (unsigned long long)(took / 1000),
                  (unsigned long long)(sc->max_recovery / 1000));
            if (h->recovered_at >= S.last_disruption && took > S.worst_recovery) {
                S.worst_recovery = took;
            }
        }

        if (sc->max_attempts_per_s > 0) {
            double rate = h->attempts / (sc->duration / 1e6);
            CHECK(rate <= sc->max_attempts_per_s, "[%s] half %d: %.1f exchanges/s (limit %.1f)",
                  tag, i, rate, sc->max_attempts_per_s);
        }
    }

    if (sc->exact) {
        cross_order();
    }

    if (S.n_lat_right > 0 && sc->max_p99_right) {
        qsort(S.lat_right, (size_t)S.n_lat_right, sizeof(usec), cmp_usec);
        usec p99 = S.lat_right[(S.n_lat_right * 99) / 100];
        usec w = CCFG.reorder_window_us;
        CHECK(p99 <= sc->max_p99_right + w, "[%s] right half p99 latency %llu us > %llu", tag,
              (unsigned long long)p99, (unsigned long long)(sc->max_p99_right + w));
    }

    if (S.n_lat > 0 && (sc->max_p99 || sc->max_latency)) {
        qsort(S.lat, (size_t)S.n_lat, sizeof(usec), cmp_usec);
        usec p99 = S.lat[(S.n_lat * 99) / 100];
        usec mx = S.lat[S.n_lat - 1];
        usec w = CCFG.reorder_window_us;
        if (sc->max_p99) {
            CHECK(p99 <= sc->max_p99 + w, "[%s] p99 latency %llu us > %llu", tag,
                  (unsigned long long)p99, (unsigned long long)(sc->max_p99 + w));
        }
        if (sc->max_latency) {
            CHECK(mx <= sc->max_latency + w, "[%s] max latency %llu us > %llu", tag,
                  (unsigned long long)mx, (unsigned long long)(sc->max_latency + w));
        }
    }
}

/* Worst case over the seeds of one scenario, for --summary. */
static struct {
    usec p50, p99, max, recovery;
    double exch;
    int runs, failed;
    long cross_pairs, cross_inv;
    usec cross_inv_max_gap;
    int ep_total[EP_KINDS], ep_bad[EP_KINDS];
    usec ts_p99, ts_max;
    unsigned long forced, late;
} agg;

static void report(const struct scenario *sc, uint32_t seed, bool print) {
    usec p50 = 0, p99 = 0, mx = 0;
    if (S.n_lat > 0) {
        qsort(S.lat, (size_t)S.n_lat, sizeof(usec), cmp_usec);
        p50 = S.lat[S.n_lat / 2];
        p99 = S.lat[(S.n_lat * 99) / 100];
        mx = S.lat[S.n_lat - 1];
    }
    double secs = sc->duration / 1e6;
    double exch = (S.h[0].attempts + S.h[1].attempts) / secs / 2;
    agg.p50 = p50 > agg.p50 ? p50 : agg.p50;
    agg.p99 = p99 > agg.p99 ? p99 : agg.p99;
    agg.max = mx > agg.max ? mx : agg.max;
    agg.recovery = S.worst_recovery > agg.recovery ? S.worst_recovery : agg.recovery;
    agg.exch += exch;
    agg.runs++;
    if (S.n_ts_err > 0) {
        qsort(S.ts_err, (size_t)S.n_ts_err, sizeof(usec), cmp_usec);
        usec p = S.ts_err[(S.n_ts_err * 99) / 100], m = S.ts_err[S.n_ts_err - 1];
        agg.ts_p99 = p > agg.ts_p99 ? p : agg.ts_p99;
        agg.ts_max = m > agg.ts_max ? m : agg.ts_max;
    }
    agg.forced += S.d.c.stats.forced;
    agg.late += S.d.c.stats.late;
    agg.cross_pairs += S.cross_pairs;
    agg.cross_inv += S.cross_inv;
    if (S.cross_inv_max_gap > agg.cross_inv_max_gap) {
        agg.cross_inv_max_gap = S.cross_inv_max_gap;
    }
    for (int k = 0; k < EP_KINDS; k++) {
        agg.ep_total[k] += S.ep_total[k];
        agg.ep_bad[k] += S.ep_bad[k];
    }
    if (!print) {
        return;
    }
    printf("  %-14s seed %-3u keys %5d  latency p50 %5llu us  p99 %6llu us  max %7llu us  "
           "exchanges/s %5.1f %5.1f  hops %3u  recovery %4llu ms\n",
           sc->name, seed, S.n_lat, (unsigned long long)p50, (unsigned long long)p99,
           (unsigned long long)mx, S.h[0].attempts / secs, S.h[1].attempts / secs,
           S.d.c.stats.hops, (unsigned long long)(S.worst_recovery / 1000));
}

/* ── scenarios ────────────────────────────────────────────────────────── */

#define SEC 1000000ull
#define MS 1000ull

static const struct scenario SCENARIOS[] = {
    {
        .name = "typical",
        .what = "~100 wpm on a clean channel",
        .duration = 60 * SEC, .typing_rate = 4,
        .exact = true, .max_p99 = 2 * MS, .max_latency = 10 * MS,
    },
    {
        .name = "clean",
        .what = "very fast typing (~280 wpm, chords and rolls) on a clean channel",
        .duration = 60 * SEC, .typing_rate = 12,
        .exact = true, .max_p99 = 3 * MS, .max_latency = 15 * MS,
    },
    {
        .name = "lossy",
        .what = "10% loss each way (busy 2.4 GHz band)",
        .duration = 60 * SEC, .ul_loss = 0.10, .dl_loss = 0.10, .typing_rate = 12,
        .exact = true, .max_p99 = 6 * MS, .max_latency = 30 * MS,
    },
    {
        .name = "hostile",
        .what = "30% loss each way",
        .duration = 60 * SEC, .ul_loss = 0.30, .dl_loss = 0.30, .typing_rate = 8,
        .exact = true, .max_p99 = 10 * MS,
    },
    {
        .name = "jam",
        .what = "the dongle's channel is jammed for 5 s while typing",
        .duration = 30 * SEC, .typing_rate = 10,
        .max_recovery = 400 * MS,
        .actions = {{10 * SEC, A_JAM_DONGLE_CH, 5000}}, .n_actions = 1,
    },
    {
        .name = "half-off",
        .what = "right half loses power mid-typing, comes back 4 s later",
        .duration = 30 * SEC, .typing_rate = 10,
        .max_recovery = 500 * MS,
        /* Released within the link timeout (500 ms) plus one tick. */
        .actions = {{8 * SEC, A_HALF_OFF, 1},
                    {8 * SEC + 540 * MS, A_EXPECT_RELEASED, 1},
                    {12 * SEC, A_HALF_ON, 1}},
        .n_actions = 3,
    },
    {
        .name = "flaky-left",
        .what = "left half loses 90% of its packets each way, right half is clean",
        .duration = 30 * SEC, .typing_rate = 8, .half_loss = {0.90, 0.0},
        /* The right half's keys must not wait on a half that keeps dropping
         * out: at most a short lag wait on top of the reorder window. */
        .max_p99_right = 30 * MS,
    },
    {
        .name = "half-dies",
        .what = "left half's battery dies mid-typing and it never comes back",
        .duration = 30 * SEC, .typing_rate = 10,
        /* The right half's keys wait while the left one lags, until it times
         * out (500 ms after it was last heard); after that, the right half
         * follows the dongle's hops without losing time. */
        .max_latency = 450 * MS,
        .actions = {{8 * SEC, A_HALF_OFF, 0}, {8 * SEC + 540 * MS, A_EXPECT_RELEASED, 0}},
        .n_actions = 2,
    },
    {
        .name = "dongle-reboot",
        .what = "dongle unplugged for 2 s while typing",
        .duration = 30 * SEC, .typing_rate = 10,
        .max_recovery = 1500 * MS,
        .actions = {{9 * SEC, A_DONGLE_OFF, 0}, {11 * SEC, A_DONGLE_ON, 0}}, .n_actions = 2,
    },
    {
        .name = "late-dongle",
        .what = "halves boot first, dongle plugged in 5 s later",
        .duration = 20 * SEC, .typing_rate = 0, .dongle_starts_off = true,
        .max_recovery = 1500 * MS,
        .actions = {{5 * SEC, A_DONGLE_ON, 0}}, .n_actions = 1,
    },
    {
        .name = "idle",
        .what = "nobody types for 2 minutes (keep-alive cost, no false timeouts)",
        .duration = 120 * SEC, .typing_rate = 0,
        .exact = true, .max_attempts_per_s = 11,
    },
    {
        .name = "keymap",
        .what = "keymap patterns across the halves (layers, sticky, rolls, combo, HRM), clean",
        .duration = 60 * SEC, .typing_rate = 3, .script = SCRIPT_KEYMAP,
        .exact = true, .max_p99 = 3 * MS, .max_latency = 15 * MS,
        .max_bad_episodes_permille = 0,
    },
    {
        .name = "keymap-lossy",
        .what = "keymap patterns with 10% loss each way",
        .duration = 60 * SEC, .typing_rate = 3, .script = SCRIPT_KEYMAP,
        .ul_loss = 0.10, .dl_loss = 0.10,
        .exact = true, .max_p99 = 6 * MS, .max_latency = 30 * MS,
        .max_bad_episodes_permille = 10,
    },
    {
        .name = "keymap-hostile",
        .what = "keymap patterns with 30% loss each way",
        .duration = 60 * SEC, .typing_rate = 3, .script = SCRIPT_KEYMAP,
        .ul_loss = 0.30, .dl_loss = 0.30,
        .exact = true, .max_p99 = 10 * MS,
        .max_bad_episodes_permille = 20,
    },
    {
        .name = "keymap-jam",
        .what = "keymap patterns, the dongle's channel jammed for 1 s",
        .duration = 30 * SEC, .typing_rate = 3, .script = SCRIPT_KEYMAP,
        .exact = true, .max_recovery = 400 * MS, .max_bad_episodes_permille = -1,
        .actions = {{10 * SEC, A_JAM_DONGLE_CH, 1000}}, .n_actions = 1,
    },
    {
        .name = "outage-burst",
        .what = "loss jumps to 90% for 3 s, then back to 5%",
        .duration = 30 * SEC, .ul_loss = 0.05, .dl_loss = 0.05, .typing_rate = 10,
        .max_recovery = 1500 * MS,
        .actions = {{10 * SEC, A_LOSS, 90}, {13 * SEC, A_LOSS, 5}}, .n_actions = 2,
    },
};

int main(int argc, char **argv) {
    int seeds = 3, verbose = 0;
    bool summary = false;
    const char *only = NULL;

    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--seeds") && i + 1 < argc) {
            seeds = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--only") && i + 1 < argc) {
            only = argv[++i];
        } else if (!strcmp(argv[i], "--window") && i + 1 < argc) {
            CCFG.reorder_window_us = (uint32_t)atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--summary")) {
            summary = true;
        } else if (!strcmp(argv[i], "-v")) {
            verbose++;
        } else {
            printf("usage: sim [--seeds N] [--only NAME] [--window US] [--summary] [-v]\n\n"
                   "scenarios:\n");
            for (size_t s = 0; s < sizeof(SCENARIOS) / sizeof(SCENARIOS[0]); s++) {
                printf("  %-14s %s\n", SCENARIOS[s].name, SCENARIOS[s].what);
            }
            return 0;
        }
    }

    for (size_t s = 0; s < sizeof(SCENARIOS) / sizeof(SCENARIOS[0]); s++) {
        const struct scenario *sc = &SCENARIOS[s];
        if (only && strcmp(only, sc->name)) {
            continue;
        }
        printf("%s: %s\n", sc->name, sc->what);
        memset(&agg, 0, sizeof(agg));
        for (int seed = 1; seed <= seeds; seed++) {
            int before = check_failures;
            run(sc, (uint32_t)seed, verbose);
            check_scenario(sc, (uint32_t)seed);
            report(sc, (uint32_t)seed, !summary);
            if (check_failures != before) {
                agg.failed++;
                if (!summary) {
                    printf("  ^ failed\n");
                }
            }
        }
        int eps = 0, bad = 0;
        for (int k = 0; k < EP_KINDS; k++) {
            eps += agg.ep_total[k];
            bad += agg.ep_bad[k];
        }
        if (eps && sc->max_bad_episodes_permille >= 0 &&
            CCFG.reorder_window_us >= REORDER_WINDOW_US) {
            int before = check_failures;
            CHECK(bad * 1000 <= sc->max_bad_episodes_permille * eps,
                  "[%s] %d of %d keymap episodes had left/right swapped (limit %d per 1000)",
                  sc->name, bad, eps, sc->max_bad_episodes_permille);
            if (check_failures != before) {
                agg.failed++;
            }
        }
        if (summary) {
            char lat[96] = "";
            char rec[48] = "";
            /* Latency is only meaningful where every transition is matched. */
            if (sc->max_p99) {
                snprintf(lat, sizeof(lat), "  latency p50 %3llu us, p99 %4llu us, max %5llu us",
                         (unsigned long long)agg.p50, (unsigned long long)agg.p99,
                         (unsigned long long)agg.max);
            }
            if (sc->max_recovery) {
                snprintf(rec, sizeof(rec), "  back after %llu ms",
                         (unsigned long long)(agg.recovery / 1000));
            }
            printf("  %-14s %3d runs %s %4.1f exchanges/s per half%s%s\n", sc->name, agg.runs,
                   agg.failed ? "FAILED" : "ok    ", agg.exch / agg.runs, lat, rec);
            if (agg.cross_pairs) {
                printf("  %-14s left/right order: %ld of %ld pairs swapped", "", agg.cross_inv,
                       agg.cross_pairs);
                if (agg.cross_inv) {
                    printf(" (up to %.2f ms apart)", agg.cross_inv_max_gap / 1000.0);
                }
                printf(", late %lu; timestamp error p99 %llu us, max %llu us\n", agg.late,
                       (unsigned long long)agg.ts_p99, (unsigned long long)agg.ts_max);
            }
            if (eps) {
                printf("  %-14s episodes with a swap:", "");
                for (int k = 0; k < EP_KINDS; k++) {
                    printf(" %s %d/%d", EP_NAMES[k], agg.ep_bad[k], agg.ep_total[k]);
                }
                printf("\n");
            }
        }
    }
    return check_report("sim");
}
