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
 *   sim [--seeds N] [--only NAME] [--summary] [-v]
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

static const struct kb_esb_central_cfg CCFG = {
    .n_sources = N_HALVES,
    .n_channels = N_CH,
    .link_timeout_ms = 4 * 100 + 100,
    .idle_timeout_ms = 3 * 1000 + 500,
    .dwell_some_ms = 1000,
    .dwell_none_ms = 200,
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
    double typing_rate; /* 0 = no typing (idle) */
    bool dongle_starts_off;
    bool exact;          /* every transition must arrive, in order */
    usec max_p99;        /* latency bounds (0 = unchecked) */
    usec max_latency;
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
};

struct key_action {
    usec t;
    uint8_t pos;
    bool pressed;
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

    unsigned long attempts;
    usec last_heard; /* last time the dongle got a packet from it */
    usec recovered_at; /* first time it was heard after the last disruption */
};

struct dongle {
    bool on;
    struct kb_esb_central c;
    uint8_t session;
    usec next_tick;

    struct trans raised[N_HALVES][MAX_LOG];
    int n_raised[N_HALVES];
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
};

static struct sim S;

static double frand(void) { return (kb_esb_rand(&S.rng) & 0xFFFFFF) / (double)0x1000000; }

static uint32_t now_ms(void) { return (uint32_t)(S.now / 1000); }

/* ── dongle callbacks ─────────────────────────────────────────────────── */

static void d_key(void *ctx, uint8_t src, uint8_t pos, bool pressed) {
    struct dongle *d = &S.d;
    struct half *h = &S.h[src];

    if (d->n_raised[src] < MAX_LOG) {
        d->raised[src][d->n_raised[src]++] = (struct trans){pos, pressed, S.now};
    }
    /* Latency: match against the half's next unmatched transition. */
    if (h->matched < h->n_truth && h->truth[h->matched].pos == pos &&
        h->truth[h->matched].pressed == pressed) {
        S.lat[S.n_lat++] = S.now - h->truth[h->matched].t;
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

static void half_set_key(struct half *h, uint8_t pos, bool pressed) {
    if (!h->on) {
        return;
    }
    if (kb_esb_periph_set_key(&h->p, pos, pressed) && h->n_truth < MAX_LOG) {
        h->truth[h->n_truth++] = (struct trans){pos, pressed, S.now};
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
            uint8_t pos = (uint8_t)(h->id * KEYS_PER_HALF + k);
            h->script[h->n_script++] = (struct key_action){t, pos, true};
            h->script[h->n_script++] = (struct key_action){t + hold, pos, false};
            held_until[k] = t + hold + 1000;
        }
        /* Exponential gaps, sometimes very short (rolls, chords). */
        double gap = -1.0 / rate_hz * log(1.0 - frand() * 0.999);
        t += (usec)(gap * 1e6) + 500;
    }
    qsort(h->script, (size_t)h->n_script, sizeof(h->script[0]), cmp_action);
}

/* ── radio ────────────────────────────────────────────────────────────── */

static bool jammed(uint8_t ch) { return S.jam_ch == ch && S.now < S.jam_until; }

static void start_exchange(struct half *h) {
    h->len = kb_esb_periph_build(&h->p, h->pkt, sizeof(h->pkt));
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

static void finish_exchange(struct half *h) {
    struct dongle *d = &S.d;
    uint8_t ack[KB_ESB_PDU_MAX];
    int ack_len = 0;
    bool acked = false;

    h->busy = false;
    bool heard = d->on && kb_esb_central_channel_index(&d->c) == h->ch && !jammed(h->ch) &&
                 !h->collided && frand() >= S.ul_loss;
    if (heard) {
        /* The dongle acknowledges with what it had prepared before this
         * packet, then processes it (as the ISR / workqueue split does). */
        ack_len = kb_esb_central_build_ack(&d->c, (uint8_t)h->id, ack, sizeof(ack));
        CHECK(kb_esb_central_on_uplink(&d->c, (uint8_t)h->id, h->pkt, (size_t)h->len, now_ms()) ==
                  0,
              "[%s] dongle rejected a valid packet", S.sc->name);
        kb_esb_central_tick(&d->c, now_ms()); /* as src/central.c does */
        h->last_heard = S.now;
        if (h->recovered_at < S.last_disruption) {
            h->recovered_at = S.now;
        }
        acked = !jammed(h->ch) && frand() >= S.dl_loss;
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
                h->truth[h->n_truth++] = (struct trans){(uint8_t)pos, false, S.now};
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
    S.lat = lat_buf;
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
        make_script(h, typing_end, sc->typing_rate);
        half_boot(h);
        h->next_batt = 1000000 + (usec)i * 300000;
    }
    S.d.session = (uint8_t)seed;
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
                half_set_key(h, h->script[h->script_i].pos, h->script[h->script_i].pressed);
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

static void check_scenario(const struct scenario *sc, uint32_t seed) {
    char tag[64];
    snprintf(tag, sizeof(tag), "%s seed %u", sc->name, seed);

    for (int i = 0; i < N_HALVES; i++) {
        struct half *h = &S.h[i];
        const uint8_t *dk = S.d.c.src[i].keys;
        static const uint8_t none[KB_ESB_KEY_BYTES];

        /* No stuck keys, no missing keys. */
        if (h->on && S.d.on) {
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
        if (h->on && S.d.on && S.d.leds_tx) {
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

    if (S.n_lat > 0 && (sc->max_p99 || sc->max_latency)) {
        qsort(S.lat, (size_t)S.n_lat, sizeof(usec), cmp_usec);
        usec p99 = S.lat[(S.n_lat * 99) / 100];
        usec mx = S.lat[S.n_lat - 1];
        if (sc->max_p99) {
            CHECK(p99 <= sc->max_p99, "[%s] p99 latency %llu us > %llu", tag,
                  (unsigned long long)p99, (unsigned long long)sc->max_p99);
        }
        if (sc->max_latency) {
            CHECK(mx <= sc->max_latency, "[%s] max latency %llu us > %llu", tag,
                  (unsigned long long)mx, (unsigned long long)sc->max_latency);
        }
    }
}

/* Worst case over the seeds of one scenario, for --summary. */
static struct {
    usec p50, p99, max, recovery;
    double exch;
    int runs, failed;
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
        .name = "half-dies",
        .what = "left half's battery dies mid-typing and it never comes back",
        .duration = 30 * SEC, .typing_rate = 10,
        .max_p99 = 3 * MS, /* the right half follows the dongle's hops */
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
        } else if (!strcmp(argv[i], "--summary")) {
            summary = true;
        } else if (!strcmp(argv[i], "-v")) {
            verbose++;
        } else {
            printf("usage: sim [--seeds N] [--only NAME] [--summary] [-v]\n\nscenarios:\n");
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
        }
    }
    return check_report("sim");
}
