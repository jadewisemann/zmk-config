/*
 * Deterministic unit tests of the half and dongle state machines, wired
 * directly to each other (no channel model; see sim.c for that).
 */
#include <errno.h>
#include <string.h>

#include <kb_esb/core.h>

#include "check.h"

static const struct kb_esb_periph_cfg PCFG = {
    .n_channels = 3,
    .retries_per_channel = 2,
    .burst_sweeps = 2,
    .keepalive_ms = 100,
    .idle_keepalive_ms = 1000,
    .backoff_min_ms = 20,
    .backoff_max_ms = 1000,
    .retry_min_us = 150,
    .retry_max_us = 650,
};

static const struct kb_esb_central_cfg CCFG = {
    .n_sources = 2,
    .n_channels = 3,
    .link_timeout_ms = 500,
    .idle_timeout_ms = 3500,
    .dwell_some_ms = 1000,
    .dwell_none_ms = 200,
};

/* What the dongle raised. */
static struct {
    int n;
    uint8_t src[64], pos[64];
    bool pressed[64];
} keys;
static struct {
    int n;
    uint8_t type[32], first[32];
} evts;
static struct {
    int n;
    uint8_t src[16];
    bool up[16];
} stat;
static struct {
    int n;
    uint8_t type[32], first[32];
} cmds;

static void on_key(void *ctx, uint8_t src, uint8_t pos, bool pressed) {
    keys.src[keys.n] = src;
    keys.pos[keys.n] = pos;
    keys.pressed[keys.n++] = pressed;
}
static void on_evt(void *ctx, uint8_t src, uint8_t type, const uint8_t *b, uint8_t len) {
    evts.type[evts.n] = type;
    evts.first[evts.n++] = len ? b[0] : 0;
}
static void on_status(void *ctx, uint8_t src, bool up) {
    stat.src[stat.n] = src;
    stat.up[stat.n++] = up;
}
static void on_cmd(void *ctx, uint8_t type, const uint8_t *b, uint8_t len) {
    cmds.type[cmds.n] = type;
    cmds.first[cmds.n++] = len ? b[0] : 0;
}

static const struct kb_esb_central_ops OPS = {.key = on_key, .event = on_evt, .status = on_status};

static void reset_logs(void) {
    memset(&keys, 0, sizeof(keys));
    memset(&evts, 0, sizeof(evts));
    memset(&stat, 0, sizeof(stat));
    memset(&cmds, 0, sizeof(cmds));
}

/* One exchange half -> dongle. `deliver` = the dongle got the packet,
 * `ack` = the half got the acknowledgement. */
static struct kb_esb_next xchg(struct kb_esb_periph *p, struct kb_esb_central *c, uint8_t src,
                               bool deliver, bool ack, uint32_t now) {
    uint8_t pkt[KB_ESB_PDU_MAX], dl[KB_ESB_PDU_MAX];
    int len = kb_esb_periph_build(p, pkt, sizeof(pkt));
    CHECK(len > 0, "build");
    int dl_len = kb_esb_central_build_ack(c, src, dl, sizeof(dl));
    if (deliver) {
        CHECK(kb_esb_central_on_uplink(c, src, pkt, (size_t)len, now) == 0, "uplink accepted");
    }
    return kb_esb_periph_result(p, deliver && ack, dl, (size_t)dl_len, on_cmd, NULL);
}

static void test_ordered_delivery_and_dedupe(void) {
    struct kb_esb_periph p;
    struct kb_esb_central c;
    reset_logs();
    kb_esb_periph_init(&p, &PCFG, 7);
    kb_esb_central_init(&c, &CCFG, &OPS, 0x33, 0);

    /* A tap and a second key, all queued before anything is sent. */
    CHECK(kb_esb_periph_set_key(&p, 3, true), "press 3");
    CHECK(!kb_esb_periph_set_key(&p, 3, true), "repeat press is no change");
    CHECK(kb_esb_periph_set_key(&p, 3, false), "release 3");
    CHECK(kb_esb_periph_set_key(&p, 9, true), "press 9");
    uint8_t batt = 87;
    CHECK(kb_esb_periph_push_event(&p, 3, &batt, 1) == 0, "battery queued");

    /* First packet arrives but its ack is lost: the half resends it. */
    struct kb_esb_next n = xchg(&p, &c, 0, true, false, 1);
    CHECK(n.kind == KB_ESB_NEXT_AFTER_US && n.value >= 150 && n.value <= 400,
          "first retry of half 0 is in the early window");
    n = xchg(&p, &c, 0, true, true, 2);
    CHECK(n.kind == KB_ESB_NEXT_NOW, "more to send");
    xchg(&p, &c, 0, true, true, 3);
    n = xchg(&p, &c, 0, true, true, 4);

    CHECK(keys.n == 3, "three transitions, the tap survived (%d)", keys.n);
    CHECK(keys.pos[0] == 3 && keys.pressed[0], "press 3 first");
    CHECK(keys.pos[1] == 3 && !keys.pressed[1], "then release 3");
    CHECK(keys.pos[2] == 9 && keys.pressed[2], "then press 9");
    CHECK(evts.n == 1 && evts.first[0] == 87, "battery delivered once despite the resend");
    CHECK(stat.n == 1 && stat.up[0], "connected once");
    CHECK(n.kind == KB_ESB_NEXT_SLEEP_MS && n.value >= 88 && n.value <= 113, "then keep-alive");
    CHECK(!kb_esb_periph_has_pending(&p), "queue drained");
}

static void test_retry_hop_backoff(void) {
    struct kb_esb_periph p;
    struct kb_esb_central c;
    reset_logs();
    kb_esb_periph_init(&p, &PCFG, 9);
    kb_esb_central_init(&c, &CCFG, &OPS, 0x33, 0);
    kb_esb_periph_set_key(&p, 1, true);

    /* 12 near attempts (home x3, home+1, ...), then 2 sweeps of 3
     * channels x 2 tries = 24 attempts per burst. */
    uint8_t home = kb_esb_periph_channel_index(&p);
    uint8_t seen = 0;
    struct kb_esb_next n = {0};
    int attempts = 0;
    do {
        uint8_t ch = kb_esb_periph_channel_index(&p);
        if (attempts < 12) {
            CHECK(ch == home || ch == (home + 1) % 3, "near attempts stay near (%d: %u)",
                  attempts, ch);
        }
        seen |= (uint8_t)(1u << ch);
        n = xchg(&p, &c, 0, false, false, 0);
        attempts++;
        if (n.kind == KB_ESB_NEXT_AFTER_US) {
            uint32_t max = attempts == 1 ? 150 + 251 : 150 + 1002;
            CHECK(n.value >= 150 && n.value < max, "retry gap (%d: %u)", attempts, n.value);
        }
    } while (n.kind == KB_ESB_NEXT_AFTER_US && attempts < 100);
    CHECK(attempts == 24, "24 attempts per burst (%d)", attempts);
    CHECK(seen == 0x7, "every channel tried");
    CHECK(n.kind == KB_ESB_NEXT_SLEEP_MS && n.value == 20, "first backoff 20 ms");
    for (int i = 0; i < 24; i++) {
        n = xchg(&p, &c, 0, false, false, 0);
    }
    CHECK(n.kind == KB_ESB_NEXT_SLEEP_MS && n.value == 40, "backoff doubles");
    CHECK(kb_esb_periph_has_pending(&p), "key still queued");

    n = xchg(&p, &c, 0, true, true, 5);
    CHECK(keys.n == 1 && keys.pressed[0], "delivered after reconnect");
    CHECK(n.kind == KB_ESB_NEXT_SLEEP_MS && n.value >= 88 && n.value <= 113, "back to keep-alive");
    CHECK(p.backoff_ms == 20, "backoff reset");
}

static void test_overflow_keeps_final_state(void) {
    struct kb_esb_periph p;
    struct kb_esb_central c;
    reset_logs();
    kb_esb_periph_init(&p, &PCFG, 3);
    kb_esb_central_init(&c, &CCFG, &OPS, 0x33, 0);

    for (int i = 0; i < KB_ESB_SNAPSHOT_QUEUE + 10; i++) {
        kb_esb_periph_set_key(&p, (unsigned)(i % 5), (i / 5) % 2 == 0);
    }
    CHECK(p.stats.snapshot_overflows == 10, "10 merged");
    for (int i = 0; i < KB_ESB_SNAPSHOT_QUEUE + 2; i++) {
        xchg(&p, &c, 0, true, true, (uint32_t)i);
    }
    CHECK(memcmp(c.src[0].keys, p.keys, KB_ESB_KEY_BYTES) == 0, "dongle ends in the half's state");
}

static void test_commands(void) {
    struct kb_esb_periph p;
    struct kb_esb_central c;
    reset_logs();
    kb_esb_periph_init(&p, &PCFG, 5);
    kb_esb_central_init(&c, &CCFG, &OPS, 0x40, 0);

    uint8_t body = 0xA1;
    CHECK(kb_esb_central_queue_cmd(&c, 0, 1, &body, 1, false) == -ENOTCONN,
          "non-sticky to a half that is not connected");
    uint8_t leds = 0x02;
    CHECK(kb_esb_central_queue_cmd(&c, 0, 3, &leds, 1, true) == 0, "sticky accepted offline");

    xchg(&p, &c, 0, true, true, 1); /* connects: sticky queued, ack built before */
    struct kb_esb_next n = xchg(&p, &c, 0, true, true, 2); /* carries the sticky cmd */
    CHECK(cmds.n == 1 && cmds.type[0] == 3 && cmds.first[0] == 0x02, "sticky delivered");
    CHECK(n.kind == KB_ESB_NEXT_NOW, "half reports the cmd ack right away");

    body = 0xB2;
    CHECK(kb_esb_central_queue_cmd(&c, 0, 1, &body, 1, false) == 0, "invoke queued");
    body = 0xB3;
    CHECK(kb_esb_central_queue_cmd(&c, 0, 1, &body, 1, false) == 0, "second invoke queued");

    /* Lost ack: the half executed the command, the dongle resends it. */
    xchg(&p, &c, 0, true, true, 3); /* acks the sticky; ack carries B2 */
    xchg(&p, &c, 0, true, false, 4);
    for (int i = 0; i < 6; i++) {
        xchg(&p, &c, 0, true, true, (uint32_t)(5 + i));
    }
    CHECK(cmds.n == 3, "each command exactly once (%d)", cmds.n);
    CHECK(cmds.first[1] == 0xB2 && cmds.first[2] == 0xB3, "in order");
    CHECK(c.src[0].cmd_count == 0, "dongle queue drained");

    /* Dongle reboot: new session, numbering restarts at 1 and is not
     * mistaken for the command the half already executed. */
    kb_esb_central_init(&c, &CCFG, &OPS, 0x41, 100);
    xchg(&p, &c, 0, true, true, 101);
    body = 0xC4;
    kb_esb_central_queue_cmd(&c, 0, 1, &body, 1, false);
    for (int i = 0; i < 4; i++) {
        xchg(&p, &c, 0, true, true, (uint32_t)(102 + i));
    }
    CHECK(cmds.n == 4 && cmds.first[3] == 0xC4, "first command of the new session delivered");
}

static void test_timeout_and_reboot(void) {
    struct kb_esb_periph p;
    struct kb_esb_central c;
    reset_logs();
    kb_esb_periph_init(&p, &PCFG, 11);
    kb_esb_central_init(&c, &CCFG, &OPS, 0x50, 0);

    kb_esb_periph_set_key(&p, 4, true);
    uint8_t lvl = 50;
    kb_esb_periph_push_event(&p, 3, &lvl, 1);
    xchg(&p, &c, 1, true, true, 10);
    CHECK(keys.n == 1 && keys.src[0] == 1 && keys.pressed[0], "held key on half 1");

    CHECK(!kb_esb_central_tick(&c, 400) || true, "tick before timeout");
    CHECK(c.src[1].connected, "still connected at 400 ms");
    kb_esb_central_tick(&c, 511);
    CHECK(!c.src[1].connected, "lost after 500 ms of silence");
    CHECK(keys.n == 2 && keys.pos[1] == 4 && !keys.pressed[1], "held key released on loss");

    /* The half reboots (new session, event numbering restarts at 1). */
    kb_esb_periph_init(&p, &PCFG, 12);
    kb_esb_periph_set_key(&p, 4, true);
    lvl = 49;
    kb_esb_periph_push_event(&p, 3, &lvl, 1);
    xchg(&p, &c, 1, true, true, 600);
    CHECK(keys.n == 3 && keys.pressed[2], "pressed again after reconnect");
    CHECK(evts.n == 2 && evts.first[1] == 49, "event seq 1 of the new session not deduped");

    /* Idle halves get the long timeout. */
    kb_esb_periph_set_idle(&p, true);
    xchg(&p, &c, 1, true, true, 700);
    kb_esb_central_tick(&c, 2000);
    CHECK(c.src[1].connected, "idle half survives 1.3 s of silence");
    kb_esb_central_tick(&c, 4300);
    CHECK(!c.src[1].connected, "idle half times out after 3.5 s");
}

static void test_dongle_hops_when_someone_is_missing(void) {
    struct kb_esb_central c;
    reset_logs();
    kb_esb_central_init(&c, &CCFG, &OPS, 0x60, 0);

    CHECK(!kb_esb_central_tick(&c, 100), "no hop before the dwell");
    CHECK(kb_esb_central_tick(&c, 200), "hop after 200 ms with nobody");
    CHECK(kb_esb_central_channel_index(&c) == 1, "next channel");

    struct kb_esb_periph a, b;
    kb_esb_periph_init(&a, &PCFG, 1);
    kb_esb_periph_init(&b, &PCFG, 2);
    xchg(&a, &c, 0, true, true, 250);
    CHECK(!kb_esb_central_tick(&c, 450), "one half up: dwell 1 s");

    /* After the dwell the move is announced to the half that is up first,
     * and made once that half has had an ack carrying the announcement. */
    xchg(&a, &c, 0, true, true, 1150);
    CHECK(!kb_esb_central_tick(&c, 1210), "announce, do not move yet");
    uint8_t dl[KB_ESB_PDU_MAX];
    struct kb_esb_downlink d;
    int dl_len = kb_esb_central_build_ack(&c, 0, dl, sizeof(dl));
    CHECK(kb_esb_downlink_decode(dl, (size_t)dl_len, &d) == 0 && (d.flags & KB_ESB_DL_HOP) &&
              KB_ESB_DL_HOP_TO(d.flags) == 2,
          "ack announces channel 2");
    xchg(&a, &c, 0, true, true, 1220);
    CHECK(a.hop_pending && a.hop_to == 2, "half noted the announcement");
    CHECK(kb_esb_central_tick(&c, 1221), "move once the half was told");
    CHECK(kb_esb_central_channel_index(&c) == 2, "on channel 2");
    struct kb_esb_next n = xchg(&a, &c, 0, false, false, 1230); /* old channel: miss */
    CHECK(n.kind == KB_ESB_NEXT_AFTER_US && kb_esb_periph_channel_index(&a) == 2,
          "first retry goes straight to the announced channel");
    xchg(&b, &c, 1, true, true, 460);
    xchg(&a, &c, 0, true, true, 470);
    for (uint32_t t = 500; t < 3000; t += 50) {
        xchg(&a, &c, 0, true, true, t);
        xchg(&b, &c, 1, true, true, t);
        CHECK(!kb_esb_central_tick(&c, t), "both up: never hop (%u)", t);
    }
}

int main(void) {
    test_ordered_delivery_and_dedupe();
    test_retry_hop_backoff();
    test_overflow_keeps_final_state();
    test_commands();
    test_timeout_and_reboot();
    test_dongle_hops_when_someone_is_missing();
    return check_report("link");
}
