/*
 * Wire format: round trips, rejection of malformed packets, and a fuzz pass
 * (run under AddressSanitizer / UBSan by CMakeLists.txt).
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <kb_esb/proto.h>

#include "check.h"

static void test_uplink_roundtrip(void) {
    struct kb_esb_uplink in = {
        .flags = KB_ESB_UL_EVT | KB_ESB_UL_IDLE | KB_ESB_UL_MORE,
        .session = 0x5A,
        .age = 0xBEEF,
        .cs_echo = 0xC3,
        .cmd_ack = 7,
        .evt_seq = 200,
        .evt_type = 3,
        .evt_len = KB_ESB_EVT_MAX,
    };
    for (int i = 0; i < KB_ESB_KEY_BYTES; i++) {
        in.keys[i] = (uint8_t)(0x11 * i);
    }
    for (int i = 0; i < KB_ESB_EVT_MAX; i++) {
        in.evt[i] = (uint8_t)(255 - i);
    }

    uint8_t buf[KB_ESB_PDU_MAX];
    int len = kb_esb_uplink_encode(&in, buf, sizeof(buf));
    CHECK(len == KB_ESB_PDU_MAX, "full uplink uses the whole PDU (%d)", len);

    struct kb_esb_uplink out;
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &out) == 0, "decode");
    CHECK(out.flags == in.flags && out.session == in.session && out.cs_echo == in.cs_echo &&
              out.cmd_ack == in.cmd_ack && out.evt_seq == in.evt_seq && out.age == 0xBEEF &&
              out.evt_type == in.evt_type && out.evt_len == in.evt_len,
          "header fields survive");
    CHECK(memcmp(out.keys, in.keys, KB_ESB_KEY_BYTES) == 0, "keys survive");
    CHECK(memcmp(out.evt, in.evt, in.evt_len) == 0, "event body survives");

    /* Without an event the packet is header + keys only. */
    in.flags = 0;
    len = kb_esb_uplink_encode(&in, buf, sizeof(buf));
    CHECK(len == KB_ESB_UL_HDR + KB_ESB_KEY_BYTES, "keys-only length");
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &out) == 0 && out.evt_len == 0, "keys-only");
}

static void test_downlink_roundtrip(void) {
    struct kb_esb_downlink in = {
        .flags = KB_ESB_DL_CMD | KB_ESB_DL_MORE,
        .session = 9,
        .cmd_seq = 42,
        .cmd_type = 1,
        .cmd_len = KB_ESB_CMD_MAX,
    };
    for (int i = 0; i < KB_ESB_CMD_MAX; i++) {
        in.cmd[i] = (uint8_t)i;
    }

    uint8_t buf[KB_ESB_PDU_MAX];
    int len = kb_esb_downlink_encode(&in, buf, sizeof(buf));
    CHECK(len == KB_ESB_PDU_MAX, "full downlink uses the whole PDU (%d)", len);

    struct kb_esb_downlink out;
    CHECK(kb_esb_downlink_decode(buf, (size_t)len, &out) == 0, "decode");
    CHECK(out.flags == in.flags && out.session == 9 && out.cmd_seq == 42 && out.cmd_type == 1 &&
              out.cmd_len == KB_ESB_CMD_MAX && memcmp(out.cmd, in.cmd, KB_ESB_CMD_MAX) == 0,
          "downlink survives");
}

static void test_rejects(void) {
    uint8_t buf[KB_ESB_PDU_MAX + 8] = {0};
    struct kb_esb_uplink ul;
    struct kb_esb_downlink dl;

    /* Valid keys-only uplink to mutate. */
    struct kb_esb_uplink base = {.session = 1};
    int len = kb_esb_uplink_encode(&base, buf, sizeof(buf));
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &ul) == 0, "baseline decodes");

    CHECK(kb_esb_uplink_decode(buf, (size_t)len - 1, &ul) == -EINVAL, "short uplink");
    CHECK(kb_esb_uplink_decode(buf, (size_t)len + 1, &ul) == -EINVAL,
          "trailing byte without the event flag");
    buf[1] = 0;
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &ul) == -EINVAL, "session 0 is invalid");
    buf[1] = 1;
    buf[0] = (uint8_t)((KB_ESB_PROTO_VERSION + 1) << 6);
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &ul) == -EINVAL, "wrong version");
    buf[0] = (uint8_t)((KB_ESB_PROTO_VERSION << 6) | KB_ESB_UL_EVT);
    CHECK(kb_esb_uplink_decode(buf, (size_t)len, &ul) == -EINVAL, "event flag, no event");
    CHECK(kb_esb_uplink_decode(buf, KB_ESB_PDU_MAX + 1, &ul) == -EINVAL, "oversized");

    CHECK(kb_esb_downlink_decode(buf, 2, &dl) == -EINVAL, "short downlink");

    struct kb_esb_uplink big = {.flags = KB_ESB_UL_EVT, .session = 1, .evt_len = KB_ESB_EVT_MAX + 1};
    CHECK(kb_esb_uplink_encode(&big, buf, sizeof(buf)) == -EINVAL, "event too big to encode");
    struct kb_esb_uplink bad_flags = {.flags = 0x40, .session = 1};
    CHECK(kb_esb_uplink_encode(&bad_flags, buf, sizeof(buf)) == -EINVAL, "flags overflow");
    uint8_t small[4];
    CHECK(kb_esb_uplink_encode(&base, small, sizeof(small)) == -EINVAL, "buffer too small");
}

static void test_fuzz(void) {
    uint32_t rng = 12345;
    unsigned accepted = 0;

    for (int i = 0; i < 200000; i++) {
        size_t len = kb_esb_rand(&rng) % (KB_ESB_PDU_MAX + 4);
        uint8_t *buf = malloc(len ? len : 1); /* exact size: ASan catches overreads */
        for (size_t j = 0; j < len; j++) {
            buf[j] = (uint8_t)kb_esb_rand(&rng);
        }
        if (len && (kb_esb_rand(&rng) & 1)) {
            buf[0] = (uint8_t)((KB_ESB_PROTO_VERSION << 6) | (buf[0] & 0x3F));
        }

        struct kb_esb_uplink ul;
        struct kb_esb_downlink dl;
        if (kb_esb_uplink_decode(buf, len, &ul) == 0) {
            accepted++;
            uint8_t again[KB_ESB_PDU_MAX];
            int n = kb_esb_uplink_encode(&ul, again, sizeof(again));
            CHECK(n == (int)len && memcmp(again, buf, len) == 0,
                  "accepted uplink re-encodes to the same bytes");
        }
        if (kb_esb_downlink_decode(buf, len, &dl) == 0) {
            accepted++;
            uint8_t again[KB_ESB_PDU_MAX];
            int n = kb_esb_downlink_encode(&dl, again, sizeof(again));
            CHECK(n == (int)len && memcmp(again, buf, len) == 0,
                  "accepted downlink re-encodes to the same bytes");
        }
        free(buf);
    }
    CHECK(accepted > 1000, "fuzz reached the accepting paths (%u)", accepted);
}

int main(void) {
    test_uplink_roundtrip();
    test_downlink_roundtrip();
    test_rejects();
    test_fuzz();
    return check_report("proto");
}
