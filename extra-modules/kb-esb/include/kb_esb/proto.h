/*
 * kb-esb wire format.
 *
 * Portable C (no Zephyr headers): the firmware and the host testbed in
 * tests/host compile the same code.
 *
 * Uplink, half -> dongle (the packet a half transmits):
 *
 *   [0] version (2 bits) | flags (6 bits: KB_ESB_UL_*)
 *   [1] session         random per boot of the half, never 0
 *   [2] cs_echo         the dongle session the half last heard (0 = none)
 *   [3] cmd_ack         sequence of the last command the half executed
 *   [4] evt_seq         sequence of the attached event (KB_ESB_UL_EVT)
 *   [5 .. 5+K)          whole key state, one bit per position
 *   [5+K]               event type          } only with KB_ESB_UL_EVT
 *   [6+K ..]            event body          }
 *
 * Downlink, dongle -> half (the payload of the dongle's acknowledgement):
 *
 *   [0] version | flags (KB_ESB_DL_*; bits 3..5 = channel index of a hop)
 *   [1] session         random per boot of the dongle, never 0
 *   [2] cmd_seq         sequence of the attached command (KB_ESB_DL_CMD)
 *   [3]                 command type        } only with KB_ESB_DL_CMD
 *   [4 ..]              command body        }
 *
 * The key state is the whole bitmap, never an individual transition, so a
 * duplicate packet is harmless and any packet that gets through repairs the
 * dongle's view of that half. Events and commands carry sequence numbers
 * scoped to the sender's session, so retransmissions are dropped and a
 * reboot on either side resets the bookkeeping instead of confusing it.
 */
#ifndef KB_ESB_PROTO_H
#define KB_ESB_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef CONFIG_KB_ESB_KEY_BYTES
#define KB_ESB_KEY_BYTES CONFIG_KB_ESB_KEY_BYTES
#else
#define KB_ESB_KEY_BYTES 8
#endif

#define KB_ESB_PROTO_VERSION 1

/* Largest radio payload (the LENGTH field of the on-air packet). */
#define KB_ESB_PDU_MAX 64

#define KB_ESB_UL_HDR 5
#define KB_ESB_DL_HDR 3

/* Largest event / command body that fits in one packet. */
#define KB_ESB_EVT_MAX (KB_ESB_PDU_MAX - KB_ESB_UL_HDR - KB_ESB_KEY_BYTES - 1)
#define KB_ESB_CMD_MAX (KB_ESB_PDU_MAX - KB_ESB_DL_HDR - 1)

#define KB_ESB_MAX_POSITIONS (KB_ESB_KEY_BYTES * 8)

/* Uplink flags */
#define KB_ESB_UL_EVT KB_ESB_BIT(0)  /* an event follows the key state */
#define KB_ESB_UL_IDLE KB_ESB_BIT(1) /* half is idle: slow keep-alive, longer timeout */

/* Downlink flags */
#define KB_ESB_DL_CMD KB_ESB_BIT(0)  /* a command follows */
#define KB_ESB_DL_MORE KB_ESB_BIT(1) /* more commands queued: poll again right away */
#define KB_ESB_DL_HOP KB_ESB_BIT(2)  /* the dongle is moving to channel index KB_ESB_DL_HOP_TO */
#define KB_ESB_DL_HOP_SHIFT 3
#define KB_ESB_DL_HOP_TO(flags) (((flags) >> KB_ESB_DL_HOP_SHIFT) & 0x7)

#define KB_ESB_BIT(n) ((uint8_t)(1u << (n)))

struct kb_esb_uplink {
    uint8_t flags;
    uint8_t session;
    uint8_t cs_echo;
    uint8_t cmd_ack;
    uint8_t evt_seq;
    uint8_t keys[KB_ESB_KEY_BYTES];
    uint8_t evt_type;
    uint8_t evt_len;
    uint8_t evt[KB_ESB_EVT_MAX];
};

struct kb_esb_downlink {
    uint8_t flags;
    uint8_t session;
    uint8_t cmd_seq;
    uint8_t cmd_type;
    uint8_t cmd_len;
    uint8_t cmd[KB_ESB_CMD_MAX];
};

/* Return the encoded length, or a negative errno. */
int kb_esb_uplink_encode(const struct kb_esb_uplink *ul, uint8_t *buf, size_t cap);
int kb_esb_downlink_encode(const struct kb_esb_downlink *dl, uint8_t *buf, size_t cap);

/* Return 0, or -EINVAL for anything malformed (never reads past len). */
int kb_esb_uplink_decode(const uint8_t *buf, size_t len, struct kb_esb_uplink *ul);
int kb_esb_downlink_decode(const uint8_t *buf, size_t len, struct kb_esb_downlink *dl);

static inline bool kb_esb_key_get(const uint8_t *keys, unsigned pos) {
    return (keys[pos / 8] >> (pos % 8)) & 1u;
}

static inline void kb_esb_key_set(uint8_t *keys, unsigned pos, bool pressed) {
    if (pressed) {
        keys[pos / 8] |= KB_ESB_BIT(pos % 8);
    } else {
        keys[pos / 8] &= (uint8_t)~KB_ESB_BIT(pos % 8);
    }
}

/* Wrap-safe "a is at or after b" for millisecond timestamps. */
static inline bool kb_esb_time_reached(uint32_t now, uint32_t deadline) {
    return (int32_t)(now - deadline) >= 0;
}

/* Spread a seed over all 32 bits (murmur3 finalizer): xorshift's first
 * outputs from small or similar seeds are small and similar. */
static inline uint32_t kb_esb_mix(uint32_t x) {
    x ^= x >> 16;
    x *= 0x85EBCA6Bu;
    x ^= x >> 13;
    x *= 0xC2B2AE35u;
    x ^= x >> 16;
    return x;
}

/* Small PRNG (xorshift32) for retry jitter and session ids. */
static inline uint32_t kb_esb_rand(uint32_t *state) {
    uint32_t x = *state ? *state : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

#endif /* KB_ESB_PROTO_H */
