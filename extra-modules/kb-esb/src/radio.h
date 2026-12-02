/*
 * kb-esb radio driver: the nRF52 RADIO peripheral, driven directly.
 *
 * On air: Nordic proprietary 2 Mbit mode, 16-bit preamble, 5-byte address
 * (4-byte base + 1-byte prefix per peripheral id), 8-bit length field,
 * whitening, CRC-16 over address and payload, fast (40 us) ramp-up.
 *
 * Half (PTX): kb_esb_radio_ptx_exchange() sends one packet and listens for
 * the acknowledgement, polling the radio from the calling thread. The
 * TX -> RX turnaround is a hardware shortcut, so thread scheduling never
 * sits on the time-critical path.
 *
 * Dongle (PRX): the radio listens continuously. The RADIO interrupt checks
 * each packet's CRC and address match and starts the acknowledgement, which
 * carries the payload last set with kb_esb_radio_prx_set_ack() for that
 * peripheral id. Received packets are handed to a callback in ISR context.
 */
#pragma once

#include <stdint.h>

struct kb_esb_radio_addr {
    uint8_t base0[4];
    uint8_t base1[4];
    uint8_t prefix[8];
};

/* Diagnostics, cumulative since boot (read without locking; approximate). */
struct kb_esb_radio_stats {
    uint32_t ptx_no_ack;    /* half: nothing heard back in time */
    uint32_t ptx_bad_ack;   /* half: something heard, but bad CRC / length, or radio stuck */
    uint32_t prx_ok[8];     /* dongle: good packets per pipe (each one acknowledged) */
    uint32_t prx_crc_err;   /* dongle: packets with an address match but a bad CRC */
};

extern struct kb_esb_radio_stats kb_esb_radio_stats;

int kb_esb_radio_init(const struct kb_esb_radio_addr *addr, int8_t tx_power_dbm);

/* Half. Returns the acknowledgement length (>= 0) or -ETIMEDOUT / -EIO. */
int kb_esb_radio_ptx_exchange(uint8_t pipe, uint8_t rf_channel, const uint8_t *tx,
                              uint8_t tx_len, uint8_t *ack, uint8_t ack_cap);

/* Dongle. */
typedef void (*kb_esb_radio_rx_cb)(uint8_t pipe, const uint8_t *data, uint8_t len);

int kb_esb_radio_prx_start(uint8_t pipe_mask, uint8_t rf_channel, kb_esb_radio_rx_cb cb);
void kb_esb_radio_prx_set_ack(uint8_t pipe, const uint8_t *data, uint8_t len);
void kb_esb_radio_prx_set_channel(uint8_t rf_channel);
