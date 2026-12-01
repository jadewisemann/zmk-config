/*
 * Shared by the half and dongle glue: devicetree link settings and a seed.
 */
#pragma once

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <nrfx.h>

#include <kb_esb/core.h>
#include "radio.h"

#define DT_DRV_COMPAT zmk_esb_split

BUILD_ASSERT(DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT),
             "kb-esb needs a `zmk,esb-split` node (config/devices/<id>/esb.overlay)");
BUILD_ASSERT(DT_INST_PROP_LEN(0, base_addr_0) == 4, "zmk,esb-split: base-addr-0 needs 4 bytes");
BUILD_ASSERT(DT_INST_PROP_LEN(0, base_addr_1) == 4, "zmk,esb-split: base-addr-1 needs 4 bytes");
BUILD_ASSERT(DT_INST_PROP_LEN(0, addr_prefix) == 8, "zmk,esb-split: addr-prefix needs 8 bytes");
BUILD_ASSERT(DT_INST_PROP_LEN(0, channels) >= 1 &&
                 DT_INST_PROP_LEN(0, channels) <= KB_ESB_MAX_CHANNELS,
             "zmk,esb-split: channels needs 1..8 entries");

static const struct kb_esb_radio_addr kb_esb_addr = {
    .base0 = DT_INST_PROP(0, base_addr_0),
    .base1 = DT_INST_PROP(0, base_addr_1),
    .prefix = DT_INST_PROP(0, addr_prefix),
};

static const uint8_t kb_esb_channels[] = DT_INST_PROP(0, channels);

/* The microsecond clock the protocol core measures ages and orders keys
 * with (wraps every ~71 minutes; only differences are used). ISR safe. */
static inline uint32_t kb_esb_now_us(void) {
    return (uint32_t)k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
}

/* Seed from the hardware RNG, so sessions differ across boots. Bounded
 * waits: if an entropy driver owns the RNG and its interrupt eats the
 * events, fall back to the device id and the clock. */
static inline uint32_t kb_esb_seed(void) {
    uint32_t seed = NRF_FICR->DEVICEID[0] ^ k_cycle_get_32();

    NRF_RNG->EVENTS_VALRDY = 0;
    NRF_RNG->TASKS_START = 1;
    for (int i = 0; i < 4; i++) {
        for (int t = 0; t < 1000 && !NRF_RNG->EVENTS_VALRDY; t++) {
            k_busy_wait(1);
        }
        NRF_RNG->EVENTS_VALRDY = 0;
        seed = (seed << 8) ^ (seed >> 24) ^ NRF_RNG->VALUE;
    }
    NRF_RNG->TASKS_STOP = 1;
    return seed ? seed : 1;
}
