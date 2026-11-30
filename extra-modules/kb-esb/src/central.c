/*
 * kb-esb, dongle side: ZMK split central transport.
 *
 * The radio listens all the time and acknowledges every good packet from the
 * RADIO interrupt. Packets are processed on the system workqueue (where ZMK
 * expects its events to be raised): the core turns each half's key bitmap
 * into press/release events and prepares that half's next acknowledgement,
 * which carries the head of its command queue.
 */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/sys/onoff.h>

#include <zmk/event_manager.h>
#include <zmk/split/central.h>
#include <zmk/split/transport/central.h>
#include <zmk/split/transport/types.h>
#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
#include <zmk/events/battery_state_changed.h>
#endif

#include "common.h"

LOG_MODULE_REGISTER(kb_esb, CONFIG_KB_ESB_LOG_LEVEL);

#define N_SOURCES CONFIG_KB_ESB_PERIPHERALS
#define TICK_MS 20

typedef struct zmk_split_transport_peripheral_event zmk_evt;
typedef struct zmk_split_transport_central_command zmk_cmd;

BUILD_ASSERT(sizeof(((zmk_evt *)0)->data) <= KB_ESB_EVT_MAX, "ZMK event does not fit a packet");
BUILD_ASSERT(sizeof(((zmk_cmd *)0)->data) <= KB_ESB_CMD_MAX, "ZMK command does not fit a packet");

/* ZMK sizes the array it passes to get_available_source_ids() by its own
 * peripheral count, which only knows about BLE and wired splits (0 here).
 * Refuse a configuration where ZMK would call it with that array. */
BUILD_ASSERT(!IS_ENABLED(CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS) ||
                 ZMK_SPLIT_CENTRAL_PERIPHERAL_COUNT >= N_SOURCES,
             "CONFIG_ZMK_SPLIT_PERIPHERAL_HID_INDICATORS is not supported with kb-esb");

static struct kb_esb_central core;
static K_MUTEX_DEFINE(core_lock);
static bool enabled;

extern struct zmk_split_transport_central kb_esb_central;

/* ── received packets ─────────────────────────────────────────────────── */

struct rx_msg {
    uint8_t pipe;
    uint8_t len;
    uint8_t data[KB_ESB_PDU_MAX];
};

K_MSGQ_DEFINE(rx_q, sizeof(struct rx_msg), 16, 4);

static void rx_work_cb(struct k_work *work);
static K_WORK_DEFINE(rx_work, rx_work_cb);

static atomic_t rx_dropped;

/* RADIO ISR context. */
static void on_rx(uint8_t pipe, const uint8_t *data, uint8_t len) {
    struct rx_msg msg = {.pipe = pipe, .len = len};
    memcpy(msg.data, data, len);
    if (k_msgq_put(&rx_q, &msg, K_NO_WAIT) < 0) {
        /* The half was acknowledged, so it will not resend this one; its
         * next packet carries the full key state again. */
        atomic_inc(&rx_dropped);
    }
    k_work_submit(&rx_work);
}

static void refresh_ack(uint8_t src) {
    uint8_t buf[KB_ESB_PDU_MAX];
    int len = kb_esb_central_build_ack(&core, src, buf, sizeof(buf));
    if (len >= 0) {
        kb_esb_radio_prx_set_ack(src, buf, (uint8_t)len);
    }
}

static void rx_work_cb(struct k_work *work) {
    struct rx_msg msg;

    while (k_msgq_get(&rx_q, &msg, K_NO_WAIT) == 0) {
        k_mutex_lock(&core_lock, K_FOREVER);
        uint32_t now = k_uptime_get_32();
        if (kb_esb_central_on_uplink(&core, msg.pipe, msg.data, msg.len, now) == 0) {
            if (kb_esb_central_tick(&core, now)) {
                /* An announced move, now that every half has been told. */
                kb_esb_radio_prx_set_channel(
                    kb_esb_channels[kb_esb_central_channel_index(&core)]);
                for (uint8_t i = 0; i < N_SOURCES; i++) {
                    refresh_ack(i);
                }
            } else {
                refresh_ack(msg.pipe);
            }
        }
        k_mutex_unlock(&core_lock);
    }
}

/* ── core callbacks (system workqueue, core_lock held) ────────────────── */

static void raise(uint8_t src, zmk_evt evt) {
    int err = zmk_split_transport_central_peripheral_event_handler(&kb_esb_central, src, evt);
    if (err < 0 && err != -ENOTSUP) {
        LOG_WRN("event type %d from half %u not handled (%d)", evt.type, src, err);
    }
}

static void on_key(void *ctx, uint8_t src, uint8_t pos, bool pressed) {
    raise(src, (zmk_evt){
                   .type = ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT,
                   .data.key_position_event = {.position = pos, .pressed = pressed},
               });
}

static void on_event(void *ctx, uint8_t src, uint8_t type, const uint8_t *body, uint8_t len) {
    zmk_evt evt = {.type = type};

    if (type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT) {
        /* Raised here rather than through ZMK's split central, whose battery
         * table is sized by the BLE/wired peripheral count (0 here) and would
         * be indexed out of bounds. */
#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
        memcpy(&evt.data, body, MIN(len, sizeof(evt.data)));
        raise_zmk_peripheral_battery_state_changed((struct zmk_peripheral_battery_state_changed){
            .source = src,
            .state_of_charge = evt.data.battery_event.level,
        });
#endif
        return;
    }

    memcpy(&evt.data, body, MIN(len, sizeof(evt.data)));
    raise(src, evt);
}

static zmk_split_transport_central_status_changed_cb_t status_cb;

static struct zmk_split_transport_status get_status(void) {
    uint8_t mask = kb_esb_central_connected_mask(&core);
    enum zmk_split_transport_connections_status conn;

    if (mask == 0) {
        conn = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_DISCONNECTED;
    } else if (mask == BIT_MASK(N_SOURCES)) {
        conn = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_ALL_CONNECTED;
    } else {
        conn = ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_SOME_CONNECTED;
    }

    return (struct zmk_split_transport_status){
        .available = true,
        .enabled = enabled,
        .connections = conn,
    };
}

static void status_work_cb(struct k_work *work) {
    if (status_cb) {
        status_cb(&kb_esb_central, get_status());
    }
}
static K_WORK_DEFINE(status_work, status_work_cb);

static void on_status(void *ctx, uint8_t src, bool up) {
    LOG_INF("half %u %s", src, up ? "connected" : "lost");
    k_work_submit(&status_work);
}

/* ── housekeeping: timeouts and channel dwell ─────────────────────────── */

static void tick_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(tick_work, tick_work_cb);

static void tick_work_cb(struct k_work *work) {
    k_mutex_lock(&core_lock, K_FOREVER);
    if (kb_esb_central_tick(&core, k_uptime_get_32())) {
        kb_esb_radio_prx_set_channel(kb_esb_channels[kb_esb_central_channel_index(&core)]);
    }
    /* A timeout flushes that half's commands; keep the acks in step. */
    for (uint8_t i = 0; i < N_SOURCES; i++) {
        refresh_ack(i);
    }
    k_mutex_unlock(&core_lock);

    atomic_val_t dropped = atomic_set(&rx_dropped, 0);
    if (dropped) {
        LOG_WRN("%ld packet(s) dropped: RX queue full", (long)dropped);
    }

    k_work_schedule(&tick_work, K_MSEC(TICK_MS));
}

/* ── ZMK API ──────────────────────────────────────────────────────────── */

static int send_command(uint8_t source, zmk_cmd cmd) {
    uint8_t len;
    bool sticky = false;

    switch (cmd.type) {
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_POLL_EVENTS:
        return 0; /* the halves always push */
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_INVOKE_BEHAVIOR:
        len = sizeof(cmd.data.invoke_behavior);
        break;
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_SET_PHYSICAL_LAYOUT:
        len = sizeof(cmd.data.set_physical_layout);
        sticky = true;
        break;
    case ZMK_SPLIT_TRANSPORT_CENTRAL_CMD_TYPE_SET_HID_INDICATORS:
        len = sizeof(cmd.data.set_hid_indicators);
        sticky = true;
        break;
    default:
        return -ENOTSUP;
    }

    k_mutex_lock(&core_lock, K_FOREVER);
    int ret = kb_esb_central_queue_cmd(&core, source, (uint8_t)cmd.type, &cmd.data, len, sticky);
    if (ret == 0 && source < N_SOURCES) {
        refresh_ack(source);
    }
    k_mutex_unlock(&core_lock);
    return ret;
}

static int get_available_source_ids(uint8_t *sources) {
    uint8_t mask = kb_esb_central_connected_mask(&core);
    int count = 0;

    for (uint8_t i = 0; i < N_SOURCES; i++) {
        if (mask & BIT(i)) {
            sources[count++] = i;
        }
    }
    return count;
}

static int set_enabled(bool en) {
    enabled = en;
    return 0;
}

static int set_status_callback(zmk_split_transport_central_status_changed_cb_t cb) {
    status_cb = cb;
    return 0;
}

static const struct zmk_split_transport_central_api api = {
    .send_command = send_command,
    .get_available_source_ids = get_available_source_ids,
    .set_enabled = set_enabled,
    .get_status = get_status,
    .set_status_callback = set_status_callback,
};

ZMK_SPLIT_TRANSPORT_CENTRAL_REGISTER(kb_esb_central, &api, CONFIG_KB_ESB_PRIORITY);

/* ── init ─────────────────────────────────────────────────────────────── */

static int kb_esb_central_init_sys(void) {
    static const struct kb_esb_central_cfg cfg = {
        .n_sources = N_SOURCES,
        .n_channels = ARRAY_SIZE(kb_esb_channels),
        .link_timeout_ms = 4 * CONFIG_KB_ESB_KEEPALIVE_MS + 100,
        .idle_timeout_ms = 3 * CONFIG_KB_ESB_IDLE_KEEPALIVE_MS + 500,
        .dwell_some_ms = 1000,
        .dwell_none_ms = 200,
    };
    static const struct kb_esb_central_ops ops = {
        .key = on_key,
        .event = on_event,
        .status = on_status,
    };
    static struct onoff_client hf_cli;

    uint32_t seed = kb_esb_seed();
    uint8_t session = (uint8_t)seed ? (uint8_t)seed : 1;
    kb_esb_central_init(&core, &cfg, &ops, session, k_uptime_get_32());

    /* Bus powered: keep the crystal the radio needs on for good. */
    struct onoff_manager *mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (mgr) {
        sys_notify_init_spinwait(&hf_cli.notify);
        (void)onoff_request(mgr, &hf_cli);
        int res;
        for (int i = 0; i < 500 && sys_notify_fetch_result(&hf_cli.notify, &res) == -EAGAIN;
             i++) {
            k_busy_wait(10);
        }
    }

    int err = kb_esb_radio_init(&kb_esb_addr, CONFIG_KB_ESB_TX_POWER);
    if (err) {
        LOG_ERR("radio init failed (%d)", err);
        return err;
    }

    for (uint8_t i = 0; i < N_SOURCES; i++) {
        refresh_ack(i);
    }
    kb_esb_radio_prx_start(BIT_MASK(N_SOURCES), kb_esb_channels[0], on_rx);
    k_work_schedule(&tick_work, K_MSEC(TICK_MS));

    LOG_INF("kb-esb dongle, %d halves, session %02x", N_SOURCES, core.session);
    return 0;
}

SYS_INIT(kb_esb_central_init_sys, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
