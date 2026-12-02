/*
 * kb-esb, half side: ZMK split peripheral transport.
 *
 * ZMK hands key/sensor/battery/input events to report_event() on the system
 * workqueue; they go into the protocol core and wake the radio thread, which
 * runs exchanges until the core has nothing left to send and then sleeps
 * until the next event or keep-alive. Commands from the dongle come back in
 * the acknowledgements and are executed on the system workqueue.
 */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/init.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/sys/onoff.h>

#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/split/transport/peripheral.h>
#include <zmk/split/transport/types.h>

#include "common.h"

LOG_MODULE_REGISTER(kb_esb, CONFIG_KB_ESB_LOG_LEVEL);

#define PERIPHERAL_ID CONFIG_KB_ESB_PERIPHERAL_ID

typedef struct zmk_split_transport_peripheral_event zmk_evt;
typedef struct zmk_split_transport_central_command zmk_cmd;

BUILD_ASSERT(sizeof(((zmk_evt *)0)->data) <= KB_ESB_EVT_MAX, "ZMK event does not fit a packet");
BUILD_ASSERT(sizeof(((zmk_cmd *)0)->data) <= KB_ESB_CMD_MAX, "ZMK command does not fit a packet");

static struct kb_esb_periph core;
static K_MUTEX_DEFINE(core_lock);
static K_SEM_DEFINE(kick, 0, 1);

static bool enabled;
static atomic_t want_hfxo;  /* ZMK is active: keep the crystal up */
static atomic_t asleep;     /* ZMK is going to deep sleep: radio stays off */
static bool connected;      /* radio thread's copy, for status changes */

/* ── commands from the dongle ─────────────────────────────────────────── */

K_MSGQ_DEFINE(cmd_q, sizeof(zmk_cmd), 4, 4);

static void cmd_work_cb(struct k_work *work);
static K_WORK_DEFINE(cmd_work, cmd_work_cb);

/* Registered below, once its API exists. */
extern struct zmk_split_transport_peripheral kb_esb_peripheral;

static void cmd_work_cb(struct k_work *work) {
    zmk_cmd cmd;
    while (k_msgq_get(&cmd_q, &cmd, K_NO_WAIT) == 0) {
        zmk_split_transport_peripheral_command_handler(&kb_esb_peripheral, cmd);
    }
}

/* Called by the core, from the radio thread with core_lock held. */
static void on_cmd(void *ctx, uint8_t type, const uint8_t *body, uint8_t len) {
    zmk_cmd cmd = {.type = type};
    memcpy(&cmd.data, body, MIN(len, sizeof(cmd.data)));
    if (k_msgq_put(&cmd_q, &cmd, K_NO_WAIT) < 0) {
        LOG_WRN("command queue full, dropped command type %u", type);
    }
    k_work_submit(&cmd_work);
}

/* ── status ───────────────────────────────────────────────────────────── */

static zmk_split_transport_peripheral_status_changed_cb_t status_cb;

static struct zmk_split_transport_status get_status(void) {
    return (struct zmk_split_transport_status){
        .available = true,
        .enabled = enabled,
        .connections = connected ? ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_ALL_CONNECTED
                                 : ZMK_SPLIT_TRANSPORT_CONNECTIONS_STATUS_DISCONNECTED,
    };
}

static void status_work_cb(struct k_work *work) {
    if (status_cb) {
        status_cb(&kb_esb_peripheral, get_status());
    }
}
static K_WORK_DEFINE(status_work, status_work_cb);

/* ── ZMK API ──────────────────────────────────────────────────────────── */

static ssize_t evt_size(enum zmk_split_transport_peripheral_event_type type) {
    switch (type) {
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_SENSOR_EVENT:
        return sizeof(((zmk_evt *)0)->data.sensor_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_INPUT_EVENT:
        return sizeof(((zmk_evt *)0)->data.input_event);
    case ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_BATTERY_EVENT:
        return sizeof(((zmk_evt *)0)->data.battery_event);
    default:
        return -ENOTSUP;
    }
}

static int report_event(const zmk_evt *event) {
    bool wake = false;
    int ret = 0;

    k_mutex_lock(&core_lock, K_FOREVER);
    if (event->type == ZMK_SPLIT_TRANSPORT_PERIPHERAL_EVENT_TYPE_KEY_POSITION_EVENT) {
        if (event->data.key_position_event.position >= KB_ESB_MAX_POSITIONS) {
            ret = -EINVAL;
        } else {
            wake = kb_esb_periph_set_key(&core, event->data.key_position_event.position,
                                         event->data.key_position_event.pressed,
                                         kb_esb_now_us());
        }
    } else {
        ssize_t size = evt_size(event->type);
        ret = size < 0 ? (int)size
                       : kb_esb_periph_push_event(&core, (uint8_t)event->type, &event->data,
                                                  (uint8_t)size);
        wake = ret == 0;
    }
    k_mutex_unlock(&core_lock);

    if (wake) {
        k_sem_give(&kick);
    }
    return ret;
}

static int set_enabled(bool en) {
    enabled = en;
    k_sem_give(&kick);
    return 0;
}

static int set_status_callback(zmk_split_transport_peripheral_status_changed_cb_t cb) {
    status_cb = cb;
    return 0;
}

static const struct zmk_split_transport_peripheral_api api = {
    .report_event = report_event,
    .set_enabled = set_enabled,
    .get_status = get_status,
    .set_status_callback = set_status_callback,
};

ZMK_SPLIT_TRANSPORT_PERIPHERAL_REGISTER(kb_esb_peripheral, &api, CONFIG_KB_ESB_PRIORITY);

/* ── 32 MHz crystal ───────────────────────────────────────────────────── */

static struct onoff_manager *hf_mgr;
static struct onoff_client hf_cli;
static bool hf_on;

static void hfxo_set(bool on) {
    if (on == hf_on || hf_mgr == NULL) {
        return;
    }
    if (on) {
        int res;
        sys_notify_init_spinwait(&hf_cli.notify);
        if (onoff_request(hf_mgr, &hf_cli) < 0) {
            return;
        }
        /* ~0.3 ms typical; give up waiting after 5 ms and try anyway. */
        for (int i = 0; i < 500 && sys_notify_fetch_result(&hf_cli.notify, &res) == -EAGAIN;
             i++) {
            k_busy_wait(10);
        }
        hf_on = true;
    } else {
        onoff_release(hf_mgr);
        hf_on = false;
    }
}

/* ── radio thread ─────────────────────────────────────────────────────── */

static void radio_thread(void *a, void *b, void *c) {
    uint8_t pkt[KB_ESB_PDU_MAX];
    uint8_t ack[KB_ESB_PDU_MAX];
    struct kb_esb_next next;

    k_mutex_lock(&core_lock, K_FOREVER);
    next = kb_esb_periph_idle_next(&core);
    k_mutex_unlock(&core_lock);

    for (;;) {
        switch (next.kind) {
        case KB_ESB_NEXT_NOW:
            break;
        case KB_ESB_NEXT_AFTER_US:
            k_sleep(K_USEC(next.value));
            break;
        case KB_ESB_NEXT_SLEEP_MS:
            hfxo_set(atomic_get(&want_hfxo) && !atomic_get(&asleep));
            (void)k_sem_take(&kick, K_MSEC(next.value));
            break;
        }

        if (!enabled || atomic_get(&asleep)) {
            hfxo_set(false);
            next = (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, 1000};
            continue;
        }

        hfxo_set(true);

        k_mutex_lock(&core_lock, K_FOREVER);
        int len = kb_esb_periph_build(&core, pkt, sizeof(pkt), kb_esb_now_us());
        uint8_t ch = kb_esb_channels[kb_esb_periph_channel_index(&core)];
        k_mutex_unlock(&core_lock);

        if (len < 0) {
            LOG_ERR("build failed (%d)", len);
            next = (struct kb_esb_next){KB_ESB_NEXT_SLEEP_MS, 1000};
            continue;
        }

        int ret = kb_esb_radio_ptx_exchange(PERIPHERAL_ID, ch, pkt, (uint8_t)len, ack,
                                            sizeof(ack));

        k_mutex_lock(&core_lock, K_FOREVER);
        next = kb_esb_periph_result(&core, ret >= 0, ack, ret >= 0 ? (size_t)ret : 0, on_cmd,
                                    NULL);
        bool now_connected = core.connected;
        k_mutex_unlock(&core_lock);

        if (now_connected != connected) {
            connected = now_connected;
            LOG_INF("dongle %s", connected ? "connected" : "lost");
            k_work_submit(&status_work);
        }
    }
}

K_THREAD_STACK_DEFINE(radio_stack, CONFIG_KB_ESB_THREAD_STACK_SIZE);
static struct k_thread radio_thread_data;

/* ── diagnostics: link counters in the log every few seconds ──────────── */

#define STATS_EVERY_MS 2000

static void stats_work_cb(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(stats_work, stats_work_cb);

static void stats_work_cb(struct k_work *work) {
    static uint32_t last_att, last_ack, last_noack, last_bad;

    k_mutex_lock(&core_lock, K_FOREVER);
    uint32_t att = core.stats.attempts, ack = core.stats.acked;
    uint8_t ch = kb_esb_periph_channel_index(&core);
    bool up = core.connected;
    k_mutex_unlock(&core_lock);

    uint32_t noack = kb_esb_radio_stats.ptx_no_ack, bad = kb_esb_radio_stats.ptx_bad_ack;
    LOG_INF("%s, ch %u: %u attempts, %u acked, %u no ack, %u bad ack (last %d s)",
            up ? "up" : "down", ch, att - last_att, ack - last_ack, noack - last_noack,
            bad - last_bad, STATS_EVERY_MS / 1000);
    last_att = att;
    last_ack = ack;
    last_noack = noack;
    last_bad = bad;
    k_work_schedule(&stats_work, K_MSEC(STATS_EVERY_MS));
}

/* ── activity ─────────────────────────────────────────────────────────── */

static int on_activity(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    bool idle = ev->state != ZMK_ACTIVITY_ACTIVE;
    k_mutex_lock(&core_lock, K_FOREVER);
    kb_esb_periph_set_idle(&core, idle);
    k_mutex_unlock(&core_lock);

    atomic_set(&want_hfxo, IS_ENABLED(CONFIG_KB_ESB_HFXO_WHILE_ACTIVE) && !idle);
    atomic_set(&asleep, ev->state == ZMK_ACTIVITY_SLEEP);
    k_sem_give(&kick);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(kb_esb_activity, on_activity);
ZMK_SUBSCRIPTION(kb_esb_activity, zmk_activity_state_changed);

/* ── init ─────────────────────────────────────────────────────────────── */

static int kb_esb_peripheral_init(void) {
    static const struct kb_esb_periph_cfg cfg = {
        .slot = PERIPHERAL_ID,
        .n_channels = ARRAY_SIZE(kb_esb_channels),
        .retries_per_channel = CONFIG_KB_ESB_RETRIES_PER_CHANNEL,
        .burst_sweeps = CONFIG_KB_ESB_BURST_SWEEPS,
        .keepalive_ms = CONFIG_KB_ESB_KEEPALIVE_MS,
        .idle_keepalive_ms = CONFIG_KB_ESB_IDLE_KEEPALIVE_MS,
        .backoff_min_ms = 20,
        .backoff_max_ms = CONFIG_KB_ESB_BACKOFF_MAX_MS,
        .retry_min_us = 150,
        .retry_max_us = 650,
    };

    kb_esb_periph_init(&core, &cfg, kb_esb_seed());
    atomic_set(&want_hfxo, IS_ENABLED(CONFIG_KB_ESB_HFXO_WHILE_ACTIVE));

    hf_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (hf_mgr == NULL) {
        LOG_ERR("no HF clock manager");
    }

    int err = kb_esb_radio_init(&kb_esb_addr, CONFIG_KB_ESB_TX_POWER);
    if (err) {
        LOG_ERR("radio init failed (%d)", err);
        return err;
    }

    k_thread_create(&radio_thread_data, radio_stack, K_THREAD_STACK_SIZEOF(radio_stack),
                    radio_thread, NULL, NULL, NULL, CONFIG_KB_ESB_THREAD_PRIORITY, 0, K_NO_WAIT);
    k_thread_name_set(&radio_thread_data, "kb_esb");
    if (IS_ENABLED(CONFIG_LOG)) {
        k_work_schedule(&stats_work, K_MSEC(STATS_EVERY_MS));
    }

    LOG_INF("kb-esb half %d, session %02x, %d channels", PERIPHERAL_ID, core.session,
            (int)ARRAY_SIZE(kb_esb_channels));
    return 0;
}

SYS_INIT(kb_esb_peripheral_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
