/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include "app_esb.h"
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <esb.h>
#include <zephyr/spinlock.h>

#include <zmk/events/activity_state_changed.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app_esb, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
#include "timeslot.h"
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type);
#endif

#define DT_DRV_COMPAT zmk_esb_split
#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

#define HAS_BASE_ADDR_0 (DT_INST_NODE_HAS_PROP(0, base_addr_0))
#define HAS_BASE_ADDR_1 (DT_INST_NODE_HAS_PROP(0, base_addr_1))
#define HAS_ADDR_PREFIX (DT_INST_NODE_HAS_PROP(0, addr_prefix))

#define BASE_ADDR_0_LEN (DT_INST_PROP_LEN(0, base_addr_0))
#define BASE_ADDR_1_LEN (DT_INST_PROP_LEN(0, base_addr_1))
#define ADDR_PREFIX_LEN (DT_INST_PROP_LEN(0, addr_prefix))

#if (!HAS_BASE_ADDR_0 || BASE_ADDR_0_LEN != 4)
#error "zmk,esb-split :: base-addr-0 must include 4 bytes"
#endif

#if (!HAS_BASE_ADDR_1 || BASE_ADDR_1_LEN != 4)
#error "zmk,esb-split :: base-addr-1 must include 4 bytes"
#endif

#if (!HAS_ADDR_PREFIX || ADDR_PREFIX_LEN > CONFIG_ESB_PIPE_COUNT)
#error "zmk,esb-split :: base-addr-0 must include 8 bytes"
#endif

uint8_t esb_base_addr_0[BASE_ADDR_0_LEN] = DT_INST_PROP(0, base_addr_0);
uint8_t esb_base_addr_1[BASE_ADDR_1_LEN] = DT_INST_PROP(0, base_addr_1);
uint8_t esb_addr_prefix[ADDR_PREFIX_LEN] = DT_INST_PROP(0, addr_prefix);

#else
#error "Need to create a node with compatible of 'zmk,esb-split` with `all `address` property set."
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)

#include <zephyr/sys/util_macro.h>

#define RF_CH_IDX(n, _) (CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_MIN + (n) * CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_STEP)
static uint8_t esb_rf_ch[CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT] = {
    LISTIFY(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP_CH_COUNT, RF_CH_IDX, (,))
};

static uint8_t esb_rf_ch_idx;

uint8_t esb_rf_ch_hop() {
    esb_rf_ch_idx = ++esb_rf_ch_idx % ARRAY_SIZE(esb_rf_ch);
    LOG_DBG("rf ch: %d", esb_rf_ch[esb_rf_ch_idx]);
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
    return esb_rf_ch[esb_rf_ch_idx];
}

#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

static app_esb_callback_t m_callback;

// Track msgq full errors
static uint32_t m_msgq_full_last_time;

/* Keep identity and retry budget with the queued payload, never with the producer. */
struct tx_entry {
    struct esb_payload payload;
    uint16_t msg_id;
    uint8_t retries_left;
};
static struct tx_entry m_current_tx;
static bool m_tx_in_flight;
static bool m_retry_pending;
static struct k_spinlock m_tx_lock;

// Define a buffer of payloads to store TX payloads in between timeslots
K_MSGQ_DEFINE(m_msgq_tx_payloads, sizeof(struct tx_entry),
              CONFIG_ZMK_SPLIT_ESB_PROTO_MSGQ_ITEMS, 4);

static app_esb_mode_t m_mode;
static bool m_active = false;
static bool m_enabled = false;

static int pull_packet_from_tx_msgq(void);

static void event_handler(struct esb_evt const *event) {
    app_esb_event_t m_event;
    switch (event->evt_id) {
        case ESB_EVENT_TX_SUCCESS: {
            k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
            /* A completion owns only the entry handed to the hardware. */
            if (m_tx_in_flight) {
                m_tx_in_flight = false;
                m_retry_pending = false;
                m_current_tx = (struct tx_entry){0};
            }
            k_spin_unlock(&m_tx_lock, key);
            m_event.evt_type = APP_ESB_EVT_TX_SUCCESS;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        }
        case ESB_EVENT_TX_FAILED: {
            k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
            if (m_tx_in_flight) {
                /* Preserve the upstream budget: decrement before deciding to retry. */
                if (m_current_tx.retries_left > 0) {
                    m_current_tx.retries_left--;
                }
                LOG_WRN("Retry left for msg %d: %d", m_current_tx.msg_id,
                        m_current_tx.retries_left);
                /* Retry A before queued B: never deliver a release before retrying
                 * its press. The dedicated current slot also survives a full queue. */
                m_retry_pending = m_current_tx.retries_left > 0;
                m_tx_in_flight = false;
                if (!m_retry_pending) {
                    m_current_tx = (struct tx_entry){0};
                }
                esb_flush_tx();
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
                esb_rf_ch_hop();
#endif
            }
            k_spin_unlock(&m_tx_lock, key);
            /* Application callbacks may enqueue, so never invoke one while locked. */
            m_event.evt_type = APP_ESB_EVT_TX_FAIL;
            m_callback(&m_event);
            pull_packet_from_tx_msgq();
            break;
        }
        case ESB_EVENT_RX_RECEIVED: {
            struct esb_payload rx_payload;
            while (esb_read_rx_payload(&rx_payload) == 0) {
                uint8_t buf[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
                memcpy(buf, rx_payload.data, rx_payload.length);
                m_event.evt_type = APP_ESB_EVT_RX;
                m_event.pipe = rx_payload.pipe;
                m_event.buf = buf;
                m_event.data_length = rx_payload.length;
                m_callback(&m_event);
            }
            if (m_mode == APP_ESB_MODE_PRX) {
                pull_packet_from_tx_msgq();
            }
            break;
        }
    }
}

static int clocks_start(void) {
    int err;
    int res;
    struct onoff_manager *clk_mgr;
    struct onoff_client clk_cli;

    clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!clk_mgr) {
        LOG_ERR("Unable to get the Clock manager");
        return -ENXIO;
    }

    sys_notify_init_spinwait(&clk_cli.notify);

    err = onoff_request(clk_mgr, &clk_cli);
    if (err < 0) {
        LOG_ERR("Clock request failed: %d", err);
        return err;
    }

    do {
        err = sys_notify_fetch_result(&clk_cli.notify, &res);
        if (!err && res) {
            LOG_ERR("Clock could not be started: %d", res);
            return res;
        }
    } while (err);

    LOG_DBG("HF clock started");
    return 0;
}

static int esb_initialize(app_esb_mode_t mode) {
    int err;
    struct esb_config config = ESB_DEFAULT_CONFIG;

    config.protocol = ESB_PROTOCOL_ESB_DPL;
    config.retransmit_delay = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_DELAY;
    config.retransmit_count = CONFIG_ZMK_SPLIT_ESB_PROTO_TX_RETRANSMIT_COUNT;
    config.bitrate = ESB_BITRATE_2MBPS;
    config.use_fast_ramp_up = true;
    config.event_handler = event_handler;
    config.mode = (mode == APP_ESB_MODE_PTX) ? ESB_MODE_PTX : ESB_MODE_PRX;
    config.tx_mode = ESB_TXMODE_MANUAL_START;
    config.selective_auto_ack = true;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_CTLR_TX_PWR_PLUS_8)
    config.tx_output_power = ESB_TX_POWER_8DBM;
#endif

    err = esb_init(&config);

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP)
    esb_set_rf_channel(esb_rf_ch[esb_rf_ch_idx]);
#endif /* IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_RF_CH_HOP) */

    if (err) {
        return err;
    }

    err = esb_set_base_address_0(esb_base_addr_0);
    if (err) {
        return err;
    }

    err = esb_set_base_address_1(esb_base_addr_1);
    if (err) {
        return err;
    }

    err = esb_set_prefixes(esb_addr_prefix, ARRAY_SIZE(esb_addr_prefix));
    if (err) {
        return err;
    }

    NVIC_SetPriority(RADIO_IRQn, 0);

    if (mode == APP_ESB_MODE_PRX) {
        return esb_start_rx();
    }

    return 0;
}

/* Caller holds m_tx_lock. Serialize hardware submissions even with a larger FIFO:
 * PRX ACK payloads must retain their identity until the corresponding TX event. */
static int pull_packet_from_tx_msgq_locked(void) {
    struct tx_entry entry;
    if (!m_active || m_tx_in_flight ||
        (m_mode == APP_ESB_MODE_PTX && !esb_is_idle())) {
        return -EBUSY;
    }
    bool retry = m_retry_pending;
    if (retry) {
        entry = m_current_tx;
    } else if (k_msgq_peek(&m_msgq_tx_payloads, &entry) != 0) {
        return 0;
    }

    int ret = esb_write_payload(&entry.payload);
    if (ret != 0) {
        if (ret == -EMSGSIZE) {
            /* A permanently invalid head must not block the rest of the queue. */
            if (retry) {
                m_retry_pending = false;
                m_current_tx = (struct tx_entry){0};
            } else {
                k_msgq_get(&m_msgq_tx_payloads, &entry, K_NO_WAIT);
            }
        } else if (ret == -ENOMEM) {
            /* No tracked packet is in flight; discard only stale hardware FIFO state. */
            esb_flush_tx();
        }
        /* Transient errors retain the complete queued entry for a later attempt. */
        return ret;
    }

    m_current_tx = entry;
    m_tx_in_flight = true;
    if (m_mode == APP_ESB_MODE_PTX) {
        ret = esb_start_tx();
        if (ret != 0) {
            /* Nothing started: keep the queue head, but never leave a phantom in-flight
             * record or a second copy in the hardware FIFO. */
            esb_flush_tx();
            m_tx_in_flight = false;
            if (!retry) {
                m_current_tx = (struct tx_entry){0};
            }
            return ret;
        }
    }
    m_retry_pending = false;
    if (!retry) {
        k_msgq_get(&m_msgq_tx_payloads, &entry, K_NO_WAIT);
    }
    return 0;
}

static int pull_packet_from_tx_msgq(void) {
    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    int ret = pull_packet_from_tx_msgq_locked();
    k_spin_unlock(&m_tx_lock, key);
    return ret;
}

int zmk_split_esb_init(app_esb_mode_t mode, app_esb_callback_t callback) {
    int ret;
    m_callback = callback;
    m_mode = mode;
    ret = clocks_start();
    if (ret < 0) {
        return ret;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    LOG_INF("Timeslothandler init");
    zmk_split_esb_timeslot_init(on_timeslot_start_stop);
#else
    ret = zmk_split_esb_set_enable(true);
    if (ret) {
        LOG_ERR("esb enable failed: %d", ret);
        return ret;
    }
#endif
    return 0;
}

int zmk_split_esb_set_enable(bool enabled) {
    if (enabled) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        m_enabled = true;
        zmk_split_esb_timeslot_open_session();
#else
        int ret = esb_initialize(m_mode);
        if (ret) {
            LOG_ERR("set_enable: esb_initialize failed: %d", ret);
            return ret;
        }
        k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
        m_enabled = true;
        m_active = true;
        m_tx_in_flight = false;
        m_retry_pending = false;
        m_current_tx = (struct tx_entry){0};
        k_spin_unlock(&m_tx_lock, key);
        pull_packet_from_tx_msgq();
#endif
        return 0;
    } else {
        m_enabled = false;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
        zmk_split_esb_timeslot_close_session();
#else
        k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
        m_active = false;
        esb_disable();
        m_tx_in_flight = false;
        m_retry_pending = false;
        m_current_tx = (struct tx_entry){0};
        k_spin_unlock(&m_tx_lock, key);
#endif
        return 0;
    }
}

int zmk_split_esb_send(app_esb_data_t *tx_packet) {
    struct tx_entry entry = {
        .msg_id = tx_packet->msg_id,
        .retries_left = tx_packet->max_retry,
    };
    if (tx_packet->len > sizeof(entry.payload.data)) {
        return -EMSGSIZE;
    }
    if (!tx_packet->len) {
        LOG_WRN("bypass queuing null payload");
        return 0;
    }
    entry.payload.pipe = tx_packet->pipe;
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_PROTO_TX_ACK)
    entry.payload.noack = false;
#else
    entry.payload.noack = true;
#endif
    memcpy(entry.payload.data, tx_packet->data, tx_packet->len);
    entry.payload.length = tx_packet->len;

    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    int ret = k_msgq_put(&m_msgq_tx_payloads, &entry, K_NO_WAIT);
    if (ret == 0) {
        m_msgq_full_last_time = 0;
    } else if (ret == -ENOMSG) {
        uint32_t now = k_uptime_get_32();
        if (!m_msgq_full_last_time) {
            m_msgq_full_last_time = now;
        }
        if (now - m_msgq_full_last_time > CONFIG_ZMK_SPLIT_ESB_MSGQ_FULL_TIMEOUT_MS) {
            LOG_WRN("Msgq full for %dms, clearing pending messages",
                    CONFIG_ZMK_SPLIT_ESB_MSGQ_FULL_TIMEOUT_MS);
            k_msgq_purge(&m_msgq_tx_payloads);
            /* An outstanding completion still belongs to the in-flight entry. */
            m_msgq_full_last_time = 0;
        }
    }
    if (m_active) {
        pull_packet_from_tx_msgq_locked();
    }
    k_spin_unlock(&m_tx_lock, key);
    return ret;
}

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
static int app_esb_suspend(void) {
    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    m_active = false;
    m_tx_in_flight = false;
    m_retry_pending = false;
    m_current_tx = (struct tx_entry){0};
    k_spin_unlock(&m_tx_lock, key);
    if (m_mode == APP_ESB_MODE_PTX) {
        uint32_t irq_key = irq_lock();

        irq_disable(RADIO_IRQn);
        NVIC_DisableIRQ(RADIO_IRQn);

        NRF_RADIO->SHORTS = 0;

        NRF_RADIO->EVENTS_DISABLED = 0;
        NRF_RADIO->TASKS_DISABLE = 1;
        while (NRF_RADIO->EVENTS_DISABLED == 0);

        NRF_TIMER2->TASKS_STOP = 1;
        NRF_RADIO->INTENCLR = 0xFFFFFFFF;
        
        esb_disable();

        NVIC_ClearPendingIRQ(RADIO_IRQn);

        irq_unlock(irq_key);
    }
    else {
        esb_stop_rx();
    }

    // Todo: Figure out how to use the esb_suspend() function 
    // rather than having to disable at the end of every timeslot
    //esb_suspend();
    return 0;
}

static int app_esb_resume(void) {
    int err = esb_initialize(m_mode);
    if (err) {
        return err;
    }
    k_spinlock_key_t key = k_spin_lock(&m_tx_lock);
    m_active = true;
    m_tx_in_flight = false;
    m_retry_pending = false;
    m_current_tx = (struct tx_entry){0};
    k_spin_unlock(&m_tx_lock, key);
    pull_packet_from_tx_msgq();
    return 0;
}

/* Callback function signalling that a timeslot is started or stopped */
static void on_timeslot_start_stop(zmk_split_esb_timeslot_callback_type_t type) {
    switch (type) {
        case APP_TS_STARTED:
            app_esb_resume();
            break;
        case APP_TS_STOPPED:
            app_esb_suspend();
            break;
    }
}
#endif

static int on_activity_state(const zmk_event_t *eh) {
    struct zmk_activity_state_changed *state_ev = as_zmk_activity_state_changed(eh);
    if (!state_ev) {
        return 0;
    }

#if IS_ENABLED(CONFIG_ZMK_SPLIT_ESB_USE_TIMESLOT)
    if (m_mode == APP_ESB_MODE_PTX) {
        if (state_ev->state != ZMK_ACTIVITY_ACTIVE && m_enabled) {
            zmk_split_esb_set_enable(false);
        }
        else if (state_ev->state == ZMK_ACTIVITY_ACTIVE && !m_enabled) {
            zmk_split_esb_set_enable(true);
        }
    }
#endif

    return 0;
}

ZMK_LISTENER(zmk_split_esb_idle_sleeper, on_activity_state);
ZMK_SUBSCRIPTION(zmk_split_esb_idle_sleeper, zmk_activity_state_changed);
