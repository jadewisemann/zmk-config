/*
 * kb-esb radio driver for the nRF52 RADIO. See radio.h.
 */
#include <errno.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

#include <nrfx.h>

#include <kb_esb/proto.h>
#include "radio.h"

LOG_MODULE_DECLARE(kb_esb, CONFIG_KB_ESB_LOG_LEVEL);

/* RAM layout of a packet: [LENGTH][payload ...] (S0 and S1 are not used). */
#define PDU_SIZE (1 + KB_ESB_PDU_MAX)

/*
 * Timeouts for the polled half. Each wait loop step is ~1 us of busy wait.
 * The acknowledgement starts ~90 us after our packet ends (dongle ISR +
 * 40 us ramp-up + 16-bit preamble + 5-byte address); 300 us leaves room for
 * the dongle's interrupt being late without making a lost packet expensive.
 */
#define READY_TIMEOUT_US 200
#define PACKET_TIMEOUT_US 1000
#define ACK_ADDRESS_TIMEOUT_US 300

struct kb_esb_radio_stats kb_esb_radio_stats;

static uint8_t tx_pdu[PDU_SIZE] __aligned(4);
static uint8_t rx_pdu[PDU_SIZE] __aligned(4);

static void set_channel(uint8_t rf_channel) {
    NRF_RADIO->FREQUENCY = rf_channel;
    /* Whitening seed follows the channel, the same on both ends. */
    NRF_RADIO->DATAWHITEIV = 0x40u | (rf_channel & 0x3Fu);
}

static uint32_t txpower_reg(int8_t dbm) {
    /* The register takes the signed dBm value for every level the nRF52840
     * supports; clamp to that range. */
    if (dbm > 8) {
        dbm = 8;
    } else if (dbm < -20 && dbm != -40) {
        dbm = -20;
    }
    return (uint32_t)(uint8_t)dbm;
}

int kb_esb_radio_init(const struct kb_esb_radio_addr *addr, int8_t tx_power_dbm) {
    /* Power-cycle the peripheral to start from its reset state. */
    NRF_RADIO->POWER = 0;
    NRF_RADIO->POWER = 1;

    NRF_RADIO->MODE = RADIO_MODE_MODE_Nrf_2Mbit << RADIO_MODE_MODE_Pos;
    NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos) |
                          (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);
    NRF_RADIO->TXPOWER = txpower_reg(tx_power_dbm) << RADIO_TXPOWER_TXPOWER_Pos;

    NRF_RADIO->PCNF0 = (8u << RADIO_PCNF0_LFLEN_Pos) | (0u << RADIO_PCNF0_S0LEN_Pos) |
                       (0u << RADIO_PCNF0_S1LEN_Pos) |
                       (RADIO_PCNF0_PLEN_16bit << RADIO_PCNF0_PLEN_Pos);
    NRF_RADIO->PCNF1 = ((uint32_t)KB_ESB_PDU_MAX << RADIO_PCNF1_MAXLEN_Pos) |
                       (0u << RADIO_PCNF1_STATLEN_Pos) | (4u << RADIO_PCNF1_BALEN_Pos) |
                       (RADIO_PCNF1_ENDIAN_Big << RADIO_PCNF1_ENDIAN_Pos) |
                       (RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos);

    NRF_RADIO->BASE0 = sys_get_be32(addr->base0);
    NRF_RADIO->BASE1 = sys_get_be32(addr->base1);
    NRF_RADIO->PREFIX0 = sys_get_le32(&addr->prefix[0]);
    NRF_RADIO->PREFIX1 = sys_get_le32(&addr->prefix[4]);

    NRF_RADIO->CRCCNF = (RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos) |
                        (RADIO_CRCCNF_SKIPADDR_Include << RADIO_CRCCNF_SKIPADDR_Pos);
    NRF_RADIO->CRCINIT = 0xFFFFu;
    NRF_RADIO->CRCPOLY = 0x11021u;

    NRF_RADIO->SHORTS = 0;
    NRF_RADIO->INTENCLR = 0xFFFFFFFFu;
    return 0;
}

static void clear_events(void) {
    NRF_RADIO->EVENTS_READY = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_DISABLED = 0;
    (void)NRF_RADIO->EVENTS_DISABLED; /* make sure the writes landed */
}

static bool wait_event(volatile uint32_t *event, uint32_t timeout_us) {
    while (!*event) {
        if (timeout_us-- == 0) {
            return false;
        }
        k_busy_wait(1);
    }
    return true;
}

static void force_disable(void) {
    NRF_RADIO->SHORTS = 0;
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->TASKS_DISABLE = 1;
    (void)wait_event(&NRF_RADIO->EVENTS_DISABLED, 100);
    NRF_RADIO->EVENTS_DISABLED = 0;
}

/* ── half ─────────────────────────────────────────────────────────────── */

int kb_esb_radio_ptx_exchange(uint8_t pipe, uint8_t rf_channel, const uint8_t *tx,
                              uint8_t tx_len, uint8_t *ack, uint8_t ack_cap) {
    if (tx_len > KB_ESB_PDU_MAX || pipe > 7) {
        return -EINVAL;
    }

    tx_pdu[0] = tx_len;
    memcpy(&tx_pdu[1], tx, tx_len);

    set_channel(rf_channel);
    NRF_RADIO->TXADDRESS = pipe;
    NRF_RADIO->RXADDRESSES = BIT(pipe);
    NRF_RADIO->PACKETPTR = (uint32_t)tx_pdu;
    clear_events();

    /* TX, and as soon as it is over the hardware itself turns around to RX
     * (DISABLED -> RXEN), so the acknowledgement cannot be missed because
     * this thread was late. */
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk |
                        RADIO_SHORTS_DISABLED_RXEN_Msk;
    NRF_RADIO->TASKS_TXEN = 1;

    if (!wait_event(&NRF_RADIO->EVENTS_READY, READY_TIMEOUT_US)) {
        force_disable();
        return -EIO;
    }
    NRF_RADIO->EVENTS_READY = 0;
    /* START has latched tx_pdu; this pointer is what the RX START will use. */
    NRF_RADIO->PACKETPTR = (uint32_t)rx_pdu;

    if (!wait_event(&NRF_RADIO->EVENTS_DISABLED, PACKET_TIMEOUT_US)) {
        force_disable();
        return -EIO;
    }
    /* RXEN has already fired from the shortcut; drop it so the RX packet's
     * own DISABLED does not start yet another RX. */
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->EVENTS_END = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;

    if (!wait_event(&NRF_RADIO->EVENTS_ADDRESS, ACK_ADDRESS_TIMEOUT_US)) {
        force_disable();
        kb_esb_radio_stats.ptx_no_ack++;
        return -ETIMEDOUT;
    }
    if (!wait_event(&NRF_RADIO->EVENTS_DISABLED, PACKET_TIMEOUT_US)) {
        force_disable();
        kb_esb_radio_stats.ptx_bad_ack++;
        return -EIO;
    }
    NRF_RADIO->SHORTS = 0;

    if (NRF_RADIO->CRCSTATUS != 1 || rx_pdu[0] > KB_ESB_PDU_MAX) {
        kb_esb_radio_stats.ptx_bad_ack++;
        return -EIO;
    }

    uint8_t len = MIN(rx_pdu[0], ack_cap);
    memcpy(ack, &rx_pdu[1], len);
    return len;
}

/* ── dongle ───────────────────────────────────────────────────────────── */

enum prx_state {
    PRX_OFF,
    PRX_RX,
    PRX_ACK,
};

static volatile enum prx_state prx_state;
static kb_esb_radio_rx_cb prx_rx_cb;

/* Two acknowledgement buffers per pipe. The ISR transmits `ack_ready[pipe]`
 * and marks it in `ack_txing` while the radio reads it; set_ack writes the
 * other one and then publishes it. */
static uint8_t ack_pdu[8][2][PDU_SIZE] __aligned(4);
static uint8_t *volatile ack_ready[8];
static uint8_t *volatile ack_txing;

static void radio_isr(const void *arg) {
    ARG_UNUSED(arg);

    if (!NRF_RADIO->EVENTS_DISABLED) {
        return;
    }
    NRF_RADIO->EVENTS_DISABLED = 0;
    (void)NRF_RADIO->EVENTS_DISABLED;

    if (prx_state == PRX_RX) {
        bool ok = NRF_RADIO->EVENTS_END && NRF_RADIO->CRCSTATUS == 1 &&
                  rx_pdu[0] <= KB_ESB_PDU_MAX;
        uint8_t pipe = (uint8_t)NRF_RADIO->RXMATCH;
        NRF_RADIO->EVENTS_END = 0;

        if (!ok && pipe < 8) {
            kb_esb_radio_stats.prx_crc_err++;
        }
        if (ok && ack_ready[pipe] != NULL) {
            kb_esb_radio_stats.prx_ok[pipe]++;
            /* Acknowledge first: the half is listening for us right now. */
            ack_txing = ack_ready[pipe];
            NRF_RADIO->PACKETPTR = (uint32_t)ack_txing;
            NRF_RADIO->TXADDRESS = pipe;
            prx_state = PRX_ACK;
            NRF_RADIO->TASKS_TXEN = 1;

            /* rx_pdu is not touched again until the ACK is out. */
            if (prx_rx_cb) {
                prx_rx_cb(pipe, &rx_pdu[1], rx_pdu[0]);
            }
            return;
        }

        /* Bad CRC or unknown pipe: no acknowledgement, keep listening. */
        NRF_RADIO->TASKS_RXEN = 1;
        return;
    }

    if (prx_state == PRX_ACK) {
        ack_txing = NULL;
        NRF_RADIO->EVENTS_END = 0;
        NRF_RADIO->PACKETPTR = (uint32_t)rx_pdu;
        prx_state = PRX_RX;
        NRF_RADIO->TASKS_RXEN = 1;
    }
}

void kb_esb_radio_prx_set_ack(uint8_t pipe, const uint8_t *data, uint8_t len) {
    if (pipe > 7 || len > KB_ESB_PDU_MAX) {
        return;
    }

    unsigned int key = irq_lock();
    /* Neither the buffer on air nor (to be safe) the published one is
     * written; with two buffers that leaves the one that is neither. */
    uint8_t *buf = ack_pdu[pipe][0];
    if (buf == ack_txing || buf == ack_ready[pipe]) {
        buf = ack_pdu[pipe][1];
    }
    if (buf == ack_txing) {
        /* Published buffer is idle and the other is on air: reuse the
         * published one, the ISR cannot pick it up while irqs are locked. */
        buf = ack_ready[pipe];
    }
    buf[0] = len;
    memcpy(&buf[1], data, len);
    ack_ready[pipe] = buf;
    irq_unlock(key);
}

int kb_esb_radio_prx_start(uint8_t pipe_mask, uint8_t rf_channel, kb_esb_radio_rx_cb cb) {
    prx_rx_cb = cb;

    set_channel(rf_channel);
    NRF_RADIO->RXADDRESSES = pipe_mask;
    NRF_RADIO->PACKETPTR = (uint32_t)rx_pdu;
    NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
    clear_events();

    IRQ_CONNECT(RADIO_IRQn, 0, radio_isr, NULL, 0);
    NVIC_ClearPendingIRQ(RADIO_IRQn);
    NRF_RADIO->INTENSET = RADIO_INTENSET_DISABLED_Msk;
    irq_enable(RADIO_IRQn);

    prx_state = PRX_RX;
    NRF_RADIO->TASKS_RXEN = 1;
    return 0;
}

void kb_esb_radio_prx_set_channel(uint8_t rf_channel) {
    for (;;) {
        unsigned int key = irq_lock();
        if (prx_state != PRX_RX) {
            /* An acknowledgement is on air; it is over in ~100 us. */
            irq_unlock(key);
            k_busy_wait(50);
            continue;
        }

        /* Stop listening (a packet being received now is lost and will be
         * retried by its sender), retune, listen again. The ISR stays out of
         * it: irqs are locked and the pending DISABLED is cleared below. */
        NRF_RADIO->SHORTS = 0;
        NRF_RADIO->EVENTS_DISABLED = 0;
        NRF_RADIO->TASKS_DISABLE = 1;
        (void)wait_event(&NRF_RADIO->EVENTS_DISABLED, 100);
        clear_events();
        NVIC_ClearPendingIRQ(RADIO_IRQn);

        set_channel(rf_channel);
        NRF_RADIO->PACKETPTR = (uint32_t)rx_pdu;
        NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk | RADIO_SHORTS_END_DISABLE_Msk;
        NRF_RADIO->TASKS_RXEN = 1;
        irq_unlock(key);
        return;
    }
}
