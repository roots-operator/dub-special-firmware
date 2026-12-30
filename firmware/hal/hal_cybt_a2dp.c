/*
 * (   (  ( dub+special )  )   ) — CYBT-353027-02 Bluetooth Classic A2DP Source HAL
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_cybt_a2dp.h"
#include "hal_audio.h"
#include "hal_diag.h"
#include "hal_nvs.h"
#include "wiced_hci.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

#define UARTE_BAUD_115200  0x01D60000UL
#define UARTE_BAUD_921600  0x0EBED000UL
#define UARTE_BAUD_1000000 0x10000000UL
#define CYBT_RX_RING_CAP         512U
#define CYBT_TX_RING_CAP         512U
#define CYBT_TX_BUF_CAP          300U
#define CYBT_UNCONNECTED_SLEEP_MS 60000U

typedef enum {
    CYBT_HW_OFF        = 0,
    CYBT_HW_RESET_LOW  = 1,
    CYBT_HW_STRAP_HOLD = 2,
    CYBT_HW_UART_READY = 3
} cybt_hw_phase_t;

static cybt_a2dp_state_t s_state = CYBT_STATE_OFF;
static wiced_hci_parser_t s_parser;

static uint8_t s_peer_bda[6];
static bool s_has_peer_bda = false;
static uint8_t s_nvram_blob[CYBT_MAX_NVRAM_BLOB];
static size_t s_nvram_len = 0U;
static bool s_nvram_dirty = false;
static uint16_t s_audio_handle = 0U;
static bool s_want_scan_on_boot = false;
static bool s_connect_in_flight = false;
static cybt_hw_phase_t s_hw_phase = CYBT_HW_OFF;
#ifndef DUBSPECIAL_HOST_TEST
static uint32_t s_hw_phase_until_ms = 0U;
static uint8_t s_boot_probe_step = 0U;
#endif
static uint32_t s_rx_bytes = 0U;
static uint16_t s_last_rx_op = 0U;
static bool s_logged_first_rx = false;
static uint32_t s_unconnected_since_ms = 0U;
static bool s_unconnected_timer_active = false;
static bool s_bt_drain_active = false;
static uint32_t s_bt_drain_until_ms = 0U;
static uint32_t s_state_enter_ms = 0U;
static uint32_t s_now_ms = 0U;

#define CYBT_DISCONNECT_DRAIN_MS 30U

static uint8_t s_rx_ring[CYBT_RX_RING_CAP];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

#ifndef DUBSPECIAL_HOST_TEST
static uint8_t s_uarte_rx_byte = 0U;
static uint8_t s_tx_ring[CYBT_TX_RING_CAP];
static volatile uint16_t s_tx_head = 0U;
static volatile uint16_t s_tx_tail = 0U;
static uint8_t s_uarte_tx_chunk[64] __attribute__((aligned(4)));
static volatile bool s_tx_busy = false;
static bool s_uarte_initialized = false;
#else
static uint8_t s_host_tx_buf[1024];
static uint16_t s_host_tx_head = 0U;
static uint16_t s_host_tx_tail = 0U;
static uint16_t s_host_tx_lens[16];
static uint8_t s_host_tx_q_head = 0U;
static uint8_t s_host_tx_q_tail = 0U;
#endif

static void rx_ring_push(uint8_t b) {
    s_rx_bytes++;
    uint16_t next = (uint16_t)((s_rx_head + 1U) % CYBT_RX_RING_CAP);
    if (next != s_rx_tail) {
        s_rx_ring[s_rx_head] = b;
        s_rx_head = next;
    }
}

static bool rx_ring_pop(uint8_t *out) {
    if (s_rx_head == s_rx_tail) return false;
    *out = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint16_t)((s_rx_tail + 1U) % CYBT_RX_RING_CAP);
    return true;
}

static void set_state(cybt_a2dp_state_t next, uint32_t now_ms) {
    s_state = next;
    s_state_enter_ms = now_ms;
}

#ifndef DUBSPECIAL_HOST_TEST
static void tx_kick_locked(void) {
    if (!s_uarte_initialized || s_tx_busy || s_tx_head == s_tx_tail) {
        return;
    }
    uint16_t n = 0U;
    while (s_tx_head != s_tx_tail && n < sizeof(s_uarte_tx_chunk)) {
        s_uarte_tx_chunk[n++] = s_tx_ring[s_tx_tail];
        s_tx_tail = (uint16_t)((s_tx_tail + 1U) % CYBT_TX_RING_CAP);
    }
    s_tx_busy = true;
    NRF_UARTE0->EVENTS_ENDTX = 0UL;
    NRF_UARTE0->TXD.PTR = (uint32_t)s_uarte_tx_chunk;
    NRF_UARTE0->TXD.MAXCNT = (uint32_t)n;
    NRF_UARTE0->TASKS_STARTTX = 1UL;
}
#endif

static bool uart_send_raw(const uint8_t *data, size_t len) {
    if (!data || len == 0U || len > CYBT_TX_BUF_CAP) return false;
    /* Enforce CYW20706 Static Section safety guard on every TX packet */
    if (wiced_hci_is_blocked_tx(data, len)) {
        return false;
    }

#ifndef DUBSPECIAL_HOST_TEST
    if (!s_uarte_initialized) return false;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t used = (uint16_t)((s_tx_head - s_tx_tail + CYBT_TX_RING_CAP) % CYBT_TX_RING_CAP);
    uint16_t avail = (uint16_t)(CYBT_TX_RING_CAP - 1U - used);
    bool ok = (len <= avail);
    if (ok) {
        for (size_t i = 0U; i < len; i++) {
            s_tx_ring[s_tx_head] = data[i];
            s_tx_head = (uint16_t)((s_tx_head + 1U) % CYBT_TX_RING_CAP);
        }
        tx_kick_locked();
    }
    __set_PRIMASK(primask);
    return ok;
#else
    uint8_t next_q = (uint8_t)((s_host_tx_q_head + 1U) % 16U);
    if (next_q == s_host_tx_q_tail) return false;
    if ((uint32_t)len > sizeof(s_host_tx_buf)) return false;
    for (size_t i = 0U; i < len; i++) {
        uint16_t next_b = (uint16_t)((s_host_tx_head + 1U) % sizeof(s_host_tx_buf));
        if (next_b == s_host_tx_tail) return false;
        s_host_tx_buf[s_host_tx_head] = data[i];
        s_host_tx_head = next_b;
    }
    s_host_tx_lens[s_host_tx_q_head] = (uint16_t)len;
    s_host_tx_q_head = next_q;
    return true;
#endif
}

static bool send_wiced_cmd(uint16_t opcode, const uint8_t *payload, uint16_t len) {
    uint8_t pkt[WICED_HCI_HDR_LEN + WICED_HCI_MAX_PAYLOAD];
    size_t n = wiced_hci_encode(opcode, payload, len, pkt, sizeof(pkt));
    if (n == 0U) return false;
    return uart_send_raw(pkt, n);
}

#ifndef DUBSPECIAL_HOST_TEST
static void cybt_hw_configure_uarte(uint32_t baudrate, bool use_hwfc) {
    NVIC_DisableIRQ(UARTE0_UART0_IRQn);
    NRF_UARTE0->TASKS_STOPRX = 1UL;
    NRF_UARTE0->TASKS_STOPTX = 1UL;
    NRF_UARTE0->ENABLE = 0UL;
    s_tx_head = s_tx_tail = 0U;
    s_tx_busy = false;
    s_rx_head = s_rx_tail = 0U;
    wiced_hci_parser_init(&s_parser);

    bsp_gpio_cfg_output(SP1_PIN_BT_UART_TX, true);
    bsp_gpio_cfg_input(SP1_PIN_BT_UART_RX, GPIO_PIN_CNF_PULL_Pullup);
    bsp_gpio_cfg_input(SP1_PIN_BT_UART_CTS, GPIO_PIN_CNF_PULL_Pullup);

    NRF_UARTE0->PSEL.TXD = SP1_PIN_BT_UART_TX;
    NRF_UARTE0->PSEL.RXD = SP1_PIN_BT_UART_RX;
    if (use_hwfc) {
        /* HWFC enabled: TASKS_STARTRX automatically drives P1.01 (CYBT CTS) LOW */
        bsp_gpio_cfg_output(SP1_PIN_BT_UART_RTS, true);
        NRF_UARTE0->PSEL.RTS = SP1_PIN_BT_UART_RTS;
        NRF_UARTE0->PSEL.CTS = SP1_PIN_BT_UART_CTS;
        NRF_UARTE0->CONFIG = 1UL; /* 8N1 + HWFC */
    } else {
        /* No HWFC: drive P1.01 (CYBT CTS) LOW so CYBT can always transmit */
        NRF_UARTE0->PSEL.RTS = 0xFFFFFFFFUL;
        NRF_UARTE0->PSEL.CTS = 0xFFFFFFFFUL;
        NRF_UARTE0->CONFIG = 0UL; /* 8N1, no HWFC */
        bsp_gpio_cfg_output(SP1_PIN_BT_UART_RTS, false);
    }

    NRF_UARTE0->BAUDRATE = baudrate;
    NRF_UARTE0->ENABLE = 8UL; /* UARTE enable */

    NRF_UARTE0->RXD.PTR = (uint32_t)&s_uarte_rx_byte;
    NRF_UARTE0->RXD.MAXCNT = 1UL;
    NRF_UARTE0->EVENTS_ENDRX = 0UL;
    NRF_UARTE0->EVENTS_ENDTX = 0UL;
    NRF_UARTE0->INTENSET = (1UL << 4) | (1UL << 8); /* ENDRX | ENDTX */
    NRF_UARTE0->TASKS_STARTRX = 1UL;

    NVIC_SetPriority(UARTE0_UART0_IRQn, 4U);
    NVIC_ClearPendingIRQ(UARTE0_UART0_IRQn);
    NVIC_EnableIRQ(UARTE0_UART0_IRQn);
    s_uarte_initialized = true;
}
#endif

static void cybt_hw_power_on(uint32_t now_ms) {
    s_rx_bytes = 0U;
    s_last_rx_op = 0U;
    s_logged_first_rx = false;
    s_unconnected_since_ms = now_ms;
    s_unconnected_timer_active = true;
#ifndef DUBSPECIAL_HOST_TEST
    s_boot_probe_step = 0U;
    NVIC_DisableIRQ(UARTE0_UART0_IRQn);
    NRF_UARTE0->TASKS_STOPRX = 1UL;
    NRF_UARTE0->TASKS_STOPTX = 1UL;
    NRF_UARTE0->ENABLE = 0UL;
    s_tx_head = s_tx_tail = 0U;
    s_tx_busy = false;
    s_rx_head = s_rx_tail = 0U;
    s_uarte_initialized = false;

    /* CRITICAL: hold P1.01 (CYBT CTS) HIGH across reset release and strap hold
     * so CYW20706 boots its stock flash app instead of ROM download mode. */
    bsp_gpio_cfg_output(SP1_PIN_BT_UART_RTS, true);
    bsp_gpio_cfg_input(SP1_PIN_BT_UART_CTS, GPIO_PIN_CNF_PULL_Pullup);
    bsp_gpio_cfg_input(SP1_PIN_BT_SPI_CSN,  GPIO_PIN_CNF_PULL_Pullup);
    bsp_gpio_cfg_output(SP1_PIN_BT_UART_TX, true);
    bsp_gpio_cfg_input(SP1_PIN_BT_UART_RX, GPIO_PIN_CNF_PULL_Pullup);

    bsp_gpio_cfg_output(SP1_PIN_BT_RESET, false);
    s_hw_phase = CYBT_HW_RESET_LOW;
    s_hw_phase_until_ms = now_ms + 15U;
    hal_diag_log("BT on");
#else
    (void)now_ms;
    s_hw_phase = CYBT_HW_UART_READY;
#endif
}

static void cybt_hw_power_off(void) {
    s_hw_phase = CYBT_HW_OFF;
#ifndef DUBSPECIAL_HOST_TEST
    s_boot_probe_step = 0U;
    bsp_gpio_cfg_output(SP1_PIN_BT_RESET, false);
    bsp_gpio_write(SP1_PIN_BT_RESET, false);
    NVIC_DisableIRQ(UARTE0_UART0_IRQn);
    NRF_UARTE0->TASKS_STOPRX = 1UL;
    NRF_UARTE0->TASKS_STOPTX = 1UL;
    NRF_UARTE0->ENABLE = 0UL;
    s_tx_busy = false;
    s_tx_head = s_tx_tail = 0U;
    s_uarte_initialized = false;
#endif
}

#ifndef DUBSPECIAL_HOST_TEST
void UARTE0_UART0_IRQHandler(void) {
    if (NRF_UARTE0->EVENTS_ENDRX != 0UL) {
        NRF_UARTE0->EVENTS_ENDRX = 0UL;
        rx_ring_push(s_uarte_rx_byte);
        NRF_UARTE0->RXD.PTR = (uint32_t)&s_uarte_rx_byte;
        NRF_UARTE0->RXD.MAXCNT = 1UL;
        NRF_UARTE0->TASKS_STARTRX = 1UL;
    }
    if (NRF_UARTE0->EVENTS_ENDTX != 0UL) {
        NRF_UARTE0->EVENTS_ENDTX = 0UL;
        s_tx_busy = false;
        tx_kick_locked();
    }
}
#endif

static void start_inquiry(uint32_t now_ms) {
    uint8_t pm[1] = { 1U }; /* enable pairing mode alongside inquiry */
    (void)send_wiced_cmd(WICED_CMD_SET_PAIRING_MODE, pm, 1U);
    uint8_t p[1] = { 1U }; /* start BR/EDR inquiry */
    (void)send_wiced_cmd(WICED_CMD_INQUIRY, p, 1U);
    s_unconnected_since_ms = now_ms;
    s_unconnected_timer_active = true;
    set_state(CYBT_STATE_SCANNING, now_ms);
    hal_diag_log("BT scan");
}

static void send_audio_connect(const uint8_t bda_le[6], uint32_t now_ms) {
    uint8_t p[7];
    memcpy(p, bda_le, 6U);
    p[6] = WICED_AUDIO_ROUTE_I2S;
    (void)send_wiced_cmd(WICED_CMD_AUDIO_CONNECT, p, 7U);
    s_connect_in_flight = true;
    set_state(CYBT_STATE_CONNECTING, now_ms);
    hal_diag_log("BT conn");
}

static void on_cybt_ready(void) {
    hal_diag_log("BT ready");
    if (s_nvram_len > 0U && s_nvram_len <= WICED_HCI_MAX_PAYLOAD) {
        (void)send_wiced_cmd(WICED_CMD_PUSH_NVRAM_DATA, s_nvram_blob, (uint16_t)s_nvram_len);
    }
    if (s_want_scan_on_boot || !s_has_peer_bda) {
        s_want_scan_on_boot = false;
        start_inquiry(s_now_ms);
    } else {
        send_audio_connect(s_peer_bda, s_now_ms);
    }
}

static void on_wiced_frame(void *ctx, const wiced_hci_frame_t *f) {
    (void)ctx;
    if (!f) return;

    s_last_rx_op = f->opcode;
    if (!s_logged_first_rx) {
        s_logged_first_rx = true;
        hal_diag_log_kv("BT rxop", (uint32_t)s_last_rx_op);
    }

    switch (f->opcode) {
        case WICED_EVT_DEVICE_STARTED:
            on_cybt_ready();
            break;

        case WICED_EVT_COMMAND_STATUS:
        case WICED_EVT_READ_LOCAL_BDA:
            if (s_state == CYBT_STATE_BOOTING) {
                on_cybt_ready();
            }
            break;

        case WICED_EVT_NVRAM_DATA:
            /* Stage in RAM and commit to Flash NVS only once AUDIO_CONNECTED succeeds */
            if (f->stored > 0U && f->stored <= CYBT_MAX_NVRAM_BLOB) {
                memcpy(s_nvram_blob, f->payload, f->stored);
                s_nvram_len = f->stored;
                s_nvram_dirty = true;
            }
            break;

        case WICED_EVT_USER_CONFIRMATION:
            if (f->stored >= 6U) {
                uint8_t p[7];
                memcpy(p, f->payload, 6U);
                p[6] = 1U; /* accept SSP numeric comparison */
                (void)send_wiced_cmd(WICED_CMD_USER_CONFIRMATION, p, 7U);
            }
            break;

        case WICED_EVT_INQUIRY_RESULT:
            if (s_state == CYBT_STATE_SCANNING && !s_connect_in_flight && f->stored >= 9U) {
                uint32_t cod = (uint32_t)f->payload[6] |
                               ((uint32_t)f->payload[7] << 8) |
                               ((uint32_t)f->payload[8] << 16);
                if (wiced_hci_cod_is_audio(cod)) {
                    uint8_t stop_inq[1] = { 0U };
                    (void)send_wiced_cmd(WICED_CMD_INQUIRY, stop_inq, 1U);
                    memcpy(s_peer_bda, f->payload, 6U);
                    s_has_peer_bda = true;
                    send_audio_connect(s_peer_bda, s_now_ms);
                }
            }
            break;

        case WICED_EVT_INQUIRY_COMPLETE:
            if (s_state == CYBT_STATE_SCANNING && !s_connect_in_flight) {
                set_state(CYBT_STATE_IDLE, s_now_ms);
            }
            break;

        case WICED_EVT_AUDIO_CONNECTED:
            s_connect_in_flight = false;
            if (s_has_peer_bda) {
                (void)hal_nvs_write(CYBT_NVS_KEY_PEER_BDA, s_peer_bda, 6U);
            }
            if (s_nvram_dirty && s_nvram_len > 0U) {
                (void)hal_nvs_write(CYBT_NVS_KEY_NVRAM_BLOB, s_nvram_blob, s_nvram_len);
                s_nvram_dirty = false;
            }
            if (f->stored >= 2U) {
                s_audio_handle = (uint16_t)f->payload[0] | ((uint16_t)f->payload[1] << 8);
            }
            {
                uint8_t start_p[4] = {
                    (uint8_t)(s_audio_handle & 0xFFU),
                    (uint8_t)((s_audio_handle >> 8) & 0xFFU),
                    WICED_AUDIO_SF_48K,
                    WICED_AUDIO_CH_STEREO
                };
                (void)send_wiced_cmd(WICED_CMD_AUDIO_START, start_p, 4U);
            }
            break;

        case WICED_EVT_AUDIO_STARTED:
            s_unconnected_timer_active = false;
            s_bt_drain_active = false;
            set_state(CYBT_STATE_STREAMING, s_now_ms);
            hal_audio_set_bt_out_mute(true);
            hal_diag_log("BT stream");
            break;

        case WICED_EVT_AUDIO_STOPPED:
            if (s_state == CYBT_STATE_STREAMING) {
                /* Keep local speaker/HP muted briefly (30 ms) so in-flight I2S DMA drains
                 * without a burst or pop; do NOT force-pause transport. */
                s_bt_drain_active = true;
                s_bt_drain_until_ms = s_now_ms + CYBT_DISCONNECT_DRAIN_MS;
                set_state(CYBT_STATE_IDLE, s_now_ms);
            } else {
                s_bt_drain_active = false;
                hal_audio_set_bt_out_mute(false);
            }
            if (!s_unconnected_timer_active) {
                s_unconnected_since_ms = s_now_ms;
                s_unconnected_timer_active = true;
            }
            break;

        case WICED_EVT_AUDIO_DISCONNECTED:
        case WICED_EVT_AUDIO_CONN_FAILED:
            s_connect_in_flight = false;
            s_audio_handle = 0U;
            if (s_state == CYBT_STATE_STREAMING) {
                s_bt_drain_active = true;
                s_bt_drain_until_ms = s_now_ms + CYBT_DISCONNECT_DRAIN_MS;
            } else {
                s_bt_drain_active = false;
                hal_audio_set_bt_out_mute(false);
            }
            if (!s_unconnected_timer_active) {
                s_unconnected_since_ms = s_now_ms;
                s_unconnected_timer_active = true;
            }
            set_state(CYBT_STATE_IDLE, s_now_ms);
            hal_diag_log("BT err");
            break;

        default:
            break;
    }
}

void hal_cybt_a2dp_init(void) {
    wiced_hci_parser_init(&s_parser);
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_state = CYBT_STATE_OFF;
    s_want_scan_on_boot = false;
    s_connect_in_flight = false;
    s_unconnected_timer_active = false;
    s_bt_drain_active = false;
    s_audio_handle = 0U;

    size_t bda_len = 0U;
    s_has_peer_bda = hal_nvs_read(CYBT_NVS_KEY_PEER_BDA, s_peer_bda, 6U, &bda_len) && (bda_len == 6U);
    size_t nv_len = 0U;
    if (hal_nvs_read(CYBT_NVS_KEY_NVRAM_BLOB, s_nvram_blob, sizeof(s_nvram_blob), &nv_len)) {
        s_nvram_len = nv_len;
    } else {
        s_nvram_len = 0U;
    }

    hal_audio_set_bt_out_mute(false);
    cybt_hw_power_off();
}

void hal_cybt_a2dp_power_off(void) {
    if (s_state == CYBT_STATE_STREAMING) {
        uint8_t p[2] = { (uint8_t)(s_audio_handle & 0xFFU), (uint8_t)((s_audio_handle >> 8) & 0xFFU) };
        (void)send_wiced_cmd(WICED_CMD_AUDIO_STOP, p, 2U);
    }
    if (s_state == CYBT_STATE_CONNECTING || s_state == CYBT_STATE_STREAMING) {
        uint8_t p[2] = { (uint8_t)(s_audio_handle & 0xFFU), (uint8_t)((s_audio_handle >> 8) & 0xFFU) };
        (void)send_wiced_cmd(WICED_CMD_AUDIO_DISCONNECT, p, 2U);
    }
    s_state = CYBT_STATE_OFF;
    s_connect_in_flight = false;
    s_want_scan_on_boot = false;
    s_unconnected_timer_active = false;
    s_bt_drain_active = false;
    s_audio_handle = 0U;
    hal_audio_set_bt_out_mute(false);
    cybt_hw_power_off();
}

void hal_cybt_a2dp_toggle(uint32_t now_ms) {
    if (s_state == CYBT_STATE_OFF) {
        s_want_scan_on_boot = !s_has_peer_bda;
        set_state(CYBT_STATE_BOOTING, now_ms);
        cybt_hw_power_on(now_ms);
    } else {
        hal_cybt_a2dp_power_off();
    }
}

void hal_cybt_a2dp_start_pair_scan(uint32_t now_ms) {
    s_connect_in_flight = false;
    if (s_state == CYBT_STATE_OFF) {
        s_want_scan_on_boot = true;
        set_state(CYBT_STATE_BOOTING, now_ms);
        cybt_hw_power_on(now_ms);
    } else {
        start_inquiry(now_ms);
    }
}

void hal_cybt_a2dp_poll(uint32_t now_ms) {
    s_now_ms = now_ms;
#ifndef DUBSPECIAL_HOST_TEST
    if (s_hw_phase == CYBT_HW_RESET_LOW && (int32_t)(now_ms - s_hw_phase_until_ms) >= 0) {
        bsp_gpio_write(SP1_PIN_BT_RESET, true);
        s_hw_phase = CYBT_HW_STRAP_HOLD;
        s_hw_phase_until_ms = now_ms + 50U;
    } else if (s_hw_phase == CYBT_HW_STRAP_HOLD && (int32_t)(now_ms - s_hw_phase_until_ms) >= 0) {
        cybt_hw_configure_uarte(UARTE_BAUD_115200, true);
        s_hw_phase = CYBT_HW_UART_READY;
        s_state_enter_ms = now_ms;
        s_boot_probe_step = 0U;
    }
#endif
    uint8_t b;
    while (rx_ring_pop(&b)) {
        wiced_hci_parser_feed(&s_parser, &b, 1U, on_wiced_frame, NULL);
    }

    if (s_bt_drain_active && (int32_t)(now_ms - s_bt_drain_until_ms) >= 0) {
        s_bt_drain_active = false;
        if (s_state != CYBT_STATE_STREAMING) {
            hal_audio_set_bt_out_mute(false);
        }
    }

    /* 60 s unconnected auto-sleep: stop retrying/scanning and power off BT radio */
    if (s_state != CYBT_STATE_OFF &&
        s_state != CYBT_STATE_BOOTING &&
        s_state != CYBT_STATE_STREAMING &&
        s_unconnected_timer_active &&
        (uint32_t)(now_ms - s_unconnected_since_ms) >= CYBT_UNCONNECTED_SLEEP_MS) {
        if (s_state == CYBT_STATE_SCANNING) {
            uint8_t stop_inq[1] = { 0U };
            (void)send_wiced_cmd(WICED_CMD_INQUIRY, stop_inq, 1U);
        }
        hal_diag_log("BT sleep");
        hal_cybt_a2dp_power_off();
        return;
    }

    /* State timeouts, active read-only boot probe & IDLE recovery */
    uint32_t elapsed = (uint32_t)(now_ms - s_state_enter_ms);
    if (s_state == CYBT_STATE_BOOTING && s_hw_phase == CYBT_HW_UART_READY) {
#ifndef DUBSPECIAL_HOST_TEST
        if (s_parser.frames == 0U) {
            if (s_boot_probe_step == 0U && elapsed >= 450U) {
                s_boot_probe_step = 1U;
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            } else if (s_boot_probe_step == 1U && elapsed >= 1100U) {
                s_boot_probe_step = 2U;
                cybt_hw_configure_uarte(UARTE_BAUD_115200, false);
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            } else if (s_boot_probe_step == 2U && elapsed >= 1750U) {
                s_boot_probe_step = 3U;
                cybt_hw_configure_uarte(UARTE_BAUD_921600, true);
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            } else if (s_boot_probe_step == 3U && elapsed >= 2400U) {
                s_boot_probe_step = 4U;
                cybt_hw_configure_uarte(UARTE_BAUD_1000000, true);
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            } else if (s_boot_probe_step == 4U && elapsed >= 3100U) {
                s_boot_probe_step = 5U;
                cybt_hw_configure_uarte(UARTE_BAUD_921600, false);
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            } else if (s_boot_probe_step == 5U && elapsed >= 3800U) {
                s_boot_probe_step = 6U;
                cybt_hw_configure_uarte(UARTE_BAUD_1000000, false);
                (void)send_wiced_cmd(WICED_CMD_READ_LOCAL_BDA, NULL, 0U);
            }
        }
#endif
        if (elapsed >= 6000U) {
#ifndef DUBSPECIAL_HOST_TEST
            hal_diag_log_kv("BT err rx", s_rx_bytes);
            hal_diag_log_kv("BT err frm", s_parser.frames);
            hal_diag_log_kv("BT err jnk", s_parser.junk_bytes);
            hal_diag_log_kv("BT err cts", bsp_gpio_read(SP1_PIN_BT_UART_CTS) ? 1U : 0U);
            hal_diag_log("BT off");
#endif
            hal_cybt_a2dp_power_off();
        }
    } else if (s_state == CYBT_STATE_SCANNING && elapsed >= 30000U) {
        uint8_t stop_inq[1] = { 0U };
        (void)send_wiced_cmd(WICED_CMD_INQUIRY, stop_inq, 1U);
        set_state(CYBT_STATE_IDLE, now_ms);
    } else if (s_state == CYBT_STATE_CONNECTING && elapsed >= 15000U) {
        s_connect_in_flight = false;
        set_state(CYBT_STATE_IDLE, now_ms);
    } else if (s_state == CYBT_STATE_IDLE && elapsed >= 15000U) {
        if (s_has_peer_bda && !s_connect_in_flight) {
            send_audio_connect(s_peer_bda, now_ms);
        } else {
            hal_diag_log("BT off");
            hal_cybt_a2dp_power_off();
        }
    }
}

cybt_a2dp_state_t hal_cybt_a2dp_get_state(void) {
    return s_state;
}

bool hal_cybt_a2dp_is_streaming(void) {
    return s_state == CYBT_STATE_STREAMING;
}

bool hal_cybt_a2dp_has_saved_peer(void) {
    return s_has_peer_bda;
}

#ifdef DUBSPECIAL_HOST_TEST
void hal_cybt_a2dp_host_reset(void) {
    memset(s_peer_bda, 0, sizeof(s_peer_bda));
    memset(s_nvram_blob, 0, sizeof(s_nvram_blob));
    s_nvram_len = 0U;
    s_has_peer_bda = false;
    s_host_tx_head = 0U;
    s_host_tx_tail = 0U;
    s_host_tx_q_head = 0U;
    s_host_tx_q_tail = 0U;
    hal_cybt_a2dp_init();
}

void hal_cybt_a2dp_host_inject_rx(const uint8_t *data, size_t len) {
    if (!data) return;
    for (size_t i = 0U; i < len; i++) {
        rx_ring_push(data[i]);
    }
}

size_t hal_cybt_a2dp_host_pop_tx(uint8_t *out, size_t max_len) {
    if (!out || s_host_tx_q_head == s_host_tx_q_tail) return 0U;
    uint16_t n = s_host_tx_lens[s_host_tx_q_tail];
    s_host_tx_q_tail = (uint8_t)((s_host_tx_q_tail + 1U) % 16U);
    if ((size_t)n > max_len) n = (uint16_t)max_len;
    for (uint16_t i = 0U; i < n; i++) {
        out[i] = s_host_tx_buf[s_host_tx_tail];
        s_host_tx_tail = (uint16_t)((s_host_tx_tail + 1U) % sizeof(s_host_tx_buf));
    }
    return n;
}
#endif
