/*
 * dub+special SP-1 Pluggable MIDI Router
 *
 * SPDX-License-Identifier: MIT
 */

#include "midi_router.h"
#include "hal_usbd_midi1.h"
#include "hal_trs_midi.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

static const midi_sink_t *s_sinks[MIDI_ROUTER_MAX_SINKS];
static size_t s_num_sinks = 0U;
static midi_rx_cb_t s_rx_cb = NULL;
static void *s_rx_ctx = NULL;

/* =========================================================================
 * Built-in USB-MIDI 1.0 Sink
 * ========================================================================= */
static bool s_usb_enabled = true;

static bool usb_sink_send_msg(const uint8_t *msg, size_t len, void *ctx) {
    (void)ctx;
    if (!s_usb_enabled) return false;
    return hal_usbd_midi1_send_msg(msg, len);
}

static bool usb_sink_send_rt(uint8_t rt_byte, void *ctx) {
    (void)ctx;
    if (!s_usb_enabled) return false;
    return hal_usbd_midi1_send_msg(&rt_byte, 1U);
}

static void usb_sink_set_enabled(bool enable, void *ctx) {
    (void)ctx;
    s_usb_enabled = enable;
}

static bool usb_sink_is_enabled(void *ctx) {
    (void)ctx;
    return s_usb_enabled;
}

static const midi_sink_t s_usb_sink = {
    .name          = "usb_midi1",
    .send_msg      = usb_sink_send_msg,
    .send_realtime = usb_sink_send_rt,
    .set_enabled   = usb_sink_set_enabled,
    .is_enabled    = usb_sink_is_enabled,
    .ctx           = NULL
};

const midi_sink_t *midi_router_usb_sink(void) {
    return &s_usb_sink;
}

/* =========================================================================
 * Built-in Right 3.5mm TRS Type-A MIDI Out Sink (P0.20 Tip / P0.23 Ring PNP)
 * ========================================================================= */
static bool trs_sink_send_msg(const uint8_t *msg, size_t len, void *ctx) {
    (void)ctx;
    return hal_trs_midi_send(msg, len);
}

static bool trs_sink_send_rt(uint8_t rt_byte, void *ctx) {
    (void)ctx;
    return hal_trs_midi_send_realtime(rt_byte);
}

static void trs_sink_set_enabled(bool enable, void *ctx) {
    (void)ctx;
    hal_trs_midi_set_enabled(enable);
}

static bool trs_sink_is_enabled(void *ctx) {
    (void)ctx;
    return hal_trs_midi_is_enabled();
}

static const midi_sink_t s_trs_sink = {
    .name          = "trs_midi",
    .send_msg      = trs_sink_send_msg,
    .send_realtime = trs_sink_send_rt,
    .set_enabled   = trs_sink_set_enabled,
    .is_enabled    = trs_sink_is_enabled,
    .ctx           = NULL
};

const midi_sink_t *midi_router_trs_sink(void) {
    return &s_trs_sink;
}

/* =========================================================================
 * Optional Clean-Room CYBT-353027-02 UART0 WICED-HCI 0xF0 BLE-MIDI Sink
 * Compiled OFF by default; zero proprietary Infineon binary blobs.
 * ========================================================================= */
#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
static bool s_cybt_enabled = false;

static bool cybt_send_wiced_midi(const uint8_t *msg, size_t len) {
    if (!s_cybt_enabled || !msg || len == 0U || len > 3U) {
        return false;
    }
    /* WICED-HCI packet framing: [0x19, opcode_lo=0xF0, opcode_hi=0x00, len_lo, len_hi, payload...] */
#ifndef DUBSPECIAL_HOST_TEST
    static uint8_t hci_buf[8];
    hci_buf[0] = 0x19U;
    hci_buf[1] = 0xF0U;
    hci_buf[2] = 0x00U;
    hci_buf[3] = (uint8_t)len;
    hci_buf[4] = 0x00U;
    memcpy(&hci_buf[5], msg, len);
    NRF_UARTE0->EVENTS_ENDTX = 0UL;
    NRF_UARTE0->TXD.PTR = (uint32_t)hci_buf;
    NRF_UARTE0->TXD.MAXCNT = (uint32_t)(5U + len);
    NRF_UARTE0->TASKS_STARTTX = 1UL;
    uint32_t guard = 50000UL;
    while (NRF_UARTE0->EVENTS_ENDTX == 0UL && --guard > 0UL) {}
#else
    (void)msg;
    (void)len;
#endif
    return true;
}

static bool cybt_sink_send_msg(const uint8_t *msg, size_t len, void *ctx) {
    (void)ctx;
    return cybt_send_wiced_midi(msg, len);
}

static bool cybt_sink_send_rt(uint8_t rt_byte, void *ctx) {
    (void)ctx;
    return cybt_send_wiced_midi(&rt_byte, 1U);
}

static void cybt_sink_set_enabled(bool enable, void *ctx) {
    (void)ctx;
    s_cybt_enabled = enable;
    bsp_gpio_write(SP1_PIN_BT_RESET, enable);
}

static bool cybt_sink_is_enabled(void *ctx) {
    (void)ctx;
    return s_cybt_enabled;
}

static const midi_sink_t s_cybt_sink = {
    .name          = "cybt_ble_midi",
    .send_msg      = cybt_sink_send_msg,
    .send_realtime = cybt_sink_send_rt,
    .set_enabled   = cybt_sink_set_enabled,
    .is_enabled    = cybt_sink_is_enabled,
    .ctx           = NULL
};

const midi_sink_t *midi_router_cybt_ble_sink(void) {
    return &s_cybt_sink;
}
#endif /* CONFIG_DUBSPECIAL_CYBT_BLE_MIDI */

/* =========================================================================
 * Router Core
 * ========================================================================= */
void midi_router_init(void) {
    memset(s_sinks, 0, sizeof(s_sinks));
    s_num_sinks = 0U;
    s_usb_enabled = true;
    (void)midi_router_register_sink(&s_usb_sink);
    (void)midi_router_register_sink(&s_trs_sink);
#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
    (void)midi_router_register_sink(&s_cybt_sink);
#endif
}

bool midi_router_register_sink(const midi_sink_t *sink) {
    if (!sink || !sink->name || s_num_sinks >= MIDI_ROUTER_MAX_SINKS) {
        return false;
    }
    for (size_t i = 0; i < s_num_sinks; i++) {
        if (strcmp(s_sinks[i]->name, sink->name) == 0) {
            s_sinks[i] = sink;
            return true;
        }
    }
    s_sinks[s_num_sinks++] = sink;
    return true;
}

static const midi_sink_t *find_sink(const char *name) {
    if (!name) return NULL;
    for (size_t i = 0; i < s_num_sinks; i++) {
        if (strcmp(s_sinks[i]->name, name) == 0) {
            return s_sinks[i];
        }
    }
    return NULL;
}

bool midi_router_set_sink_enabled(const char *name, bool enable) {
    const midi_sink_t *s = find_sink(name);
    if (!s || !s->set_enabled) {
        return false;
    }
    s->set_enabled(enable, s->ctx);
    return true;
}

bool midi_router_is_sink_enabled(const char *name) {
    const midi_sink_t *s = find_sink(name);
    if (!s || !s->is_enabled) {
        return false;
    }
    return s->is_enabled(s->ctx);
}

void midi_router_send(const uint8_t *msg, size_t len) {
    if (!msg || len == 0U || len > 3U) {
        return;
    }
    for (size_t i = 0; i < s_num_sinks; i++) {
        const midi_sink_t *s = s_sinks[i];
        if (s->is_enabled && !s->is_enabled(s->ctx)) {
            continue;
        }
        if (s->send_msg) {
            (void)s->send_msg(msg, len, s->ctx);
        }
    }
}

void midi_router_send_realtime(uint8_t rt_byte) {
    for (size_t i = 0; i < s_num_sinks; i++) {
        const midi_sink_t *s = s_sinks[i];
        if (s->is_enabled && !s->is_enabled(s->ctx)) {
            continue;
        }
        if (s->send_realtime) {
            (void)s->send_realtime(rt_byte, s->ctx);
        }
    }
}

void midi_router_note_on(uint8_t ch, uint8_t note, uint8_t vel) {
    uint8_t msg[3] = { (uint8_t)(0x90U | (ch & 0x0FU)), (uint8_t)(note & 0x7FU), (uint8_t)(vel & 0x7FU) };
    midi_router_send(msg, 3U);
}

void midi_router_note_off(uint8_t ch, uint8_t note, uint8_t vel) {
    uint8_t msg[3] = { (uint8_t)(0x80U | (ch & 0x0FU)), (uint8_t)(note & 0x7FU), (uint8_t)(vel & 0x7FU) };
    midi_router_send(msg, 3U);
}

void midi_router_cc(uint8_t ch, uint8_t cc, uint8_t val) {
    uint8_t msg[3] = { (uint8_t)(0xB0U | (ch & 0x0FU)), (uint8_t)(cc & 0x7FU), (uint8_t)(val & 0x7FU) };
    midi_router_send(msg, 3U);
}

void midi_router_pitch_bend(uint8_t ch, uint16_t bend14) {
    uint16_t v = bend14 & 0x3FFFU;
    uint8_t msg[3] = { (uint8_t)(0xE0U | (ch & 0x0FU)), (uint8_t)(v & 0x7FU), (uint8_t)((v >> 7) & 0x7FU) };
    midi_router_send(msg, 3U);
}

void midi_router_program_change(uint8_t ch, uint8_t program) {
    uint8_t msg[2] = { (uint8_t)(0xC0U | (ch & 0x0FU)), (uint8_t)(program & 0x7FU) };
    midi_router_send(msg, 2U);
}

void midi_router_set_rx_callback(midi_rx_cb_t cb, void *user_ctx) {
    s_rx_cb = cb;
    s_rx_ctx = user_ctx;
}

void midi_router_poll(void) {
    hal_usbd_midi1_poll();
    uint8_t pkt4[4];
    while (hal_usbd_midi1_poll_rx(pkt4)) {
        uint8_t msg[3];
        size_t len = hal_usbd_midi1_unpack_packet(pkt4, msg);
        if (len > 0U && s_rx_cb != NULL) {
            s_rx_cb(msg, len, s_rx_ctx);
        }
    }
}
