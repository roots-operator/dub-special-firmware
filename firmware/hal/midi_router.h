/*
 * dub+special SP-1 Pluggable MIDI Router
 * Routes outgoing MIDI & 24-PPQN clock to pluggable midi_sink_t backends:
 * - usb_midi1_sink (USB-MIDI 1.0)
 * - trs_midi_sink  (right 3.5mm TRS Type-A MIDI/PO-sync jack)
 * - Optional clean-room CYBT-353027-02 UART0 WICED-HCI 0xF0 BLE-MIDI hook
 *   (#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI, compiled OFF by default; zero blobs)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef MIDI_ROUTER_H
#define MIDI_ROUTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MIDI_ROUTER_MAX_SINKS 4U

typedef struct midi_sink {
    const char *name;
    bool (*send_msg)(const uint8_t *msg, size_t len, void *ctx);
    bool (*send_realtime)(uint8_t rt_byte, void *ctx);
    void (*set_enabled)(bool enable, void *ctx);
    bool (*is_enabled)(void *ctx);
    void *ctx;
} midi_sink_t;

typedef void (*midi_rx_cb_t)(const uint8_t *msg, size_t len, void *user_ctx);

void midi_router_init(void);
bool midi_router_register_sink(const midi_sink_t *sink);
bool midi_router_set_sink_enabled(const char *name, bool enable);
bool midi_router_is_sink_enabled(const char *name);

/* Dispatch to all currently enabled sinks */
void midi_router_send(const uint8_t *msg, size_t len);
void midi_router_send_realtime(uint8_t rt_byte);

/* Convenience MIDI 1.0 channel voice helpers */
void midi_router_note_on(uint8_t ch, uint8_t note, uint8_t vel);
void midi_router_note_off(uint8_t ch, uint8_t note, uint8_t vel);
void midi_router_cc(uint8_t ch, uint8_t cc, uint8_t val);
void midi_router_pitch_bend(uint8_t ch, uint16_t bend14);
void midi_router_program_change(uint8_t ch, uint8_t program);

void midi_router_set_rx_callback(midi_rx_cb_t cb, void *user_ctx);
void midi_router_poll(void);

/* Built-in clean-room sinks */
const midi_sink_t *midi_router_usb_sink(void);
const midi_sink_t *midi_router_trs_sink(void);
#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
const midi_sink_t *midi_router_cybt_ble_sink(void);
#endif

#endif /* MIDI_ROUTER_H */
