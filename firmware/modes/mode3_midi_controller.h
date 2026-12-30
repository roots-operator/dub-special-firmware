/*
 * (   (  ( dub+special )  )   ) — Mode 3: USB-MIDI 1.0 & TRS Type-A Controller
 *
 * - Class-compliant USB-MIDI 1.0 + simultaneous 3.5mm TRS Type-A MIDI Out
 * - Single & dual simultaneous SP-1 support:
 *     Unit A: Ch 1, VID 0x1209 PID 0x5350 "dub+special SP-1 #1"
 *     Unit B: Ch 2, VID 0x1209 PID 0x5351 "dub+special SP-1 #2"
 * - Unit 1 vs Unit 2 selected strictly by boot chords (no runtime ••+T4 toggle):
 *     •• + T3 -> Unit A (Ch 1, PID 0x5350)
 *     •• + T4 -> Unit B (Ch 2, PID 0x5351)
 * - 4 banks per unit (cycled via •• + Vol+ / Vol-) mapped 1:1 to dubrecord.com / kibo-midi-v2
 * - On-device momentary hold + double-tap latch for Echo/FX2 sends & Siren fire
 * - Tracked absolute 0..127 stepped CCs on Vol± / Rocker (no PitchBend 0xE0)
 * - MIDI Universal Device Inquiry (F0 7E 7F 06 01 F7) SysEx reply
 * - Bidirectional bound-CC & Note LED feedback (latch-safe, zero echo loop)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_MODE3_MIDI_CONTROLLER_H
#define SP1_MODES_MODE3_MIDI_CONTROLLER_H

#include "../hal/hal_usbd_midi1.h"
#include "../hal/sp1_live_state.h"
#include "../ui/button_ladder.h"
#include "../ui/fader_pickup.h"
#include "../ui/led_views.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODE3_NUM_BANKS            4U
#define MODE3_NVS_KEY_UNIT_ID      0x0003U
#define MODE3_FADER_MIN_PERIOD_MS  4U   /* 250 Hz per-fader cap (4 ms latency) */
#define MODE3_FADER_SLEEP_MS       200U /* Auto-sleep after 200 ms of no CC emission */
#define MODE3_RX_ECHO_GUARD_MS     250U /* Suppress inbound CC overwrite right after TX */
#define MODE3_FADER_WAKE_STEPS     1.50f
#define MODE3_FADER_AWAKE_STEPS    0.65f
#define MODE3_FADER_ALPHA_SLEEP    0.14f
#define MODE3_FADER_ALPHA_AWAKE    0.48f

typedef enum {
    MODE3_BTN_KIND_NOTE    = 0,
    MODE3_BTN_KIND_STEP_CC = 1
} mode3_btn_kind_t;

typedef struct {
    mode3_btn_kind_t kind;
    uint8_t          num;  /* MIDI note or CC number */
    int8_t           step; /* For STEP_CC: e.g. +8 or -8 */
} mode3_btn_map_t;

#define MODE3_FN_NOTE_NONE         0xFFU

typedef struct {
    uint8_t         fader_cc[4];
    uint8_t         track_note[4];
    uint8_t         fn_track_note[4]; /* 0xFF = unmapped */
    mode3_btn_map_t play_btn;
    mode3_btn_map_t fwd_btn;
    mode3_btn_map_t rwd_btn;
    mode3_btn_map_t vol_up_btn;
    mode3_btn_map_t vol_down_btn;
    uint8_t         fn_play_note;     /* 0xFF = unmapped */
    uint8_t         fn_fwd_note;      /* 0xFF = unmapped */
    uint8_t         fn_rwd_note;      /* 0xFF = unmapped */
    uint8_t         track_latch_mask;    /* bit i (0..3): T(i+1) hold + 2x latch */
    uint8_t         fn_track_latch_mask; /* bit i (0..3): FN+T(i+1) hold + 2x latch */
    bool            play_latchable;
} mode3_bank_map_t;

typedef struct {
    hal_usbd_unit_t unit;
    uint8_t         midi_channel; /* 0 = Ch 1 (Unit A), 1 = Ch 2 (Unit B) */
    uint8_t         bank;         /* 0..3 */

    /* Soft-takeover & sleep/wake adaptive hysteresis smoothing */
    fader_pickup_t  pickup;
    float           smooth_fader[4];
    int16_t         last_sent_cc[4];
    uint32_t        last_fader_tx_ms[4];
    bool            fader_awake[4];
    uint32_t        fader_active_ms[4];
    bool            fader_tx_seen[4];
    uint8_t         cc_abs_state[128]; /* Tracked absolute values 0..127 across CCs */

    /* Bidirectional host -> SP-1 LED feedback */
    uint8_t         cc_led_feedback[4];
    bool            note_led_feedback[4];
    uint8_t         note_led_bitset[16]; /* Persists all 128 note states across banks */
    uint8_t         local_flash[4];
    uint32_t        held_note_mask;
    uint8_t         track_latch_mask;
    uint8_t         track_unlatch_suppress;
    uint8_t         fn_track_held_mask;
    uint8_t         fn_track_latch_mask;
    uint8_t         fn_track_unlatch_suppress;
    uint8_t         fn_btn_held_mask; /* bit0=Play, bit1=FWD, bit2=RWD */
    bool            siren_latched;
    bool            siren_unlatch_suppress;
    float           last_fader_phys[4];
    uint32_t        last_update_ms;

    /* SysEx assembly buffer for Universal Device Inquiry */
    uint8_t         sysex_buf[32];
    uint8_t         sysex_len;
    bool            in_sysex;
} mode3_midi_controller_t;

void mode3_init(mode3_midi_controller_t *m, bool boot_override, hal_usbd_unit_t boot_unit);
void mode3_set_bank(mode3_midi_controller_t *m, uint8_t bank);
void mode3_set_unit(mode3_midi_controller_t *m, hal_usbd_unit_t unit, bool persist_nvs);

const mode3_bank_map_t *mode3_get_active_bank_map(const mode3_midi_controller_t *m);

void mode3_handle_controls(mode3_midi_controller_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms);

/* Processes an incoming unpacked 1..3 byte MIDI packet (bound CC, Note LED, SysEx Inquiry) */
void mode3_process_rx_msg(mode3_midi_controller_t *m, const uint8_t *msg, size_t len);

void mode3_fill_led_view(const mode3_midi_controller_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         led_mode3_view_t *out_view);

void mode3_apply_ctrl_cmd(mode3_midi_controller_t *m, const sp1_ctrl_cmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_MODE3_MIDI_CONTROLLER_H */
