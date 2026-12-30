/*
 * (   (  ( dub+special )  )   ) — Mode 3: USB-MIDI 1.0 & TRS Type-A Controller
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "mode3_midi_controller.h"
#include "../hal/hal_nvs.h"
#include "../hal/hal_trs_midi.h"
#include "../hal/midi_router.h"
#include <stdlib.h>
#include <string.h>

static const mode3_bank_map_t s_unit_a_banks[MODE3_NUM_BANKS] = {
    /* Bank 1 (Default Unit A, Ch 1): Drums/Bass/Riddim/Horns + Echo/FX2 sends + Siren/Synare/Transport */
    {
        .fader_cc           = { 19U, 23U, 27U, 31U },
        .track_note         = { 1U, 4U, 7U, 10U },     /* ch0..3.echo (hold / dbl-tap latch) */
        .fn_track_note      = { 3U, 6U, 9U, 12U },     /* ch0..3.rev  (hold / dbl-tap latch) */
        .play_btn           = { MODE3_BTN_KIND_NOTE, 27U, 0 },   /* siren.fire (hold / dbl-tap latch) */
        .fwd_btn            = { MODE3_BTN_KIND_NOTE, 26U, 0 },   /* synare.hitHigh */
        .rwd_btn            = { MODE3_BTN_KIND_NOTE, 28U, 0 },   /* synare.hitLow */
        .vol_up_btn         = { MODE3_BTN_KIND_STEP_CC, 57U, +8 }, /* echo.returnLvl +8 */
        .vol_down_btn       = { MODE3_BTN_KIND_STEP_CC, 57U, -8 }, /* echo.returnLvl -8 */
        .fn_play_note       = 60U,                     /* transport.toggle */
        .fn_fwd_note        = 8U,                      /* cue.DROP */
        .fn_rwd_note        = 63U,                     /* transport.pullup */
        .track_latch_mask    = 0x0FU,
        .fn_track_latch_mask = 0x0FU,
        .play_latchable      = true
    },
    /* Bank 2: Space Echo & Reverb/FX2 Strip */
    {
        .fader_cc           = { 54U, 55U, 57U, 61U },
        .track_note         = { 19U, 21U, 22U, 24U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 25U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_STEP_CC, 56U, +8 },
        .rwd_btn            = { MODE3_BTN_KIND_STEP_CC, 56U, -8 },
        .vol_up_btn         = { MODE3_BTN_KIND_STEP_CC, 62U, +8 },
        .vol_down_btn       = { MODE3_BTN_KIND_STEP_CC, 62U, -8 },
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x00U,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    },
    /* Bank 3: Siren / Synare / Sample Pads / Director Cues (Notes 34/35 avoid ch2/ch3.rev 9/12) */
    {
        .fader_cc           = { 74U, 71U, 72U, 62U },
        .track_note         = { 26U, 28U, 29U, 30U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 27U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_NOTE, 11U, 0 },
        .rwd_btn            = { MODE3_BTN_KIND_NOTE, 8U, 0 },
        .vol_up_btn         = { MODE3_BTN_KIND_NOTE, 34U, 0 }, /* cue.BREAKDOWN */
        .vol_down_btn       = { MODE3_BTN_KIND_NOTE, 35U, 0 }, /* cue.BUILD */
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x00U,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    },
    /* Bank 4: Vocals/Master & 5-Way Preamp Isolator */
    {
        .fader_cc           = { 49U, 53U, 82U, 13U },
        .track_note         = { 41U, 42U, 43U, 44U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 57U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_STEP_CC, 0U, +8 },
        .rwd_btn            = { MODE3_BTN_KIND_STEP_CC, 0U, -8 },
        .vol_up_btn         = { MODE3_BTN_KIND_NOTE, 38U, 0 },
        .vol_down_btn       = { MODE3_BTN_KIND_NOTE, 39U, 0 },
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x00U,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    }
};

static const mode3_bank_map_t s_unit_b_banks[MODE3_NUM_BANKS] = {
    /* Bank 1 (Default Unit B, Ch 2): Vocals/Master/Echo Time/FB + Echo/FX2 Sends + Global FX + Cues/Cycle */
    {
        .fader_cc            = { 49U, 53U, 54U, 55U },
        .track_note          = { 13U, 16U, 19U, 21U },  /* ch4.echo, master.echo [latch], echo.loop, echo.pingPong [toggle] */
        .fn_track_note       = { 15U, 18U, 22U, 24U },  /* ch4.rev, master.rev [latch], rev.fxSwap, rev.mute [toggle] */
        .play_btn            = { MODE3_BTN_KIND_NOTE, 11U, 0 },   /* cue.THROW */
        .fwd_btn             = { MODE3_BTN_KIND_NOTE, 70U, 0 },   /* siren.cyclePreset */
        .rwd_btn             = { MODE3_BTN_KIND_NOTE, 71U, 0 },   /* synare.cycleMode */
        .vol_up_btn          = { MODE3_BTN_KIND_STEP_CC, 61U, +8 }, /* rev.returnLvl +8 */
        .vol_down_btn        = { MODE3_BTN_KIND_STEP_CC, 61U, -8 }, /* rev.returnLvl -8 */
        .fn_play_note        = 25U,                     /* reverb.crash */
        .fn_fwd_note         = 12U,                     /* cue.BUILD */
        .fn_rwd_note         = 9U,                      /* cue.BREAKDOWN */
        .track_latch_mask    = 0x03U,                   /* T1/T2 only (ch4.echo, master.echo) */
        .fn_track_latch_mask = 0x03U,                   /* FN+T1/T2 only (ch4.rev, master.rev) */
        .play_latchable      = false
    },
    /* Bank 2: Ch 4 / Master Sends & Preamp HP */
    {
        .fader_cc           = { 0U, 82U, 57U, 61U },
        .track_note         = { 13U, 16U, 15U, 18U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 25U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_STEP_CC, 62U, +8 },
        .rwd_btn            = { MODE3_BTN_KIND_STEP_CC, 62U, -8 },
        .vol_up_btn         = { MODE3_BTN_KIND_NOTE, 36U, 0 },
        .vol_down_btn       = { MODE3_BTN_KIND_NOTE, 37U, 0 },
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x0FU,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    },
    /* Bank 3: Preamp 5-Band Isolator */
    {
        .fader_cc           = { 13U, 14U, 15U, 16U },
        .track_note         = { 41U, 42U, 43U, 44U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 57U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_STEP_CC, 17U, +8 },
        .rwd_btn            = { MODE3_BTN_KIND_STEP_CC, 17U, -8 },
        .vol_up_btn         = { MODE3_BTN_KIND_STEP_CC, 82U, +8 },
        .vol_down_btn       = { MODE3_BTN_KIND_STEP_CC, 82U, -8 },
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x00U,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    },
    /* Bank 4: Siren / Director Cues & Personas */
    {
        .fader_cc           = { 74U, 71U, 72U, 62U },
        .track_note         = { 11U, 8U, 9U, 12U },
        .fn_track_note      = { MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE, MODE3_FN_NOTE_NONE },
        .play_btn           = { MODE3_BTN_KIND_NOTE, 27U, 0 },
        .fwd_btn            = { MODE3_BTN_KIND_NOTE, 36U, 0 },
        .rwd_btn            = { MODE3_BTN_KIND_NOTE, 37U, 0 },
        .vol_up_btn         = { MODE3_BTN_KIND_NOTE, 38U, 0 },
        .vol_down_btn       = { MODE3_BTN_KIND_NOTE, 39U, 0 },
        .fn_play_note       = MODE3_FN_NOTE_NONE,
        .fn_fwd_note        = MODE3_FN_NOTE_NONE,
        .fn_rwd_note        = MODE3_FN_NOTE_NONE,
        .track_latch_mask    = 0x00U,
        .fn_track_latch_mask = 0x00U,
        .play_latchable      = false
    }
};

static void mode3_rx_trampoline(const uint8_t *msg, size_t len, void *ctx) {
    mode3_process_rx_msg((mode3_midi_controller_t *)ctx, msg, len);
}

static void mode3_sync_bank_feedback(mode3_midi_controller_t *m) {
    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t note = bm->track_note[i] & 0x7FU;
        m->note_led_feedback[i] = (m->note_led_bitset[note >> 3] & (1U << (note & 7U))) != 0U;
        uint8_t cc = bm->fader_cc[i] & 0x7FU;
        m->cc_led_feedback[i] = (uint8_t)(((uint16_t)m->cc_abs_state[cc] * 255U) / 127U);
    }
}

static void mode3_release_held_notes(mode3_midi_controller_t *m) {
    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t b = (uint8_t)(1U << i);
        if ((m->held_note_mask & (1UL << i)) != 0U || (m->track_latch_mask & b) != 0U) {
            midi_router_note_off(m->midi_channel, bm->track_note[i], 0U);
        }
        if (bm->fn_track_note[i] != MODE3_FN_NOTE_NONE &&
            ((m->fn_track_held_mask & b) != 0U || (m->fn_track_latch_mask & b) != 0U)) {
            midi_router_note_off(m->midi_channel, bm->fn_track_note[i], 0U);
        }
    }
    if ((((m->held_note_mask & SP1_BTN_PLAY) != 0U) || m->siren_latched) &&
        bm->play_btn.kind == MODE3_BTN_KIND_NOTE) {
        midi_router_note_off(m->midi_channel, bm->play_btn.num, 0U);
    }
    if ((m->held_note_mask & SP1_BTN_FWD) != 0U && bm->fwd_btn.kind == MODE3_BTN_KIND_NOTE) {
        midi_router_note_off(m->midi_channel, bm->fwd_btn.num, 0U);
    }
    if ((m->held_note_mask & SP1_BTN_RWD) != 0U && bm->rwd_btn.kind == MODE3_BTN_KIND_NOTE) {
        midi_router_note_off(m->midi_channel, bm->rwd_btn.num, 0U);
    }
    if ((m->held_note_mask & SP1_BTN_VOL_UP) != 0U && bm->vol_up_btn.kind == MODE3_BTN_KIND_NOTE) {
        midi_router_note_off(m->midi_channel, bm->vol_up_btn.num, 0U);
    }
    if ((m->held_note_mask & SP1_BTN_VOL_DOWN) != 0U && bm->vol_down_btn.kind == MODE3_BTN_KIND_NOTE) {
        midi_router_note_off(m->midi_channel, bm->vol_down_btn.num, 0U);
    }
    if ((m->fn_btn_held_mask & 0x01U) != 0U && bm->fn_play_note != MODE3_FN_NOTE_NONE) {
        midi_router_note_off(m->midi_channel, bm->fn_play_note, 0U);
    }
    if ((m->fn_btn_held_mask & 0x02U) != 0U && bm->fn_fwd_note != MODE3_FN_NOTE_NONE) {
        midi_router_note_off(m->midi_channel, bm->fn_fwd_note, 0U);
    }
    if ((m->fn_btn_held_mask & 0x04U) != 0U && bm->fn_rwd_note != MODE3_FN_NOTE_NONE) {
        midi_router_note_off(m->midi_channel, bm->fn_rwd_note, 0U);
    }
    m->held_note_mask = 0U;
    m->track_latch_mask = 0U;
    m->track_unlatch_suppress = 0U;
    m->fn_track_held_mask = 0U;
    m->fn_track_latch_mask = 0U;
    m->fn_track_unlatch_suppress = 0U;
    m->fn_btn_held_mask = 0U;
    m->siren_latched = false;
    m->siren_unlatch_suppress = false;
}

static void mode3_handle_latch_note(mode3_midi_controller_t *m,
                                    uint8_t note,
                                    bool pressed,
                                    bool double_tap,
                                    bool released,
                                    uint8_t *held_mask,
                                    uint8_t *latch_mask,
                                    uint8_t *suppress_mask,
                                    uint8_t bit) {
    if (pressed) {
        if ((*latch_mask & bit) != 0U) {
            *latch_mask = (uint8_t)(*latch_mask & (uint8_t)~bit);
            *held_mask = (uint8_t)(*held_mask & (uint8_t)~bit);
            *suppress_mask = (uint8_t)(*suppress_mask | bit);
            midi_router_note_off(m->midi_channel, note, 0U);
        } else if (double_tap) {
            *latch_mask = (uint8_t)(*latch_mask | bit);
            *held_mask = (uint8_t)(*held_mask & (uint8_t)~bit);
            *suppress_mask = (uint8_t)(*suppress_mask & (uint8_t)~bit);
            midi_router_note_on(m->midi_channel, note, 127U);
        } else {
            *held_mask = (uint8_t)(*held_mask | bit);
            *suppress_mask = (uint8_t)(*suppress_mask & (uint8_t)~bit);
            midi_router_note_on(m->midi_channel, note, 127U);
        }
    }
    if (released) {
        if ((*latch_mask & bit) != 0U) {
            /* Keep latched Note On active across release */
        } else if ((*suppress_mask & bit) != 0U) {
            *suppress_mask = (uint8_t)(*suppress_mask & (uint8_t)~bit);
        } else if ((*held_mask & bit) != 0U) {
            *held_mask = (uint8_t)(*held_mask & (uint8_t)~bit);
            midi_router_note_off(m->midi_channel, note, 0U);
        }
    }
}

static void mode3_arm_bank_pickup(mode3_midi_controller_t *m) {
    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);
    float targets[4];
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t cc_val = m->cc_abs_state[bm->fader_cc[i] & 0x7FU];
        targets[i] = (float)cc_val / 127.0f;
        m->smooth_fader[i] = targets[i];
        m->last_sent_cc[i] = (int16_t)cc_val;
        m->fader_awake[i] = false;
        m->fader_active_ms[i] = 0U;
        m->fader_tx_seen[i] = false;
    }
    fader_pickup_arm_all(&m->pickup, targets);
}

static void mode3_send_sysex(const uint8_t *data, size_t len) {
    if (!data || len < 2U) return;

    /* USB-MIDI 1.0 SysEx packets (CIN 0x4 start/cont, 0x5/0x6/0x7 end) */
    size_t off = 0U;
    while (off < len) {
        size_t rem = len - off;
        uint8_t pkt4[4] = { 0U, 0U, 0U, 0U };
        if (rem > 3U) {
            pkt4[0] = 0x04U;
            pkt4[1] = data[off];
            pkt4[2] = data[off + 1U];
            pkt4[3] = data[off + 2U];
            off += 3U;
        } else {
            pkt4[0] = (uint8_t)(0x04U + rem); /* 1->0x5, 2->0x6, 3->0x7 */
            for (size_t j = 0U; j < rem; j++) {
                pkt4[1U + j] = data[off + j];
            }
            off += rem;
        }
        (void)hal_usbd_midi1_send_packet(pkt4);
    }

    /* Simultaneous TRS Type-A SysEx if enabled */
    if (hal_trs_midi_is_enabled()) {
        for (size_t i = 0U; i < len; i += 3U) {
            size_t chunk = (len - i > 3U) ? 3U : (len - i);
            (void)hal_trs_midi_send(&data[i], chunk);
        }
    }
}

static void mode3_handle_sysex_complete(mode3_midi_controller_t *m) {
    /* Universal Device Inquiry: F0 7E <dev_id: 7F or unit_id> 06 01 F7 */
    uint8_t unit_id = (m->unit == HAL_USBD_UNIT_A) ? 0x01U : 0x02U;
    if (m->sysex_len == 6U &&
        m->sysex_buf[0] == 0xF0U &&
        m->sysex_buf[1] == 0x7EU &&
        (m->sysex_buf[2] == 0x7FU || m->sysex_buf[2] == unit_id) &&
        m->sysex_buf[3] == 0x06U &&
        m->sysex_buf[4] == 0x01U &&
        m->sysex_buf[5] == 0xF7U) {
        const uint8_t reply[15] = {
            0xF0U, 0x7EU, unit_id, 0x06U, 0x02U,
            0x00U, 0x21U, 0x53U, /* Educational/dev SysEx ID */
            0x01U, 0x00U,        /* Family: SP-1 */
            unit_id, 0x01U,      /* Member: Unit A (0x01) / Unit B (0x02) */
            0x01U, 0x00U,        /* Version */
            0xF7U
        };
        mode3_send_sysex(reply, sizeof(reply));
    }
}

static void mode3_dispatch_btn(mode3_midi_controller_t *m,
                               const mode3_btn_map_t *bm,
                               bool pressed,
                               bool released) {
    if (!bm) return;
    if (bm->kind == MODE3_BTN_KIND_NOTE) {
        if (pressed) {
            midi_router_note_on(m->midi_channel, bm->num, 127U);
        } else if (released) {
            midi_router_note_off(m->midi_channel, bm->num, 0U);
        }
    } else if (bm->kind == MODE3_BTN_KIND_STEP_CC && pressed) {
        uint8_t cc = bm->num & 0x7FU;
        int16_t next = (int16_t)m->cc_abs_state[cc] + (int16_t)bm->step;
        if (next < 0) next = 0;
        if (next > 127) next = 127;
        m->cc_abs_state[cc] = (uint8_t)next;
        midi_router_cc(m->midi_channel, cc, (uint8_t)next);
    }
}

void mode3_init(mode3_midi_controller_t *m, bool boot_override, hal_usbd_unit_t boot_unit) {
    if (!m) return;
    memset(m, 0, sizeof(*m));

    /* Sensible initial tracked CC defaults (e.g., 76% unity on faders -> ~97, 50% -> 64) */
    for (uint8_t i = 0U; i < 128U; i++) {
        m->cc_abs_state[i] = 64U;
    }
    /* Match default MIDI desk values: CC0 Ch4 starts at 0, preamp bands 13..17 start at unity (91) */
    m->cc_abs_state[0] = 0U;
    for (uint8_t i = 13U; i <= 17U; i++) {
        m->cc_abs_state[i] = 91U;
    }
    /* Fader CCs start at 97 (~0 dB unity) so soft-takeover is predictable */
    m->cc_abs_state[19] = 97U;
    m->cc_abs_state[23] = 97U;
    m->cc_abs_state[27] = 97U;
    m->cc_abs_state[31] = 97U;
    m->cc_abs_state[49] = 97U;
    m->cc_abs_state[53] = 97U;
    m->cc_abs_state[57] = 97U;
    m->cc_abs_state[61] = 97U;
    m->cc_abs_state[62] = 97U;
    m->cc_abs_state[82] = 97U;

    hal_usbd_unit_t selected = HAL_USBD_UNIT_A;
    if (boot_override) {
        selected = boot_unit;
    } else {
        uint8_t stored = 0U;
        size_t out_len = 0U;
        if (hal_nvs_read(MODE3_NVS_KEY_UNIT_ID, &stored, sizeof(stored), &out_len) &&
            out_len == 1U && stored <= 1U) {
            selected = (stored == 1U) ? HAL_USBD_UNIT_B : HAL_USBD_UNIT_A;
        }
    }

    fader_pickup_init(&m->pickup, FADER_PICKUP_DEFAULT_THRESH);

    /* Mode 3 enables both USB-MIDI 1.0 and TRS Type-A MIDI Out (engaging CS42L42 HP guard!) */
    midi_router_set_sink_enabled("usb_midi1", true);
    midi_router_set_sink_enabled("trs_midi", true);
    midi_router_set_rx_callback(mode3_rx_trampoline, m);

    mode3_set_unit(m, selected, false);
}

void mode3_set_unit(mode3_midi_controller_t *m, hal_usbd_unit_t unit, bool persist_nvs) {
    if (!m) return;
    mode3_release_held_notes(m);
    m->unit = unit;
    m->midi_channel = (unit == HAL_USBD_UNIT_B) ? 1U : 0U;
    hal_usbd_midi1_set_unit(unit);

    if (persist_nvs) {
        uint8_t u = (unit == HAL_USBD_UNIT_B) ? 1U : 0U;
        (void)hal_nvs_write(MODE3_NVS_KEY_UNIT_ID, &u, sizeof(u));
    }

    memset(m->note_led_bitset, 0, sizeof(m->note_led_bitset));
    mode3_sync_bank_feedback(m);
    mode3_arm_bank_pickup(m);
}

void mode3_set_bank(mode3_midi_controller_t *m, uint8_t bank) {
    if (!m) return;
    mode3_release_held_notes(m);
    m->bank = (uint8_t)(bank % MODE3_NUM_BANKS);
    mode3_sync_bank_feedback(m);
    mode3_arm_bank_pickup(m);
}

const mode3_bank_map_t *mode3_get_active_bank_map(const mode3_midi_controller_t *m) {
    if (!m) return &s_unit_a_banks[0];
    uint8_t b = (uint8_t)(m->bank % MODE3_NUM_BANKS);
    return (m->unit == HAL_USBD_UNIT_B) ? &s_unit_b_banks[b] : &s_unit_a_banks[b];
}

void mode3_handle_controls(mode3_midi_controller_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms) {
    if (!m || !ev || !faders_norm) return;

    uint32_t dt_ms = (m->last_update_ms == 0U) ? 4U : (uint32_t)(now_ms - m->last_update_ms);
    if (dt_ms > 50U) dt_ms = 50U;
    m->last_update_ms = now_ms;
    uint32_t decay = dt_ms * 3U;
    for (uint8_t i = 0U; i < 4U; i++) {
        m->last_fader_phys[i] = faders_norm[i];
        if (m->local_flash[i] > decay) m->local_flash[i] = (uint8_t)(m->local_flash[i] - decay);
        else m->local_flash[i] = 0U;
    }

    /* 1. •• + Vol+ / Vol-: cycle Bank 1..4 (Unit 1/2 is boot-chord only: ••+T3 / ••+T4) */
    if ((ev->combo_mask & SP1_BTN_VOL_UP) != 0U) {
        mode3_set_bank(m, (uint8_t)((m->bank + 1U) % MODE3_NUM_BANKS));
        return;
    }
    if ((ev->combo_mask & SP1_BTN_VOL_DOWN) != 0U) {
        uint8_t prev = (m->bank == 0U) ? (MODE3_NUM_BANKS - 1U) : (uint8_t)(m->bank - 1U);
        mode3_set_bank(m, prev);
        return;
    }

    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);

    /* 3. Faders: soft-takeover + sleep/wake adaptive EMA & hysteresis (ResponsiveAnalogRead pattern) */
    for (uint8_t i = 0U; i < 4U; i++) {
        float eff = 0.0f;
        if (m->fader_awake[i] && (uint32_t)(now_ms - m->fader_active_ms[i]) >= MODE3_FADER_SLEEP_MS) {
            m->fader_awake[i] = false;
        }
        if (fader_pickup_update(&m->pickup, i, faders_norm[i], &eff)) {
            float alpha = m->fader_awake[i] ? MODE3_FADER_ALPHA_AWAKE : MODE3_FADER_ALPHA_SLEEP;
            if (eff <= 0.004f) {
                m->smooth_fader[i] = 0.0f;
            } else if (eff >= 0.996f) {
                m->smooth_fader[i] = 1.0f;
            } else {
                m->smooth_fader[i] = m->smooth_fader[i] * (1.0f - alpha) + eff * alpha;
            }
            if (!m->fader_tx_seen[i] ||
                (uint32_t)(now_ms - m->last_fader_tx_ms[i]) >= MODE3_FADER_MIN_PERIOD_MS) {
                float scaled_f = m->smooth_fader[i] * 127.0f;
                int16_t cc_val = (int16_t)(scaled_f + 0.5f);
                if (cc_val < 0) cc_val = 0;
                if (cc_val > 127) cc_val = 127;

                bool hit_edge = (cc_val == 0 || cc_val == 127) && (cc_val != m->last_sent_cc[i]);
                float diff_f = scaled_f - (float)m->last_sent_cc[i];
                if (diff_f < 0.0f) diff_f = -diff_f;
                float thresh = m->fader_awake[i] ? MODE3_FADER_AWAKE_STEPS : MODE3_FADER_WAKE_STEPS;
                bool past_deadband = (m->last_sent_cc[i] < 0) ||
                                     (cc_val != m->last_sent_cc[i] && diff_f >= thresh);
                if (hit_edge || past_deadband) {
                    uint8_t cc_num = bm->fader_cc[i] & 0x7FU;
                    m->cc_abs_state[cc_num] = (uint8_t)cc_val;
                    m->last_sent_cc[i] = cc_val;
                    m->last_fader_tx_ms[i] = now_ms;
                    m->fader_active_ms[i] = now_ms;
                    m->fader_awake[i] = true;
                    m->fader_tx_seen[i] = true;
                    midi_router_cc(m->midi_channel, cc_num, (uint8_t)cc_val);
                }
            }
        }
    }

    /* 4. T1..T4 & •• + T1..T4 Note On / Note Off (with optional momentary + double-tap latch) */
    for (uint8_t i = 0U; i < 4U; i++) {
        uint32_t tbit = (1UL << i);
        uint8_t b = (uint8_t)(1U << i);
        if ((ev->just_pressed_mask & tbit) != 0U) {
            m->local_flash[i] = 255U;
        }
        if ((bm->track_latch_mask & b) != 0U) {
            uint8_t held_lo = (uint8_t)(m->held_note_mask & 0x0FU);
            mode3_handle_latch_note(m, bm->track_note[i],
                                    (ev->just_pressed_mask & tbit) != 0U,
                                    (ev->double_tap_mask & tbit) != 0U,
                                    (ev->just_released_mask & tbit) != 0U,
                                    &held_lo, &m->track_latch_mask, &m->track_unlatch_suppress, b);
            m->held_note_mask = (m->held_note_mask & ~0x0FUL) | (uint32_t)held_lo;
        } else {
            if ((ev->just_pressed_mask & tbit) != 0U) {
                m->held_note_mask |= tbit;
                midi_router_note_on(m->midi_channel, bm->track_note[i], 127U);
            }
            if ((ev->just_released_mask & tbit) != 0U) {
                m->held_note_mask &= ~tbit;
                midi_router_note_off(m->midi_channel, bm->track_note[i], 0U);
            }
        }

        if (bm->fn_track_note[i] != MODE3_FN_NOTE_NONE) {
            if ((ev->combo_mask & tbit) != 0U) {
                m->local_flash[i] = 255U;
            }
            if ((bm->fn_track_latch_mask & b) != 0U) {
                mode3_handle_latch_note(m, bm->fn_track_note[i],
                                        (ev->combo_mask & tbit) != 0U,
                                        (ev->combo_double_tap_mask & tbit) != 0U,
                                        (ev->combo_released_mask & tbit) != 0U,
                                        &m->fn_track_held_mask, &m->fn_track_latch_mask,
                                        &m->fn_track_unlatch_suppress, b);
            } else {
                if ((ev->combo_mask & tbit) != 0U) {
                    m->fn_track_held_mask |= b;
                    midi_router_note_on(m->midi_channel, bm->fn_track_note[i], 127U);
                }
                if ((ev->combo_released_mask & tbit) != 0U && (m->fn_track_held_mask & b) != 0U) {
                    m->fn_track_held_mask &= (uint8_t)~b;
                    midi_router_note_off(m->midi_channel, bm->fn_track_note[i], 0U);
                }
            }
        }
    }

    /* 5. Play, ••+Play, Rocker FWD/RWD, ••+FWD/RWD, Vol+/Vol- (with hold-repeat on STEP_CC) */
    if (bm->play_latchable && bm->play_btn.kind == MODE3_BTN_KIND_NOTE) {
        uint8_t ph = ((m->held_note_mask & SP1_BTN_PLAY) != 0U) ? 1U : 0U;
        uint8_t pl = m->siren_latched ? 1U : 0U;
        uint8_t ps = m->siren_unlatch_suppress ? 1U : 0U;
        mode3_handle_latch_note(m, bm->play_btn.num,
                                (ev->just_pressed_mask & SP1_BTN_PLAY) != 0U,
                                (ev->double_tap_mask & SP1_BTN_PLAY) != 0U,
                                (ev->just_released_mask & SP1_BTN_PLAY) != 0U,
                                &ph, &pl, &ps, 1U);
        if (ph != 0U) m->held_note_mask |= SP1_BTN_PLAY;
        else m->held_note_mask &= ~SP1_BTN_PLAY;
        m->siren_latched = (pl != 0U);
        m->siren_unlatch_suppress = (ps != 0U);
    } else {
        if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U) m->held_note_mask |= SP1_BTN_PLAY;
        if ((ev->just_released_mask & SP1_BTN_PLAY) != 0U) m->held_note_mask &= ~SP1_BTN_PLAY;
        mode3_dispatch_btn(m, &bm->play_btn,
                           ((ev->just_pressed_mask | (bm->play_btn.kind == MODE3_BTN_KIND_STEP_CC ? ev->repeat_mask : 0U)) & SP1_BTN_PLAY) != 0U,
                           (ev->just_released_mask & SP1_BTN_PLAY) != 0U);
    }

    if (bm->fn_play_note != MODE3_FN_NOTE_NONE) {
        if ((ev->combo_mask & SP1_BTN_PLAY) != 0U) {
            m->fn_btn_held_mask |= 0x01U;
            midi_router_note_on(m->midi_channel, bm->fn_play_note, 127U);
        }
        if ((ev->combo_released_mask & SP1_BTN_PLAY) != 0U && (m->fn_btn_held_mask & 0x01U) != 0U) {
            m->fn_btn_held_mask &= (uint8_t)~0x01U;
            midi_router_note_off(m->midi_channel, bm->fn_play_note, 0U);
        }
    }

    if ((ev->just_pressed_mask & SP1_BTN_FWD) != 0U) m->held_note_mask |= SP1_BTN_FWD;
    if ((ev->just_released_mask & SP1_BTN_FWD) != 0U) m->held_note_mask &= ~SP1_BTN_FWD;
    mode3_dispatch_btn(m, &bm->fwd_btn,
                       ((ev->just_pressed_mask | (bm->fwd_btn.kind == MODE3_BTN_KIND_STEP_CC ? ev->repeat_mask : 0U)) & SP1_BTN_FWD) != 0U,
                       (ev->just_released_mask & SP1_BTN_FWD) != 0U);

    if (bm->fn_fwd_note != MODE3_FN_NOTE_NONE) {
        if ((ev->combo_mask & SP1_BTN_FWD) != 0U) {
            m->fn_btn_held_mask |= 0x02U;
            midi_router_note_on(m->midi_channel, bm->fn_fwd_note, 127U);
        }
        if ((ev->combo_released_mask & SP1_BTN_FWD) != 0U && (m->fn_btn_held_mask & 0x02U) != 0U) {
            m->fn_btn_held_mask &= (uint8_t)~0x02U;
            midi_router_note_off(m->midi_channel, bm->fn_fwd_note, 0U);
        }
    }

    if ((ev->just_pressed_mask & SP1_BTN_RWD) != 0U) m->held_note_mask |= SP1_BTN_RWD;
    if ((ev->just_released_mask & SP1_BTN_RWD) != 0U) m->held_note_mask &= ~SP1_BTN_RWD;
    mode3_dispatch_btn(m, &bm->rwd_btn,
                       ((ev->just_pressed_mask | (bm->rwd_btn.kind == MODE3_BTN_KIND_STEP_CC ? ev->repeat_mask : 0U)) & SP1_BTN_RWD) != 0U,
                       (ev->just_released_mask & SP1_BTN_RWD) != 0U);

    if (bm->fn_rwd_note != MODE3_FN_NOTE_NONE) {
        if ((ev->combo_mask & SP1_BTN_RWD) != 0U) {
            m->fn_btn_held_mask |= 0x04U;
            midi_router_note_on(m->midi_channel, bm->fn_rwd_note, 127U);
        }
        if ((ev->combo_released_mask & SP1_BTN_RWD) != 0U && (m->fn_btn_held_mask & 0x04U) != 0U) {
            m->fn_btn_held_mask &= (uint8_t)~0x04U;
            midi_router_note_off(m->midi_channel, bm->fn_rwd_note, 0U);
        }
    }

    if ((ev->just_pressed_mask & SP1_BTN_VOL_UP) != 0U) m->held_note_mask |= SP1_BTN_VOL_UP;
    if ((ev->just_released_mask & SP1_BTN_VOL_UP) != 0U) m->held_note_mask &= ~SP1_BTN_VOL_UP;
    mode3_dispatch_btn(m, &bm->vol_up_btn,
                       ((ev->just_pressed_mask | (bm->vol_up_btn.kind == MODE3_BTN_KIND_STEP_CC ? ev->repeat_mask : 0U)) & SP1_BTN_VOL_UP) != 0U,
                       (ev->just_released_mask & SP1_BTN_VOL_UP) != 0U);

    if ((ev->just_pressed_mask & SP1_BTN_VOL_DOWN) != 0U) m->held_note_mask |= SP1_BTN_VOL_DOWN;
    if ((ev->just_released_mask & SP1_BTN_VOL_DOWN) != 0U) m->held_note_mask &= ~SP1_BTN_VOL_DOWN;
    mode3_dispatch_btn(m, &bm->vol_down_btn,
                       ((ev->just_pressed_mask | (bm->vol_down_btn.kind == MODE3_BTN_KIND_STEP_CC ? ev->repeat_mask : 0U)) & SP1_BTN_VOL_DOWN) != 0U,
                       (ev->just_released_mask & SP1_BTN_VOL_DOWN) != 0U);
}

void mode3_process_rx_msg(mode3_midi_controller_t *m, const uint8_t *msg, size_t len) {
    if (!m || !msg || len == 0U) return;

    /* SysEx stream check (can span multiple unpacked USB-MIDI packets) */
    if (msg[0] == 0xF0U || m->in_sysex) {
        if (msg[0] == 0xF0U) {
            m->in_sysex = true;
            m->sysex_len = 0U;
        }
        for (size_t i = 0U; i < len; i++) {
            uint8_t b = msg[i];
            if (b >= 0xF8U) {
                /* Skip interleaved MIDI real-time clock/transport bytes without breaking SysEx */
                continue;
            }
            if (m->sysex_len < sizeof(m->sysex_buf)) {
                m->sysex_buf[m->sysex_len++] = b;
            } else {
                m->in_sysex = false;
                m->sysex_len = 0U;
                break;
            }
            if (b == 0xF7U) {
                m->in_sysex = false;
                mode3_handle_sysex_complete(m);
                m->sysex_len = 0U;
                break;
            }
        }
        return;
    }

    uint8_t status = msg[0];
    uint8_t type = status & 0xF0U;
    uint8_t ch = status & 0x0FU;
    if (ch != m->midi_channel) {
        return;
    }

    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);

    if (type == 0xB0U && len >= 3U) {
        uint8_t cc = msg[1] & 0x7FU;
        uint8_t val = msg[2] & 0x7FU;
        bool matched_fader = false;
        for (uint8_t i = 0U; i < 4U; i++) {
            if (bm->fader_cc[i] == cc) {
                matched_fader = true;
                m->cc_led_feedback[i] = (uint8_t)(((uint16_t)val * 255U) / 127U);
                bool recent_tx = m->fader_tx_seen[i] &&
                                 ((uint32_t)(m->last_update_ms - m->last_fader_tx_ms[i]) < MODE3_RX_ECHO_GUARD_MS);
                bool near_echo = (m->last_sent_cc[i] >= 0) &&
                                 (abs((int16_t)val - m->last_sent_cc[i]) <= 1);
                /* Guard against host CC echo ping-pong while still allowing deliberate idle host jumps */
                if (!recent_tx && !m->fader_awake[i] && !near_echo) {
                    m->cc_abs_state[cc] = val;
                    fader_pickup_sync_external(&m->pickup, i, (float)val / 127.0f);
                    m->smooth_fader[i] = (float)val / 127.0f;
                    m->last_sent_cc[i] = (int16_t)val;
                }
            }
        }
        if (!matched_fader) {
            m->cc_abs_state[cc] = val;
        }
    } else if ((type == 0x90U || type == 0x80U) && len >= 3U) {
        uint8_t note = msg[1] & 0x7FU;
        uint8_t vel = msg[2] & 0x7FU;
        bool on = (type == 0x90U) && (vel > 0U);
        if (on) {
            m->note_led_bitset[note >> 3] |= (uint8_t)(1U << (note & 7U));
        } else {
            m->note_led_bitset[note >> 3] &= (uint8_t)~(1U << (note & 7U));
        }
        for (uint8_t i = 0U; i < 4U; i++) {
            if (bm->track_note[i] == note) {
                /* Never let transient inbound Note Off echoes flicker an active on-device latch */
                m->note_led_feedback[i] = on || ((m->track_latch_mask & (1U << i)) != 0U);
            }
        }
    }
}

void mode3_fill_led_view(const mode3_midi_controller_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         led_mode3_view_t *out_view) {
    if (!m || !out_view) return;
    memset(out_view, 0, sizeof(*out_view));
    out_view->bank = m->bank;
    out_view->is_unit_b = (m->unit == HAL_USBD_UNIT_B);
    out_view->usb_configured = hal_usbd_midi1_is_configured();
    const mode3_bank_map_t *bm = mode3_get_active_bank_map(m);
    bool fn_layer = (ev != NULL) && ((ev->pressed_mask & SP1_BTN_FN) != 0U);
    memcpy(out_view->cc_feedback, m->cc_led_feedback, 4U);
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t b = (uint8_t)(1U << i);
        if (fn_layer && bm->fn_track_note[i] != MODE3_FN_NOTE_NONE) {
            uint8_t fn = bm->fn_track_note[i] & 0x7FU;
            bool host_on = (m->note_led_bitset[fn >> 3] & (1U << (fn & 7U))) != 0U;
            out_view->note_feedback[i] = host_on ||
                                         ((m->fn_track_latch_mask & b) != 0U) ||
                                         ((m->fn_track_held_mask & b) != 0U);
        } else {
            out_view->note_feedback[i] = m->note_led_feedback[i] ||
                                         ((m->track_latch_mask & b) != 0U) ||
                                         ((m->held_note_mask & (1UL << i)) != 0U);
        }
    }
    memcpy(out_view->local_flash, m->local_flash, 4U);
    for (uint8_t i = 0U; i < 4U; i++) {
        out_view->pickup_dir[i] = fader_pickup_direction(&m->pickup, i, m->last_fader_phys[i]);
    }
    if (ev) {
        /* Disable ••+T1 battery overlay in Mode 4 so ••+T1 FX2 sends remain unobstructed */
        out_view->battery_overlay = false;
        out_view->fn_hold_ms = ev->fn_hold_ms;
    }
    if (chg) {
        out_view->charger = *chg;
    }
}

void mode3_apply_ctrl_cmd(mode3_midi_controller_t *m, const sp1_ctrl_cmd_t *cmd) {
    if (!m || !cmd) return;
    switch ((sp1_ctrl_cmd_id_t)cmd->cmd_id) {
        case SP1_CTRL_SET_SUBPAGE:
            if (cmd->val_u16 < MODE3_NUM_BANKS) {
                mode3_set_bank(m, (uint8_t)cmd->val_u16);
            }
            break;
        case SP1_CTRL_RESET_DEFAULTS:
            mode3_set_bank(m, 0U);
            break;
        default:
            break;
    }
}
