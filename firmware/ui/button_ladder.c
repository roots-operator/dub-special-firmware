/*
 * (   (  ( dub+special )  )   ) — Boot Chord Sampler & Debounced Button Ladder
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "button_ladder.h"
#include "../bsp/bsp_sp1.h"
#include "../hal/hal_diag.h"
#include <string.h>

#define BTN_IDX_FN       9U
#define BTN_IDX_T1       0U
#define BTN_IDX_T4       3U
#define BTN_IDX_VOL_UP   7U
#define BTN_IDX_VOL_DOWN 8U

sp1_boot_choice_t sp1_boot_decode_chord(uint32_t buttons_mask) {
    /* Never assign T1 + T4 — reserved for native USB bootloader at 0x00000000 */
    if ((buttons_mask & (SP1_BTN_T1 | SP1_BTN_T4)) == (SP1_BTN_T1 | SP1_BTN_T4)) {
        return SP1_BOOT_BOOTLOADER_RESERVED;
    }
    if ((buttons_mask & SP1_BTN_T1) != 0U) {
        return SP1_BOOT_MODE1; /* Mode 2: Stem Player (•• + T1) */
    }
    if ((buttons_mask & SP1_BTN_T2) != 0U) {
        return SP1_BOOT_MODE2; /* Mode 3: FX Unit (•• + T2) */
    }
    if ((buttons_mask & SP1_BTN_T3) != 0U) {
        return SP1_BOOT_MODE3_UNIT_A; /* Mode 4: MIDI Unit 1 (•• + T3) */
    }
    if ((buttons_mask & SP1_BTN_T4) != 0U) {
        return SP1_BOOT_MODE3_UNIT_B; /* Mode 4: MIDI Unit 2 (•• + T4) */
    }
    if ((buttons_mask & SP1_BTN_VOL_DOWN) != 0U) {
        return SP1_BOOT_TRANSFER; /* R1TX Transfer Mode (•• + Vol-) */
    }
    return SP1_BOOT_MODE4; /* Mode 1 default: 4-Way Preamp (•• alone / none) */
}

sp1_boot_choice_t sp1_boot_select_mode(void) {
    bsp_ladder_power(true);
    bsp_delay_ms(20U);

    uint8_t votes[BTN_LADDER_COUNT] = {0};
    uint32_t l1_sum = 0U;
    uint32_t l2_sum = 0U;
    uint32_t scans = 0U;
    for (uint32_t s = 0U; s < 4U; s++) {
        hal_saadc_sample_t sample;
        if (hal_saadc_scan(&sample)) {
            l1_sum += sample.ladder1_raw;
            l2_sum += sample.ladder2_raw;
            scans++;
            for (uint32_t b = 0U; b < BTN_LADDER_COUNT; b++) {
                if ((sample.buttons_mask & (1UL << b)) != 0U) {
                    votes[b]++;
                }
            }
        }
        if (s < 3U) {
            bsp_delay_ms(2U);
        }
    }

    /* Keep P1.10 (LADDER_PWR) continuously HIGH while active; only powered down in SYSTEM_OFF */

    uint32_t latched_mask = 0U;
    for (uint32_t b = 0U; b < BTN_LADDER_COUNT; b++) {
        if (votes[b] >= 3U) {
            latched_mask |= (1UL << b);
        }
    }
    sp1_boot_choice_t choice = sp1_boot_decode_chord(latched_mask);
    uint16_t avg_l1 = (scans > 0U) ? (uint16_t)(l1_sum / scans) : 0U;
    uint16_t avg_l2 = (scans > 0U) ? (uint16_t)(l2_sum / scans) : 0U;
    hal_diag_set_boot_info((uint8_t)choice, avg_l1, avg_l2);
    return choice;
}

void button_ladder_init(button_ladder_t *bl, uint32_t now_ms) {
    if (!bl) return;
    memset(bl, 0, sizeof(*bl));
    bl->debounce_ms = BTN_DEBOUNCE_MS;
    bl->hold_ms = BTN_HOLD_MS;
    bl->double_tap_ms = BTN_DOUBLE_TAP_MS;
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        bl->debounce_ts[i] = now_ms;
    }
}

void button_ladder_seed_held(button_ladder_t *bl, uint32_t initial_mask, uint32_t now_ms) {
    if (!bl) return;
    bl->stable_mask = initial_mask;
    bl->candidate_mask = initial_mask;
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        if ((initial_mask & (1UL << i)) != 0U) {
            bl->debounce_ts[i] = now_ms;
            bl->press_ts[i] = now_ms;
            bl->hold_fired[i] = true;
            bl->combo_consumed[i] = true;
        }
    }
    if ((initial_mask & SP1_BTN_FN) != 0U) {
        bl->fn_consumed = true;
    }
}

void button_ladder_update(button_ladder_t *bl,
                          uint32_t raw_buttons_mask,
                          uint32_t now_ms,
                          button_ladder_events_t *out_events) {
    if (!bl) return;

    button_ladder_events_t ev;
    memset(&ev, 0, sizeof(ev));

    uint32_t prev_stable = bl->stable_mask;
    uint32_t next_stable = prev_stable;

    /* 1. Per-button asymmetric debounce (fast press attack, chatter-free release) */
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        uint32_t bit = (1UL << i);
        bool raw_on = (raw_buttons_mask & bit) != 0U;
        bool cand_on = (bl->candidate_mask & bit) != 0U;
        if (raw_on != cand_on) {
            if (raw_on) {
                bl->candidate_mask |= bit;
            } else {
                bl->candidate_mask &= ~bit;
            }
            bl->debounce_ts[i] = now_ms;
        } else {
            /* Direct GPIO FN pin releases immediately with 8 ms debounce; RC ladder pins use 14 ms */
            uint32_t need_ms = (raw_on || i == BTN_IDX_FN) ? bl->debounce_ms : BTN_RELEASE_DEBOUNCE_MS;
            if ((uint32_t)(now_ms - bl->debounce_ts[i]) >= need_ms) {
                if (raw_on) {
                    next_stable |= bit;
                } else {
                    next_stable &= ~bit;
                }
            }
        }
    }

    bl->stable_mask = next_stable;
    uint32_t rising = next_stable & ~prev_stable;
    uint32_t falling = prev_stable & ~next_stable;

    bool fn_held = (next_stable & SP1_BTN_FN) != 0U;
    if ((rising & SP1_BTN_FN) != 0U) {
        bl->press_ts[BTN_IDX_FN] = now_ms;
        bl->fn_consumed = false;
        bl->system_off_fired = false;
        bl->fn_t4_1500_fired = false;
    }
    if ((falling & SP1_BTN_FN) != 0U) {
        bl->fn_t4_1500_fired = false;
        bl->system_off_fired = false;
    }

    /* 2. Process rising edges (•• combos take precedence over normal presses) */
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        uint32_t bit = (1UL << i);
        if ((rising & bit) == 0U) continue;

        bl->press_ts[i] = now_ms;
        bl->hold_fired[i] = false;
        bl->combo_consumed[i] = false;
        bl->combo_dbl_fired[i] = false;

        if (i != BTN_IDX_FN && fn_held) {
            bl->fn_consumed = true;
            bl->combo_consumed[i] = true;
            ev.combo_mask |= bit;
            if (bl->has_last_combo_tap[i] &&
                (uint32_t)(now_ms - bl->last_combo_tap_ts[i]) <= bl->double_tap_ms) {
                ev.combo_double_tap_mask |= bit;
                bl->combo_dbl_fired[i] = true;
                bl->has_last_combo_tap[i] = false;
            }
            if (i == BTN_IDX_T4) {
                bl->fn_t4_start_ts = now_ms;
                bl->fn_t4_1500_fired = false;
            }
        } else {
            ev.just_pressed_mask |= bit;
            if (bl->has_last_tap[i] &&
                (uint32_t)(now_ms - bl->last_tap_ts[i]) <= bl->double_tap_ms) {
                ev.double_tap_mask |= bit;
                bl->has_last_tap[i] = false;
                if (i == BTN_IDX_FN) {
                    /* Suppress trailing tap_mask on release of the 2nd tap */
                    bl->fn_consumed = true;
                }
            }
        }
    }

    /* 3. Process held buttons (hold threshold, ••+T4 1.5s, •• 5s SYSTEM_OFF) */
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        uint32_t bit = (1UL << i);
        if ((next_stable & bit) == 0U) continue;

        uint32_t dur = (uint32_t)(now_ms - bl->press_ts[i]);
        if (i != BTN_IDX_FN && !bl->combo_consumed[i]) {
            if (!bl->hold_fired[i] && dur >= bl->hold_ms) {
                bl->hold_fired[i] = true;
                bl->repeat_ts[i] = now_ms;
                ev.hold_start_mask |= bit;
                ev.repeat_mask |= bit;
            } else if (bl->hold_fired[i] && (uint32_t)(now_ms - bl->repeat_ts[i]) >= BTN_REPEAT_MS) {
                bl->repeat_ts[i] = now_ms;
                ev.repeat_mask |= bit;
            }
        } else if (i != BTN_IDX_FN && bl->combo_consumed[i] && fn_held) {
            if (!bl->hold_fired[i] && dur >= bl->hold_ms) {
                bl->hold_fired[i] = true;
                bl->repeat_ts[i] = now_ms;
                ev.combo_hold_start_mask |= bit;
                ev.combo_repeat_mask |= bit;
            } else if (bl->hold_fired[i] && (uint32_t)(now_ms - bl->repeat_ts[i]) >= BTN_REPEAT_MS) {
                bl->repeat_ts[i] = now_ms;
                ev.combo_repeat_mask |= bit;
            }
        }
    }

    if (fn_held && (next_stable & SP1_BTN_T4) != 0U && bl->combo_consumed[BTN_IDX_T4]) {
        uint32_t t4_dur = (uint32_t)(now_ms - bl->fn_t4_start_ts);
        if (!bl->fn_t4_1500_fired && t4_dur >= BTN_FN_UNIT_TOGGLE_MS) {
            bl->fn_t4_1500_fired = true;
            ev.fn_t4_hold_1500ms = true;
        }
    }

    if (fn_held && !bl->fn_consumed && (next_stable == SP1_BTN_FN)) {
        uint32_t fn_dur = (uint32_t)(now_ms - bl->press_ts[BTN_IDX_FN]);
        ev.fn_hold_ms = fn_dur;
        if (!bl->system_off_fired && fn_dur >= BTN_FN_SYSTEM_OFF_MS) {
            bl->system_off_fired = true;
            ev.system_off_requested = true;
        }
    }

    ev.fn_battery_view = fn_held && ((next_stable & SP1_BTN_T1) != 0U) && bl->hold_fired[BTN_IDX_T1];

    /* 3b. Vol+ + Vol- simultaneous combo for Bluetooth Audio OUT (Modes 1 & 2) */
    bool both_vol = (next_stable & (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN)) == (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
    if (both_vol && !fn_held) {
        if (!bl->vol_combo_active) {
            bl->vol_combo_active = true;
            bl->vol_combo_long_fired = false;
            bl->vol_combo_start_ts = now_ms;
        }
        /* Mark both consumed so staggered release never leaks phantom taps or Note-Offs */
        bl->combo_consumed[BTN_IDX_VOL_UP] = true;
        bl->combo_consumed[BTN_IDX_VOL_DOWN] = true;
        ev.just_pressed_mask &= ~(SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
        ev.hold_start_mask &= ~(SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
        ev.repeat_mask &= ~(SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
        uint32_t vdur = (uint32_t)(now_ms - bl->vol_combo_start_ts);
        if (!bl->vol_combo_long_fired && vdur >= BTN_VOL_COMBO_LONG_MS) {
            bl->vol_combo_long_fired = true;
            ev.vol_combo_long_fired = true;
        }
    } else if (bl->vol_combo_active && !both_vol) {
        uint32_t vdur = (uint32_t)(now_ms - bl->vol_combo_start_ts);
        if (!bl->vol_combo_long_fired && vdur >= BTN_VOL_COMBO_SHORT_MS) {
            ev.vol_combo_short_release = true;
        }
        bl->vol_combo_active = false;
        bl->vol_combo_long_fired = false;
        /* Keep remaining held button consumed until its falling edge clears it */
        ev.tap_mask &= ~(SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
        ev.just_pressed_mask &= ~(SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
    }

    /* 4. Process falling edges (suppress just_released_mask for combo-consumed buttons) */
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        uint32_t bit = (1UL << i);
        if ((falling & bit) == 0U) continue;

        if (!bl->combo_consumed[i]) {
            ev.just_released_mask |= bit;
            uint32_t dur = (uint32_t)(now_ms - bl->press_ts[i]);
            if (!bl->hold_fired[i] && dur < bl->hold_ms) {
                if ((bit == SP1_BTN_VOL_UP || bit == SP1_BTN_VOL_DOWN) &&
                    (bl->vol_combo_active || ev.vol_combo_short_release)) {
                    /* consumed by Vol+ + Vol- combo */
                } else if (i != BTN_IDX_FN || !bl->fn_consumed) {
                    ev.tap_mask |= bit;
                    bl->last_tap_ts[i] = now_ms;
                    bl->has_last_tap[i] = true;
                }
            }
        } else if (i != BTN_IDX_FN) {
            if (!((bit == SP1_BTN_VOL_UP || bit == SP1_BTN_VOL_DOWN) &&
                  (bl->vol_combo_active || ev.vol_combo_short_release))) {
                ev.combo_released_mask |= bit;
                if (!bl->hold_fired[i] && !bl->combo_dbl_fired[i]) {
                    ev.combo_tap_mask |= bit;
                    bl->last_combo_tap_ts[i] = now_ms;
                    bl->has_last_combo_tap[i] = true;
                }
            }
        }
        if (i == BTN_IDX_T4) {
            bl->fn_t4_1500_fired = false;
        }
        bl->combo_consumed[i] = false;
        bl->combo_dbl_fired[i] = false;
        bl->hold_fired[i] = false;
    }

    uint32_t active = next_stable;
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        if (bl->combo_consumed[i]) {
            active &= ~(1UL << i);
        }
    }
    ev.active_mask = active;
    ev.pressed_mask = next_stable;
    if (out_events) {
        *out_events = ev;
    }
}

bool button_ladder_is_held(const button_ladder_t *bl, uint32_t btn_bit) {
    if (!bl) return false;
    return (bl->stable_mask & btn_bit) != 0U;
}

uint32_t button_ladder_held_ms(const button_ladder_t *bl, uint32_t btn_bit, uint32_t now_ms) {
    if (!bl || (bl->stable_mask & btn_bit) == 0U) return 0U;
    for (uint32_t i = 0U; i < BTN_LADDER_COUNT; i++) {
        if ((1UL << i) == btn_bit) {
            return (uint32_t)(now_ms - bl->press_ts[i]);
        }
    }
    return 0U;
}
