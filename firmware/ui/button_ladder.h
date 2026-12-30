/*
 * (   (  ( dub+special )  )   ) — Boot Chord Sampler & Debounced Button Ladder
 *
 * Handles:
 * - sp1_boot_select_mode() power-on chord selection (preserving T1+T4 bootloader)
 * - 10-button debounce (T1..T4, Play, FWD, RWD, Vol+, Vol-, ••)
 * - Tap, double-tap, hold detection
 * - •• (SP1_BTN_FN) modifier combos (••+T1, ••+T4, ••+Play, ••+Rocker, ••+Vol+, •• 5s SYSTEM_OFF)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_UI_BUTTON_LADDER_H
#define SP1_UI_BUTTON_LADDER_H

#include "../hal/hal_saadc.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BTN_LADDER_COUNT        10U
#define BTN_DEBOUNCE_MS         8U
#define BTN_RELEASE_DEBOUNCE_MS 14U
#define BTN_HOLD_MS             350U
#define BTN_REPEAT_MS           100U
#define BTN_DOUBLE_TAP_MS       300U
#define BTN_FN_UNIT_TOGGLE_MS   1500U
#define BTN_FN_POWER_ON_MS      3000U
#define BTN_FN_SYSTEM_OFF_MS    3000U
#define BTN_VOL_COMBO_SHORT_MS  300U
#define BTN_VOL_COMBO_LONG_MS   1800U

typedef enum {
    SP1_BOOT_BOOTLOADER_RESERVED = 0, /* T1 + T4 held (preserved native bootloader at 0x00000000) */
    SP1_BOOT_MODE1               = 1, /* •• + T1 -> Mode 2: Stem Player / Dub Stem Deck */
    SP1_BOOT_MODE2               = 2, /* •• + T2 -> Mode 3: FX Unit & Sound Generator */
    SP1_BOOT_MODE3_UNIT_A        = 3, /* •• + T3 -> Mode 4: MIDI Controller Unit 1 (Ch 1) */
    SP1_BOOT_MODE3_UNIT_B        = 4, /* •• + T4 -> Mode 4: MIDI Controller Unit 2 (Ch 2) */
    SP1_BOOT_MODE4               = 5, /* •• alone (default) -> Mode 1: 4-Way Reggae Preamp */
    SP1_BOOT_TRANSFER            = 6  /* •• + Vol- -> High-speed paused-audio R1TX Transfer Mode */
} sp1_boot_choice_t;

typedef struct {
    uint32_t pressed_mask;       /* Current debounced held mask */
    uint32_t active_mask;        /* Held buttons NOT consumed by •• or Vol combo */
    uint32_t just_pressed_mask;  /* Rising edges (excluding ••-consumed combos) */
    uint32_t just_released_mask; /* Falling edges (excluding combo-consumed buttons) */
    uint32_t tap_mask;           /* Short tap completed on release */
    uint32_t double_tap_mask;    /* Second tap press within double-tap window */
    uint32_t hold_start_mask;    /* Hold threshold crossed (one-shot per press) */
    uint32_t repeat_mask;        /* Periodic repeat pulse while held after hold_ms */
    uint32_t combo_mask;         /* Buttons pressed while •• (SP1_BTN_FN) is held */
    uint32_t combo_tap_mask;     /* Short ••+X completed on release before hold_ms */
    uint32_t combo_double_tap_mask; /* Second ••+X tap press within double_tap_ms */
    uint32_t combo_released_mask; /* Falling edge of any ••-consumed button (excl. Vol BT combo) */
    uint32_t combo_hold_start_mask; /* One-shot when ••+X crosses hold_ms */
    uint32_t combo_repeat_mask;  /* Periodic repeat for held •• combos */
    bool     fn_battery_view;    /* True while •• + T1 is held >= hold_ms */
    bool     fn_t4_hold_1500ms;  /* One-shot when •• + T4 held >= 1.5s (Mode 3 Unit A/B) */
    bool     vol_combo_short_release; /* Vol+ + Vol- held 0.3..1.8s & released (BT toggle) */
    bool     vol_combo_long_fired;    /* One-shot when Vol+ + Vol- held >= 1.8s (BT pair scan) */
    bool     system_off_requested; /* True when •• held alone >= 5.0s */
    uint32_t fn_hold_ms;         /* Current unconsumed •• hold duration */
} button_ladder_events_t;

typedef struct {
    uint32_t debounce_ms;
    uint32_t hold_ms;
    uint32_t double_tap_ms;

    uint32_t stable_mask;
    uint32_t candidate_mask;
    uint32_t debounce_ts[BTN_LADDER_COUNT];
    uint32_t press_ts[BTN_LADDER_COUNT];
    uint32_t repeat_ts[BTN_LADDER_COUNT];
    uint32_t last_tap_ts[BTN_LADDER_COUNT];
    bool     has_last_tap[BTN_LADDER_COUNT];
    uint32_t last_combo_tap_ts[BTN_LADDER_COUNT];
    bool     has_last_combo_tap[BTN_LADDER_COUNT];
    bool     hold_fired[BTN_LADDER_COUNT];
    bool     combo_consumed[BTN_LADDER_COUNT];
    bool     combo_dbl_fired[BTN_LADDER_COUNT];

    bool     fn_consumed;
    bool     fn_t4_1500_fired;
    bool     system_off_fired;
    uint32_t fn_t4_start_ts;
    bool     vol_combo_active;
    bool     vol_combo_long_fired;
    uint32_t vol_combo_start_ts;
} button_ladder_t;

/* Pure chord decoder (testable without hardware delays) */
sp1_boot_choice_t sp1_boot_decode_chord(uint32_t buttons_mask);

/* Power-on boot chord sampler: gates P1.10, waits 20 ms, averages 4 SAADC scans */
sp1_boot_choice_t sp1_boot_select_mode(void);

void button_ladder_init(button_ladder_t *bl, uint32_t now_ms);
/* Marks buttons already held at boot as consumed so releasing them fires no phantom events. */
void button_ladder_seed_held(button_ladder_t *bl, uint32_t initial_mask, uint32_t now_ms);
void button_ladder_update(button_ladder_t *bl,
                          uint32_t raw_buttons_mask,
                          uint32_t now_ms,
                          button_ladder_events_t *out_events);

bool     button_ladder_is_held(const button_ladder_t *bl, uint32_t btn_bit);
uint32_t button_ladder_held_ms(const button_ladder_t *bl, uint32_t btn_bit, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SP1_UI_BUTTON_LADDER_H */
