/*
 * (   (  ( dub+special )  )   ) — PWM2 & PWM3 LED View Renderer
 *
 * Drives LED_TRACK1..4 (PWM2) and LED_PLAY1..4 (PWM3) for:
 * - Boot confirmation (500 ms)
 * - Battery bar overlay (•• + T1)
 * - Mode 1 (stem envelopes + send blink / synth LFO pulse / •• FX page)
 * - Mode 2 (2+2 binary side LEDs: Siren/Synare/Lickshot + Echo/Phaser + param bar)
 * - Mode 3 (Bank 1..4 solid Unit A / double-blink Unit B + bound CC/Note LED feedback)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_UI_LED_VIEWS_H
#define SP1_UI_LED_VIEWS_H

#include "button_ladder.h"
#include "../hal/hal_charger.h"
#include "../hal/hal_leds.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool     stems_active;
    bool     synth_is_synare;   /* false=Siren, true=Synare 3 */
    bool     fx_page;
    bool     post_fader_sends;
    bool     trs_enabled;
    bool     fx_bypass;
    bool     tape2_enabled;
    bool     ping_pong_enabled;
    bool     erase_active;
    bool     spring_enabled;
    bool     phaser_enabled;
    bool     siren_active;
    uint8_t  echo_style;
    uint8_t  synare_fwd_flash;
    uint8_t  synare_rwd_flash;
    uint8_t  param_overlay_kind; /* 0=none, 1=time, 2=fb, 3=siren, 4=synare, 5=echo_style */
    uint8_t  param_overlay_pct;
    uint8_t  active_synth_slot; /* 0..3 preset/mode */
    uint8_t  stem_env[4];       /* Block-0 tail envelopes 0..255 */
    uint8_t  send_active_mask;  /* Bit 0..3 per stem send active/latched */
    uint8_t  synth_lfo_level;   /* 0..255 */
    bool     battery_overlay;
    hal_charger_status_t charger;
    uint32_t fn_hold_ms;
    uint8_t  bt_state; /* 0=off, 1=scanning, 2=connecting, 3=streaming */
    uint8_t  wheel_up_phase;    /* 0=idle, 1=spinback, 2=dub_air */
    uint8_t  wheel_up_chase_pos;
} led_mode1_view_t;

typedef struct {
    uint8_t page;              /* 0=Siren (1,0), 1=Synare (0,1), 2=Lickshot (1,1) */
    bool    fx_bypass;
    bool    echo_enabled;
    bool    phaser_enabled;
    bool    trs_enabled;
    bool    param_overlay_active;
    uint8_t param_overlay_pct; /* 0..100 4-LED Track bar for T1-T4 + Vol+/- Echo adjustments */
    uint8_t track_levels[4];   /* Engine activity / trigger meters 0..255 */
    bool    battery_overlay;
    hal_charger_status_t charger;
    uint32_t fn_hold_ms;
    uint8_t  bt_state; /* 0=off, 1=scanning, 2=connecting, 3=streaming */
} led_mode2_view_t;

typedef struct {
    uint8_t bank;              /* 0..3 */
    bool    is_unit_b;         /* false=Unit A solid, true=Unit B double-blink */
    bool    usb_configured;
    uint8_t cc_feedback[4];    /* 0..255 tracked for telemetry/pickup state (not rendered as steady glow on LED_TRACK1..4) */
    bool    note_feedback[4];  /* On/off from host Note LED feedback */
    uint8_t local_flash[4];    /* Decaying local press feedback */
    int8_t  pickup_dir[4];     /* -1=move down, 0=locked, +1=move up */
    bool    battery_overlay;
    hal_charger_status_t charger;
    uint32_t fn_hold_ms;
} led_mode3_view_t;

typedef struct {
    uint8_t  band_level[4];     /* Post-fader band meter/brightness 0..255 */
    uint8_t  send_active_mask;  /* Bits 0..3 for pre-fader Echo send active/latched */
    uint8_t  siren_preset;      /* 0..5 */
    uint8_t  echo_time_bar;     /* 0=hidden, 1..4=echo time bar meter */
    uint8_t  echo_style;        /* 0=TAPE1, 1=TAPE2, 2=DIGI, 3=PING PONG */
    uint8_t  param_overlay_pct; /* 0..100 fractional-PWM 4-LED overlay */
    uint8_t  param_overlay_kind;/* 0=none, 1=time, 2=fb, 3=siren, 4=synare, 5=echo_style */
    bool     disk_playing;
    bool     fx_page;
    bool     fx_bypass;
    bool     synth_to_echo;
    bool     tape2_enabled;
    bool     phaser_enabled;
    bool     spring_enabled;
    bool     siren_active;
    uint8_t  synare_fwd_flash;
    uint8_t  synare_rwd_flash;
    bool     battery_overlay;
    hal_charger_status_t charger;
    uint32_t fn_hold_ms;
    uint8_t  bt_state;          /* 0=off, 1=scanning, 2=connecting, 3=streaming */
    uint8_t  wheel_up_phase;    /* 0=idle, 1=spinback, 2=dub_air */
    uint8_t  wheel_up_chase_pos;
} led_mode4_view_t;

void led_views_compute_boot(sp1_boot_choice_t choice,
                            uint32_t elapsed_ms,
                            uint8_t out_leds[SP1_LED_COUNT]);
void led_views_show_boot_blocking(sp1_boot_choice_t choice);
void led_views_compute_power_chase(uint32_t elapsed_ms,
                                   bool power_on,
                                   uint8_t out_leds[SP1_LED_COUNT]);

void led_views_compute_battery_bar(const hal_charger_status_t *chg,
                                   uint32_t now_ms,
                                   uint8_t out_track[4]);

void led_views_render_mode1(const led_mode1_view_t *v, uint32_t now_ms);
void led_views_render_mode2(const led_mode2_view_t *v, uint32_t now_ms);
void led_views_render_mode3(const led_mode3_view_t *v, uint32_t now_ms);
void led_views_render_mode4(const led_mode4_view_t *v, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SP1_UI_LED_VIEWS_H */
