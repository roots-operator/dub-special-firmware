/*
 * (   (  ( dub+special )  )   ) — Mode 2: Standalone FX Unit & Sound Generator
 *
 * 3 selectable sound engines via •• + Rocker (FWD/RWD) with direct hard-takeover faders:
 *   Page 0: NJD SE-1 Dub Siren          (PLAY1=1, PLAY2=0)
 *   Page 1: Star Instruments Synare 3   (PLAY1=0, PLAY2=1)
 *   Page 2: Dub Lickshot Bank           (PLAY1=1, PLAY2=1)
 * Side LED FX indicator pair:
 *   Echo OFF / Phaser OFF               (PLAY3=0, PLAY4=0)
 *   Echo ON  / Phaser OFF               (PLAY3=1, PLAY4=0)
 *   Echo OFF / Phaser ON                (PLAY3=0, PLAY4=1)
 *   Echo ON  / Phaser ON                (PLAY3=1, PLAY4=1)
 * Direct Echo controls from any generator page (no FX page):
 *   T1 (hold) + Vol+/Vol-  -> Echo Send Level
 *   T2 (hold) + Vol+/Vol-  -> Echo Time
 *   T3 (hold) + Vol+/Vol-  -> Echo Feedback
 *   T4 (hold) + Vol+/Vol-  -> Echo Wet Return
 * •• + Play resets everything to clean defaults while keeping physical fader positions.
 * UAC1 48 kHz stereo USB Audio In mixes seamlessly in the background whenever streaming.
 * Right 3.5mm TRS Type-A MIDI Out defaults OFF (toggle with •• + Vol+).
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_MODE2_FX_SYNTH_H
#define SP1_MODES_MODE2_FX_SYNTH_H

#include "mode_dsp_rack.h"
#include "../hal/sp1_live_state.h"
#include "../ui/button_ladder.h"
#include "../ui/led_views.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MODE2_PAGE_SIREN    = 0,
    MODE2_PAGE_SYNARE   = 1,
    MODE2_PAGE_LICKSHOT = 2,
    MODE2_PAGE_COUNT    = 3
} mode2_page_t;

typedef struct {
    sp1_dsp_rack_t *dsp;
    mode2_page_t    page;
    bool            fx_bypass;
    bool            echo_enabled;
    bool            phaser_enabled;
    bool            trs_enabled;

    /* Page 0: NJD Siren */
    float   siren_pitch;
    float   siren_rate;
    float   siren_depth;
    float   siren_tone;
    float   siren_grit;
    float   siren_battery;
    uint8_t siren_wave;
    uint8_t siren_lfo_mode; /* 1=UP, 2=DN, 3=PLS, 4=WOB */
    int8_t  siren_warp;     /* -1=RWD dive, 0=normal, +1=FWD scream rise */
    uint8_t siren_preset;
    bool    siren_latched;

    /* Page 1: Synare 3 */
    float   synare_tune;
    float   synare_decay;
    float   synare_cutoff;
    float   synare_res_noise;
    uint8_t synare_last_mode;
    bool    synare_holding;

    /* Page 2: Lickshot */
    float   lick_pitch_norm;
    float   lick_drive_norm;
    float   lick_echo_send;
    float   lick_phaser_depth;

    /* Background UAC1 USB Audio In mix levels */
    float   usb_dry_level;
    float   usb_echo_send;
    float   usb_dry_g_cur;
    float   usb_es_cur;
    float   cur_ewet;
    float   cur_pwet;
    float   usb_active_level;
    uint16_t usb_idle_blocks;

    /* Shared Echo & 6-Stage Analog Dub Phaser */
    float    echo_send;
    float    echo_time_norm;
    float    echo_fb_norm;
    float    echo_wet;
    float    phaser_wet;
    uint8_t  echo_style; /* 0=TAPE1, 1=TAPE2, 2=DIGI, 3=PING PONG */
    uint8_t  echo_mode;
    bool     ping_pong;
    bool     echo_warp_active;
    bool     track_vol_consumed;
    uint8_t  param_overlay_pct;
    uint32_t param_overlay_until_ms;
    uint8_t  track_flash[4];
} mode2_fx_synth_t;

void mode2_init(mode2_fx_synth_t *m, sp1_dsp_rack_t *dsp);
void mode2_reset_defaults(mode2_fx_synth_t *m, const float faders_norm[4]);
void mode2_set_page(mode2_fx_synth_t *m, mode2_page_t page);
void mode2_set_trs_enabled(mode2_fx_synth_t *m, bool enable);

void mode2_handle_controls(mode2_fx_synth_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4]);

bool mode2_is_silent(const mode2_fx_synth_t *m);

void mode2_process_block(mode2_fx_synth_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames);

void mode2_fill_led_view(const mode2_fx_synth_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         led_mode2_view_t *out_view);

void mode2_apply_ctrl_cmd(mode2_fx_synth_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          const float faders_norm[4],
                          uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_MODE2_FX_SYNTH_H */
