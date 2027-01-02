/*
 * (   (  ( dub+special )  )   ) — Mode 1: 4-Way Reggae Sound-System Preamp
 *
 * Dual-input stereo auto-switch (Option 2A — zero-clash, 0 dB headroom):
 *   - Local eMMC playing -> exact 32-bit int unity (0 dB) 4-stem sum into LR4 crossover
 *     (UAC1 stays clock-locked via hal_usbd_uac1_discard() at ~0.1% CPU)
 *   - Local eMMC paused  -> USB-C Audio In (UAC1) with smooth ~5 ms crossfade
 *
 * Performance-First Unified Control Surface (100% shared w/ Mode 2 Stem Desk):
 *   - F1..F4: Direct 4-way LR4 isolator (0.00 kill, 0.72 = 0 dB unity, 1.00 = +4.9 dB)
 *   - T1..T4: Pre-fader Band Echo sends (hold = throw, double-tap = latch)
 *   - Play:   1-click NJD SE-1 Dub Siren (hold = gate, double-tap = latch)
 *   - FWD/RWD: 1-click Synare 3 High / Low pair (+ subtle organic per-hit drift)
 *   - Vol+/-: Master volume (persisted in NVS); Vol+ + Vol-: BT A2DP Audio OUT
 *   - •• + Play (tap): Local eMMC Play/Pause  | •• + Play (held) + FWD/RWD: Echo Time +/-
 *   - •• + FWD (tap): Next eMMC song | •• + RWD (tap): CDJ Restart (>3s) / Prev (<=3s)
 *   - •• + 2x RWD: Wheel-Up & Come Again (2s spin-back + 1s dub air -> 0:00 / USB-C)
 *   - •• + FWD/RWD (hold): Varispeed Echo Warp
 *   - •• + T1 (tap/hold): Cycle Siren preset / Battery Bar (>= 350 ms hold)
 *   - •• + T2 (tap): Cycle Synare 3 preset (0..4, 1-of-4 side LED + all off = 5th)
 *   - •• + T3 (tap): Toggle 4-stage Stereo Analog Dub Phaser ON/OFF
 *   - •• + T4 (tap): 220 ms Echo ERASE + clear latched sends
 *   - •• + Vol+/-: Echo Feedback +/- (silent, hold-repeat)
 *   - •• (double-tap): Deep FX/Utility Page (single tap •• exits)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_MODE4_PREAMP_H
#define SP1_MODES_MODE4_PREAMP_H

#include "emmc_stream_deck.h"
#include "mode_dsp_rack.h"
#include "../dsp/dsp_crossover_4way.h"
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

#define MODE4_SIREN_PRESET_COUNT  6U
#define MODE4_SYNARE_PRESET_COUNT 5U
#define MODE4_ECHO_TIME_STEPS     12U
#define MODE4_ECHO_STYLE_COUNT    4U

typedef struct {
    sp1_dsp_rack_t       *dsp;
    emmc_stream_deck_t    deck;      /* Shared 64 KB eMMC ring inside mode union (0 B net SRAM) */
    dsp_crossover_4way_t  xover;
    fader_pickup_t        fx_pickup; /* Used ONLY on •• double-tap FX page; isolator stays direct */

    /* 4-way isolator faders & smoothed gains */
    float    band_fader[4];       /* Normalized 0..1 (default 0.72 = 0 dB) */
    float    band_gain_target[4]; /* Cached linear gain (avoids powf() in audio loop) */
    float    band_gain_cur[4];    /* Smoothed linear gain */
    float    band_send_cur[4];    /* Smoothed pre-fader Echo send gain */
    bool     band_send_latch[4];  /* Double-tap latched pre-fader Echo sends */
    bool     band_send_active[4]; /* Effective active state (latch || hold) */
    float    band_env[4];         /* Post-fader peak envelope for LEDs */
    uint16_t xover_idle_blocks;   /* Drain counter for LR4 idle bypass */
    float    src_xfade;           /* 0.0 = USB-C Audio In, 1.0 = Local eMMC (5 ms smooth xfade) */
    float    underrun_fade;       /* Smooth mute ramp if eMMC ring ever starves */

    /* Siren & Synare 3 */
    uint8_t  siren_preset;        /* 0..MODE4_SIREN_PRESET_COUNT-1 */
    bool     siren_gate;
    bool     siren_latched;
    bool     fn_play_chord_active;
    bool     fn_play_adjusted_echo;
    bool     rwd_tap_pending;
    uint32_t rwd_tap_deadline_ms;

    uint8_t  synare_preset;       /* 0..MODE4_SYNARE_PRESET_COUNT-1 (shared by FWD/RWD) */
    uint32_t synare_hit_rng;      /* Deterministic LCG for organic per-hit variation */
    uint8_t  synare_fwd_flash;
    uint8_t  synare_rwd_flash;

    /* Unified FX Page & Varispeed Tape Echo + 4-Stage Stereo Analog Phaser */
    bool     fx_page;
    bool     fx_bypass;
    bool     synth_to_echo;       /* true = Siren/Synare routed into Echo (default) */
    uint8_t  echo_time_idx;       /* 0..MODE4_ECHO_TIME_STEPS-1 */
    float    echo_time_norm;      /* Continuous 0..1 delay time (synced w/ echo_time_idx) */
    uint8_t  echo_style;          /* 0=TAPE1, 1=TAPE2, 2=DIGI, 3=PING PONG */
    uint8_t  echo_mode;           /* ECHO_MODE_TAPE1 / TAPE2 / DIGI */
    bool     ping_pong;
    bool     echo_warp_active;
    int8_t   echo_warp_dir;
    float    echo_warp_offset;
    float    echo_fb;             /* 0.15..0.92 */
    float    echo_wet;            /* 0..1 */
    float    cur_ewet;
    bool     phaser_enabled;
    float    phaser_wet;          /* 0..1 */
    float    cur_pwet;

    uint32_t echo_overlay_until_ms;
    uint8_t  param_overlay_kind;  /* 0=none, 1=time, 2=fb, 3=siren, 4=synare, 5=echo_style */
    uint8_t  param_overlay_pct;
    uint32_t param_overlay_until_ms;
    uint32_t last_update_ms;
    uint8_t  meter_decim;
    uint8_t  xover_bypass_state; /* 0=ACTIVE, 1=FADING_TO_BYPASS, 2=BYPASSED, 3=FADING_TO_ACTIVE */
    uint8_t  xover_bypass_pos;   /* 0..64 raised-cosine crossfade index */
} mode4_preamp_t;

void mode4_init(mode4_preamp_t *m, sp1_dsp_rack_t *dsp);
bool mode4_reload_album(mode4_preamp_t *m);
bool mode4_service_io(mode4_preamp_t *m);
void mode4_select_song(mode4_preamp_t *m, uint32_t song_idx, bool auto_play);
void mode4_set_playing(mode4_preamp_t *m, bool play);
bool mode4_is_disk_active(const mode4_preamp_t *m);

void mode4_handle_controls(mode4_preamp_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms);

bool mode4_is_silent(const mode4_preamp_t *m);

void mode4_process_block(mode4_preamp_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames);

void mode4_fill_led_view(const mode4_preamp_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         uint32_t now_ms,
                         led_mode4_view_t *out_view);

void mode4_apply_ctrl_cmd(mode4_preamp_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_MODE4_PREAMP_H */
