/*
 * (   (  ( dub+special )  )   ) — Mode 2: Stock eMMC Stem Mixing Desk + FX + Live Synth
 *
 * Shares emmc_stream_deck_t with Mode 1 (0 B net SRAM) and uses the identical
 * Performance-First Unified Control Surface:
 *   - F1..F4: Direct 4-stem volumes (zero pickup lockout)
 *   - T1..T4: Stem Echo sends (hold = throw, double-tap = latch; pre-fader default)
 *   - Play:   1-click NJD SE-1 Dub Siren (hold = gate, double-tap = latch)
 *   - FWD/RWD: 1-click Synare 3 High / Low pair (+ subtle organic per-hit drift)
 *   - Vol+/-: Master volume (persisted in NVS); Vol+ + Vol-: BT A2DP Audio OUT
 *   - •• + Play (tap): Play/Pause stems (0xFA/0xFC clock) | + FWD/RWD: Echo Time +/-
 *   - •• + FWD (tap): Next song | •• + RWD (tap): CDJ Restart (>3s) / Prev (<=3s)
 *   - •• + 2x RWD: Wheel-Up & Come Again (2s spin-back + 1s dub air -> 0:00)
 *   - •• + FWD/RWD (hold): Varispeed Echo Warp
 *   - •• + T1 (tap/hold): Cycle Siren preset / Battery Bar (>= 350 ms hold)
 *   - •• + T2 (tap): Cycle Synare 3 preset (0..4, 1-of-4 side LED + all off = 5th)
 *   - •• + T3 (tap): Toggle 4-stage Stereo Analog Dub Phaser ON/OFF
 *   - •• + T4 (tap): 220 ms Echo ERASE + clear latched sends
 *   - •• + Vol+/-: Echo Feedback +/- (silent, hold-repeat)
 *   - •• (double-tap): Deep FX/Utility Page (single tap •• exits; ••+Vol+ TRS Clock)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_MODE1_STEM_DECK_H
#define SP1_MODES_MODE1_STEM_DECK_H

#include "emmc_stream_deck.h"
#include "mode_dsp_rack.h"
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

#define MODE1_SECTOR_RING_SLOTS  EMMC_DECK_RING_SLOTS
#define MODE1_SIREN_PRESET_COUNT 6U
#define MODE1_SYNARE_PRESET_COUNT 5U
#define MODE1_ECHO_TIME_STEPS    12U
#define MODE1_ECHO_STYLE_COUNT   4U

typedef struct {
    sp1_dsp_rack_t    *dsp;
    emmc_stream_deck_t deck;      /* Shared 64 KB eMMC ring inside mode union (0 B net SRAM) */
    fader_pickup_t     fx_pickup; /* Used ONLY on •• double-tap FX page; stems stay direct */

    bool     clock_emit_enabled;
    bool     prev_stems_active;
    bool     post_fader_sends;
    bool     fx_page;
    bool     fx_bypass;
    bool     trs_enabled;
    bool     synth_is_synare;
    uint8_t  active_synth_slot;
    bool     siren_gate;
    bool     siren_latched;
    bool     synare_holding;
    bool     fn_play_chord_active;
    bool     fn_play_adjusted_echo;
    bool     rwd_tap_pending;
    uint32_t rwd_tap_deadline_ms;

    float    stem_vol[4];
    float    cur_stem_vol[4];
    float    cur_echo_send[4];
    float    cur_rev_send[4];
    float    cur_ewet;
    float    cur_rwet;
    float    underrun_fade;
    uint8_t  send_hold_mask;
    uint8_t  send_latch_mask;

    /* Unified Siren & Synare 3 presets (identical to Mode 1) */
    uint8_t  siren_preset;
    float    siren_echo_wet;
    uint8_t  synare_preset;
    uint32_t synare_hit_rng;
    uint8_t  synare_fwd_flash;
    uint8_t  synare_rwd_flash;

    /* Shared FX parameters */
    uint8_t  echo_time_idx;
    float    echo_time_norm;
    float    echo_fb_norm;
    float    echo_wet;
    float    spring_wet;       /* Alias for 4-stage stereo Phaser wet */
    uint8_t  echo_style;       /* 0=TAPE1, 1=TAPE2, 2=DIGI, 3=PING PONG */
    uint8_t  echo_mode;
    bool     ping_pong;
    bool     echo_warp_active;
    int8_t   echo_warp_dir;
    float    echo_warp_offset;
    bool     spring_enabled;   /* Alias for 4-stage stereo Phaser enabled */

    uint8_t  param_overlay_kind;
    uint8_t  param_overlay_pct;
    uint32_t param_overlay_until_ms;
    uint32_t last_update_ms;
    r1_qoa_rom_player_t voice_prompt;
} mode1_stem_deck_t;

void mode1_init(mode1_stem_deck_t *m, sp1_dsp_rack_t *dsp);
bool mode1_reload_album(mode1_stem_deck_t *m);
void mode1_service_io(mode1_stem_deck_t *m);

bool mode1_is_stems_active(const mode1_stem_deck_t *m);
bool mode1_is_synth_active(const mode1_stem_deck_t *m);
bool mode1_is_silent(const mode1_stem_deck_t *m);

void mode1_select_song(mode1_stem_deck_t *m, uint32_t song_idx, bool auto_play);
void mode1_set_playing(mode1_stem_deck_t *m, bool play);
void mode1_set_trs_enabled(mode1_stem_deck_t *m, bool enable);

void mode1_handle_controls(mode1_stem_deck_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms);

void mode1_process_block(mode1_stem_deck_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames);

void mode1_fill_led_view(const mode1_stem_deck_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         uint32_t now_ms,
                         led_mode1_view_t *out_view);

void mode1_apply_ctrl_cmd(mode1_stem_deck_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_MODE1_STEM_DECK_H */
