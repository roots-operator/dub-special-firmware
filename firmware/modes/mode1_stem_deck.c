/*
 * (   (  ( dub+special )  )   ) — Mode 2: Stock eMMC Stem Mixing Desk + FX + Live Synth
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "mode1_stem_deck.h"
#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_diag.h"
#include "../hal/midi_router.h"
#include <math.h>
#include <string.h>

#define MODE1_BLOCK_SCRATCH 128U

typedef struct {
    uint8_t mode_id;
    float   tune;
    float   sweep;
    float   decay;
    float   noise;
    float   filter;
    float   res;
} mode1_synare_preset_t;

static const siren_preset_t MODE1_EXTRA_SIRENS[2] = {
    { "DEEP WOBBLE", SIREN_MODE_WOB, SIREN_WAVE_TRI, 0.28f, 0.34f, 0.72f, 0.48f, 0.32f, 0.85f },
    { "FAST ALARM",  SIREN_MODE_PLS, SIREN_WAVE_SQR, 0.72f, 0.82f, 0.65f, 0.78f, 0.58f, 0.70f },
};

static const mode1_synare_preset_t MODE1_SYNARE_PRESETS[MODE1_SYNARE_PRESET_COUNT] = {
    { SYNARE_MODE_DRUM,  0.34f, 0.62f, 0.44f, 0.18f, 0.60f, 0.38f },
    { SYNARE_MODE_LASER, 0.70f, 0.88f, 0.52f, 0.08f, 0.78f, 0.65f },
    { SYNARE_MODE_SUB,   0.20f, 0.72f, 0.76f, 0.04f, 0.40f, 0.22f },
    { SYNARE_MODE_CYM,   0.62f, 0.25f, 0.58f, 0.82f, 0.84f, 0.46f },
    { SYNARE_MODE_DRUM,  0.56f, 0.92f, 0.70f, 0.28f, 0.82f, 0.72f },
};

static const float MODE1_ECHO_TIMES_SEC[MODE1_ECHO_TIME_STEPS] = {
    0.080f, 0.110f, 0.145f, 0.185f, 0.225f, 0.275f,
    0.330f, 0.390f, 0.460f, 0.530f, 0.600f, 0.660f
};

static void mode1_sync_echo_style(mode1_stem_deck_t *m) {
    switch (m->echo_style & 3U) {
        case 1U:
            m->echo_mode = ECHO_MODE_TAPE2;
            m->ping_pong = false;
            break;
        case 2U:
            m->echo_mode = ECHO_MODE_DIGI;
            m->ping_pong = false;
            break;
        case 3U:
            m->echo_mode = ECHO_MODE_TAPE1;
            m->ping_pong = true;
            break;
        case 0U:
        default:
            m->echo_mode = ECHO_MODE_TAPE1;
            m->ping_pong = false;
            break;
    }
}

static void mode1_apply_fx_params(mode1_stem_deck_t *m) {
    if (!m || !m->dsp) return;
    float wo = m->echo_warp_offset;
    float time_norm = (wo < 0.0f)
        ? dsp_clampf(m->echo_time_norm * (1.0f + wo), 0.0f, 1.0f)
        : dsp_clampf(m->echo_time_norm + wo * (1.0f - m->echo_time_norm), 0.0f, 1.0f);
    float delay_sec = 0.04f + time_norm * 0.62f;
    float fb = m->echo_fb_norm * 0.97f;
    if ((m->echo_warp_dir != 0 || fabsf(wo) > 0.05f) && fb < 0.76f) {
        fb = 0.76f;
    }

    float delay_r = delay_sec;
    float fb_hpf = 220.0f;
    float fb_lpf = 3400.0f;
    float mod_rate = 0.85f;
    float mod_depth = 0.0014f;
    bool quantized = false;
    switch (m->echo_style & 3U) {
        case 1U:
            fb_hpf = 200.0f;
            fb_lpf = 3800.0f;
            mod_rate = 1.10f;
            mod_depth = 0.0016f;
            break;
        case 2U:
            fb_hpf = 80.0f;
            fb_lpf = 10000.0f;
            mod_rate = 0.05f;
            mod_depth = 0.0f;
            quantized = true;
            break;
        case 3U:
            delay_r = delay_sec * 0.50f;
            fb_hpf = 160.0f;
            fb_lpf = 5800.0f;
            mod_rate = 0.70f;
            mod_depth = 0.0008f;
            break;
        case 0U:
        default:
            break;
    }

    delay_varispeed_set_params(&m->dsp->echo,
                               delay_sec,
                               delay_r,
                               fb,
                               m->echo_mode,
                               m->ping_pong,
                               quantized,
                               fb_hpf,
                               fb_lpf,
                               mod_rate,
                               mod_depth,
                               true);
    if ((m->echo_style & 3U) == 1U) {
        delay_varispeed_set_tap2_gain(&m->dsp->echo, 0.72f);
    }
    tpt_fx2_set_params(&m->dsp->fx2,
                       !m->fx_bypass && m->spring_enabled && (m->spring_wet > 0.005f),
                       TPT_FX2_MODE_PHASER,
                       TPT_FILTER_BP,
                       950.0f,
                       0.55f,
                       0.25f,
                       0.45f,
                       0.85f,
                       0.65f,
                       4u);
}

static void mode1_apply_siren_params(mode1_stem_deck_t *m) {
    if (!m || !m->dsp) return;
    uint8_t idx = (uint8_t)(m->siren_preset % MODE1_SIREN_PRESET_COUNT);
    const siren_preset_t *p = (idx < SIREN_PRESET_COUNT)
                                ? &SIREN_PRESETS[idx]
                                : &MODE1_EXTRA_SIRENS[idx - SIREN_PRESET_COUNT];
    synth_njd_siren_set_norm(&m->dsp->siren,
                             p->mode,
                             p->wave,
                             p->pitch,
                             p->rate,
                             p->depth,
                             p->tone,
                             p->grit,
                             p->battery,
                             m->siren_latched);
}

static float mode1_rng_bipolar(uint32_t *rng) {
    uint32_t s = (*rng) * 1664525u + 1013904223u;
    *rng = s;
    return (float)(int32_t)(s >> 8) * (1.0f / 8388608.0f) - 1.0f;
}

static void mode1_strike_synare(mode1_stem_deck_t *m, bool high_variant) {
    if (!m || !m->dsp) return;
    const mode1_synare_preset_t *p = &MODE1_SYNARE_PRESETS[m->synare_preset % MODE1_SYNARE_PRESET_COUNT];
    const float dir = high_variant ? 1.0f : -1.0f;
    const float tune  = dsp_clampf(p->tune   + dir * 0.11f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.030f, 0.0f, 1.0f);
    const float sweep = dsp_clampf(p->sweep  + dir * 0.06f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.040f, 0.0f, 1.0f);
    const float decay = dsp_clampf(p->decay  - dir * 0.07f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.035f, 0.0f, 1.0f);
    const float noise = dsp_clampf(p->noise  + dir * 0.04f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.025f, 0.0f, 1.0f);
    const float filt  = dsp_clampf(p->filter + dir * 0.10f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.045f, 0.0f, 1.0f);
    const float res   = dsp_clampf(p->res    + dir * 0.05f + mode1_rng_bipolar(&m->synare_hit_rng) * 0.030f, 0.0f, 1.0f);
    const float vel   = dsp_clampf(0.94f     + mode1_rng_bipolar(&m->synare_hit_rng) * 0.040f, 0.88f, 1.00f);
    synth_synare3_strike_norm(&m->dsp->synare,
                              p->mode_id,
                              tune,
                              sweep,
                              decay,
                              noise,
                              filt,
                              res,
                              vel,
                              false);
}

static void mode1_arm_fx_pickup(mode1_stem_deck_t *m) {
    float targets[4] = {
        m->echo_time_norm,
        m->echo_fb_norm,
        dsp_clampf(m->echo_wet / 1.40f, 0.0f, 1.0f),
        m->spring_wet,
    };
    fader_pickup_arm_all(&m->fx_pickup, targets);
}

void mode1_init(mode1_stem_deck_t *m, sp1_dsp_rack_t *dsp) {
    if (!m) return;
    memset(m, 0, sizeof(*m));
    m->dsp = dsp;
    if (m->dsp) {
        sp1_dsp_rack_init(m->dsp);
    }
    emmc_stream_deck_init(&m->deck);
    emmc_stream_deck_set_stem_only(&m->deck, true); /* Mode 2 Option B: 4-stem tracks only */
    r1_qoa_rom_init(&m->voice_prompt);

    for (uint8_t i = 0U; i < 4U; i++) {
        m->stem_vol[i] = 0.85f;
        m->cur_stem_vol[i] = 0.85f;
    }
    m->cur_ewet = 1.12f;
    m->cur_rwet = 0.45f;
    m->underrun_fade = 1.0f;

    m->siren_preset = 0U;
    m->siren_echo_wet = 0.85f;
    m->synare_preset = 0U;
    m->synare_hit_rng = 0x51A9E321UL;

    m->echo_time_idx = 6U; /* 330 ms */
    m->echo_time_norm = dsp_clampf((MODE1_ECHO_TIMES_SEC[6] - 0.04f) / 0.62f, 0.0f, 1.0f);
    m->echo_fb_norm = 0.50f / 0.97f; /* 50% effective feedback */
    m->echo_wet = 1.12f;
    m->spring_wet = 0.45f;
    m->echo_style = 0U; /* Unified M1/M2 default: Tape 1 warm dub */
    mode1_sync_echo_style(m);
    m->spring_enabled = false;
    m->clock_emit_enabled = true;

    midi_router_set_sink_enabled("usb_midi1", true);
    mode1_set_trs_enabled(m, false);

    fader_pickup_init(&m->fx_pickup, FADER_PICKUP_DEFAULT_THRESH);
    mode1_apply_fx_params(m);
    mode1_apply_siren_params(m);

    (void)mode1_reload_album(m);
    m->prev_stems_active = mode1_is_stems_active(m);
}

bool mode1_reload_album(mode1_stem_deck_t *m) {
    if (!m) return false;
    bool ok = emmc_stream_deck_reload_album(&m->deck);
    m->prev_stems_active = mode1_is_stems_active(m);
    return ok;
}

void mode1_select_song(mode1_stem_deck_t *m, uint32_t song_idx, bool auto_play) {
    if (!m) return;
    emmc_stream_deck_select_song(&m->deck, song_idx, auto_play);
    m->prev_stems_active = mode1_is_stems_active(m);
}

void mode1_set_playing(mode1_stem_deck_t *m, bool play) {
    if (!m) return;
    if (emmc_stream_deck_set_playing(&m->deck, play)) {
        if (m->clock_emit_enabled) {
            midi_router_send_realtime(play ? 0xFAU : 0xFCU);
        }
    }
    m->prev_stems_active = mode1_is_stems_active(m);
}

void mode1_set_trs_enabled(mode1_stem_deck_t *m, bool enable) {
    if (!m) return;
    m->trs_enabled = enable;
    midi_router_set_sink_enabled("trs_midi", enable);
    if (enable) {
        hal_audio_set_speaker_enabled(true);
    }
}

static void mode1_service_wheel_up(mode1_stem_deck_t *m) {
    if (!m || !m->dsp) return;
    wheel_up_t *wu = &m->dsp->wheel_up;
    if (wheel_up_consume_seek(wu)) {
        emmc_stream_deck_prepare_start_paused(&m->deck);
    }
    if (wheel_up_needs_emmc_prime(wu)) {
        emmc_stream_deck_service_io(&m->deck);
    }
    if (wheel_up_consume_drop(wu)) {
        if (wu->is_emmc_target && emmc_album_is_valid(&m->deck.album)) {
            mode1_set_playing(m, true);
        }
    }
}

void mode1_service_io(mode1_stem_deck_t *m) {
    if (!m) return;
    mode1_service_wheel_up(m);
    emmc_stream_deck_service_io(&m->deck);
}

bool mode1_is_stems_active(const mode1_stem_deck_t *m) {
    return (m != NULL) && emmc_stream_deck_is_active(&m->deck);
}

bool mode1_is_synth_active(const mode1_stem_deck_t *m) {
    return !mode1_is_stems_active(m);
}

static void mode1_handle_fx_page(mode1_stem_deck_t *m,
                                 const button_ladder_events_t *ev,
                                 const float faders_norm[4],
                                 uint32_t now_ms) {
    if ((ev->combo_mask & SP1_BTN_VOL_UP) != 0U) {
        mode1_set_trs_enabled(m, !m->trs_enabled);
    }
    if ((ev->tap_mask & SP1_BTN_FN) != 0U) {
        m->fx_page = false;
        return;
    }
    bool fx_dirty = false;
    float eff[4];
    bool changed[4];
    for (uint8_t i = 0U; i < 4U; i++) {
        changed[i] = fader_pickup_update(&m->fx_pickup, i, faders_norm[i], &eff[i]);
    }
    if (changed[0]) {
        m->echo_time_norm = eff[0];
        m->echo_time_idx = (uint8_t)dsp_clampf(eff[0] * (float)(MODE1_ECHO_TIME_STEPS - 1U) + 0.5f,
                                               0.0f, (float)(MODE1_ECHO_TIME_STEPS - 1U));
        fx_dirty = true;
    }
    if (changed[1]) { m->echo_fb_norm = eff[1]; fx_dirty = true; }
    if (changed[2]) { m->echo_wet = eff[2] * 1.40f; fx_dirty = true; }
    if (changed[3]) { m->spring_wet = eff[3];   fx_dirty = true; }

    if ((ev->just_pressed_mask & SP1_BTN_T1) != 0U ||
        (ev->just_pressed_mask & SP1_BTN_FWD) != 0U) {
        m->echo_style = (uint8_t)((m->echo_style + 1U) % MODE1_ECHO_STYLE_COUNT);
        mode1_sync_echo_style(m);
        fx_dirty = true;
        m->param_overlay_kind = 5U;
        m->param_overlay_pct = m->echo_style;
        m->param_overlay_until_ms = now_ms + 700U;
    } else if ((ev->just_pressed_mask & SP1_BTN_RWD) != 0U) {
        m->echo_style = (uint8_t)((m->echo_style + MODE1_ECHO_STYLE_COUNT - 1U) % MODE1_ECHO_STYLE_COUNT);
        mode1_sync_echo_style(m);
        fx_dirty = true;
        m->param_overlay_kind = 5U;
        m->param_overlay_pct = m->echo_style;
        m->param_overlay_until_ms = now_ms + 700U;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T2) != 0U) {
        m->post_fader_sends = !m->post_fader_sends;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T3) != 0U) {
        m->spring_enabled = !m->spring_enabled;
        if (!m->spring_enabled && m->dsp) {
            tpt_fx2_reset(&m->dsp->fx2);
        }
        fx_dirty = true;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T4) != 0U) {
        m->send_hold_mask = 0U;
        m->send_latch_mask = 0U;
        if (m->dsp) {
            delay_varispeed_trigger_erase(&m->dsp->echo);
        }
    }
    if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U) {
        m->fx_bypass = !m->fx_bypass;
        fx_dirty = true;
    }
    if (fx_dirty) {
        mode1_apply_fx_params(m);
    }
}

void mode1_handle_controls(mode1_stem_deck_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms) {
    if (!m || !ev || !faders_norm) return;

    uint32_t dt_ms = (m->last_update_ms == 0U) ? 4U : (uint32_t)(now_ms - m->last_update_ms);
    if (dt_ms > 50U) dt_ms = 50U;
    m->last_update_ms = now_ms;
    mode1_service_wheel_up(m);
    uint32_t decay = dt_ms * 3U;
    if (m->synare_fwd_flash > decay) m->synare_fwd_flash = (uint8_t)(m->synare_fwd_flash - decay);
    else m->synare_fwd_flash = 0U;
    if (m->synare_rwd_flash > decay) m->synare_rwd_flash = (uint8_t)(m->synare_rwd_flash - decay);
    else m->synare_rwd_flash = 0U;

    /* 1. Master Volume (global, outside •• combos) */
    if ((ev->tap_mask & SP1_BTN_VOL_UP) != 0U) {
        uint8_t vol = hal_audio_get_volume();
        hal_audio_set_volume((vol + 10U > 100U) ? 100U : (uint8_t)(vol + 10U));
    } else if (((ev->hold_start_mask | ev->repeat_mask) & SP1_BTN_VOL_UP) != 0U) {
        uint8_t vol = hal_audio_get_volume();
        hal_audio_set_volume((vol + 5U > 100U) ? 100U : (uint8_t)(vol + 5U));
    }
    if ((ev->tap_mask & SP1_BTN_VOL_DOWN) != 0U) {
        uint8_t vol = hal_audio_get_volume();
        hal_audio_set_volume((vol < 10U) ? 0U : (uint8_t)(vol - 10U));
    } else if (((ev->hold_start_mask | ev->repeat_mask) & SP1_BTN_VOL_DOWN) != 0U) {
        uint8_t vol = hal_audio_get_volume();
        hal_audio_set_volume((vol < 5U) ? 0U : (uint8_t)(vol - 5U));
    }

    /* 2. •• double-tap toggles Deep FX / Utility Page */
    if ((ev->double_tap_mask & SP1_BTN_FN) != 0U) {
        m->fx_page = !m->fx_page;
        m->echo_warp_active = false;
        m->echo_warp_dir = 0;
        m->echo_warp_offset = 0.0f;
        mode1_apply_fx_params(m);
        if (m->fx_page) {
            mode1_arm_fx_pickup(m);
        }
        return;
    }

    if (m->fx_page) {
        mode1_handle_fx_page(m, ev, faders_norm, now_ms);
        return;
    }

    /* 3. Direct 4-stem faders (always direct physical response, zero pickup lockout) */
    for (uint8_t i = 0U; i < 4U; i++) {
        m->stem_vol[i] = dsp_clampf(faders_norm[i], 0.0f, 1.0f);
    }

    /* 4. •• Layer (100% identical to Mode 1 Preamp) */
    if ((ev->combo_tap_mask & SP1_BTN_T1) != 0U) {
        m->siren_preset = (uint8_t)((m->siren_preset + 1U) % MODE1_SIREN_PRESET_COUNT);
        m->active_synth_slot = (uint8_t)(m->siren_preset & 3U);
        mode1_apply_siren_params(m);
        m->param_overlay_kind = 3U;
        m->param_overlay_pct = (uint8_t)(((uint32_t)(m->siren_preset + 1U) * 100U) / MODE1_SIREN_PRESET_COUNT);
        m->param_overlay_until_ms = now_ms + 600U;
    }
    if ((ev->combo_mask & SP1_BTN_T2) != 0U) {
        m->synare_preset = (uint8_t)((m->synare_preset + 1U) % MODE1_SYNARE_PRESET_COUNT);
        m->param_overlay_kind = 4U;
        m->param_overlay_pct = m->synare_preset;
        m->param_overlay_until_ms = now_ms + 800U;
    }
    if ((ev->combo_mask & SP1_BTN_T3) != 0U) {
        m->spring_enabled = !m->spring_enabled;
        if (m->spring_enabled) {
            m->fx_bypass = false;
        } else if (m->dsp) {
            tpt_fx2_reset(&m->dsp->fx2);
        }
        mode1_apply_fx_params(m);
    }
    if ((ev->combo_mask & SP1_BTN_T4) != 0U) {
        m->send_hold_mask = 0U;
        m->send_latch_mask = 0U;
        if (m->dsp) {
            delay_varispeed_trigger_erase(&m->dsp->echo);
        }
    }

    if (((ev->combo_mask | ev->combo_repeat_mask) & SP1_BTN_VOL_UP) != 0U) {
        m->echo_fb_norm = dsp_clampf(m->echo_fb_norm + 0.08f, 0.15f, 0.95f);
        mode1_apply_fx_params(m);
        m->param_overlay_kind = 2U;
        m->param_overlay_pct = (uint8_t)(((m->echo_fb_norm - 0.15f) / (0.95f - 0.15f)) * 100.0f);
        m->param_overlay_until_ms = now_ms + 600U;
    }
    if (((ev->combo_mask | ev->combo_repeat_mask) & SP1_BTN_VOL_DOWN) != 0U) {
        m->echo_fb_norm = dsp_clampf(m->echo_fb_norm - 0.08f, 0.15f, 0.95f);
        mode1_apply_fx_params(m);
        m->param_overlay_kind = 2U;
        m->param_overlay_pct = (uint8_t)(((m->echo_fb_norm - 0.15f) / (0.95f - 0.15f)) * 100.0f);
        m->param_overlay_until_ms = now_ms + 600U;
    }

    if ((ev->combo_mask & SP1_BTN_PLAY) != 0U) {
        m->fn_play_chord_active = true;
        m->fn_play_adjusted_echo = false;
    }

    uint32_t rocker_edge = (ev->combo_mask | ev->combo_repeat_mask) & (SP1_BTN_FWD | SP1_BTN_RWD);
    if (rocker_edge != 0U && (ev->pressed_mask & SP1_BTN_PLAY) != 0U) {
        m->rwd_tap_pending = false;
        m->fn_play_adjusted_echo = true;
        if ((rocker_edge & SP1_BTN_FWD) != 0U && m->echo_time_idx + 1U < MODE1_ECHO_TIME_STEPS) {
            m->echo_time_idx++;
        }
        if ((rocker_edge & SP1_BTN_RWD) != 0U && m->echo_time_idx > 0U) {
            m->echo_time_idx--;
        }
        m->echo_time_norm = dsp_clampf((MODE1_ECHO_TIMES_SEC[m->echo_time_idx] - 0.04f) / 0.62f, 0.0f, 1.0f);
        mode1_apply_fx_params(m);
        m->param_overlay_kind = 1U;
        m->param_overlay_pct = (uint8_t)(((uint32_t)(m->echo_time_idx + 1U) * 100U) / MODE1_ECHO_TIME_STEPS);
        m->param_overlay_until_ms = now_ms + 600U;
    } else if ((ev->pressed_mask & SP1_BTN_PLAY) == 0U) {
        if ((ev->combo_double_tap_mask & SP1_BTN_RWD) != 0U && m->dsp) {
            /* Wheel-Up & Come Again: immediate on 2nd press (playing or paused) */
            m->rwd_tap_pending = false;
            m->echo_warp_active = false;
            m->echo_warp_dir = 0;
            m->echo_warp_offset = 0.0f;
            bool is_emmc = emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U;
            if (is_emmc && m->deck.playing) {
                m->deck.playing = false;
                __DSB();
            }
            wheel_up_trigger(&m->dsp->wheel_up, is_emmc);
        } else if ((ev->combo_tap_mask & SP1_BTN_FWD) != 0U) {
            m->rwd_tap_pending = false;
            if (!emmc_album_has_stems(&m->deck.album)) {
                r1_qoa_rom_trigger_no_stems(&m->voice_prompt);
            } else {
                (void)emmc_stream_deck_step_song(&m->deck, 1, m->deck.playing);
                m->prev_stems_active = mode1_is_stems_active(m);
            }
        } else if ((ev->combo_tap_mask & SP1_BTN_RWD) != 0U) {
            m->rwd_tap_pending = true;
            m->rwd_tap_deadline_ms = now_ms + BTN_DOUBLE_TAP_MS;
        }
        if ((ev->combo_hold_start_mask & SP1_BTN_FWD) != 0U) {
            m->rwd_tap_pending = false;
            m->echo_warp_dir = 1;
            m->echo_warp_active = true;
        } else if ((ev->combo_hold_start_mask & SP1_BTN_RWD) != 0U) {
            m->rwd_tap_pending = false;
            m->echo_warp_dir = -1;
            m->echo_warp_active = true;
        }
    }

    if (m->rwd_tap_pending && (int32_t)(now_ms - m->rwd_tap_deadline_ms) >= 0) {
        m->rwd_tap_pending = false;
        if (!emmc_album_has_stems(&m->deck.album)) {
            r1_qoa_rom_trigger_no_stems(&m->voice_prompt);
        } else if (emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U) {
            if (emmc_stream_deck_elapsed_frames(&m->deck) > (3U * (uint32_t)SP1_SAMPLE_RATE)) {
                mode1_select_song(m, m->deck.song_idx, m->deck.playing);
            } else {
                (void)emmc_stream_deck_step_song(&m->deck, -1, m->deck.playing);
                m->prev_stems_active = mode1_is_stems_active(m);
            }
        }
    }

    if (m->echo_warp_active &&
        ((ev->pressed_mask & SP1_BTN_FN) == 0U ||
         (ev->pressed_mask & (SP1_BTN_FWD | SP1_BTN_RWD)) == 0U)) {
        m->echo_warp_dir = 0;
        m->echo_warp_active = false;
    }
    if (m->echo_warp_dir > 0) {
        m->echo_warp_offset = dsp_maxf(-0.75f, m->echo_warp_offset - 0.006f);
        mode1_apply_fx_params(m);
    } else if (m->echo_warp_dir < 0) {
        m->echo_warp_offset = dsp_minf(0.85f, m->echo_warp_offset + 0.006f);
        mode1_apply_fx_params(m);
    } else if (fabsf(m->echo_warp_offset) > 1e-4f) {
        if (m->echo_warp_offset > 0.0f) {
            m->echo_warp_offset = dsp_maxf(0.0f, m->echo_warp_offset - 0.007f);
        } else {
            m->echo_warp_offset = dsp_minf(0.0f, m->echo_warp_offset + 0.007f);
        }
        mode1_apply_fx_params(m);
    }

    if (m->fn_play_chord_active &&
        (((ev->just_released_mask & SP1_BTN_PLAY) != 0U) ||
         ((ev->pressed_mask & SP1_BTN_PLAY) == 0U))) {
        if (!m->fn_play_adjusted_echo) {
            if (m->dsp && wheel_up_is_muting_dry(&m->dsp->wheel_up)) {
                bool was_emmc = m->dsp->wheel_up.is_emmc_target;
                wheel_up_cancel(&m->dsp->wheel_up);
                if (was_emmc && emmc_album_is_valid(&m->deck.album)) {
                    mode1_set_playing(m, true);
                }
            } else if (emmc_album_is_valid(&m->deck.album) && emmc_album_has_stems(&m->deck.album)) {
                mode1_set_playing(m, !m->deck.playing);
            } else {
                r1_qoa_rom_trigger_no_stems(&m->voice_prompt);
            }
        }
        m->fn_play_chord_active = false;
        m->fn_play_adjusted_echo = false;
    }

    /* 5. Bare 1-Click Performance Surface (always live whether playing OR paused!):
     *    T1..T4 = Stem Echo sends (hold = throw, double-tap = latch) */
    for (uint8_t i = 0U; i < 4U; i++) {
        uint32_t tbit = (1UL << i);
        if ((ev->just_pressed_mask & tbit) != 0U) {
            m->send_hold_mask |= (uint8_t)(1U << i);
        }
        if ((ev->just_released_mask & tbit) != 0U) {
            m->send_hold_mask &= (uint8_t)~(1U << i);
        }
        if ((ev->double_tap_mask & tbit) != 0U) {
            m->send_latch_mask ^= (uint8_t)(1U << i);
        }
    }

    /* Play alone: 1-click NJD SE-1 Dub Siren (hold = momentary gate, double-tap = latch) */
    if ((ev->double_tap_mask & SP1_BTN_PLAY) != 0U && m->dsp) {
        m->siren_latched = !m->siren_latched;
        m->siren_gate = m->siren_latched;
        mode1_apply_siren_params(m);
        synth_njd_siren_set_gate(&m->dsp->siren, m->siren_latched);
    } else if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U && m->dsp) {
        m->siren_latched = false;
        m->siren_gate = true;
        mode1_apply_siren_params(m);
        synth_njd_siren_set_gate(&m->dsp->siren, true);
    }
    if ((ev->just_released_mask & SP1_BTN_PLAY) != 0U && m->siren_gate && !m->siren_latched && m->dsp) {
        m->siren_gate = false;
        synth_njd_siren_set_gate(&m->dsp->siren, false);
    }

    /* FWD / RWD alone: instant 1-click Synare 3 High / Low strike */
    if ((ev->just_pressed_mask & SP1_BTN_FWD) != 0U) {
        mode1_strike_synare(m, true);
        m->synare_fwd_flash = 255U;
    }
    if ((ev->just_pressed_mask & SP1_BTN_RWD) != 0U) {
        mode1_strike_synare(m, false);
        m->synare_rwd_flash = 255U;
    }
}

/* File-scope scratch buffers (keeps stack tiny) */
static float s_m1_dry_l[MODE1_BLOCK_SCRATCH];
static float s_m1_dry_r[MODE1_BLOCK_SCRATCH];
static float s_m1_sir_dry[MODE1_BLOCK_SCRATCH];
static float s_m1_syn_dry[MODE1_BLOCK_SCRATCH];
static float s_m1_echo_in_l[MODE1_BLOCK_SCRATCH];
static float s_m1_echo_in_r[MODE1_BLOCK_SCRATCH];
static float s_m1_echo_out_l[MODE1_BLOCK_SCRATCH];
static float s_m1_echo_out_r[MODE1_BLOCK_SCRATCH];
static float s_m1_phs_out_l[MODE1_BLOCK_SCRATCH];
static float s_m1_phs_out_r[MODE1_BLOCK_SCRATCH];

static __attribute__((noinline)) void mode1_zero_fbuf(float *buf, size_t n) {
    dsp_zero_words(buf, n * sizeof(float));
}

static __attribute__((noinline)) void mode1_tap_synth_pcm(const float *sir_dry,
                                                          const float *syn_dry,
                                                          float sir_dry_g,
                                                          size_t n) {
    float tmp[MODE1_BLOCK_SCRATCH];
    if (sir_dry && syn_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = sir_dry[i] * sir_dry_g + syn_dry[i] * 0.95f;
    } else if (sir_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = sir_dry[i] * sir_dry_g;
    } else if (syn_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = syn_dry[i] * 0.95f;
    } else {
        mode1_zero_fbuf(tmp, n);
    }
    hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_SYNTH, tmp, NULL, n);
}

static __attribute__((noinline)) void mode1_mix_synths(const float *sir_dry,
                                                       const float *syn_dry,
                                                       float sir_send,
                                                       bool clear_dst,
                                                       float *dry_l,
                                                       float *dry_r,
                                                       float *echo_in_l,
                                                       float *echo_in_r,
                                                       size_t n) {
    const float sir_dry_g = clear_dst ? SP1_SYNTH_SIREN_DRY_PAUSED : SP1_SYNTH_SIREN_DRY_PLAY;
    const float syn_dry_g = clear_dst ? SP1_SYNTH_SYNARE_DRY_PAUSED : SP1_SYNTH_SYNARE_DRY_PLAY;
    if (clear_dst) {
        mode1_zero_fbuf(dry_l, n);
        mode1_zero_fbuf(dry_r, n);
        mode1_zero_fbuf(echo_in_l, n);
        mode1_zero_fbuf(echo_in_r, n);
    }
    if (sir_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float sd = sir_dry[i] * sir_dry_g;
            const float se = sir_dry[i] * sir_send;
            dry_l[i] += sd;
            dry_r[i] += sd;
            echo_in_l[i] += se;
            echo_in_r[i] += se;
        }
    }
    if (syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float sd = syn_dry[i] * syn_dry_g;
            const float se = syn_dry[i] * SP1_SYNTH_SYNARE_ECHO_M2;
            dry_l[i] += sd;
            dry_r[i] += sd;
            echo_in_l[i] += se;
            echo_in_r[i] += se;
        }
    }
}

static __attribute__((noinline)) void mode1_mix_phaser_limit(mode1_stem_deck_t *m,
                                                             float pwet,
                                                             float *out_l,
                                                             float *out_r,
                                                             size_t n) {
    float cur_p = m->cur_rwet;
    tpt_fx2_process_block(&m->dsp->fx2, out_l, out_r, s_m1_phs_out_l, s_m1_phs_out_r, n);
    if (fabsf(cur_p - pwet) < 1e-5f) {
        cur_p = pwet;
        const float dry_w = 1.0f - cur_p;
        for (size_t i = 0U; i < n; i++) {
            out_l[i] = dsp_master_limit(out_l[i] * dry_w + s_m1_phs_out_l[i] * cur_p);
            out_r[i] = dsp_master_limit(out_r[i] * dry_w + s_m1_phs_out_r[i] * cur_p);
        }
    } else {
        for (size_t i = 0U; i < n; i++) {
            cur_p += (pwet - cur_p) * 0.008f;
            const float dry_w = 1.0f - cur_p;
            out_l[i] = dsp_master_limit(out_l[i] * dry_w + s_m1_phs_out_l[i] * cur_p);
            out_r[i] = dsp_master_limit(out_r[i] * dry_w + s_m1_phs_out_r[i] * cur_p);
        }
    }
    m->cur_rwet = cur_p;
}

static __attribute__((noinline)) void mode1_apply_limit_pair(float *out_l, float *out_r, size_t n) {
    for (size_t i = 0U; i < n; i++) {
        out_l[i] = dsp_master_limit(out_l[i]);
        out_r[i] = dsp_master_limit(out_r[i]);
    }
}

static __attribute__((noinline)) void mode1_sum_master(mode1_stem_deck_t *m,
                                                       const float *dry_l,
                                                       const float *dry_r,
                                                       const float *echo_l,
                                                       const float *echo_r,
                                                       float ewet,
                                                       float pwet,
                                                       bool phs_active,
                                                       bool stem_starved,
                                                       float *out_l,
                                                       float *out_r,
                                                       size_t n) {
    float cur_e = m->cur_ewet;
    float ufade = m->underrun_fade;
    const float ufade_tgt = stem_starved ? 0.0f : 1.0f;
    const bool do_fade = (ufade != ufade_tgt);
    const bool steady_e = (fabsf(cur_e - ewet) < 1e-5f);

    if (!do_fade && steady_e && !phs_active) {
        m->cur_ewet = ewet;
        m->cur_rwet = pwet;
        if (echo_l) {
            for (size_t i = 0U; i < n; i++) {
                out_l[i] = dsp_master_limit(dry_l[i] + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(dry_r[i] + echo_r[i] * ewet);
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                out_l[i] = dsp_master_limit(dry_l[i]);
                out_r[i] = dsp_master_limit(dry_r[i]);
            }
        }
        return;
    }

    if (!do_fade && steady_e) {
        cur_e = ewet;
        for (size_t i = 0U; i < n; i++) {
            out_l[i] = dry_l[i] + (echo_l ? echo_l[i] * cur_e : 0.0f);
            out_r[i] = dry_r[i] + (echo_r ? echo_r[i] * cur_e : 0.0f);
        }
    } else {
        for (size_t i = 0U; i < n; i++) {
            cur_e += (ewet - cur_e) * 0.008f;
            float dg = 1.0f;
            if (do_fade) {
                if (stem_starved) {
                    ufade -= 0.02f;
                    if (ufade < 0.0f) ufade = 0.0f;
                } else {
                    ufade += 0.02f;
                    if (ufade > 1.0f) ufade = 1.0f;
                }
                dg = ufade;
            }
            out_l[i] = dry_l[i] * dg + (echo_l ? echo_l[i] * cur_e : 0.0f);
            out_r[i] = dry_r[i] * dg + (echo_r ? echo_r[i] * cur_e : 0.0f);
        }
    }
    m->underrun_fade = ufade;
    m->cur_ewet = cur_e;

    if (phs_active && m->dsp) {
        mode1_mix_phaser_limit(m, pwet, out_l, out_r, n);
    } else {
        m->cur_rwet = pwet;
        mode1_apply_limit_pair(out_l, out_r, n);
    }
}

bool mode1_is_silent(const mode1_stem_deck_t *m) {
    if (!m || !m->dsp) return true;
    if (wheel_up_is_active(&m->dsp->wheel_up)) return false;
    if (r1_qoa_rom_is_active(&m->voice_prompt)) return false;
    const bool phs_on = !m->fx_bypass && m->spring_enabled && (m->spring_wet > 0.005f);
    return !mode1_is_stems_active(m) &&
           !m->dsp->siren.gate && m->dsp->siren.asleep &&
           m->dsp->synare.asleep &&
           m->dsp->echo.asleep &&
           (!phs_on || tpt_fx2_is_asleep(&m->dsp->fx2));
}

static __attribute__((noinline)) bool mode1_unpack_stems_chunk(mode1_stem_deck_t *m,
                                                               uint8_t active_sends,
                                                               bool has_synth,
                                                               size_t n,
                                                               bool *out_echo_sent) {
    emmc_stream_deck_t *d = &m->deck;
    float tgt_vol[4], tgt_echo[4], tgt_rev[4];
    bool need_echo_buf = has_synth;
    bool stem_echo_sent = false;
    bool stem_starved = false;
    const bool warp_grab = m->echo_warp_active && (active_sends == 0U);
    for (uint8_t k = 0U; k < 4U; k++) {
        tgt_vol[k] = m->stem_vol[k];
        tgt_rev[k] = 0.0f;
        if ((active_sends & (1U << k)) != 0U) {
            tgt_echo[k] = (m->post_fader_sends ? m->stem_vol[k] : 1.0f) * 1.45f;
            need_echo_buf = true;
        } else if (warp_grab) {
            tgt_echo[k] = m->stem_vol[k] * 0.75f;
            need_echo_buf = true;
        } else {
            tgt_echo[k] = 0.0f;
            if (m->cur_echo_send[k] > 1e-5f) need_echo_buf = true;
        }
    }

    mode1_zero_fbuf(s_m1_dry_l, n);
    mode1_zero_fbuf(s_m1_dry_r, n);
    if (need_echo_buf) {
        mode1_zero_fbuf(s_m1_echo_in_l, n);
        mode1_zero_fbuf(s_m1_echo_in_r, n);
    }

    const float gain_alpha = 0.008f;
    bool clock_tick = false;
    stem_starved = emmc_stream_deck_read_stems_mix(
        d, n,
        m->cur_stem_vol, tgt_vol,
        m->cur_echo_send, tgt_echo,
        m->cur_rev_send, tgt_rev,
        gain_alpha,
        m->clock_emit_enabled,
        s_m1_dry_l, s_m1_dry_r,
        need_echo_buf ? s_m1_echo_in_l : NULL,
        need_echo_buf ? s_m1_echo_in_r : NULL,
        &stem_echo_sent,
        &clock_tick);
    if (clock_tick) {
        midi_router_send_realtime(0xF8U);
    }

    *out_echo_sent = stem_echo_sent;
    return stem_starved;
}

static __attribute__((noinline)) bool mode1_process_wheel_up_chunk(mode1_stem_deck_t *m,
                                                                     bool siren_run,
                                                                     bool synare_run,
                                                                     float sir_send,
                                                                     size_t n) {
    bool wu_ran = wheel_up_process_block(&m->dsp->wheel_up, s_m1_dry_l, s_m1_echo_in_l, n);
    if (wu_ran) {
        memcpy(s_m1_dry_r, s_m1_dry_l, n * sizeof(float));
        memcpy(s_m1_echo_in_r, s_m1_echo_in_l, n * sizeof(float));
    }
    if (siren_run || synare_run) {
        mode1_mix_synths(siren_run ? s_m1_sir_dry : NULL,
                         synare_run ? s_m1_syn_dry : NULL,
                         sir_send, !wu_ran,
                         s_m1_dry_l, s_m1_dry_r,
                         s_m1_echo_in_l, s_m1_echo_in_r, n);
    } else if (!wu_ran) {
        mode1_zero_fbuf(s_m1_dry_l, n);
        mode1_zero_fbuf(s_m1_dry_r, n);
    }
    return wu_ran;
}

static __attribute__((noinline)) void mode1_process_chunk(mode1_stem_deck_t *m,
                                                           bool stems_active,
                                                           uint8_t active_sends,
                                                           bool fx_on,
                                                           bool phs_on,
                                                           float ewet,
                                                           float pwet,
                                                           float sir_send,
                                                           float *out_l,
                                                           float *out_r,
                                                           size_t n) {
    const bool siren_run  = m->dsp->siren.gate || !m->dsp->siren.asleep;
    const bool synare_run = !m->dsp->synare.asleep;
    const bool has_synth  = siren_run || synare_run;

    if (siren_run) synth_njd_siren_process_block(&m->dsp->siren, s_m1_sir_dry, NULL, n);
    if (synare_run) synth_synare3_process_block(&m->dsp->synare, s_m1_syn_dry, NULL, n);
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_SYNTH)) {
        mode1_tap_synth_pcm(siren_run ? s_m1_sir_dry : NULL,
                            synare_run ? s_m1_syn_dry : NULL,
                            stems_active ? 1.00f : 1.35f, n);
    }

    bool stem_echo_sent = false;
    bool stem_starved = false;
    bool wu_ran = false;
    if (wheel_up_is_muting_dry(&m->dsp->wheel_up)) {
        wu_ran = mode1_process_wheel_up_chunk(m, siren_run, synare_run, sir_send, n);
    } else if (stems_active) {
        stem_starved = mode1_unpack_stems_chunk(m, active_sends, has_synth, n, &stem_echo_sent);
        wheel_up_apply_unmute_fade(&m->dsp->wheel_up, s_m1_dry_l, s_m1_dry_r, n);
        wheel_up_capture_block(&m->dsp->wheel_up, s_m1_dry_l, s_m1_dry_r, n);
        if (has_synth) {
            mode1_mix_synths(siren_run ? s_m1_sir_dry : NULL,
                             synare_run ? s_m1_syn_dry : NULL,
                             sir_send, false,
                             s_m1_dry_l, s_m1_dry_r,
                             s_m1_echo_in_l, s_m1_echo_in_r, n);
        }
    } else {
        mode1_mix_synths(siren_run ? s_m1_sir_dry : NULL,
                         synare_run ? s_m1_syn_dry : NULL,
                         sir_send, true,
                         s_m1_dry_l, s_m1_dry_r,
                         s_m1_echo_in_l, s_m1_echo_in_r, n);
    }

    const bool echo_has_in = stem_echo_sent || has_synth || wu_ran;
    bool echo_ran = false;
    if (fx_on && (echo_has_in || !m->dsp->echo.asleep)) {
        delay_varispeed_process_block(&m->dsp->echo,
                                      echo_has_in ? s_m1_echo_in_l : NULL,
                                      echo_has_in ? s_m1_echo_in_r : NULL,
                                      s_m1_echo_out_l, s_m1_echo_out_r, n);
        echo_ran = true;
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_ECHO_OUT)) {
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_ECHO_OUT,
                                echo_ran ? s_m1_echo_out_l : NULL,
                                echo_ran ? s_m1_echo_out_r : NULL, n);
    }

    const bool phs_active = phs_on && (stems_active || wu_ran || has_synth || echo_ran || !tpt_fx2_is_asleep(&m->dsp->fx2));
    mode1_sum_master(m,
                     s_m1_dry_l, s_m1_dry_r,
                     echo_ran ? s_m1_echo_out_l : NULL,
                     echo_ran ? s_m1_echo_out_r : NULL,
                     ewet, pwet, phs_active, stem_starved,
                     out_l, out_r, n);
}

void mode1_process_block(mode1_stem_deck_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames) {
    if (!out_l || !out_r || frames == 0U) return;
    if (!m || !m->dsp) {
        mode1_zero_fbuf(out_l, frames);
        mode1_zero_fbuf(out_r, frames);
        return;
    }

    const bool stems_active = mode1_is_stems_active(m);
    const bool wu_mute = wheel_up_is_muting_dry(&m->dsp->wheel_up);
    const bool fx_on = !m->fx_bypass;
    const bool phs_on = fx_on && m->spring_enabled && (m->spring_wet > 0.005f);
    const bool phs_tail = phs_on && !tpt_fx2_is_asleep(&m->dsp->fx2);

    if (!stems_active && !wu_mute &&
        !r1_qoa_rom_is_active(&m->voice_prompt) &&
        !m->dsp->siren.gate && m->dsp->siren.asleep &&
        m->dsp->synare.asleep &&
        m->dsp->echo.asleep &&
        !phs_tail) {
        mode1_zero_fbuf(out_l, frames);
        mode1_zero_fbuf(out_r, frames);
        return;
    }

    const float ewet = fx_on ? m->echo_wet : 0.0f;
    const float pwet = phs_on ? m->spring_wet : 0.0f;
    const float sir_send = m->siren_echo_wet * SP1_SYNTH_SIREN_ECHO_M2;
    const uint8_t active_sends = (uint8_t)(m->send_hold_mask | m->send_latch_mask);

    size_t offset = 0U;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > MODE1_BLOCK_SCRATCH) n = MODE1_BLOCK_SCRATCH;
        mode1_process_chunk(m, stems_active, active_sends, fx_on, phs_on,
                            ewet, pwet, sir_send, out_l + offset, out_r + offset, n);
        if (r1_qoa_rom_is_active(&m->voice_prompt)) {
            r1_qoa_rom_render_add_48k(&m->voice_prompt, 0.90f, out_l + offset, out_r + offset, n);
            mode1_apply_limit_pair(out_l + offset, out_r + offset, n);
        }
        offset += n;
    }
}

void mode1_fill_led_view(const mode1_stem_deck_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         uint32_t now_ms,
                         led_mode1_view_t *out_view) {
    if (!m || !out_view) return;
    memset(out_view, 0, sizeof(*out_view));
    out_view->stems_active = mode1_is_stems_active(m);
    out_view->synth_is_synare = m->synth_is_synare;
    out_view->fx_page = m->fx_page;
    out_view->post_fader_sends = m->post_fader_sends;
    out_view->trs_enabled = m->trs_enabled;
    out_view->fx_bypass = m->fx_bypass;
    out_view->echo_style = m->echo_style;
    out_view->tape2_enabled = (m->echo_style == 1U || m->echo_style == 3U);
    out_view->ping_pong_enabled = m->ping_pong;
    out_view->erase_active = m->dsp ? delay_varispeed_is_erasing(&m->dsp->echo) : false;
    out_view->spring_enabled = m->spring_enabled;
    out_view->phaser_enabled = m->spring_enabled;
    out_view->siren_active = m->siren_gate;
    out_view->synare_fwd_flash = m->synare_fwd_flash;
    out_view->synare_rwd_flash = m->synare_rwd_flash;
    out_view->active_synth_slot = (uint8_t)(m->siren_preset & 3U);
    memcpy(out_view->stem_env, m->deck.cur_stem_env, 4U);
    out_view->send_active_mask = (uint8_t)(m->send_hold_mask | m->send_latch_mask);
    if (m->dsp) {
        out_view->synth_lfo_level =
            (uint8_t)dsp_clampf((m->dsp->siren.lfo_rc_state * 0.5f + 0.5f) * 255.0f, 0.0f, 255.0f);
    }
    if ((int32_t)(m->param_overlay_until_ms - now_ms) > 0) {
        out_view->param_overlay_kind = m->param_overlay_kind;
        out_view->param_overlay_pct = m->param_overlay_pct;
    }
    if (ev) {
        out_view->battery_overlay = ev->fn_battery_view;
        out_view->fn_hold_ms = ev->fn_hold_ms;
    }
    if (chg) {
        out_view->charger = *chg;
    }
    if (m->dsp) {
        out_view->wheel_up_phase = m->dsp->wheel_up.phase;
        out_view->wheel_up_chase_pos = m->dsp->wheel_up.chase_pos;
    }
}

void mode1_apply_ctrl_cmd(mode1_stem_deck_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          uint32_t now_ms) {
    if (!m || !cmd) return;
    bool fx_dirty = false;
    switch ((sp1_ctrl_cmd_id_t)cmd->cmd_id) {
        case SP1_CTRL_SET_SIREN_PRESET:
            m->siren_preset = (uint8_t)(cmd->val_u16 % MODE1_SIREN_PRESET_COUNT);
            mode1_apply_siren_params(m);
            m->param_overlay_kind = 3U;
            m->param_overlay_pct = (uint8_t)(((uint32_t)m->siren_preset * 100U) / (MODE1_SIREN_PRESET_COUNT - 1U));
            m->param_overlay_until_ms = now_ms + 700U;
            break;
        case SP1_CTRL_SET_SYNARE_PRESET:
            m->synare_preset = (uint8_t)(cmd->val_u16 % MODE1_SYNARE_PRESET_COUNT);
            m->param_overlay_kind = 4U;
            m->param_overlay_pct = (uint8_t)(((uint32_t)m->synare_preset * 100U) / (MODE1_SYNARE_PRESET_COUNT - 1U));
            m->param_overlay_until_ms = now_ms + 700U;
            break;
        case SP1_CTRL_SET_ECHO_STYLE:
            m->echo_style = (uint8_t)(cmd->val_u16 & 3U);
            mode1_sync_echo_style(m);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_TIME_NORM: {
            float tn = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            m->echo_time_norm = tn;
            m->echo_time_idx = (uint8_t)(tn * (float)(MODE1_ECHO_TIME_STEPS - 1U) + 0.5f);
            fx_dirty = true;
            break;
        }
        case SP1_CTRL_SET_ECHO_FB_NORM:
            m->echo_fb_norm = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_WET_NORM:
            m->echo_wet = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.40f);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_SEND_NORM:
            if (cmd->arg0 < 4U) {
                uint8_t bit = (uint8_t)(1U << cmd->arg0);
                if (cmd->val_u16 == 2U) m->send_latch_mask ^= bit;
                else if (cmd->val_u16 != 0U) m->send_latch_mask |= bit;
                else m->send_latch_mask &= (uint8_t)~bit;
            }
            break;
        case SP1_CTRL_SET_PHASER_ENABLE: {
            bool en = (cmd->val_u16 == 2U) ? !m->spring_enabled : (cmd->val_u16 != 0U);
            if (en != m->spring_enabled) {
                m->spring_enabled = en;
                hal_diag_log(en ? "M1 phs ON" : "M1 phs OFF");
                fx_dirty = true;
            }
            break;
        }
        case SP1_CTRL_SET_PHASER_WET_NORM:
            m->spring_wet = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_FX_BYPASS:
            m->fx_bypass = (cmd->val_u16 == 2U) ? !m->fx_bypass : (cmd->val_u16 != 0U);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ROUTING_FLAG:
            m->post_fader_sends = (cmd->val_u16 == 2U) ? !m->post_fader_sends : (cmd->val_u16 != 0U);
            break;
        case SP1_CTRL_SET_SONG_PLAY:
            if (cmd->arg0 == 0U) {
                mode1_set_playing(m, false);
            } else if (cmd->arg0 == 1U) {
                if (emmc_album_has_stems(&m->deck.album)) {
                    mode1_set_playing(m, true);
                } else {
                    r1_qoa_rom_trigger_no_stems(&m->voice_prompt);
                }
            } else if (cmd->arg0 == 2U) {
                if (emmc_album_has_stems(&m->deck.album)) {
                    mode1_set_playing(m, !m->deck.playing);
                } else {
                    r1_qoa_rom_trigger_no_stems(&m->voice_prompt);
                }
            } else if (cmd->arg0 == 3U && emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U) {
                mode1_select_song(m, (uint32_t)(cmd->val_u16 % m->deck.album.num_songs), true);
            }
            break;
        case SP1_CTRL_SET_SUBPAGE:
            m->fx_page = (cmd->val_u16 == 2U) ? !m->fx_page : (cmd->val_u16 != 0U);
            if (m->fx_page) {
                mode1_arm_fx_pickup(m);
            }
            break;
        case SP1_CTRL_ECHO_ERASE:
            m->send_latch_mask = 0U;
            if (m->dsp) {
                delay_varispeed_trigger_erase(&m->dsp->echo);
            }
            break;
        case SP1_CTRL_RESET_DEFAULTS:
            m->fx_bypass = false;
            m->post_fader_sends = false;
            m->echo_time_idx = 6U;
            m->echo_time_norm = dsp_clampf((MODE1_ECHO_TIMES_SEC[6] - 0.04f) / 0.62f, 0.0f, 1.0f);
            m->echo_fb_norm = 0.50f / 0.97f;
            m->echo_wet = 1.12f;
            m->spring_wet = 0.45f;
            m->echo_style = 0U;
            mode1_sync_echo_style(m);
            m->spring_enabled = false;
            m->siren_preset = 0U;
            m->siren_latched = false;
            m->synare_preset = 0U;
            m->send_latch_mask = 0U;
            mode1_apply_siren_params(m);
            fx_dirty = true;
            break;
        default:
            break;
    }
    if (fx_dirty) {
        mode1_apply_fx_params(m);
    }
}
