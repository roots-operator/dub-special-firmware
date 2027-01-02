/*
 * (   (  ( dub+special )  )   ) — Mode 1: 4-Way Reggae Sound-System Preamp
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "mode4_preamp.h"
#include "mode_scratch.h"
#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_diag.h"
#include "../hal/hal_usbd_uac1.h"
#include <math.h>
#include <string.h>

#define MODE4_BLOCK_SCRATCH SP1_MODE_BLOCK_SCRATCH

/* Mode 1 calibrated isolator taper:
 *   v <= 0.01          -> exact 0.0f (-inf dB kill)
 *   |v - 0.72| < 0.015 -> 1.00f (0.0 dB true unity — zero master-limiter IMD on Tops!)
 *   0.01 < v < 0.72    -> 1.00f * t * t (smooth quadratic cut)
 *   v > 0.72           -> 1.00f .. 1.75f (+4.9 dB clean boost above detent)
 */
static float mode4_fader_to_gain(float v) {
    v = dsp_clampf(v, 0.0f, 1.0f);
    if (v <= 0.01f) return 0.0f;
    if (fabsf(v - 0.72f) < 0.015f) return 1.00f;
    if (v > 0.72f) {
        const float u = (v - 0.72f) / (1.0f - 0.72f);
        return 1.00f + (1.75f - 1.00f) * u;
    }
    const float t = (v - 0.01f) / (0.72f - 0.01f);
    return t * t;
}

typedef struct {
    uint8_t mode_id;
    float   tune;
    float   sweep;
    float   decay;
    float   noise;
    float   filter;
    float   res;
} mode4_synare_preset_t;

static const siren_preset_t MODE4_EXTRA_SIRENS[2] = {
    { "DEEP WOBBLE", SIREN_MODE_WOB, SIREN_WAVE_TRI, 0.28f, 0.34f, 0.72f, 0.48f, 0.32f, 0.85f },
    { "FAST ALARM",  SIREN_MODE_PLS, SIREN_WAVE_SQR, 0.72f, 0.82f, 0.65f, 0.78f, 0.58f, 0.70f },
};

static const mode4_synare_preset_t MODE4_SYNARE_PRESETS[MODE4_SYNARE_PRESET_COUNT] = {
    /* 0: Dub Tom (PLAY_1) */
    { SYNARE_MODE_DRUM,  0.34f, 0.62f, 0.44f, 0.18f, 0.60f, 0.38f },
    /* 1: Space Laser (PLAY_2) */
    { SYNARE_MODE_LASER, 0.70f, 0.88f, 0.52f, 0.08f, 0.78f, 0.65f },
    /* 2: Deep Sub Drop (PLAY_3) */
    { SYNARE_MODE_SUB,   0.20f, 0.72f, 0.76f, 0.04f, 0.40f, 0.22f },
    /* 3: Metallic Cym (PLAY_4) */
    { SYNARE_MODE_CYM,   0.62f, 0.25f, 0.58f, 0.82f, 0.84f, 0.46f },
    /* 4: Sci-Fi Sweep (all 4 side LEDs off) */
    { SYNARE_MODE_DRUM,  0.56f, 0.92f, 0.70f, 0.28f, 0.82f, 0.72f },
};

static const float MODE4_ECHO_TIMES_SEC[MODE4_ECHO_TIME_STEPS] = {
    0.080f, 0.110f, 0.145f, 0.185f, 0.225f, 0.275f,
    0.330f, 0.390f, 0.460f, 0.530f, 0.600f, 0.660f
};

static void mode4_sync_echo_style(mode4_preamp_t *m) {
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

static void mode4_apply_echo_params(mode4_preamp_t *m) {
    if (!m || !m->dsp) return;
    float wo = m->echo_warp_offset;
    float time_norm = (wo < 0.0f)
        ? dsp_clampf(m->echo_time_norm * (1.0f + wo), 0.0f, 1.0f)
        : dsp_clampf(m->echo_time_norm + wo * (1.0f - m->echo_time_norm), 0.0f, 1.0f);
    float delay_sec = 0.04f + time_norm * 0.62f;
    float fb = m->echo_fb;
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
        case 1U: /* TAPE 2 gallop */
            fb_hpf = 200.0f;
            fb_lpf = 3800.0f;
            mod_rate = 1.10f;
            mod_depth = 0.0016f;
            break;
        case 2U: /* DIGI bright */
            fb_hpf = 80.0f;
            fb_lpf = 10000.0f;
            mod_rate = 0.05f;
            mod_depth = 0.0f;
            quantized = true;
            break;
        case 3U: /* Stereo PING PONG */
            delay_r = delay_sec * 0.50f;
            fb_hpf = 160.0f;
            fb_lpf = 5800.0f;
            mod_rate = 0.70f;
            mod_depth = 0.0008f;
            break;
        case 0U: /* TAPE 1 warm dub */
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
                       !m->fx_bypass && m->phaser_enabled && (m->phaser_wet > 0.005f),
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

static void mode4_apply_siren_params(mode4_preamp_t *m) {
    if (!m || !m->dsp) return;
    uint8_t idx = (uint8_t)(m->siren_preset % MODE4_SIREN_PRESET_COUNT);
    const siren_preset_t *p = (idx < SIREN_PRESET_COUNT)
                                ? &SIREN_PRESETS[idx]
                                : &MODE4_EXTRA_SIRENS[idx - SIREN_PRESET_COUNT];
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

static float mode4_rng_bipolar(uint32_t *rng) {
    uint32_t s = (*rng) * 1664525u + 1013904223u;
    *rng = s;
    return (float)(int32_t)(s >> 8) * (1.0f / 8388608.0f) - 1.0f;
}

static void mode4_strike_synare(mode4_preamp_t *m, bool high_variant) {
    if (!m || !m->dsp) return;
    const mode4_synare_preset_t *p = &MODE4_SYNARE_PRESETS[m->synare_preset % MODE4_SYNARE_PRESET_COUNT];
    const float dir = high_variant ? 1.0f : -1.0f;
    const float tune  = dsp_clampf(p->tune   + dir * 0.11f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.030f, 0.0f, 1.0f);
    const float sweep = dsp_clampf(p->sweep  + dir * 0.06f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.040f, 0.0f, 1.0f);
    const float decay = dsp_clampf(p->decay  - dir * 0.07f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.035f, 0.0f, 1.0f);
    const float noise = dsp_clampf(p->noise  + dir * 0.04f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.025f, 0.0f, 1.0f);
    const float filt  = dsp_clampf(p->filter + dir * 0.10f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.045f, 0.0f, 1.0f);
    const float res   = dsp_clampf(p->res    + dir * 0.05f + mode4_rng_bipolar(&m->synare_hit_rng) * 0.030f, 0.0f, 1.0f);
    const float vel   = dsp_clampf(0.94f     + mode4_rng_bipolar(&m->synare_hit_rng) * 0.040f, 0.88f, 1.00f);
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

static void mode4_arm_fx_pickup(mode4_preamp_t *m) {
    float targets[4] = {
        m->echo_time_norm,
        dsp_clampf((m->echo_fb - 0.15f) / (0.92f - 0.15f), 0.0f, 1.0f),
        dsp_clampf(m->echo_wet / 1.40f, 0.0f, 1.0f),
        m->phaser_wet,
    };
    fader_pickup_arm_all(&m->fx_pickup, targets);
}

void mode4_init(mode4_preamp_t *m, sp1_dsp_rack_t *dsp) {
    if (!m) return;
    memset(m, 0, sizeof(*m));
    m->dsp = dsp;
    if (m->dsp) {
        sp1_dsp_rack_init(m->dsp);
    }
    emmc_stream_deck_init(&m->deck);

    dsp_crossover_4way_init(&m->xover,
                            SP1_SAMPLE_RATE,
                            DSP_XOVER_F0_SUB_BASS_HZ,
                            DSP_XOVER_F1_BASS_MID_HZ,
                            DSP_XOVER_F2_MID_TOP_HZ);

    for (uint8_t i = 0U; i < 4U; i++) {
        m->band_fader[i] = 0.72f;    /* 0 dB detent */
        m->band_gain_target[i] = mode4_fader_to_gain(m->band_fader[i]);
        m->band_gain_cur[i] = m->band_gain_target[i];
        m->band_send_cur[i] = 0.0f;
        m->band_send_latch[i] = false;
        m->band_send_active[i] = false;
        m->band_env[i] = 0.0f;
    }
    m->xover_idle_blocks = 48U;
    m->xover_bypass_state = 2U; /* Start bypassed at unity detent (0 dB, zero sends) */
    m->xover_bypass_pos = 0U;
    m->src_xfade = 0.0f;
    m->underrun_fade = 1.0f;

    m->siren_preset = 0U;
    m->siren_gate = false;
    m->siren_latched = false;
    m->fn_play_chord_active = false;
    m->fn_play_adjusted_echo = false;

    m->synare_preset = 0U; /* Dub Tom (FWD = high variant, RWD = low variant) */
    m->synare_hit_rng = 0x51A9E321UL;
    m->synare_fwd_flash = 0U;
    m->synare_rwd_flash = 0U;

    m->fx_page = false;
    m->fx_bypass = false;
    m->synth_to_echo = true;
    m->echo_time_idx = 6U; /* 330 ms */
    m->echo_time_norm = dsp_clampf((MODE4_ECHO_TIMES_SEC[6] - 0.04f) / 0.62f, 0.0f, 1.0f);
    m->echo_style = 0U;
    mode4_sync_echo_style(m);
    m->echo_fb = 0.50f;
    m->echo_wet = 1.12f;
    m->cur_ewet = 1.12f;
    m->phaser_enabled = false;
    m->phaser_wet = 0.62f;
    m->cur_pwet = 0.62f;

    fader_pickup_init(&m->fx_pickup, FADER_PICKUP_DEFAULT_THRESH);
    mode4_apply_echo_params(m);
    mode4_apply_siren_params(m);
    (void)mode4_reload_album(m);
}

bool mode4_reload_album(mode4_preamp_t *m) {
    if (!m) return false;
    return emmc_stream_deck_reload_album(&m->deck);
}

static void mode4_service_wheel_up(mode4_preamp_t *m) {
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
            mode4_set_playing(m, true);
        }
        m->xover_idle_blocks = 0U;
    }
}

bool mode4_service_io(mode4_preamp_t *m) {
    if (!m) return false;
    mode4_service_wheel_up(m);
    if (!m->deck.playing) return false;
    return emmc_stream_deck_service_io(&m->deck);
}

void mode4_select_song(mode4_preamp_t *m, uint32_t song_idx, bool auto_play) {
    if (!m) return;
    emmc_stream_deck_select_song(&m->deck, song_idx, auto_play);
    if (auto_play && emmc_album_is_valid(&m->deck.album)) {
        m->xover_idle_blocks = 0U;
    }
}

void mode4_set_playing(mode4_preamp_t *m, bool play) {
    if (!m) return;
    if (emmc_stream_deck_set_playing(&m->deck, play) && play) {
        m->xover_idle_blocks = 0U;
    }
}

bool mode4_is_disk_active(const mode4_preamp_t *m) {
    return (m != NULL) && emmc_stream_deck_is_active(&m->deck);
}

static void mode4_handle_fx_page(mode4_preamp_t *m,
                                 const button_ladder_events_t *ev,
                                 const float faders_norm[4],
                                 uint32_t now_ms) {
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
        m->echo_time_idx = (uint8_t)dsp_clampf(eff[0] * (float)(MODE4_ECHO_TIME_STEPS - 1U) + 0.5f,
                                               0.0f, (float)(MODE4_ECHO_TIME_STEPS - 1U));
        fx_dirty = true;
    }
    if (changed[1]) {
        m->echo_fb = 0.15f + eff[1] * (0.92f - 0.15f);
        fx_dirty = true;
    }
    if (changed[2]) { m->echo_wet = eff[2] * 1.40f; fx_dirty = true; }
    if (changed[3]) { m->phaser_wet = eff[3]; fx_dirty = true; }

    if ((ev->just_pressed_mask & SP1_BTN_T1) != 0U ||
        (ev->just_pressed_mask & SP1_BTN_FWD) != 0U) {
        m->echo_style = (uint8_t)((m->echo_style + 1U) % MODE4_ECHO_STYLE_COUNT);
        mode4_sync_echo_style(m);
        fx_dirty = true;
        m->param_overlay_kind = 5U;
        m->param_overlay_pct = m->echo_style;
        m->param_overlay_until_ms = now_ms + 700U;
    } else if ((ev->just_pressed_mask & SP1_BTN_RWD) != 0U) {
        m->echo_style = (uint8_t)((m->echo_style + MODE4_ECHO_STYLE_COUNT - 1U) % MODE4_ECHO_STYLE_COUNT);
        mode4_sync_echo_style(m);
        fx_dirty = true;
        m->param_overlay_kind = 5U;
        m->param_overlay_pct = m->echo_style;
        m->param_overlay_until_ms = now_ms + 700U;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T2) != 0U) {
        m->synth_to_echo = !m->synth_to_echo;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T3) != 0U) {
        m->phaser_enabled = !m->phaser_enabled;
        if (!m->phaser_enabled && m->dsp) {
            tpt_fx2_reset(&m->dsp->fx2);
        }
        hal_diag_log(m->phaser_enabled ? "M4 phs ON" : "M4 phs OFF");
        fx_dirty = true;
    }
    if ((ev->just_pressed_mask & SP1_BTN_T4) != 0U) {
        for (uint8_t i = 0U; i < 4U; i++) {
            m->band_send_latch[i] = false;
            m->band_send_active[i] = false;
        }
        if (m->dsp) {
            delay_varispeed_trigger_erase(&m->dsp->echo);
        }
    }
    if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U) {
        m->fx_bypass = !m->fx_bypass;
        fx_dirty = true;
    }
    if (fx_dirty) {
        mode4_apply_echo_params(m);
    }
}

void mode4_handle_controls(mode4_preamp_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4],
                           uint32_t now_ms) {
    if (!m || !ev || !faders_norm) return;

    uint32_t dt_ms = (m->last_update_ms == 0U) ? 4U : (uint32_t)(now_ms - m->last_update_ms);
    if (dt_ms > 50U) dt_ms = 50U;
    m->last_update_ms = now_ms;
    mode4_service_wheel_up(m);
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
        mode4_apply_echo_params(m);
        if (m->fx_page) {
            mode4_arm_fx_pickup(m);
        }
        return;
    }

    if (m->fx_page) {
        mode4_handle_fx_page(m, ev, faders_norm, now_ms);
        return;
    }

    /* 3. Direct 4-way isolator faders (F1=Sub+Bass, F2=Low-Mid, F3=Mid, F4=Tops) */
    for (uint8_t i = 0U; i < 4U; i++) {
        float nf = dsp_clampf(faders_norm[i], 0.0f, 1.0f);
        if (fabsf(nf - m->band_fader[i]) > 0.004f ||
            (nf == 0.0f && m->band_fader[i] != 0.0f) ||
            (nf == 1.0f && m->band_fader[i] != 1.0f)) {
            m->band_fader[i] = nf;
            m->band_gain_target[i] = mode4_fader_to_gain(nf);
        }
    }

    /* 4. •• Layer (unified 1:1 with Mode 2 Stem Deck):
     *    ••+T1 (tap)  = Cycle Siren preset (0..5)  | hold >= 350 ms = Battery Bar
     *    ••+T2 (tap)  = Cycle Synare 3 preset (0..4)
     *    ••+T3 (tap)  = Toggle 4-stage Stereo Analog Dub Phaser ON/OFF
     *    ••+T4 (tap)  = 220 ms Echo ERASE + clear latched sends
     *    ••+Vol+/-    = Echo Feedback +/- (silent, hold-repeat)
     *    ••+Play (tap)= Play / Pause local eMMC (auto-switches eMMC <-> USB-C)
     *    ••+Play+FWD/RWD = Step Echo Time +/- (12 steps, suppresses Play/Pause)
     *    ••+FWD/RWD (tap)  = Next / Prev local eMMC track
     *    ••+FWD/RWD (hold) = Smooth continuous Varispeed Tape Echo Warp
     */
    if ((ev->combo_tap_mask & SP1_BTN_T1) != 0U) {
        m->siren_preset = (uint8_t)((m->siren_preset + 1U) % MODE4_SIREN_PRESET_COUNT);
        mode4_apply_siren_params(m);
        m->param_overlay_kind = 3U;
        m->param_overlay_pct = (uint8_t)(((uint32_t)(m->siren_preset + 1U) * 100U) / MODE4_SIREN_PRESET_COUNT);
        m->param_overlay_until_ms = now_ms + 600U;
    }
    if ((ev->combo_mask & SP1_BTN_T2) != 0U) {
        m->synare_preset = (uint8_t)((m->synare_preset + 1U) % MODE4_SYNARE_PRESET_COUNT);
        m->param_overlay_kind = 4U;
        m->param_overlay_pct = m->synare_preset; /* 0..3 -> PLAY_1..4, 4 -> all off */
        m->param_overlay_until_ms = now_ms + 800U;
    }
    if ((ev->combo_mask & SP1_BTN_T3) != 0U) {
        m->phaser_enabled = !m->phaser_enabled;
        if (m->phaser_enabled) {
            m->fx_bypass = false;
        } else if (m->dsp) {
            tpt_fx2_reset(&m->dsp->fx2);
        }
        hal_diag_log(m->phaser_enabled ? "M4 phs ON" : "M4 phs OFF");
        mode4_apply_echo_params(m);
    }
    if ((ev->combo_mask & SP1_BTN_T4) != 0U) {
        for (uint8_t i = 0U; i < 4U; i++) {
            m->band_send_latch[i] = false;
            m->band_send_active[i] = false;
        }
        if (m->dsp) {
            delay_varispeed_trigger_erase(&m->dsp->echo);
        }
    }

    if (((ev->combo_mask | ev->combo_repeat_mask) & SP1_BTN_VOL_UP) != 0U) {
        m->echo_fb = dsp_clampf(m->echo_fb + 0.08f, 0.15f, 0.92f);
        mode4_apply_echo_params(m);
        m->param_overlay_kind = 2U;
        m->param_overlay_pct = (uint8_t)(((m->echo_fb - 0.15f) / (0.92f - 0.15f)) * 100.0f);
        m->param_overlay_until_ms = now_ms + 600U;
    }
    if (((ev->combo_mask | ev->combo_repeat_mask) & SP1_BTN_VOL_DOWN) != 0U) {
        m->echo_fb = dsp_clampf(m->echo_fb - 0.08f, 0.15f, 0.92f);
        mode4_apply_echo_params(m);
        m->param_overlay_kind = 2U;
        m->param_overlay_pct = (uint8_t)(((m->echo_fb - 0.15f) / (0.92f - 0.15f)) * 100.0f);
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
        if ((rocker_edge & SP1_BTN_FWD) != 0U && m->echo_time_idx + 1U < MODE4_ECHO_TIME_STEPS) {
            m->echo_time_idx++;
        }
        if ((rocker_edge & SP1_BTN_RWD) != 0U && m->echo_time_idx > 0U) {
            m->echo_time_idx--;
        }
        m->echo_time_norm = dsp_clampf((MODE4_ECHO_TIMES_SEC[m->echo_time_idx] - 0.04f) / 0.62f, 0.0f, 1.0f);
        mode4_apply_echo_params(m);
        m->echo_overlay_until_ms = now_ms + 600U;
        m->param_overlay_kind = 1U;
        m->param_overlay_pct = (uint8_t)(((uint32_t)(m->echo_time_idx + 1U) * 100U) / MODE4_ECHO_TIME_STEPS);
        m->param_overlay_until_ms = now_ms + 600U;
    } else if ((ev->pressed_mask & SP1_BTN_PLAY) == 0U) {
        if ((ev->combo_double_tap_mask & SP1_BTN_RWD) != 0U && m->dsp) {
            /* Wheel-Up & Come Again: immediate on 2nd press (playing or paused, eMMC or USB-C) */
            m->rwd_tap_pending = false;
            m->echo_warp_active = false;
            m->echo_warp_dir = 0;
            m->echo_warp_offset = 0.0f;
            bool is_emmc = emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U &&
                           (m->deck.playing || !hal_usbd_uac1_is_streaming());
            if (is_emmc && m->deck.playing) {
                m->deck.playing = false;
                __DSB();
            }
            wheel_up_trigger(&m->dsp->wheel_up, is_emmc);
            m->xover_idle_blocks = 0U;
        } else if ((ev->combo_tap_mask & SP1_BTN_FWD) != 0U && m->deck.album.num_songs > 0U) {
            m->rwd_tap_pending = false;
            mode4_select_song(m, (m->deck.song_idx + 1U) % m->deck.album.num_songs, m->deck.playing);
        } else if ((ev->combo_tap_mask & SP1_BTN_RWD) != 0U) {
            /* Defer CDJ Restart/Prev until BTN_DOUBLE_TAP_MS passes so tap 1 never disrupts Wheel-Up */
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
        /* Classic CDJ rule on eMMC only (no-op on USB-C audio stream) */
        bool usb_only = !m->deck.playing && hal_usbd_uac1_is_streaming();
        if (!usb_only && emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U) {
            if (emmc_stream_deck_elapsed_frames(&m->deck) > (3U * (uint32_t)SP1_SAMPLE_RATE)) {
                mode4_select_song(m, m->deck.song_idx, m->deck.playing);
            } else {
                uint32_t prev = (m->deck.song_idx == 0U) ? (m->deck.album.num_songs - 1U) : (m->deck.song_idx - 1U);
                mode4_select_song(m, prev, m->deck.playing);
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
        mode4_apply_echo_params(m);
    } else if (m->echo_warp_dir < 0) {
        m->echo_warp_offset = dsp_minf(0.85f, m->echo_warp_offset + 0.006f);
        mode4_apply_echo_params(m);
    } else if (fabsf(m->echo_warp_offset) > 1e-4f) {
        if (m->echo_warp_offset > 0.0f) {
            m->echo_warp_offset = dsp_maxf(0.0f, m->echo_warp_offset - 0.007f);
        } else {
            m->echo_warp_offset = dsp_minf(0.0f, m->echo_warp_offset + 0.007f);
        }
        mode4_apply_echo_params(m);
    }

    if (m->fn_play_chord_active &&
        (((ev->just_released_mask & SP1_BTN_PLAY) != 0U) ||
         ((ev->pressed_mask & SP1_BTN_PLAY) == 0U))) {
        if (!m->fn_play_adjusted_echo) {
            if (m->dsp && wheel_up_is_muting_dry(&m->dsp->wheel_up)) {
                bool was_emmc = m->dsp->wheel_up.is_emmc_target;
                wheel_up_cancel(&m->dsp->wheel_up);
                if (was_emmc && emmc_album_is_valid(&m->deck.album)) {
                    mode4_set_playing(m, true);
                }
                m->xover_idle_blocks = 0U;
            } else if (emmc_album_is_valid(&m->deck.album)) {
                mode4_set_playing(m, !m->deck.playing);
            }
        }
        m->fn_play_chord_active = false;
        m->fn_play_adjusted_echo = false;
    }

    /* 5. Bare 1-Click Performance Surface:
     *    T1..T4 = Pre-fader Band Echo sends (hold = throw, double-tap = latch) */
    for (uint8_t i = 0U; i < 4U; i++) {
        uint32_t bit = (1UL << i);
        if ((ev->double_tap_mask & bit) != 0U) {
            m->band_send_latch[i] = !m->band_send_latch[i];
        }
        bool held = (ev->active_mask & bit) != 0U;
        m->band_send_active[i] = m->band_send_latch[i] || held;
    }

    /* Play alone: 1-click NJD SE-1 Dub Siren (hold = momentary gate, double-tap = latch) */
    if ((ev->double_tap_mask & SP1_BTN_PLAY) != 0U && m->dsp) {
        m->siren_latched = !m->siren_latched;
        m->siren_gate = m->siren_latched;
        mode4_apply_siren_params(m);
        synth_njd_siren_set_gate(&m->dsp->siren, m->siren_latched);
    } else if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U && m->dsp) {
        m->siren_latched = false;
        m->siren_gate = true;
        mode4_apply_siren_params(m);
        synth_njd_siren_set_gate(&m->dsp->siren, true);
    }
    if ((ev->just_released_mask & SP1_BTN_PLAY) != 0U && m->siren_gate && !m->siren_latched && m->dsp) {
        m->siren_gate = false;
        synth_njd_siren_set_gate(&m->dsp->siren, false);
    }

    /* FWD / RWD alone: instant 1-click Synare 3 High / Low strike */
    if ((ev->just_pressed_mask & SP1_BTN_FWD) != 0U) {
        mode4_strike_synare(m, true);
        m->synare_fwd_flash = 255U;
    }
    if ((ev->just_pressed_mask & SP1_BTN_RWD) != 0U) {
        mode4_strike_synare(m, false);
        m->synare_rwd_flash = 255U;
    }
}

/* Shared mode scratch union (saves SRAM across mutually exclusive modes) */
#define s_m4_in_l       (g_sp1_mode_scratch.m4.in_l)
#define s_m4_in_r       (g_sp1_mode_scratch.m4.in_r)
#define s_m4_sir_dry    (g_sp1_mode_scratch.m4.sir_dry)
#define s_m4_syn_dry    (g_sp1_mode_scratch.m4.syn_dry)
#define s_m4_echo_in_l  (g_sp1_mode_scratch.m4.echo_in_l)
#define s_m4_echo_in_r  (g_sp1_mode_scratch.m4.echo_in_r)
#define s_m4_echo_out_l (g_sp1_mode_scratch.m4.echo_out_l)
#define s_m4_echo_out_r (g_sp1_mode_scratch.m4.echo_out_r)
#define s_m4_dry_buf_l  (g_sp1_mode_scratch.m4.dry_buf_l)
#define s_m4_dry_buf_r  (g_sp1_mode_scratch.m4.dry_buf_r)
#define s_m4_sub        (g_sp1_mode_scratch.m4.sub)
#define s_m4_bass       (g_sp1_mode_scratch.m4.bass)
#define s_m4_mid_l      (g_sp1_mode_scratch.m4.mid_l)
#define s_m4_mid_r      (g_sp1_mode_scratch.m4.mid_r)
#define s_m4_top_l      (g_sp1_mode_scratch.m4.top_l)
#define s_m4_top_r      (g_sp1_mode_scratch.m4.top_r)

bool mode4_is_silent(const mode4_preamp_t *m) {
    if (!m || !m->dsp) return true;
    if (wheel_up_is_active(&m->dsp->wheel_up)) return false;
    if (emmc_stream_deck_is_active(&m->deck)) return false;
    if (hal_usbd_uac1_is_fading()) return false;
    if (m->xover_idle_blocks < 48U) return false;
    if (m->dsp->siren.gate || !m->dsp->siren.asleep) return false;
    if (!m->dsp->synare.asleep) return false;
    if (!m->dsp->echo.asleep) return false;
    const bool phs_on = !m->fx_bypass && m->phaser_enabled && (m->phaser_wet > 0.005f);
    if (phs_on && !tpt_fx2_is_asleep(&m->dsp->fx2)) return false;
    for (uint8_t b = 0U; b < 4U; b++) {
        if (m->band_env[b] > 0.0f) return false;
    }
    return true;
}

static __attribute__((noinline)) void mode4_zero_fbuf(float *buf, size_t n) {
    dsp_zero_words(buf, n * sizeof(float));
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_read_input_chunk(mode4_preamp_t *m,
                                                             float *in_l,
                                                             float *in_r,
                                                             size_t n,
                                                             bool *out_xover_run) {
    const bool disk_on = emmc_stream_deck_is_active(&m->deck);
    if (disk_on) {
        if (hal_usbd_uac1_is_fading()) {
            hal_usbd_uac1_discard(n);
        }
        bool starved = emmc_stream_deck_read_unity(&m->deck, in_l, in_r, n);
        float ufade = m->underrun_fade;
        float xf = m->src_xfade;
        const float ufade_tgt = starved ? 0.0f : 1.0f;
        if (ufade != ufade_tgt || xf < 1.0f) {
            for (size_t i = 0U; i < n; i++) {
                if (starved) {
                    ufade -= 0.02f;
                    if (ufade < 0.0f) ufade = 0.0f;
                } else if (ufade < 1.0f) {
                    ufade += 0.02f;
                    if (ufade > 1.0f) ufade = 1.0f;
                }
                if (xf < 1.0f) {
                    xf += (1.0f / 240.0f); /* ~5 ms @ 48 kHz */
                    if (xf > 1.0f) xf = 1.0f;
                }
                const float g = ufade * xf;
                in_l[i] *= g;
                in_r[i] *= g;
            }
            m->underrun_fade = ufade;
            m->src_xfade = xf;
        }
        m->xover_idle_blocks = 0U;
        *out_xover_run = true;
        return;
    }

    m->underrun_fade = 1.0f;
    const bool uac_on = hal_usbd_uac1_is_fading();
    bool xover_run = true;
    if (uac_on) {
        (void)hal_usbd_uac1_read_resampled(in_l, in_r, n);
        float xf = m->src_xfade;
        if (xf > 0.0f) {
            for (size_t i = 0U; i < n; i++) {
                xf -= (1.0f / 240.0f);
                if (xf < 0.0f) xf = 0.0f;
                const float g = 1.0f - xf;
                in_l[i] *= g;
                in_r[i] *= g;
            }
            m->src_xfade = xf;
        }
        float usb_peak = 0.0f;
        for (size_t i = 0U; i < n; i += 4U) {
            float al = fabsf(in_l[i]);
            float ar = fabsf(in_r[i]);
            if (al > usb_peak) usb_peak = al;
            if (ar > usb_peak) usb_peak = ar;
        }
        if (usb_peak > 1e-6f) {
            m->xover_idle_blocks = 0U;
        } else if (m->xover_idle_blocks < 48U) {
            m->xover_idle_blocks++;
            if (m->xover_idle_blocks >= 48U) {
                dsp_crossover_4way_reset(&m->xover);
                xover_run = false;
            }
        } else {
            xover_run = false;
        }
    } else {
        m->src_xfade = 0.0f;
        if (m->xover_idle_blocks < 48U) {
            m->xover_idle_blocks++;
            if (m->xover_idle_blocks >= 48U) {
                dsp_crossover_4way_reset(&m->xover);
                xover_run = false;
            } else {
                mode4_zero_fbuf(in_l, n);
                mode4_zero_fbuf(in_r, n);
            }
        } else {
            xover_run = false;
        }
    }
    *out_xover_run = xover_run;
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_mix_dry_bands(mode4_preamp_t *m,
                                                          const float target_gain[4],
                                                          float *dry_buf_l,
                                                          float *dry_buf_r,
                                                          size_t n) {
    float g0 = m->band_gain_cur[0];
    float g1 = m->band_gain_cur[1];
    float g2 = m->band_gain_cur[2];
    float g3 = m->band_gain_cur[3];

    const float tg0 = target_gain[0];
    const float tg1 = target_gain[1];
    const float tg2 = target_gain[2];
    const float tg3 = target_gain[3];

    const bool steady_gains =
        (fabsf(g0 - tg0) < 1e-6f) &&
        (fabsf(g1 - tg1) < 1e-6f) &&
        (fabsf(g2 - tg2) < 1e-6f) &&
        (fabsf(g3 - tg3) < 1e-6f);

    if (steady_gains) {
        g0 = tg0; g1 = tg1; g2 = tg2; g3 = tg3;
        for (size_t i = 0U; i < n; i++) {
            const float low = s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
            dry_buf_l[i] = low + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
            dry_buf_r[i] = low + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
        }
    } else {
        /* ~2 ms isolator fader smoothing @ 48 kHz */
        const float gain_alpha = 0.010f;
        for (size_t i = 0U; i < n; i++) {
            g0 += gain_alpha * (tg0 - g0);
            g1 += gain_alpha * (tg1 - g1);
            g2 += gain_alpha * (tg2 - g2);
            g3 += gain_alpha * (tg3 - g3);
            const float low = s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
            dry_buf_l[i] = low + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
            dry_buf_r[i] = low + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
        }
    }

    if (g0 < 1e-6f && tg0 == 0.0f) g0 = 0.0f;
    if (g1 < 1e-6f && tg1 == 0.0f) g1 = 0.0f;
    if (g2 < 1e-6f && tg2 == 0.0f) g2 = 0.0f;
    if (g3 < 1e-6f && tg3 == 0.0f) g3 = 0.0f;
    m->band_gain_cur[0] = g0;
    m->band_gain_cur[1] = g1;
    m->band_gain_cur[2] = g2;
    m->band_gain_cur[3] = g3;

    /* Subsampled LED meter peak scan (1 in 8 samples, decimated 1 in 4 blocks -> 6 kHz meter) */
    if ((m->meter_decim++ & 3U) == 0U) {
        float p0 = 0.0f, p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;
        for (size_t i = 0U; i < n; i += 8U) {
            const float a0 = fabsf(s_m4_sub[i]);
            const float a1 = fabsf(s_m4_bass[i]);
            const float a2l = fabsf(s_m4_mid_l[i]), a2r = fabsf(s_m4_mid_r[i]);
            const float a2 = (a2l > a2r) ? a2l : a2r;
            const float a3l = fabsf(s_m4_top_l[i]), a3r = fabsf(s_m4_top_r[i]);
            const float a3 = (a3l > a3r) ? a3l : a3r;
            if (a0 > p0) p0 = a0;
            if (a1 > p1) p1 = a1;
            if (a2 > p2) p2 = a2;
            if (a3 > p3) p3 = a3;
        }
        m->band_env[0] = m->band_env[0] * 0.60f + (p0 * g0) * 0.40f;
        m->band_env[1] = m->band_env[1] * 0.60f + (p1 * g1) * 0.40f;
        m->band_env[2] = m->band_env[2] * 0.60f + (p2 * g2) * 0.40f;
        m->band_env[3] = m->band_env[3] * 0.60f + (p3 * g3) * 0.40f;
    }
}

static __attribute__((noinline)) void mode4_update_band_env_8to1(mode4_preamp_t *m,
                                                                 float g0, float g1, float g2, float g3,
                                                                 size_t n) {
    if ((m->meter_decim++ & 3U) == 0U) {
        float p0 = 0.0f, p1 = 0.0f, p2 = 0.0f, p3 = 0.0f;
        for (size_t i = 0U; i < n; i += 8U) {
            const float a0 = fabsf(s_m4_sub[i]);
            const float a1 = fabsf(s_m4_bass[i]);
            const float a2l = fabsf(s_m4_mid_l[i]), a2r = fabsf(s_m4_mid_r[i]);
            const float a2 = (a2l > a2r) ? a2l : a2r;
            const float a3l = fabsf(s_m4_top_l[i]), a3r = fabsf(s_m4_top_r[i]);
            const float a3 = (a3l > a3r) ? a3l : a3r;
            if (a0 > p0) p0 = a0;
            if (a1 > p1) p1 = a1;
            if (a2 > p2) p2 = a2;
            if (a3 > p3) p3 = a3;
        }
        m->band_env[0] = m->band_env[0] * 0.60f + (p0 * g0) * 0.40f;
        m->band_env[1] = m->band_env[1] * 0.60f + (p1 * g1) * 0.40f;
        m->band_env[2] = m->band_env[2] * 0.60f + (p2 * g2) * 0.40f;
        m->band_env[3] = m->band_env[3] * 0.60f + (p3 * g3) * 0.40f;
    }
}

/* Single-pass fused dry-band + pre-fader echo-send mixer (reads all 6 band buffers ONCE) */
static float mode4_block_alpha(float alpha, size_t n) {
    float p = 1.0f;
    float b = 1.0f - alpha;
    size_t k = n;
    while (k != 0U) {
        if ((k & 1U) != 0U) p *= b;
        b *= b;
        k >>= 1;
    }
    return 1.0f - p;
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_mix_bands_and_echo_ramp(mode4_preamp_t *m,
                                                                    const float target_gain[4],
                                                                    const float target_send[4],
                                                                    const float *sir_dry,
                                                                    const float *syn_dry,
                                                                    float *dry_buf_l,
                                                                    float *dry_buf_r,
                                                                    float *echo_in_l,
                                                                    float *echo_in_r,
                                                                    size_t n) {
    if (n == 0U) return;
    float g0 = m->band_gain_cur[0], g1 = m->band_gain_cur[1];
    float g2 = m->band_gain_cur[2], g3 = m->band_gain_cur[3];
    float s0 = m->band_send_cur[0], s1 = m->band_send_cur[1];
    float s2 = m->band_send_cur[2], s3 = m->band_send_cur[3];
    const float tg0 = target_gain[0], tg1 = target_gain[1];
    const float tg2 = target_gain[2], tg3 = target_gain[3];
    const float ts0 = target_send[0], ts1 = target_send[1];
    const float ts2 = target_send[2], ts3 = target_send[3];
    const float ba_g = mode4_block_alpha(0.010f, n);
    const float ba_s = mode4_block_alpha(0.0042f, n);
    const float inv_n = 1.0f / (float)n;

    float g0_end = g0 + ba_g * (tg0 - g0);
    float g1_end = g1 + ba_g * (tg1 - g1);
    float g2_end = g2 + ba_g * (tg2 - g2);
    float g3_end = g3 + ba_g * (tg3 - g3);
    float s0_end = s0 + ba_s * (ts0 - s0);
    float s1_end = s1 + ba_s * (ts1 - s1);
    float s2_end = s2 + ba_s * (ts2 - s2);
    float s3_end = s3 + ba_s * (ts3 - s3);

    const float dg0 = (g0_end - g0) * inv_n, dg1 = (g1_end - g1) * inv_n;
    const float dg2 = (g2_end - g2) * inv_n, dg3 = (g3_end - g3) * inv_n;
    float e0 = s0 * 1.45f, e1 = s1 * 1.45f, e2 = s2 * 1.45f, e3 = s3 * 1.45f;
    const float de0 = (s0_end - s0) * (1.45f * inv_n);
    const float de1 = (s1_end - s1) * (1.45f * inv_n);
    const float de2 = (s2_end - s2) * (1.45f * inv_n);
    const float de3 = (s3_end - s3) * (1.45f * inv_n);

    if (sir_dry && syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * g0 + bass * g1;
            dry_buf_l[i] = low_d + ml * g2 + tl * g3;
            dry_buf_r[i] = low_d + mr * g2 + tr * g3;
            const float se = (sir_dry[i] + syn_dry[i]) * SP1_SYNTH_ECHO_M1;
            const float low_s = se + sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
            g0 += dg0; g1 += dg1; g2 += dg2; g3 += dg3;
            e0 += de0; e1 += de1; e2 += de2; e3 += de3;
        }
    } else if (sir_dry || syn_dry) {
        const float *se_src = sir_dry ? sir_dry : syn_dry;
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * g0 + bass * g1;
            dry_buf_l[i] = low_d + ml * g2 + tl * g3;
            dry_buf_r[i] = low_d + mr * g2 + tr * g3;
            const float se = se_src[i] * SP1_SYNTH_ECHO_M1;
            const float low_s = se + sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
            g0 += dg0; g1 += dg1; g2 += dg2; g3 += dg3;
            e0 += de0; e1 += de1; e2 += de2; e3 += de3;
        }
    } else {
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * g0 + bass * g1;
            dry_buf_l[i] = low_d + ml * g2 + tl * g3;
            dry_buf_r[i] = low_d + mr * g2 + tr * g3;
            const float low_s = sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
            g0 += dg0; g1 += dg1; g2 += dg2; g3 += dg3;
            e0 += de0; e1 += de1; e2 += de2; e3 += de3;
        }
    }

    if (fabsf(g0_end - tg0) < 1e-4f) g0_end = tg0;
    if (fabsf(g1_end - tg1) < 1e-4f) g1_end = tg1;
    if (fabsf(g2_end - tg2) < 1e-4f) g2_end = tg2;
    if (fabsf(g3_end - tg3) < 1e-4f) g3_end = tg3;
    if (fabsf(s0_end - ts0) < 1e-4f) s0_end = ts0;
    if (fabsf(s1_end - ts1) < 1e-4f) s1_end = ts1;
    if (fabsf(s2_end - ts2) < 1e-4f) s2_end = ts2;
    if (fabsf(s3_end - ts3) < 1e-4f) s3_end = ts3;
    m->band_gain_cur[0] = g0_end; m->band_gain_cur[1] = g1_end;
    m->band_gain_cur[2] = g2_end; m->band_gain_cur[3] = g3_end;
    m->band_send_cur[0] = s0_end; m->band_send_cur[1] = s1_end;
    m->band_send_cur[2] = s2_end; m->band_send_cur[3] = s3_end;
    mode4_update_band_env_8to1(m, g0_end, g1_end, g2_end, g3_end, n);
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_mix_bands_and_echo(mode4_preamp_t *m,
                                                               const float target_gain[4],
                                                               const float target_send[4],
                                                               const float *sir_dry,
                                                               const float *syn_dry,
                                                               float *dry_buf_l,
                                                               float *dry_buf_r,
                                                               float *echo_in_l,
                                                               float *echo_in_r,
                                                               size_t n) {
    const float tg0 = target_gain[0], tg1 = target_gain[1];
    const float tg2 = target_gain[2], tg3 = target_gain[3];
    const float ts0 = target_send[0], ts1 = target_send[1];
    const float ts2 = target_send[2], ts3 = target_send[3];
    const bool steady_g =
        (fabsf(m->band_gain_cur[0] - tg0) < 1e-4f) &&
        (fabsf(m->band_gain_cur[1] - tg1) < 1e-4f) &&
        (fabsf(m->band_gain_cur[2] - tg2) < 1e-4f) &&
        (fabsf(m->band_gain_cur[3] - tg3) < 1e-4f);
    const bool steady_s =
        (fabsf(m->band_send_cur[0] - ts0) < 1e-4f) &&
        (fabsf(m->band_send_cur[1] - ts1) < 1e-4f) &&
        (fabsf(m->band_send_cur[2] - ts2) < 1e-4f) &&
        (fabsf(m->band_send_cur[3] - ts3) < 1e-4f);

    if (!steady_g || !steady_s) {
        mode4_mix_bands_and_echo_ramp(m, target_gain, target_send, sir_dry, syn_dry,
                                      dry_buf_l, dry_buf_r, echo_in_l, echo_in_r, n);
        return;
    }

    m->band_gain_cur[0] = tg0; m->band_gain_cur[1] = tg1;
    m->band_gain_cur[2] = tg2; m->band_gain_cur[3] = tg3;
    m->band_send_cur[0] = ts0; m->band_send_cur[1] = ts1;
    m->band_send_cur[2] = ts2; m->band_send_cur[3] = ts3;
    const float e0 = 1.45f * ts0, e1 = 1.45f * ts1;
    const float e2 = 1.45f * ts2, e3 = 1.45f * ts3;
    const bool has_se = (sir_dry != NULL) || (syn_dry != NULL);

    if (!has_se) {
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * tg0 + bass * tg1;
            dry_buf_l[i] = low_d + ml * tg2 + tl * tg3;
            dry_buf_r[i] = low_d + mr * tg2 + tr * tg3;
            const float low_s = sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
        }
    } else if (sir_dry && syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * tg0 + bass * tg1;
            dry_buf_l[i] = low_d + ml * tg2 + tl * tg3;
            dry_buf_r[i] = low_d + mr * tg2 + tr * tg3;
            const float se = (sir_dry[i] + syn_dry[i]) * SP1_SYNTH_ECHO_M1;
            const float low_s = se + sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
        }
    } else {
        const float *se_src = sir_dry ? sir_dry : syn_dry;
        for (size_t i = 0U; i < n; i++) {
            const float sub = s_m4_sub[i], bass = s_m4_bass[i];
            const float ml = s_m4_mid_l[i], mr = s_m4_mid_r[i];
            const float tl = s_m4_top_l[i], tr = s_m4_top_r[i];
            const float low_d = sub * tg0 + bass * tg1;
            dry_buf_l[i] = low_d + ml * tg2 + tl * tg3;
            dry_buf_r[i] = low_d + mr * tg2 + tr * tg3;
            const float se = se_src[i] * SP1_SYNTH_ECHO_M1;
            const float low_s = se + sub * e0 + bass * e1;
            echo_in_l[i] = low_s + ml * e2 + tl * e3;
            echo_in_r[i] = low_s + mr * e2 + tr * e3;
        }
    }
    mode4_update_band_env_8to1(m, tg0, tg1, tg2, tg3, n);
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_mix_echo_send(mode4_preamp_t *m,
                                                          const float target_send[4],
                                                          bool any_band_send,
                                                          const float *sir_dry,
                                                          const float *syn_dry,
                                                          float *echo_in_l,
                                                          float *echo_in_r,
                                                          size_t n) {
    if (!any_band_send) {
        /* Synth-only seed into echo_in_l/r (DS-20 unified synth echo send) */
        if (sir_dry && syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = (sir_dry[i] + syn_dry[i]) * SP1_SYNTH_ECHO_M1;
                echo_in_l[i] = se;
                echo_in_r[i] = se;
            }
        } else if (sir_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = sir_dry[i] * SP1_SYNTH_ECHO_M1;
                echo_in_l[i] = se;
                echo_in_r[i] = se;
            }
        } else if (syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = syn_dry[i] * SP1_SYNTH_ECHO_M1;
                echo_in_l[i] = se;
                echo_in_r[i] = se;
            }
        } else {
            mode4_zero_fbuf(echo_in_l, n);
            mode4_zero_fbuf(echo_in_r, n);
        }
        return;
    }

    float s0 = m->band_send_cur[0];
    float s1 = m->band_send_cur[1];
    float s2 = m->band_send_cur[2];
    float s3 = m->band_send_cur[3];
    const float ts0 = target_send[0];
    const float ts1 = target_send[1];
    const float ts2 = target_send[2];
    const float ts3 = target_send[3];

    if (fabsf(s0 - ts0) < 1e-5f && fabsf(s1 - ts1) < 1e-5f &&
        fabsf(s2 - ts2) < 1e-5f && fabsf(s3 - ts3) < 1e-5f) {
        m->band_send_cur[0] = ts0;
        m->band_send_cur[1] = ts1;
        m->band_send_cur[2] = ts2;
        m->band_send_cur[3] = ts3;
        const uint8_t bmask = (uint8_t)((ts0 > 0.0f ? 1U : 0U) |
                                        (ts1 > 0.0f ? 2U : 0U) |
                                        (ts2 > 0.0f ? 4U : 0U) |
                                        (ts3 > 0.0f ? 8U : 0U));
        /* Fast single-band / synth-only paths when fewer than all 4 bands are sent */
        if (bmask != 0x0FU && !(sir_dry || syn_dry)) {
            if (bmask == 1U) {
                const float g0 = 1.45f * ts0;
                for (size_t i = 0U; i < n; i++) { const float v = s_m4_sub[i] * g0; echo_in_l[i] = v; echo_in_r[i] = v; }
                return;
            }
            if (bmask == 2U) {
                const float g1 = 1.45f * ts1;
                for (size_t i = 0U; i < n; i++) { const float v = s_m4_bass[i] * g1; echo_in_l[i] = v; echo_in_r[i] = v; }
                return;
            }
            if (bmask == 4U) {
                const float g2 = 1.45f * ts2;
                for (size_t i = 0U; i < n; i++) { echo_in_l[i] = s_m4_mid_l[i] * g2; echo_in_r[i] = s_m4_mid_r[i] * g2; }
                return;
            }
            if (bmask == 8U) {
                const float g3 = 1.45f * ts3;
                for (size_t i = 0U; i < n; i++) { echo_in_l[i] = s_m4_top_l[i] * g3; echo_in_r[i] = s_m4_top_r[i] * g3; }
                return;
            }
        }
        const float g0 = 1.45f * ts0;
        const float g1 = 1.45f * ts1;
        const float g2 = 1.45f * ts2;
        const float g3 = 1.45f * ts3;
        if (sir_dry && syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = (sir_dry[i] + syn_dry[i]) * SP1_SYNTH_ECHO_M1;
                const float low_s = se + s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
                echo_in_l[i] = low_s + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
                echo_in_r[i] = low_s + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
            }
        } else if (sir_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = sir_dry[i] * SP1_SYNTH_ECHO_M1;
                const float low_s = se + s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
                echo_in_l[i] = low_s + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
                echo_in_r[i] = low_s + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
            }
        } else if (syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float se = syn_dry[i] * SP1_SYNTH_ECHO_M1;
                const float low_s = se + s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
                echo_in_l[i] = low_s + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
                echo_in_r[i] = low_s + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                const float low_s = s_m4_sub[i] * g0 + s_m4_bass[i] * g1;
                echo_in_l[i] = low_s + s_m4_mid_l[i] * g2 + s_m4_top_l[i] * g3;
                echo_in_r[i] = low_s + s_m4_mid_r[i] * g2 + s_m4_top_r[i] * g3;
            }
        }
        return;
    }

    /* Ramping path: rare 2 ms transition — compact code to stay inside 2 KB I-Cache */
    const float send_alpha = 0.0042f;
    for (size_t i = 0U; i < n; i++) {
        s0 += send_alpha * (ts0 - s0);
        s1 += send_alpha * (ts1 - s1);
        s2 += send_alpha * (ts2 - s2);
        s3 += send_alpha * (ts3 - s3);
        const float se = ((sir_dry ? sir_dry[i] : 0.0f) + (syn_dry ? syn_dry[i] : 0.0f)) * SP1_SYNTH_ECHO_M1;
        const float low_s = s_m4_sub[i] * s0 + s_m4_bass[i] * s1;
        echo_in_l[i] = se + 1.45f * (low_s + s_m4_mid_l[i] * s2 + s_m4_top_l[i] * s3);
        echo_in_r[i] = se + 1.45f * (low_s + s_m4_mid_r[i] * s2 + s_m4_top_r[i] * s3);
    }

    if (s0 < 1e-6f && ts0 == 0.0f) s0 = 0.0f;
    if (s1 < 1e-6f && ts1 == 0.0f) s1 = 0.0f;
    if (s2 < 1e-6f && ts2 == 0.0f) s2 = 0.0f;
    if (s3 < 1e-6f && ts3 == 0.0f) s3 = 0.0f;
    m->band_send_cur[0] = s0;
    m->band_send_cur[1] = s1;
    m->band_send_cur[2] = s2;
    m->band_send_cur[3] = s3;
}

static __attribute__((noinline)) void mode4_tap_synth_pcm(const float *sir_dry,
                                                          const float *syn_dry,
                                                          size_t n) {
    float tmp[MODE4_BLOCK_SCRATCH];
    if (sir_dry && syn_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY + syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
    } else if (sir_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY;
    } else if (syn_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] = syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
    } else {
        mode4_zero_fbuf(tmp, n);
    }
    hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_SYNTH, tmp, NULL, n);
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_sum_master_fallback(mode4_preamp_t *m,
                                                                const float *dry_l,
                                                                const float *dry_r,
                                                                const float *sir_dry,
                                                                const float *syn_dry,
                                                                const float *echo_l,
                                                                const float *echo_r,
                                                                float ewet,
                                                                float pwet,
                                                                bool phs_active,
                                                                float *out_l,
                                                                float *out_r,
                                                                size_t n) {
    /* Single-pass pre-phaser fast path using in-place fused phaser+blend+limit */
    if (phs_active && m->dsp && dry_l && dry_r && echo_l && echo_r) {
        if (echo_l == echo_r) {
            if (sir_dry && syn_dry) {
                for (size_t i = 0U; i < n; i++) {
                    const float se = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY +
                                     syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY +
                                     echo_l[i] * ewet;
                    out_l[i] = dry_l[i] + se;
                    out_r[i] = dry_r[i] + se;
                }
            } else if (sir_dry) {
                for (size_t i = 0U; i < n; i++) {
                    const float se = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY + echo_l[i] * ewet;
                    out_l[i] = dry_l[i] + se;
                    out_r[i] = dry_r[i] + se;
                }
            } else if (syn_dry) {
                for (size_t i = 0U; i < n; i++) {
                    const float se = syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY + echo_l[i] * ewet;
                    out_l[i] = dry_l[i] + se;
                    out_r[i] = dry_r[i] + se;
                }
            } else {
                for (size_t i = 0U; i < n; i++) {
                    const float e = echo_l[i] * ewet;
                    out_l[i] = dry_l[i] + e;
                    out_r[i] = dry_r[i] + e;
                }
            }
        } else if (sir_dry && syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY + syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
                out_l[i] = dry_l[i] + s + echo_l[i] * ewet;
                out_r[i] = dry_r[i] + s + echo_r[i] * ewet;
            }
        } else if (sir_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY;
                out_l[i] = dry_l[i] + s + echo_l[i] * ewet;
                out_r[i] = dry_r[i] + s + echo_r[i] * ewet;
            }
        } else if (syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
                out_l[i] = dry_l[i] + s + echo_l[i] * ewet;
                out_r[i] = dry_r[i] + s + echo_r[i] * ewet;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                out_l[i] = dry_l[i] + echo_l[i] * ewet;
                out_r[i] = dry_r[i] + echo_r[i] * ewet;
            }
        }
        tpt_fx2_process_blend_limit(&m->dsp->fx2, out_l, out_r, &m->cur_pwet, pwet, n);
        return;
    }

    if (dry_l && dry_r) {
        memcpy(out_l, dry_l, n * sizeof(float));
        memcpy(out_r, dry_r, n * sizeof(float));
    } else {
        mode4_zero_fbuf(out_l, n);
        mode4_zero_fbuf(out_r, n);
    }

    if (sir_dry && syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY + syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
            out_l[i] += s;
            out_r[i] += s;
        }
    } else if (sir_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY;
            out_l[i] += s;
            out_r[i] += s;
        }
    } else if (syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
            out_l[i] += s;
            out_r[i] += s;
        }
    }

    if (echo_l && echo_r) {
        for (size_t i = 0U; i < n; i++) {
            out_l[i] += echo_l[i] * ewet;
            out_r[i] += echo_r[i] * ewet;
        }
    }

    if (phs_active && m->dsp) {
        tpt_fx2_process_blend_limit(&m->dsp->fx2, out_l, out_r, &m->cur_pwet, pwet, n);
    } else {
        m->cur_pwet = pwet;
        for (size_t i = 0U; i < n; i++) {
            out_l[i] = dsp_master_limit(out_l[i]);
            out_r[i] = dsp_master_limit(out_r[i]);
        }
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_sum_master(mode4_preamp_t *m,
                                                       const float *dry_l,
                                                       const float *dry_r,
                                                       const float *sir_dry,
                                                       const float *syn_dry,
                                                       const float *echo_l,
                                                       const float *echo_r,
                                                       float ewet,
                                                       float pwet,
                                                       bool phs_active,
                                                       float *out_l,
                                                       float *out_r,
                                                       size_t n) {
    /* Single-pass hot fast path for Mode 1 (input + optional Siren/Synare + Echo, Phaser off) */
    if (!phs_active && dry_l && dry_r && echo_l && echo_r) {
        m->cur_pwet = pwet;
        if (sir_dry && syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY + syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
                out_l[i] = dsp_master_limit(dry_l[i] + s + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(dry_r[i] + s + echo_r[i] * ewet);
            }
        } else if (sir_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = sir_dry[i] * SP1_SYNTH_SIREN_DRY_PLAY;
                out_l[i] = dsp_master_limit(dry_l[i] + s + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(dry_r[i] + s + echo_r[i] * ewet);
            }
        } else if (syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = syn_dry[i] * SP1_SYNTH_SYNARE_DRY_PLAY;
                out_l[i] = dsp_master_limit(dry_l[i] + s + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(dry_r[i] + s + echo_r[i] * ewet);
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                out_l[i] = dsp_master_limit(dry_l[i] + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(dry_r[i] + echo_r[i] * ewet);
            }
        }
        return;
    }

    mode4_sum_master_fallback(m, dry_l, dry_r, sir_dry, syn_dry,
                              echo_l, echo_r, ewet, pwet, phs_active,
                              out_l, out_r, n);
}

static __attribute__((noinline)) bool mode4_run_wheel_up_or_echo(mode4_preamp_t *m,
                                                                  const float target_send[4],
                                                                  bool sir_run,
                                                                  bool syn_run,
                                                                  bool wu_ran,
                                                                  bool echo_has_in,
                                                                  size_t n) {
    if (wu_ran) {
        memcpy(s_m4_dry_buf_l, s_m4_in_l, n * sizeof(float));
        memcpy(s_m4_dry_buf_r, s_m4_in_l, n * sizeof(float));
    }
    if (echo_has_in) {
        mode4_mix_echo_send(m, target_send, false,
                            (sir_run && m->synth_to_echo) ? s_m4_sir_dry : NULL,
                            (syn_run && m->synth_to_echo) ? s_m4_syn_dry : NULL,
                            s_m4_echo_in_l, s_m4_echo_in_r, n);
        if (wu_ran) {
            for (size_t i = 0U; i < n; i++) {
                s_m4_echo_in_l[i] += s_m4_in_r[i];
                s_m4_echo_in_r[i] += s_m4_in_r[i];
            }
        }
    }
    return wu_ran;
}

static __attribute__((noinline)) void mode4_process_wheel_up_dry(mode4_preamp_t *m,
                                                                 bool *wu_ran_out,
                                                                 size_t n) {
    if (hal_usbd_uac1_is_fading()) {
        hal_usbd_uac1_discard(n);
    }
    *wu_ran_out = wheel_up_process_block(&m->dsp->wheel_up, s_m4_in_l, s_m4_in_r, n);
}

static __attribute__((noinline)) void mode4_run_echo_and_tap(mode4_preamp_t *m,
                                                             bool fx_on,
                                                             bool echo_has_in,
                                                             bool *echo_ran_out,
                                                             float **echo_r_out,
                                                             size_t n) {
    bool echo_ran = false;
    float *const echo_out_r = m->ping_pong ? s_m4_echo_out_r : s_m4_echo_out_l;
    if (fx_on && (echo_has_in || !m->dsp->echo.asleep)) {
        delay_varispeed_process_block(&m->dsp->echo,
                                      echo_has_in ? s_m4_echo_in_l : NULL,
                                      echo_has_in ? s_m4_echo_in_r : NULL,
                                      s_m4_echo_out_l, echo_out_r, n);
        echo_ran = true;
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_ECHO_OUT)) {
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_ECHO_OUT,
                                echo_ran ? s_m4_echo_out_l : NULL,
                                echo_ran ? echo_out_r : NULL, n);
    }
    *echo_ran_out = echo_ran;
    *echo_r_out = echo_out_r;
}

/* 64-entry raised-cosine crossfade table in Flash .rodata for click-free LR4 unity bypass */
static const float k_m4_xfade64[64] = {
    0.0001506f, 0.0013548f, 0.0037602f, 0.0073612f, 0.0121489f, 0.0181120f, 0.0252359f, 0.0335036f,
    0.0428951f, 0.0533878f, 0.0649565f, 0.0775732f, 0.0912076f, 0.1058268f, 0.1213956f, 0.1378765f,
    0.1552297f, 0.1734136f, 0.1923842f, 0.2120959f, 0.2325012f, 0.2535509f, 0.2751943f, 0.2973793f,
    0.3200525f, 0.3431591f, 0.3666436f, 0.3904494f, 0.4145191f, 0.4387947f, 0.4632177f, 0.4877294f,
    0.5122706f, 0.5367823f, 0.5612053f, 0.5854809f, 0.6095506f, 0.6333564f, 0.6568409f, 0.6799475f,
    0.7026207f, 0.7248057f, 0.7464491f, 0.7674988f, 0.7879041f, 0.8076158f, 0.8265864f, 0.8447703f,
    0.8621235f, 0.8786044f, 0.8941732f, 0.9087924f, 0.9224268f, 0.9350435f, 0.9466122f, 0.9571049f,
    0.9664964f, 0.9747641f, 0.9818880f, 0.9878511f, 0.9926388f, 0.9962398f, 0.9986452f, 0.9998494f,
};

static __attribute__((noinline)) void mode4_update_bypass_env_8to1(mode4_preamp_t *m,
                                                                   const float *in_l,
                                                                   const float *in_r,
                                                                   size_t n) {
    if ((m->meter_decim++ & 3U) == 0U) {
        float pk = 0.0f;
        for (size_t i = 0U; i < n; i += 8U) {
            const float al = fabsf(in_l[i]);
            const float ar = fabsf(in_r[i]);
            const float a = (al > ar) ? al : ar;
            if (a > pk) pk = a;
        }
        const float env_in = pk * 0.40f;
        m->band_env[0] = m->band_env[0] * 0.60f + env_in;
        m->band_env[1] = m->band_env[1] * 0.60f + env_in;
        m->band_env[2] = m->band_env[2] * 0.60f + env_in;
        m->band_env[3] = m->band_env[3] * 0.60f + env_in;
    }
}

static __attribute__((noinline)) void mode4_apply_xover_xfade(mode4_preamp_t *m,
                                                              const float *in_l,
                                                              const float *in_r,
                                                              float *dry_l,
                                                              float *dry_r,
                                                              size_t n) {
    uint8_t st = m->xover_bypass_state;
    uint8_t pos = m->xover_bypass_pos;
    if (st == 1U) {
        /* FADING_TO_BYPASS: lr4_dry -> in */
        for (size_t i = 0U; i < n; i++) {
            if (pos < 64U) {
                const float w = k_m4_xfade64[pos++];
                const float iw = 1.0f - w;
                dry_l[i] = dry_l[i] * iw + in_l[i] * w;
                dry_r[i] = dry_r[i] * iw + in_r[i] * w;
            } else {
                dry_l[i] = in_l[i];
                dry_r[i] = in_r[i];
            }
        }
        if (pos >= 64U) { st = 2U; pos = 0U; }
    } else if (st == 3U) {
        /* FADING_TO_ACTIVE: in -> lr4_dry */
        for (size_t i = 0U; i < n; i++) {
            if (pos < 64U) {
                const float w = k_m4_xfade64[pos++];
                const float iw = 1.0f - w;
                dry_l[i] = in_l[i] * iw + dry_l[i] * w;
                dry_r[i] = in_r[i] * iw + dry_r[i] * w;
            }
        }
        if (pos >= 64U) { st = 0U; pos = 0U; }
    }
    m->xover_bypass_state = st;
    m->xover_bypass_pos = pos;
}

static __attribute__((noinline)) SP1_DSP_HOT void mode4_run_xover_and_mix(mode4_preamp_t *m,
                                                              const float target_gain[4],
                                                              const float target_send[4],
                                                              bool any_band_send,
                                                              bool want_bypass,
                                                              bool echo_has_in,
                                                              bool sir_run,
                                                              bool syn_run,
                                                              size_t n) {
    uint8_t bst = m->xover_bypass_state;
    if (bst == 2U && want_bypass) {
        /* Click-free LR4 unity bypass: skip 4-way crossover & band mixer completely */
        memcpy(s_m4_dry_buf_l, s_m4_in_l, n * sizeof(float));
        memcpy(s_m4_dry_buf_r, s_m4_in_r, n * sizeof(float));
        mode4_update_bypass_env_8to1(m, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
        wheel_up_apply_unmute_fade(&m->dsp->wheel_up, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
        wheel_up_capture_block(&m->dsp->wheel_up, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
        if (echo_has_in) {
            mode4_mix_echo_send(m, target_send, false,
                                (sir_run && m->synth_to_echo) ? s_m4_sir_dry : NULL,
                                (syn_run && m->synth_to_echo) ? s_m4_syn_dry : NULL,
                                s_m4_echo_in_l, s_m4_echo_in_r, n);
        }
        return;
    }

    if (bst == 2U) {
        dsp_crossover_4way_reset(&m->xover);
        m->xover_bypass_state = 3U;
        m->xover_bypass_pos = 0U;
    } else if (bst == 0U && want_bypass) {
        m->xover_bypass_state = 1U;
        m->xover_bypass_pos = 0U;
    } else if (bst == 1U && !want_bypass) {
        m->xover_bypass_state = 3U;
        m->xover_bypass_pos = (uint8_t)((m->xover_bypass_pos < 64U) ? (64U - m->xover_bypass_pos) : 0U);
    } else if (bst == 3U && want_bypass) {
        m->xover_bypass_state = 1U;
        m->xover_bypass_pos = (uint8_t)((m->xover_bypass_pos < 64U) ? (64U - m->xover_bypass_pos) : 0U);
    }

    dsp_crossover_4way_process_block_monolow(&m->xover, s_m4_in_l, s_m4_in_r,
                                             s_m4_sub, s_m4_bass,
                                             s_m4_mid_l, s_m4_mid_r,
                                             s_m4_top_l, s_m4_top_r,
                                             n);
    if (echo_has_in && any_band_send) {
        mode4_mix_bands_and_echo(m, target_gain, target_send,
                                 (sir_run && m->synth_to_echo) ? s_m4_sir_dry : NULL,
                                 (syn_run && m->synth_to_echo) ? s_m4_syn_dry : NULL,
                                 s_m4_dry_buf_l, s_m4_dry_buf_r,
                                 s_m4_echo_in_l, s_m4_echo_in_r, n);
    } else {
        mode4_mix_dry_bands(m, target_gain, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
    }
    if (m->xover_bypass_state != 0U) {
        mode4_apply_xover_xfade(m, s_m4_in_l, s_m4_in_r, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
    }
    wheel_up_apply_unmute_fade(&m->dsp->wheel_up, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
    wheel_up_capture_block(&m->dsp->wheel_up, s_m4_dry_buf_l, s_m4_dry_buf_r, n);
    if (echo_has_in && !any_band_send) {
        mode4_mix_echo_send(m, target_send, false,
                            (sir_run && m->synth_to_echo) ? s_m4_sir_dry : NULL,
                            (syn_run && m->synth_to_echo) ? s_m4_syn_dry : NULL,
                            s_m4_echo_in_l, s_m4_echo_in_r, n);
    }
}

static __attribute__((noinline)) void mode4_process_chunk(mode4_preamp_t *m,
                                                           const float target_gain[4],
                                                           const float target_send[4],
                                                           bool any_band_send,
                                                           bool sir_run,
                                                           bool syn_run,
                                                           bool has_synth,
                                                           bool synth_echo,
                                                           bool fx_on,
                                                           bool phs_on,
                                                           float ewet,
                                                           float pwet,
                                                           float *out_l,
                                                           float *out_r,
                                                           size_t n) {
    bool xover_run = false;
    bool wu_ran = false;
    if (wheel_up_is_muting_dry(&m->dsp->wheel_up)) {
        mode4_process_wheel_up_dry(m, &wu_ran, n);
    } else {
        mode4_read_input_chunk(m, s_m4_in_l, s_m4_in_r, n, &xover_run);
    }

    if (sir_run) synth_njd_siren_process_block(&m->dsp->siren, s_m4_sir_dry, NULL, n);
    if (syn_run) synth_synare3_process_block(&m->dsp->synare, s_m4_syn_dry, NULL, n);

    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_USB_IN)) {
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_USB_IN,
                                xover_run ? s_m4_in_l : NULL,
                                xover_run ? s_m4_in_r : NULL, n);
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_SYNTH)) {
        mode4_tap_synth_pcm(sir_run ? s_m4_sir_dry : NULL, syn_run ? s_m4_syn_dry : NULL, n);
    }

    const bool want_bypass =
        !any_band_send &&
        (fabsf(target_gain[0] - 1.0f) < 1e-5f) && (fabsf(m->band_gain_cur[0] - 1.0f) < 1e-5f) &&
        (fabsf(target_gain[1] - 1.0f) < 1e-5f) && (fabsf(m->band_gain_cur[1] - 1.0f) < 1e-5f) &&
        (fabsf(target_gain[2] - 1.0f) < 1e-5f) && (fabsf(m->band_gain_cur[2] - 1.0f) < 1e-5f) &&
        (fabsf(target_gain[3] - 1.0f) < 1e-5f) && (fabsf(m->band_gain_cur[3] - 1.0f) < 1e-5f);

    const bool echo_has_in = fx_on && ((xover_run && any_band_send) || synth_echo || wu_ran);
    if (xover_run) {
        mode4_run_xover_and_mix(m, target_gain, target_send, any_band_send, want_bypass,
                                echo_has_in, sir_run, syn_run, n);
    } else {
        m->xover_bypass_state = want_bypass ? 2U : 0U;
        m->xover_bypass_pos = 0U;
        for (uint8_t b = 0U; b < 4U; b++) {
            m->band_env[b] = (m->band_env[b] > 1e-4f) ? (m->band_env[b] * 0.85f) : 0.0f;
            m->band_gain_cur[b] = target_gain[b];
            m->band_send_cur[b] = target_send[b];
        }
        (void)mode4_run_wheel_up_or_echo(m, target_send, sir_run, syn_run, wu_ran, echo_has_in, n);
    }

    bool echo_ran = false;
    float *echo_out_r = s_m4_echo_out_l;
    mode4_run_echo_and_tap(m, fx_on, echo_has_in, &echo_ran, &echo_out_r, n);

    const bool have_dry = xover_run || wu_ran;
    const bool phs_active = phs_on && (have_dry || has_synth || echo_ran || !tpt_fx2_is_asleep(&m->dsp->fx2));
    mode4_sum_master(m,
                     have_dry ? s_m4_dry_buf_l : NULL,
                     have_dry ? s_m4_dry_buf_r : NULL,
                     sir_run ? s_m4_sir_dry : NULL,
                     syn_run ? s_m4_syn_dry : NULL,
                     echo_ran ? s_m4_echo_out_l : NULL,
                     echo_ran ? echo_out_r : NULL,
                     ewet, pwet, phs_active,
                     out_l, out_r, n);
}

void mode4_process_block(mode4_preamp_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames) {
    if (!out_l || !out_r || frames == 0U) return;
    if (!m || !m->dsp) {
        mode4_zero_fbuf(out_l, frames);
        mode4_zero_fbuf(out_r, frames);
        return;
    }

    const bool disk_on   = emmc_stream_deck_is_active(&m->deck);
    const bool wu_mute   = wheel_up_is_muting_dry(&m->dsp->wheel_up);
    const bool sir_run   = m->dsp->siren.gate || !m->dsp->siren.asleep;
    const bool syn_run   = !m->dsp->synare.asleep;
    const bool has_synth = sir_run || syn_run;
    const bool fx_on     = !m->fx_bypass;
    const bool echo_tail = fx_on && !m->dsp->echo.asleep;
    const bool phs_on    = fx_on && m->phaser_enabled && (m->phaser_wet > 0.005f);
    const bool phs_tail  = phs_on && !tpt_fx2_is_asleep(&m->dsp->fx2);

    /* Fast idle check when neither eMMC, UAC1, Wheel-Up, synths, Echo, nor Phaser are active */
    if (!disk_on && !wu_mute && !hal_usbd_uac1_is_fading() && m->xover_idle_blocks >= 48U &&
        !has_synth && !echo_tail && !phs_tail) {
        for (uint8_t b = 0U; b < 4U; b++) {
            m->band_env[b] = (m->band_env[b] > 1e-4f) ? (m->band_env[b] * 0.85f) : 0.0f;
        }
        mode4_zero_fbuf(out_l, frames);
        mode4_zero_fbuf(out_r, frames);
        return;
    }

    float target_gain[4];
    float target_send[4];
    bool any_band_send = false;
    for (uint8_t b = 0U; b < 4U; b++) {
        target_gain[b] = m->band_gain_target[b];
        target_send[b] = m->band_send_active[b] ? 1.0f : 0.0f;
        if (m->band_send_active[b] || m->band_send_cur[b] > 0.0f) {
            any_band_send = true;
        }
    }
    const float ewet = fx_on ? m->echo_wet : 0.0f;
    const float pwet = phs_on ? m->phaser_wet : 0.0f;
    const bool synth_echo = has_synth && m->synth_to_echo;
    const bool warp_grab = m->echo_warp_active && !any_band_send;
    if (warp_grab) {
        for (uint8_t b = 0U; b < 4U; b++) target_send[b] = 0.72f;
        any_band_send = true;
    }

    sp1_mode_scratch_acquire(SP1_MODE_SCRATCH_TAG_M4);
    size_t offset = 0U;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > MODE4_BLOCK_SCRATCH) n = MODE4_BLOCK_SCRATCH;
        mode4_process_chunk(m, target_gain, target_send, any_band_send,
                            sir_run, syn_run, has_synth, synth_echo,
                            fx_on, phs_on, ewet, pwet,
                            out_l + offset, out_r + offset, n);
        offset += n;
    }
    sp1_mode_scratch_release(SP1_MODE_SCRATCH_TAG_M4);
}

void mode4_fill_led_view(const mode4_preamp_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         uint32_t now_ms,
                         led_mode4_view_t *out_view) {
    if (!m || !out_view) return;
    memset(out_view, 0, sizeof(*out_view));

    uint8_t send_mask = 0U;
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t fader_base = (uint8_t)(dsp_clampf(m->band_fader[i], 0.0f, 1.0f) * 140.0f);
        uint8_t env_boost = (uint8_t)(dsp_clampf(m->band_env[i] * 240.0f, 0.0f, 255.0f));
        out_view->band_level[i] = (env_boost > fader_base) ? env_boost : fader_base;
        if (m->band_send_active[i]) {
            send_mask |= (uint8_t)(1U << i);
        }
    }

    out_view->send_active_mask = send_mask;
    out_view->siren_preset = m->siren_preset;
    out_view->siren_active = m->siren_gate;
    out_view->disk_playing = mode4_is_disk_active(m);
    out_view->fx_page = m->fx_page;
    out_view->fx_bypass = m->fx_bypass;
    out_view->echo_style = m->echo_style;
    out_view->tape2_enabled = (m->echo_style == 1U || m->echo_style == 3U);
    out_view->phaser_enabled = m->phaser_enabled;
    out_view->spring_enabled = m->phaser_enabled;
    out_view->synth_to_echo = m->synth_to_echo;
    out_view->synare_fwd_flash = m->synare_fwd_flash;
    out_view->synare_rwd_flash = m->synare_rwd_flash;

    if ((int32_t)(m->param_overlay_until_ms - now_ms) > 0) {
        out_view->param_overlay_kind = m->param_overlay_kind;
        out_view->param_overlay_pct = m->param_overlay_pct;
    } else if ((int32_t)(m->echo_overlay_until_ms - now_ms) > 0) {
        out_view->echo_time_bar = (uint8_t)(1U + ((uint32_t)m->echo_time_idx * 4U) / MODE4_ECHO_TIME_STEPS);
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

void mode4_apply_ctrl_cmd(mode4_preamp_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          uint32_t now_ms) {
    if (!m || !cmd) return;
    bool fx_dirty = false;
    switch ((sp1_ctrl_cmd_id_t)cmd->cmd_id) {
        case SP1_CTRL_SET_SIREN_PRESET:
            m->siren_preset = (uint8_t)(cmd->val_u16 % MODE4_SIREN_PRESET_COUNT);
            mode4_apply_siren_params(m);
            m->param_overlay_kind = 3U;
            m->param_overlay_pct = (uint8_t)(((uint32_t)m->siren_preset * 100U) / (MODE4_SIREN_PRESET_COUNT - 1U));
            m->param_overlay_until_ms = now_ms + 700U;
            break;
        case SP1_CTRL_SET_SYNARE_PRESET:
            m->synare_preset = (uint8_t)(cmd->val_u16 % MODE4_SYNARE_PRESET_COUNT);
            m->param_overlay_kind = 4U;
            m->param_overlay_pct = (uint8_t)(((uint32_t)m->synare_preset * 100U) / (MODE4_SYNARE_PRESET_COUNT - 1U));
            m->param_overlay_until_ms = now_ms + 700U;
            break;
        case SP1_CTRL_SET_ECHO_STYLE:
            m->echo_style = (uint8_t)(cmd->val_u16 & 3U);
            mode4_sync_echo_style(m);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_TIME_NORM: {
            float tn = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            m->echo_time_norm = tn;
            m->echo_time_idx = (uint8_t)(tn * (float)(MODE4_ECHO_TIME_STEPS - 1U) + 0.5f);
            fx_dirty = true;
            break;
        }
        case SP1_CTRL_SET_ECHO_FB_NORM: {
            float fn = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            m->echo_fb = 0.15f + fn * (0.92f - 0.15f);
            fx_dirty = true;
            break;
        }
        case SP1_CTRL_SET_ECHO_WET_NORM:
            m->echo_wet = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.40f);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_SEND_NORM:
            if (cmd->arg0 < 4U) {
                bool next = (cmd->val_u16 == 2U) ? !m->band_send_latch[cmd->arg0] : (cmd->val_u16 != 0U);
                m->band_send_latch[cmd->arg0] = next;
                m->band_send_active[cmd->arg0] = next;
            }
            break;
        case SP1_CTRL_SET_PHASER_ENABLE: {
            bool en = (cmd->val_u16 == 2U) ? !m->phaser_enabled : (cmd->val_u16 != 0U);
            if (en != m->phaser_enabled) {
                m->phaser_enabled = en;
                hal_diag_log(en ? "M4 phs ON" : "M4 phs OFF");
                fx_dirty = true;
            }
            break;
        }
        case SP1_CTRL_SET_PHASER_WET_NORM:
            m->phaser_wet = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_FX_BYPASS:
            m->fx_bypass = (cmd->val_u16 == 2U) ? !m->fx_bypass : (cmd->val_u16 != 0U);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ROUTING_FLAG:
            m->synth_to_echo = (cmd->val_u16 == 2U) ? !m->synth_to_echo : (cmd->val_u16 != 0U);
            break;
        case SP1_CTRL_SET_SONG_PLAY:
            if (cmd->arg0 == 0U) {
                mode4_set_playing(m, false);
            } else if (cmd->arg0 == 1U) {
                mode4_set_playing(m, true);
            } else if (cmd->arg0 == 2U) {
                mode4_set_playing(m, !m->deck.playing);
            } else if (cmd->arg0 == 3U && emmc_album_is_valid(&m->deck.album) && m->deck.album.num_songs > 0U) {
                mode4_select_song(m, (uint32_t)(cmd->val_u16 % m->deck.album.num_songs), true);
            }
            break;
        case SP1_CTRL_SET_SUBPAGE:
            m->fx_page = (cmd->val_u16 == 2U) ? !m->fx_page : (cmd->val_u16 != 0U);
            if (m->fx_page) {
                mode4_arm_fx_pickup(m);
            }
            break;
        case SP1_CTRL_ECHO_ERASE:
            for (uint8_t i = 0U; i < 4U; i++) {
                m->band_send_latch[i] = false;
                m->band_send_active[i] = false;
            }
            if (m->dsp) {
                delay_varispeed_trigger_erase(&m->dsp->echo);
            }
            break;
        case SP1_CTRL_RESET_DEFAULTS:
            m->fx_bypass = false;
            m->synth_to_echo = true;
            m->echo_time_idx = 6U;
            m->echo_time_norm = dsp_clampf((MODE4_ECHO_TIMES_SEC[6] - 0.04f) / 0.62f, 0.0f, 1.0f);
            m->echo_style = 0U;
            mode4_sync_echo_style(m);
            m->echo_fb = 0.50f;
            m->echo_wet = 1.12f;
            m->phaser_enabled = false;
            m->phaser_wet = 0.62f;
            m->siren_preset = 0U;
            m->siren_latched = false;
            m->synare_preset = 0U;
            for (uint8_t i = 0U; i < 4U; i++) {
                m->band_send_latch[i] = false;
                m->band_send_active[i] = false;
            }
            mode4_apply_siren_params(m);
            fx_dirty = true;
            break;
        default:
            break;
    }
    if (fx_dirty) {
        mode4_apply_echo_params(m);
    }
}
