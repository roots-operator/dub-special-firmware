/*
 * (   (  ( dub+special )  )   ) — Mode 2: Standalone FX Unit & Sound Generator
 *
 * 3 sound engines: Siren (1,0), Synare 3 (0,1), Lickshot (1,1).
 * 2 ultra-clean FX units: Varispeed Tape Echo (1,0) & 6-Stage Stereo TPT Phaser (0,1).
 * Direct Echo combos (any page): T1+Vol± Send, T2+Vol± Time, T3+Vol± Feedback, T4+Vol± Wet.
 * •• + Play resets everything to clean defaults while tying faders to current positions.
 * Background UAC1 USB Audio In mixes seamlessly whenever streaming.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "mode2_fx_synth.h"
#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_diag.h"
#include "../hal/hal_trs_midi.h"
#include "../hal/hal_usbd_uac1.h"
#include <math.h>
#include <string.h>

#define MODE2_BLOCK_SCRATCH     128U
#define MODE2_DEF_ECHO_SEND     0.85f
#define MODE2_DEF_ECHO_TIME     0.34f /* ~250 ms */
#define MODE2_DEF_ECHO_FB       0.52f /* ~50% */
#define MODE2_DEF_ECHO_WET      0.92f
#define MODE2_DEF_PHASER_WET    0.85f
#define MODE2_DEF_PHASER_DEPTH  0.88f

static void mode2_sync_echo_style(mode2_fx_synth_t *m) {
    switch (m->echo_style & 3U) {
        case 1U: /* TAPE 2 gallop */
            m->echo_mode = ECHO_MODE_TAPE2;
            m->ping_pong = false;
            break;
        case 2U: /* Clean DIGI */
            m->echo_mode = ECHO_MODE_DIGI;
            m->ping_pong = false;
            break;
        case 3U: /* Stereo PING PONG */
            m->echo_mode = ECHO_MODE_TAPE1;
            m->ping_pong = true;
            break;
        case 0U: /* TAPE 1 single head */
        default:
            m->echo_mode = ECHO_MODE_TAPE1;
            m->ping_pong = false;
            break;
    }
}

static void mode2_apply_fx_params(mode2_fx_synth_t *m) {
    if (!m || !m->dsp) return;
    float time_norm = m->echo_warp_active
        ? dsp_clampf(m->echo_time_norm * 0.45f, 0.0f, 1.0f)
        : m->echo_time_norm;
    float delay_sec = 0.04f + time_norm * 0.62f;
    float fb = m->echo_fb_norm * 0.97f;

    /* Distinct voicing per Echo style so FWD/RWD taps are unmistakably audible */
    float delay_r = delay_sec;
    float fb_hpf = 240.0f;
    float fb_lpf = 2600.0f;
    float mod_rate = 0.85f;
    float mod_depth = 0.0022f;
    bool quantized = false;
    switch (m->echo_style & 3U) {
        case 1U: /* TAPE 2: bold RE-201 multi-head gallop */
            fb_hpf = 200.0f;
            fb_lpf = 3800.0f;
            mod_rate = 1.10f;
            mod_depth = 0.0016f;
            break;
        case 2U: /* DIGI: razor-bright studio digital delay (zero wow/flutter) */
            fb_hpf = 80.0f;
            fb_lpf = 10000.0f;
            mod_rate = 0.05f;
            mod_depth = 0.0f;
            quantized = true;
            break;
        case 3U: /* PING PONG: wide stereo cross-bounce + half-beat syncopation */
            delay_r = delay_sec * 0.50f;
            fb_hpf = 160.0f;
            fb_lpf = 5800.0f;
            mod_rate = 0.70f;
            mod_depth = 0.0008f;
            break;
        case 0U: /* TAPE 1: warm dark dub tape */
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
        /* Prominent 0.6667x gallop head on TAPE 2 */
        delay_varispeed_set_tap2_gain(&m->dsp->echo, 0.72f);
    }
    tpt_fx2_set_params(&m->dsp->fx2,
                       !m->fx_bypass && m->phaser_enabled,
                       TPT_FX2_MODE_PHASER,
                       TPT_FILTER_BP,
                       950.0f,
                       0.55f,
                       0.25f,
                       0.45f,
                       m->lick_phaser_depth,
                       0.68f,
                       6u);
}

static void mode2_apply_siren_params(mode2_fx_synth_t *m) {
    if (!m || !m->dsp) return;
    float eff_pitch = m->siren_pitch;
    float eff_rate  = m->siren_rate;
    if (m->siren_warp > 0) {
        eff_pitch = dsp_clampf(eff_pitch + 0.18f, 0.0f, 1.0f);
        eff_rate  = dsp_clampf(eff_rate  + 0.22f, 0.0f, 1.0f);
    } else if (m->siren_warp < 0) {
        eff_pitch = dsp_clampf(eff_pitch - 0.20f, 0.0f, 1.0f);
        eff_rate  = dsp_clampf(eff_rate  - 0.22f, 0.0f, 1.0f);
    }
    synth_njd_siren_set_norm(&m->dsp->siren,
                             m->siren_lfo_mode,
                             m->siren_wave,
                             eff_pitch,
                             eff_rate,
                             m->siren_depth,
                             m->siren_tone,
                             m->siren_grit,
                             m->siren_battery,
                             m->siren_latched);
}

static void mode2_apply_pad_bank_params(mode2_fx_synth_t *m) {
    if (!m || !m->dsp) return;
    pad_lickshot_bank_set_params(&m->dsp->pads,
                                 1.00f,
                                 m->lick_echo_send,
                                 0.0f,
                                 1.0f,
                                 m->lick_drive_norm,
                                 false);
}

static void mode2_synare_strike(mode2_fx_synth_t *m, uint8_t mode_id, bool hold) {
    if (!m || !m->dsp) return;
    float tune, sweep, decay, noise, cut, res;
    switch (mode_id) {
        case SYNARE_MODE_LASER:
            /* High screaming sci-fi zap */
            tune  = 0.35f + m->synare_tune * 0.65f;
            sweep = 0.96f;
            decay = 0.15f + m->synare_decay * 0.65f;
            noise = 0.05f;
            cut   = 0.45f + m->synare_cutoff * 0.55f;
            res   = 0.35f + m->synare_res_noise * 0.60f;
            break;
        case SYNARE_MODE_CYM:
            /* Crisp metallic cymbal / hi-hat splash */
            tune  = 0.50f + m->synare_tune * 0.50f;
            sweep = 0.28f;
            decay = 0.10f + m->synare_decay * 0.70f;
            noise = 0.65f + m->synare_res_noise * 0.35f;
            cut   = 0.55f + m->synare_cutoff * 0.45f;
            res   = 0.25f + m->synare_res_noise * 0.50f;
            break;
        case SYNARE_MODE_SUB:
            /* Heavy 808-style sub bass drop */
            tune  = m->synare_tune * 0.45f;
            sweep = 0.55f;
            decay = 0.30f + m->synare_decay * 0.70f;
            noise = 0.0f;
            cut   = 0.12f + m->synare_cutoff * 0.45f;
            res   = m->synare_res_noise * 0.25f;
            break;
        case SYNARE_MODE_DRUM:
        default:
            /* Punchy deep dub tom */
            tune  = m->synare_tune * 0.80f;
            sweep = 0.65f;
            decay = m->synare_decay * 0.75f;
            noise = m->synare_res_noise * 0.22f;
            cut   = m->synare_cutoff * 0.80f;
            res   = m->synare_res_noise * 0.55f;
            break;
    }
    synth_synare3_strike_norm(&m->dsp->synare, mode_id,
                              tune, sweep, decay, noise, cut, res, 1.0f, hold);
}

static void mode2_load_clean_defaults(mode2_fx_synth_t *m) {
    m->page = MODE2_PAGE_SIREN;
    m->fx_bypass = false;
    m->echo_enabled = false;
    m->phaser_enabled = false;

    /* Page 0: NJD Siren defaults */
    m->siren_pitch = SIREN_PRESETS[0].pitch;
    m->siren_rate = SIREN_PRESETS[0].rate;
    m->siren_depth = SIREN_PRESETS[0].depth;
    m->siren_tone = SIREN_PRESETS[0].tone;
    m->siren_grit = SIREN_PRESETS[0].grit;
    m->siren_battery = SIREN_PRESETS[0].battery;
    m->siren_wave = SIREN_PRESETS[0].wave;
    m->siren_lfo_mode = SIREN_PRESETS[0].mode;
    m->siren_warp = 0;
    m->siren_preset = 0U;
    m->siren_latched = false;

    /* Page 1: Synare 3 defaults */
    m->synare_tune = 0.45f;
    m->synare_decay = 0.42f;
    m->synare_cutoff = 0.68f;
    m->synare_res_noise = 0.48f;
    m->synare_last_mode = SYNARE_MODE_DRUM;
    m->synare_holding = false;

    /* Page 2: Lickshot defaults */
    m->lick_pitch_norm = 0.50f;
    m->lick_drive_norm = 0.25f;
    m->lick_echo_send = MODE2_DEF_ECHO_SEND;
    m->lick_phaser_depth = MODE2_DEF_PHASER_DEPTH;

    /* Background UAC1 USB Audio In defaults */
    m->usb_dry_level = 0.85f;
    m->usb_echo_send = 0.40f;
    m->usb_active_level = 0.0f;

    /* Clean dub Echo & 6-stage stereo Phaser defaults */
    m->echo_send = MODE2_DEF_ECHO_SEND;
    m->echo_time_norm = MODE2_DEF_ECHO_TIME;
    m->echo_fb_norm = MODE2_DEF_ECHO_FB;
    m->echo_wet = MODE2_DEF_ECHO_WET;
    m->phaser_wet = MODE2_DEF_PHASER_WET;
    m->cur_ewet = MODE2_DEF_ECHO_WET;
    m->cur_pwet = MODE2_DEF_PHASER_WET;
    m->usb_dry_g_cur = 0.85f;
    m->usb_es_cur = 0.40f;
    m->usb_idle_blocks = 48U;
    m->echo_style = 0U; /* Default: TAPE 1 */
    mode2_sync_echo_style(m);
    m->echo_warp_active = false;
    m->track_vol_consumed = false;
    m->param_overlay_pct = 0U;
    m->param_overlay_until_ms = 0U;
}

void mode2_init(mode2_fx_synth_t *m, sp1_dsp_rack_t *dsp) {
    if (!m) return;
    memset(m, 0, sizeof(*m));
    m->dsp = dsp;
    if (m->dsp) {
        sp1_dsp_rack_init(m->dsp);
    }

    mode2_load_clean_defaults(m);

    /* Right 3.5mm TRS Type-A MIDI Out defaults OFF in Mode 2 (toggle with •• + Vol+) */
    mode2_set_trs_enabled(m, false);

    mode2_apply_fx_params(m);
    mode2_apply_siren_params(m);
    mode2_apply_pad_bank_params(m);
}

void mode2_reset_defaults(mode2_fx_synth_t *m, const float faders_norm[4]) {
    if (!m) return;
    if (m->dsp) {
        synth_njd_siren_reset(&m->dsp->siren);
        synth_synare3_reset(&m->dsp->synare);
        pad_lickshot_bank_reset(&m->dsp->pads);
        delay_varispeed_reset(&m->dsp->echo);
        tpt_fx2_reset(&m->dsp->fx2);
    }

    mode2_load_clean_defaults(m);

    /* Tie active Siren fader params immediately to current physical fader positions */
    if (faders_norm) {
        m->siren_pitch = dsp_clampf(faders_norm[0], 0.0f, 1.0f);
        m->siren_rate  = dsp_clampf(faders_norm[1], 0.0f, 1.0f);
        m->siren_depth = dsp_clampf(faders_norm[2], 0.0f, 1.0f);
        m->siren_tone  = dsp_clampf(faders_norm[3], 0.0f, 1.0f);
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        m->track_flash[i] = 255U;
    }

    mode2_apply_fx_params(m);
    mode2_apply_siren_params(m);
    mode2_apply_pad_bank_params(m);
    hal_diag_log("M2 reset");
}

void mode2_set_page(mode2_fx_synth_t *m, mode2_page_t page) {
    if (!m) return;
    if (m->echo_warp_active) {
        m->echo_warp_active = false;
        mode2_apply_fx_params(m);
    }
    if (m->siren_warp != 0) {
        m->siren_warp = 0;
        mode2_apply_siren_params(m);
    }
    if (m->synare_holding && m->dsp) {
        synth_synare3_release_hold(&m->dsp->synare);
        m->synare_holding = false;
    }
    m->page = (mode2_page_t)(page % MODE2_PAGE_COUNT);
    mode2_apply_pad_bank_params(m);
}

void mode2_set_trs_enabled(mode2_fx_synth_t *m, bool enable) {
    if (!m) return;
    m->trs_enabled = enable;
    hal_trs_midi_set_enabled(enable);
    if (enable) {
        hal_audio_set_speaker_enabled(true);
    }
}

void mode2_handle_controls(mode2_fx_synth_t *m,
                           const button_ladder_events_t *ev,
                           const float faders_norm[4]) {
    if (!m || !ev || !faders_norm) return;

    for (uint8_t i = 0U; i < 4U; i++) {
        if (m->track_flash[i] > 18U) m->track_flash[i] -= 18U;
        else m->track_flash[i] = 0U;
    }

    /* 1. •• Modifier combos */
    if ((ev->combo_mask & SP1_BTN_VOL_UP) != 0U) {
        mode2_set_trs_enabled(m, !m->trs_enabled);
    }
    if ((ev->combo_mask & SP1_BTN_T2) != 0U) {
        m->echo_enabled = !m->echo_enabled;
        if (m->echo_enabled) {
            m->fx_bypass = false;
        } else if (m->dsp) {
            delay_varispeed_reset(&m->dsp->echo);
        }
        mode2_apply_fx_params(m);
        hal_diag_log(m->echo_enabled ? "M2 echo ON" : "M2 echo OFF");
    }
    if ((ev->combo_mask & SP1_BTN_T3) != 0U) {
        m->phaser_enabled = !m->phaser_enabled;
        if (m->phaser_enabled) {
            m->fx_bypass = false;
        } else if (m->dsp) {
            tpt_fx2_reset(&m->dsp->fx2);
        }
        mode2_apply_fx_params(m);
        hal_diag_log(m->phaser_enabled ? "M2 phs ON" : "M2 phs OFF");
    }
    if ((ev->combo_mask & SP1_BTN_PLAY) != 0U) {
        /* Full reset back to clean defaults while keeping physical fader positions */
        mode2_reset_defaults(m, faders_norm);
        return;
    }
    if ((ev->combo_mask & SP1_BTN_FWD) != 0U) {
        mode2_set_page(m, (mode2_page_t)((m->page + 1U) % MODE2_PAGE_COUNT));
    }
    if ((ev->combo_mask & SP1_BTN_RWD) != 0U) {
        mode2_page_t prev = (m->page == 0U) ? (MODE2_PAGE_COUNT - 1U) : (mode2_page_t)(m->page - 1U);
        mode2_set_page(m, prev);
    }

    /* 2. Direct T1-T4 (held) + Vol+/Vol- Echo Controls (active on every generator page):
     *   T1 + Vol± = Echo Send Level   | T2 + Vol± = Echo Time
     *   T3 + Vol± = Echo Feedback     | T4 + Vol± = Echo Wet Return */
    uint32_t held_tracks = ((ev->pressed_mask & SP1_BTN_FN) == 0U) ? (ev->pressed_mask & 0x0FU) : 0U;
    uint32_t vol_edge = (ev->just_pressed_mask | ev->repeat_mask) & (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN);
    if (held_tracks != 0U && vol_edge != 0U) {
        m->track_vol_consumed = true;
        bool is_tap = (ev->just_pressed_mask & (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN)) != 0U;
        float dir = ((vol_edge & SP1_BTN_VOL_UP) != 0U) ? 1.0f : -1.0f;
        float pct = 0.0f;

        if ((held_tracks & SP1_BTN_T1) != 0U) {
            m->echo_send = dsp_clampf(m->echo_send + dir * (is_tap ? 0.08f : 0.05f), 0.0f, 1.0f);
            m->lick_echo_send = m->echo_send;
            pct = m->echo_send * 100.0f;
        } else if ((held_tracks & SP1_BTN_T2) != 0U) {
            m->echo_time_norm = dsp_clampf(m->echo_time_norm + dir * (is_tap ? 0.06f : 0.04f), 0.0f, 1.0f);
            pct = m->echo_time_norm * 100.0f;
        } else if ((held_tracks & SP1_BTN_T3) != 0U) {
            m->echo_fb_norm = dsp_clampf(m->echo_fb_norm + dir * (is_tap ? 0.06f : 0.04f), 0.0f, 0.95f);
            pct = (m->echo_fb_norm / 0.95f) * 100.0f;
        } else {
            m->echo_wet = dsp_clampf(m->echo_wet + dir * (is_tap ? 0.08f : 0.05f), 0.0f, 1.25f);
            pct = (m->echo_wet / 1.25f) * 100.0f;
        }

        mode2_apply_fx_params(m);
        mode2_apply_pad_bank_params(m);
        m->param_overlay_pct = (uint8_t)dsp_clampf(pct + 0.5f, 0.0f, 100.0f);
        m->param_overlay_until_ms = bsp_millis() + 500U;
    }

    /* 3. Master volume buttons (only when no T1-T4 Echo combo is active) */
    if (!m->track_vol_consumed && held_tracks == 0U) {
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
    }
    if ((ev->pressed_mask & (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN)) == 0U) {
        m->track_vol_consumed = false;
    }

    /* 4. Global FWD/RWD tap: cycle Echo mode (TAPE 1 / TAPE 2 / DIGI / PING PONG) */
    if ((ev->tap_mask & (SP1_BTN_FWD | SP1_BTN_RWD)) != 0U) {
        static const char *const k_style_logs[4] = {
            "M2 TAPE1", "M2 TAPE2", "M2 DIGI", "M2 PP"
        };
        if ((ev->tap_mask & SP1_BTN_FWD) != 0U) {
            m->echo_style = (uint8_t)((m->echo_style + 1U) & 3U);
        } else {
            m->echo_style = (uint8_t)((m->echo_style + 3U) & 3U);
        }
        mode2_sync_echo_style(m);
        mode2_apply_fx_params(m);
        m->param_overlay_pct = (uint8_t)((m->echo_style + 1U) * 25U);
        m->param_overlay_until_ms = bsp_millis() + 800U;
        hal_diag_log(k_style_logs[m->echo_style & 3U]);
    }

    /* 5. Direct hard-takeover faders (zero soft-takeover lockout; dirty-flag gated) */
    float eff[4];
    for (uint8_t i = 0U; i < 4U; i++) {
        eff[i] = dsp_clampf(faders_norm[i], 0.0f, 1.0f);
    }

    /* 5. Active Sound Engine Page (0=Siren, 1=Synare 3, 2=Lickshot) */
    switch (m->page) {
        case MODE2_PAGE_SIREN: {
            bool sir_dirty = false;
            if (fabsf(eff[0] - m->siren_pitch) > 0.002f) { m->siren_pitch = eff[0]; sir_dirty = true; }
            if (fabsf(eff[1] - m->siren_rate)  > 0.002f) { m->siren_rate  = eff[1]; sir_dirty = true; }
            if (fabsf(eff[2] - m->siren_depth) > 0.002f) { m->siren_depth = eff[2]; sir_dirty = true; }
            if (fabsf(eff[3] - m->siren_tone)  > 0.002f) { m->siren_tone  = eff[3]; sir_dirty = true; }

            /* Hold FWD/RWD: dramatic live pitch & LFO speed warp (scream rise / dub dive) */
            int8_t want_warp = 0;
            if ((ev->pressed_mask & SP1_BTN_FN) == 0U) {
                if ((ev->pressed_mask & SP1_BTN_FWD) != 0U) want_warp = 1;
                else if ((ev->pressed_mask & SP1_BTN_RWD) != 0U) want_warp = -1;
            }
            if (want_warp != m->siren_warp) {
                m->siren_warp = want_warp;
                sir_dirty = true;
            }

            if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U && m->dsp) {
                m->siren_latched = !m->siren_latched;
                synth_njd_siren_set_gate(&m->dsp->siren, m->siren_latched);
                sir_dirty = true;
            }
            for (uint8_t i = 0U; i < 4U; i++) {
                uint32_t tbit = (1UL << i);
                if ((ev->double_tap_mask & tbit) != 0U) {
                    if (m->siren_latched && m->siren_preset == i) {
                        m->siren_latched = false;
                        sir_dirty = true;
                        if (m->dsp) synth_njd_siren_set_gate(&m->dsp->siren, false);
                    } else {
                        m->siren_preset = i;
                        m->siren_lfo_mode = SIREN_PRESETS[i].mode;
                        m->siren_wave = SIREN_PRESETS[i].wave;
                        m->siren_latched = true;
                        m->track_flash[i] = 255U;
                        sir_dirty = true;
                        if (m->dsp) synth_njd_siren_set_gate(&m->dsp->siren, true);
                    }
                } else if ((ev->just_pressed_mask & tbit) != 0U) {
                    m->siren_preset = i;
                    m->siren_lfo_mode = SIREN_PRESETS[i].mode;
                    m->siren_wave = SIREN_PRESETS[i].wave;
                    m->siren_latched = false;
                    m->track_flash[i] = 255U;
                    sir_dirty = true;
                    if (m->dsp) synth_njd_siren_set_gate(&m->dsp->siren, true);
                } else if ((ev->just_released_mask & tbit) != 0U && !m->siren_latched &&
                           ((ev->active_mask & 0x0FU) == 0U)) {
                    if (m->dsp) synth_njd_siren_set_gate(&m->dsp->siren, false);
                }
            }
            if (sir_dirty) {
                mode2_apply_siren_params(m);
            }
            break;
        }

        case MODE2_PAGE_SYNARE: {
            bool syn_dirty = false;
            if (fabsf(eff[0] - m->synare_tune)      > 0.002f) { m->synare_tune      = eff[0]; syn_dirty = true; }
            if (fabsf(eff[1] - m->synare_decay)     > 0.002f) { m->synare_decay     = eff[1]; syn_dirty = true; }
            if (fabsf(eff[2] - m->synare_cutoff)    > 0.002f) { m->synare_cutoff    = eff[2]; syn_dirty = true; }
            if (fabsf(eff[3] - m->synare_res_noise) > 0.002f) { m->synare_res_noise = eff[3]; syn_dirty = true; }

            if (m->dsp) {
                if (syn_dirty) {
                    synth_synare3_modulate_norm(&m->dsp->synare, m->synare_last_mode,
                                                m->synare_tune, m->synare_cutoff, m->synare_res_noise);
                }
                bool wobble = (ev->pressed_mask & (SP1_BTN_FWD | SP1_BTN_RWD)) != 0U;
                synth_synare3_set_wobble(&m->dsp->synare, wobble ? 0.60f : 0.0f, 8.0f);

                for (uint8_t i = 0U; i < 4U; i++) {
                    uint32_t tbit = (1UL << i);
                    if ((ev->just_pressed_mask & tbit) != 0U) {
                        m->synare_last_mode = (uint8_t)(i + 1U);
                        m->track_flash[i] = 255U;
                        mode2_synare_strike(m, m->synare_last_mode, false);
                    }
                    if ((ev->hold_start_mask & tbit) != 0U) {
                        synth_synare3_promote_hold(&m->dsp->synare);
                        m->synare_holding = true;
                    }
                    if ((ev->just_released_mask & tbit) != 0U && m->synare_holding) {
                        synth_synare3_release_hold(&m->dsp->synare);
                        m->synare_holding = false;
                    }
                }
                if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U) {
                    if (m->synare_holding) {
                        m->synare_holding = false;
                        synth_synare3_release_hold(&m->dsp->synare);
                    } else {
                        m->synare_holding = true;
                        mode2_synare_strike(m, m->synare_last_mode, true);
                    }
                }
            }
            break;
        }

        case MODE2_PAGE_LICKSHOT: {
            bool lick_dirty = false;
            bool fx_dirty = false;
            if (fabsf(eff[0] - m->lick_pitch_norm)   > 0.002f) { m->lick_pitch_norm   = eff[0]; lick_dirty = true; }
            if (fabsf(eff[1] - m->lick_drive_norm)   > 0.002f) { m->lick_drive_norm   = eff[1]; lick_dirty = true; }
            if (fabsf(eff[2] - m->lick_echo_send)    > 0.002f) { m->lick_echo_send    = eff[2]; lick_dirty = true; }
            if (fabsf(eff[3] - m->lick_phaser_depth) > 0.002f) { m->lick_phaser_depth = eff[3]; fx_dirty = true; }
            if (lick_dirty) {
                mode2_apply_pad_bank_params(m);
            }

            bool want_warp = (ev->pressed_mask & (SP1_BTN_FWD | SP1_BTN_RWD)) != 0U;
            if (want_warp != m->echo_warp_active) {
                m->echo_warp_active = want_warp;
                fx_dirty = true;
            }
            if (fx_dirty) {
                mode2_apply_fx_params(m);
            }

            if (m->dsp) {
                static const uint8_t lick_map[4] = {
                    PAD_ID_AIRHORN, PAD_ID_DROP, PAD_ID_LASER, PAD_ID_SUB_HIT
                };
                float pitch_ratio = 0.6f + m->lick_pitch_norm * 0.8f;
                for (uint8_t i = 0U; i < 4U; i++) {
                    if ((ev->just_pressed_mask & (1UL << i)) != 0U) {
                        m->track_flash[i] = 255U;
                        (void)pad_lickshot_bank_trigger(&m->dsp->pads,
                                                        lick_map[i],
                                                        pitch_ratio,
                                                        1.0f,
                                                        m->lick_drive_norm,
                                                        1.0f);
                    }
                }
                if ((ev->just_pressed_mask & SP1_BTN_PLAY) != 0U) {
                    /* Clean 5 ms choke of all active Lickshot voices */
                    pad_lickshot_bank_choke_all(&m->dsp->pads);
                }
            }
            break;
        }

        default:
            break;
    }
}

/* File-scope scratch buffers (keeps stack tiny; reuses phs_out_l/r with zero new RAM) */
static float s_m2_sir_dry[MODE2_BLOCK_SCRATCH];
static float s_m2_syn_dry[MODE2_BLOCK_SCRATCH];
static float s_m2_pad_dry[MODE2_BLOCK_SCRATCH], s_m2_pad_echo[MODE2_BLOCK_SCRATCH];
static float s_m2_usb_l[MODE2_BLOCK_SCRATCH], s_m2_usb_r[MODE2_BLOCK_SCRATCH];
static float s_m2_echo_in_l[MODE2_BLOCK_SCRATCH], s_m2_echo_in_r[MODE2_BLOCK_SCRATCH];
static float s_m2_echo_out_l[MODE2_BLOCK_SCRATCH], s_m2_echo_out_r[MODE2_BLOCK_SCRATCH];
static float s_m2_phs_out_l[MODE2_BLOCK_SCRATCH], s_m2_phs_out_r[MODE2_BLOCK_SCRATCH];

bool mode2_is_silent(const mode2_fx_synth_t *m) {
    if (!m || !m->dsp) return true;
    const bool uac_on    = hal_usbd_uac1_is_fading();
    const bool siren_on  = m->dsp->siren.gate || !m->dsp->siren.asleep;
    const bool synare_on = !m->dsp->synare.asleep;
    const bool pads_on   = !m->dsp->pads.asleep;
    const bool echo_en   = !m->fx_bypass && m->echo_enabled;
    const bool phs_en    = !m->fx_bypass && m->phaser_enabled && (m->phaser_wet > 0.005f);
    const bool echo_tail = echo_en && !m->dsp->echo.asleep;
    const bool phs_tail  = phs_en && !tpt_fx2_is_asleep(&m->dsp->fx2);
    return !uac_on && !siren_on && !synare_on && !pads_on && !echo_tail && !phs_tail &&
           (m->usb_active_level == 0.0f);
}

static __attribute__((noinline)) void mode2_zero_fbuf(float *buf, size_t n) {
    dsp_zero_words(buf, n * sizeof(float));
}

static __attribute__((noinline)) void mode2_tap_synth_pcm(const float *sir_dry,
                                                          const float *syn_dry,
                                                          const float *pad_dry,
                                                          size_t n) {
    float tmp[MODE2_BLOCK_SCRATCH];
    mode2_zero_fbuf(tmp, n);
    if (sir_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] += sir_dry[i] * 1.45f;
    }
    if (syn_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] += syn_dry[i] * 0.95f;
    }
    if (pad_dry) {
        for (size_t i = 0U; i < n; i++) tmp[i] += pad_dry[i] * 0.92f;
    }
    hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_SYNTH, tmp, NULL, n);
}

static __attribute__((noinline)) void mode2_mix_sources(mode2_fx_synth_t *m,
                                                        const float *sir_dry,
                                                        const float *syn_dry,
                                                        const float *pad_dry,
                                                        const float *usb_l,
                                                        const float *usb_r,
                                                        float usb_dry_g,
                                                        float *dst_l,
                                                        float *dst_r,
                                                        size_t n) {
    /* Branch-free base seed (USB dry or silence) */
    if (!usb_l) {
        mode2_zero_fbuf(dst_l, n);
        mode2_zero_fbuf(dst_r, n);
    } else {
        float cur_ug = m->usb_dry_g_cur;
        if (fabsf(cur_ug - usb_dry_g) < 1e-5f) {
            cur_ug = usb_dry_g;
            for (size_t i = 0U; i < n; i++) {
                dst_l[i] = usb_l[i] * cur_ug;
                dst_r[i] = usb_r[i] * cur_ug;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                cur_ug += (usb_dry_g - cur_ug) * 0.008f;
                dst_l[i] = usb_l[i] * cur_ug;
                dst_r[i] = usb_r[i] * cur_ug;
            }
        }
        m->usb_dry_g_cur = cur_ug;
    }

    if (sir_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = sir_dry[i] * 1.45f;
            dst_l[i] += s;
            dst_r[i] += s;
        }
    }
    if (syn_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = syn_dry[i] * 0.95f;
            dst_l[i] += s;
            dst_r[i] += s;
        }
    }
    if (pad_dry) {
        for (size_t i = 0U; i < n; i++) {
            const float s = pad_dry[i] * 0.92f;
            dst_l[i] += s;
            dst_r[i] += s;
        }
    }
}

static __attribute__((noinline)) void mode2_mix_echo_in(mode2_fx_synth_t *m,
                                                        const float *sir_dry,
                                                        const float *syn_dry,
                                                        const float *pad_echo,
                                                        const float *usb_l,
                                                        const float *usb_r,
                                                        float esend,
                                                        float usb_es,
                                                        bool ping_pong,
                                                        float *echo_in_l,
                                                        float *echo_in_r,
                                                        size_t n) {
    const float sir_g = 1.10f * esend;
    const float syn_g = 0.82f * esend;

    /* Branch-free base seed (USB echo send or silence) */
    if (!usb_l) {
        mode2_zero_fbuf(echo_in_l, n);
        mode2_zero_fbuf(echo_in_r, n);
    } else {
        float cur_es = m->usb_es_cur;
        if (fabsf(cur_es - usb_es) < 1e-5f) {
            cur_es = usb_es;
            for (size_t i = 0U; i < n; i++) {
                echo_in_l[i] = usb_l[i] * cur_es;
                echo_in_r[i] = usb_r[i] * cur_es;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                cur_es += (usb_es - cur_es) * 0.008f;
                echo_in_l[i] = usb_l[i] * cur_es;
                echo_in_r[i] = usb_r[i] * cur_es;
            }
        }
        m->usb_es_cur = cur_es;
    }

    if (ping_pong) {
        if (sir_dry) {
            for (size_t i = 0U; i < n; i++) echo_in_l[i] += sir_dry[i] * sir_g;
        }
        if (syn_dry) {
            for (size_t i = 0U; i < n; i++) echo_in_l[i] += syn_dry[i] * syn_g;
        }
        if (pad_echo) {
            for (size_t i = 0U; i < n; i++) echo_in_l[i] += pad_echo[i];
        }
    } else {
        if (sir_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = sir_dry[i] * sir_g;
                echo_in_l[i] += s;
                echo_in_r[i] += s;
            }
        }
        if (syn_dry) {
            for (size_t i = 0U; i < n; i++) {
                const float s = syn_dry[i] * syn_g;
                echo_in_l[i] += s;
                echo_in_r[i] += s;
            }
        }
        if (pad_echo) {
            for (size_t i = 0U; i < n; i++) {
                const float s = pad_echo[i];
                echo_in_l[i] += s;
                echo_in_r[i] += s;
            }
        }
    }
}

static __attribute__((noinline)) void mode2_mix_phaser_limit(mode2_fx_synth_t *m,
                                                             float pwet,
                                                             float *out_l,
                                                             float *out_r,
                                                             size_t n) {
    float cur_p = m->cur_pwet;
    tpt_fx2_process_block(&m->dsp->fx2, out_l, out_r, s_m2_phs_out_l, s_m2_phs_out_r, n);
    if (fabsf(cur_p - pwet) < 1e-5f) {
        cur_p = pwet;
        const float dry_w = 1.0f - cur_p;
        for (size_t i = 0U; i < n; i++) {
            out_l[i] = dsp_master_limit(out_l[i] * dry_w + s_m2_phs_out_l[i] * cur_p);
            out_r[i] = dsp_master_limit(out_r[i] * dry_w + s_m2_phs_out_r[i] * cur_p);
        }
    } else {
        for (size_t i = 0U; i < n; i++) {
            cur_p += (pwet - cur_p) * 0.008f;
            const float dry_w = 1.0f - cur_p;
            out_l[i] = dsp_master_limit(out_l[i] * dry_w + s_m2_phs_out_l[i] * cur_p);
            out_r[i] = dsp_master_limit(out_r[i] * dry_w + s_m2_phs_out_r[i] * cur_p);
        }
    }
    m->cur_pwet = cur_p;
}

static __attribute__((noinline)) void mode2_apply_limit_pair(float *out_l, float *out_r, size_t n) {
    for (size_t i = 0U; i < n; i++) {
        out_l[i] = dsp_master_limit(out_l[i]);
        out_r[i] = dsp_master_limit(out_r[i]);
    }
}

static __attribute__((noinline)) void mode2_sum_master(mode2_fx_synth_t *m,
                                                       const float *echo_l,
                                                       const float *echo_r,
                                                       float ewet,
                                                       float pwet,
                                                       bool phs_active,
                                                       float *out_l,
                                                       float *out_r,
                                                       size_t n) {
    float cur_e = m->cur_ewet;
    const bool steady_e = !echo_l || (fabsf(cur_e - ewet) < 1e-5f);

    /* Single-pass hot fast path when Phaser is off and echo wet is settled */
    if (!phs_active && steady_e) {
        m->cur_ewet = ewet;
        m->cur_pwet = pwet;
        if (echo_l) {
            for (size_t i = 0U; i < n; i++) {
                out_l[i] = dsp_master_limit(out_l[i] + echo_l[i] * ewet);
                out_r[i] = dsp_master_limit(out_r[i] + echo_r[i] * ewet);
            }
        } else {
            mode2_apply_limit_pair(out_l, out_r, n);
        }
        return;
    }

    if (echo_l) {
        if (steady_e) {
            cur_e = ewet;
            for (size_t i = 0U; i < n; i++) {
                out_l[i] += echo_l[i] * cur_e;
                out_r[i] += echo_r[i] * cur_e;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                cur_e += (ewet - cur_e) * 0.008f;
                out_l[i] += echo_l[i] * cur_e;
                out_r[i] += echo_r[i] * cur_e;
            }
        }
    } else {
        cur_e = ewet;
    }
    m->cur_ewet = cur_e;

    if (phs_active) {
        mode2_mix_phaser_limit(m, pwet, out_l, out_r, n);
    } else {
        m->cur_pwet = pwet;
        mode2_apply_limit_pair(out_l, out_r, n);
    }
}

static __attribute__((noinline)) void mode2_process_chunk(mode2_fx_synth_t *m,
                                                          bool usb_has_audio,
                                                          bool echo_en,
                                                          bool phs_en,
                                                          float usb_dry_g,
                                                          float usb_es,
                                                          float esend,
                                                          float ewet,
                                                          float pwet,
                                                          float *out_l,
                                                          float *out_r,
                                                          size_t n) {
    const bool sir_run = m->dsp->siren.gate || !m->dsp->siren.asleep;
    const bool syn_run = !m->dsp->synare.asleep;
    const bool pad_run = !m->dsp->pads.asleep;
    const bool any_src = usb_has_audio || sir_run || syn_run || pad_run;

    if (sir_run) {
        synth_njd_siren_process_block(&m->dsp->siren, s_m2_sir_dry, NULL, n);
    }
    if (syn_run) {
        synth_synare3_process_block(&m->dsp->synare, s_m2_syn_dry, NULL, n);
    }
    if (pad_run) {
        pad_lickshot_bank_process_block(&m->dsp->pads,
                                        s_m2_pad_dry,
                                        echo_en ? s_m2_pad_echo : NULL,
                                        NULL,
                                        n);
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_USB_IN)) {
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_USB_IN,
                                usb_has_audio ? s_m2_usb_l : NULL,
                                usb_has_audio ? s_m2_usb_r : NULL, n);
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_SYNTH)) {
        mode2_tap_synth_pcm(sir_run ? s_m2_sir_dry : NULL,
                            syn_run ? s_m2_syn_dry : NULL,
                            pad_run ? s_m2_pad_dry : NULL, n);
    }

    if (any_src) {
        mode2_mix_sources(m,
                          sir_run ? s_m2_sir_dry : NULL,
                          syn_run ? s_m2_syn_dry : NULL,
                          pad_run ? s_m2_pad_dry : NULL,
                          usb_has_audio ? s_m2_usb_l : NULL,
                          usb_has_audio ? s_m2_usb_r : NULL,
                          usb_dry_g,
                          out_l, out_r, n);
    } else {
        mode2_zero_fbuf(out_l, n);
        mode2_zero_fbuf(out_r, n);
    }

    bool echo_ran = false;
    if (echo_en && (any_src || !m->dsp->echo.asleep)) {
        if (any_src) {
            mode2_mix_echo_in(m,
                              sir_run ? s_m2_sir_dry : NULL,
                              syn_run ? s_m2_syn_dry : NULL,
                              pad_run ? s_m2_pad_echo : NULL,
                              usb_has_audio ? s_m2_usb_l : NULL,
                              usb_has_audio ? s_m2_usb_r : NULL,
                              esend, usb_es, m->ping_pong,
                              s_m2_echo_in_l, s_m2_echo_in_r, n);
            delay_varispeed_process_block(&m->dsp->echo, s_m2_echo_in_l, s_m2_echo_in_r,
                                          s_m2_echo_out_l, s_m2_echo_out_r, n);
        } else {
            delay_varispeed_process_block(&m->dsp->echo, NULL, NULL,
                                          s_m2_echo_out_l, s_m2_echo_out_r, n);
        }
        echo_ran = true;
    }
    if (hal_diag_pcm_is_recording(HAL_DIAG_PCM_TAP_ECHO_OUT)) {
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_ECHO_OUT,
                                echo_ran ? s_m2_echo_out_l : NULL,
                                echo_ran ? s_m2_echo_out_r : NULL, n);
    }

    const bool phs_active = phs_en && (any_src || echo_ran || !tpt_fx2_is_asleep(&m->dsp->fx2));
    mode2_sum_master(m,
                     echo_ran ? s_m2_echo_out_l : NULL,
                     echo_ran ? s_m2_echo_out_r : NULL,
                     ewet, pwet, phs_active,
                     out_l, out_r, n);
}

void mode2_process_block(mode2_fx_synth_t *m,
                         float *out_l,
                         float *out_r,
                         size_t frames) {
    if (!out_l || !out_r || frames == 0U) return;
    if (!m || !m->dsp) {
        mode2_zero_fbuf(out_l, frames);
        mode2_zero_fbuf(out_r, frames);
        return;
    }

    const bool uac_on    = hal_usbd_uac1_is_fading();
    bool usb_has_audio   = false;
    bool uac_pre_read    = false;
    if (uac_on) {
        size_t n_pre = (frames > MODE2_BLOCK_SCRATCH) ? MODE2_BLOCK_SCRATCH : frames;
        (void)hal_usbd_uac1_read_resampled(s_m2_usb_l, s_m2_usb_r, n_pre);
        uac_pre_read = true;
        float block_usb_peak = 0.0f;
        for (size_t i = 0U; i < n_pre; i += 4U) {
            float al = fabsf(s_m2_usb_l[i]);
            float ar = fabsf(s_m2_usb_r[i]);
            float a = (al > ar) ? al : ar;
            if (a > block_usb_peak) block_usb_peak = a;
        }
        if (block_usb_peak > 1e-6f) {
            m->usb_idle_blocks = 0U;
            m->usb_active_level = m->usb_active_level * 0.85f + block_usb_peak * 0.15f;
            usb_has_audio = true;
        } else if (m->usb_idle_blocks < 48U) {
            m->usb_idle_blocks++;
            m->usb_active_level = (m->usb_active_level > 1e-4f) ? (m->usb_active_level * 0.85f) : 0.0f;
            usb_has_audio = (m->usb_idle_blocks < 48U);
        } else {
            m->usb_active_level = (m->usb_active_level > 1e-4f) ? (m->usb_active_level * 0.85f) : 0.0f;
        }
    } else {
        m->usb_idle_blocks = 48U;
        m->usb_active_level = (m->usb_active_level > 1e-4f) ? (m->usb_active_level * 0.85f) : 0.0f;
    }

    const bool siren_on  = m->dsp->siren.gate || !m->dsp->siren.asleep;
    const bool synare_on = !m->dsp->synare.asleep;
    const bool pads_on   = !m->dsp->pads.asleep;
    const bool echo_en   = !m->fx_bypass && m->echo_enabled;
    const bool phs_en    = !m->fx_bypass && m->phaser_enabled && (m->phaser_wet > 0.005f);
    const bool echo_tail = echo_en && !m->dsp->echo.asleep;
    const bool phs_tail  = phs_en && !tpt_fx2_is_asleep(&m->dsp->fx2);

    /* Fast idle path (including digital-zero UAC1 bypass): keeps Echo & Phaser asleep */
    if (!usb_has_audio && !siren_on && !synare_on && !pads_on && !echo_tail && !phs_tail) {
        mode2_zero_fbuf(out_l, frames);
        mode2_zero_fbuf(out_r, frames);
        return;
    }

    const float usb_dry_g = m->usb_dry_level;
    const float usb_es    = m->usb_echo_send;
    const float esend     = m->echo_send;
    const float ewet      = echo_en ? m->echo_wet : 0.0f;
    const float pwet      = phs_en ? m->phaser_wet : 0.0f;

    size_t offset = 0U;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > MODE2_BLOCK_SCRATCH) n = MODE2_BLOCK_SCRATCH;

        if (uac_on) {
            if (uac_pre_read) {
                uac_pre_read = false;
            } else {
                (void)hal_usbd_uac1_read_resampled(s_m2_usb_l, s_m2_usb_r, n);
            }
        }
        mode2_process_chunk(m, usb_has_audio, echo_en, phs_en,
                            usb_dry_g, usb_es, esend, ewet, pwet,
                            out_l + offset, out_r + offset, n);
        offset += n;
    }
}

void mode2_fill_led_view(const mode2_fx_synth_t *m,
                         const button_ladder_events_t *ev,
                         const hal_charger_status_t *chg,
                         led_mode2_view_t *out_view) {
    if (!m || !out_view) return;
    memset(out_view, 0, sizeof(*out_view));
    out_view->page = (uint8_t)m->page;
    out_view->fx_bypass = m->fx_bypass;
    out_view->echo_enabled = m->echo_enabled;
    out_view->phaser_enabled = m->phaser_enabled;
    out_view->trs_enabled = m->trs_enabled;

    uint32_t now_ms = bsp_millis();
    if ((int32_t)(m->param_overlay_until_ms - now_ms) > 0) {
        out_view->param_overlay_active = true;
        out_view->param_overlay_pct = m->param_overlay_pct;
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t base = 16U;
        if (m->page == MODE2_PAGE_SIREN && i == (m->siren_preset & 3U)) {
            base = 120U;
        } else if (m->page == MODE2_PAGE_SYNARE && (i + 1U) == m->synare_last_mode) {
            base = 120U;
        }
        out_view->track_levels[i] = (m->track_flash[i] > base) ? m->track_flash[i] : base;
    }

    if (ev) {
        out_view->battery_overlay = ev->fn_battery_view;
        out_view->fn_hold_ms = ev->fn_hold_ms;
    }
    if (chg) {
        out_view->charger = *chg;
    }
}

void mode2_apply_ctrl_cmd(mode2_fx_synth_t *m,
                          const sp1_ctrl_cmd_t *cmd,
                          const float faders_norm[4],
                          uint32_t now_ms) {
    if (!m || !cmd) return;
    bool fx_dirty = false;
    switch ((sp1_ctrl_cmd_id_t)cmd->cmd_id) {
        case SP1_CTRL_SET_SIREN_PRESET: {
            uint8_t idx = (uint8_t)(cmd->val_u16 % SIREN_PRESET_COUNT);
            const siren_preset_t *p = &SIREN_PRESETS[idx];
            m->siren_preset = idx;
            m->siren_lfo_mode = p->mode;
            m->siren_wave = p->wave;
            m->siren_pitch = p->pitch;
            m->siren_rate = p->rate;
            m->siren_depth = p->depth;
            m->siren_tone = p->tone;
            m->siren_grit = p->grit;
            m->siren_battery = p->battery;
            mode2_apply_siren_params(m);
            break;
        }
        case SP1_CTRL_SET_SYNARE_PRESET:
            m->synare_last_mode = (uint8_t)(1U + (cmd->val_u16 & 3U));
            break;
        case SP1_CTRL_SET_ECHO_STYLE:
            m->echo_style = (uint8_t)(cmd->val_u16 & 3U);
            mode2_sync_echo_style(m);
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_TIME_NORM:
            m->echo_time_norm = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            m->param_overlay_pct = (uint8_t)(m->echo_time_norm * 100.0f + 0.5f);
            m->param_overlay_until_ms = now_ms + 700U;
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_FB_NORM:
            m->echo_fb_norm = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
            m->param_overlay_pct = (uint8_t)(m->echo_fb_norm * 100.0f + 0.5f);
            m->param_overlay_until_ms = now_ms + 700U;
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_WET_NORM:
            m->echo_wet = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.25f);
            m->param_overlay_pct = (uint8_t)dsp_clampf((m->echo_wet / 1.25f) * 100.0f, 0.0f, 100.0f);
            m->param_overlay_until_ms = now_ms + 700U;
            fx_dirty = true;
            break;
        case SP1_CTRL_SET_ECHO_SEND_NORM:
            if (cmd->arg0 == 0xFFU || cmd->arg0 == 0U) {
                m->echo_send = dsp_clampf((float)cmd->val_u16 * 0.001f, 0.0f, 1.0f);
                m->lick_echo_send = m->echo_send;
                m->param_overlay_pct = (uint8_t)(m->echo_send * 100.0f + 0.5f);
                m->param_overlay_until_ms = now_ms + 700U;
                mode2_apply_pad_bank_params(m);
            }
            break;
        case SP1_CTRL_SET_ECHO_ENABLE: {
            bool en = (cmd->val_u16 == 2U) ? !m->echo_enabled : (cmd->val_u16 != 0U);
            if (en != m->echo_enabled) {
                m->echo_enabled = en;
                hal_diag_log(en ? "M2 echo ON" : "M2 echo OFF");
                fx_dirty = true;
            }
            break;
        }
        case SP1_CTRL_SET_PHASER_ENABLE: {
            bool en = (cmd->val_u16 == 2U) ? !m->phaser_enabled : (cmd->val_u16 != 0U);
            if (en != m->phaser_enabled) {
                m->phaser_enabled = en;
                hal_diag_log(en ? "M2 phs ON" : "M2 phs OFF");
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
        case SP1_CTRL_SET_SUBPAGE:
            if (cmd->val_u16 < MODE2_PAGE_COUNT) {
                mode2_set_page(m, (mode2_page_t)cmd->val_u16);
            }
            break;
        case SP1_CTRL_ECHO_ERASE:
            if (m->dsp) {
                delay_varispeed_trigger_erase(&m->dsp->echo);
            }
            break;
        case SP1_CTRL_RESET_DEFAULTS:
            mode2_reset_defaults(m, faders_norm);
            break;
        default:
            break;
    }
    if (fx_dirty) {
        mode2_apply_fx_params(m);
    }
}
