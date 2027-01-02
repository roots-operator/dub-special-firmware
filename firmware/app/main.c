/*
 * (   (  ( dub+special )  )   ) — Unified SP-1 Bare-Metal Entry Point
 *
 * Boot-time mode selection (preserving native T1+T4 bootloader at 0x00000000):
 * - None / T1 / •• -> Mode 1: Dub Stem Deck + Varispeed Echo + Modal Spring + Gated Synth
 * - T2             -> Mode 2: Standalone FX & Sound Generator (Siren/Synare/Pads/Lickshot)
 * - T3             -> Mode 3: USB-MIDI 1.0 & TRS Type-A Controller (Unit A, Ch 1)
 * - T4             -> Mode 3: USB-MIDI 1.0 & TRS Type-A Controller (Unit B, Ch 2)
 * - Play           -> Mode 4: Mini 4-Way Reggae Sound-System Preamp
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_charger.h"
#include "../hal/hal_cybt_a2dp.h"
#include "../hal/hal_diag.h"
#include "../hal/hal_emmc.h"
#include "../hal/hal_leds.h"
#include "../hal/hal_nvs.h"
#include "../hal/hal_saadc.h"
#include "../hal/hal_trs_midi.h"
#include "../hal/hal_usbd_midi1.h"
#include "../hal/hal_usbd_msc.h"
#include "../hal/hal_usbd_uac1.h"
#include "../hal/midi_router.h"
#include "../hal/sp1_live_state.h"

#include "../modes/mode_dsp_rack.h"
#include "../modes/mode1_stem_deck.h"
#include "../modes/mode2_fx_synth.h"
#include "../modes/mode3_midi_controller.h"
#include "../modes/mode4_preamp.h"

#include "../ui/button_ladder.h"
#include "../ui/led_views.h"

typedef union {
    mode1_stem_deck_t       m1;
    mode2_fx_synth_t        m2;
    mode3_midi_controller_t m3;
    mode4_preamp_t          m4;
    uint8_t                 xfer[65536];
} app_mode_arena_t;

static sp1_dsp_rack_t    s_dsp;
static app_mode_arena_t  s_mode;
static button_ladder_t   s_btns;
static sp1_boot_choice_t s_boot_choice = SP1_BOOT_MODE4;
static volatile bool     s_fading_off  = false;
static volatile float    s_master_fade = 1.0f;

#define SP1_SOFT_BOOT_MAGIC 0x5350314DUL /* "SP1M" */
typedef struct {
    uint32_t magic;
    uint8_t  boot_choice;
    uint8_t  inv_boot_choice;
    uint16_t reserved;
} sp1_soft_boot_req_t;

#ifndef DUBSPECIAL_HOST_TEST
__attribute__((section(".noinit")))
#endif
static sp1_soft_boot_req_t s_soft_boot_req;

static float s_audio_buf_l[HAL_AUDIO_BLOCK_FRAMES];
static float s_audio_buf_r[HAL_AUDIO_BLOCK_FRAMES];
static float s_bt_gain_smooth = 1.0f;

static __attribute__((noinline)) SP1_DSP_HOT void app_audio_pack_i2s(int32_t *dst,
                               const float *buf_l,
                               const float *buf_r,
                               size_t n,
                               float target_bt_gain,
                               bool fading_off,
                               float *fade_io,
                               float *bt_gain_io) {
    float fade = *fade_io;
    float bt_g = *bt_gain_io;
    if (!fading_off &&
        fabsf(target_bt_gain - bt_g) < 1e-5f &&
        fabsf(fade - 1.0f) < 1e-5f) {
        const float scale = target_bt_gain * 8388607.0f;
        for (size_t i = 0U; i < n; i++) {
            /* 24-bit signed in bits[23:0] of 32-bit I2S word (nRF52840 PS 6.13.4.2) */
            dst[i * 2U + 0U] = dsp_f32_to_i24(buf_l[i], scale);
            dst[i * 2U + 1U] = dsp_f32_to_i24(buf_r[i], scale);
        }
        *bt_gain_io = target_bt_gain;
        return;
    }

    const float fade_step = 1.0f / (0.024f * (float)HAL_AUDIO_SAMPLE_RATE);
    const float bt_alpha = 1.0f / (0.004f * (float)HAL_AUDIO_SAMPLE_RATE);
    for (size_t i = 0U; i < n; i++) {
        if (fading_off && fade > 0.0f) {
            fade -= fade_step;
            if (fade < 0.0f) fade = 0.0f;
        }
        bt_g += (target_bt_gain - bt_g) * bt_alpha;
        const float scale = fade * bt_g * 8388607.0f;
        /* 24-bit signed in bits[23:0] of 32-bit I2S word (nRF52840 PS 6.13.4.2) */
        dst[i * 2U + 0U] = dsp_f32_to_i24(buf_l[i], scale);
        dst[i * 2U + 1U] = dsp_f32_to_i24(buf_r[i], scale);
    }
    *fade_io = fade;
    *bt_gain_io = bt_g;
}

static void app_audio_cb(int32_t *stereo_lr_out, size_t frames, void *user_ctx) {
    (void)user_ctx;
    if (!s_fading_off) {
        bool silent = false;
        if (s_boot_choice == SP1_BOOT_MODE1) {
            silent = mode1_is_silent(&s_mode.m1);
        } else if (s_boot_choice == SP1_BOOT_MODE2) {
            silent = mode2_is_silent(&s_mode.m2);
        } else if (s_boot_choice == SP1_BOOT_MODE4) {
            silent = mode4_is_silent(&s_mode.m4);
        } else {
            silent = true;
        }
        if (silent) {
            dsp_zero_words(stereo_lr_out, frames * 2U * sizeof(int32_t));
            if (s_boot_choice == SP1_BOOT_MODE1 || s_boot_choice == SP1_BOOT_MODE2) {
                hal_usbd_uac1_write_capture(NULL, NULL, frames);
            }
            return;
        }
    }

    float *buf_l = s_audio_buf_l;
    float *buf_r = s_audio_buf_r;

    size_t offset = 0U;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > HAL_AUDIO_BLOCK_FRAMES) {
            n = HAL_AUDIO_BLOCK_FRAMES;
        }

        if (s_boot_choice == SP1_BOOT_MODE1) {
            mode1_process_block(&s_mode.m1, buf_l, buf_r, n);
        } else if (s_boot_choice == SP1_BOOT_MODE2) {
            mode2_process_block(&s_mode.m2, buf_l, buf_r, n);
        } else if (s_boot_choice == SP1_BOOT_MODE4) {
            mode4_process_block(&s_mode.m4, buf_l, buf_r, n);
        } else {
            dsp_zero_words(buf_l, n * sizeof(float));
            dsp_zero_words(buf_r, n * sizeof(float));
        }

        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_I2S, buf_l, buf_r, n);
        if (s_boot_choice == SP1_BOOT_MODE1 || s_boot_choice == SP1_BOOT_MODE2) {
            hal_usbd_uac1_write_capture(buf_l, buf_r, n);
        }
        const float target_bt_gain = hal_audio_is_bt_out_muted()
                                         ? hal_audio_get_volume_gain()
                                         : 1.0f;
        float fade = s_master_fade;
        float bt_g = s_bt_gain_smooth;
        app_audio_pack_i2s(&stereo_lr_out[offset * 2U], buf_l, buf_r, n,
                           target_bt_gain, s_fading_off, &fade, &bt_g);
        s_master_fade = fade;
        s_bt_gain_smooth = bt_g;
        offset += n;
    }
}

static void perform_clean_shutdown(void) {
    s_fading_off = true;
    uint32_t t_start = bsp_millis();
    while ((uint32_t)(bsp_millis() - t_start) < 28U) {
        bsp_wdt_feed();
        (void)hal_audio_service();
    }
    hal_cybt_a2dp_power_off();
    hal_audio_stop();
    if (s_boot_choice != SP1_BOOT_MODE3_UNIT_A && s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
        (void)hal_audio_save_volume_nvs();
    }
    hal_trs_midi_set_enabled(false);
    hal_emmc_deinit();
    hal_leds_off();
    bsp_system_off();
}

static uint8_t bt_led_state_code(void) {
    cybt_a2dp_state_t st = hal_cybt_a2dp_get_state();
    if (st == CYBT_STATE_SCANNING) return 1U;
    if (st == CYBT_STATE_BOOTING || st == CYBT_STATE_CONNECTING) return 2U;
    if (st == CYBT_STATE_STREAMING) return 3U;
    return 0U;
}

static uint8_t live_mode_id_from_boot(sp1_boot_choice_t bc) {
    switch (bc) {
        case SP1_BOOT_MODE4:        return SP1_LIVE_MODE_PREAMP;
        case SP1_BOOT_MODE1:        return SP1_LIVE_MODE_STEMS;
        case SP1_BOOT_MODE2:        return SP1_LIVE_MODE_FX;
        case SP1_BOOT_MODE3_UNIT_A: return SP1_LIVE_MODE_MIDI_U1;
        case SP1_BOOT_MODE3_UNIT_B: return SP1_LIVE_MODE_MIDI_U2;
        default:                    return SP1_LIVE_MODE_PREAMP;
    }
}

static bool boot_choice_from_live_mode(uint8_t mode_id, sp1_boot_choice_t *out) {
    if (!out) return false;
    switch (mode_id) {
        case SP1_LIVE_MODE_PREAMP:  *out = SP1_BOOT_MODE4; return true;
        case SP1_LIVE_MODE_STEMS:   *out = SP1_BOOT_MODE1; return true;
        case SP1_LIVE_MODE_FX:      *out = SP1_BOOT_MODE2; return true;
        case SP1_LIVE_MODE_MIDI_U1: *out = SP1_BOOT_MODE3_UNIT_A; return true;
        case SP1_LIVE_MODE_MIDI_U2: *out = SP1_BOOT_MODE3_UNIT_B; return true;
        default:                    return false;
    }
}

static uint16_t app_charger_vbat_mv(uint16_t fallback_mv) {
    uint16_t ema = hal_saadc_read_vbat_mv();
    return (ema > 0U) ? ema : fallback_mv;
}

static void app_request_mode_switch(sp1_boot_choice_t target) {
    if (target == s_boot_choice) {
        return;
    }
    if (s_boot_choice != SP1_BOOT_MODE3_UNIT_A && s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
        (void)hal_audio_save_volume_nvs();
    }
    hal_emmc_stop_stream();
    hal_audio_stop();
    hal_trs_midi_set_enabled(false);
    hal_leds_off();

    s_soft_boot_req.magic = SP1_SOFT_BOOT_MAGIC;
    s_soft_boot_req.boot_choice = (uint8_t)target;
    s_soft_boot_req.inv_boot_choice = (uint8_t)~(uint8_t)target;
    s_soft_boot_req.reserved = 0U;
#ifndef DUBSPECIAL_HOST_TEST
    NRF_USBD->USBPULLUP = 0UL;
    bsp_delay_ms(30U);
    NVIC_SystemReset();
#endif
}

static uint8_t cpu_cyc_to_pct(uint32_t cyc) {
    /* 128 frames @ 48 kHz / 64 MHz = 170,666.67 cyc/block */
    uint32_t pct = (uint32_t)(((uint64_t)cyc * 100ULL + 85333ULL) / 170667ULL);
    return (pct > 255U) ? 255U : (uint8_t)pct;
}

static uint16_t norm_to_u16(float x, float max_val) {
    if (x < 0.0f) x = 0.0f;
    if (x > max_val) x = max_val;
    return (uint16_t)(x * 1000.0f + 0.5f);
}

static void app_build_live_packets(const hal_saadc_sample_t *sa,
                                   uint8_t seq,
                                   sp1_live_state_t *live,
                                   sp1_fx_params_t *fxp) {
    hal_diag_stats_t ds;
    hal_diag_snapshot(&ds);
    memset(live, 0, sizeof(*live));
    memset(fxp, 0, sizeof(*fxp));

    uint8_t mid = live_mode_id_from_boot(s_boot_choice);
    uint8_t mvol = hal_audio_get_volume();

    live->magic_ver = SP1_LIVE_MAGIC_VER;
    live->seq = seq;
    live->mode_id = mid;
    live->master_vol = mvol;
    if (sa) {
        for (uint8_t i = 0U; i < 4U; i++) {
            live->fader_raw[i] = sa->fader_raw[i];
        }
        live->buttons_mask = (uint16_t)(sa->buttons_mask & 0x03FFU);
        uint16_t vbat_ema = hal_saadc_read_vbat_mv();
        live->vbat_mv = (vbat_ema > 0U) ? vbat_ema : sa->vbat_mv;
    }
    hal_leds_get_all(live->leds);
    uint8_t bt_code = (s_boot_choice == SP1_BOOT_MODE3_UNIT_A ||
                       s_boot_choice == SP1_BOOT_MODE3_UNIT_B)
                          ? 0U
                          : bt_led_state_code();
    live->audio_bt_flags = (uint8_t)((ds.audio_flags & 0x3FU) | ((bt_code & 0x03U) << 6));
    live->song_idx = 0xFFU;
    live->cpu_avg_pct = cpu_cyc_to_pct(ds.i2s_cyc_avg);
    live->cpu_peak_pct = cpu_cyc_to_pct(ds.i2s_cyc_peak);

    fxp->magic_ver = SP1_FXP_MAGIC_VER;
    fxp->seq = seq;
    fxp->mode_id = mid;
    fxp->master_vol = mvol;
    fxp->echo_time_idx = 0xFFU;
    fxp->song_idx = 0xFFU;
    fxp->song_count = ds.emmc_song_count;
    fxp->uac1_vol_db = hal_usbd_uac1_get_vol_db();
    {
        hal_charger_status_t pwr;
        hal_charger_read_status(&pwr);
        fxp->power_flags = hal_charger_pack_power_flags(&pwr);
    }

    uint8_t src_flags = (uint8_t)(ds.emmc_flags & 0x0FU);
    uint8_t fx_flags = 0U;
    uint8_t send_mask = 0U;
    uint8_t subpage = 0U;
    uint8_t siren_p = 0U;
    uint8_t synare_p = 0U;
    uint8_t fxp_flags = 0U;

    if (s_boot_choice == SP1_BOOT_MODE4) {
        const mode4_preamp_t *m = &s_mode.m4;
        bool disk_on = mode4_is_disk_active(m);
        bool uac_on = hal_usbd_uac1_is_streaming();
        uint8_t act_src = disk_on ? SP1_LIVE_SRC_EMMC
                        : (uac_on ? SP1_LIVE_SRC_USB
                        : ((m->siren_gate || m->siren_latched) ? SP1_LIVE_SRC_SYNTH : SP1_LIVE_SRC_NONE));
        src_flags |= (uint8_t)((act_src & 0x03U) << SP1_LIVE_SRC_SHIFT);
        if (m->fx_page) src_flags |= SP1_LIVE_SRC_FX_PAGE;
        if (m->fx_bypass) { src_flags |= SP1_LIVE_SRC_FX_BYPASS; fxp_flags |= SP1_FXP_FLAG_FX_BYPASS; }
        for (uint8_t i = 0U; i < 4U; i++) {
            if (m->band_send_active[i]) send_mask |= (uint8_t)(1U << i);
            if (m->band_send_latch[i]) fxp->send_latch_mask |= (uint8_t)(1U << i);
        }
        if (send_mask != 0U || m->echo_warp_active || !delay_varispeed_is_asleep(&m->dsp->echo)) {
            fx_flags |= SP1_LIVE_FX_ECHO_ON;
            fxp_flags |= SP1_FXP_FLAG_ECHO_ON;
        }
        if (m->phaser_enabled) { fx_flags |= SP1_LIVE_FX_PHASER_ON; fxp_flags |= SP1_FXP_FLAG_PHASER_ON; }
        if (m->echo_warp_active) fx_flags |= SP1_LIVE_FX_WARP_ACTIVE;
        fx_flags |= (uint8_t)((m->echo_style & 0x03U) << SP1_LIVE_FX_ECHO_ST_SHIFT);
        if (m->siren_gate || m->siren_latched) fx_flags |= SP1_LIVE_FX_SIREN_ACTIVE;
        if (m->synth_to_echo) { fx_flags |= SP1_LIVE_FX_ROUTING; fxp_flags |= SP1_FXP_FLAG_ROUTING; }
        if (m->deck.playing) fxp_flags |= SP1_FXP_FLAG_PLAYING;
        siren_p = m->siren_preset;
        synare_p = m->synare_preset;
        subpage = m->fx_page ? 1U : 0U;
        live->song_idx = (emmc_album_is_valid(&m->deck.album) && m->deck.has_playable_song) ? (uint8_t)(m->deck.song_idx & 0xFFU) : 0xFFU;
        fxp->song_idx = live->song_idx;
        if (emmc_album_is_valid(&m->deck.album) && m->deck.has_playable_song) {
            uint32_t el = emmc_stream_deck_elapsed_seconds(&m->deck);
            uint32_t du = emmc_stream_deck_duration_seconds(&m->deck);
            fxp->track_elapsed_s = (el > 0xFFFFU) ? 0xFFFFU : (uint16_t)el;
            fxp->track_duration_s = (du > 0xFFFFU) ? 0xFFFFU : (uint16_t)du;
            fxp->track_codec_str = (uint8_t)((m->deck.active_codec & 0x0FU) |
                                             ((m->deck.album.active_meta.stream_count & 0x0FU) << 4));
            if (emmc_album_has_stems(&m->deck.album)) fxp->track_flags |= SP1_TRACK_FLAG_HAS_STEMS;
            if (m->deck.album.active_meta.flags & R1_SONG_FLAG_READONLY) fxp->track_flags |= SP1_TRACK_FLAG_READONLY;
            if (emmc_album_is_sp1f(&m->deck.album)) fxp->track_flags |= SP1_TRACK_FLAG_IS_SP1F;
        }
        fxp->echo_time_u16 = norm_to_u16(m->echo_time_norm, 1.0f);
        fxp->echo_fb_u16 = norm_to_u16((m->echo_fb - 0.15f) / (0.92f - 0.15f), 1.0f);
        fxp->echo_wet_u16 = norm_to_u16(m->echo_wet, 1.40f);
        fxp->echo_send_u16 = 1000U;
        fxp->phaser_wet_u16 = norm_to_u16(m->phaser_wet, 1.0f);
        fxp->echo_time_idx = m->echo_time_idx;
        fxp->echo_style = m->echo_style & 0x03U;
    } else if (s_boot_choice == SP1_BOOT_MODE1) {
        const mode1_stem_deck_t *m = &s_mode.m1;
        bool stems_on = mode1_is_stems_active(m);
        uint8_t act_src = stems_on ? SP1_LIVE_SRC_EMMC
                        : ((m->siren_gate || m->siren_latched) ? SP1_LIVE_SRC_SYNTH : SP1_LIVE_SRC_NONE);
        src_flags |= (uint8_t)((act_src & 0x03U) << SP1_LIVE_SRC_SHIFT);
        if (m->fx_page) src_flags |= SP1_LIVE_SRC_FX_PAGE;
        if (m->fx_bypass) { src_flags |= SP1_LIVE_SRC_FX_BYPASS; fxp_flags |= SP1_FXP_FLAG_FX_BYPASS; }
        send_mask = (uint8_t)((m->send_hold_mask | m->send_latch_mask) & 0x0FU);
        fxp->send_latch_mask = (uint8_t)(m->send_latch_mask & 0x0FU);
        if (send_mask != 0U || m->echo_warp_active || !delay_varispeed_is_asleep(&m->dsp->echo)) {
            fx_flags |= SP1_LIVE_FX_ECHO_ON;
            fxp_flags |= SP1_FXP_FLAG_ECHO_ON;
        }
        if (m->spring_enabled) { fx_flags |= SP1_LIVE_FX_PHASER_ON; fxp_flags |= SP1_FXP_FLAG_PHASER_ON; }
        if (m->echo_warp_active) fx_flags |= SP1_LIVE_FX_WARP_ACTIVE;
        fx_flags |= (uint8_t)((m->echo_style & 0x03U) << SP1_LIVE_FX_ECHO_ST_SHIFT);
        if (m->siren_gate || m->siren_latched) fx_flags |= SP1_LIVE_FX_SIREN_ACTIVE;
        if (m->post_fader_sends) { fx_flags |= SP1_LIVE_FX_ROUTING; fxp_flags |= SP1_FXP_FLAG_ROUTING; }
        if (m->trs_enabled) { fx_flags |= SP1_LIVE_FX_TRS_MIDI_ON; fxp_flags |= SP1_FXP_FLAG_TRS_ON; }
        if (m->deck.playing) fxp_flags |= SP1_FXP_FLAG_PLAYING;
        siren_p = m->siren_preset;
        synare_p = m->synare_preset;
        subpage = m->fx_page ? 1U : 0U;
        live->song_idx = (emmc_album_is_valid(&m->deck.album) && m->deck.has_playable_song) ? (uint8_t)(m->deck.song_idx & 0xFFU) : 0xFFU;
        fxp->song_idx = live->song_idx;
        if (emmc_album_has_stems(&m->deck.album)) {
            fxp->track_flags |= SP1_TRACK_FLAG_HAS_STEMS;
        } else {
            fxp->track_flags |= SP1_TRACK_FLAG_NO_STEMS;
        }
        if (emmc_album_is_valid(&m->deck.album) && m->deck.has_playable_song) {
            uint32_t el = emmc_stream_deck_elapsed_seconds(&m->deck);
            uint32_t du = emmc_stream_deck_duration_seconds(&m->deck);
            fxp->track_elapsed_s = (el > 0xFFFFU) ? 0xFFFFU : (uint16_t)el;
            fxp->track_duration_s = (du > 0xFFFFU) ? 0xFFFFU : (uint16_t)du;
            fxp->track_codec_str = (uint8_t)((m->deck.active_codec & 0x0FU) |
                                             ((m->deck.album.active_meta.stream_count & 0x0FU) << 4));
            if (m->deck.album.active_meta.flags & R1_SONG_FLAG_READONLY) fxp->track_flags |= SP1_TRACK_FLAG_READONLY;
            if (emmc_album_is_sp1f(&m->deck.album)) fxp->track_flags |= SP1_TRACK_FLAG_IS_SP1F;
        }
        fxp->echo_time_u16 = norm_to_u16(m->echo_time_norm, 1.0f);
        fxp->echo_fb_u16 = norm_to_u16(m->echo_fb_norm, 1.0f);
        fxp->echo_wet_u16 = norm_to_u16(m->echo_wet, 1.40f);
        fxp->echo_send_u16 = norm_to_u16(m->siren_echo_wet, 1.0f);
        fxp->phaser_wet_u16 = norm_to_u16(m->spring_wet, 1.0f);
        fxp->echo_time_idx = m->echo_time_idx;
        fxp->echo_style = m->echo_style & 0x03U;
    } else if (s_boot_choice == SP1_BOOT_MODE2) {
        const mode2_fx_synth_t *m = &s_mode.m2;
        bool uac_on = hal_usbd_uac1_is_streaming();
        uint8_t act_src = uac_on ? SP1_LIVE_SRC_USB : SP1_LIVE_SRC_SYNTH;
        src_flags |= (uint8_t)((act_src & 0x03U) << SP1_LIVE_SRC_SHIFT);
        if (m->fx_bypass) { src_flags |= SP1_LIVE_SRC_FX_BYPASS; fxp_flags |= SP1_FXP_FLAG_FX_BYPASS; }
        if (m->echo_enabled) { fx_flags |= SP1_LIVE_FX_ECHO_ON; fxp_flags |= SP1_FXP_FLAG_ECHO_ON; }
        if (m->phaser_enabled) { fx_flags |= SP1_LIVE_FX_PHASER_ON; fxp_flags |= SP1_FXP_FLAG_PHASER_ON; }
        if (m->echo_warp_active) fx_flags |= SP1_LIVE_FX_WARP_ACTIVE;
        fx_flags |= (uint8_t)((m->echo_style & 0x03U) << SP1_LIVE_FX_ECHO_ST_SHIFT);
        if (m->siren_latched) fx_flags |= SP1_LIVE_FX_SIREN_ACTIVE;
        if (m->trs_enabled) { fx_flags |= SP1_LIVE_FX_TRS_MIDI_ON; fxp_flags |= SP1_FXP_FLAG_TRS_ON; }
        siren_p = m->siren_preset;
        synare_p = (m->synare_last_mode > 0U) ? (uint8_t)(m->synare_last_mode - 1U) : 0U;
        subpage = (uint8_t)m->page;
        fxp->echo_time_u16 = norm_to_u16(m->echo_time_norm, 1.0f);
        fxp->echo_fb_u16 = norm_to_u16(m->echo_fb_norm, 1.0f);
        fxp->echo_wet_u16 = norm_to_u16(m->echo_wet, 1.25f);
        fxp->echo_send_u16 = norm_to_u16(m->echo_send, 1.0f);
        fxp->phaser_wet_u16 = norm_to_u16(m->phaser_wet, 1.0f);
        fxp->echo_style = m->echo_style & 0x03U;
    } else {
        const mode3_midi_controller_t *m = &s_mode.m3;
        fx_flags |= SP1_LIVE_FX_TRS_MIDI_ON;
        fxp_flags |= SP1_FXP_FLAG_TRS_ON;
        subpage = (uint8_t)(m->bank & 0x03U);
    }

    live->source_flags = src_flags;
    live->fx_flags = fx_flags;
    live->send_page = (uint8_t)((send_mask & 0x0FU) | ((subpage & 0x0FU) << 4));
    live->presets = (uint8_t)((siren_p & 0x0FU) | ((synare_p & 0x0FU) << 4));

    fxp->siren_preset = siren_p;
    fxp->synare_preset = synare_p;
    fxp->subpage = subpage;
    fxp->flags = fxp_flags;
}

#ifndef DUBSPECIAL_HOST_TEST
static void enforce_power_on_hold_3s(void) {
    uint32_t rr = hal_diag_get_resetreas();
    /* Gate ONLY SYSTEM_OFF GPIO wake (bit 16 OFF=1, bit 20 VBUS=0).
     * Never gate USB-C plug-in (VBUS/POR) or bootloader/software resets (SREQ). */
    if ((rr & (1UL << 16)) == 0UL || (rr & (1UL << 20)) != 0UL) {
        return;
    }
    uint8_t leds[SP1_LED_COUNT];
    uint8_t release_streak = 0U;
    for (uint32_t elapsed = 0U; elapsed < BTN_FN_POWER_ON_MS; elapsed += 20U) {
        bsp_wdt_feed();
        led_views_compute_power_chase(elapsed, true, leds);
        hal_leds_set_all(leds);
        if (bsp_gpio_read(SP1_PIN_BTN_FN)) { /* Active-LOW: HIGH means released */
            if (elapsed == 0U || ++release_streak >= 3U) {
                hal_leds_off();
                bsp_system_off();
            }
        } else {
            release_streak = 0U;
        }
        bsp_delay_ms(20U);
    }
}
#endif

static void app_enter_transfer_mode(void) {
    hal_emmc_stop_stream();
    hal_cybt_a2dp_power_off();
    hal_audio_stop();
    hal_trs_midi_set_enabled(false);
    if (!hal_emmc_is_ready()) {
        (void)hal_emmc_init();
    }
    hal_usbd_msc_run(s_mode.xfer, sizeof(s_mode.xfer));
}

static void app_fill_track_info_pkt(uint16_t sub_page, uint8_t out32[SP1_LIVE_PACKET_BYTES]) {
    sp1_track_info_pkt_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.magic_ver = SP1_TRACK_INFO_MAGIC_VER;
    pkt.sub_page = (uint8_t)(sub_page & 0xFFU);
    pkt.song_idx = 0xFFU;

    const emmc_stream_deck_t *d = NULL;
    if (s_boot_choice == SP1_BOOT_MODE4) {
        d = &s_mode.m4.deck;
    } else if (s_boot_choice == SP1_BOOT_MODE1) {
        d = &s_mode.m1.deck;
    }
    if (d && emmc_album_is_valid(&d->album)) {
        pkt.song_count = d->album.num_songs;
        if (d->has_playable_song) {
            pkt.song_idx = (uint8_t)(d->song_idx & 0xFFU);
            const emmc_active_track_meta_t *am = &d->album.active_meta;
            if (sub_page == 0U) {
                pkt.payload.meta.codec = am->codec;
                pkt.payload.meta.stream_count = am->stream_count;
                pkt.payload.meta.channels_per_str = am->channels_per_str;
                pkt.payload.meta.bits_per_sample = am->bits_per_sample;
                pkt.payload.meta.sample_rate = am->sample_rate;
                pkt.payload.meta.duration_ms = am->duration_ms;
                pkt.payload.meta.bpm_x100 = am->bpm_x100;
                pkt.payload.meta.flags = am->flags;
            } else if (sub_page == 1U) {
                memcpy(pkt.payload.text, am->title, sizeof(pkt.payload.text));
            } else if (sub_page == 2U) {
                memcpy(pkt.payload.text, am->artist, sizeof(pkt.payload.text));
            }
        }
    }
    memcpy(out32, &pkt, SP1_LIVE_PACKET_BYTES);
}

static bool app_live_state_changed(const sp1_live_state_t *cur,
                                   const sp1_live_state_t *prev) {
    if (cur->mode_id != prev->mode_id ||
        cur->master_vol != prev->master_vol ||
        cur->buttons_mask != prev->buttons_mask ||
        memcmp(cur->leds, prev->leds, sizeof(cur->leds)) != 0 ||
        cur->audio_bt_flags != prev->audio_bt_flags ||
        cur->source_flags != prev->source_flags ||
        cur->fx_flags != prev->fx_flags ||
        cur->send_page != prev->send_page ||
        cur->presets != prev->presets ||
        cur->song_idx != prev->song_idx ||
        cur->cpu_avg_pct != prev->cpu_avg_pct ||
        cur->cpu_peak_pct != prev->cpu_peak_pct) {
        return true;
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        int32_t df = (int32_t)cur->fader_raw[i] - (int32_t)prev->fader_raw[i];
        if (df < 0) df = -df;
        if (df >= 12) return true;
    }
    int32_t dv = (int32_t)cur->vbat_mv - (int32_t)prev->vbat_mv;
    if (dv < 0) dv = -dv;
    if (dv >= 15) return true;
    return false;
}

int main(void) {
    /* Enable BQ24232 charging (/CE LOW) immediately before drawing peripheral current */
    hal_charger_init();
    hal_leds_init();
    hal_saadc_init();
    hal_nvs_init();
    hal_charger_load_policy_nvs();
#ifndef DUBSPECIAL_HOST_TEST
    enforce_power_on_hold_3s();
#endif

    s_boot_choice = sp1_boot_select_mode();
    {
        /* Strictly one-shot soft-boot mode override from /studio (SREQ only; never overrides T1+T4 bootloader) */
        const uint32_t req_magic = s_soft_boot_req.magic;
        const uint8_t  req_choice = s_soft_boot_req.boot_choice;
        const uint8_t  req_inv = s_soft_boot_req.inv_boot_choice;
        s_soft_boot_req.magic = 0UL;
        if ((hal_diag_get_resetreas() & (1UL << 2)) != 0UL &&
            req_magic == SP1_SOFT_BOOT_MAGIC &&
            req_inv == (uint8_t)~req_choice &&
            req_choice >= (uint8_t)SP1_BOOT_MODE1 &&
            req_choice <= (uint8_t)SP1_BOOT_MODE4 &&
            s_boot_choice != SP1_BOOT_BOOTLOADER_RESERVED) {
            s_boot_choice = (sp1_boot_choice_t)req_choice;
            hal_diag_set_boot_info((uint8_t)s_boot_choice, 0U, 0U);
        }
    }
    if (s_boot_choice == SP1_BOOT_BOOTLOADER_RESERVED) {
        s_boot_choice = SP1_BOOT_MODE4;
    }
    if (s_boot_choice == SP1_BOOT_TRANSFER) {
        app_enter_transfer_mode();
    }

    led_views_show_boot_blocking(s_boot_choice);

    hal_usbd_unit_t init_unit = (s_boot_choice == SP1_BOOT_MODE3_UNIT_B)
                                    ? HAL_USBD_UNIT_B
                                    : HAL_USBD_UNIT_A;
    if (s_boot_choice == SP1_BOOT_MODE4) {
        /* UI M1: Playback-only UAC1 + explicit 10.14 feedback + WebHID (PID 0x5352) */
        hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_PLAYBACK_FB);
    } else if (s_boot_choice == SP1_BOOT_MODE1) {
        /* UI M2: Composite UAC1 Capture + USB-MIDI + WebHID (PID 0x5353, DS-17) */
        hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_CAPTURE_MIDI);
    } else if (s_boot_choice == SP1_BOOT_MODE2) {
        /* UI M3: Bidirectional Adaptive UAC1 Audio IN+OUT + WebHID (PID 0x5354, DS-06) */
        hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE);
    } else {
        hal_usbd_midi1_init(init_unit);
    }
    hal_trs_midi_init();
    if (s_boot_choice != SP1_BOOT_MODE2 && s_boot_choice != SP1_BOOT_MODE4) {
        midi_router_init();
    }

    if (s_boot_choice == SP1_BOOT_MODE1) {
        (void)hal_emmc_init();
        (void)hal_audio_init(app_audio_cb, NULL);
        (void)hal_audio_restore_volume_nvs(80U);
        hal_cybt_a2dp_init();
        mode1_init(&s_mode.m1, &s_dsp);
        {
            const hal_emmc_info_t *ei = hal_emmc_info();
            uint8_t eflags = 0U;
            if (ei->ready)                               eflags |= HAL_DIAG_EMMC_READY;
            if (ei->high_capacity)                       eflags |= HAL_DIAG_EMMC_HIGH_CAP;
            if (emmc_album_is_valid(&s_mode.m1.deck.album)) eflags |= HAL_DIAG_EMMC_ALBUM_VALID;
            if (s_mode.m1.deck.playing)                  eflags |= HAL_DIAG_EMMC_PLAYING;
            hal_diag_set_emmc_status(eflags, s_mode.m1.deck.album.num_songs);
            if (emmc_album_is_valid(&s_mode.m1.deck.album)) {
                hal_diag_log_kv("ALBUM songs", s_mode.m1.deck.album.num_songs);
            } else {
                hal_diag_log("ALBUM none");
            }
        }
        hal_audio_start();
        hal_diag_log("M1 ready");
    } else if (s_boot_choice == SP1_BOOT_MODE2) {
        (void)hal_audio_init(app_audio_cb, NULL);
        (void)hal_audio_restore_volume_nvs(80U);
        hal_cybt_a2dp_init();
        mode2_init(&s_mode.m2, &s_dsp);
        hal_audio_start();
        hal_diag_log("M2 ready");
    } else if (s_boot_choice == SP1_BOOT_MODE4) {
        (void)hal_emmc_init();
        (void)hal_audio_init(app_audio_cb, NULL);
        (void)hal_audio_restore_volume_nvs(80U);
        hal_cybt_a2dp_init();
        mode4_init(&s_mode.m4, &s_dsp);
        {
            const hal_emmc_info_t *ei = hal_emmc_info();
            uint8_t eflags = 0U;
            if (ei->ready)                               eflags |= HAL_DIAG_EMMC_READY;
            if (ei->high_capacity)                       eflags |= HAL_DIAG_EMMC_HIGH_CAP;
            if (emmc_album_is_valid(&s_mode.m4.deck.album)) eflags |= HAL_DIAG_EMMC_ALBUM_VALID;
            if (s_mode.m4.deck.playing)                  eflags |= HAL_DIAG_EMMC_PLAYING;
            hal_diag_set_emmc_status(eflags, s_mode.m4.deck.album.num_songs);
            if (emmc_album_is_valid(&s_mode.m4.deck.album)) {
                hal_diag_log_kv("ALBUM songs", s_mode.m4.deck.album.num_songs);
            } else {
                hal_diag_log("ALBUM none");
            }
        }
        hal_audio_start();
        hal_diag_log("M4 ready");
    } else {
        /* Mode 3 (UI M4): pure MIDI controller — leave 3.072 MHz osc, CS42L42, and TAS2505
         * in hardware reset (bsp_early_init default) to save battery power. Right 3.5mm TRS
         * MIDI jack (P0.20/P0.23) is wired separately from CS42L42 per timknapen/SP-1-dev. */
        bool boot_override = (s_boot_choice == SP1_BOOT_MODE3_UNIT_A ||
                              s_boot_choice == SP1_BOOT_MODE3_UNIT_B);
        mode3_init(&s_mode.m3, boot_override, init_unit);
        hal_diag_log("M3 ready");
    }

    uint32_t now = bsp_millis();
    button_ladder_init(&s_btns, now);
    {
        hal_saadc_sample_t init_sa;
        if (hal_saadc_scan(&init_sa) && init_sa.buttons_mask != 0U) {
            button_ladder_seed_held(&s_btns, init_sa.buttons_mask, now);
        }
    }

    uint32_t last_poll_ms = now;
    uint32_t last_scan_ms = now;
    uint32_t last_led_ms = now;
    uint32_t last_chg_ms = now;
    uint32_t last_jack_ms = now;
    uint8_t  last_vol = hal_audio_get_volume();
    bool     vol_dirty = false;
    uint32_t vol_dirty_ts = 0U;
    uint32_t vol_overlay_until = 0U;
    uint32_t last_m1_starve = 0U;
    uint32_t last_starve_log_ms = 0U;
    uint32_t dfu_hold_start = 0U;
    bool dfu_was_held = false;
    hal_charger_status_t chg_status;
    hal_charger_read_status(&chg_status);

    button_ladder_events_t ev;
    memset(&ev, 0, sizeof(ev));
    hal_saadc_sample_t last_sa;
    memset(&last_sa, 0, sizeof(last_sa));
    uint8_t  live_seq = 0U;
    uint8_t  last_live_pkt[SP1_LIVE_PACKET_BYTES];
    memset(last_live_pkt, 0, sizeof(last_live_pkt));
    uint32_t last_live_tx_ms = now;
    bool     live_force_tx = true;

    for (;;) {
        const bool audio_did_work = hal_audio_service();
        now = bsp_millis();
        const bool poll_tick = (now != last_poll_ms);
        if (poll_tick) {
            last_poll_ms = now;
            bsp_wdt_feed();
        }
        bool io_did_work = false;
        if (s_boot_choice == SP1_BOOT_MODE1 ||
            s_boot_choice == SP1_BOOT_MODE2 ||
            s_boot_choice == SP1_BOOT_MODE4) {
            if (poll_tick) {
                hal_usbd_uac1_poll();
                hal_cybt_a2dp_poll(now);
            }
            if (s_boot_choice == SP1_BOOT_MODE1) {
                midi_router_poll();
                if (poll_tick || s_mode.m1.deck.playing || wheel_up_needs_emmc_prime(&s_dsp.wheel_up)) {
                    io_did_work = mode1_service_io(&s_mode.m1);
                }
            } else if (s_boot_choice == SP1_BOOT_MODE4) {
                if (poll_tick || s_mode.m4.deck.playing || wheel_up_needs_emmc_prime(&s_dsp.wheel_up)) {
                    io_did_work = mode4_service_io(&s_mode.m4);
                }
            }
        } else {
            midi_router_poll();
        }
        if ((uint32_t)(now - last_chg_ms) >= 500U) {
            last_chg_ms = now;
            bool usb_active = (s_boot_choice == SP1_BOOT_MODE1 ||
                               s_boot_choice == SP1_BOOT_MODE2 ||
                               s_boot_choice == SP1_BOOT_MODE4)
                                  ? hal_usbd_uac1_is_active()
                                  : ((s_boot_choice == SP1_BOOT_MODE3_UNIT_A ||
                                      s_boot_choice == SP1_BOOT_MODE3_UNIT_B)
                                         ? hal_usbd_midi1_is_configured()
                                         : false);
            hal_charger_service(app_charger_vbat_mv(last_sa.vbat_mv > 0U ? last_sa.vbat_mv : chg_status.vbat_mv), usb_active);
            hal_charger_read_status(&chg_status);
        }
        if ((s_boot_choice == SP1_BOOT_MODE1 ||
             s_boot_choice == SP1_BOOT_MODE2 ||
             s_boot_choice == SP1_BOOT_MODE4) &&
            (uint32_t)(now - last_jack_ms) >= 250U) {
            last_jack_ms = now;
            (void)hal_audio_service();
            hal_audio_poll_jack();
        }

        if ((uint32_t)(now - last_scan_ms) >= 4U) {
            last_scan_ms = now;
            hal_saadc_start_async();
        }
        {
            hal_saadc_sample_t sa;
            if (hal_saadc_poll_async(&sa)) {
                last_sa = sa;
                hal_diag_update_saadc(sa.ladder1_raw,
                                      sa.ladder2_raw,
                                      sa.fader_raw,
                                      sa.buttons_mask,
                                      sa.vbat_mv);
                if (s_boot_choice == SP1_BOOT_MODE1) {
                    const hal_emmc_info_t *ei = hal_emmc_info();
                    uint8_t eflags = 0U;
                    if (ei->ready)                               eflags |= HAL_DIAG_EMMC_READY;
                    if (ei->high_capacity)                       eflags |= HAL_DIAG_EMMC_HIGH_CAP;
                    if (emmc_album_is_valid(&s_mode.m1.deck.album)) eflags |= HAL_DIAG_EMMC_ALBUM_VALID;
                    if (s_mode.m1.deck.playing)                  eflags |= HAL_DIAG_EMMC_PLAYING;
                    hal_diag_set_emmc_status(eflags, s_mode.m1.deck.album.num_songs);
                    hal_diag_set_uac1_fill((uint16_t)(s_mode.m1.deck.ring_head - s_mode.m1.deck.ring_tail));
                    if (s_mode.m1.deck.ring_starve_count != last_m1_starve &&
                        (uint32_t)(now - last_starve_log_ms) >= 1000U) {
                        last_m1_starve = s_mode.m1.deck.ring_starve_count;
                        last_starve_log_ms = now;
                        hal_diag_log_kv("M1 starve", last_m1_starve);
                    }
                } else if (s_boot_choice == SP1_BOOT_MODE2 || s_boot_choice == SP1_BOOT_MODE4) {
                    hal_diag_set_uac1_fill((uint16_t)hal_usbd_uac1_get_ring_fill());
                    if (s_boot_choice == SP1_BOOT_MODE4) {
                        const hal_emmc_info_t *ei = hal_emmc_info();
                        uint8_t eflags = 0U;
                        if (ei->ready)                               eflags |= HAL_DIAG_EMMC_READY;
                        if (ei->high_capacity)                       eflags |= HAL_DIAG_EMMC_HIGH_CAP;
                        if (emmc_album_is_valid(&s_mode.m4.deck.album)) eflags |= HAL_DIAG_EMMC_ALBUM_VALID;
                        if (s_mode.m4.deck.playing)                  eflags |= HAL_DIAG_EMMC_PLAYING;
                        hal_diag_set_emmc_status(eflags, s_mode.m4.deck.album.num_songs);
                        if (s_mode.m4.deck.ring_starve_count != last_m1_starve &&
                            (uint32_t)(now - last_starve_log_ms) >= 1000U) {
                            last_m1_starve = s_mode.m4.deck.ring_starve_count;
                            last_starve_log_ms = now;
                            hal_diag_log_kv("M4 starve", last_m1_starve);
                        }
                    }
                }
                button_ladder_update(&s_btns, sa.buttons_mask, now, &ev);
                /* Failsafe recovery: hold T1 + T4 for 1.2 s -> reboot into bootloader */
                bool dfu_held = (sa.buttons_mask & (SP1_BTN_T1 | SP1_BTN_T4)) ==
                                (SP1_BTN_T1 | SP1_BTN_T4);
                if (dfu_held) {
                    if (!dfu_was_held) {
                        dfu_hold_start = now;
                        dfu_was_held = true;
                    } else if ((uint32_t)(now - dfu_hold_start) >= 1200U) {
                        uint8_t cue[SP1_LED_COUNT] = { 240U, 240U, 240U, 240U, 0U, 0U, 0U, 0U };
                        hal_leds_set_all(cue);
                        hal_audio_stop();
                        if (s_boot_choice != SP1_BOOT_MODE3_UNIT_A &&
                            s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
                            (void)hal_audio_save_volume_nvs();
                        }
#ifndef DUBSPECIAL_HOST_TEST
                        NRF_USBD->USBPULLUP = 0UL;
                        bsp_delay_ms(20U);
#endif
                        bsp_enter_dfu();
                    }
                } else {
                    dfu_was_held = false;
                }
                if (ev.system_off_requested) {
                    perform_clean_shutdown();
                }

                if (s_boot_choice == SP1_BOOT_MODE1 ||
                    s_boot_choice == SP1_BOOT_MODE2 ||
                    s_boot_choice == SP1_BOOT_MODE4) {
                    if (ev.vol_combo_short_release) {
                        hal_cybt_a2dp_toggle(now);
                    }
                    if (ev.vol_combo_long_fired) {
                        hal_cybt_a2dp_start_pair_scan(now);
                    }
                }

                if (s_boot_choice == SP1_BOOT_MODE1) {
                    mode1_handle_controls(&s_mode.m1, &ev, sa.fader_norm, now);
                } else if (s_boot_choice == SP1_BOOT_MODE2) {
                    mode2_handle_controls(&s_mode.m2, &ev, sa.fader_norm);
                } else if (s_boot_choice == SP1_BOOT_MODE4) {
                    mode4_handle_controls(&s_mode.m4, &ev, sa.fader_norm, now);
                } else {
                    mode3_handle_controls(&s_mode.m3, &ev, sa.fader_norm, now);
                }
                if (s_boot_choice != SP1_BOOT_MODE3_UNIT_A && s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
                    uint8_t cur_vol = hal_audio_get_volume();
                    if (cur_vol != last_vol) {
                        last_vol = cur_vol;
                        vol_dirty = true;
                        vol_dirty_ts = now;
                        vol_overlay_until = now + 500U;
                    }
                    if (vol_dirty && (uint32_t)(now - vol_dirty_ts) >= 1500U) {
                        (void)hal_audio_save_volume_nvs();
                        vol_dirty = false;
                    }
                }
            }
            (void)hal_audio_service();
        }

        /* Drain bidirectional host control commands (EP2 OUT 0x02 / EP0 0xD8) in main() */
        {
            sp1_ctrl_cmd_t cmd;
            while (sp1_ctrl_queue_pop(&cmd)) {
                if (cmd.cmd_id == SP1_CTRL_ENTER_TRANSFER) {
                    if (cmd.val_u16 == SP1_TRANSFER_ENTER_MAGIC) {
                        app_enter_transfer_mode();
                    }
                    continue;
                }
                if (cmd.cmd_id == SP1_CTRL_SELECT_FEATURE_PAGE) {
                    if (cmd.arg0 == SP1_FEATURE_PAGE_FX) {
                        sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_FX, NULL);
                    } else if (cmd.arg0 == SP1_FEATURE_PAGE_TRACK) {
                        uint8_t dpkt[SP1_LIVE_PACKET_BYTES];
                        app_fill_track_info_pkt(cmd.val_u16, dpkt);
                        sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_TRACK, dpkt);
                    } else {
                        uint8_t dpkt[SP1_LIVE_PACKET_BYTES];
                        hal_diag_fill_feature_page(cmd.arg0, cmd.val_u16, dpkt);
                        sp1_live_state_set_feature_page(cmd.arg0, dpkt);
                    }
                    continue;
                }
                if (cmd.cmd_id == SP1_CTRL_CLEAR_DIAG) {
                    hal_diag_clear(cmd.arg0 == 1U);
                    uint8_t cur_page = sp1_live_state_get_feature_page();
                    if (cur_page != SP1_FEATURE_PAGE_FX) {
                        uint8_t dpkt[SP1_LIVE_PACKET_BYTES];
                        hal_diag_fill_feature_page(cur_page, 0U, dpkt);
                        sp1_live_state_set_feature_page(cur_page, dpkt);
                    }
                    live_force_tx = true;
                    continue;
                }
                if (cmd.cmd_id == SP1_CTRL_SWITCH_MODE) {
                    if ((cmd.val_u16 & SP1_SWITCH_MODE_MAGIC_MASK) == SP1_SWITCH_MODE_MAGIC_PREFIX) {
                        sp1_boot_choice_t target = SP1_BOOT_MODE4;
                        if (boot_choice_from_live_mode((uint8_t)(cmd.val_u16 & 0xFFU), &target)) {
                            app_request_mode_switch(target);
                        }
                    }
                    continue;
                }
                if (cmd.cmd_id == SP1_CTRL_SET_CHARGE_POLICY) {
                    if (hal_charger_set_policy((hal_charge_policy_t)cmd.val_u16, true)) {
                        bool usb_active = (s_boot_choice == SP1_BOOT_MODE1 ||
                                           s_boot_choice == SP1_BOOT_MODE2 ||
                                           s_boot_choice == SP1_BOOT_MODE4)
                                              ? hal_usbd_uac1_is_active()
                                              : ((s_boot_choice == SP1_BOOT_MODE3_UNIT_A ||
                                                  s_boot_choice == SP1_BOOT_MODE3_UNIT_B)
                                                     ? hal_usbd_midi1_is_configured()
                                                     : false);
                        hal_charger_service(app_charger_vbat_mv(last_sa.vbat_mv > 0U ? last_sa.vbat_mv : chg_status.vbat_mv), usb_active);
                        hal_charger_read_status(&chg_status);
                        live_force_tx = true;
                    }
                    continue;
                }
                if (cmd.cmd_id == SP1_CTRL_SET_MASTER_VOL) {
                    if (s_boot_choice != SP1_BOOT_MODE3_UNIT_A &&
                        s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
                        uint8_t nv = (cmd.val_u16 > 100U) ? 100U : (uint8_t)cmd.val_u16;
                        hal_audio_set_volume(nv);
                        if (nv != last_vol) {
                            last_vol = nv;
                            vol_dirty = true;
                            vol_dirty_ts = now;
                            vol_overlay_until = now + 500U;
                        }
                    }
                } else if (s_boot_choice == SP1_BOOT_MODE4) {
                    mode4_apply_ctrl_cmd(&s_mode.m4, &cmd, now);
                } else if (s_boot_choice == SP1_BOOT_MODE1) {
                    mode1_apply_ctrl_cmd(&s_mode.m1, &cmd, now);
                } else if (s_boot_choice == SP1_BOOT_MODE2) {
                    mode2_apply_ctrl_cmd(&s_mode.m2, &cmd, last_sa.fader_norm, now);
                } else {
                    mode3_apply_ctrl_cmd(&s_mode.m3, &cmd);
                }
                live_force_tx = true;
            }
        }

        if ((uint32_t)(now - last_led_ms) >= 16U) {
            last_led_ms = now;
            if (s_boot_choice == SP1_BOOT_MODE1) {
                led_mode1_view_t lv;
                mode1_fill_led_view(&s_mode.m1, &ev, &chg_status, now, &lv);
                lv.bt_state = bt_led_state_code();
                led_views_render_mode1(&lv, now);
            } else if (s_boot_choice == SP1_BOOT_MODE2) {
                led_mode2_view_t lv;
                mode2_fill_led_view(&s_mode.m2, &ev, &chg_status, &lv);
                lv.bt_state = bt_led_state_code();
                led_views_render_mode2(&lv, now);
            } else if (s_boot_choice == SP1_BOOT_MODE4) {
                led_mode4_view_t lv;
                mode4_fill_led_view(&s_mode.m4, &ev, &chg_status, now, &lv);
                lv.bt_state = bt_led_state_code();
                led_views_render_mode4(&lv, now);
            } else {
                led_mode3_view_t lv;
                mode3_fill_led_view(&s_mode.m3, &ev, &chg_status, &lv);
                led_views_render_mode3(&lv, now);
            }
            if ((int32_t)(vol_overlay_until - now) > 0 &&
                ev.fn_hold_ms < 350U &&
                !ev.fn_battery_view &&
                (ev.pressed_mask & SP1_BTN_FN) == 0U &&
                s_boot_choice != SP1_BOOT_MODE3_UNIT_A &&
                s_boot_choice != SP1_BOOT_MODE3_UNIT_B) {
                uint8_t v = hal_audio_get_volume();
                uint8_t vleds[4];
                for (uint8_t i = 0U; i < 4U; i++) {
                    uint8_t seg_lo = (uint8_t)(i * 25U);
                    uint8_t level = 0U;
                    if (v >= (uint8_t)(seg_lo + 25U)) {
                        level = 240U;
                    } else if (v > seg_lo) {
                        level = (uint8_t)(((uint32_t)(v - seg_lo) * 240U) / 25U);
                    }
                    vleds[i] = level;
                }
                hal_leds_set_track(vleds);
            }
            /* Publish 32-byte transport-agnostic live telemetry (NEVER in I2S_IRQHandler) */
            {
                sp1_live_state_t live;
                sp1_fx_params_t fxp;
                app_build_live_packets(&last_sa, live_seq, &live, &fxp);
                sp1_live_state_publish(&live, &fxp);
                sp1_live_state_t prev_live;
                memcpy(&prev_live, last_live_pkt, SP1_LIVE_PACKET_BYTES);
                bool changed = app_live_state_changed(&live, &prev_live);
                bool heartbeat = (uint32_t)(now - last_live_tx_ms) >= 250U;
                if (changed || heartbeat || live_force_tx) {
                    live_seq++;
                    live.seq = live_seq;
                    fxp.seq = live_seq;
                    sp1_live_state_publish(&live, &fxp);
                    memcpy(last_live_pkt, &live, SP1_LIVE_PACKET_BYTES);
                    last_live_tx_ms = now;
                    live_force_tx = false;
                    if (s_boot_choice == SP1_BOOT_MODE1 ||
                        s_boot_choice == SP1_BOOT_MODE2 ||
                        s_boot_choice == SP1_BOOT_MODE4) {
                        (void)hal_usbd_uac1_hid_send((const uint8_t *)&live);
                    } else {
                        (void)hal_usbd_midi1_hid_send((const uint8_t *)&live);
                    }
                }
            }
        }
        /* bsp_millis() now runs on LFCLK-backed RTC1 (stays live across __WFI()).
         * Sleep strictly when idle (no audio work, no active eMMC/wheel-up refill,
         * and same millisecond tick). Wake latency is instant on I2S/USBD/SAADC/RTC1 IRQ. */
#ifndef DUBSPECIAL_HOST_TEST
        {
            const bool wu_prime =
                (s_boot_choice == SP1_BOOT_MODE1 || s_boot_choice == SP1_BOOT_MODE4) &&
                wheel_up_needs_emmc_prime(&s_dsp.wheel_up);
            if (bsp_rtc_is_active() && !audio_did_work && !io_did_work && !wu_prime &&
                !hal_audio_needs_fill() && bsp_millis() == now) {
                __WFI();
            }
        }
#endif
    }
}
