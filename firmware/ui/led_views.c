/*
 * (   (  ( dub+special )  )   ) — PWM2 & PWM3 LED View Renderer
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "led_views.h"
#include "../bsp/bsp_sp1.h"
#include <string.h>

static uint8_t tri_pulse(uint32_t now_ms, uint32_t period_ms, uint8_t lo, uint8_t hi) {
    if (period_ms == 0U) return hi;
    uint32_t half = period_ms / 2U;
    if (half == 0U) return hi;
    uint32_t pos = now_ms % period_ms;
    uint32_t norm = (pos < half) ? ((pos * 255U) / half) : (((period_ms - pos) * 255U) / half);
    return (uint8_t)(lo + ((norm * (uint32_t)(hi - lo)) / 255U));
}

void led_views_compute_boot(sp1_boot_choice_t choice,
                            uint32_t elapsed_ms,
                            uint8_t out_leds[SP1_LED_COUNT]) {
    if (!out_leds) return;
    memset(out_leds, 0, SP1_LED_COUNT);

    if (choice == SP1_BOOT_BOOTLOADER_RESERVED) {
        out_leds[SP1_LED_TRACK_1] = 240U;
        return;
    }

    if (choice == SP1_BOOT_MODE3_UNIT_B) {
        /* Mode 4 MIDI Unit 2: right two Play LEDs flash 3x then solid */
        bool on = (elapsed_ms >= 360U) || ((elapsed_ms % 120U) < 60U);
        uint8_t val = on ? 240U : 0U;
        out_leds[SP1_LED_PLAY_3] = val;
        out_leds[SP1_LED_PLAY_4] = val;
        return;
    }

    uint8_t idx = SP1_LED_PLAY_1; /* SP1_BOOT_MODE4 = Mode 1 Preamp */
    if (choice == SP1_BOOT_MODE1) idx = SP1_LED_PLAY_2;            /* Mode 2 Stems */
    else if (choice == SP1_BOOT_MODE2) idx = SP1_LED_PLAY_3;       /* Mode 3 FX Unit */
    else if (choice == SP1_BOOT_MODE3_UNIT_A) idx = SP1_LED_PLAY_4;/* Mode 4 MIDI Unit 1 */

    /* 3 flashes in first 360 ms (60 ms on, 60 ms off), then solid */
    bool on = (elapsed_ms >= 360U) || ((elapsed_ms % 120U) < 60U);
    out_leds[idx] = on ? 240U : 0U;
}

void led_views_show_boot_blocking(sp1_boot_choice_t choice) {
    uint8_t leds[SP1_LED_COUNT];
    for (uint32_t t = 0U; t <= 500U; t += 20U) {
        led_views_compute_boot(choice, t, leds);
        hal_leds_set_all(leds);
        bsp_delay_ms(20U);
    }
}

void led_views_compute_battery_bar(const hal_charger_status_t *chg,
                                   uint32_t now_ms,
                                   uint8_t out_track[4]) {
    if (!out_track) return;
    uint8_t pct = chg ? chg->battery_pct : 0U;
    bool charging = chg ? chg->charging : false;
    uint8_t pulse = tri_pulse(now_ms, 600U, 40U, 255U);

    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t seg_lo = (uint8_t)(i * 25U);
        uint8_t seg_hi = (uint8_t)((i + 1U) * 25U);
        if (pct >= seg_hi) {
            out_track[i] = 220U;
        } else if (pct > seg_lo) {
            uint8_t frac = (uint8_t)(((uint32_t)(pct - seg_lo) * 220U) / 25U);
            out_track[i] = charging ? pulse : ((frac < 40U) ? 40U : frac);
        } else {
            out_track[i] = (i == 0U && pct <= 25U && charging) ? pulse : 0U;
        }
    }
}

void led_views_compute_power_chase(uint32_t elapsed_ms,
                                   bool power_on,
                                   uint8_t out_leds[SP1_LED_COUNT]) {
    if (!out_leds) return;
    memset(out_leds, 0, SP1_LED_COUNT);
    uint8_t raw_step = (uint8_t)((elapsed_ms / 110U) & 3U);
    uint8_t head = power_on ? raw_step : (uint8_t)(3U - raw_step);
    uint8_t tail = power_on ? (uint8_t)((head + 3U) & 3U) : (uint8_t)((head + 1U) & 3U);
    out_leds[SP1_LED_PLAY_1 + head] = 255U;
    out_leds[SP1_LED_PLAY_1 + tail] = 55U;
}

static void apply_fn_poweroff_warning(uint8_t leds[SP1_LED_COUNT], uint32_t fn_hold_ms, uint32_t now_ms) {
    (void)now_ms;
    if (fn_hold_ms >= 350U) {
        uint8_t chase[SP1_LED_COUNT];
        led_views_compute_power_chase(fn_hold_ms - 350U, false, chase);
        for (uint8_t i = 0U; i < 4U; i++) {
            leds[SP1_LED_PLAY_1 + i] = chase[SP1_LED_PLAY_1 + i];
        }
    }
}

static void apply_low_batt_warning(uint8_t leds[SP1_LED_COUNT],
                                   const hal_charger_status_t *chg,
                                   bool battery_overlay,
                                   uint32_t now_ms) {
    if (!battery_overlay && chg && !chg->charging &&
        chg->battery_pct > 0U && chg->battery_pct <= 15U) {
        if ((now_ms % 260U) < 130U) {
            leds[SP1_LED_TRACK_1] = 255U;
        } else {
            leds[SP1_LED_TRACK_1] = 0U;
        }
    }
}

static void apply_bt_overlay(uint8_t leds[SP1_LED_COUNT], uint8_t bt_state, uint32_t now_ms) {
    if (bt_state == 1U) {
        /* Scanning: fast chase across PLAY1..4 */
        uint8_t chase = (uint8_t)((now_ms / 90U) & 3U);
        for (uint8_t i = 0U; i < 4U; i++) {
            leds[SP1_LED_PLAY_1 + i] = (i == chase) ? 255U : 16U;
        }
    } else if (bt_state == 2U) {
        /* Connecting: slow blink on right two PLAY LEDs */
        bool on = ((now_ms % 500U) < 250U);
        leds[SP1_LED_PLAY_3] = on ? 220U : 16U;
        leds[SP1_LED_PLAY_4] = on ? 220U : 16U;
    } else if (bt_state == 3U) {
        /* Streaming: calm slow breathing accent on PLAY4 if not brighter */
        uint8_t breath = tri_pulse(now_ms, 2200U, 24U, 110U);
        if (leds[SP1_LED_PLAY_4] < breath) {
            leds[SP1_LED_PLAY_4] = breath;
        }
    }
}

static void apply_wheel_up_overlay(uint8_t leds[SP1_LED_COUNT],
                                   uint8_t wheel_up_phase,
                                   uint8_t wheel_up_chase_pos,
                                   uint32_t now_ms) {
    if (wheel_up_phase == 1U) {
        /* Right-to-left chase across Track LEDs T4 -> T3 -> T2 -> T1 slowing with platter */
        uint8_t head = (uint8_t)(3U - ((wheel_up_chase_pos >> 6) & 3U));
        uint8_t tail = (uint8_t)((head + 1U) & 3U);
        leds[SP1_LED_TRACK_1] = 0U;
        leds[SP1_LED_TRACK_2] = 0U;
        leds[SP1_LED_TRACK_3] = 0U;
        leds[SP1_LED_TRACK_4] = 0U;
        leds[SP1_LED_TRACK_1 + head] = 255U;
        leds[SP1_LED_TRACK_1 + tail] = 70U;
    } else if (wheel_up_phase == 2U) {
        /* Soft pulse on T1 during the 1.0 s Dub Air window */
        leds[SP1_LED_TRACK_1] = tri_pulse(now_ms, 500U, 20U, 140U);
        leds[SP1_LED_TRACK_2] = 0U;
        leds[SP1_LED_TRACK_3] = 0U;
        leds[SP1_LED_TRACK_4] = 0U;
    }
}

void led_views_render_mode1(const led_mode1_view_t *v, uint32_t now_ms) {
    if (!v) return;
    uint8_t leds[SP1_LED_COUNT] = {0};

    if (v->fx_page) {
        leds[SP1_LED_TRACK_1] = v->tape2_enabled ? 220U : 24U;
        leds[SP1_LED_TRACK_2] = v->ping_pong_enabled ? 220U : 24U;
        leds[SP1_LED_TRACK_3] = v->spring_enabled ? 220U : 24U;
        leds[SP1_LED_TRACK_4] = v->erase_active ? 255U : 24U;

        leds[SP1_LED_PLAY_1] = v->stems_active ? 80U : 0U;
        leds[SP1_LED_PLAY_3] = v->trs_enabled ? 160U : 0U;
        leds[SP1_LED_PLAY_4] = ((now_ms % 220U) < 110U) ? 240U : 20U;
    } else if (v->stems_active) {
        bool blink_on = ((now_ms % 200U) < 100U);
        for (uint8_t i = 0U; i < 4U; i++) {
            uint8_t env = v->stem_env[i];
            if ((v->send_active_mask & (1U << i)) != 0U) {
                leds[i] = blink_on ? 255U : (uint8_t)(env / 2U + 40U);
            } else {
                leds[i] = env;
            }
        }
        if (v->param_overlay_kind == 4U || v->param_overlay_kind == 5U) {
            uint8_t idx = v->param_overlay_pct;
            for (uint8_t i = 0U; i < 4U; i++) {
                leds[SP1_LED_PLAY_1 + i] = (i == idx) ? 240U : 0U;
            }
        } else if (v->param_overlay_kind != 0U) {
            uint8_t p = (v->param_overlay_pct > 100U) ? 100U : v->param_overlay_pct;
            for (uint8_t i = 0U; i < 4U; i++) {
                uint8_t lo = (uint8_t)(i * 25U);
                uint8_t level = 0U;
                if (p >= (uint8_t)(lo + 25U)) level = 240U;
                else if (p > lo) level = (uint8_t)(((uint32_t)(p - lo) * 240U) / 25U);
                leds[SP1_LED_PLAY_1 + i] = level;
            }
        } else {
            leds[SP1_LED_PLAY_1] = v->siren_active ? 255U : 220U;
            leds[SP1_LED_PLAY_2] = (v->synare_rwd_flash > 24U) ? v->synare_rwd_flash : (v->tape2_enabled ? 72U : 20U);
            leds[SP1_LED_PLAY_3] = (v->synare_fwd_flash > 24U) ? v->synare_fwd_flash : ((v->phaser_enabled || v->spring_enabled || v->trs_enabled) ? 180U : 0U);
            leds[SP1_LED_PLAY_4] = v->fx_bypass ? 30U : 0U;
        }
    } else {
        /* Paused stem deck: unified surface stays ready */
        uint8_t pulse = tri_pulse(now_ms, 1200U, 40U, 160U);
        bool blink_on = ((now_ms % 200U) < 100U);
        for (uint8_t i = 0U; i < 4U; i++) {
            uint8_t base = (i == (v->active_synth_slot & 3U)) ? 90U : 20U;
            if ((v->send_active_mask & (1U << i)) != 0U) {
                leds[i] = blink_on ? 255U : (uint8_t)(base / 2U + 40U);
            } else {
                uint16_t mixed = (uint16_t)base + (uint16_t)(v->synth_lfo_level / 3U);
                leds[i] = (mixed > 255U) ? 255U : (uint8_t)mixed;
            }
        }
        if (v->param_overlay_kind == 4U || v->param_overlay_kind == 5U) {
            uint8_t idx = v->param_overlay_pct;
            for (uint8_t i = 0U; i < 4U; i++) {
                leds[SP1_LED_PLAY_1 + i] = (i == idx) ? 240U : 0U;
            }
        } else if (v->param_overlay_kind != 0U) {
            uint8_t p = (v->param_overlay_pct > 100U) ? 100U : v->param_overlay_pct;
            for (uint8_t i = 0U; i < 4U; i++) {
                uint8_t lo = (uint8_t)(i * 25U);
                uint8_t level = 0U;
                if (p >= (uint8_t)(lo + 25U)) level = 240U;
                else if (p > lo) level = (uint8_t)(((uint32_t)(p - lo) * 240U) / 25U);
                leds[SP1_LED_PLAY_1 + i] = level;
            }
        } else {
            leds[SP1_LED_PLAY_1] = v->siren_active ? 255U : pulse;
            leds[SP1_LED_PLAY_2] = (v->synare_rwd_flash > 24U) ? v->synare_rwd_flash : (v->tape2_enabled ? 72U : 20U);
            leds[SP1_LED_PLAY_3] = (v->synare_fwd_flash > 24U) ? v->synare_fwd_flash : ((v->phaser_enabled || v->spring_enabled || v->trs_enabled) ? 180U : 0U);
            leds[SP1_LED_PLAY_4] = v->fx_bypass ? 30U : 0U;
        }
    }

    if (!(v->param_overlay_kind == 4U && v->bt_state == 3U)) {
        apply_bt_overlay(leds, v->bt_state, now_ms);
    }
    apply_wheel_up_overlay(leds, v->wheel_up_phase, v->wheel_up_chase_pos, now_ms);
    if (v->battery_overlay) {
        led_views_compute_battery_bar(&v->charger, now_ms, &leds[0]);
    } else {
        apply_low_batt_warning(leds, &v->charger, false, now_ms);
    }
    apply_fn_poweroff_warning(leds, v->fn_hold_ms, now_ms);
    hal_leds_set_all(leds);
}

void led_views_render_mode2(const led_mode2_view_t *v, uint32_t now_ms) {
    if (!v) return;
    uint8_t leds[SP1_LED_COUNT] = {0};

    if (v->param_overlay_active) {
        uint8_t p = (v->param_overlay_pct > 100U) ? 100U : v->param_overlay_pct;
        for (uint8_t i = 0U; i < 4U; i++) {
            uint8_t lo = (uint8_t)(i * 25U);
            uint8_t level = 0U;
            if (p >= (uint8_t)(lo + 25U)) level = 240U;
            else if (p > lo) level = (uint8_t)(((uint32_t)(p - lo) * 240U) / 25U);
            leds[SP1_LED_TRACK_1 + i] = level;
        }
    } else {
        for (uint8_t i = 0U; i < 4U; i++) {
            leds[i] = v->track_levels[i];
        }
    }

    /* Exact 2+2 binary side LED indicator (0 = strictly OFF, 1 = ON):
     *   Generator (PLAY1, PLAY2): Siren=1,0 | Synare 3=0,1 | Lickshot=1,1
     *   Active FX (PLAY3, PLAY4): Dry=0,0 | Echo=1,0 | Phaser=0,1 | Echo+Phaser=1,1 */
    bool g1 = (v->page == 0U || v->page == 2U);
    bool g2 = (v->page == 1U || v->page == 2U);
    bool fx_e = (!v->fx_bypass && v->echo_enabled);
    bool fx_p = (!v->fx_bypass && v->phaser_enabled);

    leds[SP1_LED_PLAY_1] = g1 ? 240U : 0U;
    leds[SP1_LED_PLAY_2] = g2 ? 240U : 0U;
    leds[SP1_LED_PLAY_3] = fx_e ? 240U : 0U;
    leds[SP1_LED_PLAY_4] = fx_p ? 240U : 0U;

    /* In Mode 2, do NOT apply bt_state==3 breathing on PLAY4 so PLAY4=0 strictly means Phaser OFF */
    if (v->bt_state == 1U || v->bt_state == 2U) {
        apply_bt_overlay(leds, v->bt_state, now_ms);
    }
    if (v->battery_overlay) {
        led_views_compute_battery_bar(&v->charger, now_ms, &leds[0]);
    } else {
        apply_low_batt_warning(leds, &v->charger, false, now_ms);
    }
    apply_fn_poweroff_warning(leds, v->fn_hold_ms, now_ms);
    hal_leds_set_all(leds);
}

void led_views_render_mode3(const led_mode3_view_t *v, uint32_t now_ms) {
    if (!v) return;
    uint8_t leds[SP1_LED_COUNT] = {0};

    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t lvl = 0U;
        if (v->note_feedback[i]) {
            lvl = 255U;
        } else {
            if (v->local_flash[i] > lvl) {
                lvl = v->local_flash[i];
            }
            if (v->pickup_dir[i] != 0) {
                /* Gentle directional blink tells performer the fader hasn't caught host value yet */
                uint32_t period = (v->pickup_dir[i] > 0) ? 260U : 520U;
                uint8_t guide = tri_pulse(now_ms, period, 12U, 100U);
                if (guide > lvl) lvl = guide;
            }
        }
        leds[i] = lvl;
    }

    uint8_t bank = (uint8_t)(v->bank & 3U);
    if (!v->is_unit_b) {
        /* Unit A: solid active bank LED */
        leds[SP1_LED_PLAY_1 + bank] = v->usb_configured ? 220U : 110U;
    } else {
        /* Unit B: unmistakable double-blink heartbeat on active bank LED */
        uint32_t phase = now_ms % 800U;
        bool pulse_on = (phase < 110U) || (phase >= 200U && phase < 310U);
        leds[SP1_LED_PLAY_1 + bank] = pulse_on ? 235U : 16U;
    }

    if (v->battery_overlay) {
        led_views_compute_battery_bar(&v->charger, now_ms, &leds[0]);
    } else {
        apply_low_batt_warning(leds, &v->charger, false, now_ms);
    }
    apply_fn_poweroff_warning(leds, v->fn_hold_ms, now_ms);
    hal_leds_set_all(leds);
}

void led_views_render_mode4(const led_mode4_view_t *v, uint32_t now_ms) {
    if (!v) return;
    uint8_t leds[SP1_LED_COUNT] = {0};

    bool blink_on = ((now_ms % 200U) < 100U);
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t lvl = v->band_level[i];
        if ((v->send_active_mask & (1U << i)) != 0U) {
            leds[SP1_LED_TRACK_1 + i] = blink_on ? 255U : (uint8_t)(lvl / 2U + 40U);
        } else {
            leds[SP1_LED_TRACK_1 + i] = lvl;
        }
    }

    if (v->fx_page) {
        leds[SP1_LED_TRACK_1] = (uint8_t)(60U + (v->echo_style & 3U) * 65U);
        leds[SP1_LED_TRACK_2] = v->synth_to_echo ? 220U : 30U;
        leds[SP1_LED_TRACK_3] = (v->phaser_enabled || v->spring_enabled) ? 220U : 30U;
        leds[SP1_LED_TRACK_4] = 40U;
    }

    if (v->param_overlay_kind == 4U || v->param_overlay_kind == 5U) {
        /* 1-of-4 side LED for Synare presets 0..3 (all off = 5th) or Echo styles 0..3 */
        uint8_t idx = v->param_overlay_pct;
        for (uint8_t i = 0U; i < 4U; i++) {
            leds[SP1_LED_PLAY_1 + i] = (i == idx) ? 240U : 0U;
        }
    } else if (v->param_overlay_kind != 0U) {
        uint8_t p = (v->param_overlay_pct > 100U) ? 100U : v->param_overlay_pct;
        for (uint8_t i = 0U; i < 4U; i++) {
            uint8_t lo = (uint8_t)(i * 25U);
            uint8_t level = 0U;
            if (p >= (uint8_t)(lo + 25U)) level = 240U;
            else if (p > lo) level = (uint8_t)(((uint32_t)(p - lo) * 240U) / 25U);
            leds[SP1_LED_PLAY_1 + i] = level;
        }
    } else if (v->echo_time_bar > 0U) {
        uint8_t bar = (v->echo_time_bar > 4U) ? 4U : v->echo_time_bar;
        for (uint8_t i = 0U; i < 4U; i++) {
            leds[SP1_LED_PLAY_1 + i] = (i < bar) ? 240U : 16U;
        }
    } else if (v->fx_page) {
        leds[SP1_LED_PLAY_1] = v->fx_bypass ? 20U : 160U;
        leds[SP1_LED_PLAY_2] = v->tape2_enabled ? 120U : 24U;
        leds[SP1_LED_PLAY_3] = (v->phaser_enabled || v->spring_enabled) ? 200U : 24U;
        leds[SP1_LED_PLAY_4] = ((now_ms % 220U) < 110U) ? 240U : 20U;
    } else {
        leds[SP1_LED_PLAY_1] = v->siren_active ? 255U : (v->disk_playing ? 220U : 56U);
        leds[SP1_LED_PLAY_2] = (v->synare_rwd_flash > 24U) ? v->synare_rwd_flash : (v->tape2_enabled ? 72U : 24U);
        leds[SP1_LED_PLAY_3] = (v->synare_fwd_flash > 24U) ? v->synare_fwd_flash : ((v->phaser_enabled || v->spring_enabled) ? 140U : 24U);
        leds[SP1_LED_PLAY_4] = v->fx_bypass ? 30U : 0U; /* Reserved for BT Audio OUT breathing accent */
    }

    /* Keep all 4 side LEDs genuinely dark during the Synare 5th-preset overlay even when BT streams */
    if (!(v->param_overlay_kind == 4U && v->bt_state == 3U)) {
        apply_bt_overlay(leds, v->bt_state, now_ms);
    }
    apply_wheel_up_overlay(leds, v->wheel_up_phase, v->wheel_up_chase_pos, now_ms);
    if (v->battery_overlay) {
        led_views_compute_battery_bar(&v->charger, now_ms, &leds[0]);
    } else {
        apply_low_batt_warning(leds, &v->charger, false, now_ms);
    }
    apply_fn_poweroff_warning(leds, v->fn_hold_ms, now_ms);
    hal_leds_set_all(leds);
}
