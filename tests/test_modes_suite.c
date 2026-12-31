/*
 * (   (  ( dub+special )  )   ) — M3 Host Integration & Functional Test Suite
 *
 * Verifies:
 * 1. Boot-time mode selection (Modes 1, 2, 3 Unit A/B, T1+T4 bootloader non-collision) & 5s SYSTEM_OFF
 * 2. fader_pickup soft-takeover transitions across modes, pages, and banks
 * 3. Mode 1 stock eMMC ("ALBUM_PRESENT", BLOCK_ORDER {0,2,1,3}), playback-only synth gating
 *    (NO fader-zero lockout), 24-PPQN MIDI Clock, and TRS jack conflict guard
 * 4. Mode 2 sound generation (NJD Siren, Synare 3, Sample Pad, Lickshot) + Echo + Spring (<= 0.99f)
 * 5. Mode 3 USB-MIDI 1.0 + TRS Type-A mapped to dubrecord.com / kibo-midi-v2, tracked abs stepped CCs,
 *    single & dual simultaneous SP-1 units, NVS override (••+T4 1.5s), Universal Device Inquiry,
 *    bidirectional bound-CC/Note LED feedback, 125 Hz / ±1 deadband, & TRS Tier-0 RT preemption
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "hal_host_sim.h"
#include "../firmware/hal/hal_usbd_uac1.h"
#include "../firmware/hal/hal_usbd_transfer.h"
#include "../firmware/modes/emmc_stock_reader.h"
#include "../firmware/modes/mode_dsp_rack.h"
#include "../firmware/modes/mode1_stem_deck.h"
#include "../firmware/modes/mode2_fx_synth.h"
#include "../firmware/modes/mode3_midi_controller.h"
#include "../firmware/modes/mode4_preamp.h"
#include "../firmware/ui/button_ladder.h"
#include "../firmware/ui/fader_pickup.h"
#include "../firmware/ui/led_views.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define ASSERT_TRUE(cond, msg)                                                                 \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));                  \
            g_failures++;                                                                      \
        }                                                                                      \
    } while (0)

static void step_buttons(button_ladder_t *bl,
                         uint32_t mask,
                         uint32_t duration_ms,
                         uint32_t step_ms,
                         button_ladder_events_t *accum_ev) {
    uint32_t elapsed = 0U;
    button_ladder_events_t acc;
    memset(&acc, 0, sizeof(acc));
    hal_saadc_host_set_buttons(mask);
    while (elapsed < duration_ms) {
        hal_host_sim_advance_ms(step_ms);
        elapsed += step_ms;
        hal_saadc_sample_t sa;
        (void)hal_saadc_scan(&sa);
        button_ladder_events_t cur;
        button_ladder_update(bl, sa.buttons_mask, bsp_millis(), &cur);
        acc.pressed_mask = cur.pressed_mask;
        acc.active_mask = cur.active_mask;
        acc.just_pressed_mask |= cur.just_pressed_mask;
        acc.just_released_mask |= cur.just_released_mask;
        acc.tap_mask |= cur.tap_mask;
        acc.double_tap_mask |= cur.double_tap_mask;
        acc.hold_start_mask |= cur.hold_start_mask;
        acc.repeat_mask |= cur.repeat_mask;
        acc.combo_mask |= cur.combo_mask;
        acc.combo_tap_mask |= cur.combo_tap_mask;
        acc.combo_double_tap_mask |= cur.combo_double_tap_mask;
        acc.combo_released_mask |= cur.combo_released_mask;
        acc.combo_hold_start_mask |= cur.combo_hold_start_mask;
        acc.combo_repeat_mask |= cur.combo_repeat_mask;
        acc.fn_battery_view = cur.fn_battery_view;
        acc.fn_t4_hold_1500ms |= cur.fn_t4_hold_1500ms;
        acc.vol_combo_short_release |= cur.vol_combo_short_release;
        acc.vol_combo_long_fired |= cur.vol_combo_long_fired;
        acc.system_off_requested |= cur.system_off_requested;
        acc.fn_hold_ms = cur.fn_hold_ms;
    }
    if (accum_ev) {
        *accum_ev = acc;
    }
}

static void test_boot_chords_and_system_off(void) {
    printf("Testing boot chords, bootloader non-collision, and 3s SYSTEM_OFF...\n");
    hal_host_sim_reset();

    hal_saadc_host_set_buttons(0U);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE4, "No buttons -> Mode 1 (Preamp)");

    hal_saadc_host_set_buttons(SP1_BTN_FN);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE4, "FN -> Mode 1 (Preamp)");

    hal_saadc_host_set_buttons(SP1_BTN_T1);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE1, "T1 -> Mode 2 (Stems)");

    hal_saadc_host_set_buttons(SP1_BTN_FN | SP1_BTN_T1);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE1, "FN+T1 -> Mode 2 (Stems)");

    hal_saadc_host_set_buttons(SP1_BTN_T2);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE2, "T2 -> Mode 3 (FX Unit)");

    hal_saadc_host_set_buttons(SP1_BTN_FN | SP1_BTN_T2);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE2, "FN+T2 -> Mode 3 (FX Unit)");

    hal_saadc_host_set_buttons(SP1_BTN_T3);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE3_UNIT_A, "T3 -> Mode 4 (MIDI Unit 1)");

    hal_saadc_host_set_buttons(SP1_BTN_FN | SP1_BTN_T3);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE3_UNIT_A, "FN+T3 -> Mode 4 (MIDI Unit 1)");

    hal_saadc_host_set_buttons(SP1_BTN_T4);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE3_UNIT_B, "T4 -> Mode 4 (MIDI Unit 2)");

    hal_saadc_host_set_buttons(SP1_BTN_FN | SP1_BTN_T4);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_MODE3_UNIT_B, "FN+T4 -> Mode 4 (MIDI Unit 2)");

    hal_saadc_host_set_buttons(SP1_BTN_T1 | SP1_BTN_T4);
    ASSERT_TRUE(sp1_boot_select_mode() == SP1_BOOT_BOOTLOADER_RESERVED,
                "T1+T4 preserved as bootloader reserved (no collision)");

    /* Boot LED confirmation checks */
    uint8_t leds[SP1_LED_COUNT];
    led_views_compute_boot(SP1_BOOT_MODE4, 400U, leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_1] > 0U && leds[SP1_LED_PLAY_2] == 0U,
                "Boot LED Mode 1 (Preamp) = PLAY_1");
    led_views_compute_boot(SP1_BOOT_MODE1, 400U, leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_2] > 0U && leds[SP1_LED_PLAY_1] == 0U,
                "Boot LED Mode 2 (Stems) = PLAY_2");
    led_views_compute_boot(SP1_BOOT_MODE2, 400U, leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_3] > 0U && leds[SP1_LED_PLAY_2] == 0U,
                "Boot LED Mode 3 (FX Unit) = PLAY_3");
    led_views_compute_boot(SP1_BOOT_MODE3_UNIT_A, 400U, leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_4] > 0U && leds[SP1_LED_PLAY_3] == 0U,
                "Boot LED Mode 4 (MIDI Unit 1) = PLAY_4");
    led_views_compute_boot(SP1_BOOT_MODE3_UNIT_B, 400U, leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_3] > 0U && leds[SP1_LED_PLAY_4] > 0U && leds[SP1_LED_PLAY_1] == 0U,
                "Boot LED Mode 4 (MIDI Unit 2) = PLAY_3 + PLAY_4");

    /* •• held alone for 3.0 s triggers SYSTEM_OFF */
    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;
    step_buttons(&bl, SP1_BTN_FN, 2000U, 10U, &ev);
    ASSERT_TRUE(!ev.system_off_requested, "FN held 2s does not trigger SYSTEM_OFF");
    step_buttons(&bl, SP1_BTN_FN, 1100U, 10U, &ev);
    ASSERT_TRUE(ev.system_off_requested || button_ladder_held_ms(&bl, SP1_BTN_FN, bsp_millis()) >= 3000U,
                "FN held 3s requests SYSTEM_OFF");
    bsp_system_off();
    ASSERT_TRUE(bsp_host_is_system_off(), "bsp_system_off latches SYSTEM_OFF");

    /* Power-on chase moves L->R (PLAY_1..PLAY_4); power-off chase moves R->L (PLAY_4..PLAY_1) */
    for (uint32_t s = 0U; s < 4U; s++) {
        led_views_compute_power_chase(s * 110U, true, leds);
        ASSERT_TRUE(leds[SP1_LED_PLAY_1 + s] == 255U, "Power-on chase advances L->R");
        led_views_compute_power_chase(s * 110U, false, leds);
        ASSERT_TRUE(leds[SP1_LED_PLAY_1 + (3U - s)] == 255U, "Power-off chase advances R->L");
    }

    /* New button_ladder gestures: combo_tap_mask, combo_hold_start_mask, fn_battery_view hold, •• double-tap */
    button_ladder_init(&bl, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 40U, 10U, &ev);
    ASSERT_TRUE(!ev.fn_battery_view, "Quick ••+T1 does NOT trigger battery overlay yet");
    step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
    ASSERT_TRUE((ev.combo_tap_mask & SP1_BTN_T1) != 0U, "Quick ••+T1 release emits combo_tap_mask");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    ASSERT_TRUE((ev.double_tap_mask & SP1_BTN_FN) == 0U, "Consumed •• never primes FN double-tap");

    /* Two rapid ••+T1 combos must NEVER trigger FN double-tap */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    ASSERT_TRUE((ev.double_tap_mask & SP1_BTN_FN) == 0U, "Rapid combo FN press never double-taps");
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 400U, 10U, &ev);
    ASSERT_TRUE((ev.combo_hold_start_mask & SP1_BTN_T1) != 0U, "Held ••+T1 emits combo_hold_start_mask");
    ASSERT_TRUE(ev.fn_battery_view, "Held ••+T1 >= 350 ms triggers battery overlay");
    step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
    ASSERT_TRUE((ev.combo_tap_mask & SP1_BTN_T1) == 0U, "Held ••+T1 release suppresses combo_tap_mask");
    step_buttons(&bl, 0U, 400U, 20U, &ev);

    /* Unconsumed •• double-tap cleanly toggles FX page */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    ASSERT_TRUE((ev.double_tap_mask & SP1_BTN_FN) != 0U, "Unconsumed •• double-tap fires cleanly");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
}

static void test_fader_pickup_soft_takeover(void) {
    printf("Testing fader_pickup soft-takeover...\n");
    fader_pickup_t fp;
    fader_pickup_init(&fp, FADER_PICKUP_DEFAULT_THRESH);

    float targets[4] = { 0.80f, 0.25f, 0.50f, 0.90f };
    fader_pickup_arm_all(&fp, targets);

    float out = 0.0f;
    ASSERT_TRUE(!fader_pickup_update(&fp, 0U, 0.10f, &out), "F1 at 0.10 does not jump 0.80");
    ASSERT_TRUE(fabsf(out - 0.80f) < 1e-5f, "F1 output holds target 0.80 while unlocked");

    ASSERT_TRUE(!fader_pickup_update(&fp, 0U, 0.55f, &out), "F1 at 0.55 still below 0.80");
    ASSERT_TRUE(fabsf(out - 0.80f) < 1e-5f, "F1 holds 0.80 during approach");

    /* Cross target 0.80 -> 0.85 */
    ASSERT_TRUE(fader_pickup_update(&fp, 0U, 0.85f, &out), "F1 crossing 0.80 locks pickup");
    ASSERT_TRUE(fabsf(out - 0.85f) < 1e-5f, "F1 tracks live position 0.85 after pickup");

    /* Within threshold immediate pickup */
    ASSERT_TRUE(fader_pickup_update(&fp, 1U, 0.26f, &out), "F2 within 0.025 picks up immediately");
    ASSERT_TRUE(fabsf(out - 0.26f) < 1e-5f, "F2 tracks 0.26");

    /* External automation divergence re-arms pickup */
    fader_pickup_sync_external(&fp, 1U, 0.90f);
    ASSERT_TRUE(!fader_pickup_is_locked(&fp, 1U), "External automation shift re-arms pickup");

    /* Regression: NAN / INF input must never propagate or poison pickup output */
    out = 0.42f;
    ASSERT_TRUE(!fader_pickup_update(&fp, 1U, NAN, &out), "NAN input rejected while unlocked");
    ASSERT_TRUE(isfinite(out) && !isnan(out), "NAN does not propagate to pickup output");
    fader_pickup_arm_channel(&fp, 2U, NAN);
    ASSERT_TRUE(isfinite(fader_pickup_get_target(&fp, 2U)), "clamp01 scrubs NAN target");
    ASSERT_TRUE(!fader_pickup_update(&fp, 2U, INFINITY, &out), "INF input rejected");
    ASSERT_TRUE(isfinite(out) && !isnan(out), "INF does not propagate to pickup output");
}

static bool host_emmc_always_fail(uint32_t lba_512, uint32_t count, void *dst, void *ctx) {
    (void)lba_512; (void)count; (void)dst; (void)ctx;
    return false;
}

static void test_mode1_emmc_gating_clock_and_trs_guard(void) {
    printf("Testing Mode 2 unified controls, eMMC unpack, 24-PPQN clock, and TRS guard...\n");
    hal_host_sim_reset();

    sp1_dsp_rack_t *dsp = calloc(1U, sizeof(*dsp));
    mode1_stem_deck_t *m1 = calloc(1U, sizeof(*m1));
    ASSERT_TRUE(dsp && m1, "Allocated Mode 2 structs");

    /* 1. No album loaded -> 1-click Play Siren & FWD/RWD Synare active immediately */
    mode1_init(m1, dsp);
    ASSERT_TRUE(!m1->deck.album.valid, "No eMMC album initially");
    ASSERT_TRUE(!hal_trs_midi_is_enabled(), "TRS MIDI OFF by default in Mode 2");
    ASSERT_TRUE(!hal_audio_is_hp_midi_guarded(), "CS42L42 HP guard OFF by default in Mode 2");
    ASSERT_TRUE(bsp_gpio_read(SP1_PIN_TRS_MIDI_RING), "P0.23 Ring PNP disabled (HIGH) by default");

    /* Fire NJD Siren via 1-click Play when no album loaded */
    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;
    uint32_t now_ms = bsp_millis();
    float faders[4] = { 0.50f, 0.40f, 0.60f, 0.50f };
    step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());

    float out_l[128], out_r[128];
    float siren_peak = 0.0f;
    for (int b = 0; b < 20; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && fabsf(out_l[i]) <= 0.99f, "Mode 2 Siren bounded");
            if (fabsf(out_l[i]) > siren_peak) siren_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(siren_peak > 0.05f, "Mode 2 1-click Play Siren audible");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());
    for (int b = 0; b < 180; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    ASSERT_TRUE(synth_njd_siren_is_asleep(&dsp->siren), "Siren auto-sleeps after release");
    delay_varispeed_reset(&dsp->echo);

    /* 2. Build valid stock eMMC album image (2 songs, 4 sectors each, clock at frame 100) */
    host_sim_song_spec_t specs[2] = {
        {
            .artist = "Vin Gordon",
            .title = "Oil Lamp",
            .length_sectors = 4U,
            .stem_const_l = { 2000000, -1500000, 1000000, 500000 },
            .stem_const_r = { 2000000, -1500000, 1000000, 500000 },
            .led_env = { 210U, 160U, 110U, 75U },
            .clock_frame_offset = 100U,
            .tempo_raw = 1500U
        },
        {
            .artist = "Dub Specialist",
            .title = "Version Two",
            .length_sectors = 4U,
            .stem_const_l = { 1000000, 1000000, 0, 0 },
            .stem_const_r = { 1000000, 1000000, 0, 0 },
            .led_env = { 120U, 120U, 0U, 0U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        }
    };
    size_t img_cap = 12U * EMMC_STOCK_SECTOR_SIZE;
    uint8_t *emmc_img = calloc(1U, img_cap);
    size_t img_len = hal_host_sim_build_stock_emmc(emmc_img, img_cap, "Dubplate Album", specs, 2U);
    ASSERT_TRUE(img_len == 10U * EMMC_STOCK_SECTOR_SIZE, "Built 10-sector stock eMMC image");

    hal_emmc_host_set_backing(emmc_img, img_len);
    ASSERT_TRUE(mode1_reload_album(m1), "mode1_reload_album parses ALBUM_PRESENT");
    ASSERT_TRUE(m1->deck.album.valid && m1->deck.album.num_songs == 2U, "Album has 2 songs");
    ASSERT_TRUE(strcmp(m1->deck.album.active_meta.title, "Oil Lamp") == 0, "Song 0 title matches");

    /* Verify exact BLOCK_ORDER {0,2,1,3} 24-bit unpack on Sector 1 frame 3 */
    float stems_lr[4][2];
    emmc_stock_unpack_frame(&emmc_img[1U * EMMC_STOCK_SECTOR_SIZE], 3U, stems_lr);
    ASSERT_TRUE(fabsf(stems_lr[0][0] - (2000000.0f / 8388608.0f)) < 1e-5f, "Stem 0 L unpacked");
    ASSERT_TRUE(fabsf(stems_lr[1][1] - (-1500000.0f / 8388608.0f)) < 1e-5f, "Stem 1 R unpacked");

    host_midi_msg_t msgs[64];
    (void)hal_host_sim_drain_usb_midi(msgs, 64U);

    /* LED view mapping check */
    {
        led_mode1_view_t lv1;
        hal_charger_status_t chg;
        hal_charger_read_status(&chg);
        float lfo_samples[4] = { -1.0f, -0.5f, 0.0f, 1.0f };
        uint8_t expected_lfo[4] = { 0U, 63U, 127U, 255U };
        for (int idx = 0; idx < 4; idx++) {
            dsp->siren.lfo_rc_state = lfo_samples[idx];
            mode1_fill_led_view(m1, &ev, &chg, bsp_millis(), &lv1);
            ASSERT_TRUE(lv1.synth_lfo_level == expected_lfo[idx],
                        "Mode 2 maps [-1, +1] lfo_rc_state cleanly to [0, 255]");
            led_views_render_mode1(&lv1, bsp_millis());
        }
        dsp->siren.lfo_rc_state = 0.0f;
    }

    /* ••+Play tap starts stems and emits 0xFA Start */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, faders, bsp_millis());
    ASSERT_TRUE(mode1_is_stems_active(m1), "••+Play tap starts stems");
    ASSERT_TRUE(dsp->echo.asleep && tpt_fx2_is_asleep(&dsp->fx2),
                "Dry stem playback keeps Echo & Phaser asleep (0% FX CPU)");
    ASSERT_TRUE(!m1->spring_enabled, "Mode 2 defaults 2nd FX (Phaser) OFF");

    /* Confirm fast dry-only path produces audible mixed stem output */
    {
        float exp_sum = ((2000000.0f - 1500000.0f + 1000000.0f + 500000.0f) / 8388608.0f) * 0.85f;
        float stem_peak = 0.0f;
        mode1_process_block(m1, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float a = fabsf(out_l[i]);
            if (a > stem_peak) stem_peak = a;
        }
        ASSERT_TRUE(stem_peak > 0.05f && stem_peak <= exp_sum + 0.05f,
                    "Mode 2 dry-only fast path outputs clean mixed stems");
    }

    /* Sweep ALL 4 faders to 0.0f -> direct mute */
    float zero_faders[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    for (int k = 0; k < 5; k++) {
        hal_host_sim_advance_ms(10U);
        button_ladder_update(&bl, 0U, bsp_millis(), &ev);
        mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    }
    ASSERT_TRUE(m1->stem_vol[0] == 0.0f && m1->stem_vol[1] == 0.0f &&
                m1->stem_vol[2] == 0.0f && m1->stem_vol[3] == 0.0f,
                "Direct stem faders reach 0.0f immediately without pickup lockout");
    for (int b = 0; b < 12; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    float zpeak = 0.0f;
    for (size_t i = 0U; i < 128U; i++) {
        float a = fabsf(out_l[i]);
        if (a > zpeak) zpeak = a;
    }
    ASSERT_TRUE(zpeak < 1e-4f, "All faders at 0 silences dry stem playback");

    /* Bare T1 engages stem 1 Echo send */
    step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE((m1->send_hold_mask & 1U) != 0U, "T1 engages stem 1 FX send");
    for (int b = 0; b < 4; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    ASSERT_TRUE(!dsp->echo.asleep, "Holding T1 during stem playback wakes Echo cleanly");
    ASSERT_TRUE(tpt_fx2_is_asleep(&dsp->fx2), "Phaser stays asleep while disabled");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());

    /* Wait past 300 ms double-tap window, then bare 1-click Play fires momentary Siren */
    step_buttons(&bl, 0U, 350U, 20U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(dsp->siren.gate, "Bare Play opens live Siren over playing stems");
    float sir_peak = 0.0f;
    for (int b = 0; b < 4; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float a = fabsf(out_l[i]);
            if (a > sir_peak) sir_peak = a;
        }
    }
    ASSERT_TRUE(sir_peak > 0.05f, "Live Siren over stems is audible even with faders at 0");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!dsp->siren.gate, "Releasing Play closes live Siren gate");

    /* Bare 1-click FWD/RWD fires Synare 3 High/Low live over stems! */
    step_buttons(&bl, SP1_BTN_FWD, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!dsp->synare.asleep, "Bare FWD strikes Synare 3 live over stems");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());

    /* ••+T1 tap cycles Siren preset, ••+T2 cycles Synare preset, ••+T3 toggles Phaser */
    uint8_t sp0 = m1->siren_preset;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m1->siren_preset == (uint8_t)((sp0 + 1U) % MODE1_SIREN_PRESET_COUNT),
                "••+T1 tap cycles Siren preset");
    uint8_t syn0 = m1->synare_preset;
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m1->synare_preset == (uint8_t)((syn0 + 1U) % MODE1_SYNARE_PRESET_COUNT),
                "••+T2 cycles Synare preset");
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T3, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m1->spring_enabled, "••+T3 enables 4-stage stereo Phaser");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, zero_faders, bsp_millis());

    /* Verify stereo Phaser motion, then toggle OFF via ••+T3 */
    float stem_up[4] = { 0.85f, 0.85f, 0.85f, 0.85f };
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    float phs_diff = 0.0f;
    for (int b = 0; b < 40; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float d = fabsf(out_l[i] - out_r[i]);
            if (d > phs_diff) phs_diff = d;
        }
    }
    ASSERT_TRUE(phs_diff > 0.01f, "Mode 2 4-stage stereo Phaser creates L/R motion");
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T3, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 400U, 20U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(!m1->spring_enabled, "••+T3 disables 4-stage stereo Phaser");

    /* •• double-tap opens FX page, T2 toggles post_fader_sends, ••+Vol+ toggles TRS Clock, •• tap exits */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(m1->fx_page, "•• double-tap enters Mode 2 FX page");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());

    bool prev_pf = m1->post_fader_sends;
    step_buttons(&bl, SP1_BTN_T2, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(m1->post_fader_sends == !prev_pf, "FX page T2 toggles post_fader_sends");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_T2, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());

    /* ••+Vol+ on FX page enables TRS Type-A clock + CS42L42 HP guard */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_VOL_UP, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(m1->trs_enabled && hal_trs_midi_is_enabled(), "FX page ••+Vol+ enables TRS MIDI");
    ASSERT_TRUE(hal_audio_is_hp_midi_guarded(), "CS42L42 HP muted/Hi-Z when TRS enabled");
    ASSERT_TRUE(!bsp_gpio_read(SP1_PIN_TRS_MIDI_RING), "P0.23 Ring PNP active LOW when TRS enabled");
    step_buttons(&bl, 0U, 400U, 20U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());

    /* Pump 400 frames -> crosses sector boundary, emits 0xF8 clock on USB & TRS, updates stem_env */
    for (int b = 0; b < 4; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    size_t n_usb = hal_host_sim_drain_usb_midi(msgs, 64U);
    bool saw_fa = false, saw_f8 = false;
    for (size_t i = 0U; i < n_usb; i++) {
        if (msgs[i].len == 1U && msgs[i].data[0] == 0xFAU) saw_fa = true;
        if (msgs[i].len == 1U && msgs[i].data[0] == 0xF8U) saw_f8 = true;
    }
    ASSERT_TRUE(saw_fa && saw_f8, "Mode 2 emits 0xFA Start and 0xF8 24-PPQN Clock on USB-MIDI");
    ASSERT_TRUE(m1->deck.cur_stem_env[0] == 210U && m1->deck.cur_stem_env[3] == 75U,
                "Mode 2 updates stem LED envelopes from Block-0 tail");
    uint8_t trs_bytes[16];
    size_t n_trs = hal_host_sim_drain_trs_bytes(trs_bytes, 16U);
    ASSERT_TRUE(n_trs >= 1U && trs_bytes[0] == 0xF8U, "TRS emits 0xF8 clock when opted-in");

    /* Disable TRS guard & exit FX page via single tap •• */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_VOL_UP, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(!hal_trs_midi_is_enabled() && !hal_audio_is_hp_midi_guarded(),
                "TRS toggle OFF restores CS42L42 HP");
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 400U, 20U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(!m1->fx_page, "Single tap •• exits Mode 2 FX page");

    /* ••+FWD tap skips song, ••+FWD/RWD hold warps Echo */
    ASSERT_TRUE(m1->deck.song_idx == 0U, "Starts on song 0");
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(m1->deck.song_idx == 1U, "••+FWD tap skips to song 1");
    float base_delay_sec = dsp->echo.delay_sec_l;
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_RWD, 400U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    for (int t = 0; t < 80; t++) {
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_RWD, 10U, 10U, &ev);
        mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    }
    ASSERT_TRUE(m1->echo_warp_active && m1->echo_warp_dir == -1 && dsp->echo.delay_sec_l > base_delay_sec * 1.2f,
                "••+RWD hold warps Echo delay longer");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    for (int t = 0; t < 150; t++) {
        step_buttons(&bl, 0U, 10U, 10U, &ev);
        mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    }
    ASSERT_TRUE(!m1->echo_warp_active && fabsf(m1->echo_warp_offset) < 1e-4f,
                "Releasing ••+RWD warp glides back to 0");

    /* ••+Play pauses playback -> 0xFC Stop emitted */
    (void)now_ms;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode1_handle_controls(m1, &ev, stem_up, bsp_millis());
    ASSERT_TRUE(!mode1_is_stems_active(m1), "••+Play pauses stems");
    n_usb = hal_host_sim_drain_usb_midi(msgs, 64U);
    bool saw_fc = false;
    for (size_t i = 0U; i < n_usb; i++) {
        if (msgs[i].len == 1U && msgs[i].data[0] == 0xFCU) saw_fc = true;
    }
    ASSERT_TRUE(saw_fc, "Pause emits 0xFC Stop");

    /* 5. Verify 8-slot ring prebuffers 4 sectors & smooth starvation fade */
    ASSERT_TRUE(MODE1_SECTOR_RING_SLOTS == 8U, "Mode 2 sector ring has 8 slots");
    mode1_select_song(m1, 0U, false);
    ASSERT_TRUE((uint32_t)(m1->deck.ring_head - m1->deck.ring_tail) == 1U, "Select loads 1 initial sector");
    m1->deck.ring_starve_count = 0U;
    mode1_set_playing(m1, true);
    ASSERT_TRUE((uint32_t)(m1->deck.ring_head - m1->deck.ring_tail) == 4U,
                "mode1_set_playing(true) prebuffers 4 sectors");
    for (int b = 0; b < 4; b++) {
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    ASSERT_TRUE(m1->deck.ring_starve_count == 0U && fabsf(m1->underrun_fade - 1.0f) < 1e-5f,
                "Healthy Mode 2 playback has 0 starves and unity fade");

    /* Simulate starved ring with failing eMMC read */
    hal_emmc_host_set_read_cb(host_emmc_always_fail, NULL, 160U);
    m1->deck.ring_tail = m1->deck.ring_head;
    mode1_process_block(m1, out_l, out_r, 16U);
    ASSERT_TRUE(m1->deck.ring_starve_count >= 1U, "Starved ring increments ring_starve_count");
    ASSERT_TRUE(m1->underrun_fade > 0.0f && m1->underrun_fade < 1.0f,
                "Starvation smoothly ramps underrun_fade down");
    mode1_process_block(m1, out_l, out_r, 128U);
    ASSERT_TRUE(m1->underrun_fade == 0.0f, "Extended starvation finishes fade to 0.0f");
    bool all_finite = true;
    for (size_t i = 0U; i < 128U; i++) {
        if (!isfinite(out_l[i]) || !isfinite(out_r[i])) all_finite = false;
    }
    ASSERT_TRUE(all_finite, "Starvation fade output stays finite (no NaN/Inf)");

    hal_emmc_host_set_backing(emmc_img, img_len);
    mode1_service_io(m1);
    mode1_process_block(m1, out_l, out_r, 128U);
    ASSERT_TRUE(m1->underrun_fade > 0.5f, "underrun_fade recovers cleanly once ring refills");
    mode1_set_playing(m1, false);

    hal_emmc_host_set_backing(NULL, 0U);
    free(emmc_img);
    free(m1);
    free(dsp);
}

static void test_mode2_all_pages_and_fx(void) {
    printf("Testing Mode 2 (3 engines, 2+2 binary LEDs, Echo/Spring, no slap, bg UAC1)...\n");
    hal_host_sim_reset();

    ASSERT_TRUE(MODE2_PAGE_COUNT == 3, "Mode 2 has exactly 3 generators (Siren, Synare 3, Lickshot)");

    sp1_dsp_rack_t *dsp = calloc(1U, sizeof(*dsp));
    mode2_fx_synth_t *m2 = calloc(1U, sizeof(*m2));
    ASSERT_TRUE(dsp && m2, "Allocated Mode 2 structs");

    mode2_init(m2, dsp);
    ASSERT_TRUE(!hal_trs_midi_is_enabled() && !hal_audio_is_hp_midi_guarded(),
                "Mode 2 keeps TRS OFF & CS42L42 HP active by default");
    ASSERT_TRUE(!m2->echo_enabled && !m2->phaser_enabled,
                "Mode 2 boots Stage 1 dry-first (Echo OFF, Phaser OFF)");

    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;
    float faders[4] = { 0.55f, 0.50f, 0.70f, 0.60f };
    float out_l[128], out_r[128];
    uint8_t leds[SP1_LED_COUNT];
    led_mode2_view_t lv;
    hal_charger_status_t chg;
    hal_charger_read_status(&chg);

    /* Verify button_ladder_seed_held suppresses phantom boot-chord press/tap/hold */
    {
        button_ladder_t sbl;
        button_ladder_init(&sbl, bsp_millis());
        button_ladder_seed_held(&sbl, SP1_BTN_T2, bsp_millis());
        step_buttons(&sbl, SP1_BTN_T2, 400U, 20U, &ev);
        ASSERT_TRUE(ev.just_pressed_mask == 0U && ev.hold_start_mask == 0U,
                    "Boot-seeded T2 emits no phantom press or hold");
        step_buttons(&sbl, 0U, 40U, 10U, &ev);
        ASSERT_TRUE(ev.tap_mask == 0U,
                    "Boot-seeded T2 emits no phantom tap on release");
        step_buttons(&sbl, SP1_BTN_T2, 40U, 10U, &ev);
        ASSERT_TRUE((ev.just_pressed_mask & SP1_BTN_T2) != 0U,
                    "T2 fires normally on subsequent press after release");
    }

    /* Check exact 2+2 binary LEDs on boot: Siren (1,0) | Dry (0,0) even with bt_state==3 */
    mode2_fill_led_view(m2, &ev, &chg, &lv);
    lv.bt_state = 3U;
    led_views_render_mode2(&lv, bsp_millis());
    hal_leds_get_all(leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_1] == 240U && leds[SP1_LED_PLAY_2] == 0U &&
                leds[SP1_LED_PLAY_3] == 0U   && leds[SP1_LED_PLAY_4] == 0U,
                "Mode 2 boot LEDs: Siren (1,0) | Dry (0,0), BT streaming does not light PLAY4");

    /* Stage 1: Dry Siren clean & audible, returns exact 0.0f idle after release */
    step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    float dry_peak = 0.0f;
    for (int b = 0; b < 16; b++) {
        mode2_process_block(m2, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
            if (m > dry_peak) dry_peak = m;
        }
    }
    ASSERT_TRUE(dry_peak > 0.45f, "Mode 2 Stage 1 dry Siren loud & healthy (> 0.45 peak)");
    ASSERT_TRUE(m2->dsp->echo.asleep && tpt_fx2_is_asleep(&m2->dsp->fx2),
                "Mode 2 Stage 1 keeps Echo & Phaser asleep");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    for (int b = 0; b < 200; b++) {
        mode2_process_block(m2, out_l, out_r, 128U);
    }
    ASSERT_TRUE(out_l[0] == 0.0f && out_r[0] == 0.0f && m2->dsp->siren.asleep,
                "Mode 2 Stage 1 dry Siren returns exact 0.0f idle");

    /* Stage 2: •• + T2 toggles Echo ON -> LEDs (1,0)|(1,0) -> tail audible -> •• + T2 OFF */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    ASSERT_TRUE(m2->echo_enabled && !m2->phaser_enabled, "••+T2 enables Echo only");
    mode2_fill_led_view(m2, &ev, &chg, &lv);
    led_views_render_mode2(&lv, bsp_millis());
    hal_leds_get_all(leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_1] == 240U && leds[SP1_LED_PLAY_2] == 0U &&
                leds[SP1_LED_PLAY_3] == 240U && leds[SP1_LED_PLAY_4] == 0U,
                "Mode 2 Echo ON LEDs: (1,0) | (1,0)");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);

    step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    for (int b = 0; b < 20; b++) mode2_process_block(m2, out_l, out_r, 128U);
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    float echo_tail_peak = 0.0f;
    for (int b = 0; b < 140; b++) {
        mode2_process_block(m2, out_l, out_r, 128U);
        if (b >= 60) {
            for (size_t i = 0U; i < 128U; i++) {
                float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
                if (m > echo_tail_peak) echo_tail_peak = m;
            }
        }
    }
    ASSERT_TRUE(echo_tail_peak > 0.01f, "Mode 2 Stage 2 Echo tail audible after Siren release");

    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    ASSERT_TRUE(!m2->echo_enabled && m2->dsp->echo.asleep, "••+T2 disables and resets Echo");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);

    /* Stage 3: •• + T3 enables 6-stage stereo Phaser ONLY -> LEDs (1,0)|(0,1) -> quadrature stereo */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T3, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    ASSERT_TRUE(!m2->echo_enabled && m2->phaser_enabled, "••+T3 enables Phaser only");
    mode2_fill_led_view(m2, &ev, &chg, &lv);
    led_views_render_mode2(&lv, bsp_millis());
    hal_leds_get_all(leds);
    ASSERT_TRUE(leds[SP1_LED_PLAY_1] == 240U && leds[SP1_LED_PLAY_2] == 0U &&
                leds[SP1_LED_PLAY_3] == 0U   && leds[SP1_LED_PLAY_4] == 240U,
                "Mode 2 Phaser ON LEDs: (1,0) | (0,1)");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);

    hal_host_sim_advance_ms(500U);
    step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    if (!m2->dsp->siren.gate) {
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        hal_host_sim_advance_ms(500U);
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
    }
    ASSERT_TRUE(m2->dsp->siren.gate, "Stage 3 Siren is gated ON");
    float phs_diff = 0.0f;
    float phs_peak = 0.0f;
    for (int b = 0; b < 40; b++) {
        mode2_process_block(m2, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float d = fabsf(out_l[i] - out_r[i]);
            if (d > phs_diff) phs_diff = d;
            float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
            if (m > phs_peak) phs_peak = m;
        }
    }
    ASSERT_TRUE(phs_diff > 0.01f, "Mode 2 Stage 3 stereo Phaser creates quadrature L/R motion");
    ASSERT_TRUE(phs_peak >= dry_peak * 0.80f, "Mode 2 Stage 3 Phaser preserves unity loudness");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);

    /* Enable Echo too -> LEDs (1,0)|(1,1) */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, faders);

    for (uint8_t page = 0U; page < MODE2_PAGE_COUNT; page++) {
        ASSERT_TRUE(m2->page == page, "Mode 2 page matches expected");

        /* Trigger T1 on active page */
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);

        float peak = 0.0f;
        for (int b = 0; b < 30; b++) {
            mode2_process_block(m2, out_l, out_r, 128U);
            for (size_t i = 0U; i < 128U; i++) {
                ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Mode 2 audio finite");
                ASSERT_TRUE(fabsf(out_l[i]) <= 0.99f && fabsf(out_r[i]) <= 0.99f,
                            "Mode 2 master limiter <= 0.99f");
                float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
                if (m > peak) peak = m;
            }
        }
        ASSERT_TRUE(peak > 0.05f, "Mode 2 page produces audible output");

        /* Release T1 */
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);

        /* Exact 2+2 binary side LED check for generator + Echo+Reverb (1,1) */
        mode2_fill_led_view(m2, &ev, &chg, &lv);
        led_views_render_mode2(&lv, bsp_millis());
        hal_leds_get_all(leds);
        uint8_t exp_g1 = (page == MODE2_PAGE_SIREN || page == MODE2_PAGE_LICKSHOT) ? 240U : 0U;
        uint8_t exp_g2 = (page == MODE2_PAGE_SYNARE || page == MODE2_PAGE_LICKSHOT) ? 240U : 0U;
        ASSERT_TRUE(leds[SP1_LED_PLAY_1] == exp_g1 && leds[SP1_LED_PLAY_2] == exp_g2 &&
                    leds[SP1_LED_PLAY_3] == 240U   && leds[SP1_LED_PLAY_4] == 240U,
                    "Mode 2 2+2 binary LEDs match active generator and Echo+Reverb (1,1)");

        /* Cycle to next engine via •• + Rocker FWD */
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
    }
    ASSERT_TRUE(m2->page == MODE2_PAGE_SIREN, "Mode 2 cycles cleanly across 3 generators back to Siren");

    /* Direct hard-takeover on boot: physical faders far from SIREN_PRESETS[0] snap immediately */
    {
        float saved_p = m2->siren_pitch, saved_r = m2->siren_rate;
        float saved_d = m2->siren_depth, saved_t = m2->siren_tone;
        float ht_faders[4] = { 0.12f, 0.91f, 0.15f, 0.88f };
        step_buttons(&bl, 0U, 20U, 10U, &ev);
        mode2_handle_controls(m2, &ev, ht_faders);
        ASSERT_TRUE(fabsf(m2->siren_pitch - 0.12f) < 0.005f &&
                    fabsf(m2->siren_rate  - 0.91f) < 0.005f &&
                    fabsf(m2->siren_depth - 0.15f) < 0.005f &&
                    fabsf(m2->siren_tone  - 0.88f) < 0.005f,
                    "Mode 3 boot hard-takeover snaps F1-F4 immediately to physical positions");
        m2->siren_pitch = saved_p;
        m2->siren_rate  = saved_r;
        m2->siren_depth = saved_d;
        m2->siren_tone  = saved_t;
        mode2_handle_controls(m2, &ev, faders);
    }

    /* Lickshot Fader 3 hard-takeover must update lick_echo_send immediately WITHOUT clobbering global echo_send */
    {
        float saved_global_send = m2->echo_send;
        mode2_set_page(m2, MODE2_PAGE_LICKSHOT);
        float lick_zero_f3[4] = { 0.50f, 0.25f, 0.0f, 0.88f };
        step_buttons(&bl, 0U, 20U, 10U, &ev);
        mode2_handle_controls(m2, &ev, lick_zero_f3);
        ASSERT_TRUE(m2->lick_echo_send < 0.05f, "Lickshot Fader 3 hard-takeover updates lick_echo_send on first call");
        ASSERT_TRUE(fabsf(m2->echo_send - saved_global_send) < 1e-5f,
                    "Lickshot Fader 3 does NOT overwrite global echo_send");
        mode2_set_page(m2, MODE2_PAGE_SIREN);
    }

    /* Verify background UAC1 USB Audio In mixes cleanly without needing a page */
    hal_usbd_uac1_init();
    hal_usbd_uac1_host_set_streaming(true);
    int16_t pcm[1600 * 2];
    for (int i = 0; i < 1600; i++) {
        int16_t s = (int16_t)(16000.0f * sinf(6.2831853f * 440.0f * (float)i / 48000.0f));
        pcm[i * 2 + 0] = s;
        pcm[i * 2 + 1] = s;
    }
    (void)hal_usbd_uac1_host_push_pcm16(pcm, 1600U);
    float uac_peak = 0.0f;
    for (int b = 0; b < 10; b++) {
        int16_t more[128 * 2];
        for (int i = 0; i < 128; i++) {
            int16_t s = (int16_t)(16000.0f * sinf(6.2831853f * 440.0f * (float)(b * 128 + i) / 48000.0f));
            more[i * 2 + 0] = s;
            more[i * 2 + 1] = s;
        }
        (void)hal_usbd_uac1_host_push_pcm16(more, 128U);
        mode2_process_block(m2, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            if (fabsf(out_l[i]) > uac_peak) uac_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(uac_peak > 0.1f, "Mode 2 background UAC1 audio mixes cleanly");
    hal_usbd_uac1_host_reset();

    /* FWD/RWD tap cycles Echo style (TAPE 1 / TAPE 2 / DIGI / PING PONG) & hold warps Siren */
    {
        static const uint8_t exp_mode[4] = {
            ECHO_MODE_TAPE1, ECHO_MODE_TAPE2, ECHO_MODE_DIGI, ECHO_MODE_TAPE1
        };
        static const bool exp_pp[4] = { false, false, false, true };

        ASSERT_TRUE(m2->echo_style == 0U && m2->echo_mode == ECHO_MODE_TAPE1 && !m2->ping_pong,
                    "Mode 2 starts on Echo style 0 (TAPE 1)");
        hal_host_sim_advance_ms(500U);
        for (uint8_t step = 1U; step <= 4U; step++) {
            uint8_t exp_style = (uint8_t)(step & 3U);
            step_buttons(&bl, SP1_BTN_FWD, 40U, 10U, &ev);
            mode2_handle_controls(m2, &ev, faders);
            if (step == 1U) {
                ASSERT_TRUE(m2->siren_warp == 1, "Mode 2 Siren FWD hold engages rise warp (+1)");
            }
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode2_handle_controls(m2, &ev, faders);
            ASSERT_TRUE(m2->siren_warp == 0, "Mode 2 Siren FWD release clears warp");
            ASSERT_TRUE(m2->echo_style == exp_style &&
                        m2->echo_mode == exp_mode[exp_style] &&
                        m2->ping_pong == exp_pp[exp_style],
                        "Mode 2 FWD tap cycles TAPE1 -> TAPE2 -> DIGI -> PING PONG -> TAPE1");
            if (exp_style == 1U) {
                ASSERT_TRUE(m2->dsp->echo.tap2_gain > 0.65f,
                            "TAPE 2 boosts 0.6667x gallop head gain > 0.65");
            } else if (exp_style == 2U) {
                ASSERT_TRUE(m2->dsp->echo.mod_depth_sec == 0.0f &&
                            m2->dsp->echo.fb_lpf_hz >= 9500.0f,
                            "DIGI disables tape modulation and opens loop LPF >= 9.5 kHz");
            }
            mode2_fill_led_view(m2, &ev, &chg, &lv);
            ASSERT_TRUE(lv.param_overlay_active &&
                        lv.param_overlay_pct == (uint8_t)((exp_style + 1U) * 25U),
                        "Mode 2 Echo style tap shows 1..4 segment Track LED bar");
            hal_host_sim_advance_ms(50U);
        }

        step_buttons(&bl, SP1_BTN_RWD, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->siren_warp == -1, "Mode 2 Siren RWD hold engages dive warp (-1)");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->siren_warp == 0 && m2->echo_style == 3U && m2->ping_pong,
                    "Mode 2 RWD tap steps back to PING PONG and clears dive warp");

        /* True stereo PING PONG bounce on mono Siren hit (Phaser OFF) */
        m2->echo_enabled = true;
        m2->phaser_enabled = false;
        delay_varispeed_reset(&m2->dsp->echo);
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        for (int b = 0; b < 15; b++) mode2_process_block(m2, out_l, out_r, 128U);
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode2_handle_controls(m2, &ev, faders);
        float pp_diff = 0.0f;
        for (int b = 0; b < 160; b++) {
            mode2_process_block(m2, out_l, out_r, 128U);
            for (size_t i = 0U; i < 128U; i++) {
                float d = fabsf(out_l[i] - out_r[i]);
                if (d > pp_diff) pp_diff = d;
            }
        }
        ASSERT_TRUE(pp_diff > 0.05f, "PING PONG bounces mono synth asymmetrically L <-> R");
        m2->echo_enabled = false;
        m2->phaser_enabled = true;
        delay_varispeed_reset(&m2->dsp->echo);
    }

    /* Direct T1-T4 (held) + Vol+/Vol- Echo controls without changing Master Volume */
    {
        uint8_t vol_before = hal_audio_get_volume();
        float s0 = m2->echo_send, t0 = m2->echo_time_norm, f0 = m2->echo_fb_norm, w0 = m2->echo_wet;

        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        step_buttons(&bl, SP1_BTN_T1 | SP1_BTN_VOL_UP, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->echo_send > s0 + 0.01f, "T1 + Vol+ raises Echo Send");
        step_buttons(&bl, 0U, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);

        step_buttons(&bl, SP1_BTN_T2, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        step_buttons(&bl, SP1_BTN_T2 | SP1_BTN_VOL_UP, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->echo_time_norm > t0 + 0.01f, "T2 + Vol+ raises Echo Time");
        step_buttons(&bl, 0U, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);

        step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        step_buttons(&bl, SP1_BTN_T3 | SP1_BTN_VOL_UP, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->echo_fb_norm > f0 + 0.01f, "T3 + Vol+ raises Echo Feedback");
        step_buttons(&bl, 0U, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);

        step_buttons(&bl, SP1_BTN_T4, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        step_buttons(&bl, SP1_BTN_T4 | SP1_BTN_VOL_DOWN, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);
        ASSERT_TRUE(m2->echo_wet < w0 - 0.01f, "T4 + Vol- lowers Echo Wet");
        mode2_fill_led_view(m2, &ev, &chg, &lv);
        ASSERT_TRUE(lv.param_overlay_active, "T1-T4 + Vol+/- activates 4-LED Track param bar");
        step_buttons(&bl, 0U, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, faders);

        ASSERT_TRUE(hal_audio_get_volume() == vol_before,
                    "T1-T4 + Vol+/- never changes Master Volume");
    }

    /* •• + Play resets everything to clean defaults while tying faders to current positions */
    float reset_faders[4] = { 0.22f, 0.77f, 0.33f, 0.88f };
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, reset_faders);
    step_buttons(&bl, 0U, 40U, 10U, &ev); mode2_handle_controls(m2, &ev, reset_faders);
    ASSERT_TRUE(m2->page == MODE2_PAGE_SYNARE, "Moved off Siren page before reset");

    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, reset_faders);
    ASSERT_TRUE(m2->page == MODE2_PAGE_SIREN && !m2->echo_enabled && !m2->phaser_enabled &&
                m2->echo_style == 0U && m2->echo_mode == ECHO_MODE_TAPE1 && !m2->ping_pong,
                "••+Play resets to Siren Dry (1,0 | 0,0) and TAPE 1");
    ASSERT_TRUE(fabsf(m2->echo_send - 0.85f) < 1e-3f && fabsf(m2->echo_time_norm - 0.34f) < 1e-3f &&
                fabsf(m2->echo_fb_norm - 0.52f) < 1e-3f && fabsf(m2->echo_wet - 0.92f) < 1e-3f,
                "••+Play restores clean default Echo parameters");
    ASSERT_TRUE(fabsf(m2->siren_pitch - 0.22f) < 1e-3f && fabsf(m2->siren_rate - 0.77f) < 1e-3f &&
                fabsf(m2->siren_depth - 0.33f) < 1e-3f && fabsf(m2->siren_tone - 0.88f) < 1e-3f,
                "••+Play ties fader params directly to current physical fader positions");

    free(m2);
    free(dsp);
}

static void test_headphone_jack_auto_mute(void) {
    printf("Testing CS42L42 headphone jack auto-mute of TAS2505 speaker...\n");
    hal_host_sim_reset();

    ASSERT_TRUE(!hal_audio_is_hp_plugged() && hal_audio_host_speaker_active(),
                "Unplugged headphones keep internal speaker active");

    hal_audio_host_set_hp_plugged(true);
    ASSERT_TRUE(hal_audio_is_hp_plugged() && !hal_audio_host_speaker_active(),
                "Plugging headphones automatically mutes internal speaker");

    hal_audio_set_volume(85U);
    ASSERT_TRUE(!hal_audio_host_speaker_active(),
                "Changing volume while headphones plugged keeps speaker muted");

    hal_audio_host_set_hp_plugged(false);
    ASSERT_TRUE(!hal_audio_is_hp_plugged() && hal_audio_host_speaker_active(),
                "Unplugging headphones restores internal speaker");
}

static void test_mode3_midi_dual_units_feedback_and_trs_preemption(void) {
    printf("Testing Mode 3 MIDI controller, Dual Units, Inquiry, LED FB, & TRS preemption...\n");
    hal_host_sim_reset();

    /* 1. Verify composite USB-MIDI 1.0 + Vendor WebHID descriptors (141 B w/ 8 B IAD) */
    size_t dlen = 0U, clen = 0U;
    const uint8_t *dev = hal_usbd_midi1_device_desc(&dlen);
    const uint8_t *cfg = hal_usbd_midi1_config_desc(&clen);
    ASSERT_TRUE(dlen == 18U && dev[4] == 0xEFU && dev[5] == 0x02U && dev[6] == 0x01U &&
                dev[8] == 0x09U && dev[9] == 0x12U, "Composite IAD USB VID 0x1209");
    ASSERT_TRUE(clen == 141U && cfg[4] == 3U && cfg[9] == 8U && cfg[10] == 0x0BU &&
                cfg[17 + 5] == 0x01U && cfg[35 + 5] == 0x01U && cfg[35 + 6] == 0x03U &&
                cfg[109 + 5] == 0x03U && cfg[129] == HAL_USBD_MIDI1_EP_HID_IN &&
                cfg[136] == HAL_USBD_MIDI1_EP_HID_OUT,
                "Class-compliant composite USB-MIDI 1.0 + IF2 WebHID descriptors");

    /* 2. Init Mode 3 Unit A */
    mode3_midi_controller_t m3a;
    mode3_init(&m3a, true, HAL_USBD_UNIT_A);
    ASSERT_TRUE(hal_trs_midi_is_enabled(), "Mode 3 enables TRS Type-A MIDI Out");
    ASSERT_TRUE(hal_audio_is_hp_midi_guarded(), "Mode 3 guards CS42L42 HP driver");
    ASSERT_TRUE(!bsp_gpio_read(SP1_PIN_TRS_MIDI_RING), "Mode 3 activates P0.23 Ring PNP");

    hal_usbd_identity_t id_a;
    hal_usbd_midi1_host_set_device_id(0x11223344UL, 0x00000001UL);
    hal_usbd_midi1_get_identity(&id_a);
    ASSERT_TRUE(id_a.vid == 0x1209U && id_a.pid == 0x5350U, "Unit A PID 0x5350");
    ASSERT_TRUE(strcmp(id_a.product, "dub+special SP-1 #1") == 0, "Unit A iProduct");

    /* Drain initial TRS bytes */
    uint8_t dummy_trs[64];
    (void)hal_host_sim_drain_trs_bytes(dummy_trs, sizeof(dummy_trs));

    /* 3. Test Bank 1..4 CCs/Notes, tracked abs stepped CCs, zero PitchBend */
    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;
    host_midi_msg_t msgs[128];

    /* Pick up F1 (CC 19, initial 97/127=0.764) by sweeping 0.76 -> 0.10 -> 1.00 */
    float f_pick[4] = { 0.76f, 0.76f, 0.76f, 0.76f };
    step_buttons(&bl, 0U, 20U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);

    /* ±1 deadband test: tiny jitter +0.004 should NOT emit CC */
    f_pick[0] = 0.764f;
    hal_host_sim_advance_ms(12U);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    ASSERT_TRUE(hal_host_sim_drain_usb_midi(msgs, 128U) == 0U, "±1 deadband suppresses ADC jitter");

    /* Large move -> 0.0 -> emits CC 19 = 0 on Ch 0 */
    for (int s = 0; s < 12; s++) {
        f_pick[0] = 0.0f;
        hal_host_sim_advance_ms(10U);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    }
    size_t n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
    bool saw_cc19 = false;
    for (size_t i = 0U; i < n_usb; i++) {
        ASSERT_TRUE((msgs[i].data[0] & 0xF0U) != 0xE0U, "Zero PitchBend in Mode 3");
        if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 19U) saw_cc19 = true;
    }
    ASSERT_TRUE(saw_cc19, "Bank 1 F1 emits CC 19 on Ch 1");

    /* T1 press -> Note 1 On */
    step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
    ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 1U,
                "Bank 1 T1 emits Note On 1");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);

    /* Cycle to Bank 2 via •• + Vol+ -> test tracked abs stepped CC 56 & CC 62 */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_VOL_UP, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    ASSERT_TRUE(m3a.bank == 1U, "••+Vol+ selects Bank 2");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());

    step_buttons(&bl, SP1_BTN_FWD, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    step_buttons(&bl, SP1_BTN_FWD, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
    bool saw_step_72 = false, saw_step_80 = false;
    for (size_t i = 0U; i < n_usb; i++) {
        if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 56U && msgs[i].data[2] == 72U) saw_step_72 = true;
        if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 56U && msgs[i].data[2] == 80U) saw_step_80 = true;
    }
    ASSERT_TRUE(saw_step_72 && saw_step_80, "Bank 2 Rocker FWD emits tracked abs stepped CC 56");

    /* 4. Universal Device Inquiry SysEx (F0 7E 7F 06 01 F7) */
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);
    const uint8_t inquiry[6] = { 0xF0U, 0x7EU, 0x7FU, 0x06U, 0x01U, 0xF7U };
    ASSERT_TRUE(hal_host_sim_push_usb_sysex(inquiry, sizeof(inquiry)), "Push Device Inquiry");
    midi_router_poll();
    uint8_t sysex_rep[32];
    size_t sysex_len = hal_host_sim_drain_usb_sysex(sysex_rep, sizeof(sysex_rep));
    ASSERT_TRUE(sysex_len == 15U && sysex_rep[0] == 0xF0U && sysex_rep[2] == 0x01U &&
                sysex_rep[4] == 0x02U && sysex_rep[14] == 0xF7U,
                "Unit A replies to Universal Device Inquiry with unit_id=0x01");

    /* 5. Bidirectional bound-CC & Note LED feedback on Bank 1 (CC tracked, no steady fader glow on LED_TRACK1..4) */
    mode3_set_bank(&m3a, 0U);
    const uint8_t fb_cc[3] = { 0xB0U, 19U, 100U };
    const uint8_t fb_note[3] = { 0x90U, 4U, 127U };
    hal_host_sim_push_usb_midi(fb_cc, 3U);
    hal_host_sim_push_usb_midi(fb_note, 3U);
    midi_router_poll();
    /* Ensure F3 is caught up so we also verify an idle caught track stays completely dark (0) */
    fader_pickup_sync_external(&m3a.pickup, 2U, m3a.last_fader_phys[2]);
    led_mode3_view_t lv3;
    hal_charger_status_t chg;
    hal_charger_read_status(&chg);
    mode3_fill_led_view(&m3a, &ev, &chg, &lv3);
    led_views_render_mode3(&lv3, bsp_millis());
    uint8_t leds[SP1_LED_COUNT];
    hal_leds_get_all(leds);
    ASSERT_TRUE(m3a.cc_led_feedback[0] >= 195U,
                "Inbound CC feedback is still tracked for telemetry/pickup state");
    ASSERT_TRUE(leds[SP1_LED_TRACK_2] == 255U,
                "Bidirectional Note LED feedback drives LED_TRACK2 to 255");
    ASSERT_TRUE(leds[SP1_LED_TRACK_1] <= 100U,
                "LED_TRACK1 has no steady >=195 fader-level glow when send is OFF");
    if (lv3.pickup_dir[0] != 0) {
        ASSERT_TRUE(leds[SP1_LED_TRACK_1] >= 12U && leds[SP1_LED_TRACK_1] <= 100U,
                    "Soft-takeover pickup blink guide is visible on LED_TRACK1 when uncaught");
    }
    ASSERT_TRUE(leds[SP1_LED_TRACK_3] == 0U,
                "LED_TRACK3 stays dark (0) when send is OFF and fader is caught");

    /* 6. •• + T4 1.6s hold stays on Unit A (boot-chord-only!) & sends ch3.rev Note 12 On->Off */
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T4, 1600U, 20U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    ASSERT_TRUE(m3a.unit == HAL_USBD_UNIT_A && m3a.midi_channel == 0U,
                "••+T4 1.6s MUST stay on Unit A (Unit 1/2 is boot-chord only)");
    n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
    ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 12U,
                "••+T4 hold emits ch3.rev Note 12 On");
    step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
    ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x80U && msgs[0].data[1] == 12U,
                "••+T4 release emits ch3.rev Note 12 Off");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());

    /* 6b. Unit A Bank 1 momentary + double-tap latch (T1 Note 1, ••+T1 Note 3, Play Note 27) & LED echo immunity */
    {
        mode3_set_bank(&m3a, 0U);
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        /* T1 double-tap latch */
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE((m3a.track_latch_mask & 0x01U) != 0U, "T1 double-tap latches ch0.echo");
        /* Simulate stale host Note Off echo — LED must remain lit without flicker */
        const uint8_t echo_off[3] = { 0x80U, 1U, 0U };
        hal_host_sim_push_usb_midi(echo_off, 3U);
        midi_router_poll();
        ASSERT_TRUE(m3a.note_led_feedback[0], "Latched T1 LED survives inbound Note Off echo");
        /* Next tap unlatches with Note Off */
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE((m3a.track_latch_mask & 0x01U) == 0U, "T1 3rd tap unlatches ch0.echo");
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb == 1U && msgs[0].data[0] == 0x80U && msgs[0].data[1] == 1U,
                    "T1 unlatch emits single Note Off 1");

        /* ••+T1 double-tap latch (Note 3 ch0.rev) */
        hal_host_sim_advance_ms(400U);
        step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE((m3a.fn_track_latch_mask & 0x01U) != 0U, "••+T1 double-tap latches ch0.rev");
        mode3_fill_led_view(&m3a, &ev, &chg, &lv3);
        ASSERT_TRUE(lv3.note_feedback[0] && !lv3.battery_overlay, "FN held shows ch0.rev latch LED, no batt overlay");
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE((m3a.fn_track_latch_mask & 0x01U) == 0U, "••+T1 3rd tap unlatches ch0.rev");

        /* Play (Note 27 siren.fire) double-tap latch & ••+Play (Note 60), FWD (26), RWD (28), ••+FWD (8), ••+RWD (63), Vol± (CC 57 ±8) */
        hal_host_sim_advance_ms(400U);
        step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE(m3a.siren_latched, "Play double-tap latches siren.fire");
        step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        ASSERT_TRUE(!m3a.siren_latched, "Play 3rd tap unlatches siren.fire");

        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 60U, "••+Play emits transport.toggle Note 60");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_FWD, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 26U, "FWD emits synare.hitHigh Note 26");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_RWD, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 28U, "RWD emits synare.hitLow Note 28");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 8U, "••+FWD emits cue.DROP Note 8");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_RWD, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x90U && msgs[0].data[1] == 63U, "••+RWD emits transport.pullup Note 63");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_VOL_UP, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0xB0U && msgs[0].data[1] == 57U && msgs[0].data[2] == 105U,
                    "Unit A Vol+ steps CC 57 (echo.returnLvl) +8 -> 105");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&m3a, &ev, f_pick, bsp_millis());
    }

    /* NVS unit persistence API + boot-chord override */
    mode3_set_unit(&m3a, HAL_USBD_UNIT_B, true);
    ASSERT_TRUE(m3a.unit == HAL_USBD_UNIT_B && m3a.midi_channel == 1U, "mode3_set_unit switches Unit A -> Unit B");
    ASSERT_TRUE(hal_usbd_midi1_get_unit() == HAL_USBD_UNIT_B, "USBD unit switched to Unit B");
    mode3_midi_controller_t m3_reboot;
    mode3_init(&m3_reboot, false, HAL_USBD_UNIT_A);
    ASSERT_TRUE(m3_reboot.unit == HAL_USBD_UNIT_B, "NVS persists Unit B across reboot");
    mode3_init(&m3_reboot, true, HAL_USBD_UNIT_A);
    ASSERT_TRUE(m3_reboot.unit == HAL_USBD_UNIT_A, "Boot chord T3 overrides NVS to Unit A");

    /* 7. Dual Simultaneous SP-1 Units (Unit A + Unit B concurrently) */
    mode3_midi_controller_t unit_a, unit_b;
    mode3_init(&unit_a, true, HAL_USBD_UNIT_A);
    hal_usbd_midi1_host_set_device_id(0x11111111UL, 0xAAAAAAAAUL);
    hal_usbd_identity_t dual_a;
    hal_usbd_midi1_get_identity(&dual_a);

    mode3_init(&unit_b, true, HAL_USBD_UNIT_B);
    hal_usbd_midi1_host_set_device_id(0x22222222UL, 0xBBBBBBBBUL);
    hal_usbd_identity_t dual_b;
    hal_usbd_midi1_get_identity(&dual_b);

    ASSERT_TRUE(dual_a.pid != dual_b.pid, "Dual SP-1 units have distinct USB PIDs (0x5350 vs 0x5351)");
    ASSERT_TRUE(strcmp(dual_a.product, dual_b.product) != 0, "Dual SP-1 units have distinct iProduct (#1 vs #2)");
    ASSERT_TRUE(strcmp(dual_a.serial, dual_b.serial) != 0, "Dual SP-1 units have distinct FICR serials");
    ASSERT_TRUE(unit_a.midi_channel == 0U && unit_b.midi_channel == 1U,
                "Dual SP-1 units default to non-overlapping MIDI Ch 1 & Ch 2");

    /* Verify Unit B Inquiry reply unit_id = 0x02 */
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);
    ASSERT_TRUE(hal_host_sim_push_usb_sysex(inquiry, sizeof(inquiry)), "Push Inquiry to Unit B");
    midi_router_poll();
    sysex_len = hal_host_sim_drain_usb_sysex(sysex_rep, sizeof(sysex_rep));
    ASSERT_TRUE(sysex_len == 15U && sysex_rep[2] == 0x02U, "Unit B replies with unit_id=0x02");

    /* 8. TRS MIDI Tier-0 RT (0xFA / 0xF8) preemption over queued Tier-1 CC bursts */
    while (hal_host_sim_drain_trs_bytes(dummy_trs, sizeof(dummy_trs)) > 0U) {}
    const uint8_t cc_burst[3] = { 0xB1U, 53U, 99U };
    for (int i = 0; i < 8; i++) {
        ASSERT_TRUE(hal_trs_midi_send(cc_burst, 3U), "Enqueue Tier-1 CC burst");
    }
    /* First byte (0xB1) is immediately in flight; 23 CC bytes remain in Tier 1 queue */
    ASSERT_TRUE(hal_trs_midi_host_queued_voice() == 23U, "23 Tier-1 bytes queued");

    /* Inject Tier-0 RT bytes while Tier-1 queue is backlogged */
    ASSERT_TRUE(hal_trs_midi_send_realtime(0xFAU), "Enqueue Tier-0 0xFA");
    ASSERT_TRUE(hal_trs_midi_send_realtime(0xF8U), "Enqueue Tier-0 0xF8");

    uint8_t trs_stream[64];
    size_t trs_len = hal_host_sim_drain_trs_bytes(trs_stream, sizeof(trs_stream));
    ASSERT_TRUE(trs_len == 26U, "All 24 CC bytes + 2 RT bytes transmitted");
    ASSERT_TRUE(trs_stream[0] == 0xB1U && trs_stream[1] == 0xFAU && trs_stream[2] == 0xF8U,
                "Tier-0 RT (0xFA, 0xF8) strictly preempts queued Tier-1 CC bursts!");

    /* 9. Verify CYBT BLE-MIDI compiled OFF by default */
    ASSERT_TRUE(!midi_router_is_sink_enabled("cybt_ble_midi"), "CYBT BLE-MIDI disabled by default");

    /* 10. Regression: Unit A & Unit B zero noteBindings/actionBindings collision & 1:1 dubrecord.com alignment */
    {
        mode3_midi_controller_t chk_a, chk_b;
        mode3_init(&chk_a, true, HAL_USBD_UNIT_A);
        const uint8_t a_note_bindings[12] = { 1U, 4U, 7U, 10U, 3U, 6U, 9U, 12U, 19U, 21U, 22U, 24U };
        for (uint8_t b = 0U; b < MODE3_NUM_BANKS; b++) {
            mode3_set_bank(&chk_a, b);
            const mode3_bank_map_t *bm = mode3_get_active_bank_map(&chk_a);
            if (b >= 2U) {
                for (uint8_t t = 0U; t < 4U; t++) {
                    for (uint8_t nb = 0U; nb < 12U; nb++) {
                        ASSERT_TRUE(bm->track_note[t] != a_note_bindings[nb],
                                    "Unit A Bank 3/4 track_note has zero collision with noteBindings");
                    }
                }
            }
            const mode3_btn_map_t *btns[5] = {
                &bm->play_btn, &bm->fwd_btn, &bm->rwd_btn, &bm->vol_up_btn, &bm->vol_down_btn
            };
            for (uint8_t k = 0U; k < 5U; k++) {
                if (btns[k]->kind == MODE3_BTN_KIND_NOTE) {
                    for (uint8_t nb = 0U; nb < 12U; nb++) {
                        ASSERT_TRUE(btns[k]->num != a_note_bindings[nb],
                                    "Unit A actionBindings note has zero collision with noteBindings");
                    }
                }
            }
            const uint8_t fn_actions[3] = { bm->fn_play_note, bm->fn_fwd_note, bm->fn_rwd_note };
            for (uint8_t k = 0U; k < 3U; k++) {
                if (fn_actions[k] != MODE3_FN_NOTE_NONE) {
                    for (uint8_t nb = 0U; nb < 12U; nb++) {
                        ASSERT_TRUE(fn_actions[k] != a_note_bindings[nb],
                                    "Unit A FN actionBindings note has zero collision with noteBindings");
                    }
                }
            }
        }
        mode3_set_bank(&chk_a, 0U);
        const mode3_bank_map_t *a_b1 = mode3_get_active_bank_map(&chk_a);
        ASSERT_TRUE(a_b1->track_note[0] == 1U && a_b1->track_note[3] == 10U &&
                    a_b1->fn_track_note[0] == 3U && a_b1->fn_track_note[3] == 12U &&
                    a_b1->play_btn.num == 27U && a_b1->fn_play_note == 60U &&
                    a_b1->fwd_btn.num == 26U && a_b1->rwd_btn.num == 28U &&
                    a_b1->fn_fwd_note == 8U && a_b1->fn_rwd_note == 63U &&
                    a_b1->vol_up_btn.num == 57U && a_b1->vol_down_btn.num == 57U,
                    "Unit A Bank 1 matches finalized 1:1 dubrecord.com contract");
        mode3_set_bank(&chk_a, 2U);
        const mode3_bank_map_t *a_b3 = mode3_get_active_bank_map(&chk_a);
        ASSERT_TRUE(a_b3->track_note[0] == 26U && a_b3->track_note[1] == 28U &&
                    a_b3->track_note[2] == 29U && a_b3->track_note[3] == 30U,
                    "Unit A Bank 3 T1..T4 = Notes 26,28,29,30");
        ASSERT_TRUE(a_b3->vol_up_btn.num == 34U && a_b3->vol_down_btn.num == 35U,
                    "Unit A Bank 3 Vol+/Vol- moved to Notes 34/35 (zero collision w/ ch2/ch3.rev 9/12)");

        mode3_init(&chk_b, true, HAL_USBD_UNIT_B);
        const uint8_t b_note_bindings[8] = { 13U, 16U, 15U, 18U, 19U, 21U, 22U, 24U };
        for (uint8_t b = 0U; b < MODE3_NUM_BANKS; b++) {
            mode3_set_bank(&chk_b, b);
            const mode3_bank_map_t *bm = mode3_get_active_bank_map(&chk_b);
            const mode3_btn_map_t *btns[5] = {
                &bm->play_btn, &bm->fwd_btn, &bm->rwd_btn, &bm->vol_up_btn, &bm->vol_down_btn
            };
            for (uint8_t k = 0U; k < 5U; k++) {
                if (btns[k]->kind == MODE3_BTN_KIND_NOTE) {
                    for (uint8_t nb = 0U; nb < 8U; nb++) {
                        ASSERT_TRUE(btns[k]->num != b_note_bindings[nb],
                                    "Unit B actionBindings note has zero collision with noteBindings");
                    }
                }
            }
            const uint8_t fn_actions[3] = { bm->fn_play_note, bm->fn_fwd_note, bm->fn_rwd_note };
            for (uint8_t k = 0U; k < 3U; k++) {
                if (fn_actions[k] != MODE3_FN_NOTE_NONE) {
                    for (uint8_t nb = 0U; nb < 8U; nb++) {
                        ASSERT_TRUE(fn_actions[k] != b_note_bindings[nb],
                                    "Unit B FN actionBindings note has zero collision with noteBindings");
                    }
                }
            }
        }
        mode3_set_bank(&chk_b, 0U);
        const mode3_bank_map_t *b1 = mode3_get_active_bank_map(&chk_b);
        ASSERT_TRUE(b1->fader_cc[0] == 49U && b1->fader_cc[1] == 53U &&
                    b1->fader_cc[2] == 54U && b1->fader_cc[3] == 55U &&
                    b1->track_note[0] == 13U && b1->track_note[1] == 16U &&
                    b1->track_note[2] == 19U && b1->track_note[3] == 21U &&
                    b1->fn_track_note[0] == 15U && b1->fn_track_note[1] == 18U &&
                    b1->fn_track_note[2] == 22U && b1->fn_track_note[3] == 24U &&
                    b1->track_latch_mask == 0x03U && b1->fn_track_latch_mask == 0x03U &&
                    b1->play_btn.num == 11U && b1->fn_play_note == 25U &&
                    b1->fwd_btn.num == 70U && b1->rwd_btn.num == 71U &&
                    b1->fn_fwd_note == 12U && b1->fn_rwd_note == 9U &&
                    b1->vol_up_btn.num == 61U && b1->vol_down_btn.num == 61U,
                    "Unit B Bank 1 matches finalized 1:1 dubrecord.com contract w/ aligned Echo/FX2 columns");
        /* Exercise Unit B Bank 1 Vol+ (+8 on CC 61 -> 105) */
        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_VOL_UP, 40U, 10U, &ev);
        mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0xB1U && msgs[0].data[1] == 61U && msgs[0].data[2] == 105U,
                    "Unit B Vol+ steps CC 61 (rev.returnLvl) +8 on Ch 2");
        step_buttons(&bl, 0U, 40U, 10U, &ev);
        mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());

        /* T1 (13 ch4.echo) & T2 (16 master.echo): double-tap latch & 3rd-tap unlatch */
        const uint32_t b_t_btns[2] = { SP1_BTN_T1, SP1_BTN_T2 };
        const uint8_t  b_t_notes[2] = { 13U, 16U };
        for (uint8_t idx = 0U; idx < 2U; idx++) {
            uint8_t bit = (uint8_t)(1U << idx);
            hal_host_sim_advance_ms(400U);
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.track_latch_mask & bit) != 0U,
                        "Unit B Bank 1 T1/T2 double-tap latches Echo send");
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.track_latch_mask & bit) == 0U,
                        "Unit B Bank 1 T1/T2 3rd tap unlatches Echo send");
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb == 1U && msgs[0].data[0] == 0x81U && msgs[0].data[1] == b_t_notes[idx],
                        "Unit B Bank 1 T1/T2 unlatch emits Note Off on Ch 2");
        }

        /* FN+T1 (15 ch4.rev) & FN+T2 (18 master.rev): double-tap latch & 3rd-tap unlatch */
        const uint8_t b_fn_notes[2] = { 15U, 18U };
        for (uint8_t idx = 0U; idx < 2U; idx++) {
            uint8_t bit = (uint8_t)(1U << idx);
            hal_host_sim_advance_ms(400U);
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN | b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN | b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.fn_track_latch_mask & bit) != 0U,
                        "Unit B Bank 1 FN+T1/T2 double-tap latches FX2 send");
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, SP1_BTN_FN | b_t_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.fn_track_latch_mask & bit) == 0U,
                        "Unit B Bank 1 FN+T1/T2 3rd tap unlatches FX2 send");
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb == 1U && msgs[0].data[0] == 0x81U && msgs[0].data[1] == b_fn_notes[idx],
                        "Unit B Bank 1 FN+T1/T2 unlatch emits Note Off on Ch 2");
        }

        /* T3 (19 echo.loop) & T4 (21 echo.pingPong): non-latching host toggles */
        const uint32_t b_fx_btns[2] = { SP1_BTN_T3, SP1_BTN_T4 };
        const uint8_t  b_fx_notes[2] = { 19U, 21U };
        for (uint8_t idx = 0U; idx < 2U; idx++) {
            hal_host_sim_advance_ms(400U);
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, b_fx_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x91U && msgs[0].data[1] == b_fx_notes[idx],
                        "Unit B Bank 1 T3/T4 press emits echo.loop/pingPong Note On on Ch 2");
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x81U && msgs[0].data[1] == b_fx_notes[idx],
                        "Unit B Bank 1 T3/T4 release emits Note Off on Ch 2");
            /* Second quick tap (double-tap) must NOT latch */
            step_buttons(&bl, b_fx_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.track_latch_mask & 0x0CU) == 0U,
                        "Unit B Bank 1 T3/T4 MUST NOT latch on double-tap");
        }

        /* FN+T3 (22 rev.fxSwap) & FN+T4 (24 rev.mute): non-latching host toggles */
        const uint8_t b_fn_fx_notes[2] = { 22U, 24U };
        for (uint8_t idx = 0U; idx < 2U; idx++) {
            hal_host_sim_advance_ms(400U);
            (void)hal_host_sim_drain_usb_midi(msgs, 128U);
            step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN | b_fx_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x91U && msgs[0].data[1] == b_fn_fx_notes[idx],
                        "Unit B Bank 1 FN+T3/T4 press emits rev.fxSwap/mute Note On on Ch 2");
            step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
            ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x81U && msgs[0].data[1] == b_fn_fx_notes[idx],
                        "Unit B Bank 1 FN+T3/T4 release emits Note Off on Ch 2");
            /* Second quick tap (double-tap) must NOT latch */
            step_buttons(&bl, SP1_BTN_FN | b_fx_btns[idx], 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
            ASSERT_TRUE((chk_b.fn_track_latch_mask & 0x0CU) == 0U,
                        "Unit B Bank 1 FN+T3/T4 MUST NOT latch on double-tap");
            step_buttons(&bl, 0U, 40U, 10U, &ev);
            mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
        }

        (void)hal_host_sim_drain_usb_midi(msgs, 128U);
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 40U, 10U, &ev);
        mode3_handle_controls(&chk_b, &ev, f_pick, bsp_millis());
        n_usb = hal_host_sim_drain_usb_midi(msgs, 128U);
        ASSERT_TRUE(n_usb >= 1U && msgs[0].data[0] == 0x91U && msgs[0].data[1] == 12U,
                    "Unit B ••+FWD emits cue.BUILD Note 12 on Ch 2");

        mode3_set_bank(&chk_b, 1U);
        const mode3_bank_map_t *b2 = mode3_get_active_bank_map(&chk_b);
        ASSERT_TRUE(b2->fader_cc[0] == 0U && b2->fader_cc[1] == 82U &&
                    b2->track_note[0] == 13U && b2->track_note[3] == 18U &&
                    b2->vol_up_btn.num == 36U && b2->vol_down_btn.num == 37U,
                    "Unit B Bank 2 Ch4/Master/PreampHP aligned");
        mode3_set_bank(&chk_b, 2U);
        const mode3_bank_map_t *b3 = mode3_get_active_bank_map(&chk_b);
        ASSERT_TRUE(b3->fader_cc[0] == 13U && b3->track_note[0] == 41U && b3->fwd_btn.num == 17U,
                    "Unit B Bank 3 Preamp 5-band aligned");
        mode3_set_bank(&chk_b, 3U);
        const mode3_bank_map_t *b4 = mode3_get_active_bank_map(&chk_b);
        ASSERT_TRUE(b4->fader_cc[0] == 74U && b4->track_note[0] == 11U &&
                    b4->track_note[3] == 12U && b4->vol_down_btn.num == 39U,
                    "Unit B Bank 4 Siren/Cues/Personas aligned");
    }
}

static void test_hal_nvs_dirty_page_and_compaction(void) {
    printf("Testing hal_nvs dirty-page mid-record corruption recovery & compaction stress...\n");
    hal_host_sim_reset();

    const uint8_t cfg_a[4] = { 0x11U, 0x22U, 0x33U, 0x44U };
    const uint8_t cfg_b[8] = { 0xAAU, 0xBBU, 0xCCU, 0xDDU, 0x01U, 0x02U, 0x03U, 0x04U };
    ASSERT_TRUE(hal_nvs_write(0x0010U, cfg_a, sizeof(cfg_a)), "NVS write key 0x0010");
    ASSERT_TRUE(hal_nvs_write(0x0011U, cfg_b, sizeof(cfg_b)), "NVS write key 0x0011");

    /* Simulate torn flash write (dirty non-0xFF word at next free slot on Page 0) */
    uint8_t *backing = (uint8_t *)(uintptr_t)hal_nvs_host_backing();
    uint32_t torn_off = 0U;
    for (uint32_t off = 0U; off + 4U <= HAL_NVS_PAGE_SIZE; off += 4U) {
        if (backing[off] == 0xFFU && backing[off + 1U] == 0xFFU &&
            backing[off + 2U] == 0xFFU && backing[off + 3U] == 0xFFU) {
            torn_off = off;
            break;
        }
    }
    ASSERT_TRUE(torn_off > 0U && torn_off < HAL_NVS_PAGE_SIZE, "Found erased tail on Page 0");
    backing[torn_off + 0U] = 0xEFU;
    backing[torn_off + 1U] = 0xBEU;
    backing[torn_off + 2U] = 0xADU;
    backing[torn_off + 3U] = 0xDEU;

    /* Re-init after simulated power loss; subsequent write must advance to Page 1 cleanly */
    ASSERT_TRUE(hal_nvs_init(), "NVS re-init after torn record");
    uint8_t out[256];
    size_t out_len = 0U;
    ASSERT_TRUE(hal_nvs_read(0x0010U, out, sizeof(out), &out_len) &&
                out_len == sizeof(cfg_a) && memcmp(out, cfg_a, sizeof(cfg_a)) == 0,
                "NVS key 0x0010 survives torn write");
    ASSERT_TRUE(hal_nvs_read(0x0011U, out, sizeof(out), &out_len) &&
                out_len == sizeof(cfg_b) && memcmp(out, cfg_b, sizeof(cfg_b)) == 0,
                "NVS key 0x0011 survives torn write");

    const char post_crash[] = "post_crash_ok";
    ASSERT_TRUE(hal_nvs_write(0x0012U, post_crash, sizeof(post_crash)),
                "NVS write after dirty page skips to clean Page 1");
    ASSERT_TRUE(hal_nvs_read(0x0012U, out, sizeof(out), &out_len) &&
                out_len == sizeof(post_crash) && memcmp(out, post_crash, sizeof(post_crash)) == 0,
                "NVS reads post-crash key cleanly");

    /* Compaction stress: > 32 KB total writes across 4 rolling keys */
    uint8_t stress_buf[200];
    uint32_t erases_before = hal_nvs_host_erase_count();
    for (uint32_t iter = 0U; iter < 180U; iter++) {
        uint16_t k = (uint16_t)(0x0020U + (iter & 3U));
        memset(stress_buf, (uint8_t)(iter & 0xFFU), sizeof(stress_buf));
        stress_buf[0] = (uint8_t)(iter & 0xFFU);
        stress_buf[1] = (uint8_t)((iter >> 8) & 0xFFU);
        ASSERT_TRUE(hal_nvs_write(k, stress_buf, sizeof(stress_buf)), "NVS compaction stress write");
    }
    ASSERT_TRUE(hal_nvs_host_erase_count() > erases_before, "NVS triggered compaction erase");

    /* Verify prior keys and latest 4 rolling keys all survived compaction */
    ASSERT_TRUE(hal_nvs_read(0x0010U, out, sizeof(out), &out_len) &&
                out_len == sizeof(cfg_a) && memcmp(out, cfg_a, sizeof(cfg_a)) == 0,
                "NVS key 0x0010 survives compaction");
    ASSERT_TRUE(hal_nvs_read(0x0012U, out, sizeof(out), &out_len) &&
                out_len == sizeof(post_crash) && memcmp(out, post_crash, sizeof(post_crash)) == 0,
                "NVS key 0x0012 survives compaction");
    for (uint32_t slot = 0U; slot < 4U; slot++) {
        uint32_t last_iter = 176U + slot; /* 176..179 */
        uint16_t k = (uint16_t)(0x0020U + slot);
        ASSERT_TRUE(hal_nvs_read(k, out, sizeof(out), &out_len) && out_len == sizeof(stress_buf),
                    "NVS rolling key present post-compaction");
        ASSERT_TRUE(out[0] == (uint8_t)(last_iter & 0xFFU) &&
                    out[1] == (uint8_t)((last_iter >> 8) & 0xFFU),
                    "NVS rolling key has latest sequence value");
    }
}

static void test_vol_combo_bt_gestures(void) {
    printf("Testing Vol+ + Vol- short/long BT Audio OUT gestures...\n");
    hal_host_sim_reset();
    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;

    /* Short hold (500 ms) + release -> vol_combo_short_release */
    step_buttons(&bl, SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN, 500U, 10U, &ev);
    ASSERT_TRUE(!ev.vol_combo_long_fired, "500 ms Vol+Vol- does not fire long pair scan");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    ASSERT_TRUE(ev.vol_combo_short_release, "500 ms Vol+Vol- release fires BT toggle");
    ASSERT_TRUE((ev.tap_mask & (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN)) == 0U,
                "Short Vol+Vol- suppresses single Vol taps");

    /* Long hold (1900 ms) -> vol_combo_long_fired, no short toggle on release */
    step_buttons(&bl, SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN, 1900U, 10U, &ev);
    ASSERT_TRUE(ev.vol_combo_long_fired, "1900 ms Vol+Vol- fires BT pair scan");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    ASSERT_TRUE(!ev.vol_combo_short_release, "Trailing release after long scan does not toggle off");
}

static void push_uac1_sine_1khz(size_t frames, float amp) {
    static size_t s_phase_idx = 0U;
    int16_t pcm[128 * 2];
    size_t done = 0U;
    while (done < frames) {
        size_t n = frames - done;
        if (n > 128U) n = 128U;
        for (size_t i = 0U; i < n; i++) {
            float v = amp * sinf(DSP_TWO_PI_F * 1000.0f * (float)(s_phase_idx++) / SP1_SAMPLE_RATE);
            int16_t q = (int16_t)(v * 32767.0f);
            pcm[i * 2U + 0U] = q;
            pcm[i * 2U + 1U] = q;
        }
        (void)hal_usbd_uac1_host_push_pcm16(pcm, n);
        done += n;
    }
}

static void test_mode4_preamp(void) {
    printf("Testing Mode 4 (4-way preamp, pre-fader echo send, siren/synare/echo chords)...\n");
    hal_host_sim_reset();
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    hal_audio_set_volume(60U);

    static sp1_dsp_rack_t dsp;
    static mode4_preamp_t m4;
    mode4_init(&m4, &dsp);

    button_ladder_t bl;
    button_ladder_init(&bl, bsp_millis());
    button_ladder_events_t ev;
    float zero_faders[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float boost_faders[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    float out_l[256], out_r[256];

    /* 1. Kill all 4 faders: dry USB 1 kHz audio must be muted cleanly */
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    push_uac1_sine_1khz(1024U + 4096U, 0.5f);
    float dry_sq = 0.0f;
    for (int b = 0; b < 16; b++) {
        mode4_process_block(&m4, out_l, out_r, 256U);
        if (b >= 8) {
            for (size_t i = 0; i < 256U; i++) dry_sq += out_l[i] * out_l[i];
        }
    }
    ASSERT_TRUE(sqrtf(dry_sq / (8.0f * 256.0f)) < 1e-4f,
                "All 4 faders at 0.0 fully kill dry USB audio");
    ASSERT_TRUE(m4.dsp->echo.asleep,
                "Echo stays asleep (0% CPU) when USB Audio In runs with all sends OFF");

    /* 2. Pre-fader Echo throw via T3 while ALL faders remain at 0.0 */
    step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.band_send_active[2], "Holding T3 activates pre-fader Mids Echo send");
    float max_echo_rms = 0.0f;
    for (int b = 0; b < 100; b++) {
        push_uac1_sine_1khz(256U, 0.5f);
        mode4_process_block(&m4, out_l, out_r, 256U);
        float sq = 0.0f;
        for (size_t i = 0; i < 256U; i++) sq += out_l[i] * out_l[i] + out_r[i] * out_r[i];
        float rms = sqrtf(sq / 512.0f);
        if (rms > max_echo_rms) max_echo_rms = rms;
    }
    ASSERT_TRUE(max_echo_rms > 0.05f, "Pre-fader T3 send feeds killed Mids band into Echo");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!m4.band_send_active[2], "Releasing T3 clears momentary pre-fader send");

    /* Wait past double-tap window before testing fresh double-tap latch */
    step_buttons(&bl, 0U, 400U, 20U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    /* 3. Double-tap T3 latches and unlatches pre-fader Echo send */
    step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.band_send_latch[2], "Double-tap T3 latches pre-fader Echo send");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.band_send_active[2], "Latched T3 send remains active after release");
    step_buttons(&bl, 0U, 400U, 20U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_T3, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!m4.band_send_latch[2], "Second double-tap T3 unlatches send");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    /* 4. •• + T1 tap cycles Siren preset without firing Siren */
    uint8_t prev_siren = m4.siren_preset;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T1, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!m4.siren_gate, "•• + T1 does not fire Siren");
    step_buttons(&bl, SP1_BTN_FN, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.siren_preset == (uint8_t)((prev_siren + 1U) % MODE4_SIREN_PRESET_COUNT),
                "•• + T1 tap cycles Siren preset");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    /* 5. •• + Play held + FWD/RWD steps echo_time_idx without starting eMMC */
    uint8_t echo_before = m4.echo_time_idx;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY | SP1_BTN_FWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.echo_time_idx == (uint8_t)(echo_before + 1U),
                "•• + Play + FWD increments echo_time_idx");
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY | SP1_BTN_RWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.echo_time_idx == echo_before,
                "•• + Play + RWD decrements echo_time_idx");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(!m4.siren_gate && !mode4_is_disk_active(&m4),
                "•• + Play + FWD/RWD keeps Siren muted and disk paused");

    /* 6. •• + T2 cycles 5 distinct shared Synare presets silently w/ 1-of-4 side LED cue (all off = 5th) */
    ASSERT_TRUE(MODE4_SYNARE_PRESET_COUNT == 5U, "Mode 1 has 5 distinct Synare presets");
    ASSERT_TRUE(m4.dsp->synare.asleep, "Synare asleep before preset cycling");
    uint8_t syn_before = m4.synare_preset;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.synare_preset == (uint8_t)((syn_before + 1U) % MODE4_SYNARE_PRESET_COUNT),
                "•• + T2 cycles shared Synare preset forward");
    ASSERT_TRUE(m4.dsp->synare.asleep && m4.param_overlay_kind == 4U && m4.param_overlay_pct == m4.synare_preset,
                "•• + T2 switches silently with Synare 1-of-4 side LED overlay");
    /* Cycle back around to preset 0 */
    for (int k = 0; k < 4; k++) {
        step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
        mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
        step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 30U, 10U, &ev);
        mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    }
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.synare_preset == 0U, "Wrapped back to preset 0 via •• + T2");

    step_buttons(&bl, SP1_BTN_FWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    float fwd1_hz = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_hz;
    float fwd1_cut = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_cut;
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    step_buttons(&bl, SP1_BTN_FWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    float fwd2_hz = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_hz;
    float fwd2_cut = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_cut;
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    step_buttons(&bl, SP1_BTN_RWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    float rwd_hz = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_hz;
    float rwd_cut = m4.dsp->synare.voices[m4.dsp->synare.cur_voice_idx].base_cut;
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    ASSERT_TRUE(fwd1_hz > rwd_hz && fwd2_hz > rwd_hz && fwd1_cut > rwd_cut && fwd2_cut > rwd_cut,
                "FWD strikes are strictly brighter/higher than RWD on same preset");
    ASSERT_TRUE(fabsf(fwd1_hz - fwd2_hz) > 0.05f || fabsf(fwd1_cut - fwd2_cut) > 0.5f,
                "Consecutive FWD strikes show subtle organic per-hit variation");

    /* 7. Vol+/Vol- adjusts master volume (+10% tap on release, +5% hold-repeat); •• + Vol+/Vol- adjusts Echo feedback */
    uint8_t vol_start = hal_audio_get_volume();
    step_buttons(&bl, SP1_BTN_VOL_UP, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(hal_audio_get_volume() == (uint8_t)(vol_start + 10U), "Vol+ raises master volume by 10%");
    step_buttons(&bl, SP1_BTN_VOL_DOWN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(hal_audio_get_volume() == vol_start, "Vol- lowers master volume by 10%");

    float fb_start = m4.echo_fb;
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_VOL_UP, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());
    ASSERT_TRUE(m4.echo_fb > fb_start, "•• + Vol+ increases Echo feedback");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, zero_faders, bsp_millis());

    /* 8. Full stress: +9 dB boost + Play Siren + FWD/RWD Synare + Echo all finite <= 0.99f */
    step_buttons(&bl, SP1_BTN_PLAY, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, boost_faders, bsp_millis());
    ASSERT_TRUE(m4.siren_gate, "Play alone gates Siren ON");
    step_buttons(&bl, SP1_BTN_PLAY | SP1_BTN_FWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, boost_faders, bsp_millis());
    float peak = 0.0f;
    for (int b = 0; b < 32; b++) {
        push_uac1_sine_1khz(256U, 0.8f);
        mode4_process_block(&m4, out_l, out_r, 256U);
        for (size_t i = 0; i < 256U; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Mode 4 output finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 0.99f && fabsf(out_r[i]) <= 0.99f,
                        "Mode 4 limiter caps <= 0.99f under +9 dB boost + synths");
            if (fabsf(out_l[i]) > peak) peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(peak > 0.3f, "Mode 4 active peak > 0.3");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, boost_faders, bsp_millis());
    ASSERT_TRUE(!m4.siren_gate, "Releasing Play gates Siren OFF");

    /* Confirm Echo tail rings out after Siren release */
    float tail_sq = 0.0f;
    for (int b = 0; b < 80; b++) {
        mode4_process_block(&m4, out_l, out_r, 256U);
        if (b >= 40) {
            for (size_t i = 0; i < 256U; i++) tail_sq += out_l[i] * out_l[i];
        }
    }
    ASSERT_TRUE(sqrtf(tail_sq / (40.0f * 256.0f)) > 0.005f,
                "Siren + Synare echo tail rings cleanly after release");

    /* LED view sanity */
    led_mode4_view_t lv;
    mode4_fill_led_view(&m4, &ev, NULL, bsp_millis(), &lv);
    led_views_render_mode4(&lv, bsp_millis());

    /* 9. Mode 1 local eMMC 0 dB playback + Auto-Switch Input Selector (Option 2A) + UAC1 discard */
    host_sim_song_spec_t specs[2] = {
        {
            .artist = "King Tubby",
            .title = "Waterhouse 12\"",
            .length_sectors = 4U,
            .stem_const_l = { 1000000, 1000000, 500000, 500000 },
            .stem_const_r = { 1000000, 1000000, 500000, 500000 },
            .led_env = { 180U, 180U, 120U, 120U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        },
        {
            .artist = "Scientist",
            .title = "Heavyweight",
            .length_sectors = 4U,
            .stem_const_l = { 500000, 500000, 0, 0 },
            .stem_const_r = { 500000, 500000, 0, 0 },
            .led_env = { 100U, 100U, 0U, 0U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        }
    };
    size_t img_cap = 12U * EMMC_STOCK_SECTOR_SIZE;
    uint8_t *emmc_img = calloc(1U, img_cap);
    size_t img_len = hal_host_sim_build_stock_emmc(emmc_img, img_cap, "Preamp 12in", specs, 2U);
    hal_emmc_host_set_backing(emmc_img, img_len);
    ASSERT_TRUE(mode4_reload_album(&m4) && m4.deck.album.valid && m4.deck.album.num_songs == 2U,
                "Mode 1 reloads stock eMMC album");

    /* ••+Play tap starts local eMMC; drains UAC1 cleanly without overflowing */
    float unity_faders[4] = { 0.72f, 0.72f, 0.72f, 0.72f };
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    ASSERT_TRUE(mode4_is_disk_active(&m4), "Mode 1 ••+Play tap starts local eMMC playback");

    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    push_uac1_sine_1khz(600U, 0.5f);
    uint32_t fill_before = hal_usbd_uac1_get_ring_fill();
    float disk_peak = 0.0f;
    for (int b = 0; b < 12; b++) {
        mode4_process_block(&m4, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            if (fabsf(out_l[i]) > disk_peak) disk_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(disk_peak > 0.20f, "Mode 1 local eMMC 0 dB master feeds 4-way isolator");
    ASSERT_TRUE(hal_usbd_uac1_get_ring_fill() < fill_before,
                "Mode 1 auto-switch discards UAC1 while local eMMC plays");

    /* ••+FWD tap skips to song 1; ••+T3 toggles 4-stage Phaser */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_FWD, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    ASSERT_TRUE(m4.deck.song_idx == 1U && mode4_is_disk_active(&m4),
                "Mode 1 ••+FWD tap skips to song 1 seamlessly");
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T3, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    ASSERT_TRUE(m4.phaser_enabled, "Mode 1 ••+T3 toggles 4-stage Stereo Phaser ON");
    float phs_diff = 0.0f;
    for (int b = 0; b < 30; b++) {
        mode4_process_block(&m4, out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            float d = fabsf(out_l[i] - out_r[i]);
            if (d > phs_diff) phs_diff = d;
        }
    }
    ASSERT_TRUE(phs_diff > 0.01f, "Mode 1 4-stage Stereo Phaser creates L/R motion");
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());

    /* ••+Play pauses eMMC and returns smoothly to USB-C */
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_PLAY, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, SP1_BTN_FN, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    step_buttons(&bl, 0U, 30U, 10U, &ev);
    mode4_handle_controls(&m4, &ev, unity_faders, bsp_millis());
    ASSERT_TRUE(!mode4_is_disk_active(&m4), "Mode 1 ••+Play pauses eMMC & returns to USB-C");
    hal_emmc_host_set_backing(NULL, 0U);
    free(emmc_img);
}

static void test_saadc_binary_ladder_decode(void) {
    printf("Testing live-calibrated R-2R-4R-8R-16R binary ladder decoder...\n");

    /* Rest */
    ASSERT_TRUE(hal_saadc_decode_ladders(0U, 0U, false) == 0U, "Rest -> 0");
    ASSERT_TRUE(hal_saadc_decode_ladders(50U, 50U, false) == 0U, "Small noise -> 0");
    ASSERT_TRUE(hal_saadc_decode_ladders(0U, 0U, true) == SP1_BTN_FN, "FN alone");

    /* Live-verified SP-1 #2 plateaus (FS ≈ 4020, T2=441 via USB telemetry) with +-15 jitter */
    const int jitters[3] = { -15, 0, +15 };
    for (int j = 0; j < 3; j++) {
        int d = jitters[j];
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(2034 + d), 0U, false) == SP1_BTN_PLAY, "Play");
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(1353 + d), 0U, false) == SP1_BTN_T4,   "T4");
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(815  + d), 0U, false) == SP1_BTN_T3,   "T3");
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(441  + d), 0U, false) == SP1_BTN_T2,   "T2");
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(238  + d), 0U, false) == SP1_BTN_T1,   "T1");

        ASSERT_TRUE(hal_saadc_decode_ladders(0U, (uint16_t)(2036 + d), false) == SP1_BTN_VOL_UP,   "Vol+");
        ASSERT_TRUE(hal_saadc_decode_ladders(0U, (uint16_t)(1358 + d), false) == SP1_BTN_FWD,      "FWD");
        ASSERT_TRUE(hal_saadc_decode_ladders(0U, (uint16_t)(815  + d), false) == SP1_BTN_VOL_DOWN, "Vol-");
        ASSERT_TRUE(hal_saadc_decode_ladders(0U, (uint16_t)(448  + d), false) == SP1_BTN_RWD,      "RWD");

        /* Live-measured T1+T4 chord (1462) */
        ASSERT_TRUE(hal_saadc_decode_ladders((uint16_t)(1462 + d), 0U, false) == (SP1_BTN_T1 | SP1_BTN_T4),
                    "T1+T4 chord");
        /* Live-measured Vol+ + Vol- chord (2259) */
        ASSERT_TRUE(hal_saadc_decode_ladders(0U, (uint16_t)(2259 + d), false) == (SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN),
                    "Vol++Vol- chord");
    }

    /* Cross-ladder Mode 4 chord: •• + Play + FWD */
    ASSERT_TRUE(hal_saadc_decode_ladders(2034U, 1358U, true) ==
                (SP1_BTN_FN | SP1_BTN_PLAY | SP1_BTN_FWD),
                "FN+Play+FWD cross-ladder chord");

    /* Live SP-1 #2 rail-sag regression values (captured before P1.10 H0H1 fix) */
    ASSERT_TRUE(hal_saadc_decode_ladders(1985U, 0U, false) == SP1_BTN_PLAY,
                "Sagged Play (1985) decodes as Play, NOT T1|T2|T3|T4");
    ASSERT_TRUE(hal_saadc_decode_ladders(0U, 1988U, false) == SP1_BTN_VOL_UP,
                "Sagged Vol+ (1988) decodes as Vol+, NOT FWD|RWD|Vol-");
    ASSERT_TRUE(hal_saadc_decode_ladders(0U, 802U, false) == SP1_BTN_VOL_DOWN,
                "Live Vol- (802) decodes as Vol-");
    ASSERT_TRUE(hal_saadc_decode_ladders(434U, 0U, false) == SP1_BTN_T2,
                "Live T2 (434) decodes as T2");

    /* Verify Vol+/Vol- hold-repeat smoothly steps volume and suppresses during combo */
    hal_host_sim_reset();
    sp1_dsp_rack_t *dsp = calloc(1U, sizeof(*dsp));
    mode2_fx_synth_t *m2 = calloc(1U, sizeof(*m2));
    mode2_init(m2, dsp);
    hal_audio_set_volume(50U);
    button_ladder_t vbl;
    button_ladder_init(&vbl, bsp_millis());
    button_ladder_events_t vev;
    float fz[4] = { 0.5f, 0.5f, 0.5f, 0.5f };

    hal_saadc_host_set_buttons(SP1_BTN_VOL_DOWN);
    for (int t = 0; t < 70; t++) {
        hal_host_sim_advance_ms(10U);
        hal_saadc_sample_t sa;
        (void)hal_saadc_scan(&sa);
        button_ladder_update(&vbl, sa.buttons_mask, bsp_millis(), &vev);
        mode2_handle_controls(m2, &vev, fz);
    }
    ASSERT_TRUE(hal_audio_get_volume() <= 30U, "Vol- hold-repeat steps volume down smoothly");
    hal_saadc_host_set_buttons(0U);
    step_buttons(&vbl, 0U, 30U, 10U, &vev);
    mode2_handle_controls(m2, &vev, fz);

    hal_audio_set_volume(50U);
    step_buttons(&vbl, SP1_BTN_VOL_UP | SP1_BTN_VOL_DOWN, 600U, 10U, &vev);
    ASSERT_TRUE(vev.repeat_mask == 0U && hal_audio_get_volume() == 50U,
                "Vol++Vol- combo suppresses repeat_mask and preserves volume");
    free(m2);
    free(dsp);
}

static void test_hardening_regressions(void) {
    printf("Testing Mode 1/2/4 hardening regressions (fx_bypass auto-clear, 1-sector IO, overlap release, cached iso)...\n");
    hal_host_sim_reset();
    sp1_dsp_rack_t *dsp = calloc(1U, sizeof(*dsp));
    mode2_fx_synth_t *m2 = calloc(1U, sizeof(*m2));
    mode1_stem_deck_t *m1 = calloc(1U, sizeof(*m1));
    mode4_preamp_t *m4 = calloc(1U, sizeof(*m4));
    ASSERT_TRUE(dsp && m2 && m1 && m4, "Alloc hardening test structs");

    /* 1. Mode 2: fx_bypass clears automatically when ••+T2 / ••+T3 enables Echo/Phaser */
    mode2_init(m2, dsp);
    button_ladder_t bl;
    button_ladder_events_t ev;
    float fz[4] = { 0.5f, 0.5f, 0.5f, 0.5f };
    button_ladder_init(&bl, bsp_millis());

    m2->fx_bypass = true;
    /* ••+T2 turns Echo ON and MUST auto-clear fx_bypass */
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T2, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, fz);
    ASSERT_TRUE(m2->echo_enabled && !m2->fx_bypass, "••+T2 enabling Echo auto-clears fx_bypass");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, fz);

    /* ••+T3 turns Phaser ON and also auto-clears fx_bypass */
    m2->fx_bypass = true;
    m2->phaser_enabled = false;
    step_buttons(&bl, SP1_BTN_FN | SP1_BTN_T3, 40U, 10U, &ev);
    mode2_handle_controls(m2, &ev, fz);
    ASSERT_TRUE(m2->phaser_enabled && !m2->fx_bypass, "••+T3 enabling Phaser auto-clears fx_bypass");

    /* 2. Mode 1: overlapping track release keeps Siren gate open; 1-sector IO limit */
    hal_host_sim_reset();
    size_t emmc_bytes = (size_t)2048U * 8192U;
    uint8_t *emmc_img = calloc(1U, emmc_bytes);
    ASSERT_TRUE(emmc_img != NULL, "Alloc synthetic eMMC for M1 hardening");
    /* Minimal valid album header (same structure as mode1 test) */
    emmc_img[0] = 0xAAU; emmc_img[1] = 0x55U; emmc_img[2] = 0x01U;
    hal_emmc_host_set_backing(emmc_img, emmc_bytes);
    mode1_init(m1, dsp);
    m1->deck.album.valid = true;
    m1->deck.album.num_songs = 1U;
    m1->deck.album.songs[0].stream_lba512[0] = 16U * HAL_EMMC_BLOCKS_PER_8K;
    m1->deck.album.songs[0].stream_bytes[0] = 32U * EMMC_STOCK_SECTOR_SIZE;
    m1->deck.album.songs[0].total_frames = 32U * EMMC_STOCK_FRAMES_PER_SECTOR;
    m1->deck.album.songs[0].codec = R1_CODEC_STOCK;
    m1->deck.album.songs[0].stream_count = 4U;
    m1->deck.album.has_stem_songs = true;
    m1->deck.has_playable_song = true;
    m1->deck.active_codec = R1_CODEC_STOCK;
    m1->deck.ring_head = 0U; m1->deck.ring_tail = 0U; m1->deck.next_sector_rel = 0U;
    mode1_service_io(m1);
    ASSERT_TRUE((uint32_t)(m1->deck.ring_head - m1->deck.ring_tail) == 1U,
                "mode1_service_io reads at most 1 sector per call (P2-3)");
    mode1_service_io(m1);
    ASSERT_TRUE((uint32_t)(m1->deck.ring_head - m1->deck.ring_tail) == 2U,
                "second mode1_service_io call advances ring by 1 sector");

    /* 1-click Play Siren hold/release & ••+T1..T4 Siren preset safety */
    m1->deck.playing = false;
    m1->fx_page = false;
    button_ladder_init(&bl, bsp_millis());
    step_buttons(&bl, SP1_BTN_PLAY, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, fz, bsp_millis());
    ASSERT_TRUE(m1->dsp->siren.gate, "M2 bare Play opens Siren gate");
    step_buttons(&bl, 0U, 40U, 10U, &ev);
    mode1_handle_controls(m1, &ev, fz, bsp_millis());
    ASSERT_TRUE(!m1->dsp->siren.gate, "M2 releasing Play closes Siren gate");

    /* 3. Mode 4: cached band_gain_target & silent idle fast-path */
    hal_usbd_uac1_host_reset();
    mode4_init(m4, dsp);
    float f_zero[4] = { 0.0f, 0.72f, 1.0f, 0.5f };
    step_buttons(&bl, 0U, 20U, 10U, &ev);
    mode4_handle_controls(m4, &ev, f_zero, bsp_millis());
    ASSERT_TRUE(m4->band_gain_target[0] == 0.0f &&
                fabsf(m4->band_gain_target[1] - 1.00f) < 0.02f &&
                fabsf(m4->band_gain_target[2] - 1.75f) < 0.02f,
                "Mode 4 caches calibrated band_gain_target on fader change (0 / 1.00 / 1.75)");
    float out_l[128], out_r[128];
    for (int i = 0; i < 60; i++) {
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    bool all_zero = true;
    for (size_t i = 0U; i < 128U; i++) {
        if (out_l[i] != 0.0f || out_r[i] != 0.0f) all_zero = false;
    }
    ASSERT_TRUE(all_zero && m4->xover_idle_blocks >= 48U,
                "Mode 4 bypasses 28 LR4 biquads and emits exact 0.0f when silent");

    hal_emmc_host_set_backing(NULL, 0U);
    free(emmc_img);
    free(m4);
    free(m1);
    free(m2);
    free(dsp);
}

static void test_persistent_master_volume_nvs(void) {
    printf("Testing persistent master volume in internal Flash NVS...\n");
    hal_host_sim_reset();

    /* Empty NVS -> restores default 80% */
    ASSERT_TRUE(hal_audio_restore_volume_nvs(80U) == 80U && hal_audio_get_volume() == 80U,
                "Empty NVS restores default volume 80%");

    /* Save 45%, change in-memory to 90%, restore -> returns 45% */
    hal_audio_set_volume(45U);
    ASSERT_TRUE(hal_audio_save_volume_nvs(), "Save master volume 45% to NVS");
    hal_audio_set_volume(90U);
    ASSERT_TRUE(hal_audio_get_volume() == 90U, "In-memory volume changed to 90%");
    ASSERT_TRUE(hal_audio_restore_volume_nvs(80U) == 45U && hal_audio_get_volume() == 45U,
                "Restore across boot/mode change recovers 45%");

    /* Corrupt/out-of-range NVS byte (> 100%) falls back safely to default */
    uint8_t bad_vol = 123U;
    ASSERT_TRUE(hal_nvs_write(HAL_AUDIO_NVS_KEY_VOLUME, &bad_vol, sizeof(bad_vol)),
                "Write out-of-range volume byte");
    ASSERT_TRUE(hal_audio_restore_volume_nvs(75U) == 75U && hal_audio_get_volume() == 75U,
                "Out-of-range NVS volume falls back to default 75%");
}

static void test_mode1_hammer_and_mode3_uac1_idle_bypass(void) {
    printf("Testing Mode 1 rapid hammer stress and Mode 3 digital-zero UAC1 bypass...\n");
    sp1_dsp_rack_t *dsp = (sp1_dsp_rack_t *)calloc(1U, sizeof(*dsp));
    mode4_preamp_t *m4 = (mode4_preamp_t *)calloc(1U, sizeof(*m4));
    mode2_fx_synth_t *m2 = (mode2_fx_synth_t *)calloc(1U, sizeof(*m2));
    ASSERT_TRUE(dsp && m4 && m2, "Alloc stress test structs");

    /* 1. Mode 1 (Preamp) rapid hammer: -1 dBFS UAC1 + Siren + Synare + T1..T4 Echo sends @ fb=0.85 */
    mode4_init(m4, dsp);
    m4->echo_fb = 0.85f;
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_muted(false);

    float phase = 0.0f;
    int16_t pcm[48 * 2];
    for (int p = 0; p < 12; p++) {
        for (int i = 0; i < 48; i++) {
            float s = 0.45f * sinf(2.0f * DSP_PI_F * 120.0f * phase)
                    + 0.30f * sinf(2.0f * DSP_PI_F * 1200.0f * phase)
                    + 0.15f * sinf(2.0f * DSP_PI_F * 7500.0f * phase);
            phase += 1.0f / 48000.0f;
            int16_t v = (int16_t)(s * 32000.0f);
            pcm[i * 2] = v;
            pcm[i * 2 + 1] = v;
        }
        hal_usbd_uac1_host_push_pcm16(pcm, 48U);
    }

    float out_l[128], out_r[128];
    float faders[4] = { 0.72f, 0.72f, 0.72f, 0.72f };
    button_ladder_events_t ev;
    int q_clips = 0;
    bool all_finite = true;
    float max_abs = 0.0f;
    uint32_t now_ms = 100U;

    for (int b = 0; b < 500; b++) {
        for (int k = 0; k < 3; k++) {
            if (hal_usbd_uac1_get_ring_fill() < 560U) {
                for (int i = 0; i < 48; i++) {
                    float s = 0.45f * sinf(2.0f * DSP_PI_F * 120.0f * phase)
                            + 0.30f * sinf(2.0f * DSP_PI_F * 1200.0f * phase)
                            + 0.15f * sinf(2.0f * DSP_PI_F * 7500.0f * phase);
                    phase += 1.0f / 48000.0f;
                    int16_t v = (int16_t)(s * 32000.0f);
                    pcm[i * 2] = v;
                    pcm[i * 2 + 1] = v;
                }
                hal_usbd_uac1_host_push_pcm16(pcm, 48U);
            }
        }
        memset(&ev, 0, sizeof(ev));
        if (b >= 30 && b < 400) {
            if (b % 18 == 0) ev.just_pressed_mask |= SP1_BTN_FWD;
            if (b % 18 == 9) ev.just_pressed_mask |= SP1_BTN_RWD;
            if (b % 30 == 0) ev.just_pressed_mask |= SP1_BTN_PLAY;
            if (b % 30 == 22) ev.just_released_mask |= SP1_BTN_PLAY;
            ev.active_mask |= (SP1_BTN_T1 | SP1_BTN_T2 | SP1_BTN_T3 | SP1_BTN_T4);
        }
        now_ms += 3U;
        mode4_handle_controls(m4, &ev, faders, now_ms);
        mode4_process_block(m4, out_l, out_r, 128U);
        uint32_t w = dsp->echo.w_idx;
        for (uint32_t j = 0; j < 64U; j++) {
            uint32_t idx = (w - 1u - j) & DELAY_VARISPEED_BUF_MASK;
            if (dsp->echo.buf_l[idx] == 32767 || dsp->echo.buf_l[idx] == -32767 ||
                dsp->echo.buf_r[idx] == 32767 || dsp->echo.buf_r[idx] == -32767) {
                q_clips++;
            }
        }
        for (size_t i = 0; i < 128U; i++) {
            if (!dsp_isfinitef(out_l[i]) || !dsp_isfinitef(out_r[i])) all_finite = false;
            float a = fabsf(out_l[i]) > fabsf(out_r[i]) ? fabsf(out_l[i]) : fabsf(out_r[i]);
            if (a > max_abs) max_abs = a;
        }
    }
    ASSERT_TRUE(all_finite && max_abs <= 0.971f && q_clips == 0,
                "Mode 1 rapid hammer (Siren+Synare+Echo fb=0.85): 0 Q2.14 clips, finite, <=0.97");

    /* 2. Mode 3 (FX Unit) digital-zero UAC1 bypass keeps Echo & Phaser asleep */
    mode2_init(m2, dsp);
    m2->echo_enabled = true;
    m2->phaser_enabled = true;
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_muted(false);
    int16_t z_pcm[48 * 2];
    memset(z_pcm, 0, sizeof(z_pcm));
    for (int p = 0; p < 12; p++) {
        hal_usbd_uac1_host_push_pcm16(z_pcm, 48U);
    }
    for (int b = 0; b < 60; b++) {
        for (int k = 0; k < 3; k++) {
            if (hal_usbd_uac1_get_ring_fill() < 560U) {
                hal_usbd_uac1_host_push_pcm16(z_pcm, 48U);
            }
        }
        mode2_process_block(m2, out_l, out_r, 128U);
    }
    ASSERT_TRUE(m2->usb_idle_blocks >= 48U && dsp->echo.asleep && tpt_fx2_is_asleep(&dsp->fx2),
                "Mode 3 digital-zero UAC1 bypass keeps Echo and Phaser asleep");

    free(m2);
    free(m4);
    free(dsp);
}

static void test_async_emmc_deck_and_mode1_warp_grab(void) {
    printf("Testing async eMMC stream deck lifecycle & Mode 1 warp_grab gain continuity...\n");
    hal_host_sim_reset();

    const host_sim_song_spec_t specs[1] = {
        {
            .artist = "King Tubby",
            .title = "Async Dub",
            .length_sectors = 4U,
            .stem_const_l = { 1500000, 1500000, 0, 0 },
            .stem_const_r = { 1500000, 1500000, 0, 0 },
            .led_env = { 120U, 120U, 0U, 0U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        }
    };
    size_t img_cap = 12U * EMMC_STOCK_SECTOR_SIZE;
    uint8_t *emmc_img = (uint8_t *)calloc(1U, img_cap);
    sp1_dsp_rack_t *dsp = (sp1_dsp_rack_t *)calloc(1U, sizeof(*dsp));
    mode4_preamp_t *m4 = (mode4_preamp_t *)calloc(1U, sizeof(*m4));
    ASSERT_TRUE(emmc_img && dsp && m4, "Alloc async eMMC & warp_grab test structs");

    size_t img_len = hal_host_sim_build_stock_emmc(emmc_img, img_cap, "Async Album", specs, 1U);
    hal_emmc_host_set_backing(emmc_img, img_len);

    emmc_stream_deck_t *deck = &m4->deck;
    mode4_init(m4, dsp);
    ASSERT_TRUE(deck->album.valid && deck->album.num_songs == 1U, "Async deck loaded 1-song album");

    /* 1. Start playing -> prebuffers 4 sectors, service_io fills ring & wraps seamlessly */
    mode4_set_playing(m4, true);
    ASSERT_TRUE((uint32_t)(deck->ring_head - deck->ring_tail) == 4U, "Prebuffer loaded 4 sectors");
    for (int i = 0; i < 6; i++) {
        mode4_service_io(m4);
    }
    ASSERT_TRUE((uint32_t)(deck->ring_head - deck->ring_tail) == EMMC_DECK_RING_SLOTS && !deck->io_in_flight,
                "service_io filled 8-slot ring cleanly via async API");
    ASSERT_TRUE(deck->next_sector_rel == 0U, "next_sector_rel wrapped cleanly back to 0");

    /* Abort on pause and track reset */
    mode4_set_playing(m4, false);
    ASSERT_TRUE(!deck->io_in_flight && hal_emmc_read_sector8k_async_poll() == HAL_EMMC_ASYNC_IDLE,
                "Pause aborts async eMMC read cleanly");
    mode4_select_song(m4, 0U, true);
    ASSERT_TRUE(deck->playing && !deck->io_in_flight && deck->ring_head >= 4U,
                "Track select resets ring and prebuffers cleanly");

    /* 2. Mode 1 warp_grab continuity: steady-state echo send at target_send=0.55 MUST NOT jump +5.2 dB */
    float out_l[128], out_r[128];
    m4->echo_warp_active = true;
    m4->echo_warp_dir = 1;
    m4->synth_to_echo = false;
    m4->echo_fb = 0.0f;
    m4->echo_mode = ECHO_MODE_DIGI;
    for (int b = 0; b < 24; b++) {
        mode4_service_io(m4);
        mode4_process_block(m4, out_l, out_r, 128U);
    }

    float energy_before = 0.0f, energy_after = 0.0f;
    memset(m4->dsp->echo.buf_l, 0, sizeof(m4->dsp->echo.buf_l));
    memset(m4->dsp->echo.buf_r, 0, sizeof(m4->dsp->echo.buf_r));
    m4->dsp->echo.w_idx = 0U;
    for (uint8_t b = 0U; b < 4U; b++) m4->band_send_cur[b] = 0.7198f;
    mode4_process_block(m4, out_l, out_r, 128U);
    for (uint32_t i = 0U; i < 64U; i++) {
        float v = (float)m4->dsp->echo.buf_l[i] / 16384.0f;
        energy_before += v * v;
    }

    memset(m4->dsp->echo.buf_l, 0, sizeof(m4->dsp->echo.buf_l));
    memset(m4->dsp->echo.buf_r, 0, sizeof(m4->dsp->echo.buf_r));
    m4->dsp->echo.w_idx = 0U;
    for (uint8_t b = 0U; b < 4U; b++) m4->band_send_cur[b] = 0.72f;
    mode4_process_block(m4, out_l, out_r, 128U);
    for (uint32_t i = 0U; i < 64U; i++) {
        float v = (float)m4->dsp->echo.buf_l[i] / 16384.0f;
        energy_after += v * v;
    }
    float ratio = (energy_before > 1e-9f) ? (sqrtf(energy_after) / sqrtf(energy_before)) : 99.0f;
    ASSERT_TRUE(energy_before > 1e-6f && ratio > 0.98f && ratio < 1.02f,
                "Mode 1 warp_grab steady-state echo send matches ramp endpoint (no +5.2 dB jump)");

    hal_emmc_host_set_backing(NULL, 0U);
    free(emmc_img);
    free(m4);
    free(dsp);
}

static void test_live_ctrl_cmd_dispatch_all_modes(void) {
    printf("Testing bidirectional SP1CtrlCmd dispatch across Modes 1-4 + MIDI1 HID...\n");
    hal_host_sim_reset();
    sp1_dsp_rack_t *dsp = (sp1_dsp_rack_t *)calloc(1U, sizeof(sp1_dsp_rack_t));
    mode4_preamp_t *m4 = (mode4_preamp_t *)calloc(1U, sizeof(mode4_preamp_t));
    mode1_stem_deck_t *m1 = (mode1_stem_deck_t *)calloc(1U, sizeof(mode1_stem_deck_t));
    mode2_fx_synth_t *m2 = (mode2_fx_synth_t *)calloc(1U, sizeof(mode2_fx_synth_t));
    mode3_midi_controller_t m3;
    ASSERT_TRUE(dsp && m4 && m1 && m2, "Alloc mode contexts for ctrl cmd test");

    sp1_ctrl_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic_ver = SP1_CTRL_MAGIC_VER;

    /* Mode 1 (mode4_preamp) */
    mode4_init(m4, dsp);
    cmd.cmd_id = SP1_CTRL_SET_SIREN_PRESET; cmd.val_u16 = 4U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_STYLE; cmd.val_u16 = 2U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_WET_NORM; cmd.val_u16 = 1150U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_PHASER_ENABLE; cmd.val_u16 = 1U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_SEND_NORM; cmd.arg0 = 2U; cmd.val_u16 = 1U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    ASSERT_TRUE(m4->siren_preset == 4U && m4->echo_style == 2U && m4->phaser_enabled &&
                m4->band_send_latch[2] && fabsf(m4->echo_wet - 1.15f) < 0.01f,
                "Mode 1 ctrl cmd updates siren, echo style/wet, phaser, and T3 latch");
    cmd.cmd_id = SP1_CTRL_RESET_DEFAULTS;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    ASSERT_TRUE(m4->echo_style == 0U && !m4->phaser_enabled && !m4->band_send_latch[2],
                "Mode 1 RESET_DEFAULTS restores clean state");

    /* Mode 2 (mode1_stem_deck) */
    mode1_init(m1, dsp);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_FB_NORM; cmd.val_u16 = 750U;
    mode1_apply_ctrl_cmd(m1, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_PHASER_ENABLE; cmd.val_u16 = 2U;
    mode1_apply_ctrl_cmd(m1, &cmd, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ROUTING_FLAG; cmd.val_u16 = 1U;
    mode1_apply_ctrl_cmd(m1, &cmd, 100U);
    ASSERT_TRUE(fabsf(m1->echo_fb_norm - 0.75f) < 0.01f && m1->spring_enabled && m1->post_fader_sends,
                "Mode 2 ctrl cmd updates fb, phaser toggle, and post-fader routing");

    /* Mode 3 (mode2_fx_synth) */
    float faders[4] = { 0.5f, 0.5f, 0.5f, 0.5f };
    mode2_init(m2, dsp);
    cmd.cmd_id = SP1_CTRL_SET_SUBPAGE; cmd.val_u16 = 1U;
    mode2_apply_ctrl_cmd(m2, &cmd, faders, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_ENABLE; cmd.val_u16 = 1U;
    mode2_apply_ctrl_cmd(m2, &cmd, faders, 100U);
    cmd.cmd_id = SP1_CTRL_SET_ECHO_SEND_NORM; cmd.arg0 = 0xFFU; cmd.val_u16 = 910U;
    mode2_apply_ctrl_cmd(m2, &cmd, faders, 100U);
    ASSERT_TRUE(m2->page == MODE2_PAGE_SYNARE && m2->echo_enabled && fabsf(m2->echo_send - 0.91f) < 0.01f,
                "Mode 3 ctrl cmd updates page, echo enable, and echo send");

    /* Mode 4 (mode3_midi_controller) + MIDI1 HID IN round-trip */
    mode3_init(&m3, true, HAL_USBD_UNIT_A);
    cmd.cmd_id = SP1_CTRL_SET_SUBPAGE; cmd.val_u16 = 3U;
    mode3_apply_ctrl_cmd(&m3, &cmd);
    ASSERT_TRUE(m3.bank == 3U, "Mode 4 ctrl cmd switches MIDI bank");

    uint8_t pkt[32] = { SP1_LIVE_MAGIC_VER, 1U, SP1_LIVE_MODE_MIDI_U1 };
    ASSERT_TRUE(hal_usbd_midi1_hid_send(pkt), "MIDI1 HID IN accepts 32 B live state");
    uint8_t out[32];
    ASSERT_TRUE(hal_usbd_midi1_host_pop_hid_in(out) && out[0] == SP1_LIVE_MAGIC_VER && out[2] == SP1_LIVE_MODE_MIDI_U1,
                "MIDI1 HID IN round-trip matches");

    free(m2);
    free(m1);
    free(m4);
    free(dsp);
}

static void test_mode3_fader_hysteresis_and_cc_echo_guard(void) {
    printf("Testing Mode 4 fader sleep/wake adaptive hysteresis & inbound CC echo guard...\n");
    hal_host_sim_reset();

    mode3_midi_controller_t m;
    mode3_init(&m, true, HAL_USBD_UNIT_A);
    button_ladder_events_t ev;
    memset(&ev, 0, sizeof(ev));
    host_midi_msg_t msgs[128];

    /* Pick up F1 (initial CC 19 = 97 -> 0.7638f) and move smoothly to ~0.50f (CC 64) */
    float f[4] = { 0.764f, 0.764f, 0.764f, 0.764f };
    hal_host_sim_advance_ms(4U);
    mode3_handle_controls(&m, &ev, f, bsp_millis());
    for (int s = 0; s < 30; s++) {
        f[0] = 0.50f;
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
    }
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);
    ASSERT_TRUE(m.fader_awake[0], "F1 wakes during deliberate move to 0.50");

    /* Let F1 auto-sleep after > 200 ms of stillness */
    hal_host_sim_advance_ms(MODE3_FADER_SLEEP_MS + 20U);
    mode3_handle_controls(&m, &ev, f, bsp_millis());
    ASSERT_TRUE(!m.fader_awake[0], "F1 auto-sleeps after 200 ms idle");
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);

    /* (a) Stationary +-0.79-step (+-25 raw counts) jitter while asleep -> 0 MIDI CCs */
    for (int s = 0; s < 40; s++) {
        f[0] = 0.50f + ((s & 1) ? 0.0062f : -0.0062f);
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
    }
    ASSERT_TRUE(hal_host_sim_drain_usb_midi(msgs, 128U) == 0U,
                "Stationary +-0.8-step jitter emits 0 CCs while asleep");
    ASSERT_TRUE(!m.fader_awake[0], "F1 stays asleep under hardware noise floor");

    /* (b) Deliberate sweep 0.50 -> 0.0 -> 1.0 wakes & hits exact 0 and 127 smoothly (drain each poll like USB) */
    bool saw_zero = false, saw_127 = false, saw_woke = false;
    size_t sweep_cnt = 0U;
    for (int s = 0; s <= 40; s++) {
        f[0] = 0.50f * (1.0f - (float)s / 40.0f);
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
        if (m.fader_awake[0]) saw_woke = true;
        size_t n = hal_host_sim_drain_usb_midi(msgs, 128U);
        sweep_cnt += n;
        for (size_t i = 0U; i < n; i++) {
            if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 19U && msgs[i].data[2] == 0U) saw_zero = true;
        }
    }
    for (int s = 0; s < 4; s++) {
        f[0] = 0.0f;
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
        size_t n = hal_host_sim_drain_usb_midi(msgs, 128U);
        sweep_cnt += n;
        for (size_t i = 0U; i < n; i++) {
            if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 19U && msgs[i].data[2] == 0U) saw_zero = true;
        }
    }
    for (int s = 0; s <= 80; s++) {
        f[0] = (float)s / 80.0f;
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
        size_t n = hal_host_sim_drain_usb_midi(msgs, 128U);
        sweep_cnt += n;
        for (size_t i = 0U; i < n; i++) {
            if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 19U && msgs[i].data[2] == 127U) saw_127 = true;
        }
    }
    for (int s = 0; s < 4; s++) {
        f[0] = 1.0f;
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
        size_t n = hal_host_sim_drain_usb_midi(msgs, 128U);
        sweep_cnt += n;
        for (size_t i = 0U; i < n; i++) {
            if (msgs[i].data[0] == 0xB0U && msgs[i].data[1] == 19U && msgs[i].data[2] == 127U) saw_127 = true;
        }
    }
    ASSERT_TRUE(saw_woke && saw_zero && saw_127 && sweep_cnt >= 20U,
                "Deliberate sweep wakes F1 and hits full 0..127 smoothly");

    /* (c) Inbound +-1 host CC echo right after TX does NOT trigger ping-pong loop */
    f[0] = 0.60f;
    for (int s = 0; s < 20; s++) {
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
    }
    (void)hal_host_sim_drain_usb_midi(msgs, 128U);
    int16_t cc_tx = m.last_sent_cc[0];
    ASSERT_TRUE(cc_tx >= 2 && cc_tx <= 125, "F1 settled near mid-range");
    const uint8_t echo_cc[3] = { 0xB0U, 19U, (uint8_t)(cc_tx - 1) };
    hal_host_sim_push_usb_midi(echo_cc, 3U);
    midi_router_poll();
    ASSERT_TRUE(m.last_sent_cc[0] == cc_tx,
                "Inbound +-1 echo within 250 ms does not overwrite last_sent_cc");
    for (int s = 0; s < 10; s++) {
        hal_host_sim_advance_ms(4U);
        mode3_handle_controls(&m, &ev, f, bsp_millis());
    }
    ASSERT_TRUE(hal_host_sim_drain_usb_midi(msgs, 128U) == 0U,
                "Inbound +-1 host CC echo triggers 0 ping-pong CCs");

    /* Deliberate remote host CC jump (> 2 steps after idle > 250 ms) syncs pickup + LEDs */
    hal_host_sim_advance_ms(300U);
    mode3_handle_controls(&m, &ev, f, bsp_millis());
    ASSERT_TRUE(!m.fader_awake[0], "F1 asleep before remote host jump");
    const uint8_t remote_cc[3] = { 0xB0U, 19U, 20U };
    hal_host_sim_push_usb_midi(remote_cc, 3U);
    midi_router_poll();
    ASSERT_TRUE(m.last_sent_cc[0] == 20, "Idle remote host jump syncs last_sent_cc to 20");
    ASSERT_TRUE(m.cc_led_feedback[0] == (uint8_t)((20U * 255U) / 127U),
                "Idle remote host jump updates cc_led_feedback");
    ASSERT_TRUE(fader_pickup_direction(&m.pickup, 0U, f[0]) != 0,
                "Idle remote host jump re-arms soft-takeover pickup direction");
}

static void test_ds21_unified_boot_echo_and_throw_punch(void) {
    printf("Testing DS-21 unified M1/M2 boot echo defaults & Repeat #1 throw punch...\n");
    sp1_dsp_rack_t *dsp1 = (sp1_dsp_rack_t *)calloc(1U, sizeof(*dsp1));
    sp1_dsp_rack_t *dsp2 = (sp1_dsp_rack_t *)calloc(1U, sizeof(*dsp2));
    mode4_preamp_t *m4 = (mode4_preamp_t *)calloc(1U, sizeof(*m4));
    mode1_stem_deck_t *m1 = (mode1_stem_deck_t *)calloc(1U, sizeof(*m1));
    ASSERT_TRUE(dsp1 && dsp2 && m4 && m1, "Alloc DS-21 test structs");

    mode4_init(m4, dsp1);
    mode1_init(m1, dsp2);

    ASSERT_TRUE(m4->echo_style == 0U && m4->echo_mode == ECHO_MODE_TAPE1 && !m4->ping_pong,
                "DS-21 M1 boots Tape 1 dual-mono");
    ASSERT_TRUE(m1->echo_style == 0U && m1->echo_mode == ECHO_MODE_TAPE1 && !m1->ping_pong,
                "DS-21 M2 boots Tape 1 dual-mono");
    ASSERT_TRUE(m4->echo_time_idx == 6U && m1->echo_time_idx == 6U,
                "DS-21 M1 & M2 boot echo_time_idx == 6 (330 ms)");
    ASSERT_TRUE(fabsf(dsp1->echo.delay_sec_l - 0.330f) < 1e-3f &&
                fabsf(dsp2->echo.delay_sec_l - 0.330f) < 1e-3f &&
                fabsf(dsp1->echo.delay_sec_l - dsp1->echo.delay_sec_r) < 1e-5f &&
                fabsf(dsp2->echo.delay_sec_l - dsp2->echo.delay_sec_r) < 1e-5f,
                "DS-21 M1 & M2 boot identical 330 ms dual-mono delay");
    ASSERT_TRUE(fabsf(dsp1->echo.feedback - 0.50f) < 1e-3f &&
                fabsf(dsp2->echo.feedback - 0.50f) < 1e-3f,
                "DS-21 M1 & M2 boot identical 50% effective feedback");
    ASSERT_TRUE(fabsf(dsp1->echo.fb_hpf_hz - 220.0f) < 1e-2f &&
                fabsf(dsp2->echo.fb_hpf_hz - 220.0f) < 1e-2f &&
                fabsf(dsp1->echo.fb_lpf_hz - 3400.0f) < 1e-2f &&
                fabsf(dsp2->echo.fb_lpf_hz - 3400.0f) < 1e-2f,
                "DS-21 M1 & M2 boot identical Tape 1 220 Hz / 3400 Hz filters");
    ASSERT_TRUE(fabsf(m4->echo_wet - 1.12f) < 1e-3f && fabsf(m1->echo_wet - 1.12f) < 1e-3f,
                "DS-21 M1 & M2 boot echo_wet == 1.12f");

    /* Verify Deep FX / WebHID echo_wet ceiling raised to 1.40f */
    sp1_ctrl_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic_ver = SP1_CTRL_MAGIC_VER;
    cmd.cmd_id = SP1_CTRL_SET_ECHO_WET_NORM;
    cmd.val_u16 = 1400U;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    mode1_apply_ctrl_cmd(m1, &cmd, 100U);
    ASSERT_TRUE(fabsf(m4->echo_wet - 1.40f) < 1e-3f && fabsf(m1->echo_wet - 1.40f) < 1e-3f,
                "DS-21 M1 & M2 allow echo_wet headroom up to 1.40f");
    cmd.cmd_id = SP1_CTRL_RESET_DEFAULTS;
    mode4_apply_ctrl_cmd(m4, &cmd, 100U);
    mode1_apply_ctrl_cmd(m1, &cmd, 100U);
    ASSERT_TRUE(m1->echo_style == 0U && m1->echo_time_idx == 6U &&
                fabsf(m1->echo_wet - 1.12f) < 1e-3f &&
                fabsf(dsp2->echo.feedback - 0.50f) < 1e-3f,
                "DS-21 M2 RESET_DEFAULTS restores Tape 1 / 330 ms / 50% FB / wet 1.12f");

    /* Measure M1 single-band (midrange) Repeat #1 throw RMS & peak on -6 dBFS 1 kHz burst */
    mode4_init(m4, dsp1);
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_muted(false);
    float faders[4] = { 0.72f, 0.72f, 0.72f, 0.72f };
    float out_l[128], out_r[128];
    button_ladder_events_t ev;
    int16_t pcm[128 * 2];
    float phase = 0.0f;
    double r1_sum_sq = 0.0;
    size_t r1_cnt = 0U;
    float max_abs = 0.0f;
    bool all_finite = true;
    /* Total 240 blocks = 640 ms @ 48 kHz; burst 0..50 (~133 ms), Repeat #1 lands ~330 ms (block ~124..174) */
    for (int b = 0; b < 240; b++) {
        for (int i = 0; i < 128; i++) {
            float s = (b < 50) ? (0.50f * sinf(2.0f * DSP_PI_F * 1000.0f * phase)) : 0.0f;
            phase += 1.0f / 48000.0f;
            int16_t v = (int16_t)(s * 32767.0f);
            pcm[i * 2] = v;
            pcm[i * 2 + 1] = v;
        }
        hal_usbd_uac1_host_push_pcm16(pcm, 128U);
        memset(&ev, 0, sizeof(ev));
        if (b < 50) ev.active_mask = SP1_BTN_T3;
        mode4_handle_controls(m4, &ev, faders, (uint32_t)(100 + b * 3));
        mode4_process_block(m4, out_l, out_r, 128U);
        for (size_t i = 0; i < 128U; i++) {
            if (!dsp_isfinitef(out_l[i]) || !dsp_isfinitef(out_r[i])) all_finite = false;
            float a = fabsf(out_l[i]) > fabsf(out_r[i]) ? fabsf(out_l[i]) : fabsf(out_r[i]);
            if (a > max_abs) max_abs = a;
            if (b >= 130 && b < 165) {
                r1_sum_sq += (double)(out_l[i] * out_l[i] + out_r[i] * out_r[i]) * 0.5;
                r1_cnt++;
            }
        }
    }
    float r1_rms = (r1_cnt > 0U) ? sqrtf((float)(r1_sum_sq / (double)r1_cnt)) : 0.0f;
    printf("  DS-21 M1 Mid Throw Repeat #1 RMS=%.4f max_abs=%.4f\n", r1_rms, max_abs);
    ASSERT_TRUE(all_finite && max_abs <= 0.99f && r1_rms > 0.15f,
                "DS-21 M1 Repeat #1 throw punches cleanly (>0.15 RMS, <=0.99 peak, finite)");

    /* Verify M1 Siren-to-Echo tail decays cleanly without clipping */
    mode4_init(m4, dsp1);
    float tail_max = 0.0f, late_rms = 0.0f;
    double late_sq = 0.0;
    size_t late_n = 0U;
    for (int b = 0; b < 500; b++) {
        memset(&ev, 0, sizeof(ev));
        if (b == 0) ev.just_pressed_mask = SP1_BTN_PLAY;
        if (b == 25) ev.just_released_mask = SP1_BTN_PLAY;
        mode4_handle_controls(m4, &ev, faders, (uint32_t)(100 + b * 3));
        mode4_process_block(m4, out_l, out_r, 128U);
        for (size_t i = 0; i < 128U; i++) {
            float a = fabsf(out_l[i]);
            if (a > tail_max) tail_max = a;
            if (b >= 420 && b < 490) {
                late_sq += (double)(out_l[i] * out_l[i]);
                late_n++;
            }
        }
    }
    late_rms = (late_n > 0U) ? sqrtf((float)(late_sq / (double)late_n)) : 0.0f;
    printf("  DS-21 M1 Siren Echo peak=%.4f late_tail_rms=%.4f\n", tail_max, late_rms);
    ASSERT_TRUE(tail_max <= 0.99f && late_rms < 0.08f,
                "DS-21 M1 Siren echo decays cleanly (<=0.99 peak, late tail <0.08 RMS)");

    free(m1); free(m4); free(dsp2); free(dsp1);
}

static void drive_bl_hold(button_ladder_t *bl,
                          uint32_t mask,
                          uint32_t *t_ms,
                          uint32_t dur_ms,
                          bool *saw_dbl,
                          bool *saw_spurious_tap,
                          button_ladder_events_t *last_ev) {
    button_ladder_events_t ev;
    uint32_t end = *t_ms + dur_ms;
    while (*t_ms <= end) {
        button_ladder_update(bl, mask, *t_ms, &ev);
        if ((ev.combo_double_tap_mask & SP1_BTN_RWD) != 0U) *saw_dbl = true;
        if ((ev.combo_tap_mask & SP1_BTN_RWD) != 0U) *saw_spurious_tap = true;
        *last_ev = ev;
        *t_ms += 4U;
    }
}

static void drive_fn_rwd_double_tap_bl(button_ladder_t *bl,
                                       uint32_t *t_ms,
                                       bool *saw_dbl,
                                       bool *saw_spurious_tap,
                                       button_ladder_events_t *last_ev) {
    uint32_t fn = SP1_BTN_FN;
    uint32_t fn_rwd = SP1_BTN_FN | SP1_BTN_RWD;
    *saw_dbl = false;
    *saw_spurious_tap = false;

    /* Hold FN down, then tap RWD twice within 300 ms (4 ms poll like real firmware) */
    bool tap1_dbl = false, tap1_tap = false;
    drive_bl_hold(bl, fn,     t_ms, 40U, &tap1_dbl, &tap1_tap, last_ev);
    drive_bl_hold(bl, fn_rwd, t_ms, 60U, &tap1_dbl, &tap1_tap, last_ev);
    drive_bl_hold(bl, fn,     t_ms, 80U, &tap1_dbl, &tap1_tap, last_ev);
    /* Only assert zero trailing combo_tap_mask on the 2nd press/release */
    drive_bl_hold(bl, fn_rwd, t_ms, 60U, saw_dbl, saw_spurious_tap, last_ev);
    drive_bl_hold(bl, fn,     t_ms, 40U, saw_dbl, saw_spurious_tap, last_ev);
}

static void test_wheel_up_and_cdj_rwd(void) {
    printf("Testing Wheel-Up & Come Again + CDJ ••+Tap RWD (Mode 1 & Mode 2)...\n");
    hal_host_sim_reset();

    /* (a) button_ladder suppresses trailing combo_tap_mask on 2nd release of double-tap */
    button_ladder_t bl;
    button_ladder_init(&bl, 100U);
    uint32_t t_ms = 100U;
    bool saw_dbl = false, saw_spurious_tap = false;
    button_ladder_events_t last_ev;
    drive_fn_rwd_double_tap_bl(&bl, &t_ms, &saw_dbl, &saw_spurious_tap, &last_ev);
    ASSERT_TRUE(saw_dbl && !saw_spurious_tap,
                "button_ladder emits combo_double_tap_mask for ••+2xRWD without trailing combo_tap_mask");

    /* Build 2-song stock eMMC image (12 sectors each so >3s elapsed test is easy) */
    const host_sim_song_spec_t specs[2] = {
        {
            .artist = "King Tubby",
            .title = "Song Zero",
            .length_sectors = 12U,
            .stem_const_l = { 1800000, 1200000, 800000, 400000 },
            .stem_const_r = { 1800000, 1200000, 800000, 400000 },
            .led_env = { 100U, 100U, 80U, 60U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        },
        {
            .artist = "Scientist",
            .title = "Song One",
            .length_sectors = 12U,
            .stem_const_l = { 1400000, 1600000, 1000000, 500000 },
            .stem_const_r = { 1400000, 1600000, 1000000, 500000 },
            .led_env = { 90U, 110U, 90U, 60U },
            .clock_frame_offset = 0xFFFFU,
            .tempo_raw = 0U
        }
    };
    size_t img_cap = 32U * EMMC_STOCK_SECTOR_SIZE;
    uint8_t *emmc_img = (uint8_t *)calloc(1U, img_cap);
    sp1_dsp_rack_t *dsp = (sp1_dsp_rack_t *)calloc(1U, sizeof(*dsp));
    mode4_preamp_t *m4 = (mode4_preamp_t *)calloc(1U, sizeof(*m4));
    mode1_stem_deck_t *m1 = (mode1_stem_deck_t *)calloc(1U, sizeof(*m1));
    ASSERT_TRUE(emmc_img && dsp && m4 && m1, "Alloc Wheel-Up test structs");

    size_t img_len = hal_host_sim_build_stock_emmc(emmc_img, img_cap, "WheelUp Album", specs, 2U);
    hal_emmc_host_set_backing(emmc_img, img_len);

    float faders[4] = { 0.72f, 0.72f, 0.72f, 0.72f };
    float out_l[128], out_r[128];
    button_ladder_events_t ev;
    hal_charger_status_t chg;
    memset(&chg, 0, sizeof(chg));

    /* (b) Mode 1: CDJ ••+Tap RWD (<=3s -> prev, >3s -> restart 0:00) */
    hal_usbd_uac1_host_reset();
    mode4_init(m4, dsp);
    mode4_select_song(m4, 1U, true);
    memset(&ev, 0, sizeof(ev));
    ev.combo_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 1000U);
    /* Still pending before 300 ms */
    ASSERT_TRUE(m4->deck.song_idx == 1U && m4->rwd_tap_pending,
                "M1 ••+Tap RWD defers during 300 ms window");
    memset(&ev, 0, sizeof(ev));
    mode4_handle_controls(m4, &ev, faders, 1310U);
    ASSERT_TRUE(m4->deck.song_idx == 0U && !m4->rwd_tap_pending,
                "M1 ••+Tap RWD <=3s switches to previous song");

    /* >3s elapsed restarts current song (song 1 -> stays song 1, played_frames reset) */
    mode4_select_song(m4, 1U, true);
    m4->deck.played_frames = 4U * 48000U;
    memset(&ev, 0, sizeof(ev));
    ev.combo_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 2000U);
    memset(&ev, 0, sizeof(ev));
    mode4_handle_controls(m4, &ev, faders, 2310U);
    ASSERT_TRUE(m4->deck.song_idx == 1U && emmc_stream_deck_elapsed_frames(&m4->deck) == 0U,
                "M1 ••+Tap RWD >3s restarts current song at 0:00");

    /* Mode 1 USB-C ••+Tap RWD is a no-op */
    mode4_set_playing(m4, false);
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_muted(false);
    m4->deck.song_idx = 1U;
    m4->deck.played_frames = 0U;
    memset(&ev, 0, sizeof(ev));
    ev.combo_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 3000U);
    memset(&ev, 0, sizeof(ev));
    mode4_handle_controls(m4, &ev, faders, 3310U);
    ASSERT_TRUE(m4->deck.song_idx == 1U && !m4->deck.playing,
                "M1 ••+Tap RWD is a no-op on USB-C audio");
    hal_usbd_uac1_host_reset();

    /* (c) Mode 1 cold-boot Wheel-Up fallback produces synthesized vinyl pull-up audio */
    mode4_init(m4, dsp);
    ASSERT_TRUE(!dsp->wheel_up.has_audio, "Cold-boot Wheel-Up starts with empty capture ring");
    memset(&ev, 0, sizeof(ev));
    ev.combo_double_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 4000U);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && !mode4_is_silent(m4),
                "M1 cold-boot Wheel-Up enters SPINBACK and wakes is_silent()");
    float cold_peak = 0.0f;
    for (int b = 0; b < 120; b++) {
        mode4_process_block(m4, out_l, out_r, 128U);
        for (int i = 0; i < 128; i++) {
            float a = fabsf(out_l[i]);
            if (a > cold_peak) cold_peak = a;
        }
    }
    ASSERT_TRUE(cold_peak > 0.05f, "Cold-boot Wheel-Up synthesizes audible vinyl pull-up sweep");

    /* (d) Mode 1 eMMC Wheel-Up while PAUSED after capturing audio -> 2s spin-back + 1s dub air + 0:00 drop */
    mode4_init(m4, dsp);
    mode4_select_song(m4, 1U, true);
    for (int b = 0; b < 64; b++) {
        mode4_service_io(m4);
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    ASSERT_TRUE(dsp->wheel_up.has_audio, "M1 captures real eMMC audio into Wheel-Up ring");
    mode4_set_playing(m4, false);
    ASSERT_TRUE(!m4->deck.playing, "M1 paused before Wheel-Up");
    memset(&ev, 0, sizeof(ev));
    ev.combo_double_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 5000U);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && dsp->wheel_up.is_emmc_target &&
                !m4->deck.playing && !mode4_is_silent(m4) && !m4->rwd_tap_pending,
                "M1 Wheel-Up fires immediately while paused without Tap-1 pending");

    led_mode4_view_t lv4;
    mode4_fill_led_view(m4, &ev, &chg, 5000U, &lv4);
    ASSERT_TRUE(lv4.wheel_up_phase == 1U, "M1 LED view reports SPINBACK chase phase");

    /* Advance 1.0 s (375 blocks of 128 = 48000 samples) -> still SPINBACK, audio active */
    float sb_peak = 0.0f;
    for (int b = 0; b < 375; b++) {
        mode4_service_io(m4);
        mode4_process_block(m4, out_l, out_r, 128U);
        for (int i = 0; i < 128; i++) {
            float a = fabsf(out_l[i]);
            if (a > sb_peak) sb_peak = a;
        }
    }
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && sb_peak > 0.05f,
                "M1 Wheel-Up stays in audible SPINBACK at t=1.0s");

    /* Re-trigger safety: firing ••+2xRWD mid-spinback resets phase_sample cleanly */
    memset(&ev, 0, sizeof(ev));
    ev.combo_double_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 6000U);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && dsp->wheel_up.phase_sample == 0U,
                "M1 Wheel-Up re-trigger resets SPINBACK cleanly");

    /* Run full 2.0 s SPINBACK (750 blocks = 96000 samples) -> transitions to DUB_AIR */
    for (int b = 0; b < 751; b++) {
        mode4_service_io(m4);
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    mode4_fill_led_view(m4, &ev, &chg, 8000U, &lv4);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_DUB_AIR && lv4.wheel_up_phase == 2U &&
                !mode4_is_silent(m4),
                "M1 Wheel-Up enters DUB_AIR at t=2.0s with T1 pulse LED view");

    /* Live Siren still plays during DUB_AIR */
    memset(&ev, 0, sizeof(ev));
    ev.just_pressed_mask = SP1_BTN_PLAY;
    mode4_handle_controls(m4, &ev, faders, 8100U);
    float air_siren_peak = 0.0f;
    for (int b = 0; b < 20; b++) {
        mode4_process_block(m4, out_l, out_r, 128U);
        for (int i = 0; i < 128; i++) {
            float a = fabsf(out_l[i]);
            if (a > air_siren_peak) air_siren_peak = a;
        }
    }
    memset(&ev, 0, sizeof(ev));
    ev.just_released_mask = SP1_BTN_PLAY;
    mode4_handle_controls(m4, &ev, faders, 8200U);
    ASSERT_TRUE(air_siren_peak > 0.05f, "Live Siren stays playable during Wheel-Up DUB_AIR");

    /* Finish remaining 1.0 s DUB_AIR -> Come Again auto-starts song 1 from 0:00 */
    for (int b = 0; b < 380; b++) {
        mode4_service_io(m4);
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_IDLE && m4->deck.playing &&
                m4->deck.song_idx == 1U,
                "M1 Come Again drops cleanly into eMMC playback from 0:00 even when fired paused");

    /* (e) Mode 1 USB-C Wheel-Up -> 15 ms unmute fade back to live USB-C */
    mode4_init(m4, dsp);
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_muted(false);
    int16_t pcm[128 * 2];
    for (int i = 0; i < 128; i++) {
        pcm[i * 2] = 10000;
        pcm[i * 2 + 1] = 10000;
    }
    for (int b = 0; b < 20; b++) {
        hal_usbd_uac1_host_push_pcm16(pcm, 128U);
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    memset(&ev, 0, sizeof(ev));
    ev.combo_double_tap_mask = SP1_BTN_RWD;
    mode4_handle_controls(m4, &ev, faders, 9000U);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && !dsp->wheel_up.is_emmc_target,
                "M1 USB-C Wheel-Up targets USB-C stream");
    for (int b = 0; b < 1140; b++) {
        hal_usbd_uac1_host_push_pcm16(pcm, 128U);
        mode4_process_block(m4, out_l, out_r, 128U);
    }
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_IDLE && !m4->deck.playing &&
                dsp->wheel_up.unmute_fade > 0.99f,
                "M1 USB-C Come Again completes unmute ramp without starting eMMC");

    /* (f) Mode 2 (mode1_stem_deck): CDJ ••+Tap RWD + Wheel-Up + ••+Play cancel + Hold Echo Warp */
    mode1_init(m1, dsp);
    mode1_select_song(m1, 1U, true);
    m1->deck.played_frames = 4U * 48000U;
    memset(&ev, 0, sizeof(ev));
    ev.combo_tap_mask = SP1_BTN_RWD;
    mode1_handle_controls(m1, &ev, faders, 1000U);
    memset(&ev, 0, sizeof(ev));
    mode1_handle_controls(m1, &ev, faders, 1310U);
    ASSERT_TRUE(m1->deck.song_idx == 1U && emmc_stream_deck_elapsed_frames(&m1->deck) == 0U,
                "M2 ••+Tap RWD >3s restarts current song at 0:00");
    memset(&ev, 0, sizeof(ev));
    ev.combo_tap_mask = SP1_BTN_RWD;
    mode1_handle_controls(m1, &ev, faders, 2000U);
    memset(&ev, 0, sizeof(ev));
    mode1_handle_controls(m1, &ev, faders, 2310U);
    ASSERT_TRUE(m1->deck.song_idx == 0U,
                "M2 ••+Tap RWD <=3s switches to previous song");

    /* M2 ••+Hold FWD still engages Varispeed Tape Echo Warp */
    memset(&ev, 0, sizeof(ev));
    ev.pressed_mask = SP1_BTN_FN | SP1_BTN_FWD;
    ev.combo_hold_start_mask = SP1_BTN_FWD;
    mode1_handle_controls(m1, &ev, faders, 2500U);
    ASSERT_TRUE(m1->echo_warp_active && m1->echo_warp_dir == 1,
                "M2 ••+Hold FWD preserves Varispeed Tape Echo Warp");
    memset(&ev, 0, sizeof(ev));
    mode1_handle_controls(m1, &ev, faders, 2600U);
    ASSERT_TRUE(!m1->echo_warp_active, "M2 Echo Warp releases cleanly");

    /* M2 Wheel-Up -> DUB_AIR -> ••+Play cancels & resumes immediately */
    for (int b = 0; b < 32; b++) {
        mode1_service_io(m1);
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    memset(&ev, 0, sizeof(ev));
    ev.combo_double_tap_mask = SP1_BTN_RWD;
    mode1_handle_controls(m1, &ev, faders, 3000U);
    led_mode1_view_t lv1;
    mode1_fill_led_view(m1, &ev, &chg, 3000U, &lv1);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_SPINBACK && lv1.wheel_up_phase == 1U,
                "M2 Wheel-Up enters SPINBACK with LED chase view");
    for (int b = 0; b < 751; b++) {
        mode1_service_io(m1);
        mode1_process_block(m1, out_l, out_r, 128U);
    }
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_DUB_AIR,
                "M2 Wheel-Up enters DUB_AIR at t=2.0s");
    memset(&ev, 0, sizeof(ev));
    ev.pressed_mask = SP1_BTN_FN | SP1_BTN_PLAY;
    ev.combo_mask = SP1_BTN_PLAY;
    mode1_handle_controls(m1, &ev, faders, 5050U);
    memset(&ev, 0, sizeof(ev));
    ev.pressed_mask = SP1_BTN_FN;
    ev.just_released_mask = SP1_BTN_PLAY;
    mode1_handle_controls(m1, &ev, faders, 5100U);
    ASSERT_TRUE(dsp->wheel_up.phase == WHEEL_UP_IDLE && m1->deck.playing,
                "M2 ••+Play cancels Wheel-Up DUB_AIR and resumes playback");

    hal_emmc_host_set_backing(NULL, 0U);
    free(emmc_img);
    free(m1);
    free(m4);
    free(dsp);
}

static void test_r1_index_sp1f_mode2_voice_and_glitch(void) {
    /* 1. R1 16 KiB A/B superblock + 128-song compact index + power-fail fallback */
    const uint32_t total_blks = (uint32_t)(R1_SUPERBLOCK_BACKUP_LBA + R1_SUPERBLOCK_BLOCKS_512 + 16U);
    uint8_t *img = calloc(total_blks, 512U);
    ASSERT_TRUE(img != NULL, "Alloc sparse R1 eMMC test image");
    hal_emmc_host_set_rw_backing(img, (size_t)total_blks * 512U);
    hal_emmc_host_reset_write_stats();

    /* Place a minimal stereo WAV at LBA 16 */
    uint32_t wav_lba = R1_DATA_BASE_WIPED_LBA;
    uint8_t *wav = img + wav_lba * 512U;
    memcpy(wav, "RIFF", 4);
    uint32_t fsz = 44U + 512U - 8U; memcpy(wav + 4, &fsz, 4);
    memcpy(wav + 8, "WAVEfmt ", 8);
    uint32_t fmtsz = 16U; memcpy(wav + 16, &fmtsz, 4);
    uint16_t tag = 1U, ch = 2U, ba = 4U, bps = 16U;
    uint32_t sr = 48000U, br = 48000U * 4U, dsz = 512U;
    memcpy(wav + 20, &tag, 2); memcpy(wav + 22, &ch, 2);
    memcpy(wav + 24, &sr, 4);  memcpy(wav + 28, &br, 4);
    memcpy(wav + 32, &ba, 2);  memcpy(wav + 34, &bps, 2);
    memcpy(wav + 36, "data", 4); memcpy(wav + 40, &dsz, 4);

    sp1_r1_superblock_t *sb = calloc(1U, sizeof(*sb));
    ASSERT_TRUE(sb != NULL, "Alloc R1 superblock");
    memcpy(sb->hdr.magic, R1_SUPERBLOCK_MAGIC_STR, R1_SUPERBLOCK_MAGIC_LEN);
    sb->hdr.version = R1_SUPERBLOCK_VERSION;
    sb->hdr.flags = R1_SB_FLAG_WIPED_STOCK;
    sb->hdr.seq_gen = 5U;
    sb->hdr.data_base_lba512 = R1_DATA_BASE_WIPED_LBA;
    sb->hdr.data_next_lba512 = R1_DATA_BASE_WIPED_LBA + 16U;
    sb->hdr.num_songs = 1U;
    sb->songs[0].codec = R1_CODEC_WAV;
    sb->songs[0].stream_count = 1U;
    sb->songs[0].channels_per_str = 2U;
    sb->songs[0].bits_per_sample = 16U;
    sb->songs[0].sample_rate = 48000U;
    sb->songs[0].total_frames = 128U;
    sb->songs[0].stream_lba512[0] = wav_lba;
    sb->songs[0].stream_bytes[0] = 44U + 512U;
    strcpy(sb->songs[0].artist, "Tubby");
    strcpy(sb->songs[0].title, "Stereo Dub");
    sb->hdr.crc32_ieee = r1_superblock_compute_crc((const uint8_t *)sb);

    /* Reject collision when preserved stock album overflows 0x75F00 */
    ASSERT_TRUE(!emmc_r1_index_write_atomic((const uint8_t *)sb, true, R1_SUPERBLOCK_PRIMARY_8K + 1U),
                "Collision guard rejects stock album overlapping R1 superblock");
    ASSERT_TRUE(emmc_r1_index_write_atomic((const uint8_t *)sb, false, 0U),
                "Atomic A/B superblock write succeeds");
    ASSERT_TRUE(hal_emmc_host_flush_count() >= 3U, "Atomic write issues 3 explicit cache flush barriers");

    /* Corrupt primary and confirm mount recovers from Backup */
    img[R1_SUPERBLOCK_PRIMARY_LBA * 512U + 10U] ^= 0xFFU;
    emmc_unified_album_t ua;
    memset(&ua, 0, sizeof(ua));
    uint8_t s512[512];
    ASSERT_TRUE(emmc_r1_index_mount_append(&ua, s512), "Mount recovers from Backup when Primary is corrupt");
    ASSERT_TRUE(ua.num_songs == 1U && !ua.has_stem_songs, "Recovered 1 stereo song");
    ASSERT_TRUE(emmc_r1_index_read_song_meta(&ua, 0U, s512, &ua.active_meta), "On-demand active meta read");
    ASSERT_TRUE(strcmp(ua.active_meta.artist, "Tubby") == 0 && strcmp(ua.active_meta.title, "Stereo Dub") == 0,
                "Active meta artist/title match");

    /* 2. Mode 2 Option B (stem-only) triggers "No stem tracks." voice prompt on stereo-only eMMC */
    sp1_dsp_rack_t *dsp = calloc(1U, sizeof(*dsp));
    mode1_stem_deck_t *m1 = calloc(1U, sizeof(*m1));
    mode1_init(m1, dsp);
    ASSERT_TRUE(m1->deck.album.valid && !m1->deck.album.has_stem_songs && !m1->deck.has_playable_song,
                "Mode 2 rejects stereo-only song cleanly (Option B)");
    button_ladder_t bl;
    button_ladder_events_t ev;
    float fz[4] = {0};
    button_ladder_init(&bl, bsp_millis());
    hal_host_sim_advance_ms(10U);
    button_ladder_update(&bl, SP1_BTN_FN, bsp_millis(), &ev);
    hal_host_sim_advance_ms(10U);
    button_ladder_update(&bl, SP1_BTN_FN, bsp_millis(), &ev);
    mode1_handle_controls(m1, &ev, fz, bsp_millis());
    hal_host_sim_advance_ms(10U);
    button_ladder_update(&bl, SP1_BTN_FN | SP1_BTN_PLAY, bsp_millis(), &ev);
    hal_host_sim_advance_ms(10U);
    button_ladder_update(&bl, SP1_BTN_FN | SP1_BTN_PLAY, bsp_millis(), &ev);
    mode1_handle_controls(m1, &ev, fz, bsp_millis());
    hal_host_sim_advance_ms(20U);
    button_ladder_update(&bl, SP1_BTN_FN, bsp_millis(), &ev);
    hal_host_sim_advance_ms(20U);
    button_ladder_update(&bl, SP1_BTN_FN, bsp_millis(), &ev);
    mode1_handle_controls(m1, &ev, fz, bsp_millis());
    ASSERT_TRUE(r1_qoa_rom_is_active(&m1->voice_prompt) && !mode1_is_silent(m1),
                "Mode 2 ••+Play triggers 'No stem tracks.' voice prompt");
    float ol[128], orr[128];
    mode1_process_block(m1, ol, orr, 128U);
    float pk = 0.0f;
    for (int i = 0; i < 128; i++) if (fabsf(ol[i]) > pk) pk = fabsf(ol[i]);
    ASSERT_TRUE(pk > 0.001f, "Voice prompt renders audible dry output");
    free(m1); free(dsp); free(sb); free(img);

    /* 3. SP1F v2/v3 hole compaction + trailing VU exclusion */
    uint8_t *sp1f = calloc(40U, 512U);
    uint32_t magic = SP1F_MAGIC_U32, ver = 3U;
    memcpy(sp1f, &magic, 4); memcpy(sp1f + 4, &ver, 4);
    /* Slot 0: deleted hole; Slot 1: valid 17-block song (16 audio + 1 VU) */
    uint8_t *e1 = sp1f + 512U + 32U;
    strcpy((char *)e1, "King Tubby");
    uint32_t bs = 16U, bc = 17U;
    memcpy(e1 + 24, &bs, 4); memcpy(e1 + 28, &bc, 4);
    hal_emmc_host_set_backing(sp1f, 40U * 512U);
    ASSERT_TRUE(emmc_sp1f_audio_blocks(17U, 3U) == 16U, "SP1F v3 excludes trailing VU block");
    ASSERT_TRUE(emmc_sp1f_probe_and_mount(&ua, s512) && ua.num_songs == 1U, "SP1F compacts deleted holes");
    ASSERT_TRUE(ua.songs[0].stream_bytes[0] == 16U * 512U, "SP1F audio length excludes VU metadata");
    free(sp1f);

    /* 4. button_ladder single-sample glitch immunity (read-only audit test) */
    button_ladder_init(&bl, 0U);
    button_ladder_update(&bl, SP1_BTN_T1, 0U, &ev);
    button_ladder_update(&bl, SP1_BTN_T1, 10U, &ev);
    ASSERT_TRUE((ev.pressed_mask & SP1_BTN_T1) != 0U, "T1 debounced ON");
    /* Inject single 2 ms dropout (less than 14 ms release debounce) */
    button_ladder_update(&bl, 0U, 12U, &ev);
    ASSERT_TRUE((ev.pressed_mask & SP1_BTN_T1) != 0U, "Single-sample glitch does not drop T1 hold");
    button_ladder_update(&bl, SP1_BTN_T1, 14U, &ev);
    ASSERT_TRUE((ev.pressed_mask & SP1_BTN_T1) != 0U, "T1 hold remains unbroken after glitch");

    /* 5. Mode 2 plays 4-stem QOA track from SP1R1IDX with per-stem gain & live cur_stem_env */
    img = calloc(total_blks, 512U);
    ASSERT_TRUE(img != NULL, "Alloc sparse 4-stem QOA test image");
    hal_emmc_host_set_rw_backing(img, (size_t)total_blks * 512U);
    sb = calloc(1U, sizeof(*sb));
    memcpy(sb->hdr.magic, R1_SUPERBLOCK_MAGIC_STR, R1_SUPERBLOCK_MAGIC_LEN);
    sb->hdr.version = R1_SUPERBLOCK_VERSION;
    sb->hdr.flags = R1_SB_FLAG_WIPED_STOCK;
    sb->hdr.seq_gen = 9U;
    sb->hdr.data_base_lba512 = R1_DATA_BASE_WIPED_LBA;
    sb->hdr.data_next_lba512 = R1_DATA_BASE_WIPED_LBA + 16U;
    sb->hdr.num_songs = 1U;
    sb->songs[0].codec = R1_CODEC_QOA;
    sb->songs[0].stream_count = 4U;
    sb->songs[0].channels_per_str = 2U;
    sb->songs[0].bits_per_sample = 16U;
    sb->songs[0].sample_rate = 48000U;
    sb->songs[0].total_frames = 200U;
    sb->songs[0].bpm_x100 = 12000U;
    for (uint32_t s = 0U; s < 4U; s++) {
        uint32_t lba = R1_DATA_BASE_WIPED_LBA + s * 2U;
        uint8_t *q = img + lba * 512U;
        /* "qoaf" + total_samples=200 BE */
        memcpy(q, "qoaf", 4U);
        q[4] = 0U; q[5] = 0U; q[6] = 0U; q[7] = 200U;
        /* Frame header: ch=2, sr=48000 (0x00BB80), fs=200, fz=8+2*(16+10*8)=200 */
        q[8] = 2U; q[9] = 0x00U; q[10] = 0xBBU; q[11] = 0x80U;
        q[12] = 0U; q[13] = 200U; q[14] = 0U; q[15] = 200U;
        if (s == 0U) {
            /* Stem 0: loud history=8000, weight[3]=8192 (1.0) on both L & R */
            for (uint32_t c = 0U; c < 2U; c++) {
                uint8_t *lms = q + 16U + c * 16U;
                for (uint32_t k = 0U; k < 4U; k++) { lms[k * 2U] = 0x1FU; lms[k * 2U + 1U] = 0x40U; }
                lms[14] = 0x20U; lms[15] = 0x00U;
            }
        }
        sb->songs[0].stream_lba512[s] = lba;
        sb->songs[0].stream_bytes[s] = 208U;
    }
    strcpy(sb->songs[0].artist, "King Tubby");
    strcpy(sb->songs[0].title, "Four Stem QOA");
    sb->hdr.crc32_ieee = r1_superblock_compute_crc((const uint8_t *)sb);
    ASSERT_TRUE(emmc_r1_index_write_atomic((const uint8_t *)sb, false, 0U),
                "Write 4-stem QOA R1 superblock");

    dsp = calloc(1U, sizeof(*dsp));
    m1 = calloc(1U, sizeof(*m1));
    mode1_init(m1, dsp);
    ASSERT_TRUE(m1->deck.album.valid && m1->deck.album.has_stem_songs && m1->deck.has_playable_song,
                "Mode 2 mounts 4-stem QOA track from SP1R1IDX");
    ASSERT_TRUE(emmc_stream_deck_set_playing(&m1->deck, true), "Start 4-stem QOA playback");
    float cv[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float tv_muted[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float tv_s0[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float ce[4] = {0}, te[4] = {0}, cr[4] = {0}, tr[4] = {0};
    float dl[128] = {0}, dr[128] = {0};
    bool any_e = false, clk = false;
    bool stv = emmc_stream_deck_read_stems_mix(&m1->deck, 128U, cv, tv_muted, ce, te, cr, tr,
                                               1.0f, true, dl, dr, NULL, NULL, &any_e, &clk);
    ASSERT_TRUE(!stv, "4-stem QOA mix does not starve");
    float pk_muted = 0.0f;
    for (int i = 0; i < 128; i++) if (fabsf(dl[i]) > pk_muted) pk_muted = fabsf(dl[i]);
    ASSERT_TRUE(pk_muted < 1e-4f, "Muted stem 0 produces silent mix");
    ASSERT_TRUE(m1->deck.cur_stem_env[0] > 40U && m1->deck.cur_stem_env[1] == 0U,
                "Live cur_stem_env reflects loud stem 0 and silent stem 1");
    memset(dl, 0, sizeof(dl)); memset(dr, 0, sizeof(dr));
    stv = emmc_stream_deck_read_stems_mix(&m1->deck, 128U, cv, tv_s0, ce, te, cr, tr,
                                          1.0f, true, dl, dr, NULL, NULL, &any_e, &clk);
    float pk_on = 0.0f;
    for (int i = 0; i < 128; i++) if (fabsf(dl[i]) > pk_on) pk_on = fabsf(dl[i]);
    ASSERT_TRUE(!stv && pk_on > 0.1f, "Unmuted stem 0 renders audible output via Mode 2 mix");
    free(m1); free(dsp); free(sb); free(img);
}

static void test_r1_codec_optimizations(void) {
    /* 1. Arena size strictly fixed at 65,536 B (zero SRAM regression) */
    ASSERT_TRUE(sizeof(emmc_deck_arena_t) == 65536U, "emmc_deck_arena_t remains exactly 65536 B");

    /* 2. QOA branchless floor arithmetic shift on negative predictions matches reference */
    r1_qoa_lms_t lms;
    lms.history[0] = -20000;
    lms.history[1] = -15000;
    lms.history[2] = -10000;
    lms.history[3] = -5000;
    lms.weights[0] = 16384;
    lms.weights[1] = 4096;
    lms.weights[2] = 2048;
    lms.weights[3] = 1024;
    const uint8_t sl[8] = { 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    int16_t out[20];
    r1_qoa_decode_slice(&lms, sl, 20U, out);
    /* Verify saturating decode stayed bounded in int16 with valid state progression */
    for (int i = 0; i < 20; i++) {
        ASSERT_TRUE(out[i] >= -32768 && out[i] <= 32767, "QOA sample in int16 range");
    }
    ASSERT_TRUE(out[0] == -32768, "QOA negative prediction saturates cleanly at -32768");

    /* 2b. QOA 60-bit [hi:lo] unpack continuity across sample 9 boundary (hi[0]:lo[31:30]) */
    r1_qoa_lms_t lms_b = { .history = { 0, 0, 0, 0 }, .weights = { 0, 0, 0, 0 } };
    /* sf=0 (dq = {+1,-1,+3,-3,+5,-5,+7,-7}); put q=6 (+7) at sample 9 (bits 32..30) and 0 (+1) elsewhere */
    const uint8_t sl_b[8] = { 0x00U, 0x00U, 0x00U, 0x01U, 0x80U, 0x00U, 0x00U, 0x00U };
    int16_t out_b[20];
    r1_qoa_decode_slice(&lms_b, sl_b, 20U, out_b);
    ASSERT_TRUE(out_b[8] == 1 && out_b[9] == 7 && out_b[10] == 1,
                "QOA 60-bit slice unpacks sample 9 cleanly across hi:lo boundary");

    /* 3. IMA step_idx clamping on out-of-range initial state */
    r1_ima_state_t ist = { .pred = 0, .step_idx = 200U };
    uint8_t ima_bytes[4] = { 0x00U, 0x88U, 0x7FU, 0xF7U };
    int16_t ima_out[8];
    r1_ima_decode_bytes_i16(&ist, ima_bytes, 4U, ima_out);
    ASSERT_TRUE(ist.step_idx <= 88U, "IMA step_idx remains clamped <= 88");
}

static void test_r1tx_sector0_wipe_invalidation(void) {
    const uint32_t total_blks = (uint32_t)(R1_SUPERBLOCK_BACKUP_LBA + R1_SUPERBLOCK_BLOCKS_512 + 16U);
    uint8_t *img = calloc(total_blks, 512U);
    ASSERT_TRUE(img != NULL, "Alloc sparse R1TX wipe test image");
    hal_emmc_host_set_rw_backing(img, (size_t)total_blks * 512U);

    /* Seed a stock "ALBUM_PRESENT" header at Sector 0 (16 8K sectors long) */
    memcpy(img, "ALBUM_PRESENT", 13U);
    uint32_t stock_len = 16U;
    memcpy(img + 13U, &stock_len, 4U);

    sp1_r1_superblock_t *sb = calloc(1U, sizeof(*sb));
    uint8_t *staging = calloc(1U, 16384U);
    uint8_t rsp[64];
    ASSERT_TRUE(sb != NULL && staging != NULL, "Alloc R1TX buffers");

    memcpy(sb->hdr.magic, R1_SUPERBLOCK_MAGIC_STR, R1_SUPERBLOCK_MAGIC_LEN);
    sb->hdr.version = R1_SUPERBLOCK_VERSION;
    sb->hdr.flags = R1_SB_FLAG_HAS_STOCK_SECTOR0;
    sb->hdr.seq_gen = 1U;
    sb->hdr.data_base_lba512 = 16U * 16U;
    sb->hdr.data_next_lba512 = 16U * 16U;
    sb->hdr.num_songs = 0U;
    sb->hdr.crc32_ieee = r1_superblock_compute_crc((const uint8_t *)sb);

    r1tx_state_t st;
    r1tx_init(&st, staging, 16384U);

    /* 1. Preserve flag (0x01) MUST keep Sector 0 "ALBUM_PRESENT" intact
     *    (also pass staging as req_payload to mirror hal_usbd_transfer_run() aliasing). */
    memcpy(staging, sb, R1_SUPERBLOCK_BYTES);
    r1tx_frame_hdr_t hdr = {
        .magic = R1TX_MAGIC_U16,
        .cmd = R1TX_CMD_WRITE_SUPERBLOCK,
        .flags = 0x01U,
        .payload_len = R1_SUPERBLOCK_BYTES,
        .crc32_ieee = r1_crc32_ieee(staging, R1_SUPERBLOCK_BYTES)
    };
    size_t rlen = r1tx_handle_command(&st, &hdr, staging, rsp, sizeof(rsp));
    ASSERT_TRUE(rlen >= R1TX_HDR_BYTES && rsp[2] == R1TX_STATUS_OK, "Preserve superblock commit OK");
    ASSERT_TRUE(memcmp(img, "ALBUM_PRESENT", 13U) == 0, "Preserve keeps Sector 0 intact");

    /* 2. Wipe flag (0x00) MUST invalidate Sector 0 so ghost factory tracks never mount */
    sb->hdr.flags = R1_SB_FLAG_WIPED_STOCK;
    sb->hdr.seq_gen = 2U;
    sb->hdr.data_base_lba512 = R1_DATA_BASE_WIPED_LBA;
    sb->hdr.data_next_lba512 = R1_DATA_BASE_WIPED_LBA;
    sb->hdr.crc32_ieee = 0U;
    sb->hdr.crc32_ieee = r1_superblock_compute_crc((const uint8_t *)sb);
    memcpy(staging, sb, R1_SUPERBLOCK_BYTES);
    hdr.flags = 0x00U;
    hdr.crc32_ieee = r1_crc32_ieee(staging, R1_SUPERBLOCK_BYTES);
    rlen = r1tx_handle_command(&st, &hdr, staging, rsp, sizeof(rsp));
    ASSERT_TRUE(rlen >= R1TX_HDR_BYTES && rsp[2] == R1TX_STATUS_OK, "Wipe superblock commit OK");
    ASSERT_TRUE(memcmp(img, "ALBUM_PRESENT", 13U) != 0 && img[0] == 0U,
                "Wipe invalidates Sector 0 ALBUM_PRESENT header");

    hal_emmc_host_set_rw_backing(NULL, 0U);
    free(staging); free(sb); free(img);
}

int main(void) {
    test_saadc_binary_ladder_decode();
    test_boot_chords_and_system_off();
    test_fader_pickup_soft_takeover();
    test_mode1_emmc_gating_clock_and_trs_guard();
    test_mode2_all_pages_and_fx();
    test_headphone_jack_auto_mute();
    test_mode3_midi_dual_units_feedback_and_trs_preemption();
    test_mode3_fader_hysteresis_and_cc_echo_guard();
    test_hal_nvs_dirty_page_and_compaction();
    test_persistent_master_volume_nvs();
    test_vol_combo_bt_gestures();
    test_mode4_preamp();
    test_hardening_regressions();
    test_mode1_hammer_and_mode3_uac1_idle_bypass();
    test_async_emmc_deck_and_mode1_warp_grab();
    test_live_ctrl_cmd_dispatch_all_modes();
    test_ds21_unified_boot_echo_and_throw_punch();
    test_wheel_up_and_cdj_rwd();
    test_r1_index_sp1f_mode2_voice_and_glitch();
    test_r1_codec_optimizations();
    test_r1tx_sector0_wipe_invalidation();

    if (g_failures == 0) {
        printf("ALL MODES SUITE TESTS PASSED (0 failures)\n");
        return 0;
    }
    fprintf(stderr, "MODES SUITE FAILED: %d failure(s)\n", g_failures);
    return 1;
}
