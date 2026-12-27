/*
 * dub+special SP-1 Milestone M1 Bring-Up Smoke Firmware (SMOKE=1)
 *
 * Exercises:
 * - BSP early init (FPU, NFCPINS->GPIO, HFXO, RC LFCLK, SysTick, LADDER_PWR)
 * - SAADC scan (F1..F4 faders, BTN_LADDER_1/2, VBAT, BTN_FN)
 * - PWM2 Track LEDs + PWM3 Play LEDs
 * - TWIM0 + CS42L42 + TAS2505 + I2S 48 kHz test tone (F1 controls pitch, F4 volume)
 * - USB-MIDI 1.0 (Unit B VID 0x1209 / PID 0x5351) + MIDI router
 * - Internal Flash NVS boot counter (0x000F7000..0x000FEFFF)
 * - BQ24232 Charger telemetry
 * - Hold BTN_FN (••) for 5s -> clean SYSTEM_OFF
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_charger.h"
#include "../hal/hal_emmc.h"
#include "../hal/hal_leds.h"
#include "../hal/hal_nvs.h"
#include "../hal/hal_saadc.h"
#include "../hal/hal_trs_midi.h"
#include "../hal/hal_usbd_midi1.h"
#include "../hal/midi_router.h"

#define SMOKE_NVS_KEY_BOOTCOUNT 0x0001U
#define SMOKE_TWO_PI            6.28318530718f

static volatile float s_tone_freq_hz = 440.0f;
static volatile float s_tone_gain    = 0.0f; /* Boot silent until Fader 4 is raised */
static float s_phase = 0.0f;

static void smoke_audio_cb(int32_t *stereo_lr_out, size_t frames, void *user_ctx) {
    (void)user_ctx;
    const float inc = (s_tone_freq_hz * SMOKE_TWO_PI) / (float)HAL_AUDIO_SAMPLE_RATE;
    const float gain = s_tone_gain;
    float ph = s_phase;

    for (size_t i = 0; i < frames; i++) {
        float s = sinf(ph) * gain;
        /* 24-bit signed in bits[23:0] of 32-bit I2S word (nRF52840 PS 6.13.4.2) */
        int32_t q = (int32_t)(s * 8388607.0f);
        stereo_lr_out[i * 2U + 0U] = q;
        stereo_lr_out[i * 2U + 1U] = q;
        ph += inc;
        if (ph >= SMOKE_TWO_PI) {
            ph -= SMOKE_TWO_PI;
        }
    }
    s_phase = ph;
}

int main(void) {
    /* Enable BQ24232 charging (/CE LOW) immediately before drawing peripheral current */
    hal_charger_init();
    hal_leds_init();
    hal_leds_set(SP1_LED_TRACK_1, 120U); /* Breadcrumb 1: LEDs/BSP alive */
    hal_saadc_init();
    hal_nvs_init();

    uint32_t boot_count = 0U;
    size_t out_len = 0U;
    (void)hal_nvs_read(SMOKE_NVS_KEY_BOOTCOUNT, &boot_count, sizeof(boot_count), &out_len);
    boot_count++;
    (void)hal_nvs_write(SMOKE_NVS_KEY_BOOTCOUNT, &boot_count, sizeof(boot_count));
    hal_leds_set(SP1_LED_TRACK_2, 120U); /* Breadcrumb 2: NVS OK */

    (void)hal_emmc_init();
    hal_leds_set(SP1_LED_TRACK_3, 120U); /* Breadcrumb 3: eMMC init returned */
    (void)hal_audio_init(smoke_audio_cb, NULL);
    hal_audio_set_volume(70U);
    hal_audio_start();
    hal_leds_set(SP1_LED_TRACK_4, 120U); /* Breadcrumb 4: Audio init+start returned */

    hal_usbd_midi1_init(HAL_USBD_UNIT_B);
    hal_trs_midi_init();
    midi_router_init();

    uint32_t fn_hold_start = 0U;
    bool fn_was_held = false;
    uint32_t dfu_hold_start = 0U;
    bool dfu_was_held = false;
    uint32_t last_tick = bsp_millis();
    uint32_t step = 0U;

    for (;;) {
        bsp_wdt_feed();
        (void)hal_audio_service();
        midi_router_poll();

        uint32_t now = bsp_millis();
        if ((uint32_t)(now - last_tick) >= 16U) {
            last_tick = now;
            step++;

            hal_saadc_sample_t sa;
            if (hal_saadc_scan(&sa)) {
                /* F1 sweeps 110 Hz .. 880 Hz; F4 controls tone amplitude (silent below 5%) */
                s_tone_freq_hz = 110.0f + sa.fader_norm[0] * 770.0f;
                s_tone_gain    = (sa.fader_norm[3] < 0.05f) ? 0.0f : (sa.fader_norm[3] * 0.25f);

                /* Mirror faders onto Track LEDs 1..4 */
                uint8_t leds[SP1_LED_COUNT] = {0};
                for (uint32_t i = 0; i < 4U; i++) {
                    leds[i] = (uint8_t)(sa.fader_norm[i] * 255.0f);
                }
                /* Breathing Play LED 1 + USB configured indicator on Play LED 3 */
                leds[SP1_LED_PLAY_1] = (uint8_t)(128.0f + 127.0f * sinf((float)step * 0.08f));
                leds[SP1_LED_PLAY_3] = hal_usbd_midi1_is_configured() ? 200U : 20U;
                leds[SP1_LED_PLAY_4] = hal_emmc_is_ready() ? 120U : 0U;
                hal_leds_set_all(leds);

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
                        bsp_enter_dfu();
                    }
                } else {
                    dfu_was_held = false;
                }

                /* Hold BTN_FN for 5 seconds -> SYSTEM_OFF */
                bool fn_held = (sa.buttons_mask & SP1_BTN_FN) != 0U;
                if (fn_held) {
                    if (!fn_was_held) {
                        fn_hold_start = now;
                        fn_was_held = true;
                    } else if ((uint32_t)(now - fn_hold_start) >= 5000U) {
                        hal_audio_stop();
                        hal_leds_off();
                        bsp_system_off();
                    }
                } else {
                    fn_was_held = false;
                }
            }
        }
    }
}
