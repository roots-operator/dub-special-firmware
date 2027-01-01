/*
 * dub+special SP-1 PWM LED HAL
 * PWM2 -> Track LEDs (P0.29, P0.26, P1.15, P1.14)
 * PWM3 -> Play LEDs  (P0.01, P1.12, P0.00, P1.13 — bottom-to-top PLAY_1..4;
 *                     note: SP-1-dev stemplayer_pins.h numbers PIN_LED_1..4 top-to-bottom)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_LEDS_H
#define HAL_LEDS_H

#include <stdint.h>

enum {
    SP1_LED_TRACK_1 = 0,
    SP1_LED_TRACK_2 = 1,
    SP1_LED_TRACK_3 = 2,
    SP1_LED_TRACK_4 = 3,
    SP1_LED_PLAY_1  = 4,
    SP1_LED_PLAY_2  = 5,
    SP1_LED_PLAY_3  = 6,
    SP1_LED_PLAY_4  = 7,
    SP1_LED_COUNT   = 8
};

void hal_leds_init(void);
void hal_leds_set(uint8_t index, uint8_t brightness);
void hal_leds_set_track(const uint8_t values[4]);
void hal_leds_set_play(const uint8_t values[4]);
void hal_leds_set_all(const uint8_t values[SP1_LED_COUNT]);
void hal_leds_get_all(uint8_t out[SP1_LED_COUNT]);
void hal_leds_off(void);

#endif /* HAL_LEDS_H */
