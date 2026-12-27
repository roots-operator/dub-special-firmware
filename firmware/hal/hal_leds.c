/*
 * dub+special SP-1 PWM LED HAL
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "hal_leds.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

static uint8_t s_led_levels[SP1_LED_COUNT];

#ifndef DUBSPECIAL_HOST_TEST

/* Perceptual gamma-2.2 LUT (0 -> 0, >= 1 -> >= 1, 255 -> 255) for smooth LED fades */
static const uint8_t s_gamma_lut[256] = {
      0,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,   1,
      1,   1,   1,   1,   1,   1,   1,   1,   1,   2,   2,   2,   2,   2,   2,   3,
      3,   3,   3,   3,   4,   4,   4,   4,   5,   5,   5,   5,   6,   6,   6,   7,
      7,   7,   8,   8,   8,   9,   9,   9,  10,  10,  11,  11,  12,  12,  12,  13,
     13,  14,  14,  15,  15,  16,  16,  17,  17,  18,  19,  19,  20,  20,  21,  21,
     22,  23,  23,  24,  25,  25,  26,  27,  27,  28,  29,  29,  30,  31,  32,  32,
     33,  34,  35,  35,  36,  37,  38,  39,  39,  40,  41,  42,  43,  44,  45,  46,
     46,  47,  48,  49,  50,  51,  52,  53,  54,  55,  56,  57,  58,  59,  60,  61,
     62,  63,  64,  66,  67,  68,  69,  70,  71,  72,  73,  75,  76,  77,  78,  79,
     81,  82,  83,  84,  86,  87,  88,  90,  91,  92,  94,  95,  96,  98,  99, 100,
    102, 103, 105, 106, 107, 109, 110, 112, 113, 115, 116, 118, 119, 121, 122, 124,
    126, 127, 129, 130, 132, 134, 135, 137, 138, 140, 142, 143, 145, 147, 149, 150,
    152, 154, 155, 157, 159, 161, 163, 164, 166, 168, 170, 172, 174, 175, 177, 179,
    181, 183, 185, 187, 189, 191, 193, 195, 197, 199, 201, 203, 205, 207, 209, 211,
    213, 215, 217, 219, 221, 223, 225, 227, 230, 232, 234, 236, 238, 240, 243, 245,
    247, 249, 252, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 254, 255
};

/* Ping-pong 4-channel decoder DMA buffers (bit 15 = falling polarity -> active-HIGH duty) */
static volatile uint16_t s_pwm2_seq[2][4];
static volatile uint16_t s_pwm3_seq[2][4];
static uint8_t s_pwm2_buf_idx = 0U;
static uint8_t s_pwm3_buf_idx = 0U;

static void pwm_init_group(NRF_PWM_Type *pwm,
                           uint32_t pin0, uint32_t pin1,
                           uint32_t pin2, uint32_t pin3,
                           volatile uint16_t *seq_buf) {
    /* Ensure deterministic driven-LOW GPIO latch before attaching PWM */
    bsp_gpio_cfg_output(pin0, false);
    bsp_gpio_cfg_output(pin1, false);
    bsp_gpio_cfg_output(pin2, false);
    bsp_gpio_cfg_output(pin3, false);

    pwm->ENABLE = 0UL;
    pwm->PSEL.OUT[0] = pin0;
    pwm->PSEL.OUT[1] = pin1;
    pwm->PSEL.OUT[2] = pin2;
    pwm->PSEL.OUT[3] = pin3;

    pwm->MODE = 0UL;       /* Up counter */
    pwm->PRESCALER = 3UL;  /* 16 MHz / 8 = 2 MHz -> ~7.8 kHz PWM at top=255 */
    pwm->COUNTERTOP = 255UL;
    pwm->DECODER = 2UL;    /* Individual 4-channel load */
    pwm->LOOP = 0UL;

    for (uint32_t i = 0; i < 4U; i++) {
        seq_buf[i] = (uint16_t)(0x8000U); /* Falling edge = active-HIGH 0% duty */
    }

    pwm->SEQ[0].PTR = (uint32_t)seq_buf;
    pwm->SEQ[0].CNT = 4UL;
    pwm->SEQ[0].REFRESH = 0UL;
    pwm->SEQ[0].ENDDELAY = 0UL;

    pwm->ENABLE = 1UL;
    pwm->EVENTS_SEQSTARTED[0] = 0UL;
    pwm->TASKS_SEQSTART[0] = 1UL;
}

static void pwm_update_group(NRF_PWM_Type *pwm,
                             volatile uint16_t seq_buf[2][4],
                             uint8_t *buf_idx,
                             const uint8_t vals[4]) {
    uint8_t next = (uint8_t)(*buf_idx ^ 1U);
    for (uint32_t i = 0; i < 4U; i++) {
        seq_buf[next][i] = (uint16_t)(0x8000U | (uint16_t)s_gamma_lut[vals[i]]);
    }
    __DSB();
    pwm->SEQ[0].PTR = (uint32_t)seq_buf[next];
    pwm->TASKS_SEQSTART[0] = 1UL;
    *buf_idx = next;
}

void hal_leds_init(void) {
    memset(s_led_levels, 0, sizeof(s_led_levels));
    s_pwm2_buf_idx = 0U;
    s_pwm3_buf_idx = 0U;

    /* PWM2: Track LEDs (P0.29, P0.26, P1.15, P1.14) */
    pwm_init_group(NRF_PWM2,
                   SP1_PIN_LED_TRACK_1,
                   SP1_PIN_LED_TRACK_2,
                   SP1_PIN_LED_TRACK_3,
                   SP1_PIN_LED_TRACK_4,
                   s_pwm2_seq[0]);

    /* PWM3: Play LEDs (P0.01, P1.12, P0.00, P1.13) */
    pwm_init_group(NRF_PWM3,
                   SP1_PIN_LED_PLAY_1,
                   SP1_PIN_LED_PLAY_2,
                   SP1_PIN_LED_PLAY_3,
                   SP1_PIN_LED_PLAY_4,
                   s_pwm3_seq[0]);
}

void hal_leds_set(uint8_t index, uint8_t brightness) {
    if (index >= SP1_LED_COUNT) {
        return;
    }
    s_led_levels[index] = brightness;
    if (index < 4U) {
        pwm_update_group(NRF_PWM2, s_pwm2_seq, &s_pwm2_buf_idx, &s_led_levels[0]);
    } else {
        pwm_update_group(NRF_PWM3, s_pwm3_seq, &s_pwm3_buf_idx, &s_led_levels[4]);
    }
}

void hal_leds_set_track(const uint8_t values[4]) {
    if (!values) return;
    memcpy(&s_led_levels[0], values, 4U);
    pwm_update_group(NRF_PWM2, s_pwm2_seq, &s_pwm2_buf_idx, &s_led_levels[0]);
}

void hal_leds_set_play(const uint8_t values[4]) {
    if (!values) return;
    memcpy(&s_led_levels[4], values, 4U);
    pwm_update_group(NRF_PWM3, s_pwm3_seq, &s_pwm3_buf_idx, &s_led_levels[4]);
}

void hal_leds_set_all(const uint8_t values[SP1_LED_COUNT]) {
    if (!values) return;
    memcpy(s_led_levels, values, SP1_LED_COUNT);
    pwm_update_group(NRF_PWM2, s_pwm2_seq, &s_pwm2_buf_idx, &s_led_levels[0]);
    pwm_update_group(NRF_PWM3, s_pwm3_seq, &s_pwm3_buf_idx, &s_led_levels[4]);
}

#else /* DUBSPECIAL_HOST_TEST */

void hal_leds_init(void) {
    memset(s_led_levels, 0, sizeof(s_led_levels));
}

void hal_leds_set(uint8_t index, uint8_t brightness) {
    if (index < SP1_LED_COUNT) {
        s_led_levels[index] = brightness;
    }
}

void hal_leds_set_track(const uint8_t values[4]) {
    if (values) memcpy(&s_led_levels[0], values, 4U);
}

void hal_leds_set_play(const uint8_t values[4]) {
    if (values) memcpy(&s_led_levels[4], values, 4U);
}

void hal_leds_set_all(const uint8_t values[SP1_LED_COUNT]) {
    if (values) memcpy(s_led_levels, values, SP1_LED_COUNT);
}

#endif /* DUBSPECIAL_HOST_TEST */

void hal_leds_get_all(uint8_t out[SP1_LED_COUNT]) {
    if (out) {
        memcpy(out, s_led_levels, SP1_LED_COUNT);
    }
}

void hal_leds_off(void) {
    uint8_t zeros[SP1_LED_COUNT] = {0};
    hal_leds_set_all(zeros);
}
