/*
 * dub+special SP-1 SAADC HAL
 * Scans 4 slide faders, 2 resistor-ladder button buses, VBAT, and BTN_FN.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_SAADC_H
#define HAL_SAADC_H

#include <stdbool.h>
#include <stdint.h>

/* Decoded button bitmask */
enum {
    SP1_BTN_T1       = (1U << 0),
    SP1_BTN_T2       = (1U << 1),
    SP1_BTN_T3       = (1U << 2),
    SP1_BTN_T4       = (1U << 3),
    SP1_BTN_PLAY     = (1U << 4),
    SP1_BTN_FWD      = (1U << 5),
    SP1_BTN_RWD      = (1U << 6),
    SP1_BTN_VOL_UP   = (1U << 7),
    SP1_BTN_VOL_DOWN = (1U << 8),
    SP1_BTN_FN       = (1U << 9)
};

typedef struct {
    uint16_t fader_raw[4];    /* 12-bit SAADC values (0..4095) */
    float    fader_norm[4];   /* Normalized [0.0f .. 1.0f] */
    uint16_t ladder1_raw;     /* AIN0 (P0.02): T1-T4, Play */
    uint16_t ladder2_raw;     /* AIN1 (P0.03): FWD, RWD, Vol+, Vol- */
    uint16_t vbat_raw;        /* AIN4 (P0.28) */
    uint16_t vbat_mv;         /* Calibrated battery voltage in millivolts */
    uint32_t buttons_mask;    /* Bitmask of SP1_BTN_* */
} hal_saadc_sample_t;

void hal_saadc_init(void);
void hal_saadc_calibrate(void);
bool hal_saadc_scan(hal_saadc_sample_t *out);
void hal_saadc_start_async(void);
bool hal_saadc_poll_async(hal_saadc_sample_t *out);
uint16_t hal_saadc_read_vbat_mv(void);
uint32_t hal_saadc_decode_ladders(uint16_t l1_raw, uint16_t l2_raw, bool fn_pressed);

#ifdef DUBSPECIAL_HOST_TEST
void hal_saadc_host_set_faders(const float norm[4]);
void hal_saadc_host_set_buttons(uint32_t buttons_mask);
void hal_saadc_host_set_ladders(uint16_t l1_raw, uint16_t l2_raw);
void hal_saadc_host_set_vbat_mv(uint16_t vbat_mv);
#endif

#endif /* HAL_SAADC_H */
