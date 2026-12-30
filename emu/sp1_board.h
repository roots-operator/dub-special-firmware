/*
 * SP-1 Physical Board Encoder (Binary Resistor Ladders, Faders, VBAT, HP Jack)
 * Zero libc/OS dependencies (-nostdlib & wasm32 safe).
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_EMU_SP1_BOARD_H
#define SP1_EMU_SP1_BOARD_H

#include "nrf52840_soc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Exact SP-1 button mask (matching firmware/hal/hal_saadc.h) */
#define SP1_BTN_T1       (1U << 0)
#define SP1_BTN_T2       (1U << 1)
#define SP1_BTN_T3       (1U << 2)
#define SP1_BTN_T4       (1U << 3)
#define SP1_BTN_PLAY     (1U << 4)
#define SP1_BTN_FWD      (1U << 5)
#define SP1_BTN_RWD      (1U << 6)
#define SP1_BTN_VOL_UP   (1U << 7)
#define SP1_BTN_VOL_DOWN (1U << 8)
#define SP1_BTN_FN       (1U << 9)

typedef struct {
    float    faders[4];   /* 0.0 .. 1.0 */
    uint32_t buttons;     /* SP1_BTN_* mask */
    uint16_t vbat_mv;     /* e.g. 3900 mV */
    bool     hp_plugged;
    bool     usb_vbus;
} sp1_inputs_t;

void sp1_board_init(nrf52840_t *s);
void sp1_board_apply_inputs(nrf52840_t *s, const sp1_inputs_t *in);
void sp1_board_get_leds(const nrf52840_t *s, uint8_t out_leds[8]);

#ifdef __cplusplus
}
#endif

#endif /* SP1_EMU_SP1_BOARD_H */
