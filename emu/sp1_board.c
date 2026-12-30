/*
 * SP-1 Physical Board Encoder
 * Exact binary-weighted R-2R-4R-8R-16R ladder encoding (SAADC_LADDER_FS = 4045.0f).
 *
 * SPDX-License-Identifier: MIT
 */

#include "sp1_board.h"

/* Encode 5-bit binary ladder code -> 12-bit SAADC raw count */
static uint16_t encode_ladder(uint32_t code) {
    if (code == 0U) return 0U;
    float fs = 4045.0f;
    float raw = (fs * (float)code) / (16.0f + (float)code);
    int r = (int)(raw + 0.5f);
    if (r < 0) r = 0;
    if (r > 4095) r = 4095;
    return (uint16_t)r;
}

static uint16_t clamp_fader_raw(float v) {
    if (v < 0.0f) v = 0.0f;
    if (v > 1.0f) v = 1.0f;
    return (uint16_t)(v * 4075.0f + 0.5f);
}

void sp1_board_init(nrf52840_t *s) {
    sp1_inputs_t d;
    d.faders[0] = 0.72f;
    d.faders[1] = 0.72f;
    d.faders[2] = 0.72f;
    d.faders[3] = 0.72f;
    d.buttons = 0U;
    d.vbat_mv = 3920U;
    d.hp_plugged = false;
    d.usb_vbus = true;
    sp1_board_apply_inputs(s, &d);
}

void sp1_board_apply_inputs(nrf52840_t *s, const sp1_inputs_t *in) {
    /* SAADC AIN mapping (matching bsp_sp1.h PSELP values 1..8) */
    s->ain_raw[4] = clamp_fader_raw(in->faders[0]); /* AIN3 F1 P0.05 */
    s->ain_raw[7] = clamp_fader_raw(in->faders[1]); /* AIN6 F2 P0.30 */
    s->ain_raw[3] = clamp_fader_raw(in->faders[2]); /* AIN2 F3 P0.04 */
    s->ain_raw[8] = clamp_fader_raw(in->faders[3]); /* AIN7 F4 P0.31 */

    /* Ladder 1 (AIN0 -> PSELP 1): Play=16, T4=8, T3=4, T2=2, T1=1 */
    uint32_t c1 = 0U;
    if (in->buttons & SP1_BTN_PLAY) c1 |= 16U;
    if (in->buttons & SP1_BTN_T4)   c1 |= 8U;
    if (in->buttons & SP1_BTN_T3)   c1 |= 4U;
    if (in->buttons & SP1_BTN_T2)   c1 |= 2U;
    if (in->buttons & SP1_BTN_T1)   c1 |= 1U;
    s->ain_raw[1] = encode_ladder(c1);

    /* Ladder 2 (AIN1 -> PSELP 2): Vol+=16, FWD=8, Vol-=4, RWD=2 */
    uint32_t c2 = 0U;
    if (in->buttons & SP1_BTN_VOL_UP)   c2 |= 16U;
    if (in->buttons & SP1_BTN_FWD)      c2 |= 8U;
    if (in->buttons & SP1_BTN_VOL_DOWN) c2 |= 4U;
    if (in->buttons & SP1_BTN_RWD)      c2 |= 2U;
    s->ain_raw[2] = encode_ladder(c2);

    /* VBAT (AIN4 -> PSELP 5): ~1/2 divider, gain 1/4, ref VDD/4 (0.825 V) -> ~3.3 V FS */
    uint32_t vbat_raw = ((uint32_t)in->vbat_mv * 4095U) / 6600U;
    if (vbat_raw > 4095U) vbat_raw = 4095U;
    s->ain_raw[5] = (uint16_t)vbat_raw;

    /* Dedicated FN button (P0.27 active-LOW) */
    bool fn_pressed = (in->buttons & SP1_BTN_FN) != 0U;
    nrf_set_ext_pin(s, 0U, 27U, !fn_pressed);

    /* USB VBUS & NPGOOD (P0.24 active-LOW) */
    s->usb_vbus = in->usb_vbus ? 1U : 0U;
    nrf_set_ext_pin(s, 0U, 24U, !in->usb_vbus);

    /* Headphone detect */
    s->cs42.hp_plugged = in->hp_plugged ? 1U : 0U;
}

void sp1_board_get_leds(const nrf52840_t *s, uint8_t out_leds[8]) {
    nrf_refresh_pwm_leds((nrf52840_t *)s);
    static const uint8_t led_pins[8] = { 29U, 26U, 47U, 46U, 1U, 44U, 0U, 45U };
    for (uint32_t i = 0U; i < 8U; i++) {
        uint8_t pn = led_pins[i];
        bool pwm_driven = false;
        uint8_t br = 0U;
        for (int pi = 0; pi < 4 && !pwm_driven; pi++) {
            const nrf_pwm_t *p = &s->pwm[pi];
            if (!p->enable) continue;
            for (uint32_t ch = 0U; ch < 4U; ch++) {
                uint32_t psel = p->psel_out[ch];
                if (psel == 0xFFFFFFFFU || (psel & 0x80000000U)) continue;
                if ((psel & 0x3FU) == pn) {
                    br = p->duty[ch];
                    pwm_driven = true;
                    break;
                }
            }
        }
        if (!pwm_driven) {
            uint32_t port = (pn >= 32U) ? 1U : 0U;
            uint32_t bit = 1U << (pn & 31U);
            if (s->gpio_dir[port] & bit) {
                br = (s->gpio_out[port] & bit) ? 255U : 0U;
            } else {
                br = 0U;
            }
        }
        out_leds[i] = br;
    }
}
