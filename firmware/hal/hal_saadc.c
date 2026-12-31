/*
 * dub+special SP-1 SAADC HAL
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_saadc.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

/* SAADC CH[n].CONFIG bitfields */
#define SAADC_CFG_RESP_BYPASS   (0UL << 0)
#define SAADC_CFG_RESN_BYPASS   (0UL << 4)
#define SAADC_CFG_GAIN_1_4      (2UL << 8)
#define SAADC_CFG_GAIN_1_6      (0UL << 8)
#define SAADC_CFG_REF_INTERNAL  (0UL << 12) /* 0.6 V */
#define SAADC_CFG_REF_VDD1_4    (1UL << 12) /* VDD / 4 */
#define SAADC_CFG_TACQ_10US     (2UL << 16)
#define SAADC_CFG_TACQ_20US     (3UL << 16)
#define SAADC_CFG_MODE_SE       (0UL << 20)

/* 7-channel scan sequence:
 * 0: FADER_1 (AIN3)
 * 1: FADER_2 (AIN6)
 * 2: FADER_3 (AIN2)
 * 3: FADER_4 (AIN7)
 * 4: BTN_LADDER_1 (AIN0)
 * 5: BTN_LADDER_2 (AIN1)
 * 6: VBAT (AIN4)
 */
#define SAADC_NUM_CH 7U

/* Live-calibrated binary-weighted R-2R-4R-8R-16R parallel resistor ladder decoder.
 * Live USB telemetry on SP-1 #2 hardware unit proved bare-metal T2 reads l1=441
 * (matching stock GET_LADDERS FS ≈ 4070 -> 448, within ~1.5%):
 *   FS ≈ 4070.0f  ->  code = round(16 * raw / (FS - raw))
 *   P0.02 / AIN0 (Tracks/Play): Play=16 (~2034), T4=8 (~1353), T3=4 (~815),
 *     T2=2 (~441..448), T1=1 (~238), T1+T4=9 (~1462)
 *   P0.03 / AIN1 (Vol/Rocker):  Vol+=16 (~2036), FWD=8 (~1358), Vol-=4 (~815),
 *     RWD=2 (~448), Vol++Vol-=20 (~2259)
 */
#define SAADC_LADDER_FS 4045.0f

static uint8_t decode_binary_ladder(uint16_t raw, bool even_only) {
    if (raw < 110U) {
        return 0U;
    }
    if (raw >= 3950U) {
        return 0x1FU;
    }
    float g = (16.0f * (float)raw) / (SAADC_LADDER_FS - (float)raw);
    int code;
    if (even_only) {
        /* Ladder 2 (AIN1) only wires bits 4,3,2,1 (no bit 0): round to nearest even code */
        code = ((int)(g * 0.5f + 0.5f)) * 2;
        if (code < 2) {
            code = 2;
        } else if (code > 30) {
            code = 30;
        }
    } else {
        code = (int)(g + 0.5f);
        if (code < 1) {
            code = 1;
        } else if (code > 31) {
            code = 31;
        }
        /* All 4 track buttons (code 15) is never a valid gesture; prevents Play (16) rail-droop misdecode */
        if (code == 15) {
            code = 16;
        }
    }
    float expected = (SAADC_LADDER_FS * (float)code) / (16.0f + (float)code);
    float diff = (float)raw - expected;
    if (diff < 0.0f) {
        diff = -diff;
    }
    float tol = 50.0f + 0.04f * expected;
    if (diff > tol) {
        return 0U; /* reject mid-transition glitch */
    }
    return (uint8_t)code;
}

uint32_t hal_saadc_decode_ladders(uint16_t l1_raw, uint16_t l2_raw, bool fn_pressed) {
    uint32_t mask = 0U;
    uint8_t c1 = decode_binary_ladder(l1_raw, false);
    uint8_t c2 = decode_binary_ladder(l2_raw, true);

    /* Physical left-to-right order (verified against feldd/sp1-tape-looper & SP-1 #2 bench test) */
    if (c1 & (1U << 4)) mask |= SP1_BTN_PLAY;
    if (c1 & (1U << 3)) mask |= SP1_BTN_T4;
    if (c1 & (1U << 2)) mask |= SP1_BTN_T3;
    if (c1 & (1U << 1)) mask |= SP1_BTN_T2;
    if (c1 & (1U << 0)) mask |= SP1_BTN_T1;

    if (c2 & (1U << 4)) mask |= SP1_BTN_VOL_UP;
    if (c2 & (1U << 3)) mask |= SP1_BTN_FWD;
    if (c2 & (1U << 2)) mask |= SP1_BTN_VOL_DOWN;
    if (c2 & (1U << 1)) mask |= SP1_BTN_RWD;

    if (fn_pressed) {
        mask |= SP1_BTN_FN;
    }
    return mask;
}

static uint16_t clamp_12bit(int16_t v) {
    if (v < 0) {
        return 0U;
    }
    if (v > 4095) {
        return 4095U;
    }
    return (uint16_t)v;
}

#ifndef DUBSPECIAL_HOST_TEST

static int16_t s_saadc_dma_buf[SAADC_NUM_CH];
static bool s_saadc_initialized = false;
static bool s_saadc_async_busy = false;
static uint32_t s_saadc_async_start_cyc = 0U;
static uint16_t s_vbat_mv_ema = 0U;

static void saadc_cfg_channel(uint32_t idx, uint32_t pselp, uint32_t cfg) {
    NRF_SAADC->CH[idx].PSELP = pselp;
    NRF_SAADC->CH[idx].PSELN = 0UL;
    NRF_SAADC->CH[idx].CONFIG = cfg;
    NRF_SAADC->CH[idx].LIMIT = 0x7FFF8000UL;
}

#define SAADC_ERRATA236() \
    (*((volatile uint32_t *)((uint8_t *)NRF_SAADC + 0x63CUL)) = 0x10000000UL)

static void saadc_hw_reset(void) {
    NRF_SAADC->ENABLE = 0UL;
    NRF_SAADC->OVERSAMPLE = 0UL; /* Clear bootloader's ~128x oversampling while disabled */
    SAADC_ERRATA236();
    NRF_SAADC->ENABLE = 1UL;
    s_saadc_async_busy = false;
}

void hal_saadc_init(void) {
    /* Keep P1.10 (LADDER_PWR / BTN_COM) HIGH continuously while active (off in SYSTEM_OFF)
     * so the RC ladder rail never sags between scans (verified in feldd-sp1-firmware). */
    bsp_ladder_power(true);

    NRF_SAADC->ENABLE = 0UL;
    NRF_SAADC->RESOLUTION = 2UL; /* 12-bit */
    NRF_SAADC->OVERSAMPLE = 0UL; /* Must bypass while disabled (marisko saadc.c) */
    NRF_SAADC->SAMPLERATE = 0UL; /* Task-triggered */

    const uint32_t fader_cfg =
        SAADC_CFG_RESP_BYPASS | SAADC_CFG_RESN_BYPASS |
        SAADC_CFG_GAIN_1_4 | SAADC_CFG_REF_VDD1_4 |
        SAADC_CFG_TACQ_20US | SAADC_CFG_MODE_SE;

    const uint32_t ratio_cfg =
        SAADC_CFG_RESP_BYPASS | SAADC_CFG_RESN_BYPASS |
        SAADC_CFG_GAIN_1_4 | SAADC_CFG_REF_VDD1_4 |
        SAADC_CFG_TACQ_10US | SAADC_CFG_MODE_SE;

    const uint32_t vbat_cfg =
        SAADC_CFG_RESP_BYPASS | SAADC_CFG_RESN_BYPASS |
        SAADC_CFG_GAIN_1_6 | SAADC_CFG_REF_INTERNAL |
        SAADC_CFG_TACQ_20US | SAADC_CFG_MODE_SE;

    saadc_cfg_channel(0, SP1_AIN_FADER_1,      fader_cfg);
    saadc_cfg_channel(1, SP1_AIN_FADER_2,      fader_cfg);
    saadc_cfg_channel(2, SP1_AIN_FADER_3,      fader_cfg);
    saadc_cfg_channel(3, SP1_AIN_FADER_4,      fader_cfg);
    saadc_cfg_channel(4, SP1_AIN_BTN_LADDER_1, ratio_cfg);
    saadc_cfg_channel(5, SP1_AIN_BTN_LADDER_2, ratio_cfg);
    saadc_cfg_channel(6, SP1_AIN_VBAT,         vbat_cfg);

    SAADC_ERRATA236();
    NRF_SAADC->ENABLE = 1UL;
    s_saadc_initialized = true;
    /* Deliberately skip hal_saadc_calibrate() at init: calibrating against a charging
     * BTN_COM rail shifts button plateaus (verified in feldd-sp1-firmware controls.c). */
}

void hal_saadc_calibrate(void) {
    /* Optional explicit calibration only (never called automatically at init). */
    if (!s_saadc_initialized) {
        return;
    }
    NRF_SAADC->EVENTS_CALIBRATEDONE = 0UL;
    NRF_SAADC->TASKS_CALIBRATEOFFSET = 1UL;
    for (uint32_t g = 4000UL; NRF_SAADC->EVENTS_CALIBRATEDONE == 0UL && g > 0UL; g--) {}
    NRF_SAADC->EVENTS_STOPPED = 0UL;
    NRF_SAADC->TASKS_STOP = 1UL;
    for (uint32_t g = 2000UL; NRF_SAADC->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
}

static void saadc_unpack_sample(hal_saadc_sample_t *out) {
    for (uint32_t i = 0; i < 4U; i++) {
        uint16_t raw = clamp_12bit(s_saadc_dma_buf[i]);
        out->fader_raw[i] = raw;
        if (raw <= 32U) {
            out->fader_norm[i] = 0.0f;
        } else if (raw >= 4030U) {
            out->fader_norm[i] = 1.0f;
        } else {
            out->fader_norm[i] = (float)(raw - 32U) * (1.0f / 3998.0f);
        }
    }
    out->ladder1_raw = clamp_12bit(s_saadc_dma_buf[4]);
    out->ladder2_raw = clamp_12bit(s_saadc_dma_buf[5]);
    out->vbat_raw    = clamp_12bit(s_saadc_dma_buf[6]);

    /* 0.6 V ref * 6 (gain 1/6) = 3.6 V FS; SP-1 VBAT divider = 2:1 -> 7200 mV FS */
    out->vbat_mv = (uint16_t)(((uint32_t)out->vbat_raw * 7200UL) / 4096UL);
    if (s_vbat_mv_ema == 0U) {
        s_vbat_mv_ema = out->vbat_mv;
    } else {
        s_vbat_mv_ema = (uint16_t)((s_vbat_mv_ema * 7U + out->vbat_mv + 4U) >> 3);
    }

    bool fn_pressed = !bsp_gpio_read(SP1_PIN_BTN_FN);
    out->buttons_mask = hal_saadc_decode_ladders(out->ladder1_raw, out->ladder2_raw, fn_pressed);
}

void hal_saadc_start_async(void) {
    if (!s_saadc_initialized) {
        hal_saadc_init();
    }
    if (s_saadc_async_busy) {
        return;
    }
    NRF_SAADC->RESULT.PTR = (uint32_t)s_saadc_dma_buf;
    NRF_SAADC->RESULT.MAXCNT = SAADC_NUM_CH;
    NRF_SAADC->EVENTS_STARTED = 0UL;
    NRF_SAADC->EVENTS_END = 0UL;
    NRF_SAADC->EVENTS_STOPPED = 0UL;

    NRF_SAADC->TASKS_START = 1UL;
    uint32_t g;
    for (g = 4000UL; NRF_SAADC->EVENTS_STARTED == 0UL && g > 0UL; g--) {}
    if (g == 0UL) {
        saadc_hw_reset();
        return;
    }
    NRF_SAADC->TASKS_SAMPLE = 1UL;
    s_saadc_async_start_cyc = DWT->CYCCNT;
    s_saadc_async_busy = true;
}

bool hal_saadc_poll_async(hal_saadc_sample_t *out) {
    if (!out || !s_saadc_async_busy) {
        return false;
    }
    if (NRF_SAADC->EVENTS_END == 0UL) {
        if ((uint32_t)(DWT->CYCCNT - s_saadc_async_start_cyc) >= 320000UL) {
            saadc_hw_reset();
        }
        return false;
    }
    NRF_SAADC->TASKS_STOP = 1UL;
    for (uint32_t g = 2000UL; NRF_SAADC->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
    s_saadc_async_busy = false;
    saadc_unpack_sample(out);
    return true;
}

bool hal_saadc_scan(hal_saadc_sample_t *out) {
    if (!out) {
        return false;
    }
    if (!s_saadc_initialized) {
        hal_saadc_init();
    }
    if (s_saadc_async_busy) {
        for (uint32_t g = 6000UL; NRF_SAADC->EVENTS_END == 0UL && g > 0UL; g--) {}
        NRF_SAADC->TASKS_STOP = 1UL;
        for (uint32_t g = 2000UL; NRF_SAADC->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
        s_saadc_async_busy = false;
    }

    NRF_SAADC->RESULT.PTR = (uint32_t)s_saadc_dma_buf;
    NRF_SAADC->RESULT.MAXCNT = SAADC_NUM_CH;
    NRF_SAADC->EVENTS_STARTED = 0UL;
    NRF_SAADC->EVENTS_END = 0UL;
    NRF_SAADC->EVENTS_STOPPED = 0UL;

    NRF_SAADC->TASKS_START = 1UL;
    uint32_t g;
    for (g = 4000UL; NRF_SAADC->EVENTS_STARTED == 0UL && g > 0UL; g--) {}
    if (g == 0UL) {
        saadc_hw_reset();
        return false;
    }
    NRF_SAADC->TASKS_SAMPLE = 1UL;
    for (g = 6000UL; NRF_SAADC->EVENTS_END == 0UL && g > 0UL; g--) {}
    if (g == 0UL) {
        saadc_hw_reset();
        return false;
    }

    NRF_SAADC->TASKS_STOP = 1UL;
    for (g = 2000UL; NRF_SAADC->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}

    saadc_unpack_sample(out);
    return true;
}

uint16_t hal_saadc_read_vbat_mv(void) {
    /* Return cached EMA from periodic scan (avoids extra blocking 160 us SAADC conversion) */
    if (s_vbat_mv_ema != 0U) {
        return s_vbat_mv_ema;
    }
    hal_saadc_sample_t s;
    if (!hal_saadc_scan(&s)) {
        return 0U;
    }
    return s.vbat_mv;
}

#else /* DUBSPECIAL_HOST_TEST */

static hal_saadc_sample_t s_host_sample = {
    .fader_raw = { 0, 0, 0, 0 },
    .fader_norm = { 0.0f, 0.0f, 0.0f, 0.0f },
    .ladder1_raw = 0,
    .ladder2_raw = 0,
    .vbat_raw = 2330,
    .vbat_mv = 4095,
    .buttons_mask = 0
};
static bool s_host_use_direct_mask = false;
static bool s_host_async_pending = false;

void hal_saadc_init(void) {}
void hal_saadc_calibrate(void) {}

void hal_saadc_start_async(void) {
    s_host_async_pending = true;
}

bool hal_saadc_poll_async(hal_saadc_sample_t *out) {
    if (!out || !s_host_async_pending) {
        return false;
    }
    s_host_async_pending = false;
    return hal_saadc_scan(out);
}

bool hal_saadc_scan(hal_saadc_sample_t *out) {
    if (!out) {
        return false;
    }
    bsp_ladder_power(true);
    *out = s_host_sample;
    if (!s_host_use_direct_mask) {
        bool fn_pressed = !bsp_gpio_read(SP1_PIN_BTN_FN);
        out->buttons_mask = hal_saadc_decode_ladders(out->ladder1_raw, out->ladder2_raw, fn_pressed);
    }
    bsp_ladder_power(false);
    return true;
}

uint16_t hal_saadc_read_vbat_mv(void) {
    return s_host_sample.vbat_mv;
}

void hal_saadc_host_set_faders(const float norm[4]) {
    if (!norm) {
        return;
    }
    for (uint32_t i = 0; i < 4U; i++) {
        float v = norm[i];
        if (v < 0.0f) v = 0.0f;
        if (v > 1.0f) v = 1.0f;
        s_host_sample.fader_norm[i] = v;
        s_host_sample.fader_raw[i] = (uint16_t)(v * 4095.0f + 0.5f);
    }
}

void hal_saadc_host_set_buttons(uint32_t buttons_mask) {
    s_host_use_direct_mask = true;
    s_host_sample.buttons_mask = buttons_mask;
}

void hal_saadc_host_set_ladders(uint16_t l1_raw, uint16_t l2_raw) {
    s_host_use_direct_mask = false;
    s_host_sample.ladder1_raw = clamp_12bit((int16_t)l1_raw);
    s_host_sample.ladder2_raw = clamp_12bit((int16_t)l2_raw);
}

void hal_saadc_host_set_vbat_mv(uint16_t vbat_mv) {
    s_host_sample.vbat_mv = vbat_mv;
    s_host_sample.vbat_raw = (uint16_t)(((uint32_t)vbat_mv * 4096UL) / 7200UL);
}

#endif /* DUBSPECIAL_HOST_TEST */
