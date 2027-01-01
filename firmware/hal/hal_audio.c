/*
 * dub+special SP-1 Audio HAL (CS42L42 + TAS2505 + I2S + TWIM0)
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_audio.h"
#include "hal_diag.h"
#include "hal_nvs.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

#define CS42L42_I2C_ADDR 0x48U
#define TAS2505_I2C_ADDR 0x18U

static hal_audio_cb_t s_audio_cb = NULL;
static void *s_audio_ctx = NULL;
static volatile bool s_audio_running = false;
static uint8_t s_volume_pct = 75U;
static bool s_speaker_enabled = true;
static bool s_hp_midi_guard = false;
static bool s_hp_midi_guard_requested = false;
static bool s_bt_out_mute = false;
static bool s_hp_plugged = false;
#ifndef DUBSPECIAL_HOST_TEST
static bool s_twim0_initialized = false;
static bool s_cs42_ok = false;
static bool s_tas_ok = false;
static uint16_t s_i2c_err_count = 0U;
static uint8_t s_cs42_page = 0xFFU;
static uint8_t s_tas_page = 0xFFU;
static uint8_t s_hp_det_streak = 0U;

static void audio_publish_diag(void) {
    uint8_t flags = 0U;
    if (s_audio_running) flags |= HAL_DIAG_AUDIO_RUNNING;
    if (s_cs42_ok)       flags |= HAL_DIAG_AUDIO_CS42_OK;
    if (s_tas_ok)        flags |= HAL_DIAG_AUDIO_TAS_OK;
    if (s_hp_midi_guard) flags |= HAL_DIAG_AUDIO_HP_GUARD;
    if (s_bt_out_mute)   flags |= HAL_DIAG_AUDIO_BT_MUTE;
    if (s_hp_plugged)    flags |= HAL_DIAG_AUDIO_HP_PLUG;
    hal_diag_set_audio_status(flags, s_i2c_err_count);
}
#endif

static bool speaker_should_be_active(void) {
    return s_speaker_enabled && !s_bt_out_mute && (!s_hp_plugged || s_hp_midi_guard);
}

#ifndef DUBSPECIAL_HOST_TEST

/* Double-buffered I2S TX DMA buffers (interleaved 24-in-32 stereo frames) */
static int32_t s_i2s_tx_buf[2][HAL_AUDIO_BLOCK_FRAMES * 2U] __attribute__((aligned(4)));
static volatile uint8_t s_dma_next_buf = 1U;
static volatile uint8_t s_fill_buf = 0U;
static volatile bool s_need_fill = false;
static volatile bool s_fill_in_progress = false;
static volatile bool s_first_txptrupd = false;

static bool twim0_write(uint8_t addr7, const uint8_t *data, size_t len) {
    if (!data || len == 0U) {
        return false;
    }
    NRF_TWIM0->ADDRESS = addr7;
    NRF_TWIM0->TXD.PTR = (uint32_t)data;
    NRF_TWIM0->TXD.MAXCNT = (uint32_t)len;
    NRF_TWIM0->TXD.LIST = 0UL;
    NRF_TWIM0->SHORTS = (1UL << 9); /* LASTTX_STOP */
    NRF_TWIM0->EVENTS_STOPPED = 0UL;
    NRF_TWIM0->EVENTS_ERROR = 0UL;
    NRF_TWIM0->ERRORSRC = 0x7UL;
    NRF_TWIM0->TASKS_STARTTX = 1UL;

    uint32_t guard = 200000UL;
    while (NRF_TWIM0->EVENTS_STOPPED == 0UL && NRF_TWIM0->EVENTS_ERROR == 0UL && --guard > 0UL) {}
    if (NRF_TWIM0->EVENTS_ERROR != 0UL || guard == 0UL) {
        if (s_i2c_err_count < 0xFFFFU) {
            s_i2c_err_count++;
        }
        NRF_TWIM0->EVENTS_STOPPED = 0UL;
        NRF_TWIM0->TASKS_STOP = 1UL;
        for (uint32_t g = 50000UL; NRF_TWIM0->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
        return false;
    }
    return true;
}

static bool twim0_write_read(uint8_t addr7, uint8_t reg, uint8_t *val) {
    if (!val) {
        return false;
    }
    NRF_TWIM0->ADDRESS = addr7;
    NRF_TWIM0->TXD.PTR = (uint32_t)&reg;
    NRF_TWIM0->TXD.MAXCNT = 1UL;
    NRF_TWIM0->TXD.LIST = 0UL;
    NRF_TWIM0->RXD.PTR = (uint32_t)val;
    NRF_TWIM0->RXD.MAXCNT = 1UL;
    NRF_TWIM0->RXD.LIST = 0UL;
    NRF_TWIM0->SHORTS = (1UL << 7) | (1UL << 12); /* LASTTX_STARTRX | LASTRX_STOP */
    NRF_TWIM0->EVENTS_STOPPED = 0UL;
    NRF_TWIM0->EVENTS_ERROR = 0UL;
    NRF_TWIM0->ERRORSRC = 0x7UL;
    NRF_TWIM0->TASKS_STARTTX = 1UL;

    uint32_t guard = 200000UL;
    while (NRF_TWIM0->EVENTS_STOPPED == 0UL && NRF_TWIM0->EVENTS_ERROR == 0UL && --guard > 0UL) {}
    NRF_TWIM0->SHORTS = 0UL;
    bool ok = (NRF_TWIM0->EVENTS_ERROR == 0UL && guard > 0UL);
    if (!ok && s_i2c_err_count < 0xFFFFU) {
        s_i2c_err_count++;
    }
    return ok;
}

static bool cs42_write_reg16(uint16_t reg16, uint8_t val) {
    uint8_t page = (uint8_t)(reg16 >> 8);
    uint8_t reg  = (uint8_t)(reg16 & 0xFFU);
    if (s_cs42_page != page) {
        uint8_t pseq[2] = { 0x00U, page };
        if (!twim0_write(CS42L42_I2C_ADDR, pseq, 2U)) {
            s_cs42_page = 0xFFU;
            return false;
        }
        s_cs42_page = page;
        (void)hal_audio_service();
    }
    uint8_t rseq[2] = { reg, val };
    bool ok = twim0_write(CS42L42_I2C_ADDR, rseq, 2U);
    if (!ok) {
        s_cs42_page = 0xFFU;
    }
    return ok;
}

static bool cs42_read_reg16(uint16_t reg16, uint8_t *val) {
    uint8_t page = (uint8_t)(reg16 >> 8);
    uint8_t reg  = (uint8_t)(reg16 & 0xFFU);
    if (s_cs42_page != page) {
        uint8_t pseq[2] = { 0x00U, page };
        if (!twim0_write(CS42L42_I2C_ADDR, pseq, 2U)) {
            s_cs42_page = 0xFFU;
            return false;
        }
        s_cs42_page = page;
        (void)hal_audio_service();
    }
    bool ok = twim0_write_read(CS42L42_I2C_ADDR, reg, val);
    if (!ok) {
        s_cs42_page = 0xFFU;
    }
    return ok;
}

static bool tas2505_write_reg(uint8_t page, uint8_t reg, uint8_t val) {
    if (s_tas_page != page) {
        uint8_t pseq[2] = { 0x00U, page };
        if (!twim0_write(TAS2505_I2C_ADDR, pseq, 2U)) {
            s_tas_page = 0xFFU;
            return false;
        }
        s_tas_page = page;
        (void)hal_audio_service();
    }
    uint8_t rseq[2] = { reg, val };
    bool ok = twim0_write(TAS2505_I2C_ADDR, rseq, 2U);
    if (!ok) {
        s_tas_page = 0xFFU;
    }
    return ok;
}

static void twim0_init(void) {
    NRF_TWIM0->ENABLE = 0UL;

    /* Per nRF52840 PS 6.31.6: SCL/SDA must be configured as Input, Connect, Pullup, S0D1 */
    const uint32_t twim_pin_cnf =
        GPIO_PIN_CNF_DIR_Input |
        GPIO_PIN_CNF_INPUT_Connect |
        GPIO_PIN_CNF_PULL_Pullup |
        GPIO_PIN_CNF_DRIVE_S0D1 |
        GPIO_PIN_CNF_SENSE_Disabled;
    bsp_gpio_port(SP1_PIN_I2C_SCL)->PIN_CNF[SP1_PIN_NUM(SP1_PIN_I2C_SCL)] = twim_pin_cnf;
    bsp_gpio_port(SP1_PIN_I2C_SDA)->PIN_CNF[SP1_PIN_NUM(SP1_PIN_I2C_SDA)] = twim_pin_cnf;

    NRF_TWIM0->PSEL.SCL = SP1_PIN_I2C_SCL;
    NRF_TWIM0->PSEL.SDA = SP1_PIN_I2C_SDA;
    NRF_TWIM0->FREQUENCY = TWIM_FREQUENCY_K100; /* 100 kHz standard mode (verified in marisko) */
    NRF_TWIM0->INTENCLR = 0xFFFFFFFFUL;
    NRF_TWIM0->ENABLE = 6UL; /* TWIM enable */
    s_twim0_initialized = true;
}

static void cs42l42_init(void) {
    /* Verified stock SP-1 CS42L42 bring-up sequence (cross-validated w/ marisko codec.c):
     * PLL_DIV_FRAC2 = 0x80 + polling OSC_SW_STATUS (0x1109 == 0x02) + full ASP routing. */
    s_cs42_page = 0xFFU;
    bsp_gpio_write(SP1_PIN_CS42_RESET, false);
    bsp_delay_ms(1);
    bsp_gpio_write(SP1_PIN_CS42_RESET, true);
    bsp_delay_ms(10);

    cs42_write_reg16(0x1B74U, 0x03U); /* MISC_DET_CTL */
    bsp_delay_ms(1);

    /* PLL & MCLK setup */
    cs42_write_reg16(0x1508U, 0x10U); /* PLL_CTL3 */
    cs42_write_reg16(0x1504U, 0x80U); /* PLL_DIV_FRAC2 (critical for SCLK->MCLK switch) */
    cs42_write_reg16(0x1505U, 0x3EU); /* PLL_DIV_INT */
    cs42_write_reg16(0x150AU, 0x7DU); /* PLL_CAL_RATIO */
    cs42_write_reg16(0x1009U, 0x00U); /* MCLK_CTL */
    cs42_write_reg16(0x1201U, 0x01U); /* MCLK_SRC_SEL */
    cs42_write_reg16(0x120AU, 0x01U); /* IN_ASRC_CLK */
    cs42_write_reg16(0x120BU, 0x01U); /* OUT_ASRC_CLK */
    cs42_write_reg16(0x1501U, 0x01U); /* PLL_CTL1 */
    bsp_delay_ms(1);

    cs42_write_reg16(0x1107U, 0x01U); /* PWR_CTL7: switch internal MCLK to SCLK */
    bool pll_locked = false;
    for (int i = 0; i < 10; i++) {
        uint8_t sw = 0U;
        if (cs42_read_reg16(0x1109U, &sw) && sw == 0x02U) {
            pll_locked = true;
            break;
        }
        bsp_delay_ms(1);
    }

    /* Playback clock tree (LRCLK master) & ASP routing */
    cs42_write_reg16(0x1007U, 0x13U); /* CLOCK_CTL */
    cs42_write_reg16(0x1203U, 0x1FU); /* FSYNC_PW_LOWER */
    cs42_write_reg16(0x1205U, 0x3FU); /* FSYNC_PERIOD_LO (64 BCLKs/frame) */
    cs42_write_reg16(0x1207U, 0x34U); /* ASP_CLK_CFG */
    cs42_write_reg16(0x1208U, 0x1AU); /* ASP_FRM_CFG */
    cs42_write_reg16(0x2A02U, 0x02U); /* ASP_RX_CH1_RES */
    cs42_write_reg16(0x2A05U, 0x42U); /* ASP_RX_CH2_RES */
    cs42_write_reg16(0x2601U, 0x4CU); /* SRC sample-rate reg A (NOT volume!) */
    cs42_write_reg16(0x2609U, 0x4CU); /* SRC sample-rate reg B (NOT volume!) */
    cs42_write_reg16(0x2A01U, 0x0CU); /* ASP_RX_ENABLE */
    cs42_write_reg16(0x240EU, 0x01U); /* DAC_CTL */
    cs42_write_reg16(0x2301U, 0x00U); /* MIXER_CHA_VOL (0 dB) */
    cs42_write_reg16(0x2303U, 0x00U); /* MIXER_CHB_VOL (0 dB) */
    cs42_write_reg16(0x1101U, s_hp_midi_guard ? 0x9EU : 0x96U); /* PWR_CTL1 */
    cs42_write_reg16(0x1121U, 0x41U); /* CODEC_CTL */
    cs42_write_reg16(0x1B75U, 0x9FU); /* MIC_DET_CTL1 */
    cs42_write_reg16(0x1129U, 0x01U); /* HS_CLAMP_DIS */
    cs42_write_reg16(0x2001U, 0x0DU); /* HP_CTL: muted initially */
    bsp_delay_ms(22);

    cs42_write_reg16(0x1F06U, 0x86U); /* FINAL_HP_VOL */
    bool final_ok = cs42_write_reg16(0x1B73U, 0xC0U); /* TIPSENSE_CTL */
    s_cs42_ok = pll_locked && final_ok;
    hal_diag_log(s_cs42_ok ? "CS42 ok" : "CS42 err");
}

static void tas2505_init(void) {
    /* Verified stock SP-1 TAS2505 PLL-from-BCLK bring-up (cross-validated w/ marisko codec.c) */
    s_tas_page = 0xFFU;
    bsp_gpio_write(SP1_PIN_TAS2505_RESET, false);
    bsp_delay_ms(2);
    bsp_gpio_write(SP1_PIN_TAS2505_RESET, true);
    bsp_delay_ms(2);

    tas2505_write_reg(0x00U, 0x01U, 0x01U); /* Software reset */
    s_tas_page = 0xFFU;
    bsp_delay_ms(2);

    tas2505_write_reg(0x01U, 0x02U, 0x04U); /* LDO & level shifters */
    tas2505_write_reg(0x00U, 0x04U, 0x07U); /* Clock mux: PLL from BCLK */
    tas2505_write_reg(0x00U, 0x05U, 0x94U); /* PLL P/R */
    tas2505_write_reg(0x00U, 0x06U, 0x07U); /* PLL J */
    tas2505_write_reg(0x00U, 0x07U, 0x00U); /* PLL D MSB */
    tas2505_write_reg(0x00U, 0x08U, 0x00U); /* PLL D LSB */
    bsp_delay_ms(15);                       /* PLL settle */

    tas2505_write_reg(0x00U, 0x0BU, 0x82U); /* NDAC = 2, power up */
    tas2505_write_reg(0x00U, 0x0CU, 0x87U); /* MDAC = 7, power up */
    tas2505_write_reg(0x00U, 0x0DU, 0x00U); /* DOSR MSB */
    tas2505_write_reg(0x00U, 0x0EU, 0x80U); /* DOSR LSB = 128 */
    tas2505_write_reg(0x00U, 0x1BU, 0x20U); /* I2S 24-bit, BCLK/WCLK slave */
    tas2505_write_reg(0x00U, 0x1CU, 0x00U); /* Data offset = 0 */
    tas2505_write_reg(0x00U, 0x3CU, 0x03U); /* DAC processing block PRB_P3 */

    /* Stock Page 44 speaker-protection biquad EQ (high-pass & limiter curve) */
    static const struct { uint8_t reg, b0, b1, b2; } tas_eq[] = {
        {0x0CU, 0x7BU, 0xEBU, 0x19U}, {0x10U, 0x84U, 0x14U, 0xE7U}, {0x14U, 0x7BU, 0xEBU, 0x19U},
        {0x18U, 0x7BU, 0xDAU, 0x72U}, {0x1CU, 0x88U, 0x08U, 0x7DU}, {0x20U, 0x69U, 0x43U, 0xC5U},
        {0x24U, 0x9AU, 0xB2U, 0xD2U}, {0x28U, 0x62U, 0xEAU, 0xBFU}, {0x2CU, 0x65U, 0x4DU, 0x2EU},
        {0x30U, 0xB3U, 0xD1U, 0x7BU}, {0x34U, 0x5BU, 0xD8U, 0xC0U}, {0x38U, 0xB4U, 0x2BU, 0x3EU},
        {0x3CU, 0x48U, 0x7CU, 0x93U}, {0x40U, 0x6DU, 0x32U, 0x5FU}, {0x44U, 0x93U, 0x5CU, 0x2DU},
        {0x48U, 0x60U, 0x54U, 0x42U}, {0x4CU, 0xB1U, 0xFBU, 0x66U}, {0x50U, 0x57U, 0x7CU, 0x90U},
        {0x54U, 0x4EU, 0x04U, 0x9AU}, {0x58U, 0xC8U, 0x2FU, 0x2DU}, {0x5CU, 0x25U, 0x68U, 0x53U},
        {0x60U, 0x25U, 0x68U, 0x53U}, {0x64U, 0x25U, 0x68U, 0x53U}, {0x68U, 0xF1U, 0xD3U, 0xE7U},
        {0x6CU, 0x06U, 0xB6U, 0xE3U},
    };
    uint8_t p44[2] = { 0x00U, 44U };
    s_tas_page = 0xFFU;
    bool eq_ok = false;
    if (twim0_write(TAS2505_I2C_ADDR, p44, 2U)) {
        s_tas_page = 44U;
        eq_ok = true;
        for (size_t i = 0U; i < sizeof(tas_eq) / sizeof(tas_eq[0]); i++) {
            uint8_t b[4] = { tas_eq[i].reg, tas_eq[i].b0, tas_eq[i].b1, tas_eq[i].b2 };
            if (!twim0_write(TAS2505_I2C_ADDR, b, 4U)) {
                eq_ok = false;
                break;
            }
        }
    }
    bsp_wdt_feed();

    tas2505_write_reg(0x01U, 0x01U, 0x10U); /* Disable weak AVDD connection */
    tas2505_write_reg(0x01U, 0x0AU, 0x00U); /* Common mode control */
    tas2505_write_reg(0x01U, 0x0CU, 0x04U); /* HP routing */
    tas2505_write_reg(0x01U, 0x18U, 0x80U); /* Mixer P */
    bool final_ok = tas2505_write_reg(0x01U, 0x2EU, 0x7FU); /* Speaker volume = mute until routed */
    s_tas_ok = eq_ok && final_ok;
    hal_diag_log(s_tas_ok ? "TAS ok" : "TAS err");
}

static void i2s_hw_init(void) {
    NRF_I2S->ENABLE = 0UL;
    NRF_I2S->PSEL.MCK   = 0xFFFFFFFFUL; /* External 3.072 MHz osc feeds CS42L42 */
    NRF_I2S->PSEL.SCK   = SP1_PIN_I2S_SCK;
    NRF_I2S->PSEL.LRCK  = SP1_PIN_I2S_LRCK;
    NRF_I2S->PSEL.SDIN  = 0xFFFFFFFFUL;
    NRF_I2S->PSEL.SDOUT = SP1_PIN_I2S_SDOUT;

    /* SP-1 wiring: CS42L42 is I2S LRCLK/SCK master (nRF52840 in SLAVE mode, 24-bit I2S) */
    NRF_I2S->CONFIG.MODE     = 1UL; /* Slave */
    NRF_I2S->CONFIG.RXEN     = 0UL;
    NRF_I2S->CONFIG.TXEN     = 1UL;
    NRF_I2S->CONFIG.MCKEN    = 0UL;
    NRF_I2S->CONFIG.RATIO    = 2UL; /* 64X (required even in Slave mode to frame 24-bit words) */
    NRF_I2S->CONFIG.SWIDTH   = 2UL; /* 24-bit */
    NRF_I2S->CONFIG.ALIGN    = 0UL; /* Left-aligned inside 32-bit slot */
    NRF_I2S->CONFIG.FORMAT   = 0UL; /* I2S */
    NRF_I2S->CONFIG.CHANNELS = 0UL; /* Stereo */

    NRF_I2S->RXTXD_MAXCNT = (HAL_AUDIO_BLOCK_FRAMES * 2U);
    NRF_I2S->INTENCLR = 0xFFFFFFFFUL;
    NRF_I2S->INTENSET = (1UL << 5); /* TXPTRUPD */
    NRF_I2S->ENABLE = 1UL;

    NVIC_SetPriority(I2S_IRQn, 1U);
    NVIC_ClearPendingIRQ(I2S_IRQn);
    NVIC_EnableIRQ(I2S_IRQn);
}

void I2S_IRQHandler(void) {
    if (NRF_I2S->EVENTS_TXPTRUPD != 0UL) {
        NRF_I2S->EVENTS_TXPTRUPD = 0UL;
        if (s_first_txptrupd) {
            /* Hardware just latched buf[0] and wants next TXD_PTR = buf[1]. Neither is free yet. */
            s_first_txptrupd = false;
            NRF_I2S->TXD_PTR = (uint32_t)s_i2s_tx_buf[1];
            s_dma_next_buf = 0U;
            return;
        }
        /* Hardware just switched away from buf[s_dma_next_buf]; that buffer is now free to refill
         * while the other buffer plays for the next 2.67 ms. Queue it back as next TXD_PTR. */
        uint8_t free_buf = s_dma_next_buf;
        NRF_I2S->TXD_PTR = (uint32_t)s_i2s_tx_buf[free_buf];
        s_dma_next_buf = free_buf ^ 1U;
        if (s_audio_running) {
            if (s_need_fill || s_fill_in_progress) {
                hal_diag_inc_i2s_underrun();
            }
            s_fill_buf = free_buf;
            s_need_fill = true;
        }
    }
}

bool hal_audio_needs_fill(void) {
    return s_need_fill;
}

bool hal_audio_service(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!s_need_fill) {
        __set_PRIMASK(primask);
        return false;
    }
    uint8_t idx = s_fill_buf;
    s_need_fill = false;
    s_fill_in_progress = true;
    __set_PRIMASK(primask);

    if (s_audio_cb && s_audio_running) {
        hal_diag_pcm_begin_block();
        uint32_t t0 = DWT->CYCCNT;
        s_audio_cb(s_i2s_tx_buf[idx], HAL_AUDIO_BLOCK_FRAMES, s_audio_ctx);
        uint32_t cyc = (uint32_t)(DWT->CYCCNT - t0);
        hal_diag_record_i2s_cycles(cyc);
        hal_diag_pcm_end_block(cyc);
    } else {
        memset(s_i2s_tx_buf[idx], 0, sizeof(s_i2s_tx_buf[idx]));
    }
    s_fill_in_progress = false;
    return true;
}

bool hal_audio_init(hal_audio_cb_t cb, void *user_ctx) {
    s_audio_cb = cb;
    s_audio_ctx = user_ctx;
    s_audio_running = false;
    memset(s_i2s_tx_buf, 0, sizeof(s_i2s_tx_buf));

    /* Enable 3.072 MHz master audio oscillator */
    bsp_gpio_write(SP1_PIN_OSC_EN, true);
    bsp_delay_ms(5);

    twim0_init();
    bsp_wdt_feed();
    cs42l42_init();
    bsp_wdt_feed();
    tas2505_init();
    bsp_wdt_feed();
    s_hp_plugged = false;
    s_hp_det_streak = 0U;
    if (!s_hp_midi_guard_requested && s_cs42_ok) {
        uint8_t det = 0U;
        if (cs42_read_reg16(0x1B77U, &det)) {
            s_hp_plugged = ((det & 0x80U) != 0U);
        }
    }
    i2s_hw_init();
    {
        uint8_t init_vol = s_volume_pct;
        s_volume_pct = 0xFFU; /* Force initial register write */
        hal_audio_set_volume(init_vol);
    }
    hal_audio_set_hp_midi_guard(s_hp_midi_guard_requested);
    audio_publish_diag();
    return true;
}

void hal_audio_start(void) {
    if (s_audio_running) {
        return;
    }
    memset(s_i2s_tx_buf, 0, sizeof(s_i2s_tx_buf));
    s_dma_next_buf = 1U;
    s_fill_buf = 0U;
    s_need_fill = false;
    s_fill_in_progress = false;
    s_first_txptrupd = true;
    s_audio_running = true;
    NRF_I2S->EVENTS_TXPTRUPD = 0UL;
    NRF_I2S->TXD_PTR = (uint32_t)s_i2s_tx_buf[0];
    NRF_I2S->TASKS_START = 1UL;
    audio_publish_diag();
}

void hal_audio_stop(void) {
    s_audio_running = false;
    s_need_fill = false;
    s_fill_in_progress = false;
    if (s_twim0_initialized) {
        cs42_write_reg16(0x2001U, 0x0DU); /* Mute HP before halting clocks (pop-free) */
        tas2505_write_reg(0x01U, 0x2EU, 0x7FU); /* Mute speaker volume */
        tas2505_write_reg(0x00U, 0x3FU, 0x30U); /* Power down TAS2505 DAC */
    }
    NRF_I2S->EVENTS_STOPPED = 0UL;
    NRF_I2S->TASKS_STOP = 1UL;
    uint32_t guard = 50000UL;
    while (NRF_I2S->EVENTS_STOPPED == 0UL && --guard > 0UL) {}
    audio_publish_diag();
}

static uint8_t tas_speaker_atten(uint8_t vol_pct) {
    /* P1/R46: tight analog speaker volume curve: 0x00 = 0 dB, 0x48 = -36 dB (1%), 0x7F = mute */
    if (vol_pct == 0U) {
        return 0x7FU;
    }
    uint32_t inv = 100U - (uint32_t)vol_pct;
    return (uint8_t)((inv * 0x48U + 50U) / 100U);
}

/* Fixed 0.0 dB DAC digital gain (P0/R65 = 0x00); safe w/ Page 44 EQ since
 * dsp_master_limit() caps I2S output at 0.94f (-0.54 dBFS). */
#define TAS_DAC_FIXED_VOL_REG 0x00U

void hal_audio_set_volume(uint8_t vol_pct) {
    if (vol_pct > 100U) {
        vol_pct = 100U;
    }
    if (vol_pct == s_volume_pct) {
        return;
    }
    s_volume_pct = vol_pct;
    if (!s_twim0_initialized) {
        return;
    }

    /* CS42L42 Mixer attenuation: 0x00 = 0 dB, 0x3F = mute (-63 dB), BOTH L & R channels */
    uint8_t cs_atten = (vol_pct == 0U) ? 0x3FU : (uint8_t)(((100U - vol_pct) * 48U) / 100U);
    (void)hal_audio_service();
    cs42_write_reg16(0x2301U, cs_atten);
    (void)hal_audio_service();
    cs42_write_reg16(0x2303U, cs_atten);

    /* TAS2505 speaker analog (P1/R46) + mute (P0/R64) */
    if (speaker_should_be_active()) {
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2EU, tas_speaker_atten(vol_pct));
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x40U, (vol_pct == 0U) ? 0x0CU : 0x04U);
    }
}

static void apply_output_routing(void) {
    if (!s_twim0_initialized) {
        return;
    }
    /* Mute HP DAC when either the software TRS MIDI HP-mute hook OR BT Audio OUT is active.
     * Stock CS42L42 HP_CTL values: 0x0D = muted, 0x01 = unmuted.
     * Note: CS42L42 drives only the center headphone jack (the right MIDI/PO-sync jack is
     * separate on the SP-1 PCB per SP-1-dev). Always keep CS42L42 ASP_DAI / I2S master
     * clocks running so CYBT still receives 48 kHz stereo audio. */
    (void)hal_audio_service();
    if (s_hp_midi_guard || s_bt_out_mute) {
        cs42_write_reg16(0x2001U, 0x0DU); /* Mute HP */
        (void)hal_audio_service();
        cs42_write_reg16(0x1101U, s_hp_midi_guard ? 0x9EU : 0x96U);
    } else {
        cs42_write_reg16(0x1101U, 0x96U); /* HP_PDN=0 */
        (void)hal_audio_service();
        cs42_write_reg16(0x2001U, 0x01U); /* Unmute HP */
    }
    /* Speaker priority: pop-free power-up sequence; mute TAS2505 whenever BT Audio OUT streams or HP plugged */
    bool spk_on = speaker_should_be_active();
    if (spk_on) {
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2EU, 0x7FU); /* Keep analog muted during power-up */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x40U, 0x0CU); /* DAC muted */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x41U, TAS_DAC_FIXED_VOL_REG); /* Fixed 0.0 dB DAC gain */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x3FU, 0xB0U); /* DAC powered up */
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x30U, 0x40U); /* Class-D gain: +24 dB (safe w/ Page 44 EQ) */
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2DU, 0x02U); /* Speaker driver on */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x40U, (s_volume_pct == 0U) ? 0x0CU : 0x04U);
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2EU, tas_speaker_atten(s_volume_pct));
    } else {
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2EU, 0x7FU); /* Speaker volume mute */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x40U, 0x0CU); /* DAC mute */
        (void)hal_audio_service();
        tas2505_write_reg(0x01U, 0x2DU, 0x00U); /* Speaker driver off */
        (void)hal_audio_service();
        tas2505_write_reg(0x00U, 0x3FU, 0x30U); /* DAC power down */
    }
    audio_publish_diag();
}

void hal_audio_set_speaker_enabled(bool enable) {
    s_speaker_enabled = enable;
    apply_output_routing();
}

void hal_audio_set_hp_midi_guard(bool trs_midi_active) {
    s_hp_midi_guard_requested = trs_midi_active;
    s_hp_midi_guard = trs_midi_active;
    apply_output_routing();
}

void hal_audio_set_bt_out_mute(bool bt_active) {
    s_bt_out_mute = bt_active;
    apply_output_routing();
}

void hal_audio_poll_jack(void) {
    if (!s_twim0_initialized || !s_cs42_ok || s_hp_midi_guard) {
        return;
    }
    uint8_t det = 0U;
    if (!cs42_read_reg16(0x1B77U, &det)) {
        return;
    }
    bool raw = ((det & 0x80U) != 0U);
    if (raw == s_hp_plugged) {
        s_hp_det_streak = 0U;
        return;
    }
    if (++s_hp_det_streak >= 2U) {
        s_hp_plugged = raw;
        s_hp_det_streak = 0U;
        apply_output_routing();
        hal_diag_log(s_hp_plugged ? "HP plugged" : "HP unplug");
    }
}

bool hal_audio_i2c_write(uint8_t addr7, const uint8_t *buf, size_t len) {
    return twim0_write(addr7, buf, len);
}

bool hal_audio_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val) {
    return twim0_write_read(addr7, reg, val);
}

#else /* DUBSPECIAL_HOST_TEST */

bool hal_audio_init(hal_audio_cb_t cb, void *user_ctx) {
    s_audio_cb = cb;
    s_audio_ctx = user_ctx;
    s_audio_running = false;
    return true;
}

void hal_audio_start(void) {
    s_audio_running = true;
}

void hal_audio_stop(void) {
    s_audio_running = false;
}

bool hal_audio_needs_fill(void) {
    return false;
}

bool hal_audio_service(void) {
    return false;
}

void hal_audio_set_volume(uint8_t vol_pct) {
    s_volume_pct = (vol_pct > 100U) ? 100U : vol_pct;
}

void hal_audio_set_speaker_enabled(bool enable) {
    s_speaker_enabled = enable;
}

void hal_audio_set_hp_midi_guard(bool trs_midi_active) {
    s_hp_midi_guard_requested = trs_midi_active;
    s_hp_midi_guard = trs_midi_active;
}

void hal_audio_set_bt_out_mute(bool bt_active) {
    s_bt_out_mute = bt_active;
}

void hal_audio_poll_jack(void) {
}

bool hal_audio_i2c_write(uint8_t addr7, const uint8_t *buf, size_t len) {
    (void)addr7; (void)buf; (void)len;
    return true;
}

bool hal_audio_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val) {
    (void)addr7; (void)reg;
    if (val) *val = 0U;
    return true;
}

void hal_audio_host_pump(int32_t *stereo_lr_out, size_t frames) {
    if (!stereo_lr_out || frames == 0U) return;
    if (s_audio_cb && s_audio_running) {
        s_audio_cb(stereo_lr_out, frames, s_audio_ctx);
    } else {
        memset(stereo_lr_out, 0, frames * 2U * sizeof(int32_t));
    }
}

bool hal_audio_host_is_running(void) {
    return s_audio_running;
}

bool hal_audio_host_speaker_enabled(void) {
    return s_speaker_enabled;
}

void hal_audio_host_set_hp_plugged(bool plugged) {
    s_hp_plugged = plugged;
}

bool hal_audio_host_speaker_active(void) {
    return speaker_should_be_active();
}

#endif /* DUBSPECIAL_HOST_TEST */

uint8_t hal_audio_get_volume(void) {
    return s_volume_pct;
}

float hal_audio_get_volume_gain(void) {
    if (s_volume_pct == 0U) {
        return 0.0f;
    }
    return ((float)s_volume_pct * (float)s_volume_pct) / 10000.0f;
}

uint8_t hal_audio_restore_volume_nvs(uint8_t default_pct) {
    uint8_t def = (default_pct > 100U) ? 100U : default_pct;
    uint8_t stored = def;
    size_t out_len = 0U;
    if (!hal_nvs_read(HAL_AUDIO_NVS_KEY_VOLUME, &stored, sizeof(stored), &out_len) ||
        out_len != sizeof(stored) || stored > 100U) {
        stored = def;
    }
    hal_audio_set_volume(stored);
    return stored;
}

bool hal_audio_save_volume_nvs(void) {
    uint8_t v = s_volume_pct;
    return hal_nvs_write(HAL_AUDIO_NVS_KEY_VOLUME, &v, sizeof(v));
}

bool hal_audio_is_hp_midi_guarded(void) {
    return s_hp_midi_guard;
}

bool hal_audio_is_bt_out_muted(void) {
    return s_bt_out_mute;
}

bool hal_audio_is_hp_plugged(void) {
    return s_hp_plugged;
}
