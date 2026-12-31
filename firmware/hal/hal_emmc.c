/*
 * dub+special SP-1 1-bit eMMC HAL
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_emmc.h"
#include "hal_audio.h"
#include "hal_diag.h"
#include "../bsp/bsp_sp1.h"
#include "../dsp/soft_clip.h"

#include <string.h>

static hal_emmc_info_t s_emmc_info = {
    .ready = false,
    .high_capacity = true,
    .rca = 1U,
    .total_blocks_512 = 0U
};

static bool s_strict_read_crc = false;

void hal_emmc_set_strict_read_crc(bool enable) {
    s_strict_read_crc = enable;
}

#ifndef DUBSPECIAL_HOST_TEST

/* CRC-7 (x^7 + x^3 + 1) for eMMC 48-bit commands */
static uint8_t emmc_crc7(const uint8_t *data, size_t len) {
    uint8_t crc = 0U;
    for (size_t i = 0; i < len; i++) {
        uint8_t d = data[i];
        for (int b = 0; b < 8; b++) {
            crc <<= 1;
            if (((d & 0x80U) ^ (crc & 0x80U)) != 0U) {
                crc ^= 0x09U;
            }
            d <<= 1;
        }
    }
    return (uint8_t)((crc << 1) | 1U);
}

static bool s_fast_cmd_clk = false;
static uint32_t s_spim3_freq = SPIM_FREQUENCY_M16;
static uint32_t s_spim3_wr_freq = SPIM_FREQUENCY_M16;
static bool s_stream_active = false;
static uint32_t s_stream_next_lba = 0U;

#define EMMC_CLK_BIT  (1UL << 6)
#define EMMC_DAT0_BIT (1UL << 7)
#define EMMC_CMD_BIT  (1UL << 8)

static inline void emmc_cfg_clk_high_drive(bool high) {
    if (high) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
    } else {
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
    }
    NRF_P0->PIN_CNF[6] =
        GPIO_PIN_CNF_DIR_Output |
        GPIO_PIN_CNF_INPUT_Disconn |
        GPIO_PIN_CNF_PULL_Disabled |
        GPIO_PIN_CNF_DRIVE_H0H1 |
        GPIO_PIN_CNF_SENSE_Disabled;
}

static inline void emmc_cfg_dat0_high_drive(bool high) {
    if (high) {
        NRF_P0->OUTSET = EMMC_DAT0_BIT;
    } else {
        NRF_P0->OUTCLR = EMMC_DAT0_BIT;
    }
    NRF_P0->PIN_CNF[7] =
        GPIO_PIN_CNF_DIR_Output |
        GPIO_PIN_CNF_INPUT_Disconn |
        GPIO_PIN_CNF_PULL_Disabled |
        GPIO_PIN_CNF_DRIVE_H0H1 |
        GPIO_PIN_CNF_SENSE_Disabled;
}

static inline void clk_pulse_slow(void) {
    bsp_gpio_write(SP1_PIN_EMMC_CLK, true);
    bsp_delay_us(1);
    bsp_gpio_write(SP1_PIN_EMMC_CLK, false);
    bsp_delay_us(1);
}

static inline void clk_pulse_fast(void) {
    NRF_P0->OUTSET = EMMC_CLK_BIT;
    __NOP(); __NOP(); __NOP(); __NOP();
    NRF_P0->OUTCLR = EMMC_CLK_BIT;
    __NOP(); __NOP(); __NOP(); __NOP();
}

static inline void clk_pulse_cmd(void) {
    if (s_fast_cmd_clk) {
        clk_pulse_fast();
    } else {
        clk_pulse_slow();
    }
}

static void cmd_set_dir(bool output) {
    if (output) {
        NRF_P0->OUTSET = EMMC_CMD_BIT;
        NRF_P0->PIN_CNF[8] =
            GPIO_PIN_CNF_DIR_Output |
            GPIO_PIN_CNF_INPUT_Disconn |
            GPIO_PIN_CNF_PULL_Disabled |
            GPIO_PIN_CNF_DRIVE_H0H1 |
            GPIO_PIN_CNF_SENSE_Disabled;
    } else {
        bsp_gpio_cfg_input(SP1_PIN_EMMC_CMD, GPIO_PIN_CNF_PULL_Pullup);
    }
}

static void send_cmd(uint8_t cmd, uint32_t arg) {
    uint8_t pkt[6];
    pkt[0] = (uint8_t)(0x40U | (cmd & 0x3FU));
    pkt[1] = (uint8_t)(arg >> 24);
    pkt[2] = (uint8_t)(arg >> 16);
    pkt[3] = (uint8_t)(arg >> 8);
    pkt[4] = (uint8_t)(arg & 0xFFU);
    pkt[5] = emmc_crc7(pkt, 5U);

    /* Pre-command idle gap with CMD released (clears previous response tail + JEDEC Nrc >= 8) */
    cmd_set_dir(false);
    for (int i = 0; i < (s_fast_cmd_clk ? 12 : 24); i++) {
        clk_pulse_cmd();
    }

    cmd_set_dir(true);
    if (s_fast_cmd_clk) {
        for (uint32_t i = 0; i < 6U; i++) {
            uint8_t b = pkt[i];
            for (int bit = 7; bit >= 0; bit--) {
                if ((b & 0x80U) != 0U) {
                    NRF_P0->OUTSET = EMMC_CMD_BIT;
                } else {
                    NRF_P0->OUTCLR = EMMC_CMD_BIT;
                }
                b <<= 1;
                NRF_P0->OUTSET = EMMC_CLK_BIT;
                __NOP(); __NOP(); __NOP(); __NOP();
                NRF_P0->OUTCLR = EMMC_CLK_BIT;
                __NOP(); __NOP(); __NOP(); __NOP();
            }
        }
    } else {
        for (uint32_t i = 0; i < 6U; i++) {
            uint8_t b = pkt[i];
            for (int bit = 7; bit >= 0; bit--) {
                bsp_gpio_write(SP1_PIN_EMMC_CMD, ((b >> bit) & 1U) != 0U);
                clk_pulse_slow();
            }
        }
    }
    cmd_set_dir(false);
}

static bool recv_resp(uint8_t *out, size_t bits) {
    cmd_set_dir(false);
    /* Wait up to 64 clock cycles for start bit (0) */
    bool found = false;
    for (uint32_t t = 0; t < 128U; t++) {
        bool bit;
        if (s_fast_cmd_clk) {
            NRF_P0->OUTSET = EMMC_CLK_BIT;
            __NOP(); __NOP(); __NOP(); __NOP();
            bit = (NRF_P0->IN & EMMC_CMD_BIT) != 0UL;
            NRF_P0->OUTCLR = EMMC_CLK_BIT;
            __NOP(); __NOP(); __NOP(); __NOP();
        } else {
            bsp_gpio_write(SP1_PIN_EMMC_CLK, true);
            bsp_delay_us(1);
            bit = bsp_gpio_read(SP1_PIN_EMMC_CMD);
            bsp_gpio_write(SP1_PIN_EMMC_CLK, false);
            bsp_delay_us(1);
        }
        if (!bit) {
            found = true;
            break;
        }
    }
    if (!found) {
        return false;
    }

    size_t nbytes = (bits + 7U) / 8U;
    memset(out, 0, nbytes);
    /* Start bit already read as 0 at bit position 0 */
    for (size_t i = 1U; i < bits; i++) {
        bool bit;
        if (s_fast_cmd_clk) {
            NRF_P0->OUTSET = EMMC_CLK_BIT;
            __NOP(); __NOP(); __NOP(); __NOP();
            bit = (NRF_P0->IN & EMMC_CMD_BIT) != 0UL;
            NRF_P0->OUTCLR = EMMC_CLK_BIT;
            __NOP(); __NOP(); __NOP(); __NOP();
        } else {
            bsp_gpio_write(SP1_PIN_EMMC_CLK, true);
            bsp_delay_us(1);
            bit = bsp_gpio_read(SP1_PIN_EMMC_CMD);
            bsp_gpio_write(SP1_PIN_EMMC_CLK, false);
            bsp_delay_us(1);
        }
        if (bit) {
            out[i >> 3] |= (uint8_t)(1U << (7U - (i & 7U)));
        }
    }
    /* Leave CMD as pulled-up input with NO post-response trailer clocks:
     * CMD17 data start bit can arrive on DAT0 within ~2 clocks of response end! */
    return true;
}

static bool cmd_r1(uint8_t cmd, uint32_t arg, uint32_t *r1_out) {
    uint8_t resp[6];
    send_cmd(cmd, arg);
    if (!recv_resp(resp, 48U)) {
        return false;
    }
    if (r1_out) {
        *r1_out = ((uint32_t)resp[1] << 24) |
                  ((uint32_t)resp[2] << 16) |
                  ((uint32_t)resp[3] << 8)  |
                  ((uint32_t)resp[4]);
    }
    return true;
}

/* SPIM3 high-speed DAT0 ping-pong capture buffers: 512 B payload + 2 B CRC16 (4-B aligned) */
#define DAT0_RAW_CAP_BYTES (512U + 2U)
static uint8_t s_dat0_raw[2][516] __attribute__((aligned(4)));
static uint8_t s_dummy_tx = 0xFFU;

/* Fast 256-entry CRC-16/XMODEM (poly 0x1021, init 0x0000) lookup table */
static const uint16_t s_emmc_crc16_tab[256] = {
    0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
    0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU,
    0x1231U, 0x0210U, 0x3273U, 0x2252U, 0x52B5U, 0x4294U, 0x72F7U, 0x62D6U,
    0x9339U, 0x8318U, 0xB37BU, 0xA35AU, 0xD3BDU, 0xC39CU, 0xF3FFU, 0xE3DEU,
    0x2462U, 0x3443U, 0x0420U, 0x1401U, 0x64E6U, 0x74C7U, 0x44A4U, 0x5485U,
    0xA56AU, 0xB54BU, 0x8528U, 0x9509U, 0xE5EEU, 0xF5CFU, 0xC5ACU, 0xD58DU,
    0x3653U, 0x2672U, 0x1611U, 0x0630U, 0x76D7U, 0x66F6U, 0x5695U, 0x46B4U,
    0xB75BU, 0xA77AU, 0x9719U, 0x8738U, 0xF7DFU, 0xE7FEU, 0xD79DU, 0xC7BCU,
    0x48C4U, 0x58E5U, 0x6886U, 0x78A7U, 0x0840U, 0x1861U, 0x2802U, 0x3823U,
    0xC9CCU, 0xD9EDU, 0xE98EU, 0xF9AFU, 0x8948U, 0x9969U, 0xA90AU, 0xB92BU,
    0x5AF5U, 0x4AD4U, 0x7AB7U, 0x6A96U, 0x1A71U, 0x0A50U, 0x3A33U, 0x2A12U,
    0xDBFDU, 0xCBDCU, 0xFBBFU, 0xEB9EU, 0x9B79U, 0x8B58U, 0xBB3BU, 0xAB1AU,
    0x6CA6U, 0x7C87U, 0x4CE4U, 0x5CC5U, 0x2C22U, 0x3C03U, 0x0C60U, 0x1C41U,
    0xEDAEU, 0xFD8FU, 0xCDECU, 0xDDCDU, 0xAD2AU, 0xBD0BU, 0x8D68U, 0x9D49U,
    0x7E97U, 0x6EB6U, 0x5ED5U, 0x4EF4U, 0x3E13U, 0x2E32U, 0x1E51U, 0x0E70U,
    0xFF9FU, 0xEFBEU, 0xDFDDU, 0xCFFCU, 0xBF1BU, 0xAF3AU, 0x9F59U, 0x8F78U,
    0x9188U, 0x81A9U, 0xB1CAU, 0xA1EBU, 0xD10CU, 0xC12DU, 0xF14EU, 0xE16FU,
    0x1080U, 0x00A1U, 0x30C2U, 0x20E3U, 0x5004U, 0x4025U, 0x7046U, 0x6067U,
    0x83B9U, 0x9398U, 0xA3FBU, 0xB3DAU, 0xC33DU, 0xD31CU, 0xE37FU, 0xF35EU,
    0x02B1U, 0x1290U, 0x22F3U, 0x32D2U, 0x4235U, 0x5214U, 0x6277U, 0x7256U,
    0xB5EAU, 0xA5CBU, 0x95A8U, 0x8589U, 0xF56EU, 0xE54FU, 0xD52CU, 0xC50DU,
    0x34E2U, 0x24C3U, 0x14A0U, 0x0481U, 0x7466U, 0x6447U, 0x5424U, 0x4405U,
    0xA7DBU, 0xB7FAU, 0x8799U, 0x97B8U, 0xE75FU, 0xF77EU, 0xC71DU, 0xD73CU,
    0x26D3U, 0x36F2U, 0x0691U, 0x16B0U, 0x6657U, 0x7676U, 0x4615U, 0x5634U,
    0xD94CU, 0xC96DU, 0xF90EU, 0xE92FU, 0x99C8U, 0x89E9U, 0xB98AU, 0xA9ABU,
    0x5844U, 0x4865U, 0x7806U, 0x6827U, 0x18C0U, 0x08E1U, 0x3882U, 0x28A3U,
    0xCB7DU, 0xDB5CU, 0xEB3FU, 0xFB1EU, 0x8BF9U, 0x9BD8U, 0xABBBU, 0xBB9AU,
    0x4A75U, 0x5A54U, 0x6A37U, 0x7A16U, 0x0AF1U, 0x1AD0U, 0x2AB3U, 0x3A92U,
    0xFD2EU, 0xED0FU, 0xDD6CU, 0xCD4DU, 0xBDAAU, 0xAD8BU, 0x9DE8U, 0x8DC9U,
    0x7C26U, 0x6C07U, 0x5C64U, 0x4C45U, 0x3CA2U, 0x2C83U, 0x1CE0U, 0x0CC1U,
    0xEF1FU, 0xFF3EU, 0xCF5DU, 0xDF7CU, 0xAF9BU, 0xBFBAU, 0x8FD9U, 0x9FF8U,
    0x6E17U, 0x7E36U, 0x4E55U, 0x5E74U, 0x2E93U, 0x3EB2U, 0x0ED1U, 0x1EF0U
};

static uint16_t emmc_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0U;
    size_t i = 0U;
    while (i + 4U <= len) {
        crc = (uint16_t)((crc << 8) ^ s_emmc_crc16_tab[((crc >> 8) ^ data[i + 0U]) & 0xFFU]);
        crc = (uint16_t)((crc << 8) ^ s_emmc_crc16_tab[((crc >> 8) ^ data[i + 1U]) & 0xFFU]);
        crc = (uint16_t)((crc << 8) ^ s_emmc_crc16_tab[((crc >> 8) ^ data[i + 2U]) & 0xFFU]);
        crc = (uint16_t)((crc << 8) ^ s_emmc_crc16_tab[((crc >> 8) ^ data[i + 3U]) & 0xFFU]);
        i += 4U;
    }
    while (i < len) {
        crc = (uint16_t)((crc << 8) ^ s_emmc_crc16_tab[((crc >> 8) ^ data[i]) & 0xFFU]);
        i++;
    }
    return crc;
}

#define SPIM3_INTEN_END_MSK (1UL << 6)

typedef enum {
    EMMC_AS_IDLE = 0,
    EMMC_AS_WAIT_START,
    EMMC_AS_DMA,
    EMMC_AS_DONE,
    EMMC_AS_FAIL
} emmc_async_state_t;

static volatile emmc_async_state_t s_async_state = EMMC_AS_IDLE;
static uint8_t * volatile s_async_dst = NULL;
static volatile uint8_t s_async_blk_idx = 0U;
static volatile uint8_t s_async_blk_count = HAL_EMMC_BLOCKS_PER_8K;
static volatile uint16_t s_async_blk0_crc = 0U;
static volatile uint32_t s_async_block_start_cyc = 0U;
static volatile uint32_t s_async_nac_clocks = 0U;

/* Zero-IRQ polled non-blocking CMD18 state (safe alongside I2S DSP; never enables SPIM3_IRQn) */
static emmc_async_state_t s_poll_state = EMMC_AS_IDLE;
static uint8_t *s_poll_dst = NULL;
static uint8_t s_poll_blk_idx = 0U;
static uint8_t s_poll_blk_count = 0U;
static uint32_t s_poll_start_cyc = 0U;
static uint32_t s_poll_nac_clocks = 0U;

static inline void emmc_copy_512_words(uint8_t *dst, const uint8_t *src) {
    uint32_t *d = (uint32_t *)dst;
    const uint32_t *s = (const uint32_t *)src;
    for (uint32_t i = 0U; i < 128U; i += 4U) {
        d[i + 0U] = s[i + 0U];
        d[i + 1U] = s[i + 1U];
        d[i + 2U] = s[i + 2U];
        d[i + 3U] = s[i + 3U];
    }
}

static bool poll_dat0_start_bit_burst(uint32_t max_clocks) {
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
    for (uint32_t c = 0U; c < max_clocks; c++) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
        __NOP();
        __NOP();
        __NOP();
        bool dat0 = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
        if (!dat0) {
            return true;
        }
    }
    return false;
}

static void spim3_start_dat0_irq(uint8_t *dst, size_t len) {
    NRF_SPIM3->ENABLE = 0UL;
    NRF_SPIM3->PSEL.SCK   = SP1_PIN_EMMC_CLK;
    NRF_SPIM3->PSEL.MOSI  = 0xFFFFFFFFUL;
    NRF_SPIM3->PSEL.MISO  = SP1_PIN_EMMC_DAT0;
    NRF_SPIM3->PSEL.CSN   = 0xFFFFFFFFUL;
    NRF_SPIM3->FREQUENCY  = s_spim3_freq;
    NRF_SPIM3->CONFIG     = 0UL; /* Mode 0, MSB first */
    NRF_SPIM3->ORC        = 0xFFUL;

    NRF_SPIM3->TXD.PTR    = (uint32_t)&s_dummy_tx;
    NRF_SPIM3->TXD.MAXCNT = 0UL;
    NRF_SPIM3->RXD.PTR    = (uint32_t)dst;
    NRF_SPIM3->RXD.MAXCNT = (uint32_t)len;
    NRF_SPIM3->EVENTS_END = 0UL;
    NRF_SPIM3->EVENTS_STOPPED = 0UL;
    NRF_SPIM3->INTENCLR   = 0xFFFFFFFFUL;
    NRF_SPIM3->INTENSET   = SPIM3_INTEN_END_MSK;
    s_async_block_start_cyc = DWT->CYCCNT;
    NRF_SPIM3->ENABLE     = 7UL; /* SPIM enable */
    NRF_SPIM3->TASKS_START = 1UL;
    NVIC_EnableIRQ(SPIM3_IRQn);
}

void SPIM3_IRQHandler(void) {
    if (NRF_SPIM3->EVENTS_END == 0UL) {
        return;
    }
    NRF_SPIM3->EVENTS_END = 0UL;
    (void)NRF_SPIM3->EVENTS_END; /* Cortex-M4F write-buffer flush */
    NRF_SPIM3->INTENCLR = SPIM3_INTEN_END_MSK;
    NRF_SPIM3->ENABLE = 0UL;
    emmc_cfg_clk_high_drive(false);

    if (s_async_state != EMMC_AS_DMA) {
        return;
    }

    uint8_t idx = s_async_blk_idx;
    emmc_copy_512_words(s_async_dst + ((uint32_t)idx * HAL_EMMC_PHYS_BLOCK_SIZE), s_dat0_raw[0]);
    if (idx == 0U) {
        s_async_blk0_crc = (uint16_t)(((uint16_t)s_dat0_raw[0][512] << 8) | (uint16_t)s_dat0_raw[0][513]);
    }
    idx++;
    s_async_blk_idx = idx;

    if (idx >= s_async_blk_count) {
        __DSB();
        s_async_state = EMMC_AS_DONE;
        return;
    }

    /* Fast path: next 512 B block starts immediately (~<=64 clocks / ~10 us). */
    if (poll_dat0_start_bit_burst(64U)) {
        s_async_nac_clocks = 0U;
        spim3_start_dat0_irq(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
        return;
    }

    /* Slow path: NAND page-read NAC gap exceeds burst limit; poll from main(). */
    s_async_nac_clocks = 64U;
    __DSB();
    s_async_state = EMMC_AS_WAIT_START;
}

void hal_emmc_poll_read_abort(void) {
    if (s_poll_state == EMMC_AS_IDLE) {
        return;
    }
    if (s_poll_state == EMMC_AS_DMA) {
        const uint32_t start = DWT->CYCCNT;
        const uint32_t timeout_cyc = 640000UL;
        bool ended = false;
        while ((uint32_t)(DWT->CYCCNT - start) < timeout_cyc) {
            if (NRF_SPIM3->EVENTS_END != 0UL) {
                ended = true;
                break;
            }
        }
        if (!ended) {
            NRF_SPIM3->TASKS_STOP = 1UL;
            for (uint32_t g = 50000UL; NRF_SPIM3->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
        }
        NRF_SPIM3->ENABLE = 0UL;
        emmc_cfg_clk_high_drive(false);
    }
    NRF_SPIM3->INTENCLR = 0xFFFFFFFFUL;
    NRF_SPIM3->EVENTS_END = 0UL;
    (void)NRF_SPIM3->EVENTS_END;
    s_poll_state = EMMC_AS_IDLE;
    s_poll_dst = NULL;
}

void hal_emmc_async_abort(void) {
    hal_emmc_poll_read_abort();
    NVIC_DisableIRQ(SPIM3_IRQn);
    NRF_SPIM3->INTENCLR = 0xFFFFFFFFUL;
    if (s_async_state == EMMC_AS_DMA) {
        const uint32_t start = DWT->CYCCNT;
        const uint32_t timeout_cyc = 640000UL;
        bool ended = false;
        while ((uint32_t)(DWT->CYCCNT - start) < timeout_cyc) {
            if (NRF_SPIM3->EVENTS_END != 0UL) {
                ended = true;
                break;
            }
        }
        if (!ended) {
            NRF_SPIM3->TASKS_STOP = 1UL;
            for (uint32_t g = 50000UL; NRF_SPIM3->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
        }
        NRF_SPIM3->ENABLE = 0UL;
        emmc_cfg_clk_high_drive(false);
    }
    NRF_SPIM3->EVENTS_END = 0UL;
    (void)NRF_SPIM3->EVENTS_END;
    NVIC_ClearPendingIRQ(SPIM3_IRQn);
    s_async_state = EMMC_AS_IDLE;
}

static uint32_t spim3_start_dat0(uint8_t *dst, size_t len) {
    NRF_SPIM3->ENABLE = 0UL;
    NRF_SPIM3->PSEL.SCK  = SP1_PIN_EMMC_CLK;
    NRF_SPIM3->PSEL.MOSI = 0xFFFFFFFFUL;
    NRF_SPIM3->PSEL.MISO = SP1_PIN_EMMC_DAT0;
    NRF_SPIM3->PSEL.CSN  = 0xFFFFFFFFUL;
    NRF_SPIM3->FREQUENCY = s_spim3_freq;
    NRF_SPIM3->CONFIG    = 0UL; /* Mode 0, MSB first */
    NRF_SPIM3->ORC       = 0xFFUL;

    NRF_SPIM3->TXD.PTR    = (uint32_t)&s_dummy_tx;
    NRF_SPIM3->TXD.MAXCNT = 0UL;
    NRF_SPIM3->RXD.PTR    = (uint32_t)dst;
    NRF_SPIM3->RXD.MAXCNT = (uint32_t)len;
    NRF_SPIM3->EVENTS_END = 0UL;
    NRF_SPIM3->EVENTS_STOPPED = 0UL;
    NRF_SPIM3->INTENCLR   = 0xFFFFFFFFUL;
    NRF_SPIM3->ENABLE     = 7UL; /* SPIM enable */
    NRF_SPIM3->TASKS_START = 1UL;
    return DWT->CYCCNT;
}

static bool spim3_finish_dat0(uint32_t start_cyc) {
    /* Bounded ~10 ms timeout (nominal 514 B @ 32 MHz is ~128 us, @ 16 MHz is ~257 us).
     * Always check EVENTS_END BEFORE timeout because hal_audio_service() can run ~0.5-1.5 ms. */
    const uint32_t timeout_cyc = 640000UL;
    bool ok = false;
    for (;;) {
        if (NRF_SPIM3->EVENTS_END != 0UL) {
            ok = true;
            break;
        }
        (void)hal_audio_service();
        if (NRF_SPIM3->EVENTS_END != 0UL) {
            ok = true;
            break;
        }
        if ((uint32_t)(DWT->CYCCNT - start_cyc) >= timeout_cyc) {
            NRF_SPIM3->TASKS_STOP = 1UL;
            for (uint32_t g = 50000UL; NRF_SPIM3->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
            break;
        }
    }
    NRF_SPIM3->ENABLE = 0UL;

    /* Restore high-drive GPIO CLK control for CMD framing */
    emmc_cfg_clk_high_drive(false);
    /* Guarantee <0.15 ms refill latency even when 32 MHz SPIM3 finishes before polling */
    (void)hal_audio_service();
    return ok;
}

static bool spim3_capture_dat0(uint8_t *dst, size_t len) {
    return spim3_finish_dat0(spim3_start_dat0(dst, len));
}

static bool poll_dat0_start_bit(uint32_t max_cycles) {
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
    for (uint32_t c = 0U; c < max_cycles; c++) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
        __NOP();
        __NOP();
        __NOP();
        bool dat0 = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
        if (!dat0) {
            return true; /* Start bit (0) observed; next rising edge clocks bit 7 of byte 0 */
        }
        if ((c & 0x3FU) == 0x3FU) {
            (void)hal_audio_service();
        }
    }
    return false;
}

static bool emmc_wait_dat0_ready(uint32_t max_cycles, bool feed_wdt) {
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
    for (uint32_t c = 0U; c < max_cycles; c++) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
        __NOP();
        __NOP();
        __NOP();
        bool dat0 = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
        if (dat0) {
            return true; /* DAT0 released HIGH (not busy) */
        }
        if ((c & 0x3FU) == 0x3FU) {
            if (feed_wdt) {
                bsp_wdt_feed();
            }
            (void)hal_audio_service();
        }
    }
    return false;
}

static bool read_single_block_512(uint32_t lba_512, uint8_t *out512) {
    hal_emmc_stop_stream();
    uint32_t addr = s_emmc_info.high_capacity ? lba_512 : (lba_512 * 512U);
    for (int attempt = 0; attempt < 3; attempt++) {
        if (attempt > 0) {
            hal_diag_inc_emmc_stat(false, false, true);
        }
        uint32_t r1 = 0U;
        if (!cmd_r1(17U, addr, &r1) || (r1 & 0xFDF98008UL) != 0UL) { /* CMD17 + R1 error check */
            continue;
        }

        /* Poll DAT0 until the 0 start bit appears (handles arbitrary NAC delay without dropping data) */
        if (!poll_dat0_start_bit(200000UL)) {
            continue;
        }

        /* Capture byte-aligned 512-byte payload + 2-byte CRC16 via SPIM3 */
        bool dma_ok = spim3_capture_dat0(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);

        /* Clock 8 trailing cycles for eMMC bus turnaround */
        for (int i = 0; i < 8; i++) {
            clk_pulse_cmd();
        }

        if (!dma_ok) {
            continue;
        }

        uint16_t rx_crc = (uint16_t)(((uint16_t)s_dat0_raw[0][512] << 8) | (uint16_t)s_dat0_raw[0][513]);
        uint16_t calc_crc = emmc_crc16_ccitt(s_dat0_raw[0], 512U);
        if (rx_crc == calc_crc) {
            memcpy(out512, s_dat0_raw[0], 512U);
            hal_diag_inc_emmc_stat(true, false, false);
            return true;
        }
    }
    hal_diag_inc_emmc_stat(false, true, false);
    return false;
}

static void emmc_stop_transmission(void) {
    uint32_t r1 = 0U;
    (void)cmd_r1(12U, 0UL, &r1); /* CMD12: STOP_TRANSMISSION */
    (void)emmc_wait_dat0_ready(4000U, false);
    for (int i = 0; i < 8; i++) {
        clk_pulse_cmd();
    }
}

void hal_emmc_stop_stream(void) {
    hal_emmc_async_abort();
    if (s_stream_active) {
        emmc_stop_transmission();
        s_stream_active = false;
    }
}

bool hal_emmc_read_blocks_async_start(uint32_t lba_512, uint8_t block_count, void *dst) {
    if (!s_emmc_info.ready || dst == NULL || s_async_state != EMMC_AS_IDLE) {
        return false;
    }
    if (block_count == 0U || block_count > HAL_EMMC_BLOCKS_PER_8K) {
        return false;
    }
    if (((uintptr_t)dst & 3U) != 0U) {
        return false;
    }

    if (!s_stream_active || lba_512 != s_stream_next_lba) {
        hal_emmc_stop_stream();
        uint32_t addr = s_emmc_info.high_capacity ? lba_512 : (lba_512 * 512U);
        uint32_t r1 = 0U;
        if (!cmd_r1(18U, addr, &r1) || (r1 & 0xFDF98008UL) != 0UL) {
            return false;
        }
        s_stream_active = true;
        s_stream_next_lba = lba_512;
    }

    s_async_dst = (uint8_t *)dst;
    s_async_blk_idx = 0U;
    s_async_blk_count = block_count;
    s_async_blk0_crc = 0U;
    s_async_nac_clocks = 0U;

    if (poll_dat0_start_bit_burst(64U)) {
        s_async_state = EMMC_AS_DMA;
        spim3_start_dat0_irq(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
    } else {
        s_async_nac_clocks = 64U;
        s_async_state = EMMC_AS_WAIT_START;
    }
    return true;
}

hal_emmc_async_status_t hal_emmc_read_blocks_async_poll(void) {
    emmc_async_state_t st = s_async_state;
    if (st == EMMC_AS_IDLE) {
        return HAL_EMMC_ASYNC_IDLE;
    }
    if (st == EMMC_AS_DMA) {
        if ((uint32_t)(DWT->CYCCNT - s_async_block_start_cyc) >= 640000UL) {
            hal_emmc_async_abort();
            hal_emmc_stop_stream();
            hal_diag_inc_emmc_stat(false, false, true);
            return HAL_EMMC_ASYNC_ERROR;
        }
        return HAL_EMMC_ASYNC_BUSY;
    }
    if (st == EMMC_AS_WAIT_START) {
        if (poll_dat0_start_bit_burst(256U)) {
            s_async_nac_clocks = 0U;
            s_async_state = EMMC_AS_DMA;
            spim3_start_dat0_irq(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
            return HAL_EMMC_ASYNC_BUSY;
        }
        s_async_nac_clocks += 256U;
        if (s_async_nac_clocks >= 200000UL) {
            hal_emmc_async_abort();
            hal_emmc_stop_stream();
            hal_diag_inc_emmc_stat(false, false, true);
            return HAL_EMMC_ASYNC_ERROR;
        }
        return HAL_EMMC_ASYNC_BUSY;
    }
    if (st == EMMC_AS_DONE) {
        __DSB();
        uint16_t rx_crc = s_async_blk0_crc;
        uint16_t calc_crc = emmc_crc16_ccitt(s_async_dst, HAL_EMMC_PHYS_BLOCK_SIZE);
        uint8_t cnt = s_async_blk_count;
        s_async_state = EMMC_AS_IDLE;
        if (rx_crc != calc_crc) {
            hal_emmc_stop_stream();
            hal_diag_inc_emmc_stat(false, false, true);
            return HAL_EMMC_ASYNC_ERROR;
        }
        s_stream_next_lba += (uint32_t)cnt;
        for (uint32_t k = 0U; k < (uint32_t)cnt; k++) {
            hal_diag_inc_emmc_stat(true, false, false);
        }
        return HAL_EMMC_ASYNC_DONE;
    }
    s_async_state = EMMC_AS_IDLE;
    return HAL_EMMC_ASYNC_ERROR;
}

bool hal_emmc_poll_read_start(uint32_t lba_512, uint8_t block_count, void *dst) {
    if (!s_emmc_info.ready || dst == NULL || ((uintptr_t)dst & 3U) != 0U) {
        return false;
    }
    if (block_count == 0U || block_count > HAL_EMMC_BLOCKS_PER_8K) {
        return false;
    }
    if (s_async_state != EMMC_AS_IDLE || s_poll_state != EMMC_AS_IDLE) {
        return false;
    }
    if (!s_stream_active || lba_512 != s_stream_next_lba) {
        hal_emmc_stop_stream();
        uint32_t addr = s_emmc_info.high_capacity ? lba_512 : (lba_512 * 512U);
        uint32_t r1 = 0U;
        if (!cmd_r1(18U, addr, &r1) || (r1 & 0xFDF98008UL) != 0UL) {
            return false;
        }
        s_stream_active = true;
        s_stream_next_lba = lba_512;
    }
    NRF_SPIM3->INTENCLR = 0xFFFFFFFFUL;
    s_poll_dst = (uint8_t *)dst;
    s_poll_blk_idx = 0U;
    s_poll_blk_count = block_count;
    s_poll_nac_clocks = 0U;
    if (poll_dat0_start_bit_burst(64U)) {
        s_poll_start_cyc = spim3_start_dat0(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
        s_poll_state = EMMC_AS_DMA;
    } else {
        s_poll_nac_clocks = 64U;
        s_poll_state = EMMC_AS_WAIT_START;
    }
    return true;
}

hal_emmc_async_status_t hal_emmc_poll_read_step(void) {
    if (s_poll_state == EMMC_AS_IDLE) {
        return HAL_EMMC_ASYNC_IDLE;
    }
    if (s_poll_state == EMMC_AS_DMA) {
        if (NRF_SPIM3->EVENTS_END == 0UL) {
            if ((uint32_t)(DWT->CYCCNT - s_poll_start_cyc) >= 640000UL) {
                hal_emmc_poll_read_abort();
                hal_emmc_stop_stream();
                hal_diag_inc_emmc_stat(false, false, true);
                return HAL_EMMC_ASYNC_ERROR;
            }
            return HAL_EMMC_ASYNC_BUSY;
        }
        NRF_SPIM3->EVENTS_END = 0UL;
        NRF_SPIM3->ENABLE = 0UL;
        emmc_cfg_clk_high_drive(false);

        uint8_t idx = s_poll_blk_idx;
        if (idx == 0U) {
            uint16_t rx_crc = (uint16_t)(((uint16_t)s_dat0_raw[0][512] << 8) |
                                         (uint16_t)s_dat0_raw[0][513]);
            if (rx_crc != emmc_crc16_ccitt(s_dat0_raw[0], 512U)) {
                s_poll_state = EMMC_AS_IDLE;
                s_poll_dst = NULL;
                hal_emmc_stop_stream();
                hal_diag_inc_emmc_stat(false, false, true);
                return HAL_EMMC_ASYNC_ERROR;
            }
        }
        emmc_copy_512_words(s_poll_dst + ((uint32_t)idx * HAL_EMMC_PHYS_BLOCK_SIZE), s_dat0_raw[0]);
        s_stream_next_lba++;
        hal_diag_inc_emmc_stat(true, false, false);
        idx++;
        s_poll_blk_idx = idx;
        if (idx >= s_poll_blk_count) {
            s_poll_state = EMMC_AS_IDLE;
            s_poll_dst = NULL;
            return HAL_EMMC_ASYNC_DONE;
        }
        if (poll_dat0_start_bit_burst(64U)) {
            s_poll_start_cyc = spim3_start_dat0(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
            s_poll_state = EMMC_AS_DMA;
        } else {
            s_poll_nac_clocks = 64U;
            s_poll_state = EMMC_AS_WAIT_START;
        }
        return HAL_EMMC_ASYNC_BUSY;
    }
    if (s_poll_state == EMMC_AS_WAIT_START) {
        if (poll_dat0_start_bit_burst(128U)) {
            s_poll_nac_clocks = 0U;
            s_poll_start_cyc = spim3_start_dat0(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
            s_poll_state = EMMC_AS_DMA;
            return HAL_EMMC_ASYNC_BUSY;
        }
        s_poll_nac_clocks += 128U;
        if (s_poll_nac_clocks >= 200000UL) {
            s_poll_state = EMMC_AS_IDLE;
            s_poll_dst = NULL;
            hal_emmc_stop_stream();
            hal_diag_inc_emmc_stat(false, false, true);
            return HAL_EMMC_ASYNC_ERROR;
        }
        return HAL_EMMC_ASYNC_BUSY;
    }
    s_poll_state = EMMC_AS_IDLE;
    s_poll_dst = NULL;
    return HAL_EMMC_ASYNC_ERROR;
}

bool hal_emmc_read_sector8k_async_start(uint32_t sector_8k, void *dst_8192) {
    return hal_emmc_read_blocks_async_start(sector_8k * HAL_EMMC_BLOCKS_PER_8K,
                                            HAL_EMMC_BLOCKS_PER_8K,
                                            dst_8192);
}

hal_emmc_async_status_t hal_emmc_read_sector8k_async_poll(void) {
    return hal_emmc_read_blocks_async_poll();
}

/* Persistent pipelined multi-block CMD18 read.
 * Keeps CMD18 open across sequential sector reads and overlaps CRC-16 + memcpy
 * with the next block's SPIM3 EasyDMA transfer.
 * If probe_mode is true, out may be NULL, stats are untouched, and failure returns false immediately. */
static bool read_multi_block_512(uint32_t lba_512, uint32_t count, uint8_t *out, bool probe_mode) {
    if (count == 0U) {
        return true;
    }

    if (!s_stream_active || lba_512 != s_stream_next_lba) {
        hal_emmc_stop_stream();
        uint32_t addr = s_emmc_info.high_capacity ? lba_512 : (lba_512 * 512U);
        uint32_t r1 = 0U;
        if (!cmd_r1(18U, addr, &r1) || (r1 & 0xFDF98008UL) != 0UL) {
            return false;
        }
        s_stream_active = true;
        s_stream_next_lba = lba_512;
    }

    uint32_t fail_idx = 0U;
    uint32_t t0 = 0U;

    /* Prime block 0 */
    if (!poll_dat0_start_bit(200000UL)) {
        fail_idx = 0U;
        goto stream_fail;
    }
    t0 = spim3_start_dat0(s_dat0_raw[0], DAT0_RAW_CAP_BYTES);
    if (!spim3_finish_dat0(t0)) {
        fail_idx = 0U;
        goto stream_fail;
    }
    if (!probe_mode && hal_audio_needs_fill()) {
        (void)hal_audio_service();
    }

    /* Pipeline blocks 1..count-1: overlap CRC-16 + memcpy of block (i-1) with SPIM3 DMA of block i */
    for (uint32_t i = 1U; i < count; i++) {
        bool next_started = poll_dat0_start_bit(200000UL);
        if (next_started) {
            t0 = spim3_start_dat0(s_dat0_raw[i & 1U], DAT0_RAW_CAP_BYTES);
        }

        const uint8_t *prev = s_dat0_raw[(i - 1U) & 1U];
        if (probe_mode || s_strict_read_crc || i == 1U) {
            uint16_t rx_crc = (uint16_t)(((uint16_t)prev[512] << 8) | (uint16_t)prev[513]);
            bool prev_ok = (rx_crc == emmc_crc16_ccitt(prev, 512U));
            if (!prev_ok) {
                if (next_started) {
                    (void)spim3_finish_dat0(t0);
                }
                fail_idx = i - 1U;
                goto stream_fail;
            }
        }
        if (out != NULL) {
            memcpy(out + ((i - 1U) * HAL_EMMC_PHYS_BLOCK_SIZE), prev, 512U);
        }
        s_stream_next_lba++;
        if (!probe_mode) {
            hal_diag_inc_emmc_stat(true, false, false);
        }

        if (!next_started || !spim3_finish_dat0(t0)) {
            fail_idx = i;
            goto stream_fail;
        }
        if (!probe_mode && hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
    }

    /* Verify & copy final block (count - 1) */
    {
        const uint8_t *last = s_dat0_raw[(count - 1U) & 1U];
        if (probe_mode || s_strict_read_crc || count == 1U) {
            uint16_t rx_crc = (uint16_t)(((uint16_t)last[512] << 8) | (uint16_t)last[513]);
            if (rx_crc != emmc_crc16_ccitt(last, 512U)) {
                fail_idx = count - 1U;
                goto stream_fail;
            }
        }
        if (out != NULL) {
            memcpy(out + ((count - 1U) * HAL_EMMC_PHYS_BLOCK_SIZE), last, 512U);
        }
        s_stream_next_lba++;
        if (!probe_mode) {
            hal_diag_inc_emmc_stat(true, false, false);
        }
    }

    /* Leave CMD18 open for seamless sequential streaming */
    return true;

stream_fail:
    hal_emmc_stop_stream();
    if (probe_mode) {
        return false;
    }
    hal_diag_inc_emmc_stat(false, false, true);
    for (uint32_t j = fail_idx; j < count; j++) {
        if (!read_single_block_512(lba_512 + j, out + (j * HAL_EMMC_PHYS_BLOCK_SIZE))) {
            return false;
        }
        (void)hal_audio_service();
    }
    return true;
}

bool hal_emmc_init(void) {
    hal_emmc_async_abort();
    NVIC_SetPriority(SPIM3_IRQn, 3U);
    s_emmc_info.ready = false;
    s_fast_cmd_clk = false;
    s_spim3_freq = SPIM_FREQUENCY_M16;
    s_spim3_wr_freq = SPIM_FREQUENCY_M16;
    s_stream_active = false;
    s_strict_read_crc = false;

    bsp_gpio_cfg_output(SP1_PIN_EMMC_VCCQ_EN, true);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_RST, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CLK, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CMD, true);
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);

    bsp_delay_ms(5);
    bsp_gpio_write(SP1_PIN_EMMC_RST, true);
    bsp_delay_ms(5);

    /* >= 74 initialization clocks with CMD/DAT0 high */
    for (int i = 0; i < 80; i++) {
        clk_pulse_slow();
    }

    /* CMD0: GO_IDLE_STATE */
    send_cmd(0U, 0UL);
    for (int i = 0; i < 16; i++) {
        clk_pulse_slow();
    }

    /* CMD1: SEND_OP_COND (loop until card power-up complete bit 31 = 1) */
    uint32_t ocr = 0U;
    bool ocr_ready = false;
    for (int tries = 0; tries < 200; tries++) {
        if (cmd_r1(1U, 0x40FF8080UL, &ocr)) {
            if ((ocr & (1UL << 31)) != 0UL) {
                ocr_ready = true;
                break;
            }
        }
        bsp_delay_ms(5);
    }
    if (!ocr_ready) {
        hal_diag_set_emmc_status(0U, 0U);
        hal_diag_log("EMMC fail ocr");
        return false;
    }
    s_emmc_info.high_capacity = ((ocr & (1UL << 30)) != 0UL);

    /* CMD2: ALL_SEND_CID (136-bit R2) */
    uint8_t cid[17];
    send_cmd(2U, 0UL);
    if (!recv_resp(cid, 136U)) {
        hal_diag_set_emmc_status(0U, 0U);
        hal_diag_log("EMMC fail cmd2");
        return false;
    }

    /* CMD3: SET_RELATIVE_ADDR (RCA = 1) */
    s_emmc_info.rca = 1U;
    uint32_t r1 = 0U;
    if (!cmd_r1(3U, ((uint32_t)s_emmc_info.rca << 16), &r1)) {
        hal_diag_set_emmc_status(0U, 0U);
        hal_diag_log("EMMC fail cmd3");
        return false;
    }

    /* CMD7: SELECT_CARD */
    if (!cmd_r1(7U, ((uint32_t)s_emmc_info.rca << 16), &r1)) {
        hal_diag_set_emmc_status(0U, 0U);
        hal_diag_log("EMMC fail cmd7");
        return false;
    }

    /* CMD16: SET_BLOCKLEN = 512 */
    if (!cmd_r1(16U, 512UL, &r1)) {
        hal_diag_set_emmc_status(0U, 0U);
        hal_diag_log("EMMC fail cmd16");
        return false;
    }

    /* Stock 4 GB Toshiba eMMC (0x76000 * 16 = 7,733,248 512-byte sectors) */
    s_emmc_info.total_blocks_512 = 0x76000UL * HAL_EMMC_BLOCKS_PER_8K;
    s_emmc_info.ready = true;
    s_fast_cmd_clk = true; /* Post-CMD7 high-speed CMD framing */
    emmc_cfg_clk_high_drive(false); /* H0H1 required for 32 MHz SPIM3 (nRF52840 PS 6.24.7) */

    /* Probe JEDEC CMD6 High-Speed timing (EXT_CSD[185] HS_TIMING = 1) + 32 MHz SPIM3 */
    bool hs_32m_ok = false;
    if (cmd_r1(6U, 0x03B90100UL, &r1) && (r1 & 0xFDF98088UL) == 0UL) {
        if (emmc_wait_dat0_ready(100000UL, true) &&
            cmd_r1(13U, ((uint32_t)s_emmc_info.rca << 16), &r1) &&
            (r1 & 0x80UL) == 0UL) {
            s_spim3_freq = SPIM_FREQUENCY_M32;
            if (read_multi_block_512(0U, HAL_EMMC_BLOCKS_PER_8K, NULL, true)) {
                hs_32m_ok = true;
            }
            hal_emmc_stop_stream();
        }
    }
    if (!hs_32m_ok) {
        s_spim3_freq = SPIM_FREQUENCY_M16;
    }
    s_spim3_wr_freq = hs_32m_ok ? SPIM_FREQUENCY_M32 : SPIM_FREQUENCY_M16;

    hal_diag_set_emmc_status((uint8_t)(HAL_DIAG_EMMC_READY |
                                       (s_emmc_info.high_capacity ? HAL_DIAG_EMMC_HIGH_CAP : 0U)),
                             0U);
    hal_diag_log("EMMC ok");
    hal_diag_log(hs_32m_ok ? "EMMC 32M" : "EMMC 16M");
    return true;
}

/* Wait DAT0 HIGH during eMMC write/cache-flush without calling hal_audio_service()
 * (Transfer Mode runs strictly with NRF_I2S->ENABLE == 0). Up to ~5 s WDT-fed wait. */
static bool emmc_wait_dat0_ready_write(uint32_t max_cycles) {
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
    for (uint32_t c = 0U; c < max_cycles; c++) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
        __NOP();
        __NOP();
        __NOP();
        bool dat0 = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
        if (dat0) {
            return true;
        }
        if ((c & 0x3FFU) == 0x3FFU) {
            bsp_wdt_feed();
        }
    }
    return false;
}

static bool emmc_write_dat0_block(const uint8_t *src512,
                                  uint16_t crc,
                                  const uint8_t *next_src512,
                                  uint16_t *next_crc_out) {
    /* Reuses s_dat0_raw[0] (RAM2, 515 B): [0xFE lead-in][512 payload][CRC16 hi][CRC16 lo]
     * Do NOT send an extra 0xFF byte over SPIM3 — JEDEC requires releasing DAT0
     * immediately after the single End bit (1) so the card can drive its CRC status token.
     * Errata 198 safety: s_dat0_raw resides in RAM2 (0x20005xxx); during SPIM3 TX DMA we
     * never touch RAM2 — only optional CRC-16 pre-calc on next_src512 (RAM8) + LUT (Flash). */
    uint8_t *tx = s_dat0_raw[0];
    tx[0] = 0xFEU; /* 7 idle 1s + 1 start bit 0 (JEDEC native 1-bit DAT0) */
    memcpy(&tx[1], src512, HAL_EMMC_PHYS_BLOCK_SIZE);
    tx[513] = (uint8_t)(crc >> 8);
    tx[514] = (uint8_t)(crc & 0xFFU);

    /* Ensure >= 2 clock turnaround gap before driving DAT0 */
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
    for (int i = 0; i < 4; i++) {
        clk_pulse_cmd();
    }

    /* Drive DAT0 with SPIM3 MOSI (adaptive 32/16/8 MHz write clock, H0H1 drive) */
    emmc_cfg_dat0_high_drive(true);
    NRF_SPIM3->ENABLE     = 0UL;
    NRF_SPIM3->PSEL.SCK   = SP1_PIN_EMMC_CLK;
    NRF_SPIM3->PSEL.MOSI  = SP1_PIN_EMMC_DAT0;
    NRF_SPIM3->PSEL.MISO  = 0xFFFFFFFFUL;
    NRF_SPIM3->PSEL.CSN   = 0xFFFFFFFFUL;
    NRF_SPIM3->FREQUENCY  = s_spim3_wr_freq;
    NRF_SPIM3->CONFIG     = 0UL;
    NRF_SPIM3->ORC        = 0xFFUL;
    NRF_SPIM3->TXD.PTR    = (uint32_t)tx;
    NRF_SPIM3->TXD.MAXCNT = 515UL;
    NRF_SPIM3->RXD.PTR    = (uint32_t)&s_dummy_tx;
    NRF_SPIM3->RXD.MAXCNT = 0UL;
    NRF_SPIM3->EVENTS_END = 0UL;
    NRF_SPIM3->EVENTS_STOPPED = 0UL;
    NRF_SPIM3->INTENCLR   = 0xFFFFFFFFUL;
    NRF_SPIM3->ENABLE     = 7UL;
    __DSB();
    NRF_SPIM3->TASKS_START = 1UL;

    uint32_t t0 = DWT->CYCCNT;
    /* Overlap next block's CRC-16 computation (RAM8 src + Flash LUT) with SPIM3 TX (RAM2) */
    if (next_src512 && next_crc_out) {
        *next_crc_out = emmc_crc16_ccitt(next_src512, HAL_EMMC_PHYS_BLOCK_SIZE);
    }
    bool tx_ok = false;
    while ((uint32_t)(DWT->CYCCNT - t0) < 640000UL) {
        if (NRF_SPIM3->EVENTS_END != 0UL) {
            tx_ok = true;
            break;
        }
    }
    if (!tx_ok && NRF_SPIM3->EVENTS_END != 0UL) {
        tx_ok = true;
    }
    if (!tx_ok) {
        NRF_SPIM3->TASKS_STOP = 1UL;
        for (uint32_t g = 50000UL; NRF_SPIM3->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
    }
    NRF_SPIM3->ENABLE = 0UL;
    emmc_cfg_clk_high_drive(false);
    emmc_cfg_dat0_high_drive(true);
    if (!tx_ok) {
        bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);
        return false;
    }

    /* Bit-bang exactly 1 End bit (1) with DAT0 driven HIGH, then IMMEDIATELY release DAT0 */
    NRF_P0->OUTSET = EMMC_CLK_BIT;
    __NOP(); __NOP(); __NOP(); __NOP();
    NRF_P0->OUTCLR = EMMC_CLK_BIT;
    __NOP(); __NOP();
    bsp_gpio_cfg_input(SP1_PIN_EMMC_DAT0, GPIO_PIN_CNF_PULL_Pullup);

    /* Read 3-bit JEDEC CRC status token after start bit 0 (expect 0b010 = positive) */
    bool start_seen = false;
    for (uint32_t c = 0U; c < 64U; c++) {
        NRF_P0->OUTSET = EMMC_CLK_BIT;
        __NOP(); __NOP(); __NOP();
        bool d = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
        NRF_P0->OUTCLR = EMMC_CLK_BIT;
        if (!d) {
            start_seen = true;
            break;
        }
    }
    uint8_t status = 0U;
    if (start_seen) {
        for (int b = 0; b < 3; b++) {
            NRF_P0->OUTSET = EMMC_CLK_BIT;
            __NOP(); __NOP(); __NOP();
            bool d = (NRF_P0->IN & EMMC_DAT0_BIT) != 0UL;
            NRF_P0->OUTCLR = EMMC_CLK_BIT;
            status = (uint8_t)((status << 1) | (d ? 1U : 0U));
        }
        /* Clock out status end bit (1) */
        clk_pulse_cmd();
    }

    /* Wait up to ~5 s (WDT-fed) for NAND programming busy-low to release HIGH */
    if (!emmc_wait_dat0_ready_write(20000000UL)) {
        return false;
    }
    return start_seen && (status == 0x02U);
}

static bool emmc_cmd6_volatile_byte(uint8_t index, uint8_t value) {
    /* HARD SILICON GUARD: never touch EXT_CSD[167] (WR_REL_SET — OTP-capable on eMMC). */
    if (index == 167U) {
        return false;
    }
    uint32_t arg = 0x03000000UL | ((uint32_t)index << 16) | ((uint32_t)value << 8);
    uint32_t r1 = 0U;
    if (!cmd_r1(6U, arg, &r1) || (r1 & 0xFDF98088UL) != 0UL) {
        return false;
    }
    if (!emmc_wait_dat0_ready_write(20000000UL)) {
        return false;
    }
    if (!cmd_r1(13U, ((uint32_t)s_emmc_info.rca << 16), &r1) || (r1 & 0x80UL) != 0UL) {
        return false;
    }
    return true;
}

bool hal_emmc_set_write_cache(bool enable) {
    hal_emmc_stop_stream();
    if (!s_emmc_info.ready) {
        return false;
    }
    /* EXT_CSD[33] = CACHE_CTRL (volatile; never touch EXT_CSD[167]!) */
    return emmc_cmd6_volatile_byte(33U, enable ? 1U : 0U);
}

bool hal_emmc_flush_cache(void) {
    hal_emmc_stop_stream();
    if (!s_emmc_info.ready) {
        return false;
    }
    /* EXT_CSD[32] = FLUSH_CACHE */
    return emmc_cmd6_volatile_byte(32U, 1U);
}

bool hal_emmc_write_blocks(uint32_t lba_512, uint32_t count, const void *src) {
    hal_emmc_stop_stream();
    if (!s_emmc_info.ready || !src || count == 0U) {
        return false;
    }
    if (lba_512 >= s_emmc_info.total_blocks_512 ||
        count > (s_emmc_info.total_blocks_512 - lba_512)) {
        return false;
    }
    const uint8_t *in = (const uint8_t *)src;

    for (int attempt = 0; attempt < 3; attempt++) {
        uint32_t addr = s_emmc_info.high_capacity ? lba_512 : (lba_512 * 512U);
        uint32_t r1 = 0U;
        bool used_cmd23 = false;
        if (count > 1U && count <= 65535U && attempt == 0) {
            uint32_t r23 = 0U;
            if (cmd_r1(23U, count & 0xFFFFUL, &r23) && ((r23 & 0xFDF98008UL) == 0UL)) {
                used_cmd23 = true;
            }
        }
        uint8_t cmd = (count == 1U) ? 24U : 25U;
        bool ok = cmd_r1(cmd, addr, &r1) && ((r1 & 0xFDF98008UL) == 0UL);
        if (ok) {
            uint16_t cur_crc = emmc_crc16_ccitt(in, HAL_EMMC_PHYS_BLOCK_SIZE);
            for (uint32_t i = 0U; i < count; i++) {
                const uint8_t *next_blk = ((i + 1U) < count)
                                              ? (in + ((i + 1U) * HAL_EMMC_PHYS_BLOCK_SIZE))
                                              : NULL;
                uint16_t next_crc = 0U;
                if (!emmc_write_dat0_block(in + (i * HAL_EMMC_PHYS_BLOCK_SIZE),
                                           cur_crc, next_blk, &next_crc)) {
                    ok = false;
                    break;
                }
                cur_crc = next_crc;
            }
        }
        if (count > 1U) {
            if (!used_cmd23 || !ok) {
                /* Open-ended CMD25 (or aborted CMD23 burst): terminate via CMD12 on CMD line */
                (void)cmd_r1(12U, 0UL, &r1);
                (void)emmc_wait_dat0_ready_write(20000000UL);
            }
            for (int i = 0; i < 8; i++) {
                clk_pulse_cmd();
            }
        }
        if (!cmd_r1(13U, ((uint32_t)s_emmc_info.rca << 16), &r1) ||
            (r1 & 0xFDF98008UL) != 0UL) {
            ok = false;
        }
        if (ok) {
            return true;
        }
        /* False-reject recovery: read back written blocks; if data already matches, accept */
        bool rb_match = true;
        uint8_t rb[HAL_EMMC_PHYS_BLOCK_SIZE];
        for (uint32_t i = 0U; i < count; i++) {
            if (!read_single_block_512(lba_512 + i, rb) ||
                memcmp(rb, in + (i * HAL_EMMC_PHYS_BLOCK_SIZE), HAL_EMMC_PHYS_BLOCK_SIZE) != 0) {
                rb_match = false;
                break;
            }
        }
        if (rb_match) {
            return true;
        }
        /* Adaptive write-clock downshift on CRC/write retry: 32 MHz -> 16 MHz -> 8 MHz */
        if (s_spim3_wr_freq == SPIM_FREQUENCY_M32) {
            s_spim3_wr_freq = SPIM_FREQUENCY_M16;
            hal_diag_log("EMMC WR 16M");
        } else if (s_spim3_wr_freq == SPIM_FREQUENCY_M16) {
            s_spim3_wr_freq = SPIM_FREQUENCY_M8;
            hal_diag_log("EMMC WR 8M");
        }
        hal_diag_inc_emmc_stat(false, false, true);
    }
    hal_diag_inc_emmc_stat(false, true, false);
    return false;
}

void hal_emmc_deinit(void) {
    hal_emmc_async_abort();
    hal_emmc_stop_stream();
    NRF_SPIM3->ENABLE = 0UL;
    s_emmc_info.ready = false;
    hal_diag_set_emmc_status(0U, 0U);
    /* Contention-free ESD-safe pin-park: RST LOW tri-states card before driving bus LOW */
    bsp_gpio_write(SP1_PIN_EMMC_RST, false);
    bsp_delay_us(50U);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CLK, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CMD, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_DAT0, false);
    bsp_gpio_write(SP1_PIN_EMMC_VCCQ_EN, false);
}

bool hal_emmc_read_blocks(uint32_t lba_512, uint32_t count, void *dst) {
    hal_emmc_async_abort();
    if (!s_emmc_info.ready || !dst || count == 0U) {
        return false;
    }
    uint8_t *out = (uint8_t *)dst;
    if (count > 1U && read_multi_block_512(lba_512, count, out, false)) {
        return true;
    }
    for (uint32_t i = 0; i < count; i++) {
        if (!read_single_block_512(lba_512 + i, out + (i * HAL_EMMC_PHYS_BLOCK_SIZE))) {
            return false;
        }
        /* Keep I2S DMA fed during multi-block 8 KB reads (~0.5 ms per 512 B block) */
        (void)hal_audio_service();
    }
    return true;
}

#else /* DUBSPECIAL_HOST_TEST */

static const uint8_t *s_host_buf = NULL;
static uint8_t *s_host_rw_buf = NULL;
static size_t s_host_buf_size = 0U;
static hal_emmc_host_read_fn s_host_cb = NULL;
static void *s_host_cb_ctx = NULL;
static bool s_host_async_done = false;
static bool s_host_async_fail = false;
static uint32_t s_host_write_count = 0U;
static uint32_t s_host_flush_count = 0U;
static bool s_host_write_cache = false;

bool hal_emmc_init(void) {
    if (s_host_cb != NULL || s_host_buf != NULL) {
        s_emmc_info.ready = true;
        return true;
    }
    s_emmc_info.ready = true;
    s_emmc_info.high_capacity = true;
    s_emmc_info.rca = 1U;
    s_emmc_info.total_blocks_512 = 0x76000UL * HAL_EMMC_BLOCKS_PER_8K;
    return true;
}

void hal_emmc_deinit(void) {
    s_emmc_info.ready = false;
}

void hal_emmc_stop_stream(void) {
    hal_emmc_async_abort();
}

bool hal_emmc_read_blocks_async_start(uint32_t lba_512, uint8_t block_count, void *dst) {
    if (!s_emmc_info.ready || !dst || block_count == 0U || block_count > HAL_EMMC_BLOCKS_PER_8K) {
        return false;
    }
    bool ok = hal_emmc_read_blocks(lba_512, (uint32_t)block_count, dst);
    s_host_async_done = ok;
    s_host_async_fail = !ok;
    return ok;
}

hal_emmc_async_status_t hal_emmc_read_blocks_async_poll(void) {
    if (s_host_async_fail) {
        s_host_async_fail = false;
        return HAL_EMMC_ASYNC_ERROR;
    }
    if (s_host_async_done) {
        s_host_async_done = false;
        return HAL_EMMC_ASYNC_DONE;
    }
    return HAL_EMMC_ASYNC_IDLE;
}

bool hal_emmc_read_sector8k_async_start(uint32_t sector_8k, void *dst_8192) {
    return hal_emmc_read_blocks_async_start(sector_8k * HAL_EMMC_BLOCKS_PER_8K,
                                            HAL_EMMC_BLOCKS_PER_8K,
                                            dst_8192);
}

hal_emmc_async_status_t hal_emmc_read_sector8k_async_poll(void) {
    return hal_emmc_read_blocks_async_poll();
}

bool hal_emmc_set_write_cache(bool enable) {
    if (!s_emmc_info.ready) {
        return false;
    }
    s_host_write_cache = enable;
    return true;
}

bool hal_emmc_flush_cache(void) {
    if (!s_emmc_info.ready) {
        return false;
    }
    s_host_flush_count++;
    return true;
}

bool hal_emmc_write_blocks(uint32_t lba_512, uint32_t count, const void *src) {
    hal_emmc_async_abort();
    if (!s_emmc_info.ready || !src || count == 0U || !s_host_rw_buf) {
        return false;
    }
    size_t byte_off = (size_t)lba_512 * HAL_EMMC_PHYS_BLOCK_SIZE;
    size_t byte_len = (size_t)count * HAL_EMMC_PHYS_BLOCK_SIZE;
    if (byte_off > s_host_buf_size || byte_len > (s_host_buf_size - byte_off)) {
        return false;
    }
    memcpy(s_host_rw_buf + byte_off, src, byte_len);
    s_host_write_count += count;
    return true;
}

void hal_emmc_async_abort(void) {
    s_host_async_done = false;
    s_host_async_fail = false;
}

bool hal_emmc_poll_read_start(uint32_t lba_512, uint8_t block_count, void *dst) {
    (void)lba_512;
    (void)block_count;
    (void)dst;
    return false;
}

hal_emmc_async_status_t hal_emmc_poll_read_step(void) {
    return HAL_EMMC_ASYNC_IDLE;
}

void hal_emmc_poll_read_abort(void) {
}

bool hal_emmc_read_blocks(uint32_t lba_512, uint32_t count, void *dst) {
    hal_emmc_async_abort();
    if (!s_emmc_info.ready || !dst || count == 0U) {
        return false;
    }
    if (s_host_cb) {
        return s_host_cb(lba_512, count, dst, s_host_cb_ctx);
    }
    if (!s_host_buf) {
        return false;
    }
    size_t byte_off = (size_t)lba_512 * HAL_EMMC_PHYS_BLOCK_SIZE;
    size_t byte_len = (size_t)count * HAL_EMMC_PHYS_BLOCK_SIZE;
    if (byte_off + byte_len > s_host_buf_size) {
        return false;
    }
    memcpy(dst, s_host_buf + byte_off, byte_len);
    return true;
}

void hal_emmc_host_set_backing(const uint8_t *buf, size_t size_bytes) {
    s_host_cb = NULL;
    s_host_buf = buf;
    s_host_rw_buf = NULL;
    s_host_buf_size = size_bytes;
    s_emmc_info.total_blocks_512 = (uint32_t)(size_bytes / HAL_EMMC_PHYS_BLOCK_SIZE);
    s_emmc_info.ready = (buf != NULL);
}

void hal_emmc_host_set_rw_backing(uint8_t *buf, size_t size_bytes) {
    s_host_cb = NULL;
    s_host_buf = buf;
    s_host_rw_buf = buf;
    s_host_buf_size = size_bytes;
    s_emmc_info.total_blocks_512 = (uint32_t)(size_bytes / HAL_EMMC_PHYS_BLOCK_SIZE);
    s_emmc_info.ready = (buf != NULL);
}

void hal_emmc_host_reset_write_stats(void) {
    s_host_write_count = 0U;
    s_host_flush_count = 0U;
    s_host_write_cache = false;
}

uint32_t hal_emmc_host_write_count(void) {
    return s_host_write_count;
}

uint32_t hal_emmc_host_flush_count(void) {
    return s_host_flush_count;
}

bool hal_emmc_host_write_cache_enabled(void) {
    return s_host_write_cache;
}

void hal_emmc_host_set_read_cb(hal_emmc_host_read_fn cb, void *ctx, uint32_t total_blocks_512) {
    s_host_buf = NULL;
    s_host_rw_buf = NULL;
    s_host_buf_size = 0U;
    s_host_cb = cb;
    s_host_cb_ctx = ctx;
    s_emmc_info.total_blocks_512 = total_blocks_512;
    s_emmc_info.ready = (cb != NULL);
}

#endif /* DUBSPECIAL_HOST_TEST */

bool hal_emmc_is_ready(void) {
    return s_emmc_info.ready;
}

const hal_emmc_info_t *hal_emmc_info(void) {
    return &s_emmc_info;
}

bool hal_emmc_read_sector8k(uint32_t sector_8k, void *dst_8192) {
    return hal_emmc_read_blocks(sector_8k * HAL_EMMC_BLOCKS_PER_8K,
                                HAL_EMMC_BLOCKS_PER_8K,
                                dst_8192);
}
