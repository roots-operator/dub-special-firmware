/*
 * dub+special SP-1 Board Support Package (BSP)
 * Clean-room pinout and system init for SP-1 (nRF52840).
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef BSP_SP1_H
#define BSP_SP1_H

#include <stdbool.h>
#include <stdint.h>
#include "nrf52840_regs.h"

/* Encode P0.xx -> 0..31, P1.xx -> 32..47 */
#define SP1_PIN(port, pin) (((uint32_t)(port) << 5) | ((uint32_t)(pin) & 0x1FU))
#define SP1_PIN_PORT(p)    ((uint32_t)(p) >> 5)
#define SP1_PIN_NUM(p)     ((uint32_t)(p) & 0x1FU)

/* Shared I2C Bus (CS42L42 @ 0x48, TAS2505 @ 0x18) */
#define SP1_PIN_I2C_SCL         SP1_PIN(1, 11)
#define SP1_PIN_I2C_SDA         SP1_PIN(1, 7)

/* I2S Audio Bus & Clocks / Codec Resets */
#define SP1_PIN_I2S_SCK         SP1_PIN(0, 12)
#define SP1_PIN_I2S_LRCK        SP1_PIN(0, 11)
#define SP1_PIN_I2S_SDOUT       SP1_PIN(1, 9)
#define SP1_PIN_OSC_EN          SP1_PIN(0, 13)
#define SP1_PIN_CS42_RESET      SP1_PIN(0, 15)
#define SP1_PIN_TAS2505_RESET   SP1_PIN(0, 9)   /* NFC1 pin - requires NFCPINS bit0=0 */

/* Bluetooth Audio Module (CYBT-353027-02 / CYW20706A2) */
#define SP1_PIN_BT_RESET        SP1_PIN(0, 10)  /* NFC2 pin - requires NFCPINS bit0=0 */
#define SP1_PIN_BT_UART_TX      SP1_PIN(1, 2)   /* nRF TX -> CYBT RX */
#define SP1_PIN_BT_UART_RX      SP1_PIN(1, 4)   /* CYBT TX -> nRF RX */
#define SP1_PIN_BT_UART_RTS     SP1_PIN(1, 1)   /* nRF RTS -> CYBT CTS (hold HIGH at boot) */
#define SP1_PIN_BT_UART_CTS     SP1_PIN(1, 3)   /* CYBT RTS -> nRF CTS */
#define SP1_PIN_BT_SPI_CSN      SP1_PIN(1, 5)   /* CYBT SPI_CSN / strap */

/* 1-bit eMMC Storage (Toshiba THGBMNG5D1LBAIL) */
#define SP1_PIN_EMMC_CLK        SP1_PIN(0, 6)
#define SP1_PIN_EMMC_DAT0       SP1_PIN(0, 7)
#define SP1_PIN_EMMC_CMD        SP1_PIN(0, 8)
#define SP1_PIN_EMMC_RST        SP1_PIN(1, 8)
#define SP1_PIN_EMMC_VCCQ_EN    SP1_PIN(0, 14)

/* Analog Controls (SAADC) & Dedicated Function Button */
#define SP1_PIN_FADER_1         SP1_PIN(0, 5)   /* AIN3 */
#define SP1_PIN_FADER_2         SP1_PIN(0, 30)  /* AIN6 */
#define SP1_PIN_FADER_3         SP1_PIN(0, 4)   /* AIN2 */
#define SP1_PIN_FADER_4         SP1_PIN(0, 31)  /* AIN7 */
#define SP1_PIN_BTN_LADDER_1    SP1_PIN(0, 2)   /* AIN0: T1-T4, Play */
#define SP1_PIN_BTN_LADDER_2    SP1_PIN(0, 3)   /* AIN1: FWD, RWD, Vol+, Vol- */
#define SP1_PIN_LADDER_PWR      SP1_PIN(1, 10)  /* Active-HIGH power gate for faders/ladders */
#define SP1_PIN_VBAT_ADC        SP1_PIN(0, 28)  /* AIN4 */
#define SP1_PIN_BTN_FN          SP1_PIN(0, 27)  /* Active-LOW, pull-up, SYSTEM_OFF wake */

/* Right 3.5mm TRS Type-A MIDI / PO Sync Jack (separate from center CS42L42 HP jack;
 * wired directly to nRF52840 per timknapen/SP-1-dev & feldd-sp1-firmware) */
#define SP1_PIN_TRS_MIDI_TX     SP1_PIN(0, 20)  /* Tip TX (31250 baud UARTE1) */
#define SP1_PIN_TRS_MIDI_RING   SP1_PIN(0, 23)  /* Ring PNP current source (active-LOW) */

/* Battery Charger (TI BQ24232 — hardware-configured for 500 mA max USB draw per SP-1-dev) */
#define SP1_PIN_CHG_ISET        SP1_PIN(1, 0)   /* BQ24232 ISET pin via divider (SP-1-dev: current monitor; NOT EN1/EN2) */
#define SP1_PIN_CHG_NCE         SP1_PIN(0, 21)  /* Active-LOW charge enable */
#define SP1_PIN_CHG_NCHG        SP1_PIN(0, 22)  /* Open-drain active-LOW charging status */
#define SP1_PIN_CHG_NPGOOD      SP1_PIN(0, 24)  /* Open-drain active-LOW USB power good */

/* 8 Discrete LEDs */
#define SP1_PIN_LED_TRACK_1     SP1_PIN(0, 29)  /* PWM2 ch0 */
#define SP1_PIN_LED_TRACK_2     SP1_PIN(0, 26)  /* PWM2 ch1 */
#define SP1_PIN_LED_TRACK_3     SP1_PIN(1, 15)  /* PWM2 ch2 */
#define SP1_PIN_LED_TRACK_4     SP1_PIN(1, 14)  /* PWM2 ch3 */
#define SP1_PIN_LED_PLAY_1      SP1_PIN(0, 1)   /* PWM3 ch0 (XL2 pin - RC LFCLK required!) */
#define SP1_PIN_LED_PLAY_2      SP1_PIN(1, 12)  /* PWM3 ch1 */
#define SP1_PIN_LED_PLAY_3      SP1_PIN(0, 0)   /* PWM3 ch2 (XL1 pin - RC LFCLK required!) */
#define SP1_PIN_LED_PLAY_4      SP1_PIN(1, 13)  /* PWM3 ch3 */

/* SAADC AIN channel numbers (NRF_SAADC CH[n].PSELP values) */
#define SP1_AIN_BTN_LADDER_1    1U  /* AIN0 -> P0.02 (PSELP enum = 1) */
#define SP1_AIN_BTN_LADDER_2    2U  /* AIN1 -> P0.03 */
#define SP1_AIN_FADER_3         3U  /* AIN2 -> P0.04 */
#define SP1_AIN_FADER_1         4U  /* AIN3 -> P0.05 */
#define SP1_AIN_VBAT            5U  /* AIN4 -> P0.28 */
#define SP1_AIN_FADER_2         7U  /* AIN6 -> P0.30 */
#define SP1_AIN_FADER_4         8U  /* AIN7 -> P0.31 */

/* GPIO helpers */
static inline NRF_GPIO_Type *bsp_gpio_port(uint32_t encoded_pin) {
    return (SP1_PIN_PORT(encoded_pin) == 0U) ? NRF_P0 : NRF_P1;
}

void bsp_gpio_cfg_output(uint32_t pin, bool initial_high);
void bsp_gpio_cfg_input(uint32_t pin, uint32_t pull_cnf);
void bsp_gpio_write(uint32_t pin, bool high);
bool bsp_gpio_read(uint32_t pin);

/* Core BSP lifecycle */
void bsp_early_init(void);
void bsp_ladder_power(bool enable);
void bsp_system_off(void);
void bsp_enter_dfu(void);
void bsp_wdt_feed(void);

/* Timing */
void     bsp_delay_us(uint32_t us);
void     bsp_delay_ms(uint32_t ms);
uint32_t bsp_millis(void);
bool     bsp_rtc_is_active(void);

/* Host test helpers */
#ifdef DUBSPECIAL_HOST_TEST
void bsp_host_advance_millis(uint32_t delta_ms);
bool bsp_host_is_system_off(void);
bool bsp_host_ladder_power_state(void);
void bsp_host_set_fn_button(bool pressed);
#endif

#endif /* BSP_SP1_H */
