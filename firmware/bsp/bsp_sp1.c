/*
 * dub+special SP-1 Board Support Package (BSP)
 * Clean-room bare-metal nRF52840 initialization & power management.
 *
 * SPDX-License-Identifier: MIT
 */

#include "bsp_sp1.h"
#include "../hal/hal_diag.h"

static volatile uint32_t s_millis = 0;

#ifndef DUBSPECIAL_HOST_TEST

void SysTick_Handler(void) {
    s_millis++;
}

void bsp_gpio_cfg_output(uint32_t pin, bool initial_high) {
    NRF_GPIO_Type *port = bsp_gpio_port(pin);
    uint32_t bit = 1UL << SP1_PIN_NUM(pin);
    if (initial_high) {
        port->OUTSET = bit;
    } else {
        port->OUTCLR = bit;
    }
    port->PIN_CNF[SP1_PIN_NUM(pin)] =
        GPIO_PIN_CNF_DIR_Output |
        GPIO_PIN_CNF_INPUT_Disconn |
        GPIO_PIN_CNF_PULL_Disabled |
        GPIO_PIN_CNF_DRIVE_S0S1 |
        GPIO_PIN_CNF_SENSE_Disabled;
}

void bsp_gpio_cfg_input(uint32_t pin, uint32_t pull_cnf) {
    NRF_GPIO_Type *port = bsp_gpio_port(pin);
    port->PIN_CNF[SP1_PIN_NUM(pin)] =
        GPIO_PIN_CNF_DIR_Input |
        GPIO_PIN_CNF_INPUT_Connect |
        pull_cnf |
        GPIO_PIN_CNF_DRIVE_S0S1 |
        GPIO_PIN_CNF_SENSE_Disabled;
}

void bsp_gpio_write(uint32_t pin, bool high) {
    NRF_GPIO_Type *port = bsp_gpio_port(pin);
    uint32_t bit = 1UL << SP1_PIN_NUM(pin);
    if (high) {
        port->OUTSET = bit;
    } else {
        port->OUTCLR = bit;
    }
}

bool bsp_gpio_read(uint32_t pin) {
    NRF_GPIO_Type *port = bsp_gpio_port(pin);
    return (port->IN & (1UL << SP1_PIN_NUM(pin))) != 0U;
}

static void bsp_ensure_nfct_pins_as_gpio(void) {
    /* Clear NFCPINS bit 0 (PROTECT = 0) ONLY if currently set, then reset once.
     * Avoids emitting a .uicr loadable section into the binary. */
    if ((NRF_UICR->NFCPINS & 1UL) != 0UL) {
        while (NRF_NVMC->READY == 0UL) {}
        NRF_NVMC->CONFIG = NVMC_CONFIG_WEN;
        while (NRF_NVMC->READY == 0UL) {}
        NRF_UICR->NFCPINS = 0xFFFFFFFEUL;
        while (NRF_NVMC->READY == 0UL) {}
        NRF_NVMC->CONFIG = NVMC_CONFIG_REN;
        while (NRF_NVMC->READY == 0UL) {}
        NVIC_SystemReset();
    }
}

void bsp_wdt_feed(void) {
    for (uint32_t ch = 0U; ch < 8U; ch++) {
        NRF_WDT->RR[ch] = WDT_RR_RELOAD;
    }
}

static void bsp_ensure_wdt_started(void) {
    /* Idempotent 8-second hardware WDT backstop (matches feldd/sp1-midi BIG FIVE contract).
     * If bootloader already started WDT, leave its config untouched and just feed RR[]. */
    if ((NRF_WDT->RUNSTATUS & 1UL) != 0UL) {
        bsp_wdt_feed();
        return;
    }
    NRF_WDT->CONFIG = 1UL;                   /* Keep counting in CPU sleep */
    NRF_WDT->CRV    = (8UL * 32768UL) - 1UL; /* ~8 s @ 32.768 kHz LFCLK */
    NRF_WDT->RREN   = 1UL;                   /* Enable reload channel 0 */
    NRF_WDT->TASKS_START = 1UL;
    bsp_wdt_feed();
}

void bsp_early_init(void) {
    /* 0. Capture RESETREAS for diagnostics BEFORE clearing, then guarantee WDT backstop */
    uint32_t resetreas = NRF_POWER->RESETREAS;
    NRF_POWER->RESETREAS = 0xFFFFFFFFUL;
    NRF_POWER->GPREGRET  = 0UL;
    hal_diag_early_boot(resetreas);
    bsp_ensure_wdt_started();

    /* 1. Enable Cortex-M4F FPU (CP10 + CP11 full access) */
    SCB->CPACR |= (0xFUL << 20);
    __DSB();
    __ISB();

    /* 1a. Enable Cortex-M4F hardware Flush-to-Zero (FZ) & Default-NaN (DN) */
    uint32_t fpscr;
    __asm volatile ("vmrs %0, fpscr" : "=r" (fpscr));
    fpscr |= (1UL << 24) | (1UL << 25);
    __asm volatile ("vmsr fpscr, %0" :: "r" (fpscr));

    /* 1b. Enable nRF52840 2 KB Flash instruction cache (huge speedup for DSP @ 64 MHz) */
    NRF_NVMC->ICACHECNF = 1UL; /* CACHEEN = 1 */
    __DSB();
    __ISB();

    /* 2. Leave DC/DC stage-1 at safe LDO default (neither marisko nor feldd enables DCDCEN) */
    /* 2b. Clear leftover bootloader NVIC enables/pending bits & BASEPRI */
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }
    __asm volatile ("msr basepri, %0" :: "r" (0UL) : "memory");

    /* 3. Ensure P0.09 (TAS2505_RESET) and P0.10 (BT_RESET) act as normal GPIOs */
    bsp_ensure_nfct_pins_as_gpio();

    /* 4. Ensure 64 MHz HFXO is running (never stop bootloader-owned clocks; bounded wait) */
    if ((NRF_CLOCK->HFCLKSTAT & ((1UL << 16) | 1UL)) != ((1UL << 16) | 1UL)) {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_HFCLKSTART = 1UL;
        for (uint32_t g = 200000UL; NRF_CLOCK->EVENTS_HFCLKSTARTED == 0UL && g > 0UL; g--) {}
    }

    /* 5. Ensure LFCLK is running WITHOUT calling TASKS_LFCLKSTOP (WDT locks LFCLK ON!) */
    if ((NRF_CLOCK->LFCLKSTAT & (1UL << 16)) == 0UL) {
        NRF_CLOCK->LFCLKSRC = CLOCK_LFCLKSRC_SRC_RC;
        NRF_CLOCK->EVENTS_LFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_LFCLKSTART = 1UL;
        for (uint32_t g = 200000UL; NRF_CLOCK->EVENTS_LFCLKSTARTED == 0UL && g > 0UL; g--) {}
    }

    /* 6. Enable DWT CYCCNT for microsecond delays */
    CoreDebug->DEMCR |= (1UL << 24); /* TRCENA */
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= 1UL;

    /* 7. Configure SysTick for 1 ms tick @ 64 MHz and enable global IRQs */
    SysTick->LOAD = (64000000UL / 1000UL) - 1UL;
    SysTick->VAL  = 0UL;
    SysTick->CTRL = (1UL << 2) | (1UL << 1) | (1UL << 0); /* CLKSOURCE | TICKINT | ENABLE */
    __enable_irq();

    /* 8. Safe hardware pin defaults */
    /* P1.10 (LADDER_PWR) MUST use H0H1 high-drive (~10 mA) so pressing low-R rungs
     * (Play/Vol+) does not sag the shared fader/button ladder reference rail. */
    bsp_gpio_cfg_output(SP1_PIN_LADDER_PWR, false);
    bsp_gpio_port(SP1_PIN_LADDER_PWR)->PIN_CNF[SP1_PIN_NUM(SP1_PIN_LADDER_PWR)] =
        GPIO_PIN_CNF_DIR_Output |
        GPIO_PIN_CNF_INPUT_Disconn |
        GPIO_PIN_CNF_PULL_Disabled |
        GPIO_PIN_CNF_DRIVE_H0H1 |
        GPIO_PIN_CNF_SENSE_Disabled;
    bsp_gpio_cfg_output(SP1_PIN_OSC_EN, false);
    bsp_gpio_cfg_output(SP1_PIN_CS42_RESET, false);
    bsp_gpio_cfg_output(SP1_PIN_TAS2505_RESET, false);
    bsp_gpio_cfg_output(SP1_PIN_BT_RESET, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_VCCQ_EN, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_RST, false);
    /* Ring PNP current source is active-LOW; keep HIGH (disabled) by default */
    bsp_gpio_cfg_output(SP1_PIN_TRS_MIDI_RING, true);
    bsp_gpio_cfg_input(SP1_PIN_BTN_FN, GPIO_PIN_CNF_PULL_Pullup);
}

void bsp_ladder_power(bool enable) {
    bsp_gpio_write(SP1_PIN_LADDER_PWR, enable);
}

static void bsp_stop_pwm(NRF_PWM_Type *pwm) {
    pwm->EVENTS_STOPPED = 0UL;
    pwm->TASKS_STOP = 1UL;
    for (uint32_t g = 50000UL; pwm->EVENTS_STOPPED == 0UL && g > 0UL; g--) {}
    pwm->ENABLE = 0UL;
}

void bsp_system_off(void) {
    /* Disable USB pull-up, audio, SAADC, UARTs, and PWM cleanly to minimize sleep current */
    NRF_USBD->USBPULLUP = 0UL;
    NRF_USBD->INTENCLR = 0xFFFFFFFFUL;
    NRF_USBD->ENABLE = 0UL;
    NRF_I2S->ENABLE = 0UL;
    NRF_SAADC->ENABLE = 0UL;
    NRF_TWIM0->ENABLE = 0UL;
    NRF_UARTE0->ENABLE = 0UL;
    NRF_UARTE1->ENABLE = 0UL;
    NRF_SPIM3->ENABLE = 0UL;

    /* Stop PWM2/PWM3 and park all 8 LED pins LOW (GPIO state persists in SYSTEM_OFF) */
    bsp_stop_pwm(NRF_PWM2);
    bsp_stop_pwm(NRF_PWM3);
    bsp_gpio_cfg_output(SP1_PIN_LED_TRACK_1, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_TRACK_2, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_TRACK_3, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_TRACK_4, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_PLAY_1, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_PLAY_2, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_PLAY_3, false);
    bsp_gpio_cfg_output(SP1_PIN_LED_PLAY_4, false);

    /* Quiesce external rails & analog ladders (keep CHG_NCE LOW so USB still charges) */
    bsp_gpio_write(SP1_PIN_LADDER_PWR, false);
    bsp_gpio_write(SP1_PIN_OSC_EN, false);
    bsp_gpio_write(SP1_PIN_CS42_RESET, false);
    bsp_gpio_write(SP1_PIN_TAS2505_RESET, false);
    bsp_gpio_write(SP1_PIN_BT_RESET, false);
    /* Contention-free eMMC ESD-safe pin-park: RST LOW tri-states card before parking bus LOW */
    bsp_gpio_write(SP1_PIN_EMMC_RST, false);
    bsp_delay_us(50U);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CLK, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_CMD, false);
    bsp_gpio_cfg_output(SP1_PIN_EMMC_DAT0, false);
    bsp_gpio_write(SP1_PIN_EMMC_VCCQ_EN, false);
    bsp_gpio_write(SP1_PIN_TRS_MIDI_RING, true);
    bsp_gpio_write(SP1_PIN_CHG_NCE, false);

    /* Wait for BTN_FN release so we don't immediately wake on current press */
    while (!bsp_gpio_read(SP1_PIN_BTN_FN)) {
        bsp_wdt_feed();
        bsp_delay_ms(20);
    }
    bsp_delay_ms(60);

    /* Configure P0.27 (BTN_FN) SENSE LOW as SYSTEM_OFF wake source */
    NRF_P0->PIN_CNF[SP1_PIN_NUM(SP1_PIN_BTN_FN)] =
        GPIO_PIN_CNF_DIR_Input |
        GPIO_PIN_CNF_INPUT_Connect |
        GPIO_PIN_CNF_PULL_Pullup |
        GPIO_PIN_CNF_SENSE_Low;

    /* Clear latched GPIO wake flags & reset reasons so SYSTEM_OFF stays asleep */
    NRF_P0->LATCH = 0xFFFFFFFFUL;
    NRF_P1->LATCH = 0xFFFFFFFFUL;
    NRF_POWER->RESETREAS = 0xFFFFFFFFUL;
    __DSB();
    NRF_POWER->SYSTEMOFF = 1UL;
    __DSB();
    for (;;) {
        __WFE();
    }
}

void bsp_enter_dfu(void) {
    NRF_POWER->GPREGRET = 0x57UL;
    __DSB();
    NVIC_SystemReset();
    for (;;) {}
}

void bsp_delay_us(uint32_t us) {
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = us * 64UL;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles) {
        __NOP();
    }
}

void bsp_delay_ms(uint32_t ms) {
    /* Deadlock-proof DWT delay (works even if SysTick/IRQs are masked) */
    for (uint32_t i = 0U; i < ms; i++) {
        bsp_delay_us(1000U);
        if ((i & 0x0FU) == 0x0FU) {
            bsp_wdt_feed();
        }
    }
}

uint32_t bsp_millis(void) {
    return s_millis;
}

#if defined(__arm__)
__attribute__((optimize("no-tree-loop-distribute-patterns")))
void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if ((((uintptr_t)d ^ (uintptr_t)s) & 3U) == 0U && n >= 16U) {
        while (((uintptr_t)d & 3U) != 0U) {
            *d++ = *s++;
            n--;
        }
        uint32_t *dw = (uint32_t *)(void *)d;
        const uint32_t *sw = (const uint32_t *)(const void *)s;
        while (n >= 16U) {
            dw[0] = sw[0];
            dw[1] = sw[1];
            dw[2] = sw[2];
            dw[3] = sw[3];
            dw += 4;
            sw += 4;
            n -= 16U;
        }
        while (n >= 4U) {
            *dw++ = *sw++;
            n -= 4U;
        }
        d = (uint8_t *)dw;
        s = (const uint8_t *)sw;
    }
    while (n > 0U) {
        *d++ = *s++;
        n--;
    }
    return dst;
}

__attribute__((optimize("no-tree-loop-distribute-patterns")))
void *memset(void *dst, int c, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    uint8_t b = (uint8_t)c;
    if (n >= 16U) {
        while (((uintptr_t)d & 3U) != 0U) {
            *d++ = b;
            n--;
        }
        uint32_t w = (uint32_t)b;
        w |= w << 8;
        w |= w << 16;
        uint32_t *dw = (uint32_t *)(void *)d;
        while (n >= 16U) {
            dw[0] = w;
            dw[1] = w;
            dw[2] = w;
            dw[3] = w;
            dw += 4;
            n -= 16U;
        }
        while (n >= 4U) {
            *dw++ = w;
            n -= 4U;
        }
        d = (uint8_t *)dw;
    }
    while (n > 0U) {
        *d++ = b;
        n--;
    }
    return dst;
}
#endif

#else /* DUBSPECIAL_HOST_TEST */

static bool s_host_ladder_pwr = false;
static bool s_host_system_off = false;
static bool s_host_fn_pressed = false;
static uint8_t s_host_gpio_state[64];

void bsp_gpio_cfg_output(uint32_t pin, bool initial_high) {
    if (pin < 64U) {
        s_host_gpio_state[pin] = initial_high ? 1U : 0U;
    }
}

void bsp_gpio_cfg_input(uint32_t pin, uint32_t pull_cnf) {
    (void)pin;
    (void)pull_cnf;
}

void bsp_gpio_write(uint32_t pin, bool high) {
    if (pin < 64U) {
        s_host_gpio_state[pin] = high ? 1U : 0U;
    }
}

bool bsp_gpio_read(uint32_t pin) {
    if (pin == SP1_PIN_BTN_FN) {
        return !s_host_fn_pressed; /* Active-LOW */
    }
    if (pin < 64U) {
        return s_host_gpio_state[pin] != 0U;
    }
    return false;
}

void bsp_wdt_feed(void) {
}

void bsp_early_init(void) {
    s_host_system_off = false;
    s_host_ladder_pwr = false;
    bsp_gpio_cfg_output(SP1_PIN_TRS_MIDI_RING, true);
}

void bsp_ladder_power(bool enable) {
    s_host_ladder_pwr = enable;
    bsp_gpio_write(SP1_PIN_LADDER_PWR, enable);
}

void bsp_system_off(void) {
    s_host_ladder_pwr = false;
    s_host_system_off = true;
}

void bsp_enter_dfu(void) {
    s_host_ladder_pwr = false;
}

void bsp_delay_us(uint32_t us) {
    (void)us;
}

void bsp_delay_ms(uint32_t ms) {
    s_millis += ms;
}

uint32_t bsp_millis(void) {
    return s_millis;
}

void bsp_host_advance_millis(uint32_t delta_ms) {
    s_millis += delta_ms;
}

bool bsp_host_is_system_off(void) {
    return s_host_system_off;
}

bool bsp_host_ladder_power_state(void) {
    return s_host_ladder_pwr;
}

void bsp_host_set_fn_button(bool pressed) {
    s_host_fn_pressed = pressed;
}

#endif /* DUBSPECIAL_HOST_TEST */
