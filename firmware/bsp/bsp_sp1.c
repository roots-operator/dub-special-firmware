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

static volatile uint32_t s_rtc_last_cnt = 0U;
static volatile uint32_t s_rtc_frac = 0U;
static volatile bool s_use_systick = false;

void SysTick_Handler(void) {
    if (s_use_systick) {
        s_millis++;
    }
}

void RTC1_IRQHandler(void) {
    if (NRF_RTC1->EVENTS_TICK != 0UL) {
        NRF_RTC1->EVENTS_TICK = 0UL;
        (void)NRF_RTC1->EVENTS_TICK;
    }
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

    /* 5. Enable DWT CYCCNT early for deterministic microsecond delays */
    CoreDebug->DEMCR |= (1UL << 24); /* TRCENA */
    DWT->CYCCNT = 0UL;
    DWT->CTRL |= 1UL;

    /* 6. Explicitly request system LFCLK (RC) if LFCLKRUN==0 even when WDT already
     *    forced private LFRC on (LFCLKSTAT bit 16 can read 1 while LFCLKRUN==0,
     *    leaving RTC1 unclocked per nRF52840 PS 6.36.1). Never call TASKS_LFCLKSTOP. */
    if ((NRF_CLOCK->LFCLKRUN & 1UL) == 0UL) {
        NRF_CLOCK->LFCLKSRC = CLOCK_LFCLKSRC_SRC_RC;
        NRF_CLOCK->EVENTS_LFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_LFCLKSTART = 1UL;
        for (uint32_t w = 0U; w < 100U && NRF_CLOCK->EVENTS_LFCLKSTARTED == 0UL; w++) {
            bsp_delay_us(100U);
        }
    }

    /* 7. Disable SysTick and drive bsp_millis() from LFCLK-backed RTC1 @ 1,024 Hz
     *    (PRESCALER = 31 -> 32,768 / 32 = 1,024 Hz; keeps running during __WFI()).
     *    nRF52840 PS 6.22.4 / 6.22.8: STOP and CLEAR require up to 46 us to sync
     *    into the 32.768 kHz LFCLK domain; wait > 3 LFCLK ticks after each. */
    SysTick->CTRL = 0UL;
    SysTick->VAL  = 0UL;
    NRF_RTC1->TASKS_STOP = 1UL;
    bsp_delay_us(100U);
    NRF_RTC1->TASKS_CLEAR = 1UL;
    bsp_delay_us(100U);
    NRF_RTC1->PRESCALER = 31UL;
    NRF_RTC1->EVENTS_TICK = 0UL;
    (void)NRF_RTC1->EVENTS_TICK;
    NRF_RTC1->EVTENCLR = 0xFFFFFFFFUL;
    NRF_RTC1->EVTENSET = 1UL;
    NRF_RTC1->INTENCLR = 0xFFFFFFFFUL;
    NRF_RTC1->INTENSET = 1UL; /* TICK interrupt wakes __WFI() every ~0.976 ms */
    s_rtc_last_cnt = 0U;
    s_rtc_frac = 0U;
    s_millis = 0U;
    s_use_systick = false;
    NVIC_ClearPendingIRQ(RTC1_IRQn);
    NVIC_SetPriority(RTC1_IRQn, 7U);
    NVIC_EnableIRQ(RTC1_IRQn);
    NRF_RTC1->TASKS_START = 1UL;
    bsp_delay_us(100U);
    __enable_irq();

    /* Boot self-verify: confirm RTC1 COUNTER advances within 6 ms, else fall back to SysTick */
    for (uint32_t w = 0U; w < 60U && (NRF_RTC1->COUNTER & 0x00FFFFFFUL) == 0UL; w++) {
        bsp_delay_us(100U);
    }
    if ((NRF_RTC1->COUNTER & 0x00FFFFFFUL) == 0UL) {
        s_use_systick = true;
        NVIC_DisableIRQ(RTC1_IRQn);
        SysTick->LOAD = (64000000UL / 1000UL) - 1UL;
        SysTick->VAL  = 0UL;
        SysTick->CTRL = 7UL;
        hal_diag_log_kv("RTC1 fb", (NRF_CLOCK->LFCLKSTAT & 0xFFFF0003UL) |
                                   ((NRF_CLOCK->LFCLKRUN & 1UL) << 8));
    }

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
    NRF_RTC1->INTENCLR = 0xFFFFFFFFUL;
    NRF_RTC1->TASKS_STOP = 1UL;
    NVIC_DisableIRQ(RTC1_IRQn);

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
    if (s_use_systick) {
        return s_millis;
    }
    const uint32_t cnt = NRF_RTC1->COUNTER & 0x00FFFFFFUL;
    uint32_t prim = 0U;
    if (__get_IPSR() == 0U) {
        prim = __get_PRIMASK();
        __disable_irq();
    }
    const uint32_t last = s_rtc_last_cnt;
    const uint32_t frac = s_rtc_frac;
    const uint32_t ms   = s_millis;
    const uint32_t delta = (cnt - last) & 0x00FFFFFFUL;
    uint32_t out_ms = ms;
    if (delta != 0U) {
        const uint32_t total = delta * 125U + frac;
        const uint32_t ms_add = total >> 7; /* exact 1000 / 1024 = 125 / 128 conversion */
        out_ms = ms + ms_add;
        if (__get_IPSR() == 0U) {
            /* Main thread only: atomic advance with zero drift & no ISR torn read */
            s_rtc_last_cnt = cnt;
            s_rtc_frac = total & 127U;
            s_millis = out_ms;
        }
    }
    if (__get_IPSR() == 0U) {
        __set_PRIMASK(prim);
    }
    return out_ms;
}

bool bsp_rtc_is_active(void) {
    return !s_use_systick;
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

bool bsp_rtc_is_active(void) {
    return true;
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
