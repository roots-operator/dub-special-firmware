/*
 * Clean-room Cortex-M4F startup & vector table for nRF52840 (dub+special SP-1).
 * Vector table is placed at 0x00020000 (.isr_vector).
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include <stdint.h>
#include "nrf52840_regs.h"
#include "bsp_sp1.h"

extern uint32_t __StackTop;
extern uint32_t _sidata;
extern uint32_t _sdata;
extern uint32_t _edata;
extern uint32_t _sbss;
extern uint32_t _ebss;

extern int main(void);
extern void hal_diag_fault_handler(const uint32_t *stacked_frame, uint32_t ipsr) __attribute__((noreturn));
extern void hal_diag_record_unhandled_irq(uint32_t ipsr);

void Reset_Handler(void) __attribute__((noreturn));
void Default_Handler(void) __attribute__((weak));

__attribute__((naked)) static void Fault_Trampoline(void) {
    __asm volatile (
        "tst lr, #4                 \n"
        "ite eq                     \n"
        "mrseq r0, msp              \n"
        "mrsne r0, psp              \n"
        "mrs r1, ipsr               \n"
        "b hal_diag_fault_handler   \n"
    );
}

void Default_Handler(void) {
    uint32_t ipsr = 0UL;
    __asm volatile ("mrs %0, ipsr" : "=r" (ipsr));
    hal_diag_record_unhandled_irq(ipsr);
    __DSB();
    NVIC_SystemReset();
    for (;;) {
        __WFI();
    }
}

#define WEAK_ALIAS  __attribute__((weak, alias("Default_Handler")))
#define FAULT_ALIAS __attribute__((weak, alias("Fault_Trampoline")))

/* Core Cortex-M4F Exceptions */
void NMI_Handler(void) WEAK_ALIAS;
void HardFault_Handler(void) FAULT_ALIAS;
void MemManage_Handler(void) FAULT_ALIAS;
void BusFault_Handler(void) FAULT_ALIAS;
void UsageFault_Handler(void) FAULT_ALIAS;
void SVC_Handler(void) WEAK_ALIAS;
void DebugMon_Handler(void) WEAK_ALIAS;
void PendSV_Handler(void) WEAK_ALIAS;
void SysTick_Handler(void) WEAK_ALIAS;

/* nRF52840 External Interrupts (0..47) */
void POWER_CLOCK_IRQHandler(void) WEAK_ALIAS;
void RADIO_IRQHandler(void) WEAK_ALIAS;
void UARTE0_UART0_IRQHandler(void) WEAK_ALIAS;
void SPIM0_TWIM0_IRQHandler(void) WEAK_ALIAS;
void SPIM1_TWIM1_IRQHandler(void) WEAK_ALIAS;
void NFCT_IRQHandler(void) WEAK_ALIAS;
void GPIOTE_IRQHandler(void) WEAK_ALIAS;
void SAADC_IRQHandler(void) WEAK_ALIAS;
void TIMER0_IRQHandler(void) WEAK_ALIAS;
void TIMER1_IRQHandler(void) WEAK_ALIAS;
void TIMER2_IRQHandler(void) WEAK_ALIAS;
void RTC0_IRQHandler(void) WEAK_ALIAS;
void TEMP_IRQHandler(void) WEAK_ALIAS;
void RNG_IRQHandler(void) WEAK_ALIAS;
void ECB_IRQHandler(void) WEAK_ALIAS;
void CCM_AAR_IRQHandler(void) WEAK_ALIAS;
void WDT_IRQHandler(void) WEAK_ALIAS;
void RTC1_IRQHandler(void) WEAK_ALIAS;
void QDEC_IRQHandler(void) WEAK_ALIAS;
void COMP_LPCOMP_IRQHandler(void) WEAK_ALIAS;
void SWI0_EGU0_IRQHandler(void) WEAK_ALIAS;
void SWI1_EGU1_IRQHandler(void) WEAK_ALIAS;
void SWI2_EGU2_IRQHandler(void) WEAK_ALIAS;
void SWI3_EGU3_IRQHandler(void) WEAK_ALIAS;
void SWI4_EGU4_IRQHandler(void) WEAK_ALIAS;
void SWI5_EGU5_IRQHandler(void) WEAK_ALIAS;
void TIMER3_IRQHandler(void) WEAK_ALIAS;
void TIMER4_IRQHandler(void) WEAK_ALIAS;
void PWM0_IRQHandler(void) WEAK_ALIAS;
void PDM_IRQHandler(void) WEAK_ALIAS;
void MWU_IRQHandler(void) WEAK_ALIAS;
void PWM1_IRQHandler(void) WEAK_ALIAS;
void PWM2_IRQHandler(void) WEAK_ALIAS;
void SPIM2_IRQHandler(void) WEAK_ALIAS;
void RTC2_IRQHandler(void) WEAK_ALIAS;
void I2S_IRQHandler(void) WEAK_ALIAS;
void FPU_IRQHandler(void) WEAK_ALIAS;
void USBD_IRQHandler(void) WEAK_ALIAS;
void UARTE1_IRQHandler(void) WEAK_ALIAS;
void QSPI_IRQHandler(void) WEAK_ALIAS;
void CRYPTOCELL_IRQHandler(void) WEAK_ALIAS;
void PWM3_IRQHandler(void) WEAK_ALIAS;
void SPIM3_IRQHandler(void) WEAK_ALIAS;

typedef void (*isr_fn_t)(void);

__attribute__((section(".isr_vector"), used))
const isr_fn_t g_isr_vector[] = {
    (isr_fn_t)&__StackTop,
    Reset_Handler,
    NMI_Handler,
    HardFault_Handler,
    MemManage_Handler,
    BusFault_Handler,
    UsageFault_Handler,
    0, 0, 0, 0,
    SVC_Handler,
    DebugMon_Handler,
    0,
    PendSV_Handler,
    SysTick_Handler,
    /* External IRQs 0..47 */
    POWER_CLOCK_IRQHandler,   /* 0 */
    RADIO_IRQHandler,         /* 1 */
    UARTE0_UART0_IRQHandler,  /* 2 */
    SPIM0_TWIM0_IRQHandler,   /* 3 */
    SPIM1_TWIM1_IRQHandler,   /* 4 */
    NFCT_IRQHandler,          /* 5 */
    GPIOTE_IRQHandler,        /* 6 */
    SAADC_IRQHandler,         /* 7 */
    TIMER0_IRQHandler,        /* 8 */
    TIMER1_IRQHandler,        /* 9 */
    TIMER2_IRQHandler,        /* 10 */
    RTC0_IRQHandler,          /* 11 */
    TEMP_IRQHandler,          /* 12 */
    RNG_IRQHandler,           /* 13 */
    ECB_IRQHandler,           /* 14 */
    CCM_AAR_IRQHandler,       /* 15 */
    WDT_IRQHandler,           /* 16 */
    RTC1_IRQHandler,          /* 17 */
    QDEC_IRQHandler,          /* 18 */
    COMP_LPCOMP_IRQHandler,   /* 19 */
    SWI0_EGU0_IRQHandler,     /* 20 */
    SWI1_EGU1_IRQHandler,     /* 21 */
    SWI2_EGU2_IRQHandler,     /* 22 */
    SWI3_EGU3_IRQHandler,     /* 23 */
    SWI4_EGU4_IRQHandler,     /* 24 */
    SWI5_EGU5_IRQHandler,     /* 25 */
    TIMER3_IRQHandler,        /* 26 */
    TIMER4_IRQHandler,        /* 27 */
    PWM0_IRQHandler,          /* 28 */
    PDM_IRQHandler,           /* 29 */
    0,                        /* 30 */
    0,                        /* 31 */
    MWU_IRQHandler,           /* 32 */
    PWM1_IRQHandler,          /* 33 */
    PWM2_IRQHandler,          /* 34 */
    SPIM2_IRQHandler,         /* 35 */
    RTC2_IRQHandler,          /* 36 */
    I2S_IRQHandler,           /* 37 */
    FPU_IRQHandler,           /* 38 */
    USBD_IRQHandler,          /* 39 */
    UARTE1_IRQHandler,        /* 40 */
    QSPI_IRQHandler,          /* 41 */
    CRYPTOCELL_IRQHandler,    /* 42 */
    0,                        /* 43 */
    0,                        /* 44 */
    PWM3_IRQHandler,          /* 45 */
    0,                        /* 46 */
    SPIM3_IRQHandler          /* 47 */
};

void Reset_Handler(void) {
    /* Sanitize bootloader handoff BEFORE copying .data/.bss:
     * mask IRQs, clear leftover NVIC enables/pending bits and SysTick,
     * and guarantee the 8 s hardware WDT backstop is active immediately. */
    __disable_irq();
    SysTick->CTRL = 0UL;
    for (uint32_t i = 0U; i < 8U; i++) {
        NVIC->ICER[i] = 0xFFFFFFFFUL;
        NVIC->ICPR[i] = 0xFFFFFFFFUL;
    }
    if ((NRF_WDT->RUNSTATUS & 1UL) == 0UL) {
        NRF_WDT->CONFIG = 1UL;                   /* Keep counting in CPU sleep */
        NRF_WDT->CRV    = (8UL * 32768UL) - 1UL; /* ~8 s @ 32.768 kHz LFCLK */
        NRF_WDT->RREN   = 1UL;                   /* Enable reload channel 0 */
        NRF_WDT->TASKS_START = 1UL;
    }
    for (uint32_t ch = 0U; ch < 8U; ch++) {
        NRF_WDT->RR[ch] = WDT_RR_RELOAD;
    }

    /* Ensure VTOR points to our vector table at 0x00020000 */
    SCB->VTOR = (uint32_t)g_isr_vector;
    __DSB();
    __ISB();

    /* Copy .data from FLASH to RAM */
    uint32_t *src = &_sidata;
    uint32_t *dst = &_sdata;
    while (dst < &_edata) {
        *dst++ = *src++;
    }

    /* Zero .bss */
    uint32_t *bss = &_sbss;
    while (bss < &_ebss) {
        *bss++ = 0U;
    }

    /* Enable FPU early before any float code runs */
    SCB->CPACR |= (0xFUL << 20);
    __DSB();
    __ISB();

    bsp_early_init();

    (void)main();
    for (;;) {
        __WFI();
    }
}
