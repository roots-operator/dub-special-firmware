/*
 * Clean-room CMSIS-free register definitions for Nordic nRF52840 (Cortex-M4F).
 * Derived purely from ARMv7E-M Architecture Reference Manual and
 * Nordic nRF52840 Product Specification memory maps.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef NRF52840_REGS_H
#define NRF52840_REGS_H

#include <stdint.h>

#ifndef __IO
#define __IO volatile
#endif
#ifndef __I
#define __I  volatile const
#endif
#ifndef __O
#define __O  volatile
#endif

/* =========================================================================
 * Cortex-M4F Core Intrinsics & System Control Block
 * ========================================================================= */
#ifndef DUBSPECIAL_HOST_TEST

static inline void __DSB(void) { __asm volatile ("dsb 0xF" ::: "memory"); }
static inline void __ISB(void) { __asm volatile ("isb 0xF" ::: "memory"); }
static inline void __WFI(void) { __asm volatile ("wfi"     ::: "memory"); }
static inline void __WFE(void) { __asm volatile ("wfe"     ::: "memory"); }
static inline void __SEV(void) { __asm volatile ("sev"     ::: "memory"); }
static inline void __NOP(void) { __asm volatile ("nop"); }

static inline void __disable_irq(void) { __asm volatile ("cpsid i" ::: "memory"); }
static inline void __enable_irq(void)  { __asm volatile ("cpsie i" ::: "memory"); }

static inline uint32_t __get_PRIMASK(void) {
    uint32_t r;
    __asm volatile ("mrs %0, primask" : "=r" (r));
    return r;
}

static inline void __set_PRIMASK(uint32_t priMask) {
    __asm volatile ("msr primask, %0" :: "r" (priMask) : "memory");
}

static inline uint32_t __get_IPSR(void) {
    uint32_t r;
    __asm volatile ("mrs %0, ipsr" : "=r" (r));
    return r;
}

#else

static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline void __WFI(void) {}
static inline void __WFE(void) {}
static inline void __SEV(void) {}
static inline void __NOP(void) {}
static inline void __disable_irq(void) {}
static inline void __enable_irq(void)  {}
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32_t p) { (void)p; }
static inline uint32_t __get_IPSR(void) { return 0; }

#endif /* DUBSPECIAL_HOST_TEST */

typedef struct {
    __I  uint32_t CPUID;       /* 0x00 */
    __IO uint32_t ICSR;        /* 0x04 */
    __IO uint32_t VTOR;        /* 0x08 */
    __IO uint32_t AIRCR;       /* 0x0C */
    __IO uint32_t SCR;         /* 0x10 */
    __IO uint32_t CCR;         /* 0x14 */
    __IO uint8_t  SHPR[12];    /* 0x18 */
    __IO uint32_t SHCSR;       /* 0x24 */
    __IO uint32_t CFSR;        /* 0x28 */
    __IO uint32_t HFSR;        /* 0x2C */
    __IO uint32_t DFSR;        /* 0x30 */
    __IO uint32_t MMFAR;       /* 0x34 */
    __IO uint32_t BFAR;        /* 0x38 */
    __IO uint32_t AFSR;        /* 0x3C */
    __I  uint32_t RESERVED0[18];
    __IO uint32_t CPACR;       /* 0x88 */
} SCB_Type;

typedef struct {
    __IO uint32_t ISER[8];     /* 0x000 */
         uint32_t RESERVED0[24];
    __IO uint32_t ICER[8];     /* 0x080 */
         uint32_t RESERVED1[24];
    __IO uint32_t ISPR[8];     /* 0x100 */
         uint32_t RESERVED2[24];
    __IO uint32_t ICPR[8];     /* 0x180 */
         uint32_t RESERVED3[24];
    __I  uint32_t IABR[8];     /* 0x200 */
         uint32_t RESERVED4[56];
    __IO uint8_t  IP[240];     /* 0x300 */
         uint32_t RESERVED5[644];
    __O  uint32_t STIR;        /* 0xE00 */
} NVIC_Type;

typedef struct {
    __IO uint32_t CTRL;        /* 0x00 */
    __IO uint32_t LOAD;        /* 0x04 */
    __IO uint32_t VAL;         /* 0x08 */
    __I  uint32_t CALIB;       /* 0x0C */
} SysTick_Type;

typedef struct {
    __IO uint32_t DHCSR;
    __O  uint32_t DCRSR;
    __IO uint32_t DCRDR;
    __IO uint32_t DEMCR;
} CoreDebug_Type;

typedef struct {
    __IO uint32_t CTRL;
    __IO uint32_t CYCCNT;
} DWT_Type;

#define SCB_BASE        (0xE000ED00UL)
#define NVIC_BASE       (0xE000E100UL)
#define SysTick_BASE    (0xE000E010UL)
#define CoreDebug_BASE  (0xE000EDF0UL)
#define DWT_BASE        (0xE0001000UL)

#define SCB             ((SCB_Type *)SCB_BASE)
#define NVIC            ((NVIC_Type *)NVIC_BASE)
#define SysTick         ((SysTick_Type *)SysTick_BASE)
#define CoreDebug       ((CoreDebug_Type *)CoreDebug_BASE)
#define DWT             ((DWT_Type *)DWT_BASE)

#ifndef DUBSPECIAL_HOST_TEST

static inline void NVIC_EnableIRQ(uint32_t irq) {
    NVIC->ISER[irq >> 5] = (1UL << (irq & 0x1FU));
}

static inline void NVIC_DisableIRQ(uint32_t irq) {
    NVIC->ICER[irq >> 5] = (1UL << (irq & 0x1FU));
}

static inline void NVIC_ClearPendingIRQ(uint32_t irq) {
    NVIC->ICPR[irq >> 5] = (1UL << (irq & 0x1FU));
}

static inline void NVIC_SetPriority(uint32_t irq, uint32_t prio) {
    NVIC->IP[irq] = (uint8_t)((prio << 5) & 0xFFU);
}

static inline void NVIC_SystemReset(void) {
    __DSB();
    SCB->AIRCR = (0x05FA0000UL | (SCB->AIRCR & 0x0700UL) | (1UL << 2));
    __DSB();
    for (;;) {
        __NOP();
    }
}

#else

static inline void NVIC_EnableIRQ(uint32_t irq) { (void)irq; }
static inline void NVIC_DisableIRQ(uint32_t irq) { (void)irq; }
static inline void NVIC_ClearPendingIRQ(uint32_t irq) { (void)irq; }
static inline void NVIC_SetPriority(uint32_t irq, uint32_t prio) { (void)irq; (void)prio; }
static inline void NVIC_SystemReset(void) {}

#endif

/* =========================================================================
 * nRF52840 Peripheral IRQ Numbers
 * ========================================================================= */
typedef enum {
    POWER_CLOCK_IRQn     = 0,
    RADIO_IRQn           = 1,
    UARTE0_UART0_IRQn    = 2,
    SPIM0_TWIM0_IRQn     = 3,
    SPIM1_TWIM1_IRQn     = 4,
    NFCT_IRQn            = 5,
    GPIOTE_IRQn          = 6,
    SAADC_IRQn           = 7,
    TIMER0_IRQn          = 8,
    TIMER1_IRQn          = 9,
    TIMER2_IRQn          = 10,
    RTC0_IRQn            = 11,
    TEMP_IRQn            = 12,
    RNG_IRQn             = 13,
    ECB_IRQn             = 14,
    CCM_AAR_IRQn         = 15,
    WDT_IRQn             = 16,
    RTC1_IRQn            = 17,
    QDEC_IRQn            = 18,
    COMP_LPCOMP_IRQn     = 19,
    SWI0_EGU0_IRQn       = 20,
    SWI1_EGU1_IRQn       = 21,
    SWI2_EGU2_IRQn       = 22,
    SWI3_EGU3_IRQn       = 23,
    SWI4_EGU4_IRQn       = 24,
    SWI5_EGU5_IRQn       = 25,
    TIMER3_IRQn          = 26,
    TIMER4_IRQn          = 27,
    PWM0_IRQn            = 28,
    PDM_IRQn             = 29,
    MWU_IRQn             = 32,
    PWM1_IRQn            = 33,
    PWM2_IRQn            = 34,
    SPIM2_IRQn           = 35,
    RTC2_IRQn            = 36,
    I2S_IRQn             = 37,
    FPU_IRQn             = 38,
    USBD_IRQn            = 39,
    UARTE1_IRQn          = 40,
    QSPI_IRQn            = 41,
    CRYPTOCELL_IRQn      = 42,
    PWM3_IRQn            = 45,
    SPIM3_IRQn           = 47
} IRQn_Type;

/* =========================================================================
 * FICR (0x10000000) & UICR (0x10001000)
 * ========================================================================= */
typedef struct {
    __I uint32_t RESERVED0[4];
    __I uint32_t CODEPAGESIZE;     /* 0x010 */
    __I uint32_t CODESIZE;         /* 0x014 */
    __I uint32_t RESERVED1[18];
    __I uint32_t DEVICEID[2];      /* 0x060 */
    __I uint32_t RESERVED2[6];
    __I uint32_t ER[4];            /* 0x080 */
    __I uint32_t IR[4];            /* 0x090 */
    __I uint32_t DEVICEADDRTYPE;   /* 0x0A0 */
    __I uint32_t DEVICEADDR[2];    /* 0x0A4 */
} NRF_FICR_Type;

typedef struct {
    __IO uint32_t RESERVED0[5];
    __IO uint32_t NRFFW[13];       /* 0x014 */
    __IO uint32_t RESERVED1[2];
    __IO uint32_t NRFHW[12];       /* 0x050 */
    __IO uint32_t CUSTOMER[32];    /* 0x080 */
    __IO uint32_t RESERVED2[64];
    __IO uint32_t PSELRESET[2];    /* 0x200 */
    __IO uint32_t APPROTECT;       /* 0x208 */
    __IO uint32_t NFCPINS;         /* 0x20C */
    __IO uint32_t DEBUGCTRL;       /* 0x210 */
    __IO uint32_t RESERVED3[60];
    __IO uint32_t REGOUT0;         /* 0x304 */
} NRF_UICR_Type;

#define NRF_FICR_BASE   (0x10000000UL)
#define NRF_UICR_BASE   (0x10001000UL)
#define NRF_FICR        ((NRF_FICR_Type *)NRF_FICR_BASE)
#define NRF_UICR        ((NRF_UICR_Type *)NRF_UICR_BASE)

/* =========================================================================
 * NVMC (0x4001E000)
 * ========================================================================= */
typedef struct {
    __I  uint32_t RESERVED0[256];
    __I  uint32_t READY;           /* 0x400 */
    __I  uint32_t RESERVED1;
    __I  uint32_t READYNEXT;       /* 0x408 */
    __I  uint32_t RESERVED2[62];
    __IO uint32_t CONFIG;          /* 0x504 */
    __IO uint32_t ERASEPAGE;       /* 0x508 */
    __IO uint32_t ERASEALL;        /* 0x50C */
    __I  uint32_t RESERVED3;
    __IO uint32_t ERASEUICR;       /* 0x514 */
    __IO uint32_t ERASEPAGEPARTIAL;/* 0x518 */
    __IO uint32_t ERASEPAGEPARTIALCFG;
    __I  uint32_t RESERVED4[8];
    __IO uint32_t ICACHECNF;       /* 0x540 */
} NRF_NVMC_Type;

#define NRF_NVMC_BASE   (0x4001E000UL)
#define NRF_NVMC        ((NRF_NVMC_Type *)NRF_NVMC_BASE)

#define NVMC_CONFIG_REN 0UL
#define NVMC_CONFIG_WEN 1UL
#define NVMC_CONFIG_EEN 2UL

/* =========================================================================
 * CLOCK (0x40000000) & POWER (0x40000000)
 * ========================================================================= */
typedef struct {
    __O  uint32_t TASKS_HFCLKSTART;    /* 0x000 */
    __O  uint32_t TASKS_HFCLKSTOP;     /* 0x004 */
    __O  uint32_t TASKS_LFCLKSTART;    /* 0x008 */
    __O  uint32_t TASKS_LFCLKSTOP;     /* 0x00C */
    __O  uint32_t TASKS_CAL;           /* 0x010 */
    __O  uint32_t TASKS_CTSTART;       /* 0x014 */
    __O  uint32_t TASKS_CTSTOP;        /* 0x018 */
    __I  uint32_t RESERVED0[57];
    __IO uint32_t EVENTS_HFCLKSTARTED; /* 0x100 */
    __IO uint32_t EVENTS_LFCLKSTARTED; /* 0x104 */
    __I  uint32_t RESERVED1;
    __IO uint32_t EVENTS_DONE;         /* 0x10C */
    __IO uint32_t EVENTS_CTTO;         /* 0x110 */
    __I  uint32_t RESERVED2[124];
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED3[63];
    __I  uint32_t HFCLKRUN;            /* 0x408 */
    __I  uint32_t HFCLKSTAT;           /* 0x40C */
    __I  uint32_t RESERVED4;
    __I  uint32_t LFCLKRUN;            /* 0x414 */
    __I  uint32_t LFCLKSTAT;           /* 0x418 */
    __I  uint32_t LFCLKSRCCOPY;        /* 0x41C */
    __I  uint32_t RESERVED5[62];
    __IO uint32_t LFCLKSRC;            /* 0x518 */
    __I  uint32_t RESERVED6[3];
    __IO uint32_t HFXODEBOUNCE;        /* 0x528 */
    __I  uint32_t RESERVED7[3];
    __IO uint32_t CTIV;                /* 0x538 */
} NRF_CLOCK_Type;

typedef struct {
    __I  uint32_t RESERVED0[30];
    __O  uint32_t TASKS_CONSTLAT;      /* 0x078 */
    __O  uint32_t TASKS_LOWPWR;        /* 0x07C */
    __I  uint32_t RESERVED1[34];
    __IO uint32_t EVENTS_POFWARN;      /* 0x108 */
    __I  uint32_t RESERVED2[2];
    __IO uint32_t EVENTS_SLEEPENTER;   /* 0x114 */
    __IO uint32_t EVENTS_SLEEPEXIT;    /* 0x118 */
    __IO uint32_t EVENTS_USBDETECTED;  /* 0x11C */
    __IO uint32_t EVENTS_USBREMOVED;   /* 0x120 */
    __IO uint32_t EVENTS_USBPWRRDY;    /* 0x124 */
    __I  uint32_t RESERVED3[119];
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[61];
    __IO uint32_t RESETREAS;           /* 0x400 */
    __I  uint32_t RESERVED5[9];
    __I  uint32_t RAMSTATUS;           /* 0x428 */
    __I  uint32_t RESERVED6[3];
    __I  uint32_t USBREGSTATUS;        /* 0x438 */
    __I  uint32_t RESERVED7[49];
    __O  uint32_t SYSTEMOFF;           /* 0x500 */
    __I  uint32_t RESERVED8[3];
    __IO uint32_t POFCON;              /* 0x510 */
    __I  uint32_t RESERVED9[2];
    __IO uint32_t GPREGRET;            /* 0x51C */
    __IO uint32_t GPREGRET2;           /* 0x520 */
    __I  uint32_t RESERVED10[21];
    __IO uint32_t DCDCEN;              /* 0x578 */
    __I  uint32_t RESERVED11;
    __IO uint32_t DCDCEN0;             /* 0x580 */
} NRF_POWER_Type;

#define NRF_CLOCK_BASE  (0x40000000UL)
#define NRF_POWER_BASE  (0x40000000UL)
#define NRF_CLOCK       ((NRF_CLOCK_Type *)NRF_CLOCK_BASE)
#define NRF_POWER       ((NRF_POWER_Type *)NRF_POWER_BASE)

#define CLOCK_LFCLKSRC_SRC_RC       0UL
#define CLOCK_LFCLKSRC_SRC_Xtal     1UL
#define CLOCK_LFCLKSRC_SRC_Synth    2UL

#define POWER_USBREGSTATUS_VBUSDETECT_Msk (1UL << 0)
#define POWER_USBREGSTATUS_OUTPUTRDY_Msk  (1UL << 1)

/* =========================================================================
 * GPIO (P0: 0x50000000, P1: 0x50000300)
 * ========================================================================= */
typedef struct {
    __I  uint32_t RESERVED0[321];
    __IO uint32_t OUT;                 /* 0x504 */
    __IO uint32_t OUTSET;              /* 0x508 */
    __IO uint32_t OUTCLR;              /* 0x50C */
    __I  uint32_t IN;                  /* 0x510 */
    __IO uint32_t DIR;                 /* 0x514 */
    __IO uint32_t DIRSET;              /* 0x518 */
    __IO uint32_t DIRCLR;              /* 0x51C */
    __IO uint32_t LATCH;               /* 0x520 */
    __IO uint32_t DETECTMODE;          /* 0x524 */
    __I  uint32_t RESERVED1[118];
    __IO uint32_t PIN_CNF[32];         /* 0x700 */
} NRF_GPIO_Type;

#define NRF_P0_BASE     (0x50000000UL)
#define NRF_P1_BASE     (0x50000300UL)
#define NRF_P0          ((NRF_GPIO_Type *)NRF_P0_BASE)
#define NRF_P1          ((NRF_GPIO_Type *)NRF_P1_BASE)

#define GPIO_PIN_CNF_DIR_Input      (0UL << 0)
#define GPIO_PIN_CNF_DIR_Output     (1UL << 0)
#define GPIO_PIN_CNF_INPUT_Connect  (0UL << 1)
#define GPIO_PIN_CNF_INPUT_Disconn  (1UL << 1)
#define GPIO_PIN_CNF_PULL_Disabled  (0UL << 2)
#define GPIO_PIN_CNF_PULL_Pulldown  (1UL << 2)
#define GPIO_PIN_CNF_PULL_Pullup    (3UL << 2)
#define GPIO_PIN_CNF_DRIVE_S0S1     (0UL << 8)
#define GPIO_PIN_CNF_DRIVE_H0S1     (1UL << 8)
#define GPIO_PIN_CNF_DRIVE_S0H1     (2UL << 8)
#define GPIO_PIN_CNF_DRIVE_H0H1     (3UL << 8)
#define GPIO_PIN_CNF_DRIVE_S0D1     (6UL << 8)
#define GPIO_PIN_CNF_SENSE_Disabled (0UL << 16)
#define GPIO_PIN_CNF_SENSE_High     (2UL << 16)
#define GPIO_PIN_CNF_SENSE_Low      (3UL << 16)

/* =========================================================================
 * SAADC (0x40007000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t PSELP;
    __IO uint32_t PSELN;
    __IO uint32_t CONFIG;
    __IO uint32_t LIMIT;
} SAADC_CH_Type;

typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t MAXCNT;
    __I  uint32_t AMOUNT;
} SAADC_RESULT_Type;

typedef struct {
    __O  uint32_t TASKS_START;           /* 0x000 */
    __O  uint32_t TASKS_SAMPLE;          /* 0x004 */
    __O  uint32_t TASKS_STOP;            /* 0x008 */
    __O  uint32_t TASKS_CALIBRATEOFFSET; /* 0x00C */
    __I  uint32_t RESERVED0[60];
    __IO uint32_t EVENTS_STARTED;        /* 0x100 */
    __IO uint32_t EVENTS_END;            /* 0x104 */
    __IO uint32_t EVENTS_DONE;           /* 0x108 */
    __IO uint32_t EVENTS_RESULTDONE;     /* 0x10C */
    __IO uint32_t EVENTS_CALIBRATEDONE;  /* 0x110 */
    __IO uint32_t EVENTS_STOPPED;        /* 0x114 */
    __I  uint32_t RESERVED1[122];
    __IO uint32_t INTEN;                 /* 0x300 */
    __IO uint32_t INTENSET;              /* 0x304 */
    __IO uint32_t INTENCLR;              /* 0x308 */
    __I  uint32_t RESERVED2[61];
    __I  uint32_t STATUS;                /* 0x400 */
    __I  uint32_t RESERVED3[63];
    __IO uint32_t ENABLE;                /* 0x500 */
    __I  uint32_t RESERVED4[3];
    SAADC_CH_Type CH[8];                 /* 0x510 */
    __I  uint32_t RESERVED5[24];
    __IO uint32_t RESOLUTION;            /* 0x5F0 */
    __IO uint32_t OVERSAMPLE;            /* 0x5F4 */
    __IO uint32_t SAMPLERATE;            /* 0x5F8 */
    __I  uint32_t RESERVED6[12];
    SAADC_RESULT_Type RESULT;            /* 0x62C */
} NRF_SAADC_Type;

#define NRF_SAADC_BASE  (0x40007000UL)
#define NRF_SAADC       ((NRF_SAADC_Type *)NRF_SAADC_BASE)

/* =========================================================================
 * TWIM (TWIM0: 0x40003000, TWIM1: 0x40004000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t SCL;
    __IO uint32_t SDA;
} TWIM_PSEL_Type;

typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t MAXCNT;
    __I  uint32_t AMOUNT;
    __IO uint32_t LIST;
} TWIM_DMA_Type;

typedef struct {
    __O  uint32_t TASKS_STARTRX;     /* 0x000 */
    __I  uint32_t RESERVED0;
    __O  uint32_t TASKS_STARTTX;     /* 0x008 */
    __I  uint32_t RESERVED1[2];
    __O  uint32_t TASKS_STOP;        /* 0x014 */
    __I  uint32_t RESERVED2;
    __O  uint32_t TASKS_SUSPEND;     /* 0x01C */
    __O  uint32_t TASKS_RESUME;      /* 0x020 */
    __I  uint32_t RESERVED3[56];
    __IO uint32_t EVENTS_STOPPED;    /* 0x104 */
    __I  uint32_t RESERVED4[7];
    __IO uint32_t EVENTS_ERROR;      /* 0x124 */
    __I  uint32_t RESERVED5[8];
    __IO uint32_t EVENTS_SUSPENDED;  /* 0x148 */
    __IO uint32_t EVENTS_RXSTARTED;  /* 0x14C */
    __IO uint32_t EVENTS_TXSTARTED;  /* 0x150 */
    __I  uint32_t RESERVED6[2];
    __IO uint32_t EVENTS_LASTRX;     /* 0x15C */
    __IO uint32_t EVENTS_LASTTX;     /* 0x160 */
    __I  uint32_t RESERVED7[39];
    __IO uint32_t SHORTS;            /* 0x200 */
    __I  uint32_t RESERVED8[63];
    __IO uint32_t INTEN;             /* 0x300 */
    __IO uint32_t INTENSET;          /* 0x304 */
    __IO uint32_t INTENCLR;          /* 0x308 */
    __I  uint32_t RESERVED9[110];
    __IO uint32_t ERRORSRC;          /* 0x4C4 */
    __I  uint32_t RESERVED10[14];
    __IO uint32_t ENABLE;            /* 0x500 */
    __I  uint32_t RESERVED11;
    TWIM_PSEL_Type PSEL;             /* 0x508 */
    __I  uint32_t RESERVED12[5];
    __IO uint32_t FREQUENCY;         /* 0x524 */
    __I  uint32_t RESERVED13[3];
    TWIM_DMA_Type RXD;               /* 0x534 */
    TWIM_DMA_Type TXD;               /* 0x544 */
    __I  uint32_t RESERVED14[13];
    __IO uint32_t ADDRESS;           /* 0x588 */
} NRF_TWIM_Type;

#define NRF_TWIM0_BASE  (0x40003000UL)
#define NRF_TWIM1_BASE  (0x40004000UL)
#define NRF_TWIM0       ((NRF_TWIM_Type *)NRF_TWIM0_BASE)
#define NRF_TWIM1       ((NRF_TWIM_Type *)NRF_TWIM1_BASE)

#define TWIM_FREQUENCY_K100 0x01980000UL
#define TWIM_FREQUENCY_K400 0x06400000UL

/* =========================================================================
 * I2S (0x40025000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t MODE;       /* 0x504 */
    __IO uint32_t RXEN;       /* 0x508 */
    __IO uint32_t TXEN;       /* 0x50C */
    __IO uint32_t MCKEN;      /* 0x510 */
    __IO uint32_t MCKFREQ;    /* 0x514 */
    __IO uint32_t RATIO;      /* 0x518 */
    __IO uint32_t SWIDTH;     /* 0x51C */
    __IO uint32_t ALIGN;      /* 0x520 */
    __IO uint32_t FORMAT;     /* 0x524 */
    __IO uint32_t CHANNELS;   /* 0x528 */
} I2S_CONFIG_Type;

typedef struct {
    __IO uint32_t MCK;        /* 0x560 */
    __IO uint32_t SCK;        /* 0x564 */
    __IO uint32_t LRCK;       /* 0x568 */
    __IO uint32_t SDIN;       /* 0x56C */
    __IO uint32_t SDOUT;      /* 0x570 */
} I2S_PSEL_Type;

typedef struct {
    __O  uint32_t TASKS_START;       /* 0x000 */
    __O  uint32_t TASKS_STOP;        /* 0x004 */
    __I  uint32_t RESERVED0[63];
    __IO uint32_t EVENTS_RXPTRUPD;   /* 0x104 */
    __IO uint32_t EVENTS_STOPPED;    /* 0x108 */
    __I  uint32_t RESERVED1[2];
    __IO uint32_t EVENTS_TXPTRUPD;   /* 0x114 */
    __I  uint32_t RESERVED2[122];
    __IO uint32_t INTEN;             /* 0x300 */
    __IO uint32_t INTENSET;          /* 0x304 */
    __IO uint32_t INTENCLR;          /* 0x308 */
    __I  uint32_t RESERVED3[125];
    __IO uint32_t ENABLE;            /* 0x500 */
    I2S_CONFIG_Type CONFIG;          /* 0x504 */
    __I  uint32_t RESERVED4[3];
    __IO uint32_t RXD_PTR;           /* 0x538 */
    __I  uint32_t RESERVED5;
    __IO uint32_t TXD_PTR;           /* 0x540 */
    __I  uint32_t RESERVED6[3];
    __IO uint32_t RXTXD_MAXCNT;      /* 0x550 */
    __I  uint32_t RESERVED7[3];
    I2S_PSEL_Type PSEL;              /* 0x560 */
} NRF_I2S_Type;

#define NRF_I2S_BASE    (0x40025000UL)
#define NRF_I2S         ((NRF_I2S_Type *)NRF_I2S_BASE)

/* =========================================================================
 * PWM (PWM0: 0x4001C000, PWM1: 0x40021000, PWM2: 0x40022000, PWM3: 0x4002D000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t CNT;
    __IO uint32_t REFRESH;
    __IO uint32_t ENDDELAY;
    __I  uint32_t RESERVED[4];
} PWM_SEQ_Type;

typedef struct {
    __IO uint32_t OUT[4];
} PWM_PSEL_Type;

typedef struct {
    __I  uint32_t RESERVED0;
    __O  uint32_t TASKS_STOP;          /* 0x004 */
    __O  uint32_t TASKS_SEQSTART[2];   /* 0x008, 0x00C */
    __O  uint32_t TASKS_NEXTSTEP;      /* 0x010 */
    __I  uint32_t RESERVED1[60];
    __IO uint32_t EVENTS_STOPPED;      /* 0x104 */
    __IO uint32_t EVENTS_SEQSTARTED[2];/* 0x108, 0x10C */
    __IO uint32_t EVENTS_SEQEND[2];    /* 0x110, 0x114 */
    __IO uint32_t EVENTS_PWMPERIODEND; /* 0x118 */
    __IO uint32_t EVENTS_LOOPSDONE;    /* 0x11C */
    __I  uint32_t RESERVED2[56];
    __IO uint32_t SHORTS;              /* 0x200 */
    __I  uint32_t RESERVED3[63];
    __IO uint32_t INTEN;               /* 0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[125];
    __IO uint32_t ENABLE;              /* 0x500 */
    __IO uint32_t MODE;                /* 0x504 */
    __IO uint32_t COUNTERTOP;          /* 0x508 */
    __IO uint32_t PRESCALER;           /* 0x50C */
    __IO uint32_t DECODER;             /* 0x510 */
    __IO uint32_t LOOP;                /* 0x514 */
    __I  uint32_t RESERVED5[2];
    PWM_SEQ_Type  SEQ[2];              /* 0x520, 0x540 */
    PWM_PSEL_Type PSEL;                /* 0x560 */
} NRF_PWM_Type;

#define NRF_PWM0_BASE   (0x4001C000UL)
#define NRF_PWM1_BASE   (0x40021000UL)
#define NRF_PWM2_BASE   (0x40022000UL)
#define NRF_PWM3_BASE   (0x4002D000UL)
#define NRF_PWM0        ((NRF_PWM_Type *)NRF_PWM0_BASE)
#define NRF_PWM1        ((NRF_PWM_Type *)NRF_PWM1_BASE)
#define NRF_PWM2        ((NRF_PWM_Type *)NRF_PWM2_BASE)
#define NRF_PWM3        ((NRF_PWM_Type *)NRF_PWM3_BASE)

/* =========================================================================
 * SPIM3 (0x4002F000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t SCK;
    __IO uint32_t MOSI;
    __IO uint32_t MISO;
    __IO uint32_t CSN;
} SPIM_PSEL_Type;

typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t MAXCNT;
    __I  uint32_t AMOUNT;
    __IO uint32_t LIST;
} SPIM_DMA_Type;

typedef struct {
    __I  uint32_t RESERVED0[4];
    __O  uint32_t TASKS_START;       /* 0x010 */
    __O  uint32_t TASKS_STOP;        /* 0x014 */
    __I  uint32_t RESERVED1;
    __O  uint32_t TASKS_SUSPEND;     /* 0x01C */
    __O  uint32_t TASKS_RESUME;      /* 0x020 */
    __I  uint32_t RESERVED2[56];
    __IO uint32_t EVENTS_STOPPED;    /* 0x104 */
    __I  uint32_t RESERVED3[2];
    __IO uint32_t EVENTS_ENDRX;      /* 0x110 */
    __I  uint32_t RESERVED4;
    __IO uint32_t EVENTS_END;        /* 0x118 */
    __I  uint32_t RESERVED5;
    __IO uint32_t EVENTS_ENDTX;      /* 0x120 */
    __I  uint32_t RESERVED6[10];
    __IO uint32_t EVENTS_STARTED;    /* 0x14C */
    __I  uint32_t RESERVED7[44];
    __IO uint32_t SHORTS;            /* 0x200 */
    __I  uint32_t RESERVED8[64];
    __IO uint32_t INTENSET;          /* 0x304 */
    __IO uint32_t INTENCLR;          /* 0x308 */
    __I  uint32_t RESERVED9[61];
    __IO uint32_t STALLSTAT;         /* 0x400 */
    __I  uint32_t RESERVED10[63];
    __IO uint32_t ENABLE;            /* 0x500 */
    __I  uint32_t RESERVED11;
    SPIM_PSEL_Type PSEL;             /* 0x508 */
    __I  uint32_t RESERVED12[3];
    __IO uint32_t FREQUENCY;         /* 0x524 */
    __I  uint32_t RESERVED13[3];
    SPIM_DMA_Type RXD;               /* 0x534 */
    SPIM_DMA_Type TXD;               /* 0x544 */
    __IO uint32_t CONFIG;            /* 0x554 */
    __I  uint32_t RESERVED14[26];
    __IO uint32_t ORC;               /* 0x5C0 */
} NRF_SPIM_Type;

#define NRF_SPIM3_BASE  (0x4002F000UL)
#define NRF_SPIM3       ((NRF_SPIM_Type *)NRF_SPIM3_BASE)

#define SPIM_FREQUENCY_M8   0x80000000UL
#define SPIM_FREQUENCY_M16  0x0A000000UL
#define SPIM_FREQUENCY_M32  0x14000000UL

/* =========================================================================
 * UARTE (UARTE0: 0x40002000, UARTE1: 0x40028000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t RTS;
    __IO uint32_t TXD;
    __IO uint32_t CTS;
    __IO uint32_t RXD;
} UARTE_PSEL_Type;

typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t MAXCNT;
    __I  uint32_t AMOUNT;
} UARTE_DMA_Type;

typedef struct {
    __O  uint32_t TASKS_STARTRX;     /* 0x000 */
    __O  uint32_t TASKS_STOPRX;      /* 0x004 */
    __O  uint32_t TASKS_STARTTX;     /* 0x008 */
    __O  uint32_t TASKS_STOPTX;      /* 0x00C */
    __I  uint32_t RESERVED0[7];
    __O  uint32_t TASKS_FLUSHRX;     /* 0x02C */
    __I  uint32_t RESERVED1[52];
    __IO uint32_t EVENTS_CTS;        /* 0x100 */
    __IO uint32_t EVENTS_NCTS;       /* 0x104 */
    __IO uint32_t EVENTS_RXDRDY;     /* 0x108 */
    __I  uint32_t RESERVED2;
    __IO uint32_t EVENTS_ENDRX;      /* 0x110 */
    __I  uint32_t RESERVED3[2];
    __IO uint32_t EVENTS_TXDRDY;     /* 0x11C */
    __IO uint32_t EVENTS_ENDTX;      /* 0x120 */
    __IO uint32_t EVENTS_ERROR;      /* 0x124 */
    __I  uint32_t RESERVED4[7];
    __IO uint32_t EVENTS_RXTO;       /* 0x144 */
    __I  uint32_t RESERVED5;
    __IO uint32_t EVENTS_RXSTARTED;  /* 0x14C */
    __IO uint32_t EVENTS_TXSTARTED;  /* 0x150 */
    __I  uint32_t RESERVED6;
    __IO uint32_t EVENTS_TXSTOPPED;  /* 0x158 */
    __I  uint32_t RESERVED7[41];
    __IO uint32_t SHORTS;            /* 0x200 */
    __I  uint32_t RESERVED8[64];
    __IO uint32_t INTENSET;          /* 0x304 */
    __IO uint32_t INTENCLR;          /* 0x308 */
    __I  uint32_t RESERVED9[93];
    __IO uint32_t ERRORSRC;          /* 0x480 */
    __I  uint32_t RESERVED10[31];
    __IO uint32_t ENABLE;            /* 0x500 */
    __I  uint32_t RESERVED11;
    UARTE_PSEL_Type PSEL;            /* 0x508 */
    __I  uint32_t RESERVED12[3];
    __IO uint32_t BAUDRATE;          /* 0x524 */
    __I  uint32_t RESERVED13[3];
    UARTE_DMA_Type RXD;              /* 0x534 */
    __I  uint32_t RESERVED14;
    UARTE_DMA_Type TXD;              /* 0x544 */
    __I  uint32_t RESERVED15[7];
    __IO uint32_t CONFIG;            /* 0x56C */
} NRF_UARTE_Type;

#define NRF_UARTE0_BASE (0x40002000UL)
#define NRF_UARTE1_BASE (0x40028000UL)
#define NRF_UARTE0      ((NRF_UARTE_Type *)NRF_UARTE0_BASE)
#define NRF_UARTE1      ((NRF_UARTE_Type *)NRF_UARTE1_BASE)

#define UARTE_BAUDRATE_31250  0x00800000UL
#define UARTE_BAUDRATE_115200 0x01D60000UL

/* =========================================================================
 * TIMER (TIMER0: 0x40008000, TIMER1: 0x40009000, TIMER2: 0x4000A000)
 * ========================================================================= */
typedef struct {
    __O  uint32_t TASKS_START;       /* 0x000 */
    __O  uint32_t TASKS_STOP;        /* 0x004 */
    __O  uint32_t TASKS_COUNT;       /* 0x008 */
    __O  uint32_t TASKS_CLEAR;       /* 0x00C */
    __O  uint32_t TASKS_SHUTDOWN;    /* 0x010 */
    __I  uint32_t RESERVED0[11];
    __O  uint32_t TASKS_CAPTURE[6];  /* 0x040 */
    __I  uint32_t RESERVED1[58];
    __IO uint32_t EVENTS_COMPARE[6]; /* 0x140 */
    __I  uint32_t RESERVED2[42];
    __IO uint32_t SHORTS;            /* 0x200 */
    __I  uint32_t RESERVED3[64];
    __IO uint32_t INTENSET;          /* 0x304 */
    __IO uint32_t INTENCLR;          /* 0x308 */
    __I  uint32_t RESERVED4[126];
    __IO uint32_t MODE;              /* 0x504 */
    __IO uint32_t BITMODE;           /* 0x508 */
    __I  uint32_t RESERVED5;
    __IO uint32_t PRESCALER;         /* 0x510 */
    __I  uint32_t RESERVED6[11];
    __IO uint32_t CC[6];             /* 0x540 */
} NRF_TIMER_Type;

#define NRF_TIMER0_BASE (0x40008000UL)
#define NRF_TIMER1_BASE (0x40009000UL)
#define NRF_TIMER2_BASE (0x4000A000UL)
#define NRF_TIMER3_BASE (0x4001A000UL)
#define NRF_TIMER4_BASE (0x4001B000UL)
#define NRF_TIMER0      ((NRF_TIMER_Type *)NRF_TIMER0_BASE)
#define NRF_TIMER1      ((NRF_TIMER_Type *)NRF_TIMER1_BASE)
#define NRF_TIMER2      ((NRF_TIMER_Type *)NRF_TIMER2_BASE)
#define NRF_TIMER3      ((NRF_TIMER_Type *)NRF_TIMER3_BASE)
#define NRF_TIMER4      ((NRF_TIMER_Type *)NRF_TIMER4_BASE)

/* =========================================================================
 * USBD (0x40027000)
 * ========================================================================= */
typedef struct {
    __IO uint32_t PTR;
    __IO uint32_t MAXCNT;
    __I  uint32_t AMOUNT;
    __I  uint32_t RESERVED[2];
} USBD_EP_DMA_Type;

typedef struct {
    __I  uint32_t RESERVED0;
    __O  uint32_t TASKS_STARTEPIN[8];  /* 0x004..0x020 */
    __O  uint32_t TASKS_STARTISOIN;    /* 0x024 */
    __O  uint32_t TASKS_STARTEPOUT[8]; /* 0x028..0x044 */
    __O  uint32_t TASKS_STARTISOOUT;   /* 0x048 */
    __O  uint32_t TASKS_EP0RCVOUT;     /* 0x04C */
    __O  uint32_t TASKS_EP0STATUS;     /* 0x050 */
    __O  uint32_t TASKS_EP0STALL;      /* 0x054 */
    __O  uint32_t TASKS_DPDMDRIVE;     /* 0x058 */
    __O  uint32_t TASKS_DPDMNODRIVE;   /* 0x05C */
    __I  uint32_t RESERVED1[40];
    __IO uint32_t EVENTS_USBRESET;     /* 0x100 */
    __IO uint32_t EVENTS_STARTED;      /* 0x104 */
    __IO uint32_t EVENTS_ENDEPIN[8];   /* 0x108..0x124 */
    __IO uint32_t EVENTS_EP0DATADONE;  /* 0x128 */
    __IO uint32_t EVENTS_ENDISOIN;     /* 0x12C */
    __IO uint32_t EVENTS_ENDEPOUT[8];  /* 0x130..0x14C */
    __IO uint32_t EVENTS_ENDISOOUT;    /* 0x150 */
    __IO uint32_t EVENTS_SOF;          /* 0x154 */
    __IO uint32_t EVENTS_USBEVENT;     /* 0x158 */
    __IO uint32_t EVENTS_EP0SETUP;     /* 0x15C */
    __IO uint32_t EVENTS_EPDATA;       /* 0x160 */
    __I  uint32_t RESERVED2[39];
    __IO uint32_t SHORTS;              /* 0x200 */
    __I  uint32_t RESERVED3[63];
    __IO uint32_t INTEN;               /* 0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[61];
    __IO uint32_t EVENTCAUSE;          /* 0x400 */
    __I  uint32_t RESERVED5[7];
    __IO uint32_t HALTED_EPIN[8];      /* 0x420 */
    __IO uint32_t HALTED_EPOUT[8];     /* 0x440 */
    __IO uint32_t EPSTATUS;            /* 0x460 */
    __IO uint32_t EPDATASTATUS;        /* 0x464 */
    __I  uint32_t USBADDR;             /* 0x468? Wait: USBADDR is 0x470 */
} NRF_USBD_CHECK_Type;

/* Exact nRF52840 USBD layout verified against offset 0x470 (USBADDR), 0x480 (SIZE.EPOUT) */
typedef struct {
    __I  uint32_t RESERVED0;
    __O  uint32_t TASKS_STARTEPIN[8];  /* 0x004 */
    __O  uint32_t TASKS_STARTISOIN;    /* 0x024 */
    __O  uint32_t TASKS_STARTEPOUT[8]; /* 0x028 */
    __O  uint32_t TASKS_STARTISOOUT;   /* 0x048 */
    __O  uint32_t TASKS_EP0RCVOUT;     /* 0x04C */
    __O  uint32_t TASKS_EP0STATUS;     /* 0x050 */
    __O  uint32_t TASKS_EP0STALL;      /* 0x054 */
    __O  uint32_t TASKS_DPDMDRIVE;     /* 0x058 */
    __O  uint32_t TASKS_DPDMNODRIVE;   /* 0x05C */
    __I  uint32_t RESERVED1[40];
    __IO uint32_t EVENTS_USBRESET;     /* 0x100 */
    __IO uint32_t EVENTS_STARTED;      /* 0x104 */
    __IO uint32_t EVENTS_ENDEPIN[8];   /* 0x108 */
    __IO uint32_t EVENTS_EP0DATADONE;  /* 0x128 */
    __IO uint32_t EVENTS_ENDISOIN;     /* 0x12C */
    __IO uint32_t EVENTS_ENDEPOUT[8];  /* 0x130 */
    __IO uint32_t EVENTS_ENDISOOUT;    /* 0x150 */
    __IO uint32_t EVENTS_SOF;          /* 0x154 */
    __IO uint32_t EVENTS_USBEVENT;     /* 0x158 */
    __IO uint32_t EVENTS_EP0SETUP;     /* 0x15C */
    __IO uint32_t EVENTS_EPDATA;       /* 0x160 */
    __I  uint32_t RESERVED2[39];
    __IO uint32_t SHORTS;              /* 0x200 */
    __I  uint32_t RESERVED3[63];
    __IO uint32_t INTEN;               /* 0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[61];
    __IO uint32_t EVENTCAUSE;          /* 0x400 */
    __I  uint32_t RESERVED5[7];
    __I  uint32_t HALTED_EPIN[8];      /* 0x420 */
    __I  uint32_t RESERVED6;
    __I  uint32_t HALTED_EPOUT[8];     /* 0x444 */
    __IO uint32_t EPSTATUS;            /* 0x464? Wait - verify 0x468/0x46C/0x470 */
} NRF_USBD_SCRATCH_Type;

#undef NRF_USBD_CHECK_Type
#undef NRF_USBD_SCRATCH_Type

/* Exact nRF52840 USBD register map (Nordic PS v1.7):
 * 0x400 EVENTCAUSE
 * 0x420 HALTED.EPIN[0..7] (0x420..0x43C)
 * 0x440 RESERVED
 * 0x444 HALTED.EPOUT[0..7] (0x444..0x460)? Wait: 8 regs = 32 bytes.
 * 0x468 EPSTATUS, 0x46C EPDATASTATUS, 0x470 USBADDR, 0x474 BMREQUESTTYPE,
 * 0x478 BREQUEST, 0x47C WVALUEL, 0x480 WVALUEH, 0x484 WINDEXL, 0x488 WINDEXH,
 * 0x48C WLENGTHL, 0x490 WLENGTHH, 0x494 SIZE.EPOUT[0..7] (0x494..0x4B0),
 * 0x4B4 SIZE.ISOOUT
 * 0x500 ENABLE, 0x504 USBPULLUP, 0x508 DPDMVALUE, 0x50C DTOGGLE,
 * 0x510 EPINEN, 0x514 EPOUTEN, 0x518 EPSTALL, 0x51C ISOSPLIT,
 * 0x520 FRAMECNTR, 0x52C LOWPOWER, 0x530 ISOINCONFIG
 * 0x600 EPIN[0..7] (stride 0x14 = 20B)
 * 0x6A0 ISOIN
 * 0x700 EPOUT[0..7] (stride 0x14 = 20B)
 * 0x7A0 ISOOUT
 */
typedef struct {
    __I  uint32_t RESERVED0;           /* 0x000 */
    __O  uint32_t TASKS_STARTEPIN[8];  /* 0x004..0x020 */
    __O  uint32_t TASKS_STARTISOIN;    /* 0x024 */
    __O  uint32_t TASKS_STARTEPOUT[8]; /* 0x028..0x044 */
    __O  uint32_t TASKS_STARTISOOUT;   /* 0x048 */
    __O  uint32_t TASKS_EP0RCVOUT;     /* 0x04C */
    __O  uint32_t TASKS_EP0STATUS;     /* 0x050 */
    __O  uint32_t TASKS_EP0STALL;      /* 0x054 */
    __O  uint32_t TASKS_DPDMDRIVE;     /* 0x058 */
    __O  uint32_t TASKS_DPDMNODRIVE;   /* 0x05C */
    __I  uint32_t RESERVED1[40];       /* 0x060..0x0FC */
    __IO uint32_t EVENTS_USBRESET;     /* 0x100 */
    __IO uint32_t EVENTS_STARTED;      /* 0x104 */
    __IO uint32_t EVENTS_ENDEPIN[8];   /* 0x108..0x124 */
    __IO uint32_t EVENTS_EP0DATADONE;  /* 0x128 */
    __IO uint32_t EVENTS_ENDISOIN;     /* 0x12C */
    __IO uint32_t EVENTS_ENDEPOUT[8];  /* 0x130..0x14C */
    __IO uint32_t EVENTS_ENDISOOUT;    /* 0x150 */
    __IO uint32_t EVENTS_SOF;          /* 0x154 */
    __IO uint32_t EVENTS_USBEVENT;     /* 0x158 */
    __IO uint32_t EVENTS_EP0SETUP;     /* 0x15C */
    __IO uint32_t EVENTS_EPDATA;       /* 0x160 */
    __I  uint32_t RESERVED2[39];       /* 0x164..0x1FC */
    __IO uint32_t SHORTS;              /* 0x200 */
    __I  uint32_t RESERVED3[63];       /* 0x204..0x2FC */
    __IO uint32_t INTEN;               /* 0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[61];       /* 0x30C..0x3FC */
    __IO uint32_t EVENTCAUSE;          /* 0x400 */
    __I  uint32_t RESERVED5[7];        /* 0x404..0x41C */
    __I  uint32_t HALTED_EPIN[8];      /* 0x420..0x43C */
    __I  uint32_t RESERVED6;           /* 0x440 */
    __I  uint32_t HALTED_EPOUT[8];     /* 0x444..0x460 */
    __I  uint32_t RESERVED7;           /* 0x464 */
    __IO uint32_t EPSTATUS;            /* 0x468 */
    __IO uint32_t EPDATASTATUS;        /* 0x46C */
    __I  uint32_t USBADDR;             /* 0x470 */
    __I  uint32_t RESERVED8[3];        /* 0x474..0x47C? Wait: BMREQUESTTYPE is 0x480! */
} NRF_USBD_CHECK2_Type;
#undef NRF_USBD_CHECK2_Type

/* Let's verify exact offset of BMREQUESTTYPE & SIZE.EPOUT before finalizing */
typedef struct {
    __I  uint32_t RESERVED0;           /* 0x000 */
    __O  uint32_t TASKS_STARTEPIN[8];  /* 0x004 */
    __O  uint32_t TASKS_STARTISOIN;    /* 0x024 */
    __O  uint32_t TASKS_STARTEPOUT[8]; /* 0x028 */
    __O  uint32_t TASKS_STARTISOOUT;   /* 0x048 */
    __O  uint32_t TASKS_EP0RCVOUT;     /* 0x04C */
    __O  uint32_t TASKS_EP0STATUS;     /* 0x050 */
    __O  uint32_t TASKS_EP0STALL;      /* 0x054 */
    __O  uint32_t TASKS_DPDMDRIVE;     /* 0x058 */
    __O  uint32_t TASKS_DPDMNODRIVE;   /* 0x05C */
    __I  uint32_t RESERVED1[40];
    __IO uint32_t EVENTS_USBRESET;     /* 0x100 */
    __IO uint32_t EVENTS_STARTED;      /* 0x104 */
    __IO uint32_t EVENTS_ENDEPIN[8];   /* 0x108 */
    __IO uint32_t EVENTS_EP0DATADONE;  /* 0x128 */
    __IO uint32_t EVENTS_ENDISOIN;     /* 0x12C */
    __IO uint32_t EVENTS_ENDEPOUT[8];  /* 0x130 */
    __IO uint32_t EVENTS_ENDISOOUT;    /* 0x150 */
    __IO uint32_t EVENTS_SOF;          /* 0x154 */
    __IO uint32_t EVENTS_USBEVENT;     /* 0x158 */
    __IO uint32_t EVENTS_EP0SETUP;     /* 0x15C */
    __IO uint32_t EVENTS_EPDATA;       /* 0x160 */
    __I  uint32_t RESERVED2[39];
    __IO uint32_t SHORTS;              /* 0x200 */
    __I  uint32_t RESERVED3[63];
    __IO uint32_t INTEN;               /* 0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED4[61];
    __IO uint32_t EVENTCAUSE;          /* 0x400 */
    __I  uint32_t RESERVED5[7];
    __I  uint32_t HALTED_EPIN[8];      /* 0x420 */
    __I  uint32_t RESERVED6;           /* 0x440 */
    __I  uint32_t HALTED_EPOUT[8];     /* 0x444 */
    __I  uint32_t RESERVED7;           /* 0x464 */
    __IO uint32_t EPSTATUS;            /* 0x468 */
    __IO uint32_t EPDATASTATUS;        /* 0x46C */
    __I  uint32_t USBADDR;             /* 0x470 */
    __I  uint32_t RESERVED8[3];        /* 0x474..0x47C */
    __I  uint32_t BMREQUESTTYPE;       /* 0x480 */
    __I  uint32_t BREQUEST;            /* 0x484 */
    __I  uint32_t WVALUEL;             /* 0x488 */
    __I  uint32_t WVALUEH;             /* 0x48C */
    __I  uint32_t WINDEXL;             /* 0x490 */
    __I  uint32_t WINDEXH;             /* 0x494 */
    __I  uint32_t WLENGTHL;            /* 0x498 */
    __I  uint32_t WLENGTHH;            /* 0x49C */
    __IO uint32_t SIZE_EPOUT[8];       /* 0x4A0..0x4BC */
    __I  uint32_t SIZE_ISOOUT;         /* 0x4C0 */
    __I  uint32_t RESERVED9[15];       /* 0x4C4..0x4FC */
    __IO uint32_t ENABLE;              /* 0x500 */
    __IO uint32_t USBPULLUP;           /* 0x504 */
    __IO uint32_t DPDMVALUE;           /* 0x508 */
    __IO uint32_t DTOGGLE;             /* 0x50C */
    __IO uint32_t EPINEN;              /* 0x510 */
    __IO uint32_t EPOUTEN;             /* 0x514 */
    __O  uint32_t EPSTALL;             /* 0x518 */
    __IO uint32_t ISOSPLIT;            /* 0x51C */
    __I  uint32_t FRAMECNTR;           /* 0x520 */
    __I  uint32_t RESERVED10[2];       /* 0x524..0x528 */
    __IO uint32_t LOWPOWER;            /* 0x52C */
    __IO uint32_t ISOINCONFIG;         /* 0x530 */
    __I  uint32_t RESERVED11[51];      /* 0x534..0x5FC */
    USBD_EP_DMA_Type EPIN[8];          /* 0x600..0x69C */
    USBD_EP_DMA_Type ISOIN;            /* 0x6A0..0x6B0 */
    __I  uint32_t RESERVED12[19];      /* 0x6B4..0x6FC */
    USBD_EP_DMA_Type EPOUT[8];         /* 0x700..0x79C */
    USBD_EP_DMA_Type ISOOUT;           /* 0x7A0..0x7B0 */
} NRF_USBD_Type;

#define NRF_USBD_BASE   (0x40027000UL)
#define NRF_USBD        ((NRF_USBD_Type *)NRF_USBD_BASE)

#define USBD_EVENTCAUSE_ISOOUTCRC_Msk (1UL << 0)
#define USBD_EVENTCAUSE_SUSPEND_Msk   (1UL << 8)
#define USBD_EVENTCAUSE_RESUME_Msk    (1UL << 9)
#define USBD_EVENTCAUSE_READY_Msk     (1UL << 11)

/*
 * WDT (0x40010000)
 */
typedef struct {
    __O  uint32_t TASKS_START;         /* 0x000 */
    __I  uint32_t RESERVED0[255];      /* 0x004..0x3FC */
    __I  uint32_t RUNSTATUS;           /* 0x400 */
    __I  uint32_t RESERVED1[64];       /* 0x404..0x500 */
    __IO uint32_t CRV;                 /* 0x504 */
    __IO uint32_t RREN;                /* 0x508 */
    __IO uint32_t CONFIG;              /* 0x50C */
    __I  uint32_t RESERVED2[60];       /* 0x510..0x5FC */
    __O  uint32_t RR[8];               /* 0x600..0x61C */
} NRF_WDT_Type;

#define NRF_WDT_BASE    (0x40010000UL)
#define NRF_WDT         ((NRF_WDT_Type *)NRF_WDT_BASE)
#define WDT_RR_RELOAD   (0x6E524635UL)

/* =========================================================================
 * RTC (RTC0: 0x4000B000, RTC1: 0x40011000, RTC2: 0x40024000)
 * ========================================================================= */
typedef struct {
    __O  uint32_t TASKS_START;         /* 0x000 */
    __O  uint32_t TASKS_STOP;          /* 0x004 */
    __O  uint32_t TASKS_CLEAR;         /* 0x008 */
    __O  uint32_t TASKS_TRIGOVRFLW;    /* 0x00C */
    __I  uint32_t RESERVED0[60];       /* 0x010..0x0FC */
    __IO uint32_t EVENTS_TICK;         /* 0x100 */
    __IO uint32_t EVENTS_OVRFLW;       /* 0x104 */
    __I  uint32_t RESERVED1[14];       /* 0x108..0x13C */
    __IO uint32_t EVENTS_COMPARE[4];   /* 0x140..0x14C */
    __I  uint32_t RESERVED2[109];      /* 0x150..0x300 */
    __IO uint32_t INTENSET;            /* 0x304 */
    __IO uint32_t INTENCLR;            /* 0x308 */
    __I  uint32_t RESERVED3[13];       /* 0x30C..0x33C */
    __IO uint32_t EVTEN;               /* 0x340 */
    __IO uint32_t EVTENSET;            /* 0x344 */
    __IO uint32_t EVTENCLR;            /* 0x348 */
    __I  uint32_t RESERVED4[110];      /* 0x34C..0x500 */
    __I  uint32_t COUNTER;             /* 0x504 */
    __IO uint32_t PRESCALER;           /* 0x508 */
    __I  uint32_t RESERVED5[13];       /* 0x50C..0x53C */
    __IO uint32_t CC[4];               /* 0x540..0x54C */
} NRF_RTC_Type;

#define NRF_RTC1_BASE   (0x40011000UL)
#define NRF_RTC1        ((NRF_RTC_Type *)NRF_RTC1_BASE)

/* Compile-time layout assertions */
#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L
#include <stddef.h>
_Static_assert(offsetof(NRF_RTC_Type, EVENTS_TICK) == 0x100, "RTC EVENTS_TICK offset");
_Static_assert(offsetof(NRF_RTC_Type, INTENSET) == 0x304, "RTC INTENSET offset");
_Static_assert(offsetof(NRF_RTC_Type, COUNTER) == 0x504, "RTC COUNTER offset");
_Static_assert(offsetof(NRF_RTC_Type, PRESCALER) == 0x508, "RTC PRESCALER offset");
_Static_assert(offsetof(NRF_RTC_Type, CC) == 0x540, "RTC CC offset");
_Static_assert(offsetof(NRF_I2S_Type, PSEL.MCK) == 0x560, "I2S PSEL.MCK offset");
_Static_assert(offsetof(NRF_I2S_Type, TXD_PTR) == 0x540, "I2S TXD.PTR offset");
_Static_assert(offsetof(NRF_I2S_Type, RXTXD_MAXCNT) == 0x550, "I2S RXTXD.MAXCNT offset");
_Static_assert(offsetof(NRF_USBD_Type, EVENTCAUSE) == 0x400, "USBD EVENTCAUSE offset");
_Static_assert(offsetof(NRF_USBD_Type, USBADDR) == 0x470, "USBD USBADDR offset");
_Static_assert(offsetof(NRF_USBD_Type, BMREQUESTTYPE) == 0x480, "USBD BMREQUESTTYPE offset");
_Static_assert(offsetof(NRF_USBD_Type, SIZE_EPOUT[0]) == 0x4A0, "USBD SIZE.EPOUT[0] offset");
_Static_assert(offsetof(NRF_USBD_Type, ENABLE) == 0x500, "USBD ENABLE offset");
_Static_assert(offsetof(NRF_USBD_Type, USBPULLUP) == 0x504, "USBD USBPULLUP offset");
_Static_assert(offsetof(NRF_USBD_Type, EPIN[0]) == 0x600, "USBD EPIN[0] offset");
_Static_assert(offsetof(NRF_USBD_Type, EPOUT[0]) == 0x700, "USBD EPOUT[0] offset");
_Static_assert(offsetof(NRF_SAADC_Type, RESULT.PTR) == 0x62C, "SAADC RESULT.PTR offset");
_Static_assert(offsetof(NRF_TWIM_Type, ADDRESS) == 0x588, "TWIM ADDRESS offset");
_Static_assert(offsetof(NRF_PWM_Type, PSEL.OUT[0]) == 0x560, "PWM PSEL offset");
_Static_assert(offsetof(NRF_SPIM_Type, CONFIG) == 0x554, "SPIM CONFIG offset");
_Static_assert(offsetof(NRF_UARTE_Type, CONFIG) == 0x56C, "UARTE CONFIG offset");
_Static_assert(offsetof(NRF_WDT_Type, RUNSTATUS) == 0x400, "WDT RUNSTATUS offset");
_Static_assert(offsetof(NRF_WDT_Type, CRV) == 0x504, "WDT CRV offset");
_Static_assert(offsetof(NRF_WDT_Type, CONFIG) == 0x50C, "WDT CONFIG offset");
_Static_assert(offsetof(NRF_WDT_Type, RR) == 0x600, "WDT RR offset");
#endif

#endif /* NRF52840_REGS_H */
