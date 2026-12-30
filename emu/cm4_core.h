/*
 * Pure C11 ARMv7E-M (Cortex-M4F) Core Emulator
 * Zero libc/OS dependencies (-nostdlib & wasm32 safe).
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_EMU_CM4_CORE_H
#define SP1_EMU_CM4_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CM4_NUM_IRQS        64U
#define CM4_MAX_EXC         (16U + CM4_NUM_IRQS)

/* Fault / halt reasons */
#define CM4_HALT_NONE       0U
#define CM4_HALT_UNDEF      1U
#define CM4_HALT_HARDFAULT  2U
#define CM4_HALT_SYSTEMOFF  3U
#define CM4_HALT_BAD_MEM    4U
#define CM4_HALT_BREAKPOINT 5U
#define CM4_HALT_RESET      6U

typedef uint32_t (*cm4_read_fn)(void *ctx, uint32_t addr, uint32_t size);
typedef void     (*cm4_write_fn)(void *ctx, uint32_t addr, uint32_t val, uint32_t size);
typedef void     (*cm4_undef_fn)(void *ctx, uint32_t pc, uint32_t hw1, uint32_t hw2, bool is32);

typedef union {
    float    f;
    uint32_t u;
    int32_t  i;
} cm4_freg_t;

typedef struct {
    /* Core registers */
    uint32_t r[16];          /* r[13] mirrors active SP (MSP or PSP) */
    uint32_t msp;
    uint32_t psp;
    uint32_t apsr;           /* bits 31..27: N,Z,C,V,Q */
    uint32_t ipsr;           /* bits 8..0: active exception number (0 = Thread) */
    uint8_t  itstate;        /* IT[7:0] */
    uint8_t  primask;
    uint8_t  basepri;
    uint8_t  faultmask;
    uint8_t  control;        /* bit0: nPRIV, bit1: SPSEL, bit2: FPCA */
    uint8_t  exc_active_sp;  /* saved SPSEL during handler */

    /* FPU (VFPv4-SP) */
    cm4_freg_t s[32];
    uint32_t   fpscr;

    /* Core peripherals */
    uint32_t scb_vtor;
    uint32_t scb_aircr;
    uint32_t scb_scr;
    uint32_t scb_ccr;
    uint8_t  scb_shpr[12];
    uint32_t scb_shcsr;
    uint32_t scb_cfsr;
    uint32_t scb_hfsr;
    uint32_t scb_cpacr;
    uint32_t scb_icsr_pend;  /* bit28=PendSV, bit26=SysTick */

    uint32_t nvic_iser[2];   /* 64 IRQs */
    uint32_t nvic_ispr[2];
    uint32_t nvic_iabr[2];
    uint8_t  nvic_ip[CM4_NUM_IRQS];

    /* Nested active exception priority tracking */
    uint8_t  exc_stack[16];
    uint8_t  exc_depth;

    /* SysTick */
    uint32_t systick_ctrl;
    uint32_t systick_load;
    uint32_t systick_val;

    /* DWT & CoreDebug */
    uint32_t demcr;
    uint32_t dwt_ctrl;
    uint32_t dwt_cyccnt;

    /* Execution tracking */
    uint64_t cycles;
    uint64_t insn_count;
    uint32_t halt_reason;
    uint32_t halt_pc;
    uint32_t halt_info;
    uint32_t undef_count;
    uint32_t last_undef_pc;
    uint32_t last_undef_hw1;
    uint32_t last_undef_hw2;
    bool     sleeping;       /* WFI / WFE */
    bool     event_reg;      /* SEV / WFE latch */
    bool     in_it_branch;
    bool     excl_valid;
    uint32_t excl_addr;
    uint32_t sys_reset_req;

    /* Memory bus hooks */
    void         *bus_ctx;
    cm4_read_fn   mem_read;
    cm4_write_fn  mem_write;
    cm4_undef_fn  on_undef;

    /* Optional direct fast-path pointers for Flash & SRAM */
    const uint8_t *flash;
    uint32_t       flash_size;
    uint8_t       *sram;
    uint32_t       sram_base;
    uint32_t       sram_size;
    uint32_t       sram_touched_words[32]; /* 1 bit per 256-byte SRAM page (up to 256 KB) */
} cm4_t;

static inline void cm4_mark_sram_page(cm4_t *c, uint32_t sram_off) {
    uint32_t pg = sram_off >> 8;
    if (pg < 1024U) c->sram_touched_words[pg >> 5] |= (1U << (pg & 31U));
}

void cm4_init(cm4_t *c);
void cm4_reset(cm4_t *c, uint32_t vtor);
void cm4_set_irq_pending(cm4_t *c, uint32_t irqn);
void cm4_clear_irq_pending(cm4_t *c, uint32_t irqn);
void cm4_tick_systick(cm4_t *c, uint32_t cycles);
uint32_t cm4_step(cm4_t *c);

/* Core System Space (0xE0000000..0xE00FFFFF) handlers */
uint32_t cm4_ppb_read(cm4_t *c, uint32_t addr, uint32_t size);
void     cm4_ppb_write(cm4_t *c, uint32_t addr, uint32_t val, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif /* SP1_EMU_CM4_CORE_H */
