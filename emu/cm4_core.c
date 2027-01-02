/*
 * Pure C11 ARMv7E-M (Cortex-M4F) Core Emulator
 * Thumb-16 + Thumb-32 + VFPv4-SP FPU + DSP SIMD + NVIC/SysTick/SCB/DWT.
 * Zero libc/OS dependencies (-nostdlib & wasm32 safe).
 *
 * SPDX-License-Identifier: MIT
 */

#include "cm4_core.h"

#ifdef __wasm__
static inline float emu_fmaf(float a, float b, float c) {
    /* Exact for normal IEEE-754 float32 products (24+24=48 < 53-bit double mantissa). */
    return (float)((double)a * (double)b + (double)c);
}
#else
#define emu_fmaf(a, b, c) __builtin_fmaf((a), (b), (c))
#endif

/* APSR flags */
#define APSR_N (1U << 31)
#define APSR_Z (1U << 30)
#define APSR_C (1U << 29)
#define APSR_V (1U << 28)
#define APSR_Q (1U << 27)

/* Fast inline zero/mem helper (no libc needed) */
static void cm4_zero(void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < n; i++) p[i] = 0U;
}

static inline uint32_t bits(uint32_t x, uint32_t hi, uint32_t lo) {
    uint32_t w = hi - lo + 1U;
    return (x >> lo) & ((w == 32U) ? 0xFFFFFFFFU : ((1U << w) - 1U));
}

static inline int32_t sextend(uint32_t x, uint32_t b) {
    uint32_t m = 1U << (b - 1U);
    return (int32_t)((x ^ m) - m);
}

static inline uint32_t ror32(uint32_t x, uint32_t n) {
    n &= 31U;
    return (n == 0U) ? x : ((x >> n) | (x << (32U - n)));
}

static inline uint32_t clz32(uint32_t x) {
    if (x == 0U) return 32U;
    uint32_t n = 0U;
    if ((x & 0xFFFF0000U) == 0U) { n += 16U; x <<= 16; }
    if ((x & 0xFF000000U) == 0U) { n += 8U;  x <<= 8;  }
    if ((x & 0xF0000000U) == 0U) { n += 4U;  x <<= 4;  }
    if ((x & 0xC0000000U) == 0U) { n += 2U;  x <<= 2;  }
    if ((x & 0x80000000U) == 0U) { n += 1U; }
    return n;
}

static inline uint32_t rbit32(uint32_t x) {
    x = ((x & 0x55555555U) << 1) | ((x >> 1) & 0x55555555U);
    x = ((x & 0x33333333U) << 2) | ((x >> 2) & 0x33333333U);
    x = ((x & 0x0F0F0F0FU) << 4) | ((x >> 4) & 0x0F0F0F0FU);
    x = ((x & 0x00FF00FFU) << 8) | ((x >> 8) & 0x00FF00FFU);
    return (x << 16) | (x >> 16);
}

static inline float f32_sqrt_soft(float x) {
    return __builtin_sqrtf(x);
}

static inline bool f32_is_nan(uint32_t u) {
    return ((u & 0x7F800000U) == 0x7F800000U) && ((u & 0x007FFFFFU) != 0U);
}

static inline float f32_flush_in(const cm4_t *c, uint32_t u) {
    if ((c->fpscr & (1U << 24)) && ((u & 0x7F800000U) == 0U)) {
        u &= 0x80000000U;
    }
    cm4_freg_t r;
    r.u = u;
    return r.f;
}

static inline uint32_t f32_flush_out(const cm4_t *c, float f) {
    cm4_freg_t r;
    r.f = f;
    if ((c->fpscr & (1U << 25)) && f32_is_nan(r.u)) {
        return 0x7FC00000U;
    }
    if ((c->fpscr & (1U << 24)) && ((r.u & 0x7F800000U) == 0U)) {
        return r.u & 0x80000000U;
    }
    return r.u;
}

/* Bus fast paths */
static inline uint32_t rd32(cm4_t *c, uint32_t addr) {
    if (c->flash && addr + 3U < c->flash_size) {
        return (uint32_t)c->flash[addr] |
               ((uint32_t)c->flash[addr + 1U] << 8) |
               ((uint32_t)c->flash[addr + 2U] << 16) |
               ((uint32_t)c->flash[addr + 3U] << 24);
    }
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) + 3U < c->sram_size) {
        uint32_t o = addr - c->sram_base;
        return (uint32_t)c->sram[o] |
               ((uint32_t)c->sram[o + 1U] << 8) |
               ((uint32_t)c->sram[o + 2U] << 16) |
               ((uint32_t)c->sram[o + 3U] << 24);
    }
    return c->mem_read(c->bus_ctx, addr, 4U);
}

static inline uint16_t rd16(cm4_t *c, uint32_t addr) {
    if (c->flash && addr + 1U < c->flash_size) {
        return (uint16_t)((uint32_t)c->flash[addr] | ((uint32_t)c->flash[addr + 1U] << 8));
    }
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) + 1U < c->sram_size) {
        uint32_t o = addr - c->sram_base;
        return (uint16_t)((uint32_t)c->sram[o] | ((uint32_t)c->sram[o + 1U] << 8));
    }
    return (uint16_t)c->mem_read(c->bus_ctx, addr, 2U);
}

static inline uint8_t rd8(cm4_t *c, uint32_t addr) {
    if (c->flash && addr < c->flash_size) {
        return c->flash[addr];
    }
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) < c->sram_size) {
        return c->sram[addr - c->sram_base];
    }
    return (uint8_t)c->mem_read(c->bus_ctx, addr, 1U);
}

static inline int32_t asr1_floor(int32_t v) {
    return (v >= 0) ? (v >> 1) : -((1 - v) >> 1);
}

static inline void wr32(cm4_t *c, uint32_t addr, uint32_t v) {
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) + 3U < c->sram_size) {
        uint32_t o = addr - c->sram_base;
        c->sram[o]      = (uint8_t)(v & 0xFFU);
        c->sram[o + 1U] = (uint8_t)((v >> 8) & 0xFFU);
        c->sram[o + 2U] = (uint8_t)((v >> 16) & 0xFFU);
        c->sram[o + 3U] = (uint8_t)((v >> 24) & 0xFFU);
        cm4_mark_sram_page(c, o);
        cm4_mark_sram_page(c, o + 3U);
        return;
    }
    c->mem_write(c->bus_ctx, addr, v, 4U);
}

static inline void wr16(cm4_t *c, uint32_t addr, uint32_t v) {
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) + 1U < c->sram_size) {
        uint32_t o = addr - c->sram_base;
        c->sram[o]      = (uint8_t)(v & 0xFFU);
        c->sram[o + 1U] = (uint8_t)((v >> 8) & 0xFFU);
        cm4_mark_sram_page(c, o);
        cm4_mark_sram_page(c, o + 1U);
        return;
    }
    c->mem_write(c->bus_ctx, addr, v & 0xFFFFU, 2U);
}

static inline void wr8(cm4_t *c, uint32_t addr, uint32_t v) {
    if (c->sram && addr >= c->sram_base && (addr - c->sram_base) < c->sram_size) {
        uint32_t o = addr - c->sram_base;
        c->sram[o] = (uint8_t)(v & 0xFFU);
        cm4_mark_sram_page(c, o);
        return;
    }
    c->mem_write(c->bus_ctx, addr, v & 0xFFU, 1U);
}

/* SP banking helpers */
static inline void sync_sp_out(cm4_t *c) {
    if (c->ipsr == 0U && (c->control & 2U)) {
        c->psp = c->r[13];
    } else {
        c->msp = c->r[13];
    }
}

static inline void sync_sp_in(cm4_t *c) {
    if (c->ipsr == 0U && (c->control & 2U)) {
        c->r[13] = c->psp;
    } else {
        c->r[13] = c->msp;
    }
}

/* APSR helpers */
static inline void set_nz(cm4_t *c, uint32_t res) {
    c->apsr &= ~(APSR_N | APSR_Z);
    if (res & 0x80000000U) c->apsr |= APSR_N;
    if (res == 0U)         c->apsr |= APSR_Z;
}

static inline void set_nzc(cm4_t *c, uint32_t res, bool carry) {
    c->apsr &= ~(APSR_N | APSR_Z | APSR_C);
    if (res & 0x80000000U) c->apsr |= APSR_N;
    if (res == 0U)         c->apsr |= APSR_Z;
    if (carry)             c->apsr |= APSR_C;
}

static inline uint32_t add_with_carry(uint32_t a, uint32_t b, uint32_t cin, bool *cout, bool *ovf) {
    uint64_t usum = (uint64_t)a + (uint64_t)b + (uint64_t)cin;
    int64_t  ssum = (int64_t)(int32_t)a + (int64_t)(int32_t)b + (int64_t)cin;
    uint32_t res = (uint32_t)usum;
    *cout = (usum >> 32) != 0ULL;
    *ovf  = ((int64_t)(int32_t)res) != ssum;
    return res;
}

static inline void set_nzcv(cm4_t *c, uint32_t res, bool carry, bool ovf) {
    c->apsr &= ~(APSR_N | APSR_Z | APSR_C | APSR_V);
    if (res & 0x80000000U) c->apsr |= APSR_N;
    if (res == 0U)         c->apsr |= APSR_Z;
    if (carry)             c->apsr |= APSR_C;
    if (ovf)               c->apsr |= APSR_V;
}

static inline bool cond_pass(const cm4_t *c, uint32_t cond) {
    bool n = (c->apsr & APSR_N) != 0U;
    bool z = (c->apsr & APSR_Z) != 0U;
    bool ca = (c->apsr & APSR_C) != 0U;
    bool v = (c->apsr & APSR_V) != 0U;
    switch (cond & 0xFU) {
        case 0x0: return z;
        case 0x1: return !z;
        case 0x2: return ca;
        case 0x3: return !ca;
        case 0x4: return n;
        case 0x5: return !n;
        case 0x6: return v;
        case 0x7: return !v;
        case 0x8: return ca && !z;
        case 0x9: return !ca || z;
        case 0xA: return n == v;
        case 0xB: return n != v;
        case 0xC: return !z && (n == v);
        case 0xD: return z || (n != v);
        default:  return true;
    }
}

static inline uint32_t shift_c(uint32_t val, uint32_t type, uint32_t amt, uint32_t carry_in, bool *carry_out) {
    if (amt == 0U) {
        *carry_out = carry_in != 0U;
        return val;
    }
    switch (type & 3U) {
        case 0: /* LSL */
            if (amt < 32U) {
                *carry_out = ((val >> (32U - amt)) & 1U) != 0U;
                return val << amt;
            } else if (amt == 32U) {
                *carry_out = (val & 1U) != 0U;
                return 0U;
            } else {
                *carry_out = false;
                return 0U;
            }
        case 1: /* LSR */
            if (amt < 32U) {
                *carry_out = ((val >> (amt - 1U)) & 1U) != 0U;
                return val >> amt;
            } else if (amt == 32U) {
                *carry_out = (val >> 31) != 0U;
                return 0U;
            } else {
                *carry_out = false;
                return 0U;
            }
        case 2: /* ASR */
            if (amt < 32U) {
                *carry_out = (((int32_t)val >> (amt - 1U)) & 1) != 0;
                return (uint32_t)((int32_t)val >> amt);
            } else {
                bool sign = (val >> 31) != 0U;
                *carry_out = sign;
                return sign ? 0xFFFFFFFFU : 0U;
            }
        default: { /* ROR */
            uint32_t m = amt & 31U;
            if (m == 0U) {
                *carry_out = (val >> 31) != 0U;
                return val;
            }
            uint32_t r = ror32(val, m);
            *carry_out = (r >> 31) != 0U;
            return r;
        }
    }
}

static uint32_t thumb_expand_imm_c(uint32_t imm12, uint32_t carry_in, bool *carry_out) {
    if ((imm12 & 0xC00U) == 0U) {
        uint32_t b = imm12 & 0xFFU;
        *carry_out = carry_in != 0U;
        switch ((imm12 >> 8) & 3U) {
            case 0: return b;
            case 1: return (b << 16) | b;
            case 2: return (b << 24) | (b << 8);
            default: return (b << 24) | (b << 16) | (b << 8) | b;
        }
    } else {
        uint32_t unrot = (1U << 7) | (imm12 & 0x7FU);
        uint32_t rot = (imm12 >> 7) & 0x1FU;
        uint32_t r = ror32(unrot, rot);
        *carry_out = (r >> 31) != 0U;
        return r;
    }
}

static uint32_t get_xpsr(const cm4_t *c) {
    uint32_t epsr = (((uint32_t)c->itstate & 0x03U) << 25) |
                    (((uint32_t)c->itstate & 0xFCU) << 8) |
                    (1U << 24); /* T=1 */
    return c->apsr | epsr | (c->ipsr & 0x1FFU);
}

static void set_xpsr_exc(cm4_t *c, uint32_t xpsr) {
    c->apsr = xpsr & 0xF80F0000U;
    c->ipsr = xpsr & 0x1FFU;
    c->itstate = (uint8_t)(((xpsr >> 25) & 0x03U) | ((xpsr >> 8) & 0xFCU));
}

static int32_t exc_priority(const cm4_t *c, uint32_t exc) {
    if (exc == 2U) return -2; /* NMI */
    if (exc == 3U) return -1; /* HardFault */
    if (exc >= 4U && exc <= 15U) return (int32_t)c->scb_shpr[exc - 4U];
    if (exc >= 16U && (exc - 16U) < CM4_NUM_IRQS) return (int32_t)c->nvic_ip[exc - 16U];
    return 256;
}

static int32_t current_exec_priority(const cm4_t *c) {
    int32_t p = (c->exc_depth > 0U && c->ipsr != 0U) ? exc_priority(c, c->ipsr) : 256;
    if (c->primask & 1U) {
        if (0 < p) p = 0;
    }
    if (c->faultmask & 1U) {
        if (-1 < p) p = -1;
    }
    if (c->basepri != 0U) {
        int32_t bp = (int32_t)c->basepri;
        if (bp < p) p = bp;
    }
    return p;
}

static uint32_t find_best_pending_exc(const cm4_t *c, int32_t *out_prio) {
    uint32_t best = 0U;
    int32_t best_p = 256;

    if (c->scb_icsr_pend & (1U << 26)) { /* SysTick */
        int32_t p = exc_priority(c, 15U);
        if (p < best_p) { best_p = p; best = 15U; }
    }
    if (c->scb_icsr_pend & (1U << 28)) { /* PendSV */
        int32_t p = exc_priority(c, 14U);
        if (p < best_p) { best_p = p; best = 14U; }
    }
    for (uint32_t w = 0; w < 2U; w++) {
        uint32_t pend = c->nvic_ispr[w] & c->nvic_iser[w];
        while (pend) {
            uint32_t b = 31U - clz32(pend & (0U - pend));
            uint32_t irq = w * 32U + b;
            pend &= pend - 1U;
            uint32_t exc = 16U + irq;
            int32_t p = exc_priority(c, exc);
            if (p < best_p || (p == best_p && exc < best)) {
                best_p = p;
                best = exc;
            }
        }
    }
    if (out_prio) *out_prio = best_p;
    return best;
}

static void clear_exc_pending(cm4_t *c, uint32_t exc) {
    if (exc == 15U) {
        c->scb_icsr_pend &= ~(1U << 26);
    } else if (exc == 14U) {
        c->scb_icsr_pend &= ~(1U << 28);
    } else if (exc >= 16U) {
        uint32_t irq = exc - 16U;
        if (irq < CM4_NUM_IRQS) {
            c->nvic_ispr[irq >> 5] &= ~(1U << (irq & 31U));
        }
    }
}

static void exc_enter(cm4_t *c, uint32_t exc, uint32_t ret_pc) {
    sync_sp_out(c);
    bool use_psp = (c->ipsr == 0U) && ((c->control & 2U) != 0U);
    bool fp_ext = (c->control & 4U) != 0U;
    uint32_t sp = use_psp ? c->psp : c->msp;
    uint32_t xpsr = get_xpsr(c);
    uint32_t align_bit = (sp & 4U) ? (1U << 9) : 0U;
    sp &= ~4U;

    uint32_t frame_bytes = fp_ext ? 104U : 32U;
    sp -= frame_bytes;
    wr32(c, sp + 0U,  c->r[0]);
    wr32(c, sp + 4U,  c->r[1]);
    wr32(c, sp + 8U,  c->r[2]);
    wr32(c, sp + 12U, c->r[3]);
    wr32(c, sp + 16U, c->r[12]);
    wr32(c, sp + 20U, c->r[14]);
    wr32(c, sp + 24U, ret_pc & ~1U);
    wr32(c, sp + 28U, (xpsr & ~(1U << 9)) | align_bit);
    if (fp_ext) {
        for (uint32_t i = 0; i < 16U; i++) {
            wr32(c, sp + 32U + i * 4U, c->s[i].u);
        }
        wr32(c, sp + 96U, c->fpscr);
        wr32(c, sp + 100U, 0U);
    }

    if (use_psp) c->psp = sp; else c->msp = sp;

    uint32_t exc_ret = 0xFFFFFFE1U;
    if (!fp_ext) exc_ret |= (1U << 4);
    if (c->ipsr == 0U) {
        exc_ret |= (1U << 3);
        if (use_psp) exc_ret |= (1U << 2);
    }

    if (c->exc_depth < 16U) {
        c->exc_stack[c->exc_depth++] = (uint8_t)c->ipsr;
    }
    if (exc >= 16U) {
        uint32_t irq = exc - 16U;
        if (irq < CM4_NUM_IRQS) c->nvic_iabr[irq >> 5] |= (1U << (irq & 31U));
    }
    clear_exc_pending(c, exc);
    c->ipsr = exc;
    c->itstate = 0U;
    c->control &= ~4U; /* clear FPCA */
    c->r[13] = c->msp;
    c->r[14] = exc_ret;
    uint32_t vec = rd32(c, c->scb_vtor + exc * 4U);
    c->r[15] = vec & ~1U;
    c->sleeping = false;
    c->excl_valid = false;
    c->cycles += 12U;
}

static void exc_return(cm4_t *c, uint32_t exc_ret) {
    sync_sp_out(c);
    uint32_t leaving = c->ipsr;
    if (leaving >= 16U) {
        uint32_t irq = leaving - 16U;
        if (irq < CM4_NUM_IRQS) c->nvic_iabr[irq >> 5] &= ~(1U << (irq & 31U));
    }
    if (c->exc_depth > 0U) c->exc_depth--;

    bool to_thread = (exc_ret & 8U) != 0U;
    bool use_psp   = to_thread && ((exc_ret & 4U) != 0U);
    bool fp_ext    = (exc_ret & 16U) == 0U;
    uint32_t sp    = use_psp ? c->psp : c->msp;

    c->r[0]  = rd32(c, sp + 0U);
    c->r[1]  = rd32(c, sp + 4U);
    c->r[2]  = rd32(c, sp + 8U);
    c->r[3]  = rd32(c, sp + 12U);
    c->r[12] = rd32(c, sp + 16U);
    c->r[14] = rd32(c, sp + 20U);
    c->r[15] = rd32(c, sp + 24U) & ~1U;
    uint32_t xpsr = rd32(c, sp + 28U);
    if (fp_ext) {
        for (uint32_t i = 0; i < 16U; i++) {
            c->s[i].u = rd32(c, sp + 32U + i * 4U);
        }
        c->fpscr = rd32(c, sp + 96U);
    }
    uint32_t frame_bytes = fp_ext ? 104U : 32U;
    sp += frame_bytes;
    if (xpsr & (1U << 9)) sp |= 4U;

    if (use_psp) c->psp = sp; else c->msp = sp;
    set_xpsr_exc(c, xpsr);
    if (to_thread) {
        c->ipsr = 0U;
        if (use_psp) c->control |= 2U; else c->control &= ~2U;
    } else if (c->ipsr == 0U && c->exc_depth > 0U) {
        c->ipsr = c->exc_stack[c->exc_depth - 1U];
    }
    if (fp_ext) c->control |= 4U; else c->control &= ~4U;
    sync_sp_in(c);
    c->excl_valid = false;
    c->cycles += 10U;
}

static inline void branch_pc(cm4_t *c, uint32_t target, bool allow_exc_ret) {
    if (allow_exc_ret && c->ipsr != 0U && (target & 0xFFFFFFE0U) == 0xFFFFFFE0U) {
        exc_return(c, target);
        return;
    }
    c->r[15] = target & ~1U;
}

static void undef_insn(cm4_t *c, uint32_t pc, uint32_t hw1, uint32_t hw2, bool is32) {
    c->undef_count++;
    c->last_undef_pc = pc;
    c->last_undef_hw1 = hw1;
    c->last_undef_hw2 = hw2;
    if (c->on_undef) c->on_undef(c->bus_ctx, pc, hw1, hw2, is32);
    c->halt_reason = CM4_HALT_UNDEF;
    c->halt_pc = pc;
    c->halt_info = is32 ? ((hw1 << 16) | hw2) : hw1;
}

/* Public API */
void cm4_init(cm4_t *c) {
    cm4_zero(c, sizeof(*c));
    c->scb_aircr = 0xFA050000U;
}

void cm4_reset(cm4_t *c, uint32_t vtor) {
    const uint8_t *flash = c->flash;
    uint32_t flash_size = c->flash_size;
    uint8_t *sram = c->sram;
    uint32_t sram_base = c->sram_base;
    uint32_t sram_size = c->sram_size;
    void *bus_ctx = c->bus_ctx;
    cm4_read_fn mr = c->mem_read;
    cm4_write_fn mw = c->mem_write;
    cm4_undef_fn ou = c->on_undef;

    cm4_zero(c, sizeof(*c));
    c->flash = flash;
    c->flash_size = flash_size;
    c->sram = sram;
    c->sram_base = sram_base;
    c->sram_size = sram_size;
    c->bus_ctx = bus_ctx;
    c->mem_read = mr;
    c->mem_write = mw;
    c->on_undef = ou;

    c->scb_vtor = vtor;
    c->scb_aircr = 0xFA050000U;
    c->msp = rd32(c, vtor + 0U) & ~3U;
    c->r[13] = c->msp;
    c->r[14] = 0xFFFFFFFFU;
    c->r[15] = rd32(c, vtor + 4U) & ~1U;
}

void cm4_set_irq_pending(cm4_t *c, uint32_t irqn) {
    if (irqn < CM4_NUM_IRQS) {
        c->nvic_ispr[irqn >> 5] |= (1U << (irqn & 31U));
        if (c->nvic_iser[irqn >> 5] & (1U << (irqn & 31U))) {
            c->sleeping = false;
        }
    }
}

void cm4_clear_irq_pending(cm4_t *c, uint32_t irqn) {
    if (irqn < CM4_NUM_IRQS) {
        c->nvic_ispr[irqn >> 5] &= ~(1U << (irqn & 31U));
    }
}

void cm4_tick_systick(cm4_t *c, uint32_t cycles) {
    if (c->dwt_ctrl & 1U) {
        c->dwt_cyccnt += cycles;
    }
    if ((c->systick_ctrl & 1U) && c->systick_load > 0U) {
        if (cycles >= c->systick_val + 1U) {
            uint32_t rem = cycles - (c->systick_val + 1U);
            uint32_t period = c->systick_load + 1U;
            c->systick_val = c->systick_load - (rem % period);
            c->systick_ctrl |= (1U << 16); /* COUNTFLAG */
            if (c->systick_ctrl & 2U) {
                c->scb_icsr_pend |= (1U << 26);
                c->sleeping = false;
            }
        } else {
            c->systick_val -= cycles;
        }
    }
}

uint32_t cm4_ppb_read(cm4_t *c, uint32_t addr, uint32_t size) {
    uint32_t val = 0U;
    uint32_t aligned = addr & ~3U;
    if (aligned == 0xE0001000U) val = c->dwt_ctrl;
    else if (aligned == 0xE0001004U) val = c->dwt_cyccnt;
    else if (aligned == 0xE000E010U) {
        val = c->systick_ctrl;
        c->systick_ctrl &= ~(1U << 16);
    }
    else if (aligned == 0xE000E014U) val = c->systick_load;
    else if (aligned == 0xE000E018U) val = c->systick_val;
    else if (aligned == 0xE000E01CU) val = 0x4000FA00U;
    else if (aligned >= 0xE000E100U && aligned < 0xE000E120U) {
        uint32_t idx = (aligned - 0xE000E100U) >> 2;
        val = (idx < 2U) ? c->nvic_iser[idx] : 0U;
    } else if (aligned >= 0xE000E180U && aligned < 0xE000E1A0U) {
        uint32_t idx = (aligned - 0xE000E180U) >> 2;
        val = (idx < 2U) ? c->nvic_iser[idx] : 0U;
    } else if (aligned >= 0xE000E200U && aligned < 0xE000E220U) {
        uint32_t idx = (aligned - 0xE000E200U) >> 2;
        val = (idx < 2U) ? c->nvic_ispr[idx] : 0U;
    } else if (aligned >= 0xE000E280U && aligned < 0xE000E2A0U) {
        uint32_t idx = (aligned - 0xE000E280U) >> 2;
        val = (idx < 2U) ? c->nvic_ispr[idx] : 0U;
    } else if (aligned >= 0xE000E300U && aligned < 0xE000E320U) {
        uint32_t idx = (aligned - 0xE000E300U) >> 2;
        val = (idx < 2U) ? c->nvic_iabr[idx] : 0U;
    } else if (aligned >= 0xE000E400U && aligned < 0xE000E4F0U) {
        uint32_t base = aligned - 0xE000E400U;
        for (uint32_t i = 0; i < 4U; i++) {
            if (base + i < CM4_NUM_IRQS) val |= ((uint32_t)c->nvic_ip[base + i] << (i * 8U));
        }
    } else if (aligned == 0xE000ED00U) val = 0x410FC241U; /* Cortex-M4 r0p1 */
    else if (aligned == 0xE000ED04U) {
        uint32_t pend = find_best_pending_exc(c, NULL);
        val = (c->ipsr & 0x1FFU) | (pend << 12) | c->scb_icsr_pend;
    } else if (aligned == 0xE000ED08U) val = c->scb_vtor;
    else if (aligned == 0xE000ED0CU) val = c->scb_aircr;
    else if (aligned == 0xE000ED10U) val = c->scb_scr;
    else if (aligned == 0xE000ED14U) val = c->scb_ccr;
    else if (aligned >= 0xE000ED18U && aligned < 0xE000ED24U) {
        uint32_t base = aligned - 0xE000ED18U;
        for (uint32_t i = 0; i < 4U; i++) val |= ((uint32_t)c->scb_shpr[base + i] << (i * 8U));
    } else if (aligned == 0xE000ED24U) val = c->scb_shcsr;
    else if (aligned == 0xE000ED28U) val = c->scb_cfsr;
    else if (aligned == 0xE000ED2CU) val = c->scb_hfsr;
    else if (aligned == 0xE000ED88U) val = c->scb_cpacr;
    else if (aligned == 0xE000EDFCU) val = c->demcr;

    uint32_t sh = (addr & 3U) * 8U;
    if (size == 1U) return (val >> sh) & 0xFFU;
    if (size == 2U) return (val >> sh) & 0xFFFFU;
    return val;
}

void cm4_ppb_write(cm4_t *c, uint32_t addr, uint32_t val, uint32_t size) {
    uint32_t aligned = addr & ~3U;
    if (aligned == 0xE0001000U) c->dwt_ctrl = val;
    else if (aligned == 0xE0001004U) c->dwt_cyccnt = val;
    else if (aligned == 0xE000E010U) c->systick_ctrl = (c->systick_ctrl & (1U << 16)) | (val & 7U);
    else if (aligned == 0xE000E014U) c->systick_load = val & 0x00FFFFFFU;
    else if (aligned == 0xE000E018U) { c->systick_val = 0U; c->systick_ctrl &= ~(1U << 16); }
    else if (aligned >= 0xE000E100U && aligned < 0xE000E120U) {
        uint32_t idx = (aligned - 0xE000E100U) >> 2;
        if (idx < 2U) c->nvic_iser[idx] |= val;
    } else if (aligned >= 0xE000E180U && aligned < 0xE000E1A0U) {
        uint32_t idx = (aligned - 0xE000E180U) >> 2;
        if (idx < 2U) c->nvic_iser[idx] &= ~val;
    } else if (aligned >= 0xE000E200U && aligned < 0xE000E220U) {
        uint32_t idx = (aligned - 0xE000E200U) >> 2;
        if (idx < 2U) c->nvic_ispr[idx] |= val;
    } else if (aligned >= 0xE000E280U && aligned < 0xE000E2A0U) {
        uint32_t idx = (aligned - 0xE000E280U) >> 2;
        if (idx < 2U) c->nvic_ispr[idx] &= ~val;
    } else if (aligned >= 0xE000E400U && aligned < 0xE000E4F0U) {
        uint32_t off = addr - 0xE000E400U;
        if (size == 1U) {
            if (off < CM4_NUM_IRQS) c->nvic_ip[off] = (uint8_t)val;
        } else {
            uint32_t base = aligned - 0xE000E400U;
            for (uint32_t i = 0; i < size && base + i < CM4_NUM_IRQS; i++) {
                c->nvic_ip[base + i] = (uint8_t)((val >> (i * 8U)) & 0xFFU);
            }
        }
    } else if (aligned == 0xE000EF00U) {
        uint32_t irq = val & 0x1FFU;
        if (irq < CM4_NUM_IRQS) cm4_set_irq_pending(c, irq);
    } else if (aligned == 0xE000ED04U) {
        if (val & (1U << 28)) c->scb_icsr_pend |= (1U << 28);
        if (val & (1U << 27)) c->scb_icsr_pend &= ~(1U << 28);
        if (val & (1U << 26)) c->scb_icsr_pend |= (1U << 26);
        if (val & (1U << 25)) c->scb_icsr_pend &= ~(1U << 26);
    } else if (aligned == 0xE000ED08U) c->scb_vtor = val & 0xFFFFFF80U;
    else if (aligned == 0xE000ED0CU) {
        if ((val >> 16) == 0x05FAU) {
            c->scb_aircr = 0xFA050000U | (val & 0x0700U);
            if (val & (1U << 2)) {
                c->sys_reset_req = 1U;
                c->halt_reason = CM4_HALT_RESET;
            }
        }
    } else if (aligned == 0xE000ED10U) c->scb_scr = val;
    else if (aligned == 0xE000ED14U) c->scb_ccr = val;
    else if (aligned >= 0xE000ED18U && aligned < 0xE000ED24U) {
        uint32_t off = addr - 0xE000ED18U;
        if (size == 1U) {
            if (off < 12U) c->scb_shpr[off] = (uint8_t)val;
        } else {
            uint32_t base = aligned - 0xE000ED18U;
            for (uint32_t i = 0; i < size && base + i < 12U; i++) {
                c->scb_shpr[base + i] = (uint8_t)((val >> (i * 8U)) & 0xFFU);
            }
        }
    } else if (aligned == 0xE000ED24U) c->scb_shcsr = val;
    else if (aligned == 0xE000ED28U) c->scb_cfsr &= ~val;
    else if (aligned == 0xE000ED2CU) c->scb_hfsr &= ~val;
    else if (aligned == 0xE000ED88U) c->scb_cpacr = val;
    else if (aligned == 0xE000EDFCU) c->demcr = val;
}

/* =========================================================================
 * VFPv4-SP Coprocessor Execution (hw1: 0xEE.. / 0xEC.. / 0xED..)
 * ========================================================================= */
static uint32_t vfp_expand_imm32(uint32_t imm8) {
    uint32_t sign = (imm8 >> 7) & 1U;
    uint32_t b6 = (imm8 >> 6) & 1U;
    uint32_t exp = ((b6 ? 0U : 1U) << 7) | (b6 ? 0x7CU : 0U) | ((imm8 >> 4) & 3U);
    uint32_t frac = (imm8 & 0xFU) << 19;
    return (sign << 31) | (exp << 23) | frac;
}

static uint64_t vfp_expand_imm64(uint32_t imm8) {
    uint64_t sign = (imm8 >> 7) & 1U;
    uint64_t b6 = (imm8 >> 6) & 1U;
    uint64_t exp = ((b6 ? 0ULL : 1ULL) << 10) | (b6 ? 0x3FCULL : 0ULL) | ((imm8 >> 4) & 3ULL);
    uint64_t frac = (uint64_t)(imm8 & 0xFU) << 48;
    return (sign << 63) | (exp << 52) | frac;
}

static inline uint64_t get_dreg(const cm4_t *c, uint32_t d) {
    return (uint64_t)c->s[d * 2U].u | ((uint64_t)c->s[d * 2U + 1U].u << 32);
}

static inline void set_dreg(cm4_t *c, uint32_t d, uint64_t v) {
    c->s[d * 2U].u = (uint32_t)v;
    c->s[d * 2U + 1U].u = (uint32_t)(v >> 32);
}

static inline int32_t f32_to_s32(const cm4_t *c, float f, bool rz) {
    if (f != f) return 0;
    if (f >= 2147483648.0f) return 2147483647;
    if (f <= -2147483648.0f) return (int32_t)0x80000000U;
    if (rz) return (int32_t)f;
    uint32_t rm = (c->fpscr >> 22) & 3U;
    if (rm == 3U) return (int32_t)f;
    if (rm == 1U) { int32_t t = (int32_t)f; return (f > (float)t) ? t + 1 : t; }
    if (rm == 2U) { int32_t t = (int32_t)f; return (f < (float)t) ? t - 1 : t; }
    /* Round to nearest, ties to even */
    float af = (f < 0.0f) ? -f : f;
    uint32_t i = (uint32_t)af;
    float frac = af - (float)i;
    if (frac > 0.5f || (frac == 0.5f && (i & 1U))) i++;
    return (f < 0.0f) ? -(int32_t)i : (int32_t)i;
}

static inline uint32_t f32_to_u32(const cm4_t *c, float f, bool rz) {
    if (f != f || f <= 0.0f) return 0U;
    if (f >= 4294967296.0f) return 0xFFFFFFFFU;
    if (rz) return (uint32_t)f;
    uint32_t rm = (c->fpscr >> 22) & 3U;
    if (rm == 3U) return (uint32_t)f;
    if (rm == 1U) { uint32_t t = (uint32_t)f; return (f > (float)t) ? t + 1U : t; }
    if (rm == 2U) return (uint32_t)f;
    uint32_t i = (uint32_t)f;
    float frac = f - (float)i;
    if (frac > 0.5f || (frac == 0.5f && (i & 1U))) i++;
    return i;
}

static void exec_vfp(cm4_t *c, uint32_t pc, uint32_t hw1, uint32_t hw2) {
    c->control |= 4U; /* FPCA = 1 */
    uint32_t cp = bits(hw2, 11, 8);
    if (cp != 10U && cp != 11U) {
        undef_insn(c, pc, hw1, hw2, true);
        return;
    }
    bool dp = (cp == 11U);
    uint32_t top = bits(hw1, 11, 8);

    /* VLDR / VSTR / VLDM / VSTM / VPUSH / VPOP */
    if ((top & 0xEU) == 0xCU || (top & 0xFU) == 0xDU) {
        bool P = (hw1 >> 8) & 1U;
        bool U = (hw1 >> 7) & 1U;
        bool D = (hw1 >> 6) & 1U;
        bool W = (hw1 >> 5) & 1U;
        bool L = (hw1 >> 4) & 1U;
        uint32_t rn = bits(hw1, 3, 0);
        uint32_t vd = dp ? ((D << 4) | bits(hw2, 15, 12)) : ((bits(hw2, 15, 12) << 1) | D);
        uint32_t imm8 = bits(hw2, 7, 0);
        uint32_t base = (rn == 15U) ? ((pc + 4U) & ~3U) : c->r[rn];

        if (P && !W) {
            /* VLDR / VSTR */
            int32_t off = (int32_t)(imm8 << 2);
            uint32_t addr = U ? (base + (uint32_t)off) : (base - (uint32_t)off);
            if (!dp) {
                if (L) c->s[vd].u = rd32(c, addr);
                else   wr32(c, addr, c->s[vd].u);
            } else {
                uint32_t lo = vd & 15U;
                if (L) {
                    set_dreg(c, lo, (uint64_t)rd32(c, addr) | ((uint64_t)rd32(c, addr + 4U) << 32));
                } else {
                    uint64_t dv = get_dreg(c, lo);
                    wr32(c, addr, (uint32_t)dv);
                    wr32(c, addr + 4U, (uint32_t)(dv >> 32));
                }
            }
            c->cycles += 2U;
            return;
        }
        /* VLDM / VSTM / VPUSH / VPOP */
        uint32_t regs = dp ? (imm8 >> 1) : imm8;
        uint32_t nbytes = regs * (dp ? 8U : 4U);
        uint32_t addr = (P && !U) ? (base - nbytes) : base;
        if (!dp) {
            for (uint32_t i = 0; i < regs && (vd + i) < 32U; i++) {
                if (L) c->s[vd + i].u = rd32(c, addr + i * 4U);
                else   wr32(c, addr + i * 4U, c->s[vd + i].u);
            }
        } else {
            for (uint32_t i = 0; i < regs && (vd + i) < 16U; i++) {
                if (L) set_dreg(c, vd + i, (uint64_t)rd32(c, addr + i * 8U) | ((uint64_t)rd32(c, addr + i * 8U + 4U) << 32));
                else {
                    uint64_t dv = get_dreg(c, vd + i);
                    wr32(c, addr + i * 8U, (uint32_t)dv);
                    wr32(c, addr + i * 8U + 4U, (uint32_t)(dv >> 32));
                }
            }
        }
        if (W) {
            c->r[rn] = U ? (base + nbytes) : (base - nbytes);
        }
        c->cycles += regs + 1U;
        return;
    }

    /* VMOV between core and FP registers */
    if (top == 0xEU && ((hw2 >> 4) & 1U) == 1U) {
        uint32_t opc1 = bits(hw1, 7, 5);
        uint32_t opc2 = bits(hw2, 6, 5);
        uint32_t rt = bits(hw2, 15, 12);
        uint32_t vn = (bits(hw1, 3, 0) << 1) | ((hw2 >> 7) & 1U);
        bool to_arm = ((hw1 >> 4) & 1U) != 0U;
        if (!dp && opc1 == 0U && opc2 == 0U) {
            /* VMOV Sn <-> Rt */
            if (to_arm) c->r[rt] = c->s[vn].u;
            else        c->s[vn].u = c->r[rt];
            c->cycles += 1U;
            return;
        }
        if (!dp && opc1 == 7U && opc2 == 0U) {
            if (to_arm) {
                /* VMRS Rt, FPSCR */
                if (rt == 15U) {
                    c->apsr = (c->apsr & ~0xF0000000U) | (c->fpscr & 0xF0000000U);
                } else {
                    c->r[rt] = c->fpscr;
                }
            } else {
                /* VMSR FPSCR, Rt */
                c->fpscr = c->r[rt];
            }
            c->cycles += 1U;
            return;
        }
        undef_insn(c, pc, hw1, hw2, true);
        return;
    }

    /* VMOV between two core regs and two single/one double */
    if (top == 0xCU && bits(hw1, 7, 5) == 2U) {
        bool to_arm = ((hw1 >> 4) & 1U) != 0U;
        uint32_t rt2 = bits(hw1, 3, 0);
        uint32_t rt = bits(hw2, 15, 12);
        uint32_t m = (hw2 >> 5) & 1U;
        if (!dp) {
            uint32_t vm = (bits(hw2, 3, 0) << 1) | m;
            if (to_arm) { c->r[rt] = c->s[vm].u; c->r[rt2] = c->s[vm + 1U].u; }
            else        { c->s[vm].u = c->r[rt]; c->s[vm + 1U].u = c->r[rt2]; }
        } else {
            uint32_t dm = (m << 4) | bits(hw2, 3, 0);
            if (dm < 16U) {
                if (to_arm) { uint64_t dv = get_dreg(c, dm); c->r[rt] = (uint32_t)dv; c->r[rt2] = (uint32_t)(dv >> 32); }
                else        { set_dreg(c, dm, (uint64_t)c->r[rt] | ((uint64_t)c->r[rt2] << 32)); }
            }
        }
        c->cycles += 1U;
        return;
    }

    /* VFP Data Processing (top == 0xE, bit4 of hw2 == 0) */
    if (top == 0xEU && ((hw2 >> 4) & 1U) == 0U) {
        uint32_t opc1 = bits(hw1, 7, 4);
        uint32_t D = (hw1 >> 6) & 1U;
        uint32_t N = (hw2 >> 7) & 1U;
        uint32_t M = (hw2 >> 5) & 1U;
        uint32_t opc2 = bits(hw1, 3, 0);
        uint32_t opc3 = bits(hw2, 7, 6);
        uint32_t vd = dp ? ((D << 4) | bits(hw2, 15, 12)) : ((bits(hw2, 15, 12) << 1) | D);
        uint32_t vn = dp ? ((N << 4) | bits(hw1, 3, 0))   : ((bits(hw1, 3, 0) << 1) | N);
        uint32_t vm = dp ? ((M << 4) | bits(hw2, 3, 0))   : ((bits(hw2, 3, 0) << 1) | M);
        uint32_t op = opc1 & 0xBU; /* ignore D bit */

        if (!dp) {
            float fn = f32_flush_in(c, c->s[vn].u);
            float fm = f32_flush_in(c, c->s[vm].u);
            float fd = f32_flush_in(c, c->s[vd].u);
            bool op_bit = (opc3 & 1U) != 0U;

            switch (op) {
                case 0x0: /* VMLA / VMLS */
                    c->s[vd].u = f32_flush_out(c, op_bit ? (fd - fn * fm) : (fd + fn * fm));
                    c->cycles += 3U; return;
                case 0x1: /* VNMLS / VNMLA */
                    c->s[vd].u = f32_flush_out(c, op_bit ? (-(fd + fn * fm)) : (fn * fm - fd));
                    c->cycles += 3U; return;
                case 0x2: /* VMUL / VNMUL */
                    c->s[vd].u = f32_flush_out(c, op_bit ? (-(fn * fm)) : (fn * fm));
                    c->cycles += 1U; return;
                case 0x3: /* VADD / VSUB */
                    c->s[vd].u = f32_flush_out(c, op_bit ? (fn - fm) : (fn + fm));
                    c->cycles += 1U; return;
                case 0x8: /* VDIV */
                    c->s[vd].u = f32_flush_out(c, fn / fm);
                    c->cycles += 14U; return;
                case 0x9: /* VFNMA (op_bit=1: -fd - fn*fm) / VFNMS (op_bit=0: -fd + fn*fm) */
                    c->s[vd].u = f32_flush_out(c, op_bit ? emu_fmaf(-fn, fm, -fd) : emu_fmaf(fn, fm, -fd));
                    c->cycles += 3U; return;
                case 0xA: /* VFMA / VFMS */
                    c->s[vd].u = f32_flush_out(c, op_bit ? emu_fmaf(-fn, fm, fd) : emu_fmaf(fn, fm, fd));
                    c->cycles += 3U; return;
                case 0xB:
                    if ((opc3 & 1U) == 0U) {
                        /* VMOV immediate */
                        uint32_t imm8 = (bits(hw1, 3, 0) << 4) | bits(hw2, 3, 0);
                        c->s[vd].u = vfp_expand_imm32(imm8);
                        c->cycles += 1U;
                        return;
                    }
                    /* Other unary / convert */
                    switch (opc2) {
                        case 0x0:
                            if ((opc3 & 2U) == 0U) c->s[vd].u = c->s[vm].u;            /* VMOV reg */
                            else                   c->s[vd].u = c->s[vm].u & 0x7FFFFFFFU; /* VABS */
                            c->cycles += 1U; return;
                        case 0x1:
                            if ((opc3 & 2U) == 0U) c->s[vd].u = c->s[vm].u ^ 0x80000000U; /* VNEG */
                            else                   c->s[vd].u = f32_flush_out(c, f32_sqrt_soft(fm)); /* VSQRT */
                            c->cycles += ((opc3 & 2U) ? 14U : 1U); return;
                        case 0x4: /* VCMP / VCMPE */
                        case 0x5: { /* VCMP #0.0 / VCMPE #0.0 */
                            uint32_t ua = c->s[vd].u;
                            uint32_t ub = (opc2 == 0x5) ? 0U : c->s[vm].u;
                            float a = f32_flush_in(c, ua);
                            float b = f32_flush_in(c, ub);
                            uint32_t nzcv;
                            if (f32_is_nan(ua) || f32_is_nan(ub)) nzcv = 0x30000000U;
                            else if (a == b) nzcv = 0x60000000U;
                            else if (a < b)  nzcv = 0x80000000U;
                            else             nzcv = 0x20000000U;
                            c->fpscr = (c->fpscr & ~0xF0000000U) | nzcv;
                            c->cycles += 1U; return;
                        }
                        case 0x7: { /* VCVT.F64.F32 */
                            uint32_t dd = (D << 4) | bits(hw2, 15, 12);
                            union { double d; uint64_t u; } du;
                            du.d = (double)fm;
                            if (dd < 16U) set_dreg(c, dd, du.u);
                            c->cycles += 1U; return;
                        }
                        case 0x8: { /* VCVT.F32.{U32,S32} */
                            bool is_signed = (opc3 & 2U) != 0U;
                            c->s[vd].u = f32_flush_out(c, is_signed ? (float)(int32_t)c->s[vm].u : (float)c->s[vm].u);
                            c->cycles += 1U; return;
                        }
                        case 0xA: /* VCVT.F32.{S16,S32} fixed-point */
                        case 0xB: { /* VCVT.F32.{U16,U32} fixed-point */
                            bool is_unsigned = (opc2 == 0xBU);
                            bool sx32 = ((hw2 >> 7) & 1U) != 0U;
                            uint32_t imm5 = (bits(hw2, 3, 0) << 1) | ((hw2 >> 5) & 1U);
                            uint32_t fbits = (sx32 ? 32U : 16U) - imm5;
                            float denom = (float)(1ULL << fbits);
                            float fv;
                            if (is_unsigned) {
                                uint32_t uv = sx32 ? c->s[vd].u : (c->s[vd].u & 0xFFFFU);
                                fv = (float)uv / denom;
                            } else {
                                int32_t sv = sx32 ? c->s[vd].i : (int32_t)(int16_t)(c->s[vd].u & 0xFFFFU);
                                fv = (float)sv / denom;
                            }
                            c->s[vd].u = f32_flush_out(c, fv);
                            c->cycles += 1U; return;
                        }
                        case 0xC: /* VCVT.U32.F32 */
                            c->s[vd].u = f32_to_u32(c, fm, (opc3 & 2U) != 0U);
                            c->cycles += 1U; return;
                        case 0xD: /* VCVT.S32.F32 */
                            c->s[vd].i = f32_to_s32(c, fm, (opc3 & 2U) != 0U);
                            c->cycles += 1U; return;
                        case 0xE: /* VCVT.{S16,S32}.F32 fixed-point */
                        case 0xF: { /* VCVT.{U16,U32}.F32 fixed-point */
                            bool is_unsigned = (opc2 == 0xFU);
                            bool sx32 = ((hw2 >> 7) & 1U) != 0U;
                            uint32_t imm5 = (bits(hw2, 3, 0) << 1) | ((hw2 >> 5) & 1U);
                            uint32_t fbits = (sx32 ? 32U : 16U) - imm5;
                            float scaled = f32_flush_in(c, c->s[vd].u) * (float)(1ULL << fbits);
                            if (is_unsigned) {
                                uint32_t uv = f32_to_u32(c, scaled, true);
                                if (!sx32 && uv > 0xFFFFU) uv = 0xFFFFU;
                                c->s[vd].u = uv;
                            } else {
                                int32_t sv = f32_to_s32(c, scaled, true);
                                if (!sx32) { if (sv > 32767) sv = 32767; else if (sv < -32768) sv = -32768; }
                                c->s[vd].i = sv;
                            }
                            c->cycles += 1U; return;
                        }
                        default: break;
                    }
                    break;
                default: break;
            }
        } else {
            /* Minimal double-precision VFP support (for occasional soft-float/double promotion) */
            if (vd >= 16U || vn >= 16U || vm >= 16U) { undef_insn(c, pc, hw1, hw2, true); return; }
            union { double d; uint64_t u; } dn, dm, dd;
            dn.u = get_dreg(c, vn);
            dm.u = get_dreg(c, vm);
            dd.u = get_dreg(c, vd);
            bool op_bit = (opc3 & 1U) != 0U;
            switch (op) {
                case 0x0: dd.d = op_bit ? (dd.d - dn.d * dm.d) : (dd.d + dn.d * dm.d); set_dreg(c, vd, dd.u); c->cycles += 4U; return;
                case 0x2: dd.d = op_bit ? -(dn.d * dm.d) : (dn.d * dm.d); set_dreg(c, vd, dd.u); c->cycles += 2U; return;
                case 0x3: dd.d = op_bit ? (dn.d - dm.d) : (dn.d + dm.d); set_dreg(c, vd, dd.u); c->cycles += 2U; return;
                case 0x8: dd.d = dn.d / dm.d; set_dreg(c, vd, dd.u); c->cycles += 20U; return;
                case 0xB:
                    if ((opc3 & 1U) == 0U) {
                        uint32_t imm8 = (bits(hw1, 3, 0) << 4) | bits(hw2, 3, 0);
                        set_dreg(c, vd, vfp_expand_imm64(imm8));
                        c->cycles += 1U; return;
                    }
                    if (opc2 == 0x7) {
                        uint32_t sd = (bits(hw2, 15, 12) << 1) | D;
                        c->s[sd].u = f32_flush_out(c, (float)dm.d);
                        c->cycles += 1U; return;
                    }
                    if (opc2 == 0x0) { set_dreg(c, vd, (opc3 & 2U) ? (dm.u & 0x7FFFFFFFFFFFFFFFULL) : dm.u); c->cycles += 1U; return; }
                    if (opc2 == 0x1) { set_dreg(c, vd, (opc3 & 2U) ? ({ union { double d; uint64_t u; } t; t.d = __builtin_sqrt(dm.d); t.u; }) : (dm.u ^ 0x8000000000000000ULL)); c->cycles += 2U; return; }
                    if (opc2 == 0x4 || opc2 == 0x5) {
                        double b = (opc2 == 0x5) ? 0.0 : dm.d;
                        uint32_t nzcv = (dd.d != dd.d || b != b) ? 0x30000000U : (dd.d == b ? 0x60000000U : (dd.d < b ? 0x80000000U : 0x20000000U));
                        c->fpscr = (c->fpscr & ~0xF0000000U) | nzcv;
                        c->cycles += 1U; return;
                    }
                    break;
                default: break;
            }
        }
    }
    undef_insn(c, pc, hw1, hw2, true);
}

/* =========================================================================
 * 32-bit Thumb-2 Execution
 * ========================================================================= */
static uint32_t exec_dp_op(cm4_t *c, uint32_t op, uint32_t rn_val, uint32_t rhs, bool S, bool shift_carry) {
    bool cin = (c->apsr & APSR_C) != 0U;
    bool cout = false, ovf = false;
    uint32_t res = 0U;
    switch (op) {
        case 0x0: res = rn_val & rhs; if (S) set_nzc(c, res, shift_carry); break; /* AND / TST */
        case 0x1: res = rn_val & ~rhs; if (S) set_nzc(c, res, shift_carry); break; /* BIC */
        case 0x2: res = rn_val | rhs; if (S) set_nzc(c, res, shift_carry); break; /* ORR / MOV */
        case 0x3: res = rn_val | ~rhs; if (S) set_nzc(c, res, shift_carry); break; /* ORN / MVN */
        case 0x4: res = rn_val ^ rhs; if (S) set_nzc(c, res, shift_carry); break; /* EOR / TEQ */
        case 0x6: res = (rn_val >> 16); (void)res; break;
        case 0x8: res = add_with_carry(rn_val, rhs, 0U, &cout, &ovf); if (S) set_nzcv(c, res, cout, ovf); break; /* ADD / CMN */
        case 0xA: res = add_with_carry(rn_val, rhs, cin ? 1U : 0U, &cout, &ovf); if (S) set_nzcv(c, res, cout, ovf); break; /* ADC */
        case 0xB: res = add_with_carry(rn_val, ~rhs, cin ? 1U : 0U, &cout, &ovf); if (S) set_nzcv(c, res, cout, ovf); break; /* SBC */
        case 0xD: res = add_with_carry(rn_val, ~rhs, 1U, &cout, &ovf); if (S) set_nzcv(c, res, cout, ovf); break; /* SUB / CMP */
        case 0xE: res = add_with_carry(~rn_val, rhs, 1U, &cout, &ovf); if (S) set_nzcv(c, res, cout, ovf); break; /* RSB */
        default: break;
    }
    return res;
}

static void exec_thumb32(cm4_t *c, uint32_t pc, uint32_t hw1, uint32_t hw2) {
    uint32_t op1 = bits(hw1, 12, 11);
    uint32_t op2 = bits(hw1, 10, 4);
    uint32_t op  = (hw2 >> 15) & 1U;

    /* Coprocessor / VFP (hw1 = 0xEC00..0xEFFF: 0b1110_11xx_xxxx_xxxx) */
    if ((hw1 & 0xFC00U) == 0xEC00U) {
        exec_vfp(c, pc, hw1, hw2);
        return;
    }

    /* Load/store multiple (op1 == 1, (op2 & 0x64) == 0) */
    if (op1 == 1U && (op2 & 0x64U) == 0U) {
        bool W = (hw1 >> 5) & 1U;
        bool L = (hw1 >> 4) & 1U;
        uint32_t rn = bits(hw1, 3, 0);
        uint32_t mode = bits(hw1, 8, 7); /* 01=IA, 10=DB */
        uint32_t list = hw2;
        uint32_t cnt = 0U;
        for (uint32_t i = 0; i < 16U; i++) if (list & (1U << i)) cnt++;
        uint32_t base = c->r[rn];
        uint32_t addr = (mode == 2U) ? (base - cnt * 4U) : base;
        bool has_pc = false;
        uint32_t pc_val = 0U;
        for (uint32_t i = 0; i < 16U; i++) {
            if (!(list & (1U << i))) continue;
            if (L) {
                uint32_t v = rd32(c, addr);
                if (i == 15U) { has_pc = true; pc_val = v; }
                else c->r[i] = v;
            } else {
                wr32(c, addr, c->r[i]);
            }
            addr += 4U;
        }
        /* Writeback MUST occur before LoadWritePC() / EXC_RETURN so SP points to exception frame */
        if (W) c->r[rn] = (mode == 2U) ? (base - cnt * 4U) : (base + cnt * 4U);
        if (has_pc) { branch_pc(c, pc_val, true); c->in_it_branch = true; }
        c->cycles += cnt + 1U;
        return;
    }

    /* Load/store dual, exclusive, table branch (op1 == 1, (op2 & 0x64) == 0x04) */
    if (op1 == 1U && (op2 & 0x64U) == 0x04U) {
        uint32_t rn = bits(hw1, 3, 0);
        uint32_t rt = bits(hw2, 15, 12);
        uint32_t rt2 = bits(hw2, 11, 8);
        bool P = (hw1 >> 8) & 1U;
        bool U = (hw1 >> 7) & 1U;
        bool W = (hw1 >> 5) & 1U;
        bool L = (hw1 >> 4) & 1U;
        if (!P && !W && U && L && bits(hw2, 15, 6) == 0x3C0U) {
            /* TBB / TBH (0xE8D_ 0xF00_/0xF01_) */
            uint32_t rm = bits(hw2, 3, 0);
            bool H = ((hw2 >> 4) & 1U) != 0U;
            uint32_t base = (rn == 15U) ? (pc + 4U) : c->r[rn];
            uint32_t off = H ? ((uint32_t)rd16(c, base + c->r[rm] * 2U) * 2U)
                             : ((uint32_t)rd8(c, base + c->r[rm]) * 2U);
            c->r[15] = (pc + 4U + off) & ~1U;
            c->cycles += 3U;
            return;
        }
        if (!P && !W && !U && !L) {
            /* STREX (0xE84_) */
            uint32_t rd = bits(hw2, 11, 8);
            uint32_t addr = c->r[rn] + (bits(hw2, 7, 0) << 2);
            if (c->excl_valid && c->excl_addr == addr) {
                wr32(c, addr, c->r[rt]);
                c->r[rd] = 0U;
                c->excl_valid = false;
            } else {
                c->r[rd] = 1U;
            }
            c->cycles += 2U;
            return;
        }
        if (!P && !W && !U && L) {
            /* LDREX (0xE85_) */
            uint32_t addr = c->r[rn] + (bits(hw2, 7, 0) << 2);
            c->r[rt] = rd32(c, addr);
            c->excl_valid = true;
            c->excl_addr = addr;
            c->cycles += 2U;
            return;
        }
        if (P || W) {
            /* LDRD / STRD */
            uint32_t off = bits(hw2, 7, 0) << 2;
            uint32_t base = (rn == 15U) ? ((pc + 4U) & ~3U) : c->r[rn];
            uint32_t eff = U ? (base + off) : (base - off);
            uint32_t addr = P ? eff : base;
            if (L) { c->r[rt] = rd32(c, addr); c->r[rt2] = rd32(c, addr + 4U); }
            else   { wr32(c, addr, c->r[rt]); wr32(c, addr + 4U, c->r[rt2]); }
            if (W) c->r[rn] = eff;
            c->cycles += 3U;
            return;
        }
        undef_insn(c, pc, hw1, hw2, true);
        return;
    }

    /* Data-processing shifted register (op1 == 1, (op2 & 0x60) == 0x20) */
    if (op1 == 1U && (op2 & 0x60U) == 0x20U) {
        uint32_t dpop = bits(hw1, 8, 5);
        bool S = (hw1 >> 4) & 1U;
        uint32_t rn = bits(hw1, 3, 0);
        uint32_t rd = bits(hw2, 11, 8);
        uint32_t rm = bits(hw2, 3, 0);
        uint32_t stype = bits(hw2, 5, 4);
        uint32_t samt = (bits(hw2, 14, 12) << 2) | bits(hw2, 7, 6);
        bool sc = (c->apsr & APSR_C) != 0U;
        uint32_t rhs;
        if (stype == 3U && samt == 0U) {
            /* RRX */
            sc = (c->r[rm] & 1U) != 0U;
            rhs = ((c->apsr & APSR_C) ? 0x80000000U : 0U) | (c->r[rm] >> 1);
        } else {
            uint32_t eff_amt = ((stype == 1U || stype == 2U) && samt == 0U) ? 32U : samt;
            rhs = shift_c(c->r[rm], stype, eff_amt, (c->apsr & APSR_C) ? 1U : 0U, &sc);
        }
        uint32_t rn_val = (rn == 15U) ? 0U : c->r[rn];
        if (dpop == 6U) {
            /* PKHBT / PKHTB */
            bool tb = ((hw2 >> 5) & 1U) != 0U;
            uint32_t r = tb ? ((rn_val & 0xFFFF0000U) | (rhs & 0xFFFFU)) : ((rn_val & 0xFFFFU) | (rhs & 0xFFFF0000U));
            c->r[rd] = r;
        } else {
            uint32_t res = exec_dp_op(c, dpop, rn_val, rhs, S, sc);
            if (rd != 15U) c->r[rd] = res;
        }
        c->cycles += 1U;
        return;
    }

    /* Branches, Miscellaneous Control, Hints (op1 == 2, op == 1) */
    if (op1 == 2U && op == 1U) {
        uint32_t b_op = bits(hw2, 14, 12);
        if ((b_op & 5U) == 1U || (b_op & 5U) == 5U) {
            /* B.W / BL */
            bool link = (b_op & 4U) != 0U;
            bool bx_x = (b_op & 2U) == 0U;
            uint32_t S = (hw1 >> 10) & 1U;
            uint32_t J1 = (hw2 >> 13) & 1U;
            uint32_t J2 = (hw2 >> 11) & 1U;
            uint32_t I1 = (~(J1 ^ S)) & 1U;
            uint32_t I2 = (~(J2 ^ S)) & 1U;
            uint32_t imm25 = (S << 24) | (I1 << 23) | (I2 << 22) | (bits(hw1, 9, 0) << 12) | (bits(hw2, 10, 0) << 1);
            int32_t off = sextend(imm25, 25U);
            if (link) c->r[14] = (pc + 4U) | 1U;
            uint32_t target = pc + 4U + (uint32_t)off;
            if (link && bx_x) target &= ~3U;
            c->r[15] = target & ~1U;
            c->cycles += 2U;
            return;
        }
        if ((b_op & 5U) == 0U) {
            uint32_t cond = bits(hw1, 9, 6);
            if (cond < 14U) {
                /* Conditional B.W */
                if (cond_pass(c, cond)) {
                    uint32_t S = (hw1 >> 10) & 1U;
                    uint32_t J1 = (hw2 >> 13) & 1U;
                    uint32_t J2 = (hw2 >> 11) & 1U;
                    uint32_t imm21 = (S << 20) | (J2 << 19) | (J1 << 18) | (bits(hw1, 5, 0) << 12) | (bits(hw2, 10, 0) << 1);
                    c->r[15] = (pc + 4U + (uint32_t)sextend(imm21, 21U)) & ~1U;
                    c->cycles += 2U;
                } else {
                    c->cycles += 1U;
                }
                return;
            }
            /* Misc control (DSB/DMB/ISB/MSR/MRS/CLREX) */
            uint32_t sub = bits(hw1, 6, 4);
            if (sub == 3U && bits(hw2, 11, 8) == 15U) {
                /* NOP / DSB / DMB / ISB / CLREX */
                if (bits(hw2, 7, 4) == 2U) c->excl_valid = false;
                c->cycles += 1U;
                return;
            }
            if (sub == 0U || sub == 1U) {
                /* MSR SYSm, Rn */
                uint32_t sysm = bits(hw2, 7, 0);
                uint32_t val = c->r[bits(hw1, 3, 0)];
                if (sysm == 0U || sysm == 1U || sysm == 2U || sysm == 3U) {
                    uint32_t mask = bits(hw2, 11, 10);
                    if (mask == 0U) mask = 3U;
                    if (mask & 2U) c->apsr = (c->apsr & ~0xF8000000U) | (val & 0xF8000000U);
                    if (mask & 1U) c->apsr = (c->apsr & ~0x000F0000U) | (val & 0x000F0000U);
                } else if (sysm == 8U) {
                    sync_sp_out(c); c->msp = val; sync_sp_in(c);
                } else if (sysm == 9U) {
                    sync_sp_out(c); c->psp = val; sync_sp_in(c);
                } else if (sysm == 16U) {
                    c->primask = (uint8_t)(val & 1U);
                } else if (sysm == 17U || sysm == 18U) {
                    c->basepri = (uint8_t)(val & 0xFFU);
                } else if (sysm == 19U) {
                    c->faultmask = (uint8_t)(val & 1U);
                } else if (sysm == 20U) {
                    sync_sp_out(c); c->control = (uint8_t)(val & 7U); sync_sp_in(c);
                }
                c->cycles += 1U;
                return;
            }
            if (sub == 6U || sub == 7U) {
                /* MRS Rd, SYSm */
                uint32_t rd = bits(hw2, 11, 8);
                uint32_t sysm = bits(hw2, 7, 0);
                uint32_t val = 0U;
                sync_sp_out(c);
                if (sysm == 0U)      val = c->apsr;
                else if (sysm == 1U) val = c->apsr | (c->ipsr & 0x1FFU);
                else if (sysm == 2U) val = c->apsr | (1U << 24);
                else if (sysm == 3U) val = get_xpsr(c);
                else if (sysm == 5U) val = c->ipsr & 0x1FFU;
                else if (sysm == 6U) val = 1U << 24;
                else if (sysm == 8U) val = c->msp;
                else if (sysm == 9U) val = c->psp;
                else if (sysm == 16U) val = c->primask;
                else if (sysm == 17U) val = c->basepri;
                else if (sysm == 19U) val = c->faultmask;
                else if (sysm == 20U) val = c->control;
                c->r[rd] = val;
                c->cycles += 1U;
                return;
            }
        }
        undef_insn(c, pc, hw1, hw2, true);
        return;
    }

    /* Data-processing modified immediate / plain binary immediate (op1 == 2, op == 0) */
    if (op1 == 2U && op == 0U) {
        uint32_t i_bit = (hw1 >> 10) & 1U;
        uint32_t imm3 = bits(hw2, 14, 12);
        uint32_t rd = bits(hw2, 11, 8);
        uint32_t imm8 = bits(hw2, 7, 0);
        uint32_t rn = bits(hw1, 3, 0);
        uint32_t imm12 = (i_bit << 11) | (imm3 << 8) | imm8;

        if ((op2 & 0x20U) == 0U) {
            /* Modified immediate */
            uint32_t dpop = bits(hw1, 8, 5);
            bool S = (hw1 >> 4) & 1U;
            bool sc = (c->apsr & APSR_C) != 0U;
            uint32_t rhs = thumb_expand_imm_c(imm12, sc ? 1U : 0U, &sc);
            uint32_t rn_val = (rn == 15U) ? 0U : c->r[rn];
            uint32_t res = exec_dp_op(c, dpop, rn_val, rhs, S, sc);
            if (rd != 15U) c->r[rd] = res;
            c->cycles += 1U;
            return;
        }
        /* Plain binary immediate: MOVW, MOVT, ADDW, SUBW, UBFX, SBFX, BFI, BFC, SSAT, USAT */
        uint32_t bop = bits(hw1, 8, 4);
        uint32_t imm16 = (bits(hw1, 3, 0) << 12) | imm12;
        if (bop == 0x04U) { c->r[rd] = imm16; c->cycles += 1U; return; } /* MOVW */
        if (bop == 0x0CU) { c->r[rd] = (c->r[rd] & 0x0000FFFFU) | (imm16 << 16); c->cycles += 1U; return; } /* MOVT */
        if (bop == 0x00U) { c->r[rd] = ((rn == 15U) ? ((pc + 4U) & ~3U) : c->r[rn]) + imm12; c->cycles += 1U; return; } /* ADDW / ADR */
        if (bop == 0x0AU) { c->r[rd] = ((rn == 15U) ? ((pc + 4U) & ~3U) : c->r[rn]) - imm12; c->cycles += 1U; return; } /* SUBW / ADR */
        if (bop == 0x14U || bop == 0x1CU) {
            /* SBFX / UBFX */
            uint32_t lsb = (imm3 << 2) | bits(hw2, 7, 6);
            uint32_t w = bits(hw2, 4, 0) + 1U;
            uint32_t val = (c->r[rn] >> lsb) & ((w == 32U) ? 0xFFFFFFFFU : ((1U << w) - 1U));
            if (bop == 0x14U && w < 32U) val = (uint32_t)sextend(val, w);
            c->r[rd] = val;
            c->cycles += 1U; return;
        }
        if (bop == 0x16U) {
            /* BFI / BFC */
            uint32_t lsb = (imm3 << 2) | bits(hw2, 7, 6);
            uint32_t msb = bits(hw2, 4, 0);
            uint32_t w = (msb >= lsb) ? (msb - lsb + 1U) : 1U;
            uint32_t mask = ((w == 32U) ? 0xFFFFFFFFU : ((1U << w) - 1U)) << lsb;
            uint32_t src = (rn == 15U) ? 0U : c->r[rn];
            c->r[rd] = (c->r[rd] & ~mask) | ((src << lsb) & mask);
            c->cycles += 1U; return;
        }
        if (bop == 0x10U || bop == 0x12U || bop == 0x18U || bop == 0x1AU) {
            /* SSAT / SSAT16 / USAT / USAT16 */
            bool is_usat = (bop & 8U) != 0U;
            uint32_t sat_w = bits(hw2, 4, 0);
            uint32_t samt = (imm3 << 2) | bits(hw2, 7, 6);
            bool asr = (bop & 2U) != 0U;
            if (asr && samt == 0U) {
                /* SSAT16 / USAT16 */
                int32_t v0 = (int32_t)(int16_t)(c->r[rn] & 0xFFFFU);
                int32_t v1 = (int32_t)(int16_t)(c->r[rn] >> 16);
                if (is_usat) {
                    int32_t hi = (int32_t)((1U << sat_w) - 1U);
                    if (v0 > hi) { v0 = hi; c->apsr |= APSR_Q; } else if (v0 < 0) { v0 = 0; c->apsr |= APSR_Q; }
                    if (v1 > hi) { v1 = hi; c->apsr |= APSR_Q; } else if (v1 < 0) { v1 = 0; c->apsr |= APSR_Q; }
                } else {
                    uint32_t sw = sat_w + 1U;
                    int32_t hi = (int32_t)((1U << (sw - 1U)) - 1U);
                    int32_t lo = -(int32_t)(1U << (sw - 1U));
                    if (v0 > hi) { v0 = hi; c->apsr |= APSR_Q; } else if (v0 < lo) { v0 = lo; c->apsr |= APSR_Q; }
                    if (v1 > hi) { v1 = hi; c->apsr |= APSR_Q; } else if (v1 < lo) { v1 = lo; c->apsr |= APSR_Q; }
                }
                c->r[rd] = ((uint32_t)(uint16_t)v0) | (((uint32_t)(uint16_t)v1) << 16);
                c->cycles += 1U; return;
            }
            int32_t val = asr ? ((int32_t)c->r[rn] >> (samt ? samt : 32U)) : ((int32_t)(c->r[rn] << samt));
            if (is_usat) {
                int32_t hi = (int32_t)((1U << sat_w) - 1U);
                if (val > hi) { val = hi; c->apsr |= APSR_Q; }
                else if (val < 0) { val = 0; c->apsr |= APSR_Q; }
                c->r[rd] = (uint32_t)val;
            } else {
                uint32_t sw = sat_w + 1U;
                int32_t hi = (int32_t)((1U << (sw - 1U)) - 1U);
                int32_t lo = -(int32_t)(1U << (sw - 1U));
                if (val > hi) { val = hi; c->apsr |= APSR_Q; }
                else if (val < lo) { val = lo; c->apsr |= APSR_Q; }
                c->r[rd] = (uint32_t)val;
            }
            c->cycles += 1U; return;
        }
        undef_insn(c, pc, hw1, hw2, true);
        return;
    }

    /* op1 == 3: Loads/Stores, Data-processing (register), Multiply, Divide */
    if (op1 == 3U) {
        /* Single Load / Store (op2 0x00..0x1F) */
        if ((op2 & 0x60U) == 0x00U) {
            bool L = (hw1 >> 4) & 1U;
            uint32_t sz = bits(hw1, 6, 5); /* 0=B, 1=H, 2=W */
            bool is_signed = (hw1 >> 8) & 1U;
            uint32_t rn = bits(hw1, 3, 0);
            uint32_t rt = bits(hw2, 15, 12);
            uint32_t addr = 0U;
            if (rn == 15U && L) {
                /* Literal */
                uint32_t off = bits(hw2, 11, 0);
                uint32_t base = (pc + 4U) & ~3U;
                addr = ((hw1 >> 7) & 1U) ? (base + off) : (base - off);
            } else if ((hw1 >> 7) & 1U) {
                /* imm12 */
                addr = c->r[rn] + bits(hw2, 11, 0);
            } else if ((hw2 >> 11) & 1U) {
                /* imm8 / pre-post */
                bool P = (hw2 >> 10) & 1U;
                bool U = (hw2 >> 9) & 1U;
                bool W = (hw2 >> 8) & 1U;
                uint32_t off = bits(hw2, 7, 0);
                uint32_t eff = U ? (c->r[rn] + off) : (c->r[rn] - off);
                addr = P ? eff : c->r[rn];
                if (W) c->r[rn] = eff;
            } else {
                /* register shifted */
                uint32_t rm = bits(hw2, 3, 0);
                uint32_t sh = bits(hw2, 5, 4);
                addr = c->r[rn] + (c->r[rm] << sh);
            }

            if (L) {
                uint32_t v;
                if (sz == 0U) {
                    v = rd8(c, addr);
                    if (is_signed) v = (uint32_t)(int32_t)(int8_t)v;
                } else if (sz == 1U) {
                    v = rd16(c, addr);
                    if (is_signed) v = (uint32_t)(int32_t)(int16_t)v;
                } else {
                    v = rd32(c, addr);
                }
                if (rt == 15U) branch_pc(c, v, true);
                else c->r[rt] = v;
            } else {
                if (sz == 0U) wr8(c, addr, c->r[rt]);
                else if (sz == 1U) wr16(c, addr, c->r[rt]);
                else wr32(c, addr, c->r[rt]);
            }
            c->cycles += 2U;
            return;
        }

        /* Data-processing (register): LSL/LSR/ASR/ROR, SXT/UXT, CLZ, RBIT, REV, DSP SIMD (op2 0x20..0x2F) */
        if ((op2 & 0x70U) == 0x20U) {
            uint32_t rn = bits(hw1, 3, 0);
            uint32_t rd = bits(hw2, 11, 8);
            uint32_t rm = bits(hw2, 3, 0);
            uint32_t d1 = bits(hw1, 7, 4);
            uint32_t d2 = bits(hw2, 7, 4);
            bool is_hi = ((hw1 >> 7) & 1U) != 0U;
            bool S = (hw1 >> 4) & 1U;
            if (!is_hi && (d1 & 0x8U) == 0U && (d2 & 0xFU) == 0U) {
                /* LSL/LSR/ASR/ROR reg */
                uint32_t stype = bits(hw1, 6, 5);
                uint32_t amt = c->r[rm] & 0xFFU;
                bool sc = (c->apsr & APSR_C) != 0U;
                uint32_t r = shift_c(c->r[rn], stype, amt, sc ? 1U : 0U, &sc);
                c->r[rd] = r;
                if (S) set_nzc(c, r, sc);
                c->cycles += 1U; return;
            }
            if (!is_hi && (d1 & 0x8U) == 0U && (d2 & 0x8U) == 0x8U) {
                /* SXTH/UXTH/SXTB16/UXTB16/SXTB/UXTB/SXTAB* */
                uint32_t rot = bits(hw2, 5, 4) * 8U;
                uint32_t v = ror32(c->r[rm], rot);
                uint32_t t = bits(hw1, 6, 4);
                if (t == 2U || t == 3U) {
                    uint16_t lo = (t == 2U) ? (uint16_t)(int16_t)(int8_t)(v & 0xFFU) : (uint16_t)(v & 0xFFU);
                    uint16_t hi = (t == 2U) ? (uint16_t)(int16_t)(int8_t)((v >> 16) & 0xFFU) : (uint16_t)((v >> 16) & 0xFFU);
                    if (rn != 15U) {
                        lo = (uint16_t)((c->r[rn] & 0xFFFFU) + lo);
                        hi = (uint16_t)((c->r[rn] >> 16) + hi);
                    }
                    c->r[rd] = (uint32_t)lo | ((uint32_t)hi << 16);
                    c->cycles += 1U; return;
                }
                uint32_t ext = 0U;
                if (t == 0U) ext = (uint32_t)(int32_t)(int16_t)v;
                else if (t == 1U) ext = v & 0xFFFFU;
                else if (t == 4U) ext = (uint32_t)(int32_t)(int8_t)v;
                else if (t == 5U) ext = v & 0xFFU;
                c->r[rd] = (rn == 15U) ? ext : (c->r[rn] + ext);
                c->cycles += 1U; return;
            }
            if (is_hi && d1 == 0xBU && d2 == 0x8U) { c->r[rd] = clz32(c->r[rm]); c->cycles += 1U; return; } /* CLZ */
            if (is_hi && d1 == 0x9U && d2 >= 0x8U && d2 <= 0xBU) {
                uint32_t x = c->r[rm];
                if (d2 == 0x8U)      c->r[rd] = ((x & 0xFFU) << 24) | ((x & 0xFF00U) << 8) | ((x >> 8) & 0xFF00U) | (x >> 24); /* REV */
                else if (d2 == 0x9U) c->r[rd] = ((x & 0x00FF00FFU) << 8) | ((x >> 8) & 0x00FF00FFU); /* REV16 */
                else if (d2 == 0xAU) c->r[rd] = rbit32(x); /* RBIT */
                else                 c->r[rd] = (uint32_t)(int32_t)(int16_t)(((x & 0xFFU) << 8) | ((x >> 8) & 0xFFU)); /* REVSH */
                c->cycles += 1U; return;
            }
            /* SEL Rd, Rn, Rm (0xFAA0..0xFAAF, d2 == 8) */
            if (is_hi && d1 == 0xAU && d2 == 0x8U) {
                uint32_t n = c->r[rn], m = c->r[rm], res = 0U;
                for (uint32_t b = 0U; b < 4U; b++) {
                    uint32_t sh = b * 8U;
                    uint32_t sel_b = ((c->apsr >> (16U + b)) & 1U) ? ((n >> sh) & 0xFFU) : ((m >> sh) & 0xFFU);
                    res |= (sel_b << sh);
                }
                c->r[rd] = res;
                c->cycles += 1U; return;
            }
            /* QADD/QDADD/QSUB/QDSUB Rd, Rm, Rn (hw1[3:0]=Rn, hw2[3:0]=Rm, d2=8/9/A/B) */
            if (is_hi && d1 == 0x8U && (d2 & 0xCU) == 0x8U) {
                int64_t a = (int64_t)(int32_t)c->r[rm];
                int64_t b = (int64_t)(int32_t)c->r[rn];
                if (d2 & 1U) {
                    int64_t db = b * 2LL;
                    if (db > 2147483647LL) { db = 2147483647LL; c->apsr |= APSR_Q; }
                    else if (db < -2147483648LL) { db = -2147483648LL; c->apsr |= APSR_Q; }
                    b = db;
                }
                int64_t r = (d2 & 2U) ? (a - b) : (a + b);
                if (r > 2147483647LL) { r = 2147483647LL; c->apsr |= APSR_Q; }
                else if (r < -2147483648LL) { r = -2147483648LL; c->apsr |= APSR_Q; }
                c->r[rd] = (uint32_t)(int32_t)r;
                c->cycles += 1U; return;
            }
            /* Parallel add/sub: S/Q/SH/U/UQ/UH + ADD16/SUB16/ASX/SAX/ADD8/SUB8 */
            if (is_hi && (d2 & 0x8U) == 0U && (d2 & 3U) != 3U && (d1 & 3U) != 3U) {
                bool unsign = ((d2 >> 2) & 1U) != 0U;
                uint32_t mode = d2 & 3U; /* 0=normal+GE, 1=Q, 2=H */
                uint32_t kind = d1 & 3U; /* 0=8bit, 1=16bit, 2=ASX/SAX */
                bool is_sub = (d1 & 4U) != 0U;
                uint32_t n = c->r[rn], m = c->r[rm];
                if (kind == 0U) {
                    uint32_t res = 0U, ge = 0U;
                    for (uint32_t b = 0U; b < 4U; b++) {
                        uint32_t sh = b * 8U;
                        int32_t a = unsign ? (int32_t)((n >> sh) & 0xFFU) : (int32_t)(int8_t)((n >> sh) & 0xFFU);
                        int32_t bv = unsign ? (int32_t)((m >> sh) & 0xFFU) : (int32_t)(int8_t)((m >> sh) & 0xFFU);
                        int32_t v = is_sub ? (a - bv) : (a + bv);
                        if (mode == 0U) {
                            bool ge_b = unsign ? (is_sub ? (v >= 0) : (v >= 0x100)) : (v >= 0);
                            if (ge_b) ge |= (1U << b);
                        } else if (mode == 1U) {
                            if (unsign) { if (v < 0) v = 0; else if (v > 255) v = 255; }
                            else        { if (v < -128) v = -128; else if (v > 127) v = 127; }
                        } else {
                            v = asr1_floor(v);
                        }
                        res |= ((uint32_t)v & 0xFFU) << sh;
                    }
                    if (mode == 0U) c->apsr = (c->apsr & ~0x000F0000U) | (ge << 16);
                    c->r[rd] = res;
                    c->cycles += 1U; return;
                } else {
                    int32_t a0 = unsign ? (int32_t)(n & 0xFFFFU) : (int32_t)(int16_t)(n & 0xFFFFU);
                    int32_t a1 = unsign ? (int32_t)(n >> 16)     : (int32_t)(int16_t)(n >> 16);
                    int32_t b0 = unsign ? (int32_t)(m & 0xFFFFU) : (int32_t)(int16_t)(m & 0xFFFFU);
                    int32_t b1 = unsign ? (int32_t)(m >> 16)     : (int32_t)(int16_t)(m >> 16);
                    int32_t v0, v1;
                    bool ge0, ge1;
                    if (kind == 1U) {
                        v0 = is_sub ? (a0 - b0) : (a0 + b0);
                        v1 = is_sub ? (a1 - b1) : (a1 + b1);
                        ge0 = (unsign && !is_sub) ? (v0 >= 0x10000) : (v0 >= 0);
                        ge1 = (unsign && !is_sub) ? (v1 >= 0x10000) : (v1 >= 0);
                    } else if (!is_sub) {
                        /* ASX: hi = a1 + b0, lo = a0 - b1 */
                        v0 = a0 - b1;
                        v1 = a1 + b0;
                        ge0 = (v0 >= 0);
                        ge1 = unsign ? (v1 >= 0x10000) : (v1 >= 0);
                    } else {
                        /* SAX: hi = a1 - b0, lo = a0 + b1 */
                        v0 = a0 + b1;
                        v1 = a1 - b0;
                        ge0 = unsign ? (v0 >= 0x10000) : (v0 >= 0);
                        ge1 = (v1 >= 0);
                    }
                    if (mode == 0U) {
                        uint32_t ge = (ge0 ? 0x3U : 0U) | (ge1 ? 0xCU : 0U);
                        c->apsr = (c->apsr & ~0x000F0000U) | (ge << 16);
                    } else if (mode == 1U) {
                        if (unsign) {
                            if (v0 < 0) v0 = 0; else if (v0 > 65535) v0 = 65535;
                            if (v1 < 0) v1 = 0; else if (v1 > 65535) v1 = 65535;
                        } else {
                            if (v0 < -32768) v0 = -32768; else if (v0 > 32767) v0 = 32767;
                            if (v1 < -32768) v1 = -32768; else if (v1 > 32767) v1 = 32767;
                        }
                    } else {
                        v0 = asr1_floor(v0);
                        v1 = asr1_floor(v1);
                    }
                    c->r[rd] = ((uint32_t)v0 & 0xFFFFU) | (((uint32_t)v1 & 0xFFFFU) << 16);
                    c->cycles += 1U; return;
                }
            }
            undef_insn(c, pc, hw1, hw2, true);
            return;
        }

        /* Multiply & Divide (op2 0x30..0x3F) */
        if ((op2 & 0x70U) == 0x30U) {
            uint32_t rn = bits(hw1, 3, 0);
            uint32_t ra = bits(hw2, 15, 12);
            uint32_t rd = bits(hw2, 11, 8);
            uint32_t rm = bits(hw2, 3, 0);
            uint32_t mop1 = bits(hw1, 6, 4);
            uint32_t mop2 = bits(hw2, 7, 4);
            if (!((hw1 >> 7) & 1U)) {
                /* 32x32 -> 32: MUL/MLA/MLS/SMLABB.. */
                if (mop1 == 0U && mop2 == 0U) {
                    uint32_t prod = c->r[rn] * c->r[rm];
                    c->r[rd] = (ra == 15U) ? prod : (prod + c->r[ra]);
                    c->cycles += 1U; return;
                }
                if (mop1 == 0U && mop2 == 1U) {
                    c->r[rd] = c->r[ra] - (c->r[rn] * c->r[rm]);
                    c->cycles += 1U; return;
                }
                if (mop1 == 1U && (mop2 & 0xCU) == 0U) {
                    int32_t a = (mop2 & 2U) ? (int16_t)(c->r[rn] >> 16) : (int16_t)(c->r[rn] & 0xFFFFU);
                    int32_t b = (mop2 & 1U) ? (int16_t)(c->r[rm] >> 16) : (int16_t)(c->r[rm] & 0xFFFFU);
                    int64_t r = (int64_t)a * (int64_t)b + ((ra == 15U) ? 0LL : (int64_t)(int32_t)c->r[ra]);
                    c->r[rd] = (uint32_t)(int32_t)r;
                    c->cycles += 1U; return;
                }
                if (mop1 == 2U && (mop2 & 0xEU) == 0U) {
                    /* SMLAD / SMLADX / SMUAD / SMUADX */
                    int32_t a1 = (int16_t)(c->r[rn] & 0xFFFFU);
                    int32_t a2 = (int16_t)(c->r[rn] >> 16);
                    uint32_t rmv = c->r[rm];
                    int32_t b1 = (mop2 & 1U) ? (int16_t)(rmv >> 16) : (int16_t)(rmv & 0xFFFFU);
                    int32_t b2 = (mop2 & 1U) ? (int16_t)(rmv & 0xFFFFU) : (int16_t)(rmv >> 16);
                    int64_t acc = (ra == 15U) ? 0LL : (int64_t)(int32_t)c->r[ra];
                    int64_t r = (int64_t)a1 * (int64_t)b1 + (int64_t)a2 * (int64_t)b2 + acc;
                    if (r != (int64_t)(int32_t)r) c->apsr |= APSR_Q;
                    c->r[rd] = (uint32_t)(int32_t)r;
                    c->cycles += 1U; return;
                }
                if (mop1 == 3U && (mop2 & 0xEU) == 0U) {
                    /* SMLAWB / SMLAWT / SMULWB / SMULWT */
                    int32_t a = (int32_t)c->r[rn];
                    int32_t b = (mop2 & 1U) ? (int16_t)(c->r[rm] >> 16) : (int16_t)(c->r[rm] & 0xFFFFU);
                    int64_t p = (int64_t)a * (int64_t)b;
                    int64_t prod = (int64_t)((uint64_t)p >> 16) | ((p < 0) ? (int64_t)0xFFFF000000000000LL : 0LL);
                    int64_t r = prod + ((ra == 15U) ? 0LL : (int64_t)(int32_t)c->r[ra]);
                    if (ra != 15U && r != (int64_t)(int32_t)r) c->apsr |= APSR_Q;
                    c->r[rd] = (uint32_t)(int32_t)r;
                    c->cycles += 1U; return;
                }
                if (mop1 == 4U && (mop2 & 0xEU) == 0U) {
                    /* SMLSD / SMLSDX / SMUSD / SMUSDX */
                    int32_t a1 = (int16_t)(c->r[rn] & 0xFFFFU);
                    int32_t a2 = (int16_t)(c->r[rn] >> 16);
                    uint32_t rmv = c->r[rm];
                    int32_t b1 = (mop2 & 1U) ? (int16_t)(rmv >> 16) : (int16_t)(rmv & 0xFFFFU);
                    int32_t b2 = (mop2 & 1U) ? (int16_t)(rmv & 0xFFFFU) : (int16_t)(rmv >> 16);
                    int64_t acc = (ra == 15U) ? 0LL : (int64_t)(int32_t)c->r[ra];
                    int64_t r = (int64_t)a1 * (int64_t)b1 - (int64_t)a2 * (int64_t)b2 + acc;
                    if (ra != 15U && r != (int64_t)(int32_t)r) c->apsr |= APSR_Q;
                    c->r[rd] = (uint32_t)(int32_t)r;
                    c->cycles += 1U; return;
                }
                if (mop1 == 5U && (mop2 & 0xEU) == 0U) {
                    /* SMMLA / SMMUL */
                    int64_t p = ((int64_t)(int32_t)c->r[rn] * (int64_t)(int32_t)c->r[rm]);
                    int64_t r = (ra == 15U) ? 0LL : (int64_t)((uint64_t)(uint32_t)c->r[ra] << 32);
                    int64_t s = r + p;
                    if (mop2 & 1U) s += 0x80000000LL;
                    c->r[rd] = (uint32_t)((uint64_t)s >> 32);
                    c->cycles += 1U; return;
                }
                if (mop1 == 6U && (mop2 & 0xEU) == 0U) {
                    /* SMMLS */
                    int64_t p = ((int64_t)(int32_t)c->r[rn] * (int64_t)(int32_t)c->r[rm]);
                    int64_t s = (int64_t)((uint64_t)(uint32_t)c->r[ra] << 32) - p;
                    if (mop2 & 1U) s += 0x80000000LL;
                    c->r[rd] = (uint32_t)((uint64_t)s >> 32);
                    c->cycles += 1U; return;
                }
            } else {
                /* Long Multiply / Divide */
                if (mop1 == 0U && mop2 == 0U) { /* SMULL */
                    int64_t p = (int64_t)(int32_t)c->r[rn] * (int64_t)(int32_t)c->r[rm];
                    c->r[ra] = (uint32_t)(uint64_t)p;
                    c->r[rd] = (uint32_t)((uint64_t)p >> 32);
                    c->cycles += 1U; return;
                }
                if (mop1 == 2U && mop2 == 0U) { /* UMULL */
                    uint64_t p = (uint64_t)c->r[rn] * (uint64_t)c->r[rm];
                    c->r[ra] = (uint32_t)p;
                    c->r[rd] = (uint32_t)(p >> 32);
                    c->cycles += 1U; return;
                }
                if (mop1 == 4U && mop2 == 0U) { /* SMLAL */
                    int64_t acc = (int64_t)((uint64_t)c->r[ra] | ((uint64_t)c->r[rd] << 32));
                    acc += (int64_t)(int32_t)c->r[rn] * (int64_t)(int32_t)c->r[rm];
                    c->r[ra] = (uint32_t)(uint64_t)acc;
                    c->r[rd] = (uint32_t)((uint64_t)acc >> 32);
                    c->cycles += 1U; return;
                }
                if ((mop1 == 4U || mop1 == 5U) && (mop2 & 0xEU) == 0xCU) {
                    /* SMLALD / SMLALDX / SMLSLD / SMLSLDX */
                    int32_t a1 = (int16_t)(c->r[rn] & 0xFFFFU);
                    int32_t a2 = (int16_t)(c->r[rn] >> 16);
                    uint32_t rmv = c->r[rm];
                    int32_t b1 = (mop2 & 1U) ? (int16_t)(rmv >> 16) : (int16_t)(rmv & 0xFFFFU);
                    int32_t b2 = (mop2 & 1U) ? (int16_t)(rmv & 0xFFFFU) : (int16_t)(rmv >> 16);
                    int64_t acc = (int64_t)((uint64_t)c->r[ra] | ((uint64_t)c->r[rd] << 32));
                    int64_t p1 = (int64_t)a1 * (int64_t)b1;
                    int64_t p2 = (int64_t)a2 * (int64_t)b2;
                    acc += (mop1 == 4U) ? (p1 + p2) : (p1 - p2);
                    c->r[ra] = (uint32_t)(uint64_t)acc;
                    c->r[rd] = (uint32_t)((uint64_t)acc >> 32);
                    c->cycles += 1U; return;
                }
                if (mop1 == 6U && mop2 == 0U) { /* UMLAL */
                    uint64_t acc = (uint64_t)c->r[ra] | ((uint64_t)c->r[rd] << 32);
                    acc += (uint64_t)c->r[rn] * (uint64_t)c->r[rm];
                    c->r[ra] = (uint32_t)acc;
                    c->r[rd] = (uint32_t)(acc >> 32);
                    c->cycles += 1U; return;
                }
                if (mop1 == 1U && mop2 == 0xFU) { /* SDIV */
                    int32_t n = (int32_t)c->r[rn], d = (int32_t)c->r[rm];
                    if (d == 0) c->r[rd] = 0U;
                    else if (n == (int32_t)0x80000000U && d == -1) c->r[rd] = 0x80000000U;
                    else c->r[rd] = (uint32_t)(n / d);
                    c->cycles += 6U; return;
                }
                if (mop1 == 3U && mop2 == 0xFU) { /* UDIV */
                    uint32_t n = c->r[rn], d = c->r[rm];
                    c->r[rd] = (d == 0U) ? 0U : (n / d);
                    c->cycles += 6U; return;
                }
            }
        }
    }

    undef_insn(c, pc, hw1, hw2, true);
}

/* =========================================================================
 * 16-bit Thumb Execution
 * ========================================================================= */
static void exec_thumb16(cm4_t *c, uint32_t pc, uint16_t hw, bool in_it) {
    uint32_t op = hw >> 10;

    /* Shift / Add / Sub / Mov / Cmp (0000..0011) */
    if ((hw & 0xC000U) == 0x0000U) {
        uint32_t sub = (hw >> 11) & 7U;
        uint32_t rd = hw & 7U;
        if (sub < 3U) {
            uint32_t rm = (hw >> 3) & 7U;
            uint32_t imm5 = (hw >> 6) & 31U;
            bool sc = (c->apsr & APSR_C) != 0U;
            uint32_t eff = ((sub == 1U || sub == 2U) && imm5 == 0U) ? 32U : imm5;
            uint32_t res = shift_c(c->r[rm], sub, eff, sc ? 1U : 0U, &sc);
            c->r[rd] = res;
            if (!in_it) set_nzc(c, res, sc);
        } else if (sub == 3U) {
            uint32_t rn = (hw >> 3) & 7U;
            uint32_t arg = ((hw >> 10) & 1U) ? ((hw >> 6) & 7U) : c->r[(hw >> 6) & 7U];
            bool is_sub = ((hw >> 9) & 1U) != 0U;
            bool co = false, ov = false;
            uint32_t res = is_sub ? add_with_carry(c->r[rn], ~arg, 1U, &co, &ov)
                                  : add_with_carry(c->r[rn], arg, 0U, &co, &ov);
            c->r[rd] = res;
            if (!in_it) set_nzcv(c, res, co, ov);
        } else {
            uint32_t rdn = (hw >> 8) & 7U;
            uint32_t imm8 = hw & 0xFFU;
            bool co = false, ov = false;
            if (sub == 4U) { c->r[rdn] = imm8; if (!in_it) set_nz(c, imm8); }
            else if (sub == 5U) { uint32_t res = add_with_carry(c->r[rdn], ~imm8, 1U, &co, &ov); set_nzcv(c, res, co, ov); }
            else if (sub == 6U) { uint32_t res = add_with_carry(c->r[rdn], imm8, 0U, &co, &ov); c->r[rdn] = res; if (!in_it) set_nzcv(c, res, co, ov); }
            else { uint32_t res = add_with_carry(c->r[rdn], ~imm8, 1U, &co, &ov); c->r[rdn] = res; if (!in_it) set_nzcv(c, res, co, ov); }
        }
        c->cycles += 1U;
        return;
    }

    /* Data processing ALU (op == 010000) */
    if (op == 0x10U) {
        uint32_t alu = (hw >> 6) & 0xFU;
        uint32_t rm = (hw >> 3) & 7U;
        uint32_t rdn = hw & 7U;
        uint32_t a = c->r[rdn], b = c->r[rm];
        bool sc = (c->apsr & APSR_C) != 0U, co = false, ov = false;
        uint32_t res = a;
        switch (alu) {
            case 0x0: res = a & b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
            case 0x1: res = a ^ b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
            case 0x2: res = shift_c(a, 0U, b & 0xFFU, sc ? 1U : 0U, &sc); c->r[rdn] = res; if (!in_it) set_nzc(c, res, sc); break;
            case 0x3: res = shift_c(a, 1U, b & 0xFFU, sc ? 1U : 0U, &sc); c->r[rdn] = res; if (!in_it) set_nzc(c, res, sc); break;
            case 0x4: res = shift_c(a, 2U, b & 0xFFU, sc ? 1U : 0U, &sc); c->r[rdn] = res; if (!in_it) set_nzc(c, res, sc); break;
            case 0x5: res = add_with_carry(a, b, sc ? 1U : 0U, &co, &ov); c->r[rdn] = res; if (!in_it) set_nzcv(c, res, co, ov); break;
            case 0x6: res = add_with_carry(a, ~b, sc ? 1U : 0U, &co, &ov); c->r[rdn] = res; if (!in_it) set_nzcv(c, res, co, ov); break;
            case 0x7: res = shift_c(a, 3U, b & 0xFFU, sc ? 1U : 0U, &sc); c->r[rdn] = res; if (!in_it) set_nzc(c, res, sc); break;
            case 0x8: set_nz(c, a & b); break;
            case 0x9: res = add_with_carry(0U, ~b, 1U, &co, &ov); c->r[rdn] = res; if (!in_it) set_nzcv(c, res, co, ov); break;
            case 0xA: res = add_with_carry(a, ~b, 1U, &co, &ov); set_nzcv(c, res, co, ov); break;
            case 0xB: res = add_with_carry(a, b, 0U, &co, &ov); set_nzcv(c, res, co, ov); break;
            case 0xC: res = a | b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
            case 0xD: res = a * b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
            case 0xE: res = a & ~b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
            case 0xF: res = ~b; c->r[rdn] = res; if (!in_it) set_nz(c, res); break;
        }
        c->cycles += 1U;
        return;
    }

    /* Special data / BX / BLX (op == 010001) */
    if (op == 0x11U) {
        uint32_t sop = (hw >> 8) & 3U;
        uint32_t rm = (hw >> 3) & 0xFU;
        uint32_t rdn = (((hw >> 7) & 1U) << 3) | (hw & 7U);
        uint32_t rm_val = (rm == 15U) ? (pc + 4U) : c->r[rm];
        if (sop == 0U) {
            uint32_t rdn_val = (rdn == 15U) ? (pc + 4U) : c->r[rdn];
            uint32_t res = rdn_val + rm_val;
            if (rdn == 15U) { branch_pc(c, res, false); c->in_it_branch = true; c->cycles += 2U; }
            else { c->r[rdn] = res; c->cycles += 1U; }
        } else if (sop == 1U) {
            bool co = false, ov = false;
            uint32_t res = add_with_carry(c->r[rdn], ~rm_val, 1U, &co, &ov);
            set_nzcv(c, res, co, ov);
            c->cycles += 1U;
        } else if (sop == 2U) {
            if (rdn == 15U) { branch_pc(c, rm_val, false); c->in_it_branch = true; c->cycles += 2U; }
            else { c->r[rdn] = rm_val; c->cycles += 1U; }
        } else {
            bool link = ((hw >> 7) & 1U) != 0U;
            uint32_t target = rm_val;
            if (link) c->r[14] = (pc + 2U) | 1U;
            branch_pc(c, target, !link);
            c->in_it_branch = true;
            c->cycles += 2U;
        }
        return;
    }

    /* LDR (literal) */
    if ((hw & 0xF800U) == 0x4800U) {
        uint32_t rt = (hw >> 8) & 7U;
        uint32_t addr = ((pc + 4U) & ~3U) + ((uint32_t)(hw & 0xFFU) << 2);
        c->r[rt] = rd32(c, addr);
        c->cycles += 2U;
        return;
    }

    /* Load/Store single data item (0101..1001) */
    if ((hw & 0xF000U) == 0x5000U) {
        uint32_t opc = (hw >> 9) & 7U;
        uint32_t addr = c->r[(hw >> 3) & 7U] + c->r[(hw >> 6) & 7U];
        uint32_t rt = hw & 7U;
        switch (opc) {
            case 0: wr32(c, addr, c->r[rt]); break;
            case 1: wr16(c, addr, c->r[rt]); break;
            case 2: wr8(c, addr, c->r[rt]); break;
            case 3: c->r[rt] = (uint32_t)(int32_t)(int8_t)rd8(c, addr); break;
            case 4: c->r[rt] = rd32(c, addr); break;
            case 5: c->r[rt] = rd16(c, addr); break;
            case 6: c->r[rt] = rd8(c, addr); break;
            case 7: c->r[rt] = (uint32_t)(int32_t)(int16_t)rd16(c, addr); break;
        }
        c->cycles += 2U;
        return;
    }
    if ((hw & 0xE000U) == 0x6000U) {
        bool B = (hw >> 12) & 1U;
        bool L = (hw >> 11) & 1U;
        uint32_t imm = (hw >> 6) & 31U;
        uint32_t addr = c->r[(hw >> 3) & 7U] + (B ? imm : (imm << 2));
        uint32_t rt = hw & 7U;
        if (B) { if (L) c->r[rt] = rd8(c, addr); else wr8(c, addr, c->r[rt]); }
        else   { if (L) c->r[rt] = rd32(c, addr); else wr32(c, addr, c->r[rt]); }
        c->cycles += 2U;
        return;
    }
    if ((hw & 0xF000U) == 0x8000U) {
        bool L = (hw >> 11) & 1U;
        uint32_t addr = c->r[(hw >> 3) & 7U] + (((hw >> 6) & 31U) << 1);
        uint32_t rt = hw & 7U;
        if (L) c->r[rt] = rd16(c, addr); else wr16(c, addr, c->r[rt]);
        c->cycles += 2U;
        return;
    }
    if ((hw & 0xF000U) == 0x9000U) {
        bool L = (hw >> 11) & 1U;
        uint32_t rt = (hw >> 8) & 7U;
        uint32_t addr = c->r[13] + ((uint32_t)(hw & 0xFFU) << 2);
        if (L) c->r[rt] = rd32(c, addr); else wr32(c, addr, c->r[rt]);
        c->cycles += 2U;
        return;
    }

    /* ADR / ADD SP imm */
    if ((hw & 0xF000U) == 0xA000U) {
        uint32_t rd = (hw >> 8) & 7U;
        uint32_t base = ((hw >> 11) & 1U) ? c->r[13] : ((pc + 4U) & ~3U);
        c->r[rd] = base + ((uint32_t)(hw & 0xFFU) << 2);
        c->cycles += 1U;
        return;
    }

    /* Miscellaneous 16-bit (1011xxxx) */
    if ((hw & 0xF000U) == 0xB000U) {
        if ((hw & 0xFF00U) == 0xB000U) {
            uint32_t imm = (uint32_t)(hw & 0x7FU) << 2;
            c->r[13] = ((hw >> 7) & 1U) ? (c->r[13] - imm) : (c->r[13] + imm);
            c->cycles += 1U; return;
        }
        if ((hw & 0xF500U) == 0xB100U) {
            /* CBZ / CBNZ */
            bool nz = ((hw >> 11) & 1U) != 0U;
            uint32_t rn = hw & 7U;
            uint32_t off = (((hw >> 9) & 1U) << 6) | (((hw >> 3) & 31U) << 1);
            if ((c->r[rn] != 0U) == nz) {
                c->r[15] = (pc + 4U + off) & ~1U;
                c->cycles += 2U;
            } else {
                c->cycles += 1U;
            }
            return;
        }
        if ((hw & 0xFF00U) == 0xB200U) {
            uint32_t rd = hw & 7U, rm = (hw >> 3) & 7U;
            uint32_t k = (hw >> 6) & 3U;
            if (k == 0U)      c->r[rd] = (uint32_t)(int32_t)(int16_t)c->r[rm];
            else if (k == 1U) c->r[rd] = (uint32_t)(int32_t)(int8_t)c->r[rm];
            else if (k == 2U) c->r[rd] = c->r[rm] & 0xFFFFU;
            else              c->r[rd] = c->r[rm] & 0xFFU;
            c->cycles += 1U; return;
        }
        if ((hw & 0xF600U) == 0xB400U) {
            /* PUSH / POP */
            bool is_pop = ((hw >> 11) & 1U) != 0U;
            bool mbit = ((hw >> 8) & 1U) != 0U;
            uint32_t list = (hw & 0xFFU) | (mbit ? (is_pop ? (1U << 15) : (1U << 14)) : 0U);
            uint32_t cnt = 0U;
            for (uint32_t i = 0; i < 16U; i++) if (list & (1U << i)) cnt++;
            if (is_pop) {
                uint32_t addr = c->r[13];
                bool has_pc = false;
                uint32_t pc_val = 0U;
                for (uint32_t i = 0; i < 16U; i++) {
                    if (!(list & (1U << i))) continue;
                    uint32_t v = rd32(c, addr);
                    addr += 4U;
                    if (i == 15U) { has_pc = true; pc_val = v; }
                    else c->r[i] = v;
                }
                /* Advance SP before LoadWritePC() / EXC_RETURN */
                c->r[13] = addr;
                if (has_pc) { branch_pc(c, pc_val, true); c->in_it_branch = true; }
                c->cycles += cnt + 1U;
            } else {
                uint32_t addr = c->r[13] - cnt * 4U;
                uint32_t new_sp = addr;
                for (uint32_t i = 0; i < 16U; i++) {
                    if (!(list & (1U << i))) continue;
                    wr32(c, addr, c->r[i]);
                    addr += 4U;
                }
                c->r[13] = new_sp;
                c->cycles += cnt + 1U;
            }
            return;
        }
        if ((hw & 0xFF00U) == 0xB600U) {
            /* CPSID / CPSIE */
            bool dis = ((hw >> 4) & 1U) != 0U;
            if (hw & 2U) c->primask = dis ? 1U : 0U;
            if (hw & 1U) c->faultmask = dis ? 1U : 0U;
            c->cycles += 1U; return;
        }
        if ((hw & 0xFF00U) == 0xBA00U) {
            uint32_t rd = hw & 7U, x = c->r[(hw >> 3) & 7U];
            uint32_t k = (hw >> 6) & 3U;
            if (k == 0U)      c->r[rd] = ((x & 0xFFU) << 24) | ((x & 0xFF00U) << 8) | ((x >> 8) & 0xFF00U) | (x >> 24);
            else if (k == 1U) c->r[rd] = ((x & 0x00FF00FFU) << 8) | ((x >> 8) & 0x00FF00FFU);
            else if (k == 3U) c->r[rd] = (uint32_t)(int32_t)(int16_t)(((x & 0xFFU) << 8) | ((x >> 8) & 0xFFU));
            c->cycles += 1U; return;
        }
        if ((hw & 0xFF00U) == 0xBE00U) {
            /* BKPT */
            c->halt_reason = CM4_HALT_BREAKPOINT;
            c->halt_pc = pc;
            c->halt_info = hw & 0xFFU;
            return;
        }
        if ((hw & 0xFF00U) == 0xBF00U) {
            if ((hw & 0x000FU) != 0U) {
                /* IT */
                c->itstate = (uint8_t)(hw & 0xFFU);
                c->cycles += 1U;
                return;
            }
            /* Hints: NOP(0), YIELD(1), WFE(2), WFI(3), SEV(4) */
            uint32_t hint = (hw >> 4) & 0xFU;
            if (hint == 3U) {
                c->sleeping = true;
            } else if (hint == 2U) {
                if (c->event_reg) c->event_reg = false;
                else c->sleeping = true;
            } else if (hint == 4U) {
                c->event_reg = true;
            }
            c->cycles += 1U;
            return;
        }
        undef_insn(c, pc, hw, 0U, false);
        return;
    }

    /* STMIA / LDMIA (1100xxxx) */
    if ((hw & 0xF000U) == 0xC000U) {
        bool L = ((hw >> 11) & 1U) != 0U;
        uint32_t rn = (hw >> 8) & 7U;
        uint32_t list = hw & 0xFFU;
        uint32_t addr = c->r[rn];
        uint32_t cnt = 0U;
        for (uint32_t i = 0; i < 8U; i++) {
            if (!(list & (1U << i))) continue;
            if (L) c->r[i] = rd32(c, addr);
            else   wr32(c, addr, c->r[i]);
            addr += 4U;
            cnt++;
        }
        if (!(L && (list & (1U << rn)))) c->r[rn] = addr;
        c->cycles += cnt + 1U;
        return;
    }

    /* Conditional branch & SVC (1101xxxx) */
    if ((hw & 0xF000U) == 0xD000U) {
        uint32_t cond = (hw >> 8) & 0xFU;
        if (cond == 0xEU) { undef_insn(c, pc, hw, 0U, false); return; }
        if (cond == 0xFU) { exc_enter(c, 11U, pc + 2U); return; } /* SVC */
        if (cond_pass(c, cond)) {
            int32_t off = sextend((uint32_t)(hw & 0xFFU) << 1, 9U);
            c->r[15] = (pc + 4U + (uint32_t)off) & ~1U;
            c->in_it_branch = true;
            c->cycles += 2U;
        } else {
            c->cycles += 1U;
        }
        return;
    }

    /* Unconditional branch B (11100xxx) */
    if ((hw & 0xF800U) == 0xE000U) {
        int32_t off = sextend((uint32_t)(hw & 0x7FFU) << 1, 12U);
        c->r[15] = (pc + 4U + (uint32_t)off) & ~1U;
        c->in_it_branch = true;
        c->cycles += 2U;
        return;
    }

    undef_insn(c, pc, hw, 0U, false);
}

uint32_t cm4_step(cm4_t *c) {
    /* Pending exception check */
    int32_t best_p = 256;
    uint32_t exc = find_best_pending_exc(c, &best_p);
    if (exc != 0U) {
        if (best_p < current_exec_priority(c)) {
            exc_enter(c, exc, c->r[15]);
            return 12U;
        }
        /* Masked pending IRQ still wakes WFI */
        c->sleeping = false;
    }

    if (c->sleeping) {
        c->cycles += 16U;
        cm4_tick_systick(c, 16U);
        return 16U;
    }

    uint64_t cyc0 = c->cycles;
    uint32_t pc = c->r[15] & ~1U;
    uint16_t hw1 = rd16(c, pc);
    bool is32 = ((hw1 & 0xF800U) >= 0xE800U);
    uint32_t insn_len = is32 ? 4U : 2U;
    c->r[15] = pc + insn_len;
    c->insn_count++;

    bool in_it = (c->itstate & 0x0FU) != 0U;
    bool exec = true;
    if (in_it) {
        uint32_t cond = (c->itstate >> 4) & 0xFU;
        exec = cond_pass(c, cond);
    }

    c->in_it_branch = false;
    if (exec) {
        if (is32) {
            uint16_t hw2 = rd16(c, pc + 2U);
            exec_thumb32(c, pc, hw1, hw2);
        } else {
            /* Special-case POP in thumb16 so SP updates safely when NOT doing EXC_RETURN */
            if ((hw1 & 0xFE00U) == 0xBC00U) {
                bool mbit = ((hw1 >> 8) & 1U) != 0U;
                uint32_t list = (hw1 & 0xFFU) | (mbit ? (1U << 15) : 0U);
                uint32_t addr = c->r[13];
                uint32_t cnt = 0U;
                uint32_t pc_val = 0U;
                for (uint32_t i = 0; i < 8U; i++) {
                    if (!(list & (1U << i))) continue;
                    c->r[i] = rd32(c, addr);
                    addr += 4U;
                    cnt++;
                }
                if (mbit) {
                    pc_val = rd32(c, addr);
                    addr += 4U;
                    cnt++;
                }
                c->r[13] = addr;
                if (mbit) {
                    branch_pc(c, pc_val, true);
                    c->in_it_branch = true;
                }
                c->cycles += cnt + 1U;
            } else {
                exec_thumb16(c, pc, hw1, in_it);
            }
        }
    } else {
        c->cycles += 1U;
    }

    if (in_it && !c->in_it_branch) {
        uint32_t low = c->itstate & 0x07U;
        if (low == 0U) {
            c->itstate = 0U;
        } else {
            c->itstate = (uint8_t)((c->itstate & 0xE0U) | ((c->itstate << 1) & 0x1FU));
        }
    }

    uint32_t delta = (uint32_t)(c->cycles - cyc0);
    if (delta == 0U) { delta = 1U; c->cycles++; }
    cm4_tick_systick(c, delta);
    return delta;
}
