/*
 * (   (  ( dub+special )  )   ) — Shared Single-Precision Soft Clipping & Saturators
 *
 * Clean-room C11 implementation for Cortex-M4F (-mfpu=fpv4-sp-d16) and host builds.
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_SOFT_CLIP_H
#define SP1_DSP_SOFT_CLIP_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DSP_LN2_F
#define DSP_LN2_F 0.69314718055994530942f
#endif

#ifndef DUBSPECIAL_HOST_TEST
/* Execute hot DSP/HAL loops from Flash I-Code bus + 2 KB I-Cache (ICACHECNF=1).
 * Executing from 0x2000_0000 S-Bus SRAM is ~35-41% slower on nRF52840. */
#define SP1_RAMFUNC
#define SP1_DSP_HOT __attribute__((section(".text.sp1_dsp_hot")))
#define SP1_INLINE  static inline
#else
#define SP1_RAMFUNC
#define SP1_DSP_HOT
#define SP1_INLINE  static inline
#endif

static inline float dsp_minf(float a, float b) {
    return (a < b) ? a : b;
}

static inline float dsp_maxf(float a, float b) {
    return (a > b) ? a : b;
}

static inline void dsp_zero_words(void *dst, size_t bytes) {
    uint32_t *w = (uint32_t *)dst;
    size_t n = bytes >> 2;
    while (n >= 4u) {
        w[0] = 0u;
        w[1] = 0u;
        w[2] = 0u;
        w[3] = 0u;
        w += 4;
        n -= 4u;
    }
    while (n > 0u) {
        *w++ = 0u;
        n--;
    }
    uint8_t *b = (uint8_t *)w;
    for (size_t i = 0u; i < (bytes & 3u); i++) {
        b[i] = 0u;
    }
}

static inline bool dsp_isfinitef(float x) {
    uint32_t bits = 0u;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}

static inline float dsp_clampf(float x, float lo, float hi) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return lo;
#endif
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static inline float dsp_flush_denormalf(float x, float thresh) {
    if (!dsp_isfinitef(x)) return 0.0f;
    return (fabsf(x) < thresh) ? 0.0f : x;
}

/*
 * Fast monotonic C3-smooth zero-division quartic tanh approximant:
 *   f(0) = 0, f'(0) = 1, smooth to +-1.0 at +-3.0 (f(1.5) = 0.90625 vs tanh(1.5) = 0.90515).
 *   Zero vdiv.f32 instructions on Cortex-M4F.
 */
static inline float fast_tanh(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0.0f;
#endif
    const float ax = fabsf(x);
    if (ax >= 3.0f) return (x > 0.0f) ? 1.0f : -1.0f;
    const float a = ax * 0.33333334f;
    const float t = 1.0f - a;
    const float t2 = t * t;
    const float y = 1.0f - (t2 * t2) * (1.0f + a);
    return (x < 0.0f) ? -y : y;
}

/*
 * Branchless C1 cubic soft-clipper: unity slope at 0, saturates smoothly at +-1.0 for |x| >= 1.5.
 * Single-compare x^2 >= 2.25f fast path on Cortex-M4F.
 */
static inline float fast_softclip_cubic(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0.0f;
#endif
    const float x2 = x * x;
    if (x2 >= 2.25f) return (x > 0.0f) ? 1.0f : -1.0f;
    return x * (1.0f - 0.148148148f * x2);
}

/* ARMv7E-M single-cycle saturation & packing primitives with portable host fallbacks */
static inline int32_t dsp_ssat24(int32_t v) {
#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    int32_t out;
    __asm__ ("ssat %0, #24, %1" : "=r"(out) : "r"(v));
    return out;
#else
    if (v > 8388607) return 8388607;
    if (v < -8388608) return -8388608;
    return v;
#endif
}

static inline int32_t dsp_ssat16(int32_t v) {
#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    int32_t out;
    __asm__ ("ssat %0, #16, %1" : "=r"(out) : "r"(v));
    return out;
#else
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return v;
#endif
}

static inline uint32_t dsp_pkhbt_i16(int32_t lo, int32_t hi) {
#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    uint32_t out;
    __asm__ ("pkhbt %0, %1, %2, lsl #16" : "=r"(out) : "r"(lo), "r"(hi));
    return out;
#else
    return ((uint32_t)(uint16_t)lo) | (((uint32_t)(uint16_t)hi) << 16);
#endif
}

static inline int32_t dsp_f32_to_i24(float x, float scale) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0;
    const float s = x * scale;
    if (s >= 8388607.0f) return 8388607;
    if (s <= -8388608.0f) return -8388608;
    return (int32_t)s;
#else
    return dsp_ssat24((int32_t)(x * scale));
#endif
}

static inline int32_t dsp_f32_to_i16(float x, float scale) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0;
    const float s = x * scale;
    if (s >= 32767.0f) return 32767;
    if (s <= -32768.0f) return -32768;
    return (int32_t)s;
#else
    return dsp_ssat16((int32_t)(x * scale));
#endif
}

/*
 * Fast monotonic e^-x approximant for x >= 0 (1.0f for x <= 0), zero libm calls.
 */
static inline float fast_exp_neg(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x) || x <= 0.0f) return 1.0f;
#else
    if (x <= 0.0f) return 1.0f;
#endif
    return 1.0f / (1.0f + x * (1.0f + x * (0.5f + x * (0.16666667f + x * 0.04166667f))));
}

/*
 * Fast base-2 exponential 2^x (zero libm calls, zero vdiv.f32).
 * Degree-4 Horner fit on [0, 1] scaled by IEEE-754 exponent; < 0.02% max rel error (< 0.35 cents).
 */
static inline float fast_pow2f(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 1.0f;
#endif
    if (x < -120.0f) x = -120.0f;
    if (x > 120.0f) x = 120.0f;
    int32_t k = (int32_t)x;
    if (x < (float)k) k--;
    const float f = x - (float)k;
    const float p = 1.0f + f * (0.69314718f + f * (0.24022651f + f * (0.05550411f + f * 0.01112220f)));
    const uint32_t bits = (uint32_t)(k + 127) << 23;
    float scale;
    memcpy(&scale, &bits, sizeof(scale));
    return scale * p;
}

/*
 * Fast parabolic sine approximation on normalized phase turns in [0, 1).
 * Max error < 0.0011, zero libm calls.
 */
static inline float fast_sin_turns(float turns) {
    float x = turns - (float)(int)turns;
    if (x < 0.0f) x += 1.0f;
    x = x * 2.0f - 1.0f;
    const float s = -4.0f * x * (1.0f - fabsf(x));
    return 0.225f * (s * fabsf(s) - s) + s;
}

/*
 * Fast [3/2] Pade tangent approximant for small |u| (< 1.0 rad), zero libm calls.
 */
static inline float fast_tan_small(float u) {
    const float u2 = u * u;
    return (u * (15.0f - u2)) / (15.0f - 6.0f * u2);
}

static inline float dsp_soft_clip(float x, float ceiling) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x) || ceiling <= 0.0f) return 0.0f;
#else
    if (ceiling <= 0.0f) return 0.0f;
#endif
    return ceiling * fast_tanh(x / ceiling);
}

/*
 * Master bus soft-knee safety limiter:
 * Linear below 0.88f (-1.11 dBFS), smoothly saturates into [-0.97f, +0.97f] (-0.26 dBFS)
 * so commercial music at unity passes with zero IMD crackle while keeping DAC peaks safe.
 */
static inline float dsp_master_limit(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0.0f;
#endif
    const float knee = 0.88f;
    const float head = 0.09f; /* 0.88f + 0.09f = 0.97f hard ceiling */
    const float inv_head = 11.111111f; /* 1.0f / 0.09f */
    if (x > knee) {
        return knee + head * fast_tanh((x - knee) * inv_head);
    }
    if (x < -knee) {
        return -knee - head * fast_tanh((-x - knee) * inv_head);
    }
    return x;
}

/*
 * ADAA1 antiderivative F1(u) of tanh(k*u)/k = ln(cosh(k*u)) / k^2,
 * numerically stable across all finite u.
 */
static inline float dsp_adaa_tanh_f1(float u, float k) {
    const float au = fabsf(u) * k;
    return (au + log1pf(expf(-2.0f * au)) - DSP_LN2_F) / (k * k);
}

static inline float dsp_adaa_bias_f1(float x, float k, float b, float c_bias, float inv_g) {
    if (b == 0.0f) return dsp_adaa_tanh_f1(x, k);
    return (dsp_adaa_tanh_f1(x + b, k) - (c_bias * x) / k) * inv_g;
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_SOFT_CLIP_H */
