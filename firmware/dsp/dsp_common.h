/*
 * (   (  ( dub+special )  )   ) — Shared DSP Common Definitions & Butterworth Biquad
 *
 * Clean-room C11 implementation for Cortex-M4F (-mfpu=fpv4-sp-d16) and host builds.
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_DSP_COMMON_H
#define SP1_DSP_COMMON_H

#include "soft_clip.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_SAMPLE_RATE 48000.0f
#define SP1_FX_RATE     24000.0f

#define DSP_PI_F     3.14159265358979323846f
#define DSP_TWO_PI_F 6.28318530717958647692f
#define DSP_SQRT2_F  1.41421356237309504880f

/* Transposed Direct Form II 2-pole Butterworth biquad */
typedef struct {
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float z1;
    float z2;
} biquad_t;

static inline void biquad_reset(biquad_t *bq) {
    bq->z1 = 0.0f;
    bq->z2 = 0.0f;
}

static inline void biquad_init(biquad_t *bq) {
    bq->b0 = 1.0f;
    bq->b1 = 0.0f;
    bq->b2 = 0.0f;
    bq->a1 = 0.0f;
    bq->a2 = 0.0f;
    bq->z1 = 0.0f;
    bq->z2 = 0.0f;
}

static inline void biquad_set_butterworth_lpf(biquad_t *bq, float fc, float sr) {
    const float safe_sr = (sr > 100.0f) ? sr : SP1_SAMPLE_RATE;
    const float clamped_fc = dsp_clampf(fc, 10.0f, safe_sr * 0.45f);
    const float w0 = DSP_TWO_PI_F * clamped_fc / safe_sr;
    const float cos_w0 = cosf(w0);
    const float alpha = sinf(w0) / DSP_SQRT2_F;
    const float inv_a0 = 1.0f / (1.0f + alpha);

    bq->b0 = (1.0f - cos_w0) * 0.5f * inv_a0;
    bq->b1 = (1.0f - cos_w0) * inv_a0;
    bq->b2 = bq->b0;
    bq->a1 = -2.0f * cos_w0 * inv_a0;
    bq->a2 = (1.0f - alpha) * inv_a0;
}

static inline void biquad_set_butterworth_hpf(biquad_t *bq, float fc, float sr) {
    const float safe_sr = (sr > 100.0f) ? sr : SP1_SAMPLE_RATE;
    const float clamped_fc = dsp_clampf(fc, 10.0f, safe_sr * 0.45f);
    const float w0 = DSP_TWO_PI_F * clamped_fc / safe_sr;
    const float cos_w0 = cosf(w0);
    const float alpha = sinf(w0) / DSP_SQRT2_F;
    const float inv_a0 = 1.0f / (1.0f + alpha);

    bq->b0 = (1.0f + cos_w0) * 0.5f * inv_a0;
    bq->b1 = -(1.0f + cos_w0) * inv_a0;
    bq->b2 = bq->b0;
    bq->a1 = -2.0f * cos_w0 * inv_a0;
    bq->a2 = (1.0f - alpha) * inv_a0;
}

/* Matched 2nd-order Butterworth all-pass: matches LP4(z) + HP4(z) phase identically */
static inline void biquad_set_allpass2(biquad_t *bq, float fc, float sr) {
    const float safe_sr = (sr > 100.0f) ? sr : SP1_SAMPLE_RATE;
    const float clamped_fc = dsp_clampf(fc, 10.0f, safe_sr * 0.45f);
    const float w0 = DSP_TWO_PI_F * clamped_fc / safe_sr;
    const float cos_w0 = cosf(w0);
    const float alpha = sinf(w0) / DSP_SQRT2_F;
    const float inv_a0 = 1.0f / (1.0f + alpha);

    bq->b0 = (1.0f - alpha) * inv_a0;
    bq->b1 = -2.0f * cos_w0 * inv_a0;
    bq->b2 = 1.0f;
    bq->a1 = -2.0f * cos_w0 * inv_a0;
    bq->a2 = (1.0f - alpha) * inv_a0;
}

static inline float biquad_process(biquad_t *bq, float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) x = 0.0f;
#endif
    const float y = bq->b0 * x + bq->z1;
    const float next_z1 = bq->b1 * x - bq->a1 * y + bq->z2;
    const float next_z2 = bq->b2 * x - bq->a2 * y;
#ifdef DUBSPECIAL_HOST_TEST
    bq->z1 = dsp_flush_denormalf(next_z1, 1e-15f);
    bq->z2 = dsp_flush_denormalf(next_z2, 1e-15f);
    return dsp_isfinitef(y) ? y : 0.0f;
#else
    /* Hardware FPSCR.FZ=1 & DN=1 handles denormals/NaNs in 0 cycles */
    bq->z1 = next_z1;
    bq->z2 = next_z2;
    return y;
#endif
}

static inline float dsp_poly_blep_inv(float t, float dt, float inv_dt) {
    if (t < dt) {
        const float x = t * inv_dt;
        return x + x - x * x - 1.0f;
    }
    if (t > 1.0f - dt) {
        const float x = (t - 1.0f) * inv_dt;
        return x * x + x + x + 1.0f;
    }
    return 0.0f;
}

static inline float dsp_poly_blep(float t, float dt) {
    if (dt <= 0.0f) return 0.0f;
    return dsp_poly_blep_inv(t, dt, 1.0f / dt);
}

static inline float dsp_lcg_white(uint32_t *seed) {
    uint32_t s = *seed * 1664525u + 1013904223u;
    *seed = s;
    /* Signed top-24-bit conversion avoids float bias and compiles to 2 instructions on M4F */
    return (float)(int32_t)(s >> 8) * (1.0f / 8388608.0f) - 1.0f;
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_COMMON_H */
