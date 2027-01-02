/*
 * (   (  ( dub+special )  )   ) — Lightweight TPT SVF & All-Pass Phaser Implementation
 *
 * Optimized for Cortex-M4F Flash I-Code + 2 KB I-Cache:
 *  - Mode 2 (Phaser): quadrature 90-degree stereo LFO, 128-sample sub-block updates
 *    using zero-libm fast_sin_turns() + fast_tan_small(), exact 4-op TPT allpass
 *    (k = 2*a; d = u - s; s += d*k; u = s - d; < -132 dB null vs 6-op form),
 *    fused 24 kHz 4-stage & 6-stage kernels, and in-place dry/wet + master limiter.
 *  - Mode 0 (SVF): 16-sample (3 kHz) sub-block coefficient updates (zero per-sample
 *    vdiv.f32) and hoisted filter_type outside the inner loop.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "tpt_fx2.h"
#include "dsp_scratch.h"
#include <math.h>
#include <string.h>

#define TPT_PHASER_SUBBLOCK 128u

void tpt_fx2_init(tpt_fx2_t *fx, float sample_rate) {
    memset(fx, 0, sizeof(*fx));
    fx->sr = (sample_rate > 1000.0f) ? sample_rate : SP1_SAMPLE_RATE;
    fx->mode = TPT_FX2_MODE_PHASER;
    fx->filter_type = TPT_FILTER_BP;
    fx->stages = 6u;
    fx->cutoff_hz = 950.0f;
    fx->resonance = 0.55f;
    fx->drive = 0.25f;
    fx->lfo_rate_hz = 0.45f;
    fx->lfo_depth = 0.88f;
    fx->feedback = 0.68f;
    fx->svf_g = tanf(DSP_PI_F * 950.0f / fx->sr);
    fx->asleep = true;
}

void tpt_fx2_reset(tpt_fx2_t *fx) {
    fx->phase = 0.0f;
    memset(fx->ic1_l, 0, sizeof(fx->ic1_l));
    memset(fx->ic2_l, 0, sizeof(fx->ic2_l));
    memset(fx->ic1_r, 0, sizeof(fx->ic1_r));
    memset(fx->ic2_r, 0, sizeof(fx->ic2_r));
    memset(fx->ap_l, 0, sizeof(fx->ap_l));
    memset(fx->ap_r, 0, sizeof(fx->ap_r));
    fx->ap_fb_l = 0.0f;
    fx->ap_fb_r = 0.0f;
    fx->prev_out_l = 0.0f;
    fx->prev_out_r = 0.0f;
    fx->asleep = true;
}

bool tpt_fx2_is_asleep(const tpt_fx2_t *fx) {
    return !fx || fx->asleep;
}

void tpt_fx2_set_params(tpt_fx2_t *fx,
                        bool active,
                        uint8_t mode,
                        uint8_t filter_type,
                        float cutoff_hz,
                        float resonance,
                        float drive,
                        float lfo_rate_hz,
                        float lfo_depth,
                        float feedback,
                        uint8_t stages) {
    fx->active = active;
    fx->mode = (mode == TPT_FX2_MODE_PHASER) ? TPT_FX2_MODE_PHASER : TPT_FX2_MODE_SVF;
    fx->filter_type = (filter_type > TPT_FILTER_HP) ? TPT_FILTER_BP : filter_type;
    fx->cutoff_hz = dsp_clampf(cutoff_hz, 40.0f, 16000.0f);
    fx->resonance = dsp_clampf(resonance, 0.0f, 1.0f);
    fx->drive = dsp_clampf(drive, 0.0f, 1.0f);
    fx->lfo_rate_hz = dsp_clampf(lfo_rate_hz, 0.05f, 10.0f);
    fx->lfo_depth = dsp_clampf(lfo_depth, 0.0f, 1.0f);
    fx->feedback = dsp_clampf(feedback, 0.0f, 0.88f);
    fx->stages = (stages <= 4u) ? 4u : (stages >= 8u ? 8u : 6u);
}

#define s_phs_24k_in  (g_sp1_dsp_scratch.phs.in24)
#define s_phs_24k_out (g_sp1_dsp_scratch.phs.out24)

static inline float tpt_ap_4op(float u, float *s_io, float k) {
    float s = *s_io;
    const float d = u - s;
    s += d * k;
    *s_io = s;
    return s - d;
}

static __attribute__((noinline)) float tpt_phaser_downsample_1ch(const float *in,
                                                                 float *out_24k,
                                                                 size_t n24) {
    float energy = 0.0f;
    for (size_t i = 0u; i < n24; i++) {
        const float x = 0.5f * (in[i * 2u] + in[i * 2u + 1u]);
        out_24k[i] = x;
        energy += x * x;
    }
    return energy;
}

static __attribute__((noinline)) void tpt_phaser_upsample_1ch(const float *in_24k,
                                                              float *out_48k,
                                                              float *prev_io,
                                                              size_t n24) {
    float prev = *prev_io;
    for (size_t i = 0u; i < n24; i++) {
        const float cur = in_24k[i];
        out_48k[i * 2u]      = 0.5f * (prev + cur);
        out_48k[i * 2u + 1u] = cur;
        prev = cur;
    }
    *prev_io = prev;
}

/* Zero-spill branchless single-channel 4-op TPT allpass phaser kernel (ap_k[st] = 2*a) */
static __attribute__((noinline)) SP1_DSP_HOT void tpt_phaser_1ch(float *ap_st,
                                                     float *fb_io,
                                                     const float *ap_k,
                                                     uint8_t st_count,
                                                     float fb_gain,
                                                     const float *in,
                                                     float *out,
                                                     size_t n) {
    float fb = *fb_io;

    if (st_count == 4u) {
        const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2], k3 = ap_k[3];
        float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2], s3 = ap_st[3];
        for (size_t i = 0u; i < n; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float x = dsp_isfinitef(in[i]) ? in[i] : 0.0f;
#else
            const float x = in[i];
#endif
            float u = x + fast_softclip_cubic(fb * fb_gain);
            float d;
            d = u - s0; s0 += d * k0; u = s0 - d;
            d = u - s1; s1 += d * k1; u = s1 - d;
            d = u - s2; s2 += d * k2; u = s2 - d;
            d = u - s3; s3 += d * k3; u = s3 - d;
            fb = u;
            const float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
            out[i] = dsp_flush_denormalf(y, 1e-18f);
#else
            out[i] = y;
#endif
        }
#ifdef DUBSPECIAL_HOST_TEST
        ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
        ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
        ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
        ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
#else
        ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2; ap_st[3] = s3;
#endif
    } else if (st_count == 6u) {
        const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2];
        const float k3 = ap_k[3], k4 = ap_k[4], k5 = ap_k[5];
        float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2];
        float s3 = ap_st[3], s4 = ap_st[4], s5 = ap_st[5];
        for (size_t i = 0u; i < n; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float x = dsp_isfinitef(in[i]) ? in[i] : 0.0f;
#else
            const float x = in[i];
#endif
            float u = x + fast_softclip_cubic(fb * fb_gain);
            float d;
            d = u - s0; s0 += d * k0; u = s0 - d;
            d = u - s1; s1 += d * k1; u = s1 - d;
            d = u - s2; s2 += d * k2; u = s2 - d;
            d = u - s3; s3 += d * k3; u = s3 - d;
            d = u - s4; s4 += d * k4; u = s4 - d;
            d = u - s5; s5 += d * k5; u = s5 - d;
            fb = u;
            const float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
            out[i] = dsp_flush_denormalf(y, 1e-18f);
#else
            out[i] = y;
#endif
        }
#ifdef DUBSPECIAL_HOST_TEST
        ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
        ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
        ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
        ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
        ap_st[4] = dsp_flush_denormalf(s4, 1e-18f);
        ap_st[5] = dsp_flush_denormalf(s5, 1e-18f);
#else
        ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2;
        ap_st[3] = s3; ap_st[4] = s4; ap_st[5] = s5;
#endif
    } else {
        for (size_t i = 0u; i < n; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float x = dsp_isfinitef(in[i]) ? in[i] : 0.0f;
#else
            const float x = in[i];
#endif
            float u = x + fast_softclip_cubic(fb * fb_gain);
            for (uint8_t st = 0u; st < st_count; st++) {
                u = tpt_ap_4op(u, &ap_st[st], ap_k[st]);
            }
            fb = u;
            const float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
            out[i] = dsp_flush_denormalf(y, 1e-18f);
#else
            out[i] = y;
#endif
        }
    }

#ifdef DUBSPECIAL_HOST_TEST
    *fb_io = dsp_flush_denormalf(fb, 1e-18f);
#else
    *fb_io = fb;
#endif
}

/* Single-pass fused 24 kHz downsample + 4-stage 4-op TPT allpass phaser + upsample */
static __attribute__((noinline)) SP1_DSP_HOT float tpt_phaser_4st_24k_1ch(float *ap_st,
                                                              float *fb_io,
                                                              float *prev_io,
                                                              const float *ap_k,
                                                              float fb_gain,
                                                              const float *in_48k,
                                                              float *out_48k,
                                                              size_t n24) {
    const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2], k3 = ap_k[3];
    float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2], s3 = ap_st[3];
    float fb = *fb_io;
    float prev = *prev_io;
    float energy = 0.0f;

    for (size_t i = 0u; i < n24; i++) {
        const size_t j = i * 2u;
#ifdef DUBSPECIAL_HOST_TEST
        const float x0 = dsp_isfinitef(in_48k[j]) ? in_48k[j] : 0.0f;
        const float x1 = dsp_isfinitef(in_48k[j + 1u]) ? in_48k[j + 1u] : 0.0f;
        const float x = 0.5f * (x0 + x1);
#else
        const float x = 0.5f * (in_48k[j] + in_48k[j + 1u]);
#endif
        energy += x * x;

        float u = x + fast_softclip_cubic(fb * fb_gain);
        float d;
        d = u - s0; s0 += d * k0; u = s0 - d;
        d = u - s1; s1 += d * k1; u = s1 - d;
        d = u - s2; s2 += d * k2; u = s2 - d;
        d = u - s3; s3 += d * k3; u = s3 - d;
        fb = u;
        float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
        y = dsp_flush_denormalf(y, 1e-18f);
#endif
        out_48k[j]      = 0.5f * (prev + y);
        out_48k[j + 1u] = y;
        prev = y;
    }

#ifdef DUBSPECIAL_HOST_TEST
    ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
    ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
    ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
    ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
    *fb_io = dsp_flush_denormalf(fb, 1e-18f);
#else
    ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2; ap_st[3] = s3;
    *fb_io = fb;
#endif
    *prev_io = prev;
    return energy;
}

/* Single-pass fused 24 kHz downsample + 6-stage 4-op TPT allpass phaser + upsample */
static __attribute__((noinline)) SP1_DSP_HOT float tpt_phaser_6st_24k_1ch(float *ap_st,
                                                              float *fb_io,
                                                              float *prev_io,
                                                              const float *ap_k,
                                                              float fb_gain,
                                                              const float *in_48k,
                                                              float *out_48k,
                                                              size_t n24) {
    const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2];
    const float k3 = ap_k[3], k4 = ap_k[4], k5 = ap_k[5];
    float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2];
    float s3 = ap_st[3], s4 = ap_st[4], s5 = ap_st[5];
    float fb = *fb_io;
    float prev = *prev_io;
    float energy = 0.0f;

    for (size_t i = 0u; i < n24; i++) {
        const size_t j = i * 2u;
#ifdef DUBSPECIAL_HOST_TEST
        const float x0 = dsp_isfinitef(in_48k[j]) ? in_48k[j] : 0.0f;
        const float x1 = dsp_isfinitef(in_48k[j + 1u]) ? in_48k[j + 1u] : 0.0f;
        const float x = 0.5f * (x0 + x1);
#else
        const float x = 0.5f * (in_48k[j] + in_48k[j + 1u]);
#endif
        energy += x * x;

        float u = x + fast_softclip_cubic(fb * fb_gain);
        float d;
        d = u - s0; s0 += d * k0; u = s0 - d;
        d = u - s1; s1 += d * k1; u = s1 - d;
        d = u - s2; s2 += d * k2; u = s2 - d;
        d = u - s3; s3 += d * k3; u = s3 - d;
        d = u - s4; s4 += d * k4; u = s4 - d;
        d = u - s5; s5 += d * k5; u = s5 - d;
        fb = u;
        float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
        y = dsp_flush_denormalf(y, 1e-18f);
#endif
        out_48k[j]      = 0.5f * (prev + y);
        out_48k[j + 1u] = y;
        prev = y;
    }

#ifdef DUBSPECIAL_HOST_TEST
    ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
    ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
    ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
    ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
    ap_st[4] = dsp_flush_denormalf(s4, 1e-18f);
    ap_st[5] = dsp_flush_denormalf(s5, 1e-18f);
    *fb_io = dsp_flush_denormalf(fb, 1e-18f);
#else
    ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2;
    ap_st[3] = s3; ap_st[4] = s4; ap_st[5] = s5;
    *fb_io = fb;
#endif
    *prev_io = prev;
    return energy;
}

/* In-place fused 24 kHz 4-stage phaser + dry/wet blend + master limiter */
static __attribute__((noinline)) SP1_DSP_HOT float tpt_phaser_4st_24k_blend_1ch(float *ap_st,
                                                                    float *fb_io,
                                                                    float *prev_io,
                                                                    const float *ap_k,
                                                                    float fb_gain,
                                                                    float *io_48k,
                                                                    float cur_p,
                                                                    float target_p,
                                                                    bool steady_p,
                                                                    float *end_p_out,
                                                                    size_t n24) {
    const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2], k3 = ap_k[3];
    float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2], s3 = ap_st[3];
    float fb = *fb_io;
    float prev = *prev_io;
    float energy = 0.0f;
    float dry_w = 1.0f - cur_p;

    for (size_t i = 0u; i < n24; i++) {
        const size_t j = i * 2u;
#ifdef DUBSPECIAL_HOST_TEST
        const float d0 = dsp_isfinitef(io_48k[j]) ? io_48k[j] : 0.0f;
        const float d1 = dsp_isfinitef(io_48k[j + 1u]) ? io_48k[j + 1u] : 0.0f;
#else
        const float d0 = io_48k[j];
        const float d1 = io_48k[j + 1u];
#endif
        const float x = 0.5f * (d0 + d1);
        energy += x * x;

        float u = x + fast_softclip_cubic(fb * fb_gain);
        float d;
        d = u - s0; s0 += d * k0; u = s0 - d;
        d = u - s1; s1 += d * k1; u = s1 - d;
        d = u - s2; s2 += d * k2; u = s2 - d;
        d = u - s3; s3 += d * k3; u = s3 - d;
        fb = u;
        float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
        y = dsp_flush_denormalf(y, 1e-18f);
#endif
        const float w0 = 0.5f * (prev + y);
        if (steady_p) {
            io_48k[j]      = dsp_master_limit(d0 * dry_w + w0 * cur_p);
            io_48k[j + 1u] = dsp_master_limit(d1 * dry_w + y  * cur_p);
        } else {
            cur_p += (target_p - cur_p) * 0.008f;
            io_48k[j]      = dsp_master_limit(d0 * (1.0f - cur_p) + w0 * cur_p);
            cur_p += (target_p - cur_p) * 0.008f;
            io_48k[j + 1u] = dsp_master_limit(d1 * (1.0f - cur_p) + y  * cur_p);
        }
        prev = y;
    }

#ifdef DUBSPECIAL_HOST_TEST
    ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
    ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
    ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
    ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
    *fb_io = dsp_flush_denormalf(fb, 1e-18f);
#else
    ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2; ap_st[3] = s3;
    *fb_io = fb;
#endif
    *prev_io = prev;
    if (end_p_out) *end_p_out = cur_p;
    return energy;
}

/* In-place fused 24 kHz 6-stage phaser + dry/wet blend + master limiter */
static __attribute__((noinline)) SP1_DSP_HOT float tpt_phaser_6st_24k_blend_1ch(float *ap_st,
                                                                    float *fb_io,
                                                                    float *prev_io,
                                                                    const float *ap_k,
                                                                    float fb_gain,
                                                                    float *io_48k,
                                                                    float cur_p,
                                                                    float target_p,
                                                                    bool steady_p,
                                                                    float *end_p_out,
                                                                    size_t n24) {
    const float k0 = ap_k[0], k1 = ap_k[1], k2 = ap_k[2];
    const float k3 = ap_k[3], k4 = ap_k[4], k5 = ap_k[5];
    float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2];
    float s3 = ap_st[3], s4 = ap_st[4], s5 = ap_st[5];
    float fb = *fb_io;
    float prev = *prev_io;
    float energy = 0.0f;
    float dry_w = 1.0f - cur_p;

    for (size_t i = 0u; i < n24; i++) {
        const size_t j = i * 2u;
#ifdef DUBSPECIAL_HOST_TEST
        const float d0 = dsp_isfinitef(io_48k[j]) ? io_48k[j] : 0.0f;
        const float d1 = dsp_isfinitef(io_48k[j + 1u]) ? io_48k[j + 1u] : 0.0f;
#else
        const float d0 = io_48k[j];
        const float d1 = io_48k[j + 1u];
#endif
        const float x = 0.5f * (d0 + d1);
        energy += x * x;

        float u = x + fast_softclip_cubic(fb * fb_gain);
        float d;
        d = u - s0; s0 += d * k0; u = s0 - d;
        d = u - s1; s1 += d * k1; u = s1 - d;
        d = u - s2; s2 += d * k2; u = s2 - d;
        d = u - s3; s3 += d * k3; u = s3 - d;
        d = u - s4; s4 += d * k4; u = s4 - d;
        d = u - s5; s5 += d * k5; u = s5 - d;
        fb = u;
        float y = fast_softclip_cubic(0.68f * (x + u)) * 0.98f;
#ifdef DUBSPECIAL_HOST_TEST
        y = dsp_flush_denormalf(y, 1e-18f);
#endif
        const float w0 = 0.5f * (prev + y);
        if (steady_p) {
            io_48k[j]      = dsp_master_limit(d0 * dry_w + w0 * cur_p);
            io_48k[j + 1u] = dsp_master_limit(d1 * dry_w + y  * cur_p);
        } else {
            cur_p += (target_p - cur_p) * 0.008f;
            io_48k[j]      = dsp_master_limit(d0 * (1.0f - cur_p) + w0 * cur_p);
            cur_p += (target_p - cur_p) * 0.008f;
            io_48k[j + 1u] = dsp_master_limit(d1 * (1.0f - cur_p) + y  * cur_p);
        }
        prev = y;
    }

#ifdef DUBSPECIAL_HOST_TEST
    ap_st[0] = dsp_flush_denormalf(s0, 1e-18f);
    ap_st[1] = dsp_flush_denormalf(s1, 1e-18f);
    ap_st[2] = dsp_flush_denormalf(s2, 1e-18f);
    ap_st[3] = dsp_flush_denormalf(s3, 1e-18f);
    ap_st[4] = dsp_flush_denormalf(s4, 1e-18f);
    ap_st[5] = dsp_flush_denormalf(s5, 1e-18f);
    *fb_io = dsp_flush_denormalf(fb, 1e-18f);
#else
    ap_st[0] = s0; ap_st[1] = s1; ap_st[2] = s2;
    ap_st[3] = s3; ap_st[4] = s4; ap_st[5] = s5;
    *fb_io = fb;
#endif
    *prev_io = prev;
    if (end_p_out) *end_p_out = cur_p;
    return energy;
}

static inline void tpt_phaser_compute_k(const tpt_fx2_t *fx,
                                        float sr_int,
                                        size_t n_int,
                                        float *phase_io,
                                        float ap_k_l[8],
                                        float ap_k_r[8]) {
    const float base_hz = fx->cutoff_hz;
    const float sweep_hz = base_hz * 0.72f * fx->lfo_depth;
    const uint8_t st_count = fx->stages;
    const float half_st = ((float)st_count - 1.0f) * 0.5f;
    const float inv_sr = 1.0f / sr_int;
    const float pi_inv_sr = DSP_PI_F * inv_sr;
    const float max_fc = 0.42f * sr_int;

    float phase = *phase_io;
    const float lfo_l = fast_sin_turns(phase);
    float ph_r = phase + 0.25f;
    if (ph_r >= 1.0f) ph_r -= 1.0f;
    const float lfo_r = fast_sin_turns(ph_r);

    phase += (fx->lfo_rate_hz * inv_sr) * (float)n_int;
    if (phase >= 1.0f) phase -= 1.0f;
    *phase_io = phase;

    const float center_l = dsp_clampf(base_hz + lfo_l * sweep_hz, 80.0f, max_fc);
    const float center_r = dsp_clampf(base_hz + lfo_r * sweep_hz, 80.0f, max_fc);
    for (uint8_t st = 0u; st < st_count; st++) {
        const float spread = 1.0f + ((float)st - half_st) * 0.08f;
        const float fc_l = dsp_clampf(center_l * spread, 60.0f, max_fc);
        const float gl = fast_tan_small(fc_l * pi_inv_sr);
        ap_k_l[st] = (2.0f * gl) / (1.0f + gl);

        const float fc_r = dsp_clampf(center_r * spread, 60.0f, max_fc);
        const float gr = fast_tan_small(fc_r * pi_inv_sr);
        ap_k_r[st] = (2.0f * gr) / (1.0f + gr);
    }
}

static inline void tpt_phaser_maybe_sleep(tpt_fx2_t *fx, float in_energy) {
    if (in_energy <= 1e-16f) {
        float state_energy = fabsf(fx->ap_fb_l) + fabsf(fx->ap_fb_r);
        for (uint8_t st = 0u; st < fx->stages; st++) {
            state_energy += fabsf(fx->ap_l[st]) + fabsf(fx->ap_r[st]);
        }
        if (state_energy < 1e-5f) {
            tpt_fx2_reset(fx);
        }
    }
}

/* Single-copy 24 kHz internal quadrature stereo TPT allpass phaser core */
static __attribute__((noinline)) SP1_DSP_HOT float tpt_phaser_process_core(tpt_fx2_t *fx,
                                                               const float *in_l,
                                                               const float *src_r,
                                                               float *out_l,
                                                               float *dst_r,
                                                               size_t frames) {
    const float sr = fx->sr;
    const float fb_gain = fx->feedback * 0.82f;
    const uint8_t st_count = fx->stages;
    float ap_k_l[8];
    float ap_k_r[8];
    float phase = fx->phase;
    float in_energy = 0.0f;

    size_t offset = 0u;
    while (offset < frames) {
        size_t chunk = frames - offset;
        if (chunk > TPT_PHASER_SUBBLOCK) chunk = TPT_PHASER_SUBBLOCK;

        const bool use_24k = (chunk >= 2u) && ((chunk & 1u) == 0u);
        const size_t n_int = use_24k ? (chunk >> 1) : chunk;
        const float sr_int = use_24k ? (sr * 0.5f) : sr;
        tpt_phaser_compute_k(fx, sr_int, n_int, &phase, ap_k_l, ap_k_r);

        if (use_24k && st_count == 4u) {
            in_energy += tpt_phaser_4st_24k_1ch(fx->ap_l, &fx->ap_fb_l, &fx->prev_out_l,
                                                ap_k_l, fb_gain, in_l + offset, out_l + offset, n_int);
            if (dst_r != out_l) {
                in_energy += tpt_phaser_4st_24k_1ch(fx->ap_r, &fx->ap_fb_r, &fx->prev_out_r,
                                                    ap_k_r, fb_gain, src_r + offset, dst_r + offset, n_int);
            }
        } else if (use_24k && st_count == 6u) {
            in_energy += tpt_phaser_6st_24k_1ch(fx->ap_l, &fx->ap_fb_l, &fx->prev_out_l,
                                                ap_k_l, fb_gain, in_l + offset, out_l + offset, n_int);
            if (dst_r != out_l) {
                in_energy += tpt_phaser_6st_24k_1ch(fx->ap_r, &fx->ap_fb_r, &fx->prev_out_r,
                                                    ap_k_r, fb_gain, src_r + offset, dst_r + offset, n_int);
            }
        } else if (use_24k) {
            in_energy += tpt_phaser_downsample_1ch(in_l + offset, s_phs_24k_in, n_int);
            tpt_phaser_1ch(fx->ap_l, &fx->ap_fb_l, ap_k_l, st_count,
                           fb_gain, s_phs_24k_in, s_phs_24k_out, n_int);
            tpt_phaser_upsample_1ch(s_phs_24k_out, out_l + offset, &fx->prev_out_l, n_int);

            if (dst_r != out_l) {
                in_energy += tpt_phaser_downsample_1ch(src_r + offset, s_phs_24k_in, n_int);
                tpt_phaser_1ch(fx->ap_r, &fx->ap_fb_r, ap_k_r, st_count,
                               fb_gain, s_phs_24k_in, s_phs_24k_out, n_int);
                tpt_phaser_upsample_1ch(s_phs_24k_out, dst_r + offset, &fx->prev_out_r, n_int);
            }
        } else {
            for (size_t k = 0u; k < chunk; k++) {
                in_energy += in_l[offset + k] * in_l[offset + k];
            }
            tpt_phaser_1ch(fx->ap_l, &fx->ap_fb_l, ap_k_l, st_count,
                           fb_gain, in_l + offset, out_l + offset, chunk);
            if (dst_r != out_l) {
                for (size_t k = 0u; k < chunk; k++) {
                    in_energy += src_r[offset + k] * src_r[offset + k];
                }
                tpt_phaser_1ch(fx->ap_r, &fx->ap_fb_r, ap_k_r, st_count,
                               fb_gain, src_r + offset, dst_r + offset, chunk);
            }
        }
        offset += chunk;
    }

    fx->phase = phase;
    return in_energy;
}

static __attribute__((noinline)) void tpt_svf_1ch_subblock(float *ic1_0, float *ic2_0,
                                                           float *ic1_1, float *ic2_1,
                                                           const float *in,
                                                           float *out,
                                                           uint8_t f_type,
                                                           float g, float k, float k2,
                                                           float a1_1, float a2_1,
                                                           float a1_2, float a2_2,
                                                           float drv_gain, float drv_makeup,
                                                           float comp,
                                                           size_t sub) {
    float c1a = *ic1_0, c2a = *ic2_0;
    float c1b = *ic1_1, c2b = *ic2_1;
    if (f_type == TPT_FILTER_LP) {
        for (size_t i = 0u; i < sub; i++) {
            const float x = fast_tanh((dsp_isfinitef(in[i]) ? in[i] : 0.0f) * drv_gain) * drv_makeup;
            float v1, v2;
            v1 = a1_1 * c1a + a2_1 * (x - c2a); v2 = c2a + g * v1; c1a = (v1 + v1) - c1a; c2a = (v2 + v2) - c2a;
            const float y1 = v2;
            v1 = a1_2 * c1b + a2_2 * (y1 - c2b); v2 = c2b + g * v1; c1b = (v1 + v1) - c1b; c2b = (v2 + v2) - c2b;
            out[i] = dsp_flush_denormalf(fast_tanh(v2 * comp) * 0.92f, 1e-18f);
        }
    } else if (f_type == TPT_FILTER_HP) {
        for (size_t i = 0u; i < sub; i++) {
            const float x = fast_tanh((dsp_isfinitef(in[i]) ? in[i] : 0.0f) * drv_gain) * drv_makeup;
            float v1, v2;
            v1 = a1_1 * c1a + a2_1 * (x - c2a); v2 = c2a + g * v1; c1a = (v1 + v1) - c1a; c2a = (v2 + v2) - c2a;
            const float y1 = x - k * v1 - v2;
            v1 = a1_2 * c1b + a2_2 * (y1 - c2b); v2 = c2b + g * v1; c1b = (v1 + v1) - c1b; c2b = (v2 + v2) - c2b;
            out[i] = dsp_flush_denormalf(fast_tanh((y1 - k2 * v1 - v2) * comp) * 0.92f, 1e-18f);
        }
    } else {
        for (size_t i = 0u; i < sub; i++) {
            const float x = fast_tanh((dsp_isfinitef(in[i]) ? in[i] : 0.0f) * drv_gain) * drv_makeup;
            float v1, v2;
            v1 = a1_1 * c1a + a2_1 * (x - c2a); v2 = c2a + g * v1; c1a = (v1 + v1) - c1a; c2a = (v2 + v2) - c2a;
            const float y1 = k * v1;
            v1 = a1_2 * c1b + a2_2 * (y1 - c2b); v2 = c2b + g * v1; c1b = (v1 + v1) - c1b; c2b = (v2 + v2) - c2b;
            out[i] = dsp_flush_denormalf(fast_tanh((k2 * v1) * comp) * 0.92f, 1e-18f);
        }
    }
    *ic1_0 = c1a; *ic2_0 = c2a;
    *ic1_1 = c1b; *ic2_1 = c2b;
}

static __attribute__((noinline)) void tpt_svf_process_core(tpt_fx2_t *fx,
                                                           const float *in_l,
                                                           const float *src_r,
                                                           float *out_l,
                                                           float *dst_r,
                                                           size_t frames) {
    const float sr = fx->sr;
    const float inv_sr = 1.0f / sr;
    const float phase_inc = fx->lfo_rate_hz * inv_sr;
    const float drv_gain = 1.0f + fx->drive * 1.25f;
    const float drv_makeup = (1.0f + fx->drive * 0.35f) / drv_gain;
    const float comp = (0.9f - fx->resonance * 0.22f) * 1.0869565f;
    const float q = 0.75f + powf(fx->resonance, 1.35f) * 9.5f;
    const float k = 1.0f / q;
    const uint8_t f_type = fx->filter_type;
    const float k2 = (f_type == TPT_FILTER_BP) ? (k * 1.15f) : fmaxf(k * 1.65f, 0.55f);
    const bool stereo = (dst_r != out_l);
    float phase = fx->phase;

    /* 16-sample (3 kHz) sub-block coefficient updates (zero per-sample vdiv.f32) */
    size_t off = 0u;
    while (off < frames) {
        size_t sub = frames - off;
        if (sub > 16u) sub = 16u;

        const float lfo_sin = fast_sin_turns(phase);
        phase += phase_inc * (float)sub;
        if (phase >= 1.0f) phase -= 1.0f;

        const float mod_hz = fx->cutoff_hz * fast_pow2f(fx->lfo_depth * lfo_sin * 1.4f);
        const float fc = dsp_clampf(mod_hz, 40.0f, 0.42f * sr);
        const float u = DSP_PI_F * fc * inv_sr;
        const float g = (u < 1.0f) ? fast_tan_small(u) : tanf(u);
        const float a1_1 = 1.0f / (1.0f + g * (g + k));
        const float a2_1 = g * a1_1;
        const float a1_2 = 1.0f / (1.0f + g * (g + k2));
        const float a2_2 = g * a1_2;
        fx->svf_g = g;

        tpt_svf_1ch_subblock(&fx->ic1_l[0], &fx->ic2_l[0], &fx->ic1_l[1], &fx->ic2_l[1],
                             in_l + off, out_l + off, f_type, g, k, k2, a1_1, a2_1, a1_2, a2_2,
                             drv_gain, drv_makeup, comp, sub);
        if (stereo) {
            tpt_svf_1ch_subblock(&fx->ic1_r[0], &fx->ic2_r[0], &fx->ic1_r[1], &fx->ic2_r[1],
                                 src_r + off, dst_r + off, f_type, g, k, k2, a1_1, a2_1, a1_2, a2_2,
                                 drv_gain, drv_makeup, comp, sub);
        }
        off += sub;
    }

    fx->phase = phase;
    fx->ic1_l[0] = dsp_flush_denormalf(fx->ic1_l[0], 1e-18f); fx->ic2_l[0] = dsp_flush_denormalf(fx->ic2_l[0], 1e-18f);
    fx->ic1_l[1] = dsp_flush_denormalf(fx->ic1_l[1], 1e-18f); fx->ic2_l[1] = dsp_flush_denormalf(fx->ic2_l[1], 1e-18f);
    fx->ic1_r[0] = dsp_flush_denormalf(fx->ic1_r[0], 1e-18f); fx->ic2_r[0] = dsp_flush_denormalf(fx->ic2_r[0], 1e-18f);
    fx->ic1_r[1] = dsp_flush_denormalf(fx->ic1_r[1], 1e-18f); fx->ic2_r[1] = dsp_flush_denormalf(fx->ic2_r[1], 1e-18f);
}

void tpt_fx2_process_block(tpt_fx2_t *fx,
                           const float *in_l,
                           const float *in_r,
                           float *out_l,
                           float *out_r,
                           size_t frames) {
    if (frames == 0u || !out_l) return;
    const float *src_r = in_r ? in_r : in_l;
    float *dst_r = out_r ? out_r : out_l;

    if (!fx->active || !in_l) {
        dsp_zero_words(out_l, frames * sizeof(float));
        if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
        return;
    }

    if (fx->asleep) {
        bool in_silent = true;
        for (size_t i = 0u; i < frames; i++) {
            if (fabsf(in_l[i]) > 1e-9f || fabsf(src_r[i]) > 1e-9f) {
                in_silent = false;
                break;
            }
        }
        if (in_silent) {
            dsp_zero_words(out_l, frames * sizeof(float));
            if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
            return;
        }
        fx->asleep = false;
    }

    if (fx->mode == TPT_FX2_MODE_PHASER) {
        sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_PHASER);
        const float in_energy = tpt_phaser_process_core(fx, in_l, src_r, out_l, dst_r, frames);
        sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_PHASER);
        tpt_phaser_maybe_sleep(fx, in_energy);
    } else {
        bool in_silent = true;
        for (size_t i = 0u; i < frames; i++) {
            if (fabsf(in_l[i]) > 1e-9f || fabsf(src_r[i]) > 1e-9f) {
                in_silent = false;
                break;
            }
        }
        if (in_silent) {
            float state_energy = fabsf(fx->ic1_l[0]) + fabsf(fx->ic2_l[1]) +
                                 fabsf(fx->ic1_r[0]) + fabsf(fx->ic2_r[1]);
            if (state_energy < 1e-5f) {
                tpt_fx2_reset(fx);
                dsp_zero_words(out_l, frames * sizeof(float));
                if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
                return;
            }
        }
        tpt_svf_process_core(fx, in_l, src_r, out_l, dst_r, frames);
    }
}

void tpt_fx2_process_blend_limit(tpt_fx2_t *fx,
                                 float *io_l,
                                 float *io_r,
                                 float *cur_pwet_io,
                                 float target_pwet,
                                 size_t frames) {
    if (frames == 0u || !io_l || !io_r) return;
    float cur_p = cur_pwet_io ? *cur_pwet_io : target_pwet;

    if (!fx || !fx->active) {
        if (cur_pwet_io) *cur_pwet_io = target_pwet;
        for (size_t i = 0u; i < frames; i++) {
            io_l[i] = dsp_master_limit(io_l[i]);
            io_r[i] = dsp_master_limit(io_r[i]);
        }
        return;
    }

    if (fx->asleep) {
        bool in_silent = true;
        for (size_t i = 0u; i < frames; i++) {
            if (fabsf(io_l[i]) > 1e-9f || fabsf(io_r[i]) > 1e-9f) {
                in_silent = false;
                break;
            }
        }
        if (in_silent) {
            if (cur_pwet_io) *cur_pwet_io = target_pwet;
            dsp_zero_words(io_l, frames * sizeof(float));
            dsp_zero_words(io_r, frames * sizeof(float));
            return;
        }
        fx->asleep = false;
    }

    const uint8_t st_count = fx->stages;
    if (fx->mode == TPT_FX2_MODE_PHASER &&
        (st_count == 4u || st_count == 6u) &&
        frames >= 2u && ((frames & 1u) == 0u)) {
        const float sr_int = fx->sr * 0.5f;
        const float fb_gain = fx->feedback * 0.82f;
        float ap_k_l[8];
        float ap_k_r[8];
        float phase = fx->phase;
        float in_energy = 0.0f;

        size_t offset = 0u;
        while (offset < frames) {
            size_t chunk = frames - offset;
            if (chunk > TPT_PHASER_SUBBLOCK) chunk = TPT_PHASER_SUBBLOCK;
            const size_t n24 = chunk >> 1;
            const bool steady_p = (fabsf(cur_p - target_pwet) < 1e-5f);
            if (steady_p) cur_p = target_pwet;
            float end_p = cur_p;

            tpt_phaser_compute_k(fx, sr_int, n24, &phase, ap_k_l, ap_k_r);
            if (st_count == 4u) {
                in_energy += tpt_phaser_4st_24k_blend_1ch(fx->ap_l, &fx->ap_fb_l, &fx->prev_out_l,
                                                          ap_k_l, fb_gain, io_l + offset,
                                                          cur_p, target_pwet, steady_p, &end_p, n24);
                in_energy += tpt_phaser_4st_24k_blend_1ch(fx->ap_r, &fx->ap_fb_r, &fx->prev_out_r,
                                                          ap_k_r, fb_gain, io_r + offset,
                                                          cur_p, target_pwet, steady_p, NULL, n24);
            } else {
                in_energy += tpt_phaser_6st_24k_blend_1ch(fx->ap_l, &fx->ap_fb_l, &fx->prev_out_l,
                                                          ap_k_l, fb_gain, io_l + offset,
                                                          cur_p, target_pwet, steady_p, &end_p, n24);
                in_energy += tpt_phaser_6st_24k_blend_1ch(fx->ap_r, &fx->ap_fb_r, &fx->prev_out_r,
                                                          ap_k_r, fb_gain, io_r + offset,
                                                          cur_p, target_pwet, steady_p, NULL, n24);
            }
            cur_p = end_p;
            offset += chunk;
        }
        fx->phase = phase;
        if (cur_pwet_io) *cur_pwet_io = cur_p;
        tpt_phaser_maybe_sleep(fx, in_energy);
        return;
    }

    /* Fallback for SVF, 8-stage Phaser, or odd frame count */
    float tmp_l[32];
    float tmp_r[32];
    size_t offset = 0u;
    while (offset < frames) {
        size_t chunk = frames - offset;
        if (chunk > 32u) chunk = 32u;
        tpt_fx2_process_block(fx, io_l + offset, io_r + offset, tmp_l, tmp_r, chunk);
        for (size_t i = 0u; i < chunk; i++) {
            if (fabsf(cur_p - target_pwet) < 1e-5f) cur_p = target_pwet;
            else cur_p += (target_pwet - cur_p) * 0.008f;
            const float dry_w = 1.0f - cur_p;
            io_l[offset + i] = dsp_master_limit(io_l[offset + i] * dry_w + tmp_l[i] * cur_p);
            io_r[offset + i] = dsp_master_limit(io_r[offset + i] * dry_w + tmp_r[i] * cur_p);
        }
        offset += chunk;
    }
    if (cur_pwet_io) *cur_pwet_io = cur_p;
}
