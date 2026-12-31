/*
 * (   (  ( dub+special )  )   ) — Lightweight TPT SVF & All-Pass Phaser Implementation
 *
 * Optimized for Cortex-M4F Flash I-Code + 2 KB I-Cache:
 *  - Mode 2 (Phaser): quadrature 90-degree stereo LFO, 16-sample sub-block updates
 *    using zero-libm fast_sin_turns() + fast_tan_small(), zero per-sample vdiv.f32.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "tpt_fx2.h"
#include <math.h>
#include <string.h>

#define TPT_PHASER_SUBBLOCK 128u

static float tpt_svf_step(float v0, float *ic1, float *ic2, float g, float k, uint8_t f_type) {
    const float a1 = 1.0f / (1.0f + g * (g + k));
    const float a2 = g * a1;
    const float a3 = g * a2;
    const float st1 = *ic1;
    const float st2 = *ic2;
    const float v3 = v0 - st2;
    const float v1 = a1 * st1 + a2 * v3;
    const float v2 = st2 + a2 * st1 + a3 * v3;
    *ic1 = dsp_flush_denormalf(2.0f * v1 - st1, 1e-18f);
    *ic2 = dsp_flush_denormalf(2.0f * v2 - st2, 1e-18f);
    if (f_type == TPT_FILTER_LP) return v2;
    if (f_type == TPT_FILTER_HP) return v0 - k * v1 - v2;
    return k * v1;
}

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

static float s_phs_24k_in[64];
static float s_phs_24k_out[64];

static __attribute__((noinline)) float tpt_phaser_downsample_1ch(const float *in,
                                                                 float *out_24k,
                                                                 size_t n24) {
    float peak = 0.0f;
    for (size_t i = 0u; i < n24; i++) {
        const float x = 0.5f * (in[i * 2u] + in[i * 2u + 1u]);
        out_24k[i] = x;
        const float ax = fabsf(x);
        if (ax > peak) peak = ax;
    }
    return peak;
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

/* Zero-spill branchless single-channel unrolled TPT allpass phaser kernel */
static __attribute__((noinline)) void tpt_phaser_1ch(float *ap_st,
                                                     float *fb_io,
                                                     const float *ap_a,
                                                     uint8_t st_count,
                                                     float fb_gain,
                                                     const float *in,
                                                     float *out,
                                                     size_t n) {
    float fb = *fb_io;

    if (st_count == 4u) {
        const float a0 = ap_a[0], a1 = ap_a[1], a2 = ap_a[2], a3 = ap_a[3];
        float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2], s3 = ap_st[3];
        for (size_t i = 0u; i < n; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float x = dsp_isfinitef(in[i]) ? in[i] : 0.0f;
#else
            const float x = in[i];
#endif
            float u = x + fast_softclip_cubic(fb * fb_gain);
            float v, lp;
            v = (u - s0) * a0; lp = v + s0; s0 = lp + v; u = 2.0f * lp - u;
            v = (u - s1) * a1; lp = v + s1; s1 = lp + v; u = 2.0f * lp - u;
            v = (u - s2) * a2; lp = v + s2; s2 = lp + v; u = 2.0f * lp - u;
            v = (u - s3) * a3; lp = v + s3; s3 = lp + v; u = 2.0f * lp - u;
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
        const float a0 = ap_a[0], a1 = ap_a[1], a2 = ap_a[2];
        const float a3 = ap_a[3], a4 = ap_a[4], a5 = ap_a[5];
        float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2];
        float s3 = ap_st[3], s4 = ap_st[4], s5 = ap_st[5];
        for (size_t i = 0u; i < n; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float x = dsp_isfinitef(in[i]) ? in[i] : 0.0f;
#else
            const float x = in[i];
#endif
            float u = x + fast_softclip_cubic(fb * fb_gain);
            float v, lp;
            v = (u - s0) * a0; lp = v + s0; s0 = lp + v; u = 2.0f * lp - u;
            v = (u - s1) * a1; lp = v + s1; s1 = lp + v; u = 2.0f * lp - u;
            v = (u - s2) * a2; lp = v + s2; s2 = lp + v; u = 2.0f * lp - u;
            v = (u - s3) * a3; lp = v + s3; s3 = lp + v; u = 2.0f * lp - u;
            v = (u - s4) * a4; lp = v + s4; s4 = lp + v; u = 2.0f * lp - u;
            v = (u - s5) * a5; lp = v + s5; s5 = lp + v; u = 2.0f * lp - u;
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
                const float al = ap_a[st];
                const float st_v = ap_st[st];
                const float v = (u - st_v) * al;
                const float lp = v + st_v;
#ifdef DUBSPECIAL_HOST_TEST
                ap_st[st] = dsp_flush_denormalf(lp + v, 1e-18f);
#else
                ap_st[st] = lp + v;
#endif
                u = 2.0f * lp - u;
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

/* Single-pass fused 24 kHz downsample + 4-stage TPT allpass phaser + upsample */
static __attribute__((noinline)) float tpt_phaser_4st_24k_1ch(float *ap_st,
                                                              float *fb_io,
                                                              float *prev_io,
                                                              const float *ap_a,
                                                              float fb_gain,
                                                              const float *in_48k,
                                                              float *out_48k,
                                                              size_t n24) {
    const float a0 = ap_a[0], a1 = ap_a[1], a2 = ap_a[2], a3 = ap_a[3];
    float s0 = ap_st[0], s1 = ap_st[1], s2 = ap_st[2], s3 = ap_st[3];
    float fb = *fb_io;
    float prev = *prev_io;
    float peak = 0.0f;

    for (size_t i = 0u; i < n24; i++) {
        const size_t j = i * 2u;
#ifdef DUBSPECIAL_HOST_TEST
        const float x0 = dsp_isfinitef(in_48k[j]) ? in_48k[j] : 0.0f;
        const float x1 = dsp_isfinitef(in_48k[j + 1u]) ? in_48k[j + 1u] : 0.0f;
        const float x = 0.5f * (x0 + x1);
#else
        const float x = 0.5f * (in_48k[j] + in_48k[j + 1u]);
#endif
        const float ax = fabsf(x);
        if (ax > peak) peak = ax;

        float u = x + fast_softclip_cubic(fb * fb_gain);
        float v, lp;
        v = (u - s0) * a0; lp = v + s0; s0 = lp + v; u = 2.0f * lp - u;
        v = (u - s1) * a1; lp = v + s1; s1 = lp + v; u = 2.0f * lp - u;
        v = (u - s2) * a2; lp = v + s2; s2 = lp + v; u = 2.0f * lp - u;
        v = (u - s3) * a3; lp = v + s3; s3 = lp + v; u = 2.0f * lp - u;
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
    return peak;
}

/* Single-copy 24 kHz internal quadrature stereo TPT allpass phaser core (Flash I-Code, zero libm, zero per-sample vdiv) */
static __attribute__((noinline)) float tpt_phaser_process_core(tpt_fx2_t *fx,
                                                               const float *in_l,
                                                               const float *src_r,
                                                               float *out_l,
                                                               float *dst_r,
                                                               size_t frames) {
    const float sr = fx->sr;
    const float base_hz = fx->cutoff_hz;
    const float sweep_hz = base_hz * 0.72f * fx->lfo_depth;
    const float fb_gain = fx->feedback * 0.82f;
    const uint8_t st_count = fx->stages;
    const float half_st = ((float)st_count - 1.0f) * 0.5f;

    float ap_a_l[8];
    float ap_a_r[8];
    float phase = fx->phase;
    float in_peak = 0.0f;

    size_t offset = 0u;
    while (offset < frames) {
        size_t chunk = frames - offset;
        if (chunk > TPT_PHASER_SUBBLOCK) chunk = TPT_PHASER_SUBBLOCK;

        const bool use_24k = (chunk >= 2u) && ((chunk & 1u) == 0u);
        const size_t n_int = use_24k ? (chunk >> 1) : chunk;
        const float sr_int = use_24k ? (sr * 0.5f) : sr;
        const float inv_sr = 1.0f / sr_int;
        const float pi_inv_sr = DSP_PI_F * inv_sr;
        const float max_fc = 0.42f * sr_int;
        const float phase_inc = fx->lfo_rate_hz * inv_sr;

        /* 90-degree quadrature stereo LFO in turns [0, 1) */
        const float lfo_l = fast_sin_turns(phase);
        float ph_r = phase + 0.25f;
        if (ph_r >= 1.0f) ph_r -= 1.0f;
        const float lfo_r = fast_sin_turns(ph_r);

        phase += phase_inc * (float)n_int;
        if (phase >= 1.0f) phase -= 1.0f;

        const float center_l = dsp_clampf(base_hz + lfo_l * sweep_hz, 80.0f, max_fc);
        const float center_r = dsp_clampf(base_hz + lfo_r * sweep_hz, 80.0f, max_fc);
        for (uint8_t st = 0u; st < st_count; st++) {
            const float spread = 1.0f + ((float)st - half_st) * 0.08f;
            const float fc_l = dsp_clampf(center_l * spread, 60.0f, max_fc);
            const float gl = fast_tan_small(fc_l * pi_inv_sr);
            ap_a_l[st] = gl / (1.0f + gl);

            const float fc_r = dsp_clampf(center_r * spread, 60.0f, max_fc);
            const float gr = fast_tan_small(fc_r * pi_inv_sr);
            ap_a_r[st] = gr / (1.0f + gr);
        }

        if (use_24k && st_count == 4u) {
            const float pl = tpt_phaser_4st_24k_1ch(fx->ap_l, &fx->ap_fb_l, &fx->prev_out_l,
                                                    ap_a_l, fb_gain, in_l + offset, out_l + offset, n_int);
            if (pl > in_peak) in_peak = pl;
            if (dst_r != out_l) {
                const float pr = tpt_phaser_4st_24k_1ch(fx->ap_r, &fx->ap_fb_r, &fx->prev_out_r,
                                                        ap_a_r, fb_gain, src_r + offset, dst_r + offset, n_int);
                if (pr > in_peak) in_peak = pr;
            }
        } else if (use_24k) {
            const float pl = tpt_phaser_downsample_1ch(in_l + offset, s_phs_24k_in, n_int);
            if (pl > in_peak) in_peak = pl;
            tpt_phaser_1ch(fx->ap_l, &fx->ap_fb_l, ap_a_l, st_count,
                           fb_gain, s_phs_24k_in, s_phs_24k_out, n_int);
            tpt_phaser_upsample_1ch(s_phs_24k_out, out_l + offset, &fx->prev_out_l, n_int);

            if (dst_r != out_l) {
                const float pr = tpt_phaser_downsample_1ch(src_r + offset, s_phs_24k_in, n_int);
                if (pr > in_peak) in_peak = pr;
                tpt_phaser_1ch(fx->ap_r, &fx->ap_fb_r, ap_a_r, st_count,
                               fb_gain, s_phs_24k_in, s_phs_24k_out, n_int);
                tpt_phaser_upsample_1ch(s_phs_24k_out, dst_r + offset, &fx->prev_out_r, n_int);
            }
        } else {
            for (size_t k = 0u; k < chunk; k++) {
                const float al = fabsf(in_l[offset + k]);
                if (al > in_peak) in_peak = al;
            }
            tpt_phaser_1ch(fx->ap_l, &fx->ap_fb_l, ap_a_l, st_count,
                           fb_gain, in_l + offset, out_l + offset, chunk);
            if (dst_r != out_l) {
                for (size_t k = 0u; k < chunk; k++) {
                    const float ar = fabsf(src_r[offset + k]);
                    if (ar > in_peak) in_peak = ar;
                }
                tpt_phaser_1ch(fx->ap_r, &fx->ap_fb_r, ap_a_r, st_count,
                               fb_gain, src_r + offset, dst_r + offset, chunk);
            }
        }
        offset += chunk;
    }

    fx->phase = phase;
    return in_peak;
}

static __attribute__((noinline)) void tpt_svf_process_core(tpt_fx2_t *fx,
                                                           const float *in_l,
                                                           const float *src_r,
                                                           float *out_l,
                                                           float *dst_r,
                                                           size_t frames) {
    const float sr = fx->sr;
    const float phase_inc = fx->lfo_rate_hz / sr;
    const float drv_gain = 1.0f + fx->drive * 1.25f;
    const float drv_makeup = (1.0f + fx->drive * 0.35f) / drv_gain;
    const float comp = 0.9f - fx->resonance * 0.22f;
    const float q = 0.75f + powf(fx->resonance, 1.35f) * 9.5f;
    const float k = 1.0f / q;
    const float k2 = (fx->filter_type == TPT_FILTER_BP) ? (k * 1.15f) : fmaxf(k * 1.65f, 0.55f);

    for (size_t i = 0u; i < frames; i++) {
        const float s_l = dsp_isfinitef(in_l[i]) ? in_l[i] : 0.0f;
        const float s_r = dsp_isfinitef(src_r[i]) ? src_r[i] : 0.0f;
        const float lfo_sin = fast_sin_turns(fx->phase);
        fx->phase += phase_inc;
        if (fx->phase >= 1.0f) fx->phase -= 1.0f;

        const float x_l = fast_tanh(s_l * drv_gain) * drv_makeup;
        const float x_r = fast_tanh(s_r * drv_gain) * drv_makeup;
        if ((i & 7u) == 0u) {
            const float mod_hz = fx->cutoff_hz * fast_pow2f(fx->lfo_depth * lfo_sin * 1.4f);
            const float fc = dsp_clampf(mod_hz, 40.0f, 0.42f * sr);
            const float u = DSP_PI_F * fc / sr;
            fx->svf_g = (u < 1.0f) ? fast_tan_small(u) : tanf(u);
        }
        const float g = fx->svf_g;
        const float y_l1 = tpt_svf_step(x_l,  &fx->ic1_l[0], &fx->ic2_l[0], g, k,  fx->filter_type);
        const float y_l2 = tpt_svf_step(y_l1, &fx->ic1_l[1], &fx->ic2_l[1], g, k2, fx->filter_type);
        const float y_r1 = tpt_svf_step(x_r,  &fx->ic1_r[0], &fx->ic2_r[0], g, k,  fx->filter_type);
        const float y_r2 = tpt_svf_step(y_r1, &fx->ic1_r[1], &fx->ic2_r[1], g, k2, fx->filter_type);

        out_l[i] = dsp_flush_denormalf(fast_tanh((y_l2 * comp) * 1.0869565f) * 0.92f, 1e-18f);
        if (dst_r != out_l) {
            dst_r[i] = dsp_flush_denormalf(fast_tanh((y_r2 * comp) * 1.0869565f) * 0.92f, 1e-18f);
        }
    }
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
        const float in_peak = tpt_phaser_process_core(fx, in_l, src_r, out_l, dst_r, frames);
        if (in_peak <= 1e-9f) {
            float state_energy = fabsf(fx->ap_fb_l) + fabsf(fx->ap_fb_r);
            for (uint8_t st = 0u; st < fx->stages; st++) {
                state_energy += fabsf(fx->ap_l[st]) + fabsf(fx->ap_r[st]);
            }
            if (state_energy < 1e-5f) {
                tpt_fx2_reset(fx);
            }
        }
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
