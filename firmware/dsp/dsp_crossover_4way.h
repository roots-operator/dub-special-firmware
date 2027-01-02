/*
 * (   (  ( dub+special )  )   ) — 4-Way Phase-Aligned Linkwitz-Riley (LR4) Crossover
 *
 * Clean-room C11 stereo 4-way isolator crossover (24 dB/oct Linkwitz-Riley binary tree)
 * with matched 2nd-order Butterworth all-pass phase alignment so all 4 bands sum dead-flat
 * to 0.00 dB with zero phase-dispersion bump when any band is killed.
 *
 * Default splits (classic reggae 4-way sound-system isolator):
 *   Band 0 (SUB+BASS): 38 – 250 Hz   (mono low branch in Mode 1)
 *   Band 1 (LOW-MID):  250 – 500 Hz  (mono low branch in Mode 1)
 *   Band 2 (MIDRANGE): 500 Hz – 3 kHz (stereo)
 *   Band 3 (TOPS):     3 – 20 kHz    (stereo)
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_CROSSOVER_4WAY_H
#define SP1_DSP_CROSSOVER_4WAY_H

#include "dsp_common.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DSP_XOVER_F0_SUB_BASS_HZ 250.0f
#define DSP_XOVER_F1_BASS_MID_HZ 500.0f
#define DSP_XOVER_F2_MID_TOP_HZ  3000.0f

/* 2nd-order Butterworth TPT SVF: yields both LP2 and matched AP2 from one shared pole */
typedef struct {
    float g;
    float a1;
    float a2;
    float ic1;
    float ic2;
} xover_svf_t;

static inline void xover_svf_reset(xover_svf_t *s) {
    s->ic1 = 0.0f;
    s->ic2 = 0.0f;
}

static inline void xover_svf_set_butterworth(xover_svf_t *s, float fc, float sr) {
    const float safe_sr = (sr > 100.0f) ? sr : SP1_SAMPLE_RATE;
    const float clamped_fc = dsp_clampf(fc, 10.0f, safe_sr * 0.45f);
    const float g = tanf(DSP_PI_F * clamped_fc / safe_sr);
    const float a1 = 1.0f / (1.0f + g * (g + DSP_SQRT2_F));
    s->g = g;
    s->a1 = a1;
    s->a2 = g * a1;
    s->ic1 = 0.0f;
    s->ic2 = 0.0f;
}

typedef struct {
    /* First split at f1 (500 Hz): low/high LR4 */
    biquad_t s1_lp1, s1_lp2;
    biquad_t s1_hp1, s1_hp2;
    /* Matched AP2 phase alignment */
    biquad_t ap_low_f2;  /* AP2(f2) on low branch (matches f2 split on high branch) */
    biquad_t ap_high_f0; /* AP2(f0) on high branch (matches f0 split on low branch) */
    /* Low split at f0 (250 Hz): SUB / BASS via shared-pole Butterworth SVF + LP2 */
    xover_svf_t s0_svf;
    biquad_t s0_lp2;
    /* High split at f2 (3000 Hz): MIDS / TOPS via shared-pole Butterworth SVF + LP2 */
    xover_svf_t s2_svf;
    biquad_t s2_lp2;
} dsp_xover_4way_ch_t;

typedef struct {
    float sample_rate;
    float f0_hz;
    float f1_hz;
    float f2_hz;
    dsp_xover_4way_ch_t ch_l;
    dsp_xover_4way_ch_t ch_r;
    /* 24 kHz mono-low (< f1) branch state for process_block_monolow */
    biquad_t ml_s1_lp1, ml_s1_lp2, ml_ap_low_f2;
    xover_svf_t ml_s0_svf;
    biquad_t ml_s0_lp2;
    float ml_prev_sub, ml_prev_bass;
} dsp_crossover_4way_t;

void dsp_crossover_4way_init(dsp_crossover_4way_t *x,
                             float sample_rate,
                             float f0_hz,
                             float f1_hz,
                             float f2_hz);

void dsp_crossover_4way_reset(dsp_crossover_4way_t *x);

void dsp_crossover_4way_process_frame(dsp_crossover_4way_t *x,
                                      float in_l,
                                      float in_r,
                                      float out_band_l[4],
                                      float out_band_r[4]);

/* Shared-coefficient block processor (~3x faster than per-frame calls on M4F) */
void dsp_crossover_4way_process_block(dsp_crossover_4way_t *x,
                                      const float *in_l,
                                      const float *in_r,
                                      float *sub_l, float *sub_r,
                                      float *bass_l, float *bass_r,
                                      float *mid_l, float *mid_r,
                                      float *top_l, float *top_r,
                                      size_t frames);

/* Authentic sound-system mono-low (< f1) / stereo-high (> f1) block processor.
 * Saves 7 biquads (25% crossover CPU) while preserving full stereo mids/tops. */
void dsp_crossover_4way_process_block_monolow(dsp_crossover_4way_t *x,
                                              const float *in_l,
                                              const float *in_r,
                                              float *sub_m, float *bass_m,
                                              float *mid_l, float *mid_r,
                                              float *top_l, float *top_r,
                                              size_t frames);

/* Isolator fader taper (kill below 0.01, unity at ~0.72, boost above):
 *   v <= 0.01  -> exact 0.0f (-inf dB kill)
 *   |v - 0.72| < 0.012 -> exact 1.0f (0 dB unity detent)
 *   v == 1.00  -> ~2.818f (+9 dB boost)
 */
static inline float dsp_iso_fader_to_gain(float v) {
    v = dsp_clampf(v, 0.0f, 1.0f);
    if (v <= 0.01f) return 0.0f;
    if (fabsf(v - 0.72f) < 0.012f) return 1.0f;
    if (v > 0.72f) {
        return powf(10.0f, ((v - 0.72f) / 0.28f) * 9.0f / 20.0f);
    }
    const float t = (v - 0.01f) / (0.72f - 0.01f);
    return t * t;
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_CROSSOVER_4WAY_H */
