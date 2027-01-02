/*
 * (   (  ( dub+special )  )   ) — Lightweight TPT SVF & All-Pass Phaser Utility
 *
 * Clean-room C11 Cytomic TPT SVF & all-pass phaser engine (Modes 0 & 2, zero delay buffer):
 *  - Mode 0: Cytomic TPT/ZDF Dual SVF Dub Filter (LPF/BPF/HPF + soft drive + LFO)
 *  - Mode 2: 4/6/8-Stage 1-sample TPT All-Pass Analog Quadrature Stereo Phaser
 *    (zero-libm sub-block fast_sin_turns + fast_tan_small, Flash I-Code resident)
 *  - <= 256 B SRAM, exact 0.0f idle auto-sleep
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_TPT_FX2_H
#define SP1_DSP_TPT_FX2_H

#include "dsp_common.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TPT_FX2_MODE_SVF    = 0,
    TPT_FX2_MODE_PHASER = 2
} tpt_fx2_mode_t;

typedef enum {
    TPT_FILTER_LP = 0,
    TPT_FILTER_BP = 1,
    TPT_FILTER_HP = 2
} tpt_filter_type_t;

typedef struct {
    float sr;
    bool active;
    bool asleep;
    uint8_t mode;        /* 0=SVF, 2=PHASER */
    uint8_t filter_type; /* 0=LP, 1=BP, 2=HP */
    uint8_t stages;      /* 4, 6, or 8 */
    float cutoff_hz;
    float resonance;
    float drive;
    float lfo_rate_hz;
    float lfo_depth;
    float feedback;

    float phase;         /* LFO phase in turns [0.0f, 1.0f) */
    float svf_g;
    float ic1_l[2], ic2_l[2];
    float ic1_r[2], ic2_r[2];

    float ap_l[8], ap_r[8], ap_a[8];
    float ap_fb_l, ap_fb_r;
    float prev_out_l, prev_out_r;
} tpt_fx2_t;

void tpt_fx2_init(tpt_fx2_t *fx, float sample_rate);
void tpt_fx2_reset(tpt_fx2_t *fx);
bool tpt_fx2_is_asleep(const tpt_fx2_t *fx);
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
                        uint8_t stages);

void tpt_fx2_process_block(tpt_fx2_t *fx,
                           const float *in_l,
                           const float *in_r,
                           float *out_l,
                           float *out_r,
                           size_t frames);

/* In-place dry/wet blend + master limiter fused into the 24->48 kHz upsample
 * for 4/6-stage Phasers (eliminates redundant mode*_mix_phaser_limit passes). */
void tpt_fx2_process_blend_limit(tpt_fx2_t *fx,
                                 float *io_l,
                                 float *io_r,
                                 float *cur_pwet_io,
                                 float target_pwet,
                                 size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_TPT_FX2_H */
