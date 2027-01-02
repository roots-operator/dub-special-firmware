/*
 * (   (  ( dub+special )  )   ) — Varispeed Space Echo (Benidub / RE-201)
 *
 * Clean-room C11 varispeed tape/digital dub echo engine:
 *  - Core loop @ 24 kHz (2:1 decimate/interpolate with ~10.5 kHz 2-pole Butterworth AA LPFs)
 *  - Q2.14 fixed-point ring buffer (int16_t, scale 16384.0f, ±2.0 full scale = ±32767)
 *    2 x 16,384 x int16_t (64 KB stereo ping-pong, 0.682s max) or 32,768 mono (1.365s max)
 *  - 4-point Cubic-Hermite fractional interpolation (hermite4)
 *  - 2nd-order critically damped head carriage (w0 = 2*pi*8 Hz) + quantized 14 ms slew
 *  - TAPE 2 0.6667x gallop head + 140 Hz HPF + 95 Hz head-bump SVF + 4-stage APF dispersion
 *  - ADAA1 asymmetric magnetic bias tape saturation + 20 Hz DC blocker + DIGI 1.18 soft knee
 *  - Dynamic HF oxide self-erasure LPF + dual-time-constant opto runaway compander
 *  - 220 ms ERASE dump + exact 0.0f delay-aware auto-sleep
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_DELAY_VARISPEED_H
#define SP1_DSP_DELAY_VARISPEED_H

#include "dsp_common.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef DELAY_VARISPEED_STEREO
#define DELAY_VARISPEED_STEREO 1
#endif

#if DELAY_VARISPEED_STEREO
#define DELAY_VARISPEED_BUF_SIZE 16384u
#else
#define DELAY_VARISPEED_BUF_SIZE 32768u
#endif
#define DELAY_VARISPEED_BUF_MASK (DELAY_VARISPEED_BUF_SIZE - 1u)

#define DELAY_Q214_SCALE     16384.0f
#define DELAY_Q214_INV_SCALE (1.0f / 16384.0f)

typedef enum {
    ECHO_MODE_TAPE1 = 1,
    ECHO_MODE_TAPE2 = 2,
    ECHO_MODE_DIGI  = 3
} echo_mode_t;

typedef struct {
    float hp_i, hp_o;
    float hb1, hb2;
    float lp;
    float ap0, ap1;
    float dc_i, dc_o;
} delay_tape_ch_t;

typedef struct {
    float sr48;
    float sr24;

    /* Parameters */
    float delay_sec_l;
    float delay_sec_r;
    float tap2_gain;
    float feedback;
    bool ping_pong;
    uint8_t mode;      /* 1=TAPE1, 2=TAPE2, 3=DIGI */
    bool quantized;
    float mod_rate_hz;
    float mod_depth_sec;
    float fb_hpf_hz;
    float fb_lpf_hz;
    bool erasing_param;
    bool auto_damper;

    /* 64 KB Q2.14 ring buffer @ 24 kHz */
    int16_t buf_l[DELAY_VARISPEED_BUF_SIZE];
#if DELAY_VARISPEED_STEREO
    int16_t buf_r[DELAY_VARISPEED_BUF_SIZE];
#endif
    uint32_t w_idx;
    uint32_t valid_samples;

    /* 48 <-> 24 kHz anti-aliasing & 2:1 rate conversion state */
    biquad_t aa_in_l;
    biquad_t aa_in_r;
    biquad_t aa_out_l;
    biquad_t aa_out_r;
    uint8_t phase_48k;
    float ds_prev0_l;
    float ds_prev1_l;
    float ds_prev0_r;
    float ds_prev1_r;
    float prev2_y24_l;
    float prev2_y24_r;
    float prev_y24_l;
    float prev_y24_r;
    float cur_y24_l;
    float cur_y24_r;

    /* Head carriage slewing (in 24 kHz samples) */
    float cur_delay_l;
    float cur_delay_r;
    float vel_delay_l;
    float vel_delay_r;

    /* Per-sample smoothed parameters */
    float cur_fb;
    float cur_tap2;
    float cur_ping_pong;
    float cur_in_gate;
    float cur_drive_k;
    float cur_hp_alpha;
    float cur_lp_alpha;

    /* Loop voicing, DC blocker, head-bump SVF, oxide LPF, 2-stage APF */
    delay_tape_ch_t ch_l;
    delay_tape_ch_t ch_r;
    float ox_lp_state_l, ox_lp_state_r;
    float hb_g, hb_k, hb_a1, hb_a2;
    float ap_coeffs[2];

    float lfo_phase;

    /* Energy & opto compander */
    float loop_energy_ema;
    float opto_env;
    float hf_erase_env;
    float block_energy_acc;
    float hf_energy_acc;
    uint32_t env_sample_acc;
    float ox_lp_alpha;

    /* 220 ms ERASE dump */
    uint32_t erase_samples_left;
    float erase_out_gain;
    bool erase_buf_cleared;

    /* Delay-aware exact-zero auto-sleep */
    bool asleep;
    uint32_t idle_samples_24k;
} delay_varispeed_t;

void delay_varispeed_init(delay_varispeed_t *d, float sample_rate_48k);
void delay_varispeed_reset(delay_varispeed_t *d);

void delay_varispeed_set_params(delay_varispeed_t *d,
                                float delay_sec_l,
                                float delay_sec_r,
                                float feedback,
                                uint8_t mode,
                                bool ping_pong,
                                bool quantized,
                                float fb_hpf_hz,
                                float fb_lpf_hz,
                                float mod_rate_hz,
                                float mod_depth_sec,
                                bool auto_damper);

void delay_varispeed_set_tap2_gain(delay_varispeed_t *d, float tap2_gain);
void delay_varispeed_trigger_erase(delay_varispeed_t *d);
void delay_varispeed_set_erasing(delay_varispeed_t *d, bool erasing);
bool delay_varispeed_is_asleep(const delay_varispeed_t *d);
bool delay_varispeed_is_erasing(const delay_varispeed_t *d);

/* Process stereo 48 kHz frames (in_r/out_r may alias in_l/out_l for mono) */
void delay_varispeed_process_block(delay_varispeed_t *d,
                                   const float *in_l,
                                   const float *in_r,
                                   float *out_l,
                                   float *out_r,
                                   size_t frames);

/* Direct Q2.14 helpers exposed for diagnostics/tests */
static inline int16_t delay_q214_encode(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) return 0;
    const float scaled = x * DELAY_Q214_SCALE;
    if (scaled >= 32767.0f) return 32767;
    if (scaled <= -32767.0f) return -32767;
    return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
#else
    const float scaled = x * DELAY_Q214_SCALE;
    return (int16_t)dsp_ssat16((int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f)));
#endif
}

static inline float delay_q214_decode(int16_t s) {
    return (float)s * DELAY_Q214_INV_SCALE;
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_DELAY_VARISPEED_H */
