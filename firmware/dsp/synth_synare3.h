/*
 * (   (  ( dub+special )  )   ) — Engine B: Star Instruments Synare 3 Analog Percussion
 *
 * Clean-room C11 Synare 3 style percussion synthesizer:
 *  - Dual-voice 0.5 ms phase-locked crossfade re-trigger
 *  - 4 SYNARE_MODES (DRUM, LASER w/ SLO LFO, CYM, SUB)
 *  - 2x oversampled PolyBLEP VCO1 + VCO2 + LCG white noise + stick click
 *  - 2x oversampled ZDF 4-pole fast_tanh transistor ladder (resK <= 4.15)
 *  - 0.9 ms attack, RC decay, 0.90x hold sustain, 4.5% sub-80 Hz VCA CV thump
 *  - 15.5 kHz LPF, 18 Hz DC blocker, 2.8 kHz Butterworth reverb-send LPF
 *  - 2-finger / rocker wobble LFO (set_wobble) + exact 0.0f auto-sleep
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_SYNTH_SYNARE3_H
#define SP1_DSP_SYNTH_SYNARE3_H

#include "dsp_common.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SYNARE_MODE_DRUM  = 1,
    SYNARE_MODE_LASER = 2,
    SYNARE_MODE_CYM   = 3,
    SYNARE_MODE_SUB   = 4,
    SYNARE_MODE_COUNT = 4
} synare_mode_id_t;

typedef struct {
    const char *name;
    uint8_t mode_id;
    uint8_t wave_idx; /* 0=TRI, 1=SAW, 2=SQR, 3=SIN */
    float sweep_oct;
    float noise_boost;
    float base_scale;
    float osc2_ratio;
    float osc2_mix;
} synare_mode_spec_t;

extern const synare_mode_spec_t SYNARE_MODES[SYNARE_MODE_COUNT];

typedef struct {
    bool active;
    bool releasing;
    bool hold;
    bool cym_mode;
    bool atk_done;

    uint8_t wave_idx;
    float phase;
    float phase2;
    float osc2_ratio;
    float osc2_mix;
    float click_env;

    float lfo_phase;
    float lfo_rate;
    float lfo_depth;

    float start_hz;
    float base_hz;
    float pitch_env;
    float pitch_dec_coeff;

    float noise_env;
    float noise_dec_coeff;
    float noise_gain;

    float peak_cut;
    float base_cut;
    float cut_env;
    float cut_dec_coeff;
    float res_k;

    float vca_env;
    float vca_peak;
    float atk_inc;
    float vca_dec_coeff;

    float thump_env;
    float thump_lp;
    float fade_out_gain;
    float fade_out_step;

    /* ZDF 4-pole transistor ladder states + cached coefficients */
    float s0, s1, s2, s3;
    float last_tan_hz;
    float cut_g, cut_g2, cut_g3, cut_g4;
    float cut_inv_den;
} synare_voice_t;

typedef struct {
    float sr;
    float sr_int;
    float inv_sr;
    float thump_dec;
    float thump_lp_alpha;
    float click_dec;
    float dc_alpha;
    float lp_alpha;
    float hold_alpha;
    float auto_fade_step;
    synare_voice_t voices[2];
    uint8_t cur_voice_idx;
    uint8_t up_phase;
    uint32_t seed;

    float wobble_depth;
    float wobble_rate;
    float wobble_phase;

    float dc_prev_in;
    float dc_prev_out;
    float lp_state;
    float up_prev;
    biquad_t rev_send_lpf;
    bool asleep;
} synth_synare3_t;

void synth_synare3_init(synth_synare3_t *s, float sample_rate);
void synth_synare3_reset(synth_synare3_t *s);

void synth_synare3_strike_norm(synth_synare3_t *s,
                               uint8_t mode_id,
                               float tune_norm,
                               float sweep_norm,
                               float decay_norm,
                               float noise_norm,
                               float filter_norm,
                               float res_norm,
                               float velocity,
                               bool hold);

void synth_synare3_modulate_norm(synth_synare3_t *s,
                                 uint8_t mode_id,
                                 float tune_norm,
                                 float filter_norm,
                                 float res_norm);

void synth_synare3_promote_hold(synth_synare3_t *s);
void synth_synare3_release_hold(synth_synare3_t *s);
void synth_synare3_set_wobble(synth_synare3_t *s, float depth, float rate_hz);
bool synth_synare3_is_asleep(const synth_synare3_t *s);

/* Returns dry mono sample; if rev_out != NULL, writes 2.8 kHz LPF-filtered reverb send */
float synth_synare3_process_sample(synth_synare3_t *s, float *rev_out);
void synth_synare3_process_block(synth_synare3_t *s, float *dry_out, float *rev_out, size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_SYNTH_SYNARE3_H */
