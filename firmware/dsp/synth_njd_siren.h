/*
 * (   (  ( dub+special )  )   ) — Engine A: NJD SE-1 Dub Siren
 *
 * Clean-room C11 port of dubstudio_r4 dub-siren-processor.js & fx-dub-siren/manifest.js:
 *  - 2x oversampled PolyBLEP asymmetric transistor VCO (SQR / SAW / TRI)
 *  - 2-pole Butterworth decimation LPF (fc = 0.42 * sr @ 2x)
 *  - 4 RC-shaped LFO modes (UP / DN / PLS / WOB)
 *  - Avalanche transistor transition grit + 9V battery sag
 *  - 10 ms RC coupling HPF + 6 ms / 24 ms VCA gate + 2.1 kHz Butterworth reverb-send LPF
 *  - Exact 0.0f auto-sleep when idle
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_DSP_SYNTH_NJD_SIREN_H
#define SP1_DSP_SYNTH_NJD_SIREN_H

#include "dsp_common.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIREN_MODE_UP  = 1,
    SIREN_MODE_DN  = 2,
    SIREN_MODE_PLS = 3,
    SIREN_MODE_WOB = 4
} siren_mode_t;

typedef enum {
    SIREN_WAVE_SQR = 0,
    SIREN_WAVE_SAW = 1,
    SIREN_WAVE_TRI = 2
} siren_wave_t;

typedef enum {
    SIREN_PRESET_CLASSIC = 0,
    SIREN_PRESET_LASER   = 1,
    SIREN_PRESET_SHAKA   = 2,
    SIREN_PRESET_SQUEAL  = 3,
    SIREN_PRESET_COUNT   = 4
} siren_preset_id_t;

typedef struct {
    const char *name;
    uint8_t mode;   /* 1..4 */
    uint8_t wave;   /* 0..2 */
    float pitch;    /* 0..1 */
    float rate;     /* 0..1 */
    float depth;    /* 0..1 */
    float tone;     /* 0..1 */
    float grit;     /* 0..1 */
    float battery;  /* 0.25..1.0 */
} siren_preset_t;

extern const siren_preset_t SIREN_PRESETS[SIREN_PRESET_COUNT];

typedef struct {
    float sr;
    float sr_int;
    /* Parameters */
    float pitch_hz;
    float rate_hz;
    float depth_hz;
    float tone_hz;
    float grit;
    float battery;
    uint8_t mode;
    uint8_t wave;
    bool gate;
    bool key_lock;
    uint8_t up_phase;

    /* DSP states */
    float vco_phase;
    int8_t last_sign;
    float avalanche_env;
    float lfo_phase;
    float lfo_rc_state;
    float vca_env;
    float auto_fade_gain;
    float auto_fade_step;
    float tone_lp_state;
    float rc_prev_in;
    float rc_prev_out;
    float up_prev;
    uint32_t seed;
    biquad_t rev_send_lpf;
    bool asleep;
} synth_njd_siren_t;

void synth_njd_siren_init(synth_njd_siren_t *s, float sample_rate);
void synth_njd_siren_reset(synth_njd_siren_t *s);
void synth_njd_siren_load_preset(synth_njd_siren_t *s, uint8_t preset_idx);
void synth_njd_siren_set_norm(synth_njd_siren_t *s,
                              uint8_t mode,
                              uint8_t wave,
                              float pitch_norm,
                              float rate_norm,
                              float depth_norm,
                              float tone_norm,
                              float grit_norm,
                              float battery,
                              bool key_lock);
void synth_njd_siren_set_params(synth_njd_siren_t *s,
                                uint8_t mode,
                                uint8_t wave,
                                float pitch_hz,
                                float rate_hz,
                                float depth_hz,
                                float tone_hz,
                                float grit,
                                float battery,
                                bool key_lock);
void synth_njd_siren_set_gate(synth_njd_siren_t *s, bool gate_on);
bool synth_njd_siren_is_asleep(const synth_njd_siren_t *s);

/* Returns dry mono sample; if rev_out != NULL, writes 2.1 kHz LPF-filtered reverb send */
float synth_njd_siren_process_sample(synth_njd_siren_t *s, float *rev_out);
void synth_njd_siren_process_block(synth_njd_siren_t *s, float *dry_out, float *rev_out, size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_SYNTH_NJD_SIREN_H */
