/*
 * (   (  ( dub+special )  )   ) — Mode 2 4-Voice Flash Sample & Lickshot Bank
 *
 * Clean-room C11 dub sample pad & lickshot bank:
 *  - 4-voice polyphonic Flash-PCM player (24 kHz mono int16_t -> 48 kHz linear interp)
 *  - Pitch scaling (F1)
 *  - Per-voice gate/decay envelope (Page 3 F2)
 *  - Soft-clip fast_tanh drive (Page 4 F2)
 *  - 5 ms clickless choke fade + 2 ms anti-click attack ramp
 *  - Dedicated 2.8 kHz Butterworth LPF on reverb send
 *  - Exact 0.0f output at rest
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_PAD_LICKSHOT_BANK_H
#define SP1_DSP_PAD_LICKSHOT_BANK_H

#include "dsp_common.h"
#include "pad_rom_data.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PAD_BANK_MAX_VOICES 4u

typedef enum {
    PAD_ID_MELODICA = 0,
    PAD_ID_BRASS    = 1,
    PAD_ID_AIRHORN  = 2,
    PAD_ID_DROP     = 3,
    PAD_ID_LASER    = 4,
    PAD_ID_CHIME    = 5,
    PAD_ID_RIMSHOT  = 6,
    PAD_ID_SUB_HIT  = 7
} sp1_pad_id_t;

typedef struct {
    bool active;
    bool choking;
    uint8_t pad_idx;
    uint8_t ima_step_idx;
    uint32_t rom_byte_offset;
    uint32_t rom_length;
    uint32_t dec_idx;
    int32_t ima_pred;
    int16_t hist[4];
    float pos;
    float step;
    float velocity;

    float atk_gain;
    float atk_step;

    float decay_env;
    float decay_coeff;
    uint32_t age_samples;
    uint32_t hold_samples;

    float drive_norm;
    float drv_gain;
    float drv_makeup;
    float choke_gain;
    float choke_step;

    float echo_weight;
    float rev_weight;
} pad_voice_t;

typedef struct {
    float sr;
    float sr_int;
    pad_voice_t voices[PAD_BANK_MAX_VOICES];
    uint32_t trigger_seq;
    bool choke_mode;
    uint8_t up_phase;
    float master_level;
    float echo_send_level;
    float rev_send_level;
    float pad_decay_norm;  /* Page 3 F2 (0..1, 1 = full natural tail) */
    float pad_drive_norm;  /* Page 4 F2 (0..1, 0 = clean, 1 = heavy soft-clip) */
    float up_prev_dry;
    float up_prev_echo;
    float up_prev_rev;
    biquad_t rev_send_lpf;
    bool asleep;
} pad_lickshot_bank_t;

void pad_lickshot_bank_init(pad_lickshot_bank_t *b, float sample_rate_48k);
void pad_lickshot_bank_reset(pad_lickshot_bank_t *b);
void pad_lickshot_bank_set_params(pad_lickshot_bank_t *b,
                                  float master_level,
                                  float echo_send_level,
                                  float rev_send_level,
                                  float decay_norm,
                                  float drive_norm,
                                  bool choke_mode);

/* Trigger pad 0..7 with pitch_ratio (e.g. 0.5..1.5), decay_norm (0..1), drive_norm (0..1) */
bool pad_lickshot_bank_trigger(pad_lickshot_bank_t *b,
                               uint8_t pad_idx,
                               float pitch_ratio,
                               float decay_norm,
                               float drive_norm,
                               float velocity);

/* Convenience trigger using bank's pad_decay_norm and pad_drive_norm */
bool pad_lickshot_bank_trigger_simple(pad_lickshot_bank_t *b,
                                      uint8_t pad_idx,
                                      float pitch_ratio,
                                      float velocity);

void pad_lickshot_bank_choke_all(pad_lickshot_bank_t *b);
uint8_t pad_lickshot_bank_active_count(const pad_lickshot_bank_t *b);
bool pad_lickshot_bank_is_asleep(const pad_lickshot_bank_t *b);

void pad_lickshot_bank_process_block(pad_lickshot_bank_t *b,
                                     float *dry_out,
                                     float *echo_out,
                                     float *rev_out,
                                     size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_PAD_LICKSHOT_BANK_H */
