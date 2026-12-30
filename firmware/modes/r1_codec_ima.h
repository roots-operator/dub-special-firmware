/*
 * (   (  ( dub+special )  )   ) — R1 IMA-ADPCM & SP1F 8-ch Block Decoder
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_R1_CODEC_IMA_H
#define SP1_MODES_R1_CODEC_IMA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define R1_SP1F_BLOCK_BYTES  512U
#define R1_SP1F_BLOCK_FRAMES 128U
#define R1_SP1F_CH_BYTES     64U
#define R1_SP1F_CHANNELS     8U

typedef struct {
    int32_t pred;
    uint8_t step_idx;
} r1_ima_state_t;

static inline void r1_ima_state_reset(r1_ima_state_t *st) {
    st->pred = 0;
    st->step_idx = 0U;
}

/* Decode 1 IMA-ADPCM nibble safely (zero UB shifts, saturates to [-32768..32767]). */
int16_t r1_ima_decode_nibble(r1_ima_state_t *st, uint8_t nibble);

/* Decode a raw byte stream of mono IMA-ADPCM (low nibble first) into int16 PCM. */
void r1_ima_decode_bytes_i16(r1_ima_state_t *st,
                             const uint8_t *in_bytes,
                             size_t num_bytes,
                             int16_t *out_i16);

/* Decode a standard RIFF WAVE_FORMAT_DVI_ADPCM (0x0011) block (1 or 2 ch).
 * Returns decoded frames per channel. */
size_t r1_ima_decode_wav_block_i16(const uint8_t *blk,
                                   size_t blk_align,
                                   uint16_t channels,
                                   int16_t *out_lr_i16,
                                   size_t max_frames);

/* Decode a single 512-B SP1F 8-channel block (8 x 64 B continuous slices, low nibble first)
 * into 4 stereo float stems summed at unity (Mode 1) or per-stem gain/echo mix (Mode 2).
 * Also updates env_out[4] (0..255 stem peaks computed in registers). */
void r1_ima_decode_sp1f_block_unity(const uint8_t blk512[R1_SP1F_BLOCK_BYTES],
                                    r1_ima_state_t state[R1_SP1F_CHANNELS],
                                    uint16_t start_frame,
                                    uint16_t count,
                                    float *out_l,
                                    float *out_r,
                                    uint8_t env_out[4]);

/* Fast streaming decode of one SP1F 512-B block into 8x128 int16 planar scratch
 * while updating continuous pred/idx state and per-stem peak envelopes. */
void r1_ima_decode_sp1f_block_planar(const uint8_t blk512[R1_SP1F_BLOCK_BYTES],
                                     r1_ima_state_t state[R1_SP1F_CHANNELS],
                                     int16_t pcm_out[R1_SP1F_CHANNELS][R1_SP1F_BLOCK_FRAMES],
                                     uint8_t env_out[4]);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_R1_CODEC_IMA_H */
