/*
 * (   (  ( dub+special )  )   ) — R1 WAV PCM Decoder (16/24-bit, 1..8 ch)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_R1_CODEC_WAV_H
#define SP1_MODES_R1_CODEC_WAV_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    R1_CODEC_STOCK = 0,
    R1_CODEC_WAV   = 1,
    R1_CODEC_IMA   = 2,
    R1_CODEC_QOA   = 3,
    R1_CODEC_FLAC  = 4,
    R1_CODEC_SP1F  = 5,
    R1_CODEC_MP3   = 6
} r1_codec_id_t;

typedef struct {
    bool     valid;
    uint16_t format_tag;      /* 1 = PCM, 0x0011 = IMA-ADPCM */
    uint16_t channels;        /* 1, 2, 4, 6, 8 */
    uint16_t bits_per_sample; /* 16, 24 (or 4 for IMA-ADPCM) */
    uint16_t block_align;
    uint16_t samples_per_block; /* For IMA-ADPCM */
    uint32_t sample_rate;
    uint32_t data_offset;
    uint32_t data_bytes;
    uint32_t total_frames;
} r1_wav_info_t;

bool r1_wav_parse_header(const uint8_t *buf, size_t len, r1_wav_info_t *out);

/* Decode interleaved PCM16/PCM24 stereo or mono into float [-1, +1] (unity 0 dB).
 * If channels == 1, L and R receive the identical sample.
 * If channels >= 4, sums pairs cleanly in integer domain to avoid clipping. */
size_t r1_wav_unpack_stereo_f32(const uint8_t *src,
                                size_t avail_bytes,
                                uint16_t channels,
                                uint16_t bits_per_sample,
                                float *out_l,
                                float *out_r,
                                size_t max_frames,
                                size_t *out_bytes_used);

/* Decode a single 1-ch or 2-ch PCM16/PCM24 frame batch into float L/R. */
size_t r1_wav_unpack_stream_f32(const uint8_t *src,
                                size_t avail_bytes,
                                uint16_t channels,
                                uint16_t bits_per_sample,
                                float *out_l,
                                float *out_r,
                                size_t max_frames,
                                size_t *out_bytes_used);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_R1_CODEC_WAV_H */
