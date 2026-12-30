/*
 * (   (  ( dub+special )  )   ) — R1 Clean-Room Subset Integer FLAC Decoder
 *
 * Supports:
 * - fLaC + STREAMINFO metadata block parsing
 * - CONSTANT, VERBATIM, FIXED (order 0..4), LPC (order 1..12)
 * - INDEPENDENT, LEFT_SIDE, RIGHT_SIDE, MID_SIDE decorrelation (in-place int32_t)
 * - Rice (4-bit) and Rice2 (5-bit) entropy coding via __builtin_clz
 * - Resumable slice-paced decode (<= 256 samples per step)
 * - Zero heap allocation, zero libm, all CRC tables in Flash .rodata
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_R1_CODEC_FLAC_H
#define SP1_MODES_R1_CODEC_FLAC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define R1_FLAC_MAX_CH          2U
#define R1_FLAC_MAX_LPC_ORDER   12U
#define R1_FLAC_PROFILE_A_BS    512U
#define R1_FLAC_PROFILE_B_BS    4608U

typedef enum {
    R1_FLAC_OK = 0,
    R1_FLAC_NEED_MORE_DATA = 1,
    R1_FLAC_YIELD = 2,
    R1_FLAC_EOF = 3,
    R1_FLAC_ERROR = -1
} r1_flac_status_t;

typedef struct {
    bool     valid;
    uint16_t min_blocksize;
    uint16_t max_blocksize;
    uint32_t sample_rate;
    uint8_t  channels;
    uint8_t  bits_per_sample;
    uint32_t total_samples; /* truncated to 32-bit (> 24 hrs @ 48 kHz) */
    uint32_t audio_offset;  /* byte offset right after last metadata block */
} r1_flac_streaminfo_t;

typedef enum {
    R1_FLAC_ST_FRAME_HDR = 0,
    R1_FLAC_ST_SUBFRAME_HDR,
    R1_FLAC_ST_SUBFRAME_WARMUP,
    R1_FLAC_ST_SUBFRAME_RESIDUAL,
    R1_FLAC_ST_SUBFRAME_VERBATIM,
    R1_FLAC_ST_SUBFRAME_RESTORE,
    R1_FLAC_ST_FRAME_FINISH
} r1_flac_phase_t;

typedef struct {
    const uint8_t *buf;
    size_t         len;
    size_t         byte_pos;
    uint32_t       bit_acc;
    uint8_t        bit_cnt; /* valid MSB bits in bit_acc? stored LSB-aligned: valid bits in low bit_cnt */
} r1_flac_br_t;

typedef struct {
    /* Stream configuration */
    uint8_t  channels;
    uint8_t  bits_per_sample;
    uint32_t sample_rate;
    uint16_t max_blocksize;
    uint8_t  max_lpc_order;

    /* Current frame header state */
    r1_flac_phase_t phase;
    uint16_t blocksize;
    uint8_t  ch_assign; /* 0..7 indep, 8=L/S, 9=R/S, 10=M/S */
    uint8_t  cur_ch;
    uint8_t  cur_bps;

    /* Current subframe state */
    uint8_t  sf_type;       /* 0=CONST, 1=VERB, 2=FIXED, 3=LPC */
    uint8_t  sf_order;
    uint8_t  sf_wasted_bits;
    int32_t  sf_const_val;
    int32_t  lpc_qlp_coeffs[R1_FLAC_MAX_LPC_ORDER];
    uint8_t  lpc_precision;
    int8_t   lpc_shift;

    /* Resumable residual state */
    uint8_t  res_method;    /* 0=Rice(4b), 1=Rice2(5b) */
    uint8_t  res_part_order;
    uint16_t res_part_idx;
    uint16_t res_part_rem;
    uint8_t  res_param;
    bool     res_unencoded;
    uint16_t res_sample_idx;

    /* Caller-owned planar int32_t output buffer: out_ch[c][0..max_blocksize-1] */
    int32_t *out_ch[R1_FLAC_MAX_CH];
    size_t   decoded_frames; /* total decoded in current block */
    bool     frame_ready;
    uint16_t frame_frames;

    /* Bitreader */
    r1_flac_br_t br;
} r1_flac_dec_t;

/* Parses fLaC signature + STREAMINFO + skips remaining metadata blocks.
 * If metadata spans past `len`, returns false only on invalid header; sets
 * out->audio_offset when last-metadata-block flag is seen. */
bool r1_flac_parse_streaminfo(const uint8_t *buf, size_t len, r1_flac_streaminfo_t *out);

void r1_flac_dec_init(r1_flac_dec_t *d,
                      const r1_flac_streaminfo_t *si,
                      uint16_t max_blocksize,
                      uint8_t max_lpc_order,
                      int32_t *ch0_buf,
                      int32_t *ch1_buf);

void r1_flac_dec_reset(r1_flac_dec_t *d);

/* Attach/update caller input buffer (must hold enough bytes for current step). */
void r1_flac_dec_set_input(r1_flac_dec_t *d, const uint8_t *buf, size_t len);
size_t r1_flac_dec_bytes_consumed(const r1_flac_dec_t *d);

/* Cooperative slice-paced decode step: decodes at most `max_samples_step` residual
 * samples per call (e.g. 256) and returns R1_FLAC_YIELD until full frame completes,
 * then sets d->frame_ready = true, d->frame_frames = blocksize, and returns R1_FLAC_OK. */
r1_flac_status_t r1_flac_decode_step(r1_flac_dec_t *d, uint16_t max_samples_step);

/* Convenience synchronous single-frame decode (calls r1_flac_decode_step in a loop). */
r1_flac_status_t r1_flac_decode_frame_sync(r1_flac_dec_t *d);

uint8_t r1_flac_crc8(const uint8_t *data, size_t len);
uint16_t r1_flac_crc16(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_R1_CODEC_FLAC_H */
