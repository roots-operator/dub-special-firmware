/*
 * (   (  ( dub+special )  )   ) — R1 QOA (Quite OK Audio) Decoder & Voice Prompt Player
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_R1_CODEC_QOA_H
#define SP1_MODES_R1_CODEC_QOA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define R1_QOA_MAX_CHANNELS  8U
#define R1_QOA_SLICE_LEN     20U
#define R1_QOA_LMS_LEN       4U
#define R1_QOA_HDR_BYTES     8U

typedef struct {
    int32_t history[R1_QOA_LMS_LEN];
    int32_t weights[R1_QOA_LMS_LEN];
} r1_qoa_lms_t;

typedef struct {
    uint8_t  channels;
    uint32_t sample_rate;
    uint16_t frame_samples;
    uint16_t frame_size;
} r1_qoa_frame_hdr_t;

typedef struct {
    bool     valid;
    uint32_t total_samples; /* per channel */
} r1_qoa_file_hdr_t;

bool r1_qoa_parse_header(const uint8_t hdr8[R1_QOA_HDR_BYTES], r1_qoa_file_hdr_t *out);
bool r1_qoa_parse_frame_hdr(const uint8_t hdr8[R1_QOA_HDR_BYTES], r1_qoa_frame_hdr_t *out);
void r1_qoa_read_lms_state(const uint8_t in16[16], r1_qoa_lms_t *lms);

/* Decode one 8-byte QOA slice (up to 20 samples) for a single channel. */
void r1_qoa_decode_slice(r1_qoa_lms_t *lms,
                         const uint8_t slice8[8],
                         size_t num_samples,
                         int16_t *out_i16);

/* Decode num_slices full 20-sample slices for a single channel spaced by stride_bytes. */
void r1_qoa_decode_slices_ch(r1_qoa_lms_t *lms,
                             const uint8_t *slices_base,
                             size_t stride_bytes,
                             size_t num_slices,
                             int16_t *out_i16);

/* Standalone Flash-ROM voice prompt player ("No stem tracks.", 24 kHz mono QOA -> 48 kHz).
 * Zero dynamic allocation; compact state fits inside mode1_stem_deck_t. */
typedef struct {
    bool          active;
    const uint8_t *data;
    uint32_t      data_len;
    uint32_t      pos;
    uint32_t      total_samples;
    uint32_t      decoded_samples;
    uint16_t      frame_rem;
    uint8_t       slice_pos;
    uint8_t       slice_len;
    uint8_t       up_phase;
    int16_t       prev_s;
    int16_t       cur_s;
    int16_t       slice_buf[R1_QOA_SLICE_LEN];
    r1_qoa_lms_t  lms;
} r1_qoa_rom_player_t;

void r1_qoa_rom_init(r1_qoa_rom_player_t *p);
void r1_qoa_rom_trigger_no_stems(r1_qoa_rom_player_t *p);
bool r1_qoa_rom_is_active(const r1_qoa_rom_player_t *p);
void r1_qoa_rom_stop(r1_qoa_rom_player_t *p);
/* Renders dry mono cue upsampled 2x (24 kHz -> 48 kHz) and adds into out_l/out_r. */
void r1_qoa_rom_render_add_48k(r1_qoa_rom_player_t *p,
                               float gain,
                               float *out_l,
                               float *out_r,
                               size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_R1_CODEC_QOA_H */
