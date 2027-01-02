/*
 * (   (  ( dub+special )  )   ) — Mode 1 Native Stereo MP3 Decoder & Resampler
 *
 * Wraps vendored CC0 `minimp3` (MPEG-1/2/2.5 Layer III) with:
 *   - Zero heap & zero stack scratch (decoder + scratch live inside emmc_deck_arena_t.mp3)
 *   - Lightweight ID3v2.3/v2.4 (TIT2/TPE1) + ID3v1 tag parser + O(1) album-art skip
 *   - Validated 2-frame MPEG sync + Xing/Info/VBRI exact VBR & CBR duration probe
 *   - Real-time Q32.32 fixed-point phase + 4-tap Catmull-Rom / Hermite FPU resampler
 *     to 48 kHz (zero-cost 1:1 bypass when source is already 48 kHz)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_R1_CODEC_MP3_H
#define SP1_MODES_R1_CODEC_MP3_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define R1_MP3_MAX_FRAME_SAMPLES 1152U
#define R1_MP3_MAX_FRAME_PCM     (R1_MP3_MAX_FRAME_SAMPLES * 2U)
#define R1_MP3_IN_RING_BYTES     4096U
#define R1_MP3_WRAP_BYTES        2048U

/* Opaque fixed-size aligned storage for mp3dec_t + mp3dec_scratch_t (~29,264 B incl. 6,340 B SRAM tables).
 * Uses uintptr_t alignment (4 B on Cortex-M4F, 8 B on 64-bit host) for 0 B SRAM padding. */
typedef struct {
    uintptr_t opaque[29440U / sizeof(uintptr_t)]; /* 29,440 B */
} r1_mp3_dec_t;

typedef struct {
    bool     valid;
    uint32_t id3v2_bytes;     /* Total ID3v2 tag bytes at offset 0 (0 if absent) */
    uint32_t audio_offset;    /* Byte offset of first playable MPEG audio frame */
    uint32_t sample_rate;     /* Hz (e.g. 44100, 48000, 32000, 22050) */
    uint32_t total_frames;    /* Total source PCM frames (exact via Xing/VBRI or CBR est.) */
    uint16_t bitrate_kbps;    /* First audio frame bitrate in kbps */
    uint8_t  channels;        /* 1 (mono) or 2 (stereo) */
    bool     has_xing_vbr;
} r1_mp3_info_t;

typedef struct {
    uint16_t samples_per_ch;  /* 0, 576, or 1152 */
    uint16_t bytes_consumed;  /* Consumed or skippable bytes in input buffer */
    uint32_t sample_rate;     /* Decoded frame sample rate (Hz) */
    uint8_t  channels;        /* 1 or 2 */
} r1_mp3_frame_out_t;

typedef struct {
    uint32_t phase_int;       /* Whole source samples to advance before next output sample */
    uint32_t phase_frac;      /* 0.32 fixed-point fractional phase in [0, 1) */
    uint32_t step_int;        /* Whole part of (src_rate / 48000) */
    uint32_t step_frac;       /* Fractional 0.32 part of (src_rate / 48000) */
    uint32_t src_rate;
    int16_t  prev_l;          /* 2-tap Q15 linear overlap history */
    int16_t  prev_r;
    int16_t  cur_l;
    int16_t  cur_r;
    uint8_t  channels;
    uint8_t  hist_primed;     /* 0..2 samples shifted into prev/cur */
    bool     bypass_48k;      /* True when src_rate == 48000 (zero-cost 1:1 path) */
} r1_mp3_resamp_t;

/* Inspect ID3v2 header at file offset 0. Returns total ID3v2 tag size in bytes (0 if none).
 * Optionally extracts UTF-8 TIT2 (title) and TPE1 (artist) from available prefix bytes. */
uint32_t r1_mp3_parse_id3v2(const uint8_t *buf,
                            size_t len,
                            char artist_out[28],
                            char title_out[28]);

/* Parse trailing 128-byte ID3v1 tag ("TAG") into UTF-8 artist/title if non-empty. */
bool r1_mp3_parse_id3v1(const uint8_t tail128[128],
                        char artist_out[28],
                        char title_out[28]);

/* Scan `buf[0..len)` (located at `base_offset` inside a file of `file_size` bytes) for
 * a validated MPEG-1/2/2.5 Layer III frame sync + optional Xing/Info/VBRI header. */
bool r1_mp3_probe_audio(const uint8_t *buf,
                        size_t len,
                        uint32_t base_offset,
                        uint32_t file_size,
                        r1_mp3_info_t *out);

typedef void (*r1_mp3_yield_fn_t)(void *ctx);

void r1_mp3_dec_init(r1_mp3_dec_t *dec);
void r1_mp3_dec_set_yield(r1_mp3_dec_t *dec, r1_mp3_yield_fn_t fn, void *ctx);

/* Decode one MP3 frame using arena-resident scratch (zero heap, < 512 B stack). */
bool r1_mp3_decode_frame(r1_mp3_dec_t *dec,
                         const uint8_t *src,
                         size_t src_len,
                         int16_t *pcm_out,
                         r1_mp3_frame_out_t *info_out);

/* Initialize 48 kHz output resampler for given MP3 source rate & channels. */
void r1_mp3_resamp_init(r1_mp3_resamp_t *rs, uint32_t src_rate, uint8_t channels);

/* Resample interleaved int16 MP3 PCM frames directly into 48 kHz interleaved int16 stereo output.
 * Zero float ops: memcpy bypass for 48 kHz stereo, Q15 2-tap linear for 44.1/32/24/22.05 kHz. */
size_t r1_mp3_resamp_process_i16(r1_mp3_resamp_t *rs,
                                 const int16_t *in_pcm,
                                 uint16_t in_frames,
                                 uint16_t *in_pos,
                                 int16_t (*out_lr)[2],
                                 size_t out_cap);

/* Resample interleaved int16 MP3 PCM frames into 48 kHz float L/R output.
 * Advances `*in_pos` (0..in_frames) and returns number of 48 kHz frames written (<= out_cap). */
size_t r1_mp3_resamp_process(r1_mp3_resamp_t *rs,
                             const int16_t *in_pcm,
                             uint16_t in_frames,
                             uint16_t *in_pos,
                             float *out_l,
                             float *out_r,
                             size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_R1_CODEC_MP3_H */
