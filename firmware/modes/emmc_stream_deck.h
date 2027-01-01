/*
 * (   (  ( dub+special )  )   ) — Shared Multi-Format eMMC SPSC Streaming Deck
 *
 * Zero-net-buffer-growth tagged union (`emmc_deck_arena_t` <= 65,536 B) supporting:
 *   - Stock PCM24 (Sector 0 "ALBUM_PRESENT", 8K sectors, 340 frames/sector)
 *   - R1 Compact 128-Song "SP1R1IDX" (WAV, IMA-ADPCM, QOA, Subset FLAC)
 *   - Read-only Community "SP1F" v1..v3 (8-ch IMA-ADPCM, zero reformat)
 *
 * Compact RAM index (`emmc_unified_album_t`, 52 B/song x 128 = 6,656 B) saves
 * ~1.5 KiB SRAM vs legacy emmc_album_t while caching active track metadata (~76 B)
 * for live USB WebHID Feature Page 4 (0x57) telemetry.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_EMMC_STREAM_DECK_H
#define SP1_MODES_EMMC_STREAM_DECK_H

#include "emmc_r1_index.h"
#include "emmc_sp1f_reader.h"
#include "emmc_stock_reader.h"
#include "r1_codec_flac.h"
#include "r1_codec_ima.h"
#include "r1_codec_mp3.h"
#include "r1_codec_qoa.h"
#include "r1_codec_wav.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMMC_DECK_RING_SLOTS 8U
#define EMMC_DECK_SP1F_RING_SLOTS 7U
#define EMMC_DECK_SP1F_BLOCKS_PER_SLOT 16U
#define EMMC_R1_PCM_RING_BYTES 4096U
#define EMMC_R1_QOA_RING_BYTES 4096U

#define EMMC_PCM_OUT_QOA_M1_FRAMES   4096U
#define EMMC_PCM_OUT_QOA_M2_FRAMES   2048U
#define EMMC_PCM_OUT_PCM_M1_FRAMES   2048U
#define EMMC_PCM_OUT_PCM_M2_FRAMES   1024U
#define EMMC_PCM_OUT_FLAC4_M1_FRAMES 2048U
#define EMMC_PCM_OUT_FLAC4_M2_FRAMES 1024U
#define EMMC_PCM_OUT_FLAC1_M1_FRAMES 1024U
#define EMMC_PCM_OUT_MP3_M1_FRAMES   2048U

typedef struct {
    uint32_t lba512;
    uint32_t block_count;
} emmc_fat32_extent_t;

#define EMMC_FAT32_MAX_EXTENTS      1532U
#define EMMC_FAT32_EXT_ARENA_OFFSET 53248U

typedef struct {
    uint16_t            ext_start[4];
    uint16_t            ext_count[4];
    uint8_t             pad[16];
    emmc_fat32_extent_t pool[EMMC_FAT32_MAX_EXTENTS];
} emmc_fat32_ext_table_t;

_Static_assert(sizeof(emmc_fat32_ext_table_t) == 12288U,
               "emmc_fat32_ext_table_t must be 12,288 bytes");
_Static_assert(EMMC_FAT32_EXT_ARENA_OFFSET + sizeof(emmc_fat32_ext_table_t) == 65536U,
               "emmc_fat32_ext_table_t must align to end of 65,536-B arena");

typedef union {
    uint8_t sector_ring[EMMC_DECK_RING_SLOTS][EMMC_STOCK_SECTOR_SIZE] __attribute__((aligned(4)));
    /* Note: sp1f occupies [0..59,391] (59,392 B) and is mutually exclusive with FAT32
     * (Priority 1 SP1F vs Priority 2 FAT32); FAT32 playback only uses [0..53,247]. */
    struct {
        uint8_t raw[EMMC_DECK_SP1F_RING_SLOTS][EMMC_STOCK_SECTOR_SIZE] __attribute__((aligned(4)));
        int16_t pcm[R1_SP1F_CHANNELS][R1_SP1F_BLOCK_FRAMES];
    } sp1f;
    struct {
        uint8_t in_buf[4][EMMC_R1_PCM_RING_BYTES] __attribute__((aligned(4)));
        int16_t pcm[4][2048]; /* up to 1024 interleaved LR frames per stem */
        union {
            struct {
                float l[EMMC_PCM_OUT_PCM_M1_FRAMES];
                float r[EMMC_PCM_OUT_PCM_M1_FRAMES];
            } m1;
            int16_t m2[EMMC_PCM_OUT_PCM_M2_FRAMES][8];
        } out;
    } r1_pcm;
    struct {
        uint8_t in_buf[4][EMMC_R1_QOA_RING_BYTES] __attribute__((aligned(4)));
        int16_t slice_buf[R1_QOA_MAX_CHANNELS][R1_QOA_SLICE_LEN];
        union {
            struct {
                float l[EMMC_PCM_OUT_QOA_M1_FRAMES];
                float r[EMMC_PCM_OUT_QOA_M1_FRAMES];
            } m1;
            int16_t m2[EMMC_PCM_OUT_QOA_M2_FRAMES][8];
        } out;
    } qoa;
    union {
        struct {
            uint8_t bs_buf[4][4096] __attribute__((aligned(4)));
            int32_t pcm4[4][2][R1_FLAC_PROFILE_A_BS]; /* 16,384 B for 4-stem Profile A */
            union {
                struct {
                    float l[EMMC_PCM_OUT_FLAC4_M1_FRAMES];
                    float r[EMMC_PCM_OUT_FLAC4_M1_FRAMES];
                } m1;
                int16_t m2[EMMC_PCM_OUT_FLAC4_M2_FRAMES][8];
            } out;
        } p4;
        struct {
            uint8_t bs_buf[4096] __attribute__((aligned(4)));
            int32_t pcm1[2][R1_FLAC_PROFILE_B_BS]; /* 36,864 B for 1-stem Profile B */
            struct {
                float l[EMMC_PCM_OUT_FLAC1_M1_FRAMES];
                float r[EMMC_PCM_OUT_FLAC1_M1_FRAMES];
            } out;
        } p1;
    } flac;
    struct {
        r1_mp3_dec_t    dec;                                            /* 22,976 B (mp3dec_t + scratch) */
        uint8_t         in_buf[R1_MP3_IN_RING_BYTES] __attribute__((aligned(4))); /* 4,096 B */
        uint8_t         wrap_buf[R1_MP3_WRAP_BYTES]  __attribute__((aligned(4))); /* 2,880 B */
        int16_t         frame_pcm[R1_MP3_MAX_FRAME_PCM];                /* 4,608 B */
        float           out_l[EMMC_PCM_OUT_MP3_M1_FRAMES];              /* 8,192 B */
        float           out_r[EMMC_PCM_OUT_MP3_M1_FRAMES];              /* 8,192 B */
        r1_mp3_resamp_t resamp;                                         /* ~64 B */
    } mp3;
    struct {
        uint8_t                codec_reserved[EMMC_FAT32_EXT_ARENA_OFFSET];
        emmc_fat32_ext_table_t ext;
    } fat32;
} emmc_deck_arena_t;

_Static_assert(sizeof(((emmc_deck_arena_t *)0)->r1_pcm) <= EMMC_FAT32_EXT_ARENA_OFFSET,
               "r1_pcm arena must not overlap fat32.ext");
_Static_assert(sizeof(((emmc_deck_arena_t *)0)->qoa) <= EMMC_FAT32_EXT_ARENA_OFFSET,
               "qoa arena must not overlap fat32.ext");
_Static_assert(sizeof(((emmc_deck_arena_t *)0)->flac) <= EMMC_FAT32_EXT_ARENA_OFFSET,
               "flac arena must not overlap fat32.ext");
_Static_assert(sizeof(((emmc_deck_arena_t *)0)->mp3) <= EMMC_FAT32_EXT_ARENA_OFFSET,
               "mp3 arena must not overlap fat32.ext");
_Static_assert(sizeof(emmc_deck_arena_t) == 65536U,
               "emmc_deck_arena_t must remain exactly 65,536 bytes (0 B growth)");

typedef union {
    r1_ima_state_t sp1f_st[R1_SP1F_CHANNELS];
    r1_qoa_lms_t   qoa_lms[R1_QOA_MAX_CHANNELS];
    r1_flac_dec_t  flac_dec[4];
} emmc_codec_state_t;

typedef struct {
    uint32_t          byte_pos;
    uint32_t          cons_pos;
    uint32_t          audio_start;
    uint32_t          total_bytes;
    volatile uint16_t read_off;
    volatile uint16_t read_len;
    uint16_t          qoa_frame_rem;
    uint16_t          pcm_len;
    uint16_t          pcm_pos;
    uint16_t          blk_align;
    uint8_t           qoa_slice_pos;
    uint8_t           qoa_slice_len;
    uint8_t           channels;
    uint8_t           bps;
} emmc_r1_str_st_t;

typedef struct {
    emmc_unified_album_t album;
    emmc_deck_arena_t    arena;
    emmc_sector_meta_t   sector_meta[EMMC_DECK_RING_SLOTS];
    emmc_codec_state_t   codec_st;
    emmc_r1_str_st_t     r1_str[4];

    volatile uint32_t    ring_head;
    volatile uint32_t    ring_tail;

    uint32_t             song_idx;
    uint32_t             next_sector_rel;
    uint32_t             played_frames;
    uint32_t             song_frames;
    uint32_t             io_lba_8k;
    uint32_t             r1_clk_acc;
    uint16_t             cur_frame;
    uint16_t             poll_bytes;
    uint8_t              io_slot;
    uint8_t              poll_stem;
    uint8_t              sp1f_blk_in_slot;
    uint8_t              active_codec;
    uint8_t              active_stream_count;
    bool                 io_in_flight;
    bool                 playing;
    bool                 repriming;
    bool                 stem_only_mode;
    bool                 has_playable_song;
    volatile uint32_t    ring_starve_count;
    uint8_t              cur_stem_env[4];
} emmc_stream_deck_t;

void emmc_stream_deck_init(emmc_stream_deck_t *d);
void emmc_stream_deck_set_stem_only(emmc_stream_deck_t *d, bool stem_only);
void emmc_stream_deck_reset_ring(emmc_stream_deck_t *d);
void emmc_stream_deck_prepare_start_paused(emmc_stream_deck_t *d);
bool emmc_stream_deck_reload_album(emmc_stream_deck_t *d);
void emmc_stream_deck_select_song(emmc_stream_deck_t *d, uint32_t song_idx, bool auto_play);
/* Steps forward (+1) or backward (-1), skipping non-stem tracks when stem_only_mode is true. */
bool emmc_stream_deck_step_song(emmc_stream_deck_t *d, int dir, bool auto_play);
/* Returns true if playing state actually changed. */
bool emmc_stream_deck_set_playing(emmc_stream_deck_t *d, bool play);
void emmc_stream_deck_service_io(emmc_stream_deck_t *d);

static inline uint32_t emmc_stream_deck_elapsed_frames(const emmc_stream_deck_t *d) {
    return d ? d->played_frames : 0U;
}

static inline uint32_t emmc_stream_deck_elapsed_seconds(const emmc_stream_deck_t *d) {
    if (!d || d->song_idx >= d->album.num_songs) return 0U;
    /* MP3 is resampled to 48 kHz output frames; played_frames tracks 48 kHz I2S frames */
    if (d->album.songs[d->song_idx].codec == R1_CODEC_MP3) {
        return d->played_frames / 48000U;
    }
    uint32_t sr = d->album.songs[d->song_idx].sample_rate;
    if (sr == 0U) sr = 48000U;
    return d->played_frames / sr;
}

static inline uint32_t emmc_stream_deck_duration_seconds(const emmc_stream_deck_t *d) {
    if (!d || d->song_idx >= d->album.num_songs) return 0U;
    return d->album.active_meta.duration_ms / 1000U;
}

static inline bool emmc_stream_deck_is_active(const emmc_stream_deck_t *d) {
    return (d != NULL) && emmc_album_is_valid(&d->album) && d->has_playable_song && d->playing;
}

/* Drains `n` stereo frames summed at exact 0 dB unity (all codecs & layouts).
 * Returns true if the eMMC ring starved during this block. */
bool emmc_stream_deck_read_unity(emmc_stream_deck_t *d,
                                 float *out_l,
                                 float *out_r,
                                 size_t n);

/* Drains `n` frames of 4-stem mix for Mode 2 (Stock PCM24 or SP1F 8-ch IMA-ADPCM;
 * R1 multi-format 4-stem support shares the exact same gain/echo/clock contract). */
bool emmc_stream_deck_read_stems_mix(emmc_stream_deck_t *d,
                                     size_t n,
                                     float cur_vol[4],
                                     const float tgt_vol[4],
                                     float cur_echo_send[4],
                                     const float tgt_echo_send[4],
                                     float cur_rev_send[4],
                                     const float tgt_rev_send[4],
                                     float gain_alpha,
                                     bool emit_clock,
                                     float *dry_l, float *dry_r,
                                     float *echo_l, float *echo_r,
                                     bool *any_echo_out,
                                     bool *out_clock_tick);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_STREAM_DECK_H */
