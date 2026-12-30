/*
 * (   (  ( dub+special )  )   ) — Stock SP-1 eMMC Album & Stem Reader
 *
 * Parses SP-1 stock eMMC layout:
 * - Sector 0 "ALBUM_PRESENT" header, album_len, num_songs (<= 60), 136-B song table
 * - End-of-album "ALBUM_PRESENT" verification at sector (album_len - 1)
 * - 8192-B audio sectors: 4 x 2048-B blocks, 340 frames/sector, BLOCK_ORDER {0,2,1,3}
 * - 6-byte scrambled 24-bit stereo stem packing [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid]
 * - Block-0 tail (2040..2047): 24-PPQN clock, tempo, 4x uint8 LED envelopes
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_EMMC_STOCK_READER_H
#define SP1_MODES_EMMC_STOCK_READER_H

#include "../hal/hal_emmc.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMMC_STOCK_SECTOR_SIZE   8192U
#define EMMC_STOCK_BLOCK_SIZE    2048U
#define EMMC_STOCK_FRAMES_PER_SECTOR 340U
#define EMMC_STOCK_MAX_SONGS     60U
#define EMMC_STOCK_MAX_ALBUM_LEN 0x7FFFFUL
#define EMMC_STOCK_MAX_SONG_LEN  999999UL

typedef enum {
    EMMC_ALBUM_OK                     = 0,
    EMMC_ALBUM_MAGIC_NOT_FOUND        = 1,
    EMMC_ALBUM_TOO_SHORT              = 2,
    EMMC_ALBUM_TOO_LONG               = 3,
    EMMC_ALBUM_TOO_MANY_SONGS         = 4,
    EMMC_ALBUM_SONG_OFFSET_INVALID    = 8,
    EMMC_ALBUM_SONG_LENGTH_TOO_LARGE  = 9,
    EMMC_ALBUM_SONG_EXCEEDS_ALBUM     = 10,
    EMMC_ALBUM_MAGIC_NOT_FOUND_AT_END = 15,
    EMMC_ALBUM_READ_FAILED            = 16
} emmc_album_err_t;

typedef struct {
    uint32_t offset_sector;
    uint32_t length_sectors;
    char     artist[64];
    char     title[64];
} emmc_song_info_t;

typedef struct {
    bool             valid;
    uint32_t         album_len_sectors;
    uint8_t          num_songs;
    char             title[64];
    emmc_song_info_t songs[EMMC_STOCK_MAX_SONGS];
} emmc_album_t;

typedef struct {
    bool     has_clock;
    uint8_t  clock_tick_in_bar;
    uint16_t clock_frame_offset;
    uint16_t tempo_raw;
    uint8_t  led_env[4];
} emmc_sector_meta_t;

/* Reads Sector 0 and end-of-album marker into legacy emmc_album_t. */
bool emmc_stock_load_album(emmc_album_t *album,
                           uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                           emmc_album_err_t *out_err);

/* Compact metadata-free loader into emmc_unified_album_t (saves ~1.5 KiB SRAM). */
struct emmc_unified_album_s;
bool emmc_stock_load_album_compact(uint8_t *out_num_songs,
                                   uint32_t *out_album_len_sectors,
                                   uint32_t out_offsets[EMMC_STOCK_MAX_SONGS],
                                   uint32_t out_lengths[EMMC_STOCK_MAX_SONGS],
                                   uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                                   emmc_album_err_t *out_err);

/* Fetches artist/title strings for a stock song slot from Sector 0 on demand. */
bool emmc_stock_read_song_meta(uint8_t stock_idx,
                               uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                               char artist_out[28],
                               char title_out[28]);

void emmc_stock_parse_sector_meta(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                  emmc_sector_meta_t *meta);

void emmc_stock_unpack_frame(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                             uint16_t frame_idx,
                             float stems_lr_out[4][2]);

/* Fast exact 0 dB unity-sum unpacker for Mode 1 (4-Way Preamp): sums all 4 24-bit
 * stereo stems in exact 32-bit integer arithmetic prior to a single float multiply. */
void emmc_stock_unpack_unity_mix(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                 uint16_t start_frame,
                                 uint16_t count,
                                 float *out_l,
                                 float *out_r);

/* Fast .ramfunc block unpacker & smoothed stem mixer for Mode 2 audio rendering */
void emmc_stock_unpack_mix_block(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                 uint16_t start_frame,
                                 uint16_t count,
                                 float cur_vol[4],
                                 const float tgt_vol[4],
                                 float cur_echo_send[4],
                                 const float tgt_echo_send[4],
                                 float cur_rev_send[4],
                                 const float tgt_rev_send[4],
                                 float gain_alpha,
                                 float *dry_l, float *dry_r,
                                 float *echo_l, float *echo_r,
                                 float *rev_l, float *rev_r,
                                 bool *any_echo_out,
                                 bool *any_rev_out);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_STOCK_READER_H */
