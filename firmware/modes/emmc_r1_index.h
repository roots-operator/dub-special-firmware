/*
 * (   (  ( dub+special )  )   ) — R1 16 KiB A/B Superblock & Compact 128-Song Index
 *
 * Layout (inside 0x75F00..0x75FFF metadata reserve on 4 GB SP-1 eMMC):
 *   - Primary: 8K sectors 0x75F00..0x75F01 (512-B LBA 0x75F000..0x75F01F, 16 KiB)
 *   - Backup:  8K sectors 0x75F02..0x75F03 (512-B LBA 0x75F020..0x75F03F, 16 KiB)
 *
 * RAM Optimization:
 *   - Stores only 52 B/song in RAM (128 * 52 = 6,656 B, saving ~1.5 KiB vs legacy emmc_album_t).
 *   - Active track artist/title/format metadata (~76 B) is fetched from eMMC on song select.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_EMMC_R1_INDEX_H
#define SP1_MODES_EMMC_R1_INDEX_H

#include "r1_codec_wav.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMMC_UNIFIED_MAX_SONGS    128U
#define R1_SUPERBLOCK_MAGIC_STR   "SP1R1IDX"
#define R1_SUPERBLOCK_MAGIC_LEN   8U
#define R1_SUPERBLOCK_VERSION     2U
#define R1_SUPERBLOCK_BYTES       16384U
#define R1_SUPERBLOCK_BLOCKS_512  (R1_SUPERBLOCK_BYTES / 512U) /* 32 */
#define R1_SUPERBLOCK_PRIMARY_8K  0x75F00UL
#define R1_SUPERBLOCK_BACKUP_8K   0x75F02UL
#define R1_SUPERBLOCK_PRIMARY_LBA (R1_SUPERBLOCK_PRIMARY_8K * 16UL)
#define R1_SUPERBLOCK_BACKUP_LBA  (R1_SUPERBLOCK_BACKUP_8K * 16UL)
#define R1_DATA_BASE_WIPED_LBA    0x000010UL
#define R1_DATA_LIMIT_LBA         R1_SUPERBLOCK_PRIMARY_LBA

#define R1_SB_FLAG_WIPED_STOCK       (1UL << 0)
#define R1_SB_FLAG_HAS_STOCK_SECTOR0 (1UL << 1)

#define R1_SONG_ORIGIN_STOCK 0U
#define R1_SONG_ORIGIN_R1    1U
#define R1_SONG_ORIGIN_SP1F  2U
#define R1_SONG_ORIGIN_FAT32 3U

#define EMMC_ALBUM_FLAG_VALID (1U << 0)
#define EMMC_ALBUM_FLAG_SP1F  (1U << 1)
#define EMMC_ALBUM_FLAG_STOCK (1U << 2)
#define EMMC_ALBUM_FLAG_R1    (1U << 3)
#define EMMC_ALBUM_FLAG_STEMS (1U << 4)
#define EMMC_ALBUM_FLAG_FAT32 (1U << 5)

#define R1_SONG_FLAG_READONLY  (1U << 0)
#define R1_SONG_FLAG_HAS_LEVEL (1U << 1)

typedef struct __attribute__((packed)) {
    uint8_t  codec;              /* r1_codec_id_t */
    uint8_t  stream_count;       /* 1 or 4 */
    uint8_t  channels_per_str;   /* 1 (mono), 2 (stereo), or 8 (combined) */
    uint8_t  bits_per_sample;    /* 4, 16, or 24 */
    uint32_t sample_rate;        /* e.g. 48000 */
    uint32_t total_frames;       /* duration in sample frames */
    uint16_t block_param;        /* blocksize / block_align */
    uint16_t bpm_x100;           /* 0 if unknown */
    uint32_t stream_lba512[4];   /* start 512-B LBA for each stream */
    uint32_t stream_bytes[4];    /* byte length for each stream */
    char     artist[28];         /* UTF-8 truncated/NUL-terminated */
    char     title[28];          /* UTF-8 truncated/NUL-terminated */
    uint32_t flags;
    uint32_t entry_crc32;
    uint8_t  pad[12];
} sp1_r1_disk_entry_t;

_Static_assert(sizeof(sp1_r1_disk_entry_t) == 124U, "sp1_r1_disk_entry_t must be 124 bytes");

typedef struct __attribute__((packed)) {
    char     magic[8];           /* "SP1R1IDX" */
    uint32_t version;            /* 2 */
    uint32_t flags;              /* R1_SB_FLAG_* */
    uint32_t seq_gen;            /* monotonic generation counter */
    uint32_t data_base_lba512;
    uint32_t data_next_lba512;
    uint16_t num_songs;          /* <= 128 */
    uint16_t reserved0;
    uint32_t crc32_ieee;         /* CRC-32 across whole 16 KiB w/ crc32_ieee = 0 */
    uint8_t  pad[476];
} sp1_r1_superblock_hdr_t;

_Static_assert(sizeof(sp1_r1_superblock_hdr_t) == 512U, "sp1_r1_superblock_hdr_t must be 512 bytes");

typedef struct __attribute__((packed)) {
    sp1_r1_superblock_hdr_t hdr;
    sp1_r1_disk_entry_t     songs[EMMC_UNIFIED_MAX_SONGS];
} sp1_r1_superblock_t;

_Static_assert(sizeof(sp1_r1_superblock_t) == R1_SUPERBLOCK_BYTES, "sp1_r1_superblock_t must be 16384 bytes");

/* Compact 52-byte in-RAM song descriptor (128 * 52 = 6,656 B total). */
typedef struct {
    uint32_t stream_lba512[4];
    uint32_t stream_bytes[4];
    uint32_t total_frames;
    uint32_t sample_rate;
    uint16_t block_param;
    uint16_t bpm_x100;
    uint8_t  codec;
    uint8_t  stream_count;
    uint8_t  channels_per_str;
    uint8_t  bits_per_sample;
    uint8_t  flags;
    uint8_t  origin;             /* R1_SONG_ORIGIN_* */
    uint8_t  origin_idx;         /* slot index in origin catalog */
    uint8_t  pad;
} emmc_unified_song_t;

_Static_assert(sizeof(emmc_unified_song_t) == 52U, "emmc_unified_song_t must be 52 bytes");

/* Cached active track metadata for USB WebHID Feature Page 4 (0x57). */
typedef struct {
    bool     valid;
    uint8_t  codec;
    uint8_t  stream_count;
    uint8_t  channels_per_str;
    uint8_t  bits_per_sample;
    uint8_t  flags;
    uint16_t bpm_x100;
    uint32_t sample_rate;
    uint32_t total_frames;
    uint32_t duration_ms;
    char     artist[28];
    char     title[28];
} emmc_active_track_meta_t;

typedef struct {
    uint32_t fat_lba512;
    uint32_t data_lba512;    /* LBA of cluster 2 */
    uint32_t root_clus;      /* full 32-bit BPB_RootClus */
    uint32_t total_clusters; /* valid cluster cap: 2 <= clus < total_clusters + 2 */
} emmc_fat32_vol_t;

_Static_assert(sizeof(emmc_fat32_vol_t) == 16U, "emmc_fat32_vol_t must be 16 bytes");

typedef struct {
    uint8_t                  album_flags; /* EMMC_ALBUM_FLAG_* */
    uint8_t                  num_songs;
    union {
        struct {
            uint8_t          stock_count;
            uint8_t          r1_count;
        };
        struct {
            uint8_t          sec_per_clus;
            uint8_t          num_fats;
        };
    };
    union {
        struct {
            uint32_t         stock_album_len_sectors;
            uint32_t         r1_active_sb_lba;
            uint32_t         r1_seq_gen;
        };
        emmc_fat32_vol_t     fat32;
    };
    emmc_active_track_meta_t active_meta;
    emmc_unified_song_t      songs[EMMC_UNIFIED_MAX_SONGS];
} emmc_unified_album_t;

_Static_assert(offsetof(emmc_unified_album_t, active_meta) == 20U,
               "emmc_unified_album_t header must remain 20 bytes (0 B net SRAM growth)");
_Static_assert(sizeof(emmc_unified_album_t) == (20U + sizeof(emmc_active_track_meta_t) +
               EMMC_UNIFIED_MAX_SONGS * sizeof(emmc_unified_song_t)),
               "emmc_unified_album_t must have 0 B net SRAM growth");

static inline bool emmc_album_is_valid(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_VALID) != 0U);
}

static inline bool emmc_album_is_sp1f(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_SP1F) != 0U);
}

static inline bool emmc_album_has_stock(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_STOCK) != 0U);
}

static inline bool emmc_album_has_r1(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_R1) != 0U);
}

static inline bool emmc_album_has_stems(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_STEMS) != 0U);
}

static inline bool emmc_album_is_fat32(const emmc_unified_album_t *a) {
    return (a != NULL) && ((a->album_flags & EMMC_ALBUM_FLAG_FAT32) != 0U);
}

uint32_t r1_crc32_ieee(const void *data, size_t len);
uint32_t r1_superblock_compute_crc(const uint8_t sb16k[R1_SUPERBLOCK_BYTES]);
bool r1_superblock_validate(const uint8_t sb16k[R1_SUPERBLOCK_BYTES], uint32_t *out_seq);

/* Mounts R1 A/B superblock (picking highest valid seq_gen), appending entries to album.
 * Uses caller-supplied 512 B scratch buffer (zero large stack arrays). */
bool emmc_r1_index_mount_append(emmc_unified_album_t *album, uint8_t scratch512[512]);

/* Fetches artist/title metadata for an R1 song slot into out_meta. */
bool emmc_r1_index_read_song_meta(const emmc_unified_album_t *album,
                                  uint8_t r1_slot_idx,
                                  uint8_t scratch512[512],
                                  emmc_active_track_meta_t *out_meta);

/* Writes a validated 16 KiB superblock atomically: Backup (0x75F02..03) -> flush ->
 * Primary (0x75F00..01) -> flush, enforcing collision guards when Stock Sector 0 exists. */
bool emmc_r1_index_write_atomic(const uint8_t sb16k[R1_SUPERBLOCK_BYTES],
                                bool preserve_stock_check,
                                uint32_t stock_album_len_sectors);

static inline bool emmc_unified_song_is_4stem(const emmc_unified_song_t *s) {
    if (!s) return false;
    return (s->stream_count == 4U) ||
           (s->codec == R1_CODEC_STOCK) ||
           (s->codec == R1_CODEC_SP1F) ||
           (s->channels_per_str >= 8U);
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_R1_INDEX_H */
