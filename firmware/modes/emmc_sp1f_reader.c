/*
 * (   (  ( dub+special )  )   ) — Read-Only SP1F (v1/v2/v3) 8-ch IMA-ADPCM Auto-Mount
 *
 * SPDX-License-Identifier: MIT
 */

#include "emmc_sp1f_reader.h"
#include "../hal/hal_emmc.h"
#include <string.h>

static uint32_t s_sp1f_version = 0U;

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

uint32_t emmc_sp1f_audio_blocks(uint32_t total_block_count, uint32_t version) {
    if (version < 2U || total_block_count == 0U) {
        return total_block_count;
    }
    /* SP1F v2/v3 appends ceil(ceil(audio_blocks / 16) * 4 / 512) baked-VU blocks.
     * Exact formula: audio_blocks + lvl_blocks == total_block_count, where
     * lvl_blocks = ceil(ceil(audio_blocks / 16) / 128) = ceil(audio_blocks / 2048). */
    uint32_t est = total_block_count;
    while (est > 0U) {
        uint32_t lvl_samples = (est + (SP1F_LVL_DECIM - 1U)) / SP1F_LVL_DECIM;
        uint32_t lvl_bytes = lvl_samples * 4U;
        uint32_t lvl_blocks = (lvl_bytes + 511U) / 512U;
        if (est + lvl_blocks <= total_block_count) {
            return est;
        }
        est = total_block_count - lvl_blocks;
    }
    return 0U;
}

bool emmc_sp1f_probe_and_mount(emmc_unified_album_t *album, uint8_t scratch512[512]) {
    if (!album || !scratch512 || !hal_emmc_is_ready()) {
        return false;
    }
    if (!hal_emmc_read_blocks(0U, 1U, scratch512)) {
        return false;
    }
    uint32_t magic = rd_le32(&scratch512[0]);
    if (magic != SP1F_MAGIC_U32) {
        return false;
    }
    uint32_t ver = rd_le32(&scratch512[4]);
    if (ver < 1U || ver > 3U) {
        return false;
    }
    s_sp1f_version = ver;

    memset(album, 0, sizeof(*album));
    album->album_flags |= EMMC_ALBUM_FLAG_SP1F;

    for (uint32_t blk = 0U; blk < SP1F_CATALOG_BLOCKS && album->num_songs < EMMC_UNIFIED_MAX_SONGS; blk++) {
        if (!hal_emmc_read_blocks(SP1F_CATALOG_LBA + blk, 1U, scratch512)) {
            break;
        }
        for (uint32_t slot = 0U; slot < SP1F_ENTRIES_PER_BLK && album->num_songs < EMMC_UNIFIED_MAX_SONGS; slot++) {
            const uint8_t *ent = scratch512 + slot * SP1F_ENTRY_BYTES;
            if (ent[0] == '\0') {
                continue; /* compact deleted holes */
            }
            uint32_t b_start = rd_le32(ent + 24U);
            uint32_t b_count = rd_le32(ent + 28U);
            uint32_t audio_blks = emmc_sp1f_audio_blocks(b_count, ver);
            if (b_start < 9U || audio_blks == 0U) {
                continue;
            }
            emmc_unified_song_t *dst = &album->songs[album->num_songs];
            memset(dst, 0, sizeof(*dst));
            dst->stream_lba512[0] = b_start;
            dst->stream_bytes[0] = audio_blks * R1_SP1F_BLOCK_BYTES;
            dst->total_frames = audio_blks * R1_SP1F_BLOCK_FRAMES;
            dst->sample_rate = 48000U;
            dst->block_param = R1_SP1F_BLOCK_BYTES;
            dst->codec = R1_CODEC_SP1F;
            dst->stream_count = 4U;
            dst->channels_per_str = 8U;
            dst->bits_per_sample = 4U;
            dst->flags = R1_SONG_FLAG_READONLY;
            dst->origin = R1_SONG_ORIGIN_SP1F;
            dst->origin_idx = (uint8_t)(blk * SP1F_ENTRIES_PER_BLK + slot);
            album->album_flags |= EMMC_ALBUM_FLAG_STEMS;
            album->num_songs++;
        }
    }
    if (album->num_songs > 0U) {
        album->album_flags |= EMMC_ALBUM_FLAG_VALID;
    }
    return true;
}

bool emmc_sp1f_read_song_meta(uint8_t catalog_idx,
                              uint8_t scratch512[512],
                              emmc_active_track_meta_t *out_meta) {
    if (!scratch512 || !out_meta || catalog_idx >= SP1F_MAX_ENTRIES) {
        return false;
    }
    uint32_t blk = catalog_idx / SP1F_ENTRIES_PER_BLK;
    uint32_t slot = catalog_idx % SP1F_ENTRIES_PER_BLK;
    if (!hal_emmc_read_blocks(SP1F_CATALOG_LBA + blk, 1U, scratch512)) {
        return false;
    }
    const uint8_t *ent = scratch512 + slot * SP1F_ENTRY_BYTES;
    if (ent[0] == '\0') {
        return false;
    }
    uint32_t b_count = rd_le32(ent + 28U);
    uint32_t audio_blks = emmc_sp1f_audio_blocks(b_count, s_sp1f_version);
    uint32_t total_frames = audio_blks * R1_SP1F_BLOCK_FRAMES;

    memset(out_meta, 0, sizeof(*out_meta));
    out_meta->valid = true;
    out_meta->codec = R1_CODEC_SP1F;
    out_meta->stream_count = 4U;
    out_meta->channels_per_str = 8U;
    out_meta->bits_per_sample = 4U;
    out_meta->flags = R1_SONG_FLAG_READONLY;
    out_meta->sample_rate = 48000U;
    out_meta->total_frames = total_frames;
    out_meta->duration_ms = (uint32_t)(((uint64_t)total_frames * 1000ULL) / 48000ULL);
    memcpy(out_meta->title, ent, 24U);
    out_meta->title[24] = '\0';
    memcpy(out_meta->artist, "SP1F", 5U);
    return true;
}
