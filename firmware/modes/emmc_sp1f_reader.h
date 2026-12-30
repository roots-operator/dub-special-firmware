/*
 * (   (  ( dub+special )  )   ) — Read-Only SP1F (v1/v2/v3) 8-ch IMA-ADPCM Auto-Mount
 *
 * Strictly read-only, zero reformat required:
 * - Accepts versions 1..3 (LBA 0 magic 0x53503146 "SP1F")
 * - Compacts deleted holes (name[0] == '\0') into compact 128-song unified index
 * - Strictly separates audio_blocks from trailing v2/v3 baked VU meter blocks
 *   so looping never plays metadata as audio static!
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_EMMC_SP1F_READER_H
#define SP1_MODES_EMMC_SP1F_READER_H

#include "emmc_r1_index.h"
#include "r1_codec_ima.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1F_MAGIC_U32       0x53503146UL /* "SP1F" */
#define SP1F_MAX_ENTRIES     128U
#define SP1F_CATALOG_LBA     1U
#define SP1F_CATALOG_BLOCKS  8U
#define SP1F_ENTRIES_PER_BLK 16U
#define SP1F_ENTRY_BYTES     32U
#define SP1F_LVL_DECIM       16U

bool emmc_sp1f_probe_and_mount(emmc_unified_album_t *album, uint8_t scratch512[512]);

bool emmc_sp1f_read_song_meta(uint8_t catalog_idx,
                              uint8_t scratch512[512],
                              emmc_active_track_meta_t *out_meta);

/* Computes pure audio block count, strictly excluding v2/v3 trailing baked VU blocks. */
uint32_t emmc_sp1f_audio_blocks(uint32_t total_block_count, uint32_t version);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_SP1F_READER_H */
