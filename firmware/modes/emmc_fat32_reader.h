/*
 * (   (  ( dub+special )  )   ) — FAT32 + LFN eMMC Audio Deck Reader
 *
 * Zero-net-SRAM-growth FAT32 + UTF-8 LFN parser & extent builder:
 *   - Supports MBR (0x0B / 0x0C) and superfloppy FAT32 ("FAT32   " + valid BPB)
 *   - Strict filtering on BOTH LFN and 8.3 SFN: rejects dotfiles ('.'), AppleDouble
 *     ('._*'), .DS_Store / .Spotlight-V100 / .Trashes / .fseventsd, HIDDEN|SYSTEM|VOLUME_ID,
 *     0-byte files, and invalid clusters
 *   - Codecs: .qoa, .flac (Profile A stems <= 512, Profile B stereo <= 4608),
 *     .ima.wav (0x0011, block_align <= 2048), .wav (PCM 16/24-bit, 1..2 ch)
 *   - Optional /playlist.json (<= 16,384 B) parsed zero-heap in arena.sector_ring[2..3]
 *   - Builds track cluster extents inside arena.fat32.ext [53,248..65,535] (<= 1,532)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef SP1_MODES_EMMC_FAT32_READER_H
#define SP1_MODES_EMMC_FAT32_READER_H

#include "emmc_stream_deck.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Probes LBA 0 (superfloppy or MBR 0x0B/0x0C) for a valid FAT32 volume, scans
 * /tracks/, /, and /stems/<TrackName>/ (respecting stem_only_mode) plus optional
 * /playlist.json, and populates album->songs[0..127].
 * Returns true if a valid FAT32 volume was mounted (even if 0 playable songs). */
bool emmc_fat32_probe_and_mount(emmc_unified_album_t *album,
                                emmc_deck_arena_t *arena,
                                bool stem_only_mode);

/* Resolves active track metadata (Artist/Title/BPM/Duration) into out_meta using
 * O(1) single-sector LFN read (1-stream) or /stems/ ordinal scan (4-stem) plus
 * optional /playlist.json overrides. */
bool emmc_fat32_read_song_meta(const emmc_unified_album_t *album,
                               uint32_t song_idx,
                               emmc_deck_arena_t *arena,
                               emmc_active_track_meta_t *out_meta);

/* Pre-walks all cluster chains for song_idx into arena->fat32.ext.
 * Fails closed (returns false) if any chain is corrupt, truncated, or exceeds
 * EMMC_FAT32_MAX_EXTENTS (1,532). */
bool emmc_fat32_build_extents(const emmc_unified_album_t *album,
                              uint32_t song_idx,
                              emmc_deck_arena_t *arena);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_FAT32_READER_H */
