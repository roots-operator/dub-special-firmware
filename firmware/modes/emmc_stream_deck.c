/*
 * (   (  ( dub+special )  )   ) — Shared Multi-Format eMMC SPSC Streaming Deck
 *
 * SPDX-License-Identifier: MIT
 */

#include "emmc_stream_deck.h"
#include "emmc_fat32_reader.h"
#include "../bsp/bsp_sp1.h"
#include "../dsp/soft_clip.h"
#include <string.h>

void emmc_stream_deck_init(emmc_stream_deck_t *d) {
    if (!d) return;
    memset(d, 0, sizeof(*d));
}

void emmc_stream_deck_set_stem_only(emmc_stream_deck_t *d, bool stem_only) {
    if (!d) return;
    d->stem_only_mode = stem_only;
}

static bool song_allowed(const emmc_stream_deck_t *d, uint32_t idx) {
    if (!d || idx >= d->album.num_songs) return false;
    if (!d->stem_only_mode) return true;
    return emmc_unified_song_is_4stem(&d->album.songs[idx]);
}

static uint32_t stock_song_sectors(const emmc_unified_song_t *song) {
    return (song->stream_bytes[0] + EMMC_STOCK_SECTOR_SIZE - 1U) / EMMC_STOCK_SECTOR_SIZE;
}

static void deck_commit_stock_slot(emmc_stream_deck_t *d, uint8_t slot) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint32_t len_sec = stock_song_sectors(song);
    emmc_stock_parse_sector_meta(d->arena.sector_ring[slot], &d->sector_meta[slot]);
    __DSB();
    d->ring_head++;
    d->next_sector_rel++;
    if (d->next_sector_rel >= len_sec) {
        d->next_sector_rel = 0U; /* Seamless track loop */
    }
}

static void deck_commit_sp1f_slot(emmc_stream_deck_t *d) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint32_t total_blks = song->stream_bytes[0] / R1_SP1F_BLOCK_BYTES;
    __DSB();
    d->ring_head++;
    d->next_sector_rel += EMMC_DECK_SP1F_BLOCKS_PER_SLOT;
    if (total_blks > 0U && d->next_sector_rel >= total_blks) {
        d->next_sector_rel = 0U;
    }
}

static void deck_read_one_stock_sync(emmc_stream_deck_t *d) {
    if (!d || !emmc_album_is_valid(&d->album) || !d->has_playable_song || !hal_emmc_is_ready()) return;
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint32_t len_sec = stock_song_sectors(song);
    if (len_sec == 0U) return;
    if ((uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_RING_SLOTS) {
        uint32_t base_8k = song->stream_lba512[0] / HAL_EMMC_BLOCKS_PER_8K;
        uint32_t lba_8k = base_8k + d->next_sector_rel;
        uint8_t slot = (uint8_t)(d->ring_head & (EMMC_DECK_RING_SLOTS - 1U));
        if (hal_emmc_read_sector8k(lba_8k, d->arena.sector_ring[slot])) {
            deck_commit_stock_slot(d, slot);
        }
    }
}

static void deck_read_one_sp1f_sync(emmc_stream_deck_t *d) {
    if (!d || !emmc_album_is_valid(&d->album) || !d->has_playable_song || !hal_emmc_is_ready()) return;
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint32_t total_blks = song->stream_bytes[0] / R1_SP1F_BLOCK_BYTES;
    if (total_blks == 0U) return;
    if ((uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_SP1F_RING_SLOTS) {
        uint32_t rem = total_blks - d->next_sector_rel;
        uint32_t nblk = (rem < EMMC_DECK_SP1F_BLOCKS_PER_SLOT) ? rem : EMMC_DECK_SP1F_BLOCKS_PER_SLOT;
        uint32_t lba = song->stream_lba512[0] + d->next_sector_rel;
        uint8_t slot = (uint8_t)(d->ring_head % EMMC_DECK_SP1F_RING_SLOTS);
        if (hal_emmc_read_blocks(lba, nblk, d->arena.sp1f.raw[slot])) {
            /* Zero-pad tail blocks if final slot is shorter than 16 blocks */
            if (nblk < EMMC_DECK_SP1F_BLOCKS_PER_SLOT) {
                memset(d->arena.sp1f.raw[slot] + nblk * R1_SP1F_BLOCK_BYTES, 0,
                       (EMMC_DECK_SP1F_BLOCKS_PER_SLOT - nblk) * R1_SP1F_BLOCK_BYTES);
            }
            d->sector_meta[slot].has_clock = false;
            d->sector_meta[slot].tempo_raw = (uint16_t)nblk; /* track valid blocks in this slot */
            deck_commit_sp1f_slot(d);
        }
    }
}

void emmc_stream_deck_reset_ring(emmc_stream_deck_t *d) {
    if (!d) return;
    hal_emmc_async_abort();
    d->io_in_flight = false;
    hal_emmc_stop_stream();
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    d->ring_head = 0U;
    d->ring_tail = 0U;
    d->cur_frame = 0U;
    d->sp1f_blk_in_slot = 0U;
    d->next_sector_rel = 0U;
    d->played_frames = 0U;
    d->r1_clk_acc = 0U;
    for (uint8_t s = 0U; s < 4U; s++) {
        uint32_t start = d->r1_str[s].audio_start;
        d->r1_str[s].byte_pos = start;
        d->r1_str[s].cons_pos = start;
        d->r1_str[s].read_off = 0U;
        d->r1_str[s].read_len = 0U;
        d->r1_str[s].qoa_frame_rem = 0U;
        d->r1_str[s].pcm_len = 0U;
        d->r1_str[s].pcm_pos = 0U;
        d->r1_str[s].qoa_slice_pos = 0U;
        d->r1_str[s].qoa_slice_len = 0U;
    }
    d->repriming = false;
    if (d->active_codec == R1_CODEC_FLAC && d->codec_st.flac_dec[0].out_ch[0] != NULL) {
        for (uint8_t s = 0U; s < 4U; s++) {
            r1_flac_dec_reset(&d->codec_st.flac_dec[s]);
        }
    } else {
        memset(&d->codec_st, 0, sizeof(d->codec_st));
    }
    memset(d->cur_stem_env, 0, sizeof(d->cur_stem_env));
    __DSB();
    __set_PRIMASK(primask);
}

void emmc_stream_deck_prepare_start_paused(emmc_stream_deck_t *d) {
    if (!d) return;
    d->playing = false;
    __DSB();
    emmc_stream_deck_reset_ring(d);
}

static void deck_load_active_meta(emmc_stream_deck_t *d, uint32_t song_idx) {
    memset(&d->album.active_meta, 0, sizeof(d->album.active_meta));
    if (song_idx >= d->album.num_songs) return;
    const emmc_unified_song_t *s = &d->album.songs[song_idx];
    if (s->origin == R1_SONG_ORIGIN_FAT32) {
        (void)emmc_fat32_read_song_meta(&d->album, song_idx, &d->arena, &d->album.active_meta);
        return;
    }
    uint8_t *scratch = d->arena.sector_ring[0];
    if (s->origin == R1_SONG_ORIGIN_R1) {
        (void)emmc_r1_index_read_song_meta(&d->album, s->origin_idx, scratch, &d->album.active_meta);
        return;
    }
    if (s->origin == R1_SONG_ORIGIN_SP1F) {
        (void)emmc_sp1f_read_song_meta(s->origin_idx, scratch, &d->album.active_meta);
        return;
    }
    /* Stock Sector 0 */
    d->album.active_meta.valid = true;
    d->album.active_meta.codec = R1_CODEC_STOCK;
    d->album.active_meta.stream_count = 4U;
    d->album.active_meta.channels_per_str = 2U;
    d->album.active_meta.bits_per_sample = 24U;
    d->album.active_meta.sample_rate = 48000U;
    d->album.active_meta.total_frames = s->total_frames;
    d->album.active_meta.duration_ms = (uint32_t)(((uint64_t)s->total_frames * 1000ULL) / 48000ULL);
    (void)emmc_stock_read_song_meta(s->origin_idx, scratch,
                                    d->album.active_meta.artist,
                                    d->album.active_meta.title);
}

bool emmc_stream_deck_reload_album(emmc_stream_deck_t *d) {
    if (!d) return false;
    bool keep_stem_only = d->stem_only_mode;
    emmc_stream_deck_reset_ring(d);
    d->playing = false;
    d->stem_only_mode = keep_stem_only;
    d->has_playable_song = false;
    memset(&d->album, 0, sizeof(d->album));

    uint8_t *scratch = d->arena.sector_ring[0];

    /* Priority 1: Read-only community SP1F (v1..v3) auto-mount */
    if (emmc_sp1f_probe_and_mount(&d->album, scratch)) {
        emmc_stream_deck_reset_ring(d);
        if (emmc_album_is_valid(&d->album) && d->album.num_songs > 0U) {
            emmc_stream_deck_select_song(d, 0U, false);
            return true;
        }
        return false;
    }

    /* Priority 2: FAT32 ("DUBSPECIAL") — exclusive, never mounts SP1R1IDX */
    if (emmc_fat32_probe_and_mount(&d->album, &d->arena, keep_stem_only)) {
        emmc_stream_deck_reset_ring(d);
        if (emmc_album_is_valid(&d->album) && d->album.num_songs > 0U) {
            for (uint32_t i = 0U; i < d->album.num_songs; i++) {
                if (song_allowed(d, i)) {
                    emmc_stream_deck_select_song(d, i, false);
                    return true;
                }
            }
            d->has_playable_song = false;
        }
        return true; /* FAT32 mounted (0 playable tracks if empty or 0 stem tracks in Mode 2) */
    }

    /* Priority 3: Optional Stock Sector 0 ("ALBUM_PRESENT") + R1TX ("SP1R1IDX") */
    uint8_t stk_n = 0U;
    uint32_t stk_len = 0U;
    uint32_t stk_offs[EMMC_STOCK_MAX_SONGS];
    uint32_t stk_lens[EMMC_STOCK_MAX_SONGS];
    emmc_album_err_t err = EMMC_ALBUM_OK;
    if (emmc_stock_load_album_compact(&stk_n, &stk_len, stk_offs, stk_lens, scratch, &err)) {
        d->album.album_flags |= EMMC_ALBUM_FLAG_STOCK;
        d->album.stock_album_len_sectors = stk_len;
        d->album.stock_count = stk_n;
        for (uint8_t i = 0U; i < stk_n && d->album.num_songs < EMMC_UNIFIED_MAX_SONGS; i++) {
            emmc_unified_song_t *dst = &d->album.songs[d->album.num_songs];
            memset(dst, 0, sizeof(*dst));
            dst->stream_lba512[0] = stk_offs[i] * HAL_EMMC_BLOCKS_PER_8K;
            dst->stream_bytes[0] = stk_lens[i] * EMMC_STOCK_SECTOR_SIZE;
            dst->total_frames = stk_lens[i] * EMMC_STOCK_FRAMES_PER_SECTOR;
            dst->sample_rate = 48000U;
            dst->block_param = EMMC_STOCK_SECTOR_SIZE;
            dst->codec = R1_CODEC_STOCK;
            dst->stream_count = 4U;
            dst->channels_per_str = 2U;
            dst->bits_per_sample = 24U;
            dst->origin = R1_SONG_ORIGIN_STOCK;
            dst->origin_idx = i;
            d->album.album_flags |= EMMC_ALBUM_FLAG_STEMS;
            d->album.num_songs++;
        }
        if (d->album.num_songs > 0U) {
            d->album.album_flags |= EMMC_ALBUM_FLAG_VALID;
        }
    }

    (void)emmc_r1_index_mount_append(&d->album, scratch);

    emmc_stream_deck_reset_ring(d);
    if (emmc_album_is_valid(&d->album) && d->album.num_songs > 0U) {
        /* Select first allowed track (respects Mode 2 Option B stem-only filter) */
        for (uint32_t i = 0U; i < d->album.num_songs; i++) {
            if (song_allowed(d, i)) {
                emmc_stream_deck_select_song(d, i, false);
                return true;
            }
        }
        d->has_playable_song = false;
        return true; /* album mounted, just 0 stem tracks in Mode 2 */
    }
    return false;
}

static __attribute__((noinline)) bool emmc_fat32_lookup_extent(
    const emmc_fat32_ext_table_t *ext,
    uint8_t s,
    uint32_t blk_idx,
    uint32_t *out_lba512,
    uint32_t *out_avail_blks) {
    if (!ext || s >= 4U) return false;
    uint16_t start = ext->ext_start[s];
    uint16_t count = ext->ext_count[s];
    if ((uint32_t)start + (uint32_t)count > EMMC_FAT32_MAX_EXTENTS) return false;
    uint32_t cur = 0U;
    for (uint16_t i = 0U; i < count; i++) {
        const emmc_fat32_extent_t *e = &ext->pool[start + i];
        if (blk_idx >= cur && (blk_idx - cur) < e->block_count) {
            uint32_t rel = blk_idx - cur;
            *out_lba512 = e->lba512 + rel;
            *out_avail_blks = e->block_count - rel;
            return true;
        }
        cur += e->block_count;
    }
    return false;
}

static __attribute__((noinline)) bool deck_r1_read_bytes_s(
    emmc_stream_deck_t *d, uint8_t s, uint32_t offset, uint8_t *dst, size_t len) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    bool is_fat32 = (song->origin == R1_SONG_ORIGIN_FAT32);
    uint32_t base_lba = song->stream_lba512[s];
    uint32_t blk_idx = offset / 512U;
    uint32_t in_blk = offset % 512U;
    uint32_t rem = (uint32_t)len;
    size_t done = 0U;
    uint8_t tmp512[512];
    while (rem > 0U) {
        uint32_t phys_lba = 0U;
        uint32_t avail_blks = 0U;
        if (is_fat32) {
            if (!emmc_fat32_lookup_extent(&d->arena.fat32.ext, s, blk_idx, &phys_lba, &avail_blks)) {
                return false;
            }
        } else {
            phys_lba = base_lba + blk_idx;
            avail_blks = rem / 512U;
        }
        /* Fast multi-block direct read when 512-byte aligned (uses CMD18 burst, zero copy) */
        if (in_blk == 0U && rem >= 512U) {
            uint32_t nblks = rem / 512U;
            if (is_fat32 && nblks > avail_blks) {
                nblks = avail_blks;
            }
            if (!hal_emmc_read_blocks(phys_lba, nblks, dst + done)) {
                return false;
            }
            uint32_t chunk = nblks * 512U;
            done += chunk;
            rem -= chunk;
            blk_idx += nblks;
            continue;
        }
        if (!hal_emmc_read_blocks(phys_lba, 1U, tmp512)) {
            return false;
        }
        uint32_t avail = 512U - in_blk;
        uint32_t take = (rem < avail) ? rem : avail;
        memcpy(dst + done, tmp512 + in_blk, take);
        done += take;
        rem -= take;
        blk_idx++;
        in_blk = 0U;
    }
    return true;
}

static bool deck_r1_init_stream(emmc_stream_deck_t *d) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint8_t nstr = (song->stream_count == 4U) ? 4U : 1U;
    d->active_codec = song->codec;
    d->active_stream_count = nstr;
    d->song_frames = song->total_frames;
    memset(d->r1_str, 0, sizeof(d->r1_str));

    for (uint8_t s = 0U; s < nstr; s++) {
        emmc_r1_str_st_t *st = &d->r1_str[s];
        st->channels = song->channels_per_str;
        st->bps = song->bits_per_sample;
        st->total_bytes = song->stream_bytes[s];
        st->blk_align = song->block_param;
        if (st->total_bytes == 0U || song->stream_lba512[s] == 0U) {
            return false;
        }

        if (song->codec == R1_CODEC_WAV || song->codec == R1_CODEC_IMA) {
            size_t cap = sizeof(d->arena.r1_pcm.in_buf[s]);
            size_t take = (st->total_bytes < cap) ? st->total_bytes : cap;
            if (!deck_r1_read_bytes_s(d, s, 0U, d->arena.r1_pcm.in_buf[s], take)) return false;
            r1_wav_info_t wi;
            if (r1_wav_parse_header(d->arena.r1_pcm.in_buf[s], take, &wi)) {
                st->audio_start = wi.data_offset;
                st->byte_pos = wi.data_offset;
                st->cons_pos = wi.data_offset;
                if (wi.data_bytes > 0U && wi.data_offset <= st->total_bytes &&
                    wi.data_bytes <= st->total_bytes - wi.data_offset) {
                    st->total_bytes = wi.data_offset + wi.data_bytes;
                }
                st->channels = (uint8_t)wi.channels;
                st->bps = (uint8_t)wi.bits_per_sample;
                if (wi.block_align > 0U) st->blk_align = wi.block_align;
                if (s == 0U && wi.total_frames > 0U) d->song_frames = wi.total_frames;
            }
            if (song->codec == R1_CODEC_IMA && (st->blk_align == 0U || st->blk_align > 2048U)) {
                return false;
            }
        } else if (song->codec == R1_CODEC_QOA) {
            uint8_t hdr8[8];
            if (!deck_r1_read_bytes_s(d, s, 0U, hdr8, 8U)) return false;
            r1_qoa_file_hdr_t fh;
            if (!r1_qoa_parse_header(hdr8, &fh)) return false;
            st->audio_start = 8U;
            st->byte_pos = 8U;
            st->cons_pos = 8U;
            if (s == 0U && fh.total_samples > 0U) d->song_frames = fh.total_samples;
        } else if (song->codec == R1_CODEC_FLAC) {
            size_t cap = sizeof(d->arena.flac.bs_buf[s]);
            size_t take = (st->total_bytes < cap) ? st->total_bytes : cap;
            if (!deck_r1_read_bytes_s(d, s, 0U, d->arena.flac.bs_buf[s], take)) return false;
            r1_flac_streaminfo_t si;
            if (!r1_flac_parse_streaminfo(d->arena.flac.bs_buf[s], take, &si)) return false;
            uint16_t max_bs = (nstr == 4U) ? R1_FLAC_PROFILE_A_BS : R1_FLAC_PROFILE_B_BS;
            if (si.max_blocksize > max_bs) return false;
            st->audio_start = si.audio_offset;
            st->byte_pos = si.audio_offset;
            st->cons_pos = si.audio_offset;
            if (s == 0U && si.total_samples > 0U) d->song_frames = si.total_samples;
            st->channels = si.channels;
            st->bps = si.bits_per_sample;
            int32_t *p0 = (nstr == 4U) ? d->arena.flac.pcm4[s][0] : d->arena.flac.pcm1[0];
            int32_t *p1 = (nstr == 4U) ? d->arena.flac.pcm4[s][1] : d->arena.flac.pcm1[1];
            r1_flac_dec_init(&d->codec_st.flac_dec[s], &si, max_bs, 12U, p0, p1);
        } else {
            return false;
        }
    }
    emmc_stream_deck_service_io(d);
    return true;
}

void emmc_stream_deck_select_song(emmc_stream_deck_t *d, uint32_t song_idx, bool auto_play) {
    if (!d || !emmc_album_is_valid(&d->album) || d->album.num_songs == 0U) return;
    uint32_t idx = song_idx % d->album.num_songs;
    if (!song_allowed(d, idx)) {
        d->has_playable_song = false;
        d->playing = false;
        return;
    }
    d->playing = false;
    __DSB();
    d->song_idx = idx;
    d->has_playable_song = true;
    const emmc_unified_song_t *song = &d->album.songs[idx];
    d->active_codec = song->codec;
    d->active_stream_count = (song->stream_count == 4U) ? 4U : 1U;
    d->song_frames = song->total_frames;
    memset(d->r1_str, 0, sizeof(d->r1_str));

    /* Strict select_song() order:
     * 1. deck_load_active_meta() -> arena.sector_ring[0..3]
     * 2. emmc_stream_deck_reset_ring()
     * 3. emmc_fat32_build_extents() -> arena.fat32.ext [53,248..65,535]
     * 4. deck_r1_init_stream() -> arena [0..53,247] */
    deck_load_active_meta(d, idx);
    emmc_stream_deck_reset_ring(d);

    if (song->codec == R1_CODEC_STOCK) {
        deck_read_one_stock_sync(d);
        if (auto_play) {
            for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 4U; p++) {
                deck_read_one_stock_sync(d);
            }
            d->playing = true;
            __DSB();
        }
    } else if (song->codec == R1_CODEC_SP1F) {
        deck_read_one_sp1f_sync(d);
        if (auto_play) {
            for (uint32_t p = 0U; p < 2U && (uint32_t)(d->ring_head - d->ring_tail) < 2U; p++) {
                deck_read_one_sp1f_sync(d);
            }
            d->playing = true;
            __DSB();
        }
    } else {
        if (song->origin == R1_SONG_ORIGIN_FAT32 &&
            !emmc_fat32_build_extents(&d->album, idx, &d->arena)) {
            d->has_playable_song = false;
            return;
        }
        if (deck_r1_init_stream(d)) {
            d->playing = auto_play;
            __DSB();
        } else {
            d->has_playable_song = false;
        }
    }
}

bool emmc_stream_deck_step_song(emmc_stream_deck_t *d, int dir, bool auto_play) {
    if (!d || !emmc_album_is_valid(&d->album) || d->album.num_songs == 0U) return false;
    uint32_t n = d->album.num_songs;
    for (uint32_t step = 1U; step <= n; step++) {
        uint32_t cand = (dir >= 0)
                            ? (d->song_idx + step) % n
                            : (d->song_idx + n - (step % n)) % n;
        if (song_allowed(d, cand)) {
            emmc_stream_deck_select_song(d, cand, auto_play);
            return true;
        }
    }
    return false;
}

bool emmc_stream_deck_set_playing(emmc_stream_deck_t *d, bool play) {
    if (!d) return false;
    if (!emmc_album_is_valid(&d->album) || !d->has_playable_song) {
        bool changed = d->playing;
        d->playing = false;
        return changed;
    }
    if (play == d->playing) return false;
    if (play) {
        if (d->io_in_flight) {
            hal_emmc_async_abort();
            d->io_in_flight = false;
        }
        if (d->active_codec == R1_CODEC_STOCK) {
            for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 4U; p++) {
                deck_read_one_stock_sync(d);
            }
        } else if (d->active_codec == R1_CODEC_SP1F) {
            for (uint32_t p = 0U; p < 2U && (uint32_t)(d->ring_head - d->ring_tail) < 2U; p++) {
                deck_read_one_sp1f_sync(d);
            }
        } else {
            emmc_stream_deck_service_io(d);
        }
    } else {
        hal_emmc_async_abort();
        d->io_in_flight = false;
        hal_emmc_stop_stream();
    }
    d->playing = play;
    __DSB();
    return true;
}

void emmc_stream_deck_service_io(emmc_stream_deck_t *d) {
    if (!d || !emmc_album_is_valid(&d->album) || !d->has_playable_song || !hal_emmc_is_ready()) {
        return;
    }
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];

    if (song->codec == R1_CODEC_STOCK) {
        uint32_t len_sec = stock_song_sectors(song);
        if (len_sec == 0U) return;
        if (d->io_in_flight) {
            hal_emmc_async_status_t st = hal_emmc_read_sector8k_async_poll();
            if (st == HAL_EMMC_ASYNC_BUSY) return;
            d->io_in_flight = false;
            if (st == HAL_EMMC_ASYNC_DONE) {
                deck_commit_stock_slot(d, d->io_slot);
            } else if (hal_emmc_read_sector8k(d->io_lba_8k, d->arena.sector_ring[d->io_slot])) {
                deck_commit_stock_slot(d, d->io_slot);
            }
        }
        if (!d->io_in_flight && (uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_RING_SLOTS) {
            uint32_t base_8k = song->stream_lba512[0] / HAL_EMMC_BLOCKS_PER_8K;
            uint32_t lba_8k = base_8k + d->next_sector_rel;
            uint8_t slot = (uint8_t)(d->ring_head & (EMMC_DECK_RING_SLOTS - 1U));
            if (hal_emmc_read_sector8k_async_start(lba_8k, d->arena.sector_ring[slot])) {
                d->io_in_flight = true;
                d->io_slot = slot;
                d->io_lba_8k = lba_8k;
                if (hal_emmc_read_sector8k_async_poll() == HAL_EMMC_ASYNC_DONE) {
                    d->io_in_flight = false;
                    deck_commit_stock_slot(d, slot);
                }
            } else {
                deck_read_one_stock_sync(d);
            }
        }
        return;
    }

    if (song->codec == R1_CODEC_SP1F) {
        /* SP1F: stall/retry on error — NEVER skip a block (would permanently desync pred[8]). */
        if ((uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_SP1F_RING_SLOTS) {
            deck_read_one_sp1f_sync(d);
        }
        return;
    }

    /* R1 / FAT32 codecs (WAV, IMA, QOA, FLAC): SPSC ring producer in main() context ONLY */
    uint8_t nstr = (d->active_stream_count == 4U) ? 4U : 1U;
    uint16_t cap = (song->codec == R1_CODEC_FLAC) ? 4096U : 2048U;
    for (uint8_t s = 0U; s < nstr; s++) {
        emmc_r1_str_st_t *st = &d->r1_str[s];
        if (st->total_bytes <= st->audio_start) continue;
        uint8_t *buf = (song->codec == R1_CODEC_FLAC)
                           ? d->arena.flac.bs_buf[s]
                           : ((song->codec == R1_CODEC_QOA)
                                  ? d->arena.qoa.in_buf[s]
                                  : d->arena.r1_pcm.in_buf[s]);
        for (;;) {
            if (st->byte_pos >= st->total_bytes) {
                st->byte_pos = st->audio_start;
            }
            uint16_t r_off = st->read_off;
            uint16_t r_len = st->read_len;
            uint16_t used = (uint16_t)(r_len - r_off);
            if (used >= cap) break;
            uint16_t space = (uint16_t)(cap - used);
            uint32_t rem_file = st->total_bytes - st->byte_pos;
            if (space < 512U && (uint32_t)space < rem_file) {
                break;
            }
            uint16_t widx = (uint16_t)(r_len & (cap - 1U));
            uint16_t contig = (uint16_t)(cap - widx);
            uint32_t take = space;
            if ((uint32_t)contig < take) take = contig;
            if (rem_file < take) take = rem_file;
            if (take >= 512U) {
                take &= ~511U;
            } else if (take == 0U) {
                break;
            }
            if (!deck_r1_read_bytes_s(d, s, st->byte_pos, buf + widx, take)) {
                break;
            }
            __DSB();
            st->byte_pos += take;
            st->read_len = (uint16_t)(r_len + (uint16_t)take);
        }
    }
    d->repriming = false;
}

static bool deck_r1_prep_consume_s(emmc_stream_deck_t *d,
                                   uint8_t s,
                                   size_t min_need,
                                   uint16_t *out_avail_file) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (st->cons_pos >= st->total_bytes) {
        /* Seamless EOF loop: reset consumer position & codec predictors cleanly */
        st->cons_pos = st->audio_start;
        if (s == 0U) d->played_frames = 0U;
        if (d->active_codec == R1_CODEC_FLAC) {
            r1_flac_dec_reset(&d->codec_st.flac_dec[s]);
        } else if (d->active_codec == R1_CODEC_QOA) {
            st->qoa_frame_rem = 0U;
            st->qoa_slice_pos = 0U;
            st->qoa_slice_len = 0U;
        } else if (d->active_codec == R1_CODEC_IMA) {
            st->pcm_pos = 0U;
            st->pcm_len = 0U;
        }
    }
    if (st->total_bytes <= st->cons_pos) return false;
    uint32_t file_rem = st->total_bytes - st->cons_pos;
    uint16_t avail = (uint16_t)(st->read_len - st->read_off);
    if ((size_t)avail < min_need && (uint32_t)avail < file_rem) {
#ifdef DUBSPECIAL_HOST_TEST
        emmc_stream_deck_service_io(d);
        avail = (uint16_t)(st->read_len - st->read_off);
#endif
        if ((size_t)avail < min_need && (uint32_t)avail < file_rem) {
            d->ring_starve_count++;
            d->repriming = true;
            return false;
        }
    }
    if (avail == 0U) {
        d->ring_starve_count++;
        d->repriming = true;
        return false;
    }
    *out_avail_file = ((uint32_t)avail < file_rem) ? avail : (uint16_t)file_rem;
    return true;
}

static __attribute__((noinline)) bool deck_r1_read_wav_s(emmc_stream_deck_t *d, uint8_t s,
                                                         float *out_l, float *out_r, size_t n) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    const uint8_t *buf = d->arena.r1_pcm.in_buf[s];
    size_t pos = 0U;
    while (pos < n) {
        uint16_t avail_file = 0U;
        if (!deck_r1_prep_consume_s(d, s, 64U, &avail_file)) return true;
        uint16_t ridx = (uint16_t)(st->read_off & 2047U);
        uint16_t contig = (uint16_t)(2048U - ridx);
        const uint8_t *src = buf + ridx;
        size_t src_len = avail_file;
        uint8_t wrap_tmp[64];
        if (avail_file > contig) {
            if (contig >= 64U) {
                src_len = contig;
            } else {
                size_t wlen = (avail_file < sizeof(wrap_tmp)) ? avail_file : sizeof(wrap_tmp);
                memcpy(wrap_tmp, buf + ridx, contig);
                memcpy(wrap_tmp + contig, buf, wlen - contig);
                src = wrap_tmp;
                src_len = wlen;
            }
        }
        size_t used = 0U;
        size_t got = r1_wav_unpack_stereo_f32(
            src, src_len, st->channels, st->bps,
            &out_l[pos], &out_r[pos], n - pos, &used);
        if (got == 0U) {
            if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                st->cons_pos > st->audio_start) {
                /* Skip trailing incomplete frame bytes at EOF and wrap cleanly */
                __DSB();
                st->read_off = (uint16_t)(st->read_off + avail_file);
                st->cons_pos += avail_file;
                continue;
            }
            return true;
        }
        __DSB();
        st->read_off = (uint16_t)(st->read_off + (uint16_t)used);
        st->cons_pos += (uint32_t)used;
        pos += got;
    }
    return false;
}

static __attribute__((noinline)) bool deck_r1_read_ima_s(emmc_stream_deck_t *d, uint8_t s,
                                                         float *out_l, float *out_r, size_t n) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    const float inv = 1.0f / 32768.0f;
    size_t blk_align = (st->blk_align > 0U) ? st->blk_align : 512U;
    if (blk_align > 2048U) return true;
    uint16_t ch = (st->channels == 1U) ? 1U : 2U;
    const uint8_t *buf = d->arena.r1_pcm.in_buf[s];
    const int16_t *pcm = d->arena.r1_pcm.pcm[s];
    size_t pos = 0U;
    while (pos < n) {
        if (st->pcm_pos >= st->pcm_len) {
            uint16_t avail_file = 0U;
            if (!deck_r1_prep_consume_s(d, s, blk_align, &avail_file)) return true;
            if ((size_t)avail_file < blk_align) {
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    __DSB();
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    continue;
                }
                return true;
            }
            uint16_t ridx = (uint16_t)(st->read_off & 2047U);
            uint16_t contig = (uint16_t)(2048U - ridx);
            uint8_t wrap_tmp[2048];
            const uint8_t *blk = buf + ridx;
            if (contig < blk_align) {
                memcpy(wrap_tmp, buf + ridx, contig);
                memcpy(wrap_tmp + contig, buf, blk_align - contig);
                blk = wrap_tmp;
            }
            size_t got = r1_ima_decode_wav_block_i16(
                blk, blk_align, ch, d->arena.r1_pcm.pcm[s], 1024U);
            if (got == 0U) return true;
            __DSB();
            st->read_off = (uint16_t)(st->read_off + (uint16_t)blk_align);
            st->cons_pos += (uint32_t)blk_align;
            st->pcm_pos = 0U;
            st->pcm_len = (uint16_t)got;
        }
        size_t avail = (size_t)(st->pcm_len - st->pcm_pos);
        size_t take = (n - pos < avail) ? (n - pos) : avail;
        uint16_t p = st->pcm_pos;
        for (size_t i = 0U; i < take; i++) {
            out_l[pos + i] = (float)pcm[(p + i) * 2U + 0U] * inv;
            out_r[pos + i] = (float)pcm[(p + i) * 2U + 1U] * inv;
        }
        st->pcm_pos = (uint16_t)(p + take);
        pos += take;
    }
    return false;
}

static __attribute__((noinline)) bool deck_r1_read_qoa_s(emmc_stream_deck_t *d, uint8_t s,
                                                         float *out_l, float *out_r, size_t n) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    const float inv = 1.0f / 32768.0f;
    uint8_t ch = (st->channels == 0U) ? 2U : st->channels;
    uint8_t lms_base = (d->active_stream_count == 4U) ? (uint8_t)(s * 2U) : 0U;
    uint8_t max_ch = (d->active_stream_count == 4U) ? 2U : R1_QOA_MAX_CHANNELS;
    if (ch > max_ch) ch = max_ch;
    const uint8_t *buf = d->arena.qoa.in_buf[s];
    size_t pos = 0U;
    while (pos < n) {
        if (st->qoa_slice_pos >= st->qoa_slice_len) {
            if (st->qoa_frame_rem == 0U) {
                uint16_t avail_file = 0U;
                if (!deck_r1_prep_consume_s(d, s, 8U, &avail_file)) return true;
                if (avail_file < 8U) {
                    if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                        st->cons_pos > st->audio_start) {
                        __DSB();
                        st->read_off = (uint16_t)(st->read_off + avail_file);
                        st->cons_pos += avail_file;
                        continue;
                    }
                    return true;
                }
                uint16_t ridx = (uint16_t)(st->read_off & 2047U);
                uint16_t contig = (uint16_t)(2048U - ridx);
                uint8_t hdr8_tmp[8];
                const uint8_t *h8 = buf + ridx;
                if (contig < 8U) {
                    memcpy(hdr8_tmp, buf + ridx, contig);
                    memcpy(hdr8_tmp + contig, buf, 8U - contig);
                    h8 = hdr8_tmp;
                }
                r1_qoa_frame_hdr_t fh;
                if (!r1_qoa_parse_frame_hdr(h8, &fh)) {
                    if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                        st->cons_pos > st->audio_start) {
                        __DSB();
                        st->read_off = (uint16_t)(st->read_off + avail_file);
                        st->cons_pos += avail_file;
                        continue;
                    }
                    return true;
                }
                ch = (fh.channels > max_ch) ? max_ch : fh.channels;
                st->channels = ch;
                size_t hdr_need = 8U + (size_t)ch * 16U;
                if (!deck_r1_prep_consume_s(d, s, hdr_need, &avail_file)) return true;
                if ((size_t)avail_file < hdr_need) {
                    if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                        st->cons_pos > st->audio_start) {
                        __DSB();
                        st->read_off = (uint16_t)(st->read_off + avail_file);
                        st->cons_pos += avail_file;
                        continue;
                    }
                    return true;
                }
                ridx = (uint16_t)(st->read_off & 2047U);
                contig = (uint16_t)(2048U - ridx);
                uint8_t hdr_wrap[8U + R1_QOA_MAX_CHANNELS * 16U];
                const uint8_t *hptr = buf + ridx;
                if (contig < hdr_need) {
                    memcpy(hdr_wrap, buf + ridx, contig);
                    memcpy(hdr_wrap + contig, buf, hdr_need - contig);
                    hptr = hdr_wrap;
                }
                for (uint8_t c = 0U; c < ch; c++) {
                    r1_qoa_read_lms_state(hptr + 8U + (size_t)c * 16U,
                                          &d->codec_st.qoa_lms[lms_base + c]);
                }
                __DSB();
                st->read_off = (uint16_t)(st->read_off + (uint16_t)hdr_need);
                st->cons_pos += (uint32_t)hdr_need;
                st->qoa_frame_rem = fh.frame_samples;
            }
            size_t sl_need = (size_t)ch * 8U;
            uint16_t avail_file = 0U;
            if (!deck_r1_prep_consume_s(d, s, sl_need, &avail_file)) return true;
            if (st->qoa_frame_rem == 0U) {
                continue; /* EOF wrapped inside prep_consume_s; parse next frame header */
            }
            if ((size_t)avail_file < sl_need) {
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    __DSB();
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    st->qoa_frame_rem = 0U;
                    continue;
                }
                return true;
            }
            uint16_t ridx = (uint16_t)(st->read_off & 2047U);
            uint16_t contig = (uint16_t)(2048U - ridx);
            uint8_t sl_wrap[R1_QOA_MAX_CHANNELS * 8U];
            const uint8_t *slptr = buf + ridx;
            if (contig < sl_need) {
                memcpy(sl_wrap, buf + ridx, contig);
                memcpy(sl_wrap + contig, buf, sl_need - contig);
                slptr = sl_wrap;
            }
            uint16_t take_sl = (st->qoa_frame_rem < R1_QOA_SLICE_LEN) ? st->qoa_frame_rem : R1_QOA_SLICE_LEN;
            for (uint8_t c = 0U; c < ch; c++) {
                r1_qoa_decode_slice(&d->codec_st.qoa_lms[lms_base + c],
                                    slptr + (size_t)c * 8U,
                                    take_sl, d->arena.qoa.slice_buf[lms_base + c]);
            }
            __DSB();
            st->read_off = (uint16_t)(st->read_off + (uint16_t)sl_need);
            st->cons_pos += (uint32_t)sl_need;
            st->qoa_slice_pos = 0U;
            st->qoa_slice_len = (uint8_t)take_sl;
            st->qoa_frame_rem = (uint16_t)(st->qoa_frame_rem - take_sl);
        }
        size_t avail = (size_t)(st->qoa_slice_len - st->qoa_slice_pos);
        size_t take = (n - pos < avail) ? (n - pos) : avail;
        uint8_t sp = st->qoa_slice_pos;
        if (ch == 1U) {
            const int16_t *sb0 = d->arena.qoa.slice_buf[lms_base];
            for (size_t i = 0U; i < take; i++) {
                float v = (float)sb0[sp + i] * inv;
                out_l[pos + i] = v;
                out_r[pos + i] = v;
            }
        } else if (ch == 2U) {
            const int16_t *sb0 = d->arena.qoa.slice_buf[lms_base];
            const int16_t *sb1 = d->arena.qoa.slice_buf[lms_base + 1U];
            for (size_t i = 0U; i < take; i++) {
                out_l[pos + i] = (float)sb0[sp + i] * inv;
                out_r[pos + i] = (float)sb1[sp + i] * inv;
            }
        } else {
            for (size_t i = 0U; i < take; i++) {
                int32_t sl = 0, sr = 0;
                for (uint8_t c = 0U; c + 1U < ch; c += 2U) {
                    sl += d->arena.qoa.slice_buf[lms_base + c][sp + i];
                    sr += d->arena.qoa.slice_buf[lms_base + c + 1U][sp + i];
                }
                out_l[pos + i] = (float)sl * inv;
                out_r[pos + i] = (float)sr * inv;
            }
        }
        st->qoa_slice_pos = (uint8_t)(sp + take);
        pos += take;
    }
    return false;
}

static __attribute__((noinline)) bool deck_r1_read_flac_s(emmc_stream_deck_t *d, uint8_t s,
                                                          float *out_l, float *out_r, size_t n) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    r1_flac_dec_t *fd = &d->codec_st.flac_dec[s];
    const float inv = (st->bps == 24U) ? (1.0f / 8388608.0f) : (1.0f / 32768.0f);
    const uint8_t *buf = d->arena.flac.bs_buf[s];
    size_t pos = 0U;
    while (pos < n) {
        if (st->pcm_pos >= st->pcm_len) {
            uint16_t avail_file = 0U;
            if (!deck_r1_prep_consume_s(d, s, 1024U, &avail_file)) return true;
            bool wrapped_eof = false;
            for (uint8_t retry = 0U; retry < 2U; retry++) {
                uint16_t ridx = (uint16_t)(st->read_off & 4095U);
                uint16_t contig = (uint16_t)(4096U - ridx);
                uint8_t wrap_tmp[4096];
                const uint8_t *src = buf + ridx;
                if (avail_file > contig) {
                    memcpy(wrap_tmp, buf + ridx, contig);
                    memcpy(wrap_tmp + contig, buf, avail_file - contig);
                    src = wrap_tmp;
                }
                r1_flac_dec_set_input(fd, src, avail_file);
                r1_flac_status_t fst = r1_flac_decode_frame_sync(fd);
                if (fst == R1_FLAC_OK) {
                    uint16_t used = (uint16_t)r1_flac_dec_bytes_consumed(fd);
                    __DSB();
                    st->read_off = (uint16_t)(st->read_off + used);
                    st->cons_pos += used;
                    st->pcm_pos = 0U;
                    st->pcm_len = fd->frame_frames;
                    break;
                }
                r1_flac_dec_reset(fd);
#ifdef DUBSPECIAL_HOST_TEST
                if (fst == R1_FLAC_NEED_MORE_DATA && avail_file < 4096U &&
                    (uint32_t)avail_file < (st->total_bytes - st->cons_pos)) {
                    emmc_stream_deck_service_io(d);
                    uint32_t file_rem = st->total_bytes - st->cons_pos;
                    uint16_t avail = (uint16_t)(st->read_len - st->read_off);
                    avail_file = ((uint32_t)avail < file_rem) ? avail : (uint16_t)file_rem;
                    continue;
                }
#endif
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    /* Trailing non-frame bytes at EOF: skip and wrap cleanly */
                    __DSB();
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    wrapped_eof = true;
                    break;
                }
                if (fst == R1_FLAC_NEED_MORE_DATA &&
                    (uint32_t)avail_file < (st->total_bytes - st->cons_pos)) {
                    d->ring_starve_count++;
                    d->repriming = true;
                }
                return true;
            }
            if (wrapped_eof) continue;
        }
        size_t avail = (size_t)(st->pcm_len - st->pcm_pos);
        size_t take = (n - pos < avail) ? (n - pos) : avail;
        uint16_t p = st->pcm_pos;
        const int32_t *c0 = fd->out_ch[0];
        if (fd->channels == 1U) {
            for (size_t i = 0U; i < take; i++) {
                float v = (float)c0[p + i] * inv;
                out_l[pos + i] = v;
                out_r[pos + i] = v;
            }
        } else {
            const int32_t *c1 = fd->out_ch[1];
            for (size_t i = 0U; i < take; i++) {
                out_l[pos + i] = (float)c0[p + i] * inv;
                out_r[pos + i] = (float)c1[p + i] * inv;
            }
        }
        st->pcm_pos = (uint16_t)(p + take);
        pos += take;
    }
    return false;
}

static __attribute__((noinline)) bool deck_r1_read_stream(emmc_stream_deck_t *d, uint8_t s,
                                                          float *out_l, float *out_r, size_t n) {
    switch (d->active_codec) {
        case R1_CODEC_WAV:  return deck_r1_read_wav_s(d, s, out_l, out_r, n);
        case R1_CODEC_IMA:  return deck_r1_read_ima_s(d, s, out_l, out_r, n);
        case R1_CODEC_QOA:  return deck_r1_read_qoa_s(d, s, out_l, out_r, n);
        case R1_CODEC_FLAC: return deck_r1_read_flac_s(d, s, out_l, out_r, n);
        default:            return true;
    }
}

static __attribute__((noinline)) bool deck_read_r1_unity_chunk(emmc_stream_deck_t *d, float *out_l, float *out_r, size_t n) {
    if (d->active_stream_count != 4U) {
        bool st = deck_r1_read_stream(d, 0U, out_l, out_r, n);
        if (!st) {
            d->played_frames += (uint32_t)n;
            if (d->song_frames > 0U && d->played_frames >= d->song_frames) d->played_frames = 0U;
        }
        return st;
    }
    float tmp_l[64], tmp_r[64];
    size_t pos = 0U;
    while (pos < n) {
        size_t chunk = (n - pos < 64U) ? (n - pos) : 64U;
        dsp_zero_words(&out_l[pos], chunk * sizeof(float));
        dsp_zero_words(&out_r[pos], chunk * sizeof(float));
        for (uint8_t s = 0U; s < 4U; s++) {
            if (deck_r1_read_stream(d, s, tmp_l, tmp_r, chunk)) return true;
            float peak = 0.0f;
            for (size_t i = 0U; i < chunk; i++) {
                out_l[pos + i] += tmp_l[i];
                out_r[pos + i] += tmp_r[i];
                float al = (tmp_l[i] < 0.0f) ? -tmp_l[i] : tmp_l[i];
                float ar = (tmp_r[i] < 0.0f) ? -tmp_r[i] : tmp_r[i];
                if (al > peak) peak = al;
                if (ar > peak) peak = ar;
            }
            int32_t env = (int32_t)(peak * 255.0f);
            if (env > 255) env = 255;
            d->cur_stem_env[s] = (uint8_t)env;
        }
        pos += chunk;
        d->played_frames += (uint32_t)chunk;
        if (d->song_frames > 0U && d->played_frames >= d->song_frames) d->played_frames = 0U;
    }
    return false;
}

static __attribute__((noinline)) bool deck_read_r1_stems_mix(
    emmc_stream_deck_t *d,
    size_t n,
    float cur_vol[4],
    const float tgt_vol[4],
    float cur_echo_send[4],
    const float tgt_echo_send[4],
    float gain_alpha,
    bool emit_clock,
    float *dry_l, float *dry_r,
    float *echo_l, float *echo_r,
    bool *any_echo_out,
    bool *out_clock_tick) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    bool need_e = (echo_l != NULL && echo_r != NULL);
    bool clk_hit = false;
    bool starved = false;
    float tmp_l[64], tmp_r[64];
    size_t pos = 0U;
    while (pos < n) {
        size_t chunk = (n - pos < 64U) ? (n - pos) : 64U;
        for (uint8_t s = 0U; s < 4U; s++) {
            if (deck_r1_read_stream(d, s, tmp_l, tmp_r, chunk)) {
                starved = true;
                goto done;
            }
            float peak = 0.0f;
            float cv = cur_vol[s];
            float tv = tgt_vol[s];
            float ce = cur_echo_send[s];
            float te = tgt_echo_send[s];
            for (size_t i = 0U; i < chunk; i++) {
                float sl = tmp_l[i];
                float sr = tmp_r[i];
                cv += (tv - cv) * gain_alpha;
                dry_l[pos + i] += sl * cv;
                dry_r[pos + i] += sr * cv;
                if (need_e) {
                    ce += (te - ce) * gain_alpha;
                    echo_l[pos + i] += sl * ce;
                    echo_r[pos + i] += sr * ce;
                    if (ce > 1e-5f && any_echo_out) *any_echo_out = true;
                }
                float al = (sl < 0.0f) ? -sl : sl;
                float ar = (sr < 0.0f) ? -sr : sr;
                if (al > peak) peak = al;
                if (ar > peak) peak = ar;
            }
            cur_vol[s] = cv;
            if (need_e) cur_echo_send[s] = ce;
            int32_t env = (int32_t)(peak * 255.0f);
            if (env > 255) env = 255;
            d->cur_stem_env[s] = (uint8_t)env;
        }
        if (emit_clock && song->bpm_x100 > 0U) {
            d->r1_clk_acc += (uint32_t)song->bpm_x100 * (uint32_t)chunk;
            while (d->r1_clk_acc >= 12000000U) {
                d->r1_clk_acc -= 12000000U;
                clk_hit = true;
            }
        }
        pos += chunk;
        d->played_frames += (uint32_t)chunk;
        if (d->song_frames > 0U && d->played_frames >= d->song_frames) d->played_frames = 0U;
    }
done:
    if (out_clock_tick) *out_clock_tick = clk_hit;
    return starved;
}

static bool deck_sp1f_ensure_block(emmc_stream_deck_t *d) {
    if (d->cur_frame != 0U) return true;
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    uint32_t total_blks = song->stream_bytes[0] / R1_SP1F_BLOCK_BYTES;
    if ((uint32_t)(d->ring_head - d->ring_tail) == 0U) {
#ifdef DUBSPECIAL_HOST_TEST
        emmc_stream_deck_service_io(d);
#endif
    }
    if ((uint32_t)(d->ring_head - d->ring_tail) == 0U) {
        d->ring_starve_count++;
        d->repriming = true;
        return false;
    }
    uint8_t slot = (uint8_t)(d->ring_tail % EMMC_DECK_SP1F_RING_SLOTS);
    const uint8_t *blk512 = d->arena.sp1f.raw[slot] + (uint32_t)d->sp1f_blk_in_slot * R1_SP1F_BLOCK_BYTES;
    r1_ima_decode_sp1f_block_planar(blk512, d->codec_st.sp1f_st, d->arena.sp1f.pcm, d->cur_stem_env);
    (void)total_blks;
    return true;
}

static void deck_sp1f_advance(emmc_stream_deck_t *d, uint16_t chunk) {
    uint8_t slot = (uint8_t)(d->ring_tail % EMMC_DECK_SP1F_RING_SLOTS);
    uint16_t valid_blks = d->sector_meta[slot].tempo_raw;
    if (valid_blks == 0U) valid_blks = EMMC_DECK_SP1F_BLOCKS_PER_SLOT;
    d->cur_frame = (uint16_t)(d->cur_frame + chunk);
    d->played_frames += chunk;
    if (d->song_frames > 0U && d->played_frames >= d->song_frames) {
        /* Loop boundary: reset IMA-ADPCM predictors cleanly so drop has zero DC offset */
        d->played_frames = 0U;
        memset(d->codec_st.sp1f_st, 0, sizeof(d->codec_st.sp1f_st));
    }
    if (d->cur_frame >= R1_SP1F_BLOCK_FRAMES) {
        d->cur_frame = 0U;
        d->sp1f_blk_in_slot++;
        if (d->sp1f_blk_in_slot >= valid_blks) {
            d->sp1f_blk_in_slot = 0U;
            __DSB();
            d->ring_tail++;
        }
    }
}

static __attribute__((noinline)) bool deck_read_sp1f_unity_chunk(emmc_stream_deck_t *d,
                                                                 float *out_l,
                                                                 float *out_r,
                                                                 size_t n) {
    const float inv = 1.0f / 32768.0f;
    size_t pos = 0U;
    bool starved = false;
    while (pos < n) {
        if (!deck_sp1f_ensure_block(d)) { starved = true; break; }
        uint16_t rem = (uint16_t)(R1_SP1F_BLOCK_FRAMES - d->cur_frame);
        uint16_t chunk = (uint16_t)((n - pos < rem) ? (n - pos) : rem);
        for (uint16_t i = 0U; i < chunk; i++) {
            uint16_t f = (uint16_t)(d->cur_frame + i);
            int32_t sl = (int32_t)d->arena.sp1f.pcm[0][f] + d->arena.sp1f.pcm[2][f] +
                         d->arena.sp1f.pcm[4][f] + d->arena.sp1f.pcm[6][f];
            int32_t sr = (int32_t)d->arena.sp1f.pcm[1][f] + d->arena.sp1f.pcm[3][f] +
                         d->arena.sp1f.pcm[5][f] + d->arena.sp1f.pcm[7][f];
            out_l[pos + i] = (float)sl * inv;
            out_r[pos + i] = (float)sr * inv;
        }
        deck_sp1f_advance(d, chunk);
        pos += chunk;
    }
    if (pos < n) {
        size_t rem_b = (n - pos) * sizeof(float);
        dsp_zero_words(&out_l[pos], rem_b);
        dsp_zero_words(&out_r[pos], rem_b);
    }
    return starved;
}

__attribute__((noinline)) bool emmc_stream_deck_read_unity(emmc_stream_deck_t *d,
                                                           float *out_l,
                                                           float *out_r,
                                                           size_t n) {
    if (!d || !out_l || !out_r || n == 0U) return true;

    if (d->active_codec == R1_CODEC_SP1F) {
        return deck_read_sp1f_unity_chunk(d, out_l, out_r, n);
    }

    if (d->active_codec != R1_CODEC_STOCK) {
        bool starved = deck_read_r1_unity_chunk(d, out_l, out_r, n);
        if (starved) {
            dsp_zero_words(out_l, n * sizeof(float));
            dsp_zero_words(out_r, n * sizeof(float));
        }
        return starved;
    }

    bool starved = false;
    size_t pos = 0U;
    while (pos < n) {
#ifdef DUBSPECIAL_HOST_TEST
        if ((uint32_t)(d->ring_head - d->ring_tail) == 0U) {
            emmc_stream_deck_service_io(d);
        }
#endif
        uint32_t avail = (uint32_t)(d->ring_head - d->ring_tail);
        if (avail == 0U) {
            d->ring_starve_count++;
            d->repriming = true;
            starved = true;
            break;
        }
        if (d->repriming && avail < 2U) {
#ifndef DUBSPECIAL_HOST_TEST
            starved = true;
            break;
#endif
        }
        d->repriming = false;

        uint8_t slot = (uint8_t)(d->ring_tail & (EMMC_DECK_RING_SLOTS - 1U));
        if (d->cur_frame == 0U) {
            memcpy(d->cur_stem_env, d->sector_meta[slot].led_env, 4U);
        }
        uint16_t rem_sec = (uint16_t)(EMMC_STOCK_FRAMES_PER_SECTOR - d->cur_frame);
        uint16_t chunk = (uint16_t)((n - pos < rem_sec) ? (n - pos) : rem_sec);

        emmc_stock_unpack_unity_mix(d->arena.sector_ring[slot],
                                    d->cur_frame,
                                    chunk,
                                    &out_l[pos],
                                    &out_r[pos]);

        d->cur_frame = (uint16_t)(d->cur_frame + chunk);
        pos += chunk;
        if (d->song_frames > 0U) {
            uint32_t next_pf = d->played_frames + chunk;
            d->played_frames = (next_pf >= d->song_frames) ? 0U : next_pf;
        }
        if (d->cur_frame >= EMMC_STOCK_FRAMES_PER_SECTOR) {
            d->cur_frame = 0U;
            __DSB();
            d->ring_tail++;
        }
    }

    if (pos < n) {
        size_t rem = (n - pos) * sizeof(float);
        dsp_zero_words(&out_l[pos], rem);
        dsp_zero_words(&out_r[pos], rem);
    }
    return starved;
}

__attribute__((noinline)) bool emmc_stream_deck_read_stems_mix(emmc_stream_deck_t *d,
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
                                                               bool *out_clock_tick) {
    if (!d || !dry_l || !dry_r || n == 0U) return true;
    bool starved = false;
    bool clk_hit = false;
    size_t pos = 0U;

    if (d->active_codec == R1_CODEC_SP1F) {
        const float inv = 1.0f / 32768.0f;
        bool need_e = (echo_l != NULL && echo_r != NULL);
        while (pos < n) {
            if (!deck_sp1f_ensure_block(d)) { starved = true; break; }
            uint16_t rem = (uint16_t)(R1_SP1F_BLOCK_FRAMES - d->cur_frame);
            uint16_t chunk = (uint16_t)((n - pos < rem) ? (n - pos) : rem);
            for (uint16_t i = 0U; i < chunk; i++) {
                uint16_t f = (uint16_t)(d->cur_frame + i);
                float dl = 0.0f, dr = 0.0f, el = 0.0f, er = 0.0f;
                for (uint8_t s = 0U; s < 4U; s++) {
                    cur_vol[s] += (tgt_vol[s] - cur_vol[s]) * gain_alpha;
                    float sl = (float)d->arena.sp1f.pcm[s * 2U][f] * inv;
                    float sr = (float)d->arena.sp1f.pcm[s * 2U + 1U][f] * inv;
                    dl += sl * cur_vol[s];
                    dr += sr * cur_vol[s];
                    if (need_e) {
                        cur_echo_send[s] += (tgt_echo_send[s] - cur_echo_send[s]) * gain_alpha;
                        el += sl * cur_echo_send[s];
                        er += sr * cur_echo_send[s];
                        if (cur_echo_send[s] > 1e-5f) {
                            if (any_echo_out) *any_echo_out = true;
                        }
                    }
                }
                dry_l[pos + i] += dl;
                dry_r[pos + i] += dr;
                if (need_e) {
                    echo_l[pos + i] += el;
                    echo_r[pos + i] += er;
                }
            }
            deck_sp1f_advance(d, chunk);
            pos += chunk;
        }
        if (out_clock_tick) *out_clock_tick = false;
        return starved;
    }

    if (d->active_codec != R1_CODEC_STOCK) {
        if (d->active_stream_count != 4U) {
            if (out_clock_tick) *out_clock_tick = false;
            return true;
        }
        return deck_read_r1_stems_mix(d, n, cur_vol, tgt_vol, cur_echo_send, tgt_echo_send,
                                      gain_alpha, emit_clock, dry_l, dry_r, echo_l, echo_r,
                                      any_echo_out, out_clock_tick);
    }

    while (pos < n) {
#ifdef DUBSPECIAL_HOST_TEST
        if ((uint32_t)(d->ring_head - d->ring_tail) == 0U) {
            emmc_stream_deck_service_io(d);
        }
#endif
        uint32_t avail = (uint32_t)(d->ring_head - d->ring_tail);
        if (avail == 0U) {
            d->ring_starve_count++;
            d->repriming = true;
            starved = true;
            break;
        }
        if (d->repriming && avail < 2U) {
#ifndef DUBSPECIAL_HOST_TEST
            starved = true;
            break;
#endif
        }
        d->repriming = false;

        uint8_t slot = (uint8_t)(d->ring_tail & (EMMC_DECK_RING_SLOTS - 1U));
        const emmc_sector_meta_t *meta = &d->sector_meta[slot];
        if (d->cur_frame == 0U) {
            memcpy(d->cur_stem_env, meta->led_env, 4U);
        }
        uint16_t rem_sec = (uint16_t)(EMMC_STOCK_FRAMES_PER_SECTOR - d->cur_frame);
        uint16_t chunk = (uint16_t)((n - pos < rem_sec) ? (n - pos) : rem_sec);
        if (emit_clock && meta->has_clock &&
            meta->clock_frame_offset >= d->cur_frame &&
            meta->clock_frame_offset < (uint16_t)(d->cur_frame + chunk)) {
            clk_hit = true;
        }

        emmc_stock_unpack_mix_block(d->arena.sector_ring[slot],
                                    d->cur_frame,
                                    chunk,
                                    cur_vol, tgt_vol,
                                    cur_echo_send, tgt_echo_send,
                                    cur_rev_send, tgt_rev_send,
                                    gain_alpha,
                                    &dry_l[pos], &dry_r[pos],
                                    echo_l ? &echo_l[pos] : NULL,
                                    echo_r ? &echo_r[pos] : NULL,
                                    NULL, NULL,
                                    any_echo_out, NULL);

        d->cur_frame = (uint16_t)(d->cur_frame + chunk);
        pos += chunk;
        if (d->song_frames > 0U) {
            uint32_t next_pf = d->played_frames + chunk;
            d->played_frames = (next_pf >= d->song_frames) ? 0U : next_pf;
        }
        if (d->cur_frame >= EMMC_STOCK_FRAMES_PER_SECTOR) {
            d->cur_frame = 0U;
            __DSB();
            d->ring_tail++;
        }
    }
    if (out_clock_tick) *out_clock_tick = clk_hit;
    return starved;
}
