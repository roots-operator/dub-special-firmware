/*
 * (   (  ( dub+special )  )   ) — Shared Multi-Format eMMC SPSC Streaming Deck
 *
 * SPDX-License-Identifier: MIT
 */

#include "emmc_stream_deck.h"
#include "emmc_fat32_reader.h"
#include "../bsp/bsp_sp1.h"
#include "../dsp/soft_clip.h"
#include "../hal/hal_audio.h"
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
    hal_emmc_poll_read_abort();
    hal_emmc_async_abort();
    d->io_in_flight = false;
    d->poll_bytes = 0U;
    d->poll_stem = 0U;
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
    d->starve_fade_in = false;
    if (d->active_codec == R1_CODEC_FLAC && d->codec_st.flac_dec[0].out_ch[0] != NULL) {
        for (uint8_t s = 0U; s < 4U; s++) {
            r1_flac_dec_reset(&d->codec_st.flac_dec[s]);
        }
    } else if (d->active_codec == R1_CODEC_MP3) {
        r1_mp3_dec_init(&d->arena.mp3.dec);
        uint32_t sr = (d->song_idx < d->album.num_songs)
                          ? d->album.songs[d->song_idx].sample_rate
                          : 48000U;
        r1_mp3_resamp_init(&d->arena.mp3.resamp, sr, d->r1_str[0].channels);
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

static inline uint8_t *deck_r1_flac_bs_buf(emmc_stream_deck_t *d, uint8_t s) {
    return (d->active_stream_count == 4U)
               ? d->arena.flac.p4.bs_buf[s]
               : d->arena.flac.p1.bs_buf;
}

static inline uint8_t *deck_r1_in_buf_ptr(emmc_stream_deck_t *d, uint8_t codec, uint8_t s) {
    if (codec == R1_CODEC_FLAC) return deck_r1_flac_bs_buf(d, s);
    if (codec == R1_CODEC_QOA)  return d->arena.qoa.in_buf[s];
    if (codec == R1_CODEC_MP3)  return d->arena.mp3.in_buf;
    return d->arena.r1_pcm.in_buf[s];
}

static void deck_r1_out_m1_ptrs(emmc_stream_deck_t *d,
                                float **out_l, float **out_r, uint32_t *out_cap) {
    if (d->active_codec == R1_CODEC_QOA) {
        *out_l = d->arena.qoa.out.m1.l;
        *out_r = d->arena.qoa.out.m1.r;
        *out_cap = EMMC_PCM_OUT_QOA_M1_FRAMES;
    } else if (d->active_codec == R1_CODEC_FLAC) {
        if (d->active_stream_count == 4U) {
            *out_l = d->arena.flac.p4.out.m1.l;
            *out_r = d->arena.flac.p4.out.m1.r;
            *out_cap = EMMC_PCM_OUT_FLAC4_M1_FRAMES;
        } else {
            *out_l = d->arena.flac.p1.out.l;
            *out_r = d->arena.flac.p1.out.r;
            *out_cap = EMMC_PCM_OUT_FLAC1_M1_FRAMES;
        }
    } else {
        *out_l = d->arena.r1_pcm.out.m1.l;
        *out_r = d->arena.r1_pcm.out.m1.r;
        *out_cap = EMMC_PCM_OUT_PCM_M1_FRAMES;
    }
}

static void deck_r1_out_m2_ptr(emmc_stream_deck_t *d,
                               int16_t (**out_m2)[8], uint32_t *out_cap) {
    if (d->active_codec == R1_CODEC_QOA) {
        *out_m2 = d->arena.qoa.out.m2;
        *out_cap = EMMC_PCM_OUT_QOA_M2_FRAMES;
    } else if (d->active_codec == R1_CODEC_FLAC) {
        *out_m2 = d->arena.flac.p4.out.m2;
        *out_cap = EMMC_PCM_OUT_FLAC4_M2_FRAMES;
    } else {
        *out_m2 = d->arena.r1_pcm.out.m2;
        *out_cap = EMMC_PCM_OUT_PCM_M2_FRAMES;
    }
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
            uint8_t *bs = deck_r1_flac_bs_buf(d, s);
            size_t cap = 4096U;
            size_t take = (st->total_bytes < cap) ? st->total_bytes : cap;
            if (!deck_r1_read_bytes_s(d, s, 0U, bs, take)) return false;
            r1_flac_streaminfo_t si;
            if (!r1_flac_parse_streaminfo(bs, take, &si)) return false;
            uint16_t max_bs = (nstr == 4U) ? R1_FLAC_PROFILE_A_BS : R1_FLAC_PROFILE_B_BS;
            if (si.max_blocksize > max_bs) return false;
            st->audio_start = si.audio_offset;
            st->byte_pos = si.audio_offset;
            st->cons_pos = si.audio_offset;
            if (s == 0U && si.total_samples > 0U) d->song_frames = si.total_samples;
            st->channels = si.channels;
            st->bps = si.bits_per_sample;
            int32_t *p0 = (nstr == 4U) ? d->arena.flac.p4.pcm4[s][0] : d->arena.flac.p1.pcm1[0];
            int32_t *p1 = (nstr == 4U) ? d->arena.flac.p4.pcm4[s][1] : d->arena.flac.p1.pcm1[1];
            r1_flac_dec_init(&d->codec_st.flac_dec[s], &si, max_bs, 12U, p0, p1);
        } else if (song->codec == R1_CODEC_MP3) {
            if (nstr != 1U || d->stem_only_mode) return false;
            size_t take = (st->total_bytes < R1_MP3_IN_RING_BYTES)
                              ? st->total_bytes
                              : R1_MP3_IN_RING_BYTES;
            if (!deck_r1_read_bytes_s(d, 0U, 0U, d->arena.mp3.in_buf, take)) return false;
            uint32_t id3_skip = r1_mp3_parse_id3v2(d->arena.mp3.in_buf, take, NULL, NULL);
            r1_mp3_info_t mi;
            bool ok = false;
            if (id3_skip < (uint32_t)take) {
                ok = r1_mp3_probe_audio(d->arena.mp3.in_buf + id3_skip,
                                        take - id3_skip, id3_skip, st->total_bytes, &mi);
            } else if (id3_skip < st->total_bytes) {
                size_t take2 = ((st->total_bytes - id3_skip) < R1_MP3_IN_RING_BYTES)
                                   ? (size_t)(st->total_bytes - id3_skip)
                                   : R1_MP3_IN_RING_BYTES;
                if (deck_r1_read_bytes_s(d, 0U, id3_skip, d->arena.mp3.in_buf, take2)) {
                    ok = r1_mp3_probe_audio(d->arena.mp3.in_buf, take2,
                                            id3_skip, st->total_bytes, &mi);
                }
            }
            if (!ok || mi.channels == 0U || mi.channels > 2U || mi.sample_rate == 0U) {
                return false;
            }
            st->audio_start = mi.audio_offset;
            st->byte_pos = mi.audio_offset;
            st->cons_pos = mi.audio_offset;
            st->channels = mi.channels;
            st->bps = 16U;
            if (mi.total_frames > 0U) {
                uint64_t out48 = ((uint64_t)mi.total_frames * 48000ULL) / (uint64_t)mi.sample_rate;
                d->song_frames = (out48 > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)out48;
            }
            r1_mp3_dec_init(&d->arena.mp3.dec);
            r1_mp3_resamp_init(&d->arena.mp3.resamp, mi.sample_rate, mi.channels);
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
            if (auto_play) {
                for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 512U; p++) {
                    emmc_stream_deck_service_io(d);
                }
            }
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
            for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 512U; p++) {
                emmc_stream_deck_service_io(d);
            }
        }
    } else {
        hal_emmc_poll_read_abort();
        hal_emmc_async_abort();
        d->io_in_flight = false;
        d->poll_bytes = 0U;
        hal_emmc_stop_stream();
    }
    d->playing = play;
    __DSB();
    return true;
}

static void deck_r1_produce_pcm(emmc_stream_deck_t *d, uint32_t max_frames);

static __attribute__((noinline)) void deck_r1_refill_one_stem(emmc_stream_deck_t *d,
                                                              uint8_t s,
                                                              uint8_t codec,
                                                              bool active_play) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (st->total_bytes <= st->audio_start) return;
    const uint16_t cap = 4096U;
    uint8_t *buf = deck_r1_in_buf_ptr(d, codec, s);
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
        if (active_play) {
            if (codec == R1_CODEC_FLAC || codec == R1_CODEC_MP3) {
                if (space < 512U && (uint32_t)space < rem_file) break;
            } else {
                if (space < 2560U && used >= 1024U && (uint32_t)space < rem_file) break;
            }
        } else if (space < 512U && (uint32_t)space < rem_file) {
            break;
        }

        if (used == 0U && (st->byte_pos & 511U) != 0U) {
            /* Fresh start or post-reset empty ring: read aligned sector 0 and skip misalign
             * so byte_pos stays 512-byte aligned forever (single CMD18 burst, 0 CMD17 seeks). */
            uint32_t sec0 = st->byte_pos & ~511U;
            uint32_t misalign = st->byte_pos & 511U;
            uint32_t sec_len = ((st->total_bytes - sec0) < 512U) ? (st->total_bytes - sec0) : 512U;
            if (!deck_r1_read_bytes_s(d, s, sec0, buf, sec_len)) break;
            st->read_off = (uint16_t)misalign;
            st->read_len = (uint16_t)sec_len;
            st->byte_pos = sec0 + sec_len;
            __DSB();
        } else if ((st->byte_pos & 511U) != 0U) {
            /* Mid-stream EOF wrap to unaligned audio_start: advance to next 512-byte boundary. */
            uint16_t widx = (uint16_t)(r_len & (cap - 1U));
            uint16_t contig = (uint16_t)(cap - widx);
            uint32_t take = 512U - (st->byte_pos & 511U);
            if ((uint32_t)space < take) take = space;
            if ((uint32_t)contig < take) take = contig;
            if (rem_file < take) take = rem_file;
            if (take == 0U) break;
            if (!deck_r1_read_bytes_s(d, s, st->byte_pos, buf + widx, take)) break;
            __DSB();
            st->byte_pos += take;
            st->read_len = (uint16_t)(r_len + (uint16_t)take);
        } else {
            /* Steady-state 512-byte sector-aligned fast path */
            uint16_t widx = (uint16_t)(r_len & (cap - 1U));
            uint16_t contig = (uint16_t)(cap - widx);
            if (contig < 512U && space >= 512U && rem_file >= 512U) {
                uint8_t wrap512[512];
                if (!deck_r1_read_bytes_s(d, s, st->byte_pos, wrap512, 512U)) break;
                memcpy(buf + widx, wrap512, contig);
                memcpy(buf, wrap512 + contig, 512U - contig);
                __DSB();
                st->byte_pos += 512U;
                st->read_len = (uint16_t)(r_len + 512U);
            } else {
                uint32_t take = space;
                if (active_play && take > 4096U) take = 4096U;
                if ((uint32_t)contig < take) take = contig;
                if (rem_file < take) take = rem_file;
                if (take >= 512U) {
                    take &= ~511U;
                } else if (take == 0U) {
                    break;
                }
                if (!deck_r1_read_bytes_s(d, s, st->byte_pos, buf + widx, take)) break;
                __DSB();
                st->byte_pos += take;
                st->read_len = (uint16_t)(r_len + (uint16_t)take);
            }
        }
        if (active_play &&
            ((uint16_t)(st->read_len - st->read_off) >= 1024U ||
             st->byte_pos >= st->total_bytes)) {
            break;
        }
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
    }
}

static void deck_r1_poll_emmc(emmc_stream_deck_t *d) {
    if (!d->io_in_flight ||
        d->active_codec == R1_CODEC_STOCK ||
        d->active_codec == R1_CODEC_SP1F) {
        return;
    }
    hal_emmc_async_status_t st = hal_emmc_poll_read_step();
    if (st == HAL_EMMC_ASYNC_BUSY) {
        return;
    }
    uint8_t s = d->poll_stem;
    uint16_t nbytes = d->poll_bytes;
    d->io_in_flight = false;
    d->poll_bytes = 0U;
    if (st == HAL_EMMC_ASYNC_DONE && s < 4U) {
        emmc_r1_str_st_t *str = &d->r1_str[s];
        __DSB();
        str->byte_pos += nbytes;
        str->read_len = (uint16_t)(str->read_len + nbytes);
    } else if (st == HAL_EMMC_ASYNC_ERROR && s < 4U) {
        deck_r1_refill_one_stem(d, s, d->active_codec, d->playing);
    }
}

static void deck_r1_refill_in_bufs(emmc_stream_deck_t *d) {
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];
    const uint8_t codec = song->codec;
    const uint8_t nstr = (d->active_stream_count == 4U) ? 4U : 1U;
    const uint16_t cap = 4096U;
    const bool active_play = d->playing;
    if (active_play) {
        /* Active play: zero-IRQ polled SPIM3 multi-block read overlapped with QOA decode.
         * Never use async SPIM3_IRQHandler for R1/FAT32 (it preempts hal_audio_service()). */
        deck_r1_poll_emmc(d);
        if (d->io_in_flight) {
            return;
        }
        int best_s = -1;
        uint16_t best_used = 0xFFFFU;
        for (uint8_t s = 0U; s < nstr; s++) {
            const emmc_r1_str_st_t *st = &d->r1_str[s];
            if (st->total_bytes <= st->audio_start) continue;
            uint32_t bp = (st->byte_pos >= st->total_bytes) ? st->audio_start : st->byte_pos;
            uint16_t used = (uint16_t)(st->read_len - st->read_off);
            if (used >= cap) continue;
            uint16_t space = (uint16_t)(cap - used);
            uint32_t rem_file = st->total_bytes - bp;
            bool need = (codec == R1_CODEC_FLAC || codec == R1_CODEC_MP3)
                            ? (space >= 512U || (uint32_t)space >= rem_file)
                            : (space >= 2560U || used < 1024U || (uint32_t)space >= rem_file);
            if (need && used < best_used) {
                best_used = used;
                best_s = (int)s;
            }
        }
        if (best_s >= 0) {
            uint8_t s = (uint8_t)best_s;
            emmc_r1_str_st_t *st = &d->r1_str[s];
            uint32_t bp = (st->byte_pos >= st->total_bytes) ? st->audio_start : st->byte_pos;
            uint16_t used = (uint16_t)(st->read_len - st->read_off);
            uint16_t space = (uint16_t)(cap - used);
            uint16_t widx = (uint16_t)(st->read_len & (cap - 1U));
            uint16_t contig = (uint16_t)(cap - widx);
            uint32_t rem_file = st->total_bytes - bp;
            if ((bp & 511U) == 0U && space >= 512U && contig >= 512U && rem_file >= 512U) {
                uint32_t take = space;
                if ((uint32_t)contig < take) take = contig;
                if (rem_file < take) take = rem_file;
                uint32_t nblks = take >> 9;
                uint32_t max_blks = (codec == R1_CODEC_FLAC || codec == R1_CODEC_MP3) ? 4U : 6U;
                if (nblks > max_blks) nblks = max_blks;
                uint32_t phys_lba = 0U;
                bool lba_ok = true;
                if (song->origin == R1_SONG_ORIGIN_FAT32) {
                    uint32_t avail_blks = 0U;
                    lba_ok = emmc_fat32_lookup_extent(&d->arena.fat32.ext, s, bp >> 9,
                                                      &phys_lba, &avail_blks);
                    if (lba_ok && nblks > avail_blks) nblks = avail_blks;
                } else {
                    phys_lba = song->stream_lba512[s] + (bp >> 9);
                }
                uint8_t *buf = deck_r1_in_buf_ptr(d, codec, s);
                if (lba_ok && nblks > 0U &&
                    hal_emmc_poll_read_start(phys_lba, (uint8_t)nblks, buf + widx)) {
                    st->byte_pos = bp;
                    d->io_in_flight = true;
                    d->poll_stem = s;
                    d->poll_bytes = (uint16_t)(nblks * 512U);
                    deck_r1_poll_emmc(d);
                    return;
                }
            }
            deck_r1_refill_one_stem(d, s, codec, true);
            if (hal_audio_needs_fill()) {
                (void)hal_audio_service();
            }
        }
        return;
    }
    for (uint8_t s = 0U; s < nstr; s++) {
        deck_r1_refill_one_stem(d, s, codec, false);
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
    }
}

bool emmc_stream_deck_service_io(emmc_stream_deck_t *d) {
    if (!d || !emmc_album_is_valid(&d->album) || !d->has_playable_song || !hal_emmc_is_ready()) {
        return false;
    }
    const emmc_unified_song_t *song = &d->album.songs[d->song_idx];

    if (song->codec == R1_CODEC_STOCK) {
        uint32_t len_sec = stock_song_sectors(song);
        if (len_sec == 0U) return false;
        const uint32_t head_before = d->ring_head;
        if (d->io_in_flight) {
            hal_emmc_async_status_t st = hal_emmc_read_sector8k_async_poll();
            if (st == HAL_EMMC_ASYNC_BUSY) return true;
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
        return d->io_in_flight || (d->ring_head != head_before);
    }

    if (song->codec == R1_CODEC_SP1F) {
        const uint32_t head_before = d->ring_head;
        /* SP1F: stall/retry on error — NEVER skip a block (would permanently desync pred[8]). */
        if ((uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_SP1F_RING_SLOTS) {
            deck_read_one_sp1f_sync(d);
        }
        return (d->ring_head != head_before);
    }

    /* R1 / FAT32 codecs (WAV, IMA, QOA, FLAC, MP3): main() refills in_bufs & decodes into PCM ring */
    const uint32_t head_before = d->ring_head;
    const uint16_t rlen0 = d->r1_str[0].read_len;
    const uint16_t rlen1 = d->r1_str[1].read_len;
    const uint16_t rlen2 = d->r1_str[2].read_len;
    const uint16_t rlen3 = d->r1_str[3].read_len;
    deck_r1_refill_in_bufs(d);
    if (d->active_codec == R1_CODEC_MP3 && !d->stem_only_mode) {
        deck_r1_produce_pcm(d, d->playing ? 256U : 2048U);
    } else {
        deck_r1_produce_pcm(d, d->playing ? 160U : 1024U);
    }
    if (d->io_in_flight || d->ring_head != head_before || d->r1_str[0].read_len != rlen0) {
        return true;
    }
    if (d->active_stream_count == 4U &&
        (d->r1_str[1].read_len != rlen1 || d->r1_str[2].read_len != rlen2 ||
         d->r1_str[3].read_len != rlen3)) {
        return true;
    }
    return false;
}

static bool deck_r1_prep_consume_s(emmc_stream_deck_t *d,
                                   uint8_t s,
                                   size_t min_need,
                                   uint16_t *out_avail_file) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (st->cons_pos >= st->total_bytes) {
        /* Seamless EOF loop: reset consumer position & codec predictors cleanly.
         * Never touch d->played_frames here — producer runs ahead of ISR consumer. */
        st->cons_pos = st->audio_start;
        if (d->active_codec == R1_CODEC_FLAC) {
            r1_flac_dec_reset(&d->codec_st.flac_dec[s]);
        } else if (d->active_codec == R1_CODEC_MP3) {
            r1_mp3_dec_init(&d->arena.mp3.dec);
            r1_mp3_resamp_init(&d->arena.mp3.resamp, d->arena.mp3.resamp.src_rate, st->channels);
            st->pcm_pos = 0U;
            st->pcm_len = 0U;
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
        deck_r1_refill_in_bufs(d);
        avail = (uint16_t)(st->read_len - st->read_off);
#endif
        if ((size_t)avail < min_need && (uint32_t)avail < file_rem) {
            return false;
        }
    }
    if (avail == 0U) {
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
        uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_PCM_RING_BYTES - 1U));
        uint16_t contig = (uint16_t)(EMMC_R1_PCM_RING_BYTES - ridx);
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
            uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_PCM_RING_BYTES - 1U));
            uint16_t contig = (uint16_t)(EMMC_R1_PCM_RING_BYTES - ridx);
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

static __attribute__((noinline)) bool deck_r1_read_qoa_s_ex(emmc_stream_deck_t *d, uint8_t s,
                                                            float *out_l, float *out_r, size_t n,
                                                            bool accumulate) {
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
                uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
                uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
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
                ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
                contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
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
            const size_t sl_need = (size_t)ch * 8U;
            const uint8_t *slptr;
            uint8_t sl_wrap[R1_QOA_MAX_CHANNELS * 8U];
            uint16_t r_off = st->read_off;
            uint16_t r_avail = (uint16_t)(st->read_len - r_off);
            /* Fast inline path for the ~99% mid-frame slice read */
            if (st->qoa_frame_rem > 0U &&
                (st->total_bytes - st->cons_pos) >= sl_need &&
                r_avail >= sl_need) {
                uint16_t ridx = (uint16_t)(r_off & (EMMC_R1_QOA_RING_BYTES - 1U));
                uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
                slptr = buf + ridx;
                if (contig < sl_need) {
                    memcpy(sl_wrap, buf + ridx, contig);
                    memcpy(sl_wrap + contig, buf, sl_need - contig);
                    slptr = sl_wrap;
                }
            } else {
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
                uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
                uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
                slptr = buf + ridx;
                if (contig < sl_need) {
                    memcpy(sl_wrap, buf + ridx, contig);
                    memcpy(sl_wrap + contig, buf, sl_need - contig);
                    slptr = sl_wrap;
                }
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
            if (accumulate) {
                for (size_t i = 0U; i < take; i++) {
                    float v = (float)sb0[sp + i] * inv;
                    out_l[pos + i] += v;
                    out_r[pos + i] += v;
                }
            } else {
                for (size_t i = 0U; i < take; i++) {
                    float v = (float)sb0[sp + i] * inv;
                    out_l[pos + i] = v;
                    out_r[pos + i] = v;
                }
            }
        } else if (ch == 2U) {
            const int16_t *sb0 = d->arena.qoa.slice_buf[lms_base];
            const int16_t *sb1 = d->arena.qoa.slice_buf[lms_base + 1U];
            if (accumulate) {
                for (size_t i = 0U; i < take; i++) {
                    out_l[pos + i] += (float)sb0[sp + i] * inv;
                    out_r[pos + i] += (float)sb1[sp + i] * inv;
                }
            } else {
                for (size_t i = 0U; i < take; i++) {
                    out_l[pos + i] = (float)sb0[sp + i] * inv;
                    out_r[pos + i] = (float)sb1[sp + i] * inv;
                }
            }
        } else {
            for (size_t i = 0U; i < take; i++) {
                int32_t sl = 0, sr = 0;
                for (uint8_t c = 0U; c + 1U < ch; c += 2U) {
                    sl += d->arena.qoa.slice_buf[lms_base + c][sp + i];
                    sr += d->arena.qoa.slice_buf[lms_base + c + 1U][sp + i];
                }
                if (accumulate) {
                    out_l[pos + i] += (float)sl * inv;
                    out_r[pos + i] += (float)sr * inv;
                } else {
                    out_l[pos + i] = (float)sl * inv;
                    out_r[pos + i] = (float)sr * inv;
                }
            }
        }
        st->qoa_slice_pos = (uint8_t)(sp + take);
        pos += take;
    }
    return false;
}

static inline bool deck_r1_read_qoa_s(emmc_stream_deck_t *d, uint8_t s,
                                      float *out_l, float *out_r, size_t n) {
    return deck_r1_read_qoa_s_ex(d, s, out_l, out_r, n, false);
}

static __attribute__((noinline)) bool deck_r1_read_flac_s(emmc_stream_deck_t *d, uint8_t s,
                                                          float *out_l, float *out_r, size_t n) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    r1_flac_dec_t *fd = &d->codec_st.flac_dec[s];
    const float inv = (st->bps == 24U) ? (1.0f / 8388608.0f) : (1.0f / 32768.0f);
    const uint8_t *buf = deck_r1_flac_bs_buf(d, s);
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
                    deck_r1_refill_in_bufs(d);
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

static void deck_mp3_yield(void *ctx) {
    emmc_stream_deck_t *d = (emmc_stream_deck_t *)ctx;
    if (hal_audio_needs_fill()) {
        (void)hal_audio_service();
    }
    if (d && d->io_in_flight) {
        deck_r1_poll_emmc(d);
    }
    bsp_wdt_feed();
}

static __attribute__((noinline)) void deck_r1_produce_mp3_m1(emmc_stream_deck_t *d, uint32_t max_frames) {
    int16_t (*out_pcm)[2] = d->arena.mp3.out_pcm;
    const uint32_t cap = EMMC_PCM_OUT_MP3_M1_FRAMES;
    emmc_r1_str_st_t *st = &d->r1_str[0];
    uint32_t produced = 0U;
    uint8_t skip_budget = 4U;

    while (produced < max_frames) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        uint32_t head = d->ring_head;
        uint32_t free_f = cap - (uint32_t)(head - d->ring_tail);
        if (free_f == 0U) break;

        if (st->pcm_pos < st->pcm_len) {
            uint32_t take = max_frames - produced;
            if (free_f < take) take = free_f;
            uint32_t widx = head & (cap - 1U);
            uint32_t contig = cap - widx;
            if (contig < take) take = contig;
            size_t got = r1_mp3_resamp_process_i16(&d->arena.mp3.resamp,
                                                   d->arena.mp3.frame_pcm,
                                                   st->pcm_len,
                                                   &st->pcm_pos,
                                                   &out_pcm[widx],
                                                   take);
            if (got > 0U) {
                __DSB();
                d->ring_head = head + (uint32_t)got;
                produced += (uint32_t)got;
                continue;
            }
            if (st->pcm_pos < st->pcm_len) continue;
        }

        bsp_wdt_feed();
        uint16_t avail_file = 0U;
        if (!deck_r1_prep_consume_s(d, 0U, 2048U, &avail_file)) {
            break;
        }
        uint16_t take_in = (avail_file > R1_MP3_WRAP_BYTES) ? R1_MP3_WRAP_BYTES : avail_file;
        uint16_t ridx = (uint16_t)(st->read_off & (R1_MP3_IN_RING_BYTES - 1U));
        uint16_t contig_in = (uint16_t)(R1_MP3_IN_RING_BYTES - ridx);
        const uint8_t *src = d->arena.mp3.in_buf + ridx;
        if (take_in > contig_in) {
            memcpy(d->arena.mp3.wrap_buf, d->arena.mp3.in_buf + ridx, contig_in);
            memcpy(d->arena.mp3.wrap_buf + contig_in, d->arena.mp3.in_buf, take_in - contig_in);
            src = d->arena.mp3.wrap_buf;
        }

        r1_mp3_frame_out_t fo;
        r1_mp3_dec_set_yield(&d->arena.mp3.dec, deck_mp3_yield, d);
        bool decoded = r1_mp3_decode_frame(&d->arena.mp3.dec, src, take_in,
                                           d->arena.mp3.frame_pcm, &fo);
        if (decoded && fo.bytes_consumed > 0U && fo.bytes_consumed <= take_in) {
            __DSB();
            st->read_off = (uint16_t)(st->read_off + fo.bytes_consumed);
            st->cons_pos += fo.bytes_consumed;
            st->pcm_pos = 0U;
            st->pcm_len = fo.samples_per_ch;
            if (fo.sample_rate > 0U &&
                (fo.sample_rate != d->arena.mp3.resamp.src_rate ||
                 fo.channels != d->arena.mp3.resamp.channels)) {
                r1_mp3_resamp_init(&d->arena.mp3.resamp, fo.sample_rate, fo.channels);
            }
            continue;
        }

        uint32_t file_rem = st->total_bytes - st->cons_pos;
        if (fo.bytes_consumed > 0U && fo.bytes_consumed <= take_in) {
            __DSB();
            st->read_off = (uint16_t)(st->read_off + fo.bytes_consumed);
            st->cons_pos += fo.bytes_consumed;
        } else if ((uint32_t)avail_file == file_rem && st->cons_pos > st->audio_start) {
            __DSB();
            st->read_off = (uint16_t)(st->read_off + avail_file);
            st->cons_pos += avail_file;
            continue;
        } else if (avail_file > 0U) {
            uint16_t skip = (avail_file > 64U) ? 64U : avail_file;
            __DSB();
            st->read_off = (uint16_t)(st->read_off + skip);
            st->cons_pos += skip;
        } else {
            break;
        }

        if (skip_budget == 0U) {
            uint32_t take = max_frames - produced;
            if (free_f < take) take = free_f;
            uint32_t widx = head & (cap - 1U);
            uint32_t contig = cap - widx;
            if (contig < take) take = contig;
            if (take > 0U) {
                memset(&out_pcm[widx], 0, take * 4U);
                __DSB();
                d->ring_head = head + take;
            }
            break;
        }
        skip_budget--;
    }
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

static inline int16_t deck_f32_to_i16(float x) {
    int32_t v = (int32_t)(x * 32768.0f);
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static __attribute__((noinline)) bool deck_qoa_ensure_slice_s(emmc_stream_deck_t *d, uint8_t s) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (st->qoa_slice_pos < st->qoa_slice_len) return true;
    uint8_t ch = (st->channels == 0U) ? 2U : st->channels;
    uint8_t lms_base = (d->active_stream_count == 4U) ? (uint8_t)(s * 2U) : 0U;
    uint8_t max_ch = (d->active_stream_count == 4U) ? 2U : R1_QOA_MAX_CHANNELS;
    if (ch > max_ch) ch = max_ch;
    const uint8_t *buf = d->arena.qoa.in_buf[s];
    for (uint8_t guard = 0U; guard < 4U; guard++) {
        if (st->qoa_frame_rem == 0U) {
            uint16_t avail_file = 0U;
            if (!deck_r1_prep_consume_s(d, s, 8U, &avail_file)) return false;
            if (avail_file < 8U) {
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    continue;
                }
                return false;
            }
            uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
            uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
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
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    continue;
                }
                return false;
            }
            ch = (fh.channels > max_ch) ? max_ch : fh.channels;
            st->channels = ch;
            size_t hdr_need = 8U + (size_t)ch * 16U;
            if (!deck_r1_prep_consume_s(d, s, hdr_need, &avail_file)) return false;
            if ((size_t)avail_file < hdr_need) {
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    continue;
                }
                return false;
            }
            ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
            contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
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
            st->read_off = (uint16_t)(st->read_off + (uint16_t)hdr_need);
            st->cons_pos += (uint32_t)hdr_need;
            st->qoa_frame_rem = fh.frame_samples;
        }
        const size_t sl_need = (size_t)ch * 8U;
        uint16_t avail_file = 0U;
        uint16_t r_off = st->read_off;
        uint16_t r_avail = (uint16_t)(st->read_len - r_off);
        const uint8_t *slptr;
        uint8_t sl_wrap[R1_QOA_MAX_CHANNELS * 8U];
        if (st->qoa_frame_rem > 0U &&
            (st->total_bytes - st->cons_pos) >= sl_need &&
            r_avail >= sl_need) {
            uint16_t ridx = (uint16_t)(r_off & (EMMC_R1_QOA_RING_BYTES - 1U));
            uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
            slptr = buf + ridx;
            if (contig < sl_need) {
                memcpy(sl_wrap, buf + ridx, contig);
                memcpy(sl_wrap + contig, buf, sl_need - contig);
                slptr = sl_wrap;
            }
        } else {
            if (!deck_r1_prep_consume_s(d, s, sl_need, &avail_file)) return false;
            if (st->qoa_frame_rem == 0U) continue;
            if ((size_t)avail_file < sl_need) {
                if ((uint32_t)avail_file == (st->total_bytes - st->cons_pos) &&
                    st->cons_pos > st->audio_start) {
                    st->read_off = (uint16_t)(st->read_off + avail_file);
                    st->cons_pos += avail_file;
                    st->qoa_frame_rem = 0U;
                    continue;
                }
                return false;
            }
            uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
            uint16_t contig = (uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx);
            slptr = buf + ridx;
            if (contig < sl_need) {
                memcpy(sl_wrap, buf + ridx, contig);
                memcpy(sl_wrap + contig, buf, sl_need - contig);
                slptr = sl_wrap;
            }
        }
        uint16_t take_sl = (st->qoa_frame_rem < R1_QOA_SLICE_LEN) ? st->qoa_frame_rem : R1_QOA_SLICE_LEN;
        for (uint8_t c = 0U; c < ch; c++) {
            r1_qoa_decode_slice(&d->codec_st.qoa_lms[lms_base + c],
                                slptr + (size_t)c * 8U,
                                take_sl, d->arena.qoa.slice_buf[lms_base + c]);
        }
        st->read_off = (uint16_t)(st->read_off + (uint16_t)sl_need);
        st->cons_pos += (uint32_t)sl_need;
        st->qoa_slice_pos = 0U;
        st->qoa_slice_len = (uint8_t)take_sl;
        st->qoa_frame_rem = (uint16_t)(st->qoa_frame_rem - take_sl);
        return true;
    }
    return false;
}

static bool deck_qoa_stem_ready_s(emmc_stream_deck_t *d, uint8_t s) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (st->qoa_slice_pos < st->qoa_slice_len) return true;
    if (st->cons_pos >= st->total_bytes) {
        st->cons_pos = st->audio_start;
        st->qoa_frame_rem = 0U;
        st->qoa_slice_pos = 0U;
        st->qoa_slice_len = 0U;
    }
    if (st->total_bytes <= st->cons_pos) return false;
    uint32_t file_rem = st->total_bytes - st->cons_pos;
    uint16_t avail = (uint16_t)(st->read_len - st->read_off);
    uint8_t ch = (st->channels == 0U) ? 2U : st->channels;
    if (ch > 2U) ch = 2U;
    size_t need = (st->qoa_frame_rem == 0U) ? (8U + 2U * 16U) : ((size_t)ch * 8U);
    if ((size_t)avail < need && (uint32_t)avail < file_rem) {
        return false;
    }
    return avail > 0U;
}

static bool deck_r1_stream_ready_s(emmc_stream_deck_t *d, uint8_t s, size_t chunk) {
    emmc_r1_str_st_t *st = &d->r1_str[s];
    if (d->active_codec == R1_CODEC_QOA) {
        return deck_qoa_stem_ready_s(d, s);
    }
    if (st->cons_pos >= st->total_bytes) {
        st->cons_pos = st->audio_start;
        if (d->active_codec == R1_CODEC_FLAC) {
            r1_flac_dec_reset(&d->codec_st.flac_dec[s]);
        } else if (d->active_codec == R1_CODEC_MP3) {
            r1_mp3_dec_init(&d->arena.mp3.dec);
            r1_mp3_resamp_init(&d->arena.mp3.resamp, d->arena.mp3.resamp.src_rate, st->channels);
            st->pcm_pos = 0U;
            st->pcm_len = 0U;
        } else if (d->active_codec == R1_CODEC_IMA) {
            st->pcm_pos = 0U;
            st->pcm_len = 0U;
        }
    }
    if (st->total_bytes <= st->cons_pos) return false;
    uint32_t file_rem = st->total_bytes - st->cons_pos;
    uint16_t avail = (uint16_t)(st->read_len - st->read_off);
    if (d->active_codec == R1_CODEC_WAV) {
        return ((size_t)avail >= 512U || (uint32_t)avail >= file_rem) && avail > 0U;
    }
    if (d->active_codec == R1_CODEC_IMA) {
        if (st->pcm_pos < st->pcm_len && (size_t)(st->pcm_len - st->pcm_pos) >= chunk) {
            return true;
        }
        size_t blk_align = (st->blk_align > 0U) ? st->blk_align : 512U;
        return ((size_t)avail >= blk_align || (uint32_t)avail >= file_rem) && avail > 0U;
    }
    if (d->active_codec == R1_CODEC_FLAC) {
        if (st->pcm_pos < st->pcm_len && (size_t)(st->pcm_len - st->pcm_pos) >= chunk) {
            return true;
        }
        return ((size_t)avail >= 3200U || (uint32_t)avail >= file_rem) && avail > 0U;
    }
    if (d->active_codec == R1_CODEC_MP3) {
        if (st->pcm_pos < st->pcm_len) {
            return true;
        }
        return ((size_t)avail >= 2048U || (uint32_t)avail >= file_rem) && avail > 0U;
    }
    return false;
}

static inline bool deck_qoa_batch80_ready(const emmc_stream_deck_t *d) {
    for (uint8_t s = 0U; s < 4U; s++) {
        const emmc_r1_str_st_t *st = &d->r1_str[s];
        if (st->qoa_slice_pos < st->qoa_slice_len) return false;
        if (st->channels != 2U || st->qoa_frame_rem < 80U) return false;
        if ((st->total_bytes - st->cons_pos) < 64U) return false;
        if ((uint16_t)(st->read_len - st->read_off) < 64U) return false;
        uint16_t ridx = (uint16_t)(st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
        if ((uint16_t)(EMMC_R1_QOA_RING_BYTES - ridx) < 64U) return false;
    }
    return true;
}

static __attribute__((noinline)) void deck_r1_produce_qoa4_m1_batch80(emmc_stream_deck_t *d,
                                                                      uint32_t head,
                                                                      uint32_t widx) {
    float *out_l = d->arena.qoa.out.m1.l;
    float *out_r = d->arena.qoa.out.m1.r;
    const float inv = 1.0f / 32768.0f;
    int16_t tmp_l[80], tmp_r[80];
    int32_t sum_l[80], sum_r[80];
    for (uint8_t s = 0U; s < 4U; s++) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        deck_r1_poll_emmc(d);
        emmc_r1_str_st_t *st = &d->r1_str[s];
        const uint8_t *src = d->arena.qoa.in_buf[s] +
                             (st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
        r1_qoa_decode_slices_ch(&d->codec_st.qoa_lms[s * 2U + 0U], src + 0U, 16U, 4U, tmp_l);
        r1_qoa_decode_slices_ch(&d->codec_st.qoa_lms[s * 2U + 1U], src + 8U, 16U, 4U, tmp_r);
        st->read_off = (uint16_t)(st->read_off + 64U);
        st->cons_pos += 64U;
        st->qoa_frame_rem = (uint16_t)(st->qoa_frame_rem - 80U);
        st->qoa_slice_pos = 0U;
        st->qoa_slice_len = 0U;
        if (s == 0U) {
            for (uint32_t i = 0U; i < 80U; i++) {
                sum_l[i] = tmp_l[i];
                sum_r[i] = tmp_r[i];
            }
        } else if (s == 3U) {
            for (uint32_t i = 0U; i < 80U; i++) {
                out_l[widx + i] = (float)(sum_l[i] + tmp_l[i]) * inv;
                out_r[widx + i] = (float)(sum_r[i] + tmp_r[i]) * inv;
            }
        } else {
            for (uint32_t i = 0U; i < 80U; i++) {
                sum_l[i] += tmp_l[i];
                sum_r[i] += tmp_r[i];
            }
        }
    }
    __DSB();
    d->ring_head = head + 80U;
}

static __attribute__((noinline)) void deck_r1_produce_qoa4_m2_batch80(emmc_stream_deck_t *d,
                                                                      uint32_t head,
                                                                      uint32_t widx) {
    int16_t (*out_m2)[8] = d->arena.qoa.out.m2;
    int16_t tmp_l[80], tmp_r[80];
    for (uint8_t s = 0U; s < 4U; s++) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        deck_r1_poll_emmc(d);
        emmc_r1_str_st_t *st = &d->r1_str[s];
        const uint8_t *src = d->arena.qoa.in_buf[s] +
                             (st->read_off & (EMMC_R1_QOA_RING_BYTES - 1U));
        r1_qoa_decode_slices_ch(&d->codec_st.qoa_lms[s * 2U + 0U], src + 0U, 16U, 4U, tmp_l);
        r1_qoa_decode_slices_ch(&d->codec_st.qoa_lms[s * 2U + 1U], src + 8U, 16U, 4U, tmp_r);
        st->read_off = (uint16_t)(st->read_off + 64U);
        st->cons_pos += 64U;
        st->qoa_frame_rem = (uint16_t)(st->qoa_frame_rem - 80U);
        st->qoa_slice_pos = 0U;
        st->qoa_slice_len = 0U;
        const uint8_t base = (uint8_t)(s * 2U);
        for (uint32_t i = 0U; i < 80U; i++) {
            out_m2[widx + i][base]      = tmp_l[i];
            out_m2[widx + i][base + 1U] = tmp_r[i];
        }
    }
    __DSB();
    d->ring_head = head + 80U;
}

static __attribute__((noinline)) void deck_r1_produce_qoa4_m1(emmc_stream_deck_t *d, uint32_t max_frames) {
    float *out_l = d->arena.qoa.out.m1.l;
    float *out_r = d->arena.qoa.out.m1.r;
    const uint32_t cap = EMMC_PCM_OUT_QOA_M1_FRAMES;
    const float inv = 1.0f / 32768.0f;
    uint32_t produced = 0U;
    while (produced < max_frames) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        uint32_t head = d->ring_head;
        uint32_t free_f = cap - (uint32_t)(head - d->ring_tail);
        if (free_f == 0U) break;
        uint32_t widx = head & (cap - 1U);
        uint32_t contig = cap - widx;
        if ((max_frames - produced) >= 80U && free_f >= 80U && contig >= 80U &&
            deck_qoa_batch80_ready(d)) {
            deck_r1_produce_qoa4_m1_batch80(d, head, widx);
            produced += 80U;
            continue;
        }
        if (!deck_qoa_stem_ready_s(d, 0U) || !deck_qoa_stem_ready_s(d, 1U) ||
            !deck_qoa_stem_ready_s(d, 2U) || !deck_qoa_stem_ready_s(d, 3U)) {
            break;
        }
        if (!deck_qoa_ensure_slice_s(d, 0U) || !deck_qoa_ensure_slice_s(d, 1U) ||
            !deck_qoa_ensure_slice_s(d, 2U) || !deck_qoa_ensure_slice_s(d, 3U)) {
            break;
        }
        uint32_t take = max_frames - produced;
        if (free_f < take) take = free_f;
        if (contig < take) take = contig;
        for (uint8_t s = 0U; s < 4U; s++) {
            uint32_t rem = (uint32_t)(d->r1_str[s].qoa_slice_len - d->r1_str[s].qoa_slice_pos);
            if (rem < take) take = rem;
        }
        if (take == 0U) break;
        const int16_t *s0l = d->arena.qoa.slice_buf[0] + d->r1_str[0].qoa_slice_pos;
        const int16_t *s0r = (d->r1_str[0].channels == 1U) ? s0l : (d->arena.qoa.slice_buf[1] + d->r1_str[0].qoa_slice_pos);
        const int16_t *s1l = d->arena.qoa.slice_buf[2] + d->r1_str[1].qoa_slice_pos;
        const int16_t *s1r = (d->r1_str[1].channels == 1U) ? s1l : (d->arena.qoa.slice_buf[3] + d->r1_str[1].qoa_slice_pos);
        const int16_t *s2l = d->arena.qoa.slice_buf[4] + d->r1_str[2].qoa_slice_pos;
        const int16_t *s2r = (d->r1_str[2].channels == 1U) ? s2l : (d->arena.qoa.slice_buf[5] + d->r1_str[2].qoa_slice_pos);
        const int16_t *s3l = d->arena.qoa.slice_buf[6] + d->r1_str[3].qoa_slice_pos;
        const int16_t *s3r = (d->r1_str[3].channels == 1U) ? s3l : (d->arena.qoa.slice_buf[7] + d->r1_str[3].qoa_slice_pos);
        for (uint32_t i = 0U; i < take; i++) {
            int32_t sl = (int32_t)s0l[i] + s1l[i] + s2l[i] + s3l[i];
            int32_t sr = (int32_t)s0r[i] + s1r[i] + s2r[i] + s3r[i];
            out_l[widx + i] = (float)sl * inv;
            out_r[widx + i] = (float)sr * inv;
        }
        for (uint8_t s = 0U; s < 4U; s++) {
            d->r1_str[s].qoa_slice_pos = (uint8_t)(d->r1_str[s].qoa_slice_pos + take);
        }
        __DSB();
        d->ring_head = head + take;
        produced += take;
    }
}

static __attribute__((noinline)) void deck_r1_produce_qoa4_m2(emmc_stream_deck_t *d, uint32_t max_frames) {
    int16_t (*out_m2)[8] = d->arena.qoa.out.m2;
    const uint32_t cap = EMMC_PCM_OUT_QOA_M2_FRAMES;
    uint32_t produced = 0U;
    while (produced < max_frames) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        uint32_t head = d->ring_head;
        uint32_t free_f = cap - (uint32_t)(head - d->ring_tail);
        if (free_f == 0U) break;
        uint32_t widx = head & (cap - 1U);
        uint32_t contig = cap - widx;
        if ((max_frames - produced) >= 80U && free_f >= 80U && contig >= 80U &&
            deck_qoa_batch80_ready(d)) {
            deck_r1_produce_qoa4_m2_batch80(d, head, widx);
            produced += 80U;
            continue;
        }
        if (!deck_qoa_stem_ready_s(d, 0U) || !deck_qoa_stem_ready_s(d, 1U) ||
            !deck_qoa_stem_ready_s(d, 2U) || !deck_qoa_stem_ready_s(d, 3U)) {
            break;
        }
        if (!deck_qoa_ensure_slice_s(d, 0U) || !deck_qoa_ensure_slice_s(d, 1U) ||
            !deck_qoa_ensure_slice_s(d, 2U) || !deck_qoa_ensure_slice_s(d, 3U)) {
            break;
        }
        uint32_t take = max_frames - produced;
        if (free_f < take) take = free_f;
        if (contig < take) take = contig;
        for (uint8_t s = 0U; s < 4U; s++) {
            uint32_t rem = (uint32_t)(d->r1_str[s].qoa_slice_len - d->r1_str[s].qoa_slice_pos);
            if (rem < take) take = rem;
        }
        if (take == 0U) break;
        for (uint8_t s = 0U; s < 4U; s++) {
            const uint8_t sp = d->r1_str[s].qoa_slice_pos;
            const uint8_t base = (uint8_t)(s * 2U);
            const int16_t *sl = d->arena.qoa.slice_buf[base] + sp;
            const int16_t *sr = (d->r1_str[s].channels == 1U) ? sl : (d->arena.qoa.slice_buf[base + 1U] + sp);
            for (uint32_t i = 0U; i < take; i++) {
                out_m2[widx + i][base]      = sl[i];
                out_m2[widx + i][base + 1U] = sr[i];
            }
            d->r1_str[s].qoa_slice_pos = (uint8_t)(sp + take);
        }
        __DSB();
        d->ring_head = head + take;
        produced += take;
    }
}

static __attribute__((noinline)) void deck_r1_produce_generic_m1(emmc_stream_deck_t *d, uint32_t max_frames) {
    float *out_l = NULL, *out_r = NULL;
    uint32_t cap = 0U;
    deck_r1_out_m1_ptrs(d, &out_l, &out_r, &cap);
    float tmp_l[64], tmp_r[64];
    const uint8_t nstr = (d->active_stream_count == 4U) ? 4U : 1U;
    uint32_t produced = 0U;
    while (produced < max_frames) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        uint32_t head = d->ring_head;
        uint32_t free_f = cap - (uint32_t)(head - d->ring_tail);
        if (free_f == 0U) break;
        uint32_t chunk = max_frames - produced;
        if (chunk > 64U) chunk = 64U;
        if (free_f < chunk) chunk = free_f;
        uint32_t widx = head & (cap - 1U);
        uint32_t contig = cap - widx;
        if (contig < chunk) chunk = contig;
        if (nstr == 4U) {
            if (!deck_r1_stream_ready_s(d, 0U, chunk) || !deck_r1_stream_ready_s(d, 1U, chunk) ||
                !deck_r1_stream_ready_s(d, 2U, chunk) || !deck_r1_stream_ready_s(d, 3U, chunk)) {
                break;
            }
            if (deck_r1_read_stream(d, 0U, &out_l[widx], &out_r[widx], chunk)) break;
            bool fail = false;
            for (uint8_t s = 1U; s < 4U; s++) {
                if (deck_r1_read_stream(d, s, tmp_l, tmp_r, chunk)) { fail = true; break; }
                for (uint32_t i = 0U; i < chunk; i++) {
                    out_l[widx + i] += tmp_l[i];
                    out_r[widx + i] += tmp_r[i];
                }
            }
            if (fail) break;
        } else {
            if (!deck_r1_stream_ready_s(d, 0U, chunk)) break;
            if (deck_r1_read_stream(d, 0U, &out_l[widx], &out_r[widx], chunk)) break;
        }
        __DSB();
        d->ring_head = head + chunk;
        produced += chunk;
    }
}

static __attribute__((noinline)) void deck_r1_produce_generic_m2(emmc_stream_deck_t *d, uint32_t max_frames) {
    if (d->active_stream_count != 4U) return;
    int16_t (*out_m2)[8] = NULL;
    uint32_t cap = 0U;
    deck_r1_out_m2_ptr(d, &out_m2, &cap);
    float tmp_l[64], tmp_r[64];
    uint32_t produced = 0U;
    while (produced < max_frames) {
        if (hal_audio_needs_fill()) {
            (void)hal_audio_service();
        }
        uint32_t head = d->ring_head;
        uint32_t free_f = cap - (uint32_t)(head - d->ring_tail);
        if (free_f == 0U) break;
        uint32_t chunk = max_frames - produced;
        if (chunk > 64U) chunk = 64U;
        if (free_f < chunk) chunk = free_f;
        uint32_t widx = head & (cap - 1U);
        uint32_t contig = cap - widx;
        if (contig < chunk) chunk = contig;
        if (!deck_r1_stream_ready_s(d, 0U, chunk) || !deck_r1_stream_ready_s(d, 1U, chunk) ||
            !deck_r1_stream_ready_s(d, 2U, chunk) || !deck_r1_stream_ready_s(d, 3U, chunk)) {
            break;
        }
        bool fail = false;
        for (uint8_t s = 0U; s < 4U; s++) {
            if (deck_r1_read_stream(d, s, tmp_l, tmp_r, chunk)) { fail = true; break; }
            const uint8_t base = (uint8_t)(s * 2U);
            for (uint32_t i = 0U; i < chunk; i++) {
                out_m2[widx + i][base]      = deck_f32_to_i16(tmp_l[i]);
                out_m2[widx + i][base + 1U] = deck_f32_to_i16(tmp_r[i]);
            }
        }
        if (fail) break;
        __DSB();
        d->ring_head = head + chunk;
        produced += chunk;
    }
}

static __attribute__((noinline)) void deck_r1_produce_pcm(emmc_stream_deck_t *d, uint32_t max_frames) {
    if (d->stem_only_mode) {
        if (d->active_stream_count != 4U) return;
        if (d->active_codec == R1_CODEC_QOA) {
            deck_r1_produce_qoa4_m2(d, max_frames);
        } else {
            deck_r1_produce_generic_m2(d, max_frames);
        }
    } else {
        if (d->active_codec == R1_CODEC_QOA && d->active_stream_count == 4U) {
            deck_r1_produce_qoa4_m1(d, max_frames);
        } else if (d->active_codec == R1_CODEC_MP3) {
            deck_r1_produce_mp3_m1(d, max_frames);
        } else {
            deck_r1_produce_generic_m1(d, max_frames);
        }
    }
}

static __attribute__((noinline)) bool deck_read_r1_unity_chunk(emmc_stream_deck_t *d, float *out_l, float *out_r, size_t n) {
    const bool is_mp3 = (d->active_codec == R1_CODEC_MP3);
    float *m1_l = NULL, *m1_r = NULL;
    uint32_t cap = EMMC_PCM_OUT_MP3_M1_FRAMES;
    if (!is_mp3) {
        deck_r1_out_m1_ptrs(d, &m1_l, &m1_r, &cap);
    }
    const float inv_i16 = 1.0f / 32768.0f;
    size_t pos = 0U;
    while (pos < n) {
#ifdef DUBSPECIAL_HOST_TEST
        if ((uint32_t)(d->ring_head - d->ring_tail) < (uint32_t)(n - pos)) {
            for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < (uint32_t)(n - pos); p++) {
                emmc_stream_deck_service_io(d);
            }
        }
#endif
        uint32_t tail = d->ring_tail;
        uint32_t avail = (uint32_t)(d->ring_head - tail);
        if (avail == 0U) {
            d->ring_starve_count++;
            d->repriming = true;
            d->starve_fade_in = true;
            break;
        }
#ifndef DUBSPECIAL_HOST_TEST
        const uint32_t reprime_thr = is_mp3 ? 128U : 256U;
        if (d->repriming && avail < reprime_thr) {
            break;
        }
#endif
        d->repriming = false;
        uint32_t take = (uint32_t)(n - pos);
        if (avail < take) take = avail;
        uint32_t ridx = tail & (cap - 1U);
        uint32_t contig = cap - ridx;
        if (contig < take) take = contig;
        if (is_mp3) {
            const int16_t (*mp)[2] = &d->arena.mp3.out_pcm[ridx];
            for (uint32_t i = 0U; i < take; i++) {
                out_l[pos + i] = (float)mp[i][0] * inv_i16;
                out_r[pos + i] = (float)mp[i][1] * inv_i16;
            }
        } else {
            memcpy(&out_l[pos], &m1_l[ridx], take * sizeof(float));
            memcpy(&out_r[pos], &m1_r[ridx], take * sizeof(float));
        }
        __DSB();
        d->ring_tail = tail + take;
        pos += take;
        if (d->song_frames > 0U) {
            uint32_t next_pf = d->played_frames + take;
            d->played_frames = (next_pf >= d->song_frames) ? (next_pf % d->song_frames) : next_pf;
        } else {
            d->played_frames += take;
        }
    }
    if (pos < n) {
        if (pos > 0U) {
            size_t fade = (pos < 16U) ? pos : 16U;
            float inv_f = 1.0f / (float)fade;
            for (size_t i = 0U; i < fade; i++) {
                float g = (float)(fade - 1U - i) * inv_f;
                out_l[pos - fade + i] *= g;
                out_r[pos - fade + i] *= g;
            }
        }
        size_t rem_b = (n - pos) * sizeof(float);
        dsp_zero_words(&out_l[pos], rem_b);
        dsp_zero_words(&out_r[pos], rem_b);
        return true;
    }
    if (d->starve_fade_in && pos > 0U) {
        size_t fade = (pos < 16U) ? pos : 16U;
        float inv_f = 1.0f / (float)fade;
        for (size_t i = 0U; i < fade; i++) {
            float g = (float)(i + 1U) * inv_f;
            out_l[i] *= g;
            out_r[i] *= g;
        }
        d->starve_fade_in = false;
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
    const float inv = 1.0f / 32768.0f;
    bool need_e = (echo_l != NULL && echo_r != NULL);
    bool clk_hit = false;
    bool starved = false;
    int16_t (*m2)[8] = NULL;
    uint32_t cap = 0U;
    deck_r1_out_m2_ptr(d, &m2, &cap);
    size_t pos = 0U;
    while (pos < n) {
#ifdef DUBSPECIAL_HOST_TEST
        if ((uint32_t)(d->ring_head - d->ring_tail) < (uint32_t)(n - pos)) {
            for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < (uint32_t)(n - pos); p++) {
                emmc_stream_deck_service_io(d);
            }
        }
#endif
        uint32_t tail = d->ring_tail;
        uint32_t avail = (uint32_t)(d->ring_head - tail);
        if (avail == 0U) {
            d->ring_starve_count++;
            d->repriming = true;
            starved = true;
            break;
        }
#ifndef DUBSPECIAL_HOST_TEST
        if (d->repriming && avail < 256U) {
            starved = true;
            break;
        }
#endif
        d->repriming = false;
        uint32_t take = (uint32_t)(n - pos);
        if (avail < take) take = avail;
        uint32_t ridx = tail & (cap - 1U);
        uint32_t contig = cap - ridx;
        if (contig < take) take = contig;
        float peak[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
        for (uint32_t i = 0U; i < take; i++) {
            const int16_t *fr = m2[ridx + i];
            float dl = 0.0f, dr = 0.0f, el = 0.0f, er = 0.0f;
            for (uint8_t s = 0U; s < 4U; s++) {
                float sl = (float)fr[s * 2U] * inv;
                float sr = (float)fr[s * 2U + 1U] * inv;
                cur_vol[s] += (tgt_vol[s] - cur_vol[s]) * gain_alpha;
                dl += sl * cur_vol[s];
                dr += sr * cur_vol[s];
                if (need_e) {
                    cur_echo_send[s] += (tgt_echo_send[s] - cur_echo_send[s]) * gain_alpha;
                    el += sl * cur_echo_send[s];
                    er += sr * cur_echo_send[s];
                    if (cur_echo_send[s] > 1e-5f && any_echo_out) *any_echo_out = true;
                }
                float al = (sl < 0.0f) ? -sl : sl;
                float ar = (sr < 0.0f) ? -sr : sr;
                if (al > peak[s]) peak[s] = al;
                if (ar > peak[s]) peak[s] = ar;
            }
            dry_l[pos + i] += dl;
            dry_r[pos + i] += dr;
            if (need_e) {
                echo_l[pos + i] += el;
                echo_r[pos + i] += er;
            }
        }
        for (uint8_t s = 0U; s < 4U; s++) {
            int32_t env = (int32_t)(peak[s] * 255.0f);
            if (env > 255) env = 255;
            d->cur_stem_env[s] = (uint8_t)env;
        }
        if (emit_clock && song->bpm_x100 > 0U) {
            d->r1_clk_acc += (uint32_t)song->bpm_x100 * take;
            while (d->r1_clk_acc >= 12000000U) {
                d->r1_clk_acc -= 12000000U;
                clk_hit = true;
            }
        }
        __DSB();
        d->ring_tail = tail + take;
        pos += take;
        if (d->song_frames > 0U) {
            uint32_t next_pf = d->played_frames + take;
            d->played_frames = (next_pf >= d->song_frames) ? (next_pf % d->song_frames) : next_pf;
        } else {
            d->played_frames += take;
        }
    }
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
        return deck_read_r1_unity_chunk(d, out_l, out_r, n);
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
