/*
 * (   (  ( dub+special )  )   ) — Shared eMMC SPSC Streaming Deck
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#include "emmc_stream_deck.h"
#include "../bsp/bsp_sp1.h"
#include "../dsp/soft_clip.h"
#include <string.h>

void emmc_stream_deck_init(emmc_stream_deck_t *d) {
    if (!d) return;
    memset(d, 0, sizeof(*d));
}

static void emmc_stream_deck_commit_slot(emmc_stream_deck_t *d, uint8_t slot) {
    const emmc_song_info_t *song = &d->album.songs[d->song_idx];
    emmc_stock_parse_sector_meta(d->sector_ring[slot], &d->sector_meta[slot]);
    __DSB();
    d->ring_head++;
    d->next_sector_rel++;
    if (d->next_sector_rel >= song->length_sectors) {
        d->next_sector_rel = 0U; /* Seamless track loop */
    }
}

static void emmc_stream_deck_read_one_sync(emmc_stream_deck_t *d) {
    if (!d || !d->album.valid || d->album.num_songs == 0U || !hal_emmc_is_ready()) {
        return;
    }
    const emmc_song_info_t *song = &d->album.songs[d->song_idx];
    if (song->length_sectors == 0U) return;
    if ((uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_RING_SLOTS) {
        uint32_t lba_8k = song->offset_sector + d->next_sector_rel;
        uint8_t slot = (uint8_t)(d->ring_head & (EMMC_DECK_RING_SLOTS - 1U));
        if (hal_emmc_read_sector8k(lba_8k, d->sector_ring[slot])) {
            emmc_stream_deck_commit_slot(d, slot);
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
    d->next_sector_rel = 0U;
    d->repriming = false;
    memset(d->cur_stem_env, 0, sizeof(d->cur_stem_env));
    __DSB();
    __set_PRIMASK(primask);
}

bool emmc_stream_deck_reload_album(emmc_stream_deck_t *d) {
    if (!d) return false;
    emmc_stream_deck_reset_ring(d);
    d->playing = false;
    emmc_album_err_t err = EMMC_ALBUM_OK;
    bool ok = emmc_stock_load_album(&d->album, d->sector_ring[0], &err);
    emmc_stream_deck_reset_ring(d);
    if (ok && d->album.num_songs > 0U) {
        emmc_stream_deck_select_song(d, 0U, false);
    }
    return ok;
}

void emmc_stream_deck_select_song(emmc_stream_deck_t *d, uint32_t song_idx, bool auto_play) {
    if (!d || !d->album.valid || d->album.num_songs == 0U) return;
    d->playing = false;
    __DSB();
    d->song_idx = song_idx % d->album.num_songs;
    emmc_stream_deck_reset_ring(d);
    emmc_stream_deck_read_one_sync(d);
    if (auto_play) {
        /* Prebuffer up to 4 sectors (~28 ms) synchronously before enabling playback */
        for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 4U; p++) {
            emmc_stream_deck_read_one_sync(d);
        }
        d->playing = true;
        __DSB();
    }
}

bool emmc_stream_deck_set_playing(emmc_stream_deck_t *d, bool play) {
    if (!d) return false;
    if (!d->album.valid) {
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
        /* Prebuffer up to 4 sectors (~28 ms) synchronously before starting playback */
        for (uint32_t p = 0U; p < 4U && (uint32_t)(d->ring_head - d->ring_tail) < 4U; p++) {
            emmc_stream_deck_read_one_sync(d);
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
    if (!d || !d->album.valid || d->album.num_songs == 0U || !hal_emmc_is_ready()) {
        return;
    }
    const emmc_song_info_t *song = &d->album.songs[d->song_idx];
    if (song->length_sectors == 0U) return;

    if (d->io_in_flight) {
        hal_emmc_async_status_t st = hal_emmc_read_sector8k_async_poll();
        if (st == HAL_EMMC_ASYNC_BUSY) {
            return;
        }
        d->io_in_flight = false;
        if (st == HAL_EMMC_ASYNC_DONE) {
            emmc_stream_deck_commit_slot(d, d->io_slot);
        } else {
            /* Error recovery: synchronous CMD17/CMD18 fallback */
            if (hal_emmc_read_sector8k(d->io_lba_8k, d->sector_ring[d->io_slot])) {
                emmc_stream_deck_commit_slot(d, d->io_slot);
            }
        }
    }

    /* Lock-free SPSC producer: only main() advances ring_head.
     * Launch at most 1 background SPIM3 async sector read per poll. */
    if (!d->io_in_flight && (uint32_t)(d->ring_head - d->ring_tail) < EMMC_DECK_RING_SLOTS) {
        uint32_t lba_8k = song->offset_sector + d->next_sector_rel;
        uint8_t slot = (uint8_t)(d->ring_head & (EMMC_DECK_RING_SLOTS - 1U));
        if (hal_emmc_read_sector8k_async_start(lba_8k, d->sector_ring[slot])) {
            d->io_in_flight = true;
            d->io_slot = slot;
            d->io_lba_8k = lba_8k;
            if (hal_emmc_read_sector8k_async_poll() == HAL_EMMC_ASYNC_DONE) {
                d->io_in_flight = false;
                emmc_stream_deck_commit_slot(d, slot);
            }
        } else {
            emmc_stream_deck_read_one_sync(d);
        }
    }
}

__attribute__((noinline)) bool emmc_stream_deck_read_unity(emmc_stream_deck_t *d,
                                                           float *out_l,
                                                           float *out_r,
                                                           size_t n) {
    if (!d || !out_l || !out_r || n == 0U) return true;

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

        emmc_stock_unpack_unity_mix(d->sector_ring[slot],
                                    d->cur_frame,
                                    chunk,
                                    &out_l[pos],
                                    &out_r[pos]);

        d->cur_frame = (uint16_t)(d->cur_frame + chunk);
        pos += chunk;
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
