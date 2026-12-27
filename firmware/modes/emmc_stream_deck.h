/*
 * (   (  ( dub+special )  )   ) — Shared eMMC SPSC Streaming Deck
 *
 * Reusable 8-slot (64 KB) lock-free SPSC eMMC ring buffer, album loader,
 * track selector, prebuffer, and unity 0 dB reader shared by Mode 1 (Preamp)
 * and Mode 2 (Stem Mixing Desk) inside union app_mode_arena_t (0 B net SRAM).
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_MODES_EMMC_STREAM_DECK_H
#define SP1_MODES_EMMC_STREAM_DECK_H

#include "emmc_stock_reader.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EMMC_DECK_RING_SLOTS 8U

typedef struct {
    emmc_album_t       album;
    uint8_t            sector_ring[EMMC_DECK_RING_SLOTS][EMMC_STOCK_SECTOR_SIZE] __attribute__((aligned(4)));
    emmc_sector_meta_t sector_meta[EMMC_DECK_RING_SLOTS];
    volatile uint32_t  ring_head;
    volatile uint32_t  ring_tail;

    uint32_t           song_idx;
    uint32_t           next_sector_rel;
    uint32_t           io_lba_8k;
    uint16_t           cur_frame;
    uint8_t            io_slot;
    bool               io_in_flight;
    bool               playing;
    bool               repriming;
    volatile uint32_t  ring_starve_count;
    uint8_t            cur_stem_env[4];
} emmc_stream_deck_t;

void emmc_stream_deck_init(emmc_stream_deck_t *d);
void emmc_stream_deck_reset_ring(emmc_stream_deck_t *d);
bool emmc_stream_deck_reload_album(emmc_stream_deck_t *d);
void emmc_stream_deck_select_song(emmc_stream_deck_t *d, uint32_t song_idx, bool auto_play);
/* Returns true if playing state actually changed. */
bool emmc_stream_deck_set_playing(emmc_stream_deck_t *d, bool play);
void emmc_stream_deck_service_io(emmc_stream_deck_t *d);

static inline bool emmc_stream_deck_is_active(const emmc_stream_deck_t *d) {
    return (d != NULL) && d->album.valid && d->playing;
}

/* Drains `n` stereo frames summed at exact 0 dB unity (integer accumulation).
 * Returns true if the eMMC ring starved during this block. */
bool emmc_stream_deck_read_unity(emmc_stream_deck_t *d,
                                 float *out_l,
                                 float *out_r,
                                 size_t n);

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_EMMC_STREAM_DECK_H */
