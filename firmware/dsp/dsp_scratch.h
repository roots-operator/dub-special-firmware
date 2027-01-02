/*
 * (   (  ( dub+special )  )   ) — Strictly Sequential DSP Kernel Scratch Union
 *
 * All DSP kernels run sequentially inside the audio callback and do not re-enter
 * each other. Unifying their temporary chunk arrays saves 4,352 B of static SRAM.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_SCRATCH_H
#define SP1_DSP_SCRATCH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_DSP_SCRATCH_CHUNK_48K 128U
#define SP1_DSP_SCRATCH_CHUNK_24K 64U

enum {
    SP1_DSP_SCRATCH_TAG_NONE   = 0U,
    SP1_DSP_SCRATCH_TAG_XOV    = 1U,
    SP1_DSP_SCRATCH_TAG_DELAY  = 2U,
    SP1_DSP_SCRATCH_TAG_PHASER = 3U,
    SP1_DSP_SCRATCH_TAG_SYNARE = 4U,
    SP1_DSP_SCRATCH_TAG_SIREN  = 5U,
    SP1_DSP_SCRATCH_TAG_PAD    = 6U,
    SP1_DSP_SCRATCH_TAG_SPRING = 7U
};

typedef union {
    struct {
        float tmp[SP1_DSP_SCRATCH_CHUNK_48K];
        float low_in[SP1_DSP_SCRATCH_CHUNK_48K];
    } xov;
    struct {
        float x24_l[SP1_DSP_SCRATCH_CHUNK_24K];
        float x24_r[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24_l[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24_r[SP1_DSP_SCRATCH_CHUNK_24K];
        float t2_l[SP1_DSP_SCRATCH_CHUNK_24K];
        float t2_r[SP1_DSP_SCRATCH_CHUNK_24K];
    } dly;
    struct {
        float in24[SP1_DSP_SCRATCH_CHUNK_24K];
        float out24[SP1_DSP_SCRATCH_CHUNK_24K];
    } phs;
    struct {
        float osc[SP1_DSP_SCRATCH_CHUNK_24K];
        float raw[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24[SP1_DSP_SCRATCH_CHUNK_24K];
    } syn;
    struct {
        float chunk[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24[SP1_DSP_SCRATCH_CHUNK_24K];
    } siren;
    struct {
        float sum_dry[SP1_DSP_SCRATCH_CHUNK_24K];
        float sum_echo[SP1_DSP_SCRATCH_CHUNK_24K];
        float sum_rev[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24_dry[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24_echo[SP1_DSP_SCRATCH_CHUNK_24K];
        float y24_rev[SP1_DSP_SCRATCH_CHUNK_24K];
    } pad;
    struct {
        float exc[SP1_DSP_SCRATCH_CHUNK_24K];
        float out_l[SP1_DSP_SCRATCH_CHUNK_24K];
        float out_r[SP1_DSP_SCRATCH_CHUNK_24K];
    } spr;
} sp1_dsp_scratch_t;

_Static_assert(sizeof(sp1_dsp_scratch_t) == 1536U, "sp1_dsp_scratch_t must be exactly 1536 B");

extern sp1_dsp_scratch_t g_sp1_dsp_scratch;

#ifdef DUBSPECIAL_HOST_TEST
void sp1_dsp_scratch_acquire(uint8_t tag);
void sp1_dsp_scratch_release(uint8_t tag);
#else
static inline void sp1_dsp_scratch_acquire(uint8_t tag) { (void)tag; }
static inline void sp1_dsp_scratch_release(uint8_t tag) { (void)tag; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_SCRATCH_H */
