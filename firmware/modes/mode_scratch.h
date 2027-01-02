/*
 * (   (  ( dub+special )  )   ) — Mutually Exclusive Mode Scratch-Buffer Union
 *
 * Modes 1, 2, and 4 never execute concurrently in app_audio_cb().
 * Unifying their 128-frame scratch arrays saves 11,264 B of static SRAM.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_MODE_SCRATCH_H
#define SP1_MODES_MODE_SCRATCH_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_MODE_BLOCK_SCRATCH 128U

enum {
    SP1_MODE_SCRATCH_TAG_NONE = 0U,
    SP1_MODE_SCRATCH_TAG_M1   = 1U,
    SP1_MODE_SCRATCH_TAG_M2   = 2U,
    SP1_MODE_SCRATCH_TAG_M4   = 4U
};

typedef union {
    struct {
        float in_l[SP1_MODE_BLOCK_SCRATCH];
        float in_r[SP1_MODE_BLOCK_SCRATCH];
        float sir_dry[SP1_MODE_BLOCK_SCRATCH];
        float syn_dry[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_r[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_r[SP1_MODE_BLOCK_SCRATCH];
        float dry_buf_l[SP1_MODE_BLOCK_SCRATCH];
        float dry_buf_r[SP1_MODE_BLOCK_SCRATCH];
        float sub[SP1_MODE_BLOCK_SCRATCH];
        float bass[SP1_MODE_BLOCK_SCRATCH];
        float mid_l[SP1_MODE_BLOCK_SCRATCH];
        float mid_r[SP1_MODE_BLOCK_SCRATCH];
        float top_l[SP1_MODE_BLOCK_SCRATCH];
        float top_r[SP1_MODE_BLOCK_SCRATCH];
    } m4;
    struct {
        float sir_dry[SP1_MODE_BLOCK_SCRATCH];
        float syn_dry[SP1_MODE_BLOCK_SCRATCH];
        float pad_dry[SP1_MODE_BLOCK_SCRATCH];
        float pad_echo[SP1_MODE_BLOCK_SCRATCH];
        float usb_l[SP1_MODE_BLOCK_SCRATCH];
        float usb_r[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_r[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_r[SP1_MODE_BLOCK_SCRATCH];
        float phs_out_l[SP1_MODE_BLOCK_SCRATCH];
        float phs_out_r[SP1_MODE_BLOCK_SCRATCH];
    } m2;
    struct {
        float dry_l[SP1_MODE_BLOCK_SCRATCH];
        float dry_r[SP1_MODE_BLOCK_SCRATCH];
        float sir_dry[SP1_MODE_BLOCK_SCRATCH];
        float syn_dry[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_in_r[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_l[SP1_MODE_BLOCK_SCRATCH];
        float echo_out_r[SP1_MODE_BLOCK_SCRATCH];
        float phs_out_l[SP1_MODE_BLOCK_SCRATCH];
        float phs_out_r[SP1_MODE_BLOCK_SCRATCH];
    } m1;
} sp1_mode_scratch_t;

_Static_assert(sizeof(sp1_mode_scratch_t) == 8192U, "sp1_mode_scratch_t must be exactly 8192 B");

extern sp1_mode_scratch_t g_sp1_mode_scratch;

#ifdef DUBSPECIAL_HOST_TEST
void sp1_mode_scratch_acquire(uint8_t tag);
void sp1_mode_scratch_release(uint8_t tag);
#else
static inline void sp1_mode_scratch_acquire(uint8_t tag) { (void)tag; }
static inline void sp1_mode_scratch_release(uint8_t tag) { (void)tag; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_MODE_SCRATCH_H */
