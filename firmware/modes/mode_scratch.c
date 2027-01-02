/*
 * (   (  ( dub+special )  )   ) — Mutually Exclusive Mode Scratch-Buffer Storage
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "mode_scratch.h"

#ifdef DUBSPECIAL_HOST_TEST
#include <stdio.h>
#include <stdlib.h>

static uint8_t  s_mode_scratch_owner = SP1_MODE_SCRATCH_TAG_NONE;
static uint32_t s_mode_scratch_depth = 0U;

void sp1_mode_scratch_acquire(uint8_t tag) {
    if (s_mode_scratch_depth != 0U && s_mode_scratch_owner != tag) {
        fprintf(stderr, "FATAL: sp1_mode_scratch aliasing conflict (owner=%u req=%u)\n",
                (unsigned)s_mode_scratch_owner, (unsigned)tag);
        abort();
    }
    s_mode_scratch_owner = tag;
    s_mode_scratch_depth++;
}

void sp1_mode_scratch_release(uint8_t tag) {
    if (s_mode_scratch_depth == 0U || s_mode_scratch_owner != tag) {
        fprintf(stderr, "FATAL: sp1_mode_scratch release mismatch (owner=%u req=%u depth=%u)\n",
                (unsigned)s_mode_scratch_owner, (unsigned)tag, (unsigned)s_mode_scratch_depth);
        abort();
    }
    s_mode_scratch_depth--;
    if (s_mode_scratch_depth == 0U) {
        s_mode_scratch_owner = SP1_MODE_SCRATCH_TAG_NONE;
    }
}
#endif

sp1_mode_scratch_t g_sp1_mode_scratch;
