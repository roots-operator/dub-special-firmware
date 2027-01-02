/*
 * (   (  ( dub+special )  )   ) — Strictly Sequential DSP Kernel Scratch Storage
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "dsp_scratch.h"

#ifdef DUBSPECIAL_HOST_TEST
#include <stdio.h>
#include <stdlib.h>

static uint8_t  s_dsp_scratch_owner = SP1_DSP_SCRATCH_TAG_NONE;
static uint32_t s_dsp_scratch_depth = 0U;

void sp1_dsp_scratch_acquire(uint8_t tag) {
    if (s_dsp_scratch_depth != 0U && s_dsp_scratch_owner != tag) {
        fprintf(stderr, "FATAL: sp1_dsp_scratch aliasing conflict (owner=%u req=%u)\n",
                (unsigned)s_dsp_scratch_owner, (unsigned)tag);
        abort();
    }
    s_dsp_scratch_owner = tag;
    s_dsp_scratch_depth++;
}

void sp1_dsp_scratch_release(uint8_t tag) {
    if (s_dsp_scratch_depth == 0U || s_dsp_scratch_owner != tag) {
        fprintf(stderr, "FATAL: sp1_dsp_scratch release mismatch (owner=%u req=%u depth=%u)\n",
                (unsigned)s_dsp_scratch_owner, (unsigned)tag, (unsigned)s_dsp_scratch_depth);
        abort();
    }
    s_dsp_scratch_depth--;
    if (s_dsp_scratch_depth == 0U) {
        s_dsp_scratch_owner = SP1_DSP_SCRATCH_TAG_NONE;
    }
}
#endif

sp1_dsp_scratch_t g_sp1_dsp_scratch;
