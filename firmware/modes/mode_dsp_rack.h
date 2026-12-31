/*
 * (   (  ( dub+special )  )   ) — Shared Resident DSP Rack
 *
 * Single resident instance shared across Mode 1 & Mode 2 so the 64 KB
 * Varispeed Echo Q2.14 ring buffer is never duplicated in 256 KB SRAM.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_MODES_DSP_RACK_H
#define SP1_MODES_DSP_RACK_H

#include "../dsp/delay_varispeed.h"
#include "../dsp/dsp_common.h"
#include "../dsp/pad_lickshot_bank.h"
#ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
#include "../dsp/reverb_modal_spring.h"
#endif
#include "../dsp/synth_njd_siren.h"
#include "../dsp/synth_synare3.h"
#include "../dsp/tpt_fx2.h"
#include "../dsp/wheel_up.h"

#ifdef __cplusplus
extern "C" {
#endif

/* DS-20 unified Mode 1 & Mode 2 Siren / Syndrum gain-staging constants */
#define SP1_SYNTH_SIREN_DRY_PLAY    0.38f
#define SP1_SYNTH_SIREN_DRY_PAUSED  0.58f
#define SP1_SYNTH_SYNARE_DRY_PLAY   0.42f
#define SP1_SYNTH_SYNARE_DRY_PAUSED 0.56f
#define SP1_SYNTH_SIREN_ECHO_M2     0.58f
#define SP1_SYNTH_SYNARE_ECHO_M2    0.46f
#define SP1_SYNTH_ECHO_M1           0.55f

typedef struct {
    delay_varispeed_t     echo;
#ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
    reverb_modal_spring_t reverb;
#endif
    synth_njd_siren_t     siren;
    synth_synare3_t       synare;
    tpt_fx2_t             fx2;
    pad_lickshot_bank_t   pads;
    wheel_up_t            wheel_up;
} sp1_dsp_rack_t;

static inline void sp1_dsp_rack_init(sp1_dsp_rack_t *rack) {
    if (!rack) return;
    delay_varispeed_init(&rack->echo, SP1_SAMPLE_RATE);
#ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
    reverb_modal_spring_init(&rack->reverb, SP1_SAMPLE_RATE);
#endif
    synth_njd_siren_init(&rack->siren, SP1_SAMPLE_RATE);
    synth_synare3_init(&rack->synare, SP1_SAMPLE_RATE);
    tpt_fx2_init(&rack->fx2, SP1_SAMPLE_RATE);
    pad_lickshot_bank_init(&rack->pads, SP1_SAMPLE_RATE);
    wheel_up_init(&rack->wheel_up, SP1_SAMPLE_RATE);
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_MODES_DSP_RACK_H */
