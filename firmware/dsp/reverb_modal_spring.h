/*
 * (   (  ( dub+special )  )   ) — 2-Coil Dispersive Dub Spring Tank & 46 Hz Super-Scoop
 *
 * Clean-room C11 spring tank optimized for Cortex-M4F Flash I-Code + 2 KB I-Cache:
 *  - Core @ 24 kHz (2:1 boxcar decimation + linear interpolation)
 *  - 4-stage dispersive allpass lattice (apG = 0.62) + 3-stage prime Schroeder diffuser (19/31/47)
 *  - 2-coil cross-coupled int16 Q2.14 spring delay loop (797 L / 1063 R @ 24 kHz = 33.2 / 44.3 ms)
 *    with 1-pole loop damping (~3.4 kHz LPF) & DC/sub-mud blocker (~180 Hz HPF)
 *  - 8 parallel metallic spring modal resonators (112..2551 Hz, 72/28 stereo spread) for shimmer
 *  - 46 Hz 18" Super-Scoop sub cabinet resonator + off-axis gyro stereo tilt
 *  - Compact struct state (<= 600 B) + exact 0.0f idle auto-sleep
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_DSP_REVERB_MODAL_SPRING_H
#define SP1_DSP_REVERB_MODAL_SPRING_H

#include "dsp_common.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MODAL_SPRING_NUM_MODES  8u
#define MODAL_SPRING_DIFF0_LEN  19u
#define MODAL_SPRING_DIFF1_LEN  31u
#define MODAL_SPRING_DIFF2_LEN  47u
#define MODAL_SPRING_TANK_L_LEN 797u   /* 33.2 ms @ 24 kHz */
#define MODAL_SPRING_TANK_R_LEN 1063u  /* 44.3 ms @ 24 kHz */

typedef struct {
    float sr24;
    bool active;
    float decay;
    float scoop;
    float tilt;
    float pending_slap;
    float last_slap_param;
    float last_decay;

    /* 4-stage dispersive allpass + 3-stage prime int16 Schroeder diffuser */
    float ap_state[4];
    int16_t diff_buf0[MODAL_SPRING_DIFF0_LEN];
    int16_t diff_buf1[MODAL_SPRING_DIFF1_LEN];
    int16_t diff_buf2[MODAL_SPRING_DIFF2_LEN];
    uint8_t diff_idx0;
    uint8_t diff_idx1;
    uint8_t diff_idx2;

    /* 2-coil cross-coupled spring tank loop state (delay lines live in static BSS) */
    uint16_t tank_idx_l;
    uint16_t tank_idx_r;
    uint16_t quiet_24k_samples;
    float tank_fb;
    float tank_lp_l;
    float tank_lp_r;
    float tank_hp_l;
    float tank_hp_r;
    float tank_prev_l;
    float tank_prev_r;

    /* 8 modal resonators + 46 Hz scoop */
    float m_y1[MODAL_SPRING_NUM_MODES];
    float m_y2[MODAL_SPRING_NUM_MODES];
    float c_mode[MODAL_SPRING_NUM_MODES];
    float r_sq[MODAL_SPRING_NUM_MODES];
    float in_scale[MODAL_SPRING_NUM_MODES];

    float scoop_y1;
    float scoop_y2;
    float c_scoop;
    float r_scoop_sq;
    float scoop_in_scale_base;

    /* 48 <-> 24 kHz 2:1 interpolation state */
    uint8_t phase_48k;
    float prev_y24_l;
    float prev_y24_r;
    float cur_y24_l;
    float cur_y24_r;
    bool asleep;
} reverb_modal_spring_t;

void reverb_modal_spring_init(reverb_modal_spring_t *r, float sample_rate_48k);
void reverb_modal_spring_reset(reverb_modal_spring_t *r);
void reverb_modal_spring_set_params(reverb_modal_spring_t *r,
                                    bool active,
                                    float decay,
                                    float scoop,
                                    float tilt);
void reverb_modal_spring_trigger_slap(reverb_modal_spring_t *r, float amount);
bool reverb_modal_spring_is_asleep(const reverb_modal_spring_t *r);

void reverb_modal_spring_process_block(reverb_modal_spring_t *r,
                                       const float *in_l,
                                       const float *in_r,
                                       float *out_l,
                                       float *out_r,
                                       size_t frames);

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_REVERB_MODAL_SPRING_H */
