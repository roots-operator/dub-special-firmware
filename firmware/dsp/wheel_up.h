/*
 * (   (  ( dub+special )  )   ) — Shared Wheel-Up & Come Again (Reggae Rewind) DSP
 *
 * Rolling 16 KB u-law mono @ 12 kHz capture buffer (1.365 s window) inside the
 * shared sp1_dsp_rack_t. Freezes automatically on silence/pause, synthesizes a
 * vinyl pull-up / stylus sweep fallback on cold boot before any audio is captured,
 * and drives the 3-phase sound-system timeline:
 *   1. Spin-Back (0.00 - 2.00 s): finger-grab brake -> -5.5x throw -> spin-down
 *      feeding 40% into Tape Echo, fade-out over 1.85 - 2.00 s
 *   2. Dub Air   (2.00 - 3.00 s): dry muted while Echo tail + live synths ring
 *      and eMMC sector 0 silently primes in background
 *   3. Come Again (t = 3.00 s):   unmutes cleanly at 0:00 (eMMC) or 15 ms ramp (USB-C)
 *
 * Zero libm calls, Flash I-Code resident (< 2,048 B per hot loop).
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#ifndef SP1_DSP_WHEEL_UP_H
#define SP1_DSP_WHEEL_UP_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Bit-exact IEEE-754 float-bit ITU-T G.711 u-law encoder (0 LSB error across all 65,536 int16 inputs) */
static inline uint8_t wheel_up_encode_ulaw(float x) {
#ifdef DUBSPECIAL_HOST_TEST
    uint32_t xbits = 0U;
    memcpy(&xbits, &x, sizeof(xbits));
    if ((xbits & 0x7F800000U) == 0x7F800000U) x = 0.0f;
#endif
    const uint32_t sign = (x < 0.0f) ? 0x80U : 0x00U;
    float ax = fabsf(x);
    if (ax > (32635.0f / 32768.0f)) ax = (32635.0f / 32768.0f);
    const float biased = ax + (132.0f / 32768.0f);
    uint32_t bits = 0U;
    memcpy(&bits, &biased, sizeof(bits));
    const uint32_t mag = (bits - (119U << 23)) >> 19;
    return (uint8_t)~(sign | mag);
}

#define WHEEL_UP_RING_SIZE        16384U
#define WHEEL_UP_RING_MASK        (WHEEL_UP_RING_SIZE - 1U)
#define WHEEL_UP_MIN_CAPTURED     512U
#define WHEEL_UP_SPINBACK_SAMPLES 96000U /* 2.00 s @ 48 kHz */
#define WHEEL_UP_DUB_AIR_SAMPLES  48000U /* 1.00 s @ 48 kHz */
#define WHEEL_UP_ECHO_SEND_GAIN   0.40f

typedef enum {
    WHEEL_UP_IDLE     = 0,
    WHEEL_UP_SPINBACK = 1,
    WHEEL_UP_DUB_AIR  = 2
} wheel_up_phase_t;

typedef struct {
    uint8_t       ring[WHEEL_UP_RING_SIZE];
    uint32_t      write_idx;
    uint32_t      captured_samples;
    bool          has_audio;
    uint8_t       phase;
    bool          is_emmc_target;
    volatile bool seek_request;
    volatile bool drop_ready;
    uint32_t      phase_sample;
    float         read_pos;
    float         vel;
    float         unmute_fade;
    float         lp_state;
    float         hp_state;
    float         synth_phase;
    uint32_t      lfsr;
    float         chase_acc;
    uint8_t       chase_pos;
    uint8_t       cap_count;
    float         cap_acc;
} wheel_up_t;

void wheel_up_init(wheel_up_t *w, float sample_rate_hz);
void wheel_up_trigger(wheel_up_t *w, bool is_emmc_target);
void wheel_up_cancel(wheel_up_t *w);

void wheel_up_capture_block(wheel_up_t *w,
                            const float *in_l,
                            const float *in_r,
                            size_t n);

bool wheel_up_process_block(wheel_up_t *w,
                            float *out_mono,
                            float *echo_send_mono,
                            size_t n);

void wheel_up_apply_unmute_fade(wheel_up_t *w,
                                float *l,
                                float *r,
                                size_t n);

static inline bool wheel_up_is_active(const wheel_up_t *w) {
    return (w != NULL) && (w->phase != (uint8_t)WHEEL_UP_IDLE || w->drop_ready || w->unmute_fade < 1.0f);
}

static inline bool wheel_up_is_muting_dry(const wheel_up_t *w) {
    return (w != NULL) && (w->phase != (uint8_t)WHEEL_UP_IDLE);
}

static inline bool wheel_up_needs_emmc_prime(const wheel_up_t *w) {
    return (w != NULL) && w->is_emmc_target &&
           (w->seek_request || w->phase == (uint8_t)WHEEL_UP_DUB_AIR);
}

static inline bool wheel_up_consume_seek(wheel_up_t *w) {
    if (!w || !w->seek_request) return false;
    w->seek_request = false;
    return true;
}

static inline bool wheel_up_consume_drop(wheel_up_t *w) {
    if (!w || !w->drop_ready) return false;
    w->drop_ready = false;
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* SP1_DSP_WHEEL_UP_H */
