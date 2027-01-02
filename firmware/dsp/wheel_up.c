/*
 * (   (  ( dub+special )  )   ) — Shared Wheel-Up & Come Again (Reggae Rewind) DSP
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "wheel_up.h"
#include "dsp_common.h"
#include <math.h>
#include <string.h>

#define WHEEL_UP_BRAKE_END    5760U  /* 0.12 s */
#define WHEEL_UP_THROW_END    26400U /* 0.55 s */
#define WHEEL_UP_FADE_START   88800U /* 1.85 s */
#define WHEEL_UP_FADE_LEN     7200U  /* 0.15 s */
#define WHEEL_UP_UNMUTE_STEP  (1.0f / 720.0f) /* ~15 ms @ 48 kHz */

/* Exact ITU-T G.711 u-law decode LUT in Flash .rodata (0 B SRAM) */
static const int16_t WHEEL_UP_ULAW_BIAS = 0x84;

static inline float wheel_up_decode_ulaw_byte(uint8_t u_val) {
    uint8_t u = (uint8_t)(~u_val);
    int32_t t = (int32_t)((((u & 0x0FU) << 3) + WHEEL_UP_ULAW_BIAS) << ((u & 0x70U) >> 4));
    t -= WHEEL_UP_ULAW_BIAS;
    if ((u & 0x80U) != 0U) t = -t;
    return (float)t * (1.0f / 32768.0f);
}

void wheel_up_init(wheel_up_t *w, float sample_rate_hz) {
    (void)sample_rate_hz;
    if (!w) return;
    memset(w, 0, sizeof(*w));
    w->unmute_fade = 1.0f;
    w->lfsr = 0x5A1C37E1UL;
}

void wheel_up_trigger(wheel_up_t *w, bool is_emmc_target) {
    if (!w) return;
    /* Keep captured ring[] / write_idx / captured_samples / has_audio frozen! */
    w->phase = (uint8_t)WHEEL_UP_SPINBACK;
    w->is_emmc_target = is_emmc_target;
    w->seek_request = false;
    w->drop_ready = false;
    w->phase_sample = 0U;
    w->read_pos = (float)((w->write_idx + WHEEL_UP_RING_SIZE - 1U) & WHEEL_UP_RING_MASK);
    w->vel = 1.0f;
    w->unmute_fade = 0.0f;
    w->lp_state = 0.0f;
    w->hp_state = 0.0f;
    w->synth_phase = 0.0f;
    w->chase_acc = 0.0f;
    w->chase_pos = 0U;
    w->cap_count = 0U;
    w->cap_acc = 0.0f;
}

void wheel_up_cancel(wheel_up_t *w) {
    if (!w) return;
    w->phase = (uint8_t)WHEEL_UP_IDLE;
    w->seek_request = false;
    w->drop_ready = false;
    w->phase_sample = 0U;
    w->unmute_fade = 0.0f;
}

__attribute__((noinline)) SP1_DSP_HOT void wheel_up_capture_block(wheel_up_t *w,
                                                      const float *in_l,
                                                      const float *in_r,
                                                      size_t n) {
    if (!w || !in_l || !in_r || n == 0U) return;
    if (w->phase != (uint8_t)WHEEL_UP_IDLE) return;

    float peak = 0.0f;
    for (size_t i = 0U; i < n; i += 4U) {
        float al = fabsf(in_l[i]);
        float ar = fabsf(in_r[i]);
        if (al > peak) peak = al;
        if (ar > peak) peak = ar;
    }
    if (peak <= 1e-4f) return; /* Freeze ring on pause or digital silence */

    uint32_t wr = w->write_idx;
    uint32_t cap_n = w->captured_samples;
    uint8_t cnt = w->cap_count;
    float acc = w->cap_acc;

    if (cnt == 0U && (n & 3U) == 0U) {
        for (size_t i = 0U; i < n; i += 4U) {
            float sum = (in_l[i] + in_r[i]) + (in_l[i + 1U] + in_r[i + 1U]) +
                        (in_l[i + 2U] + in_r[i + 2U]) + (in_l[i + 3U] + in_r[i + 3U]);
            w->ring[wr & WHEEL_UP_RING_MASK] = wheel_up_encode_ulaw(sum * 0.125f);
            wr++;
            if (cap_n < WHEEL_UP_RING_SIZE) {
                cap_n++;
            }
        }
    } else {
        for (size_t i = 0U; i < n; i++) {
            acc += (in_l[i] + in_r[i]);
            cnt++;
            if (cnt >= 4U) {
                w->ring[wr & WHEEL_UP_RING_MASK] = wheel_up_encode_ulaw(acc * 0.125f);
                wr++;
                if (cap_n < WHEEL_UP_RING_SIZE) {
                    cap_n++;
                }
                cnt = 0U;
                acc = 0.0f;
            }
        }
    }

    w->write_idx = wr & WHEEL_UP_RING_MASK;
    w->captured_samples = cap_n;
    if (cap_n >= WHEEL_UP_MIN_CAPTURED) {
        w->has_audio = true;
    }
    w->cap_count = cnt;
    w->cap_acc = acc;
}

__attribute__((noinline)) bool wheel_up_process_block(wheel_up_t *w,
                                                      float *out_mono,
                                                      float *echo_send_mono,
                                                      size_t n) {
    if (!w || !out_mono || !echo_send_mono || n == 0U) return false;
    if (w->phase == (uint8_t)WHEEL_UP_IDLE) {
        return false;
    }

    if (w->phase == (uint8_t)WHEEL_UP_DUB_AIR) {
        dsp_zero_words(out_mono, n * sizeof(float));
        dsp_zero_words(echo_send_mono, n * sizeof(float));
        w->phase_sample += (uint32_t)n;
        if (w->phase_sample >= WHEEL_UP_DUB_AIR_SAMPLES) {
            w->drop_ready = true;
            w->phase = (uint8_t)WHEEL_UP_IDLE;
            w->phase_sample = 0U;
            w->unmute_fade = 0.0f;
        }
        return false;
    }

    /* WHEEL_UP_SPINBACK (0..96,000 samples = 2.00 s @ 48 kHz; 24 kHz core + 2:1 linear upsample) */
    uint32_t ps = w->phase_sample;
    float vel = w->vel;
    float rpos = w->read_pos;
    float lp = w->lp_state;
    float hp = w->hp_state;
    float sp = w->synth_phase;
    float cacc = w->chase_acc;
    uint32_t lfsr = w->lfsr;
    const bool has_aud = w->has_audio;
    const float fmask = (float)WHEEL_UP_RING_SIZE;
    float prev_dry = (ps == 0U) ? 0.0f : out_mono[0]; /* refreshed below via hp/lp? Track locally */
    (void)prev_dry;
    float last_dry = w->cap_acc; /* Reuse idle cap_acc during spin-back for exact 24->48k continuity */
    if (ps == 0U) last_dry = 0.0f;

    size_t i = 0U;
    while (i < n) {
        if (ps >= WHEEL_UP_SPINBACK_SAMPLES) {
            out_mono[i] = 0.0f;
            echo_send_mono[i] = 0.0f;
            i++;
            continue;
        }

        float env = 1.0f;
        if (ps < WHEEL_UP_BRAKE_END) {
            /* Quick finger-grab brake: +1.0x -> -1.5x over 0.12 s */
            vel += (-5.0f / (float)WHEEL_UP_BRAKE_END);
        } else if (ps < WHEEL_UP_THROW_END) {
            /* Hard reverse throw peaking near -5.5x */
            vel += (-5.5f - vel) * 0.00048f;
        } else if (ps < WHEEL_UP_FADE_START) {
            /* Exponential platter spin-down toward -0.6x */
            vel += (-0.6f - vel) * 0.00011f;
        } else {
            /* Click-free fade-out 1.85..2.00 s while easing toward stop */
            vel += (0.0f - vel) * 0.00070f;
            env = (float)(WHEEL_UP_SPINBACK_SAMPLES - ps) * (1.0f / (float)WHEEL_UP_FADE_LEN);
            if (env < 0.0f) env = 0.0f;
        }

        float speed_norm = fabsf(vel) * (1.0f / 5.5f);
        if (speed_norm > 1.15f) speed_norm = 1.15f;

        /* Subtle vinyl / stylus hiss LFSR */
        lfsr = lfsr * 1664525U + 1013904223U;
        float noise = (float)(int32_t)(lfsr >> 8) * (1.0f / 8388608.0f) - 1.0f;

        float y;
        if (has_aud) {
            /* 12 kHz ring -> 24 kHz step is 0.5x per core sample */
            rpos += vel * 0.5f;
            if (rpos < 0.0f) rpos += fmask;
            else if (rpos >= fmask) rpos -= fmask;

            uint32_t idx0 = (uint32_t)rpos & WHEEL_UP_RING_MASK;
            uint32_t idx1 = (idx0 + 1U) & WHEEL_UP_RING_MASK;
            float frac = rpos - (float)(uint32_t)rpos;
            float s0 = wheel_up_decode_ulaw_byte(w->ring[idx0]);
            float s1 = wheel_up_decode_ulaw_byte(w->ring[idx1]);
            float raw = s0 + (s1 - s0) * frac;

            /* Subtle resonant vinyl/stylus texture */
            lp += (raw - lp) * (0.42f + 0.36f * speed_norm);
            float high = raw - lp;
            hp += (high - hp) * 0.34f;
            y = raw * 0.92f + hp * 0.24f + noise * (0.018f * speed_norm);
        } else {
            /* Cold-boot fallback: synthesized vinyl pull-up / stylus whoosh sweep */
            float freq_hz = 160.0f + 520.0f * speed_norm;
            sp += freq_hz * (1.0f / 24000.0f);
            if (sp >= 1.0f) sp -= 1.0f;
            float tone = fast_sin_turns(sp) * 0.28f + fast_sin_turns(sp * 2.0f) * 0.10f;
            lp += (noise - lp) * (0.12f + 0.45f * speed_norm);
            hp += (lp - hp) * 0.07f;
            float whoosh = (lp - hp) * (0.75f + 0.55f * speed_norm);
            y = (tone + whoosh) * (0.35f + 0.65f * speed_norm);
        }

        const float dry_cur = fast_softclip_cubic(y * env);
        const float dry_mid = 0.5f * (last_dry + dry_cur);
        out_mono[i] = dry_mid;
        echo_send_mono[i] = dry_mid * WHEEL_UP_ECHO_SEND_GAIN;
        if (i + 1U < n) {
            out_mono[i + 1U] = dry_cur;
            echo_send_mono[i + 1U] = dry_cur * WHEEL_UP_ECHO_SEND_GAIN;
            i += 2U;
        } else {
            i++;
        }
        last_dry = dry_cur;

        cacc += fabsf(vel) * (1.0f / 340.0f);
        ps += 2U;
    }

    w->cap_acc = (ps >= WHEEL_UP_SPINBACK_SAMPLES) ? 0.0f : last_dry;
    w->phase_sample = ps;
    w->vel = vel;
    w->read_pos = rpos;
    w->lp_state = lp;
    w->hp_state = hp;
    w->synth_phase = sp;
    w->chase_acc = cacc;
    w->chase_pos = (uint8_t)((uint32_t)cacc & 0xFFU);
    w->lfsr = lfsr;

    if (ps >= WHEEL_UP_SPINBACK_SAMPLES) {
        w->phase = (uint8_t)WHEEL_UP_DUB_AIR;
        w->phase_sample = 0U;
        if (w->is_emmc_target) {
            w->seek_request = true;
        }
    }
    return true;
}

void wheel_up_apply_unmute_fade(wheel_up_t *w, float *l, float *r, size_t n) {
    if (!w || !l || !r || n == 0U || w->unmute_fade >= 1.0f) return;
    float g = w->unmute_fade;
    for (size_t i = 0U; i < n; i++) {
        g += WHEEL_UP_UNMUTE_STEP;
        if (g >= 1.0f) {
            g = 1.0f;
            break;
        }
        l[i] *= g;
        r[i] *= g;
    }
    w->unmute_fade = g;
}
