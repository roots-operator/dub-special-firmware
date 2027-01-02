/*
 * (   (  ( dub+special )  )   ) — 2-Coil Dispersive Dub Spring Tank Implementation
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "reverb_modal_spring.h"
#include "dsp_scratch.h"
#include <math.h>
#include <string.h>

static const float SPRING_MODE_HZ[MODAL_SPRING_NUM_MODES] = {
    112.0f, 193.0f, 317.0f, 521.0f, 787.0f, 1151.0f, 1699.0f, 2551.0f
};

/* 2-coil cross-coupled Q2.14 spring tank delay lines (3,720 B BSS; single active mode) */
static int16_t s_spring_tank_l[MODAL_SPRING_TANK_L_LEN];
static int16_t s_spring_tank_r[MODAL_SPRING_TANK_R_LEN];

static void spring_update_decay_coeffs(reverb_modal_spring_t *r, float decay) {
    const float sr = r->sr24;
    const float decay_sec = 0.25f + decay * 1.45f;
    r->last_decay = decay;
    /* Feedback range [0.562 .. 0.919]: authentic lush Accutronics/dub spring RT60, guaranteed stable */
    r->tank_fb = 0.52f + decay * 0.42f;

    for (uint32_t m = 0u; m < MODAL_SPRING_NUM_MODES; m++) {
        const float w = (DSP_TWO_PI_F * SPRING_MODE_HZ[m]) / sr;
        const float sin_w = sinf(w);
        const float cos_w = cosf(w);
        const float m_sec = dsp_maxf(0.08f, decay_sec * (1.0f - (float)m * 0.088f));
        const float rad = expf(-3.0f / (m_sec * sr));
        const float one_minus_r = 1.0f - rad;
        const float peak_den = one_minus_r * sqrtf(one_minus_r * one_minus_r + 4.0f * rad * sin_w * sin_w);

        r->c_mode[m] = 2.0f * rad * cos_w;
        r->r_sq[m] = rad * rad;
        r->in_scale[m] = peak_den * 0.78f;
    }
}

static void spring_clear_tank_states(reverb_modal_spring_t *r) {
    memset(r->ap_state, 0, sizeof(r->ap_state));
    memset(r->diff_buf0, 0, sizeof(r->diff_buf0));
    memset(r->diff_buf1, 0, sizeof(r->diff_buf1));
    memset(r->diff_buf2, 0, sizeof(r->diff_buf2));
    memset(s_spring_tank_l, 0, sizeof(s_spring_tank_l));
    memset(s_spring_tank_r, 0, sizeof(s_spring_tank_r));
    r->diff_idx0 = 0u;
    r->diff_idx1 = 0u;
    r->diff_idx2 = 0u;
    r->tank_idx_l = 0u;
    r->tank_idx_r = 0u;
    r->quiet_24k_samples = (uint16_t)(MODAL_SPRING_TANK_R_LEN + 160u);
    r->tank_lp_l = 0.0f;
    r->tank_lp_r = 0.0f;
    r->tank_hp_l = 0.0f;
    r->tank_hp_r = 0.0f;
    r->tank_prev_l = 0.0f;
    r->tank_prev_r = 0.0f;
    memset(r->m_y1, 0, sizeof(r->m_y1));
    memset(r->m_y2, 0, sizeof(r->m_y2));
    r->scoop_y1 = 0.0f;
    r->scoop_y2 = 0.0f;
    r->prev_y24_l = 0.0f; r->prev_y24_r = 0.0f;
    r->cur_y24_l = 0.0f;  r->cur_y24_r = 0.0f;
}

void reverb_modal_spring_init(reverb_modal_spring_t *r, float sample_rate_48k) {
    memset(r, 0, sizeof(*r));
    const float sr48 = (sample_rate_48k > 1000.0f) ? sample_rate_48k : SP1_SAMPLE_RATE;
    r->sr24 = sr48 * 0.5f;
    r->active = true;
    r->decay = 0.62f;
    r->scoop = 0.45f;
    r->tilt = 0.0f;
    r->last_decay = -1.0f;

    const float w_scoop = (DSP_TWO_PI_F * 46.0f) / r->sr24;
    const float sin_scoop = sinf(w_scoop);
    const float r_scoop = expf(-3.0f / (0.12f * r->sr24));
    r->c_scoop = 2.0f * r_scoop * cosf(w_scoop);
    r->r_scoop_sq = r_scoop * r_scoop;
    const float one_minus_rs = 1.0f - r_scoop;
    const float scoop_den = one_minus_rs * sqrtf(one_minus_rs * one_minus_rs + 4.0f * r_scoop * sin_scoop * sin_scoop);
    r->scoop_in_scale_base = scoop_den * 1.45f;

    spring_update_decay_coeffs(r, r->decay);
    spring_clear_tank_states(r);
    r->asleep = true;
}

void reverb_modal_spring_reset(reverb_modal_spring_t *r) {
    spring_clear_tank_states(r);
    r->pending_slap = 0.0f;
    r->last_slap_param = 0.0f;
    r->phase_48k = 0u;
    r->asleep = true;
}

void reverb_modal_spring_set_params(reverb_modal_spring_t *r,
                                    bool active,
                                    float decay,
                                    float scoop,
                                    float tilt) {
    r->active = active;
    r->decay = dsp_clampf(decay, 0.1f, 0.95f);
    r->scoop = dsp_clampf(scoop, 0.0f, 1.0f);
    r->tilt = dsp_clampf(tilt, -1.0f, 1.0f);
    if (fabsf(r->decay - r->last_decay) > 1e-4f) {
        spring_update_decay_coeffs(r, r->decay);
    }
}

void reverb_modal_spring_trigger_slap(reverb_modal_spring_t *r, float amount) {
    const float amt = dsp_clampf(amount, 0.0f, 1.0f);
    if (amt > 0.05f) {
        if (amt > r->pending_slap) r->pending_slap = amt;
        r->quiet_24k_samples = 0u;
        r->asleep = false;
    }
}

bool reverb_modal_spring_is_asleep(const reverb_modal_spring_t *r) {
    return r->asleep;
}

SP1_INLINE float spring_schroeder_step(int16_t *buf, uint8_t len, uint8_t *idx, float x, float g) {
    const uint8_t i = *idx;
    const float z = (float)buf[i] * (1.0f / 16384.0f);
    const float y = -g * x + z;
    buf[i] = (int16_t)dsp_f32_to_i16(x + g * y, 16384.0f);
    uint8_t ni = (uint8_t)(i + 1u);
    if (ni >= len) ni = 0u;
    *idx = ni;
    return y;
}

static __attribute__((noinline)) void spring_step_24k(reverb_modal_spring_t *r,
                                                     float exc,
                                                     float gain_l,
                                                     float gain_r,
                                                     float scoop_in_scale,
                                                     float *out24_l,
                                                     float *out24_r) {
    if (r->pending_slap > 0.05f) {
        const float slap_amt = r->pending_slap;
        exc += 0.65f * slap_amt;
        for (uint32_t m = 0u; m < MODAL_SPRING_NUM_MODES; m++) {
            r->m_y1[m] += ((m & 1u) ? 1.0f : -1.0f) * 0.014f * slap_amt;
        }
        r->pending_slap = 0.0f;
    }

    /* 4-stage dispersive allpass lattice (apG = 0.62) for chirp/drip character */
    float d = exc;
    const float ap_g = 0.62f;
    for (int st = 0; st < 4; st++) {
        const float y = -ap_g * d + r->ap_state[st];
#ifdef DUBSPECIAL_HOST_TEST
        r->ap_state[st] = dsp_flush_denormalf(d + ap_g * y, 1e-18f);
#else
        r->ap_state[st] = d + ap_g * y;
#endif
        d = y;
    }

    /* 3-stage prime int16 Schroeder diffuser (19, 31, 47) */
    d = spring_schroeder_step(r->diff_buf0, MODAL_SPRING_DIFF0_LEN, &r->diff_idx0, d, 0.56f);
    d = spring_schroeder_step(r->diff_buf1, MODAL_SPRING_DIFF1_LEN, &r->diff_idx1, d, 0.52f);
    d = spring_schroeder_step(r->diff_buf2, MODAL_SPRING_DIFF2_LEN, &r->diff_idx2, d, 0.48f);

    /* 2-coil cross-coupled dub spring tank (797 L / 1063 R @ 24 kHz) */
    uint16_t il = r->tank_idx_l;
    uint16_t ir = r->tank_idx_r;
    const float tl = (float)s_spring_tank_l[il] * (1.0f / 16384.0f);
    const float tr = (float)s_spring_tank_r[ir] * (1.0f / 16384.0f);

    if (fabsf(exc) > 1e-7f || fabsf(tl) > 1e-5f || fabsf(tr) > 1e-5f) {
        r->quiet_24k_samples = 0u;
    } else if (r->quiet_24k_samples < 2048u) {
        r->quiet_24k_samples++;
    }

    /* Loop damping LPF (~3.8 kHz @ 24 kHz) + DC/sub-mud blocker HPF (~150 Hz @ 24 kHz) */
    r->tank_lp_l += (tl - r->tank_lp_l) * 0.54f;
    r->tank_lp_r += (tr - r->tank_lp_r) * 0.54f;
    float fl = 0.962f * (r->tank_hp_l + r->tank_lp_l - r->tank_prev_l);
    float fr = 0.962f * (r->tank_hp_r + r->tank_lp_r - r->tank_prev_r);
#ifdef DUBSPECIAL_HOST_TEST
    fl = dsp_flush_denormalf(fl, 1e-18f);
    fr = dsp_flush_denormalf(fr, 1e-18f);
#endif
    r->tank_prev_l = r->tank_lp_l;
    r->tank_prev_r = r->tank_lp_r;
    r->tank_hp_l = fl;
    r->tank_hp_r = fr;

    const float fb = r->tank_fb;
    const float wl = fast_tanh(d * 0.82f + (fl * 0.80f + fr * 0.20f) * fb);
    const float wr = fast_tanh(d * 0.82f + (fr * 0.80f - fl * 0.20f) * fb);
    s_spring_tank_l[il] = (int16_t)dsp_f32_to_i16(wl, 16384.0f);
    s_spring_tank_r[ir] = (int16_t)dsp_f32_to_i16(wr, 16384.0f);
    il = (uint16_t)(il + 1u);
    if (il >= MODAL_SPRING_TANK_L_LEN) il = 0u;
    ir = (uint16_t)(ir + 1u);
    if (ir >= MODAL_SPRING_TANK_R_LEN) ir = 0u;
    r->tank_idx_l = il;
    r->tank_idx_r = ir;

    /* 8 parallel metallic spring modes for subtle shimmer (72/28 stereo spread) */
    float even_sum = 0.0f;
    float odd_sum = 0.0f;
    for (uint32_t m = 0u; m < MODAL_SPRING_NUM_MODES; m += 2u) {
        const float ye = d * r->in_scale[m] + r->c_mode[m] * r->m_y1[m] - r->r_sq[m] * r->m_y2[m];
        r->m_y2[m] = r->m_y1[m];
#ifdef DUBSPECIAL_HOST_TEST
        r->m_y1[m] = dsp_flush_denormalf(ye, 1e-18f);
#else
        r->m_y1[m] = ye;
#endif
        even_sum += r->m_y1[m];

        const uint32_t mo = m + 1u;
        const float yo = d * r->in_scale[mo] + r->c_mode[mo] * r->m_y1[mo] - r->r_sq[mo] * r->m_y2[mo];
        r->m_y2[mo] = r->m_y1[mo];
#ifdef DUBSPECIAL_HOST_TEST
        r->m_y1[mo] = dsp_flush_denormalf(yo, 1e-18f);
#else
        r->m_y1[mo] = yo;
#endif
        odd_sum += r->m_y1[mo];
    }
    const float spr_l = 0.72f * even_sum + 0.28f * odd_sum;
    const float spr_r = 0.72f * odd_sum + 0.28f * even_sum;

    /* 46 Hz 18" Super-Scoop sub cabinet resonance */
    const float y_sc = exc * scoop_in_scale + r->c_scoop * r->scoop_y1 - r->r_scoop_sq * r->scoop_y2;
    r->scoop_y2 = r->scoop_y1;
#ifdef DUBSPECIAL_HOST_TEST
    r->scoop_y1 = dsp_flush_denormalf(y_sc, 1e-18f);
#else
    r->scoop_y1 = y_sc;
#endif

    const float raw_l = (fl * 1.05f + spr_l * 0.45f + r->scoop_y1 * 0.55f) * gain_l;
    const float raw_r = (fr * 1.05f + spr_r * 0.45f + r->scoop_y1 * 0.55f) * gain_r;

#ifdef DUBSPECIAL_HOST_TEST
    *out24_l = dsp_flush_denormalf(fast_tanh(raw_l * 0.9f), 1e-15f);
    *out24_r = dsp_flush_denormalf(fast_tanh(raw_r * 0.9f), 1e-15f);
#else
    *out24_l = fast_tanh(raw_l * 0.9f);
    *out24_r = fast_tanh(raw_r * 0.9f);
#endif
}

/* Chunked 64-sample 24 kHz spring core using shared sp1_dsp_scratch.spr */
static void spring_process_block_core(reverb_modal_spring_t *r,
                                      const float *in_l,
                                      const float *src_r,
                                      float *out_l,
                                      float *dst_r,
                                      float gain_l,
                                      float gain_r,
                                      float scoop_in_scale,
                                      size_t frames) {
    size_t i = 0u;
    if (r->phase_48k != 0u && i < frames) {
        out_l[i] = r->cur_y24_l;
        if (dst_r != out_l) dst_r[i] = r->cur_y24_r;
        r->phase_48k = 0u;
        i++;
    }

    sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_SPRING);
    float *exc_buf = g_sp1_dsp_scratch.spr.exc;
    float *y24_l   = g_sp1_dsp_scratch.spr.out_l;
    float *y24_r   = g_sp1_dsp_scratch.spr.out_r;

    while (i < frames) {
        size_t n24 = ((frames - i) + 1u) >> 1;
        if (n24 > SP1_DSP_SCRATCH_CHUNK_24K) n24 = SP1_DSP_SCRATCH_CHUNK_24K;

        if (!in_l) {
            dsp_zero_words(exc_buf, n24 * sizeof(float));
        } else if ((frames - i) >= n24 * 2u) {
            for (size_t k = 0u; k < n24; k++) {
                const size_t j = i + k * 2u;
#ifdef DUBSPECIAL_HOST_TEST
                const float r0l = dsp_isfinitef(in_l[j]) ? in_l[j] : 0.0f;
                const float r0r = dsp_isfinitef(src_r[j]) ? src_r[j] : 0.0f;
                const float r1l = dsp_isfinitef(in_l[j + 1u]) ? in_l[j + 1u] : 0.0f;
                const float r1r = dsp_isfinitef(src_r[j + 1u]) ? src_r[j + 1u] : 0.0f;
#else
                const float r0l = in_l[j], r0r = src_r[j];
                const float r1l = in_l[j + 1u], r1r = src_r[j + 1u];
#endif
                exc_buf[k] = 0.25f * (r0l + r0r + r1l + r1r);
            }
        } else {
            for (size_t k = 0u; k < n24; k++) {
                const size_t j = i + k * 2u;
                if (j + 1u < frames) {
                    exc_buf[k] = 0.25f * (in_l[j] + src_r[j] + in_l[j + 1u] + src_r[j + 1u]);
                } else {
                    exc_buf[k] = 0.5f * (in_l[j] + src_r[j]);
                }
            }
        }

        for (size_t k = 0u; k < n24; k++) {
            spring_step_24k(r, exc_buf[k], gain_l, gain_r, scoop_in_scale, &y24_l[k], &y24_r[k]);
        }

        float pl = r->cur_y24_l;
        float pr = r->cur_y24_r;
        for (size_t k = 0u; k < n24; k++) {
            const float cl = y24_l[k];
            const float cr = y24_r[k];
            float y0_l = 0.5f * (pl + cl);
            float y0_r = 0.5f * (pr + cr);
#ifdef DUBSPECIAL_HOST_TEST
            y0_l = dsp_flush_denormalf(y0_l, 1e-15f);
            y0_r = dsp_flush_denormalf(y0_r, 1e-15f);
#endif
            out_l[i] = y0_l;
            if (dst_r != out_l) dst_r[i] = y0_r;
            if (i + 1u < frames) {
#ifdef DUBSPECIAL_HOST_TEST
                out_l[i + 1u] = dsp_flush_denormalf(cl, 1e-15f);
                if (dst_r != out_l) dst_r[i + 1u] = dsp_flush_denormalf(cr, 1e-15f);
#else
                out_l[i + 1u] = cl;
                if (dst_r != out_l) dst_r[i + 1u] = cr;
#endif
                i += 2u;
            } else {
                r->phase_48k = 1u;
                i++;
            }
            pl = cl;
            pr = cr;
        }
        r->prev_y24_l = (n24 >= 2u) ? y24_l[n24 - 2u] : r->cur_y24_l;
        r->prev_y24_r = (n24 >= 2u) ? y24_r[n24 - 2u] : r->cur_y24_r;
        r->cur_y24_l = pl;
        r->cur_y24_r = pr;
    }
    sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_SPRING);
}

void reverb_modal_spring_process_block(reverb_modal_spring_t *r,
                                       const float *in_l,
                                       const float *in_r,
                                       float *out_l,
                                       float *out_r,
                                       size_t frames) {
    if (frames == 0u || !out_l) return;
    const float *src_r = in_r ? in_r : in_l;
    float *dst_r = out_r ? out_r : out_l;

    if (!r->active) {
        dsp_zero_words(out_l, frames * sizeof(float));
        if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
        return;
    }

    bool has_input = (r->pending_slap > 0.05f);
    if (!has_input && in_l) {
        for (size_t i = 0; i < frames; i++) {
#ifdef DUBSPECIAL_HOST_TEST
            const float sl = dsp_isfinitef(in_l[i]) ? in_l[i] : 0.0f;
            const float sr = dsp_isfinitef(src_r[i]) ? src_r[i] : 0.0f;
#else
            const float sl = in_l[i];
            const float sr = src_r[i];
#endif
            if (fabsf(sl) > 1e-9f || fabsf(sr) > 1e-9f) {
                has_input = true;
                break;
            }
        }
    }

    if (!has_input) {
        float state_energy = fabsf(r->scoop_y1) + fabsf(r->scoop_y2)
                           + fabsf(r->tank_hp_l) + fabsf(r->tank_hp_r)
                           + fabsf(r->tank_lp_l) + fabsf(r->tank_lp_r);
        for (uint32_t m = 0u; m < MODAL_SPRING_NUM_MODES; m++) {
            state_energy += fabsf(r->m_y1[m]) + fabsf(r->m_y2[m]);
        }
        for (int st = 0; st < 4; st++) {
            state_energy += fabsf(r->ap_state[st]);
        }
        if (state_energy < 1e-6f && r->quiet_24k_samples >= (uint16_t)(MODAL_SPRING_TANK_R_LEN + 128u)) {
            spring_clear_tank_states(r);
            r->asleep = true;
            dsp_zero_words(out_l, frames * sizeof(float));
            if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
            return;
        }
    }
    r->asleep = false;

    const float scoop_in_scale = r->scoop_in_scale_base * r->scoop;
    const float gain_l = dsp_maxf(0.25f, 1.0f - dsp_maxf(0.0f, r->tilt) * 0.65f);
    const float gain_r = dsp_maxf(0.25f, 1.0f - dsp_maxf(0.0f, -r->tilt) * 0.65f);

    spring_process_block_core(r, in_l, src_r, out_l, dst_r, gain_l, gain_r, scoop_in_scale, frames);
}
