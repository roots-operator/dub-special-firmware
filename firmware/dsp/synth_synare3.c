/*
 * (   (  ( dub+special )  )   ) — Engine B: Star Instruments Synare 3 Implementation
 *
 * Optimized for Cortex-M4F: 1x 48 kHz ZDF 4-pole ladder, hoisted block constants,
 * cached reciprocal coefficients, and zero-wait-state .ramfunc execution.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "synth_synare3.h"
#include "dsp_scratch.h"
#include <math.h>
#include <string.h>

const synare_mode_spec_t SYNARE_MODES[SYNARE_MODE_COUNT] = {
    { "DRUM",  SYNARE_MODE_DRUM,  0u, 2.6f, 0.15f, 1.00f, 1.0025f, 0.22f },
    { "LASER", SYNARE_MODE_LASER, 1u, 4.4f, 0.05f, 1.65f, 1.4980f, 0.22f },
    { "CYM",   SYNARE_MODE_CYM,   2u, 1.4f, 0.85f, 2.10f, 1.4700f, 0.45f },
    { "SUB",   SYNARE_MODE_SUB,   3u, 2.1f, 0.00f, 0.48f, 1.0000f, 0.00f },
};

typedef struct {
    float sr;
    float inv_sr;
    float thump_dec;
    float thump_lp_alpha;
    float click_dec;
    float dc_alpha;
    float lp_alpha;
    float hold_alpha;
    float wob_inc;
    float auto_fade_step;
} synare_block_cfg_t;

static inline void synare_prepare_block_cfg(const synth_synare3_t *s, synare_block_cfg_t *c) {
    c->sr             = s->sr_int;
    c->inv_sr         = s->inv_sr;
    c->thump_dec      = s->thump_dec;
    c->thump_lp_alpha = s->thump_lp_alpha;
    c->click_dec      = s->click_dec;
    c->dc_alpha       = s->dc_alpha;
    c->lp_alpha       = s->lp_alpha;
    c->hold_alpha     = s->hold_alpha;
    c->wob_inc        = s->wobble_rate * s->inv_sr;
    c->auto_fade_step = s->auto_fade_step;
}

#define SYNARE_SUBBLOCK_24K SP1_DSP_SCRATCH_CHUNK_24K

#define s_syn_osc (g_sp1_dsp_scratch.syn.osc)
#define s_syn_raw (g_sp1_dsp_scratch.syn.raw)
#define s_syn_y24 (g_sp1_dsp_scratch.syn.y24)

typedef struct {
    float dt0;
    float dt_step;
    float inv_dt0;
    float inv_dt_step;
    float g0;
    float g_step;
    float inv_den0;
    float inv_den_step;
} synare_ctrl_ramp_t;

static inline float fast_pow_u32(float base, size_t exp) {
    float acc = 1.0f;
    float b = base;
    size_t e = exp;
    while (e > 0u) {
        if ((e & 1u) != 0u) {
            acc *= b;
        }
        e >>= 1;
        if (e > 0u) {
            b *= b;
        }
    }
    return acc;
}

static __attribute__((noinline)) void synare_update_voice_chunk_ctrl(synare_voice_t *v,
                                                                     const synare_block_cfg_t *c,
                                                                     float wob_mult_pitch,
                                                                     float wob_mult_cut,
                                                                     size_t n,
                                                                     synare_ctrl_ramp_t *r) {
    float eff_wob_pitch0 = wob_mult_pitch;
    float eff_wob_cut0 = wob_mult_cut;
    float eff_wob_pitch1 = wob_mult_pitch;
    float eff_wob_cut1 = wob_mult_cut;
    if (v->lfo_depth > 0.001f) {
        const float lfo0 = fast_sin_turns(v->lfo_phase);
        eff_wob_pitch0 *= (1.0f + v->lfo_depth * 0.16f * lfo0);
        eff_wob_cut0   *= (1.0f + v->lfo_depth * 0.32f * lfo0);
        v->lfo_phase += v->lfo_rate * c->inv_sr * (float)n;
        if (v->lfo_phase >= 1.0f) v->lfo_phase -= (float)(int)v->lfo_phase;
        const float lfo1 = fast_sin_turns(v->lfo_phase);
        eff_wob_pitch1 *= (1.0f + v->lfo_depth * 0.16f * lfo1);
        eff_wob_cut1   *= (1.0f + v->lfo_depth * 0.32f * lfo1);
    }

    const float p_env0 = v->pitch_env;
    const float c_env0 = v->cut_env;
    const float p_env1 = p_env0 * fast_pow_u32(v->pitch_dec_coeff, n);
    const float c_env1 = c_env0 * fast_pow_u32(v->cut_dec_coeff, n);
    v->pitch_env = p_env1;
    v->cut_env = c_env1;

    const float freq0 = dsp_minf(c->sr * 0.42f,
                                 (v->base_hz + (v->start_hz - v->base_hz) * p_env0) * eff_wob_pitch0);
    const float freq1 = dsp_minf(c->sr * 0.42f,
                                 (v->base_hz + (v->start_hz - v->base_hz) * p_env1) * eff_wob_pitch1);
    const float dt0 = dsp_maxf(1e-6f, freq0 * c->inv_sr);
    const float dt1 = dsp_maxf(1e-6f, freq1 * c->inv_sr);

    float G0, inv_den0;
    if (v->last_tan_hz >= 0.0f) {
        G0 = v->cut_g;
        inv_den0 = v->cut_inv_den;
    } else {
        const float cut_lo = v->base_cut * 0.65f;
        const float cut_hz0 = dsp_clampf((cut_lo + (v->peak_cut - cut_lo) * c_env0) * eff_wob_cut0,
                                         65.0f, c->sr * 0.34f);
        const float g0 = fast_tan_small(DSP_PI_F * (cut_hz0 * c->inv_sr));
        G0 = g0 / (1.0f + g0);
        const float G0_2 = G0 * G0;
        const float G0_4 = G0_2 * G0_2;
        inv_den0 = 1.0f / (1.0f + v->res_k * G0_4);
    }

    const float cut_lo = v->base_cut * 0.65f;
    const float cut_hz1 = dsp_clampf((cut_lo + (v->peak_cut - cut_lo) * c_env1) * eff_wob_cut1,
                                     65.0f, c->sr * 0.34f);
    const float g1 = fast_tan_small(DSP_PI_F * (cut_hz1 * c->inv_sr));
    const float G1 = g1 / (1.0f + g1);
    const float G1_2 = G1 * G1;
    const float G1_3 = G1_2 * G1;
    const float G1_4 = G1_2 * G1_2;
    const float inv_den1 = 1.0f / (1.0f + v->res_k * G1_4);

    v->last_tan_hz = cut_hz1;
    v->cut_g = G1;
    v->cut_g2 = G1_2;
    v->cut_g3 = G1_3;
    v->cut_g4 = G1_4;
    v->cut_inv_den = inv_den1;

    const float inv_n = 1.0f / (float)n;
    const float inv_dt0 = 1.0f / dt0;
    const float inv_dt1 = 1.0f / dt1;
    r->dt0 = dt0;
    r->dt_step = (dt1 - dt0) * inv_n;
    r->inv_dt0 = inv_dt0;
    r->inv_dt_step = (inv_dt1 - inv_dt0) * inv_n;
    r->g0 = G0;
    r->g_step = (G1 - G0) * inv_n;
    r->inv_den0 = inv_den0;
    r->inv_den_step = (inv_den1 - inv_den0) * inv_n;
}

static __attribute__((noinline)) SP1_DSP_HOT void synare_osc_chunk(synare_voice_t *v,
                                                       uint32_t *seed,
                                                       const synare_block_cfg_t *c,
                                                       const synare_ctrl_ramp_t *r,
                                                       float *osc_out,
                                                       size_t n) {
    const float res_scale = 1.0f + 0.32f * v->res_k;
    const float mix_osc_gain = v->cym_mode ? 0.18f : dsp_maxf(0.22f, 1.0f - v->noise_gain * 0.55f);
    const float osc_scale = mix_osc_gain * res_scale;
    const float osc2_mix = v->osc2_mix;
    const float base_gain = (osc2_mix > 0.0f) ? 1.0f : osc_scale;
    const float dt_step = r->dt_step;
    const float inv_dt_step = r->inv_dt_step;
    const uint8_t wave_idx = v->wave_idx;

    float dt = r->dt0;
    float inv_dt = r->inv_dt0;
    float ph = v->phase;

    /* Pass 1: hoisted zero-branch primary oscillator loop */
    if (wave_idx == 0u) {
        for (size_t i = 0u; i < n; i++) {
            ph += dt;
            if (ph >= 1.0f) ph -= 1.0f;
            osc_out[i] = ((ph < 0.5f) ? (4.0f * ph - 1.0f) : (3.0f - 4.0f * ph)) * base_gain;
            dt += dt_step;
        }
    } else if (wave_idx == 1u) {
        for (size_t i = 0u; i < n; i++) {
            ph += dt;
            if (ph >= 1.0f) ph -= 1.0f;
            osc_out[i] = ((2.0f * ph - 1.0f) - dsp_poly_blep_inv(ph, dt, inv_dt)) * base_gain;
            dt += dt_step;
            inv_dt += inv_dt_step;
        }
    } else if (wave_idx == 2u) {
        for (size_t i = 0u; i < n; i++) {
            ph += dt;
            if (ph >= 1.0f) ph -= 1.0f;
            const float fall_ph = (ph >= 0.5f) ? (ph - 0.5f) : (ph + 0.5f);
            osc_out[i] = (((ph < 0.5f) ? 0.88f : -0.88f)
                        + 0.88f * (dsp_poly_blep_inv(ph, dt, inv_dt) - dsp_poly_blep_inv(fall_ph, dt, inv_dt)))
                        * base_gain;
            dt += dt_step;
            inv_dt += inv_dt_step;
        }
    } else {
        for (size_t i = 0u; i < n; i++) {
            ph += dt;
            if (ph >= 1.0f) ph -= 1.0f;
            osc_out[i] = fast_sin_turns(ph) * base_gain;
            dt += dt_step;
        }
    }
    v->phase = ph;

    /* Pass 2: optional secondary oscillator blend + osc_scale */
    if (osc2_mix > 0.0f) {
        const float osc2_ratio = v->osc2_ratio;
        const bool cym_mode = v->cym_mode;
        float dt2_base = r->dt0;
        float ph2 = v->phase2;
        if (cym_mode) {
            for (size_t i = 0u; i < n; i++) {
                const float dt2 = dt2_base * osc2_ratio;
                float o = osc_out[i];
                if (dt2 < 0.44f) {
                    ph2 += dt2;
                    if (ph2 >= 1.0f) ph2 -= 1.0f;
                    const float osc2 = (ph2 < 0.5f) ? 0.9f : -0.9f;
                    const float nyq_g = (dt2 > 0.38f) ? ((0.44f - dt2) * (1.0f / 0.06f)) : 1.0f;
                    o = o * (1.0f - osc2_mix * nyq_g) + osc2 * (osc2_mix * nyq_g);
                }
                osc_out[i] = o * osc_scale;
                dt2_base += dt_step;
            }
        } else {
            for (size_t i = 0u; i < n; i++) {
                const float dt2 = dt2_base * osc2_ratio;
                float o = osc_out[i];
                if (dt2 < 0.44f) {
                    ph2 += dt2;
                    if (ph2 >= 1.0f) ph2 -= 1.0f;
                    const float osc2 = (ph2 < 0.5f) ? (4.0f * ph2 - 1.0f) : (3.0f - 4.0f * ph2);
                    const float nyq_g = (dt2 > 0.38f) ? ((0.44f - dt2) * (1.0f / 0.06f)) : 1.0f;
                    o = o * (1.0f - osc2_mix * nyq_g) + osc2 * (osc2_mix * nyq_g);
                }
                osc_out[i] = o * osc_scale;
                dt2_base += dt_step;
            }
        }
        v->phase2 = ph2;
    }

    /* Pass 3: hoisted noise / click excitation */
    const float noise_gain = v->noise_gain;
    const bool has_noise = (v->noise_env > 1e-5f) && (noise_gain > 1e-5f);
    const bool has_click = (v->click_env > 1e-4f);
    if (has_noise || has_click) {
        uint32_t s_seed = *seed;
        const float noise_dec = v->noise_dec_coeff;
        const float click_dec = c->click_dec;
        const float ng_res = noise_gain * res_scale;
        float noise_env = v->noise_env;
        float click_env = v->click_env;

        if (has_noise && has_click) {
            for (size_t i = 0u; i < n; i++) {
                const float white = dsp_lcg_white(&s_seed);
                float ex = white * ng_res * noise_env;
                noise_env *= noise_dec;
                if (click_env > 1e-4f) {
                    ex += click_env * (0.65f + 0.35f * white) * res_scale;
                    click_env *= click_dec;
                }
                osc_out[i] += ex;
            }
        } else if (has_noise) {
            for (size_t i = 0u; i < n; i++) {
                osc_out[i] += dsp_lcg_white(&s_seed) * ng_res * noise_env;
                noise_env *= noise_dec;
            }
        } else {
            for (size_t i = 0u; i < n; i++) {
                if (click_env <= 1e-4f) break;
                const float white = dsp_lcg_white(&s_seed);
                osc_out[i] += click_env * (0.65f + 0.35f * white) * res_scale;
                click_env *= click_dec;
            }
        }

        *seed = s_seed;
        v->noise_env = noise_env;
        v->click_env = click_env;
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void synare_ladder_env_chunk(synare_voice_t *v,
                                                              const synare_block_cfg_t *c,
                                                              const synare_ctrl_ramp_t *r,
                                                              const float *sig_in,
                                                              float *accum,
                                                              bool overwrite,
                                                              size_t n) {
    float G = r->g0;
    const float g_step = r->g_step;
    float inv_den = r->inv_den0;
    const float inv_den_step = r->inv_den_step;
    const float res_k = v->res_k;
    float fade_step = v->fade_out_step;
    const float atk_inc = v->atk_inc;
    const float vca_peak = v->vca_peak;
    const float vca_dec = v->vca_dec_coeff;
    const float hold_alpha = c->hold_alpha;
    const float thump_lp_a = c->thump_lp_alpha;
    const float thump_dec = c->thump_dec;
    const float auto_fade_step = c->auto_fade_step;
    const bool hold_active = (v->hold && !v->releasing);
    bool atk_done = v->atk_done;

    float s0 = v->s0, s1 = v->s1, s2 = v->s2, s3 = v->s3;
    float vca_env = v->vca_env;
    float thump_env = v->thump_env;
    float thump_lp = v->thump_lp;
    float fade_gain = v->fade_out_gain;

    const float k_fb_in  = 0.85f;
    const float k_fb_out = 1.17647059f;
    const float k_comp   = 0.35f;
    const float k_gain   = 2.10f;
    const float k_thump  = 0.045f;

    size_t i = 0u;
    while (i < n && v->active) {
        size_t sub = n - i;
        if (sub > 16u) sub = 16u;
        const float Gc = G;
        const float G2 = Gc * Gc;
        const float G3 = G2 * Gc;
        const float id = inv_den;
        const size_t end = i + sub;

        for (; i < end; i++) {
            if (fade_step > 0.0f) {
                fade_gain -= fade_step;
                if (fade_gain <= 0.0f) {
                    v->active = false;
                    fade_gain = 0.0f;
                    break;
                }
            }

            const float x = sig_in[i];
            const float S = G3 * s0 + G2 * s1 + Gc * s2 + s3;
            const float fb_sat = fast_softclip_cubic(S * k_fb_in) * k_fb_out;
            const float u = fast_softclip_cubic((x - res_k * (fb_sat - k_comp * x)) * id);

            /* Exact 4-op TPT ladder pole update: v = (u - s)*G; y = v + s; s = y + v */
            float lv, ly;
            lv = (u  - s0) * Gc; ly = lv + s0; s0 = ly + lv;
            lv = (ly - s1) * Gc; ly = lv + s1; s1 = ly + lv;
            lv = (ly - s2) * Gc; ly = lv + s2; s2 = ly + lv;
            lv = (ly - s3) * Gc; ly = lv + s3; s3 = ly + lv;

            if (!atk_done) {
                vca_env += atk_inc;
                if (vca_env >= vca_peak) {
                    vca_env = vca_peak;
                    atk_done = true;
                }
            } else if (hold_active) {
                vca_env += (vca_peak * 0.90f - vca_env) * hold_alpha;
            } else {
                vca_env *= vca_dec;
            }

            thump_lp += (thump_env - thump_lp) * thump_lp_a;
            thump_env *= thump_dec;

            const float out = (ly * k_gain * vca_env + thump_lp * k_thump) * fade_gain;
#ifdef DUBSPECIAL_HOST_TEST
            const float f_out = dsp_isfinitef(out) ? out : 0.0f;
            accum[i] = overwrite ? f_out : (accum[i] + f_out);
#else
            accum[i] = overwrite ? out : (accum[i] + out);
#endif

            /* Trigger smooth 3 ms fade-out at -70 dB instead of pinning CPU until -120 dB */
            if (atk_done && !v->hold && fade_step == 0.0f && vca_env < 3.0e-4f && thump_lp < 5.0e-4f) {
                fade_step = auto_fade_step;
            }
        }
        G += g_step * (float)sub;
        inv_den += inv_den_step * (float)sub;
    }

    if (overwrite && i < n) {
        dsp_zero_words(accum + i, (n - i) * sizeof(float));
    }

    v->atk_done = atk_done;
    v->s0 = s0; v->s1 = s1; v->s2 = s2; v->s3 = s3;
    v->vca_env = vca_env;
    v->thump_env = thump_env;
    v->thump_lp = thump_lp;
    v->fade_out_gain = fade_gain;
    v->fade_out_step = fade_step;
}

static __attribute__((noinline)) SP1_DSP_HOT void synare_ladder_vca_chunk(synare_voice_t *v,
                                                              const synare_block_cfg_t *c,
                                                              const synare_ctrl_ramp_t *r,
                                                              const float *sig_in,
                                                              float *accum,
                                                              bool overwrite,
                                                              size_t n) {
    const bool hold_active = (v->hold && !v->releasing);

    /* Zero-spill steady-decay fast path (attack done, not held/fading, thump < -93 dB) */
    if (v->atk_done && !hold_active && v->fade_out_step == 0.0f &&
        v->thump_lp < 5.0e-4f && v->thump_env < 5.0e-4f) {
        float G = r->g0;
        const float g_step = r->g_step;
        float inv_den = r->inv_den0;
        const float inv_den_step = r->inv_den_step;
        const float res_k = v->res_k;
        const float vca_dec = v->vca_dec_coeff;
        float s0 = v->s0, s1 = v->s1, s2 = v->s2, s3 = v->s3;
        float vca_env = v->vca_env;

        const float k_fb_in  = 0.85f;
        const float k_fb_out = 1.17647059f;
        const float k_comp   = 0.35f;
        const float k_gain   = 2.10f;

        size_t i = 0u;
        while (i < n) {
            size_t sub = n - i;
            if (sub > 16u) sub = 16u;
            const float Gc = G;
            const float G2 = Gc * Gc;
            const float G3 = G2 * Gc;
            const float id = inv_den;
            const size_t end = i + sub;

            for (; i < end; i++) {
                const float x = sig_in[i];
                const float S = G3 * s0 + G2 * s1 + Gc * s2 + s3;
                const float fb_sat = fast_softclip_cubic(S * k_fb_in) * k_fb_out;
                const float u = fast_softclip_cubic((x - res_k * (fb_sat - k_comp * x)) * id);

                float lv, ly;
                lv = (u  - s0) * Gc; ly = lv + s0; s0 = ly + lv;
                lv = (ly - s1) * Gc; ly = lv + s1; s1 = ly + lv;
                lv = (ly - s2) * Gc; ly = lv + s2; s2 = ly + lv;
                lv = (ly - s3) * Gc; ly = lv + s3; s3 = ly + lv;

                vca_env *= vca_dec;
                const float out = ly * k_gain * vca_env;
#ifdef DUBSPECIAL_HOST_TEST
                const float f_out = dsp_isfinitef(out) ? out : 0.0f;
                accum[i] = overwrite ? f_out : (accum[i] + f_out);
#else
                accum[i] = overwrite ? out : (accum[i] + out);
#endif
            }
            G += g_step * (float)sub;
            inv_den += inv_den_step * (float)sub;
        }
        if (!v->hold && vca_env < 3.0e-4f) {
            v->fade_out_step = c->auto_fade_step;
        }
        v->s0 = s0; v->s1 = s1; v->s2 = s2; v->s3 = s3;
        v->vca_env = vca_env;
        v->thump_env = 0.0f;
        v->thump_lp = 0.0f;
        return;
    }

    synare_ladder_env_chunk(v, c, r, sig_in, accum, overwrite, n);
}

static __attribute__((noinline)) SP1_DSP_HOT void synare_post_chunk(synth_synare3_t *s,
                                                        const synare_block_cfg_t *c,
                                                        const float *raw_in,
                                                        float *y24_out,
                                                        size_t n24) {
    float lp_state = s->lp_state;
    float dc_out = s->dc_prev_out;
    float dc_in = s->dc_prev_in;
    const float lp_alpha = c->lp_alpha;
    const float dc_alpha = c->dc_alpha;

    for (size_t i = 0u; i < n24; i++) {
        lp_state += (raw_in[i] - lp_state) * lp_alpha;
        dc_out = dc_alpha * (dc_out + lp_state - dc_in);
        dc_in = lp_state;

        float y = 0.94f * fast_softclip_cubic(dc_out * 1.06382979f);
#ifdef DUBSPECIAL_HOST_TEST
        y = dsp_flush_denormalf(y, 1e-15f);
        lp_state = dsp_flush_denormalf(lp_state, 1e-15f);
        dc_out = dsp_flush_denormalf(dc_out, 1e-15f);
        dc_in = dsp_flush_denormalf(dc_in, 1e-15f);
#endif
        y24_out[i] = y;
    }
    s->lp_state = lp_state;
    s->dc_prev_out = dc_out;
    s->dc_prev_in = dc_in;
}

static __attribute__((noinline)) SP1_DSP_HOT void synare_upsample_chunk(synth_synare3_t *s,
                                                            const float *y24,
                                                            float *dry_out,
                                                            float *rev_out,
                                                            size_t *io_offset,
                                                            size_t frames,
                                                            size_t n24) {
    size_t offset = *io_offset;
    const size_t start_off = offset;
    float prev = s->up_prev;

    if (dry_out && !rev_out && (frames - offset) >= n24 * 2u) {
        for (size_t k = 0u; k < n24; k++) {
            const float y = y24[k];
            dry_out[offset]      = 0.5f * (prev + y);
            dry_out[offset + 1u] = y;
            offset += 2u;
            prev = y;
        }
        s->up_prev = prev;
        *io_offset = offset;
        return;
    }

    for (size_t k = 0u; k < n24; k++) {
        const float y = y24[k];
        const float mid = 0.5f * (prev + y);
        if (dry_out) {
            dry_out[offset] = mid;
        } else if (rev_out) {
            float r = biquad_process(&s->rev_send_lpf, mid);
#ifdef DUBSPECIAL_HOST_TEST
            r = dsp_flush_denormalf(r, 1e-15f);
#endif
            rev_out[offset] = r;
        }
        if (offset + 1u < frames) {
            if (dry_out) {
                dry_out[offset + 1u] = y;
            } else if (rev_out) {
                float r = biquad_process(&s->rev_send_lpf, y);
#ifdef DUBSPECIAL_HOST_TEST
                r = dsp_flush_denormalf(r, 1e-15f);
#endif
                rev_out[offset + 1u] = r;
            }
            offset += 2u;
        } else {
            s->up_phase = 1u;
            offset++;
        }
        prev = y;
    }

    if (rev_out && dry_out) {
        for (size_t j = start_off; j < offset; j++) {
            float r = biquad_process(&s->rev_send_lpf, dry_out[j]);
#ifdef DUBSPECIAL_HOST_TEST
            r = dsp_flush_denormalf(r, 1e-15f);
#endif
            rev_out[j] = r;
        }
    }

    s->up_prev = prev;
    *io_offset = offset;
}

static void synare_process_block_core(synth_synare3_t *s,
                                      const synare_block_cfg_t *c,
                                      float *dry_out,
                                      float *rev_out,
                                      size_t frames) {
    synare_voice_t *v0 = &s->voices[0];
    synare_voice_t *v1 = &s->voices[1];
    size_t offset = 0u;

    /* Align odd trailing phase from previous block */
    if (s->up_phase != 0u && offset < frames) {
        const float y = s->up_prev;
        if (dry_out) dry_out[offset] = y;
        if (rev_out) {
            float r = biquad_process(&s->rev_send_lpf, y);
#ifdef DUBSPECIAL_HOST_TEST
            r = dsp_flush_denormalf(r, 1e-15f);
#endif
            rev_out[offset] = r;
        }
        s->up_phase = 0u;
        offset++;
    }

    while (offset < frames) {
        if (!v0->active && !v1->active &&
            fabsf(s->dc_prev_out) < 1e-7f && fabsf(s->lp_state) < 1e-7f &&
            fabsf(s->up_prev) < 1e-7f) {
            s->dc_prev_in = 0.0f;
            s->dc_prev_out = 0.0f;
            s->lp_state = 0.0f;
            s->up_prev = 0.0f;
            s->up_phase = 0u;
            biquad_reset(&s->rev_send_lpf);
            s->asleep = true;
            if (dry_out) dsp_zero_words(dry_out + offset, (frames - offset) * sizeof(float));
            if (rev_out) dsp_zero_words(rev_out + offset, (frames - offset) * sizeof(float));
            return;
        }
        s->asleep = false;

        size_t n24 = ((frames - offset) + 1u) >> 1;
        if (n24 > SYNARE_SUBBLOCK_24K) n24 = SYNARE_SUBBLOCK_24K;

        float wob_mult_pitch = 1.0f;
        float wob_mult_cut = 1.0f;
        if (s->wobble_depth > 0.001f) {
            s->wobble_phase += c->wob_inc * (float)n24;
            if (s->wobble_phase >= 1.0f) s->wobble_phase -= (float)(int)s->wobble_phase;
            const float w_sin = fast_sin_turns(s->wobble_phase);
            wob_mult_pitch = 1.0f + s->wobble_depth * 0.12f * w_sin;
            wob_mult_cut = 1.0f + s->wobble_depth * 0.45f * w_sin;
        }

        sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_SYNARE);
        bool wrote = false;
        if (v0->active) {
            synare_ctrl_ramp_t ramp;
            synare_update_voice_chunk_ctrl(v0, c, wob_mult_pitch, wob_mult_cut, n24, &ramp);
            synare_osc_chunk(v0, &s->seed, c, &ramp, s_syn_osc, n24);
            synare_ladder_vca_chunk(v0, c, &ramp, s_syn_osc, s_syn_raw, true, n24);
            wrote = true;
        }
        if (v1->active) {
            synare_ctrl_ramp_t ramp;
            synare_update_voice_chunk_ctrl(v1, c, wob_mult_pitch, wob_mult_cut, n24, &ramp);
            synare_osc_chunk(v1, &s->seed, c, &ramp, s_syn_osc, n24);
            synare_ladder_vca_chunk(v1, c, &ramp, s_syn_osc, s_syn_raw, !wrote, n24);
            wrote = true;
        }
        if (!wrote) {
            dsp_zero_words(s_syn_raw, n24 * sizeof(float));
        }

        synare_post_chunk(s, c, s_syn_raw, s_syn_y24, n24);
        synare_upsample_chunk(s, s_syn_y24, dry_out, rev_out, &offset, frames, n24);
        sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_SYNARE);
    }
}

void synth_synare3_init(synth_synare3_t *s, float sample_rate) {
    memset(s, 0, sizeof(*s));
    s->sr = (sample_rate > 1000.0f) ? sample_rate : SP1_SAMPLE_RATE;
    s->sr_int = (s->sr >= 32000.0f) ? (s->sr * 0.5f) : s->sr;
    const float sr_i = s->sr_int;
    const float inv_sr = 1.0f / sr_i;
    const float thump_tau = 0.018f * sr_i;
    const float thump_w = DSP_TWO_PI_F * 58.0f;
    const float click_tau = 0.0015f * sr_i;
    const float lp_w = DSP_TWO_PI_F * 8800.0f;
    s->inv_sr         = inv_sr;
    s->thump_dec      = thump_tau / (thump_tau + 1.0f);
    s->thump_lp_alpha = thump_w / (sr_i + thump_w);
    s->click_dec      = click_tau / (click_tau + 1.0f);
    s->dc_alpha       = 1.0f / (1.0f + (DSP_TWO_PI_F * 18.0f) * inv_sr);
    s->lp_alpha       = lp_w / (sr_i + lp_w);
    s->hold_alpha     = inv_sr * (1.0f / 0.14f);
    s->auto_fade_step = 1.0f / dsp_maxf(1.0f, 0.003f * sr_i);
    s->seed = 0x51a9e3u;
    s->wobble_rate = 6.5f;
    s->up_prev = 0.0f;
    s->up_phase = 0u;
    biquad_init(&s->rev_send_lpf);
    biquad_set_butterworth_lpf(&s->rev_send_lpf, 2800.0f, s->sr);
    s->asleep = true;
}

void synth_synare3_reset(synth_synare3_t *s) {
    memset(s->voices, 0, sizeof(s->voices));
    s->cur_voice_idx = 0u;
    s->wobble_phase = 0.0f;
    s->dc_prev_in = 0.0f;
    s->dc_prev_out = 0.0f;
    s->lp_state = 0.0f;
    s->up_prev = 0.0f;
    s->up_phase = 0u;
    biquad_reset(&s->rev_send_lpf);
    s->asleep = true;
}

void synth_synare3_strike_norm(synth_synare3_t *s,
                               uint8_t mode_id,
                               float tune_norm,
                               float sweep_norm,
                               float decay_norm,
                               float noise_norm,
                               float filter_norm,
                               float res_norm,
                               float velocity,
                               bool hold) {
    const float sr = s->sr_int;
    const uint8_t m = (mode_id < 1u) ? 1u : (mode_id > SYNARE_MODE_COUNT ? SYNARE_MODE_COUNT : mode_id);
    const synare_mode_spec_t *spec = &SYNARE_MODES[m - 1u];

    const float tn  = dsp_clampf(tune_norm, 0.0f, 1.0f);
    const float swn = dsp_clampf(sweep_norm, 0.0f, 1.0f);
    const float dn  = dsp_clampf(decay_norm, 0.0f, 1.0f);
    const float nn  = dsp_clampf(noise_norm, 0.0f, 1.0f);
    const float fn  = dsp_clampf(filter_norm, 0.0f, 1.0f);
    const float rn  = dsp_clampf(res_norm, 0.0f, 1.0f);
    const float vel = dsp_clampf(velocity, 0.05f, 1.0f);

    const float max_cut_hz = sr * 0.36f;
    const float base_hz = dsp_maxf(28.0f, 70.0f * fast_pow2f(2.8930848f * tn) * spec->base_scale);
    const float sweep_ratio = fast_pow2f((0.35f + swn * spec->sweep_oct) * (0.75f + vel * 0.45f));
    const float start_hz = dsp_minf(sr * 0.42f, base_hz * sweep_ratio);
    const float decay_sec = dsp_clampf(0.08f * fast_pow2f(4.4918531f * dn), 0.06f, 2.2f);
    const float eff_noise = dsp_minf(1.0f, nn + spec->noise_boost * 0.65f);
    const float base_cut = dsp_clampf(180.0f * fast_pow2f(5.6438562f * fn), 80.0f, max_cut_hz);
    const float peak_cut = dsp_clampf(base_cut * (1.8f + vel * 1.8f), 120.0f, max_cut_hz);

    const uint8_t prev_idx = s->cur_voice_idx;
    synare_voice_t *prev = &s->voices[prev_idx];
    const uint8_t next_idx = (uint8_t)(1u - prev_idx);
    synare_voice_t *v = &s->voices[next_idx];

    const float carried_phase = prev->active ? prev->phase : 0.0f;
    if (prev->active) {
        prev->releasing = true;
        prev->hold = false;
        prev->fade_out_step = 1.0f / dsp_maxf(1.0f, 0.003f * sr);
    }

    memset(v, 0, sizeof(*v));
    v->releasing = false;
    v->hold = hold;
    v->phase = carried_phase;
    v->phase2 = carried_phase * 0.5f;
    v->cym_mode = (m == SYNARE_MODE_CYM);
    v->wave_idx = spec->wave_idx;
    v->start_hz = dsp_clampf(start_hz, 28.0f, sr * 0.42f);
    v->base_hz = dsp_clampf(base_hz, 24.0f, sr * 0.42f);
    const float pitch_tau = dsp_maxf(0.035f, decay_sec * (m == SYNARE_MODE_DRUM ? 0.38f : 0.30f));
    v->pitch_env = 1.0f;
    v->pitch_dec_coeff = fast_exp_neg(1.0f / (pitch_tau * sr));

    v->click_env = vel * (m == SYNARE_MODE_SUB ? 0.08f : 0.22f);
    v->osc2_ratio = spec->osc2_ratio;
    v->osc2_mix = spec->osc2_mix;
    if (m == SYNARE_MODE_LASER) {
        v->lfo_rate = 7.5f + swn * 6.5f;
        v->lfo_depth = (swn > 0.55f) ? ((swn - 0.55f) * 0.28f) : 0.0f;
    }

    v->noise_gain = eff_noise * (v->cym_mode ? 0.92f : 0.68f) * vel;
    v->noise_env = 1.0f;
    const float noise_tau = dsp_maxf(0.03f, decay_sec * (v->cym_mode ? 0.85f : 0.36f));
    v->noise_dec_coeff = fast_exp_neg(1.0f / (noise_tau * sr));

    v->peak_cut = peak_cut;
    v->base_cut = base_cut;
    v->cut_env = 1.0f;
    v->cut_dec_coeff = fast_exp_neg(1.0f / (dsp_maxf(0.04f, decay_sec * 0.48f) * sr));
    v->res_k = dsp_minf(4.15f, 0.35f + rn * 3.80f);

    v->vca_peak = dsp_minf(0.95f, 0.42f + vel * 0.52f);
    v->vca_env = 0.0f;
    v->atk_done = false;
    v->atk_inc = v->vca_peak / dsp_maxf(1.0f, 0.0009f * sr);
    const float rc_tau = dsp_maxf(0.08f, decay_sec * 1.18f);
    v->vca_dec_coeff = fast_exp_neg(1.0f / (rc_tau * sr));

    v->thump_env = vel;
    v->thump_lp = 0.0f;
    v->fade_out_gain = 1.0f;
    v->fade_out_step = 0.0f;
    v->last_tan_hz = -1.0f;
    v->cut_inv_den = 1.0f;

    v->active = true;
    s->cur_voice_idx = next_idx;
    s->asleep = false;
}

void synth_synare3_modulate_norm(synth_synare3_t *s,
                                 uint8_t mode_id,
                                 float tune_norm,
                                 float filter_norm,
                                 float res_norm) {
    const float sr = s->sr_int;
    const float max_cut_hz = sr * 0.36f;
    const uint8_t m = (mode_id < 1u) ? 1u : (mode_id > SYNARE_MODE_COUNT ? SYNARE_MODE_COUNT : mode_id);
    const synare_mode_spec_t *spec = &SYNARE_MODES[m - 1u];
    const float next_hz = dsp_clampf(70.0f * fast_pow2f(2.8930848f * dsp_clampf(tune_norm, 0.0f, 1.0f)) * spec->base_scale,
                                     24.0f, sr * 0.42f);
    const float next_cut = dsp_clampf(180.0f * fast_pow2f(5.6438562f * dsp_clampf(filter_norm, 0.0f, 1.0f)),
                                      80.0f, max_cut_hz);
    const float next_res = dsp_clampf(0.35f + dsp_clampf(res_norm, 0.0f, 1.0f) * 3.80f, 0.25f, 4.15f);

    for (int i = 0; i < 2; i++) {
        synare_voice_t *v = &s->voices[i];
        if (!v->active || v->releasing) continue;
        if (v->base_hz > 1.0f) {
            v->start_hz = dsp_clampf(v->start_hz * (next_hz / v->base_hz), 28.0f, sr * 0.42f);
        }
        v->base_hz = next_hz;
        v->base_cut = next_cut;
        v->peak_cut = dsp_clampf(next_cut * 2.2f, next_cut * 1.4f, max_cut_hz);
        v->res_k = next_res;
        v->cut_inv_den = 1.0f / (1.0f + v->res_k * v->cut_g4);
        v->last_tan_hz = -1.0f;
    }
}

void synth_synare3_promote_hold(synth_synare3_t *s) {
    synare_voice_t *v = &s->voices[s->cur_voice_idx];
    if (v->active && !v->releasing) {
        v->hold = true;
    }
}

void synth_synare3_release_hold(synth_synare3_t *s) {
    synare_voice_t *v = &s->voices[s->cur_voice_idx];
    if (v->active && v->hold) {
        v->hold = false;
        v->releasing = true;
        v->vca_dec_coeff = fast_exp_neg(1.0f / (0.11f * s->sr_int));
    }
}

void synth_synare3_set_wobble(synth_synare3_t *s, float depth, float rate_hz) {
    s->wobble_depth = dsp_clampf(depth, 0.0f, 1.0f);
    s->wobble_rate = dsp_clampf(rate_hz, 0.5f, 18.0f);
}

bool synth_synare3_is_asleep(const synth_synare3_t *s) {
    return s->asleep;
}

float synth_synare3_process_sample(synth_synare3_t *s, float *rev_out) {
    float dry = 0.0f;
    synth_synare3_process_block(s, &dry, rev_out, 1u);
    return dry;
}

void synth_synare3_process_block(synth_synare3_t *s, float *dry_out, float *rev_out, size_t frames) {
    if (frames == 0u) return;
    if (s->asleep && !s->voices[0].active && !s->voices[1].active) {
        if (dry_out) dsp_zero_words(dry_out, frames * sizeof(float));
        if (rev_out) dsp_zero_words(rev_out, frames * sizeof(float));
        return;
    }

    synare_block_cfg_t cfg;
    synare_prepare_block_cfg(s, &cfg);
    synare_process_block_core(s, &cfg, dry_out, rev_out, frames);
}
