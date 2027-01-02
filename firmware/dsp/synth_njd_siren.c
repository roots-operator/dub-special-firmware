/*
 * (   (  ( dub+special )  )   ) — Engine A: NJD SE-1 Dub Siren Implementation
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "synth_njd_siren.h"
#include "dsp_scratch.h"
#include <math.h>
#include <string.h>

const siren_preset_t SIREN_PRESETS[SIREN_PRESET_COUNT] = {
    { "CLASSIC", SIREN_MODE_UP,  SIREN_WAVE_SQR, 0.48f, 0.42f, 0.62f, 0.68f, 0.25f, 1.00f },
    { "LASER",   SIREN_MODE_DN,  SIREN_WAVE_SAW, 0.72f, 0.68f, 0.78f, 0.80f, 0.42f, 0.92f },
    { "SHAKA",   SIREN_MODE_PLS, SIREN_WAVE_SQR, 0.36f, 0.30f, 0.55f, 0.52f, 0.65f, 0.58f },
    { "SQUEAL",  SIREN_MODE_WOB, SIREN_WAVE_TRI, 0.86f, 0.82f, 0.38f, 0.88f, 0.50f, 0.40f },
};

static void siren_flush_idle_states(synth_njd_siren_t *s) {
    s->vca_env = 0.0f;
    s->auto_fade_gain = 1.0f;
    s->auto_fade_step = 0.0f;
    s->tone_lp_state = 0.0f;
    s->rc_prev_in = 0.0f;
    s->rc_prev_out = 0.0f;
    s->avalanche_env = 0.0f;
    s->up_prev = 0.0f;
    s->up_phase = 0u;
    biquad_reset(&s->rev_send_lpf);
    s->asleep = true;
}

void synth_njd_siren_init(synth_njd_siren_t *s, float sample_rate) {
    memset(s, 0, sizeof(*s));
    s->sr = (sample_rate > 1000.0f) ? sample_rate : SP1_SAMPLE_RATE;
    s->sr_int = (s->sr >= 32000.0f) ? (s->sr * 0.5f) : s->sr;
    s->last_sign = 1;
    s->seed = 0x9e3779b9u;
    s->auto_fade_gain = 1.0f;
    s->auto_fade_step = 0.0f;
    s->up_prev = 0.0f;
    s->up_phase = 0u;
    biquad_init(&s->rev_send_lpf);
    biquad_set_butterworth_lpf(&s->rev_send_lpf, 2100.0f, s->sr);
    synth_njd_siren_load_preset(s, SIREN_PRESET_CLASSIC);
    s->gate = false;
    s->key_lock = false;
    s->asleep = true;
}

void synth_njd_siren_reset(synth_njd_siren_t *s) {
    s->vco_phase = 0.0f;
    s->last_sign = 1;
    s->lfo_phase = 0.0f;
    s->lfo_rc_state = 0.0f;
    s->gate = false;
    siren_flush_idle_states(s);
}

void synth_njd_siren_load_preset(synth_njd_siren_t *s, uint8_t preset_idx) {
    const uint8_t idx = (preset_idx < SIREN_PRESET_COUNT) ? preset_idx : 0u;
    const siren_preset_t *p = &SIREN_PRESETS[idx];
    synth_njd_siren_set_norm(s, p->mode, p->wave, p->pitch, p->rate,
                             p->depth, p->tone, p->grit, p->battery, s->key_lock);
}

void synth_njd_siren_set_norm(synth_njd_siren_t *s,
                              uint8_t mode,
                              uint8_t wave,
                              float pitch_norm,
                              float rate_norm,
                              float depth_norm,
                              float tone_norm,
                              float grit_norm,
                              float battery,
                              bool key_lock) {
    const float pn = dsp_clampf(pitch_norm, 0.0f, 1.0f);
    const float rn = dsp_clampf(rate_norm, 0.0f, 1.0f);
    const float dn = dsp_clampf(depth_norm, 0.0f, 1.0f);
    const float tn = dsp_clampf(tone_norm, 0.0f, 1.0f);

    const float pitch_hz = 140.0f * fast_pow2f(3.6844982f * pn);
    const float rate_hz  = 0.4f * fast_pow2f(5.4918531f * rn);
    const float tone_hz  = 480.0f * fast_pow2f(4.6438562f * tn);
    const float depth_hz = dn * dn * pitch_hz * 0.85f;

    synth_njd_siren_set_params(s, mode, wave, pitch_hz, rate_hz, depth_hz,
                               tone_hz, grit_norm, battery, key_lock);
}

void synth_njd_siren_set_params(synth_njd_siren_t *s,
                                uint8_t mode,
                                uint8_t wave,
                                float pitch_hz,
                                float rate_hz,
                                float depth_hz,
                                float tone_hz,
                                float grit,
                                float battery,
                                bool key_lock) {
    s->mode = (mode < 1u) ? 1u : (mode > 4u ? 4u : mode);
    s->wave = (wave > 2u) ? 2u : wave;
    s->pitch_hz = dsp_clampf(pitch_hz, 55.0f, 2600.0f);
    s->rate_hz  = dsp_clampf(rate_hz, 0.1f, 32.0f);
    s->depth_hz = dsp_clampf(depth_hz, 0.0f, 1800.0f);
    s->tone_hz  = dsp_clampf(tone_hz, 480.0f, s->sr_int * 0.42f);
    s->grit     = dsp_clampf(grit, 0.0f, 1.0f);
    s->battery  = dsp_clampf(battery, 0.25f, 1.0f);
    s->key_lock = key_lock;
}

void synth_njd_siren_set_gate(synth_njd_siren_t *s, bool gate_on) {
    s->gate = gate_on;
    if (gate_on) {
        s->auto_fade_gain = 1.0f;
        s->auto_fade_step = 0.0f;
        s->asleep = false;
    }
}

bool synth_njd_siren_is_asleep(const synth_njd_siren_t *s) {
    return s->asleep;
}

typedef struct {
    float sr;
    float inv_sr;
    float eff_base_pitch;
    float asym_neg;
    float abs_asym_neg;
    float duty;
    float inv_duty;
    float inv_one_minus_duty;
    float blep_scale;
    float headroom;
    float inv_headroom;
    float vca_target;
    float vca_alpha;
    float lfo_inc;
    float lfo_alpha;
    float tone_lp_alpha;
    float rc_hpf_alpha;
    float av_decay;
    float max_inst_hz;
    float inv_up_denom;
    float inv_dn_denom;
    float inv_saw_denom;
    float lfo_pls_lo;
    float auto_fade_step;
} siren_block_cfg_t;

static void siren_prepare_block_cfg(const synth_njd_siren_t *s, siren_block_cfg_t *c) {
    const float sr = s->sr_int;
    const float batt = s->battery;
    const float batt_pitch_scale = s->key_lock ? 1.0f : (0.80f + 0.20f * batt);
    const float duty = 0.50f + 0.12f * (1.0f - batt);
    const float headroom = 0.48f + 0.52f * batt;
    const float asym_neg = -(0.84f - 0.14f * (1.0f - batt));
    const float vca_tau = (s->gate ? 0.006f : 0.024f) * sr;
    const float tone_w = DSP_TWO_PI_F * s->tone_hz;
    const float av_tau = 0.00018f * sr;

    c->sr                 = sr;
    c->inv_sr             = 1.0f / sr;
    c->eff_base_pitch     = s->pitch_hz * batt_pitch_scale;
    c->asym_neg           = asym_neg;
    c->abs_asym_neg       = fabsf(asym_neg);
    c->duty               = duty;
    c->inv_duty           = 1.0f / duty;
    c->inv_one_minus_duty = 1.0f / (1.0f - duty);
    c->blep_scale         = 0.5f * (1.0f - asym_neg);
    c->headroom           = headroom;
    c->inv_headroom       = 1.0f / headroom;
    c->vca_target         = s->gate ? 0.46f : 0.0f;
    c->vca_alpha          = 1.0f / (vca_tau + 1.0f);
    c->lfo_inc            = s->rate_hz * c->inv_sr;
    /* 4 ms smoothing on PLS, 1.5 ms slew on UP/DN/WOB to prevent step clicks at wraps */
    c->lfo_alpha          = (s->mode == SIREN_MODE_PLS)
                            ? (1.0f / (0.004f * sr + 1.0f))
                            : (1.0f / (0.0015f * sr + 1.0f));
    c->tone_lp_alpha      = tone_w / (sr + tone_w);
    c->rc_hpf_alpha       = (0.010f * sr) / (0.010f * sr + 1.0f);
    c->av_decay           = av_tau / (av_tau + 1.0f);
    c->max_inst_hz        = sr * 0.42f;
    c->inv_up_denom       = 1.0f / (1.0f - 0.0407622f); /* 1 - exp(-3.2) */
    c->inv_dn_denom       = 1.0f / (1.0f - 0.0333733f); /* 1 - exp(-3.4) */
    c->inv_saw_denom      = 2.0f / (1.0f - 0.1108032f); /* 2 / (1 - exp(-2.2)) */
    c->lfo_pls_lo         = s->key_lock ? 0.0f : -1.0f;
    c->auto_fade_step     = 1.0f / dsp_maxf(1.0f, 0.003f * sr);
}

#define SIREN_SUBBLOCK_24K SP1_DSP_SCRATCH_CHUNK_24K

#define s_siren_chunk (g_sp1_dsp_scratch.siren.chunk)
#define s_siren_y24   (g_sp1_dsp_scratch.siren.y24)

static __attribute__((noinline)) SP1_DSP_HOT void siren_render_osc_chunk(synth_njd_siren_t *s,
                                                             const siren_block_cfg_t *c,
                                                             float phase_inc0,
                                                             float phase_inc_step,
                                                             float inv_inc0,
                                                             float inv_inc_step,
                                                             float *osc_out,
                                                             size_t n) {
    const float duty = c->duty;
    const float asym_neg = c->asym_neg;
    const float abs_asym_neg = c->abs_asym_neg;
    const float blep_scale = c->blep_scale;
    const uint8_t wave = s->wave;

    float ph = s->vco_phase;
    float phase_inc = phase_inc0;
    float inv_phase_inc = inv_inc0;

    if (wave == SIREN_WAVE_SQR) {
        for (size_t i = 0u; i < n; i++) {
            ph += phase_inc;
            if (ph >= 1.0f) ph -= 1.0f;
            const float fall_ph = (ph >= duty) ? (ph - duty) : (ph + (1.0f - duty));
            const float blep_r = dsp_poly_blep_inv(ph, phase_inc, inv_phase_inc);
            const float blep_f = dsp_poly_blep_inv(fall_ph, phase_inc, inv_phase_inc);
            osc_out[i] = ((ph < duty) ? 1.0f : asym_neg) + blep_scale * (blep_r - blep_f);
            phase_inc += phase_inc_step;
            inv_phase_inc += inv_inc_step;
        }
    } else if (wave == SIREN_WAVE_SAW) {
        const float inv_saw_denom = c->inv_saw_denom;
        for (size_t i = 0u; i < n; i++) {
            ph += phase_inc;
            if (ph >= 1.0f) ph -= 1.0f;
            /* Zero-div cubic fit for exp(-2.2 * ph) on [0, 1] */
            const float e = 1.0f - ph * (2.2f - ph * (2.42f - ph * 1.109f));
            float osc = (1.0f - e) * inv_saw_denom - 1.0f;
            if (osc < 0.0f) osc *= abs_asym_neg;
            osc_out[i] = osc - blep_scale * dsp_poly_blep_inv(ph, phase_inc, inv_phase_inc);
            phase_inc += phase_inc_step;
            inv_phase_inc += inv_inc_step;
        }
    } else {
        const float tri_lo = -abs_asym_neg;
        const float tri_span = 1.0f - tri_lo;
        const float inv_duty = c->inv_duty;
        const float inv_one_minus_duty = c->inv_one_minus_duty;
        for (size_t i = 0u; i < n; i++) {
            ph += phase_inc;
            if (ph >= 1.0f) ph -= 1.0f;
            if (ph < duty) {
                osc_out[i] = tri_lo + tri_span * (ph * inv_duty);
            } else {
                osc_out[i] = 1.0f - tri_span * ((ph - duty) * inv_one_minus_duty);
            }
            phase_inc += phase_inc_step;
        }
    }

    s->vco_phase = ph;

    if (s->grit > 1e-4f) {
        const float grit_scale = s->grit * 0.09f;
        const float av_decay = c->av_decay;
        float av = s->avalanche_env;
        int8_t last_sign = s->last_sign;
        uint32_t seed = s->seed;
        for (size_t i = 0u; i < n; i++) {
            float osc = osc_out[i];
            const int8_t cur_sign = (osc >= 0.0f) ? 1 : -1;
            if (cur_sign != last_sign) {
                av = 1.0f;
                last_sign = cur_sign;
            }
            osc_out[i] = osc + dsp_lcg_white(&seed) * av * grit_scale;
            av *= av_decay;
        }
        s->avalanche_env = av;
        s->last_sign = last_sign;
        s->seed = seed;
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void siren_post_vca_upsample_dry(synth_njd_siren_t *s,
                                                                   const siren_block_cfg_t *c,
                                                                   const float *osc_in,
                                                                   float *dry_out,
                                                                   size_t n24) {
    const float headroom = c->headroom;
    const float inv_headroom = c->inv_headroom;
    const float tone_lp_alpha = c->tone_lp_alpha;
    const float rc_hpf_alpha = c->rc_hpf_alpha;
    const float vca_target = c->vca_target;
    const float vca_alpha = c->vca_alpha;
    const float cfg_fade_step = c->auto_fade_step;
    const bool gate = s->gate;

    float tone_lp = s->tone_lp_state;
    float rc_in = s->rc_prev_in;
    float rc_out = s->rc_prev_out;
    float vca = s->vca_env;
    float fade_gain = s->auto_fade_gain;
    float fade_step = s->auto_fade_step;
    float prev = s->up_prev;
    size_t off = 0u;

    if (gate || (fade_step == 0.0f && vca > 1.0e-3f)) {
        for (size_t i = 0u; i < n24; i++) {
            const float sat = headroom * fast_tanh(osc_in[i] * inv_headroom);
            tone_lp += (sat - tone_lp) * tone_lp_alpha;
            rc_out = rc_hpf_alpha * (rc_out + tone_lp - rc_in);
            rc_in = tone_lp;
            vca += (vca_target - vca) * vca_alpha;
            float y = rc_out * vca;
#ifdef DUBSPECIAL_HOST_TEST
            y = dsp_flush_denormalf(y, 1e-15f);
#endif
            dry_out[off]      = 0.5f * (prev + y);
            dry_out[off + 1u] = y;
            prev = y;
            off += 2u;
        }
    } else {
        for (size_t i = 0u; i < n24; i++) {
            float y = 0.0f;
            if (fade_step > 0.0f) {
                fade_gain -= fade_step;
                if (fade_gain <= 0.0f) {
                    fade_gain = 0.0f;
                    dry_out[off] = 0.5f * prev;
                    dry_out[off + 1u] = 0.0f;
                    off += 2u;
                    prev = 0.0f;
                    if (off < n24 * 2u) dsp_zero_words(dry_out + off, (n24 * 2u - off) * sizeof(float));
                    break;
                }
            }
            const float sat = headroom * fast_tanh(osc_in[i] * inv_headroom);
            tone_lp += (sat - tone_lp) * tone_lp_alpha;
            rc_out = rc_hpf_alpha * (rc_out + tone_lp - rc_in);
            rc_in = tone_lp;
            vca += (vca_target - vca) * vca_alpha;
            y = rc_out * vca * fade_gain;
#ifdef DUBSPECIAL_HOST_TEST
            y = dsp_flush_denormalf(y, 1e-15f);
#endif
            dry_out[off]      = 0.5f * (prev + y);
            dry_out[off + 1u] = y;
            prev = y;
            off += 2u;
            if (fade_step == 0.0f && vca < 3.0e-4f) fade_step = cfg_fade_step;
        }
    }

    s->tone_lp_state = tone_lp;
    s->rc_prev_in = rc_in;
    s->rc_prev_out = rc_out;
    s->vca_env = vca;
    s->auto_fade_gain = fade_gain;
    s->auto_fade_step = fade_step;
    s->up_prev = prev;
}

static __attribute__((noinline)) SP1_DSP_HOT void siren_post_vca_chunk(synth_njd_siren_t *s,
                                                           const siren_block_cfg_t *c,
                                                           const float *osc_in,
                                                           float *y24_dst,
                                                           size_t n24) {
    const float headroom = c->headroom;
    const float inv_headroom = c->inv_headroom;
    const float tone_lp_alpha = c->tone_lp_alpha;
    const float rc_hpf_alpha = c->rc_hpf_alpha;
    const float vca_target = c->vca_target;
    const float vca_alpha = c->vca_alpha;
    const float cfg_fade_step = c->auto_fade_step;
    const bool gate = s->gate;

    float tone_lp = s->tone_lp_state;
    float rc_in = s->rc_prev_in;
    float rc_out = s->rc_prev_out;
    float vca = s->vca_env;
    float fade_gain = s->auto_fade_gain;
    float fade_step = s->auto_fade_step;

    size_t rendered = 0u;
    if (gate || (fade_step == 0.0f && vca > 1.0e-3f)) {
        /* Zero-branch active fast loop (vca cannot reach 3e-4 within 64 @ 24 kHz from >1e-3) */
        for (size_t i = 0u; i < n24; i++) {
            const float sat = headroom * fast_tanh(osc_in[i] * inv_headroom);
            tone_lp += (sat - tone_lp) * tone_lp_alpha;
            rc_out = rc_hpf_alpha * (rc_out + tone_lp - rc_in);
            rc_in = tone_lp;

            vca += (vca_target - vca) * vca_alpha;
            float y = rc_out * vca;
#ifdef DUBSPECIAL_HOST_TEST
            y = dsp_flush_denormalf(y, 1e-15f);
#endif
            y24_dst[i] = y;
        }
        rendered = n24;
    } else {
        for (size_t i = 0u; i < n24; i++) {
            if (fade_step > 0.0f) {
                fade_gain -= fade_step;
                if (fade_gain <= 0.0f) {
                    fade_gain = 0.0f;
                    break;
                }
            }
            const float sat = headroom * fast_tanh(osc_in[i] * inv_headroom);
            tone_lp += (sat - tone_lp) * tone_lp_alpha;
            rc_out = rc_hpf_alpha * (rc_out + tone_lp - rc_in);
            rc_in = tone_lp;

            vca += (vca_target - vca) * vca_alpha;
            float y = rc_out * vca * fade_gain;
#ifdef DUBSPECIAL_HOST_TEST
            y = dsp_flush_denormalf(y, 1e-15f);
#endif
            y24_dst[i] = y;
            rendered = i + 1u;

            if (fade_step == 0.0f && vca < 3.0e-4f) {
                fade_step = cfg_fade_step;
            }
        }
    }

    if (rendered < n24) {
        dsp_zero_words(y24_dst + rendered, (n24 - rendered) * sizeof(float));
    }

    s->tone_lp_state = tone_lp;
    s->rc_prev_in = rc_in;
    s->rc_prev_out = rc_out;
    s->vca_env = vca;
    s->auto_fade_gain = fade_gain;
    s->auto_fade_step = fade_step;
}

static __attribute__((noinline)) SP1_DSP_HOT void siren_upsample_chunk(synth_njd_siren_t *s,
                                                           const float *y24,
                                                           float *dry_out,
                                                           float *rev_out,
                                                           size_t *io_offset,
                                                           size_t frames,
                                                           size_t n24) {
    size_t offset = *io_offset;
    const size_t start_off = offset;
    float prev = s->up_prev;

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

static __attribute__((noinline)) void siren_process_block_core(synth_njd_siren_t *s,
                                     const siren_block_cfg_t *c,
                                     float *dry_out,
                                     float *rev_out,
                                     size_t frames) {
    const uint8_t mode = s->mode;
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
        if (!s->gate && s->asleep) {
            if (dry_out) dsp_zero_words(dry_out + offset, (frames - offset) * sizeof(float));
            if (rev_out) dsp_zero_words(rev_out + offset, (frames - offset) * sizeof(float));
            return;
        }
        s->asleep = false;

        size_t n24 = ((frames - offset) + 1u) >> 1;
        if (n24 > SIREN_SUBBLOCK_24K) n24 = SIREN_SUBBLOCK_24K;

        /* Single-pass 64-sample @ 24 kHz RC-shaped LFO with ramped phase_inc & inv_phase_inc */
        const float fc = (float)n24;
        const float inst_hz0 = dsp_clampf(c->eff_base_pitch + s->lfo_rc_state * s->depth_hz, 40.0f, c->max_inst_hz);
        s->lfo_phase += c->lfo_inc * fc;
        if (s->lfo_phase >= 1.0f) s->lfo_phase -= (float)(int)s->lfo_phase;

        float lfo_target;
        if (mode == SIREN_MODE_UP) {
            lfo_target = 2.0f * ((1.0f - fast_exp_neg(3.2f * s->lfo_phase)) * c->inv_up_denom) - 1.0f;
        } else if (mode == SIREN_MODE_DN) {
            lfo_target = 2.0f * ((fast_exp_neg(3.4f * s->lfo_phase) - 0.0333733f) * c->inv_dn_denom) - 1.0f;
        } else if (mode == SIREN_MODE_PLS) {
            lfo_target = (s->lfo_phase < 0.5f) ? 1.0f : c->lfo_pls_lo;
        } else {
            lfo_target = fast_sin_turns(s->lfo_phase);
        }
        const float lfo_alpha_blk = 1.0f - fast_exp_neg(c->lfo_alpha * fc);
        s->lfo_rc_state += (lfo_target - s->lfo_rc_state) * lfo_alpha_blk;

        const float inst_hz1 = dsp_clampf(c->eff_base_pitch + s->lfo_rc_state * s->depth_hz, 40.0f, c->max_inst_hz);
        const float inc0 = inst_hz0 * c->inv_sr;
        const float inc1 = inst_hz1 * c->inv_sr;
        const float inv_inc0 = 1.0f / inc0;
        const float inv_inc1 = 1.0f / inc1;
        const float inv_fc = 1.0f / fc;

        sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_SIREN);
        siren_render_osc_chunk(s, c, inc0, (inc1 - inc0) * inv_fc,
                               inv_inc0, (inv_inc1 - inv_inc0) * inv_fc,
                               s_siren_chunk, n24);
        if (dry_out && !rev_out && (frames - offset) >= n24 * 2u) {
            siren_post_vca_upsample_dry(s, c, s_siren_chunk, dry_out + offset, n24);
            offset += n24 * 2u;
        } else {
            siren_post_vca_chunk(s, c, s_siren_chunk, s_siren_y24, n24);
            siren_upsample_chunk(s, s_siren_y24, dry_out, rev_out, &offset, frames, n24);
        }
        sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_SIREN);

#ifdef DUBSPECIAL_HOST_TEST
        s->tone_lp_state = dsp_flush_denormalf(s->tone_lp_state, 1e-15f);
        if (fabsf(s->rc_prev_out) < 1e-15f) {
            s->rc_prev_out = 0.0f;
            s->rc_prev_in = 0.0f;
        }
#endif
        if (!s->gate && (s->auto_fade_gain <= 0.0f || s->vca_env < 1e-7f)) {
            siren_flush_idle_states(s);
        }
    }
}

float synth_njd_siren_process_sample(synth_njd_siren_t *s, float *rev_out) {
    float dry = 0.0f;
    synth_njd_siren_process_block(s, &dry, rev_out, 1u);
    return dry;
}

void synth_njd_siren_process_block(synth_njd_siren_t *s, float *dry_out, float *rev_out, size_t frames) {
    if (frames == 0u) return;
    if (!s->gate && s->asleep) {
        if (dry_out) dsp_zero_words(dry_out, frames * sizeof(float));
        if (rev_out) dsp_zero_words(rev_out, frames * sizeof(float));
        return;
    }

    siren_block_cfg_t cfg;
    siren_prepare_block_cfg(s, &cfg);
    siren_process_block_core(s, &cfg, dry_out, rev_out, frames);
}
