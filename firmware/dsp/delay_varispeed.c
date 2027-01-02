/*
 * (   (  ( dub+special )  )   ) — Varispeed Space Echo Implementation
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "delay_varispeed.h"
#include "dsp_scratch.h"
#include <math.h>
#include <string.h>

static const float DELAY_APF_FREQS[2] = { 1000.0f, 3200.0f };

static inline int32_t fast_floor_i32(float x) {
    int32_t i = (int32_t)x;
    return i - (x < (float)i);
}

SP1_INLINE float read_q214_raw_checked(const int16_t *buf,
                                       uint32_t mask,
                                       uint32_t w_idx,
                                       uint32_t valid_samples,
                                       uint32_t idx) {
    const uint32_t age = (w_idx - idx) & mask;
    if (age >= 1u && age <= valid_samples) {
        return (float)buf[idx & mask];
    }
    return 0.0f;
}

static __attribute__((noinline)) float hermite4_q214_valid(const int16_t *buf,
                                                           uint32_t mask,
                                                           uint32_t w_idx,
                                                           uint32_t valid_samples,
                                                           float delay_samp) {
    if (valid_samples < DELAY_VARISPEED_BUF_SIZE && delay_samp >= (float)valid_samples + 2.0f) {
        return 0.0f;
    }

    const float read_pos = (float)w_idx - delay_samp;
    const int32_t i0 = fast_floor_i32(read_pos);
    const float f = read_pos - (float)i0;
    const uint32_t u0 = (uint32_t)i0;

    float xm1, x0, x1, x2;
    if (valid_samples >= DELAY_VARISPEED_BUF_SIZE || (float)valid_samples >= delay_samp + 2.0f) {
        xm1 = (float)buf[(u0 - 1u) & mask];
        x0  = (float)buf[u0 & mask];
        x1  = (float)buf[(u0 + 1u) & mask];
        x2  = (float)buf[(u0 + 2u) & mask];
    } else {
        xm1 = read_q214_raw_checked(buf, mask, w_idx, valid_samples, u0 - 1u);
        x0  = read_q214_raw_checked(buf, mask, w_idx, valid_samples, u0);
        x1  = read_q214_raw_checked(buf, mask, w_idx, valid_samples, u0 + 1u);
        x2  = read_q214_raw_checked(buf, mask, w_idx, valid_samples, u0 + 2u);
    }

    const float c0 = x0;
    const float c1 = 0.5f * (x1 - xm1);
    const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
    const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
    /* Apply single Q2.14 inverse scale once after interpolation */
    return (((c3 * f + c2) * f + c1) * f + c0) * DELAY_Q214_INV_SCALE;
}

static void delay_reset_audio_states(delay_varispeed_t *d) {
    /* O(1) instant wipe: invalidate ring without 64 KB memset stall */
    d->valid_samples = 0u;
    dsp_zero_words(&d->ch_l, sizeof(d->ch_l));
    dsp_zero_words(&d->ch_r, sizeof(d->ch_r));
    d->ox_lp_state_l = 0.0f; d->ox_lp_state_r = 0.0f;
    d->loop_energy_ema = 0.0f;
    d->opto_env = 0.0f;
    d->hf_erase_env = 0.0f;
    d->block_energy_acc = 0.0f;
    d->hf_energy_acc = 0.0f;
    d->env_sample_acc = 0u;
    d->vel_delay_l = 0.0f;
    d->vel_delay_r = 0.0f;
    d->ds_prev0_l = 0.0f;  d->ds_prev1_l = 0.0f;
    d->ds_prev0_r = 0.0f;  d->ds_prev1_r = 0.0f;
    d->prev2_y24_l = 0.0f; d->prev2_y24_r = 0.0f;
    d->prev_y24_l = 0.0f;  d->prev_y24_r = 0.0f;
    d->cur_y24_l = 0.0f;   d->cur_y24_r = 0.0f;
    biquad_reset(&d->aa_in_l);
    biquad_reset(&d->aa_in_r);
    biquad_reset(&d->aa_out_l);
    biquad_reset(&d->aa_out_r);
}

void delay_varispeed_init(delay_varispeed_t *d, float sample_rate_48k) {
    memset(d, 0, sizeof(*d));
    d->sr48 = (sample_rate_48k > 1000.0f) ? sample_rate_48k : SP1_SAMPLE_RATE;
    d->sr24 = d->sr48 * 0.5f;

    d->delay_sec_l = 0.375f;
    d->delay_sec_r = 0.375f;
    d->tap2_gain = 0.0f;
    d->feedback = 0.40f;
    d->ping_pong = false;
    d->mode = ECHO_MODE_TAPE1;
    d->quantized = false;
    d->mod_rate_hz = 0.8f;
    d->mod_depth_sec = 0.0005f;
    d->fb_hpf_hz = 180.0f;
    d->fb_lpf_hz = 6400.0f;
    d->auto_damper = true;

    d->cur_delay_l = d->delay_sec_l * d->sr24;
    d->cur_delay_r = d->delay_sec_r * d->sr24;
    d->cur_fb = 0.40f;
    d->cur_tap2 = 0.0f;
    d->cur_ping_pong = 0.0f;
    d->cur_in_gate = 1.0f;
    d->cur_drive_k = 1.18f;
    d->cur_hp_alpha = 1.0f / (1.0f + (DSP_TWO_PI_F * 180.0f) / d->sr24);
    d->cur_lp_alpha = 1.0f - expf((-DSP_TWO_PI_F * 6400.0f) / d->sr24);
    d->ox_lp_alpha = 1.0f - expf((-DSP_TWO_PI_F * 4400.0f) / d->sr24);

    for (int s = 0; s < 2; s++) {
        const float t = tanf((DSP_PI_F * DELAY_APF_FREQS[s]) / d->sr24);
        d->ap_coeffs[s] = (1.0f - t) / (1.0f + t);
    }

    const float hb_g = tanf((DSP_PI_F * 95.0f) / d->sr24);
    const float hb_k = 1.0f / 1.4f;
    d->hb_g = hb_g;
    d->hb_k = hb_k;
    d->hb_a1 = 1.0f / (1.0f + hb_g * (hb_g + hb_k));
    d->hb_a2 = hb_g * d->hb_a1;

    biquad_init(&d->aa_in_l);
    biquad_init(&d->aa_in_r);
    biquad_init(&d->aa_out_l);
    biquad_init(&d->aa_out_r);
    /* Tighter 9.2 kHz input AA + slight Q=0.85 presence compensation on 9.5 kHz reconstruction AA */
    biquad_set_butterworth_lpf(&d->aa_in_l, 9200.0f, d->sr48);
    d->aa_in_r = d->aa_in_l;
    {
        const float w0 = DSP_TWO_PI_F * 9500.0f / d->sr48;
        const float cos_w0 = cosf(w0);
        const float alpha = sinf(w0) / (2.0f * 0.85f);
        const float inv_a0 = 1.0f / (1.0f + alpha);
        d->aa_out_l.b0 = (1.0f - cos_w0) * 0.5f * inv_a0;
        d->aa_out_l.b1 = (1.0f - cos_w0) * inv_a0;
        d->aa_out_l.b2 = d->aa_out_l.b0;
        d->aa_out_l.a1 = -2.0f * cos_w0 * inv_a0;
        d->aa_out_l.a2 = (1.0f - alpha) * inv_a0;
        d->aa_out_l.z1 = 0.0f;
        d->aa_out_l.z2 = 0.0f;
        d->aa_out_r = d->aa_out_l;
    }

    d->erase_out_gain = 1.0f;
    d->valid_samples = 0u;
    d->asleep = true;
}

void delay_varispeed_reset(delay_varispeed_t *d) {
    delay_reset_audio_states(d);
    d->w_idx = 0u;
    d->phase_48k = 0u;
    d->erase_samples_left = 0u;
    d->erase_out_gain = 1.0f;
    d->erase_buf_cleared = false;
    d->erasing_param = false;
    d->idle_samples_24k = 0u;
    d->asleep = true;
}

void delay_varispeed_set_params(delay_varispeed_t *d,
                                float delay_sec_l,
                                float delay_sec_r,
                                float feedback,
                                uint8_t mode,
                                bool ping_pong,
                                bool quantized,
                                float fb_hpf_hz,
                                float fb_lpf_hz,
                                float mod_rate_hz,
                                float mod_depth_sec,
                                bool auto_damper) {
    const float max_sec = (float)(DELAY_VARISPEED_BUF_SIZE - 8u) / d->sr24;
    d->delay_sec_l = dsp_clampf(delay_sec_l, 0.015f, max_sec);
    d->delay_sec_r = dsp_clampf(delay_sec_r, 0.015f, max_sec);
    d->feedback = dsp_clampf(feedback, 0.0f, 0.97f);
    d->mode = (mode < 1u) ? 1u : (mode > 3u ? 3u : mode);
    d->ping_pong = ping_pong;
    d->quantized = quantized;
    d->fb_hpf_hz = dsp_clampf(fb_hpf_hz, 40.0f, 7000.0f);
    d->fb_lpf_hz = dsp_clampf(fb_lpf_hz, 200.0f, d->sr24 * 0.44f);
    d->mod_rate_hz = dsp_clampf(mod_rate_hz, 0.05f, 8.0f);
    d->mod_depth_sec = dsp_clampf(mod_depth_sec, 0.0f, 0.015f);
    d->auto_damper = auto_damper;
    d->tap2_gain = (d->mode == ECHO_MODE_TAPE2) ? 0.46f : 0.0f;
}

void delay_varispeed_set_tap2_gain(delay_varispeed_t *d, float tap2_gain) {
    d->tap2_gain = dsp_clampf(tap2_gain, 0.0f, 0.8f);
}

void delay_varispeed_trigger_erase(delay_varispeed_t *d) {
    if (d->asleep) return;
    d->erase_samples_left = (uint32_t)(0.220f * d->sr24);
    d->erase_buf_cleared = false;
}

void delay_varispeed_set_erasing(delay_varispeed_t *d, bool erasing) {
    d->erasing_param = erasing;
    if (!erasing) {
        d->erase_buf_cleared = false;
    }
}

bool delay_varispeed_is_asleep(const delay_varispeed_t *d) {
    return d->asleep;
}

bool delay_varispeed_is_erasing(const delay_varispeed_t *d) {
    return d->erasing_param || (d->erase_samples_left > 0u);
}

static __attribute__((noinline)) void delay_update_env_trackers(delay_varispeed_t *d) {
    const uint32_t n = d->env_sample_acc;
    if (n == 0u) return;

    const float sr = d->sr24;
    const float inv_n = 1.0f / (float)n;
    const float inst_energy = d->block_energy_acc * inv_n;
    const float inst_rms = sqrtf(dsp_maxf(0.0f, inst_energy));

    const float ema_alpha = 1.0f - fast_exp_neg((float)n / (0.04f * sr));
    d->loop_energy_ema += (inst_energy - d->loop_energy_ema) * ema_alpha;
    if (d->loop_energy_ema < 1e-12f) d->loop_energy_ema = 0.0f;

    const float opto_tau = (inst_rms > d->opto_env) ? 0.015f : 0.180f;
    const float opto_alpha = 1.0f - fast_exp_neg((float)n / (opto_tau * sr));
    d->opto_env += (inst_rms - d->opto_env) * opto_alpha;
    if (d->opto_env < 1e-9f) d->opto_env = 0.0f;

    const float hf_rms = sqrtf(dsp_maxf(0.0f, d->hf_energy_acc * inv_n));
    const float target_hf_erase = dsp_minf(1.0f, hf_rms * 5.0f);
    const float hf_tau = (target_hf_erase > d->hf_erase_env) ? 0.025f : 0.250f;
    d->hf_erase_env += (target_hf_erase - d->hf_erase_env) * (1.0f - fast_exp_neg((float)n / (hf_tau * sr)));
    if (d->hf_erase_env < 1e-6f) d->hf_erase_env = 0.0f;

    /* Keep dub repeats crisp & articulate (brighter oxide floor, gentler self-erase) */
    const float ox_base = dsp_clampf(d->fb_lpf_hz * 0.78f, 1800.0f, 4400.0f);
    const float ox_cut = ox_base * (1.0f - 0.35f * d->hf_erase_env);
    const float ox_w = DSP_TWO_PI_F * ox_cut;
    d->ox_lp_alpha = ox_w / (sr + ox_w);

    d->block_energy_acc = 0.0f;
    d->hf_energy_acc = 0.0f;
    d->env_sample_acc = 0u;
}

typedef struct {
    float sr;
    float dt;
    float w0_sq;
    float two_w0;
    float slew_alpha_q;
    float param_alpha;
    float target_hp_alpha;
    float target_lp_alpha;
    float dc_alpha;
    float target_delay_l;
    float target_delay_r;
    float drive_k;
    float bias;
    float c_bias;
    float inv_k_g;
    float target_pp;
    float target_fb;
    float target_in_gate;
    float erase_alpha;
    float target_erase_out;
    float lfo_inc;
    float mod_depth_samp;
    bool  is_tape;
} delay_block_cfg_t;

static __attribute__((noinline)) void delay_prepare_block_cfg(delay_varispeed_t *d, delay_block_cfg_t *c) {
    const float sr = d->sr24;
    const bool is_tape = (d->mode < ECHO_MODE_DIGI);
    const bool erasing = d->erasing_param || (d->erase_samples_left > 0u);
    const float max_samp = (float)(DELAY_VARISPEED_BUF_SIZE - 8u);
    const float w0 = DSP_TWO_PI_F * 8.0f;
    const float lp_w = DSP_TWO_PI_F * d->fb_lpf_hz;

    float target_fb = erasing ? 0.0f : dsp_minf(0.965f, d->feedback);
    if (d->auto_damper && !erasing) {
        if (d->feedback > 0.88f) {
            const float runaway_amt = dsp_minf(1.0f, (d->feedback - 0.88f) * 12.5f);
            const float boost_fb = d->feedback + runaway_amt * 0.24f;
            const float over = dsp_maxf(0.0f, d->opto_env - 0.255f) * (1.0f / 0.28f);
            const float soft_knee = 1.0f / (1.0f + over * (0.85f + 0.15f * over));
            const float hard_safety = (d->opto_env > 0.35f)
                ? (1.0f / (1.0f + 30.0f * (d->opto_env - 0.35f)))
                : 1.0f;
            target_fb = dsp_minf(1.22f, boost_fb * soft_knee * hard_safety);
        } else if (target_fb > 0.30f) {
            const float loop_rms = sqrtf(dsp_maxf(0.0f, d->loop_energy_ema));
            if (loop_rms > 0.72f) {
                const float excess = dsp_minf(1.0f, (loop_rms - 0.72f) * (1.0f / 0.35f));
                target_fb = dsp_maxf(0.32f, target_fb - excess * 0.08f);
            }
        }
    } else if (!erasing && target_fb > 0.30f) {
        const float loop_rms = sqrtf(dsp_maxf(0.0f, d->loop_energy_ema));
        if (loop_rms > 0.78f) {
            const float excess = dsp_minf(1.0f, (loop_rms - 0.78f) * (1.0f / 0.30f));
            target_fb = dsp_maxf(0.38f, target_fb - excess * 0.24f);
        }
    }

    const float target_drive_k = is_tape ? 1.18f : 0.45f;
    const float bias = is_tape ? 0.075f : 0.0f;
    d->cur_drive_k += (target_drive_k - d->cur_drive_k) * 0.45f;
    const float k = d->cur_drive_k;
    const float c_bias = is_tape ? fast_tanh(k * bias) : 0.0f;
    const float inv_g_bias = is_tape ? (1.0f / dsp_maxf(1e-4f, 1.0f - c_bias * c_bias)) : 1.0f;

    c->sr               = sr;
    c->dt               = 1.0f / sr;
    c->w0_sq            = w0 * w0;
    c->two_w0           = 2.0f * w0;
    c->slew_alpha_q     = 1.0f / (dsp_maxf(1.0f, 0.014f * sr) + 1.0f);
    c->param_alpha      = 1.0f / (dsp_maxf(1.0f, 0.008f * sr) + 1.0f);
    c->target_hp_alpha  = 1.0f / (1.0f + (DSP_TWO_PI_F * d->fb_hpf_hz) / sr);
    c->target_lp_alpha  = lp_w / (sr + lp_w);
    c->dc_alpha         = 1.0f / (1.0f + (DSP_TWO_PI_F * 20.0f) / sr);
    c->target_delay_l   = dsp_clampf(d->delay_sec_l * sr, 98.0f, max_samp);
    c->target_delay_r   = dsp_clampf(d->delay_sec_r * sr, 98.0f, max_samp);
    c->drive_k          = k;
    c->bias             = bias;
    c->c_bias           = c_bias;
    c->inv_k_g          = inv_g_bias / k;
    c->target_pp        = d->ping_pong ? 1.0f : 0.0f;
    c->target_fb        = target_fb;
    c->target_in_gate   = erasing ? 0.0f : 1.0f;
    c->erase_alpha      = 1.0f / ((erasing ? 0.004f : 0.012f) * sr + 1.0f);
    c->target_erase_out = erasing ? 0.0f : 1.0f;
    c->lfo_inc          = d->mod_rate_hz / sr;
    c->mod_depth_samp   = d->mod_depth_sec * sr;
    c->is_tape          = is_tape;
}

/* Shared sequential DSP scratch union (1,536 B, 0 B dedicated SRAM) */
#define DELAY_CHUNK_24K SP1_DSP_SCRATCH_CHUNK_24K
#define s_dly_x24_l     (g_sp1_dsp_scratch.dly.x24_l)
#define s_dly_x24_r     (g_sp1_dsp_scratch.dly.x24_r)
#define s_dly_y24_l     (g_sp1_dsp_scratch.dly.y24_l)
#define s_dly_y24_r     (g_sp1_dsp_scratch.dly.y24_r)
#define s_dly_t2_l      (g_sp1_dsp_scratch.dly.t2_l)
#define s_dly_t2_r      (g_sp1_dsp_scratch.dly.t2_r)

static __attribute__((noinline)) SP1_DSP_HOT float delay_downsample_chunk(delay_varispeed_t *d,
                                                             const float *in_l,
                                                             const float *src_r,
                                                             float *x24_l,
                                                             float *x24_r,
                                                             size_t i,
                                                             size_t frames,
                                                             size_t n24_chunk) {
    if (!in_l) {
        biquad_reset(&d->aa_in_l);
        biquad_reset(&d->aa_in_r);
        d->ds_prev0_l = 0.0f; d->ds_prev1_l = 0.0f;
        d->ds_prev0_r = 0.0f; d->ds_prev1_r = 0.0f;
        dsp_zero_words(x24_l, n24_chunk * sizeof(float));
        dsp_zero_words(x24_r, n24_chunk * sizeof(float));
        return 0.0f;
    }
    const float b0 = d->aa_in_l.b0;
    const float a1 = d->aa_in_l.a1;
    const float a2 = d->aa_in_l.a2;
    float z1l = d->aa_in_l.z1, z2l = d->aa_in_l.z2;
    float z1r = d->aa_in_r.z1, z2r = d->aa_in_r.z2;
    float p0l = d->ds_prev0_l, p1l = d->ds_prev1_l;
    float p0r = d->ds_prev0_r, p1r = d->ds_prev1_r;
    float energy = 0.0f;

    if ((frames - i) >= n24_chunk * 2u) {
        /* Hoisted even-block fast path (zero per-sample bounds/peak branches) */
        for (size_t k = 0u; k < n24_chunk; k++) {
            float xl0 = in_l[i], xr0 = src_r[i];
            float xl1 = in_l[i + 1u], xr1 = src_r[i + 1u];
#ifdef DUBSPECIAL_HOST_TEST
            if (!dsp_isfinitef(xl0)) xl0 = 0.0f;
            if (!dsp_isfinitef(xr0)) xr0 = 0.0f;
            if (!dsp_isfinitef(xl1)) xl1 = 0.0f;
            if (!dsp_isfinitef(xr1)) xr1 = 0.0f;
#endif
            const float bl0 = b0 * xl0, yl0 = bl0 + z1l;
            z1l = (bl0 + bl0) - a1 * yl0 + z2l; z2l = bl0 - a2 * yl0;
            const float br0 = b0 * xr0, yr0 = br0 + z1r;
            z1r = (br0 + br0) - a1 * yr0 + z2r; z2r = br0 - a2 * yr0;

            const float bl1 = b0 * xl1, yl1 = bl1 + z1l;
            z1l = (bl1 + bl1) - a1 * yl1 + z2l; z2l = bl1 - a2 * yl1;
            const float br1 = b0 * xr1, yr1 = br1 + z1r;
            z1r = (br1 + br1) - a1 * yr1 + z2r; z2r = br1 - a2 * yr1;

            const float ol = 0.125f * (p0l + yl1) + 0.375f * (p1l + yl0);
            const float or_ = 0.125f * (p0r + yr1) + 0.375f * (p1r + yr0);
            x24_l[k] = ol;
            x24_r[k] = or_;
            energy += ol * ol + or_ * or_;
            p0l = yl0; p1l = yl1;
            p0r = yr0; p1r = yr1;
            i += 2u;
        }
    } else {
        for (size_t k = 0u; k < n24_chunk; k++) {
            float xl0 = in_l[i], xr0 = src_r[i];
#ifdef DUBSPECIAL_HOST_TEST
            if (!dsp_isfinitef(xl0)) xl0 = 0.0f;
            if (!dsp_isfinitef(xr0)) xr0 = 0.0f;
#endif
            const float bl0 = b0 * xl0, yl0 = bl0 + z1l;
            z1l = (bl0 + bl0) - a1 * yl0 + z2l; z2l = bl0 - a2 * yl0;
            const float br0 = b0 * xr0, yr0 = br0 + z1r;
            z1r = (br0 + br0) - a1 * yr0 + z2r; z2r = br0 - a2 * yr0;

            float yl1 = yl0, yr1 = yr0;
            if (i + 1u < frames) {
                float xl1 = in_l[i + 1u], xr1 = src_r[i + 1u];
#ifdef DUBSPECIAL_HOST_TEST
                if (!dsp_isfinitef(xl1)) xl1 = 0.0f;
                if (!dsp_isfinitef(xr1)) xr1 = 0.0f;
#endif
                const float bl1 = b0 * xl1; yl1 = bl1 + z1l;
                z1l = (bl1 + bl1) - a1 * yl1 + z2l; z2l = bl1 - a2 * yl1;
                const float br1 = b0 * xr1; yr1 = br1 + z1r;
                z1r = (br1 + br1) - a1 * yr1 + z2r; z2r = br1 - a2 * yr1;
                i += 2u;
            } else {
                i++;
            }

            const float ol = 0.125f * (p0l + yl1) + 0.375f * (p1l + yl0);
            const float or_ = 0.125f * (p0r + yr1) + 0.375f * (p1r + yr0);
            x24_l[k] = ol;
            x24_r[k] = or_;
            energy += ol * ol + or_ * or_;
            p0l = yl0; p1l = yl1;
            p0r = yr0; p1r = yr1;
        }
    }

#ifdef DUBSPECIAL_HOST_TEST
    d->aa_in_l.z1 = dsp_flush_denormalf(z1l, 1e-15f);
    d->aa_in_l.z2 = dsp_flush_denormalf(z2l, 1e-15f);
    d->aa_in_r.z1 = dsp_flush_denormalf(z1r, 1e-15f);
    d->aa_in_r.z2 = dsp_flush_denormalf(z2r, 1e-15f);
#else
    d->aa_in_l.z1 = z1l; d->aa_in_l.z2 = z2l;
    d->aa_in_r.z1 = z1r; d->aa_in_r.z2 = z2r;
#endif
    d->ds_prev0_l = p0l; d->ds_prev1_l = p1l;
    d->ds_prev0_r = p0r; d->ds_prev1_r = p1r;
    return energy;
}

static __attribute__((noinline)) void delay_subblock_control(delay_varispeed_t *d,
                                                             const delay_block_cfg_t *cfg,
                                                             size_t n24_chunk,
                                                             float *d_l0_out,
                                                             float *d_r0_out,
                                                             float *d_l_step_out,
                                                             float *d_r_step_out,
                                                             float *erase_g0_out,
                                                             float *erase_g_step_out) {
    const float max_d_clamp = (float)(DELAY_VARISPEED_BUF_SIZE - 6u);
    const float fn24 = (float)n24_chunk;
    const float inv_n24 = 1.0f / fn24;

    /* Sub-block ERASE timer & fade ramp */
    bool erasing = d->erasing_param || (d->erase_samples_left > 0u);
    if (d->erase_samples_left > 0u) {
        d->erase_samples_left = (d->erase_samples_left > (uint32_t)n24_chunk)
            ? (d->erase_samples_left - (uint32_t)n24_chunk)
            : 0u;
        erasing = d->erasing_param || (d->erase_samples_left > 0u);
    }
    const float target_in_gate = erasing ? 0.0f : cfg->target_in_gate;
    const float target_erase_out = erasing ? 0.0f : 1.0f;
    const float target_fb = erasing ? 0.0f : cfg->target_fb;

    const float erase_g0 = d->erase_out_gain;
    const float erase_alpha_blk = 1.0f - fast_exp_neg(cfg->erase_alpha * fn24);
    const float erase_g1 = erase_g0 + (target_erase_out - erase_g0) * erase_alpha_blk;
    d->erase_out_gain = erase_g1;
    *erase_g0_out = erase_g0;
    *erase_g_step_out = (erase_g1 - erase_g0) * inv_n24;

    if (erasing && !d->erase_buf_cleared && erase_g1 < 0.002f) {
        d->valid_samples = 0u;
        dsp_zero_words(&d->ch_l, sizeof(d->ch_l));
        dsp_zero_words(&d->ch_r, sizeof(d->ch_r));
        d->ox_lp_state_l = 0.0f; d->ox_lp_state_r = 0.0f;
        d->loop_energy_ema = 0.0f;
        d->opto_env = 0.0f;
        d->hf_erase_env = 0.0f;
        d->erase_buf_cleared = true;
    }

    /* Sub-block parameter smoothing */
    const float p_alpha_blk = 1.0f - fast_exp_neg(cfg->param_alpha * fn24);
    d->cur_fb        += (target_fb - d->cur_fb) * p_alpha_blk;
    d->cur_tap2      += (d->tap2_gain - d->cur_tap2) * p_alpha_blk;
    d->cur_ping_pong += (cfg->target_pp - d->cur_ping_pong) * p_alpha_blk;
    d->cur_in_gate   += (target_in_gate - d->cur_in_gate) * p_alpha_blk;
    d->cur_hp_alpha  += (cfg->target_hp_alpha - d->cur_hp_alpha) * p_alpha_blk;
    d->cur_lp_alpha  += (cfg->target_lp_alpha - d->cur_lp_alpha) * p_alpha_blk;

    /* Sub-block head carriage slew & wow/flutter LFO with linear ramp.
     * Minimum 98.0f guarantees 0.6667x tap2 (65.3f > 64+1) never overlaps same-chunk writes. */
    const float mod0 = fast_sin_turns(d->lfo_phase) * cfg->mod_depth_samp;
    const float d_l0 = dsp_clampf(d->cur_delay_l + mod0, 98.0f, max_d_clamp);
    const float d_r0 = dsp_clampf(d->cur_delay_r - mod0, 98.0f, max_d_clamp);

    if (d->quantized) {
        const float q_alpha = 1.0f - fast_exp_neg(cfg->slew_alpha_q * fn24);
        d->cur_delay_l += (cfg->target_delay_l - d->cur_delay_l) * q_alpha;
        d->cur_delay_r += (cfg->target_delay_r - d->cur_delay_r) * q_alpha;
        d->vel_delay_l = 0.0f;
        d->vel_delay_r = 0.0f;
    } else {
        const float dt_blk = cfg->dt * fn24;
        const float acc_l = cfg->w0_sq * (cfg->target_delay_l - d->cur_delay_l) - cfg->two_w0 * d->vel_delay_l;
        d->vel_delay_l += acc_l * dt_blk;
        d->cur_delay_l += d->vel_delay_l * dt_blk;

        const float acc_r = cfg->w0_sq * (cfg->target_delay_r - d->cur_delay_r) - cfg->two_w0 * d->vel_delay_r;
        d->vel_delay_r += acc_r * dt_blk;
        d->cur_delay_r += d->vel_delay_r * dt_blk;
    }
    d->cur_delay_l = dsp_clampf(d->cur_delay_l, 98.0f, max_d_clamp);
    d->cur_delay_r = dsp_clampf(d->cur_delay_r, 98.0f, max_d_clamp);

    d->lfo_phase += cfg->lfo_inc * fn24;
    if (d->lfo_phase >= 1.0f) d->lfo_phase -= (float)(int)d->lfo_phase;
    const float mod1 = fast_sin_turns(d->lfo_phase) * cfg->mod_depth_samp;
    const float d_l1 = dsp_clampf(d->cur_delay_l + mod1, 98.0f, max_d_clamp);
    const float d_r1 = dsp_clampf(d->cur_delay_r - mod1, 98.0f, max_d_clamp);

    *d_l0_out = d_l0;
    *d_r0_out = d_r0;
    *d_l_step_out = (d_l1 - d_l0) * inv_n24;
    *d_r_step_out = (d_r1 - d_r0) * inv_n24;
}

static __attribute__((noinline)) void delay_chunk_24k_read(const delay_varispeed_t *d,
                                                           float *raw_l_out,
                                                           float *raw_r_out,
                                                           float *t2_l_out,
                                                           float *t2_r_out,
                                                           size_t n24_chunk,
                                                           float d_l,
                                                           float d_r,
                                                           float d_l_step,
                                                           float d_r_step,
                                                           float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const uint32_t v_base = d->valid_samples;
    const bool has_tap2 = (tap2 > 0.001f);

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t wi = (w_base + (uint32_t)idx) & mask;
        uint32_t vi = v_base + (uint32_t)idx;
        if (vi > DELAY_VARISPEED_BUF_SIZE) vi = DELAY_VARISPEED_BUF_SIZE;

        const float rl = hermite4_q214_valid(d->buf_l, mask, wi, vi, d_l);
#if DELAY_VARISPEED_STEREO
        const float rr = hermite4_q214_valid(d->buf_r, mask, wi, vi, d_r);
#else
        const float rr = rl;
#endif
        raw_l_out[idx] = rl;
        raw_r_out[idx] = rr;

        if (has_tap2) {
            const float tl = hermite4_q214_valid(d->buf_l, mask, wi, vi, d_l * 0.6667f) * tap2;
#if DELAY_VARISPEED_STEREO
            const float tr = hermite4_q214_valid(d->buf_r, mask, wi, vi, d_r * 0.6667f) * tap2;
#else
            const float tr = tl;
#endif
            t2_l_out[idx] = tl;
            t2_r_out[idx] = tr;
        }

        d_l += d_l_step;
        d_r += d_r_step;
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_read_lin(const delay_varispeed_t *d,
                                                               float *raw_l_out,
                                                               float *raw_r_out,
                                                               float *t2_l_out,
                                                               float *t2_r_out,
                                                               size_t n24_chunk,
                                                               float d_l,
                                                               float d_r,
                                                               float d_l_step,
                                                               float d_r_step,
                                                               float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const bool has_tap2 = (tap2 > 0.001f);
    const float buf_sz_f = (float)DELAY_VARISPEED_BUF_SIZE;
    const float inv_s = DELAY_Q214_INV_SCALE;
    const float t2_scale = tap2 * inv_s;

    /* Q14.14 fixed-point phase accumulators (14 integer + 14 frac bits, zero float floor) */
    float rpl0 = (float)w_base - d_l;
    while (rpl0 < 0.0f) rpl0 += buf_sz_f;
    while (rpl0 >= buf_sz_f) rpl0 -= buf_sz_f;
    uint32_t pos_l = (uint32_t)(rpl0 * 16384.0f);
    const uint32_t step_l = (uint32_t)((1.0f - d_l_step) * 16384.0f + 0.5f);

#if DELAY_VARISPEED_STEREO
    float rpr0 = (float)w_base - d_r;
    while (rpr0 < 0.0f) rpr0 += buf_sz_f;
    while (rpr0 >= buf_sz_f) rpr0 -= buf_sz_f;
    uint32_t pos_r = (uint32_t)(rpr0 * 16384.0f);
    const uint32_t step_r = (uint32_t)((1.0f - d_r_step) * 16384.0f + 0.5f);
#endif

    const int16_t *bl = d->buf_l;
#if DELAY_VARISPEED_STEREO
    const int16_t *br = d->buf_r;
#endif

    if (!has_tap2) {
        for (size_t idx = 0u; idx < n24_chunk; idx++) {
            const uint32_t i0l = (pos_l >> 14) & mask;
            const int32_t fl = (int32_t)(pos_l & 0x3FFFu);
            const int32_t x0l = (int32_t)bl[i0l];
            const int32_t x1l = (int32_t)bl[(i0l + 1u) & mask];
            raw_l_out[idx] = (float)(x0l + (((x1l - x0l) * fl) >> 14)) * inv_s;
            pos_l += step_l;

#if DELAY_VARISPEED_STEREO
            const uint32_t i0r = (pos_r >> 14) & mask;
            const int32_t fr = (int32_t)(pos_r & 0x3FFFu);
            const int32_t x0r = (int32_t)br[i0r];
            const int32_t x1r = (int32_t)br[(i0r + 1u) & mask];
            raw_r_out[idx] = (float)(x0r + (((x1r - x0r) * fr) >> 14)) * inv_s;
            pos_r += step_r;
#else
            raw_r_out[idx] = raw_l_out[idx];
#endif
        }
        return;
    }

    float tpl0 = (float)w_base - d_l * 0.6667f;
    while (tpl0 < 0.0f) tpl0 += buf_sz_f;
    while (tpl0 >= buf_sz_f) tpl0 -= buf_sz_f;
    uint32_t pos_tl = (uint32_t)(tpl0 * 16384.0f);
    const uint32_t step_tl = (uint32_t)((1.0f - d_l_step * 0.6667f) * 16384.0f + 0.5f);

#if DELAY_VARISPEED_STEREO
    float tpr0 = (float)w_base - d_r * 0.6667f;
    while (tpr0 < 0.0f) tpr0 += buf_sz_f;
    while (tpr0 >= buf_sz_f) tpr0 -= buf_sz_f;
    uint32_t pos_tr = (uint32_t)(tpr0 * 16384.0f);
    const uint32_t step_tr = (uint32_t)((1.0f - d_r_step * 0.6667f) * 16384.0f + 0.5f);
#endif

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t i0l = (pos_l >> 14) & mask;
        const int32_t fl = (int32_t)(pos_l & 0x3FFFu);
        const int32_t x0l = (int32_t)bl[i0l];
        const int32_t x1l = (int32_t)bl[(i0l + 1u) & mask];
        raw_l_out[idx] = (float)(x0l + (((x1l - x0l) * fl) >> 14)) * inv_s;
        pos_l += step_l;

        const uint32_t j0l = (pos_tl >> 14) & mask;
        const int32_t gfl = (int32_t)(pos_tl & 0x3FFFu);
        const int32_t y0l = (int32_t)bl[j0l];
        const int32_t y1l = (int32_t)bl[(j0l + 1u) & mask];
        t2_l_out[idx] = (float)(y0l + (((y1l - y0l) * gfl) >> 14)) * t2_scale;
        pos_tl += step_tl;

#if DELAY_VARISPEED_STEREO
        const uint32_t i0r = (pos_r >> 14) & mask;
        const int32_t fr = (int32_t)(pos_r & 0x3FFFu);
        const int32_t x0r = (int32_t)br[i0r];
        const int32_t x1r = (int32_t)br[(i0r + 1u) & mask];
        raw_r_out[idx] = (float)(x0r + (((x1r - x0r) * fr) >> 14)) * inv_s;
        pos_r += step_r;

        const uint32_t j0r = (pos_tr >> 14) & mask;
        const int32_t gfr = (int32_t)(pos_tr & 0x3FFFu);
        const int32_t y0r = (int32_t)br[j0r];
        const int32_t y1r = (int32_t)br[(j0r + 1u) & mask];
        t2_r_out[idx] = (float)(y0r + (((y1r - y0r) * gfr) >> 14)) * t2_scale;
        pos_tr += step_tr;
#else
        raw_r_out[idx] = raw_l_out[idx];
        t2_r_out[idx] = t2_l_out[idx];
#endif
    }
}

/* Q14.14 fast-path 4-tap Hermite reader (zero noinline hermite4_q214_valid calls) */
static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_read_hermite_fast(const delay_varispeed_t *d,
                                                                        float *raw_l_out,
                                                                        float *raw_r_out,
                                                                        float *t2_l_out,
                                                                        float *t2_r_out,
                                                                        size_t n24_chunk,
                                                                        float d_l,
                                                                        float d_r,
                                                                        float d_l_step,
                                                                        float d_r_step,
                                                                        float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const bool has_tap2 = (tap2 > 0.001f);
    const float buf_sz_f = (float)DELAY_VARISPEED_BUF_SIZE;
    const float inv_s = DELAY_Q214_INV_SCALE;
    const float inv_q14 = 1.0f / 16384.0f;
    const float t2_scale = tap2 * inv_s;

    float rpl0 = (float)w_base - d_l;
    while (rpl0 < 0.0f) rpl0 += buf_sz_f;
    while (rpl0 >= buf_sz_f) rpl0 -= buf_sz_f;
    uint32_t pos_l = (uint32_t)(rpl0 * 16384.0f);
    const uint32_t step_l = (uint32_t)((1.0f - d_l_step) * 16384.0f + 0.5f);

#if DELAY_VARISPEED_STEREO
    float rpr0 = (float)w_base - d_r;
    while (rpr0 < 0.0f) rpr0 += buf_sz_f;
    while (rpr0 >= buf_sz_f) rpr0 -= buf_sz_f;
    uint32_t pos_r = (uint32_t)(rpr0 * 16384.0f);
    const uint32_t step_r = (uint32_t)((1.0f - d_r_step) * 16384.0f + 0.5f);
    const int16_t *br = d->buf_r;
#endif
    const int16_t *bl = d->buf_l;

    uint32_t pos_tl = 0u, step_tl = 0u;
#if DELAY_VARISPEED_STEREO
    uint32_t pos_tr = 0u, step_tr = 0u;
#endif
    if (has_tap2) {
        float tpl0 = (float)w_base - d_l * 0.6667f;
        while (tpl0 < 0.0f) tpl0 += buf_sz_f;
        while (tpl0 >= buf_sz_f) tpl0 -= buf_sz_f;
        pos_tl = (uint32_t)(tpl0 * 16384.0f);
        step_tl = (uint32_t)((1.0f - d_l_step * 0.6667f) * 16384.0f + 0.5f);
#if DELAY_VARISPEED_STEREO
        float tpr0 = (float)w_base - d_r * 0.6667f;
        while (tpr0 < 0.0f) tpr0 += buf_sz_f;
        while (tpr0 >= buf_sz_f) tpr0 -= buf_sz_f;
        pos_tr = (uint32_t)(tpr0 * 16384.0f);
        step_tr = (uint32_t)((1.0f - d_r_step * 0.6667f) * 16384.0f + 0.5f);
#endif
    }

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t u0l = (pos_l >> 14) & mask;
        const float fl = (float)(pos_l & 0x3FFFu) * inv_q14;
        const float lm1 = (float)bl[(u0l - 1u) & mask];
        const float l0  = (float)bl[u0l];
        const float l1  = (float)bl[(u0l + 1u) & mask];
        const float l2  = (float)bl[(u0l + 2u) & mask];
        const float lc1 = 0.5f * (l1 - lm1);
        const float lc2 = lm1 - 2.5f * l0 + 2.0f * l1 - 0.5f * l2;
        const float lc3 = 0.5f * (l2 - lm1) + 1.5f * (l0 - l1);
        raw_l_out[idx] = (((lc3 * fl + lc2) * fl + lc1) * fl + l0) * inv_s;
        pos_l += step_l;

#if DELAY_VARISPEED_STEREO
        const uint32_t u0r = (pos_r >> 14) & mask;
        const float fr = (float)(pos_r & 0x3FFFu) * inv_q14;
        const float rm1 = (float)br[(u0r - 1u) & mask];
        const float r0  = (float)br[u0r];
        const float r1  = (float)br[(u0r + 1u) & mask];
        const float r2  = (float)br[(u0r + 2u) & mask];
        const float rc1 = 0.5f * (r1 - rm1);
        const float rc2 = rm1 - 2.5f * r0 + 2.0f * r1 - 0.5f * r2;
        const float rc3 = 0.5f * (r2 - rm1) + 1.5f * (r0 - r1);
        raw_r_out[idx] = (((rc3 * fr + rc2) * fr + rc1) * fr + r0) * inv_s;
        pos_r += step_r;
#else
        raw_r_out[idx] = raw_l_out[idx];
#endif

        if (has_tap2) {
            const uint32_t j0l = (pos_tl >> 14) & mask;
            const float gfl = (float)(pos_tl & 0x3FFFu) * inv_q14;
            const float tlm1 = (float)bl[(j0l - 1u) & mask];
            const float tl0  = (float)bl[j0l];
            const float tl1  = (float)bl[(j0l + 1u) & mask];
            const float tl2  = (float)bl[(j0l + 2u) & mask];
            const float tc1 = 0.5f * (tl1 - tlm1);
            const float tc2 = tlm1 - 2.5f * tl0 + 2.0f * tl1 - 0.5f * tl2;
            const float tc3 = 0.5f * (tl2 - tlm1) + 1.5f * (tl0 - tl1);
            t2_l_out[idx] = (((tc3 * gfl + tc2) * gfl + tc1) * gfl + tl0) * t2_scale;
            pos_tl += step_tl;
#if DELAY_VARISPEED_STEREO
            const uint32_t j0r = (pos_tr >> 14) & mask;
            const float gfr = (float)(pos_tr & 0x3FFFu) * inv_q14;
            const float trm1 = (float)br[(j0r - 1u) & mask];
            const float tr0  = (float)br[j0r];
            const float tr1  = (float)br[(j0r + 1u) & mask];
            const float tr2  = (float)br[(j0r + 2u) & mask];
            const float uc1 = 0.5f * (tr1 - trm1);
            const float uc2 = trm1 - 2.5f * tr0 + 2.0f * tr1 - 0.5f * tr2;
            const float uc3 = 0.5f * (tr2 - trm1) + 1.5f * (tr0 - tr1);
            t2_r_out[idx] = (((uc3 * gfr + uc2) * gfr + uc1) * gfr + tr0) * t2_scale;
            pos_tr += step_tr;
#else
            t2_r_out[idx] = t2_l_out[idx];
#endif
        }
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_read_hermite_fast_mono(const delay_varispeed_t *d,
                                                                             float *raw_l_out,
                                                                             float *t2_l_out,
                                                                             size_t n24_chunk,
                                                                             float d_l,
                                                                             float d_l_step,
                                                                             float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const bool has_tap2 = (tap2 > 0.001f);
    const float buf_sz_f = (float)DELAY_VARISPEED_BUF_SIZE;
    const float inv_s = DELAY_Q214_INV_SCALE;
    const float inv_q14 = 1.0f / 16384.0f;
    const float t2_scale = tap2 * inv_s;
    const int16_t *bl = d->buf_l;

    float rpl0 = (float)w_base - d_l;
    while (rpl0 < 0.0f) rpl0 += buf_sz_f;
    while (rpl0 >= buf_sz_f) rpl0 -= buf_sz_f;
    uint32_t pos_l = (uint32_t)(rpl0 * 16384.0f);
    const uint32_t step_l = (uint32_t)((1.0f - d_l_step) * 16384.0f + 0.5f);

    uint32_t pos_tl = 0u, step_tl = 0u;
    if (has_tap2) {
        float tpl0 = (float)w_base - d_l * 0.6667f;
        while (tpl0 < 0.0f) tpl0 += buf_sz_f;
        while (tpl0 >= buf_sz_f) tpl0 -= buf_sz_f;
        pos_tl = (uint32_t)(tpl0 * 16384.0f);
        step_tl = (uint32_t)((1.0f - d_l_step * 0.6667f) * 16384.0f + 0.5f);
    }

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t u0l = (pos_l >> 14) & mask;
        const float fl = (float)(pos_l & 0x3FFFu) * inv_q14;
        const float lm1 = (float)bl[(u0l - 1u) & mask];
        const float l0  = (float)bl[u0l];
        const float l1  = (float)bl[(u0l + 1u) & mask];
        const float l2  = (float)bl[(u0l + 2u) & mask];
        const float lc1 = 0.5f * (l1 - lm1);
        const float lc2 = lm1 - 2.5f * l0 + 2.0f * l1 - 0.5f * l2;
        const float lc3 = 0.5f * (l2 - lm1) + 1.5f * (l0 - l1);
        raw_l_out[idx] = (((lc3 * fl + lc2) * fl + lc1) * fl + l0) * inv_s;
        pos_l += step_l;

        if (has_tap2) {
            const uint32_t j0l = (pos_tl >> 14) & mask;
            const float gfl = (float)(pos_tl & 0x3FFFu) * inv_q14;
            const float tlm1 = (float)bl[(j0l - 1u) & mask];
            const float tl0  = (float)bl[j0l];
            const float tl1  = (float)bl[(j0l + 1u) & mask];
            const float tl2  = (float)bl[(j0l + 2u) & mask];
            const float tc1 = 0.5f * (tl1 - tlm1);
            const float tc2 = tlm1 - 2.5f * tl0 + 2.0f * tl1 - 0.5f * tl2;
            const float tc3 = 0.5f * (tl2 - tlm1) + 1.5f * (tl0 - tl1);
            t2_l_out[idx] = (((tc3 * gfl + tc2) * gfl + tc1) * gfl + tl0) * t2_scale;
            pos_tl += step_tl;
        }
    }
}

static __attribute__((noinline)) SP1_DSP_HOT float delay_tape_filter_1ch(delay_tape_ch_t *st,
                                                             const delay_block_cfg_t *cfg,
                                                             const delay_varispeed_t *d,
                                                             float *buf,
                                                             size_t n) {
    const float k = cfg->drive_k;
    const float bias = cfg->bias;
    const float c_bias = cfg->c_bias;
    const float inv_k_g = cfg->inv_k_g;
    const float dc_a = cfg->dc_alpha;
    const float hp_a = d->cur_hp_alpha;
    const float lp_a = d->cur_lp_alpha;
    const float hb_g = d->hb_g, hb_a1 = d->hb_a1, hb_a2 = d->hb_a2, hb_k = d->hb_k;
    const float ap0 = d->ap_coeffs[0], ap1 = d->ap_coeffs[1];

    float hp_i = st->hp_i, hp_o = st->hp_o;
    float hb1 = st->hb1,   hb2 = st->hb2;
    float lp = st->lp;
    float ap0s = st->ap0,  ap1s = st->ap1;
    float dc_i = st->dc_i, dc_o = st->dc_o;
    float hf_acc = 0.0f;

    for (size_t idx = 0u; idx < n; idx++) {
        const float raw = buf[idx];
        hp_o = hp_a * (hp_o + raw - hp_i);
        hp_i = raw;

        /* Exact 95 Hz head-bump SVF (4-op state update: v2 = hb2 + g*v1; s = 2*v - s) */
        const float v3 = hp_o - hb2;
        const float v1 = hb_a1 * hb1 + hb_a2 * v3;
        const float v2 = hb2 + hb_g * v1;
        hb1 = (v1 + v1) - hb1;
        hb2 = (v2 + v2) - hb2;
        const float v = hp_o + 0.10f * v1 * hb_k;

        lp += (v - lp) * lp_a;
        const float hf = v - lp;
        hf_acc += hf * hf;

        const float s = ap0 * lp + ap0s; ap0s = lp - ap0 * s;
        const float y = ap1 * s  + ap1s; ap1s = s  - ap1 * y;

        const float sat = (fast_tanh(k * (y + bias)) - c_bias) * inv_k_g;
        dc_o = dc_a * (dc_o + sat - dc_i);
        dc_i = sat;
        buf[idx] = dc_o;
    }

    st->hp_i = hp_i; st->hp_o = hp_o;
    st->hb1 = hb1;   st->hb2 = hb2;
    st->lp = lp;
    st->ap0 = ap0s;  st->ap1 = ap1s;
    st->dc_i = dc_i; st->dc_o = dc_o;
    return hf_acc;
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_tape_filter(delay_varispeed_t *d,
                                                                  const delay_block_cfg_t *cfg,
                                                                  float *buf_l,
                                                                  float *buf_r,
                                                                  size_t n24_chunk) {
    const float hf_l = delay_tape_filter_1ch(&d->ch_l, cfg, d, buf_l, n24_chunk);
    const float hf_r = delay_tape_filter_1ch(&d->ch_r, cfg, d, buf_r, n24_chunk);
    d->hf_energy_acc += 0.5f * (hf_l + hf_r);
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_digi_filter(delay_varispeed_t *d,
                                                                  const delay_block_cfg_t *cfg,
                                                                  float *buf_l,
                                                                  float *buf_r,
                                                                  size_t n24_chunk) {
    const float dc_a = cfg->dc_alpha;
    const float hp_a = d->cur_hp_alpha;
    const float lp_a = d->cur_lp_alpha;
    const float knee = 0.92f, head = 0.26f, inv_head = 3.84615385f;

    float hp_il = d->ch_l.hp_i, hp_ol = d->ch_l.hp_o;
    float hp_ir = d->ch_r.hp_i, hp_or = d->ch_r.hp_o;
    float lp_l = d->ch_l.lp, lp_r = d->ch_r.lp;
    float dc_il = d->ch_l.dc_i, dc_ol = d->ch_l.dc_o;
    float dc_ir = d->ch_r.dc_i, dc_or = d->ch_r.dc_o;
    float hf_acc = d->hf_energy_acc;

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const float raw_l = buf_l[idx];
        const float raw_r = buf_r[idx];
        hp_ol = hp_a * (hp_ol + raw_l - hp_il); hp_il = raw_l;
        hp_or = hp_a * (hp_or + raw_r - hp_ir); hp_ir = raw_r;

        lp_l += (hp_ol - lp_l) * lp_a;
        lp_r += (hp_or - lp_r) * lp_a;
        const float hfl = hp_ol - lp_l, hfr = hp_or - lp_r;
        hf_acc += 0.5f * (hfl * hfl + hfr * hfr);

        dc_ol = dc_a * (dc_ol + lp_l - dc_il); dc_il = lp_l;
        dc_or = dc_a * (dc_or + lp_r - dc_ir); dc_ir = lp_r;

        const float al = fabsf(dc_ol);
        if (al > knee) {
            const float s = knee + head * fast_tanh((al - knee) * inv_head);
            dc_ol = (dc_ol < 0.0f) ? -s : s;
        }
        const float ar = fabsf(dc_or);
        if (ar > knee) {
            const float s = knee + head * fast_tanh((ar - knee) * inv_head);
            dc_or = (dc_or < 0.0f) ? -s : s;
        }

        buf_l[idx] = dc_ol;
        buf_r[idx] = dc_or;
    }

    d->ch_l.hp_i = hp_il; d->ch_l.hp_o = hp_ol;
    d->ch_r.hp_i = hp_ir; d->ch_r.hp_o = hp_or;
    d->ch_l.lp = lp_l; d->ch_r.lp = lp_r;
    d->ch_l.dc_i = dc_il; d->ch_l.dc_o = dc_ol;
    d->ch_r.dc_i = dc_ir; d->ch_r.dc_o = dc_or;
    d->hf_energy_acc = hf_acc;
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_write(delay_varispeed_t *d,
                                                            bool is_tape,
                                                            bool has_tap2,
                                                            const float *x24_l,
                                                            const float *x24_r,
                                                            float *y24_l,
                                                            float *y24_r,
                                                            const float *t2_l,
                                                            const float *t2_r,
                                                            size_t n24_chunk,
                                                            float erase_g,
                                                            float erase_g_step) {
    const float ox_a = d->ox_lp_alpha;
    const float fb = d->cur_fb;
    const float pp = d->cur_ping_pong;
    const float straight = 1.0f - pp;
    const float in_gate = d->cur_in_gate;
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;

    float ox_l = d->ox_lp_state_l, ox_r = d->ox_lp_state_r;
    float blk_acc = d->block_energy_acc;
    uint32_t w_idx = d->w_idx;
    uint32_t valid = d->valid_samples;

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const float dc_ol = y24_l[idx];
        const float dc_or = y24_r[idx];
        float fbs_l = dc_ol, fbs_r = dc_or;
        if (is_tape) {
            ox_l += (dc_ol - ox_l) * ox_a;
            ox_r += (dc_or - ox_r) * ox_a;
            fbs_l = ox_l;
            fbs_r = ox_r;
        }

        float fbl = x24_l[idx] * in_gate + (fbs_l * straight + fbs_r * pp) * fb;
        float fbr = x24_r[idx] * in_gate + (fbs_r * straight + fbs_l * pp) * fb;
        /* Smooth Q2.14 headroom guard: single-compare x^2 > 2.25f, zero cost below +-1.50 */
        if (fbl * fbl > 2.25f) {
            const float s = 1.50f + 0.45f * fast_tanh((fabsf(fbl) - 1.50f) * 2.2222222f);
            fbl = (fbl < 0.0f) ? -s : s;
        }
        if (fbr * fbr > 2.25f) {
            const float s = 1.50f + 0.45f * fast_tanh((fabsf(fbr) - 1.50f) * 2.2222222f);
            fbr = (fbr < 0.0f) ? -s : s;
        }
#ifdef DUBSPECIAL_HOST_TEST
        fbl = dsp_flush_denormalf(fbl, 1e-18f);
        fbr = dsp_flush_denormalf(fbr, 1e-18f);
#endif
#if DELAY_VARISPEED_STEREO
        d->buf_l[w_idx] = delay_q214_encode(fbl);
        d->buf_r[w_idx] = delay_q214_encode(fbr);
#else
        d->buf_l[w_idx] = delay_q214_encode(0.5f * (fbl + fbr));
#endif
        w_idx = (w_idx + 1u) & mask;
        if (valid < DELAY_VARISPEED_BUF_SIZE) valid++;

        float out_l = (dc_ol + (has_tap2 ? t2_l[idx] : 0.0f)) * erase_g;
        float out_r = (dc_or + (has_tap2 ? t2_r[idx] : 0.0f)) * erase_g;
#ifdef DUBSPECIAL_HOST_TEST
        out_l = dsp_flush_denormalf(out_l, 1e-15f);
        out_r = dsp_flush_denormalf(out_r, 1e-15f);
#endif
        blk_acc += 0.5f * (out_l * out_l + out_r * out_r);
        y24_l[idx] = out_l;
        y24_r[idx] = out_r;
        erase_g += erase_g_step;
    }

    d->ox_lp_state_l = ox_l;
    d->ox_lp_state_r = ox_r;
    d->block_energy_acc = blk_acc;
    d->env_sample_acc += (uint32_t)n24_chunk;
    d->w_idx = w_idx;
    d->valid_samples = valid;
}

static __attribute__((noinline)) SP1_DSP_HOT float delay_upsample_chunk(delay_varispeed_t *d,
                                                            const float *y24_l,
                                                            const float *y24_r,
                                                            float *out_l,
                                                            float *dst_r,
                                                            size_t *io_i,
                                                            size_t frames,
                                                            size_t n24_chunk) {
    size_t i = *io_i;
    float p2_l = d->prev2_y24_l, p2_r = d->prev2_y24_r;
    float prev_l = d->prev_y24_l, prev_r = d->prev_y24_r;
    float cur_l = d->cur_y24_l, cur_r = d->cur_y24_r;
    float energy = 0.0f;

    /* 4-tap cubic/half-band midpoint interpolation (zero linear-slope kink at 24 kHz) */
    for (size_t k = 0u; k < n24_chunk; k++) {
        const float next_l = y24_l[k];
        const float next_r = y24_r[k];
        const float y0_l = 0.5625f * (prev_l + cur_l) - 0.0625f * (p2_l + next_l);
        const float y0_r = 0.5625f * (prev_r + cur_r) - 0.0625f * (p2_r + next_r);
        p2_l = prev_l; p2_r = prev_r;
        prev_l = cur_l; prev_r = cur_r;
        cur_l = next_l; cur_r = next_r;
        out_l[i] = y0_l;
        if (dst_r != out_l) dst_r[i] = y0_r;

        if (i + 1u < frames) {
            out_l[i + 1u] = prev_l;
            if (dst_r != out_l) dst_r[i + 1u] = prev_r;
            energy += 0.5f * (y0_l * y0_l + y0_r * y0_r + prev_l * prev_l + prev_r * prev_r);
            i += 2u;
        } else {
            energy += 0.5f * (y0_l * y0_l + y0_r * y0_r);
            d->phase_48k = 1u;
            i++;
        }
    }

    d->prev2_y24_l = p2_l;  d->prev2_y24_r = p2_r;
    d->prev_y24_l = prev_l; d->prev_y24_r = prev_r;
    d->cur_y24_l = cur_l;   d->cur_y24_r = cur_r;
    *io_i = i;
    return energy;
}

/* Pre-delay zero-read fast path: encodes input into Q2.14 ring without read/filter/upsample */
static __attribute__((noinline)) SP1_DSP_HOT void delay_write_predelay_chunk(delay_varispeed_t *d,
                                                                 const float *x24_l,
                                                                 const float *x24_r,
                                                                 float *out_l,
                                                                 float *dst_r,
                                                                 size_t *io_i,
                                                                 size_t frames,
                                                                 size_t n24_chunk) {
    const float in_gate = d->cur_in_gate;
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    uint32_t w_idx = d->w_idx;
    uint32_t valid = d->valid_samples;

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        float fbl = x24_l[idx] * in_gate;
        float fbr = x24_r[idx] * in_gate;
        if (fbl * fbl > 2.25f) {
            const float s = 1.50f + 0.45f * fast_tanh((fabsf(fbl) - 1.50f) * 2.2222222f);
            fbl = (fbl < 0.0f) ? -s : s;
        }
        if (fbr * fbr > 2.25f) {
            const float s = 1.50f + 0.45f * fast_tanh((fabsf(fbr) - 1.50f) * 2.2222222f);
            fbr = (fbr < 0.0f) ? -s : s;
        }
#ifdef DUBSPECIAL_HOST_TEST
        fbl = dsp_flush_denormalf(fbl, 1e-18f);
        fbr = dsp_flush_denormalf(fbr, 1e-18f);
#endif
#if DELAY_VARISPEED_STEREO
        d->buf_l[w_idx] = delay_q214_encode(fbl);
        d->buf_r[w_idx] = delay_q214_encode(fbr);
#else
        d->buf_l[w_idx] = delay_q214_encode(0.5f * (fbl + fbr));
#endif
        w_idx = (w_idx + 1u) & mask;
        if (valid < DELAY_VARISPEED_BUF_SIZE) valid++;
    }

    d->w_idx = w_idx;
    d->valid_samples = valid;

    size_t i = *io_i;
    size_t rem = frames - i;
    size_t out_n = n24_chunk * 2u;
    if (out_n > rem) {
        out_n = rem;
        d->phase_48k = 1u;
    }
    dsp_zero_words(out_l + i, out_n * sizeof(float));
    if (dst_r != out_l) {
        dsp_zero_words(dst_r + i, out_n * sizeof(float));
    }
    *io_i = i + out_n;
}

/* Single-channel mono Tape fast path helpers (reuses L scratch buffers, 0 B extra SRAM;
 * mirrors R state & buf_r so switching to Ping-Pong mid-tail is glitch-free). */
static __attribute__((noinline)) SP1_DSP_HOT float delay_downsample_chunk_mono(delay_varispeed_t *d,
                                                                  const float *in_l,
                                                                  const float *src_r,
                                                                  float *x24_l,
                                                                  size_t i,
                                                                  size_t frames,
                                                                  size_t n24_chunk) {
    if (!in_l) {
        biquad_reset(&d->aa_in_l);
        biquad_reset(&d->aa_in_r);
        d->ds_prev0_l = 0.0f; d->ds_prev1_l = 0.0f;
        d->ds_prev0_r = 0.0f; d->ds_prev1_r = 0.0f;
        dsp_zero_words(x24_l, n24_chunk * sizeof(float));
        return 0.0f;
    }
    const bool same_ptr = (src_r == in_l);
    const float b0 = d->aa_in_l.b0;
    const float a1 = d->aa_in_l.a1;
    const float a2 = d->aa_in_l.a2;
    float z1l = d->aa_in_l.z1, z2l = d->aa_in_l.z2;
    float p0l = d->ds_prev0_l, p1l = d->ds_prev1_l;
    float energy = 0.0f;

    if ((frames - i) >= n24_chunk * 2u) {
        for (size_t k = 0u; k < n24_chunk; k++) {
            float x0 = same_ptr ? in_l[i] : (0.5f * (in_l[i] + src_r[i]));
            float x1 = same_ptr ? in_l[i + 1u] : (0.5f * (in_l[i + 1u] + src_r[i + 1u]));
#ifdef DUBSPECIAL_HOST_TEST
            if (!dsp_isfinitef(x0)) x0 = 0.0f;
            if (!dsp_isfinitef(x1)) x1 = 0.0f;
#endif
            const float bl0 = b0 * x0, yl0 = bl0 + z1l;
            z1l = (bl0 + bl0) - a1 * yl0 + z2l; z2l = bl0 - a2 * yl0;
            const float bl1 = b0 * x1, yl1 = bl1 + z1l;
            z1l = (bl1 + bl1) - a1 * yl1 + z2l; z2l = bl1 - a2 * yl1;
            const float ol = 0.125f * (p0l + yl1) + 0.375f * (p1l + yl0);
            x24_l[k] = ol;
            energy += ol * ol;
            p0l = yl0; p1l = yl1;
            i += 2u;
        }
    } else {
        for (size_t k = 0u; k < n24_chunk; k++) {
            float x0 = same_ptr ? in_l[i] : (0.5f * (in_l[i] + src_r[i]));
#ifdef DUBSPECIAL_HOST_TEST
            if (!dsp_isfinitef(x0)) x0 = 0.0f;
#endif
            const float bl0 = b0 * x0, yl0 = bl0 + z1l;
            z1l = (bl0 + bl0) - a1 * yl0 + z2l; z2l = bl0 - a2 * yl0;

            float yl1 = yl0;
            if (i + 1u < frames) {
                float x1 = same_ptr ? in_l[i + 1u] : (0.5f * (in_l[i + 1u] + src_r[i + 1u]));
#ifdef DUBSPECIAL_HOST_TEST
                if (!dsp_isfinitef(x1)) x1 = 0.0f;
#endif
                const float bl1 = b0 * x1; yl1 = bl1 + z1l;
                z1l = (bl1 + bl1) - a1 * yl1 + z2l; z2l = bl1 - a2 * yl1;
                i += 2u;
            } else {
                i++;
            }

            const float ol = 0.125f * (p0l + yl1) + 0.375f * (p1l + yl0);
            x24_l[k] = ol;
            energy += ol * ol;
            p0l = yl0; p1l = yl1;
        }
    }

#ifdef DUBSPECIAL_HOST_TEST
    z1l = dsp_flush_denormalf(z1l, 1e-15f);
    z2l = dsp_flush_denormalf(z2l, 1e-15f);
#endif
    d->aa_in_l.z1 = z1l; d->aa_in_l.z2 = z2l;
    d->aa_in_r.z1 = z1l; d->aa_in_r.z2 = z2l;
    d->ds_prev0_l = p0l; d->ds_prev1_l = p1l;
    d->ds_prev0_r = p0l; d->ds_prev1_r = p1l;
    return energy;
}

static __attribute__((noinline)) void delay_chunk_24k_read_mono(const delay_varispeed_t *d,
                                                                float *raw_l_out,
                                                                float *t2_l_out,
                                                                size_t n24_chunk,
                                                                float d_l,
                                                                float d_l_step,
                                                                float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const uint32_t v_base = d->valid_samples;
    const bool has_tap2 = (tap2 > 0.001f);

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t wi = (w_base + (uint32_t)idx) & mask;
        uint32_t vi = v_base + (uint32_t)idx;
        if (vi > DELAY_VARISPEED_BUF_SIZE) vi = DELAY_VARISPEED_BUF_SIZE;

        raw_l_out[idx] = hermite4_q214_valid(d->buf_l, mask, wi, vi, d_l);
        if (has_tap2) {
            t2_l_out[idx] = hermite4_q214_valid(d->buf_l, mask, wi, vi, d_l * 0.6667f) * tap2;
        }
        d_l += d_l_step;
    }
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_read_lin_mono(const delay_varispeed_t *d,
                                                                    float *raw_l_out,
                                                                    float *t2_l_out,
                                                                    size_t n24_chunk,
                                                                    float d_l,
                                                                    float d_l_step,
                                                                    float tap2) {
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;
    const uint32_t w_base = d->w_idx;
    const bool has_tap2 = (tap2 > 0.001f);
    const float buf_sz_f = (float)DELAY_VARISPEED_BUF_SIZE;
    const float inv_s = DELAY_Q214_INV_SCALE;
    const float t2_scale = tap2 * inv_s;

    float rpl0 = (float)w_base - d_l;
    while (rpl0 < 0.0f) rpl0 += buf_sz_f;
    while (rpl0 >= buf_sz_f) rpl0 -= buf_sz_f;
    uint32_t pos_l = (uint32_t)(rpl0 * 16384.0f);
    const uint32_t step_l = (uint32_t)((1.0f - d_l_step) * 16384.0f + 0.5f);
    const int16_t *bl = d->buf_l;

    if (!has_tap2) {
        for (size_t idx = 0u; idx < n24_chunk; idx++) {
            const uint32_t i0l = (pos_l >> 14) & mask;
            const int32_t fl = (int32_t)(pos_l & 0x3FFFu);
            const int32_t x0l = (int32_t)bl[i0l];
            const int32_t x1l = (int32_t)bl[(i0l + 1u) & mask];
            raw_l_out[idx] = (float)(x0l + (((x1l - x0l) * fl) >> 14)) * inv_s;
            pos_l += step_l;
        }
        return;
    }

    float tpl0 = (float)w_base - d_l * 0.6667f;
    while (tpl0 < 0.0f) tpl0 += buf_sz_f;
    while (tpl0 >= buf_sz_f) tpl0 -= buf_sz_f;
    uint32_t pos_tl = (uint32_t)(tpl0 * 16384.0f);
    const uint32_t step_tl = (uint32_t)((1.0f - d_l_step * 0.6667f) * 16384.0f + 0.5f);

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const uint32_t i0l = (pos_l >> 14) & mask;
        const int32_t fl = (int32_t)(pos_l & 0x3FFFu);
        const int32_t x0l = (int32_t)bl[i0l];
        const int32_t x1l = (int32_t)bl[(i0l + 1u) & mask];
        raw_l_out[idx] = (float)(x0l + (((x1l - x0l) * fl) >> 14)) * inv_s;
        pos_l += step_l;

        const uint32_t j0l = (pos_tl >> 14) & mask;
        const int32_t gfl = (int32_t)(pos_tl & 0x3FFFu);
        const int32_t y0l = (int32_t)bl[j0l];
        const int32_t y1l = (int32_t)bl[(j0l + 1u) & mask];
        t2_l_out[idx] = (float)(y0l + (((y1l - y0l) * gfl) >> 14)) * t2_scale;
        pos_tl += step_tl;
    }
}

static __attribute__((noinline)) void delay_chunk_24k_tape_filter_mono(delay_varispeed_t *d,
                                                                       const delay_block_cfg_t *cfg,
                                                                       float *buf_l,
                                                                       size_t n24_chunk) {
    const float hf_l = delay_tape_filter_1ch(&d->ch_l, cfg, d, buf_l, n24_chunk);
    d->ch_r = d->ch_l;
    d->hf_energy_acc += hf_l;
}

static __attribute__((noinline)) SP1_DSP_HOT void delay_chunk_24k_write_mono(delay_varispeed_t *d,
                                                                 bool has_tap2,
                                                                 const float *x24_l,
                                                                 float *y24_l,
                                                                 const float *t2_l,
                                                                 size_t n24_chunk,
                                                                 float erase_g,
                                                                 float erase_g_step) {
    const float ox_a = d->ox_lp_alpha;
    const float fb = d->cur_fb;
    const float in_gate = d->cur_in_gate;
    const uint32_t mask = DELAY_VARISPEED_BUF_MASK;

    float ox_l = d->ox_lp_state_l;
    float blk_acc = d->block_energy_acc;
    uint32_t w_idx = d->w_idx;
    uint32_t valid = d->valid_samples;

    for (size_t idx = 0u; idx < n24_chunk; idx++) {
        const float dc_ol = y24_l[idx];
        ox_l += (dc_ol - ox_l) * ox_a;
        float fbl = x24_l[idx] * in_gate + ox_l * fb;
        if (fbl * fbl > 2.25f) {
            const float s = 1.50f + 0.45f * fast_tanh((fabsf(fbl) - 1.50f) * 2.2222222f);
            fbl = (fbl < 0.0f) ? -s : s;
        }
#ifdef DUBSPECIAL_HOST_TEST
        fbl = dsp_flush_denormalf(fbl, 1e-18f);
#endif
        const int16_t enc = delay_q214_encode(fbl);
        d->buf_l[w_idx] = enc;
#if DELAY_VARISPEED_STEREO
        d->buf_r[w_idx] = enc;
#endif
        w_idx = (w_idx + 1u) & mask;
        if (valid < DELAY_VARISPEED_BUF_SIZE) valid++;

        float out_l = (dc_ol + (has_tap2 ? t2_l[idx] : 0.0f)) * erase_g;
#ifdef DUBSPECIAL_HOST_TEST
        out_l = dsp_flush_denormalf(out_l, 1e-15f);
#endif
        blk_acc += out_l * out_l;
        y24_l[idx] = out_l;
        erase_g += erase_g_step;
    }

    d->ox_lp_state_l = ox_l;
    d->ox_lp_state_r = ox_l;
    d->block_energy_acc = blk_acc;
    d->env_sample_acc += (uint32_t)n24_chunk;
    d->w_idx = w_idx;
    d->valid_samples = valid;
}

static __attribute__((noinline)) SP1_DSP_HOT float delay_upsample_chunk_mono(delay_varispeed_t *d,
                                                                 const float *y24_l,
                                                                 float *out_l,
                                                                 float *dst_r,
                                                                 size_t *io_i,
                                                                 size_t frames,
                                                                 size_t n24_chunk) {
    const size_t start_i = *io_i;
    size_t i = start_i;
    float p2_l = d->prev2_y24_l;
    float prev_l = d->prev_y24_l;
    float cur_l = d->cur_y24_l;
    float energy = 0.0f;

    for (size_t k = 0u; k < n24_chunk; k++) {
        const float next_l = y24_l[k];
        const float y0_l = 0.5625f * (prev_l + cur_l) - 0.0625f * (p2_l + next_l);
        p2_l = prev_l;
        prev_l = cur_l;
        cur_l = next_l;
        out_l[i] = y0_l;

        if (i + 1u < frames) {
            out_l[i + 1u] = prev_l;
            energy += y0_l * y0_l + prev_l * prev_l;
            i += 2u;
        } else {
            energy += y0_l * y0_l;
            d->phase_48k = 1u;
            i++;
        }
    }

    if (dst_r != out_l && i > start_i) {
        memcpy(dst_r + start_i, out_l + start_i, (i - start_i) * sizeof(float));
    }

    d->prev2_y24_l = p2_l;   d->prev2_y24_r = p2_l;
    d->prev_y24_l  = prev_l; d->prev_y24_r  = prev_l;
    d->cur_y24_l   = cur_l;  d->cur_y24_r   = cur_l;
    *io_i = i;
    return energy;
}

/* Chunked 48 kHz -> 24 kHz -> 48 kHz dispatcher (single 64-sample pass per 128-frame block) */
static __attribute__((noinline)) float delay_process_block_core(delay_varispeed_t *d,
                                      const delay_block_cfg_t *cfg,
                                      const float *in_l,
                                      const float *src_r,
                                      float *out_l,
                                      float *dst_r,
                                      size_t frames,
                                      uint32_t *n24_out,
                                      float *in_energy_out) {
    float block_out_energy = 0.0f;
    float in_energy = 0.0f;
    uint32_t n24_count = 0u;
    size_t i = 0u;
    const bool mono_tape =
        cfg->is_tape &&
        !d->ping_pong &&
        (d->cur_ping_pong < 1e-4f) &&
        (fabsf(d->delay_sec_l - d->delay_sec_r) < 1e-4f) &&
        (fabsf(d->cur_delay_l - d->cur_delay_r) < 0.5f);

    /* Align odd trailing phase from previous block */
    if (d->phase_48k != 0u && i < frames) {
        const float y_l = d->prev_y24_l;
        const float y_r = d->prev_y24_r;
        out_l[i] = y_l;
        if (dst_r != out_l) dst_r[i] = y_r;
        block_out_energy += 0.5f * (y_l * y_l + y_r * y_r);
        d->phase_48k = 0u;
        i++;
    }

    while (i < frames) {
        size_t n24_chunk = ((frames - i) + 1u) >> 1;
        if (n24_chunk > DELAY_CHUNK_24K) n24_chunk = DELAY_CHUNK_24K;

        in_energy += mono_tape
            ? delay_downsample_chunk_mono(d, in_l, src_r, s_dly_x24_l, i, frames, n24_chunk)
            : delay_downsample_chunk(d, in_l, src_r, s_dly_x24_l, s_dly_x24_r, i, frames, n24_chunk);

        float d_l, d_r, d_l_step, d_r_step, erase_g, erase_g_step;
        delay_subblock_control(d, cfg, n24_chunk, &d_l, &d_r, &d_l_step, &d_r_step, &erase_g, &erase_g_step);

        const float tap2 = d->cur_tap2;
        const bool has_tap2 = (tap2 > 0.001f);
        const float d_l_end = d_l + d_l_step * (float)n24_chunk;
        const float d_r_end = d_r + d_r_step * (float)n24_chunk;
        const float min_d_start = dsp_minf(dsp_minf(d_l, d_r), dsp_minf(d_l_end, d_r_end));
        const float eff_min_d = has_tap2 ? (min_d_start * 0.6667f) : min_d_start;

        if (d->valid_samples + (uint32_t)n24_chunk + 2u < (uint32_t)eff_min_d &&
            d->loop_energy_ema == 0.0f &&
            !delay_varispeed_is_erasing(d)) {
            delay_write_predelay_chunk(d, s_dly_x24_l, mono_tape ? s_dly_x24_l : s_dly_x24_r,
                                       out_l, dst_r, &i, frames, n24_chunk);
            n24_count += (uint32_t)n24_chunk;
            continue;
        }

        const float max_d_step = dsp_maxf(fabsf(d_l_step), fabsf(d_r_step));
        const float max_d_end = dsp_maxf(dsp_maxf(d_l, d_r), dsp_maxf(d_l_end, d_r_end));
        const bool valid_all = ((float)d->valid_samples >= max_d_end + 2.0f);
        const bool use_lin = (max_d_step < 0.015f && valid_all);
        if (mono_tape) {
            if (use_lin) {
                delay_chunk_24k_read_lin_mono(d, s_dly_y24_l, s_dly_t2_l, n24_chunk, d_l, d_l_step, tap2);
            } else if (valid_all) {
                delay_chunk_24k_read_hermite_fast_mono(d, s_dly_y24_l, s_dly_t2_l, n24_chunk, d_l, d_l_step, tap2);
            } else {
                delay_chunk_24k_read_mono(d, s_dly_y24_l, s_dly_t2_l, n24_chunk, d_l, d_l_step, tap2);
            }
            delay_chunk_24k_tape_filter_mono(d, cfg, s_dly_y24_l, n24_chunk);
            delay_chunk_24k_write_mono(d, has_tap2, s_dly_x24_l, s_dly_y24_l, s_dly_t2_l,
                                       n24_chunk, erase_g, erase_g_step);
            n24_count += (uint32_t)n24_chunk;
            block_out_energy += delay_upsample_chunk_mono(d, s_dly_y24_l, out_l, dst_r, &i, frames, n24_chunk);
            continue;
        }

        if (use_lin) {
            delay_chunk_24k_read_lin(d, s_dly_y24_l, s_dly_y24_r, s_dly_t2_l, s_dly_t2_r,
                                     n24_chunk, d_l, d_r, d_l_step, d_r_step, tap2);
        } else if (valid_all) {
            delay_chunk_24k_read_hermite_fast(d, s_dly_y24_l, s_dly_y24_r, s_dly_t2_l, s_dly_t2_r,
                                              n24_chunk, d_l, d_r, d_l_step, d_r_step, tap2);
        } else {
            delay_chunk_24k_read(d, s_dly_y24_l, s_dly_y24_r, s_dly_t2_l, s_dly_t2_r,
                                 n24_chunk, d_l, d_r, d_l_step, d_r_step, tap2);
        }

        if (cfg->is_tape) {
            delay_chunk_24k_tape_filter(d, cfg, s_dly_y24_l, s_dly_y24_r, n24_chunk);
        } else {
            delay_chunk_24k_digi_filter(d, cfg, s_dly_y24_l, s_dly_y24_r, n24_chunk);
        }
        delay_chunk_24k_write(d, cfg->is_tape, has_tap2,
                              s_dly_x24_l, s_dly_x24_r,
                              s_dly_y24_l, s_dly_y24_r,
                              s_dly_t2_l, s_dly_t2_r,
                              n24_chunk, erase_g, erase_g_step);
        n24_count += (uint32_t)n24_chunk;
        block_out_energy += delay_upsample_chunk(d, s_dly_y24_l, s_dly_y24_r, out_l, dst_r, &i, frames, n24_chunk);
    }

    *n24_out = n24_count;
    *in_energy_out = in_energy;
    return block_out_energy;
}

void delay_varispeed_process_block(delay_varispeed_t *d,
                                   const float *in_l,
                                   const float *in_r,
                                   float *out_l,
                                   float *out_r,
                                   size_t frames) {
    if (frames == 0u || !out_l) return;
    const float *src_r = in_r ? in_r : in_l;
    float *dst_r = out_r ? out_r : out_l;

    float in_peak = 0.0f;
    if (d->asleep) {
        if (in_l) {
            for (size_t i = 0; i < frames; i++) {
#ifdef DUBSPECIAL_HOST_TEST
                const float al = fabsf(dsp_isfinitef(in_l[i]) ? in_l[i] : 0.0f);
                const float ar = fabsf(dsp_isfinitef(src_r[i]) ? src_r[i] : 0.0f);
#else
                const float al = fabsf(in_l[i]);
                const float ar = fabsf(src_r[i]);
#endif
                if (al > in_peak) in_peak = al;
                if (ar > in_peak) in_peak = ar;
            }
        }
        if (in_peak <= 1e-8f) {
            dsp_zero_words(out_l, frames * sizeof(float));
            if (dst_r != out_l) dsp_zero_words(dst_r, frames * sizeof(float));
            return;
        }
        const float max_samp = (float)(DELAY_VARISPEED_BUF_SIZE - 8u);
        d->cur_delay_l = dsp_clampf(d->delay_sec_l * d->sr24, 98.0f, max_samp);
        d->cur_delay_r = dsp_clampf(d->delay_sec_r * d->sr24, 98.0f, max_samp);
        d->vel_delay_l = 0.0f;
        d->vel_delay_r = 0.0f;
        /* Snap all smoothed params so waking up never sweeps from stale values */
        const bool erasing = d->erasing_param || (d->erase_samples_left > 0u);
        d->cur_fb = erasing ? 0.0f : dsp_minf(0.965f, d->feedback);
        d->cur_tap2 = d->tap2_gain;
        d->cur_ping_pong = d->ping_pong ? 1.0f : 0.0f;
        d->cur_in_gate = erasing ? 0.0f : 1.0f;
        d->erase_out_gain = erasing ? 0.0f : 1.0f;
        d->cur_hp_alpha = 1.0f / (1.0f + (DSP_TWO_PI_F * d->fb_hpf_hz) / d->sr24);
        const float lp_w = DSP_TWO_PI_F * d->fb_lpf_hz;
        d->cur_lp_alpha = lp_w / (d->sr24 + lp_w);
        d->asleep = false;
        d->idle_samples_24k = 0u;
    }

    delay_block_cfg_t cfg;
    delay_prepare_block_cfg(d, &cfg);

    uint32_t n24_count = 0u;
    sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_DELAY);
    float core_in_energy = 0.0f;
    const float block_out_energy = delay_process_block_core(d, &cfg, in_l, src_r, out_l, dst_r, frames, &n24_count, &core_in_energy);
    sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_DELAY);

    if (d->env_sample_acc >= 256u) {
        delay_update_env_trackers(d);
    }

    /* Flush tiny feedback residuals */
    d->ch_l.hp_o = dsp_flush_denormalf(d->ch_l.hp_o, 1e-18f);
    d->ch_r.hp_o = dsp_flush_denormalf(d->ch_r.hp_o, 1e-18f);
    d->ch_l.lp = dsp_flush_denormalf(d->ch_l.lp, 1e-18f);
    d->ch_r.lp = dsp_flush_denormalf(d->ch_r.lp, 1e-18f);
    d->ox_lp_state_l = dsp_flush_denormalf(d->ox_lp_state_l, 1e-18f);
    d->ox_lp_state_r = dsp_flush_denormalf(d->ox_lp_state_r, 1e-18f);
    d->ch_l.dc_o = dsp_flush_denormalf(d->ch_l.dc_o, 1e-18f);
    d->ch_r.dc_o = dsp_flush_denormalf(d->ch_r.dc_o, 1e-18f);

    const float mean_out_energy = block_out_energy / (float)frames;
    if (core_in_energy <= 1e-16f && in_peak <= 1e-8f && mean_out_energy < 1e-11f &&
        d->loop_energy_ema < 1e-11f && !delay_varispeed_is_erasing(d)) {
        d->idle_samples_24k += n24_count;
        const float max_d = dsp_maxf(d->cur_delay_l, d->cur_delay_r);
        const uint32_t sleep_thresh = (uint32_t)(max_d + 0.5f * d->sr24) + 1u;
        if (d->idle_samples_24k > sleep_thresh) {
            delay_reset_audio_states(d);
            d->idle_samples_24k = 0u;
            d->asleep = true;
        }
    } else {
        d->idle_samples_24k = 0u;
    }
}
