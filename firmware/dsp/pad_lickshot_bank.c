/*
 * (   (  ( dub+special )  )   ) — Mode 2 4-Voice Flash Sample & Lickshot Bank
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#define PAD_ROM_DATA_IMPLEMENTATION
#include "pad_lickshot_bank.h"
#include <math.h>
#include <string.h>

/* Intel/DVI 4-bit IMA-ADPCM tables in Flash .rodata (0 B SRAM; matches r1_codec_ima.c) */
static const int8_t k_pad_ima_index_tab[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};

static const int16_t k_pad_ima_step_tab[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
    19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
    876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
    5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
};

static inline int32_t pad_clamp_i16(int32_t v) {
#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    int32_t out;
    __asm__ ("ssat %0, #16, %1" : "=r"(out) : "r"(v));
    return out;
#else
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return v;
#endif
}

static inline int16_t pad_ima_decode_at(uint32_t byte_off,
                                        uint32_t sample_idx,
                                        int32_t *pred_io,
                                        uint8_t *step_idx_io) {
    uint8_t packed = pad_rom_adpcm[byte_off + (sample_idx >> 1)];
    uint8_t n = (sample_idx & 1u) ? (uint8_t)(packed >> 4) : (uint8_t)(packed & 0x0Fu);
    uint8_t idx = *step_idx_io;
    int32_t step = (int32_t)k_pad_ima_step_tab[idx];
    int32_t diff = step >> 3;
    if (n & 4u) diff += step;
    if (n & 2u) diff += step >> 1;
    if (n & 1u) diff += step >> 2;
    int32_t pred = *pred_io;
    pred = (n & 8u) ? (pred - diff) : (pred + diff);
    pred = pad_clamp_i16(pred);
    int32_t nidx = (int32_t)idx + (int32_t)k_pad_ima_index_tab[n];
    if (nidx < 0) nidx = 0;
    else if (nidx > 88) nidx = 88;
    *pred_io = pred;
    *step_idx_io = (uint8_t)nidx;
    return (int16_t)pred;
}

void pad_lickshot_bank_init(pad_lickshot_bank_t *b, float sample_rate_48k) {
    memset(b, 0, sizeof(*b));
    b->sr = (sample_rate_48k > 1000.0f) ? sample_rate_48k : SP1_SAMPLE_RATE;
    b->sr_int = (b->sr >= 32000.0f) ? (b->sr * 0.5f) : b->sr;
    b->master_level = 0.82f;
    b->echo_send_level = 0.65f;
    b->rev_send_level = 0.38f;
    b->pad_decay_norm = 1.0f;
    b->pad_drive_norm = 0.0f;
    b->choke_mode = false;
    b->up_phase = 0u;
    b->up_prev_dry = 0.0f;
    b->up_prev_echo = 0.0f;
    b->up_prev_rev = 0.0f;
    biquad_init(&b->rev_send_lpf);
    biquad_set_butterworth_lpf(&b->rev_send_lpf, 2800.0f, b->sr);
    b->asleep = true;
}

void pad_lickshot_bank_reset(pad_lickshot_bank_t *b) {
    memset(b->voices, 0, sizeof(b->voices));
    b->up_phase = 0u;
    b->up_prev_dry = 0.0f;
    b->up_prev_echo = 0.0f;
    b->up_prev_rev = 0.0f;
    biquad_reset(&b->rev_send_lpf);
    b->asleep = true;
}

void pad_lickshot_bank_set_params(pad_lickshot_bank_t *b,
                                  float master_level,
                                  float echo_send_level,
                                  float rev_send_level,
                                  float decay_norm,
                                  float drive_norm,
                                  bool choke_mode) {
    b->master_level = dsp_clampf(master_level, 0.0f, 1.0f);
    b->echo_send_level = dsp_clampf(echo_send_level, 0.0f, 1.0f);
    b->rev_send_level = dsp_clampf(rev_send_level, 0.0f, 1.0f);
    b->pad_decay_norm = dsp_clampf(decay_norm, 0.0f, 1.0f);
    b->pad_drive_norm = dsp_clampf(drive_norm, 0.0f, 1.0f);
    b->choke_mode = choke_mode;
}

static void pad_start_choke_voice(pad_voice_t *v, float sr) {
    if (!v->active || v->choking) return;
    v->choking = true;
    v->choke_step = 1.0f / dsp_maxf(1.0f, 0.005f * sr);
}

void pad_lickshot_bank_choke_all(pad_lickshot_bank_t *b) {
    for (uint32_t i = 0u; i < PAD_BANK_MAX_VOICES; i++) {
        pad_start_choke_voice(&b->voices[i], b->sr_int);
    }
}

bool pad_lickshot_bank_trigger(pad_lickshot_bank_t *b,
                               uint8_t pad_idx,
                               float pitch_ratio,
                               float decay_norm,
                               float drive_norm,
                               float velocity) {
    if (pad_idx >= PAD_ROM_COUNT) return false;

    const float sr = b->sr_int;
    const sp1_pad_rom_entry_t *entry = &pad_rom_entries[pad_idx];
    const float pr = dsp_clampf(pitch_ratio, 0.25f, 2.5f);
    const float dec_n = dsp_clampf(decay_norm, 0.0f, 1.0f);
    const float drv_n = dsp_clampf(drive_norm, 0.0f, 1.0f);
    const float vel = dsp_clampf(velocity, 0.05f, 1.0f);

    if (b->choke_mode) {
        pad_lickshot_bank_choke_all(b);
    }

    /* Find free slot, or choking slot with smallest gain, or steal slot round-robin */
    int32_t slot = -1;
    for (uint32_t i = 0u; i < PAD_BANK_MAX_VOICES; i++) {
        if (!b->voices[i].active) {
            slot = (int32_t)i;
            break;
        }
    }
    if (slot < 0) {
        float lowest = 2.0f;
        for (uint32_t i = 0u; i < PAD_BANK_MAX_VOICES; i++) {
            if (b->voices[i].choking && b->voices[i].choke_gain < lowest) {
                lowest = b->voices[i].choke_gain;
                slot = (int32_t)i;
            }
        }
    }
    if (slot < 0) {
        /* Steal quietest active voice (minimizes audible cutoff) */
        float lowest_amp = 10.0f;
        for (uint32_t i = 0u; i < PAD_BANK_MAX_VOICES; i++) {
            const pad_voice_t *cv = &b->voices[i];
            const float amp = cv->velocity * cv->atk_gain * cv->decay_env * cv->choke_gain;
            if (amp < lowest_amp) {
                lowest_amp = amp;
                slot = (int32_t)i;
            }
        }
    }
    b->trigger_seq++;

    pad_voice_t *v = &b->voices[slot];
    memset(v, 0, sizeof(*v));
    v->choking = false;
    v->pad_idx = pad_idx;
    v->rom_byte_offset = entry->byte_offset;
    v->rom_length = entry->length;
    v->ima_pred = 0;
    v->ima_step_idx = 0u;
    if (entry->length >= 3u) {
        int16_t s0 = pad_ima_decode_at(v->rom_byte_offset, 0u, &v->ima_pred, &v->ima_step_idx);
        int16_t s1 = pad_ima_decode_at(v->rom_byte_offset, 1u, &v->ima_pred, &v->ima_step_idx);
        int16_t s2 = pad_ima_decode_at(v->rom_byte_offset, 2u, &v->ima_pred, &v->ima_step_idx);
        v->hist[0] = s0;
        v->hist[1] = s0;
        v->hist[2] = s1;
        v->hist[3] = s2;
        v->dec_idx = 2u;
    } else if (entry->length > 0u) {
        int16_t s0 = pad_ima_decode_at(v->rom_byte_offset, 0u, &v->ima_pred, &v->ima_step_idx);
        int16_t s1 = (entry->length > 1u)
                         ? pad_ima_decode_at(v->rom_byte_offset, 1u, &v->ima_pred, &v->ima_step_idx)
                         : s0;
        v->hist[0] = s0;
        v->hist[1] = s0;
        v->hist[2] = s0;
        v->hist[3] = s1;
        v->dec_idx = entry->length - 1u;
    } else {
        v->dec_idx = 0u;
    }
    v->pos = 0.0f;
    v->step = ((float)PAD_ROM_SAMPLE_RATE / sr) * pr;
    v->velocity = vel;

    v->atk_gain = 0.0f;
    v->atk_step = 1.0f / dsp_maxf(1.0f, 0.002f * sr);

    v->decay_env = 1.0f;
    v->age_samples = 0u;
    if (dec_n >= 0.99f) {
        v->decay_coeff = 1.0f;
        v->hold_samples = entry->length * 4u;
    } else {
        const float tau_sec = 0.025f * fast_pow2f(5.4918531f * dec_n);
        v->decay_coeff = fast_exp_neg(1.0f / (tau_sec * sr));
        v->hold_samples = (uint32_t)(0.010f * sr);
    }

    v->drive_norm = drv_n;
    v->drv_gain = 1.0f + drv_n * 3.5f;
    v->drv_makeup = 1.0f / (1.0f + drv_n * 0.35f);
    v->choke_gain = 1.0f;
    v->choke_step = 0.0f;
    v->echo_weight = entry->default_echo ? 1.0f : 0.65f;
    v->rev_weight = entry->default_rev ? 1.0f : 0.60f;

    v->active = true;
    b->asleep = false;
    return true;
}

bool pad_lickshot_bank_trigger_simple(pad_lickshot_bank_t *b,
                                      uint8_t pad_idx,
                                      float pitch_ratio,
                                      float velocity) {
    return pad_lickshot_bank_trigger(b, pad_idx, pitch_ratio,
                                     b->pad_decay_norm, b->pad_drive_norm, velocity);
}

uint8_t pad_lickshot_bank_active_count(const pad_lickshot_bank_t *b) {
    uint8_t cnt = 0u;
    for (uint32_t i = 0u; i < PAD_BANK_MAX_VOICES; i++) {
        if (b->voices[i].active) cnt++;
    }
    return cnt;
}

bool pad_lickshot_bank_is_asleep(const pad_lickshot_bank_t *b) {
    return b->asleep;
}

#define PAD_SUBBLOCK_24K 64u

static float s_pad_sum_dry[PAD_SUBBLOCK_24K];
static float s_pad_sum_echo[PAD_SUBBLOCK_24K];
static float s_pad_sum_rev[PAD_SUBBLOCK_24K];
static float s_pad_y24_dry[PAD_SUBBLOCK_24K];
static float s_pad_y24_echo[PAD_SUBBLOCK_24K];
static float s_pad_y24_rev[PAD_SUBBLOCK_24K];

static __attribute__((noinline)) void pad_render_voice_chunk(pad_voice_t *v,
                                                             float *sum_dry,
                                                             float *sum_echo,
                                                             float *sum_rev,
                                                             bool do_echo,
                                                             bool do_rev,
                                                             size_t chunk) {
    const uint32_t last = v->rom_length - 1u;
    const uint32_t byte_off = v->rom_byte_offset;
    const float f_last = (float)last;
    const float step = v->step;
    const float vel = v->velocity;
    const float atk_step = v->atk_step;
    const float dec_coeff = v->decay_coeff;
    const uint32_t hold_samp = v->hold_samples;
    const float drv_gain = v->drv_gain;
    const float drv_makeup = v->drv_makeup;
    const float choke_step = v->choke_step;
    const float ew = v->echo_weight;
    const float rw = v->rev_weight;
    const bool do_drive = (v->drive_norm > 0.001f);
    const bool choking = v->choking;
    const bool v_echo = do_echo && (ew > 0.0f);
    const bool v_rev  = do_rev  && (rw > 0.0f);

    float pos = v->pos;
    float atk_g = v->atk_gain;
    float dec_env = v->decay_env;
    float choke_g = v->choke_gain;
    uint32_t age = v->age_samples;
    uint32_t dec_idx = v->dec_idx;
    int32_t ima_pred = v->ima_pred;
    uint8_t ima_step = v->ima_step_idx;
    int16_t h0 = v->hist[0];
    int16_t h1 = v->hist[1];
    int16_t h2 = v->hist[2];
    int16_t h3 = v->hist[3];

    for (size_t i = 0u; i < chunk; i++) {
        if (pos >= f_last) {
            v->active = false;
            break;
        }

        const uint32_t idx0 = (uint32_t)pos;
        const float f = pos - (float)idx0;
        const uint32_t target_dec = (idx0 + 2u <= last) ? (idx0 + 2u) : last;
        while (dec_idx < target_dec) {
            dec_idx++;
            int16_t ns = pad_ima_decode_at(byte_off, dec_idx, &ima_pred, &ima_step);
            h0 = h1;
            h1 = h2;
            h2 = h3;
            h3 = ns;
        }

        float xm1, x0, x1, x2;
        if (idx0 + 2u <= last) {
            /* Normal interior window: hist[0..3] = [idx0-1, idx0, idx0+1, idx0+2] */
            xm1 = (float)h0;
            x0  = (float)h1;
            x1  = (float)h2;
            x2  = (float)h3;
        } else {
            /* Tail clamp (last - 1): dec_idx == last, hist[0..3] = [last-3..last] */
            xm1 = (float)h1;
            x0  = (float)h2;
            x1  = (float)h3;
            x2  = (float)h3;
        }
        const float c1 = 0.5f * (x1 - xm1);
        const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
        const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
        float sample = (((c3 * f + c2) * f + c1) * f + x0) * (1.0f / 32767.0f);

        if (do_drive) {
            sample = fast_tanh(sample * drv_gain) * drv_makeup;
        }
        if (atk_g < 1.0f) {
            atk_g += atk_step;
            if (atk_g > 1.0f) atk_g = 1.0f;
        }
        if (age >= hold_samp && dec_coeff < 1.0f) {
            dec_env *= dec_coeff;
            if (dec_env < 1e-4f) {
                v->active = false;
                break;
            }
        }
        age++;
        if (choking) {
            choke_g -= choke_step;
            if (choke_g <= 0.0f) {
                v->active = false;
                break;
            }
        }

        const float voice_out = sample * vel * atk_g * dec_env * choke_g;
        sum_dry[i] += voice_out;
        if (v_echo) sum_echo[i] += voice_out * ew;
        if (v_rev)  sum_rev[i]  += voice_out * rw;
        pos += step;
    }

    v->pos = pos;
    v->atk_gain = atk_g;
    v->decay_env = dec_env;
    v->choke_gain = choke_g;
    v->age_samples = age;
    v->dec_idx = dec_idx;
    v->ima_pred = ima_pred;
    v->ima_step_idx = ima_step;
    v->hist[0] = h0;
    v->hist[1] = h1;
    v->hist[2] = h2;
    v->hist[3] = h3;
}

static __attribute__((noinline)) void pad_mix_out_chunk(const float *sum_dry,
                                                        const float *sum_echo,
                                                        const float *sum_rev,
                                                        float *y24_dry,
                                                        float *y24_echo,
                                                        float *y24_rev,
                                                        bool do_dry,
                                                        bool do_echo,
                                                        bool do_rev,
                                                        float dry_gain,
                                                        float echo_gain,
                                                        float rev_gain,
                                                        size_t n24) {
    const float inv_ceil = 1.0f / 1.05f;
    const float dg = dry_gain * inv_ceil;
    const float eg = echo_gain * inv_ceil;
    const float rg = rev_gain * inv_ceil;

    if (do_dry) {
        for (size_t i = 0u; i < n24; i++) {
            const float d = 1.05f * fast_tanh(sum_dry[i] * dg);
#ifdef DUBSPECIAL_HOST_TEST
            y24_dry[i] = dsp_flush_denormalf(d, 1e-15f);
#else
            y24_dry[i] = d;
#endif
        }
    }
    if (do_echo) {
        if (echo_gain > 0.0f) {
            for (size_t i = 0u; i < n24; i++) {
                const float e = 1.05f * fast_tanh(sum_echo[i] * eg);
#ifdef DUBSPECIAL_HOST_TEST
                y24_echo[i] = dsp_flush_denormalf(e, 1e-15f);
#else
                y24_echo[i] = e;
#endif
            }
        } else {
            dsp_zero_words(y24_echo, n24 * sizeof(float));
        }
    }
    if (do_rev) {
        if (rev_gain > 0.0f) {
            for (size_t i = 0u; i < n24; i++) {
                const float r = 1.05f * fast_tanh(sum_rev[i] * rg);
#ifdef DUBSPECIAL_HOST_TEST
                y24_rev[i] = dsp_flush_denormalf(r, 1e-15f);
#else
                y24_rev[i] = r;
#endif
            }
        } else {
            dsp_zero_words(y24_rev, n24 * sizeof(float));
        }
    }
}

static __attribute__((noinline)) void pad_upsample_chunk(pad_lickshot_bank_t *b,
                                                         const float *y_dry,
                                                         const float *y_echo,
                                                         const float *y_rev,
                                                         float *dry_out,
                                                         float *echo_out,
                                                         float *rev_out,
                                                         size_t *io_offset,
                                                         size_t frames,
                                                         size_t n24) {
    size_t offset = *io_offset;
    float p_dry = b->up_prev_dry;
    float p_echo = b->up_prev_echo;
    float p_rev = b->up_prev_rev;

    for (size_t k = 0u; k < n24; k++) {
        const float yd = dry_out ? y_dry[k] : 0.0f;
        const float ye = echo_out ? y_echo[k] : 0.0f;
        const float yr = rev_out ? y_rev[k] : 0.0f;
        const bool has_pair = (offset + 1u < frames);

        if (dry_out) {
            dry_out[offset] = 0.5f * (p_dry + yd);
            if (has_pair) dry_out[offset + 1u] = yd;
            p_dry = yd;
        }
        if (echo_out) {
            echo_out[offset] = 0.5f * (p_echo + ye);
            if (has_pair) echo_out[offset + 1u] = ye;
            p_echo = ye;
        }
        if (rev_out) {
            float r0 = biquad_process(&b->rev_send_lpf, 0.5f * (p_rev + yr));
#ifdef DUBSPECIAL_HOST_TEST
            r0 = dsp_flush_denormalf(r0, 1e-15f);
#endif
            rev_out[offset] = r0;
            if (has_pair) {
                float r1 = biquad_process(&b->rev_send_lpf, yr);
#ifdef DUBSPECIAL_HOST_TEST
                r1 = dsp_flush_denormalf(r1, 1e-15f);
#endif
                rev_out[offset + 1u] = r1;
            }
            p_rev = yr;
        }

        if (has_pair) {
            offset += 2u;
        } else {
            b->up_phase = 1u;
            offset++;
        }
    }

    b->up_prev_dry = p_dry;
    b->up_prev_echo = p_echo;
    b->up_prev_rev = p_rev;
    *io_offset = offset;
}

static void pad_lickshot_process_core(pad_lickshot_bank_t *b,
                                      float *dry_out,
                                      float *echo_out,
                                      float *rev_out,
                                      float dry_gain,
                                      float echo_gain,
                                      float rev_gain,
                                      size_t frames) {
    const bool do_dry  = (dry_out != NULL);
    const bool do_echo = (echo_out != NULL && echo_gain > 0.0f);
    const bool do_rev  = (rev_out != NULL && rev_gain > 0.0f);
    size_t offset = 0u;

    /* Align odd trailing phase from previous block */
    if (b->up_phase != 0u && offset < frames) {
        if (dry_out) dry_out[offset] = b->up_prev_dry;
        if (echo_out) echo_out[offset] = b->up_prev_echo;
        if (rev_out) {
            float r = biquad_process(&b->rev_send_lpf, b->up_prev_rev);
#ifdef DUBSPECIAL_HOST_TEST
            r = dsp_flush_denormalf(r, 1e-15f);
#endif
            rev_out[offset] = r;
        }
        b->up_phase = 0u;
        offset++;
    }

    while (offset < frames) {
        size_t n24 = ((frames - offset) + 1u) >> 1;
        if (n24 > PAD_SUBBLOCK_24K) n24 = PAD_SUBBLOCK_24K;

        dsp_zero_words(s_pad_sum_dry, n24 * sizeof(float));
        if (do_echo) dsp_zero_words(s_pad_sum_echo, n24 * sizeof(float));
        if (do_rev)  dsp_zero_words(s_pad_sum_rev, n24 * sizeof(float));

        for (uint32_t vi = 0u; vi < PAD_BANK_MAX_VOICES; vi++) {
            pad_voice_t *v = &b->voices[vi];
            if (!v->active) continue;
            pad_render_voice_chunk(v, s_pad_sum_dry, s_pad_sum_echo, s_pad_sum_rev,
                                   do_echo, do_rev, n24);
        }

        pad_mix_out_chunk(s_pad_sum_dry, s_pad_sum_echo, s_pad_sum_rev,
                          s_pad_y24_dry, s_pad_y24_echo, s_pad_y24_rev,
                          do_dry, echo_out != NULL, rev_out != NULL,
                          dry_gain, echo_gain, rev_gain, n24);
        pad_upsample_chunk(b, s_pad_y24_dry, s_pad_y24_echo, s_pad_y24_rev,
                           dry_out, echo_out, rev_out, &offset, frames, n24);
    }
}

void pad_lickshot_bank_process_block(pad_lickshot_bank_t *b,
                                     float *dry_out,
                                     float *echo_out,
                                     float *rev_out,
                                     size_t frames) {
    if (frames == 0u) return;

    if (b->asleep && pad_lickshot_bank_active_count(b) == 0u) {
        if (dry_out) dsp_zero_words(dry_out, frames * sizeof(float));
        if (echo_out) dsp_zero_words(echo_out, frames * sizeof(float));
        if (rev_out) dsp_zero_words(rev_out, frames * sizeof(float));
        return;
    }

    const float dry_gain = b->master_level * 0.96f;
    const float echo_gain = b->master_level * b->echo_send_level * 0.78f;
    const float rev_gain = b->master_level * b->rev_send_level * 0.72f;

    pad_lickshot_process_core(b, dry_out, echo_out, rev_out, dry_gain, echo_gain, rev_gain, frames);

    if (pad_lickshot_bank_active_count(b) == 0u &&
        fabsf(b->rev_send_lpf.z1) < 1e-12f && fabsf(b->rev_send_lpf.z2) < 1e-12f &&
        fabsf(b->up_prev_dry) < 1e-7f && fabsf(b->up_prev_echo) < 1e-7f &&
        fabsf(b->up_prev_rev) < 1e-7f) {
        b->up_prev_dry = 0.0f;
        b->up_prev_echo = 0.0f;
        b->up_prev_rev = 0.0f;
        b->up_phase = 0u;
        biquad_reset(&b->rev_send_lpf);
        b->asleep = true;
    }
}
