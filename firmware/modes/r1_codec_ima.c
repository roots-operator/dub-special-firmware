/*
 * (   (  ( dub+special )  )   ) — R1 IMA-ADPCM & SP1F 8-ch Block Decoder
 *
 * All lookup tables live in Flash .rodata (0 B SRAM).
 * SPDX-License-Identifier: MIT
 */

#include "r1_codec_ima.h"

static const int8_t k_ima_index_tab[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};

static const int16_t k_ima_step_tab[89] = {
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

static inline int32_t clamp_i16(int32_t v) {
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

/* Fast internal step assuming *idx_io <= 88U (clamped once at function entry). */
static inline int16_t ima_step_fast(int32_t *pred_io, uint8_t *idx_io, uint8_t nibble) {
    uint8_t n = nibble & 0x0FU;
    uint8_t idx = *idx_io;
    int32_t step = (int32_t)k_ima_step_tab[idx];
    int32_t diff = step >> 3;
    if (n & 4U) diff += step;
    if (n & 2U) diff += step >> 1;
    if (n & 1U) diff += step >> 2;
    int32_t pred = *pred_io;
    pred = (n & 8U) ? (pred - diff) : (pred + diff);
    pred = clamp_i16(pred);
    int32_t nidx = (int32_t)idx + (int32_t)k_ima_index_tab[n];
    if (nidx < 0) nidx = 0;
    else if (nidx > 88) nidx = 88;
    *pred_io = pred;
    *idx_io = (uint8_t)nidx;
    return (int16_t)pred;
}

static inline int16_t ima_step_inline(r1_ima_state_t *st, uint8_t nibble) {
    if (st->step_idx > 88U) st->step_idx = 88U;
    return ima_step_fast(&st->pred, &st->step_idx, nibble);
}

int16_t r1_ima_decode_nibble(r1_ima_state_t *st, uint8_t nibble) {
    if (!st) return 0;
    return ima_step_inline(st, nibble);
}

__attribute__((noinline)) void r1_ima_decode_bytes_i16(r1_ima_state_t *st,
                                                       const uint8_t *in_bytes,
                                                       size_t num_bytes,
                                                       int16_t *out_i16) {
    if (!st || !in_bytes || !out_i16) return;
    int32_t pred = st->pred;
    uint8_t idx = (st->step_idx > 88U) ? 88U : st->step_idx;
    for (size_t i = 0U; i < num_bytes; i++) {
        uint8_t b = in_bytes[i];
        out_i16[i * 2U + 0U] = ima_step_fast(&pred, &idx, b & 0x0FU);
        out_i16[i * 2U + 1U] = ima_step_fast(&pred, &idx, (uint8_t)(b >> 4));
    }
    st->pred = pred;
    st->step_idx = idx;
}

__attribute__((noinline)) size_t r1_ima_decode_wav_block_i16(const uint8_t *blk,
                                                             size_t blk_align,
                                                             uint16_t channels,
                                                             int16_t *out_lr_i16,
                                                             size_t max_frames) {
    if (!blk || !out_lr_i16 || (channels != 1U && channels != 2U) || max_frames == 0U) {
        return 0U;
    }
    const size_t hdr_bytes = (size_t)channels * 4U;
    if (blk_align < hdr_bytes) {
        return 0U;
    }
    r1_ima_state_t st[2];
    for (uint16_t c = 0U; c < channels; c++) {
        uint32_t u = (uint32_t)blk[c * 4U] | ((uint32_t)blk[c * 4U + 1U] << 8);
        st[c].pred = (int32_t)(u ^ 0x8000U) - 0x8000;
        uint8_t idx = blk[c * 4U + 2U];
        st[c].step_idx = (idx > 88U) ? 88U : idx;
    }
    /* Initial predictor sample */
    out_lr_i16[0] = (int16_t)clamp_i16(st[0].pred);
    out_lr_i16[1] = (int16_t)clamp_i16((channels == 2U) ? st[1].pred : st[0].pred);
    size_t produced = 1U;
    size_t pos = hdr_bytes;

    while (pos + (size_t)channels * 4U <= blk_align && produced < max_frames) {
        for (uint16_t c = 0U; c < channels; c++) {
            const uint8_t *src = blk + pos + (size_t)c * 4U;
            size_t base_f = produced;
            int32_t pred = st[c].pred;
            uint8_t idx = st[c].step_idx;
            for (size_t k = 0U; k < 4U; k++) {
                uint8_t b = src[k];
                size_t f0 = base_f + k * 2U;
                size_t f1 = f0 + 1U;
                int16_t s0 = ima_step_fast(&pred, &idx, b & 0x0FU);
                int16_t s1 = ima_step_fast(&pred, &idx, (uint8_t)(b >> 4));
                if (f0 < max_frames) {
                    if (channels == 1U) {
                        out_lr_i16[f0 * 2U + 0U] = s0;
                        out_lr_i16[f0 * 2U + 1U] = s0;
                    } else {
                        out_lr_i16[f0 * 2U + c] = s0;
                    }
                }
                if (f1 < max_frames) {
                    if (channels == 1U) {
                        out_lr_i16[f1 * 2U + 0U] = s1;
                        out_lr_i16[f1 * 2U + 1U] = s1;
                    } else {
                        out_lr_i16[f1 * 2U + c] = s1;
                    }
                }
            }
            st[c].pred = pred;
            st[c].step_idx = idx;
        }
        produced += 8U;
        if (produced > max_frames) produced = max_frames;
        pos += (size_t)channels * 4U;
    }
    return produced;
}

__attribute__((noinline)) void r1_ima_decode_sp1f_block_planar(
    const uint8_t blk512[R1_SP1F_BLOCK_BYTES],
    r1_ima_state_t state[R1_SP1F_CHANNELS],
    int16_t pcm_out[R1_SP1F_CHANNELS][R1_SP1F_BLOCK_FRAMES],
    uint8_t env_out[4]) {
    if (!blk512 || !state || !pcm_out) return;
    int32_t stem_peak[4] = { 0, 0, 0, 0 };
    for (uint32_t ch = 0U; ch < R1_SP1F_CHANNELS; ch++) {
        const uint8_t *src = blk512 + (ch * R1_SP1F_CH_BYTES);
        int16_t *dst = pcm_out[ch];
        int32_t pred = state[ch].pred;
        uint8_t idx = (state[ch].step_idx > 88U) ? 88U : state[ch].step_idx;
        int32_t peak = stem_peak[ch >> 1];
        for (uint32_t i = 0U; i < R1_SP1F_CH_BYTES; i++) {
            uint8_t b = src[i];
            int16_t s0 = ima_step_fast(&pred, &idx, b & 0x0FU);
            int16_t s1 = ima_step_fast(&pred, &idx, (uint8_t)(b >> 4));
            dst[i * 2U + 0U] = s0;
            dst[i * 2U + 1U] = s1;
            int32_t a0 = (s0 < 0) ? -(int32_t)s0 : (int32_t)s0;
            int32_t a1 = (s1 < 0) ? -(int32_t)s1 : (int32_t)s1;
            if (a0 > peak) peak = a0;
            if (a1 > peak) peak = a1;
        }
        state[ch].pred = pred;
        state[ch].step_idx = idx;
        stem_peak[ch >> 1] = peak;
    }
    if (env_out) {
        for (uint32_t s = 0U; s < 4U; s++) {
            int32_t v = stem_peak[s] >> 7;
            env_out[s] = (v > 255) ? 255U : (uint8_t)v;
        }
    }
}

__attribute__((noinline)) void r1_ima_decode_sp1f_block_unity(
    const uint8_t blk512[R1_SP1F_BLOCK_BYTES],
    r1_ima_state_t state[R1_SP1F_CHANNELS],
    uint16_t start_frame,
    uint16_t count,
    float *out_l,
    float *out_r,
    uint8_t env_out[4]) {
    /* Small stack (<= 64 B): call r1_ima_decode_sp1f_block_planar() into arena PCM instead
     * for streaming so state advances strictly once per 128-frame block. */
    if (!blk512 || !state || !out_l || !out_r || count == 0U) return;
    if (start_frame >= R1_SP1F_BLOCK_FRAMES) return;
    uint16_t end = (uint16_t)(start_frame + count);
    if (end > R1_SP1F_BLOCK_FRAMES) end = R1_SP1F_BLOCK_FRAMES;
    const float inv_s16 = 1.0f / 32768.0f;
    for (uint16_t i = 0U; i < (uint16_t)(end - start_frame); i++) {
        out_l[i] = 0.0f;
        out_r[i] = 0.0f;
    }
    int32_t stem_peak[4] = { 0, 0, 0, 0 };
    for (uint32_t ch = 0U; ch < R1_SP1F_CHANNELS; ch++) {
        const uint8_t *src = blk512 + (ch * R1_SP1F_CH_BYTES);
        r1_ima_state_t st = state[ch];
        int32_t peak = stem_peak[ch >> 1];
        float *dst = (ch & 1U) ? out_r : out_l;
        for (uint32_t i = 0U; i < R1_SP1F_CH_BYTES; i++) {
            uint8_t b = src[i];
            uint16_t f0 = (uint16_t)(i * 2U);
            int16_t s0 = ima_step_inline(&st, b & 0x0FU);
            int16_t s1 = ima_step_inline(&st, (uint8_t)(b >> 4));
            if (f0 >= start_frame && f0 < end) dst[f0 - start_frame] += (float)s0 * inv_s16;
            uint16_t f1 = (uint16_t)(f0 + 1U);
            if (f1 >= start_frame && f1 < end) dst[f1 - start_frame] += (float)s1 * inv_s16;
            int32_t a0 = (s0 < 0) ? -(int32_t)s0 : (int32_t)s0;
            int32_t a1 = (s1 < 0) ? -(int32_t)s1 : (int32_t)s1;
            if (a0 > peak) peak = a0;
            if (a1 > peak) peak = a1;
        }
        state[ch] = st;
        stem_peak[ch >> 1] = peak;
    }
    if (env_out) {
        for (uint32_t s = 0U; s < 4U; s++) {
            int32_t v = stem_peak[s] >> 7;
            env_out[s] = (v > 255) ? 255U : (uint8_t)v;
        }
    }
}
