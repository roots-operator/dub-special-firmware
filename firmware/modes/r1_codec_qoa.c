/*
 * (   (  ( dub+special )  )   ) — R1 QOA (Quite OK Audio) Decoder & Voice Prompt Player
 *
 * All lookup tables & voice prompt live in Flash .rodata (0 B SRAM).
 * SPDX-License-Identifier: MIT
 */

#include "r1_codec_qoa.h"
#define SP1_VOICE_PROMPT_IMPLEMENTATION
#include "../dsp/voice_prompt_rom.h"
#include <string.h>

#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
static const int16_t k_qoa_max_delta[16] = {
    1, 4, 10, 20, 37, 61, 93, 133, 185, 246, 320, 406, 507, 621, 751, 896
};
static const int32_t k_qoa_lim16[16] = {
    32747, 32687, 32567, 32367, 32027, 31547, 30907, 30107,
    29067, 27847, 26367, 24647, 22627, 20347, 17747, 14847
};
static const int32_t k_qoa_limsum[16] = {
    65455, 65215, 64735, 63935, 62575, 60655, 58095, 54895,
    50735, 45855, 39935, 33055, 24975, 15855,  5455, -6145
};
static const int32_t k_qoa_lim4[16] = {
    16363, 16303, 16183, 15983, 15643, 15163, 14523, 13723,
    12683, 11463,  9983,  8263,  6243,  3963,  1363,    -1
};
#endif

static const int16_t k_qoa_dequant[16][8] __attribute__((aligned(4))) = {
    {    1,    -1,    3,    -3,    5,    -5,     7,     -7 },
    {    5,    -5,   18,   -18,   32,   -32,    49,    -49 },
    {   16,   -16,   53,   -53,   95,   -95,   147,   -147 },
    {   34,   -34,  113,  -113,  203,  -203,   315,   -315 },
    {   63,   -63,  210,  -210,  378,  -378,   588,   -588 },
    {  104,  -104,  345,  -345,  621,  -621,   966,   -966 },
    {  158,  -158,  528,  -528,  950,  -950,  1477,  -1477 },
    {  228,  -228,  760,  -760, 1368, -1368,  2128,  -2128 },
    {  316,  -316, 1053, -1053, 1895, -1895,  2947,  -2947 },
    {  422,  -422, 1405, -1405, 2529, -2529,  3934,  -3934 },
    {  548,  -548, 1828, -1828, 3290, -3290,  5117,  -5117 },
    {  696,  -696, 2320, -2320, 4176, -4176,  6496,  -6496 },
    {  868,  -868, 2893, -2893, 5207, -5207,  8099,  -8099 },
    { 1064, -1064, 3548, -3548, 6386, -6386,  9933,  -9933 },
    { 1286, -1286, 4288, -4288, 7718, -7718, 12005, -12005 },
    { 1536, -1536, 5120, -5120, 9216, -9216, 14336, -14336 },
};

static inline uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           ((uint32_t)p[3]);
}

static inline uint16_t rd_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline int32_t rd_s16be(const uint8_t *p) {
    uint32_t u = ((uint32_t)p[0] << 8) | (uint32_t)p[1];
    return (int32_t)(u ^ 0x8000U) - 0x8000;
}

static inline int32_t asr13_i64(int64_t v) {
    /* Exact branchless floor(v / 8192) in two's complement for |v| < 2^44.
     * On Cortex-M4F GCC emits lsrs + orr (2 cycles, 0 branches); matches qoa.h p >> 13. */
    return (int32_t)((uint64_t)v >> 13);
}

static inline int32_t asr4(int32_t v) {
    /* Branchless arithmetic right shift by 4 (floor(v / 16)) without signed-shift UB. */
    return (int32_t)((uint32_t)v >> 4) | ((v < 0) ? (int32_t)0xF0000000U : 0);
}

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

bool r1_qoa_parse_header(const uint8_t hdr8[R1_QOA_HDR_BYTES], r1_qoa_file_hdr_t *out) {
    if (!hdr8 || !out) return false;
    out->valid = false;
    out->total_samples = 0U;
    if (hdr8[0] != 'q' || hdr8[1] != 'o' || hdr8[2] != 'a' || hdr8[3] != 'f') {
        return false;
    }
    out->total_samples = rd_be32(hdr8 + 4U);
    out->valid = (out->total_samples > 0U);
    return out->valid;
}

bool r1_qoa_parse_frame_hdr(const uint8_t hdr8[R1_QOA_HDR_BYTES], r1_qoa_frame_hdr_t *out) {
    if (!hdr8 || !out) return false;
    uint8_t ch = hdr8[0];
    uint32_t sr = ((uint32_t)hdr8[1] << 16) | ((uint32_t)hdr8[2] << 8) | (uint32_t)hdr8[3];
    uint16_t fs = rd_be16(hdr8 + 4U);
    uint16_t fz = rd_be16(hdr8 + 6U);
    if (ch == 0U || ch > R1_QOA_MAX_CHANNELS || sr < 8000U || sr > 96000U || fs == 0U) {
        return false;
    }
    uint32_t slices = ((uint32_t)fs + R1_QOA_SLICE_LEN - 1U) / R1_QOA_SLICE_LEN;
    uint32_t expected_fz = 8U + (uint32_t)ch * (16U + slices * 8U);
    if (fz != expected_fz) {
        return false;
    }
    out->channels = ch;
    out->sample_rate = sr;
    out->frame_samples = fs;
    out->frame_size = fz;
    return true;
}

void r1_qoa_read_lms_state(const uint8_t in16[16], r1_qoa_lms_t *lms) {
    if (!in16 || !lms) return;
    for (int i = 0; i < 4; i++) {
        lms->history[i] = rd_s16be(in16 + (size_t)i * 2U);
        lms->weights[i] = rd_s16be(in16 + 8U + (size_t)i * 2U);
    }
}

#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
static inline uint32_t qoa_pack_i16x2(int32_t a, int32_t b) {
    return (uint32_t)(uint16_t)a | ((uint32_t)(uint16_t)b << 16);
}

static inline void qoa_copy_dq16(int16_t dst[8], const int16_t src[8]) {
    uint32_t *d = (uint32_t *)(void *)dst;
    const uint32_t *s = (const uint32_t *)(const void *)src;
    d[0] = s[0];
    d[1] = s[1];
    d[2] = s[2];
    d[3] = s[3];
}

/* Guarantees |w_i| <= 32767 AND |w0|+|w1|+|w2|+|w3| <= 65535 for all 20 samples
 * so |sum| <= 65535*32768 < INT32_MAX and SMUAD+SMLAD+asr #13 is 0-LSB bit-exact. */
static inline bool qoa_w_safe_smuad(uint32_t w01, uint32_t w23, uint32_t sf) {
    int32_t lim4 = k_qoa_lim4[sf];
    if (lim4 < 0) return false;
    int32_t w0 = (int16_t)(w01 & 0xFFFFU);
    int32_t w1 = (int16_t)(w01 >> 16);
    int32_t w2 = (int16_t)(w23 & 0xFFFFU);
    int32_t w3 = (int16_t)(w23 >> 16);
    uint32_t lim4_x2 = (uint32_t)(lim4 + lim4);
    if ((uint32_t)(w0 + lim4) <= lim4_x2 &&
        (uint32_t)(w1 + lim4) <= lim4_x2 &&
        (uint32_t)(w2 + lim4) <= lim4_x2 &&
        (uint32_t)(w3 + lim4) <= lim4_x2) {
        return true;
    }
    int32_t lim_sum = k_qoa_limsum[sf];
    int32_t lim16 = k_qoa_lim16[sf];
    uint32_t lim16_x2 = (uint32_t)(lim16 + lim16);
    if ((uint32_t)(w0 + lim16) > lim16_x2) return false;
    if ((uint32_t)(w1 + lim16) > lim16_x2) return false;
    if ((uint32_t)(w2 + lim16) > lim16_x2) return false;
    if ((uint32_t)(w3 + lim16) > lim16_x2) return false;
    int32_t a0 = (w0 < 0) ? -w0 : w0;
    int32_t a1 = (w1 < 0) ? -w1 : w1;
    int32_t a2 = (w2 < 0) ? -w2 : w2;
    int32_t a3 = (w3 < 0) ? -w3 : w3;
    return (a0 + a1 + a2 + a3) <= lim_sum;
}

#define QOA_STEP_SMUAD() \
    "lsrs    %[dq], %[bits], #29\n\t" \
    "lsls    %[bits], %[bits], #3\n\t" \
    "ldrsh   %[dq], [%[dqt], %[dq], lsl #1]\n\t" \
    "smuad   %[lo], %[w01], %[h01]\n\t" \
    "smlad   %[lo], %[w23], %[h23], %[lo]\n\t" \
    "add     %[lo], %[dq], %[lo], asr #13\n\t" \
    "ssat    %[lo], #16, %[lo]\n\t" \
    "strh    %[lo], [%[op]], #2\n\t" \
    "asrs    %[dq], %[dq], #4\n\t" \
    "pkhbt   %[dq], %[dq], %[dq], lsl #16\n\t" \
    "ssub16  %[hi], %[zero], %[dq]\n\t" \
    "sadd16  %[tmp], %[h01], %[zero]\n\t" \
    "sel     %[tmp], %[dq], %[hi]\n\t" \
    "sadd16  %[w01], %[w01], %[tmp]\n\t" \
    "sadd16  %[tmp], %[h23], %[zero]\n\t" \
    "sel     %[tmp], %[dq], %[hi]\n\t" \
    "sadd16  %[w23], %[w23], %[tmp]\n\t" \
    "lsrs    %[h01], %[h01], #16\n\t" \
    "pkhbt   %[h01], %[h01], %[h23], lsl #16\n\t" \
    "lsrs    %[h23], %[h23], #16\n\t" \
    "pkhbt   %[h23], %[h23], %[lo], lsl #16\n\t"
#endif

__attribute__((noinline)) void r1_qoa_decode_slice(r1_qoa_lms_t *lms,
                                                   const uint8_t slice8[8],
                                                   size_t num_samples,
                                                   int16_t *out_i16) {
    if (!lms || !slice8 || !out_i16) return;
    if (num_samples > R1_QOA_SLICE_LEN) num_samples = R1_QOA_SLICE_LEN;

    uint32_t hi = rd_be32(slice8);
    uint32_t lo = rd_be32(slice8 + 4U);
    uint32_t sf = (hi >> 28) & 0x0FU;
    const int16_t *dq_row = k_qoa_dequant[sf];

    int32_t h0 = lms->history[0];
    int32_t h1 = lms->history[1];
    int32_t h2 = lms->history[2];
    int32_t h3 = lms->history[3];
    int32_t w0 = lms->weights[0];
    int32_t w1 = lms->weights[1];
    int32_t w2 = lms->weights[2];
    int32_t w3 = lms->weights[3];

    /* Unpack 20 x 3-bit residuals from 60-bit [hi:lo] (bits 59..0) with zero gap */
    uint32_t cur_hi = (hi << 4) | (lo >> 28);
    uint32_t cur_lo = lo << 4;

#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    /* Zero-spill Cortex-M4F SMLALD fast path when all 4 weights stay strictly inside
     * [-32767, +32767] for the entire slice (true for >99.9% of audio slices). */
    const int32_t max_delta = ((int32_t)k_qoa_max_delta[sf]);
    const int32_t lim = 32767 - (int32_t)num_samples * max_delta;
    if (num_samples > 0U && lim >= 0 &&
        w0 >= -lim && w0 <= lim && w1 >= -lim && w1 <= lim &&
        w2 >= -lim && w2 <= lim && w3 >= -lim && w3 <= lim) {
        uint32_t h01 = qoa_pack_i16x2(h0, h1);
        uint32_t h23 = qoa_pack_i16x2(h2, h3);
        uint32_t w01 = qoa_pack_i16x2(w0, w1);
        uint32_t w23 = qoa_pack_i16x2(w2, w3);
        int16_t dq_ram[8] __attribute__((aligned(4)));
        qoa_copy_dq16(dq_ram, dq_row);
        int16_t *out_ptr = out_i16;
        int16_t *out_end = out_i16 + num_samples;
        uint32_t acc_lo, acc_hi, dq_reg, tmp_reg;
        __asm__ volatile (
            "1:\n\t"
            "lsrs    %[dq], %[chi], #29\n\t"
            "lsls    %[chi], %[chi], #3\n\t"
            "orr     %[chi], %[chi], %[clo], lsr #29\n\t"
            "lsls    %[clo], %[clo], #3\n\t"
            "ldrsh   %[dq], [%[dqt], %[dq], lsl #1]\n\t"
            "movs    %[lo], #0\n\t"
            "movs    %[hi], #0\n\t"
            "smlald  %[lo], %[hi], %[w01], %[h01]\n\t"
            "smlald  %[lo], %[hi], %[w23], %[h23]\n\t"
            "lsrs    %[lo], %[lo], #13\n\t"
            "orr     %[lo], %[lo], %[hi], lsl #19\n\t"
            "add     %[lo], %[lo], %[dq]\n\t"
            "ssat    %[lo], #16, %[lo]\n\t"
            "strh    %[lo], [%[op]], #2\n\t"
            "asrs    %[dq], %[dq], #4\n\t"
            "rsbs    %[hi], %[dq], #0\n\t"
            "pkhbt   %[dq], %[dq], %[dq], lsl #16\n\t"
            "pkhbt   %[hi], %[hi], %[hi], lsl #16\n\t"
            "movs    %[tmp], #0\n\t"
            "sadd16  %[tmp], %[h01], %[tmp]\n\t"
            "sel     %[tmp], %[dq], %[hi]\n\t"
            "sadd16  %[w01], %[w01], %[tmp]\n\t"
            "movs    %[tmp], #0\n\t"
            "sadd16  %[tmp], %[h23], %[tmp]\n\t"
            "sel     %[tmp], %[dq], %[hi]\n\t"
            "sadd16  %[w23], %[w23], %[tmp]\n\t"
            "lsrs    %[h01], %[h01], #16\n\t"
            "pkhbt   %[h01], %[h01], %[h23], lsl #16\n\t"
            "lsrs    %[h23], %[h23], #16\n\t"
            "pkhbt   %[h23], %[h23], %[lo], lsl #16\n\t"
            "cmp     %[op], %[oe]\n\t"
            "blo     1b\n\t"
            : [chi] "+r"(cur_hi), [clo] "+r"(cur_lo),
              [h01] "+r"(h01),    [h23] "+r"(h23),
              [w01] "+r"(w01),    [w23] "+r"(w23),
              [op]  "+r"(out_ptr),
              [lo]  "=&r"(acc_lo), [hi] "=&r"(acc_hi),
              [dq]  "=&r"(dq_reg), [tmp] "=&r"(tmp_reg)
            : [dqt] "r"(dq_ram),  [oe] "r"(out_end)
            : "cc", "memory"
        );
        lms->history[0] = (int16_t)(h01 & 0xFFFFU);
        lms->history[1] = (int16_t)(h01 >> 16);
        lms->history[2] = (int16_t)(h23 & 0xFFFFU);
        lms->history[3] = (int16_t)(h23 >> 16);
        lms->weights[0] = (int16_t)(w01 & 0xFFFFU);
        lms->weights[1] = (int16_t)(w01 >> 16);
        lms->weights[2] = (int16_t)(w23 & 0xFFFFU);
        lms->weights[3] = (int16_t)(w23 >> 16);
        return;
    }
#endif

    for (size_t i = 0U; i < num_samples; i++) {
        uint8_t q = (uint8_t)((cur_hi >> 29) & 0x07U);
        cur_hi = (cur_hi << 3) | (cur_lo >> 29);
        cur_lo <<= 3;

        int64_t sum = (int64_t)w0 * (int64_t)h0 +
                      (int64_t)w1 * (int64_t)h1 +
                      (int64_t)w2 * (int64_t)h2 +
                      (int64_t)w3 * (int64_t)h3;
        int32_t pred = asr13_i64(sum);
        int32_t dq = (int32_t)dq_row[q];
        int32_t rec = clamp_i16(pred + dq);
        int32_t delta = asr4(dq);
        w0 += (h0 < 0) ? -delta : delta;
        w1 += (h1 < 0) ? -delta : delta;
        w2 += (h2 < 0) ? -delta : delta;
        w3 += (h3 < 0) ? -delta : delta;
        h0 = h1;
        h1 = h2;
        h2 = h3;
        h3 = rec;
        out_i16[i] = (int16_t)rec;
    }

    lms->history[0] = h0;
    lms->history[1] = h1;
    lms->history[2] = h2;
    lms->history[3] = h3;
    lms->weights[0] = w0;
    lms->weights[1] = w1;
    lms->weights[2] = w2;
    lms->weights[3] = w3;
}

__attribute__((noinline)) void r1_qoa_decode_slices_ch(r1_qoa_lms_t *lms,
                                                       const uint8_t *slices_base,
                                                       size_t stride_bytes,
                                                       size_t num_slices,
                                                       int16_t *out_i16) {
    if (!lms || !slices_base || !out_i16 || num_slices == 0U) return;
#if !defined(DUBSPECIAL_HOST_TEST) && defined(__arm__)
    int16_t dq_ram[8] __attribute__((aligned(4)));
    uint32_t prev_sf = 0xFFU;
    const uint32_t zero = 0U;
    uint32_t h01 = qoa_pack_i16x2(lms->history[0], lms->history[1]);
    uint32_t h23 = qoa_pack_i16x2(lms->history[2], lms->history[3]);
    uint32_t w01 = qoa_pack_i16x2(lms->weights[0], lms->weights[1]);
    uint32_t w23 = qoa_pack_i16x2(lms->weights[2], lms->weights[3]);
    int16_t *op = out_i16;
    const uint8_t *sp = slices_base;
    for (size_t k = 0U; k < num_slices; k++, sp += stride_bytes) {
        uint32_t hi = rd_be32(sp);
        uint32_t lo = rd_be32(sp + 4U);
        uint32_t sf = (hi >> 28) & 0x0FU;
        if (qoa_w_safe_smuad(w01, w23, sf)) {
            if (sf != prev_sf) {
                qoa_copy_dq16(dq_ram, k_qoa_dequant[sf]);
                prev_sf = sf;
            }
            uint32_t bits = (((hi << 4) | (lo >> 28)) & ~3U) | 2U;
            uint32_t lo_r, hi_r, dq_r, tmp_r;
            __asm__ volatile (
                "1:\n\t"
                QOA_STEP_SMUAD()
                QOA_STEP_SMUAD()
                "lsls    %[tmp], %[bits], #1\n\t"
                "bne     1b\n\t"
                : [bits] "+r"(bits),
                  [h01]  "+r"(h01), [h23] "+r"(h23),
                  [w01]  "+r"(w01), [w23] "+r"(w23),
                  [op]   "+r"(op),
                  [lo]   "=&r"(lo_r), [hi] "=&r"(hi_r),
                  [dq]   "=&r"(dq_r), [tmp] "=&r"(tmp_r)
                : [dqt] "r"(dq_ram), [zero] "r"(zero)
                : "cc", "memory"
            );
            bits = (lo << 2) | 2U;
            __asm__ volatile (
                "1:\n\t"
                QOA_STEP_SMUAD()
                QOA_STEP_SMUAD()
                "lsls    %[tmp], %[bits], #1\n\t"
                "bne     1b\n\t"
                : [bits] "+r"(bits),
                  [h01]  "+r"(h01), [h23] "+r"(h23),
                  [w01]  "+r"(w01), [w23] "+r"(w23),
                  [op]   "+r"(op),
                  [lo]   "=&r"(lo_r), [hi] "=&r"(hi_r),
                  [dq]   "=&r"(dq_r), [tmp] "=&r"(tmp_r)
                : [dqt] "r"(dq_ram), [zero] "r"(zero)
                : "cc", "memory"
            );
        } else {
            lms->history[0] = (int16_t)(h01 & 0xFFFFU);
            lms->history[1] = (int16_t)(h01 >> 16);
            lms->history[2] = (int16_t)(h23 & 0xFFFFU);
            lms->history[3] = (int16_t)(h23 >> 16);
            lms->weights[0] = (int16_t)(w01 & 0xFFFFU);
            lms->weights[1] = (int16_t)(w01 >> 16);
            lms->weights[2] = (int16_t)(w23 & 0xFFFFU);
            lms->weights[3] = (int16_t)(w23 >> 16);
            r1_qoa_decode_slice(lms, sp, R1_QOA_SLICE_LEN, op);
            op += R1_QOA_SLICE_LEN;
            h01 = qoa_pack_i16x2(lms->history[0], lms->history[1]);
            h23 = qoa_pack_i16x2(lms->history[2], lms->history[3]);
            w01 = qoa_pack_i16x2(lms->weights[0], lms->weights[1]);
            w23 = qoa_pack_i16x2(lms->weights[2], lms->weights[3]);
        }
    }
    lms->history[0] = (int16_t)(h01 & 0xFFFFU);
    lms->history[1] = (int16_t)(h01 >> 16);
    lms->history[2] = (int16_t)(h23 & 0xFFFFU);
    lms->history[3] = (int16_t)(h23 >> 16);
    lms->weights[0] = (int16_t)(w01 & 0xFFFFU);
    lms->weights[1] = (int16_t)(w01 >> 16);
    lms->weights[2] = (int16_t)(w23 & 0xFFFFU);
    lms->weights[3] = (int16_t)(w23 >> 16);
#else
    for (size_t k = 0U; k < num_slices; k++) {
        r1_qoa_decode_slice(lms, slices_base + k * stride_bytes,
                            R1_QOA_SLICE_LEN, out_i16 + k * R1_QOA_SLICE_LEN);
    }
#endif
}

void r1_qoa_rom_init(r1_qoa_rom_player_t *p) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
}

void r1_qoa_rom_stop(r1_qoa_rom_player_t *p) {
    if (!p) return;
    p->active = false;
}

bool r1_qoa_rom_is_active(const r1_qoa_rom_player_t *p) {
    return (p != NULL) && p->active;
}

void r1_qoa_rom_trigger_no_stems(r1_qoa_rom_player_t *p) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
    r1_qoa_file_hdr_t fh;
    if (!r1_qoa_parse_header(SP1_VOICE_NO_STEMS_QOA, &fh)) {
        return;
    }
    p->data = SP1_VOICE_NO_STEMS_QOA;
    p->data_len = SP1_VOICE_NO_STEMS_QOA_LEN;
    p->pos = 8U;
    p->total_samples = fh.total_samples;
    p->decoded_samples = 0U;
    p->frame_rem = 0U;
    p->slice_pos = 0U;
    p->slice_len = 0U;
    p->up_phase = 0U;
    p->active = true;
}

static bool rom_next_sample(r1_qoa_rom_player_t *p, int16_t *out) {
    if (p->decoded_samples >= p->total_samples) {
        p->active = false;
        return false;
    }
    if (p->slice_pos >= p->slice_len) {
        if (p->frame_rem == 0U) {
            if (p->pos + 24U > p->data_len) {
                p->active = false;
                return false;
            }
            r1_qoa_frame_hdr_t fhdr;
            if (!r1_qoa_parse_frame_hdr(p->data + p->pos, &fhdr) || fhdr.channels != 1U) {
                p->active = false;
                return false;
            }
            p->pos += 8U;
            r1_qoa_read_lms_state(p->data + p->pos, &p->lms);
            p->pos += 16U;
            p->frame_rem = fhdr.frame_samples;
        }
        if (p->pos + 8U > p->data_len) {
            p->active = false;
            return false;
        }
        size_t take = (p->frame_rem < R1_QOA_SLICE_LEN) ? p->frame_rem : R1_QOA_SLICE_LEN;
        r1_qoa_decode_slice(&p->lms, p->data + p->pos, take, p->slice_buf);
        p->pos += 8U;
        p->slice_pos = 0U;
        p->slice_len = (uint8_t)take;
        p->frame_rem = (uint16_t)(p->frame_rem - (uint16_t)take);
    }
    *out = p->slice_buf[p->slice_pos++];
    p->decoded_samples++;
    return true;
}

__attribute__((noinline)) void r1_qoa_rom_render_add_48k(r1_qoa_rom_player_t *p,
                                                         float gain,
                                                         float *out_l,
                                                         float *out_r,
                                                         size_t frames) {
    if (!p || !p->active || !out_l || !out_r || frames == 0U) return;
    const float sc = gain * (1.0f / 32768.0f);
    for (size_t i = 0U; i < frames; i++) {
        if (!p->active) break;
        float s;
        if (p->up_phase == 0U) {
            p->prev_s = p->cur_s;
            int16_t next = 0;
            if (!rom_next_sample(p, &next)) {
                break;
            }
            p->cur_s = next;
            s = (float)(p->prev_s + p->cur_s) * (0.5f * sc);
            p->up_phase = 1U;
        } else {
            s = (float)p->cur_s * sc;
            p->up_phase = 0U;
        }
        out_l[i] += s;
        out_r[i] += s;
    }
}
