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

static const int16_t k_qoa_dequant[16][8] = {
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
