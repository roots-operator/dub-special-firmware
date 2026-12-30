/*
 * (   (  ( dub+special )  )   ) — R1 WAV PCM Decoder (16/24-bit, 1..8 ch)
 *
 * SPDX-License-Identifier: MIT
 */

#include "r1_codec_wav.h"
#include <string.h>

static inline uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline int32_t rd_s16le(const uint8_t *p) {
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8);
    return (int32_t)(u ^ 0x8000U) - 0x8000;
}

static inline int32_t rd_s24le(const uint8_t *p) {
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
    return (int32_t)(u ^ 0x00800000UL) - 0x00800000L;
}

bool r1_wav_parse_header(const uint8_t *buf, size_t len, r1_wav_info_t *out) {
    if (!buf || !out || len < 44U) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (memcmp(buf, "RIFF", 4) != 0 || memcmp(buf + 8, "WAVE", 4) != 0) {
        return false;
    }

    size_t pos = 12U;
    bool got_fmt = false;
    bool got_data = false;

    while (pos + 8U <= len) {
        const uint8_t *id = buf + pos;
        uint32_t sz = rd_le32(buf + pos + 4U);
        size_t body = pos + 8U;
        if (memcmp(id, "fmt ", 4) == 0) {
            if (sz < 16U || body + 16U > len) {
                return false;
            }
            uint16_t tag = rd_le16(buf + body + 0U);
            uint16_t ch = rd_le16(buf + body + 2U);
            uint32_t sr = rd_le32(buf + body + 4U);
            uint16_t ba = rd_le16(buf + body + 12U);
            uint16_t bps = rd_le16(buf + body + 14U);
            uint16_t spb = 0U;

            if (tag == 0xFFFEU) {
                if (sz < 40U || body + 40U > len) {
                    return false;
                }
                /* SubFormat first 2 bytes: 0x0001 = PCM, 0x0011 = IMA-ADPCM */
                static const uint8_t k_guid_tail[14] = {
                    0x00U, 0x00U, 0x00U, 0x00U, 0x10U, 0x00U, 0x80U, 0x00U,
                    0x00U, 0xAAU, 0x00U, 0x38U, 0x9BU, 0x71U
                };
                if (memcmp(buf + body + 26U, k_guid_tail, 14U) != 0) {
                    return false;
                }
                tag = rd_le16(buf + body + 24U);
            } else if (tag == 0x0011U && sz >= 20U && body + 20U <= len) {
                spb = rd_le16(buf + body + 18U);
            }

            if (ch == 0U || ch > 8U || sr < 8000U || sr > 96000U) {
                return false;
            }
            if (tag == 0x0001U) {
                if (bps != 16U && bps != 24U) {
                    return false;
                }
                ba = (uint16_t)(ch * (bps / 8U));
            } else if (tag == 0x0011U) {
                if (bps != 4U || ba == 0U || spb == 0U) {
                    return false;
                }
            } else {
                return false;
            }

            out->format_tag = tag;
            out->channels = ch;
            out->sample_rate = sr;
            out->block_align = ba;
            out->bits_per_sample = bps;
            out->samples_per_block = spb;
            got_fmt = true;
        } else if (memcmp(id, "data", 4) == 0) {
            out->data_offset = (uint32_t)body;
            out->data_bytes = sz;
            got_data = true;
            break;
        }

        uint32_t adv = sz + (sz & 1U);
        if (adv > len - body) {
            break;
        }
        pos = body + adv;
    }

    if (!got_fmt || !got_data || out->block_align == 0U) {
        return false;
    }
    if (out->format_tag == 0x0001U) {
        out->total_frames = out->data_bytes / out->block_align;
    } else {
        uint32_t nblk = out->data_bytes / out->block_align;
        out->total_frames = nblk * out->samples_per_block;
    }
    out->valid = (out->total_frames > 0U);
    return out->valid;
}

__attribute__((noinline)) size_t r1_wav_unpack_stream_f32(const uint8_t *src,
                                                          size_t avail_bytes,
                                                          uint16_t channels,
                                                          uint16_t bits_per_sample,
                                                          float *out_l,
                                                          float *out_r,
                                                          size_t max_frames,
                                                          size_t *out_bytes_used) {
    if (!src || !out_l || !out_r || max_frames == 0U || channels == 0U || channels > 2U) {
        if (out_bytes_used) *out_bytes_used = 0U;
        return 0U;
    }
    const size_t bps_bytes = (bits_per_sample == 24U) ? 3U : 2U;
    const size_t frame_bytes = (size_t)channels * bps_bytes;
    size_t n = avail_bytes / frame_bytes;
    if (n > max_frames) n = max_frames;

    if (bits_per_sample == 16U) {
        const float scale = 1.0f / 32768.0f;
        if (channels == 1U) {
            for (size_t i = 0U; i < n; i++) {
                float v = (float)rd_s16le(src + i * 2U) * scale;
                out_l[i] = v;
                out_r[i] = v;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                const uint8_t *p = src + i * 4U;
                out_l[i] = (float)rd_s16le(p) * scale;
                out_r[i] = (float)rd_s16le(p + 2U) * scale;
            }
        }
    } else {
        const float scale = 1.0f / 8388608.0f;
        if (channels == 1U) {
            for (size_t i = 0U; i < n; i++) {
                float v = (float)rd_s24le(src + i * 3U) * scale;
                out_l[i] = v;
                out_r[i] = v;
            }
        } else {
            for (size_t i = 0U; i < n; i++) {
                const uint8_t *p = src + i * 6U;
                out_l[i] = (float)rd_s24le(p) * scale;
                out_r[i] = (float)rd_s24le(p + 3U) * scale;
            }
        }
    }

    if (out_bytes_used) *out_bytes_used = n * frame_bytes;
    return n;
}

__attribute__((noinline)) size_t r1_wav_unpack_stereo_f32(const uint8_t *src,
                                                          size_t avail_bytes,
                                                          uint16_t channels,
                                                          uint16_t bits_per_sample,
                                                          float *out_l,
                                                          float *out_r,
                                                          size_t max_frames,
                                                          size_t *out_bytes_used) {
    if (channels == 1U || channels == 2U) {
        return r1_wav_unpack_stream_f32(src, avail_bytes, channels, bits_per_sample,
                                        out_l, out_r, max_frames, out_bytes_used);
    }
    if (!src || !out_l || !out_r || max_frames == 0U || channels < 4U || channels > 8U) {
        if (out_bytes_used) *out_bytes_used = 0U;
        return 0U;
    }
    const size_t bps_bytes = (bits_per_sample == 24U) ? 3U : 2U;
    const size_t frame_bytes = (size_t)channels * bps_bytes;
    size_t n = avail_bytes / frame_bytes;
    if (n > max_frames) n = max_frames;

    const float scale = (bits_per_sample == 24U) ? (1.0f / 8388608.0f) : (1.0f / 32768.0f);
    for (size_t i = 0U; i < n; i++) {
        const uint8_t *p = src + i * frame_bytes;
        int32_t sum_l = 0;
        int32_t sum_r = 0;
        for (uint16_t c = 0U; c + 1U < channels; c += 2U) {
            if (bits_per_sample == 24U) {
                sum_l += rd_s24le(p + (size_t)c * 3U);
                sum_r += rd_s24le(p + (size_t)(c + 1U) * 3U);
            } else {
                sum_l += rd_s16le(p + (size_t)c * 2U);
                sum_r += rd_s16le(p + (size_t)(c + 1U) * 2U);
            }
        }
        out_l[i] = (float)sum_l * scale;
        out_r[i] = (float)sum_r * scale;
    }

    if (out_bytes_used) *out_bytes_used = n * frame_bytes;
    return n;
}
