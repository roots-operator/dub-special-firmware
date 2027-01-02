/*
 * (   (  ( dub+special )  )   ) — Mode 1 Native Stereo MP3 Decoder & Resampler
 *
 * SPDX-License-Identifier: MIT
 */

#include "r1_codec_mp3.h"
#include <string.h>

#define MINIMP3_ONLY_MP3
#define MINIMP3_NO_SIMD
#define MINIMP3_IMPLEMENTATION

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wimplicit-fallthrough"
#if !defined(__clang__)
#pragma GCC diagnostic ignored "-Wmaybe-uninitialized"
#endif
#endif
#include "third_party/minimp3.h"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

typedef struct {
    mp3dec_t         dec;
    mp3dec_scratch_t scratch;
} r1_mp3_impl_t;

_Static_assert(sizeof(r1_mp3_impl_t) <= sizeof(r1_mp3_dec_t),
               "r1_mp3_dec_t opaque storage too small for mp3dec_t + mp3dec_scratch_t");

/* =========================== Helpers =========================== */

static inline uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |
           (uint32_t)p[3];
}

static inline uint32_t rd_synchsafe32(const uint8_t *p) {
    return (((uint32_t)p[0] & 0x7FUL) << 21) |
           (((uint32_t)p[1] & 0x7FUL) << 14) |
           (((uint32_t)p[2] & 0x7FUL) << 7)  |
           ((uint32_t)p[3] & 0x7FUL);
}

static size_t mp3_utf8_append_cp(char *dst, size_t pos, size_t cap, uint32_t cp) {
    if (cp == 0U || cp > 0x10FFFFUL) return pos;
    if (cp < 0x80UL) {
        if (pos + 1U < cap) dst[pos++] = (char)cp;
    } else if (cp < 0x800UL) {
        if (pos + 2U < cap) {
            dst[pos++] = (char)(0xC0UL | (cp >> 6));
            dst[pos++] = (char)(0x80UL | (cp & 0x3FUL));
        }
    } else if (cp < 0x10000UL) {
        if (pos + 3U < cap) {
            dst[pos++] = (char)(0xE0UL | (cp >> 12));
            dst[pos++] = (char)(0x80UL | ((cp >> 6) & 0x3FUL));
            dst[pos++] = (char)(0x80UL | (cp & 0x3FUL));
        }
    } else {
        if (pos + 4U < cap) {
            dst[pos++] = (char)(0xF0UL | (cp >> 18));
            dst[pos++] = (char)(0x80UL | ((cp >> 12) & 0x3FUL));
            dst[pos++] = (char)(0x80UL | ((cp >> 6) & 0x3FUL));
            dst[pos++] = (char)(0x80UL | (cp & 0x3FUL));
        }
    }
    return pos;
}

static void mp3_trim_spaces_inplace(char *s) {
    size_t len = strlen(s);
    while (len > 0U && (s[len - 1U] == ' ' || s[len - 1U] == '\t' || s[len - 1U] == '\r' || s[len - 1U] == '\n')) {
        s[--len] = '\0';
    }
    size_t start = 0U;
    while (s[start] == ' ' || s[start] == '\t') start++;
    if (start > 0U) {
        memmove(s, s + start, len - start + 1U);
    }
}

static void id3_decode_text(const uint8_t *data, size_t len, char out[28]) {
    if (!data || len < 2U || !out) return;
    uint8_t enc = data[0];
    const uint8_t *p = data + 1U;
    size_t rem = len - 1U;
    char tmp[28];
    size_t pos = 0U;

    if (enc == 0U) {
        /* ISO-8859-1 -> UTF-8 */
        for (size_t i = 0U; i < rem && p[i] != 0U; i++) {
            pos = mp3_utf8_append_cp(tmp, pos, sizeof(tmp), p[i]);
        }
    } else if (enc == 3U) {
        /* UTF-8 */
        size_t n = 0U;
        while (n < rem && p[n] != 0U && n < 27U) n++;
        if (n == 27U && n < rem && ((p[27] & 0xC0U) == 0x80U)) {
            while (n > 0U && ((p[n] & 0xC0U) == 0x80U)) n--;
        }
        memcpy(tmp, p, n);
        pos = n;
    } else if (enc == 1U || enc == 2U) {
        /* UTF-16 with BOM (enc=1) or UTF-16BE (enc=2) */
        bool le = false;
        if (enc == 1U && rem >= 2U) {
            if (p[0] == 0xFFU && p[1] == 0xFEU) {
                le = true;
                p += 2U;
                rem -= 2U;
            } else if (p[0] == 0xFEU && p[1] == 0xFFU) {
                le = false;
                p += 2U;
                rem -= 2U;
            }
        }
        for (size_t i = 0U; i + 1U < rem; i += 2U) {
            uint16_t w = le ? (uint16_t)((uint16_t)p[i] | ((uint16_t)p[i + 1U] << 8))
                            : (uint16_t)(((uint16_t)p[i] << 8) | (uint16_t)p[i + 1U]);
            if (w == 0U) break;
            if (w >= 0xD800U && w <= 0xDBFFU && i + 3U < rem) {
                uint16_t w2 = le ? (uint16_t)((uint16_t)p[i + 2U] | ((uint16_t)p[i + 3U] << 8))
                                 : (uint16_t)(((uint16_t)p[i + 2U] << 8) | (uint16_t)p[i + 3U]);
                if (w2 >= 0xDC00U && w2 <= 0xDFFFU) {
                    uint32_t cp = 0x10000UL + (((uint32_t)(w - 0xD800U) << 10) | (uint32_t)(w2 - 0xDC00U));
                    pos = mp3_utf8_append_cp(tmp, pos, sizeof(tmp), cp);
                    i += 2U;
                    continue;
                }
            }
            pos = mp3_utf8_append_cp(tmp, pos, sizeof(tmp), w);
        }
    } else {
        return;
    }

    tmp[pos] = '\0';
    mp3_trim_spaces_inplace(tmp);
    if (tmp[0] != '\0') {
        memcpy(out, tmp, sizeof(tmp));
    }
}

/* =========================== ID3v2 / ID3v1 Parsing =========================== */

uint32_t r1_mp3_parse_id3v2(const uint8_t *buf,
                            size_t len,
                            char artist_out[28],
                            char title_out[28]) {
    if (!buf || len < 10U) return 0U;
    if (buf[0] != 'I' || buf[1] != 'D' || buf[2] != '3') return 0U;
    uint8_t ver_maj = buf[3];
    uint8_t ver_min = buf[4];
    if (ver_maj == 0xFFU || ver_min == 0xFFU || ver_maj < 2U || ver_maj > 4U) return 0U;
    if ((buf[6] | buf[7] | buf[8] | buf[9]) & 0x80U) return 0U;

    uint8_t flags = buf[5];
    uint32_t tag_size = rd_synchsafe32(buf + 6U);
    uint32_t total = 10U + tag_size + ((flags & 0x10U) ? 10U : 0U);

    if (!artist_out && !title_out) return total;

    /* Walk available prefix frames (capped to `len` and tag body) for TIT2 / TPE1 */
    size_t body_end = (10U + tag_size < (uint32_t)len) ? (size_t)(10U + tag_size) : len;
    size_t pos = 10U;
    if ((flags & 0x40U) && pos + 4U <= body_end) {
        uint32_t ext_sz = (ver_maj == 4U) ? rd_synchsafe32(buf + pos) : (rd_be32(buf + pos) + 4U);
        if (ext_sz > body_end - pos) return total;
        pos += ext_sz;
    }

    bool got_title = (title_out == NULL);
    bool got_artist = (artist_out == NULL);

    if (ver_maj == 2U) {
        /* ID3v2.2: 3-byte ID + 3-byte BE size */
        while (pos + 6U <= body_end && !(got_title && got_artist)) {
            if (buf[pos] == 0U) break;
            uint32_t fsz = ((uint32_t)buf[pos + 3U] << 16) |
                           ((uint32_t)buf[pos + 4U] << 8)  |
                           (uint32_t)buf[pos + 5U];
            pos += 6U;
            if (fsz == 0U || fsz > body_end - pos) break;
            if (!got_title && memcmp(buf + pos - 6U, "TT2", 3U) == 0) {
                id3_decode_text(buf + pos, fsz, title_out);
                got_title = true;
            } else if (!got_artist && memcmp(buf + pos - 6U, "TP1", 3U) == 0) {
                id3_decode_text(buf + pos, fsz, artist_out);
                got_artist = true;
            }
            pos += fsz;
        }
    } else {
        /* ID3v2.3 / ID3v2.4: 4-byte ID + 4-byte size + 2-byte flags */
        while (pos + 10U <= body_end && !(got_title && got_artist)) {
            if (buf[pos] == 0U) break;
            uint32_t fsz = (ver_maj == 4U) ? rd_synchsafe32(buf + pos + 4U) : rd_be32(buf + pos + 4U);
            const uint8_t *fid = buf + pos;
            pos += 10U;
            if (fsz == 0U || fsz > body_end - pos) break;
            if (!got_title && memcmp(fid, "TIT2", 4U) == 0) {
                id3_decode_text(buf + pos, fsz, title_out);
                got_title = true;
            } else if (!got_artist && memcmp(fid, "TPE1", 4U) == 0) {
                id3_decode_text(buf + pos, fsz, artist_out);
                got_artist = true;
            }
            pos += fsz;
        }
    }
    return total;
}

bool r1_mp3_parse_id3v1(const uint8_t tail128[128],
                        char artist_out[28],
                        char title_out[28]) {
    if (!tail128) return false;
    if (tail128[0] != 'T' || tail128[1] != 'A' || tail128[2] != 'G') return false;

    if (title_out) {
        char tmp[28];
        size_t pos = 0U;
        for (size_t i = 0U; i < 30U && tail128[3U + i] != 0U; i++) {
            pos = mp3_utf8_append_cp(tmp, pos, sizeof(tmp), tail128[3U + i]);
        }
        tmp[pos] = '\0';
        mp3_trim_spaces_inplace(tmp);
        if (tmp[0] != '\0') memcpy(title_out, tmp, sizeof(tmp));
    }
    if (artist_out) {
        char tmp[28];
        size_t pos = 0U;
        for (size_t i = 0U; i < 30U && tail128[33U + i] != 0U; i++) {
            pos = mp3_utf8_append_cp(tmp, pos, sizeof(tmp), tail128[33U + i]);
        }
        tmp[pos] = '\0';
        mp3_trim_spaces_inplace(tmp);
        if (tmp[0] != '\0') memcpy(artist_out, tmp, sizeof(tmp));
    }
    return true;
}

/* =========================== MPEG Header & Xing/VBRI Probe =========================== */

static bool mp3_parse_hdr(const uint8_t h[4],
                          uint32_t *out_sr,
                          uint16_t *out_kbps,
                          uint8_t *out_ch,
                          uint16_t *out_samples,
                          uint32_t *out_frame_bytes,
                          bool *out_mpeg1) {
    /* Sync 0xFFE, valid version != 1, Layer III (bits[2:1] == 01), bitrate != 0 && != 15, sr != 3 */
    if (h[0] != 0xFFU || (h[1] & 0xE0U) != 0xE0U) return false;
    uint8_t ver = (h[1] >> 3) & 0x03U;  /* 3=MPEG1, 2=MPEG2, 0=MPEG2.5, 1=reserved */
    uint8_t lay = (h[1] >> 1) & 0x03U;  /* 1=Layer III */
    uint8_t bri = (h[2] >> 4) & 0x0FU;
    uint8_t sri = (h[2] >> 2) & 0x03U;
    uint8_t pad = (h[2] >> 1) & 0x01U;
    uint8_t chm = (h[3] >> 6) & 0x03U;  /* 3=mono, 0..2=stereo */

    if (ver == 1U || lay != 1U || bri == 0U || bri == 15U || sri == 3U) return false;

    static const uint16_t k_sr[3][3] = {
        { 44100U, 48000U, 32000U }, /* MPEG-1 */
        { 22050U, 24000U, 16000U }, /* MPEG-2 */
        { 11025U, 12000U,  8000U }  /* MPEG-2.5 */
    };
    static const uint16_t k_br_m1[15] = {
        0U, 32U, 40U, 48U, 56U, 64U, 80U, 96U, 112U, 128U, 160U, 192U, 224U, 256U, 320U
    };
    static const uint16_t k_br_m2[15] = {
        0U, 8U, 16U, 24U, 32U, 40U, 48U, 56U, 64U, 80U, 96U, 112U, 128U, 144U, 160U
    };

    bool is_m1 = (ver == 3U);
    uint8_t ver_row = is_m1 ? 0U : ((ver == 2U) ? 1U : 2U);
    uint32_t sr = k_sr[ver_row][sri];
    uint16_t kbps = is_m1 ? k_br_m1[bri] : k_br_m2[bri];
    uint16_t spf = is_m1 ? 1152U : 576U;
    uint32_t fbytes = ((is_m1 ? 144000UL : 72000UL) * (uint32_t)kbps) / sr + (uint32_t)pad;
    if (fbytes < 24U || fbytes > 2880U) return false;

    *out_sr = sr;
    *out_kbps = kbps;
    *out_ch = (chm == 3U) ? 1U : 2U;
    *out_samples = spf;
    *out_frame_bytes = fbytes;
    *out_mpeg1 = is_m1;
    return true;
}

bool r1_mp3_probe_audio(const uint8_t *buf,
                        size_t len,
                        uint32_t base_offset,
                        uint32_t file_size,
                        r1_mp3_info_t *out) {
    if (!buf || len < 4U || !out) return false;
    memset(out, 0, sizeof(*out));

    size_t scan_limit = (len > 4U) ? (len - 4U) : 0U;
    for (size_t i = 0U; i <= scan_limit; i++) {
        if (buf[i] != 0xFFU || (buf[i + 1U] & 0xE0U) != 0xE0U) continue;
        uint32_t sr = 0U, fbytes = 0U;
        uint16_t kbps = 0U, spf = 0U;
        uint8_t ch = 0U;
        bool is_m1 = false;
        if (!mp3_parse_hdr(buf + i, &sr, &kbps, &ch, &spf, &fbytes, &is_m1)) continue;

        /* Confirm a second valid compatible frame header when buffer holds it */
        if (i + fbytes + 4U <= len) {
            uint32_t sr2 = 0U, fbytes2 = 0U;
            uint16_t kbps2 = 0U, spf2 = 0U;
            uint8_t ch2 = 0U;
            bool is_m1_2 = false;
            if (!mp3_parse_hdr(buf + i + fbytes, &sr2, &kbps2, &ch2, &spf2, &fbytes2, &is_m1_2)) {
                continue;
            }
            if (sr2 != sr || is_m1_2 != is_m1) continue;
        }

        uint32_t audio_off = base_offset + (uint32_t)i;
        uint32_t total_pcm_frames = 0U;
        bool has_vbr = false;

        /* Inspect Frame 0 for Xing / Info or VBRI VBR header */
        size_t xing_off = is_m1 ? ((ch == 1U) ? 21U : 36U) : ((ch == 1U) ? 13U : 21U);
        if (i + xing_off + 12U <= len && i + xing_off + 12U <= i + fbytes) {
            const uint8_t *xp = buf + i + xing_off;
            if (memcmp(xp, "Xing", 4U) == 0 || memcmp(xp, "Info", 4U) == 0) {
                has_vbr = true;
                uint32_t xflags = rd_be32(xp + 4U);
                if ((xflags & 0x01U) != 0U) {
                    uint32_t nf = rd_be32(xp + 8U);
                    uint64_t tf = (uint64_t)nf * (uint64_t)spf;
                    total_pcm_frames = (tf > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)tf;
                }
                /* Skip the non-audio Xing/Info metadata frame on playback */
                if (audio_off + fbytes < file_size) {
                    audio_off += fbytes;
                }
            }
        }
        if (!has_vbr && i + 36U + 18U <= len && i + 36U + 18U <= i + fbytes) {
            const uint8_t *vp = buf + i + 36U;
            if (memcmp(vp, "VBRI", 4U) == 0) {
                has_vbr = true;
                uint32_t nf = rd_be32(vp + 14U);
                uint64_t tf = (uint64_t)nf * (uint64_t)spf;
                total_pcm_frames = (tf > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)tf;
                if (audio_off + fbytes < file_size) {
                    audio_off += fbytes;
                }
            }
        }

        if (total_pcm_frames == 0U && file_size > audio_off && kbps > 0U) {
            uint64_t audio_bytes = (uint64_t)(file_size - audio_off);
            uint64_t br_bps = (uint64_t)kbps * 1000ULL;
            uint64_t tf = (audio_bytes * 8ULL * (uint64_t)sr) / br_bps;
            total_pcm_frames = (tf > 0xFFFFFFFFULL) ? 0xFFFFFFFFUL : (uint32_t)tf;
        }

        out->valid = true;
        out->audio_offset = audio_off;
        out->sample_rate = sr;
        out->total_frames = total_pcm_frames;
        out->bitrate_kbps = kbps;
        out->channels = ch;
        out->has_xing_vbr = has_vbr;
        return true;
    }

    return false;
}

/* =========================== Decoder Wrapper =========================== */

void r1_mp3_dec_init(r1_mp3_dec_t *dec) {
    if (!dec) return;
    r1_mp3_impl_t *impl = (r1_mp3_impl_t *)dec;
    mp3dec_init(&impl->dec);
    mp3dec_init_sram_tables(&impl->scratch);
    impl->scratch.yield_fn = NULL;
    impl->scratch.yield_ctx = NULL;
}

void r1_mp3_dec_set_yield(r1_mp3_dec_t *dec, r1_mp3_yield_fn_t fn, void *ctx) {
    if (!dec) return;
    r1_mp3_impl_t *impl = (r1_mp3_impl_t *)dec;
    impl->scratch.yield_fn = fn;
    impl->scratch.yield_ctx = ctx;
}

bool r1_mp3_decode_frame(r1_mp3_dec_t *dec,
                         const uint8_t *src,
                         size_t src_len,
                         int16_t *pcm_out,
                         r1_mp3_frame_out_t *info_out) {
    if (!dec || !src || src_len == 0U || !pcm_out || !info_out) return false;
    r1_mp3_impl_t *impl = (r1_mp3_impl_t *)dec;
    mp3dec_frame_info_t mi;
    memset(&mi, 0, sizeof(mi));
    int samples = mp3dec_decode_frame_scratch(&impl->dec, src, (int)src_len,
                                              pcm_out, &mi, &impl->scratch);
    info_out->samples_per_ch = (samples > 0 && samples <= (int)R1_MP3_MAX_FRAME_SAMPLES)
                                   ? (uint16_t)samples
                                   : 0U;
    info_out->bytes_consumed = (mi.frame_bytes > 0) ? (uint16_t)mi.frame_bytes : 0U;
    info_out->sample_rate    = (mi.hz > 0) ? (uint32_t)mi.hz : 0U;
    info_out->channels       = (mi.channels == 1) ? 1U : 2U;
    return info_out->samples_per_ch > 0U;
}

/* =========================== 48 kHz Fast Q15 Resampler =========================== */

void r1_mp3_resamp_init(r1_mp3_resamp_t *rs, uint32_t src_rate, uint8_t channels) {
    if (!rs) return;
    memset(rs, 0, sizeof(*rs));
    if (src_rate == 0U) src_rate = 48000U;
    rs->src_rate = src_rate;
    rs->channels = (channels == 1U) ? 1U : 2U;
    rs->bypass_48k = (src_rate == 48000U);
    uint64_t step_q32 = ((uint64_t)src_rate << 32) / 48000ULL;
    rs->step_int = (uint32_t)(step_q32 >> 32);
    rs->step_frac = (uint32_t)(step_q32 & 0xFFFFFFFFULL);
    rs->phase_int = 0U;
    rs->phase_frac = 0U;
    rs->hist_primed = 0U;
}

__attribute__((noinline)) size_t r1_mp3_resamp_process_i16(r1_mp3_resamp_t *rs,
                                                           const int16_t *in_pcm,
                                                           uint16_t in_frames,
                                                           uint16_t *in_pos,
                                                           int16_t (*out_lr)[2],
                                                           size_t out_cap) {
    if (!rs || !in_pcm || !in_pos || !out_lr || out_cap == 0U) return 0U;
    uint16_t ip = *in_pos;
    size_t produced = 0U;

    /* Zero-cost 1:1 bypass when source MP3 is already 48 kHz */
    if (rs->bypass_48k) {
        size_t avail = (ip < in_frames) ? (size_t)(in_frames - ip) : 0U;
        size_t take = (avail < out_cap) ? avail : out_cap;
        if (rs->channels == 1U) {
            for (size_t i = 0U; i < take; i++) {
                int16_t v = in_pcm[ip + i];
                out_lr[i][0] = v;
                out_lr[i][1] = v;
            }
        } else if (take > 0U) {
            memcpy(out_lr, &in_pcm[(size_t)ip * 2U], take * 4U);
        }
        *in_pos = (uint16_t)(ip + take);
        return take;
    }

    /* Register-cached 2-tap Q15 linear resampler (zero float, zero libm) */
    const uint32_t s_int = rs->step_int;
    const uint32_t s_frac = rs->step_frac;
    const bool is_mono = (rs->channels == 1U);

    /* Prime the 2-tap window once at stream start */
    while (rs->hist_primed < 2U) {
        if (ip >= in_frames) {
            *in_pos = ip;
            return 0U;
        }
        int16_t sl, sr;
        if (is_mono) {
            sl = in_pcm[ip];
            sr = sl;
        } else {
            const int16_t *sp = &in_pcm[(size_t)ip * 2U];
            sl = sp[0];
            sr = sp[1];
        }
        ip++;
        if (rs->hist_primed == 0U) {
            rs->prev_l = sl; rs->prev_r = sr;
            rs->cur_l  = sl; rs->cur_r  = sr;
        } else {
            rs->cur_l = sl; rs->cur_r = sr;
        }
        rs->hist_primed++;
    }

    int16_t prev_l = rs->prev_l, prev_r = rs->prev_r;
    int16_t cur_l  = rs->cur_l,  cur_r  = rs->cur_r;
    uint32_t p_int = rs->phase_int;
    uint32_t p_frac = rs->phase_frac;

    /* Dedicated stereo upsampling fast path (44.1 / 32 / 24 / 22.05 kHz -> 48 kHz) */
    if (!is_mono && s_int == 0U) {
        if (p_int > 0U) {
            if (ip >= in_frames) goto done_resamp;
            uint32_t pair = 0U;
            memcpy(&pair, &in_pcm[(size_t)ip * 2U], 4U);
            ip++;
            prev_l = cur_l; prev_r = cur_r;
            cur_l  = (int16_t)(pair & 0xFFFFU);
            cur_r  = (int16_t)(pair >> 16);
            p_int  = 0U;
        }
        int32_t pl = prev_l, pr = prev_r;
        int32_t dl = (int32_t)cur_l - pl;
        int32_t dr = (int32_t)cur_r - pr;
        while (produced < out_cap) {
            int32_t t15 = (int32_t)(p_frac >> 17);
            int32_t yl = pl + ((dl * t15) >> 15);
            int32_t yr = pr + ((dr * t15) >> 15);
            uint32_t out_pk = (uint32_t)(uint16_t)yl | ((uint32_t)(uint16_t)yr << 16);
            memcpy(&out_lr[produced], &out_pk, 4U);
            produced++;

            uint32_t next_frac = p_frac + s_frac;
            if (next_frac < p_frac) {
                p_frac = next_frac;
                if (ip >= in_frames) {
                    p_int = 1U;
                    prev_l = (int16_t)pl; prev_r = (int16_t)pr;
                    goto done_resamp;
                }
                uint32_t pair = 0U;
                memcpy(&pair, &in_pcm[(size_t)ip * 2U], 4U);
                ip++;
                pl = cur_l; pr = cur_r;
                cur_l = (int16_t)(pair & 0xFFFFU);
                cur_r = (int16_t)(pair >> 16);
                dl = (int32_t)cur_l - pl;
                dr = (int32_t)cur_r - pr;
            } else {
                p_frac = next_frac;
            }
        }
        prev_l = (int16_t)pl; prev_r = (int16_t)pr;
        goto done_resamp;
    }

    while (produced < out_cap) {
        while (p_int > 0U) {
            if (ip >= in_frames) {
                goto done_resamp;
            }
            int16_t sl, sr;
            if (is_mono) {
                sl = in_pcm[ip];
                sr = sl;
            } else {
                const int16_t *sp = &in_pcm[(size_t)ip * 2U];
                sl = sp[0];
                sr = sp[1];
            }
            ip++;
            prev_l = cur_l; prev_r = cur_r;
            cur_l  = sl;    cur_r  = sr;
            p_int--;
        }

        int32_t t15 = (int32_t)(p_frac >> 17);
        out_lr[produced][0] = (int16_t)((int32_t)prev_l + ((((int32_t)cur_l - (int32_t)prev_l) * t15) >> 15));
        out_lr[produced][1] = (int16_t)((int32_t)prev_r + ((((int32_t)cur_r - (int32_t)prev_r) * t15) >> 15));
        produced++;

        uint32_t next_frac = p_frac + s_frac;
        uint32_t carry = (next_frac < p_frac) ? 1U : 0U;
        p_frac = next_frac;
        p_int = s_int + carry;
    }

done_resamp:
    rs->prev_l = prev_l; rs->prev_r = prev_r;
    rs->cur_l  = cur_l;  rs->cur_r  = cur_r;
    rs->phase_int = p_int;
    rs->phase_frac = p_frac;
    *in_pos = ip;
    return produced;
}

__attribute__((noinline)) size_t r1_mp3_resamp_process(r1_mp3_resamp_t *rs,
                                                       const int16_t *in_pcm,
                                                       uint16_t in_frames,
                                                       uint16_t *in_pos,
                                                       float *out_l,
                                                       float *out_r,
                                                       size_t out_cap) {
    if (!rs || !in_pcm || !in_pos || !out_l || !out_r || out_cap == 0U) return 0U;
    const float inv = 1.0f / 32768.0f;
    int16_t tmp[64][2];
    size_t total = 0U;
    while (total < out_cap) {
        size_t chunk = out_cap - total;
        if (chunk > 64U) chunk = 64U;
        size_t got = r1_mp3_resamp_process_i16(rs, in_pcm, in_frames, in_pos, tmp, chunk);
        for (size_t i = 0U; i < got; i++) {
            out_l[total + i] = (float)tmp[i][0] * inv;
            out_r[total + i] = (float)tmp[i][1] * inv;
        }
        total += got;
        if (got < chunk) break;
    }
    return total;
}
