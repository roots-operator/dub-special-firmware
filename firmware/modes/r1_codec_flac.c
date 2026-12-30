/*
 * (   (  ( dub+special )  )   ) — R1 Clean-Room Subset Integer FLAC Decoder
 *
 * SPDX-License-Identifier: MIT
 */

#include "r1_codec_flac.h"
#include <string.h>

/* CRC-8 (poly 0x07) in Flash .rodata */
static const uint8_t k_flac_crc8_tab[256] = {
    0x00U,0x07U,0x0EU,0x09U,0x1CU,0x1BU,0x12U,0x15U,0x38U,0x3FU,0x36U,0x31U,0x24U,0x23U,0x2AU,0x2DU,
    0x70U,0x77U,0x7EU,0x79U,0x6CU,0x6BU,0x62U,0x65U,0x48U,0x4FU,0x46U,0x41U,0x54U,0x53U,0x5AU,0x5DU,
    0xE0U,0xE7U,0xEEU,0xE9U,0xFCU,0xFBU,0xF2U,0xF5U,0xD8U,0xDFU,0xD6U,0xD1U,0xC4U,0xC3U,0xCAU,0xCDU,
    0x90U,0x97U,0x9EU,0x99U,0x8CU,0x8BU,0x82U,0x85U,0xA8U,0xAFU,0xA6U,0xA1U,0xB4U,0xB3U,0xBAU,0xBDU,
    0xC7U,0xC0U,0xC9U,0xCEU,0xDBU,0xDCU,0xD5U,0xD2U,0xFFU,0xF8U,0xF1U,0xF6U,0xE3U,0xE4U,0xEDU,0xEAU,
    0xB7U,0xB0U,0xB9U,0xBEU,0xABU,0xACU,0xA5U,0xA2U,0x8FU,0x88U,0x81U,0x86U,0x93U,0x94U,0x9DU,0x9AU,
    0x27U,0x20U,0x29U,0x2EU,0x3BU,0x3CU,0x35U,0x32U,0x1FU,0x18U,0x11U,0x16U,0x03U,0x04U,0x0DU,0x0AU,
    0x57U,0x50U,0x59U,0x5EU,0x4BU,0x4CU,0x45U,0x42U,0x6FU,0x68U,0x61U,0x66U,0x73U,0x74U,0x7DU,0x7AU,
    0x89U,0x8EU,0x87U,0x80U,0x95U,0x92U,0x9BU,0x9CU,0xB1U,0xB6U,0xBFU,0xB8U,0xADU,0xAAU,0xA3U,0xA4U,
    0xF9U,0xFEU,0xF7U,0xF0U,0xE5U,0xE2U,0xEBU,0xECU,0xC1U,0xC6U,0xCFU,0xC8U,0xDDU,0xDAU,0xD3U,0xD4U,
    0x69U,0x6EU,0x67U,0x60U,0x75U,0x72U,0x7BU,0x7CU,0x51U,0x56U,0x5FU,0x58U,0x4DU,0x4AU,0x43U,0x44U,
    0x19U,0x1EU,0x17U,0x10U,0x05U,0x02U,0x0BU,0x0CU,0x21U,0x26U,0x2FU,0x28U,0x3DU,0x3AU,0x33U,0x34U,
    0x4EU,0x49U,0x40U,0x47U,0x52U,0x55U,0x5CU,0x5BU,0x76U,0x71U,0x78U,0x7FU,0x6AU,0x6DU,0x64U,0x63U,
    0x3EU,0x39U,0x30U,0x37U,0x22U,0x25U,0x2CU,0x2BU,0x06U,0x01U,0x08U,0x0FU,0x1AU,0x1DU,0x14U,0x13U,
    0xAEU,0xA9U,0xA0U,0xA7U,0xB2U,0xB5U,0xBCU,0xBBU,0x96U,0x91U,0x98U,0x9FU,0x8AU,0x8DU,0x84U,0x83U,
    0xDEU,0xD9U,0xD0U,0xD7U,0xC2U,0xC5U,0xCCU,0xCBU,0xE6U,0xE1U,0xE8U,0xEFU,0xFAU,0xFDU,0xF4U,0xF3U
};

/* CRC-16 (poly 0x8005) in Flash .rodata */
static const uint16_t k_flac_crc16_tab[256] = {
    0x0000U,0x8005U,0x800FU,0x000AU,0x801BU,0x001EU,0x0014U,0x8011U,0x8033U,0x0036U,0x003CU,0x8039U,0x0028U,0x802DU,0x8027U,0x0022U,
    0x8063U,0x0066U,0x006CU,0x8069U,0x0078U,0x807DU,0x8077U,0x0072U,0x0050U,0x8055U,0x805FU,0x005AU,0x804BU,0x004EU,0x0044U,0x8041U,
    0x80C3U,0x00C6U,0x00CCU,0x80C9U,0x00D8U,0x80DDU,0x80D7U,0x00D2U,0x00F0U,0x80F5U,0x80FFU,0x00FAU,0x80EBU,0x00EEU,0x00E4U,0x80E1U,
    0x00A0U,0x80A5U,0x80AFU,0x00AAU,0x80BBU,0x00BEU,0x00B4U,0x80B1U,0x8093U,0x0096U,0x009CU,0x8099U,0x0088U,0x808DU,0x8087U,0x0082U,
    0x8183U,0x0186U,0x018CU,0x8189U,0x0198U,0x819DU,0x8197U,0x0192U,0x01B0U,0x81B5U,0x81BFU,0x01BAU,0x81ABU,0x01AEU,0x01A4U,0x81A1U,
    0x01E0U,0x81E5U,0x81EFU,0x01EAU,0x81FBU,0x01FEU,0x01F4U,0x81F1U,0x81D3U,0x01D6U,0x01DCU,0x81D9U,0x01C8U,0x81CDU,0x81C7U,0x01C2U,
    0x0140U,0x8145U,0x814FU,0x014AU,0x815BU,0x015EU,0x0154U,0x8151U,0x8173U,0x0176U,0x017CU,0x8179U,0x0168U,0x816DU,0x8167U,0x0162U,
    0x8123U,0x0126U,0x012CU,0x8129U,0x0138U,0x813DU,0x8137U,0x0132U,0x0110U,0x8115U,0x811FU,0x011AU,0x810BU,0x010EU,0x0104U,0x8101U,
    0x8303U,0x0306U,0x030CU,0x8309U,0x0318U,0x831DU,0x8317U,0x0312U,0x0330U,0x8335U,0x833FU,0x033AU,0x832BU,0x032EU,0x0324U,0x8321U,
    0x0360U,0x8365U,0x836FU,0x036AU,0x837BU,0x037EU,0x0374U,0x8371U,0x8353U,0x0356U,0x035CU,0x8359U,0x0348U,0x834DU,0x8347U,0x0342U,
    0x03C0U,0x83C5U,0x83CFU,0x03CAU,0x83DBU,0x03DEU,0x03D4U,0x83D1U,0x83F3U,0x03F6U,0x03FCU,0x83F9U,0x03E8U,0x83EDU,0x83E7U,0x03E2U,
    0x83A3U,0x03A6U,0x03ACU,0x83A9U,0x03B8U,0x83BDU,0x83B7U,0x03B2U,0x0390U,0x8395U,0x839FU,0x039AU,0x838BU,0x038EU,0x0384U,0x8381U,
    0x0280U,0x8285U,0x828FU,0x028AU,0x829BU,0x029EU,0x0294U,0x8291U,0x82B3U,0x02B6U,0x02BCU,0x82B9U,0x02A8U,0x82ADU,0x82A7U,0x02A2U,
    0x82E3U,0x02E6U,0x02ECU,0x82E9U,0x02F8U,0x82FDU,0x82F7U,0x02F2U,0x02D0U,0x82D5U,0x82DFU,0x02DAU,0x82CBU,0x02CEU,0x02C4U,0x82C1U,
    0x8243U,0x0246U,0x024CU,0x8249U,0x0258U,0x825DU,0x8257U,0x0252U,0x0270U,0x8275U,0x827FU,0x027AU,0x826BU,0x026EU,0x0264U,0x8261U,
    0x0220U,0x8225U,0x822FU,0x022AU,0x823BU,0x023EU,0x0234U,0x8231U,0x8213U,0x0216U,0x021CU,0x8219U,0x0208U,0x820DU,0x8207U,0x0202U
};

uint8_t r1_flac_crc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0U;
    for (size_t i = 0U; i < len; i++) {
        crc = k_flac_crc8_tab[crc ^ data[i]];
    }
    return crc;
}

uint16_t r1_flac_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0U;
    for (size_t i = 0U; i < len; i++) {
        crc = (uint16_t)((crc << 8) ^ k_flac_crc16_tab[((crc >> 8) ^ data[i]) & 0xFFU]);
    }
    return crc;
}

static inline bool br_refill(r1_flac_br_t *br) {
    while (br->bit_cnt <= 24U && br->byte_pos < br->len) {
        br->bit_acc = (br->bit_acc << 8) | br->buf[br->byte_pos++];
        br->bit_cnt = (uint8_t)(br->bit_cnt + 8U);
    }
    return br->bit_cnt > 0U;
}

static bool br_read_u(r1_flac_br_t *br, uint8_t bits, uint32_t *out) {
    if (bits == 0U) {
        *out = 0U;
        return true;
    }
    if (bits > 24U) {
        uint32_t hi = 0U, lo = 0U;
        uint8_t hbits = (uint8_t)(bits - 16U);
        if (!br_read_u(br, hbits, &hi) || !br_read_u(br, 16U, &lo)) {
            return false;
        }
        *out = (hi << 16) | lo;
        return true;
    }
    br_refill(br);
    if (br->bit_cnt < bits) {
        return false;
    }
    uint8_t shift = (uint8_t)(br->bit_cnt - bits);
    uint32_t mask = (bits == 32U) ? 0xFFFFFFFFUL : ((1UL << bits) - 1UL);
    *out = (br->bit_acc >> shift) & mask;
    br->bit_cnt = shift;
    if (shift == 0U) {
        br->bit_acc = 0U;
    } else {
        br->bit_acc &= (1UL << shift) - 1UL;
    }
    return true;
}

static bool br_read_s(r1_flac_br_t *br, uint8_t bits, int32_t *out) {
    uint32_t u = 0U;
    if (bits == 0U || bits > 32U || !br_read_u(br, bits, &u)) {
        return false;
    }
    if (bits == 32U) {
        *out = (int32_t)u;
        return true;
    }
    uint32_t sign = 1UL << (bits - 1U);
    *out = (int32_t)(u ^ sign) - (int32_t)sign;
    return true;
}

static bool br_read_unary(r1_flac_br_t *br, uint32_t *out) {
    uint32_t q = 0U;
    for (;;) {
        br_refill(br);
        if (br->bit_cnt == 0U) {
            return false;
        }
        uint32_t val = br->bit_acc << (32U - br->bit_cnt);
        if (val != 0U) {
            uint32_t lz = (uint32_t)__builtin_clz(val);
            if (lz < br->bit_cnt) {
                q += lz;
                uint8_t consume = (uint8_t)(lz + 1U);
                br->bit_cnt = (uint8_t)(br->bit_cnt - consume);
                if (br->bit_cnt == 0U) {
                    br->bit_acc = 0U;
                } else {
                    br->bit_acc &= (1UL << br->bit_cnt) - 1UL;
                }
                *out = q;
                return true;
            }
        }
        q += br->bit_cnt;
        br->bit_acc = 0U;
        br->bit_cnt = 0U;
        if (q > 65536U) {
            return false;
        }
    }
}

static void br_align_byte(r1_flac_br_t *br) {
    uint8_t rem = (uint8_t)(br->bit_cnt & 7U);
    if (rem > 0U) {
        br->bit_cnt = (uint8_t)(br->bit_cnt - rem);
        if (br->bit_cnt == 0U) {
            br->bit_acc = 0U;
        } else {
            br->bit_acc &= (1UL << br->bit_cnt) - 1UL;
        }
    }
}

bool r1_flac_parse_streaminfo(const uint8_t *buf, size_t len, r1_flac_streaminfo_t *out) {
    if (!buf || !out || len < 42U) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    if (memcmp(buf, "fLaC", 4) != 0) {
        return false;
    }
    size_t pos = 4U;
    bool got_si = false;
    while (pos + 4U <= len) {
        uint8_t hdr = buf[pos];
        bool is_last = (hdr & 0x80U) != 0U;
        uint8_t btype = hdr & 0x7FU;
        uint32_t blen = ((uint32_t)buf[pos + 1U] << 16) |
                        ((uint32_t)buf[pos + 2U] << 8)  |
                        ((uint32_t)buf[pos + 3U]);
        pos += 4U;
        if (blen > len - pos) {
            return false;
        }
        if (btype == 0U) {
            if (blen < 34U) {
                return false;
            }
            out->min_blocksize = (uint16_t)(((uint16_t)buf[pos] << 8) | buf[pos + 1U]);
            out->max_blocksize = (uint16_t)(((uint16_t)buf[pos + 2U] << 8) | buf[pos + 3U]);
            uint32_t sr = ((uint32_t)buf[pos + 10U] << 12) |
                          ((uint32_t)buf[pos + 11U] << 4)  |
                          ((uint32_t)(buf[pos + 12U] >> 4));
            uint8_t ch = (uint8_t)(((buf[pos + 12U] >> 1) & 0x07U) + 1U);
            uint8_t bps = (uint8_t)((((buf[pos + 12U] & 1U) << 4) | (buf[pos + 13U] >> 4)) + 1U);
            uint32_t tot_lo = ((uint32_t)buf[pos + 14U] << 24) |
                              ((uint32_t)buf[pos + 15U] << 16) |
                              ((uint32_t)buf[pos + 16U] << 8)  |
                              ((uint32_t)buf[pos + 17U]);
            if (sr < 8000U || sr > 96000U || ch == 0U || ch > 2U || (bps != 16U && bps != 24U)) {
                return false;
            }
            out->sample_rate = sr;
            out->channels = ch;
            out->bits_per_sample = bps;
            out->total_samples = tot_lo;
            got_si = true;
        }
        pos += blen;
        if (is_last) {
            if (!got_si) {
                return false;
            }
            out->audio_offset = (uint32_t)pos;
            out->valid = true;
            return true;
        }
    }
    return false;
}

void r1_flac_dec_init(r1_flac_dec_t *d,
                      const r1_flac_streaminfo_t *si,
                      uint16_t max_blocksize,
                      uint8_t max_lpc_order,
                      int32_t *ch0_buf,
                      int32_t *ch1_buf) {
    if (!d) return;
    memset(d, 0, sizeof(*d));
    if (si) {
        d->channels = si->channels;
        d->bits_per_sample = si->bits_per_sample;
        d->sample_rate = si->sample_rate;
    }
    d->max_blocksize = max_blocksize;
    d->max_lpc_order = (max_lpc_order > R1_FLAC_MAX_LPC_ORDER) ? R1_FLAC_MAX_LPC_ORDER : max_lpc_order;
    d->out_ch[0] = ch0_buf;
    d->out_ch[1] = ch1_buf;
    d->phase = R1_FLAC_ST_FRAME_HDR;
}

void r1_flac_dec_reset(r1_flac_dec_t *d) {
    if (!d) return;
    d->phase = R1_FLAC_ST_FRAME_HDR;
    d->blocksize = 0U;
    d->cur_ch = 0U;
    d->frame_ready = false;
    d->frame_frames = 0U;
    d->decoded_frames = 0U;
    memset(&d->br, 0, sizeof(d->br));
}

void r1_flac_dec_set_input(r1_flac_dec_t *d, const uint8_t *buf, size_t len) {
    if (!d) return;
    d->br.buf = buf;
    d->br.len = len;
    d->br.byte_pos = 0U;
    d->br.bit_acc = 0U;
    d->br.bit_cnt = 0U;
}

size_t r1_flac_dec_bytes_consumed(const r1_flac_dec_t *d) {
    if (!d) return 0U;
    return d->br.byte_pos - (size_t)(d->br.bit_cnt >> 3);
}

static bool flac_skip_utf8(r1_flac_br_t *br) {
    uint32_t b0 = 0U;
    if (!br_read_u(br, 8U, &b0)) return false;
    uint32_t extra = 0U;
    if ((b0 & 0x80U) == 0U) extra = 0U;
    else if ((b0 & 0xE0U) == 0xC0U) extra = 1U;
    else if ((b0 & 0xF0U) == 0xE0U) extra = 2U;
    else if ((b0 & 0xF8U) == 0xF0U) extra = 3U;
    else if ((b0 & 0xFCU) == 0xF8U) extra = 4U;
    else if ((b0 & 0xFEU) == 0xFCU) extra = 5U;
    else if (b0 == 0xFEU) extra = 6U;
    else return false;
    for (uint32_t i = 0U; i < extra; i++) {
        uint32_t bx = 0U;
        if (!br_read_u(br, 8U, &bx) || (bx & 0xC0U) != 0x80U) return false;
    }
    return true;
}

static __attribute__((noinline)) r1_flac_status_t flac_parse_frame_hdr(r1_flac_dec_t *d) {
    r1_flac_br_t *br = &d->br;
    br_align_byte(br);
    size_t start_pos = br->byte_pos - (size_t)(br->bit_cnt >> 3);
    if (br->len - start_pos < 6U) {
        return R1_FLAC_NEED_MORE_DATA;
    }
    uint32_t sync = 0U;
    if (!br_read_u(br, 16U, &sync) || (sync & 0xFFFEU) != 0xFFF8U) {
        return R1_FLAC_ERROR;
    }
    uint32_t b2 = 0U, b3 = 0U;
    if (!br_read_u(br, 8U, &b2) || !br_read_u(br, 8U, &b3)) {
        return R1_FLAC_NEED_MORE_DATA;
    }
    uint8_t bs_code = (uint8_t)(b2 >> 4);
    uint8_t sr_code = (uint8_t)(b2 & 0x0FU);
    uint8_t ch_code = (uint8_t)(b3 >> 4);
    uint8_t ss_code = (uint8_t)((b3 >> 1) & 0x07U);

    if ((b3 & 1U) != 0U || bs_code == 0U || ch_code >= 11U) {
        return R1_FLAC_ERROR;
    }
    if (!flac_skip_utf8(br)) {
        return R1_FLAC_ERROR;
    }

    uint16_t bs = 0U;
    if (bs_code == 1U) bs = 192U;
    else if (bs_code >= 2U && bs_code <= 5U) bs = (uint16_t)(576U << (bs_code - 2U));
    else if (bs_code == 6U) { uint32_t v = 0U; if (!br_read_u(br, 8U, &v)) return R1_FLAC_ERROR; bs = (uint16_t)(v + 1U); }
    else if (bs_code == 7U) { uint32_t v = 0U; if (!br_read_u(br, 16U, &v)) return R1_FLAC_ERROR; bs = (uint16_t)(v + 1U); }
    else bs = (uint16_t)(256U << (bs_code - 8U));

    if (bs == 0U || bs > d->max_blocksize) {
        return R1_FLAC_ERROR;
    }

    if (sr_code == 12U) { uint32_t v = 0U; if (!br_read_u(br, 8U, &v)) return R1_FLAC_ERROR; }
    else if (sr_code == 13U || sr_code == 14U) { uint32_t v = 0U; if (!br_read_u(br, 16U, &v)) return R1_FLAC_ERROR; }
    else if (sr_code == 15U) return R1_FLAC_ERROR;

    if (ss_code == 4U) d->bits_per_sample = 16U;
    else if (ss_code == 6U) d->bits_per_sample = 24U;
    else if (ss_code != 0U) return R1_FLAC_ERROR;

    uint8_t crc_rx = 0U;
    uint32_t c_u = 0U;
    if (!br_read_u(br, 8U, &c_u)) return R1_FLAC_ERROR;
    crc_rx = (uint8_t)c_u;

    size_t end_pos = br->byte_pos - (size_t)(br->bit_cnt >> 3);
    if (end_pos > start_pos + 1U) {
        uint8_t calc = r1_flac_crc8(br->buf + start_pos, end_pos - start_pos - 1U);
        if (calc != crc_rx) {
            return R1_FLAC_ERROR;
        }
    }

    uint8_t nch = (ch_code <= 7U) ? (uint8_t)(ch_code + 1U) : 2U;
    if (nch > R1_FLAC_MAX_CH) {
        return R1_FLAC_ERROR;
    }
    d->channels = nch;
    d->ch_assign = ch_code;
    d->blocksize = bs;
    d->cur_ch = 0U;
    d->frame_ready = false;
    d->phase = R1_FLAC_ST_SUBFRAME_HDR;
    return R1_FLAC_OK;
}

static __attribute__((noinline)) r1_flac_status_t flac_parse_subframe_hdr(r1_flac_dec_t *d) {
    r1_flac_br_t *br = &d->br;
    uint8_t bps = d->bits_per_sample;
    if ((d->ch_assign == 8U && d->cur_ch == 1U) ||
        (d->ch_assign == 9U && d->cur_ch == 0U) ||
        (d->ch_assign == 10U && d->cur_ch == 1U)) {
        bps = (uint8_t)(bps + 1U);
    }

    uint32_t pad = 0U, type = 0U, wasted_flag = 0U;
    if (!br_read_u(br, 1U, &pad) || pad != 0U) return R1_FLAC_ERROR;
    if (!br_read_u(br, 6U, &type)) return R1_FLAC_ERROR;
    if (!br_read_u(br, 1U, &wasted_flag)) return R1_FLAC_ERROR;

    uint8_t wasted = 0U;
    if (wasted_flag) {
        uint32_t w = 0U;
        if (!br_read_unary(br, &w) || w + 1U >= bps) return R1_FLAC_ERROR;
        wasted = (uint8_t)(w + 1U);
        bps = (uint8_t)(bps - wasted);
    }
    d->cur_bps = bps;
    d->sf_wasted_bits = wasted;

    if (type == 0U) {
        int32_t val = 0;
        if (!br_read_s(br, bps, &val)) return R1_FLAC_ERROR;
        int32_t *out = d->out_ch[d->cur_ch];
        for (uint16_t i = 0U; i < d->blocksize; i++) {
            out[i] = val;
        }
        d->sf_type = 0U;
        d->sf_order = 0U;
        d->phase = R1_FLAC_ST_SUBFRAME_RESTORE;
        return R1_FLAC_OK;
    }
    if (type == 1U) {
        d->sf_type = 1U;
        d->sf_order = 0U;
        d->res_sample_idx = 0U;
        d->phase = R1_FLAC_ST_SUBFRAME_VERBATIM;
        return R1_FLAC_OK;
    }
    if (type >= 8U && type <= 12U) {
        d->sf_type = 2U;
        d->sf_order = (uint8_t)(type - 8U);
        d->phase = R1_FLAC_ST_SUBFRAME_WARMUP;
        return R1_FLAC_OK;
    }
    if (type >= 32U && type <= 63U) {
        uint8_t ord = (uint8_t)((type - 32U) + 1U);
        if (ord > d->max_lpc_order) return R1_FLAC_ERROR;
        d->sf_type = 3U;
        d->sf_order = ord;
        d->phase = R1_FLAC_ST_SUBFRAME_WARMUP;
        return R1_FLAC_OK;
    }
    return R1_FLAC_ERROR;
}

static __attribute__((noinline)) r1_flac_status_t flac_decode_warmup(r1_flac_dec_t *d) {
    r1_flac_br_t *br = &d->br;
    int32_t *out = d->out_ch[d->cur_ch];
    for (uint8_t i = 0U; i < d->sf_order; i++) {
        if (!br_read_s(br, d->cur_bps, &out[i])) return R1_FLAC_ERROR;
    }
    if (d->sf_type == 3U) {
        uint32_t prec = 0U;
        int32_t sh = 0;
        if (!br_read_u(br, 4U, &prec) || prec == 15U) return R1_FLAC_ERROR;
        if (!br_read_s(br, 5U, &sh)) return R1_FLAC_ERROR;
        d->lpc_precision = (uint8_t)(prec + 1U);
        d->lpc_shift = (int8_t)sh;
        for (uint8_t i = 0U; i < d->sf_order; i++) {
            if (!br_read_s(br, d->lpc_precision, &d->lpc_qlp_coeffs[i])) return R1_FLAC_ERROR;
        }
    }
    /* Read residual coding header */
    uint32_t method = 0U, porder = 0U;
    if (!br_read_u(br, 2U, &method) || method > 1U) return R1_FLAC_ERROR;
    if (!br_read_u(br, 4U, &porder)) return R1_FLAC_ERROR;
    uint32_t nparts = 1UL << porder;
    if ((d->blocksize & (nparts - 1U)) != 0U) return R1_FLAC_ERROR;
    if ((d->blocksize >> porder) < d->sf_order) return R1_FLAC_ERROR;

    d->res_method = (uint8_t)method;
    d->res_part_order = (uint8_t)porder;
    d->res_part_idx = 0U;
    d->res_part_rem = 0U;
    d->res_sample_idx = d->sf_order;
    d->phase = R1_FLAC_ST_SUBFRAME_RESIDUAL;
    return R1_FLAC_OK;
}

static __attribute__((noinline)) r1_flac_status_t flac_decode_residuals_slice(r1_flac_dec_t *d,
                                                                              uint16_t max_step) {
    /* Register-cached bitreader across the entire residual slice: avoids per-sample
     * function calls and memory load/store traffic on Cortex-M4F. */
    const uint8_t *const buf = d->br.buf;
    const size_t len = d->br.len;
    size_t byte_pos = d->br.byte_pos;
    uint32_t bit_acc = d->br.bit_acc;
    uint8_t bit_cnt = d->br.bit_cnt;

    int32_t *out = d->out_ch[d->cur_ch];
    const uint32_t nparts = 1UL << d->res_part_order;
    const uint16_t part_size = (uint16_t)(d->blocksize >> d->res_part_order);
    const uint8_t param_bits = (d->res_method == 0U) ? 4U : 5U;
    const uint8_t esc_val = (d->res_method == 0U) ? 15U : 31U;

    uint16_t sidx = d->res_sample_idx;
    const uint16_t bs = d->blocksize;
    uint16_t pidx = d->res_part_idx;
    uint16_t prem = d->res_part_rem;
    uint8_t rparam = d->res_param;
    bool runenc = d->res_unencoded;

    uint16_t done = 0U;
    r1_flac_status_t status = R1_FLAC_OK;

    while (sidx < bs && done < max_step) {
        if (prem == 0U) {
            if (pidx >= nparts) { status = R1_FLAC_ERROR; goto save_exit; }
            while (bit_cnt <= 24U && byte_pos < len) {
                bit_acc = (bit_acc << 8) | buf[byte_pos++];
                bit_cnt = (uint8_t)(bit_cnt + 8U);
            }
            if (bit_cnt < param_bits) { status = R1_FLAC_ERROR; goto save_exit; }
            uint8_t psh = (uint8_t)(bit_cnt - param_bits);
            uint32_t pval = (bit_acc >> psh) & ((1UL << param_bits) - 1UL);
            bit_cnt = psh;
            bit_acc = (psh == 0U) ? 0U : (bit_acc & ((1UL << psh) - 1UL));
            if (pval == esc_val) {
                while (bit_cnt <= 24U && byte_pos < len) {
                    bit_acc = (bit_acc << 8) | buf[byte_pos++];
                    bit_cnt = (uint8_t)(bit_cnt + 8U);
                }
                if (bit_cnt < 5U) { status = R1_FLAC_ERROR; goto save_exit; }
                uint8_t bsh = (uint8_t)(bit_cnt - 5U);
                rparam = (uint8_t)((bit_acc >> bsh) & 0x1FU);
                bit_cnt = bsh;
                bit_acc = (bsh == 0U) ? 0U : (bit_acc & ((1UL << bsh) - 1UL));
                runenc = true;
            } else {
                runenc = false;
                rparam = (uint8_t)pval;
            }
            prem = (pidx == 0U) ? (uint16_t)(part_size - d->sf_order) : part_size;
            pidx++;
        }

        if (runenc) {
            /* Save back for rare unencoded escape path */
            d->br.byte_pos = byte_pos;
            d->br.bit_acc = bit_acc;
            d->br.bit_cnt = bit_cnt;
            int32_t r = 0;
            if (rparam > 0U && !br_read_s(&d->br, rparam, &r)) {
                status = R1_FLAC_ERROR;
                goto save_state_only;
            }
            byte_pos = d->br.byte_pos;
            bit_acc = d->br.bit_acc;
            bit_cnt = d->br.bit_cnt;
            out[sidx++] = r;
            prem--;
            done++;
            continue;
        }

        /* Fast inner loop for Rice-coded samples within current partition */
        uint16_t batch = prem;
        if (batch > (uint16_t)(bs - sidx)) batch = (uint16_t)(bs - sidx);
        if (batch > (uint16_t)(max_step - done)) batch = (uint16_t)(max_step - done);
        const uint32_t rmask = (rparam == 0U) ? 0U : ((1UL << rparam) - 1UL);

        for (uint16_t i = 0U; i < batch; i++) {
            uint32_t q = 0U;
            for (;;) {
                while (bit_cnt <= 24U && byte_pos < len) {
                    bit_acc = (bit_acc << 8) | buf[byte_pos++];
                    bit_cnt = (uint8_t)(bit_cnt + 8U);
                }
                if (bit_cnt == 0U) { status = R1_FLAC_ERROR; goto save_exit; }
                uint32_t val = bit_acc << (32U - bit_cnt);
                if (val != 0U) {
                    uint32_t lz = (uint32_t)__builtin_clz(val);
                    if (lz < bit_cnt) {
                        q += lz;
                        uint8_t ncnt = (uint8_t)(bit_cnt - (lz + 1U));
                        bit_cnt = ncnt;
                        bit_acc = (ncnt == 0U) ? 0U : (bit_acc & ((1UL << ncnt) - 1UL));
                        break;
                    }
                }
                q += bit_cnt;
                bit_acc = 0U;
                bit_cnt = 0U;
            }

            uint32_t lo = 0U;
            if (rparam > 0U) {
                while (bit_cnt <= 24U && byte_pos < len) {
                    bit_acc = (bit_acc << 8) | buf[byte_pos++];
                    bit_cnt = (uint8_t)(bit_cnt + 8U);
                }
                if (bit_cnt < rparam) { status = R1_FLAC_ERROR; goto save_exit; }
                uint8_t lsh = (uint8_t)(bit_cnt - rparam);
                lo = (bit_acc >> lsh) & rmask;
                bit_cnt = lsh;
                bit_acc = (lsh == 0U) ? 0U : (bit_acc & ((1UL << lsh) - 1UL));
            }
            uint32_t folded = (q << rparam) | lo;
            out[sidx++] = (int32_t)(folded >> 1) ^ -(int32_t)(folded & 1U);
        }
        prem = (uint16_t)(prem - batch);
        done = (uint16_t)(done + batch);
    }

    if (sidx < bs) {
        status = R1_FLAC_YIELD;
    } else {
        d->phase = R1_FLAC_ST_SUBFRAME_RESTORE;
        status = R1_FLAC_OK;
    }

save_exit:
    d->br.byte_pos = byte_pos;
    d->br.bit_acc = bit_acc;
    d->br.bit_cnt = bit_cnt;
save_state_only:
    d->res_sample_idx = sidx;
    d->res_part_idx = pidx;
    d->res_part_rem = prem;
    d->res_param = rparam;
    d->res_unencoded = runenc;
    return status;
}

static __attribute__((noinline)) void flac_restore_fixed(int32_t *out, uint16_t bs, uint8_t ord) {
    switch (ord) {
        case 0U:
            break;
        case 1U:
            for (uint16_t i = 1U; i < bs; i++) out[i] += out[i - 1U];
            break;
        case 2U:
            for (uint16_t i = 2U; i < bs; i++) out[i] += 2 * out[i - 1U] - out[i - 2U];
            break;
        case 3U:
            for (uint16_t i = 3U; i < bs; i++) out[i] += 3 * out[i - 1U] - 3 * out[i - 2U] + out[i - 3U];
            break;
        case 4U:
            for (uint16_t i = 4U; i < bs; i++) {
                out[i] += 4 * out[i - 1U] - 6 * out[i - 2U] + 4 * out[i - 3U] - out[i - 4U];
            }
            break;
        default:
            break;
    }
}

static __attribute__((noinline)) void flac_restore_lpc(int32_t *out,
                                                       uint16_t bs,
                                                       uint8_t ord,
                                                       const int32_t *coeffs,
                                                       int8_t shift) {
    for (uint16_t i = ord; i < bs; i++) {
        int64_t sum = 0;
        for (uint8_t j = 0U; j < ord; j++) {
            sum += (int64_t)coeffs[j] * (int64_t)out[i - 1U - j];
        }
        int32_t pred;
        if (shift >= 0) {
            pred = (int32_t)(sum >> shift);
        } else {
            pred = (int32_t)(sum << (-shift));
        }
        out[i] += pred;
    }
}

static __attribute__((noinline)) r1_flac_status_t flac_finish_frame(r1_flac_dec_t *d) {
    br_align_byte(&d->br);
    uint32_t crc_rx = 0U;
    if (!br_read_u(&d->br, 16U, &crc_rx)) {
        return R1_FLAC_ERROR;
    }

    if (d->channels == 2U) {
        int32_t *c0 = d->out_ch[0];
        int32_t *c1 = d->out_ch[1];
        const uint16_t bs = d->blocksize;
        if (d->ch_assign == 8U) { /* LEFT_SIDE */
            for (uint16_t i = 0U; i < bs; i++) c1[i] = c0[i] - c1[i];
        } else if (d->ch_assign == 9U) { /* RIGHT_SIDE */
            for (uint16_t i = 0U; i < bs; i++) c0[i] = c0[i] + c1[i];
        } else if (d->ch_assign == 10U) { /* MID_SIDE */
            for (uint16_t i = 0U; i < bs; i++) {
                int32_t mid = c0[i];
                int32_t side = c1[i];
                int32_t mid2 = (int32_t)((uint32_t)mid << 1) | (side & 1);
                c0[i] = (mid2 + side) >> 1;
                c1[i] = (mid2 - side) >> 1;
            }
        }
    }

    d->frame_frames = d->blocksize;
    d->frame_ready = true;
    d->decoded_frames += d->blocksize;
    d->phase = R1_FLAC_ST_FRAME_HDR;
    return R1_FLAC_OK;
}

r1_flac_status_t r1_flac_decode_step(r1_flac_dec_t *d, uint16_t max_samples_step) {
    if (!d || !d->out_ch[0] || (d->channels == 2U && !d->out_ch[1])) {
        return R1_FLAC_ERROR;
    }
    if (max_samples_step == 0U) max_samples_step = 256U;

    if (d->phase == R1_FLAC_ST_FRAME_HDR) {
        r1_flac_status_t st = flac_parse_frame_hdr(d);
        if (st != R1_FLAC_OK) return st;
    }
    if (d->phase == R1_FLAC_ST_SUBFRAME_HDR) {
        r1_flac_status_t st = flac_parse_subframe_hdr(d);
        if (st != R1_FLAC_OK) return st;
    }
    if (d->phase == R1_FLAC_ST_SUBFRAME_VERBATIM) {
        int32_t *out = d->out_ch[d->cur_ch];
        uint16_t done = 0U;
        while (d->res_sample_idx < d->blocksize && done < max_samples_step) {
            if (!br_read_s(&d->br, d->cur_bps, &out[d->res_sample_idx++])) return R1_FLAC_ERROR;
            done++;
        }
        if (d->res_sample_idx < d->blocksize) return R1_FLAC_YIELD;
        d->phase = R1_FLAC_ST_SUBFRAME_RESTORE;
    }
    if (d->phase == R1_FLAC_ST_SUBFRAME_WARMUP) {
        r1_flac_status_t st = flac_decode_warmup(d);
        if (st != R1_FLAC_OK) return st;
    }
    if (d->phase == R1_FLAC_ST_SUBFRAME_RESIDUAL) {
        r1_flac_status_t st = flac_decode_residuals_slice(d, max_samples_step);
        if (st != R1_FLAC_OK) return st;
    }
    if (d->phase == R1_FLAC_ST_SUBFRAME_RESTORE) {
        int32_t *out = d->out_ch[d->cur_ch];
        if (d->sf_type == 2U) {
            flac_restore_fixed(out, d->blocksize, d->sf_order);
        } else if (d->sf_type == 3U) {
            flac_restore_lpc(out, d->blocksize, d->sf_order, d->lpc_qlp_coeffs, d->lpc_shift);
        }
        if (d->sf_wasted_bits > 0U) {
            uint8_t wb = d->sf_wasted_bits;
            for (uint16_t i = 0U; i < d->blocksize; i++) {
                out[i] = (int32_t)((uint32_t)out[i] << wb);
            }
        }
        d->cur_ch++;
        if (d->cur_ch < d->channels) {
            d->phase = R1_FLAC_ST_SUBFRAME_HDR;
            return R1_FLAC_YIELD;
        }
        d->phase = R1_FLAC_ST_FRAME_FINISH;
    }
    if (d->phase == R1_FLAC_ST_FRAME_FINISH) {
        return flac_finish_frame(d);
    }
    return R1_FLAC_ERROR;
}

r1_flac_status_t r1_flac_decode_frame_sync(r1_flac_dec_t *d) {
    if (!d) return R1_FLAC_ERROR;
    for (int guard = 0; guard < 128; guard++) {
        r1_flac_status_t st = r1_flac_decode_step(d, 256U);
        if (st != R1_FLAC_YIELD) {
            return st;
        }
    }
    return R1_FLAC_ERROR;
}
