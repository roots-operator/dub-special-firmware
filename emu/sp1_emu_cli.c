/*
 * sp1_emu_cli — Headless Native Proof Harness & Benchmark for SP-1 Silicon Emulator
 * Strictly standalone (reads firmware .bin/.hex read-only).
 *
 * SPDX-License-Identifier: MIT
 */

#include "sp1_board.h"
#include "demo_mp3_44k1.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct {
    int16_t *pcm; /* interleaved L, R */
    size_t   frames;
    size_t   cap;
    double   sum_sq;
    float    peak;
    size_t   nan_count;
} wav_cap_t;

static nrf52840_t g_soc;

static void audio_sink(void *ctx, float l, float r) {
    wav_cap_t *w = (wav_cap_t *)ctx;
    if (!isfinite(l) || !isfinite(r)) {
        w->nan_count++;
        l = 0.0f;
        r = 0.0f;
    }
    float al = fabsf(l), ar = fabsf(r);
    if (al > w->peak) w->peak = al;
    if (ar > w->peak) w->peak = ar;
    w->sum_sq += (double)(l * l + r * r) * 0.5;
    if (w->pcm && w->frames < w->cap) {
        if (l > 1.0f) l = 1.0f; else if (l < -1.0f) l = -1.0f;
        if (r > 1.0f) r = 1.0f; else if (r < -1.0f) r = -1.0f;
        w->pcm[w->frames * 2U + 0U] = (int16_t)(l * 32767.0f);
        w->pcm[w->frames * 2U + 1U] = (int16_t)(r * 32767.0f);
    }
    w->frames++;
}

static void write_wav(const char *path, const int16_t *pcm, size_t frames, uint32_t sr) {
    FILE *f = fopen(path, "wb");
    if (!f) { perror(path); return; }
    uint32_t data_bytes = (uint32_t)(frames * 4U);
    uint32_t riff_size = 36U + data_bytes;
    uint16_t fmt = 1U, ch = 2U, align = 4U, bits = 16U;
    uint32_t fmt_sz = 16U, byte_rate = sr * 4U;
    fwrite("RIFF", 1, 4, f); fwrite(&riff_size, 4, 1, f);
    fwrite("WAVEfmt ", 1, 8, f); fwrite(&fmt_sz, 4, 1, f);
    fwrite(&fmt, 2, 1, f); fwrite(&ch, 2, 1, f);
    fwrite(&sr, 4, 1, f); fwrite(&byte_rate, 4, 1, f);
    fwrite(&align, 2, 1, f); fwrite(&bits, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&data_bytes, 4, 1, f);
    fwrite(pcm, 4, frames, f);
    fclose(f);
}

static void on_undef_log(void *ctx, uint32_t pc, uint32_t hw1, uint32_t hw2, bool is32) {
    (void)ctx;
    if (is32) {
        fprintf(stderr, "  [UNDEF32] pc=0x%08X hw1=0x%04X hw2=0x%04X\n", pc, hw1, hw2);
    } else {
        fprintf(stderr, "  [UNDEF16] pc=0x%08X hw1=0x%04X\n", pc, hw1);
    }
}

static double now_sec(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static bool load_hex_or_bin(nrf52840_t *s, const char *path, uint32_t *out_vtor) {
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); return false; }
    size_t plen = strlen(path);
    bool is_hex = (plen > 4 && strcmp(path + plen - 4, ".hex") == 0);
    nrf_clear_flash(s);
    if (!is_hex) {
        fseek(f, 0, SEEK_END);
        long sz = ftell(f);
        fseek(f, 0, SEEK_SET);
        if (sz <= 0 || (uint32_t)sz > NRF_FLASH_SIZE - NRF_APP_BASE) { fclose(f); return false; }
        uint8_t *buf = (uint8_t *)malloc((size_t)sz);
        if (!buf) { fclose(f); return false; }
        size_t n = fread(buf, 1, (size_t)sz, f);
        fclose(f);
        bool ok = nrf_load_bin(s, NRF_APP_BASE, buf, (uint32_t)n);
        free(buf);
        *out_vtor = NRF_APP_BASE;
        return ok;
    }
    /* Intel HEX parser (ELA 04 / ESA 02) */
    char line[600];
    uint32_t upper = 0U;
    uint32_t min_addr = 0xFFFFFFFFU;
    while (fgets(line, sizeof(line), f)) {
        if (line[0] != ':') continue;
        unsigned int count = 0, addr = 0, type = 0;
        if (sscanf(line + 1, "%2x%4x%2x", &count, &addr, &type) != 3) continue;
        if (type == 0x04 && count == 2) {
            unsigned int hi = 0;
            if (sscanf(line + 9, "%4x", &hi) == 1) upper = hi << 16;
        } else if (type == 0x02 && count == 2) {
            unsigned int seg = 0;
            if (sscanf(line + 9, "%4x", &seg) == 1) upper = seg << 4;
        } else if (type == 0x00) {
            uint32_t base = upper + addr;
            if (base < min_addr) min_addr = base;
            for (unsigned int i = 0; i < count; i++) {
                unsigned int byte = 0;
                if (sscanf(line + 9 + i * 2, "%2x", &byte) == 1 && base + i < NRF_FLASH_SIZE) {
                    s->flash[base + i] = (uint8_t)byte;
                }
            }
        } else if (type == 0x01) {
            break;
        }
    }
    fclose(f);
    *out_vtor = (min_addr == 0xFFFFFFFFU) ? NRF_APP_BASE : (min_addr & ~0x7FU);
    return min_addr != 0xFFFFFFFFU;
}

static void print_leds(const char *tag, const nrf52840_t *s) {
    uint8_t l[8];
    sp1_board_get_leds(s, l);
    printf("  LEDS[%s]: TRK=[%3u %3u %3u %3u] SIDE=[%3u %3u %3u %3u]\n",
           tag, l[0], l[1], l[2], l[3], l[4], l[5], l[6], l[7]);
}

static void print_diag_log(const nrf52840_t *s) {
    /* Scan SRAM for "BOOT #" marker emitted by hal_diag .noinit ring */
    for (uint32_t i = 0; i + 8U < NRF_SRAM_SIZE; i++) {
        if (memcmp(&s->sram[i], "BOOT #", 6) == 0) {
            printf("  [SRAM .noinit log]: ");
            uint32_t shown = 0;
            for (uint32_t j = i; j < NRF_SRAM_SIZE && shown < 480; j++) {
                uint8_t c = s->sram[j];
                if (c == 0) break;
                if (c == '\n') printf(" | ");
                else if (c >= 32 && c < 127) putchar((int)c);
                shown++;
            }
            printf("\n");
            return;
        }
    }
    /* Fallback if ring wrapped: hal_diag_persist_t ("DUBT" magic = 0x54425544, ver=1) */
    for (uint32_t i = 0; i + 552U <= NRF_SRAM_SIZE; i += 4U) {
        uint32_t m = (uint32_t)s->sram[i] | ((uint32_t)s->sram[i + 1U] << 8) |
                     ((uint32_t)s->sram[i + 2U] << 16) | ((uint32_t)s->sram[i + 3U] << 24);
        uint16_t ver = (uint16_t)(s->sram[i + 4U] | (s->sram[i + 5U] << 8));
        if (m == 0x54425544UL && ver == 1U) {
            uint16_t head = (uint16_t)(s->sram[i + 36U] | (s->sram[i + 37U] << 8));
            uint16_t used = (uint16_t)(s->sram[i + 38U] | (s->sram[i + 39U] << 8));
            if (head < 512U && used > 0U && used <= 512U) {
                const uint8_t *ring = &s->sram[i + 40U];
                uint16_t start = (used < 512U) ? 0U : head;
                printf("  [SRAM .noinit log]: ");
                for (uint16_t k = 0U; k < used; k++) {
                    uint8_t c = ring[(start + k) % 512U];
                    if (c == '\n') printf(" | ");
                    else if (c >= 32U && c < 127U) putchar((int)c);
                }
                printf("\n");
                return;
            }
        }
    }
}

/* =========================================================================
 * Sparse Full-LBA RW Virtual eMMC + FAT32 Demo Image Builder
 * ========================================================================= */
#define EMU_RW_HASH_SLOTS 16384U

typedef struct {
    uint32_t lba[EMU_RW_HASH_SLOTS];
    uint8_t  used[EMU_RW_HASH_SLOTS];
    uint8_t  data[EMU_RW_HASH_SLOTS][512];
    uint32_t total_blocks;
    uint32_t unique_written;
} emu_rw_disk_t;

static void emu_rw_disk_init(emu_rw_disk_t *d, uint32_t total_blocks) {
    memset(d, 0, sizeof(*d));
    d->total_blocks = total_blocks ? total_blocks : 7733248U;
}

static uint32_t emu_rw_find_slot(const emu_rw_disk_t *d, uint32_t lba) {
    uint32_t h = (lba * 2654435761UL) & (EMU_RW_HASH_SLOTS - 1U);
    for (uint32_t p = 0U; p < EMU_RW_HASH_SLOTS; p++) {
        uint32_t idx = (h + p) & (EMU_RW_HASH_SLOTS - 1U);
        if (!d->used[idx] || d->lba[idx] == lba) {
            return idx;
        }
    }
    return EMU_RW_HASH_SLOTS;
}

static bool emu_rw_read512(void *ctx, uint32_t lba_512, uint8_t out512[512]) {
    const emu_rw_disk_t *d = (const emu_rw_disk_t *)ctx;
    if (!d || lba_512 >= d->total_blocks) {
        memset(out512, 0, 512U);
        return false;
    }
    uint32_t idx = emu_rw_find_slot(d, lba_512);
    if (idx < EMU_RW_HASH_SLOTS && d->used[idx]) {
        memcpy(out512, d->data[idx], 512U);
    } else {
        memset(out512, 0, 512U);
    }
    return true;
}

static bool emu_rw_write512(void *ctx, uint32_t lba_512, const uint8_t in512[512]) {
    emu_rw_disk_t *d = (emu_rw_disk_t *)ctx;
    if (!d || lba_512 >= d->total_blocks) return false;
    uint32_t idx = emu_rw_find_slot(d, lba_512);
    if (idx >= EMU_RW_HASH_SLOTS) return false;
    if (!d->used[idx]) {
        d->used[idx] = 1U;
        d->lba[idx] = lba_512;
        d->unique_written++;
    }
    memcpy(d->data[idx], in512, 512U);
    return true;
}

static void emu_wr_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void emu_wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void emu_fat32_set_clus(emu_rw_disk_t *d, uint32_t fat1_lba, uint32_t fat_sz32,
                               uint32_t clus, uint32_t val) {
    uint32_t sec = clus / 128U;
    uint32_t off = (clus % 128U) * 4U;
    uint8_t blk[512];
    emu_rw_read512(d, fat1_lba + sec, blk);
    emu_wr_le32(&blk[off], val);
    emu_rw_write512(d, fat1_lba + sec, blk);
    emu_rw_write512(d, fat1_lba + fat_sz32 + sec, blk);
}

static void emu_fat32_write_dir_ent(emu_rw_disk_t *d, uint32_t dir_lba, uint32_t slot,
                                    const char sfn11[11], uint8_t attr, uint32_t fc, uint32_t fsz) {
    uint8_t blk[512];
    uint32_t sec = dir_lba + (slot / 16U);
    uint32_t off = (slot % 16U) * 32U;
    emu_rw_read512(d, sec, blk);
    memset(&blk[off], 0, 32U);
    memcpy(&blk[off], sfn11, 11U);
    blk[off + 11U] = attr;
    emu_wr_le16(&blk[off + 20U], (uint16_t)(fc >> 16));
    emu_wr_le16(&blk[off + 26U], (uint16_t)(fc & 0xFFFFU));
    emu_wr_le32(&blk[off + 28U], fsz);
    emu_rw_write512(d, sec, blk);
}

static void emu_fat32_write_lfn_ent(emu_rw_disk_t *d, uint32_t dir_lba, uint32_t slot,
                                    const char *name, const char sfn11[11]) {
    uint8_t sum = 0U;
    for (int i = 0; i < 11; i++) sum = (uint8_t)(((sum & 1U) ? 0x80U : 0U) + (sum >> 1) + (uint8_t)sfn11[i]);
    uint8_t blk[512];
    uint32_t sec = dir_lba + (slot / 16U);
    uint32_t off = (slot % 16U) * 32U;
    emu_rw_read512(d, sec, blk);
    uint8_t *le = &blk[off];
    memset(le, 0, 32U);
    le[0] = 0x41U;
    le[11] = 0x0FU;
    le[13] = sum;
    static const uint8_t loff[13] = { 1,3,5,7,9,14,16,18,20,22,24,28,30 };
    size_t nl = strlen(name);
    for (size_t i = 0U; i < 13U; i++) {
        uint16_t ch = (i < nl) ? (uint8_t)name[i] : ((i == nl) ? 0x0000U : 0xFFFFU);
        emu_wr_le16(&le[loff[i]], ch);
    }
    emu_rw_write512(d, sec, blk);
}

static void emu_fat32_write_bytes(emu_rw_disk_t *d, uint32_t data_lba, uint8_t spc,
                                  uint32_t first_clus, const uint8_t *src, size_t len) {
    uint32_t lba = data_lba + (first_clus - 2U) * (uint32_t)spc;
    uint32_t nblk = (uint32_t)((len + 511U) / 512U);
    for (uint32_t b = 0U; b < nblk; b++) {
        uint8_t blk[512];
        memset(blk, 0, sizeof(blk));
        size_t off = (size_t)b * 512U;
        size_t take = (len - off > 512U) ? 512U : (len - off);
        memcpy(blk, src + off, take);
        emu_rw_write512(d, lba + b, blk);
    }
}

/* Builds a real FAT32 image in emu_rw_disk_t with /tracks/ (WAV), /stems/<Track>/ (4 QOA stems + 4 ._* AppleDouble). */
static void emu_build_demo_fat32(emu_rw_disk_t *d) {
    const uint32_t total = 7733248U;
    const uint32_t part_lba = 2048U;
    const uint32_t part_secs = total - part_lba;
    const uint8_t  spc = 64U; /* 32 KB clusters */
    const uint32_t rsvd = 32U;
    const uint32_t fat_sz32 = 944U;
    const uint32_t fat1_lba = part_lba + rsvd;
    const uint32_t data_lba = fat1_lba + 2U * fat_sz32;

    emu_rw_disk_init(d, total);

    uint8_t sec[512];
    memset(sec, 0, sizeof(sec));
    sec[446U + 4U] = 0x0CU;
    emu_wr_le32(&sec[446U + 8U], part_lba);
    emu_wr_le32(&sec[446U + 12U], part_secs);
    sec[510U] = 0x55U; sec[511U] = 0xAAU;
    emu_rw_write512(d, 0U, sec);

    memset(sec, 0, sizeof(sec));
    sec[0] = 0xEBU; sec[1] = 0x58U; sec[2] = 0x90U;
    memcpy(&sec[3], "MSWIN4.1", 8U);
    emu_wr_le16(&sec[11], 512U);
    sec[13] = spc;
    emu_wr_le16(&sec[14], (uint16_t)rsvd);
    sec[16] = 2U;
    sec[21] = 0xF8U;
    emu_wr_le32(&sec[28], part_lba);
    emu_wr_le32(&sec[32], part_secs);
    emu_wr_le32(&sec[36], fat_sz32);
    emu_wr_le32(&sec[44], 2U);
    emu_wr_le16(&sec[48], 1U);
    emu_wr_le16(&sec[50], 6U);
    sec[64] = 0x80U; sec[66] = 0x29U;
    memcpy(&sec[71], "DUBSPECIAL ", 11U);
    memcpy(&sec[82], "FAT32   ", 8U);
    sec[510U] = 0x55U; sec[511U] = 0xAAU;
    emu_rw_write512(d, part_lba, sec);

    emu_fat32_set_clus(d, fat1_lba, fat_sz32, 0U, 0x0FFFFFF8UL);
    emu_fat32_set_clus(d, fat1_lba, fat_sz32, 1U, 0x0FFFFFFFUL);
    for (uint32_t c = 2U; c <= 16U; c++) emu_fat32_set_clus(d, fat1_lba, fat_sz32, c, 0x0FFFFFFFUL);

    /* Root (cluster 2): label + TRACKS (3) + STEMS (4) */
    uint32_t root_lba = data_lba;
    emu_fat32_write_dir_ent(d, root_lba, 0U, "DUBSPECIAL ", 0x08U, 0U, 0U);
    emu_fat32_write_dir_ent(d, root_lba, 1U, "TRACKS     ", 0x10U, 3U, 0U);
    emu_fat32_write_dir_ent(d, root_lba, 2U, "STEMS      ", 0x10U, 4U, 0U);

    /* Generate 0.5 s 48 kHz 16-bit stereo WAV into cluster 5 */
    const uint32_t wav_frames = 24000U;
    const size_t wav_sz = 44U + (size_t)wav_frames * 4U; /* 96,044 B -> 3 clusters (5,6,7) */
    uint8_t *wav_buf = (uint8_t *)calloc(1U, wav_sz);
    if (wav_buf) {
        memcpy(wav_buf, "RIFF", 4U);
        emu_wr_le32(wav_buf + 4U, (uint32_t)(wav_sz - 8U));
        memcpy(wav_buf + 8U, "WAVEfmt ", 8U);
        emu_wr_le32(wav_buf + 16U, 16U);
        emu_wr_le16(wav_buf + 20U, 1U);
        emu_wr_le16(wav_buf + 22U, 2U);
        emu_wr_le32(wav_buf + 24U, 48000U);
        emu_wr_le32(wav_buf + 28U, 48000U * 4U);
        emu_wr_le16(wav_buf + 32U, 4U);
        emu_wr_le16(wav_buf + 34U, 16U);
        memcpy(wav_buf + 36U, "data", 4U);
        emu_wr_le32(wav_buf + 40U, wav_frames * 4U);
        int16_t *pcm = (int16_t *)(wav_buf + 44U);
        for (uint32_t i = 0U; i < wav_frames; i++) {
            int16_t v = (int16_t)(14000.0 * sin(2.0 * 3.141592653589793 * 440.0 * (double)i / 48000.0));
            pcm[i * 2U] = v;
            pcm[i * 2U + 1U] = v;
        }
        emu_fat32_set_clus(d, fat1_lba, fat_sz32, 5U, 6U);
        emu_fat32_set_clus(d, fat1_lba, fat_sz32, 6U, 7U);
        emu_fat32_set_clus(d, fat1_lba, fat_sz32, 7U, 0x0FFFFFFFUL);
        emu_fat32_write_bytes(d, data_lba, spc, 5U, wav_buf, wav_sz);
        free(wav_buf);
    }
    uint32_t trk_lba = data_lba + (3U - 2U) * spc;
    emu_fat32_write_lfn_ent(d, trk_lba, 0U, "01_Demo.wav", "01_DEMO WAV");
    emu_fat32_write_dir_ent(d, trk_lba, 1U, "01_DEMO WAV", 0x20U, 5U, (uint32_t)wav_sz);

    /* /stems/ -> subdir "02_StemMix" (cluster 8), 4 QOA stems (clusters 9..12) + 4 ._* AppleDouble (cluster 13) */
    uint32_t stems_lba = data_lba + (4U - 2U) * spc;
    emu_fat32_write_lfn_ent(d, stems_lba, 0U, "02_StemMix", "02_STEMM   ");
    emu_fat32_write_dir_ent(d, stems_lba, 1U, "02_STEMM   ", 0x10U, 8U, 0U);

    uint8_t qoa_buf[18500];
    uint16_t fs = 512U, fz = 8U + 2U * (16U + 26U * 8U); /* 456 B */
    uint32_t q_frames = 40U;
    size_t q_sz = 8U + (size_t)q_frames * fz;
    memset(qoa_buf, 0, sizeof(qoa_buf));
    memcpy(qoa_buf, "qoaf", 4U);
    uint32_t qtot = q_frames * fs;
    qoa_buf[4] = (uint8_t)(qtot >> 24); qoa_buf[5] = (uint8_t)(qtot >> 16);
    qoa_buf[6] = (uint8_t)(qtot >> 8);  qoa_buf[7] = (uint8_t)(qtot & 0xFFU);
    for (uint32_t f = 0U; f < q_frames; f++) {
        uint8_t *fr = &qoa_buf[8U + f * fz];
        fr[0] = 2U; fr[1] = 0x00U; fr[2] = 0xBBU; fr[3] = 0x80U;
        fr[4] = (uint8_t)(fs >> 8); fr[5] = (uint8_t)(fs & 0xFFU);
        fr[6] = (uint8_t)(fz >> 8); fr[7] = (uint8_t)(fz & 0xFFU);
        for (int c = 0; c < 2; c++) {
            uint8_t *lms = fr + 8U + c * 16U;
            for (int k = 0; k < 4; k++) { lms[k * 2] = 0x1FU; lms[k * 2 + 1] = 0x40U; }
            lms[14] = 0x20U; lms[15] = 0x00U;
        }
    }
    uint8_t apple_dbl[4096];
    memset(apple_dbl, 0, sizeof(apple_dbl));
    apple_dbl[0] = 0x00U; apple_dbl[1] = 0x05U; apple_dbl[2] = 0x16U; apple_dbl[3] = 0x07U;
    emu_fat32_write_bytes(d, data_lba, spc, 13U, apple_dbl, sizeof(apple_dbl));

    uint32_t st_dir_lba = data_lba + (8U - 2U) * spc;
    for (uint32_t s = 0U; s < 4U; s++) {
        emu_fat32_write_bytes(d, data_lba, spc, 9U + s, qoa_buf, q_sz);
        char sfn[12] = "1_ST    QOA";
        char lfn[16] = "1_Stem.qoa";
        char ad_sfn[12] = "._1_ST  QOA";
        char ad_lfn[16] = "._1_Stem.qoa";
        sfn[0] = (char)('1' + s);
        lfn[0] = (char)('1' + s);
        ad_sfn[2] = (char)('1' + s);
        ad_lfn[2] = (char)('1' + s);
        emu_fat32_write_lfn_ent(d, st_dir_lba, s * 4U + 0U, lfn, sfn);
        emu_fat32_write_dir_ent(d, st_dir_lba, s * 4U + 1U, sfn, 0x20U, 9U + s, (uint32_t)q_sz);
        emu_fat32_write_lfn_ent(d, st_dir_lba, s * 4U + 2U, ad_lfn, ad_sfn);
        emu_fat32_write_dir_ent(d, st_dir_lba, s * 4U + 3U, ad_sfn, 0x20U, 13U, sizeof(apple_dbl));
    }
}

/* Builds a real FAT32 image with a 44.1 kHz stereo MP3 (ID3v2.3 + 1 kHz sine) in /tracks/. */
static void emu_build_demo_mp3_fat32(emu_rw_disk_t *d) {
    const uint32_t total = 7733248U;
    const uint32_t part_lba = 2048U;
    const uint32_t part_secs = total - part_lba;
    const uint8_t  spc = 64U; /* 32 KB clusters */
    const uint32_t rsvd = 32U;
    const uint32_t fat_sz32 = 944U;
    const uint32_t fat1_lba = part_lba + rsvd;
    const uint32_t data_lba = fat1_lba + 2U * fat_sz32;

    emu_rw_disk_init(d, total);

    uint8_t sec[512];
    memset(sec, 0, sizeof(sec));
    sec[446U + 4U] = 0x0CU;
    emu_wr_le32(&sec[446U + 8U], part_lba);
    emu_wr_le32(&sec[446U + 12U], part_secs);
    sec[510U] = 0x55U; sec[511U] = 0xAAU;
    emu_rw_write512(d, 0U, sec);

    memset(sec, 0, sizeof(sec));
    sec[0] = 0xEBU; sec[1] = 0x58U; sec[2] = 0x90U;
    memcpy(&sec[3], "MSWIN4.1", 8U);
    emu_wr_le16(&sec[11], 512U);
    sec[13] = spc;
    emu_wr_le16(&sec[14], (uint16_t)rsvd);
    sec[16] = 2U;
    sec[21] = 0xF8U;
    emu_wr_le32(&sec[28], part_lba);
    emu_wr_le32(&sec[32], part_secs);
    emu_wr_le32(&sec[36], fat_sz32);
    emu_wr_le32(&sec[44], 2U);
    emu_wr_le16(&sec[48], 1U);
    emu_wr_le16(&sec[50], 6U);
    sec[64] = 0x80U; sec[66] = 0x29U;
    memcpy(&sec[71], "DUBSPECIAL ", 11U);
    memcpy(&sec[82], "FAT32   ", 8U);
    sec[510U] = 0x55U; sec[511U] = 0xAAU;
    emu_rw_write512(d, part_lba, sec);

    emu_fat32_set_clus(d, fat1_lba, fat_sz32, 0U, 0x0FFFFFF8UL);
    emu_fat32_set_clus(d, fat1_lba, fat_sz32, 1U, 0x0FFFFFFFUL);
    for (uint32_t c = 2U; c <= 12U; c++) emu_fat32_set_clus(d, fat1_lba, fat_sz32, c, 0x0FFFFFFFUL);

    uint32_t root_lba = data_lba;
    emu_fat32_write_dir_ent(d, root_lba, 0U, "DUBSPECIAL ", 0x08U, 0U, 0U);
    emu_fat32_write_dir_ent(d, root_lba, 1U, "TRACKS     ", 0x10U, 3U, 0U);
    emu_fat32_write_dir_ent(d, root_lba, 2U, "STEMS      ", 0x10U, 4U, 0U);

    /* Write 44.1 kHz stereo MP3 into cluster 5 (< 32 KB -> single cluster) */
    emu_fat32_write_bytes(d, data_lba, spc, 5U, k_demo_mp3_44k1, sizeof(k_demo_mp3_44k1));
    uint32_t trk_lba = data_lba + (3U - 2U) * spc;
    emu_fat32_write_lfn_ent(d, trk_lba, 0U, "01_Roots.mp3", "01_ROOTSMP3");
    emu_fat32_write_dir_ent(d, trk_lba, 1U, "01_ROOTSMP3", 0x20U, 5U, (uint32_t)sizeof(k_demo_mp3_44k1));

    /* Also place a 4-MP3 stem folder under /stems/ to prove Mode 2 rejects .mp3 stems */
    uint32_t stems_lba = data_lba + (4U - 2U) * spc;
    emu_fat32_write_lfn_ent(d, stems_lba, 0U, "BadMp3Stems", "BADMP3ST   ");
    emu_fat32_write_dir_ent(d, stems_lba, 1U, "BADMP3ST   ", 0x10U, 6U, 0U);
    uint32_t st_dir_lba = data_lba + (6U - 2U) * spc;
    for (uint32_t s = 0U; s < 4U; s++) {
        char sfn[12] = "1_ST    MP3";
        char lfn[16] = "1_Stem.mp3";
        sfn[0] = (char)('1' + s);
        lfn[0] = (char)('1' + s);
        emu_fat32_write_lfn_ent(d, st_dir_lba, s * 2U + 0U, lfn, sfn);
        emu_fat32_write_dir_ent(d, st_dir_lba, s * 2U + 1U, sfn, 0x20U, 5U, (uint32_t)sizeof(k_demo_mp3_44k1));
    }
}

/* =========================================================================
 * Streaming Virtual Stock SP-1 eMMC Album backed directly by read-only WAVs
 * ========================================================================= */
#define VEMMC_SECTOR_SIZE 8192U
#define VEMMC_FRAMES_PER_SECTOR 340U
#define VEMMC_MAX_SONGS 4U

typedef struct {
    FILE    *fp;
    uint32_t data_off;
    uint32_t total_frames;
    uint16_t channels;
    uint16_t sampwidth;
    uint32_t sr;
    uint32_t offset_sector;
    uint32_t length_sectors;
    char     artist[64];
    char     title[64];
} vemmc_song_t;

typedef struct {
    vemmc_song_t songs[VEMMC_MAX_SONGS];
    uint32_t     num_songs;
    uint32_t     album_len_sectors;
    uint32_t     cached_sector;
    uint8_t      cached_buf[VEMMC_SECTOR_SIZE];
    bool         cache_valid;
} vemmc_album_t;

static inline uint16_t rd_le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t rd_le32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline void wr_le32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }

static bool open_wav_meta(const char *path, vemmc_song_t *out) {
    memset(out, 0, sizeof(*out));
    FILE *fp = fopen(path, "rb");
    if (!fp) return false;
    uint8_t hdr[12];
    if (fread(hdr, 1, 12, fp) != 12 || memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) {
        fclose(fp);
        return false;
    }
    bool got_fmt = false, got_data = false;
    uint32_t data_sz = 0;
    while (!feof(fp)) {
        uint8_t ch[8];
        if (fread(ch, 1, 8, fp) != 8) break;
        uint32_t csz = rd_le32(ch + 4);
        if (memcmp(ch, "fmt ", 4) == 0 && csz >= 16) {
            uint8_t fb[16];
            if (fread(fb, 1, 16, fp) != 16) break;
            out->channels  = rd_le16(fb + 2);
            out->sr        = rd_le32(fb + 4);
            out->sampwidth = (uint16_t)(rd_le16(fb + 14) / 8U);
            if (csz > 16) fseek(fp, (long)(csz - 16), SEEK_CUR);
            got_fmt = true;
        } else if (memcmp(ch, "data", 4) == 0) {
            out->data_off = (uint32_t)ftell(fp);
            data_sz = csz;
            got_data = true;
            break;
        } else {
            fseek(fp, (long)(csz + (csz & 1U)), SEEK_CUR);
        }
    }
    if (!got_fmt || !got_data || out->channels == 0 || out->sampwidth == 0) {
        fclose(fp);
        return false;
    }
    uint32_t frame_bytes = (uint32_t)out->channels * out->sampwidth;
    out->total_frames = data_sz / frame_bytes;
    out->fp = fp;
    return true;
}

static bool vemmc_album_add_wav(vemmc_album_t *a, const char *path, const char *artist, const char *title) {
    if (a->num_songs >= VEMMC_MAX_SONGS) return false;
    vemmc_song_t *s = &a->songs[a->num_songs];
    if (!open_wav_meta(path, s)) return false;
    if (a->num_songs == 0) a->album_len_sectors = 1U; /* sector 0 header */
    s->offset_sector = a->album_len_sectors;
    /* Cap to ~2,000 sectors (~14 s) or full? Full length works fine with on-demand fseek! */
    s->length_sectors = (s->total_frames + VEMMC_FRAMES_PER_SECTOR - 1U) / VEMMC_FRAMES_PER_SECTOR;
    if (s->length_sectors == 0U) s->length_sectors = 1U;
    a->album_len_sectors += s->length_sectors;
    strncpy(s->artist, artist, sizeof(s->artist) - 1U);
    strncpy(s->title, title, sizeof(s->title) - 1U);
    a->num_songs++;
    return true;
}

static void vemmc_album_finalize(vemmc_album_t *a) {
    a->album_len_sectors += 1U; /* trailing ALBUM_PRESENT end-marker sector */
    a->cache_valid = false;
}

static void vemmc_album_close(vemmc_album_t *a) {
    for (uint32_t i = 0; i < a->num_songs; i++) {
        if (a->songs[i].fp) { fclose(a->songs[i].fp); a->songs[i].fp = NULL; }
    }
    a->num_songs = 0;
}

static void vemmc_pack_sector(vemmc_album_t *a, uint32_t sec8k, uint8_t out[VEMMC_SECTOR_SIZE]) {
    memset(out, 0, VEMMC_SECTOR_SIZE);
    if (sec8k == 0U) {
        memcpy(&out[0], "ALBUM_PRESENT", 13);
        wr_le32(&out[13], a->album_len_sectors);
        out[17] = (uint8_t)a->num_songs;
        strncpy((char *)&out[18], "SP-1 Virtual Stems", 63);
        for (uint32_t i = 0; i < a->num_songs; i++) {
            size_t off = 82U + (size_t)i * 136U;
            wr_le32(&out[off + 0U], a->songs[i].offset_sector);
            wr_le32(&out[off + 4U], a->songs[i].length_sectors);
            strncpy((char *)&out[off + 8U],  a->songs[i].artist, 63);
            strncpy((char *)&out[off + 72U], a->songs[i].title,  63);
        }
        return;
    }
    if (sec8k == a->album_len_sectors - 1U) {
        memcpy(&out[VEMMC_SECTOR_SIZE - 13U], "ALBUM_PRESENT", 13);
        return;
    }
    /* Find song containing sec8k */
    const vemmc_song_t *song = NULL;
    for (uint32_t i = 0; i < a->num_songs; i++) {
        if (sec8k >= a->songs[i].offset_sector && sec8k < a->songs[i].offset_sector + a->songs[i].length_sectors) {
            song = &a->songs[i];
            break;
        }
    }
    if (!song || !song->fp) return;
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    uint32_t rel_sec = sec8k - song->offset_sector;
    uint32_t start_frame = rel_sec * VEMMC_FRAMES_PER_SECTOR;
    uint32_t fb = (uint32_t)song->channels * song->sampwidth;
    uint8_t raw[VEMMC_FRAMES_PER_SECTOR * 8U * 3U];
    uint32_t avail = (start_frame < song->total_frames) ? (song->total_frames - start_frame) : 0U;
    if (avail > VEMMC_FRAMES_PER_SECTOR) avail = VEMMC_FRAMES_PER_SECTOR;
    if (avail > 0U) {
        fseek(song->fp, (long)(song->data_off + start_frame * fb), SEEK_SET);
        size_t got = fread(raw, fb, avail, song->fp);
        avail = (uint32_t)got;
    }
    /* No clock */
    out[2040] = 0xFFU; out[2041] = 0xFFU;
    uint32_t peak[4] = { 0, 0, 0, 0 };
    for (uint32_t f = 0; f < avail; f++) {
        uint32_t blk_id = k_blk_order[f & 3U];
        uint32_t boff = (2048U * blk_id) + (24U * (f >> 2));
        const uint8_t *src = &raw[f * fb];
        for (uint32_t st = 0; st < 4U; st++) {
            uint8_t l0 = 0, l1 = 0, l2 = 0, r0 = 0, r1 = 0, r2 = 0;
            uint32_t ch_l = st * 2U;
            if (ch_l + 1U < song->channels) {
                const uint8_t *sl = src + ch_l * song->sampwidth;
                const uint8_t *sr = src + (ch_l + 1U) * song->sampwidth;
                if (song->sampwidth == 3U) {
                    l0 = sl[0]; l1 = sl[1]; l2 = sl[2];
                    r0 = sr[0]; r1 = sr[1]; r2 = sr[2];
                } else if (song->sampwidth == 2U) {
                    l1 = sl[0]; l2 = sl[1];
                    r1 = sr[0]; r2 = sr[1];
                }
            }
            /* Pack SP-1 byte order: [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid] */
            out[boff + st * 6U + 0U] = l1;
            out[boff + st * 6U + 1U] = l2;
            out[boff + st * 6U + 2U] = r2;
            out[boff + st * 6U + 3U] = l0;
            out[boff + st * 6U + 4U] = r0;
            out[boff + st * 6U + 5U] = r1;
            int32_t ls = (int32_t)((uint32_t)l0 | ((uint32_t)l1 << 8) | ((uint32_t)l2 << 16));
            if (ls & 0x800000) ls |= ~0xFFFFFF;
            uint32_t al = (uint32_t)(ls < 0 ? -ls : ls);
            if (al > peak[st]) peak[st] = al;
        }
    }
    for (uint32_t st = 0; st < 4U; st++) {
        uint32_t v = peak[st] >> 15;
        if (v > 255U) v = 255U;
        out[2044U + st] = (uint8_t)v;
    }
}

static bool vemmc_read512_cb(void *ctx, uint32_t lba_512, uint8_t out512[512]) {
    vemmc_album_t *a = (vemmc_album_t *)ctx;
    uint32_t sec8k = lba_512 >> 4;
    if (sec8k >= a->album_len_sectors) {
        memset(out512, 0, 512);
        return true;
    }
    if (!a->cache_valid || a->cached_sector != sec8k) {
        vemmc_pack_sector(a, sec8k, a->cached_buf);
        a->cached_sector = sec8k;
        a->cache_valid = true;
    }
    memcpy(out512, &a->cached_buf[(lba_512 & 15U) * 512U], 512);
    return true;
}

static uint32_t load_stereo_mix_from_wav(const char *path, int16_t *out_lr, uint32_t max_frames, uint32_t skip_frames) {
    vemmc_song_t s;
    if (!open_wav_meta(path, &s)) return 0;
    if (skip_frames >= s.total_frames) { fclose(s.fp); return 0; }
    uint32_t avail = s.total_frames - skip_frames;
    if (avail > max_frames) avail = max_frames;
    uint32_t fb = (uint32_t)s.channels * s.sampwidth;
    uint8_t *raw = (uint8_t *)malloc(fb * 256U);
    if (!raw) { fclose(s.fp); return 0; }
    fseek(s.fp, (long)(s.data_off + skip_frames * fb), SEEK_SET);
    uint32_t done = 0;
    while (done < avail) {
        uint32_t chunk = avail - done;
        if (chunk > 256U) chunk = 256U;
        size_t got = fread(raw, fb, chunk, s.fp);
        if (got == 0) break;
        for (size_t f = 0; f < got; f++) {
            const uint8_t *p = &raw[f * fb];
            int32_t l = 0, r = 0;
            uint32_t pairs = s.channels / 2U;
            if (pairs > 4U) pairs = 4U;
            for (uint32_t st = 0; st < pairs; st++) {
                const uint8_t *sl = p + (st * 2U) * s.sampwidth;
                const uint8_t *sr = p + (st * 2U + 1U) * s.sampwidth;
                if (s.sampwidth == 3U) {
                    int32_t ls = (int32_t)((uint32_t)sl[0] | ((uint32_t)sl[1] << 8) | ((uint32_t)sl[2] << 16));
                    int32_t rs = (int32_t)((uint32_t)sr[0] | ((uint32_t)sr[1] << 8) | ((uint32_t)sr[2] << 16));
                    if (ls & 0x800000) ls |= ~0xFFFFFF;
                    if (rs & 0x800000) rs |= ~0xFFFFFF;
                    l += ls >> 8;
                    r += rs >> 8;
                } else if (s.sampwidth == 2U) {
                    l += (int16_t)(sl[0] | (sl[1] << 8));
                    r += (int16_t)(sr[0] | (sr[1] << 8));
                }
            }
            if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
            if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
            out_lr[(done + f) * 2U + 0U] = (int16_t)l;
            out_lr[(done + f) * 2U + 1U] = (int16_t)r;
        }
        done += (uint32_t)got;
    }
    free(raw);
    fclose(s.fp);
    return done;
}

static void run_ms(nrf52840_t *s, uint32_t ms) {
    for (uint32_t m = 0; m < ms && s->cpu.halt_reason == CM4_HALT_NONE; m++) {
        nrf_run_cycles(s, 64000U);
    }
}

static void put_t2(uint8_t *flash, uint32_t addr, uint16_t hw1, uint16_t hw2) {
    flash[addr + 0U] = (uint8_t)(hw1 & 0xFFU);
    flash[addr + 1U] = (uint8_t)(hw1 >> 8);
    flash[addr + 2U] = (uint8_t)(hw2 & 0xFFU);
    flash[addr + 3U] = (uint8_t)(hw2 >> 8);
}

static int run_t2_one(uint16_t hw1, uint16_t hw2, uint32_t r1, uint32_t r2,
                      uint32_t *out_r0, uint32_t *out_apsr) {
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    wr_le32(&g_soc.flash[0U], 0x20040000U);
    wr_le32(&g_soc.flash[4U], 0x00000101U);
    put_t2(g_soc.flash, 0x100U, hw1, hw2);
    nrf_reset(&g_soc, 0U, 0U);
    g_soc.cpu.r[0] = 0U;
    g_soc.cpu.r[1] = r1;
    g_soc.cpu.r[2] = r2;
    g_soc.cpu.apsr = 0U;
    cm4_step(&g_soc.cpu);
    *out_r0 = g_soc.cpu.r[0];
    *out_apsr = g_soc.cpu.apsr;
    return (g_soc.cpu.halt_reason == CM4_HALT_NONE && g_soc.cpu.undef_count == 0U) ? 0 : 1;
}

static int cm4_simd_regression_test(void) {
    int fails = 0;
    uint32_t r0 = 0U, apsr = 0U;
    const uint32_t k_apsr_q = (1U << 27);

    /* QADD r0, r1, r2 (0xFA82 0xF081) */
    if (run_t2_one(0xFA82U, 0xF081U, 100U, 25U, &r0, &apsr) || r0 != 125U || (apsr & k_apsr_q) != 0U) {
        fprintf(stderr, "FAIL: QADD normal r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }
    if (run_t2_one(0xFA82U, 0xF081U, 0x7FFFFFF0U, 0x20U, &r0, &apsr) || r0 != 0x7FFFFFFFU || (apsr & k_apsr_q) == 0U) {
        fprintf(stderr, "FAIL: QADD sat r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }

    /* QDADD r0, r1, r2 (0xFA82 0xF091) */
    if (run_t2_one(0xFA82U, 0xF091U, 100U, 25U, &r0, &apsr) || r0 != 150U || (apsr & k_apsr_q) != 0U) {
        fprintf(stderr, "FAIL: QDADD normal r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }
    if (run_t2_one(0xFA82U, 0xF091U, 0U, 0x40000001U, &r0, &apsr) || r0 != 0x7FFFFFFFU || (apsr & k_apsr_q) == 0U) {
        fprintf(stderr, "FAIL: QDADD double-sat r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }
    if (run_t2_one(0xFA82U, 0xF091U, 0x7FFFFFF0U, 25U, &r0, &apsr) || r0 != 0x7FFFFFFFU || (apsr & k_apsr_q) == 0U) {
        fprintf(stderr, "FAIL: QDADD add-sat r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }

    /* QSUB r0, r1, r2 (0xFA82 0xF0A1) */
    if (run_t2_one(0xFA82U, 0xF0A1U, 100U, 25U, &r0, &apsr) || r0 != 75U || (apsr & k_apsr_q) != 0U) {
        fprintf(stderr, "FAIL: QSUB normal r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }
    if (run_t2_one(0xFA82U, 0xF0A1U, 0x80000010U, 0x20U, &r0, &apsr) || r0 != 0x80000000U || (apsr & k_apsr_q) == 0U) {
        fprintf(stderr, "FAIL: QSUB sat r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }

    /* QDSUB r0, r1, r2 (0xFA82 0xF0B1) */
    if (run_t2_one(0xFA82U, 0xF0B1U, 100U, 25U, &r0, &apsr) || r0 != 50U || (apsr & k_apsr_q) != 0U) {
        fprintf(stderr, "FAIL: QDSUB normal r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }
    if (run_t2_one(0xFA82U, 0xF0B1U, 0U, 0x40000001U, &r0, &apsr) || r0 != 0x80000001U || (apsr & k_apsr_q) == 0U) {
        fprintf(stderr, "FAIL: QDSUB double-sat r0=0x%08X apsr=0x%08X\n", r0, apsr);
        fails++;
    }

    /* SSUB16 -> QSUB16 (preserving GE) -> SEL -> MSR APSR_nzcvqg -> SEL */
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    wr_le32(&g_soc.flash[0U], 0x20040000U);
    wr_le32(&g_soc.flash[4U], 0x00000101U);
    put_t2(g_soc.flash, 0x100U, 0xFAD1U, 0xF002U); /* SSUB16 r0, r1, r2 */
    put_t2(g_soc.flash, 0x104U, 0xFAD1U, 0xF612U); /* QSUB16 r6, r1, r2 */
    put_t2(g_soc.flash, 0x108U, 0xFAA4U, 0xF385U); /* SEL    r3, r4, r5 */
    put_t2(g_soc.flash, 0x10CU, 0xF387U, 0x8C00U); /* MSR    APSR_nzcvqg, r7 */
    put_t2(g_soc.flash, 0x110U, 0xFAA4U, 0xF385U); /* SEL    r3, r4, r5 */
    nrf_reset(&g_soc, 0U, 0U);
    g_soc.cpu.r[1] = 0x0005000AU;
    g_soc.cpu.r[2] = 0x00100004U;
    g_soc.cpu.r[4] = 0x11223344U;
    g_soc.cpu.r[5] = 0xAABBCCDDU;
    g_soc.cpu.r[7] = 0x000A0000U; /* GE = 0b1010 */
    cm4_step(&g_soc.cpu); /* SSUB16 */
    if (g_soc.cpu.r[0] != 0xFFF50006U || (g_soc.cpu.apsr & 0x000F0000U) != 0x00030000U) {
        fprintf(stderr, "FAIL: SSUB16 r0=0x%08X apsr=0x%08X\n", g_soc.cpu.r[0], g_soc.cpu.apsr);
        fails++;
    }
    g_soc.cpu.r[1] = 0x80007FFFU;
    g_soc.cpu.r[2] = 0x0001FFFFU;
    cm4_step(&g_soc.cpu); /* QSUB16 */
    if (g_soc.cpu.r[6] != 0x80007FFFU || (g_soc.cpu.apsr & 0x000F0000U) != 0x00030000U) {
        fprintf(stderr, "FAIL: QSUB16 r6=0x%08X apsr=0x%08X\n", g_soc.cpu.r[6], g_soc.cpu.apsr);
        fails++;
    }
    cm4_step(&g_soc.cpu); /* SEL with GE=0b0011 */
    if (g_soc.cpu.r[3] != 0xAABB3344U || (g_soc.cpu.apsr & 0x000F0000U) != 0x00030000U) {
        fprintf(stderr, "FAIL: SEL(GE=0011) r3=0x%08X apsr=0x%08X\n", g_soc.cpu.r[3], g_soc.cpu.apsr);
        fails++;
    }
    cm4_step(&g_soc.cpu); /* MSR APSR_nzcvqg, r7 */
    cm4_step(&g_soc.cpu); /* SEL with GE=0b1010 */
    if ((g_soc.cpu.apsr & 0x000F0000U) != 0x000A0000U || g_soc.cpu.r[3] != 0x11BB33DDU ||
        g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U) {
        fprintf(stderr, "FAIL: MSR/SEL(GE=1010) r3=0x%08X apsr=0x%08X halt=%u undef=%u\n",
                g_soc.cpu.r[3], g_soc.cpu.apsr, g_soc.cpu.halt_reason, g_soc.cpu.undef_count);
        fails++;
    }

    /* SMLAWB / SMLAWT / SMULWB / SMULWT (positive, negative, and Q saturation) */
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    wr_le32(&g_soc.flash[0U], 0x20040000U);
    wr_le32(&g_soc.flash[4U], 0x00000101U);
    put_t2(g_soc.flash, 0x100U, 0xFB31U, 0xF002U); /* SMULWB r0, r1, r2 */
    put_t2(g_soc.flash, 0x104U, 0xFB31U, 0xF312U); /* SMULWT r3, r1, r2 */
    put_t2(g_soc.flash, 0x108U, 0xFB31U, 0x4502U); /* SMLAWB r5, r1, r2, r4 */
    put_t2(g_soc.flash, 0x10CU, 0xFB31U, 0x6712U); /* SMLAWT r7, r1, r2, r6 */
    nrf_reset(&g_soc, 0U, 0U);
    g_soc.cpu.r[1] = 0x00040000U; /* 262144 */
    g_soc.cpu.r[2] = 0xC0004000U; /* top = -16384, bot = +16384 */
    g_soc.cpu.r[4] = 1000U;
    g_soc.cpu.r[6] = 0x80000000U; /* force negative saturation with negative prod */
    cm4_step(&g_soc.cpu); /* SMULWB: (262144 * 16384) >> 16 = 65536 */
    cm4_step(&g_soc.cpu); /* SMULWT: (262144 * -16384) >> 16 = -65536 */
    cm4_step(&g_soc.cpu); /* SMLAWB: 65536 + 1000 = 66536 */
    cm4_step(&g_soc.cpu); /* SMLAWT: -65536 + INT32_MIN -> wraps, sets Q */
    if (g_soc.cpu.r[0] != 65536U || (int32_t)g_soc.cpu.r[3] != -65536 ||
        g_soc.cpu.r[5] != 66536U || (g_soc.cpu.apsr & k_apsr_q) == 0U ||
        g_soc.cpu.undef_count != 0U) {
        fprintf(stderr, "FAIL: SMLAW* r0=%u r3=%d r5=%u apsr=0x%08X undef=%u\n",
                g_soc.cpu.r[0], (int32_t)g_soc.cpu.r[3], g_soc.cpu.r[5],
                g_soc.cpu.apsr, g_soc.cpu.undef_count);
        fails++;
    }
    printf("  [CM4 SIMD Regression] QADD/QDADD/QSUB/QDSUB/SSUB16/QSUB16/SEL/GE/SMLAW*: %s\n",
           fails == 0 ? "PASS" : "FAIL");
    return fails;
}

static uint32_t count_i2s_replay_underruns(const int16_t *pcm, size_t frames) {
    uint32_t nblk = (uint32_t)(frames / 128U);
    uint32_t und = 0U;
    for (uint32_t b = 2U; b < nblk; b++) {
        const int16_t *cur = &pcm[(size_t)b * 256U];
        const int16_t *prev2 = &pcm[(size_t)(b - 2U) * 256U];
        int32_t pk = 0;
        for (size_t i = 0U; i < 256U; i++) {
            int32_t v = cur[i];
            if (v < 0) v = -v;
            if (v > pk) pk = v;
        }
        if (pk > 64 && memcmp(cur, prev2, 256U * sizeof(int16_t)) == 0) {
            und++;
        }
    }
    return und;
}

static int run_dub_special_suite(const char *bin_path, const char *wav_out) {
    printf("=== Testing dub+special real binary: %s ===\n", bin_path);
    int fails = cm4_simd_regression_test();

    /* --- 1. Mode 1 (4-Way Preamp): Boot -> Siren -> Syndrum --- */
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    uint32_t vtor = NRF_APP_BASE;
    if (!load_hex_or_bin(&g_soc, bin_path, &vtor)) {
        fprintf(stderr, "FAIL: load %s\n", bin_path);
        return 1;
    }
    wav_cap_t cap;
    memset(&cap, 0, sizeof(cap));
    cap.cap = 48000U * 2U; /* 2 s */
    cap.pcm = (int16_t *)calloc(cap.cap * 2U, sizeof(int16_t));
    g_soc.audio_cb = audio_sink;
    g_soc.audio_ctx = &cap;

    sp1_inputs_t in = { .faders = { 0.72f, 0.72f, 0.72f, 0.72f }, .buttons = 0, .vbat_mv = 3920, .hp_plugged = false, .usb_vbus = true };
    sp1_board_apply_inputs(&g_soc, &in);
    nrf_reset(&g_soc, vtor, (1U << 20)); /* USB VBUS wake -> skips 3s FN hold */

    double t0 = now_sec();
    uint32_t boot_ms = 0;
    for (boot_ms = 0; boot_ms < 4000 && g_soc.cpu.halt_reason == CM4_HALT_NONE; boot_ms++) {
        run_ms(&g_soc, 1);
        if (boot_ms % 500 == 499) {
            printf("  ...t=%ums pc=0x%08X cs42=%u tas=%u i2s=%u blk=%u\n",
                   boot_ms + 1, g_soc.cpu.r[15], g_soc.cs42.write_count, g_soc.tas.write_count,
                   g_soc.i2s_running, g_soc.i2s_blocks_sent);
        }
        if (g_soc.i2s_running && g_soc.i2s_blocks_sent >= 10) break;
    }
    printf("  [M1 boot %ums] halt=%u pc=0x%08X cs42_wr=%u pll=%u tas_wr=%u spk=%u i2s_run=%u i2s_blk=%u undef=%u\n",
           boot_ms, g_soc.cpu.halt_reason, g_soc.cpu.r[15], g_soc.cs42.write_count, g_soc.cs42.pll_locked,
           g_soc.tas.write_count, g_soc.tas.spk_on, g_soc.i2s_running, g_soc.i2s_blocks_sent, g_soc.cpu.undef_count);
    print_leds("M1 idle", &g_soc);
    if (g_soc.cpu.halt_reason != CM4_HALT_NONE || !g_soc.i2s_running || g_soc.i2s_blocks_sent == 0) {
        fprintf(stderr, "FAIL: M1 did not reach running I2S! halt=%u pc=0x%08X info=0x%08X\n",
                g_soc.cpu.halt_reason, g_soc.cpu.halt_pc, g_soc.cpu.halt_info);
        fails++;
    }

    /* Reset audio stats, fire Dub Siren (Play held 500 ms), then Syndrum Hi (FWD 500 ms) */
    cap.frames = 0; cap.sum_sq = 0.0; cap.peak = 0.0f; cap.nan_count = 0;
    in.buttons = SP1_BTN_PLAY;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 500);
    double rms_siren = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
    double db_siren = rms_siren > 1e-9 ? 20.0 * log10(rms_siren) : -120.0;
    double pk_siren = cap.peak > 1e-9 ? 20.0 * log10(cap.peak) : -120.0;
    printf("  [M1 Siren 500ms] frames=%zu rms=%.2f dBFS peak=%.2f dBFS nan=%zu\n",
           cap.frames, db_siren, pk_siren, cap.nan_count);
    print_leds("M1 siren", &g_soc);

    in.buttons = SP1_BTN_FWD;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 450);
    in.buttons = 0;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 300);
    double elapsed = now_sec() - t0;
    double sim_sec = (double)g_soc.cpu.cycles / 64000000.0;
    double rtf = elapsed > 0.0 ? sim_sec / elapsed : 0.0;
    double rms_all = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
    printf("  [M1 Total] frames=%zu rms=%.2f dBFS peak=%.2f dBFS nan=%zu | sim=%.2fs wall=%.3fs (%.2fx real-time, %.1f MIPS)\n",
           cap.frames, rms_all > 1e-9 ? 20.0 * log10(rms_all) : -120.0,
           cap.peak > 1e-9 ? 20.0 * log10(cap.peak) : -120.0,
           cap.nan_count, sim_sec, elapsed, rtf,
           elapsed > 0.0 ? (double)g_soc.cpu.insn_count / elapsed / 1e6 : 0.0);
    if (wav_out && cap.frames > 0) {
        size_t wf = cap.frames < cap.cap ? cap.frames : cap.cap;
        write_wav(wav_out, cap.pcm, wf, 48000U);
        printf("  Saved %s (%zu frames)\n", wav_out, wf);
    }
    if (db_siren < -40.0 || cap.nan_count > 0 || cap.peak > 1.05f) {
        fprintf(stderr, "FAIL: M1 Siren audio check failed (rms=%.2f dBFS, peak=%.2f, nan=%zu)\n", db_siren, cap.peak, cap.nan_count);
        fails++;
    }
    free(cap.pcm);

    /* --- 2. Mode 1 Virtual USB-C Audio In (UAC1 ISOOUT) + 4-Way Isolator Kill --- */
    {
        const char *oil_lamp = "stems_sp1/Vin Gordon - Oil Lamp (4-Track).wav";
        uint32_t usb_frames = 48000U * 2U; /* 2 s stereo from real song (or synthetic fallback) */
        int16_t *usb_pcm = (int16_t *)calloc(usb_frames * 2U, sizeof(int16_t));
        uint32_t got_f = load_stereo_mix_from_wav(oil_lamp, usb_pcm, usb_frames, 48000U * 30U);
        if (got_f == 0U) {
            for (uint32_t i = 0; i < usb_frames; i++) {
                float t = (float)i / 48000.0f;
                float s = 0.25f * sinf(6.2831853f * 120.0f * t) + 0.20f * sinf(6.2831853f * 1000.0f * t);
                int16_t v = (int16_t)(s * 32767.0f);
                usb_pcm[i * 2U] = v;
                usb_pcm[i * 2U + 1U] = v;
            }
            got_f = usb_frames;
        }
        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        memset(&cap, 0, sizeof(cap));
        cap.cap = 48000U * 2U;
        cap.pcm = (int16_t *)calloc(cap.cap * 2U, sizeof(int16_t));
        g_soc.audio_cb = audio_sink; g_soc.audio_ctx = &cap;
        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.72f;
        in.buttons = 0; in.usb_vbus = true;
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 2000);
        printf("  [M1 USB Enum] state=%u VID=0x%04X PID=0x%04X uac1=%u(if%u/a%u) hid=%u hid_rx=%u(magic=0x%02X) iso_pkts=%u\n",
               g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid,
               g_soc.usbh_has_uac1, g_soc.usbh_uac1_if, g_soc.usbh_uac1_alt,
               g_soc.usbh_has_hid, g_soc.usbd_hid_in_count, g_soc.usbd_hid_last_in[0], g_soc.usbh_iso_packets);
        cap.frames = 0; cap.sum_sq = 0; cap.peak = 0; cap.nan_count = 0;
        uint32_t fed = 0;
        for (uint32_t m = 0; m < 1200; m++) {
            if (got_f > 0 && fed + 48U <= got_f) {
                fed += nrf_push_usb_audio_i16(&g_soc, &usb_pcm[fed * 2U], 48U);
            }
            run_ms(&g_soc, 1);
        }
        double usb_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        double usb_db  = usb_rms > 1e-9 ? 20.0 * log10(usb_rms) : -120.0;
        /* Steady-state check past initial 250 ms (12,000 frames) so boot transients never mask silence */
        double ss_sum_sq = 0.0;
        size_t ss_frames = 0U, ss_zc = 0U;
        size_t ss_start = 12000U;
        size_t ss_end = cap.frames < cap.cap ? cap.frames : cap.cap;
        if (ss_end > ss_start) {
            for (size_t i = ss_start; i < ss_end; i++) {
                double lv = (double)cap.pcm[i * 2U] / 32768.0;
                ss_sum_sq += lv * lv;
                ss_frames++;
                if (i > ss_start) {
                    int16_t prev = cap.pcm[(i - 1U) * 2U];
                    int16_t cur  = cap.pcm[i * 2U];
                    if ((prev < 0 && cur >= 0) || (prev >= 0 && cur < 0)) ss_zc++;
                }
            }
        }
        double ss_rms = ss_frames ? sqrt(ss_sum_sq / (double)ss_frames) : 0.0;
        double ss_db  = ss_rms > 1e-9 ? 20.0 * log10(ss_rms) : -120.0;
        printf("  [M1 USB In 72%%] frames=%zu rms=%.2f dBFS ss_rms=%.2f dBFS ss_zc=%zu peak=%.2f dBFS nan=%zu iso_pkts=%u fb=0x%06X\n",
               cap.frames, usb_db, ss_db, ss_zc, cap.peak > 1e-9 ? 20.0 * log10(cap.peak) : -120.0,
               cap.nan_count, g_soc.usbh_iso_packets, g_soc.usbh_last_fb_10_14);
        write_wav("build/host/emu_m1_usb_in.wav", cap.pcm, ss_end, 48000U);
        /* Kill test: drop all 4 faders to 0% while audio keeps streaming */
        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.0f;
        sp1_board_apply_inputs(&g_soc, &in);
        for (uint32_t m = 0; m < 150; m++) {
            if (got_f > 0 && fed + 48U <= got_f) fed += nrf_push_usb_audio_i16(&g_soc, &usb_pcm[fed * 2U], 48U);
            run_ms(&g_soc, 1);
        }
        cap.frames = 0; cap.sum_sq = 0; cap.peak = 0;
        for (uint32_t m = 0; m < 250; m++) {
            if (got_f > 0 && fed + 48U <= got_f) fed += nrf_push_usb_audio_i16(&g_soc, &usb_pcm[fed * 2U], 48U);
            run_ms(&g_soc, 1);
        }
        double kill_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        double kill_db  = kill_rms > 1e-9 ? 20.0 * log10(kill_rms) : -120.0;
        printf("  [M1 USB Kill 0%%] rms=%.2f dBFS (delta=%.1f dB)\n", kill_db, kill_db - ss_db);
        if (g_soc.usbh_state != 7U || !g_soc.usbh_has_uac1 || ss_db < -30.0 || ss_zc < 100U || kill_db > ss_db - 25.0 || cap.nan_count > 0) {
            fprintf(stderr, "FAIL: M1 Virtual USB-C Audio check failed (ss_db=%.2f zc=%zu kill_db=%.2f nan=%zu)!\n", ss_db, ss_zc, kill_db, cap.nan_count);
            fails++;
        }
        free(cap.pcm);
        free(usb_pcm);
    }

    /* --- 3. Mode 2 Virtual 1-bit eMMC Real 4-Stem Playback --- */
    {
        vemmc_album_t album;
        memset(&album, 0, sizeof(album));
        bool a1 = vemmc_album_add_wav(&album, "stems_sp1/Vin Gordon - Oil Lamp (4-Track).wav", "Vin Gordon", "Oil Lamp");
        bool a2 = vemmc_album_add_wav(&album, "stems_sp1/Alan King Pin - Little Jimmy (5-Track).wav", "Alan King Pin", "Little Jimmy");
        if (!a1 && !a2) {
            printf("  [VEMMC Album] skipped (optional stems_sp1/ WAVs not present)\n");
        } else {
        vemmc_album_finalize(&album);
        printf("  [VEMMC Album] loaded=%u/%u songs total_8k_sectors=%u\n", a1 ? 1U : 0U, a2 ? 1U : 0U, album.album_len_sectors);

        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        nrf_attach_emmc(&g_soc, vemmc_read512_cb, &album, album.album_len_sectors * 16U);
        memset(&cap, 0, sizeof(cap));
        cap.cap = 48000U * 2U;
        cap.pcm = (int16_t *)calloc(cap.cap * 2U, sizeof(int16_t));
        g_soc.audio_cb = audio_sink; g_soc.audio_ctx = &cap;

        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.80f;
        in.buttons = SP1_BTN_FN | SP1_BTN_T1; /* Mode 2: 4-Track Stem Deck */
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 900);
        in.buttons = 0;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1100);
        print_diag_log(&g_soc);
        printf("  [M2 Boot] emmc_blk_rd=%u i2s_run=%u i2s_blk=%u\n", g_soc.emmc_blocks_read, g_soc.i2s_running, g_soc.i2s_blocks_sent);

        /* Start playback via FN + Play tap/release */
        cap.frames = 0; cap.sum_sq = 0; cap.peak = 0; cap.nan_count = 0;
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60);
        in.buttons = SP1_BTN_FN | SP1_BTN_PLAY; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 120);
        in.buttons = 0; sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1200);
        double m2_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        double m2_db  = m2_rms > 1e-9 ? 20.0 * log10(m2_rms) : -120.0;
        print_leds("M2 stems playing", &g_soc);
        printf("  [M2 Stems 4-up] frames=%zu rms=%.2f dBFS peak=%.2f dBFS nan=%zu emmc_blk_rd=%u\n",
               cap.frames, m2_db, cap.peak > 1e-9 ? 20.0 * log10(cap.peak) : -120.0,
               cap.nan_count, g_soc.emmc_blocks_read);
        printf("  [M2 USB Enum] state=%u VID=0x%04X PID=0x%04X uac_in=%u isoin_pkts=%u midi=%u usb_midi_tx=%u hid=%u\n",
               g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid,
               g_soc.usbh_has_uac_in, g_soc.usbh_isoin_packets,
               g_soc.usbh_has_midi, g_soc.usbd_midi_tx_total, g_soc.usbh_has_hid);
        if (g_soc.usbh_state != 7U || g_soc.usbh_pid != 0x5353U ||
            !g_soc.usbh_has_uac_in || !g_soc.usbh_has_midi || !g_soc.usbh_has_hid ||
            g_soc.usbh_isoin_packets == 0U || g_soc.usbd_midi_tx_total == 0U) {
            fprintf(stderr, "FAIL: M2 composite UAC1 Capture + MIDI + HID check failed!\n");
            fails++;
        }
        /* Solo Stem 1 (Drums) for 500 ms */
        in.faders[0] = 1.0f; in.faders[1] = 0.0f; in.faders[2] = 0.0f; in.faders[3] = 0.0f;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 500);
        print_leds("M2 stem1 solo", &g_soc);
        write_wav("build/host/emu_m2_stems.wav", cap.pcm, cap.frames < cap.cap ? cap.frames : cap.cap, 48000U);
        if (g_soc.emmc_blocks_read < 32U || m2_db < -40.0 || cap.nan_count > 0) {
            fprintf(stderr, "FAIL: M2 Virtual eMMC real 4-stem check failed! (blk=%u rms=%.2f dBFS)\n",
                    g_soc.emmc_blocks_read, m2_db);
            fails++;
        }
        free(cap.pcm);
        vemmc_album_close(&album);
        }
    }

    /* --- 4. Mode 3 (FX & Synths): boot FN + T2 --- */
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    load_hex_or_bin(&g_soc, bin_path, &vtor);
    memset(&cap, 0, sizeof(cap));
    g_soc.audio_cb = audio_sink; g_soc.audio_ctx = &cap;
    in.buttons = SP1_BTN_FN | SP1_BTN_T2;
    sp1_board_apply_inputs(&g_soc, &in);
    nrf_reset(&g_soc, vtor, (1U << 20));
    run_ms(&g_soc, 900);
    in.buttons = 0;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 1000);
    print_leds("M3 idle", &g_soc);
    in.buttons = SP1_BTN_T1;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 450);
    double m3_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
    printf("  [M3 Siren T1] halt=%u i2s_blk=%u frames=%zu rms=%.2f dBFS undef=%u\n",
           g_soc.cpu.halt_reason, g_soc.i2s_blocks_sent, cap.frames,
           m3_rms > 1e-9 ? 20.0 * log10(m3_rms) : -120.0, g_soc.cpu.undef_count);
    printf("  [M3 USB Enum] state=%u VID=0x%04X PID=0x%04X uac_out=%u uac_in=%u isosplit=0x%04X isoin_pkts=%u hid=%u\n",
           g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid,
           g_soc.usbh_has_uac_out, g_soc.usbh_has_uac_in,
           g_soc.usbd_isosplit, g_soc.usbh_isoin_packets, g_soc.usbh_has_hid);
    if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
        g_soc.usbh_state != 7U || g_soc.usbh_pid != 0x5354U ||
        !g_soc.usbh_has_uac_out || !g_soc.usbh_has_uac_in || !g_soc.usbh_has_hid ||
        g_soc.usbd_isosplit != 0x0080U || g_soc.usbh_isoin_packets == 0U) {
        fprintf(stderr, "FAIL: M3 bidirectional UAC1 check failed!\n");
        fails++;
    }

    /* --- 5. Mode 4 (MIDI Controller Unit 1): boot FN + T3 --- */
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    load_hex_or_bin(&g_soc, bin_path, &vtor);
    in.faders[0] = 0.25f; in.faders[1] = in.faders[2] = in.faders[3] = 0.72f;
    in.buttons = SP1_BTN_FN | SP1_BTN_T3;
    sp1_board_apply_inputs(&g_soc, &in);
    nrf_reset(&g_soc, vtor, (1U << 20));
    run_ms(&g_soc, 900);
    in.buttons = 0;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 700);
    print_leds("M4 idle", &g_soc);
    in.faders[0] = 0.85f;
    in.buttons = SP1_BTN_T1;
    sp1_board_apply_inputs(&g_soc, &in);
    run_ms(&g_soc, 250);
    printf("  [M4 USB Enum] state=%u VID=0x%04X PID=0x%04X midi=%u(ep%u) hid=%u hid_rx=%u(magic=0x%02X)\n",
           g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid,
           g_soc.usbh_has_midi, g_soc.usbh_midi_in_ep,
           g_soc.usbh_has_hid, g_soc.usbd_hid_in_count, g_soc.usbd_hid_last_in[0]);
    printf("  [M4 TRS MIDI] halt=%u total=%u bytes: ", g_soc.cpu.halt_reason, g_soc.midi_tx_total);
    int b, shown = 0;
    while ((b = nrf_pop_midi_byte(&g_soc)) >= 0 && shown < 24) {
        printf("%02X ", b);
        shown++;
    }
    printf("\n");
    printf("  [M4 USB MIDI] total=%u bytes: ", g_soc.usbd_midi_tx_total);
    shown = 0;
    while ((b = nrf_pop_usbd_midi_byte(&g_soc)) >= 0 && shown < 24) {
        printf("%02X ", b);
        shown++;
    }
    printf("\n");
    if (g_soc.midi_tx_total == 0 || g_soc.usbd_midi_tx_total == 0) {
        fprintf(stderr, "FAIL: M4 emitted TRS=%u USB=%u MIDI bytes\n", g_soc.midi_tx_total, g_soc.usbd_midi_tx_total);
        fails++;
    }

    /* --- 6. USB Drive Mode (•• + Vol-): Virtual RO HOW_TO_FORMAT.TXT + T1+T2 mkfs_fat32 parity --- */
    {
        emu_rw_disk_t *rw = (emu_rw_disk_t *)calloc(1U, sizeof(*rw));
        if (!rw) return fails + 1;
        emu_rw_disk_init(rw, 7733248U);
        /* Seed non-FAT32 stock marker at LBA 0 so device boots into safe Virtual RO drive */
        uint8_t stk0[512];
        memset(stk0, 0, sizeof(stk0));
        memcpy(stk0, "ALBUM_PRESENT", 13U);
        emu_rw_write512(rw, 0U, stk0);

        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        nrf_attach_emmc_rw(&g_soc, emu_rw_read512, emu_rw_write512, rw, 7733248U);

        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.72f;
        in.buttons = SP1_BTN_FN | SP1_BTN_VOL_DOWN;
        in.usb_vbus = true;
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 150U);
        in.buttons = 0U;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1200U);

        g_soc.usbh_msc_sample_buf[511] = '\0';
        printf("  [MSC Virtual RO] state=%u VID=0x%04X PID=0x%04X bcd=0x%04X max_mA=%u msc=%u tur=%u last_lba=%u read_ok=%u\n",
               g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid, g_soc.usbh_bcd,
               g_soc.usbh_max_power_ma, g_soc.usbh_has_msc, g_soc.usbh_msc_tur_ok,
               g_soc.usbh_msc_last_lba, g_soc.usbh_msc_read_ok);
        if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
            g_soc.usbh_state != 7U || g_soc.usbh_vid != 0x1209U || g_soc.usbh_pid != 0x5352U ||
            g_soc.usbh_bcd != 0x0103U || g_soc.usbh_max_power_ma > 100U ||
            !g_soc.usbh_has_msc || !g_soc.usbh_msc_tur_ok || !g_soc.usbh_msc_read_ok ||
            g_soc.usbh_msc_last_lba != 32767U ||
            strstr((const char *)g_soc.usbh_msc_sample_buf, "DUBSPECIAL") == NULL) {
            fprintf(stderr, "FAIL: MSC Virtual RO parity check failed!\n");
            fails++;
        }

        /* Hold T1 + T2 for 2200 ms -> triggers mkfs_fat32() via real ARM SPIM3 + RW write512 callback */
        in.buttons = SP1_BTN_T1 | SP1_BTN_T2;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 2200U);
        in.buttons = 0U;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1500U);

        uint8_t mbr[512], bpb[512];
        emu_rw_read512(rw, 0U, mbr);
        emu_rw_read512(rw, 2048U, bpb);
        printf("  [MSC mkfs_fat32] wr_blks=%u unique=%u re_enum_last_lba=%u label=%.11s\n",
               g_soc.emmc_blocks_written, rw->unique_written, g_soc.usbh_msc_last_lba, &bpb[71]);
        if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
            g_soc.emmc_blocks_written < 1500U || rw->unique_written < 1500U ||
            mbr[510] != 0x55U || mbr[511] != 0xAAU ||
            memcmp(&bpb[71], "DUBSPECIAL ", 11U) != 0 ||
            g_soc.usbh_state != 7U || g_soc.usbh_msc_last_lba != 7733247U) {
            fprintf(stderr, "FAIL: MSC mkfs_fat32 RW eMMC parity check failed!\n");
            fails++;
        }
        free(rw);
    }

    /* --- 7. Real FAT32 Mode 1 & Mode 2 Audio Playback (with /tracks/, /stems/, and ._* AppleDouble) --- */
    {
        emu_rw_disk_t *f32 = (emu_rw_disk_t *)calloc(1U, sizeof(*f32));
        if (!f32) return fails + 1;
        emu_build_demo_fat32(f32);

        /* Mode 1 (••) */
        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        nrf_attach_emmc_rw(&g_soc, emu_rw_read512, emu_rw_write512, f32, f32->total_blocks);
        memset(&cap, 0, sizeof(cap));
        g_soc.audio_cb = audio_sink;
        g_soc.audio_ctx = &cap;
        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.72f;
        in.buttons = 0U;
        in.usb_vbus = true;
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 1500U);
        cap.frames = 0U; cap.sum_sq = 0.0; cap.peak = 0.0f; cap.nan_count = 0U;
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = SP1_BTN_FN | SP1_BTN_PLAY; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 100U);
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = 0U; sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1000U);
        double m1_f32_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        printf("  [M1 FAT32] halt=%u undef=%u emmc_rd=%u i2s_rms=%.5f\n",
               g_soc.cpu.halt_reason, g_soc.cpu.undef_count, g_soc.emmc_blocks_read, m1_f32_rms);
        if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
            g_soc.emmc_blocks_read == 0U || m1_f32_rms <= 0.001 || cap.nan_count > 0U) {
            print_diag_log(&g_soc);
            fprintf(stderr, "FAIL: M1 FAT32 playback check failed!\n");
            fails++;
        }

        /* Mode 2 (•• + T1): 4-stem QOA + 4 ._* AppleDouble */
        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        nrf_attach_emmc_rw(&g_soc, emu_rw_read512, emu_rw_write512, f32, f32->total_blocks);
        memset(&cap, 0, sizeof(cap));
        g_soc.audio_cb = audio_sink;
        g_soc.audio_ctx = &cap;
        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.85f;
        in.buttons = SP1_BTN_FN | SP1_BTN_T1;
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 600U);
        in.buttons = 0U;
        sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1000U);
        cap.frames = 0U; cap.sum_sq = 0.0; cap.peak = 0.0f; cap.nan_count = 0U;
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = SP1_BTN_FN | SP1_BTN_PLAY; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 100U);
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = 0U; sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 1000U);
        double m2_f32_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        printf("  [M2 FAT32 Stems] halt=%u undef=%u emmc_rd=%u i2s_rms=%.5f\n",
               g_soc.cpu.halt_reason, g_soc.cpu.undef_count, g_soc.emmc_blocks_read, m2_f32_rms);
        if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
            g_soc.emmc_blocks_read == 0U || m2_f32_rms <= 0.001 || cap.nan_count > 0U) {
            print_diag_log(&g_soc);
            fprintf(stderr, "FAIL: M2 FAT32 stem playback check failed!\n");
            fails++;
        }
        free(f32);
    }

    /* --- 8. Mode 1 Native 44.1 kHz Stereo MP3 Playback (4-Way LR4 + Varispeed Echo + Phaser CPU%) --- */
    {
        emu_rw_disk_t *mp3_disk = (emu_rw_disk_t *)calloc(1U, sizeof(*mp3_disk));
        if (!mp3_disk) return fails + 1;
        emu_build_demo_mp3_fat32(mp3_disk);

        nrf_init(&g_soc);
        g_soc.cpu.on_undef = on_undef_log;
        load_hex_or_bin(&g_soc, bin_path, &vtor);
        nrf_attach_emmc_rw(&g_soc, emu_rw_read512, emu_rw_write512, mp3_disk, mp3_disk->total_blocks);
        memset(&cap, 0, sizeof(cap));
        cap.cap = 48000U * 2U;
        cap.pcm = (int16_t *)calloc(cap.cap * 2U, sizeof(int16_t));
        g_soc.audio_cb = audio_sink;
        g_soc.audio_ctx = &cap;

        in.faders[0] = in.faders[1] = in.faders[2] = in.faders[3] = 0.72f;
        in.buttons = 0U;
        in.usb_vbus = true;
        sp1_board_apply_inputs(&g_soc, &in);
        nrf_reset(&g_soc, vtor, (1U << 20));
        run_ms(&g_soc, 1500U);

        /* Start MP3 playback (FN + PLAY) — dry 4-way LR4 pitch verification inside clean [60..240 ms] window */
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = SP1_BTN_FN | SP1_BTN_PLAY; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 100U);
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = 0U; sp1_board_apply_inputs(&g_soc, &in);
        run_ms(&g_soc, 80U);

        cap.frames = 0U; cap.sum_sq = 0.0; cap.peak = 0.0f; cap.nan_count = 0U;
        run_ms(&g_soc, 160U);
        double dry_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        size_t zc = 0U;
        size_t n_cap = cap.frames < cap.cap ? cap.frames : cap.cap;
        uint32_t dry_replay_und = count_i2s_replay_underruns(cap.pcm, n_cap);
        for (size_t i = 1U; i < n_cap; i++) {
            int16_t prev = cap.pcm[(i - 1U) * 2U];
            int16_t cur  = cap.pcm[i * 2U];
            if ((prev < 0 && cur >= 0) || (prev >= 0 && cur < 0)) zc++;
        }
        double est_hz = (n_cap > 0U) ? ((double)zc * 48000.0) / (2.0 * (double)n_cap) : 0.0;
        uint8_t dry_dsp_avg = g_soc.usbd_hid_last_in[30];
        uint8_t dry_dsp_pk  = g_soc.usbd_hid_last_in[31];

        /* Now enable 4-stage Phaser (FN + T3) and hold T2 (pre-fader Varispeed Echo send) */
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = SP1_BTN_FN | SP1_BTN_T3; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 100U);
        in.buttons = SP1_BTN_FN; sp1_board_apply_inputs(&g_soc, &in); run_ms(&g_soc, 60U);
        in.buttons = SP1_BTN_T2; sp1_board_apply_inputs(&g_soc, &in);
        cap.frames = 0U; cap.sum_sq = 0.0; cap.peak = 0.0f; cap.nan_count = 0U;
        run_ms(&g_soc, 800U);
        double fx_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
        size_t fx_cap = cap.frames < cap.cap ? cap.frames : cap.cap;
        uint32_t fx_replay_und = count_i2s_replay_underruns(cap.pcm, fx_cap);
        uint32_t replay_und = dry_replay_und + fx_replay_und;
        uint8_t fx_dsp_avg = g_soc.usbd_hid_last_in[30];
        uint8_t fx_dsp_pk  = g_soc.usbd_hid_last_in[31];
        uint8_t hid_magic  = g_soc.usbd_hid_last_in[0];
        in.buttons = 0U; sp1_board_apply_inputs(&g_soc, &in);

        printf("  [M1 FAT32 MP3 44.1k->48k] dry_rms=%.4f (%.1f dBFS) pitch=%.1f Hz dsp_isr=%u%%/%u%% | LR4+Echo+Phaser: rms=%.4f (%.1f dBFS) dsp_isr=%u%%/%u%% replay_und=%u (hid=0x%02X) nan=%zu halt=%u undef=%u\n",
               dry_rms, dry_rms > 1e-9 ? 20.0 * log10(dry_rms) : -120.0,
               est_hz, dry_dsp_avg, dry_dsp_pk,
               fx_rms, fx_rms > 1e-9 ? 20.0 * log10(fx_rms) : -120.0,
               fx_dsp_avg, fx_dsp_pk, replay_und, hid_magic,
               cap.nan_count, g_soc.cpu.halt_reason, g_soc.cpu.undef_count);

        if (g_soc.cpu.halt_reason != CM4_HALT_NONE || g_soc.cpu.undef_count != 0U ||
            cap.nan_count > 0U || dry_rms < 0.02 || fx_rms < 0.02 ||
            est_hz < 980.0 || est_hz > 1020.0 || replay_und != 0U ||
            hid_magic != 0x51U || fx_dsp_avg > 45U || fx_dsp_pk > 75U) {
            print_diag_log(&g_soc);
            fprintf(stderr, "FAIL: M1 FAT32 MP3 + LR4/Echo/Phaser check failed (rms=%.4f hz=%.1f replay_und=%u dsp=%u%%/%u%%)\n",
                    dry_rms, est_hz, replay_und, fx_dsp_avg, fx_dsp_pk);
            fails++;
        }
        free(cap.pcm);
        free(mp3_disk);
    }

    return fails;
}

typedef struct {
    bool     usb_tone;
    uint32_t tone_phase_idx;
    uint64_t last_tot;
    uint64_t last_slp;
    uint64_t prev_cycles;
    uint64_t win_dt;
    uint64_t win_ds;
    uint32_t win_ticks;
    uint32_t total_quanta;
    bool     has_win;
    double   cpu_win_min;
    double   cpu_win_max;
    bool     has_ss_win;
    double   cpu_ss_min;
    double   cpu_ss_max;
    bool     has_sram;
    uint32_t sram_min;
    uint32_t sram_max;
    uint32_t last_sram;
    uint32_t sram_downs;
    uint32_t leds_nonzero_frames;
    uint32_t usb_in_frames;
} probe_state_t;

static void probe_step_quanta(nrf52840_t *s, probe_state_t *ps, uint32_t quanta) {
    int16_t tone_buf[128 * 2];
    for (uint32_t q = 0U; q < quanta && s->cpu.halt_reason == CM4_HALT_NONE; q++) {
        if (ps->usb_tone && (s->usbh_has_uac_out || s->usbh_has_uac1) && (s->usbd_epouten & (1U << 8))) {
            for (uint32_t i = 0U; i < 128U; i++) {
                float t = (float)ps->tone_phase_idx / 48000.0f;
                int16_t v = (int16_t)(0.25f * sinf(6.283185307f * 440.0f * t) * 32767.0f);
                tone_buf[i * 2U + 0U] = v;
                tone_buf[i * 2U + 1U] = v;
                ps->tone_phase_idx = (ps->tone_phase_idx + 1U) % 48000U;
            }
            ps->usb_in_frames += nrf_push_usb_audio_i16(s, tone_buf, 128U);
        }

        nrf_run_cycles(s, 170667U);
        ps->total_quanta++;

        uint64_t tot = s->cpu.cycles;
        uint64_t slp = s->sleep_cycles;
        uint64_t dt = (tot >= ps->last_tot) ? (tot - ps->last_tot) : tot;
        uint64_t ds = (slp >= ps->last_slp) ? (slp - ps->last_slp) : slp;
        if (ds > dt) ds = dt;
        ps->last_tot = tot;
        ps->last_slp = slp;

        ps->win_dt += dt;
        ps->win_ds += ds;
        ps->win_ticks++;
        if (ps->win_ticks >= 64U) {
            double pct = (ps->win_dt > 0ULL)
                ? (100.0 * (double)(ps->win_dt - ps->win_ds) / (double)ps->win_dt)
                : 0.0;
            if (!ps->has_win || pct < ps->cpu_win_min) ps->cpu_win_min = pct;
            if (!ps->has_win || pct > ps->cpu_win_max) ps->cpu_win_max = pct;
            ps->has_win = true;
            if (ps->total_quanta >= 256U) { /* past initial ~682 ms boot transient */
                if (!ps->has_ss_win || pct < ps->cpu_ss_min) ps->cpu_ss_min = pct;
                if (!ps->has_ss_win || pct > ps->cpu_ss_max) ps->cpu_ss_max = pct;
                ps->has_ss_win = true;
            }
            ps->win_dt = 0ULL;
            ps->win_ds = 0ULL;
            ps->win_ticks = 0U;
        }

        uint32_t sram = nrf_get_sram_touched_bytes(s);
        if (!ps->has_sram) {
            ps->sram_min = sram;
            ps->sram_max = sram;
            ps->last_sram = sram;
            ps->has_sram = true;
        } else {
            if (sram < ps->last_sram && tot >= ps->prev_cycles) {
                ps->sram_downs++;
            }
            if (sram < ps->sram_min) ps->sram_min = sram;
            if (sram > ps->sram_max) ps->sram_max = sram;
            ps->last_sram = sram;
        }
        ps->prev_cycles = tot;

        uint8_t leds[8];
        sp1_board_get_leds(s, leds);
        for (int i = 0; i < 8; i++) {
            if (leds[i] > 0U) { ps->leds_nonzero_frames++; break; }
        }
    }
}

static uint32_t ms_to_quanta(uint32_t ms) {
    uint32_t q = (ms * 3U + 7U) / 8U;
    return q ? q : 1U;
}

static bool streq_ci(const char *a, const char *b) {
    while (*a && *b) {
        if (toupper((unsigned char)*a) != toupper((unsigned char)*b)) return false;
        a++; b++;
    }
    return *a == '\0' && *b == '\0';
}

static uint32_t parse_key_token(const char *tok) {
    char buf[32];
    size_t n = 0U;
    while (tok[n] && n + 1U < sizeof(buf)) {
        buf[n] = tok[n];
        n++;
    }
    buf[n] = '\0';
    uint32_t mask = 0U;
    char *p = buf;
    while (p && *p) {
        char *plus = strchr(p, '+');
        if (plus) *plus = '\0';
        while (*p == ' ' || *p == '\t') p++;
        size_t len = strlen(p);
        while (len > 0U && (p[len - 1U] == ' ' || p[len - 1U] == '\t')) p[--len] = '\0';
        if (streq_ci(p, "PLAY")) mask |= SP1_BTN_PLAY;
        else if (streq_ci(p, "T1") || streq_ci(p, "A")) mask |= SP1_BTN_T1;
        else if (streq_ci(p, "T2") || streq_ci(p, "S")) mask |= SP1_BTN_T2;
        else if (streq_ci(p, "T3") || streq_ci(p, "D")) mask |= SP1_BTN_T3;
        else if (streq_ci(p, "T4") || streq_ci(p, "F")) mask |= SP1_BTN_T4;
        else if (streq_ci(p, "FWD")) mask |= SP1_BTN_FWD;
        else if (streq_ci(p, "RWD")) mask |= SP1_BTN_RWD;
        else if (streq_ci(p, "FN")) mask |= SP1_BTN_FN;
        else if (streq_ci(p, "VOL+") || streq_ci(p, "VOL_UP") || streq_ci(p, "VOLUP")) mask |= SP1_BTN_VOL_UP;
        else if (streq_ci(p, "VOL-") || streq_ci(p, "VOL_DOWN") || streq_ci(p, "VOLDOWN")) mask |= SP1_BTN_VOL_DOWN;
        p = plus ? (plus + 1) : NULL;
    }
    return mask;
}

static int probe_binary(const char *path, uint32_t ms, bool power_fn, const char *keys_arg,
                        const char *boot_keys_arg, bool fat32_demo,
                        bool usb_tone, bool usb_vbus, bool window_stats) {
    (void)window_stats;
    printf("=== Probing firmware: %s (%u ms, usb=%u, power_fn=%u, usb_tone=%u, keys=%s, boot_keys=%s) ===\n",
           path, ms, usb_vbus ? 1U : 0U, power_fn ? 1U : 0U, usb_tone ? 1U : 0U,
           keys_arg ? keys_arg : "none", boot_keys_arg ? boot_keys_arg : "none");
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    uint32_t vtor = NRF_APP_BASE;
    if (!load_hex_or_bin(&g_soc, path, &vtor)) {
        fprintf(stderr, "  FAIL: could not load %s\n", path);
        return 1;
    }
    emu_rw_disk_t *demo_disk = NULL;
    if (fat32_demo) {
        demo_disk = (emu_rw_disk_t *)calloc(1U, sizeof(*demo_disk));
        if (demo_disk) {
            emu_build_demo_fat32(demo_disk);
            nrf_attach_emmc_rw(&g_soc, emu_rw_read512, emu_rw_write512, demo_disk, demo_disk->total_blocks);
        }
    } else {
        nrf_attach_emmc(&g_soc, nrf_emmc_default_read512_cb, &g_soc, 7733248U);
    }
    printf("  Loaded vtor=0x%08X init_SP=0x%08X reset_PC=0x%08X\n",
           vtor,
           g_soc.flash[vtor] | (g_soc.flash[vtor+1]<<8) | (g_soc.flash[vtor+2]<<16) | (g_soc.flash[vtor+3]<<24),
           g_soc.flash[vtor+4] | (g_soc.flash[vtor+5]<<8) | (g_soc.flash[vtor+6]<<16) | (g_soc.flash[vtor+7]<<24));

    wav_cap_t cap;
    memset(&cap, 0, sizeof(cap));
    g_soc.audio_cb = audio_sink;
    g_soc.audio_ctx = &cap;

    uint32_t boot_mask = boot_keys_arg ? parse_key_token(boot_keys_arg) : 0U;
    /* Convenience aliases matching CLI examples: --keys FN,VOL_DOWN or --power-fn --keys VOL_DOWN */
    if (boot_mask == 0U && keys_arg) {
        if (streq_ci(keys_arg, "FN,VOL_DOWN") || streq_ci(keys_arg, "FN+VOL_DOWN") ||
            (power_fn && (streq_ci(keys_arg, "VOL_DOWN") || streq_ci(keys_arg, "VOL-")))) {
            boot_mask = SP1_BTN_FN | SP1_BTN_VOL_DOWN;
            keys_arg = NULL;
            power_fn = false;
        }
    }

    sp1_inputs_t in = {
        .faders = { 0.72f, 0.72f, 0.72f, 0.72f },
        .buttons = boot_mask,
        .vbat_mv = 3920,
        .hp_plugged = false,
        .usb_vbus = usb_vbus
    };
    sp1_board_apply_inputs(&g_soc, &in);
    nrf_reset(&g_soc, vtor, usb_vbus ? (1U << 20) : (1U << 16));

    probe_state_t ps;
    memset(&ps, 0, sizeof(ps));
    ps.usb_tone = usb_tone;

    double t0 = now_sec();
    uint32_t total_q = ms_to_quanta(ms);
    uint32_t used_q = 0U;

    if (boot_mask != 0U) {
        uint32_t q_b = ms_to_quanta(150U);
        probe_step_quanta(&g_soc, &ps, q_b);
        in.buttons = 0U;
        sp1_board_apply_inputs(&g_soc, &in);
        used_q += q_b;
    }

    if (power_fn) {
        uint32_t q_pre = ms_to_quanta(200U);
        uint32_t q_fn  = ms_to_quanta(1600U);
        uint32_t q_rel = ms_to_quanta(400U);
        probe_step_quanta(&g_soc, &ps, q_pre);
        in.buttons = SP1_BTN_FN;
        sp1_board_apply_inputs(&g_soc, &in);
        probe_step_quanta(&g_soc, &ps, q_fn);
        in.buttons = 0U;
        sp1_board_apply_inputs(&g_soc, &in);
        probe_step_quanta(&g_soc, &ps, q_rel);
        used_q += q_pre + q_fn + q_rel;
    } else if (keys_arg && keys_arg[0]) {
        uint32_t q_boot = ms_to_quanta((ms > 1500U) ? 1300U : (ms / 2U));
        probe_step_quanta(&g_soc, &ps, q_boot);
        used_q += q_boot;
    }

    if (keys_arg && keys_arg[0]) {
        char kbuf[256];
        strncpy(kbuf, keys_arg, sizeof(kbuf) - 1U);
        kbuf[sizeof(kbuf) - 1U] = '\0';
        char *kp = kbuf;
        while (kp && *kp) {
            char *comma = strchr(kp, ',');
            if (comma) *comma = '\0';
            uint32_t bmask = parse_key_token(kp);
            if (bmask != 0U) {
                if ((bmask & SP1_BTN_FN) != 0U && (bmask & ~SP1_BTN_FN) != 0U) {
                    uint32_t q_fn   = ms_to_quanta(60U);
                    uint32_t q_hold = ms_to_quanta(100U);
                    uint32_t q_rel  = ms_to_quanta(60U);
                    uint32_t q_gap  = ms_to_quanta(160U);
                    in.buttons = SP1_BTN_FN;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_fn);
                    in.buttons = bmask;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_hold);
                    in.buttons = SP1_BTN_FN;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_rel);
                    in.buttons = 0U;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_gap);
                    used_q += q_fn + q_hold + q_rel + q_gap;
                } else {
                    uint32_t q_hold = ms_to_quanta(120U);
                    uint32_t q_gap  = ms_to_quanta(160U);
                    in.buttons = bmask;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_hold);
                    in.buttons = 0U;
                    sp1_board_apply_inputs(&g_soc, &in);
                    probe_step_quanta(&g_soc, &ps, q_gap);
                    used_q += q_hold + q_gap;
                }
            }
            kp = comma ? (comma + 1) : NULL;
        }
    }

    if (used_q < total_q) {
        probe_step_quanta(&g_soc, &ps, total_q - used_q);
    } else if (power_fn || (keys_arg && keys_arg[0])) {
        probe_step_quanta(&g_soc, &ps, ms_to_quanta(300U));
    }

    if (!ps.has_win && ps.win_dt > 0ULL) {
        double pct = 100.0 * (double)(ps.win_dt - ps.win_ds) / (double)ps.win_dt;
        ps.cpu_win_min = pct;
        ps.cpu_win_max = pct;
    }
    if (!ps.has_ss_win) {
        ps.cpu_ss_min = ps.cpu_win_min;
        ps.cpu_ss_max = ps.cpu_win_max;
    }

    double wall = now_sec() - t0;
    double i2s_rms = cap.frames ? sqrt(cap.sum_sq / (double)cap.frames) : 0.0;
    double i2s_pk  = (double)cap.peak;
    uint32_t uac_out = (g_soc.usbh_has_uac_out || g_soc.usbh_has_uac1) ? 1U : 0U;
    uint32_t uac_ch  = uac_out ? g_soc.usbh_uac_out_ch : (g_soc.usbh_has_uac_in ? g_soc.usbh_uac_in_ch : 0U);
    uint8_t leds[8];
    sp1_board_get_leds(&g_soc, leds);

    printf("  Summary: halt=%u undef=%u unmap_r=%u unmap_w=%u pc=0x%08X insns=%llu wall=%.3fs\n",
           g_soc.cpu.halt_reason, g_soc.cpu.undef_count, g_soc.unmapped_reads, g_soc.unmapped_writes,
           g_soc.cpu.r[15], (unsigned long long)g_soc.cpu.insn_count, wall);
    printf("  Telemetry: cpu_win_min=%.1f%% cpu_win_max=%.1f%% cpu_ss=[%.1f%%..%.1f%%] sram_min=%u sram_max=%u sram_downs=%u\n",
           ps.cpu_win_min, ps.cpu_win_max, ps.cpu_ss_min, ps.cpu_ss_max,
           ps.sram_min, ps.sram_max, ps.sram_downs);
    printf("  USB: usbh_state=%u vid:pid=%04X:%04X bcd=0x%04X max_power_ma=%u usbd_msc=%u msc_tur_ok=%u msc_last_lba=%u msc_read_ok=%u uac_out=%u uac2=%u uac_ch=%u uac_in=%u isoin_pkts=%u isoout_pkts=%u cdc=%u epout_en=0x%03X usb_in_frames=%u\n",
           g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid, g_soc.usbh_bcd, g_soc.usbh_max_power_ma,
           g_soc.usbh_has_msc, g_soc.usbh_msc_tur_ok, g_soc.usbh_msc_last_lba, g_soc.usbh_msc_read_ok,
           uac_out, g_soc.usbh_uac_is_uac2,
           uac_ch, g_soc.usbh_has_uac_in, g_soc.usbh_isoin_packets, g_soc.usbh_iso_packets,
           g_soc.usbh_has_cdc, g_soc.usbd_epouten, ps.usb_in_frames);
    if (g_soc.usbh_has_cdc && g_soc.usbh_state == 7U) {
        static const uint8_t spq1_hello[24] = {
            'S','P','Q','1', 1,0, 1, 0,
            0,0,0,0,0,0,0,0,0,0,0,0,0,0,
            0x36, 0x8F /* CRC16-CCITT placeholder check */
        };
        uint16_t crc = 0xFFFFU;
        uint8_t pkt[24];
        memcpy(pkt, spq1_hello, 24);
        for (uint32_t i = 0; i < 22U; i++) {
            crc ^= (uint16_t)pkt[i] << 8;
            for (int b = 0; b < 8; b++) crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
        }
        pkt[22] = (uint8_t)(crc & 0xFFU);
        pkt[23] = (uint8_t)(crc >> 8);
        nrf_push_usbd_cdc_rx(&g_soc, pkt, 24U);
        run_ms(&g_soc, 200U);
        uint32_t rx_n = 0U;
        uint8_t rx_head[16];
        int cb;
        while ((cb = nrf_pop_usbd_cdc_byte(&g_soc)) >= 0) {
            if (rx_n < sizeof(rx_head)) rx_head[rx_n] = (uint8_t)cb;
            rx_n++;
        }
        printf("  CDC: ep_in=%u ep_out=%u tx_total=%u spq1_rx_bytes=%u",
               g_soc.usbh_cdc_in_ep, g_soc.usbh_cdc_out_ep, g_soc.usbd_cdc_tx_total, rx_n);
        if (rx_n > 0U) {
            printf(" head=");
            for (uint32_t i = 0; i < rx_n && i < 8U; i++) printf("%02X", rx_head[i]);
        }
        printf("\n");
    }
    printf("  Audio/IO: i2s_run=%u i2s_blk=%u i2s_rms=%.5f (%.1f dBFS) i2s_pk=%.5f midi_bytes=%u usbd_midi=%u cs42_wr=%u tas_wr=%u\n",
           g_soc.i2s_running, g_soc.i2s_blocks_sent, i2s_rms,
           i2s_rms > 1e-9 ? 20.0 * log10(i2s_rms) : -120.0,
           i2s_pk, g_soc.midi_tx_total, g_soc.usbd_midi_tx_total, g_soc.cs42.write_count, g_soc.tas.write_count);
    printf("  Storage/LEDs: emmc_rd=%u emmc_wr=%u gpregret=0x%02X/0x%02X leds_nonzero_frames=%u TRK=[%3u %3u %3u %3u] SIDE=[%3u %3u %3u %3u]\n",
           g_soc.emmc_blocks_read, g_soc.emmc_blocks_written, g_soc.gpregret, g_soc.gpregret2,
           ps.leds_nonzero_frames,
           leds[0], leds[1], leds[2], leds[3], leds[4], leds[5], leds[6], leds[7]);
    if (g_soc.cpu.undef_count > 0U || g_soc.unmapped_reads > 0U || g_soc.unmapped_writes > 0U) {
        printf("  Faults: last_undef=0x%08X(%04X/%04X) last_unmap=0x%08X\n",
               g_soc.cpu.last_undef_pc, g_soc.cpu.last_undef_hw1, g_soc.cpu.last_undef_hw2,
               g_soc.last_unmapped_addr);
    }
    if (g_soc.midi_tx_total > 0U || g_soc.usbd_midi_tx_total > 0U) {
        printf("  MIDI sample: ");
        int b, n = 0;
        while ((b = nrf_pop_midi_byte(&g_soc)) >= 0 && n < 16) { printf("%02X ", b); n++; }
        if (n == 0) {
            while ((b = nrf_pop_usbd_midi_byte(&g_soc)) >= 0 && n < 16) { printf("%02X ", b); n++; }
        }
        printf("\n");
    }
    if (demo_disk) free(demo_disk);
    return (g_soc.cpu.halt_reason == CM4_HALT_UNDEF) ? 1 : 0;
}

int main(int argc, char **argv) {
    if (argc >= 3 && strcmp(argv[1], "--probe") == 0) {
        const char *bin_path = argv[2];
        uint32_t ms = 1200U;
        bool power_fn = false;
        const char *keys_arg = NULL;
        const char *boot_keys_arg = NULL;
        bool fat32_demo = false;
        bool usb_tone = false;
        bool usb_vbus = true;
        bool window_stats = false;
        for (int i = 3; i < argc; i++) {
            if (strcmp(argv[i], "--power-fn") == 0) {
                power_fn = true;
            } else if (strcmp(argv[i], "--fat32-demo") == 0) {
                fat32_demo = true;
            } else if (strcmp(argv[i], "--usb-tone") == 0) {
                usb_tone = true;
            } else if (strcmp(argv[i], "--no-usb") == 0) {
                usb_vbus = false;
            } else if (strcmp(argv[i], "--window-stats") == 0) {
                window_stats = true;
            } else if (strcmp(argv[i], "--keys") == 0 && i + 1 < argc) {
                keys_arg = argv[++i];
            } else if (strncmp(argv[i], "--keys=", 7) == 0) {
                keys_arg = argv[i] + 7;
            } else if (strcmp(argv[i], "--boot-keys") == 0 && i + 1 < argc) {
                boot_keys_arg = argv[++i];
            } else if (strncmp(argv[i], "--boot-keys=", 12) == 0) {
                boot_keys_arg = argv[i] + 12;
            } else if (isdigit((unsigned char)argv[i][0])) {
                ms = (uint32_t)atoi(argv[i]);
            }
        }
        return probe_binary(bin_path, ms, power_fn, keys_arg, boot_keys_arg, fat32_demo, usb_tone, usb_vbus, window_stats);
    }
    const char *bin = (argc >= 2) ? argv[1] : "build/arm/dub_special.bin";
    const char *wav = (argc >= 3) ? argv[2] : "build/host/emu_m1_siren.wav";
    return run_dub_special_suite(bin, wav);
}
