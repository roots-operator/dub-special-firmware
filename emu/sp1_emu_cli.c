/*
 * sp1_emu_cli — Headless Native Proof Harness & Benchmark for SP-1 Silicon Emulator
 * Strictly standalone (reads firmware .bin/.hex read-only).
 *
 * SPDX-License-Identifier: MIT
 */

#include "sp1_board.h"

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
            for (uint32_t j = i; j < NRF_SRAM_SIZE && shown < 220; j++) {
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
    printf("  [CM4 SIMD Regression] QADD/QDADD/QSUB/QDSUB/SSUB16/QSUB16/SEL/GE: %s\n",
           fails == 0 ? "PASS" : "FAIL");
    return fails;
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
                        bool usb_tone, bool usb_vbus, bool window_stats) {
    (void)window_stats;
    printf("=== Probing firmware: %s (%u ms, usb=%u, power_fn=%u, usb_tone=%u, keys=%s) ===\n",
           path, ms, usb_vbus ? 1U : 0U, power_fn ? 1U : 0U, usb_tone ? 1U : 0U,
           keys_arg ? keys_arg : "none");
    nrf_init(&g_soc);
    g_soc.cpu.on_undef = on_undef_log;
    uint32_t vtor = NRF_APP_BASE;
    if (!load_hex_or_bin(&g_soc, path, &vtor)) {
        fprintf(stderr, "  FAIL: could not load %s\n", path);
        return 1;
    }
    nrf_attach_emmc(&g_soc, nrf_emmc_default_read512_cb, &g_soc, 7733248U);
    printf("  Loaded vtor=0x%08X init_SP=0x%08X reset_PC=0x%08X\n",
           vtor,
           g_soc.flash[vtor] | (g_soc.flash[vtor+1]<<8) | (g_soc.flash[vtor+2]<<16) | (g_soc.flash[vtor+3]<<24),
           g_soc.flash[vtor+4] | (g_soc.flash[vtor+5]<<8) | (g_soc.flash[vtor+6]<<16) | (g_soc.flash[vtor+7]<<24));

    wav_cap_t cap;
    memset(&cap, 0, sizeof(cap));
    g_soc.audio_cb = audio_sink;
    g_soc.audio_ctx = &cap;

    sp1_inputs_t in = {
        .faders = { 0.72f, 0.72f, 0.72f, 0.72f },
        .buttons = 0,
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
        uint32_t q_boot = ms_to_quanta((ms > 1200U) ? 1000U : (ms / 2U));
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
    printf("  USB: usbh_state=%u vid:pid=%04X:%04X uac_out=%u uac2=%u uac_ch=%u uac_in=%u isoin_pkts=%u isoout_pkts=%u cdc=%u epout_en=0x%03X usb_in_frames=%u\n",
           g_soc.usbh_state, g_soc.usbh_vid, g_soc.usbh_pid, uac_out, g_soc.usbh_uac_is_uac2,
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
    return (g_soc.cpu.halt_reason == CM4_HALT_UNDEF) ? 1 : 0;
}

int main(int argc, char **argv) {
    if (argc >= 3 && strcmp(argv[1], "--probe") == 0) {
        const char *bin_path = argv[2];
        uint32_t ms = 1200U;
        bool power_fn = false;
        const char *keys_arg = NULL;
        bool usb_tone = false;
        bool usb_vbus = true;
        bool window_stats = false;
        for (int i = 3; i < argc; i++) {
            if (strcmp(argv[i], "--power-fn") == 0) {
                power_fn = true;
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
            } else if (isdigit((unsigned char)argv[i][0])) {
                ms = (uint32_t)atoi(argv[i]);
            }
        }
        return probe_binary(bin_path, ms, power_fn, keys_arg, usb_tone, usb_vbus, window_stats);
    }
    const char *bin = (argc >= 2) ? argv[1] : "build/arm/dub_special.bin";
    const char *wav = (argc >= 3) ? argv[2] : "build/host/emu_m1_siren.wav";
    return run_dub_special_suite(bin, wav);
}
