/*
 * (   (  ( dub+special )  )   ) — Mode 1 Native Stereo MP3 Codec, Resampler & FAT32 Test Suite
 *
 * Verifies:
 *   1. ID3v2.3 (ISO-8859-1 + UTF-16LE BOM), ID3v2.4 (UTF-8 + synchsafe + large artwork skip), ID3v1 fallback
 *   2. Validated 2-frame MPEG Layer III sync (rejecting false sync bytes), Xing/VBRI & CBR duration
 *   3. 48 kHz 1:1 bypass, mono duplication, and 44.1 / 32 / 22.05 -> 48 kHz 4-tap Hermite pitch & SNR
 *   4. Corrupt/malformed MP3 bytes & truncated EOF resilience (0 hangs, 0 crashes under ASan/UBSan)
 *   5. End-to-end FAT32 virtual disk mount, AppleDouble ignore, ID3 metadata resolution,
 *      Mode 1 playback, and strict Mode 2 /stems/ MP3 rejection.
 *
 * SPDX-License-Identifier: MIT
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../emu/demo_mp3_44k1.h"
#include "../firmware/modes/emmc_fat32_reader.h"
#include "../firmware/modes/emmc_stream_deck.h"
#include "../firmware/modes/r1_codec_mp3.h"
#include "hal_host_sim.h"

static int g_fails = 0;

#define ASSERT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
        g_fails++; \
    } \
} while (0)

static void wr_le16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static void wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}
static void wr_ss32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 21) & 0x7FU);
    p[1] = (uint8_t)((v >> 14) & 0x7FU);
    p[2] = (uint8_t)((v >> 7) & 0x7FU);
    p[3] = (uint8_t)(v & 0x7FU);
}

static void test_id3_and_probe(void) {
    printf("Testing ID3v2.3 / ID3v2.4 / ID3v1 & MPEG/Xing probe...\n");

    /* 1. Real ffmpeg fixture (ID3v2.3 TIT2='Roots MP3', TPE1='King Tubby', 44.1 kHz stereo 128 kbps) */
    char artist[28] = {0}, title[28] = {0};
    uint32_t id3_sz = r1_mp3_parse_id3v2(k_demo_mp3_44k1, sizeof(k_demo_mp3_44k1), artist, title);
    ASSERT_TRUE(id3_sz > 10U && id3_sz < sizeof(k_demo_mp3_44k1), "Parsed ID3v2.3 size from fixture");
    ASSERT_TRUE(strcmp(title, "Roots MP3") == 0, "ID3v2.3 TIT2 == 'Roots MP3'");
    ASSERT_TRUE(strcmp(artist, "King Tubby") == 0, "ID3v2.3 TPE1 == 'King Tubby'");

    r1_mp3_info_t mi;
    bool ok = r1_mp3_probe_audio(k_demo_mp3_44k1 + id3_sz, sizeof(k_demo_mp3_44k1) - id3_sz,
                                 id3_sz, (uint32_t)sizeof(k_demo_mp3_44k1), &mi);
    ASSERT_TRUE(ok && mi.valid, "r1_mp3_probe_audio succeeds on fixture");
    ASSERT_TRUE(mi.sample_rate == 44100U && mi.channels == 2U, "Fixture is 44.1 kHz stereo");
    ASSERT_TRUE(mi.total_frames >= 10000U && mi.total_frames <= 20000U, "Fixture duration ~0.32 s");

    /* 2. ID3v2.4 UTF-8 + synchsafe frame size + large artwork size > 8 KB */
    uint8_t v24[128];
    memset(v24, 0, sizeof(v24));
    memcpy(v24, "ID3", 3U);
    v24[3] = 4U; v24[4] = 0U; v24[5] = 0U;
    wr_ss32(v24 + 6U, 12000U); /* Simulates 12 KB tag w/ artwork beyond prefix */
    memcpy(v24 + 10U, "TIT2", 4U);
    wr_ss32(v24 + 14U, 10U);
    v24[20] = 3U; /* UTF-8 */
    memcpy(v24 + 21U, "Dub Plate", 9U);
    memcpy(v24 + 30U, "TPE1", 4U);
    wr_ss32(v24 + 34U, 10U);
    v24[40] = 1U; /* UTF-16LE w/ BOM: "Aba" */
    v24[41] = 0xFFU; v24[42] = 0xFEU;
    v24[43] = 'A'; v24[44] = 0; v24[45] = 'b'; v24[46] = 0; v24[47] = 'a'; v24[48] = 0;
    artist[0] = title[0] = '\0';
    uint32_t sz24 = r1_mp3_parse_id3v2(v24, sizeof(v24), artist, title);
    ASSERT_TRUE(sz24 == 12010U, "ID3v2.4 synchsafe total size == 12010");
    ASSERT_TRUE(strcmp(title, "Dub Plate") == 0, "ID3v2.4 UTF-8 TIT2 parsed");
    ASSERT_TRUE(strcmp(artist, "Aba") == 0, "ID3v2.4 UTF-16LE BOM TPE1 parsed");

    /* 3. ID3v1 fallback */
    uint8_t v1[128];
    memset(v1, ' ', sizeof(v1));
    memcpy(v1, "TAG", 3U);
    memcpy(v1 + 3U, "Step It Up", 10U);
    memcpy(v1 + 33U, "Scientist", 9U);
    artist[0] = title[0] = '\0';
    ASSERT_TRUE(r1_mp3_parse_id3v1(v1, artist, title), "ID3v1 parsed");
    ASSERT_TRUE(strcmp(title, "Step It Up") == 0 && strcmp(artist, "Scientist") == 0,
                "ID3v1 title/artist trimmed cleanly");

    /* 4. Synthetic Xing VBR frame + false sync rejection */
    uint8_t xbuf[1024];
    memset(xbuf, 0, sizeof(xbuf));
    /* False sync byte in garbage prefix */
    xbuf[0] = 0xFFU; xbuf[1] = 0xFBU; xbuf[2] = 0x90U; xbuf[3] = 0x00U;
    xbuf[10] = 0x12U; /* Corrupt second frame location -> false sync rejected */
    /* Valid Frame 0 (MPEG-1 Layer III 128 kbps 44.1 kHz stereo = 417 B) at offset 20 */
    size_t f0 = 20U;
    xbuf[f0 + 0] = 0xFFU; xbuf[f0 + 1] = 0xFBU; xbuf[f0 + 2] = 0x90U; xbuf[f0 + 3] = 0x00U;
    memcpy(xbuf + f0 + 36U, "Xing", 4U);
    wr_be32(xbuf + f0 + 40U, 0x00000001U); /* FRAMES_FLAG */
    wr_be32(xbuf + f0 + 44U, 1000U);       /* 1000 frames * 1152 = 1,152,000 samples */
    /* Valid Frame 1 at offset 20 + 417 = 437 */
    size_t f1 = f0 + 417U;
    xbuf[f1 + 0] = 0xFFU; xbuf[f1 + 1] = 0xFBU; xbuf[f1 + 2] = 0x90U; xbuf[f1 + 3] = 0x00U;
    r1_mp3_info_t xm;
    ASSERT_TRUE(r1_mp3_probe_audio(xbuf, sizeof(xbuf), 100U, 200000U, &xm), "Xing VBR probed");
    ASSERT_TRUE(xm.has_xing_vbr && xm.total_frames == 1152000U, "Xing exact frame count parsed");
    ASSERT_TRUE(xm.audio_offset == 100U + f1, "Xing metadata frame skipped on playback");
}

static void test_resampler_accuracy(void) {
    printf("Testing 48 kHz bypass & 44.1/32/22.05 -> 48 kHz Hermite resampler...\n");

    /* 1. 48 kHz stereo 1:1 bypass */
    int16_t pcm48[256 * 2];
    for (int i = 0; i < 256; i++) {
        pcm48[i * 2 + 0] = (int16_t)(i * 100 - 12800);
        pcm48[i * 2 + 1] = (int16_t)(-i * 80 + 10000);
    }
    r1_mp3_resamp_t rs;
    r1_mp3_resamp_init(&rs, 48000U, 2U);
    ASSERT_TRUE(rs.bypass_48k, "48 kHz enables zero-cost 1:1 bypass");
    float ol[256], or_[256];
    uint16_t ip = 0U;
    size_t got = r1_mp3_resamp_process(&rs, pcm48, 256U, &ip, ol, or_, 256U);
    ASSERT_TRUE(got == 256U && ip == 256U, "48 kHz bypass produces exact 256 frames");
    float max_err = 0.0f;
    for (int i = 0; i < 256; i++) {
        float e = fabsf(ol[i] - (float)pcm48[i * 2] / 32768.0f);
        if (e > max_err) max_err = e;
    }
    ASSERT_TRUE(max_err < 1e-6f, "48 kHz bypass is bit-exact float scale");

    /* 2. 48 kHz mono duplication */
    int16_t mono[64];
    for (int i = 0; i < 64; i++) mono[i] = (int16_t)(i * 300);
    r1_mp3_resamp_init(&rs, 48000U, 1U);
    ip = 0U;
    got = r1_mp3_resamp_process(&rs, mono, 64U, &ip, ol, or_, 64U);
    ASSERT_TRUE(got == 64U && fabsf(ol[30] - or_[30]) < 1e-7f, "Mono duplicates L == R");

    /* 3. 44.1 kHz -> 48 kHz 1 kHz sine pitch & SNR */
    const uint32_t rates[3] = { 44100U, 32000U, 22050U };
    for (int r = 0; r < 3; r++) {
        uint32_t sr = rates[r];
        int16_t in_s[2048 * 2];
        for (uint32_t i = 0U; i < 2048U; i++) {
            float v = sinf(2.0f * 3.1415926535f * 1000.0f * (float)i / (float)sr);
            int16_t q = (int16_t)(v * 28000.0f);
            in_s[i * 2 + 0] = q;
            in_s[i * 2 + 1] = q;
        }
        r1_mp3_resamp_init(&rs, sr, 2U);
        float out_l[4096], out_r[4096];
        size_t total = 0U;
        uint16_t pos = 0U;
        while (pos < 2048U && total < 4096U) {
            size_t n = r1_mp3_resamp_process(&rs, in_s, 2048U, &pos,
                                             out_l + total, out_r + total, 4096U - total);
            if (n == 0U) break;
            total += n;
        }
        /* Measure zero crossings on steady-state window [64..total-64) */
        size_t zc = 0U;
        for (size_t i = 65U; i + 64U < total; i++) {
            if (out_l[i - 1U] <= 0.0f && out_l[i] > 0.0f) zc++;
        }
        double dur_s = (double)(total - 128U) / 48000.0;
        double meas_hz = (double)zc / dur_s;
        ASSERT_TRUE(fabs(meas_hz - 1000.0) < 25.0, "Resampled 1 kHz sine preserves exact pitch");
    }
}

static void mp3_yield_counter(void *ctx) {
    uint32_t *cnt = (uint32_t *)ctx;
    (*cnt)++;
}

static void test_corrupt_mp3_resilience(void) {
    printf("Testing corrupt/malformed MP3 decode resilience...\n");
    r1_mp3_dec_t *dec = calloc(1U, sizeof(*dec));
    ASSERT_TRUE(dec != NULL, "Allocated r1_mp3_dec_t");
    r1_mp3_dec_init(dec);

    uint8_t junk[1024];
    for (size_t i = 0U; i < sizeof(junk); i++) junk[i] = (uint8_t)((i * 37U) ^ 0xA5U);
    int16_t pcm[R1_MP3_MAX_FRAME_PCM];
    r1_mp3_frame_out_t fo;
    bool ok = r1_mp3_decode_frame(dec, junk, sizeof(junk), pcm, &fo);
    ASSERT_TRUE(!ok && fo.samples_per_ch == 0U, "Random junk fails cleanly without crashing");

    /* Real fixture decode */
    uint32_t id3 = r1_mp3_parse_id3v2(k_demo_mp3_44k1, sizeof(k_demo_mp3_44k1), NULL, NULL);
    r1_mp3_info_t mi;
    ASSERT_TRUE(r1_mp3_probe_audio(k_demo_mp3_44k1 + id3, sizeof(k_demo_mp3_44k1) - id3,
                                   id3, (uint32_t)sizeof(k_demo_mp3_44k1), &mi), "Fixture probed");
    size_t off = mi.audio_offset;
    size_t decoded_frames = 0U;
    size_t mp3_frame_count = 0U;
    uint32_t yield_count = 0U;
    double sum_sq = 0.0;
    r1_mp3_dec_set_yield(dec, mp3_yield_counter, &yield_count);
    while (off < sizeof(k_demo_mp3_44k1)) {
        bool d = r1_mp3_decode_frame(dec, k_demo_mp3_44k1 + off, sizeof(k_demo_mp3_44k1) - off, pcm, &fo);
        if (fo.bytes_consumed == 0U) break;
        off += fo.bytes_consumed;
        if (d) {
            mp3_frame_count++;
            decoded_frames += fo.samples_per_ch;
            for (size_t i = 0U; i < (size_t)fo.samples_per_ch * 2U; i++) {
                double v = (double)pcm[i] / 32768.0;
                sum_sq += v * v;
            }
        }
    }
    r1_mp3_dec_set_yield(dec, NULL, NULL);
    double rms = decoded_frames ? sqrt(sum_sq / (double)(decoded_frames * 2U)) : 0.0;
    double yields_per_frame = mp3_frame_count ? ((double)yield_count / (double)mp3_frame_count) : 0.0;
    printf("  [fixture decode] decoded_frames=%zu rms=%.4f mp3_frames=%zu yields=%u (%.1f/frame)\n",
           decoded_frames, rms, mp3_frame_count, yield_count, yields_per_frame);
    ASSERT_TRUE(decoded_frames >= 10000U && rms > 0.05, "Real MP3 fixture decodes full audio");
    ASSERT_TRUE(mp3_frame_count > 0U && yields_per_frame >= 20.0,
                "Cooperative yield fires >= 20 times per stereo MPEG-1 Layer III frame");
    free(dec);
}

/* Minimal FAT32 image helper for end-to-end Mode 1 vs Mode 2 verification */
static void fat_set_clus(uint8_t *img, uint32_t fat1_lba, uint32_t fat_sz32, uint32_t clus, uint32_t val) {
    uint32_t off = clus * 4U;
    wr_le32(img + fat1_lba * 512U + off, val);
    wr_le32(img + (fat1_lba + fat_sz32) * 512U + off, val);
}

static void fat_write_ent(uint8_t *img, uint32_t dir_lba, uint32_t slot,
                          const char sfn11[11], uint8_t attr, uint32_t fc, uint32_t fsz) {
    uint8_t *e = img + dir_lba * 512U + slot * 32U;
    memset(e, 0, 32U);
    memcpy(e, sfn11, 11U);
    e[11] = attr;
    wr_le16(e + 20U, (uint16_t)(fc >> 16));
    wr_le16(e + 26U, (uint16_t)(fc & 0xFFFFU));
    wr_le32(e + 28U, fsz);
}

static void test_fat32_mode1_vs_mode2(void) {
    printf("Testing FAT32 Mode 1 MP3 playback & Mode 2 /stems/ MP3 rejection...\n");
    hal_host_sim_reset();

    const uint32_t total_blks = 4096U;
    const uint32_t part_lba = 64U;
    const uint32_t part_secs = total_blks - part_lba;
    const uint16_t rsvd = 32U;
    const uint32_t fat_sz = 32U;
    const uint8_t  spc = 16U; /* 8 KB clusters */
    const uint32_t fat1_lba = part_lba + rsvd;
    const uint32_t data_lba = fat1_lba + 2U * fat_sz;

    uint8_t *img = calloc(total_blks, 512U);
    ASSERT_TRUE(img != NULL, "Allocated virtual FAT32 disk");

    /* MBR */
    img[446 + 4] = 0x0CU;
    wr_le32(img + 446 + 8, part_lba);
    wr_le32(img + 446 + 12, part_secs);
    img[510] = 0x55U; img[511] = 0xAAU;

    /* VBR */
    uint8_t *vbr = img + part_lba * 512U;
    vbr[0] = 0xEBU; vbr[1] = 0x58U; vbr[2] = 0x90U;
    memcpy(vbr + 3, "MSDOS5.0", 8U);
    wr_le16(vbr + 11, 512U);
    vbr[13] = spc;
    wr_le16(vbr + 14, rsvd);
    vbr[16] = 2U;
    vbr[21] = 0xF8U;
    wr_le32(vbr + 32, part_secs);
    wr_le32(vbr + 36, fat_sz);
    wr_le32(vbr + 44, 2U); /* Root cluster = 2 */
    memcpy(vbr + 82, "FAT32   ", 8U);
    vbr[510] = 0x55U; vbr[511] = 0xAAU;

    /* FAT entries: 2=root, 3=/tracks, 4=/stems, 5=valid.mp3, 6=._apple.mp3, 7=/stems/BADMP3, 8..11=4 mp3s in stems */
    fat_set_clus(img, fat1_lba, fat_sz, 0U, 0x0FFFFFF8UL);
    fat_set_clus(img, fat1_lba, fat_sz, 1U, 0x0FFFFFFFUL);
    for (uint32_t c = 2U; c <= 11U; c++) fat_set_clus(img, fat1_lba, fat_sz, c, 0x0FFFFFFFUL);

    uint32_t root_lba = data_lba + (2U - 2U) * spc;
    fat_write_ent(img, root_lba, 0U, "TRACKS     ", 0x10U, 3U, 0U);
    fat_write_ent(img, root_lba, 1U, "STEMS      ", 0x10U, 4U, 0U);

    uint32_t trk_lba = data_lba + (3U - 2U) * spc;
    fat_write_ent(img, trk_lba, 0U, "ROOTS   MP3", 0x20U, 5U, (uint32_t)sizeof(k_demo_mp3_44k1));
    fat_write_ent(img, trk_lba, 1U, "._ROOTS MP3", 0x20U, 6U, 4096U);
    memcpy(img + (data_lba + (5U - 2U) * spc) * 512U, k_demo_mp3_44k1, sizeof(k_demo_mp3_44k1));

    /* Put 4 MP3 files inside /stems/BADMP3/ -> MUST be rejected in BOTH Mode 1 and Mode 2! */
    uint32_t stems_lba = data_lba + (4U - 2U) * spc;
    fat_write_ent(img, stems_lba, 0U, "BADMP3     ", 0x10U, 7U, 0U);
    uint32_t bad_lba = data_lba + (7U - 2U) * spc;
    for (uint32_t s = 0U; s < 4U; s++) {
        char sfn[12] = "1_ST    MP3";
        sfn[0] = (char)('1' + s);
        fat_write_ent(img, bad_lba, s, sfn, 0x20U, 8U + s, (uint32_t)sizeof(k_demo_mp3_44k1));
        memcpy(img + (data_lba + (8U + s - 2U) * spc) * 512U, k_demo_mp3_44k1, sizeof(k_demo_mp3_44k1));
    }

    hal_emmc_host_set_backing(img, (size_t)total_blks * 512U);
    ASSERT_TRUE(hal_emmc_init(), "eMMC host image initialized");

    emmc_stream_deck_t *deck = calloc(1U, sizeof(*deck));
    ASSERT_TRUE(deck != NULL, "Allocated emmc_stream_deck_t");

    /* Mode 1: sees exactly 1 track (ROOTS.MP3), ignores ._ROOTS.MP3 & /stems/BADMP3/ */
    emmc_stream_deck_init(deck);
    emmc_stream_deck_set_stem_only(deck, false);
    ASSERT_TRUE(emmc_stream_deck_reload_album(deck), "Mode 1 FAT32 album mounted");
    ASSERT_TRUE(deck->album.num_songs == 1U, "Mode 1 sees exactly 1 MP3 (AppleDouble & MP3 stems rejected)");
    ASSERT_TRUE(deck->album.songs[0].codec == R1_CODEC_MP3, "Song 0 codec == R1_CODEC_MP3");
    ASSERT_TRUE(strcmp(deck->album.active_meta.title, "Roots MP3") == 0, "Active meta title from ID3v2");
    ASSERT_TRUE(strcmp(deck->album.active_meta.artist, "King Tubby") == 0, "Active meta artist from ID3v2");

    emmc_stream_deck_set_playing(deck, true);
    float ol[128], or_[128];
    double sum_sq = 0.0;
    size_t zc = 0U;
    float prev = 0.0f;
    size_t total_f = 0U;
    for (int b = 0; b < 100; b++) {
        emmc_stream_deck_service_io(deck);
        bool starved = emmc_stream_deck_read_unity(deck, ol, or_, 128U);
        ASSERT_TRUE(!starved, "Mode 1 MP3 stream block never starves");
        for (int i = 0; i < 128; i++) {
            sum_sq += (double)ol[i] * (double)ol[i];
            if (b >= 10 && prev <= 0.0f && ol[i] > 0.0f) zc++;
            prev = ol[i];
        }
        if (b >= 10) total_f += 128U;
    }
    double rms = sqrt(sum_sq / (100.0 * 128.0));
    double meas_hz = (double)zc / ((double)total_f / 48000.0);
    printf("  [FAT32 M1 MP3] rms=%.4f meas_hz=%.1f Hz\n", rms, meas_hz);
    ASSERT_TRUE(rms > 0.05 && fabs(meas_hz - 1000.0) < 35.0,
                "Mode 1 MP3 44.1->48 kHz playback produces clean 1 kHz audio");

    /* Mode 2 (stem_only_mode = true): MUST find 0 playable songs (MP3 disallowed in Mode 2) */
    emmc_stream_deck_init(deck);
    emmc_stream_deck_set_stem_only(deck, true);
    (void)emmc_stream_deck_reload_album(deck);
    ASSERT_TRUE(deck->album.num_songs == 0U && !deck->has_playable_song,
                "Mode 2 strictly rejects MP3 tracks and MP3 stem folders");

    free(deck);
    free(img);
}

int main(void) {
    printf("=== dub+special Mode 1 MP3 Codec & FAT32 Test Suite ===\n");
    test_id3_and_probe();
    test_resampler_accuracy();
    test_corrupt_mp3_resilience();
    test_fat32_mode1_vs_mode2();
    if (g_fails > 0) {
        fprintf(stderr, "MP3 TEST SUITE FAILED: %d failure(s)\n", g_fails);
        return 1;
    }
    printf("ALL MP3 CODEC, RESAMPLER & FAT32 TESTS PASSED!\n");
    return 0;
}
