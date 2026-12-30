/*
 * (   (  ( dub+special )  )   ) — Stock SP-1 eMMC Album & Stem Reader
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "emmc_stock_reader.h"
#include "../dsp/soft_clip.h"
#include <string.h>

static const char EMMC_MAGIC[] = "ALBUM_PRESENT";
#define EMMC_MAGIC_LEN 13U
static const uint8_t BLOCK_ORDER[4] = { 0U, 2U, 1U, 3U };

static inline uint16_t read_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t read_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void copy_cstr_safe(char *dst, const uint8_t *src, size_t max_len) {
    memcpy(dst, src, max_len);
    dst[max_len - 1U] = '\0';
}

static inline float unpack_s24_to_float(uint32_t u24) {
    /* Branchless sign extension without signed-shift UB */
    int32_t s = (int32_t)(u24 ^ 0x00800000UL) - 0x00800000L;
    return (float)s * (1.0f / 8388608.0f);
}

bool emmc_stock_load_album(emmc_album_t *album,
                           uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                           emmc_album_err_t *out_err) {
    if (!album || !scratch_8192) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }

    memset(album, 0, sizeof(*album));

    if (!hal_emmc_is_ready() || !hal_emmc_read_sector8k(0U, scratch_8192)) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }

    if (memcmp(&scratch_8192[0], EMMC_MAGIC, EMMC_MAGIC_LEN) != 0) {
        if (out_err) *out_err = EMMC_ALBUM_MAGIC_NOT_FOUND;
        return false;
    }

    uint32_t album_len = read_le32(&scratch_8192[13]);
    if (album_len < 2UL) {
        if (out_err) *out_err = EMMC_ALBUM_TOO_SHORT;
        return false;
    }
    if (album_len > EMMC_STOCK_MAX_ALBUM_LEN) {
        if (out_err) *out_err = EMMC_ALBUM_TOO_LONG;
        return false;
    }

    uint8_t num_songs = scratch_8192[17];
    if (num_songs == 0U || num_songs > EMMC_STOCK_MAX_SONGS) {
        if (out_err) *out_err = (num_songs > EMMC_STOCK_MAX_SONGS)
                                    ? EMMC_ALBUM_TOO_MANY_SONGS
                                    : EMMC_ALBUM_TOO_SHORT;
        return false;
    }

    album->album_len_sectors = album_len;
    album->num_songs = num_songs;
    copy_cstr_safe(album->title, &scratch_8192[18], sizeof(album->title));

    for (uint8_t i = 0U; i < num_songs; i++) {
        size_t off = 82U + (size_t)i * 136U;
        if (off + 136U > EMMC_STOCK_SECTOR_SIZE) {
            if (out_err) *out_err = EMMC_ALBUM_TOO_MANY_SONGS;
            return false;
        }
        uint32_t s_off = read_le32(&scratch_8192[off + 0U]);
        uint32_t s_len = read_le32(&scratch_8192[off + 4U]);
        if (s_off < 1UL || s_off >= album_len) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_OFFSET_INVALID;
            return false;
        }
        if (s_len == 0UL || s_len > EMMC_STOCK_MAX_SONG_LEN) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_LENGTH_TOO_LARGE;
            return false;
        }
        if (s_off + s_len > album_len) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_EXCEEDS_ALBUM;
            return false;
        }

        album->songs[i].offset_sector = s_off;
        album->songs[i].length_sectors = s_len;
        copy_cstr_safe(album->songs[i].artist, &scratch_8192[off + 8U], 64U);
        copy_cstr_safe(album->songs[i].title, &scratch_8192[off + 72U], 64U);
    }

    /* Verify end-of-album marker sector (album_len - 1) */
    if (!hal_emmc_read_sector8k(album_len - 1UL, scratch_8192)) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }
    if (memcmp(&scratch_8192[EMMC_STOCK_SECTOR_SIZE - EMMC_MAGIC_LEN],
               EMMC_MAGIC,
               EMMC_MAGIC_LEN) != 0) {
        if (out_err) *out_err = EMMC_ALBUM_MAGIC_NOT_FOUND_AT_END;
        return false;
    }

    album->valid = true;
    if (out_err) *out_err = EMMC_ALBUM_OK;
    return true;
}

bool emmc_stock_load_album_compact(uint8_t *out_num_songs,
                                   uint32_t *out_album_len_sectors,
                                   uint32_t out_offsets[EMMC_STOCK_MAX_SONGS],
                                   uint32_t out_lengths[EMMC_STOCK_MAX_SONGS],
                                   uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                                   emmc_album_err_t *out_err) {
    if (!out_num_songs || !out_album_len_sectors || !out_offsets || !out_lengths || !scratch_8192) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }
    *out_num_songs = 0U;
    *out_album_len_sectors = 0U;
    if (!hal_emmc_is_ready() || !hal_emmc_read_sector8k(0U, scratch_8192)) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }
    if (memcmp(&scratch_8192[0], EMMC_MAGIC, EMMC_MAGIC_LEN) != 0) {
        if (out_err) *out_err = EMMC_ALBUM_MAGIC_NOT_FOUND;
        return false;
    }
    uint32_t album_len = read_le32(&scratch_8192[13]);
    if (album_len < 2UL || album_len > EMMC_STOCK_MAX_ALBUM_LEN) {
        if (out_err) *out_err = (album_len < 2UL) ? EMMC_ALBUM_TOO_SHORT : EMMC_ALBUM_TOO_LONG;
        return false;
    }
    uint8_t num_songs = scratch_8192[17];
    if (num_songs == 0U || num_songs > EMMC_STOCK_MAX_SONGS) {
        if (out_err) *out_err = (num_songs > EMMC_STOCK_MAX_SONGS)
                                    ? EMMC_ALBUM_TOO_MANY_SONGS
                                    : EMMC_ALBUM_TOO_SHORT;
        return false;
    }
    for (uint8_t i = 0U; i < num_songs; i++) {
        size_t off = 82U + (size_t)i * 136U;
        if (off + 136U > EMMC_STOCK_SECTOR_SIZE) {
            if (out_err) *out_err = EMMC_ALBUM_TOO_MANY_SONGS;
            return false;
        }
        uint32_t s_off = read_le32(&scratch_8192[off + 0U]);
        uint32_t s_len = read_le32(&scratch_8192[off + 4U]);
        if (s_off < 1UL || s_off >= album_len) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_OFFSET_INVALID;
            return false;
        }
        if (s_len == 0UL || s_len > EMMC_STOCK_MAX_SONG_LEN) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_LENGTH_TOO_LARGE;
            return false;
        }
        if (s_off + s_len > album_len) {
            if (out_err) *out_err = EMMC_ALBUM_SONG_EXCEEDS_ALBUM;
            return false;
        }
        out_offsets[i] = s_off;
        out_lengths[i] = s_len;
    }
    if (!hal_emmc_read_sector8k(album_len - 1UL, scratch_8192)) {
        if (out_err) *out_err = EMMC_ALBUM_READ_FAILED;
        return false;
    }
    if (memcmp(&scratch_8192[EMMC_STOCK_SECTOR_SIZE - EMMC_MAGIC_LEN],
               EMMC_MAGIC,
               EMMC_MAGIC_LEN) != 0) {
        if (out_err) *out_err = EMMC_ALBUM_MAGIC_NOT_FOUND_AT_END;
        return false;
    }
    *out_album_len_sectors = album_len;
    *out_num_songs = num_songs;
    if (out_err) *out_err = EMMC_ALBUM_OK;
    return true;
}

bool emmc_stock_read_song_meta(uint8_t stock_idx,
                               uint8_t scratch_8192[EMMC_STOCK_SECTOR_SIZE],
                               char artist_out[28],
                               char title_out[28]) {
    if (!scratch_8192 || !artist_out || !title_out || stock_idx >= EMMC_STOCK_MAX_SONGS) {
        return false;
    }
    if (!hal_emmc_read_sector8k(0U, scratch_8192)) {
        return false;
    }
    if (memcmp(&scratch_8192[0], EMMC_MAGIC, EMMC_MAGIC_LEN) != 0) {
        return false;
    }
    if (stock_idx >= scratch_8192[17]) {
        return false;
    }
    size_t off = 82U + (size_t)stock_idx * 136U;
    if (off + 136U > EMMC_STOCK_SECTOR_SIZE) {
        return false;
    }
    copy_cstr_safe(artist_out, &scratch_8192[off + 8U], 28U);
    copy_cstr_safe(title_out, &scratch_8192[off + 72U], 28U);
    return true;
}

void emmc_stock_parse_sector_meta(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                  emmc_sector_meta_t *meta) {
    if (!sector_8192 || !meta) return;

    uint16_t clock_val = read_le16(&sector_8192[2040]);
    uint16_t tempo_val = read_le16(&sector_8192[2042]);

    meta->has_clock = (clock_val != 0xFFFFU);
    if (meta->has_clock) {
        meta->clock_tick_in_bar = (uint8_t)((clock_val >> 9) & 0x7FU);
        meta->clock_frame_offset = (uint16_t)(clock_val & 0x1FFU);
    } else {
        meta->clock_tick_in_bar = 0U;
        meta->clock_frame_offset = 0U;
    }
    meta->tempo_raw = tempo_val;
    meta->led_env[0] = sector_8192[2044];
    meta->led_env[1] = sector_8192[2045];
    meta->led_env[2] = sector_8192[2046];
    meta->led_env[3] = sector_8192[2047];
}

void emmc_stock_unpack_frame(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                             uint16_t frame_idx,
                             float stems_lr_out[4][2]) {
    if (!sector_8192 || !stems_lr_out || frame_idx >= EMMC_STOCK_FRAMES_PER_SECTOR) {
        return;
    }

    uint32_t block_id = BLOCK_ORDER[frame_idx & 3U];
    uint32_t byte_off = (EMMC_STOCK_BLOCK_SIZE * block_id) + (24U * (uint32_t)(frame_idx >> 2));

    for (uint32_t stem = 0U; stem < 4U; stem++) {
        const uint8_t *p = &sector_8192[byte_off + stem * 6U];
        /* [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid] */
        uint32_t l_u24 = (uint32_t)p[3] | ((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16);
        uint32_t r_u24 = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[2] << 16);
        stems_lr_out[stem][0] = unpack_s24_to_float(l_u24);
        stems_lr_out[stem][1] = unpack_s24_to_float(r_u24);
    }
}

static inline void emmc_unpack_stem_lr(const uint8_t *p, float *sl_raw, float *sr_raw) {
    /* [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid] */
    uint32_t l_u24 = (uint32_t)p[3] | ((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16);
    uint32_t r_u24 = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[2] << 16);
    int32_t ls = (int32_t)(l_u24 ^ 0x00800000UL) - 0x00800000L;
    int32_t rs = (int32_t)(r_u24 ^ 0x00800000UL) - 0x00800000L;
    *sl_raw = (float)ls;
    *sr_raw = (float)rs;
}

static __attribute__((noinline)) void emmc_unpack_dry_fast(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                                           uint16_t start_frame,
                                                           uint16_t count,
                                                           float sv0, float sv1, float sv2, float sv3,
                                                           float *dry_l, float *dry_r) {
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    for (uint16_t i = 0U; i < count; i++) {
        uint16_t fidx = (uint16_t)(start_frame + i);
        uint32_t byte_off = (EMMC_STOCK_BLOCK_SIZE * k_blk_order[fidx & 3U]) + (24U * (uint32_t)(fidx >> 2));
        const uint8_t *base = &sector_8192[byte_off];
        float dl = 0.0f, dr = 0.0f;
        float sl, sr;
        if (sv0 > 0.0f) { emmc_unpack_stem_lr(base,       &sl, &sr); dl += sl * sv0; dr += sr * sv0; }
        if (sv1 > 0.0f) { emmc_unpack_stem_lr(base + 6U,  &sl, &sr); dl += sl * sv1; dr += sr * sv1; }
        if (sv2 > 0.0f) { emmc_unpack_stem_lr(base + 12U, &sl, &sr); dl += sl * sv2; dr += sr * sv2; }
        if (sv3 > 0.0f) { emmc_unpack_stem_lr(base + 18U, &sl, &sr); dl += sl * sv3; dr += sr * sv3; }
        dry_l[i] += dl;
        dry_r[i] += dr;
    }
}

static __attribute__((noinline)) void emmc_unpack_echo_fast(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                                             uint16_t start_frame,
                                                             uint16_t count,
                                                             float sv0, float sv1, float sv2, float sv3,
                                                             float se0, float se1, float se2, float se3,
                                                             float *dry_l, float *dry_r,
                                                             float *echo_l, float *echo_r) {
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    for (uint16_t i = 0U; i < count; i++) {
        uint16_t fidx = (uint16_t)(start_frame + i);
        uint32_t byte_off = (EMMC_STOCK_BLOCK_SIZE * k_blk_order[fidx & 3U]) + (24U * (uint32_t)(fidx >> 2));
        const uint8_t *base = &sector_8192[byte_off];
        float dl = 0.0f, dr = 0.0f;
        float el = 0.0f, er = 0.0f;
        float sl, sr;
        if (sv0 > 0.0f || se0 > 0.0f) {
            emmc_unpack_stem_lr(base, &sl, &sr);
            dl += sl * sv0; dr += sr * sv0;
            el += sl * se0; er += sr * se0;
        }
        if (sv1 > 0.0f || se1 > 0.0f) {
            emmc_unpack_stem_lr(base + 6U, &sl, &sr);
            dl += sl * sv1; dr += sr * sv1;
            el += sl * se1; er += sr * se1;
        }
        if (sv2 > 0.0f || se2 > 0.0f) {
            emmc_unpack_stem_lr(base + 12U, &sl, &sr);
            dl += sl * sv2; dr += sr * sv2;
            el += sl * se2; er += sr * se2;
        }
        if (sv3 > 0.0f || se3 > 0.0f) {
            emmc_unpack_stem_lr(base + 18U, &sl, &sr);
            dl += sl * sv3; dr += sr * sv3;
            el += sl * se3; er += sr * se3;
        }
        dry_l[i] += dl;
        dry_r[i] += dr;
        echo_l[i] += el;
        echo_r[i] += er;
    }
}

static __attribute__((noinline)) void emmc_unpack_smooth_core(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                                              uint16_t start_frame,
                                                              uint16_t count,
                                                              float cur_vol[4],
                                                              const float tgt_vol[4],
                                                              float cur_echo_send[4],
                                                              const float tgt_echo_send[4],
                                                              float cur_rev_send[4],
                                                              const float tgt_rev_send[4],
                                                              float gain_alpha,
                                                              float *dry_l, float *dry_r,
                                                              float *echo_l, float *echo_r,
                                                              float *rev_l, float *rev_r,
                                                              bool do_echo,
                                                              bool do_rev) {
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    const float inv_s24 = 1.0f / 8388608.0f;
    float v0 = cur_vol[0], v1 = cur_vol[1], v2 = cur_vol[2], v3 = cur_vol[3];
    float e0 = cur_echo_send[0], e1 = cur_echo_send[1], e2 = cur_echo_send[2], e3 = cur_echo_send[3];
    float r0 = cur_rev_send[0],  r1 = cur_rev_send[1],  r2 = cur_rev_send[2],  r3 = cur_rev_send[3];
    const float tv0 = tgt_vol[0], tv1 = tgt_vol[1], tv2 = tgt_vol[2], tv3 = tgt_vol[3];
    const float te0 = tgt_echo_send[0], te1 = tgt_echo_send[1], te2 = tgt_echo_send[2], te3 = tgt_echo_send[3];
    const float tr0 = tgt_rev_send[0],  tr1 = tgt_rev_send[1],  tr2 = tgt_rev_send[2],  tr3 = tgt_rev_send[3];

    for (uint16_t i = 0U; i < count; i++) {
        uint16_t fidx = (uint16_t)(start_frame + i);
        uint32_t byte_off = (EMMC_STOCK_BLOCK_SIZE * k_blk_order[fidx & 3U]) + (24U * (uint32_t)(fidx >> 2));
        const uint8_t *base = &sector_8192[byte_off];

        v0 += (tv0 - v0) * gain_alpha;
        v1 += (tv1 - v1) * gain_alpha;
        v2 += (tv2 - v2) * gain_alpha;
        v3 += (tv3 - v3) * gain_alpha;

        float s0l, s0r, s1l, s1r, s2l, s2r, s3l, s3r;
        emmc_unpack_stem_lr(base,       &s0l, &s0r);
        emmc_unpack_stem_lr(base + 6U,  &s1l, &s1r);
        emmc_unpack_stem_lr(base + 12U, &s2l, &s2r);
        emmc_unpack_stem_lr(base + 18U, &s3l, &s3r);

        dry_l[i] += (s0l * v0 + s1l * v1 + s2l * v2 + s3l * v3) * inv_s24;
        dry_r[i] += (s0r * v0 + s1r * v1 + s2r * v2 + s3r * v3) * inv_s24;

        if (do_echo) {
            e0 += (te0 - e0) * gain_alpha;
            e1 += (te1 - e1) * gain_alpha;
            e2 += (te2 - e2) * gain_alpha;
            e3 += (te3 - e3) * gain_alpha;
            echo_l[i] += (s0l * e0 + s1l * e1 + s2l * e2 + s3l * e3) * inv_s24;
            echo_r[i] += (s0r * e0 + s1r * e1 + s2r * e2 + s3r * e3) * inv_s24;
        }
        if (do_rev) {
            r0 += (tr0 - r0) * gain_alpha;
            r1 += (tr1 - r1) * gain_alpha;
            r2 += (tr2 - r2) * gain_alpha;
            r3 += (tr3 - r3) * gain_alpha;
            rev_l[i] += (s0l * r0 + s1l * r1 + s2l * r2 + s3l * r3) * inv_s24;
            rev_r[i] += (s0r * r0 + s1r * r1 + s2r * r2 + s3r * r3) * inv_s24;
        }
    }

    if (e0 < 1e-6f && te0 == 0.0f) e0 = 0.0f;
    if (e1 < 1e-6f && te1 == 0.0f) e1 = 0.0f;
    if (e2 < 1e-6f && te2 == 0.0f) e2 = 0.0f;
    if (e3 < 1e-6f && te3 == 0.0f) e3 = 0.0f;
    if (r0 < 1e-6f && tr0 == 0.0f) r0 = 0.0f;
    if (r1 < 1e-6f && tr1 == 0.0f) r1 = 0.0f;
    if (r2 < 1e-6f && tr2 == 0.0f) r2 = 0.0f;
    if (r3 < 1e-6f && tr3 == 0.0f) r3 = 0.0f;

    cur_vol[0] = v0; cur_vol[1] = v1; cur_vol[2] = v2; cur_vol[3] = v3;
    cur_echo_send[0] = e0; cur_echo_send[1] = e1; cur_echo_send[2] = e2; cur_echo_send[3] = e3;
    cur_rev_send[0]  = r0; cur_rev_send[1]  = r1; cur_rev_send[2]  = r2; cur_rev_send[3]  = r3;
}

static inline void emmc_unpack_stem_i32(const uint8_t *p, int32_t *sl, int32_t *sr) {
    /* [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid] */
    uint32_t l_u24 = (uint32_t)p[3] | ((uint32_t)p[0] << 8) | ((uint32_t)p[1] << 16);
    uint32_t r_u24 = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[2] << 16);
    *sl = (int32_t)(l_u24 ^ 0x00800000UL) - 0x00800000L;
    *sr = (int32_t)(r_u24 ^ 0x00800000UL) - 0x00800000L;
}

__attribute__((noinline)) void emmc_stock_unpack_unity_mix(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                                           uint16_t start_frame,
                                                           uint16_t count,
                                                           float *out_l,
                                                           float *out_r) {
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    const float inv_s24 = 1.0f / 8388608.0f;
    for (uint16_t i = 0U; i < count; i++) {
        uint16_t fidx = (uint16_t)(start_frame + i);
        uint32_t byte_off = (EMMC_STOCK_BLOCK_SIZE * k_blk_order[fidx & 3U]) + (24U * (uint32_t)(fidx >> 2));
        const uint8_t *base = &sector_8192[byte_off];
        int32_t l0, r0, l1, r1, l2, r2, l3, r3;
        emmc_unpack_stem_i32(base,       &l0, &r0);
        emmc_unpack_stem_i32(base + 6U,  &l1, &r1);
        emmc_unpack_stem_i32(base + 12U, &l2, &r2);
        emmc_unpack_stem_i32(base + 18U, &l3, &r3);
        out_l[i] = (float)(l0 + l1 + l2 + l3) * inv_s24;
        out_r[i] = (float)(r0 + r1 + r2 + r3) * inv_s24;
    }
}

SP1_RAMFUNC void emmc_stock_unpack_mix_block(const uint8_t sector_8192[EMMC_STOCK_SECTOR_SIZE],
                                             uint16_t start_frame,
                                             uint16_t count,
                                             float cur_vol[4],
                                             const float tgt_vol[4],
                                             float cur_echo_send[4],
                                             const float tgt_echo_send[4],
                                             float cur_rev_send[4],
                                             const float tgt_rev_send[4],
                                             float gain_alpha,
                                             float *dry_l, float *dry_r,
                                             float *echo_l, float *echo_r,
                                             float *rev_l, float *rev_r,
                                             bool *any_echo_out,
                                             bool *any_rev_out) {
    const float inv_s24 = 1.0f / 8388608.0f;

    const float v0 = cur_vol[0], v1 = cur_vol[1], v2 = cur_vol[2], v3 = cur_vol[3];
    const float e0 = cur_echo_send[0], e1 = cur_echo_send[1], e2 = cur_echo_send[2], e3 = cur_echo_send[3];
    const float r0 = cur_rev_send[0],  r1 = cur_rev_send[1],  r2 = cur_rev_send[2],  r3 = cur_rev_send[3];
    const float tv0 = tgt_vol[0], tv1 = tgt_vol[1], tv2 = tgt_vol[2], tv3 = tgt_vol[3];
    const float te0 = tgt_echo_send[0], te1 = tgt_echo_send[1], te2 = tgt_echo_send[2], te3 = tgt_echo_send[3];
    const float tr0 = tgt_rev_send[0],  tr1 = tgt_rev_send[1],  tr2 = tgt_rev_send[2],  tr3 = tgt_rev_send[3];

    const bool steady_vol =
        (fabsf(v0 - tv0) < 1e-6f) && (fabsf(v1 - tv1) < 1e-6f) &&
        (fabsf(v2 - tv2) < 1e-6f) && (fabsf(v3 - tv3) < 1e-6f);
    const bool steady_echo =
        (fabsf(e0 - te0) < 1e-6f) && (fabsf(e1 - te1) < 1e-6f) &&
        (fabsf(e2 - te2) < 1e-6f) && (fabsf(e3 - te3) < 1e-6f);
    const bool no_echo = (e0 <= 1e-5f && e1 <= 1e-5f && e2 <= 1e-5f && e3 <= 1e-5f &&
                          te0 == 0.0f && te1 == 0.0f && te2 == 0.0f && te3 == 0.0f);
    const bool no_rev  = (r0 <= 1e-5f && r1 <= 1e-5f && r2 <= 1e-5f && r3 <= 1e-5f &&
                          tr0 == 0.0f && tr1 == 0.0f && tr2 == 0.0f && tr3 == 0.0f);

    /* Fast steady dry-only path: hoisted pre-scaled gains, skips muted stems & FX buses */
    if (steady_vol && no_echo && no_rev) {
        emmc_unpack_dry_fast(sector_8192, start_frame, count,
                             tv0 * inv_s24, tv1 * inv_s24, tv2 * inv_s24, tv3 * inv_s24,
                             dry_l, dry_r);
        cur_vol[0] = tv0; cur_vol[1] = tv1; cur_vol[2] = tv2; cur_vol[3] = tv3;
        cur_echo_send[0] = 0.0f; cur_echo_send[1] = 0.0f; cur_echo_send[2] = 0.0f; cur_echo_send[3] = 0.0f;
        cur_rev_send[0]  = 0.0f; cur_rev_send[1]  = 0.0f; cur_rev_send[2]  = 0.0f; cur_rev_send[3]  = 0.0f;
        return;
    }

    bool any_e = any_echo_out ? *any_echo_out : false;
    bool any_r = any_rev_out  ? *any_rev_out  : false;
    const bool do_echo = (echo_l != NULL && echo_r != NULL && !no_echo);
    const bool do_rev  = (rev_l  != NULL && rev_r  != NULL && !no_rev);
    if (do_echo) any_e = true;
    if (do_rev)  any_r = true;

    /* Fast steady dry+echo path: pre-scaled gains, zero smoothers, skips silent stems */
    if (steady_vol && steady_echo && no_rev && do_echo) {
        emmc_unpack_echo_fast(sector_8192, start_frame, count,
                              tv0 * inv_s24, tv1 * inv_s24, tv2 * inv_s24, tv3 * inv_s24,
                              te0 * inv_s24, te1 * inv_s24, te2 * inv_s24, te3 * inv_s24,
                              dry_l, dry_r, echo_l, echo_r);
        cur_vol[0] = tv0; cur_vol[1] = tv1; cur_vol[2] = tv2; cur_vol[3] = tv3;
        cur_echo_send[0] = te0; cur_echo_send[1] = te1; cur_echo_send[2] = te2; cur_echo_send[3] = te3;
        cur_rev_send[0]  = 0.0f; cur_rev_send[1]  = 0.0f; cur_rev_send[2]  = 0.0f; cur_rev_send[3]  = 0.0f;
        if (any_echo_out) *any_echo_out = any_e;
        return;
    }

    emmc_unpack_smooth_core(sector_8192, start_frame, count,
                            cur_vol, tgt_vol, cur_echo_send, tgt_echo_send, cur_rev_send, tgt_rev_send,
                            gain_alpha, dry_l, dry_r, echo_l, echo_r, rev_l, rev_r,
                            do_echo, do_rev);

    if (any_echo_out) *any_echo_out = any_e;
    if (any_rev_out)  *any_rev_out  = any_r;
}
