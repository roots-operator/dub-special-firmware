/*
 * (   (  ( dub+special )  )   ) — FAT32 + LFN eMMC Audio Deck Reader
 *
 * SPDX-License-Identifier: MIT
 */

#include "emmc_fat32_reader.h"
#include "../bsp/bsp_sp1.h"
#include "../hal/hal_audio.h"
#include "../hal/hal_diag.h"
#include "../hal/hal_emmc.h"
#include <string.h>

#define FAT32_ATTR_READ_ONLY 0x01U
#define FAT32_ATTR_HIDDEN    0x02U
#define FAT32_ATTR_SYSTEM    0x04U
#define FAT32_ATTR_VOLUME_ID 0x08U
#define FAT32_ATTR_DIRECTORY 0x10U
#define FAT32_ATTR_LONG_NAME 0x0FU
#define FAT32_ATTR_LN_MASK   0x3FU

#define FAT32_EOC_MIN        0x0FFFFFF8UL
#define FAT32_BAD_CLUSTER    0x0FFFFFF7UL
#define FAT32_MAX_PLAYLIST   16384U

static inline uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline char tolower_ascii(char c) {
    return (c >= 'A' && c <= 'Z') ? (char)(c + ('a' - 'A')) : c;
}

static int strcasecmp_ascii(const char *a, const char *b) {
    while (*a && *b) {
        char ca = tolower_ascii(*a);
        char cb = tolower_ascii(*b);
        if (ca != cb) return (int)(uint8_t)ca - (int)(uint8_t)cb;
        a++;
        b++;
    }
    return (int)(uint8_t)tolower_ascii(*a) - (int)(uint8_t)tolower_ascii(*b);
}

static int fat32_natcasecmp(const char *a, const char *b) {
    while (*a && *b) {
        bool da = (*a >= '0' && *a <= '9');
        bool db = (*b >= '0' && *b <= '9');
        if (da && db) {
            size_t za = 0U, zb = 0U;
            while (*a == '0') { za++; a++; }
            while (*b == '0') { zb++; b++; }
            const char *sa = a;
            const char *sb = b;
            while (*a >= '0' && *a <= '9') a++;
            while (*b >= '0' && *b <= '9') b++;
            size_t la = (size_t)(a - sa);
            size_t lb = (size_t)(b - sb);
            if (la != lb) return (la < lb) ? -1 : 1;
            for (size_t i = 0U; i < la; i++) {
                if (sa[i] != sb[i]) return (sa[i] < sb[i]) ? -1 : 1;
            }
            if (za != zb) return (za < zb) ? -1 : 1;
            continue;
        }
        char ca = tolower_ascii(*a);
        char cb = tolower_ascii(*b);
        if (ca != cb) return (ca < cb) ? -1 : 1;
        a++;
        b++;
    }
    if (*a == *b) return 0;
    return (*a == '\0') ? -1 : 1;
}

static bool ends_with_ci(const char *s, const char *suffix) {
    size_t sl = strlen(s);
    size_t xl = strlen(suffix);
    if (sl < xl) return false;
    return strcasecmp_ascii(s + (sl - xl), suffix) == 0;
}

static size_t utf8_append_cp(char *dst, size_t pos, size_t cap, uint32_t cp) {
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

static void utf16_to_utf8(const uint16_t *u16, size_t count, char *dst, size_t cap) {
    if (!dst || cap == 0U) return;
    size_t pos = 0U;
    for (size_t i = 0U; i < count; i++) {
        uint16_t w = u16[i];
        if (w == 0x0000U || w == 0xFFFFU) break;
        if (w >= 0xD800U && w <= 0xDBFFU && (i + 1U) < count) {
            uint16_t w2 = u16[i + 1U];
            if (w2 >= 0xDC00U && w2 <= 0xDFFFU) {
                uint32_t cp = 0x10000UL + (((uint32_t)(w - 0xD800U) << 10) | (uint32_t)(w2 - 0xDC00U));
                pos = utf8_append_cp(dst, pos, cap, cp);
                i++;
                continue;
            }
        }
        pos = utf8_append_cp(dst, pos, cap, w);
    }
    dst[pos] = '\0';
}

static void utf8_copy_trunc27(char dst[28], const char *src) {
    if (!dst) return;
    if (!src) {
        dst[0] = '\0';
        return;
    }
    size_t len = 0U;
    while (src[len] != '\0' && len < 27U) {
        len++;
    }
    if (len == 27U && (((uint8_t)src[27] & 0xC0U) == 0x80U)) {
        while (len > 0U && (((uint8_t)src[len] & 0xC0U) == 0x80U)) {
            len--;
        }
    }
    memcpy(dst, src, len);
    dst[len] = '\0';
}

static void build_sfn(const uint8_t de[32], char out[13]) {
    uint8_t ntres = de[12];
    bool lower_base = (ntres & 0x08U) != 0U;
    bool lower_ext  = (ntres & 0x10U) != 0U;
    size_t blen = 8U;
    while (blen > 0U && de[blen - 1U] == ' ') blen--;
    size_t elen = 3U;
    while (elen > 0U && de[8U + elen - 1U] == ' ') elen--;

    size_t pos = 0U;
    for (size_t i = 0U; i < blen; i++) {
        uint8_t ch = de[i];
        if (i == 0U && ch == 0x05U) ch = 0xE5U;
        if (lower_base && ch >= 'A' && ch <= 'Z') ch = (uint8_t)(ch + ('a' - 'A'));
        out[pos++] = (char)ch;
    }
    if (elen > 0U) {
        out[pos++] = '.';
        for (size_t i = 0U; i < elen; i++) {
            uint8_t ch = de[8U + i];
            if (lower_ext && ch >= 'A' && ch <= 'Z') ch = (uint8_t)(ch + ('a' - 'A'));
            out[pos++] = (char)ch;
        }
    }
    out[pos] = '\0';
}

static uint8_t sfn_checksum(const uint8_t sfn11[11]) {
    uint8_t sum = 0U;
    for (uint8_t i = 0U; i < 11U; i++) {
        sum = (uint8_t)(((sum & 1U) ? 0x80U : 0U) + (sum >> 1) + sfn11[i]);
    }
    return sum;
}

typedef struct {
    uint8_t *buf;
    uint32_t lba;
} fat_sec_cache_t;

static inline bool fat32_clus_valid(const emmc_unified_album_t *album, uint32_t clus) {
    return (clus >= 2U) && (clus < album->fat32.total_clusters + 2U);
}

static inline uint32_t fat32_clus_to_lba(const emmc_unified_album_t *album, uint32_t clus) {
    return album->fat32.data_lba512 + (clus - 2U) * (uint32_t)album->sec_per_clus;
}

static bool fat32_next_cluster(const emmc_unified_album_t *album,
                               uint32_t clus,
                               fat_sec_cache_t *fcache,
                               uint32_t *out_next,
                               bool *out_eof) {
    if (!fat32_clus_valid(album, clus)) return false;
    uint32_t fat_sec_rel = clus / 128U;
    uint32_t ent_idx = clus % 128U;
    uint32_t fat_lba = album->fat32.fat_lba512 + fat_sec_rel;
    if (fcache->lba != fat_lba) {
        if (!hal_emmc_read_blocks(fat_lba, 1U, fcache->buf)) {
            fcache->lba = 0xFFFFFFFFUL;
            return false;
        }
        fcache->lba = fat_lba;
    }
    uint32_t val = rd_le32(&fcache->buf[ent_idx * 4U]) & 0x0FFFFFFFUL;
    if (val == FAT32_BAD_CLUSTER) return false;
    if (val >= FAT32_EOC_MIN) {
        *out_eof = true;
        *out_next = 0U;
        return true;
    }
    if (!fat32_clus_valid(album, val)) return false;
    *out_eof = false;
    *out_next = val;
    return true;
}

static bool fat32_parse_bpb(const uint8_t vbr[512],
                            uint32_t part_lba,
                            uint32_t part_secs,
                            uint32_t dev_blocks,
                            emmc_unified_album_t *album) {
    if (vbr[510] != 0x55U || vbr[511] != 0xAAU) return false;
    if (!((vbr[0] == 0xEBU && vbr[2] == 0x90U) || vbr[0] == 0xE9U)) return false;
    if (memcmp(&vbr[82], "FAT32   ", 8) != 0) return false;

    uint16_t byts_per_sec = rd_le16(&vbr[11]);
    uint8_t sec_per_clus = vbr[13];
    uint16_t rsvd_sec_cnt = rd_le16(&vbr[14]);
    uint8_t num_fats = vbr[16];
    uint16_t root_ent_cnt = rd_le16(&vbr[17]);
    uint16_t tot_sec_16 = rd_le16(&vbr[19]);
    uint16_t fat_sz_16 = rd_le16(&vbr[22]);
    uint32_t tot_sec_32 = rd_le32(&vbr[32]);
    uint32_t fat_sz_32 = rd_le32(&vbr[36]);
    uint32_t root_clus = rd_le32(&vbr[44]) & 0x0FFFFFFFUL;

    if (byts_per_sec != 512U) return false;
    if (sec_per_clus == 0U || (sec_per_clus & (sec_per_clus - 1U)) != 0U || sec_per_clus > 128U) {
        return false;
    }
    if (rsvd_sec_cnt == 0U || num_fats == 0U || num_fats > 4U) return false;
    if (root_ent_cnt != 0U || tot_sec_16 != 0U || fat_sz_16 != 0U) return false;
    if (tot_sec_32 == 0U || fat_sz_32 == 0U) return false;
    if (part_secs > 0U && tot_sec_32 > part_secs) return false;
    if (dev_blocks > 0U && ((uint64_t)part_lba + (uint64_t)tot_sec_32) > (uint64_t)dev_blocks) {
        return false;
    }

    uint64_t data_start_rel = (uint64_t)rsvd_sec_cnt + (uint64_t)num_fats * (uint64_t)fat_sz_32;
    if (data_start_rel >= (uint64_t)tot_sec_32) return false;

    uint32_t data_secs = tot_sec_32 - (uint32_t)data_start_rel;
    uint32_t total_clus = data_secs / sec_per_clus;
    uint64_t max_fat_clus = ((uint64_t)fat_sz_32 * 128ULL);
    if (max_fat_clus < 2ULL) return false;
    if ((uint64_t)total_clus > (max_fat_clus - 2ULL)) {
        total_clus = (uint32_t)(max_fat_clus - 2ULL);
    }
    if (total_clus < 1U) return false;
    if (root_clus < 2U || root_clus >= total_clus + 2U) return false;

    album->sec_per_clus = sec_per_clus;
    album->num_fats = num_fats;
    album->fat32.fat_lba512 = part_lba + (uint32_t)rsvd_sec_cnt;
    album->fat32.data_lba512 = part_lba + (uint32_t)data_start_rel;
    album->fat32.root_clus = root_clus;
    album->fat32.total_clusters = total_clus;
    return true;
}

static __attribute__((noinline)) bool fat32_mount_vol(emmc_unified_album_t *album, uint8_t sec0[512]) {
    if (!hal_emmc_read_blocks(0U, 1U, sec0)) return false;
    const hal_emmc_info_t *info = hal_emmc_info();
    uint32_t dev_blocks = info ? info->total_blocks_512 : 0U;

    /* 1. Superfloppy FAT32 directly at LBA 0 */
    if (fat32_parse_bpb(sec0, 0U, 0U, dev_blocks, album)) {
        return true;
    }

    /* 2. MBR partition table at LBA 0 (types 0x0B / 0x0C) */
    if (sec0[510] != 0x55U || sec0[511] != 0xAAU) return false;
    uint8_t mbr_parts[64];
    memcpy(mbr_parts, &sec0[446], 64U);

    for (uint8_t p = 0U; p < 4U; p++) {
        const uint8_t *pe = &mbr_parts[(size_t)p * 16U];
        uint8_t ptype = pe[4];
        if (ptype != 0x0BU && ptype != 0x0CU) continue;
        uint32_t lba_start = rd_le32(&pe[8]);
        uint32_t part_secs = rd_le32(&pe[12]);
        if (lba_start == 0U || part_secs == 0U) continue;
        if (dev_blocks > 0U && ((uint64_t)lba_start + (uint64_t)part_secs) > (uint64_t)dev_blocks) {
            continue;
        }
        if (!hal_emmc_read_blocks(lba_start, 1U, sec0)) continue;
        if (fat32_parse_bpb(sec0, lba_start, part_secs, dev_blocks, album)) {
            return true;
        }
    }
    return false;
}

typedef struct {
    const char *lfn;
    const char *sfn;
    bool        is_dir;
    uint32_t    first_clus;
    uint32_t    file_size;
    uint32_t    dir_lba512;
    uint8_t     entry_idx;
} fat32_dir_entry_t;

typedef bool (*fat32_dir_cb_t)(const fat32_dir_entry_t *ent, void *ctx);

static void lfn_extract_u16(const uint8_t de[32], uint16_t out13[13]) {
    out13[0]  = rd_le16(&de[1]);
    out13[1]  = rd_le16(&de[3]);
    out13[2]  = rd_le16(&de[5]);
    out13[3]  = rd_le16(&de[7]);
    out13[4]  = rd_le16(&de[9]);
    out13[5]  = rd_le16(&de[14]);
    out13[6]  = rd_le16(&de[16]);
    out13[7]  = rd_le16(&de[18]);
    out13[8]  = rd_le16(&de[20]);
    out13[9]  = rd_le16(&de[22]);
    out13[10] = rd_le16(&de[24]);
    out13[11] = rd_le16(&de[28]);
    out13[12] = rd_le16(&de[30]);
}

static bool fat32_dir_iter(const emmc_unified_album_t *album,
                           uint32_t start_clus,
                           uint8_t dir_buf512[512],
                           fat_sec_cache_t *fcache,
                           fat32_dir_cb_t cb,
                           void *ctx) {
    if (!fat32_clus_valid(album, start_clus)) return false;

    uint16_t lfn_u16[260];
    bool     lfn_active = false;
    uint8_t  lfn_expected_seq = 0U;
    uint8_t  lfn_total_seqs = 0U;
    uint8_t  lfn_checksum = 0U;

    uint32_t clus = start_clus;
    uint32_t steps = 0U;
    while (steps < album->fat32.total_clusters) {
        if (!fat32_clus_valid(album, clus)) return false;
        uint32_t clus_lba = fat32_clus_to_lba(album, clus);

        for (uint8_t sec = 0U; sec < album->sec_per_clus; sec++) {
            uint32_t lba = clus_lba + (uint32_t)sec;
            if (!hal_emmc_read_blocks(lba, 1U, dir_buf512)) {
                return false;
            }
            (void)hal_audio_service();
            bsp_wdt_feed();

            for (uint8_t e = 0U; e < 16U; e++) {
                const uint8_t *de = &dir_buf512[(size_t)e * 32U];
                if (de[0] == 0x00U) {
                    return true;
                }
                if (de[0] == 0xE5U) {
                    lfn_active = false;
                    continue;
                }

                uint8_t attr = de[11];
                if ((attr & FAT32_ATTR_LN_MASK) == FAT32_ATTR_LONG_NAME) {
                    uint8_t ord = de[0];
                    if ((ord & 0x40U) != 0U) {
                        uint8_t cnt = ord & 0x1FU;
                        if (cnt == 0U || cnt > 20U || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                            lfn_active = false;
                            continue;
                        }
                        memset(lfn_u16, 0xFF, sizeof(lfn_u16));
                        lfn_active = true;
                        lfn_expected_seq = cnt;
                        lfn_total_seqs = cnt;
                        lfn_checksum = de[13];
                        lfn_extract_u16(de, &lfn_u16[(size_t)(cnt - 1U) * 13U]);
                    } else {
                        if (!lfn_active || ord == 0U || ord != (uint8_t)(lfn_expected_seq - 1U) ||
                            de[13] != lfn_checksum || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                            lfn_active = false;
                            continue;
                        }
                        lfn_expected_seq = ord;
                        lfn_extract_u16(de, &lfn_u16[(size_t)(ord - 1U) * 13U]);
                    }
                    continue;
                }

                /* 8.3 short entry */
                if ((attr & FAT32_ATTR_VOLUME_ID) != 0U) {
                    lfn_active = false;
                    continue;
                }

                char sfn[13];
                build_sfn(de, sfn);
                uint8_t sum = sfn_checksum(de);

                char lfn_utf8[256];
                if (lfn_active && lfn_expected_seq == 1U && sum == lfn_checksum) {
                    utf16_to_utf8(lfn_u16, (size_t)lfn_total_seqs * 13U, lfn_utf8, sizeof(lfn_utf8));
                    if (lfn_utf8[0] == '\0') {
                        memcpy(lfn_utf8, sfn, sizeof(sfn));
                    }
                } else {
                    memcpy(lfn_utf8, sfn, sizeof(sfn));
                }
                lfn_active = false;

                /* Strict filtering on BOTH LFN and 8.3 SFN */
                if ((attr & (FAT32_ATTR_HIDDEN | FAT32_ATTR_SYSTEM | FAT32_ATTR_VOLUME_ID)) != 0U) {
                    continue;
                }
                if (lfn_utf8[0] == '.' || sfn[0] == '.') {
                    continue;
                }

                bool is_dir = (attr & FAT32_ATTR_DIRECTORY) != 0U;
                uint32_t first_clus = (((uint32_t)rd_le16(&de[20]) << 16) | rd_le16(&de[26])) & 0x0FFFFFFFUL;
                uint32_t file_size = rd_le32(&de[28]);
                if (!fat32_clus_valid(album, first_clus)) {
                    continue;
                }
                if (!is_dir && file_size == 0U) {
                    continue;
                }

                fat32_dir_entry_t ent;
                ent.lfn = lfn_utf8;
                ent.sfn = sfn;
                ent.is_dir = is_dir;
                ent.first_clus = first_clus;
                ent.file_size = file_size;
                ent.dir_lba512 = lba;
                ent.entry_idx = e;
                if (!cb(&ent, ctx)) {
                    return true;
                }
            }
        }

        steps++;
        uint32_t next_c = 0U;
        bool eof = false;
        if (!fat32_next_cluster(album, clus, fcache, &next_c, &eof)) {
            return false;
        }
        if (eof) break;
        clus = next_c;
    }
    return true;
}

static bool fat32_read_file_at(const emmc_unified_album_t *album,
                               uint32_t first_clus,
                               uint32_t file_size,
                               uint32_t byte_offset,
                               fat_sec_cache_t *fcache,
                               uint8_t *dst,
                               size_t max_bytes,
                               size_t *out_bytes) {
    if (!fat32_clus_valid(album, first_clus) || byte_offset >= file_size || max_bytes == 0U) {
        return false;
    }
    uint32_t clus_bytes = (uint32_t)album->sec_per_clus * 512U;
    if (clus_bytes == 0U) return false;
    uint32_t skip_clus = byte_offset / clus_bytes;
    uint32_t clus_off  = byte_offset % clus_bytes;
    uint32_t clus = first_clus;

    for (uint32_t i = 0U; i < skip_clus; i++) {
        uint32_t next_c = 0U;
        bool eof = false;
        if (!fat32_next_cluster(album, clus, fcache, &next_c, &eof) || eof) return false;
        clus = next_c;
        if ((i & 31U) == 0U) {
            (void)hal_audio_service();
            bsp_wdt_feed();
        }
    }

    uint32_t rem_file = file_size - byte_offset;
    size_t target = (rem_file < max_bytes) ? (size_t)rem_file : max_bytes;
    size_t done = 0U;
    uint32_t max_steps = (uint32_t)((target + clus_off + clus_bytes - 1U) / clus_bytes) + 1U;
    uint32_t steps = 0U;

    while (done < target && steps < max_steps) {
        if (!fat32_clus_valid(album, clus)) return false;
        uint32_t clus_lba = fat32_clus_to_lba(album, clus);
        uint32_t sec_idx = clus_off / 512U;
        uint32_t sec_off = clus_off % 512U;
        while (done < target && sec_idx < album->sec_per_clus) {
            uint8_t sec512[512];
            if (!hal_emmc_read_blocks(clus_lba + sec_idx, 1U, sec512)) return false;
            size_t avail = 512U - sec_off;
            size_t take = (target - done < avail) ? (target - done) : avail;
            memcpy(dst + done, sec512 + sec_off, take);
            done += take;
            sec_idx++;
            sec_off = 0U;
            (void)hal_audio_service();
            bsp_wdt_feed();
        }
        clus_off = 0U;
        if (done >= target) break;
        uint32_t next_c = 0U;
        bool eof = false;
        if (!fat32_next_cluster(album, clus, fcache, &next_c, &eof) || eof) break;
        clus = next_c;
        steps++;
    }
    if (out_bytes) *out_bytes = done;
    return done > 0U;
}

static bool fat32_read_file_to_buf(const emmc_unified_album_t *album,
                                   uint32_t first_clus,
                                   uint32_t file_size,
                                   fat_sec_cache_t *fcache,
                                   uint8_t *dst,
                                   size_t max_bytes,
                                   size_t *out_bytes) {
    if (!fat32_clus_valid(album, first_clus) || file_size == 0U) return false;
    size_t target = (file_size < max_bytes) ? (size_t)file_size : max_bytes;
    size_t done = 0U;
    uint32_t clus = first_clus;
    uint32_t clus_bytes = (uint32_t)album->sec_per_clus * 512U;
    uint32_t max_clus = (uint32_t)((target + clus_bytes - 1U) / clus_bytes) + 1U;
    uint32_t steps = 0U;

    while (done < target && steps < max_clus) {
        if (!fat32_clus_valid(album, clus)) return false;
        uint32_t clus_lba = fat32_clus_to_lba(album, clus);
        size_t rem_total = target - done;
        uint32_t need_blks = (uint32_t)((rem_total + 511U) / 512U);
        if (need_blks > album->sec_per_clus) need_blks = album->sec_per_clus;

        /* Fast aligned multi-block read when full 512 B blocks fit in dst */
        uint32_t full_blks = (uint32_t)(rem_total / 512U);
        if (full_blks > album->sec_per_clus) full_blks = album->sec_per_clus;
        if (full_blks > 0U) {
            if (!hal_emmc_read_blocks(clus_lba, full_blks, dst + done)) {
                return false;
            }
            done += (size_t)full_blks * 512U;
            (void)hal_audio_service();
            bsp_wdt_feed();
        }
        if (done < target && full_blks < need_blks) {
            uint8_t tail512[512];
            if (!hal_emmc_read_blocks(clus_lba + full_blks, 1U, tail512)) {
                return false;
            }
            size_t take = target - done;
            if (take > 512U) take = 512U;
            memcpy(dst + done, tail512, take);
            done += take;
            (void)hal_audio_service();
            bsp_wdt_feed();
        }

        if (done >= target) break;
        steps++;
        uint32_t next_c = 0U;
        bool eof = false;
        if (!fat32_next_cluster(album, clus, fcache, &next_c, &eof) || eof) {
            return false;
        }
        clus = next_c;
    }

    if (out_bytes) *out_bytes = done;
    return done == target;
}

/* =========================== Zero-Heap /playlist.json =========================== */

static size_t json_skip_ws(const char *s, size_t len, size_t pos) {
    while (pos < len) {
        char c = s[pos];
        if (c != ' ' && c != '\t' && c != '\r' && c != '\n') break;
        pos++;
    }
    return pos;
}

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

static bool json_parse_hex4(const char *s, size_t len, size_t *pos, uint16_t *out) {
    if (*pos + 4U > len) return false;
    uint16_t v = 0U;
    for (size_t i = 0U; i < 4U; i++) {
        int n = hex_nibble(s[*pos + i]);
        if (n < 0) return false;
        v = (uint16_t)((v << 4) | (uint16_t)n);
    }
    *pos += 4U;
    *out = v;
    return true;
}

static bool json_read_string(const char *s, size_t len, size_t *pos, char *dst, size_t cap) {
    size_t p = *pos;
    if (p >= len || s[p] != '"') return false;
    p++;
    size_t w = 0U;
    while (p < len) {
        uint8_t ch = (uint8_t)s[p++];
        if (ch == '"') {
            if (dst && cap > 0U) dst[w] = '\0';
            *pos = p;
            return true;
        }
        if (ch < 0x20U) return false;
        if (ch == '\\') {
            if (p >= len) return false;
            char esc = s[p++];
            uint32_t cp = 0U;
            switch (esc) {
                case '"':  cp = '"'; break;
                case '\\': cp = '\\'; break;
                case '/':  cp = '/'; break;
                case 'b':  cp = '\b'; break;
                case 'f':  cp = '\f'; break;
                case 'n':  cp = '\n'; break;
                case 'r':  cp = '\r'; break;
                case 't':  cp = '\t'; break;
                case 'u': {
                    uint16_t u1 = 0U;
                    if (!json_parse_hex4(s, len, &p, &u1)) return false;
                    if (u1 >= 0xD800U && u1 <= 0xDBFFU && p + 6U <= len && s[p] == '\\' && s[p + 1U] == 'u') {
                        size_t p2 = p + 2U;
                        uint16_t u2 = 0U;
                        if (json_parse_hex4(s, len, &p2, &u2) && u2 >= 0xDC00U && u2 <= 0xDFFFU) {
                            p = p2;
                            cp = 0x10000UL + (((uint32_t)(u1 - 0xD800U) << 10) | (uint32_t)(u2 - 0xDC00U));
                            break;
                        }
                    }
                    cp = u1;
                    break;
                }
                default: return false;
            }
            if (dst && cap > 0U) {
                w = utf8_append_cp(dst, w, cap, cp);
            }
        } else {
            if (dst && cap > 0U && w + 1U < cap) {
                dst[w++] = (char)ch;
            }
        }
    }
    return false;
}

static bool json_parse_number(const char *s, size_t len, size_t *pos, double *out_val) {
    size_t p = *pos;
    if (p >= len) return false;
    bool neg = false;
    if (s[p] == '-') { neg = true; p++; }
    if (p >= len || s[p] < '0' || s[p] > '9') return false;

    double val = 0.0;
    if (s[p] == '0') {
        p++;
    } else {
        while (p < len && s[p] >= '0' && s[p] <= '9') {
            val = val * 10.0 + (double)(s[p] - '0');
            p++;
        }
    }
    if (p < len && s[p] == '.') {
        p++;
        if (p >= len || s[p] < '0' || s[p] > '9') return false;
        double place = 0.1;
        while (p < len && s[p] >= '0' && s[p] <= '9') {
            val += (double)(s[p] - '0') * place;
            place *= 0.1;
            p++;
        }
    }
    if (p < len && (s[p] == 'e' || s[p] == 'E')) {
        p++;
        bool eneg = false;
        if (p < len && (s[p] == '+' || s[p] == '-')) {
            eneg = (s[p] == '-');
            p++;
        }
        if (p >= len || s[p] < '0' || s[p] > '9') return false;
        int expv = 0;
        while (p < len && s[p] >= '0' && s[p] <= '9') {
            if (expv < 100) expv = expv * 10 + (s[p] - '0');
            p++;
        }
        double scale = 1.0;
        for (int i = 0; i < expv; i++) scale *= 10.0;
        val = eneg ? (val / scale) : (val * scale);
    }
    *pos = p;
    if (out_val) *out_val = neg ? -val : val;
    return true;
}

static bool json_skip_value(const char *s, size_t len, size_t *pos) {
    /* Iterative JSON value validator/skipper (stack depth up to 16) */
    enum { ST_VAL = 0, ST_OBJ_KEY_OR_END, ST_OBJ_COLON, ST_OBJ_COMMA_OR_END, ST_ARR_VAL_OR_END, ST_ARR_COMMA_OR_END };
    uint8_t stk[16];
    int sp = 0;
    stk[0] = ST_VAL;
    size_t p = *pos;

    while (sp >= 0) {
        p = json_skip_ws(s, len, p);
        if (p >= len) return false;
        uint8_t st = stk[sp];

        if (st == ST_OBJ_KEY_OR_END) {
            if (s[p] == '}') { p++; sp--; continue; }
            if (!json_read_string(s, len, &p, NULL, 0U)) return false;
            stk[sp] = ST_OBJ_COLON;
            continue;
        }
        if (st == ST_OBJ_COLON) {
            if (s[p] != ':') return false;
            p++;
            stk[sp] = ST_OBJ_COMMA_OR_END;
            if (sp + 1 >= 16) return false;
            stk[++sp] = ST_VAL;
            continue;
        }
        if (st == ST_OBJ_COMMA_OR_END) {
            if (s[p] == '}') { p++; sp--; continue; }
            if (s[p] != ',') return false;
            p++;
            p = json_skip_ws(s, len, p);
            if (!json_read_string(s, len, &p, NULL, 0U)) return false;
            stk[sp] = ST_OBJ_COLON;
            continue;
        }
        if (st == ST_ARR_VAL_OR_END) {
            if (s[p] == ']') { p++; sp--; continue; }
            stk[sp] = ST_ARR_COMMA_OR_END;
            if (sp + 1 >= 16) return false;
            stk[++sp] = ST_VAL;
            continue;
        }
        if (st == ST_ARR_COMMA_OR_END) {
            if (s[p] == ']') { p++; sp--; continue; }
            if (s[p] != ',') return false;
            p++;
            if (sp + 1 >= 16) return false;
            stk[++sp] = ST_VAL;
            continue;
        }

        /* ST_VAL */
        char c = s[p];
        if (c == '"') {
            if (!json_read_string(s, len, &p, NULL, 0U)) return false;
            sp--;
        } else if (c == '{') {
            p++;
            stk[sp] = ST_OBJ_KEY_OR_END;
        } else if (c == '[') {
            p++;
            stk[sp] = ST_ARR_VAL_OR_END;
        } else if (c == 't' && p + 4U <= len && memcmp(&s[p], "true", 4) == 0) {
            p += 4U;
            sp--;
        } else if (c == 'f' && p + 5U <= len && memcmp(&s[p], "false", 5) == 0) {
            p += 5U;
            sp--;
        } else if (c == 'n' && p + 4U <= len && memcmp(&s[p], "null", 4) == 0) {
            p += 4U;
            sp--;
        } else if (c == '-' || (c >= '0' && c <= '9')) {
            if (!json_parse_number(s, len, &p, NULL)) return false;
            sp--;
        } else {
            return false;
        }
    }
    *pos = p;
    return true;
}

static void normalize_rel_path(char *p) {
    if (!p) return;
    for (size_t i = 0U; p[i] != '\0'; i++) {
        if (p[i] == '\\') p[i] = '/';
    }
    size_t lead = 0U;
    while (p[lead] == '/') lead++;
    if (lead > 0U) {
        size_t len = strlen(p + lead);
        memmove(p, p + lead, len + 1U);
    }
    size_t len = strlen(p);
    while (len > 0U && p[len - 1U] == '/') {
        p[--len] = '\0';
    }
}

typedef struct {
    char     path[200];
    char     title[64];
    char     artist[64];
    uint16_t bpm_x100;
} fat32_pl_item_t;

typedef bool (*fat32_pl_cb_t)(uint16_t idx, const fat32_pl_item_t *item, void *ctx);

static bool fat32_playlist_iterate(const char *json, size_t len, fat32_pl_cb_t cb, void *ctx) {
    if (!json || len == 0U) return false;
    if (cb != NULL && !fat32_playlist_iterate(json, len, NULL, NULL)) {
        return false;
    }
    size_t p = json_skip_ws(json, len, 0U);
    if (p >= len) return false;

    bool is_top_obj = false;
    bool found_tracks = false;
    size_t arr_start = 0U;

    if (json[p] == '[') {
        arr_start = p;
        found_tracks = true;
    } else if (json[p] == '{') {
        is_top_obj = true;
        p++;
        for (;;) {
            p = json_skip_ws(json, len, p);
            if (p >= len) return false;
            if (json[p] == '}') { p++; break; }
            char key[24];
            if (!json_read_string(json, len, &p, key, sizeof(key))) return false;
            p = json_skip_ws(json, len, p);
            if (p >= len || json[p] != ':') return false;
            p = json_skip_ws(json, len, p + 1U);
            if (p >= len) return false;
            if (strcmp(key, "tracks") == 0 && json[p] == '[') {
                arr_start = p;
                found_tracks = true;
                if (!json_skip_value(json, len, &p)) return false;
            } else {
                if (!json_skip_value(json, len, &p)) return false;
            }
            p = json_skip_ws(json, len, p);
            if (p >= len) return false;
            if (json[p] == ',') { p++; continue; }
            if (json[p] == '}') { p++; break; }
            return false;
        }
        p = json_skip_ws(json, len, p);
        if (p != len) return false;
    } else {
        return false;
    }

    if (!found_tracks) return true; /* valid JSON with no tracks array */

    p = arr_start + 1U;
    uint16_t idx = 0U;
    for (;;) {
        p = json_skip_ws(json, len, p);
        if (p >= len) return false;
        if (json[p] == ']') { p++; break; }
        if (json[p] != '{') return false;
        p++;

        fat32_pl_item_t item;
        memset(&item, 0, sizeof(item));
        for (;;) {
            p = json_skip_ws(json, len, p);
            if (p >= len) return false;
            if (json[p] == '}') { p++; break; }
            char key[24];
            if (!json_read_string(json, len, &p, key, sizeof(key))) return false;
            p = json_skip_ws(json, len, p);
            if (p >= len || json[p] != ':') return false;
            p = json_skip_ws(json, len, p + 1U);
            if (p >= len) return false;

            if ((strcmp(key, "path") == 0 || strcmp(key, "folder") == 0) && json[p] == '"') {
                if (!json_read_string(json, len, &p, item.path, sizeof(item.path))) return false;
                normalize_rel_path(item.path);
            } else if (strcmp(key, "title") == 0 && json[p] == '"') {
                if (!json_read_string(json, len, &p, item.title, sizeof(item.title))) return false;
            } else if (strcmp(key, "artist") == 0 && json[p] == '"') {
                if (!json_read_string(json, len, &p, item.artist, sizeof(item.artist))) return false;
            } else if (strcmp(key, "bpm") == 0 && (json[p] == '-' || (json[p] >= '0' && json[p] <= '9'))) {
                double bv = 0.0;
                if (!json_parse_number(json, len, &p, &bv)) return false;
                if (bv > 0.0 && bv <= 655.0) {
                    item.bpm_x100 = (uint16_t)(bv * 100.0 + 0.5);
                }
            } else if (strcmp(key, "bpm_x100") == 0 && (json[p] == '-' || (json[p] >= '0' && json[p] <= '9'))) {
                double bv = 0.0;
                if (!json_parse_number(json, len, &p, &bv)) return false;
                if (bv > 0.0 && bv <= 65535.0) {
                    item.bpm_x100 = (uint16_t)(bv + 0.5);
                }
            } else {
                if (!json_skip_value(json, len, &p)) return false;
            }

            p = json_skip_ws(json, len, p);
            if (p >= len) return false;
            if (json[p] == ',') { p++; continue; }
            if (json[p] == '}') { p++; break; }
            return false;
        }

        if (cb && item.path[0] != '\0') {
            if (!cb(idx, &item, ctx)) {
                return true; /* early stop requested by caller */
            }
        }
        if (idx < 0xFFFEU) idx++;

        p = json_skip_ws(json, len, p);
        if (p >= len) return false;
        if (json[p] == ',') { p++; continue; }
        if (json[p] == ']') { p++; break; }
        return false;
    }

    if (!is_top_obj) {
        p = json_skip_ws(json, len, p);
        if (p != len) return false;
    }
    return true;
}

typedef struct {
    const char *rel_path;
    uint16_t    rank;
    uint16_t    bpm_x100;
    char        title[64];
    char        artist[64];
    bool        matched;
} pl_match_ctx_t;

static bool pl_match_cb(uint16_t idx, const fat32_pl_item_t *item, void *ctx_v) {
    pl_match_ctx_t *ctx = (pl_match_ctx_t *)ctx_v;
    if (strcasecmp_ascii(item->path, ctx->rel_path) == 0) {
        ctx->matched = true;
        ctx->rank = idx;
        ctx->bpm_x100 = item->bpm_x100;
        memcpy(ctx->title, item->title, sizeof(ctx->title));
        memcpy(ctx->artist, item->artist, sizeof(ctx->artist));
        return false;
    }
    return true;
}

/* =========================== Audio Header Probing =========================== */

typedef struct {
    uint8_t  codec;
    uint8_t  channels;
    uint8_t  bits_per_sample;
    uint16_t block_param;
    uint32_t sample_rate;
    uint32_t total_frames;
} fat32_audio_probe_t;

static bool match_audio_ext(const char *name, bool is_stem, uint8_t *out_codec) {
    if (ends_with_ci(name, ".ima.wav")) {
        *out_codec = R1_CODEC_IMA;
        return true;
    }
    if (ends_with_ci(name, ".wav")) {
        *out_codec = R1_CODEC_WAV;
        return true;
    }
    if (ends_with_ci(name, ".qoa")) {
        *out_codec = R1_CODEC_QOA;
        return true;
    }
    if (ends_with_ci(name, ".flac")) {
        *out_codec = R1_CODEC_FLAC;
        return true;
    }
    if (!is_stem && ends_with_ci(name, ".mp3")) {
        *out_codec = R1_CODEC_MP3;
        return true;
    }
    return false;
}

static bool probe_audio_file(const emmc_unified_album_t *album,
                             uint32_t first_clus,
                             uint32_t file_size,
                             const char *name,
                             bool is_stem,
                             uint8_t probe_buf[4096],
                             fat_sec_cache_t *fcache,
                             fat32_audio_probe_t *out) {
    uint8_t codec = 0U;
    if (!match_audio_ext(name, is_stem, &codec)) return false;

    size_t want = (codec == R1_CODEC_FLAC || codec == R1_CODEC_MP3)
                      ? 4096U
                      : ((codec == R1_CODEC_QOA) ? 512U : 2048U);
    size_t got = 0U;
    if (!fat32_read_file_to_buf(album, first_clus, file_size, fcache, probe_buf, want, &got)) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->codec = codec;

    if (codec == R1_CODEC_WAV || codec == R1_CODEC_IMA) {
        r1_wav_info_t wi;
        if (!r1_wav_parse_header(probe_buf, got, &wi)) return false;
        if (wi.channels == 0U || wi.channels > 2U) return false;
        if (is_stem && wi.sample_rate != 48000U) return false;
        if (codec == R1_CODEC_IMA) {
            if (wi.format_tag != 0x0011U || wi.block_align == 0U || wi.block_align > 2048U) {
                return false;
            }
            out->block_param = wi.block_align;
        } else {
            if (wi.format_tag != 0x0001U || (wi.bits_per_sample != 16U && wi.bits_per_sample != 24U)) {
                return false;
            }
            out->block_param = wi.block_align;
        }
        out->channels = (uint8_t)wi.channels;
        out->bits_per_sample = (uint8_t)wi.bits_per_sample;
        out->sample_rate = wi.sample_rate;
        out->total_frames = wi.total_frames;
        return true;
    }

    if (codec == R1_CODEC_QOA) {
        if (got < 16U) return false;
        r1_qoa_file_hdr_t fh;
        r1_qoa_frame_hdr_t fr;
        if (!r1_qoa_parse_header(probe_buf, &fh)) return false;
        if (!r1_qoa_parse_frame_hdr(probe_buf + 8U, &fr)) return false;
        if (fr.channels == 0U || fr.channels > 2U) return false;
        if (is_stem && fr.sample_rate != 48000U) return false;
        out->channels = fr.channels;
        out->bits_per_sample = 16U;
        out->sample_rate = fr.sample_rate;
        out->total_frames = fh.total_samples;
        return true;
    }

    if (codec == R1_CODEC_FLAC) {
        r1_flac_streaminfo_t si;
        if (!r1_flac_parse_streaminfo(probe_buf, got, &si)) return false;
        if (si.channels == 0U || si.channels > R1_FLAC_MAX_CH) return false;
        uint16_t max_bs = is_stem ? R1_FLAC_PROFILE_A_BS : R1_FLAC_PROFILE_B_BS;
        if (si.max_blocksize == 0U || si.max_blocksize > max_bs) return false;
        if (is_stem && si.sample_rate != 48000U) return false;
        out->channels = si.channels;
        out->bits_per_sample = si.bits_per_sample;
        out->block_param = si.max_blocksize;
        out->sample_rate = si.sample_rate;
        out->total_frames = si.total_samples;
        return true;
    }

    if (codec == R1_CODEC_MP3) {
        if (is_stem) return false;
        uint32_t id3_skip = r1_mp3_parse_id3v2(probe_buf, got, NULL, NULL);
        r1_mp3_info_t mi;
        bool ok = false;
        if (id3_skip < (uint32_t)got) {
            ok = r1_mp3_probe_audio(probe_buf + id3_skip, got - id3_skip, id3_skip, file_size, &mi);
        } else if (id3_skip < file_size) {
            /* Skip large ID3v2 tags / embedded artwork in O(1) cluster walks */
            size_t got2 = 0U;
            if (fat32_read_file_at(album, first_clus, file_size, id3_skip, fcache, probe_buf, 4096U, &got2)) {
                ok = r1_mp3_probe_audio(probe_buf, got2, id3_skip, file_size, &mi);
            }
        }
        if (!ok || mi.channels == 0U || mi.channels > 2U || mi.sample_rate == 0U) {
            return false;
        }
        out->channels = mi.channels;
        out->bits_per_sample = 16U;
        out->block_param = mi.bitrate_kbps;
        out->sample_rate = mi.sample_rate;
        out->total_frames = mi.total_frames;
        return true;
    }

    return false;
}

/* =========================== Track Discovery =========================== */

typedef struct {
    emmc_unified_song_t song;          /* 52 B */
    char                rel_path[200]; /* 200 B */
    uint16_t            playlist_rank; /* 2 B */
    uint16_t            pad;           /* 2 B */
} fat32_cand_t;

_Static_assert(sizeof(fat32_cand_t) == 256U, "fat32_cand_t must be 256 B");
_Static_assert(EMMC_UNIFIED_MAX_SONGS * sizeof(fat32_cand_t) <= (4U * EMMC_STOCK_SECTOR_SIZE),
               "128 candidates must fit inside arena.sector_ring[4..7]");

typedef struct {
    uint32_t tracks_clus;
    uint32_t stems_clus;
    uint32_t playlist_clus;
    uint32_t playlist_size;
} root_scan_ctx_t;

static bool root_find_special_cb(const fat32_dir_entry_t *ent, void *ctx_v) {
    root_scan_ctx_t *ctx = (root_scan_ctx_t *)ctx_v;
    if (ent->is_dir) {
        if (strcasecmp_ascii(ent->lfn, "tracks") == 0 && ctx->tracks_clus == 0U) {
            ctx->tracks_clus = ent->first_clus;
        } else if (strcasecmp_ascii(ent->lfn, "stems") == 0 && ctx->stems_clus == 0U) {
            ctx->stems_clus = ent->first_clus;
        }
    } else {
        if (strcasecmp_ascii(ent->lfn, "playlist.json") == 0 && ctx->playlist_clus == 0U) {
            ctx->playlist_clus = ent->first_clus;
            ctx->playlist_size = ent->file_size;
        }
    }
    return true;
}

static int cand_cmp(const fat32_cand_t *a, const fat32_cand_t *b) {
    if (a->playlist_rank != b->playlist_rank) {
        return (a->playlist_rank < b->playlist_rank) ? -1 : 1;
    }
    return fat32_natcasecmp(a->rel_path, b->rel_path);
}

typedef struct {
    emmc_unified_album_t *album;
    emmc_deck_arena_t    *arena;
    fat_sec_cache_t      *fcache;
    fat32_cand_t         *cands;
    uint8_t               cand_count;
    const char           *playlist_json;
    size_t                playlist_len;
    const char           *dir_prefix;
    uint32_t              parent_clus;
    uint8_t               stems_ord;
} mount_scan_ctx_t;

static void add_candidate(mount_scan_ctx_t *mctx, fat32_cand_t *cand) {
    cand->playlist_rank = 0xFFFFU;
    if (mctx->playlist_len > 0U) {
        pl_match_ctx_t pm;
        memset(&pm, 0, sizeof(pm));
        pm.rel_path = cand->rel_path;
        if (fat32_playlist_iterate(mctx->playlist_json, mctx->playlist_len, pl_match_cb, &pm) && pm.matched) {
            cand->playlist_rank = pm.rank;
            if (pm.bpm_x100 > 0U) {
                cand->song.bpm_x100 = pm.bpm_x100;
            }
        }
    }
    if (mctx->cand_count < EMMC_UNIFIED_MAX_SONGS) {
        mctx->cands[mctx->cand_count++] = *cand;
        return;
    }
    /* Replace worst candidate if the new one sorts earlier (e.g. listed in playlist.json) */
    uint8_t worst = 0U;
    for (uint8_t i = 1U; i < mctx->cand_count; i++) {
        if (cand_cmp(&mctx->cands[i], &mctx->cands[worst]) > 0) {
            worst = i;
        }
    }
    if (cand_cmp(cand, &mctx->cands[worst]) < 0) {
        mctx->cands[worst] = *cand;
    }
}

static bool scan_stereo_cb(const fat32_dir_entry_t *ent, void *ctx_v) {
    mount_scan_ctx_t *mctx = (mount_scan_ctx_t *)ctx_v;
    if (ent->is_dir) return true;

    fat32_audio_probe_t pr;
    uint8_t *probe_buf = &mctx->arena->sector_ring[0][4096];
    if (!probe_audio_file(mctx->album, ent->first_clus, ent->file_size, ent->lfn, false,
                          probe_buf, mctx->fcache, &pr)) {
        return true;
    }

    fat32_cand_t cand;
    memset(&cand, 0, sizeof(cand));
    cand.song.stream_lba512[0] = ent->first_clus;
    cand.song.stream_bytes[0] = ent->file_size;
    /* Store O(1) metadata location in unused slots [1..3] for 1-stream tracks */
    cand.song.stream_lba512[1] = ent->dir_lba512;
    cand.song.stream_lba512[2] = ent->entry_idx;
    cand.song.stream_lba512[3] = mctx->parent_clus;
    cand.song.total_frames = pr.total_frames;
    cand.song.sample_rate = pr.sample_rate;
    cand.song.block_param = pr.block_param;
    cand.song.codec = pr.codec;
    cand.song.stream_count = 1U;
    cand.song.channels_per_str = pr.channels;
    cand.song.bits_per_sample = pr.bits_per_sample;
    cand.song.origin = R1_SONG_ORIGIN_FAT32;
    cand.song.origin_idx = 0U;

    size_t p_len = strlen(mctx->dir_prefix);
    size_t l_len = strlen(ent->lfn);
    if (p_len + l_len >= sizeof(cand.rel_path)) {
        l_len = sizeof(cand.rel_path) - 1U - p_len;
    }
    memcpy(cand.rel_path, mctx->dir_prefix, p_len);
    memcpy(cand.rel_path + p_len, ent->lfn, l_len);
    cand.rel_path[p_len + l_len] = '\0';

    add_candidate(mctx, &cand);
    return true;
}

typedef struct {
    char     name[64];
    uint32_t first_clus;
    uint32_t file_size;
    uint32_t total_frames;
    uint16_t block_param;
    uint8_t  codec;
    uint8_t  channels;
    uint8_t  bits_per_sample;
} stem_file_t;

typedef struct {
    mount_scan_ctx_t *mctx;
    stem_file_t       stems[4];
    uint8_t           count;
    bool              invalid;
} stem_folder_ctx_t;

static bool scan_stem_file_cb(const fat32_dir_entry_t *ent, void *ctx_v) {
    stem_folder_ctx_t *sctx = (stem_folder_ctx_t *)ctx_v;
    if (ent->is_dir) return true;

    uint8_t ext_codec = 0U;
    if (!match_audio_ext(ent->lfn, true, &ext_codec)) {
        return true; /* ignore non-audio sidecar files */
    }
    if (sctx->count >= 4U) {
        sctx->invalid = true; /* != 4 valid stems */
        return false;
    }

    fat32_audio_probe_t pr;
    uint8_t *probe_buf = &sctx->mctx->arena->sector_ring[0][4096];
    if (!probe_audio_file(sctx->mctx->album, ent->first_clus, ent->file_size, ent->lfn, true,
                          probe_buf, sctx->mctx->fcache, &pr)) {
        sctx->invalid = true;
        return false;
    }
    if (sctx->count > 0U && pr.codec != sctx->stems[0].codec) {
        sctx->invalid = true; /* mixed codecs rejected */
        return false;
    }

    stem_file_t *sf = &sctx->stems[sctx->count++];
    size_t nl = strlen(ent->lfn);
    if (nl >= sizeof(sf->name)) nl = sizeof(sf->name) - 1U;
    memcpy(sf->name, ent->lfn, nl);
    sf->name[nl] = '\0';
    sf->first_clus = ent->first_clus;
    sf->file_size = ent->file_size;
    sf->total_frames = pr.total_frames;
    sf->block_param = pr.block_param;
    sf->codec = pr.codec;
    sf->channels = pr.channels;
    sf->bits_per_sample = pr.bits_per_sample;
    return true;
}

static bool scan_stems_dir_cb(const fat32_dir_entry_t *ent, void *ctx_v) {
    mount_scan_ctx_t *mctx = (mount_scan_ctx_t *)ctx_v;
    if (!ent->is_dir) return true;
    if (mctx->stems_ord == 0xFFU) return false;
    uint8_t this_ord = mctx->stems_ord++;

    stem_folder_ctx_t sctx;
    memset(&sctx, 0, sizeof(sctx));
    sctx.mctx = mctx;
    /* Use sector_ring[0][512..1023] for inner dir read so outer [0..511] stays intact */
    if (!fat32_dir_iter(mctx->album, ent->first_clus, &mctx->arena->sector_ring[0][512],
                        mctx->fcache, scan_stem_file_cb, &sctx)) {
        return true;
    }
    if (sctx.invalid || sctx.count != 4U) {
        return true;
    }

    /* Sort the 4 stems in natural numeric / case-insensitive order */
    for (uint8_t i = 0U; i < 4U; i++) {
        for (uint8_t j = (uint8_t)(i + 1U); j < 4U; j++) {
            if (fat32_natcasecmp(sctx.stems[j].name, sctx.stems[i].name) < 0) {
                stem_file_t tmp = sctx.stems[i];
                sctx.stems[i] = sctx.stems[j];
                sctx.stems[j] = tmp;
            }
        }
    }

    fat32_cand_t cand;
    memset(&cand, 0, sizeof(cand));
    for (uint8_t s = 0U; s < 4U; s++) {
        cand.song.stream_lba512[s] = sctx.stems[s].first_clus;
        cand.song.stream_bytes[s] = sctx.stems[s].file_size;
    }
    cand.song.total_frames = sctx.stems[0].total_frames;
    cand.song.sample_rate = 48000U;
    cand.song.block_param = sctx.stems[0].block_param;
    cand.song.codec = sctx.stems[0].codec;
    cand.song.stream_count = 4U;
    cand.song.channels_per_str = sctx.stems[0].channels;
    cand.song.bits_per_sample = sctx.stems[0].bits_per_sample;
    cand.song.origin = R1_SONG_ORIGIN_FAT32;
    cand.song.origin_idx = this_ord;

    static const char k_stems_pfx[] = "stems/";
    size_t p_len = sizeof(k_stems_pfx) - 1U;
    size_t l_len = strlen(ent->lfn);
    if (p_len + l_len >= sizeof(cand.rel_path)) {
        l_len = sizeof(cand.rel_path) - 1U - p_len;
    }
    memcpy(cand.rel_path, k_stems_pfx, p_len);
    memcpy(cand.rel_path + p_len, ent->lfn, l_len);
    cand.rel_path[p_len + l_len] = '\0';

    add_candidate(mctx, &cand);
    return true;
}

__attribute__((noinline)) bool emmc_fat32_probe_and_mount(emmc_unified_album_t *album,
                                                          emmc_deck_arena_t *arena,
                                                          bool stem_only_mode) {
    if (!album || !arena || !hal_emmc_is_ready()) return false;

    emmc_unified_album_t vol;
    memset(&vol, 0, sizeof(vol));
    if (!fat32_mount_vol(&vol, arena->sector_ring[0])) {
        return false;
    }

    *album = vol;
    album->album_flags = EMMC_ALBUM_FLAG_FAT32;

    fat_sec_cache_t fcache;
    fcache.buf = arena->sector_ring[1];
    fcache.lba = 0xFFFFFFFFUL;

    root_scan_ctx_t rctx;
    memset(&rctx, 0, sizeof(rctx));
    (void)fat32_dir_iter(album, album->fat32.root_clus, arena->sector_ring[0],
                         &fcache, root_find_special_cb, &rctx);

    const char *pl_json = NULL;
    size_t pl_len = 0U;
    if (rctx.playlist_clus >= 2U && rctx.playlist_size > 0U && rctx.playlist_size <= FAT32_MAX_PLAYLIST) {
        size_t got = 0U;
        if (fat32_read_file_to_buf(album, rctx.playlist_clus, rctx.playlist_size, &fcache,
                                   arena->sector_ring[2], FAT32_MAX_PLAYLIST, &got)) {
            if (fat32_playlist_iterate((const char *)arena->sector_ring[2], got, NULL, NULL)) {
                pl_json = (const char *)arena->sector_ring[2];
                pl_len = got;
            }
        }
    }

    mount_scan_ctx_t mctx;
    memset(&mctx, 0, sizeof(mctx));
    mctx.album = album;
    mctx.arena = arena;
    mctx.fcache = &fcache;
    mctx.cands = (fat32_cand_t *)arena->sector_ring[4];
    mctx.playlist_json = pl_json;
    mctx.playlist_len = pl_len;

    if (!stem_only_mode) {
        if (rctx.tracks_clus >= 2U) {
            mctx.dir_prefix = "tracks/";
            mctx.parent_clus = rctx.tracks_clus;
            (void)fat32_dir_iter(album, rctx.tracks_clus, arena->sector_ring[0],
                                 &fcache, scan_stereo_cb, &mctx);
        }
        mctx.dir_prefix = "";
        mctx.parent_clus = album->fat32.root_clus;
        (void)fat32_dir_iter(album, album->fat32.root_clus, arena->sector_ring[0],
                             &fcache, scan_stereo_cb, &mctx);
    }

    if (rctx.stems_clus >= 2U) {
        (void)fat32_dir_iter(album, rctx.stems_clus, arena->sector_ring[0],
                             &fcache, scan_stems_dir_cb, &mctx);
    }

    /* Insertion sort (<= 128 items, deterministic, zero recursion) */
    for (uint8_t i = 1U; i < mctx.cand_count; i++) {
        fat32_cand_t key = mctx.cands[i];
        int j = (int)i - 1;
        while (j >= 0 && cand_cmp(&mctx.cands[j], &key) > 0) {
            mctx.cands[j + 1] = mctx.cands[j];
            j--;
        }
        mctx.cands[j + 1] = key;
    }

    album->num_songs = mctx.cand_count;
    for (uint8_t i = 0U; i < mctx.cand_count; i++) {
        album->songs[i] = mctx.cands[i].song;
        if (album->songs[i].stream_count == 4U) {
            album->album_flags |= EMMC_ALBUM_FLAG_STEMS;
        }
    }
    if (album->num_songs > 0U) {
        album->album_flags |= EMMC_ALBUM_FLAG_VALID;
    }
    return true;
}

/* =========================== Track Metadata Resolution =========================== */

static void strip_audio_ext_inplace(char *s) {
    static const char *const k_exts[] = { ".ima.wav", ".flac", ".qoa", ".wav", ".mp3" };
    size_t sl = strlen(s);
    for (size_t i = 0U; i < sizeof(k_exts) / sizeof(k_exts[0]); i++) {
        size_t xl = strlen(k_exts[i]);
        if (sl > xl && strcasecmp_ascii(s + sl - xl, k_exts[i]) == 0) {
            s[sl - xl] = '\0';
            return;
        }
    }
}

static void parse_lfn_artist_title(const char *raw_name,
                                   bool is_stem_folder,
                                   char artist_out[28],
                                   char title_out[28]) {
    char buf[256];
    size_t nl = strlen(raw_name);
    if (nl >= sizeof(buf)) nl = sizeof(buf) - 1U;
    memcpy(buf, raw_name, nl);
    buf[nl] = '\0';
    if (!is_stem_folder) {
        strip_audio_ext_inplace(buf);
    }

    /* Strip optional 1..3 digit numeric prefix (e.g. "01_Artist - Title") */
    const char *p = buf;
    size_t d = 0U;
    while (p[d] >= '0' && p[d] <= '9' && d < 3U) d++;
    if (d > 0U && p[d] == '_' && p[d + 1U] != '\0') {
        p += d + 1U;
    }

    const char *sep = strstr(p, " - ");
    if (sep && sep > p && sep[3] != '\0') {
        char art_tmp[256];
        size_t al = (size_t)(sep - p);
        if (al >= sizeof(art_tmp)) al = sizeof(art_tmp) - 1U;
        memcpy(art_tmp, p, al);
        art_tmp[al] = '\0';
        utf8_copy_trunc27(artist_out, art_tmp);
        utf8_copy_trunc27(title_out, sep + 3U);
    } else {
        artist_out[0] = '\0';
        utf8_copy_trunc27(title_out, p);
    }
}

static bool fat32_read_entry_lfn_o1(const emmc_unified_album_t *album,
                                    uint32_t dir_lba,
                                    uint8_t entry_idx,
                                    uint32_t parent_clus,
                                    uint8_t sec512[512],
                                    fat_sec_cache_t *fcache,
                                    char out_lfn[256]) {
    if (entry_idx >= 16U || !hal_emmc_read_blocks(dir_lba, 1U, sec512)) {
        return false;
    }
    const uint8_t *target_de = &sec512[(size_t)entry_idx * 32U];
    if (target_de[0] == 0x00U || target_de[0] == 0xE5U ||
        (target_de[11] & FAT32_ATTR_LN_MASK) == FAT32_ATTR_LONG_NAME) {
        return false;
    }

    /* Fast path: if entry_idx > 0 and preceding entry is not an LFN, SFN-only! */
    if (entry_idx > 0U &&
        (sec512[(size_t)(entry_idx - 1U) * 32U + 11U] & FAT32_ATTR_LN_MASK) != FAT32_ATTR_LONG_NAME) {
        char sfn[13];
        build_sfn(target_de, sfn);
        memcpy(out_lfn, sfn, sizeof(sfn));
        return true;
    }

    /* Fast path: attempt single-sector LFN assembly across entries [0..entry_idx] */
    if (entry_idx > 0U) {
        uint16_t lfn_u16[260];
        bool lfn_active = false;
        uint8_t lfn_expected_seq = 0U;
        uint8_t lfn_total_seqs = 0U;
        uint8_t lfn_checksum = 0U;
        for (uint8_t e = 0U; e <= entry_idx; e++) {
            const uint8_t *de = &sec512[(size_t)e * 32U];
            if (de[0] == 0x00U || de[0] == 0xE5U) {
                lfn_active = false;
                continue;
            }
            if ((de[11] & FAT32_ATTR_LN_MASK) == FAT32_ATTR_LONG_NAME) {
                uint8_t ord = de[0];
                if ((ord & 0x40U) != 0U) {
                    uint8_t cnt = ord & 0x1FU;
                    if (cnt == 0U || cnt > 20U || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                        lfn_active = false;
                        continue;
                    }
                    memset(lfn_u16, 0xFF, sizeof(lfn_u16));
                    lfn_active = true;
                    lfn_expected_seq = cnt;
                    lfn_total_seqs = cnt;
                    lfn_checksum = de[13];
                    lfn_extract_u16(de, &lfn_u16[(size_t)(cnt - 1U) * 13U]);
                } else {
                    if (!lfn_active || ord == 0U || ord != (uint8_t)(lfn_expected_seq - 1U) ||
                        de[13] != lfn_checksum || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                        lfn_active = false;
                        continue;
                    }
                    lfn_expected_seq = ord;
                    lfn_extract_u16(de, &lfn_u16[(size_t)(ord - 1U) * 13U]);
                }
            } else if (e < entry_idx) {
                lfn_active = false;
            }
        }
        uint8_t sum = sfn_checksum(target_de);
        if (lfn_active && lfn_expected_seq == 1U && sum == lfn_checksum) {
            utf16_to_utf8(lfn_u16, (size_t)lfn_total_seqs * 13U, out_lfn, 256U);
            if (out_lfn[0] != '\0') return true;
        }
    }

    /* Fallback: LFN straddled sector boundary -> walk parent directory cluster chain */
    if (!fat32_clus_valid(album, parent_clus)) {
        char sfn[13];
        build_sfn(target_de, sfn);
        memcpy(out_lfn, sfn, sizeof(sfn));
        return true;
    }

    /* Inline matching inside parent_clus */
    uint16_t lfn_u16[260];
    bool lfn_active = false;
    uint8_t lfn_expected_seq = 0U;
    uint8_t lfn_total_seqs = 0U;
    uint8_t lfn_checksum = 0U;
    uint32_t clus = parent_clus;
    uint32_t steps = 0U;
    while (steps < album->fat32.total_clusters) {
        if (!fat32_clus_valid(album, clus)) break;
        uint32_t clus_lba = fat32_clus_to_lba(album, clus);
        for (uint8_t sec = 0U; sec < album->sec_per_clus; sec++) {
            uint32_t lba = clus_lba + (uint32_t)sec;
            if (!hal_emmc_read_blocks(lba, 1U, sec512)) return false;
            (void)hal_audio_service();
            bsp_wdt_feed();
            for (uint8_t e = 0U; e < 16U; e++) {
                const uint8_t *de = &sec512[(size_t)e * 32U];
                if (de[0] == 0x00U) return false;
                if (de[0] == 0xE5U) { lfn_active = false; continue; }
                if ((de[11] & FAT32_ATTR_LN_MASK) == FAT32_ATTR_LONG_NAME) {
                    uint8_t ord = de[0];
                    if ((ord & 0x40U) != 0U) {
                        uint8_t cnt = ord & 0x1FU;
                        if (cnt == 0U || cnt > 20U || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                            lfn_active = false; continue;
                        }
                        memset(lfn_u16, 0xFF, sizeof(lfn_u16));
                        lfn_active = true;
                        lfn_expected_seq = cnt;
                        lfn_total_seqs = cnt;
                        lfn_checksum = de[13];
                        lfn_extract_u16(de, &lfn_u16[(size_t)(cnt - 1U) * 13U]);
                    } else {
                        if (!lfn_active || ord == 0U || ord != (uint8_t)(lfn_expected_seq - 1U) ||
                            de[13] != lfn_checksum || de[12] != 0U || rd_le16(&de[26]) != 0U) {
                            lfn_active = false; continue;
                        }
                        lfn_expected_seq = ord;
                        lfn_extract_u16(de, &lfn_u16[(size_t)(ord - 1U) * 13U]);
                    }
                    continue;
                }
                if (lba == dir_lba && e == entry_idx) {
                    if (lfn_active && lfn_expected_seq == 1U && sfn_checksum(de) == lfn_checksum) {
                        utf16_to_utf8(lfn_u16, (size_t)lfn_total_seqs * 13U, out_lfn, 256U);
                        if (out_lfn[0] != '\0') return true;
                    }
                    char sfn[13];
                    build_sfn(de, sfn);
                    memcpy(out_lfn, sfn, sizeof(sfn));
                    return true;
                }
                lfn_active = false;
            }
        }
        steps++;
        uint32_t next_c = 0U;
        bool eof = false;
        if (!fat32_next_cluster(album, clus, fcache, &next_c, &eof) || eof) break;
        clus = next_c;
    }
    return false;
}

typedef struct {
    uint8_t target_ord;
    uint8_t cur_ord;
    bool    found;
    char    lfn[256];
} stem_ord_ctx_t;

static bool stem_ord_cb(const fat32_dir_entry_t *ent, void *ctx_v) {
    stem_ord_ctx_t *ctx = (stem_ord_ctx_t *)ctx_v;
    if (!ent->is_dir) return true;
    if (ctx->cur_ord == ctx->target_ord) {
        size_t ll = strlen(ent->lfn);
        if (ll >= sizeof(ctx->lfn)) ll = sizeof(ctx->lfn) - 1U;
        memcpy(ctx->lfn, ent->lfn, ll);
        ctx->lfn[ll] = '\0';
        ctx->found = true;
        return false;
    }
    if (ctx->cur_ord < 0xFFU) ctx->cur_ord++;
    return true;
}

__attribute__((noinline)) bool emmc_fat32_read_song_meta(const emmc_unified_album_t *album,
                                                         uint32_t song_idx,
                                                         emmc_deck_arena_t *arena,
                                                         emmc_active_track_meta_t *out_meta) {
    if (!album || !emmc_album_is_fat32(album) || !arena || !out_meta || song_idx >= album->num_songs) {
        return false;
    }
    const emmc_unified_song_t *s = &album->songs[song_idx];
    if (s->origin != R1_SONG_ORIGIN_FAT32) return false;

    memset(out_meta, 0, sizeof(*out_meta));
    out_meta->valid = true;
    out_meta->codec = s->codec;
    out_meta->stream_count = (s->stream_count == 4U) ? 4U : 1U;
    out_meta->channels_per_str = s->channels_per_str;
    out_meta->bits_per_sample = s->bits_per_sample;
    out_meta->flags = s->flags;
    out_meta->bpm_x100 = s->bpm_x100;
    out_meta->sample_rate = s->sample_rate;
    out_meta->total_frames = s->total_frames;
    out_meta->duration_ms = (s->sample_rate > 0U)
                                ? (uint32_t)(((uint64_t)s->total_frames * 1000ULL) / s->sample_rate)
                                : 0U;

    fat_sec_cache_t fcache;
    fcache.buf = arena->sector_ring[1];
    fcache.lba = 0xFFFFFFFFUL;

    char lfn[256];
    lfn[0] = '\0';
    char rel_path[200];
    rel_path[0] = '\0';
    bool is_stem = (s->stream_count == 4U);

    root_scan_ctx_t rctx;
    memset(&rctx, 0, sizeof(rctx));
    bool have_rctx = false;

    if (!is_stem) {
        if (fat32_read_entry_lfn_o1(album, s->stream_lba512[1], (uint8_t)s->stream_lba512[2],
                                    s->stream_lba512[3], arena->sector_ring[0], &fcache, lfn)) {
            const char *pfx = (s->stream_lba512[3] == album->fat32.root_clus) ? "" : "tracks/";
            size_t pl = strlen(pfx);
            size_t ll = strlen(lfn);
            if (pl + ll >= sizeof(rel_path)) ll = sizeof(rel_path) - 1U - pl;
            memcpy(rel_path, pfx, pl);
            memcpy(rel_path + pl, lfn, ll);
            rel_path[pl + ll] = '\0';
        }
    } else {
        (void)fat32_dir_iter(album, album->fat32.root_clus, arena->sector_ring[0],
                             &fcache, root_find_special_cb, &rctx);
        have_rctx = true;
        if (rctx.stems_clus >= 2U) {
            stem_ord_ctx_t octx;
            memset(&octx, 0, sizeof(octx));
            octx.target_ord = s->origin_idx;
            (void)fat32_dir_iter(album, rctx.stems_clus, arena->sector_ring[0],
                                 &fcache, stem_ord_cb, &octx);
            if (octx.found) {
                memcpy(lfn, octx.lfn, sizeof(lfn));
                static const char k_spfx[] = "stems/";
                size_t pl = sizeof(k_spfx) - 1U;
                size_t ll = strlen(lfn);
                if (pl + ll >= sizeof(rel_path)) ll = sizeof(rel_path) - 1U - pl;
                memcpy(rel_path, k_spfx, pl);
                memcpy(rel_path + pl, lfn, ll);
                rel_path[pl + ll] = '\0';
            }
        }
    }

    if (lfn[0] != '\0') {
        parse_lfn_artist_title(lfn, is_stem, out_meta->artist, out_meta->title);
    }

    /* For Mode 1 stereo MP3 tracks, prefer embedded ID3v2 (TIT2/TPE1) or ID3v1 tags
     * over filename fallback; /playlist.json still overrides both below. */
    if (!is_stem && s->codec == R1_CODEC_MP3 && s->stream_bytes[0] >= 16U) {
        char id3_artist[28];
        char id3_title[28];
        id3_artist[0] = '\0';
        id3_title[0] = '\0';
        uint32_t mp3_clus = s->stream_lba512[0] & 0x0FFFFFFFUL;
        size_t got_hdr = 0U;
        if (fat32_read_file_to_buf(album, mp3_clus, s->stream_bytes[0], &fcache,
                                   arena->sector_ring[0], 4096U, &got_hdr)) {
            (void)r1_mp3_parse_id3v2(arena->sector_ring[0], got_hdr, id3_artist, id3_title);
        }
        if ((id3_title[0] == '\0' || id3_artist[0] == '\0') && s->stream_bytes[0] >= 128U) {
            uint8_t tail128[128];
            size_t got_tail = 0U;
            if (fat32_read_file_at(album, mp3_clus, s->stream_bytes[0],
                                   s->stream_bytes[0] - 128U, &fcache,
                                   tail128, 128U, &got_tail) && got_tail == 128U) {
                char v1_artist[28];
                char v1_title[28];
                v1_artist[0] = '\0';
                v1_title[0] = '\0';
                if (r1_mp3_parse_id3v1(tail128, v1_artist, v1_title)) {
                    if (id3_title[0] == '\0' && v1_title[0] != '\0') {
                        memcpy(id3_title, v1_title, sizeof(id3_title));
                    }
                    if (id3_artist[0] == '\0' && v1_artist[0] != '\0') {
                        memcpy(id3_artist, v1_artist, sizeof(id3_artist));
                    }
                }
            }
        }
        if (id3_title[0] != '\0') memcpy(out_meta->title, id3_title, sizeof(out_meta->title));
        if (id3_artist[0] != '\0') memcpy(out_meta->artist, id3_artist, sizeof(out_meta->artist));
    }

    /* Check optional /playlist.json overrides (paced via hal_audio_service / bsp_wdt_feed) */
    if (rel_path[0] != '\0') {
        if (!have_rctx) {
            (void)fat32_dir_iter(album, album->fat32.root_clus, arena->sector_ring[0],
                                 &fcache, root_find_special_cb, &rctx);
        }
        if (rctx.playlist_clus >= 2U && rctx.playlist_size > 0U && rctx.playlist_size <= FAT32_MAX_PLAYLIST) {
            size_t got = 0U;
            if (fat32_read_file_to_buf(album, rctx.playlist_clus, rctx.playlist_size, &fcache,
                                       arena->sector_ring[2], FAT32_MAX_PLAYLIST, &got)) {
                pl_match_ctx_t pm;
                memset(&pm, 0, sizeof(pm));
                pm.rel_path = rel_path;
                if (fat32_playlist_iterate((const char *)arena->sector_ring[2], got, pl_match_cb, &pm) && pm.matched) {
                    if (pm.title[0] != '\0') utf8_copy_trunc27(out_meta->title, pm.title);
                    if (pm.artist[0] != '\0') utf8_copy_trunc27(out_meta->artist, pm.artist);
                    if (pm.bpm_x100 > 0U) out_meta->bpm_x100 = pm.bpm_x100;
                }
            }
        }
    }

    if (out_meta->title[0] == '\0') {
        uint32_t tn = song_idx + 1U;
        out_meta->title[0] = 'T';
        out_meta->title[1] = 'r';
        out_meta->title[2] = 'a';
        out_meta->title[3] = 'c';
        out_meta->title[4] = 'k';
        out_meta->title[5] = ' ';
        if (tn >= 100U) {
            out_meta->title[6] = (char)('0' + ((tn / 100U) % 10U));
            out_meta->title[7] = (char)('0' + ((tn / 10U) % 10U));
            out_meta->title[8] = (char)('0' + (tn % 10U));
            out_meta->title[9] = '\0';
        } else {
            out_meta->title[6] = (char)('0' + ((tn / 10U) % 10U));
            out_meta->title[7] = (char)('0' + (tn % 10U));
            out_meta->title[8] = '\0';
        }
    }
    return true;
}

/* =========================== Extent Table Builder =========================== */

__attribute__((noinline)) bool emmc_fat32_build_extents(const emmc_unified_album_t *album,
                                                        uint32_t song_idx,
                                                        emmc_deck_arena_t *arena) {
    if (!album || !emmc_album_is_fat32(album) || !arena || song_idx >= album->num_songs) {
        return false;
    }
    const emmc_unified_song_t *song = &album->songs[song_idx];
    if (song->origin != R1_SONG_ORIGIN_FAT32) return false;

    uint8_t nstr = (song->stream_count == 4U) ? 4U : 1U;
    emmc_fat32_ext_table_t *ext = &arena->fat32.ext;
    memset(ext, 0, sizeof(*ext));

    fat_sec_cache_t fcache;
    fcache.buf = arena->sector_ring[0];
    fcache.lba = 0xFFFFFFFFUL;

    uint32_t sec_per_clus = album->sec_per_clus;
    if (sec_per_clus == 0U) return false;
    uint32_t clus_bytes = sec_per_clus * 512U;
    uint16_t pool_used = 0U;

    for (uint8_t s = 0U; s < nstr; s++) {
        ext->ext_start[s] = pool_used;
        ext->ext_count[s] = 0U;

        uint32_t clus = song->stream_lba512[s] & 0x0FFFFFFFUL;
        uint32_t file_size = song->stream_bytes[s];
        if (file_size == 0U || !fat32_clus_valid(album, clus)) {
            return false;
        }
        uint32_t needed_clus = ((file_size - 1U) / clus_bytes) + 1U;
        uint32_t steps = 0U;

        while (steps < needed_clus) {
            if (!fat32_clus_valid(album, clus)) return false;
            uint32_t lba = fat32_clus_to_lba(album, clus);
            uint16_t cnt = ext->ext_count[s];
            if (cnt > 0U) {
                emmc_fat32_extent_t *prev = &ext->pool[ext->ext_start[s] + cnt - 1U];
                if (prev->lba512 + prev->block_count == lba) {
                    prev->block_count += sec_per_clus;
                    goto next_clus;
                }
            }
            if (pool_used >= EMMC_FAT32_MAX_EXTENTS) {
                hal_diag_log("FAT32 ext overflow");
                return false;
            }
            ext->pool[pool_used].lba512 = lba;
            ext->pool[pool_used].block_count = sec_per_clus;
            pool_used++;
            ext->ext_count[s]++;

        next_clus:
            steps++;
            if (steps >= needed_clus) break;
            uint32_t next_c = 0U;
            bool eof = false;
            if (!fat32_next_cluster(album, clus, &fcache, &next_c, &eof) || eof) {
                return false;
            }
            clus = next_c;
            if ((steps & 31U) == 0U) {
                (void)hal_audio_service();
                bsp_wdt_feed();
            }
        }
    }
    return true;
}
