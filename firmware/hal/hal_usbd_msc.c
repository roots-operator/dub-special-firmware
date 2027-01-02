/*
 * (   (  ( dub+special )  )   ) — USB Mass Storage Class (MSC / BOT 1.0 + SCSI)
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_usbd_msc.h"
#include "hal_charger.h"
#include "hal_emmc.h"
#include "hal_leds.h"
#include "hal_saadc.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

/* Local copy of R1 superblock LBAs (avoids linking firmware/modes for SMOKE=1 isolation). */
#define MSC_R1_SB_PRIMARY_LBA (0x75F00UL * 16UL)
#define MSC_R1_SB_BACKUP_LBA  (0x75F02UL * 16UL)

#define MSC_USB_DESC_DEVICE   0x01U
#define MSC_USB_DESC_CONFIG   0x02U
#define MSC_USB_DESC_STRING   0x03U

#define MSC_REQ_GET_MAX_LUN   0xFEU
#define MSC_REQ_BOT_RESET     0xFFU

#define MSC_EP_BULK_IDX       3U
#define MSC_EP_BULK_OUT       0x03U
#define MSC_EP_BULK_IN        0x83U

/* Device Descriptor (18 B): bcdUSB 2.00, NO BOS / NO WinUSB descriptors. */
static const uint8_t s_msc_dev_desc[18] = {
    18U, MSC_USB_DESC_DEVICE,
    0x00U, 0x02U,               /* bcdUSB 2.00 */
    0x00U, 0x00U, 0x00U,        /* Class defined at interface level */
    64U,                        /* bMaxPacketSize0 */
    (uint8_t)(HAL_MSC_VID & 0xFFU),
    (uint8_t)(HAL_MSC_VID >> 8),
    (uint8_t)(HAL_MSC_PID & 0xFFU),
    (uint8_t)(HAL_MSC_PID >> 8),
    (uint8_t)(HAL_MSC_BCD_DEVICE & 0xFFU), /* 0x03 -> bcdDevice 1.03 */
    (uint8_t)(HAL_MSC_BCD_DEVICE >> 8),    /* 0x01 */
    1U, 2U, 3U,                 /* iManufacturer, iProduct, iSerialNumber */
    1U                          /* bNumConfigurations */
};

/* Configuration Descriptor (32 B): IF0 MSC/SCSI/BOT + EP3 OUT (0x03) + EP3 IN (0x83), 100 mA. */
static const uint8_t s_msc_cfg_desc[32] = {
    9U, MSC_USB_DESC_CONFIG, 32U, 0U, 1U, 1U, 0U, 0x80U, HAL_MSC_MAX_POWER_2MA,
    9U, 0x04U, 0U, 0U, 2U, 0x08U, 0x06U, 0x50U, 0U,
    7U, 0x05U, MSC_EP_BULK_OUT, 0x02U, 64U, 0U, 0U,
    7U, 0x05U, MSC_EP_BULK_IN,  0x02U, 64U, 0U, 0U
};

const uint8_t *hal_usbd_msc_device_desc(size_t *out_len) {
    if (out_len) {
        *out_len = sizeof(s_msc_dev_desc);
    }
    return s_msc_dev_desc;
}

const uint8_t *hal_usbd_msc_config_desc(size_t *out_len) {
    if (out_len) {
        *out_len = sizeof(s_msc_cfg_desc);
    }
    return s_msc_cfg_desc;
}

/* =========================================================================
 * Little-Endian & Big-Endian Helpers
 * ========================================================================= */
static inline uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline uint16_t rd_be16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static inline uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) |
           (uint32_t)p[3];
}

static inline void wr_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline void wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)((v >> 24) & 0xFFU);
    p[1] = (uint8_t)((v >> 16) & 0xFFU);
    p[2] = (uint8_t)((v >> 8) & 0xFFU);
    p[3] = (uint8_t)(v & 0xFFU);
}

/* =========================================================================
 * FAT32 Volume Probe & Safe On-Device Quick Formatter (mkfs_fat32)
 * ========================================================================= */
static bool msc_is_valid_fat32_vbr(const uint8_t sec[512]) {
    if (sec[510] != 0x55U || sec[511] != 0xAAU) {
        return false;
    }
    if (!((sec[0] == 0xEBU && sec[2] == 0x90U) || sec[0] == 0xE9U)) {
        return false;
    }
    if (rd_le16(&sec[11]) != 512U) {
        return false;
    }
    uint8_t spc = sec[13];
    if (spc == 0U || (spc & (spc - 1U)) != 0U) {
        return false;
    }
    uint16_t rsvd = rd_le16(&sec[14]);
    uint8_t nfats = sec[16];
    uint16_t root_ent = rd_le16(&sec[17]);
    uint16_t tot16 = rd_le16(&sec[19]);
    uint16_t fatsz16 = rd_le16(&sec[22]);
    uint32_t tot32 = rd_le32(&sec[32]);
    uint32_t fatsz32 = rd_le32(&sec[36]);
    uint32_t root_clus = rd_le32(&sec[44]);

    if (rsvd == 0U || nfats == 0U || root_ent != 0U || tot16 != 0U || fatsz16 != 0U) {
        return false;
    }
    if (tot32 == 0U || fatsz32 == 0U || root_clus < 2U) {
        return false;
    }
    if (memcmp(&sec[82], "FAT32   ", 8U) != 0) {
        return false;
    }
    return true;
}

bool msc_probe_fat32_volume(uint8_t scratch512[512]) {
    if (!scratch512 || !hal_emmc_is_ready()) {
        return false;
    }
    if (!hal_emmc_read_blocks(0U, 1U, scratch512)) {
        return false;
    }
    if (msc_is_valid_fat32_vbr(scratch512)) {
        return true;
    }
    if (scratch512[510] != 0x55U || scratch512[511] != 0xAAU) {
        return false;
    }
    const uint32_t total_blocks = hal_emmc_info()->total_blocks_512;
    for (uint32_t i = 0U; i < 4U; i++) {
        const uint8_t *pe = &scratch512[446U + i * 16U];
        uint8_t ptype = pe[4];
        uint32_t lba_start = rd_le32(&pe[8]);
        uint32_t psecs = rd_le32(&pe[12]);
        if (ptype != 0U && lba_start > 0U && psecs > 0U && lba_start < total_blocks) {
            uint8_t vbr[512];
            if (hal_emmc_read_blocks(lba_start, 1U, vbr) && msc_is_valid_fat32_vbr(vbr)) {
                return true;
            }
        }
    }
    return false;
}

static void msc_write_fat_dir_entry(uint8_t *ent,
                                    const char name11[11],
                                    uint8_t attr,
                                    uint8_t nt_res,
                                    uint32_t cluster,
                                    uint32_t size) {
    memset(ent, 0, 32U);
    memcpy(ent, name11, 11U);
    ent[11] = attr;
    ent[12] = nt_res;
    /* Deterministic 2026-01-01 00:00:00 FAT timestamp */
    const uint16_t date = (uint16_t)(((2026U - 1980U) << 9) | (1U << 5) | 1U);
    wr_le16(&ent[14], 0U);
    wr_le16(&ent[16], date);
    wr_le16(&ent[18], date);
    wr_le16(&ent[20], (uint16_t)(cluster >> 16));
    wr_le16(&ent[22], 0U);
    wr_le16(&ent[24], date);
    wr_le16(&ent[26], (uint16_t)(cluster & 0xFFFFU));
    wr_le32(&ent[28], size);
}

static uint8_t msc_lfn_checksum(const char sfn11[11]) {
    uint8_t sum = 0U;
    for (uint32_t i = 0U; i < 11U; i++) {
        sum = (uint8_t)(((sum & 1U) ? 0x80U : 0U) + (sum >> 1) + (uint8_t)sfn11[i]);
    }
    return sum;
}

static void msc_write_lfn_entry(uint8_t *dst,
                                uint8_t seq,
                                uint8_t cksum,
                                const char *name,
                                size_t name_len,
                                size_t start_char) {
    static const uint8_t offsets[13] = {
        1U, 3U, 5U, 7U, 9U, 14U, 16U, 18U, 20U, 22U, 24U, 28U, 30U
    };
    memset(dst, 0, 32U);
    dst[0] = seq;
    dst[11] = 0x0FU; /* ATTR_LONG_NAME */
    dst[13] = cksum;
    for (size_t i = 0U; i < 13U; i++) {
        size_t idx = start_char + i;
        uint16_t ch = 0xFFFFU;
        if (idx < name_len) {
            ch = (uint8_t)name[idx];
        } else if (idx == name_len) {
            ch = 0x0000U;
        }
        wr_le16(&dst[offsets[i]], ch);
    }
}

static inline uint32_t msc_max_coalesce_blks(size_t staging_cap) {
    uint32_t max_b = (uint32_t)(staging_cap / 512U);
    if (max_b > MSC_WRITE_COALESCE_MAX_BLKS) {
        max_b = MSC_WRITE_COALESCE_MAX_BLKS;
    }
    return max_b;
}

static bool msc_write_zero_blocks(uint8_t *zero_buf, size_t zero_cap, uint32_t lba_start, uint32_t count) {
    uint32_t max_blks = msc_max_coalesce_blks(zero_cap);
    if (max_blks == 0U) {
        return false;
    }
    memset(zero_buf, 0, (size_t)max_blks * 512U);
    uint32_t done = 0U;
    while (done < count) {
        bsp_wdt_feed();
        uint32_t chunk = count - done;
        if (chunk > max_blks) {
            chunk = max_blks;
        }
        if (!hal_emmc_write_blocks(lba_start + done, chunk, zero_buf)) {
            return false;
        }
        done += chunk;
    }
    return true;
}

bool msc_mkfs_fat32(uint8_t *staging_16k,
                    size_t staging_cap,
                    void (*progress_cb)(uint8_t pct, void *ctx),
                    void *progress_ctx) {
    if (!staging_16k || staging_cap < 16384U || !hal_emmc_is_ready()) {
        return false;
    }
    const uint32_t total_blocks = hal_emmc_info()->total_blocks_512;
    const uint32_t part_lba = 2048U;
    if (total_blocks <= part_lba + 66600U) {
        return false;
    }
    const uint32_t part_sectors = total_blocks - part_lba;
    const uint32_t rsvd_secs = 32U;
    const uint32_t num_fats = 2U;

    /* Decision 4: 32 KB clusters (SecPerClus = 64) for >= 2.1 GB real eMMC;
     * adaptive step-down ONLY on smaller host/emulator test images so CountOfClusters >= 65525. */
    static const uint8_t spc_table[] = { 64U, 32U, 16U, 8U, 4U, 1U };
    size_t spc_start = (total_blocks >= 4260000UL) ? 0U : 1U;
    uint8_t spc = 0U;
    uint32_t fat_sz32 = 0U;
    uint32_t count_of_clusters = 0U;

    for (size_t i = spc_start; i < sizeof(spc_table); i++) {
        uint8_t cand = spc_table[i];
        uint32_t tmp1 = part_sectors - rsvd_secs;
        uint32_t tmp2 = ((256U * (uint32_t)cand) + num_fats) / 2U;
        uint32_t fsz = (tmp1 + (tmp2 - 1U)) / tmp2;
        if (part_sectors <= rsvd_secs + (num_fats * fsz)) {
            continue;
        }
        uint32_t data_sec = part_sectors - rsvd_secs - (num_fats * fsz);
        uint32_t clus = data_sec / (uint32_t)cand;
        if (clus >= 65525U) {
            spc = cand;
            fat_sz32 = fsz;
            count_of_clusters = clus;
            break;
        }
    }
    if (spc == 0U) {
        return false;
    }

    /* Decision 1: Temporary volatile EXT_CSD[33] write cache ONLY for mkfs_fat32().
     * NEVER touch EXT_CSD[167]. Always flush + disable cache before returning. */
    bool cache_enabled = hal_emmc_set_write_cache(true);
    bool ok = false;

    /* 1. Write 1 MiB-aligned MBR at LBA 0 (type 0x0C FAT32 LBA) */
    uint8_t *sec = staging_16k;
    memset(sec, 0, 512U);
    sec[446U + 0U] = 0x00U;
    sec[446U + 1U] = 0xFEU;
    sec[446U + 2U] = 0xFFU;
    sec[446U + 3U] = 0xFFU;
    sec[446U + 4U] = 0x0CU; /* Win95 OSR2 FAT32 LBA */
    sec[446U + 5U] = 0xFEU;
    sec[446U + 6U] = 0xFFU;
    sec[446U + 7U] = 0xFFU;
    wr_le32(&sec[446U + 8U], part_lba);
    wr_le32(&sec[446U + 12U], part_sectors);
    sec[510U] = 0x55U;
    sec[511U] = 0xAAU;
    if (!hal_emmc_write_blocks(0U, 1U, sec)) {
        goto done;
    }

    /* 2. Zero all 32 reserved sectors [part_lba .. part_lba + 31] */
    if (!msc_write_zero_blocks(staging_16k, staging_cap, part_lba, rsvd_secs)) {
        goto done;
    }

    /* 3. Build & write Primary BPB (2048), Backup BPB (2054), FSInfo (2049), Backup FSInfo (2055) */
    memset(sec, 0, 512U);
    sec[0] = 0xEBU; sec[1] = 0x58U; sec[2] = 0x90U;
    memcpy(&sec[3], "MSWIN4.1", 8U);
    wr_le16(&sec[11], 512U);
    sec[13] = spc;
    wr_le16(&sec[14], (uint16_t)rsvd_secs);
    sec[16] = (uint8_t)num_fats;
    wr_le16(&sec[17], 0U);
    wr_le16(&sec[19], 0U);
    sec[21] = 0xF8U;
    wr_le16(&sec[22], 0U);
    wr_le16(&sec[24], 63U);
    wr_le16(&sec[26], 255U);
    wr_le32(&sec[28], part_lba);
    wr_le32(&sec[32], part_sectors);
    wr_le32(&sec[36], fat_sz32);
    wr_le16(&sec[40], 0U);
    wr_le16(&sec[42], 0U);
    wr_le32(&sec[44], 2U); /* RootClus */
    wr_le16(&sec[48], 1U); /* FSInfo */
    wr_le16(&sec[50], 6U); /* BkBootSec */
    sec[64] = 0x80U;
    sec[66] = 0x29U;
    wr_le32(&sec[67], 0x53503132UL);
    memcpy(&sec[71], "DUBSPECIAL ", 11U);
    memcpy(&sec[82], "FAT32   ", 8U);
    sec[510] = 0x55U;
    sec[511] = 0xAAU;
    if (!hal_emmc_write_blocks(part_lba, 1U, sec) ||
        !hal_emmc_write_blocks(part_lba + 6U, 1U, sec)) {
        goto done;
    }

    memset(sec, 0, 512U);
    wr_le32(&sec[0], 0x41615252UL);   /* FSI_LeadSig */
    wr_le32(&sec[484], 0x61417272UL); /* FSI_StrucSig */
    wr_le32(&sec[488], count_of_clusters - 3U); /* Clusters 2, 3, 4 allocated */
    wr_le32(&sec[492], 5U);           /* FSI_Nxt_Free = 5 (required by iOS Files RW) */
    wr_le32(&sec[508], 0xAA550000UL); /* FSI_TrailSig */
    if (!hal_emmc_write_blocks(part_lba + 1U, 1U, sec) ||
        !hal_emmc_write_blocks(part_lba + 7U, 1U, sec)) {
        goto done;
    }

    /* 4. Zero FAT1 + FAT2 in up-to-64 KB (128-block) CMD25 bursts */
    const uint32_t fat1_lba = part_lba + rsvd_secs;
    const uint32_t fat2_lba = fat1_lba + fat_sz32;
    const uint32_t total_fat_secs = fat_sz32 * num_fats;
    const uint32_t fat_max_blks = msc_max_coalesce_blks(staging_cap);
    memset(staging_16k, 0, (size_t)fat_max_blks * 512U);
    for (uint32_t done_secs = 0U; done_secs < total_fat_secs; ) {
        bsp_wdt_feed();
        uint32_t chunk = total_fat_secs - done_secs;
        if (chunk > fat_max_blks) {
            chunk = fat_max_blks;
        }
        if (!hal_emmc_write_blocks(fat1_lba + done_secs, chunk, staging_16k)) {
            goto done;
        }
        done_secs += chunk;
        if (progress_cb) {
            uint8_t pct = (uint8_t)((done_secs * 90UL) / total_fat_secs);
            progress_cb(pct, progress_ctx);
        }
    }

    /* 5. Allocate FAT clusters 0..4 (/, /tracks/, /stems/) in FAT1 & FAT2 */
    memset(sec, 0, 512U);
    wr_le32(&sec[0],  0x0FFFFFF8UL);
    wr_le32(&sec[4],  0x0FFFFFFFUL);
    wr_le32(&sec[8],  0x0FFFFFFFUL); /* Cluster 2: Root */
    wr_le32(&sec[12], 0x0FFFFFFFUL); /* Cluster 3: /tracks/ */
    wr_le32(&sec[16], 0x0FFFFFFFUL); /* Cluster 4: /stems/ */
    if (!hal_emmc_write_blocks(fat1_lba, 1U, sec) ||
        !hal_emmc_write_blocks(fat2_lba, 1U, sec)) {
        goto done;
    }

    /* 6. Zero and initialize Clusters 2 (/), 3 (/tracks/), 4 (/stems/) */
    const uint32_t data_lba = fat1_lba + total_fat_secs;
    const uint32_t clus2_lba = data_lba;
    const uint32_t clus3_lba = data_lba + (uint32_t)spc;
    const uint32_t clus4_lba = data_lba + (2U * (uint32_t)spc);
    if (!msc_write_zero_blocks(staging_16k, staging_cap, clus2_lba, 3U * (uint32_t)spc)) {
        goto done;
    }

    /* Root Dir (Cluster 2): volume label + /tracks/ + /stems/ + .metadata_never_index */
    memset(sec, 0, 512U);
    msc_write_fat_dir_entry(&sec[0],  "DUBSPECIAL ", 0x08U, 0x00U, 0U, 0U);
    msc_write_fat_dir_entry(&sec[32], "TRACKS     ", 0x10U, 0x08U, 3U, 0U);
    msc_write_fat_dir_entry(&sec[64], "STEMS      ", 0x10U, 0x08U, 4U, 0U);
    static const char no_idx_lfn[] = ".metadata_never_index";
    static const char no_idx_sfn[] = "METADA~1   ";
    uint8_t no_idx_cksum = msc_lfn_checksum(no_idx_sfn);
    msc_write_lfn_entry(&sec[96],  0x42U, no_idx_cksum, no_idx_lfn, sizeof(no_idx_lfn) - 1U, 13U);
    msc_write_lfn_entry(&sec[128], 0x01U, no_idx_cksum, no_idx_lfn, sizeof(no_idx_lfn) - 1U, 0U);
    msc_write_fat_dir_entry(&sec[160], no_idx_sfn, 0x22U, 0x00U, 0U, 0U);
    if (!hal_emmc_write_blocks(clus2_lba, 1U, sec)) {
        goto done;
    }

    /* /tracks/ (Cluster 3): '.' -> 3, '..' -> 0 (FAT32 root parent convention) */
    memset(sec, 0, 512U);
    msc_write_fat_dir_entry(&sec[0],  ".          ", 0x10U, 0x00U, 3U, 0U);
    msc_write_fat_dir_entry(&sec[32], "..         ", 0x10U, 0x00U, 0U, 0U);
    if (!hal_emmc_write_blocks(clus3_lba, 1U, sec)) {
        goto done;
    }

    /* /stems/ (Cluster 4): '.' -> 4, '..' -> 0 */
    memset(sec, 0, 512U);
    msc_write_fat_dir_entry(&sec[0],  ".          ", 0x10U, 0x00U, 4U, 0U);
    msc_write_fat_dir_entry(&sec[32], "..         ", 0x10U, 0x00U, 0U, 0U);
    if (!hal_emmc_write_blocks(clus4_lba, 1U, sec)) {
        goto done;
    }

    /* 7. Invalidate stale SP1R1IDX primary/backup superblocks if within disk */
    memset(sec, 0, 512U);
    if (MSC_R1_SB_PRIMARY_LBA < total_blocks) {
        if (!hal_emmc_write_blocks(MSC_R1_SB_PRIMARY_LBA, 1U, sec)) {
            goto done;
        }
    }
    if (MSC_R1_SB_BACKUP_LBA < total_blocks) {
        if (!hal_emmc_write_blocks(MSC_R1_SB_BACKUP_LBA, 1U, sec)) {
            goto done;
        }
    }

    if (progress_cb) {
        progress_cb(100U, progress_ctx);
    }
    ok = true;

done:
    (void)hal_emmc_flush_cache();
    if (cache_enabled) {
        (void)hal_emmc_set_write_cache(false);
    }
    return ok;
}

bool mkfs_fat32(uint8_t *staging_16k, size_t staging_cap) {
    return msc_mkfs_fat32(staging_16k, staging_cap, NULL, NULL);
}

/* =========================================================================
 * Virtual Read-Only FAT16 Drive ("SP1 SETUP" + HOW_TO_FORMAT.TXT)
 * ========================================================================= */
static const char s_how_to_format_txt[] =
    "dub+special SP-1 — USB Drive Setup\r\n"
    "==================================\r\n\r\n"
    "Your SP-1 internal storage is NOT formatted as FAT32 yet.\r\n"
    "To protect any factory or legacy audio on the eMMC, this drive is\r\n"
    "currently mounted in safe Read-Only mode.\r\n\r\n"
    "HOW TO FORMAT AS WRITABLE FAT32 (\"DUBSPECIAL\"):\r\n"
    "  1. WARNING: Formatting erases all existing audio on the SP-1.\r\n"
    "  2. Hold Track buttons T1 + T2 together for 2 seconds.\r\n"
    "     (Track LEDs 1-4 will fill up as a progress bar.)\r\n"
    "  3. Release T1 + T2. The SP-1 will disconnect briefly and\r\n"
    "     re-appear as the writable \"DUBSPECIAL\" drive.\r\n\r\n"
    "FOLDER LAYOUT ON DUBSPECIAL:\r\n"
    "  /tracks/               Stereo tracks (.qoa, .flac, .wav, .ima.wav)\r\n"
    "  /stems/<TrackName>/    4 stem files per track folder\r\n\r\n"
    "Use the dub+special Converter web app (/convert) to prepare and\r\n"
    "manage tracks, or drag-and-drop compatible audio files directly.\r\n";

/* Synthesizes a 16 MiB (32,768-sector) FAT16 drive on-the-fly with 0 B SRAM.
 * Partition 0 at LBA 2048 (30,720 secs), SecPerClus=4 (2 KB clusters), FATSz16=30 -> ~7,656 clusters. */
static void msc_synth_virtual_sector(uint32_t lba, uint8_t out512[512]) {
    memset(out512, 0, 512U);
    const uint32_t part_lba = 2048U;
    const uint32_t part_secs = MSC_VIRTUAL_TOTAL_BLOCKS - part_lba; /* 30,720 */
    const uint32_t fat_sz16 = 30U;
    const uint32_t root_secs = 32U;
    const uint32_t fat1_lba = part_lba + 1U;
    const uint32_t fat2_lba = fat1_lba + fat_sz16;
    const uint32_t root_lba = fat2_lba + fat_sz16;
    const uint32_t data_lba = root_lba + root_secs; /* 2141 */
    const uint32_t txt_len = (uint32_t)(sizeof(s_how_to_format_txt) - 1U);

    if (lba == 0U) {
        out512[446U + 1U] = 0xFEU;
        out512[446U + 2U] = 0xFFU;
        out512[446U + 3U] = 0xFFU;
        out512[446U + 4U] = 0x06U; /* FAT16 */
        out512[446U + 5U] = 0xFEU;
        out512[446U + 6U] = 0xFFU;
        out512[446U + 7U] = 0xFFU;
        wr_le32(&out512[446U + 8U], part_lba);
        wr_le32(&out512[446U + 12U], part_secs);
        out512[510U] = 0x55U;
        out512[511U] = 0xAAU;
        return;
    }

    if (lba == part_lba) {
        out512[0] = 0xEBU; out512[1] = 0x3CU; out512[2] = 0x90U;
        memcpy(&out512[3], "MSWIN4.1", 8U);
        wr_le16(&out512[11], 512U);
        out512[13] = 4U; /* SecPerClus = 4 -> ~7,656 clusters (>= 4,085 FAT16!) */
        wr_le16(&out512[14], 1U);
        out512[16] = 2U;
        wr_le16(&out512[17], 512U);
        wr_le16(&out512[19], (uint16_t)part_secs);
        out512[21] = 0xF8U;
        wr_le16(&out512[22], (uint16_t)fat_sz16);
        wr_le16(&out512[24], 63U);
        wr_le16(&out512[26], 255U);
        wr_le32(&out512[28], part_lba);
        wr_le32(&out512[32], 0U);
        out512[36] = 0x80U;
        out512[38] = 0x29U;
        wr_le32(&out512[39], 0x53503101UL);
        memcpy(&out512[43], "SP1 SETUP  ", 11U);
        memcpy(&out512[54], "FAT16   ", 8U);
        out512[510U] = 0x55U;
        out512[511U] = 0xAAU;
        return;
    }

    if (lba == fat1_lba || lba == fat2_lba) {
        wr_le16(&out512[0], 0xFFF8U);
        wr_le16(&out512[2], 0xFFFFU);
        uint32_t n_clus = (txt_len + 2047U) / 2048U;
        for (uint32_t c = 0U; c < n_clus && (2U + c) < 256U; c++) {
            uint16_t val = (c + 1U < n_clus) ? (uint16_t)(2U + c + 1U) : 0xFFFFU;
            wr_le16(&out512[(2U + c) * 2U], val);
        }
        return;
    }

    if (lba == root_lba) {
        static const char fname[] = "HOW_TO_FORMAT.TXT";
        static const char sfn[] = "HOW_TO~1TXT";
        uint8_t cksum = msc_lfn_checksum(sfn);
        msc_write_fat_dir_entry(&out512[0], "SP1 SETUP  ", 0x08U, 0x00U, 0U, 0U);
        msc_write_lfn_entry(&out512[32], 0x42U, cksum, fname, sizeof(fname) - 1U, 13U);
        msc_write_lfn_entry(&out512[64], 0x01U, cksum, fname, sizeof(fname) - 1U, 0U);
        msc_write_fat_dir_entry(&out512[96], sfn, 0x21U, 0x00U, 2U, txt_len);
        return;
    }

    if (lba >= data_lba) {
        uint32_t byte_off = (lba - data_lba) * 512U;
        if (byte_off < txt_len) {
            uint32_t copy_len = txt_len - byte_off;
            if (copy_len > 512U) copy_len = 512U;
            memcpy(out512, s_how_to_format_txt + byte_off, copy_len);
        }
    }
}

/* =========================================================================
 * Platform-Agnostic BOT 1.0 + SCSI State Machine (msc_scsi_t)
 * ========================================================================= */
static void msc_set_sense(msc_scsi_t *st, uint8_t sk, uint8_t asc, uint8_t ascq) {
    st->sense_key = sk;
    st->asc = asc;
    st->ascq = ascq;
}

static void msc_clear_sense(msc_scsi_t *st) {
    st->sense_key = 0U;
    st->asc = 0U;
    st->ascq = 0U;
}

static void msc_prepare_csw_data(msc_scsi_t *st, uint8_t status, uint32_t residue) {
    st->csw_status = status;
    st->csw_residue = residue;
    wr_le32(&st->csw_buf[0], MSC_CSW_SIGNATURE);
    wr_le32(&st->csw_buf[4], st->cbw_tag);
    wr_le32(&st->csw_buf[8], residue);
    st->csw_buf[12] = status;
}

static void msc_enter_reset_recovery(msc_scsi_t *st, uint32_t tag, uint32_t residue) {
    st->cbw_tag = tag;
    msc_prepare_csw_data(st, MSC_CSW_PHASE_ERROR, residue);
    st->need_reset_recovery = true;
    st->ep_in_halted = true;
    st->ep_out_halted = true;
    st->phase = MSC_PHASE_RESET_RECOVERY;
}

static void msc_finish_no_data_cmd(msc_scsi_t *st, uint8_t status) {
    if (st->cbw_data_len == 0U) {
        msc_prepare_csw_data(st, status, 0U);
        st->phase = MSC_PHASE_CSW;
    } else if ((st->cbw_flags & 0x80U) != 0U) {
        /* Case 4 (Hi > Dn): stall EP3 IN, then CSW after CLEAR_FEATURE(0x83) */
        msc_prepare_csw_data(st, status, st->cbw_data_len);
        st->ep_in_halted = true;
        st->phase = MSC_PHASE_STALL_IN;
    } else {
        /* Case 9 (Ho > Dn): stall EP3 OUT, then CSW after CLEAR_FEATURE(0x03) */
        msc_prepare_csw_data(st, status, st->cbw_data_len);
        st->ep_out_halted = true;
        st->phase = MSC_PHASE_STALL_OUT;
    }
}

static void msc_finish_small_in_cmd(msc_scsi_t *st, uint32_t dev_len) {
    if (dev_len == 0U) {
        msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
        return;
    }
    if (st->cbw_data_len == 0U) {
        /* Case 2 (Hn < Di): Phase Error */
        msc_enter_reset_recovery(st, st->cbw_tag, 0U);
        return;
    }
    if ((st->cbw_flags & 0x80U) == 0U) {
        /* Case 10 (Ho != Di): Phase Error */
        msc_enter_reset_recovery(st, st->cbw_tag, st->cbw_data_len);
        return;
    }
    uint32_t send_len = (dev_len < st->cbw_data_len) ? dev_len : st->cbw_data_len;
    st->in_from_staging = false;
    st->in_buf_off = 0U;
    st->in_buf_len = send_len;
    st->in_blocks_left = 0U;
    st->xfer_bytes_done = 0U;
    st->xfer_dev_len = send_len;
    st->need_zlp = (send_len < st->cbw_data_len) && ((send_len % 64U) == 0U);
    msc_prepare_csw_data(st, MSC_CSW_PASSED, st->cbw_data_len - send_len);
    st->phase = MSC_PHASE_DATA_IN;
}

void msc_scsi_init(msc_scsi_t *st,
                   uint8_t *staging_16k,
                   size_t staging_cap,
                   bool virtual_ro,
                   const char *serial) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->staging = staging_16k;
    st->staging_cap = staging_cap;
    st->virtual_ro = virtual_ro;
    st->total_blocks_512 = virtual_ro ? MSC_VIRTUAL_TOTAL_BLOCKS
                                      : hal_emmc_info()->total_blocks_512;
    if (serial && serial[0] != '\0') {
        size_t n = strlen(serial);
        if (n >= sizeof(st->serial)) n = sizeof(st->serial) - 1U;
        memcpy(st->serial, serial, n);
        st->serial[n] = '\0';
    } else {
        memcpy(st->serial, "0000000000000000", 17U);
    }
    st->phase = MSC_PHASE_CBW;
}

void msc_scsi_set_rw_fat32(msc_scsi_t *st, uint32_t total_blocks_512, bool unit_attention) {
    if (!st) return;
    st->virtual_ro = false;
    st->total_blocks_512 = total_blocks_512;
    st->wr_dirty = false;
    st->wr_blk_cnt = 0U;
    st->unit_attention_media_changed = unit_attention;
    msc_clear_sense(st);
}

bool msc_scsi_flush_write_cache(msc_scsi_t *st) {
    if (!st || !st->wr_dirty) {
        return true;
    }
    bool ok = true;
    if (st->wr_blk_cnt > 0U) {
        if (!st->staging || st->virtual_ro ||
            !hal_emmc_write_blocks(st->wr_start_lba, st->wr_blk_cnt, st->staging)) {
            ok = false;
        }
    }
    st->wr_dirty = false;
    st->wr_blk_cnt = 0U;
    return ok;
}

void msc_scsi_tick_idle(msc_scsi_t *st, uint32_t now_ms) {
    if (!st || !st->wr_dirty || st->phase == MSC_PHASE_DATA_OUT) {
        return;
    }
    if ((uint32_t)(now_ms - st->wr_last_ms) >= MSC_WRITE_IDLE_FLUSH_MS) {
        if (!msc_scsi_flush_write_cache(st)) {
            msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
        } else if (!st->virtual_ro) {
            /* Commit eMMC volatile write cache (EXT_CSD[33]) before LED 1 turns calm solid */
            (void)hal_emmc_flush_cache();
        }
    }
}

void msc_scsi_on_bot_reset(msc_scsi_t *st) {
    if (!st) return;
    (void)msc_scsi_flush_write_cache(st);
    st->need_reset_recovery = false;
    st->phase = MSC_PHASE_CBW;
    st->out_blk_off = 0U;
    st->xfer_blocks_rem = 0U;
    st->in_buf_off = 0U;
    st->in_buf_len = 0U;
    st->in_blocks_left = 0U;
    st->need_zlp = false;
}

void msc_scsi_on_bus_reset(msc_scsi_t *st) {
    if (!st) return;
    msc_scsi_on_bot_reset(st);
    st->ep_in_halted = false;
    st->ep_out_halted = false;
}

bool msc_scsi_set_halt(msc_scsi_t *st, uint8_t ep_addr) {
    if (!st) return false;
    if (ep_addr == MSC_EP_BULK_IN) {
        st->ep_in_halted = true;
        return true;
    }
    if (ep_addr == MSC_EP_BULK_OUT) {
        st->ep_out_halted = true;
        return true;
    }
    return false;
}

bool msc_scsi_is_halted(const msc_scsi_t *st, uint8_t ep_addr) {
    if (!st) return false;
    if (ep_addr == MSC_EP_BULK_IN) return st->ep_in_halted;
    if (ep_addr == MSC_EP_BULK_OUT) return st->ep_out_halted;
    return false;
}

bool msc_scsi_clear_halt(msc_scsi_t *st, uint8_t ep_addr) {
    if (!st) return false;
    if (ep_addr != MSC_EP_BULK_IN && ep_addr != MSC_EP_BULK_OUT) {
        return false;
    }
    if (st->need_reset_recovery) {
        /* BOT 1.0 §6.6.1: keep endpoints stalled until BOT_MASS_STORAGE_RESET (0xFF). */
        if (ep_addr == MSC_EP_BULK_IN) st->ep_in_halted = true;
        else st->ep_out_halted = true;
        return false;
    }
    if (ep_addr == MSC_EP_BULK_IN) {
        st->ep_in_halted = false;
        if (st->phase == MSC_PHASE_STALL_IN) {
            st->phase = MSC_PHASE_CSW;
        }
    } else {
        st->ep_out_halted = false;
        if (st->phase == MSC_PHASE_STALL_OUT) {
            st->phase = MSC_PHASE_CSW;
        }
    }
    return true;
}

void msc_scsi_handle_cbw(msc_scsi_t *st,
                         const uint8_t *pkt,
                         size_t pkt_len,
                         uint32_t now_ms) {
    if (!st) return;

    /* Validate CBW length, signature, LUN == 0, and CDB length in 1..16 (BOT §6.2) */
    if (!pkt || pkt_len != MSC_CBW_LEN) {
        msc_enter_reset_recovery(st, 0U, 0U);
        return;
    }
    uint32_t sig = rd_le32(&pkt[0]);
    uint32_t tag = rd_le32(&pkt[4]);
    uint32_t dL  = rd_le32(&pkt[8]);
    uint8_t  flags = pkt[12];
    uint8_t  lun   = pkt[13];
    uint8_t  cblen = pkt[14];
    const uint8_t *cb = &pkt[15];

    if (sig != MSC_CBW_SIGNATURE || (flags & 0x7FU) != 0U ||
        lun != 0U || cblen < 1U || cblen > 16U) {
        msc_enter_reset_recovery(st, tag, dL);
        return;
    }

    st->cbw_tag = tag;
    st->cbw_data_len = dL;
    st->cbw_flags = flags;
    st->active_opcode = cb[0];

    /* Flush coalesced write cache on any non-WRITE(10) command */
    if (cb[0] != 0x2AU && st->wr_dirty) {
        if (!msc_scsi_flush_write_cache(st)) {
            msc_set_sense(st, 0x03U, 0x0CU, 0x00U); /* WRITE ERROR */
            if (cb[0] == 0x28U || cb[0] == 0x35U || cb[0] == 0x1BU ||
                cb[0] == 0x2FU || cb[0] == 0x00U) {
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                return;
            }
        }
    }

    switch (cb[0]) {
        case 0x00U: /* TEST UNIT READY */
            if (!st->virtual_ro && !hal_emmc_is_ready()) {
                msc_set_sense(st, 0x02U, 0x3AU, 0x00U); /* MEDIUM NOT PRESENT */
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
            } else if (st->unit_attention_media_changed) {
                st->unit_attention_media_changed = false;
                msc_set_sense(st, 0x06U, 0x28U, 0x00U); /* NOT READY TO READY CHANGE */
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
            } else {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
            }
            break;

        case 0x03U: { /* REQUEST SENSE */
            uint32_t alloc_len = cb[4];
            if (alloc_len > 18U) alloc_len = 18U;
            memset(st->data_buf, 0, 18U);
            st->data_buf[0] = 0x70U;
            st->data_buf[2] = st->sense_key;
            st->data_buf[7] = 10U;
            st->data_buf[12] = st->asc;
            st->data_buf[13] = st->ascq;
            msc_clear_sense(st);
            msc_finish_small_in_cmd(st, alloc_len);
            break;
        }

        case 0x12U: { /* INQUIRY */
            uint8_t evpd = cb[1] & 0x01U;
            uint8_t page = cb[2];
            uint32_t alloc_len = rd_be16(&cb[3]);
            if (alloc_len == 0U) {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            if (evpd == 0U) {
                if (page != 0U) {
                    msc_set_sense(st, 0x05U, 0x24U, 0x00U);
                    msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                    break;
                }
                memset(st->data_buf, 0, 36U);
                st->data_buf[0] = 0x00U; /* Direct access block device */
                st->data_buf[1] = 0x80U; /* RMB = 1 (removable) */
                st->data_buf[2] = 0x02U; /* SCSI-2 */
                st->data_buf[3] = 0x02U; /* Response format 2 */
                st->data_buf[4] = 31U;   /* Additional length (36 - 5) */
                memcpy(&st->data_buf[8],  "dub+spec", 8U);
                memcpy(&st->data_buf[16], "SP-1 Drive      ", 16U);
                memcpy(&st->data_buf[32], "0103", 4U);
                if (alloc_len > 36U) alloc_len = 36U;
                msc_clear_sense(st);
                msc_finish_small_in_cmd(st, alloc_len);
            } else if (page == 0x00U) {
                memset(st->data_buf, 0, 6U);
                st->data_buf[1] = 0x00U;
                st->data_buf[3] = 2U;
                st->data_buf[4] = 0x00U;
                st->data_buf[5] = 0x80U;
                if (alloc_len > 6U) alloc_len = 6U;
                msc_clear_sense(st);
                msc_finish_small_in_cmd(st, alloc_len);
            } else if (page == 0x80U) {
                memset(st->data_buf, 0, 20U);
                st->data_buf[1] = 0x80U;
                st->data_buf[3] = 16U;
                memcpy(&st->data_buf[4], st->serial, 16U);
                if (alloc_len > 20U) alloc_len = 20U;
                msc_clear_sense(st);
                msc_finish_small_in_cmd(st, alloc_len);
            } else {
                msc_set_sense(st, 0x05U, 0x24U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
            }
            break;
        }

        case 0x23U: { /* READ FORMAT CAPACITIES */
            uint32_t alloc_len = rd_be16(&cb[7]);
            if (alloc_len == 0U) {
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            memset(st->data_buf, 0, 12U);
            st->data_buf[3] = 8U;
            wr_be32(&st->data_buf[4], st->total_blocks_512);
            st->data_buf[8] = 0x02U; /* Formatted media */
            st->data_buf[9] = 0x00U;
            st->data_buf[10] = 0x02U;
            st->data_buf[11] = 0x00U; /* 512 B block length */
            if (alloc_len > 12U) alloc_len = 12U;
            msc_clear_sense(st);
            msc_finish_small_in_cmd(st, alloc_len);
            break;
        }

        case 0x25U: { /* READ CAPACITY (10) */
            if (st->total_blocks_512 == 0U || (!st->virtual_ro && !hal_emmc_is_ready())) {
                msc_set_sense(st, 0x02U, 0x3AU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            wr_be32(&st->data_buf[0], st->total_blocks_512 - 1U);
            wr_be32(&st->data_buf[4], 512U);
            msc_clear_sense(st);
            msc_finish_small_in_cmd(st, 8U);
            break;
        }

        case 0xA0U: { /* REPORT LUNS */
            uint32_t alloc_len = rd_be32(&cb[6]);
            if (alloc_len == 0U) {
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            memset(st->data_buf, 0, 16U);
            wr_be32(&st->data_buf[0], 8U); /* 1 LUN (LUN 0) */
            if (alloc_len > 16U) alloc_len = 16U;
            msc_clear_sense(st);
            msc_finish_small_in_cmd(st, alloc_len);
            break;
        }

        case 0x1AU:   /* MODE SENSE (6) */
        case 0x5AU: { /* MODE SENSE (10) */
            bool is10 = (cb[0] == 0x5AU);
            uint32_t alloc_len = is10 ? rd_be16(&cb[7]) : (uint32_t)cb[4];
            uint8_t pc = (uint8_t)((cb[2] >> 6) & 0x03U);
            uint8_t page = (uint8_t)(cb[2] & 0x3FU);
            if (alloc_len == 0U) {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            if (page != 0x00U && page != 0x08U && page != 0x1CU && page != 0x3FU) {
                msc_set_sense(st, 0x05U, 0x24U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            uint32_t hdr_len = is10 ? 8U : 4U;
            uint32_t page_len = (page == 0x08U || page == 0x3FU) ? 20U : 0U;
            uint32_t total_len = hdr_len + page_len;
            memset(st->data_buf, 0, total_len);
            if (is10) {
                st->data_buf[0] = (uint8_t)((total_len - 2U) >> 8);
                st->data_buf[1] = (uint8_t)((total_len - 2U) & 0xFFU);
                st->data_buf[3] = st->virtual_ro ? 0x80U : 0x00U; /* WP */
            } else {
                st->data_buf[0] = (uint8_t)(total_len - 1U);
                st->data_buf[2] = st->virtual_ro ? 0x80U : 0x00U; /* WP */
            }
            if (page_len > 0U) {
                uint8_t *mp = &st->data_buf[hdr_len];
                mp[0] = 0x08U; /* Caching Mode Page */
                mp[1] = 18U;
                mp[2] = (!st->virtual_ro && pc != 1U) ? 0x04U : 0x00U; /* WCE = 1 in RW FAT32 */
            }
            uint32_t resp_len = total_len;
            if (alloc_len < resp_len) resp_len = alloc_len;
            if (dL > 0U && dL < resp_len) resp_len = dL;
            msc_clear_sense(st);
            msc_finish_small_in_cmd(st, resp_len);
            break;
        }

        case 0x1EU: /* PREVENT ALLOW MEDIUM REMOVAL */
            st->prevent_removal = (cb[4] & 0x01U) != 0U;
            msc_clear_sense(st);
            msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
            break;

        case 0x2FU: { /* VERIFY (10) */
            uint32_t lba = rd_be32(&cb[2]);
            uint32_t count = rd_be16(&cb[7]);
            uint8_t bytchk = (uint8_t)((cb[1] >> 1) & 0x03U);
            if (!st->virtual_ro && !hal_emmc_is_ready()) {
                msc_set_sense(st, 0x02U, 0x3AU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (lba >= st->total_blocks_512 || count > (st->total_blocks_512 - lba)) {
                msc_set_sense(st, 0x05U, 0x21U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (bytchk != 0U && count > 0U) {
                msc_set_sense(st, 0x05U, 0x24U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            msc_clear_sense(st);
            msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
            break;
        }

        case 0x35U: /* SYNCHRONIZE CACHE (10) */
            if (!st->virtual_ro && (!hal_emmc_is_ready() || !hal_emmc_flush_cache())) {
                msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
            } else {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
            }
            break;

        case 0x1BU: { /* START STOP UNIT */
            bool start = (cb[4] & 0x01U) != 0U;
            bool loej  = (cb[4] & 0x02U) != 0U;
            if (!st->virtual_ro && (!hal_emmc_is_ready() || !hal_emmc_flush_cache())) {
                msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (loej && !start) {
                st->eject_requested = true;
            }
            msc_clear_sense(st);
            msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
            break;
        }

        case 0x28U: { /* READ (10) */
            uint32_t lba = rd_be32(&cb[2]);
            uint32_t count = rd_be16(&cb[7]);
            /* Unconditionally flush dirty staging_16k before reusing it as read buffer */
            if (!msc_scsi_flush_write_cache(st)) {
                msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (!st->virtual_ro && !hal_emmc_is_ready()) {
                msc_set_sense(st, 0x02U, 0x3AU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (lba >= st->total_blocks_512 || count > (st->total_blocks_512 - lba)) {
                msc_set_sense(st, 0x05U, 0x21U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (count == 0U) {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            uint32_t dev_bytes = count * 512U;
            if (dL == 0U) {
                msc_enter_reset_recovery(st, tag, 0U); /* Case 2: Hn < Di */
                break;
            }
            if ((flags & 0x80U) == 0U) {
                msc_enter_reset_recovery(st, tag, dL); /* Case 10: Ho != Di */
                break;
            }
            if (dL < dev_bytes) {
                msc_enter_reset_recovery(st, tag, dL); /* Case 7: Hi < Di */
                break;
            }
            msc_clear_sense(st);
            st->in_from_staging = true;
            st->in_next_lba = lba;
            st->in_blocks_left = count;
            st->in_buf_off = 0U;
            st->in_buf_len = 0U;
            st->xfer_bytes_done = 0U;
            st->xfer_dev_len = dev_bytes;
            st->need_zlp = (dL > dev_bytes) && ((dev_bytes % 64U) == 0U);
            msc_prepare_csw_data(st, MSC_CSW_PASSED, dL - dev_bytes);
            st->phase = MSC_PHASE_DATA_IN;
            break;
        }

        case 0x2AU: { /* WRITE (10) */
            uint32_t lba = rd_be32(&cb[2]);
            uint32_t count = rd_be16(&cb[7]);
            if (!st->virtual_ro && !hal_emmc_is_ready()) {
                msc_set_sense(st, 0x02U, 0x3AU, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (lba >= st->total_blocks_512 || count > (st->total_blocks_512 - lba)) {
                msc_set_sense(st, 0x05U, 0x21U, 0x00U);
                msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
                break;
            }
            if (count == 0U) {
                msc_clear_sense(st);
                msc_finish_no_data_cmd(st, MSC_CSW_PASSED);
                break;
            }
            uint32_t dev_bytes = count * 512U;
            if (dL == 0U) {
                msc_enter_reset_recovery(st, tag, 0U); /* Case 3: Hn < Do */
                break;
            }
            if ((flags & 0x80U) != 0U) {
                msc_enter_reset_recovery(st, tag, dL); /* Case 8: Hi != Do */
                break;
            }
            if (dL < dev_bytes) {
                msc_enter_reset_recovery(st, tag, dL); /* Case 13: Ho < Do */
                break;
            }
            if (st->virtual_ro) {
                /* Virtual RO mode: fail with DATA PROTECT (0x07/0x27/0x00) and stall OUT -> CSW=FAIL */
                msc_set_sense(st, 0x07U, 0x27U, 0x00U);
                msc_prepare_csw_data(st, MSC_CSW_FAILED, dL);
                st->ep_out_halted = true;
                st->phase = MSC_PHASE_STALL_OUT;
                break;
            }
            /* Coalesce sequential blocks in staging (up to 64 KB); flush if non-contiguous or full */
            uint32_t wr_max_blks = msc_max_coalesce_blks(st->staging_cap);
            if (st->wr_dirty &&
                ((st->wr_start_lba + st->wr_blk_cnt) != lba ||
                 st->wr_blk_cnt >= wr_max_blks)) {
                if (!msc_scsi_flush_write_cache(st)) {
                    msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                    msc_prepare_csw_data(st, MSC_CSW_FAILED, dL);
                    st->ep_out_halted = true;
                    st->phase = MSC_PHASE_STALL_OUT;
                    break;
                }
            }
            if (!st->wr_dirty) {
                st->wr_start_lba = lba;
                st->wr_blk_cnt = 0U;
            }
            msc_clear_sense(st);
            st->xfer_lba = lba;
            st->xfer_blocks_rem = count;
            st->xfer_dev_len = dev_bytes;
            st->xfer_bytes_done = 0U;
            st->out_blk_lba = lba;
            st->out_blk_off = 0U;
            st->wr_last_ms = now_ms;
            msc_prepare_csw_data(st, MSC_CSW_PASSED, dL - dev_bytes);
            st->phase = MSC_PHASE_DATA_OUT;
            break;
        }

        default:
            msc_set_sense(st, 0x05U, 0x20U, 0x00U); /* INVALID COMMAND OPERATION CODE */
            msc_finish_no_data_cmd(st, MSC_CSW_FAILED);
            break;
    }
}

bool msc_scsi_feed_data_out(msc_scsi_t *st,
                            const uint8_t *pkt,
                            size_t pkt_len,
                            uint32_t now_ms) {
    if (!st || st->phase != MSC_PHASE_DATA_OUT) {
        return false;
    }
    if (!pkt && pkt_len > 0U) {
        return false;
    }
    size_t off = 0U;
    uint32_t wr_max_blks = msc_max_coalesce_blks(st->staging_cap);
    while (off < pkt_len && st->xfer_bytes_done < st->xfer_dev_len) {
        if (!st->staging || wr_max_blks < 32U) {
            msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
            msc_prepare_csw_data(st, MSC_CSW_FAILED, st->cbw_data_len - st->xfer_bytes_done);
            st->ep_out_halted = true;
            st->phase = MSC_PHASE_STALL_OUT;
            return true;
        }
        if (st->wr_blk_cnt >= wr_max_blks) {
            if (!msc_scsi_flush_write_cache(st)) {
                msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                msc_prepare_csw_data(st, MSC_CSW_FAILED, st->cbw_data_len - st->xfer_bytes_done);
                st->ep_out_halted = true;
                st->phase = MSC_PHASE_STALL_OUT;
                return true;
            }
            st->wr_start_lba = st->out_blk_lba;
            st->wr_blk_cnt = 0U;
        }
        if (!st->wr_dirty) {
            st->wr_start_lba = st->out_blk_lba;
            st->wr_blk_cnt = 0U;
            st->wr_dirty = true;
        }

        size_t need_blk = 512U - (size_t)st->out_blk_off;
        size_t rem_xfer = (size_t)(st->xfer_dev_len - st->xfer_bytes_done);
        size_t take = pkt_len - off;
        if (take > need_blk) take = need_blk;
        if (take > rem_xfer) take = rem_xfer;

        memcpy(st->staging + (st->wr_blk_cnt * 512U) + st->out_blk_off, pkt + off, take);
        off += take;
        st->out_blk_off = (uint16_t)(st->out_blk_off + take);
        st->xfer_bytes_done += (uint32_t)take;
        st->wr_last_ms = now_ms;

        if (st->out_blk_off == 512U) {
            st->out_blk_off = 0U;
            st->wr_blk_cnt++;
            st->out_blk_lba++;
            if (st->xfer_blocks_rem > 0U) {
                st->xfer_blocks_rem--;
            }
            if (st->wr_blk_cnt >= wr_max_blks) {
                if (!msc_scsi_flush_write_cache(st)) {
                    msc_set_sense(st, 0x03U, 0x0CU, 0x00U);
                    msc_prepare_csw_data(st, MSC_CSW_FAILED, st->cbw_data_len - st->xfer_bytes_done);
                    st->ep_out_halted = true;
                    st->phase = MSC_PHASE_STALL_OUT;
                    return true;
                }
                if (st->xfer_blocks_rem > 0U) {
                    st->wr_start_lba = st->out_blk_lba;
                    st->wr_blk_cnt = 0U;
                }
            }
        }
    }

    if (st->xfer_bytes_done >= st->xfer_dev_len) {
        if (st->cbw_data_len > st->xfer_dev_len) {
            /* Case 11 (Ho > Do): stall EP3 OUT after consuming dev_len, then CSW */
            msc_prepare_csw_data(st, MSC_CSW_PASSED, st->cbw_data_len - st->xfer_bytes_done);
            st->ep_out_halted = true;
            st->phase = MSC_PHASE_STALL_OUT;
        } else {
            msc_prepare_csw_data(st, MSC_CSW_PASSED, 0U);
            st->phase = MSC_PHASE_CSW;
        }
    }
    return true;
}

size_t msc_scsi_next_data_in(msc_scsi_t *st, uint8_t out64[64], bool *out_send_zlp) {
    if (out_send_zlp) *out_send_zlp = false;
    if (!st || !out64 || st->phase != MSC_PHASE_DATA_IN) {
        return 0U;
    }

    if (st->in_from_staging && st->in_buf_off >= st->in_buf_len) {
        if (st->in_blocks_left > 0U) {
            uint32_t max_blks = (uint32_t)(st->staging_cap / 512U);
            if (max_blks > MSC_WRITE_COALESCE_MAX_BLKS) {
                max_blks = MSC_WRITE_COALESCE_MAX_BLKS;
            }
            uint32_t nblk = (st->in_blocks_left < max_blks) ? st->in_blocks_left : max_blks;
            if (!st->staging || nblk == 0U) {
                msc_set_sense(st, 0x03U, 0x11U, 0x00U);
                msc_prepare_csw_data(st, MSC_CSW_FAILED, st->cbw_data_len - st->xfer_bytes_done);
                st->ep_in_halted = true;
                st->phase = MSC_PHASE_STALL_IN;
                return 0U;
            }
            if (st->virtual_ro) {
                for (uint32_t b = 0U; b < nblk; b++) {
                    msc_synth_virtual_sector(st->in_next_lba + b, st->staging + (b * 512U));
                }
            } else if (!hal_emmc_read_blocks(st->in_next_lba, nblk, st->staging)) {
                msc_set_sense(st, 0x03U, 0x11U, 0x00U); /* UNRECOVERED READ ERROR */
                msc_prepare_csw_data(st, MSC_CSW_FAILED, st->cbw_data_len - st->xfer_bytes_done);
                st->ep_in_halted = true;
                st->phase = MSC_PHASE_STALL_IN;
                return 0U;
            }
            st->in_next_lba += nblk;
            st->in_blocks_left -= nblk;
            st->in_buf_off = 0U;
            st->in_buf_len = nblk * 512U;
        } else {
            if (st->need_zlp) {
                st->need_zlp = false;
                if (out_send_zlp) *out_send_zlp = true;
            }
            st->phase = MSC_PHASE_CSW;
            return 0U;
        }
    }

    if (!st->in_from_staging && st->in_buf_off >= st->in_buf_len) {
        if (st->need_zlp) {
            st->need_zlp = false;
            if (out_send_zlp) *out_send_zlp = true;
        }
        st->phase = MSC_PHASE_CSW;
        return 0U;
    }

    const uint8_t *src = st->in_from_staging ? st->staging : st->data_buf;
    uint32_t rem = st->in_buf_len - st->in_buf_off;
    size_t chunk = (rem > 64U) ? 64U : (size_t)rem;
    memcpy(out64, src + st->in_buf_off, chunk);
    st->in_buf_off += (uint32_t)chunk;
    st->xfer_bytes_done += (uint32_t)chunk;

    if (st->in_buf_off == st->in_buf_len && st->in_blocks_left == 0U && !st->need_zlp) {
        st->phase = MSC_PHASE_CSW;
    }
    return chunk;
}

bool msc_scsi_build_csw(msc_scsi_t *st, uint8_t out13[MSC_CSW_LEN]) {
    if (!st || !out13 || st->phase != MSC_PHASE_CSW) {
        return false;
    }
    memcpy(out13, st->csw_buf, MSC_CSW_LEN);
    st->phase = MSC_PHASE_CBW;
    return true;
}

/* =========================================================================
 * Phase 2: 2 x 32 KB Ping-Pong Write/Read Overlap Helpers
 * ========================================================================= */
void msc_pp_wr_init(msc_pp_wr_t *pp, uint8_t *staging_64k) {
    if (!pp) return;
    memset(pp, 0, sizeof(*pp));
    if (staging_64k) {
        pp->buf[0] = staging_64k;
        pp->buf[1] = staging_64k + MSC_PP_SLOT_BYTES;
    }
}

bool msc_pp_wr_isr_rx(msc_pp_wr_t *pp, const uint8_t *pkt, uint16_t amt) {
    if (!pp || !pp->active || !pkt) {
        return false;
    }
    uint8_t fs = pp->fill_slot & 1U;
    uint32_t pos = pp->bytes[fs];
    if (pp->state[fs] != MSC_PP_FILLING ||
        !pp->buf[fs] ||
        amt == 0U ||
        amt > pp->rem_bytes ||
        (uint32_t)amt > (MSC_PP_SLOT_BYTES - pos)) {
        pp->active = false;
        pp->fallback = true;
        return false;
    }
    memcpy(pp->buf[fs] + pos, pkt, amt);
    pos += (uint32_t)amt;
    pp->bytes[fs] = pos;
    pp->rem_bytes -= (uint32_t)amt;
    pp->done_bytes += (uint32_t)amt;

    if (pp->rem_bytes == 0U) {
        if (pos == MSC_PP_SLOT_BYTES) {
            pp->state[fs] = MSC_PP_READY;
        }
        pp->active = false;
        pp->paused = true; /* Hold next CBW in USBD FIFO until main() emits CSW */
    } else if (pos == MSC_PP_SLOT_BYTES) {
        pp->state[fs] = MSC_PP_READY;
        uint8_t ns = (uint8_t)(fs ^ 1U);
        pp->cur_lba += MSC_PP_SLOT_BLKS;
        pp->fill_slot = ns;
        if (pp->state[ns] == MSC_PP_FREE) {
            pp->lba[ns] = pp->cur_lba;
            pp->bytes[ns] = 0U;
            pp->state[ns] = MSC_PP_FILLING;
        } else {
            pp->paused = true; /* Both slots busy; hardware NAKs until finish_slot(ns) */
        }
    }
    return true;
}

void msc_pp_wr_finish_slot(msc_pp_wr_t *pp, uint8_t wr_slot, bool write_ok) {
    if (!pp) return;
    wr_slot &= 1U;
    if (!write_ok) {
        pp->deferred_err = true;
    }
    pp->state[wr_slot] = MSC_PP_FREE;
    pp->bytes[wr_slot] = 0U;
    pp->flush_head = (uint8_t)(wr_slot ^ 1U);

    if (pp->active && pp->paused && pp->fill_slot == wr_slot) {
        pp->lba[wr_slot] = pp->cur_lba;
        pp->bytes[wr_slot] = 0U;
        pp->state[wr_slot] = MSC_PP_FILLING;
        pp->paused = false;
    }
}

bool msc_pp_wr_flush_all(msc_pp_wr_t *pp) {
    if (!pp) return true;
    for (uint8_t i = 0U; i < 2U; i++) {
        if (pp->state[i] == MSC_PP_FILLING) {
            if (pp->bytes[i] > 0U) {
                pp->state[i] = MSC_PP_READY;
            } else {
                pp->state[i] = MSC_PP_FREE;
            }
        }
    }
    for (uint8_t iter = 0U; iter < 2U; iter++) {
        uint8_t h = pp->flush_head & 1U;
        if (pp->state[h] != MSC_PP_READY) {
            uint8_t alt = (uint8_t)(h ^ 1U);
            if (pp->state[alt] == MSC_PP_READY) {
                h = alt;
                pp->flush_head = h;
            } else {
                break;
            }
        }
        uint32_t nb = pp->bytes[h];
        uint32_t nblk = nb / 512U;
        bool wok = true;
        if (nblk > 0U && pp->buf[h] != NULL && (nb % 512U) == 0U) {
            pp->state[h] = MSC_PP_WRITING;
            wok = hal_emmc_write_blocks(pp->lba[h], nblk, pp->buf[h]);
        }
        msc_pp_wr_finish_slot(pp, h, wok);
    }
    return !pp->deferred_err;
}

void msc_pp_rd_init(msc_pp_rd_t *rd) {
    if (!rd) return;
    memset(rd, 0, sizeof(*rd));
}

uint16_t msc_pp_rd_isr_next(msc_pp_rd_t *rd, uint8_t dst64[64]) {
    if (!rd || !dst64 || !rd->active) {
        return 0U;
    }
    if (rd->cur_off >= rd->cur_len) {
        if (rd->next_ready && rd->next_ptr != NULL && rd->next_len > 0U) {
            rd->cur_ptr = rd->next_ptr;
            rd->cur_len = rd->next_len;
            rd->cur_off = 0U;
            rd->next_ready = false;
        } else {
            rd->active = false;
            return 0U;
        }
    }
    uint32_t rem = rd->cur_len - rd->cur_off;
    uint16_t chunk = (rem > 64U) ? 64U : (uint16_t)rem;
    memcpy(dst64, rd->cur_ptr + rd->cur_off, chunk);
    rd->cur_off += (uint32_t)chunk;
    return chunk;
}

/* =========================================================================
 * nRF52840 USBD EasyDMA & Hardware Lifecycle
 * ========================================================================= */
static volatile bool s_msc_active = false;

bool hal_usbd_msc_is_active(void) {
    return s_msc_active;
}

#ifndef DUBSPECIAL_HOST_TEST

#define MSC_DMA_EP0IN  (1UL << 0)
#define MSC_DMA_EP3IN  (1UL << 1)
#define MSC_DMA_EP3OUT (1UL << 2)

static const uint8_t s_msc_str0[4] = { 4U, MSC_USB_DESC_STRING, 0x09U, 0x04U };

static uint8_t s_msc_ep0_buf[96]    __attribute__((aligned(4)));
static uint8_t s_msc_ep3_rx_dma[64] __attribute__((aligned(4)));
static uint8_t s_msc_ep3_tx_dma[64] __attribute__((aligned(4)));
static char    s_msc_serial[20] = "0000000000000000";

static volatile uint32_t s_msc_dma_mask = 0UL;
static volatile uint32_t s_msc_reset_gen = 0UL;
static volatile bool     s_msc_usbd_enabled = false;
static volatile bool     s_msc_configured = false;
static volatile uint8_t  s_msc_cfg_val = 0U;

static volatile bool     s_msc_ep0_in_pending = false;
static volatile uint16_t s_msc_ep0_in_len = 0U;
static uint16_t          s_msc_ep0_off = 0U;
static uint16_t          s_msc_ep0_rem = 0U;
static bool              s_msc_ep0_need_zlp = false;

static volatile bool     s_msc_ep3_out_pending = false;
static volatile uint16_t s_msc_ep3_out_sz = 0U;
static volatile bool     s_msc_rx_ready = false;
static volatile bool     s_msc_rx_need_rearm = false;
static volatile uint16_t s_msc_rx_len = 0U;

static volatile bool     s_msc_ep3_in_busy = false;
static volatile bool     s_msc_ep3_in_pending = false;
static volatile uint16_t s_msc_ep3_in_len = 0U;

static volatile bool     s_msc_bot_need_reset_recovery = false;
static volatile bool     s_msc_bot_reset_pending = false;
static volatile bool     s_msc_ep3_in_halted = false;
static volatile bool     s_msc_ep3_out_halted = false;
static volatile uint8_t  s_msc_clear_halt_mask = 0U;

/* Phase 2 ping-pong ISR state (in RAM3 .bss, isolated from RAM2 s_dat0_raw for Errata 198) */
static msc_pp_wr_t       s_pp_wr;
static msc_pp_rd_t       s_pp_rd;

static inline void msc_errata_171_187_pre(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000003UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

static inline void msc_errata_171_187_post(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000000UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

static inline void msc_dma_begin(uint32_t bit) {
    s_msc_dma_mask |= bit;
    *(volatile uint32_t *)0x40027C1CUL = 0x00000082UL;
}

static inline void msc_dma_end(uint32_t bit) {
    s_msc_dma_mask &= ~bit;
    if (s_msc_dma_mask == 0UL) {
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }
}

static void msc_format_serial(void) {
    static const char hex[] = "0123456789ABCDEF";
    uint32_t hi = NRF_FICR->DEVICEID[1];
    uint32_t lo = NRF_FICR->DEVICEID[0];
    for (int i = 0; i < 8; i++) {
        s_msc_serial[i]     = hex[(hi >> ((7 - i) * 4)) & 0xFU];
        s_msc_serial[8 + i] = hex[(lo >> ((7 - i) * 4)) & 0xFU];
    }
    s_msc_serial[16] = '\0';
}

static size_t msc_build_utf16(const char *ascii, uint8_t *dst, size_t max_len) {
    size_t slen = strlen(ascii);
    size_t blen = 2U + slen * 2U;
    if (blen > max_len) {
        blen = max_len;
        slen = (blen - 2U) / 2U;
    }
    dst[0] = (uint8_t)blen;
    dst[1] = MSC_USB_DESC_STRING;
    for (size_t i = 0U; i < slen; i++) {
        dst[2U + i * 2U] = (uint8_t)ascii[i];
        dst[3U + i * 2U] = 0x00U;
    }
    return blen;
}

static void msc_pump_dma(void) {
    if (s_msc_dma_mask != 0UL) {
        return;
    }
    if (s_msc_ep3_out_pending && s_msc_configured && !s_msc_rx_ready && !s_pp_wr.paused) {
        uint16_t sz = s_msc_ep3_out_sz;
        s_msc_ep3_out_pending = false;
        if (sz == 0U) {
            s_msc_rx_len = 0U;
            s_msc_rx_need_rearm = true;
            s_msc_rx_ready = true;
        } else {
            NRF_USBD->EVENTS_ENDEPOUT[MSC_EP_BULK_IDX] = 0UL;
            msc_dma_begin(MSC_DMA_EP3OUT);
            NRF_USBD->EPOUT[MSC_EP_BULK_IDX].PTR = (uint32_t)s_msc_ep3_rx_dma;
            NRF_USBD->EPOUT[MSC_EP_BULK_IDX].MAXCNT = sz;
            NRF_USBD->TASKS_STARTEPOUT[MSC_EP_BULK_IDX] = 1UL;
        }
    } else if (s_msc_ep0_in_pending) {
        uint16_t chunk = s_msc_ep0_in_len;
        s_msc_ep0_in_pending = false;
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        msc_dma_begin(MSC_DMA_EP0IN);
        NRF_USBD->EPIN[0].PTR = (uint32_t)&s_msc_ep0_buf[s_msc_ep0_off];
        NRF_USBD->EPIN[0].MAXCNT = chunk;
        NRF_USBD->TASKS_STARTEPIN[0] = 1UL;
    } else if (s_msc_ep3_in_pending && s_msc_configured && !s_msc_ep3_in_busy) {
        uint16_t chunk = s_msc_ep3_in_len;
        s_msc_ep3_in_pending = false;
        s_msc_ep3_in_busy = true;
        NRF_USBD->EVENTS_ENDEPIN[MSC_EP_BULK_IDX] = 0UL;
        msc_dma_begin(MSC_DMA_EP3IN);
        NRF_USBD->EPIN[MSC_EP_BULK_IDX].PTR = (uint32_t)s_msc_ep3_tx_dma;
        NRF_USBD->EPIN[MSC_EP_BULK_IDX].MAXCNT = chunk;
        NRF_USBD->TASKS_STARTEPIN[MSC_EP_BULK_IDX] = 1UL;
    }
}

static void msc_ep0_start_in(const uint8_t *data, size_t len, uint16_t wLength) {
    size_t total = (len < wLength) ? len : wLength;
    if (total > sizeof(s_msc_ep0_buf)) {
        total = sizeof(s_msc_ep0_buf);
    }
    if (total > 0U && data) {
        memcpy(s_msc_ep0_buf, data, total);
    }
    s_msc_ep0_off = 0U;
    s_msc_ep0_rem = (uint16_t)total;
    s_msc_ep0_need_zlp = (total > 0U && (total % 64U) == 0U && total < wLength);
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    s_msc_ep0_in_len = (s_msc_ep0_rem > 64U) ? 64U : s_msc_ep0_rem;
    s_msc_ep0_in_pending = true;
    msc_pump_dma();
}

static void msc_handle_ep0_setup(void) {
    s_msc_ep0_in_pending = false;
    uint8_t bmReqType = (uint8_t)NRF_USBD->BMREQUESTTYPE;
    uint8_t bRequest  = (uint8_t)NRF_USBD->BREQUEST;
    uint16_t wValue   = (uint16_t)(NRF_USBD->WVALUEL | (NRF_USBD->WVALUEH << 8));
    uint16_t wIndex   = (uint16_t)(NRF_USBD->WINDEXL | (NRF_USBD->WINDEXH << 8));
    uint16_t wLength  = (uint16_t)(NRF_USBD->WLENGTHL | (NRF_USBD->WLENGTHH << 8));

    /* Class-specific MSC BOT 1.0 requests */
    if ((bmReqType & 0x60U) == 0x20U) {
        if (bRequest == MSC_REQ_GET_MAX_LUN &&
            bmReqType == 0xA1U && wValue == 0U && wIndex == 0U && wLength == 1U) {
            uint8_t max_lun = 0x00U;
            msc_ep0_start_in(&max_lun, 1U, wLength);
            return;
        }
        if (bRequest == MSC_REQ_BOT_RESET &&
            bmReqType == 0x21U && wValue == 0U && wIndex == 0U && wLength == 0U) {
            s_msc_bot_need_reset_recovery = false;
            s_msc_bot_reset_pending = true;
            s_msc_reset_gen++;
            s_msc_ep3_in_busy = false;
            s_msc_ep3_in_pending = false;
            s_msc_ep3_out_pending = false;
            s_msc_rx_ready = false;
            s_msc_rx_need_rearm = false;
            s_pp_wr.active = false;
            s_pp_wr.paused = false;
            s_pp_wr.fallback = false;
            s_pp_rd.active = false;
            s_pp_rd.next_ready = false;
            s_msc_dma_mask &= ~(MSC_DMA_EP3IN | MSC_DMA_EP3OUT);
            if (s_msc_dma_mask == 0UL) {
                *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
            }
            NRF_USBD->SIZE_EPOUT[MSC_EP_BULK_IDX] = 0UL;
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            return;
        }
        NRF_USBD->TASKS_EP0STALL = 1UL;
        return;
    }

    if ((bmReqType & 0x60U) != 0x00U) {
        NRF_USBD->TASKS_EP0STALL = 1UL;
        return;
    }

    switch (bRequest) {
        case 0x00U: { /* GET_STATUS */
            if (wValue != 0U || wLength != 2U) {
                NRF_USBD->TASKS_EP0STALL = 1UL;
                break;
            }
            uint8_t st[2] = { 0U, 0U };
            if (bmReqType == 0x82U) {
                uint8_t ep = (uint8_t)(wIndex & 0xFFU);
                if (ep == MSC_EP_BULK_OUT) {
                    st[0] = s_msc_ep3_out_halted ? 1U : 0U;
                } else if (ep == MSC_EP_BULK_IN) {
                    st[0] = s_msc_ep3_in_halted ? 1U : 0U;
                } else if (ep != 0x00U && ep != 0x80U) {
                    NRF_USBD->TASKS_EP0STALL = 1UL;
                    break;
                }
            }
            msc_ep0_start_in(st, 2U, wLength);
            break;
        }

        case 0x01U: /* CLEAR_FEATURE */
        case 0x03U: /* SET_FEATURE */
            if (bmReqType == 0x02U && wValue == 0U && wLength == 0U) {
                uint8_t ep = (uint8_t)(wIndex & 0xFFU);
                if (ep == MSC_EP_BULK_OUT || ep == MSC_EP_BULK_IN) {
                    if (bRequest == 0x03U) {
                        NRF_USBD->EPSTALL = 0x100UL | (uint32_t)ep;
                        if (ep == MSC_EP_BULK_OUT) s_msc_ep3_out_halted = true;
                        else s_msc_ep3_in_halted = true;
                    } else if (s_msc_bot_need_reset_recovery) {
                        /* BOT §6.6.1: refuse CLEAR_FEATURE until 0xFF BOT reset arrives */
                        NRF_USBD->EPSTALL = 0x100UL | (uint32_t)ep;
                        if (ep == MSC_EP_BULK_OUT) s_msc_ep3_out_halted = true;
                        else s_msc_ep3_in_halted = true;
                    } else {
                        NRF_USBD->EPSTALL = (uint32_t)ep;
                        if (ep == MSC_EP_BULK_OUT) {
                            NRF_USBD->DTOGGLE = (1UL << 8) | MSC_EP_BULK_IDX;
                            s_msc_ep3_out_halted = false;
                            s_msc_ep3_out_pending = false;
                            s_msc_rx_ready = false;
                            s_msc_rx_need_rearm = false;
                            s_pp_wr.active = false;
                            s_pp_wr.paused = false;
                            s_pp_wr.fallback = false;
                            NRF_USBD->SIZE_EPOUT[MSC_EP_BULK_IDX] = 0UL;
                            s_msc_clear_halt_mask |= 0x01U;
                        } else {
                            NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | MSC_EP_BULK_IDX;
                            s_msc_ep3_in_halted = false;
                            s_msc_ep3_in_busy = false;
                            s_msc_ep3_in_pending = false;
                            s_pp_rd.active = false;
                            s_pp_rd.next_ready = false;
                            s_msc_clear_halt_mask |= 0x02U;
                        }
                    }
                    NRF_USBD->TASKS_EP0STATUS = 1UL;
                } else if (ep == 0x00U || ep == 0x80U) {
                    NRF_USBD->TASKS_EP0STATUS = 1UL;
                } else {
                    NRF_USBD->TASKS_EP0STALL = 1UL;
                }
            } else {
                NRF_USBD->TASKS_EP0STALL = 1UL;
            }
            break;

        case 0x05U: /* SET_ADDRESS: handled in hardware */
            break;

        case 0x06U: { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wValue >> 8);
            uint8_t didx  = (uint8_t)(wValue & 0xFFU);
            if (dtype == MSC_USB_DESC_DEVICE) {
                msc_ep0_start_in(s_msc_dev_desc, sizeof(s_msc_dev_desc), wLength);
            } else if (dtype == MSC_USB_DESC_CONFIG) {
                msc_ep0_start_in(s_msc_cfg_desc, sizeof(s_msc_cfg_desc), wLength);
            } else if (dtype == MSC_USB_DESC_STRING) {
                uint8_t tmp[64];
                if (didx == 0U) {
                    msc_ep0_start_in(s_msc_str0, sizeof(s_msc_str0), wLength);
                } else if (didx == 1U) {
                    msc_ep0_start_in(tmp, msc_build_utf16("dub+special", tmp, sizeof(tmp)), wLength);
                } else if (didx == 2U) {
                    msc_ep0_start_in(tmp, msc_build_utf16("dub+special SP-1 Drive", tmp, sizeof(tmp)), wLength);
                } else if (didx == 3U) {
                    msc_ep0_start_in(tmp, msc_build_utf16(s_msc_serial, tmp, sizeof(tmp)), wLength);
                } else {
                    NRF_USBD->TASKS_EP0STALL = 1UL;
                }
            } else {
                /* Intentionally stall BOS (0x0F) and unknown descriptors */
                NRF_USBD->TASKS_EP0STALL = 1UL;
            }
            break;
        }

        case 0x08U: { /* GET_CONFIGURATION */
            uint8_t cfg = s_msc_cfg_val;
            msc_ep0_start_in(&cfg, 1U, wLength);
            break;
        }

        case 0x09U: /* SET_CONFIGURATION */
            s_msc_cfg_val = (uint8_t)(wValue & 0xFFU);
            if (s_msc_cfg_val == 1U) {
                NRF_USBD->EPINEN  = (1UL << 0) | (1UL << MSC_EP_BULK_IDX);
                NRF_USBD->EPOUTEN = (1UL << 0) | (1UL << MSC_EP_BULK_IDX);
                NRF_USBD->EPSTALL = MSC_EP_BULK_OUT;
                NRF_USBD->EPSTALL = MSC_EP_BULK_IN;
                NRF_USBD->DTOGGLE = (1UL << 8) | MSC_EP_BULK_IDX;
                NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | MSC_EP_BULK_IDX;
                s_msc_bot_need_reset_recovery = false;
                s_msc_ep3_in_halted = false;
                s_msc_ep3_out_halted = false;
                s_msc_ep3_in_busy = false;
                s_msc_ep3_in_pending = false;
                s_msc_ep3_out_pending = false;
                s_msc_rx_ready = false;
                s_msc_rx_need_rearm = false;
                s_pp_wr.active = false;
                s_pp_wr.paused = false;
                s_pp_wr.fallback = false;
                s_pp_rd.active = false;
                s_pp_rd.next_ready = false;
                s_msc_clear_halt_mask = 0U;
                s_msc_configured = true;
                NRF_USBD->SIZE_EPOUT[MSC_EP_BULK_IDX] = 0UL;
            } else {
                s_msc_configured = false;
                s_msc_ep3_in_busy = false;
                s_msc_ep3_in_pending = false;
                s_msc_ep3_out_pending = false;
                s_msc_rx_ready = false;
                s_msc_rx_need_rearm = false;
                s_pp_wr.active = false;
                s_pp_wr.paused = false;
                s_pp_wr.fallback = false;
                s_pp_rd.active = false;
                s_pp_rd.next_ready = false;
                s_msc_dma_mask = 0UL;
                *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                NRF_USBD->EPINEN  = (1UL << 0);
                NRF_USBD->EPOUTEN = (1UL << 0);
            }
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;

        case 0x0AU: { /* GET_INTERFACE */
            uint8_t alt = 0U;
            msc_ep0_start_in(&alt, 1U, wLength);
            break;
        }

        case 0x0BU: /* SET_INTERFACE */
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;

        default:
            NRF_USBD->TASKS_EP0STALL = 1UL;
            break;
    }
}

void hal_usbd_msc_irq_handler(void) {
    if (NRF_USBD->EVENTS_USBRESET != 0UL) {
        NRF_USBD->EVENTS_USBRESET = 0UL;
        NRF_USBD->LOWPOWER = 0UL;
        s_msc_reset_gen++;
        s_msc_configured = false;
        s_msc_cfg_val = 0U;
        s_msc_ep0_in_pending = false;
        s_msc_ep0_rem = 0U;
        s_msc_ep0_need_zlp = false;
        s_msc_ep3_in_busy = false;
        s_msc_ep3_in_pending = false;
        s_msc_ep3_out_pending = false;
        s_msc_rx_ready = false;
        s_msc_rx_need_rearm = false;
        s_pp_wr.active = false;
        s_pp_wr.paused = false;
        s_pp_wr.fallback = false;
        s_pp_rd.active = false;
        s_pp_rd.next_ready = false;
        s_msc_bot_need_reset_recovery = false;
        s_msc_bot_reset_pending = false;
        s_msc_ep3_in_halted = false;
        s_msc_ep3_out_halted = false;
        s_msc_clear_halt_mask = 0U;
        s_msc_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
        NRF_USBD->EPINEN  = (1UL << 0);
        NRF_USBD->EPOUTEN = (1UL << 0);
    }

    if (NRF_USBD->EVENTS_USBEVENT != 0UL) {
        NRF_USBD->EVENTS_USBEVENT = 0UL;
        uint32_t cause = NRF_USBD->EVENTCAUSE;
        NRF_USBD->EVENTCAUSE = cause;
        if ((cause & (USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk)) != 0UL) {
            NRF_USBD->LOWPOWER = 0UL;
        }
    }

    if (NRF_USBD->EVENTS_EP0SETUP != 0UL) {
        NRF_USBD->EVENTS_EP0SETUP = 0UL;
        msc_handle_ep0_setup();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        msc_dma_end(MSC_DMA_EP0IN);
        msc_pump_dma();
    }

    if (NRF_USBD->EVENTS_EP0DATADONE != 0UL) {
        NRF_USBD->EVENTS_EP0DATADONE = 0UL;
        uint16_t sent = (s_msc_ep0_rem > 64U) ? 64U : s_msc_ep0_rem;
        s_msc_ep0_off = (uint16_t)(s_msc_ep0_off + sent);
        s_msc_ep0_rem = (uint16_t)(s_msc_ep0_rem - sent);
        if (s_msc_ep0_rem > 0U) {
            s_msc_ep0_in_len = (s_msc_ep0_rem > 64U) ? 64U : s_msc_ep0_rem;
            s_msc_ep0_in_pending = true;
            msc_pump_dma();
        } else if (s_msc_ep0_need_zlp) {
            s_msc_ep0_need_zlp = false;
            s_msc_ep0_off = 0U;
            s_msc_ep0_in_len = 0U;
            s_msc_ep0_in_pending = true;
            msc_pump_dma();
        } else {
            NRF_USBD->TASKS_EP0STATUS = 1UL;
        }
    }

    if (NRF_USBD->EVENTS_ENDEPIN[MSC_EP_BULK_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[MSC_EP_BULK_IDX] = 0UL;
        msc_dma_end(MSC_DMA_EP3IN);
        msc_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[MSC_EP_BULK_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[MSC_EP_BULK_IDX] = 0UL;
        msc_dma_end(MSC_DMA_EP3OUT);
        uint32_t amt = NRF_USBD->EPOUT[MSC_EP_BULK_IDX].AMOUNT;
        if (amt > sizeof(s_msc_ep3_rx_dma)) amt = sizeof(s_msc_ep3_rx_dma);
        /* Per nRF52840 PS §6.35.7, ENDEPOUT[3] automatically re-arms EP3 OUT
         * to accept at most one next packet into the USBD hardware FIFO while
         * NAKing any further OUT packets until the next STARTEPOUT[3] finishes.
         * Never write SIZE_EPOUT[3] = 0 after a non-zero DMA packet, or the
         * incoming packet N+2 overwrites bytes 0..2 of packet N+1 in the FIFO! */
        if (s_pp_wr.active && s_msc_configured &&
            msc_pp_wr_isr_rx(&s_pp_wr, s_msc_ep3_rx_dma, (uint16_t)amt)) {
            msc_pump_dma();
        } else {
            s_msc_rx_len = (uint16_t)amt;
            s_msc_rx_ready = true;
            msc_pump_dma();
        }
    }

    if (NRF_USBD->EVENTS_EPDATA != 0UL) {
        NRF_USBD->EVENTS_EPDATA = 0UL;
        uint32_t st = NRF_USBD->EPDATASTATUS;
        NRF_USBD->EPDATASTATUS = st;
        if ((st & (1UL << MSC_EP_BULK_IDX)) != 0UL) {
            s_msc_ep3_in_busy = false;
            if (s_pp_rd.active && s_msc_configured && !s_msc_ep3_in_halted) {
                uint16_t n = msc_pp_rd_isr_next(&s_pp_rd, s_msc_ep3_tx_dma);
                if (n > 0U) {
                    s_msc_ep3_in_len = n;
                    s_msc_ep3_in_pending = true;
                }
            }
        }
        if ((st & (1UL << (16U + MSC_EP_BULK_IDX))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[MSC_EP_BULK_IDX];
            if (sz > sizeof(s_msc_ep3_rx_dma)) sz = sizeof(s_msc_ep3_rx_dma);
            s_msc_ep3_out_sz = (uint16_t)sz;
            s_msc_ep3_out_pending = true;
        }
        msc_pump_dma();
    }
}

static void msc_usbd_power_up(void) {
    if ((NRF_CLOCK->HFCLKSTAT & ((1UL << 16) | 1UL)) != ((1UL << 16) | 1UL)) {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_HFCLKSTART = 1UL;
        for (uint32_t g = 200000UL; NRF_CLOCK->EVENTS_HFCLKSTARTED == 0UL && g > 0UL; g--) {}
    }

    /* Live-switch teardown: disable IRQ, clear Errata 199, hold >= 100 ms SE0 */
    NVIC_DisableIRQ(USBD_IRQn);
    s_msc_dma_mask = 0UL;
    *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    NRF_USBD->USBPULLUP = 0UL;
    NRF_USBD->INTENCLR = 0xFFFFFFFFUL;
    NRF_USBD->ENABLE = 0UL;
    s_msc_configured = false;
    s_msc_cfg_val = 0U;
    s_msc_ep0_in_pending = false;
    s_msc_ep3_in_busy = false;
    s_msc_ep3_in_pending = false;
    s_msc_ep3_out_pending = false;
    s_msc_rx_ready = false;
    s_msc_rx_need_rearm = false;
    s_msc_bot_need_reset_recovery = false;
    s_msc_bot_reset_pending = false;
    s_msc_ep3_in_halted = false;
    s_msc_ep3_out_halted = false;
    s_msc_clear_halt_mask = 0U;
    for (uint32_t d = 0U; d < 100U; d += 20U) {
        bsp_wdt_feed();
        bsp_delay_ms(20U);
    }

    msc_errata_171_187_pre();
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk | USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->ENABLE = 1UL;

    uint32_t guard = 500000UL;
    while ((NRF_USBD->EVENTCAUSE & USBD_EVENTCAUSE_READY_Msk) == 0UL && --guard > 0UL) {}
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk;
    msc_errata_171_187_post();

    guard = 500000UL;
    while ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_OUTPUTRDY_Msk) == 0UL && --guard > 0UL) {}

    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->EVENTS_USBRESET = 0UL;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->EVENTS_EP0SETUP = 0UL;
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    NRF_USBD->EVENTS_EPDATA = 0UL;
    for (uint32_t ep = 0U; ep < 8U; ep++) {
        NRF_USBD->EVENTS_ENDEPIN[ep] = 0UL;
        NRF_USBD->EVENTS_ENDEPOUT[ep] = 0UL;
    }
    NRF_USBD->EPINEN  = (1UL << 0);
    NRF_USBD->EPOUTEN = (1UL << 0);
    NRF_USBD->INTENSET =
        (1UL << 0)  | /* USBRESET */
        (1UL << 2)  | /* ENDEPIN[0] */
        (1UL << (2U + MSC_EP_BULK_IDX))  | /* ENDEPIN[3] */
        (1UL << 10) | /* EP0DATADONE */
        (1UL << (12U + MSC_EP_BULK_IDX)) | /* ENDEPOUT[3] */
        (1UL << 22) | /* USBEVENT */
        (1UL << 23) | /* EP0SETUP */
        (1UL << 24);  /* EPDATA */

    NVIC_SetPriority(USBD_IRQn, 3U);
    NVIC_ClearPendingIRQ(USBD_IRQn);
    NVIC_EnableIRQ(USBD_IRQn);
    NRF_USBD->USBPULLUP = 1UL;
    s_msc_usbd_enabled = true;
}

static void msc_usbd_disconnect_dwell(uint32_t ms) {
    NRF_USBD->USBPULLUP = 0UL;
    uint32_t elapsed = 0U;
    while (elapsed < ms) {
        bsp_wdt_feed();
        uint32_t step = ms - elapsed;
        if (step > 20U) step = 20U;
        bsp_delay_ms(step);
        elapsed += step;
    }
}

/* Inlined 4-step R->L Side LED chase (zero firmware/ui or firmware/modes dependencies -> SMOKE=1 clean) */
static void msc_apply_power_chase(uint8_t leds[SP1_LED_COUNT], uint32_t held_ms) {
    if (held_ms < 350U) return;
    uint32_t raw_step = ((held_ms - 350U) / 110U) & 3U;
    uint32_t head = 3U - raw_step;
    uint32_t tail = (head + 1U) & 3U;
    leds[SP1_LED_PLAY_1 + 0U] = 0U;
    leds[SP1_LED_PLAY_1 + 1U] = 0U;
    leds[SP1_LED_PLAY_1 + 2U] = 0U;
    leds[SP1_LED_PLAY_1 + 3U] = 0U;
    leds[SP1_LED_PLAY_1 + head] = 255U;
    leds[SP1_LED_PLAY_1 + tail] = 55U;
}

static void msc_fmt_progress_cb(uint8_t pct, void *ctx) {
    (void)ctx;
    uint8_t leds[SP1_LED_COUNT];
    memset(leds, 0, sizeof(leds));
    for (uint8_t i = 0U; i < 4U; i++) {
        uint8_t lo = (uint8_t)(i * 25U);
        if (pct >= (uint8_t)(lo + 25U)) {
            leds[SP1_LED_TRACK_1 + i] = 240U;
        } else if (pct > lo) {
            leds[SP1_LED_TRACK_1 + i] = (uint8_t)(((uint32_t)(pct - lo) * 240U) / 25U);
        }
    }
    leds[SP1_LED_PLAY_1] = 80U;
    hal_leds_set_all(leds);
}

static void msc_sync_hw_stalls(const msc_scsi_t *st) {
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (st->need_reset_recovery) {
        s_msc_bot_need_reset_recovery = true;
    }
    if (st->ep_in_halted && !s_msc_ep3_in_halted) {
        s_msc_ep3_in_halted = true;
        s_msc_ep3_in_busy = false;
        s_msc_ep3_in_pending = false;
        NRF_USBD->EPSTALL = 0x100UL | MSC_EP_BULK_IN;
    }
    if (st->ep_out_halted && !s_msc_ep3_out_halted) {
        s_msc_ep3_out_halted = true;
        NRF_USBD->EPSTALL = 0x100UL | MSC_EP_BULK_OUT;
    }
    __set_PRIMASK(pm);
}

static bool msc_tx_packet_blocking(const uint8_t *pkt,
                                   size_t len,
                                   uint32_t reset_gen,
                                   bool *fn_seen_rel,
                                   bool *fn_holding,
                                   uint32_t *fn_press_ms,
                                   bool was_vbus,
                                   bool *pwr_off_out,
                                   bool *unplug_out) {
    uint32_t t0 = bsp_millis();
    while (s_msc_ep3_in_busy || s_msc_ep3_in_pending) {
        bsp_wdt_feed();
        if (s_msc_reset_gen != reset_gen || !s_msc_configured || s_msc_ep3_in_halted) {
            return false;
        }
        if (was_vbus && (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
            *unplug_out = true;
            return false;
        }
        bool fn_down = !bsp_gpio_read(SP1_PIN_BTN_FN);
        if (!fn_down) {
            *fn_seen_rel = true;
            *fn_holding = false;
        } else if (*fn_seen_rel) {
            uint32_t now = bsp_millis();
            if (!*fn_holding) {
                *fn_holding = true;
                *fn_press_ms = now;
            } else {
                uint32_t held = (uint32_t)(now - *fn_press_ms);
                if (held >= 350U) {
                    uint8_t leds[SP1_LED_COUNT];
                    memset(leds, 0, sizeof(leds));
                    msc_apply_power_chase(leds, held);
                    hal_leds_set_all(leds);
                }
                if (held >= 3000U) {
                    *pwr_off_out = true;
                    return false;
                }
            }
        }
        if ((uint32_t)(bsp_millis() - t0) >= 2000U) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            s_msc_ep3_in_busy = false;
            s_msc_ep3_in_pending = false;
            __set_PRIMASK(pm);
            return false;
        }
    }

    if (len > 0U && pkt) {
        memcpy(s_msc_ep3_tx_dma, pkt, len);
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    if (s_msc_reset_gen != reset_gen || !s_msc_configured || s_msc_ep3_in_halted) {
        __set_PRIMASK(pm);
        return false;
    }
    s_msc_ep3_in_len = (uint16_t)len;
    s_msc_ep3_in_pending = true;
    msc_pump_dma();
    __set_PRIMASK(pm);
    return true;
}

void hal_usbd_msc_run(uint8_t *staging_16k, size_t staging_cap) {
    /* Stop any background eMMC DMA & I2S before touching shared s_mode.xfer */
    hal_emmc_stop_stream();
    if (NRF_I2S->ENABLE != 0UL) {
        NRF_I2S->TASKS_STOP = 1UL;
        NRF_I2S->ENABLE = 0UL;
    }

    /* USB descriptor reports bMaxPower = 50 (100 mA) for iOS/iPadOS adapter compatibility;
     * P1.00 (BQ24232 ISET) stays Hi-Z per SP-1-dev. */
    bsp_ladder_power(true);

    if (!hal_emmc_is_ready()) {
        (void)hal_emmc_init();
    }
    hal_emmc_set_strict_read_crc(true);

    bool is_fat32 = (staging_16k && staging_cap >= 512U) ? msc_probe_fat32_volume(staging_16k) : false;
    /* Phase 1B: Enable volatile eMMC write cache (EXT_CSD[33] = 1) for RW FAT32 speed;
     * flushed on 250 ms idle, SYNCHRONIZE CACHE, START STOP UNIT, 3s ••, DFU, & battery VBUS unplug.
     * NEVER touches OTP EXT_CSD[167]. */
    bool msc_wr_cache_on = is_fat32 ? hal_emmc_set_write_cache(true) : false;

    msc_format_serial();
    msc_scsi_t scsi;
    msc_scsi_init(&scsi, staging_16k, staging_cap, !is_fat32, s_msc_serial);

    const bool use_pp = (staging_16k != NULL && staging_cap >= (2U * MSC_PP_SLOT_BYTES));
    if (use_pp) {
        msc_pp_wr_init(&s_pp_wr, staging_16k);
        msc_pp_rd_init(&s_pp_rd);
    }

    s_msc_usbd_enabled = false;
    s_msc_configured = false;
    s_msc_cfg_val = 0U;
    s_msc_dma_mask = 0UL;
    s_msc_reset_gen = 0UL;
    s_msc_active = true;

    bool was_vbus_present = false;
    if ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0UL) {
        msc_usbd_power_up();
        was_vbus_present = true;
    }

    uint32_t last_reset_gen = s_msc_reset_gen;
    bool fn_seen_released = bsp_gpio_read(SP1_PIN_BTN_FN);
    bool fn_holding = false;
    uint32_t fn_press_ms = 0U;
    bool dfu_holding = false;
    uint32_t dfu_press_ms = 0U;
    bool fmt_holding = false;
    uint32_t fmt_press_ms = 0U;
    uint32_t fmt_err_until = 0U;
    uint32_t last_saadc_ms = 0U;
    uint32_t last_led_ms = 0U;
    uint32_t last_write_ms = 0U;
    uint32_t last_read_ms = 0U;
    uint32_t last_usb_ms = bsp_millis();
    bool pwr_off_requested = false;
    bool unplug_exit = false;

    while (!pwr_off_requested && !unplug_exit) {
        bsp_wdt_feed();
        uint32_t now = bsp_millis();

        /* Track VBUS transitions (battery-first safe: only exit on 1 -> 0 falling edge) */
        bool vbus_now = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0UL;
        if (vbus_now && !s_msc_usbd_enabled) {
            msc_usbd_power_up();
            was_vbus_present = true;
            last_reset_gen = s_msc_reset_gen;
        } else if (was_vbus_present && !vbus_now) {
            unplug_exit = true;
            break;
        }

        /* Sync USB / BOT reset generation */
        if (s_msc_reset_gen != last_reset_gen) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            bool was_bot = s_msc_bot_reset_pending;
            s_msc_bot_reset_pending = false;
            last_reset_gen = s_msc_reset_gen;
            __set_PRIMASK(pm);
            if (was_bot) {
                msc_scsi_on_bot_reset(&scsi);
            } else {
                msc_scsi_on_bus_reset(&scsi);
            }
        }

        /* Sync CLEAR_FEATURE(ENDPOINT_HALT) events into BOT FSM */
        if (s_msc_clear_halt_mask != 0U) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            uint8_t cm = s_msc_clear_halt_mask;
            s_msc_clear_halt_mask = 0U;
            __set_PRIMASK(pm);
            if ((cm & 0x01U) != 0U) (void)msc_scsi_clear_halt(&scsi, MSC_EP_BULK_OUT);
            if ((cm & 0x02U) != 0U) (void)msc_scsi_clear_halt(&scsi, MSC_EP_BULK_IN);
        }

        /* Poll •• 3s power-off directly via GPIO for crisp chase response */
        uint32_t fn_held_ms = 0U;
        if (bsp_gpio_read(SP1_PIN_BTN_FN)) {
            fn_seen_released = true;
            fn_holding = false;
        } else if (fn_seen_released) {
            if (!fn_holding) {
                fn_holding = true;
                fn_press_ms = now;
            }
            fn_held_ms = (uint32_t)(now - fn_press_ms);
            if (fn_held_ms >= 3000U) {
                pwr_off_requested = true;
                break;
            }
        }

        /* Poll SAADC every >= 16 ms only when idle/CBW so scans never stall Bulk bursts */
        uint32_t fmt_held_ms = 0U;
        if (scsi.phase == MSC_PHASE_CBW && (uint32_t)(now - last_saadc_ms) >= 16U) {
            last_saadc_ms = now;
            hal_saadc_sample_t sa;
            if (hal_saadc_scan(&sa)) {
                bool dfu_now = (sa.buttons_mask & (SP1_BTN_T1 | SP1_BTN_T4)) == (SP1_BTN_T1 | SP1_BTN_T4);
                if (dfu_now) {
                    if (!dfu_holding) {
                        dfu_holding = true;
                        dfu_press_ms = now;
                    } else if ((uint32_t)(now - dfu_press_ms) >= 1200U) {
                        if (use_pp) {
                            (void)msc_pp_wr_flush_all(&s_pp_wr);
                        }
                        (void)msc_scsi_flush_write_cache(&scsi);
                        (void)hal_emmc_flush_cache();
                        if (msc_wr_cache_on) {
                            (void)hal_emmc_set_write_cache(false);
                            msc_wr_cache_on = false;
                        }
                        hal_emmc_set_strict_read_crc(false);
                        hal_emmc_deinit();
                        NRF_USBD->USBPULLUP = 0UL;
                        uint8_t cue[SP1_LED_COUNT] = { 240U, 240U, 240U, 240U, 0U, 0U, 0U, 0U };
                        hal_leds_set_all(cue);
                        bsp_delay_ms(20U);
                        bsp_enter_dfu();
                    }
                } else {
                    dfu_holding = false;
                }

                bool fmt_now = scsi.virtual_ro &&
                               ((sa.buttons_mask & (SP1_BTN_T1 | SP1_BTN_T2 | SP1_BTN_T4)) ==
                                (SP1_BTN_T1 | SP1_BTN_T2));
                if (fmt_now) {
                    if (!fmt_holding) {
                        fmt_holding = true;
                        fmt_press_ms = now;
                    }
                    fmt_held_ms = (uint32_t)(now - fmt_press_ms);
                    if (fmt_held_ms >= 2000U) {
                        fmt_holding = false;
                        if (!hal_emmc_is_ready()) {
                            fmt_err_until = now + 800U;
                        } else {
                            /* Disconnect gently while formatting so host doesn't time out CBWs */
                            if (use_pp) {
                                (void)msc_pp_wr_flush_all(&s_pp_wr);
                                msc_pp_wr_init(&s_pp_wr, staging_16k);
                                msc_pp_rd_init(&s_pp_rd);
                            }
                            if (s_msc_usbd_enabled) {
                                NRF_USBD->USBPULLUP = 0UL;
                            }
                            bool fmt_ok = msc_mkfs_fat32(staging_16k, staging_cap, msc_fmt_progress_cb, NULL);
                            if (fmt_ok) {
                                msc_wr_cache_on = hal_emmc_set_write_cache(true);
                                msc_scsi_set_rw_fat32(&scsi, hal_emmc_info()->total_blocks_512, true);
                                /* Hold USBPULLUP=0 >= 500 ms SE0 before re-enumerating as DUBSPECIAL */
                                msc_usbd_disconnect_dwell(500U);
                                if (s_msc_usbd_enabled) {
                                    uint32_t pm = __get_PRIMASK();
                                    __disable_irq();
                                    s_msc_configured = false;
                                    s_msc_ep3_in_busy = false;
                                    s_msc_ep3_in_pending = false;
                                    s_msc_ep3_out_pending = false;
                                    s_msc_rx_ready = false;
                                    s_msc_rx_need_rearm = false;
                                    s_pp_wr.active = false;
                                    s_pp_wr.paused = false;
                                    s_pp_wr.fallback = false;
                                    s_pp_rd.active = false;
                                    s_pp_rd.next_ready = false;
                                    s_msc_bot_need_reset_recovery = false;
                                    s_msc_ep3_in_halted = false;
                                    s_msc_ep3_out_halted = false;
                                    s_msc_clear_halt_mask = 0U;
                                    __set_PRIMASK(pm);
                                    msc_scsi_on_bus_reset(&scsi);
                                    NRF_USBD->USBPULLUP = 1UL;
                                }
                            } else {
                                fmt_err_until = bsp_millis() + 800U;
                                if (s_msc_usbd_enabled) {
                                    NRF_USBD->USBPULLUP = 1UL;
                                }
                            }
                        }
                    }
                } else {
                    fmt_holding = false;
                }
            }
        } else if (fmt_holding) {
            fmt_held_ms = (uint32_t)(now - fmt_press_ms);
        }

        /* Idle write-coalescing flush (ping-pong fast-flush at >= 2 ms, full cache commit at >= 250 ms) */
        if (use_pp && !s_pp_wr.active) {
            uint8_t fh = s_pp_wr.flush_head & 1U;
            if (s_pp_wr.state[fh] == MSC_PP_READY &&
                (uint32_t)(now - s_pp_wr.last_rx_ms) >= 2U) {
                uint32_t nb = s_pp_wr.bytes[fh];
                uint32_t nblk = nb / 512U;
                bool wok = true;
                if (nblk > 0U && s_pp_wr.buf[fh] != NULL && (nb % 512U) == 0U) {
                    s_pp_wr.state[fh] = MSC_PP_WRITING;
                    wok = hal_emmc_write_blocks(s_pp_wr.lba[fh], nblk, s_pp_wr.buf[fh]);
                }
                uint32_t pm_f = __get_PRIMASK();
                __disable_irq();
                msc_pp_wr_finish_slot(&s_pp_wr, fh, wok);
                __set_PRIMASK(pm_f);
            } else if ((s_pp_wr.state[0] != MSC_PP_FREE || s_pp_wr.state[1] != MSC_PP_FREE) &&
                       (uint32_t)(now - s_pp_wr.last_rx_ms) >= MSC_WRITE_IDLE_FLUSH_MS) {
                if (msc_pp_wr_flush_all(&s_pp_wr) && !scsi.virtual_ro) {
                    (void)hal_emmc_flush_cache();
                } else if (s_pp_wr.deferred_err) {
                    msc_set_sense(&scsi, 0x03U, 0x0CU, 0x00U);
                }
            }
        }
        msc_scsi_tick_idle(&scsi, now);

        /* Handle incoming EP3 OUT packet (CBW or DATA_OUT) */
        if (s_msc_rx_ready && s_msc_configured) {
            last_usb_ms = now;
            uint8_t local_pkt[64];
            uint16_t pkt_len = s_msc_rx_len;
            if (pkt_len > sizeof(local_pkt)) pkt_len = sizeof(local_pkt);
            if (pkt_len > 0U) {
                memcpy(local_pkt, s_msc_ep3_rx_dma, pkt_len);
            }
            uint32_t gen_snap = s_msc_reset_gen;

            bool pp_failed_cbw = false;
            if (scsi.phase == MSC_PHASE_CBW) {
                if (use_pp &&
                    (pkt_len != MSC_CBW_LEN || local_pkt[15] != 0x2AU || scsi.virtual_ro) &&
                    (s_pp_wr.state[0] != MSC_PP_FREE || s_pp_wr.state[1] != MSC_PP_FREE || s_pp_wr.deferred_err)) {
                    bool fok = msc_pp_wr_flush_all(&s_pp_wr);
                    if (!fok) {
                        s_pp_wr.deferred_err = false;
                        if (pkt_len == MSC_CBW_LEN &&
                            rd_le32(&local_pkt[0]) == MSC_CBW_SIGNATURE &&
                            (local_pkt[15] == 0x28U || local_pkt[15] == 0x35U ||
                             local_pkt[15] == 0x1BU || local_pkt[15] == 0x2FU ||
                             local_pkt[15] == 0x00U)) {
                            scsi.cbw_tag = rd_le32(&local_pkt[4]);
                            scsi.cbw_data_len = rd_le32(&local_pkt[8]);
                            scsi.cbw_flags = local_pkt[12];
                            scsi.active_opcode = local_pkt[15];
                            msc_set_sense(&scsi, 0x03U, 0x0CU, 0x00U);
                            msc_finish_no_data_cmd(&scsi, MSC_CSW_FAILED);
                            pp_failed_cbw = true;
                        }
                    }
                }
                if (!pp_failed_cbw) {
                    msc_scsi_handle_cbw(&scsi, local_pkt, pkt_len, now);
                    if (scsi.phase == MSC_PHASE_DATA_OUT) {
                        last_write_ms = now;
                    } else if (scsi.phase == MSC_PHASE_DATA_IN && scsi.active_opcode == 0x28U) {
                        last_read_ms = now;
                    }
                }
            } else if (scsi.phase == MSC_PHASE_DATA_OUT) {
                (void)msc_scsi_feed_data_out(&scsi, local_pkt, pkt_len, now);
                last_write_ms = now;
            }

            if (s_msc_reset_gen != gen_snap) {
                continue;
            }

            msc_sync_hw_stalls(&scsi);
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            bool rearm_zlp = s_msc_rx_need_rearm;
            s_msc_rx_need_rearm = false;
            s_msc_rx_ready = false;
            if (rearm_zlp) {
                NRF_USBD->SIZE_EPOUT[MSC_EP_BULK_IDX] = 0UL;
            }
            if (!(scsi.phase == MSC_PHASE_DATA_OUT && use_pp && !scsi.virtual_ro &&
                  scsi.cbw_data_len == scsi.xfer_dev_len && scsi.xfer_dev_len > 0U)) {
                msc_pump_dma();
            }
            __set_PRIMASK(pm);
        }

        /* Phase 2 Ping-Pong Overlapped WRITE(10): ISR fills 32 KB slot while main() writes the other */
        if (scsi.phase == MSC_PHASE_DATA_OUT && use_pp && !scsi.virtual_ro &&
            scsi.cbw_data_len == scsi.xfer_dev_len && scsi.xfer_dev_len > 0U &&
            s_msc_configured && !pwr_off_requested && !unplug_exit) {
            uint32_t gen_snap = s_msc_reset_gen;
            uint8_t fs = s_pp_wr.fill_slot & 1U;
            bool cont = (s_pp_wr.state[fs] == MSC_PP_FILLING &&
                         (s_pp_wr.lba[fs] + (s_pp_wr.bytes[fs] / 512U)) == scsi.xfer_lba &&
                         s_pp_wr.bytes[fs] < MSC_PP_SLOT_BYTES);
            if (!cont) {
                if (s_pp_wr.state[fs] == MSC_PP_FILLING) {
                    if (s_pp_wr.bytes[fs] > 0U) {
                        s_pp_wr.state[fs] = MSC_PP_READY;
                    } else {
                        s_pp_wr.state[fs] = MSC_PP_FREE;
                    }
                }
                /* Ensure at least one slot is FREE (keep any single READY slot queued to overlap!) */
                uint8_t ns = (uint8_t)(fs ^ 1U);
                if (s_pp_wr.state[ns] != MSC_PP_FREE) {
                    if (s_pp_wr.state[fs] == MSC_PP_FREE) {
                        ns = fs;
                    } else {
                        uint8_t h = s_pp_wr.flush_head & 1U;
                        uint32_t nb = s_pp_wr.bytes[h];
                        bool wok = true;
                        if (nb > 0U && (nb % 512U) == 0U) {
                            s_pp_wr.state[h] = MSC_PP_WRITING;
                            wok = hal_emmc_write_blocks(s_pp_wr.lba[h], nb / 512U, s_pp_wr.buf[h]);
                        }
                        msc_pp_wr_finish_slot(&s_pp_wr, h, wok);
                        ns = h;
                    }
                }
                if (s_pp_wr.state[(uint8_t)(ns ^ 1U)] == MSC_PP_FREE) {
                    s_pp_wr.flush_head = ns;
                } else {
                    s_pp_wr.flush_head = (uint8_t)(ns ^ 1U);
                }
                s_pp_wr.lba[ns] = scsi.xfer_lba;
                s_pp_wr.bytes[ns] = 0U;
                s_pp_wr.state[ns] = MSC_PP_FILLING;
                s_pp_wr.fill_slot = ns;
                s_pp_wr.cur_lba = scsi.xfer_lba;
            } else {
                s_pp_wr.cur_lba = s_pp_wr.lba[fs];
            }

            uint32_t pm_arm = __get_PRIMASK();
            __disable_irq();
            s_pp_wr.rem_bytes = scsi.xfer_dev_len;
            s_pp_wr.done_bytes = 0U;
            s_pp_wr.fallback = false;
            s_pp_wr.paused = false;
            s_pp_wr.active = true;
            s_msc_rx_ready = false;
            msc_pump_dma();
            __set_PRIMASK(pm_arm);

            uint32_t last_done = 0U;
            uint32_t t_prog = bsp_millis();
            bool aborted = false;

            while (s_pp_wr.active && s_msc_configured && !pwr_off_requested && !unplug_exit) {
                bsp_wdt_feed();
                if (s_msc_reset_gen != gen_snap || s_msc_ep3_out_halted) {
                    aborted = true;
                    break;
                }
                if (was_vbus_present &&
                    (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                    unplug_exit = true;
                    aborted = true;
                    break;
                }
                uint32_t now_w = bsp_millis();
                bool fn_down = !bsp_gpio_read(SP1_PIN_BTN_FN);
                if (!fn_down) {
                    fn_seen_released = true;
                    fn_holding = false;
                } else if (fn_seen_released) {
                    if (!fn_holding) {
                        fn_holding = true;
                        fn_press_ms = now_w;
                    } else {
                        uint32_t held_w = (uint32_t)(now_w - fn_press_ms);
                        if (held_w >= 350U) {
                            uint8_t leds_w[SP1_LED_COUNT];
                            memset(leds_w, 0, sizeof(leds_w));
                            msc_apply_power_chase(leds_w, held_w);
                            hal_leds_set_all(leds_w);
                        }
                        if (held_w >= 3000U) {
                            pwr_off_requested = true;
                            aborted = true;
                            break;
                        }
                    }
                }

                /* Drain ready 32 KB slot concurrently while ISR fills the other */
                uint8_t fh = s_pp_wr.flush_head & 1U;
                if (s_pp_wr.state[fh] == MSC_PP_READY) {
                    uint32_t nb = s_pp_wr.bytes[fh];
                    bool wok = true;
                    if (nb > 0U && (nb % 512U) == 0U) {
                        s_pp_wr.state[fh] = MSC_PP_WRITING;
                        wok = hal_emmc_write_blocks(s_pp_wr.lba[fh], nb / 512U, s_pp_wr.buf[fh]);
                    }
                    uint32_t pm_fin = __get_PRIMASK();
                    __disable_irq();
                    msc_pp_wr_finish_slot(&s_pp_wr, fh, wok);
                    if (!s_pp_wr.paused) {
                        msc_pump_dma();
                    }
                    __set_PRIMASK(pm_fin);
                    now_w = bsp_millis();
                    last_usb_ms = now_w;
                    last_write_ms = now_w;
                    t_prog = now_w;
                }

                uint32_t cur_done = s_pp_wr.done_bytes;
                if (cur_done != last_done) {
                    last_done = cur_done;
                    t_prog = now_w;
                } else if (!s_pp_wr.paused && (uint32_t)(now_w - t_prog) >= 2000U) {
                    aborted = true;
                    break;
                }

                if ((uint32_t)(now_w - last_led_ms) >= 16U) {
                    last_led_ms = now_w;
                    uint8_t leds_w[SP1_LED_COUNT];
                    memset(leds_w, 0, sizeof(leds_w));
                    uint8_t slot = (uint8_t)((now_w / 30U) & 3U);
                    leds_w[SP1_LED_TRACK_1 + slot] = 255U;
                    leds_w[SP1_LED_TRACK_1 + ((slot + 2U) & 3U)] = 60U;
                    leds_w[SP1_LED_PLAY_1] = 120U;
                    if (fn_holding && (uint32_t)(now_w - fn_press_ms) >= 350U) {
                        msc_apply_power_chase(leds_w, (uint32_t)(now_w - fn_press_ms));
                    }
                    hal_leds_set_all(leds_w);
                }
            }

            uint32_t pm_end = __get_PRIMASK();
            __disable_irq();
            bool was_fallback = s_pp_wr.fallback;
            uint32_t done_snap = s_pp_wr.done_bytes;
            s_pp_wr.active = false;
            s_pp_wr.fallback = false;
            if (!aborted && !was_fallback) {
                s_pp_wr.paused = false; /* Allow next CBW after CSW */
                msc_pump_dma();
            } else {
                s_pp_wr.paused = false;
            }
            __set_PRIMASK(pm_end);

            uint32_t done_ms = bsp_millis();
            s_pp_wr.last_rx_ms = done_ms;
            last_usb_ms = done_ms;
            last_write_ms = done_ms;

            if (s_msc_reset_gen != gen_snap || pwr_off_requested || unplug_exit) {
                if (s_msc_reset_gen == gen_snap && !pwr_off_requested && !unplug_exit) {
                    continue;
                }
            } else if (was_fallback) {
                (void)msc_pp_wr_flush_all(&s_pp_wr);
                s_pp_wr.deferred_err = false;
                msc_enter_reset_recovery(&scsi, scsi.cbw_tag, scsi.cbw_data_len - done_snap);
                msc_sync_hw_stalls(&scsi);
            } else if (aborted) {
                (void)msc_pp_wr_flush_all(&s_pp_wr);
                s_pp_wr.deferred_err = false;
                scsi.phase = MSC_PHASE_CBW;
            } else if (s_pp_wr.deferred_err) {
                s_pp_wr.deferred_err = false;
                msc_set_sense(&scsi, 0x03U, 0x0CU, 0x00U);
                msc_prepare_csw_data(&scsi, MSC_CSW_FAILED, 0U);
                scsi.phase = MSC_PHASE_CSW;
            } else {
                scsi.xfer_bytes_done = scsi.xfer_dev_len;
                msc_prepare_csw_data(&scsi, MSC_CSW_PASSED, 0U);
                scsi.phase = MSC_PHASE_CSW;
            }
        }

        /* Phase 2 Ping-Pong Overlapped READ(10): main() prefetches 32 KB while ISR streams the other */
        if (scsi.phase == MSC_PHASE_DATA_IN && scsi.in_from_staging && use_pp &&
            s_msc_configured && !pwr_off_requested && !unplug_exit) {
            uint32_t gen_snap = s_msc_reset_gen;
            uint8_t *rd_slot[2] = { staging_16k, staging_16k + MSC_PP_SLOT_BYTES };
            uint8_t cur_slot = 0U;
            bool rd_err = false;
            bool rd_abort = false;

            /* Wait for any prior EP3 IN packet (e.g. previous CSW) to leave the wire */
            uint32_t t_pre = bsp_millis();
            while ((s_msc_ep3_in_busy || s_msc_ep3_in_pending) &&
                   !pwr_off_requested && !unplug_exit) {
                bsp_wdt_feed();
                if (s_msc_reset_gen != gen_snap || !s_msc_configured || s_msc_ep3_in_halted) {
                    rd_abort = true;
                    break;
                }
                if (was_vbus_present &&
                    (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                    unplug_exit = true;
                    rd_abort = true;
                    break;
                }
                if ((uint32_t)(bsp_millis() - t_pre) >= 2000U) {
                    rd_abort = true;
                    break;
                }
            }

            if (!rd_abort && scsi.in_blocks_left > 0U) {
                uint32_t n0 = (scsi.in_blocks_left < MSC_PP_SLOT_BLKS)
                                  ? scsi.in_blocks_left
                                  : MSC_PP_SLOT_BLKS;
                bool ok0 = true;
                if (scsi.virtual_ro) {
                    for (uint32_t b = 0U; b < n0; b++) {
                        msc_synth_virtual_sector(scsi.in_next_lba + b, rd_slot[0] + (b * 512U));
                    }
                } else {
                    ok0 = hal_emmc_read_blocks(scsi.in_next_lba, n0, rd_slot[0]);
                }
                if (!ok0) {
                    rd_err = true;
                } else {
                    scsi.in_next_lba += n0;
                    scsi.in_blocks_left -= n0;
                    uint32_t sent_bytes = n0 * 512U;

                    uint32_t pm_k = __get_PRIMASK();
                    __disable_irq();
                    s_pp_rd.cur_ptr = rd_slot[0];
                    s_pp_rd.cur_len = n0 * 512U;
                    s_pp_rd.cur_off = 0U;
                    s_pp_rd.next_ready = false;
                    s_pp_rd.active = true;
                    uint16_t first = msc_pp_rd_isr_next(&s_pp_rd, s_msc_ep3_tx_dma);
                    if (first > 0U) {
                        s_msc_ep3_in_len = first;
                        s_msc_ep3_in_pending = true;
                        msc_pump_dma();
                    }
                    __set_PRIMASK(pm_k);

                    uint8_t next_slot = 1U;
                    while (scsi.in_blocks_left > 0U && !rd_err && !rd_abort &&
                           s_msc_configured && !pwr_off_requested && !unplug_exit) {
                        bsp_wdt_feed();
                        /* Wait until rd_slot[next_slot] is no longer queued or actively streamed by USB ISR
                         * BEFORE refilling it from eMMC (prevents clobbering slot 0 on >64 KB READ(10) bursts). */
                        uint32_t t_w = bsp_millis();
                        while ((s_pp_rd.next_ready ||
                                (s_pp_rd.active && s_pp_rd.cur_ptr == rd_slot[next_slot])) &&
                               !pwr_off_requested && !unplug_exit) {
                            bsp_wdt_feed();
                            if (s_msc_reset_gen != gen_snap || !s_msc_configured || s_msc_ep3_in_halted) {
                                rd_abort = true;
                                break;
                            }
                            if (was_vbus_present &&
                                (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                                unplug_exit = true;
                                rd_abort = true;
                                break;
                            }
                            if ((uint32_t)(bsp_millis() - t_w) >= 2000U) {
                                rd_abort = true;
                                break;
                            }
                        }
                        if (rd_abort) break;

                        uint32_t n = (scsi.in_blocks_left < MSC_PP_SLOT_BLKS)
                                         ? scsi.in_blocks_left
                                         : MSC_PP_SLOT_BLKS;
                        bool okn = true;
                        if (scsi.virtual_ro) {
                            for (uint32_t b = 0U; b < n; b++) {
                                msc_synth_virtual_sector(scsi.in_next_lba + b, rd_slot[next_slot] + (b * 512U));
                            }
                        } else {
                            okn = hal_emmc_read_blocks(scsi.in_next_lba, n, rd_slot[next_slot]);
                        }
                        if (!okn) {
                            rd_err = true;
                            break;
                        }

                        bool kicked = false;
                        uint32_t pm_p = __get_PRIMASK();
                        __disable_irq();
                        if (s_pp_rd.active) {
                            s_pp_rd.next_ptr = rd_slot[next_slot];
                            s_pp_rd.next_len = n * 512U;
                            s_pp_rd.next_ready = true;
                            kicked = true;
                        }
                        __set_PRIMASK(pm_p);

                        if (!kicked) {
                            uint32_t t_k = bsp_millis();
                            while ((s_msc_ep3_in_busy || s_msc_ep3_in_pending) &&
                                   !pwr_off_requested && !unplug_exit) {
                                bsp_wdt_feed();
                                if (s_msc_reset_gen != gen_snap || !s_msc_configured || s_msc_ep3_in_halted) {
                                    rd_abort = true;
                                    break;
                                }
                                if (was_vbus_present &&
                                    (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                                    unplug_exit = true;
                                    rd_abort = true;
                                    break;
                                }
                                if ((uint32_t)(bsp_millis() - t_k) >= 2000U) {
                                    rd_abort = true;
                                    break;
                                }
                            }
                            if (rd_abort) break;
                            pm_p = __get_PRIMASK();
                            __disable_irq();
                            s_pp_rd.cur_ptr = rd_slot[next_slot];
                            s_pp_rd.cur_len = n * 512U;
                            s_pp_rd.cur_off = 0U;
                            s_pp_rd.next_ready = false;
                            s_pp_rd.active = true;
                            uint16_t nk = msc_pp_rd_isr_next(&s_pp_rd, s_msc_ep3_tx_dma);
                            if (nk > 0U) {
                                s_msc_ep3_in_len = nk;
                                s_msc_ep3_in_pending = true;
                                msc_pump_dma();
                            }
                            __set_PRIMASK(pm_p);
                        }

                        scsi.in_next_lba += n;
                        scsi.in_blocks_left -= n;
                        sent_bytes += n * 512U;
                        cur_slot = next_slot;
                        next_slot ^= 1U;
                        {
                            uint32_t now_rd = bsp_millis();
                            last_usb_ms = now_rd;
                            if (!scsi.virtual_ro && scsi.active_opcode == 0x28U) {
                                last_read_ms = now_rd;
                                if ((uint32_t)(now_rd - last_led_ms) >= 32U &&
                                    !(fn_holding && fn_held_ms >= 350U)) {
                                    last_led_ms = now_rd;
                                    uint8_t leds_rd[SP1_LED_COUNT];
                                    memset(leds_rd, 0, sizeof(leds_rd));
                                    uint8_t slot = (uint8_t)(3U - ((now_rd / 45U) & 3U));
                                    leds_rd[SP1_LED_TRACK_1 + slot] = 200U;
                                    leds_rd[SP1_LED_TRACK_1 + ((slot + 1U) & 3U)] = 48U;
                                    leds_rd[SP1_LED_PLAY_1] = 160U;
                                    hal_leds_set_all(leds_rd);
                                }
                            }
                        }
                    }

                    /* Drain final queued packet(s) before CSW or error stall */
                    uint32_t t_d = bsp_millis();
                    while ((s_pp_rd.active || s_pp_rd.next_ready ||
                            s_msc_ep3_in_busy || s_msc_ep3_in_pending) &&
                           !pwr_off_requested && !unplug_exit) {
                        bsp_wdt_feed();
                        if (s_msc_reset_gen != gen_snap || !s_msc_configured || s_msc_ep3_in_halted) {
                            rd_abort = true;
                            break;
                        }
                        if (was_vbus_present &&
                            (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                            unplug_exit = true;
                            rd_abort = true;
                            break;
                        }
                        bool fn_down = !bsp_gpio_read(SP1_PIN_BTN_FN);
                        if (!fn_down) {
                            fn_seen_released = true;
                            fn_holding = false;
                        } else if (fn_seen_released) {
                            uint32_t now_r = bsp_millis();
                            if (!fn_holding) {
                                fn_holding = true;
                                fn_press_ms = now_r;
                            } else {
                                uint32_t held_r = (uint32_t)(now_r - fn_press_ms);
                                if (held_r >= 350U) {
                                    uint8_t leds_r[SP1_LED_COUNT];
                                    memset(leds_r, 0, sizeof(leds_r));
                                    msc_apply_power_chase(leds_r, held_r);
                                    hal_leds_set_all(leds_r);
                                }
                                if (held_r >= 3000U) {
                                    pwr_off_requested = true;
                                    rd_abort = true;
                                    break;
                                }
                            }
                        }
                        if ((uint32_t)(bsp_millis() - t_d) >= 2000U) {
                            rd_abort = true;
                            break;
                        }
                    }

                    uint32_t pm_c = __get_PRIMASK();
                    __disable_irq();
                    s_pp_rd.active = false;
                    s_pp_rd.next_ready = false;
                    __set_PRIMASK(pm_c);
                    (void)cur_slot;

                    if (rd_err && !rd_abort) {
                        uint32_t rem = (scsi.cbw_data_len > sent_bytes) ? (scsi.cbw_data_len - sent_bytes) : 0U;
                        msc_set_sense(&scsi, 0x03U, 0x11U, 0x00U);
                        msc_prepare_csw_data(&scsi, MSC_CSW_FAILED, rem);
                        scsi.ep_in_halted = true;
                        scsi.phase = MSC_PHASE_STALL_IN;
                        msc_sync_hw_stalls(&scsi);
                    } else if (!rd_abort) {
                        if (scsi.need_zlp) {
                            scsi.need_zlp = false;
                            (void)msc_tx_packet_blocking(NULL, 0U, gen_snap,
                                                         &fn_seen_released, &fn_holding, &fn_press_ms,
                                                         was_vbus_present, &pwr_off_requested, &unplug_exit);
                        }
                        scsi.xfer_bytes_done = scsi.xfer_dev_len;
                        scsi.phase = MSC_PHASE_CSW;
                    }
                    {
                        uint32_t now_rd = bsp_millis();
                        last_usb_ms = now_rd;
                        if (scsi.active_opcode == 0x28U) {
                            last_read_ms = now_rd;
                        }
                    }
                }
            }
            if (rd_err && scsi.phase == MSC_PHASE_DATA_IN) {
                msc_set_sense(&scsi, 0x03U, 0x11U, 0x00U);
                msc_prepare_csw_data(&scsi, MSC_CSW_FAILED, scsi.cbw_data_len);
                scsi.ep_in_halted = true;
                scsi.phase = MSC_PHASE_STALL_IN;
                msc_sync_hw_stalls(&scsi);
            } else if (rd_abort && scsi.phase == MSC_PHASE_DATA_IN) {
                uint32_t pm_a = __get_PRIMASK();
                __disable_irq();
                s_pp_rd.active = false;
                s_pp_rd.next_ready = false;
                __set_PRIMASK(pm_a);
            }
        }

        /* Stream EP3 IN packets (DATA_IN — small responses & 16 KB fallback) */
        while (scsi.phase == MSC_PHASE_DATA_IN && s_msc_configured && !pwr_off_requested && !unplug_exit) {
            uint32_t gen_snap = s_msc_reset_gen;
            uint8_t tx_pkt[64];
            bool send_zlp = false;
            size_t n = msc_scsi_next_data_in(&scsi, tx_pkt, &send_zlp);
            if (s_msc_reset_gen != gen_snap) {
                break;
            }
            if (scsi.phase == MSC_PHASE_STALL_IN) {
                msc_sync_hw_stalls(&scsi);
                break;
            }
            if (n > 0U || send_zlp) {
                if (scsi.active_opcode == 0x28U) {
                    last_read_ms = bsp_millis();
                }
                if (!msc_tx_packet_blocking(tx_pkt, n, gen_snap,
                                            &fn_seen_released, &fn_holding, &fn_press_ms,
                                            was_vbus_present, &pwr_off_requested, &unplug_exit)) {
                    break;
                }
            } else {
                break;
            }
        }

        /* Emit 13-byte CSW */
        if (scsi.phase == MSC_PHASE_CSW && s_msc_configured && !pwr_off_requested && !unplug_exit) {
            last_usb_ms = bsp_millis();
            uint32_t gen_snap = s_msc_reset_gen;
            uint8_t csw[MSC_CSW_LEN];
            if (msc_scsi_build_csw(&scsi, csw)) {
                (void)msc_tx_packet_blocking(csw, MSC_CSW_LEN, gen_snap,
                                             &fn_seen_released, &fn_holding, &fn_press_ms,
                                             was_vbus_present, &pwr_off_requested, &unplug_exit);
            }
            /* OS Eject (START STOP UNIT LoEj=1, Start=0): wait host EPDATA ACK + 20 ms, then SE0 >= 100 ms */
            if (scsi.eject_requested && !pwr_off_requested && !unplug_exit && s_msc_configured) {
                uint32_t t_drain = bsp_millis();
                while ((s_msc_ep3_in_busy || s_msc_ep3_in_pending) &&
                       (uint32_t)(bsp_millis() - t_drain) < 500U) {
                    bsp_wdt_feed();
                    if (was_vbus_present &&
                        (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
                        unplug_exit = true;
                        break;
                    }
                    bool fn_down = !bsp_gpio_read(SP1_PIN_BTN_FN);
                    if (!fn_down) {
                        fn_seen_released = true;
                        fn_holding = false;
                    } else if (fn_seen_released) {
                        uint32_t now_e = bsp_millis();
                        if (!fn_holding) {
                            fn_holding = true;
                            fn_press_ms = now_e;
                        } else {
                            uint32_t held_e = (uint32_t)(now_e - fn_press_ms);
                            if (held_e >= 350U) {
                                uint8_t leds_e[SP1_LED_COUNT];
                                memset(leds_e, 0, sizeof(leds_e));
                                msc_apply_power_chase(leds_e, held_e);
                                hal_leds_set_all(leds_e);
                            }
                            if (held_e >= 3000U) {
                                pwr_off_requested = true;
                                break;
                            }
                        }
                    }
                    bsp_delay_ms(1U);
                }
                if (!pwr_off_requested && !unplug_exit) {
                    bsp_delay_ms(20U);
                    msc_usbd_disconnect_dwell(100U);
                }
                break;
            }
        }

        /* Update LED status every >= 16 ms */
        if ((uint32_t)(now - last_led_ms) >= 16U) {
            last_led_ms = now;
            uint8_t leds[SP1_LED_COUNT];
            memset(leds, 0, sizeof(leds));

            if (fmt_err_until != 0U && (int32_t)(fmt_err_until - now) > 0) {
                bool flash = ((now / 80U) & 1U) != 0U;
                leds[SP1_LED_TRACK_1] = flash ? 255U : 0U;
                leds[SP1_LED_TRACK_2] = flash ? 255U : 0U;
            } else if (scsi.virtual_ro && fmt_holding) {
                uint8_t pct = (fmt_held_ms >= 2000U) ? 100U : (uint8_t)((fmt_held_ms * 100UL) / 2000UL);
                for (uint8_t i = 0U; i < 4U; i++) {
                    uint8_t lo = (uint8_t)(i * 25U);
                    if (pct >= (uint8_t)(lo + 25U)) leds[SP1_LED_TRACK_1 + i] = 240U;
                    else if (pct > lo) leds[SP1_LED_TRACK_1 + i] = (uint8_t)(((uint32_t)(pct - lo) * 240U) / 25U);
                }
                leds[SP1_LED_PLAY_1] = 80U;
            } else if (scsi.virtual_ro) {
                /* Slow alternating T1 + T2 pulse indicating Virtual RO setup drive */
                uint32_t ph = now % 1200U;
                uint8_t a = (uint8_t)((ph < 600U) ? ((ph * 200U) / 600U) : (((1200U - ph) * 200U) / 600U));
                leds[SP1_LED_TRACK_1] = a;
                leds[SP1_LED_TRACK_2] = (uint8_t)(200U - a);
                leds[SP1_LED_PLAY_1] = s_msc_configured ? 64U : 16U;
            } else if (scsi.phase == MSC_PHASE_DATA_OUT || scsi.wr_dirty ||
                       (use_pp && (s_pp_wr.state[0] != MSC_PP_FREE || s_pp_wr.state[1] != MSC_PP_FREE)) ||
                       (last_write_ms != 0U && (uint32_t)(now - last_write_ms) < 350U)) {
                /* Active write flicker (~30 ms) across Track LEDs 1-4 */
                uint8_t slot = (uint8_t)((now / 30U) & 3U);
                leds[SP1_LED_TRACK_1 + slot] = 255U;
                leds[SP1_LED_TRACK_1 + ((slot + 2U) & 3U)] = 60U;
                leds[SP1_LED_PLAY_1] = 120U;
            } else if ((scsi.phase == MSC_PHASE_DATA_IN && scsi.active_opcode == 0x28U) ||
                       (last_read_ms != 0U && (uint32_t)(now - last_read_ms) < 280U)) {
                /* Distinct read scan (~45 ms reverse chase T4->T1) during FAT32/library reads */
                uint8_t slot = (uint8_t)(3U - ((now / 45U) & 3U));
                leds[SP1_LED_TRACK_1 + slot] = 200U;
                leds[SP1_LED_TRACK_1 + ((slot + 1U) & 3U)] = 48U;
                leds[SP1_LED_PLAY_1] = 160U;
            } else {
                /* Calm solid Side 1 + Track 1 once >= 1.5 s idle (safe to unplug) */
                bool calm = (last_write_ms == 0U) || ((uint32_t)(now - last_write_ms) >= 1500U);
                leds[SP1_LED_PLAY_1] = s_msc_configured ? (calm ? 200U : 120U) : 32U;
                leds[SP1_LED_TRACK_1] = s_msc_configured ? (calm ? 200U : 80U) : 0U;
            }

            if (fn_holding && fn_held_ms >= 350U) {
                msc_apply_power_chase(leds, fn_held_ms);
            }
            hal_leds_set_all(leds);
        }

        /* Zero-latency active window (< 50 ms after USB traffic); 1 ms DWT yield when idle.
         * Never call __WFI() while SysTick drives bsp_millis() + 8 s WDT (CONFIG=1):
         * on nRF52840 silicon, __WFI() gates HCLK64M and stops SysTick, causing WDT resets. */
        if (!s_msc_rx_ready && scsi.phase == MSC_PHASE_CBW) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            msc_pump_dma();
            bool idle_sleep = !s_msc_rx_ready && ((uint32_t)(now - last_usb_ms) >= 50U);
            __set_PRIMASK(pm);
            if (idle_sleep) {
                bsp_delay_ms(1U);
            }
        }
    }

    if (use_pp) {
        (void)msc_pp_wr_flush_all(&s_pp_wr);
    }
    (void)msc_scsi_flush_write_cache(&scsi);
    (void)hal_emmc_flush_cache();
    if (msc_wr_cache_on) {
        (void)hal_emmc_set_write_cache(false);
        msc_wr_cache_on = false;
    }
    if (s_msc_usbd_enabled) {
        msc_usbd_disconnect_dwell(100U);
    }
    NRF_USBD->INTENCLR = 0xFFFFFFFFUL;
    NRF_USBD->ENABLE = 0UL;
    NVIC_DisableIRQ(USBD_IRQn);
    *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    s_msc_usbd_enabled = false;
    s_msc_active = false;
    hal_emmc_set_strict_read_crc(false);
    hal_emmc_deinit();
    hal_leds_off();
    bsp_delay_ms(20U);
    if (pwr_off_requested || (fn_seen_released && !bsp_gpio_read(SP1_PIN_BTN_FN))) {
        bsp_system_off();
    }
    NVIC_SystemReset();
}

#else /* DUBSPECIAL_HOST_TEST */

void hal_usbd_msc_run(uint8_t *staging_16k, size_t staging_cap) {
    (void)staging_16k;
    (void)staging_cap;
    s_msc_active = false;
}

#endif /* DUBSPECIAL_HOST_TEST */
