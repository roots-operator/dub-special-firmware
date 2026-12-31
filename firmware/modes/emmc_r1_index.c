/*
 * (   (  ( dub+special )  )   ) — R1 16 KiB A/B Superblock & Compact 128-Song Index
 *
 * SPDX-License-Identifier: MIT
 */

#include "emmc_r1_index.h"
#include "../hal/hal_emmc.h"
#include <string.h>

/* IEEE 802.3 CRC-32 lookup table (1,024 B in Flash .rodata, 0 B SRAM) */
static const uint32_t k_crc32_tab[256] = {
    0x00000000UL,0x77073096UL,0xEE0E612CUL,0x990951BAUL,0x076DC419UL,0x706AF48FUL,0xE963A535UL,0x9E6495A3UL,
    0x0EDB8832UL,0x79DCB8A4UL,0xE0D5E91EUL,0x97D2D988UL,0x09B64C2BUL,0x7EB17CBDUL,0xE7B82D07UL,0x90BF1D91UL,
    0x1DB71064UL,0x6AB020F2UL,0xF3B97148UL,0x84BE41DEUL,0x1ADAD47DUL,0x6DDDE4EBUL,0xF4D4B551UL,0x83D385C7UL,
    0x136C9856UL,0x646BA8C0UL,0xFD62F97AUL,0x8A65C9ECUL,0x14015C4FUL,0x63066CD9UL,0xFA0F3D63UL,0x8D080DF5UL,
    0x3B6E20C8UL,0x4C69105EUL,0xD56041E4UL,0xA2677172UL,0x3C03E4D1UL,0x4B04D447UL,0xD20D85FDUL,0xA50AB56BUL,
    0x35B5A8FAUL,0x42B2986CUL,0xDBBBC9D6UL,0xACBCF940UL,0x32D86CE3UL,0x45DF5C75UL,0xDCD60DCFUL,0xABD13D59UL,
    0x26D930ACUL,0x51DE003AUL,0xC8D75180UL,0xBFD06116UL,0x21B4F4B5UL,0x56B3C423UL,0xCFBA9599UL,0xB8BDA50FUL,
    0x2802B89EUL,0x5F058808UL,0xC60CD9B2UL,0xB10BE924UL,0x2F6F7C87UL,0x58684C11UL,0xC1611DABUL,0xB6662D3DUL,
    0x76DC4190UL,0x01DB7106UL,0x98D220BCUL,0xEFD5102AUL,0x71B18589UL,0x06B6B51FUL,0x9FBFE4A5UL,0xE8B8D433UL,
    0x7807C9A2UL,0x0F00F934UL,0x9609A88EUL,0xE10E9818UL,0x7F6A0DBBUL,0x086D3D2DUL,0x91646C97UL,0xE6635C01UL,
    0x6B6B51F4UL,0x1C6C6162UL,0x856530D8UL,0xF262004EUL,0x6C0695EDUL,0x1B01A57BUL,0x8208F4C1UL,0xF50FC457UL,
    0x65B0D9C6UL,0x12B7E950UL,0x8BBEB8EAUL,0xFCB9887CUL,0x62DD1DDFUL,0x15DA2D49UL,0x8CD37CF3UL,0xFBD44C65UL,
    0x4DB26158UL,0x3AB551CEUL,0xA3BC0074UL,0xD4BB30E2UL,0x4ADFA541UL,0x3DD895D7UL,0xA4D1C46DUL,0xD3D6F4FBUL,
    0x4369E96AUL,0x346ED9FCUL,0xAD678846UL,0xDA60B8D0UL,0x44042D73UL,0x33031DE5UL,0xAA0A4C5FUL,0xDD0D7CC9UL,
    0x5005713CUL,0x270241AAUL,0xBE0B1010UL,0xC90C2086UL,0x5768B525UL,0x206F85B3UL,0xB966D409UL,0xCE61E49FUL,
    0x5EDEF90EUL,0x29D9C998UL,0xB0D09822UL,0xC7D7A8B4UL,0x59B33D17UL,0x2EB40D81UL,0xB7BD5C3BUL,0xC0BA6CADUL,
    0xEDB88320UL,0x9ABFB3B6UL,0x03B6E20CUL,0x74B1D29AUL,0xEAD54739UL,0x9DD277AFUL,0x04DB2615UL,0x73DC1683UL,
    0xE3630B12UL,0x94643B84UL,0x0D6D6A3EUL,0x7A6A5AA8UL,0xE40ECF0BUL,0x9309FF9DUL,0x0A00AE27UL,0x7D079EB1UL,
    0xF00F9344UL,0x8708A3D2UL,0x1E01F268UL,0x6906C2FEUL,0xF762575DUL,0x806567CBUL,0x196C3671UL,0x6E6B06E7UL,
    0xFED41B76UL,0x89D32BE0UL,0x10DA7A5AUL,0x67DD4ACCUL,0xF9B9DF6FUL,0x8EBEEFF9UL,0x17B7BE43UL,0x60B08ED5UL,
    0xD6D6A3E8UL,0xA1D1937EUL,0x38D8C2C4UL,0x4FDFF252UL,0xD1BB67F1UL,0xA6BC5767UL,0x3FB506DDUL,0x48B2364BUL,
    0xD80D2BDAUL,0xAF0A1B4CUL,0x36034AF6UL,0x41047A60UL,0xDF60EFC3UL,0xA867DF55UL,0x316E8EEFUL,0x4669BE79UL,
    0xCB61B38CUL,0xBC66831AUL,0x256FD2A0UL,0x5268E236UL,0xCC0C7795UL,0xBB0B4703UL,0x220216B9UL,0x5505262FUL,
    0xC5BA3BBEUL,0xB2BD0B28UL,0x2BB45A92UL,0x5CB36A04UL,0xC2D7FFA7UL,0xB5D0CF31UL,0x2CD99E8BUL,0x5BDEAE1DUL,
    0x9B64C2B0UL,0xEC63F226UL,0x756AA39CUL,0x026D930AUL,0x9C0906A9UL,0xEB0E363FUL,0x72076785UL,0x05005713UL,
    0x95BF4A82UL,0xE2B87A14UL,0x7BB12BAEUL,0x0CB61B38UL,0x92D28E9BUL,0xE5D5BE0DUL,0x7CDCEFB7UL,0x0BDBDF21UL,
    0x86D3D2D4UL,0xF1D4E242UL,0x68DDB3F8UL,0x1FDA836EUL,0x81BE16CDUL,0xF6B9265BUL,0x6FB077E1UL,0x18B74777UL,
    0x88085AE6UL,0xFF0F6A70UL,0x66063BCAUL,0x11010B5CUL,0x8F659EFFUL,0xF862AE69UL,0x616BFFD3UL,0x166CCF45UL,
    0xA00AE278UL,0xD70DD2EEUL,0x4E048354UL,0x3903B3C2UL,0xA7672661UL,0xD06016F7UL,0x4969474DUL,0x3E6E77DBUL,
    0xAED16A4AUL,0xD9D65ADCUL,0x40DF0B66UL,0x37D83BF0UL,0xA9BCAE53UL,0xDEBB9EC5UL,0x47B2CF7FUL,0x30B5FFE9UL,
    0xBDBDF21CUL,0xCABAC28AUL,0x53B39330UL,0x24B4A3A6UL,0xBAD03605UL,0xCDD70693UL,0x54DE5729UL,0x23D967BFUL,
    0xB3667A2EUL,0xC4614AB8UL,0x5D681B02UL,0x2A6F2B94UL,0xB40BBE37UL,0xC30C8EA1UL,0x5A05DF1BUL,0x2D02EF8DUL
};

static uint32_t crc32_update(uint32_t crc, const uint8_t *buf, size_t len) {
    for (size_t i = 0U; i < len; i++) {
        crc = k_crc32_tab[(crc ^ buf[i]) & 0xFFU] ^ (crc >> 8);
    }
    return crc;
}

uint32_t r1_crc32_ieee(const void *data, size_t len) {
    return crc32_update(0xFFFFFFFFUL, (const uint8_t *)data, len) ^ 0xFFFFFFFFUL;
}

uint32_t r1_superblock_compute_crc(const uint8_t sb16k[R1_SUPERBLOCK_BYTES]) {
    uint32_t crc = 0xFFFFFFFFUL;
    /* Offset of crc32_ieee inside sp1_r1_superblock_hdr_t is 32..35 */
    static const uint8_t z4[4] = { 0U, 0U, 0U, 0U };
    crc = crc32_update(crc, sb16k, 32U);
    crc = crc32_update(crc, z4, 4U);
    crc = crc32_update(crc, sb16k + 36U, R1_SUPERBLOCK_BYTES - 36U);
    return crc ^ 0xFFFFFFFFUL;
}

static bool stream_verify_sb_lba(uint32_t base_lba, uint8_t scratch512[512], uint32_t *out_seq, uint16_t *out_num) {
    if (!hal_emmc_read_blocks(base_lba, 1U, scratch512)) {
        return false;
    }
    sp1_r1_superblock_hdr_t hdr;
    memcpy(&hdr, scratch512, sizeof(hdr));
    if (memcmp(hdr.magic, R1_SUPERBLOCK_MAGIC_STR, R1_SUPERBLOCK_MAGIC_LEN) != 0) {
        return false;
    }
    if (hdr.version != R1_SUPERBLOCK_VERSION || hdr.num_songs > EMMC_UNIFIED_MAX_SONGS) {
        return false;
    }
    static const uint8_t z4[4] = { 0U, 0U, 0U, 0U };
    uint32_t crc = 0xFFFFFFFFUL;
    crc = crc32_update(crc, scratch512, 32U);
    crc = crc32_update(crc, z4, 4U);
    crc = crc32_update(crc, scratch512 + 36U, 512U - 36U);
    for (uint32_t b = 1U; b < R1_SUPERBLOCK_BLOCKS_512; b++) {
        if (!hal_emmc_read_blocks(base_lba + b, 1U, scratch512)) {
            return false;
        }
        crc = crc32_update(crc, scratch512, 512U);
    }
    if ((crc ^ 0xFFFFFFFFUL) != hdr.crc32_ieee) {
        return false;
    }
    if (out_seq) *out_seq = hdr.seq_gen;
    if (out_num) *out_num = hdr.num_songs;
    return true;
}

bool r1_superblock_validate(const uint8_t sb16k[R1_SUPERBLOCK_BYTES], uint32_t *out_seq) {
    if (!sb16k) return false;
    sp1_r1_superblock_hdr_t hdr;
    memcpy(&hdr, sb16k, sizeof(hdr));
    if (memcmp(hdr.magic, R1_SUPERBLOCK_MAGIC_STR, R1_SUPERBLOCK_MAGIC_LEN) != 0) {
        return false;
    }
    if (hdr.version != R1_SUPERBLOCK_VERSION || hdr.num_songs > EMMC_UNIFIED_MAX_SONGS) {
        return false;
    }
    if (r1_superblock_compute_crc(sb16k) != hdr.crc32_ieee) {
        return false;
    }
    if (out_seq) *out_seq = hdr.seq_gen;
    return true;
}

static bool read_disk_entry_from_sb(uint32_t sb_lba, uint8_t idx, uint8_t scratch512[512], sp1_r1_disk_entry_t *out) {
    uint32_t byte_off = 512U + (uint32_t)idx * (uint32_t)sizeof(sp1_r1_disk_entry_t);
    uint32_t blk_rel = byte_off / 512U;
    uint32_t in_blk = byte_off % 512U;
    if (!hal_emmc_read_blocks(sb_lba + blk_rel, 1U, scratch512)) {
        return false;
    }
    uint8_t *dst = (uint8_t *)out;
    size_t first = 512U - in_blk;
    if (first >= sizeof(*out)) {
        memcpy(dst, scratch512 + in_blk, sizeof(*out));
    } else {
        memcpy(dst, scratch512 + in_blk, first);
        if (!hal_emmc_read_blocks(sb_lba + blk_rel + 1U, 1U, scratch512)) {
            return false;
        }
        memcpy(dst + first, scratch512, sizeof(*out) - first);
    }
    return true;
}

bool emmc_r1_index_mount_append(emmc_unified_album_t *album, uint8_t scratch512[512]) {
    if (!album || !scratch512 || !hal_emmc_is_ready()) {
        return false;
    }
    uint32_t seq_p = 0U, seq_b = 0U;
    uint16_t num_p = 0U, num_b = 0U;
    bool ok_p = stream_verify_sb_lba(R1_SUPERBLOCK_PRIMARY_LBA, scratch512, &seq_p, &num_p);
    bool ok_b = stream_verify_sb_lba(R1_SUPERBLOCK_BACKUP_LBA, scratch512, &seq_b, &num_b);

    uint32_t chosen_lba = 0U;
    uint32_t chosen_seq = 0U;
    uint16_t chosen_num = 0U;
    if (ok_p && (!ok_b || (int32_t)(seq_p - seq_b) >= 0)) {
        chosen_lba = R1_SUPERBLOCK_PRIMARY_LBA;
        chosen_seq = seq_p;
        chosen_num = num_p;
    } else if (ok_b) {
        chosen_lba = R1_SUPERBLOCK_BACKUP_LBA;
        chosen_seq = seq_b;
        chosen_num = num_b;
    } else {
        return false;
    }

    album->album_flags |= EMMC_ALBUM_FLAG_R1;
    album->r1_active_sb_lba = chosen_lba;
    album->r1_seq_gen = chosen_seq;

    uint8_t added = 0U;
    for (uint16_t i = 0U; i < chosen_num && album->num_songs < EMMC_UNIFIED_MAX_SONGS; i++) {
        sp1_r1_disk_entry_t ent;
        if (!read_disk_entry_from_sb(chosen_lba, (uint8_t)i, scratch512, &ent)) {
            break;
        }
        if (ent.total_frames == 0U || ent.sample_rate < 8000U || ent.sample_rate > 96000U) {
            continue;
        }
        emmc_unified_song_t *dst = &album->songs[album->num_songs];
        memset(dst, 0, sizeof(*dst));
        for (uint32_t s = 0U; s < 4U; s++) {
            dst->stream_lba512[s] = ent.stream_lba512[s];
            dst->stream_bytes[s] = ent.stream_bytes[s];
        }
        dst->total_frames = ent.total_frames;
        dst->sample_rate = ent.sample_rate;
        dst->block_param = ent.block_param;
        dst->bpm_x100 = ent.bpm_x100;
        dst->codec = ent.codec;
        dst->stream_count = (ent.stream_count == 4U) ? 4U : 1U;
        dst->channels_per_str = (ent.channels_per_str == 0U) ? 2U : ent.channels_per_str;
        dst->bits_per_sample = ent.bits_per_sample;
        dst->flags = (uint8_t)(ent.flags & 0xFFU);
        dst->origin = R1_SONG_ORIGIN_R1;
        dst->origin_idx = (uint8_t)i;
        if (emmc_unified_song_is_4stem(dst)) {
            album->album_flags |= EMMC_ALBUM_FLAG_STEMS;
        }
        album->num_songs++;
        added++;
    }
    album->r1_count = added;
    if (album->num_songs > 0U) {
        album->album_flags |= EMMC_ALBUM_FLAG_VALID;
    }
    return true;
}

bool emmc_r1_index_read_song_meta(const emmc_unified_album_t *album,
                                  uint8_t r1_slot_idx,
                                  uint8_t scratch512[512],
                                  emmc_active_track_meta_t *out_meta) {
    if (!album || !emmc_album_has_r1(album) || !scratch512 || !out_meta) {
        return false;
    }
    sp1_r1_disk_entry_t ent;
    if (!read_disk_entry_from_sb(album->r1_active_sb_lba, r1_slot_idx, scratch512, &ent)) {
        return false;
    }
    memset(out_meta, 0, sizeof(*out_meta));
    out_meta->valid = true;
    out_meta->codec = ent.codec;
    out_meta->stream_count = (ent.stream_count == 4U) ? 4U : 1U;
    out_meta->channels_per_str = ent.channels_per_str;
    out_meta->bits_per_sample = ent.bits_per_sample;
    out_meta->flags = (uint8_t)(ent.flags & 0xFFU);
    out_meta->bpm_x100 = ent.bpm_x100;
    out_meta->sample_rate = ent.sample_rate;
    out_meta->total_frames = ent.total_frames;
    out_meta->duration_ms = (ent.sample_rate > 0U)
                                ? (uint32_t)(((uint64_t)ent.total_frames * 1000ULL) / ent.sample_rate)
                                : 0U;
    memcpy(out_meta->artist, ent.artist, sizeof(out_meta->artist));
    out_meta->artist[sizeof(out_meta->artist) - 1U] = '\0';
    memcpy(out_meta->title, ent.title, sizeof(out_meta->title));
    out_meta->title[sizeof(out_meta->title) - 1U] = '\0';
    return true;
}

bool emmc_r1_index_write_atomic(const uint8_t sb16k[R1_SUPERBLOCK_BYTES],
                                bool preserve_stock_check,
                                uint32_t stock_album_len_sectors) {
    if (!sb16k || !r1_superblock_validate(sb16k, NULL)) {
        return false;
    }
    if (preserve_stock_check && stock_album_len_sectors > R1_SUPERBLOCK_PRIMARY_8K) {
        return false;
    }
    /* Atomic A/B commit with explicit flush barriers:
     * flush pending audio writes -> write Backup -> flush -> write Primary -> flush. */
    (void)hal_emmc_flush_cache();
    if (!hal_emmc_write_blocks(R1_SUPERBLOCK_BACKUP_LBA, R1_SUPERBLOCK_BLOCKS_512, sb16k)) {
        return false;
    }
    if (!hal_emmc_flush_cache()) {
        return false;
    }
    if (!hal_emmc_write_blocks(R1_SUPERBLOCK_PRIMARY_LBA, R1_SUPERBLOCK_BLOCKS_512, sb16k)) {
        return false;
    }
    return hal_emmc_flush_cache();
}
