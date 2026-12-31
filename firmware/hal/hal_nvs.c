/*
 * dub+special SP-1 Flash NVS Storage HAL
 * Power-fail-safe, CRC-32 verified, wear-leveled circular page log.
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_nvs.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

#define NVS_MAGIC        0x3153564EUL /* "NVS1" */
#define NVS_ERASED_WORD  0xFFFFFFFFUL
#define NVS_MAX_KEYS     32U
#define NVS_DATA_PAGES   (HAL_NVS_NUM_PAGES - 1U)
#define NVS_DATA_SIZE    (NVS_DATA_PAGES * HAL_NVS_PAGE_SIZE)

typedef struct __attribute__((packed, aligned(4))) {
    uint32_t magic;   /* Written LAST to commit record atomically */
    uint16_t key;
    uint16_t len;
    uint32_t seq;
    uint32_t crc32;
} nvs_hdr_t;

#ifdef DUBSPECIAL_HOST_TEST
static uint8_t s_host_flash[HAL_NVS_TOTAL_SIZE];
static bool s_host_flash_inited = false;
static uint32_t s_host_erase_cnt = 0;
#define NVS_BASE_ADDR ((uintptr_t)s_host_flash)
#else
extern uint32_t __storage_start;
extern uint32_t __storage_end;
#define NVS_BASE_ADDR (0x000F7000UL)
#endif

static uint32_t s_next_seq = 1U;
static uint32_t s_write_offset = 0U; /* Byte offset inside [0 .. HAL_NVS_TOTAL_SIZE) */
static bool s_nvs_ready = false;

typedef struct {
    uint16_t key;
    uint16_t len;
    uint32_t seq;
    uint32_t payload_off;
    bool     valid;
} nvs_index_entry_t;

/* Kept in .bss (not stack) so MSP stays safely within the 8 KB stack budget.
 * Reserve the last page (page 7) exclusively as the atomic compaction scratch page
 * so compaction only needs a single 256 B record buffer instead of 8 KB. */
static nvs_index_entry_t s_scan_live[NVS_MAX_KEYS];
static uint8_t s_compact_buf[HAL_NVS_MAX_VALUE];

static uint32_t crc32_ieee(const void *buf, size_t len, uint32_t init) {
    const uint8_t *p = (const uint8_t *)buf;
    uint32_t crc = ~init;
    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)-(int32_t)(crc & 1U);
            crc = (crc >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return ~crc;
}

static uint32_t compute_record_crc(uint16_t key, uint16_t len, uint32_t seq, const void *payload) {
    uint8_t meta[8];
    meta[0] = (uint8_t)(key & 0xFFU);
    meta[1] = (uint8_t)(key >> 8);
    meta[2] = (uint8_t)(len & 0xFFU);
    meta[3] = (uint8_t)(len >> 8);
    meta[4] = (uint8_t)(seq & 0xFFU);
    meta[5] = (uint8_t)((seq >> 8) & 0xFFU);
    meta[6] = (uint8_t)((seq >> 16) & 0xFFU);
    meta[7] = (uint8_t)((seq >> 24) & 0xFFU);
    uint32_t c = crc32_ieee(meta, sizeof(meta), 0U);
    if (len > 0U && payload != NULL) {
        c = crc32_ieee(payload, len, c);
    }
    return c;
}

static inline size_t align4(size_t n) {
    return (n + 3U) & ~3U;
}

static void flash_read_bytes(uint32_t off, void *dst, size_t len) {
    const volatile uint8_t *src = (const volatile uint8_t *)(NVS_BASE_ADDR + off);
    uint8_t *d = (uint8_t *)dst;
    for (size_t i = 0; i < len; i++) {
        d[i] = src[i];
    }
}

static uint32_t flash_read_u32(uint32_t off) {
    uint32_t v = 0;
    flash_read_bytes(off, &v, sizeof(v));
    return v;
}

static void flash_erase_page(uint32_t page_idx) {
    if (page_idx >= HAL_NVS_NUM_PAGES) {
        return;
    }
    uintptr_t addr = NVS_BASE_ADDR + (uintptr_t)page_idx * HAL_NVS_PAGE_SIZE;
#ifdef DUBSPECIAL_HOST_TEST
    memset((void *)addr, 0xFF, HAL_NVS_PAGE_SIZE);
    s_host_erase_cnt++;
#else
    bsp_wdt_feed();
    uint32_t primask = 0UL;
    __asm volatile ("mrs %0, primask" : "=r" (primask) :: "memory");
    __disable_irq();

    while (NRF_NVMC->READY == 0UL) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_EEN;
    while (NRF_NVMC->READY == 0UL) {}
    NRF_NVMC->ERASEPAGE = (uint32_t)addr;
    while (NRF_NVMC->READY == 0UL) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_REN;
    while (NRF_NVMC->READY == 0UL) {}

    if (primask == 0UL) {
        __enable_irq();
    }
    bsp_wdt_feed();
#endif
}

static void flash_write_word(uint32_t off, uint32_t word) {
    uintptr_t addr = NVS_BASE_ADDR + (uintptr_t)off;
#ifdef DUBSPECIAL_HOST_TEST
    uint32_t existing = 0;
    memcpy(&existing, (const void *)addr, 4U);
    existing &= word; /* Emulate NOR flash 1->0 bit programming */
    memcpy((void *)addr, &existing, 4U);
#else
    uint32_t primask = 0UL;
    __asm volatile ("mrs %0, primask" : "=r" (primask) :: "memory");
    __disable_irq();

    while (NRF_NVMC->READY == 0UL) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_WEN;
    while (NRF_NVMC->READY == 0UL) {}
    *(volatile uint32_t *)addr = word;
    while (NRF_NVMC->READY == 0UL) {}
    NRF_NVMC->CONFIG = NVMC_CONFIG_REN;
    while (NRF_NVMC->READY == 0UL) {}

    if (primask == 0UL) {
        __enable_irq();
    }
#endif
}

static bool page_is_erased(uint32_t page_idx) {
    uint32_t base = page_idx * HAL_NVS_PAGE_SIZE;
    for (uint32_t off = 0; off < HAL_NVS_PAGE_SIZE; off += 4U) {
        if (flash_read_u32(base + off) != NVS_ERASED_WORD) {
            return false;
        }
    }
    return true;
}

static void scan_log(nvs_index_entry_t *entries, size_t max_entries, size_t *out_count) {
    size_t count = 0;
    uint32_t max_seq = 0;
    uint32_t last_end = 0;

    for (uint32_t page = 0; page < HAL_NVS_NUM_PAGES; page++) {
        uint32_t pbase = page * HAL_NVS_PAGE_SIZE;
        uint32_t off = 0;
        while (off + sizeof(nvs_hdr_t) <= HAL_NVS_PAGE_SIZE) {
            nvs_hdr_t hdr;
            flash_read_bytes(pbase + off, &hdr, sizeof(hdr));
            if (hdr.magic == NVS_ERASED_WORD) {
                break;
            }
            if (hdr.magic != NVS_MAGIC || hdr.len > HAL_NVS_MAX_VALUE ||
                off + sizeof(nvs_hdr_t) + align4(hdr.len) > HAL_NVS_PAGE_SIZE) {
                /* Corrupt or partial record: mark remainder of this page dirty and advance to next page */
                uint32_t next_page_off = (page + 1U) * HAL_NVS_PAGE_SIZE;
                if (next_page_off > last_end) {
                    last_end = next_page_off;
                }
                off = HAL_NVS_PAGE_SIZE;
                break;
            }
            uint8_t payload[HAL_NVS_MAX_VALUE];
            if (hdr.len > 0U) {
                flash_read_bytes(pbase + off + sizeof(nvs_hdr_t), payload, hdr.len);
            }
            uint32_t crc = compute_record_crc(hdr.key, hdr.len, hdr.seq, payload);
            size_t rec_sz = sizeof(nvs_hdr_t) + align4(hdr.len);
            if (pbase + off + rec_sz > last_end) {
                last_end = pbase + off + (uint32_t)rec_sz;
            }
            if (crc == hdr.crc32) {
                if (hdr.seq > max_seq) {
                    max_seq = hdr.seq;
                }
                if (entries && max_entries > 0U) {
                    bool updated = false;
                    for (size_t i = 0; i < count; i++) {
                        if (entries[i].key == hdr.key) {
                            if (hdr.seq >= entries[i].seq) {
                                entries[i].len = hdr.len;
                                entries[i].seq = hdr.seq;
                                entries[i].payload_off = pbase + off + (uint32_t)sizeof(nvs_hdr_t);
                            }
                            updated = true;
                            break;
                        }
                    }
                    if (!updated && count < max_entries) {
                        entries[count].key = hdr.key;
                        entries[count].len = hdr.len;
                        entries[count].seq = hdr.seq;
                        entries[count].payload_off = pbase + off + (uint32_t)sizeof(nvs_hdr_t);
                        entries[count].valid = true;
                        count++;
                    }
                }
            }
            off += (uint32_t)rec_sz;
        }
    }

    s_next_seq = max_seq + 1U;
    s_write_offset = last_end;
    if (out_count) {
        *out_count = count;
    }
}

static bool write_record_at(uint32_t off, uint16_t key, uint16_t len, uint32_t seq, const void *data) {
    uint8_t padded[HAL_NVS_MAX_VALUE];
    size_t aligned_len = align4(len);
    memset(padded, 0xFF, aligned_len);
    if (len > 0U && data != NULL) {
        memcpy(padded, data, len);
    }

    nvs_hdr_t hdr;
    hdr.magic = NVS_MAGIC;
    hdr.key   = key;
    hdr.len   = len;
    hdr.seq   = seq;
    hdr.crc32 = compute_record_crc(key, len, seq, padded);

    /* Copy header bytes to aligned uint32_t array (no strict-aliasing UB);
     * write words 1..3 first, then payload, then commit magic word 0 last. */
    uint32_t hdr_words[sizeof(nvs_hdr_t) / 4U];
    memcpy(hdr_words, &hdr, sizeof(hdr));
    for (uint32_t w = 1U; w < (uint32_t)(sizeof(nvs_hdr_t) / 4U); w++) {
        flash_write_word(off + w * 4U, hdr_words[w]);
    }
    for (size_t i = 0; i < aligned_len; i += 4U) {
        uint32_t w = 0;
        memcpy(&w, &padded[i], 4U);
        flash_write_word(off + (uint32_t)sizeof(nvs_hdr_t) + (uint32_t)i, w);
    }
    flash_write_word(off, hdr_words[0]);
    return true;
}

static bool compact_partition(void) {
    size_t count = 0;
    scan_log(s_scan_live, NVS_MAX_KEYS, &count);

    /* Require live records to fit in the dedicated 4 KB scratch page for atomic compaction */
    size_t total_compact_bytes = 0U;
    for (size_t i = 0; i < count; i++) {
        total_compact_bytes += sizeof(nvs_hdr_t) + align4(s_scan_live[i].len);
    }

    if (HAL_NVS_NUM_PAGES < 2U || total_compact_bytes > HAL_NVS_PAGE_SIZE) {
        return false;
    }

    const uint32_t scratch_page = HAL_NVS_NUM_PAGES - 1U;
    const uint32_t scratch_base = scratch_page * HAL_NVS_PAGE_SIZE;

    /* 1. Snapshot live records one by one into scratch page BEFORE erasing page 0 */
    if (!page_is_erased(scratch_page)) {
        flash_erase_page(scratch_page);
    }
    uint32_t sc_off = scratch_base;
    for (size_t i = 0; i < count; i++) {
        size_t len = s_scan_live[i].len;
        if (len > 0U) {
            flash_read_bytes(s_scan_live[i].payload_off, s_compact_buf, len);
        }
        size_t rec_sz = sizeof(nvs_hdr_t) + align4(len);
        write_record_at(sc_off, s_scan_live[i].key, s_scan_live[i].len, s_scan_live[i].seq,
                        (len > 0U) ? s_compact_buf : NULL);
        sc_off += (uint32_t)rec_sz;
    }

    /* 2. Erase page 0 and copy compacted live records from scratch page to page 0 */
    uint32_t cur_off = 0U;
    uint32_t sc_read_off = scratch_base;

    flash_erase_page(0U);
    for (size_t i = 0; i < count; i++) {
        size_t len = s_scan_live[i].len;
        if (len > 0U) {
            flash_read_bytes(sc_read_off + (uint32_t)sizeof(nvs_hdr_t), s_compact_buf, len);
        }
        size_t rec_sz = sizeof(nvs_hdr_t) + align4(len);
        write_record_at(cur_off, s_scan_live[i].key, s_scan_live[i].len, s_scan_live[i].seq,
                        (len > 0U) ? s_compact_buf : NULL);
        sc_read_off += (uint32_t)rec_sz;
        cur_off += (uint32_t)rec_sz;
    }

    /* 3. Erase remaining pages (including scratch page last once page 0 is valid) */
    for (uint32_t p = 1U; p < HAL_NVS_NUM_PAGES; p++) {
#ifndef DUBSPECIAL_HOST_TEST
        bsp_wdt_feed();
#endif
        if (!page_is_erased(p)) {
            flash_erase_page(p);
        }
    }
    s_write_offset = cur_off;
    return true;
}

bool hal_nvs_init(void) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!s_host_flash_inited) {
        memset(s_host_flash, 0xFF, sizeof(s_host_flash));
        s_host_flash_inited = true;
    }
#endif
    scan_log(NULL, 0U, NULL);
    s_nvs_ready = true;
    return true;
}

bool hal_nvs_write(uint16_t key, const void *data, size_t len) {
    if (!s_nvs_ready) {
        hal_nvs_init();
    }
    if (len > HAL_NVS_MAX_VALUE || (len > 0U && data == NULL)) {
        return false;
    }

    /* Skip redundant flash write if key already holds identical bytes */
    {
        uint8_t existing[HAL_NVS_MAX_VALUE];
        size_t existing_len = 0U;
        if (hal_nvs_read(key, existing, sizeof(existing), &existing_len) &&
            existing_len == len &&
            (len == 0U || memcmp(existing, data, len) == 0)) {
            return true;
        }
    }

    size_t rec_sz = sizeof(nvs_hdr_t) + align4(len);
    uint32_t page = s_write_offset / HAL_NVS_PAGE_SIZE;
    uint32_t page_off = s_write_offset % HAL_NVS_PAGE_SIZE;

    if (page < NVS_DATA_PAGES && (page_off + rec_sz > HAL_NVS_PAGE_SIZE)) {
        page++;
        s_write_offset = page * HAL_NVS_PAGE_SIZE;
    }

    if (page >= NVS_DATA_PAGES || (s_write_offset + rec_sz > NVS_DATA_SIZE)) {
        if (!compact_partition()) {
            return false;
        }
        page = s_write_offset / HAL_NVS_PAGE_SIZE;
        page_off = s_write_offset % HAL_NVS_PAGE_SIZE;
        if (page_off + rec_sz > HAL_NVS_PAGE_SIZE) {
            s_write_offset = (page + 1U) * HAL_NVS_PAGE_SIZE;
        }
        if (s_write_offset + rec_sz > NVS_DATA_SIZE) {
            return false;
        }
    }

    /* Ensure target region is erased before programming */
    uint32_t cur_page = s_write_offset / HAL_NVS_PAGE_SIZE;
    if ((s_write_offset % HAL_NVS_PAGE_SIZE) == 0U && !page_is_erased(cur_page)) {
        flash_erase_page(cur_page);
    }

    uint32_t seq = s_next_seq++;
    if (!write_record_at(s_write_offset, key, (uint16_t)len, seq, data)) {
        return false;
    }
    s_write_offset += (uint32_t)rec_sz;
    return true;
}

bool hal_nvs_read(uint16_t key, void *out_data, size_t max_len, size_t *out_len) {
    if (!s_nvs_ready) {
        hal_nvs_init();
    }
    size_t count = 0;
    scan_log(s_scan_live, NVS_MAX_KEYS, &count);

    for (size_t i = 0; i < count; i++) {
        if (s_scan_live[i].key == key && s_scan_live[i].valid) {
            if (out_len) {
                *out_len = s_scan_live[i].len;
            }
            if (s_scan_live[i].len > max_len) {
                return false;
            }
            if (s_scan_live[i].len > 0U && out_data != NULL) {
                flash_read_bytes(s_scan_live[i].payload_off, out_data, s_scan_live[i].len);
            }
            return true;
        }
    }
    return false;
}

bool hal_nvs_erase_all(void) {
    for (uint32_t p = 0; p < HAL_NVS_NUM_PAGES; p++) {
#ifndef DUBSPECIAL_HOST_TEST
        bsp_wdt_feed();
#endif
        flash_erase_page(p);
    }
    s_next_seq = 1U;
    s_write_offset = 0U;
    s_nvs_ready = true;
    return true;
}

uint32_t hal_nvs_get_write_seq(void) {
    return s_next_seq - 1U;
}

#ifdef DUBSPECIAL_HOST_TEST
void hal_nvs_host_reset(void) {
    s_host_erase_cnt = 0;
    s_host_flash_inited = false;
    hal_nvs_init();
    hal_nvs_erase_all();
    s_host_erase_cnt = 0;
}

uint32_t hal_nvs_host_erase_count(void) {
    return s_host_erase_cnt;
}

const uint8_t *hal_nvs_host_backing(void) {
    return s_host_flash;
}
#endif
