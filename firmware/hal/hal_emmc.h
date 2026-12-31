/*
 * dub+special SP-1 1-bit eMMC HAL (Toshiba THGBMNG5D1LBAIL)
 * Pins: P0.06 CLK, P0.07 DAT0, P0.08 CMD, P1.08 RST, P0.14 VCCQ_EN
 * Uses GPIO CMD framing + SPIM3 (16-32 MHz) DAT0 bulk sector read with
 * start-bit alignment shifting.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_EMMC_H
#define HAL_EMMC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_EMMC_PHYS_BLOCK_SIZE   512U
#define HAL_EMMC_STOCK_SECTOR_SIZE 8192U
#define HAL_EMMC_BLOCKS_PER_8K     (HAL_EMMC_STOCK_SECTOR_SIZE / HAL_EMMC_PHYS_BLOCK_SIZE)

typedef struct {
    bool     ready;
    bool     high_capacity;
    uint16_t rca;
    uint32_t total_blocks_512;
} hal_emmc_info_t;

bool hal_emmc_init(void);
void hal_emmc_deinit(void);
void hal_emmc_stop_stream(void);
void hal_emmc_set_strict_read_crc(bool enable);
bool hal_emmc_is_ready(void);
const hal_emmc_info_t *hal_emmc_info(void);

typedef enum {
    HAL_EMMC_ASYNC_IDLE = 0,
    HAL_EMMC_ASYNC_BUSY,
    HAL_EMMC_ASYNC_DONE,
    HAL_EMMC_ASYNC_ERROR
} hal_emmc_async_status_t;

bool hal_emmc_read_blocks(uint32_t lba_512, uint32_t count, void *dst);
bool hal_emmc_read_sector8k(uint32_t sector_8k, void *dst_8192);

/* JEDEC native 1-bit eMMC write API (Transfer Mode only — never call during live audio).
 * HARD RULE: EXT_CSD[167] (WR_REL_SET) is never modified. */
bool hal_emmc_write_blocks(uint32_t lba_512, uint32_t count, const void *src);
bool hal_emmc_set_write_cache(bool enable);
bool hal_emmc_flush_cache(void);

/* Non-blocking background CMD18 streaming via SPIM3_IRQHandler (Priority 3).
 * block_count in [1..16]; dst must be 4-byte aligned. */
bool hal_emmc_read_blocks_async_start(uint32_t lba_512, uint8_t block_count, void *dst);
hal_emmc_async_status_t hal_emmc_read_blocks_async_poll(void);
bool hal_emmc_read_sector8k_async_start(uint32_t sector_8k, void *dst_8192);
hal_emmc_async_status_t hal_emmc_read_sector8k_async_poll(void);
void hal_emmc_async_abort(void);

/* Zero-IRQ polled non-blocking CMD18 multi-block read (safe alongside I2S DSP;
 * never enables SPIM3_IRQn). block_count in [1..16]; dst must be 4-byte aligned. */
bool hal_emmc_poll_read_start(uint32_t lba_512, uint8_t block_count, void *dst);
hal_emmc_async_status_t hal_emmc_poll_read_step(void);
void hal_emmc_poll_read_abort(void);

#ifdef DUBSPECIAL_HOST_TEST
typedef bool (*hal_emmc_host_read_fn)(uint32_t lba_512, uint32_t count, void *dst, void *ctx);
void hal_emmc_host_set_backing(const uint8_t *buf, size_t size_bytes);
void hal_emmc_host_set_rw_backing(uint8_t *buf, size_t size_bytes);
void hal_emmc_host_set_read_cb(hal_emmc_host_read_fn cb, void *ctx, uint32_t total_blocks_512);
void hal_emmc_host_reset_write_stats(void);
uint32_t hal_emmc_host_write_count(void);
uint32_t hal_emmc_host_flush_count(void);
bool hal_emmc_host_write_cache_enabled(void);
#endif

#endif /* HAL_EMMC_H */
