/*
 * dub+special SP-1 Flash NVS Storage HAL
 * Uses internal nRF52840 32 KB storage_partition (0x000F7000 .. 0x000FEFFF)
 * via NVMC wear-leveled append/GC records, leaving 4 GB eMMC untouched.
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_NVS_H
#define HAL_NVS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_NVS_PAGE_SIZE    4096U
#define HAL_NVS_NUM_PAGES    8U
#define HAL_NVS_TOTAL_SIZE   (HAL_NVS_PAGE_SIZE * HAL_NVS_NUM_PAGES) /* 32 KB */
#define HAL_NVS_MAX_VALUE    256U

bool hal_nvs_init(void);
bool hal_nvs_write(uint16_t key, const void *data, size_t len);
bool hal_nvs_read(uint16_t key, void *out_data, size_t max_len, size_t *out_len);
bool hal_nvs_erase_all(void);
uint32_t hal_nvs_get_write_seq(void);

#ifdef DUBSPECIAL_HOST_TEST
void hal_nvs_host_reset(void);
uint32_t hal_nvs_host_erase_count(void);
const uint8_t *hal_nvs_host_backing(void);
#endif

#endif /* HAL_NVS_H */
