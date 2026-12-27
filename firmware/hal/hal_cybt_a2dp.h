/*
 * (   (  ( dub+special )  )   ) — CYBT-353027-02 Bluetooth Classic A2DP Source HAL
 *
 * Drives the SP-1's untouched stock Infineon CYBT-353027-02 (CYW20706A2) firmware
 * over UART0 (P1.02 TX, P1.04 RX @ 115200 8N1) + shared 48 kHz I2S bus.
 *
 * Output priority: BT Audio OUT > 3.5 mm Headphones > Built-in Speaker.
 * Never writes or erases CYBT flash (0xFF000000 Static Section preserved).
 * Saves peer BDA & Link Key blob in internal 32 KB Flash NVS (0 eMMC used).
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_CYBT_A2DP_H
#define HAL_CYBT_A2DP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CYBT_NVS_KEY_PEER_BDA   0x0101U
#define CYBT_NVS_KEY_NVRAM_BLOB 0x0102U
#define CYBT_MAX_NVRAM_BLOB     240U

typedef enum {
    CYBT_STATE_OFF        = 0,
    CYBT_STATE_BOOTING    = 1,
    CYBT_STATE_IDLE       = 2,
    CYBT_STATE_SCANNING   = 3,
    CYBT_STATE_CONNECTING = 4,
    CYBT_STATE_STREAMING  = 5
} cybt_a2dp_state_t;

void hal_cybt_a2dp_init(void);
void hal_cybt_a2dp_power_off(void);
void hal_cybt_a2dp_toggle(uint32_t now_ms);
void hal_cybt_a2dp_start_pair_scan(uint32_t now_ms);
void hal_cybt_a2dp_poll(uint32_t now_ms);

cybt_a2dp_state_t hal_cybt_a2dp_get_state(void);
bool hal_cybt_a2dp_is_streaming(void);
bool hal_cybt_a2dp_has_saved_peer(void);

#ifdef DUBSPECIAL_HOST_TEST
void hal_cybt_a2dp_host_reset(void);
void hal_cybt_a2dp_host_inject_rx(const uint8_t *data, size_t len);
size_t hal_cybt_a2dp_host_pop_tx(uint8_t *out, size_t max_len);
#endif

#endif /* HAL_CYBT_A2DP_H */
