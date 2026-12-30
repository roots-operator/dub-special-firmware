/*
 * (   (  ( dub+special )  )   ) — High-Speed Paused-Audio eMMC Transfer Mode (R1TX)
 *
 * Reuses HAL_USBD_UAC1_VID / HAL_USBD_UAC1_PID with bcdDevice = 0x0102 and
 * product string "dub+special SP-1 Transfer" so Windows/macOS never hit USB
 * descriptor cache collisions and zero changes are required to pid.codes PR.
 *
 * Protocol: Binary R1TX framing (magic = 0x5231 LE, cmd, flags, length, crc32_ieee)
 *   - GET_CAP (0x01)
 *   - READ_SECTOR8K (0x02)
 *   - WRITE_BEGIN (0x03)
 *   - WRITE_DATA (0x04)
 *   - WRITE_COMMIT (0x05)  — verifies read-back IEEE CRC-32
 *   - WRITE_SUPERBLOCK (0x06) — atomic Backup(0x75F02..03) -> flush -> Primary(0x75F00..01) -> flush
 *   - EXIT_TRANSFER (0x07) — triggers clean system reset
 *
 * No separate SONG_SWAP opcode: host reorders R1 slots locally and commits via WRITE_SUPERBLOCK.
 * Hard silicon rule: EXT_CSD[167] (WR_REL_SET) is NEVER touched.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_USBD_TRANSFER_H
#define HAL_USBD_TRANSFER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_XFER_VID        0x1209U
#define HAL_XFER_PID        0x5352U
#define HAL_XFER_BCD_DEVICE 0x0102U

#define R1TX_MAGIC_U16 0x5231U /* "R1" */
#define R1TX_HDR_BYTES 12U

typedef enum {
    R1TX_CMD_GET_CAP          = 0x01U,
    R1TX_CMD_READ_SECTOR8K    = 0x02U,
    R1TX_CMD_WRITE_BEGIN      = 0x03U,
    R1TX_CMD_WRITE_DATA       = 0x04U,
    R1TX_CMD_WRITE_COMMIT     = 0x05U,
    R1TX_CMD_WRITE_SUPERBLOCK = 0x06U,
    R1TX_CMD_EXIT_TRANSFER    = 0x07U
} r1tx_cmd_t;

typedef enum {
    R1TX_STATUS_OK          = 0x00U,
    R1TX_STATUS_BAD_MAGIC   = 0x01U,
    R1TX_STATUS_BAD_CMD     = 0x02U,
    R1TX_STATUS_BAD_LEN     = 0x03U,
    R1TX_STATUS_BAD_RANGE   = 0x04U,
    R1TX_STATUS_BAD_CRC     = 0x05U,
    R1TX_STATUS_IO_ERR      = 0x06U,
    R1TX_STATUS_COLLISION   = 0x07U
} r1tx_status_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;      /* R1TX_MAGIC_U16 (0x5231) */
    uint8_t  cmd;        /* r1tx_cmd_t or r1tx_status_t */
    uint8_t  flags;      /* bit 0 = preserve_stock_check */
    uint32_t payload_len;
    uint32_t crc32_ieee; /* CRC-32 of payload bytes */
} r1tx_frame_hdr_t;

_Static_assert(sizeof(r1tx_frame_hdr_t) == R1TX_HDR_BYTES, "r1tx_frame_hdr_t must be 12 bytes");

/* Platform-agnostic R1TX command processor (used by USB Bulk & host unit tests).
 * staging_buf must be >= 16,384 B (reuses s_mode.xfer in firmware — 0 B extra SRAM). */
typedef struct {
    uint8_t *staging;
    size_t   staging_cap;
    uint32_t write_lba512;
    uint32_t write_total_bytes;
    uint32_t write_received;
    uint32_t write_expected_crc;
    bool     write_active;
    bool     exit_requested;
} r1tx_state_t;

void r1tx_init(r1tx_state_t *st, uint8_t *staging_buf, size_t staging_cap);

/* Executes a single R1TX command; writes response header + optional payload into rsp_buf.
 * Returns total response byte count (always >= R1TX_HDR_BYTES). */
size_t r1tx_handle_command(r1tx_state_t *st,
                           const r1tx_frame_hdr_t *req_hdr,
                           const uint8_t *req_payload,
                           uint8_t *rsp_buf,
                           size_t rsp_cap);

/* Hardware USB Transfer Mode lifecycle (paused audio, NRF_I2S->ENABLE == 0 required). */
bool hal_usbd_transfer_is_active(void);
void hal_usbd_transfer_run(uint8_t *staging_16k, size_t staging_cap);

#ifndef DUBSPECIAL_HOST_TEST
void hal_usbd_transfer_irq_handler(void);
#endif

const uint8_t *hal_usbd_transfer_device_desc(size_t *out_len);

#ifdef __cplusplus
}
#endif

#endif /* HAL_USBD_TRANSFER_H */
