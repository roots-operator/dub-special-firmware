/*
 * (   (  ( dub+special )  )   ) — WICED HCI-Control Wire Protocol & Safety Filter
 *
 * Clean-room implementation for driving the SP-1's untouched stock
 * Infineon CYBT-353027-02 (CYW20706A2) Bluetooth Classic A2DP Source firmware
 * over UART0.
 *
 * Protocol constants verified against chillingartist/sp-mix (MIT License);
 * see ATTRIBUTIONS.md.
 *
 * SAFETY: Strictly blocks all Broadcom/Cypress vendor HCI commands (0xFC00..0xFFFF)
 * and WICED NVRAM-delete / SET_LOCAL_BDA commands to protect the CYW20706 Static
 * Section (0xFF000000) holding factory BD_ADDR and RF calibration data.
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_WICED_HCI_H
#define HAL_WICED_HCI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define WICED_HCI_PKT_TYPE       0x19U
#define WICED_HCI_HDR_LEN        5U
#define WICED_HCI_MAX_PAYLOAD    256U

/* Command opcodes */
#define WICED_CMD_SET_LOCAL_BDA     0x0003U /* BLOCKED by safety filter */
#define WICED_CMD_PUSH_NVRAM_DATA   0x0005U
#define WICED_CMD_DELETE_NVRAM_DATA 0x0006U /* BLOCKED by safety filter */
#define WICED_CMD_INQUIRY           0x0007U
#define WICED_CMD_SET_VISIBILITY    0x0008U
#define WICED_CMD_SET_PAIRING_MODE  0x0009U
#define WICED_CMD_USER_CONFIRMATION 0x000BU
#define WICED_CMD_READ_LOCAL_BDA    0x000FU

#define WICED_CMD_AUDIO_CONNECT     0x0501U
#define WICED_CMD_AUDIO_DISCONNECT  0x0502U
#define WICED_CMD_AUDIO_START       0x0503U
#define WICED_CMD_AUDIO_STOP        0x0504U

#define WICED_CMD_MISC_PING         0xFF01U
#define WICED_CMD_MISC_GET_VERSION  0xFF02U

/* Audio route & format constants */
#define WICED_AUDIO_ROUTE_I2S       0x00U
#define WICED_AUDIO_SF_48K          0x03U
#define WICED_AUDIO_CH_STEREO       0x01U

/* Event opcodes */
#define WICED_EVT_COMMAND_STATUS    0x0001U
#define WICED_EVT_NVRAM_DATA        0x0004U
#define WICED_EVT_DEVICE_STARTED    0x0005U
#define WICED_EVT_INQUIRY_RESULT    0x0006U
#define WICED_EVT_INQUIRY_COMPLETE  0x0007U
#define WICED_EVT_PAIRING_COMPLETE  0x0008U
#define WICED_EVT_USER_CONFIRMATION 0x000BU
#define WICED_EVT_READ_LOCAL_BDA    0x000DU

#define WICED_EVT_AUDIO_CONNECTED   0x0502U
#define WICED_EVT_AUDIO_CONN_FAILED 0x0504U
#define WICED_EVT_AUDIO_DISCONNECTED 0x0505U
#define WICED_EVT_AUDIO_STARTED     0x0507U
#define WICED_EVT_AUDIO_STOPPED     0x0508U

typedef struct {
    uint16_t opcode;
    uint16_t len;
    uint16_t stored;
    bool     truncated;
    uint8_t  payload[WICED_HCI_MAX_PAYLOAD];
} wiced_hci_frame_t;

typedef void (*wiced_hci_frame_cb_t)(void *ctx, const wiced_hci_frame_t *frame);

typedef struct {
    uint8_t           state;
    uint8_t           hdr[WICED_HCI_HDR_LEN];
    uint8_t           hdr_pos;
    uint16_t          rx_pos;
    uint32_t          frames;
    uint32_t          junk_bytes;
    wiced_hci_frame_t frame;
} wiced_hci_parser_t;

size_t wiced_hci_encode(uint16_t opcode,
                        const uint8_t *payload,
                        uint16_t len,
                        uint8_t *out,
                        size_t out_cap);

void wiced_hci_parser_init(wiced_hci_parser_t *p);
void wiced_hci_parser_feed(wiced_hci_parser_t *p,
                           const uint8_t *data,
                           size_t len,
                           wiced_hci_frame_cb_t cb,
                           void *ctx);

/* Returns true if the Class of Device represents a BT Classic audio output device. */
bool wiced_hci_cod_is_audio(uint32_t cod);

/* Returns true if a TX packet is forbidden (vendor flash/RAM/erase/BDA/NVRAM-delete). */
bool wiced_hci_is_blocked_tx(const uint8_t *buf, size_t len);

#endif /* HAL_WICED_HCI_H */
