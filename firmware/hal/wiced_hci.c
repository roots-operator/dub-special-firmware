/*
 * (   (  ( dub+special )  )   ) — WICED HCI-Control Wire Protocol & Safety Filter
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "wiced_hci.h"
#include <string.h>

enum {
    PARSER_WAIT_SYNC = 0,
    PARSER_READ_HDR  = 1,
    PARSER_READ_BODY = 2
};

size_t wiced_hci_encode(uint16_t opcode,
                        const uint8_t *payload,
                        uint16_t len,
                        uint8_t *out,
                        size_t out_cap) {
    if (!out || out_cap < (size_t)(WICED_HCI_HDR_LEN + len)) {
        return 0U;
    }
    if (len > 0U && !payload) {
        return 0U;
    }
    out[0] = WICED_HCI_PKT_TYPE;
    out[1] = (uint8_t)(opcode & 0xFFU);
    out[2] = (uint8_t)((opcode >> 8) & 0xFFU);
    out[3] = (uint8_t)(len & 0xFFU);
    out[4] = (uint8_t)((len >> 8) & 0xFFU);
    if (len > 0U) {
        memcpy(&out[WICED_HCI_HDR_LEN], payload, len);
    }
    return (size_t)(WICED_HCI_HDR_LEN + len);
}

void wiced_hci_parser_init(wiced_hci_parser_t *p) {
    if (!p) return;
    memset(p, 0, sizeof(*p));
    p->state = PARSER_WAIT_SYNC;
}

void wiced_hci_parser_feed(wiced_hci_parser_t *p,
                           const uint8_t *data,
                           size_t len,
                           wiced_hci_frame_cb_t cb,
                           void *ctx) {
    if (!p || !data) return;

    for (size_t i = 0U; i < len; i++) {
        uint8_t b = data[i];
        switch (p->state) {
            case PARSER_WAIT_SYNC:
                if (b == WICED_HCI_PKT_TYPE) {
                    p->hdr[0] = b;
                    p->hdr_pos = 1U;
                    p->state = PARSER_READ_HDR;
                } else {
                    p->junk_bytes++;
                }
                break;

            case PARSER_READ_HDR:
                p->hdr[p->hdr_pos++] = b;
                if (p->hdr_pos == WICED_HCI_HDR_LEN) {
                    uint16_t op = (uint16_t)p->hdr[1] | ((uint16_t)p->hdr[2] << 8);
                    uint16_t plen = (uint16_t)p->hdr[3] | ((uint16_t)p->hdr[4] << 8);
                    p->frame.opcode = op;
                    p->frame.len = plen;
                    p->frame.stored = 0U;
                    p->frame.truncated = false;
                    p->rx_pos = 0U;

                    if (plen > 512U) {
                        /* Bogus/corrupted length header: resync immediately instead of swallowing 65 KB */
                        p->junk_bytes += WICED_HCI_HDR_LEN;
                        p->state = PARSER_WAIT_SYNC;
                    } else if (plen == 0U) {
                        p->frames++;
                        p->state = PARSER_WAIT_SYNC;
                        if (cb) cb(ctx, &p->frame);
                    } else {
                        p->state = PARSER_READ_BODY;
                    }
                }
                break;

            case PARSER_READ_BODY:
            default:
                if (p->rx_pos < WICED_HCI_MAX_PAYLOAD) {
                    p->frame.payload[p->rx_pos] = b;
                    p->frame.stored++;
                } else {
                    p->frame.truncated = true;
                }
                p->rx_pos++;
                if (p->rx_pos >= p->frame.len) {
                    p->frames++;
                    p->state = PARSER_WAIT_SYNC;
                    if (cb) cb(ctx, &p->frame);
                }
                break;
        }
    }
}

bool wiced_hci_cod_is_audio(uint32_t cod) {
    /* BR/EDR Class of Device: Audio service bit (bit 21) or Major Class 0x04 (bits 12..8) */
    bool audio_service = (cod & (1UL << 21)) != 0UL;
    uint32_t major_class = (cod >> 8) & 0x1FUL;
    return audio_service || (major_class == 0x04UL);
}

bool wiced_hci_is_blocked_tx(const uint8_t *buf, size_t len) {
    if (!buf || len < 3U) {
        return false;
    }
    /* Block ALL Broadcom/Cypress vendor HCI commands (0x01 + 0xFC00..0xFFFF) */
    if (buf[0] == 0x01U) {
        uint16_t hci_op = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
        if (hci_op >= 0xFC00U) {
            return true;
        }
    }
    /* Block destructive WICED Device Group commands */
    if (buf[0] == WICED_HCI_PKT_TYPE) {
        uint16_t wiced_op = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
        if (wiced_op == WICED_CMD_SET_LOCAL_BDA || wiced_op == WICED_CMD_DELETE_NVRAM_DATA) {
            return true;
        }
    }
    return false;
}
