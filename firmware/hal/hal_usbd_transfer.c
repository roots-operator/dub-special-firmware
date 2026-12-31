/*
 * (   (  ( dub+special )  )   ) — High-Speed Paused-Audio eMMC Transfer Mode (R1TX)
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_usbd_transfer.h"
#include "hal_emmc.h"
#include "hal_leds.h"
#include "../bsp/bsp_sp1.h"
#ifndef DUBSPECIAL_SMOKE
#include "../modes/emmc_r1_index.h"
#endif
#include <string.h>

static volatile bool s_xfer_active = false;

static const uint8_t s_xfer_dev_desc[18] = {
    18U, 0x01U,                 /* bLength, bDescriptorType (Device) */
    0x01U, 0x02U,               /* bcdUSB 2.01 (enables BOS / MS OS 2.0) */
    0x00U, 0x00U, 0x00U,        /* Class defined at interface level */
    64U,                        /* bMaxPacketSize0 */
    (uint8_t)(HAL_XFER_VID & 0xFFU),
    (uint8_t)(HAL_XFER_VID >> 8),
    (uint8_t)(HAL_XFER_PID & 0xFFU),
    (uint8_t)(HAL_XFER_PID >> 8),
    (uint8_t)(HAL_XFER_BCD_DEVICE & 0xFFU), /* 0x02 -> bcdDevice 1.02 */
    (uint8_t)(HAL_XFER_BCD_DEVICE >> 8),    /* 0x01 */
    1U, 2U, 3U,                 /* iManufacturer, iProduct, iSerialNumber */
    1U                          /* bNumConfigurations */
};

const uint8_t *hal_usbd_transfer_device_desc(size_t *out_len) {
    if (out_len) {
        *out_len = sizeof(s_xfer_dev_desc);
    }
    return s_xfer_dev_desc;
}

#ifndef DUBSPECIAL_SMOKE
static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static size_t write_rsp(uint8_t *rsp_buf, size_t rsp_cap, uint8_t status, const uint8_t *payload, uint32_t plen) {
    if (!rsp_buf || rsp_cap < R1TX_HDR_BYTES) {
        return 0U;
    }
    if (plen > rsp_cap - R1TX_HDR_BYTES) {
        plen = 0U;
        status = R1TX_STATUS_BAD_LEN;
    }
    r1tx_frame_hdr_t h;
    h.magic = R1TX_MAGIC_U16;
    h.cmd = status;
    h.flags = 0U;
    h.payload_len = plen;
    h.crc32_ieee = (plen > 0U && payload) ? r1_crc32_ieee(payload, plen) : 0U;
    memcpy(rsp_buf, &h, R1TX_HDR_BYTES);
    if (plen > 0U && payload) {
        memcpy(rsp_buf + R1TX_HDR_BYTES, payload, plen);
    }
    return R1TX_HDR_BYTES + plen;
}

void r1tx_init(r1tx_state_t *st, uint8_t *staging_buf, size_t staging_cap) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->staging = staging_buf;
    st->staging_cap = staging_cap;
}

size_t r1tx_handle_command(r1tx_state_t *st,
                           const r1tx_frame_hdr_t *req_hdr,
                           const uint8_t *req_payload,
                           uint8_t *rsp_buf,
                           size_t rsp_cap) {
    if (!st || !req_hdr || !rsp_buf || rsp_cap < R1TX_HDR_BYTES) {
        return 0U;
    }
    if (req_hdr->magic != R1TX_MAGIC_U16) {
        return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_MAGIC, NULL, 0U);
    }
    if (req_hdr->payload_len > 0U) {
        if (!req_payload || r1_crc32_ieee(req_payload, req_hdr->payload_len) != req_hdr->crc32_ieee) {
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_CRC, NULL, 0U);
        }
    }

    const hal_emmc_info_t *ei = hal_emmc_info();
    switch ((r1tx_cmd_t)req_hdr->cmd) {
        case R1TX_CMD_GET_CAP: {
            uint8_t cap[24];
            memset(cap, 0, sizeof(cap));
            wr_le32(&cap[0], ei->total_blocks_512);
            wr_le32(&cap[4], (uint32_t)R1_SUPERBLOCK_PRIMARY_LBA);
            wr_le32(&cap[8], (uint32_t)R1_SUPERBLOCK_BACKUP_LBA);
            wr_le32(&cap[12], (uint32_t)R1_SUPERBLOCK_BYTES);
            wr_le32(&cap[16], (uint32_t)HAL_XFER_BCD_DEVICE);
            cap[20] = ei->ready ? 1U : 0U;
            cap[21] = (uint8_t)EMMC_UNIFIED_MAX_SONGS;
            cap[22] = (uint8_t)R1_SUPERBLOCK_VERSION;
            cap[23] = 0U;
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, cap, sizeof(cap));
        }

        case R1TX_CMD_READ_SECTOR8K: {
            if (req_hdr->payload_len != 4U) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_LEN, NULL, 0U);
            }
            uint32_t sec8k = rd_le32(req_payload);
            uint32_t lba = sec8k * HAL_EMMC_BLOCKS_PER_8K;
            if (lba + HAL_EMMC_BLOCKS_PER_8K > ei->total_blocks_512) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_RANGE, NULL, 0U);
            }
            if (!st->staging || st->staging_cap < HAL_EMMC_STOCK_SECTOR_SIZE ||
                !hal_emmc_read_blocks(lba, HAL_EMMC_BLOCKS_PER_8K, st->staging)) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_IO_ERR, NULL, 0U);
            }
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, st->staging, HAL_EMMC_STOCK_SECTOR_SIZE);
        }

        case R1TX_CMD_WRITE_BEGIN: {
            if (req_hdr->payload_len != 12U) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_LEN, NULL, 0U);
            }
            uint32_t lba = rd_le32(&req_payload[0]);
            uint32_t nbytes = rd_le32(&req_payload[4]);
            uint32_t exp_crc = rd_le32(&req_payload[8]);
            uint32_t nblk = (nbytes + 511U) / 512U;
            if (nbytes == 0U || nbytes > st->staging_cap ||
                lba >= R1_SUPERBLOCK_PRIMARY_LBA ||
                nblk > (R1_SUPERBLOCK_PRIMARY_LBA - lba)) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_RANGE, NULL, 0U);
            }
            st->write_lba512 = lba;
            st->write_total_bytes = nbytes;
            st->write_received = 0U;
            st->write_expected_crc = exp_crc;
            st->write_active = true;
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, NULL, 0U);
        }

        case R1TX_CMD_WRITE_DATA: {
            if (!st->write_active) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_CMD, NULL, 0U);
            }
            if (req_hdr->payload_len == 0U ||
                req_hdr->payload_len > (st->write_total_bytes - st->write_received)) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_LEN, NULL, 0U);
            }
            if (req_payload != st->staging + st->write_received) {
                memcpy(st->staging + st->write_received, req_payload, req_hdr->payload_len);
            }
            st->write_received += req_hdr->payload_len;
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, NULL, 0U);
        }

        case R1TX_CMD_WRITE_COMMIT: {
            if (!st->write_active || st->write_received != st->write_total_bytes) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_LEN, NULL, 0U);
            }
            st->write_active = false;
            if (r1_crc32_ieee(st->staging, st->write_total_bytes) != st->write_expected_crc) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_CRC, NULL, 0U);
            }
            uint32_t padded = (st->write_total_bytes + 511U) & ~511U;
            if (padded > st->write_total_bytes && padded <= st->staging_cap) {
                memset(st->staging + st->write_total_bytes, 0, padded - st->write_total_bytes);
            }
            uint32_t nblk = padded / 512U;
            if (!hal_emmc_write_blocks(st->write_lba512, nblk, st->staging)) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_IO_ERR, NULL, 0U);
            }
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, NULL, 0U);
        }

        case R1TX_CMD_WRITE_SUPERBLOCK: {
            if (req_hdr->payload_len != R1_SUPERBLOCK_BYTES) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_LEN, NULL, 0U);
            }
            bool check_stock = (req_hdr->flags & 0x01U) != 0U;
            uint32_t stock_len_sec = 0U;
            /* Use a separate 512 B buffer because req_payload may alias st->staging. */
            uint8_t sec0[512];
            if (check_stock) {
                if (hal_emmc_read_blocks(0U, 1U, sec0) &&
                    memcmp(sec0, "ALBUM_PRESENT", 13U) == 0) {
                    stock_len_sec = rd_le32(&sec0[13]);
                    if (stock_len_sec > R1_SUPERBLOCK_PRIMARY_8K) {
                        return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_COLLISION, NULL, 0U);
                    }
                }
            }
            if (!emmc_r1_index_write_atomic(req_payload, check_stock, stock_len_sec)) {
                return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_CRC, NULL, 0U);
            }
            /* When explicitly wiping the factory album, invalidate Sector 0 so stale
             * "ALBUM_PRESENT" headers can never mount as corrupted ghost tracks. */
            if (!check_stock) {
                if (hal_emmc_read_blocks(0U, 1U, sec0) &&
                    memcmp(sec0, "ALBUM_PRESENT", 13U) == 0) {
                    memset(sec0, 0, sizeof(sec0));
                    if (!hal_emmc_write_blocks(0U, 1U, sec0)) {
                        return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_IO_ERR, NULL, 0U);
                    }
                }
            }
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, NULL, 0U);
        }

        case R1TX_CMD_EXIT_TRANSFER:
            st->exit_requested = true;
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_OK, NULL, 0U);

        default:
            return write_rsp(rsp_buf, rsp_cap, R1TX_STATUS_BAD_CMD, NULL, 0U);
    }
}
#else
void r1tx_init(r1tx_state_t *st, uint8_t *staging_buf, size_t staging_cap) {
    if (st) {
        memset(st, 0, sizeof(*st));
        st->staging = staging_buf;
        st->staging_cap = staging_cap;
    }
}
size_t r1tx_handle_command(r1tx_state_t *st,
                           const r1tx_frame_hdr_t *req_hdr,
                           const uint8_t *req_payload,
                           uint8_t *rsp_buf,
                           size_t rsp_cap) {
    (void)st; (void)req_hdr; (void)req_payload; (void)rsp_buf; (void)rsp_cap;
    return 0U;
}
#endif

bool hal_usbd_transfer_is_active(void) {
    return s_xfer_active;
}

#ifndef DUBSPECIAL_HOST_TEST

#define XFER_EP_BULK_IDX     3U
#define XFER_USB_DESC_DEVICE 0x01U
#define XFER_USB_DESC_CONFIG 0x02U
#define XFER_USB_DESC_STRING 0x03U
#define XFER_USB_DESC_BOS    0x0FU
#define XFER_MS_VENDOR_CODE  0x21U

#define XFER_DMA_EP0IN   (1UL << 0)
#define XFER_DMA_EP3IN   (1UL << 1)
#define XFER_DMA_EP3OUT  (1UL << 2)
#define XFER_RX_RING_CAP 256U /* power of 2; EP3 OUT auto-NAKs when free < pkt_sz */

/* Single vendor WebUSB interface (0xFF) with Bulk OUT 0x03 / Bulk IN 0x83 (64 B). */
static const uint8_t s_xfer_cfg_desc[32] = {
    9U, 0x02U, 32U, 0U, 1U, 1U, 0U, 0x80U, 250U, /* Config: 1 IF, 500 mA */
    9U, 0x04U, 0U, 0U, 2U, 0xFFU, 0x00U, 0x00U, 2U, /* IF0: Vendor WebUSB */
    7U, 0x05U, 0x03U, 0x02U, 64U, 0U, 0U,        /* Bulk OUT EP3 (0x03) */
    7U, 0x05U, 0x83U, 0x02U, 64U, 0U, 0U         /* Bulk IN  EP3 (0x83) */
};

static const uint8_t s_xfer_bos_desc[33] = {
    5U, 0x0FU, 33U, 0U, 1U,                      /* BOS header: 1 capability */
    28U, 0x10U, 0x05U, 0x00U,                    /* MS OS 2.0 platform cap */
    0xDFU, 0x60U, 0xDDU, 0xD8U, 0x89U, 0x45U, 0xC7U, 0x4CU,
    0x9CU, 0xD2U, 0x65U, 0x9DU, 0x9EU, 0x64U, 0x8AU, 0x9FU,
    0x00U, 0x00U, 0x03U, 0x06U,                  /* Windows 8.1+ (0x06030000) */
    162U, 0x00U,                                 /* wMSOSDescriptorSetTotalLength */
    XFER_MS_VENDOR_CODE, 0x00U                   /* bMS_VendorCode, bAltEnumCode */
};

static const uint8_t s_xfer_ms_os_20[162] = {
    /* Set Header (10 B) */
    10U, 0U, 0x00U, 0x00U, 0x00U, 0x00U, 0x03U, 0x06U, 162U, 0U,
    /* Compatible ID: WINUSB (20 B) */
    20U, 0U, 0x03U, 0x00U,
    'W','I','N','U','S','B',0U,0U, 0U,0U,0U,0U,0U,0U,0U,0U,
    /* Registry Property: DeviceInterfaceGUIDs (132 B) */
    132U, 0U, 0x04U, 0x00U, 0x07U, 0x00U, 42U, 0U,
    'D',0,'e',0,'v',0,'i',0,'c',0,'e',0,'I',0,'n',0,'t',0,'e',0,'r',0,
    'f',0,'a',0,'c',0,'e',0,'G',0,'U',0,'I',0,'D',0,'s',0,0,0,
    80U, 0U,
    '{',0,'8',0,'A',0,'2',0,'B',0,'7',0,'E',0,'4',0,'0',0,'-',0,
    '5',0,'3',0,'5',0,'2',0,'-',0,'4',0,'D',0,'4',0,'2',0,'-',0,
    '9',0,'E',0,'1',0,'0',0,'-',0,'0',0,'0',0,'5',0,'3',0,'5',0,
    '0',0,'3',0,'1',0,'5',0,'2',0,'3',0,'1',0,'}',0,0,0,0,0
};

static const uint8_t s_xfer_str0[4] = { 4U, XFER_USB_DESC_STRING, 0x09U, 0x04U };

static uint8_t s_xfer_ep0_buf[192] __attribute__((aligned(4)));
static uint8_t s_xfer_ep3_rx_dma[64] __attribute__((aligned(4)));
static uint8_t s_xfer_ep3_tx_dma[64] __attribute__((aligned(4)));
static uint8_t s_xfer_rx_ring[XFER_RX_RING_CAP];
static volatile uint16_t s_xfer_rx_head = 0U;
static volatile uint16_t s_xfer_rx_tail = 0U;

static volatile uint32_t s_xfer_dma_mask = 0UL;
static volatile bool s_xfer_configured = false;
static volatile uint8_t s_xfer_cfg_val = 0U;
static volatile bool s_xfer_ep0_in_pending = false;
static volatile uint16_t s_xfer_ep0_in_len = 0U;
static uint16_t s_xfer_ep0_off = 0U;
static uint16_t s_xfer_ep0_rem = 0U;
static bool s_xfer_ep0_need_zlp = false;

static volatile bool s_xfer_ep3_out_pending = false;
static volatile uint16_t s_xfer_ep3_out_sz = 0U;
static volatile bool s_xfer_ep3_in_busy = false;
static volatile bool s_xfer_ep3_in_pending = false;
static volatile uint16_t s_xfer_ep3_in_len = 0U;

static char s_xfer_serial[20] = "0000000000000000";

static inline void xfer_errata_171_187_pre(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000003UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

static inline void xfer_errata_171_187_post(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000000UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

static inline void xfer_dma_begin(uint32_t bit) {
    s_xfer_dma_mask |= bit;
    *(volatile uint32_t *)0x40027C1CUL = 0x00000082UL;
}

static inline void xfer_dma_end(uint32_t bit) {
    s_xfer_dma_mask &= ~bit;
    if (s_xfer_dma_mask == 0UL) {
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }
}

static void xfer_format_serial(void) {
    static const char hex[] = "0123456789ABCDEF";
    uint32_t hi = NRF_FICR->DEVICEID[1];
    uint32_t lo = NRF_FICR->DEVICEID[0];
    for (int i = 0; i < 8; i++) {
        s_xfer_serial[i]     = hex[(hi >> ((7 - i) * 4)) & 0xFU];
        s_xfer_serial[8 + i] = hex[(lo >> ((7 - i) * 4)) & 0xFU];
    }
    s_xfer_serial[16] = '\0';
}

static size_t xfer_build_utf16(const char *ascii, uint8_t *dst, size_t max_len) {
    size_t slen = strlen(ascii);
    size_t blen = 2U + slen * 2U;
    if (blen > max_len) {
        blen = max_len;
        slen = (blen - 2U) / 2U;
    }
    dst[0] = (uint8_t)blen;
    dst[1] = XFER_USB_DESC_STRING;
    for (size_t i = 0U; i < slen; i++) {
        dst[2U + i * 2U] = (uint8_t)ascii[i];
        dst[3U + i * 2U] = 0x00U;
    }
    return blen;
}

static inline uint16_t xfer_rx_count(void) {
    return (uint16_t)((s_xfer_rx_head - s_xfer_rx_tail) & (XFER_RX_RING_CAP - 1U));
}

static inline uint16_t xfer_rx_free(void) {
    return (uint16_t)((XFER_RX_RING_CAP - 1U) - xfer_rx_count());
}

static void xfer_pump_dma(void) {
    if (s_xfer_dma_mask != 0UL) {
        return;
    }
    if (s_xfer_ep3_out_pending && s_xfer_configured && xfer_rx_free() >= s_xfer_ep3_out_sz) {
        uint16_t sz = s_xfer_ep3_out_sz;
        s_xfer_ep3_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[XFER_EP_BULK_IDX] = 0UL;
        xfer_dma_begin(XFER_DMA_EP3OUT);
        NRF_USBD->EPOUT[XFER_EP_BULK_IDX].PTR = (uint32_t)s_xfer_ep3_rx_dma;
        NRF_USBD->EPOUT[XFER_EP_BULK_IDX].MAXCNT = sz;
        NRF_USBD->TASKS_STARTEPOUT[XFER_EP_BULK_IDX] = 1UL;
    } else if (s_xfer_ep0_in_pending) {
        uint16_t chunk = s_xfer_ep0_in_len;
        s_xfer_ep0_in_pending = false;
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        xfer_dma_begin(XFER_DMA_EP0IN);
        NRF_USBD->EPIN[0].PTR = (uint32_t)&s_xfer_ep0_buf[s_xfer_ep0_off];
        NRF_USBD->EPIN[0].MAXCNT = chunk;
        NRF_USBD->TASKS_STARTEPIN[0] = 1UL;
    } else if (s_xfer_ep3_in_pending && s_xfer_configured && !s_xfer_ep3_in_busy) {
        uint16_t chunk = s_xfer_ep3_in_len;
        s_xfer_ep3_in_pending = false;
        s_xfer_ep3_in_busy = true;
        NRF_USBD->EVENTS_ENDEPIN[XFER_EP_BULK_IDX] = 0UL;
        xfer_dma_begin(XFER_DMA_EP3IN);
        NRF_USBD->EPIN[XFER_EP_BULK_IDX].PTR = (uint32_t)s_xfer_ep3_tx_dma;
        NRF_USBD->EPIN[XFER_EP_BULK_IDX].MAXCNT = chunk;
        NRF_USBD->TASKS_STARTEPIN[XFER_EP_BULK_IDX] = 1UL;
    }
}

static void xfer_ep0_start_in(const uint8_t *data, size_t len, uint16_t wLength) {
    size_t total = (len < wLength) ? len : wLength;
    if (total > sizeof(s_xfer_ep0_buf)) {
        total = sizeof(s_xfer_ep0_buf);
    }
    if (total > 0U && data) {
        memcpy(s_xfer_ep0_buf, data, total);
    }
    s_xfer_ep0_off = 0U;
    s_xfer_ep0_rem = (uint16_t)total;
    s_xfer_ep0_need_zlp = (total > 0U && (total % 64U) == 0U && total < wLength);
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    s_xfer_ep0_in_len = (s_xfer_ep0_rem > 64U) ? 64U : s_xfer_ep0_rem;
    s_xfer_ep0_in_pending = true;
    xfer_pump_dma();
}

static void xfer_handle_ep0_setup(void) {
    s_xfer_ep0_in_pending = false;
    uint8_t bmReqType = (uint8_t)NRF_USBD->BMREQUESTTYPE;
    uint8_t bRequest  = (uint8_t)NRF_USBD->BREQUEST;
    uint16_t wValue   = (uint16_t)(NRF_USBD->WVALUEL | (NRF_USBD->WVALUEH << 8));
    uint16_t wIndex   = (uint16_t)(NRF_USBD->WINDEXL | (NRF_USBD->WINDEXH << 8));
    uint16_t wLength  = (uint16_t)(NRF_USBD->WLENGTHL | (NRF_USBD->WLENGTHH << 8));

    if ((bmReqType & 0x60U) == 0x40U) {
        if ((bmReqType & 0x80U) != 0U && bRequest == XFER_MS_VENDOR_CODE && wIndex == 0x0007U) {
            xfer_ep0_start_in(s_xfer_ms_os_20, sizeof(s_xfer_ms_os_20), wLength);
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
            uint8_t st[2] = { 0U, 0U };
            xfer_ep0_start_in(st, 2U, wLength);
            break;
        }
        case 0x01U: /* CLEAR_FEATURE */
        case 0x03U: /* SET_FEATURE */
            if ((bmReqType & 0x1FU) == 0x02U && wValue == 0U) {
                uint8_t ep = (uint8_t)(wIndex & 0x8FU);
                NRF_USBD->EPSTALL = (bRequest == 0x01U) ? (uint32_t)ep : (0x100UL | ep);
            }
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;
        case 0x05U: /* SET_ADDRESS: hardware handles automatically */
            break;
        case 0x06U: { /* GET_DESCRIPTOR */
            uint8_t dtype = (uint8_t)(wValue >> 8);
            uint8_t didx  = (uint8_t)(wValue & 0xFFU);
            if (dtype == XFER_USB_DESC_DEVICE) {
                xfer_ep0_start_in(s_xfer_dev_desc, sizeof(s_xfer_dev_desc), wLength);
            } else if (dtype == XFER_USB_DESC_CONFIG) {
                xfer_ep0_start_in(s_xfer_cfg_desc, sizeof(s_xfer_cfg_desc), wLength);
            } else if (dtype == XFER_USB_DESC_BOS) {
                xfer_ep0_start_in(s_xfer_bos_desc, sizeof(s_xfer_bos_desc), wLength);
            } else if (dtype == XFER_USB_DESC_STRING) {
                uint8_t tmp[96];
                if (didx == 0U) {
                    xfer_ep0_start_in(s_xfer_str0, sizeof(s_xfer_str0), wLength);
                } else if (didx == 1U) {
                    xfer_ep0_start_in(tmp, xfer_build_utf16("dub+special", tmp, sizeof(tmp)), wLength);
                } else if (didx == 2U) {
                    xfer_ep0_start_in(tmp, xfer_build_utf16("dub+special SP-1 Transfer", tmp, sizeof(tmp)), wLength);
                } else if (didx == 3U) {
                    xfer_ep0_start_in(tmp, xfer_build_utf16(s_xfer_serial, tmp, sizeof(tmp)), wLength);
                } else {
                    NRF_USBD->TASKS_EP0STALL = 1UL;
                }
            } else {
                NRF_USBD->TASKS_EP0STALL = 1UL;
            }
            break;
        }
        case 0x08U: { /* GET_CONFIGURATION */
            uint8_t cfg = s_xfer_cfg_val;
            xfer_ep0_start_in(&cfg, 1U, wLength);
            break;
        }
        case 0x09U: /* SET_CONFIGURATION */
            s_xfer_cfg_val = (uint8_t)(wValue & 0xFFU);
            if (s_xfer_cfg_val == 1U) {
                NRF_USBD->EPINEN  = (1UL << 0) | (1UL << XFER_EP_BULK_IDX);
                NRF_USBD->EPOUTEN = (1UL << 0) | (1UL << XFER_EP_BULK_IDX);
                NRF_USBD->DTOGGLE = (1UL << 8) | XFER_EP_BULK_IDX;
                NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | XFER_EP_BULK_IDX;
                s_xfer_ep3_in_busy = false;
                s_xfer_ep3_in_pending = false;
                s_xfer_ep3_out_pending = false;
                s_xfer_rx_head = s_xfer_rx_tail = 0U;
                s_xfer_configured = true;
                NRF_USBD->SIZE_EPOUT[XFER_EP_BULK_IDX] = 0UL;
            } else {
                s_xfer_configured = false;
                s_xfer_ep3_in_busy = false;
                s_xfer_ep3_in_pending = false;
                s_xfer_ep3_out_pending = false;
                s_xfer_dma_mask = 0UL;
                *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                NRF_USBD->EPINEN  = (1UL << 0);
                NRF_USBD->EPOUTEN = (1UL << 0);
            }
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;
        case 0x0AU: { /* GET_INTERFACE */
            uint8_t alt = 0U;
            xfer_ep0_start_in(&alt, 1U, wLength);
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

void hal_usbd_transfer_irq_handler(void) {
    if (NRF_USBD->EVENTS_USBRESET != 0UL) {
        NRF_USBD->EVENTS_USBRESET = 0UL;
        NRF_USBD->LOWPOWER = 0UL;
        s_xfer_configured = false;
        s_xfer_cfg_val = 0U;
        s_xfer_ep0_in_pending = false;
        s_xfer_ep0_rem = 0U;
        s_xfer_ep0_need_zlp = false;
        s_xfer_ep3_in_busy = false;
        s_xfer_ep3_in_pending = false;
        s_xfer_ep3_out_pending = false;
        s_xfer_rx_head = s_xfer_rx_tail = 0U;
        s_xfer_dma_mask = 0UL;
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
        xfer_handle_ep0_setup();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        xfer_dma_end(XFER_DMA_EP0IN);
        xfer_pump_dma();
    }

    if (NRF_USBD->EVENTS_EP0DATADONE != 0UL) {
        NRF_USBD->EVENTS_EP0DATADONE = 0UL;
        uint16_t sent = (s_xfer_ep0_rem > 64U) ? 64U : s_xfer_ep0_rem;
        s_xfer_ep0_off = (uint16_t)(s_xfer_ep0_off + sent);
        s_xfer_ep0_rem = (uint16_t)(s_xfer_ep0_rem - sent);
        if (s_xfer_ep0_rem > 0U) {
            s_xfer_ep0_in_len = (s_xfer_ep0_rem > 64U) ? 64U : s_xfer_ep0_rem;
            s_xfer_ep0_in_pending = true;
            xfer_pump_dma();
        } else if (s_xfer_ep0_need_zlp) {
            s_xfer_ep0_need_zlp = false;
            s_xfer_ep0_off = 0U;
            s_xfer_ep0_in_len = 0U;
            s_xfer_ep0_in_pending = true;
            xfer_pump_dma();
        } else {
            NRF_USBD->TASKS_EP0STATUS = 1UL;
        }
    }

    if (NRF_USBD->EVENTS_ENDEPIN[XFER_EP_BULK_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[XFER_EP_BULK_IDX] = 0UL;
        xfer_dma_end(XFER_DMA_EP3IN);
        xfer_pump_dma();
    }

    if (NRF_USBD->EVENTS_EPDATA != 0UL) {
        NRF_USBD->EVENTS_EPDATA = 0UL;
        uint32_t st = NRF_USBD->EPDATASTATUS;
        NRF_USBD->EPDATASTATUS = st;
        if ((st & (1UL << XFER_EP_BULK_IDX)) != 0UL) {
            s_xfer_ep3_in_busy = false;
        }
        if ((st & (1UL << (16U + XFER_EP_BULK_IDX))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[XFER_EP_BULK_IDX];
            if (sz > sizeof(s_xfer_ep3_rx_dma)) sz = sizeof(s_xfer_ep3_rx_dma);
            if (sz > 0U) {
                s_xfer_ep3_out_sz = (uint16_t)sz;
                s_xfer_ep3_out_pending = true;
            } else {
                NRF_USBD->SIZE_EPOUT[XFER_EP_BULK_IDX] = 0UL;
            }
        }
        xfer_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[XFER_EP_BULK_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[XFER_EP_BULK_IDX] = 0UL;
        xfer_dma_end(XFER_DMA_EP3OUT);
        uint32_t amt = NRF_USBD->EPOUT[XFER_EP_BULK_IDX].AMOUNT;
        uint16_t h = s_xfer_rx_head;
        for (uint32_t i = 0U; i < amt; i++) {
            s_xfer_rx_ring[h] = s_xfer_ep3_rx_dma[i];
            h = (uint16_t)((h + 1U) & (XFER_RX_RING_CAP - 1U));
        }
        s_xfer_rx_head = h;
        NRF_USBD->SIZE_EPOUT[XFER_EP_BULK_IDX] = 0UL;
        xfer_pump_dma();
    }
}

static void xfer_usbd_power_up(void) {
    if ((NRF_CLOCK->HFCLKSTAT & ((1UL << 16) | 1UL)) != ((1UL << 16) | 1UL)) {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_HFCLKSTART = 1UL;
        for (uint32_t g = 200000UL; NRF_CLOCK->EVENTS_HFCLKSTARTED == 0UL && g > 0UL; g--) {}
    }

    NRF_USBD->USBPULLUP = 0UL;
    NRF_USBD->INTENCLR = 0xFFFFFFFFUL;
    NRF_USBD->ENABLE = 0UL;
    bsp_delay_ms(40U); /* clean host SE0 disconnect before re-enum as bcdDevice 0x0102 */

    xfer_errata_171_187_pre();
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk | USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->ENABLE = 1UL;

    uint32_t guard = 500000UL;
    while ((NRF_USBD->EVENTCAUSE & USBD_EVENTCAUSE_READY_Msk) == 0UL && --guard > 0UL) {}
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk;
    xfer_errata_171_187_post();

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
        (1UL << (2U + XFER_EP_BULK_IDX))  | /* ENDEPIN[3] */
        (1UL << 10) | /* EP0DATADONE */
        (1UL << (12U + XFER_EP_BULK_IDX)) | /* ENDEPOUT[3] */
        (1UL << 22) | /* USBEVENT */
        (1UL << 23) | /* EP0SETUP */
        (1UL << 24);  /* EPDATA */

    NVIC_SetPriority(USBD_IRQn, 3U);
    NVIC_ClearPendingIRQ(USBD_IRQn);
    NVIC_EnableIRQ(USBD_IRQn);
    NRF_USBD->USBPULLUP = 1UL;
}

static bool xfer_poll_fn_power_off(bool *fn_seen_released, bool *fn_holding, uint32_t *fn_press_ms, uint32_t *held_ms_out) {
    bool pressed = !bsp_gpio_read(SP1_PIN_BTN_FN); /* Active-LOW */
    if (!pressed) {
        *fn_seen_released = true;
        *fn_holding = false;
        if (held_ms_out) *held_ms_out = 0U;
        return false;
    }
    if (!*fn_seen_released) {
        if (held_ms_out) *held_ms_out = 0U;
        return false;
    }
    uint32_t now = bsp_millis();
    if (!*fn_holding) {
        *fn_holding = true;
        *fn_press_ms = now;
        if (held_ms_out) *held_ms_out = 0U;
        return false;
    }
    uint32_t held = (uint32_t)(now - *fn_press_ms);
    if (held_ms_out) *held_ms_out = held;
    return held >= 3000U;
}

static bool s_xfer_fn_seen_released = false;
static bool s_xfer_fn_holding = false;
static uint32_t s_xfer_fn_press_ms = 0U;

static void xfer_apply_power_chase(uint8_t leds[SP1_LED_COUNT], uint32_t held_ms) {
    /* Matches M1–M4 apply_fn_poweroff_warning / led_views_compute_power_chase without linking led_views.c (SMOKE=1 safe). */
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

static bool xfer_check_vbus_disconnect(void) {
    if ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        s_xfer_configured = false;
        s_xfer_ep3_in_busy = false;
        s_xfer_ep3_in_pending = false;
        s_xfer_ep3_out_pending = false;
        __set_PRIMASK(pm);
        return true;
    }
    return false;
}

static bool xfer_read_exact(uint8_t *dst, size_t len, volatile bool *exit_flag, volatile bool *pwr_off_flag) {
    size_t got = 0U;
    while (got < len && !(*exit_flag) && !(*pwr_off_flag)) {
        bsp_wdt_feed();
        uint32_t held_ms = 0U;
        if (xfer_poll_fn_power_off(&s_xfer_fn_seen_released, &s_xfer_fn_holding, &s_xfer_fn_press_ms, &held_ms)) {
            *pwr_off_flag = true;
            break;
        }
        if (s_xfer_fn_holding && held_ms >= 350U) {
            uint8_t leds[SP1_LED_COUNT];
            memset(leds, 0, sizeof(leds));
            xfer_apply_power_chase(leds, held_ms);
            hal_leds_set_all(leds);
        }
        if (xfer_check_vbus_disconnect()) {
            break;
        }
        uint16_t avail = xfer_rx_count();
        if (avail == 0U) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            xfer_pump_dma();
            __set_PRIMASK(pm);
            bsp_delay_ms(1U);
            continue;
        }
        size_t take = len - got;
        if (take > avail) take = avail;
        uint16_t t = s_xfer_rx_tail;
        for (size_t i = 0U; i < take; i++) {
            dst[got + i] = s_xfer_rx_ring[t];
            t = (uint16_t)((t + 1U) & (XFER_RX_RING_CAP - 1U));
        }
        s_xfer_rx_tail = t;
        got += take;
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        xfer_pump_dma();
        __set_PRIMASK(pm);
    }
    return got == len;
}

static void xfer_write_all(const uint8_t *src, size_t len, bool send_zlp, volatile bool *pwr_off_flag) {
    size_t off = 0U;
    while (off < len || send_zlp) {
        bsp_wdt_feed();
        uint32_t held_ms = 0U;
        if (xfer_poll_fn_power_off(&s_xfer_fn_seen_released, &s_xfer_fn_holding, &s_xfer_fn_press_ms, &held_ms)) {
            if (pwr_off_flag) *pwr_off_flag = true;
            return;
        }
        if (s_xfer_fn_holding && held_ms >= 350U) {
            uint8_t leds[SP1_LED_COUNT];
            memset(leds, 0, sizeof(leds));
            xfer_apply_power_chase(leds, held_ms);
            hal_leds_set_all(leds);
        }
        if (xfer_check_vbus_disconnect() || !s_xfer_configured) return;
        size_t chunk = len - off;
        if (chunk > 64U) chunk = 64U;
        if (chunk == 0U && !send_zlp) break;
        if (chunk == 0U) send_zlp = false;

        /* Wait until EP3 IN is free (bounded 2000 ms, VBUS unplug guard, and •• 3 s power-off) */
        uint32_t wait_t0 = bsp_millis();
        while (s_xfer_ep3_in_busy || s_xfer_ep3_in_pending) {
            bsp_wdt_feed();
            if (xfer_poll_fn_power_off(&s_xfer_fn_seen_released, &s_xfer_fn_holding, &s_xfer_fn_press_ms, &held_ms)) {
                if (pwr_off_flag) *pwr_off_flag = true;
                return;
            }
            if (s_xfer_fn_holding && held_ms >= 350U) {
                uint8_t leds[SP1_LED_COUNT];
                memset(leds, 0, sizeof(leds));
                xfer_apply_power_chase(leds, held_ms);
                hal_leds_set_all(leds);
            }
            if (xfer_check_vbus_disconnect() || !s_xfer_configured) return;
            if ((uint32_t)(bsp_millis() - wait_t0) >= 2000U) {
                uint32_t pm = __get_PRIMASK();
                __disable_irq();
                s_xfer_ep3_in_busy = false;
                s_xfer_ep3_in_pending = false;
                __set_PRIMASK(pm);
                return;
            }
            bsp_delay_ms(1U);
        }
        if (chunk > 0U) {
            memcpy(s_xfer_ep3_tx_dma, src + off, chunk);
            off += chunk;
        }
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        s_xfer_ep3_in_len = (uint16_t)chunk;
        s_xfer_ep3_in_pending = true;
        xfer_pump_dma();
        __set_PRIMASK(pm);
        if (off == len && !send_zlp) break;
    }
}

void hal_usbd_transfer_run(uint8_t *staging_16k, size_t staging_cap) {
    r1tx_state_t st;
    r1tx_init(&st, staging_16k, staging_cap);

    /* Ensure I2S DMA is strictly disabled before touching shared s_mode.xfer staging */
    if (NRF_I2S->ENABLE != 0UL) {
        NRF_I2S->TASKS_STOP = 1UL;
        NRF_I2S->ENABLE = 0UL;
    }

    s_xfer_configured = false;
    s_xfer_cfg_val = 0U;
    s_xfer_dma_mask = 0UL;
    s_xfer_rx_head = s_xfer_rx_tail = 0U;
    s_xfer_ep3_in_busy = false;
    s_xfer_ep3_in_pending = false;
    s_xfer_ep3_out_pending = false;
    s_xfer_fn_seen_released = bsp_gpio_read(SP1_PIN_BTN_FN);
    s_xfer_fn_holding = false;
    s_xfer_fn_press_ms = 0U;
    s_xfer_active = true;
    xfer_format_serial();
    xfer_usbd_power_up();

    uint8_t small_req[64];
    uint8_t rsp_hdr_buf[R1TX_HDR_BYTES + 24U];
    uint32_t pulse = 0U;
    uint8_t leds[SP1_LED_COUNT];
    volatile bool pwr_off_requested = false;

    /* Keep eMMC write cache OFF by default (benchmark uncached CMD25 first on hardware). */
    while (!st.exit_requested && !pwr_off_requested) {
        bsp_wdt_feed();
        uint32_t held_ms = 0U;
        if (xfer_poll_fn_power_off(&s_xfer_fn_seen_released, &s_xfer_fn_holding, &s_xfer_fn_press_ms, &held_ms)) {
            pwr_off_requested = true;
            break;
        }
        (void)xfer_check_vbus_disconnect();
        /* Subtle pulsing Track LED indicator while in Transfer Mode (+ M1–M4 power-off chase after 350 ms) */
        pulse = (pulse + 1U) & 0xFFU;
        memset(leds, 0, sizeof(leds));
        uint8_t br = (uint8_t)((pulse < 128U) ? (pulse * 2U) : ((255U - pulse) * 2U));
        leds[SP1_LED_TRACK_1] = s_xfer_configured ? br : (uint8_t)(br >> 2);
        leds[SP1_LED_TRACK_4] = s_xfer_configured ? (uint8_t)(255U - br) : 0U;
        if (s_xfer_fn_holding && held_ms >= 350U) {
            xfer_apply_power_chase(leds, held_ms);
        }
        hal_leds_set_all(leds);

        if (xfer_rx_count() < R1TX_HDR_BYTES) {
            uint32_t pm = __get_PRIMASK();
            __disable_irq();
            xfer_pump_dma();
            __set_PRIMASK(pm);
            bsp_delay_ms(2U);
            continue;
        }

        r1tx_frame_hdr_t req_hdr;
        if (!xfer_read_exact((uint8_t *)&req_hdr, R1TX_HDR_BYTES, &st.exit_requested, &pwr_off_requested)) {
            break;
        }

        const uint8_t *req_payload = NULL;
        bool oversize = false;
        if (req_hdr.payload_len > 0U) {
            uint8_t *dst = NULL;
            if (req_hdr.cmd == R1TX_CMD_WRITE_SUPERBLOCK && req_hdr.payload_len <= staging_cap) {
                dst = staging_16k;
            } else if (req_hdr.cmd == R1TX_CMD_WRITE_DATA && st.write_active &&
                       req_hdr.payload_len <= (st.write_total_bytes - st.write_received) &&
                       st.write_received + req_hdr.payload_len <= staging_cap) {
                dst = staging_16k + st.write_received;
            } else if (req_hdr.payload_len <= sizeof(small_req)) {
                dst = small_req;
            } else {
                oversize = true;
            }

            if (oversize) {
                uint32_t rem = req_hdr.payload_len;
                while (rem > 0U && !st.exit_requested && !pwr_off_requested) {
                    size_t take = (rem < sizeof(small_req)) ? rem : sizeof(small_req);
                    if (!xfer_read_exact(small_req, take, &st.exit_requested, &pwr_off_requested)) break;
                    rem -= (uint32_t)take;
                }
            } else if (dst) {
                if (!xfer_read_exact(dst, req_hdr.payload_len, &st.exit_requested, &pwr_off_requested)) break;
                req_payload = dst;
            }
        }

        size_t rsp_len = 0U;
        if (oversize) {
            r1tx_frame_hdr_t eh;
            eh.magic = R1TX_MAGIC_U16;
            eh.cmd = R1TX_STATUS_BAD_LEN;
            eh.flags = 0U;
            eh.payload_len = 0U;
            eh.crc32_ieee = 0U;
            memcpy(rsp_hdr_buf, &eh, R1TX_HDR_BYTES);
            rsp_len = R1TX_HDR_BYTES;
            xfer_write_all(rsp_hdr_buf, rsp_len, (rsp_len % 64U) == 0U, &pwr_off_requested);
        } else if (req_hdr.cmd == R1TX_CMD_READ_SECTOR8K) {
            /* Stream 12 B header + 8,192 B staging payload directly without duplicating buffer */
            r1tx_frame_hdr_t rh;
            memset(&rh, 0, sizeof(rh));
            rh.magic = R1TX_MAGIC_U16;
            if (req_hdr.magic != R1TX_MAGIC_U16) {
                rh.cmd = R1TX_STATUS_BAD_MAGIC;
            } else if (req_hdr.payload_len != 4U || !req_payload) {
                rh.cmd = R1TX_STATUS_BAD_LEN;
            } else {
#ifndef DUBSPECIAL_SMOKE
                if (r1_crc32_ieee(req_payload, 4U) != req_hdr.crc32_ieee) {
                    rh.cmd = R1TX_STATUS_BAD_CRC;
                } else
#endif
                {
                    uint32_t sec8k = (uint32_t)req_payload[0] | ((uint32_t)req_payload[1] << 8) |
                                     ((uint32_t)req_payload[2] << 16) | ((uint32_t)req_payload[3] << 24);
                    uint32_t lba = sec8k * HAL_EMMC_BLOCKS_PER_8K;
                    const hal_emmc_info_t *ei = hal_emmc_info();
                    if (lba + HAL_EMMC_BLOCKS_PER_8K > ei->total_blocks_512) {
                        rh.cmd = R1TX_STATUS_BAD_RANGE;
                    } else if (!staging_16k || staging_cap < HAL_EMMC_STOCK_SECTOR_SIZE ||
                               !hal_emmc_read_blocks(lba, HAL_EMMC_BLOCKS_PER_8K, staging_16k)) {
                        rh.cmd = R1TX_STATUS_IO_ERR;
                    } else {
                        rh.cmd = R1TX_STATUS_OK;
                        rh.payload_len = HAL_EMMC_STOCK_SECTOR_SIZE;
#ifndef DUBSPECIAL_SMOKE
                        rh.crc32_ieee = r1_crc32_ieee(staging_16k, HAL_EMMC_STOCK_SECTOR_SIZE);
#endif
                    }
                }
            }
            memcpy(rsp_hdr_buf, &rh, R1TX_HDR_BYTES);
            if (rh.payload_len > 0U) {
                xfer_write_all(rsp_hdr_buf, R1TX_HDR_BYTES, false, &pwr_off_requested);
                if (!pwr_off_requested && s_xfer_configured) {
                    xfer_write_all(staging_16k, rh.payload_len,
                                   ((R1TX_HDR_BYTES + rh.payload_len) % 64U) == 0U, &pwr_off_requested);
                }
            } else {
                xfer_write_all(rsp_hdr_buf, R1TX_HDR_BYTES, false, &pwr_off_requested);
            }
        } else {
            rsp_len = r1tx_handle_command(&st, &req_hdr, req_payload, rsp_hdr_buf, sizeof(rsp_hdr_buf));
            if (rsp_len > 0U) {
                xfer_write_all(rsp_hdr_buf, rsp_len, (rsp_len % 64U) == 0U, &pwr_off_requested);
            }
            /* Drain EP3 IN ACK completely before dropping USBPULLUP on EXIT_TRANSFER */
            if (st.exit_requested && !pwr_off_requested && s_xfer_configured) {
                uint32_t t_drain = bsp_millis();
                while ((s_xfer_ep3_in_busy || s_xfer_ep3_in_pending) &&
                       !xfer_check_vbus_disconnect() &&
                       s_xfer_configured &&
                       (uint32_t)(bsp_millis() - t_drain) < 500U) {
                    bsp_wdt_feed();
                    uint32_t d_held = 0U;
                    if (xfer_poll_fn_power_off(&s_xfer_fn_seen_released, &s_xfer_fn_holding, &s_xfer_fn_press_ms, &d_held)) {
                        pwr_off_requested = true;
                        break;
                    }
                    if (s_xfer_fn_holding && d_held >= 350U) {
                        memset(leds, 0, sizeof(leds));
                        xfer_apply_power_chase(leds, d_held);
                        hal_leds_set_all(leds);
                    }
                    bsp_delay_ms(1U);
                }
                if (!pwr_off_requested) {
                    bsp_delay_ms(20U);
                }
            }
        }
    }

    (void)hal_emmc_flush_cache();
    hal_emmc_deinit();
    NRF_USBD->USBPULLUP = 0UL;
    s_xfer_active = false;
    hal_leds_off();
    bsp_delay_ms(20U);
    if (pwr_off_requested) {
        bsp_system_off();
    }
    NVIC_SystemReset();
}

#else /* DUBSPECIAL_HOST_TEST */

void hal_usbd_transfer_run(uint8_t *staging_16k, size_t staging_cap) {
    (void)staging_16k;
    (void)staging_cap;
    s_xfer_active = false;
}

#endif
