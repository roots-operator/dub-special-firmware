/*
 * dub+special SP-1 Class-Compliant USB-MIDI 1.0 HAL (nRF52840 USBD)
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_usbd_midi1.h"
#include "hal_diag.h"
#include "hal_usbd_msc.h"
#include "hal_usbd_uac1.h"
#include "sp1_live_state.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

#define USBD_EP_MIDI_OUT 1U
#define USBD_EP_MIDI_IN  1U
#define USBD_EP_HID_IDX  2U
#define USBD_TX_RING_CAP 64U
#define USBD_RX_RING_CAP 64U

/* Standard USB Requests */
#define USB_REQ_GET_STATUS        0x00U
#define USB_REQ_CLEAR_FEATURE     0x01U
#define USB_REQ_SET_FEATURE       0x03U
#define USB_REQ_SET_ADDRESS       0x05U
#define USB_REQ_GET_DESCRIPTOR    0x06U
#define USB_REQ_GET_CONFIGURATION 0x08U
#define USB_REQ_SET_CONFIGURATION 0x09U
#define USB_REQ_GET_INTERFACE     0x0AU
#define USB_REQ_SET_INTERFACE     0x0BU

#define USB_DESC_DEVICE           0x01U
#define USB_DESC_CONFIGURATION    0x02U
#define USB_DESC_STRING           0x03U
#define USB_DESC_HID              0x21U
#define USB_DESC_HID_REPORT       0x22U

#define HID_REQ_GET_REPORT        0x01U
#define HID_REQ_SET_REPORT        0x09U
#define HID_REQ_SET_IDLE          0x0AU
#define HID_REQ_SET_PROTOCOL      0x0BU

typedef struct {
    uint8_t pkts[USBD_TX_RING_CAP][4];
    volatile uint16_t head;
    volatile uint16_t tail;
} usbd_pkt_ring_t;

static usbd_pkt_ring_t s_tx_ring;
static usbd_pkt_ring_t s_rx_ring;

static hal_usbd_unit_t s_unit = HAL_USBD_UNIT_B;
static volatile bool s_configured = false;
#ifndef DUBSPECIAL_HOST_TEST
static volatile uint8_t s_config_val = 0U;
static volatile bool s_ep1_in_busy = false;
static volatile bool s_usbd_enabled = false;
#endif

static char s_serial_str[20] = "0000000000000000";

#ifdef DUBSPECIAL_HOST_TEST
static uint32_t s_host_dev_id[2] = { 0x11223344UL, 0x55667788UL };
#endif

static void format_device_serial(void) {
    static const char hex[] = "0123456789ABCDEF";
#ifndef DUBSPECIAL_HOST_TEST
    uint32_t hi = NRF_FICR->DEVICEID[1];
    uint32_t lo = NRF_FICR->DEVICEID[0];
#else
    uint32_t hi = s_host_dev_id[1];
    uint32_t lo = s_host_dev_id[0];
#endif
    for (int i = 0; i < 8; i++) {
        s_serial_str[i]     = hex[(hi >> ((7 - i) * 4)) & 0xFU];
        s_serial_str[8 + i] = hex[(lo >> ((7 - i) * 4)) & 0xFU];
    }
    s_serial_str[16] = '\0';
}

static bool ring_push(usbd_pkt_ring_t *r, const uint8_t pkt4[4]) {
    uint16_t next = (uint16_t)((r->head + 1U) % USBD_TX_RING_CAP);
    if (next == r->tail) {
        return false;
    }
    memcpy(r->pkts[r->head], pkt4, 4U);
    r->head = next;
    return true;
}

static bool ring_pop(usbd_pkt_ring_t *r, uint8_t pkt4[4]) {
    if (r->head == r->tail) {
        return false;
    }
    memcpy(pkt4, r->pkts[r->tail], 4U);
    r->tail = (uint16_t)((r->tail + 1U) % USBD_TX_RING_CAP);
    return true;
}

static bool pack_midi1_packet(const uint8_t *msg, size_t len, uint8_t pkt4[4]) {
    if (!msg || len == 0U || len > 3U) {
        return false;
    }
    uint8_t s = msg[0];
    uint8_t cin = 0U;
    pkt4[1] = s;
    pkt4[2] = (len > 1U) ? msg[1] : 0U;
    pkt4[3] = (len > 2U) ? msg[2] : 0U;

    if (s >= 0xF8U) {
        cin = 0x0FU; /* Single-byte Real-Time */
        pkt4[2] = 0U;
        pkt4[3] = 0U;
    } else if (s >= 0x80U && s <= 0xEFU) {
        cin = (uint8_t)(s >> 4); /* 0x8..0xE match USB-MIDI CINs directly! */
    } else if (s == 0xF1U || s == 0xF3U) {
        cin = 0x02U; /* 2-byte System Common */
    } else if (s == 0xF2U) {
        cin = 0x03U; /* 3-byte System Common */
    } else if (s == 0xF6U) {
        cin = 0x05U; /* 1-byte System Common */
    } else {
        return false;
    }
    pkt4[0] = cin; /* Cable 0 | CIN */
    return true;
}

size_t hal_usbd_midi1_unpack_packet(const uint8_t pkt4[4], uint8_t msg_out[3]) {
    if (!pkt4 || !msg_out) {
        return 0U;
    }
    uint8_t cin = pkt4[0] & 0x0FU;
    size_t len = 0U;
    switch (cin) {
        case 0x5U:
        case 0xFU:
            len = 1U;
            break;
        case 0x2U:
        case 0x6U:
        case 0xCU:
        case 0xDU:
            len = 2U;
            break;
        case 0x3U:
        case 0x4U:
        case 0x7U:
        case 0x8U:
        case 0x9U:
        case 0xAU:
        case 0xBU:
        case 0xEU:
            len = 3U;
            break;
        default:
            len = 0U;
            break;
    }
    for (size_t i = 0; i < len; i++) {
        msg_out[i] = pkt4[1U + i];
    }
    return len;
}

/* =========================================================================
 * Composite USB-MIDI 1.0 + Vendor WebHID Descriptors
 * ========================================================================= */
static uint8_t s_dev_desc[18] = {
    18,                 /* bLength */
    USB_DESC_DEVICE,    /* bDescriptorType */
    0x00, 0x02,         /* bcdUSB 2.00 */
    0xEF,               /* bDeviceClass (Misc - IAD) */
    0x02,               /* bDeviceSubClass (Common) */
    0x01,               /* bDeviceProtocol (IAD) */
    64,                 /* bMaxPacketSize0 */
    0x09, 0x12,         /* idVendor  0x1209 */
    0x51, 0x53,         /* idProduct 0x5351 (updated dynamically) */
    0x00, 0x01,         /* bcdDevice 1.00 */
    1,                  /* iManufacturer */
    2,                  /* iProduct */
    3,                  /* iSerialNumber */
    1                   /* bNumConfigurations */
};

/* Configuration Descriptor (141 bytes total):
 * IAD: IF0..IF1 (Audio/MIDI)
 * IF0: Audio Control (9B + 9B = 18B)
 * IF1: MIDIStreaming (74B)
 * IF2: Vendor WebHID (0xFF00): INT IN 0x82 (32B) + INT OUT 0x02 (32B) (32B)
 * Total = 9 + 8 + 18 + 74 + 32 = 141 bytes */
#define MIDI1_CFG_HID_DESC_OFF 118U
static const uint8_t s_cfg_desc[141] = {
    /* Configuration Descriptor (9) */
    9, 0x02, 141, 0, 3, 1, 0, 0x80, 250, /* 500 mA bus-powered */

    /* Interface Association Descriptor for IF0 + IF1 Audio/MIDI (8) */
    8, 0x0B, 0, 2, 0x01, 0x01, 0x00, 0,

    /* Interface 0: Audio Control (9) */
    9, 0x04, 0, 0, 0, 0x01, 0x01, 0x00, 0,
    /* Class-Specific AC Interface Header (9) */
    9, 0x24, 0x01, 0x00, 0x01, 9, 0, 1, 1,

    /* Interface 1: MIDIStreaming (9) */
    9, 0x04, 1, 0, 2, 0x01, 0x03, 0x00, 0,
    /* Class-Specific MS Interface Header (7) */
    7, 0x24, 0x01, 0x00, 0x01, 65, 0,

    /* MIDI IN Jack 1 (Embedded) (6) */
    6, 0x24, 0x02, 0x01, 1, 0,
    /* MIDI IN Jack 2 (External) (6) */
    6, 0x24, 0x02, 0x02, 2, 0,
    /* MIDI OUT Jack 3 (Embedded, sourced from External IN 2) (9) */
    9, 0x24, 0x03, 0x01, 3, 1, 2, 1, 0,
    /* MIDI OUT Jack 4 (External, sourced from Embedded IN 1) (9) */
    9, 0x24, 0x03, 0x02, 4, 1, 1, 1, 0,

    /* Standard Bulk OUT Endpoint 0x01 (9) */
    9, 0x05, 0x01, 0x02, 64, 0, 0, 0, 0,
    /* Class-Specific MS Bulk OUT Endpoint (5) */
    5, 0x25, 0x01, 1, 1,

    /* Standard Bulk IN Endpoint 0x81 (9) */
    9, 0x05, 0x81, 0x02, 64, 0, 0, 0, 0,
    /* Class-Specific MS Bulk IN Endpoint (5) */
    5, 0x25, 0x01, 1, 3,

    /* Interface 2: Vendor WebHID Telemetry & Control (9) */
    9, 0x04, 2, 0, 2, 0x03, 0x00, 0x00, 0,
    /* HID Class Descriptor (9) */
    9, 0x21, 0x11, 0x01, 0x00, 1, 0x22, SP1_HID_REPORT_DESC_BYTES, 0x00,
    /* Interrupt IN Endpoint 0x82 (7, 32 B @ 16 ms) */
    7, 0x05, HAL_USBD_MIDI1_EP_HID_IN, 0x03, HAL_USBD_MIDI1_HID_PKT_BYTES, 0x00, 16,
    /* Interrupt OUT Endpoint 0x02 (7, 32 B @ 16 ms) */
    7, 0x05, HAL_USBD_MIDI1_EP_HID_OUT, 0x03, HAL_USBD_MIDI1_HID_PKT_BYTES, 0x00, 16
};

#ifndef DUBSPECIAL_HOST_TEST
static const uint8_t s_str0_lang[4] = { 4, USB_DESC_STRING, 0x09, 0x04 }; /* en-US */
#endif

static void update_device_descriptor_ids(void) {
    uint16_t pid = (s_unit == HAL_USBD_UNIT_A) ? HAL_USBD_UNIT_A_PID : HAL_USBD_UNIT_B_PID;
    s_dev_desc[8]  = (uint8_t)(HAL_USBD_DEV_VID & 0xFFU);
    s_dev_desc[9]  = (uint8_t)(HAL_USBD_DEV_VID >> 8);
    s_dev_desc[10] = (uint8_t)(pid & 0xFFU);
    s_dev_desc[11] = (uint8_t)(pid >> 8);
}

#ifndef DUBSPECIAL_HOST_TEST

static uint8_t s_ep0_tx_buf[192] __attribute__((aligned(4)));
static uint8_t s_ep0_rx_buf[36]  __attribute__((aligned(4)));
static uint8_t s_ep1_tx_buf[64]  __attribute__((aligned(4)));
static uint8_t s_ep1_rx_buf[64]  __attribute__((aligned(4)));
static uint8_t s_hid_in_stage[HAL_USBD_MIDI1_HID_PKT_BYTES] __attribute__((aligned(4)));
static uint8_t s_hid_in_dma[HAL_USBD_MIDI1_HID_PKT_BYTES]   __attribute__((aligned(4)));
static uint8_t s_hid_out_dma[HAL_USBD_MIDI1_HID_PKT_BYTES]  __attribute__((aligned(4)));
static uint16_t s_ep0_tx_rem = 0U;
static uint16_t s_ep0_tx_off = 0U;
static bool s_ep0_tx_need_zlp = false;
static uint8_t s_ep0_rx_req = 0U;
static uint16_t s_ep0_rx_len = 0U;
static volatile bool s_ep0_in_pending = false;
static volatile uint16_t s_ep0_in_pending_len = 0U;
static volatile bool s_ep0_out_pending = false;
static volatile bool s_ep1_out_pending = false;
static volatile uint16_t s_ep1_out_pending_sz = 0U;
static volatile bool s_hid_in_busy = false;
static volatile bool s_hid_in_dirty = false;
static volatile bool s_hid_out_pending = false;
static volatile uint16_t s_hid_out_pending_sz = 0U;

/* Nordic nRF52840 Errata 171/187/199 helpers */
static inline void errata_171_187_pre_enable(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000003UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

static inline void errata_171_187_post_ready(void) {
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000000UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
}

#define USBD_DMA_BIT_EP0IN   (1UL << 0)
#define USBD_DMA_BIT_EP0OUT  (1UL << 1)
#define USBD_DMA_BIT_EP1IN   (1UL << 2)
#define USBD_DMA_BIT_EP1OUT  (1UL << 3)
#define USBD_DMA_BIT_HID_IN  (1UL << 4)
#define USBD_DMA_BIT_HID_OUT (1UL << 5)
static volatile uint32_t s_active_dma_mask = 0UL;

static inline void errata_199_dma_begin(uint32_t ep_bit) {
    s_active_dma_mask |= ep_bit;
    *(volatile uint32_t *)0x40027C1CUL = 0x00000082UL;
}

static inline void errata_199_dma_end(uint32_t ep_bit) {
    s_active_dma_mask &= ~ep_bit;
    if (s_active_dma_mask == 0UL) {
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }
}

static size_t build_utf16_string_desc(const char *ascii, uint8_t *dst, size_t max_len) {
    size_t slen = strlen(ascii);
    size_t b_len = 2U + slen * 2U;
    if (b_len > max_len) {
        b_len = max_len;
        slen = (b_len - 2U) / 2U;
    }
    dst[0] = (uint8_t)b_len;
    dst[1] = USB_DESC_STRING;
    for (size_t i = 0; i < slen; i++) {
        dst[2U + i * 2U] = (uint8_t)ascii[i];
        dst[3U + i * 2U] = 0x00U;
    }
    return b_len;
}

/* Strict EasyDMA serializer (nRF52840 PS 6.35.10 & Errata 199):
 * priority EP1OUT > EP1IN > EP0IN > EP0OUT > HID_IN > HID_OUT */
static void midi1_pump_dma(void) {
    if (s_active_dma_mask != 0UL) {
        return;
    }
    if (s_ep1_out_pending && s_configured) {
        uint16_t sz = s_ep1_out_pending_sz;
        s_ep1_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_MIDI_OUT] = 0UL;
        errata_199_dma_begin(USBD_DMA_BIT_EP1OUT);
        NRF_USBD->EPOUT[USBD_EP_MIDI_OUT].PTR = (uint32_t)s_ep1_rx_buf;
        NRF_USBD->EPOUT[USBD_EP_MIDI_OUT].MAXCNT = sz;
        NRF_USBD->TASKS_STARTEPOUT[USBD_EP_MIDI_OUT] = 1UL;
    } else if (s_configured && !s_ep1_in_busy && s_tx_ring.head != s_tx_ring.tail) {
        size_t bytes = 0U;
        uint8_t pkt4[4];
        while (bytes + 4U <= sizeof(s_ep1_tx_buf) && ring_pop(&s_tx_ring, pkt4)) {
            memcpy(&s_ep1_tx_buf[bytes], pkt4, 4U);
            bytes += 4U;
        }
        if (bytes > 0U) {
            s_ep1_in_busy = true;
            NRF_USBD->EVENTS_ENDEPIN[USBD_EP_MIDI_IN] = 0UL;
            errata_199_dma_begin(USBD_DMA_BIT_EP1IN);
            NRF_USBD->EPIN[USBD_EP_MIDI_IN].PTR = (uint32_t)s_ep1_tx_buf;
            NRF_USBD->EPIN[USBD_EP_MIDI_IN].MAXCNT = (uint32_t)bytes;
            NRF_USBD->TASKS_STARTEPIN[USBD_EP_MIDI_IN] = 1UL;
        }
    } else if (s_ep0_in_pending) {
        uint16_t chunk = s_ep0_in_pending_len;
        s_ep0_in_pending = false;
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        errata_199_dma_begin(USBD_DMA_BIT_EP0IN);
        NRF_USBD->EPIN[0].PTR = (uint32_t)&s_ep0_tx_buf[s_ep0_tx_off];
        NRF_USBD->EPIN[0].MAXCNT = chunk;
        NRF_USBD->TASKS_STARTEPIN[0] = 1UL;
    } else if (s_ep0_out_pending) {
        s_ep0_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[0] = 0UL;
        errata_199_dma_begin(USBD_DMA_BIT_EP0OUT);
        NRF_USBD->EPOUT[0].PTR = (uint32_t)s_ep0_rx_buf;
        NRF_USBD->EPOUT[0].MAXCNT = s_ep0_rx_len;
        NRF_USBD->TASKS_STARTEPOUT[0] = 1UL;
    } else if (s_hid_in_dirty && !s_hid_in_busy && s_configured) {
        memcpy(s_hid_in_dma, s_hid_in_stage, HAL_USBD_MIDI1_HID_PKT_BYTES);
        s_hid_in_dirty = false;
        s_hid_in_busy = true;
        NRF_USBD->EVENTS_ENDEPIN[USBD_EP_HID_IDX] = 0UL;
        errata_199_dma_begin(USBD_DMA_BIT_HID_IN);
        NRF_USBD->EPIN[USBD_EP_HID_IDX].PTR = (uint32_t)s_hid_in_dma;
        NRF_USBD->EPIN[USBD_EP_HID_IDX].MAXCNT = HAL_USBD_MIDI1_HID_PKT_BYTES;
        NRF_USBD->TASKS_STARTEPIN[USBD_EP_HID_IDX] = 1UL;
    } else if (s_hid_out_pending && s_configured) {
        uint16_t sz = s_hid_out_pending_sz;
        s_hid_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_HID_IDX] = 0UL;
        errata_199_dma_begin(USBD_DMA_BIT_HID_OUT);
        NRF_USBD->EPOUT[USBD_EP_HID_IDX].PTR = (uint32_t)s_hid_out_dma;
        NRF_USBD->EPOUT[USBD_EP_HID_IDX].MAXCNT = sz;
        NRF_USBD->TASKS_STARTEPOUT[USBD_EP_HID_IDX] = 1UL;
    }
}

static void ep0_start_in_transfer(const uint8_t *data, size_t len, uint16_t wLength) {
    size_t total = (len < wLength) ? len : wLength;
    if (total > sizeof(s_ep0_tx_buf)) {
        total = sizeof(s_ep0_tx_buf);
    }
    if (total > 0U && data != NULL) {
        memcpy(s_ep0_tx_buf, data, total);
    }
    s_ep0_tx_off = 0U;
    s_ep0_tx_rem = (uint16_t)total;
    s_ep0_tx_need_zlp = (total > 0U && (total % 64U) == 0U && total < wLength);

    uint16_t chunk = (s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem;
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    s_ep0_in_pending_len = chunk;
    s_ep0_in_pending = true;
    midi1_pump_dma();
}

static void ep1_arm_out(void) {
    NRF_USBD->SIZE_EPOUT[USBD_EP_MIDI_OUT] = 0UL;
}

static void ep1_kick_in(void) {
    midi1_pump_dma();
}

static void handle_ep0_setup(void) {
    s_ep0_in_pending = false;
    s_ep0_out_pending = false;
    uint8_t bmReqType = (uint8_t)NRF_USBD->BMREQUESTTYPE;
    uint8_t bRequest  = (uint8_t)NRF_USBD->BREQUEST;
    uint16_t wValue   = (uint16_t)(NRF_USBD->WVALUEL | (NRF_USBD->WVALUEH << 8));
    uint16_t wIndex   = (uint16_t)(NRF_USBD->WINDEXL | (NRF_USBD->WINDEXH << 8));
    uint16_t wLength  = (uint16_t)(NRF_USBD->WLENGTHL | (NRF_USBD->WLENGTHH << 8));

    if ((bmReqType & 0x60U) == 0x20U && wIndex == 2U) {
        /* HID class requests on IF2 */
        if (bRequest == HID_REQ_SET_IDLE || bRequest == HID_REQ_SET_PROTOCOL) {
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            return;
        }
        if (bRequest == HID_REQ_GET_REPORT) {
            uint8_t rtype = (uint8_t)(wValue >> 8);
            uint8_t pkt[HAL_USBD_MIDI1_HID_PKT_BYTES];
            if (rtype == 0x03U) {
                sp1_live_state_get_feature(pkt);
            } else {
                sp1_live_state_get_live(pkt);
            }
            ep0_start_in_transfer(pkt, HAL_USBD_MIDI1_HID_PKT_BYTES, wLength);
            return;
        }
        if (bRequest == HID_REQ_SET_REPORT && wLength == HAL_USBD_MIDI1_HID_PKT_BYTES) {
            s_ep0_rx_req = HID_REQ_SET_REPORT;
            s_ep0_rx_len = wLength;
            NRF_USBD->EVENTS_EP0DATADONE = 0UL;
            NRF_USBD->TASKS_EP0RCVOUT = 1UL;
            return;
        }
        NRF_USBD->TASKS_EP0STALL = 1UL;
        return;
    }

    if ((bmReqType & 0x60U) == 0x40U) {
        /* Vendor telemetry requests (0xD0..0xD8) */
        uint8_t diag_tmp[128];
        size_t out_len = 0U;
        bool is_in = false;
        if (hal_diag_handle_usb_vendor(bmReqType, bRequest, wValue, wIndex, wLength,
                                       diag_tmp, sizeof(diag_tmp), &out_len, &is_in)) {
            if (is_in) {
                ep0_start_in_transfer(diag_tmp, out_len, wLength);
            } else {
                NRF_USBD->TASKS_EP0STATUS = 1UL;
            }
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
        case USB_REQ_GET_STATUS: {
            uint8_t st[2] = { 0x00U, 0x00U };
            ep0_start_in_transfer(st, 2U, wLength);
            break;
        }
        case USB_REQ_CLEAR_FEATURE:
        case USB_REQ_SET_FEATURE:
            if ((bmReqType & 0x1FU) == 0x02U && wValue == 0U) {
                uint8_t ep = (uint8_t)(wIndex & 0x8FU);
                if (bRequest == USB_REQ_CLEAR_FEATURE) {
                    NRF_USBD->EPSTALL = (uint32_t)(ep & 0x8FU);
                } else {
                    NRF_USBD->EPSTALL = (uint32_t)(0x100U | (ep & 0x8FU));
                }
            }
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;
        case USB_REQ_SET_ADDRESS:
            /* nRF52840 PS 6.35.9: hardware handles USBADDR and status stage automatically;
             * do NOT write TASKS_EP0STATUS here. */
            break;
        case USB_REQ_GET_DESCRIPTOR: {
            uint8_t desc_type = (uint8_t)(wValue >> 8);
            uint8_t desc_idx  = (uint8_t)(wValue & 0xFFU);
            if (desc_type == USB_DESC_DEVICE) {
                update_device_descriptor_ids();
                ep0_start_in_transfer(s_dev_desc, sizeof(s_dev_desc), wLength);
            } else if (desc_type == USB_DESC_CONFIGURATION) {
                ep0_start_in_transfer(s_cfg_desc, sizeof(s_cfg_desc), wLength);
            } else if (desc_type == USB_DESC_HID && wIndex == 2U) {
                ep0_start_in_transfer(&s_cfg_desc[MIDI1_CFG_HID_DESC_OFF], 9U, wLength);
            } else if (desc_type == USB_DESC_HID_REPORT && wIndex == 2U) {
                size_t rlen = 0U;
                const uint8_t *rdesc = sp1_hid_report_desc(&rlen);
                ep0_start_in_transfer(rdesc, rlen, wLength);
            } else if (desc_type == USB_DESC_STRING) {
                uint8_t str_tmp[96];
                size_t slen = 0U;
                if (desc_idx == 0U) {
                    ep0_start_in_transfer(s_str0_lang, sizeof(s_str0_lang), wLength);
                    break;
                } else if (desc_idx == 1U) {
                    slen = build_utf16_string_desc("dub+special", str_tmp, sizeof(str_tmp));
                } else if (desc_idx == 2U) {
                    const char *prod = (s_unit == HAL_USBD_UNIT_A)
                        ? "dub+special SP-1 #1"
                        : "dub+special SP-1 #2";
                    slen = build_utf16_string_desc(prod, str_tmp, sizeof(str_tmp));
                } else if (desc_idx == 3U) {
                    slen = build_utf16_string_desc(s_serial_str, str_tmp, sizeof(str_tmp));
                } else {
                    NRF_USBD->TASKS_EP0STALL = 1UL;
                    break;
                }
                ep0_start_in_transfer(str_tmp, slen, wLength);
            } else {
                NRF_USBD->TASKS_EP0STALL = 1UL;
            }
            break;
        }
        case USB_REQ_GET_CONFIGURATION: {
            uint8_t cfg = s_config_val;
            ep0_start_in_transfer(&cfg, 1U, wLength);
            break;
        }
        case USB_REQ_SET_CONFIGURATION:
            s_config_val = (uint8_t)(wValue & 0xFFU);
            if (s_config_val == 1U) {
                NRF_USBD->EPINEN  = (1UL << 0) | (1UL << USBD_EP_MIDI_IN) | (1UL << USBD_EP_HID_IDX);
                NRF_USBD->EPOUTEN = (1UL << 0) | (1UL << USBD_EP_MIDI_OUT) | (1UL << USBD_EP_HID_IDX);
                NRF_USBD->DTOGGLE = (1UL << 8) | USBD_EP_MIDI_OUT;
                NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | USBD_EP_MIDI_IN;
                NRF_USBD->DTOGGLE = (1UL << 8) | USBD_EP_HID_IDX;
                NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | USBD_EP_HID_IDX;
                s_ep1_in_busy = false;
                s_ep1_out_pending = false;
                s_hid_in_busy = false;
                s_hid_out_pending = false;
                s_configured = true;
                ep1_arm_out();
                NRF_USBD->SIZE_EPOUT[USBD_EP_HID_IDX] = 0UL;
            } else {
                s_configured = false;
                s_ep1_in_busy = false;
                s_ep1_out_pending = false;
                s_hid_in_busy = false;
                s_hid_in_dirty = false;
                s_hid_out_pending = false;
                s_active_dma_mask = 0UL;
                *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                NRF_USBD->EPINEN  = (1UL << 0);
                NRF_USBD->EPOUTEN = (1UL << 0);
            }
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;
        case USB_REQ_GET_INTERFACE: {
            uint8_t alt = 0U;
            ep0_start_in_transfer(&alt, 1U, wLength);
            break;
        }
        case USB_REQ_SET_INTERFACE:
            NRF_USBD->TASKS_EP0STATUS = 1UL;
            break;
        default:
            NRF_USBD->TASKS_EP0STALL = 1UL;
            break;
    }
}

static void usbd_power_up_sequence(void) {
    if (s_usbd_enabled) {
        return;
    }
    if ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
        return;
    }

    /* Ensure HFXO is running on XTAL (bounded wait; never deadlock) */
    if ((NRF_CLOCK->HFCLKSTAT & ((1UL << 16) | 1UL)) != ((1UL << 16) | 1UL)) {
        NRF_CLOCK->EVENTS_HFCLKSTARTED = 0UL;
        NRF_CLOCK->TASKS_HFCLKSTART = 1UL;
        for (uint32_t g = 200000UL; NRF_CLOCK->EVENTS_HFCLKSTARTED == 0UL && g > 0UL; g--) {}
    }

    /* Reset any leftover bootloader USBD state and hold SE0 >= 25 ms so host re-enumerates */
    NRF_USBD->USBPULLUP = 0UL;
    NRF_USBD->INTENCLR = 0xFFFFFFFFUL;
    NRF_USBD->ENABLE = 0UL;
    bsp_delay_ms(25U);

    /* Errata 171 / 187 workaround before USBD enable */
    errata_171_187_pre_enable();
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk | USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->ENABLE = 1UL;

    uint32_t guard = 500000UL;
    while ((NRF_USBD->EVENTCAUSE & USBD_EVENTCAUSE_READY_Msk) == 0UL && --guard > 0UL) {}
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk;
    errata_171_187_post_ready();

    /* Wait for USB regulator OUTPUTRDY before pulling up D+ */
    guard = 500000UL;
    while ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_OUTPUTRDY_Msk) == 0UL && --guard > 0UL) {}

    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->EVENTS_USBRESET = 0UL;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->EVENTS_EP0SETUP = 0UL;
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    NRF_USBD->EVENTS_EPDATA = 0UL;
    NRF_USBD->EVENTS_SOF = 0UL;
    NRF_USBD->EVENTS_ENDISOIN = 0UL;
    NRF_USBD->EVENTS_ENDISOOUT = 0UL;
    for (uint32_t ep = 0U; ep < 8U; ep++) {
        NRF_USBD->EVENTS_ENDEPIN[ep] = 0UL;
        NRF_USBD->EVENTS_ENDEPOUT[ep] = 0UL;
    }
    NRF_USBD->EPINEN  = (1UL << 0);
    NRF_USBD->EPOUTEN = (1UL << 0);
    NRF_USBD->INTENSET =
        (1UL << 0)  | /* USBRESET */
        (1UL << 2)  | /* ENDEPIN[0] */
        (1UL << 3)  | /* ENDEPIN[1] */
        (1UL << 4)  | /* ENDEPIN[2] (WebHID IN) */
        (1UL << 10) | /* EP0DATADONE */
        (1UL << 12) | /* ENDEPOUT[0] */
        (1UL << 13) | /* ENDEPOUT[1] */
        (1UL << 14) | /* ENDEPOUT[2] (WebHID OUT) */
        (1UL << 22) | /* USBEVENT */
        (1UL << 23) | /* EP0SETUP */
        (1UL << 24);  /* EPDATA */

    NVIC_SetPriority(USBD_IRQn, 3U);
    NVIC_ClearPendingIRQ(USBD_IRQn);
    NVIC_EnableIRQ(USBD_IRQn);

    NRF_USBD->USBPULLUP = 1UL;
    s_usbd_enabled = true;
}

void hal_usbd_midi1_irq_handler(void) {
    if (NRF_USBD->EVENTS_USBRESET != 0UL) {
        NRF_USBD->EVENTS_USBRESET = 0UL;
        NRF_USBD->LOWPOWER = 0UL;
        s_configured = false;
        s_config_val = 0U;
        s_ep1_in_busy = false;
        s_ep1_out_pending = false;
        s_ep0_in_pending = false;
        s_ep0_out_pending = false;
        s_ep0_rx_req = 0U;
        s_ep0_rx_len = 0U;
        s_hid_in_busy = false;
        s_hid_in_dirty = false;
        s_hid_out_pending = false;
        s_ep0_tx_rem = 0U;
        s_ep0_tx_need_zlp = false;
        s_active_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
        NRF_USBD->EPINEN  = (1UL << 0);
        NRF_USBD->EPOUTEN = (1UL << 0);
    }

    if (NRF_USBD->EVENTS_USBEVENT != 0UL) {
        NRF_USBD->EVENTS_USBEVENT = 0UL;
        uint32_t cause = NRF_USBD->EVENTCAUSE;
        NRF_USBD->EVENTCAUSE = cause;
        /* Keep LOWPOWER=0 so USB never locks in suspend before host USBRESET */
        if ((cause & (USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk)) != 0UL) {
            NRF_USBD->LOWPOWER = 0UL;
        }
    }

    if (NRF_USBD->EVENTS_EP0SETUP != 0UL) {
        NRF_USBD->EVENTS_EP0SETUP = 0UL;
        handle_ep0_setup();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_EP0IN);
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[0] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_EP0OUT);
        if (s_ep0_rx_req == HID_REQ_SET_REPORT) {
            if (s_ep0_rx_len == HAL_USBD_MIDI1_HID_PKT_BYTES) {
                (void)sp1_ctrl_queue_push(s_ep0_rx_buf);
            }
            s_ep0_rx_req = 0U;
            s_ep0_rx_len = 0U;
            NRF_USBD->TASKS_EP0STATUS = 1UL;
        }
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_EP0DATADONE != 0UL) {
        NRF_USBD->EVENTS_EP0DATADONE = 0UL;
        if (s_ep0_rx_req == HID_REQ_SET_REPORT) {
            s_ep0_out_pending = true;
            midi1_pump_dma();
        } else {
            uint16_t sent = (uint16_t)((s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem);
            s_ep0_tx_off += sent;
            s_ep0_tx_rem -= sent;
            if (s_ep0_tx_rem > 0U) {
                uint16_t next = (s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem;
                s_ep0_in_pending_len = next;
                s_ep0_in_pending = true;
                midi1_pump_dma();
            } else if (s_ep0_tx_need_zlp) {
                s_ep0_tx_need_zlp = false;
                s_ep0_tx_off = 0U;
                s_ep0_in_pending_len = 0U;
                s_ep0_in_pending = true;
                midi1_pump_dma();
            } else {
                NRF_USBD->TASKS_EP0STATUS = 1UL;
            }
        }
    }

    if (NRF_USBD->EVENTS_ENDEPIN[USBD_EP_MIDI_IN] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[USBD_EP_MIDI_IN] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_EP1IN);
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[USBD_EP_HID_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[USBD_EP_HID_IDX] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_HID_IN);
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_EPDATA != 0UL) {
        NRF_USBD->EVENTS_EPDATA = 0UL;
        uint32_t status = NRF_USBD->EPDATASTATUS;
        NRF_USBD->EPDATASTATUS = status;
        if ((status & (1UL << USBD_EP_MIDI_IN)) != 0UL) {
            s_ep1_in_busy = false;
        }
        if ((status & (1UL << USBD_EP_HID_IDX)) != 0UL) {
            s_hid_in_busy = false;
        }
        if ((status & (1UL << (16U + USBD_EP_MIDI_OUT))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[USBD_EP_MIDI_OUT];
            if (sz > sizeof(s_ep1_rx_buf)) {
                sz = sizeof(s_ep1_rx_buf);
            }
            if (sz >= 4U) {
                s_ep1_out_pending_sz = (uint16_t)sz;
                s_ep1_out_pending = true;
            } else {
                ep1_arm_out();
            }
        }
        if ((status & (1UL << (16U + USBD_EP_HID_IDX))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[USBD_EP_HID_IDX];
            if (sz >= HAL_USBD_MIDI1_HID_PKT_BYTES) {
                s_hid_out_pending_sz = HAL_USBD_MIDI1_HID_PKT_BYTES;
                s_hid_out_pending = true;
            } else {
                NRF_USBD->SIZE_EPOUT[USBD_EP_HID_IDX] = 0UL;
            }
        }
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_MIDI_OUT] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_MIDI_OUT] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_EP1OUT);
        uint32_t amt = NRF_USBD->EPOUT[USBD_EP_MIDI_OUT].AMOUNT;
        for (uint32_t i = 0; i + 4U <= amt; i += 4U) {
            (void)ring_push(&s_rx_ring, &s_ep1_rx_buf[i]);
        }
        ep1_arm_out();
        midi1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_HID_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[USBD_EP_HID_IDX] = 0UL;
        errata_199_dma_end(USBD_DMA_BIT_HID_OUT);
        if (NRF_USBD->EPOUT[USBD_EP_HID_IDX].AMOUNT == HAL_USBD_MIDI1_HID_PKT_BYTES) {
            (void)sp1_ctrl_queue_push(s_hid_out_dma);
        }
        NRF_USBD->SIZE_EPOUT[USBD_EP_HID_IDX] = 0UL;
        midi1_pump_dma();
    }
}

void USBD_IRQHandler(void) {
    if (hal_usbd_msc_is_active()) {
        hal_usbd_msc_irq_handler();
    } else if (hal_usbd_uac1_is_active()) {
        hal_usbd_uac1_irq_handler();
    } else {
        hal_usbd_midi1_irq_handler();
    }
}

void hal_usbd_midi1_init(hal_usbd_unit_t unit) {
    hal_usbd_uac1_deactivate();
    s_unit = unit;
    s_configured = false;
    s_config_val = 0U;
    s_ep1_in_busy = false;
    s_ep1_out_pending = false;
    s_ep0_in_pending = false;
    s_ep0_out_pending = false;
    s_hid_in_busy = false;
    s_hid_in_dirty = false;
    s_hid_out_pending = false;
    s_usbd_enabled = false;
    s_active_dma_mask = 0UL;
    s_tx_ring.head = s_tx_ring.tail = 0U;
    s_rx_ring.head = s_rx_ring.tail = 0U;
    format_device_serial();
    update_device_descriptor_ids();
    usbd_power_up_sequence();
}

void hal_usbd_midi1_set_unit(hal_usbd_unit_t unit) {
    if (s_unit == unit && s_usbd_enabled) {
        return;
    }
    s_unit = unit;
    update_device_descriptor_ids();
    if (s_usbd_enabled) {
        /* Clean disconnect + 80 ms SE0 so Windows/macOS/Android hubs reliably re-enumerate */
        NRF_USBD->USBPULLUP = 0UL;
        s_configured = false;
        s_config_val = 0U;
        s_ep1_in_busy = false;
        s_ep1_out_pending = false;
        s_ep0_in_pending = false;
        s_ep0_out_pending = false;
        s_hid_in_busy = false;
        s_hid_in_dirty = false;
        s_hid_out_pending = false;
        s_active_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
        s_tx_ring.head = s_tx_ring.tail = 0U;
        s_rx_ring.head = s_rx_ring.tail = 0U;
        bsp_delay_ms(80U);
        NRF_USBD->USBPULLUP = 1UL;
    }
}

void hal_usbd_midi1_poll(void) {
    if (hal_usbd_uac1_is_active()) {
        return;
    }
    bool vbus = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0UL;
    if (vbus && !s_usbd_enabled) {
        usbd_power_up_sequence();
    } else if (!vbus && s_usbd_enabled) {
        NRF_USBD->USBPULLUP = 0UL;
        NRF_USBD->ENABLE = 0UL;
        s_usbd_enabled = false;
        s_configured = false;
        s_ep1_in_busy = false;
        s_ep1_out_pending = false;
        s_ep0_in_pending = false;
        s_ep0_out_pending = false;
        s_hid_in_busy = false;
        s_hid_in_dirty = false;
        s_hid_out_pending = false;
        s_active_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }
    if (s_configured) {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        midi1_pump_dma();
        __set_PRIMASK(pm);
    }
}

bool hal_usbd_midi1_hid_send(const uint8_t pkt32[HAL_USBD_MIDI1_HID_PKT_BYTES]) {
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_hid_send(pkt32);
    }
    if (!pkt32 || !s_configured) {
        return false;
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    memcpy(s_hid_in_stage, pkt32, HAL_USBD_MIDI1_HID_PKT_BYTES);
    s_hid_in_dirty = true;
    midi1_pump_dma();
    __set_PRIMASK(pm);
    return true;
}

bool hal_usbd_midi1_is_vbus_present(void) {
    return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0UL;
}

bool hal_usbd_midi1_send_packet(const uint8_t pkt4[4]) {
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_midi_send_packet(pkt4);
    }
    if (!s_configured || !pkt4) {
        return false;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool ok = ring_push(&s_tx_ring, pkt4);
    if (ok) {
        ep1_kick_in();
    }
    __set_PRIMASK(primask);
    return ok;
}

#else /* DUBSPECIAL_HOST_TEST */

static uint8_t s_host_midi_hid_in_buf[HAL_USBD_MIDI1_HID_PKT_BYTES];
static bool s_host_midi_hid_in_valid = false;

void hal_usbd_midi1_init(hal_usbd_unit_t unit) {
    hal_usbd_uac1_deactivate();
    s_unit = unit;
    s_configured = true;
    s_tx_ring.head = s_tx_ring.tail = 0U;
    s_rx_ring.head = s_rx_ring.tail = 0U;
    s_host_midi_hid_in_valid = false;
    memset(s_host_midi_hid_in_buf, 0, sizeof(s_host_midi_hid_in_buf));
    format_device_serial();
    update_device_descriptor_ids();
}

void hal_usbd_midi1_set_unit(hal_usbd_unit_t unit) {
    s_unit = unit;
    update_device_descriptor_ids();
}

void hal_usbd_midi1_poll(void) {}

bool hal_usbd_midi1_is_vbus_present(void) {
    return true;
}

bool hal_usbd_midi1_send_packet(const uint8_t pkt4[4]) {
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_midi_send_packet(pkt4);
    }
    if (!s_configured || !pkt4) {
        return false;
    }
    return ring_push(&s_tx_ring, pkt4);
}

void hal_usbd_midi1_host_set_configured(bool configured) {
    s_configured = configured;
}

void hal_usbd_midi1_host_set_device_id(uint32_t id_hi, uint32_t id_lo) {
    s_host_dev_id[1] = id_hi;
    s_host_dev_id[0] = id_lo;
    format_device_serial();
}

bool hal_usbd_midi1_host_pop_tx(uint8_t pkt4_out[4]) {
    if (!pkt4_out) return false;
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_host_pop_midi_tx(pkt4_out);
    }
    return ring_pop(&s_tx_ring, pkt4_out);
}

bool hal_usbd_midi1_host_push_rx(const uint8_t pkt4[4]) {
    if (!pkt4) return false;
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_host_push_midi_rx(pkt4);
    }
    return ring_push(&s_rx_ring, pkt4);
}

bool hal_usbd_midi1_hid_send(const uint8_t pkt32[HAL_USBD_MIDI1_HID_PKT_BYTES]) {
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_hid_send(pkt32);
    }
    if (!pkt32 || !s_configured) {
        return false;
    }
    memcpy(s_host_midi_hid_in_buf, pkt32, HAL_USBD_MIDI1_HID_PKT_BYTES);
    s_host_midi_hid_in_valid = true;
    return true;
}

bool hal_usbd_midi1_host_pop_hid_in(uint8_t out32[HAL_USBD_MIDI1_HID_PKT_BYTES]) {
    if (!out32 || !s_host_midi_hid_in_valid) {
        return false;
    }
    memcpy(out32, s_host_midi_hid_in_buf, HAL_USBD_MIDI1_HID_PKT_BYTES);
    s_host_midi_hid_in_valid = false;
    return true;
}

bool hal_usbd_midi1_host_push_hid_out(const uint8_t in32[HAL_USBD_MIDI1_HID_PKT_BYTES]) {
    return sp1_ctrl_queue_push(in32);
}

#endif /* DUBSPECIAL_HOST_TEST */

hal_usbd_unit_t hal_usbd_midi1_get_unit(void) {
    return s_unit;
}

void hal_usbd_midi1_get_identity(hal_usbd_identity_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->vid = HAL_USBD_DEV_VID;
    out->pid = (s_unit == HAL_USBD_UNIT_A) ? HAL_USBD_UNIT_A_PID : HAL_USBD_UNIT_B_PID;
    memcpy(out->manufacturer, "dub+special", 12U);
    const char *prod = (s_unit == HAL_USBD_UNIT_A) ? "dub+special SP-1 #1" : "dub+special SP-1 #2";
    memcpy(out->product, prod, strlen(prod) + 1U);
    memcpy(out->serial, s_serial_str, strlen(s_serial_str) + 1U);
}

const uint8_t *hal_usbd_midi1_device_desc(size_t *out_len) {
    update_device_descriptor_ids();
    if (out_len) *out_len = sizeof(s_dev_desc);
    return s_dev_desc;
}

const uint8_t *hal_usbd_midi1_config_desc(size_t *out_len) {
    if (out_len) *out_len = sizeof(s_cfg_desc);
    return s_cfg_desc;
}

const uint8_t *hal_usbd_midi1_hid_report_desc(size_t *out_len) {
    return sp1_hid_report_desc(out_len);
}

bool hal_usbd_midi1_is_configured(void) {
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_midi_is_active();
    }
    return s_configured;
}

bool hal_usbd_midi1_send_msg(const uint8_t *msg, size_t len) {
    uint8_t pkt4[4];
    if (!pack_midi1_packet(msg, len, pkt4)) {
        return false;
    }
    return hal_usbd_midi1_send_packet(pkt4);
}

bool hal_usbd_midi1_poll_rx(uint8_t pkt4_out[4]) {
    if (!pkt4_out) {
        return false;
    }
    if (hal_usbd_uac1_is_active()) {
        return hal_usbd_uac1_midi_poll_rx(pkt4_out);
    }
#ifndef DUBSPECIAL_HOST_TEST
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool ok = ring_pop(&s_rx_ring, pkt4_out);
    __set_PRIMASK(primask);
    return ok;
#else
    return ring_pop(&s_rx_ring, pkt4_out);
#endif
}
