/*
 * (   (  ( dub+special )  )   ) — Class-Compliant USB Audio Class 1.0 (UAC1) HAL
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_usbd_uac1.h"
#include "hal_diag.h"
#include "sp1_live_state.h"
#include "../bsp/bsp_sp1.h"
#include "../dsp/soft_clip.h"

#include <math.h>
#include <string.h>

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

#define UAC1_EP_MIDI_IDX          1U
#define UAC1_EP_HID_IDX           2U
#define UAC1_MIDI_RING_CAP        64U

/* UAC1 Class-Specific Requests */
#define UAC1_REQ_SET_CUR          0x01U
#define UAC1_REQ_GET_CUR          0x81U
#define UAC1_REQ_GET_MIN          0x82U
#define UAC1_REQ_GET_MAX          0x83U
#define UAC1_REQ_GET_RES          0x84U

#define UAC1_FU_MUTE_CONTROL      0x01U
#define UAC1_FU_VOLUME_CONTROL    0x02U

#define UAC1_RING_MASK            (HAL_USBD_UAC1_RING_FRAMES - 1U)
#define UAC1_CAP_RING_MASK        (HAL_USBD_UAC1_CAP_RING_FRAMES - 1U)
#define UAC1_MAX_ISO_PKT_BYTES    200U /* up to 50 frames * 2 ch * 2 bytes (headroom for +500 ppm) */

/* Device Descriptor (18 bytes — Composite IAD device, PID updated per profile) */
static uint8_t s_uac1_dev_desc[18] = {
    18U, 0x01U,                 /* bLength, bDescriptorType (Device) */
    0x00U, 0x02U,               /* bcdUSB 2.00 */
    0xEFU, 0x02U, 0x01U,        /* Misc / Common Class / IAD */
    64U,                        /* bMaxPacketSize0 */
    (uint8_t)(HAL_USBD_UAC1_VID & 0xFFU),
    (uint8_t)(HAL_USBD_UAC1_VID >> 8),
    (uint8_t)(HAL_USBD_UAC1_PID & 0xFFU),
    (uint8_t)(HAL_USBD_UAC1_PID >> 8),
    0x00U, 0x01U,               /* bcdDevice 1.00 */
    1U, 2U, 3U,                 /* iManufacturer, iProduct, iSerialNumber */
    1U                          /* bNumConfigurations */
};

/* Profile 0 Configuration Descriptor (159 bytes total — M1 Playback + 10.14 FB + WebHID):
 * IAD: IF0..IF1 (Audio)
 * IF0: AudioControl (IT1 -> FU2 -> OT3)
 * IF1 Alt 0: AudioStreaming zero-bandwidth
 * IF1 Alt 1: 48 kHz, 2-ch, 16-bit PCM Async ISOOUT (0x08) + Feedback ISOIN (0x88)
 * IF2: Vendor WebHID (0xFF00): INT IN (0x82, 32 B) + INT OUT (0x02, 32 B)
 */
#define UAC1_CFG_HID_DESC_OFF 136U
static const uint8_t s_uac1_cfg_desc[159] = {
    /* Configuration Descriptor (9 B) */
    9U, 0x02U, 159U, 0x00U, 3U, 1U, 0U, 0x80U, 250U,

    /* Interface Association Descriptor for IF0 + IF1 Audio (8 B) */
    8U, 0x0BU, 0U, 2U, 0x01U, 0x01U, 0x00U, 0U,

    /* IF0: Standard AudioControl Interface (9 B) */
    9U, 0x04U, 0U, 0U, 0U, 0x01U, 0x01U, 0x00U, 0U,

    /* Class-Specific AC Interface Header (9 B, wTotalLength = 40) */
    9U, 0x24U, 0x01U, 0x00U, 0x01U, 40U, 0x00U, 1U, 1U,

    /* Input Terminal ID=1: USB Streaming Stereo (12 B) */
    12U, 0x24U, 0x02U, 0x01U, 0x01U, 0x01U, 0x00U, 2U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Feature Unit ID=2: Mute + Volume on master channel (10 B) */
    10U, 0x24U, 0x06U, 0x02U, 0x01U, 1U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Output Terminal ID=3: Speaker / Line Out (9 B) */
    9U, 0x24U, 0x03U, 0x03U, 0x01U, 0x03U, 0x00U, 0x02U, 0x00U,

    /* IF1 Alt 0: AudioStreaming zero-bandwidth (9 B) */
    9U, 0x04U, 1U, 0U, 0U, 0x01U, 0x02U, 0x00U, 0U,

    /* IF1 Alt 1: AudioStreaming operational (9 B, 2 endpoints) */
    9U, 0x04U, 1U, 1U, 2U, 0x01U, 0x02U, 0x00U, 0U,

    /* Class-Specific AS General Interface (7 B) */
    7U, 0x24U, 0x01U, 0x01U, 1U, 0x01U, 0x00U,

    /* Class-Specific AS Format Type I: 2 ch, 2-byte subframe, 16-bit, 48000 Hz (11 B) */
    11U, 0x24U, 0x02U, 0x01U, 2U, 2U, 16U, 1U, 0x80U, 0xBBU, 0x00U,

    /* Standard Isochronous OUT Endpoint 0x08 (9 B, Async, max 200 B, sync EP 0x88) */
    9U, 0x05U, HAL_USBD_UAC1_EP_ISO_OUT, 0x05U,
    (uint8_t)(UAC1_MAX_ISO_PKT_BYTES & 0xFFU),
    (uint8_t)(UAC1_MAX_ISO_PKT_BYTES >> 8),
    1U, 0U, HAL_USBD_UAC1_EP_ISO_IN_FB,

    /* Class-Specific AS Isochronous Audio Data Endpoint (7 B) */
    7U, 0x25U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,

    /* Standard Isochronous IN Feedback Endpoint 0x88 (9 B, 3 bytes 10.14) */
    9U, 0x05U, HAL_USBD_UAC1_EP_ISO_IN_FB, 0x11U, 3U, 0U, 1U, 2U, 0U,

    /* IF2: Vendor WebHID Telemetry & Control (9 B) */
    9U, 0x04U, 2U, 0U, 2U, 0x03U, 0x00U, 0x00U, 0U,

    /* HID Class Descriptor (9 B, Report Desc = 29 B) */
    9U, 0x21U, 0x11U, 0x01U, 0x00U, 1U, 0x22U, SP1_HID_REPORT_DESC_BYTES, 0x00U,

    /* Interrupt IN Endpoint 0x82 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_IN, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U,

    /* Interrupt OUT Endpoint 0x02 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_OUT, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U
};

/* Profile 1 Configuration Descriptor (240 bytes total — M2 Composite UAC1 Capture + MIDI + WebHID):
 * IAD #1: IF0..IF1 (Audio Capture: IT1 Mic -> OT2 USB Streaming, ISOIN 0x88 max 196 B)
 * IAD #2: IF2..IF3 (AudioControl + MIDIStreaming, Bulk EP1 0x01/0x81)
 * IF4:    Vendor WebHID (0xFF00): INT IN (0x82, 32 B) + INT OUT (0x02, 32 B)
 */
#define UAC1_CAP_MIDI_HID_DESC_OFF 217U
static const uint8_t s_uac1_cfg_capture_midi[240] = {
    /* Configuration Descriptor (9 B) */
    9U, 0x02U, 240U, 0x00U, 5U, 1U, 0U, 0x80U, 250U,

    /* IAD #1 for IF0 + IF1 Audio Capture (8 B) */
    8U, 0x0BU, 0U, 2U, 0x01U, 0x01U, 0x00U, 0U,

    /* IF0: Standard AudioControl Interface (9 B) */
    9U, 0x04U, 0U, 0U, 0U, 0x01U, 0x01U, 0x00U, 0U,

    /* Class-Specific AC Interface Header (9 B, wTotalLength = 30) */
    9U, 0x24U, 0x01U, 0x00U, 0x01U, 30U, 0x00U, 1U, 1U,

    /* Input Terminal ID=1: Capture Stereo (0x0201) (12 B) */
    12U, 0x24U, 0x02U, 0x01U, 0x01U, 0x02U, 0x00U, 2U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Output Terminal ID=2: USB Streaming (0x0101), source=1 (9 B) */
    9U, 0x24U, 0x03U, 0x02U, 0x01U, 0x01U, 0x00U, 0x01U, 0x00U,

    /* IF1 Alt 0: AudioStreaming IN zero-bandwidth (9 B) */
    9U, 0x04U, 1U, 0U, 0U, 0x01U, 0x02U, 0x00U, 0U,

    /* IF1 Alt 1: AudioStreaming IN operational (9 B, 1 endpoint) */
    9U, 0x04U, 1U, 1U, 1U, 0x01U, 0x02U, 0x00U, 0U,

    /* Class-Specific AS General Interface (bTerminalLink = 2) (7 B) */
    7U, 0x24U, 0x01U, 0x02U, 1U, 0x01U, 0x00U,

    /* Class-Specific AS Format Type I: 2 ch, 2-byte subframe, 16-bit, 48000 Hz (11 B) */
    11U, 0x24U, 0x02U, 0x01U, 2U, 2U, 16U, 1U, 0x80U, 0xBBU, 0x00U,

    /* Standard Isochronous IN Endpoint 0x88 (9 B, Async, max 196 B) */
    9U, 0x05U, HAL_USBD_UAC1_EP_ISO_IN_FB, 0x05U,
    (uint8_t)(HAL_USBD_UAC1_CAP_MAX_PKT_BYTES & 0xFFU),
    (uint8_t)(HAL_USBD_UAC1_CAP_MAX_PKT_BYTES >> 8),
    1U, 0U, 0U,

    /* Class-Specific AS Isochronous Audio Data Endpoint (7 B) */
    7U, 0x25U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,

    /* IAD #2 for IF2 + IF3 Audio/MIDI (8 B) */
    8U, 0x0BU, 2U, 2U, 0x01U, 0x01U, 0x00U, 0U,

    /* IF2: Standard AudioControl Interface for MIDI (9 B) */
    9U, 0x04U, 2U, 0U, 0U, 0x01U, 0x01U, 0x00U, 0U,

    /* Class-Specific AC Interface Header for MIDI (9 B, baInterfaceNr=3) */
    9U, 0x24U, 0x01U, 0x00U, 0x01U, 9U, 0x00U, 1U, 3U,

    /* IF3: Standard MIDIStreaming Interface (9 B, 2 endpoints) */
    9U, 0x04U, 3U, 0U, 2U, 0x01U, 0x03U, 0x00U, 0U,

    /* Class-Specific MS Interface Header (7 B, wTotalLength = 65) */
    7U, 0x24U, 0x01U, 0x00U, 0x01U, 65U, 0x00U,

    /* MIDI IN Jack 1 (Embedded) (6 B) */
    6U, 0x24U, 0x02U, 0x01U, 1U, 0U,
    /* MIDI IN Jack 2 (External) (6 B) */
    6U, 0x24U, 0x02U, 0x02U, 2U, 0U,
    /* MIDI OUT Jack 3 (Embedded) (9 B) */
    9U, 0x24U, 0x03U, 0x01U, 3U, 1U, 2U, 1U, 0U,
    /* MIDI OUT Jack 4 (External) (9 B) */
    9U, 0x24U, 0x03U, 0x02U, 4U, 1U, 1U, 1U, 0U,

    /* Standard Bulk OUT Endpoint 0x01 (9 B) */
    9U, 0x05U, HAL_USBD_UAC1_EP_MIDI_OUT, 0x02U, 64U, 0U, 0U, 0U, 0U,
    /* Class-Specific MS Bulk OUT Endpoint (5 B) */
    5U, 0x25U, 0x01U, 1U, 1U,

    /* Standard Bulk IN Endpoint 0x81 (9 B) */
    9U, 0x05U, HAL_USBD_UAC1_EP_MIDI_IN, 0x02U, 64U, 0U, 0U, 0U, 0U,
    /* Class-Specific MS Bulk IN Endpoint (5 B) */
    5U, 0x25U, 0x01U, 1U, 3U,

    /* IF4: Vendor WebHID Telemetry & Control (9 B) */
    9U, 0x04U, 4U, 0U, 2U, 0x03U, 0x00U, 0x00U, 0U,

    /* HID Class Descriptor (9 B, Report Desc = 29 B) */
    9U, 0x21U, 0x11U, 0x01U, 0x00U, 1U, 0x22U, SP1_HID_REPORT_DESC_BYTES, 0x00U,

    /* Interrupt IN Endpoint 0x82 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_IN, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U,

    /* Interrupt OUT Endpoint 0x02 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_OUT, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U
};

/* Profile 2 Configuration Descriptor (224 bytes total — M3 Bidirectional Adaptive UAC1 + WebHID):
 * IAD: IF0..IF2 (Audio)
 * IF0: AudioControl (Playback IT1->FU2->OT3 + Capture IT4->OT5)
 * IF1 Alt 0/1: AudioStreaming OUT (Adaptive ISOOUT 0x08, bmAttributes=0x09, max 200 B)
 * IF2 Alt 0/1: AudioStreaming IN (Async ISOIN 0x88, bmAttributes=0x05, max 196 B)
 * IF3: Vendor WebHID (0xFF00): INT IN (0x82, 32 B) + INT OUT (0x02, 32 B)
 */
#define UAC1_BIDIR_HID_DESC_OFF 201U
static const uint8_t s_uac1_cfg_bidir_adaptive[224] = {
    /* Configuration Descriptor (9 B) */
    9U, 0x02U, 224U, 0x00U, 4U, 1U, 0U, 0x80U, 250U,

    /* Interface Association Descriptor for IF0..IF2 Audio (8 B) */
    8U, 0x0BU, 0U, 3U, 0x01U, 0x01U, 0x00U, 0U,

    /* IF0: Standard AudioControl Interface (9 B) */
    9U, 0x04U, 0U, 0U, 0U, 0x01U, 0x01U, 0x00U, 0U,

    /* Class-Specific AC Interface Header (10 B, wTotalLength = 62, 2 AS IFs: 1, 2) */
    10U, 0x24U, 0x01U, 0x00U, 0x01U, 62U, 0x00U, 2U, 1U, 2U,

    /* Input Terminal ID=1: Playback USB Streaming Stereo (12 B) */
    12U, 0x24U, 0x02U, 0x01U, 0x01U, 0x01U, 0x00U, 2U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Feature Unit ID=2: Mute + Volume on master channel (10 B) */
    10U, 0x24U, 0x06U, 0x02U, 0x01U, 1U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Output Terminal ID=3: Speaker / Line Out (9 B) */
    9U, 0x24U, 0x03U, 0x03U, 0x01U, 0x03U, 0x00U, 0x02U, 0x00U,

    /* Input Terminal ID=4: Capture Stereo (0x0201) (12 B) */
    12U, 0x24U, 0x02U, 0x04U, 0x01U, 0x02U, 0x00U, 2U, 0x03U, 0x00U, 0x00U, 0x00U,

    /* Output Terminal ID=5: Capture USB Streaming (0x0101), source=4 (9 B) */
    9U, 0x24U, 0x03U, 0x05U, 0x01U, 0x01U, 0x00U, 0x04U, 0x00U,

    /* IF1 Alt 0: AudioStreaming OUT zero-bandwidth (9 B) */
    9U, 0x04U, 1U, 0U, 0U, 0x01U, 0x02U, 0x00U, 0U,

    /* IF1 Alt 1: AudioStreaming OUT operational (9 B, 1 endpoint) */
    9U, 0x04U, 1U, 1U, 1U, 0x01U, 0x02U, 0x00U, 0U,

    /* Class-Specific AS General Interface (bTerminalLink = 1) (7 B) */
    7U, 0x24U, 0x01U, 0x01U, 1U, 0x01U, 0x00U,

    /* Class-Specific AS Format Type I: 2 ch, 2-byte subframe, 16-bit, 48000 Hz (11 B) */
    11U, 0x24U, 0x02U, 0x01U, 2U, 2U, 16U, 1U, 0x80U, 0xBBU, 0x00U,

    /* Standard Isochronous OUT Endpoint 0x08 (9 B, Adaptive 0x09, max 200 B) */
    9U, 0x05U, HAL_USBD_UAC1_EP_ISO_OUT, 0x09U,
    (uint8_t)(UAC1_MAX_ISO_PKT_BYTES & 0xFFU),
    (uint8_t)(UAC1_MAX_ISO_PKT_BYTES >> 8),
    1U, 0U, 0U,

    /* Class-Specific AS Isochronous Audio Data Endpoint (7 B) */
    7U, 0x25U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,

    /* IF2 Alt 0: AudioStreaming IN zero-bandwidth (9 B) */
    9U, 0x04U, 2U, 0U, 0U, 0x01U, 0x02U, 0x00U, 0U,

    /* IF2 Alt 1: AudioStreaming IN operational (9 B, 1 endpoint) */
    9U, 0x04U, 2U, 1U, 1U, 0x01U, 0x02U, 0x00U, 0U,

    /* Class-Specific AS General Interface (bTerminalLink = 5) (7 B) */
    7U, 0x24U, 0x01U, 0x05U, 1U, 0x01U, 0x00U,

    /* Class-Specific AS Format Type I: 2 ch, 2-byte subframe, 16-bit, 48000 Hz (11 B) */
    11U, 0x24U, 0x02U, 0x01U, 2U, 2U, 16U, 1U, 0x80U, 0xBBU, 0x00U,

    /* Standard Isochronous IN Endpoint 0x88 (9 B, Async 0x05, max 196 B) */
    9U, 0x05U, HAL_USBD_UAC1_EP_ISO_IN_FB, 0x05U,
    (uint8_t)(HAL_USBD_UAC1_CAP_MAX_PKT_BYTES & 0xFFU),
    (uint8_t)(HAL_USBD_UAC1_CAP_MAX_PKT_BYTES >> 8),
    1U, 0U, 0U,

    /* Class-Specific AS Isochronous Audio Data Endpoint (7 B) */
    7U, 0x25U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U,

    /* IF3: Vendor WebHID Telemetry & Control (9 B) */
    9U, 0x04U, 3U, 0U, 2U, 0x03U, 0x00U, 0x00U, 0U,

    /* HID Class Descriptor (9 B, Report Desc = 29 B) */
    9U, 0x21U, 0x11U, 0x01U, 0x00U, 1U, 0x22U, SP1_HID_REPORT_DESC_BYTES, 0x00U,

    /* Interrupt IN Endpoint 0x82 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_IN, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U,

    /* Interrupt OUT Endpoint 0x02 (7 B, 32 B @ 16 ms) */
    7U, 0x05U, HAL_USBD_UAC1_EP_HID_OUT, 0x03U, HAL_USBD_UAC1_HID_PKT_BYTES, 0x00U, 16U
};

/* Stereo 16-bit PCM ring buffer (8,192 bytes SRAM total) — strict SPSC */
static int16_t s_ring_l[HAL_USBD_UAC1_RING_FRAMES];
static int16_t s_ring_r[HAL_USBD_UAC1_RING_FRAMES];
static volatile uint32_t s_wr_idx = 0U;
static volatile uint32_t s_rd_idx = 0U;
static volatile uint32_t s_reset_gen = 0U;
static uint32_t s_cons_reset_gen = 0U;
static float s_rd_frac = 0.0f;
static float s_fill_ema = (float)HAL_USBD_UAC1_TARGET_FILL;
static float s_rate_integ = 0.0f;
static float s_fb_integ = 0.0f;
static float s_last_rate = 1.0f;
static bool s_locked_1to1 = true;
static float s_fade_gain = 0.0f;
static float s_vol_gain_smooth = 1.584893f; /* +4 dB default */
static float s_last_l = 0.0f;
static float s_last_r = 0.0f;
static bool s_primed = false;

static hal_usbd_uac1_profile_t s_profile = HAL_USBD_UAC1_PROF_PLAYBACK_FB;
static volatile bool s_uac1_active = false;
static volatile bool s_streaming = false;
static volatile bool s_cap_streaming = false;
static volatile bool s_muted = false;
static volatile int16_t s_vol_q8 = 1024; /* +4 dB default in UAC1 1/256 dB units (-20..+6 dB range) */
static volatile uint32_t s_feedback_10_14 = HAL_USBD_UAC1_FB_NOMINAL;

/* Lock-free SPSC capture ring (1024 * 2 int16 = 4,096 bytes SRAM) */
static int16_t s_cap_ring[HAL_USBD_UAC1_CAP_RING_FRAMES * 2U] __attribute__((aligned(4)));
static volatile uint32_t s_cap_wr = 0U;
static volatile uint32_t s_cap_rd = 0U;
static bool s_cap_primed = false;
static float s_cap_fill_ema = (float)HAL_USBD_UAC1_CAP_TARGET_FILL;
static uint8_t s_isoin_tx_buf[HAL_USBD_UAC1_CAP_MAX_PKT_BYTES] __attribute__((aligned(4)));

typedef struct {
    uint8_t pkts[UAC1_MIDI_RING_CAP][4];
    volatile uint16_t head;
    volatile uint16_t tail;
} uac1_midi_ring_t;

static uac1_midi_ring_t s_midi_tx_ring;
static uac1_midi_ring_t s_midi_rx_ring;

static void update_uac1_dev_desc(void) {
    uint16_t pid = HAL_USBD_UAC1_PID;
    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
        pid = HAL_USBD_UAC1_PID_CAPTURE_MIDI;
    } else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) {
        pid = HAL_USBD_UAC1_PID_BIDIR;
    }
    s_uac1_dev_desc[10] = (uint8_t)(pid & 0xFFU);
    s_uac1_dev_desc[11] = (uint8_t)(pid >> 8);
}

static bool midi_ring_push(uac1_midi_ring_t *r, const uint8_t pkt4[4]) {
    uint16_t next = (uint16_t)((r->head + 1U) % UAC1_MIDI_RING_CAP);
    if (next == r->tail) {
        return false;
    }
    memcpy(r->pkts[r->head], pkt4, 4U);
    r->head = next;
    return true;
}

static bool midi_ring_pop(uac1_midi_ring_t *r, uint8_t pkt4[4]) {
    if (r->head == r->tail) {
        return false;
    }
    memcpy(pkt4, r->pkts[r->tail], 4U);
    r->tail = (uint16_t)((r->tail + 1U) % UAC1_MIDI_RING_CAP);
    return true;
}

static inline uint32_t cap_ring_fill_unlocked(void) {
    return (uint32_t)((s_cap_wr - s_cap_rd) & UAC1_CAP_RING_MASK);
}

static void cap_ring_reset(void) {
    /* Consumer-only reset: never touches s_cap_wr so I2S_IRQn producer cannot race */
    s_cap_rd = s_cap_wr;
    s_cap_primed = false;
    s_cap_fill_ema = (float)HAL_USBD_UAC1_CAP_TARGET_FILL;
}

static uint16_t uac1_pack_capture_sof(void) {
    const uint32_t wr = s_cap_wr;
    uint32_t rd = s_cap_rd;
    uint32_t avail = (uint32_t)((wr - rd) & UAC1_CAP_RING_MASK);

    if (!s_cap_primed) {
        if (avail >= 192U) {
            s_cap_primed = true;
            s_cap_fill_ema = (float)avail;
        } else {
            for (uint16_t i = 0U; i < 48U * 4U; i++) {
                s_isoin_tx_buf[i] = 0U;
            }
            return 48U;
        }
    }

    s_cap_fill_ema += ((float)avail - s_cap_fill_ema) * 0.05f;

    uint16_t n_frames = 48U;
    if (avail > 768U || s_cap_fill_ema > (float)(HAL_USBD_UAC1_CAP_TARGET_FILL + 64U)) {
        n_frames = 49U;
    } else if (avail < 128U || s_cap_fill_ema < (float)(HAL_USBD_UAC1_CAP_TARGET_FILL - 64U)) {
        n_frames = 47U;
    }

    uint16_t take = (avail < (uint32_t)n_frames) ? (uint16_t)avail : n_frames;
    uint16_t pos = 0U;
    for (uint16_t i = 0U; i < take; i++) {
        int16_t l = s_cap_ring[rd * 2U + 0U];
        int16_t r = s_cap_ring[rd * 2U + 1U];
        s_isoin_tx_buf[pos + 0U] = (uint8_t)((uint16_t)l & 0xFFU);
        s_isoin_tx_buf[pos + 1U] = (uint8_t)((uint16_t)l >> 8);
        s_isoin_tx_buf[pos + 2U] = (uint8_t)((uint16_t)r & 0xFFU);
        s_isoin_tx_buf[pos + 3U] = (uint8_t)((uint16_t)r >> 8);
        pos += 4U;
        rd = (rd + 1U) & UAC1_CAP_RING_MASK;
    }
    for (uint16_t i = take; i < n_frames; i++) {
        s_isoin_tx_buf[pos + 0U] = 0U;
        s_isoin_tx_buf[pos + 1U] = 0U;
        s_isoin_tx_buf[pos + 2U] = 0U;
        s_isoin_tx_buf[pos + 3U] = 0U;
        pos += 4U;
    }
    s_cap_rd = rd;
    return n_frames;
}

/* 27-entry -20..+6 dB (1 dB step) linear gain LUT (avoids powf in audio loop) */
static const float s_uac1_db_lut[27] = {
    0.100000f, 0.112202f, 0.125893f, 0.141254f, 0.158489f, 0.177828f, 0.199526f,
    0.223872f, 0.251189f, 0.281838f, 0.316228f, 0.354813f, 0.398107f, 0.446684f,
    0.501187f, 0.562341f, 0.630957f, 0.707946f, 0.794328f, 0.891251f, 1.000000f,
    1.122018f, 1.258925f, 1.412538f, 1.584893f, 1.778279f, 1.995262f
};

static inline float uac1_soft_bound(float x) {
    if (x > 0.92f) {
        return 0.92f + 0.08f * fast_softclip_cubic((x - 0.92f) * 1.8f);
    }
    if (x < -0.92f) {
        return -0.92f + 0.08f * fast_softclip_cubic((x + 0.92f) * 1.8f);
    }
    return x;
}

#ifndef DUBSPECIAL_HOST_TEST
static volatile bool s_usbd_enabled = false;
static volatile bool s_configured = false;
static volatile uint8_t s_alt_if1 = 0U;
static volatile uint8_t s_alt_if2 = 0U;
static uint8_t s_iso_out_buf[UAC1_MAX_ISO_PKT_BYTES] __attribute__((aligned(4)));
static uint8_t s_iso_fb_buf[4] __attribute__((aligned(4)));
static uint8_t s_ep0_tx_buf[320] __attribute__((aligned(4)));
static uint8_t s_ep0_rx_buf[36]  __attribute__((aligned(4)));
static uint8_t s_midi_in_dma[64] __attribute__((aligned(4)));
static uint8_t s_midi_out_dma[64] __attribute__((aligned(4)));
static uint8_t s_hid_in_stage[HAL_USBD_UAC1_HID_PKT_BYTES] __attribute__((aligned(4)));
static uint8_t s_hid_in_dma[HAL_USBD_UAC1_HID_PKT_BYTES]   __attribute__((aligned(4)));
static uint8_t s_hid_out_dma[HAL_USBD_UAC1_HID_PKT_BYTES]  __attribute__((aligned(4)));
static uint16_t s_ep0_tx_off = 0U;
static uint16_t s_ep0_tx_rem = 0U;
static bool s_ep0_tx_need_zlp = false;
static uint8_t s_ep0_rx_req = 0U;
static uint8_t s_ep0_rx_cs = 0U;
static uint16_t s_ep0_rx_len = 0U;
static volatile bool s_fb_pending = false;
static volatile bool s_cap_isoin_pending = false;
static uint16_t s_cap_isoin_bytes = 192U;
static volatile bool s_iso_out_pending = false;
static volatile uint16_t s_iso_out_pending_sz = 0U;
static volatile bool s_midi_in_busy = false;
static volatile bool s_midi_out_pending = false;
static volatile uint16_t s_midi_out_pending_sz = 0U;
static volatile bool s_ep0_in_pending = false;
static volatile uint16_t s_ep0_in_pending_len = 0U;
static volatile bool s_ep0_out_pending = false;
static volatile bool s_hid_in_busy = false;
static volatile bool s_hid_in_dirty = false;
static volatile bool s_hid_out_pending = false;
static volatile uint16_t s_hid_out_pending_sz = 0U;
static char s_serial_str[20] = "0000000000000000-FX";
static volatile uint32_t s_uac1_crc_errs = 0U;
static volatile uint32_t s_uac1_pkt_drops = 0U;
static volatile uint32_t s_uac1_overruns = 0U;
static volatile uint32_t s_uac1_underruns = 0U;
static uint32_t s_uac1_log_crc = 0U;
static uint32_t s_uac1_log_drop = 0U;
static uint32_t s_uac1_log_ovr = 0U;
static uint32_t s_uac1_log_und = 0U;
static uint32_t s_uac1_last_log_ms = 0U;

/* Nordic nRF52840 Errata 199 EasyDMA helpers (ref-counted across endpoints) */
#define UAC1_DMA_EP0IN   (1UL << 0)
#define UAC1_DMA_EP0OUT  (1UL << 1)
#define UAC1_DMA_ISOOUT  (1UL << 2)
#define UAC1_DMA_ISOIN   (1UL << 3)
#define UAC1_DMA_HID_IN  (1UL << 4)
#define UAC1_DMA_HID_OUT (1UL << 5)
#define UAC1_DMA_MIDI_IN (1UL << 6)
#define UAC1_DMA_MIDI_OUT (1UL << 7)
static volatile uint32_t s_uac1_dma_mask = 0UL;

static inline void errata_199_dma_begin(uint32_t ep_bit) {
    s_uac1_dma_mask |= ep_bit;
    *(volatile uint32_t *)0x40027C1CUL = 0x00000082UL;
}

static inline void errata_199_dma_end(uint32_t ep_bit) {
    s_uac1_dma_mask &= ~ep_bit;
    if (s_uac1_dma_mask == 0UL) {
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }
}

static void uac1_send_feedback_dma(void) {
    uint32_t fb = s_feedback_10_14;
    s_iso_fb_buf[0] = (uint8_t)(fb & 0xFFU);
    s_iso_fb_buf[1] = (uint8_t)((fb >> 8) & 0xFFU);
    s_iso_fb_buf[2] = (uint8_t)((fb >> 16) & 0xFFU);
    s_fb_pending = false;
    NRF_USBD->EVENTS_ENDISOIN = 0UL;
    errata_199_dma_begin(UAC1_DMA_ISOIN);
    NRF_USBD->ISOIN.PTR = (uint32_t)s_iso_fb_buf;
    NRF_USBD->ISOIN.MAXCNT = 3UL;
    NRF_USBD->TASKS_STARTISOIN = 1UL;
}

static void uac1_send_capture_dma(void) {
    uint16_t bytes = s_cap_isoin_bytes;
    s_cap_isoin_pending = false;
    NRF_USBD->EVENTS_ENDISOIN = 0UL;
    errata_199_dma_begin(UAC1_DMA_ISOIN);
    NRF_USBD->ISOIN.PTR = (uint32_t)s_isoin_tx_buf;
    NRF_USBD->ISOIN.MAXCNT = bytes;
    NRF_USBD->TASKS_STARTISOIN = 1UL;
}

/* Strict EasyDMA serializer (nRF52840 PS 6.35.10):
 * priority ISOOUT > ISOIN > MIDI_IN > MIDI_OUT > EP0IN > EP0OUT > HID_IN > HID_OUT */
static void uac1_pump_dma(void) {
    if (s_uac1_dma_mask != 0UL) {
        return;
    }
    if (s_iso_out_pending && s_streaming) {
        uint16_t sz = s_iso_out_pending_sz;
        s_iso_out_pending = false;
        NRF_USBD->EVENTS_ENDISOOUT = 0UL;
        errata_199_dma_begin(UAC1_DMA_ISOOUT);
        NRF_USBD->ISOOUT.PTR = (uint32_t)s_iso_out_buf;
        NRF_USBD->ISOOUT.MAXCNT = sz;
        NRF_USBD->TASKS_STARTISOOUT = 1UL;
    } else if (s_fb_pending && s_streaming && s_profile == HAL_USBD_UAC1_PROF_PLAYBACK_FB) {
        uac1_send_feedback_dma();
    } else if (s_cap_isoin_pending && s_cap_streaming && s_profile != HAL_USBD_UAC1_PROF_PLAYBACK_FB) {
        uac1_send_capture_dma();
    } else if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI && s_configured &&
               !s_midi_in_busy && s_midi_tx_ring.head != s_midi_tx_ring.tail) {
        size_t bytes = 0U;
        uint8_t pkt4[4];
        while (bytes + 4U <= sizeof(s_midi_in_dma) && midi_ring_pop(&s_midi_tx_ring, pkt4)) {
            memcpy(&s_midi_in_dma[bytes], pkt4, 4U);
            bytes += 4U;
        }
        if (bytes > 0U) {
            s_midi_in_busy = true;
            NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_MIDI_IDX] = 0UL;
            errata_199_dma_begin(UAC1_DMA_MIDI_IN);
            NRF_USBD->EPIN[UAC1_EP_MIDI_IDX].PTR = (uint32_t)s_midi_in_dma;
            NRF_USBD->EPIN[UAC1_EP_MIDI_IDX].MAXCNT = (uint32_t)bytes;
            NRF_USBD->TASKS_STARTEPIN[UAC1_EP_MIDI_IDX] = 1UL;
        }
    } else if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI && s_configured && s_midi_out_pending) {
        uint16_t sz = s_midi_out_pending_sz;
        s_midi_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_MIDI_IDX] = 0UL;
        errata_199_dma_begin(UAC1_DMA_MIDI_OUT);
        NRF_USBD->EPOUT[UAC1_EP_MIDI_IDX].PTR = (uint32_t)s_midi_out_dma;
        NRF_USBD->EPOUT[UAC1_EP_MIDI_IDX].MAXCNT = sz;
        NRF_USBD->TASKS_STARTEPOUT[UAC1_EP_MIDI_IDX] = 1UL;
    } else if (s_ep0_in_pending) {
        uint16_t len = s_ep0_in_pending_len;
        s_ep0_in_pending = false;
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        errata_199_dma_begin(UAC1_DMA_EP0IN);
        NRF_USBD->EPIN[0].PTR = (uint32_t)&s_ep0_tx_buf[s_ep0_tx_off];
        NRF_USBD->EPIN[0].MAXCNT = len;
        NRF_USBD->TASKS_STARTEPIN[0] = 1UL;
    } else if (s_ep0_out_pending) {
        s_ep0_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[0] = 0UL;
        errata_199_dma_begin(UAC1_DMA_EP0OUT);
        NRF_USBD->EPOUT[0].PTR = (uint32_t)s_ep0_rx_buf;
        NRF_USBD->EPOUT[0].MAXCNT = s_ep0_rx_len;
        NRF_USBD->TASKS_STARTEPOUT[0] = 1UL;
    } else if (s_hid_in_dirty && !s_hid_in_busy && s_configured) {
        memcpy(s_hid_in_dma, s_hid_in_stage, HAL_USBD_UAC1_HID_PKT_BYTES);
        s_hid_in_dirty = false;
        s_hid_in_busy = true;
        NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_HID_IDX] = 0UL;
        errata_199_dma_begin(UAC1_DMA_HID_IN);
        NRF_USBD->EPIN[UAC1_EP_HID_IDX].PTR = (uint32_t)s_hid_in_dma;
        NRF_USBD->EPIN[UAC1_EP_HID_IDX].MAXCNT = HAL_USBD_UAC1_HID_PKT_BYTES;
        NRF_USBD->TASKS_STARTEPIN[UAC1_EP_HID_IDX] = 1UL;
    } else if (s_hid_out_pending && s_configured) {
        uint16_t sz = s_hid_out_pending_sz;
        s_hid_out_pending = false;
        NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_HID_IDX] = 0UL;
        errata_199_dma_begin(UAC1_DMA_HID_OUT);
        NRF_USBD->EPOUT[UAC1_EP_HID_IDX].PTR = (uint32_t)s_hid_out_dma;
        NRF_USBD->EPOUT[UAC1_EP_HID_IDX].MAXCNT = sz;
        NRF_USBD->TASKS_STARTEPOUT[UAC1_EP_HID_IDX] = 1UL;
    }
}
#endif

static uint32_t ring_fill_unlocked(void) {
    return (uint32_t)((s_wr_idx - s_rd_idx) & UAC1_RING_MASK);
}

static void ring_reset(void) {
    /* Bump reset generation; consumer resets its own private state without racing IRQ */
    s_wr_idx = 0U;
    s_rd_idx = 0U;
    s_ring_l[HAL_USBD_UAC1_RING_FRAMES - 1U] = 0;
    s_ring_r[HAL_USBD_UAC1_RING_FRAMES - 1U] = 0;
    s_reset_gen++;
    s_feedback_10_14 = HAL_USBD_UAC1_FB_NOMINAL;
}

static size_t ring_push_pcm16(const int16_t *interleaved_lr, size_t frames) {
    if (!interleaved_lr || frames == 0U) return 0U;
    /* Strict SPSC: producer ONLY writes s_wr_idx; drop incoming tail if ring is full */
    uint32_t wr = s_wr_idx;
    uint32_t rd = s_rd_idx;
    size_t pushed = 0U;
    for (size_t i = 0U; i < frames; i++) {
        uint32_t next = (wr + 1U) & UAC1_RING_MASK;
        if (next == rd) {
            break;
        }
        s_ring_l[wr] = interleaved_lr[i * 2U + 0U];
        s_ring_r[wr] = interleaved_lr[i * 2U + 1U];
        wr = next;
        pushed++;
    }
    s_wr_idx = wr;
    return pushed;
}

static void update_feedback_10_14(float fill_ema) {
    float err = fill_ema - (float)HAL_USBD_UAC1_TARGET_FILL;
    /* Smooth PI feedback around 48.000 frames/ms so host clocks lock at TARGET_FILL */
    s_fb_integ -= err * 0.004f;
    if (s_fb_integ > 2048.0f) s_fb_integ = 2048.0f;
    if (s_fb_integ < -2048.0f) s_fb_integ = -2048.0f;
    int32_t delta = (int32_t)(-err * 4.0f + s_fb_integ);
    if (delta > 8192) delta = 8192;
    if (delta < -8192) delta = -8192;
    s_feedback_10_14 = (uint32_t)((int32_t)HAL_USBD_UAC1_FB_NOMINAL + delta);
}

static __attribute__((noinline)) void uac1_copy_1to1_fast(float *out_l,
                                                          float *out_r,
                                                          size_t frames,
                                                          uint32_t *rd_io,
                                                          float scale,
                                                          float *last_l_io,
                                                          float *last_r_io) {
    uint32_t rd = *rd_io;
    float ll = *last_l_io;
    float lr = *last_r_io;

    for (size_t i = 0U; i < frames; i++) {
        float l = uac1_soft_bound((float)s_ring_l[rd] * scale);
        float r = uac1_soft_bound((float)s_ring_r[rd] * scale);
        out_l[i] = l;
        out_r[i] = r;
        ll = l;
        lr = r;
        rd = (rd + 1U) & UAC1_RING_MASK;
    }

    *rd_io = rd;
    *last_l_io = ll;
    *last_r_io = lr;
}

static float uac1_target_vol_gain(void) {
    if (s_muted) return 0.0f;
    int32_t db = (int32_t)s_vol_q8 / 256;
    if (db <= -20) return 0.0f;
    if (db >= 6) return s_uac1_db_lut[26];
    return s_uac1_db_lut[20 + db];
}

static __attribute__((noinline)) void uac1_resample_fast_hermite(float *out_l,
                                                                  float *out_r,
                                                                  size_t frames,
                                                                  uint32_t *rd_io,
                                                                  float *t_io,
                                                                  float rate,
                                                                  float scale,
                                                                  float *last_l_io,
                                                                  float *last_r_io) {
    uint32_t rd = *rd_io;
    float t = *t_io;
    float ll = *last_l_io;
    float lr = *last_r_io;

    for (size_t i = 0U; i < frames; i++) {
        const uint32_t im1 = (rd - 1U) & UAC1_RING_MASK;
        const uint32_t i0  = rd;
        const uint32_t i1  = (rd + 1U) & UAC1_RING_MASK;
        const uint32_t i2  = (rd + 2U) & UAC1_RING_MASK;

        const float t2 = t * t;
        const float t3 = t2 * t;
        const float w_m1 = (-0.5f * t + t2 - 0.5f * t3) * scale;
        const float w_0  = (1.0f - 2.5f * t2 + 1.5f * t3) * scale;
        const float w_1  = (0.5f * t + 2.0f * t2 - 1.5f * t3) * scale;
        const float w_2  = (-0.5f * t2 + 0.5f * t3) * scale;

        float l = w_m1 * (float)s_ring_l[im1] + w_0 * (float)s_ring_l[i0] +
                  w_1  * (float)s_ring_l[i1]  + w_2 * (float)s_ring_l[i2];
        float r = w_m1 * (float)s_ring_r[im1] + w_0 * (float)s_ring_r[i0] +
                  w_1  * (float)s_ring_r[i1]  + w_2 * (float)s_ring_r[i2];
#ifdef DUBSPECIAL_HOST_TEST
        if (!isfinite(l)) l = 0.0f;
        if (!isfinite(r)) r = 0.0f;
#endif
        l = uac1_soft_bound(l);
        r = uac1_soft_bound(r);

        out_l[i] = l;
        out_r[i] = r;
        ll = l;
        lr = r;

        t += rate;
        while (t >= 1.0f) {
            t -= 1.0f;
            rd = (rd + 1U) & UAC1_RING_MASK;
        }
    }

    *rd_io = rd;
    *t_io = t;
    *last_l_io = ll;
    *last_r_io = lr;
}

static __attribute__((noinline)) void uac1_resample_ramp_hermite(float *out_l,
                                                                  float *out_r,
                                                                  size_t frames,
                                                                  uint32_t wr,
                                                                  float rate,
                                                                  float target_vol,
                                                                  float vol_alpha,
                                                                  float inv_i16,
                                                                  float fade_step) {
    uint32_t rd = s_rd_idx;
    float t = s_rd_frac;
    float fade = s_fade_gain;
    float vol_sm = s_vol_gain_smooth;
    float ll = s_last_l;
    float lr = s_last_r;

    for (size_t i = 0U; i < frames; i++) {
        uint32_t avail = (uint32_t)((wr - rd) & UAC1_RING_MASK);
        if (avail < 4U) {
            /* Graceful underrun fade using last sample to prevent click */
#ifndef DUBSPECIAL_HOST_TEST
            if (s_primed) {
                s_uac1_underruns++;
            }
#endif
            s_primed = false;
            if (fade > fade_step) {
                fade -= fade_step;
                out_l[i] = ll * fade;
                out_r[i] = lr * fade;
            } else {
                fade = 0.0f;
                ll = 0.0f;
                lr = 0.0f;
                out_l[i] = 0.0f;
                out_r[i] = 0.0f;
            }
            continue;
        }

        if (fade < 1.0f) {
            fade += fade_step;
            if (fade > 1.0f) fade = 1.0f;
        }
        vol_sm += (target_vol - vol_sm) * vol_alpha;

        const uint32_t im1 = (rd - 1U) & UAC1_RING_MASK;
        const uint32_t i0  = rd;
        const uint32_t i1  = (rd + 1U) & UAC1_RING_MASK;
        const uint32_t i2  = (rd + 2U) & UAC1_RING_MASK;
        const float scale = inv_i16 * fade * vol_sm;
        const float t2 = t * t;
        const float t3 = t2 * t;
        const float w_m1 = (-0.5f * t + t2 - 0.5f * t3) * scale;
        const float w_0  = (1.0f - 2.5f * t2 + 1.5f * t3) * scale;
        const float w_1  = (0.5f * t + 2.0f * t2 - 1.5f * t3) * scale;
        const float w_2  = (-0.5f * t2 + 0.5f * t3) * scale;

        float l = w_m1 * (float)s_ring_l[im1] + w_0 * (float)s_ring_l[i0] +
                  w_1  * (float)s_ring_l[i1]  + w_2 * (float)s_ring_l[i2];
        float r = w_m1 * (float)s_ring_r[im1] + w_0 * (float)s_ring_r[i0] +
                  w_1  * (float)s_ring_r[i1]  + w_2 * (float)s_ring_r[i2];
#ifdef DUBSPECIAL_HOST_TEST
        if (!isfinite(l)) l = 0.0f;
        if (!isfinite(r)) r = 0.0f;
#endif
        l = uac1_soft_bound(l);
        r = uac1_soft_bound(r);

        ll = l;
        lr = r;
        out_l[i] = l;
        out_r[i] = r;

        t += rate;
        while (t >= 1.0f && ((uint32_t)((wr - rd) & UAC1_RING_MASK) > 0U)) {
            t -= 1.0f;
            rd = (rd + 1U) & UAC1_RING_MASK;
        }
    }

    s_rd_idx = rd;
    s_rd_frac = t;
    s_fade_gain = fade;
    s_vol_gain_smooth = vol_sm;
    s_last_l = ll;
    s_last_r = lr;
}

size_t SP1_RAMFUNC hal_usbd_uac1_read_resampled(float *out_l, float *out_r, size_t frames) {
    if (!out_l || !out_r || frames == 0U) return 0U;

    uint32_t gen = s_reset_gen;
    if (gen != s_cons_reset_gen) {
        s_cons_reset_gen = gen;
        s_rd_frac = 0.0f;
        s_fill_ema = (float)HAL_USBD_UAC1_TARGET_FILL;
        s_rate_integ = 0.0f;
        s_fb_integ = 0.0f;
        s_last_rate = 1.0f;
        s_locked_1to1 = true;
        s_fade_gain = 0.0f;
        s_last_l = 0.0f;
        s_last_r = 0.0f;
        s_primed = false;
    }

    uint32_t fill = ring_fill_unlocked();
    s_fill_ema += ((float)fill - s_fill_ema) * 0.015f;
    update_feedback_10_14(s_fill_ema);

    if (!s_streaming) {
        s_primed = false;
        float g = s_fade_gain;
        const float ll = s_last_l;
        const float lr = s_last_r;
        const float step = 1.0f / (0.006f * (float)HAL_USBD_UAC1_SAMPLE_RATE);
        for (size_t i = 0U; i < frames; i++) {
            if (g > step) {
                g -= step;
                out_l[i] = ll * g;
                out_r[i] = lr * g;
            } else {
                g = 0.0f;
                out_l[i] = 0.0f;
                out_r[i] = 0.0f;
            }
        }
        s_fade_gain = g;
        if (g == 0.0f) {
            s_last_l = 0.0f;
            s_last_r = 0.0f;
        }
        return frames;
    }

    if (!s_primed) {
        if (fill < HAL_USBD_UAC1_PRIME_FILL) {
            for (size_t i = 0U; i < frames; i++) {
                out_l[i] = 0.0f;
                out_r[i] = 0.0f;
            }
            return frames;
        }
        s_primed = true;
    }

    /* Bit-perfect 1:1 lock with hysteresis: stays locked while 10.14 feedback keeps
     * fill_ema within [TARGET_FILL - 240 .. TARGET_FILL + 240]; engages PI Hermite
     * fallback smoothly if a host ignores explicit feedback. */
    float err = s_fill_ema - (float)HAL_USBD_UAC1_TARGET_FILL;
    float rate;
    if (s_locked_1to1) {
        if (fabsf(err) >= 240.0f) {
            s_locked_1to1 = false;
            s_rate_integ = 0.0f;
            rate = 1.0f + err * 6.0e-6f;
        } else {
            rate = 1.0f;
            s_rd_frac = 0.0f;
        }
    } else {
        s_rate_integ += err * 4.0e-9f;
        if (s_rate_integ > 0.004f) s_rate_integ = 0.004f;
        if (s_rate_integ < -0.004f) s_rate_integ = -0.004f;
        rate = 1.0f + err * 6.0e-6f + s_rate_integ;
        if (fabsf(err) < 64.0f) {
            if (s_rd_frac < 0.02f) {
                s_rd_frac = 0.0f;
                s_rate_integ = 0.0f;
                s_locked_1to1 = true;
                rate = 1.0f;
            } else if (s_rd_frac > 0.98f) {
                s_rd_idx = (s_rd_idx + 1U) & UAC1_RING_MASK;
                s_rd_frac = 0.0f;
                s_rate_integ = 0.0f;
                s_locked_1to1 = true;
                rate = 1.0f;
            }
        }
    }
    if (rate > 1.005f) rate = 1.005f;
    if (rate < 0.995f) rate = 0.995f;
    s_last_rate = rate;

    const float target_vol = uac1_target_vol_gain();
    const float vol_alpha = 1.0f / (0.004f * (float)HAL_USBD_UAC1_SAMPLE_RATE);
    const float inv_i16 = 1.0f / 32768.0f;
    const float fade_step = 1.0f / (0.004f * (float)HAL_USBD_UAC1_SAMPLE_RATE);

    /* Snapshot wr once (SPSC: producer only advances wr, so avail is a conservative lower bound) */
    const uint32_t wr = s_wr_idx;
    uint32_t rd = s_rd_idx;
    float t = s_rd_frac;
    uint32_t avail = (uint32_t)((wr - rd) & UAC1_RING_MASK);

    /* Fast steady-state path: bit-perfect 1:1 copy when locked, else 4-point Hermite */
    const uint32_t min_avail = s_locked_1to1 ? (uint32_t)(frames + 4U) : (uint32_t)(frames + 8U);
    if (s_fade_gain >= 1.0f &&
        fabsf(target_vol - s_vol_gain_smooth) < 1e-5f &&
        avail >= min_avail) {
        s_vol_gain_smooth = target_vol;
        const float scale = inv_i16 * target_vol;
        float ll = s_last_l;
        float lr = s_last_r;
        if (s_locked_1to1) {
            uac1_copy_1to1_fast(out_l, out_r, frames, &rd, scale, &ll, &lr);
            t = 0.0f;
        } else {
            uac1_resample_fast_hermite(out_l, out_r, frames, &rd, &t, rate, scale, &ll, &lr);
        }
        s_rd_idx = rd;
        s_rd_frac = t;
        s_last_l = ll;
        s_last_r = lr;
        return frames;
    }

    uac1_resample_ramp_hermite(out_l, out_r, frames, wr, rate, target_vol, vol_alpha, inv_i16, fade_step);
    return frames;
}

void hal_usbd_uac1_discard(size_t frames) {
    if (frames == 0U) return;

    uint32_t gen = s_reset_gen;
    if (gen != s_cons_reset_gen) {
        s_cons_reset_gen = gen;
        s_rd_frac = 0.0f;
        s_fill_ema = (float)HAL_USBD_UAC1_TARGET_FILL;
        s_rate_integ = 0.0f;
        s_fb_integ = 0.0f;
        s_last_rate = 1.0f;
        s_locked_1to1 = true;
        s_primed = false;
    }

    uint32_t fill = ring_fill_unlocked();
    s_fill_ema += ((float)fill - s_fill_ema) * 0.015f;
    update_feedback_10_14(s_fill_ema);

    s_fade_gain = 0.0f;
    s_last_l = 0.0f;
    s_last_r = 0.0f;

    if (!s_streaming) {
        s_primed = false;
        return;
    }
    if (!s_primed) {
        if (fill < HAL_USBD_UAC1_PRIME_FILL) return;
        s_primed = true;
    }

    const uint32_t wr = s_wr_idx;
    uint32_t rd = s_rd_idx;
    uint32_t avail = (uint32_t)((wr - rd) & UAC1_RING_MASK);
    uint32_t drop = (avail < (uint32_t)frames) ? avail : (uint32_t)frames;
    s_rd_idx = (rd + drop) & UAC1_RING_MASK;
    s_rd_frac = 0.0f;
}

void hal_usbd_uac1_write_capture(const float *in_l, const float *in_r, size_t frames) {
    if (!s_uac1_active || s_profile == HAL_USBD_UAC1_PROF_PLAYBACK_FB ||
        !s_cap_streaming || frames == 0U) {
        return;
    }
    uint32_t wr = s_cap_wr;
    const uint32_t rd = s_cap_rd;
    const uint32_t free_slots = (uint32_t)((rd - wr - 1U) & UAC1_CAP_RING_MASK);
    const size_t cnt = (frames < (size_t)free_slots) ? frames : (size_t)free_slots;
    if (cnt == 0U) {
        return;
    }
    if (!in_l || !in_r) {
        const uint32_t zero_pair = 0U;
        for (size_t i = 0U; i < cnt; i++) {
            const uint32_t l = in_l ? (uint32_t)(uint16_t)dsp_f32_to_i16(in_l[i], 32767.0f) : 0U;
            const uint32_t r = in_r ? (uint32_t)(uint16_t)dsp_f32_to_i16(in_r[i], 32767.0f) : 0U;
            const uint32_t packed = (!in_l && !in_r) ? zero_pair : (l | (r << 16));
            memcpy(&s_cap_ring[wr * 2U], &packed, sizeof(packed));
            wr = (wr + 1U) & UAC1_CAP_RING_MASK;
        }
    } else {
        for (size_t i = 0U; i < cnt; i++) {
            const int32_t li = dsp_f32_to_i16(in_l[i], 32767.0f);
            const int32_t ri = dsp_f32_to_i16(in_r[i], 32767.0f);
            const uint32_t packed = dsp_pkhbt_i16(li, ri);
            memcpy(&s_cap_ring[wr * 2U], &packed, sizeof(packed));
            wr = (wr + 1U) & UAC1_CAP_RING_MASK;
        }
    }
#ifndef DUBSPECIAL_HOST_TEST
    __DSB();
#endif
    s_cap_wr = wr;
}

const uint8_t *hal_usbd_uac1_device_desc(size_t *out_len) {
    update_uac1_dev_desc();
    if (out_len) *out_len = sizeof(s_uac1_dev_desc);
    return s_uac1_dev_desc;
}

const uint8_t *hal_usbd_uac1_config_desc(size_t *out_len) {
    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
        if (out_len) *out_len = sizeof(s_uac1_cfg_capture_midi);
        return s_uac1_cfg_capture_midi;
    }
    if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) {
        if (out_len) *out_len = sizeof(s_uac1_cfg_bidir_adaptive);
        return s_uac1_cfg_bidir_adaptive;
    }
    if (out_len) *out_len = sizeof(s_uac1_cfg_desc);
    return s_uac1_cfg_desc;
}

const uint8_t *hal_usbd_uac1_hid_report_desc(size_t *out_len) {
    return sp1_hid_report_desc(out_len);
}

int8_t hal_usbd_uac1_get_vol_db(void) {
    int32_t db = (int32_t)s_vol_q8 / 256;
    if (db < -20) db = -20;
    if (db > 6) db = 6;
    return (int8_t)db;
}

hal_usbd_uac1_profile_t hal_usbd_uac1_get_profile(void) {
    return s_profile;
}

void hal_usbd_uac1_deactivate(void) {
    s_uac1_active = false;
    s_streaming = false;
    s_cap_streaming = false;
}

bool hal_usbd_uac1_is_active(void) {
    return s_uac1_active;
}

bool hal_usbd_uac1_is_streaming(void) {
    return s_streaming;
}

bool hal_usbd_uac1_is_capture_streaming(void) {
    return s_cap_streaming;
}

bool hal_usbd_uac1_is_fading(void) {
    return s_streaming || (s_fade_gain > 0.0f);
}

bool hal_usbd_uac1_is_muted(void) {
    return s_muted;
}

uint32_t hal_usbd_uac1_get_feedback_10_14(void) {
    return s_feedback_10_14;
}

uint32_t hal_usbd_uac1_get_ring_fill(void) {
    return ring_fill_unlocked();
}

#ifndef DUBSPECIAL_HOST_TEST

static uint16_t uac1_hid_if_num(void) {
    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) return 4U;
    if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) return 3U;
    return 2U;
}

static void format_uac1_serial(void) {
    static const char hex[] = "0123456789ABCDEF";
    uint32_t hi = NRF_FICR->DEVICEID[1];
    uint32_t lo = NRF_FICR->DEVICEID[0];
    for (int i = 0; i < 8; i++) {
        s_serial_str[i]     = hex[(hi >> ((7 - i) * 4)) & 0xFU];
        s_serial_str[8 + i] = hex[(lo >> ((7 - i) * 4)) & 0xFU];
    }
    s_serial_str[16] = '-';
    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
        s_serial_str[17] = 'M';
        s_serial_str[18] = '2';
    } else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) {
        s_serial_str[17] = 'M';
        s_serial_str[18] = '3';
    } else {
        s_serial_str[17] = 'F';
        s_serial_str[18] = 'X';
    }
    s_serial_str[19] = '\0';
}

static uint16_t build_string_desc(const char *ascii, uint8_t *out, uint16_t max_len) {
    uint16_t n = (uint16_t)strlen(ascii);
    uint16_t total = (uint16_t)(2U + n * 2U);
    if (total > max_len) {
        n = (uint16_t)((max_len - 2U) / 2U);
        total = (uint16_t)(2U + n * 2U);
    }
    out[0] = (uint8_t)total;
    out[1] = USB_DESC_STRING;
    for (uint16_t i = 0U; i < n; i++) {
        out[2U + i * 2U] = (uint8_t)ascii[i];
        out[3U + i * 2U] = 0U;
    }
    return total;
}

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t wLength) {
    if (len > wLength) len = wLength;
    if (len > sizeof(s_ep0_tx_buf)) len = sizeof(s_ep0_tx_buf);
    if (len > 0U && data != NULL) {
        memcpy(s_ep0_tx_buf, data, len);
    }
    s_ep0_tx_off = 0U;
    s_ep0_tx_rem = len;
    s_ep0_tx_need_zlp = (len > 0U && (len % 64U) == 0U && len < wLength);
    uint16_t chunk = (len > 64U) ? 64U : len;
    NRF_USBD->EVENTS_EP0DATADONE = 0UL;
    s_ep0_in_pending_len = chunk;
    s_ep0_in_pending = true;
    uac1_pump_dma();
}

static void handle_uac1_ep0_setup(void) {
    s_ep0_in_pending = false;
    s_ep0_out_pending = false;
    uint8_t bmReq = (uint8_t)NRF_USBD->BMREQUESTTYPE;
    uint8_t bReq  = (uint8_t)NRF_USBD->BREQUEST;
    uint16_t wVal = (uint16_t)((NRF_USBD->WVALUEH << 8) | NRF_USBD->WVALUEL);
    uint16_t wIdx = (uint16_t)((NRF_USBD->WINDEXH << 8) | NRF_USBD->WINDEXL);
    uint16_t wLen = (uint16_t)((NRF_USBD->WLENGTHH << 8) | NRF_USBD->WLENGTHL);

    if ((bmReq & 0x60U) == 0x00U) {
        switch (bReq) {
            case USB_REQ_SET_ADDRESS:
                return;
            case USB_REQ_GET_DESCRIPTOR: {
                uint8_t dt = (uint8_t)(wVal >> 8);
                uint8_t di = (uint8_t)(wVal & 0xFFU);
                if (dt == USB_DESC_DEVICE) {
                    update_uac1_dev_desc();
                    ep0_send(s_uac1_dev_desc, (uint16_t)sizeof(s_uac1_dev_desc), wLen);
                    return;
                }
                if (dt == USB_DESC_CONFIGURATION) {
                    size_t clen = 0U;
                    const uint8_t *cfg = hal_usbd_uac1_config_desc(&clen);
                    ep0_send(cfg, (uint16_t)clen, wLen);
                    return;
                }
                if (dt == USB_DESC_HID && wIdx == uac1_hid_if_num()) {
                    size_t clen = 0U;
                    const uint8_t *cfg = hal_usbd_uac1_config_desc(&clen);
                    uint16_t hoff = UAC1_CFG_HID_DESC_OFF;
                    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) hoff = UAC1_CAP_MIDI_HID_DESC_OFF;
                    else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) hoff = UAC1_BIDIR_HID_DESC_OFF;
                    if ((size_t)hoff + 9U <= clen) {
                        ep0_send(&cfg[hoff], 9U, wLen);
                        return;
                    }
                }
                if (dt == USB_DESC_HID_REPORT && wIdx == uac1_hid_if_num()) {
                    size_t rlen = 0U;
                    const uint8_t *rdesc = sp1_hid_report_desc(&rlen);
                    ep0_send(rdesc, (uint16_t)rlen, wLen);
                    return;
                }
                if (dt == USB_DESC_STRING) {
                    uint8_t tmp[64];
                    uint16_t slen = 0U;
                    if (di == 0U) {
                        tmp[0] = 4U; tmp[1] = 0x03U; tmp[2] = 0x09U; tmp[3] = 0x04U;
                        slen = 4U;
                    } else if (di == 1U) {
                        slen = build_string_desc("dub+special", tmp, sizeof(tmp));
                    } else if (di == 2U) {
                        const char *prod = "dub+special SP-1 FX";
                        if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
                            prod = "dub+special SP-1 Stems";
                        } else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) {
                            prod = "dub+special SP-1 Bidir";
                        }
                        slen = build_string_desc(prod, tmp, sizeof(tmp));
                    } else if (di == 3U) {
                        slen = build_string_desc(s_serial_str, tmp, sizeof(tmp));
                    }
                    if (slen > 0U) {
                        ep0_send(tmp, slen, wLen);
                        return;
                    }
                }
                break;
            }
            case USB_REQ_SET_CONFIGURATION:
                s_configured = ((wVal & 0xFFU) != 0U);
                if (s_configured) {
                    /* nRF52840 PS 6.35.13: HalfIN (0x0080) splits 1023 B ISO buffer
                     * into 512 B IN + 511 B OUT — required when both ISOOUT & ISOIN are used. */
                    NRF_USBD->ISOSPLIT = 0x0080UL;
                    NRF_USBD->ISOINCONFIG = 0UL;
                    uint32_t epin_en  = (1UL << 0) | (1UL << UAC1_EP_HID_IDX);
                    uint32_t epout_en = (1UL << 0) | (1UL << UAC1_EP_HID_IDX);
                    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
                        epin_en  |= (1UL << UAC1_EP_MIDI_IDX);
                        epout_en |= (1UL << UAC1_EP_MIDI_IDX);
                    }
                    NRF_USBD->EPINEN  = epin_en;
                    NRF_USBD->EPOUTEN = epout_en;
                    NRF_USBD->DTOGGLE = (1UL << 8) | UAC1_EP_HID_IDX;
                    NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | UAC1_EP_HID_IDX;
                    s_hid_in_busy = false;
                    s_hid_out_pending = false;
                    NRF_USBD->SIZE_EPOUT[UAC1_EP_HID_IDX] = 0UL;
                    if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI) {
                        NRF_USBD->DTOGGLE = (1UL << 8) | UAC1_EP_MIDI_IDX;
                        NRF_USBD->DTOGGLE = (1UL << 8) | (1UL << 7) | UAC1_EP_MIDI_IDX;
                        s_midi_in_busy = false;
                        s_midi_out_pending = false;
                        NRF_USBD->SIZE_EPOUT[UAC1_EP_MIDI_IDX] = 0UL;
                    }
                } else {
                    s_alt_if1 = 0U;
                    s_alt_if2 = 0U;
                    s_streaming = false;
                    s_cap_streaming = false;
                    s_fb_pending = false;
                    s_cap_isoin_pending = false;
                    s_iso_out_pending = false;
                    s_midi_in_busy = false;
                    s_midi_out_pending = false;
                    s_ep0_in_pending = false;
                    s_ep0_out_pending = false;
                    s_hid_in_busy = false;
                    s_hid_in_dirty = false;
                    s_hid_out_pending = false;
                    s_uac1_dma_mask = 0UL;
                    *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                    NRF_USBD->EPOUTEN = (1UL << 0);
                    NRF_USBD->EPINEN  = (1UL << 0);
                }
                NRF_USBD->TASKS_EP0STATUS = 1UL;
                return;
            case USB_REQ_SET_INTERFACE: {
                uint8_t iface = (uint8_t)(NRF_USBD->WINDEXL & 0xFFU);
                uint8_t alt   = (uint8_t)(wVal & 0xFFU);
                if (s_profile == HAL_USBD_UAC1_PROF_PLAYBACK_FB && iface == 1U) {
                    s_alt_if1 = alt;
                    if (alt == 1U) {
                        ring_reset();
                        s_iso_out_pending = false;
                        s_fb_pending = false;
                        s_streaming = true;
                        /* Preserve EP2 WebHID bits! */
                        NRF_USBD->EPOUTEN |= (1UL << 8);
                        NRF_USBD->EPINEN  |= (1UL << 8);
                    } else {
                        s_streaming = false;
                        s_fb_pending = false;
                        s_iso_out_pending = false;
                        s_uac1_dma_mask &= ~(UAC1_DMA_ISOOUT | UAC1_DMA_ISOIN);
                        if (s_uac1_dma_mask == 0UL) {
                            *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                        }
                        NRF_USBD->EPOUTEN &= ~(1UL << 8);
                        NRF_USBD->EPINEN  &= ~(1UL << 8);
                    }
                } else if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI && iface == 1U) {
                    s_alt_if1 = alt;
                    if (alt == 1U) {
                        cap_ring_reset();
                        s_cap_isoin_pending = false;
                        s_cap_streaming = true;
                        NRF_USBD->EPINEN |= (1UL << 8);
                    } else {
                        s_cap_streaming = false;
                        s_cap_isoin_pending = false;
                        s_uac1_dma_mask &= ~UAC1_DMA_ISOIN;
                        if (s_uac1_dma_mask == 0UL) {
                            *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                        }
                        NRF_USBD->EPINEN &= ~(1UL << 8);
                    }
                } else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE && iface == 1U) {
                    s_alt_if1 = alt;
                    if (alt == 1U) {
                        ring_reset();
                        s_iso_out_pending = false;
                        s_streaming = true;
                        NRF_USBD->EPOUTEN |= (1UL << 8);
                    } else {
                        s_streaming = false;
                        s_iso_out_pending = false;
                        s_uac1_dma_mask &= ~UAC1_DMA_ISOOUT;
                        if (s_uac1_dma_mask == 0UL) {
                            *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                        }
                        NRF_USBD->EPOUTEN &= ~(1UL << 8);
                    }
                } else if (s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE && iface == 2U) {
                    s_alt_if2 = alt;
                    if (alt == 1U) {
                        cap_ring_reset();
                        s_cap_isoin_pending = false;
                        s_cap_streaming = true;
                        NRF_USBD->EPINEN |= (1UL << 8);
                    } else {
                        s_cap_streaming = false;
                        s_cap_isoin_pending = false;
                        s_uac1_dma_mask &= ~UAC1_DMA_ISOIN;
                        if (s_uac1_dma_mask == 0UL) {
                            *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
                        }
                        NRF_USBD->EPINEN &= ~(1UL << 8);
                    }
                }
                NRF_USBD->TASKS_EP0STATUS = 1UL;
                return;
            }
            case USB_REQ_GET_INTERFACE: {
                uint8_t iface = (uint8_t)(NRF_USBD->WINDEXL & 0xFFU);
                uint8_t alt = 0U;
                if (iface == 1U) alt = s_alt_if1;
                else if (iface == 2U && s_profile == HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE) alt = s_alt_if2;
                ep0_send(&alt, 1U, wLen);
                return;
            }
            case USB_REQ_GET_CONFIGURATION: {
                uint8_t cfg = s_configured ? 1U : 0U;
                ep0_send(&cfg, 1U, wLen);
                return;
            }
            case USB_REQ_CLEAR_FEATURE:
            case USB_REQ_SET_FEATURE: {
                if ((bmReq & 0x1FU) == 0x02U && wVal == 0U) {
                    uint8_t ep = (uint8_t)(NRF_USBD->WINDEXL & 0x8FU);
                    if (bReq == USB_REQ_CLEAR_FEATURE) {
                        NRF_USBD->EPSTALL = (uint32_t)(ep & 0x8FU);
                    } else {
                        NRF_USBD->EPSTALL = (uint32_t)(0x100U | (ep & 0x8FU));
                    }
                }
                NRF_USBD->TASKS_EP0STATUS = 1UL;
                return;
            }
            case USB_REQ_GET_STATUS: {
                uint8_t st[2] = { 0U, 0U };
                ep0_send(st, 2U, wLen);
                return;
            }
            default:
                break;
        }
    } else if ((bmReq & 0x60U) == 0x20U) {
        /* HID class requests on profile WebHID IF — checked BEFORE UAC1 FU ID=2 (wIdx == 0x0200) */
        if (wIdx == uac1_hid_if_num()) {
            if (bReq == HID_REQ_SET_IDLE || bReq == HID_REQ_SET_PROTOCOL) {
                NRF_USBD->TASKS_EP0STATUS = 1UL;
                return;
            }
            if (bReq == HID_REQ_GET_REPORT) {
                uint8_t rtype = (uint8_t)(wVal >> 8);
                uint8_t pkt[HAL_USBD_UAC1_HID_PKT_BYTES];
                if (rtype == 0x03U) {
                    sp1_live_state_get_feature(pkt);
                } else {
                    sp1_live_state_get_live(pkt);
                }
                ep0_send(pkt, HAL_USBD_UAC1_HID_PKT_BYTES, wLen);
                return;
            }
            if (bReq == HID_REQ_SET_REPORT && wLen == HAL_USBD_UAC1_HID_PKT_BYTES) {
                s_ep0_rx_req = HID_REQ_SET_REPORT;
                s_ep0_rx_cs = 0U;
                s_ep0_rx_len = wLen;
                NRF_USBD->EVENTS_EP0DATADONE = 0UL;
                NRF_USBD->TASKS_EP0RCVOUT = 1UL;
                return;
            }
            NRF_USBD->TASKS_EP0STALL = 1UL;
            return;
        }
        /* UAC1 Feature Unit (ID=2) Mute / Volume controls (Playback/Bidir only) */
        if (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI || (NRF_USBD->WINDEXH & 0xFFU) != 2U) {
            NRF_USBD->TASKS_EP0STALL = 1UL;
            return;
        }
        uint8_t cs = (uint8_t)(wVal >> 8);
        if (bReq == UAC1_REQ_SET_CUR && wLen > 0U && wLen <= sizeof(s_ep0_rx_buf)) {
            s_ep0_rx_req = bReq;
            s_ep0_rx_cs = cs;
            s_ep0_rx_len = wLen;
            NRF_USBD->EVENTS_EP0DATADONE = 0UL;
            NRF_USBD->TASKS_EP0RCVOUT = 1UL;
            return;
        }
        if (bReq == UAC1_REQ_GET_CUR || bReq == UAC1_REQ_GET_MIN ||
            bReq == UAC1_REQ_GET_MAX || bReq == UAC1_REQ_GET_RES) {
            if (cs == UAC1_FU_MUTE_CONTROL) {
                uint8_t mv = s_muted ? 1U : 0U;
                ep0_send(&mv, 1U, wLen);
                return;
            }
            if (cs == UAC1_FU_VOLUME_CONTROL) {
                int16_t v = s_vol_q8;
                if (bReq == UAC1_REQ_GET_MIN) v = -5120; /* -20 dB */
                else if (bReq == UAC1_REQ_GET_MAX) v = 1536; /* +6 dB */
                else if (bReq == UAC1_REQ_GET_RES) v = 256; /* 1 dB */
                uint8_t vb[2] = { (uint8_t)(v & 0xFF), (uint8_t)((v >> 8) & 0xFF) };
                ep0_send(vb, 2U, wLen);
                return;
            }
        }
    } else if ((bmReq & 0x60U) == 0x40U) {
        /* Vendor telemetry requests (0xD0..0xD8) */
        uint8_t diag_tmp[128];
        size_t out_len = 0U;
        bool is_in = false;
        if (hal_diag_handle_usb_vendor(bmReq, bReq, wVal, wIdx, wLen,
                                       diag_tmp, sizeof(diag_tmp), &out_len, &is_in)) {
            if (is_in) {
                ep0_send(diag_tmp, (uint16_t)out_len, wLen);
            } else {
                NRF_USBD->TASKS_EP0STATUS = 1UL;
            }
            return;
        }
    }

    NRF_USBD->TASKS_EP0STALL = 1UL;
}

static void uac1_power_up(void) {
    if ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) == 0UL) {
        return;
    }
    /* Ensure HFXO is running on XTAL (bounded wait) */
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

    /* Nordic Errata 171/187 sequence */
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000003UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;

    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk | USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk;
    NRF_USBD->EVENTS_USBEVENT = 0UL;
    NRF_USBD->LOWPOWER = 0UL;
    NRF_USBD->ENABLE = 1UL;
    for (uint32_t g = 500000UL; (NRF_USBD->EVENTCAUSE & USBD_EVENTCAUSE_READY_Msk) == 0UL && g > 0UL; g--) {}
    NRF_USBD->EVENTCAUSE = USBD_EVENTCAUSE_READY_Msk;

    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;
    *(volatile uint32_t *)0x4006ED14UL = 0x00000000UL;
    *(volatile uint32_t *)0x4006EC00UL = 0x00009375UL;

    /* Wait for USB regulator OUTPUTRDY before pulling up D+ */
    for (uint32_t g = 500000UL; (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_OUTPUTRDY_Msk) == 0UL && g > 0UL; g--) {}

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
        (1UL << 2)  | /* ENDEPIN0 */
        (1UL << 3)  | /* ENDEPIN1 (MIDI IN) */
        (1UL << 4)  | /* ENDEPIN2 (WebHID IN) */
        (1UL << 10) | /* EP0DATADONE */
        (1UL << 11) | /* ENDISOIN */
        (1UL << 12) | /* ENDEPOUT0 */
        (1UL << 13) | /* ENDEPOUT1 (MIDI OUT) */
        (1UL << 14) | /* ENDEPOUT2 (WebHID OUT) */
        (1UL << 20) | /* ENDISOOUT */
        (1UL << 21) | /* SOF */
        (1UL << 22) | /* USBEVENT */
        (1UL << 23) | /* EP0SETUP */
        (1UL << 24);  /* EPDATA */

    NVIC_SetPriority(USBD_IRQn, 2U);
    NVIC_ClearPendingIRQ(USBD_IRQn);
    NVIC_EnableIRQ(USBD_IRQn);

    NRF_USBD->USBPULLUP = 1UL;
    s_usbd_enabled = true;
}

void hal_usbd_uac1_irq_handler(void) {
    if (NRF_USBD->EVENTS_USBRESET != 0UL) {
        NRF_USBD->EVENTS_USBRESET = 0UL;
        NRF_USBD->LOWPOWER = 0UL;
        s_configured = false;
        s_streaming = false;
        s_cap_streaming = false;
        s_alt_if1 = 0U;
        s_alt_if2 = 0U;
        s_ep0_tx_rem = 0U;
        s_ep0_tx_need_zlp = false;
        s_ep0_rx_req = 0U;
        s_ep0_rx_len = 0U;
        s_fb_pending = false;
        s_cap_isoin_pending = false;
        s_iso_out_pending = false;
        s_midi_in_busy = false;
        s_midi_out_pending = false;
        s_ep0_in_pending = false;
        s_ep0_out_pending = false;
        s_hid_in_busy = false;
        s_hid_in_dirty = false;
        s_hid_out_pending = false;
        s_uac1_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
        NRF_USBD->EPINEN  = (1UL << 0);
        NRF_USBD->EPOUTEN = (1UL << 0);
    }

    if (NRF_USBD->EVENTS_USBEVENT != 0UL) {
        NRF_USBD->EVENTS_USBEVENT = 0UL;
        uint32_t cause = NRF_USBD->EVENTCAUSE;
        NRF_USBD->EVENTCAUSE = cause;
        if ((cause & USBD_EVENTCAUSE_ISOOUTCRC_Msk) != 0UL) {
            s_uac1_crc_errs++;
        }
        /* Keep LOWPOWER=0 so USB never locks in suspend before host USBRESET */
        if ((cause & (USBD_EVENTCAUSE_SUSPEND_Msk | USBD_EVENTCAUSE_RESUME_Msk)) != 0UL) {
            NRF_USBD->LOWPOWER = 0UL;
        }
    }

    if (NRF_USBD->EVENTS_EP0SETUP != 0UL) {
        NRF_USBD->EVENTS_EP0SETUP = 0UL;
        handle_uac1_ep0_setup();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[0] = 0UL;
        errata_199_dma_end(UAC1_DMA_EP0IN);
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[0] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[0] = 0UL;
        errata_199_dma_end(UAC1_DMA_EP0OUT);
        if (s_ep0_rx_req == UAC1_REQ_SET_CUR) {
            if (s_ep0_rx_cs == UAC1_FU_MUTE_CONTROL) {
                s_muted = (s_ep0_rx_buf[0] != 0U);
            } else if (s_ep0_rx_cs == UAC1_FU_VOLUME_CONTROL && s_ep0_rx_len >= 2U) {
                s_vol_q8 = (int16_t)((uint16_t)s_ep0_rx_buf[0] | ((uint16_t)s_ep0_rx_buf[1] << 8));
            }
            s_ep0_rx_req = 0U;
            s_ep0_rx_len = 0U;
            NRF_USBD->TASKS_EP0STATUS = 1UL;
        } else if (s_ep0_rx_req == HID_REQ_SET_REPORT) {
            if (s_ep0_rx_len == HAL_USBD_UAC1_HID_PKT_BYTES) {
                (void)sp1_ctrl_queue_push(s_ep0_rx_buf);
            }
            s_ep0_rx_req = 0U;
            s_ep0_rx_len = 0U;
            NRF_USBD->TASKS_EP0STATUS = 1UL;
        }
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_EP0DATADONE != 0UL) {
        NRF_USBD->EVENTS_EP0DATADONE = 0UL;
        if (s_ep0_rx_req == UAC1_REQ_SET_CUR || s_ep0_rx_req == HID_REQ_SET_REPORT) {
            /* Queue EP0OUT EasyDMA; serialized by uac1_pump_dma (PS 6.35.10) */
            s_ep0_out_pending = true;
            uac1_pump_dma();
        } else {
            uint16_t sent = (uint16_t)((s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem);
            s_ep0_tx_off += sent;
            s_ep0_tx_rem -= sent;
            if (s_ep0_tx_rem > 0U) {
                uint16_t next = (s_ep0_tx_rem > 64U) ? 64U : s_ep0_tx_rem;
                s_ep0_in_pending_len = next;
                s_ep0_in_pending = true;
                uac1_pump_dma();
            } else if (s_ep0_tx_need_zlp) {
                s_ep0_tx_need_zlp = false;
                s_ep0_tx_off = 0U;
                s_ep0_in_pending_len = 0U;
                s_ep0_in_pending = true;
                uac1_pump_dma();
            } else {
                NRF_USBD->TASKS_EP0STATUS = 1UL;
            }
        }
    }

    if (NRF_USBD->EVENTS_SOF != 0UL) {
        NRF_USBD->EVENTS_SOF = 0UL;
        if (s_streaming) {
            if (s_profile == HAL_USBD_UAC1_PROF_PLAYBACK_FB) {
                /* Refresh 10.14 feedback every SOF: nRF52840 USBD discards unsent ISOIN on next SOF */
                s_fb_pending = true;
            }
            /* Queue ISOOUT even if another EasyDMA channel is active (never drop 1 ms audio packet) */
            uint32_t iso_sz = NRF_USBD->SIZE_ISOOUT;
            bool valid_audio = ((iso_sz & (1UL << 16)) == 0UL) &&
                               iso_sz >= 4U && iso_sz <= UAC1_MAX_ISO_PKT_BYTES;
            if (valid_audio) {
                if (s_iso_out_pending) {
                    s_uac1_pkt_drops++;
                }
                s_iso_out_pending_sz = (uint16_t)iso_sz;
                s_iso_out_pending = true;
            }
        }
        if (s_cap_streaming && s_profile != HAL_USBD_UAC1_PROF_PLAYBACK_FB &&
            (s_uac1_dma_mask & UAC1_DMA_ISOIN) == 0UL) {
            uint16_t nf = uac1_pack_capture_sof();
            s_cap_isoin_bytes = (uint16_t)(nf * 4U);
            s_cap_isoin_pending = true;
        }
        if (s_streaming || s_cap_streaming) {
            uac1_pump_dma();
        }
    }

    if (NRF_USBD->EVENTS_ENDISOOUT != 0UL) {
        NRF_USBD->EVENTS_ENDISOOUT = 0UL;
        errata_199_dma_end(UAC1_DMA_ISOOUT);
        uint32_t amt = NRF_USBD->ISOOUT.AMOUNT;
        size_t n_frames = (size_t)(amt / 4U);
        if (n_frames > 0U) {
            if (ring_push_pcm16((const int16_t *)s_iso_out_buf, n_frames) < n_frames) {
                s_uac1_overruns++;
            }
        }
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDISOIN != 0UL) {
        NRF_USBD->EVENTS_ENDISOIN = 0UL;
        errata_199_dma_end(UAC1_DMA_ISOIN);
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_MIDI_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_MIDI_IDX] = 0UL;
        errata_199_dma_end(UAC1_DMA_MIDI_IN);
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_MIDI_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_MIDI_IDX] = 0UL;
        errata_199_dma_end(UAC1_DMA_MIDI_OUT);
        uint32_t amt = NRF_USBD->EPOUT[UAC1_EP_MIDI_IDX].AMOUNT;
        for (uint32_t i = 0U; i + 4U <= amt; i += 4U) {
            (void)midi_ring_push(&s_midi_rx_ring, &s_midi_out_dma[i]);
        }
        NRF_USBD->SIZE_EPOUT[UAC1_EP_MIDI_IDX] = 0UL;
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_HID_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPIN[UAC1_EP_HID_IDX] = 0UL;
        errata_199_dma_end(UAC1_DMA_HID_IN);
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_HID_IDX] != 0UL) {
        NRF_USBD->EVENTS_ENDEPOUT[UAC1_EP_HID_IDX] = 0UL;
        errata_199_dma_end(UAC1_DMA_HID_OUT);
        if (NRF_USBD->EPOUT[UAC1_EP_HID_IDX].AMOUNT == HAL_USBD_UAC1_HID_PKT_BYTES) {
            (void)sp1_ctrl_queue_push(s_hid_out_dma);
        }
        NRF_USBD->SIZE_EPOUT[UAC1_EP_HID_IDX] = 0UL;
        uac1_pump_dma();
    }

    if (NRF_USBD->EVENTS_EPDATA != 0UL) {
        NRF_USBD->EVENTS_EPDATA = 0UL;
        uint32_t st = NRF_USBD->EPDATASTATUS;
        NRF_USBD->EPDATASTATUS = st;
        if ((st & (1UL << UAC1_EP_MIDI_IDX)) != 0UL) {
            s_midi_in_busy = false;
        }
        if ((st & (1UL << (16U + UAC1_EP_MIDI_IDX))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[UAC1_EP_MIDI_IDX];
            if (sz > sizeof(s_midi_out_dma)) sz = sizeof(s_midi_out_dma);
            if (sz >= 4U) {
                s_midi_out_pending_sz = (uint16_t)sz;
                s_midi_out_pending = true;
            } else {
                NRF_USBD->SIZE_EPOUT[UAC1_EP_MIDI_IDX] = 0UL;
            }
        }
        if ((st & (1UL << UAC1_EP_HID_IDX)) != 0UL) {
            s_hid_in_busy = false;
        }
        if ((st & (1UL << (16U + UAC1_EP_HID_IDX))) != 0UL) {
            uint32_t sz = NRF_USBD->SIZE_EPOUT[UAC1_EP_HID_IDX];
            if (sz >= HAL_USBD_UAC1_HID_PKT_BYTES) {
                s_hid_out_pending_sz = HAL_USBD_UAC1_HID_PKT_BYTES;
                s_hid_out_pending = true;
            } else {
                NRF_USBD->SIZE_EPOUT[UAC1_EP_HID_IDX] = 0UL;
            }
        }
        uac1_pump_dma();
    }
}

void hal_usbd_uac1_init_profile(hal_usbd_uac1_profile_t profile) {
    s_profile = profile;
    s_uac1_active = true;
    s_streaming = false;
    s_cap_streaming = false;
    s_configured = false;
    s_alt_if1 = 0U;
    s_alt_if2 = 0U;
    s_muted = false;
    s_usbd_enabled = false;
    s_midi_in_busy = false;
    s_midi_out_pending = false;
    s_midi_tx_ring.head = s_midi_tx_ring.tail = 0U;
    s_midi_rx_ring.head = s_midi_rx_ring.tail = 0U;
    ring_reset();
    cap_ring_reset();
    format_uac1_serial();
    update_uac1_dev_desc();
    uac1_power_up();
}

void hal_usbd_uac1_init(void) {
    hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_PLAYBACK_FB);
}

void hal_usbd_uac1_poll(void) {
    bool vbus = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0UL;
    if (vbus && !s_usbd_enabled) {
        uac1_power_up();
    } else if (!vbus && s_usbd_enabled) {
        NRF_USBD->USBPULLUP = 0UL;
        NRF_USBD->ENABLE = 0UL;
        s_usbd_enabled = false;
        s_configured = false;
        s_streaming = false;
        s_cap_streaming = false;
        s_fb_pending = false;
        s_cap_isoin_pending = false;
        s_iso_out_pending = false;
        s_midi_in_busy = false;
        s_midi_out_pending = false;
        s_ep0_in_pending = false;
        s_ep0_out_pending = false;
        s_hid_in_busy = false;
        s_hid_in_dirty = false;
        s_hid_out_pending = false;
        s_alt_if1 = 0U;
        s_alt_if2 = 0U;
        s_uac1_dma_mask = 0UL;
        *(volatile uint32_t *)0x40027C1CUL = 0x00000000UL;
    }

    uint32_t now = bsp_millis();
    if ((uint32_t)(now - s_uac1_last_log_ms) >= 1000U) {
        uint32_t crc = s_uac1_crc_errs;
        uint32_t drp = s_uac1_pkt_drops;
        uint32_t ovr = s_uac1_overruns;
        uint32_t und = s_uac1_underruns;
        if (crc != s_uac1_log_crc || drp != s_uac1_log_drop ||
            ovr != s_uac1_log_ovr || und != s_uac1_log_und) {
            s_uac1_last_log_ms = now;
            if (crc != s_uac1_log_crc) { s_uac1_log_crc = crc; hal_diag_log_kv("UAC crc", crc); }
            if (drp != s_uac1_log_drop) { s_uac1_log_drop = drp; hal_diag_log_kv("UAC drop", drp); }
            if (ovr != s_uac1_log_ovr) { s_uac1_log_ovr = ovr; hal_diag_log_kv("UAC ovr", ovr); }
            if (und != s_uac1_log_und) { s_uac1_log_und = und; hal_diag_log_kv("UAC und", und); }
        }
    }
    if (s_configured && ((s_hid_in_dirty && !s_hid_in_busy) ||
                         (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI &&
                          !s_midi_in_busy && s_midi_tx_ring.head != s_midi_tx_ring.tail))) {
        uint32_t pm = __get_PRIMASK();
        __disable_irq();
        uac1_pump_dma();
        __set_PRIMASK(pm);
    }
}

bool hal_usbd_uac1_midi_is_active(void) {
    return s_uac1_active && s_configured && (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI);
}

bool hal_usbd_uac1_midi_send_packet(const uint8_t pkt4[4]) {
    if (!hal_usbd_uac1_midi_is_active() || !pkt4) {
        return false;
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    bool ok = midi_ring_push(&s_midi_tx_ring, pkt4);
    if (ok) {
        uac1_pump_dma();
    }
    __set_PRIMASK(pm);
    return ok;
}

bool hal_usbd_uac1_midi_poll_rx(uint8_t pkt4_out[4]) {
    if (!hal_usbd_uac1_midi_is_active() || !pkt4_out) {
        return false;
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    bool ok = midi_ring_pop(&s_midi_rx_ring, pkt4_out);
    __set_PRIMASK(pm);
    return ok;
}

bool hal_usbd_uac1_hid_send(const uint8_t pkt32[HAL_USBD_UAC1_HID_PKT_BYTES]) {
    if (!pkt32 || !s_configured) {
        return false;
    }
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    memcpy(s_hid_in_stage, pkt32, HAL_USBD_UAC1_HID_PKT_BYTES);
    s_hid_in_dirty = true;
    uac1_pump_dma();
    __set_PRIMASK(pm);
    return true;
}

#else /* DUBSPECIAL_HOST_TEST */

static uint8_t s_host_hid_in_buf[HAL_USBD_UAC1_HID_PKT_BYTES];
static bool s_host_hid_in_valid = false;
static bool s_host_configured = false;

bool hal_usbd_uac1_hid_send(const uint8_t pkt32[HAL_USBD_UAC1_HID_PKT_BYTES]) {
    if (!pkt32 || !s_uac1_active) {
        return false;
    }
    memcpy(s_host_hid_in_buf, pkt32, HAL_USBD_UAC1_HID_PKT_BYTES);
    s_host_hid_in_valid = true;
    return true;
}

bool hal_usbd_uac1_host_pop_hid_in(uint8_t out32[HAL_USBD_UAC1_HID_PKT_BYTES]) {
    if (!out32 || !s_host_hid_in_valid) {
        return false;
    }
    memcpy(out32, s_host_hid_in_buf, HAL_USBD_UAC1_HID_PKT_BYTES);
    s_host_hid_in_valid = false;
    return true;
}

bool hal_usbd_uac1_host_push_hid_out(const uint8_t in32[HAL_USBD_UAC1_HID_PKT_BYTES]) {
    return sp1_ctrl_queue_push(in32);
}

void hal_usbd_uac1_init_profile(hal_usbd_uac1_profile_t profile) {
    s_profile = profile;
    s_uac1_active = true;
    s_host_configured = true;
    s_streaming = false;
    s_cap_streaming = false;
    s_muted = false;
    s_midi_tx_ring.head = s_midi_tx_ring.tail = 0U;
    s_midi_rx_ring.head = s_midi_rx_ring.tail = 0U;
    ring_reset();
    cap_ring_reset();
    update_uac1_dev_desc();
}

void hal_usbd_uac1_init(void) {
    hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_PLAYBACK_FB);
}

void hal_usbd_uac1_poll(void) {}

bool hal_usbd_uac1_midi_is_active(void) {
    return s_uac1_active && s_host_configured && (s_profile == HAL_USBD_UAC1_PROF_CAPTURE_MIDI);
}

bool hal_usbd_uac1_midi_send_packet(const uint8_t pkt4[4]) {
    if (!hal_usbd_uac1_midi_is_active() || !pkt4) {
        return false;
    }
    return midi_ring_push(&s_midi_tx_ring, pkt4);
}

bool hal_usbd_uac1_midi_poll_rx(uint8_t pkt4_out[4]) {
    if (!hal_usbd_uac1_midi_is_active() || !pkt4_out) {
        return false;
    }
    return midi_ring_pop(&s_midi_rx_ring, pkt4_out);
}

bool hal_usbd_uac1_host_pop_midi_tx(uint8_t pkt4_out[4]) {
    if (!pkt4_out) return false;
    return midi_ring_pop(&s_midi_tx_ring, pkt4_out);
}

bool hal_usbd_uac1_host_push_midi_rx(const uint8_t pkt4[4]) {
    if (!pkt4) return false;
    return midi_ring_push(&s_midi_rx_ring, pkt4);
}

void hal_usbd_uac1_host_reset(void) {
    s_profile = HAL_USBD_UAC1_PROF_PLAYBACK_FB;
    s_uac1_active = false;
    s_host_configured = false;
    s_streaming = false;
    s_cap_streaming = false;
    s_muted = false;
    s_vol_q8 = 1024;
    s_vol_gain_smooth = 1.584893f;
    s_host_hid_in_valid = false;
    s_midi_tx_ring.head = s_midi_tx_ring.tail = 0U;
    s_midi_rx_ring.head = s_midi_rx_ring.tail = 0U;
    memset(s_host_hid_in_buf, 0, sizeof(s_host_hid_in_buf));
    ring_reset();
    cap_ring_reset();
    update_uac1_dev_desc();
}

void hal_usbd_uac1_host_set_streaming(bool streaming) {
    s_streaming = streaming;
}

void hal_usbd_uac1_host_set_capture_streaming(bool streaming) {
    s_cap_streaming = streaming;
    if (streaming) {
        cap_ring_reset();
    }
}

void hal_usbd_uac1_host_set_muted(bool muted) {
    s_muted = muted;
}

void hal_usbd_uac1_host_set_vol_q8(int16_t vol_q8) {
    s_vol_q8 = vol_q8;
}

size_t hal_usbd_uac1_host_push_pcm16(const int16_t *interleaved_lr, size_t frames) {
    return ring_push_pcm16(interleaved_lr, frames);
}

uint32_t hal_usbd_uac1_host_ring_fill(void) {
    return ring_fill_unlocked();
}

uint32_t hal_usbd_uac1_host_feedback_10_14(void) {
    return s_feedback_10_14;
}

float hal_usbd_uac1_host_rate_ratio(void) {
    return s_last_rate;
}

uint32_t hal_usbd_uac1_host_capture_ring_fill(void) {
    return cap_ring_fill_unlocked();
}

size_t hal_usbd_uac1_host_pop_capture_pcm16(int16_t *out_interleaved_lr, size_t max_frames) {
    if (!out_interleaved_lr || max_frames == 0U) return 0U;
    uint32_t wr = s_cap_wr;
    uint32_t rd = s_cap_rd;
    size_t popped = 0U;
    while (popped < max_frames && rd != wr) {
        out_interleaved_lr[popped * 2U + 0U] = s_cap_ring[rd * 2U + 0U];
        out_interleaved_lr[popped * 2U + 1U] = s_cap_ring[rd * 2U + 1U];
        rd = (rd + 1U) & UAC1_CAP_RING_MASK;
        popped++;
    }
    s_cap_rd = rd;
    return popped;
}

uint16_t hal_usbd_uac1_host_step_capture_sof(int16_t *out_interleaved_lr) {
    uint16_t nf = uac1_pack_capture_sof();
    if (out_interleaved_lr) {
        for (uint16_t i = 0U; i < nf; i++) {
            uint16_t lo_l = s_isoin_tx_buf[i * 4U + 0U];
            uint16_t hi_l = s_isoin_tx_buf[i * 4U + 1U];
            uint16_t lo_r = s_isoin_tx_buf[i * 4U + 2U];
            uint16_t hi_r = s_isoin_tx_buf[i * 4U + 3U];
            out_interleaved_lr[i * 2U + 0U] = (int16_t)(lo_l | (hi_l << 8));
            out_interleaved_lr[i * 2U + 1U] = (int16_t)(lo_r | (hi_r << 8));
        }
    }
    return nf;
}

#endif /* DUBSPECIAL_HOST_TEST */
