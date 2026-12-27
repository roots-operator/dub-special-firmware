/*
 * (   (  ( dub+special )  )   ) — Class-Compliant USB Audio Class 1.0 (UAC1) HAL
 *
 * Exposes Mode 2 as a driverless 48 kHz / 16-bit stereo USB audio output device
 * ("dub+special SP-1 FX", VID 0x1209, local dev PID 0x5352) with:
 * - Asynchronous ISOOUT endpoint (0x08, max 196 B/ms)
 * - Explicit 10.14 feedback ISOIN endpoint (0x88, 3 bytes)
 * - 2,048-frame stereo ring buffer (8 KB SRAM)
 * - PI-controlled 4-point Hermite adaptive rate tracker (zero-click drift lock)
 *
 * Clock-drift regulation architecture inspired by ryanmgilmore/sp1-usb-audio
 * (Apache-2.0); see ATTRIBUTIONS.md.
 *
 * NOTE: VID 0x1209 / PID 0x5352 is a local development ID (not registered on
 * pid.codes). Obtain an officially assigned PID before public release.
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_USBD_UAC1_H
#define HAL_USBD_UAC1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_USBD_UAC1_VID          0x1209U
#define HAL_USBD_UAC1_PID          0x5352U
#define HAL_USBD_UAC1_SAMPLE_RATE  48000U
#define HAL_USBD_UAC1_RING_FRAMES  2048U
#define HAL_USBD_UAC1_TARGET_FILL  512U  /* 10.67 ms low-latency target (prime @ 384 frames = 8.0 ms) */
#define HAL_USBD_UAC1_PRIME_FILL   384U
#define HAL_USBD_UAC1_EP_ISO_OUT   0x08U
#define HAL_USBD_UAC1_EP_ISO_IN_FB 0x88U
#define HAL_USBD_UAC1_EP_HID_IN    0x82U
#define HAL_USBD_UAC1_EP_HID_OUT   0x02U
#define HAL_USBD_UAC1_HID_PKT_BYTES 32U
#define HAL_USBD_UAC1_FB_NOMINAL   (48U << 14) /* 10.14 fixed-point: 48.0 frames/ms */

void hal_usbd_uac1_init(void);
void hal_usbd_uac1_poll(void);
bool hal_usbd_uac1_is_active(void);
bool hal_usbd_uac1_is_streaming(void);
bool hal_usbd_uac1_is_fading(void);
bool hal_usbd_uac1_is_muted(void);
uint32_t hal_usbd_uac1_get_feedback_10_14(void);
uint32_t hal_usbd_uac1_get_ring_fill(void);
int8_t hal_usbd_uac1_get_vol_db(void);
bool hal_usbd_uac1_hid_send(const uint8_t pkt32[HAL_USBD_UAC1_HID_PKT_BYTES]);

const uint8_t *hal_usbd_uac1_device_desc(size_t *out_len);
const uint8_t *hal_usbd_uac1_config_desc(size_t *out_len);
const uint8_t *hal_usbd_uac1_hid_report_desc(size_t *out_len);

/* Pull resampled, drift-locked stereo float audio [-1.0, +1.0] for Mode 2 FX.
 * Always fills `frames` samples (fading to silence smoothly on underrun/idle). */
size_t hal_usbd_uac1_read_resampled(float *out_l, float *out_r, size_t frames);
/* Advance the UAC1 consumer silently (~0.1% CPU) while another input (e.g. Mode 1 eMMC)
 * is active, keeping 10.14 feedback clock-locked and avoiding buffer overflow or stale audio. */
void hal_usbd_uac1_discard(size_t frames);

#ifndef DUBSPECIAL_HOST_TEST
void hal_usbd_uac1_irq_handler(void);
#else
void hal_usbd_uac1_host_reset(void);
void hal_usbd_uac1_host_set_streaming(bool streaming);
void hal_usbd_uac1_host_set_muted(bool muted);
void hal_usbd_uac1_host_set_vol_q8(int16_t vol_q8);
size_t hal_usbd_uac1_host_push_pcm16(const int16_t *interleaved_lr, size_t frames);
uint32_t hal_usbd_uac1_host_ring_fill(void);
uint32_t hal_usbd_uac1_host_feedback_10_14(void);
float hal_usbd_uac1_host_rate_ratio(void);
bool hal_usbd_uac1_host_pop_hid_in(uint8_t out32[HAL_USBD_UAC1_HID_PKT_BYTES]);
bool hal_usbd_uac1_host_push_hid_out(const uint8_t in32[HAL_USBD_UAC1_HID_PKT_BYTES]);
#endif

#endif /* HAL_USBD_UAC1_H */
