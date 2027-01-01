/*
 * (   (  ( dub+special )  )   ) — Class-Compliant USB Audio Class 1.0 (UAC1) HAL
 *
 * Mode-aware Option B UAC1 profiles (single nRF52840 ISOOUT 0x08 / ISOIN 0x88):
 * - HAL_USBD_UAC1_PROF_PLAYBACK_FB    (UI M1, PID 0x5352): Playback ISOOUT 0x08 +
 *   10.14 Explicit Feedback ISOIN 0x88 + IF2 WebHID (preserves 1:1 lock & zero iOS mic-hijack)
 * - HAL_USBD_UAC1_PROF_CAPTURE_MIDI   (UI M2, PID 0x5353, DS-17): Composite IAD
 *   Capture ISOIN 0x88 (48 kHz / 16-bit stereo) + EP1 USB-MIDI + IF4 WebHID
 * - HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE (UI M3, PID 0x5354, DS-06): Simultaneous
 *   Adaptive Playback ISOOUT 0x08 + Capture ISOIN 0x88 (ISOSPLIT=0x0080) + IF3 WebHID
 *
 * Clock-drift regulation architecture inspired by ryanmgilmore/sp1-usb-audio
 * (Apache-2.0); see ATTRIBUTIONS.md.
 *
 * NOTE: VID 0x1209 / PID 0x5352..0x5354 are local development IDs (not registered on
 * pid.codes). Obtain officially assigned PIDs before public release.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_USBD_UAC1_H
#define HAL_USBD_UAC1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_USBD_UAC1_VID              0x1209U
#define HAL_USBD_UAC1_PID              0x5352U
#define HAL_USBD_UAC1_PID_CAPTURE_MIDI 0x5353U
#define HAL_USBD_UAC1_PID_BIDIR        0x5354U
#define HAL_USBD_UAC1_SAMPLE_RATE      48000U
#define HAL_USBD_UAC1_RING_FRAMES      2048U
#define HAL_USBD_UAC1_TARGET_FILL      512U  /* 10.67 ms low-latency target (prime @ 384 frames = 8.0 ms) */
#define HAL_USBD_UAC1_PRIME_FILL       384U
#define HAL_USBD_UAC1_CAP_RING_FRAMES  1024U
#define HAL_USBD_UAC1_CAP_TARGET_FILL  384U
#define HAL_USBD_UAC1_CAP_MAX_PKT_BYTES 196U /* up to 49 frames * 2 ch * 2 bytes */
#define HAL_USBD_UAC1_EP_ISO_OUT       0x08U
#define HAL_USBD_UAC1_EP_ISO_IN_FB     0x88U
#define HAL_USBD_UAC1_EP_MIDI_IN       0x81U
#define HAL_USBD_UAC1_EP_MIDI_OUT      0x01U
#define HAL_USBD_UAC1_EP_HID_IN        0x82U
#define HAL_USBD_UAC1_EP_HID_OUT       0x02U
#define HAL_USBD_UAC1_HID_PKT_BYTES    32U
#define HAL_USBD_UAC1_FB_NOMINAL       (48U << 14) /* 10.14 fixed-point: 48.0 frames/ms */

typedef enum {
    HAL_USBD_UAC1_PROF_PLAYBACK_FB    = 0, /* UI M1 (PID 0x5352) */
    HAL_USBD_UAC1_PROF_CAPTURE_MIDI   = 1, /* UI M2 (PID 0x5353, DS-17) */
    HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE = 2  /* UI M3 (PID 0x5354, DS-06) */
} hal_usbd_uac1_profile_t;

void hal_usbd_uac1_init(void);
void hal_usbd_uac1_init_profile(hal_usbd_uac1_profile_t profile);
void hal_usbd_uac1_deactivate(void);
hal_usbd_uac1_profile_t hal_usbd_uac1_get_profile(void);
void hal_usbd_uac1_poll(void);
bool hal_usbd_uac1_is_active(void);
bool hal_usbd_uac1_is_streaming(void);
bool hal_usbd_uac1_is_capture_streaming(void);
bool hal_usbd_uac1_is_fading(void);
bool hal_usbd_uac1_is_muted(void);
uint32_t hal_usbd_uac1_get_feedback_10_14(void);
uint32_t hal_usbd_uac1_get_ring_fill(void);
int8_t hal_usbd_uac1_get_vol_db(void);
bool hal_usbd_uac1_hid_send(const uint8_t pkt32[HAL_USBD_UAC1_HID_PKT_BYTES]);

/* Composite USB-MIDI helpers (used by hal_usbd_midi1 delegation in M2 CAPTURE_MIDI) */
bool hal_usbd_uac1_midi_is_active(void);
bool hal_usbd_uac1_midi_send_packet(const uint8_t pkt4[4]);
bool hal_usbd_uac1_midi_poll_rx(uint8_t pkt4_out[4]);

const uint8_t *hal_usbd_uac1_device_desc(size_t *out_len);
const uint8_t *hal_usbd_uac1_config_desc(size_t *out_len);
const uint8_t *hal_usbd_uac1_hid_report_desc(size_t *out_len);

/* Pull resampled, drift-locked stereo float audio [-1.0, +1.0] for M1/M3 playback.
 * Always fills `frames` samples (fading to silence smoothly on underrun/idle). */
size_t hal_usbd_uac1_read_resampled(float *out_l, float *out_r, size_t frames);
/* Advance the UAC1 consumer silently (~0.1% CPU) while another input (e.g. Mode 1 eMMC)
 * is active, keeping 10.14 feedback clock-locked and avoiding buffer overflow or stale audio. */
void hal_usbd_uac1_discard(size_t frames);
/* Push post-limiter stereo float audio (or NULL for zero silence) into SPSC capture ring
 * for ISOIN 0x88 streaming in M2 (CAPTURE_MIDI) and M3 (BIDIR_ADAPTIVE). */
void hal_usbd_uac1_write_capture(const float *in_l, const float *in_r, size_t frames);

#ifndef DUBSPECIAL_HOST_TEST
void hal_usbd_uac1_irq_handler(void);
#else
void hal_usbd_uac1_host_reset(void);
void hal_usbd_uac1_host_set_streaming(bool streaming);
void hal_usbd_uac1_host_set_capture_streaming(bool streaming);
void hal_usbd_uac1_host_set_muted(bool muted);
void hal_usbd_uac1_host_set_vol_q8(int16_t vol_q8);
size_t hal_usbd_uac1_host_push_pcm16(const int16_t *interleaved_lr, size_t frames);
uint32_t hal_usbd_uac1_host_ring_fill(void);
uint32_t hal_usbd_uac1_host_feedback_10_14(void);
float hal_usbd_uac1_host_rate_ratio(void);
uint32_t hal_usbd_uac1_host_capture_ring_fill(void);
size_t hal_usbd_uac1_host_pop_capture_pcm16(int16_t *out_interleaved_lr, size_t max_frames);
uint16_t hal_usbd_uac1_host_step_capture_sof(int16_t *out_interleaved_lr);
bool hal_usbd_uac1_host_pop_hid_in(uint8_t out32[HAL_USBD_UAC1_HID_PKT_BYTES]);
bool hal_usbd_uac1_host_push_hid_out(const uint8_t in32[HAL_USBD_UAC1_HID_PKT_BYTES]);
bool hal_usbd_uac1_host_pop_midi_tx(uint8_t pkt4_out[4]);
bool hal_usbd_uac1_host_push_midi_rx(const uint8_t pkt4[4]);
#endif

#endif /* HAL_USBD_UAC1_H */
