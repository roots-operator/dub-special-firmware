/*
 * dub+special SP-1 Class-Compliant USB-MIDI 1.0 HAL (nRF52840 USBD)
 *
 * Features:
 * - USB 2.0 Full-Speed class-compliant USB-MIDI 1.0 (Audio Control + MIDIStreaming)
 * - USBREGSTATUS (VBUSDETECT / OUTPUTRDY) + HFXO sequencing
 * - Full EP0 control transfer state machine
 * - Nordic Errata 171 / 187 / 199 workarounds
 * - Runtime-configurable Unit A (VID 0x1209 PID 0x5350 "dub+special SP-1 #1")
 *   vs Unit B (VID 0x1209 PID 0x5351 "dub+special SP-1 #2") + NRF_FICR->DEVICEID serial
 *   + soft USBPULLUP re-enumeration
 *
 * NOTE: VID 0x1209 / PID 0x5350-0x5351 are local development IDs (not officially
 * registered on pid.codes). See ATTRIBUTIONS.md.
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_USBD_MIDI1_H
#define HAL_USBD_MIDI1_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_USBD_DEV_VID          0x1209U
#define HAL_USBD_UNIT_A_PID       0x5350U
#define HAL_USBD_UNIT_B_PID       0x5351U
#define HAL_USBD_MIDI1_EP_HID_IN  0x82U
#define HAL_USBD_MIDI1_EP_HID_OUT 0x02U
#define HAL_USBD_MIDI1_HID_PKT_BYTES 32U

typedef enum {
    HAL_USBD_UNIT_A = 0, /* VID 0x1209 PID 0x5350 "dub+special SP-1 #1" */
    HAL_USBD_UNIT_B = 1  /* VID 0x1209 PID 0x5351 "dub+special SP-1 #2" */
} hal_usbd_unit_t;

typedef struct {
    uint16_t vid;
    uint16_t pid;
    char     manufacturer[32];
    char     product[32];
    char     serial[20];
} hal_usbd_identity_t;

void hal_usbd_midi1_init(hal_usbd_unit_t unit);
void hal_usbd_midi1_set_unit(hal_usbd_unit_t unit);
hal_usbd_unit_t hal_usbd_midi1_get_unit(void);
void hal_usbd_midi1_get_identity(hal_usbd_identity_t *out);
const uint8_t *hal_usbd_midi1_device_desc(size_t *out_len);
const uint8_t *hal_usbd_midi1_config_desc(size_t *out_len);
const uint8_t *hal_usbd_midi1_hid_report_desc(size_t *out_len);
bool hal_usbd_midi1_hid_send(const uint8_t pkt32[HAL_USBD_MIDI1_HID_PKT_BYTES]);

void hal_usbd_midi1_poll(void);
bool hal_usbd_midi1_is_configured(void);
bool hal_usbd_midi1_is_vbus_present(void);
#ifndef DUBSPECIAL_HOST_TEST
void hal_usbd_midi1_irq_handler(void);
#endif

/* Send 1..3 byte MIDI message packed into a 4-byte USB-MIDI Event Packet */
bool hal_usbd_midi1_send_msg(const uint8_t *msg, size_t len);
bool hal_usbd_midi1_send_packet(const uint8_t pkt4[4]);
bool hal_usbd_midi1_poll_rx(uint8_t pkt4_out[4]);

/* Helper: unpack a 4-byte USB-MIDI Event Packet to 1..3 raw MIDI bytes */
size_t hal_usbd_midi1_unpack_packet(const uint8_t pkt4[4], uint8_t msg_out[3]);

#ifdef DUBSPECIAL_HOST_TEST
void hal_usbd_midi1_host_set_configured(bool configured);
void hal_usbd_midi1_host_set_device_id(uint32_t id_hi, uint32_t id_lo);
bool hal_usbd_midi1_host_pop_tx(uint8_t pkt4_out[4]);
bool hal_usbd_midi1_host_push_rx(const uint8_t pkt4[4]);
bool hal_usbd_midi1_host_pop_hid_in(uint8_t out32[HAL_USBD_MIDI1_HID_PKT_BYTES]);
bool hal_usbd_midi1_host_push_hid_out(const uint8_t in32[HAL_USBD_MIDI1_HID_PKT_BYTES]);
#endif

#endif /* HAL_USBD_MIDI1_H */
