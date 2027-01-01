/*
 * dub+special SP-1 3.5mm TRS Type-A MIDI TX HAL (right 3.5mm MIDI/PO-sync jack)
 * - UARTE1 TX-only @ 31,250 baud on P0.20 (Tip) + P0.23 GPIO_ACTIVE_LOW Ring PNP
 *   (separate connector wired directly to MCU; center headphone jack is CS42L42-only)
 * - Two-tier priority TX ring: Tier 0 real-time (0xF8/0xFA/0xFB/0xFC) strictly
 *   preempts Tier 1 channel voice/CCs
 * - EVENTS_ENDTX byte pacing with TIMER2 1 us/tick safety timeout fallback
 * - Operates independently of CS42L42 headphones (simultaneous HP + TRS MIDI)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_TRS_MIDI_H
#define HAL_TRS_MIDI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void hal_trs_midi_init(void);
void hal_trs_midi_set_enabled(bool enable);
bool hal_trs_midi_is_enabled(void);

/* Enqueue 1..3 byte MIDI message (auto-routes >=0xF8 to Tier 0 RT, else Tier 1) */
bool hal_trs_midi_send(const uint8_t *msg, size_t len);
bool hal_trs_midi_send_realtime(uint8_t rt_byte);

uint32_t hal_trs_midi_tx_bytes(void);
uint32_t hal_trs_midi_drops(void);

#ifdef DUBSPECIAL_HOST_TEST
bool hal_trs_midi_host_pop_tx(uint8_t *out_byte);
void hal_trs_midi_host_step_us(uint32_t us);
size_t hal_trs_midi_host_queued_rt(void);
size_t hal_trs_midi_host_queued_voice(void);
#endif

#endif /* HAL_TRS_MIDI_H */
