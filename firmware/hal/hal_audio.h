/*
 * dub+special SP-1 Audio HAL
 * - TWIM0 (P1.11 SCL, P1.07 SDA) -> CS42L42 (0x48, RST P0.15) & TAS2505 (0x18, RST P0.09)
 * - 3.072 MHz Oscillator (OSC_EN P0.13)
 * - I2S 48 kHz stereo DMA (SCK P0.12, LRCK P0.11 master from CS42L42, SDOUT P1.09)
 * - Optional software HP mute hook: hal_audio_set_hp_midi_guard(bool)
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_AUDIO_H
#define HAL_AUDIO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define HAL_AUDIO_SAMPLE_RATE    48000U
#define HAL_AUDIO_BLOCK_FRAMES   128U
#define HAL_AUDIO_NVS_KEY_VOLUME 0x0004U

typedef void (*hal_audio_cb_t)(int32_t *stereo_lr_out, size_t frames, void *user_ctx);

bool hal_audio_init(hal_audio_cb_t cb, void *user_ctx);
void hal_audio_start(void);
void hal_audio_stop(void);
/* Renders the next free I2S DMA buffer from main() context. Returns true if a buffer was rendered. */
bool hal_audio_service(void);
/* Lock-free peek indicating whether a DMA TX buffer needs refilling. */
bool hal_audio_needs_fill(void);

/* Volume: 0 (mute) .. 100 (0 dB / nominal max) */
void hal_audio_set_volume(uint8_t vol_pct);
uint8_t hal_audio_get_volume(void);
float hal_audio_get_volume_gain(void);
uint8_t hal_audio_restore_volume_nvs(uint8_t default_pct);
bool hal_audio_save_volume_nvs(void);
void hal_audio_set_speaker_enabled(bool enable);
void hal_audio_poll_jack(void);
bool hal_audio_is_hp_plugged(void);

/* Software headphone output mute/power-down hook (legacy guard):
 * Per timknapen/SP-1-dev, CS42L42 is wired ONLY to the center 3.5mm headphone
 * jack, while the right 3.5mm MIDI/PO-sync jack (P0.20 Tip / P0.23 Ring PNP)
 * is a separate connector wired directly to the MCU. Calling this mutes and
 * powers down the CS42L42 headphone driver via I2C while keeping I2S clocks alive. */
void hal_audio_set_hp_midi_guard(bool trs_midi_active);
bool hal_audio_is_hp_midi_guarded(void);

/* Bluetooth Classic A2DP Audio OUT priority mute:
 * Mutes CS42L42 headphone DAC and TAS2505 speaker while KEEPING CS42L42
 * I2S master clocks running so the CYBT-353027-02 continues receiving 48 kHz audio. */
void hal_audio_set_bt_out_mute(bool bt_active);
bool hal_audio_is_bt_out_muted(void);

/* Optional low-level I2C register access for diagnostics */
bool hal_audio_i2c_write(uint8_t addr7, const uint8_t *buf, size_t len);
bool hal_audio_i2c_read_reg(uint8_t addr7, uint8_t reg, uint8_t *val);

#ifdef DUBSPECIAL_HOST_TEST
void hal_audio_host_pump(int32_t *stereo_lr_out, size_t frames);
bool hal_audio_host_is_running(void);
bool hal_audio_host_speaker_enabled(void);
void hal_audio_host_set_hp_plugged(bool plugged);
bool hal_audio_host_speaker_active(void);
#endif

#endif /* HAL_AUDIO_H */
