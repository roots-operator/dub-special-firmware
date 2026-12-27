/*
 * (   (  ( dub+special )  )   ) — Host Hardware Simulation Harness
 *
 * Provides deterministic host-side simulation of eMMC stock albums,
 * SAADC faders/buttons, USB-MIDI 1.0 TX/RX, TRS Type-A UART TX,
 * and dual-SP-1 unit enumeration for test_modes_suite.c.
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_TESTS_HAL_HOST_SIM_H
#define SP1_TESTS_HAL_HOST_SIM_H

#include "../firmware/bsp/bsp_sp1.h"
#include "../firmware/hal/hal_audio.h"
#include "../firmware/hal/hal_charger.h"
#include "../firmware/hal/hal_emmc.h"
#include "../firmware/hal/hal_leds.h"
#include "../firmware/hal/hal_nvs.h"
#include "../firmware/hal/hal_saadc.h"
#include "../firmware/hal/hal_trs_midi.h"
#include "../firmware/hal/hal_usbd_midi1.h"
#include "../firmware/hal/midi_router.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t data[3];
    size_t  len;
    uint8_t raw_pkt4[4];
} host_midi_msg_t;

typedef struct {
    const char *artist;
    const char *title;
    uint32_t    length_sectors;
    /* Optional per-stem 24-bit sample generator values (4 stems, L/R) */
    int32_t     stem_const_l[4];
    int32_t     stem_const_r[4];
    uint8_t     led_env[4];
    uint16_t    clock_frame_offset; /* < 340 if tick present, else 0xFFFF */
    uint16_t    tempo_raw;
} host_sim_song_spec_t;

void hal_host_sim_reset(void);
void hal_host_sim_advance_ms(uint32_t delta_ms);

/* Build a byte-exact stock eMMC image into caller-supplied buffer (returns bytes used) */
size_t hal_host_sim_build_stock_emmc(uint8_t *buf,
                                     size_t buf_cap,
                                     const char *album_title,
                                     const host_sim_song_spec_t *songs,
                                     uint8_t num_songs);

/* USB-MIDI 1.0 TX/RX helpers */
size_t hal_host_sim_drain_usb_midi(host_midi_msg_t *out_msgs, size_t max_msgs);
bool   hal_host_sim_push_usb_midi(const uint8_t *msg, size_t len);
bool   hal_host_sim_push_usb_sysex(const uint8_t *sysex, size_t len);
size_t hal_host_sim_drain_usb_sysex(uint8_t *out_buf, size_t max_len);

/* TRS Type-A UART TX drain (advances 320 us/byte pacing) */
size_t hal_host_sim_drain_trs_bytes(uint8_t *out_bytes, size_t max_bytes);

#ifdef __cplusplus
}
#endif

#endif /* SP1_TESTS_HAL_HOST_SIM_H */
