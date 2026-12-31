/*
 * (   (  ( dub+special )  )   ) — Host Hardware Simulation Harness
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "hal_host_sim.h"
#include "../firmware/modes/emmc_stock_reader.h"
#include <string.h>

static void write_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)(v >> 8);
}

static void write_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

void hal_host_sim_reset(void) {
    bsp_early_init();
    hal_leds_init();
    hal_saadc_init();
    hal_charger_host_reset();
    hal_charger_init();
    hal_nvs_host_reset();
    hal_emmc_host_set_backing(NULL, 0U);
    hal_audio_init(NULL, NULL);
    hal_audio_set_volume(75U);
    hal_audio_set_speaker_enabled(true);
    hal_audio_set_hp_midi_guard(false);
    hal_audio_host_set_hp_plugged(false);
    hal_trs_midi_init();
    hal_usbd_midi1_init(HAL_USBD_UNIT_A);
    hal_usbd_midi1_host_set_configured(true);
    midi_router_init();

    float zero_faders[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    hal_saadc_host_set_faders(zero_faders);
    hal_saadc_host_set_buttons(0U);
    hal_saadc_host_set_vbat_mv(4100U);
    hal_charger_host_set_pins(true, false);
    bsp_host_set_fn_button(false);
}

void hal_host_sim_advance_ms(uint32_t delta_ms) {
    bsp_host_advance_millis(delta_ms);
}

size_t hal_host_sim_build_stock_emmc(uint8_t *buf,
                                     size_t buf_cap,
                                     const char *album_title,
                                     const host_sim_song_spec_t *songs,
                                     uint8_t num_songs) {
    if (!buf || !songs || num_songs == 0U || num_songs > EMMC_STOCK_MAX_SONGS) {
        return 0U;
    }

    static const uint8_t BLOCK_ORDER[4] = { 0U, 2U, 1U, 3U };
    static const char MAGIC[] = "ALBUM_PRESENT";

    uint32_t cursor = 1U;
    for (uint8_t i = 0U; i < num_songs; i++) {
        cursor += songs[i].length_sectors;
    }
    uint32_t album_len = cursor + 1U; /* Metadata(1) + Songs + EndMarker(1) */
    size_t total_bytes = (size_t)album_len * EMMC_STOCK_SECTOR_SIZE;
    if (total_bytes > buf_cap) {
        return 0U;
    }

    /* Sector 0: pre-filled with 'X' (0x58) */
    memset(buf, 0x58, EMMC_STOCK_SECTOR_SIZE);
    memcpy(&buf[0], MAGIC, 13U);
    write_le32(&buf[13], album_len);
    buf[17] = num_songs;
    memset(&buf[18], 0, 64U);
    if (album_title) {
        strncpy((char *)&buf[18], album_title, 57U);
    }

    cursor = 1U;
    for (uint8_t s = 0U; s < num_songs; s++) {
        size_t off = 82U + (size_t)s * 136U;
        write_le32(&buf[off + 0U], cursor);
        write_le32(&buf[off + 4U], songs[s].length_sectors);
        memset(&buf[off + 8U], 0, 128U);
        strncpy((char *)&buf[off + 8U], songs[s].artist ? songs[s].artist : "unknown", 57U);
        strncpy((char *)&buf[off + 72U], songs[s].title ? songs[s].title : "untitled", 57U);

        /* Encode audio sectors for this song */
        for (uint32_t rel = 0U; rel < songs[s].length_sectors; rel++) {
            uint8_t *sec = &buf[(size_t)(cursor + rel) * EMMC_STOCK_SECTOR_SIZE];
            memset(sec, 0, EMMC_STOCK_SECTOR_SIZE);

            for (uint16_t frame = 0U; frame < EMMC_STOCK_FRAMES_PER_SECTOR; frame++) {
                uint32_t block_id = BLOCK_ORDER[frame & 3U];
                uint32_t dst_frame = (EMMC_STOCK_BLOCK_SIZE * block_id) + (24U * (uint32_t)(frame >> 2));
                for (uint8_t stem = 0U; stem < 4U; stem++) {
                    uint32_t lu = (uint32_t)songs[s].stem_const_l[stem] & 0x00FFFFFFUL;
                    uint32_t ru = (uint32_t)songs[s].stem_const_r[stem] & 0x00FFFFFFUL;
                    uint8_t *dst = &sec[dst_frame + (uint32_t)stem * 6U];
                    /* [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid] */
                    dst[0] = (uint8_t)((lu >> 8) & 0xFFU);
                    dst[1] = (uint8_t)((lu >> 16) & 0xFFU);
                    dst[2] = (uint8_t)((ru >> 16) & 0xFFU);
                    dst[3] = (uint8_t)(lu & 0xFFU);
                    dst[4] = (uint8_t)(ru & 0xFFU);
                    dst[5] = (uint8_t)((ru >> 8) & 0xFFU);
                }
            }

            /* Block-0 tail metadata (bytes 2040..2047) */
            if (songs[s].clock_frame_offset < EMMC_STOCK_FRAMES_PER_SECTOR) {
                uint16_t clk = (uint16_t)(((rel % 96U) * 512U) + songs[s].clock_frame_offset);
                write_le16(&sec[2040], clk);
                write_le16(&sec[2042], songs[s].tempo_raw ? songs[s].tempo_raw : 1500U);
            } else {
                write_le16(&sec[2040], 0xFFFFU);
                write_le16(&sec[2042], 0x0000U);
            }
            memcpy(&sec[2044], songs[s].led_env, 4U);
        }

        cursor += songs[s].length_sectors;
    }

    /* Final end-of-album marker sector at (album_len - 1) */
    uint8_t *end_sec = &buf[(size_t)(album_len - 1U) * EMMC_STOCK_SECTOR_SIZE];
    memset(end_sec, 0, EMMC_STOCK_SECTOR_SIZE);
    memcpy(&end_sec[EMMC_STOCK_SECTOR_SIZE - 13U], MAGIC, 13U);

    return total_bytes;
}

size_t hal_host_sim_drain_usb_midi(host_midi_msg_t *out_msgs, size_t max_msgs) {
    size_t count = 0U;
    uint8_t pkt4[4];
    while (count < max_msgs && hal_usbd_midi1_host_pop_tx(pkt4)) {
        out_msgs[count].len = hal_usbd_midi1_unpack_packet(pkt4, out_msgs[count].data);
        memcpy(out_msgs[count].raw_pkt4, pkt4, 4U);
        count++;
    }
    return count;
}

bool hal_host_sim_push_usb_midi(const uint8_t *msg, size_t len) {
    if (!msg || len == 0U || len > 3U) return false;
    uint8_t pkt4[4] = { 0U, msg[0], (len > 1U) ? msg[1] : 0U, (len > 2U) ? msg[2] : 0U };
    uint8_t s = msg[0];
    if (s >= 0xF8U) {
        pkt4[0] = 0x0FU;
    } else if (s >= 0x80U && s <= 0xEFU) {
        pkt4[0] = (uint8_t)(s >> 4);
    } else {
        return false;
    }
    return hal_usbd_midi1_host_push_rx(pkt4);
}

bool hal_host_sim_push_usb_sysex(const uint8_t *sysex, size_t len) {
    if (!sysex || len < 2U) return false;
    size_t off = 0U;
    while (off < len) {
        size_t rem = len - off;
        uint8_t pkt4[4] = { 0U, 0U, 0U, 0U };
        if (rem > 3U) {
            pkt4[0] = 0x04U;
            pkt4[1] = sysex[off];
            pkt4[2] = sysex[off + 1U];
            pkt4[3] = sysex[off + 2U];
            off += 3U;
        } else {
            pkt4[0] = (uint8_t)(0x04U + rem);
            for (size_t j = 0U; j < rem; j++) {
                pkt4[1U + j] = sysex[off + j];
            }
            off += rem;
        }
        if (!hal_usbd_midi1_host_push_rx(pkt4)) {
            return false;
        }
    }
    return true;
}

size_t hal_host_sim_drain_usb_sysex(uint8_t *out_buf, size_t max_len) {
    size_t out_len = 0U;
    uint8_t pkt4[4];
    while (hal_usbd_midi1_host_pop_tx(pkt4)) {
        uint8_t tmp[3];
        size_t n = hal_usbd_midi1_unpack_packet(pkt4, tmp);
        for (size_t i = 0U; i < n && out_len < max_len; i++) {
            out_buf[out_len++] = tmp[i];
        }
    }
    return out_len;
}

size_t hal_host_sim_drain_trs_bytes(uint8_t *out_bytes, size_t max_bytes) {
    size_t count = 0U;
    for (size_t i = 0U; i < max_bytes; i++) {
        hal_trs_midi_host_step_us(400U);
        uint8_t b = 0U;
        if (!hal_trs_midi_host_pop_tx(&b)) {
            break;
        }
        out_bytes[count++] = b;
    }
    return count;
}
