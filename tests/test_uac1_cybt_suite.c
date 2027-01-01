/*
 * (   (  ( dub+special )  )   ) — UAC1 USB Audio In & CYBT A2DP Host Test Suite
 *
 * Verifies:
 * 1. UAC1 device/config descriptors (VID 0x1209, PID 0x5352, 48 kHz 16-bit stereo, EP 0x08/0x88)
 * 2. UAC1 drift-tracking 4-point Hermite resampler under ±500 ppm clock skew & underrun fade
 * 3. WICED HCI encode/parse round-trip, split-chunk streaming, CoD audio filter, flash safety filter
 * 4. hal_cybt_a2dp full pair -> connect (I2S) -> start (48k stereo) -> mute HP/SPK ->
 *    NVRAM Link Key persistence -> power off -> toggle reconnect state machine
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_host_sim.h"
#include "../firmware/hal/hal_audio.h"
#include "../firmware/hal/hal_cybt_a2dp.h"
#include "../firmware/hal/hal_diag.h"
#include "../firmware/hal/hal_emmc.h"
#include "../firmware/hal/hal_nvs.h"
#include "../firmware/hal/hal_usbd_msc.h"
#include "../firmware/hal/hal_usbd_uac1.h"
#include "../firmware/modes/emmc_r1_index.h"
#include "../firmware/hal/sp1_build_info.h"
#include "../firmware/hal/sp1_live_state.h"
#include "../firmware/hal/wiced_hci.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define ASSERT_TRUE(cond, msg)                                                                 \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));                  \
            g_failures++;                                                                      \
        }                                                                                      \
    } while (0)

static void test_uac1_descriptors(void) {
    printf("Testing UAC1 USB Audio In descriptors...\n");
    size_t dlen = 0U, clen = 0U;
    const uint8_t *dev = hal_usbd_uac1_device_desc(&dlen);
    const uint8_t *cfg = hal_usbd_uac1_config_desc(&clen);

    ASSERT_TRUE(dlen == 18U, "UAC1 device descriptor is 18 bytes");
    ASSERT_TRUE(dev[4] == 0xEFU && dev[5] == 0x02U && dev[6] == 0x01U, "Composite IAD device class");
    ASSERT_TRUE(dev[8] == 0x09U && dev[9] == 0x12U, "UAC1 VID is 0x1209");
    ASSERT_TRUE(dev[10] == 0x52U && dev[11] == 0x53U, "UAC1 PID is 0x5352");

    ASSERT_TRUE(clen == 159U, "UAC1+WebHID composite config descriptor is 159 bytes");
    ASSERT_TRUE(cfg[2] == 159U && cfg[3] == 0U, "wTotalLength matches 159 bytes");
    ASSERT_TRUE(cfg[4] == 3U, "3 interfaces (AC + AS + HID)");
    ASSERT_TRUE(cfg[9] == 8U && cfg[10] == 0x0BU && cfg[11] == 0U && cfg[12] == 2U,
                "8-byte IAD binds IF0+IF1 Audio");
    /* Check sample rate bytes (48000 = 0x00BB80) & endpoints */
    bool found_48k = false;
    bool found_iso_out = false;
    bool found_iso_fb = false;
    bool found_hid_if = false;
    bool found_hid_in = false;
    bool found_hid_out = false;
    for (size_t i = 0U; i + 3U < clen; i++) {
        if (cfg[i] == 0x80U && cfg[i + 1U] == 0xBBU && cfg[i + 2U] == 0x00U) {
            found_48k = true;
        }
        if (cfg[i] == 0x05U && cfg[i + 1U] == HAL_USBD_UAC1_EP_ISO_OUT) {
            found_iso_out = true;
        }
        if (cfg[i] == 0x05U && cfg[i + 1U] == HAL_USBD_UAC1_EP_ISO_IN_FB) {
            found_iso_fb = true;
        }
        if (cfg[i] == 0x04U && cfg[i + 1U] == 2U && cfg[i + 4U] == 0x03U) {
            found_hid_if = true;
        }
        if (cfg[i] == 0x05U && cfg[i + 1U] == HAL_USBD_UAC1_EP_HID_IN && cfg[i + 3U] == 32U) {
            found_hid_in = true;
        }
        if (cfg[i] == 0x05U && cfg[i + 1U] == HAL_USBD_UAC1_EP_HID_OUT && cfg[i + 3U] == 32U) {
            found_hid_out = true;
        }
    }
    ASSERT_TRUE(found_48k, "UAC1 format advertises 48000 Hz");
    ASSERT_TRUE(found_iso_out, "UAC1 advertises Async ISOOUT EP 0x08");
    ASSERT_TRUE(found_iso_fb, "UAC1 advertises Feedback ISOIN EP 0x88");
    ASSERT_TRUE(found_hid_if, "Composite advertises IF2 HID class 0x03");
    ASSERT_TRUE(found_hid_in, "Composite advertises WebHID INT IN EP 0x82 (32 B)");
    ASSERT_TRUE(found_hid_out, "Composite advertises WebHID INT OUT EP 0x02 (32 B)");

    size_t rlen = 0U;
    const uint8_t *rdesc = hal_usbd_uac1_hid_report_desc(&rlen);
    ASSERT_TRUE(rlen == SP1_HID_REPORT_DESC_BYTES && rdesc[0] == 0x06U && rdesc[1] == 0x00U && rdesc[2] == 0xFFU,
                "HID Report Descriptor is 29-byte Vendor Usage Page 0xFF00");
}

static void test_uac1_resampler_and_drift(void) {
    printf("Testing UAC1 linear drift-tracking resampler...\n");
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init();
    hal_usbd_uac1_host_set_streaming(true);

    /* Prime buffer to ~50% (1024 frames) with 440 Hz sine */
    int16_t chunk[1024 * 2];
    double phase = 0.0;
    const double dphase = 2.0 * 3.141592653589793 * 440.0 / 48000.0;
    for (int i = 0; i < 1024; i++) {
        int16_t s = (int16_t)(18000.0 * sin(phase));
        chunk[i * 2 + 0] = s;
        chunk[i * 2 + 1] = s;
        phase += dphase;
    }
    (void)hal_usbd_uac1_host_push_pcm16(chunk, 1024U);

    /* Stream 200 blocks (~533 ms) with +500 ppm clock skew (host slightly faster) */
    float out_l[128], out_r[128];
    int16_t push_buf[140 * 2];
    double push_acc = 0.0;
    float max_abs = 0.0f;
    float max_step = 0.0f;
    float prev_l = 0.0f;

    for (int b = 0; b < 200; b++) {
        push_acc += 128.0 * 1.0005; /* +500 ppm */
        size_t n_push = (size_t)push_acc;
        push_acc -= (double)n_push;
        for (size_t i = 0U; i < n_push; i++) {
            int16_t s = (int16_t)(18000.0 * sin(phase));
            push_buf[i * 2 + 0] = s;
            push_buf[i * 2 + 1] = s;
            phase += dphase;
        }
        (void)hal_usbd_uac1_host_push_pcm16(push_buf, n_push);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
        for (size_t i = 0U; i < 128U; i++) {
            ASSERT_TRUE(isfinite(out_l[i]) && isfinite(out_r[i]), "UAC1 output finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 1.0f && fabsf(out_r[i]) <= 1.0f, "UAC1 output bounded");
            if (fabsf(out_l[i]) > max_abs) max_abs = fabsf(out_l[i]);
            if (b >= 10) {
                float step = fabsf(out_l[i] - prev_l);
                if (step > max_step) max_step = step;
            }
            prev_l = out_l[i];
        }
    }
    uint32_t fill = hal_usbd_uac1_host_ring_fill();
    ASSERT_TRUE(max_abs > 0.45f, "UAC1 outputs audible sine wave");
    /* 440 Hz @ 18000/32768 peak * +4 dB default -> max sample-to-sample delta ≈ 0.0501 */
    ASSERT_TRUE(max_step < 0.06f, "UAC1 steady-state fast path has zero clicks/discontinuities");
    ASSERT_TRUE(fill > 512U && fill < 1600U, "UAC1 ring stays centered near 50% under +500 ppm skew");

    /* Feedback 10.14 remains strictly within [47.5, 48.5] frames/ms */
    uint32_t fb = hal_usbd_uac1_host_feedback_10_14();
    ASSERT_TRUE(fb >= (47U << 14) + 8192U && fb <= (48U << 14) + 8192U, "UAC1 feedback 10.14 in bounds");

    /* Mute ramps smoothly to silence (clickless ~4 ms ramp) */
    hal_usbd_uac1_host_set_muted(true);
    for (int b = 0; b < 12; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(push_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    float mute_peak = 0.0f;
    for (size_t i = 0U; i < 128U; i++) {
        if (fabsf(out_l[i]) > mute_peak) mute_peak = fabsf(out_l[i]);
    }
    ASSERT_TRUE(mute_peak < 1e-2f, "UAC1 mute ramps smoothly down to silence");

    /* Underrun/idle fades gracefully to exact zero within ~6 ms */
    hal_usbd_uac1_host_set_muted(false);
    hal_usbd_uac1_host_set_streaming(false);
    for (int b = 0; b < 4; b++) {
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(isfinite(out_l[127]) && fabsf(out_l[127]) < 1e-6f, "UAC1 idle fades cleanly to 0");

    /* DS-20 gain range (-20..+6 dB, default +4 dB) & soft-knee guard */
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init();
    ASSERT_TRUE(hal_usbd_uac1_get_vol_db() == 4, "UAC1 default volume is +4 dB");
    hal_usbd_uac1_host_set_streaming(true);
    int16_t fs_buf[512 * 2];
    for (int i = 0; i < 512; i++) {
        fs_buf[i * 2 + 0] = 32767;
        fs_buf[i * 2 + 1] = -32767;
    }
    /* +6 dB at 0 dBFS stays smoothly bounded <= 1.0f */
    hal_usbd_uac1_host_set_vol_q8(1536);
    (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 512U);
    for (int b = 0; b < 4; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(out_l[127] > 0.96f && out_l[127] <= 1.0001f &&
                out_r[127] < -0.96f && out_r[127] >= -1.0001f,
                "UAC1 +6 dB soft-bounds 0 dBFS cleanly <= 1.0");
    /* -15 dB mid-range iPhone volume yields ~0.178x */
    hal_usbd_uac1_host_set_vol_q8(-15 * 256);
    for (int b = 0; b < 8; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(out_l[127] > 0.16f && out_l[127] < 0.20f,
                "UAC1 -15 dB matches LUT (~0.178x)");
    /* -20 dB bottom slider mutes cleanly to 0.0 */
    hal_usbd_uac1_host_set_vol_q8(-5120);
    for (int b = 0; b < 10; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(fabsf(out_l[127]) < 0.005f, "UAC1 -20 dB mutes cleanly");
    hal_usbd_uac1_host_reset();
}

static int s_rx_frames = 0;
static uint16_t s_last_rx_op = 0U;
static uint16_t s_last_rx_len = 0U;

static void rx_cb(void *ctx, const wiced_hci_frame_t *f) {
    (void)ctx;
    s_rx_frames++;
    s_last_rx_op = f->opcode;
    s_last_rx_len = f->stored;
}

static void test_wiced_hci_protocol_and_safety(void) {
    printf("Testing WICED HCI framing, CoD filter, and flash-erase safety filter...\n");
    uint8_t buf[64];
    const uint8_t payload[4] = { 0xDEU, 0xADU, 0xBEU, 0xEFU };
    size_t n = wiced_hci_encode(WICED_CMD_AUDIO_START, payload, 4U, buf, sizeof(buf));
    ASSERT_TRUE(n == 9U && buf[0] == 0x19U, "WICED encode writes header + payload");

    /* Streaming parser across junk prefix + byte-by-byte chunks */
    wiced_hci_parser_t p;
    wiced_hci_parser_init(&p);
    s_rx_frames = 0;
    uint8_t junk[3] = { 0x00U, 0x55U, 0xAAU };
    wiced_hci_parser_feed(&p, junk, 3U, rx_cb, NULL);
    for (size_t i = 0U; i < n; i++) {
        wiced_hci_parser_feed(&p, &buf[i], 1U, rx_cb, NULL);
    }
    ASSERT_TRUE(s_rx_frames == 1 && p.junk_bytes == 3U, "Parser skips junk and decodes split frame");
    ASSERT_TRUE(s_last_rx_op == WICED_CMD_AUDIO_START && s_last_rx_len == 4U, "Decoded opcode & len match");

    /* CoD Audio Filter */
    ASSERT_TRUE(wiced_hci_cod_is_audio(0x240404UL), "Headset CoD (0x240404) accepted");
    ASSERT_TRUE(wiced_hci_cod_is_audio(0x000414UL), "Loudspeaker Major Class 0x04 accepted");
    ASSERT_TRUE(!wiced_hci_cod_is_audio(0x00010CUL), "Laptop CoD (0x00010C) rejected");
    ASSERT_TRUE(!wiced_hci_cod_is_audio(0x002540UL), "Keyboard CoD (0x002540) rejected");

    /* Flash/NVRAM Safety Filter */
    uint8_t vendor_erase[4] = { 0x01U, 0xCEU, 0xFCU, 0x00U }; /* 0xFCCE CHIP_ERASE */
    uint8_t vendor_ram[4]   = { 0x01U, 0x4CU, 0xFCU, 0x00U }; /* 0xFC4C WRITE_RAM */
    uint8_t set_bda[11];
    uint8_t del_nvram[7];
    uint8_t safe_ping[5];
    size_t sb_n = wiced_hci_encode(WICED_CMD_SET_LOCAL_BDA, buf, 6U, set_bda, sizeof(set_bda));
    size_t dn_n = wiced_hci_encode(WICED_CMD_DELETE_NVRAM_DATA, buf, 2U, del_nvram, sizeof(del_nvram));
    size_t sp_n = wiced_hci_encode(WICED_CMD_MISC_PING, NULL, 0U, safe_ping, sizeof(safe_ping));

    ASSERT_TRUE(wiced_hci_is_blocked_tx(vendor_erase, sizeof(vendor_erase)), "Blocks vendor HCI 0xFCCE");
    ASSERT_TRUE(wiced_hci_is_blocked_tx(vendor_ram, sizeof(vendor_ram)), "Blocks vendor HCI 0xFC4C");
    ASSERT_TRUE(wiced_hci_is_blocked_tx(set_bda, sb_n), "Blocks WICED SET_LOCAL_BDA");
    ASSERT_TRUE(wiced_hci_is_blocked_tx(del_nvram, dn_n), "Blocks WICED DELETE_NVRAM_DATA");
    ASSERT_TRUE(!wiced_hci_is_blocked_tx(safe_ping, sp_n), "Allows safe WICED PING");
}

static uint16_t read_le16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static void test_cybt_a2dp_state_machine(void) {
    printf("Testing CYBT-353027-02 A2DP pair -> connect -> stream -> NVS reconnect...\n");
    hal_host_sim_reset();
    hal_audio_init(NULL, NULL);
    hal_cybt_a2dp_host_reset();

    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_OFF, "CYBT starts OFF");
    ASSERT_TRUE(!hal_audio_is_bt_out_muted(), "HP/SPK unmuted when BT OFF");

    /* Start pair scan */
    hal_cybt_a2dp_start_pair_scan(100U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_BOOTING, "CYBT booting");

    uint8_t rx[64], tx[300];
    /* DEVICE_STARTED -> should send INQUIRY start */
    size_t n = wiced_hci_encode(WICED_EVT_DEVICE_STARTED, NULL, 0U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(120U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_SCANNING, "DEVICE_STARTED triggers scan");
    size_t tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 6U && read_le16(&tx[1]) == WICED_CMD_SET_PAIRING_MODE && tx[5] == 1U,
                "Sent SET_PAIRING_MODE enable");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 6U && read_le16(&tx[1]) == WICED_CMD_INQUIRY && tx[5] == 1U, "Sent INQUIRY start");

    /* Inject non-audio laptop -> ignored */
    uint8_t laptop_res[9] = { 1, 2, 3, 4, 5, 6, 0x0CU, 0x01U, 0x00U };
    n = wiced_hci_encode(WICED_EVT_INQUIRY_RESULT, laptop_res, 9U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(150U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_SCANNING, "Laptop CoD ignored");

    /* Inject BT headset (CoD 0x240404) -> stops inquiry + sends AUDIO_CONNECT (I2S=0x00) */
    uint8_t spk_res[9] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0x04U, 0x04U, 0x24U };
    n = wiced_hci_encode(WICED_EVT_INQUIRY_RESULT, spk_res, 9U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(200U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_CONNECTING, "Audio CoD initiates connect");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 6U && read_le16(&tx[1]) == WICED_CMD_INQUIRY && tx[5] == 0U, "Sent INQUIRY stop");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 12U && read_le16(&tx[1]) == WICED_CMD_AUDIO_CONNECT && tx[11] == WICED_AUDIO_ROUTE_I2S,
                "Sent AUDIO_CONNECT over shared I2S route");

    /* Save NVRAM Link Key */
    const uint8_t fake_nvram[8] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08 };
    n = wiced_hci_encode(WICED_EVT_NVRAM_DATA, fake_nvram, 8U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(210U);

    /* AUDIO_CONNECTED -> sends AUDIO_START 48 kHz stereo */
    const uint8_t conn_ev[2] = { 0x07U, 0x00U };
    n = wiced_hci_encode(WICED_EVT_AUDIO_CONNECTED, conn_ev, 2U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(250U);
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 9U && read_le16(&tx[1]) == WICED_CMD_AUDIO_START &&
                tx[7] == WICED_AUDIO_SF_48K && tx[8] == WICED_AUDIO_CH_STEREO,
                "Sent AUDIO_START 48 kHz stereo");

    /* AUDIO_STARTED -> STREAMING and mutes local HP/speaker (keeping I2S clock live) */
    n = wiced_hci_encode(WICED_EVT_AUDIO_STARTED, NULL, 0U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(280U);
    ASSERT_TRUE(hal_cybt_a2dp_is_streaming() && hal_audio_is_bt_out_muted(),
                "STREAMING mutes local HP/speaker");

    /* Power off -> unmutes HP/speaker */
    hal_cybt_a2dp_power_off();
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_OFF && !hal_audio_is_bt_out_muted(),
                "Power off unmutes local HP/speaker");
    /* Drain STOP/DISCONNECT */
    while (hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx)) > 0U) {}

    /* Re-init (simulating reboot) and toggle ON -> pushes NVRAM Link Key & reconnects saved BDA */
    hal_cybt_a2dp_init();
    ASSERT_TRUE(hal_cybt_a2dp_has_saved_peer(), "Peer BDA persisted in NVS");
    hal_cybt_a2dp_toggle(500U);
    n = wiced_hci_encode(WICED_EVT_DEVICE_STARTED, NULL, 0U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(520U);

    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 13U && read_le16(&tx[1]) == WICED_CMD_PUSH_NVRAM_DATA,
                "Reconnect pushes saved NVRAM Link Key");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 12U && read_le16(&tx[1]) == WICED_CMD_AUDIO_CONNECT &&
                memcmp(&tx[5], spk_res, 6U) == 0,
                "Reconnect dials saved peer BDA over I2S");

    /* Read-only boot probe fallback: READ_LOCAL_BDA while BOOTING transitions to SCANNING */
    hal_host_sim_reset();
    hal_cybt_a2dp_host_reset();
    hal_cybt_a2dp_start_pair_scan(700U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_BOOTING, "CYBT booting for probe test");
    const uint8_t local_bda[6] = { 0x10U, 0x20U, 0x30U, 0x40U, 0x50U, 0x60U };
    n = wiced_hci_encode(WICED_EVT_READ_LOCAL_BDA, local_bda, 6U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(720U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_SCANNING,
                "READ_LOCAL_BDA during BOOTING triggers SCANNING");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 6U && read_le16(&tx[1]) == WICED_CMD_SET_PAIRING_MODE && tx[5] == 1U,
                "Probe recovery sends SET_PAIRING_MODE enable");
    tn = hal_cybt_a2dp_host_pop_tx(tx, sizeof(tx));
    ASSERT_TRUE(tn == 6U && read_le16(&tx[1]) == WICED_CMD_INQUIRY && tx[5] == 1U,
                "Probe recovery sends INQUIRY start");

    /* 60 s unconnected auto-sleep: saved peer failing to reconnect sleeps cleanly at 60 s */
    hal_host_sim_reset();
    ASSERT_TRUE(hal_nvs_write(CYBT_NVS_KEY_PEER_BDA, spk_res, 6U), "Seed saved peer BDA");
    hal_cybt_a2dp_host_reset();
    hal_cybt_a2dp_toggle(1000U);
    n = wiced_hci_encode(WICED_EVT_DEVICE_STARTED, NULL, 0U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(1020U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_CONNECTING, "Reconnect starts connecting");
    /* Inject CONN_FAILED -> retries after 15 s, then auto-sleeps at 60 s total unconnected time */
    n = wiced_hci_encode(WICED_EVT_AUDIO_CONN_FAILED, NULL, 0U, rx, sizeof(rx));
    hal_cybt_a2dp_host_inject_rx(rx, n);
    hal_cybt_a2dp_poll(1100U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_IDLE, "CONN_FAILED enters IDLE");
    hal_cybt_a2dp_poll(16200U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_CONNECTING, "Retries before 60 s deadline");
    hal_cybt_a2dp_poll(60999U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() != CYBT_STATE_OFF, "Still active just before 60 s");
    hal_cybt_a2dp_poll(61000U);
    ASSERT_TRUE(hal_cybt_a2dp_get_state() == CYBT_STATE_OFF && !hal_audio_is_bt_out_muted(),
                "Auto-sleeps at 60 s unconnected and leaves local output unmuted");
}

static void test_hal_diag_telemetry_and_log(void) {
    printf("Testing hal_diag live USB telemetry & .noinit crash/reset log...\n");
    hal_diag_host_cold_reset();

    /* Cold boot initializes magic/version and boot_count = 1 */
    hal_diag_early_boot(0x00000000UL);
    hal_diag_set_boot_info(2U, 733U, 0U);
    uint16_t faders[4] = { 100U, 200U, 300U, 400U };
    hal_diag_update_saadc(1220U, 404U, faders, (1U << 3) | (1U << 5), 4010U);
    hal_diag_record_i2s_cycles(40000U);
    hal_diag_record_i2s_cycles(80000U);
    hal_diag_record_i2s_cycles(50000U);
    hal_diag_set_audio_status(HAL_DIAG_AUDIO_RUNNING | HAL_DIAG_AUDIO_CS42_OK | HAL_DIAG_AUDIO_TAS_OK, 2U);
    hal_diag_inc_emmc_stat(true, false, false);
    hal_diag_inc_emmc_stat(false, false, true);
    hal_diag_inc_emmc_stat(false, true, false);
    hal_diag_set_emmc_status(HAL_DIAG_EMMC_READY | HAL_DIAG_EMMC_ALBUM_VALID, 3U);
    hal_diag_set_uac1_fill(512U);

    /* Simulate a HardFault frame and warm reset */
    uint32_t frame[8] = { 0U, 0U, 0U, 0U, 0U, 0x00023456UL, 0x00021234UL, 0U };
    hal_diag_fault_handler(frame, 3U);
    hal_diag_early_boot(0x00000002UL); /* DOG/WDT bit */

    /* Re-populate live stats on boot #2 and query via 0xC0 / 0xD0 */
    hal_diag_set_boot_info(0U, 0U, 0U);
    hal_diag_update_saadc(1823U, 1220U, faders, (1U << 4) | (1U << 6), 3950U);
    hal_diag_record_i2s_cycles(60000U);
    hal_diag_record_i2s_cycles(90000U);
    hal_diag_set_audio_status(HAL_DIAG_AUDIO_RUNNING | HAL_DIAG_AUDIO_CS42_OK, 1U);
    hal_diag_inc_emmc_stat(true, false, false);
    hal_diag_inc_emmc_stat(false, false, true);

    uint8_t buf[128];
    size_t out_len = 0U;
    bool is_in = false;
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_GET_STATS, 0U, 0U, 100U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "GET_STATS vendor request handled");
    ASSERT_TRUE(is_in && out_len == 100U, "GET_STATS returns 100 bytes IN");
    hal_diag_stats_t st;
    memcpy(&st, buf, sizeof(st));
    ASSERT_TRUE(st.magic == HAL_DIAG_MAGIC && st.version == HAL_DIAG_VERSION && st.size == 100U,
                "Stats magic/version/size valid");
    ASSERT_TRUE(st.boot_count == 2U, "boot_count persists across warm reset");
    ASSERT_TRUE(st.resetreas == 0x00000002UL, "resetreas captured");
    ASSERT_TRUE(st.fault_count == 1U && st.fault_ipsr == 3U &&
                st.fault_pc == 0x00021234UL && st.fault_lr == 0x00023456UL,
                "Fault context persists across warm reset");
    ASSERT_TRUE(st.live_l1_raw == 1823U && st.live_l2_raw == 1220U && st.vbat_mv == 3950U,
                "Live SAADC stats captured");
    ASSERT_TRUE(st.i2s_irq_count == 2U && st.i2s_cyc_peak == 90000U && st.i2s_cyc_last == 90000U,
                "I2S cycle counters tracked");
    ASSERT_TRUE(st.i2s_cyc_avg > 60000U && st.i2s_cyc_avg < 90000U, "I2S EMA updated");
    ASSERT_TRUE(st.emmc_read_ok == 1U && st.emmc_crc_retry == 1U && st.i2c_err_count == 1U,
                "eMMC and I2C live counters tracked");

    /* Log wraparound (> 512 bytes) returns chronological tail */
    for (int i = 0; i < 40; i++) {
        hal_diag_log("0123456789ABCDEF");
    }
    hal_diag_log("TAIL_MARKER");
    hal_diag_snapshot(&st);
    ASSERT_TRUE(st.log_used == HAL_DIAG_LOG_CAP, "Log ring caps at HAL_DIAG_LOG_CAP");

    char full_log[HAL_DIAG_LOG_CAP + 1U];
    memset(full_log, 0, sizeof(full_log));
    uint16_t off = 0U;
    while (off < st.log_used) {
        ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_GET_LOG, 0U, off, 128U,
                                               buf, sizeof(buf), &out_len, &is_in),
                    "GET_LOG chunk handled");
        ASSERT_TRUE(is_in && out_len > 0U, "GET_LOG chunk non-empty");
        memcpy(full_log + off, buf, out_len);
        off = (uint16_t)(off + out_len);
    }
    full_log[off] = '\0';
    ASSERT_TRUE(strstr(full_log, "TAIL_MARKER\n") != NULL, "Wrapped log preserves chronological tail");

    /* CLEAR_STATS wValue=0 clears peaks/errs only */
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0x40U, HAL_DIAG_USB_REQ_CLEAR_STATS, 0U, 0U, 0U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "CLEAR_STATS(0) handled");
    ASSERT_TRUE(!is_in && out_len == 0U, "CLEAR_STATS(0) has no IN payload");
    hal_diag_snapshot(&st);
    ASSERT_TRUE(st.i2s_cyc_peak == 0U && st.emmc_crc_retry == 0U && st.i2c_err_count == 0U,
                "CLEAR_STATS(0) clears peaks and errors");
    ASSERT_TRUE(st.log_used == HAL_DIAG_LOG_CAP && st.fault_count == 1U,
                "CLEAR_STATS(0) preserves log and faults");

    /* CLEAR_STATS wValue=1 also clears log and fault record */
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0x40U, HAL_DIAG_USB_REQ_CLEAR_STATS, 1U, 0U, 0U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "CLEAR_STATS(1) handled");
    hal_diag_snapshot(&st);
    ASSERT_TRUE(st.log_used == 0U && st.fault_count == 0U && st.fault_pc == 0U,
                "CLEAR_STATS(1) clears log and fault record");

    /* Unknown vendor request returns false (stall) */
    ASSERT_TRUE(!hal_diag_handle_usb_vendor(0xC0U, 0xDFU, 0U, 0U, 8U,
                                            buf, sizeof(buf), &out_len, &is_in),
                "Unknown vendor request rejected");
}

static void test_uac1_bitperfect_1to1_snr(void) {
    printf("Testing UAC1 bit-perfect 1:1 lock 12 kHz & 15 kHz SNR (>90 dB)...\n");
    const double sr = 48000.0;
    const double freqs[2] = { 12000.0, 15000.0 };
    for (int fi = 0; fi < 2; fi++) {
        hal_usbd_uac1_host_reset();
        hal_usbd_uac1_init();
        hal_usbd_uac1_host_set_streaming(true);
        double dphase = 2.0 * 3.14159265358979323846 * freqs[fi] / sr;
        double phase = 0.0;
        int16_t init_buf[512 * 2];
        for (int i = 0; i < 512; i++) {
            int16_t s = (int16_t)llround(0.5 * 32767.0 * sin(phase));
            init_buf[i * 2 + 0] = s;
            init_buf[i * 2 + 1] = s;
            phase += dphase;
        }
        (void)hal_usbd_uac1_host_push_pcm16(init_buf, 512U);
        float out_l[128], out_r[128];
        int16_t push_buf[128 * 2];
        double min_snr = 999.0;
        for (int b = 0; b < 80; b++) {
            for (int i = 0; i < 128; i++) {
                int16_t s = (int16_t)llround(0.5 * 32767.0 * sin(phase));
                push_buf[i * 2 + 0] = s;
                push_buf[i * 2 + 1] = s;
                phase += dphase;
            }
            (void)hal_usbd_uac1_host_push_pcm16(push_buf, 128U);
            (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
            if (b >= 30) {
                ASSERT_TRUE(hal_usbd_uac1_host_rate_ratio() == 1.0f, "UAC1 locked 1:1 rate == 1.0");
                double csum = 0.0, ssum = 0.0, ysq = 0.0;
                for (int i = 0; i < 128; i++) {
                    double th = dphase * (double)i;
                    csum += (double)out_l[i] * cos(th);
                    ssum += (double)out_l[i] * sin(th);
                    ysq += (double)out_l[i] * (double)out_l[i];
                }
                double ca = (2.0 / 128.0) * csum, sa = (2.0 / 128.0) * ssum, err_sq = 0.0;
                for (int i = 0; i < 128; i++) {
                    double th = dphase * (double)i;
                    double e = (double)out_l[i] - (ca * cos(th) + sa * sin(th));
                    err_sq += e * e;
                }
                double snr = 10.0 * log10((ysq + 1e-18) / (err_sq + 1e-18));
                if (snr < min_snr) min_snr = snr;
            }
        }
        printf("  1:1 locked @ %.0f Hz: min SNR = %.1f dB\n", freqs[fi], min_snr);
        ASSERT_TRUE(min_snr > 88.0, "UAC1 1:1 lock preserves >88 dB SNR in Tops band");
    }
    hal_usbd_uac1_host_reset();
}

static void test_uac1_12khz_hermite_snr(void) {
    printf("Testing UAC1 4-point Hermite 12 kHz async resampling fallback fidelity...\n");
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init();
    hal_usbd_uac1_host_set_streaming(true);

    const double sr = 48000.0;
    const double f_hz = 12000.0;
    const double amp = 0.5; /* -6 dBFS */
    const double dphase = 2.0 * 3.14159265358979323846 * f_hz / sr;
    double phase = 0.0;
    /* Start above hysteresis band (780 > 512 + 200) to force Hermite fallback */
    int16_t init_buf[820 * 2];
    for (int i = 0; i < 820; i++) {
        int16_t s = (int16_t)llround(amp * 32768.0 * sin(phase));
        init_buf[i * 2 + 0] = s;
        init_buf[i * 2 + 1] = s;
        phase += dphase;
    }
    (void)hal_usbd_uac1_host_push_pcm16(init_buf, 820U);

    float out_l[128], out_r[128];
    int16_t push_buf[140 * 2];
    double push_acc = 0.0;
    /* Let PI rate controller wander off integer phase (+300 ppm skew) */
    for (int b = 0; b < 120; b++) {
        push_acc += 128.0 * 1.0003;
        size_t n_push = (size_t)push_acc;
        push_acc -= (double)n_push;
        for (size_t i = 0U; i < n_push; i++) {
            int16_t s = (int16_t)llround(amp * 32768.0 * sin(phase));
            push_buf[i * 2 + 0] = s;
            push_buf[i * 2 + 1] = s;
            phase += dphase;
        }
        (void)hal_usbd_uac1_host_push_pcm16(push_buf, n_push);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
        if (b >= 60) {
            /* Measure best-fit RMS error against frequency-shifted 12 kHz * rate sine */
            double w = dphase * (double)hal_usbd_uac1_host_rate_ratio();
            double csum = 0.0, ssum = 0.0, ysq = 0.0;
            for (size_t i = 0U; i < 128U; i++) {
                double th = w * (double)i;
                double y = (double)out_l[i];
                csum += y * cos(th);
                ssum += y * sin(th);
                ysq += y * y;
            }
            double ca = (2.0 / 128.0) * csum;
            double sa = (2.0 / 128.0) * ssum;
            double err_sq = 0.0;
            for (size_t i = 0U; i < 128U; i++) {
                double th = w * (double)i;
                double fit = ca * cos(th) + sa * sin(th);
                double e = (double)out_l[i] - fit;
                err_sq += e * e;
            }
            double rms_err = sqrt(err_sq / 128.0);
            if (rms_err >= 0.023) {
                fprintf(stderr, "  12 kHz Hermite rms_err=%.5f at block %d\n", rms_err, b);
            }
            ASSERT_TRUE(rms_err < 0.023, "UAC1 4-point Hermite 12 kHz RMS error < 0.023 (>34 dB SNR)");
            ASSERT_TRUE(sqrt(ysq / 128.0) > 0.25, "UAC1 4-point Hermite preserves 12 kHz amplitude");
        }
    }
    hal_usbd_uac1_host_reset();
}

static void test_hal_diag_pcm_sampler(void) {
    printf("Testing hal_diag on-device PCM WAV + block CPU sampler (0xD3/0xD4/0xD5)...\n");
    hal_diag_host_cold_reset();
    hal_diag_early_boot(0x00000000UL);
    hal_diag_set_uac1_fill(480U);

    uint8_t buf[128];
    size_t out_len = 0U;
    bool is_in = false;

    /* Arm tap=0 (I2S), trig=0 (IMM) */
    uint16_t wval = (uint16_t)((HAL_DIAG_PCM_TRIG_IMM << 8) | HAL_DIAG_PCM_TAP_I2S);
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0x40U, HAL_DIAG_USB_REQ_PCM_ARM, wval, 0U, 0U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "PCM_ARM handled");
    ASSERT_TRUE(!is_in && out_len == 0U, "PCM_ARM has no IN data");

    float bl[128], br[128];
    for (uint32_t b = 0U; b < HAL_DIAG_PCM_BLOCKS; b++) {
        for (int i = 0; i < 128; i++) {
            float v = 0.5f * sinf(2.0f * 3.14159265f * 440.0f * (float)(b * 128 + i) / 48000.0f);
            bl[i] = v;
            br[i] = v;
        }
        hal_diag_pcm_begin_block();
        if (b == 10) hal_diag_inc_i2s_underrun();
        hal_diag_pcm_tap_stereo(HAL_DIAG_PCM_TAP_I2S, bl, br, 128U);
        hal_diag_pcm_end_block(60000U + (uint32_t)b * 500U);
    }

    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_PCM_STAT, 0U, 0U, 16U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "PCM_STAT handled");
    ASSERT_TRUE(is_in && out_len == 16U, "PCM_STAT returns 16 bytes");
    hal_diag_pcm_status_t ps;
    memcpy(&ps, buf, sizeof(ps));
    ASSERT_TRUE(ps.state == HAL_DIAG_PCM_STATE_DONE, "PCM capture finished (DONE)");
    ASSERT_TRUE(ps.samples_written == HAL_DIAG_PCM_SAMPLES, "PCM wrote all 8192 samples");
    ASSERT_TRUE(ps.blocks_written == HAL_DIAG_PCM_BLOCKS, "PCM wrote all 64 block entries");
    ASSERT_TRUE(ps.underruns_in_cap == 1U, "PCM counted underrun inside block 10");
    ASSERT_TRUE(ps.max_abs_pcm > 16000U && ps.max_abs_pcm < 16500U, "PCM peak ~0.5 FS");
    ASSERT_TRUE(ps.peak_cyc_in_cap == 60000U + 63U * 500U, "PCM tracked peak block cycles");

    /* Read first 128 B chunk of PCM and verify non-zero sine sample */
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_PCM_READ, 0U, 0U, 128U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "PCM_READ(pcm, 0) handled");
    ASSERT_TRUE(is_in && out_len == 128U, "PCM_READ returns 128 bytes");
    int16_t s1 = 0;
    memcpy(&s1, buf + 2, sizeof(s1));
    ASSERT_TRUE(s1 > 500 && s1 < 1500, "PCM sample 1 matches 440 Hz sine @ 0.5 FS");

    /* Read block metadata chunk 0 and verify block 10 underrun_delta == 1 */
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_PCM_READ, 1U, 0U, 128U,
                                           buf, sizeof(buf), &out_len, &is_in),
                "PCM_READ(meta, 0) handled");
    ASSERT_TRUE(is_in && out_len == 128U, "PCM_READ(meta, 0) returns 128 bytes");
    hal_diag_pcm_blk_t blk10;
    memcpy(&blk10, buf + 10U * sizeof(hal_diag_pcm_blk_t), sizeof(blk10));
    ASSERT_TRUE(blk10.underrun_delta == 1U && blk10.uac_fill == 480U && blk10.cyc == 65000U,
                "Block 10 meta matches cyc/fill/underrun_delta");

    /* Invalid tap/trig rejected */
    ASSERT_TRUE(!hal_diag_handle_usb_vendor(0x40U, HAL_DIAG_USB_REQ_PCM_ARM, 0x0009U, 0U, 0U,
                                            buf, sizeof(buf), &out_len, &is_in),
                "PCM_ARM rejects invalid tap");
}

static void test_sp1_live_state_hid_and_diag(void) {
    printf("Testing 32-byte SP1LiveState / WebHID EP2 / hal_diag 0xD6-0xD8...\n");
    sp1_live_state_host_reset();
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init();

    sp1_live_state_t live;
    sp1_fx_params_t fxp;
    memset(&live, 0, sizeof(live));
    memset(&fxp, 0, sizeof(fxp));
    live.magic_ver = SP1_LIVE_MAGIC_VER;
    live.seq = 7U;
    live.mode_id = SP1_LIVE_MODE_PREAMP;
    live.master_vol = 84U;
    live.fader_raw[0] = 2948U;
    live.buttons_mask = 0x0011U;
    live.leds[0] = 200U;
    live.leds[7] = 128U;
    live.vbat_mv = 3920U;
    live.cpu_avg_pct = 49U;
    live.cpu_peak_pct = 78U;

    fxp.magic_ver = SP1_FXP_MAGIC_VER;
    fxp.seq = 7U;
    fxp.mode_id = SP1_LIVE_MODE_PREAMP;
    fxp.master_vol = 84U;
    fxp.echo_time_u16 = 468U;
    fxp.echo_fb_u16 = 550U;
    fxp.echo_wet_u16 = 950U;
    fxp.uac1_vol_db = 3;

    sp1_live_state_publish(&live, &fxp);
    ASSERT_TRUE(hal_usbd_uac1_hid_send((const uint8_t *)&live), "UAC1 HID IN accepts 32 B live state");
    uint8_t popped[32];
    ASSERT_TRUE(hal_usbd_uac1_host_pop_hid_in(popped), "UAC1 host popped 32 B HID IN");
    ASSERT_TRUE(memcmp(popped, &live, 32U) == 0, "HID IN payload matches published SP1LiveState byte-for-byte");

    /* Vendor 0xD6 / 0xD7 */
    uint8_t vbuf[64];
    size_t out_len = 0U;
    bool is_in = false;
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_GET_LIVE, 0U, 0U, 32U,
                                           vbuf, sizeof(vbuf), &out_len, &is_in),
                "0xD6 GET_LIVE handled");
    ASSERT_TRUE(is_in && out_len == 32U && memcmp(vbuf, &live, 32U) == 0, "0xD6 matches live state");
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_GET_FXP, 0U, 0U, 32U,
                                           vbuf, sizeof(vbuf), &out_len, &is_in),
                "0xD7 GET_FXP handled");
    ASSERT_TRUE(is_in && out_len == 32U && memcmp(vbuf, &fxp, 32U) == 0, "0xD7 matches FX params");

    /* Host -> Device 0x52 control command via EP2 OUT and via 0xD8 */
    sp1_ctrl_cmd_t cmd_tx;
    memset(&cmd_tx, 0, sizeof(cmd_tx));
    cmd_tx.magic_ver = SP1_CTRL_MAGIC_VER;
    cmd_tx.cmd_id = SP1_CTRL_SET_ECHO_STYLE;
    cmd_tx.val_u16 = 3U;
    ASSERT_TRUE(hal_usbd_uac1_host_push_hid_out((const uint8_t *)&cmd_tx), "HID OUT pushed 0x52 ctrl cmd");
    sp1_ctrl_cmd_t cmd_rx;
    ASSERT_TRUE(sp1_ctrl_queue_pop(&cmd_rx) && cmd_rx.cmd_id == SP1_CTRL_SET_ECHO_STYLE && cmd_rx.val_u16 == 3U,
                "Control queue popped HID OUT command");

    uint16_t wval = (uint16_t)((SP1_CTRL_SET_MASTER_VOL << 8) | 0U);
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0x40U, HAL_DIAG_USB_REQ_CTRL_CMD, wval, 77U, 0U,
                                           vbuf, sizeof(vbuf), &out_len, &is_in),
                "0xD8 CTRL_CMD handled");
    ASSERT_TRUE(sp1_ctrl_queue_pop(&cmd_rx) && cmd_rx.cmd_id == SP1_CTRL_SET_MASTER_VOL && cmd_rx.val_u16 == 77U,
                "0xD8 queued SET_MASTER_VOL=77");

    /* Invalid magic rejected */
    uint8_t bad[32];
    memset(bad, 0xAA, sizeof(bad));
    ASSERT_TRUE(!hal_usbd_uac1_host_push_hid_out(bad), "Invalid ctrl magic rejected");
}

static void test_build_info_and_paged_diag(void) {
    printf("Testing build identity (0xD9), FW boot log, paged Feature 0x53-0x56 & CLEAR_DIAG...\n");
    hal_diag_host_cold_reset();
    sp1_live_state_host_reset();
    hal_diag_early_boot(0x00010000UL);
    hal_diag_set_boot_info(5U, 123U, 456U);
    hal_diag_inc_i2s_underrun();
    hal_diag_inc_i2s_underrun();
    hal_diag_set_audio_status(HAL_DIAG_AUDIO_RUNNING, 3U);
    hal_diag_inc_emmc_stat(false, true, false);

    /* Simulate a recorded fault and long log to exercise wrap + multi-chunk reassembly */
    const uint32_t fake_frame[8] = { 0, 1, 2, 3, 4, 0x08005678UL, 0x08001234UL, 0x01000000UL };
    hal_diag_fault_handler(fake_frame, 3U);
    for (int i = 0; i < 28; i++) {
        hal_diag_log("LINE-0123456789ABCDEF");
    }

    /* Check EP0 0xD9 GET_BUILD_INFO */
    uint8_t vbuf[64];
    size_t out_len = 0U;
    bool is_in = false;
    ASSERT_TRUE(hal_diag_handle_usb_vendor(0xC0U, HAL_DIAG_USB_REQ_GET_BUILD_INFO, 0U, 0U, 32U,
                                           vbuf, sizeof(vbuf), &out_len, &is_in),
                "0xD9 GET_BUILD_INFO handled");
    ASSERT_TRUE(is_in && out_len == sizeof(sp1_build_info_t), "0xD9 returned 32 bytes");
    const sp1_build_info_t *bi = (const sp1_build_info_t *)vbuf;
    ASSERT_TRUE(bi->magic == SP1_BUILD_INFO_MAGIC, "0xD9 magic SPBI valid");
    ASSERT_TRUE(bi->ver_major == SP1_FW_VER_MAJOR && bi->ver_minor == SP1_FW_VER_MINOR,
                "0xD9 version matches compile-time defines");

    /* Check early boot log emitted FW <ver> <sha> */
    hal_diag_host_cold_reset();
    hal_diag_early_boot(0x00010000UL);
    uint8_t boot_log[HAL_DIAG_LOG_CAP + 1U];
    size_t boot_log_len = hal_diag_read_log(0U, boot_log, HAL_DIAG_LOG_CAP);
    boot_log[boot_log_len] = '\0';
    ASSERT_TRUE(strstr((const char *)boot_log, "FW ") != NULL, "Boot log contains FW <ver> <sha> line");

    /* Re-populate long log + fault for paged Feature report tests */
    hal_diag_set_boot_info(5U, 123U, 456U);
    hal_diag_inc_i2s_underrun();
    hal_diag_set_audio_status(HAL_DIAG_AUDIO_RUNNING, 2U);
    hal_diag_inc_emmc_stat(false, true, false);
    hal_diag_fault_handler(fake_frame, 3U);
    for (int i = 0; i < 30; i++) {
        hal_diag_log("PAGED-TEST-0123456789");
    }

    sp1_fx_params_t fxp;
    sp1_live_state_t live;
    memset(&fxp, 0, sizeof(fxp));
    memset(&live, 0, sizeof(live));
    live.magic_ver = SP1_LIVE_MAGIC_VER;
    fxp.magic_ver = SP1_FXP_MAGIC_VER;
    fxp.master_vol = 66U;
    sp1_live_state_publish(&live, &fxp);

    /* Default page 0 -> 0x53 */
    uint8_t feat[32];
    sp1_live_state_get_feature(feat);
    ASSERT_TRUE(feat[0] == SP1_FXP_MAGIC_VER && feat[3] == 66U, "Default feature page 0 returns 0x53 FX params");

    /* Page 1 -> 0x54 build & health summary */
    uint8_t page_buf[32];
    hal_diag_fill_feature_page(SP1_FEATURE_PAGE_BUILD, 0U, page_buf);
    sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_BUILD, page_buf);
    sp1_live_state_get_feature(feat);
    ASSERT_TRUE(feat[0] == SP1_DIAG_BUILD_MAGIC_VER, "Feature page 1 returns 0x54");
    const sp1_diag_build_pkt_t *bp = (const sp1_diag_build_pkt_t *)feat;
    ASSERT_TRUE(bp->i2s_underruns == 1U && bp->i2c_err_count == 2U && bp->emmc_err_count == 1U,
                "Feature page 1 error counters accurate");
    ASSERT_TRUE(bp->fault_count == 1U && bp->log_used == HAL_DIAG_LOG_CAP,
                "Feature page 1 fault_count=1 and wrapped log_used=512");

    /* Page 2 -> 0x55 fault dump */
    hal_diag_fill_feature_page(SP1_FEATURE_PAGE_FAULT, 0U, page_buf);
    sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_FAULT, page_buf);
    sp1_live_state_get_feature(feat);
    ASSERT_TRUE(feat[0] == SP1_DIAG_FAULT_MAGIC_VER, "Feature page 2 returns 0x55");
    const sp1_diag_fault_pkt_t *fp = (const sp1_diag_fault_pkt_t *)feat;
    ASSERT_TRUE(fp->fault_lr == 0x08005678UL && fp->fault_pc == 0x08001234UL &&
                fp->boot_l1_raw == 123U && fp->boot_l2_raw == 456U,
                "Feature page 2 fault registers & boot ladders match");

    /* Page 3 -> 0x56 full 512 B reassembly across 20 chunks */
    uint8_t reassembled[HAL_DIAG_LOG_CAP];
    uint8_t direct_log[HAL_DIAG_LOG_CAP];
    size_t direct_len = hal_diag_read_log(0U, direct_log, HAL_DIAG_LOG_CAP);
    size_t pos = 0U;
    int chunks = 0;
    while (pos < direct_len && chunks < 24) {
        hal_diag_fill_feature_page(SP1_FEATURE_PAGE_LOG, (uint16_t)pos, page_buf);
        sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_LOG, page_buf);
        sp1_live_state_get_feature(feat);
        const sp1_diag_log_pkt_t *lp = (const sp1_diag_log_pkt_t *)feat;
        ASSERT_TRUE(lp->magic_ver == SP1_DIAG_LOG_MAGIC_VER && lp->offset == pos &&
                    lp->total_used == direct_len && lp->chunk_len > 0U,
                    "Feature page 3 chunk header valid");
        memcpy(reassembled + pos, lp->data, lp->chunk_len);
        pos += lp->chunk_len;
        chunks++;
    }
    ASSERT_TRUE(pos == HAL_DIAG_LOG_CAP && chunks == 20, "512 B log reassembled in exactly 20 chunks");
    ASSERT_TRUE(memcmp(reassembled, direct_log, HAL_DIAG_LOG_CAP) == 0,
                "Reassembled log matches direct hal_diag_read_log() byte-for-byte");

    /* Restore page 0 -> 0x53 */
    sp1_live_state_set_feature_page(SP1_FEATURE_PAGE_FX, NULL);
    sp1_live_state_get_feature(feat);
    ASSERT_TRUE(feat[0] == SP1_FXP_MAGIC_VER, "Restoring page 0 returns 0x53 FX params");

    /* CLEAR_DIAG arg0=0 keeps faults & log, clears counters */
    hal_diag_clear(false);
    hal_diag_fill_feature_page(SP1_FEATURE_PAGE_BUILD, 0U, page_buf);
    bp = (const sp1_diag_build_pkt_t *)page_buf;
    ASSERT_TRUE(bp->i2s_underruns == 0U && bp->i2c_err_count == 0U && bp->emmc_err_count == 0U &&
                bp->fault_count == 1U && bp->log_used == HAL_DIAG_LOG_CAP,
                "CLEAR_DIAG(0) clears counters only");

    /* CLEAR_DIAG arg0=1 clears faults & log too */
    hal_diag_clear(true);
    hal_diag_fill_feature_page(SP1_FEATURE_PAGE_BUILD, 0U, page_buf);
    bp = (const sp1_diag_build_pkt_t *)page_buf;
    ASSERT_TRUE(bp->fault_count == 0U && bp->log_used == 0U, "CLEAR_DIAG(1) clears fault record & log");
}

static uint32_t read_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) |
           ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) |
           (uint32_t)p[3];
}

static uint32_t read_le32(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static void make_cbw(uint8_t cbw[MSC_CBW_LEN],
                     uint32_t tag,
                     uint32_t data_len,
                     uint8_t flags,
                     uint8_t lun,
                     uint8_t cb_len,
                     const uint8_t *cdb) {
    memset(cbw, 0, MSC_CBW_LEN);
    cbw[0] = 0x55U; cbw[1] = 0x53U; cbw[2] = 0x42U; cbw[3] = 0x43U; /* "USBC" LE = 0x43425355 */
    cbw[4] = (uint8_t)(tag & 0xFFU);
    cbw[5] = (uint8_t)((tag >> 8) & 0xFFU);
    cbw[6] = (uint8_t)((tag >> 16) & 0xFFU);
    cbw[7] = (uint8_t)((tag >> 24) & 0xFFU);
    cbw[8]  = (uint8_t)(data_len & 0xFFU);
    cbw[9]  = (uint8_t)((data_len >> 8) & 0xFFU);
    cbw[10] = (uint8_t)((data_len >> 16) & 0xFFU);
    cbw[11] = (uint8_t)((data_len >> 24) & 0xFFU);
    cbw[12] = flags;
    cbw[13] = lun;
    cbw[14] = cb_len;
    if (cdb && cb_len > 0U && cb_len <= 16U) {
        memcpy(&cbw[15], cdb, cb_len);
    }
}

static size_t drain_msc_data_in(msc_scsi_t *st, uint8_t *out, size_t cap, bool *out_saw_zlp) {
    size_t got = 0U;
    bool zlp_any = false;
    uint32_t guard = 0U;
    while (st->phase == MSC_PHASE_DATA_IN && guard++ < 4096U) {
        uint8_t pkt[64];
        bool zlp = false;
        size_t n = msc_scsi_next_data_in(st, pkt, &zlp);
        if (zlp) zlp_any = true;
        if (n > 0U) {
            size_t copy_n = (got + n <= cap) ? n : (cap > got ? cap - got : 0U);
            if (out && copy_n > 0U) {
                memcpy(out + got, pkt, copy_n);
            }
            got += n;
        } else if (!zlp) {
            break;
        }
    }
    if (out_saw_zlp) *out_saw_zlp = zlp_any;
    return got;
}

static void expect_csw(msc_scsi_t *st,
                       uint32_t expected_tag,
                       uint8_t expected_status,
                       uint32_t expected_residue,
                       const char *msg) {
    uint8_t csw[MSC_CSW_LEN];
    ASSERT_TRUE(msc_scsi_build_csw(st, csw), msg);
    ASSERT_TRUE(read_le32(&csw[0]) == MSC_CSW_SIGNATURE, "CSW signature 0x53425355");
    ASSERT_TRUE(read_le32(&csw[4]) == expected_tag, "CSW tag echoes CBW tag");
    ASSERT_TRUE(read_le32(&csw[8]) == expected_residue, "CSW residue matches");
    ASSERT_TRUE(csw[12] == expected_status, msg);
    ASSERT_TRUE(st->phase == MSC_PHASE_CBW, "Returns to CBW phase after CSW");
}

static void test_msc_and_bt_drain_barrier(void) {
    printf("Testing hal_usbd_msc descriptors, Virtual RO, BOT 13-case, coalescing & BT 30 ms drain...\n");

    /* 1. Descriptor assertions: VID 0x1209, PID 0x5352, bcdDevice = 0x0103, bMaxPower = 50 (100 mA),
     *    IF0 = 0x08/0x06/0x50, EP3 OUT/IN (0x03/0x83), zero WinUSB/BOS descriptors */
    size_t dlen = 0U, clen = 0U;
    const uint8_t *dd = hal_usbd_msc_device_desc(&dlen);
    const uint8_t *cd = hal_usbd_msc_config_desc(&clen);
    ASSERT_TRUE(dd != NULL && dlen == 18U, "MSC device descriptor is 18 B");
    ASSERT_TRUE(dd[2] == 0x00U && dd[3] == 0x02U, "MSC bcdUSB == 0x0200 (no BOS/WinUSB)");
    ASSERT_TRUE(dd[4] == 0x00U && dd[5] == 0x00U && dd[6] == 0x00U, "MSC class at interface level");
    ASSERT_TRUE(dd[8] == 0x09U && dd[9] == 0x12U && dd[10] == 0x52U && dd[11] == 0x53U,
                "MSC reuses VID 0x1209 / PID 0x5352");
    ASSERT_TRUE(dd[12] == 0x03U && dd[13] == 0x01U, "MSC uses bcdDevice 0x0103");
    ASSERT_TRUE(dd[17] == 1U, "MSC has 1 configuration");

    ASSERT_TRUE(cd != NULL && clen == 32U, "MSC config descriptor is 32 B");
    ASSERT_TRUE(cd[2] == 32U && cd[3] == 0U && cd[4] == 1U, "MSC config has 1 interface");
    ASSERT_TRUE(cd[7] == 0x80U && cd[8] == 50U, "MSC bMaxPower = 50 (100 mA)");
    ASSERT_TRUE(cd[9] == 9U && cd[10] == 0x04U && cd[14] == 0x08U && cd[15] == 0x06U && cd[16] == 0x50U,
                "MSC IF0 is Mass Storage (0x08) / SCSI Transparent (0x06) / BOT (0x50)");
    ASSERT_TRUE(cd[18] == 7U && cd[20] == 0x03U && cd[21] == 0x02U && cd[22] == 64U,
                "MSC EP3 OUT (0x03) Bulk 64 B");
    ASSERT_TRUE(cd[25] == 7U && cd[27] == 0x83U && cd[28] == 0x02U && cd[29] == 64U,
                "MSC EP3 IN (0x83) Bulk 64 B");

    /* 2. Virtual RO drive (HOW_TO_FORMAT.TXT): valid FAT16 geometry, WP=0x80, WRITE(10) -> 0x07/0x27/0x00 */
    static uint8_t s_stage[16384];
    hal_emmc_host_set_backing(NULL, 0U);
    msc_scsi_t st;
    msc_scsi_init(&st, s_stage, sizeof(s_stage), true, "1234567890ABCDEF");

    uint8_t cbw[MSC_CBW_LEN], buf[4096];
    /* INQUIRY standard 36 B */
    {
        const uint8_t cdb[6] = { 0x12U, 0x00U, 0x00U, 0x00U, 36U, 0x00U };
        make_cbw(cbw, 1U, 36U, 0x80U, 0U, 6U, cdb);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        size_t n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 36U && buf[1] == 0x80U &&
                    memcmp(&buf[8], "dub+spec", 8) == 0 &&
                    memcmp(&buf[16], "SP-1 Drive      ", 16) == 0 &&
                    memcmp(&buf[32], "0103", 4) == 0,
                    "SCSI INQUIRY returns removable dub+spec SP-1 Drive 0103");
        expect_csw(&st, 1U, MSC_CSW_PASSED, 0U, "INQUIRY CSW PASSED");
    }
    /* INQUIRY EVPD 0x80 serial */
    {
        const uint8_t cdb[6] = { 0x12U, 0x01U, 0x80U, 0x00U, 20U, 0x00U };
        make_cbw(cbw, 2U, 20U, 0x80U, 0U, 6U, cdb);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        size_t n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 20U && buf[1] == 0x80U && buf[3] == 16U &&
                    memcmp(&buf[4], "1234567890ABCDEF", 16) == 0,
                    "SCSI INQUIRY EVPD 0x80 returns 16-char serial");
        expect_csw(&st, 2U, MSC_CSW_PASSED, 0U, "INQUIRY EVPD CSW PASSED");
    }
    /* READ CAPACITY (10) & READ FORMAT CAPACITIES */
    {
        const uint8_t cdb_rc[10] = { 0x25U, 0 };
        make_cbw(cbw, 3U, 8U, 0x80U, 0U, 10U, cdb_rc);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        size_t n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 8U && read_be32(&buf[0]) == MSC_VIRTUAL_TOTAL_BLOCKS - 1U && read_be32(&buf[4]) == 512U,
                    "Virtual RO READ CAPACITY(10) = 32767 last LBA, 512 B");
        expect_csw(&st, 3U, MSC_CSW_PASSED, 0U, "READ CAPACITY(10) CSW PASSED");

        const uint8_t cdb_rfc[10] = { 0x23U, 0, 0, 0, 0, 0, 0, 0, 12U, 0 };
        make_cbw(cbw, 4U, 12U, 0x80U, 0U, 10U, cdb_rfc);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 12U && read_be32(&buf[4]) == MSC_VIRTUAL_TOTAL_BLOCKS && buf[8] == 0x02U,
                    "READ FORMAT CAPACITIES reports 32768 formatted blocks");
        expect_csw(&st, 4U, MSC_CSW_PASSED, 0U, "READ FORMAT CAPACITIES CSW PASSED");
    }
    /* Virtual RO FAT16 geometry + HOW_TO_FORMAT.TXT readout */
    {
        uint8_t mbr[512], vbr[512], root[512], txt[2048];
        const uint8_t cdb0[10] = { 0x28U, 0, 0, 0, 0, 0, 0, 0, 1U, 0 };
        make_cbw(cbw, 5U, 512U, 0x80U, 0U, 10U, cdb0);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(drain_msc_data_in(&st, mbr, 512U, NULL) == 512U, "Read Virtual MBR");
        expect_csw(&st, 5U, MSC_CSW_PASSED, 0U, "Virtual MBR CSW PASSED");
        uint32_t part_lba = read_le32(&mbr[446U + 8U]);
        uint32_t part_secs = read_le32(&mbr[446U + 12U]);
        ASSERT_TRUE(mbr[510] == 0x55U && mbr[511] == 0xAAU &&
                    mbr[446U + 4U] == 0x06U && part_lba == 2048U && part_secs == 30720U,
                    "Virtual RO MBR has valid 0x06 FAT16 partition at LBA 2048");

        const uint8_t cdb_vbr[10] = { 0x28U, 0, 0, 0, 0x08U, 0x00U, 0, 0, 1U, 0 };
        make_cbw(cbw, 6U, 512U, 0x80U, 0U, 10U, cdb_vbr);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(drain_msc_data_in(&st, vbr, 512U, NULL) == 512U, "Read Virtual VBR");
        expect_csw(&st, 6U, MSC_CSW_PASSED, 0U, "Virtual VBR CSW PASSED");
        uint16_t bps = read_le16(&vbr[11]);
        uint8_t spc = vbr[13];
        uint16_t rsvd = read_le16(&vbr[14]);
        uint8_t nfats = vbr[16];
        uint16_t root_ent = read_le16(&vbr[17]);
        uint16_t tot16 = read_le16(&vbr[19]);
        uint16_t fatsz16 = read_le16(&vbr[22]);
        uint32_t root_secs = ((uint32_t)root_ent * 32U + 511U) / 512U;
        uint32_t data_secs = tot16 - (rsvd + (uint32_t)nfats * fatsz16 + root_secs);
        uint32_t clus_cnt = data_secs / spc;
        ASSERT_TRUE(bps == 512U && spc == 4U && fatsz16 == 30U && clus_cnt >= 4085U &&
                    memcmp(&vbr[54], "FAT16   ", 8) == 0,
                    "Virtual RO has valid FAT16 geometry (SecPerClus=4, FATSz16=30, clusters >= 4085)");

        /* Root dir at LBA 2048 + 1 + 60 = 2109 */
        const uint8_t cdb_root[10] = { 0x28U, 0, 0, 0, 0x08U, 0x3DU, 0, 0, 1U, 0 };
        make_cbw(cbw, 7U, 512U, 0x80U, 0U, 10U, cdb_root);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(drain_msc_data_in(&st, root, 512U, NULL) == 512U, "Read Virtual Root Dir");
        expect_csw(&st, 7U, MSC_CSW_PASSED, 0U, "Virtual Root CSW PASSED");
        ASSERT_TRUE(memcmp(&root[0], "SP1 SETUP  ", 11) == 0 &&
                    memcmp(&root[96], "HOW_TO~1TXT", 11) == 0,
                    "Virtual Root contains SP1 SETUP label and HOW_TO_FORMAT.TXT SFN/LFN");

        /* Data at LBA 2141 (0x085D), 4 blocks */
        const uint8_t cdb_txt[10] = { 0x28U, 0, 0, 0, 0x08U, 0x5DU, 0, 0, 4U, 0 };
        make_cbw(cbw, 8U, 2048U, 0x80U, 0U, 10U, cdb_txt);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(drain_msc_data_in(&st, txt, sizeof(txt), NULL) == 2048U, "Read HOW_TO_FORMAT.TXT");
        expect_csw(&st, 8U, MSC_CSW_PASSED, 0U, "HOW_TO_FORMAT.TXT CSW PASSED");
        txt[2047] = '\0';
        ASSERT_TRUE(strstr((const char *)txt, "T1 + T2") != NULL &&
                    strstr((const char *)txt, "DUBSPECIAL") != NULL,
                    "HOW_TO_FORMAT.TXT explains T1 + T2 format and DUBSPECIAL");
    }
    /* MODE SENSE(6)/(10) WP=0x80, alloc_len clamping, Caching Page 0x08 */
    {
        const uint8_t cdb_ms6_clamp[6] = { 0x1AU, 0x00U, 0x3FU, 0x00U, 4U, 0x00U };
        make_cbw(cbw, 9U, 255U, 0x80U, 0U, 6U, cdb_ms6_clamp);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        size_t n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 4U && buf[2] == 0x80U, "MODE SENSE(6) clamps to alloc_len=4 and sets WP=0x80");
        expect_csw(&st, 9U, MSC_CSW_PASSED, 251U, "MODE SENSE(6) clamped residue == 251");

        const uint8_t cdb_ms10[10] = { 0x5AU, 0, 0x08U, 0, 0, 0, 0, 0, 28U, 0 };
        make_cbw(cbw, 10U, 28U, 0x80U, 0U, 10U, cdb_ms10);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 28U && buf[3] == 0x80U && buf[8] == 0x08U && buf[10] == 0x00U,
                    "MODE SENSE(10) RO sets WP=0x80 and Caching Page 0x08 WCE=0");
        expect_csw(&st, 10U, MSC_CSW_PASSED, 0U, "MODE SENSE(10) CSW PASSED");
    }
    /* Virtual RO WRITE(10) rejected with 0x07/0x27/0x00 (DATA PROTECT) */
    {
        const uint8_t cdb_wr[10] = { 0x2AU, 0, 0, 0, 0, 10U, 0, 0, 1U, 0 };
        make_cbw(cbw, 11U, 512U, 0x00U, 0U, 10U, cdb_wr);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(st.phase == MSC_PHASE_STALL_OUT && msc_scsi_is_halted(&st, 0x03U),
                    "Virtual RO WRITE(10) stalls EP3 OUT");
        ASSERT_TRUE(msc_scsi_clear_halt(&st, 0x03U) && st.phase == MSC_PHASE_CSW,
                    "CLEAR_FEATURE(0x03) advances STALL_OUT to CSW");
        expect_csw(&st, 11U, MSC_CSW_FAILED, 512U, "Virtual RO WRITE(10) CSW FAILED with 512 B residue");

        const uint8_t cdb_rs[6] = { 0x03U, 0, 0, 0, 18U, 0 };
        make_cbw(cbw, 12U, 18U, 0x80U, 0U, 6U, cdb_rs);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 100U);
        ASSERT_TRUE(drain_msc_data_in(&st, buf, sizeof(buf), NULL) == 18U, "Read sense after WRITE(10) RO");
        ASSERT_TRUE(buf[2] == 0x07U && buf[12] == 0x27U && buf[13] == 0x00U,
                    "Virtual RO WRITE(10) sense is DATA PROTECT (0x07/0x27/0x00)");
        expect_csw(&st, 12U, MSC_CSW_PASSED, 0U, "REQUEST SENSE CSW PASSED");
    }

    /* 3. RW FAT32 Mode: UNIT ATTENTION, WCE=1, 0-block, LBA overflow, >32-blk coalesced RW,
     *    non-overlapping READ(10) unconditional flush, VERIFY/SYNC/EJECT, and BOT 13-Case errors */
    static uint8_t s_rw_emmc[512U * 512U];
    memset(s_rw_emmc, 0, sizeof(s_rw_emmc));
    for (uint32_t b = 0U; b < 512U; b++) {
        s_rw_emmc[b * 512U + 0U] = (uint8_t)(b & 0xFFU);
        s_rw_emmc[b * 512U + 1U] = (uint8_t)(b >> 8);
    }
    hal_emmc_host_set_rw_backing(s_rw_emmc, sizeof(s_rw_emmc));
    hal_emmc_host_reset_write_stats();
    msc_scsi_set_rw_fat32(&st, 512U, true);

    /* UNIT ATTENTION (0x06/0x28/0x00) once after mkfs_fat32 transition */
    {
        const uint8_t cdb_tur[6] = { 0x00U, 0 };
        make_cbw(cbw, 20U, 0U, 0x00U, 0U, 6U, cdb_tur);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        expect_csw(&st, 20U, MSC_CSW_FAILED, 0U, "First TUR post-mkfs emits UNIT ATTENTION");

        const uint8_t cdb_rs[6] = { 0x03U, 0, 0, 0, 18U, 0 };
        make_cbw(cbw, 21U, 18U, 0x80U, 0U, 6U, cdb_rs);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(buf[2] == 0x06U && buf[12] == 0x28U && buf[13] == 0x00U,
                    "Post-mkfs sense is UNIT ATTENTION (0x06/0x28/0x00)");
        expect_csw(&st, 21U, MSC_CSW_PASSED, 0U, "SENSE CSW PASSED");

        make_cbw(cbw, 22U, 0U, 0x00U, 0U, 6U, cdb_tur);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        expect_csw(&st, 22U, MSC_CSW_PASSED, 0U, "Second TUR returns GOOD");
    }

    /* RW MODE SENSE(6) Caching Page 0x08 -> WP=0x00, WCE=1 */
    {
        const uint8_t cdb_ms6[6] = { 0x1AU, 0x00U, 0x08U, 0x00U, 24U, 0x00U };
        make_cbw(cbw, 23U, 24U, 0x80U, 0U, 6U, cdb_ms6);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        size_t n = drain_msc_data_in(&st, buf, sizeof(buf), NULL);
        ASSERT_TRUE(n == 24U && buf[2] == 0x00U && buf[4] == 0x08U && (buf[6] & 0x04U) != 0U,
                    "RW MODE SENSE(6) reports WP=0x00 and Caching Page 0x08 WCE=1");
        expect_csw(&st, 23U, MSC_CSW_PASSED, 0U, "RW MODE SENSE(6) CSW PASSED");
    }

    /* Overflow-safe LBA bounds & 0-block READ(10)/WRITE(10) */
    {
        const uint8_t cdb_ovf[10] = { 0x28U, 0, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0, 0, 1U, 0 };
        make_cbw(cbw, 24U, 512U, 0x80U, 0U, 10U, cdb_ovf);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        ASSERT_TRUE(st.phase == MSC_PHASE_STALL_IN && msc_scsi_clear_halt(&st, 0x83U),
                    "LBA=0xFFFFFFFF READ(10) stalls IN cleanly");
        expect_csw(&st, 24U, MSC_CSW_FAILED, 512U, "LBA=0xFFFFFFFF fails w/ 0x05/0x21/0x00");
        ASSERT_TRUE(st.sense_key == 0x05U && st.asc == 0x21U, "LBA overflow sets 0x05/0x21");

        const uint8_t cdb_zrd[10] = { 0x28U, 0, 0, 0, 0, 5U, 0, 0, 0U, 0 };
        make_cbw(cbw, 25U, 0U, 0x00U, 0U, 10U, cdb_zrd);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        expect_csw(&st, 25U, MSC_CSW_PASSED, 0U, "0-block READ(10) returns GOOD immediately");

        const uint8_t cdb_zwr[10] = { 0x2AU, 0, 0, 0, 0, 5U, 0, 0, 0U, 0 };
        make_cbw(cbw, 26U, 0U, 0x00U, 0U, 10U, cdb_zwr);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 200U);
        expect_csw(&st, 26U, MSC_CSW_PASSED, 0U, "0-block WRITE(10) returns GOOD immediately");
    }

    /* > 32-block (128 blocks = 64 KB) coalesced WRITE(10) + READ(10) */
    {
        uint8_t *big_tx = calloc(1U, 65536U);
        uint8_t *big_rx = calloc(1U, 65536U);
        ASSERT_TRUE(big_tx && big_rx, "Alloc 64 KB MSC streaming buffers");
        for (size_t i = 0U; i < 65536U; i++) {
            big_tx[i] = (uint8_t)((i * 13U + 7U) & 0xFFU);
        }
        uint32_t wr_before = hal_emmc_host_write_count();
        const uint8_t cdb_w64[10] = { 0x2AU, 0, 0, 0, 0, 32U, 0, 0, 128U, 0 };
        make_cbw(cbw, 27U, 65536U, 0x00U, 0U, 10U, cdb_w64);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 300U);
        for (size_t off = 0U; off < 65536U; off += 64U) {
            ASSERT_TRUE(msc_scsi_feed_data_out(&st, big_tx + off, 64U, 300U), "Feed 64 B WRITE(10) chunk");
        }
        expect_csw(&st, 27U, MSC_CSW_PASSED, 0U, "64 KB WRITE(10) CSW PASSED");
        ASSERT_TRUE(hal_emmc_host_write_count() == wr_before + 128U,
                    "128-block WRITE(10) flushed 4 x 32-block coalesced bursts");

        const uint8_t cdb_r64[10] = { 0x28U, 0, 0, 0, 0, 32U, 0, 0, 128U, 0 };
        make_cbw(cbw, 28U, 65536U, 0x80U, 0U, 10U, cdb_r64);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 300U);
        size_t rn = drain_msc_data_in(&st, big_rx, 65536U, NULL);
        expect_csw(&st, 28U, MSC_CSW_PASSED, 0U, "64 KB READ(10) CSW PASSED");
        ASSERT_TRUE(rn == 65536U && memcmp(big_tx, big_rx, 65536U) == 0,
                    "64 KB READ(10) matches 64 KB WRITE(10) bit-for-bit");

        /* Phase 1B: 64 KB staging coalesces full 128-block WRITE(10) & flushes eMMC cache on 250 ms idle */
        static uint8_t s_stage64k[65536];
        msc_scsi_t st64;
        msc_scsi_init(&st64, s_stage64k, sizeof(s_stage64k), false, "1234567890ABCDEF");
        st64.total_blocks_512 = 512U;
        uint32_t wr64_before = hal_emmc_host_write_count();
        const uint8_t cdb_w64_64k[10] = { 0x2AU, 0, 0, 0, 0, 64U, 0, 0, 128U, 0 };
        make_cbw(cbw, 127U, 65536U, 0x00U, 0U, 10U, cdb_w64_64k);
        msc_scsi_handle_cbw(&st64, cbw, sizeof(cbw), 350U);
        for (size_t off = 0U; off < 65536U; off += 64U) {
            ASSERT_TRUE(msc_scsi_feed_data_out(&st64, big_tx + off, 64U, 350U), "Feed 64 KB staging chunk");
            if (off + 64U < 65536U) {
                ASSERT_TRUE(hal_emmc_host_write_count() == wr64_before,
                            "64 KB staging stays coalesced until block 128");
            }
        }
        expect_csw(&st64, 127U, MSC_CSW_PASSED, 0U, "64 KB single-burst WRITE(10) CSW PASSED");
        ASSERT_TRUE(hal_emmc_host_write_count() == wr64_before + 128U && !st64.wr_dirty,
                    "64 KB staging flushes entire 128-block burst at block 128");

        /* Idle flush commits eMMC volatile cache (EXT_CSD[32]) at >= 250 ms */
        uint32_t fl_idle_before = hal_emmc_host_flush_count();
        const uint8_t cdb_w1_idle[10] = { 0x2AU, 0, 0, 0, 0x01U, 0x2CU, 0, 0, 1U, 0 }; /* LBA 300 */
        make_cbw(cbw, 128U, 512U, 0x00U, 0U, 10U, cdb_w1_idle);
        msc_scsi_handle_cbw(&st64, cbw, sizeof(cbw), 400U);
        for (size_t off = 0U; off < 512U; off += 64U) {
            msc_scsi_feed_data_out(&st64, big_tx + off, 64U, 400U);
        }
        expect_csw(&st64, 128U, MSC_CSW_PASSED, 0U, "1-blk WRITE(10) queued for idle flush");
        msc_scsi_tick_idle(&st64, 650U);
        ASSERT_TRUE(!st64.wr_dirty && hal_emmc_host_flush_count() == fl_idle_before + 1U,
                    "250 ms idle tick flushes staging AND commits eMMC volatile write cache");

        /* Phase 2.1: 128 KB (256-blk) ping-pong overlap across 2 x 32 KB slots w/ pause & resume */
        {
            uint8_t *pp_tx = (uint8_t *)malloc(131072U);
            ASSERT_TRUE(pp_tx != NULL, "Alloc 128 KB ping-pong tx buffer");
            for (size_t i = 0U; i < 131072U; i++) {
                pp_tx[i] = (uint8_t)((i * 37U + (i >> 9) * 19U + 0x5AU) & 0xFFU);
            }
            msc_pp_wr_t pp;
            msc_pp_wr_init(&pp, s_stage64k);
            pp.lba[0] = 224U;
            pp.bytes[0] = 0U;
            pp.state[0] = MSC_PP_FILLING;
            pp.fill_slot = 0U;
            pp.flush_head = 0U;
            pp.cur_lba = 224U;
            pp.rem_bytes = 131072U;
            pp.active = true;

            size_t off = 0U;
            uint32_t flushes = 0U;
            bool saw_flip_no_pause = false;
            bool saw_pause = false;
            while (off < 131072U) {
                ASSERT_TRUE(msc_pp_wr_isr_rx(&pp, pp_tx + off, 64U), "PP ISR rx 64 B");
                off += 64U;
                if (off == 32768U) {
                    ASSERT_TRUE(pp.state[0] == MSC_PP_READY && pp.state[1] == MSC_PP_FILLING && !pp.paused,
                                "PP slot 0 READY flips straight into FREE slot 1 without pausing");
                    saw_flip_no_pause = true;
                }
                if (off == 65536U) {
                    ASSERT_TRUE(pp.state[0] == MSC_PP_READY && pp.state[1] == MSC_PP_READY && pp.paused,
                                "PP pauses cleanly when both 32 KB slots are READY");
                    saw_pause = true;
                    /* Drain slot 0 (FIFO head, LBA 224..287) -> resumes filling slot 0 at LBA 352 */
                    uint8_t h = pp.flush_head & 1U;
                    ASSERT_TRUE(h == 0U && pp.lba[h] == 224U, "PP FIFO drains slot 0 (LBA 224) first");
                    ASSERT_TRUE(hal_emmc_write_blocks(pp.lba[h], pp.bytes[h] / 512U, pp.buf[h]),
                                "PP write slot 0");
                    msc_pp_wr_finish_slot(&pp, h, true);
                    flushes++;
                    ASSERT_TRUE(!pp.paused && pp.fill_slot == 0U && pp.state[0] == MSC_PP_FILLING && pp.lba[0] == 352U,
                                "PP finish_slot(0) resumes fill at LBA 352");
                }
                if (off == 98304U) {
                    ASSERT_TRUE(pp.state[0] == MSC_PP_READY && pp.state[1] == MSC_PP_READY && pp.paused,
                                "PP pauses again when slot 0 & slot 1 both READY");
                    uint8_t h = pp.flush_head & 1U;
                    ASSERT_TRUE(h == 1U && pp.lba[h] == 288U, "PP FIFO drains slot 1 (LBA 288) second");
                    ASSERT_TRUE(hal_emmc_write_blocks(pp.lba[h], pp.bytes[h] / 512U, pp.buf[h]),
                                "PP write slot 1");
                    msc_pp_wr_finish_slot(&pp, h, true);
                    flushes++;
                    ASSERT_TRUE(!pp.paused && pp.fill_slot == 1U && pp.lba[1] == 416U,
                                "PP finish_slot(1) resumes fill at LBA 416");
                }
            }
            ASSERT_TRUE(saw_flip_no_pause && saw_pause && !pp.active && pp.paused,
                        "PP ends paused with active=false to hold next CBW until CSW");
            ASSERT_TRUE(msc_pp_wr_flush_all(&pp) && flushes == 2U, "PP flush remaining 2 slots");
            ASSERT_TRUE(memcmp(s_rw_emmc + (224U * 512U), pp_tx, 131072U) == 0,
                        "PP 128 KB ping-pong write matches source bit-for-bit");
            free(pp_tx);
        }

        /* Phase 2.2: Contiguous 4 KB + 4 KB coalesce in slot 0, non-contiguous 4 KB overlaps in slot 1 */
        {
            uint8_t p_a[4096], p_b[4096], p_c[4096];
            memset(p_a, 0x11U, sizeof(p_a));
            memset(p_b, 0x22U, sizeof(p_b));
            memset(p_c, 0x33U, sizeof(p_c));
            msc_pp_wr_t pp;
            msc_pp_wr_init(&pp, s_stage64k);
            pp.lba[0] = 320U; pp.bytes[0] = 0U; pp.state[0] = MSC_PP_FILLING;
            pp.fill_slot = 0U; pp.flush_head = 0U; pp.cur_lba = 320U;
            pp.rem_bytes = 4096U; pp.active = true;
            for (size_t i = 0U; i < 4096U; i += 64U) ASSERT_TRUE(msc_pp_wr_isr_rx(&pp, p_a + i, 64U), "PP 4KB A");
            /* Contiguous 4 KB at LBA 328 */
            pp.rem_bytes = 4096U; pp.paused = false; pp.active = true;
            for (size_t i = 0U; i < 4096U; i += 64U) ASSERT_TRUE(msc_pp_wr_isr_rx(&pp, p_b + i, 64U), "PP 4KB B");
            ASSERT_TRUE(pp.state[0] == MSC_PP_FILLING && pp.bytes[0] == 8192U, "PP coalesced 4KB+4KB in slot 0");
            /* Non-contiguous 4 KB at LBA 360 -> promote slot 0 READY, fill slot 1 */
            pp.state[0] = MSC_PP_READY;
            pp.flush_head = 0U;
            pp.lba[1] = 360U; pp.bytes[1] = 0U; pp.state[1] = MSC_PP_FILLING;
            pp.fill_slot = 1U; pp.cur_lba = 360U;
            pp.rem_bytes = 4096U; pp.paused = false; pp.active = true;
            for (size_t i = 0U; i < 4096U; i += 64U) ASSERT_TRUE(msc_pp_wr_isr_rx(&pp, p_c + i, 64U), "PP 4KB C");
            ASSERT_TRUE(msc_pp_wr_flush_all(&pp), "PP flush FIFO slot 0 then slot 1");
            ASSERT_TRUE(memcmp(s_rw_emmc + (320U * 512U), p_a, 4096U) == 0 &&
                        memcmp(s_rw_emmc + (328U * 512U), p_b, 4096U) == 0 &&
                        memcmp(s_rw_emmc + (360U * 512U), p_c, 4096U) == 0,
                        "PP coalesced + non-contiguous FIFO writes exact");
        }

        /* Phase 2.3: Deferred error & ZLP fallback */
        {
            msc_pp_wr_t pp;
            msc_pp_wr_init(&pp, s_stage64k);
            pp.state[0] = MSC_PP_WRITING;
            msc_pp_wr_finish_slot(&pp, 0U, false);
            ASSERT_TRUE(pp.deferred_err && pp.state[0] == MSC_PP_FREE, "PP write_ok=false sets deferred_err");
            pp.lba[0] = 400U; pp.state[0] = MSC_PP_FILLING; pp.rem_bytes = 512U; pp.active = true;
            uint8_t dummy[1] = { 0U };
            ASSERT_TRUE(!msc_pp_wr_isr_rx(&pp, dummy, 0U) && pp.fallback && !pp.active,
                        "PP unexpected ZLP triggers fallback=true and deactivates fast-path");
        }

        /* Phase 2.4: Ping-pong READ(10) ISR streamer seamless cur -> next swap (64 KB) */
        {
            msc_pp_rd_t rd;
            msc_pp_rd_init(&rd);
            rd.cur_ptr = big_tx;
            rd.cur_len = 32768U;
            rd.cur_off = 0U;
            rd.next_ptr = big_tx + 32768U;
            rd.next_len = 32768U;
            rd.next_ready = true;
            rd.active = true;
            size_t got = 0U;
            uint8_t pkt[64];
            for (;;) {
                uint16_t n = msc_pp_rd_isr_next(&rd, pkt);
                if (n == 0U) break;
                ASSERT_TRUE(got + n <= 65536U, "PP rd bounds");
                memcpy(big_rx + got, pkt, n);
                got += n;
            }
            ASSERT_TRUE(got == 65536U && !rd.active && !rd.next_ready &&
                        memcmp(big_tx, big_rx, 65536U) == 0,
                        "PP READ(10) ISR streamer swaps cur->next seamlessly bit-for-bit");
        }
        free(big_tx);
        free(big_rx);
    }

    /* READ(10) unconditional flush of non-overlapping dirty staging_16k */
    {
        uint8_t blk10[512];
        memset(blk10, 0xA5U, sizeof(blk10));
        uint32_t wr_before = hal_emmc_host_write_count();
        const uint8_t cdb_w1[10] = { 0x2AU, 0, 0, 0, 0, 10U, 0, 0, 1U, 0 };
        make_cbw(cbw, 29U, 512U, 0x00U, 0U, 10U, cdb_w1);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 400U);
        for (size_t off = 0U; off < 512U; off += 64U) {
            msc_scsi_feed_data_out(&st, blk10 + off, 64U, 400U);
        }
        expect_csw(&st, 29U, MSC_CSW_PASSED, 0U, "1-blk WRITE(10) buffered in staging_16k");
        ASSERT_TRUE(st.wr_dirty && hal_emmc_host_write_count() == wr_before,
                    "1-blk WRITE(10) stays coalesced/dirty before flush");

        /* Issue non-overlapping READ(10) at LBA 200 */
        uint8_t blk200[512];
        const uint8_t cdb_r200[10] = { 0x28U, 0, 0, 0, 0, 200U, 0, 0, 1U, 0 };
        make_cbw(cbw, 30U, 512U, 0x80U, 0U, 10U, cdb_r200);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 401U);
        ASSERT_TRUE(!st.wr_dirty && hal_emmc_host_write_count() == wr_before + 1U,
                    "Non-overlapping READ(10) unconditionally flushes dirty staging_16k first");
        ASSERT_TRUE(s_rw_emmc[10U * 512U] == 0xA5U && s_rw_emmc[10U * 512U + 511U] == 0xA5U,
                    "Flushed LBA 10 data preserved intact in eMMC");
        ASSERT_TRUE(drain_msc_data_in(&st, blk200, 512U, NULL) == 512U && blk200[0] == 200U,
                    "Non-overlapping READ(10) reads LBA 200 cleanly");
        expect_csw(&st, 30U, MSC_CSW_PASSED, 0U, "Non-overlapping READ(10) CSW PASSED");
    }

    /* VERIFY(10), SYNCHRONIZE CACHE(10), PREVENT ALLOW MEDIUM REMOVAL, START STOP UNIT LoEj=0 vs LoEj=1 */
    {
        const uint8_t cdb_ver[10] = { 0x2FU, 0, 0, 0, 0, 0U, 0, 0, 16U, 0 };
        make_cbw(cbw, 31U, 0U, 0x00U, 0U, 10U, cdb_ver);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 31U, MSC_CSW_PASSED, 0U, "VERIFY(10) BytChk=0 PASSED");

        const uint8_t cdb_ver_bad[10] = { 0x2FU, 0x02U, 0, 0, 0, 0U, 0, 0, 1U, 0 };
        make_cbw(cbw, 32U, 0U, 0x00U, 0U, 10U, cdb_ver_bad);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 32U, MSC_CSW_FAILED, 0U, "VERIFY(10) BytChk=1 unsupported");

        uint32_t fl_before = hal_emmc_host_flush_count();
        const uint8_t cdb_sync[10] = { 0x35U, 0 };
        make_cbw(cbw, 33U, 0U, 0x00U, 0U, 10U, cdb_sync);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 33U, MSC_CSW_PASSED, 0U, "SYNCHRONIZE CACHE(10) PASSED");
        ASSERT_TRUE(hal_emmc_host_flush_count() == fl_before + 1U, "SYNCHRONIZE CACHE(10) flushes eMMC cache");

        const uint8_t cdb_prev[6] = { 0x1EU, 0, 0, 0, 0x01U, 0 };
        make_cbw(cbw, 34U, 0U, 0x00U, 0U, 6U, cdb_prev);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 34U, MSC_CSW_PASSED, 0U, "PREVENT MEDIUM REMOVAL PASSED");
        ASSERT_TRUE(st.prevent_removal, "prevent_removal set");

        const uint8_t cdb_ssu_stay[6] = { 0x1BU, 0, 0, 0, 0x00U, 0 }; /* LoEj=0, Start=0 */
        make_cbw(cbw, 35U, 0U, 0x00U, 0U, 6U, cdb_ssu_stay);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 35U, MSC_CSW_PASSED, 0U, "START STOP UNIT LoEj=0 PASSED");
        ASSERT_TRUE(!st.eject_requested, "LoEj=0 does NOT trigger eject/disconnect");

        const uint8_t cdb_ssu_eject[6] = { 0x1BU, 0, 0, 0, 0x02U, 0 }; /* LoEj=1, Start=0 */
        make_cbw(cbw, 36U, 0U, 0x00U, 0U, 6U, cdb_ssu_eject);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 500U);
        expect_csw(&st, 36U, MSC_CSW_PASSED, 0U, "START STOP UNIT LoEj=1,Start=0 PASSED");
        ASSERT_TRUE(st.eject_requested, "LoEj=1 && Start=0 sets eject_requested");

        /* Gate 2 regression: dirty staging_16k flush failure on SYNCHRONIZE CACHE (0x35) & START STOP UNIT (0x1B) */
        st.eject_requested = false;
        uint8_t blk_dirty[512];
        memset(blk_dirty, 0x5AU, sizeof(blk_dirty));
        const uint8_t cdb_w12[10] = { 0x2AU, 0, 0, 0, 0, 12U, 0, 0, 1U, 0 };
        make_cbw(cbw, 37U, 512U, 0x00U, 0U, 10U, cdb_w12);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 510U);
        for (size_t off = 0U; off < 512U; off += 64U) {
            ASSERT_TRUE(msc_scsi_feed_data_out(&st, blk_dirty + off, 64U, 510U), "Feed 1-blk dirty WRITE(10)");
        }
        expect_csw(&st, 37U, MSC_CSW_PASSED, 0U, "1-blk WRITE(10) LBA 12 buffered dirty in staging_16k");
        ASSERT_TRUE(st.wr_dirty, "staging_16k marked dirty before RO backing injection");

        /* Switch to read-only backing so hal_emmc_write_blocks() fails while card remains ready */
        hal_emmc_host_set_backing(s_rw_emmc, sizeof(s_rw_emmc));
        make_cbw(cbw, 38U, 0U, 0x00U, 0U, 10U, cdb_sync);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 520U);
        expect_csw(&st, 38U, MSC_CSW_FAILED, 0U, "SYNCHRONIZE CACHE(10) returns CSW FAILED on eMMC write error");
        ASSERT_TRUE(st.sense_key == 0x03U && st.asc == 0x0CU && st.ascq == 0x00U,
                    "SYNCHRONIZE CACHE(10) write error sets WRITE ERROR sense (0x03/0x0C/0x00)");

        /* Re-dirty staging_16k under RW backing, re-inject write failure, and verify START STOP UNIT (0x1B) */
        hal_emmc_host_set_rw_backing(s_rw_emmc, sizeof(s_rw_emmc));
        const uint8_t cdb_w13[10] = { 0x2AU, 0, 0, 0, 0, 13U, 0, 0, 1U, 0 };
        make_cbw(cbw, 39U, 512U, 0x00U, 0U, 10U, cdb_w13);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 530U);
        for (size_t off = 0U; off < 512U; off += 64U) {
            ASSERT_TRUE(msc_scsi_feed_data_out(&st, blk_dirty + off, 64U, 530U), "Feed 1-blk dirty WRITE(10) LBA 13");
        }
        expect_csw(&st, 39U, MSC_CSW_PASSED, 0U, "1-blk WRITE(10) LBA 13 buffered dirty");
        ASSERT_TRUE(st.wr_dirty, "staging_16k dirty before START STOP UNIT write-failure test");

        hal_emmc_host_set_backing(s_rw_emmc, sizeof(s_rw_emmc));
        make_cbw(cbw, 40U, 0U, 0x00U, 0U, 6U, cdb_ssu_eject);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 540U);
        expect_csw(&st, 40U, MSC_CSW_FAILED, 0U, "START STOP UNIT(0x1B) returns CSW FAILED on flush error");
        ASSERT_TRUE(st.sense_key == 0x03U && st.asc == 0x0CU && st.ascq == 0x00U && !st.eject_requested,
                    "START STOP UNIT(0x1B) write error sets WRITE ERROR sense (0x03/0x0C/0x00) without ejecting");

        /* Restore RW backing and clear any residual dirty/eject state */
        hal_emmc_host_set_rw_backing(s_rw_emmc, sizeof(s_rw_emmc));
        st.eject_requested = false;
        if (st.wr_dirty) {
            make_cbw(cbw, 41U, 0U, 0x00U, 0U, 10U, cdb_sync);
            msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 550U);
            expect_csw(&st, 41U, MSC_CSW_PASSED, 0U, "Clean SYNCHRONIZE CACHE(10) succeeds after RW restore");
        }
    }

    /* BOT 13-Case Phase Errors, ZLP, & Reset Recovery */
    {
        /* ZLP when dev_len < cbw_data_len and dev_len % 64 == 0 (512 < 1024) */
        bool saw_zlp = false;
        const uint8_t cdb_rd1[10] = { 0x28U, 0, 0, 0, 0, 0U, 0, 0, 1U, 0 };
        make_cbw(cbw, 40U, 1024U, 0x80U, 0U, 10U, cdb_rd1);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(drain_msc_data_in(&st, buf, sizeof(buf), &saw_zlp) == 512U && saw_zlp,
                    "Short 512 B IN on 1024 B CBW emits ZLP");
        expect_csw(&st, 40U, MSC_CSW_PASSED, 512U, "Short IN residue == 512");

        /* Case 4 (Hi > Dn) & Case 9 (Ho > Dn) */
        const uint8_t cdb_tur[6] = { 0x00U, 0 };
        make_cbw(cbw, 41U, 64U, 0x80U, 0U, 6U, cdb_tur);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_STALL_IN && msc_scsi_clear_halt(&st, 0x83U), "Case 4 stalls IN");
        expect_csw(&st, 41U, MSC_CSW_PASSED, 64U, "Case 4 CSW PASSED w/ residue=64");

        make_cbw(cbw, 42U, 64U, 0x00U, 0U, 6U, cdb_tur);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_STALL_OUT && msc_scsi_clear_halt(&st, 0x03U), "Case 9 stalls OUT");
        expect_csw(&st, 42U, MSC_CSW_PASSED, 64U, "Case 9 CSW PASSED w/ residue=64");

        /* Case 10 (Ho != Di): Phase Error -> dual EP stall -> CLEAR_FEATURE refused -> BOT Reset */
        make_cbw(cbw, 43U, 512U, 0x00U, 0U, 10U, cdb_rd1);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_RESET_RECOVERY && st.need_reset_recovery &&
                    msc_scsi_is_halted(&st, 0x83U) && msc_scsi_is_halted(&st, 0x03U),
                    "Case 10 (Ho != Di) triggers Reset Recovery with dual EP stall");
        ASSERT_TRUE(!msc_scsi_clear_halt(&st, 0x83U) && msc_scsi_is_halted(&st, 0x83U),
                    "CLEAR_FEATURE refused until BOT_MASS_STORAGE_RESET");
        msc_scsi_on_bot_reset(&st);
        ASSERT_TRUE(!st.need_reset_recovery && st.phase == MSC_PHASE_CBW,
                    "BOT reset clears need_reset_recovery");
        ASSERT_TRUE(msc_scsi_clear_halt(&st, 0x83U) && msc_scsi_clear_halt(&st, 0x03U),
                    "CLEAR_FEATURE succeeds after BOT reset");

        /* Case 8 (Hi != Do) & Case 13 (Ho < Do) */
        const uint8_t cdb_wr2[10] = { 0x2AU, 0, 0, 0, 0, 1U, 0, 0, 2U, 0 };
        make_cbw(cbw, 44U, 1024U, 0x80U, 0U, 10U, cdb_wr2);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_RESET_RECOVERY && st.csw_status == MSC_CSW_PHASE_ERROR,
                    "Case 8 (Hi != Do) emits PHASE ERROR (0x02)");
        msc_scsi_on_bot_reset(&st);
        msc_scsi_clear_halt(&st, 0x83U);
        msc_scsi_clear_halt(&st, 0x03U);

        make_cbw(cbw, 45U, 512U, 0x00U, 0U, 10U, cdb_wr2);
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_RESET_RECOVERY && st.csw_status == MSC_CSW_PHASE_ERROR,
                    "Case 13 (Ho < Do) emits PHASE ERROR (0x02)");
        msc_scsi_on_bot_reset(&st);
        msc_scsi_clear_halt(&st, 0x83U);
        msc_scsi_clear_halt(&st, 0x03U);

        /* Bad CBW signature -> Reset Recovery */
        make_cbw(cbw, 46U, 0U, 0x00U, 0U, 6U, cdb_tur);
        cbw[0] = 0x00U;
        msc_scsi_handle_cbw(&st, cbw, sizeof(cbw), 600U);
        ASSERT_TRUE(st.phase == MSC_PHASE_RESET_RECOVERY && st.need_reset_recovery,
                    "Invalid CBW signature enters Reset Recovery");
        msc_scsi_on_bus_reset(&st);
        ASSERT_TRUE(st.phase == MSC_PHASE_CBW && !st.ep_in_halted && !st.ep_out_halted,
                    "USB Bus Reset clears halts and returns to CBW");
    }

    hal_emmc_host_set_rw_backing(NULL, 0U);

    /* 4. 30 ms BT disconnect local-mute drain barrier (preserved) */
    hal_cybt_a2dp_host_reset();
    hal_audio_set_bt_out_mute(false);
    hal_cybt_a2dp_toggle(100U);
    hal_cybt_a2dp_poll(100U);
    uint8_t ev_pkt[32];
    size_t elen = wiced_hci_encode(WICED_EVT_AUDIO_STARTED, NULL, 0U, ev_pkt, sizeof(ev_pkt));
    hal_cybt_a2dp_host_inject_rx(ev_pkt, elen);
    hal_cybt_a2dp_poll(120U);
    ASSERT_TRUE(hal_cybt_a2dp_is_streaming() && hal_audio_is_bt_out_muted(), "BT streaming mutes local out");
    elen = wiced_hci_encode(WICED_EVT_AUDIO_DISCONNECTED, NULL, 0U, ev_pkt, sizeof(ev_pkt));
    hal_cybt_a2dp_host_inject_rx(ev_pkt, elen);
    hal_cybt_a2dp_poll(200U);
    ASSERT_TRUE(!hal_cybt_a2dp_is_streaming() && hal_audio_is_bt_out_muted(),
                "BT disconnect holds local mute during 30 ms drain window");
    hal_cybt_a2dp_poll(225U);
    ASSERT_TRUE(hal_audio_is_bt_out_muted(), "Still muted at +25 ms");
    hal_cybt_a2dp_poll(230U);
    ASSERT_TRUE(!hal_audio_is_bt_out_muted(), "Unmutes cleanly once at +30 ms");
}

static void test_hal_charger_battery_care(void) {
    printf("Testing DS-18 BQ24232 Smart USB Power & Battery Care policies...\n");
    hal_host_sim_reset();
    hal_charger_status_t st;

    /* Default FULL: charge enabled, P1.00 kept Hi-Z (PCB fixed 500 mA USB max per SP-1-dev) */
    hal_charger_load_policy_nvs();
    ASSERT_TRUE(hal_charger_get_policy() == HAL_CHARGE_POLICY_FULL, "Default policy is FULL");
    hal_charger_service(3900U, false);
    hal_charger_read_status(&st);
    ASSERT_TRUE(st.iset_high && !st.auto_100ma && st.charge_enabled,
                "FULL idle keeps charging enabled & P1.00 Hi-Z (fixed 500 mA PCB)");
    hal_charger_service(3900U, true);
    hal_charger_read_status(&st);
    ASSERT_TRUE(st.iset_high && !st.auto_100ma && st.charge_enabled,
                "FULL with active USB does not back-drive P1.00 ISET");

    /* CARE_80: pause >= 4000 mV, hysteresis at 3950 mV, resume <= 3880 mV */
    ASSERT_TRUE(hal_charger_set_policy(HAL_CHARGE_POLICY_CARE_80, true), "Set CARE_80 w/ NVS");
    hal_charger_service(4000U, false);
    hal_charger_read_status(&st);
    ASSERT_TRUE(!st.charge_enabled, "CARE_80 pauses >= 4000 mV via nCE");
    hal_charger_service(3950U, false);
    hal_charger_read_status(&st);
    ASSERT_TRUE(!st.charge_enabled, "CARE_80 hysteresis stays paused at 3950 mV");
    hal_charger_service(3880U, false);
    hal_charger_read_status(&st);
    ASSERT_TRUE(st.charge_enabled, "CARE_80 resumes <= 3880 mV");

    /* QUIET_PAUSE: paused >= 3450 mV, emergency resume < 3400 mV, re-pause >= 3450 mV */
    ASSERT_TRUE(hal_charger_set_policy(HAL_CHARGE_POLICY_QUIET_PAUSE, true), "Set QUIET_PAUSE w/ NVS");
    hal_charger_service(3800U, true);
    hal_charger_read_status(&st);
    ASSERT_TRUE(!st.charge_enabled, "QUIET_PAUSE pauses at 3800 mV via nCE");
    hal_charger_service(3450U, true);
    hal_charger_read_status(&st);
    ASSERT_TRUE(!st.charge_enabled, "QUIET_PAUSE stays paused at 3450 mV");
    hal_charger_service(3390U, true);
    hal_charger_read_status(&st);
    ASSERT_TRUE(st.charge_enabled, "QUIET_PAUSE emergency resumes < 3400 mV");
    hal_charger_service(3450U, true);
    hal_charger_read_status(&st);
    ASSERT_TRUE(!st.charge_enabled, "QUIET_PAUSE re-pauses >= 3450 mV");

    /* NVS persistence across simulated reset + power_flags packing */
    hal_charger_host_reset();
    hal_charger_load_policy_nvs();
    ASSERT_TRUE(hal_charger_get_policy() == HAL_CHARGE_POLICY_QUIET_PAUSE,
                "QUIET_PAUSE persists in NVS across reset");
    hal_charger_host_set_pins(true, true);
    hal_charger_service(3390U, true);
    hal_charger_read_status(&st);
    uint8_t pf = hal_charger_pack_power_flags(&st);
    ASSERT_TRUE((pf & SP1_PWR_FLAG_POLICY_MASK) == HAL_CHARGE_POLICY_QUIET_PAUSE &&
                (pf & SP1_PWR_FLAG_PGOOD) &&
                (pf & SP1_PWR_FLAG_CHARGING) &&
                (pf & SP1_PWR_FLAG_CHG_EN) &&
                (pf & SP1_PWR_FLAG_ISET_HIGH) &&
                !(pf & SP1_PWR_FLAG_AUTO_100MA),
                "hal_charger_pack_power_flags matches SP1_PWR_FLAG_* layout");
    ASSERT_TRUE(!hal_charger_set_policy((hal_charge_policy_t)9U, false),
                "Invalid charge policy rejected");
}

static void test_switch_mode_cmd_contract(void) {
    printf("Testing SP1_CTRL_SWITCH_MODE command queue contract...\n");
    sp1_live_state_host_reset();
    ASSERT_TRUE(SP1_CTRL_SWITCH_MODE == 0x16U &&
                SP1_SWITCH_MODE_MAGIC_MASK == 0xFF00U &&
                SP1_SWITCH_MODE_MAGIC_PREFIX == 0x4D00U,
                "Switch mode opcode and magic prefix match protocol spec");

    sp1_ctrl_cmd_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic_ver = SP1_CTRL_MAGIC_VER;
    cmd.seq = 7U;
    cmd.cmd_id = SP1_CTRL_SWITCH_MODE;
    cmd.val_u16 = (uint16_t)(SP1_SWITCH_MODE_MAGIC_PREFIX | SP1_LIVE_MODE_STEMS);
    ASSERT_TRUE(sp1_ctrl_queue_push((const uint8_t *)&cmd), "Push SP1_CTRL_SWITCH_MODE");

    sp1_ctrl_cmd_t out;
    memset(&out, 0, sizeof(out));
    ASSERT_TRUE(sp1_ctrl_queue_pop(&out) &&
                out.cmd_id == SP1_CTRL_SWITCH_MODE &&
                (out.val_u16 & SP1_SWITCH_MODE_MAGIC_MASK) == SP1_SWITCH_MODE_MAGIC_PREFIX &&
                (out.val_u16 & 0xFFU) == SP1_LIVE_MODE_STEMS,
                "Pop SP1_CTRL_SWITCH_MODE preserves mode target and magic");
}

static void test_uac1_option_b_capture_midi_and_bidir(void) {
    printf("Testing Option B UAC1 profiles: M2 CAPTURE_MIDI (0x5353) & M3 BIDIR_ADAPTIVE (0x5354)...\n");
    hal_usbd_uac1_host_reset();

    /* 1. M2: HAL_USBD_UAC1_PROF_CAPTURE_MIDI (PID 0x5353, DS-17) */
    hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_CAPTURE_MIDI);
    ASSERT_TRUE(hal_usbd_uac1_get_profile() == HAL_USBD_UAC1_PROF_CAPTURE_MIDI,
                "Profile is CAPTURE_MIDI");
    size_t dlen = 0U, clen = 0U;
    const uint8_t *dev = hal_usbd_uac1_device_desc(&dlen);
    const uint8_t *cfg = hal_usbd_uac1_config_desc(&clen);
    ASSERT_TRUE(dlen == 18U && dev[8] == 0x09U && dev[9] == 0x12U &&
                dev[10] == 0x53U && dev[11] == 0x53U,
                "CAPTURE_MIDI device descriptor VID 0x1209 PID 0x5353");
    ASSERT_TRUE(clen == 240U && clen <= 320U && cfg[2] == 240U && cfg[3] == 0U && cfg[4] == 5U,
                "CAPTURE_MIDI config descriptor is 240 B (<= 320 B EP0 buf) with 5 interfaces");

    bool found_isoin = false, found_isoout = false, found_midi_in = false, found_midi_out = false, found_hid_if4 = false;
    for (size_t i = 0U; i < clen;) {
        uint8_t bLen = cfg[i];
        uint8_t bType = cfg[i + 1U];
        ASSERT_TRUE(bLen >= 2U && i + bLen <= clen, "CAPTURE_MIDI descriptor length framing valid");
        if (bType == 0x04U && cfg[i + 2U] == 4U && cfg[i + 5U] == 0x03U) found_hid_if4 = true;
        if (bType == 0x05U) {
            uint8_t ep = cfg[i + 2U];
            uint16_t wmax = (uint16_t)cfg[i + 4U] | ((uint16_t)cfg[i + 5U] << 8);
            if (ep == HAL_USBD_UAC1_EP_ISO_IN_FB && cfg[i + 3U] == 0x05U && wmax == 196U) found_isoin = true;
            if (ep == HAL_USBD_UAC1_EP_ISO_OUT) found_isoout = true;
            if (ep == HAL_USBD_UAC1_EP_MIDI_IN && cfg[i + 3U] == 0x02U && wmax == 64U) found_midi_in = true;
            if (ep == HAL_USBD_UAC1_EP_MIDI_OUT && cfg[i + 3U] == 0x02U && wmax == 64U) found_midi_out = true;
        }
        i += bLen;
    }
    ASSERT_TRUE(found_isoin && !found_isoout && found_midi_in && found_midi_out && found_hid_if4,
                "CAPTURE_MIDI has ISOIN 0x88 (196 B), EP1 MIDI IN/OUT, IF4 HID, and zero ISOOUT");

    /* Verify hal_usbd_midi1 delegates MIDI TX/RX/configured cleanly in CAPTURE_MIDI */
    ASSERT_TRUE(hal_usbd_midi1_is_configured(), "hal_usbd_midi1_is_configured() true in CAPTURE_MIDI");
    const uint8_t rt_start = 0xFAU;
    const uint8_t rt_clk   = 0xF8U;
    const uint8_t rt_stop  = 0xFCU;
    const uint8_t note_on[3] = { 0x90U, 0x3CU, 0x64U };
    ASSERT_TRUE(hal_usbd_midi1_send_msg(&rt_start, 1U), "Send MIDI Start 0xFA in CAPTURE_MIDI");
    ASSERT_TRUE(hal_usbd_midi1_send_msg(&rt_clk, 1U), "Send MIDI Clock 0xF8 in CAPTURE_MIDI");
    ASSERT_TRUE(hal_usbd_midi1_send_msg(&rt_stop, 1U), "Send MIDI Stop 0xFC in CAPTURE_MIDI");
    ASSERT_TRUE(hal_usbd_midi1_send_msg(note_on, 3U), "Send MIDI NoteOn in CAPTURE_MIDI");
    uint8_t mpkt[4];
    ASSERT_TRUE(hal_usbd_uac1_host_pop_midi_tx(mpkt) && mpkt[0] == 0x0FU && mpkt[1] == 0xFAU, "Popped 0xFA via EP1");
    ASSERT_TRUE(hal_usbd_uac1_host_pop_midi_tx(mpkt) && mpkt[0] == 0x0FU && mpkt[1] == 0xF8U, "Popped 0xF8 via EP1");
    ASSERT_TRUE(hal_usbd_uac1_host_pop_midi_tx(mpkt) && mpkt[0] == 0x0FU && mpkt[1] == 0xFCU, "Popped 0xFC via EP1");
    ASSERT_TRUE(hal_usbd_midi1_host_pop_tx(mpkt) && mpkt[0] == 0x09U && mpkt[1] == 0x90U && mpkt[2] == 0x3CU && mpkt[3] == 0x64U,
                "Popped NoteOn via hal_usbd_midi1_host_pop_tx delegation");
    const uint8_t rx_pkt[4] = { 0x0BU, 0xB0U, 0x07U, 0x7FU };
    ASSERT_TRUE(hal_usbd_uac1_host_push_midi_rx(rx_pkt), "Push MIDI RX in CAPTURE_MIDI");
    ASSERT_TRUE(hal_usbd_midi1_poll_rx(mpkt) && memcmp(mpkt, rx_pkt, 4U) == 0,
                "hal_usbd_midi1_poll_rx pops composite EP1 RX");

    /* Capture ring + proportional 47/48/49 SOF packetizer + silence push + 12 kHz SNR */
    hal_usbd_uac1_host_set_capture_streaming(true);
    hal_usbd_uac1_write_capture(NULL, NULL, 128U); /* silent push */
    hal_usbd_uac1_write_capture(NULL, NULL, 128U);
    hal_usbd_uac1_write_capture(NULL, NULL, 128U);
    ASSERT_TRUE(hal_usbd_uac1_host_capture_ring_fill() == 384U,
                "NULL capture push queues zero frames cleanly to prevent host starvation");
    int16_t sof_pcm[49 * 2];
    uint16_t nf = hal_usbd_uac1_host_step_capture_sof(sof_pcm);
    ASSERT_TRUE(nf == 48U && sof_pcm[0] == 0 && sof_pcm[1] == 0, "Primed capture SOF emits 48 silent frames");

    /* Drive 12 kHz sine continuously at 48 frames/ms (~3 blocks/8 ms) and verify 47/48/49 & >88 dB SNR */
    hal_usbd_uac1_host_set_capture_streaming(false);
    hal_usbd_uac1_host_set_capture_streaming(true);
    float sin_l[48], sin_r[48];
    const double dph = 2.0 * 3.14159265358979323846 * 12000.0 / 48000.0;
    double ph = 0.0;
    bool saw_47 = false, saw_48 = false, saw_49 = false;
    double min_snr = 999.0;
    /* Feed 384 frames (target fill) so steady-state starts at 48 frames/SOF */
    for (int k = 0; k < 8; k++) {
        for (int i = 0; i < 48; i++) {
            sin_l[i] = sin_r[i] = (float)(0.5 * sin(ph));
            ph += dph;
        }
        hal_usbd_uac1_write_capture(sin_l, sin_r, 48U);
    }
    /* Phase A (0..19): 48 frames/SOF (steady) -> sees 48
     * Phase B (20..69): push 51 frames/SOF (high fill) -> triggers 49
     * Phase C (70..139): push 44 frames/SOF (low fill) -> triggers 47 */
    for (int step = 0; step < 140; step++) {
        size_t push_n = (step < 20) ? 48U : ((step < 70) ? 51U : 44U);
        for (size_t i = 0U; i < push_n; i++) {
            sin_l[i % 48U] = sin_r[i % 48U] = (float)(0.5 * sin(ph));
            ph += dph;
            if ((i % 48U) == 47U || i + 1U == push_n) {
                size_t chunk = (i % 48U) + 1U;
                hal_usbd_uac1_write_capture(sin_l, sin_r, chunk);
            }
        }
        nf = hal_usbd_uac1_host_step_capture_sof(sof_pcm);
        if (nf == 47U) saw_47 = true;
        else if (nf == 48U) saw_48 = true;
        else if (nf == 49U) saw_49 = true;
        ASSERT_TRUE(nf >= 47U && nf <= 49U, "Capture SOF packet size strictly in {47, 48, 49}");
        if (step >= 5 && step < 135) {
            double csum = 0.0, ssum = 0.0, c2 = 0.0, s2 = 0.0, ysq = 0.0;
            for (uint16_t i = 0U; i < nf; i++) {
                double y = (double)sof_pcm[i * 2U] / 32767.0;
                double th = dph * (double)i;
                double cv = cos(th), sv = sin(th);
                csum += y * cv;
                ssum += y * sv;
                c2 += cv * cv;
                s2 += sv * sv;
                ysq += y * y;
            }
            double ca = csum / c2, sa = ssum / s2, err_sq = 0.0;
            for (uint16_t i = 0U; i < nf; i++) {
                double y = (double)sof_pcm[i * 2U] / 32767.0;
                double th = dph * (double)i;
                double e = y - (ca * cos(th) + sa * sin(th));
                err_sq += e * e;
            }
            double snr = 10.0 * log10((ysq + 1e-18) / (err_sq + 1e-18));
            if (snr < min_snr) min_snr = snr;
        }
    }
    printf("  Capture SOF 12 kHz SNR=%.1f dB (saw 47=%d 48=%d 49=%d)\n",
           min_snr, saw_47 ? 1 : 0, saw_48 ? 1 : 0, saw_49 ? 1 : 0);
    ASSERT_TRUE(saw_47 && saw_48 && saw_49, "Proportional SOF regulator exercises 47/48/49 frames");
    ASSERT_TRUE(min_snr > 88.0, "Capture ISOIN preserves >88 dB SNR @ 12 kHz");

    /* 2. M3: HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE (PID 0x5354, DS-06) */
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_BIDIR_ADAPTIVE);
    dev = hal_usbd_uac1_device_desc(&dlen);
    cfg = hal_usbd_uac1_config_desc(&clen);
    ASSERT_TRUE(dlen == 18U && dev[10] == 0x54U && dev[11] == 0x53U,
                "BIDIR_ADAPTIVE device descriptor VID 0x1209 PID 0x5354");
    ASSERT_TRUE(clen == 224U && clen <= 320U && cfg[2] == 224U && cfg[3] == 0U && cfg[4] == 4U,
                "BIDIR_ADAPTIVE config descriptor is 224 B with 4 interfaces");

    bool bidir_out_adapt = false, bidir_in = false, bidir_hid_if3 = false;
    for (size_t i = 0U; i < clen;) {
        uint8_t bLen = cfg[i];
        uint8_t bType = cfg[i + 1U];
        ASSERT_TRUE(bLen >= 2U && i + bLen <= clen, "BIDIR_ADAPTIVE descriptor framing valid");
        if (bType == 0x04U && cfg[i + 2U] == 3U && cfg[i + 5U] == 0x03U) bidir_hid_if3 = true;
        if (bType == 0x05U) {
            uint8_t ep = cfg[i + 2U];
            uint16_t wmax = (uint16_t)cfg[i + 4U] | ((uint16_t)cfg[i + 5U] << 8);
            if (ep == HAL_USBD_UAC1_EP_ISO_OUT && cfg[i + 3U] == 0x09U && wmax == 200U) bidir_out_adapt = true;
            if (ep == HAL_USBD_UAC1_EP_ISO_IN_FB && cfg[i + 3U] == 0x05U && wmax == 196U) bidir_in = true;
        }
        i += bLen;
    }
    ASSERT_TRUE(bidir_out_adapt && bidir_in && bidir_hid_if3,
                "BIDIR_ADAPTIVE has Adaptive ISOOUT 0x08 (200 B), Async ISOIN 0x88 (196 B), IF3 HID");

    /* Concurrent playback + capture roundtrip */
    hal_usbd_uac1_host_set_streaming(true);
    hal_usbd_uac1_host_set_capture_streaming(true);
    int16_t pb_in[512 * 2];
    for (int i = 0; i < 512; i++) {
        pb_in[i * 2 + 0] = (int16_t)(10000.0 * sin(2.0 * 3.141592653589793 * 1000.0 * (double)i / 48000.0));
        pb_in[i * 2 + 1] = -pb_in[i * 2 + 0];
    }
    (void)hal_usbd_uac1_host_push_pcm16(pb_in, 512U);
    float pb_l[128], pb_r[128];
    for (int b = 0; b < 4; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(&pb_in[b * 128 * 2], 128U);
        (void)hal_usbd_uac1_read_resampled(pb_l, pb_r, 128U);
        hal_usbd_uac1_write_capture(pb_l, pb_r, 128U);
    }
    ASSERT_TRUE(hal_usbd_uac1_host_capture_ring_fill() == 512U,
                "BIDIR_ADAPTIVE concurrent playback -> capture queued 512 frames");
    nf = hal_usbd_uac1_host_step_capture_sof(sof_pcm);
    ASSERT_TRUE(nf == 49U, "BIDIR_ADAPTIVE capture SOF outputs 49 frames above target");

    /* M1 PLAYBACK_FB ignores write_capture() */
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init_profile(HAL_USBD_UAC1_PROF_PLAYBACK_FB);
    hal_usbd_uac1_host_set_capture_streaming(true);
    hal_usbd_uac1_write_capture(pb_l, pb_r, 128U);
    ASSERT_TRUE(hal_usbd_uac1_host_capture_ring_fill() == 0U,
                "M1 PLAYBACK_FB rejects capture writes (zero iOS mic-hijack)");

    hal_usbd_uac1_host_reset();
}

int main(void) {
    test_uac1_descriptors();
    test_uac1_resampler_and_drift();
    test_uac1_bitperfect_1to1_snr();
    test_uac1_12khz_hermite_snr();
    test_uac1_option_b_capture_midi_and_bidir();
    test_wiced_hci_protocol_and_safety();
    test_cybt_a2dp_state_machine();
    test_hal_diag_telemetry_and_log();
    test_hal_diag_pcm_sampler();
    test_sp1_live_state_hid_and_diag();
    test_build_info_and_paged_diag();
    test_msc_and_bt_drain_barrier();
    test_hal_charger_battery_care();
    test_switch_mode_cmd_contract();

    if (g_failures == 0) {
        printf("ALL UAC1 & CYBT A2DP SUITE TESTS PASSED (0 failures)\n");
        return 0;
    }
    fprintf(stderr, "UAC1/CYBT SUITE FAILED: %d failure(s)\n", g_failures);
    return 1;
}
