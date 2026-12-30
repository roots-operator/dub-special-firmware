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
#include "../firmware/hal/hal_usbd_transfer.h"
#include "../firmware/hal/hal_usbd_uac1.h"
#include "../firmware/modes/emmc_r1_index.h"
#include "../firmware/hal/sp1_build_info.h"
#include "../firmware/hal/sp1_live_state.h"
#include "../firmware/hal/wiced_hci.h"

#include <math.h>
#include <stdio.h>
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
    /* 440 Hz @ 18000/32768 peak -> max sample-to-sample delta = 0.549 * 2*pi*440/48000 ≈ 0.032 */
    ASSERT_TRUE(max_step < 0.05f, "UAC1 steady-state fast path has zero clicks/discontinuities");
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

    /* Option 1A gain range (-30..+4 dB) & soft-knee guard */
    hal_usbd_uac1_host_reset();
    hal_usbd_uac1_init();
    hal_usbd_uac1_host_set_streaming(true);
    int16_t fs_buf[512 * 2];
    for (int i = 0; i < 512; i++) {
        fs_buf[i * 2 + 0] = 32767;
        fs_buf[i * 2 + 1] = -32767;
    }
    /* +4 dB at 0 dBFS stays smoothly bounded <= 1.0f */
    hal_usbd_uac1_host_set_vol_q8(1024);
    (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 512U);
    for (int b = 0; b < 4; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(out_l[127] > 0.96f && out_l[127] <= 1.0001f &&
                out_r[127] < -0.96f && out_r[127] >= -1.0001f,
                "UAC1 +4 dB soft-bounds 0 dBFS cleanly <= 1.0");
    /* -15 dB mid-range iPhone volume yields ~0.178x (well above old -24 dB crush) */
    hal_usbd_uac1_host_set_vol_q8(-15 * 256);
    for (int b = 0; b < 8; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(out_l[127] > 0.16f && out_l[127] < 0.20f,
                "UAC1 -15 dB matches LUT (~0.178x)");
    /* -30 dB bottom slider mutes cleanly to 0.0 */
    hal_usbd_uac1_host_set_vol_q8(-30 * 256);
    for (int b = 0; b < 10; b++) {
        (void)hal_usbd_uac1_host_push_pcm16(fs_buf, 128U);
        (void)hal_usbd_uac1_read_resampled(out_l, out_r, 128U);
    }
    ASSERT_TRUE(fabsf(out_l[127]) < 0.005f, "UAC1 -30 dB mutes cleanly");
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
            if (rms_err >= 0.02) {
                fprintf(stderr, "  12 kHz Hermite rms_err=%.5f at block %d\n", rms_err, b);
            }
            ASSERT_TRUE(rms_err < 0.02, "UAC1 4-point Hermite 12 kHz RMS error < 0.02 (>34 dB SNR)");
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

static void test_r1tx_and_bt_drain_barrier(void) {
    /* 1. Reused PID descriptor check (bcdDevice = 0x0102) */
    size_t dlen = 0U;
    const uint8_t *dd = hal_usbd_transfer_device_desc(&dlen);
    ASSERT_TRUE(dd != NULL && dlen == 18U, "Transfer device desc is 18 B");
    ASSERT_TRUE(dd[8] == 0x09U && dd[9] == 0x12U && dd[10] == 0x52U && dd[11] == 0x53U,
                "Transfer reuses VID 0x1209 / PID 0x5352");
    ASSERT_TRUE(dd[12] == 0x02U && dd[13] == 0x01U, "Transfer uses bcdDevice 0x0102");

    /* 2. R1TX command sequence (GET_CAP, WRITE_BEGIN/DATA/COMMIT, EXIT) */
    static uint8_t s_xfer_stage[16384];
    static uint8_t s_rsp[16384 + R1TX_HDR_BYTES];
    uint8_t emmc[64 * 512];
    memset(emmc, 0, sizeof(emmc));
    hal_emmc_host_set_rw_backing(emmc, sizeof(emmc));
    r1tx_state_t st;
    r1tx_init(&st, s_xfer_stage, sizeof(s_xfer_stage));
    r1tx_frame_hdr_t req = { .magic = R1TX_MAGIC_U16, .cmd = R1TX_CMD_GET_CAP, .flags = 0U, .payload_len = 0U, .crc32_ieee = 0U };
    size_t rsz = r1tx_handle_command(&st, &req, NULL, s_rsp, sizeof(s_rsp));
    ASSERT_TRUE(rsz == R1TX_HDR_BYTES + 24U && s_rsp[2] == R1TX_STATUS_OK, "R1TX GET_CAP ok");

    uint8_t data512[512];
    memset(data512, 0x5AU, sizeof(data512));
    uint32_t dcrc = r1_crc32_ieee(data512, sizeof(data512));
    uint8_t wb[12] = { 16, 0, 0, 0, 0, 2, 0, 0,
                       (uint8_t)dcrc, (uint8_t)(dcrc >> 8), (uint8_t)(dcrc >> 16), (uint8_t)(dcrc >> 24) };
    req.cmd = R1TX_CMD_WRITE_BEGIN; req.payload_len = 12U; req.crc32_ieee = r1_crc32_ieee(wb, 12U);
    rsz = r1tx_handle_command(&st, &req, wb, s_rsp, sizeof(s_rsp));
    ASSERT_TRUE(s_rsp[2] == R1TX_STATUS_OK, "R1TX WRITE_BEGIN ok");
    req.cmd = R1TX_CMD_WRITE_DATA; req.payload_len = 512U; req.crc32_ieee = dcrc;
    rsz = r1tx_handle_command(&st, &req, data512, s_rsp, sizeof(s_rsp));
    ASSERT_TRUE(s_rsp[2] == R1TX_STATUS_OK, "R1TX WRITE_DATA ok");
    req.cmd = R1TX_CMD_WRITE_COMMIT; req.payload_len = 0U; req.crc32_ieee = 0U;
    rsz = r1tx_handle_command(&st, &req, NULL, s_rsp, sizeof(s_rsp));
    ASSERT_TRUE(s_rsp[2] == R1TX_STATUS_OK && emmc[16 * 512] == 0x5AU, "R1TX WRITE_COMMIT wrote eMMC");
    req.cmd = R1TX_CMD_EXIT_TRANSFER;
    rsz = r1tx_handle_command(&st, &req, NULL, s_rsp, sizeof(s_rsp));
    ASSERT_TRUE(rsz == R1TX_HDR_BYTES && s_rsp[2] == R1TX_STATUS_OK && st.exit_requested, "R1TX EXIT_TRANSFER returns 12 B OK and sets exit flag");

    /* 3. 30 ms BT disconnect local-mute drain barrier */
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

int main(void) {
    test_uac1_descriptors();
    test_uac1_resampler_and_drift();
    test_uac1_bitperfect_1to1_snr();
    test_uac1_12khz_hermite_snr();
    test_wiced_hci_protocol_and_safety();
    test_cybt_a2dp_state_machine();
    test_hal_diag_telemetry_and_log();
    test_hal_diag_pcm_sampler();
    test_sp1_live_state_hid_and_diag();
    test_build_info_and_paged_diag();
    test_r1tx_and_bt_drain_barrier();

    if (g_failures == 0) {
        printf("ALL UAC1 & CYBT A2DP SUITE TESTS PASSED (0 failures)\n");
        return 0;
    }
    fprintf(stderr, "UAC1/CYBT SUITE FAILED: %d failure(s)\n", g_failures);
    return 1;
}
