/*
 * sp1_emu_wasm — Zero-libc WASM32 Export Interface for AudioWorklet (/emu)
 *
 * SPDX-License-Identifier: MIT
 */

#include "sp1_board.h"

#define EXPORT __attribute__((visibility("default")))

#define EMMC_CACHE_SLOTS 128U /* 128 * 8 KB = 1 MB proactive sliding sector cache (~0.9 s 4-stem) */
#define EMMC_SECTOR_SIZE 8192U
#define EMMC_BLANK_4GB_BLOCKS 7733248U

static nrf52840_t   g_soc;
static sp1_inputs_t g_in;
static float        g_pcm_l[128];
static float        g_pcm_r[128];
static uint32_t     g_pcm_wr;
static uint8_t      g_leds[8];
static int16_t      g_usb_in_staging[512 * 2];
static uint8_t      g_cdc_rx_staging[512];
static uint8_t      g_cdc_tx_staging[512];

/* Zero-heap 1 MB sliding eMMC sector cache (8 KB sectors, Worker-prefetched) */
static uint8_t      g_emmc_cache[EMMC_CACHE_SLOTS][EMMC_SECTOR_SIZE];
static uint32_t     g_emmc_tag[EMMC_CACHE_SLOTS];
static uint8_t      g_emmc_valid[EMMC_CACHE_SLOTS];
static uint8_t      g_emmc_stage[EMMC_SECTOR_SIZE];
static uint32_t     g_emmc_last_miss_sector;
static uint32_t     g_emmc_miss_count;
static uint32_t     g_emmc_read_head;
static uint32_t     g_emmc_mounted;

/* Live silicon & resource telemetry exported to /emu UI */
static uint32_t     g_stats[16];
static uint32_t     g_fw_len;
static uint32_t     g_sram_used_bytes;
static uint32_t     g_stack_peak_bytes;
static uint64_t     g_last_tot_cyc;
static uint64_t     g_last_slp_cyc;
static uint64_t     g_cpu_win_dt;
static uint64_t     g_cpu_win_ds;
static uint32_t     g_cpu_win_ticks;
static uint32_t     g_cpu_active_x10;
static uint8_t      g_cpu_has_full_win;

static bool wasm_emmc_read512(void *ctx, uint32_t lba_512, uint8_t out512[512]) {
    (void)ctx;
    if (!g_emmc_mounted) {
        return nrf_emmc_default_read512(lba_512, EMMC_BLANK_4GB_BLOCKS, out512);
    }
    uint32_t sec8k = lba_512 >> 4;
    uint32_t sub   = (lba_512 & 15U) * 512U;
    uint32_t slot  = sec8k & (EMMC_CACHE_SLOTS - 1U);
    if (g_emmc_valid[slot] && g_emmc_tag[slot] == sec8k) {
        g_emmc_read_head = sec8k;
        const uint8_t *src = &g_emmc_cache[slot][sub];
        for (uint32_t i = 0; i < 512U; i++) out512[i] = src[i];
        return true;
    }
    g_emmc_read_head = sec8k;
    g_emmc_last_miss_sector = sec8k;
    g_emmc_miss_count++;
    for (uint32_t i = 0; i < 512U; i++) out512[i] = 0U;
    return false;
}

static void wasm_audio_cb(void *ctx, float l, float r) {
    (void)ctx;
    if (g_pcm_wr < 128U) {
        g_pcm_l[g_pcm_wr] = l;
        g_pcm_r[g_pcm_wr] = r;
        g_pcm_wr++;
    }
}

EXPORT void emu_init(void) {
    nrf_init(&g_soc);
    g_soc.audio_cb = wasm_audio_cb;
    g_soc.audio_ctx = NULL;
    g_in.faders[0] = 0.72f;
    g_in.faders[1] = 0.72f;
    g_in.faders[2] = 0.72f;
    g_in.faders[3] = 0.72f;
    g_in.buttons = 0U;
    g_in.vbat_mv = 3920U;
    g_in.hp_plugged = false;
    g_in.usb_vbus = true;
    g_emmc_mounted = 0U;
    g_emmc_read_head = 0U;
    g_sram_used_bytes = 0U;
    g_stack_peak_bytes = 0U;
    g_last_tot_cyc = 0ULL;
    g_last_slp_cyc = 0ULL;
    g_cpu_win_dt = 0ULL;
    g_cpu_win_ds = 0ULL;
    g_cpu_win_ticks = 0U;
    g_cpu_active_x10 = 0U;
    g_cpu_has_full_win = 0U;
    for (uint32_t i = 0; i < 16U; i++) g_stats[i] = 0U;
    nrf_attach_emmc(&g_soc, wasm_emmc_read512, NULL, EMMC_BLANK_4GB_BLOCKS);
    sp1_board_apply_inputs(&g_soc, &g_in);
}

EXPORT uint8_t *emu_get_flash_ptr(void) {
    return g_soc.flash;
}

EXPORT void emu_boot_app(uint32_t vtor, uint32_t len, uint32_t vbus) {
    g_fw_len = len;
    g_sram_used_bytes = 0U;
    g_stack_peak_bytes = 0U;
    g_last_tot_cyc = 0ULL;
    g_last_slp_cyc = 0ULL;
    g_cpu_win_dt = 0ULL;
    g_cpu_win_ds = 0ULL;
    g_cpu_win_ticks = 0U;
    g_cpu_active_x10 = 0U;
    g_cpu_has_full_win = 0U;
    for (uint32_t i = 0; i < 16U; i++) g_stats[i] = 0U;
    g_in.usb_vbus = vbus != 0U;
    sp1_board_apply_inputs(&g_soc, &g_in);
    nrf_reset(&g_soc, vtor, vbus ? (1U << 20) : (1U << 16));
}

EXPORT void emu_set_fader(uint32_t idx, float val) {
    if (idx < 4U) {
        g_in.faders[idx] = val;
        sp1_board_apply_inputs(&g_soc, &g_in);
    }
}

EXPORT void emu_set_buttons(uint32_t mask) {
    g_in.buttons = mask;
    sp1_board_apply_inputs(&g_soc, &g_in);
}

EXPORT void emu_set_hp_plugged(uint32_t plugged) {
    g_in.hp_plugged = plugged != 0U;
    sp1_board_apply_inputs(&g_soc, &g_in);
}

EXPORT void emu_set_vbus(uint32_t vbus) {
    g_in.usb_vbus = vbus != 0U;
    nrf_set_vbus(&g_soc, g_in.usb_vbus);
}

EXPORT uint32_t emu_is_powered_off(void) {
    return g_soc.system_off;
}

/* Step exact 128-frame 48 kHz quantum (~170,667 CPU cycles @ 64 MHz) */
EXPORT uint32_t emu_step_audio_128(void) {
    g_pcm_wr = 0U;
    if (g_soc.system_off) {
        for (uint32_t i = 0; i < 128U; i++) {
            g_pcm_l[i] = 0.0f;
            g_pcm_r[i] = 0.0f;
        }
        return 0U;
    }
    nrf_run_cycles(&g_soc, 170667U);
    while (g_pcm_wr < 128U) {
        g_pcm_l[g_pcm_wr] = 0.0f;
        g_pcm_r[g_pcm_wr] = 0.0f;
        g_pcm_wr++;
    }
    sp1_board_get_leds(&g_soc, g_leds);

    /* Update silicon resource telemetry (64-quantum ~170.7 ms CPU% window) */
    uint64_t tot = g_soc.cpu.cycles;
    uint64_t slp = g_soc.sleep_cycles;
    uint64_t dt = (tot >= g_last_tot_cyc) ? (tot - g_last_tot_cyc) : tot;
    uint64_t ds = (slp >= g_last_slp_cyc) ? (slp - g_last_slp_cyc) : slp;
    if (ds > dt) ds = dt;
    g_last_tot_cyc = tot;
    g_last_slp_cyc = slp;

    g_cpu_win_dt += dt;
    g_cpu_win_ds += ds;
    g_cpu_win_ticks++;
    if (g_cpu_win_ticks >= 64U) {
        g_cpu_active_x10 = (g_cpu_win_dt > 0ULL)
            ? (uint32_t)(((g_cpu_win_dt - g_cpu_win_ds) * 1000ULL) / g_cpu_win_dt)
            : 0U;
        g_cpu_has_full_win = 1U;
        g_cpu_win_dt = 0ULL;
        g_cpu_win_ds = 0ULL;
        g_cpu_win_ticks = 0U;
    } else if (!g_cpu_has_full_win && g_cpu_win_ticks >= 8U && g_cpu_win_dt > 0ULL) {
        g_cpu_active_x10 = (uint32_t)(((g_cpu_win_dt - g_cpu_win_ds) * 1000ULL) / g_cpu_win_dt);
    }

    uint32_t sp = g_soc.cpu.r[13];
    uint32_t stack_cur = 0U;
    if (sp >= NRF_SRAM_BASE && sp <= (NRF_SRAM_BASE + NRF_SRAM_SIZE)) {
        stack_cur = (NRF_SRAM_BASE + NRF_SRAM_SIZE) - sp;
        if (stack_cur > g_stack_peak_bytes) g_stack_peak_bytes = stack_cur;
    }

    g_sram_used_bytes = nrf_get_sram_touched_bytes(&g_soc);

    uint32_t emmc_valid_slots = 0U;
    for (uint32_t i = 0U; i < EMMC_CACHE_SLOTS; i++) {
        if (g_emmc_valid[i]) emmc_valid_slots++;
    }

    uint32_t vtor = g_soc.boot_vtor;
    uint32_t init_sp = 0U;
    uint32_t reset_pc = 0U;
    if (vtor + 8U <= NRF_FLASH_SIZE) {
        init_sp = (uint32_t)g_soc.flash[vtor]
                | ((uint32_t)g_soc.flash[vtor + 1U] << 8)
                | ((uint32_t)g_soc.flash[vtor + 2U] << 16)
                | ((uint32_t)g_soc.flash[vtor + 3U] << 24);
        reset_pc = (uint32_t)g_soc.flash[vtor + 4U]
                 | ((uint32_t)g_soc.flash[vtor + 5U] << 8)
                 | ((uint32_t)g_soc.flash[vtor + 6U] << 16)
                 | ((uint32_t)g_soc.flash[vtor + 7U] << 24);
    }

    g_stats[0]  = g_cpu_active_x10;
    g_stats[1]  = g_sram_used_bytes;
    g_stats[2]  = stack_cur;
    g_stats[3]  = g_stack_peak_bytes;
    g_stats[4]  = g_soc.i2s_blocks_sent;
    g_stats[5]  = g_soc.usbh_iso_packets;
    g_stats[6]  = (g_soc.usbd_audio_wr - g_soc.usbd_audio_rd) & (SP1_EMU_USB_AUDIO_RING - 1U);
    g_stats[7]  = emmc_valid_slots;
    g_stats[8]  = g_soc.emmc_blocks_read;
    g_stats[9]  = g_soc.usbh_vid;
    g_stats[10] = g_soc.usbh_pid;
    g_stats[11] = (uint32_t)(g_soc.cpu.insn_count / 1000ULL);
    g_stats[12] = g_fw_len;
    g_stats[13] = init_sp;
    g_stats[14] = reset_pc;
    g_stats[15] = g_soc.cpu.sleeping ? 1U : 0U;

    return g_soc.cpu.halt_reason;
}

EXPORT uint32_t *emu_get_stats_ptr(void) { return g_stats; }

EXPORT float *emu_get_pcm_l_ptr(void) { return g_pcm_l; }
EXPORT float *emu_get_pcm_r_ptr(void) { return g_pcm_r; }
EXPORT uint8_t *emu_get_leds_ptr(void) { return g_leds; }
EXPORT int emu_pop_midi(void) { return nrf_pop_midi_byte(&g_soc); }

/* Virtual USB Audio In / USB-MIDI Out / WebHID Live Telemetry */
EXPORT int16_t *emu_get_usb_in_ptr(void) { return g_usb_in_staging; }
EXPORT uint32_t emu_push_usb_audio_i16(uint32_t frames) {
    if (frames > 512U) frames = 512U;
    return nrf_push_usb_audio_i16(&g_soc, g_usb_in_staging, frames);
}
EXPORT int emu_pop_usbd_midi(void) { return nrf_pop_usbd_midi_byte(&g_soc); }
EXPORT uint8_t *emu_get_cdc_rx_ptr(void) { return g_cdc_rx_staging; }
EXPORT uint32_t emu_push_cdc_rx(uint32_t len) {
    if (len > sizeof(g_cdc_rx_staging)) len = (uint32_t)sizeof(g_cdc_rx_staging);
    return nrf_push_usbd_cdc_rx(&g_soc, g_cdc_rx_staging, len);
}
EXPORT uint8_t *emu_get_cdc_tx_ptr(void) { return g_cdc_tx_staging; }
EXPORT uint32_t emu_read_cdc_tx(uint32_t max_len) {
    if (max_len > sizeof(g_cdc_tx_staging)) max_len = (uint32_t)sizeof(g_cdc_tx_staging);
    uint32_t n = 0U;
    while (n < max_len) {
        int b = nrf_pop_usbd_cdc_byte(&g_soc);
        if (b < 0) break;
        g_cdc_tx_staging[n++] = (uint8_t)b;
    }
    return n;
}
EXPORT uint8_t *emu_get_hid_live_ptr(void) { return g_soc.usbd_hid_last_in; }
EXPORT uint32_t emu_get_hid_live_count(void) { return g_soc.usbd_hid_in_count; }
EXPORT uint32_t emu_get_usbd_status(void) {
    uint32_t st = 0U;
    if (g_soc.usbh_state == 7U) st |= 1U;
    if ((g_soc.usbh_has_uac_out || g_soc.usbh_has_uac1) && (g_soc.usbd_epouten & (1U << 8))) st |= 2U;
    if (g_soc.usbh_has_midi && g_soc.usbh_state == 7U) st |= 4U;
    if (g_soc.usbh_has_hid  && g_soc.usbh_state == 7U) st |= 8U;
    if (g_soc.usbh_has_uac_in && (g_soc.usbd_epinen & (1U << 8))) st |= 16U;
    if (g_soc.usbh_has_cdc  && g_soc.usbh_state == 7U) st |= 32U;
    return st;
}
EXPORT uint32_t emu_get_uac_info(void) {
    uint32_t ch = 0U;
    if (g_soc.usbh_has_uac_out || g_soc.usbh_has_uac1) {
        ch = g_soc.usbh_uac_out_ch;
    } else if (g_soc.usbh_has_uac_in) {
        ch = g_soc.usbh_uac_in_ch;
    }
    uint32_t is_uac2 = g_soc.usbh_uac_is_uac2 ? 1U : 0U;
    uint32_t isoin_active = (g_soc.usbh_isoin_packets > 0U) ? 1U : 0U;
    return (ch & 0xFFU) | (is_uac2 << 8) | (isoin_active << 16);
}
EXPORT void emu_emmc_set_mounted(uint32_t mounted) {
    g_emmc_mounted = mounted ? 1U : 0U;
    if (!g_emmc_mounted) {
        nrf_attach_emmc(&g_soc, wasm_emmc_read512, NULL, EMMC_BLANK_4GB_BLOCKS);
    }
}

/* Virtual 1-bit eMMC sliding 8 KB sector cache API */
EXPORT void emu_emmc_init_cache(uint32_t total_blocks_512) {
    for (uint32_t i = 0; i < EMMC_CACHE_SLOTS; i++) {
        g_emmc_valid[i] = 0U;
        g_emmc_tag[i] = 0U;
    }
    g_emmc_last_miss_sector = 0U;
    g_emmc_miss_count = 0U;
    g_emmc_read_head = 0U;
    if (total_blocks_512 > 0U) {
        g_emmc_mounted = 1U;
        nrf_attach_emmc(&g_soc, wasm_emmc_read512, NULL, total_blocks_512);
    } else {
        g_emmc_mounted = 0U;
        nrf_attach_emmc(&g_soc, wasm_emmc_read512, NULL, EMMC_BLANK_4GB_BLOCKS);
    }
}
EXPORT uint8_t *emu_emmc_get_sector_buf_ptr(void) { return g_emmc_stage; }
EXPORT void emu_emmc_commit_sector(uint32_t sector_8k) {
    uint32_t slot = sector_8k & (EMMC_CACHE_SLOTS - 1U);
    for (uint32_t i = 0; i < EMMC_SECTOR_SIZE; i++) g_emmc_cache[slot][i] = g_emmc_stage[i];
    g_emmc_tag[slot] = sector_8k;
    g_emmc_valid[slot] = 1U;
}
EXPORT uint32_t emu_emmc_get_last_miss_sector(void) { return g_emmc_last_miss_sector; }
EXPORT uint32_t emu_emmc_get_miss_count(void) { return g_emmc_miss_count; }
EXPORT uint32_t emu_emmc_get_read_head(void) { return g_emmc_read_head; }
EXPORT uint32_t emu_emmc_has_sector(uint32_t sec8k) {
    uint32_t slot = sec8k & (EMMC_CACHE_SLOTS - 1U);
    return (g_emmc_valid[slot] && g_emmc_tag[slot] == sec8k) ? 1U : 0U;
}
