/*
 * (   (  ( dub+special )  )   ) — All-Modes Live USB Telemetry & .noinit Crash Log HAL
 *
 * Exposes live device health, reset/fault context, SAADC raw counts, DWT I2S CPU
 * cycles, audio/eMMC status, and a 512-byte persistent log ring over USB EP0 vendor
 * requests WITHOUT modifying any USB-MIDI 1.0 or UAC1 descriptors:
 *
 *   - 0xC0 / 0xD0 (GET_STATS):   returns packed hal_diag_stats_t (100 bytes)
 *   - 0xC0 / 0xD1 (GET_LOG):     wIndex = byte offset into chronological log ring
 *   - 0x40 / 0xD2 (CLEAR_STATS): wValue=0 clears peaks/errs; wValue=1 also clears log/faults
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_DIAG_H
#define HAL_DIAG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_DIAG_MAGIC               0x54425544UL /* "DUBT" little-endian */
#define HAL_DIAG_VERSION             1U
#define HAL_DIAG_LOG_CAP             512U

#define HAL_DIAG_USB_REQ_GET_STATS   0xD0U
#define HAL_DIAG_USB_REQ_GET_LOG     0xD1U
#define HAL_DIAG_USB_REQ_CLEAR_STATS 0xD2U
#define HAL_DIAG_USB_REQ_PCM_ARM     0xD3U /* 0x40: wValue=(trig<<8)|tap, wLength=0 */
#define HAL_DIAG_USB_REQ_PCM_STAT    0xD4U /* 0xC0: returns 16 B hal_diag_pcm_status_t */
#define HAL_DIAG_USB_REQ_PCM_READ    0xD5U /* 0xC0: wValue=0 PCM / 1 blk meta, wIndex=128B chunk */
#define HAL_DIAG_USB_REQ_GET_LIVE    0xD6U /* 0xC0: returns 32 B sp1_live_state_t */
#define HAL_DIAG_USB_REQ_GET_FXP     0xD7U /* 0xC0: returns 32 B sp1_fx_params_t */
#define HAL_DIAG_USB_REQ_CTRL_CMD    0xD8U /* 0x40: wValue=(cmd_id<<8)|arg0, wIndex=val_u16 */
#define HAL_DIAG_USB_REQ_GET_BUILD_INFO 0xD9U /* 0xC0: returns 32 B sp1_build_info_t */

/* Compile-time gate for developer-only 16.9 KB .wav PCM + block CPU sampler
 * (0xD3..0xD5). Enabled automatically in host tests; opt-in via PCM_CAPTURE=1 on ARM. */
#ifndef CONFIG_DUBSPECIAL_PCM_CAPTURE
#ifdef DUBSPECIAL_HOST_TEST
#define CONFIG_DUBSPECIAL_PCM_CAPTURE 1
#else
#define CONFIG_DUBSPECIAL_PCM_CAPTURE 0
#endif
#endif

/* On-device PCM waveform + per-block CPU sampler (16.9 KB SRAM when enabled) */
#define HAL_DIAG_PCM_SAMPLES         8192U /* 170.7 ms @ 48 kHz mono int16_t */
#define HAL_DIAG_PCM_BLOCKS          64U   /* 64 x 128-frame blocks */

#define HAL_DIAG_PCM_TAP_I2S         0U    /* Post-DSP final mix before I2S pack */
#define HAL_DIAG_PCM_TAP_USB_IN      1U    /* Mode 1 raw UAC1 USB Audio In */
#define HAL_DIAG_PCM_TAP_ECHO_OUT    2U    /* Mode 1 Varispeed Echo output */
#define HAL_DIAG_PCM_TAP_SYNTH       3U    /* Mode 1 Siren + Synare dry sum */

#define HAL_DIAG_PCM_TRIG_IMM        0U    /* Trigger immediately on next I2S block */
#define HAL_DIAG_PCM_TRIG_BTN        1U    /* Trigger on T1..T4/PLAY/FWD/RWD press */
#define HAL_DIAG_PCM_TRIG_UNDERRUN   2U    /* Trigger on next I2S underrun */

#define HAL_DIAG_PCM_STATE_IDLE      0U
#define HAL_DIAG_PCM_STATE_ARMED     1U
#define HAL_DIAG_PCM_STATE_RECORDING 2U
#define HAL_DIAG_PCM_STATE_DONE      3U

typedef struct __attribute__((packed)) {
    uint32_t cyc;
    uint16_t uac_fill;
    uint8_t  underrun_delta;
    uint8_t  btn_lo;
} hal_diag_pcm_blk_t;

_Static_assert(sizeof(hal_diag_pcm_blk_t) == 8U, "hal_diag_pcm_blk_t must be 8 bytes");

typedef struct __attribute__((packed)) {
    uint8_t  state;
    uint8_t  tap_id;
    uint8_t  trig_mode;
    uint8_t  reserved;
    uint16_t samples_written;
    uint16_t blocks_written;
    uint16_t underruns_in_cap;
    uint16_t max_abs_pcm;
    uint32_t peak_cyc_in_cap;
} hal_diag_pcm_status_t;

_Static_assert(sizeof(hal_diag_pcm_status_t) == 16U, "hal_diag_pcm_status_t must be 16 bytes");

/* audio_flags bits */
#define HAL_DIAG_AUDIO_RUNNING       (1U << 0)
#define HAL_DIAG_AUDIO_CS42_OK       (1U << 1)
#define HAL_DIAG_AUDIO_TAS_OK        (1U << 2)
#define HAL_DIAG_AUDIO_HP_GUARD      (1U << 3)
#define HAL_DIAG_AUDIO_BT_MUTE       (1U << 4)
#define HAL_DIAG_AUDIO_HP_PLUG       (1U << 5)

/* emmc_flags bits */
#define HAL_DIAG_EMMC_READY          (1U << 0)
#define HAL_DIAG_EMMC_HIGH_CAP       (1U << 1)
#define HAL_DIAG_EMMC_ALBUM_VALID    (1U << 2)
#define HAL_DIAG_EMMC_PLAYING        (1U << 3)

typedef struct __attribute__((packed)) {
    uint32_t magic;             /* HAL_DIAG_MAGIC */
    uint16_t version;           /* HAL_DIAG_VERSION */
    uint16_t size;              /* sizeof(hal_diag_stats_t) = 100 */
    uint32_t uptime_ms;         /* bsp_millis() */
    uint32_t boot_count;        /* persistent across warm resets */
    uint32_t resetreas;         /* raw NRF_POWER->RESETREAS captured at boot */
    uint32_t fault_count;       /* persistent fault/unhandled-IRQ count */
    uint32_t fault_ipsr;        /* last exception/IRQ IPSR */
    uint32_t fault_pc;          /* last stacked PC */
    uint32_t fault_lr;          /* last stacked LR */
    uint32_t fault_cfsr;        /* last SCB->CFSR */
    uint32_t fault_hfsr;        /* last SCB->HFSR */
    uint8_t  boot_mode;         /* sp1_boot_choice_t */
    uint8_t  audio_flags;       /* HAL_DIAG_AUDIO_* */
    uint8_t  emmc_flags;        /* HAL_DIAG_EMMC_* */
    uint8_t  emmc_song_count;   /* album song count */
    uint16_t boot_l1_raw;       /* averaged boot-time ladder 1 raw */
    uint16_t boot_l2_raw;       /* averaged boot-time ladder 2 raw */
    uint16_t live_l1_raw;       /* latest scan ladder 1 raw */
    uint16_t live_l2_raw;       /* latest scan ladder 2 raw */
    uint16_t fader_raw[4];      /* latest scan fader_raw[0..3] */
    uint32_t live_buttons_mask; /* latest decoded buttons_mask */
    uint16_t vbat_mv;           /* latest VBAT in mV */
    uint16_t log_used;          /* valid bytes currently in log ring (<= 512) */
    uint32_t i2s_irq_count;     /* total I2S DMA callbacks */
    uint32_t i2s_cyc_last;      /* DWT cycles of last I2S callback */
    uint32_t i2s_cyc_peak;      /* peak DWT cycles of I2S callback */
    uint32_t i2s_cyc_avg;       /* EMA DWT cycles of I2S callback */
    uint16_t emmc_read_ok;      /* saturating successful 512B block reads */
    uint16_t emmc_read_err;     /* saturating failed 512B block reads */
    uint16_t emmc_crc_retry;    /* saturating retries/CRC mismatches */
    uint16_t i2c_err_count;     /* saturating TWIM0 error count */
    uint16_t uac1_ring_fill;    /* UAC1 ring fill in frames */
    uint16_t i2s_underruns;     /* saturating main-loop audio refill misses */
} hal_diag_stats_t;

_Static_assert(sizeof(hal_diag_stats_t) == 100U, "hal_diag_stats_t must be 100 bytes");

void hal_diag_early_boot(uint32_t resetreas);
uint32_t hal_diag_get_resetreas(void);
void hal_diag_set_boot_info(uint8_t mode, uint16_t l1_raw, uint16_t l2_raw);
void hal_diag_update_saadc(uint16_t l1_raw,
                           uint16_t l2_raw,
                           const uint16_t fader_raw[4],
                           uint32_t buttons_mask,
                           uint16_t vbat_mv);
void hal_diag_record_i2s_cycles(uint32_t cycles);
void hal_diag_set_audio_status(uint8_t flags, uint16_t i2c_errs);
void hal_diag_inc_emmc_stat(bool read_ok, bool read_err, bool crc_retry);
void hal_diag_set_emmc_status(uint8_t flags, uint8_t song_count);
void hal_diag_set_uac1_fill(uint16_t fill_frames);
void hal_diag_inc_i2s_underrun(void);

bool hal_diag_pcm_is_recording(uint8_t tap_id);
void hal_diag_pcm_begin_block(void);
void hal_diag_pcm_tap_stereo(uint8_t tap_id, const float *l, const float *r, size_t n);
void hal_diag_pcm_end_block(uint32_t cyc);

void hal_diag_log(const char *line);
void hal_diag_log_kv(const char *tag, uint32_t val);

void hal_diag_snapshot(hal_diag_stats_t *out);
size_t hal_diag_read_log(uint16_t offset, uint8_t *dst, size_t max_len);
void hal_diag_clear(bool clear_log);
void hal_diag_fill_feature_page(uint8_t page, uint16_t offset, uint8_t out32[32]);

/* Handles USB EP0 Vendor requests (bmReqType & 0x60 == 0x40).
 * Returns true if request was recognized and handled (caller sends IN data or EP0STATUS).
 * Returns false if unrecognized (caller stalls EP0). */
bool hal_diag_handle_usb_vendor(uint8_t bmReqType,
                                uint8_t bRequest,
                                uint16_t wValue,
                                uint16_t wIndex,
                                uint16_t wLength,
                                uint8_t *out_buf,
                                size_t max_out,
                                size_t *out_len,
                                bool *is_in_out);

/* Exception / unhandled IRQ hooks invoked from startup_nrf52840.c */
#ifndef DUBSPECIAL_HOST_TEST
void hal_diag_fault_handler(const uint32_t *stacked_frame, uint32_t ipsr) __attribute__((noreturn));
#else
void hal_diag_fault_handler(const uint32_t *stacked_frame, uint32_t ipsr);
void hal_diag_host_cold_reset(void);
#endif
void hal_diag_record_unhandled_irq(uint32_t ipsr);

#ifdef __cplusplus
}
#endif

#endif /* HAL_DIAG_H */
