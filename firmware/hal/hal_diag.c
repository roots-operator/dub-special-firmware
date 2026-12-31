/*
 * (   (  ( dub+special )  )   ) — All-Modes Live USB Telemetry & .noinit Crash Log HAL
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_diag.h"
#include "sp1_build_info.h"
#include "sp1_live_state.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

static inline uint8_t build_flags_const(void) {
    uint8_t f = 0U;
#if SP1_GIT_DIRTY
    f |= SP1_BUILD_FLAG_DIRTY;
#endif
#ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
    f |= SP1_BUILD_FLAG_SPRING;
#endif
#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
    f |= SP1_BUILD_FLAG_BLEMIDI;
#endif
#ifdef DUBSPECIAL_SMOKE
    f |= SP1_BUILD_FLAG_SMOKE;
#endif
    return f;
}

/* Stored in Flash .rodata (0 B SRAM) */
static const sp1_build_info_t s_build_info = {
    .magic       = SP1_BUILD_INFO_MAGIC,
    .ver_major   = (uint8_t)(SP1_FW_VER_MAJOR),
    .ver_minor   = (uint8_t)(SP1_FW_VER_MINOR),
    .ver_patch   = (uint8_t)(SP1_FW_VER_PATCH),
    .build_flags =
        (uint8_t)(
#if SP1_GIT_DIRTY
            SP1_BUILD_FLAG_DIRTY |
#endif
#ifdef CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB
            SP1_BUILD_FLAG_SPRING |
#endif
#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI
            SP1_BUILD_FLAG_BLEMIDI |
#endif
#ifdef DUBSPECIAL_SMOKE
            SP1_BUILD_FLAG_SMOKE |
#endif
            0U
        ),
    .git_sha     = {
        SP1_GIT_SHA_STR[0],
        (sizeof(SP1_GIT_SHA_STR) > 2U) ? SP1_GIT_SHA_STR[1] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 3U) ? SP1_GIT_SHA_STR[2] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 4U) ? SP1_GIT_SHA_STR[3] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 5U) ? SP1_GIT_SHA_STR[4] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 6U) ? SP1_GIT_SHA_STR[5] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 7U) ? SP1_GIT_SHA_STR[6] : '0',
        (sizeof(SP1_GIT_SHA_STR) > 8U) ? SP1_GIT_SHA_STR[7] : '0',
    },
    .build_epoch = (uint32_t)(SP1_BUILD_EPOCH),
    .reserved    = { 0UL, 0UL, 0UL },
};

const sp1_build_info_t *sp1_build_info_get(void) {
    return &s_build_info;
}

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t boot_count;
    uint32_t fault_count;
    uint32_t fault_ipsr;
    uint32_t fault_pc;
    uint32_t fault_lr;
    uint32_t fault_cfsr;
    uint32_t fault_hfsr;
    uint16_t log_head;
    uint16_t log_used;
    char     log_buf[HAL_DIAG_LOG_CAP];
} hal_diag_persist_t;

typedef struct {
    uint32_t resetreas;
    uint8_t  boot_mode;
    uint8_t  audio_flags;
    uint8_t  emmc_flags;
    uint8_t  emmc_song_count;
    uint16_t boot_l1_raw;
    uint16_t boot_l2_raw;
    uint16_t live_l1_raw;
    uint16_t live_l2_raw;
    uint16_t fader_raw[4];
    uint32_t live_buttons_mask;
    uint16_t vbat_mv;
    uint32_t i2s_irq_count;
    uint32_t i2s_cyc_last;
    uint32_t i2s_cyc_peak;
    uint32_t i2s_cyc_avg;
    uint16_t emmc_read_ok;
    uint16_t emmc_read_err;
    uint16_t emmc_crc_retry;
    uint16_t i2c_err_count;
    uint16_t uac1_ring_fill;
    uint16_t i2s_underruns;
} hal_diag_live_t;

#ifndef DUBSPECIAL_HOST_TEST
__attribute__((section(".noinit")))
static hal_diag_persist_t s_persist;
#else
static hal_diag_persist_t s_persist;
#endif

static hal_diag_live_t s_live;

#if CONFIG_DUBSPECIAL_PCM_CAPTURE
/* On-device PCM waveform + per-block CPU sampler */
static int16_t               s_pcm_buf[HAL_DIAG_PCM_SAMPLES];
static hal_diag_pcm_blk_t    s_pcm_blks[HAL_DIAG_PCM_BLOCKS];
static volatile uint8_t      s_pcm_state = HAL_DIAG_PCM_STATE_IDLE;
static uint8_t               s_pcm_tap = HAL_DIAG_PCM_TAP_I2S;
static uint8_t               s_pcm_trig = HAL_DIAG_PCM_TRIG_IMM;
static uint16_t              s_pcm_samples = 0U;
static uint16_t              s_pcm_blocks = 0U;
static uint16_t              s_pcm_arm_und = 0U;
static uint16_t              s_pcm_blk_und_start = 0U;
static uint16_t              s_pcm_und_total = 0U;
static uint16_t              s_pcm_max_abs = 0U;
static uint32_t              s_pcm_peak_cyc = 0U;
#endif

static inline uint16_t sat_inc_u16(uint16_t v) {
    return (v < 0xFFFFU) ? (uint16_t)(v + 1U) : v;
}

static void log_append_char(char c) {
    if (s_persist.log_head >= HAL_DIAG_LOG_CAP) {
        s_persist.log_head = 0U;
    }
    s_persist.log_buf[s_persist.log_head] = c;
    s_persist.log_head = (uint16_t)((s_persist.log_head + 1U) % HAL_DIAG_LOG_CAP);
    if (s_persist.log_used < HAL_DIAG_LOG_CAP) {
        s_persist.log_used++;
    }
}

static void log_append_str(const char *s) {
    if (!s) {
        return;
    }
    while (*s != '\0') {
        log_append_char(*s++);
    }
}

static void log_append_u32(uint32_t val) {
    char tmp[10];
    size_t n = 0U;
    if (val == 0U) {
        log_append_char('0');
        return;
    }
    while (val > 0U && n < sizeof(tmp)) {
        tmp[n++] = (char)('0' + (val % 10U));
        val /= 10U;
    }
    while (n > 0U) {
        log_append_char(tmp[--n]);
    }
}

static void log_append_hex32(uint32_t val) {
    static const char hex[] = "0123456789ABCDEF";
    log_append_str("0x");
    bool started = false;
    for (int i = 7; i >= 0; i--) {
        uint8_t nib = (uint8_t)((val >> (i * 4)) & 0xFU);
        if (nib != 0U || started || i == 0) {
            started = true;
            log_append_char(hex[nib]);
        }
    }
}

static void ensure_persist_valid(void) {
    if (s_persist.magic != HAL_DIAG_MAGIC ||
        s_persist.version != HAL_DIAG_VERSION ||
        s_persist.log_head >= HAL_DIAG_LOG_CAP ||
        s_persist.log_used > HAL_DIAG_LOG_CAP) {
        memset(&s_persist, 0, sizeof(s_persist));
        s_persist.magic = HAL_DIAG_MAGIC;
        s_persist.version = HAL_DIAG_VERSION;
    }
}

void hal_diag_early_boot(uint32_t resetreas) {
    ensure_persist_valid();
    memset(&s_live, 0, sizeof(s_live));
    s_persist.boot_count++;
    s_live.resetreas = resetreas;

    log_append_str("BOOT #");
    log_append_u32(s_persist.boot_count);
    log_append_str(" rr=");
    log_append_hex32(resetreas);
    log_append_char('\n');

    log_append_str("FW ");
    log_append_u32(s_build_info.ver_major);
    log_append_char('.');
    log_append_u32(s_build_info.ver_minor);
    log_append_char('.');
    log_append_u32(s_build_info.ver_patch);
    log_append_char(' ');
    for (size_t i = 0U; i < 8U && s_build_info.git_sha[i] != '\0'; i++) {
        log_append_char(s_build_info.git_sha[i]);
    }
    if ((build_flags_const() & SP1_BUILD_FLAG_DIRTY) != 0U) {
        log_append_char('*');
    }
    log_append_char('\n');
}

uint32_t hal_diag_get_resetreas(void) {
    return s_live.resetreas;
}

void hal_diag_set_boot_info(uint8_t mode, uint16_t l1_raw, uint16_t l2_raw) {
    s_live.boot_mode = mode;
    s_live.boot_l1_raw = l1_raw;
    s_live.boot_l2_raw = l2_raw;

    log_append_str("MODE ");
    log_append_u32(mode);
    log_append_str(" l1=");
    log_append_u32(l1_raw);
    log_append_str(" l2=");
    log_append_u32(l2_raw);
    log_append_char('\n');
}

void hal_diag_update_saadc(uint16_t l1_raw,
                           uint16_t l2_raw,
                           const uint16_t fader_raw[4],
                           uint32_t buttons_mask,
                           uint16_t vbat_mv) {
    s_live.live_l1_raw = l1_raw;
    s_live.live_l2_raw = l2_raw;
    if (fader_raw) {
        s_live.fader_raw[0] = fader_raw[0];
        s_live.fader_raw[1] = fader_raw[1];
        s_live.fader_raw[2] = fader_raw[2];
        s_live.fader_raw[3] = fader_raw[3];
    }
    s_live.live_buttons_mask = buttons_mask;
    s_live.vbat_mv = vbat_mv;
}

void hal_diag_record_i2s_cycles(uint32_t cycles) {
    s_live.i2s_irq_count++;
    s_live.i2s_cyc_last = cycles;
    if (cycles > s_live.i2s_cyc_peak) {
        s_live.i2s_cyc_peak = cycles;
    }
    if (s_live.i2s_cyc_avg == 0U) {
        s_live.i2s_cyc_avg = cycles;
    } else {
        s_live.i2s_cyc_avg = (uint32_t)(((uint64_t)s_live.i2s_cyc_avg * 15ULL + (uint64_t)cycles) >> 4);
    }
}

void hal_diag_set_audio_status(uint8_t flags, uint16_t i2c_errs) {
    s_live.audio_flags = flags;
    s_live.i2c_err_count = i2c_errs;
}

void hal_diag_inc_emmc_stat(bool read_ok, bool read_err, bool crc_retry) {
    if (read_ok) {
        s_live.emmc_read_ok = sat_inc_u16(s_live.emmc_read_ok);
    }
    if (read_err) {
        s_live.emmc_read_err = sat_inc_u16(s_live.emmc_read_err);
    }
    if (crc_retry) {
        s_live.emmc_crc_retry = sat_inc_u16(s_live.emmc_crc_retry);
    }
}

void hal_diag_set_emmc_status(uint8_t flags, uint8_t song_count) {
    s_live.emmc_flags = flags;
    s_live.emmc_song_count = song_count;
}

void hal_diag_set_uac1_fill(uint16_t fill_frames) {
    s_live.uac1_ring_fill = fill_frames;
}

void hal_diag_inc_i2s_underrun(void) {
    s_live.i2s_underruns = sat_inc_u16(s_live.i2s_underruns);
}

#if CONFIG_DUBSPECIAL_PCM_CAPTURE
bool hal_diag_pcm_is_recording(uint8_t tap_id) {
    return (s_pcm_state == HAL_DIAG_PCM_STATE_RECORDING) && (s_pcm_tap == tap_id);
}

void hal_diag_pcm_begin_block(void) {
    uint8_t st = s_pcm_state;
    if (st == HAL_DIAG_PCM_STATE_ARMED) {
        bool fire = false;
        if (s_pcm_trig == HAL_DIAG_PCM_TRIG_IMM) {
            fire = true;
        } else if (s_pcm_trig == HAL_DIAG_PCM_TRIG_BTN) {
            fire = (s_live.live_buttons_mask & 0x7FU) != 0U;
        } else if (s_pcm_trig == HAL_DIAG_PCM_TRIG_UNDERRUN) {
            fire = (s_live.i2s_underruns != s_pcm_arm_und);
        }
        if (fire) {
            s_pcm_state = HAL_DIAG_PCM_STATE_RECORDING;
            st = HAL_DIAG_PCM_STATE_RECORDING;
        }
    }
    if (st == HAL_DIAG_PCM_STATE_RECORDING) {
        s_pcm_blk_und_start = s_live.i2s_underruns;
    }
}

void hal_diag_pcm_tap_stereo(uint8_t tap_id, const float *l, const float *r, size_t n) {
    if (s_pcm_state != HAL_DIAG_PCM_STATE_RECORDING || s_pcm_tap != tap_id) {
        return;
    }
    uint16_t pos = s_pcm_samples;
    uint16_t max_abs = s_pcm_max_abs;
    for (size_t i = 0U; i < n && pos < HAL_DIAG_PCM_SAMPLES; i++) {
        float x = 0.0f;
        if (l && r) {
            x = 0.5f * (l[i] + r[i]);
        } else if (l) {
            x = l[i];
        } else if (r) {
            x = r[i];
        }
        if (x > 1.0f) x = 1.0f;
        else if (x < -1.0f) x = -1.0f;
        int32_t s = (int32_t)(x * 32767.0f);
        if (s > 32767) s = 32767;
        else if (s < -32767) s = -32767;
        uint16_t a = (uint16_t)((s < 0) ? -s : s);
        if (a > max_abs) max_abs = a;
        s_pcm_buf[pos++] = (int16_t)s;
    }
    s_pcm_samples = pos;
    s_pcm_max_abs = max_abs;
}

void hal_diag_pcm_end_block(uint32_t cyc) {
    if (s_pcm_state != HAL_DIAG_PCM_STATE_RECORDING) {
        return;
    }
    uint16_t bi = s_pcm_blocks;
    if (bi < HAL_DIAG_PCM_BLOCKS) {
        uint16_t d_und = (uint16_t)(s_live.i2s_underruns - s_pcm_blk_und_start);
        uint8_t d_und8 = (d_und > 255U) ? 255U : (uint8_t)d_und;
        s_pcm_blks[bi].cyc = cyc;
        s_pcm_blks[bi].uac_fill = s_live.uac1_ring_fill;
        s_pcm_blks[bi].underrun_delta = d_und8;
        s_pcm_blks[bi].btn_lo = (uint8_t)(s_live.live_buttons_mask & 0xFFU);
        s_pcm_und_total = (uint16_t)(s_pcm_und_total + d_und);
        if (cyc > s_pcm_peak_cyc) s_pcm_peak_cyc = cyc;
        bi++;
        s_pcm_blocks = bi;
    }
    if (s_pcm_samples >= HAL_DIAG_PCM_SAMPLES || bi >= HAL_DIAG_PCM_BLOCKS) {
        s_pcm_state = HAL_DIAG_PCM_STATE_DONE;
    }
}
#else
bool hal_diag_pcm_is_recording(uint8_t tap_id) {
    (void)tap_id;
    return false;
}

void hal_diag_pcm_begin_block(void) {}

void hal_diag_pcm_tap_stereo(uint8_t tap_id, const float *l, const float *r, size_t n) {
    (void)tap_id;
    (void)l;
    (void)r;
    (void)n;
}

void hal_diag_pcm_end_block(uint32_t cyc) {
    (void)cyc;
}
#endif

void hal_diag_log(const char *line) {
    if (!line) {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    log_append_str(line);
    size_t len = strlen(line);
    if (len == 0U || line[len - 1U] != '\n') {
        log_append_char('\n');
    }
    __set_PRIMASK(primask);
}

void hal_diag_log_kv(const char *tag, uint32_t val) {
    if (!tag) {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    log_append_str(tag);
    log_append_char('=');
    log_append_u32(val);
    log_append_char('\n');
    __set_PRIMASK(primask);
}

void hal_diag_snapshot(hal_diag_stats_t *out) {
    if (!out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->magic             = HAL_DIAG_MAGIC;
    out->version           = HAL_DIAG_VERSION;
    out->size              = (uint16_t)sizeof(*out);
    out->uptime_ms         = bsp_millis();
    out->boot_count        = s_persist.boot_count;
    out->resetreas         = s_live.resetreas;
    out->fault_count       = s_persist.fault_count;
    out->fault_ipsr        = s_persist.fault_ipsr;
    out->fault_pc          = s_persist.fault_pc;
    out->fault_lr          = s_persist.fault_lr;
    out->fault_cfsr        = s_persist.fault_cfsr;
    out->fault_hfsr        = s_persist.fault_hfsr;
    out->boot_mode         = s_live.boot_mode;
    out->audio_flags       = s_live.audio_flags;
    out->emmc_flags        = s_live.emmc_flags;
    out->emmc_song_count   = s_live.emmc_song_count;
    out->boot_l1_raw       = s_live.boot_l1_raw;
    out->boot_l2_raw       = s_live.boot_l2_raw;
    out->live_l1_raw       = s_live.live_l1_raw;
    out->live_l2_raw       = s_live.live_l2_raw;
    out->fader_raw[0]      = s_live.fader_raw[0];
    out->fader_raw[1]      = s_live.fader_raw[1];
    out->fader_raw[2]      = s_live.fader_raw[2];
    out->fader_raw[3]      = s_live.fader_raw[3];
    out->live_buttons_mask = s_live.live_buttons_mask;
    out->vbat_mv           = s_live.vbat_mv;
    out->log_used          = s_persist.log_used;
    out->i2s_irq_count     = s_live.i2s_irq_count;
    out->i2s_cyc_last      = s_live.i2s_cyc_last;
    out->i2s_cyc_peak      = s_live.i2s_cyc_peak;
    out->i2s_cyc_avg       = s_live.i2s_cyc_avg;
    out->emmc_read_ok      = s_live.emmc_read_ok;
    out->emmc_read_err     = s_live.emmc_read_err;
    out->emmc_crc_retry    = s_live.emmc_crc_retry;
    out->i2c_err_count     = s_live.i2c_err_count;
    out->uac1_ring_fill    = s_live.uac1_ring_fill;
    out->i2s_underruns     = s_live.i2s_underruns;
}

size_t hal_diag_read_log(uint16_t offset, uint8_t *dst, size_t max_len) {
    if (!dst || max_len == 0U || offset >= s_persist.log_used) {
        return 0U;
    }
    uint16_t avail = (uint16_t)(s_persist.log_used - offset);
    size_t count = (max_len < avail) ? max_len : (size_t)avail;
    uint16_t start = (uint16_t)((s_persist.log_head + HAL_DIAG_LOG_CAP - s_persist.log_used + offset) % HAL_DIAG_LOG_CAP);
    for (size_t i = 0U; i < count; i++) {
        dst[i] = (uint8_t)s_persist.log_buf[(start + i) % HAL_DIAG_LOG_CAP];
    }
    return count;
}

void hal_diag_clear(bool clear_log) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_live.i2s_cyc_peak = 0U;
    s_live.i2s_underruns = 0U;
    s_live.emmc_read_ok = 0U;
    s_live.emmc_read_err = 0U;
    s_live.emmc_crc_retry = 0U;
    s_live.i2c_err_count = 0U;
    if (clear_log) {
        s_persist.log_head = 0U;
        s_persist.log_used = 0U;
        s_persist.fault_count = 0U;
        s_persist.fault_ipsr = 0U;
        s_persist.fault_pc = 0U;
        s_persist.fault_lr = 0U;
        s_persist.fault_cfsr = 0U;
        s_persist.fault_hfsr = 0U;
    }
    __set_PRIMASK(primask);
}

void hal_diag_fill_feature_page(uint8_t page, uint16_t offset, uint8_t out32[32]) {
    if (!out32) {
        return;
    }
    memset(out32, 0, SP1_LIVE_PACKET_BYTES);
    if (page == SP1_FEATURE_PAGE_BUILD) {
        sp1_diag_build_pkt_t p;
        memset(&p, 0, sizeof(p));
        p.magic_ver      = SP1_DIAG_BUILD_MAGIC_VER;
        p.fw_major       = s_build_info.ver_major;
        p.fw_minor       = s_build_info.ver_minor;
        p.fw_patch       = s_build_info.ver_patch;
        p.build_flags    = s_build_info.build_flags;
        memcpy(p.git_sha, s_build_info.git_sha, 8U);
        p.build_epoch    = s_build_info.build_epoch;
        p.uptime_s       = bsp_millis() / 1000U;
        p.boot_count     = (s_persist.boot_count > 0xFFFFU) ? 0xFFFFU : (uint16_t)s_persist.boot_count;
        p.fault_count    = (s_persist.fault_count > 0xFFFFU) ? 0xFFFFU : (uint16_t)s_persist.fault_count;
        p.i2s_underruns  = s_live.i2s_underruns;
        p.i2c_err_count  = (s_live.i2c_err_count > 0xFFU) ? 0xFFU : (uint8_t)s_live.i2c_err_count;
        p.emmc_err_count = (s_live.emmc_read_err > 0xFFU) ? 0xFFU : (uint8_t)s_live.emmc_read_err;
        p.log_used       = s_persist.log_used;
        memcpy(out32, &p, sizeof(p));
    } else if (page == SP1_FEATURE_PAGE_FAULT) {
        sp1_diag_fault_pkt_t p;
        memset(&p, 0, sizeof(p));
        p.magic_ver   = SP1_DIAG_FAULT_MAGIC_VER;
        p.boot_mode   = s_live.boot_mode;
        p.fault_count = (s_persist.fault_count > 0xFFFFU) ? 0xFFFFU : (uint16_t)s_persist.fault_count;
        p.resetreas   = s_live.resetreas;
        p.fault_ipsr  = s_persist.fault_ipsr;
        p.fault_pc    = s_persist.fault_pc;
        p.fault_lr    = s_persist.fault_lr;
        p.fault_cfsr  = s_persist.fault_cfsr;
        p.fault_hfsr  = s_persist.fault_hfsr;
        p.boot_l1_raw = s_live.boot_l1_raw;
        p.boot_l2_raw = s_live.boot_l2_raw;
        memcpy(out32, &p, sizeof(p));
    } else if (page == SP1_FEATURE_PAGE_LOG) {
        sp1_diag_log_pkt_t p;
        memset(&p, 0, sizeof(p));
        p.magic_ver  = SP1_DIAG_LOG_MAGIC_VER;
        p.offset     = offset;
        p.total_used = s_persist.log_used;
        p.chunk_len  = (uint8_t)hal_diag_read_log(offset, p.data, SP1_DIAG_LOG_CHUNK_MAX);
        memcpy(out32, &p, sizeof(p));
    }
}

bool hal_diag_handle_usb_vendor(uint8_t bmReqType,
                                uint8_t bRequest,
                                uint16_t wValue,
                                uint16_t wIndex,
                                uint16_t wLength,
                                uint8_t *out_buf,
                                size_t max_out,
                                size_t *out_len,
                                bool *is_in_out) {
    if (!out_len || !is_in_out) {
        return false;
    }
    *out_len = 0U;
    *is_in_out = false;

    /* GET_STATS: device-to-host vendor request (0xC0 / 0xD0) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_GET_STATS) {
        if (!out_buf || max_out < sizeof(hal_diag_stats_t)) {
            return false;
        }
        hal_diag_stats_t stats;
        hal_diag_snapshot(&stats);
        size_t n = sizeof(stats);
        if (wLength < n) {
            n = wLength;
        }
        memcpy(out_buf, &stats, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }

    /* GET_LOG: device-to-host vendor request (0xC0 / 0xD1) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_GET_LOG) {
        if (!out_buf) {
            return false;
        }
        size_t req_len = (wLength < max_out) ? (size_t)wLength : max_out;
        *out_len = hal_diag_read_log(wIndex, out_buf, req_len);
        *is_in_out = true;
        return true;
    }

    /* CLEAR_STATS: host-to-device vendor request (0x40 / 0xD2, wLength == 0) */
    if (bmReqType == 0x40U && bRequest == HAL_DIAG_USB_REQ_CLEAR_STATS && wLength == 0U) {
        hal_diag_clear(wValue == 1U);
        *out_len = 0U;
        *is_in_out = false;
        return true;
    }

#if CONFIG_DUBSPECIAL_PCM_CAPTURE
    /* PCM_ARM: host-to-device (0x40 / 0xD3, wValue=(trig<<8)|tap, wLength==0) */
    if (bmReqType == 0x40U && bRequest == HAL_DIAG_USB_REQ_PCM_ARM && wLength == 0U) {
        uint8_t tap = (uint8_t)(wValue & 0xFFU);
        uint8_t trig = (uint8_t)((wValue >> 8) & 0xFFU);
        if (tap > HAL_DIAG_PCM_TAP_SYNTH || trig > HAL_DIAG_PCM_TRIG_UNDERRUN) {
            return false;
        }
        s_pcm_state = HAL_DIAG_PCM_STATE_IDLE;
        s_pcm_samples = 0U;
        s_pcm_blocks = 0U;
        s_pcm_und_total = 0U;
        s_pcm_peak_cyc = 0U;
        s_pcm_max_abs = 0U;
        s_pcm_arm_und = s_live.i2s_underruns;
        s_pcm_blk_und_start = s_live.i2s_underruns;
        s_pcm_tap = tap;
        s_pcm_trig = trig;
        s_pcm_state = HAL_DIAG_PCM_STATE_ARMED;
        *out_len = 0U;
        *is_in_out = false;
        return true;
    }

    /* PCM_STAT: device-to-host (0xC0 / 0xD4, returns 16 B hal_diag_pcm_status_t) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_PCM_STAT) {
        if (!out_buf || max_out < sizeof(hal_diag_pcm_status_t)) {
            return false;
        }
        hal_diag_pcm_status_t ps;
        ps.state = s_pcm_state;
        ps.tap_id = s_pcm_tap;
        ps.trig_mode = s_pcm_trig;
        ps.reserved = 0U;
        ps.samples_written = s_pcm_samples;
        ps.blocks_written = s_pcm_blocks;
        ps.underruns_in_cap = s_pcm_und_total;
        ps.max_abs_pcm = s_pcm_max_abs;
        ps.peak_cyc_in_cap = s_pcm_peak_cyc;
        size_t n = sizeof(ps);
        if (wLength < n) n = wLength;
        memcpy(out_buf, &ps, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }

    /* PCM_READ: device-to-host (0xC0 / 0xD5, wValue=0 PCM / 1 blk meta, wIndex=128B chunk) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_PCM_READ) {
        if (!out_buf || max_out == 0U) {
            return false;
        }
        const uint8_t *src = NULL;
        size_t total = 0U;
        if (wValue == 0U) {
            src = (const uint8_t *)s_pcm_buf;
            total = (size_t)s_pcm_samples * sizeof(int16_t);
        } else if (wValue == 1U) {
            src = (const uint8_t *)s_pcm_blks;
            total = (size_t)s_pcm_blocks * sizeof(hal_diag_pcm_blk_t);
        } else {
            return false;
        }
        size_t byte_off = (size_t)wIndex * 128U;
        if (byte_off >= total) {
            *out_len = 0U;
            *is_in_out = true;
            return true;
        }
        size_t n = total - byte_off;
        if (n > 128U) n = 128U;
        if (n > wLength) n = wLength;
        if (n > max_out) n = max_out;
        memcpy(out_buf, src + byte_off, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }
#endif

    /* GET_LIVE: device-to-host (0xC0 / 0xD6, returns 32 B sp1_live_state_t) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_GET_LIVE) {
        if (!out_buf || max_out < SP1_LIVE_PACKET_BYTES) {
            return false;
        }
        uint8_t pkt[SP1_LIVE_PACKET_BYTES];
        sp1_live_state_get_live(pkt);
        size_t n = SP1_LIVE_PACKET_BYTES;
        if (wLength < n) n = wLength;
        memcpy(out_buf, pkt, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }

    /* GET_FXP: device-to-host (0xC0 / 0xD7, returns 32 B sp1_fx_params_t) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_GET_FXP) {
        if (!out_buf || max_out < SP1_LIVE_PACKET_BYTES) {
            return false;
        }
        uint8_t pkt[SP1_LIVE_PACKET_BYTES];
        sp1_live_state_get_fx(pkt);
        size_t n = SP1_LIVE_PACKET_BYTES;
        if (wLength < n) n = wLength;
        memcpy(out_buf, pkt, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }

    /* CTRL_CMD: host-to-device (0x40 / 0xD8, wValue=(cmd_id<<8)|arg0, wIndex=val_u16) */
    if (bmReqType == 0x40U && bRequest == HAL_DIAG_USB_REQ_CTRL_CMD && wLength == 0U) {
        sp1_ctrl_cmd_t cmd;
        memset(&cmd, 0, sizeof(cmd));
        cmd.magic_ver = SP1_CTRL_MAGIC_VER;
        cmd.cmd_id = (uint8_t)((wValue >> 8) & 0xFFU);
        cmd.arg0 = (uint8_t)(wValue & 0xFFU);
        cmd.val_u16 = wIndex;
        (void)sp1_ctrl_queue_push((const uint8_t *)&cmd);
        *out_len = 0U;
        *is_in_out = false;
        return true;
    }

    /* GET_BUILD_INFO: device-to-host (0xC0 / 0xD9, returns 32 B sp1_build_info_t) */
    if (bmReqType == 0xC0U && bRequest == HAL_DIAG_USB_REQ_GET_BUILD_INFO) {
        if (!out_buf || max_out < sizeof(sp1_build_info_t)) {
            return false;
        }
        size_t n = sizeof(s_build_info);
        if (wLength < n) n = wLength;
        memcpy(out_buf, &s_build_info, n);
        *out_len = n;
        *is_in_out = true;
        return true;
    }

    return false;
}

#ifndef DUBSPECIAL_HOST_TEST
void hal_diag_fault_handler(const uint32_t *stacked_frame, uint32_t ipsr) {
    ensure_persist_valid();
    uint32_t lr = 0U;
    uint32_t pc = 0U;
    uint32_t sp_addr = (uint32_t)stacked_frame;
    if (sp_addr >= 0x20000000UL && sp_addr <= 0x2003FFE0UL && (sp_addr & 0x3UL) == 0UL) {
        lr = stacked_frame[5];
        pc = stacked_frame[6];
    }
    s_persist.fault_count++;
    s_persist.fault_ipsr = ipsr;
    s_persist.fault_pc   = pc;
    s_persist.fault_lr   = lr;
    s_persist.fault_cfsr = SCB->CFSR;
    s_persist.fault_hfsr = SCB->HFSR;

    log_append_str("FAULT ipsr=");
    log_append_hex32(ipsr);
    log_append_str(" pc=");
    log_append_hex32(pc);
    log_append_str(" lr=");
    log_append_hex32(lr);
    log_append_char('\n');

    __DSB();
    NVIC_SystemReset();
    for (;;) {
        __WFI();
    }
}
#else
void hal_diag_fault_handler(const uint32_t *stacked_frame, uint32_t ipsr) {
    ensure_persist_valid();
    uint32_t lr = stacked_frame ? stacked_frame[5] : 0U;
    uint32_t pc = stacked_frame ? stacked_frame[6] : 0U;
    s_persist.fault_count++;
    s_persist.fault_ipsr = ipsr;
    s_persist.fault_pc   = pc;
    s_persist.fault_lr   = lr;
    s_persist.fault_cfsr = 0U;
    s_persist.fault_hfsr = 0U;

    log_append_str("FAULT ipsr=");
    log_append_hex32(ipsr);
    log_append_str(" pc=");
    log_append_hex32(pc);
    log_append_str(" lr=");
    log_append_hex32(lr);
    log_append_char('\n');
}

void hal_diag_host_cold_reset(void) {
    memset(&s_persist, 0, sizeof(s_persist));
    memset(&s_live, 0, sizeof(s_live));
#if CONFIG_DUBSPECIAL_PCM_CAPTURE
    memset(s_pcm_buf, 0, sizeof(s_pcm_buf));
    memset(s_pcm_blks, 0, sizeof(s_pcm_blks));
    s_pcm_state = HAL_DIAG_PCM_STATE_IDLE;
    s_pcm_tap = HAL_DIAG_PCM_TAP_I2S;
    s_pcm_trig = HAL_DIAG_PCM_TRIG_IMM;
    s_pcm_samples = 0U;
    s_pcm_blocks = 0U;
    s_pcm_arm_und = 0U;
    s_pcm_blk_und_start = 0U;
    s_pcm_und_total = 0U;
    s_pcm_max_abs = 0U;
    s_pcm_peak_cyc = 0U;
#endif
}
#endif

void hal_diag_record_unhandled_irq(uint32_t ipsr) {
    ensure_persist_valid();
    s_persist.fault_count++;
    s_persist.fault_ipsr = ipsr;

    log_append_str("IRQ ipsr=");
    log_append_hex32(ipsr);
    log_append_char('\n');
}
