/*
 * (   (  ( dub+special )  )   ) — Shared 32-Byte Live UI Telemetry & Control Protocol
 *
 * Transport-agnostic binary packet contract shared across:
 *   - Phase 1: Composite USB WebHID (IF2: EP2 IN 0x82 / EP2 OUT 0x02, Usage Page 0xFF00)
 *   - Phase 1: USB EP0 vendor requests via hal_diag (0xD6/0xD7/0xD8)
 *   - Phase 2: CYBT-353027-02 BLE GATT Notify/Write over UART0 (future; stubs/docs only)
 *
 * Kept strictly free of mode headers so SMOKE=1 builds link cleanly.
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef SP1_LIVE_STATE_H
#define SP1_LIVE_STATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SP1_LIVE_PACKET_BYTES     32U
#define SP1_HID_REPORT_DESC_BYTES 29U

#define SP1_LIVE_MAGIC_VER        0x51U /* Device -> Host: sp1_live_state_t */
#define SP1_CTRL_MAGIC_VER        0x52U /* Host -> Device: sp1_ctrl_cmd_t */
#define SP1_FXP_MAGIC_VER         0x53U /* Device -> Host: sp1_fx_params_t */

/* Logical user-facing mode IDs (matches docs/sp1-live-emulator.html) */
#define SP1_LIVE_MODE_PREAMP      1U
#define SP1_LIVE_MODE_STEMS       2U
#define SP1_LIVE_MODE_FX          3U
#define SP1_LIVE_MODE_MIDI_U1     4U
#define SP1_LIVE_MODE_MIDI_U2     5U

/* Active source enum packed into sp1_live_state_t.source_flags bits [5:4] */
#define SP1_LIVE_SRC_NONE         0U
#define SP1_LIVE_SRC_USB          1U
#define SP1_LIVE_SRC_EMMC         2U
#define SP1_LIVE_SRC_SYNTH        3U

/* source_flags bit positions */
#define SP1_LIVE_SRC_SHIFT        4U
#define SP1_LIVE_SRC_MASK         (0x03U << SP1_LIVE_SRC_SHIFT)
#define SP1_LIVE_SRC_FX_PAGE      (1U << 6)
#define SP1_LIVE_SRC_FX_BYPASS    (1U << 7)

/* fx_flags bit positions */
#define SP1_LIVE_FX_ECHO_ON       (1U << 0)
#define SP1_LIVE_FX_PHASER_ON     (1U << 1)
#define SP1_LIVE_FX_WARP_ACTIVE   (1U << 2)
#define SP1_LIVE_FX_ECHO_ST_SHIFT 3U
#define SP1_LIVE_FX_ECHO_ST_MASK  (0x03U << SP1_LIVE_FX_ECHO_ST_SHIFT)
#define SP1_LIVE_FX_SIREN_ACTIVE  (1U << 5)
#define SP1_LIVE_FX_ROUTING       (1U << 6) /* M1: synth_to_echo | M2: post_fader_sends */
#define SP1_LIVE_FX_TRS_MIDI_ON   (1U << 7)

/* sp1_fx_params_t.flags bit positions */
#define SP1_FXP_FLAG_ECHO_ON      (1U << 0)
#define SP1_FXP_FLAG_PHASER_ON    (1U << 1)
#define SP1_FXP_FLAG_FX_BYPASS    (1U << 2)
#define SP1_FXP_FLAG_ROUTING      (1U << 3)
#define SP1_FXP_FLAG_PLAYING      (1U << 4)
#define SP1_FXP_FLAG_TRS_ON       (1U << 5)

/* Host -> Device control command IDs (sp1_ctrl_cmd_t.cmd_id) */
typedef enum {
    SP1_CTRL_NOP              = 0x00U,
    SP1_CTRL_SET_MASTER_VOL   = 0x01U, /* val_u16: 0..100 */
    SP1_CTRL_SET_SIREN_PRESET = 0x02U, /* val_u16: 0..5 */
    SP1_CTRL_SET_SYNARE_PRESET= 0x03U, /* val_u16: 0..4 (M1/M2) or 0..3 (M3) */
    SP1_CTRL_SET_ECHO_STYLE   = 0x04U, /* val_u16: 0=TAPE1,1=TAPE2,2=DIGI,3=PING PONG */
    SP1_CTRL_SET_ECHO_TIME_NORM = 0x05U, /* val_u16: 0..1000 */
    SP1_CTRL_SET_ECHO_FB_NORM = 0x06U, /* val_u16: 0..1000 */
    SP1_CTRL_SET_ECHO_WET_NORM= 0x07U, /* val_u16: 0..1250 */
    SP1_CTRL_SET_ECHO_SEND_NORM = 0x08U, /* arg0=0xFF: M3 send 0..1000; arg0=0..3: T1..T4 latch val_u16 (0/1/2=toggle) */
    SP1_CTRL_SET_PHASER_ENABLE= 0x09U, /* val_u16: 0=OFF, 1=ON, 2=toggle */
    SP1_CTRL_SET_PHASER_WET_NORM = 0x0AU, /* val_u16: 0..1000 */
    SP1_CTRL_SET_ECHO_ENABLE  = 0x0BU, /* val_u16: 0=OFF, 1=ON, 2=toggle */
    SP1_CTRL_SET_FX_BYPASS    = 0x0CU, /* val_u16: 0=OFF, 1=ON, 2=toggle */
    SP1_CTRL_SET_ROUTING_FLAG = 0x0DU, /* val_u16: 0=OFF, 1=ON, 2=toggle */
    SP1_CTRL_SET_SONG_PLAY    = 0x0EU, /* arg0: 0=pause,1=play,2=toggle,3=select_song (val_u16=song_idx) */
    SP1_CTRL_SET_SUBPAGE      = 0x0FU, /* val_u16: M3 page 0..2 | M4 bank 0..3 | M1/M2 fx_page 0/1 */
    SP1_CTRL_ECHO_ERASE       = 0x10U, /* trigger 220 ms tape echo erase + clear latches */
    SP1_CTRL_RESET_DEFAULTS   = 0x11U  /* reset active mode parameters to clean defaults */
} sp1_ctrl_cmd_id_t;

/* Device -> Host 32-byte live telemetry packet (0x51) */
typedef struct __attribute__((packed)) {
    uint8_t  magic_ver;      /* [0] SP1_LIVE_MAGIC_VER (0x51) */
    uint8_t  seq;            /* [1] rolling 0..255 */
    uint8_t  mode_id;        /* [2] SP1_LIVE_MODE_* (1..5) */
    uint8_t  master_vol;     /* [3] 0..100 */
    uint16_t fader_raw[4];   /* [4..11] 0..4095 */
    uint16_t buttons_mask;   /* [12..13] SP1_BTN_* bits 0..9 */
    uint8_t  leds[8];        /* [14..21] raw PWM TRACK1..4, PLAY1..4 (0..255) */
    uint8_t  audio_bt_flags; /* [22] bits[5:0]=HAL_DIAG_AUDIO_*, bits[7:6]=bt_state 0..3 */
    uint8_t  source_flags;   /* [23] bits[3:0]=HAL_DIAG_EMMC_*, bits[5:4]=src, b6=fx_page, b7=fx_bypass */
    uint8_t  fx_flags;       /* [24] SP1_LIVE_FX_* */
    uint8_t  send_page;      /* [25] bits[3:0]=T1..T4 send mask, bits[7:4]=M3 page / M4 bank */
    uint8_t  presets;        /* [26] bits[3:0]=siren_preset, bits[7:4]=synare_preset */
    uint8_t  song_idx;       /* [27] 0..59 or 0xFF */
    uint16_t vbat_mv;        /* [28..29] battery mV */
    uint8_t  cpu_avg_pct;    /* [30] 0..255% */
    uint8_t  cpu_peak_pct;   /* [31] 0..255% */
} sp1_live_state_t;

_Static_assert(sizeof(sp1_live_state_t) == SP1_LIVE_PACKET_BYTES, "sp1_live_state_t must be 32 bytes");

/* Device -> Host 32-byte exact FX/parameter snapshot (0x53) for slider sync */
typedef struct __attribute__((packed)) {
    uint8_t  magic_ver;       /* [0] SP1_FXP_MAGIC_VER (0x53) */
    uint8_t  seq;             /* [1] rolling 0..255 */
    uint8_t  mode_id;         /* [2] SP1_LIVE_MODE_* */
    uint8_t  master_vol;      /* [3] 0..100 */
    uint16_t echo_time_u16;   /* [4..5] 0..1000 */
    uint16_t echo_fb_u16;     /* [6..7] 0..1000 */
    uint16_t echo_wet_u16;    /* [8..9] 0..1250 */
    uint16_t echo_send_u16;   /* [10..11] 0..1000 */
    uint16_t phaser_wet_u16;  /* [12..13] 0..1000 */
    uint8_t  echo_time_idx;   /* [14] 0..11 (or 0xFF if continuous) */
    uint8_t  echo_style;      /* [15] 0..3 */
    uint8_t  siren_preset;    /* [16] 0..5 */
    uint8_t  synare_preset;   /* [17] 0..4 */
    uint8_t  subpage;         /* [18] M3 page 0..2 | M4 bank 0..3 | M1/M2 fx_page */
    uint8_t  flags;           /* [19] SP1_FXP_FLAG_* */
    uint8_t  send_latch_mask; /* [20] bits[3:0]=T1..T4 echo send latch */
    uint8_t  song_idx;        /* [21] 0..59 or 0xFF */
    uint8_t  song_count;      /* [22] album song count */
    int8_t   uac1_vol_db;     /* [23] -30..+4 dB */
    uint8_t  reserved[8];     /* [24..31] 0 */
} sp1_fx_params_t;

_Static_assert(sizeof(sp1_fx_params_t) == SP1_LIVE_PACKET_BYTES, "sp1_fx_params_t must be 32 bytes");

/* Host -> Device 32-byte control command (0x52) */
typedef struct __attribute__((packed)) {
    uint8_t  magic_ver;       /* [0] SP1_CTRL_MAGIC_VER (0x52) */
    uint8_t  seq;             /* [1] host sequence */
    uint8_t  cmd_id;          /* [2] sp1_ctrl_cmd_id_t */
    uint8_t  arg0;            /* [3] command-specific sub-arg */
    uint16_t val_u16;         /* [4..5] primary value */
    uint16_t aux_u16;         /* [6..7] optional secondary value */
    uint8_t  reserved[24];    /* [8..31] 0 */
} sp1_ctrl_cmd_t;

_Static_assert(sizeof(sp1_ctrl_cmd_t) == SP1_LIVE_PACKET_BYTES, "sp1_ctrl_cmd_t must be 32 bytes");

const uint8_t *sp1_hid_report_desc(size_t *out_len);

void sp1_live_state_publish(const sp1_live_state_t *live, const sp1_fx_params_t *fx);
void sp1_live_state_get_live(uint8_t out32[SP1_LIVE_PACKET_BYTES]);
void sp1_live_state_get_fx(uint8_t out32[SP1_LIVE_PACKET_BYTES]);

bool sp1_ctrl_queue_push(const uint8_t cmd32[SP1_LIVE_PACKET_BYTES]);
bool sp1_ctrl_queue_pop(sp1_ctrl_cmd_t *out);

#ifdef DUBSPECIAL_HOST_TEST
void sp1_live_state_host_reset(void);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SP1_LIVE_STATE_H */
