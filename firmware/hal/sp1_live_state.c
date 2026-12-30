/*
 * (   (  ( dub+special )  )   ) — Shared 32-Byte Live UI Telemetry & Control Protocol
 *
 * SPDX-License-Identifier: MIT
 */

#include "sp1_live_state.h"
#include "../bsp/bsp_sp1.h"

#include <string.h>

#define SP1_CTRL_QUEUE_CAP 8U /* power of 2 */
#define SP1_CTRL_QUEUE_MSK (SP1_CTRL_QUEUE_CAP - 1U)

/* Vendor Usage Page 0xFF00, Usage 0x01, no Report IDs:
 *   - 32-byte Input report   (Device -> Host live state telemetry)
 *   - 32-byte Output report  (Host -> Device parameter control command)
 *   - 32-byte Feature report (Device -> Host exact FX snapshot / GET_REPORT)
 * Exactly 29 bytes. */
static const uint8_t s_hid_report_desc[SP1_HID_REPORT_DESC_BYTES] = {
    0x06U, 0x00U, 0xFFU, /* Usage Page (Vendor Defined 0xFF00) */
    0x09U, 0x01U,        /* Usage (0x01) */
    0xA1U, 0x01U,        /* Collection (Application) */
    0x15U, 0x00U,        /*   Logical Minimum (0) */
    0x26U, 0xFFU, 0x00U, /*   Logical Maximum (255) */
    0x75U, 0x08U,        /*   Report Size (8) */
    0x95U, 0x20U,        /*   Report Count (32) */
    0x09U, 0x02U,        /*   Usage (0x02) - Input: Live State */
    0x81U, 0x02U,        /*   Input (Data, Var, Abs) */
    0x09U, 0x03U,        /*   Usage (0x03) - Output: Ctrl Cmd */
    0x91U, 0x02U,        /*   Output (Data, Var, Abs) */
    0x09U, 0x04U,        /*   Usage (0x04) - Feature: FX Params */
    0xB1U, 0x02U,        /*   Feature (Data, Var, Abs) */
    0xC0U                /* End Collection */
};

static uint8_t s_live_snap[SP1_LIVE_PACKET_BYTES];
static uint8_t s_fx_snap[SP1_LIVE_PACKET_BYTES];
static uint8_t s_feature_diag_snap[SP1_LIVE_PACKET_BYTES];
static volatile uint8_t s_feature_page = SP1_FEATURE_PAGE_FX;

static sp1_ctrl_cmd_t    s_ctrl_q[SP1_CTRL_QUEUE_CAP];
static volatile uint8_t  s_ctrl_head = 0U;
static volatile uint8_t  s_ctrl_tail = 0U;

static inline uint32_t lock_irq(void) {
#ifndef DUBSPECIAL_HOST_TEST
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    return pm;
#else
    return 0U;
#endif
}

static inline void unlock_irq(uint32_t pm) {
#ifndef DUBSPECIAL_HOST_TEST
    __set_PRIMASK(pm);
#else
    (void)pm;
#endif
}

const uint8_t *sp1_hid_report_desc(size_t *out_len) {
    if (out_len) {
        *out_len = sizeof(s_hid_report_desc);
    }
    return s_hid_report_desc;
}

void sp1_live_state_publish(const sp1_live_state_t *live, const sp1_fx_params_t *fx) {
    uint32_t pm = lock_irq();
    if (live) {
        memcpy(s_live_snap, live, SP1_LIVE_PACKET_BYTES);
    }
    if (fx) {
        memcpy(s_fx_snap, fx, SP1_LIVE_PACKET_BYTES);
    }
    unlock_irq(pm);
}

void sp1_live_state_get_live(uint8_t out32[SP1_LIVE_PACKET_BYTES]) {
    if (!out32) {
        return;
    }
    uint32_t pm = lock_irq();
    memcpy(out32, s_live_snap, SP1_LIVE_PACKET_BYTES);
    unlock_irq(pm);
}

void sp1_live_state_get_fx(uint8_t out32[SP1_LIVE_PACKET_BYTES]) {
    if (!out32) {
        return;
    }
    uint32_t pm = lock_irq();
    memcpy(out32, s_fx_snap, SP1_LIVE_PACKET_BYTES);
    unlock_irq(pm);
}

void sp1_live_state_set_feature_page(uint8_t page, const uint8_t diag32[SP1_LIVE_PACKET_BYTES]) {
    uint32_t pm = lock_irq();
    if (page == SP1_FEATURE_PAGE_FX || !diag32) {
        s_feature_page = SP1_FEATURE_PAGE_FX;
        memset(s_feature_diag_snap, 0, sizeof(s_feature_diag_snap));
    } else {
        s_feature_page = page;
        memcpy(s_feature_diag_snap, diag32, SP1_LIVE_PACKET_BYTES);
    }
    unlock_irq(pm);
}

uint8_t sp1_live_state_get_feature_page(void) {
    return s_feature_page;
}

void sp1_live_state_get_feature(uint8_t out32[SP1_LIVE_PACKET_BYTES]) {
    if (!out32) {
        return;
    }
    uint32_t pm = lock_irq();
    if (s_feature_page == SP1_FEATURE_PAGE_FX) {
        memcpy(out32, s_fx_snap, SP1_LIVE_PACKET_BYTES);
    } else {
        memcpy(out32, s_feature_diag_snap, SP1_LIVE_PACKET_BYTES);
    }
    unlock_irq(pm);
}

bool sp1_ctrl_queue_push(const uint8_t cmd32[SP1_LIVE_PACKET_BYTES]) {
    if (!cmd32 || cmd32[0] != SP1_CTRL_MAGIC_VER) {
        return false;
    }
    uint8_t head = s_ctrl_head;
    uint8_t next = (uint8_t)((head + 1U) & SP1_CTRL_QUEUE_MSK);
    if (next == s_ctrl_tail) {
        return false;
    }
    memcpy(&s_ctrl_q[head], cmd32, SP1_LIVE_PACKET_BYTES);
    s_ctrl_head = next;
    return true;
}

bool sp1_ctrl_queue_pop(sp1_ctrl_cmd_t *out) {
    if (!out) {
        return false;
    }
    uint32_t pm = lock_irq();
    uint8_t tail = s_ctrl_tail;
    if (tail == s_ctrl_head) {
        unlock_irq(pm);
        return false;
    }
    memcpy(out, &s_ctrl_q[tail], SP1_LIVE_PACKET_BYTES);
    s_ctrl_tail = (uint8_t)((tail + 1U) & SP1_CTRL_QUEUE_MSK);
    unlock_irq(pm);
    return true;
}

#ifdef DUBSPECIAL_HOST_TEST
void sp1_live_state_host_reset(void) {
    memset(s_live_snap, 0, sizeof(s_live_snap));
    memset(s_fx_snap, 0, sizeof(s_fx_snap));
    memset(s_feature_diag_snap, 0, sizeof(s_feature_diag_snap));
    s_feature_page = SP1_FEATURE_PAGE_FX;
    memset(s_ctrl_q, 0, sizeof(s_ctrl_q));
    s_ctrl_head = 0U;
    s_ctrl_tail = 0U;
}
#endif
