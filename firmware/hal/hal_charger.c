/*
 * dub+special SP-1 Battery Charger HAL (TI BQ24232)
 *
 * SPDX-License-Identifier: MIT
 */

#include "hal_charger.h"
#include "hal_nvs.h"
#include "hal_saadc.h"
#include "../bsp/bsp_sp1.h"

#define CARE_80_PAUSE_MV         4000U
#define CARE_80_RESUME_MV        3880U
#define QUIET_EMERGENCY_LOW_MV   3400U
#define QUIET_PAUSE_RESUME_MV    3450U

static bool s_charge_enabled = true;
static bool s_iset_high = true;
static bool s_auto_100ma = false;
static bool s_care_paused = false;
static bool s_quiet_emergency = false;
static hal_charge_policy_t s_policy = HAL_CHARGE_POLICY_FULL;

#ifdef DUBSPECIAL_HOST_TEST
static bool s_host_pgood = true;
static bool s_host_charging = false;
#endif

uint8_t hal_charger_mv_to_percent(uint16_t vbat_mv) {
    /* LiPo discharge approximation: 3.30 V (0%) .. 4.20 V (100%) */
    if (vbat_mv <= 3300U) {
        return 0U;
    }
    if (vbat_mv >= 4200U) {
        return 100U;
    }
    return (uint8_t)(((uint32_t)(vbat_mv - 3300U) * 100UL) / 900UL);
}

void hal_charger_init(void) {
    bsp_gpio_cfg_input(SP1_PIN_CHG_NCHG, GPIO_PIN_CNF_PULL_Pullup);
    bsp_gpio_cfg_input(SP1_PIN_CHG_NPGOOD, GPIO_PIN_CNF_PULL_Pullup);
    /* nCE (P0.21) is active-LOW charge enable.
     * Per timknapen/SP-1-dev (Battery-Charger), SP-1 hardware fixes BQ24232 max USB draw at
     * 500 mA and wires P1.00 (PIN_BQ_ISET) to BQ24232 ISET via a voltage divider as a current
     * monitor (not EN1/EN2). Keep P1.00 as a Hi-Z input with no pull so we never back-drive ISET. */
    bsp_gpio_cfg_output(SP1_PIN_CHG_NCE, !s_charge_enabled);
    bsp_gpio_cfg_input(SP1_PIN_CHG_ISET, GPIO_PIN_CNF_PULL_Disabled);
}

void hal_charger_load_policy_nvs(void) {
    uint8_t stored = 0U;
    size_t out_len = 0U;
    if (hal_nvs_read(HAL_CHARGER_NVS_KEY_POLICY, &stored, sizeof(stored), &out_len) &&
        out_len == sizeof(stored) && stored <= (uint8_t)HAL_CHARGE_POLICY_QUIET_PAUSE) {
        s_policy = (hal_charge_policy_t)stored;
    } else {
        s_policy = HAL_CHARGE_POLICY_FULL;
    }
    s_care_paused = false;
    s_quiet_emergency = false;
}

bool hal_charger_set_policy(hal_charge_policy_t policy, bool persist_nvs) {
    if ((uint8_t)policy > (uint8_t)HAL_CHARGE_POLICY_QUIET_PAUSE) {
        return false;
    }
    if (policy != s_policy) {
        s_policy = policy;
        s_care_paused = false;
        s_quiet_emergency = false;
    }
    if (persist_nvs) {
        uint8_t v = (uint8_t)policy;
        return hal_nvs_write(HAL_CHARGER_NVS_KEY_POLICY, &v, sizeof(v));
    }
    return true;
}

hal_charge_policy_t hal_charger_get_policy(void) {
    return s_policy;
}

void hal_charger_set_enabled(bool enable) {
    if (enable != s_charge_enabled) {
        s_charge_enabled = enable;
        bsp_gpio_write(SP1_PIN_CHG_NCE, !enable);
    }
}

void hal_charger_set_high_current(bool high_current) {
    /* No-op on P1.00 (BQ24232 ISET is a current-monitoring divider pin per SP-1-dev;
     * USB input current limit is hardware-fixed at 500 mA max). Keep P1.00 Hi-Z. */
    (void)high_current;
}

void hal_charger_service(uint16_t vbat_mv, bool usb_active) {
    (void)usb_active;
    s_iset_high = true;   /* SP-1 hardware fixed max 500 mA USB configuration per SP-1-dev */
    s_auto_100ma = false; /* P1.00 is not EN1/EN2 and never switches hardware USB current limit */

    bool want_enable = true;
    if (s_policy == HAL_CHARGE_POLICY_CARE_80) {
        if (vbat_mv >= CARE_80_PAUSE_MV) {
            s_care_paused = true;
        } else if (vbat_mv <= CARE_80_RESUME_MV) {
            s_care_paused = false;
        }
        want_enable = !s_care_paused;
    } else if (s_policy == HAL_CHARGE_POLICY_QUIET_PAUSE) {
        if (vbat_mv < QUIET_EMERGENCY_LOW_MV) {
            s_quiet_emergency = true;
        } else if (vbat_mv >= QUIET_PAUSE_RESUME_MV) {
            s_quiet_emergency = false;
        }
        want_enable = s_quiet_emergency;
    } else {
        s_care_paused = false;
        s_quiet_emergency = false;
        want_enable = true;
    }
    hal_charger_set_enabled(want_enable);
}

uint8_t hal_charger_pack_power_flags(const hal_charger_status_t *st) {
    if (!st) {
        return 0U;
    }
    uint8_t f = (uint8_t)((uint8_t)st->policy & 0x03U);
    if (st->power_good)     f |= (1U << 2);
    if (st->charging)       f |= (1U << 3);
    if (st->charge_enabled) f |= (1U << 4);
    if (st->iset_high)      f |= (1U << 5);
    if (st->auto_100ma)     f |= (1U << 6);
    return f;
}

void hal_charger_read_status(hal_charger_status_t *out) {
    if (!out) {
        return;
    }
    uint16_t mv = hal_saadc_read_vbat_mv();
    out->vbat_mv = mv;
    out->battery_pct = hal_charger_mv_to_percent(mv);
    out->charge_enabled = s_charge_enabled;
    out->iset_high = s_iset_high;
    out->auto_100ma = s_auto_100ma;
    out->policy = s_policy;

#ifndef DUBSPECIAL_HOST_TEST
    /* Open-drain active-LOW signals */
    out->power_good = !bsp_gpio_read(SP1_PIN_CHG_NPGOOD);
    out->charging   = !bsp_gpio_read(SP1_PIN_CHG_NCHG);
#else
    out->power_good = s_host_pgood;
    out->charging   = s_host_charging;
#endif
}

#ifdef DUBSPECIAL_HOST_TEST
void hal_charger_host_reset(void) {
    s_charge_enabled = true;
    s_iset_high = true;
    s_auto_100ma = false;
    s_care_paused = false;
    s_quiet_emergency = false;
    s_policy = HAL_CHARGE_POLICY_FULL;
    s_host_pgood = true;
    s_host_charging = false;
}

void hal_charger_host_set_pins(bool power_good, bool charging) {
    s_host_pgood = power_good;
    s_host_charging = charging;
}
#endif
