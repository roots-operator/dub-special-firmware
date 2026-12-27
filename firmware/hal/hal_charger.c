/*
 * dub+special SP-1 Battery Charger HAL (TI BQ24232)
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#include "hal_charger.h"
#include "hal_saadc.h"
#include "../bsp/bsp_sp1.h"

static bool s_charge_enabled = true;
static bool s_iset_high = true;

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
    /* nCE is active-LOW; ISET HIGH selects 500 mA USB current limit */
    bsp_gpio_cfg_output(SP1_PIN_CHG_NCE, !s_charge_enabled);
    bsp_gpio_cfg_output(SP1_PIN_CHG_ISET, s_iset_high);
}

void hal_charger_set_enabled(bool enable) {
    s_charge_enabled = enable;
    bsp_gpio_write(SP1_PIN_CHG_NCE, !enable);
}

void hal_charger_set_high_current(bool high_current) {
    s_iset_high = high_current;
    bsp_gpio_write(SP1_PIN_CHG_ISET, high_current);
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
void hal_charger_host_set_pins(bool power_good, bool charging) {
    s_host_pgood = power_good;
    s_host_charging = charging;
}
#endif
