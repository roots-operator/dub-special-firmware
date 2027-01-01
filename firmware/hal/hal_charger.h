/*
 * dub+special SP-1 Battery Charger HAL (TI BQ24232)
 * P1.00 ISET, P0.21 nCE, P0.22 nCHG, P0.24 nPGOOD, P0.28/AIN4 VBAT
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef HAL_CHARGER_H
#define HAL_CHARGER_H

#include <stdbool.h>
#include <stdint.h>

#define HAL_CHARGER_NVS_KEY_POLICY 0x0005U

typedef enum {
    HAL_CHARGE_POLICY_FULL        = 0U, /* Normal charge up to 4.20 V */
    HAL_CHARGE_POLICY_CARE_80     = 1U, /* Pause >= 4000 mV, resume <= 3880 mV */
    HAL_CHARGE_POLICY_QUIET_PAUSE = 2U  /* Pause on USB >= 3450 mV; emergency resume < 3400 mV */
} hal_charge_policy_t;

typedef struct {
    uint16_t            vbat_mv;
    uint8_t             battery_pct;    /* 0..100 */
    bool                power_good;     /* USB VBUS valid */
    bool                charging;       /* BQ24232 actively charging */
    bool                charge_enabled;
    bool                iset_high;      /* Always true (SP-1 PCB fixes BQ24232 max USB draw at 500 mA; P1.00 kept Hi-Z) */
    bool                auto_100ma;     /* Always false (P1.00 is BQ24232 ISET divider pin per SP-1-dev, not EN1/EN2) */
    hal_charge_policy_t policy;
} hal_charger_status_t;

void hal_charger_init(void);
void hal_charger_load_policy_nvs(void);
bool hal_charger_set_policy(hal_charge_policy_t policy, bool persist_nvs);
hal_charge_policy_t hal_charger_get_policy(void);
void hal_charger_service(uint16_t vbat_mv, bool usb_active);
void hal_charger_set_enabled(bool enable);
void hal_charger_set_high_current(bool high_current);
void hal_charger_read_status(hal_charger_status_t *out);
uint8_t hal_charger_pack_power_flags(const hal_charger_status_t *st);
uint8_t hal_charger_mv_to_percent(uint16_t vbat_mv);

#ifdef DUBSPECIAL_HOST_TEST
void hal_charger_host_reset(void);
void hal_charger_host_set_pins(bool power_good, bool charging);
#endif

#endif /* HAL_CHARGER_H */
