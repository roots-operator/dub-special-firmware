/*
 * dub+special SP-1 Battery Charger HAL (TI BQ24232)
 * P1.00 ISET, P0.21 nCE, P0.22 nCHG, P0.24 nPGOOD, P0.28/AIN4 VBAT
 *
 * SPDX-License-Identifier: MPL-2.0
 */

#ifndef HAL_CHARGER_H
#define HAL_CHARGER_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t vbat_mv;
    uint8_t  battery_pct;  /* 0..100 */
    bool     power_good;   /* USB VBUS valid */
    bool     charging;     /* BQ24232 actively charging */
    bool     charge_enabled;
    bool     iset_high;    /* High-current USB mode */
} hal_charger_status_t;

void hal_charger_init(void);
void hal_charger_set_enabled(bool enable);
void hal_charger_set_high_current(bool high_current);
void hal_charger_read_status(hal_charger_status_t *out);
uint8_t hal_charger_mv_to_percent(uint16_t vbat_mv);

#ifdef DUBSPECIAL_HOST_TEST
void hal_charger_host_set_pins(bool power_good, bool charging);
#endif

#endif /* HAL_CHARGER_H */
