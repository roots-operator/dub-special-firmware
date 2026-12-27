/*
 * (   (  ( dub+special )  )   ) — Soft-Takeover Fader Pickup State
 *
 * Prevents abrupt parameter jumps across mode, page, and bank transitions
 * by latching each physical fader (F1..F4) until it matches or crosses
 * the stored target value.
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#ifndef SP1_UI_FADER_PICKUP_H
#define SP1_UI_FADER_PICKUP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FADER_PICKUP_CHANNELS 4U
#define FADER_PICKUP_DEFAULT_THRESH 0.025f

typedef struct {
    bool  locked;
    bool  has_prev;
    float target_norm;
    float prev_phys;
} fader_pickup_ch_t;

typedef struct {
    fader_pickup_ch_t ch[FADER_PICKUP_CHANNELS];
    float threshold;
} fader_pickup_t;

void fader_pickup_init(fader_pickup_t *fp, float threshold);
void fader_pickup_arm_channel(fader_pickup_t *fp, uint8_t ch, float target_norm);
void fader_pickup_arm_all(fader_pickup_t *fp, const float targets[FADER_PICKUP_CHANNELS]);

/* Update with current physical fader reading [0..1].
 * Returns true if locked (picked up), false while waiting for pickup.
 * Always writes the effective parameter value to *out_norm if non-NULL. */
bool fader_pickup_update(fader_pickup_t *fp, uint8_t ch, float phys_norm, float *out_norm);

/* Update target from external source (e.g. host MIDI automation); re-arms if diverged. */
void fader_pickup_sync_external(fader_pickup_t *fp, uint8_t ch, float target_norm);

bool   fader_pickup_is_locked(const fader_pickup_t *fp, uint8_t ch);
float  fader_pickup_get_target(const fader_pickup_t *fp, uint8_t ch);
int8_t fader_pickup_direction(const fader_pickup_t *fp, uint8_t ch, float phys_norm);

#ifdef __cplusplus
}
#endif

#endif /* SP1_UI_FADER_PICKUP_H */
