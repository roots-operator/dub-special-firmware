/*
 * (   (  ( dub+special )  )   ) — Soft-Takeover Fader Pickup State
 *
 * Copyright (c) 2026 dub+special contributors — MPL-2.0
 */

#include "fader_pickup.h"
#include <math.h>
#include <string.h>

static float clamp01(float x) {
    if (!isfinite(x)) return 0.0f;
    if (x < 0.0f) return 0.0f;
    if (x > 1.0f) return 1.0f;
    return x;
}

void fader_pickup_init(fader_pickup_t *fp, float threshold) {
    if (!fp) return;
    memset(fp, 0, sizeof(*fp));
    fp->threshold = (threshold > 0.001f) ? threshold : FADER_PICKUP_DEFAULT_THRESH;
    for (uint8_t i = 0U; i < FADER_PICKUP_CHANNELS; i++) {
        fp->ch[i].locked = true;
        fp->ch[i].has_prev = false;
        fp->ch[i].target_norm = 0.0f;
        fp->ch[i].prev_phys = 0.0f;
    }
}

void fader_pickup_arm_channel(fader_pickup_t *fp, uint8_t ch, float target_norm) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS) return;
    fp->ch[ch].target_norm = clamp01(target_norm);
    fp->ch[ch].locked = false;
    fp->ch[ch].has_prev = false;
}

void fader_pickup_arm_all(fader_pickup_t *fp, const float targets[FADER_PICKUP_CHANNELS]) {
    if (!fp || !targets) return;
    for (uint8_t i = 0U; i < FADER_PICKUP_CHANNELS; i++) {
        fader_pickup_arm_channel(fp, i, targets[i]);
    }
}

bool fader_pickup_update(fader_pickup_t *fp, uint8_t ch, float phys_norm, float *out_norm) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS) {
        if (out_norm) *out_norm = 0.0f;
        return false;
    }

    fader_pickup_ch_t *c = &fp->ch[ch];
    if (!isfinite(phys_norm)) {
        if (out_norm) *out_norm = c->target_norm;
        return false;
    }
    float p = clamp01(phys_norm);

    if (c->locked) {
        c->target_norm = p;
        c->prev_phys = p;
        c->has_prev = true;
        if (out_norm) *out_norm = p;
        return true;
    }

    float t = c->target_norm;
    bool close_enough = (fabsf(p - t) <= fp->threshold);
    bool crossed = false;
    if (c->has_prev) {
        crossed = ((c->prev_phys <= t && p >= t) || (c->prev_phys >= t && p <= t));
    }

    c->prev_phys = p;
    c->has_prev = true;

    if (close_enough || crossed) {
        c->locked = true;
        c->target_norm = p;
        if (out_norm) *out_norm = p;
        return true;
    }

    if (out_norm) *out_norm = t;
    return false;
}

void fader_pickup_sync_external(fader_pickup_t *fp, uint8_t ch, float target_norm) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS) return;
    fader_pickup_ch_t *c = &fp->ch[ch];
    float t = clamp01(target_norm);
    c->target_norm = t;
    if (c->has_prev && fabsf(c->prev_phys - t) > fp->threshold) {
        c->locked = false;
    }
}

bool fader_pickup_is_locked(const fader_pickup_t *fp, uint8_t ch) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS) return false;
    return fp->ch[ch].locked;
}

float fader_pickup_get_target(const fader_pickup_t *fp, uint8_t ch) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS) return 0.0f;
    return fp->ch[ch].target_norm;
}

int8_t fader_pickup_direction(const fader_pickup_t *fp, uint8_t ch, float phys_norm) {
    if (!fp || ch >= FADER_PICKUP_CHANNELS || fp->ch[ch].locked) return 0;
    float p = clamp01(phys_norm);
    float t = fp->ch[ch].target_norm;
    if (p < t - fp->threshold) return 1;
    if (p > t + fp->threshold) return -1;
    return 0;
}
