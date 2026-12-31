/*
 * (   (  ( dub+special )  )   ) — 4-Way Phase-Aligned Linkwitz-Riley (LR4) Crossover
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "dsp_crossover_4way.h"
#include <stddef.h>

static void xover_ch_configure(dsp_xover_4way_ch_t *ch, float sr, float f0, float f1, float f2) {
    biquad_set_butterworth_lpf(&ch->s1_lp1, f1, sr);
    biquad_set_butterworth_lpf(&ch->s1_lp2, f1, sr);
    biquad_set_butterworth_hpf(&ch->s1_hp1, f1, sr);
    biquad_set_butterworth_hpf(&ch->s1_hp2, f1, sr);

    biquad_set_allpass2(&ch->ap_low_f2, f2, sr);
    biquad_set_allpass2(&ch->ap_high_f0, f0, sr);

    biquad_set_butterworth_lpf(&ch->s0_lp1, f0, sr);
    biquad_set_butterworth_lpf(&ch->s0_lp2, f0, sr);
    biquad_set_allpass2(&ch->s0_ap, f0, sr);

    biquad_set_butterworth_lpf(&ch->s2_lp1, f2, sr);
    biquad_set_butterworth_lpf(&ch->s2_lp2, f2, sr);
    biquad_set_allpass2(&ch->s2_ap, f2, sr);
}

static void xover_ch_reset(dsp_xover_4way_ch_t *ch) {
    biquad_reset(&ch->s1_lp1);
    biquad_reset(&ch->s1_lp2);
    biquad_reset(&ch->s1_hp1);
    biquad_reset(&ch->s1_hp2);
    biquad_reset(&ch->ap_low_f2);
    biquad_reset(&ch->ap_high_f0);
    biquad_reset(&ch->s0_lp1);
    biquad_reset(&ch->s0_lp2);
    biquad_reset(&ch->s0_ap);
    biquad_reset(&ch->s2_lp1);
    biquad_reset(&ch->s2_lp2);
    biquad_reset(&ch->s2_ap);
}

SP1_RAMFUNC static void xover_ch_process(dsp_xover_4way_ch_t *ch, float x, float out_bands[4]) {
#ifdef DUBSPECIAL_HOST_TEST
    if (!dsp_isfinitef(x)) x = 0.0f;
#endif

    /* Split 1 (f1): Low / High LR4 */
    const float low = biquad_process(&ch->s1_lp2, biquad_process(&ch->s1_lp1, x));
    const float high = biquad_process(&ch->s1_hp2, biquad_process(&ch->s1_hp1, x));

    /* All-pass phase alignment between branches */
    const float low_al = biquad_process(&ch->ap_low_f2, low);
    const float high_al = biquad_process(&ch->ap_high_f0, high);

    /* Low split (f0): SUB / BASS via exact AP2 - LP4 */
    const float lp0 = biquad_process(&ch->s0_lp2, biquad_process(&ch->s0_lp1, low_al));
    const float ap0 = biquad_process(&ch->s0_ap, low_al);
    out_bands[0] = lp0;
    out_bands[1] = ap0 - lp0;

    /* High split (f2): MIDS / TOPS via exact AP2 - LP4 */
    const float lp2 = biquad_process(&ch->s2_lp2, biquad_process(&ch->s2_lp1, high_al));
    const float ap2 = biquad_process(&ch->s2_ap, high_al);
    out_bands[2] = lp2;
    out_bands[3] = ap2 - lp2;
}

void dsp_crossover_4way_init(dsp_crossover_4way_t *x,
                             float sample_rate,
                             float f0_hz,
                             float f1_hz,
                             float f2_hz) {
    if (!x) return;
    const float sr = (sample_rate > 1000.0f) ? sample_rate : SP1_SAMPLE_RATE;
    x->sample_rate = sr;
    x->f0_hz = f0_hz;
    x->f1_hz = f1_hz;
    x->f2_hz = f2_hz;
    xover_ch_configure(&x->ch_l, sr, f0_hz, f1_hz, f2_hz);
    xover_ch_configure(&x->ch_r, sr, f0_hz, f1_hz, f2_hz);
    const float sr24 = sr * 0.5f;
    biquad_set_butterworth_lpf(&x->ml_s1_lp1, f1_hz, sr24);
    biquad_set_butterworth_lpf(&x->ml_s1_lp2, f1_hz, sr24);
    biquad_set_allpass2(&x->ml_ap_low_f2, f2_hz, sr24);
    biquad_set_butterworth_lpf(&x->ml_s0_lp1, f0_hz, sr24);
    biquad_set_butterworth_lpf(&x->ml_s0_lp2, f0_hz, sr24);
    biquad_set_allpass2(&x->ml_s0_ap, f0_hz, sr24);
    dsp_crossover_4way_reset(x);
}

void dsp_crossover_4way_reset(dsp_crossover_4way_t *x) {
    if (!x) return;
    xover_ch_reset(&x->ch_l);
    xover_ch_reset(&x->ch_r);
    biquad_reset(&x->ml_s1_lp1);
    biquad_reset(&x->ml_s1_lp2);
    biquad_reset(&x->ml_ap_low_f2);
    biquad_reset(&x->ml_s0_lp1);
    biquad_reset(&x->ml_s0_lp2);
    biquad_reset(&x->ml_s0_ap);
    x->ml_prev_sub = 0.0f;
    x->ml_prev_bass = 0.0f;
}

#define DSP_XOVER_CHUNK 128u

static float s_xov_tmp[DSP_XOVER_CHUNK];
static float s_xov_low_in[DSP_XOVER_CHUNK];

static __attribute__((noinline)) void xover_lr4_lpf_ap2_block(const biquad_t *lp_c,
                                                              biquad_t *st1,
                                                              biquad_t *st2,
                                                              const biquad_t *ap_c,
                                                              biquad_t *ap_st,
                                                              const float *in,
                                                              float *out,
                                                              size_t n) {
    const float b0 = lp_c->b0;
    const float a1 = lp_c->a1;
    const float a2 = lp_c->a2;
    const float ab0 = ap_c->b0;
    const float ab1 = ap_c->b1;
    float z1a = st1->z1, z2a = st1->z2;
    float z1b = st2->z1, z2b = st2->z2;
    float az1 = ap_st->z1, az2 = ap_st->z2;

    for (size_t i = 0u; i < n; i++) {
        float x = in[i];
#ifdef DUBSPECIAL_HOST_TEST
        if (!dsp_isfinitef(x)) x = 0.0f;
#endif
        const float bx1 = b0 * x;
        const float y1 = bx1 + z1a;
        z1a = (bx1 + bx1) - a1 * y1 + z2a;
        z2a = bx1 - a2 * y1;

        const float bx2 = b0 * y1;
        const float y2 = bx2 + z1b;
        z1b = (bx2 + bx2) - a1 * y2 + z2b;
        z2b = bx2 - a2 * y2;

        const float ay = ab0 * y2 + az1;
        az1 = ab1 * (y2 - ay) + az2;
        az2 = y2 - ab0 * ay;
#ifdef DUBSPECIAL_HOST_TEST
        out[i] = dsp_isfinitef(ay) ? ay : 0.0f;
#else
        out[i] = ay;
#endif
    }

#ifdef DUBSPECIAL_HOST_TEST
    st1->z1 = dsp_flush_denormalf(z1a, 1e-15f);
    st1->z2 = dsp_flush_denormalf(z2a, 1e-15f);
    st2->z1 = dsp_flush_denormalf(z1b, 1e-15f);
    st2->z2 = dsp_flush_denormalf(z2b, 1e-15f);
    ap_st->z1 = dsp_flush_denormalf(az1, 1e-15f);
    ap_st->z2 = dsp_flush_denormalf(az2, 1e-15f);
#else
    st1->z1 = z1a; st1->z2 = z2a;
    st2->z1 = z1b; st2->z2 = z2b;
    ap_st->z1 = az1; ap_st->z2 = az2;
#endif
}

static __attribute__((noinline)) void xover_lr4_hpf_ap2_block(const biquad_t *hp_c,
                                                              biquad_t *st1,
                                                              biquad_t *st2,
                                                              const biquad_t *ap_c,
                                                              biquad_t *ap_st,
                                                              const float *in,
                                                              float *out,
                                                              size_t n) {
    const float b0 = hp_c->b0;
    const float a1 = hp_c->a1;
    const float a2 = hp_c->a2;
    const float ab0 = ap_c->b0;
    const float ab1 = ap_c->b1;
    float z1a = st1->z1, z2a = st1->z2;
    float z1b = st2->z1, z2b = st2->z2;
    float az1 = ap_st->z1, az2 = ap_st->z2;

    for (size_t i = 0u; i < n; i++) {
        float x = in[i];
#ifdef DUBSPECIAL_HOST_TEST
        if (!dsp_isfinitef(x)) x = 0.0f;
#endif
        const float bx1 = b0 * x;
        const float y1 = bx1 + z1a;
        z1a = z2a - (bx1 + bx1) - a1 * y1;
        z2a = bx1 - a2 * y1;

        const float bx2 = b0 * y1;
        const float y2 = bx2 + z1b;
        z1b = z2b - (bx2 + bx2) - a1 * y2;
        z2b = bx2 - a2 * y2;

        const float ay = ab0 * y2 + az1;
        az1 = ab1 * (y2 - ay) + az2;
        az2 = y2 - ab0 * ay;
#ifdef DUBSPECIAL_HOST_TEST
        out[i] = dsp_isfinitef(ay) ? ay : 0.0f;
#else
        out[i] = ay;
#endif
    }

#ifdef DUBSPECIAL_HOST_TEST
    st1->z1 = dsp_flush_denormalf(z1a, 1e-15f);
    st1->z2 = dsp_flush_denormalf(z2a, 1e-15f);
    st2->z1 = dsp_flush_denormalf(z1b, 1e-15f);
    st2->z2 = dsp_flush_denormalf(z2b, 1e-15f);
    ap_st->z1 = dsp_flush_denormalf(az1, 1e-15f);
    ap_st->z2 = dsp_flush_denormalf(az2, 1e-15f);
#else
    st1->z1 = z1a; st1->z2 = z2a;
    st2->z1 = z1b; st2->z2 = z2b;
    ap_st->z1 = az1; ap_st->z2 = az2;
#endif
}

static __attribute__((noinline)) void xover_lr4_split_ap2_block(const biquad_t *lp_c,
                                                                biquad_t *st1,
                                                                biquad_t *st2,
                                                                const biquad_t *ap_c,
                                                                biquad_t *ap_st,
                                                                const float *in,
                                                                float *lp_out,
                                                                float *hp_out,
                                                                size_t n) {
    const float b0 = lp_c->b0;
    const float a1 = lp_c->a1;
    const float a2 = lp_c->a2;
    const float ab0 = ap_c->b0;
    const float ab1 = ap_c->b1;
    float z1a = st1->z1, z2a = st1->z2;
    float z1b = st2->z1, z2b = st2->z2;
    float az1 = ap_st->z1, az2 = ap_st->z2;

    for (size_t i = 0u; i < n; i++) {
        float x = in[i];
#ifdef DUBSPECIAL_HOST_TEST
        if (!dsp_isfinitef(x)) x = 0.0f;
#endif
        const float bx1 = b0 * x;
        const float y1 = bx1 + z1a;
        z1a = (bx1 + bx1) - a1 * y1 + z2a;
        z2a = bx1 - a2 * y1;

        const float bx2 = b0 * y1;
        const float y2 = bx2 + z1b;
        z1b = (bx2 + bx2) - a1 * y2 + z2b;
        z2b = bx2 - a2 * y2;

        const float ay = ab0 * x + az1;
        az1 = ab1 * (x - ay) + az2;
        az2 = x - ab0 * ay;
#ifdef DUBSPECIAL_HOST_TEST
        const float ylp = dsp_isfinitef(y2) ? y2 : 0.0f;
        const float yap = dsp_isfinitef(ay) ? ay : 0.0f;
        lp_out[i] = ylp;
        hp_out[i] = yap - ylp;
#else
        lp_out[i] = y2;
        hp_out[i] = ay - y2;
#endif
    }

#ifdef DUBSPECIAL_HOST_TEST
    st1->z1 = dsp_flush_denormalf(z1a, 1e-15f);
    st1->z2 = dsp_flush_denormalf(z2a, 1e-15f);
    st2->z1 = dsp_flush_denormalf(z1b, 1e-15f);
    st2->z2 = dsp_flush_denormalf(z2b, 1e-15f);
    ap_st->z1 = dsp_flush_denormalf(az1, 1e-15f);
    ap_st->z2 = dsp_flush_denormalf(az2, 1e-15f);
#else
    st1->z1 = z1a; st1->z2 = z2a;
    st2->z1 = z1b; st2->z2 = z2b;
    ap_st->z1 = az1; ap_st->z2 = az2;
#endif
}

SP1_RAMFUNC void dsp_crossover_4way_process_block(dsp_crossover_4way_t *x,
                                                  const float *in_l,
                                                  const float *in_r,
                                                  float *sub_l, float *sub_r,
                                                  float *bass_l, float *bass_r,
                                                  float *mid_l, float *mid_r,
                                                  float *top_l, float *top_r,
                                                  size_t frames) {
    if (!x || !in_l || !in_r || frames == 0u) return;
    dsp_xover_4way_ch_t *cl = &x->ch_l;
    dsp_xover_4way_ch_t *cr = &x->ch_r;

    size_t offset = 0u;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > DSP_XOVER_CHUNK) n = DSP_XOVER_CHUNK;

        /* Channel L */
        xover_lr4_lpf_ap2_block(&cl->s1_lp1, &cl->s1_lp1, &cl->s1_lp2,
                                &cl->ap_low_f2, &cl->ap_low_f2,
                                in_l + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s0_lp1, &cl->s0_lp1, &cl->s0_lp2,
                                  &cl->s0_ap, &cl->s0_ap,
                                  s_xov_tmp, sub_l + offset, bass_l + offset, n);

        xover_lr4_hpf_ap2_block(&cl->s1_hp1, &cl->s1_hp1, &cl->s1_hp2,
                                &cl->ap_high_f0, &cl->ap_high_f0,
                                in_l + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s2_lp1, &cl->s2_lp1, &cl->s2_lp2,
                                  &cl->s2_ap, &cl->s2_ap,
                                  s_xov_tmp, mid_l + offset, top_l + offset, n);

        /* Channel R (shares filter coefficients from cl with cr state) */
        xover_lr4_lpf_ap2_block(&cl->s1_lp1, &cr->s1_lp1, &cr->s1_lp2,
                                &cl->ap_low_f2, &cr->ap_low_f2,
                                in_r + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s0_lp1, &cr->s0_lp1, &cr->s0_lp2,
                                  &cl->s0_ap, &cr->s0_ap,
                                  s_xov_tmp, sub_r + offset, bass_r + offset, n);

        xover_lr4_hpf_ap2_block(&cl->s1_hp1, &cr->s1_hp1, &cr->s1_hp2,
                                &cl->ap_high_f0, &cr->ap_high_f0,
                                in_r + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s2_lp1, &cr->s2_lp1, &cr->s2_lp2,
                                  &cl->s2_ap, &cr->s2_ap,
                                  s_xov_tmp, mid_r + offset, top_r + offset, n);

        offset += n;
    }
}

SP1_RAMFUNC void dsp_crossover_4way_process_block_monolow(dsp_crossover_4way_t *x,
                                                          const float *in_l,
                                                          const float *in_r,
                                                          float *sub_m, float *bass_m,
                                                          float *mid_l, float *mid_r,
                                                          float *top_l, float *top_r,
                                                          size_t frames) {
    if (!x || !in_l || !in_r || frames == 0u) return;
    dsp_xover_4way_ch_t *cl = &x->ch_l;
    dsp_xover_4way_ch_t *cr = &x->ch_r;

    size_t offset = 0u;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > DSP_XOVER_CHUNK) n = DSP_XOVER_CHUNK;

        /* Mono low branch (< f1 = 500 Hz) at 24 kHz for even n >= 2 */
        if (n >= 2u && (n & 1u) == 0u) {
            const size_t n24 = n >> 1;
            const float *il = in_l + offset;
            const float *ir = in_r + offset;
            for (size_t k = 0u; k < n24; k++) {
                const size_t j = k * 2u;
                s_xov_low_in[k] = 0.25f * (il[j] + ir[j] + il[j + 1u] + ir[j + 1u]);
            }
            xover_lr4_lpf_ap2_block(&x->ml_s1_lp1, &x->ml_s1_lp1, &x->ml_s1_lp2,
                                    &x->ml_ap_low_f2, &x->ml_ap_low_f2,
                                    s_xov_low_in, s_xov_tmp, n24);
            float *sub24 = s_xov_low_in;
            float *bass24 = s_xov_low_in + 64u;
            xover_lr4_split_ap2_block(&x->ml_s0_lp1, &x->ml_s0_lp1, &x->ml_s0_lp2,
                                      &x->ml_s0_ap, &x->ml_s0_ap,
                                      s_xov_tmp, sub24, bass24, n24);
            float ps = x->ml_prev_sub;
            float pb = x->ml_prev_bass;
            float *sm = sub_m + offset;
            float *bm = bass_m + offset;
            for (size_t k = 0u; k < n24; k++) {
                const float cs = sub24[k];
                const float cb = bass24[k];
                const size_t j = k * 2u;
                sm[j]      = 0.5f * (ps + cs);
                sm[j + 1u] = cs;
                bm[j]      = 0.5f * (pb + cb);
                bm[j + 1u] = cb;
                ps = cs;
                pb = cb;
            }
            x->ml_prev_sub = ps;
            x->ml_prev_bass = pb;
        } else {
            for (size_t i = 0u; i < n; i++) {
                s_xov_low_in[i] = 0.5f * (in_l[offset + i] + in_r[offset + i]);
            }
            xover_lr4_lpf_ap2_block(&cl->s1_lp1, &cl->s1_lp1, &cl->s1_lp2,
                                    &cl->ap_low_f2, &cl->ap_low_f2,
                                    s_xov_low_in, s_xov_tmp, n);
            xover_lr4_split_ap2_block(&cl->s0_lp1, &cl->s0_lp1, &cl->s0_lp2,
                                      &cl->s0_ap, &cl->s0_ap,
                                      s_xov_tmp, sub_m + offset, bass_m + offset, n);
        }

        /* Stereo high branch (> f1 = 500 Hz): Midrange & Tops */
        xover_lr4_hpf_ap2_block(&cl->s1_hp1, &cl->s1_hp1, &cl->s1_hp2,
                                &cl->ap_high_f0, &cl->ap_high_f0,
                                in_l + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s2_lp1, &cl->s2_lp1, &cl->s2_lp2,
                                  &cl->s2_ap, &cl->s2_ap,
                                  s_xov_tmp, mid_l + offset, top_l + offset, n);

        xover_lr4_hpf_ap2_block(&cl->s1_hp1, &cr->s1_hp1, &cr->s1_hp2,
                                &cl->ap_high_f0, &cr->ap_high_f0,
                                in_r + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s2_lp1, &cr->s2_lp1, &cr->s2_lp2,
                                  &cl->s2_ap, &cr->s2_ap,
                                  s_xov_tmp, mid_r + offset, top_r + offset, n);

        offset += n;
    }
}

SP1_RAMFUNC void dsp_crossover_4way_process_frame(dsp_crossover_4way_t *x,
                                                  float in_l,
                                                  float in_r,
                                                  float out_band_l[4],
                                                  float out_band_r[4]) {
    if (!x || !out_band_l || !out_band_r) return;
    xover_ch_process(&x->ch_l, in_l, out_band_l);
    xover_ch_process(&x->ch_r, in_r, out_band_r);
}
