/*
 * (   (  ( dub+special )  )   ) — 4-Way Phase-Aligned Linkwitz-Riley (LR4) Crossover
 *
 * Uses shared-pole 2nd-order Butterworth TPT SVF stage 1 for exact AP2 + LP2
 * generation (eliminates separate AP2 biquad per split, < -120 dB null vs TDF-II)
 * and fused per-channel high-branch splitting (zero intermediate s_xov_tmp round-trip).
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "dsp_crossover_4way.h"
#include "dsp_scratch.h"
#include <stddef.h>

static void xover_ch_configure(dsp_xover_4way_ch_t *ch, float sr, float f0, float f1, float f2) {
    biquad_set_butterworth_lpf(&ch->s1_lp1, f1, sr);
    biquad_set_butterworth_lpf(&ch->s1_lp2, f1, sr);
    biquad_set_butterworth_hpf(&ch->s1_hp1, f1, sr);
    biquad_set_butterworth_hpf(&ch->s1_hp2, f1, sr);

    biquad_set_allpass2(&ch->ap_low_f2, f2, sr);
    biquad_set_allpass2(&ch->ap_high_f0, f0, sr);

    xover_svf_set_butterworth(&ch->s0_svf, f0, sr);
    biquad_set_butterworth_lpf(&ch->s0_lp2, f0, sr);

    xover_svf_set_butterworth(&ch->s2_svf, f2, sr);
    biquad_set_butterworth_lpf(&ch->s2_lp2, f2, sr);
}

static void xover_ch_reset(dsp_xover_4way_ch_t *ch) {
    biquad_reset(&ch->s1_lp1);
    biquad_reset(&ch->s1_lp2);
    biquad_reset(&ch->s1_hp1);
    biquad_reset(&ch->s1_hp2);
    biquad_reset(&ch->ap_low_f2);
    biquad_reset(&ch->ap_high_f0);
    xover_svf_reset(&ch->s0_svf);
    biquad_reset(&ch->s0_lp2);
    xover_svf_reset(&ch->s2_svf);
    biquad_reset(&ch->s2_lp2);
}

static inline void xover_svf_split_step(float x,
                                        float g, float a1, float a2,
                                        float *ic1_io, float *ic2_io,
                                        float *lp1_out, float *ap_out) {
    const float ic1 = *ic1_io;
    const float ic2 = *ic2_io;
    const float v3 = x - ic2;
    const float v1 = a1 * ic1 + a2 * v3;
    const float lp1 = ic2 + g * v1;
#ifdef DUBSPECIAL_HOST_TEST
    *ic1_io = dsp_flush_denormalf((v1 + v1) - ic1, 1e-15f);
    *ic2_io = dsp_flush_denormalf((lp1 + lp1) - ic2, 1e-15f);
#else
    *ic1_io = (v1 + v1) - ic1;
    *ic2_io = (lp1 + lp1) - ic2;
#endif
    *lp1_out = lp1;
    *ap_out = x - (2.0f * DSP_SQRT2_F) * v1;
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

    /* Low split (f0): SUB / BASS via shared-pole SVF AP2 - LP4 */
    float lp1_0, ap0;
    xover_svf_split_step(low_al, ch->s0_svf.g, ch->s0_svf.a1, ch->s0_svf.a2,
                         &ch->s0_svf.ic1, &ch->s0_svf.ic2, &lp1_0, &ap0);
    const float lp0 = biquad_process(&ch->s0_lp2, lp1_0);
    out_bands[0] = lp0;
    out_bands[1] = ap0 - lp0;

    /* High split (f2): MIDS / TOPS via shared-pole SVF AP2 - LP4 */
    float lp1_2, ap2;
    xover_svf_split_step(high_al, ch->s2_svf.g, ch->s2_svf.a1, ch->s2_svf.a2,
                         &ch->s2_svf.ic1, &ch->s2_svf.ic2, &lp1_2, &ap2);
    const float lp2 = biquad_process(&ch->s2_lp2, lp1_2);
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
    xover_svf_set_butterworth(&x->ml_s0_svf, f0_hz, sr24);
    biquad_set_butterworth_lpf(&x->ml_s0_lp2, f0_hz, sr24);
    dsp_crossover_4way_reset(x);
}

void dsp_crossover_4way_reset(dsp_crossover_4way_t *x) {
    if (!x) return;
    xover_ch_reset(&x->ch_l);
    xover_ch_reset(&x->ch_r);
    biquad_reset(&x->ml_s1_lp1);
    biquad_reset(&x->ml_s1_lp2);
    biquad_reset(&x->ml_ap_low_f2);
    xover_svf_reset(&x->ml_s0_svf);
    biquad_reset(&x->ml_s0_lp2);
    x->ml_prev_sub = 0.0f;
    x->ml_prev_bass = 0.0f;
}

#define DSP_XOVER_CHUNK SP1_DSP_SCRATCH_CHUNK_48K

#define s_xov_tmp    (g_sp1_dsp_scratch.xov.tmp)
#define s_xov_low_in (g_sp1_dsp_scratch.xov.low_in)

static __attribute__((noinline)) SP1_DSP_HOT void xover_lr4_lpf_ap2_block(const biquad_t *lp_c,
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

/* Shared-pole Butterworth SVF Stage 1 + TDF-II Butterworth Stage 2 split */
static __attribute__((noinline)) SP1_DSP_HOT void xover_lr4_split_ap2_block(const xover_svf_t *svf_c,
                                                                xover_svf_t *svf_st,
                                                                const biquad_t *lp2_c,
                                                                biquad_t *lp2_st,
                                                                const float *in,
                                                                float *lp_out,
                                                                float *hp_out,
                                                                size_t n) {
    const float sg = svf_c->g;
    const float sa1 = svf_c->a1;
    const float sa2 = svf_c->a2;
    const float two_sqrt2 = 2.0f * DSP_SQRT2_F;
    const float b0 = lp2_c->b0;
    const float a1 = lp2_c->a1;
    const float a2 = lp2_c->a2;
    float ic1 = svf_st->ic1, ic2 = svf_st->ic2;
    float z1b = lp2_st->z1, z2b = lp2_st->z2;

    for (size_t i = 0u; i < n; i++) {
        float x = in[i];
#ifdef DUBSPECIAL_HOST_TEST
        if (!dsp_isfinitef(x)) x = 0.0f;
#endif
        const float v3 = x - ic2;
        const float v1 = sa1 * ic1 + sa2 * v3;
        const float lp1 = ic2 + sg * v1;
        ic1 = (v1 + v1) - ic1;
        ic2 = (lp1 + lp1) - ic2;
        const float ap = x - two_sqrt2 * v1;

        const float bx2 = b0 * lp1;
        const float y2 = bx2 + z1b;
        z1b = (bx2 + bx2) - a1 * y2 + z2b;
        z2b = bx2 - a2 * y2;
#ifdef DUBSPECIAL_HOST_TEST
        const float ylp = dsp_isfinitef(y2) ? y2 : 0.0f;
        const float yap = dsp_isfinitef(ap) ? ap : 0.0f;
        lp_out[i] = ylp;
        hp_out[i] = yap - ylp;
#else
        lp_out[i] = y2;
        hp_out[i] = ap - y2;
#endif
    }

#ifdef DUBSPECIAL_HOST_TEST
    svf_st->ic1 = dsp_flush_denormalf(ic1, 1e-15f);
    svf_st->ic2 = dsp_flush_denormalf(ic2, 1e-15f);
    lp2_st->z1 = dsp_flush_denormalf(z1b, 1e-15f);
    lp2_st->z2 = dsp_flush_denormalf(z2b, 1e-15f);
#else
    svf_st->ic1 = ic1; svf_st->ic2 = ic2;
    lp2_st->z1 = z1b; lp2_st->z2 = z2b;
#endif
}

/* Fused high branch: s1_hp1 + s1_hp2 + ap_high_f0 + s2_svf + s2_lp2 (zero s_xov_tmp round-trip) */
static __attribute__((noinline)) SP1_DSP_HOT void xover_lr4_high_split_block(const dsp_xover_4way_ch_t *coeffs,
                                                                 dsp_xover_4way_ch_t *st,
                                                                 const float *in,
                                                                 float *mid_out,
                                                                 float *top_out,
                                                                 size_t n) {
    const float hb0 = coeffs->s1_hp1.b0;
    const float ha1 = coeffs->s1_hp1.a1;
    const float ha2 = coeffs->s1_hp1.a2;
    const float ab0 = coeffs->ap_high_f0.b0;
    const float ab1 = coeffs->ap_high_f0.b1;
    const float sg  = coeffs->s2_svf.g;
    const float sa1 = coeffs->s2_svf.a1;
    const float sa2 = coeffs->s2_svf.a2;
    const float two_sqrt2 = 2.0f * DSP_SQRT2_F;
    const float mb0 = coeffs->s2_lp2.b0;
    const float ma1 = coeffs->s2_lp2.a1;
    const float ma2 = coeffs->s2_lp2.a2;

    float z1a = st->s1_hp1.z1, z2a = st->s1_hp1.z2;
    float z1b = st->s1_hp2.z1, z2b = st->s1_hp2.z2;
    float az1 = st->ap_high_f0.z1, az2 = st->ap_high_f0.z2;
    float ic1 = st->s2_svf.ic1, ic2 = st->s2_svf.ic2;
    float mz1 = st->s2_lp2.z1, mz2 = st->s2_lp2.z2;

    for (size_t i = 0u; i < n; i++) {
        float x = in[i];
#ifdef DUBSPECIAL_HOST_TEST
        if (!dsp_isfinitef(x)) x = 0.0f;
#endif
        const float bx1 = hb0 * x;
        const float y1 = bx1 + z1a;
        z1a = z2a - (bx1 + bx1) - ha1 * y1;
        z2a = bx1 - ha2 * y1;

        const float bx2 = hb0 * y1;
        const float y2 = bx2 + z1b;
        z1b = z2b - (bx2 + bx2) - ha1 * y2;
        z2b = bx2 - ha2 * y2;

        const float ay = ab0 * y2 + az1;
        az1 = ab1 * (y2 - ay) + az2;
        az2 = y2 - ab0 * ay;

        const float v3 = ay - ic2;
        const float v1 = sa1 * ic1 + sa2 * v3;
        const float lp1 = ic2 + sg * v1;
        ic1 = (v1 + v1) - ic1;
        ic2 = (lp1 + lp1) - ic2;
        const float ap = ay - two_sqrt2 * v1;

        const float mbx = mb0 * lp1;
        const float my = mbx + mz1;
        mz1 = (mbx + mbx) - ma1 * my + mz2;
        mz2 = mbx - ma2 * my;

#ifdef DUBSPECIAL_HOST_TEST
        const float ym = dsp_isfinitef(my) ? my : 0.0f;
        const float yap = dsp_isfinitef(ap) ? ap : 0.0f;
        mid_out[i] = ym;
        top_out[i] = yap - ym;
#else
        mid_out[i] = my;
        top_out[i] = ap - my;
#endif
    }

#ifdef DUBSPECIAL_HOST_TEST
    st->s1_hp1.z1 = dsp_flush_denormalf(z1a, 1e-15f);
    st->s1_hp1.z2 = dsp_flush_denormalf(z2a, 1e-15f);
    st->s1_hp2.z1 = dsp_flush_denormalf(z1b, 1e-15f);
    st->s1_hp2.z2 = dsp_flush_denormalf(z2b, 1e-15f);
    st->ap_high_f0.z1 = dsp_flush_denormalf(az1, 1e-15f);
    st->ap_high_f0.z2 = dsp_flush_denormalf(az2, 1e-15f);
    st->s2_svf.ic1 = dsp_flush_denormalf(ic1, 1e-15f);
    st->s2_svf.ic2 = dsp_flush_denormalf(ic2, 1e-15f);
    st->s2_lp2.z1 = dsp_flush_denormalf(mz1, 1e-15f);
    st->s2_lp2.z2 = dsp_flush_denormalf(mz2, 1e-15f);
#else
    st->s1_hp1.z1 = z1a; st->s1_hp1.z2 = z2a;
    st->s1_hp2.z1 = z1b; st->s1_hp2.z2 = z2b;
    st->ap_high_f0.z1 = az1; st->ap_high_f0.z2 = az2;
    st->s2_svf.ic1 = ic1; st->s2_svf.ic2 = ic2;
    st->s2_lp2.z1 = mz1; st->s2_lp2.z2 = mz2;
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

    sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_XOV);
    size_t offset = 0u;
    while (offset < frames) {
        size_t n = frames - offset;
        if (n > DSP_XOVER_CHUNK) n = DSP_XOVER_CHUNK;

        /* Channel L */
        xover_lr4_lpf_ap2_block(&cl->s1_lp1, &cl->s1_lp1, &cl->s1_lp2,
                                &cl->ap_low_f2, &cl->ap_low_f2,
                                in_l + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s0_svf, &cl->s0_svf,
                                  &cl->s0_lp2, &cl->s0_lp2,
                                  s_xov_tmp, sub_l + offset, bass_l + offset, n);
        xover_lr4_high_split_block(cl, cl, in_l + offset, mid_l + offset, top_l + offset, n);

        /* Channel R (shares filter coefficients from cl with cr state) */
        xover_lr4_lpf_ap2_block(&cl->s1_lp1, &cr->s1_lp1, &cr->s1_lp2,
                                &cl->ap_low_f2, &cr->ap_low_f2,
                                in_r + offset, s_xov_tmp, n);
        xover_lr4_split_ap2_block(&cl->s0_svf, &cr->s0_svf,
                                  &cl->s0_lp2, &cr->s0_lp2,
                                  s_xov_tmp, sub_r + offset, bass_r + offset, n);
        xover_lr4_high_split_block(cl, cr, in_r + offset, mid_r + offset, top_r + offset, n);

        offset += n;
    }
    sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_XOV);
}

SP1_RAMFUNC SP1_DSP_HOT void dsp_crossover_4way_process_block_monolow(dsp_crossover_4way_t *x,
                                                          const float *in_l,
                                                          const float *in_r,
                                                          float *sub_m, float *bass_m,
                                                          float *mid_l, float *mid_r,
                                                          float *top_l, float *top_r,
                                                          size_t frames) {
    if (!x || !in_l || !in_r || frames == 0u) return;
    dsp_xover_4way_ch_t *cl = &x->ch_l;
    dsp_xover_4way_ch_t *cr = &x->ch_r;

    sp1_dsp_scratch_acquire(SP1_DSP_SCRATCH_TAG_XOV);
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
            xover_lr4_split_ap2_block(&x->ml_s0_svf, &x->ml_s0_svf,
                                      &x->ml_s0_lp2, &x->ml_s0_lp2,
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
            xover_lr4_split_ap2_block(&cl->s0_svf, &cl->s0_svf,
                                      &cl->s0_lp2, &cl->s0_lp2,
                                      s_xov_tmp, sub_m + offset, bass_m + offset, n);
        }

        /* Stereo high branch (> f1 = 500 Hz): fused Midrange & Tops */
        xover_lr4_high_split_block(cl, cl, in_l + offset, mid_l + offset, top_l + offset, n);
        xover_lr4_high_split_block(cl, cr, in_r + offset, mid_r + offset, top_r + offset, n);

        offset += n;
    }
    sp1_dsp_scratch_release(SP1_DSP_SCRATCH_TAG_XOV);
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
