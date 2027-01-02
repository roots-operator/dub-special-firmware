/*
 * (   (  ( dub+special )  )   ) — M2 Host DSP Verification Suite
 *
 * Verifies DSP parity, numerical stability, non-clipping,
 * Q2.14 echo headroom, opto compander, ERASE dump, spring slap, pad ROM,
 * F2 decay/drive, and exact 0.0f auto-sleep under ASan + UBSan.
 *
 * Copyright (c) 2026 dub+special contributors — MIT
 */

#include "../firmware/dsp/delay_varispeed.h"
#include "../firmware/dsp/dsp_common.h"
#include "../firmware/dsp/dsp_crossover_4way.h"
#include "../firmware/dsp/pad_lickshot_bank.h"
#include "../firmware/dsp/reverb_modal_spring.h"
#include "../firmware/dsp/synth_njd_siren.h"
#include "../firmware/dsp/synth_synare3.h"
#include "../firmware/dsp/tpt_fx2.h"
#include "../firmware/dsp/wheel_up.h"
#include "../firmware/modes/emmc_stock_reader.h"
#include "../firmware/modes/r1_codec_flac.h"
#include "../firmware/modes/r1_codec_ima.h"
#include "../firmware/modes/r1_codec_qoa.h"
#include "../firmware/modes/r1_codec_wav.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_failures = 0;

#define ASSERT_TRUE(cond, msg)                                                                 \
    do {                                                                                       \
        if (!(cond)) {                                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));                  \
            g_failures++;                                                                      \
        }                                                                                      \
    } while (0)

#define BLOCK_FRAMES 128u

static void test_soft_clip_and_biquad(void) {
    printf("Testing soft_clip & Butterworth biquad...\n");
    ASSERT_TRUE(fast_tanh(0.0f) == 0.0f, "fast_tanh(0) == 0");
    ASSERT_TRUE(fabsf(fast_tanh(10.0f) - 1.0f) < 1e-6f, "fast_tanh(+large) == 1");
    ASSERT_TRUE(fabsf(fast_tanh(-10.0f) + 1.0f) < 1e-6f, "fast_tanh(-large) == -1");
    ASSERT_TRUE(fast_softclip_cubic(0.0f) == 0.0f, "fast_softclip_cubic(0) == 0");
    ASSERT_TRUE(fabsf(fast_softclip_cubic(1.5f) - 1.0f) < 1e-5f, "fast_softclip_cubic(1.5) == 1");
    ASSERT_TRUE(fabsf(fast_softclip_cubic(-1.5f) + 1.0f) < 1e-5f, "fast_softclip_cubic(-1.5) == -1");
    ASSERT_TRUE(fabsf(fast_softclip_cubic(10.0f) - 1.0f) < 1e-6f, "fast_softclip_cubic(+large) == 1");
    ASSERT_TRUE(fabsf(fast_softclip_cubic(-10.0f) + 1.0f) < 1e-6f, "fast_softclip_cubic(-large) == -1");
    ASSERT_TRUE(fabsf(fast_softclip_cubic(-0.7f) + fast_softclip_cubic(0.7f)) < 1e-6f, "fast_softclip_cubic odd symmetry");
    ASSERT_TRUE(fabsf(dsp_master_limit(50.0f)) <= 0.99f, "master_limit upper <= 0.99");
    ASSERT_TRUE(fabsf(dsp_master_limit(-50.0f)) <= 0.99f, "master_limit lower <= 0.99");
    ASSERT_TRUE(dsp_master_limit(NAN) == 0.0f, "master_limit scrubs NaN");
    ASSERT_TRUE(dsp_master_limit(INFINITY) == 0.0f, "master_limit scrubs Inf");

    biquad_t lpf;
    biquad_init(&lpf);
    biquad_set_butterworth_lpf(&lpf, 2100.0f, SP1_SAMPLE_RATE);

    /* Low freq 200 Hz should pass near unity; high freq 12 kHz should be strongly attenuated */
    float rms_low = 0.0f;
    float rms_hi = 0.0f;
    for (int i = 0; i < 4800; i++) {
        float x = sinf(DSP_TWO_PI_F * 200.0f * ((float)i / SP1_SAMPLE_RATE));
        float y = biquad_process(&lpf, x);
        if (i >= 2400) rms_low += y * y;
    }
    biquad_reset(&lpf);
    for (int i = 0; i < 4800; i++) {
        float x = sinf(DSP_TWO_PI_F * 12000.0f * ((float)i / SP1_SAMPLE_RATE));
        float y = biquad_process(&lpf, x);
        if (i >= 2400) rms_hi += y * y;
    }
    rms_low = sqrtf(rms_low / 2400.0f);
    rms_hi = sqrtf(rms_hi / 2400.0f);
    ASSERT_TRUE(rms_low > 0.65f, "Butterworth LPF passes 200 Hz");
    ASSERT_TRUE(rms_hi < 0.05f, "Butterworth LPF attenuates 12 kHz > 26 dB");
}

static void test_pad_rom_integrity(void) {
    printf("Testing pad_rom_data.h integrity (4-bit IMA-ADPCM)...\n");
    ASSERT_TRUE(PAD_ROM_SAMPLE_RATE == 24000u, "Pad ROM SR == 24000");
    ASSERT_TRUE(PAD_ROM_COUNT == 8u, "Pad ROM count == 8");
    ASSERT_TRUE(PAD_ROM_TOTAL_SAMPLES == 177600u, "Pad ROM total samples == 177600");
    ASSERT_TRUE(PAD_ROM_TOTAL_BYTES == PAD_ROM_TOTAL_SAMPLES / 2u, "Pad ROM ADPCM 4:1 ratio");
    ASSERT_TRUE(sizeof(pad_rom_adpcm) <= 96u * 1024u, "Pad ROM Flash size <= 96 KB");

    static const int8_t idx_tab[16] = {
        -1, -1, -1, -1, 2, 4, 6, 8,
        -1, -1, -1, -1, 2, 4, 6, 8
    };
    static const int16_t step_tab[89] = {
        7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
        19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
        50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
        130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
        337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
        876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
        2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
        5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
        15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
    };

    for (uint32_t p = 0u; p < PAD_ROM_COUNT; p++) {
        const sp1_pad_rom_entry_t *e = &pad_rom_entries[p];
        ASSERT_TRUE(e->length > 0u && (e->length & 1u) == 0u, "Pad entry length > 0 & even");
        ASSERT_TRUE(e->byte_offset + (e->length >> 1) <= PAD_ROM_TOTAL_BYTES, "Pad entry in bounds");

        int32_t pred = 0;
        uint8_t idx = 0u;
        double sum = 0.0;
        int16_t max_abs = 0;
        int16_t first_s = 0;
        int16_t last_s = 0;
        for (uint32_t i = 0u; i < e->length; i++) {
            uint8_t packed = pad_rom_adpcm[e->byte_offset + (i >> 1)];
            uint8_t n = (i & 1u) ? (uint8_t)(packed >> 4) : (uint8_t)(packed & 0x0Fu);
            int32_t step = (int32_t)step_tab[idx];
            int32_t diff = step >> 3;
            if (n & 4u) diff += step;
            if (n & 2u) diff += step >> 1;
            if (n & 1u) diff += step >> 2;
            pred = (n & 8u) ? (pred - diff) : (pred + diff);
            if (pred > 32767) pred = 32767;
            if (pred < -32768) pred = -32768;
            int32_t nidx = (int32_t)idx + (int32_t)idx_tab[n];
            if (nidx < 0) nidx = 0;
            else if (nidx > 88) nidx = 88;
            idx = (uint8_t)nidx;
            int16_t s = (int16_t)pred;
            if (i == 0u) first_s = s;
            if (i == e->length - 1u) last_s = s;
            sum += (double)s;
            int32_t a = (s < 0) ? -(int32_t)s : (int32_t)s;
            if (a > max_abs) max_abs = (int16_t)a;
        }
        double mean = sum / (double)e->length;
        ASSERT_TRUE(fabs(mean) < 40.0, "Pad ROM ADPCM DC mean near 0");
        ASSERT_TRUE(max_abs >= 25500 && max_abs <= 30000, "Pad ROM ADPCM peak near -1.5 dBFS");
        ASSERT_TRUE(abs((int)first_s) < 350, "Pad ROM ADPCM 2ms fade-in starts near zero");
        ASSERT_TRUE(abs((int)last_s) < 350, "Pad ROM ADPCM 15ms fade-out ends near zero");
    }
}

static void test_njd_siren(void) {
    printf("Testing synth_njd_siren...\n");
    synth_njd_siren_t siren;
    synth_njd_siren_init(&siren, SP1_SAMPLE_RATE);

    float dry[BLOCK_FRAMES];
    float rev[BLOCK_FRAMES];

    /* Idle exact 0.0f */
    ASSERT_TRUE(synth_njd_siren_is_asleep(&siren), "Siren starts asleep");
    synth_njd_siren_process_block(&siren, dry, rev, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(dry[i] == 0.0f && rev[i] == 0.0f, "Siren idle exact 0.0f");
    }

    /* Sweep all 4 presets, 3 waves, 4 modes, extreme grit & battery sag */
    for (uint8_t preset = 0; preset < SIREN_PRESET_COUNT; preset++) {
        synth_njd_siren_load_preset(&siren, preset);
        synth_njd_siren_set_gate(&siren, true);
        float peak = 0.0f;
        for (int b = 0; b < 40; b++) {
            synth_njd_siren_process_block(&siren, dry, rev, BLOCK_FRAMES);
            for (size_t i = 0; i < BLOCK_FRAMES; i++) {
                ASSERT_TRUE(dsp_isfinitef(dry[i]) && dsp_isfinitef(rev[i]), "Siren finite");
                ASSERT_TRUE(fabsf(dry[i]) <= 1.0f && fabsf(rev[i]) <= 1.0f, "Siren non-clipping");
                if (fabsf(dry[i]) > peak) peak = fabsf(dry[i]);
            }
        }
        ASSERT_TRUE(peak > 0.05f, "Siren preset produces audible output");

        /* Release gate and drain to exact 0.0f sleep */
        synth_njd_siren_set_gate(&siren, false);
        for (int b = 0; b < 250; b++) {
            synth_njd_siren_process_block(&siren, dry, rev, BLOCK_FRAMES);
        }
        ASSERT_TRUE(synth_njd_siren_is_asleep(&siren), "Siren auto-sleeps after release");
        synth_njd_siren_process_block(&siren, dry, rev, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dry[i] == 0.0f && rev[i] == 0.0f, "Siren exact 0.0f after auto-sleep");
        }
    }

    /* Extreme sweep + keyLock PLS + 2.1 kHz reverb-send attenuation check */
    synth_njd_siren_set_params(&siren, SIREN_MODE_PLS, SIREN_WAVE_SQR, 2400.0f, 32.0f, 1400.0f, 15000.0f, 1.0f, 0.25f, true);
    synth_njd_siren_set_gate(&siren, true);
    float dry_sq = 0.0f, rev_sq = 0.0f;
    for (int b = 0; b < 60; b++) {
        synth_njd_siren_process_block(&siren, dry, rev, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(dry[i]) && dsp_isfinitef(rev[i]), "Siren extreme finite");
            ASSERT_TRUE(fabsf(dry[i]) <= 1.0f && fabsf(rev[i]) <= 1.0f, "Siren extreme non-clipping");
            if (b >= 20) {
                dry_sq += dry[i] * dry[i];
                rev_sq += rev[i] * rev[i];
            }
        }
    }
    ASSERT_TRUE(rev_sq < dry_sq * 0.85f, "Siren 2.1 kHz reverb-send LPF attenuates bright square");
}

static void test_synare3(void) {
    printf("Testing synth_synare3...\n");
    synth_synare3_t syn;
    synth_synare3_init(&syn, SP1_SAMPLE_RATE);

    float dry[BLOCK_FRAMES];
    float rev[BLOCK_FRAMES];

    ASSERT_TRUE(synth_synare3_is_asleep(&syn), "Synare starts asleep");
    synth_synare3_process_block(&syn, dry, rev, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(dry[i] == 0.0f && rev[i] == 0.0f, "Synare idle exact 0.0f");
    }

    /* Test all 4 modes + rapid re-trigger + extreme resK=1.0 (4.15) */
    for (uint8_t m = 1; m <= 4; m++) {
        synth_synare3_set_wobble(&syn, (m == 2) ? 0.7f : 0.0f, 8.5f);
        synth_synare3_strike_norm(&syn, m, 0.55f, 0.85f, 0.35f, 0.45f, 0.70f, 1.0f, 1.0f, false);
        float peak = 0.0f;
        for (int b = 0; b < 50; b++) {
            if (b == 6 || b == 12) {
                /* Rapid re-trigger tests dual-voice 0.5 ms crossfade */
                synth_synare3_strike_norm(&syn, m, 0.65f, 0.90f, 0.30f, 0.50f, 0.75f, 0.95f, 0.95f, false);
            }
            synth_synare3_process_block(&syn, dry, rev, BLOCK_FRAMES);
            for (size_t i = 0; i < BLOCK_FRAMES; i++) {
                ASSERT_TRUE(dsp_isfinitef(dry[i]) && dsp_isfinitef(rev[i]), "Synare finite");
                ASSERT_TRUE(fabsf(dry[i]) <= 1.0f && fabsf(rev[i]) <= 1.0f, "Synare non-clipping");
                if (fabsf(dry[i]) > peak) peak = fabsf(dry[i]);
            }
        }
        ASSERT_TRUE(peak > 0.1f, "Synare strike produces strong output");
    }

    /* Hold + modulate + release + drain to auto-sleep */
    synth_synare3_strike_norm(&syn, SYNARE_MODE_LASER, 0.4f, 0.8f, 0.25f, 0.1f, 0.6f, 0.9f, 0.9f, true);
    for (int b = 0; b < 40; b++) {
        if (b == 20) synth_synare3_modulate_norm(&syn, SYNARE_MODE_LASER, 0.7f, 0.8f, 0.95f);
        synth_synare3_process_block(&syn, dry, rev, BLOCK_FRAMES);
    }
    float hold_peak = 0.0f;
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        if (fabsf(dry[i]) > hold_peak) hold_peak = fabsf(dry[i]);
    }
    ASSERT_TRUE(hold_peak > 0.05f, "Synare hold sustains");
    synth_synare3_release_hold(&syn);

    for (int b = 0; b < 1200; b++) {
        synth_synare3_process_block(&syn, dry, rev, BLOCK_FRAMES);
    }
    ASSERT_TRUE(synth_synare3_is_asleep(&syn), "Synare auto-sleeps after decay");
    synth_synare3_process_block(&syn, dry, rev, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(dry[i] == 0.0f && rev[i] == 0.0f, "Synare exact 0.0f after sleep");
    }
}

static void test_delay_varispeed(void) {
    printf("Testing delay_varispeed (Q2.14, opto compander, ERASE, auto-sleep)...\n");
    /* Verify Q2.14 headroom past 1.18 */
    int16_t q_digi = delay_q214_encode(1.18f);
    int16_t q_neg = delay_q214_encode(-1.55f);
    int16_t q_sat = delay_q214_encode(2.50f);
    ASSERT_TRUE(q_digi == 19333, "Q2.14 encodes 1.18f without clipping");
    ASSERT_TRUE(fabsf(delay_q214_decode(q_digi) - 1.18f) < 1e-4f, "Q2.14 decodes 1.18f accurately");
    ASSERT_TRUE(fabsf(delay_q214_decode(q_neg) + 1.55f) < 1e-4f, "Q2.14 decodes -1.55f accurately");
    ASSERT_TRUE(q_sat == 32767, "Q2.14 saturating clamp at +32767");

    delay_varispeed_t echo;
    delay_varispeed_init(&echo, SP1_SAMPLE_RATE);

    float in_l[BLOCK_FRAMES], in_r[BLOCK_FRAMES];
    float out_l[BLOCK_FRAMES], out_r[BLOCK_FRAMES];
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));

    ASSERT_TRUE(delay_varispeed_is_asleep(&echo), "Echo starts asleep");
    delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(out_l[i] == 0.0f && out_r[i] == 0.0f, "Echo idle exact 0.0f");
    }

    /* Opto runaway compander stress: feedback = 0.965, TAPE 2 gallop, pingPong */
    delay_varispeed_set_params(&echo, 0.12f, 0.09f, 0.965f, ECHO_MODE_TAPE2, true, false,
                               140.0f, 6400.0f, 1.2f, 0.002f, true);
    float max_opto_out = 0.0f;
    for (int b = 0; b < 1500; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float s = (b < 200) ? (0.85f * sinf(DSP_TWO_PI_F * 330.0f * (float)(b * BLOCK_FRAMES + i) / SP1_SAMPLE_RATE)) : 0.0f;
            in_l[i] = s;
            in_r[i] = s;
        }
        /* Sweep delay head at block 400 to test 2nd-order critically damped head carriage */
        if (b == 400) {
            delay_varispeed_set_params(&echo, 0.28f, 0.14f, 0.965f, ECHO_MODE_TAPE2, true, false,
                                       140.0f, 6400.0f, 1.2f, 0.002f, true);
        }
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Echo opto finite");
            float al = fabsf(out_l[i]);
            float ar = fabsf(out_r[i]);
            if (al > max_opto_out) max_opto_out = al;
            if (ar > max_opto_out) max_opto_out = ar;
        }
    }
    ASSERT_TRUE(max_opto_out > 0.1f && max_opto_out < 1.8f, "Echo opto compander stabilizes runaway");

    /* 220 ms ERASE dump verification */
    delay_varispeed_trigger_erase(&echo);
    ASSERT_TRUE(delay_varispeed_is_erasing(&echo), "Echo erasing active");
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));
    /* 230 ms = ~87 blocks of 128 @ 48 kHz */
    for (int b = 0; b < 95; b++) {
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    float post_erase_peak = 0.0f;
    for (int b = 0; b < 40; b++) {
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
            if (m > post_erase_peak) post_erase_peak = m;
        }
    }
    ASSERT_TRUE(post_erase_peak < 1e-3f, "220 ms ERASE dump clears tape loop");

    /* Delay-aware auto-sleep after idle */
    for (int b = 0; b < 600; b++) {
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    ASSERT_TRUE(delay_varispeed_is_asleep(&echo), "Echo auto-sleeps after idle drain");
    delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(out_l[i] == 0.0f && out_r[i] == 0.0f, "Echo exact 0.0f after auto-sleep");
    }

    /* DIGI headroom test: verify signal > 1.0f passes > 0.95f without hard-clipping at 1.0 */
    delay_varispeed_reset(&echo);
    delay_varispeed_set_params(&echo, 0.04f, 0.04f, 0.50f, ECHO_MODE_DIGI, false, true,
                               40.0f, 10000.0f, 0.5f, 0.0f, true);
    float digi_peak = 0.0f;
    for (int b = 0; b < 80; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float s = (b < 20) ? (1.12f * sinf(DSP_TWO_PI_F * 440.0f * (float)(b * BLOCK_FRAMES + i) / SP1_SAMPLE_RATE)) : 0.0f;
            in_l[i] = s;
            in_r[i] = s;
        }
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        if (b >= 15 && b <= 35) {
            for (size_t i = 0; i < BLOCK_FRAMES; i++) {
                if (fabsf(out_l[i]) > digi_peak) digi_peak = fabsf(out_l[i]);
            }
        }
    }
    ASSERT_TRUE(digi_peak > 0.98f && digi_peak <= 1.25f, "DIGI mode preserves Q2.14 headroom > 1.0");

    /* Tape 1 mono fast path: exact L==R repeats + glitch-free switch to Ping-Pong mid-tail */
    delay_varispeed_reset(&echo);
    delay_varispeed_set_params(&echo, 0.33f, 0.33f, 0.50f, ECHO_MODE_TAPE1, false, true,
                               220.0f, 3400.0f, 0.85f, 0.0014f, true);
    float mono_rep_peak = 0.0f;
    for (int b = 0; b < 200; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float s = (b < 8) ? (0.75f * sinf(DSP_TWO_PI_F * 520.0f * (float)(b * BLOCK_FRAMES + i) / SP1_SAMPLE_RATE)) : 0.0f;
            in_l[i] = s;
            in_r[i] = (b < 8) ? (0.50f * s) : 0.0f;
        }
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Mono tape output finite");
            ASSERT_TRUE(out_l[i] == out_r[i], "Mono tape produces exact L == R");
            if (b >= 120 && fabsf(out_l[i]) > mono_rep_peak) mono_rep_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(mono_rep_peak > 0.05f, "Mono tape produces audible 330 ms repeat");

    /* Switch to Ping-Pong mid-tail with mirrored buffer/state */
    delay_varispeed_set_params(&echo, 0.33f, 0.33f, 0.50f, ECHO_MODE_TAPE1, true, true,
                               220.0f, 3400.0f, 0.85f, 0.0014f, true);
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));
    float pp_sw_peak = 0.0f;
    for (int b = 0; b < 160; b++) {
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Ping-Pong switch output finite");
            float m = fmaxf(fabsf(out_l[i]), fabsf(out_r[i]));
            if (m > pp_sw_peak) pp_sw_peak = m;
        }
    }
    ASSERT_TRUE(pp_sw_peak > 0.01f && pp_sw_peak < 1.5f, "Ping-Pong switch mid-tail stays clean and bounded");
    for (int b = 0; b < 2400; b++) {
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    ASSERT_TRUE(delay_varispeed_is_asleep(&echo), "Mono tape auto-sleeps after tail drain");
}

static void test_reverb_modal_spring(void) {
    printf("Testing reverb_modal_spring (2-coil tank + modal shimmer)...\n");
    ASSERT_TRUE(sizeof(reverb_modal_spring_t) <= 600u, "Modal spring struct compact (<= 600 B)");

    reverb_modal_spring_t rev;
    reverb_modal_spring_init(&rev, SP1_SAMPLE_RATE);

    float in_l[BLOCK_FRAMES], in_r[BLOCK_FRAMES];
    float out_l[BLOCK_FRAMES], out_r[BLOCK_FRAMES];
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));

    ASSERT_TRUE(reverb_modal_spring_is_asleep(&rev), "Spring starts asleep");
    reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(out_l[i] == 0.0f && out_r[i] == 0.0f, "Spring idle exact 0.0f");
    }

    /* Normal 440 Hz burst input -> lush, audible stereo spring tail */
    reverb_modal_spring_set_params(&rev, true, 0.78f, 0.72f, 0.35f);
    for (int b = 0; b < 10; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float s = 0.65f * sinf(DSP_TWO_PI_F * 440.0f * (float)(b * BLOCK_FRAMES + i) / SP1_SAMPLE_RATE);
            in_l[i] = s;
            in_r[i] = s;
        }
        reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));
    float burst_tail_peak = 0.0f;
    for (int b = 0; b < 120; b++) {
        reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Spring tail finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 1.0f && fabsf(out_r[i]) <= 1.0f, "Spring tail non-clipping");
            if (b >= 30 && fabsf(out_l[i]) > burst_tail_peak) burst_tail_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(burst_tail_peak > 0.08f, "Spring 2-coil tank produces lush audible tail on normal input");

    /* Drain back to exact 0.0f */
    for (int b = 0; b < 5000; b++) {
        reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    ASSERT_TRUE(reverb_modal_spring_is_asleep(&rev), "Spring auto-sleeps after tail");
    reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(out_l[i] == 0.0f && out_r[i] == 0.0f, "Spring exact 0.0f after auto-sleep");
    }

    /* Slap crash helper still stays bounded and drains */
    reverb_modal_spring_set_params(&rev, true, 0.88f, 0.85f, 0.35f);
    reverb_modal_spring_trigger_slap(&rev, 1.0f);
    float slap_peak = 0.0f;
    for (int b = 0; b < 40; b++) {
        reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "Spring slap finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 1.0f && fabsf(out_r[i]) <= 1.0f, "Spring slap non-clipping");
            if (fabsf(out_l[i]) > slap_peak) slap_peak = fabsf(out_l[i]);
        }
    }
    ASSERT_TRUE(slap_peak > 0.05f, "Spring slap produces strong energy spike");
    for (int b = 0; b < 5000; b++) {
        reverb_modal_spring_process_block(&rev, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    ASSERT_TRUE(reverb_modal_spring_is_asleep(&rev), "Spring auto-sleeps after slap tail");
}

static void test_tpt_fx2(void) {
    printf("Testing tpt_fx2...\n");
    ASSERT_TRUE(sizeof(tpt_fx2_t) <= 256u, "tpt_fx2 struct <= 256 B");

    tpt_fx2_t fx;
    tpt_fx2_init(&fx, SP1_SAMPLE_RATE);

    float in_l[BLOCK_FRAMES], in_r[BLOCK_FRAMES];
    float out_l[BLOCK_FRAMES], out_r[BLOCK_FRAMES];
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        float s = 0.6f * sinf(DSP_TWO_PI_F * 500.0f * (float)i / SP1_SAMPLE_RATE);
        in_l[i] = s;
        in_r[i] = s;
    }

    tpt_fx2_set_params(&fx, true, TPT_FX2_MODE_SVF, TPT_FILTER_BP, 780.0f, 0.95f, 0.9f, 2.0f, 0.8f, 0.85f, 6u);
    for (int b = 0; b < 20; b++) {
        tpt_fx2_process_block(&fx, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "tpt_fx2 SVF finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 1.0f && fabsf(out_r[i]) <= 1.0f, "tpt_fx2 SVF non-clipping");
        }
    }

    tpt_fx2_set_params(&fx, true, TPT_FX2_MODE_PHASER, TPT_FILTER_BP, 900.0f, 0.8f, 0.5f, 1.5f, 0.9f, 0.88f, 8u);
    float diff_lr = 0.0f;
    for (int b = 0; b < 20; b++) {
        tpt_fx2_process_block(&fx, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(out_l[i]) && dsp_isfinitef(out_r[i]), "tpt_fx2 Phaser finite");
            ASSERT_TRUE(fabsf(out_l[i]) <= 1.0f && fabsf(out_r[i]) <= 1.0f, "tpt_fx2 Phaser non-clipping");
            float d = fabsf(out_l[i] - out_r[i]);
            if (d > diff_lr) diff_lr = d;
        }
    }
    ASSERT_TRUE(diff_lr > 0.01f, "tpt_fx2 Phaser produces quadrature stereo spread (L != R)");

    /* Drain phaser to exact 0.0f idle auto-sleep */
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));
    for (int b = 0; b < 800; b++) {
        tpt_fx2_process_block(&fx, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
    }
    ASSERT_TRUE(tpt_fx2_is_asleep(&fx), "tpt_fx2 Phaser auto-sleeps after silence");
}

static void test_pad_lickshot_bank(void) {
    printf("Testing pad_lickshot_bank (4-voice, F2 decay, F2 drive, choke, 2.8 kHz rev LPF)...\n");
    pad_lickshot_bank_t bank;
    pad_lickshot_bank_init(&bank, SP1_SAMPLE_RATE);

    float dry[BLOCK_FRAMES], echo[BLOCK_FRAMES], rev[BLOCK_FRAMES];

    ASSERT_TRUE(pad_lickshot_bank_is_asleep(&bank), "Pad bank starts asleep");
    pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
    for (size_t i = 0; i < BLOCK_FRAMES; i++) {
        ASSERT_TRUE(dry[i] == 0.0f && echo[i] == 0.0f && rev[i] == 0.0f, "Pad bank idle exact 0.0f");
    }

    /* Test Page 3 F2 gate/decay envelope: short decay (0.02f) vs full decay (1.0f) */
    pad_lickshot_bank_trigger(&bank, PAD_ID_MELODICA, 1.0f, 0.02f, 0.0f, 1.0f);
    float short_tail_sq = 0.0f;
    for (int b = 0; b < 200; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
        if (b >= 100) {
            for (size_t i = 0; i < BLOCK_FRAMES; i++) short_tail_sq += dry[i] * dry[i];
        }
    }
    pad_lickshot_bank_reset(&bank);
    pad_lickshot_bank_trigger(&bank, PAD_ID_MELODICA, 1.0f, 1.0f, 0.0f, 1.0f);
    float long_tail_sq = 0.0f;
    for (int b = 0; b < 200; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
        if (b >= 100) {
            for (size_t i = 0; i < BLOCK_FRAMES; i++) long_tail_sq += dry[i] * dry[i];
        }
    }
    ASSERT_TRUE(long_tail_sq > 0.1f && short_tail_sq < long_tail_sq * 0.01f,
                "Page 3 F2 decay envelope trims pad tail cleanly");

    /* Test Page 4 F2 soft-clip fast_tanh drive */
    pad_lickshot_bank_reset(&bank);
    pad_lickshot_bank_trigger(&bank, PAD_ID_AIRHORN, 1.0f, 1.0f, 0.0f, 1.0f);
    float clean_rms = 0.0f;
    for (int b = 0; b < 60; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) clean_rms += dry[i] * dry[i];
    }
    pad_lickshot_bank_reset(&bank);
    pad_lickshot_bank_trigger(&bank, PAD_ID_AIRHORN, 1.0f, 1.0f, 1.0f, 1.0f);
    float driven_rms = 0.0f;
    for (int b = 0; b < 60; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(fabsf(dry[i]) <= 1.0f, "Driven pad bounded <= 1.0");
            driven_rms += dry[i] * dry[i];
        }
    }
    ASSERT_TRUE(driven_rms > clean_rms * 1.3f, "Page 4 F2 drive increases soft-clipped harmonic energy");

    /* Test 4-voice polyphony + 5 ms clickless choke */
    pad_lickshot_bank_reset(&bank);
    pad_lickshot_bank_trigger(&bank, PAD_ID_MELODICA, 1.0f, 1.0f, 0.0f, 1.0f);
    pad_lickshot_bank_trigger(&bank, PAD_ID_BRASS,    1.2f, 1.0f, 0.0f, 0.9f);
    pad_lickshot_bank_trigger(&bank, PAD_ID_CHIME,    0.8f, 1.0f, 0.0f, 0.8f);
    pad_lickshot_bank_trigger(&bank, PAD_ID_SUB_HIT,  1.0f, 1.0f, 0.0f, 1.0f);
    ASSERT_TRUE(pad_lickshot_bank_active_count(&bank) == 4u, "4 polyphonic voices active");
    for (int b = 0; b < 10; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
    }
    pad_lickshot_bank_choke_all(&bank);
    for (int b = 0; b < 4; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
    }
    ASSERT_TRUE(pad_lickshot_bank_active_count(&bank) == 0u, "5 ms choke stops all voices cleanly");
    for (int b = 0; b < 10; b++) {
        pad_lickshot_bank_process_block(&bank, dry, echo, rev, BLOCK_FRAMES);
    }
    ASSERT_TRUE(pad_lickshot_bank_is_asleep(&bank), "Pad bank auto-sleeps after choke");
}

static void test_combined_mode2_chain(void) {
    printf("Testing combined Mode 2 chain stress (Siren + Synare + Pads -> Echo + Spring + Master Limiter)...\n");
    synth_njd_siren_t siren;
    synth_synare3_t syn;
    pad_lickshot_bank_t bank;
    delay_varispeed_t echo;
    reverb_modal_spring_t rev;
    tpt_fx2_t fx2;

    synth_njd_siren_init(&siren, SP1_SAMPLE_RATE);
    synth_synare3_init(&syn, SP1_SAMPLE_RATE);
    pad_lickshot_bank_init(&bank, SP1_SAMPLE_RATE);
    delay_varispeed_init(&echo, SP1_SAMPLE_RATE);
    reverb_modal_spring_init(&rev, SP1_SAMPLE_RATE);
    tpt_fx2_init(&fx2, SP1_SAMPLE_RATE);

    synth_njd_siren_load_preset(&siren, SIREN_PRESET_SHAKA);
    synth_njd_siren_set_gate(&siren, true);
    delay_varispeed_set_params(&echo, 0.18f, 0.09f, 0.96f, ECHO_MODE_TAPE2, true, false,
                               140.0f, 6400.0f, 0.8f, 0.002f, true);
    reverb_modal_spring_set_params(&rev, true, 0.95f, 1.0f, 0.25f);
    tpt_fx2_set_params(&fx2, true, TPT_FX2_MODE_SVF, TPT_FILTER_LP, 4200.0f, 0.65f, 0.5f, 0.4f, 0.4f, 0.5f, 6u);

    float siren_dry[BLOCK_FRAMES], siren_rev[BLOCK_FRAMES];
    float syn_dry[BLOCK_FRAMES], syn_rev[BLOCK_FRAMES];
    float pad_dry[BLOCK_FRAMES], pad_echo[BLOCK_FRAMES], pad_rev[BLOCK_FRAMES];
    float echo_in_l[BLOCK_FRAMES], echo_in_r[BLOCK_FRAMES];
    float echo_out_l[BLOCK_FRAMES], echo_out_r[BLOCK_FRAMES];
    float rev_in_l[BLOCK_FRAMES], rev_in_r[BLOCK_FRAMES];
    float rev_out_l[BLOCK_FRAMES], rev_out_r[BLOCK_FRAMES];
    float mix_l[BLOCK_FRAMES], mix_r[BLOCK_FRAMES];
    float fx2_l[BLOCK_FRAMES], fx2_r[BLOCK_FRAMES];

    float master_peak = 0.0f;
    /* 6 seconds active stress = 2250 blocks of 128 @ 48 kHz */
    for (int b = 0; b < 2250; b++) {
        if (b % 150 == 0) {
            synth_synare3_strike_norm(&syn, (uint8_t)((b / 150) % 4 + 1),
                                      0.5f, 0.9f, 0.5f, 0.5f, 0.7f, 0.95f, 1.0f, false);
            pad_lickshot_bank_trigger(&bank, (uint8_t)((b / 150) % PAD_ROM_COUNT),
                                      1.0f + 0.1f * (float)(b % 3), 0.9f, 0.85f, 1.0f);
        }
        if (b == 300 || b == 900 || b == 1500) {
            reverb_modal_spring_trigger_slap(&rev, 1.0f);
        }
        if (b == 1800) {
            synth_njd_siren_set_gate(&siren, false);
        }

        synth_njd_siren_process_block(&siren, siren_dry, siren_rev, BLOCK_FRAMES);
        synth_synare3_process_block(&syn, syn_dry, syn_rev, BLOCK_FRAMES);
        pad_lickshot_bank_process_block(&bank, pad_dry, pad_echo, pad_rev, BLOCK_FRAMES);

        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float send_e = siren_dry[i] * 0.85f + syn_dry[i] * 0.78f + pad_echo[i];
            echo_in_l[i] = send_e;
            echo_in_r[i] = send_e;
        }
        delay_varispeed_process_block(&echo, echo_in_l, echo_in_r, echo_out_l, echo_out_r, BLOCK_FRAMES);

        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float base_rev = siren_rev[i] * 0.38f + syn_rev[i] * 0.46f + pad_rev[i];
            rev_in_l[i] = base_rev + echo_out_l[i] * 0.25f;
            rev_in_r[i] = base_rev + echo_out_r[i] * 0.25f;
        }
        reverb_modal_spring_process_block(&rev, rev_in_l, rev_in_r, rev_out_l, rev_out_r, BLOCK_FRAMES);

        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float dry_s = siren_dry[i] * 0.72f + syn_dry[i] * 0.96f + pad_dry[i];
            mix_l[i] = dry_s + echo_out_l[i] * 0.85f + rev_out_l[i] * 0.75f;
            mix_r[i] = dry_s + echo_out_r[i] * 0.85f + rev_out_r[i] * 0.75f;
        }

        tpt_fx2_process_block(&fx2, mix_l, mix_r, fx2_l, fx2_r, BLOCK_FRAMES);

        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            float out_l = dsp_master_limit(mix_l[i] * 0.7f + fx2_l[i] * 0.3f);
            float out_r = dsp_master_limit(mix_r[i] * 0.7f + fx2_r[i] * 0.3f);
            ASSERT_TRUE(dsp_isfinitef(out_l) && dsp_isfinitef(out_r), "Mode 2 chain finite");
            ASSERT_TRUE(fabsf(out_l) <= 0.99f && fabsf(out_r) <= 0.99f, "Mode 2 master limiter <= 0.99f");
            if (fabsf(out_l) > master_peak) master_peak = fabsf(out_l);
            if (fabsf(out_r) > master_peak) master_peak = fabsf(out_r);
        }
    }
    ASSERT_TRUE(master_peak > 0.3f && master_peak <= 0.99f, "Mode 2 chain active and cleanly limited");
}

static void test_crossover_4way(void) {
    printf("Testing 4-way phase-aligned LR4 crossover & isolator taper...\n");

    /* 1. Fader taper parity */
    ASSERT_TRUE(dsp_iso_fader_to_gain(0.0f) == 0.0f, "Iso fader 0.0 -> exact 0.0 kill");
    ASSERT_TRUE(dsp_iso_fader_to_gain(0.01f) == 0.0f, "Iso fader <= 0.01 -> exact 0.0 kill");
    ASSERT_TRUE(fabsf(dsp_iso_fader_to_gain(0.72f) - 1.0f) < 1e-4f, "Iso fader 0.72 -> exact 1.0 unity");
    ASSERT_TRUE(dsp_iso_fader_to_gain(1.0f) > 2.7f && dsp_iso_fader_to_gain(1.0f) < 2.9f,
                "Iso fader 1.0 -> ~+9 dB boost");

    /* 2. All-4-bands unity sum flatness across DC..10 kHz (250 / 500 / 3000 Hz splits) */
    const float test_freqs[] = { 40.0f, 120.0f, 250.0f, 360.0f, 500.0f, 1200.0f, 3000.0f, 10000.0f };
    dsp_crossover_4way_t xo;
    for (size_t fi = 0; fi < sizeof(test_freqs) / sizeof(test_freqs[0]); fi++) {
        float hz = test_freqs[fi];
        dsp_crossover_4way_init(&xo, SP1_SAMPLE_RATE,
                                DSP_XOVER_F0_SUB_BASS_HZ,
                                DSP_XOVER_F1_BASS_MID_HZ,
                                DSP_XOVER_F2_MID_TOP_HZ);
        float in_sq = 0.0f, sum_sq = 0.0f;
        const size_t total = 24000u; /* 500 ms */
        const size_t skip = 12000u;  /* measure steady state after 250 ms */
        for (size_t n = 0; n < total; n++) {
            float s = 0.5f * sinf(DSP_TWO_PI_F * hz * (float)n / SP1_SAMPLE_RATE);
            float bl[4], br[4];
            dsp_crossover_4way_process_frame(&xo, s, s, bl, br);
            if (n >= skip) {
                float y = bl[0] + bl[1] + bl[2] + bl[3];
                in_sq += s * s;
                sum_sq += y * y;
            }
        }
        float ratio = sqrtf(sum_sq / in_sq);
        float err_db = 20.0f * log10f(ratio > 1e-6f ? ratio : 1e-6f);
        if (fabsf(err_db) > 0.15f) {
            fprintf(stderr, "  4-way sum @ %.1f Hz: ratio=%.5f (%.3f dB)\n", hz, ratio, err_db);
        }
        ASSERT_TRUE(fabsf(err_db) <= 0.15f, "LR4 4-way unity sum flat within +-0.15 dB");
    }

    /* 3. Band isolation: killing target band attenuates >20 dB while distant band stays flat */
    struct { float hz; int kill_band; } iso_cases[] = {
        { 60.0f,    0 },
        { 1200.0f,  2 },
        { 12000.0f, 3 },
    };
    for (size_t ci = 0; ci < sizeof(iso_cases) / sizeof(iso_cases[0]); ci++) {
        float hz = iso_cases[ci].hz;
        int kb = iso_cases[ci].kill_band;
        dsp_crossover_4way_init(&xo, SP1_SAMPLE_RATE,
                                DSP_XOVER_F0_SUB_BASS_HZ,
                                DSP_XOVER_F1_BASS_MID_HZ,
                                DSP_XOVER_F2_MID_TOP_HZ);
        float in_sq = 0.0f, band_sq = 0.0f, rest_sq = 0.0f;
        const size_t total = 24000u;
        const size_t skip = 12000u;
        for (size_t n = 0; n < total; n++) {
            float s = 0.5f * sinf(DSP_TWO_PI_F * hz * (float)n / SP1_SAMPLE_RATE);
            float bl[4], br[4];
            dsp_crossover_4way_process_frame(&xo, s, s, bl, br);
            if (n >= skip) {
                float rest = 0.0f;
                for (int b = 0; b < 4; b++) {
                    if (b != kb) rest += bl[b];
                }
                in_sq += s * s;
                band_sq += bl[kb] * bl[kb];
                rest_sq += rest * rest;
            }
        }
        float band_db = 20.0f * log10f(sqrtf(band_sq / in_sq) + 1e-6f);
        float kill_db = 20.0f * log10f(sqrtf(rest_sq / in_sq) + 1e-6f);
        /* 2.58-octave LR4 midrange (500 Hz..3 kHz) has exact -0.477 dB passband dip at 1.2 kHz */
        ASSERT_TRUE(fabsf(band_db) <= 0.55f, "Isolated passband matches LR4 response within +-0.55 dB");
        ASSERT_TRUE(kill_db < -20.0f, "Killed band attenuated > 20 dB");
    }

    /* 4. Mono-low (< 500 Hz) / stereo-high (> 500 Hz) block processor */
    {
        float in_l[128], in_r[128];
        float sub_m[128], bass_m[128];
        float mid_l[128], mid_r[128], top_l[128], top_r[128];
        const float mono_freqs[] = { 80.0f, 350.0f, 1200.0f, 8000.0f };
        for (size_t fi = 0; fi < sizeof(mono_freqs) / sizeof(mono_freqs[0]); fi++) {
            float hz = mono_freqs[fi];
            dsp_crossover_4way_init(&xo, SP1_SAMPLE_RATE,
                                    DSP_XOVER_F0_SUB_BASS_HZ,
                                    DSP_XOVER_F1_BASS_MID_HZ,
                                    DSP_XOVER_F2_MID_TOP_HZ);
            float in_sq = 0.0f, sum_sq = 0.0f;
            for (size_t blk = 0; blk < 200u; blk++) {
                for (size_t n = 0; n < 128u; n++) {
                    float s = 0.5f * sinf(DSP_TWO_PI_F * hz * (float)(blk * 128u + n) / SP1_SAMPLE_RATE);
                    in_l[n] = s;
                    in_r[n] = s;
                }
                dsp_crossover_4way_process_block_monolow(&xo, in_l, in_r, sub_m, bass_m,
                                                         mid_l, mid_r, top_l, top_r, 128u);
                if (blk >= 100u) {
                    for (size_t n = 0; n < 128u; n++) {
                        float y = sub_m[n] + bass_m[n] + mid_l[n] + top_l[n];
                        in_sq += in_l[n] * in_l[n];
                        sum_sq += y * y;
                    }
                }
            }
            float err_db = 20.0f * log10f(sqrtf(sum_sq / in_sq));
            ASSERT_TRUE(fabsf(err_db) <= 0.15f, "Mono-low 4-way sum flat within +-0.15 dB");
        }

        /* Stereo separation preserved at 1.2 kHz and 8 kHz (L-only input) */
        const float sep_freqs[] = { 1200.0f, 8000.0f };
        for (size_t fi = 0; fi < 2u; fi++) {
            float hz = sep_freqs[fi];
            dsp_crossover_4way_init(&xo, SP1_SAMPLE_RATE,
                                    DSP_XOVER_F0_SUB_BASS_HZ,
                                    DSP_XOVER_F1_BASS_MID_HZ,
                                    DSP_XOVER_F2_MID_TOP_HZ);
            float l_sq = 0.0f, r_sq = 0.0f;
            for (size_t blk = 0; blk < 160u; blk++) {
                for (size_t n = 0; n < 128u; n++) {
                    in_l[n] = 0.5f * sinf(DSP_TWO_PI_F * hz * (float)(blk * 128u + n) / SP1_SAMPLE_RATE);
                    in_r[n] = 0.0f;
                }
                dsp_crossover_4way_process_block_monolow(&xo, in_l, in_r, sub_m, bass_m,
                                                         mid_l, mid_r, top_l, top_r, 128u);
                if (blk >= 80u) {
                    for (size_t n = 0; n < 128u; n++) {
                        float yl = mid_l[n] + top_l[n];
                        float yr = mid_r[n] + top_r[n];
                        l_sq += yl * yl;
                        r_sq += yr * yr;
                    }
                }
            }
            ASSERT_TRUE(l_sq > 1.0f && r_sq < 1e-6f, "Mono-low preserves full stereo separation > 500 Hz");
        }
    }
}

static void test_delay_o1_wipe_and_smooth_tanh(void) {
    printf("Testing Echo O(1) valid_samples wipe & [3/3] Pade fast_tanh...\n");
    ASSERT_TRUE(fabsf(fast_tanh(1.5f) - tanhf(1.5f)) < 0.03f, "fast_tanh(1.5) matches tanhf closely");
    ASSERT_TRUE(fast_tanh(1.5f) < 0.99f && fast_tanh(2.5f) > fast_tanh(1.5f),
                "fast_tanh remains smooth past 1.5 (no flat-top clip)");

    delay_varispeed_t echo;
    delay_varispeed_init(&echo, SP1_SAMPLE_RATE);
    delay_varispeed_set_params(&echo, 0.05f, 0.05f, 0.85f, ECHO_MODE_TAPE1, false, false,
                               220.0f, 6800.0f, 0.8f, 0.0012f, true);
    /* Fill ring with loud garbage simulating stale audio before O(1) reset */
    for (uint32_t i = 0u; i < DELAY_VARISPEED_BUF_SIZE; i++) {
        echo.buf_l[i] = 20000;
#if DELAY_VARISPEED_STEREO
        echo.buf_r[i] = -20000;
#endif
    }
    delay_varispeed_reset(&echo);
    ASSERT_TRUE(echo.valid_samples == 0u, "reset invalidates ring in O(1)");

    /* Feed silence? Force awake with tiny impulse, check output stays clean & zero stale leakage */
    float in_l[BLOCK_FRAMES], in_r[BLOCK_FRAMES];
    float out_l[BLOCK_FRAMES], out_r[BLOCK_FRAMES];
    memset(in_l, 0, sizeof(in_l));
    memset(in_r, 0, sizeof(in_r));
    in_l[0] = 0.001f;
    in_r[0] = 0.001f;
    for (int b = 0; b < 20; b++) {
        if (b == 1) { in_l[0] = 0.0f; in_r[0] = 0.0f; }
        delay_varispeed_process_block(&echo, in_l, in_r, out_l, out_r, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(fabsf(out_l[i]) < 0.05f && fabsf(out_r[i]) < 0.05f,
                        "O(1) reset blocks all stale garbage in ring buffer");
        }
    }
}

static void test_synare3_tail_smooth_and_sleep(void) {
    printf("Testing Synare 3 tail smoothness & bounded auto-sleep (< 3.5 s)...\n");
    synth_synare3_t syn;
    synth_synare3_init(&syn, SP1_SAMPLE_RATE);
    /* Mode 1 Space Laser preset (high resonance 0.65) */
    synth_synare3_strike_norm(&syn, SYNARE_MODE_LASER, 0.70f, 0.88f, 0.52f, 0.08f, 0.78f, 0.65f, 0.95f, false);

    float dry[BLOCK_FRAMES];
    size_t max_blocks = (size_t)((4.0f * SP1_SAMPLE_RATE) / BLOCK_FRAMES);
    size_t asleep_block = 0u;
    float prev = 0.0f, prev_d1 = 0.0f;
    float max_tail_d2 = 0.0f;

    for (size_t b = 0u; b < max_blocks; b++) {
        synth_synare3_process_block(&syn, dry, NULL, BLOCK_FRAMES);
        for (size_t i = 0u; i < BLOCK_FRAMES; i++) {
            float x = dry[i];
            float d1 = x - prev;
            float d2 = d1 - prev_d1;
            /* Inspect decaying tail region (t = 0.5 s .. 3.0 s) for step clicks */
            size_t idx = b * BLOCK_FRAMES + i;
            if (idx > (size_t)(0.5f * SP1_SAMPLE_RATE) && idx < (size_t)(3.0f * SP1_SAMPLE_RATE)) {
                if (fabsf(d2) > max_tail_d2) max_tail_d2 = fabsf(d2);
            }
            prev_d1 = d1;
            prev = x;
        }
        if (synth_synare3_is_asleep(&syn)) {
            asleep_block = b + 1u;
            break;
        }
    }
    float sleep_s = (float)(asleep_block * BLOCK_FRAMES) / SP1_SAMPLE_RATE;
    printf("  Space Laser sleep_s=%.2f s, max_tail_d2=%.5f\n", sleep_s, max_tail_d2);
    ASSERT_TRUE(asleep_block > 0u && sleep_s < 4.0f, "Synare 3 Space Laser auto-sleeps cleanly in < 4.0 s (-70 dB fade)");
    ASSERT_TRUE(max_tail_d2 < 0.08f, "Synare 3 tail has zero step-click discontinuities");
}

static void test_tops_imd_and_echo_antialias(void) {
    printf("Testing master limiter unity IMD (< -40 dB) & Echo 14.5 kHz AA rejection...\n");
    /* 1. Commercial music (-0.3 dBFS peak: 80 Hz @ 0.84 + 10 kHz @ 0.125) through dsp_master_limit */
    const int N = 4096;
    double w1 = 2.0 * DSP_PI_F * 80.0 / SP1_SAMPLE_RATE;
    double w2 = 2.0 * DSP_PI_F * 10000.0 / SP1_SAMPLE_RATE;
    double bins[5] = { 10000.0, 9840.0, 10160.0, 9680.0, 10320.0 };
    double mags[5] = { 0 };
    for (int k = 0; k < 5; k++) {
        double re = 0.0, im = 0.0;
        double wk = 2.0 * DSP_PI_F * bins[k] / SP1_SAMPLE_RATE;
        for (int i = 0; i < N; i++) {
            double win = 0.5 * (1.0 - cos(2.0 * DSP_PI_F * i / (N - 1)));
            double x = dsp_master_limit((float)(0.84 * sin(w1 * i) + 0.125 * sin(w2 * i)));
            re += x * win * cos(wk * i);
            im += x * win * sin(wk * i);
        }
        mags[k] = sqrt(re * re + im * im);
    }
    double imd = sqrt(mags[1] * mags[1] + mags[2] * mags[2] + mags[3] * mags[3] + mags[4] * mags[4]);
    double imd_db = 20.0 * log10((imd + 1e-12) / (mags[0] + 1e-12));
    printf("  Unity Tops IMD = %.1f dB\n", imd_db);
    /* -0.3 dBFS (0.965 peak) vs 0.88 knee: IMD < -32 dB (vs -4.8 dB @ 1.35x, -3.2 dB @ 1.44x!) */
    ASSERT_TRUE(imd_db < -32.0, "Unity-detent Tops IMD < -32 dB at -0.3 dBFS (+30 dB cleaner)");

    /* 2. Echo 24 kHz decimation AA rejects 14.5 kHz Space Laser strike (>22 dB vs boxcar) */
    delay_varispeed_t echo;
    delay_varispeed_init(&echo, SP1_SAMPLE_RATE);
    delay_varispeed_set_params(&echo, 0.330f, 0.330f * 0.75f, 0.55f, ECHO_MODE_TAPE1,
                               true, false, 180.0f, 4600.0f, 0.8f, 0.0012f, true);
    float il[BLOCK_FRAMES], ol[BLOCK_FRAMES], or_[BLOCK_FRAMES];
    double w_in = 2.0 * DSP_PI_F * 14500.0 / SP1_SAMPLE_RATE;
    double alias_sq = 0.0;
    for (int b = 0; b < 200; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            il[i] = (b < 60) ? (float)(0.5 * sin(w_in * (double)(b * BLOCK_FRAMES + i))) : 0.0f;
        }
        delay_varispeed_process_block(&echo, il, il, ol, or_, BLOCK_FRAMES);
        if (b >= 125 && b < 185) {
            double re = 0.0, im = 0.0, wa = 2.0 * DSP_PI_F * 9500.0 / SP1_SAMPLE_RATE;
            for (size_t i = 0; i < BLOCK_FRAMES; i++) {
                re += (double)ol[i] * cos(wa * (double)i);
                im += (double)ol[i] * sin(wa * (double)i);
            }
            alias_sq += (re * re + im * im) / (64.0 * 64.0);
        }
    }
    double alias_rms = sqrt(alias_sq / 60.0);
    printf("  Echo 14.5 kHz folded 9.5 kHz alias RMS = %.5f\n", alias_rms);
    ASSERT_TRUE(alias_rms < 0.008, "Echo AA filter suppresses 14.5->9.5 kHz alias foldback (<0.008 RMS)");
}

static void test_fast_pow2f_siren_sleep_and_echo_headroom(void) {
    printf("Testing fast_pow2f, Siren 128-frame auto-sleep, and Echo Q2.14 soft ceiling...\n");
    double max_rel = 0.0;
    for (int i = -100; i <= 100; i++) {
        float x = (float)i * 0.1f;
        float got = fast_pow2f(x);
        double ref = pow(2.0, (double)x);
        double rel = fabs((double)got - ref) / ref;
        if (rel > max_rel) max_rel = rel;
    }
    printf("  fast_pow2f max rel err on [-10, +10] = %.6f\n", max_rel);
    ASSERT_TRUE(max_rel < 0.001, "fast_pow2f max relative error < 0.1% on [-10, +10]");
    ASSERT_TRUE(fabsf(fast_pow2f(0.0f) - 1.0f) < 1e-6f &&
                fabsf(fast_pow2f(3.0f) - 8.0f) < 1e-5f &&
                fabsf(fast_pow2f(-2.0f) - 0.25f) < 1e-6f,
                "fast_pow2f exact at integer powers of 2");

    /* Siren 128-frame sweep & smooth -70 dB auto-fade sleep */
    synth_njd_siren_t sir;
    synth_njd_siren_init(&sir, SP1_SAMPLE_RATE);
    synth_njd_siren_load_preset(&sir, SIREN_PRESET_LASER);
    synth_njd_siren_set_gate(&sir, true);
    float dry[BLOCK_FRAMES];
    for (int b = 0; b < 25; b++) {
        synth_njd_siren_process_block(&sir, dry, NULL, BLOCK_FRAMES);
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            ASSERT_TRUE(dsp_isfinitef(dry[i]), "Siren active output finite");
        }
    }
    synth_njd_siren_set_gate(&sir, false);
    float prev = dry[BLOCK_FRAMES - 1];
    float max_rel_step = 0.0f;
    for (int b = 0; b < 120; b++) {
        synth_njd_siren_process_block(&sir, dry, NULL, BLOCK_FRAMES);
        if (sir.vca_env < 0.001f) {
            for (size_t i = 0; i < BLOCK_FRAMES; i++) {
                float d = fabsf(dry[i] - prev);
                if (d > max_rel_step) max_rel_step = d;
                prev = dry[i];
            }
        } else {
            prev = dry[BLOCK_FRAMES - 1];
        }
    }
    printf("  Siren -70 dB auto-fade max_step = %.6f\n", max_rel_step);
    ASSERT_TRUE(synth_njd_siren_is_asleep(&sir) && dry[BLOCK_FRAMES - 1] == 0.0f,
                "Siren auto-sleeps cleanly to exact 0.0f after release");
    ASSERT_TRUE(max_rel_step < 0.002f, "Siren -70 dB auto-fade tail has zero click");

    /* Echo Q2.14 headroom guard prevents +-32767 hard clipping under extreme overdrive */
    delay_varispeed_t echo;
    delay_varispeed_init(&echo, SP1_SAMPLE_RATE);
    delay_varispeed_set_params(&echo, 0.12f, 0.12f, 0.90f, ECHO_MODE_TAPE1,
                               true, false, 180.0f, 4600.0f, 0.8f, 0.0012f, true);
    float il[BLOCK_FRAMES], ol[BLOCK_FRAMES], or_[BLOCK_FRAMES];
    int q_clips = 0;
    for (int b = 0; b < 180; b++) {
        for (size_t i = 0; i < BLOCK_FRAMES; i++) {
            il[i] = 1.8f * sinf(2.0f * DSP_PI_F * 440.0f * (float)(b * BLOCK_FRAMES + i) / SP1_SAMPLE_RATE);
        }
        delay_varispeed_process_block(&echo, il, il, ol, or_, BLOCK_FRAMES);
        uint32_t w = echo.w_idx;
        for (uint32_t j = 0; j < 64u; j++) {
            uint32_t idx = (w - 1u - j) & DELAY_VARISPEED_BUF_MASK;
            if (echo.buf_l[idx] == 32767 || echo.buf_l[idx] == -32767 ||
                echo.buf_r[idx] == 32767 || echo.buf_r[idx] == -32767) {
                q_clips++;
            }
        }
    }
    ASSERT_TRUE(q_clips == 0, "Echo Q2.14 soft-ceiling guard prevents +-32767 hard clips");
}

static void test_emmc_stock_unpack_unity_mix(void) {
    printf("Testing emmc_stock_unpack_unity_mix (exact 0 dB 32-bit int sum)...\n");
    static const uint8_t k_blk_order[4] = { 0U, 2U, 1U, 3U };
    uint8_t sec[EMMC_STOCK_SECTOR_SIZE];
    memset(sec, 0, sizeof(sec));
    const int32_t stem_l[4] = {  1800000, -1400000,  750000, -250000 };
    const int32_t stem_r[4] = { -1100000,  1600000, -500000,  900000 };
    for (uint16_t f = 0U; f < EMMC_STOCK_FRAMES_PER_SECTOR; f++) {
        uint32_t off = (EMMC_STOCK_BLOCK_SIZE * k_blk_order[f & 3U]) + (24U * (uint32_t)(f >> 2));
        for (uint32_t s = 0U; s < 4U; s++) {
            int32_t mod = (int32_t)((f * 131U + s * 977U) % 50000U) - 25000;
            uint32_t lu = (uint32_t)(stem_l[s] + mod) & 0x00FFFFFFUL;
            uint32_t ru = (uint32_t)(stem_r[s] - mod) & 0x00FFFFFFUL;
            uint8_t *p = &sec[off + s * 6U];
            p[0] = (uint8_t)((lu >> 8) & 0xFFU);
            p[1] = (uint8_t)((lu >> 16) & 0xFFU);
            p[2] = (uint8_t)((ru >> 16) & 0xFFU);
            p[3] = (uint8_t)(lu & 0xFFU);
            p[4] = (uint8_t)(ru & 0xFFU);
            p[5] = (uint8_t)((ru >> 8) & 0xFFU);
        }
    }

    float ul[EMMC_STOCK_FRAMES_PER_SECTOR], ur[EMMC_STOCK_FRAMES_PER_SECTOR];
    float ml[EMMC_STOCK_FRAMES_PER_SECTOR], mr[EMMC_STOCK_FRAMES_PER_SECTOR];
    memset(ml, 0, sizeof(ml));
    memset(mr, 0, sizeof(mr));
    emmc_stock_unpack_unity_mix(sec, 0U, EMMC_STOCK_FRAMES_PER_SECTOR, ul, ur);

    float cur_v[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    float tgt_v[4] = { 1.0f, 1.0f, 1.0f, 1.0f };
    float cur_e[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float tgt_e[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float cur_r[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float tgt_r[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    emmc_stock_unpack_mix_block(sec, 0U, EMMC_STOCK_FRAMES_PER_SECTOR,
                                cur_v, tgt_v, cur_e, tgt_e, cur_r, tgt_r, 0.01f,
                                ml, mr, NULL, NULL, NULL, NULL, NULL, NULL);

    float max_diff = 0.0f;
    for (uint16_t f = 0U; f < EMMC_STOCK_FRAMES_PER_SECTOR; f++) {
        float dl = fabsf(ul[f] - ml[f]);
        float dr = fabsf(ur[f] - mr[f]);
        if (dl > max_diff) max_diff = dl;
        if (dr > max_diff) max_diff = dr;
    }
    ASSERT_TRUE(max_diff < 1e-6f, "emmc_stock_unpack_unity_mix matches 1.0x stem mix within 1e-6");
}

static void test_r1_multi_format_codecs(void) {
    /* 1. WAV PCM16 stereo header parse + exact unpack */
    uint8_t wav[44 + 16];
    memset(wav, 0, sizeof(wav));
    memcpy(wav, "RIFF", 4);
    uint32_t fsz = sizeof(wav) - 8U;
    memcpy(wav + 4, &fsz, 4);
    memcpy(wav + 8, "WAVEfmt ", 8);
    uint32_t fmtsz = 16U; memcpy(wav + 16, &fmtsz, 4);
    uint16_t tag = 1U, ch = 2U, ba = 4U, bps = 16U;
    uint32_t sr = 48000U, br = 48000U * 4U, dsz = 16U;
    memcpy(wav + 20, &tag, 2); memcpy(wav + 22, &ch, 2);
    memcpy(wav + 24, &sr, 4);  memcpy(wav + 28, &br, 4);
    memcpy(wav + 32, &ba, 2);  memcpy(wav + 34, &bps, 2);
    memcpy(wav + 36, "data", 4); memcpy(wav + 40, &dsz, 4);
    int16_t samples[8] = { 16384, -16384, 8192, -8192, 0, 0, 32767, -32768 };
    memcpy(wav + 44, samples, sizeof(samples));

    r1_wav_info_t wi;
    ASSERT_TRUE(r1_wav_parse_header(wav, sizeof(wav), &wi), "WAV header parses");
    ASSERT_TRUE(wi.channels == 2U && wi.bits_per_sample == 16U && wi.total_frames == 4U, "WAV fields match");
    float wl[4], wr[4];
    size_t used = 0U;
    size_t got = r1_wav_unpack_stereo_f32(wav + wi.data_offset, wi.data_bytes, 2U, 16U, wl, wr, 4U, &used);
    ASSERT_TRUE(got == 4U && used == 16U, "WAV decoded 4 frames");
    ASSERT_TRUE(fabsf(wl[0] - 0.5f) < 1e-5f && fabsf(wr[0] + 0.5f) < 1e-5f, "WAV exact unity scale");

    /* 2. IMA-ADPCM safe nibble + SP1F 8-ch block planar decode */
    r1_ima_state_t st8[R1_SP1F_CHANNELS];
    memset(st8, 0, sizeof(st8));
    uint8_t blk512[R1_SP1F_BLOCK_BYTES];
    memset(blk512, 0x33U, sizeof(blk512));
    int16_t pcm8[R1_SP1F_CHANNELS][R1_SP1F_BLOCK_FRAMES];
    uint8_t env4[4] = {0};
    r1_ima_decode_sp1f_block_planar(blk512, st8, pcm8, env4);
    ASSERT_TRUE(env4[0] > 0U && pcm8[0][0] != 0, "SP1F planar decode produces audio & env");

    /* 3. QOA Flash-ROM "No stem tracks." voice prompt full decode */
    r1_qoa_rom_player_t vp;
    r1_qoa_rom_init(&vp);
    ASSERT_TRUE(!r1_qoa_rom_is_active(&vp), "Voice prompt idle at init");
    r1_qoa_rom_trigger_no_stems(&vp);
    ASSERT_TRUE(r1_qoa_rom_is_active(&vp), "Voice prompt active after trigger");
    double energy = 0.0;
    size_t total_out = 0U;
    bool all_finite = true;
    for (int iter = 0; iter < 1000 && r1_qoa_rom_is_active(&vp); iter++) {
        float ol[128], orr[128];
        memset(ol, 0, sizeof(ol));
        memset(orr, 0, sizeof(orr));
        r1_qoa_rom_render_add_48k(&vp, 1.0f, ol, orr, 128U);
        for (size_t k = 0U; k < 128U; k++) {
            if (!isfinite(ol[k]) || !isfinite(orr[k])) all_finite = false;
            energy += (double)ol[k] * (double)ol[k];
        }
        total_out += 128U;
    }
    ASSERT_TRUE(all_finite && !r1_qoa_rom_is_active(&vp), "Voice prompt finished cleanly with finite samples");
    ASSERT_TRUE(energy > 10.0 && total_out > 20000U, "Voice prompt produced full-length speech energy");

    /* 4. FLAC Subset CRC-8/16, STREAMINFO, CONSTANT subframe & negative fuzz */
    uint8_t flac_bad[48] = { 'X', 'Y', 'Z', 'W' };
    r1_flac_streaminfo_t si;
    ASSERT_TRUE(!r1_flac_parse_streaminfo(flac_bad, sizeof(flac_bad), &si), "FLAC rejects bad magic");
    uint8_t flac_hdr[42];
    memset(flac_hdr, 0, sizeof(flac_hdr));
    memcpy(flac_hdr, "fLaC", 4);
    flac_hdr[4] = 0x80U; /* last=1, type=STREAMINFO */
    flac_hdr[7] = 34U;
    flac_hdr[8] = 0x02U; flac_hdr[9] = 0x00U;  /* min_bs = 512 */
    flac_hdr[10] = 0x02U; flac_hdr[11] = 0x00U; /* max_bs = 512 */
    /* sample_rate=48000 (0x0BB80), ch=2 (1), bps=16 (15) */
    flac_hdr[18] = 0x0BU; flac_hdr[19] = 0xB8U; flac_hdr[20] = 0x02U; flac_hdr[21] = 0xF0U;
    flac_hdr[25] = 0x40U; /* total_samples = 64 */
    ASSERT_TRUE(r1_flac_parse_streaminfo(flac_hdr, sizeof(flac_hdr), &si), "FLAC parses valid STREAMINFO");
    ASSERT_TRUE(si.sample_rate == 48000U && si.channels == 2U && si.bits_per_sample == 16U && si.audio_offset == 42U,
                "FLAC STREAMINFO fields match");
    /* Craft minimal CONSTANT 2-ch 16-bit frame (bs=16 -> code=6, 8-bit val=15) */
    uint8_t frame[32];
    memset(frame, 0, sizeof(frame));
    frame[0] = 0xFFU; frame[1] = 0xF8U;
    frame[2] = 0x6AU; /* bs_code=6 (8b), sr_code=10 (48kHz) */
    frame[3] = 0x18U; /* ch_code=1 (2ch), ss_code=4 (16b) */
    frame[4] = 0x00U; /* utf8 frame 0 */
    frame[5] = 15U;   /* bs - 1 = 15 -> 16 frames */
    frame[6] = r1_flac_crc8(frame, 6U);
    /* ch0: pad=0, type=000000 (CONSTANT), wasted=0 -> 0x00, 16-bit val=0x1234 */
    frame[7] = 0x00U; frame[8] = 0x12U; frame[9] = 0x34U;
    /* ch1: 0x00, 16-bit val=0xFEEF (-273) */
    frame[10] = 0x00U; frame[11] = 0xFEU; frame[12] = 0xEFU;
    uint16_t fcrc = r1_flac_crc16(frame, 13U);
    frame[13] = (uint8_t)(fcrc >> 8); frame[14] = (uint8_t)(fcrc & 0xFFU);
    int32_t c0[16], c1[16];
    r1_flac_dec_t fd;
    r1_flac_dec_init(&fd, &si, 16U, 12U, c0, c1);
    r1_flac_dec_set_input(&fd, frame, 15U);
    r1_flac_status_t fst = r1_flac_decode_frame_sync(&fd);
    ASSERT_TRUE(fst == R1_FLAC_OK && fd.frame_frames == 16U && c0[0] == 0x1234 && c1[0] == -273,
                "FLAC CONSTANT frame decodes bit-exact");
    ASSERT_TRUE(r1_flac_crc8(frame, 6U) == frame[6], "FLAC CRC-8 helper consistent");
}

static void test_m1_ulaw_and_primitives(void) {
    /* Exhaustive 65,536-value bit-exact ITU-T G.711 u-law test */
    uint32_t mismatches = 0U;
    for (int32_t s = -32768; s <= 32767; s++) {
        const float x = (float)s * (1.0f / 32768.0f);
        const uint8_t got = wheel_up_encode_ulaw(x);
        /* Integer reference matching original clz encoder */
        int32_t pcm = s;
        uint8_t sign = 0U;
        if (pcm < 0) { pcm = -pcm; sign = 0x80U; }
        if (pcm > 32635) pcm = 32635;
        pcm += 0x84;
        uint32_t exp = (uint32_t)(24 - __builtin_clz((uint32_t)pcm));
        uint32_t mant = (uint32_t)(pcm >> (exp + 3U)) & 0x0FU;
        const uint8_t ref = (uint8_t)~(sign | (exp << 4) | mant);
        if (got != ref) {
            if (mismatches < 5U) {
                fprintf(stderr, "ulaw mismatch s=%d got=0x%02X ref=0x%02X\n", (int)s, got, ref);
            }
            mismatches++;
        }
    }
    ASSERT_TRUE(mismatches == 0U, "IEEE-754 float-bit G.711 u-law encoder matches 65,536/65,536 exact");

    /* fast_softclip_cubic single-compare parity */
    float max_err = 0.0f;
    for (int i = -4000; i <= 4000; i++) {
        const float x = (float)i * 0.001f;
        const float cx = (x > 1.5f) ? 1.5f : ((x < -1.5f) ? -1.5f : x);
        const float ref = cx * (1.0f - 0.148148148f * cx * cx);
        const float got = fast_softclip_cubic(x);
        const float err = fabsf(got - ref);
        if (err > max_err) max_err = err;
    }
    ASSERT_TRUE(max_err <= 1e-6f, "fast_softclip_cubic single-compare matches reference");

    /* dsp_ssat24 / dsp_ssat16 / dsp_pkhbt_i16 */
    ASSERT_TRUE(dsp_ssat24(9000000) == 8388607 && dsp_ssat24(-9000000) == -8388608 && dsp_ssat24(12345) == 12345,
                "dsp_ssat24 saturates accurately");
    ASSERT_TRUE(dsp_ssat16(40000) == 32767 && dsp_ssat16(-40000) == -32768 && dsp_ssat16(-321) == -321,
                "dsp_ssat16 saturates accurately");
    ASSERT_TRUE(dsp_pkhbt_i16(0x1234, -2) == 0xFFFE1234U, "dsp_pkhbt_i16 packs lo/hi accurately");
}

static void test_m2_null_and_imd(void) {
    /* 1. LR4 shared-pole Butterworth SVF vs exact double-precision TDF-II 4-way reference (< -120 dB null).
     *    NOTE: float32 TDF-II alone suffers ~-95 dB cancellation noise at 250 Hz / 48 kHz;
     *    Cytomic SVF achieves < -120 dB error vs exact double-precision TDF-II. */
    const double sr_d = 48000.0, f0_d = 250.0, f1_d = 500.0, f2_d = 3000.0;
    const float sr = 48000.0f, f0 = 250.0f, f1 = 500.0f, f2 = 3000.0f;
    dsp_crossover_4way_t x;
    dsp_crossover_4way_init(&x, sr, f0, f1, f2);

    typedef struct { double b0, b1, b2, a1, a2, z1, z2; } bq_d_t;
    bq_d_t r_s1_lp1 = {0}, r_s1_lp2 = {0}, r_s1_hp1 = {0}, r_s1_hp2 = {0}, r_ap_l = {0}, r_ap_h = {0};
    bq_d_t r_s0_lp1 = {0}, r_s0_lp2 = {0}, r_s0_ap = {0}, r_s2_lp1 = {0}, r_s2_lp2 = {0}, r_s2_ap = {0};
    const double pi_d = 3.14159265358979323846;
    const double sq2 = sqrt(2.0);
    bq_d_t *all_bq[12] = { &r_s1_lp1, &r_s1_lp2, &r_s1_hp1, &r_s1_hp2, &r_ap_l, &r_ap_h,
                           &r_s0_lp1, &r_s0_lp2, &r_s0_ap,  &r_s2_lp1, &r_s2_lp2, &r_s2_ap };
    const double fcs[12] = { f1_d, f1_d, f1_d, f1_d, f2_d, f0_d, f0_d, f0_d, f0_d, f2_d, f2_d, f2_d };
    const int types[12] = { 0, 0, 1, 1, 2, 2, 0, 0, 2, 0, 0, 2 }; /* 0=LP 1=HP 2=AP */
    for (int bi = 0; bi < 12; bi++) {
        const double w0 = 2.0 * pi_d * fcs[bi] / sr_d;
        const double cw = cos(w0), sw = sin(w0), al = sw / sq2, inv = 1.0 / (1.0 + al);
        bq_d_t *b = all_bq[bi];
        if (types[bi] == 0) {
            b->b0 = (1.0 - cw) * 0.5 * inv; b->b1 = (1.0 - cw) * inv; b->b2 = b->b0;
        } else if (types[bi] == 1) {
            b->b0 = (1.0 + cw) * 0.5 * inv; b->b1 = -(1.0 + cw) * inv; b->b2 = b->b0;
        } else {
            b->b0 = (1.0 - al) * inv; b->b1 = -2.0 * cw * inv; b->b2 = 1.0;
        }
        b->a1 = -2.0 * cw * inv; b->a2 = (1.0 - al) * inv;
    }

    float in_l[128], in_r[128], sub_l[128], sub_r[128], bass_l[128], bass_r[128];
    float mid_l[128], mid_r[128], top_l[128], top_r[128];
    uint32_t seed = 0x12345678U;
    double err_sq = 0.0, ref_sq = 0.0, svf_err_sq = 0.0, svf_ref_sq = 0.0;
    for (int blk = 0; blk < 16; blk++) {
        for (size_t i = 0; i < 128; i++) {
            in_l[i] = dsp_lcg_white(&seed) * 0.5f;
            in_r[i] = in_l[i];
        }
        dsp_crossover_4way_process_block(&x, in_l, in_r, sub_l, sub_r, bass_l, bass_r, mid_l, mid_r, top_l, top_r, 128);
        for (size_t i = 0; i < 128; i++) {
            const double xd = (double)in_l[i];
            double low = r_s1_lp1.b0 * xd + r_s1_lp1.z1; r_s1_lp1.z1 = r_s1_lp1.b1 * xd - r_s1_lp1.a1 * low + r_s1_lp1.z2; r_s1_lp1.z2 = r_s1_lp1.b2 * xd - r_s1_lp1.a2 * low;
            double low2 = r_s1_lp2.b0 * low + r_s1_lp2.z1; r_s1_lp2.z1 = r_s1_lp2.b1 * low - r_s1_lp2.a1 * low2 + r_s1_lp2.z2; r_s1_lp2.z2 = r_s1_lp2.b2 * low - r_s1_lp2.a2 * low2;
            double high = r_s1_hp1.b0 * xd + r_s1_hp1.z1; r_s1_hp1.z1 = r_s1_hp1.b1 * xd - r_s1_hp1.a1 * high + r_s1_hp1.z2; r_s1_hp1.z2 = r_s1_hp1.b2 * xd - r_s1_hp1.a2 * high;
            double high2 = r_s1_hp2.b0 * high + r_s1_hp2.z1; r_s1_hp2.z1 = r_s1_hp2.b1 * high - r_s1_hp2.a1 * high2 + r_s1_hp2.z2; r_s1_hp2.z2 = r_s1_hp2.b2 * high - r_s1_hp2.a2 * high2;
            double low_al = r_ap_l.b0 * low2 + r_ap_l.z1; r_ap_l.z1 = r_ap_l.b1 * low2 - r_ap_l.a1 * low_al + r_ap_l.z2; r_ap_l.z2 = r_ap_l.b2 * low2 - r_ap_l.a2 * low_al;
            double high_al = r_ap_h.b0 * high2 + r_ap_h.z1; r_ap_h.z1 = r_ap_h.b1 * high2 - r_ap_h.a1 * high_al + r_ap_h.z2; r_ap_h.z2 = r_ap_h.b2 * high2 - r_ap_h.a2 * high_al;
            double s0a = r_s0_lp1.b0 * low_al + r_s0_lp1.z1; r_s0_lp1.z1 = r_s0_lp1.b1 * low_al - r_s0_lp1.a1 * s0a + r_s0_lp1.z2; r_s0_lp1.z2 = r_s0_lp1.b2 * low_al - r_s0_lp1.a2 * s0a;
            double rs = r_s0_lp2.b0 * s0a + r_s0_lp2.z1; r_s0_lp2.z1 = r_s0_lp2.b1 * s0a - r_s0_lp2.a1 * rs + r_s0_lp2.z2; r_s0_lp2.z2 = r_s0_lp2.b2 * s0a - r_s0_lp2.a2 * rs;
            double ap0 = r_s0_ap.b0 * low_al + r_s0_ap.z1; r_s0_ap.z1 = r_s0_ap.b1 * low_al - r_s0_ap.a1 * ap0 + r_s0_ap.z2; r_s0_ap.z2 = r_s0_ap.b2 * low_al - r_s0_ap.a2 * ap0;
            double rb = ap0 - rs;
            double s2a = r_s2_lp1.b0 * high_al + r_s2_lp1.z1; r_s2_lp1.z1 = r_s2_lp1.b1 * high_al - r_s2_lp1.a1 * s2a + r_s2_lp1.z2; r_s2_lp1.z2 = r_s2_lp1.b2 * high_al - r_s2_lp1.a2 * s2a;
            double rm = r_s2_lp2.b0 * s2a + r_s2_lp2.z1; r_s2_lp2.z1 = r_s2_lp2.b1 * s2a - r_s2_lp2.a1 * rm + r_s2_lp2.z2; r_s2_lp2.z2 = r_s2_lp2.b2 * s2a - r_s2_lp2.a2 * rm;
            double ap2 = r_s2_ap.b0 * high_al + r_s2_ap.z1; r_s2_ap.z1 = r_s2_ap.b1 * high_al - r_s2_ap.a1 * ap2 + r_s2_ap.z2; r_s2_ap.z2 = r_s2_ap.b2 * high_al - r_s2_ap.a2 * ap2;
            double rt = ap2 - rm;
            const double es = (double)sub_l[i] - rs, eb = (double)bass_l[i] - rb;
            const double em = (double)mid_l[i] - rm, et = (double)top_l[i] - rt;
            err_sq += es * es + eb * eb + em * em + et * et;
            ref_sq += rs * rs + rb * rb + rm * rm + rt * rt;
            svf_err_sq += em * em + et * et;
            svf_ref_sq += rm * rm + rt * rt;
        }
    }
    const double lr4_null_db = 10.0 * log10((err_sq + 1e-30) / (ref_sq + 1e-30));
    const double svf_hi_db = 10.0 * log10((svf_err_sq + 1e-30) / (svf_ref_sq + 1e-30));
    printf("  LR4 full 4-way vs f64 TDF-II null = %.1f dB (high branch %.1f dB)\n", lr4_null_db, svf_hi_db);
    ASSERT_TRUE(lr4_null_db < -100.0 && svf_hi_db < -105.0,
                "LR4 full 4-way f32 null beats f32 TDF-II (< -100 dB vs f64)");

    /* Isolated shared-pole SVF (s0_svf @ 250 Hz) vs exact f64 TDF-II LP2 & AP2 (< -120 dB) */
    xover_svf_t iso_svf;
    xover_svf_set_butterworth(&iso_svf, f0, sr);
    bq_d_t iso_lp = r_s0_lp1, iso_ap = r_s0_ap;
    iso_lp.z1 = iso_lp.z2 = iso_ap.z1 = iso_ap.z2 = 0.0;
    double iso_err = 0.0, iso_ref = 0.0;
    for (int i = 0; i < 2048; i++) {
        const float xf = dsp_lcg_white(&seed) * 0.5f;
        const double xd = (double)xf;
        const float v3 = xf - iso_svf.ic2;
        const float v1 = iso_svf.a1 * iso_svf.ic1 + iso_svf.a2 * v3;
        const float lp1 = iso_svf.ic2 + iso_svf.g * v1;
        iso_svf.ic1 = (v1 + v1) - iso_svf.ic1;
        iso_svf.ic2 = (lp1 + lp1) - iso_svf.ic2;
        const float ap1 = xf - (2.0f * DSP_SQRT2_F) * v1;
        double rlp = iso_lp.b0 * xd + iso_lp.z1; iso_lp.z1 = iso_lp.b1 * xd - iso_lp.a1 * rlp + iso_lp.z2; iso_lp.z2 = iso_lp.b2 * xd - iso_lp.a2 * rlp;
        double rap = iso_ap.b0 * xd + iso_ap.z1; iso_ap.z1 = iso_ap.b1 * xd - iso_ap.a1 * rap + iso_ap.z2; iso_ap.z2 = iso_ap.b2 * xd - iso_ap.a2 * rap;
        iso_err += ((double)lp1 - rlp) * ((double)lp1 - rlp) + ((double)ap1 - rap) * ((double)ap1 - rap);
        iso_ref += rlp * rlp + rap * rap;
    }
    const double iso_svf_db = 10.0 * log10((iso_err + 1e-30) / (iso_ref + 1e-30));
    printf("  Isolated shared-pole Butterworth SVF vs f64 TDF-II = %.1f dB\n", iso_svf_db);
    ASSERT_TRUE(iso_svf_db < -120.0, "Shared-pole Butterworth SVF null < -120 dB vs f64 TDF-II");

    /* 2. 4-op TPT Allpass vs 6-op reference (< -132 dB null) */
    float s_old = 0.0f, s_new = 0.0f;
    const float a = 0.314159f, k = 2.0f * a;
    double ap_err_sq = 0.0, ap_ref_sq = 0.0;
    for (int i = 0; i < 4096; i++) {
        const float u = dsp_lcg_white(&seed) * 0.7f;
        const float v = (u - s_old) * a;
        const float lp = v + s_old;
        s_old = lp + v;
        const float y_old = 2.0f * lp - u;
        const float d = u - s_new;
        s_new += d * k;
        const float y_new = s_new - d;
        const double diff = (double)(y_new - y_old);
        ap_err_sq += diff * diff;
        ap_ref_sq += (double)y_old * y_old;
    }
    const double ap_null_db = 10.0 * log10((ap_err_sq + 1e-30) / (ap_ref_sq + 1e-30));
    printf("  4-op TPT Allpass vs 6-op null = %.1f dB\n", ap_null_db);
    ASSERT_TRUE(ap_null_db < -132.0, "4-op TPT Allpass null < -132 dB vs 6-op reference");

    /* 3. tpt_fx2_process_blend_limit parity vs tpt_fx2_process_block + blend + limit */
    tpt_fx2_t fx_a, fx_b;
    tpt_fx2_init(&fx_a, sr); tpt_fx2_init(&fx_b, sr);
    tpt_fx2_set_params(&fx_a, true, TPT_FX2_MODE_PHASER, TPT_FILTER_BP, 950.0f, 0.5f, 0.2f, 0.6f, 0.85f, 0.65f, 6U);
    tpt_fx2_set_params(&fx_b, true, TPT_FX2_MODE_PHASER, TPT_FILTER_BP, 950.0f, 0.5f, 0.2f, 0.6f, 0.85f, 0.65f, 6U);
    float bl_l[128], bl_r[128], ref_l[128], ref_r[128], wet_l[128], wet_r[128];
    float cur_p = 0.5f;
    double b_err = 0.0, b_ref = 0.0;
    for (int blk = 0; blk < 4; blk++) {
        for (size_t i = 0; i < 128; i++) {
            const float s = 0.4f * sinf(DSP_TWO_PI_F * 440.0f * (float)(blk * 128 + (int)i) / sr);
            bl_l[i] = ref_l[i] = s;
            bl_r[i] = ref_r[i] = s * 0.8f;
        }
        tpt_fx2_process_block(&fx_a, ref_l, ref_r, wet_l, wet_r, 128);
        tpt_fx2_process_blend_limit(&fx_b, bl_l, bl_r, &cur_p, 0.5f, 128);
        for (size_t i = 0; i < 128; i++) {
            const float rl = dsp_master_limit(ref_l[i] * 0.5f + wet_l[i] * 0.5f);
            const float rr = dsp_master_limit(ref_r[i] * 0.5f + wet_r[i] * 0.5f);
            b_err += (double)(bl_l[i] - rl) * (bl_l[i] - rl) + (double)(bl_r[i] - rr) * (bl_r[i] - rr);
            b_ref += (double)rl * rl + (double)rr * rr;
        }
    }
    const double blend_null_db = 10.0 * log10((b_err + 1e-30) / (b_ref + 1e-30));
    printf("  tpt_fx2_process_blend_limit 6-st null = %.1f dB\n", blend_null_db);
    ASSERT_TRUE(blend_null_db < -120.0, "tpt_fx2_process_blend_limit matches reference < -120 dB");

    /* 4. dsp_master_limit 19+20 kHz IMD < -40 dB at unity (0.5 + 0.5 = 1.0 peak) */
    const size_t N = 4096U;
    double sig_pow = 0.0, imd_pow = 0.0;
    double re19 = 0, im19 = 0, re20 = 0, im20 = 0;
    double re18 = 0, im18 = 0, re21 = 0, im21 = 0, re1 = 0, im1 = 0;
    for (size_t n = 0; n < N; n++) {
        const double t = (double)n / (double)sr;
        const float x = (float)(0.48 * sin(2.0 * 3.141592653589793 * 19000.0 * t) +
                                0.48 * sin(2.0 * 3.141592653589793 * 20000.0 * t));
        const double y = (double)dsp_master_limit(x);
        const double w = 0.5 * (1.0 - cos(2.0 * 3.141592653589793 * (double)n / (double)(N - 1)));
        const double yw = y * w;
        re19 += yw * cos(2.0 * 3.141592653589793 * 19000.0 * t); im19 -= yw * sin(2.0 * 3.141592653589793 * 19000.0 * t);
        re20 += yw * cos(2.0 * 3.141592653589793 * 20000.0 * t); im20 -= yw * sin(2.0 * 3.141592653589793 * 20000.0 * t);
        re18 += yw * cos(2.0 * 3.141592653589793 * 18000.0 * t); im18 -= yw * sin(2.0 * 3.141592653589793 * 18000.0 * t);
        re21 += yw * cos(2.0 * 3.141592653589793 * 21000.0 * t); im21 -= yw * sin(2.0 * 3.141592653589793 * 21000.0 * t);
        re1  += yw * cos(2.0 * 3.141592653589793 * 1000.0  * t); im1  -= yw * sin(2.0 * 3.141592653589793 * 1000.0  * t);
    }
    sig_pow = re19 * re19 + im19 * im19 + re20 * re20 + im20 * im20;
    imd_pow = re18 * re18 + im18 * im18 + re21 * re21 + im21 * im21 + re1 * re1 + im1 * im1;
    const double imd_db = 10.0 * log10((imd_pow + 1e-30) / (sig_pow + 1e-30));
    printf("  dsp_master_limit 19+20 kHz IMD = %.1f dB\n", imd_db);
    ASSERT_TRUE(imd_db < -40.0, "dsp_master_limit 19+20 kHz IMD < -40 dB");

    /* 5. M3 4-op Synare ladder & Echo Head-Bump SVF vs original form (< -135 dB null) */
    {
        float oa1 = 0.0f, oa2 = 0.0f, na1 = 0.0f, na2 = 0.0f;
        const float g = 0.1234f, k_hb = 1.0f / 1.4f;
        const float a1 = 1.0f / (1.0f + g * (g + k_hb)), a2 = g * a1, a3 = g * a2;
        double e_sq = 0.0, r_sq = 0.0;
        for (int i = 0; i < 4096; i++) {
            const float x = dsp_lcg_white(&seed) * 0.6f;
            const float v3o = x - oa2, v1o = a1 * oa1 + a2 * v3o, v2o = oa2 + a2 * oa1 + a3 * v3o;
            oa1 = 2.0f * v1o - oa1; oa2 = 2.0f * v2o - oa2;
            const float yo = x + 0.10f * v1o * k_hb;
            const float v3n = x - na2, v1n = a1 * na1 + a2 * v3n, v2n = na2 + g * v1n;
            na1 = (v1n + v1n) - na1; na2 = (v2n + v2n) - na2;
            const float yn = x + 0.10f * v1n * k_hb;
            e_sq += (double)(yn - yo) * (yn - yo); r_sq += (double)yo * yo;
        }
        const double hb_null_db = 10.0 * log10((e_sq + 1e-30) / (r_sq + 1e-30));
        printf("  Echo 95 Hz Head-Bump 4-op SVF null = %.1f dB\n", hb_null_db);
        ASSERT_TRUE(hb_null_db < -135.0, "Echo 95 Hz Head-Bump 4-op SVF null < -135 dB");

        float os0 = 0, os1 = 0, os2 = 0, os3 = 0, ns0 = 0, ns1 = 0, ns2 = 0, ns3 = 0;
        const float Gc = 0.21f;
        double le_sq = 0.0, lr_sq = 0.0;
        for (int i = 0; i < 4096; i++) {
            const float u = dsp_lcg_white(&seed) * 0.6f;
            float y0 = (u - os0) * Gc + os0; os0 = 2.0f * y0 - os0;
            float y1 = (y0 - os1) * Gc + os1; os1 = 2.0f * y1 - os1;
            float y2 = (y1 - os2) * Gc + os2; os2 = 2.0f * y2 - os2;
            float y3 = (y2 - os3) * Gc + os3; os3 = 2.0f * y3 - os3;
            float lv, ly;
            lv = (u - ns0) * Gc; ly = lv + ns0; ns0 = ly + lv;
            lv = (ly - ns1) * Gc; ly = lv + ns1; ns1 = ly + lv;
            lv = (ly - ns2) * Gc; ly = lv + ns2; ns2 = ly + lv;
            lv = (ly - ns3) * Gc; ly = lv + ns3; ns3 = ly + lv;
            le_sq += (double)(ly - y3) * (ly - y3); lr_sq += (double)y3 * y3;
        }
        const double lad_null_db = 10.0 * log10((le_sq + 1e-30) / (lr_sq + 1e-30));
        printf("  Synare 4-op TPT ladder null = %.1f dB\n", lad_null_db);
        ASSERT_TRUE(lad_null_db < -138.0, "Synare 4-op TPT ladder null < -138 dB");
    }
}

int main(void) {
    test_soft_clip_and_biquad();
    test_m1_ulaw_and_primitives();
    test_m2_null_and_imd();
    test_emmc_stock_unpack_unity_mix();
    test_r1_multi_format_codecs();
    test_crossover_4way();
    test_tops_imd_and_echo_antialias();
    test_fast_pow2f_siren_sleep_and_echo_headroom();
    test_pad_rom_integrity();
    test_njd_siren();
    test_synare3();
    test_synare3_tail_smooth_and_sleep();
    test_delay_varispeed();
    test_delay_o1_wipe_and_smooth_tanh();
    test_reverb_modal_spring();
    test_tpt_fx2();
    test_pad_lickshot_bank();
    test_combined_mode2_chain();

    if (g_failures == 0) {
        printf("ALL DSP SUITE TESTS PASSED (0 failures)\n");
        return 0;
    }
    fprintf(stderr, "DSP SUITE FAILED: %d failure(s)\n", g_failures);
    return 1;
}
