#!/usr/bin/env python3
"""
(   (  ( dub+special )  )   ) — Mode 2 Flash Pad ROM Generator

Clean-room Python generator synthesizing the 8 factory pads for dub+special SP-1 Mode 3
(src/modules/fx-sample-pads/dsp.js) at 24 kHz mono int16_t into:
    firmware/dsp/pad_rom_data.h

Copyright (c) 2026 dub+special contributors — MIT
"""

import argparse
import math
import os

SR = 24000
PEAK_TARGET = 0.8414  # -1.5 dBFS headroom target

FACTORY_PADS = [
    {"id": "P1", "key": "melodica", "label": "MELODICA", "duration": 1.15, "default_echo": 1, "default_rev": 1},
    {"id": "P2", "key": "brass",    "label": "BRASS",    "duration": 0.75, "default_echo": 1, "default_rev": 0},
    {"id": "P3", "key": "airhorn",  "label": "AIRHORN",  "duration": 1.35, "default_echo": 1, "default_rev": 1},
    {"id": "P4", "key": "drop",     "label": "DROP",     "duration": 1.10, "default_echo": 0, "default_rev": 0},
    {"id": "P5", "key": "laser",    "label": "LASER",    "duration": 0.68, "default_echo": 1, "default_rev": 1},
    {"id": "P6", "key": "chime",    "label": "CHIME",    "duration": 1.10, "default_echo": 1, "default_rev": 1},
    {"id": "P7", "key": "rimshot",  "label": "RIMSHOT",  "duration": 0.42, "default_echo": 1, "default_rev": 0},
    {"id": "P8", "key": "sub",      "label": "SUB HIT",  "duration": 0.85, "default_echo": 0, "default_rev": 0},
]


def _imul32(a: int, b: int) -> int:
    res = (a * b) & 0xFFFFFFFF
    if res & 0x80000000:
        return res - 0x100000000
    return res


def make_mulberry32(seed: int):
    state = seed & 0xFFFFFFFF

    def rng() -> float:
        nonlocal state
        state = (state + 0x6D2B79F5) & 0xFFFFFFFF
        a_signed = state - 0x100000000 if (state & 0x80000000) else state
        t = _imul32(a_signed ^ (state >> 15), 1 | a_signed)
        t_u = t & 0xFFFFFFFF
        t2 = _imul32((t_u ^ (t_u >> 7)), 61 | t_u)
        t = ((t + t2) & 0xFFFFFFFF) ^ t_u
        t_u = t & 0xFFFFFFFF
        out = (t_u ^ (t_u >> 14)) & 0xFFFFFFFF
        return out / 4294967296.0

    return rng


def apply_one_pole_lpf(arr: list[float], sr: int, cutoff_hz: float) -> None:
    a = 1.0 - math.exp((-2.0 * math.pi * min(cutoff_hz, sr * 0.44)) / sr)
    y = 0.0
    for i in range(len(arr)):
        y += a * (arr[i] - y)
        arr[i] = y


def apply_one_pole_hpf(arr: list[float], sr: int, cutoff_hz: float) -> None:
    a = math.exp((-2.0 * math.pi * cutoff_hz) / sr)
    y = 0.0
    prev_x = 0.0
    for i in range(len(arr)):
        x = arr[i]
        y = a * (y + x - prev_x)
        prev_x = x
        arr[i] = y


def finalize_channel(buf: list[float], sr: int, fade_in_ms: float = 2.0,
                     fade_out_ms: float = 15.0, peak_target: float = PEAK_TARGET) -> None:
    n = len(buf)
    mean = sum(buf) / max(1, n)
    max_abs = 0.0
    for i in range(n):
        v = buf[i] - mean
        buf[i] = v
        av = abs(v)
        if av > max_abs:
            max_abs = av

    fi = max(1, min(n >> 2, round((fade_in_ms / 1000.0) * sr)))
    fo = max(1, min(n >> 1, round((fade_out_ms / 1000.0) * sr)))
    scale = (peak_target / max_abs) if max_abs > 1e-6 else 0.0

    for i in range(n):
        env = 1.0
        if i < fi:
            env *= 0.5 - 0.5 * math.cos((math.pi * i) / fi)
        if i >= n - fo:
            env *= 0.5 + 0.5 * math.cos((math.pi * (i - (n - fo))) / fo)
        buf[i] *= scale * env

    m2 = sum(buf) / max(1, n)
    if abs(m2) > 1e-6:
        for i in range(n):
            buf[i] -= m2


def synthesize_pad_mono(pad_idx: int) -> list[int]:
    meta = FACTORY_PADS[pad_idx]
    n = round(meta["duration"] * SR)
    nyq = SR * 0.42
    L = [0.0] * n
    R = [0.0] * n
    rng = make_mulberry32(0x19780000 + pad_idx * 913)
    two_pi = 2.0 * math.pi

    if pad_idx == 0:
        # P1 MELODICA: Augustus Pablo minor reed triad (A3, C4, E4, A4)
        notes = [220.0, 261.63, 329.63, 440.0]
        det = [1.0, 1.0018, 0.9985, 1.0012]
        phases = [0.0] * len(notes)
        for i in range(n):
            t = i / SR
            env = min(1.0, t / 0.032) * math.exp(-t * 1.45) * (1.0 - 0.12 * math.exp(-t * 8.0))
            vib_ramp = min(1.0, (t - 0.14) / 0.18) if t > 0.14 else 0.0
            vib = 1.0 + vib_ramp * 0.0055 * math.sin(two_pi * 5.2 * t)
            s_l = 0.0
            s_r = 0.0
            for k in range(len(notes)):
                phases[k] += (two_pi * notes[k] * det[k] * vib) / SR
                p = phases[k]
                v = math.sin(p)
                if notes[k] * 2.0 < nyq:
                    v += 0.24 * math.sin(2.0 * p)
                if notes[k] * 3.0 < nyq:
                    v += 0.34 * math.sin(3.0 * p)
                if notes[k] * 5.0 < nyq:
                    v += 0.11 * math.sin(5.0 * p)
                pan = 0.56 if (k % 2 == 0) else 0.44
                s_l += v * pan
                s_r += v * (1.0 - pan)
            breath = (rng() * 2.0 - 1.0) * math.exp(-t / 0.038) * 0.22
            L[i] = math.tanh((s_l * 0.34 + breath) * env * 1.15)
            R[i] = math.tanh((s_r * 0.34 + breath * 0.92) * env * 1.15)
        apply_one_pole_lpf(L, SR, 2600.0)
        apply_one_pole_lpf(R, SR, 2600.0)
        apply_one_pole_hpf(L, SR, 120.0)
        apply_one_pole_hpf(R, SR, 120.0)

    elif pad_idx == 1:
        # P2 BRASS: Kingston 3-horn stab
        roots = [220.0, 261.63, 329.63]
        cents = [-8, 0, 9]
        phases = [0.0] * (len(roots) * len(cents))
        for i in range(n):
            t = i / SR
            env = min(1.0, t / 0.012) * math.exp(-t * 2.9)
            bright = 0.22 + 0.78 * math.exp(-t * 3.8)
            s_l = 0.0
            s_r = 0.0
            idx_p = 0
            for r_freq in roots:
                for c_cent in cents:
                    f = r_freq * (2.0 ** (c_cent / 1200.0)) * (1.0 + 0.008 * math.exp(-t * 35.0))
                    phases[idx_p] += (two_pi * f) / SR
                    p = phases[idx_p]
                    idx_p += 1
                    v = 0.0
                    for h in range(1, 8):
                        if f * h >= nyq:
                            break
                        w = (1.0 / h) * (bright ** (max(0, h - 1) * 0.45))
                        v += w * math.sin(p * h)
                    pan = 0.68 if c_cent == 0 else (0.32 if c_cent == 9 else 0.5)
                    s_l += v * pan
                    s_r += v * (1.0 - pan)
            L[i] = math.tanh(s_l * 0.28 * env * 1.6)
            R[i] = math.tanh(s_r * 0.28 * env * 1.6)
        apply_one_pole_lpf(L, SR, 3600.0)
        apply_one_pole_lpf(R, SR, 3600.0)
        apply_one_pole_hpf(L, SR, 110.0)
        apply_one_pole_hpf(R, SR, 110.0)

    elif pad_idx == 2:
        # P3 AIRHORN: Twin-blast Jamaican pneumatic tri-tone cluster
        tones = [415.30, 523.25, 659.25]
        phases = [0.0] * len(tones)
        for i in range(n):
            t = i / SR
            if t < 0.46:
                b1 = min(1.0, t / 0.015) * (1.0 if t < 0.34 else max(0.0, 1.0 - (t - 0.34) / 0.12))
            else:
                b1 = 0.0
            b2t = t - 0.44
            b2 = min(1.0, b2t / 0.014) * math.exp(-max(0.0, b2t - 0.26) * 4.2) if b2t >= 0.0 else 0.0
            env = max(b1 * 0.94, b2)
            local_t = b2t if (b2t >= 0.0 and b2 >= b1) else t
            scoop = 1.0 + 0.022 * math.exp(-local_t * 42.0)
            flutter = 1.0 + 0.05 * math.sin(two_pi * 12.0 * t)
            s = 0.0
            for k in range(len(tones)):
                f = tones[k] * scoop
                phases[k] += (two_pi * f) / SR
                p = phases[k]
                v = math.sin(p)
                if f * 2.0 < nyq:
                    v += 0.45 * math.sin(2.0 * p)
                if f * 3.0 < nyq:
                    v += 0.35 * math.sin(3.0 * p)
                if f * 4.0 < nyq:
                    v += 0.18 * math.sin(4.0 * p)
                s += v
            driven = math.tanh(s * 0.42 * flutter) * env
            n_term = (rng() * 2.0 - 1.0) * env * 0.015
            L[i] = driven * 0.98 + n_term
            R[i] = driven * 0.96 + n_term
        apply_one_pole_lpf(L, SR, 3800.0)
        apply_one_pole_lpf(R, SR, 3800.0)
        apply_one_pole_hpf(L, SR, 180.0)
        apply_one_pole_hpf(R, SR, 180.0)

    elif pad_idx == 3:
        # P4 DROP: Mono-centered sub-bass dive (155 Hz -> 35 Hz)
        phase = 0.0
        for i in range(n):
            t = i / SR
            f = 35.0 + 120.0 * math.exp(-t * 5.2)
            phase += (two_pi * f) / SR
            env = min(1.0, t / 0.008) * math.exp(-t * 2.25)
            click = (rng() * 2.0 - 1.0) * math.exp(-t / 0.012) * 0.14
            body = math.sin(phase) + 0.15 * math.tanh(math.sin(phase * 2.0) * 1.3)
            v = (body + click) * env
            L[i] = v
            R[i] = v
        apply_one_pole_hpf(L, SR, 28.0)
        apply_one_pole_hpf(R, SR, 28.0)

    elif pad_idx == 4:
        # P5 LASER: Descending FM/saw dub zap (2.6 kHz -> 105 Hz)
        phase = 0.0
        mod_phase = 0.0
        for i in range(n):
            t = i / SR
            f = 105.0 + 2495.0 * math.exp(-t * 6.8)
            mod_phase += (two_pi * f * 1.98) / SR
            fm = math.sin(mod_phase) * 0.65 * math.exp(-t * 3.8)
            phase += (two_pi * f) / SR
            v = math.sin(phase + fm)
            if f * 2.0 < nyq:
                v += 0.34 * math.sin(2.0 * phase)
            if f * 3.0 < nyq:
                v += 0.18 * math.sin(3.0 * phase)
            env = min(1.0, t / 0.004) * math.exp(-t * 3.6)
            s = math.tanh(v * 0.85) * env
            pan = 0.5 + 0.22 * math.sin(t * 24.0)
            L[i] = s * pan
            R[i] = s * (1.0 - pan)
        apply_one_pole_lpf(L, SR, 4200.0)
        apply_one_pole_lpf(R, SR, 4200.0)
        apply_one_pole_hpf(L, SR, 120.0)
        apply_one_pole_hpf(R, SR, 120.0)

    elif pad_idx == 5:
        # P6 CHIME: Band-limited roots bell/chime chord
        freqs = [440.0, 659.25, 880.0, 1108.73]
        partials = [1.0, 2.0, 2.756]
        ph = [0.0] * (len(freqs) * len(partials))
        for i in range(n):
            t = i / SR
            s_l = 0.0
            s_r = 0.0
            k = 0
            for f_idx in range(len(freqs)):
                for p_idx in range(len(partials)):
                    f = freqs[f_idx] * partials[p_idx]
                    if f >= nyq:
                        k += 1
                        continue
                    ph[k] += (two_pi * f) / SR
                    base_amp = 1.0 if p_idx == 0 else (0.36 if p_idx == 1 else 0.20)
                    amp = base_amp * math.exp(-t * (2.1 + p_idx * 1.45 + f_idx * 0.22))
                    v = math.sin(ph[k]) * amp
                    k += 1
                    pan = 0.35 + (f_idx / max(1, len(freqs) - 1)) * 0.3
                    s_l += v * (1.0 - pan)
                    s_r += v * pan
            att = min(1.0, t / 0.003)
            L[i] = s_l * att * 0.45
            R[i] = s_r * att * 0.45
        apply_one_pole_hpf(L, SR, 240.0)
        apply_one_pole_hpf(R, SR, 240.0)

    elif pad_idx == 6:
        # P7 RIMSHOT: Studio One high-crack woodblock + snare-snap
        p1 = 0.0
        p2 = 0.0
        for i in range(n):
            t = i / SR
            p1 += (two_pi * 1680.0) / SR
            p2 += (two_pi * 520.0) / SR
            wood = math.sin(p1) * math.exp(-t * 48.0) * 0.72 + math.sin(p2) * math.exp(-t * 36.0) * 0.65
            crack = (rng() * 2.0 - 1.0) * math.exp(-t * 62.0) * 0.9
            s = math.tanh((wood + crack) * 1.45) * min(1.0, t / 0.0012)
            L[i] = s
            R[i] = s * 0.96
        apply_one_pole_lpf(L, SR, 4600.0)
        apply_one_pole_lpf(R, SR, 4600.0)
        apply_one_pole_hpf(L, SR, 220.0)
        apply_one_pole_hpf(R, SR, 220.0)

    else:
        # P8 SUB HIT: Tight mono-centered 48 Hz sub-boom impact
        phase = 0.0
        for i in range(n):
            t = i / SR
            f = 48.0 + 46.0 * math.exp(-t * 18.0)
            phase += (two_pi * f) / SR
            env = min(1.0, t / 0.006) * math.exp(-t * 3.15)
            thump = (rng() * 2.0 - 1.0) * math.exp(-t / 0.008) * 0.12
            v = (math.sin(phase) + 0.18 * math.tanh(math.sin(phase * 2.0) * 1.2) + thump) * env
            L[i] = v
            R[i] = v
        apply_one_pole_hpf(L, SR, 26.0)
        apply_one_pole_hpf(R, SR, 26.0)

    mono = [0.5 * (L[i] + R[i]) for i in range(n)]
    finalize_channel(mono, SR, 2.0, 15.0, PEAK_TARGET)

    pcm = []
    for x in mono:
        q = int(round(x * 32767.0))
        if q > 32767:
            q = 32767
        elif q < -32767:
            q = -32767
        pcm.append(q)
    return pcm


IMA_INDEX_TAB = [
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
]

IMA_STEP_TAB = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
    19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
    876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
    5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
]


def encode_ima_adpcm(pcm: list[int]) -> tuple[bytes, list[int]]:
    """Encode mono int16_t PCM to 4-bit Intel/DVI IMA-ADPCM (matches r1_codec_ima.c)."""
    assert len(pcm) % 2 == 0, "Pad length must be even for byte-aligned packing"
    pred = 0
    step_idx = 0
    out = bytearray()
    decoded: list[int] = []

    nibbles: list[int] = []
    for target in pcm:
        step = IMA_STEP_TAB[step_idx]
        diff = target - pred
        nib = 0
        if diff < 0:
            nib = 8
            diff = -diff
        vpdiff = step >> 3
        if diff >= step:
            nib |= 4
            diff -= step
            vpdiff += step
        if diff >= (step >> 1):
            nib |= 2
            diff -= step >> 1
            vpdiff += step >> 1
        if diff >= (step >> 2):
            nib |= 1
            vpdiff += step >> 2
        if nib & 8:
            pred -= vpdiff
        else:
            pred += vpdiff
        if pred > 32767:
            pred = 32767
        elif pred < -32768:
            pred = -32768
        step_idx += IMA_INDEX_TAB[nib]
        if step_idx < 0:
            step_idx = 0
        elif step_idx > 88:
            step_idx = 88
        nibbles.append(nib)
        decoded.append(pred)

    for i in range(0, len(nibbles), 2):
        out.append((nibbles[i] & 0x0F) | ((nibbles[i + 1] & 0x0F) << 4))
    return bytes(out), decoded


def compute_snr_db(orig: list[int], dec: list[int]) -> float:
    sig = sum(float(x) * float(x) for x in orig)
    err = sum(float(a - b) * float(a - b) for a, b in zip(orig, dec))
    if err <= 1e-12:
        return 99.0
    return 10.0 * math.log10(sig / err)


def generate_header(out_path: str) -> None:
    all_adpcm = bytearray()
    entries: list[tuple[int, int, dict]] = []
    total_samples = 0

    for idx, meta in enumerate(FACTORY_PADS):
        samples = synthesize_pad_mono(idx)
        if len(samples) & 1:
            samples.pop()
        adpcm, decoded = encode_ima_adpcm(samples)
        snr = compute_snr_db(samples, decoded)
        # Wideband noise crack (rimshot) & fast FM sweep (laser) hit the natural 4-bit DPCM floor
        min_snr = 18.0 if meta["key"] in ("laser", "rimshot") else 30.0
        if snr < min_snr:
            raise RuntimeError(f"Pad {meta['label']} IMA-ADPCM SNR {snr:.2f} dB < {min_snr:.1f} dB")
        print(
            f"  {meta['id']} {meta['label']:8s}: {len(samples):5d} smp -> {len(adpcm):5d} B "
            f"(SNR {snr:5.2f} dB, start={decoded[0]:+4d}, end={decoded[-1]:+4d})"
        )
        byte_offset = len(all_adpcm)
        all_adpcm.extend(adpcm)
        entries.append((byte_offset, len(samples), meta))
        total_samples += len(samples)

    total_bytes = len(all_adpcm)
    pcm_bytes = total_samples * 2

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write("/*\n")
        f.write(" * AUTO-GENERATED BY tools/gen_pad_rom.py — DO NOT EDIT MANUALLY\n")
        f.write(" *\n")
        f.write(" * (   (  ( dub+special )  )   ) Mode 3 Flash Sample/Lickshot Bank (24 kHz mono 4-bit IMA-ADPCM)\n")
        f.write(
            f" * Total: {total_samples} samples -> {total_bytes} bytes = {total_bytes / 1024.0:.2f} KiB "
            f"(4:1 vs {pcm_bytes} B PCM)\n"
        )
        f.write(" * Normalized to -1.5 dBFS (0.8414), DC-removed, 2ms/15ms cosine fades.\n")
        f.write(" * Copyright (c) 2026 dub+special contributors — MIT\n")
        f.write(" */\n\n")
        f.write("#ifndef SP1_PAD_ROM_DATA_H\n")
        f.write("#define SP1_PAD_ROM_DATA_H\n\n")
        f.write("#include <stdint.h>\n\n")
        f.write("#define PAD_ROM_SAMPLE_RATE   24000u\n")
        f.write(f"#define PAD_ROM_COUNT         {len(entries)}u\n")
        f.write(f"#define PAD_ROM_TOTAL_SAMPLES {total_samples}u\n")
        f.write(f"#define PAD_ROM_TOTAL_BYTES   {total_bytes}u\n\n")
        f.write("typedef struct {\n")
        f.write("    uint32_t byte_offset;\n")
        f.write("    uint32_t length;\n")
        f.write("    uint8_t default_echo;\n")
        f.write("    uint8_t default_rev;\n")
        f.write("    const char *name;\n")
        f.write("} sp1_pad_rom_entry_t;\n\n")
        f.write("static const sp1_pad_rom_entry_t pad_rom_entries[PAD_ROM_COUNT] = {\n")
        for byte_offset, length, meta in entries:
            f.write(
                f'    {{ {byte_offset:6d}u, {length:5d}u, {meta["default_echo"]}u, {meta["default_rev"]}u, "{meta["label"]}" }},\n'
            )
        f.write("};\n\n")
        f.write("#ifdef PAD_ROM_DATA_IMPLEMENTATION\n")
        f.write("const uint8_t pad_rom_adpcm[PAD_ROM_TOTAL_BYTES] = {\n")
        cols = 16
        for i in range(0, total_bytes, cols):
            chunk = all_adpcm[i : i + cols]
            line = ", ".join(f"0x{v:02x}" for v in chunk)
            comma = "," if (i + cols < total_bytes) else ""
            f.write(f"    {line}{comma}\n")
        f.write("};\n")
        f.write("#else\n")
        f.write("extern const uint8_t pad_rom_adpcm[PAD_ROM_TOTAL_BYTES];\n")
        f.write("#endif\n\n")
        f.write("#endif /* SP1_PAD_ROM_DATA_H */\n")

    print(
        f"Generated {out_path}: {total_samples} samples, {total_bytes} B ADPCM "
        f"({total_bytes / 1024.0:.2f} KiB, saved {pcm_bytes - total_bytes} B vs PCM)"
    )


def main() -> None:
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_out = os.path.join(repo_root, "firmware", "dsp", "pad_rom_data.h")
    parser = argparse.ArgumentParser(description="Generate Mode 2 Flash Pad ROM C header")
    parser.add_argument("-o", "--out", default=default_out, help="Output header path")
    args = parser.parse_args()
    generate_header(args.out)


if __name__ == "__main__":
    main()
