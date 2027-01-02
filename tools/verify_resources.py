#!/usr/bin/env python3
"""Verify nRF52840 SP-1 ELF/BIN resource budgets and flash partition safety.

Checks:
1. All loadable ELF segments & sections reside inside [0x00020000, 0x000F7000) (860 KB).
2. Zero loadable .uicr sections exist and .bin matches expected Flash payload.
3. Static RAM (.data + .bss) + 8 KB main stack <= 256 KB SRAM (0x20000000..0x20040000).
4. Prints detailed Flash/RAM breakdown and passes/fails with non-zero exit on violation.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import struct
import subprocess
import sys

APP_FLASH_START = 0x00020000
APP_FLASH_END   = 0x000F7000
APP_FLASH_MAX   = APP_FLASH_END - APP_FLASH_START  # 860 KB = 880,640 bytes
NVS_START       = 0x000F7000
NVS_END         = 0x000FF000
RAM_START       = 0x20000000
RAM_MAX         = 256 * 1024
STACK_RESERVE   = 16 * 1024
ICACHE_LIMIT_B  = 2048

HOT_DSP_SYMBOLS = (
    "delay_varispeed_process_block",
    "delay_prepare_block_cfg",
    "delay_update_env_trackers",
    "delay_downsample_chunk",
    "delay_subblock_control",
    "delay_upsample_chunk",
    "delay_step_24k",
    "delay_chunk_24k_read",
    "delay_chunk_24k_read_lin",
    "delay_chunk_24k_read_hermite_fast",
    "delay_chunk_24k_read_hermite_fast_mono",
    "delay_tape_filter_1ch",
    "delay_chunk_24k_tape_filter",
    "delay_chunk_24k_digi_filter",
    "delay_chunk_24k_write",
    "delay_write_predelay_chunk",
    "delay_process_block_core",
    "hermite4_q214_valid",
    "synare_osc_chunk",
    "synare_ladder_env_chunk",
    "synare_ladder_vca_chunk",
    "synare_post_chunk",
    "synare_upsample_chunk",
    "synare_render_voice_chunk",
    "siren_process_block_core",
    "siren_render_osc_chunk",
    "siren_post_vca_chunk",
    "siren_post_vca_upsample_dry",
    "siren_upsample_chunk",
    "spring_step_24k",
    "spring_process_block_core",
    "tpt_phaser_process_core",
    "tpt_phaser_downsample_1ch",
    "tpt_phaser_upsample_1ch",
    "tpt_phaser_1ch",
    "tpt_phaser_4st_24k_1ch",
    "tpt_phaser_6st_24k_1ch",
    "tpt_phaser_4st_24k_blend_1ch",
    "tpt_phaser_6st_24k_blend_1ch",
    "tpt_svf_1ch_subblock",
    "tpt_svf_process_core",
    "tpt_fx2_process_blend_limit",
    "pad_lickshot_process_core",
    "pad_render_voice_chunk",
    "pad_ima_decode_span",
    "pad_resample_voice_span",
    "pad_mix_out_chunk",
    "pad_upsample_chunk",
    "wheel_up_capture_block",
    "wheel_up_process_block",
    "xover_lr4_lpf_ap2_block",
    "xover_lr4_hpf_ap2_block",
    "xover_lr4_split_ap2_block",
    "xover_lr4_high_split_block",
    "dsp_crossover_4way_process_block",
    "dsp_crossover_4way_process_block_monolow",
    "mode4_mix_bands_core",
    "mode4_mix_dry_bands",
    "mode4_mix_echo_send",
    "mode4_mix_bands_and_echo",
    "mode4_mix_bands_and_echo_ramp",
    "mode4_apply_xover_xfade",
    "mode4_update_bypass_env_8to1",
    "mode4_run_xover_and_mix",
    "mode4_read_input_chunk",
    "mode4_mix_phaser_limit",
    "mode4_sum_master",
    "mode4_sum_master_fallback",
    "mode4_process_chunk",
    "mode4_process_block",
    "mode2_mix_sources",
    "mode2_mix_echo_in",
    "mode2_mix_phaser_limit",
    "mode2_apply_limit_pair",
    "mode2_sum_master",
    "mode2_process_chunk",
    "mode2_process_block",
    "mode1_mix_synths",
    "mode1_mix_phaser_limit",
    "mode1_apply_limit_pair",
    "mode1_unpack_stems_chunk",
    "mode1_process_chunk",
    "mode1_process_block",
    "mode1_sum_master",
    "emmc_stock_unpack_unity_mix",
    "emmc_stream_deck_read_unity",
    "emmc_stream_deck_read_stems_mix",
    "emmc_stock_unpack_mix_block",
    "r1_wav_unpack_stream_f32",
    "r1_wav_unpack_stereo_f32",
    "r1_ima_decode_bytes_i16",
    "r1_ima_decode_sp1f_block_planar",
    "r1_qoa_decode_slice",
    "r1_qoa_rom_render_add_48k",
    "flac_decode_residuals_slice",
    "flac_restore_fixed",
    "flac_restore_lpc",
    "r1_mp3_resamp_process_i16",
    "r1_mp3_resamp_process",
    "mp3dec_decode_frame_scratch",
    "L3_decode",
    "L3_huffman",
    "L3_decode_scalefactors",
    "L3_stereo_process",
    "L3_imdct_gr",
    "mp3d_synth_granule",
    "mp3d_synth_i32",
    "mp3d_synth_pair_i32",
    "uac1_copy_1to1_fast",
    "uac1_resample_fast_hermite",
    "uac1_resample_ramp_hermite",
    "hal_usbd_uac1_read_resampled",
    "hal_usbd_uac1_write_capture",
    "uac1_pack_capture_sof",
    "app_audio_pack_i2s",
    "SPIM3_IRQHandler",
)

SHF_ALLOC = 0x2


def parse_elf(elf_path: str) -> dict:
    with open(elf_path, "rb") as f:
        data = f.read()

    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError("Expected 32-bit little-endian ARM ELF")

    e_phoff, e_shoff = struct.unpack_from("<II", data, 28)
    e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHHHH", data, 42)

    shstr_off, shstr_sz = struct.unpack_from("<II", data, e_shoff + e_shstrndx * e_shentsize + 16)
    shstr = data[shstr_off:shstr_off + shstr_sz]

    sections = []
    for i in range(e_shnum):
        off = e_shoff + i * e_shentsize
        sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size = struct.unpack_from("<IIIIII", data, off)
        end = shstr.find(b"\x00", sh_name)
        name = shstr[sh_name:end].decode("ascii", errors="replace") if end >= 0 else ""
        sections.append({
            "name": name,
            "type": sh_type,
            "flags": sh_flags,
            "addr": sh_addr,
            "size": sh_size,
        })

    segments = []
    for i in range(e_phnum):
        off = e_phoff + i * e_phentsize
        p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, _ = struct.unpack_from("<IIIIIIII", data, off)
        if p_type == 1:  # PT_LOAD
            segments.append({
                "offset": p_offset,
                "vaddr": p_vaddr,
                "paddr": p_paddr,
                "filesz": p_filesz,
                "memsz": p_memsz,
            })

    return {"sections": sections, "segments": segments}


def check_map(map_path: str, errors: list[str]) -> None:
    if not os.path.exists(map_path):
        errors.append(f"Map file not found: {map_path}")
        return
    with open(map_path, "r", encoding="utf-8", errors="replace") as f:
        text = f.read()

    if re.search(r"^\.uicr\b", text, re.MULTILINE):
        errors.append("Forbidden .uicr section present in linker map")

    for sym, expected in (
        ("__storage_start", NVS_START),
        ("__storage_end", NVS_END),
        ("__StackTop", RAM_START + RAM_MAX),
    ):
        m = re.search(rf"0x([0-9a-fA-F]+)\s+{re.escape(sym)}\b", text)
        if not m:
            errors.append(f"Missing expected linker symbol {sym} in {map_path}")
        else:
            val = int(m.group(1), 16)
            if val != expected:
                errors.append(f"Symbol {sym} = 0x{val:08x}, expected 0x{expected:08x}")


def check_icache_and_ram_funcs(
    elf_path: str,
    errors: list[str],
    require_nm: bool = False,
    require_production: bool = False,
) -> None:
    nm_bin = shutil.which("arm-none-eabi-nm")
    if not nm_bin:
        if require_nm or require_production:
            errors.append("arm-none-eabi-nm not found in PATH (--require-nm / --require-production)")
        return
    proc = subprocess.run(
        [nm_bin, "-S", elf_path],
        check=False,
        capture_output=True,
        text=True,
    )
    if proc.returncode != 0:
        errors.append(f"arm-none-eabi-nm failed on {elf_path}: {proc.stderr.strip()}")
        return

    ram_funcs: list[tuple[str, int, int]] = []
    hot_sizes: dict[str, int] = {}
    all_syms: set[str] = set()
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr_s, size_s, sym_type, sym_name = parts
            size = int(size_s, 16)
        elif len(parts) == 3:
            addr_s, sym_type, sym_name = parts
            size = 0
        else:
            continue
        addr = int(addr_s, 16)
        base_name = sym_name.split(".", 1)[0]
        all_syms.add(base_name)
        if sym_type in ("t", "T") and RAM_START <= addr < (RAM_START + RAM_MAX):
            ram_funcs.append((sym_name, addr, size))
        if sym_type in ("t", "T") and base_name in HOT_DSP_SYMBOLS:
            hot_sizes[sym_name] = size

    if require_production:
        if "smoke_audio_cb" in all_syms:
            errors.append("Forbidden smoke symbol 'smoke_audio_cb' found in production build")
        required_syms = (
            "mode1_process_block",
            "mode2_process_block",
            "mode4_process_block",
            "hal_usbd_uac1_hid_send",
            "pad_rom_adpcm",
        )
        for req in required_syms:
            if req not in all_syms:
                errors.append(f"Missing mandatory production symbol {req!r}")

    if ram_funcs:
        for name, addr, size in ram_funcs:
            errors.append(
                f"Executable S-Bus RAM function {name!r} at 0x{addr:08x} ({size} B) "
                "bypasses nRF52840 2 KB Flash I-Cache"
            )

    print(f"S-Bus RAM functions:  {len(ram_funcs)} (must be 0)")
    if hot_sizes:
        print("Hot DSP Flash sizes (2 KB I-Cache limit = 2048 B):")
        for name in sorted(hot_sizes):
            sz = hot_sizes[name]
            status = "OK" if sz <= ICACHE_LIMIT_B else "OVER"
            print(f"  {name:34s} {sz:5d} B [{status}]")
            if sz > ICACHE_LIMIT_B:
                errors.append(
                    f"Hot DSP function {name!r} is {sz} B (> {ICACHE_LIMIT_B} B 2 KB Flash I-Cache)"
                )


def build_elf_lma_image(elf_path: str, segments: list[dict]) -> bytes:
    """Reconstruct exact coalesced PT_LOAD LMA image from ELF."""
    load_segs = [s for s in segments if s["filesz"] > 0]
    if not load_segs:
        return b""
    min_addr = min(s["paddr"] for s in load_segs)
    max_end = max(s["paddr"] + s["filesz"] for s in load_segs)
    image = bytearray(b"\xff") * (max_end - min_addr)
    with open(elf_path, "rb") as ef:
        elf_bytes = ef.read()
    for seg in load_segs:
        off = seg["paddr"] - min_addr
        image[off : off + seg["filesz"]] = elf_bytes[seg["offset"] : seg["offset"] + seg["filesz"]]
    return bytes(image)


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify SP-1 Flash & SRAM resource budgets")
    parser.add_argument("--elf", default="build/arm/dub_special.elf", help="Path to ELF")
    parser.add_argument("--bin", default="build/arm/dub_special.bin", help="Path to BIN")
    parser.add_argument("--map", default=None, help="Optional linker .map file to verify")
    parser.add_argument("--require-production", action="store_true", help="Fail closed on SMOKE=1 or missing prod symbols")
    parser.add_argument("--require-nm", action="store_true", help="Fail if arm-none-eabi-nm is unavailable")
    args = parser.parse_args()

    if not os.path.exists(args.elf):
        print(f"ERROR: ELF not found: {args.elf}", file=sys.stderr)
        return 1

    info = parse_elf(args.elf)
    errors: list[str] = []

    # Check sections
    flash_bytes = 0
    ram_static = 0
    vec_addr = None

    for sec in info["sections"]:
        name = sec["name"]
        addr = sec["addr"]
        size = sec["size"]
        flags = sec["flags"]
        if not (flags & SHF_ALLOC) or size == 0:
            continue

        if "uicr" in name.lower() or (0x10001000 <= addr < 0x10002000):
            errors.append(f"Forbidden UICR allocatable section {name!r} at 0x{addr:08x} ({size} B)")

        if name == ".isr_vector":
            vec_addr = addr

        if RAM_START <= addr < (RAM_START + RAM_MAX):
            ram_static += size
        elif APP_FLASH_START <= addr < APP_FLASH_END:
            flash_bytes += size
        else:
            errors.append(f"Section {name!r} at 0x{addr:08x} ({size} B) outside SP-1 FLASH/RAM bounds")

    if vec_addr != APP_FLASH_START:
        errors.append(f".isr_vector expected at 0x{APP_FLASH_START:08x}, found at {vec_addr!r}")

    # Check PT_LOAD segments (LMA physical addresses)
    load_flash = 0
    for seg in info["segments"]:
        paddr = seg["paddr"]
        fsz = seg["filesz"]
        if fsz == 0:
            continue
        if paddr < APP_FLASH_START or (paddr + fsz) > APP_FLASH_END:
            errors.append(
                f"LOAD segment LMA [0x{paddr:08x}..0x{paddr + fsz:08x}) "
                f"violates app FLASH [0x{APP_FLASH_START:08x}..0x{APP_FLASH_END:08x})"
            )
        load_flash += fsz

    if not os.path.exists(args.bin):
        errors.append(f"BIN not found: {args.bin}")
        bin_size = load_flash
    else:
        with open(args.bin, "rb") as bf:
            bin_data = bf.read()
        bin_size = len(bin_data)
        if bin_size < 8:
            errors.append(f"BIN too small ({bin_size} B) for Cortex-M4F vector table")
        else:
            sp, reset_vec = struct.unpack_from("<II", bin_data, 0)
            stack_top = RAM_START + RAM_MAX
            if args.require_production:
                if sp != stack_top:
                    errors.append(
                        f"BIN[0..3] initial SP=0x{sp:08x} invalid (expected exact __StackTop 0x{stack_top:08x})"
                    )
                if bin_size < 250_000:
                    errors.append(
                        f"BIN size {bin_size} B too small for production build (< 250,000 B; likely SMOKE=1)"
                    )
            elif sp < RAM_START or sp > stack_top or (sp & 0x7) != 0:
                errors.append(
                    f"BIN[0..3] initial SP=0x{sp:08x} invalid (expected 8-byte aligned in "
                    f"0x{RAM_START:08x}..0x{stack_top:08x})"
                )
            max_reset = APP_FLASH_START + bin_size if args.require_production else APP_FLASH_END
            if (reset_vec & 0x1) != 1 or not (APP_FLASH_START <= (reset_vec & ~1) < max_reset):
                errors.append(
                    f"BIN[4..7] Reset_Handler=0x{reset_vec:08x} invalid (expected odd Thumb address in "
                    f"0x{APP_FLASH_START:08x}..0x{max_reset:08x})"
                )
            if args.require_production and info["segments"]:
                expected_img = build_elf_lma_image(args.elf, info["segments"])
                if expected_img != bin_data:
                    errors.append("BIN payload does not match ELF PT_LOAD LMA image byte-for-byte")

    if bin_size > APP_FLASH_MAX:
        errors.append(f"BIN size {bin_size} B exceeds 860 KB app limit ({APP_FLASH_MAX} B)")

    ram_with_stack = ram_static + STACK_RESERVE
    if ram_with_stack > RAM_MAX:
        errors.append(f"RAM static ({ram_static} B) + stack ({STACK_RESERVE} B) exceeds 256 KB ({RAM_MAX} B)")

    if args.map:
        check_map(args.map, errors)
        if args.require_production and os.path.exists(args.map):
            with open(args.map, "r", encoding="utf-8", errors="ignore") as mf:
                if "smoke_main.o" in mf.read():
                    errors.append("smoke_main.o detected in production linker map")

    flash_pct = (bin_size / APP_FLASH_MAX) * 100.0
    ram_pct = (ram_with_stack / RAM_MAX) * 100.0

    print("=== dub+special SP-1 Resource Verification ===")
    print(f"Bootloader preserved: 0x00000000 .. 0x0001FFFF (128 KB)")
    print(f"App Flash partition:  0x00020000 .. 0x000F6FFF ({APP_FLASH_MAX // 1024} KB)")
    print(f"NVS storage partition:0x{NVS_START:08X} .. 0x{NVS_END - 1:08X} (32 KB)")
    print(f"Flash (.bin) used:    {bin_size:7d} B / {APP_FLASH_MAX} B ({flash_pct:.2f}%)")
    print(f"RAM static (.data+.bss): {ram_static:6d} B")
    print(f"RAM + 16 KB stack:    {ram_with_stack:7d} B / {RAM_MAX} B ({ram_pct:.2f}%)")
    print(f"RAM free headroom:    {RAM_MAX - ram_with_stack:7d} B")

    check_icache_and_ram_funcs(
        args.elf,
        errors,
        require_nm=args.require_nm,
        require_production=args.require_production,
    )

    if errors:
        print("\nRESOURCE CHECK FAILED:", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1

    print("Status: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
