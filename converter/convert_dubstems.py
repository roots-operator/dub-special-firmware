#!/usr/bin/env python3
"""Batch-convert 5-stem (.m4a) folders to SP-1-ready 4-stem audio.

- For 5-stem folders (drums, bass, riddim, horns, vocals): sums riddim + horns
  at unity gain with transparent peak limiting (limit=0.99, level=disabled).
- For 4-stem instrumental folders (drums, bass, riddim, horns): keeps riddim
  and horns separate so all 4 SP-1 faders stay active.
- Outputs either a single 8-channel 24-bit 48 kHz signed PCM WAV (`sp1-wav`,
  ready for solderless.engineering Stem Loader) or 4 separate stereo WAVs
  (`4-stems`).
"""

from __future__ import annotations

import argparse
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
FFMPEG = os.environ.get("FFMPEG") or shutil.which("ffmpeg") or "ffmpeg"
FFPROBE = os.environ.get("FFPROBE") or shutil.which("ffprobe") or "ffprobe"
DEFAULT_SRC = os.environ.get(
    "DUBSTEMS_SRC", str(Path.home() / "Music" / "Stems")
)
DEFAULT_OUT = os.environ.get("DUBSTEMS_OUT", str(REPO_ROOT / "stems_sp1"))

FRAMES_PER_SECTOR = 340
SECTOR_SIZE = 8192
SAMPLE_RATE = 48000
EST_TRANSFER_BPS = 135_000  # ~135 KB/s max stock TE firmware USB transfer rate

# R1 16 KiB A/B Superblock ("SP1R1IDX" v2) — matches firmware/modes/emmc_r1_index.h
R1_MAX_SONGS = 128
R1_SB_MAGIC = b"SP1R1IDX"
R1_SB_VERSION = 2
R1_SB_BYTES = 16384
R1_SB_HDR_BYTES = 512
R1_SB_ENTRY_BYTES = 124
R1_SB_PRIMARY_8K = 0x75F00
R1_SB_BACKUP_8K = 0x75F02
R1_SB_PRIMARY_LBA = R1_SB_PRIMARY_8K * 16
R1_SB_BACKUP_LBA = R1_SB_BACKUP_8K * 16
R1_DATA_BASE_WIPED_LBA = 0x000010
R1_SB_FLAG_WIPED_STOCK = 1 << 0
R1_SB_FLAG_HAS_STOCK_SECTOR0 = 1 << 1
R1_CODEC_IDS = {"stock": 0, "wav": 1, "ima": 2, "qoa": 3, "flac": 4, "sp1f": 5}

# Standard QOA dequantization table (matches firmware/modes/r1_codec_qoa.c)
_QOA_QUANT_TAB = (
    7, 7, 7, 5, 5, 3, 3, 1,
    0, 0, 2, 2, 4, 4, 6, 6, 6,
)
_QOA_SCALEFACTOR_TAB = (
    1, 7, 21, 45, 84, 138, 211, 304,
    421, 562, 731, 928, 1157, 1419, 1715, 2048,
)
_QOA_RECIP_TAB = (
    65536, 9363, 3121, 1457, 781, 475, 311, 216,
    156, 117, 90, 71, 57, 47, 39, 32,
)
_QOA_DEQUANT_TAB = tuple(
    tuple(
        (int((sf * q + 0.5) if q >= 0 else (sf * q - 0.5)))
        for q in (0.75, -0.75, 2.5, -2.5, 4.5, -4.5, 7.0, -7.0)
    )
    for sf in _QOA_SCALEFACTOR_TAB
)
_QOA_SLICE_LEN = 20
_QOA_SLICES_PER_FRAME = 256
_QOA_FRAME_LEN = _QOA_SLICE_LEN * _QOA_SLICES_PER_FRAME


def r1_superblock_compute_crc(sb16k: bytes | bytearray) -> int:
    """IEEE CRC-32 across 16 KiB superblock with crc32_ieee field [32:36] zeroed."""
    if len(sb16k) != R1_SB_BYTES:
        raise ValueError(f"Superblock must be {R1_SB_BYTES} bytes, got {len(sb16k)}")
    buf = bytearray(sb16k)
    buf[32:36] = b"\x00\x00\x00\x00"
    return zlib.crc32(buf) & 0xFFFFFFFF


def _utf8_fixed(text: str, size: int = 28) -> bytes:
    raw = (text or "").encode("utf-8", errors="replace")[: size - 1]
    return raw + b"\x00" * (size - len(raw))


def build_r1_superblock(
    songs: list[dict],
    seq_gen: int = 1,
    wipe_stock: bool = True,
    stock_album_len_sectors: int = 0,
    data_next_lba512: int | None = None,
) -> bytes:
    """Build a byte-exact 16,384 B SP1R1IDX v2 superblock matching emmc_r1_index.h."""
    if len(songs) > R1_MAX_SONGS:
        raise ValueError(f"Too many R1 songs ({len(songs)} > {R1_MAX_SONGS})")
    if not wipe_stock and stock_album_len_sectors > R1_SB_PRIMARY_8K:
        raise ValueError("Preserved stock album collides with R1 superblock at 0x75F00")

    flags = R1_SB_FLAG_WIPED_STOCK if wipe_stock else R1_SB_FLAG_HAS_STOCK_SECTOR0
    data_base = R1_DATA_BASE_WIPED_LBA if wipe_stock else max(R1_DATA_BASE_WIPED_LBA, stock_album_len_sectors * 16)
    max_end = data_base
    sb = bytearray(R1_SB_BYTES)

    for idx, song in enumerate(songs):
        codec = song["codec"]
        codec_id = R1_CODEC_IDS[codec] if isinstance(codec, str) else int(codec)
        lbas = list(song.get("stream_lba512", [0, 0, 0, 0]))
        sizes = list(song.get("stream_bytes", [0, 0, 0, 0]))
        lbas = (lbas + [0, 0, 0, 0])[:4]
        sizes = (sizes + [0, 0, 0, 0])[:4]
        for lba, sz in zip(lbas, sizes):
            if lba > 0 and sz > 0:
                end_lba = lba + (sz + 511) // 512
                if end_lba > R1_SB_PRIMARY_LBA:
                    raise ValueError(f"Song {idx} overflows R1 data limit (end LBA {end_lba} > {R1_SB_PRIMARY_LBA})")
                if end_lba > max_end:
                    max_end = end_lba

        artist_b = _utf8_fixed(song.get("artist", ""), 28)
        title_b = _utf8_fixed(song.get("title", ""), 28)
        entry_no_crc = struct.pack(
            "<BBBBIIHH4I4I28s28sII12x",
            codec_id & 0xFF,
            int(song.get("stream_count", 1)) & 0xFF,
            int(song.get("channels_per_str", 2)) & 0xFF,
            int(song.get("bits_per_sample", 16)) & 0xFF,
            int(song.get("sample_rate", SAMPLE_RATE)) & 0xFFFFFFFF,
            int(song.get("total_frames", 0)) & 0xFFFFFFFF,
            int(song.get("block_param", 0)) & 0xFFFF,
            int(song.get("bpm_x100", 0)) & 0xFFFF,
            lbas[0], lbas[1], lbas[2], lbas[3],
            sizes[0], sizes[1], sizes[2], sizes[3],
            artist_b,
            title_b,
            int(song.get("flags", 0)) & 0xFFFFFFFF,
            0,
        )
        assert len(entry_no_crc) == R1_SB_ENTRY_BYTES
        entry_crc = zlib.crc32(entry_no_crc) & 0xFFFFFFFF
        off = R1_SB_HDR_BYTES + idx * R1_SB_ENTRY_BYTES
        sb[off : off + R1_SB_ENTRY_BYTES] = entry_no_crc
        struct.pack_into("<I", sb, off + 108, entry_crc)

    next_lba = max_end if data_next_lba512 is None else int(data_next_lba512)
    struct.pack_into(
        "<8sIIIIIHHI",
        sb,
        0,
        R1_SB_MAGIC,
        R1_SB_VERSION,
        flags,
        seq_gen & 0xFFFFFFFF,
        data_base & 0xFFFFFFFF,
        next_lba & 0xFFFFFFFF,
        len(songs),
        0,
        0,
    )
    crc = r1_superblock_compute_crc(sb)
    struct.pack_into("<I", sb, 32, crc)
    return bytes(sb)


def validate_r1_superblock(sb16k: bytes) -> dict:
    """Validate an SP1R1IDX v2 superblock and return parsed header fields."""
    if len(sb16k) != R1_SB_BYTES:
        raise ValueError(f"Expected {R1_SB_BYTES} bytes, got {len(sb16k)}")
    magic, ver, flags, seq_gen, base_lba, next_lba, num_songs, _, stored_crc = struct.unpack_from(
        "<8sIIIIIHHI", sb16k, 0
    )
    if magic != R1_SB_MAGIC:
        raise ValueError(f"Bad superblock magic: {magic!r}")
    if ver != R1_SB_VERSION:
        raise ValueError(f"Unsupported superblock version: {ver}")
    if num_songs > R1_MAX_SONGS:
        raise ValueError(f"Too many songs: {num_songs}")
    calc_crc = r1_superblock_compute_crc(sb16k)
    if calc_crc != stored_crc:
        raise ValueError(f"CRC mismatch: stored=0x{stored_crc:08x} calc=0x{calc_crc:08x}")
    return {
        "version": ver,
        "flags": flags,
        "seq_gen": seq_gen,
        "data_base_lba512": base_lba,
        "data_next_lba512": next_lba,
        "num_songs": num_songs,
        "crc32_ieee": stored_crc,
    }


def _qoa_lms_predict(hist: list[int], weights: list[int]) -> int:
    pred = weights[0] * hist[0] + weights[1] * hist[1] + weights[2] * hist[2] + weights[3] * hist[3]
    return pred >> 13


def _qoa_lms_update(hist: list[int], weights: list[int], sample: int, residual: int) -> None:
    delta = residual >> 4
    for i in range(4):
        weights[i] += -delta if hist[i] < 0 else delta
    hist[0], hist[1], hist[2], hist[3] = hist[1], hist[2], hist[3], sample


def encode_qoa_bytes(samples_i16: list[int] | tuple[int, ...], channels: int, sample_rate: int = SAMPLE_RATE) -> bytes:
    """Pure-Python standard QOA encoder matching firmware/modes/r1_codec_qoa.c bit-for-bit."""
    if channels < 1 or channels > 8:
        raise ValueError(f"Unsupported QOA channels: {channels}")
    total_frames = len(samples_i16) // channels
    if total_frames <= 0:
        raise ValueError("Empty PCM buffer")
    out = bytearray(struct.pack(">4sI", b"qoaf", total_frames))
    hists = [[0, 0, 0, 0] for _ in range(channels)]
    weights = [[0, 0, -1 << 13, 1 << 14] for _ in range(channels)]
    prev_sf = [0] * channels

    frame_off = 0
    while frame_off < total_frames:
        frame_len = min(_QOA_FRAME_LEN, total_frames - frame_off)
        slices_per_ch = (frame_len + _QOA_SLICE_LEN - 1) // _QOA_SLICE_LEN
        frame_size = 8 + channels * (16 + slices_per_ch * 8)
        out.extend(struct.pack(">BBBBHH", channels, (sample_rate >> 16) & 0xFF, (sample_rate >> 8) & 0xFF, sample_rate & 0xFF, frame_len, frame_size))
        for c in range(channels):
            for k in range(4):
                hists[c][k] = max(-32768, min(32767, hists[c][k]))
                weights[c][k] = max(-32768, min(32767, weights[c][k]))
            out.extend(struct.pack(">4h4h", *hists[c], *weights[c]))

        for si in range(0, frame_len, _QOA_SLICE_LEN):
            slen = min(_QOA_SLICE_LEN, frame_len - si)
            for c in range(channels):
                ch_s = [samples_i16[(frame_off + si + k) * channels + c] for k in range(slen)]
                best_rank = 1 << 62
                best_slice = 0
                best_hist = hists[c]
                best_w = weights[c]
                best_sf = prev_sf[c]
                for sfi in range(16):
                    sf = (sfi + prev_sf[c]) & 0x0F
                    th = list(hists[c])
                    tw = list(weights[c])
                    slice_val = sf << 60
                    recip = _QOA_RECIP_TAB[sf]
                    dq_row = _QOA_DEQUANT_TAB[sf]
                    rank = 0
                    for k, samp in enumerate(ch_s):
                        pred = _qoa_lms_predict(th, tw)
                        res = samp - pred
                        # Exact reference qoa_div() symmetric round-away-from-zero
                        scaled = (res * recip + (1 << 15)) >> 16
                        scaled += (1 if res > 0 else (-1 if res < 0 else 0)) - (1 if scaled > 0 else (-1 if scaled < 0 else 0))
                        if scaled < -8:
                            scaled = -8
                        elif scaled > 8:
                            scaled = 8
                        qi = _QOA_QUANT_TAB[scaled + 8]
                        dq = dq_row[qi]
                        rec = pred + dq
                        if rec > 32767:
                            rec = 32767
                        elif rec < -32768:
                            rec = -32768
                        _qoa_lms_update(th, tw, rec, dq)
                        # Reference qoa.h LMS weight-overflow penalty
                        wp = ((tw[0] * tw[0] + tw[1] * tw[1] + tw[2] * tw[2] + tw[3] * tw[3]) >> 18) - 0x8FF
                        if wp > 0:
                            rank += wp * wp
                        err = samp - rec
                        rank += err * err
                        if rank >= best_rank:
                            break
                        slice_val |= qi << ((19 - k) * 3)
                    if rank < best_rank:
                        best_rank = rank
                        best_slice = slice_val
                        best_hist = th
                        best_w = tw
                        best_sf = sf
                hists[c] = best_hist
                weights[c] = best_w
                prev_sf[c] = best_sf
                out.extend(struct.pack(">Q", best_slice))
        frame_off += frame_len
    return bytes(out)


def probe_duration(path: str) -> float:
    out = subprocess.check_output(
        [
            FFPROBE,
            "-v",
            "error",
            "-show_entries",
            "format=duration",
            "-of",
            "default=noprint_wrappers=1:nokey=1",
            path,
        ],
        text=True,
    ).strip()
    return float(out)


def safe_filename(rel_path: str) -> str:
    name = rel_path.replace(os.sep, " - ")
    name = re.sub(r'[<>:"/\\|?*]+', "_", name).strip()
    return re.sub(r"\s+", " ", name)


def discover_songs(src_root: str) -> list[dict]:
    songs: list[dict] = []
    if not os.path.isdir(src_root):
        raise FileNotFoundError(f"Source directory not found: {src_root}")

    for dp, dn, fn in os.walk(src_root):
        dn[:] = sorted(d for d in dn if not d.startswith("."))
        stems: dict[str, str] = {}
        for f in sorted(fn):
            if f.startswith("."):
                continue
            low = f.lower()
            if low.endswith(".m4a"):
                stem_name = os.path.splitext(low)[0]
                stems[stem_name] = os.path.join(dp, f)
        if not stems:
            continue

        rel = os.path.relpath(dp, src_root)
        sample_file = next(iter(stems.values()))
        duration = probe_duration(sample_file)
        is_five = {"drums", "bass", "riddim", "horns", "vocals"}.issubset(stems.keys())
        is_four_inst = (
            {"drums", "bass", "riddim", "horns"}.issubset(stems.keys())
            and "vocals" not in stems
        )
        songs.append(
            {
                "rel": rel,
                "dir": dp,
                "stems": stems,
                "duration": duration,
                "kind": "5-stem" if is_five else ("4-stem-inst" if is_four_inst else f"{len(stems)}-stem"),
            }
        )
    return songs


def wav_verify_sp1(path: str) -> dict:
    """Port of solderless.engineering/stemloader/js/wav-converter.js wavVerify()."""
    file_size = os.path.getsize(path)
    with open(path, "rb") as f:
        header = f.read(12)
        if len(header) < 12 or header[0:4] != b"RIFF" or header[8:12] != b"WAVE":
            raise ValueError("Not a RIFF/WAVE file")

        fmt = None
        data_size = 0
        offset = 12
        while offset + 8 <= file_size:
            f.seek(offset)
            chunk_hdr = f.read(8)
            if len(chunk_hdr) < 8:
                break
            cid = chunk_hdr[0:4]
            csize = struct.unpack("<I", chunk_hdr[4:8])[0]
            if cid == b"fmt ":
                body = f.read(min(csize, 64))
                af = struct.unpack_from("<H", body, 0)[0]
                num_ch = struct.unpack_from("<H", body, 2)[0]
                sr = struct.unpack_from("<I", body, 4)[0]
                bps = struct.unpack_from("<H", body, 14)[0]
                sub_fmt = (
                    struct.unpack_from("<H", body, 24)[0]
                    if af == 0xFFFE and csize >= 40 and len(body) >= 26
                    else None
                )
                fmt = {
                    "audioFormat": af,
                    "subFormat": sub_fmt,
                    "numChannels": num_ch,
                    "sampleRate": sr,
                    "bitsPerSample": bps,
                }
            elif cid == b"data":
                data_size = csize
            offset += 8 + csize + (csize % 2)

    if not fmt:
        raise ValueError("No fmt chunk")
    if not data_size:
        raise ValueError("No data chunk")

    ef = fmt["subFormat"] if fmt["audioFormat"] == 0xFFFE else fmt["audioFormat"]
    if ef != 1:
        raise ValueError(f"Audio format must be PCM (got 0x{ef:x})")
    if fmt["bitsPerSample"] != 24:
        raise ValueError(f"Bit depth must be 24 (got {fmt['bitsPerSample']})")
    if fmt["sampleRate"] != SAMPLE_RATE:
        raise ValueError(f"Sample rate must be {SAMPLE_RATE} Hz (got {fmt['sampleRate']})")
    if fmt["numChannels"] != 8:
        raise ValueError(f"Expected 8 channels (got {fmt['numChannels']})")

    total_frames = data_size // (fmt["numChannels"] * 3)
    sectors = math.ceil(total_frames / FRAMES_PER_SECTOR)
    sp1_bytes = sectors * SECTOR_SIZE
    return {
        "fmt": fmt,
        "file_size": file_size,
        "data_size": data_size,
        "total_frames": total_frames,
        "duration": total_frames / SAMPLE_RATE,
        "sectors": sectors,
        "sp1_bytes": sp1_bytes,
        "est_upload_min": sp1_bytes / EST_TRANSFER_BPS / 60.0,
    }


def resolve_plan(song: dict, order_5: list[str]) -> list[tuple[str, list[str]]]:
    stems = song["stems"]
    if song["kind"] == "5-stem":
        slots: list[tuple[str, list[str]]] = []
        for slot in order_5:
            if slot == "riddim_horns":
                slots.append(("riddim_horns", [stems["riddim"], stems["horns"]]))
            elif slot in stems:
                slots.append((slot, [stems[slot]]))
            else:
                raise ValueError(f"Unknown slot '{slot}' for 5-stem song '{song['rel']}'")
        if len(slots) != 4:
            raise ValueError(f"Expected 4 slots in --order, got {len(slots)}")
        return slots

    if song["kind"] == "4-stem-inst":
        return [
            ("drums", [stems["drums"]]),
            ("bass", [stems["bass"]]),
            ("riddim", [stems["riddim"]]),
            ("horns", [stems["horns"]]),
        ]

    raise ValueError(f"Unsupported stem layout ({song['kind']}) in '{song['rel']}': {sorted(stems)}")


def build_filter_for_slot(input_indices: list[int], label: str) -> str:
    if len(input_indices) == 1:
        idx = input_indices[0]
        return f"[{idx}:a]aformat=sample_fmts=fltp:sample_rates={SAMPLE_RATE}:channel_layouts=stereo[{label}]"
    prep = []
    refs = []
    for k, idx in enumerate(input_indices):
        tag = f"{label}_in{k}"
        prep.append(f"[{idx}:a]aformat=sample_fmts=fltp:sample_rates={SAMPLE_RATE}:channel_layouts=stereo[{tag}]")
        refs.append(f"[{tag}]")
    mix = (
        f"{''.join(refs)}amix=inputs={len(refs)}:duration=longest:"
        f"dropout_transition=0:normalize=0,alimiter=limit=0.99:level=disabled[{label}]"
    )
    return ";".join(prep + [mix])


def convert_song(song: dict, out_dir: str, order_5: list[str], fmt: str) -> list[str]:
    plan = resolve_plan(song, order_5)
    base_name = safe_filename(song["rel"])

    if fmt == "sp1-wav":
        os.makedirs(out_dir, exist_ok=True)
        out_path = os.path.join(out_dir, f"{base_name}.wav")

        cmd = [FFMPEG, "-hide_banner", "-loglevel", "error", "-y"]
        filters: list[str] = []
        slot_labels: list[str] = []
        in_idx = 0
        for i, (slot_name, files) in enumerate(plan):
            idxs = []
            for fp in files:
                cmd.extend(["-i", fp])
                idxs.append(in_idx)
                in_idx += 1
            lbl = f"s{i}"
            slot_labels.append(f"[{lbl}]")
            filters.append(build_filter_for_slot(idxs, lbl))

        filters.append(f"{''.join(slot_labels)}amerge=inputs=4[out]")
        cmd.extend(
            [
                "-filter_complex",
                ";".join(filters),
                "-map",
                "[out]",
                "-c:a",
                "pcm_s24le",
                "-ar",
                str(SAMPLE_RATE),
                "-ac",
                "8",
                out_path,
            ]
        )

        print(f"Converting [{song['kind']}] {song['rel']}")
        print(f"  Slots: {' | '.join(f'F{i+1}={name}' for i, (name, _) in enumerate(plan))}")
        subprocess.check_call(cmd)

        info = wav_verify_sp1(out_path)
        size_mb = info["file_size"] / (1024 * 1024)
        print(
            f"  OK -> {out_path}\n"
            f"     {info['duration']/60:.2f} min | {size_mb:.1f} MB | "
            f"{info['sectors']} sectors | ~{info['est_upload_min']:.1f} min upload @135 KB/s | "
            f"wavVerify=PASS (fmt=0x{info['fmt']['audioFormat']:x}, 24-bit, 48 kHz, 8ch)"
        )
        return [out_path]

    # fmt == "4-stems": 4 separate stereo 24-bit 48 kHz WAVs per song folder
    song_out_dir = os.path.join(out_dir, base_name)
    os.makedirs(song_out_dir, exist_ok=True)
    outputs: list[str] = []
    print(f"Converting [{song['kind']}] {song['rel']} -> 4 stereo WAVs")
    for i, (slot_name, files) in enumerate(plan):
        out_path = os.path.join(song_out_dir, f"{i+1}_{slot_name}.wav")
        cmd = [FFMPEG, "-hide_banner", "-loglevel", "error", "-y"]
        for fp in files:
            cmd.extend(["-i", fp])
        flt = build_filter_for_slot(list(range(len(files))), "out")
        cmd.extend(
            [
                "-filter_complex",
                flt,
                "-map",
                "[out]",
                "-c:a",
                "pcm_s24le",
                "-ar",
                str(SAMPLE_RATE),
                "-ac",
                "2",
                out_path,
            ]
        )
        subprocess.check_call(cmd)
        outputs.append(out_path)
        print(f"  F{i+1}={slot_name:<12} -> {out_path}")
    return outputs


def format_mmss(sec: float) -> str:
    m = int(sec // 60)
    s = int(sec % 60)
    return f"{m:2d}:{s:02d}"


def main() -> int:
    parser = argparse.ArgumentParser(description="Convert 5-stem .m4a packs to SP-1 4-stem WAV")
    parser.add_argument("--src", default=DEFAULT_SRC, help="Source stems root directory")
    parser.add_argument("--out", default=DEFAULT_OUT, help="Output directory")
    parser.add_argument("--list", action="store_true", help="List discovered songs and sizes")
    parser.add_argument("--match", action="append", default=[], help="Case-insensitive substring filter (repeatable)")
    parser.add_argument("--all", action="store_true", help="Convert all discovered songs")
    parser.add_argument(
        "--order",
        default="drums,bass,riddim_horns,vocals",
        help="Comma-separated slot order for 5-stem songs (default: drums,bass,riddim_horns,vocals)",
    )
    parser.add_argument(
        "--format",
        choices=["sp1-wav", "4-stems"],
        default="sp1-wav",
        help="Output format (default: sp1-wav)",
    )
    parser.add_argument(
        "--codec",
        choices=["qoa", "wav", "ima", "flac"],
        default="qoa",
        help="R1 codec for --r1 / --r1-image (default: qoa)",
    )
    parser.add_argument(
        "--headroom-db",
        type=float,
        default=0.0,
        help="Optional preamp headroom gain in dB (default: 0.0 bit-accurate)",
    )
    stock_grp = parser.add_mutually_exclusive_group()
    stock_grp.add_argument(
        "--wipe-stock",
        action="store_true",
        default=True,
        help="Wipe stock JIK region for maximum R1 space (default ON)",
    )
    stock_grp.add_argument(
        "--preserve-stock",
        action="store_true",
        help="Preserve stock JIK region when writing R1 superblock",
    )
    parser.add_argument(
        "--r1",
        action="store_true",
        help="Emit R1 codec stream(s) + r1_index.json manifest",
    )
    parser.add_argument(
        "--r1-image",
        default="",
        help="Pack converted R1 song(s) + 16 KiB SP1R1IDX superblock to path",
    )
    args = parser.parse_args()
    wipe_stock = not args.preserve_stock

    order_5 = [x.strip().lower() for x in args.order.split(",") if x.strip()]
    songs = discover_songs(args.src)

    if args.match:
        pats = [m.lower() for m in args.match]
        songs = [s for s in songs if any(p in s["rel"].lower() for p in pats)]

    if args.list or (not args.match and not args.all):
        total_sec = 0.0
        total_sectors = 0
        for s in songs:
            sec = s["duration"]
            frames = int(sec * SAMPLE_RATE)
            sectors = math.ceil(frames / FRAMES_PER_SECTOR)
            mb = frames * 24 / (1024 * 1024)
            total_sec += sec
            total_sectors += sectors
            print(f"{s['kind']:<11} {format_mmss(sec)}  {mb:6.1f} MB  {sectors:6d} sec  {s['rel']}")
        total_gb = total_sec * 1.152 / 1024.0
        print(f"\nTOTAL: {len(songs)} songs | {total_sec/60:.1f} min | ~{total_gb:.2f} GB | {total_sectors} sectors")
        print("SP-1 capacity: ~28.5 min free with Preserve JIK (~56 min total without JIK).")
        if not args.list:
            print("\nPass --match <text> or --all to convert.")
        return 0

    if not songs:
        print("No matching songs found.", file=sys.stderr)
        return 1

    if args.r1 or args.r1_image:
        import json

        os.makedirs(args.out, exist_ok=True)
        r1_entries: list[dict] = []
        cur_lba = R1_DATA_BASE_WIPED_LBA if wipe_stock else 0x38EE5 * 16
        img_chunks: list[tuple[int, bytes]] = []
        vol_filter = (
            f",volume={math.pow(10.0, args.headroom_db / 20.0):.6f}"
            if abs(args.headroom_db) > 1e-6
            else ""
        )
        for s in songs:
            plan = resolve_plan(s, order_5)
            base_name = safe_filename(s["rel"])
            lbas = [0, 0, 0, 0]
            sizes = [0, 0, 0, 0]
            for i, (slot_name, files) in enumerate(plan):
                cmd = [FFMPEG, "-hide_banner", "-loglevel", "error", "-y"]
                for fp in files:
                    cmd.extend(["-i", fp])
                flt = build_filter_for_slot(list(range(len(files))), "out")
                if vol_filter:
                    flt += f";[out]{vol_filter.lstrip(',')}[outv]"
                    out_lbl = "[outv]"
                else:
                    out_lbl = "[out]"
                if args.codec == "qoa":
                    raw_pcm = subprocess.check_output(
                        cmd + ["-filter_complex", flt, "-map", out_lbl, "-f", "s16le", "-ar", str(SAMPLE_RATE), "-ac", "2", "-"]
                    )
                    samples = struct.unpack(f"<{len(raw_pcm) // 2}h", raw_pcm)
                    blob = encode_qoa_bytes(samples, channels=2, sample_rate=SAMPLE_RATE)
                    ext = "qoa"
                elif args.codec == "wav":
                    out_p = os.path.join(args.out, f"{base_name}_{i+1}_{slot_name}.wav")
                    subprocess.check_call(
                        cmd + ["-filter_complex", flt, "-map", out_lbl, "-c:a", "pcm_s16le", "-ar", str(SAMPLE_RATE), "-ac", "2", out_p]
                    )
                    blob = Path(out_p).read_bytes()
                    ext = "wav"
                elif args.codec == "ima":
                    out_p = os.path.join(args.out, f"{base_name}_{i+1}_{slot_name}.ima.wav")
                    subprocess.check_call(
                        cmd + ["-filter_complex", flt, "-map", out_lbl, "-c:a", "adpcm_ima_wav", "-blocksize", "512", "-ar", str(SAMPLE_RATE), "-ac", "2", out_p]
                    )
                    blob = Path(out_p).read_bytes()
                    ext = "ima.wav"
                else:
                    out_p = os.path.join(args.out, f"{base_name}_{i+1}_{slot_name}.flac")
                    subprocess.check_call(
                        cmd + ["-filter_complex", flt, "-map", out_lbl, "-c:a", "flac", "-sample_fmt", "s16", "-frame_size", "512", "-ar", str(SAMPLE_RATE), "-ac", "2", out_p]
                    )
                    blob = Path(out_p).read_bytes()
                    ext = "flac"
                if args.codec == "qoa":
                    Path(os.path.join(args.out, f"{base_name}_{i+1}_{slot_name}.{ext}")).write_bytes(blob)
                lbas[i] = cur_lba
                sizes[i] = len(blob)
                img_chunks.append((cur_lba, blob))
                cur_lba += (len(blob) + 511) // 512
            parts = s["rel"].split(os.sep)
            artist = parts[0] if len(parts) > 1 else "Unknown"
            title = parts[-1]
            r1_entries.append({
                "codec": args.codec,
                "stream_count": 4,
                "channels_per_str": 2,
                "bits_per_sample": 16,
                "sample_rate": SAMPLE_RATE,
                "total_frames": int(s["duration"] * SAMPLE_RATE),
                "block_param": 512 if args.codec in ("ima", "flac") else 0,
                "bpm_x100": 0,
                "stream_lba512": lbas,
                "stream_bytes": sizes,
                "artist": artist,
                "title": title,
            })
        sb = build_r1_superblock(r1_entries, seq_gen=1, wipe_stock=wipe_stock, data_next_lba512=cur_lba)
        Path(os.path.join(args.out, "r1_superblock.bin")).write_bytes(sb)
        Path(os.path.join(args.out, "r1_index.json")).write_text(
            json.dumps({"wipe_stock": wipe_stock, "codec": args.codec, "songs": r1_entries}, indent=2) + "\n",
            encoding="utf-8",
        )
        print(f"Wrote R1 superblock ({len(sb)} B, {len(r1_entries)} songs, codec={args.codec}, wipe_stock={wipe_stock})")
        if args.r1_image:
            img_path = Path(args.r1_image)
            img_path.parent.mkdir(parents=True, exist_ok=True)
            with open(img_path, "wb") as f:
                for lba, blob in img_chunks:
                    f.seek(lba * 512)
                    f.write(blob)
                f.seek(R1_SB_PRIMARY_LBA * 512)
                f.write(sb)
                f.seek(R1_SB_BACKUP_LBA * 512)
                f.write(sb)
            print(f"Packed sparse R1 eMMC image -> {img_path}")
        return 0

    for s in songs:
        convert_song(s, args.out, order_5, args.format)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
