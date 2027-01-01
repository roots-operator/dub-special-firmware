<p align="center">
  <a href="https://dubspecial.com">
    <img src="https://dubspecial.com/assets/logos/og-card-1200x630.png" alt="( ( ( dub+special ) ) ) — Pocket Dub Instruments for SP-1" width="720">
  </a>
</p>

<p align="center">
  <a href="https://dubspecial.com"><strong>Interactive 3D Manual &amp; Sample Audio</strong></a> &nbsp;·&nbsp;
  <a href="https://dubspecial.com/library"><strong>Library</strong></a> &nbsp;·&nbsp;
  <a href="https://dubspecial.com/studio"><strong>Live 3D Hardware Emulator</strong></a> &nbsp;·&nbsp;
  <a href="https://dubspecial.com/engineers"><strong>Engineering Docs</strong></a>
</p>

# `(   (  ( dub+special )  )   )` — SP-1 Firmware, Emulator & Converter

Unified, clean-room bare-metal **C11** firmware for the **SP-1** (Nordic `nRF52840`, ARM Cortex-M4F @ 64 MHz), plus the full-silicon **`nRF52840` / SP-1 emulator** (`emu/` + `emu/web/`) and the **multi-format audio converter & FAT32 USB Drive manager** (`converter/`). Preserves the stock `128 KB` `T1 + T4` USB bootloader (`0x00000000..0x0001FFFF`), supports standard **FAT32 USB Drive Mode (`•• + Vol−`)** with `/tracks/` (`.mp3` stereo native in Mode 1 with real-time `44.1 → 48 kHz` resampling & ID3v2/ID3v1 tags, plus `.qoa`, `.flac`, `.wav`, `.ima.wav`) and `/stems/<TrackName>/` (`.qoa`, `.flac`, `.wav`, `.ima.wav`, optional `/playlist.json`) as well as read-only stock `ALBUM_PRESENT`, `R1TX`, and `SP1F` v1–v3 playback, and packs all four performance modes plus USB Drive Mode into a single binary.

> **Important Notice — Source-Only Repository & Hardware Risk:**
> - This repository contains **only** the firmware source, linker script, build/ROM scripts, host unit tests, emulator source (`emu/` + `emu/web/`), and converter/FAT32 drive manager code (`converter/`). **No flashing or hardware diagnostic utilities, website assets, or narration media are bundled.**
> - Official stock firmware binaries were never released for the SP-1. Flashing custom firmware overwrites the factory firmware and cannot normally be reversed without SWD hardware access. **Build and use entirely at your own risk.**
> - **Hardware target:** Slim aluminum rectangular enclosure with 4 vertical slide faders and `nRF52840` MCU (not circular soft-touch puck stem players).

---

## Operating Modes (Boot-Only Chords)

Power-on chords are sampled **only at boot** so button combos such as `•• + T1..T4` remain free inside each mode:

| Boot Chord | Mode | Summary |
| --- | --- | --- |
| `T1 + T4` *(at USB plug-in)* | **Stock Bootloader** | Preserved native recovery mode (`LED_TRACK1` solid) |
| `•• + Vol−` *(at boot)* | **USB Drive Mode (FAT32)** | Class-compliant USB Mass Storage (`PID 0x5352`, `bcdDevice 0x0103`, `100 mA` `bMaxPower`). Exposes real FAT32 (`DUBSPECIAL`, `32 KB` clusters) or safe read-only `SP1 SETUP` (`HOW_TO_FORMAT.TXT` + hold `T1 + T2` for `2 s` to quick-format). Wait `1.5 s` calm LED + OS Eject before unplugging |
| `••` *(3 s wake / default)* | **Mode 1 — 4-Way Preamp** | Auto-switching local eMMC `0 dB` master ↔ `48 kHz` playback-only UAC1 USB Audio In (`PID 0x5352`, `10.14` FB + WebHID, zero capture mic-hijack) → mono-low (`< 500 Hz`) / stereo-high `LR4` isolator (`38–250 / 250–500 / 500–3k / 3–20k Hz`), pre-fader Echo sends, Dub Siren, Syndrum, 4-stage Phaser |
| `•• + T1` *(or `T1`)* | **Mode 2 — 4-Track Stem Deck** | 4-stem eMMC playback (`CMD18` async `SPIM3` + `64 KB` 8-slot ring) supporting FAT32 `/stems/<TrackName>/` + `/tracks/`, read-only `SP1F` v1–v3, `R1TX`, and stock `ALBUM_PRESENT`, direct stem faders, unified Mode 1 FX/synth surface, composite `48 kHz` / 16-bit UAC1 Recording Out (`ISOIN 0x88`) + USB-MIDI (`24-PPQN` clock) + WebHID (`PID 0x5353`) |
| `•• + T2` *(or `T2`)* | **Mode 3 — FX & Synths** | Dub Siren, Syndrum, and 24 kHz Lickshot bank + Varispeed Echo & 6-stage stereo Phaser + bidirectional Adaptive UAC1 Audio IN+OUT (`ISOSPLIT=0x0080`) + WebHID (`PID 0x5354`) |
| `•• + T3` *(or `T3`)* | **Mode 4 — MIDI Unit 1** | Class-compliant USB-MIDI 1.0 (`PID 0x5350`, Ch 1) + simultaneous right 3.5 mm TRS Type-A MIDI Out |
| `•• + T4` *(NOT `T1+T4`)* | **Mode 4 — MIDI Unit 2** | Second simultaneous MIDI unit (`PID 0x5351`, Ch 2) for dual-controller setups |

---

## Architecture & Resource Budgets

- **Zero S-Bus RAM functions:** Hot DSP/HAL loops execute from Flash `I-Code` + `2 KB` I-Cache (`ICACHECNF = 1`), all `< 2,048 B`.
- **Audio block size:** `128` stereo frames @ `48 kHz` (`2.67 ms`, `170,667` cycles/block budget).
- **Memory layout (`firmware/ld/nrf52840_sp1.ld`):**
  - App Flash: `0x00020000..0x000F6FFF` (`860 KB` max)
  - NVS partition: `0x000F7000..0x000FEFFF` (`32 KB`, scratch-compacted)
  - Reserved page: `0x000FF000..0x000FFFFF` (`4 KB`)
  - SRAM: `256 KB` (`16 KB` stack budget reserved and enforced by `tools/verify_resources.py`)
- **Zero proprietary SDK blobs:** Clean-room C11 register definitions (`firmware/bsp/nrf52840_regs.h`). The `CYBT-353027-02` Bluetooth module runs its untouched factory firmware over `UART0`.

---

## Prerequisites

- **ARM Toolchain:** `arm-none-eabi-gcc` (with `arm-none-eabi-objcopy`, `arm-none-eabi-size`, `arm-none-eabi-nm`)
- **Host C Compiler:** `cc` (`clang` or `gcc`) with AddressSanitizer + UBSan (disable via `SANITIZE=0` if unavailable)
- **Build Tools:** GNU `make`, Python 3 (stdlib only)

---

## Build & Verify

```bash
# Run host C unit tests (DSP, Modes 1-4, UAC1, WICED HCI, NVS, WebHID protocol)
make test

# Build production firmware + enforce Flash/SRAM/I-Cache/stack/vector-table budgets
make firmware

# Optional: build minimal BSP/HAL smoke firmware into build/arm-smoke/
make firmware SMOKE=1

# Optional: include the modal spring reverb engine (compiled OFF by default)
make firmware CONFIG_DUBSPECIAL_ENABLE_SPRING_REVERB=1

# Regenerate deterministic Mode 3 Flash sample ROM (firmware/dsp/pad_rom_data.h)
make gen-pads

# Run the native nRF52840 / SP-1 emulator against build/arm/dub_special.bin
make test-emu

# Build the browser WebAssembly emulator module (build/emu/sp1-emu.wasm; requires clang wasm32 + wasm-ld)
make emu-wasm

# Clean build artifacts
make clean
```

### Build Outputs

- `build/arm/dub_special.bin` — Raw binary linked at `0x00020000`
- `build/arm/dub_special.hex` — Intel HEX (for SWD / J-Link workflows)
- `build/arm/dub_special.elf` — Linked ELF with debug symbols
- `build/arm/dub_special.map` — Linker memory map (audited by `tools/verify_resources.py`)

---

## Repository Layout

| Path | Contents |
| --- | --- |
| `firmware/app/` | Main runtime loop (`main.c`) and `SMOKE=1` entry (`smoke_main.c`) |
| `firmware/bsp/` | Startup vector table, clocks/GPIO/power/WDT BSP, clean-room `nRF52840` registers |
| `firmware/dsp/` | 4-way LR4 crossover, Varispeed Space Echo, Dub Siren, Syndrum, TPT Phaser/SVF, Lickshot bank + ROM |
| `firmware/hal/` | I2S/`CS42L42`/`TAS2505`, SAADC, PWM LEDs, `BQ24232` charger, eMMC `SPIM3`, NVS, UAC1, USB-MIDI 1.0, USB MSC BOT+SCSI (`•• + Vol−`), TRS MIDI, WebHID telemetry, `CYBT` WICED-HCI |
| `firmware/ld/` | `nRF52840` SP-1 linker script (`0x00020000` origin) |
| `firmware/modes/` | Modes 1–4 state machines, FAT32 eMMC reader, read-only `SP1F`/`R1TX` readers, and shared streaming deck |
| `firmware/ui/` | Button ladder gesture engine, soft-takeover fader pickup, PWM LED views |
| `emu/` | Pure C11 ARM Cortex-M4F + `nRF52840` SoC + SP-1 board emulator (`cm4_core`, `nrf52840_soc`, `sp1_board`, `sp1_emu_wasm`, `sp1_emu_cli`) |
| `emu/web/` | Browser AudioWorklet, sliding eMMC Worker, and `/emu` app controller (`sp1-emu-worklet.js`, `sp1-emu-emmc-worker.js`, `sp1-emu-app.js`) |
| `converter/` | Pure-JS multi-format codecs (QOA, WAV, FLAC, IMA-ADPCM, 8-ch stem WAV), Web Worker, FAT32 USB Drive folder/sync manager (`sp1-fat32-drive.js`), UI controller, and `convert_dubstems.py` CLI |
| `tools/` | `verify_resources.py` (budget & symbol gate) and `gen_pad_rom.py` (ROM generator) |
| `tests/` | Host hardware simulator + DSP, Modes, and UAC1/CYBT C verification suites |

---

## USB Vendor / Product ID Notice (`pid.codes`)

`VID 0x1209` / `PID 0x5350` (`"dub+special SP-1 #1"`), `PID 0x5351` (`"dub+special SP-1 #2"`), `PID 0x5352` (Mode 1 playback-only UAC1 + `10.14` feedback + WebHID, and `"dub+special SP-1 Drive"` `bcdDevice 0x0103`, `bMaxPower = 50` / `100 mA` USB Mass Storage BOT+SCSI in `•• + Vol−` USB Drive Mode), `PID 0x5353` (Mode 2 composite 48 kHz / 16-bit UAC1 Recording Out + USB-MIDI + WebHID), and `PID 0x5354` (Mode 3 bidirectional Adaptive UAC1 Audio IN+OUT + WebHID) in `firmware/hal/hal_usbd_midi1.h`, `firmware/hal/hal_usbd_uac1.h`, and `firmware/hal/hal_usbd_msc.h` are **local development IDs only** and are **not yet registered on `pid.codes`**. Do not ship public prebuilt binaries or commercial hardware using these IDs until officially assigned PIDs are merged.

---

## License

Licensed under the **MIT License (`MIT`)** — see [`LICENSE`](LICENSE). Third-party references and community attributions are preserved in [`ATTRIBUTIONS.md`](ATTRIBUTIONS.md).
