# Attributions & License Compliance (`dub+special SP-1` Firmware)

This repository (`dub+special` SP-1 bare-metal C11 firmware) is licensed under the **MIT License (`MIT`)** (see [`LICENSE`](LICENSE)) — freely usable, modifiable, distributable, and commercially usable with required copyright and license notice.

All firmware, BSP, HAL, and DSP components in `firmware/` are clean-room C11 implementations written for the SP-1 (Nordic nRF52840). Where hardware pinouts, electrical findings, protocol layouts, or original DSP designs draw from vetted references (all MIT or Apache-2.0, fully compatible with `MIT`), full attribution and license compliance are documented below.

---

## 1. `timknapen/SP-1-dev` (`stemplayer_pins.h`)
- **Author:** Tim Knapen (`https://github.com/timknapen/SP-1-dev`)
- **License:** MIT License
- **Usage:** Referenced for verified SP-1 nRF52840 GPIO pinout (`stemplayer_pins.h`), including SAADC fader/ladder channels, `LADDER_PWR` (`P1.10`), shared `I2C` (`P1.11`/`P1.07`), `I2S` (`P0.12`/`P0.11`/`P1.09`), `OSC_EN` (`P0.13`), `CS42L42`/`TAS2505` reset pins, 1-bit eMMC pins, charger pins, and `LED_PLAY`/`LED_TRACK` mappings.
- **Compliance:** All code in `firmware/bsp/` and `firmware/hal/` is an independent clean-room C11 implementation; attribution preserved here under MIT terms.

---

## 2. `bnjreece/feldd-sp1-firmware` (`feldd/sp-1`)
- **Author:** Benjamin Reece (`https://github.com/bnjreece/feldd-sp1-firmware`, `feldd.com`)
- **License:** MIT License (scoped to custom controller firmware & utilities)
- **Usage:** Referenced for community findings on:
  - Preserving the native `0x00000000..0x0001FFFF` `T1 + T4` USB bootloader region (`0x00020000` app origin)
  - Right 3.5mm TRS Type-A MIDI TX electrical path (`P0.20` Tip UART TX + `P0.23` active-LOW Ring PNP current source on the dedicated right MIDI/PO-sync jack, separate from the center `CS42L42` headphone jack per `timknapen/SP-1-dev`)
  - `SP-1` MIDI controller workflow conventions (multi-bank layouts, fader pickup, `••` chord navigation)
  - Keeping `P1.10` (`BTN_COM`) HIGH continuously and avoiding SAADC offset calibration at init (`controls.c`, `buttons.c`)
- **Compliance:** Clean-room implementation in `firmware/hal/hal_trs_midi.c` and `firmware/hal/hal_audio.c` with zero copied source files; MIT attribution documented here.

---

## 3. `softmodded/marisko`
- **Author:** `softmodded` & `marisko` contributors (`https://github.com/softmodded/marisko`)
- **License:** MIT License
- **Usage:** Referenced for foundational SP-1 nRF52840 board bring-up caveats:
  - Clearing `UICR->NFCPINS` bit 0 so `P0.09` (`TAS2505_RESET`) and `P0.10` (`BT_RESET`) operate as standard GPIOs
  - Configuring `LFCLKSRC = 0` (internal RC oscillator) because `P0.00` and `P0.01` drive `LED_PLAY2`/`LED_PLAY4` instead of an external 32.768 kHz crystal
  - `SYSTEM_OFF` wake via `P0.27` (`BTN_FN`) sense-low configuration
  - SAADC Errata 236 + bypassing bootloader `OVERSAMPLE` (`saadc.c`), `CS42L42` PLL/ASP + `TAS2505` PLL-from-BCLK bring-up (`codec.c`), and `NRF_WDT` reload (`util.h`)
- **Compliance:** Clean-room bare-metal BSP in `firmware/bsp/` (written from scratch for nRF52840; no third-party board-support or Nordic SDK blobs copied); MIT attribution documented here.

---

## 4. SP-1 Flash Geometry & Stock eMMC Format Reference
- **Source:** Reverse-engineered SP-1 USB bootloader layout and stock eMMC sector format documentation (`solderless.engineering` / community hardware verification).
- **Usage:** Referenced for:
  - Flash memory geometry (`0x00020000..0x000F6FFF` app partition, `0x000F7000..0x000FEFFF` 32 KB NVS partition, `0x000FF000..0x000FFFFF` reserved)
  - Stock eMMC `8192`-byte sector layout, Sector-0 `ALBUM_PRESENT` index, `BLOCK_ORDER = [0, 2, 1, 3]`, 6-byte stem packing, and Block-0 `2040..2047` clock/LED metadata
  - Verified direct `F1..F4` fader order and 8-byte PWM LED convention

---

## 5. `chillingartist/sp-mix` (Stock CYBT-353027-02 A2DP Source)
- **Author:** `chillingartist` (`https://github.com/chillingartist/sp-mix`)
- **License:** MIT License
- **Usage:** Referenced for verified non-destructive WICED HCI-Control wire protocol opcodes (`0x19` framing, `0x0007` CoD-filtered BR/EDR inquiry, `0x0004`/`0x0005` NVRAM Link Key persistence, `0x0501`/`0x0503` A2DP Source over shared 48 kHz I2S), `P1.01` pull-up boot safety, and vendor flash-erase blocking rules.
- **Compliance:** Clean-room C11 implementation in `firmware/hal/wiced_hci.{c,h}` and `firmware/hal/hal_cybt_a2dp.{c,h}` with **zero proprietary Infineon firmware/SDK blobs**; MIT attribution preserved here.

---

## 6. `ryanmgilmore/sp1-usb-audio` (nRF52840 USB Audio Drift Regulation)
- **Author:** Ryan M. Gilmore (`https://github.com/ryanmgilmore/sp1-usb-audio`)
- **License:** Apache License 2.0
- **Usage:** Referenced for the SP-1 nRF52840 USB audio clock-drift regulation concept (`47/48/49` frames/ms feedback tracking between USB SOF and the `3.072 MHz` audio clock domain).
- **Compliance:** Clean-room bare-metal UAC1 implementation in `firmware/hal/hal_usbd_uac1.{c,h}` using PI-controlled 4-point Hermite adaptive rate tracking and `10.14` explicit feedback; Apache-2.0 attribution documented here.

---

## 7. Third-Party Hardware & Silicon Specifications
- **Nordic Semiconductor nRF52840 Product Specification & Errata (171, 187, 199):** Peripheral register layouts and USBD errata sequences implemented in clean-room C11 (`firmware/bsp/nrf52840_regs.h`, `firmware/hal/hal_usbd_midi1.c`, `firmware/hal/hal_usbd_uac1.c`). Zero Nordic SDK / SoftDevice binary blobs are included.
- **Cirrus Logic CS42L42, Texas Instruments TAS2505 & BQ24232, Toshiba THGBMNG5D1LBAIL:** Standard datasheet register sequences.
- **Infineon/Cypress CYBT-353027-02:** Driven non-destructively via its untouched factory BT Classic A2DP Source firmware over `UART0` (`firmware/hal/hal_cybt_a2dp.{c,h}`). Optional `UART0` WICED-HCI `0xF0` BLE-MIDI sink hook (`#ifdef CONFIG_DUBSPECIAL_CYBT_BLE_MIDI`, compiled **OFF** by default). **Zero proprietary Infineon firmware/SDK blobs** are included in this repository.

---

## 8. Multi-Format Audio Codecs & Community Storage Specs
- **QOA (Quite OK Audio):** Format specification by Dominic Szablewski (`https://qoaformat.org/`, MIT License). Clean-room C11 decoder (`firmware/modes/r1_codec_qoa.{c,h}`).
- **FLAC (Free Lossless Audio Codec):** Open bitstream specification by Xiph.Org (`RFC 9639` / public-domain specification). Clean-room Subset Integer FLAC decoder (`firmware/modes/r1_codec_flac.{c,h}`).
- **IMA-ADPCM (DVI/IMA `0x0011`):** Standard public specification implemented in clean-room C11 (`firmware/modes/r1_codec_ima.{c,h}`).
- **`lieff/minimp3` (MP3 Decoder):** Minimalist single-header MPEG-1/2/2.5 Layer III decoder by `lieff` (`https://github.com/lieff/minimp3`, **CC0 1.0 Universal / Public Domain**), vendored in `firmware/modes/third_party/minimp3.h` with Q15 `SMLAWB`/`SMLAWT` synthesis, zero-copy `syn_buf` placement inside the shared `64 KB` deck union (`0 B` net SRAM growth), and `MINIMP3_NOINLINE` stage splits for `< 2 KB` Flash I-Cache hot loops. Wrapped with ID3v2/ID3v1 parsing and integer `44.1 → 48 kHz` resampling (`0` cost `48 kHz` bypass) in `firmware/modes/r1_codec_mp3.{c,h}` strictly for **Mode 1 stereo `/tracks/`**.
- **Standard FAT32 Drive + Read-Only `SP1F` v1–v3 Compatibility:** Clean-room FAT32 reader (`firmware/modes/emmc_fat32_reader.{c,h}`) and USB Mass Storage BOT+SCSI target (`firmware/hal/hal_usbd_msc.{c,h}`, `•• + Vol−` USB Drive Mode) supporting `/tracks/` (`.mp3`, `.qoa`, `.flac`, `.wav`, `.ima.wav`) & `/stems/<TrackName>/` (`.qoa`, `.flac`, `.wav`, `.ima.wav`) folders, plus read-only `SP1F` v1–v3 (`firmware/modes/emmc_sp1f_reader.{c,h}`), legacy `R1TX`, and stock `ALBUM_PRESENT` auto-mount without reformatting.

---

## 9. USB Vendor / Product ID Notice (`0x1209 / 0x5350–0x5354`)
- `VID 0x1209` / `PID 0x5350` (`"dub+special SP-1 #1"`), `PID 0x5351` (`"dub+special SP-1 #2"`), `PID 0x5352` (Mode 1 playback-only UAC1 + `10.14` feedback + WebHID, and `"dub+special SP-1 Drive"` `bcdDevice 0x0103` USB Mass Storage BOT+SCSI in `•• + Vol−` USB Drive Mode via `firmware/hal/hal_usbd_msc.h`), `PID 0x5353` (Mode 2 composite 48 kHz / 16-bit UAC1 Recording Out + USB-MIDI + WebHID), and `PID 0x5354` (Mode 3 bidirectional Adaptive UAC1 Audio IN+OUT + WebHID) used in `firmware/hal/hal_usbd_midi1.h`, `firmware/hal/hal_usbd_uac1.h`, and `firmware/hal/hal_usbd_msc.h` are **local development IDs ONLY** and are **NOT yet officially registered on `pid.codes`**. Before any public hardware distribution or prebuilt binary release, obtain officially assigned PIDs or replace them with valid registered IDs.
