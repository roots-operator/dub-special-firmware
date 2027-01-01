/*
 * (   (  ( dub+special )  )   ) — /emu Firmware-Agnostic SP-1 Hardware Emulator App
 *
 * Strict CSP compliant (zero inline JS, zero eval). Uses window.SP1_EMU_ASSETS
 * stamped by the web build pipeline when hosted, or ./vendor/* offline.
 * Direct MessageChannel connects the eMMC Worker straight to the AudioWorklet.
 *
 * SPDX-License-Identifier: MIT
 */
(function () {
  'use strict';

  const ASSETS = window.SP1_EMU_ASSETS || {
    wasm: './vendor/sp1-emu.wasm',
    worklet: './vendor/sp1-emu-worklet.js',
    emmcWorker: './vendor/sp1-emu-emmc-worker.js'
  };

  const $ = (id) => document.getElementById(id);
  const BTN = {
    T1: 1 << 0, T2: 1 << 1, T3: 1 << 2, T4: 1 << 3,
    PLAY: 1 << 4, FWD: 1 << 5, RWD: 1 << 6,
    VOL_UP: 1 << 7, VOL_DN: 1 << 8, FN: 1 << 9
  };
  const BTN_STAGE_MAP = [
    [BTN.T1, 't0'], [BTN.T2, 't1'], [BTN.T3, 't2'], [BTN.T4, 't3'],
    [BTN.PLAY, 'play'], [BTN.FWD, 'fwd'], [BTN.RWD, 'rwd'],
    [BTN.VOL_UP, 'vol1'], [BTN.VOL_DN, 'vol0'], [BTN.FN, 'fn']
  ];
  const MODE_NAMES = {
    1: 'M1 · 4-Way Preamp',
    2: 'M2 · Stem Deck',
    3: 'M3 · FX & Synths',
    4: 'M4 · MIDI #1 (Ch 1)',
    5: 'M4 · MIDI #2 (Ch 2)'
  };
  const SRC_NAMES = ['Idle', 'USB-C In', 'Local eMMC', 'Internal Synth'];
  const ECHO_STYLES = ['TAPE 1', 'TAPE 2', 'DIGI', 'PING PONG'];
  const M3_PAGES = ['Siren', 'Syndrum', 'Lickshot'];
  const APP_FLASH_MAX = 880640; // 860 KiB app slot (0x00020000..0x000F6FFF)
  const SRAM_MAX = 262144;      // 256 KiB nRF52840 SRAM

  // Read-only telemetry snapshot for debugging & automated verification
  const dbg = {
    running: false,
    poweredOff: false,
    modeId: 0,
    cpuAvg: 0,
    cpuPeak: 0,
    coreCpuPct: 0,
    hostCpuPct: 0,
    sramUsed: 0,
    stackPeak: 0,
    flashBytes: 0,
    inPeak: 0,
    outPeak: 0,
    usbd: 0,
    uacInfo: 0,
    hidHz: 0,
    emmcMisses: 0,
    emmcServed: 0,
    deckPlaying: false,
    heldMask: 0,
    leds: [0, 0, 0, 0, 0, 0, 0, 0],
    halt: 0,
    i2sBlk: 0,
    isoPkts: 0,
    vid: 0,
    pid: 0,
    midiLines: 0,
    profileId: 'none',
    wakesSelected: 'Plaits'
  };
  window.__sp1EmuDebug = dbg;

  // Theme
  let stage = null;
  const btnTheme = $('btnTheme');
  function applyTheme(theme, persist) {
    document.documentElement.setAttribute('data-theme', theme);
    if (persist) {
      try { localStorage.setItem('sp1_theme', theme); } catch (_) {}
    }
    btnTheme.textContent = '◐';
    btnTheme.setAttribute('aria-pressed', String(theme === 'dark'));
    btnTheme.title = theme === 'dark' ? 'Switch to Light theme' : 'Switch to Dark theme';
    if (typeof stage !== 'undefined' && stage && typeof stage.setStageTheme === 'function') {
      stage.setStageTheme(theme);
    }
  }
  applyTheme(document.documentElement.getAttribute('data-theme') || 'light', false);
  btnTheme.addEventListener('click', () => {
    applyTheme(document.documentElement.getAttribute('data-theme') === 'dark' ? 'light' : 'dark', true);
  });

  // Shared 7-lang selector (keeps links & preference consistent across site)
  const I18N = window.SP1I18n || null;
  if (I18N) {
    I18N.mountLangSelector($('langBtn'), $('langMenu'), { narration: true });
    I18N.ready({ narration: true }).then(() => {
      I18N.translateDom(document.body);
      I18N.watchDom(document.body);
    });
  }

  let helpModalOpen = false;
  function isHelpModalOpen() {
    const modal = $('emuHelpModal');
    return helpModalOpen || Boolean(modal && !modal.hidden);
  }

  // Right-column workspace tabs
  const tabBtns = Array.from(document.querySelectorAll('.tab-btn[data-tab]'));
  function setActiveTab(name) {
    for (const b of tabBtns) {
      const on = b.dataset.tab === name;
      b.classList.toggle('is-active', on);
      b.setAttribute('aria-selected', String(on));
      const pane = $('pane-' + b.dataset.tab);
      if (pane) pane.classList.toggle('hidden', !on);
    }
  }
  tabBtns.forEach((b) => {
    b.addEventListener('click', () => { setActiveTab(b.dataset.tab); b.blur(); });
  });

  // Collapsible Keys & Touch Faders toggles
  const btnToggleKeys = $('btnToggleKeys');
  const btnToggleFaders = $('btnToggleFaders');
  const isCoarse = typeof window.matchMedia === 'function' && window.matchMedia('(pointer: coarse)').matches;
  if (isCoarse) {
    $('keysBar').classList.add('hidden');
    btnToggleKeys.setAttribute('aria-pressed', 'false');
    btnToggleKeys.classList.remove('is-toggle-on');
  }
  btnToggleKeys.addEventListener('click', () => {
    const hidden = $('keysBar').classList.toggle('hidden');
    btnToggleKeys.setAttribute('aria-pressed', String(!hidden));
    btnToggleKeys.classList.toggle('is-toggle-on', !hidden);
    btnToggleKeys.blur();
  });
  btnToggleFaders.addEventListener('click', () => {
    const hidden = $('faderDrawer').classList.toggle('hidden');
    btnToggleFaders.setAttribute('aria-pressed', String(!hidden));
    btnToggleFaders.classList.toggle('is-toggle-on', !hidden);
    btnToggleFaders.blur();
  });

  // State
  const E = window.SP1ManualEngine;
  const faders = [0.72, 0.72, 0.72, 0.72];
  let kbMask = 0;
  let ptrMask = 0;
  let shiftLeftDown = false;
  let shiftRightDown = false;
  let hpPlugged = false;
  let usbPlugged = true;
  let autoWakeTimer = null;
  let usbCheckTimer = null;
  let bootStartMs = 0;
  let wasmBytes = null;
  let wasmSizeKB = 0;
  let fwBytes = null;
  let fwVtor = 0x20000;
  let fwName = '';
  let fwProfileId = 'none';
  let wakesSelected = 'Plaits';
  let wakesEngineIdx = 1;
  let lastRiseMask = 0;
  let actx = null;
  let workletNode = null;
  let emmcChannel = null;
  let running = false;
  let emmcWorker = null;
  let emmcPendingTotal = 0;
  let lastHidState = null;
  let lastHidHz = 0;
  let lastUsbd = 0;
  let lastUacInfo = 0;
  let lastWasmMemBytes = 0;
  let lastHostCpuPct = 0;
  let lastEmmcMisses = 0;
  let lastEmmcServed = 0;
  let midiLines = [];
  let bc = null;
  let webMidiOut = null;
  let activeAudioSrcNode = null;
  let activeStream = null;
  let activeAudioMode = 'none';
  let activeDeckFileName = '';
  const deckEl = $('deckAudioEl');
  let deckMediaSrc = null;
  let deckObjectUrl = null;
  let deckLoop = true;
  let deckSeeking = false;

  function fmtTime(sec) {
    if (!Number.isFinite(sec) || sec < 0) return '0:00';
    const s = Math.floor(sec);
    return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
  }
  function setBar(el, pct) {
    if (!el) return;
    const clamped = Math.max(0, Math.min(100, pct));
    el.style.width = `${clamped.toFixed(1)}%`;
    el.className = 'stat-fill ' + (clamped >= 90 ? 'warn' : '');
  }
  function updateVu(el, peak) {
    if (!el) return;
    const db = peak > 0.0001 ? 20 * Math.log10(peak) : -60;
    const pct = Math.max(0, Math.min(100, ((db + 54) / 54) * 100));
    el.style.width = `${pct.toFixed(1)}%`;
  }
  function sendWorklet(msg) {
    if (workletNode) workletNode.port.postMessage(msg);
  }

  function setStageState(text, kind) {
    const el = $('badgeState');
    if (!el) return;
    el.textContent = text;
    el.className = 'badge stage-badge' + (kind === 'ok' ? ' ok' : kind === 'accent' ? ' accent' : '');
  }

  function hasAsciiMarker(bytes, marker) {
    if (!bytes || !marker || bytes.length < marker.length) return false;
    const len = marker.length;
    const first = marker.charCodeAt(0);
    const limit = bytes.length - len;
    for (let i = 0; i <= limit; i++) {
      if (bytes[i] !== first) continue;
      let ok = true;
      for (let j = 1; j < len; j++) {
        if (bytes[i + j] !== marker.charCodeAt(j)) { ok = false; break; }
      }
      if (ok) return true;
    }
    return false;
  }

  function detectFirmwareProfile(filename, bytes, liveInfo) {
    const fn = String(filename || '').toLowerCase();
    const vid = (liveInfo && liveInfo.vid) || 0;
    const pid = (liveInfo && liveInfo.pid) || 0;
    const usbd = (liveInfo && liveInfo.usbd) || 0;
    const uacInfo = (liveInfo && liveInfo.uacInfo) || 0;
    const hid = (liveInfo && liveInfo.hid) || null;
    const uacCh = uacInfo & 0xFF;
    const isUac2 = ((uacInfo >> 8) & 1) !== 0;

    let id = 'generic';
    if (hid || fn.includes('dub_special') || fn.includes('dub-special') || hasAsciiMarker(bytes, 'dub+special')) {
      id = 'dubspecial';
    } else if (fn.includes('wakes') || (vid === 0x2FE3 && pid === 0x5213) || hasAsciiMarker(bytes, 'Worldwave') || hasAsciiMarker(bytes, 'Plaits')) {
      id = 'wakes';
    } else if (fn.includes('tape-looper') || fn.includes('tapelooper') || fn.includes('looper') || hasAsciiMarker(bytes, 'TAPE-LOOPER')) {
      id = 'tapelooper';
    } else if (fn.includes('sp-mix') || fn.includes('spmix') || hasAsciiMarker(bytes, 'sp-mix')) {
      id = 'spmix';
    } else if (fn.includes('feldd') || hasAsciiMarker(bytes, 'feldd')) {
      id = 'feldd';
    } else if (fn.includes('marisko') || hasAsciiMarker(bytes, 'marisko')) {
      id = 'marisko';
    }

    const row = (key, desc) => ({ key, desc });
    if (id === 'dubspecial') {
      const m = (hid && hid.modeId) || 1;
      const sp = (hid && hid.subpage) || 0;
      let label = 'dub+special · M1 Preamp';
      let sub = '4-way isolator · Siren · Syndrum';
      let rows = [];
      let note = 'Hold •• + T1/T2/T3/T4 while powering on to switch modes.';
      if (m === 1 || m === 2) {
        const isM1 = m === 1;
        label = isM1 ? 'dub+special · M1 Preamp' : 'dub+special · M2 Stem Deck';
        sub = (hid && hid.fxPage) ? 'Deep FX Page' : `${ECHO_STYLES[(hid && hid.echoStyle) || 0]} · 330 ms`;
        rows = [
          row('F1–F4', isM1 ? '4-way LR4 isolator (0% kill · 72% 0 dB · 100% +4.9 dB)' : 'Direct 4-stem levels (Drums, Bass, Riddim, Lead)'),
          row('T1–T4 (A S D F)', isM1 ? 'Pre-fader Echo throw (hold / 2× latch)' : 'Stem Echo throw (hold / 2× latch)'),
          row('Play (Space)', 'Fire Dub Siren (hold / 2× latch)'),
          row('FWD / RWD (J K)', 'Fire Syndrum Hi / Lo pair'),
          row('•• + Play', 'Tap: stored album Play/Pause · Hold + J/K: Echo Time ±'),
          row('•• + Tap FWD (J)', 'Next stored track'),
          row('•• + Tap RWD (K)', 'CDJ Restart (> 3 s) or Prev track (≤ 3 s)'),
          row('•• + 2× RWD (K)', 'Wheel-Up & Come Again (2 s spin-back + 1 s dub air)'),
          row('•• + Hold J / K', 'Varispeed Tape Echo Warp'),
          row('•• + T1 / T2', 'T1: Siren preset (hold: Batt) · T2: Syndrum preset'),
          row('•• + T3 / T4', 'T3: 4-Stage Phaser · T4: 220 ms Echo Erase'),
          row('Vol± (− /=)', 'Master volume (•• + Vol±: Echo Feedback ±)'),
          row('2× •• (Shift)', 'Toggle Deep FX Page (single tap exits)')
        ];
        if (hid && hid.fxPage) {
          rows = [
            row('F1 / F2', 'Echo Time · Echo Feedback'),
            row('F3 / F4', 'Echo Wet · Phaser Wet'),
            row('T1 / F / R', 'Cycle Echo Style (Tape 1 / Tape 2 / Digi / Ping-Pong)'),
            row('•• (Shift)', 'Exit Deep FX Page back to performance view')
          ];
        }
      } else if (m === 3) {
        const pg = M3_PAGES[sp] || 'Siren';
        label = `dub+special · M3 ${pg}`;
        sub = `Subpage ${sp + 1} / 3`;
        rows = [
          row('F1–F4', sp === 0 ? 'Siren Pitch · LFO Speed · Depth · FX Wet' : sp === 1 ? 'Syndrum Tune · Sweep · Decay · FX Wet' : 'Lickshot Decay · Drive · Filter · FX Wet'),
          row('T1–T4 (A S D F)', 'Trigger / switch synth voices or Echo/Phaser FX'),
          row('Play (Space)', 'Fire Siren / step FX page'),
          row('FWD / RWD (J K)', 'Switch M3 voice page / FX preset'),
          row('•• + Play', 'Reset current page defaults')
        ];
        note = 'Mode 3 boots straight to FX & Synths with hard fader takeover.';
      } else {
        const unit = m === 5 ? 2 : 1;
        label = `dub+special · M4 MIDI #${unit}`;
        sub = `Ch ${unit} · Bank ${sp + 1} / 4`;
        rows = unit === 1 ? [
          row('F1–F4', 'Ch 1–4 Volume CC (Drums, Bass, Riddim, Horns)'),
          row('T1–T4 (A S D F)', 'Echo Send notes (hold / 2× latch)'),
          row('•• + T1–T4', 'FX2 Send notes (hold / 2× latch)'),
          row('Play (Space)', 'Siren Gate (•• + Play: Transport Play/Pause)'),
          row('FWD / RWD (J K)', 'Syndrum Hit Hi / Lo (•• + J/K: Drop / Pull-Up)')
        ] : [
          row('F1–F4', 'Vocals · Master · Echo Time · Echo Feedback'),
          row('T1 / T2 (A S)', 'Vocals / Master Echo Send (hold / 2× latch)'),
          row('•• + T1 / T2', 'Vocals / Master FX2 Send (hold / 2× latch)'),
          row('T3 / T4 (D F)', 'Echo Loop / Ping-Pong (•• + D/F: FX2 Swap / Mute)'),
          row('Play (Space)', 'Dub Throw (•• + Play: Reverb Crash)'),
          row('FWD / RWD (J K)', 'Cycle Siren / Syndrum mode (•• + J/K: Build / Breakdown)')
        ];
        note = 'Outputs identically on USB-MIDI and 3.5 mm TRS Type-A MIDI.';
      }
      return {
        id,
        label,
        sub,
        audio: { text: 'USB Audio: In (UAC1 48k)', state: 'ok' },
        midi: { text: 'MIDI: USB + TRS (M4)', state: 'ok' },
        emmc: { text: 'Storage: eMMC Stems', state: 'ok' },
        bt: { text: 'BT: Hardware only (not emulated)', state: 'warn' },
        audioNote: '',
        rows,
        note
      };
    }

    if (id === 'wakes') {
      const sel = wakesSelected || 'Plaits';
      const other = sel === 'Plaits' ? 'Marbles' : 'Plaits';
      return {
        id,
        label: `Wakes · ${sel}`,
        sub: `Engine #${wakesEngineIdx}`,
        audio: { text: 'USB Audio: Out Only (no Audio In)', state: 'warn' },
        midi: { text: 'MIDI: None', state: 'off' },
        emmc: { text: 'Storage: Boot / Presets', state: 'off' },
        bt: { text: 'BT: None', state: 'off' },
        audioNote: 'Wakes exposes USB Audio Out only (no USB Audio In endpoint). Local files / Tab Audio cannot be routed into Wakes.',
        rows: [
          row('⏻ Power On / Shift', 'Power On wakes automatically (or hold Shift ≥ 1.5 s)'),
          row('RWD (K)', `Fire single ${sel} trigger`),
          row('FWD (J)', `Fire burst ${sel} (1/32 roll)`),
          row('Play (Space)', 'Marbles clock run / stop (silent until triggered)'),
          row('T1 (A)', 'Flash active engine indicator'),
          row('T2 / T3 (S / D)', `Previous / next ${sel} engine`),
          row('T4 (F)', `Swap active synth: ${sel} ↔ ${other}`),
          row('F1–F4', `${sel} macro controls (pitch, timbre, morph, decay)`),
          row('Vol± (− /=)', 'Output level ±3 dB')
        ],
        note: `Tip: Press K (RWD) or J (FWD) after waking to hear ${sel} right away. Press F (T4) to switch to ${other}.`
      };
    }

    if (id === 'tapelooper') {
      return {
        id,
        label: 'SP-1 Tape Looper',
        sub: '4-track looper',
        audio: { text: 'USB Audio: Out Only / Host dependent', state: 'warn' },
        midi: { text: 'MIDI: None', state: 'off' },
        emmc: { text: 'Storage: Looper / eMMC', state: 'ok' },
        bt: { text: 'BT: Hardware only (not emulated)', state: 'warn' },
        audioNote: 'Tape Looper records from onboard/BT/line sources in hardware. Virtual BT A2DP input is not emulated.',
        rows: [
          row('•• (Shift)', 'Hold to power on / open utility actions'),
          row('T1–T4 (A S D F)', 'Select / record / arm Tracks 1–4'),
          row('F1–F4', 'Track 1–4 playback levels'),
          row('Play (Space)', 'Play / pause transport'),
          row('FWD / RWD (J K)', 'Step loop position / tape mode'),
          row('Vol± (− /=)', 'Output volume ±')
        ],
        note: 'Connect headphones or monitor output to audition loops; BT input requires real SP-1 hardware.'
      };
    }

    if (id === 'spmix') {
      const isBt = fn.includes('-bt');
      const isMidi = fn.includes('-midi');
      const isM0 = fn.includes('m0');
      const chTxt = uacCh > 2 ? ` ${uacCh}ch` : ' 8ch';
      return {
        id,
        label: isM0 ? 'sp-mix · m0' : isMidi ? 'sp-mix · MIDI' : isBt ? 'sp-mix · BT' : 'sp-mix · full',
        sub: isM0 ? 'Minimal bring-up' : `${isUac2 || !usbd ? 'UAC2' : 'UAC1'}${chTxt}`,
        audio: {
          text: isM0 ? 'USB Audio: Minimal' : `USB Audio: In (UAC2${chTxt})`,
          state: isM0 ? 'off' : 'ok'
        },
        midi: { text: isMidi ? 'MIDI: USB + TRS' : 'MIDI: None', state: isMidi ? 'ok' : 'off' },
        emmc: { text: 'Storage: eMMC', state: 'ok' },
        bt: { text: isBt ? 'BT: Hardware only (not emulated)' : 'BT: None', state: isBt ? 'warn' : 'off' },
        audioNote: isM0
          ? 'sp-mix m0 is a minimal bring-up image with reduced audio I/O.'
          : 'sp-mix enumerates as UAC2 8-channel USB Audio In. Stereo host tracks feed Ch 1–2.',
        rows: [
          row('F1–F4', '4-stem / channel mixer faders'),
          row('T1–T4 (A S D F)', 'Channel mute / FX / solo buttons'),
          row('Play (Space)', 'Transport / deck trigger'),
          row('FWD / RWD (J K)', 'Deck / effect step'),
          row('Vol± (− /=)', 'Output volume ±'),
          row('•• (Shift)', 'Hold to power on / alternate layer')
        ],
        note: 'Core CPU stays steady near ~52% while waiting on UAC2 8-ch USB audio packets.'
      };
    }

    if (id === 'feldd') {
      return {
        id,
        label: 'Feldd MIDI',
        sub: '64-layout controller',
        audio: { text: 'USB Audio: None', state: 'warn' },
        midi: { text: 'MIDI: USB + TRS', state: 'ok' },
        emmc: { text: 'Storage: None', state: 'off' },
        bt: { text: 'BT: None', state: 'off' },
        audioNote: 'Feldd is a pure MIDI controller firmware (no USB Audio In/Out). Open the MIDI tab to monitor live CC/Note bytes.',
        rows: [
          row('F1–F4', 'Active layout MIDI CC faders'),
          row('T1–T4 (A S D F)', 'Note / CC / toggle pads'),
          row('Play / J / K', 'Transport / layout navigation'),
          row('•• (Shift)', 'Shift / bank / preset layer'),
          row('Vol± (− /=)', 'Octave / CC / utility step')
        ],
        note: 'Check the MIDI tab or enable Web MIDI Out / Tab Sync to drive external synths or DAWs.'
      };
    }

    if (id === 'marisko') {
      return {
        id,
        label: 'Marisko',
        sub: 'Community firmware',
        audio: { text: 'USB Audio: None', state: 'warn' },
        midi: { text: 'MIDI: Check MIDI tab', state: 'off' },
        emmc: { text: 'Storage: Optional eMMC', state: 'off' },
        bt: { text: 'BT: Hardware only (not emulated)', state: 'warn' },
        audioNote: 'Marisko does not expose a USB Audio In endpoint in this emulator.',
        rows: [
          row('F1–F4', 'Continuous fader controls'),
          row('T1–T4 (A S D F)', 'Track / mode buttons'),
          row('Play / J / K', 'Primary transport / rocker controls'),
          row('•• (Shift)', 'Hold to power / layer modifier')
        ],
        note: 'Check Silicon & Telemetry for live I2S, SRAM, and USB descriptor status.'
      };
    }

    // Generic fallback derived from live USB flags
    const hasIn = (usbd & 2) !== 0;
    const hasOut = (usbd & 16) !== 0;
    const hasMidi = (usbd & 4) !== 0;
    const proto = isUac2 ? 'UAC2' : 'UAC1';
    const chTxt = uacCh > 0 ? ` ${uacCh}ch` : '';
    let audioTxt = 'USB Audio: Detecting…';
    let audioState = 'off';
    let audioNote = '';
    if (hasIn && hasOut) { audioTxt = `USB Audio: I/O (${proto}${chTxt})`; audioState = 'ok'; }
    else if (hasIn) { audioTxt = `USB Audio: In (${proto}${chTxt})`; audioState = 'ok'; }
    else if (hasOut) {
      audioTxt = `USB Audio: Out Only (no Audio In)`;
      audioState = 'warn';
      audioNote = `Loaded firmware exposes ${proto}${chTxt} Audio Out only (no USB Audio In endpoint).`;
    } else if (usbd & 1) {
      audioTxt = 'USB Audio: None';
      audioState = 'warn';
      audioNote = 'Loaded firmware enumerated without a USB Audio In endpoint.';
    }
    return {
      id: 'generic',
      label: fwName || 'Generic SP-1 Firmware',
      sub: (vid || pid) ? `${vid.toString(16).padStart(4, '0').toUpperCase()}:${pid.toString(16).padStart(4, '0').toUpperCase()}` : 'Custom image',
      audio: { text: audioTxt, state: audioState },
      midi: { text: hasMidi ? 'MIDI: USB' : 'MIDI: None', state: hasMidi ? 'ok' : 'off' },
      emmc: { text: 'Storage: Virtual 4 GB', state: 'off' },
      bt: { text: 'BT: Hardware only (not emulated)', state: 'warn' },
      audioNote,
      rows: [
        row('Shift (••)', 'Hold Power / FN modifier to boot'),
        row('A S D F', 'Track buttons T1–T4'),
        row('Space / Enter', 'Play button (▲)'),
        row('J / K', 'FWD / RWD rocker'),
        row('− / =', 'Volume − / +'),
        row('F1–F4', 'Drag 3D faders or toggle Faders drawer')
      ],
      note: 'Custom binary without built-in metadata — live peripheral capabilities above update automatically as USB/MIDI/I2S initialize.'
    };
  }

  function renderCapPill(el, info) {
    if (!el || !info) return;
    el.textContent = info.text;
    el.className = 'cap-pill' + (info.state === 'ok' ? ' is-ok' : info.state === 'warn' ? ' is-warn' : '');
  }

  function renderControlsAndCaps() {
    if (!fwBytes) {
      fwProfileId = 'none';
      dbg.profileId = 'none';
      $('capBar').classList.add('hidden');
      $('audioCapNote').classList.add('hidden');
      return;
    }
    const p = detectFirmwareProfile(fwName, fwBytes, {
      vid: dbg.vid,
      pid: dbg.pid,
      usbd: lastUsbd,
      uacInfo: lastUacInfo,
      hid: lastHidState
    });
    fwProfileId = p.id;
    dbg.profileId = p.id;
    dbg.wakesSelected = wakesSelected;

    $('capBar').classList.remove('hidden');
    renderCapPill($('capAudio'), p.audio);
    renderCapPill($('capMidi'), p.midi);
    const hasCdc = (lastUsbd & 32) !== 0;
    renderCapPill($('capCdc'), hasCdc ? { text: 'Serial: CDC ACM', state: 'ok' } : { text: 'Serial: None', state: 'off' });
    renderCapPill($('capEmmc'), p.emmc);
    renderCapPill($('capBt'), p.bt);
    const cdcBadge = $('cdcBadge');
    if (cdcBadge) {
      cdcBadge.textContent = hasCdc ? 'CDC ACM Live' : 'No CDC';
      cdcBadge.className = 'badge' + (hasCdc ? ' ok' : '');
    }

    const audioNoteEl = $('audioCapNote');
    if (p.audioNote) {
      audioNoteEl.textContent = p.audioNote;
      audioNoteEl.classList.remove('hidden');
    } else {
      audioNoteEl.textContent = '';
      audioNoteEl.classList.add('hidden');
    }

    $('ctrlTitle').textContent = p.label;
    $('ctrlSubBadge').textContent = p.sub;
    const list = $('ctrlList');
    while (list.firstChild) list.removeChild(list.firstChild);
    for (let i = 0; i < p.rows.length; i++) {
      const r = p.rows[i];
      const div = document.createElement('div');
      div.className = 'ctrl-row';
      const k = document.createElement('span');
      k.className = 'ctrl-key';
      k.textContent = r.key;
      const d = document.createElement('span');
      d.className = 'ctrl-desc';
      d.textContent = r.desc;
      div.appendChild(k);
      div.appendChild(d);
      list.appendChild(div);
    }
    $('ctrlNote').textContent = p.note;
  }

  const kbdEls = Array.from(document.querySelectorAll('#keysBar kbd[data-kbit]'));
  function syncButtonsVisual(mask) {
    const rising = (mask & ~lastRiseMask) >>> 0;
    lastRiseMask = mask >>> 0;
    dbg.heldMask = mask;
    if (fwProfileId === 'wakes' && rising !== 0) {
      let changed = false;
      if (rising & BTN.T4) {
        wakesSelected = wakesSelected === 'Plaits' ? 'Marbles' : 'Plaits';
        changed = true;
      }
      if (rising & BTN.T2) {
        wakesEngineIdx = wakesEngineIdx > 1 ? wakesEngineIdx - 1 : 16;
        changed = true;
      }
      if (rising & BTN.T3) {
        wakesEngineIdx = wakesEngineIdx < 16 ? wakesEngineIdx + 1 : 1;
        changed = true;
      }
      if (changed) renderControlsAndCaps();
    }
    for (let i = 0; i < BTN_STAGE_MAP.length; i++) {
      const [bit, name] = BTN_STAGE_MAP[i];
      stage.setButtonPressed(name, (mask & bit) !== 0);
    }
    for (let i = 0; i < kbdEls.length; i++) {
      const el = kbdEls[i];
      const bit = Number(el.getAttribute('data-kbit')) || 0;
      el.classList.toggle('is-down', (mask & bit) !== 0);
    }
  }
  function pushButtons() {
    const mask = (kbMask | ptrMask) >>> 0;
    syncButtonsVisual(mask);
    sendWorklet({ type: 'buttons', mask });
  }
  function clearHeldInputs() {
    kbMask = 0;
    ptrMask = 0;
    shiftLeftDown = false;
    shiftRightDown = false;
    pushButtons();
  }
  function setFader(i, v, syncSlider) {
    const val = Math.max(0, Math.min(1, Number(v) || 0));
    faders[i] = val;
    if (syncSlider) $('fr' + i).value = val.toFixed(2);
    $('fv' + i).textContent = `${Math.round(val * 100)}%`;
    sendWorklet({ type: 'fader', idx: i, val });
  }

  // 3D Stage (canonical Front · Right · Left · Top · Bottom · Reset order)
  const CAM_POSES = {
    front: [0.0, 0.04, 16.0],
    right: [1.02, 0.04, 15.8],
    left: [-1.02, 0.04, 15.8],
    top: [0.22, 1.12, 15.8],
    bottom: [0.18, -1.24, 15.8]
  };
  stage = E.createSP1Stage($('stageContainer'), $('calloutSvg'), {
    initialYaw: 0.34,
    initialPitch: 0.08,
    initialDist: 23.5,
    onFaderChange: (i, v) => setFader(i, v, true),
    onTrackDown: (i) => { ptrMask |= (1 << i); pushButtons(); },
    onTrackUp: (i) => { ptrMask &= ~(1 << i); pushButtons(); },
    onPlayDown: () => { ptrMask |= BTN.PLAY; pushButtons(); },
    onPlayUp: () => { ptrMask &= ~BTN.PLAY; pushButtons(); },
    onFnDown: () => { ptrMask |= BTN.FN; pushButtons(); },
    onFnUp: () => { ptrMask &= ~BTN.FN; pushButtons(); },
    onVolDown: (i) => { ptrMask |= (i === 0 ? BTN.VOL_DN : BTN.VOL_UP); pushButtons(); },
    onVolUp: (i) => { ptrMask &= ~(i === 0 ? BTN.VOL_DN : BTN.VOL_UP); pushButtons(); },
    onRockerDown: (dir) => { ptrMask |= (dir === 'fwd' ? BTN.FWD : BTN.RWD); pushButtons(); },
    onRockerUp: (dir) => { ptrMask &= ~(dir === 'fwd' ? BTN.FWD : BTN.RWD); pushButtons(); }
  });
  if (typeof stage.setStageTheme === 'function') {
    stage.setStageTheme(document.documentElement.getAttribute('data-theme') || 'light');
    new MutationObserver(() => {
      stage.setStageTheme(document.documentElement.getAttribute('data-theme') || 'light');
    }).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  }
  for (let i = 0; i < 4; i++) {
    stage.setFader(i, faders[i], false);
    const rng = $('fr' + i);
    rng.addEventListener('input', () => {
      const v = parseFloat(rng.value);
      stage.setFader(i, v, false);
      setFader(i, v, false);
    });
  }
  document.querySelectorAll('.cam-pill[data-cam]').forEach((b) => {
    b.addEventListener('click', () => {
      const p = CAM_POSES[b.dataset.cam];
      if (p) stage.tweenTo(p[0], p[1], p[2], 440);
      b.blur();
    });
  });
  $('btnCamReset').addEventListener('click', (e) => { stage.resetView(); e.currentTarget.blur(); });
  $('btnZoomIn').addEventListener('click', (e) => { if (stage.zoomBy) stage.zoomBy(0.86); e.currentTarget.blur(); });
  $('btnZoomOut').addEventListener('click', (e) => { if (stage.zoomBy) stage.zoomBy(1.16); e.currentTarget.blur(); });

  // 1:1 Physical SP-1 Keyboard Bindings Parity
  function mapKeyToButton(e) {
    const code = e.code || '';
    if (code === 'KeyA') return BTN.T1;
    if (code === 'KeyS') return BTN.T2;
    if (code === 'KeyD') return BTN.T3;
    if (code === 'KeyF') return BTN.T4;
    if (code === 'Space' || code === 'Enter') return BTN.PLAY;
    if (code === 'KeyJ') return BTN.FWD;
    if (code === 'KeyK') return BTN.RWD;
    if (code === 'Equal') return BTN.VOL_UP;
    if (code === 'Minus') return BTN.VOL_DN;
    if (code === 'ShiftLeft' || code === 'ShiftRight') return BTN.FN;

    const k = (e.key || '').toLowerCase();
    if (k === 'a') return BTN.T1;
    if (k === 's') return BTN.T2;
    if (k === 'd') return BTN.T3;
    if (k === 'f') return BTN.T4;
    if (k === ' ' || k === 'spacebar' || k === 'enter') return BTN.PLAY;
    if (k === 'j') return BTN.FWD;
    if (k === 'k') return BTN.RWD;
    if (k === '=' || k === '+') return BTN.VOL_UP;
    if (k === '-' || k === '_') return BTN.VOL_DN;
    if (k === 'shift') return BTN.FN;
    return 0;
  }
  function isEditableTarget(el) {
    if (!el || typeof el.closest !== 'function') return false;
    return !!el.closest('input, textarea, select, [contenteditable="true"], [contenteditable=""], [role="menu"]');
  }
  window.addEventListener('keydown', (e) => {
    if (isHelpModalOpen()) return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (isEditableTarget(e.target) || isEditableTarget(document.activeElement)) return;
    const bit = mapKeyToButton(e);
    if (!bit) return;
    if (bit === BTN.PLAY) e.preventDefault();
    if (e.repeat) return;
    if (e.code === 'ShiftLeft') shiftLeftDown = true;
    else if (e.code === 'ShiftRight') shiftRightDown = true;
    if (bit === BTN.FN) cancelAutoWake();
    if ((kbMask & bit) === 0) {
      kbMask |= bit;
      pushButtons();
    }
  });
  window.addEventListener('keyup', (e) => {
    if (isHelpModalOpen()) return;
    const bit = mapKeyToButton(e);
    if (!bit) return;
    if (e.code === 'ShiftLeft') shiftLeftDown = false;
    else if (e.code === 'ShiftRight') shiftRightDown = false;
    if (bit === BTN.FN && (shiftLeftDown || shiftRightDown) && e.shiftKey) return;
    if ((kbMask & bit) !== 0) {
      kbMask &= ~bit;
      pushButtons();
    }
  });
  window.addEventListener('blur', clearHeldInputs);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) clearHeldInputs();
  });

  // Preload sp1-emu.wasm bytes cleanly
  (async function preloadWasm() {
    try {
      const resp = await fetch(ASSETS.wasm);
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      wasmBytes = await resp.arrayBuffer();
      wasmSizeKB = Math.round(wasmBytes.byteLength / 1024);
      $('stWasm').textContent = `${wasmSizeKB} KB OK`;
    } catch (err) {
      $('stWasm').textContent = 'Load err';
      $('fwStatus').textContent = `Could not load emulator engine: ${err.message || err}`;
      $('fwStatus').className = 'status-line warn';
    }
  })();

  // Client-side Intel HEX parser (00/01/02/04 records)
  function parseIntelHex(text) {
    const flash = new Uint8Array(1024 * 1024);
    flash.fill(0xFF);
    let upper = 0;
    let minAddr = 0xFFFFFFFF;
    let maxAddr = 0;
    for (const raw of text.split(/\r?\n/)) {
      const ln = raw.trim();
      if (!ln || ln[0] !== ':') continue;
      const cnt = parseInt(ln.slice(1, 3), 16);
      const addr = parseInt(ln.slice(3, 7), 16);
      const type = parseInt(ln.slice(7, 9), 16);
      if (!Number.isFinite(cnt) || !Number.isFinite(addr) || !Number.isFinite(type)) continue;
      if (type === 0x04 && cnt === 2) upper = parseInt(ln.slice(9, 13), 16) << 16;
      else if (type === 0x02 && cnt === 2) upper = parseInt(ln.slice(9, 13), 16) << 4;
      else if (type === 0x00) {
        const base = (upper + addr) >>> 0;
        if (base < minAddr) minAddr = base;
        for (let i = 0; i < cnt; i++) {
          if (base + i < flash.length) {
            flash[base + i] = parseInt(ln.slice(9 + i * 2, 11 + i * 2), 16);
            if (base + i + 1 > maxAddr) maxAddr = base + i + 1;
          }
        }
      } else if (type === 0x01) break;
    }
    if (minAddr >= maxAddr) throw new Error('Intel HEX contains no data records.');
    return { bytes: flash.slice(minAddr, maxAddr), vtor: minAddr };
  }

  async function sha256Short(bytes) {
    if (!crypto || !crypto.subtle) return 'local';
    const d = await crypto.subtle.digest('SHA-256', bytes);
    return Array.from(new Uint8Array(d).slice(0, 6)).map((b) => b.toString(16).padStart(2, '0')).join('');
  }

  function updateFlashCard(bytesLen, vtor) {
    dbg.flashBytes = bytesLen;
    const pct = (bytesLen / APP_FLASH_MAX) * 100;
    const kb = (bytesLen / 1024).toFixed(1);
    $('stFlash').textContent = `${kb} / 860 KB (${pct.toFixed(1)}%)`;
    setBar($('barFlash'), pct);
    $('stVtor').textContent = `VTOR 0x${vtor.toString(16).toUpperCase()}`;
  }

  async function loadFirmwareFile(file) {
    if (!file) return;
    try {
      const ab = await file.arrayBuffer();
      if (/\.hex$/i.test(file.name)) {
        const parsed = parseIntelHex(new TextDecoder().decode(ab));
        fwBytes = parsed.bytes;
        fwVtor = parsed.vtor;
      } else {
        fwBytes = new Uint8Array(ab);
        fwVtor = 0x20000;
      }
      if (fwVtor + fwBytes.length > 1024 * 1024) {
        throw new Error('Firmware image exceeds 1 MB nRF52840 Flash.');
      }
      fwName = file.name;
      lastHidState = null;
      lastUsbd = 0;
      lastUacInfo = 0;
      dbg.vid = 0;
      dbg.pid = 0;
      wakesSelected = 'Plaits';
      wakesEngineIdx = 1;
      const hash = await sha256Short(fwBytes);
      $('fwNameLabel').textContent = fwName;
      $('fwStatus').textContent = `${(fwBytes.length / 1024).toFixed(1)} KB · sha256:${hash}… · Ready to boot`;
      $('fwStatus').className = 'status-line ok';
      $('fwEmptyLinks').classList.add('hidden');
      $('stageDropOverlay').classList.add('hidden');
      $('stageHudTr')?.classList.remove('hidden');
      $('stageHudBr')?.classList.remove('hidden');
      $('btnPickFw').classList.remove('hidden');
      $('btnPickFw').textContent = 'Swap .bin';
      $('btnPickFw').classList.remove('primary');
      $('badgeState').classList.remove('hidden');
      $('badgeStateTop').textContent = `${Math.round(fwBytes.length / 1024)} KB loaded`;
      $('badgeStateTop').className = 'badge ok';
      setStageState('Loaded · Click Power On', '');
      updateFlashCard(fwBytes.length, fwVtor);
      renderControlsAndCaps();
      setActiveTab('controls');
      $('btnPowerStart').disabled = false;
      $('btnPowerStart').classList.toggle('is-ready', !running || dbg.poweredOff);
      $('btnPowerOff').disabled = !running || dbg.poweredOff;
      if (usbCheckTimer) { clearTimeout(usbCheckTimer); usbCheckTimer = null; }
      $('btnUsbCable').disabled = false;
      $('btnUsbCable').textContent = usbPlugged ? 'USB Cable: Plugged' : 'USB Cable: Unplugged';
      $('btnUsbCable').title = 'Plug or unplug virtual USB-C cable (VBUS)';
      if (running) {
        bootStartMs = performance.now();
        sendWorklet({
          type: 'boot',
          firmwareBytes: fwBytes,
          vtor: fwVtor,
          fwLen: fwBytes.length,
          vbus: usbPlugged,
          bootButtons: (kbMask | ptrMask) >>> 0
        });
      }
    } catch (err) {
      $('fwStatus').textContent = `Firmware error: ${err.message || err}`;
      $('fwStatus').className = 'status-line warn';
    }
  }

  // Stage-first + strip firmware pickers
  const stageBox = $('stageContainer');
  const fwInput = $('fwFileInput');
  $('btnPickFw').addEventListener('click', (e) => { fwInput.click(); e.currentTarget.blur(); });
  $('btnStagePickFw').addEventListener('click', (e) => { e.stopPropagation(); fwInput.click(); e.currentTarget.blur(); });
  const stageDropCard = document.querySelector('#stageDropOverlay .stage-drop-inner');
  if (stageDropCard) {
    stageDropCard.style.cursor = 'pointer';
    stageDropCard.addEventListener('click', (e) => {
      if (e.target.closest('button, a')) return;
      fwInput.click();
    });
  }
  fwInput.addEventListener('change', () => { if (fwInput.files && fwInput.files[0]) loadFirmwareFile(fwInput.files[0]); });
  stageBox.addEventListener('dragover', (e) => { e.preventDefault(); stageBox.classList.add('is-drag'); });
  stageBox.addEventListener('dragleave', () => stageBox.classList.remove('is-drag'));
  stageBox.addEventListener('drop', (e) => {
    e.preventDefault();
    stageBox.classList.remove('is-drag');
    if (e.dataTransfer && e.dataTransfer.files && e.dataTransfer.files[0]) {
      loadFirmwareFile(e.dataTransfer.files[0]);
    }
  });

  function pushMidiBytes(label, arr) {
    if (!arr || arr.length === 0) return;
    const hex = arr.map((b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
    midiLines.push(`[${label}] ${hex}`);
    if (midiLines.length > 60) midiLines = midiLines.slice(-60);
    dbg.midiLines = midiLines.length;
    $('midiLog').textContent = midiLines.join('\n');
    $('midiLog').scrollTop = $('midiLog').scrollHeight;
    $('tabBtnMidi').classList.add('has-live');
    if (webMidiOut) {
      try { webMidiOut.send(arr); } catch (_) {}
    }
    if (bc) {
      try { bc.postMessage({ source: 'sp1-emu', bus: label, bytes: arr }); } catch (_) {}
    }
  }

  // Exact sp1_live_state_t binary layout (firmware/hal/sp1_live_state.h)
  function decodeHid(hid) {
    if (!hid || hid.length < 32 || hid[0] !== 0x51) return;
    const modeId = hid[2];
    const masterVol = hid[3];
    const audioBt = hid[22];
    const srcFlags = hid[23];
    const fxFlags = hid[24];
    const sendPage = hid[25];
    const presets = hid[26];
    const songIdx = hid[27];
    const vbatMv = hid[28] | (hid[29] << 8);
    const cpuAvg = hid[30];
    const cpuPeak = hid[31];
    const activeSrc = (srcFlags >> 4) & 0x03;
    const fxPage = (srcFlags & 0x40) !== 0;
    const fxBypass = (srcFlags & 0x80) !== 0;
    const echoOn = (fxFlags & 0x01) !== 0;
    const phaserOn = (fxFlags & 0x02) !== 0;
    const warpOn = (fxFlags & 0x04) !== 0;
    const echoStyle = (fxFlags >> 3) & 0x03;
    const sirenOn = (fxFlags & 0x20) !== 0;
    const subpage = (sendPage >> 4) & 0x0F;
    const hpPlug = (audioBt & 0x20) !== 0;

    lastHidState = {
      modeId, masterVol, activeSrc, fxPage, fxBypass,
      echoOn, phaserOn, warpOn, echoStyle, sirenOn, subpage,
      sirenPreset: presets & 0x0F, syndrumPreset: (presets >> 4) & 0x0F,
      songIdx, vbatMv, cpuAvg, cpuPeak, hpPlug
    };

    dbg.modeId = modeId;
    dbg.cpuAvg = cpuAvg;
    dbg.cpuPeak = cpuPeak;

    const mLabel = MODE_NAMES[modeId] || `Mode ${modeId}`;
    $('stMode').textContent = mLabel;
    $('stModeShort').textContent = mLabel;
    $('stModeSub').textContent = `Vol ${masterVol}% · ${(vbatMv / 1000).toFixed(2)} V`;

    if (modeId === 1 || modeId === 2) {
      $('stPage').textContent = fxPage ? 'Deep FX Page' : `Main · ${ECHO_STYLES[echoStyle]}`;
      const tags = [];
      if (echoOn) tags.push('Echo');
      if (phaserOn) tags.push('Phaser');
      if (sirenOn) tags.push('Siren');
      if (warpOn) tags.push('Warp');
      if (fxBypass) tags.push('Bypass');
      $('stPageSub').textContent = tags.length ? tags.join(' · ') : `Siren #${(presets & 0x0F) + 1}`;
    } else if (modeId === 3) {
      $('stPage').textContent = `M3: ${M3_PAGES[subpage] || 'Page ' + (subpage + 1)}`;
      $('stPageSub').textContent = `${ECHO_STYLES[echoStyle]}${phaserOn ? ' · Phaser' : ''}`;
    } else if (modeId === 4 || modeId === 5) {
      $('stPage').textContent = `Bank ${subpage + 1} / 4`;
      $('stPageSub').textContent = modeId === 4 ? 'Unit #1 · Ch 1' : 'Unit #2 · Ch 2';
    }

    const srcName = SRC_NAMES[activeSrc] || 'Idle';
    const hzTxt = lastHidHz > 0 ? ` · ${lastHidHz} Hz` : '';
    $('stSource').textContent = `${srcName}${songIdx < 60 && activeSrc === 2 ? ' #' + (songIdx + 1) : ''}`;
    $('stSourceSub').textContent = `HID${hzTxt}${hpPlug ? ' · HP' : ' · Spk'}`;
    renderControlsAndCaps();
  }

  function renderSiliconStats(stats, usbd, uacInfo) {
    if (!stats || stats.length < 16) return;
    const corePct = (stats[0] || 0) / 10;
    const sramUsed = stats[1] || 0;
    const stackPeak = stats[3] || 0;
    const i2sBlk = stats[4] || 0;
    const isoPkts = stats[5] || 0;
    const emmcSlots = stats[7] || 0;
    const vid = stats[9] || 0;
    const pid = stats[10] || 0;
    const fwLen = stats[12] || 0;
    const uacCh = uacInfo & 0xFF;
    const isUac2 = ((uacInfo >> 8) & 1) !== 0;
    const isoinActive = ((uacInfo >> 16) & 1) !== 0;

    dbg.coreCpuPct = corePct;
    dbg.sramUsed = sramUsed;
    dbg.stackPeak = stackPeak;
    dbg.i2sBlk = i2sBlk;
    dbg.isoPkts = isoPkts;
    dbg.vid = vid;
    dbg.pid = pid;

    if (fwLen > 0 && dbg.flashBytes !== fwLen) updateFlashCard(fwLen, fwVtor);

    const sramPct = (sramUsed / SRAM_MAX) * 100;
    $('stSram').textContent = `${(sramUsed / 1024).toFixed(0)} / 256 KB active`;
    setBar($('barSram'), sramPct);
    $('stStack').textContent = `SP ${(stackPeak / 1024).toFixed(1)} KB`;

    if (lastHidState) {
      $('stCpu').textContent = `FW ${lastHidState.cpuAvg}% (pk ${lastHidState.cpuPeak}%)`;
      $('stCpuShort').textContent = `CPU ${lastHidState.cpuAvg}%`;
      setBar($('barCpu'), lastHidState.cpuAvg);
    } else {
      $('stCpu').textContent = `Core ${corePct.toFixed(1)}%`;
      $('stCpuShort').textContent = `Core ${corePct.toFixed(1)}%`;
      setBar($('barCpu'), corePct);
      if (vid || pid) {
        const usbId = `USB ${vid.toString(16).padStart(4, '0').toUpperCase()}:${pid.toString(16).padStart(4, '0').toUpperCase()}`;
        $('stMode').textContent = usbId;
        $('stModeShort').textContent = usbId;
        $('stModeSub').textContent = 'Generic SP-1 firmware';
      }
      const uacLabel = isUac2 ? 'UAC2' : 'UAC1';
      const chSuffix = uacCh > 0 ? ` ${uacCh}ch` : '';
      const dirLabel = ((usbd & 2) && (usbd & 16)) ? 'I/O' : (usbd & 2) ? 'OUT' : (usbd & 16) ? 'IN' : '';
      if (dirLabel) {
        $('stSource').textContent = isoPkts > 0
          ? `${uacLabel} ${dirLabel}${chSuffix} · ${isoPkts} pkts`
          : `${uacLabel} ${dirLabel}${chSuffix} · I2S ${i2sBlk} blk`;
      } else {
        $('stSource').textContent = isoPkts > 0 ? `${uacLabel}${chSuffix} ${isoPkts} pkts` : `I2S ${i2sBlk} blk`;
      }
      $('stSourceSub').textContent = `I2S ${i2sBlk} blk${isoinActive ? ' · ISOIN' : ''} · SRAM ${(sramUsed / 1024).toFixed(0)} KB`;
    }

    const memMb = lastWasmMemBytes > 0 ? (lastWasmMemBytes / (1024 * 1024)).toFixed(1) : '4.0';
    $('stWasm').textContent = `${wasmSizeKB} KB · Host ${lastHostCpuPct}%`;
    $('stIo').textContent = `Cache ${emmcSlots}/128 · ${lastEmmcMisses} miss · ${memMb} MB`;
  }

  function wireDirectEmmcChannel() {
    if (!workletNode || !emmcWorker || emmcChannel) return;
    emmcChannel = new MessageChannel();
    workletNode.port.postMessage({ type: 'emmc_port', port: emmcChannel.port1 }, [emmcChannel.port1]);
    emmcWorker.postMessage({ type: 'worklet_port', port: emmcChannel.port2 }, [emmcChannel.port2]);
  }

  // Perceptual inverse-gamma LED decode: firmwares output gamma-2.2 PWM duties
  // (e.g., 56/255 ≈ 50% perceived brightness, 1/255 idle glow), so map them back
  // above sp1-manual-engine's dark cutoff while keeping 0 truly off.
  function ledVis(raw) {
    const v = Number(raw) || 0;
    if (v <= 0) return 0;
    return Math.min(1, Math.max(0.22, Math.pow(v / 255, 0.45)));
  }

  function cancelAutoWake() {
    if (autoWakeTimer) {
      clearTimeout(autoWakeTimer);
      autoWakeTimer = null;
    }
  }

  function syncUsbCableCap(usbd) {
    const btn = $('btnUsbCable');
    if (!btn || !running || dbg.poweredOff) return;
    if (usbd & 1) {
      btn.disabled = false;
      btn.classList.toggle('is-toggle-on', usbPlugged);
      btn.textContent = usbPlugged ? 'USB Cable: Plugged' : 'USB Cable: Unplugged';
      btn.title = 'Plug or unplug virtual USB-C cable (VBUS)';
    } else if (dbg.i2sBlk > 40 || (bootStartMs > 0 && performance.now() - bootStartMs > 1800)) {
      btn.disabled = true;
      btn.classList.remove('is-toggle-on');
      btn.textContent = 'USB-C: Unused';
      btn.title = 'This firmware does not enable USB';
    }
  }

  function scheduleWakesAutoHold() {
    cancelAutoWake();
    if (fwProfileId !== 'wakes') return;
    ptrMask |= BTN.FN;
    pushButtons();
    autoWakeTimer = setTimeout(() => {
      autoWakeTimer = null;
      if (ptrMask & BTN.FN) {
        ptrMask &= ~BTN.FN;
        pushButtons();
      }
    }, 1850);
  }

  function applyPoweredOffUi() {
    cancelAutoWake();
    running = false;
    dbg.running = false;
    dbg.poweredOff = true;
    dbg.leds = [0, 0, 0, 0, 0, 0, 0, 0];
    dbg.hostCpuPct = 0;
    dbg.inPeak = 0;
    dbg.outPeak = 0;
    lastHidState = null;
    lastUsbd = 0;
    lastUacInfo = 0;
    if (stage.trackLeds && stage.sideLeds) {
      for (let i = 0; i < 4; i++) {
        stage.trackLeds[i].setLevel(0);
        stage.sideLeds[i].setLevel(0);
      }
    }
    updateVu($('vuInFill'), 0);
    updateVu($('vuOutFill'), 0);
    setStageState('Powered Off', '');
    $('stModeShort').textContent = 'Off';
    $('stCpuShort').textContent = '0%';
    $('btnPowerStart').disabled = !fwBytes;
    $('btnPowerStart').classList.toggle('is-ready', Boolean(fwBytes));
    $('btnPowerOff').disabled = true;
  }

  async function ensureStarted(holdMask) {
    if (!wasmBytes || !fwBytes) return;
    const bootMask = holdMask !== undefined ? (holdMask >>> 0) : ((kbMask | ptrMask) >>> 0);
    if (!actx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      actx = new AC({ sampleRate: 48000, latencyHint: 'interactive' });
      await actx.audioWorklet.addModule(ASSETS.worklet);
      workletNode = new AudioWorkletNode(actx, 'sp1-emu-processor', {
        numberOfInputs: 1,
        numberOfOutputs: 1,
        outputChannelCount: [2],
        channelCount: 2,
        channelCountMode: 'explicit'
      });
      workletNode.port.onmessage = (ev) => {
        const m = ev.data || {};
        if (m.type === 'ready') {
          running = true;
          dbg.running = true;
          dbg.poweredOff = false;
          bootStartMs = performance.now();
          $('btnPowerOff').disabled = false;
          setStageState('Running', 'ok');
          if (emmcPendingTotal > 0) {
            sendWorklet({ type: 'emmc_init', totalBlocks512: emmcPendingTotal });
          }
          wireDirectEmmcChannel();
          for (let i = 0; i < 4; i++) sendWorklet({ type: 'fader', idx: i, val: faders[i] });
          if (hpPlugged) sendWorklet({ type: 'hp', plugged: true });
          if (dbg.deckPlaying && deckMediaSrc && workletNode) {
            try { deckMediaSrc.disconnect(); } catch (_) {}
            deckMediaSrc.connect(workletNode);
            sendWorklet({ type: 'usb_stream', active: true });
          } else if (activeAudioSrcNode && workletNode) {
            sendWorklet({ type: 'usb_stream', active: true });
          }
          updateAudioInStatus();
          pushButtons();
        } else if (m.type === 'booted') {
          running = true;
          dbg.running = true;
          dbg.poweredOff = false;
          bootStartMs = performance.now();
          $('btnPowerOff').disabled = false;
          lastHidState = null;
          lastUsbd = 0;
          lastUacInfo = 0;
          dbg.usbd = 0;
          dbg.uacInfo = 0;
          dbg.leds = [0, 0, 0, 0, 0, 0, 0, 0];
          dbg.halt = 0;
          dbg.i2sBlk = 0;
          dbg.isoPkts = 0;
          dbg.vid = 0;
          dbg.pid = 0;
          $('btnUsbCable').disabled = false;
          $('btnUsbCable').classList.toggle('is-toggle-on', usbPlugged);
          $('btnUsbCable').textContent = usbPlugged ? 'USB Cable: Plugged' : 'USB Cable: Unplugged';
          $('btnPowerStart').classList.remove('is-ready');
          setStageState('Running', 'ok');
          if (dbg.deckPlaying && deckMediaSrc && workletNode) {
            try { deckMediaSrc.disconnect(); } catch (_) {}
            deckMediaSrc.connect(workletNode);
            sendWorklet({ type: 'usb_stream', active: true });
          } else if (activeAudioSrcNode && workletNode) {
            sendWorklet({ type: 'usb_stream', active: true });
          }
          updateAudioInStatus();
          pushButtons();
        } else if (m.type === 'powered_off') {
          applyPoweredOffUi();
        } else if (m.type === 'emmc_need' && emmcWorker) {
          emmcWorker.postMessage({ type: 'need', sector: m.sector, prefetch: 32 });
        } else if (m.type === 'state') {
          if (m.leds) {
            dbg.leds = Array.from(m.leds);
            if (!isHelpModalOpen() && stage.trackLeds && stage.sideLeds) {
              for (let i = 0; i < 4; i++) {
                stage.trackLeds[i].setLevel(ledVis(m.leds[i] || 0));
                stage.sideLeds[i].setLevel(ledVis(m.leds[i + 4] || 0));
              }
            }
          }
          dbg.halt = m.halt || 0;
          if (typeof m.hidHz === 'number') lastHidHz = m.hidHz;
          if (typeof m.hostCpuPct === 'number') { lastHostCpuPct = m.hostCpuPct; dbg.hostCpuPct = m.hostCpuPct; }
          if (typeof m.wasmMemBytes === 'number') lastWasmMemBytes = m.wasmMemBytes;
          if (typeof m.emmcMisses === 'number') { lastEmmcMisses = m.emmcMisses; dbg.emmcMisses = m.emmcMisses; }
          if (typeof m.emmcServed === 'number') { lastEmmcServed = m.emmcServed; dbg.emmcServed = m.emmcServed; }
          if (typeof m.inPeak === 'number') { dbg.inPeak = m.inPeak; updateVu($('vuInFill'), m.inPeak); }
          if (typeof m.outPeak === 'number') { dbg.outPeak = m.outPeak; updateVu($('vuOutFill'), m.outPeak); }
          dbg.poweredOff = !!m.poweredOff;

          const usbd = m.usbd || 0;
          const uacInfo = m.uacInfo || 0;
          lastUsbd = usbd;
          lastUacInfo = uacInfo;
          dbg.usbd = usbd;
          dbg.uacInfo = uacInfo;
          updateAudioInStatus();
          syncUsbCableCap(usbd);

          if (m.poweredOff) {
            setStageState('Powered Off', '');
          } else if (m.halt) {
            setStageState(`Halted (${m.halt})`, 'accent');
          } else if (running) {
            const pMode = lastHidState && MODE_NAMES[lastHidState.modeId];
            if (pMode) {
              setStageState(`Running · ${pMode}`, 'ok');
            } else if (fwProfileId === 'wakes' && dbg.i2sBlk === 0 && (dbg.leds || []).every((v) => v === 0)) {
              setStageState('Standby · Click Power On', '');
            } else {
              setStageState(`Running · ${fwProfileId === 'wakes' ? wakesSelected : fwProfileId === 'generic' ? (fwName || 'Firmware') : $('ctrlTitle').textContent}`, 'ok');
            }
          }

          if (m.hid) decodeHid(m.hid);
          if (m.stats) renderSiliconStats(m.stats, usbd, uacInfo);
          renderControlsAndCaps();
          if (m.trsMidi && m.trsMidi.length) pushMidiBytes('TRS', m.trsMidi);
          if (m.usbMidi && m.usbMidi.length) pushMidiBytes('USB', m.usbMidi);
          if (m.cdcTx && m.cdcTx.length) handleCdcTx(m.cdcTx);
        } else if (m.type === 'error') {
          $('fwStatus').textContent = m.message;
          $('fwStatus').className = 'status-line warn';
        }
      };
      workletNode.connect(actx.destination);
      sendWorklet({
        type: 'init',
        wasmBytes: wasmBytes.slice(0),
        firmwareBytes: fwBytes,
        vtor: fwVtor,
        fwLen: fwBytes.length,
        vbus: usbPlugged,
        bootButtons: bootMask
      });
    } else {
      await actx.resume();
      sendWorklet({
        type: 'boot',
        firmwareBytes: fwBytes,
        vtor: fwVtor,
        fwLen: fwBytes.length,
        vbus: usbPlugged,
        bootButtons: bootMask
      });
    }
    if (actx.state !== 'running') await actx.resume();
  }

  // 1-Click Power On / Power Off & unambiguous cable/jack controls
  const btnPower = $('btnPowerStart');
  btnPower.addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!fwBytes) return;
    if (!running || dbg.poweredOff) {
      if (fwProfileId === 'wakes') {
        ptrMask |= BTN.FN;
        syncButtonsVisual((kbMask | ptrMask) >>> 0);
        await ensureStarted((kbMask | ptrMask) >>> 0);
        scheduleWakesAutoHold();
      } else {
        await ensureStarted((kbMask | ptrMask) >>> 0);
      }
      return;
    }
    // Already running: wake from standby via FN hold without resetting SRAM/chip
    if (fwProfileId === 'wakes' || (dbg.i2sBlk === 0 && (dbg.usbd & 1) === 0)) {
      cancelAutoWake();
      ptrMask |= BTN.FN;
      pushButtons();
      autoWakeTimer = setTimeout(() => {
        autoWakeTimer = null;
        if (ptrMask & BTN.FN) {
          ptrMask &= ~BTN.FN;
          pushButtons();
        }
      }, 1850);
    }
  });

  $('btnPowerOff').addEventListener('click', (e) => {
    e.currentTarget.blur();
    cancelAutoWake();
    clearHeldInputs();
    if (workletNode) {
      sendWorklet({ type: 'power_off' });
    }
    applyPoweredOffUi();
  });

  $('btnUsbCable').addEventListener('click', (e) => {
    if (e.currentTarget.disabled) return;
    usbPlugged = !usbPlugged;
    $('btnUsbCable').textContent = usbPlugged ? 'USB Cable: Plugged' : 'USB Cable: Unplugged';
    $('btnUsbCable').classList.toggle('is-toggle-on', usbPlugged);
    $('btnUsbCable').setAttribute('aria-pressed', String(usbPlugged));
    sendWorklet({ type: 'vbus', plugged: usbPlugged });
    e.currentTarget.blur();
  });
  $('btnHpJack').addEventListener('click', (e) => {
    hpPlugged = !hpPlugged;
    $('btnHpJack').textContent = hpPlugged ? 'HP Jack: Plugged' : 'HP Jack: Unplugged';
    $('btnHpJack').classList.toggle('is-toggle-on', hpPlugged);
    $('btnHpJack').setAttribute('aria-pressed', String(hpPlugged));
    sendWorklet({ type: 'hp', plugged: hpPlugged });
    e.currentTarget.blur();
  });

  // Virtual USB-C Audio In helpers (streaming <audio> deck + Tab Audio + Mic/Line-In)
  function formatUsbAudioNote(usbd, uacInfo) {
    const ch = uacInfo & 0xFF;
    const isUac2 = ((uacInfo >> 8) & 1) !== 0;
    const proto = isUac2 ? 'UAC2' : 'UAC1';
    const chTxt = ch > 0 ? ` ${ch}ch` : '';
    if ((usbd & 2) !== 0) {
      return { text: `streaming into USB-C Audio In (${proto}${chTxt}).`, warn: false };
    }
    if ((usbd & 1) !== 0 && (usbd & 16) !== 0) {
      return { text: `firmware exposes USB Audio Out (${proto}${chTxt} IN) only (no USB Audio In).`, warn: true };
    }
    if ((usbd & 1) !== 0) {
      return { text: 'firmware has no USB-C Audio In endpoint.', warn: true };
    }
    return { text: 'waiting for USB enumeration…', warn: false };
  }

  function updateAudioInStatus() {
    if (activeAudioMode === 'deck' && dbg.deckPlaying) {
      const note = formatUsbAudioNote(lastUsbd, lastUacInfo);
      $('usbInStatus').textContent = `Playing ${activeDeckFileName || 'audio'} — ${note.text}`;
      $('usbInStatus').className = note.warn ? 'status-line warn' : 'status-line ok';
    } else if (activeAudioMode === 'tab' && activeAudioSrcNode) {
      const note = formatUsbAudioNote(lastUsbd, lastUacInfo);
      $('usbInStatus').textContent = `Tab audio — ${note.text}`;
      $('usbInStatus').className = note.warn ? 'status-line warn' : 'status-line ok';
    } else if (activeAudioMode === 'mic' && activeAudioSrcNode) {
      const note = formatUsbAudioNote(lastUsbd, lastUacInfo);
      $('usbInStatus').textContent = `Line in — ${note.text}`;
      $('usbInStatus').className = note.warn ? 'status-line warn' : 'status-line ok';
    }
  }

  function stopDeckPlayback(keepPausedUi) {
    if (deckEl && !deckEl.paused) { try { deckEl.pause(); } catch (_) {} }
    if (deckMediaSrc) { try { deckMediaSrc.disconnect(); } catch (_) {} }
    dbg.deckPlaying = false;
    sendWorklet({ type: 'usb_stream', active: false });
    $('btnDeckPlay').textContent = '▶ Play';
    if (keepPausedUi) {
      $('usbInBadge').textContent = 'Paused';
      $('usbInBadge').className = 'badge';
      $('tabBtnAudio').classList.remove('has-live');
      if (activeDeckFileName) {
        $('usbInStatus').textContent = `Paused ${activeDeckFileName}`;
        $('usbInStatus').className = 'status-line';
      }
    }
  }

  function stopAudioIn() {
    activeAudioMode = 'none';
    if (activeAudioSrcNode) { try { activeAudioSrcNode.disconnect(); } catch (_) {} activeAudioSrcNode = null; }
    stopDeckPlayback(false);
    if (activeStream) { activeStream.getTracks().forEach((t) => t.stop()); activeStream = null; }
    updateVu($('vuInFill'), 0);
    $('usbInBadge').textContent = 'Off';
    $('usbInBadge').className = 'badge';
    $('usbInStatus').textContent = 'Idle';
    $('usbInStatus').className = 'status-line';
    $('tabBtnAudio').classList.remove('has-live');
    $('btnStopAudioIn').classList.add('hidden');
  }
  $('btnStopAudioIn').addEventListener('click', (e) => { stopAudioIn(); e.currentTarget.blur(); });

  $('btnTabAudio').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!navigator.mediaDevices || !navigator.mediaDevices.getDisplayMedia) {
      $('usbInStatus').textContent = 'Tab Audio requires Chrome or Edge on desktop. Use Local Audio File on Safari/mobile.';
      $('usbInStatus').className = 'status-line warn';
      return;
    }
    if (!fwBytes) {
      $('usbInStatus').textContent = 'Load a .bin or .hex firmware file first.';
      $('usbInStatus').className = 'status-line warn';
      return;
    }
    try {
      stopAudioIn();
      await ensureStarted();
      const stream = await navigator.mediaDevices.getDisplayMedia({ audio: true, video: true });
      const audioTracks = stream.getAudioTracks();
      if (!audioTracks.length) {
        stream.getTracks().forEach((t) => t.stop());
        throw new Error('No audio track shared. Check "Share tab audio".');
      }
      activeStream = stream;
      activeAudioSrcNode = actx.createMediaStreamSource(new MediaStream(audioTracks));
      activeAudioSrcNode.connect(workletNode);
      activeAudioMode = 'tab';
      sendWorklet({ type: 'usb_stream', active: true });
      $('usbInBadge').textContent = 'Tab Live';
      $('usbInBadge').className = 'badge ok';
      $('tabBtnAudio').classList.add('has-live');
      $('btnStopAudioIn').classList.remove('hidden');
      updateAudioInStatus();
    } catch (err) {
      $('usbInStatus').textContent = `Tab Audio: ${err.message || err}`;
      $('usbInStatus').className = 'status-line warn';
    }
  });

  $('btnMicIn').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    $('micDeviceRow').classList.toggle('hidden');
    if (!navigator.mediaDevices || !navigator.mediaDevices.enumerateDevices) return;
    try {
      const devs = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'audioinput');
      const sel = $('micDeviceSel');
      sel.innerHTML = '';
      for (const d of devs) {
        const opt = document.createElement('option');
        opt.value = d.deviceId;
        opt.textContent = d.label || `Audio Input (${d.deviceId.slice(0, 6)})`;
        sel.appendChild(opt);
      }
    } catch (_) {}
  });
  $('btnStartMic').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!fwBytes) {
      $('usbInStatus').textContent = 'Load a .bin or .hex firmware file first.';
      $('usbInStatus').className = 'status-line warn';
      return;
    }
    try {
      stopAudioIn();
      await ensureStarted();
      const deviceId = $('micDeviceSel').value || undefined;
      const stream = await navigator.mediaDevices.getUserMedia({
        audio: { deviceId: deviceId ? { exact: deviceId } : undefined, channelCount: 2, echoCancellation: false, noiseSuppression: false, autoGainControl: false }
      });
      activeStream = stream;
      activeAudioSrcNode = actx.createMediaStreamSource(stream);
      activeAudioSrcNode.connect(workletNode);
      activeAudioMode = 'mic';
      sendWorklet({ type: 'usb_stream', active: true });
      $('usbInBadge').textContent = 'Line In';
      $('usbInBadge').className = 'badge ok';
      $('tabBtnAudio').classList.add('has-live');
      $('btnStopAudioIn').classList.remove('hidden');
      updateAudioInStatus();
    } catch (err) {
      $('usbInStatus').textContent = `Audio Input: ${err.message || err}`;
      $('usbInStatus').className = 'status-line warn';
    }
  });

  // Streaming Local Audio File Deck
  const deckInput = $('audioDeckInput');
  const deckSeek = $('deckSeek');
  $('btnPickDeck').addEventListener('click', (e) => {
    e.currentTarget.blur();
    deckInput.value = '';
    deckInput.click();
  });
  deckEl.addEventListener('timeupdate', () => {
    const dur = deckEl.duration || 0;
    $('deckTime').textContent = `${fmtTime(deckEl.currentTime)} / ${fmtTime(dur)}`;
    if (!deckSeeking && dur > 0) deckSeek.value = String(Math.round((deckEl.currentTime / dur) * 1000));
  });
  deckEl.addEventListener('ended', () => {
    if (!deckLoop) {
      stopDeckPlayback(true);
    }
  });
  deckSeek.addEventListener('pointerdown', () => { deckSeeking = true; });
  deckSeek.addEventListener('pointerup', () => { deckSeeking = false; });
  deckSeek.addEventListener('input', () => {
    if (deckEl.duration > 0) deckEl.currentTime = (Number(deckSeek.value) / 1000) * deckEl.duration;
  });
  window.addEventListener('beforeunload', () => {
    if (deckObjectUrl) { URL.revokeObjectURL(deckObjectUrl); deckObjectUrl = null; }
  });

  async function startDeckPlayback() {
    if (!actx || !workletNode || !deckEl.src) return;
    if (!deckMediaSrc) deckMediaSrc = actx.createMediaElementSource(deckEl);
    try { deckMediaSrc.disconnect(); } catch (_) {}
    deckMediaSrc.connect(workletNode);
    deckEl.loop = deckLoop;
    if (actx.state !== 'running') await actx.resume();
    await deckEl.play();
    activeAudioMode = 'deck';
    dbg.deckPlaying = true;
    sendWorklet({ type: 'usb_stream', active: true });
    $('btnDeckPlay').textContent = '⏸ Pause';
    $('usbInBadge').textContent = 'Deck Live';
    $('usbInBadge').className = 'badge ok';
    $('tabBtnAudio').classList.add('has-live');
    $('btnStopAudioIn').classList.remove('hidden');
    updateAudioInStatus();
  }

  deckInput.addEventListener('change', async () => {
    const f = deckInput.files && deckInput.files[0];
    if (!f) return;
    if (!fwBytes) {
      $('usbInStatus').textContent = 'Load a .bin or .hex firmware file first.';
      $('usbInStatus').className = 'status-line warn';
      return;
    }
    try {
      stopAudioIn();
      if (!actx || !running || dbg.poweredOff) await ensureStarted();
      else if (actx.state !== 'running') await actx.resume();
      if (deckObjectUrl) { URL.revokeObjectURL(deckObjectUrl); deckObjectUrl = null; }
      deckObjectUrl = URL.createObjectURL(f);
      deckEl.src = deckObjectUrl;
      deckEl.load();
      deckEl.currentTime = 0;
      activeDeckFileName = f.name;
      deckSeek.value = '0';
      $('deckTime').textContent = '0:00 / 0:00';
      $('deckName').textContent = f.name;
      $('deckCtrlRow').classList.remove('hidden');
      await startDeckPlayback();
    } catch (err) {
      $('usbInStatus').textContent = `Audio deck error: ${err.message || err}`;
      $('usbInStatus').className = 'status-line warn';
    }
  });
  $('btnDeckLoop').addEventListener('click', (e) => {
    deckLoop = !deckLoop;
    $('btnDeckLoop').textContent = `Loop: ${deckLoop ? 'On' : 'Off'}`;
    deckEl.loop = deckLoop;
    e.currentTarget.blur();
  });
  $('btnDeckPlay').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!deckEl.src || !workletNode) return;
    if (!deckEl.paused) {
      stopDeckPlayback(true);
      return;
    }
    try {
      if (!actx || !running || dbg.poweredOff) await ensureStarted();
      else if (actx.state !== 'running') await actx.resume();
      await startDeckPlayback();
    } catch (err) {
      $('usbInStatus').textContent = `Audio deck error: ${err.message || err}`;
      $('usbInStatus').className = 'status-line warn';
    }
  });

  // Virtual eMMC Worker (connected directly to AudioWorklet via MessageChannel)
  function ensureEmmcWorker() {
    if (emmcWorker) return emmcWorker;
    emmcWorker = new Worker(ASSETS.emmcWorker);
    emmcWorker.onmessage = (ev) => {
      const m = ev.data || {};
      if (m.type === 'mounted') {
        emmcPendingTotal = m.totalBlocks512 || 0;
        if (!emmcChannel) {
          sendWorklet({ type: 'emmc_init', totalBlocks512: emmcPendingTotal });
          wireDirectEmmcChannel();
        }
        $('emmcBadge').textContent = `${m.songs.length} song(s)`;
        $('emmcBadge').className = 'badge ok';
        $('tabBtnEmmc').classList.add('has-live');
        $('emmcStatus').textContent = `${m.format} · ${m.songs.length} track(s) · 1 MB lookahead cache`;
        $('emmcStatus').className = 'status-line ok';
        $('emmcSongs').textContent = m.songs.map((s, i) => `${i + 1}. ${s}`).join('\n');
        $('emmcSongs').classList.remove('hidden');
        $('btnUnmount').classList.remove('hidden');
      } else if (m.type === 'emmc_batch' && m.data) {
        sendWorklet({ type: 'emmc_batch', startSec: m.startSec, count: m.count, data: m.data });
      } else if (m.type === 'unmounted') {
        emmcPendingTotal = 0;
        sendWorklet({ type: 'emmc_init', totalBlocks512: 0 });
        $('emmcBadge').textContent = 'Empty (4 GB blank)';
        $('emmcBadge').className = 'badge';
        $('tabBtnEmmc').classList.remove('has-live');
        $('emmcSongs').classList.add('hidden');
        $('btnUnmount').classList.add('hidden');
        $('emmcStatus').textContent = 'Unmounted — blank 4 GB virtual storage active.';
        $('emmcStatus').className = 'status-line';
      } else if (m.type === 'error') {
        $('emmcStatus').textContent = m.message;
        $('emmcStatus').className = 'status-line warn';
      }
    };
    wireDirectEmmcChannel();
    return emmcWorker;
  }

  async function mountFileList(fileList) {
    const files = Array.from(fileList || []);
    if (!files.length) return;
    const rawOrWav = [];
    const pcmTracks = [];
    for (const f of files) {
      if (/\.(mp3|flac|m4a|ogg)$/i.test(f.name)) {
        try {
          const AC = window.AudioContext || window.webkitAudioContext;
          const dc = actx || new AC({ sampleRate: 48000 });
          const decoded = await dc.decodeAudioData(await f.arrayBuffer());
          const chL = decoded.getChannelData(0);
          const chR = decoded.numberOfChannels > 1 ? decoded.getChannelData(1) : chL;
          const pcm = new Int16Array(decoded.length * 2);
          for (let i = 0; i < decoded.length; i++) {
            pcm[i * 2] = Math.max(-32767, Math.min(32767, (chL[i] * 32767) | 0));
            pcm[i * 2 + 1] = Math.max(-32767, Math.min(32767, (chR[i] * 32767) | 0));
          }
          pcmTracks.push({ name: f.name, pcm });
        } catch (_) {}
      } else {
        rawOrWav.push(f);
      }
    }
    ensureEmmcWorker().postMessage({ type: 'mount_files', files: rawOrWav, pcmTracks });
  }

  $('btnMountDir').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (typeof window.showDirectoryPicker === 'function') {
      try {
        const dir = await window.showDirectoryPicker();
        const collected = [];
        async function walk(handle, prefix) {
          for await (const [name, entry] of handle.entries()) {
            if (entry.kind === 'file') {
              const f = await entry.getFile();
              try { Object.defineProperty(f, '_relPath', { value: prefix + name }); } catch (_) {}
              collected.push(f);
            } else if (entry.kind === 'directory' && collected.length < 128) {
              await walk(entry, prefix + name + '/');
            }
          }
        }
        await walk(dir, '');
        await mountFileList(collected);
        return;
      } catch (err) {
        if (err && err.name === 'AbortError') return;
      }
    }
    $('emmcDirInput').click();
  });
  $('emmcDirInput').addEventListener('change', () => mountFileList($('emmcDirInput').files));
  $('btnMountFile').addEventListener('click', (e) => { e.currentTarget.blur(); $('emmcFileInput').click(); });
  $('emmcFileInput').addEventListener('change', () => mountFileList($('emmcFileInput').files));
  $('btnUnmount').addEventListener('click', (e) => {
    e.currentTarget.blur();
    if (emmcWorker) emmcWorker.postMessage({ type: 'unmount' });
  });

  // Shared folder sync for Tape Looper #transfer (File System Access API)
  let transferDirHandle = null;
  async function scanTransferDir(handle) {
    const collected = [];
    async function walk(h, prefix) {
      for await (const [name, entry] of h.entries()) {
        if (entry.kind === 'file') {
          if (/\.(wav|mp3|flac|m4a|ogg|img|bin)$/i.test(name)) {
            const f = await entry.getFile();
            try { Object.defineProperty(f, '_relPath', { value: prefix + name }); } catch (_) {}
            collected.push(f);
          }
        } else if (entry.kind === 'directory' && collected.length < 128) {
          await walk(entry, prefix + name + '/');
        }
      }
    }
    await walk(handle, '');
    if (collected.length) {
      await mountFileList(collected);
      $('emmcStatus').textContent = `Synced ${collected.length} file(s) from shared folder (${handle.name || 'local'}).`;
      $('emmcStatus').className = 'status-line ok';
    } else {
      $('emmcStatus').textContent = `Folder "${handle.name || 'local'}" has no WAV/audio files yet. Save takes in #transfer then click ↻ Refresh.`;
      $('emmcStatus').className = 'status-line';
    }
  }
  $('btnSyncTransferDir').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (typeof window.showDirectoryPicker !== 'function') {
      $('emmcStatus').textContent = 'Shared folder sync requires Chrome or Edge desktop (File System Access API). Use Mount Folder instead.';
      $('emmcStatus').className = 'status-line warn';
      return;
    }
    try {
      const dir = await window.showDirectoryPicker({ mode: 'readwrite', id: 'sp1-music-library' });
      transferDirHandle = dir;
      $('btnRefreshTransferDir').classList.remove('hidden');
      await scanTransferDir(dir);
    } catch (err) {
      if (err && err.name === 'AbortError') return;
      $('emmcStatus').textContent = `Folder sync error: ${err.message || err}`;
      $('emmcStatus').className = 'status-line warn';
    }
  });
  $('btnRefreshTransferDir').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!transferDirHandle) return;
    try {
      await scanTransferDir(transferDirHandle);
    } catch (err) {
      $('emmcStatus').textContent = `Refresh error: ${err.message || err}`;
      $('emmcStatus').className = 'status-line warn';
    }
  });

  // USB CDC ACM Virtual Serial Log & Local Bridge (ws://127.0.0.1:8767)
  let cdcWs = null;
  let cdcLines = [];
  function appendCdcLog(dir, bytes) {
    const arr = Array.from(bytes || []);
    const ascii = arr.map((b) => (b >= 32 && b < 127) ? String.fromCharCode(b) : '.').join('');
    const hex = arr.slice(0, 24).map((b) => b.toString(16).padStart(2, '0').toUpperCase()).join(' ');
    const line = `${dir} (${arr.length}B): ${ascii}  [${hex}${arr.length > 24 ? ' …' : ''}]`;
    cdcLines.push(line);
    if (cdcLines.length > 40) cdcLines.shift();
    const el = $('cdcLog');
    if (el) {
      el.textContent = cdcLines.join('\n');
      el.scrollTop = el.scrollHeight;
    }
    $('tabBtnSerial').classList.add('has-live');
  }
  function handleCdcTx(bytes) {
    const u8 = new Uint8Array(bytes);
    appendCdcLog('TX', u8);
    if (cdcWs && cdcWs.readyState === WebSocket.OPEN) {
      try { cdcWs.send(u8); } catch (_) {}
    }
  }
  function sendCdcRxBytes(bytes) {
    const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
    if (!u8.length) return;
    appendCdcLog('RX', u8);
    sendWorklet({ type: 'cdc_rx', data: u8 });
  }
  function buildSpq1Hello() {
    const pkt = new Uint8Array(24);
    pkt[0] = 0x53; pkt[1] = 0x50; pkt[2] = 0x51; pkt[3] = 0x31; // "SPQ1"
    pkt[4] = 1; pkt[5] = 0; pkt[6] = 1; pkt[7] = 0; // seq=1, op=1 (HELLO), len=0
    let crc = 0xFFFF;
    for (let i = 0; i < 22; i++) {
      crc ^= (pkt[i] << 8);
      for (let b = 0; b < 8; b++) crc = (crc & 0x8000) ? (((crc << 1) ^ 0x1021) & 0xFFFF) : ((crc << 1) & 0xFFFF);
    }
    pkt[22] = crc & 0xFF;
    pkt[23] = (crc >> 8) & 0xFF;
    return pkt;
  }
  $('btnCdcSpqHello').addEventListener('click', (e) => { e.currentTarget.blur(); sendCdcRxBytes(buildSpq1Hello()); });
  $('btnCdcSetupHello').addEventListener('click', (e) => {
    e.currentTarget.blur();
    sendCdcRxBytes(new TextEncoder().encode('A403HELLO?\n'));
  });
  $('btnClearCdc').addEventListener('click', (e) => {
    e.currentTarget.blur();
    cdcLines = [];
    $('cdcLog').textContent = 'Cleared.';
    $('tabBtnSerial').classList.remove('has-live');
  });
  $('btnCdcSend').addEventListener('click', (e) => {
    e.currentTarget.blur();
    const raw = ($('cdcInput').value || '').trim();
    if (!raw) return;
    if (/^([0-9a-fA-F]{2}\s*)+$/.test(raw)) {
      const bytes = raw.match(/[0-9a-fA-F]{2}/g).map((h) => parseInt(h, 16));
      sendCdcRxBytes(bytes);
    } else {
      sendCdcRxBytes(new TextEncoder().encode(raw + '\n'));
    }
    $('cdcInput').value = '';
  });
  $('btnCdcBridge').addEventListener('click', (e) => {
    e.currentTarget.blur();
    if (cdcWs) {
      try { cdcWs.close(); } catch (_) {}
      cdcWs = null;
      $('btnCdcBridge').textContent = 'Connect Serial Bridge';
      $('btnCdcBridge').classList.remove('ok');
      $('cdcBridgeStatus').textContent = 'Bridge: Disconnected (ws://127.0.0.1:8767)';
      return;
    }
    try {
      const ws = new WebSocket('ws://127.0.0.1:8767');
      ws.binaryType = 'arraybuffer';
      ws.onopen = () => {
        cdcWs = ws;
        $('btnCdcBridge').textContent = 'Disconnect Bridge';
        $('btnCdcBridge').classList.add('ok');
        $('cdcBridgeStatus').textContent = 'Bridge: Connected (ws://127.0.0.1:8767)';
      };
      ws.onmessage = (ev) => {
        if (ev.data instanceof ArrayBuffer) {
          sendCdcRxBytes(new Uint8Array(ev.data));
        }
      };
      ws.onclose = () => {
        cdcWs = null;
        $('btnCdcBridge').textContent = 'Connect Serial Bridge';
        $('btnCdcBridge').classList.remove('ok');
        $('cdcBridgeStatus').textContent = 'Bridge: Disconnected (run make emu-serial-bridge)';
      };
      ws.onerror = () => {
        $('cdcBridgeStatus').textContent = 'Bridge: Unavailable (run make emu-serial-bridge)';
      };
    } catch (err) {
      $('cdcBridgeStatus').textContent = `Bridge error: ${err.message || err}`;
    }
  });

  // MIDI Output & Tab Sync bridge
  $('btnClearMidi').addEventListener('click', (e) => {
    midiLines = [];
    dbg.midiLines = 0;
    $('midiLog').textContent = 'Cleared.';
    $('tabBtnMidi').classList.remove('has-live');
    e.currentTarget.blur();
  });
  $('btnBcToggle').addEventListener('click', (e) => {
    e.currentTarget.blur();
    if (bc) {
      bc.close();
      bc = null;
      $('btnBcToggle').textContent = 'Tab Sync: Off';
      $('btnBcToggle').setAttribute('aria-pressed', 'false');
      $('btnBcToggle').classList.remove('is-toggle-on');
    } else if (typeof BroadcastChannel !== 'undefined') {
      bc = new BroadcastChannel('dubspecial-sp1-midi');
      $('btnBcToggle').textContent = 'Tab Sync: On';
      $('btnBcToggle').setAttribute('aria-pressed', 'true');
      $('btnBcToggle').classList.add('is-toggle-on');
    }
  });
  $('btnEnableWebMidi').addEventListener('click', async (e) => {
    e.currentTarget.blur();
    if (!navigator.requestMIDIAccess) {
      $('midiLog').textContent = 'Web MIDI unavailable in this browser (use Chrome/Edge desktop or Tab Sync).';
      return;
    }
    try {
      const access = await navigator.requestMIDIAccess({ sysex: false });
      const sel = $('webMidiSel');
      const outs = Array.from(access.outputs.values());
      sel.innerHTML = '';
      if (!outs.length) {
        $('midiLog').textContent = 'No MIDI outputs found (enable macOS IAC Driver or loopMIDI).';
        return;
      }
      for (const o of outs) {
        const opt = document.createElement('option');
        opt.value = o.id;
        opt.textContent = o.name || o.id;
        sel.appendChild(opt);
      }
      const preferred = outs.find((o) => !/dub\+special|SP-1/i.test(o.name || '')) || outs[0];
      webMidiOut = preferred;
      sel.value = preferred.id;
      sel.onchange = () => { webMidiOut = access.outputs.get(sel.value) || null; };
      sel.classList.remove('hidden');
      $('btnEnableWebMidi').classList.add('ok');
    } catch (err) {
      $('midiLog').textContent = `Web MIDI error: ${err.message || err}`;
    }
  });

  function resyncBackgroundStageVisuals() {
    if (stage.trackLeds && stage.sideLeds) {
      for (let i = 0; i < 4; i++) {
        stage.trackLeds[i].setLevel(ledVis(dbg.leds[i] || 0));
        stage.sideLeds[i].setLevel(ledVis(dbg.leds[i + 4] || 0));
      }
    }
    syncButtonsVisual((kbMask | ptrMask) >>> 0);
    for (let i = 0; i < 4; i++) {
      stage.setFader(i, faders[i], false);
    }
  }

  document.querySelectorAll('#mobileNavMenu [data-nav-href]').forEach((btn) => {
    btn.addEventListener('click', () => {
      const target = btn.getAttribute('data-nav-href');
      if (!target) return;
      const lang = window.SP1I18n && typeof window.SP1I18n.getLang === 'function' ? window.SP1I18n.getLang() : 'en';
      if (lang && lang !== 'en') {
        try {
          const u = new URL(target, window.location.href);
          u.searchParams.set('lang', lang);
          window.location.href = u.href;
          return;
        } catch (_) {}
      }
      window.location.href = target;
    });
  });

  window.SP1EmuHelpHost = {
    setActiveTab,
    toggleFadersDrawer: (forceOpen) => {
      const drawer = $('faderDrawer');
      if (!drawer) return false;
      const nextHidden = forceOpen === undefined ? !drawer.classList.contains('hidden') : !forceOpen;
      drawer.classList.toggle('hidden', nextHidden);
      btnToggleFaders.setAttribute('aria-pressed', String(!nextHidden));
      return !nextHidden;
    },
    toggleKeysBar: (forceOpen) => {
      const bar = $('keysBar');
      if (!bar) return false;
      const nextHidden = forceOpen === undefined ? !bar.classList.contains('hidden') : !forceOpen;
      bar.classList.toggle('hidden', nextHidden);
      btnToggleKeys.setAttribute('aria-pressed', String(!nextHidden));
      return !nextHidden;
    },
    toggleTelemetryDrawer: (forceOpen) => {
      const det = $('telemetryDrawer');
      if (!det) return false;
      det.open = forceOpen === undefined ? !det.open : !!forceOpen;
      return det.open;
    },
    clearHeldInputs,
    resyncVisuals: resyncBackgroundStageVisuals,
    isHelpOpen: (next) => {
      if (next === undefined) return isHelpModalOpen();
      const b = !!next;
      if (b === helpModalOpen) return helpModalOpen;
      helpModalOpen = b;
      if (b) {
        clearHeldInputs();
      } else {
        resyncBackgroundStageVisuals();
      }
      return helpModalOpen;
    }
  };
})();
