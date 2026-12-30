/*
 * (   (  ( dub+special )  )   ) — Lockstep 128-frame AudioWorkletProcessor for /emu
 *
 * Runs the pure-C11 -> wasm32 ARMv7E-M Cortex-M4F + nRF52840 silicon emulator
 * directly on the audio thread (zero SharedArrayBuffer / COOP / COEP required).
 * Uses a direct MessageChannel to the eMMC Worker with proactive hit-based
 * lookahead prefetching (128-slot / 1 MB sliding cache) for glitch-free streaming.
 *
 * SPDX-License-Identifier: MIT
 */
'use strict';

const HOST_SAMPLE_RATE = (typeof sampleRate === 'number' && sampleRate > 0) ? sampleRate : 48000;

class SP1EmuProcessor extends AudioWorkletProcessor {
  constructor() {
    super();
    this.emu = null;
    this.mem = null;
    this.tick = 0;
    this.lastHidCount = 0;
    this.lastMissCount = 0;
    this.lastUsbd = -1;
    this.lastUacInfo = -1;
    this.usbStreaming = false;
    this.poweredOff = false;
    this.emmcPort = null;
    this.emmcMounted = false;
    this.emmcTotalSectors = 0;
    this.emmcPrefetchedEnd = 0;
    this.emmcInFlight = false;
    this.emmcServed = 0;
    this.winMs = 0;
    this.winTicks = 0;
    this.hostCpuPct = 0;
    this.stepMs = 0;
    this.hidWinTicks = 0;
    this.hidWinCount = 0;
    this.hidHz = 0;
    this.inPeakHold = 0;
    this.outPeakHold = 0;
    this.in48L = new Int16Array(2048);
    this.in48R = new Int16Array(2048);
    this.out48L = new Float32Array(2048);
    this.out48R = new Float32Array(2048);
    this.resetResampler();
    this.port.onmessage = (ev) => this.handleControlMessage(ev.data || {});
  }

  resetResampler() {
    this.in48Rd = 0;
    this.in48Wr = 0;
    this.in48Count = 0;
    this.inPos = 0;
    this.prevInL = 0;
    this.prevInR = 0;
    this.out48Rd = 0;
    this.out48Wr = 0;
    this.out48Count = 0;
    this.outPos = 0;
    this.prevOutL = 0;
    this.prevOutR = 0;
    this.prevUsbOutActive = false;
  }

  initEmmc(blocks) {
    this.lastMissCount = 0;
    this.emmcPrefetchedEnd = 0;
    this.emmcInFlight = false;
    this.emmcServed = 0;
    const b = blocks >>> 0;
    this.emmcMounted = b > 0;
    this.emmcTotalSectors = b >>> 4;
    this.emu.emu_emmc_init_cache(b);
  }

  commitBatch(startSec, count, data) {
    if (!this.emu || !this.emmcMounted || !data) return;
    const ptr = this.emu.emu_emmc_get_sector_buf_ptr();
    let buf = new Uint8Array(this.mem.buffer, ptr, 8192);
    for (let i = 0; i < count; i++) {
      const off = i * 8192;
      if (off + 8192 > data.length) break;
      if (buf.buffer !== this.mem.buffer) {
        buf = new Uint8Array(this.mem.buffer, ptr, 8192);
      }
      buf.set(data.subarray(off, off + 8192));
      this.emu.emu_emmc_commit_sector((startSec + i) >>> 0);
    }
    this.emmcServed += count;
    // Only advance contiguous lookahead window for forward streaming batches (not tail marker)
    if (startSec <= this.emmcPrefetchedEnd + 64 && startSec + count > this.emmcPrefetchedEnd && startSec < (this.emmcTotalSectors - 2)) {
      this.emmcPrefetchedEnd = startSec + count;
    } else if (startSec > 0 && count >= 16) {
      this.emmcPrefetchedEnd = startSec + count;
    }
    this.emmcInFlight = false;
  }

  requestEmmc(sec, count) {
    if (!this.emmcMounted || !this.emmcPort) return;
    this.emmcInFlight = true;
    this.emmcPort.postMessage({ type: 'need', sector: sec >>> 0, prefetch: count });
  }

  async handleControlMessage(m) {
    try {
      if (m.type === 'emmc_port' && m.port) {
        this.emmcPort = m.port;
        this.emmcPort.onmessage = (ev) => {
          const d = ev.data || {};
          if (d.type === 'emmc_init' && this.emu) {
            this.initEmmc(d.totalBlocks512 >>> 0);
          } else if (d.type === 'emmc_batch' && d.data) {
            this.commitBatch(d.startSec >>> 0, d.count >>> 0, d.data);
          } else if (d.type === 'sector' && d.data) {
            this.commitBatch(d.sector >>> 0, 1, d.data);
          }
        };
      } else if (m.type === 'init' && m.wasmBytes) {
        const { instance } = await WebAssembly.instantiate(m.wasmBytes, {});
        this.emu = instance.exports;
        this.mem = this.emu.memory;
        this.emu.emu_init();
        this.lastHidCount = 0;
        this.lastMissCount = 0;
        this.lastUsbd = -1;
        this.lastUacInfo = -1;
        this.emmcPrefetchedEnd = 0;
        this.emmcInFlight = false;
        this.emmcServed = 0;
        this.poweredOff = false;
        this.resetResampler();
        if (m.firmwareBytes && m.firmwareBytes.length > 0) {
          const dst = new Uint8Array(this.mem.buffer, this.emu.emu_get_flash_ptr(), 1024 * 1024);
          dst.fill(0xFF);
          const off = m.vtor !== undefined ? m.vtor : 0x20000;
          if (off + m.firmwareBytes.length <= dst.length) {
            dst.set(m.firmwareBytes, off);
            if (m.bootButtons !== undefined) this.emu.emu_set_buttons(m.bootButtons >>> 0);
            this.emu.emu_boot_app(off, m.firmwareBytes.length, m.vbus ? 1 : 0);
          } else {
            this.port.postMessage({ type: 'error', message: 'Firmware exceeds 1 MB nRF52840 Flash.' });
            return;
          }
        }
        this.port.postMessage({ type: 'ready' });
      } else if (m.type === 'boot' && this.emu) {
        this.lastHidCount = 0;
        this.lastMissCount = 0;
        this.lastUsbd = -1;
        this.lastUacInfo = -1;
        this.emmcPrefetchedEnd = 0;
        this.emmcInFlight = false;
        this.poweredOff = false;
        this.resetResampler();
        if (m.firmwareBytes && m.firmwareBytes.length > 0) {
          const dst = new Uint8Array(this.mem.buffer, this.emu.emu_get_flash_ptr(), 1024 * 1024);
          dst.fill(0xFF);
          const off = m.vtor !== undefined ? m.vtor : 0x20000;
          if (off + m.firmwareBytes.length <= dst.length) {
            dst.set(m.firmwareBytes, off);
          }
        }
        if (m.bootButtons !== undefined) this.emu.emu_set_buttons(m.bootButtons >>> 0);
        this.emu.emu_boot_app(m.vtor !== undefined ? m.vtor : 0x20000, m.fwLen || 0, m.vbus ? 1 : 0);
        this.port.postMessage({ type: 'booted', vtor: m.vtor !== undefined ? m.vtor : 0x20000 });
      } else if (m.type === 'fader' && this.emu) {
        this.emu.emu_set_fader(m.idx | 0, +m.val);
      } else if (m.type === 'buttons' && this.emu) {
        this.emu.emu_set_buttons(m.mask >>> 0);
      } else if (m.type === 'hp' && this.emu) {
        this.emu.emu_set_hp_plugged(m.plugged ? 1 : 0);
      } else if (m.type === 'vbus' && this.emu && this.emu.emu_set_vbus) {
        this.emu.emu_set_vbus(m.plugged ? 1 : 0);
      } else if (m.type === 'power_off') {
        this.poweredOff = true;
        this.usbStreaming = false;
        this.hostCpuPct = 0;
        this.stepMs = 0;
        this.inPeakHold = 0;
        this.outPeakHold = 0;
        this.resetResampler();
        this.port.postMessage({ type: 'powered_off' });
      } else if (m.type === 'usb_stream' && this.emu) {
        this.usbStreaming = Boolean(m.active);
      } else if (m.type === 'usb_pcm_i16' && this.emu && m.pcm) {
        const src = m.pcm;
        const frames = Math.min(512, (src.length / 2) | 0);
        if (frames > 0) {
          const dst = new Int16Array(this.mem.buffer, this.emu.emu_get_usb_in_ptr(), frames * 2);
          dst.set(src.subarray(0, frames * 2));
          this.emu.emu_push_usb_audio_i16(frames);
        }
      } else if (m.type === 'cdc_rx' && this.emu && this.emu.emu_get_cdc_rx_ptr && m.data) {
        const bytes = m.data instanceof Uint8Array ? m.data : new Uint8Array(m.data);
        const n = Math.min(512, bytes.length);
        if (n > 0) {
          const dst = new Uint8Array(this.mem.buffer, this.emu.emu_get_cdc_rx_ptr(), n);
          dst.set(bytes.subarray(0, n));
          this.emu.emu_push_cdc_rx(n);
        }
      } else if (m.type === 'emmc_init' && this.emu) {
        this.initEmmc(m.totalBlocks512 >>> 0);
      } else if (m.type === 'emmc_batch' && m.data) {
        this.commitBatch(m.startSec >>> 0, m.count >>> 0, m.data);
      } else if (m.type === 'emmc_sector' && m.data) {
        this.commitBatch(m.sector >>> 0, 1, m.data);
      }
    } catch (err) {
      this.port.postMessage({ type: 'error', message: String(err && err.message ? err.message : err) });
    }
  }

  pollEmmcPrefetch() {
    if (!this.emmcMounted) return;
    const missCount = this.emu.emu_emmc_get_miss_count();
    const head = this.emu.emu_emmc_get_read_head ? this.emu.emu_emmc_get_read_head() : 0;
    if (missCount !== this.lastMissCount) {
      this.lastMissCount = missCount;
      const missSec = this.emu.emu_emmc_get_last_miss_sector();
      this.emmcPrefetchedEnd = missSec;
      if (this.emmcPort) {
        this.requestEmmc(missSec, 32);
      } else {
        this.port.postMessage({ type: 'emmc_need', sector: missSec, missCount });
      }
    } else if (!this.emmcInFlight && head > 0 && head < this.emmcTotalSectors - 2 && this.emmcPort) {
      if (head + 40 >= this.emmcPrefetchedEnd || head + 96 < this.emmcPrefetchedEnd) {
        const start = (head + 40 >= this.emmcPrefetchedEnd && head <= this.emmcPrefetchedEnd)
          ? this.emmcPrefetchedEnd
          : head;
        if (start < this.emmcTotalSectors - 1) {
          this.requestEmmc(start, 32);
        }
      }
    }
  }

  pushUsbFramesFrom48Ring() {
    if (this.in48Count < 128) return;
    const dst = new Int16Array(this.mem.buffer, this.emu.emu_get_usb_in_ptr(), 256);
    for (let i = 0; i < 128; i++) {
      const idx = (this.in48Rd + i) & 2047;
      dst[i * 2] = this.in48L[idx];
      dst[i * 2 + 1] = this.in48R[idx];
    }
    this.in48Rd = (this.in48Rd + 128) & 2047;
    this.in48Count -= 128;
    this.emu.emu_push_usb_audio_i16(128);
  }

  process(inputs, outputs) {
    const out = outputs[0];
    if (!this.emu || !out || out.length < 2) return true;
    if (this.poweredOff) {
      out[0].fill(0);
      out[1].fill(0);
      return true;
    }

    const outLen = out[0].length;
    const usbOutActive = this.usbStreaming && (this.emu.emu_get_usbd_status() & 2) !== 0;
    const trsMidi = [];
    const usbMidi = [];
    let halt = 0;
    let hidDirty = false;
    let hidCount = this.emu.emu_get_hid_live_count();

    if (HOST_SAMPLE_RATE === 48000 && outLen === 128) {
      // Fast 1:1 48 kHz lockstep path (zero resampling overhead)
      if (usbOutActive) {
        const hasAudio = inputs && inputs[0] && inputs[0].length > 0 && inputs[0][0] && inputs[0][0].length > 0;
        if (hasAudio) {
          const inL = inputs[0][0];
          const inR = inputs[0].length > 1 ? inputs[0][1] : inL;
          const frames = Math.min(512, inL.length);
          const dst = new Int16Array(this.mem.buffer, this.emu.emu_get_usb_in_ptr(), frames * 2);
          let inPk = 0;
          for (let i = 0; i < frames; i++) {
            let l = inL[i];
            let r = inR[i];
            const al = l < 0 ? -l : l;
            const ar = r < 0 ? -r : r;
            if (al > inPk) inPk = al;
            if (ar > inPk) inPk = ar;
            if (l > 1) l = 1; else if (l < -1) l = -1;
            if (r > 1) r = 1; else if (r < -1) r = -1;
            dst[i * 2] = (l * 32767) | 0;
            dst[i * 2 + 1] = (r * 32767) | 0;
          }
          if (inPk > this.inPeakHold) this.inPeakHold = inPk;
          this.emu.emu_push_usb_audio_i16(frames);
        } else {
          const dst = new Int16Array(this.mem.buffer, this.emu.emu_get_usb_in_ptr(), 256);
          dst.fill(0);
          this.emu.emu_push_usb_audio_i16(128);
        }
      }

      const t0 = Date.now();
      halt = this.emu.emu_step_audio_128();
      const dtMs = Date.now() - t0;
      this.winMs += dtMs;
      this.winTicks++;
      if (this.winTicks >= 32) {
        this.stepMs = this.winMs / 32;
        this.hostCpuPct = Math.round((this.winMs / 85.333) * 100);
        this.winMs = 0;
        this.winTicks = 0;
      }

      const lPtr = this.emu.emu_get_pcm_l_ptr();
      const rPtr = this.emu.emu_get_pcm_r_ptr();
      const L = new Float32Array(this.mem.buffer, lPtr, 128);
      const R = new Float32Array(this.mem.buffer, rPtr, 128);
      out[0].set(L);
      out[1].set(R);
      let outPk = 0;
      for (let i = 0; i < 128; i++) {
        const al = L[i] < 0 ? -L[i] : L[i];
        const ar = R[i] < 0 ? -R[i] : R[i];
        if (al > outPk) outPk = al;
        if (ar > outPk) outPk = ar;
      }
      if (outPk > this.outPeakHold) this.outPeakHold = outPk;

      this.pollEmmcPrefetch();

      let b;
      while ((b = this.emu.emu_pop_midi()) >= 0) trsMidi.push(b);
      while ((b = this.emu.emu_pop_usbd_midi()) >= 0) usbMidi.push(b);

      hidCount = this.emu.emu_get_hid_live_count();
      const hidDelta = hidCount - this.lastHidCount;
      hidDirty = hidDelta !== 0;
      this.hidWinTicks++;
      if (hidDelta > 0) this.hidWinCount += hidDelta;
      if (this.hidWinTicks >= 188) {
        this.hidHz = Math.round(this.hidWinCount / ((this.hidWinTicks * 128) / 48000));
        this.hidWinTicks = 0;
        this.hidWinCount = 0;
      }
    } else {
      // Rate-locked bidirectional linear resampler when host AudioContext != 48000 Hz
      if (usbOutActive) {
        if (!this.prevUsbOutActive) {
          this.in48Rd = 0;
          this.in48Wr = 128;
          this.in48Count = 128;
          this.in48L.fill(0, 0, 128);
          this.in48R.fill(0, 0, 128);
          this.inPos = 0;
          this.prevInL = 0;
          this.prevInR = 0;
        }
        const hasAudio = inputs && inputs[0] && inputs[0].length > 0 && inputs[0][0] && inputs[0][0].length > 0;
        const inL = hasAudio ? inputs[0][0] : null;
        const inR = hasAudio ? (inputs[0].length > 1 ? inputs[0][1] : inL) : null;
        const inLen = hasAudio ? inL.length : outLen;
        const inStep = HOST_SAMPLE_RATE / 48000;
        let pos = this.inPos;
        let inPk = 0;
        while (pos < inLen) {
          const idx = pos | 0;
          const frac = pos - idx;
          let l = 0;
          let r = 0;
          if (hasAudio) {
            const l0 = idx === 0 ? this.prevInL : inL[idx - 1];
            const l1 = inL[idx];
            const r0 = idx === 0 ? this.prevInR : inR[idx - 1];
            const r1 = inR[idx];
            l = l0 + (l1 - l0) * frac;
            r = r0 + (r1 - r0) * frac;
            const al = l < 0 ? -l : l;
            const ar = r < 0 ? -r : r;
            if (al > inPk) inPk = al;
            if (ar > inPk) inPk = ar;
            if (l > 1) l = 1; else if (l < -1) l = -1;
            if (r > 1) r = 1; else if (r < -1) r = -1;
          }
          if (this.in48Count < 2048) {
            this.in48L[this.in48Wr] = (l * 32767) | 0;
            this.in48R[this.in48Wr] = (r * 32767) | 0;
            this.in48Wr = (this.in48Wr + 1) & 2047;
            this.in48Count++;
          }
          pos += inStep;
        }
        this.inPos = pos - inLen;
        if (hasAudio) {
          this.prevInL = inL[inLen - 1];
          this.prevInR = inR[inLen - 1];
        } else {
          this.prevInL = 0;
          this.prevInR = 0;
        }
        if (inPk > this.inPeakHold) this.inPeakHold = inPk;
      } else {
        this.in48Rd = 0;
        this.in48Wr = 0;
        this.in48Count = 0;
        this.inPos = 0;
        this.prevInL = 0;
        this.prevInR = 0;
      }
      this.prevUsbOutActive = usbOutActive;

      const outStep = 48000 / HOST_SAMPLE_RATE;
      const maxIdx = Math.floor(this.outPos + Math.max(0, outLen - 1) * outStep);
      const totalAdvance = Math.floor(this.outPos + outLen * outStep);
      const needed48 = Math.max(maxIdx + 1, totalAdvance);

      while (this.out48Count < needed48) {
        if (usbOutActive) this.pushUsbFramesFrom48Ring();
        const t0 = Date.now();
        const h = this.emu.emu_step_audio_128();
        const dtMs = Date.now() - t0;
        if (h) halt = h;
        this.winMs += dtMs;
        this.winTicks++;
        if (this.winTicks >= 32) {
          this.stepMs = this.winMs / 32;
          this.hostCpuPct = Math.round((this.winMs / 85.333) * 100);
          this.winMs = 0;
          this.winTicks = 0;
        }

        const lPtr = this.emu.emu_get_pcm_l_ptr();
        const rPtr = this.emu.emu_get_pcm_r_ptr();
        const L = new Float32Array(this.mem.buffer, lPtr, 128);
        const R = new Float32Array(this.mem.buffer, rPtr, 128);
        let outPk = 0;
        for (let i = 0; i < 128; i++) {
          const lv = L[i];
          const rv = R[i];
          const al = lv < 0 ? -lv : lv;
          const ar = rv < 0 ? -rv : rv;
          if (al > outPk) outPk = al;
          if (ar > outPk) outPk = ar;
          if (this.out48Count < 2048) {
            this.out48L[this.out48Wr] = lv;
            this.out48R[this.out48Wr] = rv;
            this.out48Wr = (this.out48Wr + 1) & 2047;
            this.out48Count++;
          }
        }
        if (outPk > this.outPeakHold) this.outPeakHold = outPk;

        this.pollEmmcPrefetch();

        let b;
        while ((b = this.emu.emu_pop_midi()) >= 0) trsMidi.push(b);
        while ((b = this.emu.emu_pop_usbd_midi()) >= 0) usbMidi.push(b);

        const hc = this.emu.emu_get_hid_live_count();
        const hd = hc - hidCount;
        if (hd !== 0) hidDirty = true;
        this.hidWinTicks++;
        if (hd > 0) this.hidWinCount += hd;
        if (this.hidWinTicks >= 188) {
          this.hidHz = Math.round(this.hidWinCount / ((this.hidWinTicks * 128) / 48000));
          this.hidWinTicks = 0;
          this.hidWinCount = 0;
        }
        hidCount = hc;
      }

      const outL = out[0];
      const outR = out[1];
      let pos = this.outPos;
      for (let i = 0; i < outLen; i++) {
        const idx = pos | 0;
        const frac = pos - idx;
        const l0 = idx === 0 ? this.prevOutL : this.out48L[(this.out48Rd + idx - 1) & 2047];
        const l1 = this.out48L[(this.out48Rd + idx) & 2047];
        const r0 = idx === 0 ? this.prevOutR : this.out48R[(this.out48Rd + idx - 1) & 2047];
        const r1 = this.out48R[(this.out48Rd + idx) & 2047];
        outL[i] = l0 + (l1 - l0) * frac;
        outR[i] = r0 + (r1 - r0) * frac;
        pos += outStep;
      }
      if (totalAdvance > 0) {
        this.prevOutL = this.out48L[(this.out48Rd + totalAdvance - 1) & 2047];
        this.prevOutR = this.out48R[(this.out48Rd + totalAdvance - 1) & 2047];
        this.out48Rd = (this.out48Rd + totalAdvance) & 2047;
        this.out48Count -= totalAdvance;
      }
      this.outPos = pos - totalAdvance;
      if (hidCount !== this.lastHidCount) hidDirty = true;
    }

    const usbd = this.emu.emu_get_usbd_status();
    const uacInfo = this.emu.emu_get_uac_info ? this.emu.emu_get_uac_info() : 0;
    const usbChanged = usbd !== this.lastUsbd || uacInfo !== this.lastUacInfo;
    let cdcTx = null;
    if (this.emu.emu_read_cdc_tx && (usbd & 32)) {
      const cn = this.emu.emu_read_cdc_tx(512);
      if (cn > 0) {
        cdcTx = Array.from(new Uint8Array(this.mem.buffer, this.emu.emu_get_cdc_tx_ptr(), cn));
      }
    }
    if ((this.tick++ & 7) === 0 || trsMidi.length || usbMidi.length || cdcTx || hidDirty || halt || usbChanged) {
      this.lastUsbd = usbd;
      this.lastUacInfo = uacInfo;
      const leds = Array.from(new Uint8Array(this.mem.buffer, this.emu.emu_get_leds_ptr(), 8));
      const stats = this.emu.emu_get_stats_ptr
        ? Array.from(new Uint32Array(this.mem.buffer, this.emu.emu_get_stats_ptr(), 16))
        : null;
      let hid = null;
      if (hidDirty) {
        this.lastHidCount = hidCount;
        hid = Array.from(new Uint8Array(this.mem.buffer, this.emu.emu_get_hid_live_ptr(), 32));
      }
      const poweredOff = this.emu.emu_is_powered_off ? this.emu.emu_is_powered_off() : 0;
      this.port.postMessage({
        type: 'state',
        leds,
        trsMidi,
        usbMidi,
        cdcTx,
        usbd,
        uacInfo,
        hid,
        hidCount,
        hidHz: this.hidHz,
        halt,
        poweredOff,
        stepMs: this.stepMs,
        hostCpuPct: this.hostCpuPct,
        wasmMemBytes: this.mem.buffer.byteLength,
        emmcMisses: this.lastMissCount,
        emmcServed: this.emmcServed,
        inPeak: this.inPeakHold,
        outPeak: this.outPeakHold,
        stats
      });
      this.inPeakHold = 0;
      this.outPeakHold = 0;
    }
    return true;
  }
}

registerProcessor('sp1-emu-processor', SP1EmuProcessor);
