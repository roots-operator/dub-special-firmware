/*
 * (   (  ( dub+special )  )   ) — R1TX High-Speed eMMC Transfer Transport
 *
 * Supports:
 *   - WebUSB (VID 0x1209, PID 0x5352, bcdDevice 0x0102, IF0, Bulk OUT 0x03 / IN 0x83)
 *   - Local WS Bridge (ws://127.0.0.1:8768)
 *
 * Includes paired-device auto-probe, connect/disconnect listeners, command timeouts,
 * chunk retries, abort signal support, throughput telemetry, and debug log sink.
 *
 * SPDX-License-Identifier: MIT
 */
(function () {
  'use strict';

  const VID = 0x1209;
  const PID = 0x5352;
  const BCD_TRANSFER = 0x0102;
  const R1TX_MAGIC = 0x5231;
  const R1TX_HDR_BYTES = 12;
  const R1TX_CMD = {
    GET_CAP: 0x01,
    READ_SECTOR8K: 0x02,
    WRITE_BEGIN: 0x03,
    WRITE_DATA: 0x04,
    WRITE_COMMIT: 0x05,
    WRITE_SUPERBLOCK: 0x06,
    EXIT_TRANSFER: 0x07
  };
  const R1TX_STATUS_NAMES = {
    0: 'OK',
    1: 'BAD_MAGIC',
    2: 'BAD_CMD',
    3: 'BAD_LEN',
    4: 'BAD_RANGE',
    5: 'BAD_CRC',
    6: 'IO_ERR',
    7: 'COLLISION'
  };
  const R1TX_FLAG_PRESERVE_STOCK = 0x01;
  const DEFAULT_TIMEOUT_MS = 10000;

  let logSink = null;
  function setLogSink(fn) { logSink = typeof fn === 'function' ? fn : null; }
  function emitLog(level, cat, msg) {
    if (logSink) {
      try { logSink({ level, cat, msg }); } catch (_e) {}
    }
  }
  function statusName(code) {
    return R1TX_STATUS_NAMES[code] || `ERR_${code}`;
  }
  function isTransferModeDevice(dev) {
    return Boolean(
      dev && dev.vendorId === VID && dev.productId === PID &&
      dev.deviceVersionMajor === 1 && dev.deviceVersionMinor === 0 && dev.deviceVersionSubminor === 2
    );
  }
  function withTimeout(promise, ms, label) {
    let timer = null;
    const timeoutP = new Promise((_resolve, reject) => {
      timer = setTimeout(() => reject(new Error(`${label} timed out after ${Math.round(ms / 1000)} s`)), ms);
    });
    return Promise.race([promise, timeoutP]).finally(() => {
      if (timer) clearTimeout(timer);
    });
  }

  function packFrame(cmd, payload = new Uint8Array(0), flags = 0) {
    const crc = payload.length > 0 && window.SP1Codecs ? window.SP1Codecs.crc32Ieee(payload) : 0;
    const out = new Uint8Array(R1TX_HDR_BYTES + payload.length);
    const dv = new DataView(out.buffer);
    dv.setUint16(0, R1TX_MAGIC, true);
    out[2] = cmd & 0xFF;
    out[3] = flags & 0xFF;
    dv.setUint32(4, payload.length, true);
    dv.setUint32(8, crc >>> 0, true);
    if (payload.length > 0) out.set(payload, R1TX_HDR_BYTES);
    return out;
  }

  function unpackHeader(u8) {
    if (u8.length < R1TX_HDR_BYTES) throw new Error('Short R1TX header');
    const dv = new DataView(u8.buffer, u8.byteOffset, R1TX_HDR_BYTES);
    const magic = dv.getUint16(0, true);
    if (magic !== R1TX_MAGIC) throw new Error(`Bad R1TX magic 0x${magic.toString(16)}`);
    return { status: u8[2], flags: u8[3], len: dv.getUint32(4, true), crc: dv.getUint32(8, true) };
  }

  async function requestEnterTransferViaWebHid() {
    if (!navigator.hid || !window.SP1Transport) {
      throw new Error('WebHID unavailable — hold •• + Vol− while powering on to enter Transfer Mode.');
    }
    emitLog('info', 'HID', 'Opening WebHID picker to switch SP-1 into Transfer Mode...');
    const t = new window.SP1Transport.WebHidTransport();
    await t.connect();
    try {
      await t.enterTransferMode();
      emitLog('ok', 'HID', 'Sent ENTER_TRANSFER command — waiting for SP-1 to re-enumerate as 0x0102');
    } finally {
      await t.disconnect();
    }
  }

  async function findPairedTransferDevice() {
    if (typeof navigator === 'undefined' || !navigator.usb || !navigator.usb.getDevices) return null;
    try {
      const list = await navigator.usb.getDevices();
      return list.find(isTransferModeDevice) || null;
    } catch (_e) {
      return null;
    }
  }

  function waitForTransferDevice(timeoutMs = 8000) {
    return new Promise((resolve) => {
      if (typeof navigator === 'undefined' || !navigator.usb) { resolve(null); return; }
      let done = false;
      let timer = null;
      const onConn = (ev) => {
        if (done) return;
        if (isTransferModeDevice(ev.device)) {
          done = true;
          clearTimeout(timer);
          navigator.usb.removeEventListener('connect', onConn);
          resolve(ev.device);
        }
      };
      navigator.usb.addEventListener('connect', onConn);
      timer = setTimeout(() => {
        if (done) return;
        done = true;
        navigator.usb.removeEventListener('connect', onConn);
        resolve(null);
      }, timeoutMs);
    });
  }

  class WebUsbR1txTransport {
    constructor(opts = {}) {
      this.name = 'USB Direct';
      this.device = null;
      this.onDisconnect = typeof opts.onDisconnect === 'function' ? opts.onDisconnect : null;
      this._boundDisc = (ev) => {
        if (this.device && ev.device === this.device) {
          emitLog('warn', 'USB', 'SP-1 was unplugged (USB disconnect event)');
          this.device = null;
          if (this.onDisconnect) this.onDisconnect();
        }
      };
    }
    static isSupported() { return typeof navigator !== 'undefined' && !!navigator.usb; }
    async openDevice(dev) {
      if (!isTransferModeDevice(dev)) {
        throw new Error('SP-1 is not in Transfer Mode (bcdDevice 0x0102). Switch it into Transfer Mode first.');
      }
      await dev.open();
      if (!dev.configuration) await dev.selectConfiguration(1);
      await dev.claimInterface(0);
      this.device = dev;
      navigator.usb.addEventListener('disconnect', this._boundDisc);
      emitLog('ok', 'USB', `Opened WebUSB R1TX (${VID.toString(16)}:${PID.toString(16)} bcdDevice=0x0102)`);
      return dev;
    }
    async connect(existingDev = null) {
      if (!WebUsbR1txTransport.isSupported()) {
        throw new Error('Direct USB requires Chrome or Edge. Use Local Bridge on Safari/Firefox.');
      }
      const dev = existingDev || await navigator.usb.requestDevice({ filters: [{ vendorId: VID, productId: PID }] });
      return this.openDevice(dev);
    }
    async transact(cmd, payload = new Uint8Array(0), flags = 0, timeoutMs = DEFAULT_TIMEOUT_MS) {
      if (!this.device) throw new Error('Not connected');
      const frame = packFrame(cmd, payload, flags);
      const t0 = performance.now();
      await withTimeout(this.device.transferOut(3, frame), timeoutMs, `USB OUT (cmd 0x${cmd.toString(16)})`);
      if (frame.length % 64 === 0) {
        await withTimeout(this.device.transferOut(3, new Uint8Array(0)), timeoutMs, 'USB ZLP');
      }
      /* Always request multiples of EP3 wMaxPacketSize (64 B) to avoid USB Babble errors */
      const firstRes = await withTimeout(this.device.transferIn(3, 64), timeoutMs, `USB IN (cmd 0x${cmd.toString(16)})`);
      if (firstRes.status !== 'ok') throw new Error(`USB IN error: ${firstRes.status}`);
      const firstChunk = new Uint8Array(firstRes.data.buffer, firstRes.data.byteOffset, firstRes.data.byteLength);
      if (firstChunk.length < R1TX_HDR_BYTES) {
        throw new Error(`Short R1TX header (${firstChunk.length} B)`);
      }
      const hdr = unpackHeader(firstChunk.subarray(0, R1TX_HDR_BYTES));
      const body = new Uint8Array(hdr.len);
      let got = 0;
      if (firstChunk.length > R1TX_HDR_BYTES && hdr.len > 0) {
        const take = Math.min(firstChunk.length - R1TX_HDR_BYTES, hdr.len);
        body.set(firstChunk.subarray(R1TX_HDR_BYTES, R1TX_HDR_BYTES + take), 0);
        got += take;
      }
      while (got < hdr.len) {
        const rem = hdr.len - got;
        const reqLen = Math.min(4096, Math.ceil(rem / 64) * 64);
        const res = await withTimeout(this.device.transferIn(3, reqLen), timeoutMs, 'USB IN body');
        if (res.status !== 'ok') throw new Error(`USB IN error: ${res.status}`);
        const chunk = new Uint8Array(res.data.buffer, res.data.byteOffset, res.data.byteLength);
        if (chunk.length === 0) throw new Error('Unexpected empty USB IN packet');
        const take = Math.min(chunk.length, rem);
        body.set(chunk.subarray(0, take), got);
        got += take;
      }
      const dt = (performance.now() - t0).toFixed(1);
      if (cmd !== R1TX_CMD.WRITE_DATA) {
        emitLog(hdr.status === 0 ? 'info' : 'error', 'R1TX', `cmd=0x0${cmd.toString(16)} flags=0x${flags.toString(16)} -> ${statusName(hdr.status)} (${hdr.len} B, ${dt} ms)`);
      }
      return { status: hdr.status, payload: body };
    }
    async close() {
      try {
        if (typeof navigator !== 'undefined' && navigator.usb) {
          navigator.usb.removeEventListener('disconnect', this._boundDisc);
        }
      } catch (_e) {}
      if (this.device) {
        try { await this.device.close(); } catch (_e) {}
        this.device = null;
      }
    }
  }

  class WsR1txTransport {
    constructor(url = 'ws://127.0.0.1:8768', opts = {}) {
      this.name = 'Local Bridge';
      this.url = url;
      this.ws = null;
      this.onDisconnect = typeof opts.onDisconnect === 'function' ? opts.onDisconnect : null;
    }
    async connect() {
      emitLog('info', 'USB', `Connecting to Local Bridge at ${this.url}...`);
      await new Promise((resolve, reject) => {
        const ws = new WebSocket(this.url);
        ws.binaryType = 'arraybuffer';
        const timer = setTimeout(() => {
          try { ws.close(); } catch (_e) {}
          reject(new Error('Cannot reach Local Bridge (:8768). Start your local R1TX WebSocket bridge (see Local Bridge panel) or use WebUSB in Chrome/Edge.'));
        }, 2500);
        ws.onopen = () => {
          clearTimeout(timer);
          this.ws = ws;
          ws.addEventListener('close', () => {
            if (this.ws === ws) {
              this.ws = null;
              emitLog('warn', 'USB', 'Local Bridge disconnected');
              if (this.onDisconnect) this.onDisconnect();
            }
          });
          emitLog('ok', 'USB', `Connected to Local Bridge (${this.url})`);
          resolve();
        };
        ws.onerror = () => {
          clearTimeout(timer);
          reject(new Error('Cannot reach Local Bridge (:8768). Start your local R1TX WebSocket bridge (see Local Bridge panel) or use WebUSB in Chrome/Edge.'));
        };
      });
    }
    async transact(cmd, payload = new Uint8Array(0), flags = 0, timeoutMs = DEFAULT_TIMEOUT_MS) {
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN) throw new Error('Bridge disconnected');
      const frame = packFrame(cmd, payload, flags);
      const t0 = performance.now();
      const rspBuf = await new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error(`R1TX bridge timeout (${Math.round(timeoutMs / 1000)} s)`)), timeoutMs);
        const onMsg = (ev) => {
          clearTimeout(timer);
          this.ws.removeEventListener('message', onMsg);
          resolve(ev.data);
        };
        this.ws.addEventListener('message', onMsg);
        this.ws.send(frame.buffer);
      });
      const u8 = new Uint8Array(rspBuf);
      const hdr = unpackHeader(u8);
      const dt = (performance.now() - t0).toFixed(1);
      if (cmd !== R1TX_CMD.WRITE_DATA) {
        emitLog(hdr.status === 0 ? 'info' : 'error', 'R1TX', `cmd=0x0${cmd.toString(16)} -> ${statusName(hdr.status)} (${hdr.len} B, ${dt} ms)`);
      }
      return { status: hdr.status, payload: u8.subarray(R1TX_HDR_BYTES, R1TX_HDR_BYTES + hdr.len) };
    }
    async close() {
      if (this.ws) { try { this.ws.close(); } catch (_e) {} this.ws = null; }
    }
  }

  async function writeBlobChunked(transport, startLba512, blob, onProgress, opts = {}) {
    const chunkMax = 16384;
    const maxRetries = opts.maxRetries !== undefined ? opts.maxRetries : 2;
    const signal = opts.signal || null;
    const totalChunks = Math.max(1, Math.ceil(blob.length / chunkMax));
    const tStart = performance.now();
    let off = 0;
    let curLba = startLba512;
    let chunkIdx = 0;

    while (off < blob.length) {
      if (signal && signal.aborted) {
        const err = new Error('Sync cancelled');
        err.name = 'AbortError';
        throw err;
      }
      const part = blob.subarray(off, Math.min(blob.length, off + chunkMax));
      const begin = new Uint8Array(12);
      const bdv = new DataView(begin.buffer);
      bdv.setUint32(0, curLba, true);
      bdv.setUint32(4, part.length, true);
      bdv.setUint32(8, window.SP1Codecs.crc32Ieee(part), true);

      let lastErr = null;
      for (let attempt = 0; attempt <= maxRetries; attempt++) {
        try {
          let r = await transport.transact(R1TX_CMD.WRITE_BEGIN, begin);
          if (r.status !== 0) throw new Error(`WRITE_BEGIN failed (${statusName(r.status)})`);
          for (let p = 0; p < part.length; p += 4096) {
            r = await transport.transact(R1TX_CMD.WRITE_DATA, part.subarray(p, Math.min(part.length, p + 4096)));
            if (r.status !== 0) throw new Error(`WRITE_DATA failed (${statusName(r.status)})`);
          }
          r = await transport.transact(R1TX_CMD.WRITE_COMMIT);
          if (r.status !== 0) throw new Error(`WRITE_COMMIT failed (${statusName(r.status)})`);
          lastErr = null;
          break;
        } catch (err) {
          lastErr = err;
          if (signal && signal.aborted) throw err;
          if (attempt < maxRetries) {
            emitLog('warn', 'R1TX', `Chunk retry ${attempt + 1}/${maxRetries} at LBA 0x${curLba.toString(16)}: ${err.message}`);
            await new Promise((res) => setTimeout(res, 120 * (attempt + 1)));
          }
        }
      }
      if (lastErr) throw lastErr;

      off += part.length;
      curLba += Math.ceil(part.length / 512);
      chunkIdx++;
      if (onProgress) {
        const elapsedSec = Math.max(0.001, (performance.now() - tStart) / 1000);
        const speedBps = off / elapsedSec;
        const etaSec = speedBps > 0 ? Math.max(0, (blob.length - off) / speedBps) : 0;
        onProgress({ done: off, total: blob.length, speedBps, etaSec, chunkIdx, totalChunks, lba: curLba });
      }
    }
    return curLba;
  }

  async function readCap(transport) {
    const r = await transport.transact(R1TX_CMD.GET_CAP);
    if (r.status !== 0 || r.payload.length < 24) {
      throw new Error(`GET_CAP failed (${statusName(r.status)})`);
    }
    const dv = new DataView(r.payload.buffer, r.payload.byteOffset, r.payload.byteLength);
    const cap = {
      totalBlocks512: dv.getUint32(0, true),
      primaryLba: dv.getUint32(4, true),
      backupLba: dv.getUint32(8, true),
      sbBytes: dv.getUint32(12, true),
      bcdDevice: dv.getUint32(16, true),
      emmcReady: r.payload[20] !== 0,
      maxSongs: r.payload[21] || 128,
      sbVersion: r.payload[22] || 2
    };
    const usableGb = (((cap.primaryLba - 16) * 512) / (1024 * 1024 * 1024)).toFixed(2);
    emitLog('ok', 'INV', `GET_CAP: ${usableGb} GB usable, maxSongs=${cap.maxSongs}, sbVer=${cap.sbVersion}, eMMC=${cap.emmcReady ? 'ready' : 'ERR'}`);
    return cap;
  }

  async function readSector8k(transport, sec8k) {
    const arg = new Uint8Array(4);
    new DataView(arg.buffer).setUint32(0, sec8k >>> 0, true);
    const r = await transport.transact(R1TX_CMD.READ_SECTOR8K, arg);
    if (r.status !== 0 || r.payload.length !== 8192) {
      throw new Error(`READ_SECTOR8K(0x${(sec8k >>> 0).toString(16)}) failed (${statusName(r.status)})`);
    }
    return r.payload;
  }

  async function readDeviceInventory(transport) {
    const cap = await readCap(transport);
    const C = window.SP1Codecs;
    const p8k = Math.floor(cap.primaryLba / 16);
    const b8k = Math.floor(cap.backupLba / 16);
    let r1 = null;
    try {
      const s0 = await readSector8k(transport, p8k);
      const s1 = await readSector8k(transport, p8k + 1);
      const sb = new Uint8Array(16384);
      sb.set(s0, 0); sb.set(s1, 8192);
      r1 = C.parseR1Superblock(sb);
      emitLog('ok', 'INV', `SP1R1IDX Primary valid: seqGen=${r1.seqGen}, songs=${r1.numSongs}, wipeStock=${r1.wipeStock}`);
    } catch (e1) {
      try {
        const s0 = await readSector8k(transport, b8k);
        const s1 = await readSector8k(transport, b8k + 1);
        const sb = new Uint8Array(16384);
        sb.set(s0, 0); sb.set(s1, 8192);
        r1 = C.parseR1Superblock(sb);
        emitLog('warn', 'INV', `SP1R1IDX Primary invalid (${e1.message}); recovered from Backup (seqGen=${r1.seqGen})`);
      } catch (_e2) {
        emitLog('info', 'INV', 'SP1R1IDX: not initialized yet (fresh R1 index)');
        r1 = null;
      }
    }

    let stock = null;
    let sp1f = null;
    try {
      const sec0 = await readSector8k(transport, 0);
      const parsedStock = C.parseStockAlbumSector0(sec0);
      if (parsedStock) {
        let endMarkerValid = true;
        try {
          const endSec = await readSector8k(transport, parsedStock.albumLenSectors - 1);
          const endMagic = String.fromCharCode(...endSec.subarray(0, 13));
          endMarkerValid = endMagic === 'ALBUM_PRESENT';
        } catch (_em) {
          endMarkerValid = false;
        }
        parsedStock.endMarkerValid = endMarkerValid;
        if (!r1 || !r1.wipeStock) {
          stock = parsedStock;
          emitLog(
            endMarkerValid ? 'ok' : 'warn',
            'INV',
            `Sector 0: ALBUM_PRESENT (${stock.numSongs} tracks, ${(stock.albumBytes / (1024 * 1024)).toFixed(1)} MB, end-marker ${endMarkerValid ? 'OK' : 'MISSING'})`
          );
        } else {
          emitLog('warn', 'INV', 'Sector 0 had stale ALBUM_PRESENT header while R1 wipeStock=true (will clear on next sync)');
        }
      } else {
        sp1f = C.parseSp1fCatalog(sec0);
        if (sp1f) {
          emitLog('ok', 'INV', `Sector 0: Read-only SP1F v${sp1f.version} (${sp1f.songs.length} tracks)`);
        } else {
          emitLog('info', 'INV', 'Sector 0: no factory album detected');
        }
      }
    } catch (e3) {
      emitLog('warn', 'INV', `Failed reading Sector 0: ${e3.message}`);
    }
    return { cap, r1, stock, sp1f };
  }

  async function exitTransferMode(transport) {
    if (!transport) return;
    try {
      const r = await transport.transact(R1TX_CMD.EXIT_TRANSFER);
      if (r.status !== 0) throw new Error(`EXIT_TRANSFER failed (${statusName(r.status)})`);
      emitLog('ok', 'R1TX', 'Exited Transfer Mode — SP-1 rebooting cleanly');
    } finally {
      await transport.close();
    }
  }

  window.SP1R1tx = {
    VID, PID, BCD_TRANSFER, R1TX_MAGIC, R1TX_CMD, R1TX_STATUS_NAMES, R1TX_FLAG_PRESERVE_STOCK,
    setLogSink,
    statusName,
    isTransferModeDevice,
    packFrame, unpackHeader,
    requestEnterTransferViaWebHid,
    findPairedTransferDevice,
    waitForTransferDevice,
    WebUsbR1txTransport,
    WsR1txTransport,
    readCap,
    readSector8k,
    readDeviceInventory,
    exitTransferMode,
    writeBlobChunked
  };
})();
