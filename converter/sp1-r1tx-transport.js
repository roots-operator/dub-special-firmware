/*
 * (   (  ( dub+special )  )   ) — R1TX High-Speed eMMC Transfer Transport
 *
 * Supports:
 *   - WebUSB (VID 0x1209, PID 0x5352, bcdDevice 0x0102, IF0, Bulk OUT 0x03 / IN 0x83)
 *   - Local WS Bridge (ws://127.0.0.1:8768)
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
  const R1TX_FLAG_PRESERVE_STOCK = 0x01;
  const DEFAULT_TIMEOUT_MS = 10000;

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
      throw new Error('WebHID unavailable — boot SP-1 directly into Transfer Mode (hold •• + Vol-).');
    }
    const t = new window.SP1Transport.WebHidTransport();
    await t.connect();
    try {
      await t.enterTransferMode();
    } finally {
      await t.disconnect();
    }
  }

  class WebUsbR1txTransport {
    constructor() {
      this.name = 'WebUSB R1TX';
      this.device = null;
    }
    static isSupported() { return typeof navigator !== 'undefined' && !!navigator.usb; }
    async connect() {
      if (!WebUsbR1txTransport.isSupported()) throw new Error('WebUSB is unavailable in this browser. Use Local Bridge (:8768).');
      const dev = await navigator.usb.requestDevice({ filters: [{ vendorId: VID, productId: PID }] });
      if (dev.deviceVersionMajor !== 1 || dev.deviceVersionMinor !== 0 || dev.deviceVersionSubminor !== 2) {
        throw new Error('SP-1 is not in Transfer Mode (bcdDevice 0x0102). Hold •• + Vol- while powering on.');
      }
      await dev.open();
      if (!dev.configuration) await dev.selectConfiguration(1);
      await dev.claimInterface(0);
      this.device = dev;
      return dev;
    }
    async transact(cmd, payload = new Uint8Array(0), flags = 0) {
      if (!this.device) throw new Error('Not connected');
      const frame = packFrame(cmd, payload, flags);
      await this.device.transferOut(3, frame);
      if (frame.length % 64 === 0) await this.device.transferOut(3, new Uint8Array(0));
      /* Always request multiples of EP3 wMaxPacketSize (64 B) to avoid USB Babble errors */
      const firstRes = await this.device.transferIn(3, 64);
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
        const res = await this.device.transferIn(3, reqLen);
        if (res.status !== 'ok') throw new Error(`USB IN error: ${res.status}`);
        const chunk = new Uint8Array(res.data.buffer, res.data.byteOffset, res.data.byteLength);
        if (chunk.length === 0) throw new Error('Unexpected empty USB IN packet');
        const take = Math.min(chunk.length, rem);
        body.set(chunk.subarray(0, take), got);
        got += take;
      }
      return { status: hdr.status, payload: body };
    }
    async close() {
      if (this.device) {
        try { await this.device.close(); } catch (_e) {}
        this.device = null;
      }
    }
  }

  class WsR1txTransport {
    constructor(url = 'ws://127.0.0.1:8768') {
      this.name = 'Local Bridge (:8768)';
      this.url = url;
      this.ws = null;
    }
    async connect() {
      await new Promise((resolve, reject) => {
        const ws = new WebSocket(this.url);
        ws.binaryType = 'arraybuffer';
        const timer = setTimeout(() => { try { ws.close(); } catch (_e) {} reject(new Error(`Cannot reach ${this.url}. Start the local R1TX WebSocket bridge on port 8768.`)); }, 2500);
        ws.onopen = () => { clearTimeout(timer); this.ws = ws; resolve(); };
        ws.onerror = () => { clearTimeout(timer); reject(new Error(`Failed connecting to ${this.url}.`)); };
      });
    }
    async transact(cmd, payload = new Uint8Array(0), flags = 0) {
      if (!this.ws || this.ws.readyState !== WebSocket.OPEN) throw new Error('Bridge disconnected');
      const frame = packFrame(cmd, payload, flags);
      const rspBuf = await new Promise((resolve, reject) => {
        const timer = setTimeout(() => reject(new Error('R1TX transfer timeout (10 s)')), DEFAULT_TIMEOUT_MS);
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
      return { status: hdr.status, payload: u8.subarray(R1TX_HDR_BYTES, R1TX_HDR_BYTES + hdr.len) };
    }
    async close() {
      if (this.ws) { try { this.ws.close(); } catch (_e) {} this.ws = null; }
    }
  }

  async function writeBlobChunked(transport, startLba512, blob, onProgress) {
    const chunkMax = 16384;
    let off = 0;
    let curLba = startLba512;
    while (off < blob.length) {
      const part = blob.subarray(off, Math.min(blob.length, off + chunkMax));
      const begin = new Uint8Array(12);
      const bdv = new DataView(begin.buffer);
      bdv.setUint32(0, curLba, true);
      bdv.setUint32(4, part.length, true);
      bdv.setUint32(8, window.SP1Codecs.crc32Ieee(part), true);
      let r = await transport.transact(R1TX_CMD.WRITE_BEGIN, begin);
      if (r.status !== 0) throw new Error(`WRITE_BEGIN failed (${r.status})`);
      for (let p = 0; p < part.length; p += 4096) {
        r = await transport.transact(R1TX_CMD.WRITE_DATA, part.subarray(p, Math.min(part.length, p + 4096)));
        if (r.status !== 0) throw new Error(`WRITE_DATA failed (${r.status})`);
      }
      r = await transport.transact(R1TX_CMD.WRITE_COMMIT);
      if (r.status !== 0) throw new Error(`WRITE_COMMIT failed (${r.status})`);
      off += part.length;
      curLba += Math.ceil(part.length / 512);
      if (onProgress) onProgress(off, blob.length);
    }
    return curLba;
  }

  async function readCap(transport) {
    const r = await transport.transact(R1TX_CMD.GET_CAP);
    if (r.status !== 0 || r.payload.length < 24) {
      throw new Error(`GET_CAP failed (${r.status})`);
    }
    const dv = new DataView(r.payload.buffer, r.payload.byteOffset, r.payload.byteLength);
    return {
      totalBlocks512: dv.getUint32(0, true),
      primaryLba: dv.getUint32(4, true),
      backupLba: dv.getUint32(8, true),
      sbBytes: dv.getUint32(12, true),
      bcdDevice: dv.getUint32(16, true),
      emmcReady: r.payload[20] !== 0,
      maxSongs: r.payload[21] || 128,
      sbVersion: r.payload[22] || 2
    };
  }

  async function readSector8k(transport, sec8k) {
    const arg = new Uint8Array(4);
    new DataView(arg.buffer).setUint32(0, sec8k >>> 0, true);
    const r = await transport.transact(R1TX_CMD.READ_SECTOR8K, arg);
    if (r.status !== 0 || r.payload.length !== 8192) {
      throw new Error(`READ_SECTOR8K(0x${(sec8k >>> 0).toString(16)}) failed (${r.status})`);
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
    } catch (_e1) {
      try {
        const s0 = await readSector8k(transport, b8k);
        const s1 = await readSector8k(transport, b8k + 1);
        const sb = new Uint8Array(16384);
        sb.set(s0, 0); sb.set(s1, 8192);
        r1 = C.parseR1Superblock(sb);
      } catch (_e2) {
        r1 = null;
      }
    }
    let stock = null;
    let sp1f = null;
    try {
      const sec0 = await readSector8k(transport, 0);
      stock = C.parseStockAlbumSector0(sec0);
      if (!stock) sp1f = C.parseSp1fCatalog(sec0);
    } catch (_e3) {}
    return { cap, r1, stock, sp1f };
  }

  async function exitTransferMode(transport) {
    if (!transport) return;
    try {
      const r = await transport.transact(R1TX_CMD.EXIT_TRANSFER);
      if (r.status !== 0) throw new Error(`EXIT_TRANSFER failed (${r.status})`);
    } finally {
      await transport.close();
    }
  }

  window.SP1R1tx = {
    VID, PID, BCD_TRANSFER, R1TX_MAGIC, R1TX_CMD, R1TX_FLAG_PRESERVE_STOCK,
    packFrame, unpackHeader,
    requestEnterTransferViaWebHid,
    WebUsbR1txTransport,
    WsR1txTransport,
    readCap,
    readSector8k,
    readDeviceInventory,
    exitTransferMode,
    writeBlobChunked
  };
})();
