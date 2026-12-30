/*
 * (   (  ( dub+special )  )   ) — Pure-JS Audio Codecs, R1 Index & Archive Utilities
 *
 * Zero WASM, zero eval, strict `script-src 'self'` CSP compliant.
 * Exact binary parity with firmware/modes/r1_codec_{wav,ima,qoa,flac}.c and
 * firmware/modes/emmc_r1_index.h (16,384 B "SP1R1IDX" v2 superblock).
 *
 * SPDX-License-Identifier: MIT
 */
(function (root) {
  'use strict';

  const SAMPLE_RATE_DEFAULT = 48000;
  const R1_MAX_SONGS = 128;
  const R1_SB_BYTES = 16384;
  const R1_SB_HDR_BYTES = 512;
  const R1_SB_ENTRY_BYTES = 124;
  const R1_SB_VERSION = 2;
  const R1_SB_PRIMARY_8K = 0x75F00;
  const R1_SB_PRIMARY_LBA = R1_SB_PRIMARY_8K * 16;
  const R1_SB_BACKUP_LBA = 0x75F02 * 16;
  const R1_DATA_BASE_WIPED_LBA = 0x000010;
  const R1_SB_FLAG_WIPED_STOCK = 1 << 0;
  const R1_SB_FLAG_HAS_STOCK_SECTOR0 = 1 << 1;
  const R1_CODEC_IDS = { stock: 0, wav: 1, ima: 2, qoa: 3, flac: 4, sp1f: 5 };

  const ZIP_MAX_ENTRIES = 32;
  const ZIP_MAX_ENTRY_BYTES = 64 * 1024 * 1024;
  const ZIP_MAX_TOTAL_BYTES = 128 * 1024 * 1024;

  // IEEE 802.3 CRC-32 table
  const CRC32_TAB = new Uint32Array(256);
  for (let i = 0; i < 256; i++) {
    let c = i;
    for (let k = 0; k < 8; k++) c = (c & 1) ? (0xEDB88320 ^ (c >>> 1)) : (c >>> 1);
    CRC32_TAB[i] = c >>> 0;
  }

  function crc32Ieee(u8) {
    let c = 0xFFFFFFFF;
    for (let i = 0; i < u8.length; i++) c = CRC32_TAB[(c ^ u8[i]) & 0xFF] ^ (c >>> 8);
    return (c ^ 0xFFFFFFFF) >>> 0;
  }

  // FLAC CRC-8 (poly 0x07) & CRC-16 (poly 0x8005)
  const FLAC_CRC8_TAB = new Uint8Array(256);
  const FLAC_CRC16_TAB = new Uint16Array(256);
  for (let i = 0; i < 256; i++) {
    let c8 = i;
    let c16 = i << 8;
    for (let k = 0; k < 8; k++) {
      c8 = (c8 & 0x80) ? (((c8 << 1) ^ 0x07) & 0xFF) : ((c8 << 1) & 0xFF);
      c16 = (c16 & 0x8000) ? (((c16 << 1) ^ 0x8005) & 0xFFFF) : ((c16 << 1) & 0xFFFF);
    }
    FLAC_CRC8_TAB[i] = c8;
    FLAC_CRC16_TAB[i] = c16;
  }

  function flacCrc8(u8, start, len) {
    let c = 0;
    for (let i = 0; i < len; i++) c = FLAC_CRC8_TAB[c ^ u8[start + i]];
    return c;
  }

  function flacCrc16(u8, start, len) {
    let c = 0;
    for (let i = 0; i < len; i++) c = ((c << 8) ^ FLAC_CRC16_TAB[((c >>> 8) ^ u8[start + i]) & 0xFF]) & 0xFFFF;
    return c;
  }

  function applyHeadroomDb(floatSamples, db) {
    const out = new Float32Array(floatSamples.length);
    if (!db || Math.abs(db) < 1e-6) {
      out.set(floatSamples);
      return out;
    }
    const g = Math.pow(10, db / 20);
    for (let i = 0; i < floatSamples.length; i++) out[i] = floatSamples[i] * g;
    return out;
  }

  function floatToInt16(f32) {
    const out = new Int16Array(f32.length);
    for (let i = 0; i < f32.length; i++) {
      let s = Math.max(-1, Math.min(1, f32[i]));
      out[i] = s < 0 ? Math.round(s * 32768) : Math.round(s * 32767);
    }
    return out;
  }

  // ---- QOA (matches firmware/modes/r1_codec_qoa.c bit-for-bit) ----
  const QOA_QUANT_TAB = [7, 7, 7, 5, 5, 3, 3, 1, 0, 0, 2, 2, 4, 4, 6, 6, 6];
  const QOA_SF_TAB = [1, 7, 21, 45, 84, 138, 211, 304, 421, 562, 731, 928, 1157, 1419, 1715, 2048];
  const QOA_RECIP_TAB = [65536, 9363, 3121, 1457, 781, 475, 311, 216, 156, 117, 90, 71, 57, 47, 39, 32];
  const QOA_DQ_TAB = QOA_SF_TAB.map((sf) =>
    [0.75, -0.75, 2.5, -2.5, 4.5, -4.5, 7.0, -7.0].map((q) => (q >= 0 ? Math.floor(sf * q + 0.5) : -Math.floor(-sf * q + 0.5)))
  );

  function qoaEncode(interleavedI16, channels, sampleRate = SAMPLE_RATE_DEFAULT) {
    const totalFrames = Math.floor(interleavedI16.length / channels);
    if (channels < 1 || channels > 8 || totalFrames <= 0) throw new Error('Invalid QOA input');
    const sliceLen = 20;
    const frameMax = 256 * sliceLen; // 5120
    const chunks = [];
    const hdr = new Uint8Array(8);
    const hdv = new DataView(hdr.buffer);
    hdr[0] = 0x71; hdr[1] = 0x6F; hdr[2] = 0x61; hdr[3] = 0x66; // "qoaf"
    hdv.setUint32(4, totalFrames, false);
    chunks.push(hdr);

    const hist = Array.from({ length: channels }, () => new Int32Array(4));
    const weights = Array.from({ length: channels }, () => new Int32Array([0, 0, -8192, 16384]));
    const prevSf = new Uint8Array(channels);
    const th = new Int32Array(4);
    const tw = new Int32Array(4);
    const bestH = new Int32Array(4);
    const bestW = new Int32Array(4);

    let foff = 0;
    while (foff < totalFrames) {
      const flen = Math.min(frameMax, totalFrames - foff);
      const nSlices = Math.ceil(flen / sliceLen);
      const fsize = 8 + channels * (16 + nSlices * 8);
      const fbuf = new Uint8Array(fsize);
      const fdv = new DataView(fbuf.buffer);
      fbuf[0] = channels;
      fbuf[1] = (sampleRate >>> 16) & 0xFF;
      fbuf[2] = (sampleRate >>> 8) & 0xFF;
      fbuf[3] = sampleRate & 0xFF;
      fdv.setUint16(4, flen, false);
      fdv.setUint16(6, fsize, false);
      let pos = 8;
      for (let c = 0; c < channels; c++) {
        for (let k = 0; k < 4; k++) fdv.setInt16(pos + k * 2, hist[c][k], false);
        for (let k = 0; k < 4; k++) fdv.setInt16(pos + 8 + k * 2, weights[c][k], false);
        pos += 16;
      }

      for (let si = 0; si < flen; si += sliceLen) {
        const slen = Math.min(sliceLen, flen - si);
        for (let c = 0; c < channels; c++) {
          let bestRank = Infinity;
          let bestHi = 0;
          let bestLo = 0;
          let bestSf = prevSf[c];
          const chH = hist[c];
          const chW = weights[c];
          for (let sfi = 0; sfi < 16; sfi++) {
            const sf = (sfi + prevSf[c]) & 0x0F;
            th[0] = chH[0]; th[1] = chH[1]; th[2] = chH[2]; th[3] = chH[3];
            tw[0] = chW[0]; tw[1] = chW[1]; tw[2] = chW[2]; tw[3] = chW[3];
            const recip = QOA_RECIP_TAB[sf];
            const dqRow = QOA_DQ_TAB[sf];
            let sHi = (sf << 28) >>> 0;
            let sLo = 0;
            let rank = 0;
            for (let k = 0; k < slen; k++) {
              const samp = interleavedI16[(foff + si + k) * channels + c];
              const pred = Math.floor((tw[0] * th[0] + tw[1] * th[1] + tw[2] * th[2] + tw[3] * th[3]) / 8192);
              const res = samp - pred;
              let scaled = Math.floor((res * recip + 32768) / 65536);
              if (scaled < -8) scaled = -8;
              else if (scaled > 8) scaled = 8;
              const qi = QOA_QUANT_TAB[scaled + 8];
              const dq = dqRow[qi];
              let rec = pred + dq;
              if (rec > 32767) rec = 32767;
              else if (rec < -32768) rec = -32768;
              const delta = dq >> 4;
              tw[0] += th[0] < 0 ? -delta : delta;
              tw[1] += th[1] < 0 ? -delta : delta;
              tw[2] += th[2] < 0 ? -delta : delta;
              tw[3] += th[3] < 0 ? -delta : delta;
              th[0] = th[1]; th[1] = th[2]; th[2] = th[3]; th[3] = rec;
              const err = samp - rec;
              rank += err * err;
              if (rank >= bestRank) break;
              const bitPos = (19 - k) * 3;
              if (bitPos >= 32) {
                sHi = (sHi | ((qi << (bitPos - 32)) >>> 0)) >>> 0;
              } else if (bitPos <= 29) {
                sLo = (sLo | ((qi << bitPos) >>> 0)) >>> 0;
              } else {
                // bitPos == 30 -> spans hi[1:0] and lo[31]
                sHi = (sHi | (qi >>> (32 - bitPos))) >>> 0;
                sLo = (sLo | ((qi << bitPos) >>> 0)) >>> 0;
              }
            }
            if (rank < bestRank) {
              bestRank = rank;
              bestHi = sHi;
              bestLo = sLo;
              bestSf = sf;
              bestH.set(th);
              bestW.set(tw);
            }
          }
          chH.set(bestH);
          chW.set(bestW);
          prevSf[c] = bestSf;
          fdv.setUint32(pos, bestHi, false);
          fdv.setUint32(pos + 4, bestLo, false);
          pos += 8;
        }
      }
      chunks.push(fbuf);
      foff += flen;
    }
    let totalLen = 0;
    for (const c of chunks) totalLen += c.length;
    const out = new Uint8Array(totalLen);
    let o = 0;
    for (const c of chunks) { out.set(c, o); o += c.length; }
    return out;
  }

  // ---- PCM WAV (16-bit or 24-bit) ----
  function encodeWav(interleavedSamples, channels, sampleRate = SAMPLE_RATE_DEFAULT, bitsPerSample = 16) {
    const isF32 = interleavedSamples instanceof Float32Array;
    const bps = bitsPerSample === 24 ? 24 : 16;
    const sampBytes = bps >> 3;
    const totalFrames = Math.floor(interleavedSamples.length / channels);
    const dataBytes = totalFrames * channels * sampBytes;
    const out = new Uint8Array(44 + dataBytes);
    const dv = new DataView(out.buffer);
    out.set([0x52, 0x49, 0x46, 0x46], 0); // RIFF
    dv.setUint32(4, 36 + dataBytes, true);
    out.set([0x57, 0x41, 0x56, 0x45, 0x66, 0x6D, 0x74, 0x20], 8); // WAVEfmt
    dv.setUint32(16, 16, true);
    dv.setUint16(20, 1, true); // PCM
    dv.setUint16(22, channels, true);
    dv.setUint32(24, sampleRate, true);
    dv.setUint32(28, sampleRate * channels * sampBytes, true);
    dv.setUint16(32, channels * sampBytes, true);
    dv.setUint16(34, bps, true);
    out.set([0x64, 0x61, 0x74, 0x61], 36); // data
    dv.setUint32(40, dataBytes, true);
    let off = 44;
    for (let i = 0; i < totalFrames * channels; i++) {
      if (bps === 16) {
        const v = isF32
          ? Math.max(-32768, Math.min(32767, Math.round(interleavedSamples[i] * (interleavedSamples[i] < 0 ? 32768 : 32767))))
          : interleavedSamples[i];
        dv.setInt16(off, v, true);
        off += 2;
      } else {
        const v = isF32
          ? Math.max(-8388608, Math.min(8388607, Math.round(interleavedSamples[i] * (interleavedSamples[i] < 0 ? 8388608 : 8388607))))
          : (interleavedSamples[i] << 8);
        out[off] = v & 0xFF;
        out[off + 1] = (v >>> 8) & 0xFF;
        out[off + 2] = (v >>> 16) & 0xFF;
        off += 3;
      }
    }
    return out;
  }

  // ---- RIFF IMA-ADPCM WAV (0x0011, matches firmware/modes/r1_codec_ima.c) ----
  const IMA_IDX_TAB = [-1, -1, -1, -1, 2, 4, 6, 8, -1, -1, -1, -1, 2, 4, 6, 8];
  const IMA_STEP_TAB = [
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767
  ];

  function imaEncodeSample(st, samp) {
    let idx = st.idx;
    let step = IMA_STEP_TAB[idx];
    let diff = samp - st.pred;
    let nib = 0;
    if (diff < 0) { nib = 8; diff = -diff; }
    let delta = step >> 3;
    if (diff >= step) { nib |= 4; diff -= step; delta += step; }
    if (diff >= (step >> 1)) { nib |= 2; diff -= (step >> 1); delta += (step >> 1); }
    if (diff >= (step >> 2)) { nib |= 1; delta += (step >> 2); }
    st.pred += (nib & 8) ? -delta : delta;
    if (st.pred > 32767) st.pred = 32767;
    if (st.pred < -32768) st.pred = -32768;
    idx += IMA_IDX_TAB[nib];
    st.idx = idx < 0 ? 0 : (idx > 88 ? 88 : idx);
    return nib;
  }

  function encodeImaWav(interleavedI16, channels, sampleRate = SAMPLE_RATE_DEFAULT, blockAlign = 512) {
    const ch = channels === 1 ? 1 : 2;
    const totalFrames = Math.floor(interleavedI16.length / ch);
    const dataPerBlk = blockAlign - ch * 4;
    const samplesPerBlk = 1 + Math.floor((dataPerBlk * 2) / ch);
    const numBlocks = Math.ceil(totalFrames / samplesPerBlk);
    const dataBytes = numBlocks * blockAlign;
    const out = new Uint8Array(48 + dataBytes);
    const dv = new DataView(out.buffer);
    out.set([0x52, 0x49, 0x46, 0x46], 0);
    dv.setUint32(4, 40 + dataBytes, true);
    out.set([0x57, 0x41, 0x56, 0x45, 0x66, 0x6D, 0x74, 0x20], 8);
    dv.setUint32(16, 20, true);
    dv.setUint16(20, 0x0011, true); // DVI/IMA ADPCM
    dv.setUint16(22, ch, true);
    dv.setUint32(24, sampleRate, true);
    dv.setUint32(28, Math.floor((sampleRate * blockAlign) / samplesPerBlk), true);
    dv.setUint16(32, blockAlign, true);
    dv.setUint16(34, 4, true);
    dv.setUint16(36, 2, true); // cbSize
    dv.setUint16(38, samplesPerBlk, true);
    out.set([0x64, 0x61, 0x74, 0x61], 40);
    dv.setUint32(44, dataBytes, true);

    const st = Array.from({ length: ch }, () => ({ pred: 0, idx: 0 }));
    let pos = 48;
    for (let b = 0; b < numBlocks; b++) {
      const fBase = b * samplesPerBlk;
      for (let c = 0; c < ch; c++) {
        const s0 = fBase < totalFrames ? interleavedI16[fBase * ch + c] : 0;
        st[c].pred = s0;
        dv.setInt16(pos + c * 4, s0, true);
        out[pos + c * 4 + 2] = st[c].idx;
        out[pos + c * 4 + 3] = 0;
      }
      let p = pos + ch * 4;
      let f = fBase + 1;
      while (p + ch * 4 <= pos + blockAlign) {
        for (let c = 0; c < ch; c++) {
          for (let k = 0; k < 4; k++) {
            const s0 = f + k * 2 < totalFrames ? interleavedI16[(f + k * 2) * ch + c] : 0;
            const s1 = f + k * 2 + 1 < totalFrames ? interleavedI16[(f + k * 2 + 1) * ch + c] : 0;
            const n0 = imaEncodeSample(st[c], s0);
            const n1 = imaEncodeSample(st[c], s1);
            out[p + c * 4 + k] = (n0 & 0x0F) | ((n1 & 0x0F) << 4);
          }
        }
        p += ch * 4;
        f += 8;
      }
      pos += blockAlign;
    }
    return out;
  }

  // ---- Clean-Room Subset Integer FLAC Encoder (matches r1_codec_flac.c) ----
  class BitWriter {
    constructor() { this.bytes = []; this.acc = 0; this.cnt = 0; }
    writeBits(val, n) {
      let v = val >>> 0;
      let rem = n;
      while (rem > 0) {
        const take = Math.min(8 - this.cnt, rem);
        const shift = rem - take;
        const chunk = (v >>> shift) & ((1 << take) - 1);
        this.acc = ((this.acc << take) | chunk) & 0xFF;
        this.cnt += take;
        rem -= take;
        if (this.cnt === 8) { this.bytes.push(this.acc); this.acc = 0; this.cnt = 0; }
      }
    }
    writeSigned(val, n) {
      const mask = n === 32 ? 0xFFFFFFFF : ((1 << n) - 1);
      this.writeBits(val & mask, n);
    }
    writeUnary(q) {
      for (let i = 0; i < q; i++) this.writeBits(0, 1);
      this.writeBits(1, 1);
    }
    writeUtf8Int(num) {
      if (num < 0x80) { this.writeBits(num, 8); return; }
      const n = num < 0x800 ? 2 : (num < 0x10000 ? 3 : 4);
      const lead = ((0xFF << (8 - n)) & 0xFF) | (num >>> ((n - 1) * 6));
      this.writeBits(lead, 8);
      for (let i = n - 2; i >= 0; i--) this.writeBits(0x80 | ((num >>> (i * 6)) & 0x3F), 8);
    }
    alignZero() {
      if (this.cnt > 0) {
        this.bytes.push((this.acc << (8 - this.cnt)) & 0xFF);
        this.acc = 0; this.cnt = 0;
      }
    }
    toUint8Array() { return Uint8Array.from(this.bytes); }
  }

  function flacWriteSubframe(bw, samples, len, bps) {
    // Check constant
    let isConst = true;
    const s0 = samples[0];
    for (let i = 1; i < len; i++) if (samples[i] !== s0) { isConst = false; break; }
    if (isConst) {
      bw.writeBits(0, 1); // padding
      bw.writeBits(0, 6); // CONSTANT
      bw.writeBits(0, 1); // no wasted bits
      bw.writeSigned(s0, bps);
      return;
    }
    // Try FIXED order 0..2, pick smallest total residual magnitude
    let bestOrd = 0;
    let bestSum = Infinity;
    const maxOrd = Math.min(2, len - 1);
    const res = new Int32Array(len);
    for (let ord = 0; ord <= maxOrd; ord++) {
      let sum = 0;
      for (let i = ord; i < len; i++) {
        let r;
        if (ord === 0) r = samples[i];
        else if (ord === 1) r = samples[i] - samples[i - 1];
        else r = samples[i] - 2 * samples[i - 1] + samples[i - 2];
        sum += r < 0 ? -r : r;
      }
      if (sum < bestSum) { bestSum = sum; bestOrd = ord; }
    }
    const rLen = len - bestOrd;
    if (rLen <= 0) {
      bw.writeBits(0, 1); bw.writeBits(1, 6); bw.writeBits(0, 1); // VERBATIM
      for (let i = 0; i < len; i++) bw.writeSigned(samples[i], bps);
      return;
    }
    let maxMag = 0;
    for (let i = 0; i < rLen; i++) {
      const idx = i + bestOrd;
      const r = bestOrd === 0 ? samples[idx]
        : (bestOrd === 1 ? samples[idx] - samples[idx - 1]
          : samples[idx] - 2 * samples[idx - 1] + samples[idx - 2]);
      res[i] = r;
      const mag = r < 0 ? -r : r;
      if (mag > maxMag) maxMag = mag;
    }
    const mean = bestSum / Math.max(1, rLen);
    let k = mean > 1 ? Math.round(Math.log2(mean)) : 0;
    if (k < 0) k = 0;
    if (k > 14) k = 14;
    // Use Rice2 escape check or fallback to VERBATIM if huge unary quotient would occur
    const maxQ = ((maxMag * 2) >>> k);
    if (maxQ > 64) {
      bw.writeBits(0, 1); bw.writeBits(1, 6); bw.writeBits(0, 1); // VERBATIM
      for (let i = 0; i < len; i++) bw.writeSigned(samples[i], bps);
      return;
    }
    bw.writeBits(0, 1);
    bw.writeBits(8 | bestOrd, 6); // FIXED
    bw.writeBits(0, 1); // no wasted bits
    for (let i = 0; i < bestOrd; i++) bw.writeSigned(samples[i], bps);
    bw.writeBits(0, 2); // Rice (4-bit param)
    bw.writeBits(0, 4); // partition order 0 (1 partition)
    bw.writeBits(k, 4);
    for (let i = 0; i < rLen; i++) {
      const r = res[i];
      const u = r >= 0 ? (r * 2) : (-r * 2 - 1);
      const q = u >>> k;
      bw.writeUnary(q);
      if (k > 0) bw.writeBits(u & ((1 << k) - 1), k);
    }
  }

  function encodeFlac(channelsI32, sampleRate = SAMPLE_RATE_DEFAULT, bitsPerSample = 16, blockSize = 512) {
    const ch = channelsI32.length;
    if (ch < 1 || ch > 2) throw new Error('FLAC supports 1 or 2 channels');
    const totalSamples = channelsI32[0].length;
    const bps = bitsPerSample === 24 ? 24 : 16;
    const bsCode = blockSize === 512 ? 9 : (blockSize === 4096 ? 12 : 7);
    const srCode = sampleRate === 48000 ? 10 : 0;
    const bpsCode = bps === 24 ? 6 : 4;

    const si = new Uint8Array(42);
    const sdv = new DataView(si.buffer);
    si.set([0x66, 0x4C, 0x61, 0x43], 0); // fLaC
    si[4] = 0x80; // last metadata block, type 0 (STREAMINFO)
    si[5] = 0; si[6] = 0; si[7] = 34;
    sdv.setUint16(8, blockSize, false);
    sdv.setUint16(10, blockSize, false);
    sdv.setUint32(18, ((sampleRate << 12) | ((ch - 1) << 9) | ((bps - 1) << 4) | 0) >>> 0, false);
    sdv.setUint32(22, totalSamples >>> 0, false);
    const parts = [si];

    let frameNum = 0;
    for (let off = 0; off < totalSamples; off += blockSize) {
      const len = Math.min(blockSize, totalSamples - off);
      const bw = new BitWriter();
      bw.writeBits(0x3FFE, 14);
      bw.writeBits(0, 1); // reserved
      bw.writeBits(0, 1); // fixed blocking strategy
      const useBsCode = len === blockSize ? bsCode : (len <= 256 ? 6 : 7);
      bw.writeBits(useBsCode, 4);
      bw.writeBits(srCode, 4);
      bw.writeBits(ch - 1, 4); // independent
      bw.writeBits(bpsCode, 3);
      bw.writeBits(0, 1); // reserved
      bw.writeUtf8Int(frameNum++);
      if (useBsCode === 6) bw.writeBits(len - 1, 8);
      else if (useBsCode === 7) bw.writeBits(len - 1, 16);
      if (srCode === 0) { bw.writeBits(sampleRate, 16); } // fallback (unused for 48k)
      const hdrBytes = bw.toUint8Array();
      bw.writeBits(flacCrc8(hdrBytes, 0, hdrBytes.length), 8);

      for (let c = 0; c < ch; c++) {
        const slice = channelsI32[c].subarray(off, off + len);
        flacWriteSubframe(bw, slice, len, bps);
      }
      bw.alignZero();
      const bodyBytes = bw.toUint8Array();
      const crc16 = flacCrc16(bodyBytes, 0, bodyBytes.length);
      const frame = new Uint8Array(bodyBytes.length + 2);
      frame.set(bodyBytes, 0);
      frame[bodyBytes.length] = (crc16 >>> 8) & 0xFF;
      frame[bodyBytes.length + 1] = crc16 & 0xFF;
      parts.push(frame);
    }

    let totalLen = 0;
    for (const p of parts) totalLen += p.length;
    const out = new Uint8Array(totalLen);
    let pOff = 0;
    for (const p of parts) { out.set(p, pOff); pOff += p.length; }
    return out;
  }

  // ---- R1 16 KiB SP1R1IDX v2 Superblock (matches emmc_r1_index.h byte-for-byte) ----
  function writeUtf8Fixed(dst, off, maxLen, str) {
    const enc = new TextEncoder();
    const b = enc.encode(String(str || ''));
    const n = Math.min(maxLen - 1, b.length);
    for (let i = 0; i < n; i++) dst[off + i] = b[i];
    dst[off + n] = 0;
  }

  function buildR1Superblock(songs, opts = {}) {
    const wipeStock = opts.wipeStock !== false; // default ON (wipe JIK)
    const seqGen = opts.seqGen >>> 0 || 1;
    const stockLenSec = opts.stockAlbumLenSectors >>> 0 || 0;
    if (songs.length > R1_MAX_SONGS) throw new Error(`Too many songs (${songs.length} > ${R1_MAX_SONGS})`);
    if (!wipeStock && stockLenSec > R1_SB_PRIMARY_8K) throw new Error('Preserved stock album collides with R1 superblock');

    const sb = new Uint8Array(R1_SB_BYTES);
    const dv = new DataView(sb.buffer);
    const flags = wipeStock ? R1_SB_FLAG_WIPED_STOCK : R1_SB_FLAG_HAS_STOCK_SECTOR0;
    const dataBase = wipeStock ? R1_DATA_BASE_WIPED_LBA : Math.max(R1_DATA_BASE_WIPED_LBA, stockLenSec * 16);
    let maxEnd = dataBase;

    for (let i = 0; i < songs.length; i++) {
      const s = songs[i];
      const off = R1_SB_HDR_BYTES + i * R1_SB_ENTRY_BYTES;
      const cid = typeof s.codec === 'string' ? (R1_CODEC_IDS[s.codec] || 0) : (s.codec | 0);
      sb[off + 0] = cid;
      sb[off + 1] = (s.streamCount || 1) & 0xFF;
      sb[off + 2] = (s.channelsPerStr || 2) & 0xFF;
      sb[off + 3] = (s.bitsPerSample || 16) & 0xFF;
      dv.setUint32(off + 4, (s.sampleRate || SAMPLE_RATE_DEFAULT) >>> 0, true);
      dv.setUint32(off + 8, (s.totalFrames || 0) >>> 0, true);
      dv.setUint16(off + 12, (s.blockParam || 0) & 0xFFFF, true);
      dv.setUint16(off + 14, (s.bpmX100 || 0) & 0xFFFF, true);
      const lbas = s.streamLba512 || [0, 0, 0, 0];
      const szs = s.streamBytes || [0, 0, 0, 0];
      for (let k = 0; k < 4; k++) {
        const lba = (lbas[k] || 0) >>> 0;
        const sz = (szs[k] || 0) >>> 0;
        dv.setUint32(off + 16 + k * 4, lba, true);
        dv.setUint32(off + 32 + k * 4, sz, true);
        if (lba > 0 && sz > 0) {
          const endLba = lba + Math.ceil(sz / 512);
          if (endLba > R1_SB_PRIMARY_LBA) throw new Error(`Song ${i} overflows R1 data limit`);
          if (endLba > maxEnd) maxEnd = endLba;
        }
      }
      writeUtf8Fixed(sb, off + 48, 28, s.artist || '');
      writeUtf8Fixed(sb, off + 76, 28, s.title || '');
      dv.setUint32(off + 104, (s.flags || 0) >>> 0, true);
      dv.setUint32(off + 108, 0, true);
      const entryCrc = crc32Ieee(sb.subarray(off, off + R1_SB_ENTRY_BYTES));
      dv.setUint32(off + 108, entryCrc, true);
    }

    sb.set([0x53, 0x50, 0x31, 0x52, 0x31, 0x49, 0x44, 0x58], 0); // "SP1R1IDX"
    dv.setUint32(8, R1_SB_VERSION, true);
    dv.setUint32(12, flags, true);
    dv.setUint32(16, seqGen, true);
    dv.setUint32(20, dataBase, true);
    dv.setUint32(24, (opts.dataNextLba512 >>> 0) || maxEnd, true);
    dv.setUint16(28, songs.length, true);
    dv.setUint16(30, 0, true);
    dv.setUint32(32, 0, true);
    dv.setUint32(32, crc32Ieee(sb), true);
    return sb;
  }

  function validateR1Superblock(u8) {
    if (!(u8 instanceof Uint8Array) || u8.length !== R1_SB_BYTES) throw new Error('Superblock must be 16,384 bytes');
    const magic = String.fromCharCode(...u8.subarray(0, 8));
    if (magic !== 'SP1R1IDX') throw new Error('Bad superblock magic');
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    const version = dv.getUint32(8, true);
    const flags = dv.getUint32(12, true);
    const seqGen = dv.getUint32(16, true);
    const dataBaseLba512 = dv.getUint32(20, true);
    const dataNextLba512 = dv.getUint32(24, true);
    const numSongs = dv.getUint16(28, true);
    const storedCrc = dv.getUint32(32, true);
    const copy = u8.slice();
    copy[32] = copy[33] = copy[34] = copy[35] = 0;
    const calcCrc = crc32Ieee(copy);
    if (calcCrc !== storedCrc) throw new Error('Superblock CRC mismatch');
    return { version, flags, seqGen, dataBaseLba512, dataNextLba512, numSongs, crc32Ieee: storedCrc };
  }

  const R1_CODEC_NAMES = { 0: 'stock', 1: 'wav', 2: 'ima', 3: 'qoa', 4: 'flac', 5: 'sp1f' };

  function readUtf8Cstr(u8, off, maxLen) {
    let end = 0;
    while (end < maxLen && off + end < u8.length && u8[off + end] !== 0) end++;
    return new TextDecoder('utf-8', { fatal: false }).decode(u8.subarray(off, off + end)).trim();
  }

  function parseR1Superblock(u8) {
    const hdr = validateR1Superblock(u8);
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    const songs = [];
    const count = Math.min(R1_MAX_SONGS, hdr.numSongs);
    for (let i = 0; i < count; i++) {
      const off = R1_SB_HDR_BYTES + i * R1_SB_ENTRY_BYTES;
      const storedCrc = dv.getUint32(off + 108, true);
      const copy = u8.slice(off, off + R1_SB_ENTRY_BYTES);
      copy[108] = copy[109] = copy[110] = copy[111] = 0;
      if (crc32Ieee(copy) !== storedCrc) throw new Error(`R1 entry ${i} CRC mismatch`);
      const codecId = u8[off + 0];
      const streamLba512 = [0, 1, 2, 3].map((k) => dv.getUint32(off + 16 + k * 4, true));
      const streamBytes = [0, 1, 2, 3].map((k) => dv.getUint32(off + 32 + k * 4, true));
      songs.push({
        codecId,
        codec: R1_CODEC_NAMES[codecId] || 'wav',
        streamCount: u8[off + 1] || 1,
        channelsPerStr: u8[off + 2] || 2,
        bitsPerSample: u8[off + 3] || 16,
        sampleRate: dv.getUint32(off + 4, true) || SAMPLE_RATE_DEFAULT,
        totalFrames: dv.getUint32(off + 8, true),
        blockParam: dv.getUint16(off + 12, true),
        bpmX100: dv.getUint16(off + 14, true),
        streamLba512,
        streamBytes,
        artist: readUtf8Cstr(u8, off + 48, 28) || 'Unknown',
        title: readUtf8Cstr(u8, off + 76, 28) || `Track ${i + 1}`,
        flags: dv.getUint32(off + 104, true)
      });
    }
    return {
      version: hdr.version,
      flags: hdr.flags,
      seqGen: hdr.seqGen,
      dataBaseLba512: hdr.dataBaseLba512,
      dataNextLba512: hdr.dataNextLba512,
      wipeStock: (hdr.flags & R1_SB_FLAG_WIPED_STOCK) !== 0,
      hasStockSector0: (hdr.flags & R1_SB_FLAG_HAS_STOCK_SECTOR0) !== 0,
      numSongs: count,
      songs
    };
  }

  function parseStockAlbumSector0(u8) {
    if (!(u8 instanceof Uint8Array) || u8.length < 256) return null;
    const magic = String.fromCharCode(...u8.subarray(0, 13));
    if (magic !== 'ALBUM_PRESENT') return null;
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    const albumLenSectors = dv.getUint32(13, true);
    const numSongs = u8[17];
    if (albumLenSectors < 2 || numSongs === 0 || numSongs > 60) return null;
    const title = readUtf8Cstr(u8, 18, 64);
    const songs = [];
    for (let i = 0; i < numSongs; i++) {
      const off = 82 + i * 136;
      if (off + 136 > u8.length) break;
      songs.push({
        offsetSector: dv.getUint32(off, true),
        lengthSectors: dv.getUint32(off + 4, true),
        artist: readUtf8Cstr(u8, off + 8, 64) || 'Unknown',
        title: readUtf8Cstr(u8, off + 72, 64) || `Track ${i + 1}`
      });
    }
    return { albumLenSectors, numSongs: songs.length, title, songs };
  }

  // ---- Pure-JS Multi-Channel RIFF/WAV Parser & Decoder (1..8 ch, PCM 8/16/24/32, IEEE Float, 0xFFFE) ----
  function parseWavHeader(u8) {
    if (!(u8 instanceof Uint8Array) || u8.length < 44) return null;
    const riff = String.fromCharCode(u8[0], u8[1], u8[2], u8[3]);
    const wave = String.fromCharCode(u8[8], u8[9], u8[10], u8[11]);
    if (riff !== 'RIFF' || wave !== 'WAVE') return null;
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    let off = 12;
    let formatTag = 0;
    let effectiveTag = 0;
    let channels = 0;
    let sampleRate = 0;
    let bitsPerSample = 0;
    let blockAlign = 0;
    let samplesPerBlock = 0;
    let dataOffset = 0;
    let dataBytes = 0;
    let factFrames = 0;
    let sawFmt = false;
    let sawData = false;

    while (off + 8 <= u8.length) {
      const id = String.fromCharCode(u8[off], u8[off + 1], u8[off + 2], u8[off + 3]);
      const sz = dv.getUint32(off + 4, true);
      const body = off + 8;
      if (id === 'fmt ' && sz >= 16 && body + 16 <= u8.length) {
        formatTag = dv.getUint16(body, true);
        effectiveTag = formatTag;
        channels = dv.getUint16(body + 2, true);
        sampleRate = dv.getUint32(body + 4, true);
        blockAlign = dv.getUint16(body + 12, true);
        bitsPerSample = dv.getUint16(body + 14, true);
        if (formatTag === 0x0011 && sz >= 20 && body + 20 <= u8.length) {
          samplesPerBlock = dv.getUint16(body + 18, true);
        } else if (formatTag === 0xFFFE && sz >= 40 && body + 40 <= u8.length) {
          // WAVEFORMATEXTENSIBLE SubFormat GUID: first 2 bytes LE = format code (1=PCM, 3=IEEE Float)
          effectiveTag = dv.getUint16(body + 24, true);
        }
        sawFmt = true;
      } else if (id === 'fact' && sz >= 4 && body + 4 <= u8.length) {
        factFrames = dv.getUint32(body, true);
      } else if (id === 'data') {
        dataOffset = body;
        dataBytes = sz;
        sawData = true;
        if (sawFmt) break;
      }
      off = body + sz + (sz & 1);
    }

    if (!sawFmt || !sawData || channels === 0 || sampleRate === 0) return null;
    let totalFrames = 0;
    if (effectiveTag === 0x0011 && blockAlign > 0) {
      if (factFrames > 0) {
        totalFrames = factFrames;
      } else {
        const spb = samplesPerBlock || (1 + Math.floor(((blockAlign - 4 * channels) * 2) / channels));
        totalFrames = Math.floor(dataBytes / blockAlign) * spb;
      }
    } else if (blockAlign > 0) {
      totalFrames = Math.floor(dataBytes / blockAlign);
    }
    return {
      valid: true,
      formatTag,
      effectiveTag,
      channels,
      sampleRate,
      bitsPerSample,
      blockAlign,
      samplesPerBlock,
      dataOffset,
      dataBytes,
      totalFrames
    };
  }

  function resampleLinear(src, srcRate, dstRate) {
    if (srcRate === dstRate || src.length === 0) return src;
    const dstLen = Math.max(1, Math.round(src.length * (dstRate / srcRate)));
    const out = new Float32Array(dstLen);
    const ratio = srcRate / dstRate;
    for (let i = 0; i < dstLen; i++) {
      const pos = i * ratio;
      const idx = Math.floor(pos);
      const frac = pos - idx;
      const a = src[idx] || 0;
      const b = src[Math.min(src.length - 1, idx + 1)] || a;
      out[i] = a + (b - a) * frac;
    }
    return out;
  }

  function decodeWavMultichannel(u8) {
    const h = parseWavHeader(u8);
    if (!h) throw new Error('Invalid RIFF/WAV file');
    if (h.effectiveTag !== 1 && h.effectiveTag !== 3) {
      throw new Error(`Unsupported WAV format tag 0x${h.effectiveTag.toString(16)}`);
    }
    if (h.channels < 1 || h.channels > 8) {
      throw new Error(`Unsupported WAV channel count (${h.channels})`);
    }
    const bytesPerSample = Math.floor(h.bitsPerSample / 8);
    const availFrames = Math.min(h.totalFrames, Math.floor((u8.length - h.dataOffset) / h.blockAlign));
    if (availFrames <= 0) throw new Error('Empty WAV data chunk');
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    const channelData = [];
    for (let c = 0; c < h.channels; c++) channelData.push(new Float32Array(availFrames));

    for (let f = 0; f < availFrames; f++) {
      const frameBase = h.dataOffset + f * h.blockAlign;
      for (let c = 0; c < h.channels; c++) {
        const p = frameBase + c * bytesPerSample;
        let v = 0;
        if (h.effectiveTag === 3 && h.bitsPerSample === 32) {
          v = dv.getFloat32(p, true);
        } else if (h.effectiveTag === 1 && h.bitsPerSample === 8) {
          v = (u8[p] - 128) / 128;
        } else if (h.effectiveTag === 1 && h.bitsPerSample === 16) {
          v = dv.getInt16(p, true) / 32768;
        } else if (h.effectiveTag === 1 && h.bitsPerSample === 24) {
          let s = u8[p] | (u8[p + 1] << 8) | (u8[p + 2] << 16);
          if (s & 0x800000) s |= 0xFF000000;
          v = s / 8388608;
        } else if (h.effectiveTag === 1 && h.bitsPerSample === 32) {
          v = dv.getInt32(p, true) / 2147483648;
        } else {
          throw new Error(`Unsupported WAV bit depth (${h.bitsPerSample}-bit)`);
        }
        channelData[c][f] = Math.max(-1, Math.min(1, v));
      }
    }

    const outChannels = h.sampleRate === SAMPLE_RATE_DEFAULT
      ? channelData
      : channelData.map((chArr) => resampleLinear(chArr, h.sampleRate, SAMPLE_RATE_DEFAULT));
    return {
      channels: h.channels,
      sampleRate: SAMPLE_RATE_DEFAULT,
      sourceSampleRate: h.sampleRate,
      totalFrames: outChannels[0].length,
      channelData: outChannels
    };
  }

  function inspectPassthrough(fileName, headU8, fullSize) {
    if (!(headU8 instanceof Uint8Array) || headU8.length < 12) return null;
    void fileName; void fullSize;
    // QOA ("qoaf")
    if (headU8[0] === 0x71 && headU8[1] === 0x6F && headU8[2] === 0x61 && headU8[3] === 0x66 && headU8.length >= 16) {
      const dv = new DataView(headU8.buffer, headU8.byteOffset, headU8.byteLength);
      const totalSamples = dv.getUint32(4, false);
      const ch = headU8[8];
      const sr = (headU8[9] << 16) | (headU8[10] << 8) | headU8[11];
      if (totalSamples > 0 && (ch === 1 || ch === 2) && sr === SAMPLE_RATE_DEFAULT) {
        return { codec: 'qoa', ext: 'qoa', channels: ch, bitsPerSample: 16, sampleRate: sr, totalFrames: totalSamples, blockParam: 0, onlyWhenTargetMatches: false };
      }
      return null;
    }
    // FLAC ("fLaC" + STREAMINFO)
    if (headU8[0] === 0x66 && headU8[1] === 0x4C && headU8[2] === 0x61 && headU8[3] === 0x43 && headU8.length >= 42) {
      const blkType = headU8[4] & 0x7F;
      const blkLen = (headU8[5] << 16) | (headU8[6] << 8) | headU8[7];
      if (blkType === 0 && blkLen >= 34) {
        const si = headU8.subarray(8, 42);
        const maxBlock = (si[2] << 8) | si[3];
        const sr = (si[10] << 12) | (si[11] << 4) | ((si[12] >>> 4) & 0x0F);
        const ch = ((si[12] >>> 1) & 0x07) + 1;
        const bps = (((si[12] & 0x01) << 4) | ((si[13] >>> 4) & 0x0F)) + 1;
        const hi = si[13] & 0x0F;
        const lo = ((si[14] << 24) | (si[15] << 16) | (si[16] << 8) | si[17]) >>> 0;
        const totalSamples = hi * 4294967296 + lo;
        if (sr === SAMPLE_RATE_DEFAULT && (ch === 1 || ch === 2) && (bps === 16 || bps === 24) && maxBlock > 0 && maxBlock <= 4608 && totalSamples > 0) {
          return { codec: 'flac', ext: 'flac', channels: ch, bitsPerSample: bps, sampleRate: sr, totalFrames: totalSamples, blockParam: maxBlock, onlyWhenTargetMatches: false };
        }
      }
      return null;
    }
    // WAV (IMA-ADPCM or 48 kHz 16/24-bit PCM)
    const wh = parseWavHeader(headU8);
    if (wh && wh.sampleRate === SAMPLE_RATE_DEFAULT && (wh.channels === 1 || wh.channels === 2) && wh.totalFrames > 0) {
      if (wh.effectiveTag === 0x0011 && wh.blockAlign > 0) {
        return { codec: 'ima', ext: 'ima.wav', channels: wh.channels, bitsPerSample: 4, sampleRate: wh.sampleRate, totalFrames: wh.totalFrames, blockParam: wh.blockAlign, onlyWhenTargetMatches: false };
      }
      if (wh.effectiveTag === 1 && (wh.bitsPerSample === 16 || wh.bitsPerSample === 24)) {
        return { codec: 'wav', ext: 'wav', channels: wh.channels, bitsPerSample: wh.bitsPerSample, sampleRate: wh.sampleRate, totalFrames: wh.totalFrames, blockParam: 0, onlyWhenTargetMatches: true };
      }
    }
    return null;
  }

  function parseSp1fCatalog(u8) {
    if (u8.length < 1024) return null;
    const magic = String.fromCharCode(u8[0], u8[1], u8[2], u8[3]);
    if (magic !== 'SP1F') return null;
    const dv = new DataView(u8.buffer, u8.byteOffset, u8.byteLength);
    const version = dv.getUint32(4, true);
    const dec = new TextDecoder('utf-8', { fatal: false });
    const songs = [];
    for (let i = 0; i < 64; i++) {
      const off = 512 + i * 32;
      if (off + 32 > u8.length) break;
      if (u8[off] === 0) continue;
      let end = 24;
      for (let k = 0; k < 24; k++) if (u8[off + k] === 0) { end = k; break; }
      const name = dec.decode(u8.subarray(off, off + end)).trim();
      const startBlock = dv.getUint32(off + 24, true);
      const blockCount = dv.getUint32(off + 28, true);
      if (name) songs.push({ name, startBlock, blockCount });
    }
    return { readOnly: true, version, songs };
  }

  async function extractZipEntries(arrayBuffer) {
    const u8 = new Uint8Array(arrayBuffer);
    const dv = new DataView(arrayBuffer);
    let eocd = -1;
    const minOff = Math.max(0, u8.length - 65557);
    for (let i = u8.length - 22; i >= minOff; i--) {
      if (dv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
    }
    if (eocd < 0) throw new Error('Invalid ZIP archive');
    const totalEntries = dv.getUint16(eocd + 10, true);
    const cdOff = dv.getUint32(eocd + 16, true);
    if (totalEntries > ZIP_MAX_ENTRIES) throw new Error(`ZIP too many entries (${totalEntries} > ${ZIP_MAX_ENTRIES})`);
    const dec = new TextDecoder('utf-8', { fatal: false });
    const out = [];
    let totalBytes = 0;
    let off = cdOff;
    for (let i = 0; i < totalEntries; i++) {
      if (off + 46 > u8.length || dv.getUint32(off, true) !== 0x02014b50) throw new Error('Corrupt ZIP directory');
      const method = dv.getUint16(off + 10, true);
      const compSize = dv.getUint32(off + 20, true);
      const uncompSize = dv.getUint32(off + 24, true);
      const nameLen = dv.getUint16(off + 28, true);
      const extraLen = dv.getUint16(off + 30, true);
      const commentLen = dv.getUint16(off + 32, true);
      const lfhOff = dv.getUint32(off + 42, true);
      const name = dec.decode(u8.subarray(off + 46, off + 46 + nameLen));
      off += 46 + nameLen + extraLen + commentLen;
      if (name.endsWith('/') || name.includes('__MACOSX/')) continue;
      if (uncompSize > ZIP_MAX_ENTRY_BYTES || totalBytes + uncompSize > ZIP_MAX_TOTAL_BYTES) {
        throw new Error(`ZIP entry exceeds safety cap: ${name}`);
      }
      if (lfhOff + 30 > u8.length || dv.getUint32(lfhOff, true) !== 0x04034b50) throw new Error(`Corrupt ZIP header: ${name}`);
      const dStart = lfhOff + 30 + dv.getUint16(lfhOff + 26, true) + dv.getUint16(lfhOff + 28, true);
      const comp = u8.subarray(dStart, dStart + compSize);
      let data;
      if (method === 0) {
        data = comp.slice();
      } else if (method === 8 && typeof DecompressionStream !== 'undefined') {
        const ds = new DecompressionStream('deflate-raw');
        const w = ds.writable.getWriter();
        w.write(comp); w.close();
        const r = ds.readable.getReader();
        const parts = [];
        let got = 0;
        for (;;) {
          const { value, done } = await r.read();
          if (done) break;
          got += value.byteLength;
          if (got > ZIP_MAX_ENTRY_BYTES || totalBytes + got > ZIP_MAX_TOTAL_BYTES) throw new Error('ZIP decompression cap exceeded');
          parts.push(value);
        }
        data = new Uint8Array(got);
        let p = 0;
        for (const c of parts) { data.set(c, p); p += c.byteLength; }
      } else {
        throw new Error(`Unsupported ZIP method ${method}`);
      }
      totalBytes += data.byteLength;
      out.push({ name, data });
    }
    return out;
  }

  root.SP1Codecs = {
    SAMPLE_RATE_DEFAULT,
    R1_MAX_SONGS,
    R1_SB_BYTES,
    R1_SB_PRIMARY_LBA,
    R1_SB_BACKUP_LBA,
    R1_DATA_BASE_WIPED_LBA,
    R1_CODEC_IDS,
    R1_CODEC_NAMES,
    crc32Ieee,
    applyHeadroomDb,
    floatToInt16,
    encodeQoa: qoaEncode,
    encodeWav,
    encodeImaWav,
    encodeFlac,
    buildR1Superblock,
    validateR1Superblock,
    parseR1Superblock,
    parseStockAlbumSector0,
    parseWavHeader,
    decodeWavMultichannel,
    inspectPassthrough,
    parseSp1fCatalog,
    extractZipEntries
  };
})(typeof self !== 'undefined' ? self : window);
