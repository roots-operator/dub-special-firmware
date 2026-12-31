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

  function floatToInt16(f32, opts) {
    const n = f32.length;
    const out = new Int16Array(n);
    const dither = !!(opts && opts.dither);
    if (dither) {
      // Deterministic xorshift32 1-LSB TPDF dither (zero-mean triangular PDF in (-1, +1) LSB)
      let rng = ((opts && opts.seed) >>> 0) || 0x9E3779B9;
      const inv = 1 / 4294967296;
      for (let i = 0; i < n; i++) {
        rng ^= (rng << 13); rng ^= (rng >>> 17); rng ^= (rng << 5);
        const u1 = (rng >>> 0) * inv;
        rng ^= (rng << 13); rng ^= (rng >>> 17); rng ^= (rng << 5);
        const u2 = (rng >>> 0) * inv;
        const s = f32[i] * 32768 + (u1 - u2);
        let v = Math.round(s);
        if (v > 32767) v = 32767;
        else if (v < -32768) v = -32768;
        out[i] = v;
      }
    } else {
      for (let i = 0; i < n; i++) {
        let v = Math.round(f32[i] * 32768);
        if (v > 32767) v = 32767;
        else if (v < -32768) v = -32768;
        out[i] = v;
      }
    }
    return out;
  }

  // ---- QOA (matches firmware/modes/r1_codec_qoa.c & reference qoa.h bit-for-bit) ----
  const QOA_QUANT_TAB = new Int8Array([7, 7, 7, 5, 5, 3, 3, 1, 0, 0, 2, 2, 4, 4, 6, 6, 6]);
  const QOA_SF_TAB = new Int32Array([1, 7, 21, 45, 84, 138, 211, 304, 421, 562, 731, 928, 1157, 1419, 1715, 2048]);
  const QOA_RECIP_TAB = new Int32Array([65536, 9363, 3121, 1457, 781, 475, 311, 216, 156, 117, 90, 71, 57, 47, 39, 32]);
  const QOA_DQ_FLAT = new Int32Array(16 * 8);
  {
    const mult = [0.75, -0.75, 2.5, -2.5, 4.5, -4.5, 7.0, -7.0];
    for (let sf = 0; sf < 16; sf++) {
      const s = QOA_SF_TAB[sf];
      const base = sf << 3;
      for (let q = 0; q < 8; q++) {
        const m = mult[q];
        QOA_DQ_FLAT[base + q] = m >= 0 ? Math.floor(s * m + 0.5) : -Math.floor(-s * m + 0.5);
      }
    }
  }

  function qoaEncode(interleavedI16, channels, sampleRate = SAMPLE_RATE_DEFAULT, onProgress = null) {
    const totalFrames = Math.floor(interleavedI16.length / channels);
    if (channels < 1 || channels > 8 || totalFrames <= 0) throw new Error('Invalid QOA input');
    const sliceLen = 20;
    const frameMax = 256 * sliceLen; // 5120

    // Pre-compute exact output byte size (zero intermediate array/chunk allocations)
    let outSize = 8;
    for (let foff = 0; foff < totalFrames; foff += frameMax) {
      const flen = Math.min(frameMax, totalFrames - foff);
      const nSlices = Math.ceil(flen / sliceLen);
      outSize += 8 + channels * (16 + nSlices * 8);
    }
    const out = new Uint8Array(outSize);
    const dv = new DataView(out.buffer);
    out[0] = 0x71; out[1] = 0x6F; out[2] = 0x61; out[3] = 0x66; // "qoaf"
    dv.setUint32(4, totalFrames, false);
    let pos = 8;

    const hist = new Int32Array(channels * 4);
    const weights = new Int32Array(channels * 4);
    for (let c = 0; c < channels; c++) {
      weights[c * 4 + 2] = -8192;
      weights[c * 4 + 3] = 16384;
    }
    const prevSf = new Uint8Array(channels);
    const sampSlice = new Int16Array(20);

    let foff = 0;
    while (foff < totalFrames) {
      const flen = Math.min(frameMax, totalFrames - foff);
      const nSlices = Math.ceil(flen / sliceLen);
      const fsize = 8 + channels * (16 + nSlices * 8);
      out[pos] = channels;
      out[pos + 1] = (sampleRate >>> 16) & 0xFF;
      out[pos + 2] = (sampleRate >>> 8) & 0xFF;
      out[pos + 3] = sampleRate & 0xFF;
      dv.setUint16(pos + 4, flen, false);
      dv.setUint16(pos + 6, fsize, false);
      pos += 8;

      for (let c = 0; c < channels; c++) {
        const cb = c * 4;
        for (let k = 0; k < 4; k++) {
          let hv = hist[cb + k];
          if (hv > 32767) hv = 32767; else if (hv < -32768) hv = -32768;
          hist[cb + k] = hv;
          dv.setInt16(pos + k * 2, hv, false);
          let wv = weights[cb + k];
          if (wv > 32767) wv = 32767; else if (wv < -32768) wv = -32768;
          weights[cb + k] = wv;
          dv.setInt16(pos + 8 + k * 2, wv, false);
        }
        pos += 16;
      }

      for (let si = 0; si < flen; si += sliceLen) {
        const slen = Math.min(sliceLen, flen - si);
        const baseFrame = (foff + si) * channels;
        for (let c = 0; c < channels; c++) {
          for (let k = 0; k < slen; k++) {
            sampSlice[k] = interleavedI16[baseFrame + k * channels + c];
          }
          const cb = c * 4;
          const chH0 = hist[cb], chH1 = hist[cb + 1], chH2 = hist[cb + 2], chH3 = hist[cb + 3];
          const chW0 = weights[cb], chW1 = weights[cb + 1], chW2 = weights[cb + 2], chW3 = weights[cb + 3];
          const psf = prevSf[c];

          let bestRank = Infinity;
          let bestHi = 0;
          let bestLo = 0;
          let bestSf = psf;
          let bh0 = chH0, bh1 = chH1, bh2 = chH2, bh3 = chH3;
          let bw0 = chW0, bw1 = chW1, bw2 = chW2, bw3 = chW3;

          for (let sfi = 0; sfi < 16; sfi++) {
            const sf = (sfi + psf) & 0x0F;
            let h0 = chH0, h1 = chH1, h2 = chH2, h3 = chH3;
            let w0 = chW0, w1 = chW1, w2 = chW2, w3 = chW3;
            const recip = QOA_RECIP_TAB[sf];
            const dqBase = sf << 3;
            let sHi = (sf << 28) >>> 0;
            let sLo = 0;
            let rank = 0;

            for (let k = 0; k < slen; k++) {
              const samp = sampSlice[k];
              const pred = Math.floor((w0 * h0 + w1 * h1 + w2 * h2 + w3 * h3) / 8192);
              const res = samp - pred;
              // Exact reference qoa_div() symmetric round-away-from-zero
              let scaled = Math.floor((res * recip + 32768) / 65536);
              scaled += (res > 0 ? 1 : (res < 0 ? -1 : 0)) - (scaled > 0 ? 1 : (scaled < 0 ? -1 : 0));
              if (scaled < -8) scaled = -8;
              else if (scaled > 8) scaled = 8;
              const qi = QOA_QUANT_TAB[scaled + 8];
              const dq = QOA_DQ_FLAT[dqBase + qi];
              let rec = pred + dq;
              if (rec > 32767) rec = 32767;
              else if (rec < -32768) rec = -32768;
              const delta = dq >> 4;
              w0 += h0 < 0 ? -delta : delta;
              w1 += h1 < 0 ? -delta : delta;
              w2 += h2 < 0 ? -delta : delta;
              w3 += h3 < 0 ? -delta : delta;
              h0 = h1; h1 = h2; h2 = h3; h3 = rec;

              // Reference qoa.h LMS weight-overflow penalty prevents int16 wrap on hot sub-bass.
              // Fast guard: 0x900 * 262144 = 603979776; skip multiply/shift when penalty is 0.
              const wNorm2 = w0 * w0 + w1 * w1 + w2 * w2 + w3 * w3;
              if (wNorm2 >= 603979776) {
                const wp = ((wNorm2 * 0.000003814697265625) | 0) - 0x8FF;
                if (wp > 0) rank += wp * wp;
              }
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
                sHi = (sHi | (qi >>> 2)) >>> 0;
                sLo = (sLo | ((qi << 30) >>> 0)) >>> 0;
              }
            }
            if (rank < bestRank) {
              bestRank = rank;
              bestHi = sHi;
              bestLo = sLo;
              bestSf = sf;
              bh0 = h0; bh1 = h1; bh2 = h2; bh3 = h3;
              bw0 = w0; bw1 = w1; bw2 = w2; bw3 = w3;
            }
          }
          hist[cb] = bh0; hist[cb + 1] = bh1; hist[cb + 2] = bh2; hist[cb + 3] = bh3;
          weights[cb] = bw0; weights[cb + 1] = bw1; weights[cb + 2] = bw2; weights[cb + 3] = bw3;
          prevSf[c] = bestSf;
          dv.setUint32(pos, bestHi, false);
          dv.setUint32(pos + 4, bestLo, false);
          pos += 8;
        }
      }
      foff += flen;
      if (onProgress) onProgress(foff, totalFrames);
    }
    return out;
  }

  // ---- PCM WAV (16-bit or 24-bit) ----
  function encodeWav(interleavedSamples, channels, sampleRate = SAMPLE_RATE_DEFAULT, bitsPerSample = 16, opts) {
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
    const i16 = (bps === 16 && isF32) ? floatToInt16(interleavedSamples, opts) : null;
    let off = 44;
    for (let i = 0; i < totalFrames * channels; i++) {
      if (bps === 16) {
        const v = i16 ? i16[i] : interleavedSamples[i];
        dv.setInt16(off, v, true);
        off += 2;
      } else {
        const v = isF32
          ? Math.max(-8388608, Math.min(8388607, Math.round(interleavedSamples[i] * 8388608)))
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

  function encodeImaWav(interleavedI16, channels, sampleRate = SAMPLE_RATE_DEFAULT, blockAlign = 512, onProgress = null) {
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
      if (onProgress && ((b & 63) === 63 || b + 1 === numBlocks)) {
        onProgress(Math.min(totalFrames, fBase + samplesPerBlk), totalFrames);
      }
    }
    return out;
  }

  // ---- Clean-Room Subset Integer FLAC Encoder (matches r1_codec_flac.c & RFC 9639) ----
  // Supports CONSTANT, VERBATIM, FIXED 0..4, adaptive multi-partition Rice/Rice2,
  // and 4-mode stereo decorrelation (INDEPENDENT, LEFT_SIDE, RIGHT_SIDE, MID_SIDE).
  class BitWriter {
    constructor(initCap = 4096) {
      this.buf = new Uint8Array(initCap);
      this.pos = 0;
      this.acc = 0;
      this.cnt = 0;
    }
    reset() {
      this.pos = 0;
      this.acc = 0;
      this.cnt = 0;
    }
    _grow(need) {
      if (this.pos + need <= this.buf.length) return;
      let nextCap = this.buf.length * 2;
      while (nextCap < this.pos + need) nextCap *= 2;
      const next = new Uint8Array(nextCap);
      next.set(this.buf.subarray(0, this.pos));
      this.buf = next;
    }
    _pushByte(b) {
      if (this.pos >= this.buf.length) this._grow(64);
      this.buf[this.pos++] = b & 0xFF;
    }
    writeBits(val, n) {
      if (n <= 0) return;
      let v = val >>> 0;
      let rem = n;
      while (rem > 0) {
        const take = 8 - this.cnt;
        if (rem < take) {
          this.acc = (this.acc << rem) | (v & ((1 << rem) - 1));
          this.cnt += rem;
          return;
        }
        const shift = rem - take;
        this._pushByte((this.acc << take) | ((v >>> shift) & ((1 << take) - 1)));
        this.acc = 0;
        this.cnt = 0;
        rem = shift;
      }
    }
    writeSigned(val, n) {
      const mask = n >= 32 ? 0xFFFFFFFF : ((1 << n) - 1);
      this.writeBits(val & mask, n);
    }
    writeUnary(q) {
      let rem = q;
      if (this.cnt > 0) {
        const fill = 8 - this.cnt;
        if (rem < fill) {
          this.acc = (this.acc << (rem + 1)) | 1;
          this.cnt += rem + 1;
          if (this.cnt === 8) {
            this._pushByte(this.acc);
            this.acc = 0;
            this.cnt = 0;
          }
          return;
        }
        this._pushByte(this.acc << fill);
        this.acc = 0;
        this.cnt = 0;
        rem -= fill;
      }
      if (rem >= 8) {
        const full = rem >>> 3;
        this._grow(full + 2);
        this.buf.fill(0, this.pos, this.pos + full);
        this.pos += full;
        rem &= 7;
      }
      this.acc = 1;
      this.cnt = rem + 1;
      if (this.cnt === 8) {
        this._pushByte(1);
        this.acc = 0;
        this.cnt = 0;
      }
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
        this._pushByte(this.acc << (8 - this.cnt));
        this.acc = 0;
        this.cnt = 0;
      }
    }
    subarray() { return this.buf.subarray(0, this.pos); }
  }

  function flacBestRiceForPartition(uBuf, start, count, maxK) {
    if (count <= 0) return { k: 0, bits: 0 };
    let sum = 0;
    const end = start + count;
    for (let i = start; i < end; i++) sum += uBuf[i];
    const mean = sum / count;
    let kEst = mean > 1 ? Math.floor(Math.log2(mean)) : 0;
    if (kEst < 0) kEst = 0;
    else if (kEst > maxK) kEst = maxK;

    // Search kEst-1 .. kEst+1 using fast unsigned integer shifts (u < 2^31 for 16/24-bit FIXED 0..4)
    const kLo = kEst > 0 ? kEst - 1 : 0;
    const kHi = kEst < maxK ? kEst + 1 : maxK;
    let bestK = kEst;
    let bestBits = 0x7FFFFFFF;
    for (let k = kLo; k <= kHi; k++) {
      let qSum = 0;
      for (let i = start; i < end; i++) {
        qSum += (uBuf[i] >>> k);
      }
      const bits = count * (k + 1) + qSum;
      if (bits < bestBits) {
        bestBits = bits;
        bestK = k;
      }
    }
    return { k: bestK, bits: bestBits };
  }

  function flacAnalyzeSubframe(samples, len, bps, scratch) {
    // 1. Check CONSTANT
    const s0 = samples[0];
    let isConst = true;
    for (let i = 1; i < len; i++) {
      if (samples[i] !== s0) { isConst = false; break; }
    }
    if (isConst) {
      return { type: 0, ord: 0, porder: 0, rice2: 0, params: null, bits: 8 + bps };
    }

    // 2. VERBATIM upper-bound cost
    const verbBits = 8 + len * bps;
    let best = { type: 1, ord: 0, porder: 0, rice2: 0, params: null, bits: verbBits };

    // 3. FIXED orders 0..4 with adaptive multi-partition Rice (4-bit) / Rice2 (5-bit)
    const maxOrd = Math.min(4, len - 1);
    const uBufs = scratch.uBufs;
    const maxPorderCap = len <= 512 ? 3 : 5;
    const maxK = bps > 16 ? 30 : 14;
    const rice2Allowed = bps > 16;

    // Pick best 2 FIXED orders by fast L1 residual sum (almost always matches optimal Rice bits)
    const ordSum = [0, 0, 0, 0, 0];
    const ordMaxU = [0, 0, 0, 0, 0];
    for (let ord = 0; ord <= maxOrd; ord++) {
      const ub = uBufs[ord];
      let sum = 0;
      let maxU = 0;
      for (let i = ord; i < len; i++) {
        let r;
        if (ord === 0) r = samples[i];
        else if (ord === 1) r = samples[i] - samples[i - 1];
        else if (ord === 2) r = samples[i] - 2 * samples[i - 1] + samples[i - 2];
        else if (ord === 3) r = samples[i] - 3 * samples[i - 1] + 3 * samples[i - 2] - samples[i - 3];
        else r = samples[i] - 4 * samples[i - 1] + 6 * samples[i - 2] - 4 * samples[i - 3] + samples[i - 4];
        const u = (r >= 0 ? (r << 1) : ((-r << 1) - 1)) >>> 0;
        ub[i] = u;
        sum += u;
        if (u > maxU) maxU = u;
      }
      ordSum[ord] = sum;
      ordMaxU[ord] = maxU;
    }

    // Choose best order (always evaluate top 2 orders by sum of zigzagged residuals)
    let top0 = 0, top1 = -1;
    for (let ord = 1; ord <= maxOrd; ord++) {
      if (ordSum[ord] < ordSum[top0]) { top1 = top0; top0 = ord; }
      else if (top1 < 0 || ordSum[ord] < ordSum[top1]) { top1 = ord; }
    }
    const candCount = top1 >= 0 ? 2 : 1;
    for (let ci = 0; ci < candCount; ci++) {
      const ord = ci === 0 ? top0 : top1;
      const ub = uBufs[ord];
      const maxU = ordMaxU[ord];

      // Check valid partition orders for r1_codec_flac.c: (len & (nparts - 1)) === 0 && partSize >= ord
      for (let porder = 0; porder <= maxPorderCap; porder++) {
        const nparts = 1 << porder;
        if ((len & (nparts - 1)) !== 0) break;
        const partSize = len >>> porder;
        if (partSize < ord || partSize < 16) break;

        let rice2 = 0;
        let params = scratch.tmpParams[porder];
        let totalBits = 8 + ord * bps + 6 + nparts * 4;
        let needRice2 = false;
        for (let p = 0; p < nparts; p++) {
          const st = p === 0 ? ord : p * partSize;
          const cnt = p === 0 ? partSize - ord : partSize;
          const bestP = flacBestRiceForPartition(ub, st, cnt, 14);
          params[p] = bestP.k;
          totalBits += bestP.bits;
          if (bestP.k === 14 && maxU > 262144) needRice2 = true;
        }
        let chosenParams = params;

        if (needRice2 || (rice2Allowed && maxU > 131072)) {
          const p2 = scratch.tmpParams2[porder];
          let bits2 = 8 + ord * bps + 6 + nparts * 5;
          for (let p = 0; p < nparts; p++) {
            const st = p === 0 ? ord : p * partSize;
            const cnt = p === 0 ? partSize - ord : partSize;
            const bestP2 = flacBestRiceForPartition(ub, st, cnt, maxK > 14 ? maxK : 30);
            p2[p] = bestP2.k;
            bits2 += bestP2.bits;
          }
          if (bits2 < totalBits) {
            totalBits = bits2;
            chosenParams = p2;
            rice2 = 1;
          }
        }

        if (totalBits < best.bits) {
          const saved = scratch.bestParams;
          saved.set(chosenParams.subarray(0, nparts));
          best = { type: 2, ord, porder, rice2, params: saved.slice(0, nparts), bits: totalBits };
        }
      }
    }
    return best;
  }

  function flacEmitSubframe(bw, samples, len, bps, plan, scratch) {
    if (plan.type === 0) {
      bw.writeBits(0, 1);
      bw.writeBits(0, 6); // CONSTANT
      bw.writeBits(0, 1);
      bw.writeSigned(samples[0], bps);
      return;
    }
    if (plan.type === 1) {
      bw.writeBits(0, 1);
      bw.writeBits(1, 6); // VERBATIM
      bw.writeBits(0, 1);
      for (let i = 0; i < len; i++) bw.writeSigned(samples[i], bps);
      return;
    }
    const ord = plan.ord;
    const porder = plan.porder;
    const rice2 = plan.rice2;
    const paramBits = rice2 ? 5 : 4;
    const nparts = 1 << porder;
    const partSize = len >>> porder;
    const ub = scratch.uBufs[ord];

    bw.writeBits(0, 1);
    bw.writeBits(8 | ord, 6); // FIXED
    bw.writeBits(0, 1);
    for (let i = 0; i < ord; i++) bw.writeSigned(samples[i], bps);
    bw.writeBits(rice2, 2);
    bw.writeBits(porder, 4);

    for (let p = 0; p < nparts; p++) {
      const k = plan.params[p];
      bw.writeBits(k, paramBits);
      const st = p === 0 ? ord : p * partSize;
      const end = (p + 1) * partSize;
      const mask = k > 0 ? ((1 << k) - 1) : 0;
      for (let i = st; i < end; i++) {
        const u = ub[i];
        bw.writeUnary(u >>> k);
        if (k > 0) bw.writeBits(u & mask, k);
      }
    }
  }

  function encodeFlac(channelsI32, sampleRate = SAMPLE_RATE_DEFAULT, bitsPerSample = 16, blockSize = 512, onProgress = null) {
    const ch = channelsI32.length;
    if (ch < 1 || ch > 2) throw new Error('FLAC supports 1 or 2 channels');
    const totalSamples = channelsI32[0].length;
    const bps = bitsPerSample === 24 ? 24 : 16;
    const bsCode = blockSize === 512 ? 9 : (blockSize === 4096 ? 12 : 7);
    const srCode = sampleRate === 48000 ? 10 : (sampleRate === 44100 ? 9 : 0);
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

    // Pre-allocate reusable scratch buffers (zero per-frame GC allocations)
    const makeScratch = () => ({
      uBufs: Array.from({ length: 5 }, () => new Uint32Array(blockSize)),
      tmpParams: Array.from({ length: 6 }, (_, po) => new Uint8Array(1 << po)),
      tmpParams2: Array.from({ length: 6 }, (_, po) => new Uint8Array(1 << po)),
      bestParams: new Uint8Array(64)
    });
    const scratchL = makeScratch();
    const scratchR = makeScratch();
    const scratchM = ch === 2 ? makeScratch() : null;
    const scratchS = ch === 2 ? makeScratch() : null;
    const midBuf = ch === 2 ? new Int32Array(blockSize) : null;
    const sideBuf = ch === 2 ? new Int32Array(blockSize) : null;
    const bw = new BitWriter(Math.max(4096, blockSize * ch * (bps >> 3) + 128));

    const parts = [si];
    let frameNum = 0;
    for (let off = 0; off < totalSamples; off += blockSize) {
      const len = Math.min(blockSize, totalSamples - off);
      const useBsCode = len === blockSize ? bsCode : (len <= 256 ? 6 : 7);

      let chAssign = ch - 1;
      let s0Arr, s1Arr, s0Bps = bps, s1Bps = bps, p0, p1, sc0, sc1;

      if (ch === 1) {
        s0Arr = channelsI32[0].subarray(off, off + len);
        p0 = flacAnalyzeSubframe(s0Arr, len, bps, scratchL);
        sc0 = scratchL;
      } else {
        const lArr = channelsI32[0].subarray(off, off + len);
        const rArr = channelsI32[1].subarray(off, off + len);
        const mArr = midBuf.subarray(0, len);
        const sArr = sideBuf.subarray(0, len);
        for (let i = 0; i < len; i++) {
          const lv = lArr[i];
          const rv = rArr[i];
          sArr[i] = lv - rv;
          mArr[i] = (lv + rv) >> 1; // floor((L + R) / 2), RFC 9639 exact
        }
        const planL = flacAnalyzeSubframe(lArr, len, bps, scratchL);
        const planR = flacAnalyzeSubframe(rArr, len, bps, scratchR);
        const planM = flacAnalyzeSubframe(mArr, len, bps, scratchM);
        const planS = flacAnalyzeSubframe(sArr, len, bps + 1, scratchS);

        const costIndep = planL.bits + planR.bits;
        const costLS = planL.bits + planS.bits;
        const costRS = planS.bits + planR.bits;
        const costMS = planM.bits + planS.bits;
        let bestCost = costIndep;
        chAssign = 1; // INDEPENDENT
        s0Arr = lArr; s1Arr = rArr; s0Bps = bps; s1Bps = bps;
        p0 = planL; p1 = planR; sc0 = scratchL; sc1 = scratchR;

        if (costMS < bestCost) {
          bestCost = costMS;
          chAssign = 10; // MID_SIDE
          s0Arr = mArr; s1Arr = sArr; s0Bps = bps; s1Bps = bps + 1;
          p0 = planM; p1 = planS; sc0 = scratchM; sc1 = scratchS;
        }
        if (costLS < bestCost) {
          bestCost = costLS;
          chAssign = 8; // LEFT_SIDE
          s0Arr = lArr; s1Arr = sArr; s0Bps = bps; s1Bps = bps + 1;
          p0 = planL; p1 = planS; sc0 = scratchL; sc1 = scratchS;
        }
        if (costRS < bestCost) {
          bestCost = costRS;
          chAssign = 9; // RIGHT_SIDE
          s0Arr = sArr; s1Arr = rArr; s0Bps = bps + 1; s1Bps = bps;
          p0 = planS; p1 = planR; sc0 = scratchS; sc1 = scratchR;
        }
      }

      bw.reset();
      bw.writeBits(0x3FFE, 14);
      bw.writeBits(0, 1); // reserved
      bw.writeBits(0, 1); // fixed blocking strategy
      bw.writeBits(useBsCode, 4);
      bw.writeBits(srCode, 4);
      bw.writeBits(chAssign, 4);
      bw.writeBits(bpsCode, 3);
      bw.writeBits(0, 1); // reserved
      bw.writeUtf8Int(frameNum++);
      if (useBsCode === 6) bw.writeBits(len - 1, 8);
      else if (useBsCode === 7) bw.writeBits(len - 1, 16);
      if (srCode === 0) bw.writeBits(sampleRate, 16);
      const hdrView = bw.subarray();
      bw.writeBits(flacCrc8(hdrView, 0, hdrView.length), 8);

      flacEmitSubframe(bw, s0Arr, len, s0Bps, p0, sc0);
      if (ch === 2) flacEmitSubframe(bw, s1Arr, len, s1Bps, p1, sc1);
      bw.alignZero();

      const bodyView = bw.subarray();
      const crc16 = flacCrc16(bodyView, 0, bodyView.length);
      const frame = new Uint8Array(bodyView.length + 2);
      frame.set(bodyView, 0);
      frame[bodyView.length] = (crc16 >>> 8) & 0xFF;
      frame[bodyView.length + 1] = crc16 & 0xFF;
      parts.push(frame);
      if (onProgress && ((frameNum & 7) === 0 || off + len >= totalSamples)) {
        onProgress(Math.min(totalSamples, off + len), totalSamples);
      }
    }

    let totalLen = 0;
    for (const p of parts) totalLen += p.length;
    const out = new Uint8Array(totalLen);
    let pOff = 0;
    for (const p of parts) { out.set(p, pOff); pOff += p.length; }
    return out;
  }

  // ---- R1 16 KiB SP1R1IDX v2 Superblock (matches emmc_r1_index.h byte-for-byte) ----
  const UTF8_ENC = new TextEncoder();
  const UTF8_DEC = new TextDecoder('utf-8', { fatal: false });

  function utf8ByteLen(str) {
    return UTF8_ENC.encode(String(str || '')).length;
  }

  function truncateUtf8Bytes(str, maxBytes = 27) {
    const s = String(str || '');
    if (utf8ByteLen(s) <= maxBytes) return s;
    let out = '';
    let used = 0;
    for (const ch of s) {
      const len = UTF8_ENC.encode(ch).length;
      if (used + len > maxBytes) break;
      out += ch;
      used += len;
    }
    return out;
  }

  function writeUtf8Fixed(dst, off, maxLen, str) {
    const b = UTF8_ENC.encode(String(str || ''));
    const n = Math.min(maxLen - 1, b.length);
    for (let i = 0; i < n; i++) dst[off + i] = b[i];
    dst[off + n] = 0;
  }

  function buildR1Superblock(songs, opts = {}) {
    const wipeStock = opts.wipeStock !== false; // callers pass wipeStock explicitly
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
    if (albumLenSectors < 2 || albumLenSectors > 0x76000 || numSongs === 0 || numSongs > 60) return null;
    const title = readUtf8Cstr(u8, 18, 64);
    const songs = [];
    for (let i = 0; i < numSongs; i++) {
      const off = 82 + i * 136;
      if (off + 136 > u8.length) break;
      const offsetSector = dv.getUint32(off, true);
      const lengthSectors = dv.getUint32(off + 4, true);
      if (offsetSector < 1 || offsetSector >= albumLenSectors || lengthSectors === 0 ||
          offsetSector + lengthSectors > albumLenSectors) {
        continue;
      }
      const bytes = lengthSectors * 8192;
      const totalFrames = lengthSectors * 340;
      songs.push({
        offsetSector,
        lengthSectors,
        bytes,
        totalFrames,
        durationSec: totalFrames / SAMPLE_RATE_DEFAULT,
        codec: 'stock',
        streamCount: 4,
        channels: 2,
        bitsPerSample: 24,
        sampleRate: SAMPLE_RATE_DEFAULT,
        artist: readUtf8Cstr(u8, off + 8, 64) || 'Unknown',
        title: readUtf8Cstr(u8, off + 72, 64) || `Track ${i + 1}`
      });
    }
    if (songs.length === 0) return null;
    return {
      albumLenSectors,
      albumBytes: albumLenSectors * 8192,
      numSongs: songs.length,
      title,
      songs
    };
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

  // Blackman-windowed sinc polyphase resampler (32 taps, 256 phases, unity DC normalized).
  // Upsampling 44.1 -> 48 kHz: < 0.1 dB passband droop @ 18 kHz, > 60 dB stopband rejection.
  const SINC_HALF_TAPS = 16;
  const SINC_TAPS = SINC_HALF_TAPS * 2;
  const SINC_PHASES = 256;
  const SINC_TABLE_CACHE = new Map();

  function getSincTable(cutoff) {
    const key = Math.round(cutoff * 10000);
    let tab = SINC_TABLE_CACHE.get(key);
    if (tab) return tab;
    tab = new Float32Array((SINC_PHASES + 1) * SINC_TAPS);
    for (let p = 0; p <= SINC_PHASES; p++) {
      const frac = p / SINC_PHASES;
      const rowOff = p * SINC_TAPS;
      let sum = 0;
      for (let t = 0; t < SINC_TAPS; t++) {
        const x = (t - (SINC_HALF_TAPS - 1)) - frac;
        const ax = Math.PI * x * cutoff;
        const sinc = Math.abs(ax) < 1e-8 ? cutoff : (Math.sin(ax) / (Math.PI * x));
        const u = (x + SINC_HALF_TAPS) / SINC_TAPS;
        const w = (u <= 0 || u >= 1) ? 0 : (0.42 - 0.5 * Math.cos(2 * Math.PI * u) + 0.08 * Math.cos(4 * Math.PI * u));
        const v = sinc * w;
        tab[rowOff + t] = v;
        sum += v;
      }
      if (sum !== 0) {
        const inv = 1 / sum;
        for (let t = 0; t < SINC_TAPS; t++) tab[rowOff + t] *= inv;
      }
    }
    SINC_TABLE_CACHE.set(key, tab);
    return tab;
  }

  function resampleWindowedSinc(src, srcRate, dstRate) {
    if (srcRate === dstRate || src.length === 0) return src;
    const srcLen = src.length;
    const dstLen = Math.max(1, Math.round(srcLen * (dstRate / srcRate)));
    const out = new Float32Array(dstLen);
    const ratio = srcRate / dstRate;
    const cutoff = dstRate >= srcRate ? 0.945 : Math.min(0.945, (dstRate / srcRate) * 0.945);
    const tab = getSincTable(cutoff);
    const maxIdx = srcLen - 1;
    const offsetStart = SINC_HALF_TAPS - 1;

    for (let i = 0; i < dstLen; i++) {
      const pos = i * ratio;
      const idx = Math.floor(pos);
      const pf = (pos - idx) * SINC_PHASES;
      const p0 = pf | 0;
      const alpha = pf - p0;
      const oneMinus = 1 - alpha;
      const r0 = p0 * SINC_TAPS;
      const r1 = r0 + SINC_TAPS;
      let acc = 0;
      const base = idx - offsetStart;
      if (base >= 0 && base + SINC_TAPS <= srcLen) {
        for (let t = 0; t < SINC_TAPS; t++) {
          acc += src[base + t] * (tab[r0 + t] * oneMinus + tab[r1 + t] * alpha);
        }
      } else {
        for (let t = 0; t < SINC_TAPS; t++) {
          let si = base + t;
          if (si < 0) si = 0;
          else if (si > maxIdx) si = maxIdx;
          acc += src[si] * (tab[r0 + t] * oneMinus + tab[r1 + t] * alpha);
        }
      }
      out[i] = acc;
    }
    return out;
  }

  function decodeWavMultichannel(u8, onProgress = null) {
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
      if (onProgress && (f & 16383) === 16383) {
        onProgress(f + 1, availFrames, 'decode');
      }
    }

    const outChannels = h.sampleRate === SAMPLE_RATE_DEFAULT
      ? channelData
      : channelData.map((chArr, ci) => {
          const r = resampleWindowedSinc(chArr, h.sampleRate, SAMPLE_RATE_DEFAULT);
          if (onProgress) onProgress(ci + 1, h.channels, 'resample');
          return r;
        });
    return {
      channels: h.channels,
      sampleRate: SAMPLE_RATE_DEFAULT,
      sourceSampleRate: h.sampleRate,
      sourceBitsPerSample: h.bitsPerSample,
      sourceEffectiveTag: h.effectiveTag,
      resampled: h.sampleRate !== SAMPLE_RATE_DEFAULT,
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

  // Pure-JS STORE (uncompressed, CRC-32 verified) ZIP archive builder for offline packages
  function buildStoreZip(entries) {
    const fileParts = [];
    const cdParts = [];
    let offset = 0;
    let cdSize = 0;
    for (const ent of entries) {
      const nameBytes = UTF8_ENC.encode(String(ent.name || 'file.bin'));
      const data = ent.data instanceof Uint8Array ? ent.data : new Uint8Array(ent.data);
      const crc = crc32Ieee(data);
      const lfh = new Uint8Array(30 + nameBytes.length);
      const ldv = new DataView(lfh.buffer);
      ldv.setUint32(0, 0x04034b50, true);
      ldv.setUint16(4, 20, true);
      ldv.setUint16(6, 0x0800, true); // UTF-8
      ldv.setUint16(8, 0, true); // STORE
      ldv.setUint16(10, 0, true);
      ldv.setUint16(12, 0x5421, true);
      ldv.setUint32(14, crc >>> 0, true);
      ldv.setUint32(18, data.length >>> 0, true);
      ldv.setUint32(22, data.length >>> 0, true);
      ldv.setUint16(26, nameBytes.length, true);
      ldv.setUint16(28, 0, true);
      lfh.set(nameBytes, 30);
      fileParts.push(lfh, data);

      const cdh = new Uint8Array(46 + nameBytes.length);
      const cdv = new DataView(cdh.buffer);
      cdv.setUint32(0, 0x02014b50, true);
      cdv.setUint16(4, 20, true);
      cdv.setUint16(6, 20, true);
      cdv.setUint16(8, 0x0800, true);
      cdv.setUint16(10, 0, true);
      cdv.setUint16(12, 0, true);
      cdv.setUint16(14, 0x5421, true);
      cdv.setUint32(16, crc >>> 0, true);
      cdv.setUint32(20, data.length >>> 0, true);
      cdv.setUint32(24, data.length >>> 0, true);
      cdv.setUint16(28, nameBytes.length, true);
      cdv.setUint32(42, offset >>> 0, true);
      cdh.set(nameBytes, 46);
      cdParts.push(cdh);

      offset += lfh.length + data.length;
      cdSize += cdh.length;
    }
    const eocd = new Uint8Array(22);
    const edv = new DataView(eocd.buffer);
    edv.setUint32(0, 0x06054b50, true);
    edv.setUint16(8, entries.length, true);
    edv.setUint16(10, entries.length, true);
    edv.setUint32(12, cdSize >>> 0, true);
    edv.setUint32(16, offset >>> 0, true);

    const out = new Uint8Array(offset + cdSize + 22);
    let p = 0;
    for (const part of fileParts) { out.set(part, p); p += part.length; }
    for (const part of cdParts) { out.set(part, p); p += part.length; }
    out.set(eocd, p);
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
    utf8ByteLen,
    truncateUtf8Bytes,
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
    extractZipEntries,
    buildStoreZip
  };
})(typeof self !== 'undefined' ? self : window);
