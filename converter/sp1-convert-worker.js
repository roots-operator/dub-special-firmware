/*
 * (   (  ( dub+special )  )   ) — /convert Off-Thread Encoding Web Worker
 *
 * Loads fingerprinted `sp1-codecs.js` via init message (strict CSP 'self', zero eval).
 * Supports single-stream encoding, in-worker PCM WAV decode, and parallel 4-stem
 * split (so the main-thread worker pool encodes all 4 stems across CPU cores).
 *
 * SPDX-License-Identifier: MIT
 */
'use strict';

let codecsReady = false;

function makeThrottledProgress(id, stemIdx, stemCount, stage) {
  let lastMs = 0;
  return (done, total) => {
    const now = performance.now();
    if (done < total && now - lastMs < 90) return;
    lastMs = now;
    const pct = total > 0 ? Math.min(100, Math.round((done / total) * 100)) : 0;
    self.postMessage({ type: 'progress', id, stemIdx, stemCount, stage, pct, done, total });
  };
}

function encodeInterleaved(C, scaled, ch, sr, codec, isStem, ditherOpt, onProgress) {
  const totalFrames = Math.floor(scaled.length / ch);
  let bytes;
  let ext = codec;
  let blockParam = 0;
  if (codec === 'qoa') {
    bytes = C.encodeQoa(C.floatToInt16(scaled, ditherOpt), ch, sr, onProgress);
    ext = 'qoa';
  } else if (codec === 'wav') {
    bytes = C.encodeWav(scaled, ch, sr, 16, ditherOpt);
    ext = 'wav';
    if (onProgress) onProgress(totalFrames, totalFrames);
  } else if (codec === 'ima') {
    bytes = C.encodeImaWav(C.floatToInt16(scaled, ditherOpt), ch, sr, 512, onProgress);
    ext = 'ima.wav';
    blockParam = 512;
  } else if (codec === 'flac') {
    const bs = isStem ? 512 : 4096;
    const q16 = C.floatToInt16(scaled, ditherOpt);
    const chArrs = [];
    for (let c = 0; c < ch; c++) {
      const arr = new Int32Array(totalFrames);
      for (let i = 0; i < totalFrames; i++) arr[i] = q16[i * ch + c];
      chArrs.push(arr);
    }
    bytes = C.encodeFlac(chArrs, sr, 16, bs, onProgress);
    ext = 'flac';
    blockParam = bs;
  } else {
    throw new Error(`Unknown codec: ${codec}`);
  }
  return { bytes, ext, blockParam, totalFrames };
}

self.onmessage = async (ev) => {
  const m = ev.data || {};
  try {
    if (m.type === 'init') {
      if (!codecsReady) {
        const url = m.codecsUrl || './sp1-codecs.js';
        self.importScripts(url);
        codecsReady = true;
      }
      self.postMessage({ type: 'ready' });
      return;
    }

    if (!codecsReady || !self.SP1Codecs) throw new Error('Codecs worker not initialized');
    const C = self.SP1Codecs;

    if (m.type === 'decodeWavSplit') {
      const dec = C.decodeWavMultichannel(new Uint8Array(m.wavBuffer), (d, t, st) => {
        const pct = t > 0 ? Math.min(100, Math.round((d / t) * 100)) : 0;
        self.postMessage({ type: 'progress', id: m.id, stemIdx: 0, stemCount: 4, stage: st || 'decode', pct, done: d, total: t });
      });
      if (dec.channels !== 8 && dec.channels !== 4) {
        throw new Error(`Expected 4 or 8 channel stem WAV (got ${dec.channels})`);
      }
      const chPerStem = dec.channels === 8 ? 2 : 1;
      const totalFrames = dec.totalFrames;
      const shouldDither = dec.resampled || dec.sourceEffectiveTag !== 1 || dec.sourceBitsPerSample > 16;
      const stems = [];
      const transfers = [];
      for (let s = 0; s < 4; s++) {
        const inter = new Float32Array(totalFrames * chPerStem);
        if (chPerStem === 2) {
          const l = dec.channelData[s * 2];
          const r = dec.channelData[s * 2 + 1];
          for (let i = 0; i < totalFrames; i++) {
            inter[i * 2] = l[i];
            inter[i * 2 + 1] = r[i];
          }
        } else {
          inter.set(dec.channelData[s], 0);
        }
        stems.push(inter.buffer);
        transfers.push(inter.buffer);
      }
      self.postMessage({
        type: 'wavSplit',
        id: m.id,
        channels: chPerStem,
        sampleRate: dec.sampleRate,
        totalFrames,
        shouldDither,
        stems
      }, transfers);
      return;
    }

    if (m.type === 'encodeWavSingle') {
      const t0 = performance.now();
      const codec = m.codec || 'qoa';
      const headroomDb = Number(m.headroomDb) || 0;
      const dec = C.decodeWavMultichannel(new Uint8Array(m.wavBuffer), (d, t, st) => {
        const pct = t > 0 ? Math.min(100, Math.round((d / t) * 100)) : 0;
        self.postMessage({ type: 'progress', id: m.id, stemIdx: 0, stemCount: 1, stage: st || 'decode', pct, done: d, total: t });
      });
      const ch = Math.min(2, dec.channels);
      const totalFrames = dec.totalFrames;
      const inter = new Float32Array(totalFrames * ch);
      if (ch === 2) {
        const l = dec.channelData[0];
        const r = dec.channelData[1];
        for (let i = 0; i < totalFrames; i++) {
          inter[i * 2] = l[i];
          inter[i * 2 + 1] = r[i];
        }
      } else {
        inter.set(dec.channelData[0], 0);
      }
      const scaled = C.applyHeadroomDb(inter, headroomDb);
      const shouldDither = dec.resampled || dec.sourceEffectiveTag !== 1 || dec.sourceBitsPerSample > 16 || Math.abs(headroomDb) >= 1e-6;
      const res = encodeInterleaved(
        C, scaled, ch, dec.sampleRate, codec, !!m.isStem, { dither: shouldDither },
        makeThrottledProgress(m.id, 0, 1, 'encode')
      );
      const elapsedMs = Math.max(0.1, performance.now() - t0);
      self.postMessage({
        type: 'encoded',
        id: m.id,
        codec,
        ext: res.ext,
        channels: ch,
        sampleRate: dec.sampleRate,
        totalFrames: res.totalFrames,
        blockParam: res.blockParam,
        elapsedMs,
        buffer: res.bytes.buffer
      }, [res.bytes.buffer]);
      return;
    }

    if (m.type === 'encodeWavMulti') {
      const t0 = performance.now();
      const codec = m.codec || 'qoa';
      const headroomDb = Number(m.headroomDb) || 0;
      const dec = C.decodeWavMultichannel(new Uint8Array(m.wavBuffer));
      if (dec.channels !== 8 && dec.channels !== 4) {
        throw new Error(`Expected 4 or 8 channel stem WAV (got ${dec.channels})`);
      }
      const chPerStem = dec.channels === 8 ? 2 : 1;
      const sr = dec.sampleRate;
      const totalFrames = dec.totalFrames;
      const buffers = [];
      const transfers = [];
      let ext = codec;
      let blockParam = 0;
      const shouldDither = dec.resampled || dec.sourceEffectiveTag !== 1 || dec.sourceBitsPerSample > 16 || Math.abs(headroomDb) >= 1e-6;
      const ditherOpt = { dither: shouldDither };
      for (let s = 0; s < 4; s++) {
        const inter = new Float32Array(totalFrames * chPerStem);
        if (chPerStem === 2) {
          const l = dec.channelData[s * 2];
          const r = dec.channelData[s * 2 + 1];
          for (let i = 0; i < totalFrames; i++) {
            inter[i * 2] = l[i];
            inter[i * 2 + 1] = r[i];
          }
        } else {
          inter.set(dec.channelData[s], 0);
        }
        const scaled = C.applyHeadroomDb(inter, headroomDb);
        const res = encodeInterleaved(
          C, scaled, chPerStem, sr, codec, true, ditherOpt,
          makeThrottledProgress(m.id, s, 4, 'encode')
        );
        ext = res.ext;
        blockParam = res.blockParam;
        buffers.push(res.bytes.buffer);
        transfers.push(res.bytes.buffer);
      }
      const elapsedMs = Math.max(0.1, performance.now() - t0);
      self.postMessage({
        type: 'encodedMulti',
        id: m.id,
        codec,
        ext,
        isStem: true,
        channels: chPerStem,
        sampleRate: sr,
        totalFrames,
        blockParam,
        elapsedMs,
        buffers
      }, transfers);
      return;
    }

    if (m.type === 'encode') {
      const t0 = performance.now();
      const codec = m.codec || 'qoa';
      const sr = m.sampleRate || 48000;
      const ch = m.channels || 2;
      const headroomDb = Number(m.headroomDb) || 0;
      const rawF32 = new Float32Array(m.samplesBuffer);
      const scaled = C.applyHeadroomDb(rawF32, headroomDb);
      const ditherOpt = { dither: m.dither !== undefined ? !!m.dither : true };
      const res = encodeInterleaved(
        C, scaled, ch, sr, codec, !!m.isStem, ditherOpt,
        makeThrottledProgress(m.id, m.stemIdx || 0, m.stemCount || 1, 'encode')
      );
      const elapsedMs = Math.max(0.1, performance.now() - t0);
      self.postMessage({
        type: 'encoded',
        id: m.id,
        codec,
        ext: res.ext,
        channels: ch,
        sampleRate: sr,
        totalFrames: res.totalFrames,
        blockParam: res.blockParam,
        elapsedMs,
        buffer: res.bytes.buffer
      }, [res.bytes.buffer]);
    }
  } catch (err) {
    self.postMessage({ type: 'error', id: m.id, message: String(err && err.message ? err.message : err) });
  }
};
