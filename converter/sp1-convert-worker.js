/*
 * (   (  ( dub+special )  )   ) — /convert Off-Thread Encoding Web Worker
 *
 * Loads fingerprinted `sp1-codecs.js` via init message (strict CSP 'self', zero eval).
 * SPDX-License-Identifier: MIT
 */
'use strict';

let codecsReady = false;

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

    if (m.type === 'encodeWavMulti') {
      if (!codecsReady || !self.SP1Codecs) throw new Error('Codecs worker not initialized');
      const C = self.SP1Codecs;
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
        let bytes;
        if (codec === 'qoa') {
          bytes = C.encodeQoa(C.floatToInt16(scaled, ditherOpt), chPerStem, sr);
          ext = 'qoa';
        } else if (codec === 'wav') {
          bytes = C.encodeWav(scaled, chPerStem, sr, 16, ditherOpt);
          ext = 'wav';
        } else if (codec === 'ima') {
          bytes = C.encodeImaWav(C.floatToInt16(scaled, ditherOpt), chPerStem, sr, 512);
          ext = 'ima.wav';
          blockParam = 512;
        } else if (codec === 'flac') {
          const bs = 512;
          const q16 = C.floatToInt16(scaled, ditherOpt);
          const chArrs = [];
          for (let c = 0; c < chPerStem; c++) {
            const arr = new Int32Array(totalFrames);
            for (let i = 0; i < totalFrames; i++) arr[i] = q16[i * chPerStem + c];
            chArrs.push(arr);
          }
          bytes = C.encodeFlac(chArrs, sr, 16, bs);
          ext = 'flac';
          blockParam = bs;
        } else {
          throw new Error(`Unknown codec: ${codec}`);
        }
        buffers.push(bytes.buffer);
        transfers.push(bytes.buffer);
      }

      self.postMessage(
        {
          type: 'encodedMulti',
          id: m.id,
          codec,
          ext,
          isStem: true,
          channels: chPerStem,
          sampleRate: sr,
          totalFrames,
          blockParam,
          buffers
        },
        transfers
      );
      return;
    }

    if (m.type === 'encode') {
      if (!codecsReady || !self.SP1Codecs) throw new Error('Codecs worker not initialized');
      const C = self.SP1Codecs;
      const codec = m.codec || 'qoa';
      const sr = m.sampleRate || 48000;
      const ch = m.channels || 2;
      const headroomDb = Number(m.headroomDb) || 0;
      const rawF32 = new Float32Array(m.samplesBuffer);
      const scaled = C.applyHeadroomDb(rawF32, headroomDb);
      const totalFrames = Math.floor(scaled.length / ch);
      let bytes;
      let ext;
      let blockParam = 0;

      const ditherOpt = { dither: m.dither !== undefined ? !!m.dither : true };
      if (codec === 'qoa') {
        bytes = C.encodeQoa(C.floatToInt16(scaled, ditherOpt), ch, sr);
        ext = 'qoa';
      } else if (codec === 'wav') {
        bytes = C.encodeWav(scaled, ch, sr, 16, ditherOpt);
        ext = 'wav';
      } else if (codec === 'ima') {
        bytes = C.encodeImaWav(C.floatToInt16(scaled, ditherOpt), ch, sr, 512);
        ext = 'ima.wav';
        blockParam = 512;
      } else if (codec === 'flac') {
        const bs = m.isStem ? 512 : 4096;
        const q16 = C.floatToInt16(scaled, ditherOpt);
        const chArrs = [];
        for (let c = 0; c < ch; c++) {
          const arr = new Int32Array(totalFrames);
          for (let i = 0; i < totalFrames; i++) arr[i] = q16[i * ch + c];
          chArrs.push(arr);
        }
        bytes = C.encodeFlac(chArrs, sr, 16, bs);
        ext = 'flac';
        blockParam = bs;
      } else {
        throw new Error(`Unknown codec: ${codec}`);
      }

      self.postMessage(
        {
          type: 'encoded',
          id: m.id,
          codec,
          ext,
          channels: ch,
          sampleRate: sr,
          totalFrames,
          blockParam,
          buffer: bytes.buffer
        },
        [bytes.buffer]
      );
    }
  } catch (err) {
    self.postMessage({ type: 'error', id: m.id, message: String(err && err.message ? err.message : err) });
  }
};
