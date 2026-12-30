/*
 * (   (  ( dub+special )  )   ) — Streaming Virtual eMMC Sector Worker for /emu
 *
 * Keeps working RAM < 4 MB by slicing raw SP-1 eMMC images or WAV files in
 * batched contiguous reads (1 slice per file per 32-sector batch) and transferring
 * packed 8 KB SP-1 sectors directly to the AudioWorklet over MessageChannel
 * (zero main-thread hops, zero copies).
 *
 * Supports 4 source formats:
 *   1. Raw SP-1 eMMC image (.img / .bin starting with "ALBUM_PRESENT")
 *   2. Multi-channel / stereo WAV files (2/4/6/8-ch, 16-bit or 24-bit PCM)
 *   3. 4-stem song subfolders (grouped by parent folder name)
 *   4. Pre-decoded stereo Int16 PCM tracks (from .mp3 / .flac / .m4a via AudioContext)
 *
 * SPDX-License-Identifier: MIT
 */
'use strict';

const SECTOR_SIZE = 8192;
const FRAMES_PER_SECTOR = 340;
const BLK_ORDER = [0, 2, 1, 3];
const MAX_SONGS = 32;

const enc = new TextEncoder();
let workletPort = null;
let state = {
  kind: 'empty', // 'empty' | 'raw' | 'album'
  rawFile: null,
  songs: [],
  albumLenSectors: 0,
  totalBlocks512: 0,
  served: 0,
  lastBatchEnd: 0,
  lastBatchStart: 0
};
let busy = false;
let pendingReq = null;

function wrLe32(buf, off, v) {
  buf[off] = v & 0xFF;
  buf[off + 1] = (v >>> 8) & 0xFF;
  buf[off + 2] = (v >>> 16) & 0xFF;
  buf[off + 3] = (v >>> 24) & 0xFF;
}

function writeCString(buf, off, maxLen, str) {
  const bytes = enc.encode(String(str || ''));
  const n = Math.min(maxLen - 1, bytes.length);
  for (let i = 0; i < n; i++) buf[off + i] = bytes[i];
  buf[off + n] = 0;
}

function parseArtistTitle(name) {
  const clean = String(name || 'Untitled').replace(/\.[^.]+$/, '').replace(/\(\s*\d+-track\s*\)/i, '').trim();
  const dash = clean.indexOf(' - ');
  if (dash > 0) {
    return { artist: clean.slice(0, dash).trim(), title: clean.slice(dash + 3).trim() };
  }
  return { artist: 'SP-1 Virtual', title: clean };
}

const ZIP_MAX_ENTRIES = 32;
const ZIP_MAX_ENTRY_BYTES = 64 * 1024 * 1024;
const ZIP_MAX_TOTAL_BYTES = 128 * 1024 * 1024;

async function extractZipSafe(zipFile) {
  const buf = await zipFile.arrayBuffer();
  const u8 = new Uint8Array(buf);
  const dv = new DataView(buf);
  // Find End of Central Directory (0x06054b50) within trailing 65,557 B
  let eocd = -1;
  const minOff = Math.max(0, u8.length - 65557);
  for (let i = u8.length - 22; i >= minOff; i--) {
    if (dv.getUint32(i, true) === 0x06054b50) { eocd = i; break; }
  }
  if (eocd < 0) throw new Error(`Invalid ZIP archive: ${zipFile.name}`);
  const totalEntries = dv.getUint16(eocd + 10, true);
  const cdOff = dv.getUint32(eocd + 16, true);
  if (totalEntries > ZIP_MAX_ENTRIES) {
    throw new Error(`ZIP too many entries (${totalEntries} > ${ZIP_MAX_ENTRIES})`);
  }
  const dec = new TextDecoder('utf-8', { fatal: false });
  const out = [];
  let totalUncomp = 0;
  let off = cdOff;
  for (let i = 0; i < totalEntries; i++) {
    if (off + 46 > u8.length || dv.getUint32(off, true) !== 0x02014b50) {
      throw new Error('Corrupt ZIP central directory');
    }
    const method = dv.getUint16(off + 10, true);
    const compSize = dv.getUint32(off + 20, true);
    const uncompSize = dv.getUint32(off + 24, true);
    const nameLen = dv.getUint16(off + 28, true);
    const extraLen = dv.getUint16(off + 30, true);
    const commentLen = dv.getUint16(off + 32, true);
    const lfhOff = dv.getUint32(off + 42, true);
    const rawName = dec.decode(u8.subarray(off + 46, off + 46 + nameLen));
    off += 46 + nameLen + extraLen + commentLen;
    if (rawName.endsWith('/') || rawName.includes('__MACOSX/')) continue;
    if (uncompSize > ZIP_MAX_ENTRY_BYTES || totalUncomp + uncompSize > ZIP_MAX_TOTAL_BYTES) {
      throw new Error(`ZIP entry exceeds safety cap: ${rawName}`);
    }
    if (lfhOff + 30 > u8.length || dv.getUint32(lfhOff, true) !== 0x04034b50) {
      throw new Error(`Corrupt ZIP local header: ${rawName}`);
    }
    const lfhNameLen = dv.getUint16(lfhOff + 26, true);
    const lfhExtraLen = dv.getUint16(lfhOff + 28, true);
    const dataStart = lfhOff + 30 + lfhNameLen + lfhExtraLen;
    const compSlice = u8.subarray(dataStart, dataStart + compSize);
    let plainBytes;
    if (method === 0) {
      plainBytes = compSlice.slice();
    } else if (method === 8) {
      if (typeof DecompressionStream === 'undefined') {
        throw new Error('Browser lacks DecompressionStream for deflated ZIP entries');
      }
      const ds = new DecompressionStream('deflate-raw');
      const writer = ds.writable.getWriter();
      writer.write(compSlice);
      writer.close();
      const reader = ds.readable.getReader();
      const chunks = [];
      let got = 0;
      for (;;) {
        const { value, done } = await reader.read();
        if (done) break;
        got += value.byteLength;
        if (got > ZIP_MAX_ENTRY_BYTES || totalUncomp + got > ZIP_MAX_TOTAL_BYTES) {
          throw new Error(`Decompressed ZIP entry exceeds cap: ${rawName}`);
        }
        chunks.push(value);
      }
      plainBytes = new Uint8Array(got);
      let pos = 0;
      for (const c of chunks) { plainBytes.set(c, pos); pos += c.byteLength; }
    } else {
      throw new Error(`Unsupported ZIP compression method ${method} for ${rawName}`);
    }
    totalUncomp += plainBytes.byteLength;
    const safeName = rawName.split('/').pop() || rawName;
    const f = new File([plainBytes], safeName, { type: 'application/octet-stream' });
    f._relPath = rawName.replace(/^\/+/, '');
    out.push(f);
  }
  return out;
}

async function parseWavMeta(file) {
  const headLen = Math.min(file.size, 65536);
  const ab = await file.slice(0, headLen).arrayBuffer();
  const dv = new DataView(ab);
  if (ab.byteLength < 44) return null;
  const tag = (o) => String.fromCharCode(dv.getUint8(o), dv.getUint8(o + 1), dv.getUint8(o + 2), dv.getUint8(o + 3));
  if (tag(0) !== 'RIFF' || tag(8) !== 'WAVE') return null;
  let off = 12;
  let channels = 0;
  let sr = 0;
  let bits = 0;
  let audioFmt = 0;
  let dataOff = 0;
  let dataSize = 0;
  while (off + 8 <= ab.byteLength) {
    const id = tag(off);
    const sz = dv.getUint32(off + 4, true);
    if (id === 'fmt ' && off + 24 <= ab.byteLength) {
      audioFmt = dv.getUint16(off + 8, true);
      channels = dv.getUint16(off + 10, true);
      sr = dv.getUint32(off + 12, true);
      bits = dv.getUint16(off + 22, true);
    } else if (id === 'data') {
      dataOff = off + 8;
      dataSize = sz;
      break;
    }
    off += 8 + sz + (sz & 1);
  }
  if (!dataOff || !channels || (bits !== 16 && bits !== 24) || (audioFmt !== 1 && audioFmt !== 0xFFFE)) {
    return null;
  }
  const sampwidth = bits >> 3;
  const frameBytes = channels * sampwidth;
  const usable = Math.min(dataSize, Math.max(0, file.size - dataOff));
  const totalFrames = Math.floor(usable / frameBytes);
  return { file, dataOff, totalFrames, channels, sampwidth, sr, frameBytes };
}

function buildHeaderSectorInto(out, dstOff, songs, albumLen) {
  const magic = enc.encode('ALBUM_PRESENT');
  out.set(magic, dstOff);
  wrLe32(out, dstOff + 13, albumLen);
  out[dstOff + 17] = Math.min(255, songs.length);
  writeCString(out, dstOff + 18, 64, 'SP-1 Virtual Stems');
  for (let i = 0; i < songs.length && i < MAX_SONGS; i++) {
    const off = dstOff + 82 + i * 136;
    if (off + 136 > dstOff + SECTOR_SIZE) break;
    wrLe32(out, off + 0, songs[i].offsetSector);
    wrLe32(out, off + 4, songs[i].lengthSectors);
    writeCString(out, off + 8, 64, songs[i].artist);
    writeCString(out, off + 72, 64, songs[i].title);
  }
}

function packAudioFrameSample(out, boff, st, l0, l1, l2, r0, r1, r2, peaks) {
  // SP-1 stock 24-bit byte order: [L_mid, L_msb, R_msb, L_lsb, R_lsb, R_mid]
  out[boff + st * 6 + 0] = l1;
  out[boff + st * 6 + 1] = l2;
  out[boff + st * 6 + 2] = r2;
  out[boff + st * 6 + 3] = l0;
  out[boff + st * 6 + 4] = r0;
  out[boff + st * 6 + 5] = r1;
  let ls = (l0 | (l1 << 8) | (l2 << 16));
  if (ls & 0x800000) ls |= ~0xFFFFFF;
  const al = ls < 0 ? -ls : ls;
  if (al > peaks[st]) peaks[st] = al;
}

function findSongForSector(sec8k) {
  for (let i = 0; i < state.songs.length; i++) {
    const s = state.songs[i];
    if (sec8k >= s.offsetSector && sec8k < s.offsetSector + s.lengthSectors) return s;
  }
  return null;
}

async function packBatch(startSec, count) {
  const actualCount = Math.min(count, Math.max(0, state.albumLenSectors - startSec));
  if (actualCount <= 0) return null;
  const out = new Uint8Array(actualCount * SECTOR_SIZE);

  if (state.kind === 'raw' && state.rawFile) {
    const startByte = startSec * SECTOR_SIZE;
    if (startByte < state.rawFile.size) {
      const endByte = Math.min(state.rawFile.size, startByte + actualCount * SECTOR_SIZE);
      const ab = await state.rawFile.slice(startByte, endByte).arrayBuffer();
      out.set(new Uint8Array(ab), 0);
    }
    return { startSec, count: actualCount, data: out };
  }

  if (state.kind !== 'album') return null;

  let i = 0;
  while (i < actualCount) {
    const sec8k = startSec + i;
    const dstOff = i * SECTOR_SIZE;

    if (sec8k === 0) {
      buildHeaderSectorInto(out, dstOff, state.songs, state.albumLenSectors);
      i++;
      continue;
    }
    if (sec8k === state.albumLenSectors - 1) {
      out.set(enc.encode('ALBUM_PRESENT'), dstOff + SECTOR_SIZE - 13);
      i++;
      continue;
    }

    const song = findSongForSector(sec8k);
    if (!song) {
      i++;
      continue;
    }

    // Batch contiguous sectors belonging to the same song (1 File.slice per file!)
    const songEnd = Math.min(startSec + actualCount, song.offsetSector + song.lengthSectors);
    const runLen = songEnd - sec8k;
    const firstFrame = (sec8k - song.offsetSector) * FRAMES_PER_SECTOR;
    const totalAvailFrames = Math.max(0, Math.min(runLen * FRAMES_PER_SECTOR, song.totalFrames - firstFrame));

    if (song.kind === 'wav') {
      const m = song.meta;
      const raw = totalAvailFrames > 0
        ? new Uint8Array(await m.file.slice(
            m.dataOff + firstFrame * m.frameBytes,
            m.dataOff + (firstFrame + totalAvailFrames) * m.frameBytes
          ).arrayBuffer())
        : null;
      const fb = m.frameBytes;
      const sw = m.sampwidth;
      const ch = m.channels;
      for (let sIdx = 0; sIdx < runLen; sIdx++) {
        const sOff = (i + sIdx) * SECTOR_SIZE;
        out[sOff + 2040] = 0xFF;
        out[sOff + 2041] = 0xFF;
        const peaks = [0, 0, 0, 0];
        const fBase = sIdx * FRAMES_PER_SECTOR;
        const fEnd = Math.max(0, Math.min(FRAMES_PER_SECTOR, totalAvailFrames - fBase));
        if (raw) {
          for (let f = 0; f < fEnd; f++) {
            const boff = sOff + 2048 * BLK_ORDER[f & 3] + 24 * (f >> 2);
            const base = (fBase + f) * fb;
            if (ch <= 2) {
              const sl = base;
              const sr = ch === 2 ? base + sw : base;
              const l0 = sw === 3 ? raw[sl] : 0;
              const l1 = sw === 3 ? raw[sl + 1] : raw[sl];
              const l2 = sw === 3 ? raw[sl + 2] : raw[sl + 1];
              const r0 = sw === 3 ? raw[sr] : 0;
              const r1 = sw === 3 ? raw[sr + 1] : raw[sr];
              const r2 = sw === 3 ? raw[sr + 2] : raw[sr + 1];
              packAudioFrameSample(out, boff, 0, l0, l1, l2, r0, r1, r2, peaks);
            } else {
              for (let st = 0; st < 4; st++) {
                const chL = st * 2;
                if (chL + 1 < ch) {
                  const sl = base + chL * sw;
                  const sr = sl + sw;
                  if (sw === 3) {
                    packAudioFrameSample(out, boff, st, raw[sl], raw[sl + 1], raw[sl + 2], raw[sr], raw[sr + 1], raw[sr + 2], peaks);
                  } else {
                    packAudioFrameSample(out, boff, st, 0, raw[sl], raw[sl + 1], 0, raw[sr], raw[sr + 1], peaks);
                  }
                }
              }
            }
          }
        }
        for (let st = 0; st < 4; st++) out[sOff + 2044 + st] = Math.min(255, peaks[st] >>> 15);
      }
    } else if (song.kind === 'stems4') {
      const slices = await Promise.all(song.stems.map(async (m) => {
        if (!m || firstFrame >= m.totalFrames) return null;
        const cnt = Math.min(totalAvailFrames, m.totalFrames - firstFrame);
        return new Uint8Array(await m.file.slice(
          m.dataOff + firstFrame * m.frameBytes,
          m.dataOff + (firstFrame + cnt) * m.frameBytes
        ).arrayBuffer());
      }));
      for (let sIdx = 0; sIdx < runLen; sIdx++) {
        const sOff = (i + sIdx) * SECTOR_SIZE;
        out[sOff + 2040] = 0xFF;
        out[sOff + 2041] = 0xFF;
        const peaks = [0, 0, 0, 0];
        const fBase = sIdx * FRAMES_PER_SECTOR;
        const fEnd = Math.max(0, Math.min(FRAMES_PER_SECTOR, totalAvailFrames - fBase));
        for (let f = 0; f < fEnd; f++) {
          const boff = sOff + 2048 * BLK_ORDER[f & 3] + 24 * (f >> 2);
          for (let st = 0; st < 4; st++) {
            const m = song.stems[st];
            const raw = slices[st];
            if (m && raw) {
              const sl = (fBase + f) * m.frameBytes;
              if (sl + m.frameBytes <= raw.length) {
                const sr = m.channels >= 2 ? sl + m.sampwidth : sl;
                if (m.sampwidth === 3) {
                  packAudioFrameSample(out, boff, st, raw[sl], raw[sl + 1], raw[sl + 2], raw[sr], raw[sr + 1], raw[sr + 2], peaks);
                } else {
                  packAudioFrameSample(out, boff, st, 0, raw[sl], raw[sl + 1], 0, raw[sr], raw[sr + 1], peaks);
                }
              }
            }
          }
        }
        for (let st = 0; st < 4; st++) out[sOff + 2044 + st] = Math.min(255, peaks[st] >>> 15);
      }
    } else if (song.kind === 'pcm16') {
      const pcm = song.pcm;
      for (let sIdx = 0; sIdx < runLen; sIdx++) {
        const sOff = (i + sIdx) * SECTOR_SIZE;
        out[sOff + 2040] = 0xFF;
        out[sOff + 2041] = 0xFF;
        const peaks = [0, 0, 0, 0];
        const fBase = sIdx * FRAMES_PER_SECTOR;
        const fEnd = Math.max(0, Math.min(FRAMES_PER_SECTOR, totalAvailFrames - fBase));
        for (let f = 0; f < fEnd; f++) {
          const idx = (firstFrame + fBase + f) * 2;
          const lv = pcm[idx] & 0xFFFF;
          const rv = pcm[idx + 1] & 0xFFFF;
          const boff = sOff + 2048 * BLK_ORDER[f & 3] + 24 * (f >> 2);
          packAudioFrameSample(out, boff, 0, 0, lv & 0xFF, (lv >>> 8) & 0xFF, 0, rv & 0xFF, (rv >>> 8) & 0xFF, peaks);
        }
        out[sOff + 2044] = Math.min(255, peaks[0] >>> 15);
      }
    }

    i += runLen;
  }

  return { startSec, count: actualCount, data: out };
}

function postBatch(batch) {
  if (!batch) return;
  state.served += batch.count;
  const target = workletPort || self;
  if (workletPort) {
    target.postMessage(
      { type: 'emmc_batch', startSec: batch.startSec, count: batch.count, data: batch.data },
      [batch.data.buffer]
    );
  } else {
    target.postMessage(
      { type: 'emmc_batch', startSec: batch.startSec, count: batch.count, data: batch.data },
      [batch.data.buffer]
    );
  }
}

async function handleNeed(sec, prefetch) {
  if (state.kind === 'empty') return;
  if (busy) {
    pendingReq = { sector: sec, prefetch };
    return;
  }
  busy = true;
  try {
    let req = { sector: sec, prefetch };
    while (req && state.kind !== 'empty') {
      const s = req.sector >>> 0;
      const n = Math.max(1, Math.min(64, req.prefetch || 32));
      const batch = await packBatch(s, n);
      if (batch) {
        state.lastBatchStart = batch.startSec;
        state.lastBatchEnd = batch.startSec + batch.count;
        postBatch(batch);
      }
      req = pendingReq;
      pendingReq = null;
    }
  } finally {
    busy = false;
  }
}

function bindWorkletPort(port) {
  workletPort = port;
  workletPort.onmessage = (ev) => {
    const m = ev.data || {};
    if (m.type === 'need') {
      handleNeed(m.sector >>> 0, m.prefetch || 32);
    }
  };
  if (state.kind !== 'empty') {
    // Re-seed initial 64 sectors + trailing marker directly to newly attached worklet
    (async () => {
      workletPort.postMessage({ type: 'emmc_init', totalBlocks512: state.totalBlocks512 });
      const head = await packBatch(0, 64);
      postBatch(head);
      if (state.albumLenSectors > 64) {
        const tail = await packBatch(state.albumLenSectors - 1, 1);
        postBatch(tail);
      }
    })();
  }
}

self.onmessage = async (ev) => {
  const m = ev.data || {};
  try {
    if (m.type === 'worklet_port' && m.port) {
      bindWorkletPort(m.port);
      return;
    }
    if (m.type === 'unmount') {
      pendingReq = null;
      state = { kind: 'empty', rawFile: null, songs: [], albumLenSectors: 0, totalBlocks512: 0, served: 0, lastBatchStart: 0, lastBatchEnd: 0 };
      self.postMessage({ type: 'unmounted' });
      return;
    }
    if (m.type === 'mount_files') {
      pendingReq = null;
      const files = m.files || [];
      const pcmTracks = m.pcmTracks || [];

      // 1. Check raw SP-1 eMMC image (.img / .bin starting with ALBUM_PRESENT)
      // 0. Expand .zip stem bundles safely (zip-bomb capped, 1 song at a time)
      const expandedFiles = [];
      for (const f of files) {
        if (/\.zip$/i.test(f.name)) {
          const zEntries = await extractZipSafe(f);
          for (const ze of zEntries) expandedFiles.push(ze);
        } else {
          expandedFiles.push(f);
        }
      }
      const workFiles = expandedFiles;

      // 1. Detect raw SP-1 eMMC images (Stock ALBUM_PRESENT, read-only SP1F, or R1 SP1R1IDX)
      for (const f of workFiles) {
        if (/\.(img|bin)$/i.test(f.name) && f.size >= SECTOR_SIZE * 2) {
          const magic13 = new TextDecoder().decode(await f.slice(0, 13).arrayBuffer());
          const magic4 = magic13.slice(0, 4);
          let hasR1 = magic13.slice(0, 8) === 'SP1R1IDX';
          const r1Off = 0x75F00 * SECTOR_SIZE;
          if (!hasR1 && f.size >= r1Off + 8) {
            const r1m = new TextDecoder().decode(await f.slice(r1Off, r1Off + 8).arrayBuffer());
            hasR1 = (r1m === 'SP1R1IDX');
          }
          if (magic13 === 'ALBUM_PRESENT' || magic4 === 'SP1F' || hasR1) {
            const albumLenSectors = Math.floor(f.size / SECTOR_SIZE);
            const format = magic4 === 'SP1F'
              ? 'Community SP1F Image (read-only)'
              : (hasR1 && magic13 !== 'ALBUM_PRESENT' ? 'R1 Multi-Format eMMC Image' : 'Raw SP-1 eMMC Image');
            const label = magic4 === 'SP1F' ? 'SP1F (read-only)' : (hasR1 ? 'SP1R1IDX' : 'Raw eMMC');
            state = {
              kind: 'raw',
              rawFile: f,
              songs: [{ artist: label, title: f.name, offsetSector: 1, lengthSectors: albumLenSectors - 2 }],
              albumLenSectors,
              totalBlocks512: albumLenSectors * 16,
              served: 0,
              lastBatchStart: 0,
              lastBatchEnd: 0
            };
            if (workletPort) workletPort.postMessage({ type: 'emmc_init', totalBlocks512: state.totalBlocks512 });
            self.postMessage({
              type: 'mounted',
              format,
              readOnly: magic4 === 'SP1F',
              songs: state.songs.map((s) => `${s.artist} — ${s.title}`),
              totalBlocks512: state.totalBlocks512,
              albumLenSectors
            });
            const head = await packBatch(0, 64);
            postBatch(head);
            if (hasR1 && f.size >= r1Off + 32768) {
              const r1Tail = await packBatch(0x75F00, 4);
              postBatch(r1Tail);
            } else if (albumLenSectors > 64) {
              const tail = await packBatch(albumLenSectors - 1, 1);
              postBatch(tail);
            }
            return;
          }
        }
      }

      // 2. Group WAV files by parent folder to detect 4-stem song subfolders
      const songs = [];
      const byFolder = new Map();
      for (const f of workFiles) {
        if (!/\.wav$/i.test(f.name)) continue;
        const rel = f._relPath || f.webkitRelativePath || f.name;
        const parts = rel.split('/');
        const folder = parts.length > 1 ? parts.slice(0, -1).join('/') : '';
        if (!byFolder.has(folder)) byFolder.set(folder, []);
        byFolder.get(folder).push(f);
      }

      for (const [folder, wavs] of byFolder.entries()) {
        if (songs.length >= MAX_SONGS) break;
        const metas = [];
        for (const wf of wavs.sort((a, b) => a.name.localeCompare(b.name))) {
          const meta = await parseWavMeta(wf);
          if (meta) metas.push({ file: wf, meta });
        }
        if (metas.length === 0) continue;
        if (folder && metas.length === 4 && metas.every((x) => x.meta.channels <= 2)) {
          const maxFrames = Math.max(...metas.map((x) => x.meta.totalFrames));
          const at = parseArtistTitle(folder.split('/').pop());
          songs.push({ kind: 'stems4', stems: metas.map((x) => x.meta), totalFrames: maxFrames, artist: at.artist, title: at.title });
        } else {
          for (const item of metas) {
            if (songs.length >= MAX_SONGS) break;
            const at = parseArtistTitle(item.file.name);
            songs.push({ kind: 'wav', meta: item.meta, totalFrames: item.meta.totalFrames, artist: at.artist, title: at.title });
          }
        }
      }

      // 3. Append any pre-decoded stereo PCM tracks (.mp3/.flac/.m4a)
      for (const tr of pcmTracks) {
        if (songs.length >= MAX_SONGS) break;
        const at = parseArtistTitle(tr.name);
        songs.push({ kind: 'pcm16', pcm: tr.pcm, totalFrames: (tr.pcm.length / 2) | 0, artist: at.artist, title: at.title });
      }

      if (songs.length === 0) {
        self.postMessage({ type: 'error', message: 'No supported eMMC image, WAV stems, or audio files found.' });
        return;
      }

      let curSec = 1;
      for (const s of songs) {
        s.offsetSector = curSec;
        s.lengthSectors = Math.max(1, Math.ceil(s.totalFrames / FRAMES_PER_SECTOR));
        curSec += s.lengthSectors;
      }
      const albumLenSectors = curSec + 1;
      state = {
        kind: 'album',
        rawFile: null,
        songs,
        albumLenSectors,
        totalBlocks512: albumLenSectors * 16,
        served: 0,
        lastBatchStart: 0,
        lastBatchEnd: 0
      };
      const hasStems4 = songs.some((s) => s.kind === 'stems4');
      const hasMultiWav = songs.some((s) => s.kind === 'wav' && s.meta.channels >= 4);
      const format = hasStems4 ? '4-Stem Subfolder Album' : (hasMultiWav ? 'Multi-Channel SP-1 WAV Album' : 'Stereo Audio Album');
      if (workletPort) workletPort.postMessage({ type: 'emmc_init', totalBlocks512: state.totalBlocks512 });
      self.postMessage({
        type: 'mounted',
        format,
        songs: songs.map((s) => `${s.artist} — ${s.title}`),
        totalBlocks512: state.totalBlocks512,
        albumLenSectors
      });
      // Pre-fill 64 sectors (~453 ms) + trailing end-marker immediately
      const head = await packBatch(0, 64);
      postBatch(head);
      if (albumLenSectors > 64) {
        const tail = await packBatch(albumLenSectors - 1, 1);
        postBatch(tail);
      }
      return;
    }
    if (m.type === 'need') {
      await handleNeed(m.sector >>> 0, m.prefetch || 32);
    }
  } catch (err) {
    self.postMessage({ type: 'error', message: String(err && err.message ? err.message : err) });
  }
};
