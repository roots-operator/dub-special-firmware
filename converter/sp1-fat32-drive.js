/*
 * (   (  ( dub+special )  )   ) — FAT32 USB Drive Manager (DUBSPECIAL)
 *
 * Supports:
 *   - Desktop Chrome / Edge / Brave via File System Access API (`showDirectoryPicker`)
 *   - Detection of unformatted virtual RO drive (`HOW_TO_FORMAT.TXT` -> T1 + T2 2 s prompt)
 *   - Strict filtering of macOS/Windows metadata (`._*`, `.DS_Store`, `.Spotlight-V100`, `.Trashes`, `.fseventsd`)
 *   - Reading & writing `/tracks/<NN_Artist - Title>.<ext>`, `/stems/<NN_TrackName>/1_bass..4_riddim.<ext>`,
 *     and compact `/playlist.json` (< 16,384 B)
 *   - Computed capacity usage against nominal 3.68 GiB (`7,731,200 * 512` B) & `<= 128` tracks
 *   - Ready-to-drop `.zip` export (`buildStoreZip`) for iOS Files, Android OTG, and Safari/Firefox
 *
 * SPDX-License-Identifier: MIT
 */
(function () {
  'use strict';

  const NOMINAL_CAPACITY_BYTES = 7731200 * 512; // 3,958,374,400 B (~3.68 GiB)
  const MAX_TRACKS = 128;
  const PLAYLIST_MAX_BYTES = 16384;
  const STEM_DEFAULT_NAMES = ['1_bass', '2_drums', '3_lead', '4_riddim'];
  const RESERVED_DOS_NAMES = /^(CON|PRN|AUX|NUL|COM[1-9]|LPT[1-9])$/i;
  const UTF8_ENC = new TextEncoder();

  let logSink = null;
  function setLogSink(fn) {
    logSink = typeof fn === 'function' ? fn : null;
  }
  function emitLog(level, cat, msg) {
    if (logSink) {
      try { logSink({ level, cat, msg }); } catch (_e) {}
    }
  }

  function isSupported() {
    return typeof window !== 'undefined' && typeof window.showDirectoryPicker === 'function';
  }

  function detectPlatform() {
    if (typeof navigator === 'undefined') return 'desktop-safari-firefox';
    const ua = navigator.userAgent || '';
    const isIpadTouch = /Macintosh/i.test(ua) && (navigator.maxTouchPoints || 0) > 1;
    if (/iPhone|iPad|iPod/i.test(ua) || isIpadTouch) return 'ios';
    if (/Android/i.test(ua)) return 'android';
    if (isSupported()) return 'desktop-fsa';
    return 'desktop-safari-firefox';
  }

  function isIgnoredEntryName(name) {
    if (!name || typeof name !== 'string') return true;
    if (name.startsWith('.')) return true;
    const low = name.toLowerCase();
    return low === 'system volume information' || low === '$recycle.bin' || low === '__macosx';
  }

  function getAudioExtInfo(filename) {
    const low = String(filename || '').toLowerCase();
    if (low.endsWith('.ima.wav')) return { ext: 'ima.wav', codec: 'ima', stemPrefix: filename.slice(0, -8) };
    if (low.endsWith('.qoa')) return { ext: 'qoa', codec: 'qoa', stemPrefix: filename.slice(0, -4) };
    if (low.endsWith('.flac')) return { ext: 'flac', codec: 'flac', stemPrefix: filename.slice(0, -5) };
    if (low.endsWith('.wav')) return { ext: 'wav', codec: 'wav', stemPrefix: filename.slice(0, -4) };
    return null;
  }

  function sanitizeFat32Name(raw, maxLen = 96) {
    let s = String(raw || '')
      .replace(/[\\/:*?"<>|\x00-\x1F\x7F]/g, '_')
      .replace(/\s+/g, ' ')
      .trim()
      .replace(/^[.\s]+|[.\s]+$/g, '');
    if (!s || RESERVED_DOS_NAMES.test(s)) s = s ? `${s}_` : 'track';
    if (s.length > maxLen) {
      s = s.slice(0, maxLen).replace(/[.\s]+$/g, '');
      if (!s) s = 'track';
    }
    return s;
  }

  function stripLeadingOrderPrefix(raw) {
    return String(raw || '').replace(/^\d{1,3}[_\s.-]+/, '').trim();
  }

  function parseArtistTitleFromBase(baseName) {
    const clean = stripLeadingOrderPrefix(baseName) || String(baseName || 'Untitled');
    const dash = clean.indexOf(' - ');
    if (dash > 0) {
      return {
        artist: clean.slice(0, dash).trim() || 'Unknown',
        title: clean.slice(dash + 3).trim() || 'Untitled'
      };
    }
    return { artist: 'Unknown', title: clean.trim() || 'Untitled' };
  }

  function formatTrackBase(index1, artist, title) {
    const num = String(Math.max(1, index1)).padStart(2, '0');
    const C = typeof window !== 'undefined' ? window.SP1Codecs : null;
    const tClean = sanitizeFat32Name(title || 'Untitled', 48);
    const aClean = sanitizeFat32Name(artist || '', 48);
    const raw = aClean && aClean.toLowerCase() !== 'unknown' ? `${num}_${aClean} - ${tClean}` : `${num}_${tClean}`;
    const safe = sanitizeFat32Name(raw, 96);
    return C && C.truncateUtf8Bytes ? sanitizeFat32Name(C.truncateUtf8Bytes(safe, 96), 96) : safe;
  }

  function formatTrackFilename(index1, artist, title, ext) {
    return `${formatTrackBase(index1, artist, title)}.${ext || 'qoa'}`;
  }

  function formatStemFolderName(index1, artist, title) {
    return formatTrackBase(index1, artist, title);
  }

  function formatStemFilename(stemIndex0, ext) {
    const stemBase = STEM_DEFAULT_NAMES[stemIndex0] || `${stemIndex0 + 1}_stem`;
    return `${stemBase}.${ext || 'qoa'}`;
  }

  function naturalCompare(a, b) {
    return String(a || '').localeCompare(String(b || ''), undefined, { numeric: true, sensitivity: 'base' });
  }

  async function inspectAudioFile(file) {
    const info = getAudioExtInfo(file.name);
    if (!info) return null;
    const C = typeof window !== 'undefined' ? window.SP1Codecs : null;
    const fsize = file.size || 0;
    const initialLen = (info.codec === 'qoa' || info.codec === 'flac')
      ? Math.min(fsize, 512)
      : Math.min(fsize, 4096);

    const readHead = async (len) => {
      if (len <= 0) return new Uint8Array(0);
      if (typeof file.slice === 'function') {
        return new Uint8Array(await file.slice(0, len).arrayBuffer());
      }
      if (typeof file.arrayBuffer === 'function') {
        return new Uint8Array(await file.arrayBuffer());
      }
      return new Uint8Array(0);
    };

    const parseHead = (head) => {
      if (C && head.length >= 12) {
        const pt = C.inspectPassthrough(file.name, head, fsize);
        if (pt) {
          return {
            codec: pt.codec,
            ext: pt.ext,
            channels: pt.channels,
            bitsPerSample: pt.bitsPerSample,
            sampleRate: pt.sampleRate,
            totalFrames: pt.totalFrames,
            blockParam: pt.blockParam || 0,
            size: fsize
          };
        }
        if (info.codec === 'wav') {
          const wh = C.parseWavHeader(head);
          if (wh && wh.channels >= 1 && wh.channels <= 2 && (wh.effectiveTag === 1 || wh.effectiveTag === 3)) {
            return {
              codec: 'wav',
              ext: 'wav',
              channels: wh.channels,
              bitsPerSample: wh.bitsPerSample,
              sampleRate: wh.sampleRate,
              totalFrames: wh.totalFrames,
              blockParam: 0,
              size: fsize
            };
          }
        }
      }
      return null;
    };

    let head = await readHead(initialLen);
    let parsed = parseHead(head);
    if (!parsed && (info.codec === 'wav' || info.codec === 'ima') && fsize > initialLen && typeof file.slice === 'function') {
      head = await readHead(Math.min(fsize, 65536));
      parsed = parseHead(head);
    }
    if (parsed) return parsed;
    return {
      codec: info.codec,
      ext: info.ext,
      channels: 2,
      bitsPerSample: info.codec === 'ima' ? 4 : 16,
      sampleRate: 48000,
      totalFrames: 0,
      blockParam: 0,
      size: fsize
    };
  }

  async function computeDirUsedBytes(dirHandle, depth = 0) {
    if (depth > 8) return 0;
    let total = 0;
    for await (const [name, handle] of dirHandle.entries()) {
      if (isIgnoredEntryName(name)) continue;
      if (handle.kind === 'file') {
        try {
          const f = await handle.getFile();
          total += f.size || 0;
        } catch (_e) {}
      } else if (handle.kind === 'directory') {
        total += await computeDirUsedBytes(handle, depth + 1);
      }
    }
    return total;
  }

  async function getDirHandleIfExists(parent, targetNameLower) {
    for await (const [name, handle] of parent.entries()) {
      if (handle.kind === 'directory' && !isIgnoredEntryName(name) && name.toLowerCase() === targetNameLower) {
        return { name, handle };
      }
    }
    return null;
  }

  async function readPlaylistJson(rootHandle) {
    for await (const [name, handle] of rootHandle.entries()) {
      if (handle.kind !== 'file' || isIgnoredEntryName(name)) continue;
      if (name.toLowerCase() !== 'playlist.json') continue;
      try {
        const f = await handle.getFile();
        if (f.size > PLAYLIST_MAX_BYTES) {
          emitLog('warn', 'INV', `/playlist.json exceeds ${PLAYLIST_MAX_BYTES} B (${f.size} B) — ignoring custom order`);
          return null;
        }
        const parsed = JSON.parse(await f.text());
        const list = Array.isArray(parsed) ? parsed : (parsed && Array.isArray(parsed.tracks) ? parsed.tracks : null);
        if (!list) return null;
        return list.map((ent) => {
          if (typeof ent === 'string') return { path: ent.replace(/^\/+/, '') };
          if (!ent || typeof ent !== 'object') return null;
          const p = String(ent.path || ent.folder || '').replace(/^(\.?\/)+|\/+$/g, '');
          if (!p) return null;
          return {
            path: p,
            title: typeof ent.title === 'string' ? ent.title : '',
            artist: typeof ent.artist === 'string' ? ent.artist : '',
            bpmX100: typeof ent.bpm === 'number' && Number.isFinite(ent.bpm) ? Math.round(ent.bpm * 100) : 0
          };
        }).filter(Boolean);
      } catch (err) {
        emitLog('warn', 'INV', `Failed parsing /playlist.json (${err.message}) — using filename order`);
        return null;
      }
    }
    return null;
  }

  async function readDriveInventory(rootHandle, opts = {}) {
    if (!rootHandle) throw new Error('No SP-1 drive handle selected');
    const C = typeof window !== 'undefined' ? window.SP1Codecs : null;
    const trunc = (s, n) => (C && C.truncateUtf8Bytes ? C.truncateUtf8Bytes(s, n) : String(s || '').slice(0, n));
    const onProgress = typeof opts.onProgress === 'function' ? opts.onProgress : null;
    const signal = opts.signal || null;
    const checkAbort = () => {
      if (signal && signal.aborted) {
        throw new DOMException('Cancelled reading SP-1 drive', 'AbortError');
      }
    };
    const emitProgress = (phase, done, total, pct, label) => {
      if (onProgress) {
        try { onProgress({ phase, done, total, pct, label }); } catch (_e) {}
      }
    };

    const driveName = rootHandle.name || 'DUBSPECIAL';
    emitProgress('Listing', 0, 0, 3, `Listing folders on ${driveName}`);

    let hasHowToFormat = false;
    let howToFormatName = '';
    let hasPlaylistJson = false;
    let tracksDir = null;
    let stemsDir = null;
    let usedBytes = 0;
    const rootAudioEntries = [];
    const extraDirs = [];

    for await (const [name, handle] of rootHandle.entries()) {
      checkAbort();
      if (isIgnoredEntryName(name)) continue;
      const low = name.toLowerCase();
      if (handle.kind === 'file') {
        if (low === 'how_to_format.txt') {
          hasHowToFormat = true;
          howToFormatName = name;
        } else if (low === 'playlist.json') {
          hasPlaylistJson = true;
          try {
            const f = await handle.getFile();
            usedBytes += f.size || 0;
          } catch (_e) {}
        } else {
          const extInfo = getAudioExtInfo(name);
          if (extInfo) {
            rootAudioEntries.push({ name, handle, relPath: name, extInfo });
          } else {
            try {
              const f = await handle.getFile();
              usedBytes += f.size || 0;
            } catch (_e) {}
          }
        }
      } else if (handle.kind === 'directory') {
        if (low === 'tracks') tracksDir = { name, handle };
        else if (low === 'stems') stemsDir = { name, handle };
        else extraDirs.push(handle);
      }
    }

    const isLikelySp1Drive = (driveName.toUpperCase() === 'DUBSPECIAL') || Boolean(tracksDir || stemsDir || hasPlaylistJson || hasHowToFormat);

    if (hasHowToFormat && !tracksDir && !stemsDir && !hasPlaylistJson && rootAudioEntries.length === 0) {
      emitLog('warn', 'FAT32', `Detected ${howToFormatName} — SP-1 eMMC is not formatted as FAT32 yet`);
      return {
        needsFormat: true,
        isLikelySp1Drive: true,
        formatDocName: howToFormatName,
        driveName: rootHandle.name || 'SP1 SETUP',
        tracks: [],
        usedBytes: 0,
        capacityBytes: NOMINAL_CAPACITY_BYTES,
        maxTracks: MAX_TRACKS,
        ignoredCount: 0
      };
    }

    for (const dir of extraDirs) {
      checkAbort();
      usedBytes += await computeDirUsedBytes(dir, 1);
    }

    const playlist = hasPlaylistJson ? await readPlaylistJson(rootHandle) : null;
    const discovered = [];

    // 1. Collect /tracks/ + root stereo files
    const stereoCandidates = [];
    if (tracksDir) {
      for await (const [name, handle] of tracksDir.handle.entries()) {
        checkAbort();
        if (handle.kind !== 'file' || isIgnoredEntryName(name)) continue;
        const extInfo = getAudioExtInfo(name);
        if (!extInfo) {
          try {
            const f = await handle.getFile();
            usedBytes += f.size || 0;
          } catch (_e) {}
          continue;
        }
        stereoCandidates.push({ name, handle, relPath: `${tracksDir.name}/${name}`, dirKind: 'tracks', extInfo });
      }
    }
    for (const r of rootAudioEntries) {
      stereoCandidates.push({ ...r, dirKind: 'root' });
    }
    stereoCandidates.sort((a, b) => naturalCompare(a.name, b.name));

    // 2. Collect /stems/<TrackName>/ folders up front so progress has an accurate total
    const folderList = [];
    if (stemsDir) {
      for await (const [name, handle] of stemsDir.handle.entries()) {
        checkAbort();
        if (isIgnoredEntryName(name)) continue;
        if (handle.kind === 'directory') {
          folderList.push({ name, handle });
        } else if (handle.kind === 'file') {
          try {
            const f = await handle.getFile();
            usedBytes += f.size || 0;
          } catch (_e) {}
        }
      }
      folderList.sort((a, b) => naturalCompare(a.name, b.name));
    }

    const totalItems = stereoCandidates.length + folderList.length;
    let scannedCount = 0;

    for (const cand of stereoCandidates) {
      checkAbort();
      emitProgress('Reading', scannedCount, totalItems, 8 + Math.round((scannedCount / Math.max(1, totalItems)) * 88), cand.name);
      try {
        const f = await cand.handle.getFile();
        if (f && f.size > 0) usedBytes += f.size;
        if (!f || f.size === 0) {
          scannedCount++;
          continue;
        }
        const meta = await inspectAudioFile(f);
        if (meta) {
          const at = parseArtistTitleFromBase(cand.extInfo.stemPrefix);
          discovered.push({
            relPath: cand.relPath,
            dirKind: cand.dirKind,
            fileName: cand.name,
            isStem: false,
            streamCount: 1,
            codec: meta.codec,
            ext: meta.ext,
            channels: meta.channels,
            bitsPerSample: meta.bitsPerSample,
            sampleRate: meta.sampleRate,
            totalFrames: meta.totalFrames,
            blockParam: meta.blockParam,
            streamBytes: [f.size],
            streamNames: [cand.name],
            artist: trunc(at.artist, 27),
            title: trunc(at.title, 27),
            bpmX100: 0
          });
        }
      } catch (err) {
        if (err && err.name === 'AbortError') throw err;
        emitLog('warn', 'INV', `Skipped unreadable file ${cand.relPath}: ${err.message}`);
      }
      scannedCount++;
      emitProgress('Reading', scannedCount, totalItems, 8 + Math.round((scannedCount / Math.max(1, totalItems)) * 88), cand.name);
    }

    for (const folder of folderList) {
      checkAbort();
      emitProgress('Reading', scannedCount, totalItems, 8 + Math.round((scannedCount / Math.max(1, totalItems)) * 88), folder.name);
      const stemFiles = [];
      for await (const [fname, fhandle] of folder.handle.entries()) {
        checkAbort();
        if (isIgnoredEntryName(fname)) continue;
        if (fhandle.kind === 'directory') {
          usedBytes += await computeDirUsedBytes(fhandle, 2);
          continue;
        }
        const extInfo = getAudioExtInfo(fname);
        if (!extInfo) {
          try {
            const nf = await fhandle.getFile();
            usedBytes += nf.size || 0;
          } catch (_e) {}
          continue;
        }
        stemFiles.push({ name: fname, handle: fhandle, extInfo });
      }
      stemFiles.sort((a, b) => naturalCompare(a.name, b.name));

      const loaded = [];
      let valid = (stemFiles.length === 4);
      for (const sf of stemFiles) {
        checkAbort();
        try {
          const f = await sf.handle.getFile();
          if (f && f.size > 0) usedBytes += f.size;
          if (!valid || !f || f.size === 0) { valid = false; continue; }
          const meta = await inspectAudioFile(f);
          if (!meta) { valid = false; continue; }
          loaded.push({ name: sf.name, file: f, meta });
        } catch (err) {
          if (err && err.name === 'AbortError') throw err;
          valid = false;
        }
      }

      if (stemFiles.length !== 4) {
        emitLog('warn', 'INV', `Ignored stem folder "${folder.name}" (expected 4 audio stems, found ${stemFiles.length})`);
      } else if (valid && loaded.length === 4) {
        const firstCodec = loaded[0].meta.codec;
        if (!loaded.every((s) => s.meta.codec === firstCodec)) {
          emitLog('warn', 'INV', `Ignored stem folder "${folder.name}" (mixed stem codecs)`);
        } else {
          const at = parseArtistTitleFromBase(folder.name);
          discovered.push({
            relPath: `${stemsDir.name}/${folder.name}`,
            dirKind: 'stems',
            folderName: folder.name,
            isStem: true,
            streamCount: 4,
            codec: firstCodec,
            ext: loaded[0].meta.ext,
            channels: loaded[0].meta.channels,
            bitsPerSample: loaded[0].meta.bitsPerSample,
            sampleRate: loaded[0].meta.sampleRate,
            totalFrames: Math.max(...loaded.map((s) => s.meta.totalFrames || 0)),
            blockParam: loaded[0].meta.blockParam,
            streamBytes: loaded.map((s) => s.file.size),
            streamNames: loaded.map((s) => s.name),
            artist: trunc(at.artist, 27),
            title: trunc(at.title, 27),
            bpmX100: 0
          });
        }
      }
      scannedCount++;
      emitProgress('Reading', scannedCount, totalItems, 8 + Math.round((scannedCount / Math.max(1, totalItems)) * 88), folder.name);
    }

    // 3. Apply /playlist.json ordering & metadata overrides if present
    emitProgress('Finalizing', totalItems, totalItems, 98, 'Applying playlist order...');
    let ordered = [];
    if (playlist && playlist.length) {
      const byPath = new Map();
      for (const tr of discovered) byPath.set(tr.relPath.toLowerCase(), tr);
      const usedSet = new Set();
      for (const pl of playlist) {
        const key = pl.path.toLowerCase();
        const found = byPath.get(key);
        if (!found || usedSet.has(found)) continue;
        usedSet.add(found);
        if (pl.title) found.title = trunc(pl.title, 27);
        if (pl.artist) found.artist = trunc(pl.artist, 27);
        if (pl.bpmX100) found.bpmX100 = pl.bpmX100;
        ordered.push(found);
      }
      for (const tr of discovered) {
        if (!usedSet.has(tr)) ordered.push(tr);
      }
    } else {
      ordered = discovered;
    }

    emitLog('ok', 'INV', `Read FAT32 drive "${driveName}": ${ordered.length} track(s), ${usedBytes} B used`);
    return {
      needsFormat: false,
      isLikelySp1Drive,
      driveName,
      tracks: ordered,
      usedBytes,
      capacityBytes: NOMINAL_CAPACITY_BYTES,
      maxTracks: MAX_TRACKS
    };
  }

  function buildCompactPlaylistJson(entries) {
    const buildWith = (items) => UTF8_ENC.encode(JSON.stringify({ version: 1, tracks: items }));
    const keyFor = (e) => (e.isStem ? 'folder' : 'path');
    let list = entries.map((e) => {
      const o = { [keyFor(e)]: e.path };
      if (e.title) o.title = e.title;
      if (e.artist && e.artist !== 'Unknown') o.artist = e.artist;
      if (e.bpmX100) o.bpm = Math.round(e.bpmX100) / 100;
      return o;
    });
    let bytes = buildWith(list);
    if (bytes.length >= PLAYLIST_MAX_BYTES) {
      list = entries.map((e) => ({ [keyFor(e)]: e.path, title: e.title || '' }));
      bytes = buildWith(list);
    }
    if (bytes.length >= PLAYLIST_MAX_BYTES) {
      list = entries.map((e) => ({ [keyFor(e)]: e.path }));
      bytes = buildWith(list);
    }
    if (bytes.length >= PLAYLIST_MAX_BYTES) {
      throw new Error(`playlist.json exceeds ${PLAYLIST_MAX_BYTES} B limit (${bytes.length} B)`);
    }
    return bytes;
  }

  async function readFileFromRelPath(rootHandle, relPath) {
    const parts = relPath.split('/').filter(Boolean);
    let dir = rootHandle;
    for (let i = 0; i < parts.length - 1; i++) {
      dir = await dir.getDirectoryHandle(parts[i], { create: false });
    }
    const fh = await dir.getFileHandle(parts[parts.length - 1], { create: false });
    const f = await fh.getFile();
    return new Uint8Array(await f.arrayBuffer());
  }

  async function removeRelPath(rootHandle, relPath, isDir) {
    const parts = relPath.split('/').filter(Boolean);
    if (!parts.length) return;
    let dir = rootHandle;
    for (let i = 0; i < parts.length - 1; i++) {
      dir = await dir.getDirectoryHandle(parts[i], { create: false });
    }
    const leaf = parts[parts.length - 1];
    if (isDir) {
      try {
        await dir.removeEntry(leaf, { recursive: true });
      } catch (recErr) {
        emitLog('warn', 'FAT32', `Recursive delete fallback for ${relPath}: ${recErr.message}`);
        try {
          const sub = await dir.getDirectoryHandle(leaf, { create: false });
          const children = [];
          for await (const [cname, ch] of sub.entries()) children.push({ cname, isDir: ch.kind === 'directory' });
          for (const c of children) {
            try {
              await sub.removeEntry(c.cname, { recursive: c.isDir });
            } catch (ce) {
              emitLog('warn', 'FAT32', `Skipped removing ${relPath}/${c.cname}: ${ce.message}`);
            }
          }
          await dir.removeEntry(leaf);
        } catch (dirErr) {
          emitLog('warn', 'FAT32', `Left dotfile remnant for ${relPath}: ${dirErr.message}`);
        }
      }
    } else {
      await dir.removeEntry(leaf);
    }
  }

  async function writeFileToDir(dirHandle, fileName, data, onChunk, checkAbort) {
    const CHUNK_BYTES = 262144; // 256 KiB chunks for smooth USB MSC progress & cancel responsiveness
    const fh = await dirHandle.getFileHandle(fileName, { create: true });
    const writable = await fh.createWritable();
    const u8 = data instanceof Uint8Array ? data : new Uint8Array(data);
    try {
      for (let off = 0; off < u8.byteLength; off += CHUNK_BYTES) {
        if (checkAbort) checkAbort();
        const end = Math.min(off + CHUNK_BYTES, u8.byteLength);
        await writable.write(u8.subarray(off, end));
        if (onChunk) onChunk(end - off);
      }
      await writable.close();
    } catch (err) {
      try { await writable.abort(); } catch (_e) {}
      throw err;
    }
  }

  async function syncToDrive(rootHandle, items, onProgress, opts = {}) {
    if (!rootHandle) throw new Error('No SP-1 drive selected');
    if (typeof rootHandle.requestPermission === 'function') {
      const perm = await rootHandle.requestPermission({ mode: 'readwrite' });
      if (perm !== 'granted') throw new Error('Write permission to SP-1 drive was denied');
    }
    const signal = opts.signal || null;
    const checkAbort = () => {
      if (signal && signal.aborted) {
        const err = new Error('Sync cancelled');
        err.name = 'AbortError';
        throw err;
      }
    };

    const existingTracksDir = await getDirHandleIfExists(rootHandle, 'tracks');
    const existingStemsDir = await getDirHandleIfExists(rootHandle, 'stems');
    const tracksFolderName = existingTracksDir ? existingTracksDir.name : 'tracks';
    const stemsFolderName = existingStemsDir ? existingStemsDir.name : 'stems';

    const kept = items.filter((it) => !it.pendingDelete);
    if (kept.length > MAX_TRACKS) {
      throw new Error(`Track limit exceeded (${kept.length} > ${MAX_TRACKS})`);
    }

    // Reserve all existing drive paths so untouched tracks stay ZERO-COPY in place
    // (order & edited title/artist are persisted in /playlist.json).
    const usedPaths = new Set();
    for (const it of kept) {
      if (it.origin === 'device-fat32' && it.relPath) {
        usedPaths.add(it.relPath.toLowerCase());
      }
    }

    const pickUniquePath = (prefixDir, baseName, extSuffix) => {
      let candName = `${baseName}${extSuffix}`;
      let rel = `${prefixDir}/${candName}`;
      let n = 2;
      while (usedPaths.has(rel.toLowerCase())) {
        candName = `${baseName}_${n}${extSuffix}`;
        rel = `${prefixDir}/${candName}`;
        n++;
      }
      usedPaths.add(rel.toLowerCase());
      return { name: candName, relPath: rel };
    };

    const targetPlan = kept.map((it, idx) => {
      const orderNum = idx + 1;
      if (it.origin === 'device-fat32' && it.relPath) {
        return {
          item: it,
          relPath: it.relPath,
          isStem: Boolean(it.isStem),
          needsWrite: false
        };
      }
      if (it.isStem) {
        const baseFolder = formatStemFolderName(orderNum, it.artist, it.title);
        const picked = pickUniquePath(stemsFolderName, baseFolder, '');
        const streamNames = [0, 1, 2, 3].map((si) => formatStemFilename(si, it.ext || it.codec || 'qoa'));
        return {
          item: it,
          relPath: picked.relPath,
          folderName: picked.name,
          streamNames,
          isStem: true,
          needsWrite: true
        };
      }
      const ext = it.ext || it.codec || 'qoa';
      const baseTrack = formatTrackBase(orderNum, it.artist, it.title);
      const picked = pickUniquePath(tracksFolderName, baseTrack, `.${ext}`);
      return {
        item: it,
        relPath: picked.relPath,
        fileName: picked.name,
        isStem: false,
        needsWrite: true
      };
    });

    const toDelete = items.filter((it) => it.origin === 'device-fat32' && it.pendingDelete);
    const toWrite = targetPlan.filter((p) => p.needsWrite);
    let totalWriteBytes = 0;
    for (const plan of toWrite) {
      totalWriteBytes += (plan.item.encodedStreams || []).reduce((a, b) => a + b.byteLength, 0);
    }

    let writtenBytes = 0;
    const t0 = performance.now();
    const report = (label) => {
      if (!onProgress) return;
      const elapsedS = Math.max(0.01, (performance.now() - t0) / 1000);
      const speedBps = writtenBytes / elapsedS;
      const pct = totalWriteBytes > 0 ? Math.min(98, (writtenBytes / totalWriteBytes) * 100) : 95;
      onProgress({ done: writtenBytes, total: totalWriteBytes, pct, speedBps, label });
    };

    emitLog('info', 'FAT32', `Starting sync to "${rootHandle.name || 'DUBSPECIAL'}": ${toDelete.length} delete(s), ${toWrite.length} new track(s) (${totalWriteBytes} B)`);
    report('Preparing...');

    // Step 1: Delete marked tracks
    for (const del of toDelete) {
      checkAbort();
      if (del.relPath) {
        await removeRelPath(rootHandle, del.relPath, Boolean(del.isStem));
        emitLog('info', 'FAT32', `Deleted ${del.relPath}`);
      }
    }

    // Ensure /tracks and /stems directories exist when writing new tracks
    const needTracksDir = toWrite.some((p) => !p.isStem);
    const needStemsDir = toWrite.some((p) => p.isStem);
    const tracksDirHandle = needTracksDir ? await rootHandle.getDirectoryHandle(tracksFolderName, { create: true }) : null;
    const stemsDirHandle = needStemsDir ? await rootHandle.getDirectoryHandle(stemsFolderName, { create: true }) : null;

    // Step 2: Write only new tracks (256 KiB chunks with live progress)
    for (const plan of toWrite) {
      checkAbort();
      const it = plan.item;
      const streams = it.encodedStreams;
      if (!streams || !streams.length) continue;

      if (plan.isStem) {
        const stemSub = await stemsDirHandle.getDirectoryHandle(plan.folderName, { create: true });
        for (let si = 0; si < streams.length; si++) {
          checkAbort();
          const sName = plan.streamNames[si] || formatStemFilename(si, it.ext || it.codec || 'qoa');
          report(`"${it.title}" (${si + 1}/4)`);
          await writeFileToDir(
            stemSub,
            sName,
            streams[si],
            (n) => { writtenBytes += n; report(`"${it.title}" (${si + 1}/4)`); },
            checkAbort
          );
        }
        emitLog('ok', 'FAT32', `Wrote stem folder ${plan.relPath}/ (${streams.length} stems)`);
      } else {
        report(`"${it.title}"`);
        await writeFileToDir(
          tracksDirHandle,
          plan.fileName,
          streams[0],
          (n) => { writtenBytes += n; report(`"${it.title}"`); },
          checkAbort
        );
        emitLog('ok', 'FAT32', `Wrote ${plan.relPath} (${streams[0].byteLength} B)`);
      }
    }

    // Step 3: Write compact /playlist.json (< 16,384 B)
    checkAbort();
    const playlistBytes = buildCompactPlaylistJson(targetPlan.map((p) => ({
      path: p.relPath,
      isStem: p.isStem,
      title: p.item.title,
      artist: p.item.artist,
      bpmX100: p.item.bpmX100 || 0
    })));
    await writeFileToDir(rootHandle, 'playlist.json', playlistBytes, null, checkAbort);
    emitLog('ok', 'FAT32', `Updated /playlist.json (${playlistBytes.length} B, ${targetPlan.length} track(s))`);
    if (onProgress) onProgress({ done: totalWriteBytes, total: totalWriteBytes, pct: 100, speedBps: 0, label: 'Done' });
    return { writtenTracks: targetPlan.length, playlistBytes: playlistBytes.length };
  }

  function buildReadyToDropZip(localItems) {
    const C = typeof window !== 'undefined' ? window.SP1Codecs : null;
    if (!C || !C.buildStoreZip) throw new Error('SP1Codecs.buildStoreZip unavailable');
    const zipFiles = [];
    const playlistEntries = [];

    localItems.forEach((item, idx) => {
      const orderNum = idx + 1;
      const ext = item.ext || item.codec || 'qoa';
      if (item.isStem && item.encodedStreams.length === 4) {
        const folder = formatStemFolderName(orderNum, item.artist, item.title);
        const relFolder = `stems/${folder}`;
        item.encodedStreams.forEach((u8, si) => {
          zipFiles.push({ name: `${relFolder}/${formatStemFilename(si, ext)}`, data: u8 });
        });
        playlistEntries.push({ path: relFolder, isStem: true, title: item.title, artist: item.artist, bpmX100: item.bpmX100 || 0 });
      } else {
        const fileName = formatTrackFilename(orderNum, item.artist, item.title, ext);
        const relPath = `tracks/${fileName}`;
        zipFiles.push({ name: relPath, data: item.encodedStreams[0] });
        playlistEntries.push({ path: relPath, isStem: false, title: item.title, artist: item.artist, bpmX100: item.bpmX100 || 0 });
      }
    });

    const playlistBytes = buildCompactPlaylistJson(playlistEntries);
    zipFiles.unshift({ name: 'playlist.json', data: playlistBytes });
    return C.buildStoreZip(zipFiles);
  }

  window.SP1Fat32Drive = {
    NOMINAL_CAPACITY_BYTES,
    MAX_TRACKS,
    PLAYLIST_MAX_BYTES,
    STEM_DEFAULT_NAMES,
    setLogSink,
    isSupported,
    detectPlatform,
    isIgnoredEntryName,
    getAudioExtInfo,
    sanitizeFat32Name,
    parseArtistTitleFromBase,
    formatTrackFilename,
    formatStemFolderName,
    formatStemFilename,
    readDriveInventory,
    buildCompactPlaylistJson,
    syncToDrive,
    buildReadyToDropZip
  };
})();
