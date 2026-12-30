/*
 * (   (  ( dub+special )  )   ) — /convert Read-First Sync Manager & Pure-JS Audio Converter
 *
 * Strict CSP compliant (zero inline JS, zero eval). Uses window.SP1_CONVERT_ASSETS
 * stamped by the web build pipeline when hosted, or ./vendor/* offline.
 *
 * SPDX-License-Identifier: MIT
 */
(function () {
  'use strict';

  const ASSETS = window.SP1_CONVERT_ASSETS || {
    codecs: './vendor/sp1-codecs.js',
    worker: './vendor/sp1-convert-worker.js'
  };
  const $ = (id) => document.getElementById(id);

  let worker = null;
  let workerReady = false;
  let queue = [];
  // item shape:
  // { id, origin: 'local'|'device-r1', name, artist, title, isStem, stemWav, channels,
  //   bitsPerSample, sampleRate, totalFrames, sourceFiles, encodedStreams, streamLba512,
  //   streamBytes, codec, ext, blockParam, bpmX100, flags, passthrough, status, statusTone }
  let seqId = 1;
  let pendingEnc = new Map();
  let activeTransport = null;
  let deviceState = null; // { cap, r1, stock, sp1f }
  let deviceDirty = false; // true when existing device-r1 tracks were reordered/renamed/removed

  function setStatus(msg, tone = '') {
    const el = $('convStatus');
    if (!el) return;
    el.textContent = msg;
    el.className = 'status-banner' + (tone ? ` ${tone}` : '');
  }

  function fmtBytes(n) {
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(2)} MB`;
    return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GB`;
  }

  function fmtDur(frames, sr) {
    if (!frames || !sr) return '';
    const sec = Math.max(0, Math.round(frames / sr));
    const m = Math.floor(sec / 60);
    const s = String(sec % 60).padStart(2, '0');
    return `${m}:${s}`;
  }

  function updateStorageUi() {
    const badge = $('sp1ConnBadge');
    const panel = $('storagePanel');
    const exitBtn = $('btnExitXfer');
    const wipeWrap = $('wipeR1Wrap');
    if (!activeTransport) {
      if (badge) { badge.textContent = 'Disconnected'; badge.className = 'conn-pill'; }
      if (panel) panel.hidden = true;
      if (exitBtn) exitBtn.disabled = true;
      if (wipeWrap) wipeWrap.hidden = true;
      return;
    }
    if (badge) {
      badge.textContent = `Connected (${activeTransport.name})`;
      badge.className = 'conn-pill live';
    }
    if (exitBtn) exitBtn.disabled = false;
    if (!deviceState) {
      if (panel) panel.hidden = true;
      if (wipeWrap) wipeWrap.hidden = true;
      return;
    }
    if (panel) panel.hidden = false;

    const cap = deviceState.cap;
    const totalUsableBytes = Math.max(1, (cap.primaryLba - window.SP1Codecs.R1_DATA_BASE_WIPED_LBA) * 512);
    const nextLba = deviceState.r1 ? deviceState.r1.dataNextLba512 : window.SP1Codecs.R1_DATA_BASE_WIPED_LBA;
    const usedBytes = Math.max(0, (nextLba - window.SP1Codecs.R1_DATA_BASE_WIPED_LBA) * 512);
    const freeBytes = Math.max(0, totalUsableBytes - usedBytes);
    const pct = Math.min(100, (usedBytes / totalUsableBytes) * 100);
    const r1Count = queue.filter((q) => q.origin === 'device-r1').length;

    $('storageSpace').textContent = `${fmtBytes(usedBytes)} used · ${fmtBytes(freeBytes)} free`;
    $('storageCount').textContent = `${queue.length} / ${cap.maxSongs} tracks (${r1Count} on SP-1)`;
    if (deviceState.stock) {
      $('storageStock').textContent = `Factory album: ${deviceState.stock.numSongs} track(s) present`;
    } else if (deviceState.sp1f) {
      $('storageStock').textContent = `Read-only SP1F v${deviceState.sp1f.version}: ${deviceState.sp1f.songs.length} track(s)`;
    } else if (deviceState.r1 && deviceState.r1.wipeStock) {
      $('storageStock').textContent = 'Factory album: wiped (max space)';
    } else {
      $('storageStock').textContent = 'Factory album: not present';
    }
    $('storageFill').style.width = `${pct.toFixed(1)}%`;
    if (wipeWrap) wipeWrap.hidden = !(deviceState.r1 && deviceState.r1.numSongs > 0);
  }

  function ensureWorker() {
    if (worker && workerReady) return Promise.resolve(worker);
    return new Promise((resolve, reject) => {
      if (!worker) {
        const wUrl = new URL(ASSETS.worker, location.href).toString();
        const cUrl = new URL(ASSETS.codecs, location.href).toString();
        worker = new Worker(wUrl);
        worker.onmessage = (ev) => {
          const m = ev.data || {};
          if (m.type === 'ready') {
            workerReady = true;
            resolve(worker);
          } else if (m.type === 'encoded' || m.type === 'encodedMulti') {
            const p = pendingEnc.get(m.id);
            if (p) { pendingEnc.delete(m.id); p.resolve(m); }
          } else if (m.type === 'error') {
            if (m.id != null && pendingEnc.has(m.id)) {
              const p = pendingEnc.get(m.id);
              pendingEnc.delete(m.id);
              p.reject(new Error(m.message || 'Encode error'));
            } else {
              reject(new Error(m.message || 'Worker error'));
            }
          }
        };
        worker.onerror = (e) => reject(new Error(e.message || 'Worker failed'));
        worker.postMessage({ type: 'init', codecsUrl: cUrl });
      }
    });
  }

  async function decodeAudioFile(file) {
    const ab = await file.arrayBuffer();
    const AudioCtx = window.AudioContext || window.webkitAudioContext;
    const ctx = new AudioCtx({ sampleRate: 48000 });
    try {
      const buf = await ctx.decodeAudioData(ab);
      const ch = Math.min(2, buf.numberOfChannels);
      const len = buf.length;
      const inter = new Float32Array(len * ch);
      for (let c = 0; c < ch; c++) {
        const d = buf.getChannelData(c);
        for (let i = 0; i < len; i++) inter[i * ch + c] = d[i];
      }
      return { samples: inter, channels: ch, sampleRate: buf.sampleRate, totalFrames: len };
    } finally {
      try { await ctx.close(); } catch (_e) {}
    }
  }

  function parseArtistTitle(name) {
    const clean = String(name || 'Untitled').replace(/\.[^.]+$/, '').trim();
    const dash = clean.indexOf(' - ');
    if (dash > 0) return { artist: clean.slice(0, dash).trim(), title: clean.slice(dash + 3).trim() };
    return { artist: 'Unknown', title: clean };
  }

  function layoutLabel(item) {
    if (item.isStem) {
      return item.channels === 1 ? '4-Stem (Mono)' : '4-Stem (Stereo)';
    }
    return item.channels === 1 ? 'Mono' : 'Stereo';
  }

  function renderQueue() {
    updateStorageUi();
    const body = $('queueBody');
    if (!body) return;
    body.innerHTML = '';

    const localItems = queue.filter((q) => q.origin === 'local');
    const localUnencoded = localItems.some((q) => !q.encodedStreams || !q.encodedStreams.length);
    const localEncoded = localItems.some((q) => q.encodedStreams && q.encodedStreams.length > 0);
    const canSync = Boolean(activeTransport) && (localItems.length > 0 || deviceDirty || Boolean($('chkWipeR1') && $('chkWipeR1').checked));

    $('btnEncodeAll').disabled = !localUnencoded;
    $('btnExportImg').disabled = !localEncoded && queue.filter((q) => q.origin === 'device-r1').length === 0;
    $('btnTransfer').disabled = !canSync;

    if (queue.length === 0) {
      const tr = document.createElement('tr');
      const td = document.createElement('td');
      td.colSpan = 5;
      td.className = 'muted-cell';
      td.textContent = activeTransport
        ? 'No R1 tracks stored on SP-1 yet. Drop audio files above to add tracks.'
        : 'Connect SP-1 to view stored tracks, or drop WAV / QOA / FLAC / MP3 / M4A / ZIP stem bundles above.';
      tr.appendChild(td);
      body.appendChild(tr);
      return;
    }

    queue.forEach((item, idx) => {
      const tr = document.createElement('tr');
      const tdMeta = document.createElement('td');
      const titleIn = document.createElement('input');
      titleIn.type = 'text';
      titleIn.className = 'inline-input';
      titleIn.value = item.title;
      titleIn.maxLength = 27;
      titleIn.setAttribute('aria-label', 'Title');
      titleIn.addEventListener('change', () => {
        item.title = titleIn.value.trim();
        if (item.origin === 'device-r1') deviceDirty = true;
        renderQueue();
      });
      const artistIn = document.createElement('input');
      artistIn.type = 'text';
      artistIn.className = 'inline-input sub';
      artistIn.value = item.artist;
      artistIn.maxLength = 27;
      artistIn.setAttribute('aria-label', 'Artist');
      artistIn.addEventListener('change', () => {
        item.artist = artistIn.value.trim();
        if (item.origin === 'device-r1') deviceDirty = true;
        renderQueue();
      });
      tdMeta.appendChild(titleIn);
      tdMeta.appendChild(artistIn);

      const tdKind = document.createElement('td');
      if (item.isStem) {
        const b = document.createElement('span');
        b.className = 'badge stem';
        b.textContent = layoutLabel(item);
        tdKind.appendChild(b);
      } else {
        tdKind.textContent = layoutLabel(item);
      }

      const tdSize = document.createElement('td');
      const dur = fmtDur(item.totalFrames, item.sampleRate || 48000);
      if (item.origin === 'device-r1') {
        const total = (item.streamBytes || []).reduce((a, b) => a + (b || 0), 0);
        tdSize.textContent = `${(item.codec || 'wav').toUpperCase()} · ${fmtBytes(total)}${dur ? ' · ' + dur : ''}`;
      } else if (item.encodedStreams && item.encodedStreams.length) {
        const total = item.encodedStreams.reduce((a, b) => a + b.byteLength, 0);
        tdSize.textContent = `${(item.codec || 'qoa').toUpperCase()} · ${fmtBytes(total)}${dur ? ' · ' + dur : ''}`;
      } else if (item.stemWav) {
        tdSize.textContent = 'Ready to split & encode';
      } else {
        tdSize.textContent = 'Queued';
      }

      const tdStatus = document.createElement('td');
      const sb = document.createElement('span');
      const tone = item.statusTone || (item.origin === 'device-r1' ? 'on-device' : 'pending');
      sb.className = `badge ${tone}`;
      sb.textContent = item.status || (item.origin === 'device-r1' ? 'On SP-1' : 'Ready');
      tdStatus.appendChild(sb);

      const tdAct = document.createElement('td');
      tdAct.className = 'row-acts';
      const mkBtn = (txt, title, fn, disabled = false) => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = 'btn small icon'; b.textContent = txt; b.title = title; b.disabled = disabled;
        b.addEventListener('click', fn);
        return b;
      };
      tdAct.appendChild(mkBtn('↑', 'Move up', () => {
        if (idx === 0) return;
        const [x] = queue.splice(idx, 1); queue.splice(idx - 1, 0, x);
        if (queue.some((q) => q.origin === 'device-r1')) deviceDirty = true;
        renderQueue();
      }, idx === 0));
      tdAct.appendChild(mkBtn('↓', 'Move down', () => {
        if (idx >= queue.length - 1) return;
        const [x] = queue.splice(idx, 1); queue.splice(idx + 1, 0, x);
        if (queue.some((q) => q.origin === 'device-r1')) deviceDirty = true;
        renderQueue();
      }, idx >= queue.length - 1));
      if (item.origin === 'local' && item.encodedStreams && item.encodedStreams.length === 1) {
        tdAct.appendChild(mkBtn('⬇', 'Download encoded file', () => {
          const blob = new Blob([item.encodedStreams[0]], { type: 'application/octet-stream' });
          const a = document.createElement('a');
          a.href = URL.createObjectURL(blob);
          a.download = `${item.title || 'track'}.${item.ext}`;
          a.click();
          setTimeout(() => URL.revokeObjectURL(a.href), 1500);
        }));
      }
      tdAct.appendChild(mkBtn('×', 'Remove', () => {
        const [removed] = queue.splice(idx, 1);
        if (removed && removed.origin === 'device-r1') deviceDirty = true;
        renderQueue();
      }));

      tr.append(tdMeta, tdKind, tdSize, tdStatus, tdAct);
      body.appendChild(tr);
    });
  }

  async function ingestFiles(fileList) {
    const files = Array.from(fileList || []);
    if (!files.length) return;
    const C = window.SP1Codecs;
    const targetCodec = $('selCodec').value;
    const headroomOn = $('chkHeadroom').checked;
    const sp1fCard = $('sp1fInspector');
    let added = 0;

    for (const f of files) {
      const head = new Uint8Array(await f.slice(0, Math.min(f.size, 65536)).arrayBuffer());
      if (/\.(img|bin)$/i.test(f.name) && f.size >= 1024) {
        const cat = C.parseSp1fCatalog(head);
        if (cat) {
          sp1fCard.hidden = false;
          $('sp1fBody').textContent = `Read-only SP1F v${cat.version} image — ${cat.songs.length} track(s): ` +
            cat.songs.map((s) => s.name).join(', ');
          setStatus(`Inspected read-only SP1F v${cat.version} image (${cat.songs.length} tracks).`, 'ok');
          continue;
        }
      }

      if (/\.zip$/i.test(f.name)) {
        try {
          const entries = await C.extractZipEntries(await f.arrayBuffer());
          const audioEntries = entries.filter((e) => /\.(wav|qoa|mp3|flac|m4a)$/i.test(e.name));
          if (audioEntries.length === 4) {
            const at = parseArtistTitle(f.name);
            const ptList = !headroomOn ? audioEntries.map((e) => C.inspectPassthrough(e.name, e.data.subarray(0, Math.min(e.data.length, 65536)), e.data.length)) : [null];
            const allPt = ptList.length === 4 && ptList.every((p) => p && p.codec === ptList[0].codec && (!p.onlyWhenTargetMatches || p.codec === targetCodec));
            if (allPt) {
              queue.push({
                id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
                isStem: true, stemWav: false, channels: ptList[0].channels, bitsPerSample: ptList[0].bitsPerSample,
                sampleRate: 48000, totalFrames: Math.max(...ptList.map((p) => p.totalFrames)),
                sourceFiles: [], encodedStreams: audioEntries.map((e) => e.data),
                codec: ptList[0].codec, ext: ptList[0].ext, blockParam: ptList[0].blockParam || 0,
                passthrough: true, status: 'Ready (Pass-through)', statusTone: 'pass'
              });
            } else {
              queue.push({
                id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
                isStem: true, stemWav: false, channels: 2, bitsPerSample: 16,
                sampleRate: 48000, totalFrames: 0,
                sourceFiles: audioEntries.map((e) => new File([e.data], e.name.split('/').pop())),
                encodedStreams: null, passthrough: false, status: 'Ready (4-stem ZIP)', statusTone: 'pending'
              });
            }
            added++;
          } else {
            for (const ae of audioEntries) {
              const base = ae.name.split('/').pop();
              const at = parseArtistTitle(base);
              queue.push({
                id: seqId++, origin: 'local', name: base, artist: at.artist, title: at.title,
                isStem: false, stemWav: false, channels: 2, bitsPerSample: 16,
                sampleRate: 48000, totalFrames: 0,
                sourceFiles: [new File([ae.data], base)], encodedStreams: null,
                passthrough: false, status: 'Queued', statusTone: 'pending'
              });
              added++;
            }
          }
        } catch (err) {
          setStatus(`ZIP rejected: ${err.message}`, 'warn');
        }
        continue;
      }

      if (/\.wav$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        const wh = C.parseWavHeader(head);
        if (wh && (wh.channels === 8 || wh.channels === 4)) {
          queue.push({
            id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
            isStem: true, stemWav: true, channels: wh.channels === 8 ? 2 : 1,
            bitsPerSample: 16, sampleRate: 48000,
            totalFrames: Math.round(wh.totalFrames * (48000 / wh.sampleRate)),
            sourceFiles: [f], encodedStreams: null, passthrough: false,
            status: `Ready (${wh.channels}-ch stem WAV)`, statusTone: 'pending'
          });
          added++;
          continue;
        }
        const pt = !headroomOn ? C.inspectPassthrough(f.name, head, f.size) : null;
        if (pt && (!pt.onlyWhenTargetMatches || pt.codec === targetCodec)) {
          const full = new Uint8Array(await f.arrayBuffer());
          queue.push({
            id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
            isStem: false, stemWav: false, channels: pt.channels, bitsPerSample: pt.bitsPerSample,
            sampleRate: 48000, totalFrames: pt.totalFrames,
            sourceFiles: [f], encodedStreams: [full],
            codec: pt.codec, ext: pt.ext, blockParam: pt.blockParam || 0,
            passthrough: true, status: 'Ready (Pass-through)', statusTone: 'pass'
          });
          added++;
          continue;
        }
        queue.push({
          id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
          isStem: false, stemWav: false, channels: wh ? Math.min(2, wh.channels) : 2,
          bitsPerSample: 16, sampleRate: 48000, totalFrames: wh ? wh.totalFrames : 0,
          sourceFiles: [f], encodedStreams: null, passthrough: false,
          status: 'Queued', statusTone: 'pending'
        });
        added++;
        continue;
      }

      if (/\.(qoa|flac)$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        const pt = !headroomOn ? C.inspectPassthrough(f.name, head, f.size) : null;
        if (pt) {
          const full = new Uint8Array(await f.arrayBuffer());
          queue.push({
            id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
            isStem: false, stemWav: false, channels: pt.channels, bitsPerSample: pt.bitsPerSample,
            sampleRate: 48000, totalFrames: pt.totalFrames,
            sourceFiles: [f], encodedStreams: [full],
            codec: pt.codec, ext: pt.ext, blockParam: pt.blockParam || 0,
            passthrough: true, status: 'Ready (Pass-through)', statusTone: 'pass'
          });
          added++;
          continue;
        }
        queue.push({
          id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
          isStem: false, stemWav: false, channels: 2, bitsPerSample: 16,
          sampleRate: 48000, totalFrames: 0,
          sourceFiles: [f], encodedStreams: null, passthrough: false,
          status: 'Queued', statusTone: 'pending'
        });
        added++;
        continue;
      }

      if (/\.(mp3|m4a|ogg)$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        queue.push({
          id: seqId++, origin: 'local', name: f.name, artist: at.artist, title: at.title,
          isStem: false, stemWav: false, channels: 2, bitsPerSample: 16,
          sampleRate: 48000, totalFrames: 0,
          sourceFiles: [f], encodedStreams: null, passthrough: false,
          status: 'Queued', statusTone: 'pending'
        });
        added++;
      }
    }
    if (added > 0) {
      setStatus(`Added ${added} track(s). Click Convert New or Sync to SP-1.`, 'ok');
    }
    renderQueue();
  }

  async function encodeOneStream(file, codec, isStem, headroomDb) {
    const dec = await decodeAudioFile(file);
    const w = await ensureWorker();
    const id = seqId++;
    return new Promise((resolve, reject) => {
      pendingEnc.set(id, { resolve, reject });
      w.postMessage({
        type: 'encode', id, codec, isStem, headroomDb,
        sampleRate: dec.sampleRate, channels: dec.channels,
        samplesBuffer: dec.samples.buffer
      }, [dec.samples.buffer]);
    });
  }

  async function encodeMultiStemWav(file, codec, headroomDb) {
    const wavAb = await file.arrayBuffer();
    const w = await ensureWorker();
    const id = seqId++;
    return new Promise((resolve, reject) => {
      pendingEnc.set(id, { resolve, reject });
      w.postMessage({ type: 'encodeWavMulti', id, codec, headroomDb, wavBuffer: wavAb }, [wavAb]);
    });
  }

  async function encodeAll() {
    const codec = $('selCodec').value;
    const headroomDb = $('chkHeadroom').checked ? -3 : 0;
    const pending = queue.filter((q) => q.origin === 'local' && (!q.encodedStreams || !q.encodedStreams.length));
    if (!pending.length) return true;
    setStatus(`Converting ${pending.length} track(s) to ${codec.toUpperCase()} (${headroomDb} dB headroom)...`);
    for (const item of pending) {
      item.status = item.stemWav ? 'Splitting 4 stems...' : 'Converting...';
      item.statusTone = 'pending';
      renderQueue();
      try {
        if (item.stemWav) {
          const res = await encodeMultiStemWav(item.sourceFiles[0], codec, headroomDb);
          item.encodedStreams = res.buffers.map((b) => new Uint8Array(b));
          item.codec = res.codec; item.ext = res.ext; item.channels = res.channels;
          item.totalFrames = res.totalFrames; item.blockParam = res.blockParam;
          item.bitsPerSample = res.codec === 'ima' ? 4 : 16;
          item.status = 'Ready (4-stem)';
        } else {
          const streams = [];
          let ext = codec;
          let totalFrames = 0;
          let ch = 2;
          let bp = 0;
          for (const sf of item.sourceFiles) {
            const res = await encodeOneStream(sf, codec, item.isStem, headroomDb);
            streams.push(new Uint8Array(res.buffer));
            ext = res.ext; ch = res.channels; bp = res.blockParam;
            if (res.totalFrames > totalFrames) totalFrames = res.totalFrames;
          }
          item.encodedStreams = streams;
          item.codec = codec; item.ext = ext; item.channels = ch;
          item.totalFrames = totalFrames; item.blockParam = bp;
          item.bitsPerSample = codec === 'ima' ? 4 : 16;
          item.status = 'Converted';
        }
        item.statusTone = 'pass';
      } catch (err) {
        item.status = `Error: ${err.message}`;
        item.statusTone = 'err';
        setStatus(`Failed converting ${item.title}: ${err.message}`, 'warn');
        renderQueue();
        return false;
      }
      renderQueue();
    }
    setStatus('Conversion complete. Click Sync to SP-1 or Download R1 Package.', 'ok');
    return true;
  }

  function buildPlan(options = {}) {
    const C = window.SP1Codecs;
    const preserveStock = $('chkPreserveStock').checked;
    const wipeR1 = Boolean(options.wipeR1);
    const hasDevR1 = Boolean(deviceState && deviceState.r1);
    const incremental = hasDevR1 && !wipeR1;
    const wipeStock = incremental ? deviceState.r1.wipeStock : !preserveStock;
    const stockLenSec = deviceState && deviceState.stock ? deviceState.stock.albumLenSectors : 0;

    let curLba = incremental
      ? Math.max(deviceState.r1.dataNextLba512, C.R1_DATA_BASE_WIPED_LBA)
      : (wipeStock ? C.R1_DATA_BASE_WIPED_LBA : Math.max(C.R1_DATA_BASE_WIPED_LBA, stockLenSec * 16));
    const seqGen = incremental ? ((deviceState.r1.seqGen || 0) + 1) : ((hasDevR1 ? deviceState.r1.seqGen : 0) + 1);

    const placements = [];
    const entries = [];
    for (const item of queue) {
      if (item.origin === 'device-r1') {
        if (wipeR1) continue;
        entries.push({
          codec: item.codec,
          streamCount: item.streamCount || 1,
          channelsPerStr: item.channels || 2,
          bitsPerSample: item.bitsPerSample || 16,
          sampleRate: item.sampleRate || 48000,
          totalFrames: item.totalFrames || 0,
          blockParam: item.blockParam || 0,
          bpmX100: item.bpmX100 || 0,
          streamLba512: item.streamLba512,
          streamBytes: item.streamBytes,
          artist: item.artist,
          title: item.title,
          flags: item.flags || 0
        });
      } else {
        if (!item.encodedStreams || !item.encodedStreams.length) {
          throw new Error(`Track "${item.title}" is not encoded yet.`);
        }
        const lbas = [0, 0, 0, 0];
        const sizes = [0, 0, 0, 0];
        item.encodedStreams.forEach((u8, i) => {
          lbas[i] = curLba;
          sizes[i] = u8.length;
          placements.push({ lba: curLba, data: u8 });
          curLba += Math.ceil(u8.length / 512);
        });
        entries.push({
          codec: item.codec,
          streamCount: item.encodedStreams.length,
          channelsPerStr: item.channels,
          bitsPerSample: item.bitsPerSample || (item.codec === 'ima' ? 4 : 16),
          sampleRate: 48000,
          totalFrames: item.totalFrames,
          blockParam: item.blockParam || 0,
          bpmX100: 0,
          streamLba512: lbas,
          streamBytes: sizes,
          artist: item.artist,
          title: item.title
        });
      }
    }
    if (curLba > C.R1_SB_PRIMARY_LBA) {
      throw new Error('Not enough free space on SP-1 eMMC. Enable "Start fresh" to reclaim deleted tracks.');
    }
    const sb = C.buildR1Superblock(entries, {
      seqGen,
      wipeStock,
      stockAlbumLenSectors: stockLenSec,
      dataNextLba512: curLba
    });
    return { sb, placements, entries, wipeStock, incremental };
  }

  function exportLocalImage() {
    try {
      const { sb, placements } = buildPlan({ wipeR1: true });
      const blob = new Blob([sb, ...placements.map((p) => p.data)], { type: 'application/octet-stream' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = 'dub-special-r1-superblock.bin';
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
      setStatus('Exported R1 superblock + streams.', 'ok');
    } catch (err) {
      setStatus(err.message, 'warn');
    }
  }

  async function loadInventoryFromDevice(transport) {
    setStatus('Reading SP-1 eMMC catalog...');
    const inv = await window.SP1R1tx.readDeviceInventory(transport);
    deviceState = inv;
    deviceDirty = false;
    const localOnly = queue.filter((q) => q.origin === 'local');
    const devItems = [];
    if (inv.r1 && inv.r1.songs) {
      for (const s of inv.r1.songs) {
        devItems.push({
          id: seqId++, origin: 'device-r1', name: s.title, artist: s.artist, title: s.title,
          isStem: s.streamCount === 4, stemWav: false, streamCount: s.streamCount,
          channels: s.channelsPerStr, bitsPerSample: s.bitsPerSample, sampleRate: s.sampleRate,
          totalFrames: s.totalFrames, streamLba512: s.streamLba512, streamBytes: s.streamBytes,
          codec: s.codec, blockParam: s.blockParam, bpmX100: s.bpmX100, flags: s.flags,
          encodedStreams: null, status: 'On SP-1', statusTone: 'on-device'
        });
      }
    }
    queue = [...devItems, ...localOnly];
    renderQueue();
    if (inv.r1) {
      setStatus(`Synced SP-1 — ${inv.r1.numSongs} R1 track(s) loaded. Drop more files to append, or reorder/rename directly.`, 'ok');
    } else if (inv.stock) {
      setStatus(`Connected — no R1 index yet. Detected factory album (${inv.stock.numSongs} tracks). Drop audio to add tracks.`, 'ok');
    } else if (inv.sp1f) {
      setStatus(`Connected — detected read-only SP1F v${inv.sp1f.version} (${inv.sp1f.songs.length} tracks).`, 'ok');
    } else {
      setStatus('Connected — SP-1 eMMC is ready with no R1 tracks yet.', 'ok');
    }
  }

  async function transferToDevice() {
    if (!activeTransport) { setStatus('Connect SP-1 in Transfer Mode first.', 'warn'); return; }
    const ok = await encodeAll();
    if (!ok) return;
    try {
      const wipeR1 = Boolean($('chkWipeR1') && $('chkWipeR1').checked);
      const { sb, placements, wipeStock } = buildPlan({ wipeR1 });
      if (placements.length === 0) {
        setStatus('Updating R1 superblock (metadata / order only)...');
      } else {
        for (let i = 0; i < placements.length; i++) {
          const p = placements[i];
          await window.SP1R1tx.writeBlobChunked(activeTransport, p.lba, p.data, (done, total) => {
            setStatus(`Uploading stream ${i + 1}/${placements.length} (LBA ${p.lba}): ${Math.round((done / total) * 100)}%`);
          });
        }
      }
      const flags = wipeStock ? 0 : window.SP1R1tx.R1TX_FLAG_PRESERVE_STOCK;
      const r = await activeTransport.transact(window.SP1R1tx.R1TX_CMD.WRITE_SUPERBLOCK, sb, flags);
      if (r.status !== 0) throw new Error(`WRITE_SUPERBLOCK rejected (status ${r.status})`);
      // Promote uploaded local tracks and re-read exact superblock state from SP-1
      queue = queue.filter((q) => q.origin === 'device-r1');
      if ($('chkWipeR1')) $('chkWipeR1').checked = false;
      await loadInventoryFromDevice(activeTransport);
      setStatus(placements.length === 0
        ? 'Updated track order / names on SP-1 in place.'
        : 'Synced tracks and committed R1 superblock atomically to SP-1.', 'ok');
    } catch (err) {
      setStatus(`Transfer error: ${err.message}`, 'warn');
    }
  }

  function wireUi() {
    const themeBtn = $('btnTheme');
    if (themeBtn) {
      const sync = () => {
        const dark = document.documentElement.dataset.theme === 'dark';
        themeBtn.setAttribute('aria-pressed', String(dark));
      };
      sync();
      themeBtn.addEventListener('click', () => {
        const next = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
        document.documentElement.dataset.theme = next;
        try { localStorage.setItem('sp1_theme', next); } catch (_e) {}
        sync();
      });
    }

    if (window.SP1I18n) {
      window.SP1I18n.ready({ narration: false }).then(() => {
        window.SP1I18n.mountLangSelector($('langBtn'), $('langMenu'), { narration: false });
        window.SP1I18n.applyDom(document.body);
        window.SP1I18n.watchDom(document.body);
      });
    }

    const dropZone = $('dropZone');
    const fileInput = $('fileInput');
    if (dropZone && fileInput) {
      dropZone.addEventListener('click', () => fileInput.click());
      dropZone.addEventListener('keydown', (e) => {
        if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); fileInput.click(); }
      });
      dropZone.addEventListener('dragover', (e) => { e.preventDefault(); dropZone.classList.add('is-drag'); });
      dropZone.addEventListener('dragleave', () => dropZone.classList.remove('is-drag'));
      dropZone.addEventListener('drop', (e) => {
        e.preventDefault(); dropZone.classList.remove('is-drag');
        if (e.dataTransfer && e.dataTransfer.files) ingestFiles(e.dataTransfer.files);
      });
      fileInput.addEventListener('change', () => { ingestFiles(fileInput.files); fileInput.value = ''; });
    }

    $('btnEncodeAll').addEventListener('click', encodeAll);
    $('btnExportImg').addEventListener('click', exportLocalImage);
    $('btnTransfer').addEventListener('click', transferToDevice);
    if ($('chkWipeR1')) $('chkWipeR1').addEventListener('change', renderQueue);

    $('btnConnectUsb').addEventListener('click', async () => {
      try {
        if (activeTransport) await activeTransport.close();
        const t = new window.SP1R1tx.WebUsbR1txTransport();
        await t.connect();
        activeTransport = t;
        deviceState = null;
        renderQueue();
        try {
          await loadInventoryFromDevice(t);
        } catch (invErr) {
          setStatus(`Connected, but failed to read SP-1 catalog: ${invErr.message}. You can still click Exit Transfer Mode.`, 'warn');
        }
      } catch (err) {
        activeTransport = null;
        deviceState = null;
        renderQueue();
        setStatus(err.message, 'warn');
      }
    });
    $('btnConnectWs').addEventListener('click', async () => {
      try {
        if (activeTransport) await activeTransport.close();
        const t = new window.SP1R1tx.WsR1txTransport();
        await t.connect();
        activeTransport = t;
        deviceState = null;
        renderQueue();
        try {
          await loadInventoryFromDevice(t);
        } catch (invErr) {
          setStatus(`Connected, but failed to read SP-1 catalog: ${invErr.message}. You can still click Exit Transfer Mode.`, 'warn');
        }
      } catch (err) {
        activeTransport = null;
        deviceState = null;
        renderQueue();
        setStatus(err.message, 'warn');
      }
    });
    $('btnEnterXfer').addEventListener('click', async () => {
      try {
        await window.SP1R1tx.requestEnterTransferViaWebHid();
        setStatus('Sent Enter Transfer command — wait 2 s then click Connect SP-1 (WebUSB).', 'ok');
      } catch (err) { setStatus(err.message, 'warn'); }
    });
    $('btnExitXfer').addEventListener('click', async () => {
      if (!activeTransport) return;
      try {
        await window.SP1R1tx.exitTransferMode(activeTransport);
        activeTransport = null;
        deviceState = null;
        deviceDirty = false;
        queue = queue.filter((q) => q.origin === 'local');
        renderQueue();
        setStatus('Exited Transfer Mode — SP-1 rebooted cleanly.', 'ok');
      } catch (err) {
        activeTransport = null;
        deviceState = null;
        renderQueue();
        setStatus(`Exit Transfer Mode: ${err.message}`, 'warn');
      }
    });

    renderQueue();
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', wireUi);
  else wireUi();
})();
