/*
 * (   (  ( dub+special )  )   ) — /convert v2 Read-First Sync Manager & Pure-JS Converter
 *
 * Features:
 *   - Guided 1-button Connect SP-1 wizard (paired auto-probe, WebHID -> Transfer Mode -> WebUSB)
 *   - Full Factory Album (ALBUM_PRESENT) + R1 + SP1F inventory & 4-segment storage bar
 *   - Multi-worker pool (2-4 workers) with parallel 4-stem encoding & live progress/ETA/Cancel
 *   - Safe Keep-Factory-Album default with inline wipe confirmation & soft-delete Undo
 *   - Focus-preserving inline Title/Artist editing (27-byte UTF-8 counter) + drag reorder
 *   - Local audio & 4-stem mute audition via shared AudioContext
 *   - Collapsible Activity & USB Debug Console with Copy Support Bundle & .log export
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

  // ---- State ----
  let queue = [];
  // item: { id, origin: 'local'|'device-r1', name, artist, title, isStem, stemWav,
  //   streamCount, channels, bitsPerSample, sampleRate, totalFrames, sourceFiles,
  //   passthroughFile, encodedStreams, streamLba512, streamBytes, codec, ext,
  //   blockParam, bpmX100, flags, passthrough, status, statusTone, progressPct,
  //   pendingDelete, edited, encError, encVersion }
  let seqId = 1;
  let encodeVersion = 1;
  let activeTransport = null;
  let deviceState = null; // { cap, r1, stock, sp1f }
  let factoryWipeConfirmed = false;
  let factoryExpanded = null; // auto-decide on connect
  let activeOp = null; // { kind: 'encode'|'sync', abortCtrl, startedMs, done, total }
  let dragSrcId = null;

  // Multi-worker pool
  const POOL_SIZE = Math.min(Math.max(2, (navigator.hardwareConcurrency || 4) - 1), 4);
  let workers = []; // { w, ready, busy, jobId }
  let workerJobs = []; // FIFO { job, resolve, reject }
  let pendingWorkerMap = new Map(); // jobId -> { resolve, reject, onProgress, workerSlot }
  let workerPoolInit = false;

  // Audition player
  let audioCtx = null;
  let activeAudio = null; // { itemId, sources: [], gains: [], muted: [false,false,false,false] }

  // Debug console ring buffer (max 500 entries)
  const LOG_CAP = 500;
  let logEntries = [];
  let logFilter = 'all';
  let logOpen = false;
  let warnErrCount = 0;

  // ---- Debug Console ----
  function fmtTime(d) {
    const pad = (n, w = 2) => String(n).padStart(w, '0');
    return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}`;
  }

  function addLog(level, cat, msg) {
    const entry = { ts: fmtTime(new Date()), level: level || 'info', cat: cat || 'SYS', msg: String(msg || '') };
    logEntries.push(entry);
    if (logEntries.length > LOG_CAP) logEntries.shift();
    if (level === 'warn' || level === 'error') warnErrCount++;
    updateConsoleHeader();
    if (logOpen) appendLogLine(entry);
  }

  function matchesLogFilter(e) {
    if (logFilter === 'all') return true;
    if (logFilter === 'usb') return e.cat === 'USB' || e.cat === 'HID' || e.cat === 'R1TX' || e.cat === 'INV';
    if (logFilter === 'codec') return e.cat === 'CODEC';
    if (logFilter === 'error') return e.level === 'warn' || e.level === 'error' || e.cat === 'ERR';
    return true;
  }

  function updateConsoleHeader() {
    const title = $('consoleTitle');
    const summary = $('consoleSummary');
    if (title) title.textContent = `${logOpen ? '▾' : '▸'} Activity & USB Console`;
    if (summary) {
      const last = logEntries[logEntries.length - 1];
      const warnTxt = warnErrCount > 0 ? ` · ${warnErrCount} warning/error` : '';
      summary.textContent = last ? `Last: [${last.cat}] ${last.msg.slice(0, 64)}${warnTxt}` : 'Idle · 0 events';
    }
  }

  function appendLogLine(e) {
    const logEl = $('consoleLog');
    if (!logEl || !matchesLogFilter(e)) return;
    const atBottom = logEl.scrollHeight - logEl.scrollTop - logEl.clientHeight < 36;
    const row = document.createElement('div');
    row.className = `log-line ${e.level}`;
    const ts = document.createElement('span'); ts.className = 'log-ts'; ts.textContent = e.ts;
    const cat = document.createElement('span'); cat.className = `log-cat ${e.cat}`; cat.textContent = `[${e.cat}]`;
    const msg = document.createElement('span'); msg.className = 'log-msg'; msg.textContent = e.msg;
    row.append(ts, cat, msg);
    logEl.appendChild(row);
    while (logEl.children.length > LOG_CAP) logEl.removeChild(logEl.firstChild);
    if (atBottom) logEl.scrollTop = logEl.scrollHeight;
  }

  function renderFullLog() {
    const logEl = $('consoleLog');
    if (!logEl) return;
    logEl.innerHTML = '';
    for (const e of logEntries) appendLogLine(e);
    logEl.scrollTop = logEl.scrollHeight;
  }

  function buildSupportBundle() {
    const cap = deviceState ? deviceState.cap : null;
    const r1 = deviceState ? deviceState.r1 : null;
    const stock = deviceState ? deviceState.stock : null;
    const lines = [
      '=== dub+special /convert Support Log ===',
      `Time: ${new Date().toISOString()}`,
      `UA: ${navigator.userAgent}`,
      `WebUSB: ${Boolean(navigator.usb)} | WebHID: ${Boolean(navigator.hid)} | Workers: ${POOL_SIZE}`,
      `Codec: ${$('selCodec') ? $('selCodec').value : '?'} | Headroom: ${$('chkHeadroom') && $('chkHeadroom').checked ? '-3 dB' : '0 dB'}`,
      cap ? `Device cap: usable=${((cap.primaryLba - 16) * 512 / (1024 ** 3)).toFixed(2)} GB maxSongs=${cap.maxSongs} sbVer=${cap.sbVersion} ready=${cap.emmcReady}` : 'Device cap: disconnected',
      r1 ? `R1 index: seqGen=${r1.seqGen} songs=${r1.numSongs} wipeStock=${r1.wipeStock} dataNextLba=${r1.dataNextLba512}` : 'R1 index: none',
      stock ? `Factory album: ${stock.numSongs} tracks (${fmtBytes(stock.albumBytes)}) endMarker=${stock.endMarkerValid}` : 'Factory album: none',
      '--- Events ---',
      ...logEntries.map((e) => `[${e.ts}] [${e.cat}] (${e.level}) ${e.msg}`)
    ];
    return lines.join('\n');
  }

  // ---- Helpers ----
  function setStatus(msg, tone = '', showLogLink = false) {
    const el = $('convStatus');
    const txt = $('convStatusText');
    const link = $('btnInspectLog');
    if (txt) txt.textContent = msg;
    if (el) el.className = 'status-banner' + (tone ? ` ${tone}` : '');
    if (link) link.hidden = !showLogLink;
    if (tone === 'warn') addLog('warn', 'SYS', msg);
  }

  function fmtBytes(n) {
    if (!n || n <= 0) return '0 B';
    if (n < 1024) return `${n} B`;
    if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
    if (n < 1024 * 1024 * 1024) return `${(n / (1024 * 1024)).toFixed(2)} MB`;
    return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GB`;
  }

  function fmtDur(frames, sr) {
    if (!frames || !sr) return '';
    const sec = Math.max(0, Math.round(frames / sr));
    return `${Math.floor(sec / 60)}:${String(sec % 60).padStart(2, '0')}`;
  }

  function fmtEta(sec) {
    if (!isFinite(sec) || sec <= 0.5) return '';
    if (sec < 60) return `~${Math.ceil(sec)} s left`;
    return `~${Math.floor(sec / 60)}m ${String(Math.ceil(sec % 60)).padStart(2, '0')}s left`;
  }

  function parseArtistTitle(name) {
    const clean = String(name || 'Untitled').replace(/\.[^.]+$/, '').trim();
    const dash = clean.indexOf(' - ');
    if (dash > 0) return { artist: clean.slice(0, dash).trim(), title: clean.slice(dash + 3).trim() };
    return { artist: 'Unknown', title: clean };
  }

  function layoutLabel(item) {
    if (item.isStem) return item.channels === 1 ? '4-Stem · Mono' : '4-Stem';
    return item.channels === 1 ? 'Mono' : 'Stereo';
  }

  function getSharedAudioCtx() {
    if (!audioCtx || audioCtx.state === 'closed') {
      const AC = window.AudioContext || window.webkitAudioContext;
      audioCtx = new AC({ sampleRate: 48000 });
    }
    return audioCtx;
  }

  function stopAudition() {
    if (!activeAudio) return;
    for (const s of activeAudio.sources) {
      try { s.stop(); s.disconnect(); } catch (_e) {}
    }
    activeAudio = null;
    document.querySelectorAll('.audition-btn').forEach((b) => { b.textContent = '▶'; b.title = 'Preview audio'; });
    document.querySelectorAll('.stem-strip').forEach((el) => { el.hidden = true; });
  }

  async function toggleAudition(item) {
    if (activeAudio && activeAudio.itemId === item.id) {
      stopAudition();
      return;
    }
    stopAudition();
    if (item.origin !== 'local' || !item.sourceFiles || !item.sourceFiles.length) return;
    try {
      const ctx = getSharedAudioCtx();
      if (ctx.state === 'suspended') await ctx.resume();
      const sources = [];
      const gains = [];
      const muted = [false, false, false, false];
      const now = ctx.currentTime + 0.03;

      if (item.stemWav && item.sourceFiles[0]) {
        const ab = await item.sourceFiles[0].arrayBuffer();
        const dec = window.SP1Codecs.decodeWavMultichannel(new Uint8Array(ab));
        const chPer = dec.channels === 8 ? 2 : 1;
        const maxDur = Math.min(dec.totalFrames, 48000 * 30);
        for (let s = 0; s < 4; s++) {
          const buf = ctx.createBuffer(chPer, maxDur, 48000);
          for (let c = 0; c < chPer; c++) {
            buf.getChannelData(c).set(dec.channelData[s * chPer + c].subarray(0, maxDur));
          }
          const src = ctx.createBufferSource();
          src.buffer = buf;
          const g = ctx.createGain();
          src.connect(g).connect(ctx.destination);
          src.start(now);
          sources.push(src);
          gains.push(g);
        }
      } else {
        for (let s = 0; s < item.sourceFiles.length; s++) {
          const ab = await item.sourceFiles[s].arrayBuffer();
          const buf = await ctx.decodeAudioData(ab);
          const src = ctx.createBufferSource();
          src.buffer = buf;
          const g = ctx.createGain();
          src.connect(g).connect(ctx.destination);
          src.start(now);
          sources.push(src);
          gains.push(g);
        }
      }
      activeAudio = { itemId: item.id, sources, gains, muted };
      if (sources[0]) {
        sources[0].onended = () => {
          if (activeAudio && activeAudio.itemId === item.id) stopAudition();
        };
      }
      const btn = document.querySelector(`.audition-btn[data-id="${item.id}"]`);
      if (btn) { btn.textContent = '■'; btn.title = 'Stop preview'; }
      const strip = document.querySelector(`.stem-strip[data-id="${item.id}"]`);
      if (strip && item.isStem && gains.length === 4) {
        strip.hidden = false;
        [...strip.querySelectorAll('.stem-btn')].forEach((sb, idx) => sb.classList.toggle('is-muted', false));
      }
    } catch (err) {
      setStatus(`Preview unavailable for "${item.title}": ${err.message}`, 'warn');
    }
  }

  // ---- Codec Size Guidance ----
  function updateCodecHint() {
    const el = $('codecHint');
    if (!el) return;
    const codec = $('selCodec').value;
    const map = {
      qoa: '~2.3 MB/min stereo · ~9.2 MB/min 4-stem (best balance)',
      flac: '~5.2 MB/min stereo · ~20.8 MB/min 4-stem (0 LSB lossless)',
      ima: '~2.9 MB/min stereo · ~11.6 MB/min 4-stem (larger & noisier than QOA)',
      wav: '~11.5 MB/min stereo · ~46.1 MB/min 4-stem (uncompressed)'
    };
    el.textContent = map[codec] || '';
  }

  // ---- Storage Policy & Calculations ----
  function getEffectiveWipeStock() {
    if (deviceState && deviceState.r1 && deviceState.r1.wipeStock && !$('chkWipeR1').checked) return true;
    if (!deviceState || !deviceState.stock) return !$('chkPreserveStock').checked;
    return !$('chkPreserveStock').checked && factoryWipeConfirmed;
  }

  function computeStorageStats() {
    const C = window.SP1Codecs;
    const cap = deviceState ? deviceState.cap : null;
    const usable = cap ? Math.max(1, (cap.primaryLba - C.R1_DATA_BASE_WIPED_LBA) * 512) : 0;
    const hasStock = Boolean(deviceState && deviceState.stock);
    const wipeStock = getEffectiveWipeStock();
    const wipeR1 = Boolean($('chkWipeR1') && $('chkWipeR1').checked);
    const factoryBytes = (hasStock && !wipeStock) ? deviceState.stock.albumBytes : 0;
    const factoryCount = (hasStock && !wipeStock) ? deviceState.stock.numSongs : 0;

    let r1LiveBytes = 0;
    let r1DeletedBytes = 0;
    let r1KeptCount = 0;
    for (const q of queue) {
      if (q.origin !== 'device-r1') continue;
      const sz = (q.streamBytes || []).reduce((a, b) => a + (b || 0), 0);
      if (wipeR1 || q.pendingDelete) r1DeletedBytes += sz;
      else { r1LiveBytes += sz; r1KeptCount++; }
    }
    let queuedBytes = 0;
    let localCount = 0;
    for (const q of queue) {
      if (q.origin !== 'local') continue;
      localCount++;
      if (q.encodedStreams && q.encodedStreams.length) {
        queuedBytes += q.encodedStreams.reduce((a, b) => a + b.byteLength, 0);
      } else if (q.passthroughSize) {
        queuedBytes += q.passthroughSize;
      } else if (q.totalFrames > 0) {
        const bpsMap = { qoa: 3.2, ima: 4.0, flac: 8.5, wav: 16.0 };
        const rate = bpsMap[$('selCodec').value] || 3.2;
        const ch = (q.isStem ? 4 : 1) * (q.channels || 2);
        queuedBytes += Math.round((q.totalFrames * ch * rate) / 8);
      }
    }
    const baseNextBytes = (deviceState && deviceState.r1 && !wipeR1)
      ? Math.max(0, (deviceState.r1.dataNextLba512 - C.R1_DATA_BASE_WIPED_LBA) * 512)
      : r1LiveBytes;
    const reclaimBytes = (!wipeR1 && baseNextBytes > r1LiveBytes) ? (baseNextBytes - r1LiveBytes) : r1DeletedBytes;
    const usedTotal = (hasStock && !wipeStock ? factoryBytes : 0) + r1LiveBytes + queuedBytes;
    const freeBytes = cap ? Math.max(0, usable - usedTotal - (wipeR1 ? 0 : Math.max(0, baseNextBytes - r1LiveBytes - r1DeletedBytes))) : 0;
    const totalTracks = factoryCount + r1KeptCount + localCount;
    const maxSongs = cap ? cap.maxSongs : C.R1_MAX_SONGS;
    const overflow = Boolean(cap && (usedTotal > usable || totalTracks > maxSongs));
    return {
      cap, usable, factoryBytes, factoryCount, r1LiveBytes, reclaimBytes, queuedBytes,
      freeBytes, totalTracks, maxSongs, overflow, wipeStock, wipeR1
    };
  }

  function updateStorageAndFooterUi() {
    const badge = $('sp1ConnBadge');
    const sub = $('deviceSubText');
    const smartBtn = $('btnConnectSmart');
    const bridgeToggle = $('btnBridgeToggle');
    const connBar = $('connectedBar');
    const exitBtn = $('btnExitXfer');
    const panel = $('storagePanel');
    const wipeWrap = $('wipeR1Wrap');
    const preserveWrap = $('preserveStockWrap');
    const preserveChk = $('chkPreserveStock');
    const preserveLbl = $('preserveStockLabel');

    if (!activeTransport) {
      badge.textContent = 'Disconnected';
      badge.className = 'conn-pill';
      sub.textContent = 'Connect your SP-1 to view stored & factory tracks, or drop audio below to convert offline.';
      smartBtn.hidden = !window.SP1R1tx.WebUsbR1txTransport.isSupported();
      bridgeToggle.hidden = false;
      connBar.hidden = true;
      exitBtn.disabled = true;
      panel.hidden = true;
      wipeWrap.hidden = true;
    } else {
      badge.textContent = `Connected (${activeTransport.name})`;
      badge.className = 'conn-pill live';
      sub.textContent = deviceState
        ? `${((deviceState.cap.primaryLba - 16) * 512 / (1024 ** 3)).toFixed(2)} GB eMMC ready · Atomic R1TX sync`
        : 'Connected — reading SP-1 catalog...';
      smartBtn.hidden = true;
      bridgeToggle.hidden = true;
      $('connectWizard').hidden = true;
      $('bridgePanel').hidden = true;
      connBar.hidden = false;
      exitBtn.disabled = Boolean(activeOp);
    }

    const st = computeStorageStats();
    if (deviceState && deviceState.cap) {
      panel.hidden = false;
      const pct = (v) => `${Math.min(100, (v / st.usable) * 100).toFixed(2)}%`;
      $('segFactory').style.width = pct(st.factoryBytes);
      $('segR1').style.width = pct(st.r1LiveBytes);
      $('segQueued').style.width = pct(st.queuedBytes);
      $('segReclaim').style.width = st.wipeR1 ? '0%' : pct(st.reclaimBytes);

      $('legFactory').innerHTML = `<i class="leg-dot factory"></i>Factory ${fmtBytes(st.factoryBytes)}`;
      $('legFactory').hidden = st.factoryBytes === 0;
      $('legR1').innerHTML = `<i class="leg-dot r1"></i>On SP-1 ${fmtBytes(st.r1LiveBytes)}`;
      $('legQueued').innerHTML = `<i class="leg-dot queued"></i>+Queued ${fmtBytes(st.queuedBytes)}`;
      $('legQueued').hidden = st.queuedBytes === 0;
      $('legReclaim').innerHTML = `<i class="leg-dot reclaim"></i>Reclaimable ${fmtBytes(st.reclaimBytes)}`;
      $('legReclaim').hidden = st.reclaimBytes === 0 || st.wipeR1;
      $('storageSpace').textContent = `${fmtBytes(st.freeBytes)} free`;
      $('storageCount').textContent = `${st.totalTracks} / ${st.maxSongs} tracks`;

      const warn = $('storageWarn');
      if (st.totalTracks > st.maxSongs) {
        warn.hidden = false;
        warn.textContent = `Track limit exceeded (${st.totalTracks} / ${st.maxSongs}). Remove ${st.totalTracks - st.maxSongs} track(s) before syncing.`;
      } else if (st.overflow) {
        warn.hidden = false;
        warn.textContent = `Not enough free space on SP-1 eMMC. Try QOA, remove tracks${st.reclaimBytes > 0 ? ', enable "Start fresh" to reclaim deleted space' : ''}${deviceState.stock ? ', or wipe the factory album' : ''}.`;
      } else {
        warn.hidden = true;
      }

      const hasR1 = Boolean(deviceState.r1 && deviceState.r1.numSongs > 0);
      wipeWrap.hidden = !hasR1;
      if (hasR1) {
        $('wipeR1Label').textContent = st.reclaimBytes > 0
          ? `Start fresh (wipe existing R1 tracks & reclaim ${fmtBytes(st.reclaimBytes)})`
          : 'Start fresh (wipe existing R1 tracks)';
      }

      // Preserve factory checkbox: locked when an incremental R1 layout already fixed it
      const lockedByIncremental = Boolean(deviceState.r1 && !st.wipeR1 && deviceState.stock);
      preserveWrap.hidden = Boolean(deviceState.r1 && deviceState.r1.wipeStock && !st.wipeR1);
      preserveChk.disabled = lockedByIncremental || Boolean(activeOp);
      if (deviceState.stock) {
        const mb = fmtBytes(deviceState.stock.albumBytes);
        preserveLbl.textContent = lockedByIncremental
          ? `Keep factory album (${mb} · locked during incremental sync; enable "Start fresh" to change)`
          : `Keep factory album (${deviceState.stock.numSongs} tracks · ${mb} — uncheck to wipe)`;
      } else {
        preserveLbl.textContent = 'Keep factory album (recommended safe default)';
      }
    }

    // Footer diff summary & buttons
    const localItems = queue.filter((q) => q.origin === 'local');
    const delCount = queue.filter((q) => q.origin === 'device-r1' && q.pendingDelete).length;
    const editCount = queue.filter((q) => q.origin === 'device-r1' && q.edited && !q.pendingDelete).length;
    const wipeNote = deviceState && deviceState.stock && st.wipeStock ? `wipe ${deviceState.stock.numSongs} factory` : '';
    const parts = [];
    if (localItems.length) parts.push(`+${localItems.length} to add`);
    if (editCount) parts.push(`${editCount} edited`);
    if (delCount) parts.push(`${delCount} to delete`);
    if (st.wipeR1) parts.push('wipe R1');
    if (wipeNote) parts.push(wipeNote);
    const hasChanges = parts.length > 0;
    $('syncDiffSummary').textContent = hasChanges ? `Changes: ${parts.join(' · ')}` : 'No pending changes.';

    const busy = Boolean(activeOp);
    $('btnTransfer').disabled = busy || !activeTransport || !hasChanges || st.overflow;
    $('btnExportImg').disabled = busy || localItems.length === 0;
    $('dropZone').classList.toggle('is-locked', busy);
    $('selCodec').disabled = busy;
    $('chkHeadroom').disabled = busy;
    if ($('chkWipeR1')) $('chkWipeR1').disabled = busy;
    if ($('btnRefresh')) $('btnRefresh').disabled = busy;
  }

  // ---- Factory Album Group Rendering ----
  function renderFactorySection() {
    const sec = $('factorySection');
    const tbody = $('factoryTableBody');
    const body = $('factoryBody');
    const btn = $('btnFactoryToggle');
    if (!deviceState || !deviceState.stock || !deviceState.stock.songs.length) {
      sec.hidden = true;
      return;
    }
    sec.hidden = false;
    const stock = deviceState.stock;
    const willWipe = getEffectiveWipeStock();
    if (factoryExpanded === null) {
      factoryExpanded = !(deviceState.r1 && deviceState.r1.numSongs > 0);
    }
    body.hidden = !factoryExpanded;
    btn.setAttribute('aria-expanded', String(factoryExpanded));
    $('factoryHeaderLabel').textContent = `${factoryExpanded ? '▾' : '▸'} Factory Album (${stock.numSongs} tracks · ${fmtBytes(stock.albumBytes)})`;
    const hBadge = $('factoryHeaderBadge');
    hBadge.textContent = willWipe ? 'Will Wipe on Sync' : (stock.endMarkerValid === false ? 'Header Only' : 'Protected');
    hBadge.className = `badge ${willWipe ? 'err' : 'factory'}`;

    tbody.innerHTML = '';
    stock.songs.forEach((s, i) => {
      const tr = document.createElement('tr');
      tr.className = `is-factory${willWipe ? ' is-will-wipe' : ''}`;
      const tdNum = document.createElement('td'); tdNum.className = 'col-num'; tdNum.textContent = String(i + 1);
      const tdMeta = document.createElement('td');
      const name = document.createElement('div'); name.className = 'track-name'; name.textContent = s.title;
      const sub = document.createElement('div'); sub.className = 'track-sub'; sub.textContent = s.artist;
      tdMeta.append(name, sub);
      const tdLay = document.createElement('td');
      const lb = document.createElement('span'); lb.className = 'badge layout'; lb.textContent = '4-Stem';
      tdLay.appendChild(lb);
      const tdSz = document.createElement('td');
      tdSz.textContent = `PCM24 · ${fmtBytes(s.bytes)} · ${fmtDur(s.totalFrames, s.sampleRate)}`;
      const tdSt = document.createElement('td');
      const sb = document.createElement('span');
      sb.className = `badge dot ${willWipe ? 'err' : 'factory'}`;
      sb.textContent = willWipe ? 'Will wipe' : 'Factory';
      tdSt.appendChild(sb);
      tr.append(tdNum, tdMeta, tdLay, tdSz, tdSt);
      tbody.appendChild(tr);
    });
  }

  // ---- Focus-Preserving Track Table ----
  function updateRowElement(item) {
    const tr = document.querySelector(`tr[data-item-id="${item.id}"]`);
    if (!tr) return;
    tr.classList.toggle('is-pending-delete', Boolean(item.pendingDelete));
    const sizeCell = tr.querySelector('.js-size');
    if (sizeCell) sizeCell.textContent = formatSizeCell(item);
    const statusBadge = tr.querySelector('.js-status');
    if (statusBadge) {
      const { text, tone } = resolveStatusBadge(item);
      statusBadge.className = `badge dot ${tone} js-status`;
      statusBadge.textContent = text;
    }
    const progWrap = tr.querySelector('.row-prog');
    const progFill = tr.querySelector('.row-prog > div');
    if (progWrap && progFill) {
      const show = item.origin === 'local' && item.progressPct > 0 && item.progressPct < 100 && !item.encodedStreams;
      progWrap.hidden = !show;
      progFill.style.width = `${item.progressPct || 0}%`;
    }
  }

  function formatSizeCell(item) {
    const dur = fmtDur(item.totalFrames, item.sampleRate || 48000);
    if (item.origin === 'device-r1') {
      const total = (item.streamBytes || []).reduce((a, b) => a + (b || 0), 0);
      return `${(item.codec || 'wav').toUpperCase()} · ${fmtBytes(total)}${dur ? ' · ' + dur : ''}`;
    }
    if (item.encodedStreams && item.encodedStreams.length) {
      const total = item.encodedStreams.reduce((a, b) => a + b.byteLength, 0);
      return `${(item.codec || 'qoa').toUpperCase()} · ${fmtBytes(total)}${dur ? ' · ' + dur : ''}`;
    }
    if (item.passthrough && item.passthroughSize) {
      return `${(item.codec || 'qoa').toUpperCase()} · ${fmtBytes(item.passthroughSize)}${dur ? ' · ' + dur : ''}`;
    }
    return item.stemWav ? `8/4-ch WAV${dur ? ' · ' + dur : ''}` : `Queued${dur ? ' · ' + dur : ''}`;
  }

  function resolveStatusBadge(item) {
    if (item.pendingDelete) return { text: 'Pending Delete', tone: 'err' };
    if (item.encError) return { text: 'Error', tone: 'err' };
    if (item.origin === 'device-r1') {
      return item.edited ? { text: 'Edited', tone: 'edited' } : { text: 'On SP-1', tone: 'on-device' };
    }
    if (item.passthrough) return { text: 'Pass-through', tone: 'pass' };
    if (item.encodedStreams && item.encodedStreams.length) return { text: 'Ready', tone: 'on-device' };
    if (item.progressPct > 0 && item.progressPct < 100) return { text: `Converting ${item.progressPct}%`, tone: 'pass' };
    return { text: item.status || 'Queued', tone: item.statusTone || 'pending' };
  }

  function renderQueue() {
    updateStorageAndFooterUi();
    renderFactorySection();
    const body = $('queueBody');
    if (!body) return;
    body.innerHTML = '';

    if (queue.length === 0) {
      const tr = document.createElement('tr');
      const td = document.createElement('td');
      td.colSpan = 6;
      td.className = 'muted-cell';
      td.textContent = activeTransport
        ? (deviceState && deviceState.stock
            ? 'Factory album is shown below. Drop audio files above to add R1 tracks alongside it (or wipe to free space).'
            : 'No R1 tracks stored yet. Drop audio files above to add tracks.')
        : 'Connect your SP-1 to view stored tracks, or drop WAV / QOA / FLAC / MP3 / M4A / ZIP stem bundles above.';
      tr.appendChild(td);
      body.appendChild(tr);
      return;
    }

    const busy = Boolean(activeOp);
    queue.forEach((item, idx) => {
      const tr = document.createElement('tr');
      tr.dataset.itemId = String(item.id);
      if (item.pendingDelete) tr.classList.add('is-pending-delete');
      tr.draggable = !busy;

      tr.addEventListener('dragstart', (e) => {
        if (busy) { e.preventDefault(); return; }
        dragSrcId = item.id;
        tr.classList.add('is-dragging');
        if (e.dataTransfer) e.dataTransfer.effectAllowed = 'move';
      });
      tr.addEventListener('dragend', () => {
        dragSrcId = null;
        document.querySelectorAll('tr.is-dragging, tr.is-drag-over').forEach((r) => r.classList.remove('is-dragging', 'is-drag-over'));
      });
      tr.addEventListener('dragover', (e) => {
        if (dragSrcId === null || dragSrcId === item.id) return;
        e.preventDefault();
        tr.classList.add('is-drag-over');
      });
      tr.addEventListener('dragleave', () => tr.classList.remove('is-drag-over'));
      tr.addEventListener('drop', (e) => {
        e.preventDefault();
        tr.classList.remove('is-drag-over');
        if (dragSrcId === null || dragSrcId === item.id) return;
        const fromIdx = queue.findIndex((q) => q.id === dragSrcId);
        const toIdx = queue.findIndex((q) => q.id === item.id);
        if (fromIdx < 0 || toIdx < 0) return;
        const [moved] = queue.splice(fromIdx, 1);
        queue.splice(toIdx, 0, moved);
        queue.forEach((q) => { if (q.origin === 'device-r1') q.edited = true; });
        renderQueue();
      });

      // # + drag handle
      const tdNum = document.createElement('td');
      tdNum.className = 'col-num';
      const handle = document.createElement('span');
      handle.className = 'drag-handle';
      handle.textContent = '≡';
      handle.title = 'Drag to reorder (or Alt+↑/↓)';
      tdNum.append(handle, document.createTextNode(String(idx + 1)));

      // Title / Artist (focus-preserving, exact 27-byte UTF-8 counter)
      const tdMeta = document.createElement('td');
      const meta = document.createElement('div');
      meta.className = 'meta-cell';
      const titleLine = document.createElement('div'); titleLine.className = 'meta-line';
      const titleIn = document.createElement('input');
      titleIn.type = 'text'; titleIn.className = 'inline-input';
      titleIn.value = item.title; titleIn.title = `${item.title} (click to edit)`;
      titleIn.setAttribute('aria-label', 'Title');
      titleIn.disabled = busy || Boolean(item.pendingDelete);
      const tCount = document.createElement('span'); tCount.className = 'byte-counter'; tCount.hidden = true;
      const syncCounter = (inp, cnt) => {
        const len = window.SP1Codecs.utf8ByteLen(inp.value);
        cnt.textContent = `${len}/27B`;
        cnt.classList.toggle('is-max', len >= 27);
      };
      titleIn.addEventListener('focus', () => { tCount.hidden = false; syncCounter(titleIn, tCount); });
      titleIn.addEventListener('input', () => {
        const clamped = window.SP1Codecs.truncateUtf8Bytes(titleIn.value, 27);
        if (clamped !== titleIn.value) titleIn.value = clamped;
        item.title = titleIn.value;
        item.titleDirty = true;
        if (item.origin === 'device-r1') item.edited = true;
        syncCounter(titleIn, tCount);
        updateRowElement(item);
        updateStorageAndFooterUi();
      });
      titleIn.addEventListener('blur', () => {
        tCount.hidden = true;
        item.title = item.title.trim() || 'Untitled';
        titleIn.value = item.title;
        titleIn.title = `${item.title} (click to edit)`;
      });
      titleIn.addEventListener('keydown', (e) => {
        if (e.altKey && (e.key === 'ArrowUp' || e.key === 'ArrowDown')) {
          e.preventDefault();
          moveItem(idx, e.key === 'ArrowUp' ? -1 : 1);
        }
      });
      titleLine.append(titleIn, tCount);

      const artistLine = document.createElement('div'); artistLine.className = 'meta-line';
      const artistIn = document.createElement('input');
      artistIn.type = 'text'; artistIn.className = 'inline-input sub';
      artistIn.value = item.artist; artistIn.title = `${item.artist} (click to edit)`;
      artistIn.setAttribute('aria-label', 'Artist');
      artistIn.disabled = busy || Boolean(item.pendingDelete);
      const aCount = document.createElement('span'); aCount.className = 'byte-counter'; aCount.hidden = true;
      artistIn.addEventListener('focus', () => { aCount.hidden = false; syncCounter(artistIn, aCount); });
      artistIn.addEventListener('input', () => {
        const clamped = window.SP1Codecs.truncateUtf8Bytes(artistIn.value, 27);
        if (clamped !== artistIn.value) artistIn.value = clamped;
        item.artist = artistIn.value;
        if (item.origin === 'device-r1') item.edited = true;
        syncCounter(artistIn, aCount);
        updateRowElement(item);
        updateStorageAndFooterUi();
      });
      artistIn.addEventListener('blur', () => {
        aCount.hidden = true;
        item.artist = item.artist.trim() || 'Unknown';
        artistIn.value = item.artist;
        artistIn.title = `${item.artist} (click to edit)`;
      });
      artistLine.append(artistIn, aCount);
      meta.append(titleLine, artistLine);

      // Expandable mini 4-stem mute strip (shown when auditioning local 4-stem track)
      if (item.origin === 'local' && item.isStem && (item.stemWav || (item.sourceFiles && item.sourceFiles.length === 4))) {
        const strip = document.createElement('div');
        strip.className = 'stem-strip';
        strip.dataset.id = String(item.id);
        strip.hidden = !(activeAudio && activeAudio.itemId === item.id);
        for (let s = 0; s < 4; s++) {
          const sb = document.createElement('button');
          sb.type = 'button'; sb.className = 'stem-btn'; sb.textContent = `T${s + 1}`;
          sb.title = `Mute / Unmute Stem ${s + 1}`;
          sb.addEventListener('click', () => {
            if (!activeAudio || activeAudio.itemId !== item.id) return;
            activeAudio.muted[s] = !activeAudio.muted[s];
            activeAudio.gains[s].gain.value = activeAudio.muted[s] ? 0 : 1;
            sb.classList.toggle('is-muted', activeAudio.muted[s]);
          });
          strip.appendChild(sb);
        }
        meta.appendChild(strip);
      }
      tdMeta.appendChild(meta);

      // Layout (neutral chip)
      const tdKind = document.createElement('td');
      const kb = document.createElement('span');
      kb.className = 'badge layout';
      kb.textContent = layoutLabel(item);
      tdKind.appendChild(kb);

      // Format / Size
      const tdSize = document.createElement('td');
      tdSize.className = 'js-size';
      tdSize.textContent = formatSizeCell(item);

      // Status + inline mini progress bar
      const tdStatus = document.createElement('td');
      const { text, tone } = resolveStatusBadge(item);
      const sb = document.createElement('span');
      sb.className = `badge dot ${tone} js-status`;
      sb.textContent = text;
      tdStatus.appendChild(sb);
      const progWrap = document.createElement('div');
      progWrap.className = 'row-prog';
      progWrap.hidden = !(item.origin === 'local' && item.progressPct > 0 && item.progressPct < 100 && !item.encodedStreams);
      const progFill = document.createElement('div');
      progFill.style.width = `${item.progressPct || 0}%`;
      progWrap.appendChild(progFill);
      tdStatus.appendChild(progWrap);

      // Actions (wrapped inside inner div so td stays native display: table-cell!)
      const tdAct = document.createElement('td');
      tdAct.className = 'col-act';
      const acts = document.createElement('div');
      acts.className = 'row-acts';
      const mkBtn = (txt, title, fn, disabled = false, extraCls = '') => {
        const b = document.createElement('button');
        b.type = 'button'; b.className = `btn small icon ${extraCls}`.trim();
        b.textContent = txt; b.title = title; b.disabled = disabled;
        b.addEventListener('click', fn);
        return b;
      };
      if (item.origin === 'local' && item.sourceFiles && item.sourceFiles.length) {
        const isPlaying = activeAudio && activeAudio.itemId === item.id;
        const pBtn = mkBtn(isPlaying ? '■' : '▶', isPlaying ? 'Stop preview' : 'Preview audio', () => toggleAudition(item), busy, 'audition-btn');
        pBtn.dataset.id = String(item.id);
        acts.appendChild(pBtn);
      }
      if (item.origin === 'local' && item.encodedStreams && item.encodedStreams.length === 1) {
        acts.appendChild(mkBtn('⬇', 'Download encoded file', () => {
          const blob = new Blob([item.encodedStreams[0]], { type: 'application/octet-stream' });
          const a = document.createElement('a');
          a.href = URL.createObjectURL(blob);
          a.download = `${item.title || 'track'}.${item.ext}`;
          a.click();
          setTimeout(() => URL.revokeObjectURL(a.href), 1500);
        }, busy));
      }
      if (item.origin === 'device-r1') {
        if (item.pendingDelete) {
          acts.appendChild(mkBtn('↩', 'Undo delete', () => { item.pendingDelete = false; renderQueue(); }, busy));
        } else {
          acts.appendChild(mkBtn('×', 'Mark for delete on Sync', () => { item.pendingDelete = true; renderQueue(); }, busy));
        }
      } else {
        acts.appendChild(mkBtn('×', 'Remove from queue', () => {
          if (activeAudio && activeAudio.itemId === item.id) stopAudition();
          queue.splice(idx, 1);
          renderQueue();
        }, busy));
      }
      tdAct.appendChild(acts);

      tr.append(tdNum, tdMeta, tdKind, tdSize, tdStatus, tdAct);
      body.appendChild(tr);
    });
  }

  function moveItem(idx, delta) {
    const next = idx + delta;
    if (next < 0 || next >= queue.length) return;
    const [x] = queue.splice(idx, 1);
    queue.splice(next, 0, x);
    queue.forEach((q) => { if (q.origin === 'device-r1') q.edited = true; });
    renderQueue();
  }

  // ---- Multi-Worker Encoding Pool ----
  function initWorkerPool() {
    if (workerPoolInit) return;
    workerPoolInit = true;
    const wUrl = new URL(ASSETS.worker, location.href).toString();
    const cUrl = new URL(ASSETS.codecs, location.href).toString();
    for (let i = 0; i < POOL_SIZE; i++) {
      const slot = { idx: i, w: new Worker(wUrl), ready: false, busy: false, jobId: null };
      slot.w.onmessage = (ev) => {
        const m = ev.data || {};
        if (m.type === 'ready') {
          slot.ready = true;
          pumpWorkerPool();
          return;
        }
        if (m.type === 'progress') {
          const entry = pendingWorkerMap.get(m.id);
          if (entry && entry.onProgress) entry.onProgress(m);
          return;
        }
        if (m.type === 'encoded' || m.type === 'encodedMulti' || m.type === 'wavSplit') {
          const entry = pendingWorkerMap.get(m.id);
          pendingWorkerMap.delete(m.id);
          slot.busy = false;
          slot.jobId = null;
          if (entry) entry.resolve(m);
          pumpWorkerPool();
          return;
        }
        if (m.type === 'error') {
          const entry = pendingWorkerMap.get(m.id);
          if (m.id != null) pendingWorkerMap.delete(m.id);
          slot.busy = false;
          slot.jobId = null;
          if (entry) entry.reject(new Error(m.message || 'Worker error'));
          pumpWorkerPool();
        }
      };
      slot.w.onerror = (e) => {
        slot.busy = false;
        const msg = e.message || 'Worker crashed';
        addLog('error', 'CODEC', `Worker #${slot.idx + 1} error: ${msg}`);
        if (slot.jobId != null && pendingWorkerMap.has(slot.jobId)) {
          const entry = pendingWorkerMap.get(slot.jobId);
          pendingWorkerMap.delete(slot.jobId);
          entry.reject(new Error(msg));
        }
      };
      slot.w.postMessage({ type: 'init', codecsUrl: cUrl });
      workers.push(slot);
    }
    addLog('info', 'CODEC', `Initialized ${POOL_SIZE}-worker encoding pool`);
  }

  function resetWorkerPool() {
    for (const slot of workers) {
      try { slot.w.terminate(); } catch (_e) {}
    }
    for (const [, entry] of pendingWorkerMap) {
      entry.reject(Object.assign(new Error('Cancelled'), { name: 'AbortError' }));
    }
    pendingWorkerMap.clear();
    workerJobs = [];
    workers = [];
    workerPoolInit = false;
  }

  function pumpWorkerPool() {
    for (const slot of workers) {
      if (!slot.ready || slot.busy || workerJobs.length === 0) continue;
      const next = workerJobs.shift();
      slot.busy = true;
      slot.jobId = next.msg.id;
      pendingWorkerMap.set(next.msg.id, { resolve: next.resolve, reject: next.reject, onProgress: next.onProgress, workerSlot: slot });
      slot.w.postMessage(next.msg, next.transfers || []);
    }
  }

  function runWorkerJob(msg, transfers, onProgress) {
    initWorkerPool();
    return new Promise((resolve, reject) => {
      workerJobs.push({ msg, transfers, resolve, reject, onProgress });
      pumpWorkerPool();
    });
  }

  function setOpCard(visible, phase, label, meta, pct) {
    const card = $('opProgressCard');
    if (!card) return;
    card.hidden = !visible;
    if (!visible) return;
    $('opPhaseBadge').textContent = phase;
    $('opLabel').textContent = label;
    $('opMeta').textContent = meta;
    $('opProgressFill').style.width = `${Math.max(0, Math.min(100, pct)).toFixed(1)}%`;
  }

  async function decodeAudioFileShared(file) {
    const ab = await file.arrayBuffer();
    const ctx = getSharedAudioCtx();
    const buf = await ctx.decodeAudioData(ab);
    const ch = Math.min(2, buf.numberOfChannels);
    const len = buf.length;
    const inter = new Float32Array(len * ch);
    for (let c = 0; c < ch; c++) {
      const d = buf.getChannelData(c);
      for (let i = 0; i < len; i++) inter[i * ch + c] = d[i];
    }
    return { samples: inter, channels: ch, sampleRate: buf.sampleRate, totalFrames: len };
  }

  async function encodePendingItems() {
    const codec = $('selCodec').value;
    const headroomDb = $('chkHeadroom').checked ? -3 : 0;
    const pending = queue.filter((q) => q.origin === 'local' && !q.passthrough && (!q.encodedStreams || !q.encodedStreams.length));
    if (!pending.length) return true;
    if (activeOp) return false;

    const myVersion = encodeVersion;
    const tAll0 = performance.now();
    activeOp = { kind: 'encode', abortCtrl: new AbortController(), startedMs: tAll0 };
    updateStorageAndFooterUi();
    addLog('info', 'CODEC', `Encoding ${pending.length} track(s) -> ${codec.toUpperCase()} (${headroomDb} dB, ${POOL_SIZE} workers)`);

    try {
      for (let ti = 0; ti < pending.length; ti++) {
        if (activeOp.abortCtrl.signal.aborted || myVersion !== encodeVersion) {
          throw Object.assign(new Error('Conversion cancelled'), { name: 'AbortError' });
        }
        const item = pending[ti];
        item.encError = null;
        item.progressPct = 1;
        updateRowElement(item);

        const updateOverall = (itemFrac, detail) => {
          const overall = ((ti + itemFrac) / pending.length) * 100;
          const elapsedS = Math.max(0.05, (performance.now() - tAll0) / 1000);
          const eta = overall > 3 ? (elapsedS * (100 - overall)) / overall : 0;
          setOpCard(
            true,
            'Converting',
            `Track ${ti + 1} of ${pending.length} · "${item.title}"${detail ? ' · ' + detail : ''}`,
            `${Math.round(overall)}%${eta ? ' · ' + fmtEta(eta) : ''}`,
            overall
          );
        };

        const tItem0 = performance.now();
        if (item.stemWav) {
          updateOverall(0.02, 'Splitting 4 stems');
          const wavAb = await item.sourceFiles[0].arrayBuffer();
          const split = await runWorkerJob(
            { type: 'decodeWavSplit', id: seqId++, wavBuffer: wavAb },
            [wavAb],
            (p) => {
              item.progressPct = Math.max(1, Math.round(p.pct * 0.2));
              updateRowElement(item);
              updateOverall(0.02 + (p.pct / 100) * 0.18, p.stage === 'resample' ? 'Resampling 48 kHz' : 'Decoding WAV');
            }
          );
          const stemPcts = [0, 0, 0, 0];
          const encodedList = await Promise.all(
            split.stems.map((ab, sIdx) =>
              runWorkerJob(
                {
                  type: 'encode', id: seqId++, codec, isStem: true, headroomDb,
                  dither: split.shouldDither || Math.abs(headroomDb) >= 1e-6,
                  stemIdx: sIdx, stemCount: 4,
                  sampleRate: split.sampleRate, channels: split.channels, samplesBuffer: ab
                },
                [ab],
                (p) => {
                  stemPcts[sIdx] = p.pct;
                  const avg = (stemPcts[0] + stemPcts[1] + stemPcts[2] + stemPcts[3]) / 4;
                  item.progressPct = Math.round(20 + avg * 0.8);
                  updateRowElement(item);
                  updateOverall(0.2 + (avg / 100) * 0.8, `Stems ${Math.round(avg)}%`);
                }
              )
            )
          );
          item.encodedStreams = encodedList.map((r) => new Uint8Array(r.buffer));
          item.codec = codec; item.ext = encodedList[0].ext; item.channels = split.channels;
          item.sampleRate = split.sampleRate; item.totalFrames = split.totalFrames;
          item.blockParam = encodedList[0].blockParam; item.bitsPerSample = codec === 'ima' ? 4 : 16;
        } else if (item.sourceFiles.length === 1 && /\.wav$/i.test(item.sourceFiles[0].name)) {
          const wavAb = await item.sourceFiles[0].arrayBuffer();
          const res = await runWorkerJob(
            { type: 'encodeWavSingle', id: seqId++, codec, isStem: item.isStem, headroomDb, wavBuffer: wavAb },
            [wavAb],
            (p) => {
              item.progressPct = Math.max(1, p.pct);
              updateRowElement(item);
              updateOverall(p.pct / 100, p.stage === 'resample' ? 'Resampling' : '');
            }
          );
          item.encodedStreams = [new Uint8Array(res.buffer)];
          item.codec = codec; item.ext = res.ext; item.channels = res.channels;
          item.sampleRate = res.sampleRate; item.totalFrames = res.totalFrames;
          item.blockParam = res.blockParam; item.bitsPerSample = codec === 'ima' ? 4 : 16;
        } else {
          const streamPcts = item.sourceFiles.map(() => 0);
          const streams = await Promise.all(
            item.sourceFiles.map(async (sf, si) => {
              const dec = await decodeAudioFileShared(sf);
              return runWorkerJob(
                {
                  type: 'encode', id: seqId++, codec, isStem: item.isStem, headroomDb,
                  dither: true, stemIdx: si, stemCount: item.sourceFiles.length,
                  sampleRate: dec.sampleRate, channels: dec.channels, samplesBuffer: dec.samples.buffer
                },
                [dec.samples.buffer],
                (p) => {
                  streamPcts[si] = p.pct;
                  const avg = streamPcts.reduce((a, b) => a + b, 0) / streamPcts.length;
                  item.progressPct = Math.max(1, Math.round(avg));
                  updateRowElement(item);
                  updateOverall(avg / 100, item.isStem ? `Stems ${Math.round(avg)}%` : '');
                }
              );
            })
          );
          item.encodedStreams = streams.map((r) => new Uint8Array(r.buffer));
          item.codec = codec; item.ext = streams[0].ext; item.channels = streams[0].channels;
          item.sampleRate = streams[0].sampleRate;
          item.totalFrames = Math.max(...streams.map((r) => r.totalFrames));
          item.blockParam = streams[0].blockParam; item.bitsPerSample = codec === 'ima' ? 4 : 16;
        }

        item.progressPct = 100;
        item.status = 'Ready';
        item.statusTone = 'on-device';
        const dtS = (performance.now() - tItem0) / 1000;
        const durS = item.totalFrames / (item.sampleRate || 48000);
        const outBytes = item.encodedStreams.reduce((a, b) => a + b.byteLength, 0);
        addLog('ok', 'CODEC', `Encoded "${item.title}" (${item.codec.toUpperCase()}, ${fmtBytes(outBytes)}, ${(durS / Math.max(0.01, dtS)).toFixed(1)}x RT)`);
        updateRowElement(item);
        updateStorageAndFooterUi();
      }
      setStatus(`Converted ${pending.length} track(s) to ${codec.toUpperCase()}.`, 'ok');
      return true;
    } catch (err) {
      if (err && err.name === 'AbortError') {
        setStatus('Conversion cancelled.', '');
      } else {
        addLog('error', 'CODEC', err.message || String(err));
        setStatus(`Conversion failed: ${err.message}`, 'warn', true);
      }
      return false;
    } finally {
      activeOp = null;
      setOpCard(false);
      renderQueue();
    }
  }

  // ---- File Ingestion (Lazy pass-through!) ----
  async function ingestFiles(fileList) {
    if (activeOp) return;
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
          $('sp1fBody').textContent = `Read-only SP1F v${cat.version} image — ${cat.songs.length} track(s): ` + cat.songs.map((s) => s.name).join(', ');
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
            queue.push({
              id: seqId++, origin: 'local', name: f.name,
              artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
              isStem: true, stemWav: false, channels: allPt ? ptList[0].channels : 2,
              bitsPerSample: allPt ? ptList[0].bitsPerSample : 16, sampleRate: 48000,
              totalFrames: allPt ? Math.max(...ptList.map((p) => p.totalFrames)) : 0,
              sourceFiles: allPt ? [] : audioEntries.map((e) => new File([e.data], e.name.split('/').pop())),
              encodedStreams: allPt ? audioEntries.map((e) => e.data) : null,
              codec: allPt ? ptList[0].codec : targetCodec, ext: allPt ? ptList[0].ext : targetCodec,
              blockParam: allPt ? (ptList[0].blockParam || 0) : 0,
              passthrough: allPt, passthroughSize: allPt ? audioEntries.reduce((a, b) => a + b.data.length, 0) : 0,
              status: allPt ? 'Pass-through' : 'Queued', statusTone: allPt ? 'pass' : 'pending', progressPct: 0
            });
            added++;
          } else {
            for (const ae of audioEntries) {
              const base = ae.name.split('/').pop();
              const at = parseArtistTitle(base);
              queue.push({
                id: seqId++, origin: 'local', name: base,
                artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
                isStem: false, stemWav: false, channels: 2, bitsPerSample: 16, sampleRate: 48000, totalFrames: 0,
                sourceFiles: [new File([ae.data], base)], encodedStreams: null, passthrough: false,
                status: 'Queued', statusTone: 'pending', progressPct: 0
              });
              added++;
            }
          }
        } catch (err) {
          addLog('error', 'CODEC', `ZIP rejected: ${err.message}`);
          setStatus(`ZIP rejected: ${err.message}`, 'warn', true);
        }
        continue;
      }

      if (/\.wav$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        const wh = C.parseWavHeader(head);
        if (wh && (wh.channels === 8 || wh.channels === 4)) {
          queue.push({
            id: seqId++, origin: 'local', name: f.name,
            artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
            isStem: true, stemWav: true, channels: wh.channels === 8 ? 2 : 1,
            bitsPerSample: 16, sampleRate: 48000,
            totalFrames: Math.round(wh.totalFrames * (48000 / wh.sampleRate)),
            sourceFiles: [f], encodedStreams: null, passthrough: false,
            status: 'Queued', statusTone: 'pending', progressPct: 0
          });
          added++;
          continue;
        }
        const pt = !headroomOn ? C.inspectPassthrough(f.name, head, f.size) : null;
        if (pt && (!pt.onlyWhenTargetMatches || pt.codec === targetCodec)) {
          queue.push({
            id: seqId++, origin: 'local', name: f.name,
            artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
            isStem: false, stemWav: false, channels: pt.channels, bitsPerSample: pt.bitsPerSample,
            sampleRate: 48000, totalFrames: pt.totalFrames,
            sourceFiles: [f], passthroughFile: f, passthroughSize: f.size, encodedStreams: null,
            codec: pt.codec, ext: pt.ext, blockParam: pt.blockParam || 0,
            passthrough: true, status: 'Pass-through', statusTone: 'pass', progressPct: 100
          });
          added++;
          continue;
        }
        queue.push({
          id: seqId++, origin: 'local', name: f.name,
          artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
          isStem: false, stemWav: false, channels: wh ? Math.min(2, wh.channels) : 2,
          bitsPerSample: 16, sampleRate: 48000, totalFrames: wh ? Math.round(wh.totalFrames * (48000 / wh.sampleRate)) : 0,
          sourceFiles: [f], encodedStreams: null, passthrough: false,
          status: 'Queued', statusTone: 'pending', progressPct: 0
        });
        added++;
        continue;
      }

      if (/\.(qoa|flac)$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        const pt = !headroomOn ? C.inspectPassthrough(f.name, head, f.size) : null;
        if (pt) {
          queue.push({
            id: seqId++, origin: 'local', name: f.name,
            artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
            isStem: false, stemWav: false, channels: pt.channels, bitsPerSample: pt.bitsPerSample,
            sampleRate: 48000, totalFrames: pt.totalFrames,
            sourceFiles: [f], passthroughFile: f, passthroughSize: f.size, encodedStreams: null,
            codec: pt.codec, ext: pt.ext, blockParam: pt.blockParam || 0,
            passthrough: true, status: 'Pass-through', statusTone: 'pass', progressPct: 100
          });
          added++;
          continue;
        }
      }

      if (/\.(mp3|m4a|ogg|qoa|flac)$/i.test(f.name)) {
        const at = parseArtistTitle(f.name);
        queue.push({
          id: seqId++, origin: 'local', name: f.name,
          artist: C.truncateUtf8Bytes(at.artist, 27), title: C.truncateUtf8Bytes(at.title, 27),
          isStem: false, stemWav: false, channels: 2, bitsPerSample: 16, sampleRate: 48000, totalFrames: 0,
          sourceFiles: [f], encodedStreams: null, passthrough: false,
          status: 'Queued', statusTone: 'pending', progressPct: 0
        });
        added++;
      }
    }

    if (added > 0) {
      addLog('info', 'CODEC', `Added ${added} track(s) to queue`);
      renderQueue();
      // Auto-start background pre-encoding so clicking Sync to SP-1 feels instant
      await encodePendingItems();
    }
  }

  async function materializePassthrough(items) {
    for (const item of items) {
      if (item.passthrough && item.passthroughFile && (!item.encodedStreams || !item.encodedStreams.length)) {
        item.encodedStreams = [new Uint8Array(await item.passthroughFile.arrayBuffer())];
      }
    }
  }

  function buildPlan(options = {}) {
    const C = window.SP1Codecs;
    const wipeR1 = Boolean(options.wipeR1);
    const hasDevR1 = Boolean(deviceState && deviceState.r1);
    const incremental = hasDevR1 && !wipeR1;
    const wipeStock = incremental ? deviceState.r1.wipeStock : getEffectiveWipeStock();
    const stockLenSec = (!wipeStock && deviceState && deviceState.stock) ? deviceState.stock.albumLenSectors : 0;

    let curLba = incremental
      ? Math.max(deviceState.r1.dataNextLba512, C.R1_DATA_BASE_WIPED_LBA)
      : (wipeStock ? C.R1_DATA_BASE_WIPED_LBA : Math.max(C.R1_DATA_BASE_WIPED_LBA, stockLenSec * 16));
    const seqGen = (hasDevR1 ? (deviceState.r1.seqGen || 0) : 0) + 1;

    const placements = [];
    const entries = [];
    for (const item of queue) {
      if (item.origin === 'device-r1') {
        if (wipeR1 || item.pendingDelete) continue;
        entries.push({
          codec: item.codec, streamCount: item.streamCount || 1,
          channelsPerStr: item.channels || 2, bitsPerSample: item.bitsPerSample || 16,
          sampleRate: item.sampleRate || 48000, totalFrames: item.totalFrames || 0,
          blockParam: item.blockParam || 0, bpmX100: item.bpmX100 || 0,
          streamLba512: item.streamLba512, streamBytes: item.streamBytes,
          artist: C.truncateUtf8Bytes(item.artist, 27), title: C.truncateUtf8Bytes(item.title, 27), flags: item.flags || 0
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
          placements.push({ lba: curLba, data: u8, title: item.title, stemIdx: i, stemCount: item.encodedStreams.length });
          curLba += Math.ceil(u8.length / 512);
        });
        entries.push({
          codec: item.codec, streamCount: item.encodedStreams.length,
          channelsPerStr: item.channels, bitsPerSample: item.bitsPerSample || (item.codec === 'ima' ? 4 : 16),
          sampleRate: 48000, totalFrames: item.totalFrames,
          blockParam: item.blockParam || 0, bpmX100: 0,
          streamLba512: lbas, streamBytes: sizes,
          artist: C.truncateUtf8Bytes(item.artist, 27), title: C.truncateUtf8Bytes(item.title, 27)
        });
      }
    }
    const maxAllowed = C.R1_MAX_SONGS - ((!wipeStock && deviceState && deviceState.stock) ? deviceState.stock.numSongs : 0);
    if (entries.length > maxAllowed) {
      throw new Error(`Unified track limit exceeded (${entries.length} R1 + factory > ${C.R1_MAX_SONGS}).`);
    }
    if (curLba > C.R1_SB_PRIMARY_LBA) {
      throw new Error('Not enough free space on SP-1 eMMC. Enable "Start fresh" to reclaim deleted tracks.');
    }
    const sb = C.buildR1Superblock(entries, {
      seqGen, wipeStock, stockAlbumLenSectors: stockLenSec, dataNextLba512: curLba
    });
    return { sb, placements, entries, wipeStock, incremental };
  }

  // ---- Clean Offline Package Export (.zip) ----
  async function exportZipPackage() {
    const locals = queue.filter((q) => q.origin === 'local');
    if (!locals.length) { setStatus('Drop audio tracks first to export an offline package.', 'warn'); return; }
    const ok = await encodePendingItems();
    if (!ok) return;
    await materializePassthrough(locals);
    try {
      const { sb, entries } = buildPlan({ wipeR1: true });
      const zipFiles = [
        { name: 'sp1-r1-superblock.bin', data: sb },
        {
          name: 'sp1-r1-manifest.json',
          data: new TextEncoder().encode(JSON.stringify({ version: 2, tracks: entries }, null, 2))
        }
      ];
      locals.forEach((item, ti) => {
        const safe = (item.title || `track-${ti + 1}`).replace(/[^a-zA-Z0-9._-]+/g, '_');
        item.encodedStreams.forEach((u8, si) => {
          const suffix = item.encodedStreams.length > 1 ? `.stem${si + 1}` : '';
          zipFiles.push({ name: `tracks/${String(ti + 1).padStart(2, '0')}_${safe}${suffix}.${item.ext || item.codec}`, data: u8 });
        });
      });
      const zip = window.SP1Codecs.buildStoreZip(zipFiles);
      const blob = new Blob([zip], { type: 'application/zip' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = 'dub-special-r1-package.zip';
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
      addLog('ok', 'CODEC', `Exported dub-special-r1-package.zip (${fmtBytes(zip.length)}, ${locals.length} tracks)`);
      setStatus(`Exported offline package (${fmtBytes(zip.length)}).`, 'ok');
    } catch (err) {
      addLog('error', 'CODEC', `Export failed: ${err.message}`);
      setStatus(err.message, 'warn', true);
    }
  }

  // ---- Device Inventory & Sync ----
  async function loadInventoryFromDevice(transport) {
    setStatus('Reading SP-1 eMMC catalog...');
    const inv = await window.SP1R1tx.readDeviceInventory(transport);
    deviceState = inv;
    factoryExpanded = !(inv.r1 && inv.r1.numSongs > 0);
    if (inv.r1) {
      $('chkPreserveStock').checked = !inv.r1.wipeStock;
      factoryWipeConfirmed = inv.r1.wipeStock;
    } else {
      $('chkPreserveStock').checked = true;
      factoryWipeConfirmed = false;
    }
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
          encodedStreams: null, pendingDelete: false, edited: false,
          status: 'On SP-1', statusTone: 'on-device', progressPct: 100
        });
      }
    }
    queue = [...devItems, ...localOnly];
    renderQueue();
    if (inv.r1 && inv.stock) {
      setStatus(`Synced — ${inv.stock.numSongs} factory + ${inv.r1.numSongs} R1 track(s) loaded.`, 'ok');
    } else if (inv.r1) {
      setStatus(`Synced — ${inv.r1.numSongs} R1 track(s) loaded. Drop files to append, or drag/rename in place.`, 'ok');
    } else if (inv.stock) {
      setStatus(`Connected — showing ${inv.stock.numSongs} factory track(s) (${fmtBytes(inv.stock.albumBytes)}). Drop audio to add tracks.`, 'ok');
    } else if (inv.sp1f) {
      setStatus(`Connected — read-only SP1F v${inv.sp1f.version} (${inv.sp1f.songs.length} tracks).`, 'ok');
    } else {
      setStatus('Connected — SP-1 eMMC is ready with no tracks yet.', 'ok');
    }
  }

  async function transferToDevice() {
    if (!activeTransport) { setStatus('Connect SP-1 first.', 'warn'); return; }
    const locals = queue.filter((q) => q.origin === 'local');
    if (locals.some((q) => !q.passthrough && (!q.encodedStreams || !q.encodedStreams.length))) {
      const ok = await encodePendingItems();
      if (!ok) return;
    }
    await materializePassthrough(locals);

    const abortCtrl = new AbortController();
    activeOp = { kind: 'sync', abortCtrl, startedMs: performance.now() };
    updateStorageAndFooterUi();
    try {
      const wipeR1 = Boolean($('chkWipeR1') && $('chkWipeR1').checked);
      const { sb, placements, wipeStock } = buildPlan({ wipeR1 });
      const totalBytesAll = placements.reduce((a, p) => a + p.data.length, 0);
      let uploadedBefore = 0;

      if (placements.length === 0) {
        setOpCard(true, 'Syncing', 'Updating SP-1 catalog metadata...', 'Instant', 90);
      } else {
        for (let i = 0; i < placements.length; i++) {
          const p = placements[i];
          await window.SP1R1tx.writeBlobChunked(activeTransport, p.lba, p.data, (prog) => {
            const doneAll = uploadedBefore + prog.done;
            const pct = totalBytesAll > 0 ? (doneAll / totalBytesAll) * 100 : 100;
            const eta = prog.speedBps > 0 ? (totalBytesAll - doneAll) / prog.speedBps : 0;
            const stemNote = p.stemCount > 1 ? ` · Stem ${p.stemIdx + 1}/${p.stemCount}` : '';
            setOpCard(
              true,
              'Syncing',
              `"${p.title}"${stemNote} (${i + 1}/${placements.length})`,
              `${Math.round(pct)}% · ${(prog.speedBps / 1024).toFixed(0)} KB/s${eta ? ' · ' + fmtEta(eta) : ''}`,
              pct
            );
          }, { signal: abortCtrl.signal });
          uploadedBefore += p.data.length;
        }
      }

      setOpCard(true, 'Committing', 'Writing atomic R1 superblock...', '99%', 99);
      const flags = wipeStock ? 0 : window.SP1R1tx.R1TX_FLAG_PRESERVE_STOCK;
      const r = await activeTransport.transact(window.SP1R1tx.R1TX_CMD.WRITE_SUPERBLOCK, sb, flags);
      if (r.status !== 0) throw new Error(`WRITE_SUPERBLOCK rejected (${window.SP1R1tx.statusName(r.status)})`);

      if ($('chkWipeR1')) $('chkWipeR1').checked = false;
      const prevDev = queue.filter((q) => q.origin === 'device-r1');
      try {
        queue = [];
        await loadInventoryFromDevice(activeTransport);
      } catch (reErr) {
        queue = prevDev;
        addLog('warn', 'INV', `Commit succeeded, but catalog refresh failed: ${reErr.message}`);
      }
      setStatus(placements.length === 0 ? 'Updated track order / names on SP-1.' : 'Synced tracks and committed R1 catalog to SP-1.', 'ok');
    } catch (err) {
      if (err && err.name === 'AbortError') {
        addLog('warn', 'R1TX', 'Sync cancelled before commit — SP-1 catalog untouched');
        setStatus('Sync cancelled — your existing SP-1 catalog was left untouched.', '');
      } else {
        addLog('error', 'R1TX', `Transfer error: ${err.message}`);
        setStatus(`Transfer error: ${err.message}`, 'warn', true);
      }
    } finally {
      activeOp = null;
      setOpCard(false);
      renderQueue();
    }
  }

  // ---- Guided Connect Flow ----
  function makeUsbTransport() {
    return new window.SP1R1tx.WebUsbR1txTransport({
      onDisconnect: () => {
        activeTransport = null;
        deviceState = null;
        queue = queue.filter((q) => q.origin === 'local');
        setStatus('SP-1 unplugged.', 'warn');
        renderQueue();
      }
    });
  }

  async function finishConnect(transport) {
    activeTransport = transport;
    deviceState = null;
    $('connectWizard').hidden = true;
    $('bridgePanel').hidden = true;
    renderQueue();
    try {
      await loadInventoryFromDevice(transport);
    } catch (invErr) {
      addLog('error', 'INV', invErr.message);
      setStatus(`Connected, but catalog read failed: ${invErr.message}. Use Refresh or Safely Eject.`, 'warn', true);
    }
  }

  async function smartConnect() {
    const paired = await window.SP1R1tx.findPairedTransferDevice();
    if (paired) {
      try {
        if (activeTransport) await activeTransport.close();
        const t = makeUsbTransport();
        await t.connect(paired);
        await finishConnect(t);
        return;
      } catch (e) {
        addLog('warn', 'USB', `Paired auto-connect failed (${e.message}); opening guided wizard`);
      }
    }
    $('connectWizard').hidden = false;
    $('bridgePanel').hidden = true;
    $('wizStep1').className = 'wiz-step is-active';
    $('wizStep2').className = 'wiz-step';
    $('wizStep2Desc').textContent = 'Once Transfer Mode boots (~2 s), open the high-speed USB link to read your SP-1.';
    $('wizSpinner').hidden = true;
    $('btnConnectUsb').className = 'btn small';
  }

  // ---- Wire UI ----
  function wireUi() {
    window.SP1R1tx.setLogSink((ev) => addLog(ev.level, ev.cat, ev.msg));
    addLog('info', 'SYS', `Ready · WebUSB=${Boolean(navigator.usb)} WebHID=${Boolean(navigator.hid)} Workers=${POOL_SIZE}`);
    updateCodecHint();

    // Auto-show Local Bridge on browsers without WebUSB (Safari/Firefox/iOS)
    if (!window.SP1R1tx.WebUsbR1txTransport.isSupported()) {
      $('bridgePanel').hidden = false;
    }

    // Theme toggle
    const themeBtn = $('btnTheme');
    if (themeBtn) {
      const sync = () => themeBtn.setAttribute('aria-pressed', String(document.documentElement.dataset.theme === 'dark'));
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

    // Mobile hamburger (#navMenuBtn) is bound centrally by SP1I18n.initMobileNavMenu().

    // Guard leaving tab during active USB sync
    window.addEventListener('beforeunload', (e) => {
      if (activeOp && activeOp.kind === 'sync') {
        e.preventDefault();
        e.returnValue = '';
      }
    });

    // Connection controls
    $('btnConnectSmart').addEventListener('click', smartConnect);
    $('btnBridgeToggle').addEventListener('click', () => {
      const show = $('bridgePanel').hidden;
      $('bridgePanel').hidden = !show;
      if (show) $('connectWizard').hidden = true;
    });
    $('btnCloseWizard').addEventListener('click', () => { $('connectWizard').hidden = true; });
    $('btnCloseBridge').addEventListener('click', () => { $('bridgePanel').hidden = true; });
    $('btnCopyBridgeCmd').addEventListener('click', async () => {
      try {
        await navigator.clipboard.writeText($('bridgeCmdText').textContent);
        setStatus('Copied Local Bridge command.', 'ok');
      } catch (_e) {}
    });

    $('btnEnterXfer').addEventListener('click', async () => {
      try {
        await window.SP1R1tx.requestEnterTransferViaWebHid();
        $('wizStep1').className = 'wiz-step is-done';
        $('wizStep2').className = 'wiz-step is-active';
        $('wizSpinner').hidden = false;
        $('wizStep2Desc').textContent = 'Waiting for SP-1 Transfer Mode to appear on USB (~2 s)...';
        $('btnConnectUsb').className = 'btn primary small';
        const found = await window.SP1R1tx.waitForTransferDevice(8000);
        $('wizSpinner').hidden = true;
        if (found) {
          const t = makeUsbTransport();
          await t.connect(found);
          await finishConnect(t);
        } else {
          $('wizStep2Desc').textContent = 'Ready — click "Open Transfer Link" to grant USB access.';
        }
      } catch (err) {
        $('wizSpinner').hidden = true;
        addLog('error', 'HID', err.message);
        setStatus(err.message, 'warn', true);
      }
    });

    $('btnConnectUsb').addEventListener('click', async () => {
      try {
        if (activeTransport) await activeTransport.close();
        const t = makeUsbTransport();
        await t.connect();
        await finishConnect(t);
      } catch (err) {
        activeTransport = null; deviceState = null; renderQueue();
        addLog('error', 'USB', err.message);
        setStatus(err.message, 'warn', true);
      }
    });

    $('btnConnectWs').addEventListener('click', async () => {
      try {
        if (activeTransport) await activeTransport.close();
        const t = new window.SP1R1tx.WsR1txTransport('ws://127.0.0.1:8768', {
          onDisconnect: () => {
            activeTransport = null; deviceState = null;
            queue = queue.filter((q) => q.origin === 'local');
            renderQueue();
          }
        });
        await t.connect();
        await finishConnect(t);
      } catch (err) {
        activeTransport = null; deviceState = null; renderQueue();
        addLog('error', 'USB', err.message);
        setStatus(err.message, 'warn', true);
      }
    });

    $('btnRefresh').addEventListener('click', async () => {
      if (!activeTransport || activeOp) return;
      try { await loadInventoryFromDevice(activeTransport); }
      catch (err) { setStatus(`Refresh failed: ${err.message}`, 'warn', true); }
    });

    $('btnExitXfer').addEventListener('click', async () => {
      if (!activeTransport || activeOp) return;
      try {
        await window.SP1R1tx.exitTransferMode(activeTransport);
        activeTransport = null; deviceState = null; factoryWipeConfirmed = false;
        queue = queue.filter((q) => q.origin === 'local');
        renderQueue();
        setStatus('Safely ejected — SP-1 rebooted cleanly.', 'ok');
      } catch (err) {
        activeTransport = null; deviceState = null; renderQueue();
        setStatus(`Eject warning: ${err.message}`, 'warn', true);
      }
    });

    // Dropzone
    const dropZone = $('dropZone');
    const fileInput = $('fileInput');
    dropZone.addEventListener('click', () => { if (!activeOp) fileInput.click(); });
    dropZone.addEventListener('keydown', (e) => {
      if (!activeOp && (e.key === 'Enter' || e.key === ' ')) { e.preventDefault(); fileInput.click(); }
    });
    dropZone.addEventListener('dragover', (e) => { e.preventDefault(); if (!activeOp) dropZone.classList.add('is-drag'); });
    dropZone.addEventListener('dragleave', () => dropZone.classList.remove('is-drag'));
    dropZone.addEventListener('drop', (e) => {
      e.preventDefault(); dropZone.classList.remove('is-drag');
      if (!activeOp && e.dataTransfer && e.dataTransfer.files) ingestFiles(e.dataTransfer.files);
    });
    fileInput.addEventListener('change', () => { ingestFiles(fileInput.files); fileInput.value = ''; });

    // Codec / options invalidation
    const reencodeOnChange = () => {
      encodeVersion++;
      updateCodecHint();
      let needRe = false;
      for (const q of queue) {
        if (q.origin === 'local' && !q.passthrough) {
          q.encodedStreams = null;
          q.status = 'Queued';
          q.statusTone = 'pending';
          q.progressPct = 0;
          needRe = true;
        }
      }
      renderQueue();
      if (needRe && !activeOp) encodePendingItems();
    };
    $('selCodec').addEventListener('change', reencodeOnChange);
    $('chkHeadroom').addEventListener('change', reencodeOnChange);
    $('btnOptionsToggle').addEventListener('click', () => {
      const open = $('optionsDrawer').hidden;
      $('optionsDrawer').hidden = !open;
      $('btnOptionsToggle').setAttribute('aria-expanded', String(open));
    });

    // Safe factory wipe confirmation
    $('chkPreserveStock').addEventListener('change', () => {
      const wantKeep = $('chkPreserveStock').checked;
      if (wantKeep) {
        factoryWipeConfirmed = false;
        $('wipeConfirmBar').hidden = true;
      } else if (deviceState && deviceState.stock) {
        $('wipeConfirmText').textContent = `Wipe all ${deviceState.stock.numSongs} factory tracks (+${fmtBytes(deviceState.stock.albumBytes)}) on next Sync?`;
        $('wipeConfirmBar').hidden = false;
        factoryWipeConfirmed = false;
      } else {
        factoryWipeConfirmed = true;
      }
      renderQueue();
    });
    $('btnKeepFactoryCancel').addEventListener('click', () => {
      $('chkPreserveStock').checked = true;
      factoryWipeConfirmed = false;
      $('wipeConfirmBar').hidden = true;
      renderQueue();
    });
    $('btnConfirmWipeFactory').addEventListener('click', () => {
      factoryWipeConfirmed = true;
      $('wipeConfirmBar').hidden = true;
      addLog('warn', 'INV', 'User confirmed factory album wipe on next Sync');
      renderQueue();
    });
    $('chkWipeR1').addEventListener('change', () => { updateStorageAndFooterUi(); renderFactorySection(); });

    // Factory collapse toggle
    $('btnFactoryToggle').addEventListener('click', () => {
      factoryExpanded = !factoryExpanded;
      renderFactorySection();
    });

    // Cancel active operation
    $('btnCancelOp').addEventListener('click', () => {
      if (!activeOp) return;
      activeOp.abortCtrl.abort();
      if (activeOp.kind === 'encode') {
        resetWorkerPool();
        for (const q of queue) {
          if (q.origin === 'local' && !q.encodedStreams && !q.passthrough) {
            q.progressPct = 0; q.status = 'Cancelled'; q.statusTone = 'pending';
          }
        }
      }
    });

    // Footer actions
    $('btnExportImg').addEventListener('click', exportZipPackage);
    $('btnTransfer').addEventListener('click', transferToDevice);

    // Console drawer
    const setConsoleOpen = (open) => {
      logOpen = open;
      $('consoleDrawer').hidden = !open;
      $('btnConsoleToggle').setAttribute('aria-expanded', String(open));
      updateConsoleHeader();
      if (open) renderFullLog();
    };
    $('btnConsoleToggle').addEventListener('click', () => setConsoleOpen(!logOpen));
    $('btnInspectLog').addEventListener('click', () => {
      setConsoleOpen(true);
      $('debugConsoleCard').scrollIntoView({ behavior: 'smooth', block: 'nearest' });
    });
    $('consoleFilters').addEventListener('click', (e) => {
      const b = e.target.closest('.chip-btn');
      if (!b || !b.dataset.filter) return;
      logFilter = b.dataset.filter;
      [...$('consoleFilters').querySelectorAll('.chip-btn')].forEach((c) => c.classList.toggle('is-active', c === b));
      renderFullLog();
    });
    $('btnCopyLog').addEventListener('click', async () => {
      try {
        await navigator.clipboard.writeText(buildSupportBundle());
        setStatus('Copied support log bundle to clipboard.', 'ok');
      } catch (_e) {}
    });
    $('btnDownloadLog').addEventListener('click', () => {
      const blob = new Blob([buildSupportBundle()], { type: 'text/plain;charset=utf-8' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `dub-special-convert-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.log`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
    });
    $('btnClearLog').addEventListener('click', () => {
      logEntries = []; warnErrCount = 0; updateConsoleHeader(); renderFullLog();
    });

    renderQueue();
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', wireUi);
  else wireUi();
})();
