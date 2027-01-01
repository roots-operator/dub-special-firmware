/*
 * (   (  ( dub+special )  )   ) — /library FAT32 USB Drive Manager & Pure-JS Converter
 *
 * Features:
 *   - Direct FAT32 DUBSPECIAL drive workflow via File System Access API (`showDirectoryPicker`)
 *   - Guided HOW_TO_FORMAT.TXT detection prompt (T1 + T2 2 s format chord in •• + Vol− mode)
 *   - Platform-aware Save-to-Files / Drag-and-Drop + Ready-to-Drop .zip workflow for Safari/iOS/Android/Firefox
 *   - Multi-worker pool (2-4 workers) with parallel 4-stem encoding & live progress/ETA/Cancel
 *   - Opt-in lazy-loaded browser AI 4-stem separation (HTDemucs ONNX via WebGPU / WASM fallback)
 *   - Focus-preserving inline Title/Artist editing (27-byte UTF-8 counter) + drag reorder + soft delete
 *   - Local audio & 4-stem mute audition via shared AudioContext
 *   - Collapsible Activity & Drive Console with Copy Support Bundle & .log export
 *
 * SPDX-License-Identifier: MIT
 */
(function () {
  'use strict';

  const ASSETS = window.SP1_CONVERT_ASSETS || {
    codecs: './vendor/sp1-codecs.js',
    worker: './vendor/sp1-convert-worker.js',
    stemSplitter: './vendor/sp1-stem-splitter.js',
    stemWorker: './vendor/sp1-stem-worker.js',
    ortDir: './vendor/ort/'
  };
  const $ = (id) => document.getElementById(id);

  function trKey(key, fallback) {
    if (window.SP1I18n && typeof window.SP1I18n.t === 'function') {
      const v = window.SP1I18n.t(key);
      if (v && v !== key) return v;
    }
    return fallback;
  }

  // ---- State ----
  let queue = [];
  // item: { id, origin: 'local'|'device-fat32', relPath, folderName, fileName, streamNames,
  //   name, artist, title, isStem, stemWav, streamCount, channels, bitsPerSample, sampleRate,
  //   totalFrames, sourceFiles, passthroughFile, passthroughSize, encodedStreams, streamBytes,
  //   codec, ext, blockParam, bpmX100, passthrough, status, statusTone, progressPct,
  //   pendingDelete, edited, encError }
  let seqId = 1;
  let encodeVersion = 1;
  let activeDriveHandle = null;
  let driveState = null; // result of SP1Fat32Drive.readDriveInventory()
  let activeOp = null; // { kind: 'encode'|'sync'|'ai-split', abortCtrl, startedMs }
  let dragSrcId = null;
  let syncCompleted = false;
  let stemSplitterPromise = null;

  // Multi-worker pool
  const POOL_SIZE = Math.min(Math.max(2, (navigator.hardwareConcurrency || 4) - 1), 4);
  let workers = []; // { idx, w, ready, busy, jobId }
  let workerJobs = [];
  let pendingWorkerMap = new Map();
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
    if (logFilter === 'drive') return e.cat === 'USB' || e.cat === 'FAT32' || e.cat === 'INV';
    if (logFilter === 'codec') return e.cat === 'CODEC' || e.cat === 'AI';
    if (logFilter === 'error') return e.level === 'warn' || e.level === 'error' || e.cat === 'ERR';
    return true;
  }

  function updateConsoleHeader() {
    const title = $('consoleTitle');
    const summary = $('consoleSummary');
    if (title) title.textContent = `${logOpen ? '▾' : '▸'} Activity & Drive Console`;
    if (summary) {
      const last = logEntries[logEntries.length - 1];
      const warnTxt = warnErrCount > 0 ? ` · ${warnErrCount} warning/error` : '';
      if (!logOpen) {
        const count = logEntries.length;
        summary.textContent = count > 0
          ? `${count} event${count === 1 ? '' : 's'} logged${warnTxt}`
          : 'Idle · 0 events';
      } else {
        summary.textContent = last ? `Last: [${last.cat}] ${last.msg.slice(0, 64)}${warnTxt}` : 'Idle · 0 events';
      }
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
    const D = window.SP1Fat32Drive;
    const lines = [
      '=== dub+special /library Support Log ===',
      `Time: ${new Date().toISOString()}`,
      `UA: ${navigator.userAgent}`,
      `DirectoryPicker: ${Boolean(D && D.isSupported())} | Platform: ${D ? D.detectPlatform() : '?'} | Workers: ${POOL_SIZE}`,
      `Codec: ${$('selCodec') ? $('selCodec').value : '?'} | Headroom: ${$('chkHeadroom') && $('chkHeadroom').checked ? '-3 dB' : '0 dB'}`,
      driveState
        ? `Drive: ${driveState.driveName} | needsFormat=${Boolean(driveState.needsFormat)} | tracks=${driveState.tracks.length} | usedBytes=${driveState.usedBytes}`
        : 'Drive: none open',
      '--- Events ---',
      ...logEntries.map((e) => `[${e.ts}] [${e.cat}] (${e.level}) ${e.msg}`)
    ];
    return lines.join('\n');
  }

  // ---- Helpers ----
  function setStatus(msg, tone = '', showLogLink = false, busy = false) {
    const el = $('convStatus');
    const txt = $('convStatusText');
    const link = $('btnInspectLog');
    const sp = $('convStatusSpinner');
    if (sp) sp.hidden = !busy;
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
    return `${(n / (1024 * 1024 * 1024)).toFixed(2)} GiB`;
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
        [...strip.querySelectorAll('.stem-btn')].forEach((sb) => sb.classList.toggle('is-muted', false));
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

  // ---- Platform-Aware Workflow Copy ----
  function updatePlatformWorkflowCard(forceShow = null) {
    const D = window.SP1Fat32Drive;
    const canPicker = D.isSupported();
    const plat = D.detectPlatform();
    const card = $('fallbackWorkflowCard');
    const titleEl = $('fallbackTitle');
    const leadEl = $('fallbackLead');
    const copyEl = $('fallbackCopyDesc');

    if (plat === 'ios') {
      if (titleEl) titleEl.textContent = 'iPhone / iPad Safari · Save to Files (DUBSPECIAL)';
      if (leadEl) leadEl.textContent = 'Safari on iPhone and iPad cannot write folders directly. Convert below, download tracks or the Ready-to-Drop .zip, and save into DUBSPECIAL in the Files app.';
      if (copyEl) copyEl.innerHTML = 'Open the <strong>Files</strong> app, extract or copy <code>tracks/</code>, <code>stems/</code>, and <code>playlist.json</code> into <code>DUBSPECIAL</code>, wait for Track LEDs to turn calm solid, then unplug.';
    } else if (plat === 'android') {
      if (titleEl) titleEl.textContent = 'Android · USB-C OTG Files (DUBSPECIAL)';
      if (leadEl) leadEl.textContent = 'Convert your audio below, download tracks or the Ready-to-Drop .zip, then copy into DUBSPECIAL using your Android Files app over USB-C OTG.';
      if (copyEl) copyEl.innerHTML = 'In your <strong>Files</strong> app, copy <code>tracks/</code>, <code>stems/</code>, and <code>playlist.json</code> into <code>DUBSPECIAL</code>, wait for Track LEDs to turn calm solid, and unmount/eject before unplugging.';
    } else {
      if (titleEl) titleEl.textContent = 'Safari / Firefox · Finder & Explorer Drag-and-Drop (DUBSPECIAL)';
      if (leadEl) leadEl.textContent = 'Direct drive writing is available in Chrome, Edge, and Brave. On Safari or Firefox, convert tracks below, export the Ready-to-Drop .zip, and drag into DUBSPECIAL.';
      if (copyEl) copyEl.innerHTML = 'Unzip and drag <code>tracks/</code>, <code>stems/</code>, and <code>playlist.json</code> onto <code>DUBSPECIAL</code> in Finder/Explorer, then <strong>Safely Eject</strong> before unplugging.';
    }

    if (forceShow !== null) {
      card.hidden = !forceShow;
    } else if (!canPicker && !activeDriveHandle) {
      card.hidden = false;
    }
  }

  // ---- Storage Policy & Calculations (Decision 5: computed used bytes vs 3.68 GiB) ----
  function computeStorageStats() {
    const D = window.SP1Fat32Drive;
    const capacityBytes = D.NOMINAL_CAPACITY_BYTES;
    const maxTracks = D.MAX_TRACKS;

    let driveKeptBytes = 0;
    let driveKeptCount = 0;
    let driveDeletedBytes = 0;
    for (const q of queue) {
      if (q.origin !== 'device-fat32') continue;
      const sz = (q.streamBytes || []).reduce((a, b) => a + (b || 0), 0);
      if (q.pendingDelete) driveDeletedBytes += sz;
      else { driveKeptBytes += sz; driveKeptCount++; }
    }

    const otherUsedBytes = driveState && !driveState.needsFormat
      ? Math.max(0, (driveState.usedBytes || 0) - (driveKeptBytes + driveDeletedBytes))
      : 0;
    const driveUsedBytes = otherUsedBytes + driveKeptBytes;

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

    const totalUsedAfter = driveUsedBytes + queuedBytes;
    const freeBytes = Math.max(0, capacityBytes - totalUsedAfter);
    const totalTracks = driveKeptCount + localCount;
    const overflow = totalUsedAfter > capacityBytes || totalTracks > maxTracks;
    return {
      capacityBytes,
      driveUsedBytes,
      queuedBytes,
      totalUsedAfter,
      freeBytes,
      totalTracks,
      maxTracks,
      overflow
    };
  }

  function updateStorageAndFooterUi() {
    const D = window.SP1Fat32Drive;
    const canPicker = D.isSupported();
    const badge = $('sp1ConnBadge');
    const sub = $('deviceSubText');
    const openBtn = $('btnOpenDrive');
    const wfToggle = $('btnWorkflowToggle');
    const connBar = $('connectedBar');
    const panel = $('storagePanel');
    const ejectBanner = $('ejectReminder');

    openBtn.hidden = !canPicker;
    wfToggle.hidden = false;

    if (activeOp && activeOp.kind === 'scan') {
      badge.textContent = 'Reading…';
      badge.className = 'conn-pill warn';
      sub.textContent = 'Scanning DUBSPECIAL folders and audio headers…';
      openBtn.hidden = true;
      connBar.hidden = false;
      if (ejectBanner) ejectBanner.hidden = true;
    } else if (!activeDriveHandle) {
      badge.textContent = 'No Drive Open';
      badge.className = 'conn-pill';
      sub.innerHTML = canPicker
        ? 'Open your <strong>DUBSPECIAL</strong> drive (hold <kbd>•• + Vol−</kbd> at power-on), or convert audio offline.'
        : 'Convert audio locally in pure JS, then save or drag tracks onto your <strong>DUBSPECIAL</strong> SP-1 drive.';
      connBar.hidden = true;
      if (ejectBanner) ejectBanner.hidden = true;
    } else if (driveState && driveState.needsFormat) {
      badge.textContent = 'Setup Mode (Unformatted)';
      badge.className = 'conn-pill warn';
      sub.textContent = 'Detected HOW_TO_FORMAT.TXT — hold T1 + T2 for 2 s on your SP-1 to format as DUBSPECIAL.';
      openBtn.hidden = true;
      connBar.hidden = false;
      if (ejectBanner) ejectBanner.hidden = true;
    } else {
      const name = (driveState && driveState.driveName) || activeDriveHandle.name || 'DUBSPECIAL';
      badge.textContent = `Drive Open (${name})`;
      badge.className = 'conn-pill live';
      sub.textContent = `${name} mounted · Direct FAT32 sync (/tracks/, /stems/, /playlist.json)`;
      openBtn.hidden = true;
      connBar.hidden = false;
      if (ejectBanner) ejectBanner.hidden = !syncCompleted;
    }

    const st = computeStorageStats();
    const showPanel = Boolean(activeDriveHandle && driveState && !driveState.needsFormat) || queue.length > 0;
    panel.hidden = !showPanel;
    if (showPanel) {
      const pct = (v) => `${Math.min(100, (v / st.capacityBytes) * 100).toFixed(2)}%`;
      $('segDriveUsed').style.width = pct(st.driveUsedBytes);
      $('segQueued').style.width = pct(st.queuedBytes);

      const driveLabel = (driveState && driveState.driveName) || (activeDriveHandle && activeDriveHandle.name) || 'DUBSPECIAL';
      const legDot = document.createElement('i');
      legDot.className = 'leg-dot r1';
      $('legDriveUsed').replaceChildren(legDot, document.createTextNode(`On ${driveLabel} ${fmtBytes(st.driveUsedBytes)}`));
      $('legDriveUsed').hidden = !activeDriveHandle || (driveState && driveState.needsFormat);
      $('legQueued').innerHTML = `<i class="leg-dot queued"></i>+Queued ${fmtBytes(st.queuedBytes)}`;
      $('legQueued').hidden = st.queuedBytes === 0;
      $('storageSpace').textContent = `${fmtBytes(st.totalUsedAfter)} used · ${fmtBytes(st.freeBytes)} free of 3.68 GiB`;
      $('storageCount').textContent = `${st.totalTracks} / ${st.maxTracks} tracks`;

      const warn = $('storageWarn');
      if (st.totalTracks > st.maxTracks) {
        warn.hidden = false;
        warn.textContent = `Track limit exceeded (${st.totalTracks} / ${st.maxTracks}). Remove ${st.totalTracks - st.maxTracks} track(s) before writing.`;
      } else if (st.overflow) {
        warn.hidden = false;
        warn.textContent = 'Estimated size exceeds nominal 3.68 GiB DUBSPECIAL capacity. Try QOA or remove tracks.';
      } else {
        warn.hidden = true;
      }
    }

    // Footer diff summary & buttons
    const localItems = queue.filter((q) => q.origin === 'local');
    const delCount = queue.filter((q) => q.origin === 'device-fat32' && q.pendingDelete).length;
    const editCount = queue.filter((q) => q.origin === 'device-fat32' && q.edited && !q.pendingDelete).length;
    const parts = [];
    if (localItems.length) parts.push(`+${localItems.length} to write`);
    if (editCount) parts.push(`${editCount} edited`);
    if (delCount) parts.push(`${delCount} to delete`);
    const hasChanges = parts.length > 0;
    $('syncDiffSummary').textContent = hasChanges ? `Pending: ${parts.join(' · ')}` : 'No pending changes.';

    const busy = Boolean(activeOp);
    const driveReady = Boolean(activeDriveHandle && driveState && !driveState.needsFormat);
    $('btnTransfer').disabled = busy || !driveReady || !hasChanges || st.overflow;
    $('btnExportImg').disabled = busy || localItems.length === 0;
    const aiBtn = $('btnAiSplit');
    const aiWrap = $('aiSplitWrap');
    const canAiSplit = queue.some(isAiSplittableItem);
    const tFn = window.SP1I18n && typeof window.SP1I18n.t === 'function' ? window.SP1I18n.t : null;
    const disabledTip = (tFn && tFn('conv.ai.disabledTip', 'Drop a stereo track first to enable 4-stem AI splitting')) || 'Drop a stereo track first to enable 4-stem AI splitting';
    const readyTip = 'Separate a queued stereo track into 4 stems locally';
    if (aiBtn) {
      aiBtn.disabled = busy || !canAiSplit;
      aiBtn.title = canAiSplit ? readyTip : disabledTip;
    }
    if (aiWrap) aiWrap.title = canAiSplit ? readyTip : disabledTip;
    const mobileNote = $('aiSplitMobileNote');
    if (mobileNote) {
      const plat = D.detectPlatform();
      const isTouchNarrow = typeof window !== 'undefined' && window.matchMedia && window.matchMedia('(pointer: coarse)').matches && window.innerWidth <= 900;
      const showMobileNote = plat === 'ios' || plat === 'android' || isTouchNarrow;
      mobileNote.hidden = !(showMobileNote && (canAiSplit || (activeOp && activeOp.kind === 'ai-split')));
      if (!mobileNote.hidden) {
        mobileNote.textContent = trKey('conv.ai.mobileNote', 'Best on desktop — AI stem separation uses ~1 GB RAM and may reload mobile browser tabs.');
      }
    }
    $('dropZone').classList.toggle('is-locked', busy);
    $('selCodec').disabled = busy;
    $('chkHeadroom').disabled = busy;
    if ($('chkMp3Pass')) $('chkMp3Pass').disabled = busy;
    if ($('btnRefresh')) $('btnRefresh').disabled = busy;
    if ($('btnChangeDrive')) $('btnChangeDrive').disabled = busy;
    if ($('btnOpenDrive')) $('btnOpenDrive').disabled = busy;
  }

  function isAiSplittableItem(item) {
    return Boolean(
      item &&
      item.origin === 'local' &&
      !item.isStem &&
      !item.stemWav &&
      item.sourceFiles &&
      item.sourceFiles.length === 1 &&
      !/\.qoa$/i.test(item.sourceFiles[0].name)
    );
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
    if (item.origin === 'device-fat32') {
      const total = (item.streamBytes || []).reduce((a, b) => a + (b || 0), 0);
      return `${(item.codec || 'qoa').toUpperCase()} · ${fmtBytes(total)}${dur ? ' · ' + dur : ''}`;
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
    if (item.origin === 'device-fat32') {
      return item.edited ? { text: 'Edited', tone: 'edited' } : { text: 'On Drive', tone: 'on-device' };
    }
    if (item.passthrough) return { text: 'Pass-through', tone: 'pass' };
    if (item.encodedStreams && item.encodedStreams.length) return { text: 'Ready', tone: 'on-device' };
    if (item.progressPct > 0 && item.progressPct < 100) return { text: `Converting ${item.progressPct}%`, tone: 'pass' };
    return { text: item.status || 'Queued', tone: item.statusTone || 'pending' };
  }

  async function downloadSingleItem(item, index1) {
    const D = window.SP1Fat32Drive;
    await materializePassthrough([item]);
    if (!item.encodedStreams || !item.encodedStreams.length) {
      setStatus(`"${item.title}" is not encoded yet.`, 'warn');
      return;
    }
    const ext = item.ext || item.codec || 'qoa';
    if (item.isStem && item.encodedStreams.length === 4) {
      const zip = D.buildReadyToDropZip([item]);
      const blob = new Blob([zip], { type: 'application/zip' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = `${D.formatStemFolderName(index1, item.artist, item.title)}-stems.zip`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
      addLog('ok', 'CODEC', `Downloaded 4-stem archive for "${item.title}"`);
      return;
    }
    const blob = new Blob([item.encodedStreams[0]], { type: 'application/octet-stream' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = D.formatTrackFilename(index1, item.artist, item.title, ext);
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1500);
    addLog('ok', 'CODEC', `Downloaded ${a.download}`);
  }

  function renderQueue() {
    updateStorageAndFooterUi();
    const body = $('queueBody');
    if (!body) return;
    body.innerHTML = '';

    if (queue.length === 0) {
      const tr = document.createElement('tr');
      const td = document.createElement('td');
      td.colSpan = 6;
      td.className = 'muted-cell';
      td.textContent = activeDriveHandle
        ? (driveState && driveState.needsFormat
            ? 'Hold T1 + T2 for 2 s on SP-1 to format DUBSPECIAL, then click Re-open SP-1 Drive.'
            : 'No tracks on DUBSPECIAL yet. Drop audio files above to convert and write directly.')
        : 'No tracks loaded yet. Open DUBSPECIAL or drop audio files above.';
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
        queue.forEach((q) => { if (q.origin === 'device-fat32') q.edited = true; });
        renderQueue();
      });

      const tdNum = document.createElement('td');
      tdNum.className = 'col-num';
      const handle = document.createElement('span');
      handle.className = 'drag-handle';
      handle.textContent = '≡';
      handle.title = 'Drag to reorder (or Alt+↑/↓)';
      tdNum.append(handle, document.createTextNode(String(idx + 1)));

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
        if (item.origin === 'device-fat32') item.edited = true;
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
        if (item.origin === 'device-fat32') item.edited = true;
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

      const tdKind = document.createElement('td');
      const kb = document.createElement('span');
      kb.className = 'badge layout';
      kb.textContent = layoutLabel(item);
      tdKind.appendChild(kb);

      const tdSize = document.createElement('td');
      tdSize.className = 'js-size';
      tdSize.textContent = formatSizeCell(item);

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
      const canDownloadLocal = item.origin === 'local' && (
        (item.encodedStreams && item.encodedStreams.length >= 1) ||
        (item.passthrough && item.passthroughFile)
      );
      if (canDownloadLocal) {
        acts.appendChild(mkBtn('⬇', item.isStem ? 'Download 4-stem .zip' : 'Download encoded file', () => {
          downloadSingleItem(item, idx + 1).catch((err) => setStatus(`Download failed: ${err.message}`, 'warn', true));
        }, busy, 'download-btn'));
      }
      if (isAiSplittableItem(item)) {
        const aiRowBtn = document.createElement('button');
        aiRowBtn.type = 'button';
        aiRowBtn.className = 'btn small';
        aiRowBtn.dataset.action = 'ai-split';
        aiRowBtn.dataset.itemId = String(item.id);
        aiRowBtn.textContent = trKey('conv.ai.rowBtn', '4 Stems');
        aiRowBtn.title = trKey('conv.ai.btn', 'Split into 4 Stems (AI)');
        aiRowBtn.disabled = busy;
        aiRowBtn.addEventListener('click', () => {
          splitItemWithAi(item.id);
        });
        acts.appendChild(aiRowBtn);
      }
      if (item.origin === 'device-fat32') {
        if (item.pendingDelete) {
          acts.appendChild(mkBtn('↩', 'Undo delete', () => { item.pendingDelete = false; renderQueue(); }, busy));
        } else {
          acts.appendChild(mkBtn('×', 'Mark for delete on Write', () => { item.pendingDelete = true; renderQueue(); }, busy));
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
    queue.forEach((q) => { if (q.origin === 'device-fat32') q.edited = true; });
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

  function setAiCard(visible, pct, statusText, indeterminate = false) {
    const card = $('aiSplitCard');
    const bar = $('aiSplitProgressBar');
    const statusEl = $('aiSplitStatus');
    if (card) card.hidden = !visible;
    if (!visible) return;
    if (bar) {
      if (indeterminate) {
        bar.removeAttribute('value');
      } else {
        bar.value = Math.max(0, Math.min(100, Math.round(Number(pct) || 0)));
      }
    }
    if (statusEl && statusText !== undefined) {
      statusEl.textContent = statusText;
    }
  }

  function loadStemSplitter() {
    if (window.SP1StemSplitter) return Promise.resolve(window.SP1StemSplitter);
    if (stemSplitterPromise) return stemSplitterPromise;
    stemSplitterPromise = new Promise((resolve, reject) => {
      const sc = document.createElement('script');
      sc.src = new URL(ASSETS.stemSplitter || './vendor/sp1-stem-splitter.js', location.href).href;
      sc.onload = () => {
        if (window.SP1StemSplitter) resolve(window.SP1StemSplitter);
        else {
          stemSplitterPromise = null;
          reject(new Error('SP1StemSplitter failed to initialize'));
        }
      };
      sc.onerror = () => {
        stemSplitterPromise = null;
        reject(new Error('Failed to load AI stem splitter module'));
      };
      document.head.appendChild(sc);
    });
    return stemSplitterPromise;
  }

  async function decodeSourceForAi(file) {
    if (/\.wav$/i.test(file.name)) {
      const ab = await file.arrayBuffer();
      const dec = window.SP1Codecs.decodeWavMultichannel(new Uint8Array(ab));
      const leftF32 = new Float32Array(dec.channelData[0]);
      const rightF32 = dec.channels > 1 ? new Float32Array(dec.channelData[1]) : leftF32.slice();
      return { leftF32, rightF32, sampleRate: dec.sampleRate };
    }
    const ab = await file.arrayBuffer();
    const ctx = getSharedAudioCtx();
    const buf = await ctx.decodeAudioData(ab);
    const leftF32 = new Float32Array(buf.getChannelData(0));
    const rightF32 = buf.numberOfChannels > 1 ? new Float32Array(buf.getChannelData(1)) : leftF32.slice();
    return { leftF32, rightF32, sampleRate: buf.sampleRate };
  }

  async function splitItemWithAi(itemId) {
    if (activeOp) return false;
    const item = itemId != null
      ? queue.find((q) => q.id === itemId)
      : queue.find(isAiSplittableItem);
    if (!isAiSplittableItem(item)) {
      setStatus(trKey('conv.ai.noTrack', 'Add a stereo audio track first to split into 4 stems.'), 'warn');
      return false;
    }

    if (activeAudio && activeAudio.itemId === item.id) stopAudition();

    const abortCtrl = new AbortController();
    activeOp = { kind: 'ai-split', abortCtrl, startedMs: performance.now() };
    updateStorageAndFooterUi();
    setAiCard(true, 0, trKey('conv.ai.loading', 'Loading AI stem splitter...'), true);
    addLog('info', 'AI', `Starting AI 4-stem split for "${item.title}"`);

    let succeeded = false;
    try {
      const splitter = await loadStemSplitter();
      if (abortCtrl.signal.aborted) {
        throw Object.assign(new Error('AI stem split cancelled'), { name: 'AbortError' });
      }
      const decoded = await decodeSourceForAi(item.sourceFiles[0]);
      if (abortCtrl.signal.aborted) {
        throw Object.assign(new Error('AI stem split cancelled'), { name: 'AbortError' });
      }

      const res = await splitter.splitAudio({
        leftF32: decoded.leftF32,
        rightF32: decoded.rightF32,
        sampleRate: decoded.sampleRate,
        signal: abortCtrl.signal,
        onProgress: (p) => {
          if (p.phase === 'cache') {
            setAiCard(true, 10, trKey('conv.ai.cache', 'Loaded AI model from browser cache'), false);
          } else if (p.phase === 'download') {
            const label = trKey('conv.ai.download', 'Downloading AI model (cached for future use)');
            setAiCard(true, p.pct, `${label} · ${p.detail}`, false);
          } else if (p.phase === 'init') {
            const label = trKey('conv.ai.init', 'Initializing AI runtime');
            setAiCard(true, 15, `${label} · ${p.detail}`, p.pct < 100);
          } else if (p.phase === 'resample') {
            const label = trKey('conv.ai.resample', 'Resampling audio');
            setAiCard(true, p.pct >= 90 ? 98 : 18, `${label} · ${p.detail}`, false);
          } else if (p.phase === 'split') {
            const label = trKey('conv.ai.split', 'Splitting into 4 stems');
            setAiCard(true, p.pct, `${label} · ${p.detail}`, false);
          }
        }
      });

      const stemFiles = [];
      const stemNames = [];
      for (const st of res.stems) {
        const len = st.leftF32.length;
        const inter = new Float32Array(len * 2);
        for (let i = 0; i < len; i++) {
          inter[i * 2] = st.leftF32[i];
          inter[i * 2 + 1] = st.rightF32[i];
        }
        const wavBytes = window.SP1Codecs.encodeWav(inter, 2, res.sampleRate || 48000, 16, { dither: true });
        stemFiles.push(new File([wavBytes], `${st.name}.wav`, { type: 'audio/wav' }));
        stemNames.push(st.name);
      }

      item.isStem = true;
      item.stemWav = false;
      item.streamCount = 4;
      item.streamNames = stemNames;
      item.channels = 2;
      item.sampleRate = res.sampleRate || 48000;
      item.totalFrames = res.stems[0] ? res.stems[0].leftF32.length : item.totalFrames;
      item.sourceFiles = stemFiles;
      item.passthrough = false;
      item.passthroughFile = null;
      item.passthroughSize = 0;
      item.encodedStreams = null;
      item.encError = null;
      item.status = 'Queued';
      item.statusTone = 'pending';
      item.progressPct = 0;

      addLog('ok', 'AI', `Split "${item.title}" into 4 stems [${stemNames.join(', ')}] via ${(res.backend || 'wasm').toUpperCase()}`);
      succeeded = true;
    } catch (err) {
      if (err && err.name === 'AbortError') {
        addLog('warn', 'AI', `AI stem split cancelled for "${item.title}"`);
        setStatus(trKey('conv.ai.cancelled', 'AI stem split cancelled.'), '');
      } else {
        addLog('error', 'AI', err && err.message ? err.message : String(err));
        setStatus(`${trKey('conv.ai.failed', 'AI stem split failed')}: ${err && err.message ? err.message : err}`, 'warn', true);
      }
    } finally {
      activeOp = null;
      setAiCard(false);
      renderQueue();
    }

    if (succeeded) {
      const ok = await encodePendingItems();
      if (ok) {
        setStatus(`${trKey('conv.ai.done', 'Split into 4 stems (Bass · Drums · Lead · Riddim) and encoded ready for DUBSPECIAL.')}`, 'ok');
      }
      return ok;
    }
    return false;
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

  // ---- File Ingestion ----
  async function ingestFiles(fileList) {
    if (activeOp) return;
    const files = Array.from(fileList || []);
    if (!files.length) return;
    const C = window.SP1Codecs;
    const targetCodec = $('selCodec').value;
    const headroomOn = $('chkHeadroom').checked;
    let added = 0;

    for (const f of files) {
      const head = new Uint8Array(await f.slice(0, Math.min(f.size, 65536)).arrayBuffer());

      if (/\.zip$/i.test(f.name)) {
        try {
          const entries = await C.extractZipEntries(await f.arrayBuffer());
          const audioEntries = entries.filter((e) => /\.(wav|qoa|mp3|flac|m4a)$/i.test(e.name) && !window.SP1Fat32Drive.isIgnoredEntryName(e.name.split('/').pop()));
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
        const mp3PassOn = Boolean($('chkMp3Pass') && $('chkMp3Pass').checked && !headroomOn && /\.mp3$/i.test(f.name));
        if (mp3PassOn && window.SP1Fat32Drive && typeof window.SP1Fat32Drive.inspectAudioFile === 'function') {
          const mp3Meta = await window.SP1Fat32Drive.inspectAudioFile(f);
          if (mp3Meta && mp3Meta.codec === 'mp3') {
            queue.push({
              id: seqId++, origin: 'local', name: f.name,
              artist: C.truncateUtf8Bytes((mp3Meta.id3Artist && mp3Meta.id3Artist.trim()) || at.artist, 27),
              title: C.truncateUtf8Bytes((mp3Meta.id3Title && mp3Meta.id3Title.trim()) || at.title, 27),
              isStem: false, stemWav: false, channels: mp3Meta.channels || 2,
              bitsPerSample: 16, sampleRate: mp3Meta.sampleRate || 44100,
              totalFrames: mp3Meta.totalFrames || 0,
              sourceFiles: [f], passthroughFile: f, passthroughSize: f.size, encodedStreams: null,
              codec: 'mp3', ext: 'mp3', blockParam: mp3Meta.blockParam || 0,
              passthrough: true, status: 'Pass-through', statusTone: 'pass', progressPct: 100
            });
            added++;
            continue;
          }
        }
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

  // ---- Ready-to-Drop Folder (.zip) Export ----
  async function exportReadyToDropZip() {
    const locals = queue.filter((q) => q.origin === 'local');
    if (!locals.length) {
      setStatus('Drop audio tracks first to export a ready-to-drop folder (.zip).', 'warn');
      return;
    }
    const ok = await encodePendingItems();
    if (!ok) return;
    await materializePassthrough(locals);
    try {
      const zip = window.SP1Fat32Drive.buildReadyToDropZip(locals);
      const blob = new Blob([zip], { type: 'application/zip' });
      const a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = 'dub-special-drive-folder.zip';
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
      addLog('ok', 'FAT32', `Exported dub-special-drive-folder.zip (${fmtBytes(zip.length)}, ${locals.length} track(s))`);
      setStatus(`Exported Ready-to-Drop Folder (${fmtBytes(zip.length)}) — extract tracks/, stems/, and playlist.json onto DUBSPECIAL.`, 'ok');
    } catch (err) {
      addLog('error', 'FAT32', `Export failed: ${err.message}`);
      setStatus(err.message, 'warn', true);
    }
  }

  // ---- FAT32 Drive Inventory & Sync ----
  async function loadInventoryFromDrive(rootHandle) {
    const ownOp = !activeOp;
    const abortCtrl = ownOp ? new AbortController() : activeOp.abortCtrl;
    if (ownOp) {
      activeOp = { kind: 'scan', abortCtrl, startedMs: performance.now() };
    }
    updateStorageAndFooterUi();
    setStatus('Reading SP-1 FAT32 drive — listing folders...', '', false, true);
    setOpCard(true, 'Reading', 'Listing folders on SP-1 drive...', '0%', 3);

    let lastUiMs = 0;
    let inv = null;
    try {
      inv = await window.SP1Fat32Drive.readDriveInventory(rootHandle, {
        signal: abortCtrl.signal,
        onProgress: (prog) => {
          const nowMs = performance.now();
          const isFinal = prog.total > 0 && prog.done >= prog.total;
          if (!isFinal && nowMs - lastUiMs < 40) return;
          lastUiMs = nowMs;
          const pct = Math.max(0, Math.min(100, Number(prog.pct) || 0));
          const meta = prog.total > 0 ? `${prog.done} / ${prog.total} · ${Math.round(pct)}%` : `${Math.round(pct)}%`;
          setOpCard(true, prog.phase || 'Reading', prog.label || 'Reading SP-1 drive...', meta, pct);
          const countTxt = prog.total > 0 ? ` (${prog.done}/${prog.total})` : '';
          setStatus(`Reading SP-1 FAT32 drive${countTxt} — ${prog.label}...`, '', false, true);
        }
      });
    } catch (err) {
      if (err && err.name === 'AbortError') {
        addLog('warn', 'FAT32', 'Drive scan cancelled by user');
        setStatus('Cancelled reading SP-1 drive.', 'warn', false, false);
        return null;
      }
      addLog('error', 'FAT32', `Failed reading drive: ${err.message}`);
      setStatus(`Could not read SP-1 drive: ${err.message}`, 'warn', true, false);
      return null;
    } finally {
      if (ownOp) {
        activeOp = null;
        setOpCard(false);
        updateStorageAndFooterUi();
      }
    }

    if (!inv.needsFormat && inv.isLikelySp1Drive === false) {
      activeDriveHandle = null;
      driveState = null;
      $('formatPromptBox').hidden = true;
      addLog('warn', 'FAT32', `Rejected folder "${inv.driveName}" — not an SP-1 DUBSPECIAL drive (missing /tracks/ and /stems/)`);
      renderQueue();
      setStatus(`Selected folder "${inv.driveName}" is not an SP-1 DUBSPECIAL drive (missing /tracks/ and /stems/). Click Open SP-1 Drive and choose DUBSPECIAL under Locations.`, 'warn', true);
      return null;
    }
    driveState = inv;

    if (inv.needsFormat) {
      $('formatPromptBox').hidden = false;
      $('formatPromptDesc').innerHTML = `Detected <code>${inv.formatDocName || 'HOW_TO_FORMAT.TXT'}</code> on your SP-1. Existing legacy audio is preserved safely. To initialize a <code>DUBSPECIAL</code> FAT32 drive (erases current eMMC audio), hold <span class="chord-pill">T1 + T2</span> for 2 seconds on your SP-1 while in USB Drive Mode (<span class="chord-pill">•• + Vol−</span>), wait for <code>DUBSPECIAL</code> to remount, then click <strong>Re-open SP-1 Drive</strong>.`;
      queue = queue.filter((q) => q.origin === 'local');
      renderQueue();
      setStatus('SP-1 is not formatted for FAT32 yet. Hold T1 + T2 for 2 s on SP-1 to format DUBSPECIAL, then re-open.', 'warn');
      return inv;
    }

    $('formatPromptBox').hidden = true;
    const localOnly = queue.filter((q) => q.origin === 'local');
    const devItems = inv.tracks.map((t) => ({
      id: seqId++,
      origin: 'device-fat32',
      relPath: t.relPath,
      folderName: t.folderName || '',
      fileName: t.fileName || '',
      streamNames: t.streamNames || [],
      name: t.title,
      artist: t.artist,
      title: t.title,
      isStem: Boolean(t.isStem),
      stemWav: false,
      streamCount: t.streamCount || 1,
      channels: t.channels || 2,
      bitsPerSample: t.bitsPerSample || 16,
      sampleRate: t.sampleRate || 48000,
      totalFrames: t.totalFrames || 0,
      streamBytes: t.streamBytes || [0],
      codec: t.codec || 'qoa',
      ext: t.ext || t.codec || 'qoa',
      blockParam: t.blockParam || 0,
      bpmX100: t.bpmX100 || 0,
      encodedStreams: null,
      pendingDelete: false,
      edited: false,
      status: 'On Drive',
      statusTone: 'on-device',
      progressPct: 100
    }));
    queue = [...devItems, ...localOnly];
    renderQueue();
    setStatus(`Opened "${inv.driveName}" — ${devItems.length} track(s) loaded (${fmtBytes(inv.usedBytes)} used of 3.68 GiB).`, 'ok');
    return inv;
  }

  async function openDriveHandle(handle) {
    activeDriveHandle = handle;
    syncCompleted = false;
    $('fallbackWorkflowCard').hidden = true;
    return loadInventoryFromDrive(handle);
  }

  async function pickAndOpenDrive() {
    if (!window.SP1Fat32Drive.isSupported()) {
      updatePlatformWorkflowCard(true);
      setStatus('Direct folder picker is unavailable in this browser — use Download or Export Ready-to-Drop Folder (.zip).', 'warn');
      return null;
    }
    try {
      const handle = await window.showDirectoryPicker({ id: 'dubspecial-drive', mode: 'readwrite' });
      return await openDriveHandle(handle);
    } catch (err) {
      if (err && err.name === 'AbortError') return null;
      addLog('error', 'FAT32', `Failed opening drive: ${err.message}`);
      setStatus(`Could not open SP-1 drive: ${err.message}`, 'warn', true);
      return null;
    }
  }

  async function writeChangesToDrive() {
    if (!activeDriveHandle || !driveState || driveState.needsFormat) {
      setStatus('Open your formatted DUBSPECIAL drive first.', 'warn');
      return;
    }
    const locals = queue.filter((q) => q.origin === 'local');
    if (locals.some((q) => !q.passthrough && (!q.encodedStreams || !q.encodedStreams.length))) {
      const ok = await encodePendingItems();
      if (!ok) return;
    }
    await materializePassthrough(locals);

    const abortCtrl = new AbortController();
    activeOp = { kind: 'sync', abortCtrl, startedMs: performance.now() };
    updateStorageAndFooterUi();
    setOpCard(true, 'Writing', 'Preparing DUBSPECIAL sync...', '0%', 0);
    addLog('info', 'FAT32', 'Starting Write to SP-1 Drive...');
    try {
      await window.SP1Fat32Drive.syncToDrive(activeDriveHandle, queue, (prog) => {
        const speedTxt = prog.speedBps > 0 ? ` · ${(prog.speedBps / 1024).toFixed(0)} KB/s` : '';
        const bytesTxt = prog.total > 0 ? `${fmtBytes(prog.done)} / ${fmtBytes(prog.total)} · ` : '';
        setOpCard(true, 'Writing', `Writing ${prog.label} to DUBSPECIAL...`, `${bytesTxt}${Math.round(prog.pct)}%${speedTxt}`, prog.pct);
      }, { signal: abortCtrl.signal });

      syncCompleted = true;
      queue = [];
      await loadInventoryFromDrive(activeDriveHandle);
      setStatus('Saved changes to DUBSPECIAL (/tracks/, /stems/, /playlist.json). Safely Eject before unplugging SP-1.', 'ok');
    } catch (err) {
      if (err && err.name === 'AbortError') {
        addLog('warn', 'FAT32', 'Write cancelled');
        setStatus('Write cancelled.', '');
      } else {
        addLog('error', 'FAT32', `Write error: ${err.message}`);
        setStatus(`Drive write failed: ${err.message}`, 'warn', true);
      }
    } finally {
      activeOp = null;
      setOpCard(false);
      renderQueue();
    }
  }

  // ---- Wire UI ----
  function wireUi() {
    window.SP1Fat32Drive.setLogSink((ev) => addLog(ev.level, ev.cat, ev.msg));
    addLog('info', 'SYS', `Ready · DirectoryPicker=${window.SP1Fat32Drive.isSupported()} Platform=${window.SP1Fat32Drive.detectPlatform()} Workers=${POOL_SIZE}`);
    updateCodecHint();
    updatePlatformWorkflowCard();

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

    window.addEventListener('beforeunload', (e) => {
      if (activeOp && activeOp.kind === 'sync') {
        e.preventDefault();
        e.returnValue = '';
      }
    });

    // Drive & workflow buttons
    $('btnOpenDrive').addEventListener('click', pickAndOpenDrive);
    $('btnChangeDrive').addEventListener('click', pickAndOpenDrive);
    $('btnReopenDrive').addEventListener('click', pickAndOpenDrive);
    $('btnCloseFormatPrompt').addEventListener('click', () => { $('formatPromptBox').hidden = true; });
    $('btnWorkflowToggle').addEventListener('click', () => {
      updatePlatformWorkflowCard($('fallbackWorkflowCard').hidden);
    });
    $('btnCloseFallbackCard').addEventListener('click', () => { $('fallbackWorkflowCard').hidden = true; });
    $('btnRefresh').addEventListener('click', async () => {
      if (!activeDriveHandle || activeOp) return;
      try { await loadInventoryFromDrive(activeDriveHandle); }
      catch (err) { setStatus(`Refresh failed: ${err.message}`, 'warn', true); }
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
    if ($('chkMp3Pass')) {
      $('chkMp3Pass').addEventListener('change', async () => {
        encodeVersion++;
        const mp3PassOn = Boolean($('chkMp3Pass').checked && !$('chkHeadroom').checked);
        let needRe = false;
        for (const q of queue) {
          if (q.origin !== 'local' || q.isStem || q.stemWav) continue;
          const src = q.sourceFiles && q.sourceFiles.length === 1 ? q.sourceFiles[0] : null;
          if (!src || !/\.mp3$/i.test(src.name)) continue;
          if (mp3PassOn && window.SP1Fat32Drive && typeof window.SP1Fat32Drive.inspectAudioFile === 'function') {
            const mp3Meta = await window.SP1Fat32Drive.inspectAudioFile(src);
            if (mp3Meta && mp3Meta.codec === 'mp3') {
              q.passthrough = true;
              q.passthroughFile = src;
              q.passthroughSize = src.size;
              q.encodedStreams = null;
              q.codec = 'mp3';
              q.ext = 'mp3';
              q.channels = mp3Meta.channels || 2;
              q.sampleRate = mp3Meta.sampleRate || 44100;
              q.totalFrames = mp3Meta.totalFrames || 0;
              q.status = 'Pass-through';
              q.statusTone = 'pass';
              q.progressPct = 100;
              continue;
            }
          }
          if (q.passthrough && q.codec === 'mp3') {
            q.passthrough = false;
            q.passthroughFile = null;
            q.passthroughSize = 0;
            q.encodedStreams = null;
            q.codec = $('selCodec').value;
            q.ext = q.codec;
            q.sampleRate = 48000;
            q.status = 'Queued';
            q.statusTone = 'pending';
            q.progressPct = 0;
            needRe = true;
          }
        }
        renderQueue();
        if (needRe && !activeOp) encodePendingItems();
      });
    }
    $('btnOptionsToggle').addEventListener('click', () => {
      const open = $('optionsDrawer').hidden;
      $('optionsDrawer').hidden = !open;
      $('btnOptionsToggle').setAttribute('aria-expanded', String(open));
    });

    // AI 4-stem split actions
    if ($('btnAiSplit')) {
      $('btnAiSplit').addEventListener('click', () => {
        const target = queue.find(isAiSplittableItem);
        if (target) splitItemWithAi(target.id);
      });
    }
    if ($('btnAiSplitCancel')) {
      $('btnAiSplitCancel').addEventListener('click', () => {
        if (!activeOp || activeOp.kind !== 'ai-split') return;
        activeOp.abortCtrl.abort();
        if (window.SP1StemSplitter) window.SP1StemSplitter.terminate();
      });
    }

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
    $('btnExportImg').addEventListener('click', exportReadyToDropZip);
    $('btnTransfer').addEventListener('click', writeChangesToDrive);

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
      a.download = `dub-special-library-${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.log`;
      a.click();
      setTimeout(() => URL.revokeObjectURL(a.href), 1500);
    });
    $('btnClearLog').addEventListener('click', () => {
      logEntries = []; warnErrCount = 0; updateConsoleHeader(); renderFullLog();
    });

    document.querySelectorAll('#mobileNavMenu [data-nav-href]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const target = btn.getAttribute('data-nav-href');
        if (!target) return;
        const lang = window.SP1I18n && typeof window.SP1I18n.getLang === 'function' ? window.SP1I18n.getLang() : 'en';
        if (lang && lang !== 'en') {
          try {
            const u = new URL(target, window.location.href);
            u.searchParams.set('lang', lang);
            window.location.href = u.href;
            return;
          } catch (_) {}
        }
        window.location.href = target;
      });
    });

    renderQueue();
  }

  window.SP1ConvertApp = {
    openDriveHandle,
    closeDrive: () => {
      activeDriveHandle = null;
      driveState = null;
      syncCompleted = false;
      queue = queue.filter((q) => q.origin === 'local');
      $('formatPromptBox').hidden = true;
      renderQueue();
      updatePlatformWorkflowCard();
    },
    refreshPlatformUi: () => {
      updatePlatformWorkflowCard(!window.SP1Fat32Drive.isSupported());
      updateStorageAndFooterUi();
    },
    ingestFiles,
    encodePendingItems,
    splitItemWithAi,
    loadStemSplitter,
    writeChangesToDrive,
    exportReadyToDropZip,
    getState: () => ({
      hasDrive: Boolean(activeDriveHandle),
      driveState,
      queueCount: queue.length,
      syncCompleted,
      queue: queue.map((q) => ({
        id: q.id,
        title: q.title,
        artist: q.artist,
        isStem: Boolean(q.isStem),
        codec: q.codec,
        streamNames: q.streamNames || [],
        status: q.status,
        hasSourceFiles: Boolean(q.sourceFiles && q.sourceFiles.length)
      }))
    })
  };

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', wireUi);
  else wireUi();
})();
