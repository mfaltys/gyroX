/* gyroX Config - Web Bluetooth client, styled like the AP web UI.
 *
 * BLE service: 0000A100-0000-1000-8000-00805F9B34FB
 *   0xA101 DEVICE_INFO  READ
 *   0xA102 CONFIG       WRITE + NOTIFY  (JSON command/response)
 *   0xA103 OTA_CTRL     WRITE           (JSON begin/abort/complete)
 *   0xA104 OTA_DATA     WRITE_NO_RSP    (raw binary chunks)
 */
'use strict';

const SVC_UUID = '0000a100-0000-1000-8000-00805f9b34fb';
const CHR_INFO = '0000a101-0000-1000-8000-00805f9b34fb';
const CHR_CFG  = '0000a102-0000-1000-8000-00805f9b34fb';
const CHR_OTAC = '0000a103-0000-1000-8000-00805f9b34fb';
const CHR_OTAD = '0000a104-0000-1000-8000-00805f9b34fb';

/* Lap Timer base station BLE (separate service from gyroX car) */
const LAP_SVC_UUID = '00001001-0000-1000-8000-00805f9b34fb';
const LAP_CHR_INFO = '00001002-0000-1000-8000-00805f9b34fb';  // READ device info
const LAP_CHR_DATA = '00001003-0000-1000-8000-00805f9b34fb';  // NOTIFY lap events
const LAP_CHR_CTRL = '00001004-0000-1000-8000-00805f9b34fb';
const LAP_CHR_OTAC = '00001005-0000-1000-8000-00805f9b34fb';
const LAP_CHR_OTAD = '00001006-0000-1000-8000-00805f9b34fb';  // WRITE control

const MTU_CHUNK   = 480;  // OTA data bytes per WRITE (device MTU is 517)
/* Measured over BLE, windowed write-without-response: 1,250,992 bytes in
 * ~24.8 s (~50 KB/s) on a phone - throughput is stack-dependent (older
 * setups measured ~4.15 KB/s). Used only for the ETA in the confirm. */
const OTA_BYTES_PER_SEC = 50000;
/* Flow control: the device acks every ~4 KB actually written to flash.
 * Never more than OTA_WINDOW_BYTES of unacked data in flight, else the
 * backlog grows behind the device and Chrome's ~30 s GATT op timeout
 * kills the link mid-transfer. */
const OTA_WINDOW_BYTES = 16384;
const OTA_ACK_TIMEOUT  = 8000;   // ms to wait for a progress ack

function el(id) { return document.getElementById(id); }

/* ------------------------- BLE state ------------------------------ */
let device = null, server = null;
let chrInfo = null, chrCfg = null, chrOtac = null, chrOtad = null;
let notifyResolve = null, notifyBuf = '';
let connected = false;
let otaBusy = false;

/* Lap Timer base station connection state (independent of gyroX connection) */
let lapDevice = null, lapServer = null;
let lapChrInfo = null, lapChrData = null, lapChrCtrl = null;
let lapConnected = false;
let lapNotifyResolve = null, lapNotifyBuf = '';
let lapChrOtac = null, lapChrOtad = null;      /* OTA characteristics (new firmware) */
let lapVersion = null, lapBleVer = 1;          /* from the INFO snapshot */
let lapDetVersion = null;                      /* detector fw, via heartbeat */
let lapReleases = [];                          /* GitHub releases (shared repo) */
let lapOtaBusy = false, lapOtaAcked = 0, lapOtaSent = 0;
let cars = {};  // car_mac -> {name, laps: []}
let lapReconnectTimer = null;
let lapManualDisconnect = false;
let lapPollTimer = null;
let connGen = 0;      // generation token - cancels superseded connect attempts
let deviceVersion = null;   // firmware version reported by the device
let releases = [];          // GitHub releases, newest first
let bleVer = 1;             // device BLE protocol version (2 = acks + WNR OTA)
let otaSent = 0;            // bytes queued to the radio this OTA
let otaAcked = 0;           // bytes the device reports actually written

/* ---------------------------- Log --------------------------------- */
function esc(s) {
  return String(s).replace(/[&<>"]/g, c => ({ '&': '&', '<': '<', '>': '>', '"': '"' }[c]));
}
function log(msg, type) {
  const d = document.createElement('div');
  d.className = 'entry';
  const ts = new Date().toLocaleTimeString([], { hour12: false });
  d.innerHTML = '<span class="ts">[' + ts + ']</span><span class="' + (type || 'info') + '">' + esc(msg) + '</span>';
  const box = el('log');
  box.prepend(d);
  while (box.children.length > 100) box.removeChild(box.lastChild);
}

function setStatus(text, cls) {
  const s = el('status');
  s.textContent = text;
  s.className = 'msg' + (cls ? ' ' + cls : '');
}

/* ---------------- Product views (landing / gyroX / lap) ------------ */
/* One page, three views switched by a body class. The URL hash is the
 * source of truth (#gyro / #lap, empty = landing) so the Android back
 * button and bookmarks work for free. Connections are NOT dropped when
 * returning to the landing - both BLE links can run at once (base
 * station timing laps while a car is being re-tuned). */
function applyViewFromHash() {
  const h = (location.hash || '').replace(/^#/, '');
  const view = (h === 'lap' || h === 'gyro') ? h : 'landing';
  document.body.classList.toggle('view-landing', view === 'landing');
  document.body.classList.toggle('view-gyro', view === 'gyro');
  document.body.classList.toggle('view-lap', view === 'lap');
  window.scrollTo(0, 0);
}
function go(view) {
  if (location.hash === '#' + view) applyViewFromHash();
  else location.hash = view;   /* fires hashchange -> applyViewFromHash */
}
window.addEventListener('hashchange', applyViewFromHash);

/* Landing cards show live connection state (device name + green dot).
 * The tray lists ONLY live connections: disconnect and the row hides
 * again. A ghost row for a dead link would compete with the primary
 * Connect button for clicks - keeping the tray live-only means there is
 * always exactly one obvious path back into a product. */
function updateCards() {
  const gc = el('gyroCardState');
  if (gc) {
    gc.textContent = connected ? ((device && device.name) || 'Connected') : '';
    gc.classList.toggle('on', connected);
  }
  const lc = el('lapCardState');
  if (lc) {
    lc.textContent = lapConnected ? ((lapDevice && lapDevice.name) || 'Connected') : '';
    lc.classList.toggle('on', lapConnected);
  }
  const gyroRow = el('cardGyro'), lapRow = el('cardLap'), tray = el('devTray');
  if (gyroRow) gyroRow.style.display = connected ? '' : 'none';
  if (lapRow) lapRow.style.display = lapConnected ? '' : 'none';
  if (tray) tray.style.display = (connected || lapConnected) ? '' : 'none';
}

/* Dev view: browse both product pages with no device attached - a
 * development affordance hidden behind a 5-tap easter egg on the
 * Needs-Web-Bluetooth hint. Session-scoped; also unlocks the tab bar
 * while disconnected. */
let devViewOn = false;
function applyDevMode() {
  document.body.classList.toggle('dev', devViewOn);
  const nav = el('devNav');
  if (nav) nav.style.display = devViewOn ? '' : 'none';
}

/* -------- Command transport (JSON over CONFIG characteristic) ----- */
/* Promise registered BEFORE the write so a fast response is never
 * missed. Responses arrive as notifications on 0xA102. */
let cmdChain = Promise.resolve();   /* serializes commands - see sendCommand */
let bleWriteChunk = 160;   /* max GATT write bytes - from DEVICE_INFO wchunk */
let cmdTimeouts = 0;   /* consecutive timeouts - zombie-link detector */
function sendCommand(cmd, timeoutMs) {
  if (!connected) return Promise.reject(new Error('Not connected'));
  /* Serialize every command: replies can now span several notifications
   * (fragmented get_config ~30 ms), so two overlapping commands would
   * splice their fragments into one unparseable buffer. Each command
   * waits for the previous one to settle - success, failure or timeout -
   * before its write goes out and its buffer starts clean. */
  const run = () => new Promise((resolve, reject) => {
    const tmo = timeoutMs || 5000;
    notifyBuf = '';   // start clean - a lost fragment must not poison this response
    notifyResolve = (text) => {
      cmdTimeouts = 0;
      try { resolve(JSON.parse(text)); }
      catch (e) { reject(new Error('Bad JSON from device')); }
    };
    /* ALL JSON writes use write-without-response: there is no ATT write
     * response to race or lose, so Chrome's single-slot GATT op queue can
     * never wedge on a zombie write. The device's notification is the one
     * completion signal; the timeout below is the backstop. */
    const enc = new TextEncoder();
    /* Chrome caps GATT writes at 512 bytes - not negotiable from the page.
     * A grown section list pushes set_config past that, so oversized
     * payloads are split into chunks framed "@K/N|<chunk>" that the device
     * reassembles; the reply arrives as usual after the final chunk. The
     * chunk size comes from the device (negotiated MTU - 3) - oversized
     * chunks get truncated or rejected by the phone's stack. Fragmenting
     * needs ble_ver >= 3 (older firmware cannot reassemble). */
    const bytes = enc.encode(JSON.stringify(cmd));
    const MAXC = Math.max(20, Math.min(bleWriteChunk, 460));
    const writes = [];
    if (bytes.length <= MAXC) {
      writes.push(bytes);
    } else if (bleVer >= 3) {
      let start = 0;
      while (start < bytes.length) {
        let end = Math.min(start + MAXC, bytes.length);
        if (end < bytes.length) {
          while (end > start && (bytes[end] & 0xC0) === 0x80) end--;  /* no UTF-8 splits */
        }
        writes.push(bytes.slice(start, end));
        start = end;
      }
    } else {
      throw new Error('Payload too large for this firmware - update the device');
    }
    const send = async () => {
      for (let k = 0; k < writes.length; k++) {
        let data = writes[k];
        if (writes.length > 1) {
          const pre = enc.encode('@' + (k + 1) + '/' + writes.length + '|');
          const merged = new Uint8Array(pre.length + data.length);
          merged.set(pre, 0);
          merged.set(data, pre.length);
          data = merged;
        }
        await chrCfg.writeValueWithoutResponse(data);
      }
    };
    const p = send();
    p.catch(e => { notifyResolve = null; reject(e); });
    setTimeout(() => {
      if (notifyResolve) {
        notifyResolve = null;
        cmdTimeouts++;
        /* Two straight timeouts while Chrome still claims the link is up:
         * the connection has gone zombie (the OS dropped it without
         * telling the page - writes land in the void, notifications never
         * come). Force the disconnect so onDisconnected fires and the
         * auto-reconnect takes over - no page refresh needed. */
        if (cmdTimeouts >= 2 && device && device.gatt.connected) {
          log('Link looks dead - forcing reconnect…', 'err');
          try { device.gatt.disconnect(); } catch (_) {}
        }
        reject(new Error('Device did not respond (timeout)'));
      }
    }, tmo);
  });
  const out = cmdChain.then(run, run);
  cmdChain = out.catch(() => {});
  return out;
}

function onChrCfgValue(value) {
  notifyBuf += new TextDecoder().decode(value.buffer);
  /* Responses always start with '{'. If not, a fragment was lost - drop the
   * buffer so the next command's response starts clean instead of every
   * future parse failing on concatenated garbage. */
  if (notifyBuf.charCodeAt(0) !== 0x7b) { notifyBuf = ''; return; }
  try {
    const obj = JSON.parse(notifyBuf);
    notifyBuf = '';
    /* OTA flow-control acks arrive between commands - route by shape and
     * update the counter unconditionally so no ack is ever dropped. */
    if (obj && typeof obj.ota === 'number') { otaAcked = obj.ota; return; }
    if (notifyResolve) { const r = notifyResolve; notifyResolve = null; r(JSON.stringify(obj)); }
  } catch (e) {
    /* A complete fragmented reply can reach ~1 KB, so the runaway guard
     * must sit well above that - it only exists to cap a buffer that lost
     * a fragment and can therefore never complete. */
    if (notifyBuf.length > 2048) notifyBuf = '';
  }
}

/* ---------------------- Connect / disconnect ---------------------- */
function setConnectedUI(on) {
  connected = on;
  document.getElementById('shell').classList.toggle('off', !on);
  el('btnConn').textContent = on ? 'Disconnect' : 'Connect';
  el('btnConn').classList.toggle('disconnect', on);
  if (!on) {
    deviceVersion = null;
    bleVer = 1;
    el('otaInstalled').textContent = '-';
    setStatus('Not connected - tap Connect and pick a device.');
  }
  el('btnSave').disabled = !on;
  el('btnCal').disabled = !on;
  el('btnLoad').disabled = !on;
  el('btnTrimDn').disabled = !on;
  el('btnTrimUp').disabled = !on;
  el('btnGainDn').disabled = !on;
  el('btnGainUp').disabled = !on;
  el('btnDeadDn').disabled = !on;
  el('btnDeadUp').disabled = !on;
  el('btnGpsRefresh').disabled = !on;
  el('btnGpsReset').disabled = !on;
  el('mPortMode').disabled = !on;
  el('btnSavePin').disabled = !on;
  el('btnRollback').disabled = !on;
  el('btnSaveName').disabled = !on;
  /* The gyro switch only appears once there is something to control. */
  el('swGyro').checked = true;   /* real state arrives with the first get_state */
  el('swGyro').disabled = !on;
  el('swGyro').closest('.gyro-switch').style.display = on ? '' : 'none';
  updateOtaStatus();
  updateCards();
}

function setLapConnectedUI(on) {
  lapConnected = on;
  el('btnLapConn').textContent = on ? 'Disconnect' : 'Connect';
  el('btnLapConn').classList.toggle('disconnect', on);
  el('lapStatus').innerHTML = on
    ? '<span class="stat-pill accent">Connected</span><span class="stat-pill">waiting for laps…</span>'
    : '<span class="stat-pill">Not connected - tap Connect and pick a device.</span>';
  el('btnLapClear').disabled = !on;
  updateCards();
}

function cfgNotifyHandler(ev) { onChrCfgValue(ev.target.value); }

/* -------- Lap Timer notification handler -------- */
/* Receives JSON like: {"event":"lap","car_name":"Losi Micro B","car_mac":"AA:BB:CC:DD:EE:FF","lap_number":3,"lap_time_ms":44890,"lap_time_sec":44.89} */
function onLapChrDataValue(ev) {
  handleLapPayload(ev.target.value);
}

/* Handles both live lap notifications and the connect-time snapshot. */
function handleLapPayload(value) {
  lapNotifyBuf += new TextDecoder().decode(value.buffer);
  if (lapNotifyBuf.charCodeAt(0) !== 0x7b) { lapNotifyBuf = ''; return; }
  try {
    const obj = JSON.parse(lapNotifyBuf);
    lapNotifyBuf = '';
    if (obj && typeof obj.ota === 'number') { lapOtaAcked = obj.ota; return; }
    if (obj && obj.race) { raceHandleMsg(obj); return; }
    if (obj && obj.event === 'lap') onLapReceived(obj);
    else if (obj && obj.event === 'laps') onLapSnapshot(obj);
  } catch (e) {
    if (lapNotifyBuf.length > 2000) lapNotifyBuf = '';
  }
}

/* Status pills - shared by connect and the periodic battery poll.
 * Battery gauge: SVG fill bar sized by voltage (1S Li-ion 3.3-4.2 V)
 * with color by state: green healthy / blue mid / orange low / red dead. */
function batteryPillHtml(mv) {
  const v = mv / 1000;
  const pct = Math.max(0, Math.min(100, ((v - 3.3) / 0.9) * 100));
  const fill = (18 * pct / 100).toFixed(1);
  let color = '#ff8484';                          // < 3.50 V - nearly dead
  if (v >= 3.95) color = '#7ee2a8';               // >= 3.95 V - healthy
  else if (v >= 3.70) color = '#38bdf8';          // >= 3.70 V - mid
  else if (v >= 3.50) color = '#f5a623';          // >= 3.50 V - getting low
  const svg = '<svg width="22" height="11" viewBox="0 0 24 12">' +
    '<rect x="0.5" y="0.5" width="20" height="11" rx="2.5" fill="none" stroke="currentColor"/>' +
    '<rect x="21.5" y="3.5" width="2.5" height="5" rx="1" fill="currentColor"/>' +
    '<rect x="2" y="2" width="' + fill + '" height="8" rx="1" fill="' + color + '"/>' +
    '</svg>';
  return '<span class="stat-pill">' + svg + '<span>' + v.toFixed(2) + 'V</span></span>';
}

function renderLapStatus(info) {
  /* active_count = cars that crossed the line within the last 5 minutes
   * (computed on the base); fall back to the cumulative car_count on
   * older base firmware that doesn't send the field. */
  const carCount = (info.active_count !== undefined)
    ? info.active_count
    : (info.car_count || 0);
  /* info.version comes from git-describe and already includes the leading
   * "v" - don't prepend another one, and trim the hash suffix for a
   * compact pill ("lap_base v1.0.4-9"). */
  const ver = String(info.version || '?').replace(/^v/, '').replace(/-g[0-9a-fA-F]+.*$/, '');
  let html = '<span class="stat-pill accent">' + (info.name || info.model || 'lap_base') +
    ' v' + ver + '</span>' +
    '<span class="stat-pill">' + carCount + ' active transponder' + (carCount !== 1 ? 's' : '') + '</span>';
  if (info.battery_mv) {
    html += batteryPillHtml(info.battery_mv);
  }
  el('lapStatus').innerHTML = html;
}

/* Connect-time snapshot: latest lap per car. Laps recorded before this
 * connection exist only in the base station's store - notifications only
 * carry NEW laps, so the snapshot is how earlier laps reach the phone. */
function onLapSnapshot(obj) {
  for (const c of (obj.cars || [])) {
    const mac = c.car_mac || 'unknown';
    if (!cars[mac]) cars[mac] = { name: 'Unknown Car', laps: [] };
    cars[mac].name = c.car_name || cars[mac].name;
    const entry = { lap: c.lap_number, ms: c.lap_time_ms };
    const existing = cars[mac].laps.find(l => l.lap === entry.lap);
    if (existing) Object.assign(existing, entry);
    else cars[mac].laps.push(entry);
    if (cars[mac].laps.length > 10) {
      cars[mac].laps.sort((a, b) => a.lap - b.lap);
      cars[mac].laps.shift();
    }
  }
  /* Big display: show the first car's latest lap on connect (no flash) */
  const first = (obj.cars || []).find(c => c.lap_number !== undefined);
  if (first) {
    updateBigLap(first.car_name || 'Unknown Car', first.lap_number, first.lap_time_ms || 0, false);
  }
  renderLapList();
}

function onLapReceived(obj) {
  if (raceModeOn) {
    const macHex = carMac.replace(/:/g, '').toUpperCase();
    /* The finish-lap crossing announces the place - always spoken,
     * bypassing any debounce. Everything else is carried by the events. */
    const pi = (racePendingPlaces || []).findIndex(p => p.m === macHex || p.n === carName);
    if (pi >= 0) {
      const p = racePendingPlaces.splice(pi, 1)[0];
      if (el('mAutoSpeak').checked) speakText(RACE_ORDINALS[p.place - 1] + ' place, ' + carName + '!');
    }
    return;
  }   /* the leaderboard + race events carry everything */
  const carMac = obj.car_mac || 'unknown';
  const carName = obj.car_name || 'Unknown Car';
  const lapNumber = obj.lap_number || 0;
  const lapTimeMs = obj.lap_time_ms || 0;

  /* Store in cars object (rolling 10 per car) */
  if (!cars[carMac]) {
    cars[carMac] = { name: carName, laps: [] };
  }
  const car = cars[carMac];
  car.name = carName;  /* update in case name changed */
  car.laps.push({ lap: lapNumber, ms: lapTimeMs });
  if (car.laps.length > 10) car.laps.shift();  /* rolling 10 */


  /* Auto-announce: speak the lap the moment it lands (if toggled) */
  const autoSpeak = el('mAutoSpeak');
  if (autoSpeak && autoSpeak.checked) {
    if (!speakLap(carName, lapNumber, lapTimeMs)) {
      el('lapMsg').textContent = 'TTS not available in this browser';
    }
  }

  updateBigLap(carName, lapNumber, lapTimeMs, true);
  renderLapList();
}

function renderLapList() {
  const list = el('lapList');
  if (!list) return;
  list.innerHTML = '';

  const carMacs = Object.keys(cars);
  if (carMacs.length === 0) {
    list.innerHTML = '<div class="msg">No laps yet. Drive past the stop/start line.</div>';
    return;
  }

  carMacs.forEach(mac => {
    const car = cars[mac];
    const laps = car.laps.slice().reverse();  /* newest first */
    const section = document.createElement('div');
    section.className = 'car-section';
    const header = document.createElement('div');
    header.className = 'car-header';
    header.textContent = car.name + ' (' + car.laps.length + ' lap' + (car.laps.length !== 1 ? 's' : '') + ')';
    section.appendChild(header);

    const ul = document.createElement('ul');
    ul.className = 'lap-list-ul';
    laps.forEach(l => {
      const li = document.createElement('li');
      if (l.ms) {
        const mins = Math.floor(l.ms / 60000);
        const secs = ((l.ms % 60000) / 1000).toFixed(2);
        li.textContent = 'Lap #' + l.lap + '  ' + mins + ':' + secs.padStart(2, '0');
      } else {
        li.textContent = 'Lap #' + l.lap + '  first pass';
      }
      ul.appendChild(li);
    });
    section.appendChild(ul);
    list.appendChild(section);
  });
}

/* At-a-glance latest-lap readout (big display at the top of the tab) */
function fmtLapTime(ms) {
  const mins = Math.floor(ms / 60000);
  const secs = (ms % 60000) / 1000;
  return mins > 0 ? mins + ':' + secs.toFixed(2).padStart(5, '0') : secs.toFixed(2);
}

function updateBigLap(carName, lapNumber, ms, flash) {
  const box = el('lapBig');
  if (!box) return;
  el('lapBigTime').textContent = fmtLapTime(ms);
  el('lapBigSub').textContent = carName + ' · lap #' + lapNumber + (ms ? '' : ' · first pass');
  if (flash) {
    box.classList.remove('flash');
    void box.offsetWidth;   /* force reflow so the animation restarts */
    box.classList.add('flash');
  }
}

/* Voice volume slider (0-100) -> Web Speech volume (0-1). One helper so
 * every callout (laps, connect greeting, voice sample) tracks the slider. */
function ttsVolume() { return el('mVoiceVol').value / 100; }

/* ---------------- TTS number spelling ---------------- */
/* Non-English TTS voices read DIGITS in their own language - a ja-JP
 * voice says "lap 3" as "lap san". But they read spelled-out English
 * words as English with their accent, which is exactly why they're
 * picked. So when the chosen voice isn't English, spell every number
 * as English words before speaking: "lap three", "eleven point five". */
const NUM_WORDS = ['zero', 'one', 'two', 'three', 'four', 'five', 'six', 'seven',
  'eight', 'nine', 'ten', 'eleven', 'twelve', 'thirteen', 'fourteen', 'fifteen',
  'sixteen', 'seventeen', 'eighteen', 'nineteen'];
const TENS_WORDS = ['', '', 'twenty', 'thirty', 'forty', 'fifty', 'sixty', 'seventy', 'eighty', 'ninety'];

function numToWords(n) {
  n = Math.round(n);
  if (n < 0) return 'minus ' + numToWords(-n);
  if (n < 20) return NUM_WORDS[n];
  if (n < 100) {
    const t = Math.floor(n / 10), o = n % 10;
    return TENS_WORDS[t] + (o ? '-' + NUM_WORDS[o] : '');
  }
  if (n < 1000) {
    const h = Math.floor(n / 100), rest = n % 100;
    return NUM_WORDS[h] + ' hundred' + (rest ? ' ' + numToWords(rest) : '');
  }
  return String(n);   /* lap numbers never reach here; digits beat garbage */
}

/* "11.5" -> "eleven point five"; decimal digits are spelled one by one so
 * trailing zeros survive ("10.05" -> "ten point zero five"). Decimals are
 * matched FIRST so their digits don't get eaten by the integer pass. */
function spellNumbersForTts(text) {
  return text
    .replace(/(\d+)\.(\d+)/g, (_, int, dec) =>
      numToWords(Number(int)) + ' point ' +
      dec.split('').map(d => NUM_WORDS[Number(d)]).join(' '))
    .replace(/\d+/g, n => numToWords(Number(n)));
}

/* The voice chosen in the picker (persisted). null = system default, or
 * the saved name isn't offered on this device any more. */
function chosenVoice() {
  const voiceName = localStorage.getItem('gyrox_voice');
  if (!voiceName) return null;
  return window.speechSynthesis.getVoices().find(v => v.name === voiceName) || null;
}

/* English-numbers spelling is opt-in and deliberately unobtrusive: most
 * users never pick a non-English voice, and of those who do, most want
 * digits read in their own language. The toggle row hides behind a
 * 5-click easter egg on the Voice label; the choice persists here. */
function spellNumsEnabled() {
  try { return localStorage.getItem('gyrox_spell_nums') === '1'; }
  catch (_) { return false; }
}

/* Core TTS: announce one lap. Returns false if TTS is unavailable.
 * Works without a fresh user gesture as long as the page has had one
 * (the Connect click qualifies) - Chrome blocks only gestureless pages.
 * The sentence is assembled from the Auto-announce section toggles:
 * [car name][lap number]time - e.g. "Losi truck, lap 3, 11.5 seconds",
 * or with both toggles off, just the time: "11.5 seconds". */
function speakLap(carName, lapNumber, lapTimeMs) {
  if (!('speechSynthesis' in window)) return false;
  const sayName = el('mSpeakName') && el('mSpeakName').checked;
  const sayNum  = el('mSpeakNum')  && el('mSpeakNum').checked;
  const mins = Math.floor(lapTimeMs / 60000);
  const secs = ((lapTimeMs % 60000) / 1000).toFixed(1);
  let timeText;
  if (!lapTimeMs) {
    timeText = 'first pass';
  } else if (mins === 0) {
    timeText = secs + ' seconds';
  } else if (mins === 1) {
    timeText = '1 minute ' + secs + ' seconds';
  } else {
    timeText = mins + ' minutes ' + secs + ' seconds';
  }
  const parts = [];
  if (sayName) parts.push(carName);
  if (sayNum) parts.push('lap ' + lapNumber);
  parts.push(timeText);
  const text = parts.join(', ');
  return speakText(text);
}

/* Core speaker: applies the chosen voice, English-number spelling, and
 * the queue flush. Shared by lap callouts and race announcements. */
function speakText(text) {
  if (!('speechSynthesis' in window)) return false;
  const utterance = new SpeechSynthesisUtterance(text);
  utterance.lang = 'en-US';
  const v = chosenVoice();
  if (v) utterance.voice = v;
  /* A non-English voice reads digits in its own language - a ja-JP voice
   * says "lap 3" as "lap san". With the opt-in English-numbers toggle
   * (hidden; see the Voice label) spell the numbers out instead so it
   * keeps speaking ENGLISH numbers, just with its accent. English voices
   * read digits natively, so they stay untouched either way. */
  if (v && spellNumsEnabled() && !(v.lang || '').toLowerCase().startsWith('en')) {
    utterance.text = spellNumbersForTts(text);
  }
  utterance.rate = 1.0;
  utterance.volume = ttsVolume();
  /* Flush the queue before speaking: a new announcement always
   * supersedes the previous one. cancel()+immediate speak() can drop
   * the new utterance on some engines, so speak from a timeout. */
  const synth = window.speechSynthesis;
  synth.cancel();
  setTimeout(() => synth.speak(utterance), 60);
  return true;
}

/* One connect entry point for both products: the picker lists every
 * device advertising either service; after the link is up, probe the
 * GATT table to see which product answered and route from there. Device
 * names can't be trusted for this ("airboat small" is a gyroX) - the
 * service UUID is the only reliable identifier. Both UUIDs were granted
 * by the request filters, so the probe is allowed to read either. */
async function connectAny() {
  if (!navigator.bluetooth) { log('Web Bluetooth not available - use Chrome/Edge on Android', 'err'); return; }
  let dev = null;
  try {
    log('Requesting device…');
    dev = await navigator.bluetooth.requestDevice({
      filters: [{ services: [SVC_UUID] }, { services: [LAP_SVC_UUID] }],
    });
  } catch (e) {
    log('Connection failed: ' + e.message, 'err');
    return;
  }

  let server = null, product = null;
  try {
    /* Link up (3 tries - Android Chrome sporadically drops the first
     * GATT connect), then ask the device what it is. */
    for (let attempt = 1; attempt <= 3; attempt++) {
      try {
        log(attempt === 1 ? 'Connecting…' : 'Connect attempt ' + attempt + '…');
        server = await dev.gatt.connect();
        if (!server.connected) throw new Error('Link dropped during connect');
        break;
      } catch (e) {
        if (attempt === 3) throw e;
        await sleep(800);
      }
    }
    /* Probe which product answered. Service discovery can lag right
     * after connect() resolves - and on Windows a wedged GATT session
     * can outlast any amount of plain waiting (the field report was
     * having to hit connect twice). So: patient rounds with a growing
     * backoff, and midway a full disconnect plus a fresh GATT session,
     * which reliably clears a stuck discovery. The device name is
     * logged so a wrong picker pick would be visible in the record. */
    /* An empty name means the phone paired off the base advertisement
     * before the scan response arrived - the classic too-fast pair (it
     * shows up right after a disconnect + quick re-pair). The GATT
     * session tends to be born wedged in that state, so give the OS a
     * moment to settle before probing; the mid-probe GATT refresh
     * below catches whatever is left. */
    if (!dev.name) {
      log('Device advertisement incomplete - settling before the probe…');
      await sleep(1500);
    }
    log('Probing ' + (dev.name || 'unnamed device') + '…');
    const probeWaits = [300, 500, 800, 1200, 1800, 2500, 3500, 5000];
    for (let probe = 0; probe < probeWaits.length && !product; probe++) {
      try { await server.getPrimaryService(SVC_UUID); product = 'gyro'; break; }
      catch (_) { /* not the gyroX service (yet) - try the lap one */ }
      try { await server.getPrimaryService(LAP_SVC_UUID); product = 'lap'; break; }
      catch (_) { /* neither seen this round */ }
      if (probe >= probeWaits.length - 1) break;
      if (probe === 2) {
        /* Fresh GATT session: disconnect + reconnect reliably clears
         * a wedged discovery on Windows. */
        log('Service probe stalled - refreshing the GATT session…');
        try { await dev.gatt.disconnect(); } catch (_) {}
        await sleep(400);
        for (let ra = 0; ra < 2; ra++) {
          try { server = await dev.gatt.connect(); break; }
          catch (e) { if (ra) throw e; await sleep(500); }
        }
        if (!server.connected) throw new Error('Link dropped during reconnect');
      } else {
        log('Service probe ' + (probe + 1) + ' failed - device not ready, retrying…');
        await sleep(probeWaits[probe]);
      }
    }
    if (!product) throw new Error('Not a gyroX or LapBase device - it may not be ready yet, try again');

    if (product === 'gyro') {
      if (connected) {
        if (device && device.id === dev.id) { go('gyro'); return; }  /* same car - just enter */
        disconnect();   /* switching to a different car */
      }
      device = dev;
      dev.addEventListener('gattserverdisconnected', onDisconnected);
      await openConnection();
      if (connected) go('gyro');
    } else {
      if (lapConnected) {
        if (lapDevice && lapDevice.id === dev.id) { go('lap'); return; }
        disconnectLapTimer();   /* switching to a different base */
      }
      lapManualDisconnect = false;
      if (lapReconnectTimer) { clearTimeout(lapReconnectTimer); lapReconnectTimer = null; }
      lapDevice = dev;
      dev.addEventListener('gattserverdisconnected', onLapDisconnected);
      await openLapConnection();
      if (lapConnected) go('lap');
    }
  } catch (e) {
    log('Connection failed: ' + e.message, 'err');
    try { dev.gatt.disconnect(); } catch (_) {}
  }
}

/* GATT setup shared by first connect and stall auto-reconnect.
 * Retries up to 3 times: Android Chrome sporadically drops the link right
 * after connect() resolves (status-133-style failure) - the error surfaces
 * as "GATT Server is disconnected. Cannot retrieve services." on the very
 * first getPrimaryService(). A plain second attempt almost always lands. */
async function openConnection() {
  const dev = device;
  if (!dev) throw new Error('No device selected');
  const gen = ++connGen;

  let lastErr = null;
  for (let attempt = 1; attempt <= 3; attempt++) {
    if (gen !== connGen) return false;
    try {
      log(attempt === 1 ? 'Connecting GATT…' : 'Connect attempt ' + attempt + '…');
      server = await dev.gatt.connect();
      if (!server.connected) throw new Error('Link dropped during connect');
      const svc = await server.getPrimaryService(SVC_UUID);
      chrInfo = await svc.getCharacteristic(CHR_INFO);
      chrCfg  = await svc.getCharacteristic(CHR_CFG);
      chrOtac = await svc.getCharacteristic(CHR_OTAC);
      chrOtad = await svc.getCharacteristic(CHR_OTAD);
      chrCfg.addEventListener('characteristicvaluechanged', cfgNotifyHandler);
      await chrCfg.startNotifications();
      lastErr = null;
      break;
    } catch (e) {
      lastErr = e;
      if (gen !== connGen) return false;
      if (attempt < 3) {
        log('Attempt ' + attempt + ' failed: ' + e.message + ' - retrying…', 'err');
        await sleep(800);
      }
    }
  }
  if (gen !== connGen) return false;
  if (lastErr) throw lastErr;

  setConnectedUI(true);
  log('Connected', 'ok');
  try {
    const info = JSON.parse(new TextDecoder().decode((await chrInfo.readValue()).buffer));
    deviceVersion = info.version || null;
    bleVer = info.ble_ver || 1;
    bleWriteChunk = Number(info.wchunk) || 160;
    if (deviceVersion) {
      el('otaInstalled').textContent = deviceVersion;
    }
    log('Firmware ' + deviceVersion + ' (ble protocol v' + bleVer + ')', 'ok');
  } catch (e) { /* pill stays generic */ }
  await loadCfg();
  /* One-shot health check - a snapshot, not a live feed (see refreshState). */
  try { await refreshState(); }
  catch (e) { log('State read failed: ' + e.message, 'err'); }
  /* OTA: populate the releases dropdown + rollback row (both non-fatal) */
  loadOtaVersions();
  getSlots();
  return true;
}

/* Lap Timer connect is handled by the unified connectAny() - the product
 * is identified by probing the GATT table once the link is up. */

async function openLapConnection() {
  const dev = lapDevice;
  if (!dev) throw new Error('No device selected');
  const gen = ++connGen;

  let lastErr = null;
  for (let attempt = 1; attempt <= 3; attempt++) {
    if (gen !== connGen) return false;
    try {
      log(attempt === 1 ? 'Connecting to base station…' : 'Connect attempt ' + attempt + '…');
      lapServer = await dev.gatt.connect();
      if (!lapServer.connected) throw new Error('Link dropped during connect');
      const svc = await lapServer.getPrimaryService(LAP_SVC_UUID);
      lapChrInfo = await svc.getCharacteristic(LAP_CHR_INFO);
      lapChrData = await svc.getCharacteristic(LAP_CHR_DATA);
      lapChrCtrl = await svc.getCharacteristic(LAP_CHR_CTRL);
      /* OTA characteristics exist only on base firmware that has them -
       * old bases connect fine but skip OTA (the UI reflects that). */
      try {
        lapChrOtac = await svc.getCharacteristic(LAP_CHR_OTAC);
        lapChrOtad = await svc.getCharacteristic(LAP_CHR_OTAD);
      } catch (e) {
        lapChrOtac = null; lapChrOtad = null;
      }
      lapChrData.addEventListener('characteristicvaluechanged', onLapChrDataValue);
      await lapChrData.startNotifications();
      lastErr = null;
      break;
    } catch (e) {
      lastErr = e;
      if (gen !== connGen) return false;
      if (attempt < 3) {
        log('Attempt ' + attempt + ' failed: ' + e.message + ' - retrying…', 'err');
        await sleep(800);
      }
    }
  }
  if (gen !== connGen) return false;
  if (lastErr) throw lastErr;

  setLapConnectedUI(true);
  log('Connected to base station', 'ok');
  try {
    const info = JSON.parse(new TextDecoder().decode((await lapChrInfo.readValue()).buffer));
    el('lapStatus').innerHTML = '';
    renderLapStatus(info);
    /* Sensitivity readback: the base reports the ACTIVE level in its
     * INFO snapshot, so the slider reflects the device, not the page. */
    if (info.sensitivity !== undefined) {
      el('mLapSens').value = info.sensitivity;
      el('mLapSensVal').textContent = info.sensitivity;
      el('lapSensMsg').textContent = sensLabel(Number(info.sensitivity));
    }
    /* Base name readback - the Settings field shows the device's name. */
    if (info.name) {
      el('mBaseName').value = info.name;
    }
    /* Detector firmware version, reported by the heartbeat. */
    if (info.det_version) {
      lapDetVersion = info.det_version;
      el('lDetInstalled').textContent = info.det_version;
    }
    /* OTA: version readback + release list (the phone fetches GitHub -
     * the base never touches the internet). */
    lapVersion = info.version || null;
    lapBleVer = info.ble_ver || 1;
    el('lOtaInstalled').textContent = lapVersion || '-';
    lapLoadOtaVersions();
    /* info.version comes from git-describe and already carries the
     * leading v - normalize to a single v and trim any hash suffix,
     * matching the status pill (no more double-v in the log). */
    const logVer = String(info.version || '?').replace(/^v/, '').replace(/-g[0-9a-fA-F]+.*$/, '');
    log('Base station: ' + info.model + ' v' + logVer, 'ok');
  } catch (e) { /* status stays generic */ }
  /* Pull the latest-lap snapshot: laps recorded before this connection
   * exist only in the base station's store - notifications only carry
   * NEW laps. */
  try {
    const snapshot = await lapChrData.readValue();
    handleLapPayload(snapshot);
  } catch (e) {
    log('Lap snapshot read failed: ' + e.message, 'err');
  }
  /* Warm the TTS engine now so the first real callout isn't delayed by
   * engine startup - and it doubles as audible link confirmation. Only
   * when auto-announce is on, so quiet users keep a quiet page. */
  if (el('mAutoSpeak').checked && 'speechSynthesis' in window) {
    const u = new SpeechSynthesisUtterance('Base station connected');
    const v = chosenVoice();
    if (v) u.voice = v;
    u.volume = ttsVolume();
    window.speechSynthesis.speak(u);
  }
  /* Battery/status poll: re-read device info every 60 s while connected.
   * The device info read carries battery_mv - the base refreshes its ADC
   * sample every 30 s, so 60 s always sees a fresh value. */
  if (lapPollTimer) clearInterval(lapPollTimer);
  lapPollTimer = setInterval(async () => {
    if (!lapConnected || !lapChrInfo) return;
    try {
      const info = JSON.parse(new TextDecoder().decode((await lapChrInfo.readValue()).buffer));
      renderLapStatus(info);
    } catch (e) { /* transient GATT hiccup - next poll retries */ }
  }, 60000);
  return true;
}

function onLapDisconnected() {
  raceResetUi();   // the race panel is session-only
  if (!lapConnected) return;
  log('Base station link lost', 'err');
  lapServer = null;
  lapChrInfo = null; lapChrData = null; lapChrCtrl = null;
  lapChrOtac = null; lapChrOtad = null;
  lapOtaBusy = false;
  if (lapPollTimer) { clearInterval(lapPollTimer); lapPollTimer = null; }
  setLapConnectedUI(false);
  if (lapDevice && !lapManualDisconnect) {
    /* Keep the device object - Web Bluetooth can reconnect to a remembered
     * device without re-prompting the picker. The base kept timing while
     * the link was down; the snapshot restores everything on rejoin. */
    scheduleLapReconnect();
  } else {
    lapDevice = null;
  }
}

/* Auto-reconnect loop: retry every 3s until the base is back in range.
 * Cancelled by a manual disconnect or a fresh requestDevice. */
function scheduleLapReconnect() {
  if (!lapDevice || lapReconnectTimer) return;
  el('lapStatus').innerHTML = '<span class="stat-pill warn">Link lost - auto-reconnecting…</span>';
  lapReconnectTimer = setTimeout(async () => {
    lapReconnectTimer = null;
    if (!lapDevice || lapManualDisconnect) return;
    try {
      await openLapConnection();
      log('Base station reconnected - laps stored while away are restored', 'ok');
    } catch (e) {
      log('Reconnect failed: ' + e.message + ' - retrying…', 'err');
      scheduleLapReconnect();
    }
  }, 3000);
}

function disconnectLapTimer() {
  lapManualDisconnect = true;
  if (lapReconnectTimer) { clearTimeout(lapReconnectTimer); lapReconnectTimer = null; }
  if (lapPollTimer) { clearInterval(lapPollTimer); lapPollTimer = null; }
  connGen++;
  setLapConnectedUI(false);
  if (lapDevice && lapDevice.gatt.connected) lapDevice.gatt.disconnect();
  lapDevice = null; lapServer = null;
  log('Disconnected from base station');
}

async function clearLaps() {
  if (!lapConnected || !lapChrCtrl) return;
  if (!confirm('Clear all lap data? Lap numbering restarts at 1. This cannot be undone.')) return;
  try {
    await lapChrCtrl.writeValue(new TextEncoder().encode(JSON.stringify({ cmd: 'clear_laps' })));
  } catch (e) {
    /* Surface the full error - most GATT failures here mean the phone's
     * link to the base dropped (range). Auto-reconnect will restore. */
    const desc = (e.name || 'Error') + ': ' + e.message;
    el('lapMsg').textContent = 'Clear failed: ' + desc;
    log('Clear failed: ' + desc, 'err');
    log('If this keeps failing the link likely dropped - wait for auto-reconnect, then retry', 'err');
    return;
  }
  /* Verify by re-reading the device snapshot: the device is the source of
   * truth, and this guarantees the browser session resets even if a stray
   * notification or an auto-reconnect races the clear. Reset local state
   * FIRST, then let the snapshot rebuild it with whatever the device
   * actually has (ideally: nothing). */
  cars = {};
  await sleep(150);   /* let the base settle its store */
  try {
    const snapshot = await lapChrData.readValue();
    handleLapPayload(snapshot);
  } catch (e) {
    log('Post-clear snapshot read failed: ' + e.message, 'err');
  }
  renderLapList();
  const remaining = Object.keys(cars).length;
  if (remaining) {
    el('lapMsg').textContent = 'Clear sent - device still reports laps';
    log('Clear sent but device still reports ' + remaining + ' transponder(s) - check base logs', 'err');
  } else {
    el('lapBigTime').textContent = '--';
    el('lapBigSub').textContent = 'all laps cleared';
    el('lapMsg').textContent = 'All laps cleared - session reset';
    log('Laps cleared - session reset (numbering restarts at 1)', 'ok');
  }
  setTimeout(() => { el('lapMsg').textContent = ''; }, 2500);
}

/* Lap detection sensitivity: 5 levels, 3 dB per step. Level 4 is the
 * field-tuned default (-72 dBm trigger). The BASE owns the setting - it
 * persists it in NVS and serves it to the detector over I2C; this slider
 * just shows and sets it. Deliberately NOT announced by TTS. */
const LAP_SENS_DBM = [0, -63, -66, -69, -72, -75];
const LAP_SENS_NAME = [null, 'least sensitive', 'tight', 'balanced', 'field default', 'most sensitive'];
function sensLabel(n) {
  const dbm = LAP_SENS_DBM[n] || LAP_SENS_DBM[4];
  return 'Level ' + n + ' · ' + (LAP_SENS_NAME[n] || '') + ' · triggers at ' + dbm + ' dBm';
}
el('mLapSens').addEventListener('input', () => {
  el('mLapSensVal').textContent = el('mLapSens').value;
  el('lapSensMsg').textContent = sensLabel(Number(el('mLapSens').value));
});
el('mLapSens').addEventListener('change', async () => {
  if (!lapConnected || !lapChrCtrl) {
    log('Connect to the base station to change sensitivity', 'err');
    return;
  }
  const level = Number(el('mLapSens').value);
  try {
    await lapChrCtrl.writeValue(new TextEncoder().encode(JSON.stringify({ cmd: 'set_sensitivity', level })));
    log('Detection sensitivity: ' + sensLabel(level), 'ok');
  } catch (e) {
    log('Sensitivity save failed: ' + e.message, 'err');
    el('lapSensMsg').textContent = 'Save failed: ' + e.message;
  }
});

/* Base name: persisted on the base, shown in the BLE picker (after
 * disconnect - a connected device isn't advertising) and in the status
 * pill. Same rule as the car rename: empty resets to the default. */
el('btnSaveBaseName').addEventListener('click', async () => {
  if (!lapConnected || !lapChrCtrl) {
    log('Connect to the base station first', 'err');
    return;
  }
  const name = el('mBaseName').value.trim().slice(0, 20);
  try {
    await lapChrCtrl.writeValue(new TextEncoder().encode(JSON.stringify({ cmd: 'set_name', name })));
    const shown = name || 'LapBase';
    el('mBaseName').value = shown;
    log('Base name saved as "' + shown + '" - the picker shows it after you disconnect', 'ok');
  } catch (e) {
    log('Name save failed: ' + e.message, 'err');
  }
});

/* --------------- Base firmware OTA over BLE ------------------------ */
/* Mirrors the car's flow: the phone fetches the release (the base never
 * touches the internet), streams chunks over OTA_DATA with flow-control
 * acks on LAP_DATA, and the base swaps slots and reboots on complete. */
const LAP_OTA_ACK_TIMEOUT = 8000;

function lapUpdateOtaStatus() {
  const btn = el('btnLapOta');
  const row = el('lOtaBtnRow');
  const latest = lapReleases[0];
  el('lOtaLatest').textContent = latest ? latest.tag : '-';

  const baseFile = el('lBaseFile').files[0];
  const detFile = el('lDetFile').files[0];
  const sel = lapReleases[Number(el('lOtaVersion').value || 0)];
  if (!lapConnected) {
    el('lOtaState').textContent = 'Connect to check for updates.';
    row.style.display = 'none';
    btn.disabled = true;
    return;
  }
  if (!lapChrOtac) {
    el('lOtaState').textContent = 'Hub firmware is too old for OTA - flash it once over USB.';
    row.style.display = 'none';
    btn.disabled = true;
    return;
  }

  /* Local files bypass release and version gating entirely - the test
   * path flashes exactly the attached bins, no release needed. */
  if (baseFile || detFile) {
    el('lOtaState').textContent =
      (detFile ? 'Timer: local file armed' : 'Timer: ' + (lapDetVersion || 'version unknown')) +
      ' · ' +
      (baseFile ? 'Hub: local file armed' : 'Hub: ' + (lapVersion || 'version unknown'));
    el('lOtaBox').classList.remove('ok', 'update');
    el('lOtaBox').classList.add('update');
    btn.textContent = baseFile && detFile ? 'Flash base + detector (local)'
                    : baseFile ? 'Flash base (local file)'
                    : 'Flash detector (local file)';
    row.style.display = '';
    btn.disabled = false;
    return;
  }
  if (!latest || !sel) {
    el('lOtaState').textContent = 'No releases published yet.';
    row.style.display = 'none';
    btn.disabled = true;
    return;
  }

  /* Per-device state against the selected release. 'current' = the
   * installed version matches; anything else (update / downgrade /
   * unknown) makes that device part of the flash. */
  const bs = baseFile ? 'local' : lapVersionState(lapVersion, sel.tag);
  const ds = detFile ? 'local' : lapVersionState(lapDetVersion, sel.tag);
  el('lOtaBox').classList.remove('ok', 'update');

  const bTxt = bs === 'update' ? 'update available'
             : bs === 'older' ? 'downgrade pending'
             : bs === 'local' ? 'local file armed'
             : bs === 'unknown' ? 'version unknown'
             : (lapVersion === sel.tag ? 'up to date' : 'current (dev build)');
  const dTxt = ds === 'update' ? 'update available'
             : ds === 'older' ? 'downgrade pending'
             : ds === 'local' ? 'local file armed'
             : ds === 'unknown' ? 'version unknown'
             : (lapDetVersion === sel.tag ? 'up to date' : 'current (dev build)');
  el('lOtaState').textContent = 'Timer: ' + dTxt + ' · Hub: ' + bTxt;

  const actionable = bs !== 'current' || ds !== 'current';
  if (actionable) {
    el('lOtaBox').classList.add(bs === 'older' || ds === 'older' ? 'update' : 'update');
    el('lOtaBox').classList.add('update');
    btn.textContent = baseFile && detFile ? 'Flash base + detector (local)'
                    : baseFile ? 'Flash base (local file)'
                    : detFile ? 'Flash detector (local file)'
                    : 'Update to ' + sel.tag;
  } else {
    el('lOtaBox').classList.add('ok');
    btn.textContent = 'Up to date';
  }
  row.style.display = actionable ? '' : 'none';
  btn.disabled = !actionable;
}

/* 'current' | 'update' | 'older' | 'unknown' for one device */
function lapVersionState(installed, tag) {
  const dev = parseSemver(installed);
  const rel = parseSemver(tag);
  if (!dev || !rel) return 'unknown';
  const c = cmpSemver(rel, dev);
  if (c > 0) return 'update';
  if (c === 0) return 'current';
  return 'older';
}

/* The base reboots after its own flash; the page's auto-reconnect loop
 * (scheduleLapReconnect) brings the link back - wait for it here. */
async function lapWaitReconnect(timeoutMs) {
  const deadline = Date.now() + timeoutMs;
  while (!lapConnected && Date.now() < deadline) await sleep(500);
  return lapConnected;
}

/* The detector's heartbeat carries its version; poll INFO until it
 * matches the target. The I2C pull takes ~30 s after the relay, plus
 * the first heartbeat after its reboot. */
async function lapWaitDetVersion(baseline, timeoutMs) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    try {
      const info = JSON.parse(new TextDecoder().decode((await lapChrInfo.readValue()).buffer));
      if (info.det_version) {
        lapDetVersion = info.det_version;
        el('lDetInstalled').textContent = info.det_version;
        /* The pull outcome is the primary signal: the base reports
         * what the detector did over I2C (2 = applied, 3 = failed).
         * The version fallback uses an EXACT string compare on
         * purpose: parseSemver treats a dev build as equal to its
         * release, which would end the wait instantly. */
        /* Live feedback during the long quiet phase: the wait polls
         * INFO every 2 s, so it can tell the user exactly what the
         * detector is doing (claiming the update vs pulling it). */
        if (info.det_upd === 1) {
        el('lOtaMsg').innerHTML = "<span class='spin'></span>Timer is pulling its update…";
        } else {
        el('lOtaMsg').innerHTML = "<span class='spin'></span>Waiting for the Timer to start…";
        }
        if (info.det_upd === 2) return true;
        if (info.det_upd === 3) { log('Timer update failed on the device after 3 attempts', 'err'); return false; }
        if (baseline && info.det_version !== baseline) return true;
      }
    } catch (e) { /* transient GATT hiccup - keep polling */ }
    await sleep(2000);
  }
  return false;
}

async function lapLoadOtaVersions() {
  const sel = el('lOtaVersion');
  try {
    lapReleases = await fetchReleases(true);   /* fresh fetch at every connect */
  } catch (e) {
    /* GitHub unreachable or rate-limited: fall back to the cached list. */
    try { lapReleases = (JSON.parse(localStorage.getItem('gyroX_releases') || 'null') || {}).list || []; }
    catch (err) { lapReleases = []; }
    if (lapReleases.length) {
      log('GitHub unreachable - using cached release list', 'err');
    } else {
      sel.innerHTML = '<option>Release list unavailable</option>';
      log('Release list failed: ' + e.message, 'err');
      lapUpdateOtaStatus();
      return;
    }
  }
  if (!lapReleases.length) {
    sel.innerHTML = '<option>No releases published yet</option>';
    lapUpdateOtaStatus();
    return;
  }
  sel.innerHTML = '';
  lapReleases.forEach((r, i) => {
    const o = document.createElement('option');
    o.value = String(i);
    o.textContent = r.tag + (i === 0 ? '  (latest)' : '') + (r.prerelease ? '  (pre-release)' : '');
    sel.appendChild(o);
  });
  sel.value = '0';
  lapUpdateOtaStatus();
}

async function lapDownloadFirmware(rel, fname) {
  const url = `${FIRMWARE_BASE_URL}/${rel.tag}/${fname}`;
  const res = await fetch(url);
  if (!res.ok) throw new Error('HTTP ' + res.status);
  return new Uint8Array(await res.arrayBuffer());
}

/* The .sha256 sidecar is best-effort: if the build pipeline has not
 * published one for this release yet, proceed with a warning instead of
 * blocking every update. */
async function lapVerifySha256(bytes, rel, fname) {
  const res = await fetch(`${FIRMWARE_BASE_URL}/${rel.tag}/${fname}.sha256`);
  if (res.status === 404) {
    log('No SHA-256 sidecar published - skipping verification', 'err');
    return true;
  }
  if (!res.ok) throw new Error('SHA fetch HTTP ' + res.status);
  const expected = (await res.text()).trim().split(/\s+/)[0].toLowerCase();
  const digest = await crypto.subtle.digest('SHA-256', bytes);
  const actual = [...new Uint8Array(digest)].map(b => b.toString(16).padStart(2, '0')).join('');
  return actual === expected;
}

function readFileBytes(f) {
  return new Promise((res, rej) => {
    const r = new FileReader();
    r.onload = () => res(new Uint8Array(r.result));
    r.onerror = () => rej(r.error);
    r.readAsArrayBuffer(f);
  });
}

/* Waits until the base reports >= target bytes actually written to flash.
 * Polls instead of parking a resolver on the notification handler, so an
 * ack can never be dropped between the handler and a waiter. */
async function lapWaitUntilAcked(target) {
  const deadline = Date.now() + LAP_OTA_ACK_TIMEOUT;
  while (lapOtaAcked < target) {
    if (Date.now() > deadline) {
      throw new Error('Base stopped acking at ' + lapOtaAcked + '/' + target + ' bytes');
    }
    await sleep(20);
  }
}

/* ---- OTA phases ---------------------------------------------------- */

/* Stream an image into the device's inactive slot: send the begin
 * command, push chunks with flow control, wait for the final ack.
 * If a chunk write throws - an older base negotiates a 256-byte ATT
 * MTU and the OS rejects a 480-byte write command outright - restart
 * the phase once with 200-byte chunks, small enough for any MTU. */
let lapChunk = MTU_CHUNK;
async function lapStreamBytes(ctrl, beginCmd, bytes, from, span, label) {
  for (let attempt = 1; ; attempt++) {
    await ctrl({ cmd: beginCmd, size: bytes.length });
    log(label + ' begin: ' + bytes.length + ' bytes', 'ok');
    lapOtaAcked = 0;
    try {
      for (let off = 0; off < bytes.length; off += lapChunk) {
        const end = Math.min(off + lapChunk, bytes.length);
        if (end - lapOtaAcked > OTA_WINDOW_BYTES) {
          await lapWaitUntilAcked(end - OTA_WINDOW_BYTES);
        }
        await lapChrOtad.writeValueWithoutResponse(bytes.slice(off, end));
        el('lOtaBar').style.width = (from + Math.round((end / bytes.length) * span)) + '%';
        el('lOtaMsg').textContent = label + ' ' + Math.round((end / bytes.length) * 100) + '%';
      }
      await lapWaitUntilAcked(bytes.length);
      return;
    } catch (e) {
      if (attempt >= 2 || lapChunk <= 200) throw e;
      lapChunk = 200;
      log(label + ' write failed (' + e.message + ') - retrying with 200-byte chunks', 'err');
    }
  }
}

/* Flash the base's app slot, wait for its reboot, and confirm the
 * reconnect (the page's auto-reconnect loop does the dialing). */
async function flashBasePhase(rel, bytes, from, span) {
  const ctrl = (o) => lapChrOtac.writeValue(new TextEncoder().encode(JSON.stringify(o)));
  el('lOtaMsg').textContent = 'Flashing the Hub…';
  await lapStreamBytes(ctrl, 'begin', bytes, from, span, 'Flashing Hub');
  try {
    await ctrl({ cmd: 'complete' });
  } catch (e) {
    /* The device may reboot the instant it processes complete - the
     * connection drop races the ack. The reconnect below is the real
     * verdict; losing this ack is not an error. */
    log('complete ack lost at the reboot - judging by the reconnect', 'err');
  }
  log('Base flashed - rebooting, waiting for reconnect…', 'ok');
  el('lOtaMsg').innerHTML = "<span class='spin'></span>Hub updated - waiting for the reconnect…";
  /* the drop fires onLapDisconnected -> scheduleLapReconnect (3 s) */
  const ok = await lapWaitReconnect(45000);
  if (!ok) throw new Error('Base did not reconnect after its update');
  log('Base reconnected on ' + lapVersion, 'ok');
  if (rel && lapVersion !== rel.tag) {
    log('Note: base reports ' + lapVersion + ' (expected ' + rel.tag + ')', 'err');
  }
}

/* Relay the detector image into det_stage over BLE - the same chunk
 * stream with flow-control acks the base's own OTA uses. det_begin
 * arms the staging area, the phone streams the bytes, det_complete
 * seals them (crc32 base-side) and raises the update flag; the
 * detector then pulls the image over I2C on its own schedule. */
async function relayDetectorPhase(rel, bytes, from, span) {
  const ctrl = (o) => lapChrOtac.writeValue(new TextEncoder().encode(JSON.stringify(o)));
  el('lOtaMsg').textContent = 'Updating the Timer…';
  await lapStreamBytes(ctrl, 'det_begin', bytes, from, span, 'Updating Timer');
  await ctrl({ cmd: 'complete' });   /* the base routes complete by session mode (base vs detector) */
  log('Detector image staged - the detector pulls it over I2C', 'ok');
}

/* Combined one-button OTA. Local files (lBaseFile / lDetFile) bypass
 * release and version gating entirely - the test path flashes exactly
 * the attached bins. Otherwise the selected release is downloaded,
 * SHA-verified, and flashed per device. Order: detector first (the
 * base stays live through the relay and the I2C pull; the only reboot
 * is the base's own flash at the very end). If the detector relay
 * fails on an old base, the base is flashed first (which installs the
 * relay) and the detector is retried on the fresh base. */
async function lapOtaUpload() {
  if (lapOtaBusy) return;
  if (!lapConnected || !lapChrOtac || !lapChrOtad) return;
  const rel = lapReleases[Number(el('lOtaVersion').value || 0)];
  const baseFile = el('lBaseFile').files[0];
  const detFile = el('lDetFile').files[0];

  const bs = baseFile ? 'local' : (rel ? lapVersionState(lapVersion, rel.tag) : 'current');
  const ds = detFile ? 'local' : (rel ? lapVersionState(lapDetVersion, rel.tag) : 'current');
  const baseNeeds = bs !== 'current';
  const detNeeds = ds !== 'current';
  if (!baseNeeds && !detNeeds) {
    el('lOtaMsg').textContent = 'The Timer and Hub are already on ' + (rel ? rel.tag : 'the attached versions');
    return;
  }

  el('lOtaMsg').textContent = rel ? ('Preparing ' + rel.tag + '…') : 'Preparing local files…';
  let baseBytes = null, detBytes = null;
  try {
    if (baseNeeds) baseBytes = baseFile ? await readFileBytes(baseFile) : await lapDownloadFirmware(rel, 'lap_base.bin');
    if (detNeeds) detBytes = detFile ? await readFileBytes(detFile) : await lapDownloadFirmware(rel, 'lap_detector.bin');
  } catch (e) {
    el('lOtaMsg').textContent = 'Download failed: ' + e.message;
    log('Download failed: ' + e.message, 'err');
    return;
  }
  try {
    if (baseBytes && !baseFile && !(await lapVerifySha256(baseBytes, rel, 'lap_base.bin'))) {
      el('lOtaMsg').textContent = 'SHA-256 mismatch (base) - download corrupted, aborted.';
      log('SHA-256 mismatch - aborted', 'err');
      return;
    }
    if (detBytes && !detFile && !(await lapVerifySha256(detBytes, rel, 'lap_detector.bin'))) {
      el('lOtaMsg').textContent = 'SHA-256 mismatch (detector) - download corrupted, aborted.';
      log('SHA-256 mismatch - aborted', 'err');
      return;
    }
    if (baseBytes || detBytes) log('SHA-256 verified', 'ok');
  } catch (e) {
    el('lOtaMsg').textContent = 'SHA-256 check failed: ' + e.message;
    log('SHA check failed: ' + e.message, 'err');
    return;
  }


  const totalBytes = (baseBytes ? baseBytes.length : 0) + (detBytes ? detBytes.length : 0);
  const targets = [detNeeds ? 'Timer' : null, baseNeeds ? 'Hub' : null].filter(Boolean).join(' + ');
  if (!confirm('Flash ' + (rel ? rel.tag : 'the local files') + ' to the ' + targets + ' (' +
               (totalBytes / 1048576).toFixed(2) + ' MB, ~' +
               Math.max(1, Math.round(totalBytes / OTA_BYTES_PER_SEC / 60)) +
               ' min over BLE + ~30 s Timer pull)? Do not power off.')) return;

  lapOtaBusy = true;
  el('btnLapOta').disabled = true;
  el('lOtaProgress').style.display = '';
  el('lOtaBar').style.width = '0%';
  el('lOtaMsg').textContent = 'Starting… keep this tab open!';

  /* Reads the CURRENT characteristic at call time: after the base
   * reboots mid-flow, the reconnect re-grabs fresh handles. */
  const ctrl = (o) => lapChrOtac.writeValue(new TextEncoder().encode(JSON.stringify(o)));

  const detBefore = lapDetVersion;
  let baseFlashed = false;

  try {
    if (detNeeds && detBytes) {
      let staged = false;
      let relayError = null;
      try {
        await relayDetectorPhase(rel, detBytes, 0, baseNeeds ? 60 : 90);
      } catch (e) {
        relayError = e;
        log('Detector relay failed: ' + e.message, 'err');
        /* Clear the base relay session - a stale in_progress would
         * make the fallback base-begin fail with WRITE_NOT_PERMITTED. */
        try { await ctrl({ cmd: 'abort' }); } catch (_) {}
      }
      if (!relayError) {
        /* Wait for the detector own I2C pull to FINISH before any
         * base OTA: the base reports the pull outcome in INFO
         * (det_upd: 1 pulling, 2 applied, 3 failed). The base must
         * never reboot while the pull is streaming. */
        staged = await lapWaitDetVersion(detBefore, 150000);
        if (staged) log('Timer updated to ' + (lapDetVersion || 'new firmware'), 'ok');
        else log('Detector update not confirmed in time', 'err');
      }
      if (relayError && baseNeeds) {
        /* Older base without relay support: flash it first (which
         * installs the relay), then relay the detector on the fresh
         * base - the pull restarts cleanly there. */
        log('Retrying the detector after the base update…');
        await flashBasePhase(rel, baseBytes, 0, 70);
        await relayDetectorPhase(rel, detBytes, 70, 30);
        const ok = await lapWaitDetVersion(detBefore, 150000);
        if (!ok) log('Detector update not confirmed in time - check the serial', 'err');
        baseFlashed = true;
        staged = ok;
      }
      if (!staged && !baseNeeds) throw new Error('Timer update failed - see the log');
    }
    if (baseNeeds && !baseFlashed) {
      if (!baseBytes) {
        el('lOtaMsg').textContent = 'Hub skipped: no image available (publish a release or attach a local file).';
        lapUpdateOtaStatus();
        return;
      }
      await flashBasePhase(rel, baseBytes, detNeeds ? 40 : 0, detNeeds ? 60 : 100);
    }

    el('lOtaMsg').textContent = 'Update complete.';
    log('Update complete', 'ok');
  } catch (e) {
    el('lOtaMsg').textContent = 'OTA failed: ' + e.message;
    log('OTA failed: ' + e.message, 'err');
    try { await ctrl({ cmd: 'abort' }); } catch (_) {}
  } finally {
    lapOtaBusy = false;
    lapUpdateOtaStatus();
    el('lOtaProgress').style.display = 'none';
  }
}

el('btnLapOta').addEventListener('click', lapOtaUpload);
el('lOtaVersion').addEventListener('change', lapUpdateOtaStatus);
el('lBaseFile').addEventListener('change', lapUpdateOtaStatus);
el('lDetFile').addEventListener('change', lapUpdateOtaStatus);

/* Easter egg: five taps on the Version label (within 3 s) toggle the
 * local-file flash rows - a service and backup path, not a user flow.
 * Hiding again disarms any attached files so the release flow resumes.
 * Same pattern as the Voice label in the callout settings. */
let lOtaTaps = 0, lOtaTapTimer = null;
el('lOtaVerLabel').title = 'Firmware release to flash. Click this label 5 times to reveal local-file flashing.';
el('lOtaVerLabel').addEventListener('click', () => {
  lOtaTaps++;
  clearTimeout(lOtaTapTimer);
  lOtaTapTimer = setTimeout(() => { lOtaTaps = 0; }, 3000);
  if (lOtaTaps < 5) return;
  lOtaTaps = 0;
  const wrap = el('lLocalWrap');
  const show = wrap.hidden;
  wrap.hidden = !show;
  if (!show) {
    el('lBaseFile').value = '';
    el('lDetFile').value = '';
  }
  log('Local-file flashing ' + (show ? 'revealed' : 'hidden again'));
  lapUpdateOtaStatus();
});

let gyroReconnectTimer = null;
function onDisconnected() {
  if (!connected) return;   // dropped during setup - the retry loop recovers
  log('Device disconnected', 'err');
  if (otaBusy) { el('otaMsg').textContent = 'Connection lost - device rebooting.'; otaBusy = false; }
  cmdChain = Promise.resolve();   // drop any queued commands from the dead link
  server = null;
  const dev = device;
  setConnectedUI(false);
  /* Auto-reconnect (mirrors the lap page): the OS can drop the link on its
   * own - range, phone power management, a stalled GATT op - and Chrome
   * often surfaces it late or never. The requestDevice handle stays valid,
   * so rejoining needs no new picker round-trip. */
  if (dev) scheduleGyroReconnect(dev);
}

function scheduleGyroReconnect(dev) {
  if (!device || device !== dev || gyroReconnectTimer) return;
  setStatus('Link lost - auto-reconnecting…');
  gyroReconnectTimer = setTimeout(async () => {
    gyroReconnectTimer = null;
    if (connected || !device || device !== dev) return;
    try {
      await openConnection();
      log('Reconnected', 'ok');
    } catch (e) {
      log('Reconnect failed: ' + e.message + ' - retrying…', 'err');
      scheduleGyroReconnect(dev);
    }
  }, 3000);
}

function disconnect() {
  connGen++;          // cancel any in-flight (re)connect attempts
  if (gyroReconnectTimer) { clearTimeout(gyroReconnectTimer); gyroReconnectTimer = null; }
  cmdChain = Promise.resolve();   // drop any queued commands from the dead link
  setConnectedUI(false);   // mark down first so the disconnect event is a no-op
  if (device && device.gatt.connected) device.gatt.disconnect();
  device = null; server = null;
}
/* ------------------ Config load / save / actions ------------------ */
function applyCfg(c) {
  el('mMode').value = c.gyro_mode;
  el('mGain').value = c.gyro_gain; el('vGain').textContent = (c.gyro_gain / 10).toFixed(1);
  el('mGyroRev').checked = c.gyro_reverse === 1;
  el('mSteerRev').checked = c.steer_reverse === 1;
  el('mDeadband').value = c.steer_deadband; el('vDeadband').textContent = c.steer_deadband;
  el('mTrim').value = c.steer_trim; el('vTrim').textContent = c.steer_trim;
  el('mSmin').value = c.servo_min_us;
  el('mScenter').value = c.servo_center_us;
  el('mSmax').value = c.servo_max_us;
  el('mGzoff').textContent = Number(c.gyro_z_offset || 0).toFixed(3);
  el('mDlpf').value = c.gyro_dlpf;
  el('mFs').value = c.gyro_fs;
  el('mBootOff').checked = c.gyro_boot_off === 1;
  el('mProfile').value = (c.profile === undefined ? 0 : c.profile);
  el('rowResetHead').style.display = (c.gyro_mode === 1) ? '' : 'none';
  el('mLedsOn').checked = c.leds_on === 1;
  /* Zone sections: rendered as cards from the device's zone list.
   * zonesLoaded gates set_config - the page never sends a zone list it
   * didn't load from the device (a failed read must not wipe it). */
  if (Array.isArray(c.light_zones)) {
    zonesLoaded = true;
    zones = c.light_zones.map(z => ({
      role: Number(z.role) || 0,
      count: Math.max(0, Number(z.count) || 0),
      color: Number(z.color) || 0,
      bright: (z.bright === undefined ? 100 : Number(z.bright)),
      brake_bright: (z.brake_bright === undefined ? 100 : Number(z.brake_bright)),
    }));
  } else {
    zonesLoaded = false;
    zones = [{ role: 0, count: 3, color: 0xFF0000, bright: 100, brake_bright: 100 }];
  }
  renderZones();
  el('mPortMode').value = String(c.xtra_mode === undefined ? 1 : c.xtra_mode);
  el('mPortPin').value = (c.xtra_pin === undefined ? '' : String(c.xtra_pin));
  el('mBrakeG').value = (c.light_brake_g === undefined ? 30 : c.light_brake_g);
  el('vBrakeG').textContent = (Number(el('mBrakeG').value) / 100).toFixed(2);
  if (c.wchunk) bleWriteChunk = Math.max(20, Math.min(Number(c.wchunk), 460));
  el('fDevName').value = c.device_name || '';
}

/* Saves just the device name. Visible immediately in the header pill; the
 * BLE picker shows it after disconnect (a connected device doesn't
 * advertise), and the AP name changes after reboot. */
async function saveDeviceName() {
  if (!connected) return;
  const name = el('fDevName').value.trim();
  try {
    const r = await sendCommand({ cmd: 'set_config', device_name: name });
    if (!r.ok) throw new Error(r.error || 'save failed');
    log('Device name saved: "' + (name || 'gyroX') + '" - picker shows it after you disconnect, AP name after reboot', 'ok');
  } catch (e) {
    log('Name save failed: ' + e.message, 'err');
  }
}

/* DLPF / gyro range apply the moment they change: set_config applies and
 * saves on the device immediately - no Save-button trip needed. */
async function saveAdvField(field, sel, label) {
  if (!connected || otaBusy) return;
  const txt = sel.selectedOptions[0] ? sel.selectedOptions[0].text : sel.value;
  try {
    const r = await sendCommand({ cmd: 'set_config', [field]: Number(sel.value) });
    if (!r.ok) throw new Error(r.error || 'save failed');
    log(label + ' set to ' + txt + ' (saved)', 'ok');
  } catch (e) {
    log(label + ' save failed: ' + e.message, 'err');
  }
}

/* Shorten a git-describe version for the header pill so a long name+version
 * pair can't stretch the top bar: "v1.2.3-14-g6ef7187-dirty" -> "1.2.3-14". */
function shortVer(v) {
  if (!v) return '?';
  v = String(v).replace(/^v/, '').replace(/-g[0-9a-fA-F]+.*$/, '');
  return v.length > 12 ? v.slice(0, 12) + '…' : v;
}

/* Device name saves to NVS; it shows on the landing card once connected
 * and in the BLE picker after disconnect (a connected device doesn't
 * advertise), so there is no live header display anymore. */

function collectCfg() {
  const cfg = {
    gyro_mode: Number(el('mMode').value),
    gyro_gain: Number(el('mGain').value),
    gyro_reverse: el('mGyroRev').checked ? 1 : 0,
    steer_reverse: el('mSteerRev').checked ? 1 : 0,
    steer_deadband: Number(el('mDeadband').value),
    steer_trim: Number(el('mTrim').value),
    servo_min_us: Number(el('mSmin').value),
    servo_center_us: Number(el('mScenter').value),
    servo_max_us: Number(el('mSmax').value),
    gyro_dlpf: Number(el('mDlpf').value),
    gyro_fs: Number(el('mFs').value),
    gyro_boot_off: el('mBootOff').checked ? 1 : 0,
    profile: Number(el('mProfile').value),
    leds_on: el('mLedsOn').checked ? 1 : 0,
    light_brake_g: Number(el('mBrakeG').value),
    light_brk_g: Number(el('mBrakeG').value),   /* NVS-key alias - see below */
    device_name: el('fDevName').value.trim(),
  };
  /* The zone list only rides set_config after it was loaded from the
   * device - a page that never read the config must not wipe it. */
  if (zonesLoaded) {
    cfg.light_zones = zones.map(z => ({ role: z.role, count: z.count, color: z.color, bright: z.bright, brake_bright: z.brake_bright }));
  }
  return cfg;
}


async function saveCfg() {
  try {
    el('mMsg').textContent = 'Saving…';
    const r = await sendCommand(Object.assign({ cmd: 'set_config' }, collectCfg()));
    if (!r.ok) throw new Error(r.error || 'save failed');
    el('mMsg').textContent = 'Saved to NVS';
    setTimeout(() => { el('mMsg').textContent = ''; }, 1500);
    log('Config saved', 'ok');
  } catch (e) {
    el('mMsg').textContent = 'Save failed: ' + e.message;
    log('Save failed: ' + e.message, 'err');
  }
}

async function loadCfg() {
  try {
    const r = await sendCommand({ cmd: 'get_config' });
    if (!r.ok) throw new Error(r.error || 'read failed');
    applyCfg(r);
    log('Config loaded', 'ok');
  } catch (e) {
    log('Config read failed: ' + e.message, 'err');
  }
}

async function calibrate() {
  if (!confirm('Keep the car completely still, then press OK.')) return;
  try {
    el('calMsg').textContent = 'Calibrating gyro…';
    const r = await sendCommand({ cmd: 'calibrate' });
    if (!r.ok) throw new Error(r.error || 'failed');
    el('calMsg').textContent = 'Calibrated';
    loadCfg();
    setTimeout(() => { el('calMsg').textContent = ''; }, 1500);
    log('Gyro calibrated', 'ok');
  } catch (e) {
    el('calMsg').textContent = 'Calibration failed: ' + e.message;
    log('Calibration failed: ' + e.message, 'err');
  }
}

async function resetHead() {
  try {
    await sendCommand({ cmd: 'reset_heading' });
    el('mMsg').textContent = 'Heading-hold target reset';
    setTimeout(() => { el('mMsg').textContent = ''; }, 1000);
    log('Heading reset', 'ok');
  } catch (e) { log('Reset heading failed: ' + e.message, 'err'); }
}

/* Slider steppers: the ▼/▲ buttons move a slider by ±1 by setting the value
 * and re-firing the slider's own input/change events, so every existing
 * behavior applies exactly as if the slider had been moved by hand - the
 * value label updates, drive sliders flip the profile to Custom, and the
 * LED controls save on change (their existing listeners). No save logic
 * lives here: gain/deadband/trim batch until the Save button, like the
 * sliders themselves. */
function bumpSlider(id, delta) {
  const s = el(id);
  const next = Math.max(Number(s.min), Math.min(Number(s.max), Number(s.value) + delta));
  if (next === Number(s.value)) return;
  s.value = next;
  s.dispatchEvent(new Event('input', { bubbles: true }));
  s.dispatchEvent(new Event('change', { bubbles: true }));
}

/* slider value labels (same as AP page) */
[['mGain', 'vGain', true], ['mDeadband', 'vDeadband', false], ['mTrim', 'vTrim', false]].forEach(([id, vid, div10]) => {
  el(id).addEventListener('input', () => {
    let v = el(id).value;
    if (div10) v = (Number(v) / 10).toFixed(1);
    el(vid).textContent = v;
  });
});


/* profile presets (same as AP page) */
const PRESETS = {
  0: { name: 'General', gyro_mode: 0, gyro_gain: 100, steer_deadband: 8, steer_trim: 0, servo_min_us: 500, servo_center_us: 1500, servo_max_us: 2500 },
  1: { name: 'Drift',   gyro_mode: 0, gyro_gain: 200, steer_deadband: 4, steer_trim: 0, servo_min_us: 600, servo_center_us: 1500, servo_max_us: 2400 },
  2: { name: 'Bashing', gyro_mode: 0, gyro_gain: 120, steer_deadband: 7, steer_trim: 0, servo_min_us: 500, servo_center_us: 1500, servo_max_us: 2500 },
};
el('mProfile').addEventListener('change', () => {
  const p = Number(el('mProfile').value);
  if (p === 3) return;
  const pre = PRESETS[p];
  if (!pre) return;
  el('mMode').value = pre.gyro_mode;
  el('rowResetHead').style.display = pre.gyro_mode === 1 ? '' : 'none';
  el('mGain').value = pre.gyro_gain;
  el('vGain').textContent = (pre.gyro_gain / 10).toFixed(1);
  el('mDeadband').value = pre.steer_deadband;
  el('vDeadband').textContent = pre.steer_deadband;
  el('mTrim').value = pre.steer_trim;
  el('vTrim').textContent = pre.steer_trim;
  el('mSmin').value = pre.servo_min_us;
  el('mScenter').value = pre.servo_center_us;
  el('mSmax').value = pre.servo_max_us;
  el('mMsg').textContent = pre.name + ' preset loaded - press Save to apply';
});
const flipToCustom = () => { el('mProfile').value = 3; };
['mGain', 'mDeadband', 'mTrim', 'mSmin', 'mScenter', 'mSmax'].forEach(id => {
  el(id).addEventListener('input', flipToCustom);
});
el('mMode').addEventListener('change', () => {
  el('rowResetHead').style.display = el('mMode').value === '1' ? '' : 'none';
  flipToCustom();
});

/* collapsible sections (Steering / Servo / Log) */
document.querySelectorAll('.sep[data-collapse]').forEach(sep => {
  sep.addEventListener('click', () => {
    const open = sep.classList.toggle('open');
    el('collapse-' + sep.dataset.collapse).classList.toggle('open', open);
    sep.querySelector('.chev').textContent = open ? '▾' : '▸';
  });
});

/* tabs (same as AP page) */
const tabs = document.querySelectorAll('.tab');
const panels = document.querySelectorAll('.tabpanel');
tabs.forEach(t => {
  t.addEventListener('click', () => {
    tabs.forEach(x => { x.classList.remove('active'); x.setAttribute('aria-selected', 'false'); });
    panels.forEach(p => p.classList.remove('active'));
    t.classList.add('active');
    t.setAttribute('aria-selected', 'true');
    el('tab-' + t.dataset.tab).classList.add('active');
  });
});

/* LEDs apply live on change (same as AP page) */
el('mLedsOn').addEventListener('change', () => { if (connected) saveCfg(); });
/* Start-with-gyro-off applies live too - it is a boot-behaviour setting,
 * so nothing changes on the running car until the next power cycle. */
el('mBootOff').addEventListener('change', () => { if (connected) saveCfg(); });
/* ---------- Zone sections (dynamic strip) ---------- */
let zones = [];
let zonesLoaded = false;   /* gates set_config: never send a zone list the page didn't load */
const ZONE_ROLES = [[0, 'Static'], [1, 'Brake lights'], [2, 'Flash brake'], [3, 'F1 light']];
/* Section edits come in bursts (a color spree) and every save is a full
 * NVS flash write on the device - debounce so a spree costs one
 * set_config, not one per release. */
let pushZTimer = null;
function pushZ() {
  if (!connected) return;
  clearTimeout(pushZTimer);
  pushZTimer = setTimeout(saveCfg, 600);
}
function renderZones() {
  const list = el('zoneList');
  list.innerHTML = '';
  zones.forEach((z, i) => {
    const card = document.createElement('div');
    card.className = 'zone-card';
    const sel = document.createElement('select');
    sel.title = 'Section type - how this group of LEDs behaves';
    ZONE_ROLES.forEach(([v, t]) => {
      const o = document.createElement('option');
      o.value = v;
      o.textContent = t;
      if (z.role === v) o.selected = true;
      sel.appendChild(o);
    });
    const count = document.createElement('input');
    count.type = 'number';
    count.min = '0';
    count.max = '24';
    count.value = z.count;
    count.title = 'LEDs in this section - sections light in the order listed, from the data-wire end of the strip';
    const color = document.createElement('input');
    color.type = 'color';
    color.value = '#' + Number(z.color).toString(16).padStart(6, '0');
    color.title = 'Section color';
    const bright = document.createElement('input');
    bright.type = 'range';
    bright.min = '0';
    bright.max = '100';
    bright.value = z.bright;
    bright.title = 'Brightness while cruising / static (idle)';
    const pct = document.createElement('span');
    pct.className = 'z-pct';
    pct.textContent = z.bright + '%';
    const brk = document.createElement('input');
    brk.type = 'range';
    brk.min = '0';
    brk.max = '100';
    brk.value = z.brake_bright;
    brk.title = 'Brightness while braking / blinking (Brake and F1 sections)';
    brk.style.display = (z.role === 1 || z.role === 3) ? '' : 'none';
    const bpct = document.createElement('span');
    bpct.className = 'z-pct';
    bpct.textContent = z.brake_bright + '%';
    bpct.style.display = (z.role === 1 || z.role === 3) ? '' : 'none';
    const del = document.createElement('button');
    del.className = 'z-del';
    del.textContent = '×';
    del.title = 'Remove section';
    sel.addEventListener('change', () => {
      zones[i].role = Number(sel.value);
      const isBrake = zones[i].role === 1 || zones[i].role === 3;
      brk.style.display = isBrake ? '' : 'none';
      bpct.style.display = isBrake ? '' : 'none';
      pushZ();
    });
    count.addEventListener('change', () => { zones[i].count = Math.max(0, Number(count.value) || 0); pushZ(); });
    color.addEventListener('input', () => { zones[i].color = parseInt(color.value.slice(1), 16); });
    color.addEventListener('change', () => { zones[i].color = parseInt(color.value.slice(1), 16); pushZ(); });
    bright.addEventListener('input', () => { zones[i].bright = Number(bright.value); pct.textContent = bright.value + '%'; });
    bright.addEventListener('change', () => { zones[i].bright = Number(bright.value); pushZ(); });
    brk.addEventListener('input', () => { zones[i].brake_bright = Number(brk.value); bpct.textContent = brk.value + '%'; });
    brk.addEventListener('change', () => { zones[i].brake_bright = Number(brk.value); pushZ(); });
    del.addEventListener('click', () => { zones.splice(i, 1); renderZones(); pushZ(); });
    card.append(sel, count, color, bright, pct, brk, bpct, del);
    list.appendChild(card);
  });
}
el('btnZoneAdd').addEventListener('click', () => {
  if (!connected) return;
  if (zones.length >= 6) { log('Max 6 sections', 'err'); return; }
  const last = zones[zones.length - 1];
  zones.push({ role: 0, count: 2, color: last ? last.color : 0xFF0000, bright: last ? last.bright : 100 });
  renderZones();
  pushZ();
});
el('btnLightCal').addEventListener('click', calModalOpen);
/* ---------- Forward calibration modal ---------- */
/* Two-phase: the modal opens on instructions with a Start button - the
 * 3 s capture only begins when the user presses Start, so nobody loses
 * the window while still reading. runCalCapture owns the generation
 * token; results arrive via the light_cal field in applyPortState. */
let calRun = 0;
let calDoneShown = false;
function calModalOpen() {
  calRun++;                 /* invalidate any capture still running */
  calDoneShown = false;
  el('calModal').style.display = 'flex';
  el('calStart').style.display = '';
  el('calRetry').style.display = 'none';
  el('calModalText').className = 'modal-status';
  el('calModalText').textContent = 'Ready when you are - press Start, then push the car forward within 3 seconds.';
}
function calModalClose() { el('calModal').style.display = 'none'; }
function calModalSay(t, cls, retry) {
  el('calModalText').textContent = t;
  el('calModalText').className = 'modal-status' + (cls ? ' ' + cls : '');
  el('calStart').style.display = 'none';
  el('calRetry').style.display = retry ? '' : 'none';
}
el('calClose').addEventListener('click', () => { calRun++; calModalClose(); });   /* Cancel also cancels a running capture */
el('calStart').addEventListener('click', runCalCapture);
el('calRetry').addEventListener('click', runCalCapture);
async function runCalCapture() {
  const run = ++calRun;
  calDoneShown = false;
  el('calStart').style.display = 'none';
  el('calRetry').style.display = 'none';
  el('calModalText').className = 'modal-status';
  el('calModalText').textContent = 'Listening - push the car forward now!';
  try {
    const r = await sendCommand({ cmd: 'light_cal' });
    if (!r.ok) throw new Error(r.error || 'failed');
    [3200, 3600, 4000, 4400, 4800, 5200, 5600, 6200, 7000].forEach(t =>
      setTimeout(() => {
        if (calRun !== run) return;
        refreshState().catch(e => log('Cal status read failed: ' + e.message, 'err'));
      }, t));
    setTimeout(() => { if (calRun === run) calModalClose(); }, 9000);
  } catch (e) {
    if (calRun === run) {
      calModalSay('Could not start: ' + e.message, 'err', false);
      el('calStart').style.display = '';   /* back to intro - try again */
    }
  }
}
el('btnBrakeTest').addEventListener('click', async () => {
  if (!connected) return;
  try {
    const r = await sendCommand({ cmd: 'light_test' });
    if (!r.ok) throw new Error(r.error || 'failed');
    log('Brake test - tail zone lit for 2 s', 'ok');
  } catch (e) {
    log('Test failed: ' + e.message, 'err');
  }
});
/* Brake sensitivity applies the moment the slider is released - the device
 * clamps, saves to NVS and the detector picks it up on the next sample. */
el('mBrakeG').addEventListener('input', () => {
  el('vBrakeG').textContent = (Number(el('mBrakeG').value) / 100).toFixed(2);
});
el('mBrakeG').addEventListener('change', async () => {
  if (!connected) return;
  const v = Number(el('mBrakeG').value);
  try {
    /* Both names: get_config returns "light_brake_g", but set_config reads
     * the NVS key "light_brk_g" on current firmware - send both so it works
     * on firmware either way (the setter accepts the friendly name going
     * forward). */
    const r = await sendCommand({ cmd: 'set_config', light_brake_g: v, light_brk_g: v });
    if (!r.ok) throw new Error(r.error || 'save failed');
    log('Brake sensitivity set to ' + (v / 100).toFixed(2) + ' g (saved)', 'ok');
  } catch (e) {
    log('Brake sensitivity save failed: ' + e.message, 'err');
  }
});


/* ------------------ Releases / versioning -------------------------- */
/* Firmware binaries live on GitHub Releases (no manifest file): one API
 * call lists every release with tag, size, date and notes. Assets are
 * fetched via the API's octet-stream endpoint, which carries CORS headers
 * (the plain browser_download_url does NOT - never fetch that from a page). */

const REPO = 'mfaltys/gyroX';
/* Firmware binaries are served from the unixvoid-builds S3 bucket (the
 * .s3.amazonaws.com form implies us-east-1 - same bucket scalex uses).
 * GitHub release-asset downloads are NOT CORS-accessible from a browser,
 * so Releases act as the version index and S3 serves the bytes. */
const FIRMWARE_BASE_URL = 'https://unixvoid-builds.s3.amazonaws.com/gyrox';

function parseSemver(s) {
  const m = /v?(\d+)\.(\d+)\.(\d+)/.exec(s || '');
  return m ? [+m[1], +m[2], +m[3]] : null;
}
function cmpSemver(a, b) {
  for (let i = 0; i < 3; i++) { if (a[i] !== b[i]) return a[i] - b[i]; }
  return 0;
}

async function fetchReleases(force) {
  let cached = null;
  try { cached = JSON.parse(localStorage.getItem('gyroX_releases') || 'null'); } catch (e) { /* ignore */ }
  /* cache is only a fallback: force a fresh fetch at every connect so a
   * newly published release shows up right away (localStorage survives
   * hard refreshes, which is why a TTL alone is not enough) */
  if (!force && cached && Date.now() - cached.t < 60 * 1000) return cached.list;
  const res = await fetch('https://api.github.com/repos/' + REPO + '/releases?per_page=20',
                          { headers: { Accept: 'application/vnd.github+json' } });
  if (!res.ok) throw new Error('GitHub API ' + res.status);
  const raw = await res.json();
  const list = raw
    .filter(r => !r.draft && (r.assets || []).some(a => a.name.endsWith('.bin')))
    .sort((a, b) => {
      const A = parseSemver(a.tag_name), B = parseSemver(b.tag_name);
      if (A && B) return cmpSemver(B, A);   // newest semver first
      return new Date(b.published_at) - new Date(a.published_at);
    })
    .map(r => ({
      tag: r.tag_name,
      date: (r.published_at || '').slice(0, 10),
      size: r.assets.find(a => a.name.endsWith('.bin')).size,
      prerelease: !!r.prerelease,
      notes: (r.body || '').split('\n').filter(l => l.trim()).slice(0, 2).join(' · '),
    }));
  try { localStorage.setItem('gyroX_releases', JSON.stringify({ t: Date.now(), list })); } catch (e) { /* ignore */ }
  return list;
}

async function loadOtaVersions() {
  const sel = el('otaVersion');
  try {
    releases = await fetchReleases(true);   // fresh fetch at every connect
  } catch (e) {
    /* GitHub unreachable or rate-limited: fall back to the cached list so
     * the page still works offline. */
    try { releases = (JSON.parse(localStorage.getItem('gyroX_releases') || 'null') || {}).list || []; }
    catch (err) { releases = []; }
    if (releases.length) {
      log('GitHub unreachable - using cached release list', 'err');
    } else {
      sel.innerHTML = '<option>Release list unavailable</option>';
      log('Release list failed: ' + e.message, 'err');
      updateOtaStatus();
      return;
    }
  }
  if (!releases.length) {
    sel.innerHTML = '<option>No releases published yet</option>';
    updateOtaStatus();
    return;
  }
  sel.innerHTML = '';
  releases.forEach((r, i) => {
    const o = document.createElement('option');
    o.value = String(i);
    o.textContent = r.tag + (i === 0 ? '  (latest)' : '') + (r.prerelease ? '  (pre-release)' : '');
    sel.appendChild(o);
  });
  sel.value = '0';
  updateOtaStatus();
}

function updateOtaStatus() {
  const btn = el('btnOta');
  const row = el('otaBtnRow');   /* hide the whole row with the button - a
                                  * visible empty row hover-highlights as junk */
  const box = el('otaBox');
  const latest = releases[0];
  el('otaLatest').textContent = latest ? latest.tag : '-';

  const localFile = el('otaFile').files[0];
  const sel = releases[Number(el('otaVersion').value || 0)];

  /* Force-flash button in the advanced section: works for any selected
   * version, including a re-flash of the installed one. */
  el('btnFlashVersion').disabled = !connected || !sel;

  if (!connected) {
    box.className = 'ota-box';
    el('otaState').textContent = 'Connect to check for updates.';
    row.style.display = 'none';
    return;
  }
  if (!latest || !sel) {
    box.className = 'ota-box';
    el('otaState').textContent = 'No releases published yet.';
    row.style.display = 'none';
    return;
  }

  const dev = parseSemver(deviceVersion);
  const rel = parseSemver(sel.tag);
  box.classList.remove('ok', 'update');
  let actionable = false;
  if (localFile) {
    btn.textContent = 'Flash local file: ' + localFile.name;
    actionable = true;
  } else if (dev && rel) {
    const c = cmpSemver(rel, dev);
    if (c > 0) {
      box.classList.add('update');
      el('otaState').textContent = 'Update available - ' + sel.tag;
      btn.textContent = 'Update to ' + sel.tag;
      actionable = true;
    } else if (c === 0) {
      box.classList.add('ok');
      el('otaState').textContent = deviceVersion === sel.tag ? 'Up to date' : 'Up to date (dev build of ' + sel.tag + ')';
      /* a force re-flash lives in the advanced section (Flash Version) */
      btn.textContent = 'Up to date';
    } else {
      box.classList.add('update');
      el('otaState').textContent = 'Selected version is older than installed';
      btn.textContent = 'Downgrade to ' + sel.tag;
      actionable = true;
    }
  } else {
    box.classList.add('update');
    el('otaState').textContent = 'Installed version unknown - update recommended';
    btn.textContent = 'Flash ' + sel.tag;
    actionable = true;
  }
  btn.style.display = '';
  row.style.display = actionable ? '' : 'none';
  btn.disabled = !connected || !actionable;
}

async function downloadFirmware(rel) {
  const url = `${FIRMWARE_BASE_URL}/${rel.tag}/app.bin`;
  const res = await fetch(url);
  if (!res.ok) throw new Error('HTTP ' + res.status);
  return new Uint8Array(await res.arrayBuffer());
}

async function verifySha256(bytes, rel) {
  const res = await fetch(`${FIRMWARE_BASE_URL}/${rel.tag}/app.bin.sha256`);
  if (!res.ok) throw new Error('SHA fetch HTTP ' + res.status);
  const expected = (await res.text()).trim().split(/\s+/)[0].toLowerCase();
  const digest = await crypto.subtle.digest('SHA-256', bytes);
  const actual = [...new Uint8Array(digest)].map(b => b.toString(16).padStart(2, '0')).join('');
  return actual === expected;
}

async function getSlots() {
  try {
    const s = await sendCommand({ cmd: 'get_slots' }, 2000);
    el('otaOther').textContent = s.other || 'none';
    el('btnRollback').textContent = s.other ? 'Flash ' + s.other : 'Flash';
    el('btnRollback').disabled = !connected || !s.other;
  } catch (e) {
    el('otaOther').textContent = 'unknown';
  }
}

async function rollbackNow() {
  if (!connected) return;
  const other = el('otaOther').textContent;
  if (!confirm('Roll back to ' + other + '? The device reboots into the firmware already stored in the other slot - nothing is downloaded.')) return;
  el('btnRollback').disabled = true;
  try { await sendCommand({ cmd: 'rollback' }, 3000); }
  catch (e) { /* the reboot races the ack - expected */ }
  el('otaMsg').textContent = 'Rollback requested - device rebooting into ' + other;
  log('Rollback requested', 'ok');
}

/* ------------------------ OTA over BLE ---------------------------- */
el('otaFile').addEventListener('change', updateOtaStatus);

/* Waits until the device reports >= target bytes actually written to flash.
 * Polls instead of parking a resolver on the notification handler, so an
 * ack can never be dropped between the handler and a waiter. Throws on
 * timeout - the caller aborts the OTA. */
async function waitUntilAcked(target) {
  const deadline = Date.now() + OTA_ACK_TIMEOUT;
  while (otaAcked < target) {
    if (Date.now() > deadline) {
      throw new Error('Device stopped acking at ' + otaAcked + '/' + target + ' bytes');
    }
    await sleep(20);
  }
}

async function otaUpload() {
  if (otaBusy) return;
  let bytes, label;
  const f = el('otaFile').files[0];
  if (f) {
    /* Local fallback file */
    label = f.name;
    const ab = await new Promise((res, rej) => {
      const r = new FileReader();
      r.onload = () => res(r.result);
      r.onerror = () => rej(r.error);
      r.readAsArrayBuffer(f);
    });
    bytes = new Uint8Array(ab);
  } else {
    /* Selected GitHub release */
    const rel = releases[Number(el('otaVersion').value || 0)];
    if (!rel) { el('otaMsg').textContent = 'No release selected'; return; }
    label = rel.tag;
    el('otaMsg').textContent = 'Downloading ' + rel.tag + '…';
    try {
      bytes = await downloadFirmware(rel);
    } catch (e) {
      el('otaMsg').textContent = 'Download failed: ' + e.message;
      log('Download failed: ' + e.message, 'err');
      return;
    }
    /* CI always uploads a .sha256 sidecar next to the .bin - verify it */
    el('otaMsg').textContent = 'Verifying SHA-256…';
    try {
      if (!(await verifySha256(bytes, rel))) {
        el('otaMsg').textContent = 'SHA-256 mismatch - download corrupted, aborted.';
        log('SHA-256 mismatch - aborted', 'err');
        return;
      }
      log('SHA-256 verified', 'ok');
    } catch (e) {
      el('otaMsg').textContent = 'SHA-256 check failed: ' + e.message;
      log('SHA check failed: ' + e.message, 'err');
      return;
    }
  }
  if (!confirm('Flash ' + label + ' (' + (bytes.length / 1048576).toFixed(2) + ' MB, about ' +
               Math.max(1, Math.round(bytes.length / OTA_BYTES_PER_SEC / 60)) +
               ' min over BLE)? Do not power off the device.')) return;

  otaBusy = true;
  el('btnOta').disabled = true;
  el('otaProgress').style.display = '';   /* the bar only exists while flashing */
  el('otaBar').style.width = '0%';
  el('otaMsg').textContent = 'Starting… keep this tab open!';

  const ctrl = (o) => chrOtac.writeValue(new TextEncoder().encode(JSON.stringify(o)));
  try {
    log('OTA begin: ' + bytes.length + ' bytes');

    await ctrl({ cmd: 'begin', size: bytes.length });
    log('OTA accepted by device', 'ok');

    otaSent = 0;
    otaAcked = 0;
    /* ble protocol v2 supports flow-controlled write-without-response
     * streaming (fast). v1 devices get write-with-response, which self-
     * paces to the device via the ATT response and cannot be outrun. */
    const useWnr = bleVer >= 2;
    log('Streaming via ' + (useWnr ? 'windowed write-without-response' : 'write-with-response'));

    for (let off = 0; off < bytes.length; off += MTU_CHUNK) {
      const end = Math.min(off + MTU_CHUNK, bytes.length);
      if (useWnr && end - otaAcked > OTA_WINDOW_BYTES) {
        /* Device flash pipeline is behind - hold until it drains back
         * inside the window, or abort on timeout. */
        await waitUntilAcked(end - OTA_WINDOW_BYTES);
      }
      if (useWnr) {
        await chrOtad.writeValueWithoutResponse(bytes.slice(off, end));
      } else {
        await chrOtad.writeValue(bytes.slice(off, end));
      }
      otaSent = end;
      const pct = Math.round((end / bytes.length) * 100);
      el('otaBar').style.width = pct + '%';
      el('otaMsg').textContent = 'Flashing ' + pct + '% - do not power off!';
    }
    if (useWnr) {
      /* Every byte must actually be written to flash before finalizing:
       * otherwise `complete` queues behind the drain and Chrome's ~30 s
       * op timeout kills the link before the device can finalize. */
      await waitUntilAcked(bytes.length);
    }
    log('OTA stream complete, finalizing…');

    await ctrl({ cmd: 'complete' });
    el('otaBar').style.width = '100%';
    el('otaMsg').textContent = 'Update written - rebooting into drive mode (hold boot 3 s to return here)';
    log('OTA complete - device rebooting', 'ok');
  } catch (e) {
    el('otaMsg').textContent = 'OTA failed: ' + e.message;
    log('OTA failed: ' + e.message, 'err');
    try { await ctrl({ cmd: 'abort' }); } catch (_) {}
  } finally {
    otaBusy = false;
    el('btnOta').disabled = !connected;
    el('otaProgress').style.display = 'none';
    updateOtaStatus();
  }
}

/* Header gyro switch: runtime-only - the boot state is the "Start with
 * gyro off" setting on the Advanced tab. The device plays the wheel tweak
 * on off -> on. */
async function toggleGyro(on) {
  if (!connected) { el('swGyro').checked = true; return; }
  try {
    const r = await sendCommand({ cmd: 'set_gyro', on: on ? 1 : 0 });
    if (!r.ok) throw new Error(r.error || 'failed');
    log(on ? 'Gyro ARMED - wheels tweaked' : 'Gyro OFF - raw steering', 'ok');
  } catch (e) {
    log('Gyro switch failed: ' + e.message, 'err');
    try { await refreshState(); } catch (e2) { el('swGyro').checked = true; }
  }
}

/* ------------------ Telemetry (one-shot snapshot) ------------------ */
/* No continuous polling: the GATT channel goes quiet between user actions,
 * which keeps Android Chrome's flaky GATT plumbing out of the picture. The
 * status line is a connect-time health snapshot; live tuning telemetry
 * lives on the AP-mode web UI over HTTP. */
async function refreshState() {
  const s = await sendCommand({ cmd: 'get_state' }, 2000);
  el('swGyro').checked = !!s.gyro_on;
  setStatus((s.rx_valid ? 'RX OK' : 'NO RX!') + '  ·  gyro ' + (s.gyro_ready ? 'OK' : '---') +
            (s.gyro_on ? '' : '  ·  OFF'),
            s.rx_valid ? '' : 'err');
  /* Port tab rides the same snapshot (firmware without the port feature
   * simply omits port_mode - the panel then keeps its "-" placeholder). */
  if (s.port_mode !== undefined) applyPortState(s);
}

/* ------------------ Port tab (snapshot read-only) ------------------ */
/* The car keeps the records; this view pulls them with the same one-shot
 * get_state snapshot the Drive tab uses - on connect and via the Refresh
 * button. No continuous polling, no TTS (out of BLE range mid-run by
 * design); mode switching lives on the AP web UI. */
const PORT_FN_NAMES = ['Off', 'Lights', 'GPS speed'];

function fmtSpeed(x10, units) {
  const kmh = x10 / 10;
  return units === 1 ? kmh / 1.609344 : kmh;
}
function fmtMoving(s) {
  const m = Math.floor(s / 60), ss = s % 60;
  return m + ':' + String(ss).padStart(2, '0');
}
function applyPortState(s) {
  const m = Number(s.port_mode === undefined ? 1 : s.port_mode);
  /* The select mirrors the RUNNING port mode from get_state - after a
   * rejected change the device reverts, and this snaps the picker back. */
  el('mPortMode').value = String(m);
  el('portLights').style.display = m === 1 ? '' : 'none';
  el('portGps').style.display = m === 2 ? '' : 'none';
  /* Calibration modal: driven by the light_cal state field whenever the
   * modal is open - placed before any early return below so the GPIO-21
   * hint can't starve it of updates. */
  if (s.light_cal !== undefined &&
      el('calModal').style.display !== 'none') {
    if (s.light_cal === 2 && !calDoneShown) {
      calDoneShown = true;
      const run = calRun;
      sendCommand({ cmd: 'get_config' }).then(c => {
        const label = ['+X', '−X', '+Y', '−Y', '+Z', '−Z'][c.light_brake_axis] || '?';
        if (calRun === run) calModalSay('✓ Calibrated - forward is ' + label + '. Brake lights are live.', 'ok', false);
      }).catch(() => { if (calRun === run) calModalSay('✓ Calibrated. Brake lights are live.', 'ok', false); });
      setTimeout(() => { if (calRun === run) calModalClose(); }, 2600);
    } else if (s.light_cal === 3 && !calDoneShown) {
      calDoneShown = true;
      calModalSay('No push detected - keep the car flat, push forward firmly, then try again.', 'err', true);
    }
  }
  const h = el('portHint');
  if ((m === 0 || m === 1) && Number(s.port_pin) === 21) {
    /* C3 factory pin: it is the console TX, so it can drive Lights only.
     * Say so BEFORE the user tries to select GPS and bounces off. */
    h.textContent = 'This port is on GPIO 21 - the factory LED pin, which is also the console TX, so it can drive Lights only. To use GPS: set Advanced → Port pin to 3, 4 or 5, wire the GPS to that pin, then switch the function here.';
    h.style.display = '';
    return;
  }
  h.textContent = m === 1 ? 'Lights mode - the LED rail lives on the port SIG pin (5 V + GND from the header).' : '';
  h.style.display = m === 1 ? '' : 'none';

  if (m === 2 && s.gps_speed_x10 !== undefined) {
    const u = Number(s.gps_units === undefined ? 1 : s.gps_units);
    const unit = u === 1 ? 'mph' : 'km/h';
    el('gpsSpeed').textContent = fmtSpeed(s.gps_max_spd_x10, u).toFixed(1);
    el('gpsSpeedUnit').textContent = unit;
    el('gTopU').textContent = unit;
    el('gTop').textContent = fmtSpeed(s.gps_speed_x10, u).toFixed(1);
    el('gMaxG').textContent = (s.gps_max_g_x100 / 100).toFixed(1);
    el('g030').textContent = s.gps_best030_x100 ? (s.gps_best030_x100 / 100).toFixed(2) : '--';
    const dm = s.gps_dist_m;
    el('gDist').textContent = dm >= 1000 ? (dm / 1000).toFixed(2) : dm;
    el('gDistU').textContent = dm >= 1000 ? 'km' : 'm';
    el('gMov').textContent = fmtMoving(s.gps_moving_s);
    el('gRuns').textContent = s.gps_runs;
    el('gpsStatus').textContent =
      !s.gps_seen ? (s.gps_ready ? 'No response - check wiring' : 'Starting GPS…')
                  : (s.gps_fix ? 'GPS fix · ' + s.gps_sats + ' sats · ' + s.gps_rate_hz + ' Hz'
                               : 'Acquiring…');
  }
}

function sleep(ms) { return new Promise(r => setTimeout(r, ms)); }

/* --------------------------- Wiring ------------------------------- */
el('btnConn').addEventListener('click', () => { if (connected) disconnect(); else connectAny(); });
el('btnSave').addEventListener('click', saveCfg);
el('btnLoad').addEventListener('click', loadCfg);
el('btnCal').addEventListener('click', calibrate);
el('btnResetHead').addEventListener('click', resetHead);
el('btnGainDn').addEventListener('click', () => bumpSlider('mGain', -1));
el('btnGainUp').addEventListener('click', () => bumpSlider('mGain', 1));
el('btnDeadDn').addEventListener('click', () => bumpSlider('mDeadband', -1));
el('btnDeadUp').addEventListener('click', () => bumpSlider('mDeadband', 1));
el('btnTrimDn').addEventListener('click', () => bumpSlider('mTrim', -1));
el('btnTrimUp').addEventListener('click', () => bumpSlider('mTrim', 1));
el('btnGpsRefresh').addEventListener('click', async () => {
  try {
    await refreshState();
    log('State refreshed', 'ok');
  } catch (e) {
    log('Refresh failed: ' + e.message, 'err');
  }
});
el('btnGpsReset').addEventListener('click', async () => {
  try {
    const r = await sendCommand({ cmd: 'gps_reset' });
    if (!r.ok) throw new Error(r.error || 'failed');
    log('GPS session reset', 'ok');
    await refreshState();
  } catch (e) {
    log('Reset failed: ' + e.message, 'err');
  }
});
el('mPortMode').addEventListener('change', async () => {
  const m = Number(el('mPortMode').value);
  if (!connected) applyPortMode();   /* dev browsing: switch panels locally, the save no-ops */
  try {
    const r = await sendCommand({ cmd: 'set_config', xtra_mode: m });
    if (!r.ok) throw new Error(r.error || 'rejected');
    log('Port set to ' + PORT_FN_NAMES[m], 'ok');
    el('portMsg').textContent = 'Port set to ' + PORT_FN_NAMES[m];
    setTimeout(() => { el('portMsg').textContent = ''; }, 2000);
  } catch (e) {
    log('Rejected: ' + e.message, 'err');
    el('portMsg').textContent = 'Rejected: ' + e.message;
    loadCfg();   /* restore the select to what actually runs */
  }
  try { await refreshState(); } catch (_) { /* panel syncs on next snapshot */ }
});
el('btnSavePin').addEventListener('click', async () => {
  const v = parseInt(el('mPortPin').value, 10);
  if (isNaN(v)) { el('portPinMsg').textContent = 'Enter a GPIO number (e.g. 21)'; return; }
  try {
    const r = await sendCommand({ cmd: 'set_config', xtra_pin: v });
    if (!r.ok) throw new Error(r.error || 'rejected');
    el('portPinMsg').textContent = 'Port pin set to GPIO ' + v;
    setTimeout(() => { el('portPinMsg').textContent = ''; }, 2500);
    log('Port pin set to GPIO ' + v, 'ok');
  } catch (e) {
    log('Rejected: ' + e.message, 'err');
    el('portPinMsg').textContent = 'Rejected: ' + e.message;
    loadCfg();
  }
  try { await refreshState(); } catch (_) {}
});
el('btnOta').addEventListener('click', otaUpload);
el('btnFlashVersion').addEventListener('click', otaUpload);
el('btnSaveName').addEventListener('click', saveDeviceName);
el('mDlpf').addEventListener('change', (e) => saveAdvField('gyro_dlpf', e.target, 'Gyro filter'));
el('mFs').addEventListener('change', (e) => saveAdvField('gyro_fs', e.target, 'Gyro range'));
el('swGyro').addEventListener('change', (e) => toggleGyro(e.target.checked));
el('otaVersion').addEventListener('change', updateOtaStatus);
el('btnRollback').addEventListener('click', rollbackNow);

/* Landing view: product cards + back button */
el('cardGyro').addEventListener('click', () => { if (connected) go('gyro'); else connectAny(); });
el('cardLap').addEventListener('click', () => { if (lapConnected) go('lap'); else connectAny(); });
el('btnConnectAny').addEventListener('click', connectAny);
el('btnHome').addEventListener('click', () => go('landing'));
let devTaps = 0, devTapTimer = null;
el('btHint').addEventListener('click', () => {
  devTaps++;
  clearTimeout(devTapTimer);
  devTapTimer = setTimeout(() => { devTaps = 0; }, 3000);
  if (devTaps < 5) return;
  devTaps = 0;
  devViewOn = !devViewOn;
  applyDevMode();
  log('Dev view ' + (devViewOn ? 'revealed' : 'hidden again'));
});
applyDevMode();

/* Lap Timer event listeners */
el('btnLapConn').addEventListener('click', () => { if (lapConnected) disconnectLapTimer(); else connectAny(); });
el('btnLapClear').addEventListener('click', clearLaps);

/* Auto-announce toggle persists across sessions (localStorage) */
el('mAutoSpeak').checked = localStorage.getItem('gyrox_autospeak') === '1';
el('mAutoSpeak').addEventListener('change', (e) => {
  localStorage.setItem('gyrox_autospeak', e.target.checked ? '1' : '0');
  log('Lap auto-announce ' + (e.target.checked ? 'ON' : 'off'));
});
/* Callout content toggles - default ON (absent key = checked) */
el('mSpeakName').checked = localStorage.getItem('gyrox_speak_name') !== '0';
el('mSpeakName').addEventListener('change', (e) => {
  localStorage.setItem('gyrox_speak_name', e.target.checked ? '1' : '0');
  log('Callouts: car name ' + (e.target.checked ? 'on' : 'off'));
});
el('mSpeakNum').checked = localStorage.getItem('gyrox_speak_num') !== '0';
el('mSpeakNum').addEventListener('change', (e) => {
  localStorage.setItem('gyrox_speak_num', e.target.checked ? '1' : '0');
  log('Callouts: lap number ' + (e.target.checked ? 'on' : 'off'));
});

/* -------- Screen Wake Lock (keep the screen on for callouts) --------
 * Model: request ONCE and hold the sentinel - no polling. The browser
 * releases the lock when the page is hidden (tab switch, power button)
 * or Battery Saver kicks in, so the ONLY re-acquire point is the
 * visibilitychange event. State shows in the log, not on the readout. */
let wakeLockSentinel = null;

async function requestWakeLock() {
  if (wakeLockSentinel || !('wakeLock' in navigator)) return;
  try {
    wakeLockSentinel = await navigator.wakeLock.request('screen');
    wakeLockSentinel.addEventListener('release', () => {
      wakeLockSentinel = null;
      if (el('mWake').checked) log('Screen wake lock lost - re-acquiring when visible', 'err');
    });
    log('Screen wake lock held - screen stays awake', 'ok');
  } catch (e) {
    log('Wake lock request failed: ' + e.message, 'err');
  }
}

async function releaseWakeLock() {
  if (wakeLockSentinel) {
    try { await wakeLockSentinel.release(); } catch (_) {}
    wakeLockSentinel = null;
  }
}

el('mWake').checked = localStorage.getItem('gyrox_wake') === '1';
el('mWake').addEventListener('change', async (e) => {
  const on = e.target.checked;
  localStorage.setItem('gyrox_wake', on ? '1' : '0');
  if (on) await requestWakeLock();
  else await releaseWakeLock();
});
document.addEventListener('visibilitychange', () => {
  /* The one re-acquire point: coming back to the foreground after the
   * browser auto-released the lock (tab hidden / power button). */
  if (document.visibilityState === 'visible' && el('mWake').checked) requestWakeLock();
});
if (el('mWake').checked) requestWakeLock();   /* page is visible at load */
if (!('wakeLock' in navigator)) {
  el('mWake').disabled = true;
  log('Screen wake lock not supported here - use the screen timeout setting instead', 'err');
}

/* TTS voice picker - the voice list loads async on Chrome, so refresh on
 * voiceschanged plus a couple of timed retries as a backstop. The saved
 * choice persists; a device that doesn't offer it falls back to default. */
function refreshVoiceList() {
  if (!('speechSynthesis' in window)) return;
  const voices = window.speechSynthesis.getVoices();
  if (!voices.length) return;
  const saved = localStorage.getItem('gyrox_voice') || '';
  const sel = el('mVoice');
  sel.innerHTML = '<option value="">Default voice</option>';
  voices.forEach(v => {
    const o = document.createElement('option');
    o.value = v.name;
    o.textContent = v.name + ' (' + v.lang + ')';
    if (v.name === saved) o.selected = true;
    sel.appendChild(o);
  });
}
refreshVoiceList();
if ('speechSynthesis' in window) {
  window.speechSynthesis.onvoiceschanged = refreshVoiceList;
  setTimeout(refreshVoiceList, 500);
  setTimeout(refreshVoiceList, 2000);
}
el('mVoice').title = 'Voice for lap callouts. Click this label 5 times to reveal an extra option.';
/* Hidden toggle: five clicks on the Voice label reveal "English numbers" -
 * non-English voices then spell digits as English words ("lap three")
 * instead of reading them in their own language. The reveal itself is
 * session-scoped; the on/off choice persists in localStorage. */
let voiceLabelClicks = 0, voiceLabelTimer = null;
el('voiceLabel').addEventListener('click', () => {
  voiceLabelClicks++;
  clearTimeout(voiceLabelTimer);
  voiceLabelTimer = setTimeout(() => { voiceLabelClicks = 0; }, 3000);
  if (voiceLabelClicks >= 5) {
    voiceLabelClicks = 0;
    const row = el('spellNumsRow');
    const show = row.style.display === 'none';
    row.style.display = show ? '' : 'none';
    log('English-numbers option ' + (show ? 'revealed' : 'hidden again'));
  }
});
el('mSpellNums').checked = spellNumsEnabled();
el('mSpellNums').addEventListener('change', (e) => {
  localStorage.setItem('gyrox_spell_nums', e.target.checked ? '1' : '0');
  log('English numbers ' + (e.target.checked
    ? 'ON - non-English voices spell digits as English words'
    : 'OFF - digits are read in the voice\'s own language'));
});
el('mVoice').addEventListener('change', (e) => {
  localStorage.setItem('gyrox_voice', e.target.value);
  log('TTS voice set to: ' + (e.target.value || 'default'));
  /* Sample the newly picked voice so you can hear it before racing */
  if ('speechSynthesis' in window) {
    const u = new SpeechSynthesisUtterance('Voice set. Ready to time some laps.');
    const v = window.speechSynthesis.getVoices().find(v => v.name === e.target.value);
    if (v) { u.voice = v; u.lang = v.lang; }
    u.volume = ttsVolume();
    window.speechSynthesis.cancel();   /* don't queue behind a pending lap callout */
    window.speechSynthesis.speak(u);
  }
});

/* Voice volume - 0-100 slider next to the voice picker. Persists across
 * sessions; absent key keeps the HTML default of 100% so existing users
 * hear no change. */
const savedVol = localStorage.getItem('gyrox_voice_vol');
if (savedVol !== null) el('mVoiceVol').value = Math.min(100, Math.max(0, Number(savedVol)));
el('mVoiceVolVal').textContent = el('mVoiceVol').value + '%';
el('mVoiceVol').addEventListener('input', (e) => {
  el('mVoiceVolVal').textContent = e.target.value + '%';
  localStorage.setItem('gyrox_voice_vol', e.target.value);
});
el('mVoiceVol').addEventListener('change', (e) => log('TTS volume set to ' + e.target.value + '%'));

/* Disable lap buttons until connected */
el('btnLapClear').disabled = true;

/* ---------------------------- Init -------------------------------- */
setConnectedUI(false);
setLapConnectedUI(false);
applyViewFromHash();
log('Ready - tap Connect a device and pick yours.');
if (!navigator.bluetooth) {
  el('btnConnectAny').disabled = true;
  log('Web Bluetooth not available in this browser - use Chrome/Edge on Android.', 'err');
}



/* -------- Race mode -------- */
let raceModeOn = false;
let raceState = { state: 'idle', fmt: 0, goal: 10, racers: [] };
let raceInfoTimer = null;
let raceAudioCtx = null;
let racePrevFin = {};
let racePendingPlaces = [];
const RACE_ORDINALS = ['First', 'Second', 'Third', 'Fourth', 'Fifth', 'Sixth', 'Seventh', 'Eighth'];

function raceEsc(t) { return String(t == null ? '' : t).replace(/[^A-Za-z0-9 ._-]/g, ''); }
function raceFmtSec(ms) { return (ms / 1000).toFixed(2) + 's'; }
function raceFmtTotal(ms) {
  if (!ms) return '';
  const s = ms / 1000;
  if (s < 60) return s.toFixed(2) + 's';
  const m = Math.floor(s / 60);
  return m + ':' + (s - m * 60).toFixed(2).padStart(5, '0');
}

/* Finish tone - a short, clean blip (camera-timer style), loud enough
 * to notice. Several finishers in one update ring back-to-back. */
let raceFanfareAt = 0;
function raceFanfare() {
  try {
    raceAudioCtx = raceAudioCtx || new (window.AudioContext || window.webkitAudioContext)();
    if (raceAudioCtx.state === 'suspended') raceAudioCtx.resume();
    const start = Math.max(raceAudioCtx.currentTime, raceFanfareAt);
    raceFanfareAt = start + 0.18;
    const o = raceAudioCtx.createOscillator(), g = raceAudioCtx.createGain();
    o.type = 'sine';
    o.frequency.value = 1200;
    g.gain.setValueAtTime(0.001, start);
    g.gain.exponentialRampToValueAtTime(0.65, start + 0.004);
    g.gain.exponentialRampToValueAtTime(0.001, start + 0.13);
    o.connect(g); g.connect(raceAudioCtx.destination);
    o.start(start); o.stop(start + 0.15);
  } catch (_) {}
}

function raceBeep(hi) {
  try {
    raceAudioCtx = raceAudioCtx || new (window.AudioContext || window.webkitAudioContext)();
    const t0 = raceAudioCtx.currentTime;
    const o = raceAudioCtx.createOscillator(), g = raceAudioCtx.createGain();
    o.type = 'square';
    o.frequency.value = hi ? 1400 : 880;
    g.gain.setValueAtTime(0.001, t0);
    g.gain.exponentialRampToValueAtTime(0.25, t0 + 0.01);
    g.gain.exponentialRampToValueAtTime(0.001, t0 + (hi ? 0.5 : 0.18));
    o.connect(g); g.connect(raceAudioCtx.destination);
    o.start(t0); o.stop(t0 + (hi ? 0.55 : 0.2));
  } catch (_) {}
}

function raceCtrl(o) {
  if (!lapChrOtac) return Promise.reject(new Error('not connected'));
  return lapChrOtac.writeValue(new TextEncoder().encode(JSON.stringify(o)));
}

function raceSend(op, extra) {
  const o = Object.assign({ cmd: 'race', op: op }, extra || {});
  return raceCtrl(o);
}

function raceApplyState() {
  const st = raceState.state;
  el('raceSetup').style.display = (st === 'arming' || st === 'idle') ? '' : 'none';
  el('raceLive').style.display = (st === 'running' || st === 'finishing') ? '' : 'none';
  el('raceResults').style.display = st === 'finished' ? '' : 'none';
  el('raceOverlay').style.display = st === 'countdown' ? 'flex' : 'none';
  if (st === 'countdown') el('raceCountNum').textContent = '';
}

function raceHandleMsg(o) {
  const k = o.race;
  if (k === 'state') { raceState.state = o.s; raceApplyState(); if (o.s === 'arming') { racePollInfo(); } }
  else if (k === 'countdown') { raceState.state = 'countdown'; raceApplyState(); el('raceCountNum').textContent = o.n; raceBeep(false); }
  else if (k === 'go') {
    raceState.state = 'running'; raceState.goal = o.goal;
    el('raceOverlay').style.display = 'flex'; el('raceCountNum').textContent = 'GO!'; raceBeep(true);
    setTimeout(() => { raceApplyState(); }, 900);
  }
  else if (k === 'leaderlap') {
    if (el('mAutoSpeak').checked) speakLap(o.n, o.lap, o.ms);
  }
  else if (k === 'firstfinish') {
    raceFanfare();
  }
  else if (k === 'standings') {
    raceState.state = o.st; raceState.goal = o.goal; raceState.racers = o.rs || [];
    raceApplyState(); raceRenderBoard();
    /* Finish fanfares + place callouts for NEW finishers: the first
     * rings the fanfare on its own firstfinish event, the rest ring
     * theirs here; their places are spoken with their own lap events. */
    let finCount = 0;
    for (const r of raceState.racers) {
      if (!r.fin) continue;
      finCount++;
      if (racePrevFin[r.n]) continue;
      if (finCount > 1) raceFanfare();
      racePendingPlaces.push({ m: r.m, n: r.n, place: finCount });
      racePrevFin[r.n] = 1;
    }
  }
  else if (k === 'finishing') { raceState.state = 'finishing'; raceApplyState(); log('Race finishing - complete the lap you are on…'); }
  else if (k === 'finished') {
    raceState.state = 'finished'; raceState.racers = o.rs || [];
    raceApplyState(); raceRenderResults();
    log('Race complete', 'ok');

  }
}

function raceRenderBoard() {
  const board = el('raceBoard'); board.innerHTML = '';
  if (!(raceState.racers || []).length) { board.innerHTML = '<div class="msg">Waiting for laps…</div>'; return; }
  raceState.racers.forEach((r, i) => {
    const div = document.createElement('div');
    div.className = 'race-card' + (i === 0 ? ' lead' : '');
    const lapTxt = r.fin ? (raceFmtTotal(r.tm) || 'finished') : 'lap ' + r.l + '/' + raceState.goal;
    let gapTxt = '';
    if (!r.fin) {
      if (r.dn > 0) gapTxt = '+' + r.dn + ' lap' + (r.dn > 1 ? 's' : '');
      else if (r.gap > 0) gapTxt = '+' + (r.gap / 1000).toFixed(2) + 's';
      else if (i === 0) gapTxt = 'leader';
    }
    div.innerHTML =
      '<div class="race-place">' + (i + 1) + '</div>' +
      '<div class="race-name">' + raceEsc(r.n) + '</div>' +
      '<div class="race-stat">' + lapTxt + '<br>last ' + raceFmtSec(r.last) + ' · best ' + raceFmtSec(r.best) +
      (gapTxt ? '<br><span class="race-gap">' + raceEsc(gapTxt) + '</span>' : '') + '</div>';
    board.appendChild(div);
  });
}

function raceRenderResults() {
  const list = el('raceResultsList'); list.innerHTML = '';
  (raceState.racers || []).forEach((r, i) => {
    const div = document.createElement('div');
    div.className = 'race-card' + (i === 0 ? ' lead' : '');
    div.innerHTML = '<div class="race-place">' + (i + 1) + '</div>' +
      '<div class="race-name">' + raceEsc(r.n) + '</div>' +
      '<div class="race-stat">' + (r.fin ? raceFmtTotal(r.tm) : 'DNF after ' + r.l) + '<br>' +
      r.l + ' laps · best ' + raceFmtSec(r.best) + '</div>';
    list.appendChild(div);
  });
}

function raceRenderChips(staged) {
  el('raceStagedMsg').textContent = staged.length ? (staged.length + ' car(s) staged') : 'Stage the cars next to the timer…';
  const box = el('raceChips'); box.innerHTML = '';
  staged.forEach((c) => {
    const chip = document.createElement('span');
    chip.className = 'chip';
    chip.innerHTML = raceEsc(c.n) + ' (' + c.r + ') <span class="x">✕</span>';
    chip.querySelector('.x').addEventListener('click', async () => {
      try { await raceSend('remove', { mac: c.m }); } catch (_) {}
      racePollInfo();
    });
    box.appendChild(chip);
  });
}

async function racePollInfo() {
  if (!raceModeOn || !lapChrInfo) return;
  try {
    const info = JSON.parse(new TextDecoder().decode((await lapChrInfo.readValue()).buffer));
    if (info.race) {
      if (info.race.state && info.race.state !== raceState.state) {
        raceState.state = info.race.state;
        raceState.fmt = info.race.fmt; raceState.goal = info.race.laps;
        raceApplyState();
      }
      if (info.race.state === 'arming') raceRenderChips(info.race.staged || []);
    }
  } catch (_) {}
}

function raceSetModeUI(on) {
  el('segRace').classList.toggle('on', on);
  el('segPractice').classList.toggle('on', !on);
  el('racePanel').style.display = on ? '' : 'none';
  el('lapBig').style.display = on ? 'none' : '';
  el('lapList').style.display = on ? 'none' : '';
  el('lapClearRow').style.display = on ? 'none' : '';
}

async function raceSetMode(on) {
  if (!lapConnected || !lapChrOtac) { log('Connect to the base station first', 'err'); return; }
  if (on === raceModeOn) return;
  if (on) {
    raceModeOn = true;
    raceSetModeUI(true);
    try { await raceSend('arm'); } catch (e) { log('Race arm failed: ' + e.message, 'err'); }
    racePollInfo();
    raceInfoTimer = setInterval(racePollInfo, 1000);
  } else {
    if (raceState.state === 'countdown' || raceState.state === 'running' || raceState.state === 'finishing') {
      if (!confirm('A race is in progress - abort it and leave?')) return;
      try { await raceSend('abort'); } catch (_) {}
    }
    raceModeOn = false;
    clearInterval(raceInfoTimer); raceInfoTimer = null;
    raceState.state = 'idle'; raceState.racers = [];
    raceSetModeUI(false); raceApplyState();
  }
}




function raceResetUi() {
  if (raceInfoTimer) { clearInterval(raceInfoTimer); raceInfoTimer = null; }
  raceModeOn = false;
  raceState.state = 'idle'; raceState.racers = [];
  raceSetModeUI(false); raceApplyState();
}

el('segRace').addEventListener('click', () => raceSetMode(true));
el('segPractice').addEventListener('click', () => raceSetMode(false));
el('btnRaceStart').addEventListener('click', async () => {
  try {
    if (raceState.state !== 'arming') await raceSend('arm');
    await raceSend('setup', { laps: Number(el('raceLaps').value) || 10 });
    await raceSend('start');
    log('Race countdown started', 'ok');
  } catch (e) { log('Race start failed: ' + e.message, 'err'); }
});
el('btnRaceLeave').addEventListener('click', () => raceSetMode(false));
el('btnRaceFinalize').addEventListener('click', async () => {
  try { await raceSend('finalize'); } catch (e) { log('Finalize failed: ' + e.message, 'err'); }
});
el('btnRaceAbort').addEventListener('click', async () => {
  if (!confirm('Abort the race and discard results?')) return;
  try {
    await raceSend('abort');
    await raceSend('arm');   /* straight back to arming for the next heat */
  } catch (e) { log('Abort failed: ' + e.message, 'err'); }
});
el('btnRaceAgain').addEventListener('click', async () => {
  try { await raceSend('arm'); } catch (e) { log('Arm failed: ' + e.message, 'err'); }
});
el('btnRaceDone').addEventListener('click', () => raceSetMode(false));
