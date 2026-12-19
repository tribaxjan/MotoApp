'use strict';
{
const $ = id => document.getElementById(id);
const VERSION = 18;
window.addEventListener('error', e => { if (!e.filename || /^Script error/i.test(e.message || '')) return; try { const t = document.getElementById('toast'); t.textContent = 'Chyba: ' + e.message; t.classList.add('on'); setTimeout(() => t.classList.remove('on'), 6000); } catch {} });
const G = 9.81, D2R = Math.PI / 180, R2D = 180 / Math.PI;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));

/* ---------- settings & calibration ---------- */
const LS = {
  get(k, d) { try { const v = localStorage.getItem(k); return v ? JSON.parse(v) : d; } catch { return d; } },
  set(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch {} }
};
const settings = Object.assign({ autoPause: true, pauseKmh: 4, resumeKmh: 8, calib: true, liveMap: true, headUp: true, showGauges: false, curveAdv: false, curveG: 0.32, darkMap: false, hideBar: true, leanMap: false }, LS.get('moto.settings', {}));
const saveSettings = () => LS.set('moto.settings', settings);
const defaultCal = () => ({ u: null, f: [0, 0, 0], fN: 0, sAcc: 0, sN: 0, sgn: -1 });
let cal = Object.assign(defaultCal(), LS.get('moto.cal', {}));
const saveCal = () => LS.set('moto.cal', cal);

/* ---------- storage (IndexedDB) ---------- */
const DB = {
  db: null,
  open() {
    return this.db ? Promise.resolve(this.db) : new Promise((res, rej) => {
      const r = indexedDB.open('motojizda', 1);
      r.onupgradeneeded = () => r.result.createObjectStore('rides', { keyPath: 'id' });
      r.onsuccess = () => res(this.db = r.result);
      r.onerror = () => rej(r.error);
    });
  },
  async tx(mode, fn) {
    const db = await this.open();
    return new Promise((res, rej) => {
      const t = db.transaction('rides', mode), s = t.objectStore('rides');
      const req = fn(s);
      t.oncomplete = () => res(req && req.result);
      t.onerror = () => rej(t.error);
    });
  },
  put(r) { return this.tx('readwrite', s => s.put(r)); },
  get(id) { return this.tx('readonly', s => s.get(id)); },
  del(id) { return this.tx('readwrite', s => s.delete(id)); },
  all() { return this.tx('readonly', s => s.getAll()); }
};

/* ---------- geo helpers ---------- */
function hav(a, b, c, d) {
  const R = 6371000, p1 = a * D2R, p2 = c * D2R, dp = (c - a) * D2R, dl = (d - b) * D2R;
  const h = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
  return 2 * R * Math.asin(Math.sqrt(h));
}
function bearing(a, b, c, d) {
  const p1 = a * D2R, p2 = c * D2R, dl = (d - b) * D2R;
  return Math.atan2(Math.sin(dl) * Math.cos(p2), Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl));
}
const wrap = a => { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; };
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const norm = a => { const l = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };

/* ---------- the recorder: sensor fusion + auto-pause ----------
   Lean: on a motorbike the accelerometer always points "down the bike", so it can't see lean.
   We use physics instead: sin(lean) = v * yawRate_bikeUp / g, with yaw rate from the gyroscope
   (fast) or from GPS heading changes (fallback). Turn direction sign and forward axis are learnt
   from GPS automatically, so the phone can sit in the mount any way round. */
class Recorder {
  constructor(opts = {}) {
    this.now = opts.now || (() => Date.now());
    this.cal = opts.cal || cal;
    const t = this.now();
    this.ride = { id: 'r' + t, start: t, end: t, name: '', gps: [], s: [], seg: 0, dist: 0, moving: 0, inProgress: true };
    this.phase = this.cal.u && !opts.forceCalib ? 'rec' : 'calib';
    this.calStart = null; this.calSum = [0, 0, 0]; this.calN = 0;
    this.v = 0; this.vI = 0; this.lean = 0; this.leanG = 0; this.g = 0; this.aG = 0;
    this.wF = 0; this.hF = [0, 0, 0]; this.lastImu = 0; this.imuT = 0;
    this.wSum = 0; this.hSum = [0, 0, 0]; this.iN = 0;
    this.last = null; this.lastS = 0; this.slowSince = null; this.paused = false; this.manual = false;
    this.acc = 999; this.maxV = 0; this.maxL = 0; this.maxR = 0;
  }
  startCalib() { this.phase = 'calib'; this.calStart = null; this.calSum = [0, 0, 0]; this.calN = 0; }
  onImu(t, a, r) {
    if (this.phase === 'calib') {
      if (this.calStart === null) this.calStart = t;
      this.calSum = this.calSum.map((s, i) => s + a[i]); this.calN++;
      if (t - this.calStart >= 3000) this.finishCalib();
      return;
    }
    const dt = this.imuT ? clamp((t - this.imuT) / 1000, 0.001, 0.2) : 0.016;
    this.imuT = t; this.lastImu = t;
    // long-run mean of the accelerometer = the bike's up axis (turns are coordinated), used when not calibrated
    const ka = 1 - Math.exp(-dt / 20);
    this.aM = this.aM ? this.aM.map((x, i) => x + (a[i] - x) * ka) : a.slice();
    const kg = 1 - Math.exp(-dt / 45);                                  // slower mean = gravity for g
    this.aGr = this.aGr ? this.aGr.map((x, i) => x + (a[i] - x) * kg) : a.slice();
    this.uN = (this.uN || 0) + 1;
    if (!this.cal.u) { if (this.uN > 100) this.cal.u = norm(this.aM); else return; }
    // phone moved in the mount (or calibrated somewhere else): if gravity no longer matches the stored
    // up axis for 8 s, take the new one and learn the forward axis again
    if (this.uN > 600 && Math.acos(clamp(dot(norm(this.aM), this.cal.u), -1, 1)) > 0.3) {
      if ((this.uOff = (this.uOff || 0) + dt) > 8) this.recal();
    } else this.uOff = 0;
    const u = this.cal.u;
    const w = r ? dot([r[0] * D2R, r[1] * D2R, r[2] * D2R], u) : 0;   // yaw rate about bike's up axis
    // linear acceleration = reading minus its long-run mean (gravity), so a tilted phone can't leak gravity into g
    const lin = this.uN > 100 ? [a[0] - this.aGr[0], a[1] - this.aGr[1], a[2] - this.aGr[2]] : [0, 0, 0];
    const ad = dot(lin, u), h = [lin[0] - ad * u[0], lin[1] - ad * u[1], lin[2] - ad * u[2]];
    const kw = 1 - Math.exp(-dt / 0.25), kh = 1 - Math.exp(-dt / 0.35);
    this.wF += (w - this.wF) * kw;
    this.hF = this.hF.map((x, i) => x + (h[i] - x) * kh);
    this.wSum += w; this.hSum = this.hSum.map((x, i) => x + h[i]); this.iN++;
    this.g = this.cal.fN >= 6 ? clamp(dot(this.hF, this.cal.f) / G, -1.5, 1.5) : this.aG / G;
    this.gSum = (this.gSum || 0) + this.g;
    if (this.cal.fN >= 6) this.vI = Math.max(0, this.vI + this.g * G * dt);   // speed between GPS fixes
    if (r) {
      const s = this.vI > 1.5 ? clamp(this.vI * this.cal.sgn * this.wF / G, -0.97, 0.97) : 0;
      const target = Math.asin(s) * R2D;
      this.lean += (target - this.lean) * (1 - Math.exp(-dt / 0.15));
    }
    if (t - this.lastS >= 200) this.sample(t);
  }
  recal() {
    Object.assign(this.cal, defaultCal()); this.cal.u = norm(this.aM); this.aGr = this.aM.slice();
    this.uOff = 0; this.gBad = 0; this.lean = 0; this.wF = 0; this.hF = [0, 0, 0];
    if (this.cal === cal) saveCal();
  }
  finishCalib() {
    if (this.calN > 10) {
      const u = norm(this.calSum);
      const changed = !this.cal.u || Math.acos(clamp(dot(u, this.cal.u), -1, 1)) > 0.15;
      if (changed) Object.assign(this.cal, defaultCal());
      this.cal.u = u;
      if (this.cal === cal) saveCal();
    }
    this.phase = 'rec';
  }
  onGps(t, lat, lon, alt, spd, hdg, acc) {
    this.acc = acc;
    if (this.phase === 'calib' && this.lastImu === 0 && this.calStart === null && t - this.ride.start > 4000) this.phase = 'rec'; // no motion sensors
    if (acc > 35) return;
    const L = this.last;
    let v = spd != null && spd >= 0 ? spd : null;
    const dt = L ? (t - L.t) / 1000 : 0;
    const d = L ? hav(L.lat, L.lon, lat, lon) : 0;
    if (v === null) v = L && dt > 0 ? d / dt : 0;
    let head = hdg != null && hdg >= 0 && v > 2 ? hdg * D2R : (L && d > 3 ? bearing(L.lat, L.lon, lat, lon) : (L ? L.head : null));
    // auto-pause
    const kmh = v * 3.6;
    if (settings.autoPause && !this.manual) {
      if (kmh < settings.pauseKmh) { if (this.slowSince === null) this.slowSince = t; if (!this.paused && t - this.slowSince > 4000) this.setPaused(true); }
      else { this.slowSince = null; if (this.paused && kmh >= settings.resumeKmh) this.setPaused(false); }
    }
    const gap = L && dt > 8; // app was in background / GPS lost
    if (gap && !this.paused) this.ride.seg++;
    if (L && dt > 0 && dt <= 8) {
      const a = (v - L.v) / dt;
      this.aG += (a - this.aG) * 0.6;
      // sanity check: sensor g must roughly agree with the GPS speed change, otherwise forget the forward axis
      if (this.cal.fN >= 6 && this.iN > 5 && v > 3 && acc <= 20) {
        const diff = Math.abs(this.gSum / this.iN - a / G);
        this.gBad = diff > 0.35 ? (this.gBad || 0) + dt : Math.max(0, (this.gBad || 0) - dt);
        if (this.gBad > 10) { this.cal.f = [0, 0, 0]; this.cal.fN = 0; this.gBad = 0; if (this.cal === cal) saveCal(); }
      }
      if (head !== null && L.head !== null && v > 3) {
        const wg = wrap(head - L.head) / dt;
        this.leanG = Math.atan(v * wg / G) * R2D;
        if (this.iN > 5 && Math.abs(wg) > 0.08 && v > 6) {         // learn turn-direction sign of the gyro
          this.cal.sAcc += wg * (this.wSum / this.iN); this.cal.sN++;
          if (this.cal.sN >= 6) this.cal.sgn = Math.sign(this.cal.sAcc) || -1;
        }
        if (this.iN > 5 && Math.abs(a) > 0.7 && Math.abs(this.leanG) < 12 && v > 3) { // learn forward axis
          const hm = this.hSum.map(x => x / this.iN);
          if (Math.hypot(...hm) > 0.3) {
            const n = norm(hm), wt = Math.min(this.cal.fN, 30);
            this.cal.f = norm(this.cal.f.map((x, i) => x * wt + n[i] * Math.sign(a)));
            this.cal.fN++;
          }
        }
      } else this.leanG = 0;
      if (!this.paused && this.phase === 'rec') {
        this.ride.dist += d;
        this.ride.moving += dt;
      }
    }
    this.wSum = 0; this.hSum = [0, 0, 0]; this.iN = 0; this.gSum = 0;
    this.v = v; this.vI = v;
    this.last = { t, lat, lon, v, head };
    if (!this.paused && this.phase === 'rec') {
      this.ride.gps.push([t, +lat.toFixed(6), +lon.toFixed(6), alt == null ? null : Math.round(alt * 10) / 10, Math.round(v * 100) / 100, Math.round(acc), this.ride.seg]);
      if (acc <= 20) this.maxV = Math.max(this.maxV, kmh);
    }
    this.ride.end = t;
    if (t - this.lastImu > 1500) { this.lean = this.leanG; this.g = this.aG / G; this.sample(t); }
  }
  setPaused(p) {
    if (this.paused === p) return;
    this.paused = p;
    if (!p) this.ride.seg++;
    this.onPause && this.onPause(p);
  }
  sample(t) {
    this.lastS = t;
    if (this.paused || this.phase !== 'rec' || !this.last) return;
    const kmh = this.v * 3.6;
    this.ride.s.push([t, Math.round(kmh * 10) / 10, Math.round(this.lean * 10) / 10, Math.round(this.g * 100) / 100]);
    if (kmh > 15) { if (this.lean > this.maxR) this.maxR = this.lean; if (-this.lean > this.maxL) this.maxL = -this.lean; }
  }
  finish() {
    const r = this.ride;
    r.inProgress = false; r.end = this.last ? this.last.t : this.now();
    r.stats = computeStats(r);
    if (!r.name) r.name = defaultName(r.start);
    return r;
  }
}

function defaultName(t) {
  const h = new Date(t).getHours();
  return (h < 5 ? 'Noční' : h < 11 ? 'Ranní' : h < 14 ? 'Polední' : h < 18 ? 'Odpolední' : h < 22 ? 'Večerní' : 'Noční') + ' jízda';
}

/* ---------- statistics ---------- */
function computeStats(r) {
  const g = r.gps, s = r.s, st = { dist: 0, moving: 0, maxV: 0, maxVi: -1, avgV: 0, maxL: 0, maxR: 0, maxLi: -1, maxRi: -1, maxA: 0, maxB: 0, maxAi: -1, maxBi: -1, gain: 0, loss: 0, altMin: null, altMax: null, t100: null, hist: [0, 0, 0, 0, 0] };
  for (let i = 1; i < g.length; i++) {
    const a = g[i - 1], b = g[i];
    if (a[6] !== b[6]) continue;
    const dt = (b[0] - a[0]) / 1000; if (dt <= 0 || dt > 8) continue;
    st.dist += hav(a[1], a[2], b[1], b[2]); st.moving += dt;
  }
  for (let i = 1; i < g.length - 1; i++) {        // median of 3 removes GPS speed spikes
    if (g[i][5] > 20) continue;
    const m = [g[i - 1][4], g[i][4], g[i + 1][4]].sort((x, y) => x - y)[1] * 3.6;
    if (m > st.maxV) { st.maxV = m; st.maxVi = i; }
  }
  if (g.length < 3) g.forEach((p, i) => { if (p[4] * 3.6 > st.maxV) { st.maxV = p[4] * 3.6; st.maxVi = i; } });
  st.avgV = st.moving > 0 ? st.dist / st.moving * 3.6 : 0;
  let low = null, prevT = null;
  for (let i = 0; i < s.length; i++) {
    const [t, v, l, a] = s[i];
    const dt = prevT ? Math.min((t - prevT) / 1000, 1) : 0; prevT = t;
    if (v >= 15) {
      if (l > st.maxR) { st.maxR = l; st.maxRi = i; }
      if (-l > st.maxL) { st.maxL = -l; st.maxLi = i; }
      const al = Math.abs(l); st.hist[al < 10 ? 0 : al < 20 ? 1 : al < 30 ? 2 : al < 40 ? 3 : 4] += dt;
    }
    if (v >= 5) { if (a > st.maxA) { st.maxA = a; st.maxAi = i; } if (-a > st.maxB) { st.maxB = -a; st.maxBi = i; } }
    if (v <= 3 || (dt >= 1 && v <= 15)) low = t;   // dt>=1: resumed after auto-pause
    else if (v >= 100 && low !== null) { const x = (t - low) / 1000; if (x > 1.5 && (st.t100 === null || x < st.t100)) st.t100 = x; low = null; }
  }
  let ref = null;
  for (const p of g) {
    if (p[3] == null) continue;
    st.altMin = st.altMin === null ? p[3] : Math.min(st.altMin, p[3]);
    st.altMax = st.altMax === null ? p[3] : Math.max(st.altMax, p[3]);
    if (ref === null) ref = p[3];
    else if (p[3] - ref > 4) { st.gain += p[3] - ref; ref = p[3]; }
    else if (ref - p[3] > 4) { st.loss += ref - p[3]; ref = p[3]; }
  }
  st.total = (r.end - r.start) / 1000;
  return st;
}

/* ---------- formatting ---------- */
const fT = s => { s = Math.round(s); const h = Math.floor(s / 3600), m = Math.floor(s % 3600 / 60), x = s % 60; return (h ? h + ':' + String(m).padStart(2, '0') : m) + ':' + String(x).padStart(2, '0'); };
const fKm = m => (m / 1000).toFixed(m < 100000 ? 1 : 0);
const fDate = t => new Date(t).toLocaleDateString('cs-CZ', { weekday: 'short', day: 'numeric', month: 'numeric', year: 'numeric' }) + ' · ' + new Date(t).toLocaleTimeString('cs-CZ', { hour: '2-digit', minute: '2-digit' });

function toast(msg) { const t = $('toast'); t.textContent = msg; t.classList.add('on'); clearTimeout(toast.h); toast.h = setTimeout(() => t.classList.remove('on'), 2600); }

/* ---------- views ---------- */
function show(id) { document.querySelectorAll('.view').forEach(v => v.classList.toggle('on', v.id === id)); }

const speedColor = kmh => {
  const stops = [[0, [47, 211, 199]], [40, [123, 216, 143]], [80, [245, 197, 66]], [120, [255, 90, 31]], [170, [255, 59, 92]]];
  for (let i = 1; i < stops.length; i++) if (kmh <= stops[i][0]) {
    const [a, ca] = stops[i - 1], [b, cb] = stops[i], k = (kmh - a) / (b - a);
    return `rgb(${ca.map((c, j) => Math.round(c + (cb[j] - c) * k)).join(',')})`;
  }
  return 'rgb(255,59,92)';
};

function thumb(r) {
  const g = r.gps; if (g.length < 2) return '<svg viewBox="0 0 84 84"></svg>';
  let a = 90, b = -90, c = 180, d = -180;
  g.forEach(p => { a = Math.min(a, p[1]); b = Math.max(b, p[1]); c = Math.min(c, p[2]); d = Math.max(d, p[2]); });
  const k = Math.cos((a + b) / 2 * D2R), w = (d - c) * k || 1e-6, h = (b - a) || 1e-6, sc = 66 / Math.max(w, h);
  const ox = (84 - w * sc) / 2, oy = (84 - h * sc) / 2, step = Math.max(1, Math.floor(g.length / 150));
  const pts = g.filter((_, i) => i % step === 0).map(p => ((p[2] - c) * k * sc + ox).toFixed(1) + ',' + ((b - p[1]) * sc + oy).toFixed(1)).join(' ');
  return `<svg viewBox="0 0 84 84"><polyline points="${pts}" fill="none" stroke="#ff5a1f" stroke-width="2.4" stroke-linejoin="round" stroke-linecap="round"/></svg>`;
}

async function renderHome() {
  let rides = [];
  try { rides = (await DB.all()).filter(r => !r.inProgress).sort((a, b) => b.start - a.start); } catch (e) { toast('Úložiště není dostupné'); }
  for (const r of rides) if (!r.gFix) { r.gFix = 1; try { if (repairG(r)) r.stats = computeStats(r); } catch {} DB.put(r).catch(() => {}); }
  const tot = rides.reduce((a, r) => (a.d += r.stats.dist, a.t += r.stats.moving, a), { d: 0, t: 0 });
  $('totals').innerHTML = `<div class="tile"><b class="num">${fKm(tot.d)}</b><span>km celkem</span></div><div class="tile"><b class="num">${rides.length}</b><span>jízd</span></div><div class="tile"><b class="num">${tot.t < 36000 ? (tot.t / 3600).toFixed(1) : Math.round(tot.t / 3600)}</b><span>hodin v sedle</span></div>`;
  $('list').innerHTML = rides.length ? rides.map(r => `<button class="ride" data-id="${esc(r.id)}">${thumb(r)}<div><h3>${esc(r.name)}</h3><div class="sub">${esc(fDate(r.start))}</div><div class="m"><span><b>${fKm(r.stats.dist)}</b> km</span><span><b>${fT(r.stats.moving)}</b></span><span><b>${Math.round(r.stats.maxV)}</b> max</span><span><b>${Math.round(Math.max(r.stats.maxL, r.stats.maxR))}°</b> náklon</span></div></div></button>`).join('')
    : `<div class="empty"><p>Zatím žádná jízda. Připevni telefon a vyber Volnou jízdu nebo Navigovat.</p><button id="demoBtn">Vyzkoušet ukázkovou jízdu</button></div>`;
  document.querySelectorAll('.ride').forEach(b => b.onclick = () => openDetail(b.dataset.id));
  const db = $('demoBtn'); if (db) db.onclick = makeDemo;
}

/* ---------- live recording ---------- */
let rec = null, watchId = null, wake = null, tickH = null, saveH = null;

async function requestMotion() {
  try {
    if (typeof DeviceMotionEvent !== 'undefined' && typeof DeviceMotionEvent.requestPermission === 'function') {
      return (await DeviceMotionEvent.requestPermission()) === 'granted';
    }
    return typeof DeviceMotionEvent !== 'undefined';
  } catch { return false; }
}
async function keepAwake() {
  try { if ('wakeLock' in navigator) { wake = await navigator.wakeLock.request('screen'); } } catch {}
}
const onMotion = e => {
  if (!rec) return;
  const a = e.accelerationIncludingGravity, r = e.rotationRate;
  if (!a || a.x == null) return;
  rec.onImu(Date.now(), [a.x, a.y, a.z], r && r.alpha != null ? [r.beta, r.gamma, r.alpha] : null);
};
const onPos = p => {
  if (!rec) return;
  const c = p.coords;
  rec.onGps(Date.now(), c.latitude, c.longitude, c.altitude, c.speed, c.heading, c.accuracy);
  liveUpdate(c.latitude, c.longitude, c.accuracy);
};

/* ---------- live map while riding: heading-up, looks ahead, zoom follows speed ---------- */
const live = { map: null, track: null, rider: null, ang: 0, head: 0, has: false };
const riderSvg = '<svg viewBox="0 0 34 34"><circle cx="17" cy="17" r="15" fill="#ff5a1f" stroke="#fff" stroke-width="3"/><path d="M17 7l7 17-7-4-7 4z" fill="#fff"/></svg>';
function sizeLive() {
  const w = $('lWrap'), m = $('lMap'), d = Math.ceil(Math.hypot(w.clientWidth, w.clientHeight)) + 4;
  m.style.width = m.style.height = d + 'px'; m.style.marginLeft = m.style.marginTop = -d / 2 + 'px';
  if (live.map) live.map.invalidateSize({ animate: false });
}
function liveMapInit(reset) {
  $('rec').classList.toggle('withmap', settings.liveMap);
  $('mapTgl').classList.toggle('on', settings.liveMap);
  $('lNorth').textContent = settings.headUp ? '↑' : 'N';
  if (!settings.liveMap) return;
  if (!window.L) { $('lMap').innerHTML = '<p class="sub" style="padding:60px 20px;text-align:center">Mapa potřebuje internet</p>'; return; }
  sizeLive();
  if (!live.map) {
    live.map = L.map($('lMap'), { zoomControl: false, attributionControl: false, dragging: false, touchZoom: false, scrollWheelZoom: false, doubleClickZoom: false, boxZoom: false, keyboard: false, zoomSnap: 0.25, fadeAnimation: false });
    tiles({ keepBuffer: 4 }).addTo(live.map);
    live.map.setView([49.8, 15.5], 7);
    live.track = L.polyline([], { color: '#ff5a1f', weight: 5, opacity: .9 }).addTo(live.map);
    live.rider = L.marker([49.8, 15.5], { icon: L.divIcon({ className: 'rider', html: riderSvg, iconSize: null }), interactive: false, zIndexOffset: 1000 });
  }
  if (reset) { live.track.setLatLngs([]); live.has = false; live.ang = 0; live.z = live.zs = null; live.rider.remove(); }
  live.map.invalidateSize({ animate: false });
  rotateLive();
}
function rotateLive() {
  const target = settings.headUp ? -live.head : 0;
  live.ang += ((target - live.ang + 540) % 360) - 180;     // shortest way round
  $('lMap').style.transform = `rotate(${live.ang}deg)`;
  const el = live.rider && live.rider.getElement(); if (el) el.firstChild.style.transform = `rotate(${live.head}deg)`;
}
function liveUpdate(lat, lon, acc) {
  if (rec && (!settings.liveMap || !live.map) && acc <= 50) navFix(lat, lon, acc, rec.v);
  if (!rec || !settings.liveMap || !live.map || acc > 50) return;
  const v = rec.v, kmh = v * 3.6, ll = L.latLng(lat, lon);
  if (rec.last && rec.last.head != null && v > 2) live.head = rec.last.head * R2D;
  if (!live.has) { live.rider.addTo(live.map); live.has = true; }
  live.rider.setLatLng(ll);
  if (!rec.paused) live.track.addLatLng(ll);
  let zt = kmh <= 20 ? 17.75 : kmh <= 50 ? 17.75 - (kmh - 20) / 30 * 0.75 : kmh <= 90 ? 17 - (kmh - 50) / 40 * 1 : kmh <= 130 ? 16 - (kmh - 90) / 40 * 0.5 : 15.5;
  if (nav.on && nav.manDist != null && nav.manDist < 300) zt = Math.max(zt, 17.25);   // close-up before a turn
  live.zs = live.zs == null ? zt : live.zs + (zt - live.zs) * 0.25;                    // smooth, no jumping
  if (live.z == null || Math.abs(live.zs - live.z) >= 0.25) live.z = Math.round(live.zs * 4) / 4;
  const z = live.z;
  const off = $('lWrap').clientHeight * 0.28, h = live.head * D2R;       // look ahead: rider sits low, road ahead fills the map
  const p = live.map.project(ll, z).add(L.point(Math.sin(h) * off, -Math.cos(h) * off));
  const c = live.map.unproject(p, z), first = live.map.getZoom() < 10;
  live.map.setView(c, z, first ? { animate: false } : { animate: true, pan: { animate: true, duration: 0.95, easeLinearity: 1 } });
  rotateLive();
  navFix(lat, lon, acc, v);
}
$('mapTgl').onclick = () => { settings.liveMap = !settings.liveMap; saveSettings(); liveMapInit(false); };
$('lNorth').onclick = () => { settings.headUp = !settings.headUp; saveSettings(); liveMapInit(false); };
window.addEventListener('resize', () => { if (rec && settings.liveMap) sizeLive(); });

async function startRide(plan) {
  if (plan instanceof Event) plan = null;
  const motionOK = await requestMotion();       // must be inside the tap on iPhone
  if (!('geolocation' in navigator)) { toast('Tento prohlížeč nemá GPS'); return; }
  rec = new Recorder({ forceCalib: settings.calib && motionOK });
  if (!motionOK) { rec.phase = 'rec'; toast('Bez pohybových senzorů: náklon jen z GPS'); }
  rec.onPause = p => { $('rec').classList.toggle('paused', p); $('pauseTxt').textContent = rec.manual ? 'Pozastaveno' : 'Automatická pauza'; $('pauseBtn').textContent = p ? 'Pokračovat' : 'Pauza'; if (navigator.vibrate) navigator.vibrate(80); };
  $('rec').classList.remove('paused'); $('pauseBtn').textContent = 'Pauza';
  window.addEventListener('devicemotion', onMotion);
  watchId = navigator.geolocation.watchPosition(onPos, err => { $('gpsTxt').textContent = err.code === 1 ? 'GPS zakázána' : 'GPS chyba'; if (err.code === 1) toast('Povol polohu: Nastavení › Soukromí › Polohové služby'); }, { enableHighAccuracy: true, maximumAge: 0, timeout: 20000 });
  await keepAwake();
  show('rec'); drawTicks();
  $('rec').classList.toggle('nogauges', !settings.showGauges); $('rec').classList.toggle('leanmap', !!settings.leanMap); bar.touch = Date.now(); barShow(true); $('cadv').classList.remove('on');
  if (plan && !settings.liveMap) { settings.liveMap = true; saveSettings(); }
  liveMapInit(true);
  if (plan) navStart(plan); else navStop();
  rec.navDest = plan ? plan.wps[plan.wps.length - 1].name : null;
  if (rec.phase === 'calib') $('calib').classList.add('on');
  tickH = setInterval(tick, 150);
  saveH = setInterval(() => DB.put(rec.ride).catch(() => {}), 15000);
}
function tick() {
  if (!rec) return;
  const cOn = rec.phase === 'calib';
  $('calib').classList.toggle('on', cOn);
  if (cOn) { $('calN').textContent = rec.calStart ? Math.max(1, Math.ceil(3 - (Date.now() - rec.calStart) / 1000)) : 3; if (!rec.calStart && Date.now() - rec.ride.start > 2500) $('calN').textContent = '…'; }
  const acc = rec.acc, pill = $('gpsPill');
  pill.className = 'pill ' + (acc <= 12 ? 'ok' : acc <= 30 ? 'mid' : '');
  $('gpsTxt').textContent = acc > 900 ? 'Hledám GPS' : 'GPS ±' + Math.round(acc) + ' m';
  const r = rec.ride;
  $('clock').textContent = fT(r.moving);
  $('spd').textContent = $('spd2').textContent = rec.paused ? 0 : Math.round(rec.v * 3.6);
  const lean = rec.paused ? 0 : clamp(rec.lean, -65, 65);
  $('needle').setAttribute('transform', `rotate(${lean * 1.3846} 120 120)`); // 65° on gauge = 90° on dial
  $('leanNow').textContent = Math.abs(Math.round(lean)) + '°';
  if (settings.leanMap && settings.liveMap) mapLean(lean);
  barTick();
  $('mL').textContent = Math.round(rec.maxL) + '°'; $('mR').textContent = Math.round(rec.maxR) + '°';
  $('leanMaxL').setAttribute('d', arc(-rec.maxL)); $('leanMaxR').setAttribute('d', arc(rec.maxR));
  const g = rec.paused ? 0 : clamp(rec.g, -1.2, 1.2), f = $('gFill'), pct = Math.abs(g) / 1.2 * 50;
  f.style.background = g >= 0 ? 'var(--green)' : 'var(--red)';
  f.style.top = g >= 0 ? (50 - pct) + '%' : '50%'; f.style.height = pct + '%';
  $('gNow').textContent = Math.abs(g).toFixed(2);
  $('gLab').textContent = g > 0.05 ? 'zrychlení' : g < -0.05 ? 'brzdění' : '–';
  $('rDist').textContent = fKm(r.dist);
  $('rAvg').textContent = r.moving > 5 ? Math.round(r.dist / r.moving * 3.6) : 0;
  $('rMax').textContent = Math.round(rec.maxV);
}
function arc(deg) {
  if (Math.abs(deg) < 0.5) return '';
  const p = a => { const t = (a * 1.3846 - 90) * D2R; return (120 + 90 * Math.cos(t)).toFixed(1) + ' ' + (120 + 90 * Math.sin(t)).toFixed(1); };
  const d = clamp(deg, -65, 65);
  return d > 0 ? `M${p(0)} A90 90 0 0 1 ${p(d)}` : `M${p(d)} A90 90 0 0 1 ${p(0)}`;
}
function drawTicks() {
  let s = '';
  for (let a = -60; a <= 60; a += 10) { const t = (a * 1.3846 - 90) * D2R, r1 = a % 30 ? 74 : 68; s += `<line x1="${120 + r1 * Math.cos(t)}" y1="${120 + r1 * Math.sin(t)}" x2="${120 + 80 * Math.cos(t)}" y2="${120 + 80 * Math.sin(t)}"/>`; }
  $('ticks').innerHTML = s;
}
/* wide lean gauge under the live map (setting "Náklon na mapě"): big number + bar filling to the side you lean, readable at a glance */
function mapLean(lean) {
  const d = clamp(lean, -60, 60), a = Math.abs(d), f = $('wlFill');
  if (!$('wlTicks').firstChild) $('wlTicks').innerHTML = [-45, -30, -15, 15, 30, 45].map(x => `<i style="left:${50 + x / 60 * 50}%"></i>`).join('');
  const c = a >= 45 ? 'var(--acc)' : a >= 30 ? '#f5c542' : 'var(--cyan)';
  $('rec').style.setProperty('--wlc', c);
  f.style.left = d < 0 ? (50 + d / 60 * 50) + '%' : '50%'; f.style.width = a / 60 * 50 + '%';
  $('wlNow').textContent = Math.round(a) + '°';
  $('wlL').classList.toggle('on', d <= -3); $('wlR').classList.toggle('on', d >= 3);
}

/* bottom bar (Pauza / STOP) slides away while riding; a touch anywhere brings it back for a few seconds */
const bar = { touch: 0, hidden: false };
function barShow(show) {
  const el = document.querySelector('#rec .rbtns');
  if (bar.hidden === !show) return;
  bar.hidden = !show;
  $('rec').classList.toggle('barhide', !show);
  if (show) el.style.marginBottom = '';
  else { const keep = parseFloat(getComputedStyle(el).paddingBottom) - 4; el.style.marginBottom = -(el.offsetHeight - keep) + 'px'; }
  setTimeout(() => { if (rec && settings.liveMap) sizeLive(); }, 380);   // the map grows into the freed space
}
function barTick() {
  const moving = !rec.paused && rec.phase === 'rec' && rec.v * 3.6 >= 12;
  barShow(!(settings.hideBar && moving && Date.now() - bar.touch > 5000));
}
$('rec').addEventListener('pointerdown', () => { bar.touch = Date.now(); if (rec) barShow(true); }, true);

async function stopRide() {
  if (!rec) return;
  clearInterval(tickH); clearInterval(saveH);
  navigator.geolocation.clearWatch(watchId);
  window.removeEventListener('devicemotion', onMotion);
  try { wake && wake.release(); } catch {} wake = null;
  saveCal();
  navStop();
  const dest = rec.navDest, r = rec.finish(); rec = null;
  if (dest) r.name = 'Jízda do ' + dest;
  $('calib').classList.remove('on');
  if (r.gps.length < 2) { await DB.del(r.id).catch(() => {}); toast('Jízda byla moc krátká, neuložena'); show('home'); renderHome(); return; }
  await DB.put(r);
  if (navigator.vibrate) navigator.vibrate([60, 60, 60]);
  openDetail(r.id);
}
document.addEventListener('visibilitychange', () => { if (rec && document.visibilityState === 'visible') { keepAwake(); toast('Záznam pokračuje'); } });

/* hold-to-stop */
{
  let h = null, t0 = 0;
  const b = $('stopBtn'), fill = $('stopFill');
  const step = () => { const k = (performance.now() - t0) / 1200; fill.style.transform = `scaleX(${Math.min(k, 1)})`; if (k >= 1) { end(); stopRide(); } else h = requestAnimationFrame(step); };
  const end = () => { cancelAnimationFrame(h); h = null; fill.style.transform = 'scaleX(0)'; };
  b.addEventListener('pointerdown', e => { e.preventDefault(); t0 = performance.now(); h = requestAnimationFrame(step); });
  ['pointerup', 'pointerleave', 'pointercancel'].forEach(ev => b.addEventListener(ev, end));
}
$('pauseBtn').onclick = () => { if (!rec) return; rec.manual = !rec.paused; rec.setPaused(!rec.paused); if (!rec.paused) rec.manual = false; };
$('startBtn').onclick = startRide;

/* ---------- detail ---------- */
let dMap = null, dLayer = null, cur = null, hoverMk = null;

function routeLayer(r, map) {
  const L_ = window.L, grp = L_.featureGroup(), g = r.gps;
  for (let i = 1; i < g.length; i++) {
    if (g[i][6] !== g[i - 1][6]) continue;
    L_.polyline([[g[i - 1][1], g[i - 1][2]], [g[i][1], g[i][2]]], { color: speedColor(g[i][4] * 3.6), weight: 5, opacity: .95, lineCap: 'round' }).addTo(grp);
  }
  const pin = (p, col, txt) => L_.circleMarker([p[1], p[2]], { radius: 7, color: '#0e1013', weight: 3, fillColor: col, fillOpacity: 1 }).bindTooltip(txt).addTo(grp);
  if (g.length) { pin(g[0], '#7bd88f', 'Start'); pin(g[g.length - 1], '#ff3b5c', 'Cíl'); }
  // record badges: each kind has its own colour and symbol
  const st = r.stats && r.stats.maxAi !== undefined ? r.stats : computeStats(r), gt = g.map(p => p[0]);
  const atS = i => { const p = g[bs(gt, r.s[i][0])]; return p; };
  const badge = (p, cls, html) => p && L_.marker([p[1], p[2]], { icon: L_.divIcon({ className: 'rb ' + cls, html, iconSize: null }), zIndexOffset: 500 }).addTo(grp);
  if (st.maxVi >= 0) badge(g[st.maxVi], 'rb-v', '⚡ ' + Math.round(st.maxV) + ' km/h');
  if (st.maxAi >= 0 && st.maxA >= 0.05) badge(atS(st.maxAi), 'rb-a', '▲ ' + st.maxA.toFixed(2) + ' g');
  if (st.maxBi >= 0 && st.maxB >= 0.05) badge(atS(st.maxBi), 'rb-b', '▼ ' + st.maxB.toFixed(2) + ' g');
  if (st.maxLi >= 0 && st.maxL >= 5) badge(atS(st.maxLi), 'rb-l', '◀ ' + Math.round(st.maxL) + '°');
  if (st.maxRi >= 0 && st.maxR >= 5) badge(atS(st.maxRi), 'rb-l', Math.round(st.maxR) + '° ▶');
  return grp;
}
// OpenStreetMap tiles, darkened with a CSS filter (.dark-tiles) to match the app
function tiles(o) { return L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', Object.assign({ maxZoom: 19, className: 'map-tiles' }, o)); }
function mapLook() { document.body.classList.toggle('darkmap', !!settings.darkMap); }
mapLook();
function makeMap(el) {
  if (!window.L) { el.innerHTML = '<p class="sub" style="padding:20px">Mapa se načte, až bude internet.</p>'; return null; }
  const m = L.map(el, { zoomControl: false, attributionControl: true });
  tiles({ attribution: '© <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a>' }).addTo(m);
  return m;
}

async function openDetail(id) {
  const r = await DB.get(id); if (!r) return;
  cur = r; show('detail');
  $('dName').textContent = r.name; $('dDate').textContent = fDate(r.start);
  const s = r.stats;
  const tile = (v, u, l, cls = '') => `<div class="tile ${cls}"><b class="num">${v}<small>${u}</small></b><span>${l}</span></div>`;
  $('dStats').innerHTML =
    tile(fKm(s.dist), 'km', 'vzdálenost') + tile(fT(s.moving), '', 'čas jízdy') +
    tile(Math.round(s.maxV), 'km/h', 'max rychlost') + tile(Math.round(s.avgV), 'km/h', 'průměr v pohybu') +
    `<div class="tile wide"><div class="leanLR"><div><b class="num" style="color:var(--cyan)">${Math.round(s.maxL)}°</b><span>max náklon vlevo</span></div><svg width="64" height="44" viewBox="0 0 64 44"><path d="M32 40 L${32 - 26 * Math.sin(s.maxL * D2R)} ${40 - 34 * Math.cos(s.maxL * D2R)}M32 40 L${32 + 26 * Math.sin(s.maxR * D2R)} ${40 - 34 * Math.cos(s.maxR * D2R)}" stroke="#2fd3c7" stroke-width="4" stroke-linecap="round"/><line x1="32" y1="40" x2="32" y2="6" stroke="#ffffff33" stroke-width="2" stroke-dasharray="3 3"/></svg><div style="text-align:right"><b class="num" style="color:var(--cyan)">${Math.round(s.maxR)}°</b><span>max náklon vpravo</span></div></div></div>` +
    tile(s.maxA.toFixed(2), 'g', 'max zrychlení') + tile(s.maxB.toFixed(2), 'g', 'max brzdění') +
    tile(s.t100 ? s.t100.toFixed(1) : '–', s.t100 ? 's' : '', '0–100 km/h') + tile(fT(s.total), '', 'celkový čas vč. pauz') +
    (s.altMax !== null ? tile('↑' + Math.round(s.gain), 'm', `stoupání · ${Math.round(s.altMin)}–${Math.round(s.altMax)} m n. m.`, 'wide') : '');
  const tot = s.hist.reduce((a, b) => a + b, 0) || 1, lab = ['0–10°', '10–20°', '20–30°', '30–40°', '40°+'];
  $('hist').innerHTML = s.hist.map((x, i) => `<div class="hr"><span>${lab[i]}</span><div class="bar"><i style="width:${(x / tot * 100).toFixed(1)}%"></i></div><span class="num">${Math.round(x / tot * 100)} % · ${fT(x)}</span></div>`).join('');
  requestAnimationFrame(() => {
    if (!dMap) dMap = makeMap($('dMap'));
    if (dMap) {
      dMap.invalidateSize();
      if (dLayer) dLayer.remove();
      dLayer = routeLayer(r, dMap);
      if (r.gps.length) dMap.fitBounds(dLayer.getBounds(), { padding: [24, 24] });
      dLayer.addTo(dMap);
      if (hoverMk) hoverMk.remove();
      hoverMk = null;
    }
    const tl = timeline(r), xs = tl.sx;
    const at = i => { const p = posAt(r, tl, tl.sx[i]); if (dMap && p) { if (!hoverMk) hoverMk = L.circleMarker(p, { radius: 8, color: '#fff', weight: 3, fillColor: '#ff5a1f', fillOpacity: 1 }).addTo(dMap); hoverMk.setLatLng(p); } };
    chart($('cSpd'), xs, r.s.map(x => x[1]), { col: '#ff5a1f', unit: 'km/h', fmt: v => Math.round(v), min: 0, onPick: at });
    chart($('cLean'), xs, r.s.map(x => x[2]), { col: '#2fd3c7', unit: '°', fmt: v => { const n = Math.round(v); return (n < 0 ? 'L ' : n > 0 ? 'P ' : '') + Math.abs(n); }, sym: true, idle: (a, b) => `vlevo max <b>${Math.round(-b)}°</b> · vpravo max <b>${Math.round(a)}°</b> · nahoře vpravo`, onPick: at });
    chart($('cG'), xs, r.s.map(x => x[3]), { col: '#7bd88f', neg: '#ff3b5c', unit: 'g', fmt: v => v.toFixed(2), sym: true, idle: (a, b) => `zrychlení <b>${a.toFixed(2)} g</b> · brzdění <b>${(-b).toFixed(2)} g</b>`, onPick: at });
    const ga = r.gps.filter(p => p[3] != null);
    if (ga.length > 1) chart($('cAlt'), ga.map(p => tl.map(p[0])), ga.map(p => p[3]), { col: '#c7ccd3', unit: 'm', fmt: v => Math.round(v) });
    else $('cAlt').innerHTML = '<div class="lab">Bez údajů o výšce</div>';
  });
}

/* replay timeline: real time with pauses/gaps squeezed out */
// Rides recorded before v12 could have a stuck g offset (gravity leaking in after the phone moved).
// Where the sensor g disagrees with the GPS speed change for 20 s or more, use the GPS value there.
function repairG(r) {
  const g = r.gps, S = r.s; if (g.length < 5 || S.length < 10) return false;
  const gt = g.map(p => p[0]);
  const gpsG = S.map(p => { const i = bs(gt, p[0]), a = Math.max(0, i - 1), b = Math.min(g.length - 1, i + 2), dt = (g[b][0] - g[a][0]) / 1000;
    return dt > 0 && dt < 10 && g[a][6] === g[b][6] ? (g[b][4] - g[a][4]) / dt / G : 0; });
  const bad = new Uint8Array(S.length); let changed = false;
  for (let i = 0, j = 0; i < S.length; i++) {
    while (S[i][0] - S[j][0] > 20000) j++;
    const d = []; for (let k = j; k <= i; k++) d.push(S[k][3] - gpsG[k]);
    d.sort((x, y) => x - y);
    if (i - j >= 50 && Math.abs(d[d.length >> 1]) > 0.3) for (let k = j; k <= i; k++) bad[k] = 1;
  }
  for (let i = 0; i < S.length; i++) if (bad[i]) { S[i][3] = Math.round(gpsG[i] * 100) / 100; changed = true; }
  return changed;
}
function timeline(r) {
  const ts = [...r.gps.map(p => p[0]), ...r.s.map(p => p[0])].sort((a, b) => a - b);
  const K = [], V = []; let acc = 0, prev = null;
  for (const t of ts) { if (prev !== null) acc += Math.min(t - prev, 3000); K.push(t); V.push(acc); prev = t; }
  const map = t => { let lo = 0, hi = K.length - 1; if (!K.length) return 0; if (t <= K[0]) return 0; if (t >= K[hi]) return V[hi]; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (K[m] <= t) lo = m; else hi = m; } return V[lo] + (t - K[lo]); };
  return { map, len: acc, sx: r.s.map(p => map(p[0])), gx: r.gps.map(p => map(p[0])) };
}
function bs(arr, x) { let lo = 0, hi = arr.length - 1; if (x <= arr[0]) return 0; if (x >= arr[hi]) return hi; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (arr[m] <= x) lo = m; else hi = m; } return lo; }
function posAt(r, tl, x) {
  const g = r.gps; if (!g.length) return null;
  const i = bs(tl.gx, x), j = Math.min(i + 1, g.length - 1), span = tl.gx[j] - tl.gx[i];
  const k = span > 0 ? clamp((x - tl.gx[i]) / span, 0, 1) : 0;
  return [g[i][1] + (g[j][1] - g[i][1]) * k, g[i][2] + (g[j][2] - g[i][2]) * k];
}

/* ---------- charts ---------- */
function chart(box, xs, ys, o) {
  box.innerHTML = '<canvas></canvas><div class="lab"></div>';
  const cv = box.firstChild, lab = box.lastChild;
  if (ys.length < 2) { lab.textContent = 'Málo dat'; return; }
  let mn = o.min ?? Math.min(...ys), mx = Math.max(...ys);
  if (o.sym) { const m = Math.max(Math.abs(mn), Math.abs(mx), 0.01); mn = -m; mx = m; }
  if (mx - mn < 1e-6) mx = mn + 1;
  const x0 = xs[0], x1 = xs[xs.length - 1] || 1;
  const idle = o.idle ? o.idle(Math.max(...ys), Math.min(...ys)) : `max <b>${o.fmt(Math.max(...ys))}</b> ${o.unit}`;
  let pick = -1;
  if (o.reg) o.reg.push({ setX: X => { pick = X == null ? -1 : bs(xs, X); draw(); lab.innerHTML = pick < 0 ? idle : `<b>${o.fmt(ys[pick])}</b> ${o.unit}`; } });
  const draw = () => {
    const W = box.clientWidth, H = box.clientHeight, dpr = devicePixelRatio || 1;
    cv.width = W * dpr; cv.height = H * dpr;
    const c = cv.getContext('2d'); c.scale(dpr, dpr);
    const pt = 34, pb = 22, px = X => 10 + (X - x0) / (x1 - x0 || 1) * (W - 20), py = Y => pt + (1 - (Y - mn) / (mx - mn)) * (H - pt - pb);
    c.strokeStyle = '#ffffff14'; c.lineWidth = 1; c.fillStyle = '#9aa1ab'; c.font = '11px Barlow';
    for (let k = 0; k <= 2; k++) { const Y = mn + (mx - mn) * k / 2, yy = py(Y); c.beginPath(); c.moveTo(10, yy); c.lineTo(W - 10, yy); c.stroke(); c.fillText(o.fmt(Y), W - 44, yy - 3); }
    const mins = (x1 - x0) / 60000, stepM = mins > 120 ? 30 : mins > 40 ? 10 : mins > 12 ? 5 : 1;
    for (let m = 0; m <= mins; m += stepM) c.fillText(m + ' min', px(x0 + m * 60000) + 2, H - 6);
    const step = Math.max(1, Math.floor(ys.length / (W * 1.5)));
    const path = () => { c.beginPath(); for (let i = 0; i < ys.length; i += step) { const X = px(xs[i]), Y = py(ys[i]); i ? c.lineTo(X, Y) : c.moveTo(X, Y); } };
    const base = py(o.sym ? 0 : mn);
    const fillWith = (col, clipTop) => { c.save(); c.beginPath(); clipTop ? c.rect(0, 0, W, base) : c.rect(0, base, W, H); c.clip(); path(); c.lineTo(px(xs[ys.length - 1]), base); c.lineTo(px(xs[0]), base); c.closePath(); c.fillStyle = col + '33'; c.fill(); path(); c.strokeStyle = col; c.lineWidth = 2; c.stroke(); c.restore(); };
    fillWith(o.col, true); fillWith(o.neg || o.col, false);
    if (pick >= 0) { const X = px(xs[pick]); c.strokeStyle = '#fff'; c.beginPath(); c.moveTo(X, pt - 6); c.lineTo(X, H - pb); c.stroke(); c.fillStyle = '#fff'; c.beginPath(); c.arc(X, py(ys[pick]), 4, 0, 7); c.fill(); }
  };
  lab.innerHTML = idle;
  const ro = new ResizeObserver(draw); ro.observe(box);
  const move = e => {
    const rc = box.getBoundingClientRect(), X = x0 + clamp((e.clientX - rc.left - 10) / (rc.width - 20), 0, 1) * (x1 - x0);
    pick = bs(xs, X); draw();
    lab.innerHTML = `<b>${o.fmt(ys[pick])}</b> ${o.unit} · ${fT((xs[pick] - x0) / 1000)}`;
    o.onPick && o.onPick(pick, xs[pick]);
  };
  box.onpointermove = move; box.onpointerdown = move;
  if (!o.keep) box.onpointerleave = () => { pick = -1; draw(); lab.innerHTML = idle; };
}


/* ---------- analysis: charts and map linked by one cursor ---------- */
let aMap = null, aLayer = null, aMk = null, aSel = null;
function openAnalysis() {
  const r = cur; if (!r || r.s.length < 2) return;
  show('anal'); $('aName').textContent = r.name;
  const tl = timeline(r), reg = [];
  const cum = [0]; for (let k = 1; k < r.gps.length; k++) cum.push(cum[k - 1] + (r.gps[k][6] === r.gps[k - 1][6] ? hav(r.gps[k - 1][1], r.gps[k - 1][2], r.gps[k][1], r.gps[k][2]) : 0));
  const sel = (X, from) => {
    reg.forEach(c => c !== from && c.setX(X));
    const i = bs(tl.sx, X), s = r.s[i], gi = bs(tl.gx, X), g = r.gps[gi];
    const cell = (v, l, col) => `<div><b class="num"${col ? ` style="color:${col}"` : ''}>${v}</b><span>${l}</span></div>`;
    $('aRead').innerHTML = cell(fT(X / 1000), 'čas') + cell(fKm(cum[gi] || 0), 'km') + cell(Math.round(s[1]), 'km/h', speedColor(s[1])) +
      cell((s[2] < -1 ? 'L ' : s[2] > 1 ? 'P ' : '') + Math.abs(Math.round(s[2])) + '°', 'náklon', 'var(--cyan)') +
      cell(Math.abs(s[3]).toFixed(2), s[3] < -0.05 ? 'brzdění g' : s[3] > 0.05 ? 'zrychl. g' : 'g', s[3] < -0.05 ? 'var(--red)' : s[3] > 0.05 ? 'var(--green)' : '') +
      cell(g && g[3] != null ? Math.round(g[3]) : '–', 'm n. m.');
    const p = posAt(r, tl, X);
    if (aMap && p) { aMk.setLatLng(p).addTo(aMap); if (aMap.getZoom() < 15) aMap.setView(p, 15, { animate: false }); else aMap.panTo(p, { animate: false }); }
  };
  aSel = sel;
  const xs = tl.sx, pick = (i, X) => sel(X, null);
  const mk = (id, ys, o, xx) => { const before = reg.length; chart($(id), xx || xs, ys, Object.assign({ reg, keep: true, onPick: (i, X) => sel(X, reg[before]) }, o)); };
  mk('aSpd', r.s.map(x => x[1]), { col: '#ff5a1f', unit: 'km/h', fmt: v => Math.round(v), min: 0 });
  mk('aLean', r.s.map(x => x[2]), { col: '#2fd3c7', unit: '°', fmt: v => { const n = Math.round(v); return (n < 0 ? 'L ' : n > 0 ? 'P ' : '') + Math.abs(n); }, sym: true });
  mk('aG', r.s.map(x => x[3]), { col: '#7bd88f', neg: '#ff3b5c', unit: 'g', fmt: v => v.toFixed(2), sym: true });
  const ga = r.gps.filter(p => p[3] != null);
  if (ga.length > 1) mk('aAlt', ga.map(p => p[3]), { col: '#c7ccd3', unit: 'm', fmt: v => Math.round(v) }, ga.map(p => tl.map(p[0])));
  requestAnimationFrame(() => {
    if (!aMap) {
      aMap = makeMap($('aMap'));
      if (aMap) {
        aMk = L.circleMarker([0, 0], { radius: 9, color: '#fff', weight: 3, fillColor: '#ff5a1f', fillOpacity: 1 });
        aMap.on('click', e => {     // tap the route: jump the charts there
          const g = cur.gps; let bi = 0, bd = Infinity;
          for (let k = 0; k < g.length; k++) { const d = (g[k][1] - e.latlng.lat) ** 2 + ((g[k][2] - e.latlng.lng) * 0.65) ** 2; if (d < bd) { bd = d; bi = k; } }
          aSel && aSel(timeline(cur).gx[bi], null);
        });
      }
    }
    if (aMap) {
      aMap.invalidateSize();
      if (aLayer) aLayer.remove();
      aLayer = routeLayer(r, aMap);
      aMap.fitBounds(aLayer.getBounds(), { padding: [20, 20] });
      aLayer.addTo(aMap);
      aMk.remove();
    }
    $('aRead').innerHTML = '<p class="sub" style="grid-column:1/-1;margin:4px 0;text-align:center">Jeď prstem po grafu, nebo klepni na trasu v mapě</p>';
  });
}
$('anaBtn').onclick = openAnalysis;
$('aBack').onclick = () => show('detail');

/* ---------- replay ---------- */
let rMap = null, rRoute = null, rDone = null, rMk = null, play = { x: 0, on: false, sp: 20, follow: true, last: 0, tl: null, r: null };
function openReplay() {
  const r = cur; if (!r || r.gps.length < 2) return;
  show('replay'); $('rName').textContent = r.name;
  play = Object.assign(play, { x: 0, on: false, tl: timeline(r), r });
  requestAnimationFrame(() => {
    if (!rMap) rMap = makeMap($('rMap'));
    if (rMap) {
      rMap.invalidateSize();
      [rRoute, rDone, rMk].forEach(l => l && l.remove());
      const segs = {}; r.gps.forEach(q => (segs[q[6]] = segs[q[6]] || []).push([q[1], q[2]]));
      rRoute = L.polyline(Object.values(segs), { color: '#c7ccd3', opacity: .45, weight: 5 });
      rMap.fitBounds(rRoute.getBounds(), { padding: [30, 30] });
      rRoute.addTo(rMap);
      rDone = L.polyline([[r.gps[0][1], r.gps[0][2]]], { color: '#ff5a1f', weight: 6 }).addTo(rMap);
      rMk = L.circleMarker([r.gps[0][1], r.gps[0][2]], { radius: 10, color: '#fff', weight: 4, fillColor: '#ff5a1f', fillOpacity: 1 }).addTo(rMap);
    }
    updReplay();
  });
}
function updReplay() {
  const { r, tl, x } = play;
  const i = r.s.length ? bs(tl.sx, x) : -1, s = i >= 0 ? r.s[i] : [0, 0, 0, 0];
  $('pS').textContent = Math.round(s[1]);
  $('pL').textContent = (s[2] < -1 ? 'L ' : s[2] > 1 ? 'P ' : '') + Math.abs(Math.round(s[2])) + '°';
  $('pG').textContent = s[3].toFixed(2); $('pG').style.color = s[3] < -0.05 ? 'var(--red)' : s[3] > 0.05 ? 'var(--green)' : '';
  const gi = bs(tl.gx, x);
  let d = 0; for (let k = 1; k <= gi; k++) if (r.gps[k][6] === r.gps[k - 1][6]) d += hav(r.gps[k - 1][1], r.gps[k - 1][2], r.gps[k][1], r.gps[k][2]);
  $('pD').textContent = fKm(d);
  $('rClock').textContent = fT(x / 1000) + ' / ' + fT(tl.len / 1000);
  $('pRange').value = Math.round(x / (tl.len || 1) * 1000);
  const p = posAt(r, tl, x);
  if (rMap && p) {
    rMk.setLatLng(p);
    rDone.setLatLngs([...r.gps.slice(0, gi + 1).map(q => [q[1], q[2]]), p]);
    if (play.follow) rMap.panTo(p, { animate: false });
  }
}
function loop(ts) {
  if (!play.on) return;
  const dt = play.last ? ts - play.last : 0; play.last = ts;
  play.x = Math.min(play.x + dt * play.sp, play.tl.len);
  updReplay();
  if (play.x >= play.tl.len) { play.on = false; $('pPlay').textContent = '▶'; return; }
  requestAnimationFrame(loop);
}
$('pPlay').onclick = () => { play.on = !play.on; $('pPlay').textContent = play.on ? '❚❚' : '▶'; if (play.on) { if (play.x >= play.tl.len) play.x = 0; if (play.follow && rMap) rMap.setZoom(Math.max(rMap.getZoom(), 15)); play.last = 0; requestAnimationFrame(loop); } };
$('pRange').oninput = e => { play.x = e.target.value / 1000 * play.tl.len; updReplay(); };
$('pSpeed').onclick = e => { const b = e.target.closest('button'); if (!b) return; play.sp = +b.dataset.x; $('pSpeed').querySelectorAll('button').forEach(x => x.classList.toggle('on', x === b)); };
$('pFollow').onclick = () => { play.follow = !play.follow; $('pFollow').classList.toggle('on', play.follow); $('pFollow').style.background = play.follow ? '' : 'transparent'; };
$('rBack').onclick = () => { play.on = false; $('pPlay').textContent = '▶'; show('detail'); };
$('playBtn').onclick = openReplay;
$('backBtn').onclick = () => { show('home'); renderHome(); };

/* ---------- sheets: rename, delete, settings ---------- */
function sheet(html, bind) { $('sheetIn').innerHTML = html; $('sheet').classList.add('on'); bind && bind(); }
const closeSheet = () => $('sheet').classList.remove('on');
$('sheet').onclick = e => { if (e.target.id === 'sheet') closeSheet(); };
$('renBtn').onclick = () => sheet(`<h2 style="margin-top:0">Název jízdy</h2><input type="text" id="nm" maxlength="60"><div class="btns"><button id="nmOk" style="background:var(--acc);color:#140a05">Uložit</button><button id="nmNo">Zrušit</button></div>`, () => {
  $('nm').value = cur.name; $('nm').focus();
  $('nmOk').onclick = async () => { cur.name = $('nm').value.trim() || cur.name; await DB.put(cur); $('dName').textContent = cur.name; closeSheet(); };
  $('nmNo').onclick = closeSheet;
});
$('delBtn').onclick = () => sheet(`<h2 style="margin-top:0">Smazat jízdu?</h2><p>„${esc(cur.name)}“ zmizí natrvalo.</p><div class="btns"><button id="dOk" style="background:var(--red);color:#fff">Smazat</button><button id="dNo">Nechat</button></div>`, () => {
  $('dOk').onclick = async () => { await DB.del(cur.id); closeSheet(); show('home'); renderHome(); toast('Jízda smazána'); };
  $('dNo').onclick = closeSheet;
});
$('setBtn').onclick = () => sheet(`<h2 style="margin-top:0">Nastavení</h2>
  <label>Automatická pauza při zastavení<input type="checkbox" class="sw" id="sAP"></label>
  <label>Pauza pod<span class="row"><button class="icon" data-k="pauseKmh" data-d="-1">−</button><b class="num" id="vP" style="width:56px;text-align:center"></b><button class="icon" data-k="pauseKmh" data-d="1">+</button></span></label>
  <label>Kalibrace náklonu při každém startu<input type="checkbox" class="sw" id="sCal"></label>
  <label>Náklon a g na obrazovce jízdy<input type="checkbox" class="sw" id="sGa"></label>
  <label>Aktuální náklon pod mapou (velký ukazatel a úhel)<input type="checkbox" class="sw" id="sLm"></label>
  <label>Schovat Pauza a STOP za jízdy (ukáže je dotek displeje)<input type="checkbox" class="sw" id="sHb"></label>
  <label>Tmavá mapa<input type="checkbox" class="sw" id="sDm"></label>
  <label>Experimentální: rychlost do zatáček (v navigaci)<input type="checkbox" class="sw" id="sCv"></label>
  <label>Styl doporučení<span class="seg row" id="sCvS"><button data-g="0.25">Opatrně</button><button data-g="0.32">Klidně</button><button data-g="0.42">Svižně</button></span></label>
  <p>Doporučená rychlost se počítá jen z tvaru silnice v mapě. Nezná povrch, počasí, provoz ani značky, je to jen orientační pomůcka. Vždy jeď podle situace a předpisů.</p>
  <p>Náklon se počítá z gyroskopu a rychlosti. Směr jízdy a stranu otáčení se aplikace naučí sama během prvních zatáček; po přesunutí držáku zresetuj senzory.</p>
  <h2>Testování</h2>
  <p>Aplikace se aktualizuje sama. Kamarádům pošli odkaz na pozvánku, najdou tam návod pro iPhone i Android.</p>
  <div class="btns"><button id="sInv">Pozvat kamaráda k testování</button><button id="sFb">Poslat zpětnou vazbu</button><button id="sNew">Co je nového</button></div>
  <div class="btns"><button id="sReset">Resetovat kalibraci senzorů</button><button id="sDemo">Přidat ukázkovou jízdu</button><button id="sExp">Zálohovat všechny jízdy</button><label style="border:0;padding:0;display:block"><span class="sub">Obnovit ze zálohy</span><input type="file" id="sImp" accept=".json,application/json" style="margin-top:6px;color:var(--dim)"></label><button id="sOk" style="background:var(--acc);color:#140a05">Hotovo</button></div>`, () => {
  $('sAP').checked = settings.autoPause; $('sCal').checked = settings.calib;
  const upd = () => { $('vP').textContent = settings.pauseKmh + ' km/h'; };
  upd();
  $('sheetIn').querySelectorAll('[data-k]').forEach(b => b.onclick = e => { e.preventDefault(); settings.pauseKmh = clamp(settings.pauseKmh + +b.dataset.d, 1, 15); settings.resumeKmh = settings.pauseKmh * 2; upd(); saveSettings(); });
  $('sAP').onchange = e => { settings.autoPause = e.target.checked; saveSettings(); };
  $('sCal').onchange = e => { settings.calib = e.target.checked; saveSettings(); };
  $('sDm').checked = settings.darkMap; $('sDm').onchange = e => { settings.darkMap = e.target.checked; saveSettings(); mapLook(); };
  $('sGa').checked = settings.showGauges; $('sGa').onchange = e => { settings.showGauges = e.target.checked; saveSettings(); };
  $('sLm').checked = !!settings.leanMap; $('sLm').onchange = e => { settings.leanMap = e.target.checked; saveSettings(); $('rec').classList.toggle('leanmap', settings.leanMap); };
  $('sHb').checked = !!settings.hideBar; $('sHb').onchange = e => { settings.hideBar = e.target.checked; saveSettings(); };
  $('sCv').checked = settings.curveAdv; $('sCv').onchange = e => { settings.curveAdv = e.target.checked; saveSettings(); };
  const segUpd = () => $('sCvS').querySelectorAll('button').forEach(b => b.classList.toggle('on', +b.dataset.g === settings.curveG));
  segUpd(); $('sCvS').onclick = e => { const b = e.target.closest('button'); if (!b) return; e.preventDefault(); settings.curveG = +b.dataset.g; saveSettings(); segUpd(); };
  $('sReset').onclick = () => { cal = defaultCal(); saveCal(); toast('Kalibrace smazána'); };
  $('sDemo').onclick = () => { closeSheet(); makeDemo(); };
  $('sExp').onclick = async () => download('motoride-zaloha.json', JSON.stringify(await DB.all()), 'application/json');
  $('sImp').onchange = async e => { try { const arr = JSON.parse(await e.target.files[0].text()); for (const r of arr) if (r.id && r.gps) await DB.put(r); toast('Obnoveno ' + arr.length + ' jízd'); closeSheet(); renderHome(); } catch { toast('Soubor nejde načíst'); } };
  $('sOk').onclick = closeSheet;
  $('sInv').onclick = () => shareText('Zkus moji appku na motorku', 'Ahoj, dělám appku na záznam jízdy na motorce. Nainstaluj si ji odsud a dej vědět, co ti nefunguje:', INVITE_URL);
  $('sFb').onclick = feedback;
  $('sNew').onclick = () => whatsNew(0);
});

/* ---------- testers: invite, feedback, what's new, update check ---------- */
const FEEDBACK_MAIL = 'betatesterucet@gmail.com';
const INVITE_URL = new URL('pozvanka.html', location.href).href;
// Newest first. Add a line for each release so testers see what changed.
const CHANGES = {
  18: ['Aplikace se teď jmenuje MotoRide'],
  17: ['Tlačítka Pauza a STOP se za jízdy schovají, dotkni se displeje a vrátí se', 'Velký ukazatel aktuálního náklonu pod mapou (zapni v Nastavení)'],
  16: ['Zpětná vazba se posílá rovnou e-mailem'],
  15: ['Aplikace pro Android ke stažení (APK)', 'Pozvánka pro testery a návod k instalaci na iPhone i Android', 'Zpětná vazba přímo z aplikace (Nastavení › Testování)', 'Upozornění na novou verzi a přehled novinek'],
  14: ['Příjezd do cíle s dotazem na ukončení jízdy', 'Rekordy jízdy (max. rychlost, náklon, g) na mapě'],
  13: ['Navigace: start nad mapou, volby trasy dole'],
  12: ['Světlá mapa jako výchozí, tmavá v nastavení', 'Zoom podle rychlosti', 'Oprava zaseknutého přetížení'],
};
function shareText(title, text, url) {
  if (CAP?.Share) { CAP.Share.share({ title, text, url, dialogTitle: title }).catch(() => {}); return; }
  if (navigator.share) { navigator.share({ title, text, url }).catch(() => {}); return; }
  const all = text + (url ? ' ' + url : '');
  (navigator.clipboard ? navigator.clipboard.writeText(all) : Promise.reject()).then(() => toast('Zkopírováno, vlož do zprávy'), () => prompt('Zkopíruj a pošli:', all));
}
function deviceInfo() {
  const ua = navigator.userAgent, ios = /iPhone|iPad|iPod/.exec(ua), and = /Android [\d.]+/.exec(ua);
  const osv = ios ? 'iOS ' + ((/OS (\d+[_\d]*)/.exec(ua) || [, '?'])[1]).replace(/_/g, '.') : and ? and[0] : navigator.platform;
  const inst = CAP ? 'Android aplikace' : matchMedia('(display-mode: standalone)').matches || navigator.standalone ? 'z plochy' : 'v prohlížeči';
  return `MotoRide verze ${VERSION}, ${osv}, ${inst}, displej ${screen.width}×${screen.height}`;
}
function feedback() {
  sheet(`<h2 style="margin-top:0">Zpětná vazba</h2>
  <p>Co nefungovalo, co chybí nebo co se ti líbí? Zpráva se otevře v e-mailu, stačí ji odeslat.</p>
  <textarea id="fbT" rows="6" style="width:100%;font:inherit;color:var(--ink);background:var(--panel2);border:1px solid var(--line);border-radius:14px;padding:12px;-webkit-user-select:text;user-select:text" placeholder="Např. na dálnici ukazoval náklon 20° na rovince…"></textarea>
  <p class="sub">Přiloží se: ${esc(deviceInfo())}</p>
  <div class="btns"><button id="fbOk" style="background:var(--acc);color:#140a05">Odeslat e-mailem</button><button id="fbAlt">Poslat jinak (WhatsApp, SMS…)</button><button id="fbNo">Zrušit</button></div>`, () => {
    $('fbNo').onclick = closeSheet;
    const msg = () => { const t = $('fbT').value.trim(); if (!t) toast('Napiš pár slov'); return t && t + '\n\n(' + deviceInfo() + ')'; };
    $('fbOk').onclick = () => { const m = msg(); if (!m) return; location.href = 'mailto:' + FEEDBACK_MAIL + '?subject=' + encodeURIComponent('MotoRide: zpětná vazba (verze ' + VERSION + ')') + '&body=' + encodeURIComponent(m); closeSheet(); };
    $('fbAlt').onclick = () => { const m = msg(); if (!m) return; shareText('MotoRide: zpětná vazba', m); closeSheet(); };
  });
}
function whatsNew(since) {
  const vs = Object.keys(CHANGES).map(Number).filter(v => v > since).sort((a, b) => b - a);
  if (!vs.length) return;
  sheet(`<h2 style="margin-top:0">Co je nového</h2>` + vs.map(v => `<p><b>Verze ${v}</b></p><ul style="margin:0 0 8px;padding-left:20px;color:var(--dim)">${CHANGES[v].map(c => `<li>${esc(c)}</li>`).join('')}</ul>`).join('') +
    `<div class="btns"><button id="wnOk" style="background:var(--acc);color:#140a05">Super</button></div>`, () => { $('wnOk').onclick = closeSheet; });
}
function seenVersion() {
  const last = +localStorage.getItem('moto-seen-ver') || 0;
  localStorage.setItem('moto-seen-ver', VERSION);
  if (last && last < VERSION) whatsNew(last);    // not on the very first launch
}
// An app left open on the home screen can live for days: when it comes back to the front, ask the server for the current version.
let updChecked = 0;
async function checkUpdate() {
  if (rec || Date.now() - updChecked < 10 * 60e3 || location.protocol !== 'https:') return;
  updChecked = Date.now();
  try {
    const v = (await (await fetch('version.json', { cache: 'no-store' })).json()).version;
    if (v > VERSION && !rec) sheet(`<h2 style="margin-top:0">Nová verze ${v}</h2><p>Je připravená aktualizace. Načtení trvá pár vteřin, uložené jízdy zůstanou.</p>
      <div class="btns"><button id="upOk" style="background:var(--acc);color:#140a05">Aktualizovat</button><button id="upNo">Později</button></div>`, () => {
        $('upNo').onclick = closeSheet;
        $('upOk').onclick = async () => { try { const r = await navigator.serviceWorker?.getRegistration(); await r?.update(); } catch {} location.reload(); };
      });
  } catch {}
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') checkUpdate(); });

// Inside the Android app (Capacitor shell) the WebView can't download or share files itself: use the native plugins.
const CAP = window.Capacitor?.isNativePlatform?.() ? window.Capacitor.Plugins : null;
async function download(name, text, type) {
  if (CAP?.Filesystem && CAP?.Share) {
    try { const { uri } = await CAP.Filesystem.writeFile({ path: name, data: text, directory: 'CACHE', encoding: 'utf8' }); await CAP.Share.share({ title: name, files: [uri] }); }
    catch (e) { if (!/cancel/i.test(e?.message || '')) toast('Soubor nejde uložit'); }
    return;
  }
  const blob = new Blob([text], { type });
  const f = new File([blob], name, { type });
  if (navigator.canShare && navigator.canShare({ files: [f] })) { navigator.share({ files: [f], title: name }).catch(() => {}); return; }
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = name; document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 4000);
}
$('gpxBtn').onclick = () => {
  const r = cur, segs = {};
  r.gps.forEach(p => (segs[p[6]] = segs[p[6]] || []).push(p));
  const x = `<?xml version="1.0" encoding="UTF-8"?>\n<gpx version="1.1" creator="MotoRide" xmlns="http://www.topografix.com/GPX/1/1"><trk><name>${esc(r.name)}</name>` +
    Object.values(segs).map(sg => '<trkseg>' + sg.map(p => `<trkpt lat="${p[1]}" lon="${p[2]}">${p[3] != null ? `<ele>${p[3]}</ele>` : ''}<time>${new Date(p[0]).toISOString()}</time></trkpt>`).join('') + '</trkseg>').join('') + '</trk></gpx>';
  download((r.name || 'jizda').replace(/[^\w\-]+/g, '_') + '.gpx', x, 'application/gpx+xml');
};
$('jsonBtn').onclick = () => download((cur.name || 'jizda').replace(/[^\w\-]+/g, '_') + '.json', JSON.stringify(cur), 'application/json');

/* ---------- demo ride (simulated sensors through the real pipeline) ---------- */
function simulateRide(seed = 7) {
  let rnd = seed; const rand = () => (rnd = (rnd * 16807) % 2147483647) / 2147483647 - 0.5;
  const t0 = Date.now() - 40 * 60000, lat0 = 49.7385, lon0 = 13.3736;
  let t = t0; const fake = { now: () => t };
  const R = new Recorder({ now: fake.now, cal: defaultCal(), forceCalib: true });
  // script: [seconds, target km/h, curvature 1/m (+ = right)]
  const plan = [[6, 0, 0], [12, 50, 0], [25, 50, 0.004], [20, 70, 0], [10, 70, -0.012], [18, 90, 0], [8, 60, 0.02], [8, 60, -0.022], [20, 100, 0], [6, 40, 0.04], [14, 85, 0], [9, 70, 0.016], [9, 70, -0.017], [12, 110, 0], [8, 55, 0.03], [10, 90, 0], [14, 0, 0], [25, 0, 0],
    [8, 0, 0], [11, 105, 0], [30, 120, 0], [10, 80, -0.012], [10, 80, 0.013], [15, 95, 0], [7, 45, -0.045], [7, 45, 0.045], [20, 90, 0.003], [12, 75, -0.014], [12, 75, 0.014], [22, 100, 0], [8, 50, 0.028], [25, 60, 0], [10, 30, -0.03], [15, 0, 0], [4, 0, 0]];
  let truth = 0, x = 0, y = 0, th = 0.6, v = 0, k = 0, phi = 0, alt = 340, nextGps = t0 + 1000;
  const dt = 0.02;
  for (const [dur, vt, kt] of plan) {
    for (let s = 0; s < dur; s += dt) {
      t += dt * 1000;
      const vT = vt / 3.6, dv = clamp(vT - v, -6.5 * dt, 3.8 * dt), a = dv / dt * (Math.abs(vT - v) > 0.2 ? 1 : 0.3);
      v = Math.max(0, v + dv);
      k += (kt - k) * Math.min(1, dt / 0.8);
      if (v > 1) k = clamp(k, -0.85 * G / (v * v), 0.85 * G / (v * v));   // a rider doesn't lean past ~40°
      const w = v * k, phiN = Math.atan(v * v * k / G), roll = (phiN - phi) / dt; phi = phiN; truth = Math.max(truth, Math.abs(phi) * R2D);
      th += w * dt; x += Math.sin(th) * v * dt; y += Math.cos(th) * v * dt; alt += Math.sin(x / 300) * v * dt * 0.03;
      const vib = 0.6 + v * 0.02;
      // phone portrait in a handlebar mount facing the rider: device y = bike up, -z = forward (Android axis convention)
      R.onImu(t, [rand() * vib, G / Math.cos(phi) + rand() * vib, -a + rand() * vib], [(-w * Math.sin(phi)) * R2D + rand() * 2, (-w * Math.cos(phi)) * R2D + rand() * 2, -roll * R2D * 0.3 + rand() * 2]);
      if (t >= nextGps) {
        nextGps += 1000;
        const lat = lat0 + y / 111320 + rand() * 0.00002, lon = lon0 + x / (111320 * Math.cos(lat0 * D2R)) + rand() * 0.00002;
        R.onGps(t, lat, lon, alt + rand() * 2, Math.max(0, v + rand() * 0.3), v > 1 ? ((th * R2D) % 360 + 360) % 360 : -1, 4 + Math.abs(rand()) * 4);
      }
    }
  }
  const r = R.finish(); r.name = 'Ukázková jízda'; r.demo = true; r.start = t0; r.truthLean = truth;
  return r;
}
async function makeDemo() {
  const r = simulateRide();
  await DB.put(r); toast('Ukázková jízda přidána');
  renderHome(); openDetail(r.id);
}
window.__moto = { simulateRide, computeStats, Recorder, rec: () => rec, live };

/* ---------- navigation: Photon (search) + Valhalla motorcycle routing, both free OSM services ---------- */
const VALHALLA = 'https://valhalla1.openstreetmap.de/route';
const PHOTON = 'https://photon.komoot.io/api/';
const planS = { wps: [], me: null, route: null, pMap: null, pLayer: null, pMk: null, seq: 0 };

function decodePoly6(str) {
  let i = 0, lat = 0, lon = 0; const out = [];
  while (i < str.length) {
    for (const k of [0, 1]) {
      let b, shift = 0, res = 0;
      do { b = str.charCodeAt(i++) - 63; res |= (b & 0x1f) << shift; shift += 5; } while (b >= 0x20);
      const d = res & 1 ? ~(res >> 1) : res >> 1;
      if (k === 0) lat += d; else lon += d;
    }
    out.push([lat / 1e6, lon / 1e6]);
  }
  return out;
}
function parseRoute(j) {
  if (!j || !j.trip || j.trip.status !== 0) throw new Error(j && (j.error || j.status_message) || 'Trasu se nepodařilo spočítat');
  const pts = [], man = [], legEnds = [];
  for (const leg of j.trip.legs) {
    const off = pts.length ? pts.length - 1 : 0, sh = decodePoly6(leg.shape);
    pts.push(...(pts.length ? sh.slice(1) : sh));
    for (const m of leg.maneuvers) man.push({ i: m.begin_shape_index + off, type: m.type, text: m.instruction, alert: m.verbal_transition_alert_instruction, pre: m.verbal_pre_transition_instruction || m.instruction });
    legEnds.push(pts.length - 1);
  }
  const cum = [0];
  for (let k = 1; k < pts.length; k++) cum.push(cum[k - 1] + hav(pts[k - 1][0], pts[k - 1][1], pts[k][0], pts[k][1]));
  return { pts, man, cum, legEnds, len: j.trip.summary.length * 1000, time: j.trip.summary.time };
}
async function fetchRoute(locs) {
  const q = {
    locations: locs.map((p, i) => ({ lat: p.lat, lon: p.lon, type: i === 0 || i === locs.length - 1 ? 'break' : 'break' })),
    costing: 'motorcycle',
    costing_options: { motorcycle: { use_highways: settings.avoidHw ? 0 : 1, use_tolls: settings.avoidToll ? 0 : 0.5 } },
    directions_options: { language: 'cs-CZ', units: 'kilometers' }
  };
  const res = await fetch(VALHALLA + '?json=' + encodeURIComponent(JSON.stringify(q)));
  const j = await res.json().catch(() => null);
  if (!res.ok && !(j && j.trip)) throw new Error((j && j.error) || 'Služba tras neodpovídá');
  return parseRoute(j);
}
const fDist = m => m >= 1000 ? (m / 1000).toFixed(m < 10000 ? 1 : 0).replace('.', ',') + ' km' : (Math.round(m / 10) * 10) + ' m';
const fDur = s => { const h = Math.floor(s / 3600), m = Math.round(s % 3600 / 60); return h ? `${h} h ${m} min` : `${m} min`; };

/* planner */
function openPlan() {
  show('plan'); renderWps();
  $('oHw').checked = !!settings.avoidHw; $('oToll').checked = !!settings.avoidToll;
  navigator.geolocation.getCurrentPosition(p => { planS.me = { lat: p.coords.latitude, lon: p.coords.longitude }; replan(); if (planS.pMap && !planS.route) planS.pMap.setView([planS.me.lat, planS.me.lon], 12); },
    () => toast('Bez polohy nejde trasa naplánovat'), { enableHighAccuracy: true, timeout: 15000, maximumAge: 30000 });
  requestAnimationFrame(() => {
    if (!planS.pMap) {
      planS.pMap = makeMap($('pMap'));
      if (planS.pMap) {
        planS.pMap.setView([49.8, 15.5], 7);
        planS.pMap.on('click', e => { const p = { lat: e.latlng.lat, lon: e.latlng.lng, name: 'Hledám adresu…', sub: e.latlng.lat.toFixed(4) + ', ' + e.latlng.lng.toFixed(4) }; addWp(p); nameFor(p); });
      }
    }
    planS.pMap && planS.pMap.invalidateSize();
  });
}
function renderWps() {
  const w = planS.wps, n = w.length;
  const up = '<svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.6" stroke-linecap="round" stroke-linejoin="round"><path d="M6 15l6-6 6 6"/></svg>';
  $('wps').innerHTML = `<div class="wp me"><i>●</i><span>Moje poloha</span></div>` + w.map((p, i) => `<div class="wp ${i === n - 1 ? 'dest' : ''}"><i>${i === n - 1 ? 'C' : i + 1}</i><span>${esc(p.name)}${p.sub ? `<small>${esc(p.sub)}</small>` : ''}</span>` +
    (n > 1 ? `<button data-mv="${i}" data-d="-1" aria-label="Posunout výš" ${i === 0 ? 'disabled' : ''}>${up}</button><button data-mv="${i}" data-d="1" aria-label="Posunout níž" ${i === n - 1 ? 'disabled' : ''} style="transform:scaleY(-1)">${up}</button>` : '') +
    `<button data-i="${i}" aria-label="Odebrat">✕</button></div>`).join('') +
    (n > 2 ? '<button id="wpRev" style="width:100%;min-height:40px;margin-bottom:6px;background:transparent;color:var(--dim);font-weight:500">⇅ Otočit pořadí zastávek a cíle</button>' : '');
  $('wps').querySelectorAll('[data-i]').forEach(b => b.onclick = () => { planS.wps.splice(+b.dataset.i, 1); renderWps(); drawPlanPins(); replan(); });
  $('wps').querySelectorAll('[data-mv]').forEach(b => b.onclick = () => { const i = +b.dataset.mv, j = i + +b.dataset.d; [w[i], w[j]] = [w[j], w[i]]; renderWps(); drawPlanPins(); replan(); const row = $('wps').querySelectorAll('.wp')[j + 1]; if (row) row.classList.add('flash'); });
  if ($('wpRev')) $('wpRev').onclick = () => { w.reverse(); renderWps(); drawPlanPins(); replan(); };
  $('q').placeholder = n ? 'Přidat zastávku…' : 'Kam pojedeš?';
  $('qHint').textContent = n ? 'Nové místo se přidá jako zastávka před cíl.' : '';
}
async function nameFor(p) {   // reverse geocode a point tapped on the map
  const get = async url => { const c = new AbortController(), t = setTimeout(() => c.abort(), 7000); try { const r = await fetch(url, { signal: c.signal }); if (!r.ok) throw 0; return await r.json(); } finally { clearTimeout(t); } };
  const fromNom = get(`https://nominatim.openstreetmap.org/reverse?format=jsonv2&zoom=17&accept-language=cs&lat=${p.lat}&lon=${p.lon}`).then(j => {
    const a = j.address || {}, place = a.village || a.town || a.city || a.hamlet || a.suburb || a.municipality || '';
    const road = [a.road, a.house_number].filter(Boolean).join(' ');
    if (!place && !road && !j.name) throw 0;
    return { name: j.name || road || place, sub: [j.name || road ? place : '', a.county || a.state].filter(Boolean).join(', ') };
  });
  const fromPh = get(`${PHOTON}reverse?lat=${p.lat}&lon=${p.lon}`).then(j => {
    const q = (j.features || [])[0]; if (!q) throw 0; const x = q.properties;
    return { name: x.name || [x.street, x.housenumber].filter(Boolean).join(' ') || x.city, sub: [x.city || x.county, x.country].filter(Boolean).join(', ') };
  });
  let res = null;
  try { res = await Promise.any([fromNom, fromPh]); } catch {}
  p.name = res && res.name ? res.name : 'Bod na mapě';
  if (res && res.sub) p.sub = res.sub;
  renderWps(); drawPlanPins();
}
function drawPlanPins() {
  if (!planS.pMap || !window.L) return;
  if (planS.pins) planS.pins.remove();
  const n = planS.wps.length;
  planS.pins = L.featureGroup(planS.wps.map((p, i) => L.marker([p.lat, p.lon], { icon: L.divIcon({ className: 'wpm' + (i === n - 1 ? ' dest' : ''), html: i === n - 1 ? 'C' : String(i + 1), iconSize: null }), title: p.name }))).addTo(planS.pMap);
}
function addWp(p) {
  const w = planS.wps;
  if (w.length) w.splice(w.length - 1, 0, p); else w.push(p);
  $('q').value = ''; $('sugg').innerHTML = ''; renderWps(); drawPlanPins(); replan();
}
async function replan() {
  const seq = ++planS.seq;
  planS.route = null; $('navGo').disabled = true;
  if (planS.pLayer) { planS.pLayer.remove(); planS.pLayer = null; }
  if (!planS.wps.length) { $('pSum').textContent = ''; return; }
  if (!planS.me) { $('pSum').textContent = 'Čekám na polohu…'; return; }
  $('pSum').textContent = 'Počítám trasu…';
  try {
    const r = await fetchRoute([planS.me, ...planS.wps]);
    if (seq !== planS.seq) return;
    planS.route = r; $('navGo').disabled = false;
    $('pSum').textContent = `${fDist(r.len)} · ${fDur(r.time)}`;
    if (planS.pMap) {
      planS.pLayer = L.featureGroup([L.polyline(r.pts, { color: '#2fd3c7', weight: 6 }), ]);
      planS.pMap.fitBounds(planS.pLayer.getBounds(), { padding: [20, 20] });
      planS.pLayer.addTo(planS.pMap);
    }
  } catch (e) { if (seq === planS.seq) $('pSum').textContent = 'Chyba: ' + e.message; }
}
{
  // live suggestions from Photon; Nominatim as a fallback (only on explicit search, per its usage policy)
  let h = null, qseq = 0;
  const tmo = (url, ms = 7000) => { const c = new AbortController(), t = setTimeout(() => c.abort(), ms); return fetch(url, { signal: c.signal }).finally(() => clearTimeout(t)); };
  const photon = async v => {
    const bias = planS.me ? `&lat=${planS.me.lat}&lon=${planS.me.lon}` : '&lat=49.8&lon=15.5';
    const res = await tmo(`${PHOTON}?q=${encodeURIComponent(v)}&limit=6${bias}`);
    if (!res.ok) throw new Error('Photon ' + res.status);
    const j = await res.json();
    return (j.features || []).map(f => { const p = f.properties || {}, [lon, lat] = f.geometry.coordinates;
      const name = p.name || [p.street, p.housenumber].filter(Boolean).join(' ') || p.city || 'Místo';
      const sub = [p.name && p.street ? [p.street, p.housenumber].filter(Boolean).join(' ') : '', p.city || p.county, p.country].filter(Boolean).join(', ');
      return { lat, lon, name, sub }; });
  };
  const nominatim = async v => {
    const vb = planS.me ? `&viewbox=${planS.me.lon - 1.5},${planS.me.lat + 1},${planS.me.lon + 1.5},${planS.me.lat - 1}` : '';
    const res = await tmo(`https://nominatim.openstreetmap.org/search?format=jsonv2&limit=6&accept-language=cs&q=${encodeURIComponent(v)}${vb}`);
    if (!res.ok) throw new Error('Nominatim ' + res.status);
    return (await res.json()).map(x => { const parts = (x.display_name || '').split(', ');
      return { lat: +x.lat, lon: +x.lon, name: x.name || parts[0] || 'Místo', sub: parts.slice(x.name ? 1 : 1, 4).join(', ') }; });
  };
  const show_ = items => {
    $('sugg').innerHTML = items.length ? items.map((it, i) => `<button type="button" data-i="${i}">${esc(it.name)}<small>${esc(it.sub)}</small></button>`).join('') : '<p class="sub">Nic nenalezeno. Zkus jiný název nebo klepni do mapy.</p>';
    $('sugg').querySelectorAll('button').forEach(b => b.onclick = () => addWp(items[+b.dataset.i]));
  };
  const meteo = async v => {      // town-level fallback, very reliable
    const res = await tmo(`https://geocoding-api.open-meteo.com/v1/search?count=6&language=cs&name=${encodeURIComponent(v)}`);
    if (!res.ok) throw new Error('OpenMeteo ' + res.status);
    return ((await res.json()).results || []).map(x => ({ lat: x.latitude, lon: x.longitude, name: x.name, sub: [x.admin2, x.admin1, x.country].filter(Boolean).join(', ') }));
  };
  const tryAll = async (fns, my) => {   // all providers in parallel, first non-empty answer wins
    const errs = [];
    return new Promise(done => {
      let left = fns.length, won = false;
      fns.forEach(([name, fn]) => fn().then(items => { if (!won && items.length) { won = true; done({ items, errs }); } },
        e => errs.push(name + ': ' + (e.name === 'AbortError' ? 'neodpověděl' : e.message || 'chyba sítě')))
        .finally(() => { if (--left === 0 && !won) done({ items: [], errs }); }));
    });
  };
  const run = async (v, explicit) => {
    const my = ++qseq;
    $('sugg').innerHTML = '<p class="sub">Hledám…</p>';
    const fns = explicit ? [['Photon', () => photon(v)], ['Nominatim', () => nominatim(v)], ['OpenMeteo', () => meteo(v)]] : [['Photon', () => photon(v)], ['OpenMeteo', () => meteo(v)]];
    const { items, errs } = await tryAll(fns, my);
    if (my !== qseq) return;
    if (!items.length && errs.length) { $('sugg').innerHTML = `<p class="sub">Hledání nefunguje: ${esc(errs.join(' · '))}. Klepni na Hledat, nebo vyber bod v mapě.</p>`; return; }
    show_(items);
  };
  $('q').oninput = () => {
    clearTimeout(h); const v = $('q').value.trim();
    if (v.length < 3) { $('sugg').innerHTML = ''; return; }
    h = setTimeout(() => run(v, false), 400);
  };
  if ($('qForm')) $('qForm').onsubmit = e => { e.preventDefault(); clearTimeout(h); const v = $('q').value.trim(); if (v.length >= 2) { $('q').blur(); run(v, true); } };
}
$('oHw').onchange = e => { settings.avoidHw = e.target.checked; saveSettings(); replan(); };
$('oToll').onchange = e => { settings.avoidToll = e.target.checked; saveSettings(); replan(); };
$('navBtn').onclick = openPlan;
$('pBack').onclick = () => show('home');
$('navGo').onclick = () => { if (planS.route) { speak('Navigace spuštěna'); startRide({ wps: planS.wps.slice(), route: planS.route }); } };

/* guidance while riding */
const nav = { on: false, r: null, wps: [], reached: 0, idx: 0, off: 0, lastRe: 0, said: {}, layer: null, busy: false };
const csVoice = () => { try { return speechSynthesis.getVoices().find(v => /^cs/i.test(v.lang)); } catch { return null; } };
function speak(t) {
  if (settings.mute || !('speechSynthesis' in window)) return;
  try { speechSynthesis.cancel(); const u = new SpeechSynthesisUtterance(t); u.lang = 'cs-CZ'; const v = csVoice(); if (v) u.voice = v; u.rate = 1.05; speechSynthesis.speak(u); } catch {}
}
function arrowSvg(type) {
  const ang = { 2: 90, 3: -90, 9: 40, 10: 90, 11: 135, 12: 180, 13: -180, 14: -135, 15: -90, 16: -40, 18: 40, 19: -40, 20: 40, 21: -40, 23: 25, 24: -25, 37: 30, 38: -30 }[type] ?? 0;
  if ([4, 5, 6].includes(type)) return '<svg viewBox="0 0 54 54"><path d="M17 46V8M17 9h22l-5 7 5 7H17" fill="none" stroke="#062320" stroke-width="5" stroke-linejoin="round" stroke-linecap="round"/></svg>';
  if (type === 26 || type === 27) return '<svg viewBox="0 0 54 54" fill="none" stroke="#062320" stroke-width="5" stroke-linecap="round"><circle cx="27" cy="27" r="11"/><path d="M27 48V38M38 27h10M44 21l4 6-4 6"/></svg>';
  return `<svg viewBox="0 0 54 54"><g transform="rotate(${ang} 27 27)" fill="none" stroke="#062320" stroke-width="6" stroke-linecap="round" stroke-linejoin="round"><path d="M27 48V12M15 23l12-12 12 12"/></g></svg>`;
}
const spkIcon = m => `<svg width="22" height="22" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M4 9v6h4l5 4V5L8 9z"/>${m ? '<path d="M17 9l5 6M22 9l-5 6"/>' : '<path d="M16.5 8.5a5 5 0 0 1 0 7M19.5 5.5a9 9 0 0 1 0 13"/>'}</svg>`;
$('nMute').onclick = () => { settings.mute = !settings.mute; saveSettings(); $('nMute').innerHTML = spkIcon(settings.mute); if (settings.mute) try { speechSynthesis.cancel(); } catch {} };
function navStart(plan) {
  Object.assign(nav, { on: true, r: plan.route, wps: plan.wps, reached: 0, idx: 0, off: 0, lastRe: Date.now(), said: {} });
  $('rec').classList.add('nav-on'); $('nMute').innerHTML = spkIcon(settings.mute);
  navDraw(); navBanner(0, plan.route.man[1] || plan.route.man[0], plan.route.len);
}
function navDraw() {
  if (!live.map) return;
  if (nav.layer) nav.layer.remove();
  nav.layer = L.polyline(nav.r.pts, { color: '#2fd3c7', weight: 8, opacity: .8 }).addTo(live.map);
  live.track.bringToFront();
}
function navStop() {
  nav.on = false; nav.manDist = null; $('rec').classList.remove('nav-on'); $('cadv').classList.remove('on');
  if (nav.layer) { nav.layer.remove(); nav.layer = null; }
}
/* experimental: advisory speed for the next bend, from the route's geometry only.
   Radius from points 30 m either side (resampled every 10 m); speed = sqrt(a_lat * R), a_lat = chosen g. */
function buildCurv(r) {
  const P = r.pts, C = r.cum, step = 10, d = [], xy = [];
  if (P.length < 2) return { d, R: [], s: [] };
  const lat0 = P[0][0], kx = Math.cos(lat0 * D2R) * 111320, ky = 110540;
  for (let x = 0, i = 0; x <= C[C.length - 1]; x += step) {
    while (i < C.length - 2 && C[i + 1] < x) i++;
    const seg = C[i + 1] - C[i] || 1, t = clamp((x - C[i]) / seg, 0, 1);
    d.push(x); xy.push([(P[i][1] + (P[i + 1][1] - P[i][1]) * t) * kx, (P[i][0] + (P[i + 1][0] - P[i][0]) * t) * ky]);
  }
  const n = xy.length, R = new Array(n).fill(Infinity), sgn = new Array(n).fill(0), w = 3;
  for (let k = w; k < n - w; k++) {
    const [ax, ay] = xy[k - w], [bx, by] = xy[k], [cx, cy] = xy[k + w];
    const cr = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax), a = Math.hypot(bx - ax, by - ay), b = Math.hypot(cx - bx, cy - by), c = Math.hypot(cx - ax, cy - ay);
    if (Math.abs(cr) > 1e-6) { R[k] = a * b * c / (2 * Math.abs(cr)); sgn[k] = cr < 0 ? 1 : -1; }   // +1 = right-hander
  }
  const Rs = R.map((x, k) => k && k < n - 1 ? [R[k - 1], x, R[k + 1]].sort((p, q) => p - q)[1] : x);
  return { d, R: Rs, s: sgn };
}
function curveAdvice(along, v) {
  const el = $('cadv');
  if (!settings.curveAdv || !nav.r) { el.classList.remove('on'); return; }
  const cv = nav.r.cv || (nav.r.cv = buildCurv(nav.r));
  const look = clamp(v * 14, 180, 600), k0 = Math.max(0, Math.floor(along / 10)), k1 = Math.min(cv.d.length - 1, Math.ceil((along + look) / 10));
  const adv = R => Math.sqrt(settings.curveG * G * R) * 3.6;
  let ks = -1;
  for (let k = k0; k <= k1; k++) if (adv(cv.R[k]) < 85) { ks = k; break; }
  if (ks < 0) { el.classList.remove('on'); return; }
  let kmin = ks;                                  // tightest point of this bend
  for (let k = ks; k < cv.d.length && k < ks + 40 && cv.R[k] < cv.R[kmin] * 2.5; k++) if (cv.R[k] < cv.R[kmin]) kmin = k;
  const sp = Math.max(15, Math.round(adv(cv.R[kmin]) / 5) * 5), dist = Math.max(0, cv.d[ks] - along), kmh = v * 3.6;
  const fast = kmh > sp + 5;
  el.classList.add('on'); el.classList.toggle('fast', fast);
  $('cV').textContent = sp;
  $('cTxt').textContent = dist < 15 ? 'V zatáčce' : 'Zatáčka za ' + fDist(dist);
  $('cIco').style.transform = cv.s[kmin] < 0 ? 'scaleX(-1)' : '';
  const key = 'c' + Math.round(cv.d[kmin] / 50);
  if (fast && dist > 20 && !nav.said[key]) { nav.said[key] = 1; speak('Zpomal, zatáčka ' + sp); }
}
function navBanner(dist, m, remain) {
  if (!m) return;
  $('nIco').innerHTML = arrowSvg(m.type);
  $('nDist').textContent = fDist(dist);
  $('nText').textContent = m.text;
  const r = nav.r, tLeft = r.len ? r.time * remain / r.len : 0, eta = new Date(Date.now() + tLeft * 1000);
  $('navs').textContent = `zbývá ${fDist(remain)} · příjezd ${eta.toLocaleTimeString('cs-CZ', { hour: '2-digit', minute: '2-digit' })}`;
}
function navArrived(m) {
  nav.on = false; nav.manDist = null;
  navBanner(0, m, 0); $('nText').textContent = 'Jste v cíli';
  $('cadv').classList.remove('on');
  speak('Jste v cíli');
  if (navigator.vibrate) navigator.vibrate([80, 60, 80]);
  sheet(`<h2 style="margin-top:0">🏁 Jste v cíli</h2><p>Ukončit navigaci?</p><div class="btns"><button id="arEnd" style="background:var(--acc);color:#140a05">Ukončit a uložit jízdu</button><button id="arNav">Ukončit navigaci, jet dál volně</button><button id="arNo">Zatím ne</button></div>`, () => {
    $('arEnd').onclick = () => { closeSheet(); stopRide(); };
    $('arNav').onclick = () => { closeSheet(); navStop(); };
    $('arNo').onclick = closeSheet;
  });
}
function navFix(lat, lon, acc, v) {
  if (!nav.on || !nav.r || nav.busy) return;
  const r = nav.r, P = r.pts, kx = Math.cos(lat * D2R) * 111320, ky = 110540;
  let best = Infinity, bi = nav.idx, bt = 0;
  const from = Math.max(0, nav.idx - 5), to = Math.min(P.length - 2, nav.idx + 400);
  for (let i = from; i <= to; i++) {        // nearest point on the route ahead of us
    const ax = (P[i][1] - lon) * kx, ay = (P[i][0] - lat) * ky, bx = (P[i + 1][1] - lon) * kx, by = (P[i + 1][0] - lat) * ky;
    const dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy, t = l2 ? clamp(-(ax * dx + ay * dy) / l2, 0, 1) : 0;
    const d = Math.hypot(ax + dx * t, ay + dy * t);
    if (d < best) { best = d; bi = i; bt = t; }
  }
  if (P.length < 2) return;
  nav.idx = bi;
  const along = r.cum[bi] + (r.cum[bi + 1] - r.cum[bi]) * bt, remain = Math.max(0, r.len ? r.cum[r.cum.length - 1] - along : 0);
  while (nav.reached < r.legEnds.length - 1 && bi >= r.legEnds[nav.reached] - 1) { nav.reached++; speak('Zastávka ' + nav.reached + ' dosažena'); }
  // off route → recalculate
  if (best > 50 && acc < 35) nav.off++; else nav.off = 0;
  if (nav.off >= 3 && Date.now() - nav.lastRe > 15000) { navReroute(lat, lon); return; }
  const k = r.man.findIndex(m => r.cum[Math.min(m.i, r.cum.length - 1)] > along + 3);
  const last = r.man.length - 1, E = P[P.length - 1];
  const toEnd = Math.hypot((E[1] - lon) * kx, (E[0] - lat) * ky);       // straight-line distance to the destination
  if (k < 0 || (k === last && r.cum[r.man[last].i] - along < 30) || (nav.reached >= r.legEnds.length - 1 && (toEnd < 40 || (toEnd < 80 && v < 3)))) {
    navArrived(r.man[last]); return;
  }
  const m = r.man[k], dist = r.cum[Math.min(m.i, r.cum.length - 1)] - along;
  nav.manDist = dist;
  navBanner(dist, m, remain);
  curveAdvice(along, v);
  const far = Math.max(250, v * 14), near = Math.max(40, v * 4);
  if (dist < far && dist > near * 1.6 && !nav.said[k + 'a']) {
    nav.said[k + 'a'] = 1;
    const t = m.alert || m.text;
    speak('Za ' + (dist >= 1000 ? fDist(dist).replace(' km', ' kilometru') : (Math.round(dist / 50) * 50) + ' metrů') + ' ' + t.charAt(0).toLowerCase() + t.slice(1));
  }
  if (dist <= near && !nav.said[k + 'p']) { nav.said[k + 'p'] = nav.said[k + 'a'] = 1; speak(m.pre || m.text); }
}
async function navReroute(lat, lon) {
  nav.busy = true; nav.lastRe = Date.now(); $('nText').textContent = 'Přepočítávám trasu…';
  try {
    const rest = nav.wps.slice(nav.reached);
    const r = await fetchRoute([{ lat, lon }, ...rest]);
    Object.assign(nav, { r, wps: rest, reached: 0, idx: 0, off: 0, said: {} });
    navDraw(); speak('Trasa přepočítána');
  } catch { $('nText').textContent = 'Trasu teď nejde přepočítat'; }
  nav.busy = false;
}

/* ---------- boot ---------- */
(async () => {
  try {
    const all = await DB.all();
    for (const r of all.filter(r => r.inProgress)) {      // a ride the phone killed: keep what was recorded
      if (r.gps.length < 2) { await DB.del(r.id); continue; }
      r.inProgress = false; r.end = r.gps[r.gps.length - 1][0]; r.stats = computeStats(r); r.name = r.name || defaultName(r.start);
      await DB.put(r); toast('Obnovena přerušená jízda');
    }
  } catch {}
  if ($('ver')) $('ver').textContent = 'verze ' + VERSION;
  renderHome();
  if ('serviceWorker' in navigator && location.protocol === 'https:') navigator.serviceWorker.register('sw.js').catch(() => {});
  seenVersion();
  setTimeout(checkUpdate, 5000);
})();
}
