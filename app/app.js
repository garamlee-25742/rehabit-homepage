'use strict';
/* Rehabit Band 앱 v0.1 — 밴드 연결(Web Bluetooth, Nordic UART) · 실시간 보기 · 조작 · 기록
   프레임: A5 5A(근전도 32바이트) · A5 5B(움직임 32바이트). 글자 줄은 '#'으로 시작. */
const NUS_SVC = '6e400001-b5a3-f393-e0a9-e50e24dcca9e';
const NUS_RX = '6e400002-b5a3-f393-e0a9-e50e24dcca9e';
const NUS_TX = '6e400003-b5a3-f393-e0a9-e50e24dcca9e';
const FRAME = 32, NCH = 8, MAX_BANDS = 4, REC_MAX = 20 * 60 * 1000;
const SCALES = [10, 20, 30, 50, 75, 100, 150, 200, 300, 500, 750, 1000, 1500, 2000, 3000, 5000];
const $ = (id) => document.getElementById(id);
const enc = new TextEncoder();

/* ---------- 글자 · 프레임 해석 ---------- */
class Parser {
  constructor(h) {
    this.h = h; this.buf = new Uint8Array(8192); this.len = 0; this.text = '';
    this.ck = null; this.cv = { all: 0, body: 0, n: 0 };
    this.seqLE = null; this.sv = { le: 0, be: 0, n: 0 }; this.prevRaw = null;
    this.bad = 0; this.ch = new Int32Array(NCH);
  }
  feed(u8) {
    if (this.len + u8.length > this.buf.length) {
      const nb = new Uint8Array(Math.max(this.buf.length * 2, this.len + u8.length));
      nb.set(this.buf.subarray(0, this.len)); this.buf = nb;
    }
    this.buf.set(u8, this.len); this.len += u8.length;
    const b = this.buf, n = this.len; let i = 0;
    while (i < n) {
      if (b[i] === 0xA5) {
        if (i + 1 >= n) break;
        const t = b[i + 1];
        if (t >= 0x5A && t <= 0x5D) {
          if (i + FRAME > n) break;
          if (this.check(b, i, n)) { this.frame(b, i, t); i += FRAME; continue; }
          this.bad++;
        }
      }
      this.char(b[i]); i++;
    }
    if (i > 0) { b.copyWithin(0, i, n); this.len = n - i; }
  }
  xor(b, i, from, to) { let x = 0; for (let k = i + from; k < i + to; k++) x ^= b[k]; return x; }
  check(b, i, n) {
    const c = b[i + 31];
    if (this.ck === 'all') return this.xor(b, i, 0, 31) === c;
    if (this.ck === 'body') return this.xor(b, i, 2, 31) === c;
    // 검사 방식이 정해지기 전 · 검사 없음: 다음 자리가 프레임 머리나 글자인지로 가려냄
    if (i + FRAME < n) {
      const x = b[i + FRAME];
      if (!(x === 0xA5 || x === 10 || x === 13 || (x >= 32 && x < 127))) return false;
    }
    if (this.ck === 'none') return true;
    const v = this.cv; v.n++;
    if (this.xor(b, i, 0, 31) === c) v.all++;
    if (this.xor(b, i, 2, 31) === c) v.body++;
    if (v.n >= 40) { this.ck = v.all >= 36 ? 'all' : (v.body >= 36 ? 'body' : 'none'); if (this.h.onProto) this.h.onProto(); }
    return true;
  }
  frame(b, i, t) {
    if (t === 0x5A) {
      const lo = b[i + 2] | (b[i + 3] << 8), hi = (b[i + 2] << 8) | b[i + 3];
      if (this.seqLE === null) {
        if (this.prevRaw) {
          const pl = this.prevRaw[0] | (this.prevRaw[1] << 8), ph = (this.prevRaw[0] << 8) | this.prevRaw[1];
          if (((lo - pl) & 0xFFFF) === 1) this.sv.le++;
          if (((hi - ph) & 0xFFFF) === 1) this.sv.be++;
          if (++this.sv.n >= 30) { this.seqLE = this.sv.le >= this.sv.be; if (this.h.onProto) this.h.onProto(); }
        }
        this.prevRaw = [b[i + 2], b[i + 3]];
      }
      const ch = this.ch;
      for (let k = 0; k < NCH; k++) {
        const o = i + 7 + k * 3; let v = (b[o] << 16) | (b[o + 1] << 8) | b[o + 2];
        if (v & 0x800000) v -= 0x1000000; ch[k] = v;
      }
      this.h.onEmg(this.seqLE === false ? hi : lo, ch, this.seqLE !== null);
    } else if (t === 0x5B) {
      this.h.onImu(new DataView(b.buffer, b.byteOffset + i, FRAME));
    }
  }
  char(c) {
    if (c === 10 || c === 13) { if (this.text) { this.h.onText(this.text); this.text = ''; } }
    else if (c >= 32 && c < 127) { this.text += String.fromCharCode(c); if (this.text.length > 300) this.text = ''; }
  }
}

/* ---------- 필터 ---------- */
function biquadHP(fs, f0, q) {
  const w = 2 * Math.PI * f0 / fs, c = Math.cos(w), a = Math.sin(w) / (2 * q), a0 = 1 + a;
  return [(1 + c) / 2 / a0, -(1 + c) / a0, (1 + c) / 2 / a0, -2 * c / a0, (1 - a) / a0];
}
function biquadNotch(fs, f0, q) {
  const w = 2 * Math.PI * f0 / fs, c = Math.cos(w), a = Math.sin(w) / (2 * q), a0 = 1 + a;
  return [1 / a0, -2 * c / a0, 1 / a0, -2 * c / a0, (1 - a) / a0];
}

/* ---------- 밴드 하나 ---------- */
let bandSeq = 0;
class Band {
  constructor(name, kind) {
    this.id = ++bandSeq; this.name = name; this.kind = kind; this.place = '';
    this.connected = false; this.gone = false; this.retries = 0;
    this.parser = new Parser({ onEmg: (s, c, ok) => this.onEmg(s, c, ok), onImu: (d) => this.onImu(d), onText: (t) => this.onText(t), onProto: () => ui.proto() });
    this.rx = 0; this.lost = 0; this.lastSeq = -1; this.idx = 0; this.lastRxAt = 0;
    this.winRx = 0; this.winLost = 0; this.fps = 0; this.arr = null; this.bat = null;
    this.imu = { n: 0, fps: 0, win: 0, acc: null, gyr: null };
    this.force = new Float32Array(NCH); this.stuck = new Uint8Array(NCH); this.stuckN = new Int32Array(NCH); this.prevCode = new Int32Array(NCH);
    this.rec = null; this.wq = Promise.resolve();
    this.reps = { n: 0, up: false, peak: 0, tUp: 0, set: 1, t0: 0, sum: 0, cnt: 0, sets: [] };
    this.setFs(1000);
  }
  setFs(fs) {
    this.fs = fs;
    this.hp = biquadHP(fs, 20, 0.707); this.nt = fs > 150 ? biquadNotch(fs, 60, 8) : [1, 0, 0, 0, 0];
    this.z = new Float64Array(NCH * 8);
    this.winN = Math.max(4, Math.round(0.15 * fs)); this.sq = new Float32Array(NCH * this.winN); this.sqSum = new Float64Array(NCH); this.sqPos = 0;
    this.blkN = 0; this.blkSum = new Float64Array(NCH); this.blks = []; this.rest = new Float32Array(NCH); this.restFixed = false; this.restMeas = null;
    this.wdec = Math.max(1, Math.round(fs / 500)); this.wcnt = 0; this.wlen = Math.round(3 * fs / this.wdec); this.wave = new Float32Array(NCH * this.wlen); this.wpos = 0;
    this.over = 0;
  }
  lsb() { return (state.hw === '1299' ? 4.5 : 2.4) / state.gain / 8388608 * 1e6; }
  onEmg(seq, code, seqOk) {
    this.rx++; this.winRx++; this.lastRxAt = performance.now();
    let gap = 1;
    if (seqOk && this.lastSeq >= 0) { gap = (seq - this.lastSeq) & 0xFFFF; if (gap === 0 || gap > 30000) gap = 1; if (gap > 1) { this.lost += gap - 1; this.winLost += gap - 1; } }
    this.lastSeq = seq; this.idx += gap;
    const lsb = this.lsb(), z = this.z, hp = this.hp, nt = this.nt, W = this.winN, pos = this.sqPos;
    const putWave = (++this.wcnt >= this.wdec); if (putWave) this.wcnt = 0;
    let agg = 0;
    for (let k = 0; k < NCH; k++) {
      const c = code[k];
      if (c >= 8388000 || c <= -8388000 || c === this.prevCode[k]) { if (++this.stuckN[k] > 0.3 * this.fs) this.stuck[k] = 1; } else { this.stuckN[k] = 0; this.stuck[k] = 0; }
      this.prevCode[k] = c;
      const x = c * lsb, o = k * 8;
      let y = hp[0] * x + z[o]; z[o] = hp[1] * x - hp[3] * y + z[o + 1]; z[o + 1] = hp[2] * x - hp[4] * y;
      let w = nt[0] * y + z[o + 2]; z[o + 2] = nt[1] * y - nt[3] * w + z[o + 3]; z[o + 3] = nt[2] * y - nt[4] * w;
      const p = w * w, q = k * W + pos;
      this.sqSum[k] += p - this.sq[q]; this.sq[q] = p;
      const ms = Math.max(0, this.sqSum[k] / W);
      this.blkSum[k] += p;
      const r = this.rest[k];
      const f = Math.sqrt(Math.max(0, ms - r * r)); this.force[k] = f;
      if (k < state.nch) agg += f;
      if (putWave) this.wave[k * this.wlen + this.wpos] = w;
    }
    this.sqPos = (pos + 1) % W;
    if (putWave) this.wpos = (this.wpos + 1) % this.wlen;
    if (++this.blkN >= this.fs) this.restBlock();
    if (this.restMeas) { const m = this.restMeas; for (let k = 0; k < NCH; k++) m.sum[k] += this.sqSum[k] / W; if (++m.n >= 2 * this.fs) { for (let k = 0; k < NCH; k++) this.rest[k] = Math.sqrt(m.sum[k] / m.n) * 1.15; this.restFixed = true; this.restMeas = null; toast('쉬는 값을 맞췄습니다'); } }
    this.countRep(agg / state.nch);
    if (this.rec) this.recPush(code);
  }
  restBlock() {
    const b = new Float32Array(NCH);
    for (let k = 0; k < NCH; k++) { b[k] = Math.sqrt(this.blkSum[k] / this.blkN); this.blkSum[k] = 0; }
    this.blkN = 0; this.blks.push(b); if (this.blks.length > 20) this.blks.shift();
    if (!this.restFixed && this.blks.length >= 2) for (let k = 0; k < NCH; k++) { let m = Infinity; for (const x of this.blks) if (x[k] < m) m = x[k]; this.rest[k] = m * 1.3; }
  }
  countRep(a) {
    const r = this.reps, dt = 1 / this.fs;
    r.peak = Math.max(r.peak * Math.exp(-dt / 8), a); r.sum += a; r.cnt++;
    if (!r.up && a > 0.45 * r.peak && a > 5) { r.up = true; r.tUp = this.idx; }
    else if (r.up && a < 0.2 * r.peak) { r.up = false; if ((this.idx - r.tUp) / this.fs >= 0.4) r.n++; }
  }
  endSet() {
    const r = this.reps; r.sets.push({ set: r.set, n: r.n, mean: r.cnt ? r.sum / r.cnt : 0, sec: (performance.now() - r.t0) / 1000 });
    r.set++; r.n = 0; r.sum = 0; r.cnt = 0; r.up = false; r.t0 = performance.now();
  }
  onImu(d) {
    const im = this.imu; im.n++; im.win++;
    const a = [0, 1, 2].map((j) => d.getInt16(4 + j * 2, true) * 0.000122), g = [3, 4, 5].map((j) => d.getInt16(4 + j * 2, true) * 0.035);
    im.acc = Math.hypot(a[0], a[1], a[2]); im.gyr = Math.hypot(g[0], g[1], g[2]);
  }
  onText(t) {
    ui.log(this.name + ' ← ' + t);
    const m = /bat[^0-9]{0,12}([0-9]\.[0-9]+)/i.exec(t); if (m) this.bat = parseFloat(m[1]);
  }
  tick(sec) {
    const tot = this.winRx + this.winLost;
    this.fps = Math.round(this.winRx / sec); this.arr = tot ? this.winRx / tot : null;
    const est = tot / sec;
    if (tot > 20) { const cand = [2000, 1000, 500, 250, 200, 125, 100].reduce((p, c) => Math.abs(c - est) < Math.abs(p - est) ? c : p); if (cand !== this.fs && Math.abs(cand - est) / cand < 0.12) { if (this.fsCand === cand) this.setFs(cand); this.fsCand = cand; } else this.fsCand = null; }
    this.winRx = 0; this.winLost = 0; this.imu.fps = Math.round(this.imu.win / sec); this.imu.win = 0;
  }
  streaming() { return performance.now() - this.lastRxAt < 600; }
  /* --- 기록 --- */
  recStart(label) { this.rec = { label, t0: Date.now(), idx0: -1, n: 0, chunks: [], cur: new Int32Array(9 * 4096), fs: this.fs, lsb: this.lsb(), gain: state.gain, hw: state.hw, lost0: this.lost, markers: [] }; }
  recPush(code) {
    const r = this.rec, o = (r.n % 4096) * 9; if (r.idx0 < 0) { r.idx0 = this.idx; r.lost0 = this.lost; } r.cur[o] = this.idx - r.idx0; for (let k = 0; k < NCH; k++) r.cur[o + 1 + k] = code[k];
    r.n++; if (r.n % 4096 === 0) { r.chunks.push(r.cur); r.cur = new Int32Array(9 * 4096); }
    if (r.n >= REC_MAX) recToggle();
  }
  recStop() {
    const r = this.rec; if (!r) return null; this.rec = null;
    const tail = r.cur.subarray(0, (r.n % 4096) * 9);
    return { label: r.label, band: this.name, t0: r.t0, n: r.n, fs: r.fs, lsb: r.lsb, gain: r.gain, hw: r.hw, lost: this.lost - r.lost0, markers: r.markers, bin: new Blob([...r.chunks, tail], { type: 'application/octet-stream' }) };
  }
  /* --- 보내기 --- */
  send(s) {
    ui.log(this.name + ' → ' + s);
    if (this.kind === 'demo') { demoCmd(this, s); return; }
    if (!this.rxc || !this.connected) { toast('밴드가 연결되어 있지 않습니다'); return; }
    const data = enc.encode(s + '\n');
    this.wq = this.wq.then(async () => {
      for (let i = 0; i < data.length; i += 20) {
        const part = data.subarray(i, i + 20);
        if (this.rxc.writeValueWithoutResponse) await this.rxc.writeValueWithoutResponse(part); else await this.rxc.writeValue(part);
      }
    }).catch((e) => ui.log('보내기 실패: ' + e.message));
  }
  async open() {
    const s = await this.dev.gatt.connect();
    const svc = await s.getPrimaryService(NUS_SVC);
    this.txc = await svc.getCharacteristic(NUS_TX); this.rxc = await svc.getCharacteristic(NUS_RX);
    this.txc.addEventListener('characteristicvaluechanged', (e) => { const v = e.target.value; this.parser.feed(new Uint8Array(v.buffer, v.byteOffset, v.byteLength)); });
    await this.txc.startNotifications();
    this.connected = true; this.retries = 0; this.lastSeq = -1;
  }
  onDisc() {
    this.connected = false; ui.bands();
    if (this.gone) return;
    if (this.retries++ < 5) { toast(this.name + ' 연결이 끊겨 다시 잇는 중'); setTimeout(() => { this.open().then(() => { toast(this.name + ' 다시 연결됨'); ui.bands(); }).catch(() => this.onDisc()); }, 1500); }
    else toast(this.name + ' 연결이 끊겼습니다. 밴드 찾기를 다시 눌러 주세요');
  }
  remove() { this.gone = true; if (this.kind === 'demo') clearInterval(this.timer); else { try { this.dev.gatt.disconnect(); } catch (e) { /* 이미 끊김 */ } } this.connected = false; }
}

/* ---------- 가짜 밴드(밴드 없이 보기) ---------- */
function demoCmd(b, s) {
  if (s === 'b') b.demoOn = !b.demoOn;
  else if (s === 'v') b.parser.feed(enc.encode('# demo band | bat 3.92 V | fw demo\n'));
  else if (/^imu[01]$/.test(s)) b.demoImu = s === 'imu1';
  else if (/^d\d+$/.test(s)) b.demoDec = Math.max(1, parseInt(s.slice(1), 10));
}
function startDemo() {
  if (state.bands.length >= MAX_BANDS) { toast('밴드는 4개까지입니다'); return; }
  const b = new Band('데모 밴드 ' + (state.bands.filter((x) => x.kind === 'demo').length + 1), 'demo');
  b.connected = true; b.demoOn = false; b.demoDec = 1; b.demoSeq = 0; b.demoT = 0; b.demoPat = Array.from({ length: NCH }, (_, k) => 0.35 + 0.65 * Math.abs(Math.sin(k * 1.3 + b.id)));
  let last = performance.now();
  b.timer = setInterval(() => {
    const now = performance.now(); let n = Math.min(400, Math.round(now - last)); last = now;
    if (!b.demoOn) return;
    const out = new Uint8Array(Math.ceil(n / b.demoDec + 2) * FRAME); let o = 0; const lsb = b.lsb();
    for (let j = 0; j < n; j++) {
      const t = (b.demoT++) / 1000;
      if (b.demoT % b.demoDec) continue;
      const ph = t % 4, env = ph > 1 && ph < 2.6 ? Math.sin(Math.PI * (ph - 1) / 1.6) : 0;
      out[o] = 0xA5; out[o + 1] = 0x5A; out[o + 2] = b.demoSeq & 255; out[o + 3] = (b.demoSeq >> 8) & 255; b.demoSeq = (b.demoSeq + 1) & 0xFFFF;
      out[o + 4] = 0xC0; out[o + 5] = 0; out[o + 6] = 0;
      for (let k = 0; k < NCH; k++) {
        const g = (Math.random() + Math.random() + Math.random() + Math.random() - 2) * 1.73;
        const uv = g * (4 + 120 * env * b.demoPat[k]) + 3 * Math.sin(2 * Math.PI * 60 * t) + 300;
        let c = Math.round(uv / lsb); if (c < 0) c += 0x1000000;
        out[o + 7 + k * 3] = (c >> 16) & 255; out[o + 8 + k * 3] = (c >> 8) & 255; out[o + 9 + k * 3] = c & 255;
      }
      let x = 0; for (let k = 0; k < 31; k++) x ^= out[o + k]; out[o + 31] = x; o += FRAME;
    }
    if (o) b.parser.feed(out.subarray(0, o));
  }, 50);
  state.bands.push(b); state.sel = b; ui.bands(); toast('데모 밴드를 넣었습니다. 실시간에서 측정 시작을 누르세요');
}

/* ---------- 상태 ---------- */
const state = { bands: [], sel: null, mode: 'pai', hw: '1298', gain: 12, nch: 8, scaleI: 3, scaleLock: false, tab: 'link' };
const sel = () => (state.sel && state.bands.includes(state.sel) ? state.sel : (state.sel = state.bands[0] || null));

async function scan() {
  if (!navigator.bluetooth) { toast('이 브라우저는 블루투스 연결이 안 됩니다'); return; }
  if (state.bands.length >= MAX_BANDS) { toast('밴드는 4개까지입니다'); return; }
  const opt = $('opt-all').checked ? { acceptAllDevices: true, optionalServices: [NUS_SVC] }
    : { filters: [{ services: [NUS_SVC] }, { namePrefix: 'Rehabit' }, { namePrefix: 'REHABIT' }, { namePrefix: 'HOPIT' }], optionalServices: [NUS_SVC] };
  let dev;
  try { dev = await navigator.bluetooth.requestDevice(opt); } catch (e) { if (e.name !== 'NotFoundError') toast('찾기를 열지 못했습니다: ' + e.message); return; }
  if (state.bands.some((b) => b.dev && b.dev.id === dev.id && b.connected)) { toast('이미 연결된 밴드입니다'); return; }
  const b = new Band(dev.name || '이름 없는 밴드', 'ble'); b.dev = dev;
  dev.addEventListener('gattserverdisconnected', () => b.onDisc());
  toast(b.name + ' 연결하는 중');
  try { await b.open(); } catch (e) { toast('연결하지 못했습니다: ' + e.message); ui.log('연결 실패: ' + e.message); b.gone = true; return; }
  state.bands.push(b); state.sel = b; ui.bands(); toast(b.name + ' 연결됨'); b.send('v');
}

/* ---------- 기록 저장소 ---------- */
let dbp = null;
function db() {
  if (!dbp) dbp = new Promise((res, rej) => { const r = indexedDB.open('rehabit-band', 1); r.onupgradeneeded = () => r.result.createObjectStore('recs', { keyPath: 'id', autoIncrement: true }); r.onsuccess = () => res(r.result); r.onerror = () => rej(r.error); });
  return dbp;
}
async function dbAll() { try { const d = await db(); return await new Promise((res, rej) => { const q = d.transaction('recs').objectStore('recs').getAll(); q.onsuccess = () => res(q.result); q.onerror = () => rej(q.error); }); } catch (e) { return memRecs; } }
async function dbPut(rec) { try { const d = await db(); await new Promise((res, rej) => { const t = d.transaction('recs', 'readwrite'); t.objectStore('recs').add(rec); t.oncomplete = res; t.onerror = () => rej(t.error); }); } catch (e) { rec.id = Date.now(); memRecs.push(rec); } }
async function dbDel(id) { try { const d = await db(); await new Promise((res, rej) => { const t = d.transaction('recs', 'readwrite'); t.objectStore('recs').delete(id); t.oncomplete = res; t.onerror = () => rej(t.error); }); } catch (e) { memRecs = memRecs.filter((r) => r.id !== id); } }
let memRecs = [];
async function saveFile(blob, name) {
  try { const f = new File([blob], name, { type: blob.type }); if (navigator.canShare && navigator.canShare({ files: [f] })) { await navigator.share({ files: [f], title: name }); return; } } catch (e) { if (e.name === 'AbortError') return; }
  const a = document.createElement('a'); a.href = URL.createObjectURL(blob); a.download = name; document.body.appendChild(a); a.click(); setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 4000);
}
const stamp = (t) => { const d = new Date(t), p = (x) => String(x).padStart(2, '0'); return d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate()) + '_' + p(d.getHours()) + p(d.getMinutes()) + p(d.getSeconds()); };
async function recCsv(rec) {
  const a = new Int32Array(await rec.bin.arrayBuffer()), parts = ['t_s,idx,ch1_uV,ch2_uV,ch3_uV,ch4_uV,ch5_uV,ch6_uV,ch7_uV,ch8_uV\n'];
  let s = '';
  for (let i = 0, r = 0; i < a.length; i += 9, r++) {
    s += (a[i] / rec.fs).toFixed(4) + ',' + a[i];
    for (let k = 1; k <= 8; k++) s += ',' + (a[i + k] * rec.lsb).toFixed(2);
    s += '\n'; if (r % 5000 === 4999) { parts.push(s); s = ''; }
  }
  parts.push(s);
  if (rec.markers.length) parts.push('# markers\n' + rec.markers.map((m) => '# ' + (m.idx / rec.fs).toFixed(3) + ',' + m.label).join('\n') + '\n');
  return new Blob(parts, { type: 'text/csv' });
}
function recToggle() {
  const on = state.bands.filter((b) => b.rec);
  if (on.length) {
    Promise.all(on.map((b) => dbPut(b.recStop()))).then(() => { ui.recs(); toast('기록을 저장했습니다'); });
  } else {
    const live = state.bands.filter((b) => b.connected && b.streaming());
    if (!live.length) { toast('먼저 실시간에서 측정을 시작해 주세요'); return; }
    const label = ($('rec-label').value || '기록').trim(); live.forEach((b) => b.recStart(label)); toast('기록을 시작했습니다');
  }
  ui.rec();
}

/* ---------- 화면 ---------- */
let toastT = 0;
function toast(s) { const t = $('toast'); t.textContent = s; t.classList.add('show'); clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove('show'), 2600); }
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const PLACES = ['', '왼팔', '오른팔', '왼다리', '오른다리'];
const ui = {
  logs: [],
  log(s) { this.logs.push(s); if (this.logs.length > 200) this.logs.shift(); const el = $('log'); el.textContent = this.logs.join('\n'); el.scrollTop = el.scrollHeight; },
  proto() { const b = sel(); if (!b) return; const p = b.parser; $('proto').textContent = '형식: 번호 ' + (p.seqLE === null ? '확인 중' : (p.seqLE ? '낮은 바이트 먼저' : '높은 바이트 먼저')) + ' · 검사 ' + ({ all: '전체 XOR', body: '머리 뺀 XOR', none: '없음(머리로만 구분)' }[p.ck] || '확인 중') + ' · 버린 조각 ' + p.bad; },
  bands() {
    $('bandcount').textContent = state.bands.length + ' / ' + MAX_BANDS; const box = $('bands'); box.innerHTML = '';
    if (!state.bands.length) box.innerHTML = '<div class="mut">연결된 밴드가 없습니다.</div>';
    for (const b of state.bands) {
      const d = document.createElement('div'); d.className = 'band' + (b === sel() ? ' sel' : '');
      d.innerHTML = '<div class="row"><span class="dot' + (b.connected ? ' on' : '') + '"></span><button class="grow" style="text-align:left;border:0;background:none;min-height:44px;font-weight:700" data-a="sel">' + esc(b.name) + '<div class="mut" style="font-weight:400">' + (b.connected ? '연결됨' : '끊김') + (b === sel() ? ' · 실시간에 보이는 밴드' : ' · 눌러서 고르기') + '</div></button><button class="btn sm" data-a="rm">빼기</button></div>' +
        '<div class="row"><label class="grow" for="pl' + b.id + '">차는 곳</label><select id="pl' + b.id + '" data-a="place">' + PLACES.map((p) => '<option' + (p === b.place ? ' selected' : '') + ' value="' + p + '">' + (p || '정하지 않음') + '</option>').join('') + '</select></div>';
      d.addEventListener('click', (e) => { const a = e.target.closest('[data-a]'); if (!a) return; if (a.dataset.a === 'sel') { state.sel = b; ui.bands(); } else if (a.dataset.a === 'rm') { b.remove(); state.bands = state.bands.filter((x) => x !== b); ui.bands(); } });
      d.querySelector('select').addEventListener('change', (e) => { b.place = e.target.value; });
      box.appendChild(d);
    }
    this.live();
  },
  live() {
    const b = sel();
    $('live-name').textContent = b ? b.name + (b.place ? ' · ' + b.place : '') : '연결된 밴드 없음';
    $('live-sub').textContent = b ? (b.connected ? (b.streaming() ? '측정 중' : '연결됨 · 측정을 시작하세요') : '끊김') : '연결 탭에서 밴드를 찾아 주세요';
    $('btn-start').textContent = b && b.streaming() ? '측정 멈춤' : '측정 시작'; $('btn-start').disabled = !b || !b.connected;
  },
  rec() {
    const on = state.bands.filter((b) => b.rec);
    $('btn-rec').textContent = on.length ? '기록 끝내고 저장' : '기록 시작';
    $('rec-state').textContent = on.length ? '기록 중 · ' + on.map((b) => b.name + ' ' + (b.rec.n / b.rec.fs).toFixed(0) + '초').join(' · ') : '기록하고 있지 않음';
  },
  async recs() {
    const list = (await dbAll()).slice().reverse(), box = $('recs'); box.innerHTML = '';
    if (!list.length) { box.innerHTML = '<div class="mut">아직 없습니다.</div>'; return; }
    for (const r of list) {
      const d = document.createElement('div'); d.className = 'rec';
      const base = 'rehabit_' + stamp(r.t0) + '_' + r.label.replace(/[^\w가-힣-]+/g, '_');
      d.innerHTML = '<div class="grow"><div style="font-weight:700">' + esc(r.label) + ' · ' + esc(r.band) + '</div><div class="mut n">' + new Date(r.t0).toLocaleString('ko-KR') + ' · ' + (r.n / r.fs).toFixed(1) + '초 · ' + r.fs + '회/초 · 잃음 ' + r.lost + ' · 표시 ' + r.markers.length + '</div></div>' +
        '<button class="btn sm" data-a="csv">CSV</button><button class="btn sm" data-a="bin">원본</button><button class="btn sm" data-a="del" aria-label="지우기">지움</button>';
      d.addEventListener('click', async (e) => {
        const a = e.target.closest('[data-a]'); if (!a) return;
        if (a.dataset.a === 'csv') saveFile(await recCsv(r), base + '.csv');
        else if (a.dataset.a === 'bin') { await saveFile(r.bin, base + '_int32x9.bin'); saveFile(new Blob([JSON.stringify({ label: r.label, band: r.band, start: new Date(r.t0).toISOString(), samples: r.n, fs: r.fs, uV_per_count: r.lsb, gain: r.gain, chip: 'ADS' + r.hw, lost: r.lost, markers: r.markers, layout: 'int32 little-endian x9 per row: idx, ch1..ch8 (raw counts)' }, null, 1)], { type: 'application/json' }), base + '_meta.json'); }
        else if (a.dataset.a === 'del') { if (a.dataset.sure) { await dbDel(r.id); ui.recs(); } else { a.dataset.sure = 1; a.textContent = '정말?'; } }
      });
      box.appendChild(d);
    }
  },
  tab(t) {
    state.tab = t; for (const s of ['link', 'live', 'rec', 'ctl']) $('tab-' + s).hidden = s !== t;
    document.querySelectorAll('nav button').forEach((b) => { if (b.dataset.tab === t) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current'); });
    if (t === 'rec') this.recs(); if (t === 'live') sizeCanvas();
  },
  mode(m) {
    state.mode = m; $('mode-pai').setAttribute('aria-pressed', m === 'pai'); $('mode-hopit').setAttribute('aria-pressed', m === 'hopit');
    $('hopit-box').hidden = m !== 'hopit'; if (m === 'hopit') for (const b of state.bands) if (!b.reps.t0) b.reps.t0 = performance.now();
  }
};

function sizeCanvas() {
  const dpr = Math.min(3, window.devicePixelRatio || 1);
  for (const id of ['cv-bars', 'cv-wave']) { const c = $(id), base = parseInt(c.dataset.h, 10); c.style.height = base + 'px'; const w = Math.round(c.clientWidth * dpr), h = Math.round(base * dpr); if (w && (c.width !== w || c.height !== h)) { c.width = w; c.height = h; } c._dpr = dpr; }
}
function draw() {
  requestAnimationFrame(draw);
  if (state.tab !== 'live' || document.hidden) return;
  const b = sel(), scale = SCALES[state.scaleI];
  const cb = $('cv-bars'), g = cb.getContext('2d'), dpr = cb._dpr || 1, W = cb.width, H = cb.height; g.clearRect(0, 0, W, H);
  const shown = state.mode === 'hopit' ? state.bands.filter((x) => x.connected).slice(0, 2) : (b ? [b] : []);
  const nch = state.nch, groups = Math.max(1, shown.length), gw = W / (nch * groups + (groups - 1) * 0.6), top = 8 * dpr, bot = 20 * dpr;
  g.font = (11 * dpr) + 'px sans-serif'; g.textAlign = 'center';
  g.strokeStyle = '#232D3A'; g.lineWidth = dpr; for (let j = 0; j <= 2; j++) { const y = top + (H - top - bot) * j / 2; g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke(); }
  shown.forEach((x, gi) => {
    for (let k = 0; k < nch; k++) {
      const v = Math.min(1, x.force[k] / scale), x0 = (gi * (nch + 0.6) + k) * gw + gw * 0.14, bw = gw * 0.72, h = Math.max(2 * dpr, v * (H - top - bot));
      g.fillStyle = x.stuck[k] ? '#3A4656' : (gi === 0 ? '#00B0F0' : '#F4F7FA'); g.fillRect(x0, H - bot - h, bw, h);
      g.fillStyle = '#9FB3C8'; g.fillText(String(k + 1), x0 + bw / 2, H - 5 * dpr);
    }
  });
  if (b) { let over = false; for (let k = 0; k < nch; k++) if (b.force[k] > scale) over = true; b.over = over ? b.over + 1 : 0; if (b.over > 8 && !state.scaleLock && state.scaleI < SCALES.length - 1) { state.scaleI++; b.over = 0; $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; } }
  const cw = $('cv-wave'), w = cw.getContext('2d'), W2 = cw.width, H2 = cw.height; w.clearRect(0, 0, W2, H2);
  if (b) {
    const rowH = H2 / nch, amp = scale * 3; w.lineWidth = dpr; w.font = (11 * dpr) + 'px sans-serif'; w.textAlign = 'left';
    for (let k = 0; k < nch; k++) {
      const mid = rowH * (k + 0.5); w.strokeStyle = b.stuck[k] ? '#5B6B7E' : '#00B0F0'; w.beginPath();
      const L = b.wlen, step = Math.max(1, Math.floor(L / (W2 / dpr)));
      for (let i = 0, px = 0; i < L; i += step, px++) { const v = b.wave[k * L + (b.wpos + i) % L], y = mid - Math.max(-1, Math.min(1, v / amp)) * rowH * 0.48, xx = px * step * W2 / L; if (i === 0) w.moveTo(xx, y); else w.lineTo(xx, y); }
      w.stroke(); w.fillStyle = '#9FB3C8'; w.fillText(String(k + 1), 4 * dpr, mid - rowH * 0.28);
    }
  }
}
let lastTick = performance.now(), wake = null;
setInterval(() => {
  const now = performance.now(), sec = (now - lastTick) / 1000; lastTick = now;
  for (const b of state.bands) b.tick(sec);
  const b = sel(); ui.live(); ui.rec();
  $('k-arr').textContent = b && b.arr !== null ? (b.arr * 100).toFixed(b.arr > 0.995 ? 0 : 1) + '%' : '–';
  $('k-fps').textContent = b && b.fps ? b.fps : '–'; $('k-bat').textContent = b && b.bat ? b.bat.toFixed(2) + 'V' : '–'; $('k-lost').textContent = b ? b.lost : '–';
  const chips = $('chips'); if (chips.children.length !== state.nch) { chips.innerHTML = ''; chips.style.gridTemplateColumns = 'repeat(' + state.nch + ',minmax(0,1fr))'; for (let k = 0; k < state.nch; k++) { const c = document.createElement('div'); c.className = 'chip'; chips.appendChild(c); } }
  for (let k = 0; k < state.nch; k++) { const c = chips.children[k], live = b && b.streaming(); c.className = 'chip' + (live ? (b.stuck[k] ? ' bad' : ' ok') : ''); c.textContent = live ? (b.stuck[k] ? '안 닿음' : '닿음') : String(k + 1); }
  if (b && b.imu.fps) { $('imu-card').hidden = false; $('i-acc').textContent = b.imu.acc.toFixed(2) + ' g'; $('i-gyr').textContent = b.imu.gyr.toFixed(0) + ' °/s'; $('i-fps').textContent = b.imu.fps; $('imu-note').textContent = b.imu.acc > 0.4 && b.imu.acc < 3 ? '' : '값이 이상하면 형식 확인 필요'; }
  if (state.mode === 'hopit' && b) { const r = b.reps; $('h-reps').textContent = r.n; $('h-set').textContent = r.set; const s = Math.floor((now - r.t0) / 1000); $('h-time').textContent = Math.floor(s / 60) + ':' + String(s % 60).padStart(2, '0'); $('h-sets').textContent = r.sets.map((x) => x.set + '세트 ' + x.n + '회 · 평균 ' + x.mean.toFixed(0) + ' µV · ' + x.sec.toFixed(0) + '초').join('\n'); $('h-sets').style.whiteSpace = 'pre-line'; }
  if (state.tab === 'ctl') ui.proto();
  const any = state.bands.some((x) => x.streaming());
  if (any && !wake && navigator.wakeLock) navigator.wakeLock.request('screen').then((l) => { wake = l; l.addEventListener('release', () => { wake = null; }); }).catch(() => {});
  if (!any && wake) { wake.release().catch(() => {}); wake = null; }
}, 500);

/* ---------- 버튼 ---------- */
function cmds(id) { return $(id).value.split(',').map((s) => s.trim()).filter(Boolean); }
$('btn-scan').addEventListener('click', scan);
$('btn-demo').addEventListener('click', startDemo);
$('btn-start').addEventListener('click', () => { const b = sel(); if (!b) return; const on = b.streaming(); (on ? cmds('cmd-stop') : cmds('cmd-start')).forEach((c) => b.send(c)); if (!on) { b.lastSeq = -1; if (!b.reps.t0) b.reps.t0 = performance.now(); } });
$('btn-rest').addEventListener('click', () => { const b = sel(); if (!b || !b.streaming()) { toast('측정 중일 때 눌러 주세요'); return; } b.restMeas = { n: 0, sum: new Float64Array(NCH) }; toast('2초 동안 힘을 빼고 계세요'); });
$('btn-mark').addEventListener('click', () => { const on = state.bands.filter((b) => b.rec); if (!on.length) { toast('기록 중일 때만 표시가 남습니다'); return; } on.forEach((b) => b.rec.markers.push({ idx: b.rec.idx0 < 0 ? 0 : b.idx - b.rec.idx0, label: '표시 ' + (b.rec.markers.length + 1), wall: Date.now() })); toast('표시를 남겼습니다'); });
$('btn-set').addEventListener('click', () => { const b = sel(); if (b) b.endSet(); });
$('btn-scale-up').addEventListener('click', () => { state.scaleLock = true; state.scaleI = Math.min(SCALES.length - 1, state.scaleI + 1); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; });
$('btn-scale-dn').addEventListener('click', () => { state.scaleLock = true; state.scaleI = Math.max(0, state.scaleI - 1); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; });
$('btn-rec').addEventListener('click', recToggle);
$('btn-send').addEventListener('click', () => { const b = sel(), s = $('cmd-in').value.trim(); if (!b) { toast('연결된 밴드가 없습니다'); return; } if (s) { b.send(s); $('cmd-in').value = ''; } });
$('cmd-in').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('btn-send').click(); });
document.querySelectorAll('[data-cmd]').forEach((el) => el.addEventListener('click', () => { const b = sel(); if (!b) { toast('연결된 밴드가 없습니다'); return; } b.send(el.dataset.cmd); }));
document.querySelectorAll('nav button').forEach((el) => el.addEventListener('click', () => ui.tab(el.dataset.tab)));
$('mode-pai').addEventListener('click', () => ui.mode('pai')); $('mode-hopit').addEventListener('click', () => ui.mode('hopit'));
$('sel-hw').addEventListener('change', (e) => { state.hw = e.target.value; save(); });
$('sel-gain').addEventListener('change', (e) => { state.gain = parseInt(e.target.value, 10); const b = sel(); if (b && b.connected) b.send('g' + state.gain); save(); });
$('sel-nch').addEventListener('change', (e) => { state.nch = parseInt(e.target.value, 10); save(); });
window.addEventListener('resize', sizeCanvas);
function save() { try { localStorage.setItem('rb', JSON.stringify({ hw: state.hw, gain: state.gain, nch: state.nch, start: $('cmd-start').value, stop: $('cmd-stop').value })); } catch (e) { /* 저장 못 해도 동작 */ } }
['cmd-start', 'cmd-stop'].forEach((id) => $(id).addEventListener('change', save));
(function init() {
  try { const s = JSON.parse(localStorage.getItem('rb') || '{}'); if (s.hw) { state.hw = s.hw; $('sel-hw').value = s.hw; } if (s.gain) { state.gain = s.gain; $('sel-gain').value = String(s.gain); } if (s.nch) { state.nch = s.nch; $('sel-nch').value = String(s.nch); } if (s.start) $('cmd-start').value = s.start; if (s.stop) $('cmd-stop').value = s.stop; } catch (e) { /* 처음 */ }
  const note = $('envnote'), ios = /iPhone|iPad|iPod/.test(navigator.userAgent) || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);
  if (!navigator.bluetooth) { note.hidden = false; note.innerHTML = ios ? '<b>이 브라우저에서는 밴드 연결이 안 됩니다.</b> 아이폰은 App Store에서 <b>Bluefy</b>(무료)를 깔고, 그 안에서 이 주소를 열어 주세요. 지금은 「밴드 없이 보기」만 됩니다.' : '<b>이 브라우저에서는 밴드 연결이 안 됩니다.</b> 안드로이드 크롬 · 삼성 인터넷, PC 크롬 · 엣지에서 열어 주세요. 지금은 「밴드 없이 보기」만 됩니다.'; }
  else if (!window.isSecureContext) { note.hidden = false; note.innerHTML = '<b>https 주소로 열어야 밴드를 찾을 수 있습니다.</b>'; }
  ui.bands(); ui.recs(); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; sizeCanvas(); requestAnimationFrame(draw);
  if ('serviceWorker' in navigator && location.protocol === 'https:') navigator.serviceWorker.register('sw.js').catch(() => {});
})();
window.__rb = { state, Band, Parser };
