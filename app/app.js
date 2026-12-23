'use strict';
/* Rehabit Band 앱 v0.2 — 밴드 연결(Web Bluetooth, Nordic UART) · 실시간 보기 · 조작 · 기록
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
      this.h.onEmg(this.seqLE === false ? hi : lo, ch, this.seqLE !== null, b[i + 6] & 0x0F);
    } else if (t === 0x5B) {
      this.h.onImu(new DataView(b.buffer, b.byteOffset + i, FRAME));
    }
  }
  char(c) {
    if (c === 10 || c === 13) { if (this.text) { this.h.onText(this.text); this.text = ''; } }
    else if (c >= 32 && c < 127) { this.text += String.fromCharCode(c); if (this.text.length > 3000) this.text = ''; }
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
    this.parser = new Parser({ onEmg: (s, c, ok, fl) => this.onEmg(s, c, ok, fl), onImu: (d) => this.onImu(d), onText: (t) => this.onText(t), onProto: () => ui.proto() });
    this.rx = 0; this.lost = 0; this.lastSeq = -1; this.idx = 0; this.lastRxAt = 0;
    this.winRx = 0; this.winLost = 0; this.fps = 0; this.arr = null; this.bat = null; this.slow = false;
    this.imu = { n: 0, fps: 0, win: 0, acc: null, gyr: null, a: [0, 0, 0], g: [0, 0, 0] };
    this.force = new Float32Array(NCH); this.pk = new Float32Array(NCH); this.stuck = new Uint8Array(NCH); this.stuckN = new Int32Array(NCH); this.prevCode = new Int32Array(NCH);
    this.rec = null; this.wq = Promise.resolve(); this.lab = null;
    this.flags = 0; this.markBit = -1; this.marksSeen = 0; this.syncBit = -1; this.syncEdges = 0; this.syncAt = 0;
    this.gain = null; this.vref = null; this.fw = ''; this.adc = ''; this.board = ''; this.batPct = null; this.chg = false; this.batLow = false;
    this.card = { on: false, sec: 0, lost: 0, err: 0, file: '', at: 0, known: false }; this.dc = null; this.check = null; this.radioSkip = null; this.rate = null;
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
  lsb() { return (this.vref || (state.hw === '1299' ? 4.5 : 2.4)) / (this.gain || state.gain) / 8388608 * 1e6; }
  onEmg(seq, code, seqOk, fl) {
    this.flags = fl;
    const mk = (fl >> 1) & 1, sy = fl & 1;
    if (mk !== this.markBit) { if (this.markBit !== -1) this.marksSeen++; this.markBit = mk; }
    this.rx++; this.winRx++; this.lastRxAt = performance.now();
    let gap = 1;
    if (seqOk && this.lastSeq >= 0) { gap = (seq - this.lastSeq) & 0xFFFF; if (gap === 0 || gap > 30000) gap = 1; if (gap > 1) { this.lost += gap - 1; this.winLost += gap - 1; } }
    this.lastSeq = seq; this.idx += gap;
    if (sy !== this.syncBit) {
      if (this.syncBit !== -1) { this.syncEdges++; this.syncAt = this.lastRxAt; const r = this.rec; if (r && r.idx0 >= 0 && r.markers.length < 5000) r.markers.push({ idx: this.idx - r.idx0, label: sy ? 'sync1' : 'sync0', wall: Date.now() }); }
      this.syncBit = sy;
    }
    const lsb = this.lsb(), z = this.z, hp = this.hp, nt = this.nt, W = this.winN, pos = this.sqPos;
    const putWave = (++this.wcnt >= this.wdec); if (putWave) this.wcnt = 0;
    const lab = this.lab && this.idx >= this.lab.from ? this.lab : null;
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
      if (lab) lab.sum[k] += f;
      if (k < state.nch) agg += f;
      if (putWave) this.wave[k * this.wlen + this.wpos] = w;
    }
    if (lab) lab.n++;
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
    r.peak = Math.max(r.peak * Math.exp(-dt / 8), a); r.sum += a; r.cnt++; this.total = a;
    if (!r.up && a > 0.45 * r.peak && a > 5) { r.up = true; r.tUp = this.idx; }
    else if (r.up && a < 0.2 * r.peak) { r.up = false; if ((this.idx - r.tUp) / this.fs >= 0.4) r.n++; }
  }
  endSet() {
    const r = this.reps; r.sets.push({ set: r.set, n: r.n, mean: r.cnt ? r.sum / r.cnt : 0, sec: (performance.now() - r.t0) / 1000 });
    r.set++; r.n = 0; r.sum = 0; r.cnt = 0; r.up = false; r.t0 = performance.now();
  }
  onImu(d) {            // T1 펌웨어: 01 00 | 회전 xyz | 가속도 xyz | 온도 (int16, 낮은 바이트 먼저)
    const im = this.imu; im.n++; im.win++;
    const raw = [0, 1, 2, 3, 4, 5].map((j) => d.getInt16(6 + j * 2, true));
    im.g = [raw[0] * 0.035, raw[1] * 0.035, raw[2] * 0.035]; im.a = [raw[3] * 0.000122, raw[4] * 0.000122, raw[5] * 0.000122];
    im.acc = Math.hypot(im.a[0], im.a[1], im.a[2]); im.gyr = Math.hypot(im.g[0], im.g[1], im.g[2]);
    const r = this.rec; if (r && r.idx0 >= 0 && r.imu.length < 7 * 70000) r.imu.push(this.idx - r.idx0, raw[0], raw[1], raw[2], raw[3], raw[4], raw[5]);
  }
  onText(t) {
    ui.log(this.name + ' ← ' + t);
    let m;
    if (t.startsWith('#BAT ')) { try { const j = JSON.parse(t.slice(5)); this.bat = j.v; this.batPct = j.pct; this.chg = !!j.chg; this.batLow = !!j.low; const c = this.card; c.known = 'sd_err' in j; c.on = !!j.rec; c.sec = j.rec_s || 0; c.lost = j.rec_lost || 0; c.err = j.sd_err || 0; c.at = Date.now(); } catch (e) { /* 잘린 줄 */ } }
    else if (t.startsWith('#DC ')) { try { this.dc = JSON.parse(t.slice(4)); ui.dc(); } catch (e) { /* 잘린 줄 */ } }
    else if (t.startsWith('#JSON ')) { try { this.check = JSON.parse(t.slice(6)); toast('자체 점검 결과가 도착했습니다. 아래 글에서 확인하세요'); } catch (e) { /* 잘린 줄 */ } }
    else if ((m = /^# gain = (\d+)/.exec(t))) { this.gain = parseInt(m[1], 10); if (this === sel()) $('sel-gain').value = String(this.gain); }
    else if ((m = /^# vref = ([0-9.]+)/.exec(t))) { this.vref = parseFloat(m[1]); }
    else if ((m = /^# rate = (\d+)/.exec(t))) { this.rate = parseInt(m[1], 10); }
    else if ((m = /^# ADC (ADS\d+)/.exec(t))) { this.adc = m[1]; }
    else if ((m = /^# board ([^,]+)/.exec(t))) { this.board = m[1].trim(); }
    else if ((m = /^# channels used = (\d)/.exec(t))) { this.nch = parseInt(m[1], 10); if (this === sel() && this.nch >= 1) { state.nch = this.nch; $('sel-nch').value = String(this.nch); } }
    else if ((m = /^# (rehabit-emg.*)/.exec(t))) { this.fw = m[1].trim(); }
    else if ((m = /^# battery line = ([0-9.]+) V \(about (\d+) %\), charging = (yes|no)/.exec(t))) { this.bat = parseFloat(m[1]); this.batPct = parseInt(m[2], 10); this.chg = m[3] === 'yes'; }
    else if ((m = /^# card recording = (?:ON (\S+?),? (\d+) s, lost (\d+)|off)/.exec(t))) { const c = this.card; c.known = true; c.on = !!m[1]; c.at = Date.now(); if (m[1]) { c.file = m[1]; c.sec = parseInt(m[2], 10); c.lost = parseInt(m[3], 10); } }
    else if ((m = /^# rec ON (\S+)/.exec(t))) { const c = this.card; c.known = true; c.on = true; c.file = m[1].replace(/,$/, ''); c.sec = 0; c.lost = 0; c.err = 0; c.at = Date.now(); toast('카드 기록을 시작했습니다'); }
    else if (/^# rec OFF/.test(t)) { this.card.on = false; this.card.at = Date.now(); toast('카드 기록을 닫았습니다'); }
    else if (/^# rec: /.test(t)) { toast('카드: ' + CARD_MSG(t.slice(7))); }
    else if (/^# busy: recording/.test(t)) { toast('카드 기록 중에는 측정 설정을 바꿀 수 없습니다'); }
    else if ((m = /frames skipped \(radio too slow\) = (\d+)/.exec(t))) { this.radioSkip = parseInt(m[1], 10); }
    else if ((m = /bat[^0-9]{0,12}([0-9]\.[0-9]+)/i.exec(t))) this.bat = parseFloat(m[1]);
    if (this === sel() && state.tab === 'link') ui.bandsSoon();
  }
  tick(sec) {
    const tot = this.winRx + this.winLost;
    this.fps = Math.round(this.winRx / sec); this.arr = tot ? this.winRx / tot : null;
    const est = tot / sec;
    if (tot > 20) { const cand = [2000, 1000, 500, 250, 200, 125, 100].reduce((p, c) => Math.abs(c - est) < Math.abs(p - est) ? c : p); if (cand !== this.fs && Math.abs(cand - est) / cand < 0.12) { if (this.fsCand === cand) this.setFs(cand); this.fsCand = cand; } else this.fsCand = null; }
    const hs = this.hist || (this.hist = []); hs.push([this.winRx, this.winLost]); if (hs.length > 10) hs.shift();
    let hr = 0, hl = 0; for (const x of hs) { hr += x[0]; hl += x[1]; }
    this.slow = hs.length >= 10 && this.fs >= 1000 && hr > 0 && hr / (hr + hl) < 0.97;
    this.winRx = 0; this.winLost = 0; this.imu.fps = Math.round(this.imu.win / sec); this.imu.win = 0;
  }
  streaming() { return performance.now() - this.lastRxAt < 600; }
  /* --- 기록 --- */
  recStart(label, kind) { this.rec = { label, kind: kind || 'free', t0: Date.now(), idx0: -1, n: 0, chunks: [], cur: new Int32Array(9 * 4096), fs: this.fs, lsb: this.lsb(), gain: this.gain || state.gain, hw: this.adc ? this.adc.replace('ADS', '') : state.hw, lost0: this.lost, markers: [], segs: [], imu: [] }; }
  recPush(code) {
    const r = this.rec, o = (r.n % 4096) * 9; if (r.idx0 < 0) { r.idx0 = this.idx; r.lost0 = this.lost; } r.cur[o] = this.idx - r.idx0; for (let k = 0; k < NCH; k++) r.cur[o + 1 + k] = code[k];
    r.n++; if (r.n % 4096 === 0) { r.chunks.push(r.cur); r.cur = new Int32Array(9 * 4096); }
    if (r.n >= REC_MAX) { if (col.on) colStop(true); else recToggle(); }
  }
  recPos() { const r = this.rec; return r && r.idx0 >= 0 ? this.idx - r.idx0 : 0; }
  recStop() {
    const r = this.rec; if (!r) return null; this.rec = null;
    const tail = r.cur.subarray(0, (r.n % 4096) * 9);
    return { label: r.label, kind: r.kind, band: this.name, fw: this.fw, t0: r.t0, n: r.n, fs: r.fs, lsb: r.lsb, gain: r.gain, hw: r.hw, lost: this.lost - r.lost0, markers: r.markers, segs: r.segs, imuN: r.imu.length / 7, imu: new Blob([new Int32Array(r.imu)], { type: 'application/octet-stream' }), bin: new Blob([...r.chunks, tail], { type: 'application/octet-stream' }) };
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
        if (this.rxc.writeValueWithoutResponse && !this.noWnr) { try { await this.rxc.writeValueWithoutResponse(part); continue; } catch (e) { this.noWnr = true; } }
        await this.rxc.writeValue(part);
      }
    }).catch((e) => ui.log('보내기 실패: ' + e.message));
  }
  hello() { this.send('T' + Math.floor(Date.now() / 1000)); this.send('v'); this.send('bat'); }
  startStop() {
    const on = this.streaming(); (on ? cmds('cmd-stop') : cmds('cmd-start')).forEach((c) => this.send(c));
    if (!on) { this.lastSeq = -1; if (!this.reps.t0) this.reps.t0 = performance.now(); }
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
    if (this.retries++ < 5) { toast(this.name + ' 연결이 끊겨 다시 잇는 중'); setTimeout(() => { if (this.gone) return; this.open().then(() => { toast(this.name + ' 다시 연결됨'); this.hello(); ui.bands(); autoStart(this); }).catch(() => this.onDisc()); }, 1500); }
    else toast(this.name + ' 연결이 끊겼습니다. 밴드 찾기를 다시 눌러 주세요');
  }
  remove() { this.gone = true; if (this.kind === 'demo') clearInterval(this.timer); else { try { this.dev.gatt.disconnect(); } catch (e) { /* 이미 끊김 */ } } this.connected = false; }
}
const CARD_MSG = (s) => (/no memory card/.test(s) ? '카드를 찾지 못했습니다. FAT32로 포맷된 카드인지 확인하세요' : /cannot create/.test(s) ? '파일을 만들지 못했습니다' : /not enough memory/.test(s) ? '밴드 메모리가 모자랍니다' : /not recording/.test(s) ? '기록하고 있지 않습니다' : s);
const CARD_ERR = { 2: '카드를 찾지 못함 (FAT32 확인)', 3: '파일을 만들지 못함', 4: '밴드 메모리 부족' };

/* ---------- 가짜 밴드(밴드 없이 보기): T1i 펌웨어와 같은 형식으로 답함 ---------- */
function demoSay(b, s) { b.parser.feed(enc.encode(s + '\r\n')); }
function demoBat(b) { demoSay(b, '#BAT {"v":3.92,"pct":62,"chg":0,"low":0,"up":' + Math.round(performance.now() / 1000) + ',"rec":' + (b.demoRec ? 1 : 0) + (b.demoRec ? ',"rec_s":' + Math.round((performance.now() - b.demoRec) / 1000) + ',"rec_lost":0' : '') + ',"sd_err":0}'); }
function demoCmd(b, s) {
  if (s === 'b') b.demoOn = !b.demoOn;
  else if (s === 'v') ['# rehabit-emg-v2.1 fw T1i 2026-12-23 (demo)', '# board v2.1, chip ESP32-S3', '# ADC ADS1298 (id 0x92)', '# gain = 12', '# vref = 2.40', '# rate = ' + Math.round(1000 / b.demoDec) + ' frames/s', '# channels used = 8', '# card recording = off', '# bluetooth = demo, linked, frames skipped (radio too slow) = 0'].forEach((x) => demoSay(b, x));
  else if (s === 'bat' || s === 'rec') demoBat(b);
  else if (s === 'rec1') { b.demoRec = performance.now(); demoSay(b, '# rec ON /rec/REC_0001.BIN'); demoBat(b); }
  else if (s === 'rec0') { b.demoRec = 0; demoSay(b, '# rec OFF /rec/REC_0001.BIN, 0 s, 0 bytes'); demoBat(b); }
  else if (s === 'mark') { b.demoMark ^= 2; demoSay(b, '# mark'); }
  else if (s === 'dc') demoSay(b, '#DC {"ok":1,"gain":12,"range_mV":200.0,"bias_fb":1,"mean_mV":[1.2,-3.4,0.8,2.1,-0.5,4.0,-1.1,0.3],"ripple_uV":[5.1,4.8,6.0,5.5,4.9,7.2,5.0,5.3],"stuck":[0,0,0,0,0,0,0,0]}');
  else if (/^imu[01]$/.test(s)) { b.demoImu = s === 'imu1'; demoSay(b, b.demoImu ? '# imu = ON' : '# imu = OFF'); }
  else if (/^d\d+$/.test(s)) { b.demoDec = Math.max(1, parseInt(s.slice(1), 10)); demoSay(b, '# rate = ' + Math.round(1000 / b.demoDec) + ' frames/s (every ' + b.demoDec + ')'); }
  else if (/^g\d+$/.test(s)) { demoSay(b, '# gain = ' + s.slice(1)); demoSay(b, '# vref = 2.40'); }
  else if (/^T\d+$/.test(s)) demoSay(b, '# time set');
}
const DEMO_PAT = (i) => Array.from({ length: NCH }, (_, k) => 0.12 + 0.88 * Math.pow(Math.max(0, Math.cos((k - (i * 3) % NCH) * Math.PI / NCH * (1.2 + (i % 3) * 0.5))), 2));
function startDemo() {
  if (state.bands.length >= MAX_BANDS) { toast('밴드는 4개까지입니다'); return; }
  const b = new Band('데모 밴드 ' + (state.bands.filter((x) => x.kind === 'demo').length + 1), 'demo');
  b.connected = true; b.demoOn = false; b.demoDec = 1; b.demoSeq = 0; b.demoT = 0; b.demoMark = 0; b.demoRec = 0; b.demoGest = -1; b.demoPat = DEMO_PAT(b.id);
  let last = performance.now();
  b.timer = setInterval(() => {
    const now = performance.now(); let n = Math.min(400, Math.round(now - last)); last = now;
    if (!b.demoOn) return;
    const out = new Uint8Array((Math.ceil(n / b.demoDec) + Math.ceil(n / 20) + 3) * FRAME); let o = 0; const lsb = b.lsb();
    const xorEnd = (p) => { let x = 0; for (let k = 2; k < 31; k++) x ^= out[p + k]; out[p + 31] = x; };
    for (let j = 0; j < n; j++) {
      const t = (b.demoT++) / 1000;
      const guided = b.demoGest !== -1, ph = t % 4;
      const env = guided ? (b.demoGest >= 0 ? 1 : 0) : (ph > 1 && ph < 2.6 ? Math.sin(Math.PI * (ph - 1) / 1.6) : 0);
      const pat = guided && b.demoGest >= 0 ? DEMO_PAT(b.demoGest + 1) : b.demoPat;
      if (b.demoImu && b.demoT % 20 === 0) {
        out.fill(0, o, o + FRAME); out[o] = 0xA5; out[o + 1] = 0x5B; out[o + 2] = b.demoSeq & 255; out[o + 3] = (b.demoSeq >> 8) & 255; out[o + 4] = 1;
        const v = [env * 900 * Math.sin(t * 9), 120 * Math.sin(t * 2), 60 * Math.cos(t * 3), Math.round(2600 * Math.sin(t * 0.8)), Math.round(1800 * Math.cos(t * 0.6)), 7600, 2400];
        for (let i = 0; i < 7; i++) { const w = Math.round(v[i]) & 0xFFFF; out[o + 6 + 2 * i] = w & 255; out[o + 7 + 2 * i] = w >> 8; }
        xorEnd(o); o += FRAME;
      }
      if (b.demoT % b.demoDec) continue;
      out[o] = 0xA5; out[o + 1] = 0x5A; out[o + 2] = b.demoSeq & 255; out[o + 3] = (b.demoSeq >> 8) & 255; b.demoSeq = (b.demoSeq + 1) & 0xFFFF;
      out[o + 4] = 0xC0; out[o + 5] = 0; out[o + 6] = b.demoMark | (b.demoRec ? 4 : 0);
      for (let k = 0; k < NCH; k++) {
        const g = (Math.random() + Math.random() + Math.random() + Math.random() - 2) * 1.73;
        const uv = g * (4 + 120 * env * pat[k]) + 3 * Math.sin(2 * Math.PI * 60 * t) + 300;
        let c = Math.round(uv / lsb); if (c < 0) c += 0x1000000;
        out[o + 7 + k * 3] = (c >> 16) & 255; out[o + 8 + k * 3] = (c >> 8) & 255; out[o + 9 + k * 3] = c & 255;
      }
      xorEnd(o); o += FRAME;
    }
    if (o) b.parser.feed(out.subarray(0, o));
  }, 50);
  state.bands.push(b); state.sel = b; ui.bands(); b.hello(); autoStart(b);
}

/* ---------- 상태 ---------- */
const state = { bands: [], sel: null, mode: 'pai', hw: '1298', gain: 12, nch: 8, scaleI: 3, scaleLock: false, tab: 'link' };
const sel = () => (state.sel && state.bands.includes(state.sel) ? state.sel : (state.sel = state.bands[0] || null));
function autoStart(b) {
  if (!$('opt-auto').checked) return;
  setTimeout(() => { if (b.connected && !b.gone && !b.streaming()) { b.startStop(); if (state.tab === 'link') ui.tab('live'); } }, 1600);
}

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
  state.bands.push(b); state.sel = b; ui.bands(); toast(b.name + ' 연결됨'); b.hello(); autoStart(b);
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
const csvSafe = (s) => String(s).replace(/[,\r\n"]/g, ' ');
async function recCsv(rec) {
  const a = new Int32Array(await rec.bin.arrayBuffer()), segs = rec.segs || [], parts = ['t_s,idx,ch1_uV,ch2_uV,ch3_uV,ch4_uV,ch5_uV,ch6_uV,ch7_uV,ch8_uV,label\n'];
  let s = '', si = 0;
  for (let i = 0, r = 0; i < a.length; i += 9, r++) {
    const idx = a[i]; while (si < segs.length && idx >= segs[si].i1) si++;
    s += (idx / rec.fs).toFixed(4) + ',' + idx;
    for (let k = 1; k <= 8; k++) s += ',' + (a[i + k] * rec.lsb).toFixed(2);
    s += ',' + (si < segs.length && idx >= segs[si].i0 ? csvSafe(segs[si].label) : '') + '\n'; if (r % 5000 === 4999) { parts.push(s); s = ''; }
  }
  parts.push(s);
  if (rec.markers.length) parts.push('# markers\n' + rec.markers.map((m) => '# ' + (m.idx / rec.fs).toFixed(3) + ',' + csvSafe(m.label)).join('\n') + '\n');
  return new Blob(parts, { type: 'text/csv' });
}
async function imuCsv(rec) {
  const a = new Int32Array(await rec.imu.arrayBuffer()), parts = ['t_s,idx,gyro_x_dps,gyro_y_dps,gyro_z_dps,acc_x_g,acc_y_g,acc_z_g\n']; let s = '';
  for (let i = 0; i < a.length; i += 7) { s += (a[i] / rec.fs).toFixed(4) + ',' + a[i]; for (let k = 1; k <= 3; k++) s += ',' + (a[i + k] * 0.035).toFixed(2); for (let k = 4; k <= 6; k++) s += ',' + (a[i + k] * 0.000122).toFixed(4); s += '\n'; }
  parts.push(s); return new Blob(parts, { type: 'text/csv' });
}
function recToggle() {
  if (col.on) { toast('수집 중에는 수집을 먼저 끝내 주세요'); return; }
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
function markAll(label) {
  let n = 0;
  for (const b of state.bands) {
    if (!b.connected) continue;
    if (b.rec) { b.rec.markers.push({ idx: b.recPos(), label: label || '표시 ' + (b.rec.markers.filter((m) => !/^sync/.test(m.label)).length + 1), wall: Date.now() }); n++; }
    if (b.streaming() || b.card.on) { b.send('mark'); n++; }
  }
  return n;
}

/* ---------- 동작 수집 ---------- */
const col = { on: false, cfg: { gestures: [['주먹 쥐기', true], ['손 펴기', true], ['손목 굽히기', true], ['손목 젖히기', true], ['엄지와 검지 집기', false]], hold: 3, rest: 3, reps: 5, shuffle: false, imu: true, card: false }, plan: [], i: -1, tEnd: 0, tLen: 0, timer: 0, acc: null, ac: null, last: null };
const colPicked = () => col.cfg.gestures.filter((g) => g[1]).map((g) => g[0]);
function beep(f, ms) { try { const ac = col.ac; if (!ac) return; const o = ac.createOscillator(), g = ac.createGain(); o.frequency.value = f; g.gain.setValueAtTime(0.0001, ac.currentTime); g.gain.exponentialRampToValueAtTime(0.25, ac.currentTime + 0.01); g.gain.exponentialRampToValueAtTime(0.0001, ac.currentTime + ms / 1000); o.connect(g).connect(ac.destination); o.start(); o.stop(ac.currentTime + ms / 1000 + 0.02); } catch (e) { /* 소리 없이 진행 */ } }
function colStart() {
  const c = col.cfg, gs = colPicked(), live = state.bands.filter((b) => b.connected && b.streaming());
  if (!gs.length) { toast('동작을 하나 이상 골라 주세요'); return; }
  if (!live.length) { toast('밴드를 연결하고 측정을 시작한 뒤에 눌러 주세요'); return; }
  if (state.bands.some((b) => b.rec)) { toast('폰 기록을 먼저 끝내 주세요'); return; }
  try { col.ac = col.ac || new (window.AudioContext || window.webkitAudioContext)(); col.ac.resume(); } catch (e) { col.ac = null; }
  col.plan = [{ type: 'ready', label: '', sec: 3 }];
  for (let r = 0; r < c.reps; r++) {
    const order = gs.map((g, i) => i); if (c.shuffle) for (let i = order.length - 1; i > 0; i--) { const j = Math.floor(Math.random() * (i + 1)); [order[i], order[j]] = [order[j], order[i]]; }
    for (const gi of order) { if (col.plan.length > 1) col.plan.push({ type: 'rest', label: '쉬기', sec: c.rest }); col.plan.push({ type: 'hold', label: gs[gi], gi, sec: c.hold }); }
  }
  col.plan.push({ type: 'rest', label: '쉬기', sec: Math.min(2, c.rest) });
  col.acc = {}; col.bands = live; col.on = true; col.i = -1; col.holds = col.plan.filter((p) => p.type === 'hold').length; col.done = 0;
  const label = '수집 ' + gs.length + '동작 x ' + c.reps + '회';
  for (const b of live) { if (c.imu) b.send('imu1'); if (c.card && b.card.known && !b.card.on) b.send('rec1'); b.recStart(label, 'collect'); }
  $('cue').hidden = false; colNext(); col.timer = setInterval(colTick, 100);
}
function colSeg(end) {
  for (const b of col.bands) {
    const r = b.rec; if (!r) continue; const pos = b.recPos();
    if (r.segs.length && r.segs[r.segs.length - 1].i1 < 0) r.segs[r.segs.length - 1].i1 = pos;
    if (b.lab) { const L = b.lab; if (b === col.bands[0] && L.n > 0) { const a = col.acc[L.name] || (col.acc[L.name] = { sum: new Float64Array(NCH), n: 0 }); for (let k = 0; k < NCH; k++) a.sum[k] += L.sum[k]; a.n += L.n; } b.lab = null; }
    if (b.kind === 'demo') b.demoGest = end ? -1 : -2;
  }
}
function colNext() {
  colSeg(false); col.i++;
  if (col.i >= col.plan.length) { colStop(false); return; }
  const p = col.plan[col.i], nx = col.plan.slice(col.i + 1).find((q) => q.type === 'hold');
  if (p.type !== 'ready') for (const b of col.bands) {
    const r = b.rec; if (!r) continue; const pos = b.recPos();
    r.segs.push({ label: p.label, i0: pos, i1: -1 }); r.markers.push({ idx: pos, label: p.label, wall: Date.now() });
    b.lab = { name: p.label, from: b.idx + Math.round(0.5 * b.fs), sum: new Float64Array(NCH), n: 0 };
    if (b.kind === 'demo') b.demoGest = p.type === 'hold' ? p.gi : -2;
    if (p.type === 'hold') b.send('mark');
  }
  if (p.type === 'hold') col.done++;
  col.tLen = p.sec * 1000; col.tEnd = performance.now() + col.tLen;
  $('cue').classList.toggle('hold', p.type === 'hold');
  $('cue-phase').textContent = p.type === 'hold' ? '지금' : p.type === 'rest' ? '쉬기' : '준비';
  $('cue-name').textContent = p.type === 'hold' ? p.label : '힘을 빼고 계세요';
  $('cue-next').textContent = p.type === 'hold' ? '' : (nx ? '다음 동작: ' + nx.label : '곧 끝납니다');
  $('cue-prog').textContent = col.done + ' / ' + col.holds;
  beep(p.type === 'hold' ? 880 : 440, p.type === 'hold' ? 160 : 90); colTick();
}
function colTick() {
  if (!col.on) return;
  const left = col.tEnd - performance.now();
  if (left <= 0) { colNext(); return; }
  $('cue-sec').textContent = Math.ceil(left / 1000);
  $('cue-bar').firstElementChild.style.width = (100 * (1 - left / col.tLen)).toFixed(1) + '%';
  if (!col.bands.some((b) => b.connected && b.streaming()) && performance.now() - col.t0 > 1500) { colStop(true); toast('밴드 신호가 끊겨 수집을 멈췄습니다. 여기까지는 저장했습니다'); }
}
function colStop(early) {
  if (!col.on) return; col.on = false; clearInterval(col.timer); colSeg(true);
  $('cue').hidden = true; $('cue').classList.remove('hold');
  const first = col.bands[0], recs = [];
  for (const b of col.bands) { if (col.cfg.card && b.card.on) b.send('rec0'); const r = b.recStop(); if (r) recs.push(r); }
  const labels = colPicked().filter((g) => col.acc[g] && col.acc[g].n > 0), pat = labels.map((g) => Array.from(col.acc[g].sum, (x) => x / col.acc[g].n));
  const restA = col.acc['쉬기'], restP = restA && restA.n ? Array.from(restA.sum, (x) => x / restA.n) : null;
  col.last = { labels, pat, rest: restP, n: recs[0] ? recs[0].n : 0, fs: first ? first.fs : 1000, lost: recs[0] ? recs[0].lost : 0, early, done: col.done, holds: col.holds };
  if (recs[0]) recs[0].summary = { labels, pat, rest: restP };
  Promise.all(recs.filter((r) => r.n > 0).map((r) => dbPut(r))).then(() => { ui.recs(); if (!early) toast('수집을 마치고 저장했습니다'); });
  beep(660, 300); ui.colResult();
}
col.t0 = 0;

/* ---------- 화면 ---------- */
let toastT = 0;
function toast(s) { const t = $('toast'); t.textContent = s; t.classList.add('show'); clearTimeout(toastT); toastT = setTimeout(() => t.classList.remove('show'), 2800); }
const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
const PLACES = ['', '오른 손목', '왼 손목', '오른 전완', '왼 전완', '왼다리', '오른다리'];
const mmss = (s) => Math.floor(s / 60) + ':' + String(Math.floor(s % 60)).padStart(2, '0');
function battIcon(pct, chg) {
  const w = Math.max(1, Math.round(18 * Math.min(100, pct) / 100)), low = pct < 20 && !chg;
  return '<svg viewBox="0 0 26 14" aria-hidden="true"><rect x=".75" y=".75" width="21.5" height="12.5" rx="3.5" fill="none" stroke="currentColor" stroke-width="1.5"/><rect x="23.5" y="4.5" width="2" height="5" rx="1" fill="currentColor"/><rect x="2.75" y="2.75" width="' + w + '" height="8.5" rx="2" fill="' + (low ? '#C2410C' : 'currentColor') + '"/></svg>';
}
const ui = {
  logs: [], bandsT: 0,
  log(s) { this.logs.push(s); if (this.logs.length > 300) this.logs.shift(); if (state.tab !== 'ctl') return; const el = $('log'); el.textContent = this.logs.join('\n'); el.scrollTop = el.scrollHeight; },
  proto() { const b = sel(); if (!b) return; const p = b.parser; $('proto').textContent = '형식: 번호 ' + (p.seqLE === null ? '확인 중' : (p.seqLE ? '낮은 바이트 먼저' : '높은 바이트 먼저')) + ' / 검사 ' + ({ all: '전체 XOR', body: '머리 뺀 XOR', none: '없음(머리로만 구분)' }[p.ck] || '확인 중') + ' / 버린 조각 ' + p.bad; },
  bandsSoon() { clearTimeout(this.bandsT); this.bandsT = setTimeout(() => this.bands(), 250); },
  bands() {
    $('bandcount').textContent = state.bands.length + ' / ' + MAX_BANDS; const box = $('bands');
    if (box.contains(document.activeElement) && document.activeElement.tagName === 'SELECT') return;
    box.innerHTML = '';
    if (!state.bands.length) box.innerHTML = '<div class="mut">연결된 밴드가 없습니다. 아래 밴드 찾기를 눌러 주세요.</div>';
    for (const b of state.bands) {
      const d = document.createElement('div'); d.className = 'band' + (b === sel() ? ' sel' : '');
      const facts = [];
      if (b.fw) facts.push(['펌웨어', b.fw.replace(/^rehabit-emg-?/, '')]);
      if (b.adc) facts.push(['측정', b.adc + ' / 증폭 ' + (b.gain || '?') + '배' + (b.rate ? ' / ' + b.rate + '회' : '')]);
      if (b.card.known) facts.push(['카드', b.card.on ? '기록 중 ' + b.card.file.replace('/rec/', '') : (b.card.err ? CARD_ERR[b.card.err] || '문제 ' + b.card.err : '기록 안 함')]);
      if (b.radioSkip) facts.push(['전송', '밴드가 밀려서 건너뛴 것 ' + b.radioSkip]);
      d.innerHTML = '<div class="row"><span class="dot' + (b.connected ? ' on' : '') + '"></span><button class="grow nm" data-a="sel">' + esc(b.name) + '<div class="mut" style="font-weight:500">' + (b.connected ? (b.streaming() ? '측정 중' : '연결됨') : '끊김') + (state.bands.length > 1 ? (b === sel() ? ' / 실시간에 보이는 밴드' : ' / 눌러서 고르기') : '') + '</div></button>' +
        (b.batPct !== null ? '<span class="batt n"' + (b.batLow ? ' style="color:#C2410C"' : '') + '>' + battIcon(b.batPct, b.chg) + (b.chg ? '충전 중' : b.batPct + '%') + '</span>' : '') + '</div>' +
        (facts.length ? '<dl class="facts">' + facts.map((f) => '<dt>' + f[0] + '</dt><dd>' + esc(f[1]) + '</dd>').join('') + '</dl>' : '') +
        '<div class="row"><label class="grow" for="pl' + b.id + '">차는 곳</label><select id="pl' + b.id + '" style="width:auto">' + PLACES.map((p) => '<option' + (p === b.place ? ' selected' : '') + ' value="' + p + '">' + (p || '정하지 않음') + '</option>').join('') + '</select></div>' +
        '<div class="wrap"><button class="btn sm" data-a="rm">연결 끊기</button>' + (b.kind === 'ble' ? '<button class="btn sm danger" data-a="off">밴드 끄기</button>' : '') + '</div>';
      d.addEventListener('click', (e) => {
        const a = e.target.closest('[data-a]'); if (!a) return;
        if (a.dataset.a === 'sel') { state.sel = b; ui.bands(); }
        else if (a.dataset.a === 'rm') { b.remove(); state.bands = state.bands.filter((x) => x !== b); ui.bands(); }
        else if (a.dataset.a === 'off') { if (a.dataset.sure) { b.gone = true; b.send('off'); toast('밴드를 껐습니다. 다시 켜려면 밴드의 버튼을 누르세요'); setTimeout(() => { b.remove(); state.bands = state.bands.filter((x) => x !== b); ui.bands(); }, 800); } else { a.dataset.sure = 1; a.textContent = '한 번 더 누르면 꺼짐'; } }
      });
      d.querySelector('select').addEventListener('change', (e) => { b.place = e.target.value; });
      box.appendChild(d);
    }
    $('dc-card').hidden = !sel(); this.live(); this.dc();
  },
  dc() {
    const b = sel(), box = $('dc'); if (!b || !b.dc) { box.innerHTML = ''; return; }
    const j = b.dc; box.innerHTML = (j.stuck || []).map((s, k) => '<div class="' + (s ? 'bad' : '') + '">' + (k + 1) + '<b>' + (s ? '안 닿음' : '닿음') + '</b>' + (j.ripple_uV ? Math.round(j.ripple_uV[k]) + ' µV' : '') + '</div>').join('');
    const bad = (j.stuck || []).filter(Boolean).length;
    $('dc-note').textContent = bad ? bad + '곳이 피부에 닿지 않았습니다. 밴드를 조이거나 위치를 조금 옮긴 뒤 다시 점검해 보세요. 아래 숫자는 가만히 있을 때의 흔들림입니다.' : '8곳 모두 닿았습니다. 아래 숫자는 가만히 있을 때의 흔들림으로, 작을수록 좋습니다.';
  },
  live() {
    const b = sel();
    $('live-name').textContent = b ? b.name + (b.place ? ' / ' + b.place : '') : '연결된 밴드 없음';
    $('live-sub').textContent = b ? (b.connected ? (b.streaming() ? '측정 중 ' + b.fs + '회/초' : '연결됨. 측정을 시작하세요') : '끊김') : '밴드 탭에서 밴드를 찾아 주세요';
    $('btn-start').textContent = b && b.streaming() ? '측정 멈춤' : '측정 시작'; $('btn-start').disabled = !b || !b.connected;
    $('btn-start').classList.toggle('key', !(b && b.streaming()));
  },
  rec() {
    const on = state.bands.filter((b) => b.rec);
    $('btn-rec').textContent = on.length ? '끝내고 저장' : '기록 시작'; $('btn-rec').disabled = col.on;
    $('rec-state').textContent = on.length ? '기록 중 ' + on.map((b) => b.name + ' ' + mmss(b.rec.n / b.rec.fs)).join(', ') : '기록하고 있지 않음';
    const b = sel(), c = b && b.card, btn = $('btn-card');
    if (!b || !b.connected) { $('card-state').textContent = '밴드가 연결되면 쓸 수 있습니다'; btn.disabled = true; btn.textContent = '카드 기록 시작'; }
    else if (!c.known) { $('card-state').textContent = '이 밴드는 카드 기록을 알려 주지 않습니다 (v2.1 펌웨어 T1g 이상에서 됨)'; btn.disabled = true; }
    else { btn.disabled = false; btn.textContent = c.on ? '카드 기록 끝' : '카드 기록 시작'; $('card-state').textContent = c.on ? '기록 중 ' + c.file.replace('/rec/', '') + ' / ' + mmss(c.sec + (Date.now() - c.at) / 1000) + ' / 카드에 못 쓴 것 ' + c.lost : (c.err ? CARD_ERR[c.err] || '카드 문제 (번호 ' + c.err + ')' : '기록하고 있지 않음'); }
  },
  async recs() {
    const list = (await dbAll()).slice().reverse(), box = $('recs'); box.innerHTML = '';
    if (!list.length) { box.innerHTML = '<div class="mut">아직 없습니다. 수집 탭이나 위의 기록 시작으로 만듭니다.</div>'; return; }
    for (const r of list) {
      const d = document.createElement('div'); d.className = 'rec';
      const base = 'rehabit_' + stamp(r.t0) + '_' + r.label.replace(/[^\w가-힣-]+/g, '_'), holds = (r.segs || []).filter((s) => s.label !== '쉬기').length;
      d.innerHTML = '<div class="grow"><div style="font-weight:700">' + esc(r.label) + '</div><div class="mut n">' + esc(r.band) + ' / ' + new Date(r.t0).toLocaleString('ko-KR') + '<br>' + mmss(r.n / r.fs) + ' / ' + r.fs + '회/초 / 빠짐 ' + r.lost + (holds ? ' / 동작 구간 ' + holds : ' / 표시 ' + r.markers.filter((m) => !/^sync/.test(m.label)).length) + (r.imuN ? ' / 움직임 ' + r.imuN + '줄' : '') + '</div></div>' +
        '<button class="btn sm" data-a="csv">표(CSV)</button>' + (r.imuN ? '<button class="btn sm" data-a="imu">움직임</button>' : '') + '<button class="btn sm" data-a="bin">원본</button><button class="btn sm" data-a="del">지우기</button>';
      d.addEventListener('click', async (e) => {
        const a = e.target.closest('[data-a]'); if (!a) return;
        if (a.dataset.a === 'csv') saveFile(await recCsv(r), base + '.csv');
        else if (a.dataset.a === 'imu') saveFile(await imuCsv(r), base + '_imu.csv');
        else if (a.dataset.a === 'bin') { await saveFile(r.bin, base + '_int32x9.bin'); saveFile(new Blob([JSON.stringify({ label: r.label, band: r.band, firmware: r.fw, start: new Date(r.t0).toISOString(), samples: r.n, fs: r.fs, uV_per_count: r.lsb, gain: r.gain, chip: 'ADS' + r.hw, lost: r.lost, markers: r.markers, segments: r.segs, summary: r.summary, layout: 'int32 little-endian x9 per row: idx, ch1..ch8 (raw counts)' }, null, 1)], { type: 'application/json' }), base + '_meta.json'); }
        else if (a.dataset.a === 'del') { if (a.dataset.sure) { await dbDel(r.id); ui.recs(); } else { a.dataset.sure = 1; a.textContent = '정말 지우기'; } }
      });
      box.appendChild(d);
    }
  },
  col() {
    const c = col.cfg, box = $('gest'); box.innerHTML = '';
    c.gestures.forEach((g, i) => { const b = document.createElement('button'); b.textContent = g[0]; b.setAttribute('aria-pressed', g[1]); b.addEventListener('click', () => { g[1] = !g[1]; ui.col(); save(); }); box.appendChild(b); });
    $('s-hold').textContent = c.hold + '초'; $('s-rest').textContent = c.rest + '초'; $('s-reps').textContent = c.reps + '회';
    $('o-shuffle').checked = c.shuffle; $('o-imu').checked = c.imu; $('o-card').checked = c.card;
    const n = colPicked().length, total = 3 + n * c.reps * (c.hold + c.rest);
    $('col-total').textContent = n ? '동작 ' + n + '가지 x ' + c.reps + '회 = ' + n * c.reps + '번, 약 ' + mmss(total) : '동작을 골라 주세요';
  },
  colResult() {
    const L = col.last, box = $('heat'); if (!L) return; $('col-result').hidden = false; ui.tab('col');
    $('col-meta').textContent = mmss(L.n / L.fs) + ' / 빠짐 ' + L.lost;
    const n = state.nch, mx = Math.max(1e-6, ...L.pat.map((p) => Math.max(...p.slice(0, n))));
    box.style.gridTemplateColumns = 'minmax(72px,auto) repeat(' + n + ',minmax(0,1fr))';
    let h = '<div></div>' + Array.from({ length: n }, (_, k) => '<div class="h">' + (k + 1) + '</div>').join('');
    L.labels.forEach((g, i) => { h += '<div class="l">' + esc(g) + '</div>' + L.pat[i].slice(0, n).map((v) => '<div class="c" title="' + v.toFixed(0) + ' µV" style="background:rgba(0,93,171,' + (0.06 + 0.94 * v / mx).toFixed(3) + ')"></div>').join(''); });
    box.innerHTML = h;
    const hints = [], cos = (a, b) => { let s = 0, x = 0, y = 0; for (let k = 0; k < n; k++) { s += a[k] * b[k]; x += a[k] * a[k]; y += b[k] * b[k]; } return x && y ? s / Math.sqrt(x * y) : 0; };
    if (L.early) hints.push(['warn', '중간에 멈췄습니다. ' + L.holds + '번 가운데 ' + L.done + '번까지 저장했습니다.']);
    if (L.lost > L.n * 0.02) hints.push(['warn', '받는 중에 ' + (100 * L.lost / (L.n + L.lost)).toFixed(1) + '%가 빠졌습니다. 설정에서 보내는 양을 500회로 낮추거나, 카드 기록을 같이 켜 두세요.']);
    L.labels.forEach((g, i) => { const tot = L.pat[i].slice(0, n).reduce((a, b) => a + b, 0) / n; if (tot < 5) hints.push(['warn', '「' + g + '」은 신호가 약하게 나왔습니다 (평균 ' + tot.toFixed(1) + ' µV). 전극이 닿았는지, 동작에 힘이 들어갔는지 확인해 보세요.']); });
    let worst = null; for (let i = 0; i < L.pat.length; i++) for (let j = i + 1; j < L.pat.length; j++) { const c = cos(L.pat[i], L.pat[j]); if (!worst || c > worst[0]) worst = [c, L.labels[i], L.labels[j]]; }
    if (worst && worst[0] > 0.95) hints.push(['', '「' + worst[1] + '」와 「' + worst[2] + '」는 채널 무늬가 거의 같습니다 (닮은 정도 ' + worst[0].toFixed(2) + '). 세기만으로는 둘을 가르기 어려울 수 있습니다.']);
    else if (worst) hints.push(['', '가장 닮은 두 동작도 닮은 정도가 ' + worst[0].toFixed(2) + '입니다. 무늬가 서로 달라 구분하기 좋은 자료입니다.']);
    $('col-hints').innerHTML = hints.map((x) => '<div class="note ' + x[0] + '">' + esc(x[1]) + '</div>').join('');
  },
  tab(t) {
    state.tab = t; for (const s of ['link', 'live', 'col', 'rec', 'ctl']) $('tab-' + s).hidden = s !== t;
    document.querySelectorAll('nav button').forEach((b) => { if (b.dataset.tab === t) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current'); });
    if (t === 'rec') { this.recs(); this.rec(); } if (t === 'live') sizeCanvas(); if (t === 'link') this.bands(); if (t === 'col') this.col();
    if (t === 'ctl') { const el = $('log'); el.textContent = this.logs.join('\n'); el.scrollTop = el.scrollHeight; this.proto(); }
    window.scrollTo(0, 0);
  },
  mode(m) {
    state.mode = m; $('mode-pai').setAttribute('aria-pressed', m === 'pai'); $('mode-hopit').setAttribute('aria-pressed', m === 'hopit');
    $('hopit-box').hidden = m !== 'hopit'; if (m === 'hopit') for (const b of state.bands) if (!b.reps.t0) b.reps.t0 = performance.now();
  }
};

function sizeCanvas() {
  const dpr = Math.min(3, window.devicePixelRatio || 1);
  for (const id of ['cv-ring', 'cv-wave']) { const c = $(id), base = parseInt(c.dataset.h, 10); c.style.height = base + 'px'; const w = Math.round(c.clientWidth * dpr), h = Math.round(base * dpr); if (w && (c.width !== w || c.height !== h)) { c.width = w; c.height = h; } c._dpr = dpr; }
}
const FONT = '"Pretendard Variable",Pretendard,-apple-system,"Apple SD Gothic Neo",sans-serif';
function drawRing(b, scale) {
  const c = $('cv-ring'), g = c.getContext('2d'), dpr = c._dpr || 1, W = c.width, H = c.height; g.clearRect(0, 0, W, H);
  const n = state.nch, cx = W / 2, cy = H / 2, R = Math.min(W, H) / 2 - 22 * dpr, r0 = R * 0.5, gap = n > 1 ? 0.045 : 0, live = b && b.streaming();
  const sector = (ri, ro, a0, a1) => { g.beginPath(); g.arc(cx, cy, ro, a0, a1); g.arc(cx, cy, ri, a1, a0, true); g.closePath(); };
  g.textAlign = 'center'; g.textBaseline = 'middle';
  for (let k = 0; k < n; k++) {
    const mid = -Math.PI / 2 + k * 2 * Math.PI / n, a0 = mid - Math.PI / n + gap, a1 = mid + Math.PI / n - gap;
    const bad = live && b.stuck[k];
    sector(r0, R, a0, a1);
    if (bad) { g.setLineDash([5 * dpr, 4 * dpr]); g.lineWidth = 1.5 * dpr; g.strokeStyle = '#FF8A5B'; g.stroke(); g.setLineDash([]); }
    else { g.fillStyle = '#1C3650'; g.fill(); }
    if (live && !bad) {
      const v = Math.min(1, b.force[k] / scale); b.pk[k] = Math.max(b.pk[k] * 0.985, v);
      if (v > 0.004) { sector(r0, r0 + (R - r0) * Math.max(0.03, v), a0, a1); g.fillStyle = 'rgba(0,176,240,' + (0.5 + 0.5 * v).toFixed(2) + ')'; g.fill(); }
      if (b.pk[k] > 0.05) { g.beginPath(); g.arc(cx, cy, r0 + (R - r0) * b.pk[k], a0, a1); g.lineWidth = 2 * dpr; g.strokeStyle = 'rgba(255,255,255,.75)'; g.stroke(); }
    }
    g.font = '600 ' + (12 * dpr) + 'px ' + FONT; g.fillStyle = bad ? '#FFD3BF' : '#8FA6BA';
    g.fillText(String(k + 1), cx + Math.cos(mid) * (R + 12 * dpr), cy + Math.sin(mid) * (R + 12 * dpr));
  }
  g.beginPath(); g.arc(cx, cy, r0 - 8 * dpr, 0, 2 * Math.PI); g.lineWidth = dpr; g.strokeStyle = '#2B4862'; g.stroke();
  if (live) {
    g.fillStyle = '#fff'; g.font = '900 ' + (44 * dpr) + 'px ' + FONT; g.fillText(String(Math.round(b.total || 0)), cx, cy - 6 * dpr);
    g.fillStyle = '#8FA6BA'; g.font = '600 ' + (12 * dpr) + 'px ' + FONT; g.fillText('µV 평균', cx, cy + 26 * dpr);
  } else {
    g.fillStyle = '#8FA6BA'; g.font = '600 ' + (14 * dpr) + 'px ' + FONT; g.fillText(b ? (b.connected ? '측정 전' : '끊김') : '밴드 없음', cx, cy);
  }
}
function draw() {
  requestAnimationFrame(draw);
  if (state.tab !== 'live' || document.hidden) return;
  const b = sel(), scale = SCALES[state.scaleI], nch = state.nch;
  drawRing(b, scale);
  if (b && b.streaming()) { let over = false; for (let k = 0; k < nch; k++) if (!b.stuck[k] && b.force[k] > scale) over = true; b.over = over ? b.over + 1 : 0; if (b.over > 8 && !state.scaleLock && state.scaleI < SCALES.length - 1) { state.scaleI++; b.over = 0; $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; } }
  const cw = $('cv-wave'), w = cw.getContext('2d'), dpr = cw._dpr || 1, W2 = cw.width, H2 = cw.height; w.clearRect(0, 0, W2, H2);
  const rowH = H2 / nch; w.lineWidth = dpr; w.font = '600 ' + (11 * dpr) + 'px ' + FONT; w.textAlign = 'left'; w.textBaseline = 'middle';
  for (let k = 0; k < nch; k++) {
    const mid = rowH * (k + 0.5);
    w.strokeStyle = '#1C3650'; w.beginPath(); w.moveTo(18 * dpr, mid); w.lineTo(W2, mid); w.stroke();
    w.fillStyle = '#8FA6BA'; w.fillText(String(k + 1), 2 * dpr, mid);
    if (!b) continue;
    const amp = scale * 3, L = b.wlen, x0 = 18 * dpr, step = Math.max(1, Math.floor(L / ((W2 - x0) / dpr)));
    w.strokeStyle = b.stuck[k] ? '#52687C' : '#5CCBF5'; w.beginPath();
    for (let i = 0; i < L; i += step) { const v = b.wave[k * L + (b.wpos + i) % L], y = mid - Math.max(-1, Math.min(1, v / amp)) * rowH * 0.48, xx = x0 + i * (W2 - x0) / L; if (i === 0) w.moveTo(xx, y); else w.lineTo(xx, y); }
    w.stroke();
  }
}
let lastTick = performance.now(), wake = null;
setInterval(() => {
  const now = performance.now(), sec = (now - lastTick) / 1000; lastTick = now;
  for (const b of state.bands) b.tick(sec);
  const b = sel(); ui.live(); if (state.tab === 'rec') ui.rec();
  $('k-arr').textContent = b && b.arr !== null ? (b.arr * 100).toFixed(b.arr > 0.995 ? 0 : 1) + '%' : '–';
  $('k-fps').textContent = b && b.fps ? b.fps : '–';
  $('k-bat').textContent = b && b.batPct !== null ? (b.chg ? '충전 중' : b.batPct + '%') : (b && b.bat ? b.bat.toFixed(2) + 'V' : '–');
  $('k-bat').style.color = b && b.batLow ? '#FF8A5B' : ''; $('k-lost').textContent = b ? b.lost : '–';
  const chips = $('chips'); if (chips.children.length !== state.nch) { chips.innerHTML = ''; chips.style.gridTemplateColumns = 'repeat(' + state.nch + ',minmax(0,1fr))'; for (let k = 0; k < state.nch; k++) { const c = document.createElement('div'); c.className = 'chip'; chips.appendChild(c); } }
  for (let k = 0; k < state.nch; k++) { const c = chips.children[k], live = b && b.streaming(); c.className = 'chip' + (live ? (b.stuck[k] ? ' bad' : ' ok') : ''); c.textContent = live ? (b.stuck[k] ? '안 닿음' : '닿음') : String(k + 1); }
  const fl = b && b.streaming() ? b.flags : 0, anyRec = state.bands.some((x) => x.rec);
  $('f-card').className = 'flag' + (b && b.card.on ? ' on' : (b && b.card.err ? ' bad' : '')); $('f-card').lastChild.textContent = b && b.card.on ? '카드 기록 중' : (b && b.card.err ? '카드 문제' : '카드 기록');
  $('f-sync').className = 'flag' + ((fl & 1) || (b && now - b.syncAt < 1500 && b.syncEdges) ? ' on' : ''); $('f-sync').lastChild.textContent = b && b.syncEdges ? '동기 신호 ' + b.syncEdges : '동기 신호';
  $('f-mark').className = 'flag' + (anyRec ? ' on' : ''); $('f-markn').textContent = b ? b.marksSeen : 0; $('f-mark').childNodes[1].textContent = anyRec ? '폰 기록 중, 표시 ' : '표시 ';
  $('slow').hidden = !(b && b.slow);
  if (b && b.imu.fps) { $('imu-card').hidden = false; $('i-acc').textContent = b.imu.acc.toFixed(2) + ' g'; $('i-gyr').textContent = b.imu.gyr.toFixed(0) + ' °/s'; $('i-fps').textContent = b.imu.fps; const cl = (v) => Math.max(-1, Math.min(1, v)); $('tilt-dot').style.transform = 'translate(' + (cl(b.imu.a[0]) * 26).toFixed(1) + 'px,' + (cl(-b.imu.a[1]) * 26).toFixed(1) + 'px)'; }
  else if (b && !b.imu.fps && b.imu.n === 0) $('imu-card').hidden = true;
  if (state.mode === 'hopit' && b) {
    const r = b.reps; $('h-reps').textContent = r.n; $('h-set').textContent = r.set; $('h-time').textContent = mmss((now - r.t0) / 1000);
    $('h-sets').textContent = r.sets.map((x) => x.set + '세트 ' + x.n + '회 / 평균 ' + x.mean.toFixed(0) + ' µV / ' + x.sec.toFixed(0) + '초').join('\n');
    const two = state.bands.filter((x) => x.connected).slice(0, 2), sc = SCALES[state.scaleI];
    $('h-pair').innerHTML = two.length > 1 ? two.map((x) => '<div class="mut">' + esc(x.place || x.name) + '</div><div class="bar"><i style="width:' + Math.min(100, 100 * (x.total || 0) / sc).toFixed(0) + '%"></i></div>').join('') : '';
  }
  if (state.tab === 'ctl') ui.proto();
  const any = state.bands.some((x) => x.streaming());
  if (any && !wake && navigator.wakeLock) navigator.wakeLock.request('screen').then((l) => { wake = l; l.addEventListener('release', () => { wake = null; }); }).catch(() => {});
  if (!any && wake) { wake.release().catch(() => {}); wake = null; }
}, 500);

/* ---------- 버튼 ---------- */
function cmds(id) { return $(id).value.split(',').map((s) => s.trim()).filter(Boolean); }
$('btn-scan').addEventListener('click', scan);
$('btn-demo').addEventListener('click', startDemo);
$('btn-start').addEventListener('click', () => { const b = sel(); if (b) b.startStop(); });
$('btn-rest').addEventListener('click', () => { const b = sel(); if (!b || !b.streaming()) { toast('측정 중일 때 눌러 주세요'); return; } b.restMeas = { n: 0, sum: new Float64Array(NCH) }; toast('2초 동안 힘을 빼고 계세요'); });
$('btn-mark').addEventListener('click', () => { toast(markAll() ? '표시를 남겼습니다' : '측정 중이거나 기록 중일 때 남길 수 있습니다'); });
$('btn-slow').addEventListener('click', () => { const b = sel(); if (b) { b.send('d2'); b.hist = []; b.slow = false; } });
$('btn-dc').addEventListener('click', () => { const b = sel(); if (!b || !b.connected) { toast('밴드가 연결되어 있지 않습니다'); return; } if (b.card.on) { toast('카드 기록 중에는 점검할 수 없습니다'); return; } b.dc = null; ui.dc(); $('dc-note').textContent = '점검하는 중입니다. 2초쯤 걸립니다.'; b.send('dc'); });
$('btn-card').addEventListener('click', () => { const b = sel(); if (!b) return; b.send(b.card.on ? 'rec0' : 'rec1'); setTimeout(() => b.connected && b.send('bat'), 900); });
$('btn-set').addEventListener('click', () => { const b = sel(); if (b) b.endSet(); });
$('btn-scale-up').addEventListener('click', () => { state.scaleLock = true; state.scaleI = Math.min(SCALES.length - 1, state.scaleI + 1); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; });
$('btn-scale-dn').addEventListener('click', () => { state.scaleLock = true; state.scaleI = Math.max(0, state.scaleI - 1); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; });
$('btn-rec').addEventListener('click', recToggle);
$('btn-col').addEventListener('click', () => { col.t0 = performance.now(); colStart(); });
$('btn-cue-stop').addEventListener('click', () => colStop(true));
$('btn-gest-add').addEventListener('click', () => { const v = $('gest-new').value.trim(); if (!v) return; if (v === '쉬기' || col.cfg.gestures.some((g) => g[0] === v)) { toast('이미 있는 이름입니다'); return; } if (col.cfg.gestures.length >= 12) { toast('동작은 12가지까지입니다'); return; } col.cfg.gestures.push([v, true]); $('gest-new').value = ''; ui.col(); save(); });
$('gest-new').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('btn-gest-add').click(); });
document.querySelectorAll('[data-step]').forEach((el) => el.addEventListener('click', () => { const k = el.dataset.step, d = parseInt(el.dataset.d, 10), lim = { hold: [1, 10], rest: [1, 10], reps: [1, 20] }[k]; col.cfg[k] = Math.max(lim[0], Math.min(lim[1], col.cfg[k] + d)); ui.col(); save(); }));
[['o-shuffle', 'shuffle'], ['o-imu', 'imu'], ['o-card', 'card']].forEach(([id, k]) => $(id).addEventListener('change', (e) => { col.cfg[k] = e.target.checked; save(); }));
$('btn-send').addEventListener('click', () => { const b = sel(), s = $('cmd-in').value.trim(); if (!b) { toast('연결된 밴드가 없습니다'); return; } if (s) { b.send(s); $('cmd-in').value = ''; } });
$('cmd-in').addEventListener('keydown', (e) => { if (e.key === 'Enter') $('btn-send').click(); });
document.querySelectorAll('[data-cmd]').forEach((el) => el.addEventListener('click', () => { const b = sel(); if (!b) { toast('연결된 밴드가 없습니다'); return; } b.send(el.dataset.cmd); }));
document.querySelectorAll('nav button').forEach((el) => el.addEventListener('click', () => ui.tab(el.dataset.tab)));
$('mode-pai').addEventListener('click', () => ui.mode('pai')); $('mode-hopit').addEventListener('click', () => ui.mode('hopit'));
$('sel-hw').addEventListener('change', (e) => { state.hw = e.target.value; save(); });
$('sel-gain').addEventListener('change', (e) => { state.gain = parseInt(e.target.value, 10); const b = sel(); if (b && b.connected) b.send('g' + state.gain); save(); });
$('sel-nch').addEventListener('change', (e) => { state.nch = parseInt(e.target.value, 10); save(); });
window.addEventListener('resize', sizeCanvas);
function save() { try { localStorage.setItem('rb', JSON.stringify({ hw: state.hw, gain: state.gain, nch: state.nch, start: $('cmd-start').value, stop: $('cmd-stop').value, auto: $('opt-auto').checked, col: col.cfg })); } catch (e) { /* 저장 못 해도 동작 */ } }
['cmd-start', 'cmd-stop', 'opt-auto'].forEach((id) => $(id).addEventListener('change', save));
(function init() {
  try {
    const s = JSON.parse(localStorage.getItem('rb') || '{}');
    if (s.hw) { state.hw = s.hw; $('sel-hw').value = s.hw; } if (s.gain) { state.gain = s.gain; $('sel-gain').value = String(s.gain); } if (s.nch) { state.nch = s.nch; $('sel-nch').value = String(s.nch); }
    if (s.start) $('cmd-start').value = s.start; if (s.stop) $('cmd-stop').value = s.stop; if (s.auto === false) $('opt-auto').checked = false;
    if (s.col && Array.isArray(s.col.gestures)) Object.assign(col.cfg, s.col);
  } catch (e) { /* 처음 */ }
  const note = $('envnote'), ios = /iPhone|iPad|iPod/.test(navigator.userAgent) || (navigator.platform === 'MacIntel' && navigator.maxTouchPoints > 1);
  if (!navigator.bluetooth) { note.hidden = false; note.innerHTML = ios ? '<b>이 브라우저에서는 밴드 연결이 안 됩니다.</b> 아이폰은 App Store에서 <b>Bluefy</b>(무료)를 깔고, 그 안에서 이 주소를 열어 주세요. 지금은 「밴드 없이 보기」만 됩니다.' : '<b>이 브라우저에서는 밴드 연결이 안 됩니다.</b> 안드로이드 크롬, 삼성 인터넷, PC 크롬, 엣지에서 열어 주세요. 지금은 「밴드 없이 보기」만 됩니다.'; }
  else if (!window.isSecureContext) { note.hidden = false; note.innerHTML = '<b>https 주소로 열어야 밴드를 찾을 수 있습니다.</b>'; }
  ui.bands(); ui.recs(); ui.col(); $('scale-lab').textContent = SCALES[state.scaleI] + ' µV'; sizeCanvas(); requestAnimationFrame(draw);
  if ('serviceWorker' in navigator && location.protocol === 'https:') navigator.serviceWorker.register('sw.js').catch(() => {});
})();
window.__rb = { state, Band, Parser, col, colStop };
