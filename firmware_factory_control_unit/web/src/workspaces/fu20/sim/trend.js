// Trendaufzeichnung (20 Werte/s, Ringpuffer 2 min) und Darstellung auf Canvas.
export class Trend {
  constructor(drive, fcu) {
    this.d = drive; this.fcu = fcu;
    this.window = 30;
    this.paused = false;
    this.max = 20 * 120;
    this.t = []; this.data = [];
    this.channels = [
      { name: 'Sollwert r0020 [Hz]', color: '#9aa4ae', get: (d) => d.s.fSet, on: true, unit: 'Hz' },
      { name: 'Istfrequenz r0021 [Hz]', color: '#1f6feb', get: (d) => d.s.fRamp, on: true, unit: 'Hz' },
      { name: 'Drehzahl r0022 [1/min]', color: '#2f9e55', get: (d) => d.read('r0022'), on: false, unit: '1/min' },
      { name: 'Strom r0027 [A]', color: '#d8343b', get: (d) => d.s.current, on: true, unit: 'A' },
      { name: 'Zwischenkreis r0026 [V]', color: '#8a4fd8', get: (d) => d.s.vdc, on: false, unit: 'V' },
      { name: 'Moment r0031 [Nm]', color: '#e5a50a', get: (d) => d.s.torque, on: false, unit: 'Nm' },
      { name: 'Förderband-PWM [‰]', color: '#0e9aa7', get: (d, f) => f.duty, on: false, unit: '‰' },
    ];
  }
  sample(t) {
    if (this.paused) return;
    this.t.push(t);
    this.data.push(this.channels.map((c) => c.get(this.d, this.fcu)));
    if (this.t.length > this.max) { this.t.shift(); this.data.shift(); }
  }
  csv() {
    const head = ['t [s]', ...this.channels.map((c) => c.name)].join(';');
    return [head, ...this.t.map((t, i) => [t.toFixed(2), ...this.data[i].map((v) => v.toFixed(3))].join(';').replace(/\./g, ','))].join('\n');
  }
  draw(cv) {
    const r = cv.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    if (cv.width !== Math.round(r.width * dpr) || cv.height !== Math.round(r.height * dpr)) { cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr); }
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const W = r.width, H = r.height;
    g.clearRect(0, 0, W, H);
    g.fillStyle = '#fff'; g.fillRect(0, 0, W, H);
    const on = this.channels.map((c, i) => [c, i]).filter(([c]) => c.on);
    const L = 20 + 52 * Math.ceil(on.length / 2), R = 20 + 52 * Math.floor(on.length / 2);
    const top = 14, bot = H - 26;
    const tEnd = this.t.length ? this.t[this.t.length - 1] : 0;
    const t0 = tEnd - this.window;
    g.strokeStyle = '#e3e7eb'; g.lineWidth = 1; g.fillStyle = '#667'; g.font = '11px sans-serif';
    for (let k = 0; k <= 10; k++) { const x = L + (k / 10) * (W - L - R); g.beginPath(); g.moveTo(x, top); g.lineTo(x, bot); g.stroke(); g.fillText(`${(t0 + (k / 10) * this.window).toFixed(0)} s`, x - 8, H - 8); }
    for (let k = 0; k <= 4; k++) { const y = bot - (k / 4) * (bot - top); g.beginPath(); g.moveTo(L, y); g.lineTo(W - R, y); g.stroke(); }
    let first = this.t.findIndex((t) => t >= t0);
    if (first < 0) first = this.t.length;
    on.forEach(([c, i], k) => {
      let lo = Infinity, hi = -Infinity;
      for (let j = first; j < this.t.length; j++) { const v = this.data[j][i]; if (v < lo) lo = v; if (v > hi) hi = v; }
      if (!Number.isFinite(lo)) { lo = 0; hi = 1; }
      // gemeinsame Skala für Soll-/Istfrequenz
      if (i <= 1) { const a = [0, 1].map((ii) => { let l = Infinity, hh = -Infinity; for (let j = first; j < this.t.length; j++) { const v = this.data[j][ii]; l = Math.min(l, v); hh = Math.max(hh, v); } return [l, hh]; }); lo = Math.min(a[0][0], a[1][0]); hi = Math.max(a[0][1], a[1][1]); }
      const span = niceSpan(Math.min(0, lo), Math.max(hi, lo + 1e-3));
      const left = k % 2 === 0;
      const ax = left ? L - 52 * (k / 2) - 4 : W - R + 52 * ((k - 1) / 2) + 4;
      g.fillStyle = c.color; g.textAlign = left ? 'right' : 'left';
      for (let q = 0; q <= 4; q++) { const v = span[0] + (q / 4) * (span[1] - span[0]); g.fillText(fmtAxis(v), ax, bot - (q / 4) * (bot - top) + 4); }
      g.textAlign = 'left';
      g.strokeStyle = c.color; g.lineWidth = 2; g.beginPath();
      for (let j = first; j < this.t.length; j++) {
        const x = L + ((this.t[j] - t0) / this.window) * (W - L - R);
        const y = bot - ((this.data[j][i] - span[0]) / (span[1] - span[0])) * (bot - top);
        j === first ? g.moveTo(x, y) : g.lineTo(x, y);
      }
      g.stroke();
    });
  }
}
function niceSpan(lo, hi) {
  const r = hi - lo;
  let e = Math.pow(10, Math.floor(Math.log10(r / 4)));
  for (let k = 0; k < 40; k++) {
    for (const f of [1, 2, 2.5, 5]) {
      const m = f * e;
      const base = Math.floor(lo / m) * m;
      if (base + 4 * m >= hi - 1e-9) return [base, base + 4 * m];
    }
    e *= 10;
  }
  return [lo, hi];
}
function fmtAxis(v) { return Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2); }
