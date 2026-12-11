// Der FU-20, wie ihn Bedienfeld, 3D-Gerät und FU-Assistent sehen: Parameterspeicher mit den Schreibregeln,
// Befehls- und Sollwertquelle, Istwerte und Texte. Gerechnet wird entweder im Browser (model.js Drive, Offline-Demo
// und Referenzwerte) oder in der Firmware (register-drive.js RegisterDrive, FCU-Web-App, ohne die Physik).

import { PARAMS, PARAM_BY_ID, CONN_MACROS, APP_MACROS, FAULTS, WARNINGS } from './params.js';

const TAU = 2 * Math.PI;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export const CONVERTER = {
  ratedCurrent: 1.3, // A, Baugröße 0,37 kW
  ratedPowerKw: 0.37,
  mains: 400,
  capacitance: 220e-6, // F
  vdcWarn: 780,
  vdcTrip: 820,
  vdcUnder: 380,
};

export function defaults() {
  const p = {};
  for (const d of PARAMS) if (!d.ro) p[d.id] = d.def;
  return p;
}

export class DriveBase {
  constructor() {
    this.listeners = new Set();
    this.events = []; // Ereignisprotokoll für die Software
    this.reset(true);
  }

  reset(hard) {
    this.p = defaults();
    this.s = {
      t: 0,
      mode: 'AUTO', // AUTO | HAND | JOG
      bopOn: false,
      bopJog: false,
      bopRev: false,
      pc: { active: false, on: false, setpoint: 10, rev: false, jog: false },
      di: [false, false, false, false],
      ai1: 0, // V, 0..10
      fb: { stw: 0x047e, hsw: 0 }, // Feldbus-Telegramm (Steuerwort / Hauptsollwert)
      load: { torquePct: 40, inertia: 5, breakawayPct: 20 },
      mains: true,
      // Zustände
      fSet: 0, fRamp: 0, accel: 0, wm: 0, torque: 0, current: 0, voltage: 0, vdc: CONVERTER.mains * 1.35,
      power: 0, i2t: 0, pulses: false, off: 'OFF1', switchOnInhibit: false, prevOn: false, prevAck: false,
      fault: 0, faultHist: [], warnings: new Set(), ident: 0,
    };
    if (!hard) this.log('Werkseinstellung geladen');
    this.emit();
  }

  // ---------------------------------------------------------------- Hilfen
  on(fn) { this.listeners.add(fn); return () => this.listeners.delete(fn); }
  emit(kind = 'state') { for (const fn of this.listeners) fn(kind, this); }
  log(text, level = 'info') {
    this.events.unshift({ t: new Date(), text, level });
    if (this.events.length > 200) this.events.pop();
    this.emit('log');
  }

  get running() { return this.s.pulses; }

  /** Parameter schreiben; gibt null oder eine Fehlermeldung zurück. */
  set(id, value, { silent = false } = {}) {
    const d = PARAM_BY_ID[id];
    if (!d) return `Parameter ${id} unbekannt`;
    if (d.ro) return `${id} ist ein Beobachtungsparameter (nur lesbar)`;
    let v = Number(value);
    if (!Number.isFinite(v)) return 'kein gültiger Zahlenwert';
    if (d.enum && !(v in d.enum)) return `${id}: Wert ${v} nicht zulässig`;
    if (v < d.min || v > d.max) return `${id}: Wertebereich ${d.min} … ${d.max}`;
    if (d.offline && this.p.P0010 !== 1) return `${id} ist nur bei P0010 = 1 (Schnellinbetriebnahme) änderbar`;
    if (d.offline && this.s.pulses) return `${id} ist nur im Stillstand änderbar`;
    if (id === 'P0010' && v !== 0 && this.s.pulses) return 'P0010 nur im Stillstand änderbar';
    const f = 10 ** (d.dec ?? 0);
    v = Math.round(v * f) / f;
    const old = this.p[id];
    this.p[id] = v;
    if (id === 'P0100') {
      const hz = v === 0 ? 50 : 60;
      this.p.P0310 = hz; this.p.P1082 = hz; this.p.P2000 = hz;
    }
    if (id === 'P0970' && v === 1) {
      if (this.p.P0010 === 30) { this.reset(false); return null; }
      this.p.P0970 = 0;
      return 'P0970 = 1 wirkt nur bei P0010 = 30';
    }
    if (id === 'P3900' && v > 0) {
      if (this.p.P0010 !== 1) { this.p.P3900 = 0; return 'P3900 wirkt nur bei P0010 = 1'; }
      this.finishQuickCommissioning(v);
    }
    if (id === 'P1900' && v === 2) this.s.warnings.add(541);
    if (!silent && old !== v) this.log(`${id} ${d.name}: ${fmt(old, d)} → ${fmt(v, d)}`);
    this.emit();
    return null;
  }

  finishQuickCommissioning(mode) {
    const pp = this.polePairs();
    this.log(`Schnellinbetriebnahme abgeschlossen (P3900 = ${mode}): Polpaarzahl ${pp}, Nennmoment ${this.ratedTorque().toFixed(2)} Nm, Nennschlupf ${(this.ratedSlip() * 100).toFixed(1)} %`);
    if (mode === 1) {
      // übrige Parameter auf Werkseinstellung, Motordaten behalten
      const keep = ['P0100', 'P0304', 'P0305', 'P0307', 'P0308', 'P0309', 'P0310', 'P0311', 'P0700', 'P1000', 'P1080', 'P1082', 'P1120', 'P1121'];
      const def = defaults();
      for (const k of Object.keys(def)) if (!keep.includes(k)) this.p[k] = def[k];
    }
    this.p.P3900 = 0;
    this.p.P0010 = 0;
  }

  applyMacro(kind, nr) {
    const m = (kind === 'Cn' ? CONN_MACROS : APP_MACROS)[nr];
    if (!m) return 'Makro unbekannt';
    if (this.s.pulses) return 'Makros nur im Stillstand';
    for (const [k, v] of Object.entries(m.set)) this.p[k] = v;
    this.log(`${kind}${String(nr).padStart(3, '0')} angewendet: ${m.name}`);
    this.emit();
    return null;
  }

  // ---------------------------------------------------------------- Motor-Kenngrößen
  polePairs() { return Math.max(1, Math.round((60 * this.p.P0310) / Math.max(1, this.p.P0311) - 0.25) || 1); }
  syncSpeedRated() { return (60 * this.p.P0310) / this.polePairs(); }
  ratedSlip() { const ns = this.syncSpeedRated(); return clamp((ns - this.p.P0311) / ns, 0.005, 0.3); }
  ratedTorque() { return (this.p.P0307 * 1000) / ((this.p.P0311 * TAU) / 60); }
  rotorInertia() { return 0.0007 * Math.pow(this.p.P0307 / 0.25, 1.2); }
  currentLimit() { return Math.min(this.p.P0305 * this.p.P0640 / 100, 2 * CONVERTER.ratedCurrent); }

  // ---------------------------------------------------------------- Bedienhandlungen
  /** Befehlsquelle, die gerade wirkt. */
  source() {
    if (this.s.pc.active) return 'PC';
    if (this.s.mode !== 'AUTO') return 'BOP';
    return { 1: 'BOP', 2: 'DI', 5: 'FB' }[this.p.P0700] || 'BOP';
  }
  setpointSource() {
    if (this.s.pc.active) return 'PC';
    if (this.s.mode === 'JOG') return 'JOG';
    if (this.s.mode === 'HAND') return 'MOP';
    return { 1: 'MOP', 2: 'AI1', 3: 'FF', 5: 'FB' }[this.p.P1000] || 'MOP';
  }

  /** Zustand gezielt ändern (Klemmen, Last, Steuerhoheit, Feldbus): patch('di', [..]) / patch('load', {torquePct: 50}) */
  patch(key, value) {
    const cur = this.s[key];
    if (Array.isArray(value)) this.s[key] = [...value];
    else if (value && typeof value === 'object' && cur && typeof cur === 'object') this.s[key] = { ...cur, ...value };
    else this.s[key] = value;
    if (key === 'pc' && value.active === false) { this.s.pc.on = false; this.s.pc.jog = false; }
    if (key === 'pc' && value.active === true) this.log('Software hat die Steuerhoheit übernommen');
    this.emit();
  }
  // ---------------------------------------------------------------- Istwerte
  read(id) {
    const s = this.s, p = this.p;
    switch (id) {
      case 'r0021': return s.fRamp;
      case 'r0020': return s.fSet;
      case 'r0022': return (s.wm * 60) / TAU;
      case 'r0025': return s.voltage;
      case 'r0026': return s.vdc;
      case 'r0027': return s.current;
      case 'r0031': return s.torque;
      case 'r0032': return s.power;
      case 'r0034': return s.i2t;
      case 'r0052': return this.statusWord();
      case 'r0947': return s.faultHist[0]?.code ?? 0;
      default: return p[id];
    }
  }

  statusWord() {
    const s = this.s;
    let w = 0;
    if (!s.fault && !s.switchOnInhibit) w |= 1; // einschaltbereit
    if (!s.fault && s.vdc > CONVERTER.vdcUnder) w |= 2; // betriebsbereit
    if (s.pulses) w |= 4; // Betrieb freigegeben
    if (s.fault) w |= 8;
    if (s.off !== 'OFF2' || s.pulses) w |= 16;
    if (s.off !== 'OFF3') w |= 32;
    if (s.switchOnInhibit) w |= 64;
    if (s.warnings.size) w |= 128;
    if (Math.abs(s.fRamp - s.fSet) < 0.5 && s.pulses) w |= 256;
    if (this.source() === 'FB') w |= 512;
    if (Math.abs(s.fRamp) >= this.p.P1082 - 0.01 && s.pulses) w |= 1024;
    if (s.warnings.has(501)) w |= 2048;
    if (s.fRamp > 0.01) w |= 0x4000;
    return w;
  }

  sourceText() {
    return { BOP: 'Bedienfeld', DI: 'Klemmen', FB: 'Feldbus/FCU', PC: 'Software (Steuerhoheit)' }[this.source()];
  }

  stateText() {
    const s = this.s;
    if (s.fault) return `Störung F${s.fault}`;
    if (s.ident) return 'Identifikation';
    if (s.pulses && s.off !== 'none') return 'Rücklauf';
    if (s.pulses) return Math.abs(s.fRamp - s.fSet) < 0.05 ? 'Betrieb' : 'Hochlauf';
    if (this.p.P0010 !== 0) return 'Inbetriebnahme';
    if (s.switchOnInhibit) return 'Einschaltsperre';
    return 'Bereit';
  }

  /** Projekt (Parametersatz) als JSON. */
  exportParams() {
    return JSON.stringify({ geraet: 'FU-20 Lehrumrichter', datum: new Date().toISOString(), parameter: this.p }, null, 2);
  }
  importParams(json) {
    const o = JSON.parse(json);
    const src = o.parameter || o;
    let n = 0;
    for (const [k, v] of Object.entries(src)) if (k in this.p) { this.p[k] = v; n++; }
    this.log(`Parametersatz geladen (${n} Werte)`);
    this.emit();
  }
}

export function fmt(v, d) {
  if (v === undefined || v === null) return '–';
  if (d?.unit === 'hex') return Number(v).toString(16).toUpperCase().padStart(4, '0');
  return Number(v).toFixed(d?.dec ?? 2);
}

export { FAULTS, WARNINGS };
