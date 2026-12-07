// Bedienfeld-Logik (BOP) des FU-20: 6 Tasten (AUS, EIN, M, OK, ▲, ▼), 5-stellige 7-Segment-Anzeige
// mit Symbolen. Das Bedienkonzept folgt der dokumentierten Logik eines Kompaktumrichters:
//   M kurz  : Statusanzeige ↔ Parametermenü, in Eingaben: Abbruch
//   M lang  : Setup-Menü (Schnellinbetriebnahme) bzw. zurück zur Statusanzeige
//   OK kurz : nächster Istwert / Wert bearbeiten / übernehmen / Störung quittieren
//   OK lang : Schnellwahl Parameternummer bzw. ziffernweise Eingabe
//   ▲ / ▼   : blättern, Wert ändern, im Status: MOP-Sollwert (lang = schnell)
//   M + OK  : Betriebsart HAND → JOG → AUTO;  ▲ + ▼ : Drehrichtung umkehren
//   AUS kurz: AUS1 (Rampe); doppelt oder > 3 s: AUS2 (Austrudeln)

import { PARAMS, PARAM_BY_ID, SETUP_MOTOR, SETUP_COMMON, CONN_MACROS, APP_MACROS } from './params.js';

const LONG = 2.0; // s
const STATUS_ITEMS = [
  { id: 'r0021', unit: 'Hz', dec: 2 },
  { id: 'r0025', unit: 'V', dec: 0 },
  { id: 'r0027', unit: 'A', dec: 2 },
  { id: 'r0026', unit: 'V', dec: 0, dc: true },
  { id: 'r0022', unit: 'rpm', dec: 0 },
];

export class Bop {
  constructor(drive) {
    this.d = drive;
    this.mode = 'status'; // status | plist | pedit | pnum | view | setup | msg
    this.statusIdx = 0;
    this.listIdx = 0;
    this.edit = null; // { id, value, digits?, cursor? }
    this.setupIdx = 0;
    this.macroSel = 0;
    this.msg = null; // { text, until, next }
    this.held = {}; // key -> seconds gedrückt
    this.longFired = {};
    this.repeatT = {};
    this.lastStop = -10;
    this.spShowUntil = 0;
    this.t = 0;
    this.comboUsed = false;
  }

  // ------------------------------------------------------------ Listen
  visibleParams() {
    const lvl = this.d.p.P0003;
    return PARAMS.filter((p) => p.level <= lvl);
  }
  setupItems() {
    return [
      ...SETUP_MOTOR.map((id) => ({ kind: 'P', id, group: 0 })),
      { kind: 'Cn', group: 1 },
      { kind: 'AP', group: 2 },
      ...SETUP_COMMON.map((id) => ({ kind: 'P', id, group: 3 })),
      { kind: 'End', group: 4 },
    ];
  }

  flash(text, sec = 1.2, next = null) { this.msg = { text, until: this.t + sec, next: next ?? this.mode }; this.mode = 'msg'; }

  // ------------------------------------------------------------ Tasten
  key(k, down) {
    if (down) {
      if (this.held[k] !== undefined) return;
      this.held[k] = 0; this.longFired[k] = false; this.repeatT[k] = 0;
      if (this.held.M !== undefined && this.held.OK !== undefined) { this.comboUsed = true; this.d.cycleMode(); this.longFired.M = this.longFired.OK = true; return; }
      if (this.held.up !== undefined && this.held.down !== undefined) { this.comboUsed = true; this.d.bopReverse(); this.longFired.up = this.longFired.down = true; return; }
      if (k === 'run') this.onRun(true);
      if (k === 'stop') this.onStop();
      if (k === 'up' || k === 'down') this.onArrow(k === 'up' ? 1 : -1, false);
    } else {
      const dur = this.held[k];
      if (dur === undefined) return;
      const long = this.longFired[k];
      delete this.held[k];
      if (k === 'run') this.onRun(false);
      if (this.comboUsed && Object.keys(this.held).length === 0) { this.comboUsed = false; return; }
      if (long) return;
      if (k === 'M') this.onM(false);
      if (k === 'OK') this.onOK(false);
    }
  }

  tick(dt) {
    this.t += dt;
    // neue Störung: sofort zur Statusanzeige mit Störcode springen
    if (this.d.s.fault && this.d.s.fault !== this.shownFault) { this.mode = 'status'; this.edit = null; this.msg = null; }
    this.shownFault = this.d.s.fault;
    for (const k of Object.keys(this.held)) {
      this.held[k] += dt;
      const h = this.held[k];
      if ((k === 'M' || k === 'OK') && !this.longFired[k] && h >= LONG) {
        this.longFired[k] = true;
        k === 'M' ? this.onM(true) : this.onOK(true);
      }
      if (k === 'stop' && !this.longFired.stop && h >= 3) { this.longFired.stop = true; this.d.bopStop(true); }
      if ((k === 'up' || k === 'down') && !this.longFired[k] && h > 0.5) {
        this.repeatT[k] += dt;
        const period = h > 2.5 ? 0.03 : 0.12;
        while (this.repeatT[k] >= period) { this.repeatT[k] -= period; this.onArrow(k === 'up' ? 1 : -1, h > 2.5); }
      }
    }
    if (this.mode === 'msg' && this.t >= this.msg.until) { this.mode = this.msg.next; this.msg = null; }
  }

  onRun(down) {
    if (this.d.s.mode === 'JOG') { if (this.d.source() === 'BOP') this.d.setJog(down); return; }
    if (down) this.d.bopStart();
  }
  onStop() {
    if (this.t - this.lastStop < 2) { this.d.bopStop(true); this.lastStop = -10; return; }
    this.lastStop = this.t;
    this.d.bopStop(false);
  }

  onM(long) {
    if (long) {
      if (this.mode === 'setup' || (this.mode === 'pedit' && this.edit?.setup)) {
        this.d.leaveSetup();
        this.mode = 'status'; this.edit = null; return;
      }
      if (this.mode !== 'status') { this.mode = 'status'; this.edit = null; return; }
      if (this.d.running) { this.flash('-run-'); return; }
      const err = this.d.set('P0010', 1, { silent: true });
      if (err) { this.flash('Err'); return; }
      this.d.log('Setup-Menü (Schnellinbetriebnahme): P0010 = 1');
      this.mode = 'setup'; this.setupIdx = 0; return;
    }
    switch (this.mode) {
      case 'status': this.mode = 'plist'; break;
      case 'plist': this.mode = 'status'; break;
      case 'view': this.mode = 'plist'; break;
      case 'pedit': case 'pnum':
        this.mode = this.edit?.setup ? 'setup' : 'plist'; this.edit = null; break;
      case 'setup': {
        // nächste Gruppe
        const items = this.setupItems();
        const g = items[this.setupIdx].group;
        const n = items.findIndex((it) => it.group > g);
        this.setupIdx = n < 0 ? items.length - 1 : n;
        this.initMacroSel();
        break;
      }
    }
  }

  onOK(long) {
    const d = this.d;
    if (this.mode === 'status' && d.s.fault && !long) { if (!d.acknowledge()) this.flash('F' + d.s.fault); return; }
    if (long) {
      if (this.mode === 'plist') { this.edit = { num: true, digits: this.listParam().id.slice(1).split('').map(Number), cursor: 0, prefix: this.listParam().id[0] }; this.mode = 'pnum'; }
      else if (this.mode === 'pedit' && !this.edit.digitMode) this.enterDigitMode();
      return;
    }
    switch (this.mode) {
      case 'status': this.statusIdx = (this.statusIdx + 1) % STATUS_ITEMS.length; break;
      case 'plist': {
        const p = this.listParam();
        if (p.ro) { this.mode = 'view'; this.edit = { id: p.id }; } else this.beginEdit(p.id, false);
        break;
      }
      case 'view': this.mode = 'plist'; break;
      case 'pedit':
        if (this.edit.digitMode && this.edit.cursor < this.edit.digits.length - 1) { this.edit.cursor++; return; }
        this.commit(); break;
      case 'pnum':
        if (this.edit.cursor < 3) { this.edit.cursor++; return; }
        this.jumpTo(this.edit.prefix + this.edit.digits.join('')); break;
      case 'setup': {
        const it = this.setupItems()[this.setupIdx];
        if (it.kind === 'P') this.beginEdit(it.id, true);
        else if (it.kind === 'Cn' || it.kind === 'AP') {
          if (this.macroSel !== 0) { const e = d.applyMacro(it.kind, this.macroSel); if (e) { this.flash('Err'); return; } }
          this.setupIdx++; this.initMacroSel();
        } else if (it.kind === 'End') {
          d.set('P3900', 3); this.flash('-End-', 1.2, 'status');
        }
        break;
      }
    }
  }

  onArrow(dir, fast) {
    const d = this.d;
    switch (this.mode) {
      case 'status':
        if (d.setpointSource() === 'MOP' && d.source() === 'BOP') { d.mopStep(dir, fast); this.spShowUntil = this.t + 2; }
        else if (d.setpointSource() === 'MOP') { d.mopStep(dir, fast); this.spShowUntil = this.t + 2; }
        break;
      case 'plist': {
        const n = this.visibleParams().length;
        this.listIdx = (this.listIdx + (fast ? 5 : 1) * dir + n) % n; break;
      }
      case 'pedit': {
        const p = PARAM_BY_ID[this.edit.id];
        if (this.edit.digitMode) {
          const ds = this.edit.digits; const c = this.edit.cursor;
          ds[c] = (ds[c] + dir + 10) % 10; return;
        }
        if (p.enum) {
          const keys = Object.keys(p.enum).map(Number).sort((a, b) => a - b);
          const i = keys.indexOf(this.edit.value);
          this.edit.value = keys[(i + dir + keys.length) % keys.length];
        } else {
          const step = 10 ** -(p.dec ?? 0) * (fast ? 50 : 1);
          this.edit.value = Math.min(p.max, Math.max(p.min, Math.round((this.edit.value + dir * step) / step) * step));
        }
        break;
      }
      case 'pnum': { const ds = this.edit.digits; const c = this.edit.cursor; ds[c] = (ds[c] + dir + 10) % 10; break; }
      case 'setup': {
        const it = this.setupItems()[this.setupIdx];
        if (it.kind === 'Cn' || it.kind === 'AP') {
          const keys = Object.keys(it.kind === 'Cn' ? CONN_MACROS : APP_MACROS).map(Number);
          const i = keys.indexOf(this.macroSel);
          this.macroSel = keys[(i + dir + keys.length) % keys.length];
        } else {
          const n = this.setupItems().length;
          this.setupIdx = (this.setupIdx + dir + n) % n; this.initMacroSel();
        }
        break;
      }
    }
  }

  initMacroSel() { this.macroSel = 0; }
  listParam() { const v = this.visibleParams(); this.listIdx = Math.min(this.listIdx, v.length - 1); return v[this.listIdx]; }

  beginEdit(id, setup) {
    this.edit = { id, value: this.d.p[id], setup, digitMode: false };
    this.mode = 'pedit';
  }
  enterDigitMode() {
    const p = PARAM_BY_ID[this.edit.id];
    const s = Math.abs(this.edit.value).toFixed(p.dec ?? 0).replace('.', '');
    const len = Math.min(5, Math.max(s.length, String(Math.floor(p.max)).length + (p.dec ?? 0)));
    this.edit.digits = s.padStart(len, '0').slice(-5).split('').map(Number);
    this.edit.digitMode = true; this.edit.cursor = 0;
  }
  commit() {
    const p = PARAM_BY_ID[this.edit.id];
    let v = this.edit.value;
    if (this.edit.digitMode) v = Number(this.edit.digits.join('')) / 10 ** (p.dec ?? 0);
    const err = this.d.set(p.id, v);
    const setup = this.edit.setup;
    this.edit = null;
    if (err) { this.d.log('BOP: ' + err, 'warn'); this.flash('Err', 1.2, setup ? 'setup' : 'plist'); return; }
    if (setup) { this.setupIdx = Math.min(this.setupIdx + 1, this.setupItems().length - 1); this.initMacroSel(); this.mode = 'setup'; }
    else this.mode = 'plist';
  }
  jumpTo(id) {
    const vis = this.visibleParams();
    const num = Number(id.slice(1));
    let i = vis.findIndex((p) => Number(p.id.slice(1)) === num); // r und P teilen den Nummernraum
    if (i < 0) {
      // nächstgrößerer sichtbarer Parameter
      i = vis.findIndex((p) => Number(p.id.slice(1)) >= num);
      if (i < 0) i = 0;
      this.flash('nOnE', 0.8, 'plist');
    } else this.mode = 'plist';
    this.listIdx = i; this.edit = null;
  }

  // ------------------------------------------------------------ Anzeige
  /** Liefert die Anzeige: Text (max. 5 Zeichen + Punkte), Einheit, Symbole, Blinken. */
  display() {
    const d = this.d, s = d.s;
    const blink = Math.floor(this.t * 2.5) % 2 === 0;
    const icons = {
      hand: s.mode === 'HAND' || (s.mode === 'JOG' && blink),
      run: s.pulses,
      rev: s.fRamp < -0.01 || (s.fRamp === 0 && (d.source() === 'BOP' ? s.bopRev : false)),
      warn: s.warnings.size > 0 || !!s.fault,
      fault: !!s.fault,
      setup: this.mode === 'setup' || !!this.edit?.setup,
      pc: d.source() === 'PC',
      dc: false,
    };
    let text = '', unit = '', cursor = -1, dim = false;
    const num = (v, dec) => {
      const t = Number(v).toFixed(dec);
      return t.length - (t.includes('.') ? 1 : 0) > 5 ? Number(v).toFixed(Math.max(0, dec - 1)) : t;
    };
    switch (this.mode) {
      case 'msg': text = this.msg.text; break;
      case 'status': {
        if (s.fault) { text = blink ? 'F' + String(s.fault).padStart(4, ' ') : ''; break; }
        if (this.t < this.spShowUntil) { text = num(d.p.P1040, 2); unit = 'Hz'; dim = !blink; icons.setup = false; icons.sp = true; break; }
        const warn = [...s.warnings][0];
        if (warn && Math.floor(this.t / 1.2) % 3 === 2) { text = 'A' + String(warn).padStart(4, ' '); break; }
        const it = STATUS_ITEMS[this.statusIdx];
        let v = d.read(it.id);
        if (it.id === 'r0021' || it.id === 'r0022') v = Math.abs(v);
        text = num(v, it.dec); unit = it.unit; icons.dc = !!it.dc;
        break;
      }
      case 'plist': text = this.listParam().id; break;
      case 'view': {
        const p = PARAM_BY_ID[this.edit.id];
        const v = d.read(p.id);
        text = p.unit === 'hex' ? Number(v).toString(16).toUpperCase().padStart(4, '0') : num(v, p.dec);
        unit = unitShort(p.unit);
        break;
      }
      case 'pedit': {
        const p = PARAM_BY_ID[this.edit.id];
        unit = unitShort(p.unit);
        if (this.edit.digitMode) {
          const ds = this.edit.digits.slice();
          const dec = p.dec ?? 0;
          text = ds.map((x, i) => x + (dec && i === ds.length - dec - 1 ? '.' : '')).join('');
          cursor = 5 - ds.length + this.edit.cursor;
          if (!blink) dim = 'cursor';
        } else { text = num(this.edit.value, p.dec ?? 0); if (!blink) dim = true; }
        break;
      }
      case 'pnum': text = this.edit.prefix + this.edit.digits.join(''); cursor = this.edit.cursor + 1; if (!blink) dim = 'cursor'; break;
      case 'setup': {
        const it = this.setupItems()[this.setupIdx];
        if (it.kind === 'P') text = it.id;
        else if (it.kind === 'End') text = '-End-';
        else { text = it.kind + String(this.macroSel).padStart(3, '0'); if (!blink) dim = true; }
        break;
      }
    }
    return { text, unit, icons, cursor, dim };
  }

  /** Kurzbeschreibung für die Hilfezeile unter dem Gerät. */
  hint() {
    const d = this.d;
    switch (this.mode) {
      case 'status': return d.s.fault ? 'Störung – OK quittiert' : `Status: ${['Ausgangsfrequenz', 'Ausgangsspannung', 'Ausgangsstrom', 'Zwischenkreisspannung', 'Drehzahl'][this.statusIdx]} · OK = nächster Istwert · ▲▼ = Sollwert (MOP) · M = Parametermenü · M lang = Setup`;
      case 'plist': { const p = this.listParam(); return `${p.id} ${p.name} · OK = ${p.ro ? 'anzeigen' : 'bearbeiten'} · OK lang = Nummer direkt eingeben · M = zurück`; }
      case 'view': { const p = PARAM_BY_ID[this.edit.id]; return `${p.id} ${p.name} (nur lesbar)`; }
      case 'pedit': { const p = PARAM_BY_ID[this.edit.id]; const e = p.enum?.[this.edit.value]; return `${p.id} ${p.name}${e ? ' = ' + e : ''} · ▲▼ ändern · OK übernehmen · OK lang = ziffernweise · M = Abbruch`; }
      case 'pnum': return 'Parameternummer ziffernweise: ▲▼ Ziffer, OK nächste Ziffer';
      case 'setup': {
        const it = this.setupItems()[this.setupIdx];
        if (it.kind === 'P') return `Setup ${it.id} ${PARAM_BY_ID[it.id].name} · OK bearbeiten · ▲▼ blättern · M = nächste Gruppe · M lang = verlassen`;
        if (it.kind === 'Cn') return `Verschaltungsmakro Cn${String(this.macroSel).padStart(3, '0')}: ${CONN_MACROS[this.macroSel].name} · OK übernehmen`;
        if (it.kind === 'AP') return `Anwendungsmakro AP${String(this.macroSel).padStart(3, '0')}: ${APP_MACROS[this.macroSel].name} · OK übernehmen`;
        return 'Ende: OK schließt die Schnellinbetriebnahme ab (P3900 = 3, P0010 = 0)';
      }
      default: return '';
    }
  }
}

function unitShort(u) {
  return { Hz: 'Hz', A: 'A', V: 'V', '1/min': 'rpm', s: 's', '%': '%', kW: 'kW' }[u] || '';
}
