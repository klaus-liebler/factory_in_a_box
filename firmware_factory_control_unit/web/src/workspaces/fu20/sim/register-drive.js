// Der FU-20 der FCU-Firmware (src/features/fu20) hinter derselben Schnittstelle wie das Browser-Modell
// (drive-base.js DriveBase, wie model.js Drive): Bedienfeld, 3D-Gerät und FU-Assistent bleiben unverändert, gerechnet wird aber im
// Gerät. apply() übernimmt die zuletzt gelesenen Register (Block 300..399) in p und s; jede Bedienhandlung
// wird ein Registerschreibzugriff (Parameter, BopCmd, Makros, Steuerwort/Sollwert, Klemmen, Last).
//
// io = { get(name): number | undefined, write(name, value): Promise<void> } -- name ohne Unterstriche,
// z. B. "VFDCONVEYORP1120" (fu20-app.ts bildet das auf die Registerkarte ab); der zweite FU-20 (Kompressor)
// hat das Präfix VFDCOMPRESSOR (TARGETS).

import { DriveBase } from './drive-base.js';
import { PARAMS, PARAM_BY_ID, FAULTS, WARNINGS } from './params.js';

const TAU = 2 * Math.PI;
const WARN_BITS = [501, 502, 511, 541];
const MODES = ['AUTO', 'HAND', 'JOG'];
const OFFS = ['none', 'OFF1', 'OFF2', 'OFF3'];
/** VfdConveyorBopCmd / VfdCompressorBopCmd (src/features/fu20/fu20_device.hpp BopCommand). */
export const BOP = { on: 1, off1: 2, off2: 3, jogPressed: 4, jogReleased: 5, reverse: 6, ack: 7, mode: 8, mopUp: 9, mopDown: 10, mopUpFast: 11, mopDownFast: 12, leaveSetup: 13 };
const PARAM_ERRORS = { 1: 'Wertebereich', 2: 'kein zulässiger Auswahlwert', 3: 'nur bei P0010 = 1 (Schnellinbetriebnahme) änderbar', 4: 'nur im Stillstand änderbar', 5: 'ohne Wirkung (P0970 nur bei P0010 = 30, P3900 nur bei P0010 = 1)' };

export const regName = (id) => 'VFDCONVEYOR' + id.toUpperCase();

/** Was ein FU-20 der Firmware stellt (src/features/fu20/fu20.cpp): Registerpräfix, Lage der Blöcke und
 *  der PWM-Ausgang, den er bei ...ENABLE = 1 aus seiner Drehzahl setzt. */
export const TARGETS = {
  conveyor: { id: 'conveyor', prefix: 'VFDCONVEYOR', field: 'VfdConveyor', label: 'Förderband', motor: 'Förderbandmotor', pwmReg: 40, pwmName: 'ConveyorPwm', channel: 'TIM4_CH3', hold: 300, input: 300 },
  compressor: { id: 'compressor', prefix: 'VFDCOMPRESSOR', field: 'VfdCompressor', label: 'Kompressor', motor: 'Kompressormotor', pwmReg: 41, pwmName: 'CompressorPwm', channel: 'TIM4_CH4', hold: 200, input: 270 },
};
const scale = (id) => 10 ** (PARAM_BY_ID[id]?.dec ?? 0);

export class RegisterDrive extends DriveBase {
  constructor(io, target = TARGETS.conveyor) {
    super();
    this.io = io;
    this.target = target;
    this.online = false;
    this.zsw = 0;
    this.lastFault = 0;
    this.prevFault = 0;
    this.prevErr = '';
    this.jogTimer = null;
    this.pcSaved = null;
    this.enable = 0;
    this.pwmAtRated = 1000;
    this.outputPwm = 0;  // der Ausgang, den dieser FU-20 stellt (ConveyorPwm / CompressorPwm)
  }

  /** Registername dieses Geräts ohne Unterstriche, z. B. r('ZSW1') = "VFDCOMPRESSORZSW1" beim Kompressor. */
  r(name) { return this.target.prefix + name; }
  regName(id) { return this.target.prefix + id.toUpperCase(); }

  /** Simulationsschritt: gerechnet wird im Gerät, hier läuft nur die Zeit für den Trend. */
  step(dt) {
    if (this.online) this.s.t += dt;
  }

  /** Die gelesenen Register übernehmen (fu20-app.ts nach jedem Lesen). */
  apply() {
    const g = (n) => this.io.get(n);
    if (g(this.r('ZSW1')) === undefined) { this.online = false; this.emit('tick'); return; }
    this.online = true;
    const s = this.s, p = this.p;
    for (const d of PARAMS) {
      if (d.ro) continue;
      const v = g(this.regName(d.id));
      if (v !== undefined) p[d.id] = v / scale(d.id);
    }
    this.zsw = g(this.r('ZSW1'));
    const state = g(this.r('STATE')) ?? 0;
    s.mode = MODES[state & 3] ?? 'AUTO';
    s.off = OFFS[(state >> 2) & 3];
    s.pulses = !!(state & 0x100);
    s.bopRev = !!(state & 0x200);
    s.switchOnInhibit = !!(this.zsw & 64);
    s.fSet = (g(this.r('R0020')) ?? 0) / 100;
    s.fRamp = (g(this.r('R0021')) ?? 0) / 100;
    s.wm = ((g(this.r('R0022')) ?? 0) * TAU) / 60;
    s.voltage = g(this.r('R0025')) ?? 0;
    s.vdc = g(this.r('R0026')) ?? 0;
    s.current = (g(this.r('R0027')) ?? 0) / 100;
    s.torque = (g(this.r('R0031')) ?? 0) / 100;
    s.power = (g(this.r('R0032')) ?? 0) / 1000;
    s.i2t = g(this.r('R0034')) ?? 0;
    s.ident = (g(this.r('IDENTREMAINING')) ?? 0) / 10;
    const wb = g(this.r('WARNINGBITS')) ?? 0;
    s.warnings = new Set(WARN_BITS.filter((_, b) => wb & (1 << b)));
    const di = g(this.r('DI')) ?? 0;
    s.di = [0, 1, 2, 3].map((k) => !!(di & (1 << k)));
    s.ai1 = (g(this.r('AI1')) ?? 0) / 100;
    s.fb = { stw: g(this.r('STW1')) ?? 0x047e, hsw: g(this.r('HSW')) ?? 0 };
    s.load = { ...s.load, torquePct: g(this.r('LOADTORQUE')) ?? s.load.torquePct, inertia: (g(this.r('LOADINERTIA')) ?? s.load.inertia * 10) / 10 };
    s.mains = (g(this.r('MAINS')) ?? 1) !== 0;
    this.enable = g(this.r('ENABLE')) ?? 0;
    this.pwmAtRated = g(this.r('PWMATRATED')) ?? 1000;
    this.outputPwm = g(this.target.pwmName.toUpperCase()) ?? 0;
    this.lastFault = g(this.r('R0947')) ?? 0;

    const fault = g(this.r('FAULT')) ?? 0;
    if (fault && fault !== this.prevFault) {
      s.faultHist.unshift({ code: fault, t: new Date(), f: s.fRamp, i: s.current, vdc: s.vdc });
      if (s.faultHist.length > 8) s.faultHist.pop();
      this.log(`Störung F${fault}: ${FAULTS[fault]?.text ?? ''}`, 'err');
      this.prevFault = fault;
      s.fault = fault;
      this.emit('fault');
    } else if (!fault && this.prevFault) {
      this.log(`F${this.prevFault} quittiert`);
      this.prevFault = 0;
    }
    s.fault = fault;

    const err = `${g(this.r('PARAMERROR')) ?? 0}/${g(this.r('PARAMERRORPAR')) ?? 0}`;
    if (err !== this.prevErr) {
      const [code, par] = err.split('/').map(Number);
      if (code && this.prevErr !== '') this.log(`Gerät lehnt P${String(par).padStart(4, '0')} ab: ${PARAM_ERRORS[code] ?? code}`, 'warn');
      this.prevErr = err;
    }
    this.emit('tick');
  }

  statusWord() { return this.zsw; }
  read(id) { return id === 'r0947' ? this.lastFault : super.read(id); }

  // ---------------------------------------------------------------- Schreibzugriffe
  write(name, value) {
    return this.io.write(name, value).catch((e) => this.log(`Schreiben ${name}: ${e.message}`, 'err'));
  }
  cmd(code) { return this.write(this.r('BOPCMD'), code); }

  set(id, value, opts) {
    const err = super.set(id, value, opts); // dieselben Regeln wie das Gerät, sofort als Rückmeldung
    if (err && !(id === 'P0970' || id === 'P3900')) return err;
    const v = Math.round(Number(value) * scale(id));
    this.write(this.regName(id), v & 0xffff);
    return err;
  }
  applyMacro(kind, nr) {
    if (this.s.pulses) return 'Makros nur im Stillstand';
    this.write(kind === 'Cn' ? this.r('CONNMACRO') : this.r('APPMACRO'), nr);
    this.log(`${kind}${String(nr).padStart(3, '0')} an das Gerät gesendet`);
    return null;
  }
  importParams(json) {
    const o = JSON.parse(json);
    const src = o.parameter || o;
    let n = 0;
    for (const [k, v] of Object.entries(src)) if (PARAM_BY_ID[k] && !PARAM_BY_ID[k].ro) { this.write(this.regName(k), Math.round(v * scale(k)) & 0xffff); n++; }
    this.log(`Parametersatz an das Gerät gesendet (${n} Werte)`);
  }

  bopStart() {
    if (this.source() !== 'BOP') { this.log('Start am Bedienfeld ignoriert: Befehlsquelle ist ' + this.sourceText(), 'warn'); return; }
    this.cmd(BOP.on);
  }
  bopStop(off2 = false) {
    this.cmd(off2 ? BOP.off2 : BOP.off1);
    if (this.s.pc.active) this.patch('pc', { on: false, jog: false });
  }
  bopReverse() { if (this.source() === 'BOP') this.cmd(BOP.reverse); }
  setJog(down) {
    clearInterval(this.jogTimer);
    this.jogTimer = null;
    if (down) {
      this.cmd(BOP.jogPressed);
      this.jogTimer = setInterval(() => this.cmd(BOP.jogPressed), 200); // das Gerät lässt JOG nach 500 ms ohne Wiederholung los
    } else this.cmd(BOP.jogReleased);
  }
  leaveSetup() { if (this.p.P0010 === 1) this.cmd(BOP.leaveSetup); }
  cycleMode() { this.cmd(BOP.mode); }
  mopStep(dir, fast) { this.cmd(dir > 0 ? (fast ? BOP.mopUpFast : BOP.mopUp) : fast ? BOP.mopDownFast : BOP.mopDown); }
  acknowledge() {
    if (!this.s.fault) return false;
    this.cmd(BOP.ack);
    return true;
  }

  patch(key, value) {
    super.patch(key, value);
    const s = this.s;
    if (key === 'di') this.write(this.r('DI'), s.di.reduce((a, b, k) => a | (b ? 1 << k : 0), 0));
    if (key === 'ai1') this.write(this.r('AI1'), Math.round(s.ai1 * 100));
    if (key === 'mains') this.write(this.r('MAINS'), s.mains ? 1 : 0);
    if (key === 'load') {
      this.write(this.r('LOADTORQUE'), Math.round(s.load.torquePct));
      this.write(this.r('LOADINERTIA'), Math.round(s.load.inertia * 10));
    }
    if (key === 'fb') {
      this.write(this.r('STW1'), s.fb.stw & 0xffff);
      this.write(this.r('HSW'), s.fb.hsw & 0xffff);
    }
    if (key === 'pc') this.pcApply(value);
  }

  /** Steuerhoheit der Software: der FU-20 wird für die Dauer auf Feldbus umgestellt (P0700 = P1000 = 5)
   *  und über Steuerwort/Hauptsollwert gefahren; beim Abgeben stellt die Software den alten Stand her. */
  pcApply(value) {
    const s = this.s, p = this.p;
    if (value.active === true && !this.pcSaved) {
      this.pcSaved = { P0700: p.P0700, P1000: p.P1000 };
      this.write(this.regName('P0700'), 5);
      this.write(this.regName('P1000'), 5);
    }
    if (value.active === false && this.pcSaved) {
      this.write(this.r('STW1'), 0x047e);
      this.write(this.regName('P0700'), this.pcSaved.P0700);
      this.write(this.regName('P1000'), this.pcSaved.P1000);
      this.pcSaved = null;
      return;
    }
    if (!s.pc.active) return;
    const on = s.pc.on || s.pc.jog;
    let stw = 0x047e;
    if (s.pc.on) stw |= 1;
    if (s.pc.jog && !s.pc.on) stw |= 0x100;
    const sp = Math.max(-1, Math.min(1, s.pc.setpoint / Math.max(1, p.P2000))) * (s.pc.rev ? -1 : 1);
    this.write(this.r('HSW'), Math.round(sp * 0x3fff) & 0xffff);
    this.write(this.r('STW1'), on ? stw : 0x047e);
  }

  /** Kopplung an den Ausgang: ...Enable und ...PwmAtRated (Seite "Förderband" / "Kompressor" im FU-Assistent). */
  setConveyor(enable, pwmAtRated) {
    if (enable !== undefined) this.write(this.r('ENABLE'), enable ? 1 : 0);
    if (pwmAtRated !== undefined) this.write(this.r('PWMATRATED'), Math.max(0, Math.min(1000, Math.round(pwmAtRated))));
  }
}

export { WARNINGS };
