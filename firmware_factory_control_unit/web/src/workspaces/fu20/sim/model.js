// Simulierter Umrichter "FU-20": Parameterspeicher, Befehls-/Sollwertkanal, Hochlaufgeber mit
// Verrundung, U/f-Steuerung, einfaches Asynchronmotor- und Lastmodell, Zwischenkreis, I²t, Störungen.
// Die Physik ist didaktisch vereinfacht (keine Ersatzschaltbild-Rechnung), zeigt aber die typischen
// Effekte: Stromgrenze beim Beschleunigen, Überspannung beim Bremsen, Schlupf unter Last.

import { DriveBase, CONVERTER, fmt } from './drive-base.js';
import { FAULTS, WARNINGS } from './params.js';

const TAU = 2 * Math.PI;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export { CONVERTER, defaults, fmt } from './drive-base.js';

/** Der FU-20 im Browser: Bedienhandlungen, Befehlskanal und die Physik (Offline-Demo, gen_reference.mjs). */
export class Drive extends DriveBase {
  bopStart() {
    if (this.source() !== 'BOP') { this.log('Start am Bedienfeld ignoriert: Befehlsquelle ist ' + this.sourceText(), 'warn'); return; }
    this.s.bopOn = true; this.emit();
  }
  bopStop(off2 = false) {
    // AUS am Bedienfeld wirkt immer (Sicherheit), AUS2 = Austrudeln
    this.s.bopOn = false;
    if (this.s.mode === 'JOG') this.s.bopJog = false;
    if (this.source() !== 'BOP' && !off2) this.log('AUS1 am Bedienfeld', 'warn');
    if (off2) { this.coast('AUS2 vom Bedienfeld (doppelt/lang gedrückt)'); this.s.bopOn = false; if (this.s.pc.active) this.s.pc.on = false; }
    else if (this.source() !== 'BOP') { this.s.pc.on = false; }
    this.emit();
  }
  bopReverse() {
    if (this.source() !== 'BOP') return;
    this.s.bopRev = !this.s.bopRev; this.log(`Drehrichtung ${this.s.bopRev ? 'links (reversiert)' : 'rechts'}`); this.emit();
  }
  setJog(down) { this.s.bopJog = !!down; this.emit(); }
  leaveSetup() { if (this.p.P0010 === 1) { this.p.P0010 = 0; this.log('Setup-Menü verlassen ohne Abschluss (P0010 = 0)'); } }
  cycleMode() {
    const order = ['HAND', 'JOG', 'AUTO'];
    let next = order[(order.indexOf(this.s.mode) + 1) % 3];
    if (next === 'JOG' && this.s.pulses) next = 'AUTO'; // JOG nur im Stillstand
    if (next === 'HAND' || next === 'JOG') this.s.bopOn = this.s.bopOn && next === 'HAND';
    this.s.mode = next;
    this.log(`Betriebsart ${next}`);
    this.emit();
  }
  mopStep(dir, fast) {
    const step = fast ? 1 : 0.1;
    let v = this.p.P1040 + dir * step;
    v = clamp(v, this.p.P1110 ? 0 : -this.p.P1082, this.p.P1082);
    this.p.P1040 = Math.round(v * 100) / 100;
    this.emit();
  }
  acknowledge() {
    if (!this.s.fault) return false;
    const code = this.s.fault;
    if (code === 11 && this.s.i2t > 100) { this.log('F11 kann erst quittiert werden, wenn r0034 < 100 %', 'warn'); return false; }
    if (code === 3 && !this.s.mains) return false;
    this.s.fault = 0;
    this.s.switchOnInhibit = true;
    this.s.bopOn = false; this.s.pc.on = false;
    this.log(`F${code} quittiert`);
    this.emit();
    return true;
  }
  coast(reason) {
    this.s.pulses = false; this.s.fRamp = 0; this.s.accel = 0; this.s.off = 'OFF2';
    if (reason) this.log(reason, 'warn');
  }
  trip(code) {
    if (this.s.fault) return;
    this.s.fault = code;
    this.s.faultHist.unshift({ code, t: new Date(), f: this.s.fRamp, i: this.s.current, vdc: this.s.vdc });
    if (this.s.faultHist.length > 8) this.s.faultHist.pop();
    this.coast();
    this.log(`Störung F${code}: ${FAULTS[code]?.text ?? ''}`, 'err');
    this.emit('fault');
  }

  // ---------------------------------------------------------------- Ein/Aus und Sollwert ermitteln
  commands() {
    const s = this.s, p = this.p;
    const src = this.source();
    let on = false, rev = false, jog = false, ack = false, off3 = false;
    const diFunc = [p.P0701, p.P0702, p.P0703, p.P0704];
    if (src === 'BOP') { on = s.mode === 'JOG' ? s.bopJog : s.bopOn; rev = s.bopRev; jog = s.mode === 'JOG'; }
    else if (src === 'PC') { on = s.pc.on || s.pc.jog; rev = s.pc.rev; jog = s.pc.jog && !s.pc.on; }
    else if (src === 'DI') {
      diFunc.forEach((f, k) => {
        if (!s.di[k]) return;
        if (f === 1) on = true; if (f === 12) rev = true; if (f === 9) ack = true; if (f === 10) { on = true; jog = true; }
      });
    } else if (src === 'FB') {
      const w = s.fb.stw;
      on = !!(w & 1) && !!(w & 8); rev = !!(w & 0x800); ack = !!(w & 0x80); jog = !!(w & 0x100) && !(w & 1);
      if (w & 0x100) on = true;
      if (!(w & 2)) { if (s.pulses) this.coast('AUS2 über Feldbus-Steuerwort'); on = false; }
      if (!(w & 4)) off3 = true;
    }
    // Quittieren über Flanke
    if (ack && !s.prevAck) this.acknowledge();
    s.prevAck = ack;
    // Einschaltsperre: nach Störung/AUS2 muss EIN erst einmal weg sein (Klemmen/Feldbus)
    if (!on) s.switchOnInhibit = false;
    if (s.switchOnInhibit && (src === 'DI' || src === 'FB') && on && !s.prevOn) s.switchOnInhibit = false;
    const inhibited = s.switchOnInhibit && (src === 'DI' || src === 'FB');
    s.prevOn = on;
    // Sollwert
    let f = 0;
    const ss = this.setpointSource();
    if (jog) f = p.P1058;
    else if (ss === 'MOP') f = p.P1040;
    else if (ss === 'PC') f = s.pc.setpoint;
    else if (ss === 'AI1') f = (s.ai1 / 10) * p.P1082;
    else if (ss === 'FF') {
      let k = 0;
      diFunc.forEach((fn, i) => { if (fn === 15) { if (s.di[i]) f += [p.P1001, p.P1002, p.P1003][k] ?? 0; k++; } });
    } else if (ss === 'FB') f = ((s.fb.hsw << 16 >> 16) / 0x4000) * p.P2000;
    if (rev) f = -f;
    return { on: on && !inhibited, inhibited, jog, off3, fRaw: f };
  }

  // ---------------------------------------------------------------- Zeitschritt
  step(dt) {
    const N = Math.max(1, Math.ceil(dt / 0.002));
    for (let i = 0; i < N; i++) this.substep(dt / N);
    this.s.t += dt;
    this.emit('tick');
  }

  substep(dt) {
    const s = this.s, p = this.p;
    s.warnings.delete(501); s.warnings.delete(502);
    if (!s.mains) { if (!s.fault && s.vdc < CONVERTER.vdcUnder) this.trip(3); }
    const cmd = this.commands();

    // Sollwertbegrenzung
    let f = cmd.fRaw;
    if (p.P1110 && f < 0) f = 0;
    const sign = f < 0 ? -1 : 1;
    let mag = Math.min(Math.abs(f), p.P1082);
    if (!cmd.jog) mag = Math.max(mag, p.P1080);
    s.fSet = sign * mag;

    // Einschalten
    if (cmd.on && !s.pulses && !s.fault) {
      if (p.P0010 !== 0) {
        if (!this._p10warned) this.log('Start abgelehnt: P0010 ≠ 0 (Inbetriebnahme läuft)', 'warn');
        this._p10warned = true;
      } else if (s.vdc > CONVERTER.vdcUnder) {
        s.pulses = true; s.off = 'none'; this._p10warned = false;
        if (p.P1900 === 2) { s.ident = 3; this.log('Motordatenidentifikation gestartet'); }
        else this.log(cmd.jog ? 'JOG ein' : 'EIN');
      }
    }
    if (!cmd.on && s.pulses && s.off === 'none') { s.off = cmd.off3 ? 'OFF3' : 'OFF1'; this.log(cmd.off3 ? 'AUS3 (Schnellhalt)' : 'AUS1 (Rücklauf)'); }
    if (cmd.on && s.pulses && s.off !== 'none') s.off = 'none';

    // Motordatenidentifikation
    if (s.ident > 0 && s.pulses) {
      s.ident -= dt; s.fRamp = 0; s.current = p.P0305 * 0.6; s.voltage = p.P0304 * 0.05; s.torque = 0;
      if (s.ident <= 0) {
        s.ident = 0; this.p.P1900 = 0; s.warnings.delete(541); s.pulses = false; s.bopOn = false; s.pc.on = false; s.off = 'OFF1';
        this.log('Identifikation beendet: Ständerwiderstand gemessen (simuliert). Bitte neu starten.');
      }
      return;
    }

    // Ziel des Hochlaufgebers
    let target = 0;
    if (s.pulses && s.off === 'none') target = s.fSet;
    const fmax = Math.max(1, p.P1082);
    let tUp = cmd.jog ? p.P1060 : p.P1120;
    let tDn = s.off === 'OFF3' ? p.P1135 : cmd.jog ? p.P1060 : p.P1121;
    const aUp = tUp > 0 ? fmax / tUp : 1e5;
    const aDn = tDn > 0 ? fmax / tDn : 1e5;
    const tr = p.P1130;

    // Rampe mit Verrundung (ruckbegrenzt)
    let a = s.accel;
    const err = target - s.fRamp;
    const away = (dir) => (s.fRamp === 0 ? true : Math.sign(dir) === Math.sign(s.fRamp));
    const dirWanted = Math.sign(err);
    const aLim = away(dirWanted) ? aUp : aDn;
    if (tr <= 0) {
      a = clamp(err / dt, -aLim, aLim);
    } else {
      const jerk = aLim / tr;
      const brake = (a * Math.abs(a)) / (2 * jerk); // Strecke, um a auf 0 abzubauen
      const aDes = Math.abs(err) < 1e-4 ? 0 : Math.sign(err - brake) * aLim;
      a += clamp(aDes - a, -jerk * dt, jerk * dt);
      a = clamp(a, -aLim, aLim);
      if (Math.abs(err) < 0.002 && Math.abs(a) < jerk * dt * 2) { a = err / dt; }
      if ((err > 0 && a * dt > err) || (err < 0 && a * dt < err)) a = err / dt; // nie über das Ziel hinaus
    }

    // Motor- und Lastmodell
    const pp = this.polePairs();
    const Jm = this.rotorInertia();
    const J = Jm * (1 + s.load.inertia);
    const TN = this.ratedTorque();
    const sN = this.ratedSlip();
    const wsN = (TAU * p.P0310) / pp;
    const m = Math.sqrt(1 - p.P0308 * p.P0308); // Magnetisierungsanteil
    const IN = p.P0305;

    const slipOf = (fr) => (s.pulses ? ((TAU * fr) / pp - s.wm) / (wsN * sN) : 0); // 1 = Nennschlupf
    const torqueAt = (fr) => {
      if (!s.pulses) return 0;
      // Kippmoment, bei kleiner Frequenz abhängig vom Boost
      const boostK = clamp(0.55 + (p.P1310 + (Math.abs(a) > 0 && away(Math.sign(a)) ? p.P1312 : 0)) / 200, 0.55, 1);
      const lowF = clamp(Math.abs(fr) / (0.2 * p.P0310), 0, 1);
      const Tk = TN * 2.5 * (boostK + (1 - boostK) * lowF);
      return clamp(TN * slipOf(fr), -Tk, Tk);
    };
    // Strom aus dem Schlupf (bei großem Schlupf steigt er weiter, das Moment nicht: Anlaufstrom)
    const curOf = (fr) => (s.pulses ? IN * Math.sqrt(m * m + (1 - m * m) * Math.min(36, slipOf(fr) ** 2)) : 0);

    let fNext = s.fRamp + a * dt;
    if (Math.sign(fNext - target) === Math.sign(err) && err !== 0 && Math.abs(fNext - s.fRamp) > Math.abs(err)) fNext = target;

    // Imax-Regler: Frequenz so führen, dass der Strom an der Grenze bleibt (Rampe wird gestreckt)
    const Ilim = this.currentLimit();
    let I = curOf(fNext);
    if (s.pulses && I > 2.5 * CONVERTER.ratedCurrent && tUp < 0.2) { this.trip(1); return; }
    if (s.pulses && I > Ilim) {
      s.warnings.add(501);
      const slipAllowed = Math.sqrt(Math.max(0, ((Ilim / IN) ** 2 - m * m) / (1 - m * m)));
      const fRotor = (s.wm * pp) / TAU;
      const dir = Math.sign(fNext - fRotor) || 1;
      const fLim = ((s.wm + dir * slipAllowed * wsN * sN) * pp) / TAU;
      if (Math.abs(fNext - fRotor) > Math.abs(fLim - fRotor)) fNext = fLim; // beim Hoch- und beim Rücklauf
      a = (fNext - s.fRamp) / dt;
      I = curOf(fNext);
    }
    let T = torqueAt(fNext);

    // Zwischenkreis: Rückspeisung beim Bremsen
    const C = CONVERTER.capacitance;
    const vNom = (s.mains ? CONVERTER.mains : 0) * 1.35;
    const vdcAfter = (Tq, Ic) => {
      const Pmech = Tq * s.wm;
      const Ploss = 15 + 0.25 * Math.abs(Pmech) + 20 * (Ic / IN) ** 2;
      const E = 0.5 * C * s.vdc * s.vdc + (-Pmech - Ploss) * dt;
      let v = Math.sqrt(Math.max(0, (2 * E) / C));
      if (s.mains && v < vNom - 8 * (Ic / IN)) v = vNom - 8 * (Ic / IN); // Gleichrichter stützt
      return v;
    };
    let vdc = vdcAfter(T, I);
    if (p.P1240 && vdc > CONVERTER.vdcWarn && vdc > s.vdc && s.pulses) {
      // Vdc-max-Regler: Frequenz auf Läuferfrequenz halten -> kein Bremsmoment, Verluste bauen ab
      s.warnings.add(502);
      const fRotor = (s.wm * pp) / TAU;
      if (Math.abs(fNext) < Math.abs(fRotor)) fNext = fRotor * 0.999;
      a = (fNext - s.fRamp) / dt;
      T = torqueAt(fNext); I = curOf(fNext);
      vdc = vdcAfter(T, I);
    }
    s.vdc = vdc;
    if (vdc > CONVERTER.vdcTrip) { this.trip(2); return; }
    const Pmech = T * s.wm;

    // Mechanik
    const Tload = s.load.torquePct / 100 * TN + (Math.abs(s.wm) < 0.5 ? s.load.breakawayPct / 100 * TN : 0);
    let Tnet = T;
    if (Math.abs(s.wm) > 1e-3) Tnet -= Math.sign(s.wm) * Tload;
    else if (Math.abs(T) > Tload) Tnet -= Math.sign(T) * Tload;
    else Tnet = 0;
    s.wm += (Tnet / J) * dt;
    if (!s.pulses) {
      // austrudeln
      const Tf = Tload + 0.02 * TN;
      const dw = (Tf / J) * dt;
      s.wm = Math.abs(s.wm) <= dw ? 0 : s.wm - Math.sign(s.wm) * dw;
    }

    s.fRamp = s.pulses ? fNext : 0;
    s.accel = s.pulses && fNext !== target ? a : 0; // am Ziel angekommen: Beschleunigung abbauen, kein Überschwingen
    s.torque = T;
    s.current = I;
    const f0 = Math.abs(s.fRamp);
    let uf = p.P1300 === 2 ? (f0 / p.P0310) ** 2 : f0 / p.P0310;
    const boostV = (p.P1310 / 100) * 0.04 * p.P0304 * clamp(1 - f0 / (0.5 * p.P0310), 0, 1);
    s.voltage = s.pulses ? Math.min(p.P0304 * uf + boostV, s.vdc / Math.SQRT2) : 0;
    s.power = Pmech / 1000;

    // Abschaltung beendet, wenn Rücklauf bei 0
    if (s.pulses && s.off !== 'none' && Math.abs(s.fRamp) < 0.01) {
      s.pulses = false; s.fRamp = 0; s.accel = 0;
      if (s.pc.jog) {/* keep */}
      this.log('Stillstand erreicht, Impulse gesperrt');
    }

    // I²t-Motormodell (Zeitkonstante für den Unterricht verkürzt: 60 s)
    const nRel = Math.abs(s.wm) / ((TAU * p.P0311) / 60);
    const cool = p.P0335 ? 1 : 0.4 + 0.6 * Math.min(1, nRel);
    const target2 = ((I / IN) ** 2 * 85) / cool; // Nennstrom bei voller Kühlung -> 85 %
    s.i2t += ((target2 - s.i2t) / 60) * dt;
    if (s.i2t >= 100) s.warnings.add(511); else s.warnings.delete(511);
    if (s.i2t >= 110) this.trip(11);
  }

  // ---------------------------------------------------------------- Zustand für Synchronisation
  snapshot() {
    const s = this.s;
    return { p: { ...this.p }, s: { ...s, warnings: [...s.warnings], pc: { ...s.pc }, di: [...s.di], fb: { ...s.fb }, load: { ...s.load } }, events: this.events.slice(0, 50) };
  }
  restore(snap) {
    this.p = snap.p;
    const w = new Set(snap.s.warnings);
    this.s = { ...snap.s, warnings: w };
    this.s.faultHist = (snap.s.faultHist || []).map((h) => ({ ...h, t: new Date(h.t) }));
    this.events = (snap.events || []).map((e) => ({ ...e, t: new Date(e.t) }));
    this.emit('tick');
  }

}

export { FAULTS, WARNINGS };
