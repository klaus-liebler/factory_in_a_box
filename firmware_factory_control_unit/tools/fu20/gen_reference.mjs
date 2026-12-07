// Erzeugt Referenzverläufe aus dem JS-Modell für den C++-Host-Test.
import { Drive } from '../../web/src/workspaces/fu20/sim/model.js';
const scen = {
  hochlauf: (d) => { d.p.P1040 = 50; d.bopStart(); },
  rampe_kurz_imax: (d) => { d.p.P1040 = 50; d.p.P1120 = 0.5; d.s.load.inertia = 30; d.bopStart(); },
  rampe_null_f1: (d) => { d.p.P1040 = 50; d.p.P1120 = 0; d.bopStart(); },
  verrundung: (d) => { d.p.P1040 = 40; d.p.P1120 = 4; d.p.P1130 = 1; d.bopStart(); },
};
const out = [];
for (const [name, init] of Object.entries(scen)) {
  const d = new Drive(); init(d);
  for (let k = 1; k <= 20; k++) { for (let i = 0; i < 10; i++) d.step(0.05); out.push([name, k * 0.5, d.s.fRamp, d.read('r0022'), d.s.current, d.s.vdc, d.s.fault]); }
}
// F2: hochlaufen, dann mit kurzer Rücklaufzeit bremsen
for (const vdcCtl of [0, 1]) {
  const d = new Drive(); d.p.P1040 = 50; d.bopStart();
  for (let i = 0; i < 240; i++) d.step(0.05);
  d.p.P1240 = vdcCtl; d.p.P1121 = 0.5; d.s.load.inertia = 40;
  for (let i = 0; i < 60; i++) d.step(0.05);
  d.bopStop();
  for (let k = 1; k <= 10; k++) { for (let i = 0; i < 4; i++) d.step(0.05); out.push([vdcCtl ? 'bremsen_vdc_regler' : 'bremsen_f2', k * 0.2, d.s.fRamp, d.read('r0022'), d.s.current, d.s.vdc, d.s.fault]); }
}
console.log('// Erzeugt von gen_reference.mjs aus model.js – nicht von Hand ändern.');
console.log('// {Szenario, t [s], f [Hz], n [1/min], I [A], Vdc [V], Störung}');
for (const r of out) console.log(`{"${r[0]}", ${r[1].toFixed(2)}f, ${r[2].toFixed(3)}f, ${r[3].toFixed(1)}f, ${r[4].toFixed(4)}f, ${r[5].toFixed(1)}f, ${r[6]}},`);
