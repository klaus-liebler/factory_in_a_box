// Konfigurationssoftware "FU-Assistent" (Browser-Nachbildung einer Inbetriebnahme-Software):
// Übersicht, Inbetriebnahme-Assistent, Parameterbaum, Steuertafel/Klemmen/Last, Trend, Diagnose,
// FCU-Kopplung, Sichern. Bedienlogik angelehnt an die öffentlich dokumentierten Oberflächen
// (Inbetriebnahme-Tool und Web-Server-Modul eines Kompaktumrichters), Gestaltung eigen.

import { PARAMS, PARAM_BY_ID, GROUPS, CONN_MACROS, APP_MACROS, FAULTS, WARNINGS, SETUP_MOTOR } from './params.js';
import { fmt } from './drive-base.js';
import { TARGETS } from './register-drive.js';
import { h, esc, de, toast, download } from '../../devsim.ts';

const nf = (v, d = 2) => de(Number(v), d);

const PAGES = [
  ['home', 'Übersicht', '◉'],
  ['wizard', 'Inbetriebnahme', '✓'],
  ['params', 'Parameter', '≡'],
  ['control', 'Bedienen & Klemmen', '▶'],
  ['trend', 'Trend', '∿'],
  ['diag', 'Diagnose', '⚠'],
  ['fcu', 'Förderband', '⇄'],
  ['backup', 'Sichern', '⤓'],
];

export class Software {
  constructor(root, drive, fcu, trend) {
    this.d = drive; this.fcu = fcu; this.trend = trend;
    this.t = drive.target ?? TARGETS.conveyor;  // was dieser FU-20 stellt: Förderband oder Kompressor
    this.root = root;
    this.page = 'home';
    this.paramGroup = 'ALL';
    this.paramFilter = '';
    this.onlyChanged = false;
    this.wiz = { step: 0, data: null };
    root.classList.add('sw');
    root.innerHTML = '';
    root.append(h(`<div class="sw-top">
        <div class="sw-brand"><b>FU-Assistent</b><span>Inbetriebnahme-Software (Lehrversion)</span></div>
        <div class="sw-conn"><span class="dot on" data-live="dot"></span> <span data-live="conn">FU-20 in der FCU</span></div>
        <div class="sw-live">
          <span data-live="state" class="pill"></span>
          <span><small>Ist</small> <b data-live="f"></b> Hz</span>
          <span><small>Strom</small> <b data-live="i"></b> A</span>
          <span><small>Quelle</small> <b data-live="src"></b></span>
        </div>
        <div class="sw-quick">
          <button data-act="pcStart" class="go" title="EIN (nur mit Steuerhoheit)">▶</button>
          <button data-act="pcStop" class="stop" title="AUS1">■</button>
          <button data-act="ack" title="Störung quittieren">Quittieren</button>
        </div>
      </div>`));
    const body = h('<div class="sw-body"></div>');
    this.nav = h('<nav class="sw-nav"></nav>');
    for (const [id, name, ic] of PAGES) {
      const b = h(`<button data-page="${id}"><span class="ic">${ic}</span>${id === 'fcu' ? this.t.label : name}</button>`);
      b.onclick = () => this.show(id);
      this.nav.append(b);
    }
    this.main = h('<main class="sw-main"></main>');
    body.append(this.nav, this.main);
    root.append(body);
    root.querySelector('[data-act=pcStart]').onclick = () => this.pcStart();
    root.querySelector('[data-act=pcStop]').onclick = () => this.pcStop();
    root.querySelector('[data-act=ack]').onclick = () => this.d.acknowledge();
    this.show('home');
  }

  pcStart() {
    if (!this.d.s.pc.active) { this.toast('Für EIN aus der Software zuerst die Steuerhoheit übernehmen (Seite „Bedienen“).', 'warn'); this.show('control'); return; }
    this.d.patch('pc', { on: true });
  }
  pcStop() {
    if (this.d.s.pc.active) this.d.patch('pc', { on: false, jog: false });
    else this.d.bopStop(false);
  }

  toast(text, kind = 'info') { toast(this.root, text, kind); }

  show(page) {
    this.page = page;
    for (const b of this.nav.children) b.classList.toggle('active', b.dataset.page === page);
    this.main.innerHTML = '';
    this['page_' + page]();
    this.tick(true);
  }

  // ------------------------------------------------------------------ Übersicht
  page_home() {
    const m = this.main;
    m.append(h(`<h2>Übersicht</h2>`));
    m.append(h(`<div class="cards">
      ${['f:Ausgangsfrequenz r0021:Hz', 'n:Drehzahl r0022:1/min', 'i:Ausgangsstrom r0027:A', 'u:Ausgangsspannung r0025:V', 'vdc:Zwischenkreis r0026:V', 't:Drehmoment r0031:Nm', 'pw:Leistung r0032:kW', 'i2t:Motorauslastung r0034:%']
        .map((x) => { const [k, l, u] = x.split(':'); return `<div class="card"><div class="lbl">${l}</div><div class="val"><b data-live="${k}"></b> <small>${u}</small></div><div class="bar"><i data-bar="${k}"></i></div></div>`; }).join('')}
    </div>`));
    m.append(h(`<div class="grid2">
      <section class="box"><h3>Zustand</h3>
        <table class="kv">
          <tr><td>Betriebszustand</td><td data-live="state2"></td></tr>
          <tr><td>Betriebsart (Bedienfeld)</td><td data-live="mode"></td></tr>
          <tr><td>Befehlsquelle</td><td data-live="srcLong"></td></tr>
          <tr><td>Sollwertquelle</td><td data-live="spsrc"></td></tr>
          <tr><td>Sollwert nach Begrenzung r0020</td><td><b data-live="fset"></b> Hz</td></tr>
          <tr><td>Grenzen P1080 … P1082</td><td data-live="limits"></td></tr>
          <tr><td>Rampen P1120 / P1121</td><td data-live="ramps"></td></tr>
          <tr><td>${this.t.label}-PWM (FCU, Register ${this.t.pwmReg})</td><td><b data-live="pwm"></b> ‰</td></tr>
        </table>
      </section>
      <section class="box"><h3>Meldungen</h3><div data-live="msgs" class="msgs"></div>
        <h3 style="margin-top:14px">Letzte Ereignisse</h3><div data-live="events" class="events"></div></section>
    </div>`));
  }

  // ------------------------------------------------------------------ Assistent
  page_wizard() {
    const steps = ['Grundeinstellung', 'Motordaten', 'Verschaltung', 'Anwendung', 'Sollwert & Rampen', 'Zusammenfassung'];
    const m = this.main;
    if (!this.wiz.data) this.wiz.data = { ...this.d.p, Cn: 0, AP: 0 };
    const D = this.wiz.data;
    const st = this.wiz.step;
    m.append(h(`<h2>Inbetriebnahme-Assistent</h2>`));
    m.append(h(`<p class="muted">Der Assistent entspricht der Schnellinbetriebnahme (P0010 = 1 … P3900). Werte werden erst mit „Übernehmen“ ins Gerät geschrieben. Das Gerät muss stehen.</p>`));
    m.append(h(`<ol class="steps">${steps.map((s, i) => `<li class="${i === st ? 'cur' : i < st ? 'done' : ''}" data-step="${i}">${i + 1}. ${s}</li>`).join('')}</ol>`));
    m.querySelectorAll('.steps li').forEach((li) => (li.onclick = () => { this.wiz.step = +li.dataset.step; this.show('wizard'); }));
    const box = h('<section class="box wiz"></section>');
    m.append(box);
    const field = (id) => {
      const p = PARAM_BY_ID[id];
      if (p.enum) return `<label class="fld"><span>${id} ${esc(p.name)}</span><select data-w="${id}">${Object.entries(p.enum).map(([k, v]) => `<option value="${k}" ${+k === D[id] ? 'selected' : ''}>${k}: ${esc(v)}</option>`).join('')}</select><em>${esc(p.desc)}</em></label>`;
      return `<label class="fld"><span>${id} ${esc(p.name)}</span><div class="inp"><input type="number" step="any" data-w="${id}" value="${D[id]}" min="${p.min}" max="${p.max}"><i>${p.unit || ''}</i></div><em>${esc(p.desc)}</em></label>`;
    };
    if (st === 0) box.append(h(`<div>${field('P0100')}${field('P0003')}<p class="hint">Tipp: Das Typenschild des Motors (im 3D-Modell am Motor) liefert die Werte für den nächsten Schritt.</p></div>`));
    if (st === 1) {
      box.append(h(`<div><div class="cols2">${SETUP_MOTOR.filter((x) => x !== 'P0100' && x !== 'P1900').map(field).join('')}</div>${field('P1900')}<div class="calc" data-calc></div></div>`));
    }
    if (st === 2) box.append(h(`<div class="macros">${Object.entries(CONN_MACROS).map(([k, v]) => `<label class="macro ${+k === D.Cn ? 'sel' : ''}"><input type="radio" name="cn" value="${k}" ${+k === D.Cn ? 'checked' : ''}><b>Cn${String(k).padStart(3, '0')}</b><span>${esc(v.name)}</span><small>${Object.entries(v.set).map(([a, b]) => `${a}=${b}`).join(', ') || '–'}</small></label>`).join('')}</div>`));
    if (st === 3) box.append(h(`<div class="macros">${Object.entries(APP_MACROS).map(([k, v]) => `<label class="macro ${+k === D.AP ? 'sel' : ''}"><input type="radio" name="ap" value="${k}" ${+k === D.AP ? 'checked' : ''}><b>AP${String(k).padStart(3, '0')}</b><span>${esc(v.name)}</span><small>${Object.entries(v.set).map(([a, b]) => `${a}=${b}`).join(', ') || '–'}</small></label>`).join('')}</div>`));
    if (st === 4) box.append(h(`<div><div class="cols2">${['P1080', 'P1082', 'P1120', 'P1121', 'P1130', 'P1058'].map(field).join('')}</div><canvas class="rampPrev" width="640" height="200"></canvas><p class="muted">Vorschau: Hochlauf 0 → P1082 und Rücklauf mit den eingestellten Zeiten (inkl. Verrundung P1130).</p></div>`));
    if (st === 5) {
      const ch = this.wizChanges();
      box.append(h(`<div><h3>Änderungen gegenüber dem Gerät</h3>${ch.length ? `<table class="tbl"><tr><th>Parameter</th><th>Name</th><th>Gerät</th><th>Neu</th></tr>${ch.map(([k, a, b]) => `<tr><td>${k}</td><td>${esc(PARAM_BY_ID[k].name)}</td><td>${fmt(a, PARAM_BY_ID[k])}</td><td><b>${fmt(b, PARAM_BY_ID[k])}</b></td></tr>`).join('')}</table>` : '<p>Keine Änderungen.</p>'}
      <p class="muted">Reihenfolge beim Übernehmen: P0010 = 1 → Motordaten → Makros → übrige Werte → P3900 = 3 (Motordaten berechnen, P0010 = 0).</p>
      <button class="primary" data-apply>Übernehmen ins Gerät</button></div>`));
      box.querySelector('[data-apply]').onclick = () => this.wizApply();
    }
    // Eingaben binden
    box.querySelectorAll('[data-w]').forEach((el) => (el.onchange = () => { D[el.dataset.w] = Number(el.value); if (el.dataset.w === 'P0100') { const hz = D.P0100 === 0 ? 50 : 60; D.P0310 = hz; D.P1082 = hz; } this.wizCalc(box); }));
    box.querySelectorAll('input[name=cn]').forEach((el) => (el.onchange = () => { D.Cn = +el.value; this.show('wizard'); }));
    box.querySelectorAll('input[name=ap]').forEach((el) => (el.onchange = () => { D.AP = +el.value; this.show('wizard'); }));
    const nav = h(`<div class="wiznav"><button data-prev ${st === 0 ? 'disabled' : ''}>◀ Zurück</button><button data-reset>Aus Gerät neu laden</button><button data-next class="primary" ${st === steps.length - 1 ? 'disabled' : ''}>Weiter ▶</button></div>`);
    nav.querySelector('[data-prev]').onclick = () => { this.wiz.step--; this.show('wizard'); };
    nav.querySelector('[data-next]').onclick = () => { this.wiz.step++; this.show('wizard'); };
    nav.querySelector('[data-reset]').onclick = () => { this.wiz.data = null; this.show('wizard'); };
    m.append(nav);
    this.wizCalc(box);
  }

  wizCalc(box) {
    const D = this.wiz.data;
    const calc = box.querySelector('[data-calc]');
    if (calc) {
      const p = Math.max(1, Math.round((60 * D.P0310) / Math.max(1, D.P0311) - 0.25));
      const ns = (60 * D.P0310) / p;
      const slip = ((ns - D.P0311) / ns) * 100;
      const Mn = (D.P0307 * 1000) / ((D.P0311 * 2 * Math.PI) / 60);
      const Pel = Math.sqrt(3) * D.P0304 * D.P0305 * D.P0308 / 1000;
      const eta = (D.P0307 / Pel) * 100;
      const warn = [];
      if (slip <= 0 || slip > 15) warn.push('Nenndrehzahl passt nicht zur Nennfrequenz (Schlupf unplausibel).');
      if (Math.abs(eta - D.P0309) > 8) warn.push(`Wirkungsgrad aus U·I·cos φ (${nf(eta, 1)} %) weicht von P0309 ab – Typenschild prüfen (Stern/Dreieck?).`);
      if (D.P0305 > 2.6) warn.push('Motorstrom größer als 2 × Umrichter-Bemessungsstrom (1,3 A): Motor zu groß.');
      calc.innerHTML = `<h4>Berechnet (wie nach P3900)</h4><table class="kv"><tr><td>Polpaarzahl</td><td>${p} (${2 * p}-polig)</td></tr><tr><td>Synchrondrehzahl</td><td>${nf(ns, 0)} 1/min</td></tr><tr><td>Nennschlupf</td><td>${nf(slip, 1)} %</td></tr><tr><td>Nennmoment</td><td>${nf(Mn, 2)} Nm</td></tr><tr><td>Elektr. Leistung √3·U·I·cos φ</td><td>${nf(Pel, 3)} kW</td></tr></table>${warn.map((w) => `<p class="warn">⚠ ${esc(w)}</p>`).join('')}`;
    }
    const cv = box.querySelector('.rampPrev');
    if (cv) this.drawRampPreview(cv, D);
  }

  drawRampPreview(cv, D) {
    const g = cv.getContext('2d'), W = cv.width, H = cv.height;
    g.clearRect(0, 0, W, H);
    const fmax = Math.max(1, D.P1082), tr = D.P1130;
    const aU = D.P1120 > 0 ? fmax / D.P1120 : 1e4, aD = D.P1121 > 0 ? fmax / D.P1121 : 1e4;
    const sim = (a0, tgt, f0, T) => { const pts = []; let f = f0, a = 0; const dt = 0.01; for (let t = 0; t < T; t += dt) { const err = tgt - f; if (tr <= 0) a = Math.max(-a0, Math.min(a0, err / dt)); else { const j = a0 / tr; const br = (a * Math.abs(a)) / (2 * j); const ad = Math.abs(err) < 1e-4 ? 0 : Math.sign(err - br) * a0; a += Math.max(-j * dt, Math.min(j * dt, ad - a)); } f += a * dt; pts.push(f); } return pts; };
    const tUp = (D.P1120 + tr) * 1.15 + 0.5, tDn = (D.P1121 + tr) * 1.15 + 0.5;
    const pts = [...sim(aU, fmax, 0, tUp), ...sim(aD, 0, fmax, tDn)];
    const T = pts.length * 0.01;
    g.strokeStyle = '#ccd3da'; g.lineWidth = 1; g.font = '12px sans-serif'; g.fillStyle = '#667';
    for (let i = 0; i <= 4; i++) { const y = H - 20 - (i / 4) * (H - 40); g.beginPath(); g.moveTo(40, y); g.lineTo(W - 10, y); g.stroke(); g.fillText(nf((fmax * i) / 4, 0), 6, y + 4); }
    g.fillText(`t = ${nf(T, 1)} s`, W - 80, H - 4);
    const yMin = H - 20 - (D.P1080 / fmax) * (H - 40);
    g.strokeStyle = '#e5a50a'; g.setLineDash([4, 4]); g.beginPath(); g.moveTo(40, yMin); g.lineTo(W - 10, yMin); g.stroke(); g.setLineDash([]);
    g.strokeStyle = '#1f6feb'; g.lineWidth = 2.5; g.beginPath();
    pts.forEach((f, i) => { const x = 40 + (i / pts.length) * (W - 50); const y = H - 20 - (f / fmax) * (H - 40); i ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke();
  }

  wizChanges() {
    const D = this.wiz.data;
    const out = [];
    for (const p of PARAMS) if (!p.ro && D[p.id] !== this.d.p[p.id]) out.push([p.id, this.d.p[p.id], D[p.id]]);
    return out;
  }

  wizApply() {
    const d = this.d, D = this.wiz.data;
    if (d.running) { this.toast('Der Antrieb läuft – bitte erst stoppen.', 'err'); return; }
    const errs = [];
    const go = (id, v) => { const e = d.set(id, v); if (e) errs.push(e); };
    go('P0010', 1);
    for (const id of SETUP_MOTOR) if (D[id] !== d.p[id]) go(id, D[id]);
    if (D.Cn) d.applyMacro('Cn', D.Cn);
    if (D.AP) d.applyMacro('AP', D.AP);
    for (const p of PARAMS) if (!p.ro && !p.offline && !['P0010', 'P3900', 'P0970'].includes(p.id) && D[p.id] !== d.p[p.id]) {
      // Makro-Werte nicht durch alte Assistentenwerte überschreiben
      const fromMacro = (CONN_MACROS[D.Cn]?.set[p.id] !== undefined) || (APP_MACROS[D.AP]?.set[p.id] !== undefined);
      if (!fromMacro) go(p.id, D[p.id]);
    }
    go('P3900', 3);
    this.wiz.data = null; this.wiz.step = 0;
    if (errs.length) this.toast('Teilweise übernommen: ' + errs.join('; '), 'warn'); else this.toast('Schnellinbetriebnahme übernommen.', 'ok');
    this.show('params');
  }

  // ------------------------------------------------------------------ Parameter
  page_params() {
    const m = this.main;
    m.append(h(`<h2>Parameter</h2>`));
    const bar = h(`<div class="toolbar">
      <input type="search" placeholder="Suchen (Nummer oder Text) …" value="${esc(this.paramFilter)}" data-f>
      <label><input type="checkbox" data-ch ${this.onlyChanged ? 'checked' : ''}> nur geänderte</label>
      <label>Zugriffsstufe P0003 <select data-lvl>${[1, 2, 3].map((l) => `<option ${this.d.p.P0003 === l ? 'selected' : ''} value="${l}">${l} ${PARAM_BY_ID.P0003.enum[l]}</option>`).join('')}</select></label>
      <span class="muted" data-pinfo></span></div>`);
    m.append(bar);
    const wrap = h('<div class="ptree"></div>');
    const tree = h('<div class="tree"></div>');
    const tbl = h('<div class="ptable"></div>');
    wrap.append(tree, tbl); m.append(wrap);
    const lvl = this.d.p.P0003;
    for (const [g, name] of Object.entries(GROUPS)) {
      const n = PARAMS.filter((p) => p.group === g && p.level <= lvl).length;
      const b = h(`<button class="${g === this.paramGroup && !this.paramFilter ? 'active' : ''}">${esc(name)} <small>${n}</small></button>`);
      b.onclick = () => { this.paramGroup = g; this.paramFilter = ''; this.show('params'); };
      tree.append(b);
    }
    bar.querySelector('[data-f]').oninput = (e) => { this.paramFilter = e.target.value; this.renderParamTable(tbl); };
    bar.querySelector('[data-ch]').onchange = (e) => { this.onlyChanged = e.target.checked; this.renderParamTable(tbl); };
    bar.querySelector('[data-lvl]').onchange = (e) => { this.d.set('P0003', +e.target.value); this.show('params'); };
    this.renderParamTable(tbl);
  }

  renderParamTable(tbl) {
    const lvl = this.d.p.P0003;
    const f = this.paramFilter.trim().toLowerCase();
    const defs = Object.fromEntries(PARAMS.map((p) => [p.id, p.def]));
    let list = PARAMS.filter((p) => p.level <= lvl);
    if (f) list = list.filter((p) => (p.id + ' ' + p.name + ' ' + p.desc).toLowerCase().includes(f));
    else list = list.filter((p) => p.group === this.paramGroup);
    if (this.onlyChanged) list = PARAMS.filter((p) => !p.ro && this.d.p[p.id] !== defs[p.id]);
    tbl.innerHTML = '';
    const t = h(`<table class="tbl params"><thead><tr><th>Nr.</th><th>Name</th><th>Wert</th><th></th></tr></thead><tbody></tbody></table>`);
    const tb = t.querySelector('tbody');
    for (const p of list) {
      const tr = h(`<tr data-pid="${p.id}" class="${p.ro ? 'ro' : ''}"><td><b>${p.id}</b>${p.offline ? ' <span class="tag" title="nur bei P0010 = 1 und im Stillstand änderbar">C</span>' : ''}</td><td>${esc(p.name)}<div class="desc">${esc(p.desc)}</div></td><td><div class="v"></div><div class="range">${p.ro ? 'nur lesbar' : p.enum ? `Werkseinst. ${p.def}` : `${p.min} … ${p.max} · Werkseinst. ${fmt(p.def, p)}`}</div></td><td class="chg"></td></tr>`);
      const cell = tr.querySelector('.v');
      const unit = p.unit && p.unit !== 'hex' ? `<i class="u">${p.unit}</i>` : '';
      if (p.ro) cell.innerHTML = `<b data-r="${p.id}"></b> ${unit}`;
      else if (p.enum) {
        const sel = h(`<select>${Object.entries(p.enum).map(([k, v]) => `<option value="${k}">${k}: ${esc(v)}</option>`).join('')}</select>`);
        sel.value = String(this.d.p[p.id]);
        sel.onchange = () => this.writeParam(p.id, sel.value, sel);
        cell.append(sel);
      } else {
        const inp = h(`<input type="number" step="any" value="${this.d.p[p.id]}">`);
        inp.onchange = () => this.writeParam(p.id, inp.value, inp);
        inp.onkeydown = (e) => { if (e.key === 'Enter') inp.blur(); };
        cell.append(inp);
        if (unit) cell.insertAdjacentHTML('beforeend', ' ' + unit);
      }
      tb.append(tr);
    }
    tbl.append(t);
    if (!list.length) tbl.append(h('<p class="muted">Keine Parameter in dieser Auswahl (Zugriffsstufe P0003 erhöhen?).</p>'));
  }

  writeParam(id, v, el) {
    const err = this.d.set(id, v);
    if (err) { this.toast(err, 'err'); el.value = this.d.p[id]; el.classList.add('bad'); setTimeout(() => el.classList.remove('bad'), 1200); }
    else { el.classList.add('okflash'); setTimeout(() => el.classList.remove('okflash'), 600); }
  }

  // ------------------------------------------------------------------ Bedienen & Klemmen
  page_control() {
    const d = this.d, m = this.main;
    m.append(h(`<h2>Bedienen & Klemmen</h2>`));
    const fnName = (v) => PARAM_BY_ID.P0701.enum[v] ?? String(v);
    m.append(h(`<div class="grid2">
      <section class="box"><h3>Steuertafel der Software</h3>
        <p class="muted">Mit der Steuerhoheit steuert die Software den Antrieb unabhängig von P0700/P1000 (wie die Steuertafel eines Inbetriebnahme-Tools). AUS am Gerät wirkt immer.</p>
        <label class="switch big"><input type="checkbox" data-pc ${d.s.pc.active ? 'checked' : ''}><span></span> Steuerhoheit übernehmen</label>
        <div class="ctl" data-pcbox>
          <div class="sp"><label>Sollwert <b data-live="pcsp"></b> Hz</label><input type="range" min="-60" max="60" step="0.1" value="${d.s.pc.setpoint}" data-pcsp></div>
          <div class="btns"><button class="go" data-pcon>▶ EIN</button><button class="stop" data-pcoff>■ AUS1</button><button data-pcjog>JOG (gedrückt halten)</button><label><input type="checkbox" data-pcrev ${d.s.pc.rev ? 'checked' : ''}> Reversieren</label></div>
        </div>
      </section>
      <section class="box"><h3>Klemmenleiste (simuliert)</h3>
        <p class="muted">Wirksam bei P0700 = 2 (Befehle) bzw. P1000 = 2/3 (Sollwert), z. B. nach Makro Cn002/Cn003.</p>
        <div class="dis">${[0, 1, 2, 3].map((k) => `<label class="switch"><input type="checkbox" data-di="${k}" ${d.s.di[k] ? 'checked' : ''}><span></span> DI${k + 1} <small data-difn="${k}">${esc(fnName(d.p['P070' + (k + 1)]))}</small></label>`).join('')}</div>
        <div class="sp"><label>AI1 Analogsollwert <b data-live="ai"></b> V → <b data-live="aiHz"></b> Hz</label><input type="range" min="0" max="10" step="0.05" value="${d.s.ai1}" data-ai></div>
        <div class="outs"><span>Relais DO1 (<span data-live="dofn"></span>): <b data-live="do1"></b></span><span>AO1 (0–10 V ≙ 0–P1082): <b data-live="ao"></b> V</span></div>
      </section>
      <section class="box"><h3>Feldbus-Telegramm (P0700 = 5 / P1000 = 5)</h3>
        <p class="muted">Steuerwort STW1 und Hauptsollwert HSW wie bei einer zyklischen Feldbus-Schnittstelle. Typische Folge: 047E (bereit) → 047F (EIN). HSW 4000 hex = 100 % von P2000.</p>
        <div class="stw">${[[0, 'EIN/AUS1'], [1, 'kein AUS2'], [2, 'kein AUS3'], [3, 'Impulsfreigabe'], [7, 'Quittieren'], [8, 'JOG'], [10, 'Führung v. AG'], [11, 'Reversieren']].map(([b, n]) => `<label><input type="checkbox" data-stw="${b}"> ${b}: ${n}</label>`).join('')}</div>
        <div class="row"><label>STW1 <code data-live="stw"></code></label> <button data-stwp="047E">047E</button><button data-stwp="047F">047F</button><button data-stwp="04FE">04FE (Quitt.)</button></div>
        <div class="sp"><label>HSW <code data-live="hsw"></code> = <b data-live="hswHz"></b> Hz</label><input type="range" min="-16384" max="16384" step="64" value="${d.s.fb.hsw << 16 >> 16}" data-hsw></div>
        <div class="row"><label>Zustandswort ZSW1 (r0052) <code data-live="zsw"></code></label></div>
      </section>
      <section class="box"><h3>Last am ${this.t.label} & Netz</h3>
        <div class="sp"><label>Lastmoment <b data-live="ld"></b> % vom Nennmoment</label><input type="range" min="0" max="160" step="1" value="${d.s.load.torquePct}" data-load="torquePct"></div>
        <div class="sp"><label>Losbrechmoment zusätzlich <b data-live="lb"></b> %</label><input type="range" min="0" max="150" step="1" value="${d.s.load.breakawayPct}" data-load="breakawayPct"></div>
        <div class="sp"><label>Schwungmasse Last <b data-live="lj"></b> × Motorträgheit</label><input type="range" min="0" max="60" step="1" value="${d.s.load.inertia}" data-load="inertia"></div>
        <label class="switch"><input type="checkbox" data-mains ${d.s.mains ? 'checked' : ''}><span></span> Netzspannung ein</label>
        <p class="muted">Versuche: Rücklaufzeit 0,5 s bei Schwungmasse 40 mit P1240 = 0 → F2; Hochlaufzeit 0 s → F1; Lastmoment 140 % bei Eigenbelüftung → A511/F11.</p>
      </section>
    </div>`));
    const q = (s) => m.querySelector(s);
    q('[data-pc]').onchange = (e) => d.patch('pc', { active: e.target.checked });
    q('[data-pcsp]').oninput = (e) => d.patch('pc', { setpoint: +e.target.value });
    q('[data-pcon]').onclick = () => (d.s.pc.active ? d.patch('pc', { on: true }) : this.toast('Erst Steuerhoheit übernehmen.', 'warn'));
    q('[data-pcoff]').onclick = () => d.patch('pc', { on: false });
    const jog = q('[data-pcjog]');
    jog.onpointerdown = () => d.s.pc.active && d.patch('pc', { jog: true });
    jog.onpointerup = jog.onpointerleave = () => d.s.pc.jog && d.patch('pc', { jog: false });
    q('[data-pcrev]').onchange = (e) => d.patch('pc', { rev: e.target.checked });
    m.querySelectorAll('[data-di]').forEach((el) => (el.onchange = () => { const di = [...d.s.di]; di[+el.dataset.di] = el.checked; d.patch('di', di); }));
    q('[data-ai]').oninput = (e) => d.patch('ai1', +e.target.value);
    m.querySelectorAll('[data-stw]').forEach((el) => (el.onchange = () => { let w = d.s.fb.stw; const b = 1 << +el.dataset.stw; w = el.checked ? w | b : w & ~b; d.patch('fb', { stw: w }); }));
    m.querySelectorAll('[data-stwp]').forEach((el) => (el.onclick = () => d.patch('fb', { stw: parseInt(el.dataset.stwp, 16) })));
    q('[data-hsw]').oninput = (e) => d.patch('fb', { hsw: (+e.target.value) & 0xffff });
    m.querySelectorAll('[data-load]').forEach((el) => (el.oninput = () => d.patch('load', { [el.dataset.load]: +el.value })));
    q('[data-mains]').onchange = (e) => d.patch('mains', e.target.checked);
  }

  // ------------------------------------------------------------------ Trend
  page_trend() {
    const m = this.main;
    m.append(h(`<h2>Trend</h2>`));
    const ch = this.trend.channels;
    const bar = h(`<div class="toolbar">${ch.map((c, i) => `<label style="color:${c.color}"><input type="checkbox" data-tc="${i}" ${c.on ? 'checked' : ''}> ${c.name}</label>`).join('')}
      <label>Zeitfenster <select data-tw>${[10, 30, 60, 120].map((s) => `<option ${this.trend.window === s ? 'selected' : ''}>${s}</option>`).join('')}</select> s</label>
      <button data-tp>${this.trend.paused ? 'Weiter' : 'Anhalten'}</button><button data-tcsv>CSV exportieren</button></div>`);
    m.append(bar);
    const cv = h('<canvas class="trend"></canvas>');
    m.append(cv);
    m.append(h(`<p class="muted">Aufzeichnung 20 Werte/s. Jede Kurve ist auf ihren eigenen Bereich skaliert (Achsen links/rechts in Kurvenfarbe).</p>`));
    this.trendCanvas = cv;
    bar.querySelectorAll('[data-tc]').forEach((el) => (el.onchange = () => (ch[+el.dataset.tc].on = el.checked)));
    bar.querySelector('[data-tw]').onchange = (e) => (this.trend.window = +e.target.value);
    bar.querySelector('[data-tp]').onclick = (e) => { this.trend.paused = !this.trend.paused; e.target.textContent = this.trend.paused ? 'Weiter' : 'Anhalten'; };
    bar.querySelector('[data-tcsv]').onclick = () => download('trend.csv', this.trend.csv(), 'text/csv');
  }

  // ------------------------------------------------------------------ Diagnose
  page_diag() {
    const m = this.main;
    m.append(h(`<h2>Diagnose</h2>`));
    m.append(h(`<div class="grid2">
      <section class="box"><h3>Aktive Meldungen</h3><div data-live="msgsLong" class="msgs"></div></section>
      <section class="box"><h3>Zustandswort r0052</h3><div data-live="zswBits"></div></section>
      <section class="box"><h3>Störspeicher</h3><div data-live="hist"></div></section>
      <section class="box"><h3>Ereignisprotokoll</h3><div data-live="eventsLong" class="events long"></div></section>
    </div>`));
  }

  // ------------------------------------------------------------------ Förderband / Kompressor (FCU)
  page_fcu() {
    const m = this.main, d = this.d, t = this.t;
    const hr = (a, b) => (b === undefined ? `${t.hold + a}` : `${t.hold + a} / ${t.hold + b}`);
    const hs = (a, b) => `${t.hold + a}…${t.hold + b}`;
    const ir = (a, b) => (b === undefined ? `${t.input + a}` : `${t.input + a} / ${t.input + b}`);
    const is = (a, b) => `${t.input + a}…${t.input + b}`;
    const block = t.hold === t.input ? `Block ${t.hold}…${t.hold + 99}` : `Holding ab ${t.hold}, Input ab ${t.input}`;
    m.append(h(`<h2>${t.label}: der FU-20 stellt den ${t.motor}</h2>`));
    m.append(h(`<div class="grid2">
      <section class="box"><h3>Abbildung Umrichter → ${t.label}</h3>
        <p class="muted">Der FU-20 rechnet in der FCU-Firmware. Der reale ${t.motor} hängt an einem MOSFET (${t.channel}, 1 kHz), sein Tastgrad ist das Holding-Register <b>${t.pwmReg} „${t.pwmName}“</b>. Ist die Kopplung ein, setzt der FU-20 es in jedem Zyklus (50 ms) aus seiner Drehzahl: Rampen, Grenzen und Störungen wirken am echten Motor.</p>
        <label class="switch big"><input type="checkbox" data-band ${d.enable ? 'checked' : ''}><span></span> FU-20 stellt den ${t.motor} (${t.field}Enable)</label>
        <label class="fld"><span>Tastgrad bei Nenndrehzahl P0311 (${t.field}PwmAtRated)</span><div class="inp"><input type="number" data-pwmrated value="${d.pwmAtRated}" min="0" max="1000"><i>‰</i></div></label>
        <p class="muted">Rückwärts kann die MOSFET-Stufe nicht: negative Drehzahl ergibt 0 ‰ (P1110 = 1 setzen, z. B. mit Anwendungsmakro ${t.id === 'compressor' ? 'AP010' : 'AP030'}).</p>
        <canvas class="map" width="560" height="180"></canvas>
        <table class="kv"><tr><td>${t.pwmName} jetzt</td><td><b data-live="pwm"></b> ‰</td></tr></table>
      </section>
      <section class="box"><h3>Registerabbild (${block})</h3>
        <p class="muted">Wie ein realer Umrichter am Feldbus: Jede SPS, Modbus TCP, OPC UA oder diese Seite liest und schreibt dieselben Register. Die Firmware prüft jeden Parameter und schreibt bei einem unzulässigen Wert den gültigen zurück.</p>
        <table class="tbl"><tr><th>Holding</th><th>Inhalt</th></tr>
          <tr><td>${hr(0)}</td><td>Kopplung an ${t.pwmName} (Enable)</td></tr>
          <tr><td>${hr(1, 2)}</td><td>Steuerwort STW1 / Hauptsollwert HSW (4000 hex = P2000)</td></tr>
          <tr><td>${hr(3)}</td><td>Bedienfeld-Taste (Antwort 0 / −1)</td></tr>
          <tr><td>${hr(4, 5)}</td><td>Klemmen DI1…DI4 / AI1 (0,01 V)</td></tr>
          <tr><td>${hs(6, 9)}</td><td>Last, Netz, Tastgrad bei Nenndrehzahl</td></tr>
          <tr><td>${hs(10, 52)}</td><td>Parameter P0003…P0731 (skaliert, z. B. P1120 in 0,01 s)</td></tr>
          <tr><td>${hr(60, 61)}</td><td>Makro Cn / AP anwenden</td></tr>
        </table>
        <table class="tbl"><tr><th>Input</th><th>Inhalt</th></tr>
          <tr><td>${ir(0, 1)}</td><td>Zustandswort ZSW1 / Hauptistwert HIW</td></tr>
          <tr><td>${is(2, 6)}</td><td>Zustand, Störung, Warnung, Warnbits, r0947</td></tr>
          <tr><td>${is(7, 16)}</td><td>r0020…r0034, Identifikation</td></tr>
          <tr><td>${ir(17, 18)}</td><td>abgelehnter Parameterzugriff: Grund / Nummer</td></tr>
        </table>
      </section>
    </div>`));
    m.querySelector('[data-band]').onchange = (e) => d.setConveyor(e.target.checked, undefined);
    m.querySelector('[data-pwmrated]').onchange = (e) => { d.setConveyor(undefined, +e.target.value); this.drawMap(m.querySelector('canvas.map'), +e.target.value); };
    this.drawMap(m.querySelector('canvas.map'), d.pwmAtRated);
  }

  drawMap(cv, atRated) {
    if (!cv) return;
    const g = cv.getContext('2d'), W = cv.width, H = cv.height;
    g.clearRect(0, 0, W, H);
    g.font = '12px sans-serif'; g.fillStyle = '#667'; g.strokeStyle = '#ccd3da';
    for (let i = 0; i <= 4; i++) { const y = H - 20 - (i / 4) * (H - 35); g.beginPath(); g.moveTo(40, y); g.lineTo(W - 10, y); g.stroke(); g.fillText(i * 250, 4, y + 4); }
    g.fillText('0', 40, H - 4); g.fillText('100 % (Nenndrehzahl)', W - 140, H - 4);
    g.strokeStyle = '#1f6feb'; g.lineWidth = 2.5; g.beginPath();
    for (let i = 0; i <= 100; i++) { const x = 40 + (i / 100) * (W - 50); const duty = Math.min(1000, (i / 100) * atRated); const y = H - 20 - (duty / 1000) * (H - 35); i ? g.lineTo(x, y) : g.moveTo(x, y); }
    g.stroke();
  }

  // ------------------------------------------------------------------ Sichern
  page_backup() {
    const m = this.main;
    m.append(h(`<h2>Sichern & Wiederherstellen</h2>`));
    m.append(h(`<div class="grid2">
      <section class="box"><h3>Parametersatz</h3>
        <p class="muted">Als JSON-Datei speichern bzw. laden (z. B. Musterlösung einer Übung).</p>
        <div class="row"><button class="primary" data-exp>Herunterladen</button><label class="filebtn">Datei laden … <input type="file" accept=".json" data-imp hidden></label></div>
      </section>
      <section class="box"><h3>Werkseinstellung</h3>
        <p class="muted">Wie am Gerät: P0010 = 30, dann P0970 = 1.</p>
        <button class="stop" data-fac>Werkseinstellung laden</button>
      </section>
    </div>`));
    m.querySelector('[data-exp]').onclick = () => download(this.t.id === 'compressor' ? 'fu20-kompressor-parameter.json' : 'fu20-parameter.json', this.d.exportParams(), 'application/json');
    m.querySelector('[data-imp]').onchange = async (e) => { const f = e.target.files[0]; if (!f) return; try { this.d.importParams(await f.text()); this.toast('Parametersatz geladen.', 'ok'); } catch (err) { this.toast('Datei ungültig: ' + err.message, 'err'); } };
    m.querySelector('[data-fac]').onclick = () => {
      if (this.d.running) { this.toast('Antrieb läuft.', 'err'); return; }
      if (!confirm('Alle Parameter auf Werkseinstellung zurücksetzen?')) return;
      this.d.set('P0010', 30); this.d.set('P0970', 1); this.toast('Werkseinstellung geladen.', 'ok');
    };
  }

  // ------------------------------------------------------------------ Live-Aktualisierung
  tick(force) {
    const d = this.d, s = d.s, p = d.p;
    const set = (k, v, html = false) => this.root.querySelectorAll(`[data-live="${k}"]`).forEach((el) => { if (html) { if (el._h !== v) { el.innerHTML = v; el._h = v; } } else if (el.textContent !== String(v)) el.textContent = v; });
    const bar = (k, rel) => this.root.querySelectorAll(`[data-bar="${k}"]`).forEach((el) => (el.style.width = Math.max(0, Math.min(100, rel * 100)) + '%'));
    const st = d.stateText();
    const pill = this.root.querySelector('[data-live=state]');
    pill.textContent = st;
    pill.className = 'pill ' + (s.fault ? 'err' : s.warnings.size ? 'warn' : s.pulses ? 'run' : '');
    set('f', nf(s.fRamp)); set('i', nf(s.current)); set('src', d.sourceText());
    const n = d.read('r0022');
    if (this.page === 'home') {
      set('n', nf(n, 0)); set('u', nf(s.voltage, 0)); set('vdc', nf(s.vdc, 0)); set('t', nf(s.torque)); set('pw', nf(s.power, 3)); set('i2t', nf(s.i2t, 0));
      bar('f', Math.abs(s.fRamp) / p.P1082); bar('n', Math.abs(n) / (p.P0311 * 1.1)); bar('i', s.current / (2 * p.P0305)); bar('u', s.voltage / p.P0304); bar('vdc', s.vdc / 820); bar('t', Math.abs(s.torque) / (2.5 * d.ratedTorque())); bar('pw', Math.abs(s.power) / p.P0307); bar('i2t', s.i2t / 110);
      set('state2', st); set('mode', { AUTO: 'AUTO (Befehle nach P0700)', HAND: 'HAND (Bedienfeld)', JOG: 'JOG (Tippen am Bedienfeld)' }[s.mode]);
      set('srcLong', `${d.sourceText()} (P0700 = ${p.P0700})`);
      set('spsrc', `${{ MOP: 'Motorpotentiometer P1040', AI1: 'Analogeingang AI1', FF: 'Festfrequenzen', FB: 'Feldbus-HSW', PC: 'Software-Steuertafel', JOG: 'JOG-Frequenz P1058' }[d.setpointSource()]} (P1000 = ${p.P1000})`);
      set('fset', nf(s.fSet)); set('limits', `${nf(p.P1080)} … ${nf(p.P1082)} Hz`); set('ramps', `${nf(p.P1120)} s / ${nf(p.P1121)} s, Verrundung ${nf(p.P1130)} s`);
      set('msgs', this.msgsHtml(false), true);
      set('events', d.events.slice(0, 6).map((e) => `<div class="${e.level}"><time>${e.t.toLocaleTimeString('de-DE')}</time> ${esc(e.text)}</div>`).join(''), true);
    }
    set('pwm', this.fcu.duty);
    set('conn', this.d.online ? 'FU-20 in der FCU · online' : 'FU-20 in der FCU · keine Verbindung');
    if (this.page === 'params') {
      this.root.querySelectorAll('[data-r]').forEach((el) => { const id = el.dataset.r; el.textContent = fmt(d.read(id), PARAM_BY_ID[id]); });
      this.root.querySelectorAll('tr[data-pid]').forEach((tr) => {
        const id = tr.dataset.pid, pd = PARAM_BY_ID[id];
        if (pd.ro) return;
        const el = tr.querySelector('input,select');
        if (el && document.activeElement !== el && String(el.value) !== String(p[id])) el.value = p[id];
        tr.querySelector('.chg').textContent = p[id] !== pd.def ? '●' : '';
        tr.querySelector('.chg').title = p[id] !== pd.def ? 'von Werkseinstellung abweichend' : '';
      });
      const info = this.root.querySelector('[data-pinfo]');
      if (info) info.textContent = p.P0010 === 1 ? 'P0010 = 1: Schnellinbetriebnahme aktiv – Motordaten änderbar, Start gesperrt' : 'Mit „C“ markierte Parameter: nur bei P0010 = 1 änderbar';
    }
    if (this.page === 'control') {
      set('pcsp', nf(s.pc.setpoint, 1)); set('ai', nf(s.ai1, 2)); set('aiHz', nf((s.ai1 / 10) * p.P1082, 1));
      const relay = { 0: false, 1: s.pulses, 2: !!s.fault, 3: s.warnings.size > 0 }[p.P0731];
      set('dofn', PARAM_BY_ID.P0731.enum[p.P0731]); set('do1', relay ? 'geschlossen' : 'offen'); set('ao', nf((Math.abs(s.fRamp) / p.P1082) * 10, 2));
      set('stw', s.fb.stw.toString(16).toUpperCase().padStart(4, '0'));
      set('hsw', (s.fb.hsw & 0xffff).toString(16).toUpperCase().padStart(4, '0')); set('hswHz', nf(((s.fb.hsw << 16 >> 16) / 0x4000) * p.P2000, 2));
      set('zsw', d.statusWord().toString(16).toUpperCase().padStart(4, '0'));
      set('ld', s.load.torquePct); set('lb', s.load.breakawayPct); set('lj', s.load.inertia);
      this.root.querySelectorAll('[data-stw]').forEach((el) => { const on = !!(s.fb.stw & (1 << +el.dataset.stw)); if (el.checked !== on) el.checked = on; });
      const pcEl = this.root.querySelector('[data-pc]'); if (pcEl && pcEl.checked !== s.pc.active) pcEl.checked = s.pc.active;
      this.root.querySelector('[data-pcbox]')?.classList.toggle('disabled', !s.pc.active);
      [0, 1, 2, 3].forEach((k) => { const el = this.root.querySelector(`[data-difn="${k}"]`); if (el) el.textContent = PARAM_BY_ID.P0701.enum[p['P070' + (k + 1)]] ?? ''; const cb = this.root.querySelector(`[data-di="${k}"]`); if (cb && cb.checked !== s.di[k]) cb.checked = s.di[k]; });
    }
    if (this.page === 'trend' && this.trendCanvas) this.trend.draw(this.trendCanvas);
    if (this.page === 'diag') {
      set('msgsLong', this.msgsHtml(true), true);
      const w = d.statusWord();
      const names = ['Einschaltbereit', 'Betriebsbereit', 'Betrieb freigegeben', 'Störung wirksam', 'AUS2 nicht aktiv', 'AUS3 nicht aktiv', 'Einschaltsperre', 'Warnung wirksam', 'Soll-/Istabweichung im Toleranzband', 'Führung gefordert (Feldbus)', 'Maximalfrequenz erreicht', 'Warnung Stromgrenze', '–', '–', 'Motor dreht rechts', '–'];
      set('zswBits', `<table class="tbl bits">${names.map((n, b) => (n === '–' ? '' : `<tr><td>Bit ${b}</td><td>${n}</td><td class="${w & (1 << b) ? 'on' : ''}">${w & (1 << b) ? '1' : '0'}</td></tr>`)).join('')}</table>`, true);
      set('hist', s.faultHist.length ? `<table class="tbl"><tr><th>Zeit</th><th>Störung</th><th>f</th><th>I</th><th>Vdc</th></tr>${s.faultHist.map((x) => `<tr><td>${x.t.toLocaleTimeString('de-DE')}</td><td>F${x.code} ${esc(FAULTS[x.code]?.text ?? '')}</td><td>${nf(x.f, 1)} Hz</td><td>${nf(x.i, 2)} A</td><td>${nf(x.vdc, 0)} V</td></tr>`).join('')}</table>` : '<p class="muted">Keine Störungen gespeichert.</p>', true);
      set('eventsLong', d.events.map((e) => `<div class="${e.level}"><time>${e.t.toLocaleTimeString('de-DE')}</time> ${esc(e.text)}</div>`).join(''), true);
    }
    if (this.page === 'fcu') {
      const el = this.root.querySelector('[data-band]'); if (el && el.checked !== !!this.d.enable) el.checked = !!this.d.enable;
    }
  }

  msgsHtml(long) {
    const s = this.d.s;
    const out = [];
    if (s.fault) { const f = FAULTS[s.fault] || {}; out.push(`<div class="msg err"><b>F${s.fault} ${esc(f.text ?? '')}</b>${long ? `<p>Ursache: ${esc(f.cause ?? '')}</p><p>Abhilfe: ${esc(f.fix ?? '')}</p>` : ''}</div>`); }
    for (const w of s.warnings) { const x = WARNINGS[w] || {}; out.push(`<div class="msg warn"><b>A${w} ${esc(x.text ?? '')}</b>${long ? `<p>${esc(x.cause ?? '')}</p><p>${esc(x.fix ?? '')}</p>` : ''}</div>`); }
    if (this.d.p.P0010 !== 0) out.push(`<div class="msg warn"><b>P0010 = ${this.d.p.P0010}</b>${long ? '<p>Inbetriebnahme aktiv – der Umrichter startet erst bei P0010 = 0.</p>' : ''}</div>`);
    if (s.switchOnInhibit && !s.fault) out.push(`<div class="msg warn"><b>Einschaltsperre</b>${long ? '<p>EIN-Befehl (Klemme/Feldbus) erst wegnehmen und neu geben.</p>' : ''}</div>`);
    return out.join('') || '<p class="muted">Keine Störungen oder Warnungen.</p>';
  }
}
