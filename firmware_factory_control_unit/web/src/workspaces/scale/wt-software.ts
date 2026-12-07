// "WT-Konfigurator": the configuration software of the WT-40 (in the spirit of the PC tools of weighing
// transmitters): overview, calibration assistant with characteristic, parameters, setpoints and I/O,
// trend, diagnosis, the register block, and - with a simulated plant - weights and faults.
// Plain DOM, used by the FCU workspace (scale-app.ts) and the offline simulator alike.
import { CMD, COUNTS_PER_MV_V, DIVISIONS, Ext, FILTER_S, St, decimals, type Config } from "./wt-core.ts";
import { RESULT_TEXT, WtSimBackend, type WtDevice, type WtView } from "./wt-device.ts";
import { CELL_DATASHEET, WEIGHTS, type Plant } from "./wt-plant.ts";

const h = (html: string): HTMLElement => { const t = document.createElement("template"); t.innerHTML = html.trim(); return t.content.firstElementChild as HTMLElement; };
const esc = (s: unknown) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]!);
const de = (v: number, d = 1) => v.toLocaleString("de-DE", { minimumFractionDigits: d, maximumFractionDigits: d });

const PAGES = [
	["home", "Übersicht"], ["cal", "Kalibrierung"], ["params", "Parameter"], ["io", "Grenzwerte & E/A"],
	["trend", "Trend"], ["diag", "Diagnose"], ["plant", "Waage & Simulation"], ["regs", "Register"],
] as const;
type Page = (typeof PAGES)[number][0];

export const STATUS_BITS: [number, string, string][] = [
	[0, "Wägezellenfehler", "Speisung/Fühler unterbrochen"], [1, "A/D-Fehler", "Signal außerhalb ±3,9 mV/V"], [2, "Höchstlast + 9 d überschritten", "Überlast"],
	[3, "Brutto > 110 % Nennlast", ""], [4, "Brutto > 999999", ""], [5, "Netto > 999999", ""], [7, "Brutto negativ", "Vorzeichen zu Register 407"],
	[8, "Netto negativ", "Vorzeichen zu Register 409"], [10, "Nettoanzeige", "Tara aktiv"], [11, "Stillstand", ""], [12, "Nullpunkt ±¼ d", ""], [15, "Fühlerleitung fehlt", ""],
];
export const EXT_BITS: [number, string][] = [[0, "Unterlast"], [1, "Anzeige gehalten"], [2, "Befehl läuft"], [3, "mit Gewicht kalibriert"], [4, "Signalquelle Simulation"], [5, "Einstellungen nicht gespeichert"]];

/** Settings: label, key, register address, TLB-style exchange code, unit kind */
interface ParamDef { key: string; label: string; addr: number; code?: number; kind: "int" | "w" | "sens" | "div" | "unit" | "tenth"; min: number; max: number; help: string }
const PARAMS: ParamDef[] = [
	{ key: "fullScale", label: "Nennlast", addr: 474, code: 6501, kind: "int", min: 1, max: 999999, help: "Summe der Zellen-Nennlasten in ganzen Einheiten" },
	{ key: "sensitivity", label: "Kennwert (mV/V)", addr: 476, code: 6503, kind: "sens", min: 50000, max: 700000, help: "aus dem Prüfprotokoll der Wägezelle" },
	{ key: "division", label: "Ziffernschritt d", addr: 478, code: 6505, kind: "div", min: 3, max: 12, help: "kleinster Anzeigeschritt" },
	{ key: "unit", label: "Einheit", addr: 479, code: 6523, kind: "unit", min: 0, max: 1, help: "nur Anzeige" },
	{ key: "maxCapacity", label: "Höchstlast", addr: 480, code: 6511, kind: "w", min: 0, max: 99999999, help: "Überlast ab Höchstlast + 9 d (0 = Nennlast)" },
	{ key: "filter", label: "Filterstufe", addr: 482, code: 6519, kind: "int", min: 0, max: 9, help: "0 schnell … 9 ruhig" },
	{ key: "stabRange", label: "Stillstandsbereich (d)", addr: 483, code: 6579, kind: "int", min: 1, max: 10, help: "zulässige Schwankung" },
	{ key: "stabTime", label: "Stillstandszeit (s)", addr: 484, code: 6581, kind: "tenth", min: 1, max: 30, help: "Beobachtungsfenster" },
	{ key: "zeroRange", label: "Nullstellbereich ±", addr: 485, code: 6529, kind: "w", min: 0, max: 99999999, help: "Summe aller Nullstellungen" },
	{ key: "zeroTracking", label: "Nullnachführung (d)", addr: 487, code: 6531, kind: "int", min: 0, max: 5, help: "0 = aus" },
	{ key: "powerOnZero", label: "Einschalt-Nullstellen bis", addr: 488, code: 6521, kind: "w", min: 0, max: 99999999, help: "0 = aus" },
	{ key: "underload", label: "Unterlastgrenze −", addr: 490, kind: "w", min: 0, max: 99999999, help: "Meldung UL" },
];

export class WtSoftware {
	private page: Page = "home";
	private main: HTMLElement;
	private nav: HTMLElement;
	private live: HTMLElement;
	private toastEl: HTMLElement;
	private trendCanvas: HTMLCanvasElement | null = null;
	private lastRender = 0;
	/** editing an input: no re-render until it loses focus */
	private editing = false;

	constructor(root: HTMLElement, private readonly dev: WtDevice, private readonly plant: () => Plant | null) {
		root.classList.add("wt-sw");
		root.innerHTML = "";
		const top = h(`<div class="wt-top"><div class="wt-brand"><b>WT-Konfigurator</b><span>${dev.backend.kind === "fcu" ? "verbunden mit der FCU (Register 400–499)" : "Offline-Simulation"}</span></div><div class="wt-live"></div></div>`);
		this.live = top.querySelector(".wt-live")!;
		const body = h(`<div class="wt-body"><nav class="wt-nav"></nav><main class="wt-main"></main></div>`);
		this.nav = body.querySelector("nav")!;
		this.main = body.querySelector("main")!;
		for (const [id, name] of PAGES) {
			const b = h(`<button data-page="${id}">${name}</button>`);
			b.onclick = () => this.show(id);
			this.nav.append(b);
		}
		this.toastEl = h(`<div class="wt-toast"></div>`);
		root.append(top, body, this.toastEl);
		root.addEventListener("focusin", (e) => { if ((e.target as HTMLElement).matches("input:not([type=checkbox]):not([type=radio]):not([type=button]),select")) this.editing = true; });
		root.addEventListener("focusout", () => { this.editing = false; });
		this.show("home");
	}

	get v(): WtView { return this.dev.view; }
	private dec(): number { return decimals(this.v.cfg.division); }
	private unit(): string { return this.v.cfg.unit === 0 ? "kg" : "g"; }
	/** register integer -> text with unit */
	private w(x: number): string { return `${de(x / 10 ** this.dec(), this.dec())} ${this.unit()}`; }
	private toReg(text: string): number { return Math.round(Number(text.replace(",", ".")) * 10 ** this.dec()); }

	toast(text: string, kind: "ok" | "err" = "ok"): void {
		this.toastEl.textContent = text;
		this.toastEl.className = `wt-toast show ${kind}`;
		setTimeout(() => this.toastEl.classList.remove("show"), 3500);
	}

	show(p: Page): void {
		this.page = p;
		this.nav.querySelectorAll("button").forEach((b) => b.classList.toggle("active", b.dataset.page === p));
		this.trendCanvas = null;
		this.render(true);
	}

	private async cmd(code: number, args?: { calWeight?: number; presetTare?: number; exchange?: number }): Promise<number> {
		const r = await this.dev.command(code, args).catch(() => -1);
		this.toast(r === -1 ? "Befehl nicht geschrieben (Verbindung oder SPS ist Steuerquelle)" : `Befehl ${code}: ${RESULT_TEXT[r] ?? r}`, r === 0 ? "ok" : "err");
		this.render(true);
		return r;
	}

	private async set(patch: (c: Config) => void, what: string): Promise<void> {
		try { await this.dev.setConfig(patch); this.toast(`${what} übernommen`); }
		catch (e) { this.toast(`${what} abgelehnt: ${(e as Error).message}`, "err"); }
		this.render(true);
	}

	/** called on every poll */
	tick(): void {
		const v = this.v;
		const st = (b: number) => (v.status & b) !== 0;
		const alarm = st(St.CellError) ? "ErCEL" : st(St.AdError) ? "ErAd" : st(St.MaxExceeded) ? "Überlast" : v.ext & Ext.Underload ? "Unterlast" : "";
		this.live.innerHTML = `<span class="pill ${alarm ? "bad" : st(St.Stable) ? "ok" : "mid"}">${alarm || (st(St.Stable) ? "Stillstand" : "in Bewegung")}</span>
			<span><small>Brutto</small> <b>${this.w(v.gross)}</b></span><span><small>Netto</small> <b>${this.w(v.net)}</b></span>
			<span><small>Signal</small> <b>${de(v.signal / 1e5, 4)}</b> mV/V</span>${v.ext & Ext.NotStored ? `<span class="pill mid" title="Befehl 99 speichert">nicht gespeichert</span>` : ""}`;
		const now = performance.now();
		if (this.page === "trend") this.drawTrend();
		if (!this.editing && now - this.lastRender > 400) this.render(false);
	}

	private render(force: boolean): void {
		if (this.editing && !force) return;
		this.lastRender = performance.now();
		const scroll = this.main.scrollTop;
		switch (this.page) {
			case "home": this.pageHome(); break;
			case "cal": this.pageCal(); break;
			case "params": if (force) this.pageParams(); else this.refreshParams(); break;
			case "io": if (force) this.pageIo(); else this.refreshIo(); break;
			case "trend": if (force) this.pageTrend(); break;
			case "diag": this.pageDiag(); break;
			case "plant": if (force) this.pagePlant(); else this.refreshPlant(); break;
			case "regs": this.pageRegs(); break;
		}
		this.main.scrollTop = scroll;
	}

	// ------------------------------------------------------------ Übersicht
	private pageHome(): void {
		const v = this.v;
		const net = (v.status & St.NetMode) !== 0;
		const led = (on: boolean, label: string, cls = "") => `<span class="wt-led ${on ? "on" : ""} ${cls}">${label}</span>`;
		this.main.innerHTML = `
			<h2>Übersicht</h2>
			<div class="wt-big"><div><small>${net ? "Netto" : "Brutto"}</small><b>${this.w(net ? v.net : v.gross)}</b></div>
				<div class="side"><div>Brutto ${this.w(v.gross)}</div><div>Tara ${this.w(v.tare)}</div><div>Nullstellung ${this.w(v.zeroOffset)}</div></div></div>
			<div class="row">${led((v.status & St.Stable) !== 0, "Stillstand")}${led((v.status & St.CenterZero) !== 0, "Nullpunkt")}${led(net, "Netto")}
				${led((v.outputs & 1) !== 0, "OUT1", "g")}${led((v.outputs & 2) !== 0, "OUT2", "g")}${led((v.outputs & 4) !== 0, "OUT3", "g")}${led((v.inputs & 1) !== 0, "IN1", "y")}${led((v.inputs & 2) !== 0, "IN2", "y")}</div>
			<div class="row btns">
				<button data-c="8">Nullstellen</button><button data-c="7">Tarieren</button><button data-c="9">Tara löschen</button>
				<span class="sep"></span><input id="pt" size="7" value="${de(v.presetTare / 10 ** this.dec(), this.dec())}"> ${this.unit()} <button data-c="130">Tara-Vorgabe</button></div>
			<table class="kv">
				<tr><td>Messsignal</td><td>${de(v.signal / 1e5, 5)} mV/V · ${v.raw.toLocaleString("de-DE")} Digits</td></tr>
				<tr><td>Analogausgang</td><td>${(v.cfg.analogCfg & 15) < 2 ? `${de(v.analog / 1000, 2)} mA` : `${de(v.analog / 1000, 2)} V`}</td></tr>
				<tr><td>Letzter Befehl</td><td>${RESULT_TEXT[v.result] ?? v.result}</td></tr>
				<tr><td>Kalibrierung</td><td>${v.ext & Ext.RealCal ? "mit Referenzgewicht" : "theoretisch (Kennwert)"} · ${v.ext & Ext.NotStored ? "<b>Einstellungen nicht gespeichert</b>" : "gespeichert"}</td></tr>
			</table>
			<p class="hint">Am Gerät: →0← Nullstellen, T Tarieren (lang: Tara löschen), B/N Brutto/Netto (lang: mV/V-Test), ↵ Grenzwerte, →0← und ↵ zusammen: Setup.</p>`;
		this.main.querySelectorAll<HTMLButtonElement>("[data-c]").forEach((b) => (b.onclick = () => {
			const c = Number(b.dataset.c);
			void this.cmd(c, c === CMD.PRESET_TARE ? { presetTare: this.toReg((this.main.querySelector("#pt") as HTMLInputElement).value) } : undefined);
		}));
	}

	// ------------------------------------------------------------ Kalibrierung
	private pageCal(): void {
		const v = this.v, c = v.cfg;
		const p = this.plant();
		const theo = Math.round((c.sensitivity * COUNTS_PER_MV_V) / 1e5);
		const measured = v.calSpan / COUNTS_PER_MV_V;
		const dev = ((v.calSpan - theo) / theo) * 100;
		const divs = Math.round(c.fullScale / DIVISIONS[c.division]);
		this.main.innerHTML = `
			<h2>Kalibrierung</h2>
			<div class="cols">
			<section class="card"><h3>1 · Theoretisch (ohne Gewichte)</h3>
				<p>Daten der Wägezelle vom Prüfprotokoll eintragen. Das Gerät rechnet die Spanne: <i>Kennwert × 2 147 484 Digits je mV/V</i>.</p>
				${p ? `<p class="sheet">Typenschild der Zelle: Nennlast <b>${CELL_DATASHEET.capacity} g</b>, Kennwert <b>${de(CELL_DATASHEET.sensitivity, 1)} ± ${de(CELL_DATASHEET.tolerance, 1)} mV/V</b>, Nullsignal ≤ ±${de(CELL_DATASHEET.zeroBalance, 1)} mV/V, Grenzlast ${CELL_DATASHEET.safeOverload} %</p>` : ""}
				<label>Nennlast <input id="fs" value="${c.fullScale}" size="7"> ${this.unit()}</label>
				<label>Kennwert <input id="sens" value="${de(c.sensitivity / 1e5, 5)}" size="8"> mV/V</label>
				<label>Ziffernschritt <select id="div">${[3, 4, 5, 6, 7, 8, 9, 10, 11, 12].map((i) => `<option value="${i}" ${i === c.division ? "selected" : ""}>${String(DIVISIONS[i]).replace(".", ",")}</option>`)}</select></label>
				<p class="hint">${divs.toLocaleString("de-DE")} Teilungen${divs > 10000 ? " – mehr als 10 000: die Anzeige wird unruhig" : ""}.</p>
				<button id="theo" class="primary">Übernehmen</button>
				<p class="hint">Nennlast oder Kennwert ändern verwirft eine Kalibrierung mit Gewicht.</p></section>
			<section class="card"><h3>2 · Nullpunkt</h3>
				<p>Waage leeren (Plattform bleibt drauf), warten bis <b>Stillstand</b>, dann:</p>
				<button id="zero" class="primary">Nullpunkt kalibrieren (100)</button>
				<p class="hint">Aktuell: ${this.w(v.gross)} · ${v.status & St.Stable ? "Stillstand" : "in Bewegung"} · Nullpunkt ${v.calZero.toLocaleString("de-DE")} Digits</p></section>
			<section class="card"><h3>3 · Mit Referenzgewicht</h3>
				<p>Gewicht bekannter Masse auflegen (möglichst ≥ 50 % der Nennlast), Stillstand abwarten, Masse eintragen:</p>
				<label>Referenzgewicht <input id="cw" size="8" value="${de(500, this.dec())}"> ${this.unit()}</label>
				<button id="real" class="primary">Kalibrieren (101)</button> <button id="cancel">Verwerfen (104)</button>
				<p class="hint">Angezeigt: ${this.w(v.gross)}</p></section>
			</div>
			<section class="card"><h3>Kennlinie</h3><div class="chart" id="kl"></div>
				<table class="kv"><tr><td>Spanne (Digits für Nennlast)</td><td>${v.calSpan.toLocaleString("de-DE")} · theoretisch ${theo.toLocaleString("de-DE")} (${dev >= 0 ? "+" : ""}${de(dev, 2)} %)</td></tr>
				<tr><td>Wirksamer Kennwert</td><td>${de(measured, 5)} mV/V</td></tr>
				<tr><td>Art</td><td>${v.ext & Ext.RealCal ? "mit Referenzgewicht" : "theoretisch"}</td></tr></table></section>`;
		const q = (id: string) => this.main.querySelector<HTMLInputElement>("#" + id)!;
		(this.main.querySelector("#theo") as HTMLButtonElement).onclick = () => void this.set((x) => {
			x.fullScale = Math.round(Number(q("fs").value.replace(",", ".")));
			x.sensitivity = Math.round(Number(q("sens").value.replace(",", ".")) * 1e5);
			x.division = Number((this.main.querySelector("#div") as HTMLSelectElement).value);
		}, "Theoretische Kalibrierung");
		(this.main.querySelector("#zero") as HTMLButtonElement).onclick = () => void this.cmd(CMD.CAL_ZERO);
		(this.main.querySelector("#real") as HTMLButtonElement).onclick = () => void this.cmd(CMD.CAL_REAL, { calWeight: this.toReg(q("cw").value) });
		(this.main.querySelector("#cancel") as HTMLButtonElement).onclick = () => void this.cmd(CMD.CAL_CANCEL);
		this.main.querySelector("#kl")!.innerHTML = this.characteristic();
	}

	/** SVG: weight over A/D value - theoretical line, actual calibration, the current point */
	private characteristic(): string {
		const v = this.v, c = v.cfg;
		const W = 560, H = 230, L = 60, B = 30;
		const theo = (c.sensitivity * COUNTS_PER_MV_V) / 1e5;
		const xMax = Math.max(v.calZero + v.calSpan * 1.15, v.raw * 1.05, theo * 1.15);
		const xMin = Math.min(0, v.calZero, v.raw);
		const yMax = c.fullScale * 1.15;
		const X = (x: number) => L + ((x - xMin) / (xMax - xMin)) * (W - L - 10);
		const Y = (y: number) => H - B - (y / yMax) * (H - B - 10);
		const line = (x0: number, s: number, cls: string) => `<line x1="${X(x0)}" y1="${Y(0)}" x2="${X(x0 + s * 1.12)}" y2="${Y(c.fullScale * 1.12)}" class="${cls}"/>`;
		const wNow = ((v.raw - v.calZero) * c.fullScale) / (v.calSpan || 1);
		return `<svg viewBox="0 0 ${W} ${H}">
			<line x1="${L}" y1="${H - B}" x2="${W - 5}" y2="${H - B}" class="ax"/><line x1="${L}" y1="5" x2="${L}" y2="${H - B}" class="ax"/>
			<text x="${W - 8}" y="${H - 8}" text-anchor="end">A/D-Wert (Digits)</text><text x="8" y="14">Gewicht</text>
			<text x="${L - 4}" y="${Y(c.fullScale) + 4}" text-anchor="end">${c.fullScale}</text>
			${line(0, theo, "theo")}${line(v.calZero, v.calSpan, "cal")}
			<circle cx="${X(v.calZero)}" cy="${Y(0)}" r="4" class="pz"/>
			<circle cx="${X(v.raw)}" cy="${Y(Math.max(0, Math.min(yMax, wNow)))}" r="5" class="pnow"/>
			<g class="leg"><line x1="${L + 10}" y1="16" x2="${L + 30}" y2="16" class="theo"/><text x="${L + 34}" y="20">theoretisch (Kennwert, Nullpunkt 0)</text>
			<line x1="${L + 260}" y1="16" x2="${L + 280}" y2="16" class="cal"/><text x="${L + 284}" y="20">wirksame Kalibrierung</text></g></svg>`;
	}

	// ------------------------------------------------------------ Parameter
	private paramValue(p: ParamDef, c: Config): string {
		const x = (c as unknown as Record<string, number>)[p.key];
		switch (p.kind) {
			case "sens": return de(x / 1e5, 5);
			case "w": return de(x / 10 ** this.dec(), this.dec());
			case "tenth": return de(x / 10, 1);
			default: return String(x);
		}
	}
	private pageParams(): void {
		const c = this.v.cfg;
		this.main.innerHTML = `<h2>Parameter</h2>
			<p class="hint">Jede Einstellung ist ein Holding-Register der FCU. Am Vorbild sind sie über das Austauschregister 450 und Befehlscodes 65xx erreichbar (ungerade = schreiben, gerade = lesen) – das geht hier auch (Seite „Register“).</p>
			<table class="grid"><thead><tr><th>Parameter</th><th>Wert</th><th>Register</th><th>Befehl</th><th>Hinweis</th></tr></thead><tbody>
			${PARAMS.map((p) => `<tr><td>${p.label}</td><td>${p.kind === "div" ? `<select data-k="${p.key}">${[3, 4, 5, 6, 7, 8, 9, 10, 11, 12].map((i) => `<option value="${i}" ${i === c.division ? "selected" : ""}>${String(DIVISIONS[i]).replace(".", ",")}</option>`)}</select>`
				: p.kind === "unit" ? `<select data-k="unit"><option value="1" ${c.unit === 1 ? "selected" : ""}>g</option><option value="0" ${c.unit === 0 ? "selected" : ""}>kg</option></select>`
				: `<input data-k="${p.key}" value="${this.paramValue(p, c)}" size="9">`}</td>
				<td>H ${p.addr}</td><td>${p.code ? `${p.code}/${p.code + 1}` : "–"}</td><td class="hint">${p.help}${p.key === "filter" ? ` (Stufe ${c.filter}: ${de(FILTER_S[c.filter], 2)} s)` : ""}</td></tr>`).join("")}
			</tbody></table>
			<div class="row btns"><button id="save" class="primary">Speichern (Befehl 99)</button><span id="ns" class="hint"></span></div>`;
		this.main.querySelectorAll<HTMLInputElement | HTMLSelectElement>("[data-k]").forEach((el) => (el.onchange = () => {
			const p = PARAMS.find((x) => x.key === el.dataset.k)!;
			const raw = Number(el.value.replace(",", "."));
			const val = p.kind === "sens" ? Math.round(raw * 1e5) : p.kind === "w" ? Math.round(raw * 10 ** this.dec()) : p.kind === "tenth" ? Math.round(raw * 10) : Math.round(raw);
			void this.set((x) => { (x as unknown as Record<string, number>)[p.key] = val; }, p.label);
		}));
		(this.main.querySelector("#save") as HTMLButtonElement).onclick = () => void this.cmd(CMD.STORE);
		this.refreshParams();
	}
	private refreshParams(): void {
		const ns = this.main.querySelector("#ns");
		if (ns) ns.textContent = this.v.ext & Ext.NotStored ? "Geänderte Einstellungen sind noch nicht dauerhaft gespeichert." : "Alles gespeichert.";
	}

	// ------------------------------------------------------------ Grenzwerte & E/A
	private pageIo(): void {
		const c = this.v.cfg;
		const types = ["aus", "Gewicht", "Gewicht bei Stillstand", "Sammelalarm", "fernbedient"];
		const inF = ["keine", "Nullstellen", "Tarieren", "Tara löschen", "Anzeige halten"];
		this.main.innerHTML = `<h2>Grenzwerte & Ein-/Ausgänge</h2>
			<div class="bar" id="bar"></div>
			<table class="grid"><thead><tr><th></th><th>Funktion</th><th>Bezug</th><th>Kontakt</th><th>Verzögerung</th><th>Grenzwert</th><th>Hysterese</th><th>Zustand</th></tr></thead><tbody>
			${[0, 1, 2].map((k) => { const o = c.outCfg[k]; return `<tr><td><b>OUT${k + 1}</b></td>
				<td><select data-o="${k}" data-f="type">${types.map((t, i) => `<option value="${i}" ${(o & 7) === i ? "selected" : ""}>${t}</option>`)}</select></td>
				<td><select data-o="${k}" data-f="src"><option value="0">Brutto</option><option value="1" ${o & 0x10 ? "selected" : ""}>Netto</option></select></td>
				<td><select data-o="${k}" data-f="nc"><option value="0">Schließer</option><option value="1" ${o & 0x20 ? "selected" : ""}>Öffner</option></select></td>
				<td><input data-o="${k}" data-f="delay" size="4" value="${de(((o >> 8) & 255) / 10, 1)}"> s</td>
				<td><input data-sp="${k}" size="7" value="${de(c.setpoint[k] / 10 ** this.dec(), this.dec())}"></td>
				<td><input data-hy="${k}" size="6" value="${de(c.hysteresis[k] / 10 ** this.dec(), this.dec())}"></td>
				<td><span class="wt-led g" data-st="${k}"></span>${(o & 7) === 4 ? ` <label><input type="checkbox" data-rem="${k}"> ein</label>` : ""}</td></tr>`; }).join("")}
			</tbody></table>
			<h3>Eingänge (virtuelle 24-V-Klemmen)</h3>
			<table class="grid"><tbody>${[0, 1].map((n) => `<tr><td><b>IN${n + 1}</b></td>
				<td><select data-in="${n}">${inF.map((t, i) => `<option value="${i}" ${((c.inCfg >> (4 * n)) & 15) === i ? "selected" : ""}>${t}</option>`)}</select></td>
				<td><button data-term="${n}">Taster drücken</button> <label><input type="checkbox" data-sw="${n}"> Dauer-Ein</label></td></tr>`).join("")}</tbody></table>
			<h3>Analogausgang</h3>
			<div class="row"><select id="aot">${["4…20 mA", "0…20 mA", "0…10 V", "0…5 V"].map((t, i) => `<option value="${i}" ${(c.analogCfg & 15) === i ? "selected" : ""}>${t}</option>`)}</select>
				<select id="aos"><option value="0">Brutto</option><option value="1" ${c.analogCfg & 0x10 ? "selected" : ""}>Netto</option></select>
				Anfang <input id="aol" size="7" value="${de(c.analogZero / 10 ** this.dec(), this.dec())}"> Ende <input id="aoh" size="7" value="${de(c.analogFull / 10 ** this.dec(), this.dec())}"> ${this.unit()}
				<b id="aov"></b></div>
			<p class="hint">Gewichts-Ausgänge öffnen bei jeder Störung (Überlast, Unterlast, Wägezellen-/A/D-Fehler); der Sammelalarm ist im Normalbetrieb geschlossen (drahtbruchsicher). Analogausgang bei Störung: 3,5 mA bzw. 0.</p>`;
		const q = <T extends HTMLElement>(s: string) => this.main.querySelector<T>(s)!;
		this.main.querySelectorAll<HTMLInputElement | HTMLSelectElement>("[data-o]").forEach((el) => (el.onchange = () => {
			const k = Number(el.dataset.o), f = el.dataset.f!;
			const val = Number(el.value.replace(",", "."));
			void this.set((x) => {
				let o = x.outCfg[k];
				if (f === "type") o = (o & ~7) | val;
				if (f === "src") o = (o & ~0x10) | (val << 4);
				if (f === "nc") o = (o & ~0x20) | (val << 5);
				if (f === "delay") o = (o & 0xff) | (Math.min(255, Math.round(val * 10)) << 8);
				x.outCfg[k] = o;
			}, `Ausgang ${k + 1}`);
		}));
		this.main.querySelectorAll<HTMLInputElement>("[data-sp],[data-hy]").forEach((el) => (el.onchange = () => {
			const k = Number(el.dataset.sp ?? el.dataset.hy);
			const val = this.toReg(el.value);
			void this.set((x) => { (el.dataset.sp !== undefined ? x.setpoint : x.hysteresis)[k] = val; }, el.dataset.sp !== undefined ? `Grenzwert ${k + 1}` : `Hysterese ${k + 1}`);
		}));
		this.main.querySelectorAll<HTMLInputElement>("[data-rem]").forEach((el) => (el.onchange = () => {
			let bits = 0;
			this.main.querySelectorAll<HTMLInputElement>("[data-rem]").forEach((e) => { if (e.checked) bits |= 1 << Number(e.dataset.rem); });
			void this.dev.backend.setRemoteOutputs(bits);
		}));
		this.main.querySelectorAll<HTMLSelectElement>("[data-in]").forEach((el) => (el.onchange = () => {
			const n = Number(el.dataset.in);
			void this.set((x) => { x.inCfg = (x.inCfg & ~(15 << (4 * n))) | (Number(el.value) << (4 * n)); }, `Eingang ${n + 1}`);
		}));
		const terminals = () => { let b = 0; this.main.querySelectorAll<HTMLInputElement>("[data-sw]").forEach((e) => { if (e.checked) b |= 1 << Number(e.dataset.sw); }); return b; };
		this.main.querySelectorAll<HTMLInputElement>("[data-sw]").forEach((el) => { el.checked = (this.v.terminals & (1 << Number(el.dataset.sw))) !== 0; el.onchange = () => void this.dev.backend.setTerminals(terminals()); });
		this.main.querySelectorAll<HTMLButtonElement>("[data-term]").forEach((b) => (b.onclick = async () => {
			const n = Number(b.dataset.term);
			await this.dev.backend.setTerminals(terminals() | (1 << n));
			setTimeout(() => void this.dev.backend.setTerminals(terminals()), 400);
		}));
		const ao = () => void this.set((x) => {
			x.analogCfg = Number(q<HTMLSelectElement>("#aot").value) | (Number(q<HTMLSelectElement>("#aos").value) << 4);
			x.analogZero = this.toReg(q<HTMLInputElement>("#aol").value);
			x.analogFull = this.toReg(q<HTMLInputElement>("#aoh").value);
		}, "Analogausgang");
		["#aot", "#aos", "#aol", "#aoh"].forEach((s) => (q<HTMLElement>(s).onchange = ao));
		this.refreshIo();
	}
	private refreshIo(): void {
		const v = this.v, c = v.cfg;
		this.main.querySelectorAll<HTMLElement>("[data-st]").forEach((el) => el.classList.toggle("on", (v.outputs & (1 << Number(el.dataset.st))) !== 0));
		const aov = this.main.querySelector("#aov");
		if (aov) aov.textContent = `→ ${de(v.analog / 1000, 2)} ${(c.analogCfg & 15) < 2 ? "mA" : "V"}`;
		const bar = this.main.querySelector("#bar");
		if (!bar) return;
		const max = Math.max(c.fullScale * 10 ** this.dec(), ...c.setpoint) * 1.1;
		const X = (x: number) => `${Math.max(0, Math.min(100, (x / max) * 100))}%`;
		bar.innerHTML = `<div class="fill" style="width:${X(v.gross)}"></div>${[0, 1, 2].map((k) => (c.outCfg[k] & 7) === 1 || (c.outCfg[k] & 7) === 2
			? `<div class="band" style="left:${X(c.setpoint[k] - c.hysteresis[k])};width:calc(${X(c.setpoint[k])} - ${X(c.setpoint[k] - c.hysteresis[k])})"></div><div class="sp" style="left:${X(c.setpoint[k])}"><span>SP${k + 1}</span></div>` : "").join("")}
			<div class="val">${this.w(v.gross)}</div>`;
	}

	// ------------------------------------------------------------ Trend
	private pageTrend(): void {
		this.main.innerHTML = `<h2>Trend</h2><p class="hint">Grau: ungefiltertes Gewicht aus dem A/D-Wert · Blau: Anzeige (gefiltert, gerundet) · grüner Grund: Stillstand · gestrichelt: Grenzwerte. Filter und Stillstand im Vergleich beobachten.</p>
			<canvas id="tr" width="900" height="340"></canvas><div class="row btns"><button id="csv">CSV exportieren</button></div>`;
		this.trendCanvas = this.main.querySelector("#tr");
		(this.main.querySelector("#csv") as HTMLButtonElement).onclick = () => {
			const rows = ["t_s;brutto;netto;rohwert;stillstand;ausgaenge", ...this.dev.history.map((s) => `${s.t.toFixed(2)};${s.gross};${s.net};${s.raw};${s.stable ? 1 : 0};${s.outputs}`)];
			const a = document.createElement("a");
			a.href = URL.createObjectURL(new Blob([rows.join("\n")], { type: "text/csv" }));
			a.download = "wt40-trend.csv"; a.click();
		};
		this.drawTrend();
	}
	private drawTrend(): void {
		const cv = this.trendCanvas;
		if (!cv) return;
		const g = cv.getContext("2d")!;
		const W = cv.width, H = cv.height, L = 60;
		g.clearRect(0, 0, W, H);
		const v = this.v, c = v.cfg, sc = 10 ** this.dec();
		const hist = this.dev.history;
		if (hist.length < 2) return;
		const t1 = hist[hist.length - 1].t, t0 = t1 - 30;
		const pts = hist.filter((s) => s.t >= t0);
		const unf = (s: { raw: number }) => (((s.raw - v.calZero) * c.fullScale) / (v.calSpan || 1)) * sc - v.zeroOffset;
		const vals = pts.flatMap((s) => [s.gross, unf(s)]);
		let lo = Math.min(...vals), hi = Math.max(...vals);
		if (hi - lo < 20) { const m = (hi + lo) / 2; lo = m - 10; hi = m + 10; }
		const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
		const X = (t: number) => L + ((t - t0) / 30) * (W - L - 10);
		const Y = (x: number) => H - 20 - ((x - lo) / (hi - lo)) * (H - 30);
		g.fillStyle = "rgba(47,158,85,0.10)";
		for (let i = 1; i < pts.length; i++) if (pts[i].stable) g.fillRect(X(pts[i - 1].t), 0, X(pts[i].t) - X(pts[i - 1].t) + 0.5, H - 20);
		g.strokeStyle = "#cfd6dd"; g.fillStyle = "#56626d"; g.font = "12px Arial"; g.lineWidth = 1;
		for (let k = 0; k <= 4; k++) { const y = lo + ((hi - lo) * k) / 4; g.beginPath(); g.moveTo(L, Y(y)); g.lineTo(W, Y(y)); g.stroke(); g.fillText(de(y / sc, this.dec()), 4, Y(y) + 4); }
		g.setLineDash([5, 4]); g.strokeStyle = "#d8343b";
		c.setpoint.forEach((sp, k) => { if ((c.outCfg[k] & 7) === 1 || (c.outCfg[k] & 7) === 2) if (sp > lo && sp < hi) { g.beginPath(); g.moveTo(L, Y(sp)); g.lineTo(W, Y(sp)); g.stroke(); g.fillText(`SP${k + 1}`, W - 34, Y(sp) - 3); } });
		g.setLineDash([]);
		const plot = (f: (s: (typeof pts)[0]) => number, color: string, w: number) => { g.strokeStyle = color; g.lineWidth = w; g.beginPath(); pts.forEach((s, i) => (i ? g.lineTo(X(s.t), Y(f(s))) : g.moveTo(X(s.t), Y(f(s))))); g.stroke(); };
		plot(unf, "#9aa5b0", 1);
		plot((s) => s.gross, "#1f6feb", 2);
		g.fillStyle = "#56626d"; g.fillText(`${this.unit()} · letzte 30 s`, L + 4, 14);
	}

	// ------------------------------------------------------------ Diagnose
	private pageDiag(): void {
		const v = this.v;
		const bit = (w: number, b: number) => (w & (1 << b)) !== 0;
		const alarms: [string, string, string][] = [];
		if (v.status & St.CellError) alarms.push(["ErCEL – Wägezelle nicht erkannt", "Speisung (EX) oder Fühlerleitung (SE) unterbrochen, Zelle nicht angeschlossen.", "Klemmen EX+/EX−/SE+/SE− prüfen; bei 4-Leiter-Zellen Brücken EX–SE setzen."]);
		if (v.status & St.AdError) alarms.push(["ErAd – Signal außerhalb des A/D-Bereichs", "Signalleitung offen (Eingang läuft an den Anschlag), Zelle zerstört oder kein A/D-Wert (HX711 antwortet nicht).", "SIG+/SIG− und Schirm prüfen, mV/V-Test am Gerät (B/N lang)."]);
		if (v.status & St.MaxExceeded) alarms.push(["OL – Überlast", "Brutto > Höchstlast + 9 d.", "Last verringern. Über 150 % der Zellen-Nennlast verformt sich die Zelle bleibend (Nullpunkt wandert)."]);
		if (v.ext & Ext.Underload) alarms.push(["UL – Unterlast", "Brutto deutlich negativ: Plattform fehlt, Zelle entlastet, Signal verpolt oder kurzgeschlossen, falscher Nullpunkt.", "Aufbau prüfen; mV/V-Test; dann Nullpunkt neu kalibrieren."]);
		const adUse = Math.min(100, (Math.abs(v.raw) / 8388607) * 100);
		this.main.innerHTML = `<h2>Diagnose</h2>
			${alarms.length ? alarms.map(([t, c, f]) => `<div class="alarm"><b>${t}</b><div><i>Ursache:</i> ${c}</div><div><i>Abhilfe:</i> ${f}</div></div>`).join("") : `<div class="okbox">Keine Störung.</div>`}
			<div class="cols">
			<section class="card"><h3>Statusregister 406 (SR1)</h3><table class="bits">${STATUS_BITS.map(([b, t, n]) => `<tr><td>${b}</td><td class="wt-led ${bit(v.status, b) ? "on" : ""}"></td><td>${t}</td><td class="hint">${n}</td></tr>`).join("")}</table></section>
			<section class="card"><h3>Erweiterter Status 421</h3><table class="bits">${EXT_BITS.map(([b, t]) => `<tr><td>${b}</td><td class="wt-led ${bit(v.ext, b) ? "on" : ""}"></td><td>${t}</td></tr>`).join("")}</table>
				<h3>mV/V-Test</h3><table class="kv"><tr><td>Signal</td><td><b>${de(v.signal / 1e5, 5)} mV/V</b></td></tr><tr><td>A/D-Wert</td><td>${v.raw.toLocaleString("de-DE")} Digits</td></tr>
				<tr><td>A/D-Aussteuerung</td><td><div class="meter"><div style="width:${adUse}%"></div></div> ${de(adUse, 1)} %</td></tr>
				<tr><td>Erwartung</td><td class="hint">leer ≈ Nullsignal + Totlast (wenige 0,01 mV/V), bei Nennlast ≈ Kennwert</td></tr></table></section>
			</div>
			<section class="card"><h3>Fehler-Simulation (Register 499)</h3><div class="row">
				${[["Speisung/Fühler unterbrochen", 1], ["Signalleitung unterbrochen", 2], ["Signalleitungen kurzgeschlossen", 4], ["Signal verpolt", 8]].map(([t, b]) => `<label><input type="checkbox" data-fault="${b}" ${v.faults & (b as number) ? "checked" : ""}> ${t}</label>`).join("")}</div></section>
			<section class="card"><h3>Ereignisse</h3><div class="log">${this.dev.events.slice(0, 30).map((e) => `<div><span>${e.t.toLocaleTimeString("de-DE")}</span> ${esc(e.text)}</div>`).join("") || "<i>keine</i>"}</div></section>`;
		this.main.querySelectorAll<HTMLInputElement>("[data-fault]").forEach((el) => (el.onchange = () => {
			let b = 0;
			this.main.querySelectorAll<HTMLInputElement>("[data-fault]").forEach((e) => { if (e.checked) b |= Number(e.dataset.fault); });
			void this.dev.backend.setFaults(b);
			this.dev.log(`Fehler-Simulation: ${b ? "Bits " + b : "aus"}`);
		}));
	}

	// ------------------------------------------------------------ Waage & Simulation
	private pagePlant(): void {
		const p = this.plant();
		const fcu = this.dev.backend.kind === "fcu";
		const v = this.v;
		this.main.innerHTML = `<h2>Waage & Simulation</h2>
			${fcu ? `<section class="card"><h3>Signalquelle (Register 498)</h3><div class="row">
				<label><input type="radio" name="src" value="0" ${v.signalSource === 0 ? "checked" : ""}> Wägezelle A der FCU (HX711)</label>
				<label><input type="radio" name="src" value="1" ${v.signalSource === 1 ? "checked" : ""}> Simulation (virtuelle Gewichte unten, über Register 452)</label></div>
				<p class="hint">Mit der echten Wägezelle Gewichte real auflegen. In der Simulation rechnet diese Seite die Waage und schreibt den A/D-Wert 10× je Sekunde in die FCU.</p></section>` : ""}
			${p ? `<section class="card"><h3>Auflegen</h3><div class="row wts">${WEIGHTS.map((w) => `<button data-w="${w.id}">${w.label}</button>`).join("")}
				<button data-w="platform">Plattform</button></div>
				<label>Hand drückt zusätzlich <input type="range" id="extra" min="0" max="1500" step="1" value="${p.s.extraLoad}"> <b id="extrav"></b></label>
				<p class="hint">Aufgelegt: <b id="placed"></b>. Tipp: Gewichte auch im 3D-Bild anklicken.</p></section>
			<section class="card"><h3>Umgebung</h3>
				<label>Elektronisches Rauschen <input type="range" id="noise" min="0" max="2000" value="${p.s.noise}"> <b id="noisev"></b></label>
				<label>Bodenschwingung <input type="range" id="vib" min="0" max="20" step="0.1" value="${p.s.vibration}"> <b id="vibv"></b></label>
				<label>Nullpunktdrift <input type="range" id="drift" min="-2" max="2" step="0.05" value="${p.s.drift}"> <b id="driftv"></b></label>
				<label><input type="checkbox" id="bypass" ${p.s.bypass ? "checked" : ""}> Kraftnebenschluss (Plattform streift ab 350 g am Rahmen)</label></section>
			<section class="card"><h3>Wägezelle</h3><p>Typenschild: ${CELL_DATASHEET.capacity} g · ${de(CELL_DATASHEET.sensitivity, 1)} ± ${de(CELL_DATASHEET.tolerance, 1)} mV/V · Grenzlast ${CELL_DATASHEET.safeOverload} % · Bruchlast ${CELL_DATASHEET.ultimate} %</p>
				<p class="hint" id="cellstate"></p>
				<div class="row btns"><button id="reveal">Wahre Werte zeigen (Lehrkraft)</button><button id="swap">Wägezelle tauschen</button>
				${this.dev.backend instanceof WtSimBackend ? `<button id="power">Aus- und einschalten</button><button id="factory">Werkseinstellung</button>` : ""}</div></section>` : `<p>Keine Simulation aktiv.</p>`}`;
		this.main.querySelectorAll<HTMLInputElement>("[name=src]").forEach((el) => (el.onchange = () => void this.dev.backend.setSignalSource(Number(el.value)).then(() => this.render(true))));
		if (!p) return;
		this.main.querySelectorAll<HTMLButtonElement>("[data-w]").forEach((b) => (b.onclick = () => this.toggleWeight(b.dataset.w!)));
		const bind = (id: string, f: (x: number) => void) => { const el = this.main.querySelector<HTMLInputElement>("#" + id)!; el.oninput = () => { f(Number(el.value)); this.refreshPlant(); }; };
		bind("extra", (x) => (p.s.extraLoad = x));
		bind("noise", (x) => (p.s.noise = x));
		bind("vib", (x) => (p.s.vibration = x));
		bind("drift", (x) => (p.s.drift = x));
		(this.main.querySelector("#bypass") as HTMLInputElement).onchange = (e) => { p.s.bypass = (e.target as HTMLInputElement).checked; this.dev.log(`Kraftnebenschluss ${p.s.bypass ? "ein" : "aus"}`); };
		(this.main.querySelector("#reveal") as HTMLButtonElement).onclick = () => this.toast(`Wahr: Kennwert ${de(p.s.sens, 4)} mV/V, Nullsignal ${de(p.s.zeroBal + p.s.damage, 4)} mV/V${p.s.damage ? " (davon Verformung " + de(p.s.damage, 4) + ")" : ""}`);
		(this.main.querySelector("#swap") as HTMLButtonElement).onclick = () => { p.replaceCell(); this.dev.log("Wägezelle getauscht – neu kalibrieren"); this.toast("Neue Wägezelle eingebaut: Kennwert und Nullsignal weichen ab – neu kalibrieren!"); };
		const sim = this.dev.backend instanceof WtSimBackend ? this.dev.backend : null;
		const power = this.main.querySelector<HTMLButtonElement>("#power");
		if (power && sim) power.onclick = () => { sim.powerCycle(); this.dev.log("Aus- und eingeschaltet: Tara und Nullstellungen verloren, gespeicherte Einstellungen geladen"); this.toast("Neu gestartet"); };
		const factory = this.main.querySelector<HTMLButtonElement>("#factory");
		if (factory && sim) factory.onclick = () => { if (confirm("Alle Einstellungen, die Kalibrierung und die Wägezelle auf Auslieferungszustand?")) { sim.factoryReset(); this.dev.log("Werkseinstellung"); this.render(true); } };
		this.refreshPlant();
	}
	toggleWeight(id: string): void {
		const p = this.plant();
		if (!p) { this.toast("Signalquelle ist die echte Wägezelle – Gewichte bitte real auflegen (oder Simulation wählen).", "err"); return; }
		if (id === "platform") p.s.platform = !p.s.platform;
		else p.s.on[id] = !p.s.on[id];
		const w = WEIGHTS.find((x) => x.id === id);
		this.dev.log(id === "platform" ? `Plattform ${p.s.platform ? "aufgesetzt" : "abgenommen"}` : `${w?.label} ${p.s.on[id] ? "aufgelegt" : "abgenommen"}`);
		this.refreshPlant();
	}
	private refreshPlant(): void {
		const p = this.plant();
		if (!p) return;
		const set = (id: string, t: string) => { const el = this.main.querySelector("#" + id); if (el) el.textContent = t; };
		set("extrav", `${p.s.extraLoad} g`); set("noisev", `${p.s.noise} Digits`); set("vibv", `±${de(p.s.vibration, 1)} g`); set("driftv", `${de(p.s.drift, 2)} g/min`);
		set("placed", `${de(p.placedLoad(), 1)} g${p.s.platform ? "" : " (Plattform abgenommen!)"}`);
		set("cellstate", p.s.damage > 0 ? "Achtung: Die Zelle wurde über die Grenzlast belastet und ist bleibend verformt." : "Zelle in Ordnung.");
		this.main.querySelectorAll<HTMLButtonElement>("[data-w]").forEach((b) => b.classList.toggle("active", b.dataset.w === "platform" ? p.s.platform : !!p.s.on[b.dataset.w!]));
	}

	// ------------------------------------------------------------ Register
	private pageRegs(): void {
		const v = this.v;
		const r = (fc: string, addr: string, tlb: string, name: string, val: string) => `<tr><td>${fc}</td><td>${addr}</td><td>${tlb}</td><td>${name}</td><td>${val}</td></tr>`;
		const hex = (x: number) => "0x" + (x & 0xffff).toString(16).toUpperCase().padStart(4, "0");
		this.main.innerHTML = `<h2>Register (Block 400–499)</h2>
			<p class="hint">FCU-Adresse = 400 + (Registernummer des Vorbilds − 40001). Lesbare Werte sind Input-Register (FC04), schreibbare Holding-Register (FC03/06/16). Brutto/Netto sind Beträge, das Vorzeichen steht im Status (Bit 7/8). 32-Bit-Werte: High-Word zuerst.</p>
			<div class="cols"><section class="card"><h3>Befehl senden</h3>
				<label>Befehl (405) <input id="code" size="6" value="8"></label> <label>Austausch (450) <input id="ex" size="9" value="${v.exchange}"></label>
				<button id="send" class="primary">Schreiben</button>
				<p class="hint">7 Tarieren · 8 Nullstellen · 9 Tara löschen · 99 Speichern · 100 Nullpunkt kalibrieren · 101 Kalibrieren (Gewicht in 464) · 104 Kalibrierung verwerfen · 130 Tara-Vorgabe (472) · 6504 Kennwert lesen → 450 · 6503 Kennwert aus 450 schreiben</p>
				<p>Ergebnis (420): <b>${RESULT_TEXT[v.result] ?? v.result}</b> · Austausch (450): <b>${v.exchange}</b></p></section></div>
			<table class="grid"><thead><tr><th>FC</th><th>Adresse</th><th>Vorbild</th><th>Bedeutung</th><th>Wert</th></tr></thead><tbody>
			${r("04", "400", "40001", "Firmware-Version", "100")}${r("04", "401", "40002", "Gerätetyp", "40")}
			${r("03/06", "405", "40006", "Befehlsregister", "0")}
			${r("04", "406", "40007", "Status SR1", `${hex(v.status)} (${v.status.toString(2).padStart(16, "0")})`)}
			${r("04", "407–408", "40008", "Brutto (Betrag)", String(Math.abs(v.gross)))}${r("04", "409–410", "40010", "Netto (Betrag)", String(Math.abs(v.net)))}
			${r("04", "413", "40014", "Einheit / Ziffernschritt", hex((v.cfg.unit << 8) | v.cfg.division))}
			${r("04", "416", "40017", "Eingänge", String(v.inputs))}${r("03/06", "417", "40018", "Ausgänge", String(v.outputs))}
			${[0, 1, 2].map((k) => r("03/16", `${418 + 2 * k}–${419 + 2 * k}`, `${40019 + 2 * k}`, `Grenzwert ${k + 1}`, String(v.cfg.setpoint[k]))).join("")}
			${[0, 1, 2].map((k) => r("03/16", `${438 + 2 * k}–${439 + 2 * k}`, `${40039 + 2 * k}`, `Hysterese ${k + 1}`, String(v.cfg.hysteresis[k]))).join("")}
			${r("03/16", "450–451", "40051", "Austausch R1/W1", String(v.exchange))}${r("03/16", "452–453", "–", "Simulierter A/D-Wert", v.signalSource ? String(v.raw) : "–")}
			${r("03/16", "464–465", "40065", "Kalibriergewicht", String(v.calWeight))}${r("03/16", "466–469", "40067", "Analog Anfang / Ende", `${v.cfg.analogZero} / ${v.cfg.analogFull}`)}
			${r("03/16", "472–473", "40073", "Tara-Vorgabe", String(v.presetTare))}
			${r("03/16", "474–499", "–", "Einstellungen (Seite Parameter)", "…")}
			${r("04", "420", "–", "Befehlsergebnis", String(v.result))}${r("04", "421", "–", "Erweiterter Status", hex(v.ext))}
			${r("04", "422–423", "–", "A/D-Wert", String(v.raw))}${r("04", "424–425", "–", "Signal mV/V × 100000", String(v.signal))}
			${r("04", "426–429", "–", "Kalibrierung Nullpunkt / Spanne", `${v.calZero} / ${v.calSpan}`)}${r("04", "430", "–", "Analogwert µA bzw. mV", String(v.analog))}
			${r("04", "432–435", "–", "Brutto / Netto mit Vorzeichen", `${v.gross} / ${v.net}`)}${r("04", "436–439", "–", "Nullstellung / Tara", `${v.zeroOffset} / ${v.tare}`)}
			</tbody></table>`;
		(this.main.querySelector("#send") as HTMLButtonElement).onclick = () => {
			const code = Number((this.main.querySelector("#code") as HTMLInputElement).value);
			const ex = Number((this.main.querySelector("#ex") as HTMLInputElement).value);
			void this.cmd(code, code >= 6501 && code <= 6582 ? { exchange: ex } : undefined);
		};
	}
}
