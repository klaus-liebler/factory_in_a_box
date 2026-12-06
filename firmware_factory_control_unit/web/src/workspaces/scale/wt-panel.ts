// The front panel of the WT-40: 6-digit 7-segment display, 10 LEDs, 4 keys - and its menu logic, modelled
// on the documented operation of a DIN-rail weighing transmitter (weight display, zero/tare keys, setpoint
// quick menu, setup menu with theoretical and real calibration, mV/V test). Everything it changes goes
// through the WtDevice (registers): the panel is just another client of the register block, like a PLC.
//
// Keys (short / long 2 s; in menus):
//   K1 "→0←"   zero                 /  -                 /  Esc, back
//   K2 "T"     tare                 /  clear tare        /  ◄ previous item, next digit to the left
//   K3 "B/N"   gross <-> net        /  mV/V test         /  ▲ next item, digit + 1
//   K4 "↵"     setpoint menu        /  -                 /  enter, confirm
//   K1 + K4 together: setup menu
import { CMD, DIVISIONS, Ext, Res, St, decimals, type Config } from "./wt-core.ts";
import type { WtDevice, WtView } from "./wt-device.ts";

export type Key = "k1" | "k2" | "k3" | "k4";
export const LONG_S = 2;

export interface Leds { net: boolean; zero: boolean; stable: boolean; kg: boolean; g: boolean; o1: boolean; o2: boolean; o3: boolean; i1: boolean; i2: boolean }
export interface Disp { text: string; cursor?: number; blink?: boolean; leds: Leds; menu: boolean }

/** "12345" with 1 decimal -> "1234.5"; sign in front; at most 6 digits (else "oF"). */
export function fmtReg(v: number, dec: number): string {
	const neg = v < 0;
	let s = Math.abs(Math.round(v)).toString().padStart(dec + 1, "0");
	if (dec > 0) s = s.slice(0, -dec) + "." + s.slice(-dec);
	if (neg) s = "-" + s;
	return s.replace(".", "").length > 6 ? "  oF  " : s;
}

type Editor =
	| { kind: "num"; get: (v: WtView) => number; set: (c: Config, x: number) => void; dec: (v: WtView) => number; min: number; max: number }
	| { kind: "enum"; get: (v: WtView) => number; set: (c: Config, x: number) => void; opts: { v: number; code: string }[] };

interface Node {
	code: string;
	help: string;
	children?: Node[];
	edit?: Editor;
	/** live display instead of an editor (mV/V test, info) */
	show?: (v: WtView) => string;
	/** K4 runs it; returns the command result */
	action?: { code: number; askWeight?: boolean };
}

const wDec = (v: WtView) => decimals(v.cfg.division);
const num = (get: (c: Config) => number, set: (c: Config, x: number) => void, min: number, max: number, dec: number | ((v: WtView) => number) = 0): Editor =>
	({ kind: "num", get: (v) => get(v.cfg), set, min, max, dec: typeof dec === "number" ? () => dec : dec });
const en = (get: (c: Config) => number, set: (c: Config, x: number) => void, opts: [number, string][]): Editor =>
	({ kind: "enum", get: (v) => get(v.cfg), set, opts: opts.map(([v, code]) => ({ v, code })) });
const bits = (get: (c: Config) => number, set: (c: Config, x: number) => void, mask: number, shift: number) =>
	[(c: Config) => (get(c) & mask) >> shift, (c: Config, x: number) => set(c, (get(c) & ~mask) | (x << shift))] as const;

function outNode(k: 0 | 1 | 2): Node {
	const g = (c: Config) => c.outCfg[k], s = (c: Config, x: number) => { c.outCfg[k] = x; };
	return {
		code: `OUt ${k + 1}`, help: `Schaltausgang ${k + 1} einstellen`, children: [
			{ code: "tYPE", help: "Funktion: aus, Gewicht, Gewicht bei Stillstand, Sammelalarm, fernbedient", edit: en(...bits(g, s, 7, 0), [[0, "oFF"], [1, "GEW"], [2, "StAb"], [3, "ALArM"], [4, "rEMot"]]) },
			{ code: "SrC", help: "Vergleich mit Brutto oder Netto", edit: en(...bits(g, s, 0x10, 4), [[0, "GroSS"], [1, "nEt"]]) },
			{ code: "ContAc", help: "Schließer (no) oder Öffner (nc)", edit: en(...bits(g, s, 0x20, 5), [[0, "no"], [1, "nc"]]) },
			{ code: "dELAY", help: "Schaltverzögerung in Sekunden", edit: num(...bits(g, s, 0xff00, 8), 0, 255, 1) },
		],
	};
}

const IN_OPTS: [number, string][] = [[0, "nonE"], [1, "ZEro"], [2, "tArE"], [3, "tA-CL"], [4, "HoLd"]];

export const SETUP: Node[] = [
	{ code: "CALib", help: "Kalibrierung: Nennlast, Kennwert, Ziffernschritt, Nullpunkt, Kalibrieren mit Gewicht", children: [
		{ code: "FS", help: "Nennlast der Wägezelle(n) in ganzen g/kg (Datenblatt). Ändern verwirft eine Kalibrierung mit Gewicht.", edit: num((c) => c.fullScale, (c, x) => { c.fullScale = x; }, 1, 999999) },
		{ code: "SEnS", help: "Kennwert in mV/V vom Prüfprotokoll der Zelle (theoretische Kalibrierung)", edit: num((c) => c.sensitivity, (c, x) => { c.sensitivity = x; }, 50000, 700000, 5) },
		{ code: "diV", help: "Ziffernschritt d (kleinster Anzeigeschritt)", edit: en((c) => c.division, (c, x) => { c.division = x; }, [3, 4, 5, 6, 7, 8, 9, 10, 11, 12].map((i) => [i, String(DIVISIONS[i])])) },
		{ code: "Unit", help: "Einheit der Anzeige", edit: en((c) => c.unit, (c, x) => { c.unit = x; }, [[1, "g"], [0, "kg"]]) },
		{ code: "ZEro", help: "Nullpunkt kalibrieren: Waage leeren, warten bis ruhig, ↵", action: { code: CMD.CAL_ZERO } },
		{ code: "rEAL", help: "Kalibrieren mit Gewicht: Referenzgewicht auflegen, ↵, Gewicht eingeben, ↵", action: { code: CMD.CAL_REAL, askWeight: true } },
		{ code: "tHEor", help: "Kalibrierung mit Gewicht verwerfen: zurück zur theoretischen Kalibrierung (Kennwert)", action: { code: CMD.CAL_CANCEL } },
	] },
	{ code: "FiLtEr", help: "Filterstufe 0 (schnell, unruhig) … 9 (ruhig, träge, ca. 7 s)", edit: num((c) => c.filter, (c, x) => { c.filter = x; }, 0, 9) },
	{ code: "StAbiL", help: "Stillstandserkennung", children: [
		{ code: "St-rAn", help: "Stillstandsbereich in Ziffernschritten", edit: num((c) => c.stabRange, (c, x) => { c.stabRange = x; }, 1, 10) },
		{ code: "St-tiM", help: "Stillstandszeit in Sekunden", edit: num((c) => c.stabTime, (c, x) => { c.stabTime = x; }, 1, 30, 1) },
	] },
	{ code: "ZEr-P", help: "Nullstellen", children: [
		{ code: "0-rAnG", help: "Nullstellbereich: Summe aller Nullstellungen höchstens ± dieses Gewicht", edit: num((c) => c.zeroRange, (c, x) => { c.zeroRange = x; }, 0, 999999, wDec) },
		{ code: "0-trAC", help: "Nullnachführung in Ziffernschritten (0 = aus)", edit: num((c) => c.zeroTracking, (c, x) => { c.zeroTracking = x; }, 0, 5) },
		{ code: "0-on", help: "Einschalt-Nullstellen bis zu diesem Gewicht (0 = aus)", edit: num((c) => c.powerOnZero, (c, x) => { c.powerOnZero = x; }, 0, 999999, wDec) },
	] },
	{ code: "LiMit", help: "Höchstlast und Unterlast", children: [
		{ code: "MAX", help: "Höchstlast: Überlast „OL“ ab Höchstlast + 9 d", edit: num((c) => c.maxCapacity, (c, x) => { c.maxCapacity = x; }, 0, 999999, wDec) },
		{ code: "Und-L", help: "Unterlast „UL“ unter − diesem Gewicht", edit: num((c) => c.underload, (c, x) => { c.underload = x; }, 0, 999999, wDec) },
	] },
	{ code: "OUtPut", help: "Schaltausgänge 1–3", children: [outNode(0), outNode(1), outNode(2)] },
	{ code: "InPut", help: "Funktionen der Eingänge", children: [
		{ code: "in 1", help: "Eingang 1", edit: en(...bits((c) => c.inCfg, (c, x) => { c.inCfg = x; }, 0x0f, 0), IN_OPTS) },
		{ code: "in 2", help: "Eingang 2", edit: en(...bits((c) => c.inCfg, (c, x) => { c.inCfg = x; }, 0xf0, 4), IN_OPTS) },
	] },
	{ code: "AnALoG", help: "Analogausgang", children: [
		{ code: "tYPE", help: "Bereich", edit: en(...bits((c) => c.analogCfg, (c, x) => { c.analogCfg = x; }, 0x0f, 0), [[0, "4-20"], [1, "0-20"], [2, "0-10"], [3, "0-5"]]) },
		{ code: "SrC", help: "Brutto oder Netto", edit: en(...bits((c) => c.analogCfg, (c, x) => { c.analogCfg = x; }, 0x10, 4), [[0, "GroSS"], [1, "nEt"]]) },
		{ code: "Lo", help: "Gewicht bei 4 mA (0 mA/0 V)", edit: num((c) => c.analogZero, (c, x) => { c.analogZero = x; }, -99999, 999999, wDec) },
		{ code: "Hi", help: "Gewicht bei 20 mA (10 V/5 V)", edit: num((c) => c.analogFull, (c, x) => { c.analogFull = x; }, -99999, 999999, wDec) },
	] },
	{ code: "tESt", help: "Prüfen", children: [
		{ code: "Uin", help: "Messsignal der Wägezelle in mV/V (leer: Nullsignal, mit Nennlast: Kennwert)", show: (v) => fmtReg(v.signal, 5) },
		{ code: "AnOut", help: "Analogausgang in mA bzw. V", show: (v) => fmtReg(Math.round(v.analog / 10), 2) },
	] },
	{ code: "inFo", help: "Geräteinformation", children: [
		{ code: "FW", help: "Firmware-Version", show: () => "F 1.00" },
		{ code: "CAL", help: "Art der Kalibrierung", show: (v) => (v.ext & Ext.RealCal ? " rEAL" : "tHEor") },
	] },
	{ code: "StorE", help: "Einstellungen dauerhaft speichern (Befehl 99)", action: { code: CMD.STORE } },
];

export const SETPOINTS: Node[] = [1, 2, 3].flatMap((n) => [
	{ code: `SP ${n}`, help: `Grenzwert ${n}`, edit: num((c) => c.setpoint[n - 1], (c, x) => { c.setpoint[n - 1] = x; }, -99999, 999999, wDec) },
	{ code: `HYS ${n}`, help: `Hysterese ${n}`, edit: num((c) => c.hysteresis[n - 1], (c, x) => { c.hysteresis[n - 1] = x; }, 0, 999999, wDec) },
]);

const RESULT_CODE: Record<number, string> = { [Res.Ok]: " donE", [Res.NoStability]: "no-StA", [Res.Alarm]: "Er-ALr", [Res.CalRejected]: "ErCAL", [Res.Unknown]: "Er-Cnd", [Res.BadValue]: "Er-UAL", [Res.StoreFailed]: "Er-SAU" };

type Mode =
	| { m: "weight" }
	| { m: "mvtest" }
	| { m: "menu"; path: Node[][]; idx: number[]; root: "setup" | "sp" }
	| { m: "edit"; node: Node; digits?: string[]; cur?: number; optIdx?: number; weight?: boolean }
	| { m: "show"; node: Node }
	| { m: "action"; node: Node }
	| { m: "busy" }
	| { m: "store?" };

export class WtPanel {
	private mode: Mode = { m: "weight" };
	private back: Mode | null = null;
	private msg: { text: string; until: number } | null = null;
	private held = new Map<Key, number>();
	private longDone = new Set<Key>();
	private combo = false;
	private showGross = false;
	private t = 0;

	constructor(private readonly dev: WtDevice) {}

	get v(): WtView { return this.dev.view; }

	key(k: Key, down: boolean): void {
		if (down) {
			if (this.held.has(k)) return;
			this.held.set(k, 0);
			if (this.held.has("k1") && this.held.has("k4")) { this.combo = true; this.enterSetup(); }
			return;
		}
		const was = this.held.get(k);
		this.held.delete(k);
		if (was === undefined) return;
		if (this.combo) { if (this.held.size === 0) this.combo = false; return; }
		if (this.longDone.delete(k)) return;
		this.short(k);
	}

	tick(dt: number): void {
		this.t += dt;
		if (this.msg && this.t > this.msg.until) this.msg = null;
		for (const [k, h] of this.held) {
			this.held.set(k, h + dt);
			if (h + dt >= LONG_S && !this.longDone.has(k) && !this.combo) { this.longDone.add(k); this.long(k); }
		}
	}

	private flash(text: string, s = 1.5): void { this.msg = { text, until: this.t + s }; }

	private enterSetup(): void {
		this.mode = { m: "menu", path: [SETUP], idx: [0], root: "setup" };
		this.flash("SEtUP", 0.8);
	}

	private short(k: Key): void {
		const md = this.mode;
		if (this.msg) this.msg = null;
		switch (md.m) {
			case "weight":
				if (k === "k1") this.run(CMD.ZERO);
				if (k === "k2") this.run(CMD.TARE);
				if (k === "k3") { if (this.v.status & St.NetMode) this.showGross = !this.showGross; else this.flash("no-tAr"); }
				if (k === "k4") this.mode = { m: "menu", path: [SETPOINTS], idx: [0], root: "sp" };
				return;
			case "mvtest": this.mode = { m: "weight" }; return;
			case "busy": return;
			case "store?":
				if (k === "k4") { this.mode = { m: "weight" }; this.run(CMD.STORE); }
				if (k === "k1") this.mode = { m: "weight" };
				return;
			case "show": if (k === "k1" || k === "k4") this.mode = this.back ?? { m: "weight" }; return;
			case "action": {
				if (k === "k1") { this.mode = this.back ?? { m: "weight" }; return; }
				if (k !== "k4") return;
				const a = md.node.action!;
				if (a.askWeight) this.startEdit(md.node, true);
				else this.run(a.code, undefined, this.back);
				return;
			}
			case "menu": {
				const list = md.path[md.path.length - 1];
				const i = md.idx[md.idx.length - 1];
				if (k === "k3") md.idx[md.idx.length - 1] = (i + 1) % list.length;
				if (k === "k2") md.idx[md.idx.length - 1] = (i + list.length - 1) % list.length;
				if (k === "k1") {
					md.path.pop(); md.idx.pop();
					if (md.path.length === 0) this.leaveMenu(md.root);
				}
				if (k === "k4") {
					const n = list[i];
					this.back = md;
					if (n.children) { md.path.push(n.children); md.idx.push(0); }
					else if (n.edit) this.startEdit(n, false);
					else if (n.show) this.mode = { m: "show", node: n };
					else if (n.action) this.mode = { m: "action", node: n };
				}
				return;
			}
			case "edit": this.editKey(md, k); return;
		}
	}

	private long(k: Key): void {
		if (this.mode.m !== "weight") return;
		if (k === "k2") this.run(CMD.TARE_CLEAR);
		if (k === "k3") this.mode = { m: "mvtest" };
	}

	private leaveMenu(root: "setup" | "sp"): void {
		this.mode = { m: "weight" };
		if (this.v.ext & Ext.NotStored) this.mode = { m: "store?" };
		else if (root === "setup") this.flash(" End", 0.8);
	}

	private startEdit(node: Node, weight: boolean): void {
		const v = this.v;
		if (weight) {
			// calibration weight: proposed = the weight shown now
			const dec = decimals(v.cfg.division);
			const digits = Math.abs(v.gross).toString().padStart(6, "0").slice(-6).split("");
			this.mode = { m: "edit", node, digits, cur: 5, weight: true };
			void dec;
			return;
		}
		const e = node.edit!;
		if (e.kind === "enum") {
			const cur = e.get(v);
			this.mode = { m: "edit", node, optIdx: Math.max(0, e.opts.findIndex((o) => o.v === cur)) };
		} else {
			const x = e.get(v);
			const s = Math.abs(x).toString().padStart(6, "0").slice(-6).split("");
			if (x < 0) s[0] = "-";
			this.mode = { m: "edit", node, digits: s, cur: 5 };
		}
	}

	private editKey(md: Extract<Mode, { m: "edit" }>, k: Key): void {
		const e = md.node.edit;
		if (k === "k1") { this.mode = this.back ?? { m: "weight" }; return; }
		if (md.optIdx !== undefined && e?.kind === "enum") {
			if (k === "k3") md.optIdx = (md.optIdx + 1) % e.opts.length;
			if (k === "k2") md.optIdx = (md.optIdx + e.opts.length - 1) % e.opts.length;
			if (k === "k4") this.apply(e, e.opts[md.optIdx].v);
			return;
		}
		const d = md.digits!;
		if (k === "k2") md.cur = (md.cur! + 5) % 6;
		if (k === "k3") {
			const c = d[md.cur!];
			const signed = md.cur === 0 && !md.weight && e?.kind === "num" && e.min < 0;
			d[md.cur!] = c === "-" ? "0" : c === "9" ? (signed ? "-" : "0") : String(Number(c) + 1);
		}
		if (k === "k4") {
			const neg = d[0] === "-";
			const x = Number(d.map((c) => (c === "-" ? "0" : c)).join("")) * (neg ? -1 : 1);
			if (md.weight) { this.run(CMD.CAL_REAL, { calWeight: x }, this.back); return; }
			if (e?.kind === "num") {
				if (x < e.min || x > e.max) { this.flash("Er-UAL"); return; }
				this.apply(e, x);
			}
		}
	}

	private apply(e: Editor, x: number): void {
		const back = this.back ?? { m: "weight" as const };
		this.mode = { m: "busy" };
		this.dev.setConfig((c) => e.set(c, x)).then(
			() => { this.mode = back; this.flash(" donE", 0.6); },
			() => { this.mode = back; this.flash("Er-UAL"); },
		);
	}

	private run(code: number, args?: { calWeight?: number }, after: Mode | null = null): void {
		const back = after ?? { m: "weight" as const };
		this.mode = { m: "busy" };
		this.dev.command(code, args).then((r) => {
			this.mode = back;
			let t = RESULT_CODE[r] ?? `Er ${r}`;
			if (r === Res.OutOfRange) t = code === CMD.TARE ? "Er-tAr" : " Er-0";
			if (r === Res.Ok && code === CMD.STORE) t = "StorEd";
			if (r === Res.Ok && (code === CMD.ZERO || code === CMD.TARE || code === CMD.TARE_CLEAR)) return; // the display says it
			this.flash(t);
		}, () => { this.mode = back; this.flash("Er-Con"); });
	}

	// ------------------------------------------------------------ display
	display(): Disp {
		const v = this.v;
		const dec = decimals(v.cfg.division);
		const netShown = (v.status & St.NetMode) !== 0 && !this.showGross;
		const leds: Leds = {
			net: netShown, zero: (v.status & St.CenterZero) !== 0, stable: (v.status & St.Stable) !== 0, kg: v.cfg.unit === 0, g: v.cfg.unit === 1,
			o1: (v.outputs & 1) !== 0, o2: (v.outputs & 2) !== 0, o3: (v.outputs & 4) !== 0, i1: (v.inputs & 1) !== 0, i2: (v.inputs & 2) !== 0,
		};
		const menuLeds = { ...leds, net: false, zero: false, stable: false };
		if (!v.online) return { text: "-Con-", leds: menuLeds, menu: false };
		if (this.msg) return { text: this.msg.text, leds: this.mode.m === "weight" ? leds : menuLeds, menu: this.mode.m !== "weight" };
		const md = this.mode;
		switch (md.m) {
			case "weight": {
				if (v.status & St.CellError) return { text: "ErCEL", leds, menu: false };
				if (v.status & St.AdError) return { text: " ErAd", leds, menu: false };
				if (v.status & St.MaxExceeded) return { text: "  OL", leds, menu: false };
				if (v.ext & Ext.Underload) return { text: "  UL", leds, menu: false };
				return { text: fmtReg(netShown ? v.net : v.gross, dec), leds, menu: false };
			}
			case "mvtest": return { text: fmtReg(v.signal, 5), leds: menuLeds, menu: true };
			case "busy": return { text: "------", leds: menuLeds, menu: true };
			case "store?": return { text: "StorE?", leds: menuLeds, menu: true, blink: true };
			case "show": return { text: md.node.show!(v), leds: menuLeds, menu: true };
			case "action": return md.node.action!.askWeight || md.node.action!.code === CMD.CAL_ZERO
				? { text: fmtReg(v.gross, dec), leds: { ...menuLeds, stable: leds.stable }, menu: true, blink: Math.floor(this.t * 2) % 2 === 0 }
				: { text: md.node.code + "?", leds: menuLeds, menu: true };
			case "menu": {
				const n = md.path[md.path.length - 1][md.idx[md.idx.length - 1]];
				return { text: n.code, leds: menuLeds, menu: true };
			}
			case "edit": {
				const e = md.node.edit;
				if (md.optIdx !== undefined && e?.kind === "enum") return { text: e.opts[md.optIdx].code, leds: menuLeds, menu: true, blink: true };
				const d = md.digits!;
				const dd = md.weight ? dec : e?.kind === "num" ? e.dec(v) : 0;
				let text = d.join("");
				if (dd > 0) text = text.slice(0, 6 - dd) + "." + text.slice(6 - dd);
				return { text, leds: menuLeds, menu: true, cursor: md.cur };
			}
		}
	}

	/** What the keys do right now (shown under the device). */
	hint(): string {
		const md = this.mode;
		switch (md.m) {
			case "weight": return "→0← Nullstellen · T Tarieren (lang: Tara löschen) · B/N Brutto/Netto (lang: mV/V-Test) · ↵ Grenzwerte · →0← + ↵ zusammen: Setup";
			case "mvtest": return "mV/V-Test: Messsignal der Wägezelle. Beliebige Taste: zurück.";
			case "busy": return "Befehl läuft – wartet ggf. auf Stillstand (max. 3 s).";
			case "store?": return "Einstellungen geändert: ↵ speichern (Befehl 99), →0← ohne Speichern zurück.";
			case "show": return `${md.node.help}. →0← oder ↵: zurück.`;
			case "action": return `${md.node.help}. →0←: zurück.`;
			case "menu": {
				const n = md.path[md.path.length - 1][md.idx[md.idx.length - 1]];
				return `${n.code}: ${n.help}. ▲/◄ blättern · ↵ öffnen · →0← zurück`;
			}
			case "edit": return md.optIdx !== undefined
				? `${md.node.code}: ▲/◄ Auswahl · ↵ übernehmen · →0← abbrechen`
				: md.weight ? "Gewicht des Referenzgewichts eingeben: ◄ Stelle wählen · ▲ Ziffer + 1 · ↵ kalibrieren · →0← abbrechen"
				: `${md.node.code}: ${md.node.help}. ◄ Stelle · ▲ Ziffer + 1 · ↵ übernehmen · →0← abbrechen`;
		}
	}

	isHeld(k: Key): boolean { return this.held.has(k); }

	/** Blink phase for cursor and prompts. */
	get phase(): boolean { return Math.floor(this.t * 3) % 2 === 0; }
}
