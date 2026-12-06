// The WT-40 as the user interface sees it: a snapshot of its registers (WtView) and the writes it takes
// (WtBackend). Two backends: the FCU's register block 400..499 over the WebSocket (wt-ws-backend.ts) and
// the offline simulation (WtSimBackend below: the TypeScript twin plus the plant, behaving like
// src/features/weighing/weighing.cpp). WtDevice polls the backend and tells its listeners.
import { CMD, Res, WeighingTransmitter, defaultConfig, type Calibration, type Config } from "./wt-core.ts";
import { Plant, type PlantState } from "./wt-plant.ts";

export interface WtView {
	online: boolean;
	status: number; ext: number;
	gross: number; net: number; // register integers, signed
	raw: number; signal: number; analog: number;
	outputs: number; inputs: number;
	result: number;
	calZero: number; calSpan: number;
	zeroOffset: number; tare: number;
	exchange: number; calWeight: number; presetTare: number;
	signalSource: number; faults: number; terminals: number;
	cfg: Config;
	/** the plant, when this backend simulates one (offline, or the FCU with signal source "Simulation") */
	t: number; // seconds, for the trend
}

export interface CommandArgs { calWeight?: number; presetTare?: number; exchange?: number }

export interface WtBackend {
	readonly kind: "sim" | "fcu";
	read(): Promise<WtView>;
	command(code: number, args?: CommandArgs): Promise<void>;
	setConfig(c: Config): Promise<void>;
	setTerminals(bits: number): Promise<void>;
	setFaults(bits: number): Promise<void>;
	setSignalSource(source: number): Promise<void>;
	setSimulatedRaw(raw: number): Promise<void>;
	setRemoteOutputs(bits: number): Promise<void>;
}

export const emptyView = (): WtView => ({
	online: false, status: 0, ext: 0, gross: 0, net: 0, raw: 0, signal: 0, analog: 0, outputs: 0, inputs: 0, result: 0,
	calZero: 0, calSpan: 0, zeroOffset: 0, tare: 0, exchange: 0, calWeight: 0, presetTare: 0, signalSource: 0, faults: 0, terminals: 0,
	cfg: defaultConfig(), t: 0,
});

const STORE_KEY = "wt40.sim.v1";

/** The offline WT-40: the transmitter as weighing.cpp drives it, the A/D value from the plant. */
export class WtSimBackend implements WtBackend {
	readonly kind = "sim";
	wt: WeighingTransmitter;
	plant = new Plant();
	private terminals = 0;
	private faults = 0;
	private remote = 0;
	private exchange = 0;
	private calWeight = 0;
	private presetTare = 0;
	private lastCal: Calibration;
	private t = 0;
	log: (text: string) => void = () => undefined;

	constructor() {
		let saved: { cfg: Config; cal: Calibration; plant?: PlantState } | null = null;
		try { saved = JSON.parse(localStorage.getItem(STORE_KEY) ?? "null"); } catch { saved = null; }
		this.wt = saved ? new WeighingTransmitter(saved.cfg, saved.cal) : new WeighingTransmitter();
		if (saved?.plant) Object.assign(this.plant.s, saved.plant, { on: {} });
		this.lastCal = { ...this.wt.cal };
		this.plant.onEvent = (t) => this.log(t);
	}

	/** "SD card": settings, calibration and the (secret) state of the cell survive a reload. */
	private store(): void {
		try { localStorage.setItem(STORE_KEY, JSON.stringify({ cfg: this.wt.cfg, cal: this.wt.cal, plant: { ...this.plant.s, on: {} } })); } catch { /* private mode */ }
	}

	/** Factory state: settings, calibration and load cell as delivered. */
	factoryReset(): void {
		try { localStorage.removeItem(STORE_KEY); } catch { /* egal */ }
		this.wt = new WeighingTransmitter();
		this.lastCal = { ...this.wt.cal };
		const on = this.plant.s.on;
		this.plant = new Plant();
		this.plant.s.on = on;
		this.plant.onEvent = (t) => this.log(t);
	}

	/** Power cycle: the transmitter starts again from its stored settings (tare and zero settings lost). */
	powerCycle(): void {
		let saved: { cfg: Config; cal: Calibration } | null = null;
		try { saved = JSON.parse(localStorage.getItem(STORE_KEY) ?? "null"); } catch { saved = null; }
		this.wt = saved ? new WeighingTransmitter(saved.cfg, saved.cal) : new WeighingTransmitter();
		this.lastCal = { ...this.wt.cal };
	}

	tick(dtMs: number): void {
		this.t += dtMs / 1000;
		const raw = this.plant.step(dtMs);
		this.wt.cycle({ raw, faults: this.faults, terminals: this.terminals, remoteOutputs: this.remote, dtMs });
		if (JSON.stringify(this.wt.cal) !== JSON.stringify(this.lastCal)) { this.lastCal = { ...this.wt.cal }; this.store(); this.wt.notStored = false; }
		if (this.wt.calWeightCleared) { this.wt.calWeightCleared = false; this.calWeight = 0; }
	}

	view(): WtView {
		const o = this.wt.out;
		return {
			online: true, status: o.status, ext: o.ext | 0x10, gross: o.gross, net: o.net, raw: o.raw, signal: o.signal, analog: o.analog,
			outputs: o.outputs, inputs: o.inputs, result: this.wt.result, calZero: this.wt.cal.zero, calSpan: this.wt.cal.span,
			zeroOffset: o.zeroOffset, tare: o.tare, exchange: this.exchange, calWeight: this.calWeight, presetTare: this.presetTare,
			signalSource: 1, faults: this.faults, terminals: this.terminals, cfg: structuredClone(this.wt.cfg), t: this.t,
		};
	}

	async read(): Promise<WtView> { return this.view(); }
	async command(code: number, a: CommandArgs = {}): Promise<void> {
		if (a.calWeight !== undefined) this.calWeight = a.calWeight;
		if (a.presetTare !== undefined) this.presetTare = a.presetTare;
		if (a.exchange !== undefined) this.exchange = a.exchange;
		this.wt.command(code, { exchange: this.exchange, calWeight: this.calWeight, presetTare: this.presetTare });
		if (code === CMD.STORE) this.store();
		if (code >= 6501 && code <= 6582) this.exchange = this.wt.exchangeValue;
	}
	async setConfig(c: Config): Promise<void> { if (!this.wt.setConfig(c)) throw new Error("Wert außerhalb des zulässigen Bereichs"); }
	async setTerminals(bits: number): Promise<void> { this.terminals = bits; }
	async setFaults(bits: number): Promise<void> { this.faults = bits; }
	async setSignalSource(): Promise<void> { /* offline always simulated */ }
	async setSimulatedRaw(): Promise<void> { /* the plant feeds directly */ }
	async setRemoteOutputs(bits: number): Promise<void> { this.remote = bits; }
}

export type Listener = (v: WtView) => void;

/** Polls the backend and keeps the latest view; commands that wait for stability resolve with their result. */
export class WtDevice {
	view: WtView = emptyView();
	private listeners = new Set<Listener>();
	/** a trend sample per poll */
	history: { t: number; gross: number; net: number; raw: number; stable: boolean; outputs: number }[] = [];
	events: { t: Date; text: string }[] = [];

	constructor(readonly backend: WtBackend) {
		if (backend instanceof WtSimBackend) backend.log = (t) => this.log(t);
	}

	listen(l: Listener): () => void { this.listeners.add(l); l(this.view); return () => this.listeners.delete(l); }
	log(text: string): void { this.events.unshift({ t: new Date(), text }); if (this.events.length > 200) this.events.pop(); }

	async poll(): Promise<void> {
		try { this.view = await this.backend.read(); }
		catch { this.view = { ...this.view, online: false }; }
		const v = this.view;
		this.history.push({ t: v.t, gross: v.gross, net: v.net, raw: v.raw, stable: (v.status & (1 << 11)) !== 0, outputs: v.outputs });
		if (this.history.length > 3000) this.history.splice(0, this.history.length - 3000);
		for (const l of this.listeners) l(v);
	}

	/** Sends a command and waits (at most 4 s) until it is no longer running; returns WtCommandResult. */
	async command(code: number, args?: CommandArgs): Promise<number> {
		await this.backend.command(code, args);
		const t0 = performance.now();
		for (;;) {
			await new Promise((r) => setTimeout(r, 60));
			await this.poll();
			if (this.view.result !== Res.Busy || performance.now() - t0 > 4000) break;
		}
		this.log(`Befehl ${code}: ${RESULT_TEXT[this.view.result] ?? this.view.result}`);
		return this.view.result;
	}

	async setConfig(patch: (c: Config) => void): Promise<void> {
		const c = structuredClone(this.view.cfg);
		patch(c);
		await this.backend.setConfig(c);
		await this.poll();
	}
}

export const RESULT_TEXT: Record<number, string> = {
	0: "ausgeführt", 1: "läuft (wartet auf Stillstand)", 2: "kein Stillstand", 3: "außerhalb des Bereichs", 4: "Störung steht an",
	5: "Kalibrierung abgelehnt", 6: "unbekannter Befehl", 7: "Wert ungültig", 8: "Speichern fehlgeschlagen",
};
