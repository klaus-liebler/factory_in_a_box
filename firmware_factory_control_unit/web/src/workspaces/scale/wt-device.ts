// The WT-40 as the user interface sees it: a snapshot of its registers (WtView) and the writes it takes
// (WtBackend). Two backends: the FCU's register block 400..499 over the WebSocket (wt-ws-backend.ts) and
// the offline simulation (wt-sim-backend.ts: the TypeScript twin plus the plant, behaving like
// src/features/weighing/weighing.cpp; only the offline single file bundles it). WtDevice polls the backend
// and tells its listeners.
import { Res, defaultConfig, type Config } from "./wt-core.ts";
import type { Plant } from "./wt-plant.ts";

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
	/** offline simulation only: the plant it computes, its clock and the device's power and factory reset */
	readonly plant?: Plant;
	tick?(dtMs: number): void;
	powerCycle?(): void;
	factoryReset?(): void;
	log?: (text: string) => void;
}

export const emptyView = (): WtView => ({
	online: false, status: 0, ext: 0, gross: 0, net: 0, raw: 0, signal: 0, analog: 0, outputs: 0, inputs: 0, result: 0,
	calZero: 0, calSpan: 0, zeroOffset: 0, tare: 0, exchange: 0, calWeight: 0, presetTare: 0, signalSource: 0, faults: 0, terminals: 0,
	cfg: defaultConfig(), t: 0,
});

export type Listener = (v: WtView) => void;

/** Polls the backend and keeps the latest view; commands that wait for stability resolve with their result. */
export class WtDevice {
	view: WtView = emptyView();
	private listeners = new Set<Listener>();
	/** a trend sample per poll */
	history: { t: number; gross: number; net: number; raw: number; stable: boolean; outputs: number }[] = [];
	events: { t: Date; text: string }[] = [];

	constructor(readonly backend: WtBackend) {
		if (backend.kind === "sim") backend.log = (t) => this.log(t);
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
