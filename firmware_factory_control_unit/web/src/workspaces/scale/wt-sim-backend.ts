// The offline WT-40 (wt-standalone.ts): the transmitter logic of weighing.cpp as its TypeScript twin, the A/D
// value from the simulated plant. Not part of the FCU web app, which reads the firmware's registers instead.
import { CMD, WeighingTransmitter, type Calibration, type Config } from "./wt-core.ts";
import type { CommandArgs, WtBackend, WtView } from "./wt-device.ts";
import { Plant, type PlantState } from "./wt-plant.ts";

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
