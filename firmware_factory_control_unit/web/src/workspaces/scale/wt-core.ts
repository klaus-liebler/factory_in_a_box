// The weighing transmitter WT-40 (docs/waegetransmitter.md): from the A/D raw value of the load cell to
// gross/net weight, status word, zero/tare, calibration, filter, stability, setpoints and analog output.
// The firmware runs the same logic in C++ (src/features/weighing/weighing_transmitter.hpp); this twin
// drives the offline simulator. Both are checked against the same scenarios (wt-core.test.ts and
// tests/host/weighing_transmitter_test.cpp): keep them in step.
//
// All weights inside are in the transmitter's unit (g or kg) as floating point; the registers carry
// integers without the decimal point (as the modelled device): value = weight * 10^decimals(division).

/** 1 mV/V at the HX711's gain 128 (input range +-0.5 * AVDD / 128): 2^23 counts per 3.90625 mV/V. */
export const COUNTS_PER_MV_V = 2147483.648;
/** The A/D's end stops (24 bit two's complement): a reading this close counts as out of range. */
export const AD_LIMIT = 8_380_000;

/** Division index (as the modelled device: 0 = 100 ... 18 = 0.0001) -> step. */
export const DIVISIONS = [100, 50, 20, 10, 5, 2, 1, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 0.0005, 0.0002, 0.0001];
export const DIV_MIN = 3, DIV_MAX = 12;
/** Settling time of the filter levels in seconds (moving average over this time). */
export const FILTER_S = [0.05, 0.15, 0.26, 0.425, 0.85, 1.7, 2.5, 4.0, 6.0, 7.0];

export const enum St { CellError = 1 << 0, AdError = 1 << 1, MaxExceeded = 1 << 2, Over110 = 1 << 3, GrossRange = 1 << 4, NetRange = 1 << 5, GrossNeg = 1 << 7, NetNeg = 1 << 8, NetMode = 1 << 10, Stable = 1 << 11, CenterZero = 1 << 12, RefMissing = 1 << 15 }
export const enum Ext { Underload = 1 << 0, Hold = 1 << 1, Busy = 1 << 2, RealCal = 1 << 3, Simulation = 1 << 4, NotStored = 1 << 5 }
export const enum Res { Ok = 0, Busy = 1, NoStability = 2, OutOfRange = 3, Alarm = 4, CalRejected = 5, Unknown = 6, BadValue = 7, StoreFailed = 8 }
export const enum Fault { Excitation = 1, SignalOpen = 2, SignalShort = 4, Reversed = 8 }
export const enum OutType { Off = 0, Weight = 1, Stable = 2, Alarm = 3, Remote = 4 }
export const enum InFun { None = 0, Zero = 1, Tare = 2, TareClear = 3, Hold = 4 }

export const CMD = { TARE: 7, ZERO: 8, TARE_CLEAR: 9, STORE: 99, CAL_ZERO: 100, CAL_REAL: 101, CAL_CANCEL: 104, PRESET_TARE: 130 } as const;

export interface Config {
	fullScale: number; // whole units
	sensitivity: number; // mV/V * 100000
	division: number; // index into DIVISIONS
	unit: number; // 0 kg, 1 g
	maxCapacity: number; // register integer, 0 = full scale
	filter: number; // 0..9
	stabRange: number; // divisions 1..10
	stabTime: number; // 0.1 s, 1..30
	zeroRange: number; // register integer
	zeroTracking: number; // divisions 0..5
	powerOnZero: number; // register integer, 0 = off
	underload: number; // register integer
	setpoint: [number, number, number]; // register integers
	hysteresis: [number, number, number];
	outCfg: [number, number, number]; // bits 0..2 type, 4 net, 5 NC, 8..15 delay 0.1 s
	inCfg: number; // bits 0..3 input 1, 4..7 input 2
	analogCfg: number; // bits 0..3 range, 4 net
	analogZero: number; // register integers
	analogFull: number;
}

export interface Calibration {
	zero: number; // raw counts of the empty scale
	span: number; // raw counts for the full scale
	real: boolean; // span from a reference weight (else from the sensitivity)
}

export function defaultConfig(): Config {
	return {
		fullScale: 1000, sensitivity: 200000, division: 9, unit: 1, maxCapacity: 10000, filter: 4, stabRange: 2, stabTime: 10,
		zeroRange: 200, zeroTracking: 0, powerOnZero: 0, underload: 200,
		setpoint: [2000, 5000, 0], hysteresis: [100, 100, 0],
		outCfg: [OutType.Weight, OutType.Weight, OutType.Alarm], inCfg: InFun.Zero | (InFun.Tare << 4), analogCfg: 0,
		analogZero: 0, analogFull: 10000,
	};
}

export const theoreticalSpan = (sensitivity: number): number => Math.round((sensitivity * COUNTS_PER_MV_V) / 100000);
export const defaultCalibration = (c: Config = defaultConfig()): Calibration => ({ zero: 0, span: theoreticalSpan(c.sensitivity), real: false });

/** Decimals of a division (0.5 -> 1, 0.05 -> 2, 5 -> 0). */
export function decimals(division: number): number {
	const d = DIVISIONS[division];
	let n = 0;
	while (n < 6 && Math.abs(Math.round(d * 10 ** n) - d * 10 ** n) > 1e-9) n++;
	return n;
}

/** The checks of a setting (as the registers' ranges); null: fine. */
export function validConfig(c: Config): boolean {
	const int = (v: number, lo: number, hi: number) => Number.isInteger(v) && v >= lo && v <= hi;
	return int(c.fullScale, 1, 999999) && int(c.sensitivity, 50000, 700000) && int(c.division, DIV_MIN, DIV_MAX) && int(c.unit, 0, 1) &&
		int(c.maxCapacity, 0, 99_999_999) && int(c.filter, 0, 9) && int(c.stabRange, 1, 10) && int(c.stabTime, 1, 30) &&
		int(c.zeroRange, 0, 99_999_999) && int(c.zeroTracking, 0, 5) && int(c.powerOnZero, 0, 99_999_999) && int(c.underload, 0, 99_999_999) &&
		c.outCfg.every((o) => int(o, 0, 0xffff) && (o & 7) <= 4) && int(c.inCfg & 15, 0, 4) && int((c.inCfg >> 4) & 15, 0, 4) && int(c.analogCfg & 15, 0, 3);
}

export interface CycleInput {
	/** A/D value of the load cell (null: no valid reading, e.g. HX711 silent). */
	raw: number | null;
	faults: number; // Fault bits
	terminals: number; // input terminals, bit 0/1
	remoteOutputs: number; // OUTS as written from outside (only bits of remote outputs count)
	dtMs: number;
}

export interface CycleOutput {
	status: number;
	ext: number;
	gross: number; // register integers, signed
	net: number;
	raw: number;
	signal: number; // mV/V * 100000
	outputs: number;
	analog: number; // uA or mV
	inputs: number;
	zeroOffset: number;
	tare: number;
}

const RING = 160; // 7 s at 50 ms + margin
const STAB_RING = 64;

export class WeighingTransmitter {
	cfg: Config;
	cal: Calibration;
	/** sum of all zero settings since the calibration (units) */
	zeroOffset = 0;
	tare = 0;
	netMode = false;
	result: number = Res.Ok;
	notStored = false;

	private ring = new Float64Array(RING);
	private ringN = 0;
	private ringPos = 0;
	private filterLen = 0;
	private stab = new Float64Array(STAB_RING);
	private stabN = 0;
	private stabPos = 0;
	private filtered = 0;
	private gross = 0; // unrounded, units
	private stable = false;
	private pending = 0;
	private pendingMs = 0;
	private calWeight = 0;
	private presetTare = 0;
	private exchange = 0;
	private lastTerminals = 0;
	private outState = [false, false, false];
	private outCand = [false, false, false];
	private outTimer = [0, 0, 0];
	private powerOnDone = false;
	private powerOnMs = 0;
	private held: { gross: number; net: number } | null = null;
	private lastIn: CycleInput | null = null;
	out: CycleOutput;

	constructor(cfg: Config = defaultConfig(), cal?: Calibration) {
		this.cfg = structuredClone(cfg);
		this.cal = cal ? { ...cal } : defaultCalibration(cfg);
		this.out = { status: 0, ext: 0, gross: 0, net: 0, raw: 0, signal: 0, outputs: 0, analog: 0, inputs: 0, zeroOffset: 0, tare: 0 };
	}

	get div(): number { return DIVISIONS[this.cfg.division]; }
	get scale(): number { return 10 ** decimals(this.cfg.division); }
	/** register integer -> units */
	toUnits(v: number): number { return v / this.scale; }
	/** units -> register integer */
	toReg(w: number): number { return Math.round(w * this.scale); }

	/** A new configuration (e.g. a register written from outside); false: rejected. Full scale or
	 *  sensitivity changed: the real calibration is dropped (theoretical span), as the modelled device does. */
	setConfig(c: Config): boolean {
		if (!validConfig(c)) return false;
		const old = this.cfg;
		this.cfg = structuredClone(c);
		if (old.fullScale !== c.fullScale || old.sensitivity !== c.sensitivity) {
			this.cal = { zero: this.cal.zero, span: theoreticalSpan(c.sensitivity), real: false };
		}
		if (old.filter !== c.filter) this.filterLen = 0; // restart the average
		if (JSON.stringify(old) !== JSON.stringify(c)) this.notStored = true;
		return true;
	}

	/** A command (register WtCommand). `exchange`, `calWeight`, `presetTare`: the registers at that moment. */
	command(code: number, regs: { exchange: number; calWeight: number; presetTare: number }): void {
		this.exchange = regs.exchange;
		const alarm = (this.out.status & (St.CellError | St.AdError)) !== 0;
		switch (code) {
			case CMD.TARE: case CMD.ZERO: case CMD.CAL_ZERO: case CMD.CAL_REAL:
				if (alarm) { this.result = Res.Alarm; return; }
				this.pending = code; this.pendingMs = 0; this.calWeight = regs.calWeight; this.result = Res.Busy;
				return;
			case CMD.TARE_CLEAR: this.tare = 0; this.netMode = false; this.result = Res.Ok; return;
			case CMD.PRESET_TARE:
				this.presetTare = this.toUnits(regs.presetTare);
				this.tare = this.presetTare; this.netMode = this.tare !== 0; this.result = Res.Ok; return;
			case CMD.CAL_CANCEL:
				this.cal = { zero: this.cal.zero, span: theoreticalSpan(this.cfg.sensitivity), real: false };
				this.notStored = true; this.result = Res.Ok; return;
			case CMD.STORE: this.result = Res.Ok; this.notStored = false; return; // the caller persists
		}
		if (code >= 6501 && code <= 6582) { this.exchangeCommand(code); return; }
		this.result = Res.Unknown;
	}

	/** 65xx: odd = write WtExchange into the setting, even = read the setting into WtExchange. */
	private exchangeCommand(code: number): void {
		const keys: Record<number, keyof Config> = { 6501: 'fullScale', 6503: 'sensitivity', 6505: 'division', 6511: 'maxCapacity', 6519: 'filter', 6521: 'powerOnZero', 6523: 'unit', 6529: 'zeroRange', 6531: 'zeroTracking', 6579: 'stabRange', 6581: 'stabTime' };
		const write = code % 2 === 1;
		const key = keys[write ? code : code - 1];
		if (!key) { this.result = Res.Unknown; return; }
		if (write) {
			const c = structuredClone(this.cfg);
			(c[key] as number) = key === 'filter' ? this.exchange & 0xff : this.exchange;
			this.result = this.setConfig(c) ? Res.Ok : Res.BadValue;
		} else {
			this.exchange = this.cfg[key] as number;
			this.result = Res.Ok;
		}
	}
	/** WtExchange after a command (read commands fill it). */
	get exchangeValue(): number { return this.exchange; }
	/** After a successful 101 the device clears WtCalibrationWeight. */
	calWeightCleared = false;

	cycle(inp: CycleInput): CycleOutput {
		this.lastIn = inp;
		const c = this.cfg;
		const dt = inp.dtMs / 1000;
		let status = 0;
		let ext = 0;
		// ---- signal and faults
		let raw = inp.raw;
		if (raw !== null) {
			if (inp.faults & Fault.SignalShort) raw = Math.round(raw * 0.0005); // a few uV remain
			if (inp.faults & Fault.Reversed) raw = -raw;
			if (inp.faults & Fault.SignalOpen) raw = 8_388_607;
			if (inp.faults & Fault.Excitation) raw = Math.round(raw * 0.001);
		}
		if (inp.faults & Fault.Excitation) status |= St.CellError | St.RefMissing;
		if (raw === null || Math.abs(raw) >= AD_LIMIT) status |= St.AdError;
		const rawV = raw ?? 0;

		// ---- filter: moving average over the level's settling time
		const want = Math.max(1, Math.min(RING, Math.round(FILTER_S[c.filter] / Math.max(dt, 0.001))));
		if (this.filterLen !== want) { this.filterLen = want; this.ringN = 0; this.ringPos = 0; }
		this.ring[this.ringPos] = rawV;
		this.ringPos = (this.ringPos + 1) % this.filterLen;
		this.ringN = Math.min(this.ringN + 1, this.filterLen);
		let sum = 0;
		for (let i = 0; i < this.ringN; i++) sum += this.ring[i];
		this.filtered = sum / this.ringN;

		// ---- weight
		const span = this.cal.span || 1;
		this.gross = ((this.filtered - this.cal.zero) * c.fullScale) / span - this.zeroOffset;
		const div = this.div;
		const grossR = Math.round(this.gross / div) * div;

		// ---- stability: the rounded gross within stabRange divisions over stabTime
		this.stab[this.stabPos] = this.gross;
		this.stabPos = (this.stabPos + 1) % STAB_RING;
		this.stabN = Math.min(this.stabN + 1, STAB_RING);
		const m = Math.max(2, Math.min(STAB_RING, Math.round((c.stabTime / 10) / Math.max(dt, 0.001)) + 1));
		let stable = this.stabN >= m && (status & (St.AdError | St.CellError)) === 0;
		if (stable) {
			let lo = Infinity, hi = -Infinity;
			for (let k = 1; k <= m; k++) {
				const v = this.stab[(this.stabPos - k + STAB_RING) % STAB_RING];
				lo = Math.min(lo, v); hi = Math.max(hi, v);
			}
			stable = hi - lo <= c.stabRange * div;
		}
		this.stable = stable;

		// ---- limits
		const maxCap = c.maxCapacity > 0 ? this.toUnits(c.maxCapacity) : c.fullScale;
		const alarmBase = (status & (St.CellError | St.AdError)) !== 0;
		if (!alarmBase && grossR > maxCap + 9 * div) status |= St.MaxExceeded;
		if (!alarmBase && grossR > 1.1 * c.fullScale) status |= St.Over110;
		if (!alarmBase && grossR < -this.toUnits(c.underload)) ext |= Ext.Underload;

		// ---- power-on zero: once, at the first stable weight within 5 s
		if (!this.powerOnDone) {
			this.powerOnMs += inp.dtMs;
			if (c.powerOnZero === 0 || this.powerOnMs > 5000 || alarmBase) this.powerOnDone = true;
			else if (stable) {
				if (Math.abs(this.gross) <= this.toUnits(c.powerOnZero)) { this.zeroOffset += this.gross; this.gross = 0; }
				this.powerOnDone = true;
			}
		}

		// ---- inputs: edges into commands, hold while active
		const inputs = inp.terminals & 3;
		const rising = inputs & ~this.lastTerminals;
		this.lastTerminals = inputs;
		let hold = false;
		for (let n = 0; n < 2; n++) {
			const fun = (c.inCfg >> (4 * n)) & 15;
			if (fun === InFun.Hold && (inputs & (1 << n))) hold = true;
			if (!(rising & (1 << n))) continue;
			const code = fun === InFun.Zero ? CMD.ZERO : fun === InFun.Tare ? CMD.TARE : fun === InFun.TareClear ? CMD.TARE_CLEAR : 0;
			if (code) this.command(code, { exchange: this.exchange, calWeight: 0, presetTare: 0 });
		}

		// ---- pending commands that need a stable weight (at most 3 s)
		if (this.pending) {
			if (alarmBase) { this.result = Res.Alarm; this.pending = 0; }
			else if (stable) { this.execute(this.pending); this.pending = 0; }
			else if ((this.pendingMs += inp.dtMs) > 3000) { this.result = Res.NoStability; this.pending = 0; }
		}

		// ---- zero tracking: at most 0.5 d/s, only near zero, in the zero range
		if (c.zeroTracking > 0 && stable && !alarmBase && Math.abs(this.gross) <= c.zeroTracking * div && this.gross !== 0) {
			const step = Math.sign(this.gross) * Math.min(Math.abs(this.gross), 0.5 * div * dt);
			if (Math.abs(this.zeroOffset + step) <= this.toUnits(c.zeroRange)) { this.zeroOffset += step; this.gross -= step; }
		}

		// ---- final values
		const g = Math.round(this.gross / div) * div;
		const n = Math.round((this.gross - this.tare) / div) * div;
		let gReg = this.toReg(g), nReg = this.toReg(n);
		if (hold) {
			if (!this.held) this.held = { gross: gReg, net: nReg };
			gReg = this.held.gross; nReg = this.held.net;
			ext |= Ext.Hold;
		} else this.held = null;
		if (Math.abs(gReg) > 999999) status |= St.GrossRange;
		if (Math.abs(nReg) > 999999) status |= St.NetRange;
		if (gReg < 0) status |= St.GrossNeg;
		if (nReg < 0) status |= St.NetNeg;
		if (this.netMode) status |= St.NetMode;
		if (stable) status |= St.Stable;
		if (Math.abs(this.gross) <= 0.25 * div && !alarmBase) status |= St.CenterZero;
		if (this.pending) ext |= Ext.Busy;
		if (this.cal.real) ext |= Ext.RealCal;
		if (this.notStored) ext |= Ext.NotStored;
		const alarm = alarmBase || (status & St.MaxExceeded) !== 0 || (ext & Ext.Underload) !== 0;

		// ---- outputs
		let outputs = 0;
		for (let k = 0; k < 3; k++) {
			const oc = c.outCfg[k];
			const type = oc & 7, nc = (oc & 0x20) !== 0, delayMs = ((oc >> 8) & 0xff) * 100;
			const v = (oc & 0x10) ? n : g;
			const sp = this.toUnits(c.setpoint[k]), hy = this.toUnits(c.hysteresis[k]);
			let closed = false;
			if (type === OutType.Remote) closed = (inp.remoteOutputs & (1 << k)) !== 0;
			else if (type === OutType.Alarm) closed = !alarm !== nc;
			else if (type === OutType.Weight || type === OutType.Stable) {
				let cond = this.outCand[k];
				if (type === OutType.Weight || stable) cond = this.outState[k] ? v >= sp - hy : v >= sp;
				if (cond !== this.outState[k]) {
					if (cond !== this.outCand[k]) { this.outCand[k] = cond; this.outTimer[k] = 0; }
					this.outTimer[k] += inp.dtMs;
					if (this.outTimer[k] >= delayMs) this.outState[k] = cond;
				} else { this.outCand[k] = cond; this.outTimer[k] = 0; }
				closed = alarm ? false : this.outState[k] !== nc;
			}
			if (closed) outputs |= 1 << k;
		}

		// ---- analog output
		const range = c.analogCfg & 15;
		const [lo, hi, max, err] = [[4000, 20000, 20500, 3500], [0, 20000, 20500, 0], [0, 10000, 10250, 0], [0, 5000, 5125, 0]][range];
		const av = (c.analogCfg & 0x10) ? n : g;
		const a0 = this.toUnits(c.analogZero), a1 = this.toUnits(c.analogFull);
		let analog = a1 !== a0 ? lo + ((av - a0) / (a1 - a0)) * (hi - lo) : lo;
		analog = alarm ? err : Math.max(range === 0 ? 3800 : 0, Math.min(max, analog));

		this.out = {
			status, ext, gross: gReg, net: nReg, raw: Math.round(rawV), signal: Math.round((rawV / COUNTS_PER_MV_V) * 100000),
			outputs, analog: Math.round(analog), inputs, zeroOffset: this.toReg(this.zeroOffset), tare: this.toReg(this.tare),
		};
		return this.out;
	}

	private execute(code: number): void {
		const c = this.cfg;
		const div = this.div;
		const grossR = Math.round(this.gross / div) * div;
		switch (code) {
			case CMD.ZERO: {
				const z = this.zeroOffset + this.gross;
				if (Math.abs(z) > this.toUnits(c.zeroRange)) { this.result = Res.OutOfRange; return; }
				this.zeroOffset = z; this.gross = 0; this.result = Res.Ok; return;
			}
			case CMD.TARE:
				if (grossR <= 0 || (this.out.status & St.MaxExceeded)) { this.result = Res.OutOfRange; return; }
				this.tare = grossR; this.netMode = true; this.result = Res.Ok; return;
			case CMD.CAL_ZERO:
				this.cal = { ...this.cal, zero: Math.round(this.filtered) };
				this.zeroOffset = 0; this.tare = 0; this.netMode = false; this.notStored = true; this.result = Res.Ok; return;
			case CMD.CAL_REAL: {
				const w = this.toUnits(this.calWeight);
				const delta = this.filtered - this.cal.zero;
				// at least 1 % of the full scale and 1000 counts (about 0.5 uV/V): else the span is noise
				if (w < 0.01 * c.fullScale || delta < 1000) { this.result = Res.CalRejected; return; }
				this.cal = { zero: this.cal.zero, span: Math.round((delta * c.fullScale) / w), real: true };
				this.zeroOffset = 0; this.tare = 0; this.netMode = false; this.notStored = true;
				this.calWeightCleared = true; this.result = Res.Ok; return;
			}
		}
	}

	/** For the mV/V test and diagnosis. */
	get filteredRaw(): number { return this.filtered; }
	get isStable(): boolean { return this.stable; }
	get pendingCommand(): number { return this.pending; }
}
