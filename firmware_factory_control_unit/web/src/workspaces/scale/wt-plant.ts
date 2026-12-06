// The weighing plant of the WT-40 simulator: a single-point load cell (1 kg, about 1 mV/V) under a
// platform, test weights and a workpiece to put on, mechanical oscillation after a load change,
// floor vibration, electronic noise, zero drift, and the overload damage of the cell. Output: the A/D
// value as the FCU's HX711 delivers it (1 mV/V = 2 147 484 counts, averaged over each 50 ms cycle).
// Used offline (wt-sim-backend.ts) and on the FCU with signal source "Simulation" (WtSimulatedRaw).
import { COUNTS_PER_MV_V } from "./wt-core.ts";

export interface WeightDef { id: string; label: string; grams: number; kind: "weight" | "piece" }

/** The things on the shelf next to the scale (actual values within class M1 tolerances). */
export const WEIGHTS: WeightDef[] = [
	{ id: "w50", label: "50 g", grams: 50.0008, kind: "weight" },
	{ id: "w100", label: "100 g", grams: 99.9989, kind: "weight" },
	{ id: "w200a", label: "200 g", grams: 200.0021, kind: "weight" },
	{ id: "w200b", label: "200 g", grams: 199.9984, kind: "weight" },
	{ id: "w500", label: "500 g", grams: 500.0035, kind: "weight" },
	{ id: "w1000", label: "1 kg", grams: 1000.004, kind: "weight" },
	{ id: "cube", label: "Werkstück", grams: 11.2, kind: "piece" },
];

/** The load cell's data sheet (as printed on it) and its true values (the simulation's secret). */
export const CELL_DATASHEET = { capacity: 1000, sensitivity: 1.0, tolerance: 0.1, zeroBalance: 0.1, safeOverload: 150, ultimate: 300 };

export interface PlantState {
	platform: boolean; // platform mounted (dead load)
	on: Record<string, boolean>; // weights on the platform
	extraLoad: number; // g, from the slider ("Hand drückt")
	noise: number; // electronic noise, counts rms
	vibration: number; // floor vibration, g amplitude
	drift: number; // zero drift, g per minute
	bypass: boolean; // force bypass: the platform touches the frame above 350 g
	// truth of the cell
	sens: number; // mV/V
	zeroBal: number; // mV/V
	damage: number; // mV/V permanent zero shift from overloads
}

export function defaultPlant(): PlantState {
	return { platform: true, on: {}, extraLoad: 0, noise: 60, vibration: 0, drift: 0, bypass: false, sens: 0.9968, zeroBal: 0.0213, damage: 0 };
}

export const PLATFORM_G = 186;
const CAPACITY = 1000;
const F0 = 7.5; // natural frequency of the platform with nominal load, Hz
const ZETA = 0.06;

export class Plant {
	s: PlantState;
	/** mechanical state: force on the cell (g) and its rate */
	private x = PLATFORM_G;
	private v = 0;
	private t = 0;
	private driftAcc = 0;
	private seed = 12345;
	/** events for the log ("Grenzlast überschritten") */
	onEvent: ((text: string) => void) | null = null;
	/** the force the cell feels right now (g), for the 3D view */
	force = PLATFORM_G;

	constructor(s: PlantState = defaultPlant()) { this.s = s; }

	/** The static load on the cell (g). */
	staticLoad(): number {
		const s = this.s;
		let m = (s.platform ? PLATFORM_G : 0) + s.extraLoad;
		for (const w of WEIGHTS) if (s.on[w.id]) m += w.grams;
		return m;
	}

	/** The load placed on top of the platform (g), for display. */
	placedLoad(): number { return this.staticLoad() - (this.s.platform ? PLATFORM_G : 0); }

	private gauss(): number {
		// xorshift32 + Box-Muller: reproducible, no Math.random
		const u = () => { let x = this.seed; x ^= x << 13; x ^= x >>> 17; x ^= x << 5; this.seed = x >>> 0; return (this.seed + 0.5) / 4294967296; };
		return Math.sqrt(-2 * Math.log(u())) * Math.cos(2 * Math.PI * u());
	}

	/** Advances by dtMs and returns the mean A/D value of that time (as the FCU averages the HX711). */
	step(dtMs: number): number {
		const s = this.s;
		const target = this.staticLoad();
		const n = Math.max(1, Math.round(dtMs / 1.25)); // 800 Hz mechanics, 80 Hz A/D
		const h = dtMs / 1000 / n;
		const w0 = 2 * Math.PI * F0 * Math.sqrt(CAPACITY / Math.max(150, target + 1)); // heavier = slower
		let sum = 0, samples = 0;
		for (let i = 0; i < n; i++) {
			// x'' = w0^2 (target - x) - 2 zeta w0 x'  (semi-implicit Euler, stable at 800 Hz)
			this.v += (w0 * w0 * (target - this.x) - 2 * ZETA * w0 * this.v) * h;
			this.x += this.v * h;
			this.t += h;
			if (i % 10 === 9 || i === n - 1) {
				let f = this.x;
				if (s.vibration > 0) f += s.vibration * (Math.sin(2 * Math.PI * 3.1 * this.t) + 0.6 * Math.sin(2 * Math.PI * 11.3 * this.t + 1.3));
				// force bypass: above 350 g part of the force goes into the frame
				if (s.bypass && f > 350) f = 350 + (f - 350) * 0.55;
				this.force = f;
				// overload: beyond 150 % the cell deforms (permanent zero shift)
				if (f > CAPACITY * 1.5) {
					const extra = ((f - CAPACITY * 1.5) / CAPACITY) * 0.002;
					if (s.damage === 0 && this.onEvent) this.onEvent("Grenzlast der Wägezelle (150 %) überschritten: bleibende Verformung");
					s.damage += extra;
				}
				const mvv = s.zeroBal + s.damage + (this.driftAcc / CAPACITY) * s.sens + (s.sens * f) / CAPACITY;
				sum += mvv * COUNTS_PER_MV_V + this.gauss() * s.noise;
				samples++;
			}
		}
		this.driftAcc += (s.drift * dtMs) / 60000;
		return Math.round(sum / samples);
	}

	/** Replace the cell (after an overload): new tolerances, damage gone - recalibrate! */
	replaceCell(): void {
		this.s.damage = 0;
		this.s.sens = +(1 + (this.gauss() * 0.03)).toFixed(4);
		this.s.zeroBal = +(this.gauss() * 0.02).toFixed(4);
		this.driftAcc = 0;
	}
	resetDrift(): void { this.driftAcc = 0; }
}
