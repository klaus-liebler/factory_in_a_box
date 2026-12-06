// Runs the scenario script wt-scenarios.txt against the TypeScript transmitter (format: see its header).
// The C++ host test parses the same file the same way.
import { COUNTS_PER_MV_V, WeighingTransmitter, type Config } from "./wt-core.ts";

const ST_BITS: Record<string, [number, "status" | "ext"]> = {
	CellError: [0, "status"], AdError: [1, "status"], MaxExceeded: [2, "status"], Over110: [3, "status"], GrossNeg: [7, "status"],
	NetNeg: [8, "status"], NetMode: [10, "status"], Stable: [11, "status"], CenterZero: [12, "status"], RefMissing: [15, "status"],
	Underload: [0, "ext"], Hold: [1, "ext"], Busy: [2, "ext"], RealCal: [3, "ext"], NotStored: [5, "ext"],
};

/** Setting names of the script -> Config. */
export function applySetting(c: Config, key: string, v: number): boolean {
	const m = /^(sp|hy|out)([123])$/.exec(key);
	if (m) {
		const arr = m[1] === "sp" ? c.setpoint : m[1] === "hy" ? c.hysteresis : c.outCfg;
		arr[Number(m[2]) - 1] = v;
		return true;
	}
	if (!(key in c)) return false;
	(c as unknown as Record<string, number>)[key] = v;
	return true;
}

/** xorshift32, seed 1 (as the C++ test) */
export class Xorshift {
	private s = 1;
	next(): number {
		let x = this.s;
		x ^= x << 13; x >>>= 0;
		x ^= x >>> 17;
		x ^= x << 5; x >>>= 0;
		this.s = x;
		return x / 4294967296;
	}
}

export interface ScenarioResult { name: string; failures: string[] }

export function runScenarios(text: string): ScenarioResult[] {
	const results: ScenarioResult[] = [];
	let r: ScenarioResult | null = null;
	let wt = new WeighingTransmitter();
	const cell = { zero: 0, sens: 1, cap: 1000, noise: 0 };
	let load = 0, faults = 0, terminals = 0, remote = 0;
	let rnd = new Xorshift();
	const kv = (parts: string[]) => Object.fromEntries(parts.map((p) => { const [k, v] = p.split("="); return [k, Number(v)]; }));
	const raw = () => Math.round((cell.zero + (cell.sens * load) / cell.cap) * COUNTS_PER_MV_V + (rnd.next() - 0.5) * 2 * cell.noise);
	const step = () => wt.cycle({ raw: raw(), faults, terminals, remoteOutputs: remote, dtMs: 50 });

	for (const [lineNo, line0] of text.split(/\r?\n/).entries()) {
		const line = line0.replace(/#.*/, "").trim();
		if (!line) continue;
		const [cmd, ...args] = line.split(/\s+/);
		if (cmd === "scenario") {
			r = { name: args[0], failures: [] };
			results.push(r);
			wt = new WeighingTransmitter();
			Object.assign(cell, { zero: 0, sens: 1, cap: 1000, noise: 0 });
			load = faults = terminals = remote = 0;
			rnd = new Xorshift();
			continue;
		}
		if (!r) throw new Error(`line ${lineNo + 1}: no scenario`);
		const fail = (msg: string) => r!.failures.push(`line ${lineNo + 1} (${line}): ${msg}`);
		switch (cmd) {
			case "cell": Object.assign(cell, kv(args)); break;
			case "load": load = Number(args[0]); break;
			case "fault": faults = Number(args[0]); break;
			case "terminals": terminals = Number(args[0]); break;
			case "remote": remote = Number(args[0]); break;
			case "set": {
				const c = structuredClone(wt.cfg);
				for (const [k, v] of Object.entries(kv(args))) if (!applySetting(c, k, v)) fail(`unknown setting ${k}`);
				if (!wt.setConfig(c)) fail("setting rejected");
				break;
			}
			case "cmd": {
				const o = kv(args.slice(1));
				wt.command(Number(args[0]), { exchange: o.exchange ?? wt.exchangeValue, calWeight: o.calWeight ?? 0, presetTare: o.presetTare ?? 0 });
				break;
			}
			case "run": for (let t = 0; t < Number(args[0]); t += 50) step(); break;
			case "expect": {
				const o = wt.out;
				const actual: Record<string, number> = {
					gross: o.gross, net: o.net, result: wt.result, outputs: o.outputs, analog: o.analog, raw: o.raw, signal: o.signal,
					exchange: wt.exchangeValue, tare: o.tare, zeroOffset: o.zeroOffset, calSpan: wt.cal.span, calZero: wt.cal.zero,
				};
				for (const [k, v] of Object.entries(kv(args))) {
					if (!(k in actual)) fail(`unknown key ${k}`);
					else if (actual[k] !== v) fail(`${k} = ${actual[k]}, expected ${v}`);
				}
				break;
			}
			case "status":
				for (const a of args) {
					const b = ST_BITS[a.slice(1)];
					if (!b) { fail(`unknown bit ${a}`); continue; }
					const set = ((b[1] === "status" ? wt.out.status : wt.out.ext) & (1 << b[0])) !== 0;
					if (set !== (a[0] === "+")) fail(`${a.slice(1)} is ${set ? "set" : "clear"}`);
				}
				break;
			default: fail(`unknown line`);
		}
	}
	return results;
}
