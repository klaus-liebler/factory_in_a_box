// The example projects (examples.ts): they compile, survive the project check (file round trip), their
// operating pages name existing variables, and they do what they promise in the simulator.
import fs from "node:fs";
import path from "node:path";
import { describe, expect, it } from "vitest";
import { EXAMPLES, blinkiProject, buildingProject } from "./examples.ts";
import { distillationProject } from "./example-distillation.ts";
import { build, emptyProject, parseProject } from "./project.ts";
import { IO_VARS } from "./io-list.ts";
import { Simulator } from "./simulator.ts";

/** Runs n cycles (50 ms each) of the simulator synchronously. */
function cycles(sim: Simulator, n: number) {
	for (let i = 0; i < n; i++) (sim as unknown as { cycle(): void }).cycle();
}

function running(p: ReturnType<typeof blinkiProject>): Simulator {
	const sim = new Simulator();
	sim.plantEnabled = false;
	expect(sim.download(build(p).result)).toBe(true);
	sim.state = "RUN";
	return sim;
}

describe("example projects", () => {
	for (const ex of EXAMPLES) {
		it(`${ex.name} compiles without diagnostics and its pages name existing variables`, () => {
			const p = ex.make();
			expect(p.name).toBe(ex.name);
			const b = build(p);
			expect(b.located.map((l) => l.diagnostic.message)).toEqual([]);
			expect(b.result.ok).toBe(true);
			expect(parseProject(JSON.stringify(p))).toEqual(p);
			const sim = new Simulator();
			sim.download(b.result);
			for (const page of p.hmi ?? []) {
				for (const e of page.elements) {
					for (const v of [e.var, e.ackVar, ...(e.pens ?? []).map((x) => x.var)]) {
						if (v) expect(sim.read(v).symbol, `${page.name}: ${v}`).toBeTruthy();
					}
				}
			}
		});
	}

	// The demo SD card of tools/run-renode-fcu.py --demo carries these files; PLC_DEMO_UPDATE=1
	// (cd web && npm run plc:demo) rewrites them, otherwise they must match the examples here.
	it("the demo SD card files are the examples", () => {
		const dir = path.resolve(import.meta.dirname, "../../../../tools/demo-sd");
		// SFC items get random ids at every make(): compared without them
		const canonical = (v: unknown): unknown => JSON.parse(JSON.stringify(v), function (key, value) {
			return key === "id" && typeof this === "object" && this !== null && "kind" in this && ["step", "trans", "branch", "jump"].includes((this as { kind: string }).kind)
				? undefined : value;
		});
		for (const ex of EXAMPLES) {
			const file = path.join(dir, `${ex.name}.fcuplc.json`);
			const p = ex.make();
			if (process.env.PLC_DEMO_UPDATE) {
				fs.mkdirSync(dir, { recursive: true });
				fs.writeFileSync(file, `${JSON.stringify(p, null, 1)}\n`);
			}
			expect(fs.existsSync(file), `${file} missing: cd web && npm run plc:demo`).toBe(true);
			expect(canonical(JSON.parse(fs.readFileSync(file, "utf8"))), `${ex.name}: cd web && npm run plc:demo`).toEqual(canonical(p));
		}
	});

	it("an empty project compiles in every language", () => {
		for (const lang of ["ST", "FBD", "SFC"] as const) {
			const b = build(emptyProject("Neu", lang));
			expect(b.result.ok, lang).toBe(true);
		}
	});

	it("Blinki blinks the strip: a second green (3), a second off", () => {
		const sim = running(blinkiProject());
		const pattern: number[] = [];
		for (let i = 0; i < 80; i++) {  // 4 s
			cycles(sim, 1);
			pattern.push(Number(sim.read("Ws2812Ch1Pattern").value));
		}
		expect(pattern.slice(0, 18).every((v) => v === 0)).toBe(true);
		expect(pattern.slice(22, 38).every((v) => v === 3)).toBe(true);
		expect(pattern.slice(42, 58).every((v) => v === 0)).toBe(true);
		expect(pattern.slice(62, 78).every((v) => v === 3)).toBe(true);
	});

	it("Building: the corridor button lights the strip, the schedule starts the ventilation", () => {
		const sim = running(buildingProject());
		cycles(sim, 2);
		expect(sim.read("Ws2812Ch1Pattern").value).toBe(0);
		expect(sim.write("PLC_PRG.TasterFlur", true)).toBe(true);
		cycles(sim, 2);
		sim.write("PLC_PRG.TasterFlur", false);
		cycles(sim, 2);
		expect(sim.read("PLC_PRG.Flurlicht.Q").value).toBe(true);
		expect(sim.read("Ws2812Ch1Pattern").value).toBe(4);
		// the clock starts Monday 6:55 and runs an hour per minute: occupied from 7:00, after 5 s
		expect(sim.read("PLC_PRG.Belegung.Q").value).toBe(false);
		cycles(sim, 120);  // 6 s
		expect(sim.read("PLC_PRG.Belegung.Q").value).toBe(true);
		expect(sim.read("PLC_PRG.Luefter.Running").value).toBe(true);
		expect(sim.read("CompressorPwm").value).toBe(600);
		// darkness outside (brightness slider at 0): the outdoor light after the 3 s delay
		expect(sim.read("Ws2812Ch2Pattern").value).toBe(5);
		// the light goes off after 30 s
		cycles(sim, 600);
		expect(sim.read("Ws2812Ch1Pattern").value).toBe(0);
	});

	it("Building: the over-temperature alarm comes when the limit is below the room temperature", () => {
		const sim = running(buildingProject());
		cycles(sim, 2);
		const t = Number(sim.read("PLC_PRG.Raumtemp.PV").value);
		sim.write("PLC_PRG.TempGrenze", t - 10);
		cycles(sim, 80);  // 4 s: 2 s delay
		expect(sim.read("PLC_PRG.Grenzwert.QHigh").value).toBe(true);
		expect(sim.read("PLC_PRG.Uebertemperatur.Active").value).toBe(true);
		expect(sim.read("PLC_PRG.Uebertemperatur.Unacked").value).toBe(true);
	});

	it("Destillation: starts up to production, holds on the pump fault until acknowledged, drains when switched off", () => {
		const sim = running(distillationProject());
		const num = (v: string) => Number(sim.read(`PLC_PRG.${v}`).value);
		const [off, production, held] = [0, 3, 4];  // E_Zustand
		cycles(sim, 45 * 20);
		expect(num("Zustand")).toBe(production);
		expect(num("Anlage.QZulauf")).toBeCloseTo(6, 1);
		expect(num("Anlage.QDampf")).toBeGreaterThan(3);
		sim.write("StoerungP103", true);
		cycles(sim, 8 * 20);
		expect(num("Zustand")).toBe(held);
		expect(num("Anlage.QZulauf")).toBeLessThan(0.01);
		sim.write("StoerungP103", false);
		cycles(sim, 20);
		expect(sim.read("PLC_PRG.PumpeGestoert").value).toBe(true);  // latched
		sim.write("Quittieren", true);
		cycles(sim, 60);
		expect(num("Zustand")).toBe(production);
		expect(num("Anlage.StandR101")).toBeLessThan(80);
		sim.write("AnlageEin", false);
		cycles(sim, 75 * 20);
		expect(num("Zustand")).toBe(off);
		expect(num("Anlage.QA")).toBeLessThan(0.01);
	});

	it("Destillation switches no output of the FCU", () => {
		const text = distillationProject().objects.map((o) => o.decl + o.body).join("\n");
		for (const v of IO_VARS) expect(new RegExp(`\\b${v.name}\\b`, "i").test(text), v.name).toBe(false);
	});
});
