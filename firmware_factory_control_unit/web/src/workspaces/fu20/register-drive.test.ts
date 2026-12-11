// sim/register-drive.js: der FU-20 der Firmware hinter der Schnittstelle des Browser-Modells -- Register
// lesen (Skalierung, Zustand, Störungen) und jede Bedienhandlung als Registerschreibzugriff.
import { describe, expect, it } from "vitest";
import { RegisterDrive, BOP, TARGETS } from "./sim/register-drive.js";

function rig(initial: Record<string, number> = {}) {
	const regs = new Map<string, number>(Object.entries({ VFDCONVEYORZSW1: 0x0233, VFDCONVEYORP1120: 1000, VFDCONVEYORP1082: 5000, VFDCONVEYORP1040: -1250, VFDCONVEYORP0700: 1, VFDCONVEYORR0021: 2500, VFDCONVEYORR0022: 712, VFDCONVEYORR0027: 41, VFDCONVEYORSTATE: 0x101, ...initial }));
	const writes: [string, number][] = [];
	const drive = new RegisterDrive({
		get: (name) => regs.get(name),
		write: async (name, value) => void writes.push([name, value]),
	});
	drive.apply();
	return { drive, regs, writes };
}

describe("RegisterDrive", () => {
	it("übernimmt Parameter und Istwerte skaliert", () => {
		const { drive } = rig();
		expect(drive.online).toBe(true);
		expect(drive.p.P1120).toBe(10);
		expect(drive.p.P1082).toBe(50);
		expect(drive.p.P1040).toBe(-12.5);
		expect(drive.s.fRamp).toBe(25);
		expect(drive.s.current).toBeCloseTo(0.41);
		expect(drive.s.mode).toBe("HAND");
		expect(drive.s.pulses).toBe(true);
		expect(Math.round((drive as unknown as { read(id: string): number }).read("r0022"))).toBe(712);
	});

	it("ist offline, solange keine Register gelesen sind", () => {
		const drive = new RegisterDrive({ get: () => undefined, write: async () => undefined });
		drive.apply();
		expect(drive.online).toBe(false);
	});

	it("schreibt Parameter skaliert und lehnt Unzulässiges sofort ab", () => {
		const { drive, writes } = rig();
		const d = drive as unknown as { set(id: string, v: number): string | null };
		expect(d.set("P1120", 2.5)).toBeNull();
		expect(writes).toContainEqual(["VFDCONVEYORP1120", 250]);
		expect(d.set("P1120", 700)).toMatch(/Wertebereich/);
		expect(writes.filter(([n]) => n === "VFDCONVEYORP1120")).toHaveLength(1);
		expect(d.set("P1040", -20)).toBeNull();
		expect(writes).toContainEqual(["VFDCONVEYORP1040", (-2000) & 0xffff]);
	});

	it("schickt Bedienfeld-Tasten als BopCmd-Register", () => {
		const { drive, writes } = rig({ VFDCONVEYORSTATE: 0 });
		const d = drive as unknown as { bopStart(): void; mopStep(dir: number, fast: boolean): void; cycleMode(): void };
		d.bopStart();
		d.mopStep(1, true);
		d.cycleMode();
		drive.bopStop(true);
		expect(writes).toEqual([["VFDCONVEYORBOPCMD", BOP.on], ["VFDCONVEYORBOPCMD", BOP.mopUpFast], ["VFDCONVEYORBOPCMD", BOP.mode], ["VFDCONVEYORBOPCMD", BOP.off2]]);
	});

	it("startet am Bedienfeld nicht, wenn eine andere Befehlsquelle gilt", () => {
		const { drive, writes } = rig({ VFDCONVEYORSTATE: 0, VFDCONVEYORP0700: 5 });
		(drive as unknown as { bopStart(): void }).bopStart();
		expect(writes).toEqual([]);
	});

	it("protokolliert eine neue Störung einmal", () => {
		const { drive, regs } = rig();
		regs.set("VFDCONVEYORFAULT", 2);
		drive.apply();
		drive.apply();
		const s = drive.s as unknown as { faultHist: unknown[] };
		expect(drive.s.fault).toBe(2);
		expect(s.faultHist).toHaveLength(1);
	});

	it("Steuerhoheit: Feldbus solange, danach alte Quelle", () => {
		const { drive, writes } = rig();
		const d = drive as unknown as { patch(k: string, v: object): void };
		d.patch("pc", { active: true });
		expect(writes).toContainEqual(["VFDCONVEYORP0700", 5]);
		d.patch("pc", { setpoint: 25 });
		d.patch("pc", { on: true });
		expect(writes.at(-1)).toEqual(["VFDCONVEYORSTW1", 0x047f]);
		expect(writes).toContainEqual(["VFDCONVEYORHSW", Math.round(0.5 * 0x3fff)]);
		d.patch("pc", { active: false });
		expect(writes).toContainEqual(["VFDCONVEYORP0700", 1]);
		expect(writes).toContainEqual(["VFDCONVEYORSTW1", 0x047e]);
	});

	it("der Kompressor-FU-20 liest und schreibt nur seine Register (VFDCONVEYORKOMP..., CompressorPwm)", () => {
		const regs = new Map<string, number>(Object.entries({ VFDCONVEYORZSW1: 0x0233, VFDCONVEYORP1120: 1000, CONVEYORPWM: 111, VFDCOMPRESSORZSW1: 0x0233, VFDCOMPRESSORP1120: 2000, VFDCOMPRESSORENABLE: 1, COMPRESSORPWM: 420 }));
		const writes: [string, number][] = [];
		const drive = new RegisterDrive({ get: (name) => regs.get(name), write: async (name, value) => void writes.push([name, value]) }, TARGETS.compressor);
		drive.apply();
		expect(drive.online).toBe(true);
		expect(drive.p.P1120).toBe(20);
		expect(drive.outputPwm).toBe(420);
		const d = drive as unknown as { set(id: string, v: number): string | null; setConveyor(enable?: boolean, pwm?: number): void };
		expect(d.set("P1120", 2.5)).toBeNull();
		d.setConveyor(false, undefined);
		expect(writes).toEqual([["VFDCOMPRESSORP1120", 250], ["VFDCOMPRESSORENABLE", 0]]);
	});
});
