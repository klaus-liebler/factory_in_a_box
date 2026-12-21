// The stepper test bench's logic: TMC2209 status decoding and the move profile (the firmware's formulas).
import { describe, expect, it } from "vitest";
import {
	DIAG_MIN_SPEED, decodeDrvStatus, decodePwmScale, fullStepsPerSecond, homingProblem, homingTimeoutMs, irunFor, moveCurve, moveRate, profileProblem,
	rampRate, rampSteps, rmsCurrentA, sgThrsSuggestion, stallStopHint, strokeText, traceSummary, tstepOf, type MoveProfile,
} from "./stepper-lab-model.ts";

describe("stepper test bench: TMC2209 status", () => {
	it("DRV_STATUS: current, standstill, StealthChop, errors", () => {
		const s = decodeDrvStatus((1 << 31) | (1 << 30) | (12 << 16) | (1 << 9) | (1 << 0) | (1 << 3) | (1 << 7));
		expect(s).toMatchObject({ csActual: 12, standstill: true, stealth: true, overtempWarning: true, overtemp: false,
			shortToGround: true, shortLowSide: false, openLoad: true, temperature: "> 143 °C" });
		expect(decodeDrvStatus(0).temperature).toBe("< 120 °C");
	});

	it("PWM_SCALE and TSTEP", () => {
		expect(decodePwmScale((0x1f0 << 16) | 0x64)).toEqual({ sum: 100, auto: -16 });
		expect(fullStepsPerSecond(0xfffff)).toBe(0);
		expect(fullStepsPerSecond(469)).toBeCloseTo(100, 0);  // 12 MHz / (469 * 256)
		expect(tstepOf(100)).toBe(469);
	});
});

describe("stepper test bench: the move profile (rto5s ProfileStepper)", () => {
	const lin: MoveProfile = { startHz: 200, cruiseHz: 4000, accel: 20000, shape: "linear" };
	const sig: MoveProfile = { ...lin, shape: "sigmoid" };

	it("the ramp length and the linear law, as the firmware test", () => {
		expect(rampSteps(lin)).toBe(399);
		expect(rampRate(lin, 0)).toBe(200);
		expect(rampRate(lin, 200)).toBeCloseTo(Math.sqrt(200 ** 2 + 2 * 20000 * 200), 6);
		expect(rampRate(lin, 1000)).toBe(4000);
		expect(rampRate(sig, 0)).toBeCloseTo(200, 3);
		expect(rampRate(sig, 20)).toBeLessThan(rampRate(lin, 20));  // gentle start
	});

	it("a move goes up, cruises, comes down the same way; a short one is a triangle", () => {
		for (const p of [lin, sig]) {
			for (let k = 0; k < 2000; k++) expect(moveRate(p, 2000, k)).toBe(moveRate(p, 2000, 1999 - k));
			expect(moveRate(p, 2000, 1000)).toBe(4000);
			expect(Math.max(...Array.from({ length: 101 }, (_, k) => moveRate(p, 101, k)))).toBeLessThan(4000);
		}
		const c = moveCurve(lin, 2000);
		expect(c[0].v).toBe(200);
		expect(c.at(-1)!.v).toBe(0);
		// 2 ramps of 0.19 s and (2000 - 798) steps at 4000/s = 0.3 s
		expect(c.at(-1)!.t).toBeCloseTo(0.19 * 2 + 1202 / 4000, 1);
	});

	// The sigmoid runs over the linear ramp's time (as rto5s ProfileStepper): over the distance it
	// crawled at the start rate - 400 full steps at 6.25 -> 250 VS/s, 112.5 VS/s^2 took 17.13 s.
	it("the sigmoid takes about the time of the linear ramp", () => {
		const l: MoveProfile = { startHz: 100, cruiseHz: 4000, accel: 1800, shape: "linear" };  // x 16 microsteps
		const s: MoveProfile = { ...l, shape: "sigmoid" };
		const tLin = moveCurve(l, 6400).at(-1)!.t, tSig = moveCurve(s, 6400).at(-1)!.t;
		expect(tLin).toBeCloseTo(3.7, 0);
		expect(tSig).toBeLessThan(1.3 * tLin);
		let ramp = 0;
		for (let k = 0; k < rampSteps(s); k++) ramp += 1 / rampRate(s, k);
		expect(ramp).toBeCloseTo((4000 - 100) / 1800, 1);
	});

	it("refuses what the step timer cannot make", () => {
		expect(profileProblem(lin)).toBeNull();
		expect(profileProblem({ ...lin, startHz: 10 })).toMatch(/Startfrequenz zu niedrig/);
		expect(profileProblem({ ...lin, cruiseHz: 200_000 })).toMatch(/Zielfrequenz zu hoch/);
		expect(profileProblem({ ...lin, accel: 0 })).toMatch(/Beschleunigung/);
	});
});

describe("stepper test bench: sensorless homing", () => {
	it("current: IRUN for a share of the rated current", () => {
		expect(rmsCurrentA(12)).toBeCloseTo(0.78, 2);  // NEMA11's old default: above its 0.6 A
		expect(rmsCurrentA(7)).toBeCloseTo(0.48, 2);
		expect(irunFor(0.6)).toBe(6);  // 75 % of 0.6 A = 0.45 A: between IRUN 6 (0.42 A) and 7 (0.48 A)
		expect(irunFor(0.6, 0.8)).toBe(7);  // 0.48 A
		expect(irunFor(10)).toBe(31);
	});

	it("SGTHRS halfway between free run and end stop", () => {
		expect(sgThrsSuggestion(200, 20)).toBe(55);  // stall at <= 110 = (200 + 20) / 2
		expect(sgThrsSuggestion(2000, 1000)).toBe(255);
		expect(sgThrsSuggestion(0, 0)).toBe(0);
	});

	it("DIAG speed and timeout for a stroke", () => {
		expect(DIAG_MIN_SPEED).toBeCloseTo(104.2, 1);
		// stepper 2: 100 mm at 12 mm/rev (two-start, 6 mm pitch), 250 full steps/s = 15 mm/s: 6.7 s + 1.1 s, 30 % margin
		expect(homingTimeoutMs(100, 12, -250)).toBe(10_500);
		expect(homingTimeoutMs(100, 12, 200)).toBe(12_500);
		expect(homingTimeoutMs(100, 12, 0)).toBe(0);
		// a single-start 6 mm screw would need twice the stroke time
		expect(homingTimeoutMs(100, 6, -250)).toBe(19_000);
	});

	it("homing parameters the firmware refuses", () => {
		expect(homingProblem({ speed: -250, sgThrs: 40, timeoutMs: 20_000 })).toBeNull();
		expect(homingProblem({ speed: 0, sgThrs: 40, timeoutMs: 20_000 })).not.toBeNull();
		expect(homingProblem({ speed: 2500, sgThrs: 40, timeoutMs: 20_000 })).not.toBeNull();
		expect(homingProblem({ speed: -250, sgThrs: 40, timeoutMs: 100 })).not.toBeNull();
	});
});

describe("stepper test bench: SG_RESULT recording and limits", () => {
	it("finds the first stall and the minimum", () => {
		const s = traceSummary([0, 10, 20, 30], [300, 120, 90, 80], 50);
		expect(s.min).toBe(80);
		expect(s.max).toBe(300);
		expect(s.firstStallMs).toBe(20);
		expect(s.stallPoints).toBe(2);
		expect(traceSummary([], [], 50).firstStallMs).toBeNull();
		expect(traceSummary([0], [200], 50).firstStallMs).toBeNull();
	});
	it("says when the stall stop does not watch the profile's moves", () => {
		expect(stallStopHint(true, 400, 250)).toContain("250 VS/s");
		expect(stallStopHint(true, 400, 400)).toBeNull();
		expect(stallStopHint(false, 400, 250)).toBeNull();
	});
	it("shows the software limits in full steps", () => {
		expect(strokeText(true, 0, 1660 * 16, 16)).toBe("0 … 1660 VS");
		expect(strokeText(true, -2250 * 16, 0, 16)).toBe("-2250 … 0 VS");
		expect(strokeText(false, 0, 0, 16)).toBe("keine");
	});
});