import { describe, expect, it } from "vitest";
import { LIVE, SETTINGS, addPing, encode, errors, jointOf, newIdProblem, pingSummary, scanChunks, show, value } from "./servo-setup-model.ts";

const field = (address: number) => [...SETTINGS, ...LIVE].find((f) => f.address === address)!;

describe("servo setup model", () => {
	it("knows the arm's IDs of the firmware (roarm.cpp servo_ids 11..17)", () => {
		expect([11, 12, 13, 14, 15, 16, 17].map(jointOf)).toEqual(["Basis", "Schulter", "Schulter (gespiegelt)", "Ellbogen", "Handgelenk", "Roll", "Greifer"]);
		expect(jointOf(1)).toBeUndefined();
	});

	it("decodes sign-magnitude values and scales", () => {
		const m = new Array(71).fill(0);
		m[58] = 0x10; m[59] = 0x80; // speed -16 (sign bit 15)
		m[60] = 0x05; m[61] = 0x04; // load -5 (sign bit 10)
		m[62] = 121; // 12.1 V
		m[31] = 0x0a; m[32] = 0x08; // offset -10 (sign bit 11)
		expect(value(m, field(58))).toBe(-16);
		expect(value(m, field(60))).toBe(-5);
		expect(show(m, field(62))).toBe("12.1 V");
		expect(value(m, field(31))).toBe(-10);
		expect(show(m, field(33))).toBe("Position");
	});

	it("encodes a shown value into the servo's bytes, checking the range", () => {
		expect(encode(field(31), -10)).toEqual([0x0a, 0x08]);
		expect(encode(field(14), 8.4)).toEqual([84]);
		expect(encode(field(9), 4095)).toEqual([0xff, 0x0f]);
		expect(encode(field(9), 4096)).toBeNull();
		expect(encode(field(13), Number.NaN)).toBeNull();
	});

	it("names the error bits", () => {
		const m = new Array(71).fill(0);
		m[65] = 0b100101;
		expect(errors(m)).toEqual(["Spannung", "Temperatur", "Überlast"]);
	});

	it("scans 0..253 in requests of at most 8 IDs", () => {
		const c = scanChunks();
		expect(c[0]).toEqual({ firstId: 0, count: 8 });
		expect(c.at(-1)).toEqual({ firstId: 248, count: 6 });
		expect(c.reduce((n, x) => n + x.count, 0)).toBe(254);
	});

	it("refuses an ID that is taken or out of range", () => {
		expect(newIdProblem(1, 11, [1])).toBeNull();
		expect(newIdProblem(1, 11, [1, 11])).toMatch(/antwortet schon/);
		expect(newIdProblem(1, 1, [1])).toMatch(/schon/);
		expect(newIdProblem(1, 254, [1])).toMatch(/0 bis 253/);
	});

	it("sums up a communication test", () => {
		let s = { sent: 0, ok: 0, minMs: Infinity, maxMs: 0, sumMs: 0 };
		s = addPing(s, true, 10);
		s = addPing(s, false, 99);
		s = addPing(s, true, 20);
		expect(pingSummary(s)).toBe("2/3 Antworten (67 %), Umlaufzeit 10 / 15 / 20 ms (min/Ø/max)");
	});
});
