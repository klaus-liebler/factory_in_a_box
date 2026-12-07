// The IO-Link light barrier through the registers (iol-device.ts): decoding the block 500..599, the event
// history, and the ISDU mailbox against a stand-in of the firmware (src/features/iolink_sensor/iolink_sensor.cpp:
// control word bit 8 read, bit 9 write + length, answer with bit 15, bit 14 on an error, status = code).
import { describe, expect, it } from "vitest";
import { register } from "../../core/registers.ts";
import { BASE, ERR_TIMEOUT, H, HOLDING_COUNT, I, INPUT_COUNT, IolDevice, SCHEMA_NAMES, decodeState, newEvents, type RegisterIo } from "./iol-device.ts";
import { decodeKey, encodeKey, encodeRecord, PARAM_BY_IDX, decodeRecord } from "./iol-iodd.ts";

/** A register bank with the firmware's mailbox: answers a request at the next read (the next I/O cycle). */
class FakeFirmware implements RegisterIo {
	holding = new Array<number>(HOLDING_COUNT).fill(0);
	input = new Array<number>(INPUT_COUNT).fill(0);
	writes: [number, number[]][] = [];
	params = new Map<string, number[]>([["60.0", [0x1c, 0x20, 0x00, 0x00]], ["60.1", [0x1c, 0x20]], ["24.0", [...new TextEncoder().encode("***")]]]);
	answer = true;

	async read() {
		const c = this.holding[H.isduControl - BASE];
		if (this.answer && (c & 0x8000) === 0 && (c & 0x0300) !== 0) {
			const key = `${this.holding[H.isduIndex - BASE]}.${this.holding[H.isduSubindex - BASE]}`;
			const known = this.params.get(key);
			if (!known) {
				this.holding[H.isduStatus - BASE] = 0x8011;
				this.holding[H.isduControl - BASE] = 0xc000;
			} else if (c & 0x0200) {
				const len = c & 0xff;
				const bytes: number[] = [];
				for (let k = 0; k < len; k++) {
					const w = this.holding[H.isduData0 - BASE + (k >> 1)];
					bytes.push(k % 2 ? w & 0xff : w >> 8);
				}
				this.params.set(key, bytes);
				this.holding[H.isduStatus - BASE] = 0;
				this.holding[H.isduControl - BASE] = 0x8000;
			} else {
				for (let k = 0; k < 16; k++) this.holding[H.isduData0 - BASE + k] = ((known[2 * k] ?? 0) << 8) | (known[2 * k + 1] ?? 0);
				this.holding[H.isduStatus - BASE] = 0;
				this.holding[H.isduControl - BASE] = 0x8000 | known.length;
			}
		}
		return { holding: [...this.holding], input: [...this.input] };
	}
	async write(address: number, values: number[]) {
		expect(values.length).toBeLessThanOrEqual(8); // the WebSocket write takes at most 8 registers
		this.writes.push([address, values]);
		values.forEach((v, k) => (this.holding[address - BASE + k] = v));
	}
}

describe("IO-Link sensor registers", () => {
	it("addresses agree with the generated register map", () => {
		for (const [name, address] of Object.entries(SCHEMA_NAMES)) expect(register(name).address, name).toBe(address);
	});

	it("decodes process data, port state, 32-bit counters and objects", () => {
		const f = new FakeFirmware();
		const set = (a: number, v: number) => (f.input[a - BASE] = v);
		set(I.pdIn, (7000 << 2) | 1);
		set(I.level, 7000);
		set(I.qor, 195);
		set(I.portState, 2 | 0x100);
		set(I.switchCount, 1);
		set(I.switchCount + 1, 2);
		set(I.temperature, 0xfffe);
		set(I.object1, (2 << 8) | 0x8000);
		set(I.object1 + 2, 1 << 8);
		set(I.object1 + 3, 0xffce); // -50 mm
		f.holding[H.accessLocks - BASE] = 8;
		f.holding[H.localUi - BASE] = 1 | 4;
		const s = decodeState({ holding: f.holding, input: f.input });
		expect(s.pdValid).toBe(true);
		expect(s.q1).toBe(true);
		expect(s.ql2).toBe(false);
		expect(s.qor).toBeCloseTo(1.95);
		expect(s.port.state).toBe("operate");
		expect(s.port.dsValid).toBe(true);
		expect(s.switchCount).toBe(65538);
		expect(s.temperature).toBe(-2);
		expect(s.objects).toEqual([{ kind: "acryl", held: true, x: 0 }, { kind: "holz", held: false, x: -50 }]);
		expect(s.p.lockUi).toBe(true);
		expect(s.knob).toBe(1);
		expect(s.button).toBe(true);
	});

	it("takes the new events from the history, oldest first, across the counter's wrap", () => {
		const f = new FakeFirmware();
		f.input[I.eventCounter - BASE] = 1;
		f.input[I.history0 - BASE] = 0x8ca5;
		f.input[I.history0 + 1 - BASE] = 1;
		f.input[I.history0 + 2 - BASE] = 0x8c40;
		f.input[I.history0 + 3 - BASE] = 2;
		const ev = newEvents({ holding: f.holding, input: f.input }, 0xffff);
		expect(ev.map((e) => [e.code, e.mode])).toEqual([[0x8c40, "kommt"], [0x8ca5, "einmalig"]]);
	});

	it("reads and writes parameters through the ISDU mailbox", async () => {
		const f = new FakeFirmware();
		const dev = new IolDevice(f, 1, 500);
		const r = await dev.readKey("sp1");
		expect(r.ok).toBe(true);
		expect(r.value).toBe(7200);
		expect(f.writes[0]).toEqual([H.isduIndex, [60, 1]]);
		const w = await dev.isdu("w", 24, 0, [...new TextEncoder().encode("Band 1 Einlauf")]);
		expect(w.ok).toBe(true);
		expect(new TextDecoder().decode(new Uint8Array(f.params.get("24.0") ?? []))).toBe("Band 1 Einlauf");
		expect(f.writes.at(-1)).toEqual([H.isduControl, [0x0200 | 14]]);
		const bad = await dev.isdu("r", 99, 0);
		expect(bad).toMatchObject({ ok: false, err: 0x8011 });
		expect(dev.isduLog).toHaveLength(3);
	});

	it("reports a timeout when no firmware answers", async () => {
		const f = new FakeFirmware();
		f.answer = false;
		const r = await new IolDevice(f, 1, 20).isdu("r", 60, 0);
		expect(r).toMatchObject({ ok: false, err: ERR_TIMEOUT });
	});

	it("codes values as the IODD says (records big endian, bit offsets)", () => {
		expect(encodeKey("sp1", 8000)).toEqual([0x1f, 0x40]);
		expect(decodeKey("lockUi", [1])).toBe(true);
		const p = PARAM_BY_IDX[61];
		const bytes = encodeRecord(p, { logic1: 1, mode1: 3, hyst1: 500 });
		expect(bytes).toEqual([1, 3, 0x01, 0xf4]);
		expect(decodeRecord(p, bytes)).toEqual({ logic1: 1, mode1: 3, hyst1: 500 });
	});
});
