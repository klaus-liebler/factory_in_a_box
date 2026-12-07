// Reading the registers page by page (registers.ts fetchRegisters(), src/register_space.hpp): every
// request within a page, both tables read to their end, no page ending inside a 32-bit value.
import { beforeEach, describe, expect, it, vi } from "vitest";
import { modbus } from "../../generated/ws-protocol.ts";
import { REGIONS } from "../../generated/register-map.ts";

const dev = vi.hoisted(() => ({ holding: [] as number[], input: [] as number[], requests: [] as Record<string, number>[], refuse: false }));

vi.mock("./ws-client.ts", () => ({
	wsRequest: async (_ns: number, encode: (id: number) => Uint8Array) => {
		const frame = encode(1);
		const req = modbus.GetRegistersRequest.decode(new DataView(frame.buffer, frame.byteOffset, frame.byteLength), 0);
		dev.requests.push({ ...req });
		// the device's rule (fcu::register_space::page): start within the table, at most a page
		const page = (start: number, count: number, table: number[]) => {
			if (dev.refuse || start > table.length || count > 300) throw new Error("register range");
			return table.slice(start, start + count);
		};
		const answer = {
			holdingStart: req.holdingStart, holdingTotal: dev.holding.length, holding: page(req.holdingStart, req.holdingCount, dev.holding),
			inputStart: req.inputStart, inputTotal: dev.input.length, input: page(req.inputStart, req.inputCount, dev.input),
		};
		// through the real encoding, as the device sends it
		const bytes = modbus.RegistersMessage.encode(answer, 1);
		return modbus.RegistersMessage.decode(new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength), 0);
	},
}));

import { fetchRegisters, pageCount, REGISTER_PAGE } from "./registers.ts";

const table = (n: number, base: number) => Array.from({ length: n }, (_, i) => (base + i) & 0xffff);

beforeEach(() => {
	dev.requests = [];
});

describe("registers in pages", () => {
	it("small tables: one request, as before", async () => {
		dev.holding = table(112, 1000);
		dev.input = table(262, 5000);
		const v = await fetchRegisters();
		expect(v.holding).toEqual(dev.holding);
		expect(v.input).toEqual(dev.input);
		expect(dev.requests).toHaveLength(1);
		expect(dev.requests[0]).toEqual({ holdingStart: 0, holdingCount: pageCount("holding", 0), inputStart: 0, inputCount: pageCount("input", 0) });
	});

	it("the whole address space 0..599: two pages per table, never more than a page", async () => {
		dev.holding = table(600, 0);
		dev.input = table(600, 30000);
		const v = await fetchRegisters();
		expect(v.holding).toEqual(dev.holding);
		expect(v.input).toEqual(dev.input);
		expect(dev.requests.length).toBeGreaterThanOrEqual(2);
		expect(dev.requests.length).toBeLessThanOrEqual(3);
		for (const r of dev.requests) {
			expect(r.holdingCount).toBeLessThanOrEqual(REGISTER_PAGE);
			expect(r.inputCount).toBeLessThanOrEqual(REGISTER_PAGE);
		}
	});

	it("tables of different size: the shorter one is no longer asked for", async () => {
		dev.holding = table(50, 0);
		dev.input = table(450, 0);
		const v = await fetchRegisters();
		expect(v.input).toHaveLength(450);
		expect(dev.requests[1].holdingCount).toBe(0);
		expect(dev.requests[1].inputStart).toBe(dev.requests[0].inputCount);
	});

	it("empty tables: one request, empty values", async () => {
		dev.holding = [];
		dev.input = [];
		expect(await fetchRegisters()).toEqual({ holding: [], input: [] });
		expect(dev.requests).toHaveLength(1);
	});

	it("a page does not end inside a value of two registers", () => {
		const pair = REGIONS.flatMap((r) => r.registers).find((d) => (d.combine?.count ?? 1) === 2)!;
		expect(pair).toBeDefined();
		const start = pair.address + 1 - REGISTER_PAGE;  // a whole page would end between its words
		expect(pageCount(pair.bank, start)).toBe(pair.address - start);
		expect(pageCount(pair.bank, pair.address + 2 - REGISTER_PAGE)).toBe(REGISTER_PAGE);  // ends behind it
	});

	it("a refused request rejects the read", async () => {
		dev.holding = table(10, 0);
		dev.input = table(400, 0);
		dev.refuse = true;  // e.g. a device whose page is smaller
		await expect(fetchRegisters()).rejects.toThrow("register range");
		dev.refuse = false;
	});
});
