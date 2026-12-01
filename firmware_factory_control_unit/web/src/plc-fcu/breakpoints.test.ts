// Breakpoints on the FCU: the IDE sets them file by file (after every download: once per POU), the device takes
// one BreakpointsRequest with every offset and queues at most two PLC requests. A request per file overflowed
// that queue ("plc: request queue full, request dropped", once per POU beyond the second). Regression test: the
// calls of one go become one request, and never more than one is on its way.
import { beforeEach, describe, expect, it, vi } from "vitest";

const net = vi.hoisted(() => ({ sent: [] as number[][], pending: [] as (() => void)[], hold: false }));

vi.mock("../core/ws-client.ts", async () => {
	const { plc } = await import("../../generated/ws-protocol.ts");
	return {
		registerWsProtocolListener: () => () => undefined,
		wsRequest: (_ns: number, _encode: unknown, response: unknown) => {
			if (response !== plc.BreakpointsResponse) return new Promise(() => undefined);  // nothing else here
			net.sent.push([...fake.offsets]);
			const answer = { ok: true, message: "" };
			if (!net.hold) return Promise.resolve(answer);
			return new Promise((resolve) => net.pending.push(() => resolve(answer)));
		},
	};
});
// a debugger without a program: every line is a statement, its offset the line number
const fake = vi.hoisted(() => ({ offsets: [] as number[] }));
vi.mock("@fiab/plc/ide/debugger.ts", () => ({
	Debugger: class {
		private files = new Map<string, number[]>();
		setBreakpoints(file: string, lines: number[]): number[] {
			this.files.set(file, lines);
			fake.offsets = [...this.files.values()].flat().sort((a, b) => a - b);
			return lines;
		}
		breakpointOffsets(): number[] {
			return fake.offsets;
		}
	},
}));

import { FcuDevice } from "./fcu-device.ts";
import type { DebugInfo } from "@fiab/plc/compiler/compiler.ts";

function device(): FcuDevice {
	const d = new FcuDevice();
	d.debug = {} as DebugInfo;  // the program on the device is known in this browser
	return d;
}

const settle = () => new Promise((r) => setTimeout(r, 0));

beforeEach(() => {
	net.sent = [];
	net.pending = [];
	net.hold = false;
	fake.offsets = [];
});

describe("FCU breakpoints", () => {
	it("the files set in one go become ONE request with every offset", async () => {
		const d = device();
		for (let i = 0; i < 8; i++) d.setBreakpoints(`POU${i}`, i % 2 ? [] : [10 + i]);  // after a download: every POU
		await settle();
		expect(net.sent).toEqual([[10, 12, 14, 16]]);
	});

	it("one request at a time: a change while one is on its way follows it, with the newest set", async () => {
		const d = device();
		net.hold = true;
		d.setBreakpoints("A", [1]);
		await settle();
		expect(net.sent).toEqual([[1]]);
		d.setBreakpoints("B", [2]);
		d.setBreakpoints("C", [3]);
		await settle();
		expect(net.sent.length).toBe(1);  // still waiting for the first answer
		net.pending.shift()!();
		await settle();
		expect(net.sent).toEqual([[1], [1, 2, 3]]);
		net.pending.shift()!();
		await settle();
		expect(net.sent.length).toBe(2);
	});
});
