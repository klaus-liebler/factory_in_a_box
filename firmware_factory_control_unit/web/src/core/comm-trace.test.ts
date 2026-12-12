import { describe, expect, it } from "vitest";
import { comm } from "../../generated/ws-protocol.ts";
import { REGIONS } from "../../generated/register-map.ts";
import { filterRows, type TraceAnswer, type TraceEntry, TraceReader, traceCsv, traceRow, valueText } from "./comm-trace.ts";

const { Protocol, Transport, ValueKind } = comm;

function entry(e: Partial<Omit<TraceEntry, "text">> & { text?: string }): TraceEntry {
	const bytes = [...new TextEncoder().encode(e.text ?? "")];
	return {
		protocol: Protocol.ModbusTcp, transport: Transport.Ethernet, kind: ValueKind.None, error: 0, code: 0, count: 0, timeMs: 0, peer: 0, target: 0,
		item: 0, value: 0, status: 0, ...e, text: [...bytes, ...new Array<number>(32 - bytes.length).fill(0)],
	};
}
const show = (e: Parameters<typeof entry>[0]) => {
	const r = traceRow(entry(e), 0, 0);
	return [r.operation, r.target, r.value, r.result];
};

describe("trace lines", () => {
	it("names the Modbus registers", () => {
		const registers = REGIONS.flatMap((r) => r.registers);
		const health = registers.find((r) => r.name === "HEALTH_STATE")!;
		expect(show({ code: 4, target: health.address, count: 1, kind: ValueKind.Unsigned, value: 3 })).toEqual(["Input lesen", `${health.address} HEALTH_STATE`, "3", ""]);
		const signed = registers.find((r) => r.bank === "holding" && r.signed && !r.combine)!;
		expect(show({ code: 6, target: signed.address, count: 1, kind: ValueKind.Unsigned, value: 0xfffe })[2]).toBe("-2");
		expect(show({ code: 3, target: 60000, count: 5, error: 1, status: 2 })).toEqual(["Holding lesen", "60000–60004", "", "Adresse ungültig (2)"]);
		expect(show({ protocol: Protocol.ModbusRtu, error: 1 })).toEqual(["Telegramm", "", "", "CRC oder Länge falsch"]);
	});

	it("shows OPC UA nodes and status codes with the top bit set", () => {
		expect(show({ protocol: Protocol.OpcUa, code: 631, count: 3, target: 5000, item: (1 << 16) | 13, text: "BlockSlot", kind: ValueKind.Unsigned, value: 7 }))
			.toEqual(["Read", "BlockSlot · ns=1;i=5000 (+2)", "7", ""]);
		expect(show({ protocol: Protocol.OpcUa, code: 673, count: 1, target: 9, item: 13, error: 1, status: 0x80340000 })[3]).toBe("Knoten unbekannt (0x80340000)");
		expect(show({ protocol: Protocol.OpcUa, code: 461 })).toEqual(["CreateSession", "", "", ""]);
	});

	it("tells BACnet's reject, abort and error apart", () => {
		expect(show({ protocol: Protocol.Bacnet, code: 12, target: (2 << 22) | 12, item: 85, text: "TEMP", kind: ValueKind.Real, value: 0x41ac0000 }))
			.toEqual(["ReadProperty", "AV:12 TEMP · Present_Value", "21,5", ""]);
		expect(show({ protocol: Protocol.Bacnet, code: 99, error: 1, status: 0x80000009 })[3]).toBe("Reject 9");
		expect(show({ protocol: Protocol.Bacnet, code: 14, error: 1, status: 0x40000004 })[3]).toBe("Abort 4");
		expect(show({ protocol: Protocol.Bacnet, code: 12, error: 1, status: (1 << 16) | 31 })[3]).toBe("Fehler Klasse 1, Code 31");
		expect(show({ protocol: Protocol.Bacnet, code: 0x108 })[0]).toBe("Who-Is");
	});

	it("shows SDOs, states and topics", () => {
		expect(show({ protocol: Protocol.CanOpen, code: 1, target: 0x6000, item: 1, count: 2, text: "HEALTH_STATE", kind: ValueKind.Unsigned, value: 4 }))
			.toEqual(["SDO lesen", "0x6000:01 HEALTH_STATE", "4", ""]);
		expect(show({ protocol: Protocol.EtherCat, code: 3, target: 0x6000, item: 99, error: 1, status: 0x06090011 })[3]).toContain("Subindex existiert nicht");
		expect(show({ protocol: Protocol.EtherCat, code: 6, target: 8, item: 4, error: 1, status: 0x1b })).toEqual(["Zustand", "OP → SAFE-OP", "", "0x001b SyncManager-Watchdog abgelaufen"]);
		expect(show({ protocol: Protocol.Mqtt, code: 0x103, text: "fcu/status online" })).toEqual(["Publish", "fcu/status online", "", ""]);
		expect(show({ protocol: Protocol.Https, text: "GET /api/session", status: 200 })).toEqual(["Anfrage", "GET /api/session", "", "HTTP 200"]);
	});

	it("shows the values by their kind", () => {
		expect([[ValueKind.Unsigned, 0xffffffff], [ValueKind.Signed, 0xffffffff], [ValueKind.Boolean, 1], [ValueKind.None, 5]].map(([k, v]) => valueText(k, v))).toEqual(["4294967295", "-1", "wahr", ""]);
	});

	it("turns the device time into the wall clock, across its wrap", () => {
		expect(traceRow(entry({ timeMs: 0xfffffff0 }), 0x10, 10_000).at).toBe(10_000 - 0x20);
	});
});

/** A device that keeps 8 entries and answers with 3. */
class Device {
	total = 0;
	requests: number[] = [];
	answer = (from: number): Promise<TraceAnswer> => {
		this.requests.push(from);
		const oldest = Math.max(0, this.total - 8);
		const first = from < oldest || from > this.total ? oldest : from;
		const entries = [];
		for (let i = first; i < Math.min(this.total, first + 3); i++) entries.push(entry({ code: 3, target: 60000 + i, count: 1 }));
		return Promise.resolve({ first, total: this.total, nowMs: 0, entries });
	};
}
const targets = (r: TraceReader) => r.rows.map((x) => Number(x.target) - 60000);

describe("TraceReader", () => {
	it("fetches all there is, then only the new entries", async () => {
		const device = new Device(), reader = new TraceReader(device.answer);
		device.total = 7;
		await reader.poll();
		expect(targets(reader)).toEqual([0, 1, 2, 3, 4, 5, 6]);
		device.total = 8;
		device.requests = [];
		await reader.poll();
		expect(device.requests).toEqual([7]);
		expect(targets(reader)).toEqual([0, 1, 2, 3, 4, 5, 6, 7]);
		expect(reader.lost).toBe(0);
	});

	it("counts what the device overwrote, but not what was before the page was opened", async () => {
		const device = new Device(), reader = new TraceReader(device.answer);
		device.total = 100;
		await reader.poll();
		expect(reader.lost).toBe(0);
		expect(targets(reader)[0]).toBe(92);
		device.total = 120;
		await reader.poll();
		expect(reader.lost).toBe(12);
	});

	it("goes on after a restart of the device", async () => {
		const device = new Device(), reader = new TraceReader(device.answer);
		device.total = 50;
		await reader.poll();
		device.total = 2;
		await reader.poll();
		expect(targets(reader).slice(-2)).toEqual([0, 1]);
		expect(reader.lost).toBe(0);
	});
});

describe("filter and CSV", () => {
	const rows = [entry({ code: 3, target: 60001, count: 1 }), entry({ protocol: Protocol.Mqtt, code: 3, text: "=cmd;\"x\"" }), entry({ code: 3, target: 60002, count: 1, error: 1, status: 2 })]
		.map((e) => traceRow(e, 0, 0));

	it("filters by protocol, errors and words", () => {
		const all = { protocol: null, errorsOnly: false, text: "" };
		expect(filterRows(rows, all)).toHaveLength(3);
		expect(filterRows(rows, { ...all, protocol: Protocol.Mqtt })).toEqual([rows[1]]);
		expect(filterRows(rows, { ...all, errorsOnly: true })).toEqual([rows[2]]);
		expect(filterRows(rows, { ...all, text: "LESEN 60001" })).toEqual([rows[0]]);
	});

	it("quotes cells and disarms formulas", () => {
		const lines = traceCsv(rows).split("\r\n");
		expect(lines).toHaveLength(5);
		expect(lines[2]).toContain(`;Empfangen;"'=cmd;""x""";`);
	});
});
