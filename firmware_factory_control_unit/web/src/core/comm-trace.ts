// The trace of the communication links (schema/best_binary_buffers/comm.cs, src/comm_trace.hpp): fetches the
// device's entries and turns their numbers into readable lines. What the numbers mean depends on the protocol:
// the table in rto5s/include/rtos/trace.hpp.
import { comm } from "../../generated/ws-protocol.ts";
import { REGIONS, type RegisterDef } from "../../generated/register-map.ts";
import { ipText, PROTOCOL_NAMES, TRANSPORT_NAMES } from "./comm.ts";
import { alCodeText, sdoAbortText, stateName } from "./ethercat.ts";
import { mqttErrorText } from "./mqtt.ts";
import { wsRequest } from "./ws-client.ts";

export type TraceEntry = comm.TraceEntry;
export type TraceAnswer = comm.TraceResponse.Payload;

/** One line of the trace. */
export interface TraceRow {
	/** Wall clock of the browser, ms since 1970. */
	at: number;
	protocol: number;
	transport: number;
	error: boolean;
	peer: string;
	operation: string;
	target: string;
	value: string;
	result: string;
}

const hex = (v: number, digits: number): string => `0x${(v >>> 0).toString(16).toUpperCase().padStart(digits, "0")}`;

const MODBUS_FUNCTIONS: Record<number, string> = { 3: "Holding lesen", 4: "Input lesen", 6: "Register schreiben", 16: "Register schreiben" };
const MODBUS_EXCEPTIONS: Record<number, string> = { 1: "Funktion unbekannt", 2: "Adresse ungültig", 3: "Wert ungültig", 4: "Gerätefehler", 6: "beschäftigt" };

const OPCUA_SERVICES: Record<number, string> = {
	422: "FindServers", 428: "GetEndpoints", 446: "OpenSecureChannel", 452: "CloseSecureChannel", 461: "CreateSession", 467: "ActivateSession", 473: "CloseSession", 527: "Browse", 533: "BrowseNext",
	554: "TranslateBrowsePaths", 560: "RegisterNodes", 566: "UnregisterNodes", 631: "Read", 673: "Write", 751: "CreateMonitoredItems",
	763: "ModifyMonitoredItems", 769: "SetMonitoringMode", 775: "SetTriggering", 781: "DeleteMonitoredItems", 787: "CreateSubscription",
	793: "ModifySubscription", 799: "SetPublishingMode", 832: "Republish", 841: "TransferSubscriptions", 847: "DeleteSubscriptions",
};
const OPCUA_STATUS: Record<number, string> = {
	0x800b0000: "Dienst nicht unterstützt", 0x801f0000: "keine Berechtigung", 0x80210000: "Anmeldung ungültig", 0x80250000: "Sitzung ungültig",
	0x80270000: "Sitzung nicht aktiviert", 0x80340000: "Knoten unbekannt", 0x80350000: "Attribut ungültig", 0x803a0000: "nicht lesbar",
	0x803b0000: "nicht schreibbar", 0x803c0000: "Wert außerhalb des Bereichs", 0x80740000: "Datentyp passt nicht",
};

const BACNET_CONFIRMED: Record<number, string> = {
	0: "AcknowledgeAlarm", 3: "GetAlarmSummary", 4: "GetEnrollmentSummary", 5: "SubscribeCOV", 12: "ReadProperty", 14: "ReadPropertyMultiple",
	15: "WriteProperty", 16: "WritePropertyMultiple", 17: "DeviceCommunicationControl", 20: "ReinitializeDevice", 26: "ReadRange",
	28: "SubscribeCOVProperty", 29: "GetEventInformation",
};
const BACNET_UNCONFIRMED: Record<number, string> = {
	0: "I-Am", 1: "I-Have", 2: "COV-Notification", 3: "Event-Notification", 6: "TimeSynchronization", 7: "Who-Has", 8: "Who-Is", 9: "UTC-TimeSynchronization",
};
const BACNET_OBJECTS: Record<number, string> = { 0: "AI", 1: "AO", 2: "AV", 3: "BI", 4: "BO", 5: "BV", 8: "Device", 13: "MSI", 14: "MSO", 15: "NC", 19: "MSV", 20: "TrendLog", 56: "NetworkPort" };
const BACNET_PROPERTIES: Record<number, string> = { 8: "alle", 28: "Description", 75: "Object_Identifier", 76: "Object_List", 77: "Object_Name", 85: "Present_Value", 87: "Priority_Array", 103: "Reliability", 111: "Status_Flags", 117: "Units" };

const NMT_COMMANDS: Record<number, string> = { 0x01: "Start", 0x02: "Stop", 0x80: "Pre-Operational", 0x81: "Reset Node", 0x82: "Reset Communication" };

const SDO_UPLOAD = 1, SDO_DOWNLOAD = 2, SDO_ABORT = 3, NMT = 4, EMERGENCY = 5, AL_STATE = 6;
const MQTT_OUT = 0x100, BACNET_UNCONFIRMED_SERVICE = 0x100;

/** Register address -> its definition, also for the second word of a 32-bit value. */
function registerIndex(bank: RegisterDef["bank"]): Map<number, RegisterDef> {
	const index = new Map<number, RegisterDef>();
	for (const region of REGIONS) for (const r of region.registers) {
		if (r.bank !== bank) continue;
		for (let i = 0; i < (r.combine?.count ?? 1); i++) index.set(r.address + i, r);
	}
	return index;
}
const REGISTERS = { holding: registerIndex("holding"), input: registerIndex("input") };

const floatView = new DataView(new ArrayBuffer(4));

export function valueText(kind: number, bits: number): string {
	switch (kind) {
		case comm.ValueKind.Unsigned: return (bits >>> 0).toString();
		case comm.ValueKind.Signed: return (bits | 0).toString();
		case comm.ValueKind.Boolean: return bits ? "wahr" : "falsch";
		case comm.ValueKind.Real:
			floatView.setUint32(0, bits >>> 0);
			return Number(floatView.getFloat32(0).toPrecision(7)).toString().replace(".", ",");
		default: return "";
	}
}

const decoder = new TextDecoder();

export function entryText(e: TraceEntry): string {
	const end = e.text.indexOf(0);
	return decoder.decode(new Uint8Array(end < 0 ? e.text : e.text.slice(0, end)));
}

type Line = Pick<TraceRow, "operation" | "target" | "value" | "result">;

function modbusLine(e: TraceEntry, value: string): Line {
	if (e.code === 0) return { operation: "Telegramm", target: "", value: "", result: "CRC oder Länge falsch" };
	const bank = e.code === 4 ? "input" : "holding";
	const known = e.code in MODBUS_FUNCTIONS;
	const def = known ? REGISTERS[bank].get(e.target) : undefined;
	const range = e.count > 1 ? `${e.target}–${e.target + e.count - 1}` : `${e.target}`;
	const single = def !== undefined && (def.combine?.count ?? 1) === 1;
	return {
		operation: MODBUS_FUNCTIONS[e.code] ?? `Funktion ${e.code}`,
		target: !known ? "" : def ? `${range} ${def.name}${e.count > (def.combine?.count ?? 1) ? " …" : ""}` : range,
		value: value !== "" && single && def.signed ? ((e.value << 16) >> 16).toString() : value,
		result: e.error ? `${MODBUS_EXCEPTIONS[e.status] ?? "Ausnahme"} (${e.status})` : "",
	};
}

function opcUaLine(e: TraceEntry, value: string, text: string): Line {
	const nodes = e.code === 631 || e.code === 673;
	const id = `ns=${e.item >>> 16};${e.target === 0 && text ? `s=${text}` : `i=${e.target}`}`;
	const attribute = e.item & 0xffff;
	const more = e.count > 1 ? ` (+${e.count - 1})` : "";
	return {
		operation: OPCUA_SERVICES[e.code] ?? `Dienst ${e.code}`,
		target: !nodes || e.count === 0 ? "" : `${text && e.target !== 0 ? `${text} · ` : ""}${id}${attribute === 13 ? "" : ` Attribut ${attribute}`}${more}`,
		value,
		result: e.status ? `${OPCUA_STATUS[e.status >>> 0] ?? "Fehler"} (${hex(e.status, 8)})` : "",
	};
}

function bacnetLine(e: TraceEntry, value: string, text: string): Line {
	const service = e.code & 0xff;
	if (e.code & BACNET_UNCONFIRMED_SERVICE) return { operation: BACNET_UNCONFIRMED[service] ?? `Dienst ${service}`, target: "", value: "", result: "" };
	const type = e.target >>> 22;
	const object = `${BACNET_OBJECTS[type] ?? `Typ ${type}`}:${e.target & 0x3fffff}`;
	const reason = e.status & 0xffff;
	return {
		operation: BACNET_CONFIRMED[service] ?? `Dienst ${service}`,
		target: e.item === 0 ? "" : `${object}${text ? ` ${text}` : ""} · ${BACNET_PROPERTIES[e.item] ?? `Property ${e.item}`}`,
		value,
		result: !e.error ? "" : e.status >>> 31 ? `Reject ${reason}` : e.status & 0x40000000 ? `Abort ${reason}` : e.status ? `Fehler Klasse ${e.status >>> 16}, Code ${reason}` : "teilweise abgelehnt",
	};
}

function mqttLine(e: TraceEntry, value: string, text: string): Line {
	if (e.error) return { operation: "Verbindung", target: text, value: "", result: mqttErrorText(e.status) };
	if (e.code & MQTT_OUT) return { operation: "Publish", target: text, value, result: "" };
	return e.code === 2 ? { operation: "Verbunden", target: text, value: "", result: "" } : { operation: "Empfangen", target: text, value, result: "" };
}

function objectLine(e: TraceEntry, value: string, text: string): Line {
	const target = `${hex(e.target, 4)}:${hex(e.item, 2).slice(2)}${text ? ` ${text}` : ""}`;
	switch (e.code) {
		case SDO_UPLOAD: return { operation: "SDO lesen", target, value: value || `${e.count} Bytes`, result: "" };
		case SDO_DOWNLOAD: return { operation: "SDO schreiben", target, value: value || `${e.count} Bytes`, result: "" };
		case SDO_ABORT: return { operation: "SDO-Abbruch", target, value: "", result: sdoAbortText(e.status) };
		case NMT: return { operation: "NMT", target: NMT_COMMANDS[e.target] ?? hex(e.target, 2), value: "", result: "" };
		case EMERGENCY: return { operation: "Emergency", target: "", value: "", result: e.error ? hex(e.status, 4) : "Fehler behoben" };
		case AL_STATE: return { operation: "Zustand", target: `${stateName(e.target)} → ${stateName(e.item)}`, value: "", result: e.error ? alCodeText(e.status) : "" };
		default: return { operation: `? ${e.code}`, target, value, result: "" };
	}
}

function line(e: TraceEntry): Line {
	const value = valueText(e.kind, e.value), text = entryText(e);
	switch (e.protocol) {
		case comm.Protocol.ModbusTcp:
		case comm.Protocol.ModbusRtu: return modbusLine(e, value);
		case comm.Protocol.OpcUa: return opcUaLine(e, value, text);
		case comm.Protocol.Bacnet: return bacnetLine(e, value, text);
		case comm.Protocol.Mqtt: return mqttLine(e, value, text);
		case comm.Protocol.Https: return { operation: "Anfrage", target: text, value: "", result: `HTTP ${e.status}` };
		default: return objectLine(e, value, text);
	}
}

/** `now`: the browser's clock when the answer with the device time `nowMs` came. */
export function traceRow(e: TraceEntry, nowMs: number, now: number): TraceRow {
	return {
		at: now - ((nowMs - e.timeMs) >>> 0), protocol: e.protocol, transport: e.transport, error: e.error !== 0,
		peer: e.peer ? ipText(e.peer) : "", ...line(e),
	};
}

/** The browser keeps more lines than the device. */
export const MAX_ROWS = 1000;

/** Fetches everything new: the device answers with a few entries at a time. */
export class TraceReader {
	rows: TraceRow[] = [];
	/** Entries the device had overwritten before they were fetched. */
	lost = 0;
	private next: number | null = null;

	constructor(private readonly request: (from: number) => Promise<TraceAnswer> = fetchTrace) {}

	async poll(now: () => number = Date.now): Promise<void> {
		// at most one ring per poll, however fast the device records
		for (let i = 0; i < 10; i++) {
			const from = this.next ?? 0;
			const a = await this.request(from);
			if (this.next !== null && a.first > from) this.lost += a.first - from;
			const at = now();
			this.rows = [...this.rows, ...a.entries.map((e) => traceRow(e, a.nowMs, at))].slice(-MAX_ROWS);
			this.next = a.first + a.entries.length;
			if (a.entries.length === 0 || this.next >= a.total) return;
		}
	}

	clear(): void {
		this.rows = [];
		this.lost = 0;
	}
}

function fetchTrace(from: number): Promise<TraceAnswer> {
	return wsRequest(comm.NAMESPACE_ID, (id) => comm.TraceRequest.encode({ from }, id), comm.TraceResponse);
}

export interface TraceFilter {
	/** null: all */
	protocol: number | null;
	errorsOnly: boolean;
	text: string;
}

export function filterRows(rows: readonly TraceRow[], f: TraceFilter): TraceRow[] {
	const words = f.text.toLowerCase().split(/\s+/).filter(Boolean);
	return rows.filter((r) => {
		if ((f.protocol !== null && r.protocol !== f.protocol) || (f.errorsOnly && !r.error)) return false;
		const all = `${r.peer} ${r.operation} ${r.target} ${r.value} ${r.result}`.toLowerCase();
		return words.every((w) => all.includes(w));
	});
}

const two = (v: number, n = 2): string => v.toString().padStart(n, "0");

export function timeText(at: number): string {
	const d = new Date(at);
	return `${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())},${two(d.getMilliseconds(), 3)}`;
}

/** A CSV cell. Names and topics come from other devices: a leading =, +, - or @ would be a formula in Excel. */
function cell(text: string): string {
	const safe = /^[=+\-@\t\r]/.test(text) && !/^-?\d+(,\d+)?$/.test(text) ? `'${text}` : text;
	return /[";\r\n]/.test(safe) ? `"${safe.replaceAll('"', '""')}"` : safe;
}

/** For a German Excel: semicolons and a byte order mark. */
export function traceCsv(rows: readonly TraceRow[]): string {
	const lines = rows.map((r) => {
		const d = new Date(r.at);
		return [`${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())}`, timeText(r.at), PROTOCOL_NAMES[r.protocol] ?? "?", TRANSPORT_NAMES[r.transport] ?? "?",
			r.peer, r.operation, r.target, r.value, r.result, r.error ? "ja" : ""].map(cell).join(";");
	});
	return `﻿${["Datum;Uhrzeit;Protokoll;Transport;Partner;Vorgang;Ziel;Wert;Ergebnis;Fehler", ...lines].join("\r\n")}\r\n`;
}
