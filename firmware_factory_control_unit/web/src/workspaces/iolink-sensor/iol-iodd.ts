// The device description (IODD replica) of the teaching light barrier RL-16 IOL: indices, subindices, data
// types, ranges, enumerations, menu groups, system commands, events and ISDU error codes, and the coding of
// values on the line (big endian, records with bit offsets from the LSB, as the IODD describes them).
// The firmware has the same table (src/features/iolink_sensor/model.cpp); the browser prototype the
// original (io-link-sensor/quelle/src/iodd.js). Structure after the IO-Link Smart Sensor Profile (SSC,
// teach commands); indices from 64 on are vendor specific and chosen here.

export const VENDOR_ID = 0x0f1a; // teaching model: invented, no registered vendor
export const DEVICE_ID = 0x00a216;
export const DEVICE_ID_ALT = 0x00a217; // "RL-16 IOL-T": exercise "wrong device plugged"

export type IoddType = "UIntegerT" | "IntegerT" | "BooleanT" | "StringT" | "RecordT" | "ArrayT" | "ProcessDataT";
export type Access = "ro" | "wo" | "rw";
export type Group = "sys" | "lock" | "ident" | "diag" | "pd" | "teach" | "q1" | "q2" | "io" | "time";

/** A value of the device: a simple parameter (sub 0) or an element of a record. */
export interface Var {
	key: string;
	name: string;
	type: IoddType;
	bits: number;
	len?: number; // StringT: bytes
	bitOffset?: number;
	min?: number;
	max?: number;
	def?: number | string | boolean;
	unit?: string;
	enum?: Record<number, string>;
	desc?: string;
}
export interface Sub extends Var {
	sub: number;
	bitOffset: number;
}
export interface Param extends Partial<Var> {
	idx: number;
	name: string;
	type: IoddType;
	bits: number;
	access: Access;
	grp: Group;
	ds?: boolean;
	subs?: Sub[];
}
/** A value with its place: index, subindex, access, data storage, group. */
export interface VarDef extends Var {
	idx: number;
	sub: number;
	access: Access;
	ds: boolean;
	grp: Group;
	parent: Param;
}

const U8 = { type: "UIntegerT", bits: 8 } as const;
const U16 = { type: "UIntegerT", bits: 16 } as const;
const U32 = { type: "UIntegerT", bits: 32 } as const;
const I8 = { type: "IntegerT", bits: 8 } as const;
const B = { type: "BooleanT", bits: 1 } as const;
const S = (n: number) => ({ type: "StringT" as const, bits: n * 8, len: n });

export const PARAMS: Param[] = [
	{ idx: 2, name: "System Command", ...U8, access: "wo", grp: "sys", desc: "Löst Teach-Vorgänge und Gerätefunktionen aus (siehe Liste der Kommandos)." },
	{
		idx: 12, name: "Device Access Locks", type: "RecordT", bits: 16, access: "rw", grp: "lock", ds: false,
		desc: "Sperren für Parametrierung, Data Storage und lokale Bedienung (Teach-Taste, Drehschalter).",
		subs: [
			{ sub: 1, key: "lockParam", name: "Parameter (write) access lock", ...B, bitOffset: 0, def: false, desc: "Sperrt Schreibzugriffe per IO-Link (außer auf Index 12)." },
			{ sub: 2, key: "lockDs", name: "Data storage lock", ...B, bitOffset: 1, def: false, desc: "Gerät meldet lokale Änderungen nicht mehr an den Master (kein Upload)." },
			{ sub: 4, key: "lockUi", name: "Local user interface lock", ...B, bitOffset: 3, def: false, desc: "Teach-Taste und Drehschalter wirkungslos." },
		],
	},
	{ idx: 16, key: "vendorName", name: "Vendor Name", ...S(16), access: "ro", grp: "ident", desc: "Herstellername" },
	{ idx: 17, key: "vendorText", name: "Vendor Text", ...S(40), access: "ro", grp: "ident" },
	{ idx: 18, key: "productName", name: "Product Name", ...S(16), access: "ro", grp: "ident" },
	{ idx: 19, key: "productId", name: "Product ID", ...S(12), access: "ro", grp: "ident", desc: "Bestellbezeichnung" },
	{ idx: 20, key: "productText", name: "Product Text", ...S(48), access: "ro", grp: "ident" },
	{ idx: 21, key: "serial", name: "Serial Number", ...S(8), access: "ro", grp: "ident" },
	{ idx: 22, key: "hwVersion", name: "Hardware Revision", ...S(4), access: "ro", grp: "ident" },
	{ idx: 23, key: "fwVersion", name: "Firmware Revision", ...S(8), access: "ro", grp: "ident" },
	{ idx: 24, key: "appTag", name: "Application Specific Tag", ...S(32), access: "rw", ds: true, grp: "ident", def: "***", desc: "Frei wählbarer Anlagenname, z. B. „Band 1 Einlauf“." },
	{ idx: 25, key: "funcTag", name: "Function Tag", ...S(32), access: "rw", ds: true, grp: "ident", def: "***", desc: "Funktionskennzeichen (z. B. „=FB1-B1“)." },
	{ idx: 26, key: "locTag", name: "Location Tag", ...S(32), access: "rw", ds: true, grp: "ident", def: "***", desc: "Ortskennzeichen (z. B. „+FiaB“)." },
	{ idx: 36, key: "devStatus", name: "Device Status", ...U8, access: "ro", grp: "diag", enum: { 0: "Gerät arbeitet fehlerfrei", 1: "Wartung erforderlich", 2: "Außerhalb der Spezifikation", 3: "Funktionsprüfung", 4: "Fehler" } },
	{ idx: 37, key: "detStatus", name: "Detailed Device Status", type: "ArrayT", bits: 9 * 8, access: "ro", grp: "diag", desc: "Bis zu 3 anstehende Ereignisse (je 3 Byte: Qualifier, Code)." },
	{ idx: 40, key: "pdIn", name: "Process Data Input", type: "ProcessDataT", bits: 16, access: "ro", grp: "pd", desc: "Aktuelle Prozessdaten (wie im zyklischen Datenverkehr)." },
	{ idx: 58, key: "teachCh", name: "Teach-in Channel", ...U8, access: "rw", grp: "teach", def: 0, enum: { 0: "Standard (SSC1)", 1: "SSC1 (Q1)", 2: "SSC2" }, desc: "Auf welchen Schaltkanal sich die Teach-Kommandos beziehen." },
	{
		idx: 59, name: "Teach-in Result", type: "RecordT", bits: 8, access: "ro", grp: "teach",
		subs: [
			{ sub: 1, key: "teachState", name: "Teach state", type: "UIntegerT", bits: 4, bitOffset: 0, enum: { 0: "IDLE", 1: "SP1 SUCCESS", 2: "SP2 SUCCESS", 3: "SP1/SP2 SUCCESS", 4: "WAIT FOR COMMAND", 5: "BUSY", 7: "ERROR" } },
			{ sub: 2, key: "flagTp1", name: "Flag SP1 TP1", ...B, bitOffset: 4 },
			{ sub: 3, key: "flagTp2", name: "Flag SP1 TP2", ...B, bitOffset: 5 },
		],
	},
	{
		idx: 60, name: "SSC1 Param (Q1)", type: "RecordT", bits: 32, access: "rw", grp: "q1", ds: true,
		desc: "Schaltpunkte des Schaltkanals 1 in Digits des Empfangspegels (0…16383).",
		subs: [
			{ sub: 1, key: "sp1", name: "SP1 Schaltpunkt", ...U16, bitOffset: 16, min: 100, max: 16000, def: 6000, unit: "Digits", desc: "Schwelle des Empfangspegels." },
			{ sub: 2, key: "sp2", name: "SP2 Schaltpunkt", ...U16, bitOffset: 0, min: 0, max: 16000, def: 0, unit: "Digits", desc: "Nur in den Modi „Fenster“ und „Zweipunkt“." },
		],
	},
	{
		idx: 61, name: "SSC1 Config (Q1)", type: "RecordT", bits: 32, access: "rw", grp: "q1", ds: true,
		subs: [
			{ sub: 1, key: "logic1", name: "Switchpoint Logic", ...U8, bitOffset: 24, def: 0, enum: { 0: "High active – hellschaltend", 1: "Low active – dunkelschaltend" }, desc: "Hell: Q1 aktiv, wenn Licht ankommt (Strahl frei). Dunkel: Q1 aktiv, wenn der Strahl unterbrochen ist. Wird übersteuert, solange der Drehschalter nicht auf „M“ steht." },
			{ sub: 2, key: "mode1", name: "Switchpoint Mode", ...U8, bitOffset: 16, def: 1, enum: { 0: "Deaktiviert", 1: "Einpunkt", 2: "Fenster", 3: "Zweipunkt" } },
			{ sub: 3, key: "hyst1", name: "Switchpoint Hysteresis", ...U16, bitOffset: 0, min: 0, max: 4000, def: 0, unit: "Digits", desc: "0 = automatisch (10 % von SP1)." },
		],
	},
	{
		idx: 62, name: "SSC2 Param", type: "RecordT", bits: 32, access: "rw", grp: "q2", ds: true,
		subs: [
			{ sub: 1, key: "sp1b", name: "SP1 Schaltpunkt", ...U16, bitOffset: 16, min: 100, max: 16000, def: 9000, unit: "Digits" },
			{ sub: 2, key: "sp2b", name: "SP2 Schaltpunkt", ...U16, bitOffset: 0, min: 0, max: 16000, def: 0, unit: "Digits" },
		],
	},
	{
		idx: 63, name: "SSC2 Config", type: "RecordT", bits: 32, access: "rw", grp: "q2", ds: true,
		subs: [
			{ sub: 1, key: "logic2", name: "Switchpoint Logic", ...U8, bitOffset: 24, def: 0, enum: { 0: "High active", 1: "Low active" } },
			{ sub: 2, key: "mode2", name: "Switchpoint Mode", ...U8, bitOffset: 16, def: 0, enum: { 0: "Deaktiviert", 1: "Einpunkt", 2: "Fenster", 3: "Zweipunkt" } },
			{ sub: 3, key: "hyst2", name: "Switchpoint Hysteresis", ...U16, bitOffset: 0, min: 0, max: 4000, def: 0, unit: "Digits" },
		],
	},
	{ idx: 80, key: "teachMode", name: "Teach-Empfindlichkeit", ...U8, access: "rw", grp: "teach", ds: true, def: 0, enum: { 0: "Standard (SP1 = 50 % des Freipegels)", 1: "Transparente Objekte (SP1 = 85 %)", 2: "Hohe Funktionsreserve (SP1 = 25 %)" }, desc: "Wo der Schaltpunkt beim Einpunkt-Teach relativ zum freien Strahl gelegt wird." },
	{ idx: 91, key: "outType", name: "Q1 Ausgangsschaltung (Pin 4)", ...U8, access: "rw", grp: "io", ds: true, def: 3, enum: { 1: "PNP", 2: "NPN", 3: "Gegentakt (Push-Pull)" }, desc: "Nur im SIO-Betrieb wirksam. Die FCU-Eingänge erwarten NPN (aktiv = 0 V)." },
	{ idx: 92, key: "outType2", name: "Pin 2 Ausgangsschaltung", ...U8, access: "rw", grp: "io", ds: true, def: 3, enum: { 1: "PNP", 2: "NPN", 3: "Gegentakt (Push-Pull)" } },
	{ idx: 97, key: "senderOff", name: "Sender", ...U8, access: "rw", grp: "io", ds: false, def: 0, enum: { 0: "aktiv", 1: "aus (Testfunktion)" }, desc: "Schaltet die Sendediode ab – simuliert ein Objekt im Strahl (Funktionsprüfung der Verdrahtung)." },
	{ idx: 121, key: "pin2Cfg", name: "Pin 2 Konfiguration", ...U8, access: "rw", grp: "io", ds: true, def: 1, enum: { 0: "deaktiviert", 1: "Q1 invertiert (antivalent)", 2: "Schaltkanal SSC2", 3: "Warnausgang Verschmutzung (aktiv bei Warnung)" } },
	{ idx: 123, key: "knob", name: "Drehschalter-Stellung", ...U8, access: "ro", grp: "io", enum: { 0: "L – hellschaltend", 1: "D – dunkelschaltend", 2: "M – Einstellung über IO-Link" }, desc: "Lokaler Wahlschalter am Gerät. L und D übersteuern Index 61.1." },
	{ idx: 1085, key: "timerMode", name: "Zeitfunktion Q1", ...U8, access: "rw", grp: "time", ds: true, def: 0, enum: { 0: "aus", 1: "Einschaltverzögerung", 2: "Ausschaltverzögerung", 3: "Ein- und Ausschaltverzögerung", 4: "Impuls (Wischfunktion)" } },
	{ idx: 1087, key: "time1", name: "Zeit 1 (Ein / Impuls)", ...U16, access: "rw", grp: "time", ds: true, def: 100, min: 1, max: 30000, unit: "ms" },
	{ idx: 1088, key: "time2", name: "Zeit 2 (Aus)", ...U16, access: "rw", grp: "time", ds: true, def: 100, min: 1, max: 30000, unit: "ms" },
	{ idx: 179, key: "qorWarn", name: "Warnschwelle Funktionsreserve", ...U8, access: "rw", grp: "diag", ds: true, def: 15, min: 11, max: 40, unit: "× 0,1", desc: "Unterschreitet die Funktionsreserve diesen Wert, meldet der Sensor „Wartung erforderlich – Reinigung“ (Ereignis 0x8C40)." },
	{
		idx: 114, name: "Quality of Teach", type: "RecordT", bits: 16, access: "ro", grp: "diag", subs: [
			{ sub: 1, key: "qot1", name: "QoT SSC1", ...U8, bitOffset: 8, unit: "%" },
			{ sub: 2, key: "qot2", name: "QoT SSC2", ...U8, bitOffset: 0, unit: "%" },
		],
	},
	{ idx: 115, key: "qor", name: "Quality of Run (Funktionsreserve)", ...U16, access: "ro", grp: "diag", unit: "× 0,01", desc: "Verhältnis freier Empfangspegel / SP1. 1,00 = gerade noch sicher, < Warnschwelle = reinigen." },
	{ idx: 154, key: "temp", name: "Gerätetemperatur", ...I8, access: "ro", grp: "diag", unit: "°C" },
	{ idx: 180, key: "level", name: "Empfangspegel (live)", ...U16, access: "ro", grp: "diag", unit: "Digits" },
	{
		idx: 190, name: "Betriebsstunden", type: "RecordT", bits: 64, access: "ro", grp: "diag", subs: [
			{ sub: 1, key: "hoursTotal", name: "gesamt", ...U32, bitOffset: 32, unit: "h" },
			{ sub: 2, key: "hoursReset", name: "seit Reset", ...U32, bitOffset: 0, unit: "h" },
		],
	},
	{ idx: 191, key: "switchCount", name: "Schaltspiele Q1 (seit Reset)", ...U32, access: "ro", grp: "diag" },
	{ idx: 204, key: "findMe", name: "Find me", ...U8, access: "rw", grp: "ident", def: 0, enum: { 0: "aus", 1: "ein (alle LEDs blinken)" } },
];

export interface SystemCommand {
	code: number;
	name: string;
	desc: string;
}
export const SYSTEM_COMMANDS: SystemCommand[] = [
	{ code: 0x40, name: "Teach Apply", desc: "Schaltpunkt aus den gespeicherten Teach-Punkten TP1/TP2 berechnen" },
	{ code: 0x41, name: "Teach SP1 (Einpunkt)", desc: "Freien Strahl einlernen, SP1 nach Teach-Empfindlichkeit (Index 80)" },
	{ code: 0x43, name: "Teach SP1 TP1", desc: "Teach-Punkt 1 speichern (z. B. freier Strahl)" },
	{ code: 0x44, name: "Teach SP1 TP2", desc: "Teach-Punkt 2 speichern (z. B. Objekt im Strahl)" },
	{ code: 0x47, name: "Teach SP1 Start (dynamisch)", desc: "Pegel aufzeichnen, während Objekte durchfahren" },
	{ code: 0x48, name: "Teach SP1 Stop (dynamisch)", desc: "Aufzeichnung beenden, SP1 = Mitte zwischen Min. und Max." },
	{ code: 0x4f, name: "Teach Cancel", desc: "Teach abbrechen, alte Schaltpunkte bleiben" },
	{ code: 0x80, name: "Device Reset", desc: "Gerät neu starten" },
	{ code: 0x81, name: "Application Reset", desc: "Technologieparameter auf Werkseinstellung, Identifikation bleibt" },
	{ code: 0x82, name: "Restore Factory Settings", desc: "Alle Parameter auf Werkseinstellung" },
	{ code: 0xa0, name: "Diagnose zurücksetzen", desc: "Schaltspiele und Betriebsstunden „seit Reset“ auf 0 (herstellerspezifisch)" },
];

export type EventType = "Fehler" | "Warnung" | "Hinweis";
export interface EventInfo {
	type: EventType;
	text: string;
	fix: string;
}
// 0x18xx: port/master (IO-Link specification), 0x4000..0x8CFF: device standard codes, 0x8CA0..0x8DFF vendor
// specific, 0xFF91: data storage upload request
export const EVENTS: Record<number, EventInfo> = {
	0x4210: { type: "Warnung", text: "Gerätetemperatur zu hoch", fix: "Umgebungstemperatur und Montage prüfen (Wärmequelle?)." },
	0x5110: { type: "Warnung", text: "Versorgungsspannung zu niedrig", fix: "Versorgung und Leitungslänge prüfen." },
	0x7710: { type: "Fehler", text: "Kurzschluss am Schaltausgang", fix: "Verdrahtung von Pin 4/Pin 2 prüfen, Last zu groß?" },
	0x8c40: { type: "Warnung", text: "Wartung erforderlich – Reinigung", fix: "Frontscheibe und Reflektor reinigen, Ausrichtung prüfen (BluePilot-LEDs)." },
	0x8c30: { type: "Warnung", text: "Prozessgröße unterschritten – Signal zu schwach", fix: "Freier Strahl erreicht SP1 nicht mehr: reinigen, ausrichten oder neu einlernen." },
	0x8ca1: { type: "Hinweis", text: "Parameter lokal geändert (Teach-Taste/Drehschalter)", fix: "" },
	0x8ca5: { type: "Hinweis", text: "Teach fehlgeschlagen – Wert außerhalb des Bereichs", fix: "Strahl frei? Pegel zu klein oder Teach-Punkte zu nah beieinander." },
	0x8dc0: { type: "Hinweis", text: "Teach-Zeitüberschreitung (dynamischer Teach > 60 s)", fix: "Dynamischen Teach mit „Stop“ beenden." },
	0xff91: { type: "Hinweis", text: "Data Storage: Upload angefordert", fix: "" },
	0x1800: { type: "Fehler", text: "Port: kein Gerät (Kommunikation verloren)", fix: "Kabel und Stecker prüfen." },
	0x1802: { type: "Fehler", text: "Port: falsche Vendor-ID", fix: "Gerät passt nicht zur Port-Validierung." },
	0x1803: { type: "Fehler", text: "Port: falsche Device-ID", fix: "Anderer Gerätetyp gesteckt als projektiert – Validierung oder Gerät prüfen." },
	0x1806: { type: "Fehler", text: "Port: Kurzschluss an C/Q", fix: "Verdrahtung prüfen." },
	0x1809: { type: "Hinweis", text: "Port: Data Storage – Parameter auf Gerät wiederhergestellt", fix: "" },
	0x180a: { type: "Hinweis", text: "Port: Data Storage – Parameter vom Gerät gesichert", fix: "" },
	0x180b: { type: "Fehler", text: "Port: Data Storage – Wiederherstellen nicht möglich (Sperre)", fix: "Data-Storage-Sperre (Index 12) aufheben." },
};
export const eventInfo = (code: number): EventInfo => EVENTS[code] ?? { type: "Hinweis", text: "unbekanntes Ereignis", fix: "" };

/** ISDU error codes (ErrorType 0x80xx) and the master's own (0x70xx, chosen here). */
export const ISDU_ERR: Record<number, string> = {
	0x8011: "Index nicht verfügbar",
	0x8012: "Subindex nicht verfügbar",
	0x8020: "Dienst vorübergehend nicht verfügbar",
	0x8021: "Dienst vorübergehend nicht verfügbar – lokale Bedienung",
	0x8022: "Dienst vorübergehend nicht verfügbar – Gerätesteuerung",
	0x8023: "Zugriff verweigert",
	0x8030: "Parameterwert außerhalb des Bereichs",
	0x8033: "Parameterlänge zu groß",
	0x8034: "Parameterlänge zu klein",
	0x8035: "Funktion nicht verfügbar",
	0x8040: "Ungültiger Parametersatz",
	0x7001: "Master: Port nicht im IO-Link-Betrieb",
	0x7002: "Master: keine Kommunikation mit dem Gerät",
};

export const GROUPS: [Group, string][] = [
	["ident", "Identifikation"],
	["teach", "Teach-in"],
	["q1", "Schaltausgang Q1 (SSC1)"],
	["q2", "Schaltkanal SSC2"],
	["time", "Zeitfunktion"],
	["io", "Ein-/Ausgänge"],
	["lock", "Zugriffssperren"],
	["diag", "Diagnose"],
];

/** Every single value (record elements included) with index and subindex. */
export const VARS: VarDef[] = [];
for (const p of PARAMS) {
	if (p.subs) for (const s of p.subs) VARS.push({ ...s, idx: p.idx, access: p.access, ds: p.ds ?? false, grp: p.grp, parent: p });
	else if (p.key) VARS.push({ ...(p as Var), key: p.key, idx: p.idx, sub: 0, access: p.access, ds: p.ds ?? false, grp: p.grp, parent: p });
}
export const VAR_BY_KEY: Record<string, VarDef> = Object.fromEntries(VARS.map((v) => [v.key, v]));
export const PARAM_BY_IDX: Record<number, Param> = Object.fromEntries(PARAMS.map((p) => [p.idx, p]));
/** The values in the data storage (backed up by the master). */
export const DS_KEYS: string[] = VARS.filter((v) => v.ds && v.access === "rw").map((v) => v.key);

export const hex = (n: number, digits = 4) => "0x" + Number(n).toString(16).toUpperCase().padStart(digits, "0");
export const enumText = (v: Var, val: unknown) => (v.enum && v.enum[Number(val)] !== undefined ? v.enum[Number(val)] : String(val));
export const isduErrorText = (code: number) => ISDU_ERR[code] ?? "unbekannter Fehler";

// ---- coding (big endian, as on the line)
export type Value = number | string | boolean;

function toBig(v: Value, bits: number, signed: boolean): bigint {
	let n = BigInt(Math.round(Number(v)));
	if (signed && n < 0n) n += 1n << BigInt(bits);
	return n & ((1n << BigInt(bits)) - 1n);
}
function bytesFromBig(n: bigint, nbytes: number): number[] {
	const out: number[] = [];
	for (let i = nbytes - 1; i >= 0; i--) out.push(Number((n >> BigInt(8 * i)) & 0xffn));
	return out;
}
function bigFromBytes(b: readonly number[]): bigint {
	let n = 0n;
	for (const x of b) n = (n << 8n) | BigInt(x & 0xff);
	return n;
}
/** A subindex alone: booleans travel as one byte. */
const asSimple = (v: Var): Var => (v.type === "BooleanT" ? { ...v, type: "UIntegerT", bits: 8 } : v);

/** A simple value (UInteger, Integer, Boolean, String) to bytes. */
export function encodeSimple(v: Var, val: Value): number[] {
	if (v.type === "StringT") return [...new TextEncoder().encode(String(val ?? ""))].slice(0, v.len);
	if (v.type === "BooleanT") return [val ? 1 : 0];
	return bytesFromBig(toBig(val, v.bits, v.type === "IntegerT"), Math.ceil(v.bits / 8));
}
export function decodeSimple(v: Var, bytes: readonly number[]): Value {
	if (v.type === "StringT") return new TextDecoder().decode(new Uint8Array(bytes)).replace(/\0+$/, "");
	if (v.type === "BooleanT") return !!bytes[0];
	let n = bigFromBytes(bytes);
	if (v.type === "IntegerT" && n >= 1n << BigInt(v.bits - 1)) n -= 1n << BigInt(v.bits);
	return Number(n);
}
export function encodeRecord(p: Param, values: Record<string, Value>): number[] {
	let n = 0n;
	for (const s of p.subs ?? []) {
		const v = values[s.key];
		n |= toBig(s.type === "BooleanT" ? (v ? 1 : 0) : (v ?? 0), s.bits, s.type === "IntegerT") << BigInt(s.bitOffset);
	}
	return bytesFromBig(n, p.bits / 8);
}
export function decodeRecord(p: Param, bytes: readonly number[]): Record<string, Value> {
	const n = bigFromBytes(bytes);
	const out: Record<string, Value> = {};
	for (const s of p.subs ?? []) {
		const raw = Number((n >> BigInt(s.bitOffset)) & ((1n << BigInt(s.bits)) - 1n));
		out[s.key] = s.type === "BooleanT" ? !!raw : raw;
	}
	return out;
}
/** The bytes that write one value by its key (index/subindex of the key). */
export function encodeKey(key: string, val: Value): number[] {
	const v = VAR_BY_KEY[key];
	return encodeSimple(asSimple(v), v.type === "BooleanT" ? (val ? 1 : 0) : val);
}
/** A value read by its key. */
export function decodeKey(key: string, bytes: readonly number[]): Value {
	const v = VAR_BY_KEY[key];
	const r = decodeSimple(asSimple(v), bytes);
	return v.type === "BooleanT" ? !!r : r;
}
export const toHex = (bytes: readonly number[]) => bytes.map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(" ");
export function parseHex(str: string): number[] | null {
	const clean = String(str).replace(/0x/gi, "").replace(/[^0-9a-f]/gi, "");
	if (clean.length % 2) return null;
	const out: number[] = [];
	for (let i = 0; i < clean.length; i += 2) out.push(parseInt(clean.slice(i, i + 2), 16));
	return out;
}

/** A simplified IODD (XML): how a device describes itself. */
export function ioddXml(deviceId: number): string {
	const esc = (s: unknown) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c] ?? c);
	const dt = (v: Var, ind: string) => {
		if (v.type === "StringT") return `${ind}<Datatype xsi:type="StringT" fixedLength="${v.len}" encoding="UTF-8"/>`;
		if (v.type === "BooleanT") return `${ind}<Datatype xsi:type="BooleanT"/>`;
		let s = `${ind}<Datatype xsi:type="${v.type}" bitLength="${v.bits}"`;
		if (!v.enum && v.min === undefined) return s + "/>";
		s += ">\n";
		if (v.enum) for (const [k, t] of Object.entries(v.enum)) s += `${ind}  <SingleValue value="${k}"><Name textId="${esc(t)}"/></SingleValue>\n`;
		if (v.min !== undefined) s += `${ind}  <ValueRange lowerValue="${v.min}" upperValue="${v.max}"/>\n`;
		return s + `${ind}</Datatype>`;
	};
	let vars = "";
	for (const p of PARAMS) {
		if (p.idx === 2 || p.idx === 40 || p.idx === 37) continue;
		const def = p.def !== undefined ? ` defaultValue="${esc(p.def)}"` : "";
		vars += `      <Variable id="V_${p.idx}" index="${p.idx}" accessRights="${p.access}"${def}${p.ds ? "" : ' excludedFromDataStorage="true"'}>\n`;
		if (p.subs) {
			vars += `        <Datatype xsi:type="RecordT" bitLength="${p.bits}">\n`;
			for (const s of p.subs) vars += `          <RecordItem subindex="${s.sub}" bitOffset="${s.bitOffset}">\n${dt(s, "            ")}\n            <Name textId="${esc(s.name)}"/>\n          </RecordItem>\n`;
			vars += "        </Datatype>\n";
		} else vars += dt(p as Var, "        ") + "\n";
		vars += `        <Name textId="${esc(p.name)}"/>\n      </Variable>\n`;
	}
	const cmds = SYSTEM_COMMANDS.map((c) => `          <SingleValue value="${c.code}"><Name textId="${esc(c.name)}"/></SingleValue>`).join("\n");
	const events = Object.entries(EVENTS).filter(([c]) => Number(c) >= 0x4000).map(([c, e]) => `      <Event code="${Number(c)}" type="${e.type === "Fehler" ? "Error" : e.type === "Warnung" ? "Warning" : "Notification"}"><Name textId="${esc(e.text)}"/></Event>`).join("\n");
	return `<?xml version="1.0" encoding="UTF-8"?>
<!-- Didaktische IODD (vereinfacht) des Lehrmodells RL-16 IOL – kein Originalprodukt -->
<IODevice xmlns="http://www.io-link.com/IODD/2010/10" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance">
  <ProfileHeader><ProfileIdentification>IO Device Profile</ProfileIdentification><ProfileRevision>1.1</ProfileRevision></ProfileHeader>
  <ProfileBody>
    <DeviceIdentity vendorId="${VENDOR_ID}" vendorName="FiaB Lehrmodelle" deviceId="${deviceId}">
      <VendorText textId="Didaktische Simulation"/><DeviceName textId="RL-16 IOL"/><DeviceFamily textId="Reflexions-Lichtschranke"/>
    </DeviceIdentity>
    <DeviceFunction>
      <Features blockParameter="false" dataStorage="true" profileCharacteristic="1 32768 16385"/>
      <VariableCollection>
      <Variable id="V_SystemCommand" index="2" accessRights="wo">
        <Datatype xsi:type="UIntegerT" bitLength="8">
${cmds}
        </Datatype>
      </Variable>
${vars}      </VariableCollection>
      <ProcessDataCollection>
        <ProcessData id="PD"><ProcessDataIn id="PD_In" bitLength="16">
          <Datatype xsi:type="RecordT" bitLength="16">
            <RecordItem subindex="1" bitOffset="0"><SimpleDatatype xsi:type="BooleanT"/><Name textId="QL1"/></RecordItem>
            <RecordItem subindex="2" bitOffset="1"><SimpleDatatype xsi:type="BooleanT"/><Name textId="QL2"/></RecordItem>
            <RecordItem subindex="3" bitOffset="2"><SimpleDatatype xsi:type="UIntegerT" bitLength="14"/><Name textId="Empfangspegel"/></RecordItem>
          </Datatype>
        </ProcessDataIn></ProcessData>
      </ProcessDataCollection>
      <EventCollection>
${events}
      </EventCollection>
    </DeviceFunction>
  </ProfileBody>
  <CommNetworkProfile xsi:type="IOLinkCommNetworkProfileT" iolinkRevision="V1.1">
    <TransportLayers><PhysicalLayer bitrate="COM2" minCycleTime="2300" sioSupported="true"/></TransportLayers>
  </CommNetworkProfile>
</IODevice>
`;
}
