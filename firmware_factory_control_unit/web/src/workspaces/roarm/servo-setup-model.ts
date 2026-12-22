// The memory table of the Feetech STS servos of the RoArm-M3 (ST3215; Feetech "STS memory table", as the
// SCServo library's SMS_STS.h names it) and the IDs the firmware expects (src/features/roarm/roarm.cpp,
// servo_ids): what the page "RoArm-Servos" (servo-setup-app.ts) shows and writes.

/** The arm's servos: the firmware addresses exactly these IDs (roarm.cpp, servo_ids; the mapping of
 *  servo_positions() there). Documented in docs/roarm-servos.md. */
export const ARM_SERVOS: readonly { id: number; joint: string; meaning: string }[] = [
	{ id: 11, joint: "Basis", meaning: "Drehung um die senkrechte Achse, Richtung invertiert, ±180°" },
	{ id: 12, joint: "Schulter", meaning: "antreibender Schulterservo, ±90°" },
	{ id: 13, joint: "Schulter (gespiegelt)", meaning: "zweiter Schulterservo, bekommt den negierten Winkel von 12" },
	{ id: 14, joint: "Ellbogen", meaning: "Servostellung 1024 bis 3071 (0° = 1024)" },
	{ id: 15, joint: "Handgelenk", meaning: "Neigung (Pitch), ±90°" },
	{ id: 16, joint: "Roll", meaning: "Drehung der Hand, Richtung invertiert, ±180°" },
	{ id: 17, joint: "Greifer", meaning: "Öffnung, Servostellung 700 bis 3396" },
];

export function jointOf(id: number): string | undefined {
	return ARM_SERVOS.find((s) => s.id === id)?.joint;
}

/** IDs 0..253 (254 is the broadcast address). */
export const MAX_ID = 253;
/** Factory default of a new servo. */
export const FACTORY_ID = 1;
export const MEMORY_SIZE = 71;
/** Below this address: EEPROM (kept over power-off, the firmware unlocks it for a write). */
export const EEPROM_END = 40;
export const TORQUE_ENABLE = 40;
export const GOAL_POSITION = 42;
/** Written to TORQUE_ENABLE: the present position becomes the middle 2048. */
export const CALIBRATE_MIDDLE = 128;

export interface Field {
	address: number;
	size: 1 | 2;
	label: string;
	unit?: string;
	/** Bit of the sign in sign-magnitude values (STS: speed 15, load 10, offset 11). */
	signBit?: number;
	/** Shown value = raw * scale. */
	scale?: number;
	writable?: boolean;
	min?: number;
	max?: number;
	/** Text for a raw value (modes, baud rates). */
	names?: readonly string[];
}

export const BAUD_RATES = ["1 000 000", "500 000", "250 000", "128 000", "115 200", "76 800", "57 600", "38 400"];

/** Settings (EEPROM) the page offers; the ID is changed with its own request (ServoSetIdRequest). */
export const SETTINGS: readonly Field[] = [
	{ address: 6, size: 1, label: "Baudrate", names: BAUD_RATES },
	{ address: 7, size: 1, label: "Antwortverzögerung", unit: "µs", scale: 2, writable: true, min: 0, max: 254 },
	{ address: 9, size: 2, label: "Winkelgrenze min", writable: true, min: 0, max: 4095 },
	{ address: 11, size: 2, label: "Winkelgrenze max", writable: true, min: 0, max: 4095 },
	{ address: 13, size: 1, label: "Max. Temperatur", unit: "°C", writable: true, min: 0, max: 100 },
	{ address: 14, size: 1, label: "Max. Spannung", unit: "V", scale: 0.1, writable: true, min: 0, max: 254 },
	{ address: 15, size: 1, label: "Min. Spannung", unit: "V", scale: 0.1, writable: true, min: 0, max: 254 },
	{ address: 16, size: 2, label: "Max. Drehmoment", unit: "‰", writable: true, min: 0, max: 1000 },
	{ address: 21, size: 1, label: "P", writable: true, min: 0, max: 254 },
	{ address: 22, size: 1, label: "D", writable: true, min: 0, max: 254 },
	{ address: 23, size: 1, label: "I", writable: true, min: 0, max: 254 },
	{ address: 31, size: 2, label: "Mittenkorrektur", signBit: 11, writable: true, min: -2047, max: 2047 },
	{ address: 33, size: 1, label: "Betriebsart", names: ["Position", "Drehzahl", "PWM", "Schritt"], writable: true, min: 0, max: 3 },
	{ address: 41, size: 1, label: "Beschleunigung", unit: "×100 /s²", writable: true, min: 0, max: 254 },
	{ address: 48, size: 2, label: "Drehmomentgrenze", unit: "‰", writable: true, min: 0, max: 1000 },
];

/** Live values (RAM). */
export const LIVE: readonly Field[] = [
	{ address: 56, size: 2, label: "Position", unit: "/ 4096" },
	{ address: 42, size: 2, label: "Sollposition", unit: "/ 4096" },
	{ address: 58, size: 2, label: "Drehzahl", unit: "Schritte/s", signBit: 15 },
	{ address: 60, size: 2, label: "Last", unit: "‰", signBit: 10 },
	{ address: 69, size: 2, label: "Strom", unit: "mA", signBit: 15, scale: 6.5 },
	{ address: 62, size: 1, label: "Spannung", unit: "V", scale: 0.1 },
	{ address: 63, size: 1, label: "Temperatur", unit: "°C" },
	{ address: 40, size: 1, label: "Drehmoment", names: ["aus", "an"] },
	{ address: 66, size: 1, label: "Bewegt sich", names: ["nein", "ja"] },
];

/** Bits of the status byte (address 65). */
const STATUS_BITS = ["Spannung", "Sensor", "Temperatur", "Strom", "Winkel", "Überlast"];

export function raw(memory: readonly number[], f: Pick<Field, "address" | "size">): number {
	return f.size === 1 ? memory[f.address] : memory[f.address] | (memory[f.address + 1] << 8);
}

/** The value of a field (sign-magnitude decoded, scaled). */
export function value(memory: readonly number[], f: Field): number {
	let v = raw(memory, f);
	if (f.signBit !== undefined && v & (1 << f.signBit)) v = -(v & ((1 << f.signBit) - 1));
	return f.scale ? Math.round(v * f.scale * 100) / 100 : v;
}

export function show(memory: readonly number[], f: Field): string {
	const v = value(memory, f);
	const name = f.names?.[v];
	return name !== undefined ? name : `${v}${f.unit ? ` ${f.unit}` : ""}`;
}

/** The bytes to write for a shown value; null: outside the field's range. */
export function encode(f: Field, shown: number): number[] | null {
	if (!Number.isFinite(shown)) return null;
	let v = Math.round(f.scale ? shown / f.scale : shown);
	if ((f.min !== undefined && v < f.min) || (f.max !== undefined && v > f.max)) return null;
	if (f.signBit !== undefined && v < 0) v = -v | (1 << f.signBit);
	return f.size === 1 ? [v & 0xff] : [v & 0xff, (v >> 8) & 0xff];
}

export function firmwareVersion(memory: readonly number[]): string {
	return `${memory[0]}.${memory[1]}`;
}

/** The servo's error bits (address 65), as text; empty: none. */
export function errors(memory: readonly number[]): string[] {
	return STATUS_BITS.filter((_, i) => memory[65] & (1 << i));
}

/** The ID ranges of a bus scan: requests of at most 8 IDs (each missing servo costs the firmware ~6 ms). */
export function scanChunks(first = 0, last = MAX_ID, per = 8): { firstId: number; count: number }[] {
	const chunks: { firstId: number; count: number }[] = [];
	for (let id = first; id <= last; id += per) chunks.push({ firstId: id, count: Math.min(per, last - id + 1) });
	return chunks;
}

/** Why `newId` can't be given to servo `id` (null: it can); `present`: IDs answering on the bus. */
export function newIdProblem(id: number, newId: number, present: readonly number[]): string | null {
	if (!Number.isInteger(newId) || newId < 0 || newId > MAX_ID) return `ID 0 bis ${MAX_ID}`;
	if (newId === id) return "Der Servo hat diese ID schon";
	if (present.includes(newId)) return `ID ${newId} antwortet schon am Bus: zwei Servos mit derselben ID stören sich`;
	return null;
}

export interface PingStats {
	sent: number;
	ok: number;
	minMs: number;
	maxMs: number;
	sumMs: number;
}

export function addPing(s: PingStats, ok: boolean, ms: number): PingStats {
	if (!ok) return { ...s, sent: s.sent + 1 };
	return { sent: s.sent + 1, ok: s.ok + 1, minMs: Math.min(s.minMs, ms), maxMs: Math.max(s.maxMs, ms), sumMs: s.sumMs + ms };
}

export function pingSummary(s: PingStats): string {
	if (s.sent === 0) return "";
	const rate = `${s.ok}/${s.sent} Antworten (${Math.round((s.ok / s.sent) * 100)} %)`;
	return s.ok ? `${rate}, Umlaufzeit ${s.minMs.toFixed(0)} / ${(s.sumMs / s.ok).toFixed(0)} / ${s.maxMs.toFixed(0)} ms (min/Ø/max)` : rate;
}
