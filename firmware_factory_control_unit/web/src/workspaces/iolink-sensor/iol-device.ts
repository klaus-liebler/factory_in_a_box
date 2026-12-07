// The simulated IO-Link light barrier as the web UI sees it: only through the FCU's registers 500..599
// (schema/register_map/IoLinkSensor*.cs, src/features/iolink_sensor, docs/iolink-sensor.md). The block is
// read in one request; parameters and system commands go through the ISDU mailbox, as a PLC reads and writes
// through an IO-Link master (IOL_CALL): index, subindex, data, control word, then the answer one I/O cycle
// (50 ms) later. Without a device (tests) a RegisterIo stands in for the register bank.
import { DS_KEYS, VAR_BY_KEY, decodeKey, encodeKey, isduErrorText, type Value } from "./iol-iodd.ts";

/** The first address of the block in both tables. */
export const BASE = 500;
export const HOLDING_COUNT = 73; // 500..572
export const INPUT_COUNT = 59; // 500..558

/** Holding registers (absolute addresses). */
export const H = {
	sp1: 500, sp2: 501, logic1: 502, mode1: 503, hyst1: 504, sp1b: 505, sp2b: 506, logic2: 507, mode2: 508, hyst2: 509,
	teachMode: 510, timerMode: 511, time1: 512, time2: 513, pin2Cfg: 514, outType: 515, outType2: 516, qorWarn: 517,
	accessLocks: 518, findMe: 519, senderOff: 520, teachCh: 521, systemCommand: 522, localUi: 523,
	isduIndex: 524, isduSubindex: 525, isduControl: 526, isduStatus: 527, isduData0: 528,
	portMode: 544, portValidation: 545, portDsMode: 546, portAction: 547,
	sceneSpeedSource: 560, sceneSpeed: 561, sceneObjects: 562, sceneGap: 563, sceneBeamHeight: 564, sceneDistance: 565,
	sceneAlign: 566, sceneDirtRate: 567, sceneHold: 568, sceneFaults: 569, sceneAction: 570, sceneRun: 571, lightbarrier1Source: 572,
} as const;
/** Input registers (absolute addresses). */
export const I = {
	pdIn: 500, level: 501, qor: 502, devStatus: 503, teachResult: 504, qot: 505, event1: 506, event2: 507, event3: 508,
	eventCounter: 509, lastEventCode: 510, lastEventMode: 511, teachFlash: 512, switchCount: 513, hours: 515, portState: 517,
	temperature: 518, commandResult: 519, object1: 520, dirt: 528, serial: 529, beltSpeed: 530, history0: 540, lb1Gpio: 556, lb1Mixed: 557, lb1Simulated: 558,
} as const;
/** The schema's names of these registers (generated register-map.ts, upper snake case): the test checks the
 *  addresses against the map. */
export const SCHEMA_NAMES: Record<string, number> = {
	IOL_SP1: H.sp1, IOL_SP1_B: H.sp1b, IOL_LOCAL_UI: H.localUi, IOL_ISDU_CONTROL: H.isduControl, IOL_ISDU_DATA0: H.isduData0,
	IOL_PORT_MODE: H.portMode, IOL_PORT_ACTION: H.portAction, IOL_SCENE_SPEED_SOURCE: H.sceneSpeedSource,
	IOL_LIGHTBARRIER1_SOURCE: H.lightbarrier1Source, IOL_LB1_GPIO: I.lb1Gpio, IOL_LB1_MIXED: I.lb1Mixed, IOL_LB1_SIMULATED: I.lb1Simulated, IOL_PD_IN: I.pdIn, IOL_EVENT_COUNTER: I.eventCounter,
	IOL_SWITCH_COUNT: I.switchCount, IOL_OPERATING_HOURS: I.hours, IOL_PORT_STATE: I.portState, IOL_TEMPERATURE: I.temperature,
	IOL_OBJECT1: I.object1, IOL_BELT_SPEED: I.beltSpeed, IOL_HISTORY0_CODE: I.history0, IOL_HISTORY7_MODE: I.history0 + 15,
};

/** The register bank: the block from BASE (index 0 = address 500) and writes of 1..8 holding registers. */
export interface RegisterBlock {
	holding: number[];
	input: number[];
}
export interface RegisterIo {
	read(): Promise<RegisterBlock>;
	write(address: number, values: number[]): Promise<void>;
}

export type PortState = "off" | "startup" | "operate" | "di" | "nodevice" | "error";
const PORT_STATES: PortState[] = ["off", "startup", "operate", "di", "nodevice", "error"];
export const PORT_STATE_TEXT: Record<PortState, string> = {
	operate: "IO-Link · Betrieb", startup: "Hochlauf", error: "Fehler (Validierung)", nodevice: "kein Gerät", di: "DI (SIO)", off: "deaktiviert",
};
export type ObjectKind = "holz" | "acryl" | "folie" | "metall" | "flach";
export const OBJECT_KINDS: ObjectKind[] = ["holz", "acryl", "folie", "metall", "flach"];
export const OBJECT_NAMES: Record<ObjectKind, string> = {
	holz: "Holzwürfel 25 mm", acryl: "Acrylwürfel 25 mm (transparent)", folie: "Folienbeutel (sehr transparent)",
	metall: "Metallwürfel 25 mm (glänzend)", flach: "Flaches Teil 8 mm hoch",
};
export type Flash = "none" | "ok" | "fail" | "abort" | "locked";
const FLASHES: Flash[] = ["none", "ok", "fail", "abort", "locked"];
export type EventMode = "einmalig" | "kommt" | "geht";

export interface IolObject {
	kind: ObjectKind;
	held: boolean;
	/** mm along the belt, relative to the beam */
	x: number;
}
export interface IolEvent {
	t: Date;
	code: number;
	mode: EventMode;
	master: boolean;
}

/** The device and its port, decoded from the registers. */
export interface IolState {
	pd: number;
	pdValid: boolean;
	q1: boolean;
	ql2: boolean;
	level: number;
	qor: number;
	devStatus: number;
	teachState: number;
	tp1: boolean;
	tp2: boolean;
	qot: number;
	active: number[];
	eventCounter: number;
	flash: Flash;
	switchCount: number;
	hours: number;
	port: { state: PortState; dsValid: boolean; otherDevice: boolean; mode: number; validation: number; dsMode: number };
	temperature: number;
	commandResult: number;
	objects: IolObject[];
	dirt: number;
	serial: number;
	beltSpeed: number;
	/** light barrier 1: raw GPIO level (1 = high), the real part through the sensor's settings, the simulated
	 *  belt (both 1 = interrupted) */
	lb1: { gpio: number; mixed: number; simulated: number };
	/** the parameters as the registers show them (the device's values) */
	p: {
		sp1: number; sp2: number; logic1: number; mode1: number; hyst1: number; sp1b: number; sp2b: number; logic2: number; mode2: number; hyst2: number;
		teachMode: number; timerMode: number; time1: number; time2: number; pin2Cfg: number; outType: number; outType2: number; qorWarn: number;
		lockParam: boolean; lockDs: boolean; lockUi: boolean; findMe: number; senderOff: number; teachCh: number;
	};
	knob: number;
	button: boolean;
	scene: {
		fromConveyor: boolean; speed: number; objects: number; gap: number; beamH: number; distance: number; align: number; dirtRate: number;
		hold: number; faults: { short: boolean; cable: boolean; hot: boolean }; run: boolean; /** source of register 180: 0 real, 1 simulated belt, 2 real part through the sensor */ lightbarrier1Source: number;
	};
}

const s16 = (v: number) => (v > 0x7fff ? v - 0x10000 : v);

/** The registers of the block as the device's state. */
export function decodeState(b: RegisterBlock): IolState {
	const h = (a: number) => b.holding[a - BASE] ?? 0;
	const i = (a: number) => b.input[a - BASE] ?? 0;
	const u32 = (a: number) => ((i(a) << 16) | i(a + 1)) >>> 0;
	const ps = i(I.portState);
	const state = PORT_STATES[ps & 0x0f] ?? "error";
	const pd = i(I.pdIn);
	const tr = i(I.teachResult);
	const locks = h(H.accessLocks);
	const faults = h(H.sceneFaults);
	const objects: IolObject[] = [];
	for (let k = 0; k < 4; k++) {
		const w = i(I.object1 + 2 * k);
		const kind = OBJECT_KINDS[((w >> 8) & 0x7f) - 1];
		if (kind) objects.push({ kind, held: (w & 0x8000) !== 0, x: s16(i(I.object1 + 2 * k + 1)) });
	}
	return {
		pd, pdValid: state === "operate", q1: (pd & 1) !== 0, ql2: (pd & 2) !== 0,
		level: i(I.level), qor: i(I.qor) / 100, devStatus: i(I.devStatus),
		teachState: tr & 0x0f, tp1: (tr & 0x10) !== 0, tp2: (tr & 0x20) !== 0, qot: i(I.qot),
		active: [i(I.event1), i(I.event2), i(I.event3)].filter((c) => c !== 0),
		eventCounter: i(I.eventCounter), flash: FLASHES[i(I.teachFlash)] ?? "none",
		switchCount: u32(I.switchCount), hours: u32(I.hours),
		port: { state, dsValid: (ps & 0x100) !== 0, otherDevice: (ps & 0x200) !== 0, mode: h(H.portMode), validation: h(H.portValidation), dsMode: h(H.portDsMode) },
		temperature: s16(i(I.temperature)), commandResult: i(I.commandResult), objects,
		dirt: i(I.dirt) / 1000, serial: i(I.serial), beltSpeed: i(I.beltSpeed),
		lb1: { gpio: i(I.lb1Gpio), mixed: i(I.lb1Mixed), simulated: i(I.lb1Simulated) },
		p: {
			sp1: h(H.sp1), sp2: h(H.sp2), logic1: h(H.logic1), mode1: h(H.mode1), hyst1: h(H.hyst1), sp1b: h(H.sp1b), sp2b: h(H.sp2b),
			logic2: h(H.logic2), mode2: h(H.mode2), hyst2: h(H.hyst2), teachMode: h(H.teachMode), timerMode: h(H.timerMode),
			time1: h(H.time1), time2: h(H.time2), pin2Cfg: h(H.pin2Cfg), outType: h(H.outType), outType2: h(H.outType2), qorWarn: h(H.qorWarn),
			lockParam: (locks & 1) !== 0, lockDs: (locks & 2) !== 0, lockUi: (locks & 8) !== 0,
			findMe: h(H.findMe), senderOff: h(H.senderOff), teachCh: h(H.teachCh),
		},
		knob: h(H.localUi) & 3, button: (h(H.localUi) & 4) !== 0,
		scene: {
			fromConveyor: h(H.sceneSpeedSource) === 1, speed: h(H.sceneSpeed), objects: h(H.sceneObjects), gap: h(H.sceneGap),
			beamH: h(H.sceneBeamHeight), distance: h(H.sceneDistance), align: h(H.sceneAlign) / 10, dirtRate: h(H.sceneDirtRate),
			hold: h(H.sceneHold), faults: { short: (faults & 1) !== 0, cable: (faults & 2) !== 0, hot: (faults & 4) !== 0 },
			run: h(H.sceneRun) !== 0, lightbarrier1Source: h(H.lightbarrier1Source),
		},
	};
}

/** The events reported since the counter `since` (at most the 8 of the history), oldest first. */
export function newEvents(b: RegisterBlock, since: number, now = new Date()): IolEvent[] {
	const i = (a: number) => b.input[a - BASE] ?? 0;
	const counter = i(I.eventCounter);
	const n = Math.min(8, (counter - since + 0x10000) & 0xffff);
	const out: IolEvent[] = [];
	for (let k = n - 1; k >= 0; k--) {
		const code = i(I.history0 + 2 * k), m = i(I.history0 + 2 * k + 1);
		if (!code) continue;
		out.push({ t: now, code, mode: (["einmalig", "kommt", "geht"] as const)[(m & 0xff) - 1] ?? "einmalig", master: (m & 0x100) !== 0 });
	}
	return out;
}

/** The answer of an ISDU request. */
export interface IsduResult {
	ok: boolean;
	data: number[];
	err?: number;
	errText?: string;
}
export interface IsduLogEntry {
	t: Date;
	op: "r" | "w";
	idx: number;
	sub: number;
	data: number[];
	result: IsduResult;
	source: string;
}

const CTRL_READ = 0x0100, CTRL_WRITE = 0x0200, CTRL_DONE = 0x8000, CTRL_ERROR = 0x4000;
/** Errors of the transport itself (not codes of the device). */
export const ERR_TIMEOUT = -1, ERR_TRANSPORT = -2;

export function isduMessage(r: IsduResult): string {
	if (r.ok) return "OK";
	if (r.err === undefined || r.err < 0) return r.errText ?? "Fehler";
	return `0x${r.err.toString(16).toUpperCase().padStart(4, "0")} ${r.errText ?? isduErrorText(r.err)}`;
}

const sleep = (ms: number) => new Promise<void>((res) => setTimeout(res, ms));

/** The device behind the registers: polling, ISDU (one request at a time), port, scene, local operation. */
export class IolDevice {
	state: IolState | null = null;
	readonly events: IolEvent[] = [];
	readonly isduLog: IsduLogEntry[] = [];
	private lastCounter: number | null = null;
	private queue: Promise<unknown> = Promise.resolve();

	constructor(private readonly io: RegisterIo, private readonly answerPollMs = 60, private readonly timeoutMs = 2000) {}

	/** Read the block: the state, new events into the list (newest first). */
	async poll(): Promise<IolState> {
		const b = await this.io.read();
		const s = decodeState(b);
		if (this.lastCounter !== null && s.eventCounter !== this.lastCounter) {
			for (const e of newEvents(b, this.lastCounter)) this.events.unshift(e);
			this.events.length = Math.min(this.events.length, 300);
		}
		this.lastCounter = s.eventCounter;
		this.state = s;
		return s;
	}

	/** One ISDU request through the mailbox; requests queue behind each other. */
	isdu(op: "r" | "w", idx: number, sub = 0, data: number[] = [], source = "Software"): Promise<IsduResult> {
		const run = async (): Promise<IsduResult> => {
			let result: IsduResult;
			try {
				result = await this.transfer(op, idx, sub, data);
			} catch (e) {
				result = { ok: false, data: [], err: ERR_TRANSPORT, errText: `Verbindung: ${(e as Error).message}` };
			}
			this.isduLog.unshift({ t: new Date(), op, idx, sub, data: op === "w" ? data : result.data, result, source });
			this.isduLog.length = Math.min(this.isduLog.length, 200);
			return result;
		};
		const p = this.queue.then(run, run);
		this.queue = p;
		return p;
	}

	private async transfer(op: "r" | "w", idx: number, sub: number, data: number[]): Promise<IsduResult> {
		if (op === "w" && (data.length === 0 || data.length > 32)) {
			return { ok: false, data: [], err: data.length ? 0x8033 : 0x8034, errText: data.length ? "mehr als 32 Byte passen nicht ins Postfach" : undefined };
		}
		await this.io.write(H.isduIndex, [idx & 0xffff, sub & 0xff]);
		if (op === "w") {
			const words: number[] = [];
			for (let k = 0; k < data.length; k += 2) words.push(((data[k] & 0xff) << 8) | ((data[k + 1] ?? 0) & 0xff));
			for (let k = 0; k < words.length; k += 8) await this.io.write(H.isduData0 + k, words.slice(k, k + 8));
		}
		await this.io.write(H.isduControl, [op === "r" ? CTRL_READ : CTRL_WRITE | data.length]);
		const end = Date.now() + this.timeoutMs;
		for (;;) {
			await sleep(this.answerPollMs);
			const b = await this.io.read();
			const ctrl = b.holding[H.isduControl - BASE] ?? 0;
			if ((ctrl & CTRL_DONE) === 0) {
				if (Date.now() > end) return { ok: false, data: [], err: ERR_TIMEOUT, errText: "keine Antwort (Firmware ohne IO-Link-Sensor?)" };
				continue;
			}
			if ((ctrl & CTRL_ERROR) !== 0) {
				const err = b.holding[H.isduStatus - BASE] ?? 0;
				return { ok: false, data: [], err, errText: isduErrorText(err) };
			}
			const len = ctrl & 0xff;
			const out: number[] = [];
			for (let k = 0; k < len; k++) {
				const w = b.holding[H.isduData0 - BASE + (k >> 1)] ?? 0;
				out.push(k % 2 === 0 ? w >> 8 : w & 0xff);
			}
			return { ok: true, data: op === "r" ? out : [] };
		}
	}

	/** A value by its IODD key (index/subindex and coding from the IODD). */
	async readKey(key: string, source = "Software"): Promise<IsduResult & { value?: Value }> {
		const v = VAR_BY_KEY[key];
		const r = await this.isdu("r", v.idx, v.sub, [], source);
		return r.ok ? { ...r, value: decodeKey(key, r.data) } : r;
	}
	writeKey(key: string, value: Value, source = "Software"): Promise<IsduResult> {
		const v = VAR_BY_KEY[key];
		return this.isdu("w", v.idx, v.sub, encodeKey(key, value), source);
	}
	command(code: number, source = "Software"): Promise<IsduResult> {
		return this.isdu("w", 2, 0, [code & 0xff], source);
	}

	/** Every data storage parameter, read through ISDU. */
	async readParams(): Promise<{ values: Record<string, Value>; errors: string[] }> {
		const values: Record<string, Value> = {};
		const errors: string[] = [];
		for (const k of DS_KEYS) {
			const r = await this.readKey(k);
			if (r.ok && r.value !== undefined) values[k] = r.value;
			else errors.push(`${k}: ${isduMessage(r)}`);
		}
		return { values, errors };
	}

	// ---- master port, scene, local operation: plain register writes, applied in the next I/O cycle
	setPort(mode: number, validation: number, dsMode: number): Promise<void> {
		return this.io.write(H.portMode, [mode, validation, dsMode]);
	}
	/** 1 adopt the plugged device, 2 clear the data storage, 3 swap for the same type, 4 for another type */
	portAction(action: 1 | 2 | 3 | 4): Promise<void> {
		return this.io.write(H.portAction, [action]);
	}
	setLocalUi(knob: number, button: boolean): Promise<void> {
		return this.io.write(H.localUi, [(knob & 3) | (button ? 4 : 0)]);
	}
	writeHolding(address: number, values: number[]): Promise<void> {
		return this.io.write(address, values);
	}
	/** 1 clean, 2 put one object on the belt */
	sceneAction(action: 1 | 2): Promise<void> {
		return this.io.write(H.sceneAction, [action]);
	}
}

/** The level at the pin (SIO): PNP drives 24 V when active, NPN 0 V, push-pull both. */
export function pinLevel(active: boolean, outType: number): "24 V" | "0 V" | "offen" {
	if (outType === 1) return active ? "24 V" : "offen";
	if (outType === 2) return active ? "0 V" : "offen";
	return active ? "24 V" : "0 V";
}

/** The switching logic in effect: the knob (L/D) overrides index 61.1 unless locked. */
export function effectiveLogic1(s: IolState): number {
	return !s.p.lockUi && s.knob !== 2 ? s.knob : s.p.logic1;
}
