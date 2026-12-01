// The devices the IDE works with: the simulator in the browser and - registered by the app, devices.ts - the
// FCU over the WebSocket (web/src/plc-fcu/fcu-device.ts). The IDE uses only this interface, so both
// behave the same for it; what one of them cannot do yet (forcing on the FCU: P3) it says through
// its capabilities.
import type { CompileResult, DebugInfo } from "../compiler/compiler.ts";
import type { Symbol } from "../compiler/compiler.ts";
import type { LogLine, PlcError, PlcState } from "./simulator.ts";
import type { Value } from "./values.ts";
import type { Frame, StepKind } from "./debugger.ts";

export interface HaltInfo {
	frames: Frame[];
	reason: "breakpoint" | "step";
}

export interface PlcDevice extends EventTarget {
	readonly kind: "simulator" | "fcu";
	readonly label: string;
	readonly canForce: boolean;
	readonly canSingleCycle: boolean;
	readonly hasPlant: boolean;
	/** The FCU: control source and autostart are device settings. The IDE shows the control source and
	 *  sets autostart; switching is on the device's own page (openControlSource), except that a start
	 *  offers to give the outputs to the program (takeOutputs). */
	readonly hasControlSource: boolean;
	state: PlcState;
	error: PlcError | null;
	/** Debug information of the program on the device (null: not known in this browser). */
	debug: DebugInfo | null;
	cycleMs: number;
	cycles: number;
	lastInstructions: number;
	maxInstructions: number;
	readonly data: Uint8Array;
	readonly forces: Map<string, Value>;
	readonly log: LogLine[];
	/** Project hash of the image on the device (0: none). */
	projectHash: number;
	connected: boolean;
	iec: boolean;
	autostart: boolean;
	/** Why downloads are refused ("": they are not). */
	/** Another browser holds the debug lease (it forces): this one may watch, not change. */
	leasedByOther: boolean;
	/** Forced values on the device, any browser's (the simulator: its own). */
	forcedOnDevice: number;

	download(r: CompileResult): boolean | Promise<boolean>;
	start(): void | Promise<void>;
	stop(): void | Promise<void>;
	reset(kind: "warm" | "cold"): void | Promise<void>;
	singleCycle(): void;
	read(path: string): { value: Value | null; symbol: ReturnType<DebugInfo["resolve"]> };
	/** A variable's value (the FCU: its bytes are watched from now on). */
	value(s: Symbol): Value | null;
	write(path: string, v: Value): boolean | Promise<boolean>;
	force(path: string, v: Value | null): void;
	unforceAll(): void;
	/** Opens the page where the device's control source is switched (the FCU: its System page). */
	openControlSource?(): void;
	/** Makes the program the control source (outputs to the safe state first). Only from the IDE's start
	 *  dialog (a start while the fieldbus switches the outputs); back to the fieldbus on the System page. */
	takeOutputs?(): Promise<boolean>;
	setAutostart(on: boolean): void | Promise<void>;
	/** The IDE's current build: its debug information is used when the device runs that program. */
	attach(build: CompileResult | null): void;
	/** The PLC page is visible (poll) or not. */
	activate(): void;
	deactivate(): void;
	/** Breakpoints and single steps (docs/plc-iec61131.md 10.3); false: not on this device yet. */
	readonly canDebug: boolean;
	/** Where the program halted (state HALTED), the innermost frame first. */
	halt: HaltInfo | null;
	/** The breakpoints of a source file (replacing its earlier ones); returns the lines that got one. */
	setBreakpoints(file: string, lines: number[]): number[];
	/** HALTED: run on (only breakpoints stop). */
	continueRun(): void | Promise<void>;
	/** HALTED: one statement (into calls, over them, out of the current POU). */
	step(kind: StepKind): void | Promise<void>;
	/** Project sources on the device (the FCU: its SD card, docs/plc-iec61131.md 4.5); absent: the device
	 *  keeps none. `name` "": the source of the program on the device (the IDE stores it after every
	 *  download); otherwise a project of the device's list. Returns null when stored, else why not. */
	storeProject?(name: string, json: string): Promise<string | null>;
	/** A stored project source; null: none (the log says why). */
	loadProject?(name: string): Promise<string | null>;
	/** The device's project list (without the program's source); a string: why there is none. */
	listProjects?(): Promise<DeviceProjectFile[] | string>;
	/** Deletes a project of the list; null when done, else why not. */
	deleteProject?(name: string): Promise<string | null>;
}

/** A project file in the device's list. */
export interface DeviceProjectFile {
	name: string;
	bytes: number;
}
