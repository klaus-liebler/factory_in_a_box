// Typen für register-drive.js (der Simulator-Code bleibt JavaScript, wie in der Offline-Demo).
export interface RegisterIo {
	get(name: string): number | undefined;
	write(name: string, value: number): Promise<void>;
}
export declare const BOP: Record<string, number>;
export declare function regName(id: string): string;
export interface DriveTarget {
	id: "conveyor" | "compressor";
	prefix: string;
	field: string;
	label: string;
	motor: string;
	pwmReg: number;
	pwmName: string;
	channel: string;
	hold: number;
	input: number;
}
export declare const TARGETS: { conveyor: DriveTarget; compressor: DriveTarget };
export declare class RegisterDrive {
	constructor(io: RegisterIo, target?: DriveTarget);
	readonly target: DriveTarget;
	online: boolean;
	outputPwm: number;
	s: { t: number; fault: number; pulses: boolean; warnings: Set<number>; [k: string]: unknown };
	read(id: string): number;
	p: Record<string, number>;
	step(dt: number): void;
	apply(): void;
	on(fn: (kind: string) => void): () => void;
	setJog(down: boolean): void;
	bopStop(off2?: boolean): void;
}
