// Typen für register-drive.js (der Simulator-Code bleibt JavaScript, wie in der Offline-Demo).
export interface RegisterIo {
	get(name: string): number | undefined;
	write(name: string, value: number): Promise<void>;
}
export declare const BOP: Record<string, number>;
export declare function regName(id: string): string;
export declare class RegisterDrive {
	constructor(io: RegisterIo);
	online: boolean;
	conveyorPwm: number;
	s: { t: number; fault: number; [k: string]: unknown };
	p: Record<string, number>;
	step(dt: number): void;
	apply(): void;
	on(fn: (kind: string) => void): () => void;
	setJog(down: boolean): void;
	bopStop(off2?: boolean): void;
}
