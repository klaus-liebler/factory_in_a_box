// Typen für software.js: der FU-Assistent.
import type { RegisterDrive } from "./register-drive.js";
import type { Trend } from "./trend.js";
export declare class Software {
	constructor(root: HTMLElement, drive: RegisterDrive, conveyor: { readonly duty: number }, trend: Trend);
	tick(): void;
}
