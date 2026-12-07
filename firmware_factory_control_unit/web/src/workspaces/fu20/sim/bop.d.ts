// Typen für bop.js: die Menülogik des Bedienfelds.
import type { RegisterDrive } from "./register-drive.js";
export declare class Bop {
	constructor(drive: RegisterDrive);
	tick(dt: number): void;
	hint(): string;
}
