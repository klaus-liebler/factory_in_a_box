// Typen für bop.js: die Menülogik des Bedienfelds.
import type { RegisterDrive } from "./register-drive.js";
import type { LcdContent } from "./lcd.js";
export declare class Bop {
	constructor(drive: RegisterDrive);
	tick(dt: number): void;
	hint(): string;
	key(k: string, down: boolean): void;
	display(): LcdContent;
}
