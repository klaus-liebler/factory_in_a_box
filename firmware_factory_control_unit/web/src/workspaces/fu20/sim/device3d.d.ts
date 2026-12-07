// Typen für device3d.js: das 3D-Gerät mit OGL.
import type { RegisterDrive } from "./register-drive.js";
import type { Bop } from "./bop.js";
export declare class Device3D {
	constructor(container: HTMLElement, drive: RegisterDrive, bop: Bop);
	visible: boolean;
	resize(): void;
	press(key: string, down: boolean): void;
	focusDevice(): void;
	focusOverview(): void;
}
