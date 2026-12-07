// Typen für trend.js: Trendaufzeichnung.
import type { RegisterDrive } from "./register-drive.js";
export declare class Trend {
	constructor(drive: RegisterDrive, conveyor: { readonly duty: number });
	sample(t: number): void;
}
