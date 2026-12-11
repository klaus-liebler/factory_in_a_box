// Typen für lcd.js: die Anzeige des Bedienfelds (Canvas 2D).
export interface LcdContent {
	text: string;
	icons: Record<string, boolean>;
	[k: string]: unknown;
}
export declare function drawLcd(ctx: CanvasRenderingContext2D, w: number, h: number, disp: LcdContent, opts?: { backlight?: boolean }): void;
