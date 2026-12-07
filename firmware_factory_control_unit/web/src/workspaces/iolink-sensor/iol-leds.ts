// The LEDs of the RL-16 IOL and of the master's port, from the device state as the registers show it (the real
// device drives them itself; the simulation knows its state, so the web UI draws them):
//   green   power / IO-Link (blinks slowly while IO-Link communicates)
//   yellow  Q1 (blinks on a warning, fast on a short circuit or a failed teach)
//   blue    the "pilot" bar: function reserve, 1 LED = just above SP1, 5 = at least 4 times SP1
import type { IolState } from "./iol-device.ts";

export interface SensorLeds {
	green: boolean;
	yellow: boolean;
	blue: boolean[];
}
export type PortLed = "green-blink" | "green" | "yellow" | "red" | "off";

const blink = (now: number, hz: number, duty = 0.5) => ((now / 1000) * hz) % 1 < duty;

/** `heldMs`: how long the teach button is held down here (0: not pressed). */
export function sensorLeds(s: IolState | null, now: number, heldMs: number): SensorLeds {
	const off: SensorLeds = { green: false, yellow: false, blue: [false, false, false, false, false] };
	if (!s || s.port.state === "nodevice" || s.port.state === "off") return off;
	if (s.p.findMe) {
		const b = blink(now, 2);
		return { green: b, yellow: b, blue: [b, b, b, b, b] };
	}
	const green = s.port.state === "operate" ? blink(now, 1, 0.85) : true;
	const warn = s.active.includes(0x8c40) || s.active.includes(0x8c30);
	let yellow = s.q1;
	if (warn) yellow = blink(now, 3);
	if (s.active.includes(0x7710)) yellow = blink(now, 8);
	const ratio = s.p.sp1 ? s.level / s.p.sp1 : 0;
	const n = [1, 1.5, 2, 3, 4].filter((x) => ratio >= x).length;
	let blue = [0, 1, 2, 3, 4].map((i) => i < n);
	if (heldMs >= 1000 && heldMs <= 3000 && !s.p.lockUi) {
		const k = Math.floor(now / 120) % 5;
		blue = blue.map((_, i) => i === k);
		yellow = blink(now, 4);
	} else if (heldMs > 3000 && !s.p.lockUi) {
		blue = blue.map(() => false);
		yellow = false;
	}
	switch (s.flash) {
		case "ok": {
			const b = blink(now, 4);
			blue = blue.map(() => b);
			break;
		}
		case "fail":
		case "abort":
			yellow = blink(now, 8);
			blue = blue.map(() => false);
			break;
		case "locked": {
			const b = blink(now, 6);
			blue = [b, false, false, false, b];
			break;
		}
		default:
			break;
	}
	if (s.teachState === 5) {
		const k = Math.floor(now / 200) % 2 === 1;
		blue = [k, !k, k, !k, k];
	}
	return { green, yellow, blue };
}

export function portLed(s: IolState | null): PortLed {
	if (!s) return "off";
	switch (s.port.state) {
		case "operate": return "green-blink";
		case "di": return s.q1 && s.p.outType !== 2 ? "yellow" : "off";
		case "error":
		case "nodevice": return "red";
		default: return "off";
	}
}
