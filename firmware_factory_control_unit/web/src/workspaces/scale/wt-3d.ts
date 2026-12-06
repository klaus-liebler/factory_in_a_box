// 3D view of the WT-40 setup with the FCU's own WebGL layer (OGL, roarm/3d/oglRenderer.ts): the DIN-rail
// transmitter with its printed front (display and LEDs drawn on a canvas texture) and four keys that can be
// pressed and held, a signal tower on the outputs, and the platform scale with its single-point load cell,
// test weights and a workpiece that are put on and taken off by clicking. Z is up, units are meters.
import { OglRenderer, type PartHandle, type TexturedHandle } from "../roarm/3d/oglRenderer.ts";
import { makeBox, makeFrustum } from "../roarm/3d/primitives.ts";
import { add, clamp, quatFromAxisAngle, quatLookAt, rotateVec3, sub, type Pose, type Quat, type Vec3 } from "../roarm/3d/math.ts";
import type { Disp, Key, WtPanel } from "./wt-panel.ts";
import { PLATFORM_G, WEIGHTS, type Plant } from "./wt-plant.ts";

type RGB = [number, number, number];
const FACE_W = 0.054, FACE_H = 0.11, DEPTH = 0.115;
const MOD: Vec3 = [0, -0.0425, 0.2]; // module centre
const FRONT_Y = MOD[1] - DEPTH / 2; // -0.1
const PX = 6; // canvas pixels per mm
const FACE_Q: Quat = quatFromAxisAngle([1, 0, 0], Math.PI / 2); // local +Z -> world -Y
const PLAT: Vec3 = [0.3, -0.2, 0.046]; // platform top centre
const SHELF_Y = -0.36;

/** mm on the front face (from its top left corner) -> world */
const faceToWorld = (xmm: number, ymm: number, out = 0): Vec3 => [MOD[0] - FACE_W / 2 + xmm / 1000, FRONT_Y - out, MOD[2] + FACE_H / 2 - ymm / 1000];

const KEYS: { k: Key; x: number; legend: string; sub: string }[] = [
	{ k: "k1", x: 9, legend: "→0←", sub: "ESC" },
	{ k: "k2", x: 21, legend: "T", sub: "◄" },
	{ k: "k3", x: 33, legend: "B/N", sub: "▲" },
	{ k: "k4", x: 45, legend: "↵", sub: "SP" },
];
const KEY_Y = 70;

// 7-segment font: segments a b c d e f g
const SEG: Record<string, string> = {
	" ": "", "0": "abcdef", "1": "bc", "2": "abdeg", "3": "abcdg", "4": "bcfg", "5": "acdfg", "6": "acdefg", "7": "abc", "8": "abcdefg", "9": "abcdfg",
	A: "abcefg", b: "cdefg", B: "cdefg", C: "adef", c: "deg", d: "bcdeg", D: "bcdeg", E: "adefg", e: "abdefg", F: "aefg", G: "acdef", g: "abcdfg", H: "bcefg", h: "cefg", I: "ef", i: "c",
	J: "bcde", L: "def", l: "ef", M: "aceg", m: "aceg", n: "ceg", N: "abcef", o: "cdeg", O: "abcdef", P: "abefg", r: "eg", R: "eg", S: "acdfg", t: "defg", T: "defg", U: "bcdef", u: "cde",
	V: "bcdef", W: "bdf", Y: "bcdfg", y: "bcdfg", "-": "g", _: "d", "?": "abeg", "^": "a",
};

export function cells(text: string): { ch: string; dp: boolean }[] {
	const out: { ch: string; dp: boolean }[] = [];
	for (const ch of text) {
		if (ch === "." && out.length) { out[out.length - 1].dp = true; continue; }
		out.push({ ch, dp: false });
	}
	while (out.length < 6) out.unshift({ ch: " ", dp: false });
	return out.slice(-6);
}

function drawDigit(g: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, segs: string, on: string, off: string): void {
	const t = w * 0.17, sk = w * 0.12; // thickness, italic skew
	const hh = h / 2;
	const P = (px: number, py: number): [number, number] => [x + px + sk * (1 - py / h), y + py];
	const seg = (k: string, pts: [number, number][]) => {
		g.fillStyle = segs.includes(k) ? on : off;
		g.beginPath();
		pts.forEach(([px, py], i) => { const [a, b] = P(px, py); if (i) g.lineTo(a, b); else g.moveTo(a, b); });
		g.closePath(); g.fill();
	};
	const hor = (yy: number): [number, number][] => [[t * 0.6, yy], [t * 1.1, yy - t / 2], [w - t * 1.1, yy - t / 2], [w - t * 0.6, yy], [w - t * 1.1, yy + t / 2], [t * 1.1, yy + t / 2]];
	const ver = (xx: number, y0: number, y1: number): [number, number][] => [[xx, y0 + t * 0.6], [xx + t / 2, y0 + t * 1.1], [xx + t / 2, y1 - t * 1.1], [xx, y1 - t * 0.6], [xx - t / 2, y1 - t * 1.1], [xx - t / 2, y0 + t * 1.1]];
	seg("a", hor(t / 2)); seg("g", hor(hh)); seg("d", hor(h - t / 2));
	seg("f", ver(t / 2, 0, hh)); seg("b", ver(w - t / 2, 0, hh)); seg("e", ver(t / 2, hh, h)); seg("c", ver(w - t / 2, hh, h));
}

/** The printed front of the module with display and LEDs (54 x 110 mm). */
export function drawFace(g: CanvasRenderingContext2D, d: Disp, phase: boolean): void {
	const W = FACE_W * 1000 * PX, H = FACE_H * 1000 * PX;
	const mm = (v: number) => v * PX;
	g.fillStyle = "#d4d9de"; g.fillRect(0, 0, W, H);
	// terminal strips (top, bottom)
	g.fillStyle = "#bfc6cd"; g.fillRect(0, 0, W, mm(9)); g.fillRect(0, H - mm(9), W, mm(9));
	g.fillStyle = "#3b4650"; g.font = `bold ${mm(2.3)}px Arial`; g.textAlign = "center"; g.textBaseline = "middle";
	["EX+", "EX−", "SE+", "SE−", "SI+", "SI−", "SH"].forEach((s, i) => g.fillText(s, mm(4 + i * 7.6), mm(4.5)));
	["24V", "0V", "O1", "O2", "O3", "I1", "I2", "mA"].forEach((s, i) => g.fillText(s, mm(3.6 + i * 6.7), H - mm(4.5)));
	// display window
	g.fillStyle = "#16090a"; g.fillRect(mm(3), mm(13), mm(48), mm(21));
	const on = "#ff2b1c", off = "rgba(255,50,30,0.07)";
	const c = cells(d.text);
	const dw = mm(5.6), dh = mm(11.5), gap = mm(1.95), x0 = mm(5.2), y0 = mm(17.5);
	g.shadowColor = "rgba(255,40,20,0.8)"; g.shadowBlur = mm(0.8);
	c.forEach((cell, i) => {
		const x = x0 + i * (dw + gap);
		const dim = d.cursor === i && !phase;
		const segs = dim ? "" : (SEG[cell.ch] ?? SEG[cell.ch.toUpperCase()] ?? "");
		drawDigit(g, x, y0, dw, dh, d.blink && !phase ? "" : segs, on, off);
		g.fillStyle = cell.dp && !(d.blink && !phase) ? on : off;
		g.beginPath(); g.arc(x + dw + gap * 0.45, y0 + dh - mm(0.4), mm(0.55), 0, Math.PI * 2); g.fill();
		if (d.cursor === i) { g.fillStyle = on; g.fillRect(x + mm(0.6), y0 + dh + mm(1.2), dw - mm(0.6), mm(0.5)); }
	});
	g.shadowBlur = 0;
	// LEDs with labels
	const led = (x: number, y: number, lit: boolean, label: string, color = "#ff3b2a") => {
		g.fillStyle = lit ? color : "#5a3633";
		if (lit) { g.shadowColor = color; g.shadowBlur = mm(1.2); }
		g.beginPath(); g.arc(mm(x), mm(y), mm(1.05), 0, Math.PI * 2); g.fill();
		g.shadowBlur = 0;
		g.fillStyle = "#2a333b"; g.font = `bold ${mm(2.2)}px Arial`; g.fillText(label, mm(x), mm(y + 3));
	};
	const L = d.leds;
	led(6, 38, L.net, "NET"); led(16.5, 38, L.zero, "→0←"); led(27, 38, L.stable, "~"); led(37.5, 38, L.kg, "kg"); led(48, 38, L.g, "g");
	const grn = "#4cff5a";
	led(6, 48.5, L.o1, "OUT1", grn); led(16.5, 48.5, L.o2, "OUT2", grn); led(27, 48.5, L.o3, "OUT3", grn); led(37.5, 48.5, L.i1, "IN1", "#ffcc33"); led(48, 48.5, L.i2, "IN2", "#ffcc33");
	// key legends
	g.fillStyle = "#1d2329";
	for (const k of KEYS) {
		g.font = `bold ${mm(3)}px Arial`; g.fillText(k.legend, mm(k.x), mm(KEY_Y + 8.5));
		g.font = `${mm(2.2)}px Arial`; g.fillStyle = "#56626d"; g.fillText(k.sub, mm(k.x), mm(KEY_Y + 12)); g.fillStyle = "#1d2329";
	}
	g.font = `bold ${mm(4.6)}px Arial`; g.fillText("WT-40", mm(27), mm(91));
	g.font = `${mm(2.5)}px Arial`; g.fillStyle = "#3b4650"; g.fillText("Wägetransmitter", mm(27), mm(96));
	g.fillText(d.menu ? "SETUP" : "", mm(27), mm(55.5));
}

interface Pick { id: string; pos: () => Vec3; r: number }

export class Wt3D {
	private ogl: OglRenderer;
	private canvas: HTMLCanvasElement;
	private face: TexturedHandle;
	private faceCanvas = document.createElement("canvas");
	private faceKey = "";
	private keyParts = new Map<Key, PartHandle>();
	private lamps: PartHandle[] = [];
	private platform: PartHandle;
	private platformParts: PartHandle[] = [];
	private weightParts = new Map<string, PartHandle[]>();
	private weightPos = new Map<string, Vec3>();
	private picks: Pick[] = [];
	private yaw = -1.25; private pitch = 0.42; private dist = 0.85;
	private center: Vec3 = [0.18, -0.15, 0.1];
	private drag: { x: number; y: number; mode: "orbit" | "pan" } | null = null;
	private pressedKey: Key | null = null;
	visible = true;
	onHover: ((text: string) => void) | null = null;

	constructor(private readonly host: HTMLElement, private readonly panel: WtPanel, private readonly plant: () => Plant | null, private readonly onToggleWeight: (id: string) => void) {
		this.canvas = document.createElement("canvas");
		this.canvas.style.cssText = "position:absolute;inset:0;width:100%;height:100%;touch-action:none;display:block";
		host.append(this.canvas);
		this.ogl = new OglRenderer(this.canvas);
		this.faceCanvas.width = FACE_W * 1000 * PX; this.faceCanvas.height = FACE_H * 1000 * PX;
		this.build();
		this.face = this.ogl.createTexturedQuad(this.faceCanvas, FACE_W, FACE_H);
		this.ogl.setPose(this.face, { pos: [MOD[0], FRONT_Y - 0.0002, MOD[2]], quat: FACE_Q });
		this.platform = this.platformParts[0];
		new ResizeObserver(() => this.resize()).observe(host);
		this.resize();
		this.canvas.addEventListener("pointerdown", (e) => this.down(e));
		this.canvas.addEventListener("pointermove", (e) => this.move(e));
		window.addEventListener("pointerup", () => this.up());
		this.canvas.addEventListener("wheel", (e) => { e.preventDefault(); this.dist = clamp(this.dist * (1 + Math.sign(e.deltaY) * 0.1), 0.12, 3); }, { passive: false });
		this.canvas.addEventListener("contextmenu", (e) => e.preventDefault());
		const loop = () => { requestAnimationFrame(loop); if (this.visible) this.frame(); };
		requestAnimationFrame(loop);
	}

	private part(mesh: Parameters<OglRenderer["createPart"]>[0], color: RGB, pos: Vec3, quat: Quat = [0, 0, 0, 1], metallic = 0, roughness = 0.6): PartHandle {
		const p = this.ogl.createPart(mesh, color, 1, { metallic, roughness });
		this.ogl.setPose(p, { pos, quat });
		return p;
	}

	private build(): void {
		// mounting plate, DIN rail, table
		this.part(makeBox(0.75, 0.01, 0.42), [178, 184, 190], [0.17, 0.02, 0.21], undefined, 0.5, 0.5);
		this.part(makeBox(0.7, 0.008, 0.035), [200, 204, 208], [0.17, 0.011, 0.2], undefined, 0.9, 0.3);
		this.part(makeBox(0.75, 0.48, 0.02), [196, 170, 132], [0.17, -0.22, -0.01], undefined, 0, 0.8);
		// the module: housing, terminal blocks with screws
		this.part(makeBox(FACE_W, DEPTH, FACE_H), [212, 217, 222], MOD, undefined, 0, 0.55);
		for (const z of [MOD[2] + FACE_H / 2 + 0.006, MOD[2] - FACE_H / 2 - 0.006]) {
			this.part(makeBox(FACE_W - 0.004, 0.028, 0.012), [60, 150, 70], [MOD[0], FRONT_Y + 0.016, z], undefined, 0, 0.5);
			for (let i = 0; i < 7; i++) {
				const x = MOD[0] - FACE_W / 2 + 0.005 + i * 0.0074;
				const top = z > MOD[2];
				this.part(makeFrustum(10, 0.0022, 0, 0.0022, 0.002, true), [160, 165, 170], [x, FRONT_Y + 0.012, top ? z + 0.005 : z - 0.007], undefined, 0.9, 0.3);
			}
		}
		// keys
		for (const k of KEYS) {
			const p = this.part(makeBox(0.0095, 0.004, 0.0095), [60, 68, 76], faceToWorld(k.x, KEY_Y, 0.002), undefined, 0, 0.45);
			this.keyParts.set(k.k, p);
			this.picks.push({ id: `key:${k.k}`, pos: () => faceToWorld(k.x, KEY_Y, 0.003), r: 0.0065 });
		}
		// signal tower: OUT1 yellow (bottom), OUT2 red, OUT3 green (top) - "H1..H3"
		const tx = 0.11, tz = 0.17;
		this.part(makeFrustum(16, 0.012, 0, 0.012, 0.03, true), [40, 44, 48], [tx, -0.005, tz - 0.03]);
		const lampColors: RGB[] = [[255, 190, 30], [235, 40, 30], [40, 210, 70]];
		lampColors.forEach((c, i) => this.lamps.push(this.part(makeFrustum(16, 0.012, 0, 0.012, 0.026, true), c, [tx, -0.005, tz + i * 0.027], undefined, 0, 0.3)));
		this.part(makeFrustum(16, 0.008, 0, 0.004, 0.008, true), [40, 44, 48], [tx, -0.005, tz + 0.081]);
		// scale: base, load cell, spacers, platform
		this.part(makeBox(0.22, 0.22, 0.01), [70, 78, 86], [PLAT[0], PLAT[1], 0.005], undefined, 0.3, 0.6);
		this.part(makeBox(0.03, 0.0127, 0.006), [90, 95, 100], [PLAT[0] - 0.05, PLAT[1], 0.013]);
		this.part(makeBox(0.13, 0.0127, 0.0254), [200, 205, 212], [PLAT[0], PLAT[1], 0.0287], undefined, 0.8, 0.35);
		this.part(makeBox(0.012, 0.0128, 0.0255), [40, 40, 40], [PLAT[0] + 0.005, PLAT[1], 0.0287]); // strain gauge cover
		this.platformParts.push(this.part(makeBox(0.21, 0.21, 0.004), [220, 224, 228], [PLAT[0], PLAT[1], PLAT[2] - 0.002], undefined, 0.85, 0.3));
		this.platformParts.push(this.part(makeBox(0.03, 0.0127, 0.004), [90, 95, 100], [PLAT[0] + 0.05, PLAT[1], PLAT[2] - 0.006]));
		this.picks.push({ id: "platform", pos: () => [PLAT[0] + 0.08, PLAT[1] - 0.08, PLAT[2]], r: 0.012 });
		// cable to the bottom terminals
		this.ogl.createLines([
			{ a: [PLAT[0] + 0.065, PLAT[1], 0.028], b: [PLAT[0] + 0.1, PLAT[1] + 0.02, 0.01] },
			{ a: [PLAT[0] + 0.1, PLAT[1] + 0.02, 0.01], b: [0.05, -0.02, 0.0] },
			{ a: [0.05, -0.02, 0.0], b: [0.0, -0.08, MOD[2] - FACE_H / 2 - 0.012] },
		], [30, 30, 30]);
		// weights: a body and a knob each; the workpiece a wooden cube
		WEIGHTS.forEach((w, i) => {
			const parts: PartHandle[] = [];
			if (w.kind === "piece") {
				parts.push(this.part(makeBox(0.025, 0.025, 0.025), [198, 150, 92], [0, 0, 0]));
			} else {
				const r = 0.0075 * Math.cbrt(w.grams / 20), h = r * 1.3;
				parts.push(this.part(makeFrustum(24, r, 0, r, h, true), [205, 208, 212], [0, 0, 0], undefined, 0.95, 0.25));
				parts.push(this.part(makeFrustum(16, r * 0.45, h, r * 0.35, h + r * 0.55, true), [205, 208, 212], [0, 0, 0], undefined, 0.95, 0.25));
			}
			this.weightParts.set(w.id, parts);
			this.picks.push({ id: `w:${w.id}`, pos: () => add(this.weightPos.get(w.id) ?? [0, 0, 0], [0, 0, 0.012]), r: w.kind === "piece" ? 0.016 : 0.0075 * Math.cbrt(w.grams / 20) + 0.004 });
			void i;
		});
	}

	/** where weight `id` stands: on the shelf row or in its slot on the platform */
	private placeWeights(sink: number): void {
		const p = this.plant();
		const slots: [number, number][] = [[-0.06, -0.06], [0.06, -0.06], [-0.06, 0.06], [0.06, 0.06], [0, 0], [0, -0.065], [0.065, 0]];
		WEIGHTS.forEach((w, i) => {
			const on = !!p?.s.on[w.id];
			const plat = p ? p.s.platform : true;
			const base: Vec3 = on ? [PLAT[0] + slots[i][0], PLAT[1] + slots[i][1], (plat ? PLAT[2] : 0.033) - sink] : [0.1 + i * 0.06, SHELF_Y, 0];
			this.weightPos.set(w.id, base);
			const parts = this.weightParts.get(w.id)!;
			const off: Vec3 = w.kind === "piece" ? [0, 0, 0.0125] : [0, 0, 0];
			parts.forEach((pt) => this.ogl.setPose(pt, { pos: add(base, off), quat: [0, 0, 0, 1] }));
		});
	}

	private resize(): void {
		const w = this.host.clientWidth || 1, h = this.host.clientHeight || 1;
		this.ogl.resize(w, h, Math.min(2, window.devicePixelRatio || 1));
	}

	private cameraPose(): Pose {
		const cp = Math.cos(this.pitch);
		const eye: Vec3 = add(this.center, [Math.cos(this.yaw) * cp * this.dist, Math.sin(this.yaw) * cp * this.dist, Math.sin(this.pitch) * this.dist]);
		return { pos: eye, quat: quatLookAt(eye, this.center, [0, 0, 1]) };
	}

	focusPanel(): void { this.center = [MOD[0], FRONT_Y, MOD[2] - 0.005]; this.yaw = -Math.PI / 2; this.pitch = 0.05; this.dist = 0.2; }
	focusAll(): void { this.center = [0.18, -0.15, 0.1]; this.yaw = -1.25; this.pitch = 0.42; this.dist = 0.85; }
	focusScale(): void { this.center = [PLAT[0], PLAT[1] - 0.05, 0.03]; this.yaw = -1.35; this.pitch = 0.55; this.dist = 0.5; }

	private project(p: Vec3): [number, number, number] | null {
		const cam = this.cameraPose();
		const inv: Quat = [-cam.quat[0], -cam.quat[1], -cam.quat[2], cam.quat[3]];
		const l = rotateVec3(inv, sub(p, cam.pos));
		const z = -l[2];
		if (z < 0.01) return null;
		const H = this.host.clientHeight, W = this.host.clientWidth;
		const f = H / 2 / Math.tan((40 * Math.PI) / 180 / 2);
		return [W / 2 + (l[0] * f) / z, H / 2 - (l[1] * f) / z, f / z];
	}

	private pick(e: PointerEvent): Pick | null {
		const r = this.canvas.getBoundingClientRect();
		const x = e.clientX - r.left, y = e.clientY - r.top;
		let best: Pick | null = null, bestD = Infinity;
		for (const p of this.picks) {
			const s = this.project(p.pos());
			if (!s) continue;
			const d = Math.hypot(s[0] - x, s[1] - y);
			if (d < Math.max(8, p.r * s[2]) && d < bestD) { best = p; bestD = d; }
		}
		return best;
	}

	private down(e: PointerEvent): void {
		const p = e.button === 0 ? this.pick(e) : null;
		if (p?.id.startsWith("key:")) {
			this.pressedKey = p.id.slice(4) as Key;
			this.panel.key(this.pressedKey, true);
			return;
		}
		if (p?.id.startsWith("w:")) { this.onToggleWeight(p.id.slice(2)); return; }
		if (p?.id === "platform") { this.onToggleWeight("platform"); return; }
		this.drag = { x: e.clientX, y: e.clientY, mode: e.button === 0 && !e.shiftKey ? "orbit" : "pan" };
		this.canvas.setPointerCapture(e.pointerId);
	}

	private move(e: PointerEvent): void {
		if (!this.drag) {
			const p = this.pick(e);
			this.canvas.style.cursor = p ? "pointer" : "grab";
			const w = p?.id.startsWith("w:") ? WEIGHTS.find((x) => x.id === p.id.slice(2)) : null;
			this.onHover?.(p ? (w ? `${w.label}: klicken zum Auflegen/Abnehmen` : p.id === "platform" ? "Plattform abnehmen/aufsetzen (Totlast)" : "Taste: drücken, für lang 2 s halten") : "");
			return;
		}
		const dx = e.clientX - this.drag.x, dy = e.clientY - this.drag.y;
		this.drag.x = e.clientX; this.drag.y = e.clientY;
		if (this.drag.mode === "orbit") {
			this.yaw -= dx * 0.008;
			this.pitch = clamp(this.pitch + dy * 0.008, -0.2, 1.45);
		} else {
			const k = this.dist * 0.0015;
			const cam = this.cameraPose();
			const right = rotateVec3(cam.quat, [1, 0, 0]), up = rotateVec3(cam.quat, [0, 1, 0]);
			this.center = add(this.center, add(right.map((v) => -v * dx * k) as Vec3, up.map((v) => v * dy * k) as Vec3));
		}
	}

	private up(): void {
		if (this.pressedKey) { this.panel.key(this.pressedKey, false); this.pressedKey = null; }
		this.drag = null;
	}

	private frame(): void {
		const d = this.panel.display();
		const phase = this.panel.phase;
		const key = JSON.stringify(d) + phase;
		if (key !== this.faceKey) {
			this.faceKey = key;
			const g = this.faceCanvas.getContext("2d")!;
			drawFace(g, d, phase);
			this.ogl.refreshTexture(this.face);
		}
		for (const [k, p] of this.keyParts) {
			const x = KEYS.find((q) => q.k === k)!.x;
			this.ogl.setPose(p, { pos: faceToWorld(x, KEY_Y, this.panel.isHeld(k) ? 0.0008 : 0.002), quat: [0, 0, 0, 1] });
		}
		const outs = [d.leds.o1, d.leds.o2, d.leds.o3];
		const lit: RGB[] = [[255, 200, 40], [255, 50, 35], [60, 255, 90]], dark: RGB[] = [[90, 70, 25], [80, 25, 22], [25, 75, 35]];
		this.lamps.forEach((p, i) => this.ogl.setColor(p, outs[i] ? lit[i] : dark[i]));
		const plant = this.plant();
		// platform sink, exaggerated (0.4 mm per 100 g) so the oscillation is visible
		const sink = plant ? Math.max(-0.004, Math.min(0.01, ((plant.force - PLATFORM_G) / 100) * 0.0004)) : 0;
		const plat = plant ? plant.s.platform : true;
		this.platformParts.forEach((p) => this.ogl.setVisible(p, plat));
		this.ogl.setPose(this.platform, { pos: [PLAT[0], PLAT[1], PLAT[2] - 0.002 - sink], quat: [0, 0, 0, 1] });
		this.placeWeights(sink);
		for (const [, parts] of this.weightParts) parts.forEach((p) => this.ogl.setVisible(p, !!plant));
		const cam = this.cameraPose();
		this.ogl.render({ pose: cam, fovY: (40 * Math.PI) / 180 });
	}
}
