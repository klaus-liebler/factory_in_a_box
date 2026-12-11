// 3D model of the FU-20 teaching drive with its motor and the machine it drives (a conveyor, or a piston
// compressor with an air receiver), on the shared scene renderer and orbit camera
// (core/3d). The model is built in its own frame (1 unit = 100 mm, Y up); a root group turns it into the
// renderer's Z-up world. Dimensions after a frame size A compact drive (about 90 x 166 x 146 mm), own design.
import { SceneRenderer, type PartHandle } from "../../../core/3d/scene-renderer.ts";
import { OrbitView } from "../../../core/3d/orbit-view.ts";
import { makeBox, makeFrustum, makeSphere, type Mesh } from "../../../core/3d/primitives.ts";
import { quatFromAxisAngle, type Vec3 } from "../../../core/3d/math.ts";
import { drawLcd } from "./lcd.js";
import type { RegisterDrive } from "./register-drive.js";
import type { Bop } from "./bop.js";

const MM = 0.01;
type Rgb = [number, number, number];

/** "#rrggbb" in linear light, 0..255 (the shader works linearly and applies the gamma at the end) */
const lin = (c: string): Rgb => {
	const n = parseInt(c.slice(1), 16);
	return [16, 8, 0].map((s) => ((((n >> s) & 255) / 255) ** 2.2) * 255) as Rgb;
};
/** Y-up model frame -> Z-up world (rotation about X by +90 degrees) */
const toWorld = (v: Vec3): Vec3 => [v[0], -v[2], v[1]];
const rotX = (a: number) => quatFromAxisAngle([1, 0, 0], a);
const rotY = (a: number) => quatFromAxisAngle([0, 1, 0], a);
const rotZ = (a: number) => quatFromAxisAngle([0, 0, 1], a);

/** A cylinder/cone along the model's Y axis (radius r1 at the top), centred like a box. */
function cylinderY(r1: number, r2: number, h: number, seg: number): Mesh {
	const m = makeFrustum(seg, r2, -h / 2, r1, h / 2, true);
	const p = m.positions;
	for (let i = 0; i < p.length; i += 3) [p[i + 1], p[i + 2]] = [p[i + 2], -p[i + 1]];
	return m;
}

function labelCanvas(lines: string | (string | { text: string; font: string })[], { w = 512, h = 128, bg = "", fg = "#222", font = 'bold 44px "Segoe UI", Arial' } = {}): HTMLCanvasElement {
	const c = document.createElement("canvas");
	c.width = w;
	c.height = h;
	const g = c.getContext("2d")!;
	if (bg) { g.fillStyle = bg; g.fillRect(0, 0, w, h); }
	g.fillStyle = fg;
	g.textAlign = "center";
	g.textBaseline = "middle";
	const arr = Array.isArray(lines) ? lines : [lines];
	arr.forEach((l, i) => {
		g.font = typeof l === "object" ? l.font : font;
		g.fillText(typeof l === "object" ? l.text : l, w / 2, (h / (arr.length + 1)) * (i + 1));
	});
	return c;
}

/** Tube along a Catmull-Rom curve (the motor cable). */
function tube(pts: Vec3[], radius: number, seg = 48, rad = 10): Mesh {
	const P = (t: number): Vec3 => {
		const n = pts.length - 1, f = Math.min(n - 1e-6, t * n), i = Math.floor(f), u = f - i;
		const p0 = pts[Math.max(0, i - 1)], p1 = pts[i], p2 = pts[i + 1], p3 = pts[Math.min(n, i + 2)];
		return [0, 1, 2].map((k) => 0.5 * (2 * p1[k] + (-p0[k] + p2[k]) * u + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * u * u + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * u * u * u)) as Vec3;
	};
	const norm = (v: Vec3): Vec3 => { const l = Math.hypot(...v) || 1; return [v[0] / l, v[1] / l, v[2] / l]; };
	const pos: number[] = [], idx: number[] = [];
	let N: Vec3 = [0, 0, 1];
	for (let i = 0; i <= seg; i++) {
		const t = i / seg, a = P(t), b = P(Math.min(1, t + 1e-3)), c = P(Math.max(0, t - 1e-3));
		const T = norm([b[0] - c[0], b[1] - c[1], b[2] - c[2]]);
		const d = N[0] * T[0] + N[1] * T[1] + N[2] * T[2];
		N = [N[0] - T[0] * d, N[1] - T[1] * d, N[2] - T[2] * d];
		N = Math.hypot(...N) < 1e-3 ? [1, 0, 0] : norm(N);
		const B = norm([T[1] * N[2] - T[2] * N[1], T[2] * N[0] - T[0] * N[2], T[0] * N[1] - T[1] * N[0]]);
		for (let j = 0; j <= rad; j++) {
			const ang = (j / rad) * Math.PI * 2, cs = Math.cos(ang), sn = Math.sin(ang);
			for (let k = 0; k < 3; k++) pos.push(a[k] + (N[k] * cs + B[k] * sn) * radius);
		}
	}
	for (let i = 0; i < seg; i++)
		for (let j = 0; j < rad; j++) {
			const a = i * (rad + 1) + j, b = a + rad + 1;
			idx.push(a, b, a + 1, b, b + 1, a + 1);
		}
	return { positions: new Float32Array(pos), indices: new Uint16Array(idx) };
}

interface Button { key: string; tip: string; node: PartHandle; baseZ: number }

export class Device3D {
	visible = true;
	private readonly canvas = document.createElement("canvas");
	private readonly gl: SceneRenderer;
	private readonly orbit: OrbitView;
	private readonly root: PartHandle;
	private readonly buttons: Button[] = [];
	private lastFocus: "device" | "overview" = "overview";
	private lcdCanvas = document.createElement("canvas");
	private lcd!: PartHandle;
	private lcdKey = "";
	private led!: PartHandle;
	private shaft!: PartHandle;
	private belt!: PartHandle;
	private rollers: PartHandle[] = [];
	private boxes: PartHandle[] = [];
	// compressor: flywheel, crank drive and the receiver's pressure gauge
	private flywheel: PartHandle | null = null;
	private piston!: PartHandle;
	private rod!: PartHandle;
	private needle!: PartHandle;
	private pressureLabel!: HTMLCanvasElement;
	private pressureQuad!: PartHandle;
	private pressureShown = "";
	/** Pressure in the receiver in bar: a visual model only (filled by the speed, emptied by consumers). */
	private pressure = 0;
	private readonly beltLen = 2.2;
	private beltOffset = 0;
	private motorAngle = 0;
	private last = performance.now();

	constructor(private readonly container: HTMLElement, private readonly d: RegisterDrive, private readonly bop: Bop, private readonly machine: "conveyor" | "compressor" = "conveyor") {
		this.canvas.style.display = "block";
		container.appendChild(this.canvas);
		// lights from the front (the model faces -Y in the world)
		this.gl = new SceneRenderer(this.canvas, { clearColor: [0.914, 0.929, 0.945], preserveDrawingBuffer: true, keyDir: toWorld([0.45, 0.72, 0.53]), fillDir: toWorld([-0.78, 0.35, 0.52]) });
		this.root = this.gl.createGroup();
		this.root.quat = rotX(Math.PI / 2);
		this.orbit = new OrbitView(this.canvas, {
			center: [1.5, 0, 0.6], yaw: -Math.PI / 2, pitch: 0.2, dist: 7, fovYDeg: 36, distMin: 1.2, distMax: 14,
			onPress: (key, down) => this.press(key, down),
			onHover: (key) => { this.canvas.title = this.buttons.find((b) => b.key === key)?.tip ?? ""; },
		});
		this.buildEnvironment();
		this.buildDrive();
		this.buildMotor();
		if (machine === "compressor") this.buildCompressor();
		else this.buildConveyor();
		new ResizeObserver(() => this.resize()).observe(container);
		this.resize();
		const loop = () => { requestAnimationFrame(loop); if (this.visible) this.frame(); };
		loop();
	}

	// ------------------------------------------------------------------ building blocks (model frame, Y up)
	private group(parent: PartHandle, x = 0, y = 0, z = 0): PartHandle {
		const g = this.gl.createGroup(parent);
		g.pos = [x, y, z];
		return g;
	}
	private add(parent: PartHandle, mesh: Mesh, color: string, x: number, y: number, z: number, metallic = 0.05, roughness = 0.5): PartHandle {
		const m = this.gl.createPart(mesh, lin(color), 1, { metallic, roughness }, parent);
		m.pos = [x, y, z];
		return m;
	}
	private box(parent: PartHandle, w: number, h: number, d: number, color: string, x: number, y: number, z: number, metallic?: number, roughness?: number) {
		return this.add(parent, makeBox(w, h, d), color, x, y, z, metallic, roughness);
	}
	private cyl(parent: PartHandle, r1: number, r2: number, h: number, color: string, metallic: number, roughness: number, seg = 32) {
		return this.add(parent, cylinderY(r1, r2, h, seg), color, 0, 0, 0, metallic, roughness);
	}
	private label(parent: PartHandle, canvas: HTMLCanvasElement, w: number, h: number, x: number, y: number, z: number): PartHandle {
		const m = this.gl.createTexturedQuad(canvas, w, h, { transparent: true, mipmaps: true }, parent);
		m.pos = [x, y, z];
		return m;
	}

	private buildEnvironment() {
		const s = this.root;
		this.box(s, 6, 3.2, 0.04, "#b9bfc6", 1.4, 1.0, -0.78, 0.4, 0.6); // mounting plate
		this.box(s, 20, 0.01, 20, "#d5dadf", 0, -0.605, 0, 0, 0.95); // floor
		this.box(s, 6, 0.3, 0.4, "#7d8a96", 1.4, 2.3, -0.56, 0.1, 0.7); // cable duct top
		this.box(s, 6, 0.3, 0.4, "#7d8a96", 1.4, -0.25, -0.56, 0.1, 0.7); // cable duct bottom
	}

	// ------------------------------------------------------------------ drive
	private buildDrive() {
		const W = 90 * MM, H = 166 * MM, D = 146 * MM;
		const g = this.group(this.root, 0, H / 2 + 0.2, -0.76 + D / 2);
		const alu = "#a8adb3";
		// heat sink at the back with fins
		this.box(g, W * 0.98, H * 0.98, D * 0.25, alu, 0, 0, -D * 0.37, 0.8, 0.35);
		for (let i = -4; i <= 4; i++) this.box(g, 0.012, H * 0.98, D * 0.12, alu, (i * W) / 9.5, 0, -D * 0.43, 0.8, 0.35);
		// housing with vents
		this.box(g, W, H, D * 0.76, "#2f3338", 0, 0, D * 0.11, 0.1, 0.55);
		for (let i = -3; i <= 3; i++) this.box(g, W * 0.7, 0.006, 0.03, "#111111", 0, H / 2, D * 0.11 + i * 0.07, 0, 0.9);
		// front cover
		const zf = D * 0.11 + D * 0.38;
		this.box(g, W * 0.92, H * 0.94, 0.04, "#43484f", 0, 0, zf, 0.05, 0.45);
		const zFace = zf + 0.02;
		this.label(g, labelCanvas([{ text: "FU-20", font: 'bold 60px "Segoe UI", Arial' }, { text: "Lehrumrichter 0,37 kW", font: '30px "Segoe UI", Arial' }], { w: 512, h: 160, fg: "#e8ecef" }), W * 0.8, 0.25, 0, H * 0.4, zFace + 0.002);
		this.led = this.add(g, makeSphere(0.018), "#2f9e55", W * 0.36, H * 0.4, zFace + 0.01, 0, 0.3);

		// operator panel with display
		const bopH = 0.78, bopY = H * 0.08;
		this.box(g, W * 0.84, bopH, 0.02, "#cfd3d8", 0, bopY, zFace + 0.008, 0.05, 0.5);
		const zB = zFace + 0.02;
		this.lcdCanvas.width = 800;
		this.lcdCanvas.height = 300;
		drawLcd(this.lcdCanvas.getContext("2d")!, 800, 300, { text: "", icons: {} });
		const lcdW = W * 0.74, lcdH = (lcdW * 300) / 800;
		this.box(g, lcdW + 0.04, lcdH + 0.04, 0.01, "#1b1d20", 0, bopY + bopH * 0.27, zB, 0, 0.6);
		this.lcd = this.label(g, this.lcdCanvas, lcdW, lcdH, 0, bopY + bopH * 0.27, zB + 0.0065);
		// keys 3 x 2
		const keyDefs = [
			{ k: "M", label: "M", col: 0, row: 0, color: "#eceff1", fg: "#222", tip: "M – Menü (lang: Setup)" },
			{ k: "OK", label: "OK", col: 1, row: 0, color: "#eceff1", fg: "#222", tip: "OK – bestätigen (lang: Schnellwahl)" },
			{ k: "up", label: "▲", col: 2, row: 0, color: "#eceff1", fg: "#222", tip: "▲ – erhöhen" },
			{ k: "stop", label: "O", col: 0, row: 1, color: "#d8343b", fg: "#fff", tip: "AUS (2× / lang: Austrudeln)" },
			{ k: "run", label: "I", col: 1, row: 1, color: "#2f9e55", fg: "#fff", tip: "EIN" },
			{ k: "down", label: "▼", col: 2, row: 1, color: "#eceff1", fg: "#222", tip: "▼ – verringern" },
		];
		const kx = W * 0.25, ky = 0.17;
		for (const kd of keyDefs) {
			const node = this.group(g, (kd.col - 1) * kx, bopY - bopH * 0.12 - kd.row * ky, zB + 0.02);
			const capHolder = this.group(node);
			capHolder.quat = rotX(Math.PI / 2);
			this.cyl(capHolder, 0.075, 0.08, 0.04, kd.color, 0, 0.35, 40);
			this.label(node, labelCanvas(kd.label, { w: 128, h: 128, fg: kd.fg, font: `bold ${kd.label.length > 1 ? 52 : 70}px "Segoe UI", Arial` }), 0.13, 0.13, 0, 0, 0.0215);
			this.buttons.push({ key: kd.k, tip: kd.tip, node, baseZ: node.pos[2] });
			this.orbit.targets.push({ id: kd.k, pos: () => this.gl.worldPoint(node), r: 0.08 });
		}
		// terminal cover with control terminals
		this.box(g, W * 0.84, 0.42, 0.02, "#3a3f45", 0, -H * 0.33, zFace + 0.008, 0.05, 0.5);
		this.label(g, labelCanvas([{ text: "Steuerklemmen", font: 'bold 34px "Segoe UI", Arial' }, { text: "DI1 DI2 DI3 DI4 DIC  AI1 0V  AO1  RL1", font: "26px Consolas, monospace" }], { w: 640, h: 140, fg: "#dfe4e8" }), W * 0.8, 0.16, 0, -H * 0.29, zFace + 0.02);
		this.box(g, W * 0.76, 0.08, 0.04, "#3d8a4a", 0, -H * 0.39, zFace + 0.03, 0, 0.6);
		for (let i = 0; i < 9; i++) {
			const h = this.group(g, -W * 0.34 + i * ((W * 0.68) / 8), -H * 0.39, zFace + 0.055);
			h.quat = rotX(Math.PI / 2);
			this.cyl(h, 0.012, 0.012, 0.012, "#c0c4c8", 0.9, 0.3, 12);
		}
		// power terminals top and bottom
		const pwr = (y: number, text: string) => {
			this.box(g, W * 0.7, 0.07, 0.25, "#25282c", 0, y, D * 0.15, 0, 0.6);
			this.label(g, labelCanvas(text, { w: 512, h: 64, fg: "#e0e0e0", font: 'bold 34px "Segoe UI", Arial' }), W * 0.7, 0.0875, 0, y, D * 0.15 + 0.127);
		};
		pwr(H / 2 + 0.035, "L1  L2  L3  PE");
		pwr(-H / 2 - 0.035, "U  V  W  DC+ DC−");
		// rating plate on the side
		const tp = this.label(g, labelCanvas([
			{ text: "FU-20 Lehrumrichter (in der FCU)", font: 'bold 30px "Segoe UI", Arial' },
			{ text: "IN: 3AC 380–480 V 50/60 Hz", font: '26px "Segoe UI", Arial' },
			{ text: "OUT: 3AC 0–400 V 0–550 Hz 1,3 A", font: '26px "Segoe UI", Arial' },
			{ text: "0,37 kW · IP20 · Lehrmodell", font: '26px "Segoe UI", Arial' },
		], { w: 512, h: 256, bg: "#e9ecef", fg: "#222" }), 0.62, 0.31, W / 2 + 0.003, 0.1, D * 0.11);
		tp.quat = rotY(Math.PI / 2);
	}

	// ------------------------------------------------------------------ motor
	private buildMotor() {
		const grey = "#5b6e7f";
		const m = this.group(this.root, 1.45, -0.18, 0.65);
		const axisX = (parent: PartHandle, x = 0) => { const h = this.group(parent, x); h.quat = rotZ(Math.PI / 2); return h; };
		this.cyl(axisX(m), 0.28, 0.28, 0.7, grey, 0.5, 0.45, 40);
		for (let i = 0; i < 16; i++) {
			const a = (i / 16) * Math.PI * 2;
			this.box(m, 0.66, 0.03, 0.05, grey, 0, Math.cos(a) * 0.29, Math.sin(a) * 0.29, 0.5, 0.45).quat = rotX(a);
		}
		this.cyl(axisX(m, -0.44), 0.27, 0.27, 0.18, "#4a5866", 0.4, 0.6, 32);
		this.box(m, 0.22, 0.12, 0.2, grey, 0.05, 0.33, 0, 0.5, 0.45);
		this.box(m, 0.5, 0.06, 0.5, grey, 0, -0.3, 0, 0.5, 0.45);
		this.cyl(axisX(m, 0.37), 0.2, 0.2, 0.04, grey, 0.5, 0.45, 32);
		// shaft (turns about X) with key and coupling
		this.shaft = this.group(m, 0.52);
		this.cyl(axisX(this.shaft), 0.035, 0.035, 0.32, "#cfd4d9", 0.9, 0.25, 20);
		this.box(this.shaft, 0.2, 0.02, 0.02, "#e5a50a", 0.02, 0.035, 0, 0, 0.5);
		this.cyl(axisX(this.shaft, 0.16), 0.08, 0.08, 0.1, "#e5a50a", 0, 0.5, 24);
		this.box(this.shaft, 0.102, 0.03, 0.02, "#222222", 0.16, 0.07, 0, 0, 0.6);
		// motor rating plate (fixed data; the parameters have to match it!)
		this.label(m, labelCanvas(["3~ Mot  50 Hz  Y 400 V", "0,73 A  cos φ 0,75", "0,25 kW  1370 /min"], { w: 256, h: 128, bg: "#dde2e6", font: '22px "Segoe UI", Arial' }), 0.22, 0.11, 0.1, 0.05, 0.3);
		// cable drive -> motor
		this.add(this.root, tube([[0, 0.17, -0.1], [0, -0.2, 0], [0.6, -0.5, 0.4], [1.4, -0.45, 0.6], [1.5, 0.15, 0.65]], 0.025), "#e2762b", 0, 0, 0, 0, 0.6);
	}

	// ------------------------------------------------------------------ conveyor
	private buildConveyor() {
		const grey = "#5b6e7f";
		const cv = this.group(this.root, 2.75, 0.05, 0.65);
		const frame = "#9aa3ab";
		const L = this.beltLen;
		for (const z of [-0.33, 0.33]) this.box(cv, L, 0.12, 0.04, frame, 0, 0, z, 0.6, 0.4);
		for (const x of [-L / 2 + 0.1, L / 2 - 0.1]) for (const z of [-0.3, 0.3]) this.box(cv, 0.05, 0.62, 0.05, frame, x, -0.34, z, 0.6, 0.4);
		// belt: a stripe texture scrolled along it (8 stripes per belt length as drawn)
		const c = document.createElement("canvas");
		c.width = 2048;
		c.height = 64;
		const gx = c.getContext("2d")!;
		gx.fillStyle = "#4a4f54";
		gx.fillRect(0, 0, c.width, 64);
		gx.fillStyle = "#7a8086";
		for (let i = 0; i < c.width; i += 32) gx.fillRect(i, 0, 10, 64);
		this.belt = this.gl.createTexturedQuad(c, L - 0.1, 0.6, { repeat: true }, cv);
		this.belt.pos = [0, 0.086, 0];
		this.belt.quat = rotX(-Math.PI / 2);
		this.box(cv, L - 0.1, 0.02, 0.6, "#2b2e31", 0, 0.074, 0, 0, 0.9);
		for (const x of [-L / 2 + 0.05, L / 2 - 0.05]) {
			const h = this.group(cv, x);
			h.quat = rotX(Math.PI / 2);
			const r = this.group(h);
			this.cyl(r, 0.06, 0.06, 0.62, frame, 0.6, 0.4, 20);
			this.rollers.push(r);
		}
		this.box(this.root, 0.3, 0.36, 0.36, grey, 2.2 - 0.62, -0.18, 0.65, 0.4, 0.5); // gearbox
		this.boxes = ["#e5a50a", "#3a7bd5", "#d8343b"].map((col, i) => this.box(cv, 0.22, 0.18, 0.22, col, -L / 2 + 0.3 + i * 0.7, 0.18, 0, 0, 0.6));
	}

	// ------------------------------------------------------------------ piston compressor with air receiver
	/** Single-cylinder piston compressor on the motor shaft: crankcase, flywheel, a see-through cylinder with
	 *  piston and connecting rod, finned head, discharge pipe into a vertical air receiver with a gauge. */
	private buildCompressor() {
		const red = "#b5382c", steel = "#cfd4d9", dark = "#3a3f45";
		const axisX = (parent: PartHandle, x = 0) => { const h = this.group(parent, x); h.quat = rotZ(Math.PI / 2); return h; };
		const cp = this.group(this.root, 2.55, -0.18, 0.65); // on the motor axis
		// shaft from the coupling into the crankcase, crankcase on a foot
		this.cyl(axisX(cp, -0.3), 0.035, 0.035, 0.16, steel, 0.9, 0.25, 20);
		this.box(cp, 0.44, 0.42, 0.42, red, 0, 0, 0, 0.3, 0.5);
		this.box(cp, 0.56, 0.06, 0.5, dark, 0, -0.27, 0, 0.3, 0.6);
		this.label(cp, labelCanvas(["Kolbenverdichter", { text: "1 Zylinder · 10 bar", font: '30px "Segoe UI", Arial' }], { w: 512, h: 160, fg: "#f4e9e7" }), 0.4, 0.125, 0, 0.02, 0.212);
		// flywheel on the far side, with spokes so that it is seen turning
		this.flywheel = this.group(cp, 0.26);
		this.cyl(axisX(this.flywheel), 0.22, 0.22, 0.05, dark, 0.5, 0.45, 40);
		for (let i = 0; i < 3; i++) this.box(this.flywheel, 0.06, 0.4, 0.05, "#e5a50a", 0.02, 0, 0, 0, 0.5).quat = rotX((i * Math.PI) / 3);
		// cylinder (see-through), piston and connecting rod inside, finned head on top
		const barrel = this.gl.createPart(cylinderY(0.13, 0.13, 0.5, 40), lin("#a9c2db"), 0.3, { metallic: 0.2, roughness: 0.2 }, cp);
		barrel.pos = [0, 0.46, 0];
		this.box(cp, 0.3, 0.03, 0.3, red, 0, 0.225, 0, 0.3, 0.5); // cylinder flange
		this.piston = this.group(cp);
		this.cyl(this.piston, 0.12, 0.12, 0.12, "#8d949b", 0.85, 0.3, 32);
		this.rod = this.box(cp, 0.035, 1, 0.035, steel, 0, 0, 0, 0.9, 0.3);
		const head = this.group(cp, 0, 0.77, 0);
		this.cyl(head, 0.16, 0.16, 0.12, "#6c747c", 0.6, 0.4, 32);
		for (const y of [-0.03, 0.01, 0.05]) { const f = this.group(head, 0, y, 0); this.cyl(f, 0.2, 0.2, 0.012, "#7d868e", 0.6, 0.4, 32); }
		// discharge pipe into the receiver
		this.add(this.root, tube([[2.7, 0.59, 0.65], [2.95, 0.74, 0.65], [3.3, 0.9, 0.65], [3.45, 0.76, 0.65]], 0.022), "#b87333", 0, 0, 0, 0.8, 0.35);
		// air receiver (vertical, domed ends) on three feet
		const tank = this.group(this.root, 3.45, 0.1, 0.65);
		const tankCol = "#3a6ea5";
		this.cyl(tank, 0.24, 0.24, 0.8, tankCol, 0.4, 0.4, 40);
		for (const y of [-0.4, 0.4]) this.add(tank, makeSphere(0.24, 32, 16), tankCol, 0, y, 0, 0.4, 0.4);
		for (let i = 0; i < 3; i++) {
			const a = (i / 3) * Math.PI * 2 + Math.PI / 2;
			this.box(tank, 0.05, 0.3, 0.05, dark, Math.cos(a) * 0.17, -0.555, Math.sin(a) * 0.17, 0.3, 0.6);
		}
		const sv = this.group(tank, 0.1, 0.62, 0); // safety valve
		this.cyl(sv, 0.03, 0.03, 0.1, "#c9a227", 0.8, 0.3, 16);
		this.label(tank, labelCanvas(["Druckbehälter", { text: "25 l · PS 11 bar", font: '30px "Segoe UI", Arial' }], { w: 512, h: 160, bg: "#e9ecef", fg: "#222" }), 0.3, 0.094, 0, -0.22, 0.245);
		// pressure gauge on the front: dial, needle, reading
		const gauge = this.group(tank, 0, 0.12, 0.25);
		const rim = this.group(gauge);
		rim.quat = rotX(Math.PI / 2);
		this.cyl(rim, 0.11, 0.11, 0.03, "#d9dde1", 0.9, 0.25, 40);
		this.label(gauge, this.dialCanvas(), 0.2, 0.2, 0, 0, 0.017);
		this.needle = this.group(gauge, 0, 0, 0.022);
		this.box(this.needle, 0.012, 0.085, 0.004, "#d8343b", 0, 0.035, 0, 0, 0.5);
		this.pressureLabel = labelCanvas("0,0 bar", { w: 256, h: 64, bg: "#1b1d20", fg: "#7CFC9A", font: 'bold 40px Consolas, monospace' });
		this.pressureQuad = this.label(tank, this.pressureLabel, 0.16, 0.04, 0, -0.02, 0.247);
	}

	/** Dial of the pressure gauge: 0..10 bar over 270 degrees. */
	private dialCanvas(): HTMLCanvasElement {
		const c = document.createElement("canvas");
		c.width = c.height = 256;
		const g = c.getContext("2d")!;
		g.fillStyle = "#fbfbf8";
		g.beginPath(); g.arc(128, 128, 124, 0, Math.PI * 2); g.fill();
		g.strokeStyle = "#222"; g.fillStyle = "#222"; g.textAlign = "center"; g.textBaseline = "middle"; g.font = 'bold 24px "Segoe UI", Arial';
		for (let b = 0; b <= 10; b++) {
			const a = (-225 + 27 * b) * (Math.PI / 180); // 0 bar lower left, 10 bar lower right
			const [cx, cy] = [Math.cos(a), Math.sin(a)];
			g.lineWidth = b % 2 ? 2 : 4;
			g.beginPath(); g.moveTo(128 + cx * 112, 128 + cy * 112); g.lineTo(128 + cx * (b % 2 ? 98 : 92), 128 + cy * (b % 2 ? 98 : 92)); g.stroke();
			if (b % 2 === 0) g.fillText(String(b), 128 + cx * 72, 128 + cy * 72);
		}
		g.strokeStyle = "#d8343b"; g.lineWidth = 6; // red above the safety valve setting
		g.beginPath(); g.arc(128, 128, 116, (-225 + 270) * (Math.PI / 180) - 0.1, (-225 + 270) * (Math.PI / 180) + 0.02); g.stroke();
		g.font = '20px "Segoe UI", Arial';
		g.fillText("bar", 128, 180);
		return c;
	}

	// ------------------------------------------------------------------ camera
	resize() {
		const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
		this.gl.resize(w, h, Math.min(2, window.devicePixelRatio || 1));
		if (!this.orbit.userMoved) (this.lastFocus === "device" ? this.focusDevice() : this.focusOverview());
	}
	focusDevice() {
		this.lastFocus = "device";
		this.orbit.frame(toWorld([0, 1.03, 0.7]), 1.0, 1.85, toWorld([0.08, 0.1, 1]));
	}
	focusOverview() {
		this.lastFocus = "overview";
		this.orbit.frame(toWorld([1.55, 0.6, 0.3]), 4.6, 2.9, toWorld([0.25, 0.32, 1]));
	}

	press(key: string, down: boolean) {
		this.bop.key(key, down);
		const b = this.buttons.find((x) => x.key === key);
		if (b) b.node.pos = [b.node.pos[0], b.node.pos[1], b.baseZ - (down ? 0.012 : 0)];
	}

	// ------------------------------------------------------------------ frame
	private frame() {
		const now = performance.now();
		const dt = Math.min(0.1, (now - this.last) / 1000);
		this.last = now;
		const disp = this.bop.display();
		const key = JSON.stringify(disp);
		if (key !== this.lcdKey) {
			this.lcdKey = key;
			drawLcd(this.lcdCanvas.getContext("2d")!, this.lcdCanvas.width, this.lcdCanvas.height, disp);
			this.gl.refreshTexture(this.lcd);
		}
		// status LED: red blinking on a fault, yellow on a warning, green steady while running
		const s = this.d.s;
		const blink = Math.floor(now / 300) % 2;
		const led = (c: string, e: Rgb) => { this.gl.setColor(this.led, lin(c)); this.gl.setEmissive(this.led, e); };
		if (s.fault) led("#d8343b", blink ? [0.7, 0.05, 0.05] : [0.1, 0, 0]);
		else if (s.warnings.size) led("#e5a50a", blink ? [0.5, 0.35, 0] : [0.1, 0.07, 0]);
		else if (s.pulses) led("#2f9e55", [0.1, 0.55, 0.2]);
		else led("#2f9e55", blink ? [0.05, 0.3, 0.1] : [0, 0.03, 0]);
		// motor: speed r0022 -> shaft
		const w = (this.d.read("r0022") / 60) * Math.PI * 2;
		this.motorAngle += w * dt * 0.25; // slowed down for the eye
		this.shaft.quat = rotX(this.motorAngle);
		if (this.machine === "compressor") this.animateCompressor(dt);
		else this.animateConveyor(w, dt);
		this.gl.render(this.orbit.camera());
	}

	/** Belt through the gearbox (i = 10, roller r = 6 cm). */
	private animateConveyor(w: number, dt: number) {
		this.beltOffset += (w / 10) * 0.06 * 3 * dt;
		this.gl.setTextureOffset(this.belt, -this.beltOffset / this.beltLen, 0);
		for (const r of this.rollers) r.quat = rotY(-this.beltOffset / 0.06);
		const L = this.beltLen;
		this.boxes.forEach((b, i) => {
			const x = ((((this.beltOffset + i * 0.7) % L) + L) % L) - L / 2 + 0.15;
			b.pos = [Math.min(x, L / 2 - 0.15), b.pos[1], b.pos[2]];
		});
	}

	/** Crank drive on the motor angle; the receiver fills with the speed (10 bar at rated speed P0311) and
	 *  empties through the consumers, the safety valve limits it to 11 bar. Only a picture, no plant model. */
	private animateCompressor(dt: number) {
		const th = this.motorAngle, rc = 0.08, rod = 0.3;
		if (this.flywheel) this.flywheel.quat = rotX(th);
		const pinY = rc * Math.cos(th), pinZ = rc * Math.sin(th);
		const pistonPin = pinY + Math.sqrt(rod * rod - pinZ * pinZ); // the piston pin stays on the cylinder axis
		this.piston.pos = [0, pistonPin + 0.04, 0];
		this.rod.pos = [0, (pinY + pistonPin) / 2, pinZ / 2];
		this.rod.scale = [1, rod, 1];
		this.rod.quat = rotX(Math.atan2(-pinZ, pistonPin - pinY));
		const rated = Math.max(1, this.d.p.P0311 || 1400);
		const n = Math.max(0, this.d.read("r0022"));
		this.pressure = Math.min(11, Math.max(0, this.pressure + (1.2 * (n / rated) - 0.12 * this.pressure) * dt));
		this.needle.quat = rotZ(((135 - 27 * Math.min(10.5, this.pressure)) * Math.PI) / 180);
		const text = `${this.pressure.toFixed(1).replace(".", ",")} bar`;
		if (text !== this.pressureShown) {
			this.pressureShown = text;
			const g = this.pressureLabel.getContext("2d")!;
			g.fillStyle = "#1b1d20"; g.fillRect(0, 0, 256, 64);
			g.fillStyle = "#7CFC9A"; g.textAlign = "center"; g.textBaseline = "middle"; g.font = "bold 40px Consolas, monospace";
			g.fillText(text, 128, 32);
			this.gl.refreshTexture(this.pressureQuad);
		}
	}
}
