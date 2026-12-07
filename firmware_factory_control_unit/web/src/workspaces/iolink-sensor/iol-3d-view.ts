// 3D view of the IO-Link light barrier RL-16 IOL with its reflector at the Factory-in-a-Box's conveyor, and the
// IO-Link master with the cable to port X1 - rendered with the RoArm view's OGL base (../roarm/3d: renderer,
// primitives, factory model). Coordinates as there: metres, Z up, origin = robot base. The teach button and the
// knob are clickable; the view shows the device as the registers report it (state from the poll, LEDs from
// iol-leds.ts), the objects move on with the belt speed between two polls.
import { OglRenderer, type PartHandle } from "../roarm/3d/oglRenderer.ts";
import { Renderer as Overlay2D, type Camera } from "../roarm/3d/renderer.ts";
import { makeBox, makeBoxes, makeFrustum } from "../roarm/3d/primitives.ts";
import { add, clamp, composePose, length, normalize, quatFromAxisAngle, quatLookAt, quatMultiply, rotateVec3, sub, type Pose, type Quat, type Vec3 } from "../roarm/3d/math.ts";
import { FACTORY_BOX_PARTS, FACTORY_MESH_PARTS } from "../roarm/3d/factory-data.ts";
import type { IolState, ObjectKind } from "./iol-device.ts";
import { portLed, sensorLeds } from "./iol-leds.ts";

type Rgb = [number, number, number];
type Mesh = Parameters<OglRenderer["createPart"]>[0];

// Belt geometry (factory-data.ts, part "conveyor": x -0.161..0.391 m, top z 0.416 m); same as the firmware model
const BELT = { x0: -0.15, x1: 0.38, zTop: 0.4165 };
// Beam: sensor mounted on the upstream face of the second hanger (sorting bridge, x 0.313..0.343 m), shortly
// before the parts fall into the chute; same as model.hpp beam_x
const BEAM_X = 0.304;
// Housing (after the "16" size: narrow, high, controls on top)
const SW = 0.016, SH = 0.05, SD = 0.036;
const SENSOR_Y = -0.112;
const REFL_Y = 0.104;
const OPT_DZ = 0.012; // optical axis above the housing centre

interface ObjectLook {
	w: number;
	h: number;
	opaque: boolean;
	color: Rgb;
	metal: number;
	rough: number;
	opacity: number;
}
const LOOK: Record<ObjectKind, ObjectLook> = {
	holz: { w: 0.025, h: 0.025, opaque: true, color: [196, 150, 92], metal: 0, rough: 0.7, opacity: 1 },
	acryl: { w: 0.025, h: 0.025, opaque: false, color: [200, 225, 240], metal: 0, rough: 0.1, opacity: 0.35 },
	folie: { w: 0.04, h: 0.02, opaque: false, color: [235, 240, 245], metal: 0, rough: 0.2, opacity: 0.3 },
	metall: { w: 0.025, h: 0.025, opaque: true, color: [200, 204, 210], metal: 1, rough: 0.18, opacity: 1 },
	flach: { w: 0.03, h: 0.008, opaque: true, color: [210, 70, 60], metal: 0, rough: 0.5, opacity: 1 },
};

const Q0: Quat = [0, 0, 0, 1];
const qx = (a: number) => quatFromAxisAngle([1, 0, 0], a);
const qz = (a: number) => quatFromAxisAngle([0, 0, 1], a);

function quatFromTo(a: Vec3, b: Vec3): Quat {
	const an = normalize(a), bn = normalize(b);
	const d = an[0] * bn[0] + an[1] * bn[1] + an[2] * bn[2];
	if (d < -0.9999) return quatFromAxisAngle(Math.abs(an[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0], Math.PI);
	const c: Vec3 = [an[1] * bn[2] - an[2] * bn[1], an[2] * bn[0] - an[0] * bn[2], an[0] * bn[1] - an[1] * bn[0]];
	const l = Math.hypot(c[0], c[1], c[2], 1 + d);
	return [c[0] / l, c[1] / l, c[2] / l, (1 + d) / l];
}
/** A cylinder along local Z (0..len), turned from Z onto `dir`. */
function cylinderAlong(dir: Vec3, r: number, len: number, seg = 20): { mesh: Mesh; quat: Quat } {
	return { mesh: makeFrustum(seg, r, 0, r, len, true), quat: quatFromTo([0, 0, 1], dir) };
}
function canvasLabel(w: number, h: number, draw: (g: CanvasRenderingContext2D, w: number, h: number) => void): HTMLCanvasElement {
	const c = document.createElement("canvas");
	c.width = w;
	c.height = h;
	const g = c.getContext("2d");
	if (g) draw(g, w, h);
	return c;
}

export type Focus = "sensor" | "band" | "master" | "all";
export interface Iol3DCallbacks {
	/** the knob was clicked: next position */
	onKnob?: () => void;
	/** the teach button went down / up */
	onButton?: (down: boolean) => void;
}
export interface Iol3DHandles {
	/** the newest state of the device (from the poll); `sampledAt`: when the firmware read it (performance.now(),
	 *  default now) */
	update(state: IolState | null, sampledAt?: number): void;
	focus(which: Focus): void;
	/** how long the teach button has been held here (ms, 0: not pressed) */
	buttonHeldMs(): number;
	/** keyboard: the teach button (T) */
	pressButton(down: boolean): void;
	setVisible(visible: boolean): void;
	dispose(): void;
}

export function createIol3DView(container: HTMLElement, cb: Iol3DCallbacks = {}): Iol3DHandles {
	container.style.position = "relative";
	const glCanvas = document.createElement("canvas");
	const ovCanvas = document.createElement("canvas");
	for (const c of [glCanvas, ovCanvas]) Object.assign(c.style, { position: "absolute", inset: "0", width: "100%", height: "100%", display: "block" });
	ovCanvas.style.pointerEvents = "none";
	glCanvas.style.touchAction = "none";
	container.append(glCanvas, ovCanvas);
	const gl = new OglRenderer(glCanvas);
	const ov = new Overlay2D(ovCanvas);

	let state: IolState | null = null;
	let stateAt = performance.now();
	let visible = true;
	let hover: "button" | "knob" | null = null;
	let pressedSince: number | null = null;
	const orbit = { center: [0.13, -0.05, 0.42] as Vec3, yaw: -1.25, pitch: 0.42, dist: 0.42 };
	const masterPos: Vec3 = [0.3, -0.15, 0.035];

	const part = (mesh: Mesh, color: Rgb, opts: { opacity?: number; metallic?: number; roughness?: number; pose?: Pose } = {}): PartHandle => {
		const h = gl.createPart(mesh, color, opts.opacity ?? 1, { metallic: opts.metallic ?? 0, roughness: opts.roughness ?? 0.5 });
		if (opts.pose) gl.setPose(h, opts.pose);
		return h;
	};
	const beamH = () => (state?.scene.beamH ?? 15) / 1000;
	const sensorPose = (local: Pose): Pose => composePose({ pos: [BEAM_X, SENSOR_Y, BELT.zTop + beamH() - OPT_DZ], quat: Q0 }, local);

	// ---- scene
	part(makeBox(2.2, 1.6, 0.004), [205, 209, 214], { pose: { pos: [0.07, 0, -0.052], quat: Q0 }, roughness: 0.95 });
	for (const p of FACTORY_BOX_PARTS) part(makeBoxes(p.boxes), p.color, { ...p.material, pose: { pos: [0, 0, 0], quat: Q0 } });
	for (const p of FACTORY_MESH_PARTS) part(p.mesh, p.color, { ...p.material, pose: { pos: [0, 0, 0], quat: Q0 } });
	const stripes = Array.from({ length: 12 }, () => part(makeBox(0.004, 0.09, 0.0006), [70, 74, 80], { roughness: 0.9 }));

	// ---- sensor
	const sensorParts: { h: PartHandle; local: Pose }[] = [];
	const S = (mesh: Mesh, color: Rgb, local: Pose, opts: { metallic?: number; roughness?: number } = {}) => {
		const h = part(mesh, color, opts);
		sensorParts.push({ h, local });
		return h;
	};
	const body: Rgb = [52, 56, 62], dark: Rgb = [20, 22, 26], steel: Rgb = [175, 178, 182], sheet: Rgb = [150, 155, 160];
	S(makeBox(SW, SD, SH), body, { pos: [0, 0, 0], quat: Q0 }, { roughness: 0.55 });
	S(makeBox(SW * 0.82, 0.002, SH * 0.42), dark, { pos: [0, SD / 2 + 0.001, OPT_DZ], quat: Q0 }, { roughness: 0.1, metallic: 0.2 });
	const lens = cylinderAlong([0, 1, 0], 0.0045, 0.0015);
	S(lens.mesh, [30, 34, 44], { pos: [0, SD / 2 + 0.002, OPT_DZ], quat: lens.quat }, { roughness: 0.05, metallic: 0.3 });
	const emitter = S(makeFrustum(12, 0.0015, 0, 0.0015, 0.0004, true), [90, 0, 0], { pos: [0, SD / 2 + 0.0035, OPT_DZ], quat: lens.quat });
	for (const z of [-0.012, 0.004]) {
		const c = cylinderAlong([1, 0, 0], 0.0021, SW + 0.0004);
		S(c.mesh, [15, 15, 15], { pos: [-SW / 2 - 0.0002, -0.006, z], quat: c.quat });
	}
	S(makeFrustum(16, 0.006, 0, 0.006, 0.012, true), steel, { pos: [0, -0.006, -SH / 2 - 0.012], quat: Q0 }, { metallic: 0.9, roughness: 0.3 });
	S(makeFrustum(6, 0.0075, 0, 0.0075, 0.006, true), steel, { pos: [0, -0.006, -SH / 2 - 0.006], quat: Q0 }, { metallic: 0.9, roughness: 0.3 });
	S(makeBox(0.026, 0.002, 0.04), sheet, { pos: [0, -SD / 2 - 0.001, -0.004], quat: Q0 }, { metallic: 0.8, roughness: 0.4 });
	S(makeBox(0.026, 0.02, 0.002), sheet, { pos: [0, -SD / 2 + 0.026, -0.025], quat: Q0 }, { metallic: 0.8, roughness: 0.4 });
	const top = SH / 2;
	S(makeBox(SW * 0.9, SD * 0.92, 0.0008), [32, 34, 38], { pos: [0, 0, top + 0.0004], quat: Q0 });
	const blue = Array.from({ length: 5 }, (_, i) => S(makeBox(0.0035, 0.0022, 0.0012), [20, 30, 70], { pos: [-0.003, SD / 2 - 0.004 - i * 0.003, top + 0.0012], quat: Q0 }));
	const ledY = S(makeFrustum(12, 0.0014, 0, 0.0014, 0.0012, true), [80, 60, 10], { pos: [0.004, SD / 2 - 0.005, top + 0.0004], quat: Q0 });
	const ledG = S(makeFrustum(12, 0.0014, 0, 0.0014, 0.0012, true), [10, 50, 20], { pos: [0.004, SD / 2 - 0.01, top + 0.0004], quat: Q0 });
	const btnLocal: Pose = { pos: [0, -0.002, top + 0.0008], quat: Q0 };
	const btn = S(makeFrustum(20, 0.0036, 0, 0.0033, 0.0022, true), [40, 120, 210], btnLocal, { roughness: 0.4 });
	const knobLocal: Pose = { pos: [0, -0.012, top + 0.0008], quat: Q0 };
	const knob = S(makeFrustum(20, 0.0042, 0, 0.0042, 0.003, true), [210, 212, 215], knobLocal, { roughness: 0.5 });
	const knobMark = S(makeBox(0.0008, 0.0034, 0.0006), [20, 20, 20], { pos: [0, -0.012, top + 0.0041], quat: Q0 });
	const topLabel = gl.createTexturedQuad(canvasLabel(256, 512, (g) => {
		g.fillStyle = "#e8ecef";
		g.textAlign = "center";
		g.textBaseline = "middle";
		g.font = "bold 30px Arial";
		g.fillText("TEACH", 70, 300);
		g.font = "bold 26px Arial";
		g.fillText("L", 196, 380);
		g.fillText("D", 196, 432);
		g.fillText("M", 196, 484);
		g.font = "22px Arial";
		g.fillText("Q", 200, 60);
		g.fillText("PWR", 200, 120);
		g.fillStyle = "#7fb0ff";
		g.font = "bold 20px Arial";
		g.fillText("PILOT", 46, 120);
	}), SW * 0.9, SD * 0.92, true);
	sensorParts.push({ h: topLabel, local: { pos: [0, 0, top + 0.00085], quat: Q0 } });
	const typeCanvas = canvasLabel(256, 512, (g, w) => {
		g.fillStyle = "#d9dde1";
		g.fillRect(0, 0, w, 512);
		g.fillStyle = "#222";
		g.textAlign = "center";
		g.font = "bold 40px Arial";
		g.fillText("RL-16 IOL", w / 2, 70);
		g.font = "24px Arial";
		["Reflexions-", "Lichtschranke", "IO-Link 1.1 COM2", "10–30 V DC", "IP67", "Lehrmodell"].forEach((t, i) => g.fillText(t, w / 2, 140 + i * 48));
	});
	const typeLabel = gl.createTexturedQuad(typeCanvas, SD * 0.7, SH * 0.7, true);
	sensorParts.push({ h: typeLabel, local: { pos: [-SW / 2 - 0.0003, 0, -0.002], quat: quatMultiply(qz(-Math.PI / 2), qx(Math.PI / 2)) } });
	let typeSerial = -1;

	// ---- reflector
	const reflParts: { h: PartHandle; local: Pose }[] = [];
	const refl = cylinderAlong([0, -1, 0], 0.017, 0.006, 6);
	reflParts.push({ h: part(refl.mesh, [190, 25, 25], { roughness: 0.25, metallic: 0.1 }), local: { pos: [0, 0.006, 0], quat: refl.quat } });
	reflParts.push({ h: part(makeBox(0.036, 0.002, 0.05), sheet, { metallic: 0.8, roughness: 0.4 }), local: { pos: [0, 0.007, -0.008], quat: Q0 } });

	// ---- IO-Link master (IP67 field module, 4 M12 ports) at the frame
	const M = (mesh: Mesh, color: Rgb, p: Vec3, opts: { metallic?: number; roughness?: number; quat?: Quat } = {}) =>
		part(mesh, color, { ...opts, pose: { pos: add(masterPos, p), quat: opts.quat ?? Q0 } });
	M(makeBox(0.06, 0.03, 0.2), [40, 44, 50], [0, 0, 0.1], { roughness: 0.5 });
	M(makeBox(0.056, 0.002, 0.196), [60, 66, 74], [0, -0.016, 0.1], { roughness: 0.4 });
	const portLeds: PartHandle[] = [];
	for (let i = 0; i < 4; i++) {
		const zc = 0.17 - i * 0.04;
		const cyl = cylinderAlong([0, -1, 0], 0.007, 0.012);
		M(cyl.mesh, steel, [0.008, -0.016, zc], { metallic: 0.9, roughness: 0.3, quat: cyl.quat });
		portLeds.push(M(makeBox(0.004, 0.002, 0.004), [30, 30, 30], [-0.018, -0.0175, zc + 0.006]));
	}
	const masterLeds = [M(makeBox(0.004, 0.002, 0.004), [30, 30, 30], [-0.018, -0.0175, 0.012]), M(makeBox(0.004, 0.002, 0.004), [30, 30, 30], [-0.008, -0.0175, 0.012])];
	const masterLabel = gl.createTexturedQuad(canvasLabel(256, 1024, (g) => {
		g.fillStyle = "#e8ecef";
		g.textAlign = "center";
		g.font = "bold 34px Arial";
		g.fillText("IOL-M4", 128, 60);
		g.font = "24px Arial";
		g.fillText("IO-Link-Master", 128, 100);
		g.fillText("(Simulation)", 128, 130);
		g.font = "bold 28px Arial";
		for (let i = 0; i < 4; i++) g.fillText("X" + (i + 1), 210, 190 + i * 205);
		g.font = "22px Arial";
		g.fillText("US  UA", 60, 980);
	}), 0.056, 0.196, true);
	gl.setPose(masterLabel, { pos: add(masterPos, [0, -0.0172, 0.1]), quat: qx(Math.PI / 2) });

	// ---- cable from the sensor's M12 plug to port X1 (Catmull-Rom through a few points, short cylinders)
	{
		const s = sensorPose({ pos: [0, -0.006, -SH / 2 - 0.012], quat: Q0 }).pos;
		const m = add(masterPos, [0.008, -0.028, 0.17]);
		const pts: Vec3[] = [s, add(s, [0, 0, -0.03]), add(s, [0, -0.01, -0.12]), [s[0] + 0.05, -0.16, 0.25], [m[0], m[1] - 0.02, m[2] + 0.02], m];
		const curve: Vec3[] = [];
		for (let i = 0; i < pts.length - 1; i++) {
			const p0 = pts[Math.max(0, i - 1)], p1 = pts[i], p2 = pts[i + 1], p3 = pts[Math.min(pts.length - 1, i + 2)];
			for (let k = 0; k < 8; k++) {
				const t = k / 8, t2 = t * t, t3 = t2 * t;
				const c = (j: number) => 0.5 * (2 * p1[j] + (-p0[j] + p2[j]) * t + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t2 + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t3);
				curve.push([c(0), c(1), c(2)]);
			}
		}
		curve.push(pts[pts.length - 1]);
		for (let i = 0; i < curve.length - 1; i++) {
			const d = sub(curve[i + 1], curve[i]);
			const len = length(d);
			if (len < 1e-5) continue;
			part(makeFrustum(10, 0.0028, 0, 0.0028, len * 1.05, false), [60, 62, 66], { roughness: 0.6, pose: { pos: curve[i], quat: quatFromTo([0, 0, 1], d) } });
		}
	}

	// ---- beam, objects, hand
	const beam = part(makeFrustum(14, 0.0022, 0, 0.0022, 1, false), [255, 40, 30], { opacity: 0.5 });
	const beamQuat = quatFromTo([0, 0, 1], [0, 1, 0]);
	const pools = {} as Record<ObjectKind, PartHandle[]>;
	for (const [k, look] of Object.entries(LOOK) as [ObjectKind, ObjectLook][]) {
		const mesh = makeBox(look.w, 0.022, look.h);
		pools[k] = Array.from({ length: 5 }, () => {
			const h = part(mesh, look.color, { opacity: look.opacity, metallic: look.metal, roughness: look.rough });
			gl.setVisible(h, false);
			return h;
		});
	}
	const hand = part(makeBox(0.012, 0.03, 0.06), [235, 190, 160], { roughness: 0.8 });
	gl.setVisible(hand, false);

	// ---- camera, input
	const camera = (): Camera => {
		const cp = Math.cos(orbit.pitch);
		const eye = add(orbit.center, [Math.cos(orbit.yaw) * cp * orbit.dist, Math.sin(orbit.yaw) * cp * orbit.dist, Math.sin(orbit.pitch) * orbit.dist]);
		return { pose: { pos: eye, quat: quatLookAt(eye, orbit.center, [0, 0, 1]) }, fovY: (40 * Math.PI) / 180 };
	};
	const focus = (which: Focus) => {
		const bz = BELT.zTop;
		if (which === "sensor") Object.assign(orbit, { center: [BEAM_X, SENSOR_Y + 0.035, bz + 0.01], yaw: -2.0, pitch: 0.42, dist: 0.24 });
		else if (which === "band") Object.assign(orbit, { center: [0.2, -0.03, bz + 0.005], yaw: -1.35, pitch: 0.5, dist: 0.5 });
		else if (which === "master") Object.assign(orbit, { center: [masterPos[0], masterPos[1], masterPos[2] + 0.1], yaw: -1.6, pitch: 0.35, dist: 0.32 });
		else Object.assign(orbit, { center: [0.07, 0, 0.27], yaw: -1.15, pitch: 0.38, dist: 1.25 });
	};
	const resize = () => {
		const w = container.clientWidth || 1, h = container.clientHeight || 1;
		const dpr = Math.min(2, window.devicePixelRatio || 1);
		gl.resize(w, h, dpr);
		ov.resize(w, h, dpr);
	};
	const hitTest = (e: PointerEvent): "button" | "knob" | null => {
		const r = glCanvas.getBoundingClientRect();
		const x = e.clientX - r.left, y = e.clientY - r.top;
		const cam = camera();
		let best: { name: "button" | "knob"; d: number } | null = null;
		for (const [name, local] of [["button", btnLocal], ["knob", knobLocal]] as const) {
			const s = ov.project(cam, sensorPose(local).pos);
			if (!s) continue;
			const scale = ov.height / 2 / Math.tan(cam.fovY / 2) / s[2];
			const rad = Math.max(10, 0.0045 * scale);
			const d = Math.hypot(s[0] - x, s[1] - y);
			if (d < rad && (!best || d < best.d)) best = { name, d };
		}
		return best?.name ?? null;
	};
	const press = (down: boolean) => {
		if (down === (pressedSince !== null)) return;
		pressedSince = down ? performance.now() : null;
		cb.onButton?.(down);
	};
	let drag: { x: number; y: number; mode: "orbit" | "pan" } | null = null;
	glCanvas.addEventListener("contextmenu", (e) => e.preventDefault());
	glCanvas.addEventListener("pointerdown", (e) => {
		const hit = e.button === 0 ? hitTest(e) : null;
		if (hit === "button") {
			press(true);
			glCanvas.setPointerCapture(e.pointerId);
			return;
		}
		if (hit === "knob") {
			cb.onKnob?.();
			return;
		}
		drag = { x: e.clientX, y: e.clientY, mode: e.button === 2 || e.shiftKey ? "pan" : "orbit" };
		glCanvas.setPointerCapture(e.pointerId);
	});
	glCanvas.addEventListener("pointerup", () => {
		press(false);
		drag = null;
	});
	glCanvas.addEventListener("pointermove", (e) => {
		if (drag) {
			const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
			drag.x = e.clientX;
			drag.y = e.clientY;
			if (drag.mode === "orbit") {
				orbit.yaw -= dx * 0.008;
				orbit.pitch = clamp(orbit.pitch + dy * 0.008, -1.5, 1.5);
			} else {
				const cam = camera();
				const wpp = (2 * orbit.dist * Math.tan(cam.fovY / 2)) / ov.height;
				const right = rotateVec3(cam.pose.quat, [1, 0, 0]), up = rotateVec3(cam.pose.quat, [0, 1, 0]);
				orbit.center = add(orbit.center, add([-right[0] * dx * wpp, -right[1] * dx * wpp, -right[2] * dx * wpp], [up[0] * dy * wpp, up[1] * dy * wpp, up[2] * dy * wpp]));
			}
			return;
		}
		hover = hitTest(e);
		glCanvas.style.cursor = hover ? "pointer" : "grab";
	});
	glCanvas.addEventListener("wheel", (e) => {
		e.preventDefault();
		orbit.dist = clamp(orbit.dist * (1 + e.deltaY * 0.001), 0.06, 3);
	}, { passive: false });

	// ---- frame
	const glow = (h: PartHandle, lit: boolean, rgb: Rgb, emissive: Rgb) => {
		gl.setEmissive(h, lit ? emissive : [0, 0, 0]);
		gl.setColor(h, lit ? rgb : [rgb[0] * 0.25, rgb[1] * 0.25, rgb[2] * 0.25]);
	};
	const heldMs = () => (pressedSince === null ? 0 : performance.now() - pressedSince);
	// ---- objects on the belt as the view shows them: the firmware reports the 4 nearest to the beam (mm, at
	//      the time of the poll); the view integrates the belt speed itself and blends each report in
	interface Track { kind: ObjectKind; x: number; err: number }
	const TRACK_BLEND_S = 0.4;   // a deviation is worked off over this time (no jumps)
	const TRACK_MATCH_M = 0.03;  // a report this close to a track of the same kind is that track
	const TRACK_SNAP_M = 0.06;   // farther off: jump (scene changed, objects removed)
	let tracks: Track[] = [];
	let trackedState: IolState | null = null;
	const syncTracks = (s: IolState | null, now: number) => {
		trackedState = s;
		const speed = (s?.beltSpeed ?? 0) / 1000;
		const age = Math.min(0.5, (now - stateAt) / 1000);  // the report is this old: move it on
		const reports = (s?.objects ?? []).filter((o) => !o.held).map((o) => ({ kind: o.kind, x: BEAM_X + o.x / 1000 + speed * age }));
		const free = new Set(tracks);
		const next: Track[] = [];
		for (const r of reports) {
			let best: Track | null = null;
			for (const t of free) if (t.kind === r.kind && Math.abs(t.x + t.err - r.x) < (best ? Math.abs(best.x + best.err - r.x) : TRACK_SNAP_M)) best = t;
			if (best) {
				free.delete(best);
				const d = r.x - best.x;
				if (Math.abs(d) < TRACK_MATCH_M) best.err = d;
				else { best.x = r.x; best.err = 0; }
				next.push(best);
			} else next.push({ kind: r.kind, x: r.x, err: 0 });
		}
		// tracks without a report: outside the reported window (only the nearest 4 are reported) they move on
		// until the belt end; inside it they are gone (removed, scene cleared)
		const xs = reports.map((r) => Math.abs(r.x - BEAM_X));
		const window = reports.length >= 4 ? Math.max(...xs) : -1;
		for (const t of free) if (window >= 0 && Math.abs(t.x - BEAM_X) > window + 0.005) next.push(t);
		tracks = next;
	};
	let beltPos = 0;
	let lastFrame = performance.now();
	const frame = () => {
		const now = performance.now();
		const dt = Math.min(0.1, (now - lastFrame) / 1000);
		lastFrame = now;
		const s = state;
		const leds = sensorLeds(s, now, heldMs());
		const knobPos = s?.knob ?? 2;
		for (const sp of sensorParts) {
			let local = sp.local;
			if (sp.h === btn && pressedSince !== null) local = { pos: add(local.pos, [0, 0, -0.0008]), quat: local.quat };
			if (sp.h === knob || sp.h === knobMark) {
				const ang = [-0.7, 0, 0.7][knobPos] ?? 0;
				const rel = sp.h === knobMark ? rotateVec3(qz(ang), [0, -0.0017, 0]) : ([0, 0, 0] as Vec3);
				const p = add(knobLocal.pos, rel);
				local = { pos: [p[0], p[1], sp.h === knobMark ? sp.local.pos[2] : p[2]], quat: qz(ang) };
			}
			gl.setPose(sp.h, sensorPose(local));
		}
		blue.forEach((h, i) => glow(h, leds.blue[i], [60, 120, 255], [0.3, 0.6, 2.2]));
		glow(ledY, leds.yellow, [255, 200, 30], [2.2, 1.5, 0.1]);
		glow(ledG, leds.green, [40, 220, 80], [0.2, 1.8, 0.4]);
		const powered = !!s && s.port.state !== "nodevice" && s.port.state !== "off";
		const lit = powered && !!s && !s.p.senderOff;
		glow(emitter, lit, [255, 40, 30], [2.5, 0.1, 0.05]);
		const rz = BELT.zTop + beamH();
		for (const rp of reflParts) gl.setPose(rp.h, { pos: add([BEAM_X, REFL_Y, rz], rp.local.pos), quat: rp.local.quat });

		// objects: the view moves them itself with the belt speed every frame (smooth, same speed as the belt
		// stripes); each new poll only corrects them gently (tracks)
		const speed = (s?.beltSpeed ?? 0) / 1000;
		if (s !== trackedState) syncTracks(s, now);
		const used: Partial<Record<ObjectKind, number>> = {};
		const y0 = SENSOR_Y + SD / 2 + 0.002;
		let y1 = REFL_Y;
		const show = (kind: ObjectKind, pos: Vec3) => {
			const i = used[kind] ?? 0;
			used[kind] = i + 1;
			const h = pools[kind][i];
			if (!h) return;
			gl.setVisible(h, true);
			gl.setPose(h, { pos, quat: Q0 });
		};
		let held: ObjectKind | null = null;
		for (const o of s?.objects ?? []) {
			if (!o.held) continue;
			const look = LOOK[o.kind];
			held = o.kind;
			show(o.kind, [BEAM_X, 0, BELT.zTop + look.h / 2 + 0.001]);
			if (look.opaque && look.h * 1000 > (s?.scene.beamH ?? 15) - 4) y1 = Math.min(y1, -0.011);
		}
		const blend = Math.min(1, dt / TRACK_BLEND_S);
		tracks = tracks.filter((t) => {
			const fix = t.err * blend;
			t.err -= fix;
			t.x += speed * dt + fix;
			return t.x - LOOK[t.kind].w / 2 <= BELT.x1;
		});
		for (const t of tracks) {
			const look = LOOK[t.kind];
			show(t.kind, [t.x, 0, BELT.zTop + look.h / 2]);
			if (look.opaque && Math.abs(t.x - BEAM_X) < look.w / 2 && look.h * 1000 > (s?.scene.beamH ?? 15) - 4) y1 = Math.min(y1, -0.011);
		}
		for (const [k, pool] of Object.entries(pools) as [ObjectKind, PartHandle[]][]) for (let i = used[k] ?? 0; i < pool.length; i++) gl.setVisible(pool[i], false);
		gl.setVisible(hand, held !== null);
		if (held) gl.setPose(hand, { pos: [BEAM_X, 0.02, BELT.zTop + LOOK[held].h + 0.03], quat: Q0 });
		gl.setVisible(beam, lit);
		if (lit && s) {
			gl.setPose(beam, { pos: [BEAM_X, y0, rz], quat: beamQuat });
			gl.setScale(beam, 1, 1, Math.max(0.001, y1 - y0));
			gl.setOpacity(beam, 0.15 + 0.45 * Math.min(1, s.level / 12000));
			gl.setEmissive(beam, [1.6, 0.05, 0.02]);
		}
		beltPos += speed * dt;
		const L = BELT.x1 - BELT.x0, step = L / stripes.length;
		stripes.forEach((h, i) => gl.setPose(h, { pos: [BELT.x0 + ((((i * step + beltPos) % L) + L) % L), 0, BELT.zTop + 0.0002], quat: Q0 }));

		const pled = portLed(s);
		const slow = Math.floor(now / 500) % 2 === 0;
		portLeds.forEach((h, i) => {
			if (i > 0 || pled === "off") glow(h, false, [40, 220, 80], [0, 0, 0]);
			else if (pled === "green-blink" || pled === "green") glow(h, pled === "green" || slow, [40, 220, 80], [0.2, 1.8, 0.4]);
			else if (pled === "yellow") glow(h, true, [255, 200, 30], [2.2, 1.5, 0.1]);
			else glow(h, true, [230, 40, 40], [2.2, 0.1, 0.1]);
		});
		masterLeds.forEach((h) => glow(h, true, [40, 220, 80], [0.2, 1.8, 0.4]));
		if (s && s.serial !== typeSerial) {
			typeSerial = s.serial;
			const g = typeCanvas.getContext("2d");
			if (g) {
				g.fillStyle = "#d9dde1";
				g.fillRect(0, 440, 256, 60);
				g.fillStyle = "#222";
				g.font = "20px Arial";
				g.textAlign = "center";
				g.fillText("S/N …" + String(s.serial).padStart(4, "0"), 128, 470);
				gl.refreshTexture(typeLabel);
			}
		}
		gl.render(camera());
		drawOverlay();
	};
	const drawOverlay = () => {
		const g = ov.ctx;
		ov.clear();
		const which = pressedSince !== null ? "button" : hover;
		if (!which) return;
		const p = ov.project(camera(), sensorPose(which === "button" ? btnLocal : knobLocal).pos);
		if (!p) return;
		let text = which === "button" ? "Teach-Taste: 1–3 s halten = Teach-in" : "Drehschalter: L / D / M (Klick = weiter)";
		if (pressedSince !== null) {
			const ms = heldMs();
			text = `${(ms / 1000).toFixed(1).replace(".", ",")} s ${ms < 1000 ? "– weiter halten" : ms <= 3000 ? "– jetzt loslassen = Teach" : "– zu lang, Abbruch"}`;
		}
		g.font = '13px "Segoe UI", Arial';
		const w = g.measureText(text).width + 14;
		g.fillStyle = "rgba(29,35,41,.88)";
		g.fillRect(p[0] + 14, p[1] - 30, w, 22);
		g.fillStyle = "#fff";
		g.fillText(text, p[0] + 21, p[1] - 14);
	};

	const resizeObserver = new ResizeObserver(() => resize());
	resizeObserver.observe(container);
	resize();
	focus("sensor");
	let disposed = false;
	const loop = () => {
		if (disposed) return;
		requestAnimationFrame(loop);
		if (visible) frame();
	};
	loop();

	return {
		update(next, sampledAt) {
			state = next;
			stateAt = Math.min(performance.now(), sampledAt ?? performance.now());
		},
		focus,
		buttonHeldMs: heldMs,
		pressButton: press,
		setVisible(v) {
			visible = v;
			if (v) resize();
		},
		dispose() {
			disposed = true;
			resizeObserver.disconnect();
			glCanvas.remove();
			ovCanvas.remove();
		},
	};
}
