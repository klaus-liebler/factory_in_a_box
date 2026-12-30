// @vitest-environment happy-dom
// The HMI components against the simulator: values shown, operating elements writing to the PLC, the
// runtime's alarm acknowledgement pulse, the editor's palette and keys.
import { describe, expect, it } from "vitest";
import { Simulator } from "../ide/simulator.ts";
import { build, type Project } from "../ide/project.ts";
import { readFileSync } from "node:fs";
import { HMI_KINDS, newElement, type HmiElement, type HmiPage } from "./hmi.ts";
import type { HmiView } from "./hmi-view.ts";
import type { HmiEditor } from "./hmi-editor.ts";
import "./hmi-view.ts";
import "./hmi-editor.ts";

const project: Project = {
	format: 1, name: "T",
	objects: [
		{ id: "g", name: "GVL", kind: "GVL", lang: "ST", decl: "VAR_GLOBAL\n    Btn : BOOL;\n    Sw : BOOL;\n    Sp : INT := 10;\n    Ack : BOOL;\n    Acks : INT;\n    Temp : REAL := 21.5;\nEND_VAR", body: "" },
		{ id: "p", name: "PLC_PRG", kind: "PRG", lang: "ST", decl: "PROGRAM PLC_PRG\nVAR\n    Edge : R_TRIG;\nEND_VAR", body: "Edge(CLK := Ack);\nIF Edge.Q THEN Acks := Acks + 1; END_IF;\n" },
	],
	tasks: [{ name: "MainTask", intervalCycles: 1, programs: ["PLC_PRG"] }],
};

async function setup(elements: HmiElement[]) {
	const sim = new Simulator();
	expect(sim.download(build(project).result)).toBe(true);
	sim.singleCycle();
	const page: HmiPage = { id: "p1", name: "P", width: 800, height: 600, elements };
	const v = document.createElement("hmi-view") as HmiView;
	v.page = page;
	v.device = sim;
	v.mode = "run";
	document.body.appendChild(v);
	await v.updateComplete;
	const rerender = async () => {
		v.tick++;
		await v.updateComplete;
	};
	return { sim, v, rerender };
}

const el = (kind: HmiElement["kind"], over: Partial<HmiElement>): HmiElement => ({ ...newElement(kind, 0, 0), ...over });

describe("hmi-view in run mode", () => {
	it("shows values: digital display, LED, switch state", async () => {
		const { v, sim, rerender } = await setup([el("digital", { id: "d", var: "Temp", decimals: 2, unit: "°C" }), el("led", { id: "l", var: "Sw", color: "green" })]);
		expect(v.querySelector(".hmi-digits")?.textContent).toBe("21.50");
		expect(v.querySelector(".hmi-led-body")?.getAttribute("fill")).toBe("#123a1d");
		sim.write("Sw", true);
		await rerender();
		expect(v.querySelector(".hmi-led-body")?.getAttribute("fill")).toBe("#30d158");
		v.remove();
	});
	it("a button writes TRUE while pressed and FALSE on release; inverted the other way round", async () => {
		const { v, sim } = await setup([el("button", { id: "b", var: "Btn" })]);
		const press = v.querySelector(".hmi-press")!;
		press.dispatchEvent(new PointerEvent("pointerdown", { bubbles: true, pointerId: 1 }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Btn").value).toBe(true);
		press.dispatchEvent(new PointerEvent("pointerup", { bubbles: true, pointerId: 1 }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Btn").value).toBe(false);
		v.remove();
	});
	it("a switch toggles on a click; read-only elements do not write", async () => {
		const { v, sim, rerender } = await setup([el("switch", { id: "s", var: "Sw" }), el("switch", { id: "r", var: "Btn", readonly: true, x: 300 })]);
		const [sw, ro] = [...v.querySelectorAll(".hmi-switch g")];
		(sw as SVGGElement).dispatchEvent(new MouseEvent("click", { bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Sw").value).toBe(true);
		await rerender();
		(sw as SVGGElement).dispatchEvent(new MouseEvent("click", { bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Sw").value).toBe(false);
		(ro as SVGGElement).dispatchEvent(new MouseEvent("click", { bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Btn").value).toBe(false);
		v.remove();
	});
	it("a knob steps with the arrow keys within its range and the variable's type", async () => {
		const { v, sim } = await setup([el("knob", { id: "k", var: "Sp", min: 0, max: 12, step: 1 })]);
		const g = v.querySelector(".hmi-knob g[tabindex]")!;
		for (let i = 0; i < 5; i++) g.dispatchEvent(new KeyboardEvent("keydown", { key: "ArrowUp", bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Sp").value).toBe(12);
		g.dispatchEvent(new KeyboardEvent("keydown", { key: "PageDown", bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(sim.read("Sp").value).toBe(2);
		v.remove();
	});
	it("an element bound to an unknown variable is marked and writes nothing", async () => {
		const notices: string[] = [];
		const { v } = await setup([el("switch", { id: "s", var: "NoSuchVar" })]);
		v.addEventListener("notice", (e) => notices.push((e as CustomEvent<string>).detail));
		expect(v.querySelector(".hmi-missing")).not.toBeNull();
		v.querySelector(".hmi-switch g")!.dispatchEvent(new MouseEvent("click", { bubbles: true }));
		await new Promise((r) => setTimeout(r));
		expect(notices[0]).toMatch(/NoSuchVar/);
		v.remove();
	});
});

describe("process symbols", () => {
	it("a vessel's liquid follows the level; limits colour it", async () => {
		const { v, sim, rerender } = await setup([el("vessel", { id: "b", label: "B1", var: "Temp", h: 108, warn: 50, alarm: 90, decimals: 1 })]);
		const y = () => Number(/translateY\(([\d.]+)px\)/.exec(v.querySelector(".sym-level")!.getAttribute("style")!)![1]);
		expect(v.querySelector(".sym-value")?.textContent).toBe("21.5 %");
		expect(y()).toBeCloseTo(4 + 100 * (1 - 0.215));
		sim.write("Temp", 95);
		await rerender();
		expect(y()).toBeCloseTo(4 + 100 * 0.05);
		expect(v.querySelector(".sym-body")?.classList.contains("alarm")).toBe(true);
		v.remove();
	});
	it("pump, pipe and valve: off, running, fault; a decayed flow is off", async () => {
		const { v, sim, rerender } = await setup([el("pump", { id: "p", var: "Btn", faultVar: "Sw" }), el("pipe", { id: "r", var: "Temp" }), el("valve", { id: "v", var: "Sp", variant: "control" })]);
		const cls = (s: string) => [...v.querySelector(s)!.classList];
		expect(cls(".hmi-pump .sym-ring")).toContain("off");
		expect(v.querySelector(".hmi-pipe .sym-stream")?.getAttribute("opacity")).toBe("1");
		expect(v.querySelector(".hmi-valve .sym-sub")?.textContent).toBe("10 %");
		sim.write("Btn", true);
		sim.write("Temp", 0.01);
		await rerender();
		expect(cls(".hmi-pump .sym-ring")).toContain("on");
		expect(cls(".hmi-pump .sym-glint")).toContain("sym-turn");
		expect(v.querySelector(".hmi-pipe .sym-stream")?.getAttribute("opacity")).toBe("0");
		sim.write("Sw", true);
		await rerender();
		expect(cls(".hmi-pump .sym-ring")).toContain("fault");
		expect(cls(".hmi-pump .sym-glint")).not.toContain("sym-turn");
		v.remove();
	});
	it("an unknown variable in a second binding is marked too", async () => {
		const { v } = await setup([el("reactor", { id: "r", var: "Temp", runVar: "NoSuchVar" })]);
		expect(v.querySelector(".hmi-missing")).not.toBeNull();
		v.remove();
	});
	it("every kind and form draws without a variable, and two views do not share definitions", async () => {
		const all = HMI_KINDS.flatMap((k) => (k.props.find((p) => p.key === "variant")?.options ?? [[undefined]]).map(([variant], i) => el(k.kind, { id: `${k.kind}${i}`, ...(variant ? { variant } : {}) })));
		const a = await setup(all), b = await setup(all);
		expect(a.v.querySelectorAll(".hmi-el")).toHaveLength(all.length);
		expect(a.v.innerHTML).not.toMatch(/NaN|undefined/);
		const ids = [...document.querySelectorAll("linearGradient[id], clipPath[id]")].map((x) => x.id);
		expect(ids.length).toBeGreaterThan(8);
		expect(new Set(ids).size).toBe(ids.length);
		a.v.remove();
		b.v.remove();
	});
	// Regression: the message text and a gauge's value in the alarm range shared the class hmi-alarm-text; the
	// gauge's rule is red with !important, which beat the message's own colours: its text was red at any time, also on
	// the lit orange box.
	it("no !important colour applies to a message's text", async () => {
		const { v } = await setup([el("alarm", { id: "a", var: "Sw" })]);
		const css = readFileSync(`${import.meta.dirname}/hmi.css`, "utf8");
		const forced = [...css.matchAll(/([^{}]+)\{[^}]*fill:[^;}]*!important/g)].map((m) => m[1].replace(/\/\*[^]*?\*\//g, "").trim());
		expect(forced).toContain(".hmi-alarm-value");
		const text = [...v.querySelectorAll(".hmi-alarm text")].find((t) => t.textContent === "Störung")!;
		for (const sel of forced) expect(text.matches(sel), sel).toBe(false);
		v.remove();
	});
});

describe("runtime acknowledgement", () => {
	it("acknowledging pulses the acknowledge variable: the program sees one rising edge", async () => {
		const { HmiRuntimeApp } = await import("./hmi-runtime-app.ts");
		const { sim } = await setup([]);
		const app = new HmiRuntimeApp();
		(app as unknown as { dev: Simulator }).dev = sim;
		(app as unknown as { project: Project }).project = { ...project, hmi: [{ id: "p", name: "P", width: 800, height: 600, elements: [el("alarm", { id: "a", var: "Sw", ackVar: "Ack" })] }] };
		(app as unknown as { shown: boolean }).shown = true;
		sim.write("Sw", true);
		sim.singleCycle();
		(app as unknown as { onUpdate(d: Simulator): void }).onUpdate(sim);
		(app as unknown as { ack(k: string | null): void }).ack(null);
		await new Promise((r) => setTimeout(r));
		sim.singleCycle();
		expect(sim.read("Acks").value).toBe(1);
		await new Promise((r) => setTimeout(r, 350));
		expect(sim.read("Ack").value).toBe(false);
	});
});

describe("hmi-editor", () => {
	// Regression: a variable just declared (built, not yet loaded) was refused as "nicht im Programm" - the
	// editor checked against the program on the device instead of the project's last build.
	it("checks a binding against the last build; a variable the device does not run yet is a hint to load", async () => {
		const sim = new Simulator();
		expect(sim.download(build(project).result)).toBe(true);  // the program without Flag1 runs
		const next: Project = { ...project, objects: project.objects.map((o) => (o.id === "g" ? { ...o, decl: o.decl.replace("END_VAR", ["    Flag1 : BOOL;", "END_VAR"].join("\n")) } : o)) };
		const nextBuild = build(next).result;
		const sw = el("switch", { id: "s", var: "Flag1" });
		const ed = document.createElement("hmi-editor") as HmiEditor;
		ed.pages = [{ id: "p1", name: "P", width: 800, height: 600, elements: [sw] }];
		ed.device = sim;
		ed.debug = nextBuild.debug;
		document.body.appendChild(ed);
		(ed as unknown as { selected: Set<string> }).selected = new Set(["s"]);
		await ed.updateComplete;
		expect(ed.querySelector(".hmi-props .hmi-bad")?.textContent).toMatch(/nicht im geladenen Programm: Programm laden/);
		expect(sim.download(nextBuild)).toBe(true);  // loaded: no hint any more
		ed.requestUpdate();
		await ed.updateComplete;
		expect(ed.querySelector(".hmi-props .hmi-bad")).toBeNull();
		ed.remove();
	});

	it("adds from the palette, deletes with the Delete key, undoes", async () => {
		const ed = document.createElement("hmi-editor") as HmiEditor;
		let pages: HmiPage[] = [{ id: "p1", name: "P", width: 800, height: 600, elements: [] }];
		ed.pages = pages;
		ed.addEventListener("pages-change", (e) => {
			pages = (e as CustomEvent<HmiPage[]>).detail;
			ed.pages = pages;
		});
		document.body.appendChild(ed);
		await ed.updateComplete;
		const knob = [...ed.querySelectorAll(".hmi-pal-item")].find((b) => b.textContent?.includes("Drehpotentiometer")) as HTMLButtonElement;
		knob.click();
		await ed.updateComplete;
		expect(pages[0].elements.map((e) => e.kind)).toEqual(["knob"]);
		window.dispatchEvent(new KeyboardEvent("keydown", { key: "Delete" }));
		await ed.updateComplete;
		expect(pages[0].elements).toHaveLength(0);
		window.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true }));
		await ed.updateComplete;
		expect(pages[0].elements).toHaveLength(1);
		ed.remove();
	});
});
