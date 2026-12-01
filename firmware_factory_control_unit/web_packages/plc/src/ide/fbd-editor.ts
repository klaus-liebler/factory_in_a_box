// The FBD editor (docs/plc-iec61131.md 5.3, 10.2): one SVG per network. Boxes, input and output
// variables are moved by dragging; a wire is drawn from an output pin (right) to an input pin (left)
// and replaces the wire that pin had; a click selects a node or a wire, Delete removes it. The
// palette adds boxes; the side panel edits the selected node (instance name, expression, target).
// Online: the values of the variables and instance outputs at the pins, a TRUE wire in green.
import { LitElement, html, nothing, svg } from "lit";
import { customElement, property, state } from "lit/decorators.js";
import { BOXES, CONVERSIONS, catalog, networkTypes, newId, pinKey, pinsOf, type FbdNetwork, type FbdNode, type BoxCatalog, type FbdPou, type FbdProblem, type NetworkTypes, type PinRef, type TypeClass } from "./fbd.ts";
import { evalBox, parseLive } from "./fbd-live.ts";
import { pathOf, routeWires, type Rect } from "./fbd-route.ts";
import { IO_VARS, type IoVar } from "./io-list.ts";
import { confirmDialog } from "@klaus-liebler/ui-shell/shell/dialogs.ts";
import type { Completion, CompletionContext } from "./st-editor.ts";
import "./st-input.ts";

/** What a network's insert buttons offer: [E]ingänge, [V]erarbeitung, [A]usgänge. */
type InsertKind = "E" | "V" | "A";
const INSERT_TITLES: Record<InsertKind, string> = {
	E: "Eingang einfügen: Variable, Konstante oder ein Sensor des FCU",
	V: "Verarbeitung einfügen: Operator, Funktion oder Funktionsbaustein",
	A: "Ausgang einfügen: Variable oder ein Aktor des FCU",
};
interface InsertItem {
	value: string;
	label: string;
	detail: string;
}

// ---- the FCU's sensors and actuators (generated from the register map, io-list.ts) ---------------------
let ioByName: { vars: readonly IoVar[]; map: Map<string, IoVar> } | null = null;
const UNIT_SHORT: Record<string, string> = { Promille: "‰", Prozent: "%", "0.01deg": "0,01°", C: "°C" };

/** The I/O variable an input/output node is bound to (its expression is just the name). */
function ioOf(text: string): IoVar | undefined {
	if (ioByName?.vars !== IO_VARS) ioByName = { vars: IO_VARS, map: new Map(IO_VARS.map((v) => [v.name.toUpperCase(), v])) };
	return ioByName.map.get(text.trim().toUpperCase());
}

function unitOf(v: IoVar | undefined): string {
	return v?.unit ? (UNIT_SHORT[v.unit] ?? v.unit) : "";
}

/** The tooltip of a bound node: what it is, where, its type and range. */
function ioTitle(v: IoVar): string {
	const range = v.min !== undefined && v.max !== undefined ? `, ${v.min}..${v.max}${v.unit ? ` ${unitOf(v)}` : ""}` : v.unit ? `, ${unitOf(v)}` : "";
	return `${v.description} (${v.direction === "input" ? "Sensor/Eingang" : "Aktor/Ausgang"} ${v.address}, ${v.type}${range})`;
}

/** The palette groups: per region of the register map its sensors (inputs) and its actuators (outputs). */
function ioGroups(): { label: string; out: boolean; vars: IoVar[] }[] {
	const out: { label: string; out: boolean; vars: IoVar[] }[] = [];
	for (const region of [...new Set(IO_VARS.map((v) => v.region))]) {
		const ins = IO_VARS.filter((v) => v.region === region && v.direction === "input");
		const outs = IO_VARS.filter((v) => v.region === region && v.direction === "output");
		if (ins.length) out.push({ label: `Sensoren · ${region}`, out: false, vars: ins });
		if (outs.length) out.push({ label: `Aktoren · ${region}`, out: true, vars: outs });
	}
	return out;
}

/** The text of a variable node: the name and, for a bound I/O variable, its unit. */
function varLabel(text: string): string {
	const u = unitOf(ioOf(text));
	return u ? `${text} ${u}` : text;
}

const BOX_W = 112;
const HEAD = 22;
const PIN_DY = 20;
const VAR_H = 24;
const SNAP = 10;

type Selection = { net: string; node: string } | { net: string; wire: number } | null;
interface NearPin {
	net: string;
	node: string;
	pin: string;
	side: "in" | "out";
}
/** How close the pointer must come to a pin to catch it (px). */
const PIN_REACH = 14;

const TYPE_NAMES: Record<TypeClass, string> = {
	bool: "BOOL", int: "Ganzzahl", real: "Gleitkomma", time: "Zeit/Datum", string: "Zeichenkette", any: "noch unbestimmt",
};

function varWidth(text: string): number {
	return Math.max(60, text.length * 7.4 + 18);
}

function size(n: FbdNode, cat: BoxCatalog): { w: number; h: number } {
	if (n.kind === "input") return { w: varWidth(varLabel(n.expr) || "?"), h: VAR_H };
	if (n.kind === "output") return { w: varWidth(varLabel(n.target) || "?"), h: VAR_H };
	const p = pinsOf(n, cat);
	return { w: BOX_W, h: HEAD + Math.max(p.inputs.length, p.outputs.length, 1) * PIN_DY + 6 };
}

/** Where a pin is: inputs on the left edge, outputs on the right. */
function pinAt(n: FbdNode, pin: string, side: "in" | "out", cat: BoxCatalog): { x: number; y: number } {
	const { w } = size(n, cat);
	if (n.kind === "input") return { x: n.x + w, y: n.y + VAR_H / 2 };
	if (n.kind === "output") return { x: n.x, y: n.y + VAR_H / 2 };
	const p = pinsOf(n, cat);
	const i = Math.max(0, (side === "in" ? p.inputs : p.outputs).indexOf(pin));
	return { x: side === "in" ? n.x : n.x + w, y: n.y + HEAD + 12 + i * PIN_DY };
}

/** Orthogonal route: out horizontally, down/up shortly before the target, in horizontally. `lane`
 *  (the target pin's index) gives every input of a box its own vertical, so wires into one box do
 *  not run on top of each other. */
function route(a: { x: number; y: number }, b: { x: number; y: number }, lane = 0): string {
	if (b.x - a.x >= 24) {
		let mid = b.x - 14 - lane * 9;
		if (mid < a.x + 10) mid = Math.round((a.x + b.x) / 2);
		return `M ${a.x} ${a.y} H ${mid} V ${b.y} H ${b.x}`;
	}
	// backwards (feedback): around below
	const below = Math.max(a.y, b.y) + 30;
	return `M ${a.x} ${a.y} H ${a.x + 12} V ${below} H ${b.x - 12} V ${b.y} H ${b.x}`;
}

@customElement("plc-fbd-editor")
export class FbdEditor extends LitElement {
	@property({ attribute: false }) pou!: FbdPou;
	@property({ attribute: false }) problems: FbdProblem[] = [];
	/** Online values: a variable path or expression -> its formatted value (null: not a readable variable). */
	@property({ attribute: false }) lookup: ((expr: string) => string | null) | null = null;
	/** The elementary type of a variable (for the pin colours); null: not known. */
	@property({ attribute: false }) varType: ((name: string) => string | null) | null = null;
	/** Code completion for the expression of an input and the variable of an output (the IDE's). */
	@property({ attribute: false }) completions: ((ctx: CompletionContext) => Completion[]) | null = null;
	@state() private sel: Selection = null;
	@state() private drag: { net: string; node: string; dx: number; dy: number; moved: boolean } | null = null;
	/** A wire being drawn: from an output pin (to an input) or from an input pin (to an output). */
	@state() private wiring: { net: string; from: NearPin; x: number; y: number } | null = null;
	/** The pin within reach of the pointer: the cursor changes, the pin shows a ring, a wire snaps to it. */
	@state() private near: NearPin | null = null;
	/** The open insert list of a network. */
	@state() private menu: { net: string; kind: InsertKind; filter: string } | null = null;

	protected createRenderRoot() {
		return this;
	}

	private changed(): void {
		this.pou = { ...this.pou, networks: this.pou.networks.map((n) => ({ ...n })) };
	// Not "change": the native change of an <input> inside (light DOM) bubbles to the same listener and has no
	// detail - the IDE took it for this event and lost the edited data (HMI pages: all of them).
		this.dispatchEvent(new CustomEvent("pou-change", { detail: this.pou, bubbles: true }));
	}

	private net(id: string): FbdNetwork {
		return this.pou.networks.find((n) => n.id === id)!;
	}

	private svgPoint(e: PointerEvent): { x: number; y: number } {
		const svgEl = (e.currentTarget as Element).closest("svg")!;
		const r = svgEl.getBoundingClientRect();
		return { x: e.clientX - r.left, y: e.clientY - r.top };
	}

	/** The boxes this POU can use: the standard ones and its extra ones (project, FCU library). */
	private get cat(): BoxCatalog {
		return catalog(this.pou.extra);
	}

	/** A new instance's name: TON -> Ton1, FB_Ejector -> Ejector1, FCU_StepperHome -> FCU_StepperHome1. */
	private instanceName(type: string, n: number): string {
		const base = /^FB_/i.test(type) ? type.slice(3) : type === type.toUpperCase() ? `${type.charAt(0)}${type.slice(1).toLowerCase()}` : type;
		return `${base}${n}`;
	}

	// ---- pointer: drag nodes, draw wires, snap to pins -------------------------------------------------
	/** The pin nearest to `p` within PIN_REACH (of one side, not on `exclude`). */
	private nearestPin(netId: string, p: { x: number; y: number }, side?: "in" | "out", exclude?: string): NearPin | null {
		let best: NearPin | null = null;
		let bestD = PIN_REACH * PIN_REACH;
		for (const n of this.net(netId).nodes) {
			if (n.id === exclude) continue;
			const pins = pinsOf(n, this.cat);
			for (const s of ["in", "out"] as const) {
				if (side && side !== s) continue;
				for (const pin of s === "in" ? pins.inputs : pins.outputs) {
					const at = pinAt(n, pin, s, this.cat);
					const d = (at.x - p.x) ** 2 + (at.y - p.y) ** 2;
					if (d < bestD) {
						bestD = d;
						best = { net: netId, node: n.id, pin, side: s };
					}
				}
			}
		}
		return best;
	}

	private pinPos(w: NearPin): { x: number; y: number } {
		const n = this.net(w.net).nodes.find((x) => x.id === w.node)!;
		return pinAt(n, w.pin, w.side, this.cat);
	}

	private startWire(e: PointerEvent, from: NearPin): void {
		const p = this.svgPoint(e);
		this.wiring = { net: from.net, from, x: p.x, y: p.y };
		this.near = null;
		(e.currentTarget as Element).closest("svg")!.setPointerCapture(e.pointerId);
	}

	/** On a node: a pin within reach starts a wire, elsewhere the node is selected and dragged. */
	private down(e: PointerEvent, net: string, node: FbdNode): void {
		if (e.button !== 0) return;
		e.stopPropagation();
		const p = this.svgPoint(e);
		const pin = this.nearestPin(net, p);
		if (pin) return this.startWire(e, pin);
		this.sel = { net, node: node.id };
		this.drag = { net, node: node.id, dx: p.x - node.x, dy: p.y - node.y, moved: false };
		(e.currentTarget as Element).closest("svg")!.setPointerCapture(e.pointerId);
	}

	/** On the background: a pin within reach (its circle may stick out of the node) or deselect. */
	private backgroundDown(e: PointerEvent, net: string): void {
		if (e.button !== 0) return;
		const pin = this.nearestPin(net, this.svgPoint(e));
		if (pin) this.startWire(e, pin);
		else this.sel = null;
	}

	private move(e: PointerEvent, net: string): void {
		const p = this.svgPoint(e);
		if (this.drag) {
			const n = this.net(this.drag.net).nodes.find((x) => x.id === this.drag!.node);
			if (!n) return;
			n.x = Math.max(0, Math.round((p.x - this.drag.dx) / SNAP) * SNAP);
			n.y = Math.max(0, Math.round((p.y - this.drag.dy) / SNAP) * SNAP);
			this.drag.moved = true;
			this.requestUpdate();
		} else if (this.wiring) {
			// the end snaps to the nearest pin of the other side
			const w = this.wiring;
			const target = this.nearestPin(w.net, p, w.from.side === "out" ? "in" : "out", w.from.node);
			this.near = target;
			const at = target ? this.pinPos(target) : p;
			this.wiring = { ...w, x: at.x, y: at.y };
		} else {
			const pin = this.nearestPin(net, p);
			if (pin?.node !== this.near?.node || pin?.pin !== this.near?.pin || pin?.side !== this.near?.side || pin?.net !== this.near?.net) this.near = pin;
		}
	}

	private up(): void {
		if (this.drag) {
			if (this.drag.moved) this.changed();
			this.drag = null;
		} else if (this.wiring) {
			const w = this.wiring;
			const target = this.near;
			this.wiring = null;
			this.near = null;
			if (!target || target.net !== w.net || target.side === w.from.side || target.node === w.from.node) return;
			const out = w.from.side === "out" ? w.from : target;
			const inp = w.from.side === "out" ? target : w.from;
			const net = this.net(w.net);
			net.wires = net.wires.filter((x) => !(x.to.node === inp.node && x.to.pin === inp.pin));  // one source per input
			net.wires.push({ from: { node: out.node, pin: out.pin }, to: { node: inp.node, pin: inp.pin } });
			this.changed();
		}
	}

	private key(e: KeyboardEvent): void {
		if (e.key === "Escape" && this.menu) {
			this.menu = null;
			return;
		}
		if ((e.key !== "Delete" && e.key !== "Backspace") || !this.sel || (e.target as HTMLElement).tagName === "INPUT") return;
		e.preventDefault();
		this.deleteSelected();
	}

	private deleteSelected(): void {
		const s = this.sel;
		if (!s) return;
		const net = this.net(s.net);
		if ("node" in s) {
			net.nodes = net.nodes.filter((n) => n.id !== s.node);
			net.wires = net.wires.filter((w) => w.from.node !== s.node && w.to.node !== s.node);
		} else {
			net.wires = net.wires.filter((_, i) => i !== s.wire);
		}
		this.sel = null;
		this.changed();
	}

	// ---- palette and networks -----------------------------------------------------------------------
	/** A new node in the network: inputs at the left, processing in the middle, outputs at the right. */
	private add(netId: string, kind: string): void {
		const net = this.net(netId);
		if (!kind || !net) return;
		const bottom = Math.max(10, ...net.nodes.map((n) => n.y + size(n, this.cat).h + 20));
		const id = newId(net);
		let node: FbdNode;
		// "@in:Lightbarrier1" / "@out:Valve1": a sensor or an actuator of the FCU, bound right away
		const io = /^@(in|out):(.+)$/.exec(kind);
		if (kind === "@input" || io?.[1] === "in") node = { kind: "input", id, x: 20, y: bottom, expr: io?.[2] ?? "Variable" };
		else if (kind === "@output" || io?.[1] === "out") node = { kind: "output", id, x: 520, y: bottom, target: io?.[2] ?? "Variable" };
		else {
			const d = this.cat(kind)!;
			const n = net.nodes.filter((x) => x.kind === "box" && x.type === kind).length + 1;
			node = { kind: "box", id, x: 200, y: bottom, type: d.type, ...(d.kind === "fb" ? { instance: this.instanceName(d.type, n) } : {}) };
		}
		net.nodes.push(node);
		this.sel = { net: net.id, node: id };
		this.changed();
	}

	/** A new, empty network after the network `afterId` (null: as the first). */
	private addNetwork(afterId: string | null): void {
		const id = `net${Date.now().toString(36)}`;
		const at = afterId === null ? 0 : this.pou.networks.findIndex((n) => n.id === afterId) + 1;
		this.pou.networks.splice(at, 0, { id, title: "", nodes: [], wires: [] });
		this.sel = null;
		this.menu = null;
		this.changed();
	}

	private async removeNetwork(id: string): Promise<void> {
		const net = this.net(id);
		// an empty network goes without a question
		if (net.nodes.length > 0 && !(await confirmDialog({
			title: "Netzwerk löschen", message: `Das Netzwerk „${net.title || "ohne Titel"}“ mit ${net.nodes.length} Element(en) löschen?`,
			confirm: "Löschen", danger: true,
		}))) return;
		this.pou.networks = this.pou.networks.filter((n) => n.id !== id);
		this.sel = null;
		this.menu = null;
		this.changed();
	}

	// ---- the insert lists: [E]ingänge, [V]erarbeitung, [A]usgänge -----------------------------------------
	private insertGroups(kind: InsertKind): { label: string; items: InsertItem[] }[] {
		if (kind === "V") {
			const all = [...BOXES, ...CONVERSIONS, ...(this.pou.extra ?? [])];
			return [...new Set(all.map((b) => b.group))].map((g) => ({
				label: g, items: all.filter((b) => b.group === g).map((b) => ({ value: b.type, label: b.type, detail: b.title })),
			}));
		}
		const out = kind === "A";
		return [
			{ label: "Frei", items: [out
				? { value: "@output", label: "Ausgangsvariable", detail: "eine Variable des Programms oder des Projekts" }
				: { value: "@input", label: "Eingangsvariable oder Konstante", detail: "Variable, Konstante (10, T#300ms) oder ST-Ausdruck" }] },
			...ioGroups().filter((g) => g.out === out).map((g) => ({
				label: g.label.replace(/^(Sensoren|Aktoren) · /, ""),
				items: g.vars.map((v) => ({ value: `@${out ? "out" : "in"}:${v.name}`, label: `${v.name}${unitOf(v) ? ` [${unitOf(v)}]` : ""}`, detail: v.description })),
			})),
		];
	}

	private toggleMenu(net: string, kind: InsertKind): void {
		this.menu = this.menu && this.menu.net === net && this.menu.kind === kind ? null : { net, kind, filter: "" };
		if (this.menu) void this.updateComplete.then(() => (this.querySelector(".fbd-menu-filter") as HTMLInputElement | null)?.focus());
	}

	private renderMenu(net: FbdNetwork) {
		const m = this.menu!;
		const f = m.filter.trim().toUpperCase();
		const groups = this.insertGroups(m.kind)
			.map((g) => ({ ...g, items: g.items.filter((i) => !f || i.label.toUpperCase().includes(f) || i.detail.toUpperCase().includes(f)) }))
			.filter((g) => g.items.length > 0);
		const pick = (value: string) => {
			this.add(net.id, value);
			this.menu = null;
		};
		return html`
			<div class="fbd-menu-backdrop" @pointerdown=${() => (this.menu = null)}></div>
			<div class="fbd-menu fbd-menu-${m.kind}" @keydown=${(e: KeyboardEvent) => {
				if (e.key === "Escape") this.menu = null;
				if (e.key === "Enter" && groups.length) pick(groups[0].items[0].value);  // the first hit
				e.stopPropagation();
			}}>
				<input class="fbd-menu-filter" placeholder="Suchen … (Enter: erster Treffer)" .value=${m.filter} spellcheck="false"
					@input=${(e: Event) => (this.menu = { ...m, filter: (e.target as HTMLInputElement).value })} />
				<div class="fbd-menu-list">
					${groups.length === 0 ? html`<p class="fbd-hint">nichts gefunden</p>` : nothing}
					${groups.map((g) => html`
						<details ?open=${f !== "" || groups.length <= 2 || g.label === "Frei"}>
							<summary>${g.label} <span class="fbd-menu-count">${g.items.length}</span></summary>
							${g.items.map((i) => html`<button class="fbd-menu-item" title=${i.detail} @click=${() => pick(i.value)}><b>${i.label}</b><span>${i.detail}</span></button>`)}
						</details>`)}
				</div>
			</div>`;
	}

	// ---- rendering ----------------------------------------------------------------------------------
	private renderNode(net: FbdNetwork, n: FbdNode, types: NetworkTypes) {
		const { w, h } = size(n, this.cat);
		const selected = this.sel && "node" in this.sel && this.sel.net === net.id && this.sel.node === n.id;
		const bad = this.problems.some((p) => p.network === net.id && p.node === n.id);
		const cls = `fbd-node fbd-${n.kind} ${selected ? "fbd-sel" : ""} ${bad ? "fbd-bad" : ""}`;
		const pin = (name: string, side: "in" | "out") => {
			const at = pinAt(n, name, side, this.cat);
			const t = types.pins.get(pinKey(n.id, side, name)) ?? "any";
			return svg`<circle class="fbd-pin fbd-pin-${side} fbd-t-${t}" cx=${at.x} cy=${at.y} r="5">
				<title>${name}: ${TYPE_NAMES[t]} - ziehen, um zu verbinden</title></circle>`;
		};
		const value = (expr: string, x: number, y: number, anchor: "start" | "end") => {
			const v = this.lookup?.(expr);
			return v === null || v === undefined ? nothing : svg`<text class="fbd-value" x=${x} y=${y} text-anchor=${anchor}>${v}</text>`;
		};
		if (n.kind === "input" || n.kind === "output") {
			const text = n.kind === "input" ? n.expr : n.target;
			const io = ioOf(text);
			const unit = unitOf(io);
			return svg`<g class="${cls} ${io ? "fbd-io" : ""}" @pointerdown=${(e: PointerEvent) => this.down(e, net.id, n)}>
				${io ? svg`<title>${ioTitle(io)}</title>` : nothing}
				<rect x=${n.x} y=${n.y} width=${w} height=${h} rx="3" />
				<text class="fbd-var-text" x=${n.x + w / 2} y=${n.y + 16} text-anchor="middle">${text || "?"}${unit ? svg`<tspan class="fbd-unit"> ${unit}</tspan>` : nothing}</text>
				${n.kind === "input" ? value(n.expr, n.x + w / 2, n.y - 4, "start") : value(n.target, n.x + w / 2, n.y - 4, "start")}
				${n.kind === "input" ? pin("OUT", "out") : pin("IN", "in")}
			</g>`;
		}
		const d = this.cat(n.type);
		const p = pinsOf(n, this.cat);
		return svg`<g class=${cls} @pointerdown=${(e: PointerEvent) => this.down(e, net.id, n)}>
			${d?.kind === "fb" ? svg`<text class="fbd-instance" x=${n.x + w / 2} y=${n.y - 6} text-anchor="middle">${n.instance || "?"}</text>` : nothing}
			<rect x=${n.x} y=${n.y} width=${w} height=${h} rx="2" />
			<line class="fbd-head" x1=${n.x} y1=${n.y + HEAD} x2=${n.x + w} y2=${n.y + HEAD} />
			<text class="fbd-type" x=${n.x + w / 2} y=${n.y + 15} text-anchor="middle">${n.type}</text>
			${p.inputs.map((name, i) => svg`<text class="fbd-pin-name" x=${n.x + 7} y=${n.y + HEAD + 16 + i * PIN_DY}>${name}</text>`)}
			${p.outputs.map((name, i) => svg`<text class="fbd-pin-name" x=${n.x + w - 7} y=${n.y + HEAD + 16 + i * PIN_DY} text-anchor="end">${name}</text>`)}
			${p.inputs.map((name) => pin(name, "in"))}
			${p.outputs.map((name) => pin(name, "out"))}
			${d?.kind === "fb" ? p.outputs.map((name, i) => value(`${n.instance}.${name}`, n.x + w + 8, n.y + HEAD + 8 + i * PIN_DY, "start")) : nothing}
			${d && d.kind !== "fb" && this.lookup ? p.outputs.map((name) => {
				// one output: above the box's right edge (right of it the wire leaves - a label there would cover it)
				const v = this.sourceValue(net, { node: n.id, pin: name });
				return v === null ? nothing : svg`<text class="fbd-value fbd-value-calc" x=${n.x + w} y=${n.y - 5} text-anchor="end"><title>berechnet aus den Werten der Eingänge</title>${v}</text>`;
			}) : nothing}
		</g>`;
	}

	/** The online value a source pin carries: an input variable's value (or the constant itself), an
	 *  instance output (read), an operator's or function's output (computed from its inputs, fbd-live.ts). */
	private sourceValue(net: FbdNetwork, from: PinRef, seen = new Set<string>()): string | null {
		if (!this.lookup) return null;
		const n = net.nodes.find((x) => x.id === from.node);
		if (!n || n.kind === "output") return null;
		if (n.kind === "input") return this.lookup(n.expr) ?? (parseLive(n.expr) ? n.expr.trim() : null);
		const d = this.cat(n.type);
		if (!d) return null;
		if (d.kind === "fb") return this.lookup(`${n.instance}.${from.pin}`);
		if (seen.has(n.id)) return null;  // a loop of operators (an error of the network anyway)
		seen.add(n.id);
		const inputs = d.inputs.map((pin) => {
			const w = net.wires.find((x) => x.to.node === n.id && x.to.pin === pin);
			return w ? this.sourceValue(net, w.from, seen) : null;
		});
		seen.delete(n.id);
		return evalBox(d, inputs);
	}

	private renderNetwork(net: FbdNetwork, index: number) {
		const byId = new Map(net.nodes.map((n) => [n.id, n]));
		const types = networkTypes(net, this.varType ?? (() => null), this.cat);
		const near = this.near && this.near.net === net.id ? this.near : null;
		const svgCls = this.drag?.net === net.id ? "fbd-grabbing" : near || this.wiring?.net === net.id ? "fbd-near" : "";
		const width = Math.max(760, ...net.nodes.map((n) => n.x + size(n, this.cat).w + 120));
		const height = Math.max(120, ...net.nodes.map((n) => n.y + size(n, this.cat).h + 50));
		const problems = this.problems.filter((p) => p.network === net.id);
		// all wires of the network at once: around foreign boxes, every line of its own (fbd-route.ts)
		const boxes = new Map<string, Rect>(net.nodes.map((n) => [n.id, { x: n.x, y: n.y, ...size(n, this.cat) }]));
		const ends = net.wires.map((w) => {
			const a = byId.get(w.from.node), b = byId.get(w.to.node);
			return a && b ? { a: pinAt(a, w.from.pin, "out", this.cat), b: pinAt(b, w.to.pin, "in", this.cat), from: a.id, to: b.id, source: `${a.id}.${w.from.pin}` } : null;
		});
		const valid = ends.filter((e): e is NonNullable<typeof e> => e !== null);
		const routed = routeWires(boxes, valid);
		const paths = new Map(valid.map((e, k) => [e, pathOf(routed[k])]));
		return html`
			<section class="fbd-net">
				<header class="fbd-net-head">
					<span class="fbd-net-no">${index + 1}</span>
					<input class="fbd-net-title" .value=${net.title} placeholder="Netzwerk-Kommentar"
						@change=${(e: Event) => { net.title = (e.target as HTMLInputElement).value; this.changed(); }} />
					<span class="fbd-insert" role="group" aria-label="Einfügen">
						${(["E", "V", "A"] as const).map((k) => html`<button class="fbd-insert-btn fbd-insert-${k} ${this.menu?.net === net.id && this.menu.kind === k ? "on" : ""}"
							title=${INSERT_TITLES[k]} @click=${() => this.toggleMenu(net.id, k)}>${k}</button>`)}
					</span>
					<button class="ide-icon-btn" title="Netzwerk löschen" @click=${() => this.removeNetwork(net.id)}>🗑</button>
					${this.menu?.net === net.id ? this.renderMenu(net) : nothing}
				</header>
				<svg class="fbd-svg ${svgCls}" width=${width} height=${height}
					@pointermove=${(e: PointerEvent) => this.move(e, net.id)} @pointerup=${() => this.up()}
					@pointerleave=${() => { if (!this.wiring && !this.drag) this.near = null; }}
					@pointerdown=${(e: PointerEvent) => this.backgroundDown(e, net.id)}>
					${net.wires.map((w, i) => {
						const a = byId.get(w.from.node), b = byId.get(w.to.node);
						if (!a || !b) return nothing;
						const v = this.sourceValue(net, w.from);
						const on = v === "TRUE";
						const selected = this.sel && "wire" in this.sel && this.sel.net === net.id && this.sel.wire === i;
						const t = types.pins.get(pinKey(w.from.node, "out", w.from.pin)) ?? "any";
						const mismatch = types.mismatches.has(i);
						const d = paths.get(ends[i]!) ?? "";
						return svg`<g class="fbd-wire fbd-t-${t} ${on ? "fbd-on" : ""} ${mismatch ? "fbd-mismatch" : ""} ${selected ? "fbd-sel" : ""}"
							@pointerdown=${(e: PointerEvent) => {
								e.stopPropagation();
								const pin = this.nearestPin(net.id, this.svgPoint(e));
								if (pin) this.startWire(e, pin);  // a pin under the wire's end wins
								else this.sel = { net: net.id, wire: i };
							}}>
							<title>${mismatch ? "Typen passen nicht zusammen" : TYPE_NAMES[t]}</title>
							<path class="fbd-wire-hit" d=${d} /><path class="fbd-wire-line" d=${d} /></g>`;
					})}
					${net.nodes.map((n) => this.renderNode(net, n, types))}
					${this.wiring && this.wiring.net === net.id ? (() => {
						const w = this.wiring;
						const start = this.pinPos(w.from);
						const end = { x: w.x, y: w.y };
						const d = w.from.side === "out" ? route(start, end) : route(end, start);
						return svg`<path class="fbd-rubber" d=${d} />`;
					})() : nothing}
					${near ? (() => {
						const at = this.pinPos(near);
						return svg`<circle class="fbd-pin-near" cx=${at.x} cy=${at.y} r="9" />`;
					})() : nothing}
				</svg>
				${problems.length ? html`<ul class="fbd-problems">${problems.map((p) => html`<li>${p.message}</li>`)}</ul>` : nothing}
			</section>
			<button class="fbd-add-net" title="Ein neues Netzwerk hier einfügen" @click=${() => this.addNetwork(net.id)}>＋ Netzwerk</button>`;
	}

	private renderProps() {
		const s = this.sel;
		if (!s) return html`<p class="fbd-hint">Auswählen: Klick. Verbinden: in der Nähe eines Anschlusses (Fadenkreuz) drücken und zum Gegenstück ziehen - die Linie rastet am nächsten passenden Anschluss ein. Löschen: Entf.</p>`;
		const net = this.net(s.net);
		if ("wire" in s) {
			const w = net.wires[s.wire];
			return html`<p>Verbindung ${w?.from.pin} → ${w?.to.pin}</p><button @click=${() => this.deleteSelected()}>Verbindung löschen</button>`;
		}
		const n = net.nodes.find((x) => x.id === s.node);
		if (!n) return nothing;
		const field = (label: string, value: string, set: (v: string) => void, hint = "") => html`
			<label class="fbd-field">${label}<plc-st-input .value=${value} label=${hint ? `${hint} (Strg+Leertaste: Vorschläge)` : label}
				.completions=${this.completions}
				@value-change=${(e: CustomEvent<string>) => { set(e.detail.trim()); this.changed(); }}></plc-st-input></label>`;
		if (n.kind === "input") return html`<h4>Eingangsvariable</h4>${field("Ausdruck", n.expr, (v) => (n.expr = v), "eine Variable, eine Konstante (10, T#300ms) oder ein ST-Ausdruck")}
			<button @click=${() => this.deleteSelected()}>Löschen</button>`;
		if (n.kind === "output") return html`<h4>Ausgangsvariable</h4>${field("Variable", n.target, (v) => (n.target = v))}
			<button @click=${() => this.deleteSelected()}>Löschen</button>`;
		const d = this.cat(n.type);
		return html`<h4>${n.type}</h4><p class="fbd-hint">${d?.title ?? ""}</p>
			${d?.kind === "fb" ? field("Instanz", n.instance ?? "", (v) => (n.instance = v)) : nothing}
			<button @click=${() => this.deleteSelected()}>Löschen</button>`;
	}

	render() {
		return html`
			<div class="fbd" tabindex="0" @keydown=${(e: KeyboardEvent) => this.key(e)}>
				<div class="fbd-toolbar">
					<span class="fbd-hint">In jedem Netzwerk: <b>E</b> Eingang, <b>V</b> Verarbeitung, <b>A</b> Ausgang einfügen. Neues Netzwerk: „＋ Netzwerk“ darunter.</span>
					<span class="fbd-legend" title="Datentypen an den Anschlüssen und Verbindungen (IEC 61131-3 schreibt keine Farben vor)">
						${(["bool", "int", "real", "time", "any"] as const).map((t) => html`<span class="fbd-chip fbd-chip-${t}">${TYPE_NAMES[t]}</span>`)}
					</span>
				</div>
				<div class="fbd-body">
					<div class="fbd-nets">
						${this.pou.networks.length === 0 ? html`<button class="fbd-add-net" @click=${() => this.addNetwork(null)}>＋ Netzwerk</button>` : nothing}
						${this.pou.networks.map((n, i) => this.renderNetwork(n, i))}
					</div>
					<aside class="fbd-props">${this.renderProps()}</aside>
				</div>
			</div>`;
	}
}
