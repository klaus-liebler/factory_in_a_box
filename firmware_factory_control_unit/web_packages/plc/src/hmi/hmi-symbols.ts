// The process symbols of the HMI (P&ID: vessels, columns, pumps, valves, dampers, pipes, measuring points ...) as
// SVG: pure functions from an element and its variables' state to a drawing. Shapes follow ISO 10628 / DIN EN ISO
// 14617 where a symbol has one, filled in so that the state can be seen from a distance. Movement (flow in pipes,
// turning wheels, waves, bubbles) is CSS (hmi.css) and stands still with "prefers-reduced-motion"; colours that
// depend on the theme are the --sym-* variables there.
import { nothing, svg, type TemplateResult } from "lit";
import { KIND_INFO, pipePoints, type HmiElement, type HmiKind } from "./hmi.ts";

/** What a symbol shows, read from the element's variables. */
export interface SymbolState {
	/** The main variable as a fraction of Min..Max (BOOL: 0 or 1); null: no value. */
	f: number | null;
	/** The main variable as text with the element's decimals. */
	text: string;
	/** f is above "off" (0.5 % of the range: a decaying flow counts as off). */
	on: boolean;
	run: boolean;
	heat: boolean;
	fault: boolean;
	level: "" | "warn" | "alarm";
}

/** The state of an element without a program (editor palette, unbound): something to look at. */
export const SAMPLE: SymbolState = { f: 0.6, text: "60", on: true, run: true, heat: true, fault: false, level: "" };

type Part = TemplateResult | typeof nothing;
export type SymbolIds = (name: string) => string;

/** The gradients every symbol uses; once per document part, `id` makes the names unique. */
export function symbolDefs(id: SymbolIds): TemplateResult {
	const stops = (...s: [number, string][]) => s.map(([o, c]) => svg`<stop offset=${o} style="stop-color:var(--sym-${c})" />`);
	return svg`
		<linearGradient id=${id("steel")}>${stops([0, "steel-b"], [0.3, "steel-a"], [1, "steel-c"])}</linearGradient>
		<linearGradient id=${id("steel-v")} x2="0" y2="1">${stops([0, "steel-a"], [1, "steel-c"])}</linearGradient>
		<linearGradient id=${id("round")}>
			<stop offset="0" stop-color="#0b1a2b" stop-opacity="0.22" /><stop offset="0.16" stop-color="#fff" stop-opacity="0.1" />
			<stop offset="0.3" stop-color="#fff" stop-opacity="0.42" /><stop offset="0.46" stop-color="#fff" stop-opacity="0" />
			<stop offset="1" stop-color="#0b1a2b" stop-opacity="0.26" />
		</linearGradient>
		<linearGradient id=${id("heat")} x2="0" y2="1">
			<stop offset="0" stop-color="#5aa9e6" stop-opacity="0.12" /><stop offset="1" stop-color="#ef6a3a" stop-opacity="0.5" />
		</linearGradient>`;
}

// ---- parts ---------------------------------------------------------------------------------------------------
/** The speed class of a movement: slow, medium, fast (few steps: a changed duration makes the movement jump). */
const pace = (f: number | null) => (f === null || f < 0.34 ? "s1" : f < 0.75 ? "s2" : "s3");
const status = (s: SymbolState) => (s.fault ? "fault" : s.on ? "on" : "off");
const TURN: Record<string, number> = { right: 0, down: 90, left: 180, up: 270 };

function label(e: HmiElement, fallback = "bottom"): Part {
	if (!e.label) return nothing;
	const at = e.labelAt || fallback;
	const x = at === "left" ? -7 : at === "right" ? e.w + 7 : e.w / 2;
	const y = at === "top" ? -8 : at === "bottom" ? e.h + 16 : e.h / 2 + 5;
	return svg`<text class="sym-tag" x=${x} y=${y} text-anchor=${at === "left" ? "end" : at === "right" ? "start" : "middle"}>${e.label}</text>`;
}

/** A vessel with dished ends: standing, or lying when clearly wider than high. */
function shell(x: number, y: number, w: number, h: number): string {
	if (w > h * 1.2) {
		const d = Math.min(w * 0.12, h * 0.28);
		return `M${x + d} ${y}H${x + w - d}A${d} ${h / 2} 0 0 1 ${x + w - d} ${y + h}H${x + d}A${d} ${h / 2} 0 0 1 ${x + d} ${y}Z`;
	}
	const d = Math.min(h * 0.12, w * 0.28);
	return `M${x} ${y + d}A${w / 2} ${d} 0 0 1 ${x + w} ${y + d}V${y + h - d}A${w / 2} ${d} 0 0 1 ${x} ${y + h - d}Z`;
}

/** Liquid up to the fraction f of the box, with a moving surface. */
function liquid(x: number, y: number, w: number, h: number, f: number, color: string): TemplateResult {
	const n = Math.ceil(w / 40) + 1;
	let wave = `M${x - 40} 0`;
	for (let i = 0; i <= n; i++) wave += "q10 -5 20 0t20 0";
	return svg`<g class="sym-level" style="transform:translateY(${y + h * (1 - f)}px)">
		<path class="sym-wave" d="${wave}V${h + 8}H${x - 40}Z" fill=${color} />
		<path class="sym-wave sym-wave2" d="${wave}V${h + 8}H${x - 40}Z" fill=${color} />
	</g>`;
}

function bubbles(x: number, w: number, y: number, h: number, n: number, cls = ""): TemplateResult[] {
	return Array.from({ length: n }, (_, i) => svg`<circle class="sym-bubble ${cls}" cx=${x + w * (0.12 + (0.76 * ((i * 5) % n)) / Math.max(1, n - 1))} cy=${y}
		r=${2 + (i % 3)} style="--rise:${-h}px;animation-delay:${-i * 0.63}s" />`);
}

const limitMark = (e: HmiElement, v: number | undefined | null, cls: string, x: number, y: number, h: number): Part => {
	const min = e.min ?? 0, max = e.max ?? 100;
	if (v === undefined || v === null || !Number.isFinite(v) || max === min) return nothing;
	const f = (v - min) / (max - min);
	return f < 0 || f > 1 ? nothing : svg`<path class="sym-limit ${cls}" d="M${x} ${y + h * (1 - f)}l-12 -5v10Z" />`;
};

const value = (e: HmiElement, s: SymbolState) => (s.f === null ? "–" : `${s.text}${e.unit ? ` ${e.unit}` : ""}`);

/** Tag and value inside a vessel. */
function inside(e: HmiElement, s: SymbolState, cx: number, cy: number, w: number): TemplateResult {
	const t = value(e, s);
	const size = Math.max(11, Math.min(26, (w * 1.45) / Math.max(4, t.length)));
	return svg`<text class="sym-name" x=${cx} y=${cy - size * 0.62} text-anchor="middle">${e.label}</text>
		<text class="sym-value ${s.level}" x=${cx} y=${cy + size * 0.42} text-anchor="middle" style="font-size:${size}px">${t}</text>`;
}

// ---- equipment -------------------------------------------------------------------------------------------------
function vessel(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const body = shell(1, 1, e.w - 2, e.h - 2);
	const clip = id(`c-${e.id}`);
	return svg`<clipPath id=${clip}><path d=${body} /></clipPath>
		<path d=${body} class="sym-shadow" />
		<path d=${body} class="sym-inner" />
		<g clip-path="url(#${clip})">
			${s.f === null ? nothing : liquid(0, 4, e.w, e.h - 8, s.f, e.color || "#38a3e0")}
			${limitMark(e, e.warn, "warn", e.w - 1, 4, e.h - 8)}${limitMark(e, e.alarm, "alarm", e.w - 1, 4, e.h - 8)}
		</g>
		<path d=${body} fill="url(#${id("round")})" class="sym-body ${s.level}" />
		${inside(e, s, e.w / 2, e.h / 2, e.w)}`;
}

function reactor(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const top = Math.min(36, e.h * 0.2), cx = e.w / 2;
	const x = 11, w = e.w - 22, h = e.h - top - 11;
	const body = shell(x, top, w, h);
	const d = Math.min(h * 0.12, w * 0.28);
	const jy = top + h * 0.3;
	// the jacket: a second skin around the lower part
	const jacket = `M1 ${jy + 8}q0 -8 8 -8H${e.w - 9}q8 0 8 8V${top + h - d}A${e.w / 2 - 1} ${d + 10} 0 0 1 1 ${top + h - d}Z`;
	const clip = id(`c-${e.id}`);
	const by = top + h * 0.8, bw = w * 0.3;
	const blade = (y: number, k: number) => svg`<g transform="translate(${cx} ${y})"><path class="sym-blade ${s.run && !s.fault ? "sym-spin" : ""}"
		d="M0 -3C${bw * k * 0.5} -10 ${bw * k} -8 ${bw * k} 0S${bw * k * 0.5} 10 0 3C${-bw * k * 0.5} 10 ${-bw * k} 8 ${-bw * k} 0S${-bw * k * 0.5} -10 0 -3Z" /></g>`;
	return svg`<clipPath id=${clip}><path d=${body} /></clipPath>
		<path d=${jacket} class="sym-jacket ${s.heat ? "hot" : ""}" />
		<path d=${body} class="sym-inner" />
		<g clip-path="url(#${clip})">
			${s.f === null ? nothing : liquid(x, top + 4, w, h - 8, s.f, e.color || "#8067d1")}
			${s.f !== null && s.f > 0.1 && s.heat ? bubbles(x, w, top + h - 6, h * s.f * 0.85, 7) : nothing}
			<path class="sym-shaft" d="M${cx} ${top - 4}V${by}" />
			${blade(by, 1)}${h > 130 ? blade(top + h * 0.62, 0.8) : nothing}
			${limitMark(e, e.warn, "warn", x + w, top + 4, h - 8)}${limitMark(e, e.alarm, "alarm", x + w, top + 4, h - 8)}
		</g>
		<path d=${body} fill="url(#${id("round")})" class="sym-body ${s.level}" />
		<path class="sym-shaft" d="M${cx} ${top - 12}V${top + 4}" />
		<rect class="sym-motor ${s.fault ? "fault" : s.run ? "on" : "off"}" x=${cx - 19} y="1" width="38" height=${top - 12} rx="5" />
		<text class="sym-m" x=${cx} y=${(top - 10) / 2 + 5} text-anchor="middle">M</text>
		${inside(e, s, cx, top + h * 0.36, w)}`;
}

function column(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const body = shell(1, 1, e.w - 2, e.h - 2);
	const clip = id(`c-${e.id}`);
	const sump = e.h * 0.27, y1 = e.h - sump;
	const n = Math.max(2, Math.floor((y1 - 34) / 26));
	const tray = (i: number) => {
		const y = 30 + ((y1 - 34) * i) / (n - 1 || 1);
		return i % 2 ? `M${e.w} ${y}H${e.w * 0.2}v9` : `M0 ${y}H${e.w * 0.8}v9`;
	};
	return svg`<clipPath id=${clip}><path d=${body} /></clipPath>
		<path d=${body} class="sym-shadow" />
		<path d=${body} class="sym-inner" />
		<g clip-path="url(#${clip})">
			<rect width=${e.w} height=${e.h} fill="url(#${id("heat")})" class="sym-fade" opacity=${s.run ? 1 : 0} />
			${s.f === null ? nothing : liquid(0, y1, e.w, sump - 4, s.f, e.color || "#a8683a")}
			${s.run ? bubbles(0, e.w, y1 + 6, y1 - 22, 9, "sym-vapour") : nothing}
			<path class="sym-tray" d=${Array.from({ length: n }, (_, i) => tray(i)).join("")} />
		</g>
		<path d=${body} fill="url(#${id("round")})" class="sym-body ${s.level}" />
		<text class="sym-name" x=${e.w / 2} y=${y1 * 0.5} text-anchor="middle">${e.label}</text>
		<text class="sym-value sym-small ${s.level}" x=${e.w / 2} y=${e.h - sump * 0.32} text-anchor="middle">${value(e, s)}</text>`;
}

function exchanger(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const { w, h } = e, cx = w / 2, cy = h / 2;
	const col = s.on ? e.color || "#e8623d" : "var(--sym-line)";
	if (!e.variant || e.variant === "shell") {
		const r = Math.min(w, h) / 2 - 2;
		return svg`<circle cx=${cx} cy=${cy} r=${r} class="sym-body sym-shadow" fill="url(#${id("steel")})" />
			<circle cx=${cx} cy=${cy} r=${r - 3} fill=${col} opacity=${s.on ? 0.2 : 0} class="sym-fade" />
			<path class="sym-coil ${s.on ? `sym-flow ${pace(s.f)}` : ""}" stroke=${col}
				d="M${cx} ${cy + r}V${cy + r * 0.52}L${cx - r * 0.55} ${cy + r * 0.26}L${cx + r * 0.55} ${cy - r * 0.26}L${cx} ${cy - r * 0.52}V${cy - r}" />
			${label(e)}`;
	}
	const m = 9;
	const sign = e.variant === "heater" ? `M${w - 23} ${h - 15}h12M${w - 17} ${h - 21}v12` : e.variant === "cooler" ? `M${w - 23} ${h - 15}h12` : "";
	return svg`<rect x="1" y="1" width=${w - 2} height=${h - 2} rx="4" class="sym-body sym-shadow" fill="url(#${id("steel")})" />
		<rect x="4" y="4" width=${w - 8} height=${h - 8} rx="2" fill=${col} opacity=${s.on ? 0.24 : 0} class="sym-fade" />
		<path class="sym-diag" stroke=${s.on ? col : "var(--sym-line)"} d=${e.variant === "recovery"
			? `M4 4L${w - 4} ${h - 4}M4 ${h - 4 - m}L${w - 4 - m} 4M${4 + m} ${h - 4}L${w - 4} ${4 + m}` : `M4 ${h - 4}L${w - 4} 4`} />
		${sign ? svg`<path class="sym-sign" d=${sign} />` : nothing}
		${label(e)}`;
}

function pump(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const r = Math.min(e.w, e.h) / 2 - 3, st = status(s);
	const fan = e.variant === "fan", compressor = e.variant === "compressor";
	const run = s.on && !s.fault ? `sym-turn ${pace(s.f)}` : "";
	const wing = `M0 0C${r * 0.1} ${-r * 0.5} ${r * 0.62} ${-r * 0.62} ${r * 0.5} ${-r * 0.1}C${r * 0.42} ${r * 0.08} ${r * 0.2} ${r * 0.06} 0 0Z`;
	return svg`<g transform="translate(${e.w / 2} ${e.h / 2})">
			<circle r=${r} class="sym-body sym-shadow" fill="url(#${id("steel-v")})" />
			<circle r=${r - 1} class="sym-ring ${st}" />
			<g transform="rotate(${TURN[e.dir ?? ""] ?? 0})">
				${fan || compressor
					? svg`<path class="sym-diag" d="M${-r * 0.62} ${-r * 0.78}L${r * 0.93} ${-r * 0.36}M${-r * 0.62} ${r * 0.78}L${r * 0.93} ${r * 0.36}" />`
					: svg`<path class="sym-tri ${st}" d="M${-r * 0.42} ${-r * 0.62}L${r * 0.68} 0L${-r * 0.42} ${r * 0.62}Z" />`}
			</g>
			${fan ? svg`<g class=${run}><circle r=${r * 0.6} fill="transparent" />${[0, 90, 180, 270].map((a) => svg`<path class="sym-wing ${st}" transform="rotate(${a})" d=${wing} />`)}</g><circle r="3" class="sym-hub" />`
				: compressor ? svg`<g class=${run}><circle r=${r * 0.38} class="sym-ring ${st}" stroke-dasharray="${r * 0.4} ${r * 0.2}" /></g>`
				: svg`<circle r=${r - 1} class="sym-glint ${run}" stroke-dasharray="${r * 0.7} ${r * 1.39}" opacity=${run ? 1 : 0} />`}
		</g>
		${label(e)}`;
}

function valve(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const { w, h } = e, cx = w / 2, cy = h / 2;
	const f = s.f ?? 0;
	const st = s.fault ? "fault" : s.on ? "on" : "off";
	if (e.variant === "damper" || e.variant === "fire") {
		// the blade: across the duct when closed, along it when open
		const a = (e.vertical ? 0 : 90) + 90 * f, l = Math.min(w, h) / 2 - 7;
		return svg`<rect x="1" y="1" width=${w - 2} height=${h - 2} rx="4" class="sym-body sym-shadow" fill="url(#${id("steel")})" />
			${e.variant === "fire" ? svg`<path class="sym-diag" d="M6 ${h - 6}L${w * 0.4} 6M${w * 0.6} ${h - 6}L${w - 6} 6" />` : nothing}
			<g transform="translate(${cx} ${cy})"><path class="sym-flap ${st}" style="transform:rotate(${a}deg)" d="M${-l} 0H${l}" /><circle r="4" class="sym-hub" /></g>
			${label(e)}`;
	}
	const a = Math.min(w, h) / 2 - 1, b = a * 0.62;
	const control = e.variant === "control", three = e.variant === "three";
	return svg`<g transform="translate(${cx} ${cy})${e.vertical ? " rotate(90)" : ""}">
			<path class="sym-stem" d="M0 0V${-a * 0.72}" />
			${control || three ? svg`<path class="sym-act ${st}" d="M${-a * 0.55} ${-a * 0.7}A${a * 0.55} ${a * 0.5} 0 0 1 ${a * 0.55} ${-a * 0.7}Z" />`
				: svg`<rect class="sym-act ${st}" x=${-a * 0.42} y=${-a * 1.12} width=${a * 0.84} height=${a * 0.5} rx="2.5" />`}
			${three ? svg`<path class="sym-valve ${st}" d="M0 0L${-b} ${a}H${b}Z" />` : nothing}
			<path class="sym-valve ${st}" d="M${-a} ${-b}L${a} ${b}V${-b}L${-a} ${b}Z" />
		</g>
		${label(e, e.vertical ? "left" : "bottom")}
		${control && e.var ? svg`<text class="sym-sub" x=${e.vertical ? -7 : cx} y=${e.vertical ? cy + 21 : h + 32} text-anchor=${e.vertical ? "end" : "middle"}>${s.f === null ? "–" : `${Math.round(f * 100)} %`}</text>` : nothing}`;
}

function filter(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	const { w, h } = e, n = 4, step = (h - 10) / n;
	let pleat = `M${w * 0.35} 5`;
	for (let i = 0; i < n; i++) pleat += `l${w * 0.3} ${step / 2}l${-w * 0.3} ${step / 2}`;
	return svg`<rect x="1" y="1" width=${w - 2} height=${h - 2} rx="4" class="sym-body sym-shadow" fill="url(#${id("steel")})" />
		<path class="sym-pleat ${s.on ? "dirty" : ""}" d=${pleat} />${label(e)}`;
}

function pipe(e: HmiElement, s: SymbolState): TemplateResult {
	const d = pipePoints(e).map(([x, y], i) => `${i ? "L" : "M"}${x} ${y}`).join("");
	const t = Math.min(40, Math.max(2, e.thick ?? 8));
	return svg`<path class="sym-pipe" d=${d} stroke=${e.color || "#38a3e0"} stroke-width=${t} opacity=${s.on ? 1 : 0.38} />
		<path class="sym-stream sym-flow ${pace(s.f)}" d=${d} stroke-width=${Math.max(1.5, t * 0.38)} opacity=${s.on ? 1 : 0} />`;
}

/** Tag ("TIC 101": function over number, as in the instrument bubble), value and unit; optionally a line to where it
 *  measures (20 px of the box on that side). */
function sensor(e: HmiElement, s: SymbolState): TemplateResult {
	const l = 20, at = e.variant ?? "";
	const x = at === "left" ? l : 0, y = at === "up" ? l : 0;
	const w = e.w - (at === "left" || at === "right" ? l : 0), h = e.h - (at === "up" || at === "down" ? l : 0);
	const [fn, ...rest] = e.label.trim().split(/\s+/);
	const nr = rest.join(" ");
	const tagW = e.label ? Math.max(34, Math.max(fn.length, nr.length) * 8.4 + 12) : 0;
	const size = Math.min(h * 0.56, 24);
	const lead: Record<string, [number, number, number, number]> = {
		left: [x, h / 2, 5, h / 2], right: [w, h / 2, e.w - 5, h / 2], up: [w / 2, y, w / 2, 5], down: [w / 2, h, w / 2, e.h - 5],
	};
	const p = lead[at];
	return svg`${p ? svg`<path class="sym-lead" d="M${p[0]} ${p[1]}L${p[2]} ${p[3]}" /><circle class="sym-dot" cx=${p[2]} cy=${p[3]} r="3.5" />` : nothing}
		<g transform="translate(${x} ${y})">
			<rect class="sym-card sym-shadow ${s.level}" x="1" y="1" width=${w - 2} height=${h - 2} rx="8" />
			${e.label ? svg`<path class="sym-card-tag" d="M9 2H${tagW}V${h - 2}H9a7 7 0 0 1 -7 -7V9a7 7 0 0 1 7 -7Z" />
				<text class="sym-tag" x=${tagW / 2 + 1} y=${nr ? h / 2 - 3 : h / 2 + 5} text-anchor="middle">${fn}</text>
				${nr ? svg`<text class="sym-tag" x=${tagW / 2 + 1} y=${h / 2 + 12} text-anchor="middle">${nr}</text>` : nothing}` : nothing}
			<text class="sym-value ${s.level}" x=${w - 9} y=${h / 2 + size * 0.36} text-anchor="end" style="font-size:${size}px">${s.f === null && !s.text ? "–" : s.text}${e.unit ? svg`<tspan class="sym-unit" dx="4">${e.unit}</tspan>` : nothing}</text>
		</g>`;
}

/** Where a medium enters or leaves the drawing. */
function port(e: HmiElement): TemplateResult {
	const { w, h } = e, dir = e.dir ?? "right", t = Math.min(14, (dir === "up" || dir === "down" ? h : w) * 0.3);
	const d = dir === "left" ? `M${w - 1} 1H${t}L1 ${h / 2}L${t} ${h - 1}H${w - 1}Z`
		: dir === "down" ? `M1 1H${w - 1}V${h - t}L${w / 2} ${h - 1}L1 ${h - t}Z`
		: dir === "up" ? `M1 ${h - 1}H${w - 1}V${t}L${w / 2} 1L1 ${t}Z`
		: `M1 1H${w - t}L${w - 1} ${h / 2}L${w - t} ${h - 1}H1Z`;
	const col = e.color || "#64748b";
	const cx = w / 2 + (dir === "left" ? t / 3 : dir === "right" ? -t / 3 : 0), cy = h / 2 + (dir === "up" ? t / 2 : dir === "down" ? -t / 2 : 0);
	return svg`<path d=${d} class="sym-port-back" /><path d=${d} class="sym-port" fill=${col} stroke=${col} />
		<text class="sym-tag" x=${cx} y=${cy + 5} text-anchor="middle">${e.text ?? ""}</text>`;
}

function panel(e: HmiElement): TemplateResult {
	return svg`<rect x="1" y="1" width=${e.w - 2} height=${e.h - 2} rx="12" class="sym-panel sym-shadow" />
		${e.text ? svg`<text class="sym-title" x="16" y="26">${e.text}</text>` : nothing}`;
}

const DRAW: Partial<Record<HmiKind, (e: HmiElement, s: SymbolState, id: SymbolIds) => TemplateResult>> = {
	vessel, reactor, column, exchanger, pump, valve, filter, pipe, sensor, port, panel,
};

export const isSymbol = (kind: HmiKind): boolean => kind in DRAW;

export function drawSymbol(e: HmiElement, s: SymbolState, id: SymbolIds): TemplateResult {
	return DRAW[e.kind]!(e, s, id);
}

/** The symbol of a kind as a small picture (palette, property panel); null: the kind has an emoji. */
export function symbolIcon(kind: HmiKind, id: SymbolIds, size = 26): TemplateResult | null {
	if (!isSymbol(kind)) return null;
	const d = KIND_INFO[kind].defaults;
	const e: HmiElement = { ...d, id: `icon-${kind}`, kind, x: 0, y: 0, label: "", text: "", unit: "", var: "",
		...(kind === "pipe" ? { route: "hd", w: 60, h: 50, thick: 12 } : kind === "port" ? { w: 60, h: 34 } : kind === "panel" ? { w: 70, h: 50 } : kind === "sensor" ? { w: 80, h: 40, label: "T" } : {}) };
	const m = Math.max(e.w, e.h) / 2 + 2;
	const s: SymbolState = { ...SAMPLE, text: "", run: false, heat: true };
	return svg`<svg width=${size} height=${size} viewBox="${e.w / 2 - m} ${e.h / 2 - m} ${2 * m} ${2 * m}" class="sym-icon" aria-hidden="true">
		${drawSymbol(e, s, id)}</svg>`;
}
