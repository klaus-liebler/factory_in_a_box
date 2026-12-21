// Schrittmotoren: test bench of both TMC2209 axes (ws::stepper, src/io.cpp). Manual control (the
// register targets rest), moves of N full steps with a ramp or a sigmoid, sensorless homing with
// its own parameters, every TMC2209 setting, and the driver's live view - current, StallGuard,
// StealthChop amplitude, speed - as curves, to see what a setting does. Manual control and homing only while
// the axes are released for direct operation (control source fieldbus, switched on the System page); the
// bar on top says so (core/direct-operation.ts), the firmware refuses them otherwise. Stop always works.
import { LitElement, html, nothing } from "lit";
import { customElement, query, state } from "lit/decorators.js";
import "./stepper-lab.css";
import { stepper } from "../../../generated/ws-protocol.ts";
import { wsRequest } from "../../core/ws-client.ts";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { Poller } from "../../core/poller.ts";
import { DirectOperation, openControlSource } from "../../core/direct-operation.ts";
import { drawLineChart } from "@klaus-liebler/ui-shell/ui/line-chart.ts";
import {
	DIAG_MIN_SPEED, currentShare, decodeDrvStatus, decodePwmScale, delayUnitMs, fullStepsPerSecond, homingProblem, moveCurve, profileProblem,
	rmsCurrentA, sgThrsSuggestion, stallStopHint, strokeText, traceSummary, tstepOf, type HomingParams, type Shape,
} from "./stepper-lab-model.ts";

const NS = stepper.NAMESPACE_ID;
const POLL_MS = 200;
/** The control source is read every this many polls (once a second). */
const SOURCE_EVERY = 5;
/** SG_RESULT of the TMC2209: 0..510 (datasheet, 10 bits, even values). */
const SG_RESULT_MAX = 510;
/** PWM_SCALE_SUM: 8 bits. */
const PWM_SCALE_SUM_MAX = 255;
const HISTORY_S = 60;
const MICROSTEPS = [1, 2, 4, 8, 16, 32, 64, 128, 256];

interface Sample {
	t: number;
	cs: number;
	sg: number;
	pwm: number;
	speed: number;
}

/** The move form in full steps (the firmware counts micro steps). */
interface MoveForm {
	steps: number;
	startFs: number;
	cruiseFs: number;
	accelFs: number;
	shape: Shape;
}

@customElement("stepper-lab-app")
export class StepperLabApp extends LitElement implements WorkspaceApp {
	@state() private axis = 0;
	@state() private settings: stepper.TmcSettings | null = null;
	@state() private status: stepper.StatusResponse.Payload | null = null;
	@state() private move: MoveForm = { steps: 400, startFs: 20, cruiseFs: 200, accelFs: 400, shape: "sigmoid" };
	/** The homing of the selected axis (the firmware keeps it per axis, loaded with the settings). */
	@state() private home: HomingParams = { speed: -200, sgThrs: 100, timeoutMs: 10000 };
	/** The axis has saved values / the values differ from the saved ones (or the defaults). */
	@state() private stored = false;
	/** The protection of the axis' moves: stroke (full steps, 0: none) and the stall stop. */
	@state() private limits: stepper.Limits = { strokeFs: 0, stallStop: false, moveSgThrs: 0, moveMinFs: 200 };
	/** The SG_RESULT recording of the axis' last homing or measurement (read when it ended). */
	@state() private trace: { axis: number; tMs: number[]; sg: number[]; sgThrs: number; measure: boolean } | null = null;
	private traceKey = "";
	@state() private unsaved = false;
	/** The SGTHRS calculator of the help text. */
	@state() private sgFree = 0;
	@state() private sgStall = 0;
	@state() private message = "";
	@state() private busy = false;
	private history: Sample[][] = [[], []];
	private readonly poller = new Poller(this, () => this.poll(), POLL_MS);
	private readonly direct = new DirectOperation(this, () => undefined, "der Handbetrieb dieser Seite fährt die Achsen");
	private polls = 0;
	@query("#c-cs") private cCs?: HTMLCanvasElement;
	@query("#c-sg") private cSg?: HTMLCanvasElement;
	@query("#c-pwm") private cPwm?: HTMLCanvasElement;
	@query("#c-speed") private cSpeed?: HTMLCanvasElement;
	@query("#c-profile") private cProfile?: HTMLCanvasElement;
	@query("#c-trace") private cTrace?: HTMLCanvasElement;

	protected createRenderRoot() {
		return this;
	}

	/** The state and the last result go to the application's status bar (shell/status-bar.ts). */
	protected willUpdate(): void {
		const s = this.status;
		const name = `Stepper ${this.axis + 1}`;
		const locked = this.blocked;
		setAppStatus(this, {
			text: !s ? `${name}: keine Antwort` : s.homing ? `${name}: Referenzfahrt` : s.moving ? `${name}: fährt` : s.manual ? `${name}: Handbetrieb` : `${name}: Registerbetrieb`,
			kind: !s ? "error" : s.homing || s.moving ? "busy" : s.tmcOk ? "ok" : "warning",
			extra: this.message ? html`<span class="sb-chip">${this.message}</span>` : null,
		});
		const selectAxis = (a: number) => {
			this.axis = a;
			this.status = null;
			void this.loadSettings();
		};
		setAppRibbon(this, [
			{ id: "axis", label: "Achse", groups: [
				{ label: "Achse", commands: [0, 1].map((a) => ({ id: `axis${a}`, label: `Stepper ${a + 1}`, icon: "stepper" as const, active: this.axis === a, run: () => selectAxis(a) })) },
				{ label: "Betrieb", commands: [
					{ id: "manual", label: "Handbetrieb", icon: "keyboard", active: s?.manual ?? false, disabled: !s || (locked && !s.manual),
						title: "Die Register-Ziele (Modbus, OPC UA) ruhen, diese Seite fährt die Achse", run: () => void this.setManual(!(s?.manual ?? false)) },
					{ id: "source", label: this.direct.locked ? "SPS" : "Feldbus", icon: this.direct.locked ? "iec" : "fieldbus", size: "small",
						title: "Wer die Achsen fährt - umschalten auf der System-Seite", run: openControlSource },
				] },
				{ label: "Fahren", commands: [
					{ id: "minus", label: `−${this.move.steps}`, icon: "left", disabled: !this.settings, title: "Fahrt rückwärts (Vollschritte, Profil der Seite)", run: () => void this.drive(-1) },
					{ id: "plus", label: `+${this.move.steps}`, icon: "right", disabled: !this.settings, title: "Fahrt vorwärts", run: () => void this.drive(1) },
					{ id: "stop", label: "Stopp", icon: "stop", disabled: !s, run: () => void this.stop() },
				] },
				{ label: "Referenz", commands: [
					{ id: "home", label: "Referenzfahrt", icon: "home", disabled: !s || s.homing || locked, title: "Sensorlose Referenzfahrt (StallGuard) mit den Parametern der Seite", run: () => void this.startHoming() },
				] },
				{ label: "Parameter", commands: [
					{ id: "apply", label: "Übernehmen", icon: "apply", disabled: !this.settings || this.busy, title: "TMC2209-Einstellungen, Fahrprofil und Referenzfahrt schreiben", run: () => void this.apply() },
					{ id: "save", label: "Speichern", icon: "save", disabled: !this.settings || this.busy, title: "Werte dieser Achse übernehmen und im Flash speichern (gelten nach dem Neustart)", run: () => void this.save() },
					{ id: "reset", label: "Werkseinstellung", icon: "reset", size: "small", disabled: !this.settings || this.busy, title: "Gespeicherte Werte dieser Achse löschen, Firmware-Defaults sofort anwenden", run: () => void this.resetToDefaults() },
				] },
			] },
		]);
	}

	onShow(): void {
		void this.loadSettings();
		this.poller.start();
	}

	onHide(): void {
		this.poller.stop();
	}

	private get micro(): number {
		return this.settings?.microsteps ?? 16;
	}

	private say(text: string): void {
		this.message = text;
	}

	// ---- device ----------------------------------------------------------------------------------
	/** The axis' values as the firmware answered them (settings, profile, homing, saved state). */
	private take(r: stepper.SettingsResponse.Payload): void {
		this.settings = r.settings;
		const m = r.settings.microsteps || 16;
		this.move = { ...this.move, startFs: r.profile.startHz / m, cruiseFs: r.profile.cruiseHz / m, accelFs: r.profile.accel / m,
			shape: r.profile.shape === stepper.RampShape.Linear ? "linear" : "sigmoid" };
		this.home = { speed: r.homing.speed, sgThrs: r.homing.sgThrs, timeoutMs: r.homing.timeoutMs };
		this.limits = { ...r.limits };
		this.stored = r.stored;
		this.unsaved = r.unsaved;
	}

	private settingsRequest(write: boolean, profile: stepper.Profile) {
		const axis = this.axis;
		// a read sends placeholders (the firmware ignores them)
		const settings = this.settings ?? PLACEHOLDER_SETTINGS;
		return wsRequest(NS, (correlationId) => stepper.SettingsRequest.encode({ axis, write, settings, profile, homing: { ...this.home }, limits: { ...this.limits } }, correlationId),
			stepper.SettingsResponse);
	}

	/** `stateOnly`: only whether the axis runs on saved values (the form keeps what is being edited). */
	private async loadSettings(stateOnly = false): Promise<void> {
		const axis = this.axis;
		try {
			const r = await this.settingsRequest(false, this.profile());
			if (axis !== this.axis) return;
			if (stateOnly) {
				this.stored = r.stored;
				this.unsaved = r.unsaved;
			} else {
				this.take(r);
			}
		} catch (e) {
			this.say(`Einstellungen nicht gelesen: ${(e as Error).message}`);
		}
	}

	private profile(): stepper.Profile {
		const m = this.micro;
		return { startHz: Math.round(this.move.startFs * m), cruiseHz: Math.round(this.move.cruiseFs * m), accel: Math.round(this.move.accelFs * m),
			shape: this.move.shape === "linear" ? stepper.RampShape.Linear : stepper.RampShape.Sigmoid };
	}

	/** What keeps the page's values from being written: null if fine. */
	private formProblem(p: stepper.Profile): string | null {
		return profileProblem({ startHz: p.startHz, cruiseHz: p.cruiseHz, accel: p.accel, shape: this.move.shape }) ?? homingProblem(this.home);
	}

	/** Writes the page's values to the axis; true: the firmware took them (an absent TMC2209 keeps them too). */
	private async write(): Promise<boolean> {
		if (!this.settings) return false;
		const p = this.profile();
		const problem = this.formProblem(p);
		if (problem) {
			this.say(problem);
			return false;
		}
		const r = await this.settingsRequest(true, p);
		this.take(r);
		if (!r.ok) this.say(`Nicht übernommen: ${r.message}`);
		return r.ok || r.message.includes("does not answer");
	}

	private async apply(): Promise<void> {
		this.busy = true;
		try {
			if (await this.write()) this.say("Einstellungen, Profil und Referenzfahrt übernommen");
		} catch (e) {
			this.say((e as Error).message);
		}
		this.busy = false;
	}

	/** The page's values to the axis, then into the flash: the start loads them. */
	private async save(): Promise<void> {
		this.busy = true;
		try {
			if (await this.write()) {
				const r = await wsRequest(NS, (correlationId) => stepper.SaveRequest.encode({ axis: this.axis }, correlationId), stepper.SaveResponse);
				this.say(r.ok ? `Stepper ${this.axis + 1}: gespeichert` : `Nicht gespeichert: ${r.message}`);
				await this.loadSettings(true);
			}
		} catch (e) {
			this.say((e as Error).message);
		}
		this.busy = false;
	}

	/** The saved values erased, the firmware defaults applied at once. */
	private async resetToDefaults(): Promise<void> {
		if (!window.confirm(`Stepper ${this.axis + 1}: gespeicherte Werte löschen und Firmware-Defaults anwenden?`)) return;
		this.busy = true;
		const axis = this.axis;
		try {
			const r = await wsRequest(NS, (correlationId) => stepper.ResetRequest.encode({ axis }, correlationId), stepper.SettingsResponse);
			if (axis === this.axis) this.take(r);
			this.say(r.ok || r.message.includes("does not answer") ? `Stepper ${axis + 1}: Firmware-Defaults` : `Nicht zurückgesetzt: ${r.message}`);
		} catch (e) {
			this.say((e as Error).message);
		}
		this.busy = false;
	}

	private async command(what: string, run: () => Promise<{ ok: boolean; message?: string }>): Promise<void> {
		try {
			const r = await run();
			this.say(r.ok ? (r.message ? `${what} - ${r.message}` : what) : `${what}: ${r.message ?? "abgelehnt"}`);
		} catch (e) {
			this.say(`${what}: ${(e as Error).message}`);
		}
	}

	private setManual(on: boolean): Promise<void> {
		return this.command(on ? "Handbetrieb an" : "Handbetrieb aus - die Register steuern wieder",
			() => wsRequest(NS, (correlationId) => stepper.ManualRequest.encode({ axis: this.axis, on }, correlationId), stepper.ManualResponse));
	}

	private async drive(sign: number): Promise<void> {
		// the profile first (it may have changed), then the move
		if (!this.settings) return;
		const ok = await this.write().catch((e: Error) => {
			this.say(`Profil: ${e.message}`);
			return false;
		});
		if (!ok) return;
		const steps = Math.round(sign * this.move.steps * this.micro);
		return this.command(`Fahrt ${sign * this.move.steps} Vollschritte`,
			() => wsRequest(NS, (correlationId) => stepper.MoveRequest.encode({ axis: this.axis, steps }, correlationId), stepper.MoveResponse));
	}

	private stop(): Promise<void> {
		return this.command("Gestoppt", () => wsRequest(NS, (correlationId) => stepper.StopRequest.encode({ axis: this.axis }, correlationId), stepper.StopResponse));
	}

	/** Homing with the page's parameters; the firmware keeps them as the axis' homing (unsaved). `measure`: no stop
	 *  at a stall, SG_RESULT recorded until the timeout or Abbrechen (the axis is not referenced afterwards). */
	private async startHoming(measure = false): Promise<void> {
		const h = this.home;
		const problem = homingProblem(h);
		if (problem) return this.say(problem);
		if (measure && !window.confirm(`Stepper ${this.axis + 1}: Messfahrt ohne Blockade-Stopp - der Motor drückt bis zum Timeout (${h.timeoutMs} ms) gegen den Anschlag. Starten?`)) return;
		await this.command(measure ? "Messfahrt gestartet" : "Referenzfahrt gestartet", () => wsRequest(NS, (correlationId) => stepper.HomeRequest.encode({ axis: this.axis,
			speed: h.speed, sgThrs: h.sgThrs, timeoutMs: h.timeoutMs, measure }, correlationId), stepper.HomeResponse));
		await this.loadSettings(true);  // the saved state changed with the parameters
	}

	/** The SG_RESULT recording of the axis, in chunks of 100 points. */
	private async loadTrace(axis: number): Promise<void> {
		const tMs: number[] = [], sg: number[] = [];
		let sgThrs = 0, measure = false;
		for (let offset = 0; ;) {
			const r = await wsRequest(NS, (correlationId) => stepper.TraceRequest.encode({ axis, offset }, correlationId), stepper.TraceResponse);
			tMs.push(...r.tMs);
			sg.push(...r.sg);
			sgThrs = r.sgThrs;
			measure = r.measure;
			offset = r.offset + r.sg.length;
			if (r.sg.length === 0 || offset >= r.total) break;
		}
		if (axis === this.axis) this.trace = { axis, tMs, sg, sgThrs, measure };
	}

	/** The speed axis [full steps/s]: the profile's cruise speed with a margin, rounded up to 1, 2 or 5 x 10^n -
	 *  it changes with the setting, never with the measured values. */
	private speedScaleMax(): number {
		const want = Math.max(1, this.move.cruiseFs * 1.2);
		const decade = 10 ** Math.floor(Math.log10(want));
		return ([1, 2, 5, 10].map((m) => m * decade).find((v) => v >= want)) ?? 10 * decade;
	}

	/** The axes are not released for this page (the PLC program is the control source) or that is unknown. */
	private get blocked(): boolean {
		return this.direct.locked || !this.direct.plc;
	}

	private async poll(): Promise<void> {
		if (this.polls++ % SOURCE_EVERY === 0) await this.direct.refresh().catch(() => undefined);
		const axis = this.axis;
		try {
			const s = await wsRequest(NS, (correlationId) => stepper.StatusRequest.encode({ axis }, correlationId), stepper.StatusResponse);
			if (axis === this.axis) {
				this.status = s;
				// a homing or measurement ended (or another axis): its recording
				const key = `${axis}:${s.homing}:${s.homingResult}:${s.traceCount}`;
				if (!s.homing && key !== this.traceKey) {
					this.traceKey = key;
					if (s.traceCount > 0) void this.loadTrace(axis).catch(() => (this.traceKey = ""));
					else this.trace = null;
				}
				const drv = decodeDrvStatus(s.drvStatus);
				const h = this.history[axis];
				h.push({ t: Date.now() / 1000, cs: s.tmcOk ? currentShare(drv.csActual) * 100 : 0, sg: s.sgResult, pwm: decodePwmScale(s.pwmScale).sum,
					speed: fullStepsPerSecond(s.tstep) });
				while (h.length && h[0].t < Date.now() / 1000 - HISTORY_S) h.shift();
			}
		} catch (e) {
			this.status = null;
			throw e;
		}
	}

	protected updated(): void {
		const h = this.history[this.axis];
		const series = (f: (s: Sample) => number) => h.map((s) => ({ t: s.t * 1000, v: f(s) }));  // wall-clock ms
		// fixed scales (the register ranges; the speed up to the profile's cruise speed, a setting) and a fixed
		// time axis of HISTORY_S: the curves never rescale while they are watched
		const windowMs = HISTORY_S * 1000;
		const speedMax = this.speedScaleMax();
		if (this.cCs) drawLineChart(this.cCs, series((s) => s.cs), { color: "#dc2626", unit: "%", decimals: 0, min: 0, max: 100, windowMs });
		if (this.cSg) drawLineChart(this.cSg, series((s) => s.sg), { color: "#2563eb", unit: "", decimals: 0, min: 0, max: SG_RESULT_MAX, windowMs });
		if (this.cPwm) drawLineChart(this.cPwm, series((s) => s.pwm), { color: "#7c3aed", unit: "", decimals: 0, min: 0, max: PWM_SCALE_SUM_MAX, windowMs });
		if (this.cSpeed) drawLineChart(this.cSpeed, series((s) => s.speed), { color: "#16a34a", unit: "VS/s", decimals: 0, min: 0, max: speedMax, windowMs });
		if (this.cTrace) this.drawTrace(this.cTrace);
		if (this.cProfile) {
			const p = this.profile();
			const ok = profileProblem({ startHz: p.startHz, cruiseHz: p.cruiseHz, accel: p.accel, shape: this.move.shape }) === null;
			const curve = ok ? moveCurve({ startHz: p.startHz, cruiseHz: p.cruiseHz, accel: p.accel, shape: this.move.shape }, Math.max(1, this.move.steps * this.micro)) : [];
			drawLineChart(this.cProfile, curve.map((c) => ({ t: c.t, v: c.v / this.micro })),
				{ color: "#0f766e", unit: "VS/s", decimals: 0, min: 0, max: speedMax, formatTime: (t) => `${t.toFixed(2)} s`, showLast: false });
		}
	}

	/** SG_RESULT over the time of the stall detection, with the stall threshold 2·SGTHRS (dashed). */
	private drawTrace(canvas: HTMLCanvasElement): void {
		const tr = this.trace && this.trace.axis === this.axis ? this.trace : null;
		const dpr = window.devicePixelRatio || 1;
		const w = canvas.clientWidth, hgt = canvas.clientHeight;
		if (w === 0 || hgt === 0) return;
		canvas.width = Math.round(w * dpr);
		canvas.height = Math.round(hgt * dpr);
		const g = canvas.getContext("2d");
		if (!g) return;
		g.setTransform(dpr, 0, 0, dpr, 0, 0);
		g.clearRect(0, 0, w, hgt);
		const ink = getComputedStyle(canvas).color || "#444";
		const left = 40, right = 8, top = 8, bottom = 20;
		const pw = w - left - right, ph = hgt - top - bottom;
		const tMax = Math.max(1000, tr?.tMs.at(-1) ?? 0);
		const x = (t: number) => left + (t / tMax) * pw;
		const y = (v: number) => top + ph - (Math.min(v, SG_RESULT_MAX) / SG_RESULT_MAX) * ph;
		g.font = "11px system-ui, sans-serif";
		g.fillStyle = ink;
		g.strokeStyle = "rgba(128,128,128,0.35)";
		g.lineWidth = 1;
		for (const v of [0, 128, 255, 383, 510]) {
			g.beginPath();
			g.moveTo(left, y(v));
			g.lineTo(left + pw, y(v));
			g.stroke();
			g.fillText(String(v), 4, y(v) + 4);
		}
		const step = [0.5, 1, 2, 5, 10, 20].map((v) => v * 1000).find((v) => tMax / v <= 8) ?? 20000;
		for (let t = 0; t <= tMax; t += step) g.fillText(`${(t / 1000).toFixed(step < 1000 ? 1 : 0)} s`, x(t) - 8, hgt - 4);
		if (!tr || tr.sg.length === 0) return;
		const limit = 2 * tr.sgThrs;
		g.strokeStyle = "#dc2626";
		g.setLineDash([5, 4]);
		g.beginPath();
		g.moveTo(left, y(limit));
		g.lineTo(left + pw, y(limit));
		g.stroke();
		g.setLineDash([]);
		g.fillStyle = "#dc2626";
		g.fillText(`Schwelle ${limit}`, left + pw - 80, y(limit) - 4);
		g.strokeStyle = "#2563eb";
		g.lineWidth = 1.5;
		g.beginPath();
		tr.sg.forEach((v, i) => (i === 0 ? g.moveTo(x(tr.tMs[i]), y(v)) : g.lineTo(x(tr.tMs[i]), y(v))));
		g.stroke();
	}

	// ---- view --------------------------------------------------------------------------------------
	render() {
		const s = this.status;
		const drv = s?.tmcOk ? decodeDrvStatus(s.drvStatus) : null;  // without the chip: no values
		const pwm = s?.tmcOk ? decodePwmScale(s.pwmScale) : null;
		return html`
			<div class="container stepper-lab">
				${this.direct.bar()}
				<div class="stepper-head">
					<div class="stp-seg" role="group" aria-label="Achse">
						${[0, 1].map((a) => html`<button class=${this.axis === a ? "on" : ""} @click=${() => {
							this.axis = a;
							this.status = null;
							void this.loadSettings();
						}}>Stepper ${a + 1}</button>`)}
					</div>
					<label class="stepper-toggle" title="Die Register-Ziele (Modbus, OPC UA) ruhen, diese Seite fährt die Achse - auch ohne Referenzfahrt">
						<input type="checkbox" .checked=${s?.manual ?? false} ?disabled=${!s || (this.blocked && !s.manual)} @change=${(e: Event) => this.setManual((e.target as HTMLInputElement).checked)} /> Handbetrieb
					</label>
					${s ? html`
						<span class="chip ${s.tmcOk ? "chip-ok" : "chip-bad"}">${s.tmcOk ? "TMC2209 antwortet" : "TMC2209 antwortet nicht"}</span>
						<span class="chip ${s.enabled ? "chip-ok" : ""}">${s.enabled ? "Treiber an" : "Treiber aus"}</span>
						<span class="chip ${s.homed ? "chip-ok" : "chip-warn"}">${s.homed ? "referenziert" : "nicht referenziert"}</span>
						${s.homing ? html`<span class="chip chip-warn">Referenzfahrt läuft</span>` : nothing}
						${s.moving ? html`<span class="chip chip-warn">fährt</span>` : nothing}
						<span class="chip" title="Stall-Erkennung: DIAG-Leitung (Interrupt, sofort) oder SG_RESULT über UART (alle 5 ms)">${s.hasDiag ? "DIAG verdrahtet" : "ohne DIAG: Stall über UART"}</span>` : nothing}
				</div>

				<section class="panel-section stepper-live">
					<h3>Live</h3>
					<div class="stepper-facts">
						<span>Position <b>${s ? (s.position / this.micro).toFixed(this.micro > 1 ? 2 : 0) : "-"}</b> VS <span class="muted">(${s?.position ?? "-"} µS)</span></span>
						<span>Geschwindigkeit <b>${s?.tmcOk ? fullStepsPerSecond(s.tstep).toFixed(0) : "-"}</b> VS/s</span>
						<span title="CS_ACTUAL: der Strom, den der Treiber gerade einstellt (nach IHOLD/IRUN, CoolStep)">Strom <b>${drv ? `${drv.csActual}/31 (${(currentShare(drv.csActual) * 100).toFixed(0)} %)` : "-"}</b></span>
						<span title="SG_RESULT: Last-Maß; klein = hohe Last (Stall bei ≤ 2·SGTHRS)">StallGuard <b>${s?.tmcOk ? s.sgResult : "-"}</b></span>
						<span title="PWM_SCALE_SUM: Amplitude im StealthChop (Autoscale regelt sie)">PWM <b>${pwm ? `${pwm.sum} (auto ${pwm.auto})` : "-"}</b></span>
						${drv ? html`
							<span class="flags">
								${drv.standstill ? html`<span class="chip">Stillstand</span>` : nothing}
								<span class="chip">${drv.stealth ? "StealthChop" : "SpreadCycle"}</span>
								<span class="chip">${drv.temperature}</span>
								${drv.overtempWarning ? html`<span class="chip chip-warn">Übertemperatur-Warnung</span>` : nothing}
								${drv.overtemp ? html`<span class="chip chip-bad">Übertemperatur: abgeschaltet</span>` : nothing}
								${drv.shortToGround || drv.shortLowSide ? html`<span class="chip chip-bad">Kurzschluss</span>` : nothing}
								${drv.openLoad ? html`<span class="chip chip-warn" title="auch bei schneller Fahrt oder im Stillstand möglich">offene Last?</span>` : nothing}
								${s && s.homingResult ? html`<span class="chip ${s.homingResult === 1 ? "chip-ok" : s.homingResult === 4 ? "" : "chip-bad"}">${s.homingResult === 4 ? "Messfahrt beendet" : `Referenz: ${["", "gefunden", "Timeout", "Fehler"][s.homingResult]}`}${s.homingResult === 1 ? (s.stallByDiag ? " (DIAG)" : " (UART)") : ""}</span>` : nothing}
								${s?.stallStopped ? html`<span class="chip chip-bad" title="DIAG meldete während der Fahrt eine Blockade: Fahrt sofort gestoppt, die Position stimmt nicht mehr (Referenzfahrt nötig)">Anschlag erreicht - gestoppt</span>` : nothing}
								${s ? html`<span class="chip" title="Software-Endlagen: nach der Referenzfahrt fährt die Achse nur innerhalb des Hubs">Endlagen ${strokeText(s.limited, s.strokeMin, s.strokeMax, this.micro)}</span>` : nothing}
								${s && s.homingResult && (s.homingSgMax || s.homingSgStop) ? html`<span class="chip" title="SG_RESULT während der Blockade-Erkennung der letzten Referenzfahrt (alle 5 ms über UART gelesen): kleinster, größter und letzter Wert; Blockade bei SG_RESULT ≤ 2·SGTHRS">SG min ${s.homingSgMin} / max ${s.homingSgMax} / Stopp ${s.homingSgStop} (Schwelle ${2 * s.homingSgThrs})</span>` : nothing}
							</span>` : nothing}
					</div>
					<div class="stepper-charts">
						<figure><figcaption>Strom CS_ACTUAL [% Vollausschlag]</figcaption><canvas id="c-cs"></canvas></figure>
						<figure><figcaption>StallGuard SG_RESULT</figcaption><canvas id="c-sg"></canvas></figure>
						<figure><figcaption>StealthChop-Amplitude PWM_SCALE_SUM</figcaption><canvas id="c-pwm"></canvas></figure>
						<figure><figcaption>Geschwindigkeit [Vollschritte/s]</figcaption><canvas id="c-speed"></canvas></figure>
					</div>
				</section>

				<div class="stepper-cols">
					<section class="panel-section">
						<h3>Fahren</h3>
						${this.renderMove(s)}
					</section>
					<section class="panel-section">
						<h3>Referenzfahrt (sensorlos, StallGuard)</h3>
						${this.renderHoming(s)}
					</section>
				</div>

				<section class="panel-section">
					<h3>TMC2209-Einstellungen (Stepper ${this.axis + 1})</h3>
					${this.settings ? this.renderSettings(this.settings) : html`<p class="muted">werden gelesen …</p>`}
				</section>

				<section class="panel-section stepper-help" lang="en">
					<h3>How to tune the sensorless homing</h3>
					${this.renderHelp()}
				</section>
			</div>`;
	}

	private num(label: string, value: number, set: (v: number) => void, opts: { min?: number; max?: number; step?: number; title?: string; unit?: string } = {}) {
		return html`<label class="stepper-field" title=${opts.title ?? ""}><span>${label}</span>
			<input type="number" .value=${String(value)} min=${opts.min ?? nothing} max=${opts.max ?? nothing} step=${opts.step ?? 1}
				@change=${(e: Event) => set(Number((e.target as HTMLInputElement).value))} />${opts.unit ? html`<span class="muted">${opts.unit}</span>` : nothing}</label>`;
	}

	private renderMove(s: stepper.StatusResponse.Payload | null) {
		const m = this.move;
		const set = (c: Partial<MoveForm>) => (this.move = { ...m, ...c });
		const manual = s?.manual ?? false;
		const p = this.profile();
		const problem = profileProblem({ startHz: p.startHz, cruiseHz: p.cruiseHz, accel: p.accel, shape: m.shape });
		const curve = problem ? null : moveCurve({ startHz: p.startHz, cruiseHz: p.cruiseHz, accel: p.accel, shape: m.shape }, Math.max(1, m.steps * this.micro));
		return html`
			<div class="stepper-form">
				${this.num("Schritte", m.steps, (v) => set({ steps: Math.max(1, Math.round(v)) }), { min: 1, unit: "Vollschritte" })}
				${this.num("Start", m.startFs, (v) => set({ startFs: v }), { min: 0, step: 0.1, unit: "VS/s", title: "Geschwindigkeit beim Anfahren und Anhalten" })}
				${this.num("Ziel", m.cruiseFs, (v) => set({ cruiseFs: v }), { min: 0, unit: "VS/s" })}
				${this.num("Beschleunigung", m.accelFs, (v) => set({ accelFs: v }), { min: 1, unit: "VS/s²", title: "der Rampe; das Sigmoid braucht dieselbe Zeit und Strecke, beschleunigt aber in der Mitte stärker (etwa 2,5-fach) und an den Enden sanft" })}
				<label class="stepper-field"><span>Form</span>
					<select @change=${(e: Event) => set({ shape: (e.target as HTMLSelectElement).value as Shape })}>
						<option value="linear" ?selected=${m.shape === "linear"}>Rampe (konstante Beschleunigung)</option>
						<option value="sigmoid" ?selected=${m.shape === "sigmoid"}>Sigmoid (ruckarm)</option>
					</select></label>
			</div>
			<figure class="stepper-profile"><figcaption>Geschwindigkeitsprofil der Fahrt${curve ? html` - Dauer ${curve.at(-1)!.t.toFixed(2)} s` : nothing}</figcaption><canvas id="c-profile"></canvas></figure>
			${problem ? html`<p class="stp-bad">${problem}</p>` : nothing}
			<div class="stepper-actions">
				<button class="stp-primary" ?disabled=${!manual || s?.moving || s?.homing || problem !== null} @click=${() => this.drive(1)}>▶ ${m.steps} VS vorwärts</button>
				<button ?disabled=${!manual || s?.moving || s?.homing || problem !== null} @click=${() => this.drive(-1)}>◀ ${m.steps} VS zurück</button>
				<button class="stepper-stop" ?disabled=${!s} @click=${() => this.stop()}>■ Stopp</button>
				${manual ? nothing : html`<span class="muted">Fahren nur im Handbetrieb</span>`}
			</div>`;
	}

	private renderHoming(s: stepper.StatusResponse.Payload | null) {
		const h = this.home;
		const set = (c: Partial<typeof h>) => (this.home = { ...h, ...c });
		return html`
			<p class="muted">Der Motor fährt mit dem internen Schrittgenerator (VACTUAL) gegen den Anschlag, bis StallGuard eine Blockade meldet: SG_RESULT ≤ 2·SGTHRS.
				${s?.hasDiag === false ? "Diese Platine hat keine DIAG-Leitung: die Blockade wird alle 5 ms über UART abgefragt." : "DIAG meldet die Blockade sofort, UART-Abfrage alle 5 ms als Rückfall."}</p>
			<div class="stepper-form">
				${this.num("Geschwindigkeit", h.speed, (v) => set({ speed: Math.round(v) }), { unit: "VS/s", title: `Vorzeichen = Richtung zum Anschlag wie bei den Fahrt-Knöpfen (negativ = wie „zurück“); DIAG meldet erst ab etwa ${Math.ceil(DIAG_MIN_SPEED)} VS/s` })}
				${this.num("SGTHRS", h.sgThrs, (v) => set({ sgThrs: Math.max(0, Math.min(255, Math.round(v))) }), { min: 0, max: 255, title: "höher = empfindlicher" })}
				${this.num("Timeout", h.timeoutMs, (v) => set({ timeoutMs: Math.max(500, Math.min(65535, Math.round(v))) }), { min: 500, max: 65535, step: 500, unit: "ms", title: "länger als Hub / Geschwindigkeit + 1,1 s, mit Reserve" })}
			</div>
			${homingProblem(h) ? html`<p class="stp-bad">${homingProblem(h)}</p>`
				: Math.abs(h.speed) < DIAG_MIN_SPEED ? html`<p class="muted">Unter ${Math.ceil(DIAG_MIN_SPEED)} VS/s meldet DIAG keine Blockade: nur die UART-Abfrage hält an.</p>` : nothing}
			<p class="muted">Die Parameter gehören zu Stepper ${this.axis + 1}; „Speichern“ legt sie mit den Einstellungen im Flash ab.</p>
			<div class="stepper-actions">
				<button class="stp-primary" ?disabled=${!s || s.moving || s.homing || this.blocked} @click=${() => this.startHoming()}>⌂ Referenzfahrt starten</button>
				<button ?disabled=${!s || s.moving || s.homing || this.blocked} title="Wie die Referenzfahrt, aber ohne Stopp bei einer Blockade: SG_RESULT wird bis zum Timeout (oder Abbrechen) aufgezeichnet - zeigt den Wert im freien Lauf und am Anschlag. Danach ist die Achse nicht referenziert." @click=${() => this.startHoming(true)}>∿ Messfahrt</button>
				<button class="stepper-stop" ?disabled=${!s?.homing} @click=${() => this.stop()}>■ Abbrechen</button>
			</div>
			${this.renderTrace()}
			${this.renderLimits()}`;
	}

	private renderTrace() {
		const tr = this.trace && this.trace.axis === this.axis ? this.trace : null;
		const sum = tr ? traceSummary(tr.tMs, tr.sg, tr.sgThrs) : null;
		return html`
			<figure class="stepper-profile"><figcaption>SG_RESULT der letzten ${tr?.measure ? "Messfahrt" : "Referenzfahrt"} (ab Beginn der Blockade-Erkennung; rot: Schwelle 2·SGTHRS)${sum
				? ` - min ${sum.min}, max ${sum.max}, ${sum.firstStallMs === null ? "nie unter der Schwelle" : `erstmals unter der Schwelle nach ${(sum.firstStallMs / 1000).toFixed(2)} s`}`
				: " - noch keine"}</figcaption>
				<canvas id="c-trace"></canvas></figure>`;
	}

	private renderLimits() {
		const l = this.limits;
		const set = (c: Partial<stepper.Limits>) => (this.limits = { ...l, ...c });
		return html`
			<h4>Schutz der Fahrten</h4>
			<div class="stepper-form">
				${this.num("Hub", l.strokeFs, (v) => set({ strokeFs: Math.max(0, Math.min(65535, Math.round(v))) }), { min: 0, max: 65535, unit: "VS",
					title: "Weg zwischen den Anschlägen in Vollschritten (0: keine Software-Endlage). Nach der Referenzfahrt fahren Hand- und Register-Fahrten nur innerhalb des Hubs, von der Referenz-Seite aus" })}
				<label class="stepper-check" title="Meldet DIAG während der Konstantfahrt eine Blockade, stoppt die Fahrt sofort und die Achse ist nicht mehr referenziert. Beim Beschleunigen, Bremsen und unterhalb der Mindestgeschwindigkeit wird nicht ausgewertet. Standard: aus. Die Referenzfahrt ist davon unabhängig.">
					<input type="checkbox" .checked=${l.stallStop} @change=${(e: Event) => set({ stallStop: (e.target as HTMLInputElement).checked })} /> Blockade-Stopp bei Fahrten</label>
				${this.num("SGTHRS (Fahrten)", l.moveSgThrs, (v) => set({ moveSgThrs: Math.max(0, Math.min(255, Math.round(v))) }), { min: 0, max: 255,
					title: "Schwelle des Blockade-Stopps: Blockade bei SG_RESULT ≤ 2·SGTHRS; höher = empfindlicher. Die Referenzfahrt hat ihr eigenes SGTHRS" })}
				${this.num("Mindestgeschwindigkeit", l.moveMinFs, (v) => set({ moveMinFs: Math.max(20, Math.min(2000, Math.round(v))) }), { min: 20, max: 2000, unit: "VS/s",
					title: "Langsamere Fahrten werden nicht ausgewertet: SG_RESULT sinkt mit der Geschwindigkeit" })}
			</div>
			${stallStopHint(l.stallStop, l.moveMinFs, this.move.cruiseFs) ? html`<p class="muted">${stallStopHint(l.stallStop, l.moveMinFs, this.move.cruiseFs)}</p>` : nothing}
			<p class="muted">Gilt nach „Übernehmen“; „Speichern“ legt es im Flash ab.</p>`;
	}

	private renderSettings(t: stepper.TmcSettings) {
		const set = (c: Partial<stepper.TmcSettings>) => (this.settings = { ...t, ...c });
		const amps = (v: number) => `${(currentShare(v) * 100).toFixed(0)} % · ${rmsCurrentA(v).toFixed(2)} A`;
		const slider = (label: string, v: number, max: number, fmt: (v: number) => string, change: (v: number) => void, title: string) => html`
			<label class="stepper-slider" title=${title}><span>${label}</span>
				<input type="range" min="0" max=${max} .value=${String(v)} @input=${(e: Event) => change(Number((e.target as HTMLInputElement).value))} />
				<b>${v}</b><span class="muted">${fmt(v)}</span></label>`;
		const check = (label: string, v: boolean, change: (v: boolean) => void, title = "") => html`
			<label class="stepper-check" title=${title}><input type="checkbox" .checked=${v} @change=${(e: Event) => change((e.target as HTMLInputElement).checked)} /> ${label}</label>`;
		return html`
			<div class="stepper-settings">
				<fieldset><legend>Strom</legend>
					${slider("IRUN", t.irun, 31, amps, (v) => set({ irun: v }), "Fahrstrom: (IRUN+1)/32 von 1,92 A eff.")}
					${slider("IHOLD", t.ihold, 31, amps, (v) => set({ ihold: v }), "Haltestrom im Stillstand")}
					${slider("IHOLDDELAY", t.iholdDelay, 15, (v) => `${(v * delayUnitMs).toFixed(0)} ms/Stufe`, (v) => set({ iholdDelay: v }), "wie schnell der Strom auf IHOLD absinkt")}
					${slider("TPOWERDOWN", t.tpowerdown, 255, (v) => `${(v * delayUnitMs).toFixed(0)} ms`, (v) => set({ tpowerdown: v }), "Wartezeit nach dem Stillstand, bevor der Strom auf IHOLD absinkt (automatische Haltestromabsenkung)")}
				</fieldset>
				<fieldset><legend>Chopper</legend>
					<label class="stepper-check"><input type="radio" name="chop" .checked=${!t.spreadCycle} @change=${() => set({ spreadCycle: false })} /> StealthChop (leise)</label>
					<label class="stepper-check"><input type="radio" name="chop" .checked=${t.spreadCycle} @change=${() => set({ spreadCycle: true })} /> SpreadCycle (kräftig, hörbar)</label>
					${this.num("TPWMTHRS", t.tpwmThrs, (v) => set({ tpwmThrs: Math.max(0, Math.round(v)) }), { min: 0, title: `StealthChop nur unterhalb dieser Geschwindigkeit (TSTEP-Wert; 0 = immer). ${tstepOf(100)} ≈ 100 VS/s` })}
					${check("pwm_autoscale", t.pwmAutoscale, (v) => set({ pwmAutoscale: v }), "StealthChop regelt den Strom selbst")}
					${check("pwm_autograd", t.pwmAutograd, (v) => set({ pwmAutograd: v }), "StealthChop passt die Steigung an die Geschwindigkeit an")}
					<label class="stepper-field"><span>Mikroschritte</span><select @change=${(e: Event) => set({ microsteps: Number((e.target as HTMLSelectElement).value) })}>
						${MICROSTEPS.map((m) => html`<option value=${m} ?selected=${m === t.microsteps}>${m}</option>`)}</select></label>
				</fieldset>
				<fieldset><legend>StallGuard / CoolStep</legend>
					${this.num("TCOOLTHRS", t.tcoolThrs, (v) => set({ tcoolThrs: Math.max(0, Math.round(v)) }), { min: 0, title: "CoolStep und Stall-Ausgang oberhalb dieser Geschwindigkeit (TSTEP ≤ TCOOLTHRS)" })}
					${check("CoolStep (lastabhängiger Strom)", t.coolStep, (v) => set({ coolStep: v }))}
					${t.coolStep ? html`
						${slider("SEMIN", t.semin, 15, (v) => `< ${v * 32}`, (v) => set({ semin: Math.max(1, v) }), "unterhalb SEMIN·32 steigt der Strom")}
						${slider("SEMAX", t.semax, 15, (v) => `> ${(t.semin + v + 1) * 32}`, (v) => set({ semax: v }), "oberhalb (SEMIN+SEMAX+1)·32 sinkt er")}
						${slider("SEUP", t.seup, 3, (v) => `+${2 ** v}`, (v) => set({ seup: v }), "Stromschritt nach oben")}
						${slider("SEDN", t.sedn, 3, (v) => `${[32, 8, 2, 1][v]} SG/Schritt`, (v) => set({ sedn: v }), "Tempo nach unten")}
						${check("SEIMIN: Minimum 1/4 statt 1/2 IRUN", t.seimin, (v) => set({ seimin: v }))}` : nothing}
				</fieldset>
			</div>
			<div class="stepper-actions">
				<button class="stp-primary" ?disabled=${this.busy} @click=${() => this.apply()}>Übernehmen</button>
				<button ?disabled=${this.busy} title="Werte dieser Achse (Einstellungen, Profil, Referenzfahrt) übernehmen und im Flash speichern" @click=${() => this.save()}>Speichern</button>
				<button ?disabled=${this.busy} title="Gespeicherte Werte dieser Achse löschen, Firmware-Defaults sofort anwenden" @click=${() => this.resetToDefaults()}>Firmware-Defaults</button>
				${this.savedChip()}
			</div>
			<p class="muted">Mikroschritte ändern verschiebt den Maßstab der Position: danach neu referenzieren.</p>`;
	}

	/** Whether the axis runs on saved values or on the firmware defaults (after a restart). */
	private savedChip() {
		const [cls, text] = this.unsaved ? ["chip-warn", "geändert, nicht gespeichert"]
			: this.stored ? ["chip-ok", "gespeicherte Werte"] : ["", "Firmware-Defaults"];
		const after = this.stored ? "gespeicherten Werten" : "den Firmware-Defaults";
		return html`<span class="chip ${cls}" title="Nach einem Neustart läuft die Achse mit ${after}">${text}</span>`;
	}

	/** The tuning guide (English, static) with a small SGTHRS calculator. */
	private renderHelp() {
		const suggestion = sgThrsSuggestion(this.sgFree, this.sgStall);
		const canUse = this.sgFree > this.sgStall;
		return html`
			<p>The homing drives the motor with the TMC2209's internal step generator (VACTUAL) towards the end stop until StallGuard4
				reports a stall. Sequence: it first backs off for 800 ms (away from the stop), then drives towards the stop; for the first
				300 ms StallGuard is ignored (the motor accelerates). A stall is detected when <b>SG_RESULT ≤ 2 · SGTHRS</b>, either by the
				DIAG line (interrupt, revisions 2/3) or by polling SG_RESULT over UART every 5 ms. During the homing TCOOLTHRS is 450, so DIAG
				only reports a stall above about ${Math.ceil(DIAG_MIN_SPEED)} full steps/s; below that only the UART poll stops the motor.
				The homing uses its own SGTHRS, speed and timeout, kept per axis; the homing after every start uses the saved values of
				the axis, exactly like a homing started on this page.</p>
			<p><b>Direction.</b> The sign of the homing speed is the direction of the manual move buttons: negative = the way
				“zurück” (negative steps) goes, positive = “vorwärts”. The homing first backs off the other way, then drives in the
				direction of the sign into the end stop. After the homing that end stop is position 0, so the positions of the axis grow
				away from it (negative speed: positive positions). Example lead screw: “vorwärts” moves the slide towards the motor;
				speed −250 homes at the end away from the motor.</p>
			<p><b>Current.</b> RMS run current = (IRUN + 1) / 32 · 1.92 A (Rsense 100 mΩ). Examples: IRUN 6 = 0.42 A, 7 = 0.48 A,
				9 = 0.60 A, 12 = 0.78 A, 20 = 1.26 A.</p>
			<p><b>What SG_RESULT depends on.</b> SG_RESULT measures the back-EMF the motor still produces against the load: high in free
				running, dropping towards 0 when the motor is blocked. The back-EMF grows with speed and with the motor's size, so small motors
				(NEMA11) and slow motion (lead screws) give low values and a small gap between free running and stall. Too much current makes
				the motor stiff: the drop at the end stop gets small and the stall is detected late or not at all (the motor rattles). Too little
				current lets the motor stall mid-stroke on friction.</p>
			<p><b>Tuning procedure</b></p>
			<ol>
				<li>Set IRUN to about 70–80 % of the motor's rated current (NEMA11 28HB30-401A, 0.6 A: IRUN 6–7, never above 9) and press
					“Übernehmen”.</li>
				<li>Switch on manual control and move mid-stroke at the homing speed: cruise speed = homing speed in full steps/s (the page
					multiplies by the micro steps). Read SG_RESULT in the live view: <b>SG_free</b>.</li>
				<li>Move slowly into the end stop at the same speed and read the lowest SG_RESULT while the motor is blocked: <b>SG_stall</b>.</li>
				<li>Set <b>SGTHRS ≈ (SG_free + SG_stall) / 4</b>: then 2 · SGTHRS lies halfway between the two values.</li>
				<li>Run the homing. If it reports “gefunden” mid-stroke, lower SGTHRS. If it runs into the timeout or the motor rattles at the
					stop, raise SGTHRS or lower IRUN by 1.</li>
				<li>Timeout &gt; stroke / speed + back-off + margin. Example: lead screw with 12 mm lead (two-start, 6 mm pitch),
					200 full steps per revolution: 250 full steps/s = 15 mm/s, 100 mm ≈ 7 s; the back-off (800 ms) covers about 12 mm;
					20 s leaves ample margin. Use the lead (travel per revolution), not the pitch: on a multi-start screw the lead is the pitch
					times the number of starts. Check it: 200 full steps must move the slide by exactly one lead.
				GT2 belt drive with a 20-tooth pulley (40 mm per revolution): 200 full steps/s = 40 mm/s, 450 mm ≈ 11 s (16 teeth: 14 s),
				so 20 s.</li>
				<li>Homing speed at least about 110 full steps/s (DIAG); faster gives more back-EMF and a clearer signal, but hits the stop
					harder.</li>
				<li>Press “Speichern”: the values of this axis are stored in the flash and used for the homing after every start.
					“Firmware-Defaults” erases them again.</li>
			</ol>
			<p><b>Stall stop for moves.</b> “Blockade-Stopp bei Fahrten” is separate from the homing and off by default. When it is on, a
				stall on DIAG stops a move at once and the axis is no longer referenced. It has its own SGTHRS and a minimum speed, because
				SG_RESULT falls with the speed: a threshold that suits 400 full steps/s reports stalls at 250 full steps/s with nothing
				in the way. It only watches the constant-speed part of a move, from 200 ms after the ramp on; accelerating, braking, moves too
				short to reach the cruise speed and moves slower than the minimum speed are ignored. To set it up: move at the slowest
				speed you want to watch, read the lowest SG_RESULT in free running, set the minimum speed to that speed and SGTHRS so
				that 2 · SGTHRS stays clearly below that reading.</p>
			<div class="stepper-form">
				${this.num("SG_free", this.sgFree, (v) => (this.sgFree = Math.max(0, Math.round(v))), { min: 0, max: 510 })}
				${this.num("SG_stall", this.sgStall, (v) => (this.sgStall = Math.max(0, Math.round(v))), { min: 0, max: 510 })}
				<span>SGTHRS ≈ <b>${canUse ? suggestion : "-"}</b></span>
				<button ?disabled=${!canUse} @click=${() => (this.home = { ...this.home, sgThrs: suggestion })}>Use for the homing</button>
			</div>`;
	}
}

/** Sent with a read before the axis' values are known (the firmware ignores it; its defaults per axis live in
 *  src/features/steppers/axis_config.hpp, not here). */
const PLACEHOLDER_SETTINGS: stepper.TmcSettings = {
	irun: 0, ihold: 0, iholdDelay: 0, tpowerdown: 0, spreadCycle: false, tpwmThrs: 0, pwmAutoscale: true, pwmAutograd: true, microsteps: 16,
	sgThrs: 0, tcoolThrs: 0, coolStep: false, semin: 0, semax: 0, seup: 0, sedn: 0, seimin: false,
};

declare global {
	interface HTMLElementTagNameMap {
		"stepper-lab-app": StepperLabApp;
	}
}
