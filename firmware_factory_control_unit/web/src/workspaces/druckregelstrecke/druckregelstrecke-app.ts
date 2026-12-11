// Druckregelstrecke: the pneumatic test rig (compressor -> pressure vessel -> 3 valves -> consumers,
// schema/register_map/Motor.cs, Pressure.cs, Valve.cs) with the four modes of docs/druckregelstrecke-modes.md
// (free experiment, characteristic, step response, closed loop). Like roarm-teach-app.ts mounts the WebGL view,
// this app mounts the SVG schematic of druckregelstrecke-view.ts; it stays visible and operable in every mode
// (valves by click, compressor by its panel), below it the mode's own evaluation/operation UI. All mode state
// (characteristic points, step recording and result, controller settings) lives here at app level, so the step
// response's design assistant can hand its result to the closed-loop mode.
//
// A direct-operation page (core/direct-operation.ts): it writes the compressor and valve registers itself, which
// only works while the fieldbus is the control source.
//
// Two data sources: the register poll (1 Hz) drives the schematic; pneumatics.PressureControlFeedback, the answer
// to the PressureControlFeedbackRequest this page sends every 500 ms while it is shown (the device sends it to
// nobody else; schema/best_binary_buffers/pneumatics.cs), feeds the trend buffer,
// the characteristic's running maximum, the step recording and the client-side controller - 1 Hz would be too
// coarse for those.
import { LitElement, html } from "lit";
import { customElement, state, query } from "lit/decorators.js";
import "./druckregelstrecke.css";
import { pneumatics } from "../../../generated/ws-protocol.ts";
import { fetchRegisters, register, regValue, type RegisterValues } from "../../core/registers.ts";
import { Poller } from "../../core/poller.ts";
import { DirectOperation } from "../../core/direct-operation.ts";
import { registerWsProtocolListener, sendBinary, type WsProtocolListener } from "../../core/ws-client.ts";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { createDruckregelstreckeView, type DruckregelstreckeViewHandles, type ValveIndex } from "./druckregelstrecke-view.ts";
import { drawTrendChart, drawCharacteristicChart, type TrendSample, type CharacteristicCurve } from "./druckregelstrecke-charts.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { SERIES } from "@klaus-liebler/ui-shell/ui/colors.ts";
import type { IconName } from "@klaus-liebler/ui-shell/shell/icons.ts";
import {
	PidController,
	designController,
	type ControllerSettings,
	type ControllerType,
	type StepResponseParameters,
	type DesignMethod,
	type DesignMethodChoice,
	type TSummeVariant,
	type ChrOvershoot,
	type ChrBehavior,
} from "./druckregelstrecke-controller.ts";

const CONTROLLER_CYCLE_MS = 500;
const TREND_WINDOW_SEC = 60;
const CURVE_PALETTE = SERIES;

type Mode = "free" | "kennlinie" | "sprung" | "regler";
type SprungPhase = "idle" | "before" | "stepped" | "analyzed";

const PRESSURE_REG = register("PRESSURE_RAW");
const COMPRESSOR_PWM_REG = register("COMPRESSOR_PWM");
const VALVE_REGS = [register("VALVE1"), register("VALVE2"), register("VALVE3")] as const;

// The power used when the compressor is switched on again with the panel's toggle - without it, "off"
// (power 0) followed by "on" would switch on with power 0.
const DEFAULT_COMPRESSOR_PWM_ON = 500;

function valveComboKey(p: pneumatics.PressureControlFeedback.Payload): string {
	return `${p.valve1Open ? 1 : 0}${p.valve2Open ? 1 : 0}${p.valve3Open ? 1 : 0}`;
}

function valveComboLabel(key: string): string {
	const [v1, v2, v3] = key;
	const s = (c: string) => (c === "1" ? "auf" : "zu");
	return `V1 ${s(v1)} / V2 ${s(v2)} / V3 ${s(v3)}`;
}

@customElement("druckregelstrecke-app")
export class DruckregelstreckeApp extends LitElement implements WorkspaceApp, WsProtocolListener {
	/** The state goes to the application's status bar (shell/status-bar.ts), not into the page. */
	protected willUpdate(): void {
		setAppStatus(this, this.direct.error ? { text: this.direct.error, kind: "error" } : this.poller.status("Lade Messwerte …"));
		const mode = (m: Mode, label: string, ic: IconName) => ({ id: `mode-${m}`, label, icon: ic, active: this.mode === m, run: () => this.selectMode(m) });
		setAppRibbon(this, [
			{ id: "experiment", label: "Experiment", groups: [
				{ label: "Betriebsart", commands: [
					mode("free", "Freies Experiment", "chart"), mode("kennlinie", "Kennlinie", "pressure"),
					mode("sprung", "Sprung­antwort", "step-into"), mode("regler", "Regler­betrieb", "build"),
				] },
				{ label: "Kennlinie", commands: [
					{ id: "point", label: "Punkt übernehmen", icon: "add", disabled: this.mode !== "kennlinie" || !this.latestFeedback,
						title: "Den aktuellen Betriebspunkt (Kompressorleistung, Höchstdruck) in die Kennlinie übernehmen", run: () => this.commitKennlinePoint() },
				] },
				{ label: "Sprungantwort", commands: [
					{ id: "sprung-start", label: "Vorbereiten", icon: "run", size: "small", disabled: this.mode !== "sprung", title: "Kompressor auf den Vorher-Wert", run: () => this.sprungStart() },
					{ id: "sprung-jump", label: "Sprung", icon: "step-out", size: "small", disabled: this.mode !== "sprung" || this.sprungPhase !== "before", title: "Sprung auf den Nachher-Wert, Aufzeichnung startet", run: () => this.sprungJump() },
					{ id: "sprung-end", label: "Auswerten", icon: "chart", size: "small", disabled: this.mode !== "sprung" || this.sprungPhase !== "stepped", title: "Kompressor aus, Ks/Tu/T bestimmen", run: () => this.sprungEndAndAnalyze() },
					{ id: "design", label: "Entwurf übernehmen", icon: "apply", disabled: !this.sprungResult, title: "Die entworfenen Reglerparameter übernehmen (Reglerbetrieb)", run: () => this.applyDesignResult() },
				] },
				{ label: "Regler", commands: [
					{ id: "regler", label: this.reglerOn ? "Regler aus" : "Regler ein", icon: this.reglerOn ? "stop" : "run", active: this.reglerOn,
						disabled: this.mode !== "regler", run: () => this.toggleRegler(!this.reglerOn) },
				] },
			] },
		]);
	}

	protected createRenderRoot() {
		return this;
	}

	@query(".druckregel-view-container") private viewContainer!: HTMLDivElement;
	private view: DruckregelstreckeViewHandles | null = null;

	@query(".trend-canvas") private trendCanvas?: HTMLCanvasElement;
	@query(".characteristic-canvas") private kennlinieCanvas?: HTMLCanvasElement;

	@state() private values: RegisterValues = { holding: [], input: [] };
	@state() private mode: Mode = "free";

	private readonly poller = new Poller(this, () => this.poll(), 1000);
	private readonly direct = new DirectOperation(this, () => this.poller.refresh());
	private lastNonZeroPwm = DEFAULT_COMPRESSOR_PWM_ON;

	// --- Gemeinsame Messwert-Quelle (pneumatics.PressureControlFeedback, s. Dateikommentar) ---
	private unregisterWsListener: (() => void) | null = null;
	private feedbackRequestHandle?: ReturnType<typeof setInterval>;
	private latestFeedback: pneumatics.PressureControlFeedback.Payload | null = null;
	private trendSamples: TrendSample[] = [];

	// --- Kennlinie ---
	@state() private kennlinieCurves: Map<string, { compressorPermille: number; maxPressureRaw: number }[]> = new Map();
	private kennlinieComboOrder: string[] = [];
	private kennlinieTrackingKey: string | null = null;
	@state() private kennlinieRunningMaxRaw = 0;

	// --- Sprungantwort ---
	@state() private sprungPhase: SprungPhase = "idle";
	@state() private sprungBeforePermille = 0;
	@state() private sprungAfterPermille = 500;
	private sprungRecording: { t: number; pressureRaw: number }[] | null = null;
	private sprungJumpAtMs = 0;
	@state() private sprungResult: StepResponseParameters | null = null;
	@state() private designChoice: DesignMethodChoice = {
		method: "t-summe",
		controllerType: "PID",
		tSummeVariant: "normal",
		chrOvershoot: "0",
		chrBehavior: "fuehrung",
	};

	// --- Controller mode --- Default Kp/Tn/Tv from the T-sum rule (normal setting, PID) with the EXPECTED plant
	// parameters named in docs/druckregelstrecke-modes.md (Tu≈3s, T≈10s) and Ks=1 as a neutral placeholder -
	// only a starting point, meant to be overwritten as soon as a real step response including Ks has been
	// measured and applied.
	@state() private sollwertRaw = 2048;
	@state() private reglerOn = false;
	@state() private reglerSettings: ControllerSettings = { type: "PID", arbeitspunktPermille: 300, kp: 1, tnSec: 8.58, tvSec: 2.17 };
	private controller: PidController | null = null;
	private reglerIntervalHandle?: ReturnType<typeof setInterval>;
	private lastControllerTickMs = 0;

	onShow(): void {
		this.ensureView();
		this.poller.start();
		this.unregisterWsListener = registerWsProtocolListener(pneumatics.NAMESPACE_ID, this);
		const request = () => sendBinary(pneumatics.PressureControlFeedbackRequest.encode({}, 0));
		request();
		this.feedbackRequestHandle = setInterval(request, CONTROLLER_CYCLE_MS);
	}

	onHide(): void {
		this.poller.stop();
		clearInterval(this.feedbackRequestHandle);
		this.feedbackRequestHandle = undefined;
		this.unregisterWsListener?.();
		this.unregisterWsListener = null;
		// Safety shutdown: a running client-side control loop must not keep running invisibly just because the page
		// is not shown at the moment.
		if (this.reglerOn) this.toggleRegler(false);
	}

	protected firstUpdated(): void {
		this.ensureView();
	}

	private ensureView(): void {
		if (this.view || !this.viewContainer) return;
		this.view = createDruckregelstreckeView(this.viewContainer, {
			onValveClick: (index) => this.toggleValve(index),
			onCompressorToggle: () => this.toggleCompressor(),
			onCompressorPowerChange: (promille) => this.setCompressorPower(promille),
		});
		this.pushStateToView();
	}

	private async poll(): Promise<void> {
		this.values = await fetchRegisters();
		const pwm = regValue(this.values, COMPRESSOR_PWM_REG);
		if (pwm) this.lastNonZeroPwm = pwm;
		await this.direct.refresh();
	}

	private pushStateToView(): void {
		if (!this.view) return;
		this.view.setState({
			pressureRaw: regValue(this.values, PRESSURE_REG) ?? 0,
			valveOpen: VALVE_REGS.map((reg) => (regValue(this.values, reg) ?? 0) !== 0) as [boolean, boolean, boolean],
			compressorPwmPromille: regValue(this.values, COMPRESSOR_PWM_REG) ?? 0,
		});
	}

	// WsProtocolListener for the pneumatics namespace - registered only between onShow() and onHide().
	onWsMessage(messageTypeId: number, view: DataView): void {
		switch (messageTypeId) {
			case pneumatics.PressureControlFeedback.TYPE_ID:
				this.onPressureFeedback(pneumatics.PressureControlFeedback.decode(view, 0));
				return;
			default:
				console.debug(`WebSocket: unbekannte pneumatics-Nachricht typeId=${messageTypeId}`);
		}
	}

	// Central sink for EVERY incoming pneumatics.PressureControlFeedback tick (500ms) - feeds the trend ring
	// buffer, the characteristic-curve running maximum, the step response recording and (via
	// this.latestFeedback) the control loop, see the file comment.
	private onPressureFeedback(payload: pneumatics.PressureControlFeedback.Payload): void {
		this.latestFeedback = payload;
		const now = Date.now();
		this.trendSamples.push({ t: now, pressureRaw: payload.pressureRaw, compressorPermille: payload.compressorPwmPermille });
		const cutoff = now - TREND_WINDOW_SEC * 1000;
		while (this.trendSamples.length > 0 && this.trendSamples[0].t < cutoff) this.trendSamples.shift();

		if (this.mode === "kennlinie") {
			const trackingKey = `${valveComboKey(payload)}@${payload.compressorPwmPermille}`;
			if (this.kennlinieTrackingKey !== trackingKey) {
				this.kennlinieTrackingKey = trackingKey;
				this.kennlinieRunningMaxRaw = payload.pressureRaw;
			} else {
				this.kennlinieRunningMaxRaw = Math.max(this.kennlinieRunningMaxRaw, payload.pressureRaw);
			}
		}

		if (this.sprungRecording) {
			this.sprungRecording.push({ t: now - this.sprungJumpAtMs, pressureRaw: payload.pressureRaw });
		}

		this.requestUpdate();
	}

	protected updated(): void {
		this.pushStateToView();
		if (this.trendCanvas) {
			drawTrendChart(this.trendCanvas, this.trendSamples, Date.now(), TREND_WINDOW_SEC, this.mode === "regler" ? this.sollwertRaw : undefined);
		}
		if (this.kennlinieCanvas) {
			drawCharacteristicChart(this.kennlinieCanvas, this.kennlinieCurvesForChart());
		}
	}

	private toggleValve(index: ValveIndex): void {
		const reg = VALVE_REGS[index];
		const current = regValue(this.values, reg) ?? 0;
		void this.direct.write(reg, current !== 0 ? 0 : 1);
	}

	private toggleCompressor(): void {
		const current = regValue(this.values, COMPRESSOR_PWM_REG) ?? 0;
		const next = current !== 0 ? 0 : this.lastNonZeroPwm;
		void this.direct.write(COMPRESSOR_PWM_REG, next);
	}

	private setCompressorPower(promille: number): void {
		void this.direct.write(COMPRESSOR_PWM_REG, promille);
	}

	private selectMode(mode: Mode): void {
		this.mode = mode;
		this.kennlinieTrackingKey = null;
	}

	// --- Kennlinie -----------------------------------------------------------------------

	private kennlinieCurvesForChart(): CharacteristicCurve[] {
		return this.kennlinieComboOrder.map((key, i) => ({
			label: valveComboLabel(key),
			color: CURVE_PALETTE[i % CURVE_PALETTE.length],
			points: (this.kennlinieCurves.get(key) ?? []).map((p) => ({ compressorPermille: p.compressorPermille, maxPressureRaw: p.maxPressureRaw })),
		}));
	}

	private commitKennlinePoint(): void {
		if (!this.latestFeedback) return;
		const key = valveComboKey(this.latestFeedback);
		if (!this.kennlinieComboOrder.includes(key)) this.kennlinieComboOrder = [...this.kennlinieComboOrder, key];
		const pwm = this.latestFeedback.compressorPwmPermille;
		const points = [...(this.kennlinieCurves.get(key) ?? [])];
		const idx = points.findIndex((p) => p.compressorPermille === pwm);
		const point = { compressorPermille: pwm, maxPressureRaw: this.kennlinieRunningMaxRaw };
		if (idx >= 0) points[idx] = point;
		else points.push(point);
		const next = new Map(this.kennlinieCurves);
		next.set(key, points);
		this.kennlinieCurves = next;
	}

	// --- Sprungantwort ---------------------------------------------------------------------

	private sprungStart(): void {
		void this.direct.write(COMPRESSOR_PWM_REG, this.sprungBeforePermille);
		this.sprungPhase = "before";
		this.sprungRecording = null;
		this.sprungResult = null;
	}

	private sprungJump(): void {
		void this.direct.write(COMPRESSOR_PWM_REG, this.sprungAfterPermille);
		this.sprungJumpAtMs = Date.now();
		this.sprungRecording = [];
		this.sprungPhase = "stepped";
	}

	// Dead time: first noticeable deviation from the value before the step (threshold: 2% of the total movement,
	// at least 20 counts noise margin). Time constant: 63% time MINUS the dead time - measured from the end of
	// the dead time (standard convention for the time constant of a PT1 element: for a pure exponential response
	// y(t)=K(1-e^(-t/T)), 63.2% of the final value is reached after exactly T; t=0 is the moment the response
	// starts to react at all, i.e. AFTER the dead time). See also the StepResponseParameters comment in
	// druckregelstrecke-controller.ts for the subsequent assumption T≈Tg (inflection tangent balance time) for
	// Chien-Hrones-Reswick.
	private sprungEndAndAnalyze(): void {
		void this.direct.write(COMPRESSOR_PWM_REG, 0);
		const recording = this.sprungRecording;
		this.sprungRecording = null;
		this.sprungPhase = "analyzed";
		if (!recording || recording.length < 4) {
			this.sprungResult = null;
			return;
		}
		const before = recording[0].pressureRaw;
		const after = recording[recording.length - 1].pressureRaw;
		const totalMovement = after - before;
		const deltaPermille = this.sprungAfterPermille - this.sprungBeforePermille;
		if (totalMovement === 0 || deltaPermille === 0) {
			this.sprungResult = null;
			return;
		}
		const ks = totalMovement / deltaPermille;

		const threshold = Math.max(20, Math.abs(totalMovement) * 0.02);
		const deadTimeSample = recording.find((s) => Math.abs(s.pressureRaw - before) >= threshold);
		const tuSec = deadTimeSample ? deadTimeSample.t / 1000 : 0;

		const target63 = before + 0.63 * totalMovement;
		const sample63 = totalMovement >= 0 ? recording.find((s) => s.pressureRaw >= target63) : recording.find((s) => s.pressureRaw <= target63);
		const t63Sec = sample63 ? sample63.t / 1000 : 0;

		this.sprungResult = { ks, tuSec: Math.max(0.1, tuSec), tSec: Math.max(0.1, t63Sec - tuSec) };
	}

	private applyDesignResult(): void {
		if (!this.sprungResult) return;
		const result = designController(this.sprungResult, this.designChoice);
		if (!result) return;
		// Round to a sensible display precision - result.kp/tnSec/tvSec otherwise have the full floating point
		// precision of the formula, which would only be unreadable in the number fields.
		this.reglerSettings = {
			type: this.designChoice.controllerType,
			arbeitspunktPermille: this.reglerSettings.arbeitspunktPermille,
			kp: Math.round(result.kp * 10000) / 10000,
			tnSec: Math.round(result.tnSec * 1000) / 1000,
			tvSec: Math.round(result.tvSec * 1000) / 1000,
		};
		this.mode = "regler";
	}

	// --- Reglerbetrieb ---------------------------------------------------------------------

	private toggleRegler(on: boolean): void {
		this.reglerOn = on;
		if (this.reglerIntervalHandle) {
			clearInterval(this.reglerIntervalHandle);
			this.reglerIntervalHandle = undefined;
		}
		if (on) {
			this.controller = new PidController(this.reglerSettings);
			this.controller.reset();
			this.lastControllerTickMs = Date.now();
			this.reglerIntervalHandle = setInterval(() => this.reglerTick(), CONTROLLER_CYCLE_MS);
		} else {
			this.controller = null;
			void this.direct.write(COMPRESSOR_PWM_REG, 0);
		}
	}

	private reglerTick(): void {
		if (!this.controller || !this.latestFeedback) return;
		const now = Date.now();
		const dtSec = (now - this.lastControllerTickMs) / 1000;
		this.lastControllerTickMs = now;
		const output = this.controller.step(this.sollwertRaw, this.latestFeedback.pressureRaw, dtSec);
		void this.direct.write(COMPRESSOR_PWM_REG, output, false);
	}

	private updateReglerSettings(patch: Partial<ControllerSettings>): void {
		this.reglerSettings = { ...this.reglerSettings, ...patch };
		this.controller?.updateSettings(this.reglerSettings);
	}

	// --- Rendering ---------------------------------------------------------------------------

	private renderFreeMode() {
		return html`
			<div class="panel-section">
				<div class="panel-label">Verlauf der letzten 60 Sekunden</div>
				<canvas class="trend-canvas druckregel-trend-canvas"></canvas>
			</div>
		`;
	}

	private renderKennlinieMode() {
		const combo = this.latestFeedback ? valveComboLabel(valveComboKey(this.latestFeedback)) : "–";
		const pwm = this.latestFeedback?.compressorPwmPermille ?? 0;
		return html`
			<div class="panel-section">
				<div class="panel-label">Aktueller Betriebspunkt</div>
				<div>${combo} — Kompressor ${pwm} ‰</div>
				<div class="panel-label">Beobachtetes Maximum seit letzter Änderung</div>
				<div class="druckregel-pressure-readout">${this.kennlinieRunningMaxRaw} / 4095</div>
				<button @click=${() => this.commitKennlinePoint()}>Wert in Kennliniendiagramm übernehmen</button>
			</div>
			<div class="panel-section">
				<div class="panel-label">Kennfeld (max. Druck über Kompressorleistung, je Ventilkombination)</div>
				<canvas class="characteristic-canvas druckregel-trend-canvas"></canvas>
			</div>
		`;
	}

	private renderSprungMode() {
		const r = this.sprungResult;
		const design = r ? designController(r, this.designChoice) : null;
		return html`
			<div class="panel-section">
				<div class="panel-label">Sprung definieren</div>
				<div class="druckregel-control-row">
					<label>Vorher (‰) <input class="panel-input" type="number" min="0" max="1000" .value=${String(this.sprungBeforePermille)}
						@change=${(e: Event) => (this.sprungBeforePermille = Number((e.target as HTMLInputElement).value))} /></label>
					<label>Nachher (‰) <input class="panel-input" type="number" min="0" max="1000" .value=${String(this.sprungAfterPermille)}
						@change=${(e: Event) => (this.sprungAfterPermille = Number((e.target as HTMLInputElement).value))} /></label>
				</div>
				<div class="druckregel-control-row">
					<button @click=${() => this.sprungStart()} ?disabled=${this.sprungPhase === "stepped"}>Start</button>
					<button @click=${() => this.sprungJump()} ?disabled=${this.sprungPhase !== "before"}>Sprung!</button>
					<button @click=${() => this.sprungEndAndAnalyze()} ?disabled=${this.sprungPhase !== "stepped"}>Ende und Analyse</button>
				</div>
			</div>

			<div class="panel-section">
				<div class="panel-label">Verlauf der letzten 60 Sekunden</div>
				<canvas class="trend-canvas druckregel-trend-canvas"></canvas>
			</div>

			${r
				? html`
						<div class="panel-section">
							<div class="panel-label">Analyseergebnis</div>
							<div>Totzeit T_t ≈ ${r.tuSec.toFixed(2)} s -- Zeitkonstante T ≈ ${r.tSec.toFixed(2)} s -- K_S ≈ ${r.ks.toFixed(3)} Counts/‰</div>

							<div class="panel-label">Regler-Entwurfs-Assistent</div>
							<div class="druckregel-control-row">
								<label>Verfahren
									<select @change=${(e: Event) => (this.designChoice = { ...this.designChoice, method: (e.target as HTMLSelectElement).value as DesignMethod })}>
										<option value="t-summe" ?selected=${this.designChoice.method === "t-summe"}>T-Summen-Regel</option>
										<option value="chr" ?selected=${this.designChoice.method === "chr"}>Chien-Hrones-Reswick</option>
									</select>
								</label>
								<label>Reglertyp
									<select @change=${(e: Event) => (this.designChoice = { ...this.designChoice, controllerType: (e.target as HTMLSelectElement).value as ControllerType })}>
										<option value="P" ?selected=${this.designChoice.controllerType === "P"}>P</option>
										<option value="PI" ?selected=${this.designChoice.controllerType === "PI"}>PI</option>
										<option value="PID" ?selected=${this.designChoice.controllerType === "PID"}>PID</option>
									</select>
								</label>
								${this.designChoice.method === "t-summe"
									? html`
											<label>Einstellung
												<select @change=${(e: Event) => (this.designChoice = { ...this.designChoice, tSummeVariant: (e.target as HTMLSelectElement).value as TSummeVariant })}>
													<option value="normal" ?selected=${this.designChoice.tSummeVariant === "normal"}>normal</option>
													<option value="schnell" ?selected=${this.designChoice.tSummeVariant === "schnell"}>schnell</option>
												</select>
											</label>
										`
									: html`
											<label>Überschwingen
												<select @change=${(e: Event) => (this.designChoice = { ...this.designChoice, chrOvershoot: (e.target as HTMLSelectElement).value as ChrOvershoot })}>
													<option value="0" ?selected=${this.designChoice.chrOvershoot === "0"}>0% (aperiodisch)</option>
													<option value="20" ?selected=${this.designChoice.chrOvershoot === "20"}>20%</option>
												</select>
											</label>
											<label>Verhalten
												<select @change=${(e: Event) => (this.designChoice = { ...this.designChoice, chrBehavior: (e.target as HTMLSelectElement).value as ChrBehavior })}>
													<option value="fuehrung" ?selected=${this.designChoice.chrBehavior === "fuehrung"}>Führungsverhalten</option>
													<option value="stoerung" ?selected=${this.designChoice.chrBehavior === "stoerung"}>Störverhalten</option>
												</select>
											</label>
										`}
							</div>
							${design
								? html`
										<div>Ergebnis: K_P = ${design.kp.toFixed(3)}${design.tnSec > 0 ? html`, T_N = ${design.tnSec.toFixed(2)} s` : ""}${design.tvSec > 0 ? html`, T_V = ${design.tvSec.toFixed(2)} s` : ""}</div>
										<button @click=${() => this.applyDesignResult()}>Werte übernehmen → Reglerbetrieb</button>
									`
								: html`<div class="status-text status-warning">Entwurfsverfahren für diese Reglertyp-Kombination nicht anwendbar.</div>`}
						</div>
					`
				: this.sprungPhase === "analyzed"
					? html`<div class="panel-section status-text status-error">Aufzeichnung zu kurz/unbrauchbar -- bitte Sprung wiederholen.</div>`
					: ""}
		`;
	}

	private renderReglerMode() {
		const s = this.reglerSettings;
		return html`
			<div class="panel-section">
				<div class="panel-label">Regler</div>
				<div class="druckregel-control-row">
					<label class="toggle-switch">
						<input id="regler-onoff-toggle" type="checkbox" .checked=${this.reglerOn} @change=${(e: Event) => this.toggleRegler((e.target as HTMLInputElement).checked)} />
						<span class="toggle-slider-track"></span>
					</label>
					<span>${this.reglerOn ? "Regler ein" : "Regler aus"}</span>
				</div>

				<div class="druckregel-control-row">
					<label>Sollwert (Rohwert) <input class="panel-input" type="number" min="0" max="4095" .value=${String(this.sollwertRaw)}
						@change=${(e: Event) => (this.sollwertRaw = Number((e.target as HTMLInputElement).value))} /></label>
					<label>Reglertyp
						<select @change=${(e: Event) => this.updateReglerSettings({ type: (e.target as HTMLSelectElement).value as ControllerType })}>
							<option value="P" ?selected=${s.type === "P"}>P</option>
							<option value="PI" ?selected=${s.type === "PI"}>PI</option>
							<option value="PID" ?selected=${s.type === "PID"}>PID</option>
						</select>
					</label>
				</div>
				<div class="druckregel-control-row">
					<label>Arbeitspunkt (‰) <input class="panel-input" type="number" min="0" max="1000" .value=${String(s.arbeitspunktPermille)}
						@change=${(e: Event) => this.updateReglerSettings({ arbeitspunktPermille: Number((e.target as HTMLInputElement).value) })} /></label>
					<label>K_P <input class="panel-input" type="number" step="0.01" .value=${String(s.kp)}
						@change=${(e: Event) => this.updateReglerSettings({ kp: Number((e.target as HTMLInputElement).value) })} /></label>
					${s.type !== "P"
						? html`<label>T_N (s) <input class="panel-input" type="number" step="0.1" .value=${String(s.tnSec)}
								@change=${(e: Event) => this.updateReglerSettings({ tnSec: Number((e.target as HTMLInputElement).value) })} /></label>`
						: ""}
					${s.type === "PID"
						? html`<label>T_V (s) <input class="panel-input" type="number" step="0.1" .value=${String(s.tvSec)}
								@change=${(e: Event) => this.updateReglerSettings({ tvSec: Number((e.target as HTMLInputElement).value) })} /></label>`
						: ""}
				</div>
				<div class="panel-text register-comment">Anti-Windup-Verfahren: Begrenzung des Integrators auf 100% (fest, einzige Option).</div>
			</div>

			<div class="panel-section">
				<div class="panel-label">Verlauf der letzten 60 Sekunden (gestrichelt: Sollwert)</div>
				<canvas class="trend-canvas druckregel-trend-canvas"></canvas>
			</div>
		`;
	}

	render() {
		return html`
			<div class="container druckregel-container">
				${this.direct.bar()}
				<div class="panel-section druckregel-view-card">
					<div class="druckregel-view-container"></div>
				</div>

					${this.mode === "free" ? this.renderFreeMode() : ""}
				${this.mode === "kennlinie" ? this.renderKennlinieMode() : ""}
				${this.mode === "sprung" ? this.renderSprungMode() : ""}
				${this.mode === "regler" ? this.renderReglerMode() : ""}
			</div>
		`;
	}
}
