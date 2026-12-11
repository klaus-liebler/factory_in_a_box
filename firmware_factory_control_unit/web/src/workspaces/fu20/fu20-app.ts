// FU-20 Lehrumrichter: das 3D-Gerät mit Bedienfeld (core/3d) und die Inbetriebnahme-Software "FU-Assistent"
// für den Frequenzumrichter, der in der Firmware rechnet (src/features/fu20, docs/fu20.md). Bedienlogik und
// Darstellung sind die der Offline-Demo (sim/*.js); statt des Browser-Modells steht dahinter RegisterDrive:
// es liest den Registerblock 300..399 (10 Hz) und schreibt jede Bedienhandlung als Register. Mehrere Browser
// sehen so dasselbe Gerät, und eine SPS kann es parallel über dieselben Register führen. Die Firmware hat
// zwei FU-20: vfd-conveyor-app zeigt den für das Förderband, vfd-compressor-app den für den Kompressor.
import { LitElement, html } from "lit";
import { customElement, state } from "lit/decorators.js";
import "../devsim.css";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { Poller, pollingGroup } from "../../core/poller.ts";
import { fetchRegisters, regValue, writeRegister, type RegisterValues } from "../../core/registers.ts";
import { REGIONS, type RegisterDef } from "../../../generated/register-map.ts";
import { RegisterDrive, TARGETS, type DriveTarget } from "./sim/register-drive.js";
import { Bop } from "./sim/bop.js";
import { Device3D } from "./sim/device3d.ts";
import { Software } from "./sim/software.js";
import { Trend } from "./sim/trend.js";

/** Registername ohne Unterstriche, groß (z. B. "VFDCONVEYORP1120" für VFD_CONVEYOR_P1120): so spricht sim/register-drive.js
 *  die Register an, unabhängig davon, wie der Generator Ziffern trennt. */
const BY_KEY = new Map<string, RegisterDef>(REGIONS.flatMap((r) => r.registers.map((d) => [d.name.replace(/_/g, "").toUpperCase(), d] as const)));

/** Tastatur -> Bedienfeld (wie in der Offline-Demo). */
const KEYMAP: Record<string, string> = { ArrowUp: "up", ArrowDown: "down", Enter: "OK", m: "M", M: "M", Escape: "M", i: "run", I: "run", o: "stop", O: "stop", " ": "stop" };

type View = "geraet" | "beide" | "software";

@customElement("vfd-conveyor-app")
export class VfdConveyorApp extends LitElement implements WorkspaceApp {
	/** Welcher FU-20 der Firmware: Registerpräfix, Blöcke, PWM-Ausgang. */
	protected readonly target: DriveTarget = TARGETS.conveyor;
	@state() private view: View = "beide";
	@state() private hint = "";
	private values: RegisterValues | null = null;
	private readonly poller = new Poller(this, () => this.poll(), 100);
	private drive: RegisterDrive | null = null;
	private bop: Bop | null = null;
	private device: Device3D | null = null;
	private software: Software | null = null;
	private trend: Trend | null = null;
	private timer: ReturnType<typeof setInterval> | null = null;
	private last = 0;
	private lastSampleT = -1;
	private shown = false;

	protected createRenderRoot() {
		return this;
	}

	onShow(): void {
		this.shown = true;
		this.build();
		this.poller.start();
		this.last = performance.now();
		this.timer = setInterval(() => this.tick(), 50);
		window.addEventListener("keydown", this.onKeyDown);
		window.addEventListener("keyup", this.onKeyUp);
		if (this.device) {
			this.device.visible = this.view !== "software";
			setTimeout(() => this.device?.resize(), 0);
		}
	}

	onHide(): void {
		this.shown = false;
		this.poller.stop();
		if (this.timer) clearInterval(this.timer);
		this.timer = null;
		window.removeEventListener("keydown", this.onKeyDown);
		window.removeEventListener("keyup", this.onKeyUp);
		this.drive?.setJog(false);
		if (this.device) this.device.visible = false;
	}

	willUpdate(): void {
		setAppStatus(this, this.poller.status());
		const view = (v: View, label: string, icon: "actuator" | "dashboard" | "registers", title: string) =>
			({ id: v, label, icon, active: this.view === v, title, run: () => this.setView(v) });
		setAppRibbon(this, [
			{ id: this.target.prefix.toLowerCase(), label: `FU-20 ${this.target.label}`, groups: [
				{ label: "Ansicht", commands: [
					view("geraet", "Gerät", "actuator", "Nur das 3D-Gerät (z. B. für den Beamer)"),
					view("beide", "Beide", "dashboard", "Gerät und FU-Assistent nebeneinander"),
					view("software", "Software", "registers", "Nur die Inbetriebnahme-Software"),
				] },
				{ label: "Kamera", commands: [
					{ id: "camDev", label: "Bedienfeld", icon: "keyboard", title: "Auf das Bedienfeld zoomen", run: () => this.device?.focusDevice() },
					{ id: "camAll", label: "Gesamt", icon: "home", title: `Umrichter, Motor und ${this.target.id === "compressor" ? "Kompressor mit Druckbehälter" : this.target.label}`, run: () => this.device?.focusOverview() },
				] },
				pollingGroup(this.poller, "die Umrichterwerte"),
			] },
		]);
	}

	private build(): void {
		if (this.drive) return;
		const scene = this.querySelector<HTMLElement>(".fu20-scene");
		const sw = this.querySelector<HTMLElement>(".fu20-software");
		if (!scene || !sw) return;
		this.drive = new RegisterDrive(
			{
			get: (name) => {
				const d = BY_KEY.get(name);
				return d ? regValue(this.values, d) : undefined;
			},
			write: async (name, value) => {
				const d = BY_KEY.get(name);
				if (!d) throw new Error(`Register ${name} fehlt in der Registerkarte`);
				await writeRegister(d, value);
				this.poller.refresh();
			},
			},
			this.target,
		);
		const drive = this.drive;
		const conveyor = { get duty() { return drive.outputPwm; } };
		this.bop = new Bop(drive);
		this.trend = new Trend(drive, conveyor);
		this.device = new Device3D(scene, drive, this.bop, this.target.id);
		this.software = new Software(sw, drive, conveyor, this.trend);
	}

	private async poll(): Promise<void> {
		try {
			this.values = await fetchRegisters();
		} finally {
			this.drive?.apply();
		}
	}

	private tick(): void {
		const now = performance.now();
		const dt = Math.min(0.2, (now - this.last) / 1000);
		this.last = now;
		if (!this.drive || !this.bop) return;
		this.drive.step(dt);
		this.bop.tick(dt);
		if (this.drive.s.t !== this.lastSampleT) {
			this.trend?.sample(this.drive.s.t);
			this.lastSampleT = this.drive.s.t;
		}
		if (this.view !== "geraet") this.software?.tick();
		const hint = this.bop.hint();
		if (hint !== this.hint) this.hint = hint;
	}

	private typing(): boolean {
		return ["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement?.tagName ?? "");
	}

	private readonly onKeyDown = (e: KeyboardEvent) => {
		if (!this.shown || this.typing() || this.view === "software" || e.repeat) return;
		const k = KEYMAP[e.key];
		if (!k || !this.device) return;
		e.preventDefault();
		this.device.press(k, true);
	};

	private readonly onKeyUp = (e: KeyboardEvent) => {
		const k = KEYMAP[e.key];
		if (!k || !this.device || this.typing()) return;
		this.device.press(k, false);
	};

	private setView(v: View): void {
		this.view = v;
		if (this.device) this.device.visible = v !== "software";
		setTimeout(() => this.device?.resize(), 0);
	}

	render() {
		return html`<div class="devsim" data-view=${this.view}>
			<header class="ds-head"><b>FU-20 Lehrumrichter ${this.target.label}</b> <span>Frequenzumrichter in der FCU (${this.target.pwmName}): Gerät und Inbetriebnahme-Software</span></header>
			<div class="ds-panes">
				<section class="ds-device">
					<div class="ds-scene fu20-scene"></div>
					<div class="ds-devbar">
						<div class="ds-hint">${this.hint}</div>
					</div>
					<div class="ds-keys">Tastatur: ▲▼ Pfeile · OK = Enter · M = M/Esc · EIN = I · AUS = O/Leertaste · M+OK = HAND/JOG/AUTO · ▲+▼ = Drehrichtung</div>
				</section>
				<section class="ds-sw fu20-software"></section>
			</div>
			<footer class="ds-foot">Didaktisches Modell, gerechnet in der FCU-Firmware. Bedienkonzept, Menülogik und Parameternummern angelehnt an einen Kompaktumrichter der Reihe SINAMICS V20 (Bedienfeld, Inbetriebnahme-Software). Kein Originalprodukt, keine Herstellergrafiken; Werte und Verhalten vereinfacht.</footer>
		</div>`;
	}

	protected firstUpdated(): void {
		if (this.shown) this.build();
	}
}

/** Der zweite FU-20 der Firmware: er stellt den Kompressor (CompressorPwm, Register ab 200 / 270). */
@customElement("vfd-compressor-app")
export class VfdCompressorApp extends VfdConveyorApp {
	protected override readonly target: DriveTarget = TARGETS.compressor;
}
