// IO-Link-Sensor: the simulated reflex light barrier RL-16 IOL at the conveyor (teaching model after the SICK W16
// and the IO-Link Smart Sensor Profile), which runs in the firmware (src/features/iolink_sensor) and shows itself
// only through the registers 500..599. Left the device in 3D (teach button and knob clickable, LEDs, beam,
// objects, master with port X1), right the configuration software "IOL-Konfigurator" as an engineering tool
// would show it: master and port, identification, parameters from the IODD (offline and online values), teach,
// process data, events, diagnosis, ISDU console, IODD, backup. Every parameter access goes through ISDU (the
// mailbox in the registers), as through a real master. docs/iolink-sensor.md
import { LitElement, html, nothing, type TemplateResult } from "lit";
import { customElement, query, state } from "lit/decorators.js";
import "./iolink-sensor.css";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { Poller, pollingGroup } from "../../core/poller.ts";
import {
	DEVICE_ID, DEVICE_ID_ALT, DS_KEYS, EVENTS, GROUPS, ISDU_ERR, PARAM_BY_IDX, PARAMS, SYSTEM_COMMANDS, VARS, VAR_BY_KEY, VENDOR_ID,
	decodeRecord, decodeSimple, enumText, eventInfo, hex, ioddXml, parseHex, toHex, type Group, type Value,
} from "./iol-iodd.ts";
import {
	H, IolDevice, OBJECT_KINDS, OBJECT_NAMES, PORT_STATE_TEXT, effectiveLogic1, isduMessage, pinLevel, type IolState, type IsduResult,
} from "./iol-device.ts";
import { wsRegisterIo } from "./iol-ws-io.ts";
import { Trend } from "./iol-trend.ts";
import { createIol3DView, type Focus, type Iol3DHandles } from "./iol-3d-view.ts";

/** Sources of register 180 (IolLightbarrier1Source). */
const LB1_SOURCES: [number, string][] = [
	[2, "reales Teil durch die RL-16 IOL (gemischt)"],
	[1, "simuliertes Band (3D)"],
	[0, "reale Lichtschranke direkt"],
];
const POLL_MS = 200;

type Page = "topo" | "ident" | "params" | "teach" | "pd" | "events" | "diag" | "isdu" | "iodd" | "backup";
const PAGES: [Page, string, string][] = [
	["topo", "Master & Port", "▦"],
	["ident", "Identifikation", "ⓘ"],
	["params", "Parameter", "≡"],
	["teach", "Teach-in", "◎"],
	["pd", "Prozessdaten", "∿"],
	["events", "Ereignisse", "⚑"],
	["diag", "Diagnose", "⚠"],
	["isdu", "ISDU-Konsole", "⌨"],
	["iodd", "IODD", "⟨⟩"],
	["backup", "Sichern", "⤓"],
];
const DEVSTATUS_CLASS: Record<number, string> = { 0: "run", 1: "warn", 2: "warn", 3: "warn", 4: "err" };
const nf = (v: number, d = 2) => v.toLocaleString("de-DE", { minimumFractionDigits: d, maximumFractionDigits: d });
const tm = (d: Date) => d.toLocaleTimeString("de-DE");
const IDENT_KEYS = ["vendorName", "vendorText", "productName", "productId", "productText", "serial", "hwVersion", "fwVersion"];
const TAG_KEYS = ["appTag", "funcTag", "locTag"];

interface RowState {
	ok: boolean;
	text: string;
}
type Toast = { text: string; kind: "info" | "ok" | "warn" | "err" } | null;

@customElement("iolink-sensor-app")
export class IolinkSensorApp extends LitElement implements WorkspaceApp {
	@state() private s: IolState | null = null;
	@state() private error = "";
	@state() private page: Page = "topo";
	@state() private group: Group = "q1";
	@state() private offline: Record<string, Value> = {};
	@state() private dirty = new Set<string>();
	@state() private rowState: Record<string, RowState> = {};
	@state() private toast: Toast = null;
	@state() private ident: Record<string, string> = {};
	@state() private isduResult: TemplateResult | null = null;
	@state() private layout: "beide" | "geraet" | "software" = "beide";
	@state() private busy = false;
	private readonly device = new IolDevice(wsRegisterIo);
	private readonly trend = new Trend(150);
	private readonly poller = new Poller(this, () => this.poll(), POLL_MS);
	private view: Iol3DHandles | null = null;
	private toastTimer: ReturnType<typeof setTimeout> | null = null;
	private loadedOnce = false;
	@query(".iol-scene") private sceneEl?: HTMLElement;
	@query("canvas.trend") private trendCv?: HTMLCanvasElement;
	@query("[data-ref=isdu-idx]") private isduIdx?: HTMLInputElement;
	@query("[data-ref=isdu-sub]") private isduSub?: HTMLInputElement;
	@query("[data-ref=isdu-data]") private isduData?: HTMLInputElement;

	protected createRenderRoot() {
		return this;
	}

	onShow(): void {
		this.poller.start();
		this.view?.setVisible(this.layout !== "software");
	}

	onHide(): void {
		this.poller.stop();
		this.view?.setVisible(false);
		this.button(false);
	}

	disconnectedCallback(): void {
		super.disconnectedCallback();
		this.view?.dispose();
		this.view = null;
	}

	protected firstUpdated(): void {
		if (this.sceneEl) {
			this.view = createIol3DView(this.sceneEl, {
				onKnob: () => this.knobNext(),
				onButton: (down) => this.button(down),
			});
		}
		this.addEventListener("keydown", (e) => this.key(e, true));
		this.addEventListener("keyup", (e) => this.key(e, false));
	}

	protected willUpdate(): void {
		const s = this.s;
		const ok = !!s && s.pdValid;
		setAppStatus(this, {
			text: this.error ? `IO-Link-Sensor: ${this.error}` : !s ? "IO-Link-Sensor: verbinde …" : `Port X1: ${PORT_STATE_TEXT[s.port.state]}`,
			kind: this.error ? "error" : !s ? "busy" : ok ? (s.devStatus === 0 ? "ok" : "warning") : "warning",
			extra: s && ok ? html`<span class="sb-chip">Pegel ${s.level}</span><span class="sb-chip">Q1 ${s.q1 ? 1 : 0}</span>` : null,
		});
		const focus = (f: Focus, label: string) => ({ id: `cam-${f}`, label, icon: "watch" as const, size: "small" as const, run: () => this.view?.focus(f) });
		setAppRibbon(this, [
			{ id: "iol", label: "IO-Link-Sensor", groups: [
				{ label: "Ansicht", commands: [
					{ id: "v-both", label: "Beide", icon: "page", active: this.layout === "beide", run: () => this.setLayout("beide") },
					{ id: "v-dev", label: "Gerät", icon: "sensor", active: this.layout === "geraet", run: () => this.setLayout("geraet") },
					{ id: "v-sw", label: "Software", icon: "device", active: this.layout === "software", run: () => this.setLayout("software") },
				] },
				{ label: "Kamera", commands: [focus("sensor", "Sensor"), focus("band", "Band"), focus("master", "Master"), focus("all", "Anlage")] },
				{ label: "Gerät", commands: [
					{ id: "teach", label: "Teach SP1", icon: "apply", disabled: !ok, title: "Systemkommando 0x41: freien Strahl einlernen", run: () => void this.cmd(0x41) },
					{ id: "read", label: "Alle lesen", icon: "from-device", disabled: !ok || this.busy, title: "Alle Parameter per ISDU vom Gerät lesen", run: () => void this.readAllOnline(false) },
				] },
				pollingGroup(this.poller, "den Sensor"),
			] },
		]);
	}

	// ================================================================ device
	private async poll(): Promise<void> {
		try {
			const asked = performance.now();
			const s = await this.device.poll();
			this.s = s;
			this.error = "";
			this.trend.add(s);
			// the firmware read the registers about half way through the request: the view moves objects on from there
			this.view?.update(s, (asked + performance.now()) / 2);
			if (!this.loadedOnce && s.pdValid) {
				this.loadedOnce = true;
				void this.readAllOnline(true);
			}
			if (this.page === "pd") this.trend.draw(this.trendCv);
		} catch (e) {
			this.error = (e as Error).message;
			this.view?.update(null);
			throw e;
		}
	}

	private say(text: string, kind: NonNullable<Toast>["kind"] = "info"): void {
		this.toast = { text, kind };
		if (this.toastTimer) clearTimeout(this.toastTimer);
		this.toastTimer = setTimeout(() => (this.toast = null), 4000);
	}

	private async cmd(code: number): Promise<IsduResult> {
		const r = await this.device.command(code);
		await this.poll().catch(() => undefined);
		const failed = r.ok && this.s?.teachState === 7 && code >= 0x40 && code <= 0x4f;
		this.say(r.ok ? (failed ? "Kommando angenommen, Teach aber fehlgeschlagen (Ereignis 0x8CA5)" : `Systemkommando ${hex(code, 2)} ausgeführt`) : isduMessage(r), r.ok && !failed ? "ok" : "err");
		return r;
	}

	private async readAllOnline(silent: boolean): Promise<void> {
		this.busy = true;
		let n = 0, err = 0;
		const offline: Record<string, Value> = {};
		for (const v of VARS) {
			if (v.access === "wo" || v.type === "ArrayT" || v.type === "ProcessDataT") continue;
			const r = await this.device.readKey(v.key, silent ? "Software (Verbindungsaufbau)" : "Software");
			if (r.ok && r.value !== undefined) {
				offline[v.key] = r.value;
				n++;
			} else err++;
		}
		this.offline = offline;
		this.ident = Object.fromEntries([...IDENT_KEYS, ...TAG_KEYS].map((k) => [k, String(offline[k] ?? "")]));
		this.dirty = new Set();
		this.rowState = {};
		this.busy = false;
		if (!silent) this.say(err ? `${n} gelesen, ${err} Fehler (Verbindung?)` : `${n} Werte gelesen`, err ? "warn" : "ok");
	}

	private async writeKey(key: string, value: Value): Promise<IsduResult> {
		const r = await this.device.writeKey(key, value);
		this.rowState = { ...this.rowState, [key]: { ok: r.ok, text: isduMessage(r) } };
		if (r.ok) {
			this.offline = { ...this.offline, [key]: value };
			const d = new Set(this.dirty);
			d.delete(key);
			this.dirty = d;
		}
		return r;
	}

	private async writeDirty(): Promise<void> {
		let ok = 0, bad = 0;
		for (const k of [...this.dirty]) {
			const r = await this.writeKey(k, this.offline[k]);
			if (r.ok) ok++;
			else bad++;
		}
		this.say(bad ? `${ok} geschrieben, ${bad} abgelehnt – Fehlercode in der Zeile` : `${ok} Parameter geschrieben`, bad ? "err" : "ok");
	}

	// ---- local operation, port, scene
	private knobNext(): void {
		const s = this.s;
		if (!s) return;
		void this.device.setLocalUi((s.knob + 1) % 3, s.button).then(() => this.poll()).catch(() => undefined);
	}
	private button(down: boolean): void {
		if (!this.s || this.s.button === down) return;
		this.s = { ...this.s, button: down };
		void this.device.setLocalUi(this.s.knob, down).catch(() => undefined);
	}
	private key(e: KeyboardEvent, down: boolean): void {
		const t = e.target as HTMLElement | null;
		if (e.repeat || (t && ["INPUT", "SELECT", "TEXTAREA"].includes(t.tagName))) return;
		if (e.key === "t" || e.key === "T") this.view?.pressButton(down);
		if (down && (e.key === "k" || e.key === "K")) this.knobNext();
	}
	private setLayout(l: "beide" | "geraet" | "software"): void {
		this.layout = l;
		this.view?.setVisible(l !== "software");
	}
	private async scene(address: number, value: number): Promise<void> {
		try {
			await this.device.writeHolding(address, [value]);
			await this.poll();
		} catch (e) {
			this.say((e as Error).message, "err");
		}
	}
	private async port(patch: Partial<{ mode: number; validation: number; dsMode: number }>, text: string): Promise<void> {
		const p = this.s?.port;
		if (!p) return;
		await this.device.setPort(patch.mode ?? p.mode, patch.validation ?? p.validation, patch.dsMode ?? p.dsMode);
		await this.poll().catch(() => undefined);
		this.say(text);
	}
	private async portAction(a: 1 | 2 | 3 | 4, text: string, kind: NonNullable<Toast>["kind"] = "info"): Promise<void> {
		await this.device.portAction(a);
		await this.poll().catch(() => undefined);
		this.say(text, kind);
	}

	// ================================================================ render
	render() {
		const s = this.s;
		return html`<div class="iol" data-view=${this.layout}>
			<section class="iol-device">
				<div class="iol-scene" tabindex="0"></div>
				${this.renderScenePanel()}
				<div class="iol-devbar"><div class="iol-hint">${this.hint()}</div></div>
				<div class="iol-keys">Maus: ziehen = drehen, rechts/Umschalt = verschieben, Rad = Zoom · Teach-Taste und Drehschalter anklicken · Tastatur: T halten = Teach-Taste, K = Drehschalter</div>
			</section>
			<section class="iol-sw">
				<div class="sw-top">
					<div class="sw-brand"><b>IOL-Konfigurator</b><span>IO-Link-Parametriersoftware (Lehrversion)</span></div>
					<div class="sw-conn"><span class="dot ${s?.pdValid ? "on" : s && (s.port.state === "error" || s.port.state === "nodevice") ? "err" : ""}"></span>
						Master IOL-M4 · Port X1 · ${s ? PORT_STATE_TEXT[s.port.state] : this.error || "–"}</div>
					<div class="sw-live">
						<span class="pill ${s?.pdValid ? DEVSTATUS_CLASS[s.devStatus] : "err"}">${s?.pdValid ? enumText(VAR_BY_KEY.devStatus, s.devStatus) : "keine Verbindung"}</span>
						<span><small>Pegel</small> <b>${s?.pdValid ? s.level : "–"}</b></span>
						<span><small>Q1</small> <b>${s?.pdValid ? (s.q1 ? html`<span class="on1">1</span>` : "0") : "–"}</b></span>
						<span><small>Reserve</small> <b>${s?.pdValid ? nf(s.qor) : "–"}</b></span>
					</div>
				</div>
				<div class="sw-body">
					<nav class="sw-nav">${PAGES.map(([id, name, ic]) => html`<button class=${this.page === id ? "active" : ""} @click=${() => this.show(id)}><span class="ic">${ic}</span>${name}${id === "events" && s?.active.length ? html`<i class="badge on">${s.active.length}</i>` : nothing}</button>`)}</nav>
					<main class="sw-main">${this.renderPage()}</main>
				</div>
			</section>
			${this.toast ? html`<div class="toast ${this.toast.kind}">${this.toast.text}</div>` : nothing}
			<footer class="iol-foot">Didaktisches Modell, simuliert in der FCU-Firmware. Bauform und Bedienkonzept (Teach-Taste, LED-Leiste zur Ausrichtung, Drehschalter L/D/M) angelehnt an Reflexions-Lichtschranken der Reihe SICK W16; Parameterstruktur nach dem IO-Link Smart Sensor Profile. Kein Originalprodukt, keine Herstellergrafiken; Werte und Verhalten vereinfacht.</footer>
		</div>`;
	}

	private show(p: Page): void {
		this.page = p;
		this.isduResult = null;
	}

	private hint(): string {
		const s = this.s;
		if (!s) return this.error || "Verbinde mit der FCU …";
		const held = this.view?.buttonHeldMs() ?? 0;
		if (held) return held < 1000 ? "Teach-Taste gedrückt … weiter halten (1–3 s)." : held <= 3000 ? "Jetzt loslassen: Sensor lernt den freien Strahl ein." : "Zu lange gedrückt – Loslassen bricht ab.";
		if (s.p.lockUi) return "Lokale Bedienung gesperrt (Index 12, Local user interface lock).";
		const knob = ["L (hellschaltend)", "D (dunkelschaltend)", "M (Einstellung über IO-Link)"][s.knob];
		return `Drehschalter: ${knob}. Teach-Taste 1–3 s halten = Teach-in auf freien Strahl. Blaue LEDs: Funktionsreserve (1 LED = gerade über SP1, 5 LEDs = ≥ 4-fach).`;
	}

	private renderScenePanel() {
		const sc = this.s?.scene;
		if (!sc) return nothing;
		const num = (label: string, addr: number, value: number, min: number, max: number, step: number, unit: string, scale = 1) => html`<label>${label}
			<input type="range" min=${min} max=${max} step=${step} .value=${String(value)} @change=${(e: Event) => void this.scene(addr, Math.round(Number((e.target as HTMLInputElement).value) * scale))}>
			<output>${nf(value, step < 1 ? (step < 0.1 ? 2 : 1) : 0)}</output> ${unit}</label>`;
		const faults = (bit: number, on: boolean) => void this.scene(H.sceneFaults, ((this.s ? (this.s.scene.faults.short ? 1 : 0) | (this.s.scene.faults.cable ? 2 : 0) | (this.s.scene.faults.hot ? 4 : 0) : 0) & ~bit) | (on ? bit : 0));
		const kind = sc.objects >= 1 && sc.objects <= 5 ? sc.objects : 1;
		return html`<div class="iol-scenepanel"><details><summary>Szene & Simulation (Band, Objekte, Verschmutzung, Fehler, Lichtschranke 1)</summary>
			<div class="sgrid">
				<label>Band <select @change=${(e: Event) => void this.scene(H.sceneSpeedSource, Number((e.target as HTMLSelectElement).value))}>
					<option value="0" ?selected=${!sc.fromConveyor}>manuell</option><option value="1" ?selected=${sc.fromConveyor}>vom Förderband-PWM (Register 40)</option></select></label>
				${num("Geschw.", H.sceneSpeed, sc.speed, 0, 200, 5, "mm/s")}
				<label>Objekte <select @change=${(e: Event) => void this.scene(H.sceneObjects, Number((e.target as HTMLSelectElement).value))}>
					<option value="0" ?selected=${sc.objects === 0}>keine</option>
					${OBJECT_KINDS.map((k, i) => html`<option value=${i + 1} ?selected=${sc.objects === i + 1}>${OBJECT_NAMES[k]}</option>`)}
					<option value="6" ?selected=${sc.objects === 6}>gemischt</option></select></label>
				${num("Lücke", H.sceneGap, sc.gap, 10, 300, 5, "mm")}
				${num("Strahlhöhe", H.sceneBeamHeight, sc.beamH, 4, 30, 1, "mm")}
				${num("Reflektorabstand", H.sceneDistance, sc.distance / 1000, 0.19, 4, 0.01, "m", 1000)}
				${num("Fehlausrichtung", H.sceneAlign, sc.align, 0, 6, 0.1, "°", 10)}
				<label>Verschmutzung <select @change=${(e: Event) => void this.scene(H.sceneDirtRate, Number((e.target as HTMLSelectElement).value))}>
					${[[0, "keine Zunahme"], [5, "langsam (5 %/min)"], [30, "schnell (30 %/min)"]].map(([v, t]) => html`<option value=${v} ?selected=${sc.dirtRate === v}>${t}</option>`)}</select>
					<output>${Math.round((this.s?.dirt ?? 0) * 100)} %</output></label>
				<label>Lichtschranke 1 (Reg. 180) <select @change=${(e: Event) => void this.scene(H.lightbarrier1Source, Number((e.target as HTMLSelectElement).value))}>
					${LB1_SOURCES.map(([v, t]) => html`<option value=${v} ?selected=${sc.lightbarrier1Source === v}>${t}</option>`)}</select></label>
				<output class="iol-lb1">GPIO ${this.s?.lb1.gpio ? "high" : "low"} · gemischt ${this.s?.lb1.mixed ?? "–"} · simuliert ${this.s?.lb1.simulated ?? "–"}</output>
			</div>
			<div class="btns">
				<button @click=${() => void this.scene(H.sceneRun, sc.run ? 0 : 1)}>${sc.run ? "Band Stopp" : "Band Start"}</button>
				<button @click=${() => void this.device.sceneAction(2)}>1 Objekt auflegen</button>
				<button class=${sc.hold ? "active" : ""} @click=${() => void this.scene(H.sceneHold, sc.hold ? 0 : kind)}>Objekt in Strahl halten</button>
				<button @click=${() => void this.device.sceneAction(1)}>Reinigen</button>
				<button class=${sc.faults.short ? "stop" : ""} @click=${() => faults(1, !sc.faults.short)}>Kurzschluss Q1</button>
				<button class=${sc.faults.cable ? "stop" : ""} @click=${() => faults(2, !sc.faults.cable)}>Kabelbruch</button>
				<button class=${sc.faults.hot ? "stop" : ""} @click=${() => faults(4, !sc.faults.hot)}>Übertemperatur</button>
			</div></details></div>`;
	}

	private renderPage() {
		switch (this.page) {
			case "topo": return this.pageTopo();
			case "ident": return this.pageIdent();
			case "params": return this.pageParams();
			case "teach": return this.pageTeach();
			case "pd": return this.pagePd();
			case "events": return this.pageEvents();
			case "diag": return this.pageDiag();
			case "isdu": return this.pageIsdu();
			case "iodd": return this.pageIodd();
			case "backup": return this.pageBackup();
		}
	}

	// ---- master & port
	private pageTopo() {
		const s = this.s;
		const p = s?.port;
		const sel = (k: "mode" | "validation" | "dsMode", opts: [number, string][], text: string) => html`<select @change=${(e: Event) => void this.port({ [k]: Number((e.target as HTMLSelectElement).value) }, text)}>
			${opts.map(([v, t]) => html`<option value=${v} ?selected=${p?.[k] === v}>${t}</option>`)}</select>`;
		const pled = !s ? "off" : s.port.state === "operate" ? "green-blink" : s.port.state === "error" || s.port.state === "nodevice" ? "red" : "off";
		const plugged = s ? (s.port.otherDevice ? DEVICE_ID_ALT : DEVICE_ID) : DEVICE_ID;
		const pin4 = s ? pinLevel(s.q1, s.p.outType) : "–";
		return html`<div><h2>Master & Port</h2>
			<p class="muted">Ein IO-Link-Master hat mehrere Ports (hier 4 × M12). Jeder Port kann als digitaler Eingang (SIO/DI) oder als IO-Link-Port betrieben werden. Im IO-Link-Betrieb tauschen Master und Gerät zyklisch Prozessdaten und bei Bedarf azyklisch Parameter (ISDU) und Ereignisse aus.</p>
			<div class="ports">
				<div class="port ${s?.port.state ?? "off"}"><div class="pled ${pled}"></div><b>X1</b><span>${s ? PORT_STATE_TEXT[s.port.state] : "–"}</span><small>${s?.pdValid ? `RL-16 IOL · ${hex(plugged, 6)}` : ""}</small></div>
				${[2, 3, 4].map((n) => html`<div class="port off"><div class="pled off"></div><b>X${n}</b><span>deaktiviert</span><small>nicht belegt</small></div>`)}
			</div>
			<div class="grid2" style="margin-top:12px">
				<div class="box"><h3>Port X1 – Konfiguration</h3>
					<label class="fld"><span>Betriebsart</span>${sel("mode", [[3, "IO-Link"], [1, "DI (SIO, Schaltsignal an Pin 4)"], [0, "deaktiviert"]], "Port X1 neu konfiguriert")}</label>
					<label class="fld"><span>Validierung</span>${sel("validation", [[0, "keine"], [1, "typkompatibel (Vendor-ID + Device-ID)"], [2, "identisch (zusätzlich Seriennummer)"]], "Validierung geändert")}<em>Bei „typkompatibel“ akzeptiert der Port nur Geräte mit der projektierten Vendor-/Device-ID.</em></label>
					<label class="fld"><span>Data Storage</span>${sel("dsMode", [[1, "Sichern + Wiederherstellen"], [2, "nur Wiederherstellen"], [0, "aus"]], "Data Storage geändert")}<em>Der Master hält eine Kopie der Geräteparameter. Ein Tauschgerät ab Werk bekommt sie beim Stecken automatisch.</em></label>
					<div class="btns"><button @click=${() => void this.portAction(1, "Projektierung = gestecktes Gerät")}>Gestecktes Gerät projektieren</button>
						<button @click=${() => void this.portAction(2, "Data-Storage-Speicher gelöscht")}>Data-Storage-Speicher löschen</button></div>
				</div>
				<div class="box"><h3>Port X1 – Zustand</h3><table class="kv">
					<tr><td>Zustand</td><td>${s ? PORT_STATE_TEXT[s.port.state] : "–"}</td></tr>
					<tr><td>Übertragungsrate / Zykluszeit</td><td>${s?.pdValid ? "COM2 (38,4 kBaud) / 2,3 ms" : "–"}</td></tr>
					<tr><td>Prozessdaten Eingang</td><td>${s?.pdValid ? "2 Byte, gültig" : "–"}</td></tr>
					<tr><td>Gesteckt</td><td>${s && s.port.state !== "nodevice" ? `Vendor ${hex(VENDOR_ID)} · Device ${hex(plugged, 6)} · S/N …${String(s.serial).padStart(4, "0")}` : "–"}</td></tr>
					<tr><td>Data-Storage-Speicher</td><td>${s?.port.dsValid ? "vorhanden" : "leer"}</td></tr>
					<tr><td>DI-Eingang (Pin 4)</td><td>${s?.port.state === "di" ? `${pin4} → ${pin4 === "24 V" ? "1" : "0"}` : "–"}</td></tr>
					<tr><td>FCU Lichtschranke 1 (Reg. 180)</td><td>${s ? `${LB1_SOURCES.find(([v]) => v === s.scene.lightbarrier1Source)?.[1] ?? "?"}${s.scene.lightbarrier1Source !== 0 ? ` – ${s.port.mode === 1 ? "Pin 4 am NPN-Eingang" : "Prozessdatenbit Q1"}` : ""}` : "–"}</td></tr>
					<tr><td>Lichtschranke 1: GPIO / gemischt / simuliert</td><td>${s ? `${s.lb1.gpio ? "high" : "low"} / ${s.lb1.mixed} / ${s.lb1.simulated}` : "–"}</td></tr>
				</table></div>
			</div>
			<div class="box" style="margin-top:12px"><h3>Gerät tauschen (Übung)</h3>
				<p class="muted">Simuliert den Austausch des Sensors gegen ein Neugerät mit Werkseinstellung – mit oder ohne Data Storage, mit gleichem oder anderem Typ.</p>
				<div class="btns"><button @click=${() => void this.portAction(3, s?.port.dsMode ? "Neugerät gesteckt – Master stellt Parameter wieder her (Ereignisse ansehen)" : "Neugerät gesteckt – ohne Data Storage sind die Einstellungen weg!", "warn")}>Gleiches Gerät (neu, ab Werk) stecken</button>
					<button @click=${() => void this.portAction(4, "Anderer Gerätetyp gesteckt", "warn")}>Anderen Typ (RL-16 IOL-T) stecken</button></div>
			</div></div>`;
	}

	// ---- identification
	private pageIdent() {
		return html`<div><h2>Identifikation</h2>
			<div class="grid2"><div class="box"><h3>Gerät</h3><table class="kv">
				${IDENT_KEYS.map((k) => html`<tr><td>${VAR_BY_KEY[k].name} <small class="muted">(${VAR_BY_KEY[k].idx})</small></td><td>${this.ident[k] ?? "–"}</td></tr>`)}
				<tr><td>Vendor-ID / Device-ID</td><td>${hex(VENDOR_ID)} / ${hex(this.s?.port.otherDevice ? DEVICE_ID_ALT : DEVICE_ID, 6)}</td></tr></table>
				<p class="muted">Vendor Text und Product Text sind länger als das 32-Byte-Postfach der FCU (Fehler 0x8033) – ein echter Master liest sie in mehreren ISDU-Segmenten.</p>
				<div class="btns" style="margin-top:8px"><button @click=${() => void this.readAllOnline(false)}>Lesen</button>
					<button @click=${async () => { const on = !this.s?.p.findMe; const r = await this.writeKey("findMe", on ? 1 : 0); this.say(r.ok ? (on ? "Find me aktiv – alle LEDs am Sensor blinken" : "Find me aus") : isduMessage(r), r.ok ? "ok" : "err"); }}>Find me ein/aus</button></div></div>
			<div class="box"><h3>Kennzeichnung (schreibbar, Data Storage)</h3>
				${TAG_KEYS.map((k) => html`<label class="fld"><span>${VAR_BY_KEY[k].name} <small class="muted">Index ${VAR_BY_KEY[k].idx}</small></span>
					<div class="inp"><input maxlength="32" .value=${this.ident[k] ?? ""} @input=${(e: Event) => (this.ident = { ...this.ident, [k]: (e.target as HTMLInputElement).value })}>
					<button @click=${async () => { const r = await this.writeKey(k, this.ident[k] ?? ""); this.say(r.ok ? `${VAR_BY_KEY[k].name} geschrieben` : isduMessage(r), r.ok ? "ok" : "err"); }}>Schreiben</button></div></label>`)}
			</div></div></div>`;
	}

	// ---- parameters
	private online(key: string): Value | undefined {
		const s = this.s;
		if (!s?.pdValid) return undefined;
		const p = s.p as unknown as Record<string, Value>;
		if (key in p) return p[key];
		switch (key) {
			case "knob": return s.knob;
			case "teachState": return s.teachState;
			case "flagTp1": return s.tp1;
			case "flagTp2": return s.tp2;
			case "devStatus": return s.devStatus;
			case "qot1": return s.qot;
			case "qor": return Math.round(s.qor * 100);
			case "temp": return s.temperature;
			case "level": return s.level;
			case "hoursTotal": return s.hours;
			case "switchCount": return s.switchCount;
			default: return this.offline[key];
		}
	}

	private pageParams() {
		const rows = VARS.filter((v) => v.grp === this.group && v.type !== "ArrayT" && v.type !== "ProcessDataT");
		const setOffline = (key: string, value: Value) => {
			this.offline = { ...this.offline, [key]: value };
			this.dirty = new Set([...this.dirty, key]);
		};
		return html`<div><h2>Parameter</h2>
			<p class="muted">Die Software zeigt die Parameter so, wie sie in der IODD (Gerätebeschreibung) stehen: Index, Subindex, Datentyp, Wertebereich. Geänderte Werte sind zunächst nur <b>Offline-Werte</b> in der Software (blau) – erst „Schreiben“ überträgt sie per ISDU ins Gerät.</p>
			<div class="toolbar"><button ?disabled=${this.busy} @click=${() => void this.readAllOnline(false)}>Alle vom Gerät lesen</button>
				<button class="primary" ?disabled=${!this.dirty.size} @click=${() => void this.writeDirty()}>Geänderte schreiben</button>
				<span class="muted">${this.busy ? "lese …" : this.dirty.size ? `${this.dirty.size} Offline-Änderung(en) noch nicht im Gerät` : "Offline = Gerät"}</span></div>
			<div class="ptree"><div class="tree">${GROUPS.map(([g, name]) => html`<button class=${this.group === g ? "active" : ""} @click=${() => (this.group = g)}><span>${name}</span><small>${VARS.filter((v) => v.grp === g).length}</small></button>`)}</div>
			<div class="ptable"><table class="tbl params"><thead><tr><th>Index.Sub</th><th>Parameter</th><th>Offline-Wert</th><th>Gerät (online)</th><th></th></tr></thead><tbody>
			${rows.map((v) => {
				const ro = v.access === "ro";
				const val = this.offline[v.key];
				let input: TemplateResult;
				if (ro) input = html`<span class="muted">nur lesen</span>`;
				else if (v.enum) input = html`<select @change=${(e: Event) => setOffline(v.key, Number((e.target as HTMLSelectElement).value))}>${Object.entries(v.enum).map(([k, t]) => html`<option value=${k} ?selected=${Number(k) === Number(val)}>${k} – ${t}</option>`)}</select>`;
				else if (v.type === "BooleanT") input = html`<select @change=${(e: Event) => setOffline(v.key, (e.target as HTMLSelectElement).value === "1")}><option value="0" ?selected=${!val}>0 – aus</option><option value="1" ?selected=${!!val}>1 – gesperrt/ein</option></select>`;
				else if (v.type === "StringT") input = html`<input maxlength=${v.len ?? 32} .value=${String(val ?? "")} @change=${(e: Event) => setOffline(v.key, (e.target as HTMLInputElement).value)}>`;
				else input = html`<input type="number" min=${v.min ?? nothing} max=${v.max ?? nothing} .value=${val === undefined ? "" : String(val)} @change=${(e: Event) => setOffline(v.key, Number((e.target as HTMLInputElement).value))}> <i class="u">${v.unit ?? ""}</i>`;
				const rs = this.rowState[v.key];
				const on = this.online(v.key);
				const onText = on === undefined ? "–" : v.enum ? enumText(v, on) : v.type === "BooleanT" ? (on ? "1" : "0") : String(on);
				const differs = on !== undefined && !ro && val !== undefined && String(typeof on === "boolean" ? Number(on) : on) !== String(typeof val === "boolean" ? Number(val) : val);
				const knobOverride = v.key === "logic1" && this.s && this.s.knob !== 2 && !this.s.p.lockUi;
				return html`<tr class=${ro ? "ro" : ""}><td><code>${v.idx}.${v.sub}</code><div class="range">${v.type.replace("T", "")} ${v.bits} bit${v.bitOffset !== undefined ? ` @${v.bitOffset}` : ""}${v.ds ? " · DS" : ""}</div></td>
					<td><b>${v.name}</b>${v.desc ? html`<div class="desc">${v.desc}</div>` : nothing}${v.min !== undefined ? html`<div class="range">${v.min} … ${v.max} ${v.unit ?? ""}${v.def !== undefined ? ` · Werk: ${v.def}` : ""}</div>` : nothing}</td>
					<td>${input}${this.dirty.has(v.key) ? html` <span class="chg">●</span>` : nothing}${rs ? html`<div class="range ${rs.ok ? "okc" : "warn"}">${rs.text}</div>` : nothing}</td>
					<td>${onText}${differs ? html` <span class="tag" title="Gerät weicht vom Offline-Wert ab (z. B. durch Teach-Taste, Drehschalter oder Data Storage)">≠</span>` : nothing}${knobOverride ? html` <span class="tag">Drehschalter ${"LD"[this.s?.knob ?? 0]} übersteuert</span>` : nothing}</td>
					<td>${ro ? html`<button @click=${async () => { const r = await this.device.readKey(v.key); this.rowState = { ...this.rowState, [v.key]: { ok: r.ok, text: r.ok ? "gelesen" : isduMessage(r) } }; if (r.ok && r.value !== undefined) this.offline = { ...this.offline, [v.key]: r.value }; }}>Lesen</button>`
						: html`<button @click=${() => void this.writeKey(v.key, this.offline[v.key] ?? 0)}>Schreiben</button>`}</td></tr>`;
			})}</tbody></table></div></div></div>`;
	}

	// ---- teach
	private levelBox() {
		const s = this.s;
		if (!s) return nothing;
		const ch2 = s.p.teachCh === 2;
		const sp = ch2 ? s.p.sp1b : s.p.sp1, hy = (ch2 ? s.p.hyst2 : s.p.hyst1) || Math.round(sp * 0.1);
		const state = enumText(VAR_BY_KEY.teachState, s.teachState) + (s.tp1 ? " · TP1" : "") + (s.tp2 ? " · TP2" : "");
		return html`<div class="levelbox box"><div class="lvlbar"><i class="fill ${s.level > sp ? "free" : ""}" style="width:${(s.level / 16383) * 100}%"></i><i class="sp" style="left:${(sp / 16383) * 100}%"></i><i class="hy" style="left:${(Math.max(0, sp - hy) / 16383) * 100}%"></i></div>
			<div class="lvlscale"><span>0</span><span>4000</span><span>8000</span><span>12000</span><span>16383</span></div>
			<div class="row"><span>Empfangspegel <b>${s.level}</b></span><span>SP1 <b>${sp}</b></span><span>Funktionsreserve <b>${nf(s.qor)} ×</b></span><span>Teach-Zustand <b>${state}</b></span><span>QoT <b>${ch2 ? "–" : s.qot} %</b></span></div></div>`;
	}

	private pageTeach() {
		const s = this.s;
		const cmdBtn = (code: number, label: string, primary = false) => html`<button class=${primary ? "primary" : ""} @click=${() => void this.cmd(code)}>${label}</button>`;
		const selKey = (key: string) => html`<select @change=${async (e: Event) => { const r = await this.writeKey(key, Number((e.target as HTMLSelectElement).value)); if (!r.ok) this.say(isduMessage(r), "err"); }}>
			${Object.entries(VAR_BY_KEY[key].enum ?? {}).map(([k, t]) => html`<option value=${k} ?selected=${Number(k) === Number(this.online(key))}>${t}</option>`)}</select>`;
		return html`<div><h2>Teach-in</h2>
			<p class="muted">Beim Teach-in lernt der Sensor, welcher Empfangspegel „Strahl frei“ bzw. „Objekt“ bedeutet, und legt daraus den Schaltpunkt SP1 fest. Ausgelöst wird er am Gerät (Teach-Taste 1–3 s) oder über IO-Link mit dem <b>Systemkommando</b> (Index 2).</p>
			${this.levelBox()}
			<div class="grid2" style="margin-top:12px">
				<div class="box"><h3>1 · Einpunkt-Teach (freier Strahl)</h3>
					<p class="muted">Strahl frei machen, dann einlernen. SP1 = Freipegel × Faktor nach Teach-Empfindlichkeit (Index 80).</p>
					<label class="fld"><span>Teach-Empfindlichkeit (Index 80)</span>${selKey("teachMode")}</label>
					<div class="btns">${cmdBtn(0x41, "Teach SP1 (0x41)", true)}</div></div>
				<div class="box"><h3>2 · Zweipunkt-Teach (frei + Objekt)</h3>
					<p class="muted">TP1 bei freiem Strahl, TP2 mit Objekt im Strahl („Objekt in den Strahl halten“). SP1 liegt in der Mitte. Ideal für transparente Objekte.</p>
					<div class="btns">${cmdBtn(0x43, "TP1 speichern (0x43)")}${cmdBtn(0x44, "TP2 speichern (0x44)")}${cmdBtn(0x40, "Übernehmen (0x40)", true)}</div>
					<div class="row"><button @click=${() => void this.scene(H.sceneHold, 2)}>Acrylwürfel in den Strahl halten</button><button @click=${() => void this.scene(H.sceneHold, 0)}>Hand weg</button></div></div>
				<div class="box"><h3>3 · Dynamischer Teach (im laufenden Betrieb)</h3>
					<p class="muted">Start, Objekte durchfahren lassen, Stop. SP1 = Mitte zwischen kleinstem und größtem Pegel.</p>
					<div class="btns">${cmdBtn(0x47, "Start (0x47)")}${cmdBtn(0x48, "Stop (0x48)", true)}${cmdBtn(0x4f, "Abbrechen (0x4F)")}</div></div>
				<div class="box"><h3>Kanal</h3>
					<label class="fld"><span>Teach-in Channel (Index 58)</span>${selKey("teachCh")}</label>
					<p class="muted">Die Teach-Taste am Gerät lernt immer SSC1 (Q1) im Einpunkt-Verfahren ein.${s?.p.lockUi ? " Zurzeit gesperrt (Index 12)." : ""}</p></div>
			</div></div>`;
	}

	// ---- process data
	private pagePd() {
		const s = this.s;
		const ok = !!s?.pdValid;
		const w = s?.pd ?? 0;
		return html`<div><h2>Prozessdaten</h2>
			<p class="muted">Zyklisch, alle 2,3 ms, überträgt das Gerät 2 Byte Eingangsdaten an den Master (Ausgangsdaten: keine). Aufbau laut IODD: Bit 0 = QL1 (Schaltsignal Q1), Bit 1 = QL2 (Pin 2), Bit 2…15 = Empfangspegel (14 bit). Die FCU zeigt sie in Input-Register 500.</p>
			<div class="grid2"><div class="box"><h3>PD-In (2 Byte)</h3>
				<div class="pdhex">${ok ? html`<span>Byte 0: <b>${(w >> 8).toString(16).toUpperCase().padStart(2, "0")}</b></span><span>Byte 1: <b>${(w & 255).toString(16).toUpperCase().padStart(2, "0")}</b></span><span>binär <code>${w.toString(2).padStart(16, "0").replace(/(.{8})/, "$1 ")}</code></span>` : html`<span class="warn">Prozessdaten ungültig (kein IO-Link-Betrieb)</span>`}</div>
				<table class="tbl bits"><tr><th>Bit</th><th>Name</th><th>Wert</th></tr>
					<tr><td>0</td><td>QL1 – Schaltsignal Q1</td><td class=${w & 1 ? "on" : ""}>${ok ? w & 1 : "–"}</td></tr>
					<tr><td>1</td><td>QL2 – Pin 2 (${s ? enumText(VAR_BY_KEY.pin2Cfg, s.p.pin2Cfg) : "–"})</td><td class=${w & 2 ? "on" : ""}>${ok ? (w >> 1) & 1 : "–"}</td></tr>
					<tr><td>2…15</td><td>Empfangspegel</td><td>${ok ? w >> 2 : "–"}</td></tr></table></div>
			<div class="box"><h3>Ausgänge</h3><table class="kv">${s ? [
				["Q1 nach Zeitfunktion", s.q1 ? "1" : "0"],
				[`Pin 4 (SIO, ${enumText(VAR_BY_KEY.outType, s.p.outType)})`, pinLevel(s.q1, s.p.outType)],
				[`Pin 2 (${enumText(VAR_BY_KEY.outType2, s.p.outType2)})`, pinLevel(s.ql2, s.p.outType2)],
				["Wirksame Schaltlogik", effectiveLogic1(s) === 0 ? "hellschaltend" : "dunkelschaltend"],
				["Schaltspiele Q1", String(s.switchCount)],
			].map(([a, b]) => html`<tr><td>${a}</td><td>${b}</td></tr>`) : nothing}</table></div></div>
			<div class="box" style="margin-top:12px"><h3>Verlauf (30 s)</h3><div class="row"><label><input type="checkbox" @change=${(e: Event) => (this.trend.frozen = (e.target as HTMLInputElement).checked)}> anhalten</label>
				<span class="muted">grau: Empfangspegel (alle ${POLL_MS} ms abgefragt) · rot: SP1 · gestrichelt: SP1 − Hysterese · unten: Q1 und QL2</span></div><canvas class="trend"></canvas></div></div>`;
	}

	// ---- events
	private pageEvents() {
		const s = this.s;
		return html`<div><h2>Ereignisse</h2>
			<p class="muted">Ereignisse (Events) meldet das Gerät von sich aus über den Master: <b>kommt</b>/<b>geht</b> für Zustände (z. B. Verschmutzung), <b>einmalig</b> für Hinweise (z. B. Teach fehlgeschlagen). Der Master ergänzt eigene Port-Ereignisse (0x18xx). Die FCU hält die letzten 8 in den Registern 540..555.</p>
			<div class="box"><h3>Anstehend</h3>${s?.active.length ? s.active.map((c) => { const e = eventInfo(c); return html`<div class="msg ${e.type === "Fehler" ? "err" : ""}"><b>${hex(c)} ${e.text}</b> <span class="muted">(${e.type})</span><p>${e.fix}</p></div>`; }) : html`<p class="muted">keine</p>`}</div>
			<div class="box" style="margin-top:12px"><h3>Protokoll</h3><div class="row"><button @click=${() => { this.device.events.length = 0; this.requestUpdate(); }}>Liste leeren</button></div>
				<table class="tbl"><tr><th>Zeit</th><th>Quelle</th><th>Code</th><th>Modus</th><th>Typ</th><th>Text</th></tr>
				${this.device.events.map((e) => { const i = eventInfo(e.code); return html`<tr class=${i.type === "Fehler" ? "err" : i.type === "Warnung" ? "warnrow" : ""}><td>${tm(e.t)}</td><td>${e.master ? "Master Port 1" : "Gerät"}</td><td>${hex(e.code)}</td><td>${e.mode}</td><td>${i.type}</td><td>${i.text}</td></tr>`; })}</table></div></div>`;
	}

	// ---- diagnosis
	private pageDiag() {
		const s = this.s;
		const ok = !!s?.pdValid;
		const v = (x: number | string) => (ok ? String(x) : "–");
		const warn = (s?.p.qorWarn ?? 15) / 10;
		return html`<div><h2>Diagnose</h2>
			<div class="cards">${[
				["Empfangspegel", v(s?.level ?? 0), "Digits"], ["Funktionsreserve", ok ? nf(s?.qor ?? 0) : "–", "×"], ["Quality of Teach", v(s?.qot ?? 0), "%"],
				["Temperatur", v(s?.temperature ?? 0), "°C"], ["Schaltspiele", v(s?.switchCount ?? 0), ""], ["Betriebsstunden", v(s?.hours ?? 0), "h"],
			].map(([l, val, u]) => html`<div class="card"><div class="lbl">${l}</div><div class="val"><b>${val}</b> ${u}</div></div>`)}</div>
			<div class="grid2"><div class="box"><h3>Gerätezustand (Index 36/37)</h3><table class="kv">
				<tr><td>Device Status</td><td>${ok && s ? `${s.devStatus} – ${enumText(VAR_BY_KEY.devStatus, s.devStatus)}` : "–"}</td></tr>
				<tr><td>Detailed Device Status</td><td>${ok && s ? (s.active.length ? s.active.map((c) => hex(c)).join(", ") : "leer") : "–"}</td></tr>
				<tr><td>Sender</td><td>${s?.p.senderOff ? "aus (Funktionsprüfung)" : "aktiv"}</td></tr>
				<tr><td>Warnschwelle</td><td>${nf(warn, 1)} ×</td></tr>
				<tr><td>Verschmutzung (nur Simulation)</td><td>${Math.round((s?.dirt ?? 0) * 100)} %</td></tr></table></div>
			<div class="box"><h3>Funktionsreserve</h3><p class="muted">Verhältnis aus Empfangspegel bei freiem Strahl und Schaltpunkt SP1. Sinkt sie (Verschmutzung, Dejustage), warnt der Sensor, <b>bevor</b> er falsch schaltet – vorausschauende Wartung.</p>
				<div class="lvlbar qorbar"><i class="fill ${(s?.qor ?? 0) < warn ? "bad" : "free"}" style="width:${Math.min(100, ((s?.qor ?? 0) / 4) * 100)}%"></i><i class="sp" style="left:${(warn / 4) * 100}%"></i></div>
				<div class="lvlscale"><span>0</span><span>1</span><span>2</span><span>3</span><span>4</span></div>
				<div class="btns" style="margin-top:8px"><button @click=${() => void this.cmd(0xa0)}>Diagnose zurücksetzen (0xA0)</button></div></div></div></div>`;
	}

	// ---- ISDU console
	private async isduConsole(op: "r" | "w"): Promise<void> {
		const idx = Number(this.isduIdx?.value ?? 0), sub = Number(this.isduSub?.value ?? 0);
		let data: number[] = [];
		if (op === "w") {
			const d = parseHex(this.isduData?.value ?? "");
			if (!d) {
				this.say("Hex-Daten ungültig", "err");
				return;
			}
			data = d;
		}
		const r = await this.device.isdu(op, idx, sub, data, "Konsole");
		const p = PARAM_BY_IDX[idx];
		let dec = "";
		if (r.ok && op === "r" && p) {
			if (p.subs && !sub) dec = Object.entries(decodeRecord(p, r.data)).map(([k, val]) => `${VAR_BY_KEY[k].sub}: ${VAR_BY_KEY[k].name} = ${enumText(VAR_BY_KEY[k], val)}`).join(" · ");
			else {
				const v = sub ? p.subs?.find((x) => x.sub === sub) : (p as unknown as typeof VARS[number]);
				if (v && v.type !== "ArrayT" && v.type !== "ProcessDataT") {
					const val = decodeSimple(v.type === "BooleanT" ? { ...v, type: "UIntegerT", bits: 8 } : v, r.data);
					dec = `${v.name} = ${enumText(v, val)}`;
				}
			}
		}
		this.isduResult = r.ok ? html`<b class="okc">OK</b> ${op === "r" ? html`<code>${toHex(r.data)}</code> (${r.data.length} Byte)<div>${dec}</div>` : "geschrieben"}` : html`<b class="warn">Fehler</b> ${isduMessage(r)}`;
	}

	private pageIsdu() {
		return html`<div><h2>ISDU-Konsole</h2>
			<p class="muted">Direkter azyklischer Zugriff wie ein SPS-Baustein „IOL_CALL“: Index, Subindex, Daten als Hex-Bytes (Big Endian). Subindex 0 = ganzer Datensatz. Fehlerantworten kommen als Code 0x80xx. In der FCU läuft jeder Zugriff über das ISDU-Postfach (Holding 524..543) – genauso kann ihn eine SPS über Modbus auslösen.</p>
			<div class="box"><div class="row">
				<label>Index <input data-ref="isdu-idx" type="number" value="60" style="width:80px"></label>
				<label>Subindex <input data-ref="isdu-sub" type="number" value="0" style="width:60px"></label>
				<label>Daten (hex) <input data-ref="isdu-data" placeholder="z. B. 1F 40 00 00" style="width:200px"></label>
				<button @click=${() => void this.isduConsole("r")}>Lesen</button><button class="primary" @click=${() => void this.isduConsole("w")}>Schreiben</button></div>
				<div class="row"><select @change=${(e: Event) => { const t = e.target as HTMLSelectElement; if (!t.value || !this.isduIdx || !this.isduSub) return; this.isduIdx.value = t.value; this.isduSub.value = "0"; void this.isduConsole("r"); }}>
					<option value="">Index wählen …</option>${PARAMS.map((p) => html`<option value=${p.idx}>${p.idx} (${hex(p.idx)}) – ${p.name}</option>`)}</select>
				<select @change=${(e: Event) => { const t = e.target as HTMLSelectElement; if (!t.value || !this.isduIdx || !this.isduSub || !this.isduData) return; this.isduIdx.value = "2"; this.isduSub.value = "0"; this.isduData.value = Number(t.value).toString(16).toUpperCase().padStart(2, "0"); t.value = ""; }}>
					<option value="">Systemkommando …</option>${SYSTEM_COMMANDS.map((c) => html`<option value=${c.code}>${hex(c.code, 2)} ${c.name}</option>`)}</select></div>
				<div class="isdures">${this.isduResult ?? nothing}</div></div>
			<div class="box" style="margin-top:12px"><h3>Protokoll aller ISDU-Zugriffe dieser Seite</h3><table class="tbl"><tr><th>Zeit</th><th>Quelle</th><th>Dienst</th><th>Index.Sub</th><th>Parameter</th><th>Daten</th><th>Ergebnis</th></tr>
				${this.device.isduLog.slice(0, 80).map((e) => html`<tr><td>${tm(e.t)}</td><td>${e.source}</td><td>${e.op === "r" ? "Lesen" : "Schreiben"}</td><td><code>${e.idx}.${e.sub}</code></td><td>${PARAM_BY_IDX[e.idx]?.name ?? "?"}</td><td><code>${toHex(e.data)}</code></td><td>${e.result.ok ? "OK" : html`<span class="warn">${isduMessage(e.result)}</span>`}</td></tr>`)}</table></div>
			<details class="box"><summary>Fehlercodes</summary><table class="tbl">${Object.entries(ISDU_ERR).map(([c, t]) => html`<tr><td><code>${hex(Number(c))}</code></td><td>${t}</td></tr>`)}</table></details></div>`;
	}

	// ---- IODD
	private pageIodd() {
		const did = this.s?.port.otherDevice ? DEVICE_ID_ALT : DEVICE_ID;
		const xml = ioddXml(did);
		return html`<div><h2>IODD – Gerätebeschreibung</h2>
			<p class="muted">Die IODD (IO Device Description) ist eine XML-Datei des Herstellers. Aus ihr baut jede IO-Link-Software Menüs, Wertebereiche und Prozessdaten-Aufbau – ohne gerätespezifische Programmierung. Hier eine vereinfachte, didaktische IODD des Lehrmodells.</p>
			<div class="row"><button @click=${() => this.download("RL16-IOL-IODD-Lehrmodell.xml", xml, "application/xml")}>IODD herunterladen (.xml)</button><span class="muted">Vendor-ID ${hex(VENDOR_ID)} · Device-ID ${hex(did, 6)} · ${Object.keys(EVENTS).length} Ereignisse</span></div>
			<pre class="xml">${xml}</pre></div>`;
	}

	private download(name: string, text: string, type: string): void {
		const a = document.createElement("a");
		a.href = URL.createObjectURL(new Blob([text], { type }));
		a.download = name;
		a.click();
		setTimeout(() => URL.revokeObjectURL(a.href), 1000);
	}

	// ---- backup
	private async exportParams(): Promise<void> {
		const { values, errors } = await this.device.readParams();
		if (errors.length) this.say(`Nicht alle gelesen: ${errors.join("; ")}`, "warn");
		const json = JSON.stringify({ geraet: "RL-16 IOL", seriennummer: this.ident.serial ?? "", datum: new Date().toISOString(), parameter: values }, null, 2);
		this.download(`RL16-IOL-${this.ident.serial || "parameter"}.json`, json, "application/json");
	}
	private async importParams(file: File): Promise<void> {
		try {
			const obj = JSON.parse(await file.text()) as { parameter?: Record<string, Value> };
			const errs: string[] = [];
			for (const [k, v] of Object.entries(obj.parameter ?? {})) {
				if (!DS_KEYS.includes(k)) continue;
				const r = await this.device.writeKey(k, v, "Import");
				if (!r.ok) errs.push(`${k}: ${isduMessage(r)}`);
			}
			this.say(errs.length ? "Teilweise abgelehnt: " + errs.join("; ") : "Parameter geschrieben", errs.length ? "warn" : "ok");
			await this.readAllOnline(true);
		} catch (e) {
			this.say("Datei ungültig: " + (e as Error).message, "err");
		}
	}
	private pageBackup() {
		const reset = (code: number, label: string) => html`<button @click=${async () => { const r = await this.cmd(code); if (r.ok) await this.readAllOnline(true); }}>${label}</button>`;
		return html`<div><h2>Sichern & Werkseinstellung</h2>
			<div class="grid2"><div class="box"><h3>Parametersatz</h3><p class="muted">Alle Data-Storage-Parameter als JSON sichern bzw. ins Gerät schreiben (über ISDU).</p>
				<div class="btns"><button @click=${() => void this.exportParams()}>Exportieren</button>
					<label class="filebtn">Importieren<input type="file" accept=".json" hidden @change=${(e: Event) => { const f = (e.target as HTMLInputElement).files?.[0]; if (f) void this.importParams(f); }}></label></div></div>
			<div class="box"><h3>Gerät zurücksetzen</h3><div class="btns">${reset(0x81, "Application Reset (0x81)")}${reset(0x82, "Werkseinstellung (0x82)")}${reset(0x80, "Neustart (0x80)")}</div>
				<p class="muted">Werkseinstellung meldet das Gerät dem Master (Data-Storage-Upload) – sonst würde der Master beim nächsten Hochlauf die alten Werte zurückschreiben.</p></div></div></div>`;
	}
}

declare global {
	interface HTMLElementTagNameMap {
		"iolink-sensor-app": IolinkSensorApp;
	}
}
