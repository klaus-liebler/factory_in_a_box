// MQTT: the connection to the broker and, per register, whether its changes are published (checkbox). Changes
// are a draft until "Übernehmen"; the device stores them.
import { LitElement, html, nothing } from "lit";
import { customElement, state } from "lit/decorators.js";
import { live } from "lit/directives/live.js";
import "./mqtt.css";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { openWorkspace, setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { mqtt } from "../../../generated/ws-protocol.ts";
import type { RegisterDef } from "../../../generated/register-map.ts";
import { Poller } from "../../core/poller.ts";
import {
	fetchMqttSettings, fetchMqttStatus, isSelected, MQTT_REGIONS, mqttName, mqttStatusText, samePasswordOwner, saveMqttSettings, select,
	type MqttSettings, type MqttStatus,
} from "../../core/mqtt.ts";

const ALL = MQTT_REGIONS.flatMap((r) => r.registers);

@customElement("mqtt-app")
export class MqttApp extends LitElement implements WorkspaceApp {
	@state() private status: MqttStatus | null = null;
	/** The settings in the device and the ones being edited. */
	@state() private stored: MqttSettings | null = null;
	@state() private draft: MqttSettings | null = null;
	@state() private password = "";
	@state() private message = "";
	@state() private failed = false;
	@state() private busy = false;

	private readonly poller = new Poller(this, async () => {
		this.status = await fetchMqttStatus();
		if (!this.stored) await this.load();
	}, 2000);

	protected createRenderRoot() {
		return this;
	}

	onShow(): void {
		this.poller.start();
	}

	onHide(): void {
		this.poller.stop();
	}

	private get changed(): boolean {
		return this.password !== "" || JSON.stringify(this.draft) !== JSON.stringify(this.stored);
	}

	private async load(): Promise<void> {
		this.stored = this.draft = await fetchMqttSettings();
		this.password = "";
	}

	private async apply(): Promise<void> {
		if (!this.draft || !this.stored || this.busy) return;
		this.busy = true;
		try {
			await saveMqttSettings(this.draft, this.stored, this.password);
			await this.load();
			this.failed = false;
			this.message = "Übernommen.";
		} catch (e) {
			this.failed = true;
			this.message = (e as Error).message;
		} finally {
			this.busy = false;
			this.poller.refresh();
		}
	}

	private discard(): void {
		this.draft = this.stored;
		this.password = this.message = "";
	}

	private edit(change: Partial<MqttSettings>): void {
		if (this.draft) this.draft = { ...this.draft, ...change };
		this.message = "";
	}

	private choose(regs: readonly RegisterDef[], on: boolean): void {
		if (this.draft) this.edit(select(this.draft, regs, on));
	}

	protected willUpdate(): void {
		setAppStatus(this, this.poller.status("Lade MQTT-Einstellungen …"));
		const idle = !this.draft || this.busy;
		setAppRibbon(this, [
			{ id: "mqtt", label: "MQTT", groups: [
				{ label: "Einstellungen", commands: [
					{ id: "apply", label: "Übernehmen", icon: "apply", disabled: idle || !this.changed, title: "Im Gerät speichern und anwenden", run: () => void this.apply() },
					{ id: "discard", label: "Verwerfen", icon: "reset", disabled: idle || !this.changed, title: "Zurück zu den gespeicherten Einstellungen", run: () => this.discard() },
				] },
				{ label: "Auswahl", commands: [
					{ id: "all", label: "Alle", icon: "add", disabled: idle, title: "Alle Werte bei Änderung veröffentlichen", run: () => this.choose(ALL, true) },
					{ id: "none", label: "Keine", icon: "clear", disabled: idle, title: "Keinen Wert von selbst veröffentlichen", run: () => this.choose(ALL, false) },
				] },
				{ label: "Weitere", commands: [
					{ id: "registers", label: "Register", icon: "registers", title: "Die aktuellen Werte", run: () => openWorkspace("/registers") },
				] },
			] },
		]);
	}

	private renderConnection(d: MqttSettings, stored: MqttSettings) {
		const text = (key: "host" | "user" | "baseTopic", label: string, max: number, placeholder = "") => html`
			<label>${label}<input name=${key} maxlength=${max} placeholder=${placeholder} .value=${live(d[key])}
				@input=${(e: Event) => this.edit({ [key]: (e.target as HTMLInputElement).value.trim() })} /></label>`;
		const num = (key: "port" | "intervalMs", label: string, min: number) => html`
			<label>${label}<input name=${key} type="number" min=${min} max="65535" .value=${live(String(d[key]))}
				@change=${(e: Event) => this.edit({ [key]: Math.min(65535, Math.max(min, Math.round(Number((e.target as HTMLInputElement).value)))) })} /></label>`;
		const passwordHint = !stored.hasPassword ? "" : samePasswordOwner(d, stored) ? "gespeichert" : "neu eingeben";
		return html`
			<label class="mqtt-check"><input name="enabled" type="checkbox" .checked=${live(d.enabled)}
				@change=${(e: Event) => this.edit({ enabled: (e.target as HTMLInputElement).checked })} /> Mit dem Broker verbinden</label>
			<div class="mqtt-form">
				${text("host", "Broker (Name oder IPv4-Adresse)", 63, "broker.local")}
				${num("port", "Port", 1)}
				${text("user", "Benutzer", 31, "ohne Anmeldung")}
				<label>Passwort<input name="password" type="password" autocomplete="new-password" maxlength="63" placeholder=${passwordHint} .value=${live(this.password)}
					@input=${(e: Event) => { this.password = (e.target as HTMLInputElement).value; this.message = ""; }} /></label>
				${text("baseTopic", "Basis-Topic", 47)}
				${num("intervalMs", "Prüfen alle (ms)", 20)}
			</div>
			<p class="panel-text">Ohne Verschlüsselung: Passwort und Werte sind im Netzwerk lesbar.</p>`;
	}

	private renderRegion(d: MqttSettings, title: string, registers: readonly RegisterDef[]) {
		const on = registers.filter((r) => isSelected(d, r)).length;
		return html`
			<div class="panel-section mqtt-region">
				<label class="mqtt-check panel-label"><input type="checkbox" .checked=${live(on === registers.length)} .indeterminate=${on > 0 && on < registers.length}
					@change=${(e: Event) => this.choose(registers, (e.target as HTMLInputElement).checked)} /> ${title}</label>
				${registers.map((r) => html`
					<label class="mqtt-check" title=${r.description ?? ""}><input type="checkbox" name=${r.name} .checked=${live(isSelected(d, r))}
						@change=${(e: Event) => this.choose([r], (e.target as HTMLInputElement).checked)} />
						<span>${mqttName(r)}${r.bank === "holding" ? html` <span class="register-bank-tag register-bank-holding">schreibbar</span>` : nothing}
							<small>${r.description ?? ""}</small></span></label>`)}
			</div>`;
	}

	render() {
		const { status, draft, stored } = this;
		return html`
			<div class="container">
				<div class="panel-section">
					<div class="panel-label">Verbindung</div>
					<p class="panel-text"><span class="led ${status?.state === mqtt.State.Online ? "on green" : status ? "" : "unknown"}"></span>
						${status ? `${mqttStatusText(status)} · ${status.published} veröffentlicht, ${status.received} empfangen` : "Noch keine Daten geladen."}</p>
					${draft && stored ? this.renderConnection(draft, stored) : nothing}
					${this.message ? html`<p class="status-text ${this.failed ? "status-error" : ""}">${this.message}</p>` : nothing}
				</div>
				${draft ? html`
					<div class="panel-section">
						<div class="panel-label">Werte bei Änderung veröffentlichen</div>
						<p class="panel-text">Angehakte Werte gehen bei jeder Änderung an <code>${draft.baseTopic}/value/&lt;Name&gt;</code>. Jeder Wert, auch ein nicht
							angehakter, wird auf eine Nachricht an <code>${draft.baseTopic}/get/&lt;Name&gt;</code> einmal veröffentlicht und, wenn er schreibbar ist,
							mit <code>${draft.baseTopic}/set/&lt;Name&gt;</code> geschrieben.</p>
					</div>
					<div class="mqtt-regions">${MQTT_REGIONS.map((r) => this.renderRegion(draft, r.title, r.registers))}</div>` : nothing}
			</div>
		`;
	}
}
