// RoArm-Servos: commissioning of the Feetech servos of the RoArm-M3 (ws roarm.Servo*, src/features/roarm/roarm.cpp).
// Bus scan, check of the arm's seven IDs (11..17, servo-setup-model.ts), communication test, the memory table of
// one servo (live values and settings, writable) and a new ID. While the page talks to the servos the firmware's
// arm operation rests (service mode, kept alive by this page's polling); leaving the page ends it and the
// firmware looks for the arm's servos again - no restart needed after new IDs.
import { LitElement, html, nothing } from "lit";
import { customElement, state } from "lit/decorators.js";
import "./servo-setup.css";
import { roarm } from "../../../generated/ws-protocol.ts";
import { wsRequest } from "../../core/ws-client.ts";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { Poller } from "../../core/poller.ts";
import {
	ARM_SERVOS, CALIBRATE_MIDDLE, EEPROM_END, FACTORY_ID, GOAL_POSITION, LIVE, MAX_ID, SETTINGS, TORQUE_ENABLE, addPing, encode, errors,
	firmwareVersion, jointOf, newIdProblem, pingSummary, raw, scanChunks, show, value, type Field, type PingStats,
} from "./servo-setup-model.ts";

const NS = roarm.NAMESPACE_ID;
const R = roarm.ServoResult;
const POLL_MS = 1000;
const TEST_PINGS = 100;

const RESULT_TEXT: Record<number, string> = {
	[R.NoAnswer]: "antwortet nicht",
	[R.Busy]: "abgelehnt: eine Mission läuft oder das SPS-Programm steuert den Arm",
	[R.Invalid]: "unzulässige Anfrage",
};

@customElement("servo-setup-app")
export class ServoSetupApp extends LitElement implements WorkspaceApp {
	/** Service mode requested by this page (the firmware ends it 10 s after the last request). */
	@state() private service = false;
	/** IDs that answered the last scan or check. */
	@state() private found: number[] = [];
	@state() private scanned = false;
	@state() private selected: number | null = null;
	@state() private memory: number[] | null = null;
	@state() private stats: PingStats | null = null;
	@state() private progress = "";
	@state() private message = "";
	@state() private failed = false;
	@state() private busy = false;
	@state() private newId = ARM_SERVOS[0].id;
	@state() private goal = 2047;
	private edits = new Map<number, string>();
	private readonly poller = new Poller(this, () => this.poll(), POLL_MS);

	protected createRenderRoot() {
		return this;
	}

	onShow(): void {
		this.poller.start();
	}

	onHide(): void {
		this.poller.stop();
		if (this.service) void this.endService();
	}

	private say(text: string, failed = false) {
		this.message = text;
		this.failed = failed;
	}

	private check(result: roarm.ServoResult, what: string): boolean {
		if (result === R.Ok) return true;
		this.say(`${what}: ${RESULT_TEXT[result] ?? result}`, true);
		if (result === R.Busy) this.service = false;
		return false;
	}

	private ping(firstId: number, count: number) {
		this.service = true;
		return wsRequest(NS, (c) => roarm.ServoPingRequest.encode({ firstId, count }, c), roarm.ServoPingResponse);
	}

	/** Keeps service mode alive and the selected servo's values current. */
	private async poll(): Promise<void> {
		if (!this.service || this.busy) return;
		if (this.selected !== null) await this.read(this.selected, true);
		else await this.ping(ARM_SERVOS[0].id, ARM_SERVOS.length);
	}

	private async run(what: () => Promise<void>) {
		if (this.busy) return;
		this.busy = true;
		try {
			await what();
		} catch (e) {
			this.say((e as Error).message, true);
		} finally {
			this.busy = false;
			this.progress = "";
		}
	}

	private scan() {
		return this.run(async () => {
			const found: number[] = [];
			const chunks = scanChunks();
			for (const [i, c] of chunks.entries()) {
				this.progress = `Suche … ID ${c.firstId} (${Math.round((i / chunks.length) * 100)} %)`;
				const r = await this.ping(c.firstId, c.count);
				if (!this.check(r.result, "Bus-Scan")) return;
				found.push(...r.found);
			}
			this.setFound(found);
			this.say(found.length ? `${found.length} Servo(s) gefunden: ${found.join(", ")}` : "Kein Servo antwortet (Versorgung, Kabel, Baudrate 1 Mbit/s?)", !found.length);
		});
	}

	private checkArm() {
		return this.run(async () => {
			const r = await this.ping(ARM_SERVOS[0].id, ARM_SERVOS.length);
			if (!this.check(r.result, "Arm-Servos prüfen")) return;
			this.setFound([...this.found.filter((id) => !jointOf(id)), ...r.found]);
			const missing = ARM_SERVOS.filter((s) => !r.found.includes(s.id));
			this.say(missing.length ? `Es fehlen: ${missing.map((s) => `${s.id} (${s.joint})`).join(", ")}` : "Alle sieben Arm-Servos antworten", missing.length > 0);
		});
	}

	private setFound(ids: number[]) {
		this.found = [...new Set(ids)].sort((a, b) => a - b);
		this.scanned = true;
		if (this.selected === null && this.found.length === 1) void this.select(this.found[0]);
	}

	private async select(id: number) {
		this.selected = id;
		this.memory = null;
		this.stats = null;
		this.edits.clear();
		const free = ARM_SERVOS.find((s) => !this.found.includes(s.id));
		this.newId = jointOf(id) ? id : (free?.id ?? id);
		await this.run(() => this.read(id));
	}

	private async read(id: number, quiet = false) {
		this.service = true;
		const r = await wsRequest(NS, (c) => roarm.ServoReadRequest.encode({ id }, c), roarm.ServoReadResponse);
		if (id !== this.selected) return;
		if (r.result !== R.Ok) {
			if (!quiet || r.result === R.Busy) this.check(r.result, `Servo ${id}`);
			else this.say(`Servo ${id} antwortet nicht`, true);
			return;
		}
		this.memory = r.memory;
		this.goal = raw(r.memory, { address: 56, size: 2 });
		if (!quiet) this.say(`Servo ${id} gelesen`);
	}

	private write(address: number, data: number[], what: string) {
		const id = this.selected;
		if (id === null) return Promise.resolve();
		return this.run(async () => {
			const r = await wsRequest(NS, (c) => roarm.ServoWriteRequest.encode({ id, address, data }, c), roarm.ServoWriteResponse);
			if (this.check(r.result, what)) {
				this.say(`${what}: geschrieben${address < EEPROM_END ? " (EEPROM, bleibt erhalten)" : ""}`);
				this.edits.delete(address);
				await this.read(id, true);
			}
		});
	}

	private writeField(f: Field) {
		const text = this.edits.get(f.address);
		const bytes = text === undefined ? null : encode(f, Number(text.replace(",", ".")));
		if (!bytes) {
			this.say(`${f.label}: Wert ${f.min ?? ""} bis ${f.max ?? ""}${f.scale ? ` (Rohwert, ×${f.scale})` : ""}`, true);
			return;
		}
		void this.write(f.address, bytes, f.label);
	}

	private setId() {
		const id = this.selected;
		if (id === null) return;
		const problem = newIdProblem(id, this.newId, this.found);
		if (problem) {
			this.say(problem, true);
			return;
		}
		const newId = this.newId;
		if (!confirm(`Servo ${id} bekommt die ID ${newId}${jointOf(newId) ? ` (${jointOf(newId)})` : ""}. Nur dieser eine Servo darf die ID ${id} haben. Weiter?`)) return;
		void this.run(async () => {
			const r = await wsRequest(NS, (c) => roarm.ServoSetIdRequest.encode({ id, newId }, c), roarm.ServoSetIdResponse);
			if (!this.check(r.result, `ID ${id} → ${newId}`)) return;
			this.found = [...this.found.filter((x) => x !== id), newId].sort((a, b) => a - b);
			this.selected = newId;
			await this.read(newId, true);
			this.say(`Servo hat jetzt die ID ${newId}${jointOf(newId) ? ` (${jointOf(newId)})` : ""}`);
		});
	}

	private commTest() {
		const id = this.selected;
		if (id === null) return;
		void this.run(async () => {
			let s: PingStats = { sent: 0, ok: 0, minMs: Infinity, maxMs: 0, sumMs: 0 };
			for (let i = 0; i < TEST_PINGS; i++) {
				const t = performance.now();
				const r = await this.ping(id, 1);
				if (r.result === R.Busy) return void this.check(r.result, "Kommunikationstest");
				s = addPing(s, r.found.includes(id), performance.now() - t);
				this.stats = s;
				this.progress = `Kommunikationstest ${i + 1}/${TEST_PINGS}`;
			}
			this.say(`Kommunikationstest Servo ${id}: ${pingSummary(s)}`, s.ok < s.sent);
		});
	}

	private async endService() {
		this.service = false;
		try {
			const r = await wsRequest(NS, (c) => roarm.ServoServiceEndRequest.encode({}, c), roarm.ServoServiceEndResponse);
			this.say(`Inbetriebnahme beendet: ${r.answering} von 7 Arm-Servos antworten, der Arm-Betrieb läuft wieder`, r.answering < 7);
		} catch (e) {
			this.say((e as Error).message, true);
		}
	}

	protected willUpdate(): void {
		setAppStatus(this, this.progress ? { text: this.progress, kind: "busy" }
			: this.message ? { text: this.message, kind: this.failed ? "error" : "ok" } : { text: "Bereit", kind: "idle" });
		const none = this.selected === null || this.busy;
		const torque = this.memory ? this.memory[TORQUE_ENABLE] !== 0 : false;
		setAppRibbon(this, [
			{ id: "servos", label: "Servos", groups: [
				{ label: "Bus", commands: [
					{ id: "check", label: "Arm-Servos prüfen", icon: "robot", disabled: this.busy, title: "Antworten die IDs 11 bis 17?", run: () => void this.checkArm() },
					{ id: "scan", label: "Bus scannen", icon: "filter", disabled: this.busy, title: `Ping an alle IDs 0 bis ${MAX_ID} (ca. 2 s)`, run: () => void this.scan() },
					{ id: "end", label: "Beenden", icon: "stop", disabled: !this.service || this.busy, title: "Inbetriebnahme beenden: der Arm-Betrieb läuft wieder, die Arm-Servos werden neu gesucht", run: () => void this.endService() },
				] },
				{ label: "Servo", commands: [
					{ id: "read", label: "Lesen", icon: "refresh", disabled: none, run: () => void this.run(() => this.read(this.selected!)) },
					{ id: "test", label: "Kommunikationstest", icon: "network", disabled: none, title: `${TEST_PINGS} Pings an den gewählten Servo`, run: () => this.commTest() },
					{ id: "torque", label: torque ? "Drehmoment aus" : "Drehmoment an", icon: torque ? "pause" : "run", disabled: none || !this.memory,
						title: "Aus: der Servo lässt sich von Hand drehen", run: () => void this.write(TORQUE_ENABLE, [torque ? 0 : 1], "Drehmoment") },
					{ id: "middle", label: "Mitte setzen", icon: "home", disabled: none, title: "Die jetzige Stellung wird zur Mitte 2048 (Mittenkorrektur im Servo gespeichert)",
						run: () => confirm("Die jetzige Stellung des Servos wird seine Mitte (2048). Weiter?") && void this.write(TORQUE_ENABLE, [CALIBRATE_MIDDLE], "Mitte setzen") },
				] },
			] },
		]);
	}

	private servoList() {
		const ids = [...new Set([...ARM_SERVOS.map((s) => s.id), ...this.found])].sort((a, b) => a - b);
		return html`
			<div class="ss-list">
				<b>ID</b><b>Gelenk</b><b>Bedeutung</b><b>Bus</b>
				${ids.map((id) => {
					const on = this.found.includes(id);
					const arm = ARM_SERVOS.find((s) => s.id === id);
					return html`<div class="ss-item ${id === this.selected ? "sel" : ""}" @click=${() => on && void this.select(id)} title=${on ? "Auswählen" : "Antwortet nicht"}>
						<b>${id}</b>
						<span>${arm?.joint ?? html`<span class="muted">${id === FACTORY_ID ? "neu (Werks-ID)" : "-"}</span>`}</span>
						<span class="muted">${arm?.meaning ?? (id === FACTORY_ID ? "ID ab Werk: umstellen auf 11 bis 17" : "nicht vom Arm genutzt")}</span>
						<span>${!this.scanned ? html`<span class="muted">?</span>` : on ? html`<span class="ss-chip ok">antwortet</span>` : html`<span class="ss-chip bad">fehlt</span>`}</span>
					</div>`;
				})}
			</div>`;
	}

	private details(id: number, m: number[]) {
		const errs = errors(m);
		return html`
			<h3>Servo ${id}${jointOf(id) ? ` · ${jointOf(id)}` : ""} <span class="muted">Firmware ${firmwareVersion(m)}</span>
				${errs.length ? html`<span class="ss-chip bad">Fehler: ${errs.join(", ")}</span>` : html`<span class="ss-chip ok">kein Fehler</span>`}</h3>
			<div class="ss-cols">
				<section class="panel-section">
					<h4>Live</h4>
					<table class="ss-table">${LIVE.map((f) => html`<tr><td>${f.label}</td><td><b>${show(m, f)}</b></td></tr>`)}</table>
					<div class="ss-row">
						<label>Position anfahren <input type="number" min="0" max="4095" .value=${String(this.goal)} @input=${(e: Event) => (this.goal = Number((e.target as HTMLInputElement).value))} /></label>
						<button ?disabled=${this.busy || !(this.goal >= 0 && this.goal <= 4095)} @click=${() => void this.write(GOAL_POSITION, encode({ address: GOAL_POSITION, size: 2, label: "" }, this.goal)!, "Sollposition")}
							title="Schaltet das Drehmoment ein; Vorsicht, wenn der Servo im Arm sitzt">Fahren</button>
					</div>
				</section>
				<section class="panel-section">
					<h4>Neue ID</h4>
					<div class="ss-row">
						<select @change=${(e: Event) => (this.newId = Number((e.target as HTMLSelectElement).value))}>
							${ARM_SERVOS.map((s) => html`<option value=${s.id} ?selected=${s.id === this.newId}>${s.id} · ${s.joint}${this.found.includes(s.id) ? " (belegt)" : ""}</option>`)}
							<option value=${FACTORY_ID} ?selected=${this.newId === FACTORY_ID}>${FACTORY_ID} · Werks-ID</option>
						</select>
						<input type="number" min="0" max=${MAX_ID} .value=${String(this.newId)} @input=${(e: Event) => (this.newId = Number((e.target as HTMLInputElement).value))} />
						<button ?disabled=${this.busy} @click=${() => this.setId()}>ID setzen</button>
					</div>
					<p class="muted">Nur ein Servo mit der ID ${id} darf am Bus sein. Neue Servos haben die ID ${FACTORY_ID}: einzeln anschließen, ID vergeben, den nächsten anschließen.</p>
					${this.stats ? html`<h4>Kommunikationstest</h4><p>${pingSummary(this.stats)}</p>` : nothing}
				</section>
				<section class="panel-section">
					<h4>Einstellungen</h4>
					<table class="ss-table">${SETTINGS.map((f) => html`<tr>
						<td title="Adresse ${f.address}${f.address < EEPROM_END ? ", EEPROM" : ", RAM: gilt bis zum Ausschalten"}">${f.label}</td>
						<td><b>${show(m, f)}</b></td>
						<td>${f.writable ? html`<input type="number" step="any" .value=${this.edits.get(f.address) ?? String(value(m, f))}
								@input=${(e: Event) => this.edits.set(f.address, (e.target as HTMLInputElement).value)} />
							<button ?disabled=${this.busy} @click=${() => this.writeField(f)}>Schreiben</button>` : nothing}</td>
					</tr>`)}</table>
				</section>
			</div>
			<details><summary>Speichertabelle (hex)</summary>
				<pre class="ss-hex">${m.map((b, i) => `${i % 16 === 0 ? `${i ? "\n" : ""}${i.toString().padStart(2, "0")}: ` : ""}${b.toString(16).padStart(2, "0")} `).join("")}</pre>
			</details>`;
	}

	render() {
		return html`
			<div class="container servo-setup">
				<p class="ss-note">
					${this.service ? html`<b>Inbetriebnahme aktiv: der Arm-Betrieb ruht.</b> ` : nothing}
					RoArm Teach erwartet die IDs 11 bis 17 (Tabelle). Die Seite spricht die Servos direkt an; solange sie das tut, sendet die Firmware keine Stellungen an den Arm.
					Beim Beenden fährt der Arm in die Stellung von vorher.
				</p>
				<div class="ss-main">
					<div>${this.servoList()}</div>
					<div>${this.selected !== null && this.memory ? this.details(this.selected, this.memory)
						: html`<p class="muted">${this.scanned ? "Einen antwortenden Servo in der Tabelle wählen." : "„Arm-Servos prüfen“ oder „Bus scannen“."}</p>`}</div>
				</div>
			</div>`;
	}
}
