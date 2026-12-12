// Communication: every link of the device - protocol and transport - with its state, message counters and
// rates, errors, the last message, and the connected clients (docs/communication-monitor.md). The device
// answers only while the page is shown. Below, the trace: the last operations on all links, one line each
// (core/comm-trace.ts), with a filter, a hold and a CSV export.
import { LitElement, html } from "lit";
import { customElement, state } from "lit/decorators.js";
import "./communication.css";
import { sparkline } from "@klaus-liebler/ui-shell/ui/charts.ts";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { openWorkspace, setAppRibbon } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { comm } from "../../../generated/ws-protocol.ts";
import { Poller, pollingGroup } from "../../core/poller.ts";
import {
	type CommLink, type CommStatus, detailText, fetchCommStatus, idleText, ipText, linkKey, PROTOCOL_NAMES, type Rate, rate, rateText, STATE_NAMES,
	TRANSPORT_NAMES,
} from "../../core/comm.ts";
import { filterRows, timeText, type TraceFilter, TraceReader, type TraceRow, traceCsv } from "../../core/comm-trace.ts";
import { download } from "../devsim.ts";

/** One minute at one answer per second. */
const HISTORY_LENGTH = 60;
/** Lines of the trace on the page; the CSV file has all that the browser keeps. */
const SHOWN_ROWS = 200;

const STATE_CLASS: Record<number, string> = {
	[comm.LinkState.Active]: "status-success",
	[comm.LinkState.Error]: "status-error",
};

@customElement("communication-app")
export class CommunicationApp extends LitElement implements WorkspaceApp {
	@state() private status: CommStatus | null = null;
	private readonly rates = new Map<string, Rate>();
	private readonly history = new Map<string, number[]>();
	private receivedAt = 0;
	@state() private filter: TraceFilter = { protocol: null, errorsOnly: false, text: "" };
	/** The lines the trace was held at; the browser goes on collecting. */
	@state() private held: readonly TraceRow[] | null = null;
	private readonly trace = new TraceReader();

	private readonly poller = new Poller(this, async () => {
		this.take(await fetchCommStatus(), performance.now());
		await this.trace.poll();
	}, 1000);

	protected createRenderRoot() {
		return this;
	}

	onShow(): void {
		this.poller.start();
	}

	onHide(): void {
		this.poller.stop();
	}

	protected willUpdate(): void {
		setAppStatus(this, this.poller.status("Frage die Verbindungen ab …"));
		setAppRibbon(this, [
			{ id: "communication", label: "Kommunikation", groups: [
				pollingGroup(this.poller, "die Zähler und Verbindungen"),
				{ label: "Trace", commands: [
					{ id: "trace-hold", label: this.held ? "Weiterlaufen" : "Festhalten", icon: this.held ? "run" : "pause", active: this.held !== null,
						title: "Die Zeilen des Trace festhalten; im Hintergrund wird weiter aufgezeichnet", run: () => { this.held = this.held ? null : this.trace.rows; } },
					{ id: "trace-clear", label: "Leeren", icon: "clear", title: "Die Zeilen im Browser verwerfen", run: () => this.clearTrace() },
					{ id: "trace-csv", label: "CSV-Export", icon: "export", title: "Die gefilterten Zeilen als CSV-Datei speichern", run: () => this.exportTrace() },
				] },
				{ label: "Weitere", commands: [
					{ id: "system", label: "System", icon: "chip", title: "EtherCAT- und Ethernet-Diagnose im Einzelnen", run: () => openWorkspace("/system") },
					{ id: "tasks", label: "Task Manager", icon: "tasks", run: () => openWorkspace("/tasks") },
				] },
			] },
		]);
	}

	private take(next: CommStatus, at: number): void {
		const before = new Map(this.status?.links.map((l) => [linkKey(l), l]));
		for (const l of next.links) {
			const key = linkKey(l);
			const r = rate(before.get(key), l, at - this.receivedAt);
			if (r === null) {
				this.rates.delete(key);
				continue;
			}
			this.rates.set(key, r);
			this.history.set(key, [...(this.history.get(key) ?? []), r.rx + r.tx].slice(-HISTORY_LENGTH));
		}
		this.receivedAt = at;
		this.status = next;
	}

	private clearTrace(): void {
		this.trace.clear();
		this.held = null;
		this.requestUpdate();
	}

	private exportTrace(): void {
		const rows = filterRows(this.held ?? this.trace.rows, this.filter);
		download(`fcu-trace-${new Date().toISOString().slice(0, 19).replaceAll(":", "-")}.csv`, traceCsv(rows), "text/csv");
	}

	private renderTraceRow(r: TraceRow) {
		return html`
			<tr class=${r.error ? "comm-error" : ""}>
				<td>${timeText(r.at)}</td>
				<td>${PROTOCOL_NAMES[r.protocol] ?? "?"}<small>${TRANSPORT_NAMES[r.transport] ?? "?"}${r.peer ? ` · ${r.peer}` : ""}</small></td>
				<td>${r.operation}</td>
				<td class="comm-target">${r.target}</td>
				<td class="num">${r.value}</td>
				<td>${r.error ? html`<span class="status-text status-error">${r.result || "Fehler"}</span>` : r.result}</td>
			</tr>
		`;
	}

	private renderTrace() {
		const all = this.held ?? this.trace.rows;
		const rows = filterRows(all, this.filter);
		const shown = rows.slice(-SHOWN_ROWS).reverse();
		return html`
			<div class="panel-section">
				<div class="panel-label">Trace: die letzten Vorgänge${this.held ? " (festgehalten)" : ""}</div>
				<div class="comm-filter">
					<label>Protokoll <select class="panel-input" @change=${(e: Event) => {
						const v = (e.target as HTMLSelectElement).value;
						this.filter = { ...this.filter, protocol: v === "" ? null : Number(v) };
					}}>
						<option value="">alle</option>
						${Object.entries(PROTOCOL_NAMES).map(([id, name]) => html`<option value=${id}>${name}</option>`)}
					</select></label>
					<label>Suche <input class="panel-input" type="search" placeholder="Register, Topic, Adresse …" .value=${this.filter.text}
						@input=${(e: Event) => { this.filter = { ...this.filter, text: (e.target as HTMLInputElement).value }; }} /></label>
					<label><input type="checkbox" .checked=${this.filter.errorsOnly}
						@change=${(e: Event) => { this.filter = { ...this.filter, errorsOnly: (e.target as HTMLInputElement).checked }; }} /> nur Fehler</label>
					<span class="comm-count">${rows.length} von ${all.length} Zeilen${rows.length > SHOWN_ROWS ? `, die neuesten ${SHOWN_ROWS} gezeigt` : ""}${this.trace.lost ? `, ${this.trace.lost} verpasst` : ""}</span>
				</div>
				${shown.length === 0 ? html`<p class="panel-text">${all.length === 0 ? "Noch kein Vorgang aufgezeichnet." : "Keine Zeile passt zum Filter."}</p>` : html`
					<div class="register-table-wrap comm-trace">
						<table class="register-table comm-table">
							<thead><tr><th>Zeit</th><th>Protokoll</th><th>Vorgang</th><th>Ziel</th><th class="num">Wert</th><th>Ergebnis</th></tr></thead>
							<tbody>${shown.map((r) => this.renderTraceRow(r))}</tbody>
						</table>
					</div>`}
				<p class="panel-text">Zyklische Daten (EtherCAT-Prozessdaten, PDOs, SYNC, Heartbeats, OPC-UA-Publish) stehen nur in den Zählern oben. Bei mehreren Registern oder Knoten ist der Wert der erste.</p>
			</div>
		`;
	}

	private renderCount(count: number, perSecond: number | undefined) {
		return html`${count.toLocaleString("de-DE")}<small>${perSecond === undefined ? "–" : `${rateText(perSecond)}/s`}</small>`;
	}

	private renderLink(l: CommLink) {
		const key = linkKey(l);
		const r = this.rates.get(key);
		const quiet = l.state === comm.LinkState.Off || l.state === comm.LinkState.Down;
		return html`
			<tr class=${quiet ? "comm-quiet" : ""}>
				<td>${PROTOCOL_NAMES[l.protocol] ?? "?"}</td>
				<td>${TRANSPORT_NAMES[l.transport] ?? "?"}</td>
				<td><span class="status-text ${STATE_CLASS[l.state] ?? ""}">${STATE_NAMES[l.state] ?? "?"}</span><small>${detailText(l)}</small></td>
				<td class="num">${this.renderCount(l.rx, r?.rx)}</td>
				<td class="num">${this.renderCount(l.tx, r?.tx)}</td>
				<td><span class="comm-spark">${sparkline(this.history.get(key) ?? [], { min: 0, capacity: HISTORY_LENGTH, area: false })}</span></td>
				<td class="num"><span class=${l.errors ? "status-text status-warning" : ""}>${l.errors.toLocaleString("de-DE")}</span></td>
				<td>${idleText(l.idleMs)}<small>${l.peer ? `von ${ipText(l.peer)}` : ""}</small></td>
			</tr>
		`;
	}

	render() {
		const s = this.status;
		if (!s) return html`<div class="container"><p class="panel-text">Noch keine Daten empfangen.</p></div>`;
		return html`
			<div class="container">
				<div class="panel-section">
					<div class="panel-label">Verbindungen</div>
					<div class="register-table-wrap">
						<table class="register-table comm-table">
							<thead>
								<tr>
									<th>Protokoll</th>
									<th>Transport</th>
									<th>Zustand</th>
									<th class="num" title="Nachrichten seit dem Start; EtherCAT: Prozessdaten und Mailbox, CAN: alle Frames auf dem Bus">Empfangen</th>
									<th class="num">Gesendet</th>
									<th title="Nachrichten je Sekunde, die letzte Minute">Verlauf</th>
									<th class="num">Fehler</th>
									<th>Zuletzt empfangen</th>
								</tr>
							</thead>
							<tbody>${s.links.map((l) => this.renderLink(l))}</tbody>
						</table>
					</div>
				</div>
				<div class="panel-section">
					<div class="panel-label">Verbundene Partner</div>
					${s.clients.length === 0
						? html`<p class="panel-text">Niemand verbunden.</p>`
						: html`
								<div class="register-table-wrap">
									<table class="register-table comm-table">
										<thead><tr><th>Protokoll</th><th>Transport</th><th>Adresse</th><th>Letzte Aktivität</th></tr></thead>
										<tbody>
											${s.clients.map((c) => html`
												<tr>
													<td>${PROTOCOL_NAMES[c.protocol] ?? "?"}</td>
													<td>${TRANSPORT_NAMES[c.transport] ?? "?"}</td>
													<td>${ipText(c.address)}:${c.port}</td>
													<td>${idleText(c.idleMs)}</td>
												</tr>
											`)}
										</tbody>
									</table>
								</div>
							`}
					<p class="panel-text">BACnet/IP, Modbus RTU, CANopen und EtherCAT kennen keine Verbindungen: „aktiv“ heißt dort, dass in den letzten 10 s eine Nachricht kam.</p>
				</div>
				${this.renderTrace()}
			</div>
		`;
	}
}
