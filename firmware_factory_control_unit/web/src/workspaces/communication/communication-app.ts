// Communication: every link of the device - protocol and transport - with its state, message counters and
// rates, errors, the last message, and the connected clients (docs/communication-monitor.md). The device
// answers only while the page is shown.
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

/** One minute at one answer per second. */
const HISTORY_LENGTH = 60;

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

	private readonly poller = new Poller(this, async () => this.take(await fetchCommStatus(), performance.now()), 1000);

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
			</div>
		`;
	}
}
