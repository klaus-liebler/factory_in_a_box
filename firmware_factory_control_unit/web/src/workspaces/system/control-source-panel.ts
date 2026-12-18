// The control source on the System page (docs/plc-iec61131.md 6.2): the one switch between "SPS" - the IEC
// 61131 program owns every output and both axes - and "Feldbus und Direktbedienung" - Modbus, OPC UA, EtherCAT
// and the pages Aktorentest, Druckregelstrecke, Schrittmotoren and Register switch them. Those pages
// show a bar with a link here when the outputs are not released for them (core/direct-operation.ts). Switching
// needs the Programmer role (the device checks it); the outputs go to the safe state first, and switching to
// the fieldbus stops a running program. The PLC IDE shows the control source and links here; its start dialog may
// switch to the PLC (never back).
import { LitElement, html, nothing } from "lit";
import { customElement, state } from "lit/decorators.js";
import { confirmDialog } from "@klaus-liebler/ui-shell/shell/dialogs.ts";
import { hasRole } from "../../core/auth.ts";
import { fetchPlcStatus, isIec, PLC_STATE_NAMES, setControlSource, type PlcStatus } from "../../core/plc.ts";
import { Poller } from "../../core/poller.ts";
import "../../core/direct-operation.css";

/** The pages that switch the outputs while the fieldbus is the control source. */
export const DIRECT_PAGES = "Aktorentest, Druckregelstrecke, Schrittmotoren und Register";

@customElement("control-source-panel")
export class ControlSourcePanel extends LitElement {
	@state() plc: PlcStatus | null = null;
	@state() private error: string | null = null;
	@state() private busy = false;
	private readonly poller = new Poller(this, async () => {
		this.plc = await fetchPlcStatus();
	}, 2000);

	protected createRenderRoot() {
		return this;
	}

	start(): void {
		this.poller.start();
	}

	stop(): void {
		this.poller.stop();
	}

	/** Switches after asking: to IEC (`iec`) or to the fieldbus. */
	async switchTo(iec: boolean): Promise<void> {
		if (this.busy || !this.plc || isIec(this.plc) === iec) return;
		const run = this.plc.state === 2;
		const ok = await confirmDialog(iec
			? {
				title: "Steuerquelle SPS",
				message: [
					"Das SPS-Programm übernimmt alle Ausgänge und beide Achsen. Sie gehen zuerst in den sicheren Zustand.",
					`Danach weist das Gerät Feldbus (Modbus, OPC UA, EtherCAT) und die Seiten ${DIRECT_PAGES} ab; ein Handbetrieb der Schrittmotoren endet.`,
				],
				confirm: "SPS übernimmt",
			}
			: {
				title: "Steuerquelle Feldbus und Direktbedienung",
				message: [
					`Feldbus und die Seiten ${DIRECT_PAGES} übernehmen die Ausgänge. Sie gehen zuerst in den sicheren Zustand.`,
					run ? "Das laufende SPS-Programm wird dabei gestoppt." : "",
				].filter(Boolean),
				confirm: "Freigeben", danger: run,
			});
		if (!ok) return;
		this.busy = true;
		try {
			await setControlSource(iec);
			this.error = null;
		} catch (e) {
			this.error = `Umschalten abgelehnt: ${(e as Error).message}`;
		} finally {
			this.busy = false;
			this.poller.refresh();
		}
	}

	render() {
		const p = this.plc;
		if (!p) return html`<p class="panel-text">${this.poller.state === "error" ? "Steuerquelle unbekannt (keine Verbindung)." : "Noch keine Daten geladen."}</p>`;
		const iec = isIec(p);
		const allowed = hasRole("programmer");
		const why = allowed ? "" : "Umschalten braucht die Rolle Programmierer";
		return html`
			<div class="source-switch" role="radiogroup" aria-label="Steuerquelle">
				<button role="radio" aria-checked=${iec} class="source-option ${iec ? "on" : ""}" ?disabled=${this.busy || !allowed || iec}
					title=${why || "Das SPS-Programm schaltet alle Ausgänge"} @click=${() => void this.switchTo(true)}>
					<b>SPS</b><span>IEC 61131-Programm (${PLC_STATE_NAMES[p.state] ?? "?"})</span>
				</button>
				<button role="radio" aria-checked=${!iec} class="source-option ${iec ? "" : "on"}" ?disabled=${this.busy || !allowed || !iec}
					title=${why || "Feldbus und Direktbedienung schalten die Ausgänge"} @click=${() => void this.switchTo(false)}>
					<b>Feldbus und Direktbedienung</b><span>Modbus, OPC UA, EtherCAT, ${DIRECT_PAGES}</span>
				</button>
			</div>
			<p class="panel-text">${iec
				? html`Das SPS-Programm schaltet alle Ausgänge und Achsen${p.state === 2 ? "" : html` - es läuft gerade <b>nicht</b>, die Ausgänge bleiben im sicheren Zustand`}. Feldbus und die Seiten ${DIRECT_PAGES} werden abgewiesen.`
				: html`Feldbus und die Seiten ${DIRECT_PAGES} schalten die Ausgänge. Ein SPS-Programm kann laufen, seine Ausgänge sind nicht aktiv.`}</p>
			${why ? html`<p class="panel-text muted">${why}.</p>` : nothing}
			${this.error ? html`<p class="panel-text status-error">${this.error}</p>` : nothing}`;
	}
}
