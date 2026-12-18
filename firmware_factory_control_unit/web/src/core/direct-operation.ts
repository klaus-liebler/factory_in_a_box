// Direct operation: workspaces that operate actuators by hand (Aktorentest, Druckregelstrecke, Schrittmotoren)
// and the register console only work while the fieldbus is the control source - in IEC 61131 mode the PLC
// program owns the outputs and the device refuses the writes (docs/plc-iec61131.md 6.2). The control source is
// switched on the System page only (workspaces/system/control-source-panel.ts). This controller knows the
// control source (polled with the workspace), writes registers with a readable error, and renders the bar that
// says who switches the outputs, with the link to the System page when they are not released for this page.
import { html, nothing, type ReactiveController, type ReactiveControllerHost, type TemplateResult } from "lit";
import { openWorkspace } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { fetchPlcStatus, isIec, PLC_STATE_NAMES, type PlcStatus } from "./plc.ts";
import { writeRegister } from "./registers.ts";
import type { RegisterDef } from "../../generated/register-map.ts";
import "./direct-operation.css";

/** The workspace that switches the control source. */
export const CONTROL_SOURCE_PAGE = "/system";

/** Opens the System page at its control source panel. */
export function openControlSource(): void {
	openWorkspace(CONTROL_SOURCE_PAGE);
}

export class DirectOperation implements ReactiveController {
	plc: PlcStatus | null = null;
	/** The last refused write (cleared by the next success). */
	error: string | null = null;

	/** `what`: what this page does with the outputs, for the bar ("diese Seite schreibt sie unmittelbar"). */
	constructor(
		private readonly host: ReactiveControllerHost,
		private readonly afterWrite: () => void = () => undefined,
		private readonly what = "diese Seite schreibt sie unmittelbar",
	) {
		host.addController(this);
	}

	hostConnected(): void {}

	/** The IEC 61131 program switches the outputs: direct operation is refused. */
	get locked(): boolean {
		return isIec(this.plc);
	}

	/** Call from the workspace's poll. */
	async refresh(): Promise<void> {
		this.plc = await fetchPlcStatus();
		this.host.requestUpdate();
	}

	/** Writes a holding register; a refusal becomes `error` (and the status is read again). `reread`: the
	 *  workspace reads its values again afterwards (not for a controller writing every cycle). */
	async write(reg: string | RegisterDef, value: number, reread = true): Promise<boolean> {
		try {
			await writeRegister(reg, value);
			this.error = null;
			if (reread) this.afterWrite();
			return true;
		} catch {
			await this.refresh().catch(() => undefined);
			const name = typeof reg === "string" ? reg : reg.name;
			this.error = this.locked ? `${name} nicht geschrieben: das SPS-Programm schaltet die Ausgänge` : `${name} nicht geschrieben`;
			this.host.requestUpdate();
			return false;
		}
	}

	/** The bar above the controls: who switches the outputs; locked, the link to the System page. */
	bar(): TemplateResult {
		const p = this.plc;
		if (!p) return html`<div class="direct-bar direct-unknown">Steuerquelle unbekannt (keine Verbindung)</div>`;
		if (this.locked) {
			return html`<div class="direct-bar direct-locked" role="status">
				<span><b>Nicht freigegeben:</b> Die SPS ist Steuerquelle (${PLC_STATE_NAMES[p.state] ?? "?"}) und schaltet die Ausgänge - das Gerät weist die Befehle dieser Seite ab.
					Freigeben auf der System-Seite: Steuerquelle „Feldbus und Direktbedienung“.</span>
				<button class="direct-take" @click=${openControlSource}>Zur Steuerquelle (System)</button>
			</div>`;
		}
		return html`<div class="direct-bar direct-free" role="status">
			<span><b>Direktbedienung:</b> Die Ausgänge sind für Feldbus und Direktbedienung freigegeben - ${this.what}.</span>
			${this.error ? html`<span class="direct-error">${this.error}</span>` : nothing}
		</div>`;
	}
}
