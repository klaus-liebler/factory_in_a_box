// Workspace "Wägetransmitter": the WT-40 embedded in the FCU (src/features/weighing, register block 400..499,
// docs/waegetransmitter.md). The 3D device with its keys and display and the configuration software
// (wt-ui.ts) operate the transmitter only through its registers, like an operator panel and a PC tool on a
// real device. The page writes holding registers itself, so it is a direct-operation page: in IEC 61131 mode
// the device refuses the writes (core/direct-operation.ts) and the bar says so.
import { LitElement, html } from "lit";
import { customElement, query } from "lit/decorators.js";
import "../devsim.css";
import "./wt.css";
import { Poller } from "../../core/poller.ts";
import { DirectOperation } from "../../core/direct-operation.ts";
import type { WorkspaceApp } from "@klaus-liebler/ui-shell/shell/workspace-app.ts";
import { setAppStatus } from "@klaus-liebler/ui-shell/shell/status-bar.ts";
import { WtUi } from "./wt-ui.ts";
import { WtWsBackend } from "./wt-ws-backend.ts";

@customElement("scale-app")
export class ScaleApp extends LitElement implements WorkspaceApp {
	protected createRenderRoot() {
		return this;
	}

	@query(".wt-mount") private mount!: HTMLDivElement;
	private ui: WtUi | null = null;
	private shown = false;
	/** only the control source; the registers are read by WtUi itself (every 200 ms) */
	private readonly poller = new Poller(this, () => this.direct.refresh(), 3000);
	private readonly direct = new DirectOperation(this, () => undefined, "Anzeige, Tasten und Software schreiben die Register des WT-40");

	protected willUpdate(): void {
		const v = this.ui?.dev.view;
		setAppStatus(this, this.direct.error ? { text: this.direct.error, kind: "error" }
			: v && !v.online ? { text: "WT-40 antwortet nicht (Register 400–499)", kind: "error" }
			: this.poller.status("Lade Steuerquelle …"));
	}

	onShow(): void {
		this.shown = true;
		this.poller.start();
		this.ensureUi();
		this.ui?.start();
	}

	onHide(): void {
		this.shown = false;
		this.poller.stop();
		this.ui?.stop();
	}

	protected firstUpdated(): void {
		this.ensureUi();
		if (this.shown) this.ui?.start();
	}

	private ensureUi(): void {
		if (this.ui || !this.mount) return;
		this.ui = new WtUi(this.mount, new WtWsBackend());
		let online = true;
		this.ui.dev.listen((v) => { if (v.online !== online) { online = v.online; this.requestUpdate(); } });
	}

	render() {
		return html`<div class="wt-page">
			${this.direct.bar()}
			<div class="wt-mount"></div>
		</div>`;
	}
}
