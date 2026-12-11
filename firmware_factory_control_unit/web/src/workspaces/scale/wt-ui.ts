// The WT-40 user interface as one block: the 3D setup (wt-3d.ts) with the device's key logic (wt-panel.ts)
// next to the configuration software (wt-software.ts), the view switch (device / both / software), the
// camera buttons, the keyboard keys and the timing. Used by the FCU workspace (scale-app.ts, backend: the
// register block 400..499) and by the offline simulator (wt-standalone.ts, backend: WtSimBackend).
//
// Timing: the key logic runs every 50 ms. Offline the simulation advances in the same 50 ms step and is read
// right after; on the FCU the registers are read every 200 ms. With the FCU's signal source "Simulation"
// (register 498 = 1) this page computes the plant itself and writes its A/D value into WtSimulatedRaw (452)
// ten times a second; the transmitter logic itself always runs in the firmware.
import { Wt3D } from "./wt-3d.ts";
import { WtDevice, type WtBackend } from "./wt-device.ts";
import { WtPanel, type Key } from "./wt-panel.ts";
import { Plant } from "./wt-plant.ts";
import { WtSoftware } from "./wt-software.ts";

export type WtLayout = "geraet" | "beide" | "software";

const KEYMAP: Record<string, Key> = { Escape: "k1", ArrowLeft: "k2", ArrowUp: "k3", Enter: "k4" };
const TICK_MS = 50;
const FCU_POLL_MS = 200;
const FCU_RAW_MS = 100;

export class WtUi {
	readonly dev: WtDevice;
	readonly panel: WtPanel;
	readonly view3d: Wt3D;
	readonly software: WtSoftware;
	/** the plant computed on this page when the FCU's signal source is "Simulation" */
	private fcuPlant = new Plant();
	private timer: ReturnType<typeof setInterval> | null = null;
	private lastPoll = 0;
	private lastRaw = 0;
	private polling = false;
	private hover = "";
	private hintEl: HTMLElement;
	private layoutBtns: HTMLButtonElement[] = [];
	private layout: WtLayout = "beide";

	constructor(private readonly root: HTMLElement, backend: WtBackend) {
		this.dev = new WtDevice(backend);
		this.panel = new WtPanel(this.dev);
		root.classList.add("devsim", "wt");
		root.innerHTML = `
			<div class="wt-bar">
				<div class="wt-seg" data-group="layout">
					<button data-layout="geraet" title="Nur das Gerät mit der Waage">Gerät</button>
					<button data-layout="beide" title="Gerät und Konfigurationssoftware nebeneinander">Beide</button>
					<button data-layout="software" title="Nur die Konfigurationssoftware">Software</button>
				</div>
				<div class="wt-seg">
					<button data-cam="panel" title="Blick auf Anzeige und Tasten">Bedienfeld</button>
					<button data-cam="scale" title="Blick auf die Waage und die Gewichte">Waage</button>
					<button data-cam="all" title="Gesamtansicht">Gesamt</button>
				</div>
			</div>
			<div class="ds-panes">
				<section class="ds-device">
					<div class="ds-scene"></div>
					<div class="ds-devbar"><div class="ds-hint"></div></div>
					<div class="ds-keys">Maus: ziehen = drehen, rechts/Umschalt = verschieben, Rad = Zoom · Tastatur: Esc = →0← · ← = T · ↑ = B/N · Enter = ↵ · S = Setup (→0← + ↵)</div>
				</section>
				<section class="ds-sw"></section>
			</div>`;
		const host3d = root.querySelector<HTMLElement>(".ds-scene")!;
		this.hintEl = root.querySelector<HTMLElement>(".ds-hint")!;
		this.software = new WtSoftware(root.querySelector<HTMLElement>("section.ds-sw")!, this.dev, () => this.plant());
		this.view3d = new Wt3D(host3d, this.panel, () => this.plant(), (id) => this.software.toggleWeight(id));
		this.view3d.onHover = (t) => { this.hover = t; };
		this.layoutBtns = [...root.querySelectorAll<HTMLButtonElement>("[data-layout]")];
		for (const b of this.layoutBtns) b.onclick = () => this.setLayout(b.dataset.layout as WtLayout);
		root.querySelectorAll<HTMLButtonElement>("[data-cam]").forEach((b) => (b.onclick = () => {
			if (this.layout === "software") this.setLayout("beide");
			const c = b.dataset.cam;
			if (c === "panel") this.view3d.focusPanel(); else if (c === "scale") this.view3d.focusScale(); else this.view3d.focusAll();
		}));
		this.setLayout(root.clientWidth && root.clientWidth < 900 ? "geraet" : "beide");
	}

	/** The simulated plant, if any: offline always, on the FCU while its signal source is "Simulation". */
	plant(): Plant | null {
		const b = this.dev.backend;
		if (b.plant) return b.plant;
		return this.dev.view.online && this.dev.view.signalSource === 1 ? this.fcuPlant : null;
	}

	setLayout(l: WtLayout): void {
		this.layout = l;
		this.root.dataset.view = l;
		for (const b of this.layoutBtns) b.classList.toggle("active", b.dataset.layout === l);
		this.view3d.visible = l !== "software";
	}

	start(): void {
		if (this.timer) return;
		window.addEventListener("keydown", this.onKey);
		window.addEventListener("keyup", this.onKey);
		window.addEventListener("blur", this.releaseAll);
		this.view3d.visible = this.layout !== "software";
		this.timer = setInterval(() => this.tick(), TICK_MS);
		void this.poll();
	}

	stop(): void {
		if (this.timer) clearInterval(this.timer);
		this.timer = null;
		window.removeEventListener("keydown", this.onKey);
		window.removeEventListener("keyup", this.onKey);
		window.removeEventListener("blur", this.releaseAll);
		this.releaseAll();
		this.view3d.visible = false;
	}

	private tick(): void {
		const b = this.dev.backend;
		this.panel.tick(TICK_MS / 1000);
		const now = performance.now();
		if (b.tick) {
			b.tick(TICK_MS);
			void this.poll();
		} else {
			if (now - this.lastPoll >= FCU_POLL_MS) { this.lastPoll = now; void this.poll(); }
			const p = this.plant();
			if (p && now - this.lastRaw >= FCU_RAW_MS) {
				const dt = this.lastRaw ? Math.min(500, now - this.lastRaw) : FCU_RAW_MS;
				this.lastRaw = now;
				void b.setSimulatedRaw(p.step(dt)).catch(() => undefined);
			} else if (!p) this.lastRaw = 0;
		}
		this.hintEl.textContent = this.hover || this.panel.hint();
	}

	private async poll(): Promise<void> {
		if (this.polling) return;
		this.polling = true;
		try { await this.dev.poll(); } finally { this.polling = false; }
		this.software.tick();
	}

	private onKey = (e: KeyboardEvent): void => {
		const t = e.target as HTMLElement | null;
		if (t && t.closest("input,select,textarea,[contenteditable]")) return;
		if (!this.root.isConnected || this.layout === "software") return;
		const down = e.type === "keydown";
		if (e.key === "s" || e.key === "S") {
			if (down && !e.repeat) { this.panel.key("k1", true); this.panel.key("k4", true); }
			if (!down) { this.panel.key("k1", false); this.panel.key("k4", false); }
			e.preventDefault();
			return;
		}
		const k = KEYMAP[e.key];
		if (!k) return;
		e.preventDefault();
		if (down && e.repeat) return;
		this.panel.key(k, down);
	};

	private releaseAll = (): void => { for (const k of ["k1", "k2", "k3", "k4"] as Key[]) if (this.panel.isHeld(k)) this.panel.key(k, false); };
}
