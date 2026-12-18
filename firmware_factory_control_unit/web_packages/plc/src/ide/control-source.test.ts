// @vitest-environment happy-dom
// The IDE and the control source of a device that has one (the FCU): it shows it and links to the page that
// switches it (the FCU's System page). "Laden und starten" and "Start" while the fieldbus holds the outputs ask
// first and offer to give them to the program at once (switch to SPS, then start); never the other way round.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

const dialogs = vi.hoisted(() => ({ choice: null as string | null, asked: [] as string[] }));
vi.mock("@klaus-liebler/ui-shell/shell/dialogs.ts", async (importOriginal) => ({
	...(await importOriginal<object>()),
	choiceDialog: async (o: { title: string }) => {
		dialogs.asked.push(o.title);
		return dialogs.choice;
	},
	confirmDialog: async (o: { title: string }) => {
		dialogs.asked.push(o.title);
		return true;
	},
}));

import { Simulator } from "./simulator.ts";
import type { PlcDevice } from "./device.ts";
import { appRibbonOf, type RibbonCommand } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import "./plc-ide-app.ts";

/** A device with a control source: the simulator's program, the FCU's capabilities. */
class FakeFcu extends Simulator {
	opened = 0;
	downloads = 0;
	starts = 0;
	/** What happened, in order. */
	steps: string[] = [];
	refuseTake = false;
	constructor() {
		super();
		Object.defineProperty(this, "kind", { value: "fcu" });
		Object.defineProperty(this, "hasControlSource", { value: true });
		this.iec = false;
	}
	openControlSource(): void {
		this.opened++;
	}
	async takeOutputs(): Promise<boolean> {
		this.steps.push("take");
		if (this.refuseTake) return false;
		this.iec = true;
		return true;
	}
	override download(): boolean {
		this.downloads++;
		this.steps.push("download");
		return true;
	}
	override start(): void {
		this.starts++;
		this.steps.push("start");
	}
}

type Ide = HTMLElement & { updateComplete: Promise<boolean>; onShow(): void; onHide(): void };

async function open(dev: FakeFcu): Promise<Ide> {
	window.history.replaceState(null, "", "/plc?view=lib");  // happy-dom: a view without table rows
	const app = document.createElement("plc-ide-app") as Ide;
	document.body.appendChild(app);
	(app as unknown as { dev: PlcDevice }).dev = dev as unknown as PlcDevice;
	await app.updateComplete;
	return app;
}

const command = (app: Ide, id: string): RibbonCommand | undefined =>
	appRibbonOf(app).flatMap((t) => t.groups.flatMap((g) => g.commands)).find((c) => c.id === id);

const downloadAndStart = (app: Ide) => (app as unknown as { download(start: boolean): Promise<void> }).download(true);
const startButton = (app: Ide) => (app as unknown as { startRun(): Promise<void> }).startRun();

beforeEach(() => {
	dialogs.choice = null;
	dialogs.asked = [];
	document.body.innerHTML = "";
});
afterEach(() => vi.restoreAllMocks());

describe("PLC IDE: control source", () => {
	it("shows the control source and links to the System page; there is no switch in the IDE", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		expect(command(app, "source")?.label).toBe("Feldbus");
		expect(command(app, "fieldbus")).toBeUndefined();
		expect(command(app, "iec")).toBeUndefined();
		expect(command(app, "autostart")).toBeDefined();
		command(app, "source")!.run();
		expect(dev.opened).toBe(1);
		expect(dev.iec).toBe(false);
		dev.iec = true;
		(app as unknown as { requestUpdate(): void }).requestUpdate();
		await app.updateComplete;
		expect(command(app, "source")?.label).toBe("SPS");
	});

	it("Laden und starten with the fieldbus holding the outputs: asks; cancel loads nothing", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		await downloadAndStart(app);
		expect(dialogs.asked).toEqual(["Ausgänge an die SPS geben?"]);
		expect(dev.steps).toEqual([]);
	});

	it("... 'Auf SPS umschalten und starten': loads, switches to the PLC, starts", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		dialogs.choice = "take";
		await downloadAndStart(app);
		expect(dev.steps).toEqual(["download", "take", "start"]);
		expect(dev.iec).toBe(true);
	});

	it("... 'ohne Ausgänge': loads and starts, the fieldbus keeps the outputs", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		dialogs.choice = "go";
		await downloadAndStart(app);
		expect(dev.steps).toEqual(["download", "start"]);
		expect(dev.iec).toBe(false);
	});

	it("Start asks the same; a refused switch does not start", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		dialogs.choice = "take";
		await startButton(app);
		expect(dialogs.asked).toEqual(["Ausgänge an die SPS geben?"]);
		expect(dev.steps).toEqual(["take", "start"]);
		const refused = new FakeFcu();
		refused.refuseTake = true;
		const app2 = await open(refused);
		await startButton(app2);
		expect(refused.steps).toEqual(["take"]);
	});

	it("Start with the PLC as control source: no question", async () => {
		const dev = new FakeFcu();
		dev.iec = true;
		const app = await open(dev);
		await startButton(app);
		expect(dialogs.asked).toEqual([]);
		expect(dev.steps).toEqual(["start"]);
	});

	it("with the PLC as control source the usual warning comes, not the fieldbus hint", async () => {
		const dev = new FakeFcu();
		dev.iec = true;
		const app = await open(dev);
		await downloadAndStart(app);
		expect(dialogs.asked).toEqual(["Laden und starten"]);
		expect(dev.steps).toEqual(["download", "start"]);
	});
});
