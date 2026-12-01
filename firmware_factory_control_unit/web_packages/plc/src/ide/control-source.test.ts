// @vitest-environment happy-dom
// The IDE and the control source of a device that has one (the FCU): it shows it and links to the page that
// switches it (the FCU's System page), it does not switch it itself. "Laden und starten" while the fieldbus is the
// control source says that the program's outputs are not active and offers that link.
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
	constructor() {
		super();
		Object.defineProperty(this, "kind", { value: "fcu" });
		Object.defineProperty(this, "hasControlSource", { value: true });
		this.iec = false;
	}
	openControlSource(): void {
		this.opened++;
	}
	override download(): boolean {
		this.downloads++;
		return true;
	}
	override start(): void {
		this.starts++;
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

	it("Laden und starten with the fieldbus as control source: says so, cancel loads nothing", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		await downloadAndStart(app);
		expect(dialogs.asked).toEqual(["Ausgänge nicht aktiv"]);
		expect(dev.downloads + dev.starts + dev.opened).toBe(0);
	});

	it("... the link opens the System page and loads nothing", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		dialogs.choice = "source";
		await downloadAndStart(app);
		expect(dev.opened).toBe(1);
		expect(dev.downloads).toBe(0);
	});

	it("... 'Trotzdem laden und starten' loads and starts", async () => {
		const dev = new FakeFcu();
		const app = await open(dev);
		dialogs.choice = "start";
		await downloadAndStart(app);
		expect([dev.downloads, dev.starts, dev.opened]).toEqual([1, 1, 0]);
	});

	it("with the PLC as control source the usual warning comes, not the fieldbus hint", async () => {
		const dev = new FakeFcu();
		dev.iec = true;
		const app = await open(dev);
		await downloadAndStart(app);
		expect(dialogs.asked).toEqual(["Laden und starten"]);
		expect([dev.downloads, dev.starts]).toEqual([1, 1]);
	});
});
