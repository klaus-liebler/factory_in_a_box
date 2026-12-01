// @vitest-environment happy-dom
// "Laufzeit öffnen" in the HMI editor: with the FCU a new window that shows the FCU and the edited page (the
// program runs on the device), with the simulator this tab (the simulator lives in the tab: a new window would
// have an empty one).
import { describe, expect, it } from "vitest";
import { Simulator } from "../ide/simulator.ts";
import { registerRemoteDevice } from "../ide/devices.ts";
import type { PlcDevice } from "../ide/device.ts";
import type { HmiEditor } from "./hmi-editor.ts";
import "./hmi-editor.ts";
import "./hmi-runtime-app.ts";

class FakeFcu extends Simulator {
	constructor() {
		super();
		Object.defineProperty(this, "kind", { value: "fcu" });
	}
}
const fcu = new FakeFcu() as unknown as PlcDevice;
registerRemoteDevice(fcu);  // before the runtime is created, as the app does

async function editor(device: PlcDevice): Promise<HmiEditor> {
	const ed = document.createElement("hmi-editor") as HmiEditor;
	ed.pages = [{ id: "p7", name: "P", width: 800, height: 600, elements: [] }];
	ed.pageId = "p7";
	ed.device = device;
	document.body.appendChild(ed);
	await ed.updateComplete;
	return ed;
}

const link = (ed: HmiEditor) => [...ed.querySelectorAll("a")].find((a) => a.textContent?.startsWith("Laufzeit öffnen"))!;

describe("Laufzeit öffnen", () => {
	it("FCU: a new window with the FCU and the edited page", async () => {
		window.history.replaceState(null, "", "/plc?view=hmi");
		const ed = await editor(fcu);
		const a = link(ed);
		expect(a.textContent).toBe("Laufzeit öffnen ↗");
		expect(a.getAttribute("target")).toBe("_blank");
		const u = new URL(a.href);
		expect(u.pathname).toBe("/hmi");
		expect(u.searchParams.get("device")).toBe("fcu");
		expect(u.searchParams.get("page")).toBe("p7");
		expect(u.searchParams.has("view")).toBe(false);
		ed.remove();
	});

	it("simulator: this tab, no new window", async () => {
		const ed = await editor(new Simulator());
		const a = link(ed);
		expect(a.textContent).toBe("Laufzeit öffnen →");
		expect(a.hasAttribute("target")).toBe(false);
		ed.remove();
	});

	it("the runtime opened that way shows the FCU and the page", () => {
		window.history.replaceState(null, "", "/hmi?device=fcu&page=p7");
		const rt = document.createElement("hmi-runtime-app") as unknown as { dev: PlcDevice; pageId: string };
		expect(rt.dev).toBe(fcu);
		expect(rt.pageId).toBe("p7");
	});
});
