// @vitest-environment happy-dom
// Regression: Blinki, a new HMI page, a digital display, the variable Ws2812Ch1Pattern typed in and confirmed
// with Enter - the page was gone. The editors reported their edits as a CustomEvent named "change"; the native
// change of the <input> inside (light DOM) bubbled to the same IDE listener, without detail, and the IDE set
// project.hmi to undefined. The editors' events have names of their own now (also ST, FBD, SFC: the same
// pattern; their views cannot be rendered in happy-dom, the HMI page stands for them).
import { beforeEach, describe, expect, it } from "vitest";
import { blinkiProject } from "./examples.ts";
import type { Project } from "./project.ts";
import { newElement, newPage } from "../hmi/hmi.ts";
import "./plc-ide-app.ts";

type Ide = HTMLElement & { updateComplete: Promise<boolean> };
const state = (app: Ide) => app as unknown as { project: Project; view: string; requestUpdate(): void };

beforeEach(() => {
	document.body.innerHTML = "";
});

describe("PLC IDE: editing an HMI element", () => {
	it("confirming a variable keeps the page and binds the variable", async () => {
		window.history.replaceState(null, "", "/plc?view=lib");  // happy-dom: start in a view without table rows
		const app = document.createElement("plc-ide-app") as Ide;
		document.body.appendChild(app);
		await app.updateComplete;
		const page = newPage("Seite 1");
		const display = newElement("digital", 40, 40, page);
		state(app).project = { ...blinkiProject(), hmi: [{ ...page, elements: [display] }] };
		state(app).view = "hmi";
		await app.updateComplete;
		const editor = app.querySelector("hmi-editor") as Ide;
		(editor as unknown as { selected: Set<string> }).selected = new Set([display.id]);
		await editor.updateComplete;

		const input = editor.querySelector(".hmi-props plc-st-input input") as HTMLInputElement;
		input.value = "Ws2812Ch1Pattern";
		input.dispatchEvent(new Event("change", { bubbles: true }));  // Enter: the browser's change, bubbling
		input.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true }));  // ... and the field's commit
		await app.updateComplete;

		const hmi = state(app).project.hmi;
		expect(hmi).toHaveLength(1);
		expect(hmi![0].elements.find((e) => e.id === display.id)?.var).toBe("Ws2812Ch1Pattern");
		expect(app.querySelector("hmi-editor")).not.toBeNull();
	});
});
