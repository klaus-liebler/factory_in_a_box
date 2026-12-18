// @vitest-environment happy-dom
// The control source on the System page: shows who switches the outputs, switches after asking in both
// directions, never without the Programmer role, and reports a refusal of the device.
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

const dev = vi.hoisted(() => ({
	iec: false,
	state: 2,
	sources: [] as boolean[],
	refuse: "",
	confirm: true,
	asked: [] as string[],
	role: true,
}));

vi.mock("../../core/plc.ts", async (importOriginal) => ({
	...(await importOriginal<object>()),
	fetchPlcStatus: async () => ({ source: dev.iec ? 1 : 0, state: dev.state }),
	isIec: (s: { source: number } | null) => s?.source === 1,
	setControlSource: async (iec: boolean) => {
		if (dev.refuse) throw new Error(dev.refuse);
		dev.sources.push(iec);
		dev.iec = iec;
	},
}));
vi.mock("../../core/auth.ts", async (importOriginal) => ({
	...(await importOriginal<object>()),
	hasRole: () => dev.role,
}));
vi.mock("@klaus-liebler/ui-shell/shell/dialogs.ts", () => ({
	confirmDialog: async (d: { title: string }) => {
		dev.asked.push(d.title);
		return dev.confirm;
	},
}));

import "./control-source-panel.ts";
import type { ControlSourcePanel } from "./control-source-panel.ts";

const flush = async (el: ControlSourcePanel, ms = 0) => {
	await vi.advanceTimersByTimeAsync(ms);
	await el.updateComplete;
};

async function open(): Promise<ControlSourcePanel> {
	const el = document.createElement("control-source-panel") as ControlSourcePanel;
	document.body.appendChild(el);
	el.start();
	await flush(el, 10);
	return el;
}

const option = (el: ControlSourcePanel, label: string) =>
	[...el.querySelectorAll<HTMLButtonElement>(".source-option")].find((b) => b.querySelector("b")?.textContent === label)!;

beforeEach(() => {
	vi.useFakeTimers();
	Object.assign(dev, { iec: false, state: 2, sources: [], refuse: "", confirm: true, asked: [], role: true });
	document.body.innerHTML = "";
});
afterEach(() => vi.useRealTimers());

describe("control source panel", () => {
	it("shows the fieldbus as on and switches to the PLC after asking", async () => {
		const el = await open();
		expect(option(el, "Feldbus und Direktbedienung").classList.contains("on")).toBe(true);
		expect(option(el, "SPS").disabled).toBe(false);
		dev.confirm = false;
		option(el, "SPS").click();
		await flush(el);
		expect(dev.asked).toEqual(["Steuerquelle SPS"]);
		expect(dev.sources).toEqual([]);
		dev.confirm = true;
		option(el, "SPS").click();
		await flush(el, 10);
		expect(dev.sources).toEqual([true]);
		expect(option(el, "SPS").classList.contains("on")).toBe(true);
	});

	it("switches back to the fieldbus", async () => {
		dev.iec = true;
		const el = await open();
		option(el, "Feldbus und Direktbedienung").click();
		await flush(el, 10);
		expect(dev.sources).toEqual([false]);
		expect(option(el, "Feldbus und Direktbedienung").classList.contains("on")).toBe(true);
	});

	it("without the Programmer role both options are disabled", async () => {
		dev.role = false;
		const el = await open();
		expect([...el.querySelectorAll<HTMLButtonElement>(".source-option")].every((b) => b.disabled)).toBe(true);
		expect(el.textContent).toMatch(/Rolle Programmierer/);
	});

	it("a refusal of the device is shown", async () => {
		dev.refuse = "another browser is debugging";
		const el = await open();
		option(el, "SPS").click();
		await flush(el, 10);
		expect(el.textContent).toMatch(/Umschalten abgelehnt: another browser is debugging/);
		expect(option(el, "Feldbus und Direktbedienung").classList.contains("on")).toBe(true);
	});
});
