// @vitest-environment happy-dom
// The MQTT page: a checkbox is the bit of its register in the device's selection, changes wait for
// "Übernehmen", and the stored password is kept only for the broker it belongs to.
import { readFileSync } from "node:fs";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { mqtt } from "../../../generated/ws-protocol.ts";

const dev = vi.hoisted(() => ({ settings: {} as Record<string, unknown>, sent: [] as Record<string, unknown>[], result: 0 }));

vi.mock("../../core/ws-client.ts", () => ({
	wsRequest: async (_ns: number, encode: (id: number) => Uint8Array, response: { TYPE_ID: number }) => {
		const frame = encode(1);
		if (response.TYPE_ID === mqtt.StatusResponse.TYPE_ID) return { state: 5, lastError: 0, connections: 1, published: 7, received: 2 };
		if (response.TYPE_ID === mqtt.SettingsResponse.TYPE_ID) return structuredClone(dev.settings);
		dev.sent.push(mqtt.SetSettingsRequest.decode(new DataView(frame.buffer, frame.byteOffset, frame.byteLength), 0) as unknown as Record<string, unknown>);
		return { result: dev.result };
	},
}));

import { appRibbonOf } from "@klaus-liebler/ui-shell/shell/ribbon.ts";
import { MQTT_REGIONS, mqttName } from "../../core/mqtt.ts";
import { register } from "../../core/registers.ts";
import "./mqtt-app.ts";
import type { MqttApp } from "./mqtt-app.ts";

let app: MqttApp;
const flush = async () => {
	await vi.advanceTimersByTimeAsync(10);
	await app.updateComplete;
};
const input = (name: string) => app.querySelector<HTMLInputElement>(`input[name=${name}]`)!;
const command = (id: string) => appRibbonOf(app).flatMap((t) => t.groups.flatMap((g) => g.commands)).find((c) => c.id === id)!;
const type = async (name: string, value: string) => {
	input(name).value = value;
	input(name).dispatchEvent(new Event("input"));
	await flush();
};

beforeEach(async () => {
	vi.useFakeTimers();
	dev.sent = [];
	dev.result = 0;
	dev.settings = { enabled: true, port: 1883, intervalMs: 100, hasPassword: true, host: "broker", user: "fcu", baseTopic: "fcu", holding: Array(32).fill(0), input: Array(64).fill(0) };
	app = document.createElement("mqtt-app") as MqttApp;
	document.body.appendChild(app);
	app.onShow();
	await flush();
	await flush();
});
afterEach(() => {
	app.remove();
	vi.useRealTimers();
});

describe("MQTT page", () => {
	it("stores a ticked register as the bit of its address", async () => {
		expect(app.textContent).toContain("verbunden");
		expect(command("apply").disabled).toBe(true);
		input("VALVE1").click();
		await flush();
		expect(dev.sent).toEqual([]);  // a draft so far
		command("apply").run();
		await flush();
		const address = register("VALVE1").address;
		const sent = dev.sent[0] as { holding: number[]; input: number[] };
		expect(sent.holding.flatMap((b, i) => [...Array(8).keys()].filter((k) => b >> k & 1).map((k) => i * 8 + k))).toEqual([address]);
		expect(sent.input.some((b) => b !== 0)).toBe(false);
	});

	it("keeps the stored password for its broker only", async () => {
		await type("baseTopic", "hall1");
		command("apply").run();
		await flush();
		expect(dev.sent[0]).toMatchObject({ baseTopic: "hall1", keepPassword: true, password: "" });
		await type("host", "other");
		expect(input("password").placeholder).toBe("neu eingeben");
		await type("password", "pw");
		command("apply").run();
		await flush();
		expect(dev.sent[1]).toMatchObject({ host: "other", keepPassword: false, password: "pw" });
	});

	it("shows a refusal and keeps the draft", async () => {
		dev.result = mqtt.SetResult.Invalid;
		await type("host", "x");
		command("apply").run();
		await flush();
		expect(app.textContent).toContain("nicht gültig");
		expect(input("host").value).toBe("x");
		command("discard").run();
		await flush();
		expect(input("host").value).toBe("broker");
	});
});

// The device takes its names from the OPC UA address space (src/mqtt_variables.hpp), the page derives them.
it("the page and the device use the same names", () => {
	const generated = readFileSync("../generated/register_map_opcua.hpp", "utf8");
	const device = [...generated.matchAll(/\{Table::(\w+), (\d+), ([12])\},\s*\/\/ (\w+)/g)].map((m) => `${m[1].toLowerCase()} ${m[2]} ${m[4]}`);
	const page = MQTT_REGIONS.flatMap((r) => r.registers).map((r) => `${r.bank} ${r.address} ${mqttName(r)}`);
	expect(page.sort()).toEqual(device.sort());
});
