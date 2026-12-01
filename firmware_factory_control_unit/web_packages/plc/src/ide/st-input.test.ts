// @vitest-environment happy-dom
// The one-line ST field with code completion (SFC actions and conditions, FBD variables): the list while typing
// an identifier, after "a." and on Ctrl+Space; keys to choose and insert; the value reported once, as
// "value-change" - the inner input's native change does not leave the field.
import { beforeEach, describe, expect, it } from "vitest";
import type { Completion, CompletionContext } from "./st-editor.ts";
import type { StInput } from "./st-input.ts";
import "./st-input.ts";

const VARS: Completion[] = [
	{ label: "Ws2812Ch1Pattern", detail: "UINT", kind: "io" },
	{ label: "Ws2812Ch2Pattern", detail: "UINT", kind: "io" },
	{ label: "Flag1", detail: "global : BOOL", kind: "variable" },
	{ label: "Aus", detail: "Schritt", kind: "variable" },
];
const provider = (ctx: CompletionContext): Completion[] =>
	ctx.object?.toUpperCase() === "AUS" ? [{ label: "X", detail: "BOOL", kind: "field" }, { label: "T", detail: "TIME", kind: "field" }] : ctx.object ? [] : VARS;

let reported: string[] = [];
let nativeOutside = 0;

async function field(value = ""): Promise<{ f: StInput; input: HTMLInputElement }> {
	const f = document.createElement("plc-st-input") as StInput;
	f.value = value;
	f.completions = provider;
	f.addEventListener("value-change", (e) => reported.push((e as CustomEvent<string>).detail));
	document.body.appendChild(f);
	await f.updateComplete;
	return { f, input: f.querySelector("input")! };
}

async function type(f: StInput, input: HTMLInputElement, text: string): Promise<void> {
	input.value = text;
	input.setSelectionRange(text.length, text.length);
	input.dispatchEvent(new Event("input", { bubbles: true }));
	await f.updateComplete;
}

const key = async (f: StInput, input: HTMLInputElement, k: string, ctrl = false) => {
	input.dispatchEvent(new KeyboardEvent("keydown", { key: k, ctrlKey: ctrl, bubbles: true }));
	await f.updateComplete;
};
const items = (f: StInput) => [...f.querySelectorAll(".ste-complete li .ste-cl")].map((l) => l.textContent);

beforeEach(() => {
	document.body.innerHTML = "";
	reported = [];
	nativeOutside = 0;
	document.body.addEventListener("change", () => nativeOutside++);
});

describe("plc-st-input", () => {
	it("offers the variables that begin with what is typed; Down + Enter inserts, the next Enter reports", async () => {
		const { f, input } = await field();
		await type(f, input, "ws");
		expect(items(f)).toEqual(["Ws2812Ch1Pattern", "Ws2812Ch2Pattern"]);
		await key(f, input, "ArrowDown");
		await key(f, input, "Enter");
		expect(input.value).toBe("Ws2812Ch2Pattern");
		expect(items(f)).toEqual([]);
		expect(reported).toEqual([]);  // Enter chose from the list, it did not confirm the field
		await type(f, input, "Ws2812Ch2Pattern := 3");
		await key(f, input, "Enter");
		expect(reported).toEqual(["Ws2812Ch2Pattern := 3"]);
	});

	it("after a step name and a dot: its fields; Tab inserts", async () => {
		const { f, input } = await field();
		await type(f, input, "Aus.");
		expect(items(f)).toEqual(["T", "X"]);
		await key(f, input, "Tab");
		expect(input.value).toBe("Aus.T");
	});

	it("Ctrl+Space lists everything; Escape closes", async () => {
		const { f, input } = await field("x := ");
		input.setSelectionRange(5, 5);
		await key(f, input, " ", true);
		expect(items(f).length).toBe(VARS.length);
		await key(f, input, "Escape");
		expect(items(f)).toEqual([]);
	});

	it("leaving the field reports a change once; the native change stays inside", async () => {
		const { f, input } = await field("Flag1");
		await type(f, input, "Flag1 AND x");
		input.dispatchEvent(new Event("change", { bubbles: true }));
		input.dispatchEvent(new FocusEvent("blur"));
		input.dispatchEvent(new FocusEvent("blur"));
		await f.updateComplete;
		expect(reported).toEqual(["Flag1 AND x"]);
		expect(nativeOutside).toBe(0);
	});

	it("grouped candidates: a header per group, in the provider's order; the arrows skip the headers", async () => {
		const f = document.createElement("plc-st-input") as StInput;
		f.completions = () => [
			{ label: "TON", detail: "", kind: "fb", group: "Standard" },
			{ label: "BOOL", detail: "", kind: "type", group: "Elementar" },
			{ label: "INT", detail: "", kind: "type", group: "Elementar" },
		];
		f.openOnFocus = true;
		f.value = "BOOL";
		document.body.appendChild(f);
		await f.updateComplete;
		const input = f.querySelector("input")!;
		input.dispatchEvent(new FocusEvent("focus"));
		await f.updateComplete;
		expect([...f.querySelectorAll(".ste-complete li")].map((l) => (l.classList.contains("ste-group") ? `# ${l.textContent}` : l.querySelector(".ste-cl")?.textContent)))
			.toEqual(["# Standard", "TON", "# Elementar", "BOOL", "INT"]);
		await key(f, input, "ArrowDown");
		await key(f, input, "ArrowDown");
		await key(f, input, "Enter");
		expect(input.value).toBe("INT");  // the whole old text replaced
	});
});
