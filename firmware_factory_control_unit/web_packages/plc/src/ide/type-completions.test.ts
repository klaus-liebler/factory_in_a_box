// The type column's candidates, grouped: elementary, project, standard library, further libraries.
import { describe, expect, it } from "vitest";
import { boxesFor, exampleProject } from "./project.ts";
import { TYPE_GROUPS, typeCompletions } from "./type-completions.ts";

const project = exampleProject();
const src = {
	duts: ["Rezept"],
	standardFbs: ["TON", "CTU", "R_TRIG"],
	boxes: boxesFor(project, project.objects.find((o) => o.kind === "PRG")!),
};
const top = typeCompletions(src, { prefix: "", object: null });
const groupsInOrder = [...new Set(top.map((c) => c.group))];

describe("type completions", () => {
	it("groups in the order elementary, project, standard, libraries", () => {
		expect(groupsInOrder.slice(0, 3)).toEqual([TYPE_GROUPS.elementary, TYPE_GROUPS.project, TYPE_GROUPS.standard]);
		expect(groupsInOrder).toContain("FCU-Bibliothek");
		expect(groupsInOrder).toContain("Bibliothek VDI3814");
		expect(groupsInOrder).toContain("Bibliothek SIM");
	});

	it("each candidate in its group", () => {
		const group = (label: string) => top.find((c) => c.label === label)?.group;
		expect(group("BOOL")).toBe(TYPE_GROUPS.elementary);
		expect(group("TIME")).toBe(TYPE_GROUPS.elementary);
		expect(group("ARRAY")).toBe(TYPE_GROUPS.elementary);
		expect(group("Rezept")).toBe(TYPE_GROUPS.project);
		expect(group("TON")).toBe(TYPE_GROUPS.standard);
		expect(top.some((c) => c.label.startsWith("FCU_") && c.group === "FCU-Bibliothek")).toBe(true);
		expect(top.some((c) => c.label.startsWith("VDI3814.") && c.group === "Bibliothek VDI3814")).toBe(true);
		expect(top.every((c) => c.kind !== "function")).toBe(true);  // functions are no types
	});

	it("after a namespace: its blocks by their short name", () => {
		const vdi = typeCompletions(src, { prefix: "", object: "vdi3814" });
		expect(vdi.length).toBeGreaterThan(0);
		expect(vdi.every((c) => !c.label.includes(".") && c.group === "Bibliothek VDI3814")).toBe(true);
	});
});
