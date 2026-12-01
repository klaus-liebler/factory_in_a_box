// The PLC page's logic without the DOM: example project, simulator with the plant model,
// declaration table <-> text, value parsing.
import { describe, expect, it } from "vitest";
import { addRow, deleteRow, parseRows, updateRow } from "./decl-table.ts";
import { COMMAND_VARS, IO_VARS, ioSource } from "./io-list.ts";
import { addObject, build, crossReferences, declLines, exampleProject, nameProblem, objectTree, parseProject, removeObject, renameIn, renameObject, addFolder, allFolders, deleteFolder, folderNameProblem, moveFolder, moveFolderProblem, moveObject, objectsIn, renameFolder, type CrossRef, type FolderNode, type Project } from "./project.ts";
import { Simulator } from "./simulator.ts";
import { formatTime, parseValue } from "./values.ts";
import { T } from "../compiler/types.ts";

/** Runs n cycles of the simulator synchronously (instead of its timer). */
const prgOf = (p: Project) => p.objects.find((o) => o.name === "PLC_PRG")!;

function cycles(sim: Simulator, n: number) {
	for (let i = 0; i < n; i++) (sim as unknown as { cycle(): void }).cycle();
}

describe("PLC IDE", () => {
	it("the I/O list compiles and maps the register names", () => {
		expect(IO_VARS.find((v) => v.name === "ConveyorPwm")).toMatchObject({ type: "UINT", direction: "output", address: "%QW40" });
		expect(IO_VARS.find((v) => v.name === "Lightbarrier1")).toMatchObject({ type: "BOOL", direction: "input", address: "%IX180" });
		expect(ioSource()).toContain("Stepper1Target : DINT;");
	});

	it("the example project compiles without diagnostics", () => {
		const b = build(exampleProject());
		expect(b.located.map((l) => l.diagnostic.message)).toEqual([]);
		expect(b.result.ok).toBe(true);
	});

	it("the example sorts pieces on the simulated conveyor", () => {
		const sim = new Simulator();
		expect(sim.download(build(exampleProject()).result)).toBe(true);
		sim.state = "RUN"; // without the timer
		cycles(sim, 600); // 30 s
		expect(sim.state).toBe("RUN");
		expect(sim.read("PLC_PRG.Pieces.CV").value).toBe(10); // stops after 10 pieces
		expect(sim.read("ConveyorPwm").value).toBe(0);
		expect(sim.plant.ejected).toBeGreaterThanOrEqual(4); // every second one
		expect(sim.read("PLC_PRG.Ejected").value).toBe(sim.plant.ejected);
	});

	it("maps diagnostics to declaration and implementation lines", () => {
		const p = exampleProject();
		prgOf(p).body = "ConveyorPwm := 600;\nFoo := 1;\n";
		const b = build(p);
		expect(b.located.map((l) => [l.object, l.part, l.line, l.diagnostic.message])).toEqual([["plc_prg", "body", 2, "unknown variable 'Foo'"]]);
	});

	it("reports a runtime error with its line", () => {
		const p = exampleProject();
		prgOf(p).body = "Ejected := Ejected + 1;\nConveyorPwm := INT_TO_UINT(10 / (3 - Ejected));\n"; // cycle 3: / 0
		const sim = new Simulator();
		sim.download(build(p).result);
		sim.state = "RUN";
		cycles(sim, 5);
		expect(sim.state).toBe("ERROR");
		expect(sim.error?.trap).toBe("DIV_BY_ZERO");
		expect(sim.error!.line! - declLines(prgOf(p))).toBe(2);
	});

	it("forced values win against the program and the plant", () => {
		const sim = new Simulator();
		sim.download(build(exampleProject()).result);
		sim.state = "RUN";
		sim.force("ConveyorPwm", 123);
		sim.force("Enable", false);
		cycles(sim, 3);
		expect(sim.read("ConveyorPwm").value).toBe(123);
		expect(sim.read("Enable").value).toBe(false);
	});

	it("declaration table edits the text", () => {
		const decl = "PROGRAM P\nVAR\n    a : INT := 1; (* first *)\nEND_VAR\nVAR_INPUT\n    b : BOOL;\nEND_VAR";
		const rows = parseRows(decl);
		expect(rows.map((r) => [r.cls, r.name, r.type, r.init, r.comment])).toEqual([["VAR", "a", "INT", "1", "first"], ["VAR_INPUT", "b", "BOOL", "", ""]]);
		const renamed = updateRow(decl, rows[0], { name: "count", type: "DINT" });
		expect(parseRows(renamed)[0]).toMatchObject({ name: "count", type: "DINT", init: "1", comment: "first" });
		const moved = updateRow(decl, rows[0], { cls: "VAR_INPUT" });
		expect(parseRows(moved).map((r) => `${r.cls}:${r.name}`)).toEqual(["VAR_INPUT:b", "VAR_INPUT:a"]);
		const added = addRow(decl, { cls: "VAR_OUTPUT", qualifier: "", name: "q", type: "BOOL", init: "", comment: "" });
		expect(added.endsWith("VAR_OUTPUT\n    q : BOOL;\nEND_VAR")).toBe(true);
		expect(parseRows(deleteRow(decl, rows[1])).map((r) => r.name)).toEqual(["a"]);
	});

	it("parses and formats values", () => {
		expect(parseValue(T.BOOL, "true")).toBe(true);
		expect(parseValue(T.INT, "70000")).toBe(null);
		expect(parseValue(T.BYTE, "16#ff")).toBe(255);
		expect(parseValue(T.TIME, "T#1m2s5ms")).toBe(62005);
		expect(parseValue(T.LINT, "-5")).toBe(-5n);
		expect(formatTime(62005)).toBe("T#1m2s005ms");
		expect(formatTime(3101)).toBe("T#3s101ms");
		expect(formatTime(2000)).toBe("T#2s000ms");
		expect(formatTime(50)).toBe("T#050ms");
		expect(formatTime(0)).toBe("T#000ms");
		expect(formatTime(-1500)).toBe("T#-1s500ms");
		expect(parseValue(T.TIME, "T#1m2s005ms")).toBe(62005);
	});
});

describe("PLC IDE: several POUs (P4)", () => {
	it("the example is split into GVL, FB and PRG; the FB's instance is visible online", () => {
		const p = exampleProject();
		expect(p.objects.map((o) => [o.name, o.kind, o.lang])).toEqual([["GVL", "GVL", "ST"], ["FB_Ejector", "FB", "ST"], ["PLC_PRG", "PRG", "ST"],
			["FBD_PRG", "PRG", "FBD"], ["SFC_PRG", "PRG", "SFC"]]);
		expect(p.tasks[0].programs).toEqual(["PLC_PRG"]);  // the graphical ones would fight PLC_PRG for the outputs
		const sim = new Simulator();
		expect(sim.download(build(p).result)).toBe(true);
		sim.state = "RUN";
		cycles(sim, 600);
		expect(sim.read("PLC_PRG.Ejector.Count").value).toBe(sim.plant.ejected);
		expect(sim.read("PiecesMax").value).toBe(10);
	});

	it("diagnostics belong to their object (FB, GVL, DUT)", () => {
		let p = exampleProject();
		const fb = p.objects.find((o) => o.kind === "FB")!;
		fb.body = "Valve := Arrive;\nCount := Missing;\n";
		p = addObject(p, "DUT", "ST_Part").project;
		p.objects.find((o) => o.name === "ST_Part")!.decl = "TYPE ST_Part :\nSTRUCT\n    Size : NoType;\nEND_STRUCT\nEND_TYPE";
		const b = build(p);
		expect(b.located.map((l) => [l.object, l.part, l.line]).sort()).toEqual([["fb_ejector", "body", 2], ["st_part", "decl", 3]]);
	});

	it("adds, renames (with every reference) and removes objects", () => {
		let p = exampleProject();
		expect(nameProblem(p, "fb_ejector")).toBe("Name schon vergeben");
		expect(nameProblem(p, "2x")).toBe("kein gültiger Bezeichner");
		const added = addObject(p, "PRG", "PRG_Lamp");
		p = added.project;
		expect(p.tasks[0].programs).toEqual(["PLC_PRG", "PRG_Lamp"]);
		p = renameObject(p, "fb_ejector", "FB_Pusher");
		const prg = p.objects.find((o) => o.name === "PLC_PRG")!;
		expect(prg.decl).toContain("Ejector : FB_Pusher;");
		expect(p.objects.find((o) => o.id === "fb_ejector")!.decl.startsWith("FUNCTION_BLOCK FB_Pusher")).toBe(true);
		p = renameObject(p, added.object.id, "PRG_Light");
		expect(p.tasks[0].programs).toEqual(["PLC_PRG", "PRG_Light"]);
		expect(build(p).result.ok).toBe(true);
		p = removeObject(p, added.object.id);
		expect(p.tasks[0].programs).toEqual(["PLC_PRG"]);
		expect(build(p).result.ok).toBe(true);
	});

	it("the declaration table edits a global variable list (VAR_GLOBAL rows)", () => {
		const p = exampleProject();
		const gvl = p.objects.find((o) => o.kind === "GVL")!;
		const rows = parseRows(gvl.decl);
		expect(rows.map((r) => [r.cls, r.name, r.type, r.init])).toEqual([["VAR_GLOBAL", "Enable", "BOOL", "TRUE"], ["VAR_GLOBAL", "PiecesMax", "INT", "10"]]);
		gvl.decl = addRow(updateRow(gvl.decl, rows[1], { init: "12" }), { cls: "VAR_GLOBAL", qualifier: "", name: "Mode", type: "INT", init: "", comment: "new" });
		expect(parseRows(gvl.decl).map((r) => r.name)).toEqual(["Enable", "PiecesMax", "Mode"]);
		const b = build(p);
		expect(b.ok).toBe(true);
		expect(b.result.debug!.resolve("Mode")).toBeTruthy();
		const sim = new Simulator();
		sim.download(b.result);
		expect(sim.read("PiecesMax").value).toBe(12);
	});

	it("folders: an explorer tree of nested folders, folders before objects, empty folders exist; saved in the file", () => {
		let p = exampleProject();
		p = addFolder(p, "", " Bausteine ");
		p = addFolder(p, "Bausteine", "Ventile");
		p = addFolder(p, "", "Ablauf");
		p = moveObject(p, "fb_ejector", "Bausteine/Ventile");
		p = moveObject(p, "sfc_prg", "Ablauf");
		expect(folderNameProblem(p, "", "bausteine")).toBe("Ordner gibt es schon");
		expect(folderNameProblem(p, "Bausteine", "a/b")).toBe("kein '/' im Namen");
		expect(folderNameProblem(p, "Ablauf", "Ventile")).toBeNull();
		const shape = (n: FolderNode): unknown => [n.name, n.folders.map(shape), n.objects.map((o) => o.name)];
		expect(shape(objectTree(p))).toEqual(["", [["Ablauf", [], ["SFC_PRG"]], ["Bausteine", [["Ventile", [], ["FB_Ejector"]]], []]], ["GVL", "PLC_PRG", "FBD_PRG"]]);
		const back = parseProject(JSON.stringify(p));
		expect(back.objects.find((o) => o.id === "fb_ejector")!.folder).toBe("Bausteine/Ventile");
		expect(allFolders(back)).toEqual(["Ablauf", "Bausteine", "Bausteine/Ventile"]);
		expect(build(back).ok).toBe(true);  // folders are only for the overview
	});

	it("folders: rename and move take the subfolders and objects along; an object moves out to the root", () => {
		let p = exampleProject();
		p = addFolder(addFolder(p, "", "A"), "A", "B");
		p = moveObject(p, "fb_ejector", "A/B");
		p = renameFolder(p, "A", "Anlage");
		expect(allFolders(p)).toEqual(["Anlage", "Anlage/B"]);
		expect(p.objects.find((o) => o.id === "fb_ejector")!.folder).toBe("Anlage/B");
		p = addFolder(p, "", "Ziel");
		expect(moveFolderProblem(p, "Anlage", "Anlage/B")).toBe("ein Ordner kann nicht in sich selbst");
		expect(moveFolderProblem(p, "Anlage/B", "Anlage")).toBe("liegt schon dort");
		expect(moveFolderProblem(p, "Anlage/B", "Ziel")).toBeNull();
		p = moveFolder(p, "Anlage/B", "Ziel");
		expect(allFolders(p)).toEqual(["Anlage", "Ziel", "Ziel/B"]);
		expect(p.objects.find((o) => o.id === "fb_ejector")!.folder).toBe("Ziel/B");
		p = moveObject(p, "fb_ejector", "");
		expect(p.objects.find((o) => o.id === "fb_ejector")!.folder).toBeUndefined();
		expect(allFolders(p)).toContain("Ziel/B");  // the emptied folder stays
	});

	it("folders: deleting one either moves its objects to the root or deletes them (and takes them out of the task)", () => {
		let p = exampleProject();
		p = addFolder(addFolder(p, "", "X"), "X", "Y");
		p = moveObject(moveObject(p, "plc_prg", "X/Y"), "gvl", "X");
		expect(objectsIn(p, "X").map((o) => o.name)).toEqual(["GVL", "PLC_PRG"]);
		const kept = deleteFolder(p, "X", "toRoot");
		expect(allFolders(kept)).toEqual([]);
		expect(kept.objects.map((o) => [o.name, o.folder])).toEqual(p.objects.map((o) => [o.name, undefined]));
		expect(kept.tasks[0].programs).toEqual(["PLC_PRG"]);
		const gone = deleteFolder(p, "X", "delete");
		expect(allFolders(gone)).toEqual([]);
		expect(gone.objects.map((o) => o.name)).toEqual(["FB_Ejector", "FBD_PRG", "SFC_PRG"]);
		expect(gone.tasks[0].programs).toEqual([]);
	});

	it("cross references: declarations, ST uses, FBD and SFC, not comments or fields", () => {
		const p = exampleProject();
		const prg = prgOf(p);
		prg.body += "(* Enable in a comment *)\nEjected := Ejector.Count;\n";
		const refs = crossReferences(p, "enable");
		const at = (r: CrossRef) => `${p.objects.find((o) => o.id === r.object)!.name}:${r.where}${r.declares ? ":D" : ""}`;
		expect(refs.map(at)).toEqual(["GVL:decl:D", "PLC_PRG:body", "PLC_PRG:body", "FBD_PRG:fbd", "FBD_PRG:fbd"]);
		expect(refs.filter((r) => r.where === "body").map((r) => r.line)).toEqual([3, 5]);
		// a POU: its header, the instance declaration, an FBD box
		const fb = crossReferences(p, "FB_Ejector").map(at);
		expect(fb).toEqual(["FB_Ejector:decl:D", "PLC_PRG:decl"]);
		// by name: FB_Ejector's output (declared, twice in "Count := Count + 1") and the SFC step Count; not
		// PLC_PRG's "Ejector.Count" (a field after '.')
		expect(crossReferences(p, "Count").map(at)).toEqual(["FB_Ejector:decl:D", "FB_Ejector:body", "FB_Ejector:body", "SFC_PRG:sfc:D"]);
		// an FBD instance, an SFC step and its use in a transition condition
		expect(crossReferences(p, "Eject").map(at)).toEqual(["FBD_PRG:fbd:D", "SFC_PRG:sfc:D", "SFC_PRG:sfc"]);
		expect(crossReferences(p, "1x")).toEqual([]);
	});

	it("renaming leaves comments, strings and fields of the same name alone; enum literals follow", () => {
		const t = "x : Mode := Mode#Auto; (* Mode *) s := 'Mode'; y := a.Mode; z := MODE;";
		expect(renameIn(t, "Mode", "E_Mode")).toBe("x : E_Mode := E_Mode#Auto; (* Mode *) s := 'Mode'; y := a.Mode; z := E_Mode;");
	});
});

describe("PLC IDE: FBD and SFC objects of the project (P5/P6)", () => {
	/** A function block in FBD: Q := A AND NOT B. */
	function withFbdBlock(p: Project): Project {
		const added = addObject(p, "FB", "FB_Gate", undefined, "FBD");
		const fb = added.project.objects.find((o) => o.id === added.object.id)!;
		fb.decl = "FUNCTION_BLOCK FB_Gate\nVAR_INPUT\n    A : BOOL;\n    B : BOOL;\nEND_VAR\nVAR_OUTPUT\n    Q : BOOL;\nEND_VAR";
		fb.networks = [{
			id: "n1", title: "", wires: [
				{ from: { node: "a", pin: "OUT" }, to: { node: "and", pin: "IN1" } },
				{ from: { node: "b", pin: "OUT" }, to: { node: "not", pin: "IN" } },
				{ from: { node: "not", pin: "OUT" }, to: { node: "and", pin: "IN2" } },
				{ from: { node: "and", pin: "OUT" }, to: { node: "q", pin: "IN" } },
			],
			nodes: [
				{ kind: "input", id: "a", x: 0, y: 0, expr: "A" },
				{ kind: "input", id: "b", x: 0, y: 40, expr: "B" },
				{ kind: "box", id: "not", x: 100, y: 40, type: "NOT" },
				{ kind: "box", id: "and", x: 200, y: 0, type: "AND" },
				{ kind: "output", id: "q", x: 300, y: 0, target: "Q" },
			],
		}];
		return added.project;
	}

	it("a function block in FBD, called by an ST program, ends with END_FUNCTION_BLOCK and runs", () => {
		const p = withFbdBlock(exampleProject());
		const prg = prgOf(p);
		prg.decl = prg.decl.replace("END_VAR", "    Gate : FB_Gate;\n    GateQ : BOOL;\nEND_VAR");
		prg.body += "Gate(A := Lightbarrier1, B := Lightbarrier2);\nGateQ := Gate.Q;\n";
		const b = build(p);
		expect(b.located.map((l) => l.diagnostic.message)).toEqual([]);
		expect(b.ok).toBe(true);
		expect(b.generated.get("fb_gate")!.text).toMatch(/END_FUNCTION_BLOCK\n$/);
		const sim = new Simulator();
		sim.plantEnabled = false;
		expect(sim.download(b.result)).toBe(true);
		sim.state = "RUN";
		sim.force("Lightbarrier1", true);
		cycles(sim, 1);
		expect(sim.read("PLC_PRG.GateQ").value).toBe(true);
		sim.force("Lightbarrier2", true);
		cycles(sim, 1);
		expect(sim.read("PLC_PRG.GateQ").value).toBe(false);
	});

	it("two SFCs in one project share the step type; a graphical program runs alone with a task of its own", () => {
		let p = exampleProject();
		p = addObject(p, "PRG", "SFC_Two", undefined, "SFC").project;
		const b = build(p);
		expect(b.located.map((l) => l.diagnostic.message)).toEqual([]);
		expect(b.ok).toBe(true);
		const alone = build(p, [{ name: "MainTask", intervalCycles: 1, programs: ["SFC_PRG"] }]);
		const sim = new Simulator();
		expect(sim.download(alone.result)).toBe(true);
		sim.state = "RUN";
		cycles(sim, 2);
		expect(sim.read("SFC_PRG.Start.X").value).toBe(true);
		expect(sim.read("ConveyorPwm").value).toBe(600);
	});

	it("a structure problem of a chart blocks the build; diagnostics of the generated ST map to the object", () => {
		const p = exampleProject();
		const sfc = p.objects.find((o) => o.name === "SFC_PRG")!;
		sfc.chart = [{ kind: "step", id: "a", name: "A", actions: [] }, { kind: "step", id: "b", name: "B", actions: [] }];
		const fbd = p.objects.find((o) => o.name === "FBD_PRG")!;
		fbd.networks![0].nodes.push({ kind: "output", id: "zz", x: 0, y: 300, target: "Nowhere" });
		fbd.networks![0].wires.push({ from: { node: "i1", pin: "OUT" }, to: { node: "zz", pin: "IN" } });
		const b = build(p);
		expect(b.ok).toBe(false);
		expect(b.generated.get("sfc_prg")!.problems.length).toBeGreaterThan(0);
		expect(b.located.map((l) => [l.object, l.part])).toEqual([["fbd_prg", "body"]]);
	});

	it("the project's FBs and functions and the FCU library are FBD boxes; renaming an FB renames its boxes", () => {
		let p = addObject(exampleProject(), "FUN", "FUN_Twice", "INT").project;
		const fun = p.objects.find((o) => o.name === "FUN_Twice")!;
		fun.decl = "FUNCTION FUN_Twice : INT\nVAR_INPUT\n    X : INT;\nEND_VAR";
		fun.body = "FUN_Twice := X * 2;\n";
		const fbd = p.objects.find((o) => o.name === "FBD_PRG")!;
		fbd.decl = "PROGRAM FBD_PRG\nVAR\n    Doubled : INT;\nEND_VAR";
		fbd.networks = [{
			id: "n1", title: "", wires: [
				{ from: { node: "lb", pin: "OUT" }, to: { node: "ej", pin: "Arrive" } },
				{ from: { node: "ej", pin: "Valve" }, to: { node: "v", pin: "IN" } },
				{ from: { node: "ten", pin: "OUT" }, to: { node: "tw", pin: "X" } },
				{ from: { node: "tw", pin: "OUT" }, to: { node: "d", pin: "IN" } },
			],
			nodes: [
				{ kind: "input", id: "lb", x: 0, y: 0, expr: "Lightbarrier2" },
				{ kind: "box", id: "ej", x: 100, y: 0, type: "FB_Ejector", instance: "Ejector1" },  // Select unconnected: left out
				{ kind: "output", id: "v", x: 300, y: 0, target: "Valve1" },
				{ kind: "input", id: "ten", x: 0, y: 100, expr: "INT#21" },
				{ kind: "box", id: "tw", x: 100, y: 100, type: "FUN_Twice" },
				{ kind: "output", id: "d", x: 300, y: 100, target: "Doubled" },
				{ kind: "box", id: "home", x: 100, y: 200, type: "FCU_StepperHome", instance: "Home1" },
			],
		}];
		p.tasks[0].programs = ["FBD_PRG"];
		let b = build(p);
		expect(b.located.map((l) => l.diagnostic.message)).toEqual([]);
		expect(b.ok).toBe(true);
		const st = b.generated.get("fbd_prg")!.text;
		expect(st).toContain("Ejector1 : FB_Ejector;");
		expect(st).toContain("Ejector1(Arrive := Lightbarrier2);");
		expect(st).toContain("Home1 : FCU_StepperHome;");
		const sim = new Simulator();
		expect(sim.download(b.result)).toBe(true);
		sim.state = "RUN";
		cycles(sim, 1);
		expect(sim.read("FBD_PRG.Doubled").value).toBe(42);

		p = renameObject(p, "fb_ejector", "FB_Pusher");
		expect(p.objects.find((o) => o.name === "FBD_PRG")!.networks![0].nodes.find((n) => n.id === "ej")).toMatchObject({ type: "FB_Pusher" });
		b = build(p);
		expect(b.ok).toBe(true);
	});

	it("renaming a function changes its calls in FBD expressions and SFC conditions and actions", () => {
		let p = addObject(exampleProject(), "FUN", "FUN_Ok", "BOOL").project;
		const fun = p.objects.find((o) => o.name === "FUN_Ok")!;
		fun.body = "FUN_Ok := TRUE;\n";
		const fbd = p.objects.find((o) => o.name === "FBD_PRG")!;
		(fbd.networks![0].nodes.find((n) => n.id === "i2") as { expr: string }).expr = "Enable AND FUN_Ok()";
		const sfc = p.objects.find((o) => o.name === "SFC_PRG")!;
		(sfc.chart![1] as { condition: string }).condition = "Lightbarrier1 AND FUN_Ok()";
		expect(build(p).ok).toBe(true);
		p = renameObject(p, fun.id, "FUN_Ready");
		expect(JSON.stringify(p)).not.toContain("FUN_Ok");
		expect(build(p).ok).toBe(true);
	});
});

describe("PLC IDE: I/O bindings", () => {
	it("the image binds every I/O variable to its register; command registers are not I/O", async () => {
		const { Vm } = await import("../vm.ts");
		const r = build(exampleProject()).result;
		const vm = new Vm(new Uint8Array(32 * 1024));
		expect(vm.load(r.image!)).toBe("none");
		expect(vm.io.length).toBe(IO_VARS.length + COMMAND_VARS.length);
		const pwm = vm.io.find((b) => b.reg === 40)!;
		expect(pwm).toMatchObject({ area: 1, kind: 1, bits: 16, signed: false, addr: r.debug!.resolve("ConveyorPwm")!.addr });
		const target = vm.io.find((b) => b.reg === 61)!;
		expect(target).toMatchObject({ bits: 32, signed: true });
		expect(IO_VARS.some((v) => v.name === "Stepper1StartHoming")).toBe(false);
		expect(vm.io.find((b) => b.reg === 69)).toMatchObject({ area: 1, kind: 2, bits: 16 }); // command
	});
});
