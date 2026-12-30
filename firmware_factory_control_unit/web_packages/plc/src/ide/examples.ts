// The example projects (the IDE's "open" dialog, the demo SD card of tools/run-renode-fcu.py --demo):
//   Sortieranlage  the sorting conveyor in ST, FBD and SFC with an operating page (project.ts exampleProject)
//   Blinki         the smallest SFC: the WS2812 strip blinks, one second on, one second off
//   Destillation   a fictitious chemical plant with its process picture (example-distillation.ts)
//   Building       a small building automation in FBD with the VDI 3814 blocks on the factory's sensors and
//                  actuators, with an operating page
import { distillationProject } from "./example-distillation.ts";
import { exampleProject, type Project } from "./project.ts";
import { sfcId } from "./sfc.ts";
import type { FbdNetwork, FbdNode, FbdWire } from "./fbd.ts";
import { newElement, PEN_COLORS, type HmiElement, type HmiKind, type HmiPage } from "../hmi/hmi.ts";

export interface ExampleInfo {
	/** The project name (also its file name on the device). */
	name: string;
	description: string;
	make: () => Project;
}

export const EXAMPLES: readonly ExampleInfo[] = [
	{ name: "Sortieranlage", description: "Förderband mit Auswerfer in ST, FUP und AS, mit Bedienseite", make: exampleProject },
	{ name: "Blinki", description: "Ablaufsprache: der WS2812-Streifen blinkt im Sekundentakt", make: blinkiProject },
	{ name: "Destillation", description: "Chemieanlage mit Prozessbild: Rührkessel, Kolonne, Pumpen, Ventile – geregelt und simuliert", make: distillationProject },
	{ name: "Building", description: "Gebäudeautomation mit VDI-3814-Bausteinen in FUP, mit Bedienseite", make: buildingProject },
];

// ---- Blinki -------------------------------------------------------------------------------------------------
/** WS2812 channel 1 (the strip): pattern 3 (green) for a second, 0 (off) for a second, in SFC. */
export function blinkiProject(): Project {
	return {
		format: 1,
		name: "Blinki",
		objects: [{
			id: "plc_prg", name: "PLC_PRG", kind: "PRG", lang: "SFC", body: "",
			decl: "PROGRAM PLC_PRG\nVAR\nEND_VAR",
			chart: [
				{ kind: "step", id: sfcId(), name: "Aus", actions: [{ qualifier: "N", body: "Ws2812Ch1Pattern := 0" }] },
				{ kind: "trans", id: sfcId(), condition: "Aus.T >= T#1s" },
				{ kind: "step", id: sfcId(), name: "An", actions: [{ qualifier: "N", body: "Ws2812Ch1Pattern := 3" }] },
				{ kind: "trans", id: sfcId(), condition: "An.T >= T#1s" },
				{ kind: "jump", id: sfcId(), target: "Aus" },
			],
		}],
		tasks: [{ name: "MainTask", intervalCycles: 1, programs: ["PLC_PRG"] }],
	};
}

// ---- Building -----------------------------------------------------------------------------------------------
// The factory as a building:
//   corridor   light barrier 1 = motion detector, the button on the page = light switch, the WS2812 strip = light
//   outside    the brightness slider on the page (the FCU has no light sensor), the single WS2812 LED = outdoor light
//   climate    the chip temperature = room temperature, the compressor = ventilation fan
//   schedule   a software clock (60 times fast: an hour per minute) and the occupancy times 7:00-18:00

/** An FBD network from compact node lists: wires as "node.pin -> node.pin". */
function net(id: string, title: string, nodes: FbdNode[], wires: string[]): FbdNetwork {
	const ws: FbdWire[] = wires.map((w) => {
		const [from, to] = w.split("->").map((s) => s.trim());
		const [fn, fp] = from.split(".");
		const [tn, tp] = to.split(".");
		return { from: { node: fn, pin: fp }, to: { node: tn, pin: tp } };
	});
	return { id, title, nodes, wires: ws };
}
const inp = (id: string, x: number, y: number, expr: string): FbdNode => ({ kind: "input", id, x, y, expr });
const box = (id: string, x: number, y: number, type: string, instance?: string): FbdNode =>
	(instance ? { kind: "box", id, x, y, type, instance } : { kind: "box", id, x, y, type });
const out = (id: string, x: number, y: number, target: string): FbdNode => ({ kind: "output", id, x, y, target });

export const BUILDING_DECL = `PROGRAM PLC_PRG
VAR
    TasterFlur : BOOL;              (* light switch in the corridor (operating page) *)
    TempGrenze : REAL := 45.0;      (* over-temperature limit [°C] *)
    LueftungModus : INT := 2;       (* ventilation: 0 off, 1 manual on, 2 automatic *)
    UhrTempo : REAL := 60.0;        (* the clock runs 60 times fast: an hour per minute *)
    AussenLux : REAL := 0.0;        (* outdoor brightness [lx] (operating page: no light sensor) *)
END_VAR`;

function buildingNetworks(): FbdNetwork[] {
	return [
		net("n1", "Flur: Bewegungsmelder (Lichtschranke 1) oder Taster startet das Treppenlicht", [
			inp("i1", 20, 30, "Lightbarrier1"),
			inp("i2", 20, 70, "T#100ms"),
			box("b1", 190, 20, "VDI3814.BI", "Melder"),
			inp("i3", 190, 150, "TasterFlur"),
			box("b2", 380, 30, "OR"),
			inp("i4", 380, 120, "T#30s"),
			inp("i5", 380, 150, "T#10s"),
			box("b3", 540, 30, "VDI3814.STAIRLIGHT", "Flurlicht"),
		], [
			"i1.OUT -> b1.In", "i2.OUT -> b1.Debounce", "b1.PV -> b2.IN1", "i3.OUT -> b2.IN2",
			"b2.OUT -> b3.Trigger", "i4.OUT -> b3.Duration", "i5.OUT -> b3.Warn",
		]),
		net("n2", "Flurlicht: WS2812-Streifen weiß (Muster 4) oder aus", [
			inp("i1", 20, 30, "Flurlicht.Q"),
			inp("i2", 20, 70, "0"),
			inp("i3", 20, 100, "4"),
			box("b1", 190, 20, "SEL"),
			out("o1", 360, 30, "Ws2812Ch1Pattern"),
		], ["i1.OUT -> b1.G", "i2.OUT -> b1.IN0", "i3.OUT -> b1.IN1", "b1.OUT -> o1.IN"]),
		net("n3", "Außen: Helligkeit in lx (Schieberegler der Bedienseite)", [
			inp("i1", 20, 30, "AussenLux"),
			inp("i2", 20, 70, "2000.0"),
			inp("i3", 20, 100, "2000.0"),
			inp("i4", 20, 130, "2.0"),
			box("b1", 250, 20, "VDI3814.AI", "Helligkeit"),
		], ["i1.OUT -> b1.Raw", "i2.OUT -> b1.RawHi", "i3.OUT -> b1.EngHi", "i4.OUT -> b1.Filter"]),
		net("n4", "Außenlicht: Tageslichtschaltung, Einzel-LED gelb (Palette 5)", [
			inp("i1", 20, 30, "Helligkeit.PV"),
			inp("i2", 20, 70, "T#3s"),
			box("b1", 190, 20, "VDI3814.DAYLIGHT", "Daemmerung"),
			inp("i3", 190, 130, "0"),
			inp("i4", 190, 160, "5"),
			box("b2", 380, 30, "SEL"),
			out("o1", 550, 40, "Ws2812Ch2Pattern"),
		], [
			"i1.OUT -> b1.Lux", "i2.OUT -> b1.Delay", "b1.Q -> b2.G", "i3.OUT -> b2.IN0", "i4.OUT -> b2.IN1", "b2.OUT -> o1.IN",
		]),
		net("n5", "Raumtemperatur (Chip-Temperatur): Grenzwert mit Hysterese und Meldung", [
			inp("i1", 20, 30, "INT_TO_REAL(CpuTemperatureC)"),
			inp("i2", 20, 70, "100.0"),
			inp("i3", 20, 100, "100.0"),
			inp("i4", 20, 130, "5.0"),
			box("b1", 250, 20, "VDI3814.AI", "Raumtemp"),
			inp("i5", 250, 200, "TempGrenze"),
			inp("i6", 250, 230, "2.0"),
			box("b2", 450, 30, "VDI3814.LIMITMON", "Grenzwert"),
			inp("i7", 450, 200, "T#2s"),
			box("b3", 640, 30, "VDI3814.NC", "Uebertemperatur"),
		], [
			"i1.OUT -> b1.Raw", "i2.OUT -> b1.RawHi", "i3.OUT -> b1.EngHi", "i4.OUT -> b1.Filter",
			"b1.PV -> b2.In", "i5.OUT -> b2.High", "i6.OUT -> b2.Hyst", "b2.QHigh -> b3.Event", "i7.OUT -> b3.Delay",
		]),
		net("n6", "Zeitplan: Uhr (Montag, 30.11.2026, 6:55 Uhr; schnell) und Belegung Mo-Fr 7-18 Uhr", [
			inp("i1", 20, 30, "11"),
			inp("i2", 20, 60, "30"),
			inp("i3", 20, 90, "6"),
			inp("i4", 20, 120, "55"),
			inp("i5", 20, 150, "UhrTempo"),
			box("b1", 190, 20, "VDI3814.CLOCK", "Uhr"),
			box("b2", 400, 30, "VDI3814.SCH", "Belegung"),
		], [
			"i1.OUT -> b1.Month", "i2.OUT -> b1.Day", "i3.OUT -> b1.Hour", "i4.OUT -> b1.Minute", "i5.OUT -> b1.Speed",
			"b1.Weekday -> b2.Weekday", "b1.TimeOfDay -> b2.TimeOfDay",
		]),
		net("n7", "Lüftung: bei Belegung oder Übertemperatur, Kompressor als Lüfter (600 ‰)", [
			inp("i1", 20, 30, "Belegung.Q"),
			inp("i2", 20, 60, "Grenzwert.QHigh"),
			box("b1", 190, 20, "OR"),
			inp("i3", 190, 110, "LueftungModus"),
			inp("i4", 190, 140, "FALSE"),
			box("b2", 360, 30, "VDI3814.MOTOR", "Luefter"),
			inp("i5", 360, 200, "0"),
			inp("i6", 360, 230, "600"),
			box("b3", 560, 30, "SEL"),
			out("o1", 730, 40, "CompressorPwm"),
		], [
			"i1.OUT -> b1.IN1", "i2.OUT -> b1.IN2", "b1.OUT -> b2.Auto", "i3.OUT -> b2.Mode", "i4.OUT -> b2.UseFeedback",
			"b2.Q -> b3.G", "i5.OUT -> b3.IN0", "i6.OUT -> b3.IN1", "b3.OUT -> o1.IN",
		]),
	];
}

function buildingPage(): HmiPage {
	const p: HmiPage = { id: "hmi_building", name: "Gebäude", width: 1280, height: 800, elements: [] };
	const add = (kind: HmiKind, x: number, y: number, over: Partial<HmiElement>) => {
		p.elements.push({ ...newElement(kind, x, y, p), ...over, id: `b${p.elements.length + 1}` });
	};
	add("label", 40, 20, { text: "Gebäude (VDI 3814)", fontSize: 30, w: 500, h: 50 });

	add("label", 40, 90, { text: "Flur", fontSize: 20, w: 300, h: 34 });
	add("button", 40, 140, { text: "Licht", label: "Taster Flur", var: "PLC_PRG.TasterFlur" });
	add("led", 180, 130, { label: "Bewegung", var: "Lightbarrier1", color: "green", w: 90 });
	add("led", 280, 130, { label: "Flurlicht", var: "PLC_PRG.Flurlicht.Q", color: "white", w: 90 });
	add("led", 380, 130, { label: "Vorwarnung", var: "PLC_PRG.Flurlicht.Warning", color: "orange", blink: true, w: 100 });
	add("digital", 490, 130, { label: "Restzeit", var: "PLC_PRG.Flurlicht.Remaining", w: 170 });

	add("label", 700, 90, { text: "Außen", fontSize: 20, w: 300, h: 34 });
	add("digital", 700, 130, { label: "Helligkeit", var: "PLC_PRG.Helligkeit.PV", unit: "lx", decimals: 0 });
	add("led", 890, 130, { label: "Außenlicht", var: "PLC_PRG.Daemmerung.Q", color: "yellow", w: 100 });
	add("slider", 1010, 130, { label: "Außenhelligkeit", var: "PLC_PRG.AussenLux", min: 0, max: 2000, step: 10, unit: "lx" });

	add("label", 40, 250, { text: "Klima", fontSize: 20, w: 300, h: 34 });
	add("gauge", 40, 290, { label: "Raumtemperatur", var: "PLC_PRG.Raumtemp.PV", min: 0, max: 80, unit: "°C", decimals: 1, warn: 40, alarm: 45 });
	add("slider", 240, 300, { label: "Grenzwert", var: "PLC_PRG.TempGrenze", min: 20, max: 80, step: 1, unit: "°C", w: 260 });
	add("alarm", 240, 400, { text: "Übertemperatur", var: "PLC_PRG.Uebertemperatur.Active", ackVar: "PLC_PRG.Uebertemperatur.Ack", prio: 3, w: 260 });
	add("trend", 540, 280, { label: "Temperatur", min: 0, max: 80, span: 120, w: 420, h: 220, pens: [
		{ var: "PLC_PRG.Raumtemp.PV", color: PEN_COLORS[0], label: "Raum °C" },
		{ var: "PLC_PRG.TempGrenze", color: PEN_COLORS[1], label: "Grenze °C" },
	] });

	add("label", 40, 540, { text: "Zeitplan und Lüftung", fontSize: 20, w: 400, h: 34 });
	add("digital", 40, 580, { label: "Stunde", var: "PLC_PRG.Uhr.H", decimals: 0, w: 110 });
	add("digital", 160, 580, { label: "Minute", var: "PLC_PRG.Uhr.Mi", decimals: 0, w: 110 });
	add("led", 290, 580, { label: "Belegt", var: "PLC_PRG.Belegung.Q", color: "blue", w: 80 });
	add("knob", 390, 560, { label: "Lüftung 0/1/2", var: "PLC_PRG.LueftungModus", min: 0, max: 2, step: 1 });
	add("led", 530, 580, { label: "Lüfter läuft", var: "PLC_PRG.Luefter.Running", color: "green", w: 100 });
	add("gauge", 650, 560, { label: "Kompressor", var: "CompressorPwm", min: 0, max: 1000, unit: "‰", decimals: 0 });
	return p;
}

export function buildingProject(): Project {
	return {
		format: 1,
		name: "Building",
		objects: [{ id: "plc_prg", name: "PLC_PRG", kind: "PRG", lang: "FBD", decl: BUILDING_DECL, body: "", networks: buildingNetworks() }],
		tasks: [{ name: "MainTask", intervalCycles: 1, programs: ["PLC_PRG"] }],
		hmi: [buildingPage()],
	};
}
