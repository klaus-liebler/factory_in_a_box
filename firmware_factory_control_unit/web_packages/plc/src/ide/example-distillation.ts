// The example project "Destillation": a fictitious chemical plant as a process picture - two feed tanks, a heated
// stirred reactor, a distillation column with reboiler and condenser, two product tanks. PLC_PRG controls it,
// FB_Anlage simulates it (blocks of the library SIM, filling 20 times fast), so everything moves in the browser
// simulator and on the FCU. The program uses only its own variables: it switches no output of the FCU.
import type { PlcObject, Project } from "./project.ts";
import { MEDIA, newElement, PEN_COLORS, pipeAlong, type HmiElement, type HmiKind, type HmiPage } from "../hmi/hmi.ts";

const STATE_DECL = `TYPE E_Zustand : (Aus, Anfahren, Aufheizen, Produktion, Gehalten, Abfahren) := Aus;
END_TYPE`;

const GVL_DECL = `VAR_GLOBAL
    (* Bedienung *)
    AnlageEin : BOOL := TRUE;
    SollTemp : REAL := 82.0;        (* Reaktor R101 [°C] *)
    SollDurchfluss : REAL := 6.0;   (* Zulauf der Kolonne [m3/h] *)
    StoerungP103 : BOOL;            (* Störung zum Üben *)
    Quittieren : BOOL;
END_VAR`;

const PLANT_DECL = `FUNCTION_BLOCK FB_Anlage
(* Simulation der Anlage: Stellgrößen hinein, Messwerte heraus *)
VAR_INPUT
    PumpeA : BOOL; PumpeB : BOOL; YA : REAL; YB : REAL;     (* Dosierung, Ventile [%] *)
    P103 : REAL;                                           (* Drehzahl [%] *)
    P104 : REAL;
    P105 : BOOL; P106 : BOOL;
    FuellenA : BOOL; FuellenB : BOOL;
    YDampf : REAL; YKolonne : REAL;                        (* Dampfventile [%] *)
END_VAR
VAR_OUTPUT
    QA : REAL; QB : REAL; QZulauf : REAL; QDampf : REAL; QSumpf : REAL;   (* [m3/h] *)
    StandB101 : REAL := 78.0; StandB102 : REAL := 52.0; StandR101 : REAL := 35.0;   (* [%] *)
    StandK101 : REAL := 40.0; StandB103 : REAL := 38.0; StandB104 : REAL := 24.0;
    Destillat : REAL;                                      (* seit dem Start [m3] *)
    TempR : REAL; TempKopf : REAL; TempSumpf : REAL;       (* [°C] *)
END_VAR
VAR
    B101 : SIM.VESSEL; B102 : SIM.VESSEL; R101 : SIM.VESSEL; K101 : SIM.VESSEL; B103 : SIM.VESSEL; B104 : SIM.VESSEL;
    V101 : SIM.ACTUATOR; V102 : SIM.ACTUATOR; V103 : SIM.ACTUATOR; V105 : SIM.ACTUATOR;
    FlussA : SIM.PT1; FlussB : SIM.PT1; Zulauf : SIM.PT1; Dampfstrom : SIM.PT1; Sumpf : SIM.PT1;
    NachA : SIM.PT1; NachB : SIM.PT1; AbB103 : SIM.PT1; AbB104 : SIM.PT1;
    Inhalt : SIM.THERMALMASS; Kopf : SIM.PT1; Boden : SIM.PT1;
    Q : REAL;
END_VAR`;

const PLANT_BODY = `(* Stellantriebe, 0-100 % in 4 s *)
V101(Continuous := TRUE, Y := YA, RunTime := T#4s);
V102(Continuous := TRUE, Y := YB, RunTime := T#4s);
V103(Continuous := TRUE, Y := YDampf, RunTime := T#4s);
V105(Continuous := TRUE, Y := YKolonne, RunTime := T#4s);

(* Volumenströme [m3/h]: eine halbe Sekunde Anlauf *)
Q := 0.0; IF PumpeA AND NOT B101.Empty THEN Q := 0.08 * V101.Pos; END_IF;
FlussA(In := Q, Tau := 0.5); QA := FlussA.Out;
Q := 0.0; IF PumpeB AND NOT B102.Empty THEN Q := 0.06 * V102.Pos; END_IF;
FlussB(In := Q, Tau := 0.5); QB := FlussB.Out;
Q := 0.0; IF NOT R101.Empty THEN Q := 0.1 * P103; END_IF;
Zulauf(In := Q, Tau := 0.5); QZulauf := Zulauf.Out;
Q := 0.0; IF NOT K101.Empty THEN Q := 0.1 * P104; END_IF;
Sumpf(In := Q, Tau := 0.5); QSumpf := Sumpf.Out;
Q := 0.0; IF FuellenA THEN Q := 14.0; END_IF; NachA(In := Q, Tau := 0.5);
Q := 0.0; IF FuellenB THEN Q := 12.0; END_IF; NachB(In := Q, Tau := 0.5);
Q := 0.0; IF P105 THEN Q := 12.0; END_IF; AbB103(In := Q, Tau := 0.5);
Q := 0.0; IF P106 THEN Q := 10.0; END_IF; AbB104(In := Q, Tau := 0.5);

(* Kolonne: über 80 °C im Sumpf verdampft gut die Hälfte des Zulaufs *)
Boden(In := 25.0 + 0.0133 * V105.Pos * 100.0 * LIMIT(0.0, 1.0 - 0.03 * QZulauf, 1.0), Tau := 6.0, Y0 := 60.0);
TempSumpf := Boden.Out;
Dampfstrom(In := QZulauf * 0.58 * LIMIT(0.0, (TempSumpf - 80.0) / 12.0, 1.0), Tau := 2.0);
QDampf := Dampfstrom.Out;
Q := 25.0; IF QDampf > 0.05 THEN Q := 71.5 + 0.4 * QDampf; END_IF;
Kopf(In := Q, Tau := 4.0, Y0 := 40.0); TempKopf := Kopf.Out;

(* Behälter, Füllvorgänge 20-mal schneller *)
B101(In1 := NachA.Out, Out1 := QA, Volume := 5.0, TimeLapse := 20.0, L0 := 78.0);
B102(In1 := NachB.Out, Out1 := QB, Volume := 5.0, TimeLapse := 20.0, L0 := 52.0);
R101(In1 := QA, In2 := QB, Out1 := QZulauf, Volume := 4.0, TimeLapse := 20.0, L0 := 35.0);
K101(In1 := MAX(QZulauf - QDampf, 0.0), Out1 := QSumpf, Volume := 1.0, TimeLapse := 20.0, L0 := 40.0);
B103(In1 := QDampf, Out1 := AbB103.Out, Volume := 5.0, TimeLapse := 20.0, L0 := 38.0);
B104(In1 := QSumpf, Out1 := AbB104.Out, Volume := 5.0, TimeLapse := 20.0, L0 := 24.0);
StandB101 := B101.Level; StandB102 := B102.Level; StandR101 := R101.Level;
StandK101 := K101.Level; StandB103 := B103.Level; StandB104 := B104.Level;
Destillat := LREAL_TO_REAL(B103.InTotal);

(* Reaktortemperatur: Mantelheizung gegen kalten Zulauf und Verluste *)
Inhalt(Q1 := 600.0 * V103.Pos, Q2 := -(QA + QB) * 60.0 * (Inhalt.Temp - 20.0), Capacity := 20000.0, UA := 50.0, T0 := 58.0);
TempR := Inhalt.Temp;
`;

const DECL = `PROGRAM PLC_PRG
VAR
    Zustand : E_Zustand;
    Anlage : FB_Anlage;                 (* die simulierte Anlage *)
    TIC101 : VDI3814.PID;               (* Reaktortemperatur -> Dampfventil V103 *)
    LIC101 : VDI3814.PID;               (* Reaktorstand -> Dosierung *)
    LIC201 : VDI3814.PID;               (* Sumpfstand -> P104 *)
    Dosieren : BOOL; Heizen : BOOL; Foerdern : BOOL;
    Ruehrwerk : BOOL; Kuehlwasser : BOOL; Ruecklauf : BOOL;
    PumpeA : BOOL; PumpeB : BOOL;
    DrehzahlP103 : REAL; DrehzahlP104 : REAL;
    FuellenA : BOOL; FuellenB : BOOL; AbfuellenB103 : BOOL; AbfuellenB104 : BOOL;
    UeberTemp : BOOL; StandHoch : BOOL; Nachfuellung : BOOL; PumpeGestoert : BOOL;
    Destillat : REAL;                   (* seit dem Start [m3] *)
END_VAR`;

const BODY = `(* Betriebszustände *)
CASE Zustand OF
    Aus:
        IF AnlageEin THEN Zustand := Anfahren; END_IF;
    Anfahren:
        IF Anlage.StandR101 >= 50.0 THEN Zustand := Aufheizen; END_IF;
    Aufheizen:
        IF Anlage.TempR >= SollTemp - 3.0 THEN Zustand := Produktion; END_IF;
    Produktion:
        IF PumpeGestoert THEN Zustand := Gehalten; END_IF;
    Gehalten:
        IF NOT PumpeGestoert THEN Zustand := Produktion; END_IF;
    Abfahren:
        IF AnlageEin THEN
            Zustand := Anfahren;
        ELSIF Anlage.StandR101 < 5.0 THEN
            Zustand := Aus;
        END_IF;
END_CASE;
IF NOT AnlageEin AND Zustand <> Aus THEN Zustand := Abfahren; END_IF;

Dosieren := Zustand = Anfahren OR Zustand = Aufheizen OR Zustand = Produktion OR Zustand = Gehalten;
Heizen := Dosieren AND Anlage.StandR101 > 20.0;
Foerdern := (Zustand = Produktion OR Zustand = Abfahren) AND NOT PumpeGestoert;
Ruehrwerk := Anlage.StandR101 > 15.0;

(* Störung: bleibt, bis die Ursache weg und quittiert ist *)
IF StoerungP103 THEN PumpeGestoert := TRUE; ELSIF Quittieren THEN PumpeGestoert := FALSE; END_IF;

(* Regler *)
LIC101(SP := 62.0, PV := Anlage.StandR101, Kp := 6.0, Tn := 25.0, Enable := Dosieren);
TIC101(SP := SollTemp, PV := Anlage.TempR, Kp := 6.0, Tn := 12.0, Enable := Heizen);
LIC201(SP := 50.0, PV := Anlage.StandK101, Kp := 2.0, Tn := 15.0, Reverse := TRUE);
PumpeA := LIC101.Y > 1.0;
PumpeB := PumpeA;
IF Foerdern THEN DrehzahlP103 := SollDurchfluss * 10.0; ELSE DrehzahlP103 := 0.0; END_IF;
DrehzahlP104 := LIC201.Y;
IF DrehzahlP104 < 2.0 THEN DrehzahlP104 := 0.0; END_IF;

(* Vorlagen nachfüllen, Produkte abfüllen: Zweipunkt mit Hysterese *)
IF Anlage.StandB101 < 25.0 THEN FuellenA := TRUE; ELSIF Anlage.StandB101 > 88.0 THEN FuellenA := FALSE; END_IF;
IF Anlage.StandB102 < 25.0 THEN FuellenB := TRUE; ELSIF Anlage.StandB102 > 88.0 THEN FuellenB := FALSE; END_IF;
IF Anlage.StandB103 > 80.0 THEN AbfuellenB103 := TRUE; ELSIF Anlage.StandB103 < 20.0 THEN AbfuellenB103 := FALSE; END_IF;
IF Anlage.StandB104 > 75.0 THEN AbfuellenB104 := TRUE; ELSIF Anlage.StandB104 < 15.0 THEN AbfuellenB104 := FALSE; END_IF;

Anlage(PumpeA := PumpeA, PumpeB := PumpeB, YA := LIC101.Y, YB := LIC101.Y, P103 := DrehzahlP103, P104 := DrehzahlP104,
    P105 := AbfuellenB103, P106 := AbfuellenB104, FuellenA := FuellenA, FuellenB := FuellenB,
    YDampf := TIC101.Y, YKolonne := SEL(Dosieren, 0.0, 65.0));
Kuehlwasser := Anlage.TempKopf > 45.0;
Ruecklauf := Anlage.QDampf > 0.3;
Destillat := Anlage.Destillat;

(* Meldungen *)
UeberTemp := Anlage.TempR > 92.0;
StandHoch := Anlage.StandR101 > 85.0;
Nachfuellung := FuellenA OR FuellenB;
`;

// ---- the process picture ---------------------------------------------------------------------------------------
export function distillationPage(): HmiPage {
	const p: HmiPage = { id: "hmi_destillation", name: "Destillation", width: 1440, height: 830, elements: [] };
	const put = (kind: HmiKind, x: number, y: number, w: number, h: number, over: Partial<HmiElement>) => {
		p.elements.push({ ...newElement(kind, 0, 0), ...over, x, y, w, h, id: `d${p.elements.length + 1}` });
	};
	const pipe = (v: string, max: number, color: string, points: [number, number][], over: Partial<HmiElement> = {}) => {
		const { x, y, w, h, ...course } = pipeAlong(points);
		put("pipe", x, y, w, h, { var: v, max, color, ...course, ...over });
	};
	const A = "PLC_PRG.Anlage.", C = "PLC_PRG.";

	// pipes first: the equipment covers their ends
	pipe(`${A}NachA.Out`, 14, MEDIA.feedA, [[100, 90], [100, 160]]);
	pipe(`${A}NachB.Out`, 14, MEDIA.feedB, [[250, 90], [250, 160]]);
	pipe(`${A}QA`, 8, MEDIA.feedA, [[100, 310], [100, 460], [320, 460]]);
	pipe(`${A}QA`, 8, MEDIA.feedA, [[320, 460], [490, 460], [490, 120], [540, 120]]);
	pipe(`${A}QA`, 8, MEDIA.feedA, [[540, 120], [570, 120], [570, 170]]);
	pipe(`${A}QB`, 8, MEDIA.feedB, [[250, 310], [250, 370], [320, 370]]);
	pipe(`${A}QB`, 8, MEDIA.feedB, [[320, 370], [460, 370], [460, 90], [500, 90]]);
	pipe(`${A}QB`, 8, MEDIA.feedB, [[500, 90], [650, 90], [650, 170]]);
	pipe(`${A}V103.Pos`, 100, MEDIA.steam, [[800, 310], [680, 310]]);
	pipe(`${A}QZulauf`, 10, MEDIA.mix, [[610, 380], [610, 460], [740, 460]]);
	pipe(`${A}QZulauf`, 10, MEDIA.mix, [[740, 460], [890, 460], [890, 290], [940, 290]]);
	pipe(`${A}QDampf`, 5, MEDIA.vapour, [[980, 150], [980, 90], [1100, 90]]);
	pipe(`${A}QDampf`, 5, MEDIA.product, [[1140, 90], [1360, 90], [1360, 150]]);
	pipe(`${C}Ruecklauf`, 1, MEDIA.product, [[1210, 90], [1210, 230], [1020, 230]]);
	pipe(`${C}Kuehlwasser`, 1, MEDIA.water, [[1120, 170], [1120, 110]]);
	pipe(`${A}QSumpf`, 10, MEDIA.residue, [[1120, 510], [1310, 510]]);
	pipe(`${A}QDampf`, 5, MEDIA.residue, [[980, 400], [980, 510], [1120, 510], [1120, 400]]);
	pipe(`${A}QDampf`, 5, MEDIA.vapour, [[1120, 360], [1120, 320], [1020, 320]]);
	pipe(`${A}V105.Pos`, 100, MEDIA.steam, [[1240, 380], [1140, 380]]);
	pipe(`${A}AbB103.Out`, 12, MEDIA.product, [[1360, 270], [1360, 310], [1260, 310]]);
	pipe(`${A}AbB104.Out`, 12, MEDIA.residue, [[1360, 520], [1360, 560], [1250, 560]]);

	// boundaries
	put("port", 45, 62, 110, 34, { text: "Edukt A", dir: "down", color: MEDIA.feedA });
	put("port", 195, 62, 110, 34, { text: "Edukt B", dir: "down", color: MEDIA.feedB });
	put("port", 790, 295, 85, 30, { text: "Dampf", dir: "left", color: MEDIA.steam });
	put("port", 1210, 365, 85, 30, { text: "Dampf", dir: "left", color: MEDIA.steam });
	put("port", 1065, 162, 110, 38, { text: "Kühlwasser", dir: "up", color: MEDIA.water });
	put("port", 1155, 295, 110, 30, { text: "Destillat", dir: "left", color: MEDIA.product });
	put("port", 1145, 545, 110, 30, { text: "Rückstand", dir: "left", color: MEDIA.residue });

	// equipment
	put("vessel", 45, 150, 110, 170, { label: "B101", var: `${A}StandB101`, color: MEDIA.feedA });
	put("vessel", 195, 150, 110, 170, { label: "B102", var: `${A}StandB102`, color: MEDIA.feedB });
	put("valve", 80, 105, 40, 40, { label: "V111", var: `${C}FuellenA`, vertical: true });
	put("valve", 230, 105, 40, 40, { label: "V112", var: `${C}FuellenB`, vertical: true });
	put("pump", 315, 435, 50, 50, { label: "P101", var: `${C}PumpeA` });
	put("pump", 315, 345, 50, 50, { label: "P102", var: `${C}PumpeB` });
	put("valve", 400, 440, 40, 40, { label: "V101", var: `${A}V101.Pos`, variant: "control" });
	put("valve", 400, 350, 40, 40, { label: "V102", var: `${A}V102.Pos`, variant: "control" });
	put("reactor", 530, 130, 160, 270, { label: "R101", var: `${A}StandR101`, color: MEDIA.mix, runVar: `${C}Ruehrwerk`, heatVar: `${C}Heizen`, warn: 75, alarm: 85 });
	put("valve", 725, 290, 40, 40, { label: "V103", var: `${A}V103.Pos`, variant: "control" });
	put("pump", 715, 435, 50, 50, { label: "P103", var: `${C}DrehzahlP103`, faultVar: `${C}PumpeGestoert`, labelAt: "top" });
	put("column", 930, 130, 100, 345, { label: "K101", var: `${A}StandK101`, runVar: `${C}Ruecklauf`, color: MEDIA.residue });
	put("exchanger", 1088, 58, 64, 64, { label: "W101", var: `${C}Kuehlwasser`, color: MEDIA.water, labelAt: "top" });
	put("exchanger", 1088, 348, 64, 64, { label: "W102", var: `${A}V105.Pos`, color: MEDIA.steam, labelAt: "left" });
	put("valve", 1090, 210, 40, 40, { label: "V104", var: `${C}Ruecklauf` });
	put("valve", 1165, 360, 40, 40, { label: "V105", var: `${A}V105.Pos`, variant: "control" });
	put("pump", 1195, 485, 50, 50, { label: "P104", var: `${C}DrehzahlP104`, labelAt: "top" });
	put("vessel", 1300, 130, 120, 150, { label: "B103", var: `${A}StandB103`, color: MEDIA.product });
	put("vessel", 1300, 370, 120, 160, { label: "B104", var: `${A}StandB104`, color: MEDIA.residue });
	put("pump", 1285, 285, 50, 50, { label: "P105", var: `${C}AbfuellenB103`, dir: "left" });
	put("pump", 1275, 535, 50, 50, { label: "P106", var: `${C}AbfuellenB104`, dir: "left" });

	// measuring points
	put("sensor", 683, 195, 165, 42, { label: "TIC 101", var: `${A}TempR`, unit: "°C", warn: 88, alarm: 92, variant: "left" });
	put("sensor", 764, 135, 165, 42, { label: "TI 201", var: `${A}TempKopf`, unit: "°C", variant: "right" });
	put("sensor", 1000, 510, 140, 62, { label: "TI 202", var: `${A}TempSumpf`, unit: "°C", variant: "up" });
	put("sensor", 130, 460, 165, 62, { label: "FI 101", var: `${A}QA`, unit: "m³/h", variant: "up" });
	put("sensor", 770, 460, 165, 62, { label: "FIC 103", var: `${A}QZulauf`, unit: "m³/h", variant: "up" });

	// head line
	put("label", 20, 8, 300, 42, { text: "Destillationsanlage", fontSize: 26 });
	put("sensor", 320, 10, 230, 38, { label: "Zustand", var: `${C}Zustand`, unit: "" });
	put("sensor", 760, 10, 190, 38, { label: "Destillat", var: `${C}Destillat`, unit: "m³" });

	// operating, recorder, messages
	put("panel", 20, 612, 440, 206, { text: "Bedienung" });
	put("switch", 40, 650, 150, 62, { label: "Anlage", var: "AnlageEin" });
	put("switch", 40, 735, 150, 62, { label: "Störung P103 üben", var: "StoerungP103", color: "#dc2626" });
	put("knob", 205, 650, 115, 155, { label: "Temperatur R101", var: "SollTemp", min: 60, max: 100, step: 1, unit: "°C", color: MEDIA.steam });
	put("knob", 330, 650, 115, 155, { label: "Zulauf K101", var: "SollDurchfluss", min: 1, max: 10, step: 0.5, unit: "m³/h", decimals: 1, color: MEDIA.mix });
	put("trend", 472, 612, 560, 206, { label: "", min: 0, max: 100, span: 120, unit: "", decimals: 1, pens: [
		{ var: `${A}TempR`, color: PEN_COLORS[0], label: "R101 °C" }, { var: `${A}StandR101`, color: MEDIA.mix, label: "R101 %" },
		{ var: `${A}TempKopf`, color: PEN_COLORS[1], label: "K101 Kopf °C" }, { var: `${A}StandB103`, color: MEDIA.product, label: "B103 %" }] });
	put("panel", 1044, 612, 376, 206, { text: "Meldungen" });
	const alarm = (i: number, text: string, v: string, prio: number, ackVar = "") => put("alarm", 1058, 648 + i * 41, 348, 36, { text, var: `${C}${v}`, prio, ackVar });
	alarm(0, "Pumpe P103 gestört", "PumpeGestoert", 4, "Quittieren");
	alarm(1, "Übertemperatur Reaktor R101", "UeberTemp", 3);
	alarm(2, "Füllstand R101 hoch", "StandHoch", 4);
	alarm(3, "Vorlage wird nachgefüllt", "Nachfuellung", 6);
	return p;
}

export function distillationProject(): Project {
	const st = (id: string, name: string, kind: PlcObject["kind"], decl: string, body = ""): PlcObject => ({ id, name, kind, lang: "ST", decl, body });
	return {
		format: 1,
		name: "Destillation",
		objects: [
			st("dut_zustand", "E_Zustand", "DUT", STATE_DECL), st("gvl", "GVL", "GVL", GVL_DECL),
			st("fb_anlage", "FB_Anlage", "FB", PLANT_DECL, PLANT_BODY), st("plc_prg", "PLC_PRG", "PRG", DECL, BODY),
		],
		tasks: [{ name: "MainTask", intervalCycles: 1, programs: ["PLC_PRG"] }],
		hmi: [distillationPage()],
	};
}
