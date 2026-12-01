// The candidates of the type column of the declaration table, grouped: elementary data types, the project's
// own types and function blocks, the standard library (IEC 61131-3), and every further library (FCU, VDI 3814,
// simulation). A library in a namespace is offered by its qualified name and, after "VDI3814.", by its blocks.
import { ELEM, type ElemName } from "../compiler/types.ts";
import type { BoxDef } from "./fbd.ts";
import type { Completion, CompletionContext } from "./st-editor.ts";

export const TYPE_GROUPS = {
	elementary: "Elementare Datentypen",
	project: "Projekt",
	standard: "Standardbibliothek (IEC 61131-3)",
} as const;

const ELEM_DETAIL: Record<string, string> = {
	bool: "TRUE/FALSE", int: "Ganzzahl mit Vorzeichen", uint: "Ganzzahl ohne Vorzeichen", bit: "Bitfolge", real: "Gleitkommazahl", time: "Zeitdauer",
};

/** The group of a library block: its namespace ("Bibliothek VDI3814"), else its palette group ("FCU-Bibliothek"). */
export function libraryGroup(b: BoxDef): string {
	const dot = b.type.indexOf(".");
	return dot > 0 ? `Bibliothek ${b.type.slice(0, dot)}` : b.group;
}

export interface TypeSources {
	/** The project's data types (DUT objects). */
	duts: readonly string[];
	/** The standard library's function blocks. */
	standardFbs: readonly string[];
	/** The further blocks: the project's FBs (group "Projekt") and the libraries' (boxesFor). */
	boxes: readonly BoxDef[];
}

export function typeCompletions(src: TypeSources, ctx: CompletionContext): Completion[] {
	const fbs = src.boxes.filter((b) => b.kind === "fb");
	if (ctx.object !== null) {
		// after a namespace: its blocks (the part after the dot)
		const ns = `${ctx.object}.`.toUpperCase();
		return fbs.filter((b) => b.type.toUpperCase().startsWith(ns))
			.map((b) => ({ label: b.type.slice(ns.length), detail: b.title, kind: "fb" as const, group: libraryGroup(b) }));
	}
	const out: Completion[] = [];
	for (const t of Object.keys(ELEM) as ElemName[]) {
		out.push({ label: t, detail: `${ELEM_DETAIL[ELEM[t].category] ?? "Datentyp"}, ${ELEM[t].size * 8} Bit`, kind: "type", group: TYPE_GROUPS.elementary });
	}
	out.push({ label: "STRING", detail: "Zeichenkette, STRING[n]", kind: "type", group: TYPE_GROUPS.elementary });
	out.push({ label: "WSTRING", detail: "Zeichenkette (Unicode)", kind: "type", group: TYPE_GROUPS.elementary });
	out.push({ label: "ARRAY", detail: "ARRAY[1..n] OF Typ", kind: "keyword", group: TYPE_GROUPS.elementary });
	for (const d of src.duts) out.push({ label: d, detail: "Datentyp des Projekts", kind: "type", group: TYPE_GROUPS.project });
	for (const b of fbs.filter((x) => x.group === "Projekt")) out.push({ label: b.type, detail: b.title, kind: "fb", group: TYPE_GROUPS.project });
	for (const n of src.standardFbs) out.push({ label: n, detail: "Funktionsbaustein", kind: "fb", group: TYPE_GROUPS.standard });
	for (const b of fbs.filter((x) => x.group !== "Projekt")) out.push({ label: b.type, detail: b.title, kind: "fb", group: libraryGroup(b) });
	const seen = new Set<string>();
	return out.filter((c) => !seen.has(c.label.toUpperCase()) && seen.add(c.label.toUpperCase()));
}
