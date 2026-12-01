// A one-line ST field with the ST editor's code completion: SFC actions and transition conditions, FBD input and
// output variables. While typing an identifier (or Ctrl+Space, or after "a.") a list offers local, global and I/O
// variables, blocks, functions and fields - the same candidates as in plc-st-editor (the IDE's completionsFor).
// Up/Down choose, Enter/Tab insert, Escape closes. The value is reported as "value-change" (Enter without a list,
// or leaving the field) - not "change": the inner <input>'s native change would bubble to the same listener.
import { LitElement, html, nothing, type PropertyValues } from "lit";
import { customElement, property, query, state } from "lit/decorators.js";
import { completionContext, KIND_ICON, type Completion, type CompletionContext } from "./st-editor.ts";

@customElement("plc-st-input")
export class StInput extends LitElement {
	@property({ type: String }) value = "";
	@property({ type: String }) placeholder = "";
	@property({ type: String }) label = "";
	/** Minimum width in characters (the field grows with its text). */
	@property({ type: Number }) minChars = 6;
	/** Open the list (everything) as soon as the field gets the focus - a field one picks from (the data type). */
	@property({ type: Boolean }) openOnFocus = false;
	/** A class for the inner <input> (the styles of the place it replaces). */
	@property({ type: String }) inputClass = "";
	@property({ attribute: false }) completions: ((ctx: CompletionContext) => Completion[]) | null = null;
	@state() private popup: { items: Completion[]; index: number; x: number; y: number; above: boolean; prefix: string } | null = null;
	@state() private text = "";
	@query("input") private input!: HTMLInputElement;
	/** The value last reported (no report without a change). */
	private reported = "";

	protected createRenderRoot() {
		return this;
	}

	protected willUpdate(changed: PropertyValues): void {
		if (changed.has("value")) {
			this.text = this.value;
			this.reported = this.value;
		}
	}

	private commit(): void {
		this.popup = null;
		const v = this.input.value;
		if (v === this.reported) return;
		this.reported = v;
		this.dispatchEvent(new CustomEvent("value-change", { detail: v }));
	}

	/** Opens (or updates) the list for the caret; `explicit`: Ctrl+Space (also an empty prefix). `all`: every
	 *  candidate, whatever the field holds (the focus of an openOnFocus field: its text selected, a choice
	 *  replaces it). */
	complete(explicit: boolean, all = false): void {
		const el = this.input;
		if (!this.completions || !el || el.selectionStart === null || (!all && el.selectionStart !== el.selectionEnd)) {
			this.popup = null;
			return;
		}
		const pos = all ? 0 : el.selectionStart;
		const ctx: CompletionContext | null = all ? { prefix: "", object: null } : completionContext(el.value, pos);
		if (!ctx || (!explicit && ctx.prefix === "" && ctx.object === null)) {
			this.popup = null;
			return;
		}
		const up = ctx.prefix.toUpperCase();
		const candidates = this.completions(ctx);
		// grouped: the groups in the provider's order, alphabetical within (a header per group, see render)
		const groupOrder = new Map<string, number>();
		for (const c of candidates) if (c.group !== undefined && !groupOrder.has(c.group)) groupOrder.set(c.group, groupOrder.size);
		const rank = (c: Completion) => (c.group === undefined ? -1 : groupOrder.get(c.group)!);
		const items = candidates.filter((c) => c.label.toUpperCase().startsWith(up) && c.label.toUpperCase() !== up)
			.sort((a, b) => rank(a) - rank(b) || a.label.localeCompare(b.label)).slice(0, groupOrder.size ? 400 : 60);
		if (!items.length) {
			this.popup = null;
			return;
		}
		// below the field, at the identifier's start (fixed: the editor's scroll area would clip the list)
		const r = el.getBoundingClientRect();
		const cs = getComputedStyle(el);
		const measure = document.createElement("canvas").getContext?.("2d");
		const charWidth = measure ? ((measure.font = `${cs.fontSize} ${cs.fontFamily}`), measure.measureText("0").width) : 7;
		const x = r.left + (parseFloat(cs.paddingLeft) || 0) + (pos - ctx.prefix.length) * charWidth - el.scrollLeft;
		const above = r.bottom + 230 > window.innerHeight;
		this.popup = { items, index: 0, x, y: above ? r.top - 2 : r.bottom + 2, above, prefix: ctx.prefix };
	}

	private accept(c: Completion): void {
		const el = this.input;
		const start = el.selectionStart ?? el.value.length;
		const end = el.selectionEnd ?? start;  // a selection (the whole text after the focus) is replaced
		el.setRangeText(c.label, start - (this.popup?.prefix.length ?? 0), end, "end");
		this.text = el.value;
		this.popup = null;
		el.focus();
	}

	private onKey(e: KeyboardEvent): void {
		const p = this.popup;
		if (p) {
			if (e.key === "ArrowDown" || e.key === "ArrowUp") {
				e.preventDefault();
				const n = p.items.length;
				this.popup = { ...p, index: (p.index + (e.key === "ArrowDown" ? 1 : n - 1)) % n };
				return;
			}
			if (e.key === "Enter" || e.key === "Tab") {
				e.preventDefault();
				this.accept(p.items[p.index]);
				return;
			}
			if (e.key === "Escape") {
				e.preventDefault();
				e.stopPropagation();
				this.popup = null;
				return;
			}
		}
		if (e.key === " " && e.ctrlKey) {
			e.preventDefault();
			this.complete(true);
		} else if (e.key === "Enter") {
			e.preventDefault();
			this.commit();
		}
	}

	protected updated(): void {
		// the chosen entry stays visible in a long list (arrow keys)
		this.querySelector(".ste-complete li.on")?.scrollIntoView?.({ block: "nearest" });
	}

	render() {
		const p = this.popup;
		return html`<input class="sti-input ${this.inputClass}" spellcheck="false" autocomplete="off" .value=${this.text} placeholder=${this.placeholder}
				title=${this.label} aria-label=${this.label} size=${Math.max(this.minChars, this.text.length + 1)}
				@input=${(e: Event) => {
					this.text = (e.target as HTMLInputElement).value;
					this.complete(false);
				}}
				@keydown=${(e: KeyboardEvent) => this.onKey(e)}
				@focus=${(e: FocusEvent) => {
					if (!this.openOnFocus) return;
					(e.target as HTMLInputElement).select();  // typing replaces, the list shows everything
					this.complete(true, true);
				}}
				@change=${(e: Event) => e.stopPropagation()}
				@blur=${() => this.commit()} />${p ? html`<ul class="ste-complete" role="listbox"
				style="left:${p.x}px; ${p.above ? `bottom:${window.innerHeight - p.y}px` : `top:${p.y}px`}">
				${p.items.map((c, i) => html`${c.group !== undefined && c.group !== p.items[i - 1]?.group ? html`<li class="ste-group" role="presentation">${c.group}</li>` : nothing}<li role="option" class=${i === p.index ? "on" : ""} aria-selected=${i === p.index}
					@mousedown=${(e: Event) => {
						e.preventDefault();  // the field keeps the focus (no blur, no commit)
						this.accept(c);
					}}><span class="ste-ck ste-ck-${c.kind}">${KIND_ICON[c.kind]}</span><span class="ste-cl">${c.label}</span><span class="ste-cd">${c.detail}</span></li>`)}
			</ul>` : nothing}`;
	}
}
