// Shared helpers of the device simulators (FU-20, IO-Link sensor, WT-40): the pieces their configuration
// software has in common - markup from strings, German number format, toast, file download and the canvas
// trend basics. The look is devsim.css.

/** the first element of an HTML string */
export const h = (html: string): HTMLElement => {
	const t = document.createElement("template");
	t.innerHTML = html.trim();
	return t.content.firstElementChild as HTMLElement;
};

export const esc = (s: unknown): string => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" })[c]!);

/** a number with exactly `d` decimals, German format */
export const de = (v: number, d = 1): string => v.toLocaleString("de-DE", { minimumFractionDigits: d, maximumFractionDigits: d });

/** a short message at the bottom right of the simulator (.devsim .toast), gone after 3.5 s; replaces the previous one */
export function toast(root: HTMLElement, text: string, kind = "info"): void {
	root.querySelectorAll(":scope > .toast").forEach((e) => e.remove());
	const t = h(`<div class="toast ${kind}"></div>`);
	t.textContent = text;
	root.append(t);
	setTimeout(() => t.remove(), 3500);
}

export function download(name: string, text: string, type: string): void {
	const a = document.createElement("a");
	a.href = URL.createObjectURL(new Blob([text], { type }));
	a.download = name;
	a.click();
	setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

/** Sizes the canvas to its CSS box at the device pixel ratio and clears it; null while it has no size. */
export function canvas2d(cv: HTMLCanvasElement | null | undefined): { g: CanvasRenderingContext2D; W: number; H: number } | null {
	if (!cv) return null;
	const W = cv.clientWidth, H = cv.clientHeight;
	const g = cv.getContext("2d");
	if (!W || !H || !g) return null;
	const dpr = window.devicePixelRatio || 1;
	if (cv.width !== Math.round(W * dpr) || cv.height !== Math.round(H * dpr)) {
		cv.width = Math.round(W * dpr);
		cv.height = Math.round(H * dpr);
	}
	g.setTransform(dpr, 0, 0, dpr, 0, 0);
	g.clearRect(0, 0, W, H);
	return { g, W, H };
}

/** strokes the polyline through n points */
export function polyline(g: CanvasRenderingContext2D, n: number, x: (i: number) => number, y: (i: number) => number, color: string, width = 1, dash: number[] = []): void {
	g.strokeStyle = color;
	g.lineWidth = width;
	g.setLineDash(dash);
	g.beginPath();
	for (let i = 0; i < n; i++) (i ? g.lineTo(x(i), y(i)) : g.moveTo(x(i), y(i)));
	g.stroke();
	g.setLineDash([]);
}

/** horizontal grid lines at the values, labelled at the left */
export function hGrid(g: CanvasRenderingContext2D, values: number[], y: (v: number) => number, x0: number, x1: number, label: (v: number) => string): void {
	g.lineWidth = 1;
	g.strokeStyle = "#e3e7eb";
	g.fillStyle = "#66717c";
	for (const v of values) {
		g.beginPath();
		g.moveTo(x0, y(v));
		g.lineTo(x1, y(v));
		g.stroke();
		g.fillText(label(v), 4, y(v) + 4);
	}
}
