// The process data over time (30 s at the poll rate): receive level with switching point and hysteresis, below
// it Q1 and QL2.
import type { IolState } from "./iol-device.ts";

interface Sample {
	level: number;
	sp: number;
	h: number;
	q1: boolean;
	ql2: boolean;
}

export class Trend {
	private buf: Sample[] = [];
	frozen = false;

	constructor(private readonly n: number) {}

	add(s: IolState): void {
		if (this.frozen || !s.pdValid) return;
		this.buf.push({ level: s.level, sp: s.p.sp1, h: s.p.hyst1 || Math.round(s.p.sp1 * 0.1), q1: s.q1, ql2: s.ql2 });
		if (this.buf.length > this.n) this.buf.shift();
	}

	draw(cv: HTMLCanvasElement | null | undefined): void {
		if (!cv) return;
		const dpr = window.devicePixelRatio || 1;
		const W = cv.clientWidth, H = cv.clientHeight;
		if (!W || !H) return;
		if (cv.width !== Math.round(W * dpr)) {
			cv.width = Math.round(W * dpr);
			cv.height = Math.round(H * dpr);
		}
		const g = cv.getContext("2d");
		if (!g) return;
		g.setTransform(dpr, 0, 0, dpr, 0, 0);
		g.clearRect(0, 0, W, H);
		const top = 10, ah = H - 70, left = 46, right = W - 8;
		const y = (v: number) => top + ah - (v / 16383) * ah;
		const x = (i: number) => left + (i / (this.n - 1)) * (right - left);
		g.font = "11px Segoe UI, Arial";
		g.fillStyle = "#66717c";
		g.strokeStyle = "#eef1f4";
		for (const v of [0, 4000, 8000, 12000, 16000]) {
			g.beginPath();
			g.moveTo(left, y(v));
			g.lineTo(right, y(v));
			g.stroke();
			g.fillText(String(v), 4, y(v) + 4);
		}
		const b = this.buf, off = this.n - b.length;
		const line = (f: (s: Sample) => number, color: string, dash: number[] = []) => {
			g.strokeStyle = color;
			g.setLineDash(dash);
			g.beginPath();
			b.forEach((s, i) => (i ? g.lineTo(x(i + off), y(f(s))) : g.moveTo(x(i + off), y(f(s)))));
			g.stroke();
			g.setLineDash([]);
		};
		line((s) => s.level, "#4a5560");
		line((s) => s.sp, "#d8343b");
		line((s) => Math.max(0, s.sp - s.h), "#d8343b", [4, 4]);
		const dig = (f: (s: Sample) => boolean, row: number, color: string, label: string) => {
			const y0 = H - 50 + row * 22;
			g.fillStyle = "#33404c";
			g.fillText(label, 4, y0 + 12);
			g.fillStyle = color;
			b.forEach((s, i) => {
				if (f(s)) g.fillRect(x(i + off), y0, (right - left) / this.n + 0.5, 14);
			});
			g.strokeStyle = "#dde3e8";
			g.strokeRect(left, y0, right - left, 14);
		};
		dig((s) => s.q1, 0, "#e5a50a", "Q1");
		dig((s) => s.ql2, 1, "#1f6feb", "QL2");
	}
}
