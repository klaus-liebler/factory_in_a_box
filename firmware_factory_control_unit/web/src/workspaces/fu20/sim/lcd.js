// Zeichnet die Anzeige des Bedienfelds (7-Segment, 5 Stellen, Symbole) auf ein Canvas.
// Eigene Gestaltung, keine Herstellergrafik.

// Segmente: a b c d e f g
const SEG = {
  ' ': '', '0': 'abcdef', '1': 'bc', '2': 'abdeg', '3': 'abcdg', '4': 'bcfg', '5': 'acdfg', '6': 'acdefg', '7': 'abc', '8': 'abcdefg', '9': 'abcdfg',
  A: 'abcefg', b: 'cdefg', C: 'adef', c: 'deg', d: 'bcdeg', E: 'adefg', F: 'aefg', G: 'acdef', H: 'bcefg', h: 'cefg', I: 'ef', i: 'c', J: 'bcde',
  L: 'def', n: 'ceg', N: 'abcef', o: 'cdeg', O: 'abcdef', P: 'abefg', r: 'eg', R: 'eg', S: 'acdfg', t: 'defg', U: 'bcdef', u: 'cde', y: 'bcdfg', '-': 'g', _: 'd',
};

export function parseText(text) {
  // "12.34" -> [{ch:'1'},{ch:'2',dp:true},...]
  const out = [];
  for (const ch of String(text)) {
    if (ch === '.' && out.length) { out[out.length - 1].dp = true; continue; }
    out.push({ ch, dp: false });
  }
  while (out.length < 5) out.unshift({ ch: ' ', dp: false });
  return out.slice(-5);
}

export function drawLcd(ctx, W, H, disp, { backlight = true } = {}) {
  ctx.save();
  // Hintergrund
  const g = ctx.createLinearGradient(0, 0, 0, H);
  g.addColorStop(0, backlight ? '#c9d7c2' : '#8f9a8b');
  g.addColorStop(1, backlight ? '#b4c4ad' : '#7f8a7b');
  ctx.fillStyle = g;
  ctx.fillRect(0, 0, W, H);
  const on = '#1d2a22';
  const off = 'rgba(29,42,34,0.045)';

  // Symbole oben
  const icons = disp.icons || {};
  ctx.font = `bold ${H * 0.12}px "Segoe UI", Arial, sans-serif`;
  ctx.textBaseline = 'top';
  const iconRow = [
    ['hand', '✋ HAND'], ['run', '⟳ RUN'], ['rev', '◀ REV'], ['warn', '⚠'], ['setup', 'SETUP'], ['pc', 'PC'], ['sp', 'SOLL'],
  ];
  let x = W * 0.04;
  for (const [k, label] of iconRow) {
    ctx.fillStyle = icons[k] ? on : off;
    ctx.fillText(label, x, H * 0.06);
    x += ctx.measureText(label).width + W * 0.035;
  }

  // Ziffern
  const cells = parseText(disp.text ?? '');
  const digitH = H * 0.56, digitW = digitH * 0.5, gap = digitW * 0.34;
  const totalW = 5 * digitW + 4 * gap;
  const x0 = W * 0.06, y0 = H * 0.3;
  const th = digitH * 0.11;
  cells.forEach((c, i) => {
    const dx = x0 + i * (digitW + gap);
    const segs = SEG[c.ch] ?? SEG[c.ch?.toUpperCase?.()] ?? '';
    let lit = true;
    if (disp.dim === true) lit = false;
    if (disp.dim === 'cursor' && i === disp.cursor) lit = false;
    drawDigit(ctx, dx, y0, digitW, digitH, th, segs, lit ? on : off, off);
    // Dezimalpunkt
    ctx.fillStyle = c.dp && (lit || disp.dim === 'cursor') ? on : off;
    ctx.beginPath();
    ctx.arc(dx + digitW + gap * 0.45, y0 + digitH - th * 0.5, th * 0.6, 0, Math.PI * 2);
    ctx.fill();
    if (disp.cursor === i) {
      ctx.fillStyle = on; ctx.fillRect(dx, y0 + digitH + th * 0.9, digitW, th * 0.5);
    }
  });

  // Einheit
  const ux = x0 + totalW + W * 0.03;
  ctx.font = `bold ${H * 0.15}px "Segoe UI", Arial, sans-serif`;
  const units = ['Hz', 'A', 'V', 'rpm', 's', '%', 'kW'];
  units.forEach((u, k) => {
    const col = k < 4 ? 0 : 1;
    const row = k < 4 ? k : k - 4;
    ctx.fillStyle = disp.unit === u ? on : off;
    ctx.fillText(u, ux + col * W * 0.085, H * 0.27 + row * H * 0.17);
  });
  ctx.font = `bold ${H * 0.1}px "Segoe UI", Arial, sans-serif`;
  ctx.fillStyle = icons.dc ? on : off;
  ctx.fillText('DC', ux + W * 0.085, H * 0.27 + 3 * H * 0.17);
  ctx.restore();
}

function drawDigit(ctx, x, y, w, h, t, segs, on, off) {
  const hh = h / 2;
  const sk = w * 0.12; // Schrägstellung
  const P = (px, py) => [x + px + sk * (1 - py / h), y + py];
  const seg = (name, pts) => {
    ctx.fillStyle = segs.includes(name) ? on : off;
    ctx.beginPath();
    pts.forEach(([px, py], i) => { const [X, Y] = P(px, py); i ? ctx.lineTo(X, Y) : ctx.moveTo(X, Y); });
    ctx.closePath();
    ctx.fill();
  };
  const g = t * 0.25;
  const horiz = (yy) => [[t * 0.5 + g, yy], [t + g, yy - t / 2], [w - t - g, yy - t / 2], [w - t * 0.5 - g, yy], [w - t - g, yy + t / 2], [t + g, yy + t / 2]];
  const vert = (xx, y1, y2) => [[xx, y1 + g], [xx + t / 2, y1 + t / 2 + g], [xx + t / 2, y2 - t / 2 - g], [xx, y2 - g], [xx - t / 2, y2 - t / 2 - g], [xx - t / 2, y1 + t / 2 + g]];
  seg('a', horiz(t / 2));
  seg('g', horiz(hh));
  seg('d', horiz(h - t / 2));
  seg('f', vert(t / 2, t / 2, hh));
  seg('e', vert(t / 2, hh, h - t / 2));
  seg('b', vert(w - t / 2, t / 2, hh));
  seg('c', vert(w - t / 2, hh, h - t / 2));
}
