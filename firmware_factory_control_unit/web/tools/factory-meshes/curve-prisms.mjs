// Factory parts as extruded outlines (mode "curves" of extract-factory-data.mjs).
//
// Most factory parts are milled or printed plates and profiles: nearly all of their faces run parallel to one
// axis. Such a body is cut across that axis into slabs (a new slab wherever a large face perpendicular to the
// axis sits, i.e. where the cross-section changes); each slab's cross-section becomes closed outlines of
// straight lines and cubic Bezier segments, extruded by the slab's thickness. At run time makeCurvePrisms()
// (core/3d/primitives.ts) turns the curves back into polygons and triangulates the caps with earcut.
//
// Data per prism (mm, Fusion frame before toView): { a: axis 0|1|2, o: origin, d: thickness, p: paths }.
// The outline's u runs along axis (a+1)%3, v along (a+2)%3, both relative to o. A path is a list of segments:
// [u, v] = straight line to that point, [c1u, c1v, c2u, c2v, u, v] = cubic Bezier to (u, v); it starts at its
// last point. First path: the outer outline (counter-clockwise), the others: its holes (clockwise).

const CAP_COS = 0.999

export function components(tri) {
  const n = tri.length / 9
  const ids = new Map()
  const vid = new Int32Array(n * 3)
  for (let i = 0; i < n * 3; i++) {
    const k = `${tri[i * 3]},${tri[i * 3 + 1]},${tri[i * 3 + 2]}`
    let id = ids.get(k)
    if (id === undefined) ids.set(k, (id = ids.size))
    vid[i] = id
  }
  const parent = Int32Array.from({ length: ids.size }, (_, i) => i)
  const find = (x) => {
    while (parent[x] !== x) x = parent[x] = parent[parent[x]]
    return x
  }
  for (let t = 0; t < n; t++) {
    parent[find(vid[t * 3])] = find(vid[t * 3 + 1])
    parent[find(vid[t * 3 + 1])] = find(vid[t * 3 + 2])
  }
  const groups = new Map()
  for (let t = 0; t < n; t++) {
    const r = find(vid[t * 3])
    let g = groups.get(r)
    if (!g) groups.set(r, (g = []))
    g.push(t)
  }
  return [...groups.values()]
    .sort((a, b) => b.length - a.length)
    .map((ts) => {
      const o = new Float32Array(ts.length * 9)
      ts.forEach((t, i) => o.set(tri.subarray(t * 9, t * 9 + 9), i * 9))
      return o
    })
}

function triNormal(tri, o) {
  const u = [tri[o + 3] - tri[o], tri[o + 4] - tri[o + 1], tri[o + 5] - tri[o + 2]]
  const w = [tri[o + 6] - tri[o], tri[o + 7] - tri[o + 1], tri[o + 8] - tri[o + 2]]
  return [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
}

/** Share of the surface (by area) that runs parallel to each axis or is perpendicular to it. */
export function prismaticShare(tri) {
  const share = [0, 0, 0]
  let total = 0
  for (let o = 0; o < tri.length; o += 9) {
    const c = triNormal(tri, o)
    const l = Math.hypot(...c)
    if (!l) continue
    total += l / 2
    for (let a = 0; a < 3; a++) {
      const f = Math.abs(c[a]) / l
      if (f < 0.02 || f > CAP_COS) share[a] += l / 2
    }
  }
  return share.map((s) => (total ? s / total : 0))
}

/** Positions along axis a where the cross-section changes: faces perpendicular to a with at least minCapArea
 *  (mm^2) in one plane, plus both ends of the body. */
function levels(tri, a, minCapArea) {
  const byLevel = new Map()
  let lo = Infinity
  let hi = -Infinity
  for (let o = 0; o < tri.length; o += 9) {
    for (let k = 0; k < 3; k++) {
      lo = Math.min(lo, tri[o + k * 3 + a])
      hi = Math.max(hi, tri[o + k * 3 + a])
    }
    const c = triNormal(tri, o)
    const l = Math.hypot(...c)
    if (l > 0 && Math.abs(c[a]) / l > CAP_COS) {
      const key = Math.round(tri[o + a] * 20) / 20
      byLevel.set(key, (byLevel.get(key) ?? 0) + l / 2)
    }
  }
  const v = [...byLevel].filter(([, area]) => area >= minCapArea).map(([k]) => k)
  v.push(lo, hi)
  v.sort((p, q) => p - q)
  const out = []
  for (const x of v) if (x >= lo && x <= hi && (!out.length || x - out[out.length - 1] > 0.05)) out.push(x)
  return out
}

/** Cross-section of the mesh at position c along axis a: closed loops of [u, v] points. */
function slice(tri, a, c) {
  const U = (a + 1) % 3
  const V = (a + 2) % 3
  const segs = []
  for (let o = 0; o < tri.length; o += 9) {
    const pts = []
    for (let k = 0; k < 3; k++) {
      const p = o + k * 3
      const q = o + ((k + 1) % 3) * 3
      const dp = tri[p + a] - c
      const dq = tri[q + a] - c
      if (dp < 0 !== dq < 0) {
        const t = dp / (dp - dq)
        pts.push([tri[p + U] + t * (tri[q + U] - tri[p + U]), tri[p + V] + t * (tri[q + V] - tri[p + V])])
      }
    }
    if (pts.length === 2) segs.push(pts)
  }
  const key = (p) => `${Math.round(p[0] * 1000)},${Math.round(p[1] * 1000)}`
  const ends = new Map()
  segs.forEach((s, i) => {
    for (const e of [0, 1]) {
      const k = key(s[e])
      if (!ends.has(k)) ends.set(k, [])
      ends.get(k).push([i, e])
    }
  })
  const used = new Uint8Array(segs.length)
  const loops = []
  for (let i = 0; i < segs.length; i++) {
    if (used[i]) continue
    used[i] = 1
    const loop = [segs[i][0], segs[i][1]]
    let cur = segs[i][1]
    for (;;) {
      const next = (ends.get(key(cur)) ?? []).find(([j]) => !used[j])
      if (!next) break
      used[next[0]] = 1
      cur = segs[next[0]][1 - next[1]]
      loop.push(cur)
    }
    loop.pop() // closed: the last point is the first one again
    loops.push(loop)
  }
  return loops
}

export const loopArea = (l) => {
  let s = 0
  for (let i = 0; i < l.length; i++) {
    const p = l[i]
    const q = l[(i + 1) % l.length]
    s += p[0] * q[1] - q[0] * p[1]
  }
  return s / 2
}

function inside(pt, l) {
  let c = false
  for (let i = 0, j = l.length - 1; i < l.length; j = i++)
    if (l[i][1] > pt[1] !== l[j][1] > pt[1] && pt[0] < ((l[j][0] - l[i][0]) * (pt[1] - l[i][1])) / (l[j][1] - l[i][1]) + l[i][0]) c = !c
  return c
}

/** Douglas-Peucker on a closed loop. */
function simplifyClosed(pts, tol) {
  if (pts.length < 4) return pts
  let far = 0
  let farD = -1
  for (let i = 0; i < pts.length; i++) {
    const d = Math.hypot(pts[i][0] - pts[0][0], pts[i][1] - pts[0][1])
    if (d > farD) {
      farD = d
      far = i
    }
  }
  const dp = (a) => {
    if (a.length < 3) return a
    const p = a[0]
    const q = a[a.length - 1]
    const L = Math.hypot(q[0] - p[0], q[1] - p[1]) || 1e-9
    let bi = -1
    let bd = -1
    for (let i = 1; i < a.length - 1; i++) {
      const d = Math.abs((q[0] - p[0]) * (p[1] - a[i][1]) - (p[0] - a[i][0]) * (q[1] - p[1])) / L
      if (d > bd) {
        bd = d
        bi = i
      }
    }
    if (bd <= tol) return [p, q]
    return [...dp(a.slice(0, bi + 1)).slice(0, -1), ...dp(a.slice(bi))]
  }
  return [...dp(pts.slice(0, far + 1)).slice(0, -1), ...dp([...pts.slice(far), pts[0]]).slice(0, -1)]
}

// --- Bezier fitting (P. J. Schneider, "An Algorithm for Automatically Fitting Digitized Curves", Graphics Gems 1990)
const sub = (a, b) => [a[0] - b[0], a[1] - b[1]]
const add = (a, b) => [a[0] + b[0], a[1] + b[1]]
const mul = (a, s) => [a[0] * s, a[1] * s]
const dot = (a, b) => a[0] * b[0] + a[1] * b[1]
const len = (a) => Math.hypot(a[0], a[1])
const unit = (a) => mul(a, 1 / (len(a) || 1))
function bezier(B, t) {
  const s = 1 - t
  return add(add(mul(B[0], s * s * s), mul(B[1], 3 * s * s * t)), add(mul(B[2], 3 * s * t * t), mul(B[3], t * t * t)))
}

/** One cubic through pts with the end tangents t0 (forward) and t1 (backward); split where it misses by > tol. */
function fitCubic(pts, t0, t1, tol, depth = 0) {
  const n = pts.length
  const chord = len(sub(pts[n - 1], pts[0]))
  if (n === 2) return [[pts[0], add(pts[0], mul(t0, chord / 3)), add(pts[1], mul(t1, chord / 3)), pts[1]]]
  let u = [0]
  for (let i = 1; i < n; i++) u.push(u[i - 1] + len(sub(pts[i], pts[i - 1])))
  u = u.map((x) => x / u[n - 1])
  const generate = (u) => {
    let c00 = 0
    let c01 = 0
    let c11 = 0
    let x0 = 0
    let x1 = 0
    for (let i = 0; i < n; i++) {
      const t = u[i]
      const s = 1 - t
      const a1 = mul(t0, 3 * s * s * t)
      const a2 = mul(t1, 3 * s * t * t)
      c00 += dot(a1, a1)
      c01 += dot(a1, a2)
      c11 += dot(a2, a2)
      const r = sub(pts[i], add(mul(pts[0], s * s * s + 3 * s * s * t), mul(pts[n - 1], 3 * s * t * t + t * t * t)))
      x0 += dot(a1, r)
      x1 += dot(a2, r)
    }
    const det = c00 * c11 - c01 * c01
    let al = det ? (x0 * c11 - x1 * c01) / det : 0
    let ar = det ? (c00 * x1 - c01 * x0) / det : 0
    if (al < 1e-3 * chord || ar < 1e-3 * chord) al = ar = chord / 3
    return [pts[0], add(pts[0], mul(t0, al)), add(pts[n - 1], mul(t1, ar)), pts[n - 1]]
  }
  const maxError = (B, u) => {
    let m = 0
    let mi = Math.floor(n / 2)
    for (let i = 1; i < n - 1; i++) {
      const d = len(sub(bezier(B, u[i]), pts[i]))
      if (d > m) {
        m = d
        mi = i
      }
    }
    return [m, mi]
  }
  let B = generate(u)
  let [err, split] = maxError(B, u)
  for (let it = 0; it < 4 && err > tol && err < tol * 8; it++) {
    // Newton step on each parameter
    u = u.map((t, i) => {
      const s = 1 - t
      const d1 = add(add(mul(sub(B[1], B[0]), 3 * s * s), mul(sub(B[2], B[1]), 6 * s * t)), mul(sub(B[3], B[2]), 3 * t * t))
      const d2 = add(mul(add(sub(B[2], mul(B[1], 2)), B[0]), 6 * s), mul(add(sub(B[3], mul(B[2], 2)), B[1]), 6 * t))
      const q = sub(bezier(B, t), pts[i])
      const den = dot(d1, d1) + dot(q, d2)
      return den ? Math.min(1, Math.max(0, t - dot(q, d1) / den)) : t
    })
    B = generate(u)
    ;[err, split] = maxError(B, u)
  }
  if (err <= tol || depth > 8) return [B]
  const tc = unit(sub(pts[split - 1], pts[split + 1]))
  return [...fitCubic(pts.slice(0, split + 1), t0, tc, tol, depth + 1), ...fitCubic(pts.slice(split), mul(tc, -1), t1, tol, depth + 1)]
}

/** Closed polyline -> path of lines and cubics (see the format above), coordinates rounded to `round` mm.
 *  Corners (turn > cornerDeg, or a long edge next to a short one) stay sharp; the runs between them become
 *  cubics within tol mm. A loop without corners (a circle) is split into four runs. */
export function fitPath(pts, { cornerDeg = 40, tol = 0.15, round = 0.1 } = {}) {
  const n = pts.length
  const cornerCos = Math.cos((cornerDeg * Math.PI) / 180)
  const isCorner = pts.map((p, i) => {
    const e0 = sub(p, pts[(i - 1 + n) % n])
    const e1 = sub(pts[(i + 1) % n], p)
    const l0 = len(e0)
    const l1 = len(e1)
    return dot(e0, e1) / (l0 * l1) < cornerCos || l0 > 4 * l1 || l1 > 4 * l0
  })
  let corners = isCorner.flatMap((c, i) => (c ? [i] : []))
  if (corners.length === 0) corners = [0, 1, 2, 3].map((k) => Math.round((k * n) / 4))
  const r = (v) => +(Math.round(v / round) * round).toFixed(3)
  const path = []
  for (let k = 0; k < corners.length; k++) {
    const i0 = corners[k]
    const i1 = corners[(k + 1) % corners.length]
    const run = []
    for (let i = i0; ; i = (i + 1) % n) {
      run.push(pts[i])
      if (i === i1 && run.length > 1) break
    }
    if (run.length === 2) {
      path.push([r(run[1][0]), r(run[1][1])])
      continue
    }
    const t0 = isCorner[i0] ? unit(sub(run[1], run[0])) : unit(sub(pts[(i0 + 1) % n], pts[(i0 - 1 + n) % n]))
    const t1 = isCorner[i1] ? unit(sub(run[run.length - 2], run[run.length - 1])) : unit(sub(pts[(i1 - 1 + n) % n], pts[(i1 + 1) % n]))
    for (const B of fitCubic(run, t0, t1, tol)) {
      // a cubic whose control points lie on its chord is a straight line
      const ch = sub(B[3], B[0])
      const L = len(ch) || 1
      const off = (P) => Math.abs(ch[0] * (B[0][1] - P[1]) - (B[0][0] - P[0]) * ch[1]) / L
      if (Math.max(off(B[1]), off(B[2])) < tol) path.push([r(B[3][0]), r(B[3][1])])
      else path.push([B[1], B[2], B[3]].flatMap((p) => [r(p[0]), r(p[1])]))
    }
  }
  return path
}

/**
 * One body -> curve prisms along axis a: [{ a, o, d, loops }] in the body's mm frame, loops relative to o
 * (outer first). minCapArea: smallest face area (mm^2) perpendicular to a that starts a new slab; holes smaller
 * than minHoleArea (mm^2, e.g. a perforated plate) are left out.
 */
export function bodyPrisms(tri, a, { minCapArea = 200, minHoleArea = 0, minThick = 0.3, minLoopArea = 1, simplifyTol = 0.02 } = {}) {
  const U = (a + 1) % 3
  const V = (a + 2) % 3
  const lv = levels(tri, a, minCapArea)
  const slabs = []
  for (let i = 0; i + 1 < lv.length; i++) {
    const [a0, a1] = [lv[i], lv[i + 1]]
    if (a1 - a0 < minThick) continue
    // Features across the axis (cross holes) end inside a slab: of three cuts the one with the most material
    let best = null
    for (const f of [0.25, 0.5, 0.75]) {
      const loops = slice(tri, a, a0 + f * (a1 - a0)).filter((l) => l.length >= 3 && Math.abs(loopArea(l)) >= minLoopArea)
      const area = loops.reduce((s, l) => s + Math.abs(loopArea(l)), 0)
      const depth = loops.map((l, k) => loops.filter((m, j) => j !== k && Math.abs(loopArea(m)) > Math.abs(loopArea(l)) && inside(l[0], m)).length)
      const net = loops.reduce((s, l, k) => s + (depth[k] % 2 ? -1 : 1) * Math.abs(loopArea(l)), 0)
      if (!best || net > best.net + 0.5) best = { loops, depth, net, area }
    }
    const { loops, depth } = best
    const regions = []
    loops.forEach((l, k) => {
      if (depth[k] % 2) return
      const outer = simplifyClosed(loopArea(l) < 0 ? [...l].reverse() : l, simplifyTol)
      const holes = loops
        .filter((m, j) => depth[j] === depth[k] + 1 && inside(m[0], l) && Math.abs(loopArea(m)) >= minHoleArea)
        .map((m) => simplifyClosed(loopArea(m) > 0 ? [...m].reverse() : m, simplifyTol))
      regions.push({ outer, holes })
    })
    const sig = regions
      .map((g) => `${Math.round(loopArea(g.outer))}/${g.holes.length}/${Math.round(g.outer[0][0])}/${Math.round(g.outer[0][1])}`)
      .sort()
      .join('|')
    const last = slabs[slabs.length - 1]
    if (last && last.sig === sig && Math.abs(last.a1 - a0) < 0.06) last.a1 = a1
    else slabs.push({ a0, a1, sig, regions })
  }
  const prisms = []
  for (const s of slabs)
    for (const g of s.regions) {
      const mu = Math.round(Math.min(...g.outer.map((p) => p[0])) * 10) / 10
      const mv = Math.round(Math.min(...g.outer.map((p) => p[1])) * 10) / 10
      const o = [0, 0, 0]
      o[a] = s.a0
      o[U] = mu
      o[V] = mv
      prisms.push({ a, o, d: s.a1 - s.a0, loops: [g.outer, ...g.holes].map((l) => l.map((p) => [p[0] - mu, p[1] - mv])) })
    }
  return prisms
}
