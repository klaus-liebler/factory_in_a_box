// One-off offline tool (derived from ../roarm-meshes/extract-robot-data.mjs): reads the Fusion 360 STL exports
// of the "Factory in a box" listed in factory-scene.json, moves them into the 3D view's robot frame, reduces
// them to a small triangle budget and writes src/workspaces/roarm/3d/factory-data.ts - plain data, no STL
// parsing at run time.
//
// Run with:  node tools/factory-meshes/extract-factory-data.mjs     (in web/)
// meshoptimizer is not a dependency of the web workspace (only this offline tool needs it). Either install it
// next to the repo, or point MESHOPTIMIZER at its index.js:
//   $env:MESHOPTIMIZER = "C:\somewhere\node_modules\meshoptimizer\index.js"
//
// Coordinate frames
// - Fusion: mm, Z up, assembly origin. robotBase.posMm is the seat of the lowest servo (where the RoArm's
//   turntable ring sits), robotBase.yawDeg the direction of base joint 0 deg about Fusion Z (0 = Fusion +X).
// - 3D view (roarm-3d-view.ts): m, Z up, origin = base_link of CHAIN in robot-data.ts. That file zeroes the
//   URDF world_to_base_link offset (70.1 mm, Waveshare's pedestal, not present on this hardware), so the
//   robot stands directly on z = 0; the lowest point of the rendered robot is link1's turntable ring at
//   ROBOT_SEAT_Z_M (= min z of link1's mesh, checked below against robot-data.ts).
// - Transformation: p_view = Rz(-yaw) * (p_fusion - base) * 0.001 + [0, 0, ROBOT_SEAT_Z_M]
//   => the servo seat measured in Fusion lands exactly under the turntable ring: neither stuck in the
//   plate nor floating.

import { readFileSync, writeFileSync } from 'node:fs'
import { fileURLToPath, pathToFileURL } from 'node:url'
import { dirname, join } from 'node:path'

const __dirname = dirname(fileURLToPath(import.meta.url))
const SCENE_FILE = join(__dirname, 'factory-scene.json')
const ROBOT_DATA_FILE = join(__dirname, '../../src/workspaces/roarm/3d/robot-data.ts')
const OUT_FILE = join(__dirname, '../../src/workspaces/roarm/3d/factory-data.ts')

const { MeshoptSimplifier } = await import(
  process.env.MESHOPTIMIZER ? pathToFileURL(process.env.MESHOPTIMIZER).href : 'meshoptimizer'
)
await MeshoptSimplifier.ready

const scene = JSON.parse(readFileSync(SCENE_FILE, 'utf8'))

// --- robot seat height (lowest point of the rendered robot) ---------------------------------------------
async function link1MinZ() {
  // robot-data.ts builds the link meshes from primitives at load time: import it (Node strips the types)
  const { MESHES } = await import(pathToFileURL(ROBOT_DATA_FILE).href)
  const p = MESHES.link1.positions
  let minZ = Infinity
  for (let i = 2; i < p.length; i += 3) minZ = Math.min(minZ, p[i])
  return minZ
}
// link1 hangs off base_link with origin [0,0,0] and rotates only about Z, so its mesh's min z is the robot's
// lowest point in every pose.
const ROBOT_SEAT_Z_M = Math.round((await link1MinZ()) * 1e6) / 1e6 // Float32 positions: keep it to the micrometre

// --- transformation ----------------------------------------------------------------------------------------
const base = scene.robotBase.posMm
const yawDeg = scene.robotBase.yawDeg
if (yawDeg % 90 !== 0) throw new Error(`robotBase.yawDeg must be a multiple of 90 (frame boxes stay axis-aligned), got ${yawDeg}`)
const yaw = (yawDeg * Math.PI) / 180
const cosY = Math.round(Math.cos(yaw))
const sinY = Math.round(Math.sin(yaw))

function toView(x, y, z) {
  const dx = x - base[0]
  const dy = y - base[1]
  // Rz(-yaw)
  return [(cosY * dx + sinY * dy) * 0.001, (-sinY * dx + cosY * dy) * 0.001, (z - base[2]) * 0.001 + ROBOT_SEAT_Z_M]
}

// --- binary STL --------------------------------------------------------------------------------------------
function readStl(file) {
  const buf = readFileSync(join(__dirname, file))
  const n = buf.readUInt32LE(80)
  if (84 + n * 50 !== buf.length) throw new Error(`${file}: not a binary STL`)
  const tri = new Float32Array(n * 9)
  for (let i = 0; i < n; i++) for (let k = 0; k < 9; k++) tri[i * 9 + k] = buf.readFloatLE(84 + i * 50 + 12 + k * 4)
  return tri
}

function weld(tri) {
  const remap = new Map()
  const positions = []
  const indices = new Uint32Array(tri.length / 3)
  for (let i = 0; i < tri.length; i += 3) {
    const key = `${tri[i]},${tri[i + 1]},${tri[i + 2]}`
    let id = remap.get(key)
    if (id === undefined) {
      id = positions.length / 3
      remap.set(key, id)
      positions.push(tri[i], tri[i + 1], tri[i + 2])
    }
    indices[i / 3] = id
  }
  return { positions: new Float32Array(positions), indices }
}

function compact(indices, positions) {
  const remap = new Map()
  const outPositions = []
  const outIndices = []
  for (const src of indices) {
    let id = remap.get(src)
    if (id === undefined) {
      id = outPositions.length / 3
      remap.set(src, id)
      outPositions.push(positions[src * 3], positions[src * 3 + 1], positions[src * 3 + 2])
    }
    outIndices.push(id)
  }
  if (outPositions.length / 3 >= 65536) throw new Error('>= 65536 vertices, Uint16Array indices would overflow')
  return { positions: outPositions, indices: outIndices }
}

// Topology-preserving simplify() first; CAD exports consist of many small closed bodies (screws, nuts) whose
// borders simplify() must keep, so if it stays clearly above budget, fall back to simplifySloppy().
function decimate(positions, indices, budget) {
  if (indices.length / 3 <= budget) return { indices, method: 'none', error: 0 }
  let [out, error] = MeshoptSimplifier.simplify(indices, positions, 3, budget * 3, 0.02, ['Prune'])
  let method = 'simplify'
  if (out.length / 3 > budget * 1.25) {
    let lo = 0.001
    let hi = 0.2
    let best = null
    for (let i = 0; i < 18; i++) {
      const err = Math.sqrt(lo * hi)
      const [o, e] = MeshoptSimplifier.simplifySloppy(indices, positions, 3, null, budget * 3, err)
      if (o.length / 3 > budget) lo = err
      else {
        hi = err
        best = [o, e]
      }
    }
    if (best) {
      ;[out, error] = best
      method = 'simplifySloppy'
    }
  }
  return { indices: out, method, error }
}

// --- Item frame -> axis-aligned profile boxes ----------------------------------------------------------------
// The frame is exported as one fused body (all profiles share vertices), so it can't be split into connected
// components. Instead: voxelize it (parity ray casting along Z, needs a watertight mesh), find long runs of
// solid voxels along each axis (a profile is solid along its whole length, crossing profiles only for their
// 20 mm width), group the runs' cross-section cells into profiles (dilated, so the slots don't split one
// profile into its corner/core pieces), snap the box faces to the frame's real face planes and trim boxes
// where a higher-priority profile (vertical posts first) runs through them. Pieces whose longest side is
// below MIN_PART_MM (slot nuts, brackets) are dropped.
const VOXEL_MM = 2
const MIN_RUN_MM = 40
const MIN_PART_MM = 15
const SNAP_MM = 3
const AXIS_PRIORITY = [2, 0, 1] // Z posts run through, then X, then Y profiles

function profileBoxes(tri) {
  const n = tri.length / 9
  const mn = [Infinity, Infinity, Infinity]
  const mx = [-Infinity, -Infinity, -Infinity]
  for (let i = 0; i < tri.length; i += 3)
    for (let j = 0; j < 3; j++) {
      mn[j] = Math.min(mn[j], tri[i + j])
      mx[j] = Math.max(mx[j], tri[i + j])
    }
  const R = VOXEL_MM
  const dim = mx.map((v, j) => Math.ceil((v - mn[j]) / R))
  const [NX, NY, NZ] = dim
  const vox = new Uint8Array(NX * NY * NZ)
  const at = (p) => (p[2] * NY + p[1]) * NX + p[0]

  // face planes (axis-aligned triangles), area-weighted, for snapping
  const planes = [new Map(), new Map(), new Map()]
  const bins = new Map()
  for (let t = 0; t < n; t++) {
    const o = t * 9
    const a = [tri[o], tri[o + 1], tri[o + 2]]
    const b = [tri[o + 3], tri[o + 4], tri[o + 5]]
    const c = [tri[o + 6], tri[o + 7], tri[o + 8]]
    const u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
    const v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]]
    const cr = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    const len = Math.hypot(...cr)
    if (len > 0)
      for (let j = 0; j < 3; j++)
        if (Math.abs(cr[j]) / len > 0.999) {
          const key = Math.round(a[j] * 100) / 100
          planes[j].set(key, (planes[j].get(key) ?? 0) + len / 2)
        }
    const x0 = Math.min(a[0], b[0], c[0])
    const x1 = Math.max(a[0], b[0], c[0])
    const y0 = Math.min(a[1], b[1], c[1])
    const y1 = Math.max(a[1], b[1], c[1])
    const i0 = Math.max(0, Math.ceil((x0 - mn[0]) / R - 0.5))
    const i1 = Math.min(NX - 1, Math.floor((x1 - mn[0]) / R - 0.5))
    const j0 = Math.max(0, Math.ceil((y0 - mn[1]) / R - 0.5))
    const j1 = Math.min(NY - 1, Math.floor((y1 - mn[1]) / R - 0.5))
    for (let i = i0; i <= i1; i++)
      for (let j = j0; j <= j1; j++) {
        const k = j * NX + i
        let list = bins.get(k)
        if (!list) bins.set(k, (list = []))
        list.push(t)
      }
  }
  let oddColumns = 0
  for (const [k, ts] of bins) {
    const i = k % NX
    const j = (k - i) / NX
    // tiny irrational offsets keep the ray off triangle edges
    const px = mn[0] + (i + 0.5) * R + 1.07e-4
    const py = mn[1] + (j + 0.5) * R + 2.31e-4
    const zs = []
    for (const t of ts) {
      const o = t * 9
      const [ax, ay, bx, by, cx, cy] = [tri[o], tri[o + 1], tri[o + 3], tri[o + 4], tri[o + 6], tri[o + 7]]
      const d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
      if (Math.abs(d) < 1e-12) continue
      const l1 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / d
      const l2 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / d
      const l3 = 1 - l1 - l2
      if (l1 < 0 || l2 < 0 || l3 < 0) continue
      zs.push(l1 * tri[o + 2] + l2 * tri[o + 5] + l3 * tri[o + 8])
    }
    zs.sort((p, q) => p - q)
    if (zs.length % 2) {
      oddColumns++
      continue
    }
    for (let q = 0; q < zs.length; q += 2) {
      const z0 = Math.max(0, Math.ceil((zs[q] - mn[2]) / R - 0.5))
      const z1 = Math.min(NZ - 1, Math.floor((zs[q + 1] - mn[2]) / R - 0.5))
      for (let z = z0; z <= z1; z++) vox[at([i, j, z])] = 1
    }
  }
  if (oddColumns > 0) throw new Error(`frame mesh not watertight (${oddColumns} odd ray columns)`)

  const planeList = planes.map((m) =>
    [...m.entries()].filter(([, area]) => area >= 200).map(([c]) => c), // >= 2 cm^2
  )
  const snap = (axis, v) => {
    let best = v
    let bestD = SNAP_MM
    for (const c of planeList[axis]) {
      const d = Math.abs(c - v)
      if (d < bestD) {
        bestD = d
        best = c
      }
    }
    return best
  }

  const minRun = Math.round(MIN_RUN_MM / R)
  const dil = 2 // voxels, bridges the slots inside one profile's cross-section
  const boxes = []
  for (const A of [0, 1, 2]) {
    const U = (A + 1) % 3
    const W = (A + 2) % 3
    const runs = new Map() // cell -> [[a0,a1],...]
    const p = [0, 0, 0]
    for (let u = 0; u < dim[U]; u++)
      for (let w = 0; w < dim[W]; w++) {
        p[U] = u
        p[W] = w
        let s = -1
        for (let a = 0; a <= dim[A]; a++) {
          p[A] = a
          const on = a < dim[A] && vox[at(p)]
          if (on && s < 0) s = a
          if (!on && s >= 0) {
            if (a - s >= minRun) {
              const key = u * 65536 + w
              const list = runs.get(key) ?? []
              list.push([s, a])
              runs.set(key, list)
            }
            s = -1
          }
        }
      }
    const seen = new Set()
    for (const start of runs.keys()) {
      if (seen.has(start)) continue
      seen.add(start)
      const stack = [start]
      const cells = []
      while (stack.length) {
        const c = stack.pop()
        cells.push(c)
        const u = Math.floor(c / 65536)
        const w = c % 65536
        for (let du = -dil; du <= dil; du++)
          for (let dw = -dil; dw <= dil; dw++) {
            const k2 = (u + du) * 65536 + (w + dw)
            if (runs.has(k2) && !seen.has(k2)) {
              seen.add(k2)
              stack.push(k2)
            }
          }
      }
      const iv = cells.flatMap((c) => runs.get(c)).sort((p1, p2) => p1[0] - p2[0])
      const segs = []
      for (const r of iv) {
        const last = segs[segs.length - 1]
        if (last && r[0] <= last[1]) last[1] = Math.max(last[1], r[1])
        else segs.push([...r])
      }
      for (const [a0, a1] of segs) {
        let u0 = Infinity
        let u1 = -Infinity
        let w0 = Infinity
        let w1 = -Infinity
        for (const c of cells) {
          if (!runs.get(c).some((r) => r[0] < a1 && r[1] > a0)) continue
          const u = Math.floor(c / 65536)
          const w = c % 65536
          u0 = Math.min(u0, u)
          u1 = Math.max(u1, u)
          w0 = Math.min(w0, w)
          w1 = Math.max(w1, w)
        }
        const lo = [0, 0, 0]
        const hi = [0, 0, 0]
        lo[A] = a0
        hi[A] = a1
        lo[U] = u0
        hi[U] = u1 + 1
        lo[W] = w0
        hi[W] = w1 + 1
        boxes.push({
          axis: A,
          min: lo.map((v, j) => snap(j, mn[j] + v * R)),
          max: hi.map((v, j) => snap(j, mn[j] + v * R)),
        })
      }
    }
  }

  // trim along the profile axis where a higher-priority profile fully covers the cross-section
  boxes.sort((p, q) => AXIS_PRIORITY.indexOf(p.axis) - AXIS_PRIORITY.indexOf(q.axis))
  for (let i = 0; i < boxes.length; i++) {
    const b = boxes[i]
    const A = b.axis
    for (let k = 0; k < i; k++) {
      const c = boxes[k]
      if (c.axis === A) continue
      const covers = [0, 1, 2].every((j) => j === A || (c.min[j] <= b.min[j] + 0.01 && c.max[j] >= b.max[j] - 0.01))
      if (!covers || c.max[A] <= b.min[A] || c.min[A] >= b.max[A]) continue
      if (c.min[A] <= b.min[A] + 0.01) b.min[A] = Math.max(b.min[A], c.max[A])
      else if (c.max[A] >= b.max[A] - 0.01) b.max[A] = Math.min(b.max[A], c.min[A])
    }
  }
  const kept = boxes.filter((b) => Math.max(...b.max.map((v, j) => v - b.min[j])) >= MIN_PART_MM && b.max.every((v, j) => v > b.min[j]))
  kept.sort((p, q) => p.axis - q.axis || p.min[2] - q.min[2] || p.min[1] - q.min[1] || p.min[0] - q.min[0])

  // how much of the solid was not covered by any box (dropped small parts, profile end caps)
  let solid = 0
  let uncovered = 0
  for (let z = 0; z < NZ; z++)
    for (let y = 0; y < NY; y++)
      for (let x = 0; x < NX; x++) {
        if (!vox[at([x, y, z])]) continue
        solid++
        const c = [x, y, z].map((v, j) => mn[j] + (v + 0.5) * R)
        if (!kept.some((b) => c.every((v, j) => v >= b.min[j] && v <= b.max[j]))) uncovered++
      }
  return { boxes: kept, solidCm3: (solid * R ** 3) / 1000, uncoveredCm3: (uncovered * R ** 3) / 1000 }
}

// --- parts built from boxes (mode "boxes") ----------------------------------------------------------------------
// Instead of a mesh, the web app gets a few axis-aligned boxes per part and builds the geometry from them at run
// time (makeBoxes): a part costs a few hundred bytes of firmware flash instead of 2-15 KB for its mesh. The solid
// is voxelized (voxelMm cells; a cell is solid if a ray along any axis through it runs at least 30 % of the cell
// inside the STL - thin plates count too), then boxes are taken greedily: from evenly spread seeds among the cells
// not yet covered, each grown in all six directions while the new slab is solid; the box covering the most
// uncovered cells wins. Stops at maxBoxes or when 98.5 % of the solid is covered. Slanted thin parts (guide strips)
// do not fill the cells: factory-scene.json gives them as bars (start and end point, width, height), each one box
// turned about Z.
const SOLID_FRACTION = 0.3
const BOX_COVERAGE = 0.985
const BOX_SEEDS = 80

function voxelize(tri, r) {
  const lo = [0, 1, 2].map((j) => Infinity)
  const hi = [0, 1, 2].map((j) => -Infinity)
  for (let o = 0; o < tri.length; o += 3)
    for (let j = 0; j < 3; j++) {
      lo[j] = Math.min(lo[j], tri[o + j])
      hi[j] = Math.max(hi[j], tri[o + j])
    }
  // the grid starts at the part's minimum; boxes are clipped to its maximum (fittedBoxes)
  const dim = [0, 1, 2].map((j) => Math.max(1, Math.ceil((hi[j] - lo[j]) / r)))
  const at = (x, y, z) => (z * dim[1] + y) * dim[0] + x
  const cover = new Float32Array(dim[0] * dim[1] * dim[2])
  const nTri = tri.length / 9
  for (let axis = 0; axis < 3; axis++) {
    const [a, b] = [0, 1, 2].filter((j) => j !== axis)
    const fill = new Float32Array(cover.length)
    // per column: the depths (along axis) where the ray through the column center crosses the surface
    const hits = Array.from({ length: dim[a] * dim[b] }, () => [])
    for (let t = 0; t < nTri; t++) {
      const o = t * 9
      const pa = [tri[o + a], tri[o + 3 + a], tri[o + 6 + a]]
      const pb = [tri[o + b], tri[o + 3 + b], tri[o + 6 + b]]
      const pz = [tri[o + axis], tri[o + 3 + axis], tri[o + 6 + axis]]
      const d = (pb[1] - pb[2]) * (pa[0] - pa[2]) + (pa[2] - pa[1]) * (pb[0] - pb[2])
      if (Math.abs(d) < 1e-12) continue
      const i0 = Math.max(0, Math.ceil((Math.min(...pa) - lo[a]) / r - 0.5))
      const i1 = Math.min(dim[a] - 1, Math.floor((Math.max(...pa) - lo[a]) / r - 0.5))
      const j0 = Math.max(0, Math.ceil((Math.min(...pb) - lo[b]) / r - 0.5))
      const j1 = Math.min(dim[b] - 1, Math.floor((Math.max(...pb) - lo[b]) / r - 0.5))
      for (let i = i0; i <= i1; i++)
        for (let j = j0; j <= j1; j++) {
          const ca = lo[a] + (i + 0.5) * r
          const cb = lo[b] + (j + 0.5) * r
          const l1 = ((pb[1] - pb[2]) * (ca - pa[2]) + (pa[2] - pa[1]) * (cb - pb[2])) / d
          const l2 = ((pb[2] - pb[0]) * (ca - pa[2]) + (pa[0] - pa[2]) * (cb - pb[2])) / d
          const l3 = 1 - l1 - l2
          if (l1 >= 0 && l2 >= 0 && l3 >= 0) hits[i * dim[b] + j].push(l1 * pz[0] + l2 * pz[1] + l3 * pz[2])
        }
    }
    for (let i = 0; i < dim[a]; i++)
      for (let j = 0; j < dim[b]; j++) {
        const z = hits[i * dim[b] + j].sort((x, y) => x - y).filter((v, k, s) => k === 0 || v - s[k - 1] > 1e-6)
        for (let k = 0; k + 1 < z.length; k += 2) {
          const z0 = (z[k] - lo[axis]) / r
          const z1 = (z[k + 1] - lo[axis]) / r
          for (let c = Math.max(0, Math.floor(z0)); c < Math.min(dim[axis], Math.ceil(z1)); c++) {
            const p = [0, 0, 0]
            p[a] = i
            p[b] = j
            p[axis] = c
            fill[at(...p)] += Math.min(z1, c + 1) - Math.max(z0, c)
          }
        }
      }
    for (let k = 0; k < cover.length; k++) cover[k] = Math.max(cover[k], fill[k])
  }
  const solid = new Uint8Array(cover.length)
  for (let k = 0; k < cover.length; k++) solid[k] = cover[k] >= SOLID_FRACTION ? 1 : 0
  return { solid, dim, lo, hi, at }
}

// Cells of a bar (within one cell of it) are left out of the box fitting: the bar draws them.
function clearBars(solid, dim, lo, at, r, bars) {
  for (const bar of bars) {
    const [ax, ay, az] = bar.fromMm
    const dx = bar.toMm[0] - ax
    const dy = bar.toMm[1] - ay
    const len2 = dx * dx + dy * dy
    for (let z = 0; z < dim[2]; z++)
      for (let y = 0; y < dim[1]; y++)
        for (let x = 0; x < dim[0]; x++) {
          const p = [lo[0] + (x + 0.5) * r, lo[1] + (y + 0.5) * r, lo[2] + (z + 0.5) * r]
          const t = Math.max(0, Math.min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / len2))
          const across = Math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)
          const zMid = az + t * (bar.toMm[2] - az)
          if (across <= bar.widthMm / 2 + r && Math.abs(p[2] - zMid) <= bar.heightMm / 2 + r) solid[at(x, y, z)] = 0
        }
  }
}

function fittedBoxes(tri, voxelMm, maxBoxes, bars) {
  const { solid, dim, lo, hi, at } = voxelize(tri, voxelMm)
  clearBars(solid, dim, lo, at, voxelMm, bars)
  const remaining = solid.slice()
  let left = solid.reduce((s, v) => s + v, 0)
  const total = left
  const allSolid = (min, max) => {
    for (let z = min[2]; z < max[2]; z++)
      for (let y = min[1]; y < max[1]; y++) for (let x = min[0]; x < max[0]; x++) if (!solid[at(x, y, z)]) return false
    return true
  }
  const countRemaining = (min, max) => {
    let n = 0
    for (let z = min[2]; z < max[2]; z++)
      for (let y = min[1]; y < max[1]; y++) for (let x = min[0]; x < max[0]; x++) n += remaining[at(x, y, z)]
    return n
  }
  const boxes = []
  while (boxes.length < maxBoxes && left > (1 - BOX_COVERAGE) * total) {
    const cells = []
    for (let k = 0; k < remaining.length; k++) if (remaining[k]) cells.push(k)
    let best = null
    const step = Math.max(1, Math.floor(cells.length / BOX_SEEDS))
    for (let s = 0; s < cells.length; s += step) {
      const k = cells[s]
      const x = k % dim[0]
      const y = Math.floor(k / dim[0]) % dim[1]
      const z = Math.floor(k / (dim[0] * dim[1]))
      const min = [x, y, z]
      const max = [x + 1, y + 1, z + 1]
      for (let grew = true; grew; ) {
        grew = false
        for (let j = 0; j < 3; j++) {
          if (min[j] > 0) {
            const sMin = [...min]
            const sMax = [...max]
            sMin[j] = min[j] - 1
            sMax[j] = min[j]
            if (allSolid(sMin, sMax)) {
              min[j]--
              grew = true
            }
          }
          if (max[j] < dim[j]) {
            const sMin = [...min]
            const sMax = [...max]
            sMin[j] = max[j]
            sMax[j] = max[j] + 1
            if (allSolid(sMin, sMax)) {
              max[j]++
              grew = true
            }
          }
        }
      }
      const gain = countRemaining(min, max)
      if (!best || gain > best.gain) best = { gain, min, max }
    }
    for (let z = best.min[2]; z < best.max[2]; z++)
      for (let y = best.min[1]; y < best.max[1]; y++)
        for (let x = best.min[0]; x < best.max[0]; x++) {
          left -= remaining[at(x, y, z)]
          remaining[at(x, y, z)] = 0
        }
    boxes.push({
      min: best.min.map((v, j) => lo[j] + v * voxelMm),
      max: best.max.map((v, j) => Math.min(hi[j], lo[j] + v * voxelMm)),
    })
  }
  return { boxes, coverage: 1 - left / total, solidCm3: (total * voxelMm ** 3) / 1000 }
}

// --- collision boxes of mesh parts ------------------------------------------------------------------------------
// Surface sampling -> occupied cells (cellMm) -> greedy meshing into boxes of whole cells -> every box shrunk to
// the real sample points inside it -> agglomerative merging (the pair that adds the least empty volume first)
// until at most maxBoxes are left. Sample points inside a soft zone build their own box (soft=true). The frame
// does not go through this: its profile boxes are already exact.
function samplePoints(tri, stepMm) {
  const pts = []
  for (let o = 0; o < tri.length; o += 9) {
    const a = [tri[o], tri[o + 1], tri[o + 2]]
    const b = [tri[o + 3], tri[o + 4], tri[o + 5]]
    const c = [tri[o + 6], tri[o + 7], tri[o + 8]]
    const edge = Math.max(
      Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]),
      Math.hypot(c[0] - a[0], c[1] - a[1], c[2] - a[2]),
      Math.hypot(c[0] - b[0], c[1] - b[1], c[2] - b[2]),
    )
    const n = Math.max(1, Math.ceil(edge / stepMm))
    for (let i = 0; i <= n; i++)
      for (let j = 0; j <= n - i; j++) {
        const u = i / n
        const v = j / n
        const w = 1 - u - v
        pts.push([a[0] * w + b[0] * u + c[0] * v, a[1] * w + b[1] * u + c[1] * v, a[2] * w + b[2] * u + c[2] * v])
      }
  }
  return pts
}

const inZone = (p, z) => p.every((v, j) => v >= z.min[j] && v <= z.max[j])
const boxVolume = (b) => b.max.reduce((acc, v, j) => acc * Math.max(v - b.min[j], 1), 1) // at least 1 mm per side
const unionBox = (a, b) => ({ min: a.min.map((v, j) => Math.min(v, b.min[j])), max: a.max.map((v, j) => Math.max(v, b.max[j])) })

function boxesFromPoints(pts, cellMm, maxBoxes) {
  if (pts.length === 0) return []
  const cells = new Map()
  for (const p of pts) {
    const k = p.map((v) => Math.floor(v / cellMm))
    const key = k.join(',')
    let c = cells.get(key)
    if (!c) cells.set(key, (c = { k, min: [...p], max: [...p], used: false }))
    for (let j = 0; j < 3; j++) {
      c.min[j] = Math.min(c.min[j], p[j])
      c.max[j] = Math.max(c.max[j], p[j])
    }
  }
  const free = (x, y, z) => {
    const c = cells.get(`${x},${y},${z}`)
    return c && !c.used ? c : null
  }
  const sorted = [...cells.values()].sort((p, q) => p.k[2] - q.k[2] || p.k[1] - q.k[1] || p.k[0] - q.k[0])
  let boxes = []
  for (const start of sorted) {
    if (start.used) continue
    const [x0, y0, z0] = start.k
    let x1 = x0
    while (free(x1 + 1, y0, z0)) x1++
    let y1 = y0
    for (;;) {
      let ok = true
      for (let x = x0; x <= x1 && ok; x++) ok = !!free(x, y1 + 1, z0)
      if (!ok) break
      y1++
    }
    let z1 = z0
    for (;;) {
      let ok = true
      for (let y = y0; y <= y1 && ok; y++) for (let x = x0; x <= x1 && ok; x++) ok = !!free(x, y, z1 + 1)
      if (!ok) break
      z1++
    }
    const box = { min: [Infinity, Infinity, Infinity], max: [-Infinity, -Infinity, -Infinity] }
    for (let z = z0; z <= z1; z++)
      for (let y = y0; y <= y1; y++)
        for (let x = x0; x <= x1; x++) {
          const c = cells.get(`${x},${y},${z}`)
          c.used = true
          for (let j = 0; j < 3; j++) {
            box.min[j] = Math.min(box.min[j], c.min[j])
            box.max[j] = Math.max(box.max[j], c.max[j])
          }
        }
    boxes.push(box)
  }
  while (boxes.length > maxBoxes) {
    let best = null
    for (let i = 0; i < boxes.length; i++)
      for (let j = i + 1; j < boxes.length; j++) {
        const u = unionBox(boxes[i], boxes[j])
        const cost = boxVolume(u) - boxVolume(boxes[i]) - boxVolume(boxes[j])
        if (!best || cost < best.cost) best = { i, j, u, cost }
      }
    boxes = boxes.filter((_, k) => k !== best.i && k !== best.j)
    boxes.push(best.u)
  }
  // drop boxes that lie completely inside another one (flat leftovers of the merge)
  const contains = (a, b) => a.min.every((v, j) => v <= b.min[j] + 1e-6) && a.max.every((v, j) => v >= b.max[j] - 1e-6)
  boxes = boxes.filter((b, i) => !boxes.some((a, k) => k !== i && contains(a, b) && (!contains(b, a) || k < i)))
  return boxes.sort((p, q) => p.min[2] - q.min[2] || p.min[0] - q.min[0])
}

function collisionBoxes(tri, collision) {
  const cellMm = collision.cellMm ?? 10
  const zones = collision.softZonesMm ?? []
  const hardPts = []
  const softPts = zones.map(() => [])
  for (const p of samplePoints(tri, cellMm / 2)) {
    const zi = zones.findIndex((z) => inZone(p, z))
    if (zi >= 0) softPts[zi].push(p)
    else hardPts.push(p)
  }
  return [
    ...boxesFromPoints(hardPts, cellMm, collision.maxBoxes ?? 4).map((b) => ({ ...b, soft: false })),
    ...softPts.flatMap((sp) => boxesFromPoints(sp, cellMm, 1).map((b) => ({ ...b, soft: true }))),
  ]
}

// --- process parts -------------------------------------------------------------------------------------------
const round = (v, digits) => Math.round(v * 10 ** digits) / 10 ** digits
function toViewBox(b) {
  const p0 = toView(...b.min)
  const p1 = toView(...b.max)
  return {
    center: p0.map((v, j) => round((v + p1[j]) / 2, 5)),
    size: p0.map((v, j) => round(Math.abs(p1[j] - v), 5)),
  }
}
/** A bar of factory-scene.json (fromMm/toMm: centers of its end faces, widthMm across, heightMm along Z) as a box
 *  turned about Z. */
function toViewBar(bar) {
  const a = toView(...bar.fromMm)
  const b = toView(...bar.toMm)
  return {
    center: a.map((v, j) => round((v + b[j]) / 2, 5)),
    size: [round(Math.hypot(b[0] - a[0], b[1] - a[1]), 5), round(bar.widthMm / 1000, 5), round(bar.heightMm / 1000, 5)],
    yaw: round(Math.atan2(b[1] - a[1], b[0] - a[0]), 5),
  }
}
const meshes = []
const profileParts = []
const collision = [] // { name, part, center, size, soft }
let totalTris = 0
for (const part of scene.parts) {
  if (!part.enabled) {
    console.log(`${part.name}: disabled (also no collision boxes)`)
    continue
  }
  const tri = readStl(part.file)
  if (part.mode === 'profiles') {
    const { boxes, solidCm3, uncoveredCm3 } = profileBoxes(tri)
    const viewBoxes = boxes.map(toViewBox)
    profileParts.push({ part, boxes: viewBoxes })
    viewBoxes.forEach((b, i) => collision.push({ name: `${part.name}#${i}`, part: part.name, ...b, soft: false }))
    totalTris += viewBoxes.length * 12
    console.log(
      `${part.name}: ${tri.length / 9} tris -> ${viewBoxes.length} boxes (${viewBoxes.length * 12} tris); ` +
        `solid ${solidCm3.toFixed(0)} cm3, not covered by boxes ${uncoveredCm3.toFixed(1)} cm3`,
    )
    for (const b of boxes)
      console.log(`   axis ${'XYZ'[b.axis]}  min ${b.min.join('/')}  max ${b.max.join('/')}  mm`)
    continue
  }
  if (part.mode === 'boxes') {
    const { boxes, coverage, solidCm3 } = fittedBoxes(tri, part.voxelMm, part.maxBoxes, part.bars ?? [])
    const viewBoxes = [...boxes.map(toViewBox), ...(part.bars ?? []).map(toViewBar)]
    profileParts.push({ part, boxes: viewBoxes })
    totalTris += viewBoxes.length * 12
    console.log(
      `${part.name}: ${tri.length / 9} tris -> ${boxes.length} boxes + ${part.bars?.length ?? 0} bars (${part.voxelMm} mm voxels, ` +
        `${(coverage * 100).toFixed(1)} % of ${solidCm3.toFixed(0)} cm3 covered)`,
    )
    if (part.collision) {
      const cb = collisionBoxes(tri, part.collision)
      cb.forEach((b, i) => collision.push({ name: `${part.name}#${i}`, part: part.name, ...toViewBox(b), soft: b.soft }))
    }
    continue
  }
  const { positions, indices } = weld(tri)
  const { indices: dec, method, error } = decimate(positions, indices, part.triangleBudget)
  const c = compact(dec, positions)
  const viewPos = []
  for (let i = 0; i < c.positions.length; i += 3) viewPos.push(...toView(c.positions[i], c.positions[i + 1], c.positions[i + 2]).map((v) => round(v, 4)))
  meshes.push({ part, positions: viewPos, indices: c.indices })
  totalTris += c.indices.length / 3
  console.log(
    `${part.name}: ${tri.length / 9} tris -> ${c.indices.length / 3} tris, ${c.positions.length / 3} verts (${method}` +
      (method !== 'none' ? `, error ${error.toFixed(4)}` : '') +
      ')',
  )
  if (part.collision) {
    const cb = collisionBoxes(tri, part.collision)
    cb.forEach((b, i) => collision.push({ name: `${part.name}#${i}`, part: part.name, ...toViewBox(b), soft: b.soft }))
    for (const b of cb)
      console.log(`   collision ${b.soft ? 'soft' : 'hard'}  min ${b.min.map((v) => v.toFixed(1)).join('/')}  max ${b.max.map((v) => v.toFixed(1)).join('/')}  mm`)
  }
}
console.log(`collision boxes: ${collision.length} (${collision.filter((b) => b.soft).length} soft)`)
console.log(`total: ${totalTris} triangles, ROBOT_SEAT_Z_M = ${ROBOT_SEAT_Z_M}`)

// --- emit ------------------------------------------------------------------------------------------------------
const meta = (part) =>
  `name: ${JSON.stringify(part.name)}, color: ${JSON.stringify(part.color)}, material: ${JSON.stringify(part.material)}`
const out = `// GENERATED FILE — do not edit by hand.
// Produced by web/tools/factory-meshes/extract-factory-data.mjs from factory-scene.json and the Fusion 360 STL
// exports next to it. Frame: the 3D view's robot frame (m, Z up, origin = base_link, see robot-data.ts).
import type { Mesh } from '../../../core/3d/primitives.ts'
import type { Vec3 } from '../../../core/3d/math.ts'

export interface FactoryMaterial {
  metallic: number
  roughness: number
}

export interface FactoryMeshPart {
  name: string
  color: [number, number, number]
  material: FactoryMaterial
  mesh: Mesh
}

/** Box (Item profile, or a piece of a part built from boxes); the frame's boxes are also its collision model.
 *  yaw: turned about Z (rad), only for slanted bars - otherwise axis-aligned. */
export interface FactoryBox {
  center: Vec3
  size: Vec3
  yaw?: number
}

export interface FactoryBoxPart {
  name: string
  color: [number, number, number]
  material: FactoryMaterial
  boxes: FactoryBox[]
}

/** Robot base in Fusion assembly coordinates (mm) and its yaw about Fusion Z (deg), from factory-scene.json. */
export const ROBOT_BASE_FUSION_MM: Vec3 = ${JSON.stringify(base)}
export const ROBOT_BASE_YAW_DEG = ${yawDeg}
/** Height of the servo seat (lowest point of link1) in the view frame - where robotBase.posMm lands. */
export const ROBOT_SEAT_Z_M = ${ROBOT_SEAT_Z_M}

export const FACTORY_MESH_PARTS: FactoryMeshPart[] = [
${meshes
  .map(
    (m) =>
      `  { ${meta(m.part)}, mesh: { positions: new Float32Array(${JSON.stringify(m.positions)}), indices: new Uint16Array(${JSON.stringify(m.indices)}) } },`,
  )
  .join('\n')}
]

export const FACTORY_BOX_PARTS: FactoryBoxPart[] = [
${profileParts
  .map((p) => `  { ${meta(p.part)}, boxes: [\n${p.boxes.map((b) => `    { center: ${JSON.stringify(b.center)}, size: ${JSON.stringify(b.size)}${b.yaw !== undefined ? `, yaw: ${b.yaw}` : ''} },`).join('\n')}\n  ] },`)
  .join('\n')}
]

/** Collision model of the static structure: AABBs in the view frame (the frame profiles plus a few boxes per
 *  mesh part). soft = the suction cup is meant to touch it (belt top, chute end): only slow down, never stop
 *  (see collision.ts). */
export interface CollisionBox {
  name: string
  part: string
  center: Vec3
  size: Vec3
  soft: boolean
}

export const COLLISION_BOXES: CollisionBox[] = [
${collision.map((b) => `  { name: ${JSON.stringify(b.name)}, part: ${JSON.stringify(b.part)}, center: ${JSON.stringify(b.center)}, size: ${JSON.stringify(b.size)}, soft: ${b.soft} },`).join('\n')}
]
`
writeFileSync(OUT_FILE, out)
console.log(`\nWrote ${OUT_FILE}`)
