import earcut from 'earcut'

/** An indexed triangle mesh (or line list) in metres; normals are computed by the renderer. */
export interface Mesh {
  positions: Float32Array
  indices: Uint16Array
}

/** A cylindrical frustum (cone/cylinder) around the local Z axis, from z0..z1 with radius r0..r1. */
export function makeFrustum(segments: number, r0: number, z0: number, r1: number, z1: number, caps: boolean): Mesh {
  const positions: number[] = []
  const indices: number[] = []

  const ringBottom: number[] = []
  const ringTop: number[] = []
  for (let i = 0; i < segments; i++) {
    const a = (i / segments) * Math.PI * 2
    const cx = Math.cos(a)
    const cy = Math.sin(a)
    ringBottom.push(positions.length / 3)
    positions.push(cx * r0, cy * r0, z0)
    ringTop.push(positions.length / 3)
    positions.push(cx * r1, cy * r1, z1)
  }

  for (let i = 0; i < segments; i++) {
    const ni = (i + 1) % segments
    indices.push(ringBottom[i], ringBottom[ni], ringTop[i])
    indices.push(ringTop[i], ringBottom[ni], ringTop[ni])
  }

  if (caps) {
    const centerBottom = positions.length / 3
    positions.push(0, 0, z0)
    const centerTop = positions.length / 3
    positions.push(0, 0, z1)
    for (let i = 0; i < segments; i++) {
      const ni = (i + 1) % segments
      indices.push(centerBottom, ringBottom[ni], ringBottom[i])
      indices.push(centerTop, ringTop[i], ringTop[ni])
    }
  }

  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

/** A UV sphere of radius r around the origin. */
export function makeSphere(r: number, segments = 16, rings = 12): Mesh {
  const positions: number[] = []
  const indices: number[] = []
  for (let j = 0; j <= rings; j++) {
    const t = (j / rings) * Math.PI
    for (let i = 0; i <= segments; i++) {
      const a = (i / segments) * Math.PI * 2
      positions.push(r * Math.sin(t) * Math.cos(a), r * Math.sin(t) * Math.sin(a), r * Math.cos(t))
    }
  }
  for (let j = 0; j < rings; j++)
    for (let i = 0; i < segments; i++) {
      const a = j * (segments + 1) + i, b = a + segments + 1
      indices.push(a, b, a + 1, b, b + 1, a + 1)
    }
  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

/**
 * An axis-aligned box centered at the origin, `sx`x`sy`x`sz`. Each face gets its own 4 vertices
 * (24 total, not the minimal 8) so it renders with crisp flat-shaded edges under the renderer's
 * smooth-normal-averaging -- sharing vertices between faces would incorrectly round the corners.
 */
export function makeBox(sx: number, sy: number, sz: number): Mesh {
  const x = sx / 2
  const y = sy / 2
  const z = sz / 2
  const positions: number[] = []
  const indices: number[] = []

  function face(a: [number, number, number], b: [number, number, number], c: [number, number, number], d: [number, number, number]) {
    const base = positions.length / 3
    for (const p of [a, b, c, d]) positions.push(p[0], p[1], p[2])
    indices.push(base, base + 1, base + 2, base, base + 2, base + 3)
  }

  face([x, -y, -z], [x, y, -z], [x, y, z], [x, -y, z]) // +X
  face([-x, y, -z], [-x, -y, -z], [-x, -y, z], [-x, y, z]) // -X
  face([x, y, -z], [-x, y, -z], [-x, y, z], [x, y, z]) // +Y
  face([-x, -y, -z], [x, -y, -z], [x, -y, z], [-x, -y, z]) // -Y
  face([-x, -y, z], [x, -y, z], [x, y, z], [-x, y, z]) // +Z
  face([x, -y, -z], [-x, -y, -z], [-x, y, -z], [x, y, -z]) // -Z

  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

/** A box given by center and size. */
export interface BoxSpec {
  center: readonly number[]
  size: readonly number[]
}

/** Several boxes merged into ONE mesh - one draw call for a whole frame of Item profiles (FACTORY_BOX_PARTS in
 *  factory-data.ts) instead of one part per box. */
export function makeBoxes(boxes: readonly BoxSpec[]): Mesh {
  const positions = new Float32Array(boxes.length * 24 * 3)
  const indices = new Uint16Array(boxes.length * 36)
  boxes.forEach((b, i) => {
    const box = makeBox(b.size[0], b.size[1], b.size[2])
    for (let v = 0; v < 24 * 3; v++) positions[i * 24 * 3 + v] = box.positions[v] + b.center[v % 3]
    for (let k = 0; k < 36; k++) indices[i * 36 + k] = box.indices[k] + i * 24
  })
  return { positions, indices }
}

/**
 * A capsule (cylinder with hemispherical ends) around the segment a-b with the given radius, in the segment's
 * own frame (the vertices are placed directly at a..b) - for the collision bodies of the arm (collision.ts).
 */
export function makeCapsule(a: readonly number[], b: readonly number[], radius: number, segments = 16, rings = 4): Mesh {
  const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
  const len = Math.hypot(d[0], d[1], d[2])
  const w = len > 1e-9 ? d.map((v) => v / len) : [0, 0, 1]
  const helper = Math.abs(w[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]
  let u = [w[1] * helper[2] - w[2] * helper[1], w[2] * helper[0] - w[0] * helper[2], w[0] * helper[1] - w[1] * helper[0]]
  const ul = Math.hypot(u[0], u[1], u[2])
  u = u.map((v) => v / ul)
  const v = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]]
  const positions: number[] = []
  const indices: number[] = []
  // latitude rings from the bottom pole (angle -90 deg at a) to the top pole (+90 deg at b)
  const lat: { z: number; r: number }[] = []
  for (let i = 0; i <= rings; i++) {
    const t = -Math.PI / 2 + (i / rings) * (Math.PI / 2)
    lat.push({ z: Math.sin(t) * radius, r: Math.cos(t) * radius })
  }
  for (let i = 0; i <= rings; i++) {
    const t = (i / rings) * (Math.PI / 2)
    lat.push({ z: len + Math.sin(t) * radius, r: Math.cos(t) * radius })
  }
  for (const ring of lat)
    for (let k = 0; k < segments; k++) {
      const ang = (k / segments) * Math.PI * 2
      const x = Math.cos(ang) * ring.r
      const y = Math.sin(ang) * ring.r
      for (let j = 0; j < 3; j++) positions.push(a[j] + x * u[j] + y * v[j] + ring.z * w[j])
    }
  for (let i = 0; i < lat.length - 1; i++)
    for (let k = 0; k < segments; k++) {
      const k2 = (k + 1) % segments
      const p0 = i * segments + k
      const p1 = i * segments + k2
      const p2 = (i + 1) * segments + k
      const p3 = (i + 1) * segments + k2
      indices.push(p0, p1, p2, p2, p1, p3)
    }
  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

// Placeholder dimensions (meters) -- exact vacuum cup size TBD, adjust here once known. Single
// source of truth for both the mesh geometry below AND the gizmo/IK tool-tip offset in
// roarm-3d-view.ts (VACUUM_CUP_TIP_OFFSET_M there imports STEM_LEN_M+CUP_LEN_M from here), so the
// gizmo/IK target keeps tracking the cup's actual suction tip once these numbers change.
export const STEM_LEN_M = 0.018
export const CUP_LEN_M = 0.014 // stem end -> cup tip
export const VACUUM_CUP_TIP_OFFSET_M = STEM_LEN_M + CUP_LEN_M

/**
 * Simple placeholder geometry for a vacuum suction gripper, standing in for
 * the mechanical two-finger gripper: a mount stem plus a flared rubber cup,
 * extending along the tool frame's local +Z. Tip sits at local Z =
 * VACUUM_CUP_TIP_OFFSET_M -- keep in sync with that constant if these radii/lengths change.
 */
// The suction cup carries 2.5cm wooden cubes - mainly useful to make the effect of "roll" visible at all (the
// cup itself is rotationally symmetric about its own axis, a cube at the head makes the rotation visible).
export const TRANSPORTED_CUBE_SIZE_M = 0.025

export function makeVacuumCup(): Mesh {
  const segments = 16
  const stem = makeFrustum(segments, 0.006, 0, 0.006, STEM_LEN_M, false)
  const cup = makeFrustum(segments, 0.006, STEM_LEN_M, 0.02, VACUUM_CUP_TIP_OFFSET_M, true)

  const positions = new Float32Array(stem.positions.length + cup.positions.length)
  positions.set(stem.positions, 0)
  positions.set(cup.positions, stem.positions.length)

  const vertexOffset = stem.positions.length / 3
  const indices = new Uint16Array(stem.indices.length + cup.indices.length)
  indices.set(stem.indices, 0)
  for (let i = 0; i < cup.indices.length; i++) indices[stem.indices.length + i] = cup.indices[i] + vertexOffset

  return { positions, indices }
}

/**
 * A prism of the robot model (robot-data.ts, generated from the RoArm-M3 CAD model by
 * web/tools/roarm-meshes/step-to-primitives.py), in mm: a planar outline at origin `o` in the basis x, y = n x x,
 * extruded by `d` along `n`. Either explicit loops `l` (flat u,v pairs: outer counter-clockwise, holes clockwise;
 * the caps are triangulated here with earcut) or a circle `c` = [radius, segments] (screws).
 */
export interface PrismSpec {
  o: readonly number[]
  x: readonly number[]
  n: readonly number[]
  d: number
  l?: readonly (readonly number[])[]
  c?: readonly [number, number]
}

/** Where a part sits in its link: [part index, x, y, z (m), qx, qy, qz, qw]. */
export type PartPlacement = readonly number[]

const SHARP_EDGE_COS = Math.cos((40 * Math.PI) / 180)

/** One prism as a mesh (metres). Caps and sharp side edges get their own vertices; side vertices along a curved
 *  outline are shared, so arcs shade round. */
export function makePrism(p: PrismSpec): Mesh {
  const [nx, ny, nz] = p.n
  const [xx, xy, xz] = p.x
  const y = [ny * xz - nz * xy, nz * xx - nx * xz, nx * xy - ny * xx]
  let loops: number[][]
  let caps: number[]
  if (p.c) {
    const [r, segments] = p.c
    const circle: number[] = []
    const fan: number[] = []
    for (let i = 0; i < segments; i++) {
      const a = (2 * Math.PI * i) / segments
      circle.push(r * Math.cos(a), r * Math.sin(a))
      if (i >= 2) fan.push(0, i - 1, i)
    }
    loops = [circle]
    caps = fan
  } else {
    loops = (p.l ?? []).map((l) => [...l])
    const flat = loops.flat()
    const holeStarts: number[] = []
    let start = 0
    for (const l of loops.slice(0, -1)) holeStarts.push((start += l.length / 2))
    caps = earcut(flat, holeStarts)
    // counter-clockwise like the loops' outer outline, so the far cap faces +n
    for (let k = 0; k < caps.length; k += 3) {
      const [a, b, c] = [caps[k] * 2, caps[k + 1] * 2, caps[k + 2] * 2]
      if ((flat[b] - flat[a]) * (flat[c + 1] - flat[a + 1]) - (flat[b + 1] - flat[a + 1]) * (flat[c] - flat[a]) < 0)
        [caps[k + 1], caps[k + 2]] = [caps[k + 2], caps[k + 1]]
    }
  }
  const positions: number[] = []
  const indices: number[] = []
  const vertex = (u: number, v: number, w: number): number => {
    for (let j = 0; j < 3; j++) positions.push((p.o[j] + u * p.x[j] + v * y[j] + w * p.n[j]) / 1000)
    return positions.length / 3 - 1
  }
  for (const w of [0, p.d]) {
    const base = positions.length / 3
    for (const l of loops) for (let i = 0; i < l.length; i += 2) vertex(l[i], l[i + 1], w)
    for (let k = 0; k < caps.length; k += 3) {
      const [a, b, c] = [caps[k] + base, caps[k + 1] + base, caps[k + 2] + base]
      if (w === 0) indices.push(a, c, b)
      else indices.push(a, b, c)
    }
  }
  for (const l of loops) {
    const n = l.length / 2
    const pt = (i: number) => [l[((i + n) % n) * 2], l[((i + n) % n) * 2 + 1]]
    // per corner: the vertex pair (bottom, top) its incoming edge ends at and the one its outgoing edge starts at
    const into: number[] = []
    const out: number[] = []
    for (let i = 0; i < n; i++) {
      const [a, b, c] = [pt(i - 1), pt(i), pt(i + 1)]
      const e0 = [b[0] - a[0], b[1] - a[1]]
      const e1 = [c[0] - b[0], c[1] - b[1]]
      const cos = (e0[0] * e1[0] + e0[1] * e1[1]) / (Math.hypot(e0[0], e0[1]) * Math.hypot(e1[0], e1[1]) || 1)
      into.push(vertex(b[0], b[1], 0))
      vertex(b[0], b[1], p.d)
      if (cos < SHARP_EDGE_COS) {
        out.push(vertex(b[0], b[1], 0))
        vertex(b[0], b[1], p.d)
      } else out.push(into[i])
    }
    for (let i = 0; i < n; i++) {
      const a0 = out[i]
      const b0 = into[(i + 1) % n]
      indices.push(a0, b0, b0 + 1, a0, b0 + 1, a0 + 1)
    }
  }
  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

/** All parts placed in one link, merged into one mesh (each distinct part is built once). */
export function makePlacedParts(parts: readonly (readonly PrismSpec[])[], placements: readonly PartPlacement[]): Mesh {
  const built = new Map<number, Mesh[]>()
  const positions: number[] = []
  const indices: number[] = []
  for (const [part, px, py, pz, qx, qy, qz, qw] of placements) {
    let meshes = built.get(part)
    if (!meshes) built.set(part, (meshes = parts[part].map(makePrism)))
    for (const m of meshes) {
      const base = positions.length / 3
      for (let i = 0; i < m.positions.length; i += 3) {
        const [vx, vy, vz] = [m.positions[i], m.positions[i + 1], m.positions[i + 2]]
        // v' = q v q*, written out
        const tx = 2 * (qy * vz - qz * vy)
        const ty = 2 * (qz * vx - qx * vz)
        const tz = 2 * (qx * vy - qy * vx)
        positions.push(
          vx + qw * tx + (qy * tz - qz * ty) + px,
          vy + qw * ty + (qz * tx - qx * tz) + py,
          vz + qw * tz + (qx * ty - qy * tx) + pz,
        )
      }
      for (const k of m.indices) indices.push(k + base)
    }
  }
  if (positions.length / 3 > 65535) throw new Error(`placed parts: ${positions.length / 3} vertices exceed Uint16 indices`)
  return { positions: new Float32Array(positions), indices: new Uint16Array(indices) }
}

/**
 * An axis-aligned prism with an outline of straight lines and cubic Bezier curves (factory parts in
 * factory-data.ts, generated by web/tools/factory-meshes/curve-prisms.mjs), in mm: extruded from `o` by `d` along
 * axis `a` (0..2); the outline's u runs along axis (a+1)%3, v along (a+2)%3, relative to `o`. `p`: the outer path
 * (counter-clockwise), then its holes (clockwise). A path segment [u, v] is a line to that point,
 * [c1u, c1v, c2u, c2v, u, v] a cubic Bezier to (u, v); a path starts at its last point.
 */
export interface CurvePrism {
  a: number
  o: readonly number[]
  d: number
  p: readonly (readonly (readonly number[])[])[]
}

/** A path as a polyline (flat u, v pairs): each cubic gets one segment per `maxTurnDeg` it turns, at least two. */
export function tessellatePath(path: readonly (readonly number[])[], maxTurnDeg = 12): number[] {
  const out: number[] = []
  const last = path[path.length - 1]
  let u0 = last[last.length - 2]
  let v0 = last[last.length - 1]
  for (const s of path) {
    if (s.length === 6) {
      const pu = [u0, s[0], s[2], s[4]]
      const pv = [v0, s[1], s[3], s[5]]
      // turning of the control polygon bounds the turning of the curve
      let turn = 0
      let prev: [number, number] | null = null
      for (let i = 0; i < 3; i++) {
        const du = pu[i + 1] - pu[i]
        const dv = pv[i + 1] - pv[i]
        const l = Math.hypot(du, dv)
        if (l < 1e-6) continue
        if (prev) turn += Math.acos(Math.max(-1, Math.min(1, (prev[0] * du + prev[1] * dv) / l)))
        prev = [du / l, dv / l]
      }
      const k = Math.max(2, Math.ceil((turn * 180) / Math.PI / maxTurnDeg))
      for (let i = 1; i <= k; i++) {
        const t = i / k
        const r = 1 - t
        const w = [r * r * r, 3 * r * r * t, 3 * r * t * t, t * t * t]
        out.push(w[0] * pu[0] + w[1] * pu[1] + w[2] * pu[2] + w[3] * pu[3], w[0] * pv[0] + w[1] * pv[1] + w[2] * pv[2] + w[3] * pv[3])
      }
    } else out.push(s[0], s[1])
    u0 = s[s.length - 2]
    v0 = s[s.length - 1]
  }
  return out
}

/** Curve prisms merged into one mesh (metres). */
export function makeCurvePrisms(prisms: readonly CurvePrism[]): Mesh {
  const meshes = prisms.map((q) => {
    const axis = (k: number) => [0, 1, 2].map((j) => (j === k % 3 ? 1 : 0))
    return makePrism({ o: q.o, x: axis(q.a + 1), n: axis(q.a), d: q.d, l: q.p.map((path) => tessellatePath(path)) })
  })
  const vertices = meshes.reduce((n, m) => n + m.positions.length / 3, 0)
  if (vertices > 65535) throw new Error(`curve prisms: ${vertices} vertices exceed Uint16 indices`)
  const positions = new Float32Array(vertices * 3)
  const indices = new Uint16Array(meshes.reduce((n, m) => n + m.indices.length, 0))
  let pv = 0
  let pi = 0
  for (const m of meshes) {
    positions.set(m.positions, pv * 3)
    for (let i = 0; i < m.indices.length; i++) indices[pi + i] = m.indices[i] + pv
    pv += m.positions.length / 3
    pi += m.indices.length
  }
  return { positions, indices }
}

/**
 * A decimated CAD mesh with its own vertex at every sharp edge (faces meeting at more than `creaseDeg`): the
 * renderer averages normals over shared vertices, which would round off the edges of a funnel or a plate. Costs no
 * flash - the vertices are split at run time.
 */
export function splitCreases(mesh: Mesh, creaseDeg = 40): Mesh {
  const p = mesh.positions
  const idx = mesh.indices
  const cos = Math.cos((creaseDeg * Math.PI) / 180)
  const triCount = idx.length / 3
  const fn = new Float32Array(triCount * 3)
  for (let t = 0; t < triCount; t++) {
    const [a, b, c] = [idx[t * 3] * 3, idx[t * 3 + 1] * 3, idx[t * 3 + 2] * 3]
    const u = [p[b] - p[a], p[b + 1] - p[a + 1], p[b + 2] - p[a + 2]]
    const v = [p[c] - p[a], p[c + 1] - p[a + 1], p[c + 2] - p[a + 2]]
    const n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]]
    const l = Math.hypot(n[0], n[1], n[2]) || 1
    fn.set([n[0] / l, n[1] / l, n[2] / l], t * 3)
  }
  // per vertex: its corners grouped by face normal; each group gets its own copy of the vertex
  const corners: number[][] = Array.from({ length: p.length / 3 }, () => [])
  for (let k = 0; k < idx.length; k++) corners[idx[k]].push(k)
  const positions: number[] = []
  const indices = new Uint16Array(idx.length)
  corners.forEach((list, vtx) => {
    const groups: { n: number[]; id: number }[] = []
    for (const k of list) {
      const t = Math.floor(k / 3)
      const n = [fn[t * 3], fn[t * 3 + 1], fn[t * 3 + 2]]
      let g = groups.find((q) => q.n[0] * n[0] + q.n[1] * n[1] + q.n[2] * n[2] > cos)
      if (!g) {
        g = { n, id: positions.length / 3 }
        groups.push(g)
        positions.push(p[vtx * 3], p[vtx * 3 + 1], p[vtx * 3 + 2])
      }
      indices[k] = g.id
    }
  })
  if (positions.length / 3 > 65535) throw new Error(`splitCreases: ${positions.length / 3} vertices exceed Uint16 indices`)
  return { positions: new Float32Array(positions), indices }
}
