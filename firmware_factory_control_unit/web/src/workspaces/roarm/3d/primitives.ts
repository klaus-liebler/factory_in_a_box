import type { Mesh } from './robot-data.ts'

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

/** A box given by center and size, turned by `yaw` (rad, about Z; default 0: axis-aligned). */
export interface BoxSpec {
  center: readonly number[]
  size: readonly number[]
  yaw?: number
}

/**
 * Several boxes merged into ONE mesh - one draw call for a whole frame of Item profiles or a factory part built
 * from boxes (see FACTORY_BOX_PARTS in factory-data.ts) instead of one part per box.
 */
export function makeBoxes(boxes: readonly BoxSpec[]): Mesh {
  const positions = new Float32Array(boxes.length * 24 * 3)
  const indices = new Uint16Array(boxes.length * 36)
  boxes.forEach((b, i) => {
    const box = makeBox(b.size[0], b.size[1], b.size[2])
    const c = Math.cos(b.yaw ?? 0)
    const s = Math.sin(b.yaw ?? 0)
    for (let v = 0; v < 24; v++) {
      const [x, y, z] = [box.positions[v * 3], box.positions[v * 3 + 1], box.positions[v * 3 + 2]]
      const o = (i * 24 + v) * 3
      positions[o] = c * x - s * y + b.center[0]
      positions[o + 1] = s * x + c * y + b.center[1]
      positions[o + 2] = z + b.center[2]
    }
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
