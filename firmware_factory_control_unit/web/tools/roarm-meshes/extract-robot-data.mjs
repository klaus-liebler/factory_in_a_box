// One-off offline tool: writes src/workspaces/roarm/3d/robot-data.ts, the plain-data TS module the web app
// imports at build time - the RoArm-M3 links as primitives (robot-primitives.json, made from the CAD model by
// step-to-primitives.py) and the URDF joint data (hand-transcribed from source-assets/roarm_m3.urdf below). The
// app builds the link meshes from the primitives at load time (primitives.ts makePlacedParts): no STL/URDF
// parsing and no stored meshes.
//
// Run with: node tools/roarm-meshes/extract-robot-data.mjs

import { readFileSync, writeFileSync } from 'node:fs'
import { fileURLToPath } from 'node:url'
import { dirname, join } from 'node:path'

const __dirname = dirname(fileURLToPath(import.meta.url))
const PRIMITIVES_FILE = join(__dirname, 'robot-primitives.json')
const OUT_FILE = join(__dirname, '../../src/workspaces/roarm/3d/robot-data.ts')

function round(arr, digits = 5) {
  const f = 10 ** digits
  return arr.map((v) => Math.round(v * f) / f)
}

// link5 (Waveshare's mount plate for the pinch gripper) and the gripper are not rendered - this arm carries a
// vacuum cup instead. The base below the turntable is not rendered either: the arm's turntable sits directly on
// the factory's mounting plate. step-to-primitives.py only describes link1..link4.
const primitives = JSON.parse(readFileSync(PRIMITIVES_FILE, 'utf8'))
const LINKS = Object.keys(primitives.placements)
for (const link of LINKS) console.log(`${link}: ${primitives.placements[link].length} parts placed`)

// --- kinematic chain (hand-transcribed from roarm_m3.urdf) ---------------
// Serial chain only: world -> base_link -> link1 -> ... -> link5 -> hand_tcp.
// The gripper_link branch is dropped (this arm carries a vacuum cup instead of
// Waveshare's pinch gripper); hand_tcp instead carries a procedural vacuum-cup
// placeholder, generated at runtime, bolted straight onto link5's servo output
// shaft: link5 has no offset/rotation of its own beyond the servo's spin, i.e.
// the tool frame is exactly that servo's own rotated frame.

function quatFromEulerXYZ(roll, pitch, yaw) {
  const half = (a) => [Math.sin(a / 2), Math.cos(a / 2)]
  const [sx, cx] = half(roll)
  const [sy, cy] = half(pitch)
  const [sz, cz] = half(yaw)
  const mul = (a, b) => [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ]
  const qx = [sx, 0, 0, cx]
  const qy = [0, sy, 0, cy]
  const qz = [0, 0, sz, cz]
  return mul(mul(qz, qy), qx)
}

const segments = [
  {
    // URDF's world_to_base_link origin is [0,0,0.0701] -- that 70.1mm accounts for Waveshare's
    // own base housing, which isn't rendered (no mesh) or physically present on this hardware:
    // this arm's turntable ring is bolted directly to the floor/table, no pedestal underneath.
    // Zeroed here so link1 sits exactly on the floor grid (z=0) instead of visibly floating
    // 70mm above it. Purely a rendering-frame choice -- roarm-kinematics.ts (the backend-
    // authoritative FK/IK used for the actual Pose-mm readout) is untouched, still its own
    // reference frame.
    name: 'base_link',
    mesh: null,
    jointType: 'fixed',
    origin: [0, 0, 0],
    quat: quatFromEulerXYZ(0, 0, 0),
  },
  {
    name: 'link1',
    mesh: 'link1',
    jointType: 'revolute',
    origin: [0, 0, 0],
    quat: quatFromEulerXYZ(0, 0, 0),
    axis: [0, 0, 1],
    limit: [-3.1416, 3.1416],
  },
  {
    name: 'link2',
    mesh: 'link2',
    jointType: 'revolute',
    origin: [0, 0, 0.051959],
    quat: quatFromEulerXYZ(-1.5708, -1.5708, 0),
    axis: [0, 0, 1],
    limit: [-1.5708, 1.5708],
  },
  {
    name: 'link3',
    mesh: 'link3',
    jointType: 'revolute',
    origin: [0.236815, 0.030002, 0],
    quat: quatFromEulerXYZ(0, 0, 1.5708),
    axis: [0, 0, 1],
    limit: [-1, 2.95],
  },
  {
    name: 'link4',
    mesh: 'link4',
    jointType: 'revolute',
    origin: [0, -0.144586, 0],
    quat: quatFromEulerXYZ(0, 0, 0),
    axis: [0, 0, 1],
    limit: [-1.5708, 1.5708],
  },
  {
    name: 'link5',
    mesh: null,
    jointType: 'revolute',
    origin: [0.015147, -0.053653, 0],
    quat: quatFromEulerXYZ(1.5708, 1.5708, 0),
    axis: [0, 0, 1],
    limit: [-3.1416, 3.1416],
  },
]

// --- emit ------------------------------------------------------------

const partEntries = primitives.parts
  .map((p) => `  // ${p.name}\n  ${JSON.stringify(p.prisms)},`)
  .join('\n')
const placementEntries = LINKS.map((link) => `  ${link}: ${JSON.stringify(primitives.placements[link])},`).join('\n')

const segmentEntries = segments
  .map((s) => {
    const fields = [
      `name: ${JSON.stringify(s.name)}`,
      `mesh: ${s.mesh ? JSON.stringify(s.mesh) : 'null'}`,
      `jointType: ${JSON.stringify(s.jointType)}`,
      `origin: ${JSON.stringify(round(s.origin, 6))}`,
      `quat: ${JSON.stringify(round(s.quat, 6))}`,
    ]
    if (s.jointType === 'revolute') {
      fields.push(`axis: ${JSON.stringify(s.axis)}`)
      fields.push(`limit: ${JSON.stringify(s.limit)}`)
    }
    return `  { ${fields.join(', ')} },`
  })
  .join('\n')

const out = `// GENERATED FILE — do not edit by hand.
// Produced by web/tools/roarm-meshes/extract-robot-data.mjs from robot-primitives.json (step-to-primitives.py,
// CAD model ${primitives.source}) and the Waveshare RoArm-M3 URDF joint data.
import type { Vec3, Quat } from './math.ts'
import { makePlacedParts, type PartPlacement, type PrismSpec } from './primitives.ts'

export interface Mesh {
  positions: Float32Array
  indices: Uint16Array
}

export interface Segment {
  name: string
  mesh: string | null
  jointType: 'fixed' | 'revolute'
  origin: Vec3
  quat: Quat
  axis?: Vec3
  limit?: [number, number]
}

// Every distinct part once, as prisms in mm in its own CAD frame (screws: head + shank).
const PARTS: PrismSpec[][] = [
${partEntries}
]

// Where the parts sit in each link's frame: [part, x, y, z (m), qx, qy, qz, qw].
const PLACEMENTS: Record<string, PartPlacement[]> = {
${placementEntries}
}

export const MESHES: Record<string, Mesh> = Object.fromEntries(
  Object.entries(PLACEMENTS).map(([link, placements]) => [link, makePlacedParts(PARTS, placements)]),
)

// Serial kinematic chain, base to tip. base_link's origin already folds in
// the URDF's fixed world_to_base_link joint.
export const CHAIN: Segment[] = [
${segmentEntries}
]
`

writeFileSync(OUT_FILE, out)
console.log(`\nWrote ${OUT_FILE}`)
