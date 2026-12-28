import { describe, expect, it } from 'vitest'
import { COLLISION_BOXES, FACTORY_BOX_PARTS, FACTORY_CURVE_PARTS, FACTORY_MESH_PARTS, ROBOT_SEAT_Z_M } from './factory-data.ts'
import { MESHES } from './robot-data.ts'
import { makeBoxes, makeCurvePrisms, splitCreases, tessellatePath } from '../../../core/3d/primitives.ts'
import type { Mesh } from '../../../core/3d/primitives.ts'

// Every factory part as the mesh the 3D view draws: mesh parts as they are, the others built from their boxes
// or curve prisms.
const partMeshes: { name: string; mesh: Mesh }[] = [
  ...FACTORY_MESH_PARTS.map((p) => ({ name: p.name, mesh: p.mesh })),
  ...FACTORY_BOX_PARTS.map((p) => ({ name: p.name, mesh: makeBoxes(p.boxes) })),
  ...FACTORY_CURVE_PARTS.map((p) => ({ name: p.name, mesh: makeCurvePrisms(p.prisms) })),
]

function bounds(p: ArrayLike<number>): { min: number[]; max: number[] } {
  const min = [Infinity, Infinity, Infinity]
  const max = [-Infinity, -Infinity, -Infinity]
  for (let i = 0; i < p.length; i += 3)
    for (let j = 0; j < 3; j++) {
      min[j] = Math.min(min[j], p[i + j])
      max[j] = Math.max(max[j], p[i + j])
    }
  return { min, max }
}

// The generated factory model must sit where the robot stands: the measured servo seat (factory-scene.json
// robotBase) is mapped onto the lowest point of the rendered robot, so the arm neither sticks in its mounting
// plate nor floats above it.
describe('factory-data', () => {
  it('maps the servo seat onto the lowest point of link1', () => {
    const p = MESHES.link1.positions
    let minZ = Infinity
    for (let i = 2; i < p.length; i += 3) minZ = Math.min(minZ, p[i])
    expect(ROBOT_SEAT_Z_M).toBeCloseTo(minZ, 6)
  })

  it('keeps every factory part out of the turntable volume of the robot', () => {
    const r = 0.03 // turntable ring radius is about 27 mm (link1 mesh)
    for (const part of partMeshes) {
      const p = part.mesh.positions
      for (let i = 0; i < p.length; i += 3) {
        const inside = Math.hypot(p[i], p[i + 1]) < r && p[i + 2] > ROBOT_SEAT_Z_M + 0.0005 && p[i + 2] < 0.05
        expect(inside, `${part.name} vertex ${i / 3}`).toBe(false)
      }
    }
  })

  it('puts the RoArm mounting plate below the robot', () => {
    const plate = partMeshes.find((m) => m.name === 'roarmPlatte')
    expect(plate).toBeDefined()
    let maxZ = -Infinity
    const p = plate!.mesh.positions
    for (let i = 2; i < p.length; i += 3) maxZ = Math.max(maxZ, p[i])
    expect(maxZ).toBeLessThanOrEqual(ROBOT_SEAT_Z_M)
    expect(maxZ).toBeGreaterThan(ROBOT_SEAT_Z_M - 0.01)
  })

  it('describes the Item frame as boxes of real profile size', () => {
    const frame = FACTORY_BOX_PARTS.find((b) => b.name === 'itemGestell')
    expect(frame).toBeDefined()
    expect(frame!.boxes.length).toBeGreaterThanOrEqual(12)
    for (const b of frame!.boxes) {
      const sorted = [...b.size].sort((x, y) => x - y)
      expect(sorted[0]).toBeGreaterThanOrEqual(0.015) // nothing smaller than a profile
      expect(sorted[2]).toBeGreaterThan(sorted[1]) // elongated
    }
  })

  it('merges boxes into one mesh', () => {
    const m = makeBoxes([
      { center: [1, 0, 0], size: [2, 2, 2] },
      { center: [0, 0, 5], size: [1, 1, 1] },
    ])
    expect(m.positions.length).toBe(2 * 24 * 3)
    expect(m.indices.length).toBe(72)
    expect(Math.max(...m.indices)).toBe(47)
    expect(m.positions[0]).toBe(2) // +X face of the first box
  })

  it('builds the prismatic parts from curve outlines, only the separator and the elevator funnel as meshes', () => {
    expect(FACTORY_MESH_PARTS.map((p) => p.name)).toEqual(['fahrstuhl.1', 'separator'])
    expect(FACTORY_BOX_PARTS.map((p) => p.name)).toEqual(['itemGestell'])
    expect(FACTORY_CURVE_PARTS.map((p) => p.name).sort()).toEqual(
      ['conveyor', 'doppelzylinder', 'fahrstuhl', 'roarmPlatte', 'sortierMechanismus', 'universalBridge', 'ventilhalter'],
    )
  })

  // The collision boxes come straight from the STL (sampled surface), the curve prisms from its cross-sections:
  // both must cover the same space, or the extrusion lost or invented material. A body drawn as a mesh instead
  // (name "<part>.<body>") counts to its part.
  it('gives every curve part the extent of its STL (its collision boxes)', () => {
    for (const part of FACTORY_CURVE_PARTS) {
      const bodies = FACTORY_MESH_PARTS.filter((m) => m.name.startsWith(`${part.name}.`)).map((m) => m.mesh.positions)
      const mesh = bounds([...makeCurvePrisms(part.prisms).positions, ...bodies.flatMap((b) => [...b])])
      const boxes = COLLISION_BOXES.filter((b) => b.part === part.name)
      const min = [0, 1, 2].map((j) => Math.min(...boxes.map((b) => b.center[j] - b.size[j] / 2)))
      const max = [0, 1, 2].map((j) => Math.max(...boxes.map((b) => b.center[j] + b.size[j] / 2)))
      for (let j = 0; j < 3; j++) {
        expect(Math.abs(mesh.min[j] - min[j]), `${part.name} min ${'xyz'[j]}`).toBeLessThan(0.002)
        expect(Math.abs(mesh.max[j] - max[j]), `${part.name} max ${'xyz'[j]}`).toBeLessThan(0.002)
      }
    }
  })
})

describe('curve prisms', () => {
  // a circle of radius 10 as four quarter cubics (k = 0.5523 is the usual circle approximation)
  const k = 10 * 0.5523
  const circle = [
    [10, k, k, 10, 0, 10],
    [-k, 10, -10, k, -10, 0],
    [-10, -k, -k, -10, 0, -10],
    [k, -10, 10, -k, 10, 0],
  ]

  it('tessellates cubics into a smooth polyline on the curve', () => {
    const pts = tessellatePath(circle)
    expect(pts.length / 2).toBeGreaterThanOrEqual(28) // 90 degrees per cubic in steps of at most 12 degrees
    for (let i = 0; i < pts.length; i += 2) expect(Math.hypot(pts[i], pts[i + 1])).toBeCloseTo(10, 1)
  })

  it('keeps straight segments as they are', () => {
    expect(tessellatePath([[10, 0], [10, 5], [0, 5], [0, 0]])).toEqual([10, 0, 10, 5, 0, 5, 0, 0])
  })

  it('extrudes along its axis from the origin (mm in, m out), outline along the next two axes', () => {
    // a = 0: extruded along x, outline u along y, v along z
    const m = makeCurvePrisms([{ a: 0, o: [100, 200, 300], d: 50, p: [[[20, 0], [20, 10], [0, 10], [0, 0]]] }])
    const b = bounds(m.positions)
    expect(b.min.map((v) => +v.toFixed(6))).toEqual([0.1, 0.2, 0.3])
    expect(b.max.map((v) => +v.toFixed(6))).toEqual([0.15, 0.22, 0.31])
  })

  it('cuts holes out of the caps', () => {
    const square = [[30, -30], [30, 30], [-30, 30], [-30, -30]]
    const hole = [
      [10, -k, k, -10, 0, -10],
      [-k, -10, -10, -k, -10, 0],
      [-10, k, -k, 10, 0, 10],
      [k, 10, 10, k, 10, 0],
    ] // the same circle clockwise
    const solid = makeCurvePrisms([{ a: 2, o: [0, 0, 0], d: 10, p: [square] }])
    const holed = makeCurvePrisms([{ a: 2, o: [0, 0, 0], d: 10, p: [square, hole] }])
    expect(holed.indices.length).toBeGreaterThan(solid.indices.length)
    // no cap triangle covers the centre of the hole
    const p = holed.positions
    for (let t = 0; t < holed.indices.length; t += 3) {
      const [a, b, c] = [0, 1, 2].map((q) => holed.indices[t + q] * 3)
      if (p[a + 2] !== p[b + 2] || p[b + 2] !== p[c + 2]) continue // side faces
      const cross = (i: number, j: number) => p[i] * p[j + 1] - p[i + 1] * p[j]
      const s1 = cross(a, b) > 0
      const s2 = cross(b, c) > 0
      const s3 = cross(c, a) > 0
      expect(s1 === s2 && s2 === s3, `cap triangle ${t / 3} covers the hole centre`).toBe(false)
    }
  })
})

describe('splitCreases', () => {
  // two triangles sharing the edge 1-2, folded by 90 degrees
  const folded = { positions: new Float32Array([0, 0, 0, 1, 0, 0, 1, 1, 0, 1, 1, 1]), indices: new Uint16Array([0, 1, 2, 1, 3, 2]) }

  it('gives the two faces of a sharp edge their own vertices', () => {
    const m = splitCreases(folded)
    expect(m.positions.length / 3).toBe(6) // the shared edge's two vertices are doubled
    expect(m.indices.length).toBe(6)
  })

  it('keeps vertices shared across a gentle bend', () => {
    const flat = { positions: new Float32Array([0, 0, 0, 1, 0, 0, 1, 1, 0, 2, 1, 0.1]), indices: new Uint16Array([0, 1, 2, 1, 3, 2]) }
    expect(splitCreases(flat).positions.length / 3).toBe(4)
  })
})
