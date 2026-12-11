import { describe, expect, it } from 'vitest'
import vectors from './collision-test-vectors.json'
import {
  CAPSULES,
  CAPSULE_MARGIN_M,
  D_SLOW_M,
  D_STOP_M,
  S_MIN,
  capsuleSegments,
  checkJointPath,
  clearance,
  pointBoxDistance,
  segmentBoxDistance,
  speedScale,
  warningLevel,
  wireAnglesToChain,
} from './collision.ts'
import { COLLISION_BOXES } from './factory-data.ts'
import { MESHES } from './robot-data.ts'
import type { Vec3 } from '../../../core/3d/math.ts'

describe('collision constants', () => {
  it('match the test vectors (shared with the C++ port)', () => {
    expect(D_SLOW_M).toBe(vectors.constants.dSlowM)
    expect(D_STOP_M).toBe(vectors.constants.dStopM)
    expect(S_MIN).toBe(vectors.constants.sMin)
    expect(CAPSULE_MARGIN_M).toBe(vectors.constants.capsuleMarginM)
  })
})

describe('segmentBoxDistance', () => {
  for (const v of vectors.segmentBox) {
    it(v.comment, () => {
      expect(segmentBoxDistance(v.a as Vec3, v.b as Vec3, v.center as Vec3, v.size as Vec3)).toBeCloseTo(v.distance, 9)
      // symmetric in the segment direction
      expect(segmentBoxDistance(v.b as Vec3, v.a as Vec3, v.center as Vec3, v.size as Vec3)).toBeCloseTo(v.distance, 9)
    })
  }

  it('is never larger than the endpoint distances', () => {
    const c: Vec3 = [0.1, -0.2, 0.3]
    const s: Vec3 = [0.05, 0.1, 0.02]
    for (let i = 0; i < 200; i++) {
      const a: Vec3 = [Math.sin(i) * 0.5, Math.cos(i * 1.3) * 0.5, Math.sin(i * 0.7) * 0.5]
      const b: Vec3 = [Math.cos(i * 2.1) * 0.5, Math.sin(i * 0.4) * 0.5, Math.cos(i) * 0.5]
      const d = segmentBoxDistance(a, b, c, s)
      expect(d).toBeLessThanOrEqual(Math.min(pointBoxDistance(a, c, s), pointBoxDistance(b, c, s)) + 1e-12)
      // brute force along the segment
      let brute = Infinity
      for (let k = 0; k <= 2000; k++) {
        const t = k / 2000
        brute = Math.min(brute, pointBoxDistance([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t], c, s))
      }
      expect(d).toBeLessThanOrEqual(brute + 1e-12)
      expect(brute - d).toBeLessThan(1e-3)
    }
  })
})

describe('speedScale', () => {
  for (const v of vectors.speedScale) {
    it(v.comment, () => {
      expect(speedScale(v.dNow, v.dNext, v.soft)).toBeCloseTo(v.scale, 12)
    })
  }
})

describe('robot capsules', () => {
  // Radii must enclose the link meshes (robot-data.ts) around their segments plus the margin, and not much more.
  function hull(mesh: string, a: Vec3, b: Vec3, minX = -Infinity): number {
    const p = MESHES[mesh].positions
    const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]]
    const l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
    let r = 0
    for (let i = 0; i < p.length; i += 3) {
      if (p[i] < minX) continue
      const v = [p[i] - a[0], p[i + 1] - a[1], p[i + 2] - a[2]]
      const t = l2 > 0 ? Math.max(0, Math.min(1, (v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / l2)) : 0
      r = Math.max(r, Math.hypot(v[0] - t * d[0], v[1] - t * d[1], v[2] - t * d[2]))
    }
    return r
  }
  const cases: [string, string, number?][] = [
    ['base', 'link1'],
    ['link2', 'link2', 0.045], // shoulder bracket (x < 45 mm) is covered by the base capsule
    ['link3', 'link3'],
    ['wrist', 'link4'],
  ]
  for (const [name, mesh, minX] of cases) {
    it(`${name} encloses ${mesh} + margin`, () => {
      const c = CAPSULES.find((k) => k.name === name)!
      const h = hull(mesh, c.a, c.b, minX)
      expect(c.radius).toBeGreaterThanOrEqual(h + CAPSULE_MARGIN_M)
      expect(c.radius).toBeLessThan(h + CAPSULE_MARGIN_M + 0.001)
    })
  }
  it('has 6 capsules', () => {
    expect(CAPSULES.map((c) => c.name)).toEqual(['base', 'link2', 'link3', 'wrist', 'cup', 'cube'])
  })
})

describe('clearance against the factory (reference poses)', () => {
  for (const p of vectors.poses) {
    it(p.name, () => {
      const angles = wireAnglesToChain(p.jointsRad)
      const segs = capsuleSegments(angles)
      p.capsules.forEach((c, i) => {
        expect(segs[i].capsule.name).toBe(c.name)
        c.a.forEach((v, j) => expect(segs[i].a[j]).toBeCloseTo(v, 6))
        c.b.forEach((v, j) => expect(segs[i].b[j]).toBeCloseTo(v, 6))
      })
      const r = clearance(angles)
      expect(r.hard.distanceM).toBeCloseTo(p.hard.distanceM, 6)
      expect(r.hard.capsule).toBe(p.hard.capsule)
      expect(r.hard.box?.name).toBe(p.hard.box)
      if (p.soft.distanceM === null) expect(r.soft.distanceM).toBe(Infinity)
      else expect(r.soft.distanceM).toBeCloseTo(p.soft.distanceM, 6)
      expect(r.soft.box?.name ?? null).toBe(p.soft.box)
    })
  }

  it('ignores the base on its own plate and frame', () => {
    const r = clearance(wireAnglesToChain([0, 0.6, 1.5, 1, 0, 0]))
    expect(r.hard.capsule).not.toBe('base')
  })

  it('treats soft boxes as hard for the arm links, soft only for the tool', () => {
    const soft = COLLISION_BOXES.filter((b) => b.soft)
    expect(soft.map((b) => b.part).sort()).toEqual(['conveyor', 'separator'])
    // rest pose: link3 passes through the chute end (soft box) -> counts as hard for link3
    const rest = vectors.poses.find((p) => p.name === 'rest')!
    const r = clearance(wireAnglesToChain(rest.jointsRad))
    expect(r.hard.capsule).toBe('link3')
    expect(r.hard.box?.soft).toBe(true)
    expect(warningLevel(r.hard)).toBe('stop')
    expect(warningLevel(r.soft)).not.toBe('stop') // the tool on a soft box: never 'stop'
  })
})

describe('checkJointPath', () => {
  it('flags a path that passes through the structure', () => {
    // swinging the stretched arm from the front (free) through the sorting mechanism side
    const from = [0, 0, 1.5, 0, 0, 0]
    const to = [0, 0, 0, 0, 0, 0]
    const r = checkJointPath(from, to)
    expect(r.level).toBe('stop')
    expect(r.minDistanceM).toBeLessThan(D_STOP_M)
  })

  it('passes a short move in free space', () => {
    const pose = [Math.PI / 2, 0.6, 1.5, 1, 0, 0]
    const r = checkJointPath(pose, pose.map((v, i) => (i === 4 ? v + 0.5 : v)))
    expect(r.level).toBe('ok')
  })
})
