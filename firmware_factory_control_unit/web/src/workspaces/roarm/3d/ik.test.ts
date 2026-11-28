import { describe, expect, it } from 'vitest'
import { jointLimitProximities, limitProximity } from './ik.ts'
import { CHAIN } from './robot-data.ts'

// Per-joint limit proximity (colours each link in the 3D view) must agree with the overall value (floor grid).
describe('joint limit proximity', () => {
  it('is 0 in the middle and 1 at the limit of each joint, independently', () => {
    const angles: Record<string, number> = {}
    for (const seg of CHAIN) if (seg.limit) angles[seg.name] = (seg.limit[0] + seg.limit[1]) / 2
    const mid = jointLimitProximities(angles)
    for (const v of Object.values(mid)) expect(v).toBe(0)
    const link3 = CHAIN.find((s) => s.name === 'link3')!
    const atLimit = jointLimitProximities({ ...angles, link3: link3.limit![1] })
    expect(atLimit.link3).toBeCloseTo(1, 6)
    expect(atLimit.link2).toBe(0)
    expect(limitProximity({ ...angles, link3: link3.limit![1] })).toBeCloseTo(1, 6)
  })
})
