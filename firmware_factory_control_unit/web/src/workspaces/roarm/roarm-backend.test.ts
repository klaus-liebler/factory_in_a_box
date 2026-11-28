// @vitest-environment happy-dom
import { afterEach, describe, expect, it } from 'vitest'
import { MockRoArmBackend } from './roarm-backend.ts'
import { clearance, wireAnglesToChain, setCollisionProtection, D_STOP_M } from './3d/collision.ts'

// The mock backend applies the collision speed scaling to its trackers (collision.ts): moving towards the
// structure it slows down and halts in front of a hard box instead of driving into it.
const deg = (d: number[]) => d.map((v) => (v * Math.PI) / 180)
const hardDistance = (rad: readonly number[]) => clearance(wireAnglesToChain(rad)).hard.distanceM
const toCentiDeg = (d: number[]) => d.map((v) => Math.round(v * 100))

describe('MockRoArmBackend collision', () => {
  let backend: MockRoArmBackend | null = null
  afterEach(() => {
    backend?.dispose()
    setCollisionProtection(true)
  })

  function tick(b: MockRoArmBackend, seconds: number): void {
    const step = (b as unknown as { tickWithCollision(dt: number): void }).tickWithCollision.bind(b)
    for (let t = 0; t < seconds; t += 0.01) step(0.01)
  }
  const current = (b: MockRoArmBackend) => (b as unknown as { tracker: { currentRad: number[] } }).tracker.currentRad

  it('halts in front of a hard box instead of driving into it', () => {
    const start = deg([90, 34, 86, 57, 0, 0])
    const goal = [180, 34, 86, 57, 0, 0] // link3 into the lift (fahrstuhl), see collision-test-vectors.json "back"
    expect(hardDistance(start)).toBeGreaterThan(D_STOP_M)
    expect(hardDistance(deg(goal))).toBeLessThan(0)
    backend = new MockRoArmBackend(start)
    backend.setJointMoveTargetCentiDeg(toCentiDeg(goal), 60)
    tick(backend, 5)
    const d = hardDistance(current(backend))
    expect(d).toBeGreaterThan(0)
    expect(d).toBeLessThan(0.06)
    expect(backend.collisionSpeedScale).toBe(0)
    expect(current(backend)[0]).toBeLessThan(Math.PI) // did not arrive
  })

  it('moves away from the structure again at full speed', () => {
    const start = deg([90, 34, 86, 57, 0, 0])
    backend = new MockRoArmBackend(start)
    backend.setJointMoveTargetCentiDeg(toCentiDeg([180, 34, 86, 57, 0, 0]), 60)
    tick(backend, 5) // halted in front of the lift, see above
    const haltedAt = current(backend)[0]
    backend.setJointMoveTargetCentiDeg(toCentiDeg([90, 34, 86, 57, 0, 0]), 60)
    tick(backend, 0.3)
    expect(backend.collisionSpeedScale).toBe(1)
    expect(current(backend)[0]).toBeLessThan(haltedAt - 0.05)
  })

  it('refuses a jog target inside the structure', () => {
    const start = deg([90, 34, 86, 57, 0, 0])
    backend = new MockRoArmBackend(start)
    backend.setJointJogTargetCentiDeg(toCentiDeg([180, 34, 86, 57, 0, 0]))
    expect(current(backend)[0]).toBeCloseTo(Math.PI / 2, 6)
  })

  // "Schutz / Aus" switch: protection deliberately off -> no refusal, no slowing, no halt.
  it('accepts a jog target inside the structure with protection off', () => {
    backend = new MockRoArmBackend(deg([90, 34, 86, 57, 0, 0]))
    setCollisionProtection(false)
    backend.setJointJogTargetCentiDeg(toCentiDeg([180, 34, 86, 57, 0, 0]))
    expect(current(backend)[0]).toBeCloseTo(Math.PI, 6)
  })

  it('drives through the structure with protection off', () => {
    backend = new MockRoArmBackend(deg([90, 34, 86, 57, 0, 0]))
    setCollisionProtection(false)
    backend.setJointMoveTargetCentiDeg(toCentiDeg([180, 34, 86, 57, 0, 0]), 60)
    tick(backend, 5)
    expect(current(backend)[0]).toBeCloseTo(Math.PI, 3)
    expect(backend.collisionSpeedScale).toBe(1)
    expect(hardDistance(current(backend))).toBeLessThan(0) // really inside - only the warning shows it
  })
})
