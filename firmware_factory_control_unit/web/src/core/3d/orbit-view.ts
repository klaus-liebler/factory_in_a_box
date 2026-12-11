// Orbit/pan/zoom camera with click targets, shared by the device views (weighing transmitter, IO-Link sensor,
// FU-20): left drag orbits around `center`, right or shift drag pans, the wheel zooms. Click targets are points
// with a radius in the world; the nearest one under the pointer is hit (at least 8 px, so small keys stay
// clickable from afar). World up is Z.

import type { Camera } from './overlay2d.ts'
import { add, clamp, quatLookAt, rotateVec3, sub, type Quat, type Vec3 } from './math.ts'

export interface ClickTarget<T> {
  id: T
  /** world position (called per test, so moving targets follow) */
  pos: () => Vec3
  /** radius in m */
  r: number
}

export interface OrbitPose {
  center: Vec3
  yaw: number
  pitch: number
  dist: number
}

export interface OrbitOptions<T> extends OrbitPose {
  fovYDeg?: number
  pitchMin?: number
  pitchMax?: number
  distMin?: number
  distMax?: number
  /** a target was pressed (down = true) or released (down = false) */
  onPress?: (id: T, down: boolean) => void
  /** the target under the pointer changed (null: none) */
  onHover?: (id: T | null) => void
}

export class OrbitView<T = string> implements OrbitPose {
  center: Vec3
  yaw: number
  pitch: number
  dist: number
  readonly fovY: number
  targets: ClickTarget<T>[] = []
  /** set when the user moved the camera since the last setPose() */
  userMoved = false
  private drag: { x: number; y: number; pan: boolean } | null = null
  private pressed: T | null = null
  private hovered: T | null = null

  constructor(private readonly canvas: HTMLCanvasElement, private readonly o: OrbitOptions<T>) {
    this.center = o.center
    this.yaw = o.yaw
    this.pitch = o.pitch
    this.dist = o.dist
    this.fovY = ((o.fovYDeg ?? 40) * Math.PI) / 180
    canvas.style.touchAction = 'none'
    canvas.addEventListener('contextmenu', (e) => e.preventDefault())
    canvas.addEventListener('pointerdown', (e) => this.down(e))
    canvas.addEventListener('pointermove', (e) => this.move(e))
    canvas.addEventListener('pointerup', () => this.up())
    canvas.addEventListener('pointercancel', () => this.up())
    canvas.addEventListener('wheel', (e) => {
      e.preventDefault()
      this.dist = clamp(this.dist * (1 + e.deltaY * 0.001), o.distMin ?? 0.05, o.distMax ?? 5)
      this.userMoved = true
    }, { passive: false })
  }

  setPose(p: Partial<OrbitPose>) {
    Object.assign(this, p)
    this.userMoved = false
  }

  /** Looks along the direction `dir` (from the eye towards `center`, reversed) so that a w x h area fits. */
  frame(center: Vec3, w: number, h: number, dir: Vec3) {
    const aspect = this.canvas.clientWidth / Math.max(1, this.canvas.clientHeight) || 1
    const vf = this.fovY / 2
    const hf = Math.atan(Math.tan(vf) * aspect)
    const len = Math.hypot(dir[0], dir[1], dir[2])
    this.setPose({
      center,
      yaw: Math.atan2(dir[1], dir[0]),
      pitch: Math.asin(dir[2] / len),
      dist: Math.max(h / 2 / Math.tan(vf), w / 2 / Math.tan(hf)) * 1.08,
    })
  }

  camera(): Camera {
    const cp = Math.cos(this.pitch)
    const eye = add(this.center, [Math.cos(this.yaw) * cp * this.dist, Math.sin(this.yaw) * cp * this.dist, Math.sin(this.pitch) * this.dist])
    return { pose: { pos: eye, quat: quatLookAt(eye, this.center, [0, 0, 1]) }, fovY: this.fovY }
  }

  /** Screen position (CSS px) and pixels per metre of a world point; null behind the camera. */
  project(p: Vec3): [number, number, number] | null {
    const cam = this.camera().pose
    const inv: Quat = [-cam.quat[0], -cam.quat[1], -cam.quat[2], cam.quat[3]]
    const l = rotateVec3(inv, sub(p, cam.pos))
    const z = -l[2]
    if (z < 0.01) return null
    const W = this.canvas.clientWidth, H = this.canvas.clientHeight
    const f = H / 2 / Math.tan(this.fovY / 2)
    return [W / 2 + (l[0] * f) / z, H / 2 - (l[1] * f) / z, f / z]
  }

  /** The click target under the pointer, if any. */
  hit(e: { clientX: number; clientY: number }): T | null {
    const r = this.canvas.getBoundingClientRect()
    const x = e.clientX - r.left, y = e.clientY - r.top
    let best: T | null = null, bestD = Infinity
    for (const t of this.targets) {
      const s = this.project(t.pos())
      if (!s) continue
      const d = Math.hypot(s[0] - x, s[1] - y)
      if (d < Math.max(8, t.r * s[2]) && d < bestD) {
        best = t.id
        bestD = d
      }
    }
    return best
  }

  private down(e: PointerEvent) {
    const t = e.button === 0 ? this.hit(e) : null
    this.canvas.setPointerCapture(e.pointerId)
    if (t !== null) {
      this.pressed = t
      this.o.onPress?.(t, true)
      return
    }
    this.drag = { x: e.clientX, y: e.clientY, pan: e.button !== 0 || e.shiftKey }
  }

  private up() {
    if (this.pressed !== null) this.o.onPress?.(this.pressed, false)
    this.pressed = null
    this.drag = null
  }

  private move(e: PointerEvent) {
    if (!this.drag) {
      if (this.pressed !== null) return
      const t = this.hit(e)
      this.canvas.style.cursor = t !== null ? 'pointer' : 'grab'
      if (t !== this.hovered) {
        this.hovered = t
        this.o.onHover?.(t)
      }
      return
    }
    const dx = e.clientX - this.drag.x, dy = e.clientY - this.drag.y
    this.drag.x = e.clientX
    this.drag.y = e.clientY
    this.userMoved = true
    if (!this.drag.pan) {
      this.yaw -= dx * 0.008
      this.pitch = clamp(this.pitch + dy * 0.008, this.o.pitchMin ?? -1.5, this.o.pitchMax ?? 1.5)
      return
    }
    const cam = this.camera().pose
    const wpp = (2 * this.dist * Math.tan(this.fovY / 2)) / Math.max(1, this.canvas.clientHeight)
    const right = rotateVec3(cam.quat, [1, 0, 0]), up = rotateVec3(cam.quat, [0, 1, 0])
    this.center = add(this.center, [
      (-right[0] * dx + up[0] * dy) * wpp,
      (-right[1] * dx + up[1] * dy) * wpp,
      (-right[2] * dx + up[2] * dy) * wpp,
    ])
  }
}
