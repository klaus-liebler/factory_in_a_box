// 3D model of the RoArm-M3 based on the real Waveshare URDF meshes (see web/tools/roarm-meshes/;
// robot-data.ts is generated - origin and decimation are documented there) instead of a model built
// programmatically from primitives. IK, gizmo (Canvas2D overlay above the WebGL canvas) and the
// orbit/pan/dolly camera are a direct port of the prototype the user had already validated,
// C:\repos\playground\robot_ui_programmatic (kinematics/IK) and C:\repos\playground\robot_ui (mesh rendering,
// vacuum suction cup end effector - the real hardware carries a simple vacuum suction cup instead of the
// mechanical gripper, see makeVacuumCup() in primitives.ts).
//
// Unlike the old primitive-based model, the IK now runs on the client (roarm3d/ik.ts, closed-form,
// non-iterative 3R planar solution): the gizmo drags a target (position + tilt sum or roll), every frame
// solveIK() solves against it afresh and returns the full joint angles of the chain. The caller
// (roarm-teach-app.ts) only gets finished angles via onJointAnglesPreview() (rad, directly compatible with
// the convention of roarm-kinematics.ts - same link lengths, same Z-up axis, only m instead of mm) - no scene
// unit conversion needed any more (the old SCENE_UNITS_PER_MM/sceneDeltaToKinematicsMm approximation with its
// documented 10-15% error is gone completely). Actually executing the movement stays the job of the backend
// (firmware or mock) - the gizmo drag is still only an input method, not the authority over the exact
// position.
import { JOINT_COUNT } from './roarm-kinematics.ts'
import type { Vec3, Pose, Quat } from '../../core/3d/math.ts'
import { add, clamp, quatFromAxisAngle, quatLookAt, quatMultiply, rotateVec3, sub, transformPoint } from '../../core/3d/math.ts'
import { CHAIN, MESHES } from './3d/robot-data.ts'
import { defaultAngles, forwardKinematics, type JointAngles } from './3d/kinematics.ts'
import { solveIK, tiltSum, limitProximity, jointLimitProximities } from './3d/ik.ts'
import { Renderer as Overlay2D, makeGrid, type Camera as AppCamera } from '../../core/3d/overlay2d.ts'
import { SceneRenderer, type PartHandle } from '../../core/3d/scene-renderer.ts'
import { Gizmo } from './3d/gizmo.ts'
import { makeVacuumCup, VACUUM_CUP_TIP_OFFSET_M, makeBox, makeBoxes, makeCapsule, makeCurvePrisms, TRANSPORTED_CUBE_SIZE_M, type Mesh } from '../../core/3d/primitives.ts'
import { CAPSULES, D_SLOW_M, D_STOP_M, clearance, warningLevel, setCollisionProtection, isCollisionProtectionEnabled, type ClearanceResult } from './3d/collision.ts'
import { COLLISION_BOXES } from './3d/factory-data.ts'
import { FACTORY_BOX_PARTS, FACTORY_CURVE_PARTS, FACTORY_MESH_PARTS } from './3d/factory-data.ts'
import { createViewCube, type ViewCubeHandle } from './3d/view-cube.ts'
import { createToggleSwitch } from './3d/toggle-switch.ts'

// While dragging freely, the camera may stand almost (but not exactly) vertical - at exactly 90 degrees the
// cross product of quatLookAt() with the world up vector becomes singular. The same limit as the top/bottom
// views of the ViewCube (view-cube.ts), so that a click on "top"/"bottom" reaches a pitch that could also be
// reached by mouse drag (and the following drag does not suddenly hang at the clamp).
const MAX_ORBIT_PITCH = (Math.PI / 2) * 0.999

// See releasedTarget in createRoArm3DView(). The tolerance covers the centiDeg rounding of the wire format;
// the timeout is the emergency exit in case the backend never reaches the target (e.g. clamped differently) -
// then the reported actual pose takes over as before.
const RELEASE_HOLD_TOLERANCE_RAD = (1 * Math.PI) / 180
const RELEASE_HOLD_TIMEOUT_MS = 5000

// Local offset from the origin of link5 (mounting point) to the suction cup tip, along link5's own Z axis -
// the gizmo/IK target must sit at the tip (the point that touches a workpiece), not at the shaft output.
// solveIK() still expects the origin position of link5, hence the conversion back and forth in
// syncTargetToRobot() and before every solveIK() call during a drag.
const TIP_OFFSET_LOCAL: Vec3 = [0, 0, VACUUM_CUP_TIP_OFFSET_M]

function tipTargetToLink5Origin(tipPos: Vec3, quat: Pose['quat']): Vec3 {
  return sub(tipPos, rotateVec3(quat, TIP_OFFSET_LOCAL))
}

// The suction cup "carries" a 2.5cm wooden cube (see primitives.ts) - mainly so that the effect of "roll" is
// visible at all (the cup itself is rotationally symmetric about its own axis). The cube centre sits right at
// the cup tip plus half the edge length (touches the tip instead of penetrating it).
const CARGO_CENTER_OFFSET_LOCAL: Vec3 = [0, 0, VACUUM_CUP_TIP_OFFSET_M + TRANSPORTED_CUBE_SIZE_M / 2]

// Chain segment names <-> wire format index (JOINT_NAMES/JointIndex of roarm-kinematics.ts): link1=Base(0),
// link2=Shoulder(1), link3=Elbow(2), link4=Wrist(3), link5=Roll(4). Gripper(5) has no entry in CHAIN (the
// vacuum cup has no joint axis of its own) and is neither shown nor changed by this view - the caller keeps
// its last known value itself.
const CHAIN_LINK_NAMES = ['link1', 'link2', 'link3', 'link4', 'link5'] as const

function armAnglesToChainAngles(armAnglesRad: readonly number[]): JointAngles {
  const angles: JointAngles = {}
  for (let i = 0; i < CHAIN_LINK_NAMES.length; i++) angles[CHAIN_LINK_NAMES[i]] = armAnglesRad[i] ?? 0
  return angles
}

function chainAnglesToArmAngles(angles: JointAngles): number[] {
  return CHAIN_LINK_NAMES.map((name) => angles[name] ?? 0)
}

export interface RoArm3DCallbacks {
  onDragStart?(): void
  /* Called continuously during a gizmo drag with the 5 IK-solved joint angles (rad, Base..Roll, see
     CHAIN_LINK_NAMES) - the caller merges them into its own 6-element jointAnglesCentiDeg store (the gripper
     channel stays untouched) and sends it to the backend. */
  onJointAnglesPreview?(armAnglesRad: readonly number[]): void
  onDragEnd?(): void
}

export interface RoArm3DHandles {
  /* Full 6-element angle array (rad) as reported by the backend - index 5 (gripper) is ignored (the vacuum
     cup has no animation of its own). */
  setJointAnglesRad(anglesRad: readonly number[]): void
  /* Shows/hides the ghost overlay (last recorded pose); null hides it. */
  setGhostAnglesRad(anglesRad: readonly number[] | null): void
  dispose(): void
}

// --- Material: black powder-coated aluminium (arm meshes) - dielectric/matte, no metallic shine. The vacuum
// cup on the other hand is matte rubber (a different physical material). The ghost deliberately stays neutral
// (visibility matters more than material realism, see GHOST_MATERIAL).
const ARM_COLOR: [number, number, number] = [24, 24, 26]
const ARM_MATERIAL = { metallic: 0.05, roughness: 0.58 }
const CUP_COLOR: [number, number, number] = [35, 35, 38]
const CUP_MATERIAL = { metallic: 0, roughness: 0.8 }
// Blue painted wood (the transported workpiece) - a material of its own, not metal, a bit less rough than
// rubber (painted surface).
const CARGO_COLOR: [number, number, number] = [45, 95, 175]
const CARGO_MATERIAL = { metallic: 0, roughness: 0.5 }
const GHOST_COLOR: [number, number, number] = [51, 148, 255]
const GHOST_OPACITY = 0.25
const GHOST_MATERIAL = { metallic: 0, roughness: 0.6 }

// The floor grid turns yellow, then red towards the motion limit - grey = far from every joint limit, red =
// at the limit or the dragged target is currently unreachable (see limitProximity() and the reachable flag of
// solveIK() in ik.ts). Feedback only, not a hard limit itself - solveIK() already keeps the pose from moving
// beyond the limit.
const GRID_COLOR_NORMAL: [number, number, number] = [90, 92, 98]
const GRID_COLOR_WARN: [number, number, number] = [235, 190, 40]
const GRID_COLOR_LIMIT: [number, number, number] = [220, 60, 50]

// Collision bodies (collision.ts): neutral and see-through when shown via the "Kollision" switch; the nearest
// box and the capsule closest to it turn yellow below D_SLOW_M and red below D_STOP_M (shown even with the
// switch off, so the warning is always visible).
const COLLISION_BODY_COLOR: [number, number, number] = [120, 170, 230]
const COLLISION_BODY_OPACITY = 0.18
const COLLISION_WARN_COLOR: [number, number, number] = [240, 200, 40]
const COLLISION_STOP_COLOR: [number, number, number] = [225, 60, 50]
const COLLISION_HIGHLIGHT_OPACITY = 0.45
const COLLISION_MATERIAL = { metallic: 0, roughness: 0.9 }
// Soft zones (belt top, chute end - where the suction cup may touch down): always shown with the factory.
const SOFT_ZONE_COLOR: [number, number, number] = [60, 185, 95]
const SOFT_ZONE_OPACITY = 0.25

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t
}

// The same yellow -> red scale for an arm link, starting from the arm's own colour: the link of a joint close to
// its limit (jointLimitProximities()) or the link whose capsule is closest to the structure (0.5 = yellow below
// D_SLOW_M, 1 = red below D_STOP_M) - whichever warning is stronger.
function armWarningColor(proximity: number, base: [number, number, number] = ARM_COLOR): [number, number, number] {
  const p = Math.max(0, Math.min(1, proximity))
  const [from, to, t] = p < 0.5 ? [base, GRID_COLOR_WARN, p * 2] : [GRID_COLOR_WARN, GRID_COLOR_LIMIT, (p - 0.5) * 2]
  return [Math.round(lerp(from[0], to[0], t)), Math.round(lerp(from[1], to[1], t)), Math.round(lerp(from[2], to[2], t))]
}

// Capsule (collision.ts) -> chain segment whose link mesh it wraps; cup and cube colour the suction cup.
const CAPSULE_LINK: Record<string, string> = { base: 'link1', link2: 'link2', link3: 'link3', wrist: 'link4', cup: 'cup', cube: 'cup' }

function gridWarningColor(proximity: number): [number, number, number] {
  const p = Math.max(0, Math.min(1, proximity))
  const [from, to, t] = p < 0.5 ? [GRID_COLOR_NORMAL, GRID_COLOR_WARN, p * 2] : [GRID_COLOR_WARN, GRID_COLOR_LIMIT, (p - 0.5) * 2]
  return [Math.round(lerp(from[0], to[0], t)), Math.round(lerp(from[1], to[1], t)), Math.round(lerp(from[2], to[2], t))]
}

interface PartSet {
  parts: { name: string; handle: PartHandle }[]
  cup: PartHandle
  cargo: PartHandle
}

// The curve parts' meshes, built once (bounds and renderer both need them).
let curveMeshes: Mesh[] | null = null
function factoryCurveMeshes(): Mesh[] {
  return (curveMeshes ??= FACTORY_CURVE_PARTS.map((c) => makeCurvePrisms(c.prisms)))
}

// Bounding box of the static factory model (frame profiles, curve parts, mesh parts) in the robot frame, see
// factory-data.ts (generated by web/tools/factory-meshes/extract-factory-data.mjs).
function factoryBounds(): { min: Vec3; max: Vec3 } {
  const min: Vec3 = [Infinity, Infinity, Infinity]
  const max: Vec3 = [-Infinity, -Infinity, -Infinity]
  for (const part of [...FACTORY_BOX_PARTS.map((b) => makeBoxes(b.boxes)), ...factoryCurveMeshes(), ...FACTORY_MESH_PARTS.map((m) => m.mesh)]) {
    const p = part.positions
    for (let i = 0; i < p.length; i += 3)
      for (let j = 0; j < 3; j++) {
        min[j] = Math.min(min[j], p[i + j])
        max[j] = Math.max(max[j], p[i + j])
      }
  }
  if (!Number.isFinite(min[0])) return { min: [0, 0, 0], max: [0, 0, 0] }
  return { min, max }
}

// Camera framing for the whole factory (when it is shown): centre of its bounding box, distance so that the
// box (about 0.75 x 0.19 x 0.55 m) fits the 50 degree field of view at the default orbit angle.
function frameCameraToFactory(bounds: { min: Vec3; max: Vec3 }): { center: Vec3; distance: number } {
  const center: Vec3 = [0, 1, 2].map((j) => (bounds.min[j] + bounds.max[j]) / 2) as Vec3
  const diag = Math.hypot(bounds.max[0] - bounds.min[0], bounds.max[1] - bounds.min[1], bounds.max[2] - bounds.min[2])
  return { center, distance: Math.max(diag * 1.15, 0.3) }
}

function frameCameraToChain(): { center: Vec3; distance: number } {
  const { originPoses } = forwardKinematics(defaultAngles())
  let minZ = Infinity
  let maxZ = -Infinity
  let maxR = 0
  for (const p of originPoses) {
    minZ = Math.min(minZ, p.pos[2])
    maxZ = Math.max(maxZ, p.pos[2])
    maxR = Math.max(maxR, Math.hypot(p.pos[0], p.pos[1]))
  }
  const center: Vec3 = [0, 0, (minZ + maxZ) / 2]
  const distance = Math.max(maxZ - minZ, maxR * 2, 0.3) * 1.9
  return { center, distance }
}

export function createRoArm3DView(container: HTMLElement, callbacks: RoArm3DCallbacks = {}): RoArm3DHandles {
  container.style.position = 'relative'
  container.style.overflow = 'hidden'

  const canvasGl = document.createElement('canvas')
  canvasGl.style.position = 'absolute'
  canvasGl.style.inset = '0'
  // Both canvases get width/height 100 %: a canvas is a replaced element - with only inset:0 and no CSS
  // width/height it is laid out at its INTRINSIC size, i.e. its bitmap size (container size x devicePixelRatio,
  // see resize()). At devicePixelRatio 1 the two agree by chance; on a HiDPI display (dpr 2, Windows scaling
  // 150 %, ...) the canvas became dpr times larger than the container and only its top-left part was visible.
  // Percentages keep the CSS box from CSS alone. (For canvasGl SceneRenderer sets it, its constructor rewrites
  // the canvas style - see there.)
  canvasGl.style.pointerEvents = 'none'
  const canvas2d = document.createElement('canvas')
  canvas2d.style.position = 'absolute'
  canvas2d.style.inset = '0'
  canvas2d.style.width = '100%'
  canvas2d.style.height = '100%'
  canvas2d.style.touchAction = 'none'
  container.appendChild(canvasGl)
  container.appendChild(canvas2d)

  const glRenderer = new SceneRenderer(canvasGl)
  const overlay = new Overlay2D(canvas2d)
  const gizmo = new Gizmo(overlay)
  const vacuumCupMesh = makeVacuumCup()
  const cargoCubeMesh = makeBox(TRANSPORTED_CUBE_SIZE_M, TRANSPORTED_CUBE_SIZE_M, TRANSPORTED_CUBE_SIZE_M)

  // Floor grid as real, depth-tested WebGL geometry (not on the 2D gizmo overlay) - otherwise it always lies
  // IN FRONT of the robot instead of being hidden by it when the robot stands in front of it from the
  // camera's view (confusing for a grid meant to show the floor). The gizmo deliberately stays on the 2D
  // overlay - it must always stay grabbable, even "behind" an arm part, the usual convention in 3D tools.
  // Grid: 1 m square (5 cm steps), centred under the factory instead of the robot - the factory reaches about
  // 0.3 m behind and 0.45 m in front of the robot along X (see factoryBounds()), still inside the 1 m square.
  const bounds = factoryBounds()
  const gridHandle = glRenderer.createLines(
    makeGrid(1.0, 20, (bounds.min[0] + bounds.max[0]) / 2, (bounds.min[1] + bounds.max[1]) / 2),
    GRID_COLOR_NORMAL,
    0.9,
  )

  // Static factory model (frame profiles as boxes, prismatic parts as curve prisms, the separator as a mesh), fixed
  // in the robot frame - created before the arm so it never needs a pose update. Hidden/shown as a whole by the "Fabrik" switch.
  const factoryParts: PartHandle[] = [
    ...FACTORY_BOX_PARTS.map((p) => glRenderer.createPart(makeBoxes(p.boxes), p.color, 1, p.material)),
    ...FACTORY_CURVE_PARTS.map((p, i) => glRenderer.createPart(factoryCurveMeshes()[i], p.color, 1, p.material)),
    ...FACTORY_MESH_PARTS.map((p) => glRenderer.createPart(p.mesh, p.color, 1, p.material)),
  ]
  for (const h of factoryParts) glRenderer.setPose(h, { pos: [0, 0, 0], quat: [0, 0, 0, 1] })
  let factoryVisible = factoryParts.length > 0

  const liveParts = buildLinkedPartSet(glRenderer, vacuumCupMesh, cargoCubeMesh, 1)

  // Collision bodies: one see-through part per box (static) and per capsule (posed with its link every frame).
  // Two parts per body - a neutral one for the "show all" switch and a highlighted one for the warning -
  // because a part's opacity is fixed at creation (see SceneRenderer.createPart()).
  const boxBodies = COLLISION_BOXES.map((b) => {
    const mesh = makeBox(b.size[0], b.size[1], b.size[2])
    const pose = { pos: b.center, quat: [0, 0, 0, 1] as Quat }
    const plain = glRenderer.createPart(mesh, COLLISION_BODY_COLOR, COLLISION_BODY_OPACITY, COLLISION_MATERIAL)
    const hot = glRenderer.createPart(mesh, COLLISION_WARN_COLOR, COLLISION_HIGHLIGHT_OPACITY, COLLISION_MATERIAL)
    glRenderer.setPose(plain, pose)
    glRenderer.setPose(hot, pose)
    glRenderer.setVisible(plain, false)
    glRenderer.setVisible(hot, false)
    return { box: b, plain, hot }
  })
  const capsuleBodies = CAPSULES.map((c) => {
    const mesh = makeCapsule(c.a, c.b, c.radius)
    const plain = glRenderer.createPart(mesh, COLLISION_BODY_COLOR, COLLISION_BODY_OPACITY, COLLISION_MATERIAL)
    const hot = glRenderer.createPart(mesh, COLLISION_WARN_COLOR, COLLISION_HIGHLIGHT_OPACITY, COLLISION_MATERIAL)
    glRenderer.setVisible(plain, false)
    glRenderer.setVisible(hot, false)
    return { capsule: c, plain, hot }
  })
  let collisionBodiesVisible = false
  // Soft zones as their own green see-through boxes, shown together with the factory (not with the hull switch).
  const softZoneParts = COLLISION_BOXES.filter((b) => b.soft).map((b) => {
    const part = glRenderer.createPart(makeBox(b.size[0], b.size[1], b.size[2]), SOFT_ZONE_COLOR, SOFT_ZONE_OPACITY, COLLISION_MATERIAL)
    glRenderer.setPose(part, { pos: b.center, quat: [0, 0, 0, 1] })
    return part
  })
  for (const h of softZoneParts) glRenderer.setVisible(h, factoryVisible)
  // Warning level per link from the collision check (0 / 0.5 yellow / 1 red), see updateCollisionDisplay().
  let collisionLinkProximity: Record<string, number> = {}
  let lastClearance: ClearanceResult | null = null

  // Distance readout (bottom left): nearest capsule-box pair and its clearance in mm.
  const distanceLabel = document.createElement('div')
  distanceLabel.style.cssText =
    'position:absolute;left:8px;bottom:8px;z-index:1;padding:3px 8px;border-radius:6px;font-size:12px;' +
    'background:rgba(255,255,255,0.85);border:1px solid rgba(0,0,0,0.15);color:#33363c;pointer-events:none;'
  container.appendChild(distanceLabel)

  // Shown while the collision protection is switched off (see the "Schutz / Aus" switch).
  const protectionFrame = document.createElement('div')
  protectionFrame.style.cssText =
    'position:absolute;inset:0;z-index:1;border:3px solid rgba(225,60,50,0.9);pointer-events:none;display:none;'
  container.appendChild(protectionFrame)
  const protectionBanner = document.createElement('div')
  protectionBanner.textContent = 'Kollisionsschutz AUS'
  protectionBanner.style.cssText =
    'position:absolute;top:8px;left:50%;transform:translateX(-50%);z-index:1;padding:4px 12px;border-radius:6px;' +
    'background:rgba(225,60,50,0.95);color:#fff;font-size:13px;font-weight:600;pointer-events:none;display:none;'
  container.appendChild(protectionBanner)
  const ghostParts = buildLinkedPartSet(glRenderer, vacuumCupMesh, cargoCubeMesh, GHOST_OPACITY, GHOST_COLOR)
  setPartSetVisible(ghostParts, false)

  let angles: JointAngles = defaultAngles()
  let target: Pose = { pos: [0, 0, 0], quat: [0, 0, 0, 1] }
  let targetTiltSum = 0
  let suppressExternalResync = false // true while a gizmo drag is in progress
  // After release: the pose last sent via onJointAnglesPreview(), until the backend feedback has caught up
  // with it (see setJointAnglesRad()) - otherwise the model jumped back on release to the intermediate pose
  // (following with limited speed) and only then moved to the dragged target again.
  let releasedTarget: number[] | null = null
  let releasedTargetDeadline = 0
  let dragUnreachable = false // letzter solveIK()-Aufruf waehrend eines Drags: reachable=false
  // During a rotate drag frozen to the tip position at drag start (see onPointerDown/onPointerMove) - the
  // pivot MUST be the suction cup tip, not "wherever the last frame ended up", see the comment there on the
  // actual bug.
  let rotateDragAnchorPos: Vec3 | null = null

  function syncTargetToRobot(): void {
    const { poses } = forwardKinematics(angles)
    const wrist = poses[poses.length - 1] // link5 origin (mounting point, not the cup tip)
    target = { pos: transformPoint(wrist, TIP_OFFSET_LOCAL), quat: wrist.quat }
    targetTiltSum = tiltSum(angles)
  }

  // Orientation for the tilt ring (red) of the gizmo: target.quat MINUS the current roll rotation
  // (angles.link5), removed by undoing the Z rotation applied last at the end of the chain. Roll is
  // kinematically the LAST link of the chain - it does not change the axis tilt actually tilts about, so it
  // must not rotate the tilt ring visually (without this correction the red ring visibly rotated along when
  // blue/roll was dragged, although its meaning stayed the same). The roll ring itself (blue) is not affected
  // by this correction - a circle about its own normal axis looks the same at every roll angle anyway.
  function tiltRingQuat(): Quat {
    return quatMultiply(target.quat, quatFromAxisAngle([0, 0, 1], -(angles.link5 ?? 0)))
  }
  syncTargetToRobot()

  // --- Orbit/Pan/Dolly-Kamera (Maus: links=Gizmo/Orbit, rechts=Pan, Mitte/Rad=Zoom) -------------
  const framing = factoryVisible ? frameCameraToFactory(bounds) : frameCameraToChain()
  let orbitCenter = framing.center
  let orbitYaw = Math.PI * 0.28
  let orbitPitch = Math.PI * 0.22
  let orbitDistance = framing.distance
  // Zoom limit: the whole factory must fit with room to spare, but no further out than that (the old fixed 4 m
  // was far beyond anything useful for a 0.75 m model).
  const maxOrbitDistance = Math.max(frameCameraToFactory(bounds).distance, frameCameraToChain().distance) * 2.5

  function cameraPose(): Pose {
    const cp = Math.cos(orbitPitch)
    const eye: Vec3 = add(orbitCenter, [
      Math.cos(orbitYaw) * cp * orbitDistance,
      Math.sin(orbitYaw) * cp * orbitDistance,
      Math.sin(orbitPitch) * orbitDistance,
    ])
    return { pos: eye, quat: quatLookAt(eye, orbitCenter, [0, 0, 1]) }
  }
  function camera(): AppCamera {
    return { pose: cameraPose(), fovY: (50 * Math.PI) / 180 }
  }

  // --- Gizmo switches (two small segmented toggles in the viewport corner) ----------------------
  // A shared flex container instead of two elements positioned individually with fixed top values - their
  // actual height (button padding/line height) could not be predicted exactly enough by eye, and two fixed
  // top values led to overlap depending on rendering. The flex container with gap takes care of the spacing
  // automatically, and both switches align at the same left edge via align-items:flex-start (start instead of
  // stretch, otherwise the narrower "Welt/Lokal" switch would be stretched to the width of the wider one).
  const toggleStack = document.createElement('div')
  toggleStack.style.cssText = 'position:absolute;top:8px;left:8px;z-index:1;display:flex;flex-direction:column;align-items:flex-start;gap:6px;'
  container.appendChild(toggleStack)

  // "Bewegen" instead of "Verschieben" - the latter burst the width of the switch (see the fixed button width
  // of createToggleSwitch(), which keeps both switches the same size).
  const modeToggle = createToggleSwitch(['Bewegen', 'Drehen'], gizmo.mode === 'translate' ? 0 : 1, (i) => {
    gizmo.mode = i === 0 ? 'translate' : 'rotate'
  })
  toggleStack.appendChild(modeToggle.el)

  // Orientation of the translate arrows: world axes (default) or the vacuum cup's own coordinate system - see
  // the `space` field of gizmo.ts. Only affects translate mode (rotate always stays tied to tilt/roll of the
  // tool, see the comment there).
  const spaceToggle = createToggleSwitch(['Welt', 'Lokal'], gizmo.space === 'world' ? 0 : 1, (i) => {
    gizmo.space = i === 0 ? 'world' : 'local'
  })
  toggleStack.appendChild(spaceToggle.el)

  // Show/hide the static factory model (default: shown). Switching it changes the camera framing too: the
  // factory as a whole, or the robot alone (as before the factory model existed).
  if (factoryParts.length > 0) {
    const factoryToggle = createToggleSwitch(['Fabrik', 'Aus'], 0, (i) => {
      factoryVisible = i === 0
      for (const h of factoryParts) glRenderer.setVisible(h, factoryVisible)
      for (const h of softZoneParts) glRenderer.setVisible(h, factoryVisible)
      const f = factoryVisible ? frameCameraToFactory(bounds) : frameCameraToChain()
      orbitCenter = f.center
      orbitDistance = f.distance
    })
    factoryToggle.el.title = 'Fabrik anzeigen'
    toggleStack.appendChild(factoryToggle.el)
  }

  // Show/hide all collision bodies (default: hidden; the nearest box/capsule is highlighted regardless).
  if (COLLISION_BOXES.length > 0) {
    // Display only - the collision protection itself is always active (the earlier label "Kollision/Aus" read
    // like switching the protection off).
    const collisionToggle = createToggleSwitch(['Hüllen', 'Aus'], 1, (i) => {
      collisionBodiesVisible = i === 0
    })
    collisionToggle.el.title = 'Kollisionskörper (Hüllen) ein-/ausblenden - der Kollisionsschutz bleibt immer aktiv'
    toggleStack.appendChild(collisionToggle.el)

    // Collision protection itself (default on, on again after every page load - deliberately not remembered).
    // Off: gizmo/IK targets, jog targets and the mock backend no longer stop or slow down because of the
    // structure; colours and the distance readout stay as information. A red frame + banner shows the state.
    setCollisionProtection(true)
    const protectionToggle = createToggleSwitch(['Schutz', 'Aus'], 0, (i) => {
      setCollisionProtection(i === 0)
      protectionBanner.style.display = i === 0 ? 'none' : 'block'
      protectionFrame.style.display = i === 0 ? 'none' : 'block'
    })
    protectionToggle.el.title = 'Kollisionsschutz ein-/ausschalten (Gelenkgrenzen bleiben aktiv)'
    toggleStack.appendChild(protectionToggle.el)
  }

  // --- ViewCube (top right) - an SVG widget of its own (see view-cube.ts), handles positioning AND
  // click/drag detection completely by itself (real DOM hit tests instead of hand-written
  // projection/point-in-polygon math). Calls onViewPreset on a click on a face, onOrbitDrag on dragging - the
  // same orbit formula as the main viewport itself (see its 'orbit' branch below), so that the cube rotates
  // in the same direction for the same drag gesture.
  function applyViewPreset(preset: { yaw: number | null; pitch: number }): void {
    if (preset.yaw !== null) orbitYaw = preset.yaw
    orbitPitch = clamp(preset.pitch, -MAX_ORBIT_PITCH, MAX_ORBIT_PITCH)
  }
  const viewCube: ViewCubeHandle = createViewCube(container, {
    onViewPreset: (preset) => applyViewPreset(preset),
    onOrbitDrag: (dx, dy) => {
      orbitYaw -= dx * 0.008
      orbitPitch = clamp(orbitPitch + dy * 0.008, -MAX_ORBIT_PITCH, MAX_ORBIT_PITCH)
    },
  })

  // --- Pointer handling --------------------------------------------------------------------------
  // No 'cube' branch any more: the ViewCube SVG (see above) sits as a DOM element of its own above this
  // canvas and already catches clicks/drags on its faces itself (real DOM hit testing) - a click next to it
  // (transparent gap in the SVG) falls through to this canvas automatically and is treated here as a normal
  // orbit, without roarm-3d-view.ts having to query the cube itself.
  let dragMode: 'orbit' | 'gizmo' | 'pan' | 'dolly' | null = null
  let lastMouse: [number, number] = [0, 0]

  canvas2d.addEventListener('contextmenu', (e) => e.preventDefault())

  function onPointerDown(e: PointerEvent): void {
    const rect = canvas2d.getBoundingClientRect()
    const mx = e.clientX - rect.left
    const my = e.clientY - rect.top

    if (e.button === 2) {
      dragMode = 'pan'
    } else if (e.button === 1) {
      dragMode = 'dolly'
    } else {
      const axis = gizmo.hitTest(camera(), target, mx, my, tiltRingQuat())
      if (axis !== null) {
        dragMode = 'gizmo'
        gizmo.beginDrag(camera(), target, axis, mx, my, tiltRingQuat())
        if (gizmo.mode === 'rotate') rotateDragAnchorPos = target.pos
        suppressExternalResync = true
        callbacks.onDragStart?.()
      } else {
        dragMode = 'orbit'
      }
    }
    lastMouse = [mx, my]
    canvas2d.setPointerCapture(e.pointerId)
  }

  function onPointerMove(e: PointerEvent): void {
    const rect = canvas2d.getBoundingClientRect()
    const mx = e.clientX - rect.left
    const my = e.clientY - rect.top
    const dx = mx - lastMouse[0]
    const dy = my - lastMouse[1]

    if (dragMode === 'gizmo') {
      const result = gizmo.updateDrag(camera(), target, mx, my)
      // Only axis 0 (red, tilt) and 2 (blue, roll) can be dragged at all (see ROTATE_AXES in gizmo.ts) -
      // there is no ring for axis 1 (green) any more, the chain has no independent second tilt axis.
      if (result.rotateAxis === 0) {
        targetTiltSum += result.rotateAngle
      } else if (result.rotateAxis === 2) {
        angles.link5 = wrapPi((angles.link5 ?? 0) + result.rotateAngle)
      }
      if (result.changed) {
        // During a rotate drag ALWAYS aim at the tip position frozen at drag start (rotateDragAnchorPos), NOT
        // the latest target.pos: solveIK() can reach the orientation freely accumulated by the gizmo
        // (target.quat) only approximately (the chain has only 1 real tilt degree of freedom plus roll, no
        // free 3D rotation) - the small deviation arising anew EVERY frame was previously taken over as the
        // new starting point for the NEXT frame and added up over a longer drag to several centimetres of
        // offset (measured: about 7mm/frame, already 3.6cm after 20 frames) - visible as a pivot that moved
        // step by step away from the cup towards the wrist. With the fixed anchor every frame stays
        // independently close to the REALLY wanted pivot, errors can no longer add up. For translate,
        // target.pos (the deliberately moved target) stays authoritative unchanged.
        const tipAnchor = rotateDragAnchorPos ?? target.pos
        const link5OriginTarget = tipTargetToLink5Origin(tipAnchor, target.quat)
        const solved = solveIK(angles, link5OriginTarget, targetTiltSum)
        // Collision: an IK solution that brings the arm closer than D_STOP_M to a hard box is not taken over
        // (treated like an unreachable target: the arm stays, the grid turns red). Moving AWAY from a box is
        // always allowed, so an arm that is already too close can be dragged out again.
        const before = lastClearance ?? clearance(angles)
        const after = clearance(solved.angles)
        const blocked = isCollisionProtectionEnabled() && after.hard.distanceM < D_STOP_M && after.hard.distanceM < before.hard.distanceM
        if (!blocked) {
          angles = solved.angles
          lastClearance = after
        }
        dragUnreachable = !solved.reachable || blocked
        const trueWrist = forwardKinematics(angles).poses[CHAIN.length - 1]
        target = { pos: transformPoint(trueWrist, TIP_OFFSET_LOCAL), quat: trueWrist.quat }
        callbacks.onJointAnglesPreview?.(chainAnglesToArmAngles(angles))
      }
    } else if (dragMode === 'orbit') {
      orbitYaw -= dx * 0.008
      orbitPitch = clamp(orbitPitch + dy * 0.008, -MAX_ORBIT_PITCH, MAX_ORBIT_PITCH)
    } else if (dragMode === 'pan') {
      const pose = cameraPose()
      const right = rotateVec3(pose.quat, [1, 0, 0])
      const up = rotateVec3(pose.quat, [0, 1, 0])
      const worldPerPixel = (2 * orbitDistance * Math.tan(camera().fovY / 2)) / overlay.height
      orbitCenter = add(orbitCenter, [
        (-right[0] * dx + up[0] * dy) * worldPerPixel,
        (-right[1] * dx + up[1] * dy) * worldPerPixel,
        (-right[2] * dx + up[2] * dy) * worldPerPixel,
      ])
    } else if (dragMode === 'dolly') {
      orbitDistance = clamp(orbitDistance * (1 + dy * 0.005), 0.15, maxOrbitDistance)
    } else {
      const axis = gizmo.hitTest(camera(), target, mx, my, tiltRingQuat())
      gizmo.setHover(axis)
    }
    lastMouse = [mx, my]
  }

  function endDrag(): void {
    const wasGizmo = dragMode === 'gizmo'
    dragMode = null
    if (wasGizmo) {
      gizmo.endDrag()
      rotateDragAnchorPos = null
      suppressExternalResync = false
      dragUnreachable = false
      releasedTarget = chainAnglesToArmAngles(angles)
      releasedTargetDeadline = performance.now() + RELEASE_HOLD_TIMEOUT_MS
      callbacks.onDragEnd?.()
    }
  }
  canvas2d.addEventListener('pointerdown', onPointerDown)
  canvas2d.addEventListener('pointermove', onPointerMove)
  canvas2d.addEventListener('pointerup', endDrag)
  canvas2d.addEventListener('pointercancel', endDrag)
  canvas2d.addEventListener(
    'wheel',
    (e) => {
      e.preventDefault()
      orbitDistance = clamp(orbitDistance * (1 + e.deltaY * 0.001), 0.15, maxOrbitDistance)
    },
    { passive: false },
  )

  function wrapPi(a: number): number {
    return (((a + Math.PI) % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI) - Math.PI
  }

  // --- Render-Loop ---------------------------------------------------------------------------
  let disposed = false
  function draw(): void {
    if (disposed) return
    requestAnimationFrame(draw)
    const cam = camera()

    posePartSet(liveParts, angles)
    updateCollisionDisplay()
    // Floor grid as a warning when approaching the motion limit: how close is the current pose to any joint
    // limit (limitProximity()), AND was the last requested gizmo target unreachable (dragUnreachable, see
    // onPointerMove) - the higher, the redder.
    glRenderer.setColor(gridHandle, gridWarningColor(Math.max(limitProximity(angles), dragUnreachable ? 1 : 0)))
    // Each link in the same colour scale: its own joint's limit proximity or its collision warning, the stronger.
    const jointProx = jointLimitProximities(angles)
    for (const part of liveParts.parts)
      glRenderer.setColor(part.handle, armWarningColor(Math.max(jointProx[part.name] ?? 0, collisionLinkProximity[part.name] ?? 0)))
    glRenderer.setColor(liveParts.cup, armWarningColor(Math.max(jointProx.link5 ?? 0, collisionLinkProximity.cup ?? 0), CUP_COLOR))
    viewCube.updatePoses(cam) // SVG widget - only updates polygon points, no WebGL render pass needed any more
    glRenderer.render(cam)

    overlay.clear()
    gizmo.render(cam, target, tiltRingQuat())
  }
  requestAnimationFrame(draw)

  function resize(): void {
    const width = container.clientWidth || 1
    const height = container.clientHeight || 1
    const dpr = window.devicePixelRatio || 1
    glRenderer.resize(width, height, dpr)
    overlay.resize(width, height, dpr)
  }
  resize()

  // ResizeObserver instead of (only) window 'resize' - the container can also change its size WITHOUT a
  // browser window resize (sidebar panel expanded/collapsed, mission list grows/shrinks, a scrollbar
  // appears/disappears elsewhere on the page and shifts the available width) - without observing this, the
  // WebGL canvas resolution AND the orthographic overlay camera (used by the ViewCube hit testing, see
  // projectOrtho() in view-cube.ts) stayed at the state of the last REAL window resize, while
  // `canvas2d.getBoundingClientRect()` (for the mouse coordinates in onPointerDown/onPointerMove) always
  // returns the CURRENT value - exactly the drift between visible cube position and clickable area that only
  // showed at certain window sizes/states (depending on whether such a layout-driven size change had happened
  // since the last real window resize).
  const resizeObserver = new ResizeObserver(() => resize())
  resizeObserver.observe(container)

  return {
    setJointAnglesRad(anglesRad: readonly number[]): void {
      // During a gizmo drag, PoseFeedback updates keep coming in from the backend (the real/simulated
      // movement lags behind the drag, physically limited) - if they were taken over here unchecked, they
      // would overwrite the IK preview just solved locally with the old pose (not arrived yet) every frame,
      // and the mesh would not seem to follow the gizmo at all. So during the drag the local preview has
      // priority; as soon as suppressExternalResync (see onPointerDown/endDrag) is false again, the backend's
      // actual pose seamlessly takes the lead again.
      if (suppressExternalResync) return
      if (anglesRad.length < JOINT_COUNT) return
      if (releasedTarget) {
        const target = releasedTarget
        const caughtUp = target.every((t, i) => Math.abs(anglesRad[i] - t) <= RELEASE_HOLD_TOLERANCE_RAD)
        if (!caughtUp && performance.now() < releasedTargetDeadline) return
        releasedTarget = null
      }
      angles = armAnglesToChainAngles(anglesRad)
      posePartSet(liveParts, angles)
      syncTargetToRobot()
    },
    setGhostAnglesRad(anglesRad: readonly number[] | null): void {
      if (!anglesRad) {
        setPartSetVisible(ghostParts, false)
        return
      }
      posePartSet(ghostParts, armAnglesToChainAngles(anglesRad))
      setPartSetVisible(ghostParts, true)
    },
    dispose(): void {
      disposed = true
      resizeObserver.disconnect()
      canvas2d.removeEventListener('pointerdown', onPointerDown)
      canvas2d.removeEventListener('pointermove', onPointerMove)
      canvas2d.removeEventListener('pointerup', endDrag)
      canvas2d.removeEventListener('pointercancel', endDrag)
      viewCube.dispose()
      container.removeChild(distanceLabel)
      container.removeChild(protectionFrame)
      container.removeChild(protectionBanner)
      setCollisionProtection(true)
      container.removeChild(toggleStack)
      container.removeChild(canvasGl)
      container.removeChild(canvas2d)
    },
  }

  // --- local helpers (closures over glRenderer/vacuumCupMesh/cargoCubeMesh) ----------------------
  function buildLinkedPartSet(
    gl: SceneRenderer,
    cupMesh: ReturnType<typeof makeVacuumCup>,
    cargoMesh: ReturnType<typeof makeBox>,
    opacity: number,
    tint?: [number, number, number],
  ): PartSet {
    const isGhost = tint !== undefined
    const parts = CHAIN.filter((seg) => seg.mesh).map((seg) => ({
      name: seg.name,
      handle: gl.createPart(MESHES[seg.mesh!], tint ?? ARM_COLOR, opacity, isGhost ? GHOST_MATERIAL : ARM_MATERIAL),
    }))
    const cup = gl.createPart(cupMesh, tint ?? CUP_COLOR, opacity, isGhost ? GHOST_MATERIAL : CUP_MATERIAL)
    const cargo = gl.createPart(cargoMesh, tint ?? CARGO_COLOR, opacity, isGhost ? GHOST_MATERIAL : CARGO_MATERIAL)
    return { parts, cup, cargo }
  }

  // Collision display, every frame: clearance of the current pose, highlight of the nearest pair, readout.
  function updateCollisionDisplay(): void {
    if (COLLISION_BOXES.length === 0) {
      distanceLabel.style.display = 'none'
      return
    }
    const r = clearance(angles)
    lastClearance = r
    // what to show: the hard pair if it is critical, otherwise the nearest pair overall
    const shown = warningLevel(r.hard) === 'stop' || r.hard.distanceM <= r.nearest.distanceM ? r.hard : r.nearest
    const level = warningLevel(shown)
    const color = level === 'stop' ? COLLISION_STOP_COLOR : COLLISION_WARN_COLOR
    const { poses } = forwardKinematics(angles)
    for (const body of capsuleBodies) {
      const pose = poses[CHAIN.findIndex((seg) => seg.name === body.capsule.frame)]
      glRenderer.setPose(body.plain, pose)
      glRenderer.setPose(body.hot, pose)
      const hot = level !== 'ok' && body.capsule.name === shown.capsule
      glRenderer.setVisible(body.hot, hot)
      glRenderer.setVisible(body.plain, collisionBodiesVisible && !hot)
      if (hot) glRenderer.setColor(body.hot, color)
    }
    for (const body of boxBodies) {
      const hot = level !== 'ok' && body.box === shown.box
      glRenderer.setVisible(body.hot, hot)
      glRenderer.setVisible(body.plain, collisionBodiesVisible && !hot && !body.box.soft)
      if (hot) glRenderer.setColor(body.hot, color)
    }
    collisionLinkProximity = level === 'ok' || !shown.capsule ? {} : { [CAPSULE_LINK[shown.capsule]]: level === 'stop' ? 1 : 0.5 }
    const mm = Math.round(shown.distanceM * 1000)
    const what = shown.box ? `${shown.capsule} ↔ ${shown.box.part}${shown.soft ? ' (weich)' : ''}` : ''
    distanceLabel.textContent = level === 'stop' ? `Kollision: ${mm} mm · ${what}` : `Abstand ${mm} mm · ${what}`
    distanceLabel.style.background =
      level === 'stop' ? 'rgba(225,60,50,0.9)' : level === 'slow' ? 'rgba(240,200,40,0.9)' : 'rgba(255,255,255,0.85)'
    distanceLabel.style.color = level === 'stop' ? '#fff' : '#33363c'
    distanceLabel.title = `Verlangsamen unter ${D_SLOW_M * 1000} mm, Stopp unter ${D_STOP_M * 1000} mm`
  }

  function posePartSet(set: PartSet, forAngles: JointAngles): void {
    const { poses } = forwardKinematics(forAngles)
    for (let i = 0; i < CHAIN.length; i++) {
      const part = set.parts.find((p) => p.name === CHAIN[i].name)
      if (part) glRenderer.setPose(part.handle, poses[i])
    }
    const wrist = poses[poses.length - 1]
    glRenderer.setPose(set.cup, wrist)
    glRenderer.setPose(set.cargo, { pos: transformPoint(wrist, CARGO_CENTER_OFFSET_LOCAL), quat: wrist.quat })
  }

  function setPartSetVisible(set: PartSet, visible: boolean): void {
    for (const p of set.parts) glRenderer.setVisible(p.handle, visible)
    glRenderer.setVisible(set.cup, visible)
    glRenderer.setVisible(set.cargo, visible)
  }
}
