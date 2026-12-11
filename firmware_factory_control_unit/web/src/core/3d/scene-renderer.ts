// The WebGL scene renderer of all 3D views (RoArm, IO-Link sensor, weighing transmitter, FU-20): a small scene
// graph (groups and parts with pose and scale), one lit PBR material, unlit lines and textured quads. Written
// directly against WebGL 2 - the views need only this much, a general 3D library would ship far more code
// than the scene itself. Per frame only poses, colours and visibility change; geometry is uploaded once.

import type { Camera } from './overlay2d.ts'
import type { Pose, Quat, Vec3 } from './math.ts'
import type { Mesh } from './primitives.ts'

const VERTEX = `
  attribute vec3 position;
  attribute vec3 normal;
  uniform mat4 modelMatrix;
  uniform mat4 viewMatrix;
  uniform mat4 projectionMatrix;
  varying vec3 vNormal;
  varying vec3 vWorldPos;
  void main() {
    // mat3(modelMatrix) suffices for uniform scale; parts scaled non-uniformly are boxes, whose face normals
    // stay axis-aligned and are renormalized below.
    vNormal = mat3(modelMatrix) * normal;
    vec4 worldPos = modelMatrix * vec4(position, 1.0);
    vWorldPos = worldPos.xyz;
    gl_Position = projectionMatrix * viewMatrix * worldPos;
  }
`

// A small metallic/roughness PBR shader: Cook-Torrance GGX specular with Fresnel for a key light, a diffuse fill
// light, and a procedural sky/ground gradient with a sun glint standing in for image-based lighting (asset-free
// for the single-file build). The glint gives curved metal a visible reflection streak over a wide sweep of
// viewing angles, which a point-light highlight alone would not. World up is Z.
const FRAGMENT = `
  precision mediump float;
  uniform vec3 uColor;
  uniform float uOpacity;
  uniform float uMetallic;
  uniform float uRoughness;
  uniform vec3 uEmissive;
  uniform vec3 cameraPosition;
  uniform vec3 keyDir;
  uniform vec3 fillDir;
  varying vec3 vNormal;
  varying vec3 vWorldPos;

  const vec3 keyColor = vec3(3.2, 3.1, 2.95);
  const vec3 fillColor = vec3(0.32, 0.38, 0.48);
  const float PI = 3.14159265;

  vec3 skyEnv(vec3 dir) {
    vec3 sky = vec3(0.88, 0.92, 1.0);
    vec3 ground = vec3(0.10, 0.09, 0.08);
    vec3 horizon = vec3(0.5, 0.5, 0.52);
    float t = clamp(dir.z, -1.0, 1.0);
    vec3 base = t > 0.0 ? mix(horizon, sky, pow(t, 0.6)) : mix(horizon, ground, pow(-t, 0.6));
    return base + vec3(pow(max(dot(dir, keyDir), 0.0), 40.0) * 5.0);
  }
  float ggx(float NdotH, float r) { float a = r * r; float a2 = a * a; float d = NdotH * NdotH * (a2 - 1.0) + 1.0; return a2 / (PI * d * d + 0.0001); }
  float smith(float NdotV, float NdotL, float r) { float k = (r + 1.0) * (r + 1.0) / 8.0; return (NdotV / (NdotV * (1.0 - k) + k)) * (NdotL / (NdotL * (1.0 - k) + k)); }
  vec3 fresnel(float c, vec3 F0) { return F0 + (1.0 - F0) * pow(clamp(1.0 - c, 0.0, 1.0), 5.0); }

  void main() {
    vec3 N = normalize(vNormal);
    vec3 V = normalize(cameraPosition - vWorldPos);
    vec3 F0 = mix(vec3(0.04), uColor, uMetallic);
    float NdotV = max(dot(N, V), 0.0001);
    vec3 H = normalize(V + keyDir);
    float NdotL = max(dot(N, keyDir), 0.0);
    vec3 F = fresnel(max(dot(V, H), 0.0), F0);
    vec3 spec = ggx(max(dot(N, H), 0.0), uRoughness) * smith(NdotV, NdotL, uRoughness) * F / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kd = (1.0 - F) * (1.0 - uMetallic);
    vec3 color = (kd * uColor / PI + spec) * keyColor * NdotL;
    color += kd * uColor * fillColor * max(dot(N, fillDir), 0.0);
    color += skyEnv(reflect(-V, N)) * fresnel(NdotV, F0) * (1.0 - uRoughness * 0.7);
    color += skyEnv(N) * uColor * (1.0 - uMetallic) * 0.35;
    color += uEmissive;
    color = color / (color + vec3(1.0)); // Reinhard tonemap
    gl_FragColor = vec4(pow(color, vec3(1.0 / 2.2)), uOpacity);
  }
`

// Flat, unlit lines (the floor grid): depth-tested against the scene, so parts in front occlude them.
const LINE_VERTEX = `
  attribute vec3 position;
  uniform mat4 modelViewMatrix;
  uniform mat4 projectionMatrix;
  void main() { gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`
const LINE_FRAGMENT = `
  precision mediump float;
  uniform vec3 uColor;
  uniform float uOpacity;
  void main() { gl_FragColor = vec4(uColor, uOpacity); }
`

// Textured, unlit quad (front prints, displays, labels, a conveyor belt): the caller draws the canvas; uColor
// tints it. Fully transparent texels are discarded, so a label's empty background does not hide what is behind.
const TEX_VERTEX = `
  attribute vec3 position;
  attribute vec2 uv;
  uniform mat4 modelViewMatrix;
  uniform mat4 projectionMatrix;
  varying vec2 vUv;
  void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`
const TEX_FRAGMENT = `
  precision mediump float;
  uniform sampler2D tMap;
  uniform vec3 uColor;
  uniform float uOpacity;
  uniform vec2 uOffset;
  varying vec2 vUv;
  void main() {
    vec4 c = texture2D(tMap, vUv + uOffset);
    if (c.a < 0.02) discard;
    gl_FragColor = vec4(c.rgb * uColor, c.a * uOpacity);
  }
`

type UniformValue = number | number[] | WebGLTexture

interface Program {
  program: WebGLProgram
  attribs: Record<string, number>
  uniforms: Map<string, { loc: WebGLUniformLocation; type: number }>
}

interface Draw {
  prog: Program
  vao: WebGLVertexArrayObject
  count: number
  indexType: number | null // null: drawArrays
  mode: number
  uniforms: Record<string, UniformValue>
  transparent: boolean
  depthWrite: boolean
  cull: boolean
  texture?: { tex: WebGLTexture; canvas: HTMLCanvasElement; mipmaps: boolean; dirty: boolean }
}

/** A node of the scene: a group or a drawable part, positioned relative to its parent. */
export interface PartHandle {
  pos: Vec3
  quat: Quat
  scale: Vec3
  visible: boolean
  parent: PartHandle | null
  draw: Draw | null
  world: Float32Array
}
export type TexturedHandle = PartHandle

export interface MaterialOptions {
  metallic?: number
  roughness?: number
}

export interface TextureOptions {
  transparent?: boolean
  mipmaps?: boolean
  repeat?: boolean
}

export interface RendererOptions {
  /** opaque background colour (linear 0..1); default: transparent */
  clearColor?: [number, number, number]
  preserveDrawingBuffer?: boolean
  /** directions towards the key and the fill light (unit vectors); default: key from front right above */
  keyDir?: Vec3
  fillDir?: Vec3
}

export class SceneRenderer {
  readonly gl: WebGL2RenderingContext
  private nodes: PartHandle[] = []
  private programs = new Map<string, Program>()
  private meshCache = new WeakMap<Mesh, { vbo: WebGLBuffer; nbo: WebGLBuffer; ibo: WebGLBuffer }>()
  private aspect = 1
  private readonly lights: { keyDir: number[]; fillDir: number[] }

  constructor(readonly canvas: HTMLCanvasElement, opts: RendererOptions = {}) {
    this.lights = { keyDir: [...(opts.keyDir ?? [0.4699, 0.5169, 0.7147])], fillDir: [...(opts.fillDir ?? [-0.7998, -0.3999, 0.4666])] }
    const gl = canvas.getContext('webgl2', {
      alpha: !opts.clearColor,
      antialias: true,
      premultipliedAlpha: false,
      preserveDrawingBuffer: opts.preserveDrawingBuffer ?? false,
    })
    if (!gl) throw new Error('WebGL 2 nicht verfügbar')
    this.gl = gl
    const c = opts.clearColor
    gl.clearColor(c?.[0] ?? 0, c?.[1] ?? 0, c?.[2] ?? 0, c ? 1 : 0)
    // A canvas without a CSS size is laid out at its bitmap size (container x devicePixelRatio): the CSS box
    // must come from the container alone, so it is set once here and resize() only touches the bitmap.
    canvas.style.width = '100%'
    canvas.style.height = '100%'
  }

  /** Sets the bitmap resolution (CSS size x dpr) and the aspect ratio; never the CSS size. */
  resize(width: number, height: number, dpr: number) {
    this.canvas.width = Math.max(1, Math.round(width * dpr))
    this.canvas.height = Math.max(1, Math.round(height * dpr))
    this.aspect = width / Math.max(1, height)
  }

  private node(parent: PartHandle | null, draw: Draw | null): PartHandle {
    const n: PartHandle = { pos: [0, 0, 0], quat: [0, 0, 0, 1], scale: [1, 1, 1], visible: true, parent, draw, world: new Float32Array(16) }
    this.nodes.push(n)
    return n
  }

  private getProgram(vertex: string, fragment: string): Program {
    const key = vertex + fragment
    let p = this.programs.get(key)
    if (p) return p
    const gl = this.gl
    const compile = (type: number, src: string) => {
      const s = gl.createShader(type)!
      gl.shaderSource(s, src)
      gl.compileShader(s)
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s) ?? 'shader')
      return s
    }
    const program = gl.createProgram()!
    gl.attachShader(program, compile(gl.VERTEX_SHADER, vertex))
    gl.attachShader(program, compile(gl.FRAGMENT_SHADER, fragment))
    gl.linkProgram(program)
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program) ?? 'program')
    const uniforms = new Map<string, { loc: WebGLUniformLocation; type: number }>()
    for (let i = 0; i < gl.getProgramParameter(program, gl.ACTIVE_UNIFORMS); i++) {
      const u = gl.getActiveUniform(program, i)!
      uniforms.set(u.name, { loc: gl.getUniformLocation(program, u.name)!, type: u.type })
    }
    const attribs: Record<string, number> = {}
    for (const a of ['position', 'normal', 'uv']) attribs[a] = gl.getAttribLocation(program, a)
    p = { program, attribs, uniforms }
    this.programs.set(key, p)
    return p
  }

  private buffer(target: number, data: ArrayBufferView): WebGLBuffer {
    const gl = this.gl
    const b = gl.createBuffer()!
    gl.bindBuffer(target, b)
    gl.bufferData(target, data, gl.STATIC_DRAW)
    return b
  }

  private vao(prog: Program, attribs: [string, WebGLBuffer, number][], ibo: WebGLBuffer | null): WebGLVertexArrayObject {
    const gl = this.gl
    const vao = gl.createVertexArray()!
    gl.bindVertexArray(vao)
    for (const [name, buf, size] of attribs) {
      const loc = prog.attribs[name]
      if (loc < 0) continue
      gl.bindBuffer(gl.ARRAY_BUFFER, buf)
      gl.enableVertexAttribArray(loc)
      gl.vertexAttribPointer(loc, size, gl.FLOAT, false, 0, 0)
    }
    if (ibo) gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, ibo)
    gl.bindVertexArray(null)
    return vao
  }

  /** An empty node to group parts under (createPart(..., parent)). */
  createGroup(parent: PartHandle | null = null): PartHandle {
    return this.node(parent, null)
  }

  createPart(mesh: Mesh, color: [number, number, number], opacity = 1, material: MaterialOptions = {}, parent: PartHandle | null = null): PartHandle {
    const gl = this.gl
    let bufs = this.meshCache.get(mesh)
    if (!bufs) {
      bufs = {
        vbo: this.buffer(gl.ARRAY_BUFFER, mesh.positions),
        nbo: this.buffer(gl.ARRAY_BUFFER, computeVertexNormals(mesh)),
        ibo: this.buffer(gl.ELEMENT_ARRAY_BUFFER, mesh.indices),
      }
      this.meshCache.set(mesh, bufs)
    }
    const prog = this.getProgram(VERTEX, FRAGMENT)
    return this.node(parent, {
      prog,
      vao: this.vao(prog, [['position', bufs.vbo, 3], ['normal', bufs.nbo, 3]], bufs.ibo),
      count: mesh.indices.length,
      indexType: gl.UNSIGNED_SHORT,
      mode: gl.TRIANGLES,
      uniforms: {
        uColor: rgb(color),
        uOpacity: opacity,
        uMetallic: material.metallic ?? 0,
        uRoughness: material.roughness ?? 0.5,
        uEmissive: [0, 0, 0],
      },
      transparent: opacity < 1,
      depthWrite: opacity >= 1,
      cull: true,
    })
  }

  /** Depth-tested reference lines (the floor grid). */
  createLines(lines: { a: [number, number, number]; b: [number, number, number] }[], color: [number, number, number], opacity = 1): PartHandle {
    const gl = this.gl
    const positions = new Float32Array(lines.flatMap(({ a, b }) => [...a, ...b]))
    const prog = this.getProgram(LINE_VERTEX, LINE_FRAGMENT)
    return this.node(null, {
      prog,
      vao: this.vao(prog, [['position', this.buffer(gl.ARRAY_BUFFER, positions), 3]], null),
      count: lines.length * 2,
      indexType: null,
      mode: gl.LINES,
      uniforms: { uColor: rgb(color), uOpacity: opacity },
      transparent: opacity < 1,
      depthWrite: true,
      cull: false,
    })
  }

  /** A flat rectangle `width` x `height` (m) in its local XY plane (normal +Z) showing `canvas`; after drawing on
   *  the canvas again, call refreshTexture(). setColor() tints it (255 = as drawn), setTextureOffset() scrolls it. */
  createTexturedQuad(canvas: HTMLCanvasElement, width: number, height: number, opts: TextureOptions | boolean = {}, parent: PartHandle | null = null): TexturedHandle {
    const o: TextureOptions = typeof opts === 'boolean' ? { transparent: opts } : opts
    const gl = this.gl
    const w = width / 2
    const h = height / 2
    const prog = this.getProgram(TEX_VERTEX, TEX_FRAGMENT)
    const tex = gl.createTexture()!
    const wrap = o.repeat ? gl.REPEAT : gl.CLAMP_TO_EDGE
    gl.bindTexture(gl.TEXTURE_2D, tex)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, wrap)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, wrap)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, o.mipmaps ? gl.LINEAR_MIPMAP_LINEAR : gl.LINEAR)
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR)
    return this.node(parent, {
      prog,
      vao: this.vao(prog, [
        ['position', this.buffer(gl.ARRAY_BUFFER, new Float32Array([-w, -h, 0, w, -h, 0, w, h, 0, -w, h, 0])), 3],
        ['uv', this.buffer(gl.ARRAY_BUFFER, new Float32Array([0, 0, 1, 0, 1, 1, 0, 1])), 2],
      ], this.buffer(gl.ELEMENT_ARRAY_BUFFER, new Uint16Array([0, 1, 2, 0, 2, 3]))),
      count: 6,
      indexType: gl.UNSIGNED_SHORT,
      mode: gl.TRIANGLES,
      uniforms: { tMap: tex, uColor: [1, 1, 1], uOpacity: 1, uOffset: [0, 0] },
      transparent: !!o.transparent,
      depthWrite: true,
      cull: false,
      texture: { tex, canvas, mipmaps: !!o.mipmaps, dirty: true },
    })
  }

  refreshTexture(handle: TexturedHandle) {
    if (handle.draw?.texture) handle.draw.texture.dirty = true
  }

  setTextureOffset(handle: TexturedHandle, u: number, v: number) {
    if (handle.draw) handle.draw.uniforms.uOffset = [u, v]
  }

  setPose(handle: PartHandle, pose: Pose) {
    handle.pos = [pose.pos[0], pose.pos[1], pose.pos[2]]
    handle.quat = [pose.quat[0], pose.quat[1], pose.quat[2], pose.quat[3]]
  }

  setVisible(handle: PartHandle, visible: boolean) {
    handle.visible = visible
  }

  /** Recolours a part live (signal colours, LEDs) without rebuilding its geometry. */
  setColor(handle: PartHandle, color: [number, number, number]) {
    if (handle.draw) handle.draw.uniforms.uColor = rgb(color)
  }

  /** Emission (LEDs, light beams), added before the tone mapping: values > 1 give a saturated, glowing colour. */
  setEmissive(handle: PartHandle, emissive: [number, number, number]) {
    if (handle.draw && 'uEmissive' in handle.draw.uniforms) handle.draw.uniforms.uEmissive = emissive
  }

  setOpacity(handle: PartHandle, opacity: number) {
    if (handle.draw) handle.draw.uniforms.uOpacity = opacity
  }

  setScale(handle: PartHandle, sx: number, sy: number, sz: number) {
    handle.scale = [sx, sy, sz]
  }

  /** A point given in the node's local frame, in world coordinates (as of the last render). */
  worldPoint(handle: PartHandle, local: Vec3 = [0, 0, 0]): Vec3 {
    this.updateWorld(handle)
    const m = handle.world
    return [
      m[0] * local[0] + m[4] * local[1] + m[8] * local[2] + m[12],
      m[1] * local[0] + m[5] * local[1] + m[9] * local[2] + m[13],
      m[2] * local[0] + m[6] * local[1] + m[10] * local[2] + m[14],
    ]
  }

  private updateWorld(n: PartHandle): boolean {
    compose(n.world, n.pos, n.quat, n.scale)
    let visible = n.visible
    if (n.parent) {
      visible = this.updateWorld(n.parent) && visible
      multiply(n.world, n.parent.world, n.world)
    }
    return visible
  }

  render(camera: Camera) {
    const gl = this.gl
    const view = new Float32Array(16)
    compose(view, camera.pose.pos, camera.pose.quat, [1, 1, 1])
    invertRigid(view)
    const proj = perspective(camera.fovY, this.aspect, 0.01, 50)
    gl.viewport(0, 0, this.canvas.width, this.canvas.height)
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT)
    gl.enable(gl.DEPTH_TEST)
    gl.depthFunc(gl.LEQUAL)
    gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true)

    const opaque: PartHandle[] = []
    const transparent: { n: PartHandle; d: number }[] = []
    const cam = camera.pose.pos
    for (const n of this.nodes) {
      if (!n.draw || !this.updateWorld(n)) continue
      if (n.draw.transparent) {
        const w = n.world
        transparent.push({ n, d: (w[12] - cam[0]) ** 2 + (w[13] - cam[1]) ** 2 + (w[14] - cam[2]) ** 2 })
      } else opaque.push(n)
    }
    transparent.sort((a, b) => b.d - a.d)
    const mv = new Float32Array(16)
    let current: Program | null = null
    for (const n of [...opaque, ...transparent.map((t) => t.n)]) {
      const d = n.draw!
      if (d.prog !== current) {
        current = d.prog
        gl.useProgram(current.program)
      }
      if (d.cull) gl.enable(gl.CULL_FACE)
      else gl.disable(gl.CULL_FACE)
      if (d.transparent) {
        gl.enable(gl.BLEND)
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA)
      } else gl.disable(gl.BLEND)
      gl.depthMask(d.depthWrite)
      if (d.texture) {
        gl.activeTexture(gl.TEXTURE0)
        gl.bindTexture(gl.TEXTURE_2D, d.texture.tex)
        if (d.texture.dirty) {
          gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, d.texture.canvas)
          if (d.texture.mipmaps) gl.generateMipmap(gl.TEXTURE_2D)
          d.texture.dirty = false
        }
      }
      multiply(mv, view, n.world)
      const std: Record<string, UniformValue> = {
        modelMatrix: n.world as unknown as number[],
        viewMatrix: view as unknown as number[],
        projectionMatrix: proj as unknown as number[],
        modelViewMatrix: mv as unknown as number[],
        cameraPosition: [cam[0], cam[1], cam[2]],
        ...this.lights,
      }
      for (const [name, u] of d.prog.uniforms) {
        const v = d.uniforms[name] ?? std[name]
        if (v === undefined) continue
        if (u.type === gl.FLOAT_MAT4) gl.uniformMatrix4fv(u.loc, false, v as Float32List)
        else if (u.type === gl.FLOAT_VEC3) gl.uniform3fv(u.loc, v as Float32List)
        else if (u.type === gl.FLOAT_VEC2) gl.uniform2fv(u.loc, v as Float32List)
        else if (u.type === gl.FLOAT) gl.uniform1f(u.loc, v as number)
        else if (u.type === gl.SAMPLER_2D) gl.uniform1i(u.loc, 0)
      }
      gl.bindVertexArray(d.vao)
      if (d.indexType === null) gl.drawArrays(d.mode, 0, d.count)
      else gl.drawElements(d.mode, d.count, d.indexType, 0)
    }
    gl.bindVertexArray(null)
    gl.depthMask(true)
  }
}

const rgb = (c: [number, number, number]): number[] => [c[0] / 255, c[1] / 255, c[2] / 255]

/** out = translation(p) * rotation(q) * scale(s), column-major */
function compose(out: Float32Array, p: Vec3, q: Quat, s: Vec3) {
  const [x, y, z, w] = q
  const x2 = x + x, y2 = y + y, z2 = z + z
  const xx = x * x2, xy = x * y2, xz = x * z2, yy = y * y2, yz = y * z2, zz = z * z2, wx = w * x2, wy = w * y2, wz = w * z2
  out[0] = (1 - (yy + zz)) * s[0]; out[1] = (xy + wz) * s[0]; out[2] = (xz - wy) * s[0]; out[3] = 0
  out[4] = (xy - wz) * s[1]; out[5] = (1 - (xx + zz)) * s[1]; out[6] = (yz + wx) * s[1]; out[7] = 0
  out[8] = (xz + wy) * s[2]; out[9] = (yz - wx) * s[2]; out[10] = (1 - (xx + yy)) * s[2]; out[11] = 0
  out[12] = p[0]; out[13] = p[1]; out[14] = p[2]; out[15] = 1
}

/** out = a * b (out may alias a or b) */
function multiply(out: Float32Array, a: Float32Array, b: Float32Array) {
  const r = new Float32Array(16)
  for (let c = 0; c < 4; c++)
    for (let row = 0; row < 4; row++)
      r[c * 4 + row] = a[row] * b[c * 4] + a[4 + row] * b[c * 4 + 1] + a[8 + row] * b[c * 4 + 2] + a[12 + row] * b[c * 4 + 3]
  out.set(r)
}

/** Inverts a rotation + translation in place (the camera pose becomes the view matrix). */
function invertRigid(m: Float32Array) {
  const t = [m[12], m[13], m[14]]
  ;[m[1], m[4]] = [m[4], m[1]]
  ;[m[2], m[8]] = [m[8], m[2]]
  ;[m[6], m[9]] = [m[9], m[6]]
  m[12] = -(m[0] * t[0] + m[4] * t[1] + m[8] * t[2])
  m[13] = -(m[1] * t[0] + m[5] * t[1] + m[9] * t[2])
  m[14] = -(m[2] * t[0] + m[6] * t[1] + m[10] * t[2])
}

function perspective(fovY: number, aspect: number, near: number, far: number): Float32Array {
  const f = 1 / Math.tan(fovY / 2)
  const nf = 1 / (near - far)
  return new Float32Array([f / aspect, 0, 0, 0, 0, f, 0, 0, 0, 0, (far + near) * nf, -1, 0, 0, 2 * far * near * nf, 0])
}

// Smooth (area-weighted) vertex normals, computed once per mesh at scene-build time; sharp edges come from
// separate vertices in the mesh itself (see primitives.ts).
function computeVertexNormals(mesh: Mesh): Float32Array {
  const { positions, indices } = mesh
  const normals = new Float32Array(positions.length)
  for (let i = 0; i < indices.length; i += 3) {
    const ia = indices[i] * 3, ib = indices[i + 1] * 3, ic = indices[i + 2] * 3
    const ux = positions[ib] - positions[ia], uy = positions[ib + 1] - positions[ia + 1], uz = positions[ib + 2] - positions[ia + 2]
    const vx = positions[ic] - positions[ia], vy = positions[ic + 1] - positions[ia + 1], vz = positions[ic + 2] - positions[ia + 2]
    const nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx
    for (const idx of [ia, ib, ic]) {
      normals[idx] += nx
      normals[idx + 1] += ny
      normals[idx + 2] += nz
    }
  }
  for (let i = 0; i < normals.length; i += 3) {
    const len = Math.hypot(normals[i], normals[i + 1], normals[i + 2]) || 1
    normals[i] /= len
    normals[i + 1] /= len
    normals[i + 2] /= len
  }
  return normals
}
