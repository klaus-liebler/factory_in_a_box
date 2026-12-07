// 3D-Modell des Lehrumrichters FU-20 mit Motor und Förderband – mit OGL (github.com/oframe/ogl),
// derselben kleinen WebGL-Bibliothek wie die RoArm-Darstellung der FCU-Weboberfläche. Der Shader ist
// an web/src/workspaces/roarm/3d/oglRenderer.ts angelehnt (PBR-light, Himmelsverlauf statt Umgebungs-
// textur), hier für eine Y-oben-Welt.
// Maße angelehnt an einen Kompaktumrichter der Baugröße A (ca. 90 × 166 × 146 mm), Gestaltung eigen.

import { Renderer, Camera, Transform, Mesh, Program, Geometry, Texture, Box, Cylinder, Sphere, Plane, Orbit, Raycast, Vec3 } from 'ogl';
import { drawLcd } from './lcd.js';

const MM = 0.01; // 1 Einheit = 100 mm

const LIT_VERTEX = /* glsl */ `
  attribute vec3 position;
  attribute vec3 normal;
  attribute vec2 uv;
  uniform mat4 modelMatrix;
  uniform mat4 viewMatrix;
  uniform mat4 projectionMatrix;
  varying vec3 vNormal;
  varying vec3 vWorldPos;
  varying vec2 vUv;
  void main() {
    vNormal = mat3(modelMatrix) * normal;
    vec4 wp = modelMatrix * vec4(position, 1.0);
    vWorldPos = wp.xyz;
    vUv = uv;
    gl_Position = projectionMatrix * viewMatrix * wp;
  }
`;

const LIT_FRAGMENT = /* glsl */ `
  precision mediump float;
  uniform vec3 uColor;
  uniform vec3 uEmissive;
  uniform float uMetallic;
  uniform float uRoughness;
  uniform float uUseTex;
  uniform sampler2D tMap;
  uniform vec2 uRepeat;
  uniform vec2 uOffset;
  uniform vec3 cameraPosition;
  varying vec3 vNormal;
  varying vec3 vWorldPos;
  varying vec2 vUv;
  const vec3 keyDir = vec3(0.45, 0.72, 0.53);
  const vec3 keyColor = vec3(3.0, 2.95, 2.85);
  const vec3 fillDir = vec3(-0.78, 0.35, 0.52);
  const vec3 fillColor = vec3(0.36, 0.40, 0.48);
  const float PI = 3.14159265;
  vec3 skyEnv(vec3 dir) {
    vec3 sky = vec3(0.90, 0.93, 1.0);
    vec3 ground = vec3(0.35, 0.36, 0.38);
    vec3 horizon = vec3(0.62, 0.64, 0.67);
    float t = clamp(dir.y, -1.0, 1.0);
    vec3 base = t > 0.0 ? mix(horizon, sky, pow(t, 0.6)) : mix(horizon, ground, pow(-t, 0.6));
    return base + vec3(pow(max(dot(dir, keyDir), 0.0), 40.0) * 4.0);
  }
  float ggx(float NdotH, float r) { float a = r * r; float a2 = a * a; float d = NdotH * NdotH * (a2 - 1.0) + 1.0; return a2 / (PI * d * d + 0.0001); }
  float smith(float NdotV, float NdotL, float r) { float k = (r + 1.0) * (r + 1.0) / 8.0; return (NdotV / (NdotV * (1.0 - k) + k)) * (NdotL / (NdotL * (1.0 - k) + k)); }
  vec3 fresnel(float c, vec3 F0) { return F0 + (1.0 - F0) * pow(clamp(1.0 - c, 0.0, 1.0), 5.0); }
  void main() {
    vec3 albedo = uColor;
    if (uUseTex > 0.5) albedo *= texture2D(tMap, vUv * uRepeat + uOffset).rgb;
    vec3 N = normalize(vNormal);
    vec3 V = normalize(cameraPosition - vWorldPos);
    if (dot(N, V) < 0.0) N = -N;
    vec3 F0 = mix(vec3(0.04), albedo, uMetallic);
    float NdotV = max(dot(N, V), 0.0001);
    vec3 H = normalize(V + keyDir);
    float NdotL = max(dot(N, keyDir), 0.0);
    vec3 F = fresnel(max(dot(V, H), 0.0), F0);
    vec3 spec = ggx(max(dot(N, H), 0.0), uRoughness) * smith(NdotV, NdotL, uRoughness) * F / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kd = (1.0 - F) * (1.0 - uMetallic);
    vec3 col = (kd * albedo / PI + spec) * keyColor * NdotL;
    col += kd * albedo * fillColor * max(dot(N, fillDir), 0.0);
    col += skyEnv(reflect(-V, N)) * fresnel(NdotV, F0) * (1.0 - uRoughness * 0.7);
    col += skyEnv(N) * albedo * (1.0 - uMetallic) * 0.45;
    col = col / (col + vec3(1.0));
    col = pow(col, vec3(1.0 / 2.2)) + uEmissive;
    gl_FragColor = vec4(col, 1.0);
  }
`;

// Unbeleuchtet mit Textur (Anzeige, Beschriftungen): Farben 1:1 wie im Canvas gezeichnet.
const UNLIT_VERTEX = /* glsl */ `
  attribute vec3 position;
  attribute vec2 uv;
  uniform mat4 modelViewMatrix;
  uniform mat4 projectionMatrix;
  varying vec2 vUv;
  void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
`;
const UNLIT_FRAGMENT = /* glsl */ `
  precision mediump float;
  uniform sampler2D tMap;
  varying vec2 vUv;
  void main() { vec4 c = texture2D(tMap, vUv); if (c.a < 0.02) discard; gl_FragColor = c; }
`;

function hex(c) { const n = parseInt(c.slice(1), 16); return [((n >> 16) & 255) / 255, ((n >> 8) & 255) / 255, (n & 255) / 255].map((v) => Math.pow(v, 2.2)); }

function labelCanvas(lines, { w = 512, h = 128, bg = null, fg = '#222', font = 'bold 44px "Segoe UI", Arial', align = 'center' } = {}) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const g = c.getContext('2d');
  if (bg) { g.fillStyle = bg; g.fillRect(0, 0, w, h); }
  g.fillStyle = fg; g.textAlign = align; g.textBaseline = 'middle';
  const arr = Array.isArray(lines) ? lines : [lines];
  arr.forEach((l, i) => {
    g.font = typeof l === 'object' ? l.font : font;
    g.fillText(typeof l === 'object' ? l.text : l, align === 'center' ? w / 2 : 16, (h / (arr.length + 1)) * (i + 1));
  });
  return c;
}

/** Rohr entlang einer Catmull-Rom-Kurve (für das Motorkabel). */
function tubeGeometry(gl, pts, radius, seg = 48, rad = 10) {
  const P = (t) => {
    const n = pts.length - 1, f = Math.min(n - 1e-6, t * n), i = Math.floor(f), u = f - i;
    const p0 = pts[Math.max(0, i - 1)], p1 = pts[i], p2 = pts[i + 1], p3 = pts[Math.min(n, i + 2)];
    return [0, 1, 2].map((k) => 0.5 * (2 * p1[k] + (-p0[k] + p2[k]) * u + (2 * p0[k] - 5 * p1[k] + 4 * p2[k] - p3[k]) * u * u + (-p0[k] + 3 * p1[k] - 3 * p2[k] + p3[k]) * u * u * u));
  };
  const pos = [], nor = [], uv = [], idx = [];
  let prevN = null;
  for (let i = 0; i <= seg; i++) {
    const t = i / seg, a = P(t), b = P(Math.min(1, t + 1e-3)), c = P(Math.max(0, t - 1e-3));
    const T = new Vec3(b[0] - c[0], b[1] - c[1], b[2] - c[2]).normalize();
    let N = prevN ? prevN.clone() : new Vec3(0, 0, 1);
    N.sub(T.clone().scale(N.dot(T)));
    if (N.len() < 1e-3) N = new Vec3(1, 0, 0);
    N.normalize();
    prevN = N;
    const B = new Vec3().cross(T, N).normalize();
    for (let j = 0; j <= rad; j++) {
      const ang = (j / rad) * Math.PI * 2, cs = Math.cos(ang), sn = Math.sin(ang);
      const n = [N.x * cs + B.x * sn, N.y * cs + B.y * sn, N.z * cs + B.z * sn];
      pos.push(a[0] + n[0] * radius, a[1] + n[1] * radius, a[2] + n[2] * radius);
      nor.push(...n); uv.push(t, j / rad);
    }
  }
  for (let i = 0; i < seg; i++) for (let j = 0; j < rad; j++) {
    const a = i * (rad + 1) + j, b = a + rad + 1;
    idx.push(a, b, a + 1, b, b + 1, a + 1);
  }
  return new Geometry(gl, { position: { size: 3, data: new Float32Array(pos) }, normal: { size: 3, data: new Float32Array(nor) }, uv: { size: 2, data: new Float32Array(uv) }, index: { data: new Uint16Array(idx) } });
}

export class Device3D {
  constructor(container, drive, bop) {
    this.d = drive; this.bop = bop;
    this.container = container;
    const renderer = new Renderer({ dpr: Math.min(2, window.devicePixelRatio), antialias: true, preserveDrawingBuffer: true });
    const gl = renderer.gl;
    gl.clearColor(0.914, 0.929, 0.945, 1);
    container.appendChild(gl.canvas);
    gl.canvas.style.display = 'block';
    gl.canvas.style.touchAction = 'none';
    this.renderer = renderer; this.gl = gl;
    this.scene = new Transform();
    this.camera = new Camera(gl, { fov: 36, near: 0.05, far: 100 });
    this.camera.position.set(1.5, 1.5, 7);
    this.orbit = new Orbit(this.camera, { element: gl.canvas, target: new Vec3(1.5, 0.6, 0), minDistance: 1.2, maxDistance: 14, ease: 0.3, inertia: 0.6 });
    this.userMoved = false;
    this.lastFocus = 'overview';
    gl.canvas.addEventListener('wheel', () => (this.userMoved = true));

    this.mats = new Map();
    this.buttons = [];
    this.pickables = [];
    this.buildEnvironment();
    this.buildDrive();
    this.buildMotorAndConveyor();

    this.raycast = new Raycast();
    this.pressed = null;
    gl.canvas.addEventListener('pointerdown', (e) => this.onDown(e));
    window.addEventListener('pointerup', () => this.onUp());
    gl.canvas.addEventListener('pointermove', (e) => this.onMove(e));
    this.ro = new ResizeObserver(() => this.resize());
    this.ro.observe(container);
    this.resize();
    this.last = performance.now();
    this.beltOffset = 0; this.motorAngle = 0;
    this.lcdKey = '';
    this.visible = true;
    const loop = () => { requestAnimationFrame(loop); if (this.visible) this.frame(); };
    loop();
  }

  // ------------------------------------------------------------------ Bausteine
  litProgram(color, metallic, roughness, tex = null, repeat = [1, 1]) {
    return new Program(this.gl, {
      vertex: LIT_VERTEX, fragment: LIT_FRAGMENT,
      uniforms: {
        uColor: { value: hex(color) }, uEmissive: { value: [0, 0, 0] }, uMetallic: { value: metallic }, uRoughness: { value: roughness },
        uUseTex: { value: tex ? 1 : 0 }, tMap: { value: tex || this.blankTex() }, uRepeat: { value: repeat }, uOffset: { value: [0, 0] },
      },
    });
  }
  blankTex() { return (this._blank ||= new Texture(this.gl)); }
  mat(color, metallic = 0.05, roughness = 0.5) {
    const key = `${color}|${metallic}|${roughness}`;
    if (!this.mats.has(key)) this.mats.set(key, this.litProgram(color, metallic, roughness));
    return this.mats.get(key);
  }
  add(parent, geometry, program, x = 0, y = 0, z = 0) {
    const m = new Mesh(this.gl, { geometry, program });
    m.position.set(x, y, z);
    m.setParent(parent);
    return m;
  }
  box(parent, w, h, d, color, x, y, z, metal, rough) { return this.add(parent, new Box(this.gl, { width: w, height: h, depth: d }), this.mat(color, metal, rough), x, y, z); }
  cyl(parent, r1, r2, h, color, metal, rough, seg = 32) { return this.add(parent, new Cylinder(this.gl, { radiusTop: r1, radiusBottom: r2, height: h, radialSegments: seg }), this.mat(color, metal, rough)); }
  label(parent, canvas, w, h, x, y, z) {
    const texture = new Texture(this.gl, { image: canvas, generateMipmaps: true, anisotropy: 8 });
    const program = new Program(this.gl, { vertex: UNLIT_VERTEX, fragment: UNLIT_FRAGMENT, uniforms: { tMap: { value: texture } }, transparent: true, cullFace: null });
    const m = this.add(parent, new Plane(this.gl, { width: w, height: h }), program, x, y, z);
    m.texture = texture;
    return m;
  }
  group(parent, x = 0, y = 0, z = 0) { const g = new Transform(); g.position.set(x, y, z); g.setParent(parent); return g; }

  buildEnvironment() {
    const s = this.scene;
    this.box(s, 6, 3.2, 0.04, '#b9bfc6', 1.4, 1.0, -0.78, 0.4, 0.6); // Montageplatte
    const floor = this.add(s, new Plane(this.gl, { width: 20, height: 20 }), this.mat('#d5dadf', 0, 0.95), 0, -0.6, 0);
    floor.rotation.x = -Math.PI / 2;
    this.box(s, 6, 0.3, 0.4, '#7d8a96', 1.4, 2.3, -0.56, 0.1, 0.7); // Kabelkanal oben
    this.box(s, 6, 0.3, 0.4, '#7d8a96', 1.4, -0.25, -0.56, 0.1, 0.7); // Kabelkanal unten
  }

  // ------------------------------------------------------------------ Umrichter
  buildDrive() {
    const W = 90 * MM, H = 166 * MM, D = 146 * MM;
    const g = this.group(this.scene, 0, H / 2 + 0.2, -0.76 + D / 2);
    const alu = ['#a8adb3', 0.8, 0.35];
    // Kühlkörper hinten mit Rippen
    this.box(g, W * 0.98, H * 0.98, D * 0.25, alu[0], 0, 0, -D * 0.37, alu[1], alu[2]);
    for (let i = -4; i <= 4; i++) this.box(g, 0.012, H * 0.98, D * 0.12, alu[0], (i * W) / 9.5, 0, -D * 0.43, alu[1], alu[2]);
    // Gehäuse
    this.box(g, W, H, D * 0.76, '#2f3338', 0, 0, D * 0.11, 0.1, 0.55);
    for (let i = -3; i <= 3; i++) this.box(g, W * 0.7, 0.006, 0.03, '#111111', 0, H / 2, D * 0.11 + i * 0.07, 0, 0.9);
    // Frontabdeckung
    const zf = D * 0.11 + D * 0.38;
    this.box(g, W * 0.92, H * 0.94, 0.04, '#43484f', 0, 0, zf, 0.05, 0.45);
    const zFace = zf + 0.02;
    this.label(g, labelCanvas([{ text: 'FU-20', font: 'bold 60px "Segoe UI", Arial' }, { text: 'Lehrumrichter 0,37 kW', font: '30px "Segoe UI", Arial' }], { w: 512, h: 160, fg: '#e8ecef' }), W * 0.8, 0.25, 0, H * 0.4, zFace + 0.002);
    // Status-LED (eigenes Material, Farbe/Leuchten pro Bild)
    this.led = this.add(g, new Sphere(this.gl, { radius: 0.018, widthSegments: 16, heightSegments: 12 }), this.litProgram('#2f9e55', 0, 0.3), W * 0.36, H * 0.4, zFace + 0.01);

    // Bedienfeld
    const bopH = 0.78, bopY = H * 0.08;
    this.box(g, W * 0.84, bopH, 0.02, '#cfd3d8', 0, bopY, zFace + 0.008, 0.05, 0.5);
    const zB = zFace + 0.02;
    // Anzeige
    this.lcdCanvas = document.createElement('canvas');
    this.lcdCanvas.width = 800; this.lcdCanvas.height = 300;
    drawLcd(this.lcdCanvas.getContext('2d'), 800, 300, { text: '', icons: {} });
    const lcdW = W * 0.74, lcdH = (lcdW * 300) / 800;
    this.box(g, lcdW + 0.04, lcdH + 0.04, 0.01, '#1b1d20', 0, bopY + bopH * 0.27, zB, 0, 0.6);
    this.lcd = this.label(g, this.lcdCanvas, lcdW, lcdH, 0, bopY + bopH * 0.27, zB + 0.0065);
    // Tasten 3 × 2
    const keyDefs = [
      { k: 'M', label: 'M', col: 0, row: 0, color: '#eceff1', fg: '#222', tip: 'M – Menü (lang: Setup)' },
      { k: 'OK', label: 'OK', col: 1, row: 0, color: '#eceff1', fg: '#222', tip: 'OK – bestätigen (lang: Schnellwahl)' },
      { k: 'up', label: '▲', col: 2, row: 0, color: '#eceff1', fg: '#222', tip: '▲ – erhöhen' },
      { k: 'stop', label: 'O', col: 0, row: 1, color: '#d8343b', fg: '#fff', tip: 'AUS (2× / lang: Austrudeln)' },
      { k: 'run', label: 'I', col: 1, row: 1, color: '#2f9e55', fg: '#fff', tip: 'EIN' },
      { k: 'down', label: '▼', col: 2, row: 1, color: '#eceff1', fg: '#222', tip: '▼ – verringern' },
    ];
    const kx = W * 0.25, ky = 0.17;
    for (const kd of keyDefs) {
      const grp = this.group(g, (kd.col - 1) * kx, bopY - bopH * 0.12 - kd.row * ky, zB + 0.02);
      const capHolder = this.group(grp);
      capHolder.rotation.x = Math.PI / 2;
      const cap = this.cyl(capHolder, 0.075, 0.08, 0.04, kd.color, 0, 0.35, 40);
      this.label(grp, labelCanvas(kd.label, { w: 128, h: 128, fg: kd.fg, font: `bold ${kd.label.length > 1 ? 52 : 70}px "Segoe UI", Arial` }), 0.13, 0.13, 0, 0, 0.0215);
      cap.key = kd.k;
      grp.key = kd.k; grp.tip = kd.tip; grp.baseZ = grp.position.z;
      this.buttons.push(grp);
      this.pickables.push(cap);
    }
    // Klemmenabdeckung mit Steuerklemmen
    this.box(g, W * 0.84, 0.42, 0.02, '#3a3f45', 0, -H * 0.33, zFace + 0.008, 0.05, 0.5);
    this.label(g, labelCanvas([{ text: 'Steuerklemmen', font: 'bold 34px "Segoe UI", Arial' }, { text: 'DI1 DI2 DI3 DI4 DIC  AI1 0V  AO1  RL1', font: '26px Consolas, monospace' }], { w: 640, h: 140, fg: '#dfe4e8' }), W * 0.8, 0.16, 0, -H * 0.29, zFace + 0.02);
    this.box(g, W * 0.76, 0.08, 0.04, '#3d8a4a', 0, -H * 0.39, zFace + 0.03, 0, 0.6);
    for (let i = 0; i < 9; i++) {
      const h = this.group(g, -W * 0.34 + i * ((W * 0.68) / 8), -H * 0.39, zFace + 0.055);
      h.rotation.x = Math.PI / 2;
      this.cyl(h, 0.012, 0.012, 0.012, '#c0c4c8', 0.9, 0.3, 12);
    }
    // Leistungsklemmen oben/unten
    const pwr = (y, text) => {
      this.box(g, W * 0.7, 0.07, 0.25, '#25282c', 0, y, D * 0.15, 0, 0.6);
      this.label(g, labelCanvas(text, { w: 512, h: 64, fg: '#e0e0e0', font: 'bold 34px "Segoe UI", Arial' }), W * 0.7, 0.0875, 0, y, D * 0.15 + 0.127);
    };
    pwr(H / 2 + 0.035, 'L1  L2  L3  PE');
    pwr(-H / 2 - 0.035, 'U  V  W  DC+ DC−');
    // Typenschild seitlich
    const tp = this.label(g, labelCanvas([
      { text: 'FU-20 Lehrumrichter (in der FCU)', font: 'bold 30px "Segoe UI", Arial' },
      { text: 'IN: 3AC 380–480 V 50/60 Hz', font: '26px "Segoe UI", Arial' },
      { text: 'OUT: 3AC 0–400 V 0–550 Hz 1,3 A', font: '26px "Segoe UI", Arial' },
      { text: '0,37 kW · IP20 · Lehrmodell', font: '26px "Segoe UI", Arial' },
    ], { w: 512, h: 256, bg: '#e9ecef', fg: '#222' }), 0.62, 0.31, W / 2 + 0.003, 0.1, D * 0.11);
    tp.rotation.y = Math.PI / 2;
  }

  // ------------------------------------------------------------------ Motor + Förderband
  buildMotorAndConveyor() {
    const grey = ['#5b6e7f', 0.5, 0.45];
    const m = this.group(this.scene, 1.45, -0.18, 0.65);
    const axisX = (parent, x = 0, y = 0, z = 0) => { const h = this.group(parent, x, y, z); h.rotation.z = Math.PI / 2; return h; };
    this.cyl(axisX(m), 0.28, 0.28, 0.7, ...grey, 40);
    for (let i = 0; i < 16; i++) {
      const a = (i / 16) * Math.PI * 2;
      const fin = this.box(m, 0.66, 0.03, 0.05, grey[0], 0, Math.cos(a) * 0.29, Math.sin(a) * 0.29, grey[1], grey[2]);
      fin.rotation.x = a;
    }
    this.cyl(axisX(m, -0.44), 0.27, 0.27, 0.18, '#4a5866', 0.4, 0.6, 32);
    this.box(m, 0.22, 0.12, 0.2, grey[0], 0.05, 0.33, 0, grey[1], grey[2]);
    this.box(m, 0.5, 0.06, 0.5, grey[0], 0, -0.3, 0, grey[1], grey[2]);
    this.cyl(axisX(m, 0.37), 0.2, 0.2, 0.04, ...grey, 32);
    // Welle (dreht sich um X)
    this.shaft = this.group(m, 0.52, 0, 0);
    this.cyl(axisX(this.shaft), 0.035, 0.035, 0.32, '#cfd4d9', 0.9, 0.25, 20);
    this.box(this.shaft, 0.2, 0.02, 0.02, '#e5a50a', 0.02, 0.035, 0, 0, 0.5);
    this.cyl(axisX(this.shaft, 0.16), 0.08, 0.08, 0.1, '#e5a50a', 0, 0.5, 24);
    this.box(this.shaft, 0.102, 0.03, 0.02, '#222222', 0.16, 0.07, 0, 0, 0.6);
    // Typenschild Motor (feste Daten; die Parameter müssen dazu passen!)
    this.label(m, labelCanvas(['3~ Mot  50 Hz  Y 400 V', '0,73 A  cos φ 0,75', '0,25 kW  1370 /min'], { w: 256, h: 128, bg: '#dde2e6', font: '22px "Segoe UI", Arial' }), 0.22, 0.11, 0.1, 0.05, 0.3);

    // Förderband
    const cv = this.group(this.scene, 2.75, 0.05, 0.65);
    const frame = ['#9aa3ab', 0.6, 0.4];
    const L = 2.2;
    for (const z of [-0.33, 0.33]) this.box(cv, L, 0.12, 0.04, frame[0], 0, 0, z, frame[1], frame[2]);
    for (const x of [-L / 2 + 0.1, L / 2 - 0.1]) for (const z of [-0.3, 0.3]) this.box(cv, 0.05, 0.62, 0.05, frame[0], x, -0.34, z, frame[1], frame[2]);
    const c = document.createElement('canvas'); c.width = 256; c.height = 64;
    const gx = c.getContext('2d'); gx.fillStyle = '#4a4f54'; gx.fillRect(0, 0, 256, 64);
    gx.fillStyle = '#7a8086'; for (let i = 0; i < 256; i += 32) gx.fillRect(i, 0, 10, 64);
    const beltTex = new Texture(this.gl, { image: c, wrapS: this.gl.REPEAT, wrapT: this.gl.REPEAT });
    this.beltProgram = this.litProgram('#ffffff', 0, 0.9, beltTex, [8, 1]);
    const belt = this.add(cv, new Plane(this.gl, { width: L - 0.1, height: 0.6 }), this.beltProgram, 0, 0.086, 0);
    belt.rotation.x = -Math.PI / 2;
    this.box(cv, L - 0.1, 0.02, 0.6, '#2b2e31', 0, 0.074, 0, 0, 0.9);
    this.rollers = [];
    for (const x of [-L / 2 + 0.05, L / 2 - 0.05]) {
      const h = this.group(cv, x, 0, 0); h.rotation.x = Math.PI / 2;
      const r = this.group(h); this.cyl(r, 0.06, 0.06, 0.62, ...frame, 20);
      this.rollers.push(r);
    }
    this.box(this.scene, 0.3, 0.36, 0.36, '#5b6e7f', 2.2 - 0.62, -0.18, 0.65, 0.4, 0.5); // Getriebe
    this.boxes = ['#e5a50a', '#3a7bd5', '#d8343b'].map((col, i) => this.box(cv, 0.22, 0.18, 0.22, col, -L / 2 + 0.3 + i * 0.7, 0.18, 0, 0, 0.6));
    this.beltLen = L;
    // Kabel Umrichter -> Motor
    this.add(this.scene, tubeGeometry(this.gl, [[0, 0.17, -0.1], [0, -0.2, 0], [0.6, -0.5, 0.4], [1.4, -0.45, 0.6], [1.5, 0.15, 0.65]], 0.025), this.mat('#e2762b', 0, 0.6));
  }

  // ------------------------------------------------------------------ Kamera
  resize() {
    const w = this.container.clientWidth || 1, h = this.container.clientHeight || 1;
    this.renderer.setSize(w, h);
    this.gl.canvas.style.width = '100%';
    this.gl.canvas.style.height = '100%';
    this.camera.perspective({ aspect: w / h });
    if (!this.userMoved) this.lastFocus === 'device' ? this.focusDevice() : this.focusOverview();
  }
  frameView(target, w, h, dir) {
    const vf = (this.camera.fov * Math.PI) / 360;
    const hf = Math.atan(Math.tan(vf) * this.camera.aspect);
    const dist = Math.max(h / 2 / Math.tan(vf), w / 2 / Math.tan(hf)) * 1.08;
    const d = new Vec3(...dir).normalize().scale(dist);
    this.orbit.target.copy(target);
    this.camera.position.copy(target).add(d);
    this.orbit.forcePosition();
  }
  focusDevice() { this.lastFocus = 'device'; this.userMoved = false; this.frameView(new Vec3(0, 1.03, 0.7), 1.0, 1.85, [0.08, 0.1, 1]); }
  focusOverview() { this.lastFocus = 'overview'; this.userMoved = false; this.frameView(new Vec3(1.55, 0.6, 0.3), 4.6, 2.9, [0.25, 0.32, 1]); }

  // ------------------------------------------------------------------ Eingaben
  pick(e) {
    const r = this.gl.canvas.getBoundingClientRect();
    const mouse = [((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1];
    this.camera.updateMatrixWorld();
    this.raycast.castMouse(this.camera, mouse);
    const hits = this.raycast.intersectBounds(this.pickables);
    if (!hits.length) return null;
    return this.buttons.find((b) => b.key === hits[0].key) || null;
  }
  onDown(e) {
    const b = this.pick(e);
    if (!b) { this.userMoved = true; return; }
    this.orbit.enabled = false;
    this.pressed = b;
    this.press(b.key, true);
  }
  onUp() {
    if (this.pressed) { this.press(this.pressed.key, false); this.pressed = null; }
    this.orbit.enabled = true;
  }
  onMove(e) {
    const b = this.pick(e);
    this.gl.canvas.style.cursor = b ? 'pointer' : 'grab';
    this.gl.canvas.title = b ? b.tip : '';
  }
  press(key, down) {
    this.bop.key(key, down);
    const b = this.buttons.find((x) => x.key === key);
    if (b) b.position.z = b.baseZ - (down ? 0.012 : 0);
  }

  // ------------------------------------------------------------------ Bild
  frame() {
    const now = performance.now();
    const dt = Math.min(0.1, (now - this.last) / 1000);
    this.last = now;
    this.orbit.update();
    const disp = this.bop.display();
    const key = JSON.stringify(disp);
    if (key !== this.lcdKey) {
      this.lcdKey = key;
      drawLcd(this.lcdCanvas.getContext('2d'), this.lcdCanvas.width, this.lcdCanvas.height, disp);
      this.lcd.texture.needsUpdate = true;
    }
    const s = this.d.s;
    const u = this.led.program.uniforms;
    const blink = Math.floor(now / 300) % 2;
    const set = (c, e) => { u.uColor.value = hex(c); u.uEmissive.value = e; };
    if (s.fault) set('#d8343b', blink ? [0.7, 0.05, 0.05] : [0.1, 0, 0]);
    else if (s.warnings.size) set('#e5a50a', blink ? [0.5, 0.35, 0] : [0.1, 0.07, 0]);
    else if (s.pulses) set('#2f9e55', [0.1, 0.55, 0.2]);
    else set('#2f9e55', blink ? [0.05, 0.3, 0.1] : [0, 0.03, 0]);
    // Motor/Band: Drehzahl r0022 -> Welle; Band über Getriebe (i = 10, Rolle r = 6 cm)
    const w = (this.d.read('r0022') / 60) * Math.PI * 2;
    this.motorAngle += w * dt * 0.25; // optisch verlangsamt
    this.shaft.rotation.x = this.motorAngle;
    const v = (w / 10) * 0.06 * 3;
    this.beltOffset += v * dt;
    this.beltProgram.uniforms.uOffset.value = [-(this.beltOffset * 8) / this.beltLen, 0];
    for (const r of this.rollers) r.rotation.y = -this.beltOffset / 0.06;
    this.boxes.forEach((b, i) => {
      const x = ((((this.beltOffset + i * 0.7) % this.beltLen) + this.beltLen) % this.beltLen) - this.beltLen / 2 + 0.15;
      b.position.x = Math.min(x, this.beltLen / 2 - 0.15);
    });
    this.renderer.render({ scene: this.scene, camera: this.camera });
  }
}
