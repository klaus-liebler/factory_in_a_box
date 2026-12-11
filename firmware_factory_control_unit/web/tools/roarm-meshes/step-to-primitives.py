"""RoArm-M3 CAD model (STEP) -> robot-primitives.json: the visible parts of link1..link4 as prisms.

One-off offline tool (run again only when the CAD model changes); extract-robot-data.mjs turns its output into
src/workspaces/roarm/3d/robot-data.ts, the web app builds the meshes from it at load time (primitives.ts).

    python -m pip install cadquery-ocp mapbox-earcut numpy matplotlib
    python tools/roarm-meshes/step-to-primitives.py [path/to/RoArm-M3.step]

How a part becomes primitives:
- Every planar face of a solid is a candidate prism: its outline (arcs kept as polygon, so roundings stay; inner
  loops below HOLE_MIN_AREA - screw holes - dropped) extruded into the solid up to the opposite face (ray cast).
  Candidates that lie mostly outside the solid are dropped; a greedy set cover keeps the few that explain the solid
  (a bent sheet-metal bracket ends up as its 2-5 flat legs, a servo case as a rounded box and its covers).
- Screws (name contains 螺丝) become two cylinders: head and shank.
- Each distinct part is described once (in mm, its own CAD frame) and placed per instance in its link's frame.
- Servo internals (motor, board, gears), the base below the turntable and the gripper are left out: the arm carries
  a vacuum cup (rendered by the web app) and stands with its turntable on the factory's mounting plate.
"""
import json, math, re, sys
from pathlib import Path
import numpy as np
import mapbox_earcut as earcut
from matplotlib.path import Path as Path2d
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.OCP.collections import Sequence_TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_WIRE, TopAbs_REVERSED, TopAbs_FORWARD, TopAbs_IN, TopAbs_ON
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Plane, GeomAbs_Line, GeomAbs_Circle, GeomAbs_Cylinder, GeomAbs_Cone
from OCP.BRepTools import BRepTools, BRepTools_WireExplorer
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Pnt, gp_Lin, gp_Dir
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
STEP_FILE = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / 'component_3d_models/RoArm-M3.step'
ROBOT_DATA = HERE.parents[1] / 'src/workspaces/roarm/3d/robot-data.ts'
OUT_FILE = HERE / 'robot-primitives.json'

LINKS = ('link1', 'link2', 'link3', 'link4')
SKIP = re.compile(r'MOTOR|PCB-CHAZUO|GE_')  # servo internals, never visible
HOLE_MIN_AREA = 14.0  # mm^2
MIN_FACE_AREA = 3.0  # mm^2
VALID_MIN = 0.85  # share of a candidate's volume that must lie inside the solid
COVERAGE = 0.97  # stop when this share of the candidates' union is covered
RNG = np.random.default_rng(1)

# --- kinematics: the arm's pose in the STEP file ---------------------------------------------------------------
# CHAIN as generated into robot-data.ts. The STEP model stands with the shoulder upright and the forearm horizontal
# (elbow at +90 deg); its turntable axis is at x = 7 mm and the top of the servo mounting plate (= URDF z 1.5 mm,
# the robot seat) at z = 72.6 mm. Checked against the old Waveshare link meshes: all four links agree to 1-4 mm.
CHAIN = []
for m in re.finditer(r'\{ name: "(\w+)", mesh: (?:"\w+"|null), jointType: "\w+", origin: \[([^\]]*)\], quat: \[([^\]]*)\](?:, axis: \[([^\]]*)\])?',
                     ROBOT_DATA.read_text(encoding='utf-8')):
    vec = lambda s: np.array([float(v) for v in s.split(',')]) if s else None
    CHAIN.append(dict(name=m[1], origin=vec(m[2]), quat=vec(m[3]), axis=vec(m[4])))
STEP_OFFSET_MM = np.array([7.0, 0.0, 71.1])
SEAT_Z_M = 0.0015  # top of the servo mounting plate in link1's frame: the robot stands here
STEP_JOINTS = [0, 0, math.pi / 2, 0, 0]


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_quat(R):
    w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def link_frames(q):
    T, out, k = np.eye(4), {}, 0
    for s in CHAIN:
        L = np.eye(4); L[:3, :3] = quat_matrix(s['quat']); L[:3, 3] = s['origin']; T = T @ L
        if s['axis'] is not None:
            a = s['axis'] / np.linalg.norm(s['axis']); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
            R = np.eye(4); R[:3, :3] = np.eye(3) + math.sin(q[k]) * K + (1 - math.cos(q[k])) * K @ K; k += 1; T = T @ R
        out[s['name']] = T.copy()
    return out


FRAMES = link_frames(STEP_JOINTS)


def to_link(link, M):
    """STEP placement (4x4, mm) -> position (m) and rotation in the link's frame"""
    T = FRAMES[link]; R = T[:3, :3].T
    return R @ ((M[:3, 3] - STEP_OFFSET_MM) / 1000 - T[:3, 3]), R @ M[:3, :3]


def link_of(n, c):
    """Which link a top-level component moves with, by name and position (STEP mm)"""
    x, y, z = c
    if any(k in n for k in ('General Driver', '多功能底座', 'WIFI', 'DC5521', 'OLED', '舵机安装座')): return 'base'
    if n.startswith('ST3215') and '无舵盘' not in n:
        if z < 74: return 'base'  # turntable servo
        if x > 250: return 'gripper'
        return 'link3' if z > 340 else 'link1'  # elbow + wrist pitch servos sit on the forearm; else shoulder
    if z < 74 and x < 60: return 'base'
    if x > 250 or any(k in n for k in ('夹头', 'LED', 'M10')): return 'gripper'
    if '手腕b' in n or 234 < x < 250: return 'link5'
    if '手腕a' in n or '无舵盘' in n or (175 < x < 234 and z > 330): return 'link4'
    if any(k in n for k in ('ELBOW-B', 'LEG-HOLDER', '碳纤维', 'M3*22')): return 'link3'
    if z > 340 and x > 40 and abs(y) > 13 and 'PA2' in n: return 'link3'
    if any(k in n for k in ('SHOULDER', '铝型材', 'ELBOW-A', 'CM5')): return 'link2'
    if 112 < z < 132 and abs(y) > 36: return 'link2'  # shoulder horn screws
    if z > 340 and x < 50: return 'link2'  # elbow horn screws
    return 'link1'

# --- STEP access ------------------------------------------------------------------------------------------------


def name(label):
    a = TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else '?'


def referred(st, label):
    ref = TDF_Label()
    return ref if st.IsReference_s(label) and st.GetReferredShape_s(label, ref) else label


def components(st, label):
    kids = Sequence_TDF_Label(); st.GetComponents_s(referred(st, label), kids)
    return [kids.Value(i) for i in range(1, kids.Length() + 1)]


def placement(loc):
    t = loc.Transformation(); M = np.eye(4)
    for i in range(3):
        for j in range(4): M[i, j] = t.Value(i + 1, j + 1)
    return M


def bbox(shape):
    b = Bnd_Box(); BRepBndLib.Add_s(shape, b); p0, p1 = b.CornerMin(), b.CornerMax()
    return np.array([p0.X(), p0.Y(), p0.Z()]), np.array([p1.X(), p1.Y(), p1.Z()])


def bbox_center(shape):
    lo, hi = bbox(shape); return (lo + hi) / 2

# --- planar outlines ------------------------------------------------------------------------------------------


def arc_segments(r, angle):
    step = math.pi / 4 if r <= 2.5 else (math.pi / 6 if r <= 8 else math.pi / 10)
    return max(1, math.ceil(abs(angle) / step - 1e-6))


def edge_points(edge):
    c = BRepAdaptor_Curve(edge); a, b = c.FirstParameter(), c.LastParameter()
    if c.GetType() == GeomAbs_Line: ts = [a, b]
    elif c.GetType() == GeomAbs_Circle: ts = list(np.linspace(a, b, arc_segments(c.Circle().Radius(), b - a) + 1))
    else:
        d = GCPnts_QuasiUniformDeflection(c, 0.15)
        ts = [d.Parameter(i) for i in range(1, d.NbPoints() + 1)] if d.IsDone() else [a, b]
    if edge.Orientation() != TopAbs_FORWARD: ts = ts[::-1]
    return [c.Value(t) for t in ts]


def simplify(pts, tol=0.04):
    """drops points lying on the straight line between their neighbours"""
    i = 0
    while len(pts) > 3 and i < len(pts):
        a, b, c = np.array(pts[i - 1]), np.array(pts[i]), np.array(pts[(i + 1) % len(pts)])
        ab, ac = b - a, c - a; L = np.linalg.norm(ac)
        if L > 1e-9 and abs(ab[0] * ac[1] - ab[1] * ac[0]) / L < tol and 0 <= ab @ ac <= ac @ ac: pts.pop(i); i = max(0, i - 1)
        else: i += 1
    return pts


def loop2d(wire, face, o, X, Y):
    pts = []
    ex = BRepTools_WireExplorer(wire, face)
    while ex.More():
        for p in edge_points(ex.Current()):
            q = np.array([p.X(), p.Y(), p.Z()]) - o; uv = (float(q @ X), float(q @ Y))
            if not pts or math.dist(uv, pts[-1]) > 0.05: pts.append(uv)
        ex.Next()
    if len(pts) > 2 and math.dist(pts[0], pts[-1]) < 0.05: pts.pop()
    return simplify(pts)


def signed_area(loop):
    a = np.asarray(loop); return 0.5 * float(a[:, 0] @ np.roll(a[:, 1], -1) - a[:, 1] @ np.roll(a[:, 0], -1))

# --- prisms -----------------------------------------------------------------------------------------------------


class Prism:
    """outline (outer + holes, mm in the X/Y basis) at origin o, extruded by depth along N"""
    def __init__(s, o, X, Y, N, depth, outer, holes):
        s.o, s.X, s.Y, s.N, s.depth, s.outer, s.holes = o, X, Y, N, depth, outer, holes
        s.po, s.ph = Path2d(np.array(outer)), [Path2d(np.array(h)) for h in holes]
        s.volume = (abs(signed_area(outer)) - sum(abs(signed_area(h)) for h in holes)) * depth

    def contains(s, P):
        q = P - s.o; uv = np.c_[q @ s.X, q @ s.Y]; w = q @ s.N
        inside = (w >= -0.05) & (w <= s.depth + 0.05) & s.po.contains_points(uv, radius=0.05)
        for h in s.ph: inside &= ~h.contains_points(uv, radius=-0.05)
        return inside

    def samples(s, n):
        a = np.array(s.outer); lo, hi = a.min(0), a.max(0); found = []
        for _ in range(40):
            uv = lo + RNG.random((n * 4, 2)) * (hi - lo)
            m = s.po.contains_points(uv)
            for h in s.ph: m &= ~h.contains_points(uv)
            found.extend(uv[m])
            if len(found) >= n: break
        uv = np.array(found[:n]).reshape(-1, 2); w = RNG.random(len(uv)) * s.depth
        return s.o + uv[:, :1] * s.X + uv[:, 1:2] * s.Y + w[:, None] * s.N


def face_area(f):
    g = GProp_GProps(); BRepGProp.SurfaceProperties_s(f, g); return g.Mass()


def candidates(solid):
    hit = IntCurvesFace_ShapeIntersector(); hit.Load(solid, 1e-4)
    out = []
    e = TopExp_Explorer(solid, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current()); e.Next()
        s = BRepAdaptor_Surface(f)
        if s.GetType() != GeomAbs_Plane or face_area(f) < MIN_FACE_AREA: continue
        ax = s.Plane().Position()
        o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        X = np.array([ax.XDirection().X(), ax.XDirection().Y(), ax.XDirection().Z()])
        Y = np.array([ax.YDirection().X(), ax.YDirection().Y(), ax.YDirection().Z()])
        outward = np.cross(X, Y) * (-1 if f.Orientation() == TopAbs_REVERSED else 1)
        ow = BRepTools.OuterWire_s(f)
        outer = loop2d(ow, f, o, X, Y)
        if len(outer) < 3: continue
        holes = []
        we = TopExp_Explorer(f, TopAbs_WIRE)
        while we.More():
            w = TopoDS.Wire(we.Current()); we.Next()
            if not w.IsSame(ow):
                h = loop2d(w, f, o, X, Y)
                if len(h) > 2 and abs(signed_area(h)) >= HOLE_MIN_AREA: holes.append(h)
        depths = []
        for p in Prism(o, X, Y, -outward, 1e-3, outer, holes).samples(5):
            hit.Perform(gp_Lin(gp_Pnt(*(p - outward * 1e-3)), gp_Dir(*(-outward))), 0.0, 1e4)
            ds = sorted(hit.WParameter(i) for i in range(1, hit.NbPnt() + 1) if hit.WParameter(i) > 0.02)
            if ds: depths.append(ds[0])
        if depths: out.append(Prism(o, X, Y, -outward, float(np.median(depths)), outer, holes))
    return out


def inside_share(solid, pts):
    c = BRepClass3d_SolidClassifier(solid); n = 0
    for p in pts:
        c.Perform(gp_Pnt(*p), 1e-3); n += c.State() in (TopAbs_IN, TopAbs_ON)
    return n / max(1, len(pts))


def prisms_of(solid):
    valid = [c for c in candidates(solid) if c.volume >= 1.0 and inside_share(solid, c.samples(60)) >= VALID_MIN]
    if not valid: return [], 0.0
    P = np.concatenate([c.samples(int(np.clip(c.volume / 2, 30, 1500))) for c in valid])
    M = np.array([c.contains(P) for c in valid])
    covered, chosen = np.zeros(len(P), bool), []
    while covered.mean() < COVERAGE:
        gain = (M & ~covered).sum(1); k = int(gain.argmax())
        if gain[k] < 0.004 * len(P): break
        chosen.append(valid[k]); covered |= M[k]
    return chosen, covered.mean()


def encode_prism(c):
    """outer loop counter-clockwise, holes clockwise in the basis x, y = n x x (the web app's), cap triangles
    counter-clockwise (they face +n at the far end, the near cap reverses them)"""
    flip = 1 if np.dot(np.cross(c.N, c.X), c.Y) > 0 else -1
    loops = [np.array([(u, flip * v) for u, v in l]) for l in [c.outer] + c.holes]
    loops = [l if (signed_area(l) > 0) == (i == 0) else l[::-1] for i, l in enumerate(loops)]
    flat = np.concatenate(loops)
    tri = earcut.triangulate_float64(flat, np.cumsum([len(l) for l in loops]).astype(np.uint32)).reshape(-1, 3)
    a, b, cc = flat[tri[:, 0]], flat[tri[:, 1]], flat[tri[:, 2]]
    cw = (b[:, 0] - a[:, 0]) * (cc[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (cc[:, 0] - a[:, 0]) < 0
    tri[cw] = tri[cw][:, ::-1]
    return dict(o=r(c.o, 2), x=r(c.X, 4), n=r(c.N, 4), d=round(c.depth, 2), l=[r(l.ravel(), 2) for l in loops], t=tri.ravel().tolist())

# --- screws: head + shank -----------------------------------------------------------------------------------------


def face_nodes(f):
    loc = TopLoc_Location(); t = BRep_Tool.Triangulation_s(f, loc)
    if t is None: return np.zeros((0, 3))
    tr = loc.Transformation()
    return np.array([[p.X(), p.Y(), p.Z()] for p in (t.Node(i).Transformed(tr) for i in range(1, t.NbNodes() + 1))])


def screw(shape, proto_name):
    BRepMesh_IncrementalMesh(shape, 0.05, False, 0.3, True)
    faces = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face(e.Current()); e.Next(); s = BRepAdaptor_Surface(f)
        if s.GetType() == GeomAbs_Cylinder: ax, radius = s.Cylinder().Axis(), s.Cylinder().Radius()
        elif s.GetType() == GeomAbs_Cone: ax, radius = s.Cone().Axis(), None
        else: continue
        pts = face_nodes(f)
        if not len(pts): continue
        d = np.array([ax.Direction().X(), ax.Direction().Y(), ax.Direction().Z()])
        o = np.array([ax.Location().X(), ax.Location().Y(), ax.Location().Z()])
        if radius is None: radius = np.linalg.norm((pts - o) - np.outer((pts - o) @ d, d), axis=1).max()
        faces.append((d, o, radius, pts))
    d, o = faces[0][0], faces[0][1]
    a = (np.concatenate([f[3] for f in faces]) - o) @ d
    head = max(faces, key=lambda f: f[2]); ha = (head[3] - o) @ d
    m = re.search(r'(?:M|PA|KM|CM)(\d+(?:\.\d+)?)', proto_name)
    shank_r = float(m[1]) / 2 if m else min(f[2] for f in faces)
    lo, hi, h0, h1 = a.min(), a.max(), ha.min(), ha.max()
    shank = (lo, h0) if (h0 + h1) / 2 > (lo + hi) / 2 else (h1, hi)
    x = np.cross(d, [1, 0, 0] if abs(d[0]) < 0.9 else [0, 1, 0]); x /= np.linalg.norm(x)
    out = [dict(o=r(o + h0 * d, 2), x=r(x, 4), n=r(d, 4), d=round(h1 - h0, 2), c=[round(head[2], 2), 10])]
    if shank[1] - shank[0] > 0.3:
        out.append(dict(o=r(o + shank[0] * d, 2), x=r(x, 4), n=r(d, 4), d=round(shank[1] - shank[0], 2), c=[round(shank_r, 2), 6]))
    return out

# --- assembly walk --------------------------------------------------------------------------------------------


def r(v, k): return [round(float(x), k) for x in np.ravel(v)]


def main():
    doc = TDocStd_Document(TCollection_ExtendedString('doc'))
    reader = STEPCAFControl_Reader(); reader.SetNameMode(True)
    if reader.ReadFile(str(STEP_FILE)) != 1: sys.exit(f'cannot read {STEP_FILE}')
    reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label(); st.GetFreeShapes(roots)
    parts, part_names, placements = [], {}, {l: [] for l in LINKS}

    def leaf(label, M, link):
        proto = referred(st, label); pn = name(proto)
        if SKIP.search(pn): return
        p, R = to_link(link, M)
        lo, hi = bbox(st.GetShape_s(proto))
        corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]) / 1000
        if link == 'link1' and (corners @ R.T + p)[:, 2].min() < SEAT_Z_M - 1e-4:
            print(f'{pn}: reaches below the robot seat (into the unrendered base), left out')
            return
        if pn not in part_names:
            shape = st.GetShape_s(proto)
            if '螺丝' in pn: prims, cov = screw(shape, pn), 1.0
            else:
                chosen, cov = prisms_of(shape); prims = [encode_prism(c) for c in chosen]
            part_names[pn] = len(parts); parts.append(dict(name=pn, prisms=prims))
            print(f'{pn}: {len(prims)} prisms, {cov:.0%} covered', flush=True)
        placements[link].append([part_names[pn], *r(p, 5), *r(matrix_quat(R), 4)])

    def walk(label, M, link):
        M = M @ placement(st.GetLocation_s(label))
        kids = components(st, label)
        if not kids: leaf(label, M, link)
        for k in kids: walk(k, M, link)

    for label in components(st, roots.Value(1)):
        link = link_of(name(label), bbox_center(st.GetShape_s(label)))
        if link in LINKS: walk(label, np.eye(4), link)
    OUT_FILE.write_text(json.dumps(dict(source=STEP_FILE.name, parts=parts, placements=placements), ensure_ascii=False, separators=(',', ':')), encoding='utf-8')
    print({l: len(v) for l, v in placements.items()}, len(parts), 'parts ->', OUT_FILE)


if __name__ == '__main__':
    main()
