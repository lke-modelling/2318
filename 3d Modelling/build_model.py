# 2318 Adv. feature panel (Block B, Tonkin St) - parametric 3D model
import math, json, numpy as np, ezdxf
from shapely.geometry import Polygon, box as sbox

TH = math.radians(55.0)          # plan deflection at "CHANGED DIRECTION" (scaled from plan, assumed)
S1 = 7713.0                      # s of kink = ridge (2250*3 + 963)
d1 = np.array([1.0, 0.0]); n1 = np.array([0.0, 1.0])            # n = towards back
d2 = np.array([math.cos(TH), math.sin(TH)]); n2 = np.array([-math.sin(TH), math.cos(TH)])
K = d1 * S1

def frame(s):
    return (np.zeros(2), d1, n1, 0.0) if s <= S1 + 1e-6 else (K, d2, n2, S1)

def P(s, z, off=0.0, seg=None):
    if seg is None: o, d, n, s0 = frame(s)
    else: o, d, n, s0 = ((np.zeros(2), d1, n1, 0.0) if seg == 1 else (K, d2, n2, S1))
    xy = o + d * (s - s0) + n * off
    return np.array([xy[0], xy[1], z])

meshes = {"STEEL_FRAME": [], "ALUM_CLADDING": []}
def add(layer, name, V, F): meshes[layer].append((name, np.asarray(V, float), np.asarray(F, int)))

BOXF = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]]
def member(name, p1, p2, hint, a, b, layer="STEEL_FRAME"):
    """box from p1 to p2; size a along hint (perp. to axis), b along third axis"""
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    d = p2 - p1; d /= np.linalg.norm(d)
    e1 = np.asarray(hint, float); e1 = e1 - d * (e1 @ d); e1 /= np.linalg.norm(e1)
    e2 = np.cross(d, e1)
    c = [(-1,-1),(1,-1),(1,1),(-1,1)]
    V = [p + e1*(i*a/2) + e2*(j*b/2) for p in (p1, p2) for i, j in c]
    add(layer, name, V, BOXF)

def nrm(seg): v = n1 if seg == 1 else n2; return [v[0], v[1], 0]
def fm(name, s1, z1, s2, z2, sec="200x100", seg=None):
    """member in the front (cladded) plane"""
    seg = seg or (1 if max(s1, s2) <= S1 + 1e-6 else 2)
    a, b = (100, 200) if sec == "200x100" else (80, 80)
    member(name, P(s1, z1, 0, seg), P(s2, z2, 0, seg), nrm(seg), a, b)

SFL, BPT = 11550.0, 11566.0
def clad_top(s):
    if s <= 1000: return 14710.0
    if s <= S1: return 16050 + (s - 1000) / (S1 - 1000) * 500
    if s <= 10201: return 16550 - (s - S1) / (10201 - S1) * 500
    return 16050.0
top = lambda s: clad_top(s) - 160    # centre line of top chord (200 deep, 60 clear to skin)

# ---------- front frame columns C1 200x100 ----------
for s, zt in [(0, 14650), (2250, top(2250) + 100), (4500, 14650), (6750, top(6750) + 100)]:
    fm(f"C1 col s={s}", s, BPT, s, zt)
fm("C1 col B6", 1100, 14650, 1100, top(1100) + 100)
fm("C1 col B7 ridge", S1, 15150, S1, top(S1) + 100, seg=1)
for s in (10201, 10626, 10966):
    fm(f"C1 col B5 s={s}", s, BPT, s, 16050 - 60, seg=2)
# ---------- horizontals ----------
for i, (a, b) in enumerate([(0, 2250), (2250, 4500), (4500, 6750)]):
    fm(f"B1 散通1 bottom {i}", a, 11850, b, 11850)
    fm(f"B1 散通1 mid {i}", a, 13200, b, 13200)
    fm(f"B1 散通4 top {i}", a, 14550, b, 14550)
fm("B3 散通5 seg1", 2250, 15250, S1, 15250, seg=1)
fm("B3 散通5 seg2", S1, 15250, 10966, 15250, seg=2)
fm("B1 B6 top", 1000, top(1000), 2250, top(2250), seg=1)
fm("B3 散通7 top slope", 2250, top(2250), S1, top(S1), seg=1)
fm("B3 B7 top slope", S1, top(S1), 10201, top(10201), seg=2)
fm("B1 B5 top", 10201, 15890, 10966, 15890, seg=2)
for z in (14650, 13150):
    fm(f"B1 B5 rail z={z}", 10201, z, 10966, z, seg=2)
# ---------- diagonals B4 80x80 ----------
fm("B4 B6 brace", 2250, 14700, 1100, top(1100), "B4")
fm("B4 散通6", 2250, top(2250) - 100, 6750, 15350, "B4")
fm("B4 B7 brace L", S1, top(S1) - 100, 6750, 15350, "B4", seg=1)
fm("B4 B7 brace R", S1, top(S1) - 100, 10201, 15350, "B4", seg=2)
fm("B4 B5 brace L", 10201, 15350, 10626, 15790, "B4", seg=2)
fm("B4 B5 brace R", 10966, 15350, 10626, 15790, "B4", seg=2)
fm("B4 散通2 L", 0, 13150, 2250, 11900, "B4")
fm("B4 散通2 R", 4500, 11900, 6750, 13150, "B4")
fm("B4 散通3", 0, 13250, 2250, 14500, "B4")
# ---------- rear support frames 鐵架B1-B4 ----------
rear = {0: 2226, 2250: 2466, 4500: 2466, 6750: 2466}
up = [0, 0, 1]
for s, D in rear.items():
    tag = {0: "B1", 2250: "B2", 4500: "B3", 6750: "B4"}[s]
    zb = 14855 if s else 14650
    member(f"C1 rear col 鐵架{tag}", P(s, 11366, D), P(s, zb + 100, D), [d1[0], d1[1], 0], 200, 100)
    member(f"B2 beam 鐵架{tag}", P(s, zb, 50), P(s, zb, D + 50), up, 200, 100)
    member(f"B5 brace 鐵架{tag}", P(s, 11700, D - 100), P(s, 13200, 60), [d1[0], d1[1], 0], 80, 80)
for i, (a, b) in enumerate([(0, 2250), (2250, 4500), (4500, 6750)]):
    member(f"B1 散通8/9 rear rail {i}", P(a, 14650, rear[a]), P(b, 14650, rear[b]), up, 200, 100)
# ---------- base plates ----------
def plate(name, c, along, w, l, t, zb):
    member(name, [c[0], c[1], zb], [c[0], c[1], zb + t], along, w, l)
for s in (0, 2250, 4500, 6750, 10201, 10626, 10966):
    f = frame(s); plate(f"BP-A s={s}", P(s, 0), [f[1][0], f[1][1], 0], 260, 200, 16, SFL)
for s, D in rear.items():
    plate(f"BP-B rear s={s}", P(s, 0, D), [1, 0, 0], 260, 260, 16, 11350)

# ---------- aluminium cladding (3mm skins + caps), box 220 thk on frame centre ----------
S0, SE, ZB, T, HW, J = -100.0, 11126.0, 11700.0, 3.0, 110.0, 3.0
cuts = [S0, 1000, 2250, 3375, 4500, 5625, 6750, S1, 8957, 10201, SE]
def prism(name, poly_sz, seg, off0, off1):
    pts = list(poly_sz.exterior.coords)[:-1]
    if Polygon(pts).exterior.is_ccw is False: pts = pts[::-1]
    n = len(pts)
    V = [P(s, z, off0, seg) for s, z in pts] + [P(s, z, off1, seg) for s, z in pts]
    F = []
    for i in range(1, n - 1): F += [[0, i + 1, i], [n, n + i, n + i + 1]]
    for i in range(n):
        j = (i + 1) % n; F += [[i, j, n + j], [i, n + j, n + i]]
    add("ALUM_CLADDING", name, V, F)
def outline(a, b):
    ss = sorted(set([a, b] + [c for c in (1000, S1, 10201) if a < c < b]))
    if a < 1000 < b: ss = [a, 1000 - 1e-3, 1000 + 1e-3, b] if False else ss
    return Polygon([(a, ZB), (b, ZB)] + [(s, clad_top(s if s != 1000 else (b if a >= 1000 else a))) for s in reversed(ss)])
k = 0
for a, b in zip(cuts[:-1], cuts[1:]):
    seg = 1 if b <= S1 + 1e-6 else 2
    for (za, zb) in [(ZB, 13200), (13200, 20000)]:
        pg = outline(a, b).intersection(sbox(a + J, za + J, b - J, zb - J))
        if pg.is_empty or pg.area < 1: continue
        k += 1
        prism(f"AP-F{k:02d} front skin", pg, seg, -HW, -HW + T)
        prism(f"AP-B{k:02d} back skin", pg, seg, HW - T, HW)
# top caps, soffit, end caps
topseg = [(S0, 1000), (1000, S1), (S1, 10201), (10201, SE)]
for i, (a, b) in enumerate(topseg):
    seg = 1 if b <= S1 + 1e-6 else 2
    za, zb = clad_top(a + 1e-3), clad_top(b - 1e-3)
    member(f"AP-T{i+1} top cap", P(a, za - T/2, 0, seg), P(b, zb - T/2, 0, seg), nrm(seg), 2*HW, T, "ALUM_CLADDING")
for i, (a, b) in enumerate([(S0, S1), (S1, SE)]):
    seg = 1 if i == 0 else 2
    member(f"AP-S{i+1} soffit", P(a, ZB + T/2, 0, seg), P(b, ZB + T/2, 0, seg), nrm(seg), 2*HW, T, "ALUM_CLADDING")
member("AP-E1 end cap left", P(S0 + T/2, ZB, 0, 1), P(S0 + T/2, 14710, 0, 1), nrm(1), 2*HW, T, "ALUM_CLADDING")
member("AP-E2 step cap", P(1000, 14710 - T/2, 0, 1), P(1000, 16050, 0, 1), nrm(1), 2*HW, T, "ALUM_CLADDING")
member("AP-E3 end cap right", P(SE - T/2, ZB, 0, 2), P(SE - T/2, 16050, 0, 2), nrm(2), 2*HW, T, "ALUM_CLADDING")

# ---------- export ----------
import sys, os
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
doc = ezdxf.new("R2018"); doc.units = ezdxf.units.MM
doc.layers.add("STEEL_FRAME", color=1); doc.layers.add("ALUM_CLADDING", color=4)
msp = doc.modelspace()
for layer, lst in meshes.items():
    for name, V, F in lst:
        m = msp.add_mesh(dxfattribs={"layer": layer})
        with m.edit_data() as md: md.vertices = [tuple(v) for v in V]; md.faces = [tuple(f) for f in F]
doc.saveas(os.path.join(out, "2318_Adv_Feature_3D.dxf"))
import trimesh
scene = trimesh.Scene()
js = {}
for layer, lst in meshes.items():
    ms = [trimesh.Trimesh(V, F, process=False) for _, V, F in lst]
    mm = trimesh.util.concatenate(ms); mm.fix_normals() if False else None
    col = [180, 60, 50, 255] if layer == "STEEL_FRAME" else [175, 190, 200, 255]
    mm.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=layer, baseColorFactor=col, metallicFactor=0.3, roughnessFactor=0.6, doubleSided=True))
    scene.add_geometry(mm, node_name=layer, geom_name=layer)
    js[layer] = [{"n": n, "v": np.round(V, 1).ravel().tolist(), "f": F.ravel().tolist()} for n, V, F in lst]
scene.export(os.path.join(out, "2318_Adv_Feature_3D.glb"))
json.dump(js, open(os.path.join(out, "model.json"), "w"), ensure_ascii=False, separators=(",", ":"))
for l, lst in meshes.items(): print(l, len(lst))
allv = np.vstack([V for l in meshes.values() for _, V, _ in l]); print(allv.min(0), allv.max(0))
