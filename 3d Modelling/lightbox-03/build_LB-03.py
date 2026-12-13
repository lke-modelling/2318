# Light box bay 3 (2150 x 1240) 3D - per LB-01 Rev G settings. X along width, Y towards street (+), Z up. mm.
import json, sys, os, math, numpy as np, ezdxf
W, H = 2150.0, 1240.0; NTL, NBL, NL = 20.0, 30.0, 150.0   # notches at LEFT for bay 3
G = 5.0; T = 5.0
XV = 0.0; FF = -60.0; X0 = -260.0
M = []
BOXF = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]]
def box(layer, mat, name, x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    V = [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0),(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)]
    M.append((layer, mat, name, np.array(V, float), np.array(BOXF)))
def rod(layer, mat, name, A, B, w, h, hint=(0, 1, 0)):
    A, B = np.asarray(A, float), np.asarray(B, float); d = B - A; d /= np.linalg.norm(d)
    e1 = np.asarray(hint, float); e1 = e1 - d * (e1 @ d); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
    c = [(-1,-1),(1,-1),(1,1),(-1,1)]
    M.append((layer, mat, name, np.array([p + e1*(i*w/2) + e2*(j*h/2) for p in (A, B) for i, j in c]), np.array(BOXF)))
def cyl(layer, mat, name, A, B, r, n=12):
    A, B = np.asarray(A, float), np.asarray(B, float); d = B - A; L = np.linalg.norm(d); d /= L
    e1 = np.cross(d, [0, 0, 1] if abs(d[2]) < 0.9 else [1, 0, 0]); e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
    ring = [r * (math.cos(2*math.pi*k/n) * e1 + math.sin(2*math.pi*k/n) * e2) for k in range(n)]
    V = [A + q for q in ring] + [B + q for q in ring] + [A, B]; F = []
    for k in range(n):
        j = (k + 1) % n; F += [[k, j, n + j], [k, n + j, n + k], [2*n, j, k], [2*n+1, n + k, n + j]]
    M.append((layer, mat, name, np.array(V), np.array(F)))


def earclip(P):
    idx = list(range(len(P))); tris = []
    def area(a, b, c): return (P[b][0]-P[a][0])*(P[c][1]-P[a][1]) - (P[b][1]-P[a][1])*(P[c][0]-P[a][0])
    sgn = 1 if sum(P[i][0]*P[(i+1)%len(P)][1]-P[(i+1)%len(P)][0]*P[i][1] for i in range(len(P))) > 0 else -1
    while len(idx) > 3:
        for k in range(len(idx)):
            a, b, c = idx[k-1], idx[k], idx[(k+1)%len(idx)]
            if area(a, b, c) * sgn <= 1e-9: continue
            if any(area(a, b, p)*sgn >= 0 and area(b, c, p)*sgn >= 0 and area(c, a, p)*sgn >= 0 for p in idx if p not in (a, b, c)): continue
            tris.append((a, b, c)); idx.pop(k); break
    tris.append(tuple(idx)); return tris
def plate_xz(layer, mat, name, pts, y0, y1):    # flat plate: outline in (x, z), thickness along y
    n = len(pts); V = [(x, y0, z) for x, z in pts] + [(x, y1, z) for x, z in pts]; F = []
    for a, b, c in earclip(pts): F += [[a, c, b], [n + a, n + b, n + c]]
    for i in range(n):
        j = (i + 1) % n; F += [[i, j, n + j], [i, n + j, n + i]]
    M.append((layer, mat, name, np.array(V, float), np.array(F)))
EX, ST, LB, FAB = "EXISTING_STEEL", "LIGHTBOX_STEEL", "LIGHTBOX_ALUM_LED", "FABRIC"
# ---------------- existing steel: B1 top/bottom (200 wide, 100 deep), side columns, BK2/ST2 cleats, B4 brace
box(EX, "exist", "B1 200x100 top", -100, W + 100, X0, FF, H, H + 100)
box(EX, "exist", "B1 200x100 bottom", -100, W + 100, X0, FF, -100, 0)
box(EX, "exist", "C1 column left", -100, 0, X0, FF, -100, H + 100)
box(EX, "exist", "C1 column right", W, W + 100, X0, FF, -100, H + 100)
box(EX, "cleat", "BK2/ST2 cleat top-left (notch 150x20)", 0, NL, X0, FF, H - NTL, H)          # 掌板 covers full B1 width to its edges
box(EX, "cleat", "BK2/ST2 cleat bottom-left (notch 150x30)", 0, NL, X0, FF, 0, NBL)
yb = X0 + 100   # B4 centred on B1
# B4 80x80 runs between the two vertical posts (welded to C1 faces both ends); from back: top-left -> bottom-right
_bA, _bB = np.array([0.0, yb, 80.0]), np.array([W, yb, H - 50.0])
rod(EX, "brace", "B4 80x80 diagonal brace, welded to posts both ends", _bA, _bB, 80, 80, hint=(0, 1, 0))
# ---------------- red A angles (perimeter, corner at FF) + B mid angle
def A_h(name, xa, xb, zf, inward):     # horizontal run: leg along y on member face z=zf, vertical leg into opening at y FF-5..FF
    s = 1 if inward > 0 else -1
    box(ST, "red", name + " leg-y", xa, xb, FF - 50, FF, zf, zf + s * T)
    box(ST, "red", name + " leg-z", xa, xb, FF - T, FF, zf, zf + s * 50)
def A_v(name, za, zb, xf, inward):
    s = 1 if inward > 0 else -1
    box(ST, "red", name + " leg-y", xf, xf + s * T, FF - 50, FF, za, zb)
    box(ST, "red", name + " leg-x", xf, xf + s * 50, FF - T, FF, za, zb)
A_h("A top", NL + G, W - G, H - G, -1); A_h("A top (notch)", G, NL + G, H - NTL - G, -1)
A_h("A bottom", NL + G, W - G, G, +1); A_h("A bottom (notch)", G, NL + G, NBL + G, +1)
A_v("A left", NBL + G, H - NTL - G, G, +1); A_v("A right", G, H - G, W - G, -1)
A_h("B mid angle", G + 50, W - G - 50, H / 2 - 25, +1)
box(ST, "red", "C 50x6 flat bar (centre)", W / 2 - 25, W / 2 + 25, FF - T - 3 - 6, FF - T - 3, G + 5, H - G - 5)   # boards A-D bear 20 each side, 10 gap
# ---------------- M LED backboard + G LED strips
_bp = [(NL + G + T, G + T), (W - G - T, G + T), (W - G - T, H - G - T), (NL + G + T, H - G - T), (NL + G + T, H - NTL - G - T),
       (G + T, H - NTL - G - T), (G + T, NBL + G + T), (NL + G + T, NBL + G + T)]
# M LED board in 4 pieces A/B/C/D (as seen from back), screwed to red angles; at centre flat bar C & mid angle B: 10 gap, 20 bearing each side
from shapely.geometry import Polygon, box as sbox
_full = Polygon(_bp); XM, ZM = W / 2, H / 2
_quads = {"A": (XM + 5, 0, W, ZM - 5), "B": (0, 0, XM - 5, ZM - 5), "C": (XM + 5, ZM + 5, W, H), "D": (0, ZM + 5, XM - 5, H)}
_screws = []
for q, (x0, z0, x1, z1) in _quads.items():
    pg = _full.intersection(sbox(x0, z0, x1, z1)).simplify(0.01)
    pts = list(pg.exterior.coords)[:-1]
    plate_xz(LB, "board", f"M LED board {q} (3mm, screwed to red angles)", pts, FF - T - 3, FF - T)
    # screws @~300 around the edge, 20 in from outer edges (on A legs), 10 in from centre edges (20 bearing)
    bx0, bz0, bx1, bz1 = pg.bounds
    for (ua, ub, fixed, axis) in [(bx0, bx1, bz0, "x"), (bx0, bx1, bz1, "x"), (bz0, bz1, bx0, "z"), (bz0, bz1, bx1, "z")]:
        n = max(2, math.ceil((ub - ua - 60) / 300) + 1)
        for k in range(n):
            u = ua + 30 + k * (ub - ua - 60) / (n - 1)
            centre_edge = (axis == "x" and abs(fixed - ZM) < 10) or (axis == "z" and abs(fixed - XM) < 10)
            inset = 10 if centre_edge else 20
            if axis == "x": px, pz = u, fixed + (inset if fixed == bz0 else -inset)
            else: px, pz = fixed + (inset if fixed == bx0 else -inset), u
            if pg.buffer(-5).contains(Polygon([(px-1,pz-1),(px+1,pz-1),(px+1,pz+1),(px-1,pz+1)])): _screws.append((px, pz))
for px, pz in _screws: cyl(LB, "hinge", "screw to red angle", (px, FF - T - 3 - 2, pz), (px, FF - T - 3, pz), 4, 8)
z = 150.0
while z < H - 100:
    if abs(z - H / 2) > 60:
        for (a, b) in [(G + 90, W / 2 - 60), (W / 2 + 60, W - G - 90)]: box(LB, "led", "G LED strip", a, b, FF - T, FF - T + 14, z - 7, z + 7)
    z += 150
# ---------------- H doors (3mm, flush with B1 back face), hinges, locks
for nm, a, b, hx in [("H door A (left hinge)", G + 10, W / 2 - 2.5, G + 10), ("H door B (right hinge)", W / 2 + 2.5, W - G - 10, W - G - 10)]:
    if a < NL:   # door A cut at both corners to clear the 掌板 (150x20 top / 150x30 bottom, +5 clearance)
        CX, CT, CB = NL + 5, NTL + 5, NBL + 5
        plate_xz(LB, "door", nm + " (corners cut for 掌板)", [(a, CB), (CX, CB), (CX, 0), (b, 0), (b, H), (CX, H), (CX, H - CT), (a, H - CT)], X0, X0 + 3)
    else:
        box(LB, "door", nm, a, b, X0, X0 + 3, 0, H)
    for zz in (180, H - 180): cyl(LB, "hinge", "J hinge", (hx, X0 - 8, zz - 40), (hx, X0 - 8, zz + 40), 8)
    lx = b - 40 if hx < W / 2 else a + 40
    cyl(LB, "hinge", "K lock", (lx, X0 - 15, H / 2), (lx, X0 + 3, H / 2), 12)
# ---------------- front set N / P / E @300, S rod continuous, fabric
def positions(L, lo, hi):
    n = math.ceil((hi - lo) / 300); return [lo + k * (hi - lo) / n for k in range(n + 1)]
def edge_set(edge, u):
    # profile in (y, d): d = distance outward from member face (positive into member side)
    if edge in ("top", "left", "right"):
        parts = [("N", "green", -60, -10, -5, 0), ("P", "blue", -35, 15, -10, -5), ("P", "blue", 10, 15, -10, 40), ("E", "pin", -4, -1, -30, -10)]
    else:
        parts = [("N", "green", -60, -10, -5, 0), ("N", "green", -15, -10, 0, 50), ("P", "blue", -35, 15, 50, 55), ("P", "blue", 10, 15, 50, 105), ("E", "pin", -4, -1, 30, 50)]
    for tag, mat, y0, y1, d0, d1 in parts:
        if tag == "P": continue      # Rev H: P runs continuous (drawn below)
        lay = ST if tag != "E" else LB
        half = 25 if tag != "E" else 3
        if edge == "top": box(lay, mat, f"{tag} @300", u - half, u + half, y0, y1, H + d0, H + d1)
        if edge == "bottom": box(lay, mat, f"{tag} @300", u - half, u + half, y0, y1, -d1, -d0)
        if edge == "left": box(lay, mat, f"{tag} @300", -d1, -d0, y0, y1, u - half, u + half)
        if edge == "right": box(lay, mat, f"{tag} @300", W + d0, W + d1, y0, y1, u - half, u + half)
for u in positions(W, G + 50, W - G - 50): edge_set("top", u); edge_set("bottom", u)
for u in positions(H, G + 50, H - G - 50)[1:-1]: edge_set("left", u); edge_set("right", u)
# Rev H: P (blue 50x50x5 angle) continuous around the full perimeter
PT = [(-35, 15, -10, -5), (10, 15, -10, 40)]; PB = [(-35, 15, 50, 55), (10, 15, 50, 105)]
xa, xb = G, W - G
for y0, y1, d0, d1 in PT:
    box(ST, "blue", "P continuous top", xa, xb, y0, y1, H + d0, H + d1)
for y0, y1, d0, d1 in PB:
    box(ST, "blue", "P continuous bottom", xa, xb, y0, y1, -d1, -d0)
for y0, y1, d0, d1 in PT:
    box(ST, "blue", "P continuous left", -d1, -d0, y0, y1, G, H - G)
    box(ST, "blue", "P continuous right", W + d0, W + d1, y0, y1, G, H - G)
# Rev J: 3M fabric F wraps round P (blue) angle on all 4 edges; hem with S rod sits inside the angle; plastic strap hooks hem to pin E
# profile drawn for the BOTTOM edge in (y, z); other edges mapped: top z'=H-60-z, left x=60+z, right x=W-60-z
def m_edge(edge, y, z, u):
    if edge == "bottom": return (u, y, z)
    if edge == "top": return (u, y, H - 60 - z)
    if edge == "left": return (60 + z, y, u)
    return (W - 60 - z, y, u)
def ebox(edge, layer, mat, name, ya, yb, za, zb, ua, ub):
    p = [m_edge(edge, y, z, u) for y in (ya, yb) for z in (za, zb) for u in (ua, ub)]
    xs, yy, zs = zip(*p); box(layer, mat, name, min(xs), max(xs), min(yy), max(yy), min(zs), max(zs))
YF = 16.0                                   # fabric face just in front of P vertical leg (y 10..15)
FW = [(8, YF + 1, -108, -107, "wrap under P leg tip"), (8, 9, -107, -57, "behind P leg"), (-30, 9, -57, -56, "return inside angle")]
box(FAB, "fabric", "F 3M fabric face", -46, W + 46, YF, YF + 1, -107, H + 47)
for edge, (ua, ub) in [("bottom", (-46, W + 46)), ("top", (-46, W + 46)), ("left", (-107, H + 47)), ("right", (-107, H + 47))]:
    for ya, yb, za, zb, nm in FW:
        if edge != "bottom" and nm.startswith("return"): ya = -8    # top/sides: N flat bar sits on P, fabric return stops at N
        ebox(edge, FAB, "fabric", f"F {nm} ({edge})", ya, yb, za, zb, ua, ub)
    us = positions(W, G + 50, W - G - 50) if edge in ("bottom", "top") else positions(H, G + 50, H - G - 50)[1:-1]
    hint = (1, 0, 0) if edge in ("bottom", "top") else (0, 0, 1)
    # strap: fabric end -> round back edge of P -> sideways round the green N piece -> hooks pin E
    if edge == "bottom": path = [(-30, -58, 0), (-39, -58, 0), (-39, -47, 0), (-22, -46, 34), (-7, -44, 34), (-3, -42, 0)]
    else: path = [(-8, -57, 0), (-14, -57, 34), (-39, -57, 34), (-39, -47, 34), (-8, -45, 34), (-3, -40, 0)]
    for u in us:
        for (y0, z0, d0), (y1, z1, d1) in zip(path, path[1:]):
            rod(FAB, "strap", "plastic strap round N to pin E", m_edge(edge, y0, z0, u + d0), m_edge(edge, y1, z1, u + d1), 12, 2, hint)
# S 15mm rod: kept at original position (continuous loop, Rev G/H)
ys = -2.5; zt, zb_, xl, xr = H - 37.5, -22.5, 37.5, W - 37.5
cyl(LB, "rod", "S 15mm rod top", (xl, ys, zt), (xr, ys, zt), 7.5)
cyl(LB, "rod", "S 15mm rod bottom", (xl, ys, zb_), (xr, ys, zb_), 7.5)
cyl(LB, "rod", "S 15mm rod left", (xl, ys, zb_), (xl, ys, zt), 7.5)
cyl(LB, "rod", "S 15mm rod right", (xr, ys, zb_), (xr, ys, zt), 7.5)

# ---------------- existing aluminium ad frame AL02 (posts) / AL03 (rails) around the bay - for relationship only
# per Panel 1 model: frame box N -425..75 (500 deep), fabric at N 60; steel C1 plane SP=-175 -> here y = N + 15 (B1 centre -160)
AL = "ALUM_CLADDING"; AY0, AY1 = -410.0, 90.0; TS = 3.0
def skin_box(name, x0, x1, y0, y1, z0, z1):
    box(AL, "alum", name + " face", x0, x1, y1 - TS, y1, z0, z1)
    box(AL, "alum", name + " back", x0, x1, y0, y0 + TS, z0, z1)
    if z1 - z0 < x1 - x0:   # horizontal rail: top & bottom skins
        box(AL, "alum", name + " bottom", x0, x1, y0, y1, z0, z0 + TS); box(AL, "alum", name + " top", x0, x1, y0, y1, z1 - TS, z1)
    else:
        box(AL, "alum", name + " side L", x0, x0 + TS, y0, y1, z0, z1); box(AL, "alum", name + " side R", x1 - TS, x1, y0, y1, z0, z1)
EXT = 500.0
skin_box("AL02 post left", -102.5, 2.5, AY0, AY1, -102.5 - EXT, H + 102.5 + EXT)
skin_box("AL02 post right", W - 2.5, W + 102.5, AY0, AY1, -102.5 - EXT, H + 102.5 + EXT)
for nm, za, zb in [("AL03 rail bottom", -102.5, 2.5), ("AL03 rail top", H - 2.5, H + 102.5)]:
    skin_box(nm, 2.5, W - 2.5, AY0, AY1, za, zb)
    skin_box(nm + " (next bay L)", -102.5 - EXT, -102.5, AY0, AY1, za, zb)
    skin_box(nm + " (next bay R)", W + 102.5, W + 102.5 + EXT, AY0, AY1, za, zb)

# ---------------- export
# mirror so that, seen from the street (+Y), notches are on the LEFT as in the site PDF
M = [(l, m_, n, np.column_stack((W - V[:, 0], V[:, 1], V[:, 2])), F[:, ::-1].copy()) for l, m_, n, V, F in M]
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
COL = {"exist": (90, 98, 104), "cleat": (70, 76, 82), "brace": (110, 118, 124), "red": (200, 50, 40), "green": (60, 200, 70), "blue": (20, 50, 170),
       "pin": (220, 60, 220), "rod": (27, 107, 47), "board": (239, 230, 220), "led": (20, 70, 255), "door": (240, 127, 0), "hinge": (180, 180, 180), "fabric": (240, 235, 225), "strap": (255, 215, 0), "alum": (75, 78, 82)}
doc = ezdxf.new("R2018"); doc.units = ezdxf.units.MM
for l, c in [(EX, 8), (ST, 1), (LB, 30), (FAB, 9), ("ALUM_CLADDING", 33)]: doc.layers.add(l, color=c)
msp = doc.modelspace()
for layer, mat, name, V, F in M:
    m = msp.add_mesh(dxfattribs={"layer": layer, "true_color": ezdxf.colors.rgb2int(COL[mat])})
    with m.edit_data() as md: md.vertices = [tuple(v) for v in V]; md.faces = [tuple(f) for f in F]
doc.saveas(os.path.join(out, "LB-03_lightbox_3D.dxf"))
import trimesh
sc = trimesh.Scene(); js = {}
for mat in COL:
    items = [(l, n, V, F) for l, m_, n, V, F in M if m_ == mat]
    if not items: continue
    mm = trimesh.util.concatenate([trimesh.Trimesh(V, F, process=False) for _, _, V, F in items])
    mm.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=mat, baseColorFactor=list(COL[mat]) + [255], doubleSided=True, metallicFactor=0.3, roughnessFactor=0.6))
    sc.add_geometry(mm, node_name=mat, geom_name=mat)
    off = 0; vs = []; fs = []
    for _, _, V, F in items: vs.append(V); fs.append(F + off); off += len(V)
    js[mat] = {"layer": items[0][0], "v": np.round(np.vstack(vs), 1).ravel().tolist(), "f": np.vstack(fs).ravel().tolist()}
sc.export(os.path.join(out, "LB-03_lightbox_3D.glb"))
json.dump(js, open(os.path.join(out, "model.json"), "w"), separators=(",", ":"))
print({k: len([1 for x in M if x[1] == k]) for k in COL})
