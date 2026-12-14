# Light box bay 3 (2150 x 1240) 3D - per LB-01 Rev G settings. X along width, Y towards street (+), Z up. mm.
import json, sys, os, math, numpy as np, ezdxf
W, H = 2150.0, 1240.0; NTL, NBL, NL = 20.0, 30.0, 150.0   # notches at LEFT for bay 3
G = 0.0; T = 5.0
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
# ================= per factory design AF-01..06 (2026-12-13) =================
# inner 50x50x5 GMS angle frame: corner at B1 front face (y=FF), one leg in the plate plane, other leg back along the steel
def A_h(name, xa, xb, zf, inward):
    s = 1 if inward > 0 else -1
    box(ST, "red", name + " leg-y", xa, xb, FF - 50, FF, zf, zf + s * T)
    box(ST, "red", name + " leg-z", xa, xb, FF - T, FF, zf, zf + s * 50)
def A_v(name, za, zb, xf, inward):
    s = 1 if inward > 0 else -1
    box(ST, "red", name + " leg-y", xf, xf + s * T, FF - 50, FF, za, zb)
    box(ST, "red", name + " leg-x", xf, xf + s * 50, FF - T, FF, za, zb)
A_h("angle top", NL, W, H, -1); A_h("angle top (notch)", 0, NL, H - NTL, -1)
A_h("angle bottom", NL, W, 0, +1); A_h("angle bottom (notch)", 0, NL, NBL, +1)
A_v("angle left", NBL, H - NTL, 0, +1); A_v("angle right", 0, H, W, -1)
A_v("angle notch step top", H - NTL, H, NL, +1); A_v("angle notch step bottom", 0, NBL, NL, +1)
# 50x50x5 GMS T sections (vertical at centre, horizontal at mid-height): flange flush with angle front leg, stem pointing back
XM, ZM = W / 2, H / 2
# factory rev (灯箱5): centre vertical = 50x5 GMS flat (no stem); mid horizontal stays 50x50x5 T section
box(ST, "red", "50x5 GMS flat vertical (centre)", XM - 25, XM + 25, FF - T, FF, T, H - T)
box(ST, "red", "T 50x50x5 horizontal flange", T, XM - 25, FF - T, FF, ZM - 25, ZM + 25)
box(ST, "red", "T 50x50x5 horizontal flange", XM + 25, W - T, FF - T, FF, ZM - 25, ZM + 25)
box(ST, "red", "T 50x50x5 horizontal stem", T, XM - 5, FF - 50, FF - T, ZM - 2.5, ZM + 2.5)
box(ST, "red", "T 50x50x5 horizontal stem", XM + 5, W - T, FF - 50, FF - T, ZM - 2.5, ZM + 2.5)
# 3mm alum plate in 4 pieces, behind angle legs / T flanges, butting the T stems; M5 GMS bolt & nut
_bp = [(NL + T, T), (W - T, T), (W - T, H - T), (NL + T, H - T), (NL + T, H - NTL - T), (T, H - NTL - T), (T, NBL + T), (NL + T, NBL + T)]
from shapely.geometry import Polygon, box as sbox
_full = Polygon(_bp)
_quads = {"A": (XM + 5, 0, W, ZM - 2.5), "B": (0, 0, XM - 5, ZM - 2.5), "C": (XM + 5, ZM + 2.5, W, H), "D": (0, ZM + 2.5, XM - 5, H)}
_bolts = []
for q, (x0, z0, x1, z1) in _quads.items():
    pg = _full.intersection(sbox(x0, z0, x1, z1)).simplify(0.01)
    plate_xz(LB, "board", f"3mm alum plate {q}", list(pg.exterior.coords)[:-1], FF - T - 3, FF - T)
    bx0, bz0, bx1, bz1 = pg.bounds
    for (ua, ub, fixed, axis) in [(bx0, bx1, bz0, "x"), (bx0, bx1, bz1, "x"), (bz0, bz1, bx0, "z"), (bz0, bz1, bx1, "z")]:
        centre = (axis == "x" and abs(fixed - ZM) < 10) or (axis == "z" and abs(fixed - XM) < 10)
        n = max(2, math.ceil((ub - ua - 60) / 300) + 1)
        for k in range(n):
            u = ua + 30 + k * (ub - ua - 60) / (n - 1)
            inset = (12.5 if axis == "x" else 10) if centre else 20
            if axis == "x": px, pz = u, fixed + (inset if fixed == bz0 else -inset)
            else: px, pz = fixed + (inset if fixed == bx0 else -inset), u
            if pg.buffer(-5).contains(Polygon([(px-1,pz-1),(px+1,pz-1),(px+1,pz+1),(px-1,pz+1)])): _bolts.append((px, pz))
for px, pz in _bolts: cyl(LB, "bolt", "M5 GMS bolt & nut", (px, FF - T - 3 - 6, pz), (px, FF + 3, pz), 4, 8)
# LED strips (not shown on factory dwg - kept on the plate face, between plate and fabric)
z = 150.0
while z < H - 100:
    if abs(z - ZM) > 60:
        for (a, b) in [(90, XM - 60), (XM + 60, W - 90)]: box(LB, "led", "G LED strip", a, b, FF - T, FF - T + 14, z - 7, z + 7)
    z += 150
# ---------------- 3mm alum access panel: 2 leaves (pan, 30 return), 3 gap centre / edges, S.S. piano hinge at outer edges, magnetic locks
def pan_leaf(name, pts):
    plate_xz(LB, "door", name, pts, X0, X0 + 3)
    P = Polygon(pts); sg = 1 if P.exterior.is_ccw else -1
    for i in range(len(pts)):
        (xa, za), (xb, zb) = pts[i], pts[(i + 1) % len(pts)]
        nx, nz = (-(zb - za), xb - xa); L = math.hypot(nx, nz); nx, nz = sg * nx / L * 3, sg * nz / L * 3   # inward normal x3
        box(LB, "door", name + " return", min(xa, xb, xa + nx), max(xa, xb, xa + nx), X0, X0 + 30, min(za, zb, za + nz), max(za, zb, za + nz))
CX, CT, CB = NL + 3, NTL + 3, NBL + 3
pan_leaf("access panel leaf (notch side, corners cut)", [(5, CB), (CX, CB), (CX, 3), (XM - 1.5, 3), (XM - 1.5, H - 3), (CX, H - 3), (CX, H - CT), (5, H - CT)])
pan_leaf("access panel leaf", [(XM + 1.5, 3), (W - 5, 3), (W - 5, H - 3), (XM + 1.5, H - 3)])
cyl(LB, "hinge", "S.S. piano hinge", (5, X0 - 4, CB), (5, X0 - 4, H - CT), 5)
cyl(LB, "hinge", "S.S. piano hinge", (W - 5, X0 - 4, 3), (W - 5, X0 - 4, H - 3), 5)
for zz in (H - 3 - 25, 3 + 5):
    box(LB, "hinge", "magnetic lock", XM - 55, XM - 8, X0 + 3, X0 + 23, zz, zz + 20)
    box(LB, "hinge", "magnetic lock", XM + 8, XM + 55, X0 + 3, X0 + 23, zz, zz + 20)
# ---------------- 50x10 GMS flat @300 c/c + front 50x50x5 GMS angle frame (130 in front of B1 face) + 帆布钉 @150 c/c
D = 130.0; YA = FF + D      # front face of front angle frame
def spaced(lo, hi, pitch):
    n = max(1, round((hi - lo) / pitch)); return [lo + k * (hi - lo) / n for k in range(n + 1)]
for x in spaced(-35 + 205, W + 35 - 205, 300):
    box(ST, "green", "50x10 GMS flat (top)", x - 25, x + 25, FF, YA - 5, H - 10, H)
    box(ST, "green", "50x10 GMS flat (bottom, cranked)", x - 25, x + 25, FF, YA - 50, 0, 10)
    box(ST, "green", "50x10 GMS flat (bottom, cranked)", x - 25, x + 25, YA - 60, YA - 50, -185, 10)
for z in spaced(NBL + 140, H - NTL - 140, 300):
    box(ST, "green", "50x10 GMS flat (left)", 0, 10, FF, YA - 5, z - 25, z + 25)
    box(ST, "green", "50x10 GMS flat (right)", W - 10, W, FF, YA - 5, z - 25, z + 25)
# front angles: top / sides corner 15 inside opening, front leg to 35 outside; bottom dropped (return leg at -135, front leg to -185)
box(ST, "blue", "front angle top - front leg", -35, W + 35, YA - 5, YA, H - 15, H + 35)
box(ST, "blue", "front angle top - return leg", 15, W - 15, YA - 50, YA, H - 15, H - 10)
box(ST, "blue", "front angle bottom - front leg", -35, W + 35, YA - 5, YA, -185, -135)
box(ST, "blue", "front angle bottom - return leg", 15, W - 15, YA - 50, YA, -140, -135)
box(ST, "blue", "front angle left - front leg", -35, 15, YA - 5, YA, -135, H - 15)
box(ST, "blue", "front angle left - return leg", 10, 15, YA - 50, YA, -135, H - 15)
box(ST, "blue", "front angle right - front leg", W - 15, W + 35, YA - 5, YA, -135, H - 15)
box(ST, "blue", "front angle right - return leg", W - 15, W - 10, YA - 50, YA, -135, H - 15)
YP = FF + 105
# factory rev (灯箱5): Ø10 GMS rod stubs @150 c/c (44 long, pointing inward) carrying a continuous Ø12 GMS rod round the perimeter
for x in spaced(60, W - 60, 150):
    cyl(ST, "pin", "Ø10 GMS rod stub @150", (x, YP, H - 15), (x, YP, H - 53), 5)
    cyl(ST, "pin", "Ø10 GMS rod stub @150", (x, YP, -135), (x, YP, -97), 5)
for z in spaced(-60, H - 90, 150):
    cyl(ST, "pin", "Ø10 GMS rod stub @150", (15, YP, z), (53, YP, z), 5)
    cyl(ST, "pin", "Ø10 GMS rod stub @150", (W - 15, YP, z), (W - 53, YP, z), 5)
zt, zb, xl, xr = H - 59, -91, 59, W - 59
cyl(ST, "rod", "Ø12 GMS rod continuous (top)", (xl, YP, zt), (xr, YP, zt), 6, 16)
cyl(ST, "rod", "Ø12 GMS rod continuous (bottom)", (xl, YP, zb), (xr, YP, zb), 6, 16)
cyl(ST, "rod", "Ø12 GMS rod continuous (left)", (xl, YP, zb), (xl, YP, zt), 6, 16)
cyl(ST, "rod", "Ø12 GMS rod continuous (right)", (xr, YP, zb), (xr, YP, zt), 6, 16)
# 帆布 F: face over the front frame, wrapped round the outer edge, back behind the return leg and hooked onto the pins
box(FAB, "fabric", "F fabric face", -36, W + 36, YA + 1, YA + 2, -186, H + 36)
YB = YA - 52
box(FAB, "fabric", "F wrap top", -36, W + 36, YB, YA + 2, H + 35, H + 36)
box(FAB, "fabric", "F wrap bottom", -36, W + 36, YB, YA + 2, -186, -185)
box(FAB, "fabric", "F wrap left", -36, -35, YB, YA + 2, -186, H + 36)
box(FAB, "fabric", "F wrap right", W + 35, W + 36, YB, YA + 2, -186, H + 36)
box(FAB, "fabric", "F back run top", 16, W - 16, YB, YB + 1, H - 16, H + 36)
box(FAB, "fabric", "F back run bottom", 16, W - 16, YB, YB + 1, -186, -134)
box(FAB, "fabric", "F back run left", -36, 16, YB, YB + 1, -134, H - 16)
box(FAB, "fabric", "F back run right", W - 16, W + 36, YB, YB + 1, -134, H - 16)
box(FAB, "fabric", "F to pins top", 16, W - 16, YB, YP + 6, H - 17, H - 16)
box(FAB, "fabric", "F to pins bottom", 16, W - 16, YB, YP + 6, -134, -133)
box(FAB, "fabric", "F to pins left", 16, 17, YB, YP + 6, -134, H - 16)
box(FAB, "fabric", "F to pins right", W - 17, W - 16, YB, YP + 6, -134, H - 16)
# hem wrapped round the continuous Ø12 rod
box(FAB, "fabric", "F hem to Ø12 rod top", 59, W - 59, YP + 6, YP + 7, H - 66, H - 16)
box(FAB, "fabric", "F hem to Ø12 rod bottom", 59, W - 59, YP + 6, YP + 7, -134, -84)
box(FAB, "fabric", "F hem to Ø12 rod left", 16, 66, YP + 6, YP + 7, -84, H - 66)
box(FAB, "fabric", "F hem to Ø12 rod right", W - 66, W - 16, YP + 6, YP + 7, -84, H - 66)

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
       "pin": (220, 60, 220), "rod": (230, 140, 30), "board": (239, 230, 220), "led": (20, 70, 255), "door": (240, 127, 0), "hinge": (180, 180, 180), "bolt": (120, 120, 125), "fabric": (240, 235, 225), "strap": (255, 215, 0), "alum": (75, 78, 82)}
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
