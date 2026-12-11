# LKE2318 Advertising Panel 1 (Tonkin St, Block B 1/F) - detailed 3D model
# Cladding per ICU KL82/-/ALC/S EL-01 / AS-01~03 (as in lke2318-adv-panel.html); steel per shop dwgs ASF-101~108
import math, json, sys, os, numpy as np, ezdxf
Z = lambda m: m * 1000.0                       # mPD -> mm (Z up, absolute level)
DEF = math.radians(58.0)                       # plan deflection at Changed Direction (122 deg)
SB, SE = 12362.0, 12362.0 + 3440.0
d1, d2 = np.array([1.0, 0]), np.array([math.cos(DEF), -math.sin(DEF)])
n_of = lambda d: np.array([-d[1], d[0]])       # +n = street side
segs = [(np.zeros(2), d1, n_of(d1), 0.0, SB), (d1 * SB, d2, n_of(d2), SB, SE - SB)]
def seg_i(s): return 0 if s <= SB + 1e-6 else 1
def miter(na, nb): return (na + nb) / (1 + na @ nb)
def pt(i, s, off, m=0):
    o, d, n, s0, L = segs[i]; nv = n
    if m == 1 and i == 0: nv = miter(segs[0][2], segs[1][2])
    if m == -1 and i == 1: nv = miter(segs[0][2], segs[1][2])
    return o + d * (s - s0) + nv * off
def P3(s, off, z, i=None):
    i = seg_i(s) if i is None else i; xy = pt(i, s, off); return np.array([xy[0], xy[1], z])

M = []   # (layer, material, name, V, F)
BOXF = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]]
def add(layer, mat, name, V, F): M.append((layer, mat, name, np.asarray(V, float), np.asarray(F, int)))

def prism(layer, mat, name, s0, s1, zb, zt, n0, n1):
    ZB = zb if callable(zb) else (lambda s, v=zb: v); ZT = zt if callable(zt) else (lambda s, v=zt: v)
    for i, (o, d, n, gs, L) in enumerate(segs):
        a, b = max(s0, gs), min(s1, gs + L)
        if b - a < 0.5: continue
        ma = -1 if (i == 1 and abs(a - gs) < 1e-6) else 0
        mb = 1 if (i == 0 and abs(b - (gs + L)) < 1e-6) else 0
        V = []
        for s, m in ((a, ma), (b, mb)):
            pass
        # order: bottom face (s,n) loop then top
        C = [(a, n0, ma), (b, n0, mb), (b, n1, mb), (a, n1, ma)]
        V = [np.r_[pt(i, s, off, m), ZB(s)] for s, off, m in C] + [np.r_[pt(i, s, off, m), ZT(s)] for s, off, m in C]
        add(layer, mat, name, V, BOXF)

def rod(layer, mat, name, A, B, w, h, hint=(0, 0, 1)):
    A, B = np.asarray(A, float), np.asarray(B, float); d = B - A; d /= np.linalg.norm(d)
    e1 = np.asarray(hint, float); e1 = e1 - d * (e1 @ d)
    if np.linalg.norm(e1) < 1e-6: e1 = np.array([1.0, 0, 0]) - d * d[0]
    e1 /= np.linalg.norm(e1); e2 = np.cross(d, e1)
    c = [(-1,-1),(1,-1),(1,1),(-1,1)]
    add(layer, mat, name, [p + e1*(i*w/2) + e2*(j*h/2) for p in (A, B) for i, j in c], BOXF)

ST, AL, FAB, REF = "STEEL_FRAME", "ALUM_CLADDING", "AD_FABRIC", "REF_RC_BY_OTHERS"
# ------------------------------------------------------------------ setting out (EL-01)
FS = 4572.0; FE = FS + 6860.0; COL0, COL1 = 14802.0, SE; FAS0 = FS + 1050
def top(s): return Z(16.05) + (s - FAS0) / (SB - FAS0) * 500 if s <= SB else Z(16.55) - (s - SB) / (SE - SB) * 500
def bandTop(s): return Z(12.00) if s < FS else (Z(11.55) if s < FE else Z(11.90))
def bandBot(s): return Z(10.75) - (s / FS) * (Z(10.75) - Z(10.34)) if s < FS else Z(10.34)
posts = [(FS, FS + 105)]; x = FS + 105
for b, p in [(2150, 105), (2140, 110), (2140, 110)]: x += b; posts.append((x, x + p)); x += p
rails = [(Z(11.55), Z(11.655)), (Z(13.055), Z(13.155)), (Z(14.545), Z(14.655))]
N0, N1 = -425.0, 75.0
T = 3.0; J = 10.0   # skin thickness, half sealant joint (20mm joints)

# ------------------------------------------------------------------ ALUM: advert frame AL02/AL03 + infill
for k, (a, b) in enumerate(posts): prism(AL, "frame", f"AL02 frame post {k+1}", a, b, rails[0][0], rails[-1][1], N0, N1)
for r, (y0, y1) in enumerate(rails):
    for k in range(len(posts) - 1): prism(AL, "frame", f"AL03 frame rail r{r+1} bay{k+1}", posts[k][1], posts[k+1][0], y0, y1, N0, N1)
ad = 0
for k in range(len(posts) - 1):
    s0, s1 = posts[k][1], posts[k+1][0]
    for r in range(2):
        y0, y1 = rails[r][1], rails[r+1][0]
        if (k, r) == (1, 1):   # upper middle bay: open per AS-02 (X)
            for xx in (270, s1 - s0 - 310): prism(AL, "frame", "AL06 100x40 vertical (open bay)", s0 + xx, s0 + xx + 40, y0, y1, -50, 50)
            continue
        ad += 1
        prism(AL, "honey", f"30mm honeycomb access panel P1-{ad}", s0, s1, y0, y1, N0, N0 + 30)
        prism(AL, "backing", f"3mm LED backing panel P1-{ad}", s0, s1, y0, y1, -160, -157)
        prism(FAB, "fabric", f"Backlit fabric P1-{ad} {round(s1-s0)}x{round(y1-y0)}", s0, s1, y0, y1, 60, 62)
        if (k, r) == (2, 1): prism(AL, "frame", "AL06 100x40 vertical", s1 - 310, s1 - 270, y0, y1, 40, 75)
prism(AL, "brown", "AP13 cap on frame", FS, FE, Z(14.655), Z(14.675), -225, 75)

# ------------------------------------------------------------------ ALUM: fascia (3mm skins + AL01 stiffeners)
def box_panel(name, s0, s1, zb, zt, nb, nf, mat="brown", soffit=True, back=True):
    a, b = s0 + J, s1 - J
    ZT = zt if callable(zt) else (lambda s, v=zt: v)
    prism(AL, mat, name + " face", a, b, zb, ZT, nf - T, nf)
    prism(AL, mat, name + " top", a, b, lambda s: ZT(s) - T, ZT, nb, nf)
    if soffit: prism(AL, mat, name + " soffit", a, b, zb, zb + T, nb, nf)
    if back: prism(AL, mat, name + " back", a, b, zb, ZT, nb, nb + T)
    s = a + 300                                   # AL01 40x65x40 stiffener @600 max
    while s < b - 100:
        prism(AL, "stiff", name + " AL01 stiffener", s - 32, s + 33, zb + T, lambda q: ZT(q) - T, nf - T - 40, nf - T); s += 600
fJ = [FAS0 + 1320 + 1084 * k for k in range(6)] + [SB + 1210, SB + 2420]
box_panel("AP4 fascia 1300", FAS0, FAS0 + 1300 + J, Z(14.675), top, -225, 75)
for i in range(len(fJ) - 1): box_panel(f"AP1 fascia F{i+1}", fJ[i], fJ[i+1], Z(15.25), top, -225, 75)
box_panel("AP3 column 1000 upper", COL0, COL1, Z(11.90), top, -225, 75, soffit=False)
box_panel("AP3 column 1000 lower", COL0, COL1, Z(10.34), Z(11.90) - J, -225, 75)
# end returns
prism(AL, "brown", "AP fascia end return L", FAS0 + J, FAS0 + J + T, Z(14.675), top, -225, 75)
prism(AL, "brown", "AP column end return R", COL1 - J - T, COL1 - J, Z(10.34), top, -225, 75)
# lower band (75 deep on R.C. upstand)
bJ = [0, 1143, 2286, 3429, FS]
for w in [1184, 1121, 1125, 1125, 1152, 1152, 930, 1220, 1220]: bJ.append(bJ[-1] + w)
for i in range(len(bJ) - 1):
    a, b = bJ[i], min(bJ[i+1], COL0)
    prism(AL, "brown", f"AP2/AP11 lower band B{i+1} face", a + J, b - J, bandBot, bandTop, 72, 75)
    prism(AL, "brown", f"AP2/AP11 lower band B{i+1} top", a + J, b - J, lambda s: bandTop(s) - T, bandTop, 0, 75)
prism(AL, "brown", "lower band soffit (LED)", 0, COL0, bandBot, lambda s: bandBot(s) + T, 0, 75)
# grille 50x125x2 RHS @225
s = FE + 112
while s < COL0 - 25: prism(AL, "grille", "50x125 RHS grille", s - 25, s + 25, Z(11.90), Z(15.25), -50, 75); s += 225
prism(AL, "grille", "grille bottom rail", FE, COL0, Z(11.90), Z(11.96), -50, 75)
prism(AL, "grille", "grille top rail", FE, COL0, Z(15.19), Z(15.25), -50, 75)

# ------------------------------------------------------------------ STEEL: main frame (ASF-101..108)
SP = -175.0                                     # steel frame plane (C1 100 deep: -225..-125)
cols = [(p[0] + p[1]) / 2 for p in posts]       # 鐵架 B1..B4 column lines
BPT = Z(11.566)
def fm(name, s1, z1, s2, z2, sec="C"):
    i = 0 if max(s1, s2) <= SB + 1e-6 else 1
    w, h = (200, 100) if sec == "C" else (80, 80)
    A, B = P3(s1, SP, z1, i), P3(s2, SP, z2, i)
    nn = segs[i][2]; rod(ST, "steel", name, A, B, h, w, hint=(nn[0], nn[1], 0))
tc = lambda s: top(s) - 300 + 100 - 100      # top chord centre: inside fascia (top-300)
tc = lambda s: top(s) - 160
for k, s in enumerate(cols):
    ztop = {0: Z(14.65), 1: tc(s) + 100, 2: Z(14.65), 3: tc(s) + 100}[k]
    fm(f"C1 200x100x8 column 鐵架B{k+1}", s, BPT, s, ztop)
sB6 = FAS0 + 100
fm("C1 column 鐵架B6", sB6, Z(14.65), sB6, tc(sB6) + 100)
fm("C1 column 鐵架B7 (ridge)", SB - 60, Z(15.15), SB - 60, tc(SB - 60) + 100)
B5 = [SB + 2488, SB + 2913, SB + 3253]
B5 = [min(x, COL1 - 150) for x in B5]; B5 = [COL0 + 150, (COL0 + COL1) / 2, COL1 - 150]
for x in B5: fm("C1 column 鐵架B5", x, Z(10.40), x, top(x) - 100)
for i in range(3):
    a, b = cols[i], cols[i+1]
    fm(f"B1 散通1 bottom {i+1}", a, Z(11.85), b, Z(11.85)); fm(f"B1 散通1 mid {i+1}", a, Z(13.20), b, Z(13.20)); fm(f"B1 散通4 top {i+1}", a, Z(14.55), b, Z(14.55))
fm("B3 散通5 +15.25", cols[1], Z(15.35), SB, Z(15.35)); fm("B3 散通5 +15.25 (seg2)", SB, Z(15.35), B5[-1], Z(15.35))
fm("B1 鐵架B6 top", sB6 - 100, tc(sB6), cols[1], tc(cols[1]))
fm("B3 散通7 top chord", cols[1], tc(cols[1]), SB, tc(SB)); fm("B3 鐵架B7 top chord", SB, tc(SB), B5[-1], tc(B5[-1]))
for z in (Z(11.85), Z(13.20)): fm("B1 鐵架B5 rail", B5[0], z, B5[-1], z)
fm("B4 鐵架B6 brace", cols[1], Z(14.70), sB6, tc(sB6), "B4")
fm("B4 散通6", cols[1], tc(cols[1]) - 100, cols[3], Z(15.45), "B4")
fm("B4 鐵架B7 brace L", SB - 60, tc(SB) - 100, cols[3], Z(15.45), "B4")
fm("B4 鐵架B7 brace R", SB, tc(SB) - 100, B5[0], Z(15.45), "B4")
fm("B4 散通2 L", cols[0], Z(13.15), cols[1], Z(11.90), "B4"); fm("B4 散通2 R", cols[2], Z(11.90), cols[3], Z(13.15), "B4")
fm("B4 散通3", cols[0], Z(13.25), cols[1], Z(14.50), "B4")
for k, s in enumerate(cols):               # BP-A 260x200x16
    rod(ST, "plate", f"BP-A base plate 鐵架B{k+1}", P3(s, SP, Z(11.55)), P3(s, SP, Z(11.566)), 260, 200, hint=(1, 0, 0))
# rear support frames (鐵架 B1-B4 side elevations, depth 2226/2466) on R.C. plinths T.O.S. +11.35
for k, s in enumerate(cols):
    D = 2226 if k == 0 else 2466; zb = Z(14.65) if k == 0 else Z(14.855); nb = SP - D
    rod(ST, "steel", f"C1 rear column 鐵架B{k+1}", P3(s, nb, Z(11.366)), P3(s, nb, zb + 100), 200, 100, hint=(1, 0, 0))
    rod(ST, "steel", f"B2 200x100 beam 鐵架B{k+1}", P3(s, SP - 50, zb), P3(s, nb - 50, zb), 200, 100)
    rod(ST, "steel", f"B5 brace 鐵架B{k+1}", P3(s, nb + 100, Z(11.70)), P3(s, SP - 60, Z(13.20)), 80, 80, hint=(1, 0, 0))
    rod(ST, "plate", f"BP-B base plate 鐵架B{k+1}", P3(s, nb, Z(11.35)), P3(s, nb, Z(11.366)), 260, 260, hint=(1, 0, 0))
    prism(REF, "rc", f"300x300 R.C. plinth 鐵架B{k+1}", s - 150, s + 150, Z(11.0), Z(11.35), nb - 150, nb + 150)
for i in range(3):
    a, b = cols[i], cols[i+1]; Da, Db = (2226 if i == 0 else 2466), 2466
    rod(ST, "steel", f"B1 散通8/9 rear rail {i+1}", P3(a, SP - Da, Z(14.65)), P3(b, SP - Db, Z(14.65)), 200, 100)
# cladding sub-frame ST1 25x25x3 SHS (cont.) behind skins
for nm, a, b, zl in [("fascia", FAS0 + 1320, COL0, [Z(15.30)]), ("fascia AP4", FAS0, FAS0 + 1300, [Z(14.72)])]:
    for z in zl: prism(ST, "sub", f"ST1 25x25 SHS sub-frame ({nm})", a, b, z, z + 25, -200, -175)
prism(ST, "sub", "ST1 25x25 SHS sub-frame (top chord)", FAS0, COL0, lambda s: top(s) - 60, lambda s: top(s) - 35, -200, -175)
for z in (Z(10.45), Z(11.40)): prism(ST, "sub", "ST1 25x25 SHS sub-frame (lower band)", 0, COL0, z, z + 25, 25, 50)
# ------------------------------------------------------------------ reference: R.C. upstand (by others)
prism(REF, "rc", "R.C. upstand / wall (separate submission)", 0, COL0, Z(9.55), bandTop, -200, 0)
prism(REF, "rc", "R.C. column below 1000 col", COL0, COL1, Z(9.55), Z(10.34), -225, 75)

# ------------------------------------------------------------------ export
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
COL = {"steel": (125, 138, 147), "plate": (95, 105, 112), "sub": (150, 160, 168), "brown": (138, 90, 60), "frame": (75, 78, 82),
       "honey": (61, 64, 68), "backing": (240, 240, 232), "grille": (184, 154, 98), "stiff": (160, 120, 90), "fabric": (230, 120, 90), "rc": (181, 178, 170)}
doc = ezdxf.new("R2018"); doc.units = ezdxf.units.MM
for l, c in [(ST, 8), (AL, 30), (FAB, 1), (REF, 9)]: doc.layers.add(l, color=c)
msp = doc.modelspace()
for layer, mat, name, V, F in M:
    m = msp.add_mesh(dxfattribs={"layer": layer, "true_color": ezdxf.colors.rgb2int(COL[mat])})
    with m.edit_data() as md: md.vertices = [tuple(v) for v in V]; md.faces = [tuple(f) for f in F]
doc.saveas(os.path.join(out, "2318_Adv_Panel1_3D.dxf"))
import trimesh
sc = trimesh.Scene(); js = {}
for layer in (ST, AL, FAB, REF):
    for mat in COL:
        items = [(n, V, F) for l, m_, n, V, F in M if l == layer and m_ == mat]
        if not items: continue
        mm = trimesh.util.concatenate([trimesh.Trimesh(V, F, process=False) for _, V, F in items])
        mm.visual = trimesh.visual.TextureVisuals(material=trimesh.visual.material.PBRMaterial(name=f"{layer}-{mat}", baseColorFactor=list(COL[mat]) + [255], doubleSided=True, metallicFactor=0.2, roughnessFactor=0.6))
        sc.add_geometry(mm, node_name=f"{layer}/{mat}", geom_name=f"{layer}-{mat}")
        js.setdefault(layer, []).append({"m": mat, "n": [n for n, _, _ in items],
            "v": np.round(np.vstack([V for _, V, _ in items]), 1).ravel().tolist(),
            "f": np.vstack([F + sum(len(v) for _, v, _ in items[:j]) for j, (_, _, F) in enumerate(items)]).ravel().tolist()})
sc.export(os.path.join(out, "2318_Adv_Panel1_3D.glb"))
json.dump(js, open(os.path.join(out, "model.json"), "w"), ensure_ascii=False, separators=(",", ":"))
import collections
print(collections.Counter(l for l, *_ in M)); allv = np.vstack([V for *_, V, F in M]); print(allv.min(0), allv.max(0))
