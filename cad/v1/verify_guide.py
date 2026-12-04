import numpy as np, trimesh, line_guide as L
P = "parts_v1/"
g = trimesh.load("lg_out/line_guide.stl"); tray = trimesh.load(P + "forearm_tray_left.stl"); comb = trimesh.load(P + "tendon_comb_left.stl")
sp = trimesh.load(P + "spool_32.stl"); sp26 = trimesh.load(P + "spool_26.stl")
fails = 0
def ok(c, m):
    global fails; fails += not c; print(("PASS " if c else "FAIL ") + m)
def inter(a, b):
    try: return a.intersection(b).volume
    except Exception as e: return float("nan")
ok(g.is_watertight, "guide mesh is watertight")
v = inter(g, tray); ok(v < 0.5, f"guide doesn't overlap the tray ({v:.2f} mm3)")
v = inter(g, comb); ok(v < 0.01, f"guide doesn't overlap the comb ({v:.2f} mm3)")
gap = comb.bounds[0][2] - g.bounds[1][2]; ok(0 < gap < 1.0, f"comb caps the sleeves ({gap:.2f} mm above them)")
SLOTS = {"S1": (-55, 19), "S2": (-55, -19), "S3": (-100, -19), "S4": (-145, -19), "S5": (-100, 19)}
pts = g.sample(40000)
for sid, (sx, sy) in SLOTS.items():
    if sx < -70:
        ok(sx + 5.5 + 18 < g.bounds[0][0] - 20, f"{sid} spool is nowhere near the guide"); continue
    m = (sp26 if sid == "S5" else sp).copy(); m.apply_translation([sx + 5.5, sy, 7.2])
    d = abs(trimesh.proximity.signed_distance(m, pts)).min()
    ok(d > 1.5, f"{sid} spool clears the guide ({d:.1f} mm)")
# back-row lines: comb hole (x -29 face, z 33) -> wall hole; thumb to its axis hole
C = np.array([5.8, 41.0, -4.34])
paths = {"comb 16 -> lane 9.5": ((-29, 16, 33), (-4, 9.5, -15)), "comb 5.6 -> lane 3.5": ((-29, 5.6, 33), (-4, 3.5, -15)),
         "comb -5.6 -> lane -3.5": ((-29, -5.6, 33), (-4, -3.5, -15)), "comb -16 -> lane -10": ((-29, -16, 33), (-4, -10, -15)),
         "thumb: comb 30.1 -> axis": ((-29, 30.1, 33), (-4, C[1], C[2]))}
for k, (a, b) in paths.items():
    seg = np.linspace(a, b, 400); d = trimesh.proximity.ProximityQuery(g).signed_distance(seg)
    ok((-d).min() > 1.5, f"back-row line {k} clears the guide ({(-d).min():.1f} mm)")
# front lines: drum (either side of the spool) -> over the rail top -> wall lane hole
for sid, lane in (("S1", 9.5), ("S2", 3.5)):
    sx, sy = SLOTS[sid]; cx = sx + 5.5
    for side in (1, -1):
        t = np.array([cx, sy + side * 14.0, 13.0])                        # leaves the drum here (z mid-upper drum)
        wall = np.array([-4.0, lane, -15.0])
        yr = t[1] + (wall[1] - t[1]) * (L.RAIL_X0 - t[0]) / (wall[0] - t[0])
        ok(-35 + 1.5 < yr < 35 - L.KEEPER_TIP_GAP - 0.5, f"{sid} line ({'outer' if side * sy > 0 else 'inner'} wrap) crosses the rail inside the slot at y {yr:.1f}")
        top = np.array([L.FRONT_X - 0.5, yr, L.RAIL_TOP + 0.3])
        # drum -> rail: stays above the bottom flange (z 10.4) while it's over the spool
        seg = np.linspace(t, top, 200); r = np.hypot(seg[:, 0] - cx, seg[:, 1] - sy)
        zf = seg[r < 18.5][:, 2].min() if (r < 18.5).any() else 99
        ok(zf > 10.4 + 0.8, f"{sid}: line stays above the bottom flange as it leaves the drum (lowest {zf:.1f}, flange top 10.4)")
        seg = np.linspace(top + [0.6, 0, 0], wall, 300); d = trimesh.proximity.ProximityQuery(g).signed_distance(seg[5:])
        tr = trimesh.proximity.ProximityQuery(tray).signed_distance(seg[5:-12])
        ok((-d).min() > 0.2 and (-tr).min() > 0.5, f"{sid}: rail -> wall hole is clear (guide {(-d).min():.1f}, tray {(-tr).min():.1f} mm)")
ang = np.degrees(np.arctan2(L.RAIL_TOP + 15, -4 - L.FRONT_X)); print(f"line bends down {ang:.0f} deg over the rail edge")
print(f"{fails} FAILED" if fails else "ALL PASS")
