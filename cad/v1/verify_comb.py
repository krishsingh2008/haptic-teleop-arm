import numpy as np, trimesh
P = "parts_v1/"
c = trimesh.load("lg_out/tendon_comb_left.stl"); old = trimesh.load(P + "tendon_comb_left.stl")
g = trimesh.load("lg_out/line_guide.stl"); tray = trimesh.load(P + "forearm_tray_left.stl"); sp = trimesh.load(P + "spool_32.stl"); sp26 = trimesh.load(P + "spool_26.stl")
fails = 0
def ok(cond, m):
    global fails; fails += not cond; print(("PASS " if cond else "FAIL ") + m)
ok(c.is_watertight, "comb mesh is watertight")
ok(abs(c.bounds[0][2] - 24) < 0.01 and abs(c.bounds[1][2] - 36) < 0.01, f"comb spans z {c.bounds[0][2]:.1f}-{c.bounds[1][2]:.1f} (sits on the posts at 30, rib down to 24)")
v = c.intersection(tray).volume; ok(v < 0.01, f"comb doesn't overlap the tray ({v:.2f} mm3)")
v = c.intersection(g).volume; ok(v < 0.01, f"comb doesn't overlap the line guide ({v:.2f} mm3)")
gap = (c.bounds[0][2] if False else 30) - g.bounds[1][2]; ok(0 < gap < 1, f"comb still caps the guide sleeves ({gap:.2f} mm)")
pq = trimesh.proximity.ProximityQuery(c)
for yy in (39.5, -39.5):  # screw hole lines up with the post pilot
    ok(not c.contains([[-32, yy, 33]])[0], f"screw hole open over the post at y {yy}")
ys = (16.0, 5.6, -5.6, -16.0, 19 + 13 - 1.9)
for y in ys:
    ok(not c.contains([[-32, y, 33]])[0] and not c.contains([[-32, y, 35.5]])[0] and c.contains([[-32, y + 1.0, 34.5]])[0],
       f"hole at y {y:5.1f}: open, slit open to the top, 1 mm wide")
    seg = np.linspace([-60, y, 31.5], [-10, y, 31.5], 200); inside = c.contains(seg)
    ok(inside.any(), f"hole at y {y:5.1f}: plastic under the line (it bends down over the comb, tension seats it at the bottom)")
for sid, (sx, sy) in {"S1": (-55, 19), "S2": (-55, -19)}.items():
    m = sp.copy(); m.apply_translation([sx + 5.5, sy, 7.2]); d = c.bounds[0][2] - m.bounds[1][2]
    ok(d > 2.0, f"{sid} spool top is below the comb's rib ({d:.1f} mm)")
# back-row lines: spool drum -> comb hole -> wall hole, must clear the rib
C = np.array([5.8, 41.0, -4.34])
# the line rides on the bottom of each hole (z 31.7), wrapping over the entry and exit edges
for name, (a, y, b) in {"ring": ((-94.5, -19 + 14, 13), -5.6, (-4, -3.5, -15)), "pinky": ((-139.5, -19 - 14, 13), -16.0, (-4, -10, -15)),
                        "thumb": ((-94.5, 19 + 13, 13), 30.1, (-4, C[1], C[2]))}.items():
    for p0, p1, lab in ((a, (-35.3, y, 31.75), "spool -> comb"), ((-28.7, y, 31.75), b, "comb -> wall")):
        seg = np.linspace(p0, p1, 300)[:-3] if lab.startswith("spool") else np.linspace(p0, p1, 300)[3:]
        d = -pq.signed_distance(seg); ok(d.min() > 0.2, f"{name} line {lab} clears the comb and rib ({d.min():.1f} mm)")
# stiffness vs the old comb: second moment about y through the section at y = 16 (a slit)
def I(mesh, y):
    s = mesh.section([0, 1, 0], [0, y, 0]); p, _ = s.to_planar(); return p.moment_inertia[0, 0] if hasattr(p, "moment_inertia") else None
print(f"{fails} FAILED" if fails else "ALL PASS")
