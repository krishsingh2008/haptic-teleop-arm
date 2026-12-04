"""Checks for the hand v1 build (palm slots, back plate, tray, spools, thumb, fit). Run: python verify_v1.py"""
import itertools, math
import numpy as np, cadquery as cq
from cadquery import Vector, Solid
import hand_v1 as V, hand_cad as HC, finger_revG as FG

p, G, parts, screws = V.build()
P = {k: v.val() for k, v in parts.items()}
palm, plate, car, tray = P["palm"], P["back_plate"], P["thumb_carrier"], P["forearm_tray"]
C = G["thumb"]["C"]; T = V.T
fails = 0
def ok(c, m):
    global fails
    fails += not c
    print(("PASS " if c else "FAIL ") + m)
def inside(s, pt, r=0.35):
    try:
        return s.intersect(Solid.makeSphere(r, Vector(*map(float, pt)))).Volume() > 1e-4
    except Exception:
        return s.isInside(Vector(*map(float, pt)), 0.01)
def dist(s, pt): return s.distance(cq.Vertex.makeVertex(*map(float, pt)))

ok(inside(palm, (50.0, 0.0, -18.0)) and not inside(palm, (50.0, 0.0, 30.0)), "probe sanity")
ok(all(v.isValid() and len(parts[k].solids().vals()) == 1 for k, v in P.items()), "every part is one valid solid")

# --- tendon slots: line path in air, open straight down to the back, clear of S6 and the finger screws
env = HC.s6_box(C, 0.2).val()
for fi in range(4):
    pts = V.tendon_path(G, fi)
    samp = [a + (b - a) * t for a, b in zip(pts[:-1], pts[1:]) for t in np.linspace(0, 1, 9)]
    blocked = [q.round(1).tolist() for q in samp if inside(palm, q, 0.5)]
    ok(not blocked, f"finger {fi}: tendon path open from the base to the wrist face" + (f" (blocked {blocked[:2]})" if blocked else ""))
    below = [q for q in samp[::2] if q[0] < 76 for z in np.linspace(q[2] - 1.5, -T + 0.3, 5) if inside(palm, (q[0], q[1], z), 0.5)]
    ok(not below, f"finger {fi}: slot is open from the line straight down to the back face (lay the line in from behind)")
    wall = min(env.distance(cq.Vertex.makeVertex(*map(float, q))) for q in samp) - V.SLOT_R
    ok(wall >= 1.0, f"finger {fi}: {wall:.1f} mm of plastic between its slot and the S6 pocket")
    ok(abs(pts[-1][2] - HC.LANE_Z) < 1e-6 and not inside(palm, (0.3, pts[-1][1], pts[-1][2]), 0.5), f"finger {fi}: line leaves the wrist face at lane y {pts[-1][1]:.1f}, z {HC.LANE_Z}")
    # base screws: slot doesn't break into their countersinks
    f = G["fingers"][fi]; Yd = -f["N"] / np.linalg.norm(f["N"]); Zd = np.cross(f["U"] / np.linalg.norm(f["U"]), Yd)
    for zz in (-5.0, 5.0):
        sc = f["B"] + f["U"] / np.linalg.norm(f["U"]) * (-FG.BASE_L / 2 - 2) + Zd * zz
        d = min(np.hypot(*(q[:2] - sc[:2])) for q in samp)
        ok(d - V.SLOT_R - V.CSK / 2 >= 0.8, f"finger {fi}: slot {d - V.SLOT_R - V.CSK / 2:.1f} mm clear of the base screw countersink at z {zz:+.0f}")

# --- back plate: fits its recess, holds S6, every screw in solid plastic
ok(palm.intersect(plate).Volume() < 0.5, f"back plate drops into its recess (overlap {palm.intersect(plate).Volume():.2f} mm3)")
pb = plate.BoundingBox()
ok(abs(pb.zmin + T + V.PLATE_T) < 0.01 and palm.BoundingBox().zmin >= -T - 0.01, "palm back is flat (prints fully on the bed); plate sits on it")
s6 = HC.s6_box(C, 0.0).val()
gap = plate.distance(s6)
ok(gap <= 0.35, f"plate's S6 block is {gap:.2f} mm under the servo (holds it in its pocket)")
for x, y in screws:
    ok(all(inside(palm, (x + dx, y + dy, z), 0.3) for dx, dy in ((1.6, 0), (-1.6, 0), (0, 1.6), (0, -1.6)) for z in (-T + 3, -T + 6, -T + 9)),
       f"plate screw ({x:.0f}, {y:.0f}): 8 mm pilot surrounded by plastic")
    ok(not inside(plate, (x, y, -T - 1.0), 0.6), f"plate screw ({x:.0f}, {y:.0f}): clearance hole open in the plate")
covered = [fi for fi in range(4) for q in V.tendon_path(G, fi)[2:-1] if not inside(plate, (q[0], q[1], -T - 1.0), 0.3)]
ok(not covered, "back plate covers every slot along its run" + (f" (uncovered on finger {sorted(set(covered))})" if covered else ""))

# --- thumb: tendon down the swing axis, through the carrier, up the arm; carrier clears S6; pivot wall
th = G["thumb"]
axis = [np.array([x, C[1], C[2]]) for x in np.linspace(-0.5, 7.5, 12)]
ok(all(not inside(palm, q) for q in axis[:9]), "thumb tendon passes through the pivot wall on the axis")
ok(all(not inside(car, q) for q in axis), "thumb tendon passes along the hub axis")
a_start = th["M"] + th["m"] * (-(th["Lm"] - 2.0)) + (-th["n"]) * FG.FLEX_Y
conn = [np.array([8.0, C[1], C[2]]) + (a_start - np.array([8.0, C[1], C[2]])) * t for t in np.linspace(0, 1, 12)]
ok(not [q for q in conn if inside(car, q)], "thumb tendon connector channel open inside the carrier")
arm_end = th["M"] + th["m"] * (-FG.BASE_L + 1) + (-th["n"]) * FG.FLEX_Y
ok(all(not inside(car, arm_end + (a_start - arm_end) * t) for t in np.linspace(0, 1, 10)), "thumb flexor channel open up the arm")
bend = math.degrees(math.acos(np.dot((a_start - np.array([8.0, C[1], C[2]])) / np.linalg.norm(a_start - np.array([8.0, C[1], C[2]])), [1, 0, 0])))
print(f"     (thumb tendon turns {bend:.0f} deg inside the carrier hub: thread it with a floss threader)")
vols = [car.moved(cq.Location(Vector(*C)) * cq.Location(Vector(), Vector(1, 0, 0), float(b)) * cq.Location(Vector(*(-C)))).intersect(s6).Volume() for b in range(0, 41, 5)]
ok(max(vols) < 0.5, f"carrier never enters S6 through its 0-40 deg swing (max {max(vols):.2f} mm3)")
ring = [np.array([2.0, C[1] + 3.5 * np.cos(a), C[2] + 3.5 * np.sin(a)]) for a in np.linspace(0, 2 * np.pi, 16, endpoint=False)]
ok(all(inside(palm, q) for q in ring), "pivot wall solid all round the bore")
yc6 = C[1] - 5.9; zt = C[2] + HC.S6_T / 2 + V.S6_ROOF_GAP + 0.6
pts6 = [(x, y) for x in np.linspace(HC.S6_FACE + 0.5, HC.S6_FACE + HC.S6_LEN - 0.5, 6) for y in np.linspace(yc6 - HC.S6_W / 2 + 0.5, yc6 + HC.S6_W / 2 - 0.5, 6)]
ok(all(inside(palm, (x, y, zt), 0.25) for x, y in pts6), "S6 covered on the palm side")

# --- tray: end wall meets the wrist face, holes line up, screws land in plastic, boss retained
ok(tray.intersect(palm).Volume() < 0.5, f"tray end wall meets the palm without overlapping ({tray.intersect(palm).Volume():.2f} mm3)")
ok(tray.BoundingBox().xmax <= 0.01 and dist(tray, (0.3, -36.0, -22.0)) < 0.5, "end wall face sits on the wrist face (x = 0)")
for fi in range(4):
    y, z = HC.LANES[fi], HC.LANE_Z
    ok(not any(inside(tray, (x, y, z), 0.45) for x in np.linspace(-4.5, -0.2, 6)), f"tray hole for finger {fi} lines up with its lane")
ok(not any(inside(tray, (x, C[1], C[2]), 0.45) for x in np.linspace(-4.5, -0.2, 6)), "tray hole for the thumb tendon is on the swing axis")
bossx = 0.6 - tray.BoundingBox().xmax
ok(0 < bossx < 1.0, f"end wall closes the pivot bore: carrier boss can't slide out ({bossx:.1f} mm end play)")
for y, z in V.TRAY_SCREWS:
    ok(all(inside(palm, (x, y + dy, z + dz), 0.3) for x in (2.0, 5.0, 8.0) for dy, dz in ((1.6, 0), (-1.6, 0), (0, 1.6), (0, -1.6))), f"tray screw (y {y:.0f}, z {z:.0f}): 9 mm pilot surrounded by plastic")
    ok(not inside(tray, (-2.0, y, z), 0.6), f"tray screw (y {y:.0f}, z {z:.0f}): clearance hole open in the end wall")
    ok(abs(y) >= 30, f"tray screw (y {y:.0f}): beside the servo frames (|y| <= 27); drive it before the servos go in")

# --- spools: horn recess, knot hole
for k, r in (("spool_32", V.FINGER_SPOOL_R), ("spool_26", V.THUMB_SPOOL_R)):
    s = P[k]
    ok(not inside(s, (0, 0, 1.0), 0.5) and not inside(s, (14.0, 0, 1.0), 0.5) and not inside(s, (-14.0, 0, 1.0), 0.5) and inside(s, (0, 6.0, 1.0), 0.5), f"{k}: double-arm horn slot open, plastic beside the arms")
    ok(inside(s, (14.0, 0, V.HORN_DEPTH + 0.4), 0.3) and inside(s, (15.5, 0, V.HORN_DEPTH + 0.6), 0.3), f"{k}: roof over the horn arms, out to their tips")
    hx = r + V.KNOT_HOLE_R - 0.3
    ok(not inside(s, (hx, 0, 11.2), 0.45) and not inside(s, (hx + 0.2, 0, V.SPOOL_DRUM_TOP - 0.25), 0.2), f"{k}: knot hole open through the top flange and out under it")
    ok(inside(s, (hx + V.KNOT_HOLE_R + 0.45, 0, 11.7), 0.3), f"{k}: closed hole: rim outside it")
    ok(not inside(s, (0, 0, 8.0), 1.5), f"{k}: horn screw counterbore open for a screwdriver")

sp = {sid: (np.array([sx + V.SPOOL_X, sy]), (V.THUMB_SPOOL_R if sid == "S5" else V.FINGER_SPOOL_R) + V.SPOOL_LIP) for sid, (sx, sy) in V.SLOTS.items()}
gaps = sorted((float(np.linalg.norm(sp[a][0] - sp[b][0]) - sp[a][1] - sp[b][1]), a, b) for a, b in itertools.combinations(sp, 2))
ok(gaps[0][0] >= 2.0, f"spools clear each other with every shaft toward the palm (closest {gaps[0][1]}-{gaps[0][2]}: {gaps[0][0]:.1f} mm)")
for sid, (c, ro) in sp.items():
    d = min(float(np.hypot(*(c - q))) for q in [np.array([x, y]) for x in (-39.0, -25.0) for y in (37.0, -37.0)])
    ok(d - ro >= 1.0, f"{sid} spool clears the comb posts ({d - ro:.1f} mm)")

# --- comb screws onto its posts
comb = P["tendon_comb"]
ok(comb.intersect(tray).Volume() < 0.5 and all(abs(comb.BoundingBox().zmin - 30.0) < 0.01 for _ in [0]), "comb sits on its posts")

# --- team-review fixes
lw, ll = V.S6_LEAD
ych = yc6 - HC.S6_W / 2 - 0.2 - ll + lw / 2
ok(all(not inside(palm, (x, ych, -V.T + 1.5), 0.6) for x in np.linspace(0.5, HC.S6_FACE + HC.S6_LEN - 1.0, 12)), "S6 lead: channel open under the plate from the pocket to the wrist face")
ok(not inside(tray, (-2.0, ych, -V.T + 1.5), 0.6), "S6 lead: notch through the tray end wall")
ok(all(min(abs(ych - lw / 2 - (y + V.SLOT_R)), abs(ych + lw / 2 - (y - V.SLOT_R))) >= 2.0 for y in [HC.LANES[0]]), "S6 lead channel stays 2+ mm from the index tendon slot")
for sid, (sx, sy) in V.SLOTS.items():
    top = -24 + V.TRAY_FRAME_H
    ok(all(not inside(tray, (sx + x, sy, z), V.CABLE_SLIT / 2 - 0.3) for x in (12.5, 15.0, 17.5) for z in (-22.5, -15.0, top - 1.0)), f"{sid}: cable slit open full height through the shaft-end wall")
    ok(all(inside(tray, (sx + 14.8, sy + d, top - 2.0), 0.8) for d in (-5.0, 5.0)) and inside(tray, (sx - 13.8 + 2.2, sy, top - 4.0), 0.3) and not inside(tray, (sx - 13.8, sy, top - 4.0), 0.5), f"{sid}: pillars either side of the slit for the ear, screw pilot at the other end")
for x, y in V.BOARD_POSTS:
    ok(inside(tray, (x + 2.5, y, -21.0), 0.3) and not inside(tray, (x, y, -20.0), 0.6), f"board post ({x:.0f}, {y:.0f}) with an M2 pilot")
for k in ("spool_32", "spool_26"):
    s = P[k]
    ok(inside(s, (0, 3.0, 2.75), 0.3) and not inside(s, (0, 0, V.HORN_DEPTH + 1.8), 0.5), f"{k}: 1.5 mm web under the centre screw")
for f in G["fingers"]:
    pw = np.asarray(f["B"], float) + np.asarray(f["U"], float) / np.linalg.norm(f["U"]) * (FG.WIRE_X_BASE)
    Yd = -np.asarray(f["N"], float); Yd /= np.linalg.norm(Yd); Zd = np.cross(np.asarray(f["U"], float) / np.linalg.norm(f["U"]), Yd)
    q = pw + Zd * (-FG.W / 2 + 0.6) + Yd * (FG.R + 2.0)
    ok(not inside(palm, tuple(q), 0.5), "FSR wire hole open through the socket floor")

# --- whole-hand fit: nothing collides in any pose
poses = {"open": ([[0, 0, 0]] * 4 + [[0, 0]], 0.0), "half": ([[45, 45, 30]] * 4 + [[45, 40]], 20.0),
         "fist": ([[90, 95, 80]] * 4 + [[0, 0]], 0.0), "thumb_curl": ([[0, 0, 0]] * 4 + [[60, 50]], 40.0),
         "thumb_swing": ([[0, 0, 0]] * 4 + [[0, 0]], 40.0)}
for name, (curls, beta) in poses.items():
    A = V.assembly(G, parts, curls, beta)
    A["servo_S6"] = s6
    bad = []
    for a, b in itertools.combinations(list(A), 2):
        ba, bb = A[a].BoundingBox(), A[b].BoundingBox()
        if ba.xmax < bb.xmin or bb.xmax < ba.xmin or ba.ymax < bb.ymin or bb.ymax < ba.ymin or ba.zmax < bb.zmin or bb.zmax < ba.zmin:
            continue
        v = A[a].intersect(A[b]).Volume()
        if v > 1.0:
            bad.append((a, b, round(v, 1)))
    ok(not bad, f"pose {name}: no collisions" + (f" {bad}" if bad else ""))
print("ALL PASS" if not fails else f"{fails} FAILED")
