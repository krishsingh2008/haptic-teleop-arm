"""
Haptic Teleop Hand v1: the December build. Rev G fingers on the rev H palm, built for a person to put together.
Run:  python hand_v1.py        (writes every printed part to ./parts_v1/)

What's different from hand_cad.py (which it reuses for the hand geometry, palm surface, S6 layout and the
thumb carrier):
  * Fingers and thumb are rev G (finger_revG.py): screw-wheel elastics with drop-in knot anchors.
  * Tendons run in OPEN slots on the back of the palm, not closed channels: the slot is the tendon's path swept
    straight down to the back face, so you lay the line in from behind. The palm prints back face down, so each
    slot is just a gap in the first layers; nothing to clean out.
  * One back plate on the flat back of the palm covers the slots and holds S6 in (replaces s6_cover). 6 x M2 x 8.
  * The forearm tray reaches the palm: its end wall screws to the palm's wrist face (3 x M2 x 10 from inside the
    tray, driven before the servos go in) and has one tendon hole per lane. When the wrist is built later it goes
    between them.
  * Spools tie off like the finger wheels (Nov 30): the line goes up a closed 1.4 mm hole in the top flange, knot on
    top. Fine tension is OPEN[] in the firmware (the servo angle where that line is just snug).
  * The tendon comb is held by 2 x M2 x 8 instead of glue. Servo frames are labelled with their servo and pin.
  * One pilot size everywhere: 1.8 mm.
"""
import os, sys, math, json
import numpy as np
import cadquery as cq
from cadquery import Solid, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hand_cad as HC
import finger_revG as FG
HC.F = FG                                   # palm sockets, thumb carrier and assembly now use rev G parts
F = FG
from hand_cad import wp, frame_loc, placed, rod, hand_geometry, palm_body, s6_box, S6_FACE, S6_LEN, S6_W, S6_T, S6_TAB_X, S6_TAB_SPAN, LANES, LANE_Z

R, W = FG.R, FG.W
T = 22.0
PILOT = 1.8                                 # every M2 self-tapper (gauge)
CLEAR, CSK = 2.4, 4.4                       # M2 clearance hole, countersink diameter
SLOT_R = 1.25                               # tendon slot half-width (2.5 mm slot)
PLATE_T, PLATE_INSET, PLATE_X = 2.0, 0.0, (0.0, 81.0)   # Nov 25: plate covers the whole back, edge to edge, so the bottom reads
HC.BACK_FILLET = 0.0                                      # as one flat face (was inset 4.5 with the slot ends showing); the
                                                          # palm's back edge stays square and the plate carries the round-over
TRAY_SCREWS = [(-32.5, -10.0), (-32.5, -18.0), (33.0, -18.0)]   # (y, z) on the wrist face: 6 mm outside the servo frames (|y| < 27), so a
                                                                 # straight #0 driver's handle clears them (at 30 it had to tilt)
S6_ROOF_GAP = 1.0                           # pocket roof 1.0 over S6 (was 0.2): a 23 mm bridge sags up to ~1 mm, it must not push the servo
S6_LEAD = (4.0, 3.0)                        # S6 lead exits: notch width, length out of each pocket end (y), at the far end from the shaft
THUMB_NOTCH = 15.5                          # thumb notch reaches 15.5 mm in from the swing axis (was 12): the wider palm's top sits higher there
CORNER_R = 6.0                              # inside corners of the tendon slots (where the line bears) rounded to this
WIRE_HOLE_R = 1.25                          # FSR wires: 2.5 mm hole through each finger socket's floor to the palm back


def pilot_hole(at, direction, depth, d=PILOT):
    return wp(Solid.makeCylinder(d / 2, depth, Vector(*at), Vector(*direction)))


def csk_hole(at, direction, length):
    """Clearance hole + 90 deg countersink, head side at `at`, going along `direction`."""
    v = Vector(*direction).normalized()
    h = wp(Solid.makeCylinder(CLEAR / 2, length, Vector(*at), v))
    h = h.union(wp(Solid.makeCone(CSK / 2, CLEAR / 2, (CSK - CLEAR) / 2, Vector(*at), v)))
    return h.union(wp(Solid.makeCylinder(CSK / 2, 3, Vector(*at) - v * 3, v)))


# ----------------------------------------------------------------------------- tendon paths (hand frame)
def tendon_path(G, fi):
    """Same path as hand_cad's internal channel: out of the finger base, down to z = -15, back to its lane."""
    f = G["fingers"][fi]
    ex = f["B"] + f["U"] * (-FG.BASE_L) + (-f["N"]) * FG.FLEX_Y
    lane = LANES[fi]
    pts = [ex + f["U"] * 1.0, ex - f["U"] * 6, np.array([ex[0] - 18, 0.75 * f["B"][1] + 0.25 * lane, LANE_Z])]
    if fi == 0:
        pts.append(np.array([50.0, lane, LANE_Z]))
    pts.append(np.array([-1.5, lane, LANE_Z]))
    return pts


def slot_cut(pts, r=SLOT_R, z_floor=-T - 2):
    """The path swept straight down to below the back face: a slot you lay the line into from behind."""
    out = None
    for a, b in zip(pts[:-1], pts[1:]):
        h = np.array([b[0] - a[0], b[1] - a[1], 0.0]); Lh = float(np.linalg.norm(h)); h /= Lh
        nrm = np.cross([0, 0, 1.0], h)
        quad = [a - nrm * r, b - nrm * r, np.array([b[0], b[1], z_floor]) - nrm * r, np.array([a[0], a[1], z_floor]) - nrm * r]
        face = cq.Face.makeFromWires(cq.Wire.makePolygon([Vector(*map(float, q)) for q in quad], close=True))
        prism = wp(Solid.extrudeLinear(face, Vector(*map(float, nrm * 2 * r))))
        s = prism.union(rod(a, b, r))
        out = s if out is None else out.union(s)
    for p in pts:                                        # round the corners where segments meet
        out = out.union(wp(Solid.makeCylinder(r, p[2] - z_floor, Vector(p[0], p[1], z_floor))))
    for a, p, b in zip(pts[:-2], pts[1:-1], pts[2:]):    # inside of each bend, where the taut line bears: radius CORNER_R, not a sharp wall
        c = inside_corner(a, p, b, r, z_floor)
        if c is not None:
            out = out.union(c)
    return out


def inside_corner(a, p, b, r, z_floor, rho=CORNER_R):
    d1 = np.array([p[0] - a[0], p[1] - a[1]]); d1 /= np.linalg.norm(d1)
    d2 = np.array([b[0] - p[0], b[1] - p[1]]); d2 /= np.linalg.norm(d2)
    turn = d1[0] * d2[1] - d1[1] * d2[0]
    phi = math.acos(max(-1.0, min(1.0, float(d1 @ d2))))
    if phi < math.radians(5):
        return None
    sgn = 1.0 if turn > 0 else -1.0
    n1 = sgn * np.array([-d1[1], d1[0]]); n2 = sgn * np.array([-d2[1], d2[0]])      # toward the inside of the bend
    q = np.array(p[:2]) + r * (n1 + n2) / (1 + float(n1 @ n2))                       # where the two inside walls meet
    t = rho * math.tan(phi / 2)
    t1, t2 = q - d1 * t, q + d2 * t
    ctr = t1 + n1 * rho
    za = p[2] + (a[2] - p[2]) * min(1.0, t / float(np.hypot(*(np.array(a[:2]) - p[:2]))))   # slot height where the arc meets each wall
    zb = p[2] + (b[2] - p[2]) * min(1.0, t / float(np.hypot(*(np.array(b[:2]) - p[:2]))))
    z_top = max(p[2], za, zb) + r
    poly = cq.Workplane("XY").polyline([tuple(t1), tuple(q), tuple(t2), tuple(ctr)]).close().extrude(z_top - z_floor).translate((0, 0, z_floor))
    return poly.cut(wp(Solid.makeCylinder(rho, z_top - z_floor + 2, Vector(ctr[0], ctr[1], z_floor - 1))))


# ----------------------------------------------------------------------------- back plate outline
def plate_face(G, x_front, grow=0.0):
    raw = HC.palm_shell(G, x_front, T + 12.0, z_top=12.0, raw=True)
    wire = raw.faces("<Z").val().outerWire()
    inner = wire.offset2D(-(PLATE_INSET - grow), "arc")[0] if abs(PLATE_INSET - grow) > 1e-6 else wire
    face = cq.Workplane("XY").add(cq.Face.makeFromWires(inner)).wires().toPending().extrude(1).val()
    zb = face.BoundingBox().zmin
    x1 = x_front                                         # plate runs right up to the knuckle edge
    clip = cq.Workplane("XY").box(x1 - PLATE_X[0] + 2 * grow, 300, 10, centered=False).translate((PLATE_X[0] - grow, -150, zb - 5)).val()
    return face.intersect(clip), zb


def plate_body(G, x_front, grow=0.0, z0=-T, thick=PLATE_T):
    slab, zb = plate_face(G, x_front, grow)
    bottom = min(slab.Faces(), key=lambda f: f.Center().z)
    return wp(Solid.extrudeLinear(bottom, Vector(0, 0, thick))).translate((0, 0, z0 - zb))


def plate_screws(G, palm_raw, x_front):
    """6 well-spread spots on the plate, over solid palm 8 mm deep, clear of slots, S6 and countersinks."""
    pf, _ = plate_face(G, x_front, -3.0)
    bb = pf.BoundingBox()
    cands = [(x, y) for x in np.arange(bb.xmin, bb.xmax, 3.0) for y in np.arange(bb.ymin, bb.ymax, 3.0)]
    zt = pf.BoundingBox().zmin + 0.5
    ring = [(0, 0)] + [(2.2 * math.cos(a), 2.2 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 6, endpoint=False)]
    good = [(x, y) for x, y in cands if pf.isInside(Vector(x, y, zt), 0.01)
            and all(palm_raw.isInside(Vector(x + dx, y + dy, z), 0.01) for dx, dy in ring for z in (-T + 2.5, -T + 6.0, -T + 9.5))]
    pick = [max(good, key=lambda p: p[0] + 0.3 * p[1])]
    while len(pick) < 6:
        pick.append(max(good, key=lambda p: min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in pick)))
    return pick


# ----------------------------------------------------------------------------- palm
RIGHT_HAND = True            # Nov 30: Krish wants a right hand. The CAD is drawn as a left hand and the hand-frame parts are
                             # mirrored (y -> -y) on export. Fingers, bases, wheels and spools are left as they are: they're
                             # symmetric about their own mid-plane where it matters (sockets, screws, pins).
MIRROR_PARTS = {"palm", "back_plate", "thumb_carrier", "forearm_tray", "tendon_comb", "table_stand"}
KNUCKLE_WALL = 2.0                          # side walls of each socket where the palm reaches forward under a finger base


def knuckle_blocks(G, x_front):
    """Nov 28 fix: the palm's straight front edge sits at the little finger's knuckle (it is set furthest back), so the
    index, middle and ring bases hung 15-18 mm out of the palm: sockets only 4-7 mm deep and their M2 x 16 holes landed
    past the edge. Each finger gets a block reaching forward to its own knuckle limit (B.x - R - 1.5, the same tongue
    clearance as before), from the palm back up to 0.5 mm under the base's palm face. The socket, screw holes and FSR
    wire hole are cut through it afterwards, as before."""
    # Nov 30: the wall between two neighbouring sockets is filled right across (each block reaches its neighbour's
    # centreline; the sockets are cut afterwards), so it's a full-length 3.5-4 mm wall with a square front instead of
    # two 2 mm walls with rounded corners meeting in a sliver. The printed H1 palm's index-middle wall was a 6 mm long
    # fin anchored only at its foot, and snapped along its layers.
    fs = G["fingers"]; out = None
    x_max = max(f["B"][0] for f in fs) - R - 1.5
    for i, f in enumerate(fs):
        B = np.asarray(f["B"], float)
        if B[0] - R - 1.5 <= x_front + 0.5:
            continue
        loc = frame_loc(f["B"], f["U"], f["N"])
        U = np.asarray(f["U"], float); U /= np.linalg.norm(U); Y = -np.asarray(f["N"], float); Y /= np.linalg.norm(Y); Z = np.cross(U, Y)
        hw = FG.W / 2 + 0.2 + KNUCKLE_WALL
        lo, hi = -hw, hw
        for j in (i - 1, i + 1):
            if 0 <= j < len(fs):
                dz = float(np.dot(np.asarray(fs[j]["B"], float) - B, Z))
                hi, lo = (max(hi, dz), lo) if dz > 0 else (hi, min(lo, dz))
        blk = FG.box(x_front - B[0] - 6.0, x_max - B[0] + 1.0, -R + 0.5, R + 30.0, lo, hi)   # finger frame: x along, y to the back;
        # Nov 30b: every block runs past the front and palm_part trims them all to knuckle_curve()
        blk = wp(placed(blk, loc)).intersect(cq.Workplane("XY").box(400, 400, 60, centered=False).translate((-200, -200, -T)))
        out = blk if out is None else out.union(blk)
    return out if out is not None else cq.Workplane("XY")


def knuckle_curve(G, lam=60.0, corner=1.5):
    """Nov 30b: the palm front as one smooth curve instead of a step per finger. Across each socket's width it never
    comes past that finger's limit (B.x - R - 1.5), so no finger loses swing clearance; it rounds the steps off on
    the walls between sockets and the two outer corners. Fit: as far forward as possible, penalised for bending.
    Returns (y, x) points from y_lo to y_hi."""
    from scipy.optimize import minimize
    hs = FG.W / 2 + 0.2
    y = np.linspace(G["y_lo"] - 1.0, G["y_hi"] + 1.0, 225); dy = y[1] - y[0]
    env = np.full_like(y, np.inf); span = np.zeros(len(y), bool)
    for f in G["fingers"]:
        B = np.asarray(f["B"], float); U = np.asarray(f["U"], float); U /= np.linalg.norm(U)
        m = np.abs(y - B[1]) <= hs
        env[m] = np.minimum(env[m], B[0] + (-R - 1.5 - (y[m] - B[1]) * U[1]) / U[0]); span |= m
    ys = [f["B"][1] for f in G["fingers"]]
    for m, x in ((y > max(ys) + hs + 1.0, env[y <= max(ys) + hs][-1]), (y < min(ys) - hs - 1.0, env[y >= min(ys) - hs][0])):
        env[m] = x - corner                                                  # outer corners
    lim = np.isfinite(env)
    cost = lambda s: -s[span].sum() * dy + lam * ((np.diff(s, 2) / dy ** 2) ** 2).sum() * dy
    r = minimize(cost, np.where(lim, env, 0.0).clip(max=env[lim].min()), method="SLSQP", options={"maxiter": 500},
                 constraints=[{"type": "ineq", "fun": lambda s: env[lim] - s[lim], "jac": lambda s: -np.eye(len(y))[lim]}])
    x = r.x
    assert r.success and np.all(x[lim] <= env[lim] + 0.01), "knuckle curve fit failed"
    return y, x


def palm_part(G):
    fs = G["fingers"]; th = G["thumb"]; C = th["C"]; yc = C[1] - 5.9; yh = G["y_hi"]
    x_front = min(f["B"][0] for f in fs) - R - 1.5
    HC.S6_GUARD = _s6_guard_box(G)
    body = palm_body(G, x_front, T)
    body = body.union(knuckle_blocks(G, x_front))       # Nov 28: every socket full depth, not just the little finger's
    ky, kx = knuckle_curve(G)                           # Nov 30b: trim the whole front to one smooth curve
    pts = [(float(kx[i]), float(ky[i])) for i in sorted(set(range(0, len(ky), 4)) | {len(ky) - 1})]
    ahead = (cq.Workplane("XY").workplane(offset=-T - 1).moveTo(300.0, pts[0][1]).lineTo(*pts[0]).spline(pts[1:], includeCurrent=True)
             .lineTo(300.0, pts[-1][1]).close().extrude(T + 60))
    body = body.cut(ahead)
    for f in fs:
        loc = frame_loc(f["B"], f["U"], f["N"])
        body = body.cut(wp(placed(FG.box(-FG.BASE_L - 0.4, R + 0.6, -R - 20.0, R + 0.3, -W / 2 - 0.2, W / 2 + 0.2), loc)))
        Yd = -np.asarray(f["N"], float); Yd /= np.linalg.norm(Yd); Zd = np.cross(np.asarray(f["U"], float) / np.linalg.norm(f["U"]), Yd)
        for zz in (-5.0, 5.0):                           # M2 x 16 flat-heads from the back into the finger base
            hx = -FG.BASE_L / 2 - 2
            p0 = np.asarray(f["B"], float) + np.asarray(f["U"], float) / np.linalg.norm(f["U"]) * hx + Zd * zz
            y_exit = (-T - p0[2]) / Yd[2]
            hole = FG.cyl_y(CLEAR / 2, hx, zz, -R - 1, y_exit + 3)
            csk = wp(Solid.makeCone(CLEAR / 2, CSK / 2, (CSK - CLEAR) / 2, Vector(hx, y_exit - (CSK - CLEAR) / 2, zz), Vector(0, 1, 0)))
            csk = csk.union(FG.cyl_y(CSK / 2, hx, zz, y_exit - 0.01, y_exit + 3))
            body = body.cut(wp(placed(hole.union(csk), loc)))
        body = body.cut(wire_hole(f, loc, Yd, Zd))                                  # FSR wires out to the back
    for fi in range(4):
        body = body.cut(slot_cut(tendon_path(G, fi)))
    # thumb: notch for hub / horn / arm, pivot bore (the thumb tendon runs down the axis), S6 pocket open to the back
    body = body.cut(cq.Workplane("XY").box(23.6 - 4.0, yh + 20 - (C[1] - THUMB_NOTCH), 40, centered=False).translate((4.0, C[1] - THUMB_NOTCH, C[2] - 10.5)))   # to 23.6: room to slide the carrier onto its peg
    body = body.cut(wp(Solid.makeCylinder(2.15, 6.0, Vector(-1.0, C[1], C[2]), Vector(1, 0, 0))))
    body = s6_cuts(G, body)                             # Nov 28: measured MG90S, slide-in from the back (see s6_cuts)
    # the plate sits ON the flat back (a flush recess would be a 70 x 80 mm bridge when the palm prints back-down)
    screws = PLATE_SCREWS_PRINTED or plate_screws(G, body.val(), x_front)     # keep the printed plate's holes
    for x, y in screws:
        body = body.cut(pilot_hole((x, y, -T - 0.01), (0, 0, 1), 8.0))
    for y, z in TRAY_SCREWS:                             # tray end wall screws into the wrist face
        body = body.cut(pilot_hole((-0.01, y, z), (1, 0, 0), 9.0))
    return body, x_front, screws


def wire_hole(f, loc, Yd, Zd, extra=0.0):
    """2.5 mm FSR wire hole from the finger socket floor out through the palm back (and the plate, with extra)."""
    p0 = np.asarray(f["B"], float) + np.asarray(f["U"], float) / np.linalg.norm(f["U"]) * FG.WIRE_X_BASE + Zd * (-W / 2 + 0.6)
    y_exit = (-T - p0[2]) / Yd[2]
    return wp(placed(FG.cyl_y(WIRE_HOLE_R, FG.WIRE_X_BASE, -W / 2 + 0.6, R - 1, y_exit + 3 + extra), loc))


def back_plate(G, x_front, screws):
    """Plate on the back of the palm over the tendon slots and S6. Prints outer face down, S6 block up."""
    C = G["thumb"]["C"]
    plate = plate_body(G, x_front, z0=-T - PLATE_T)
    try:
        plate = plate.faces("<Z").edges().fillet(1.5)   # rounds the outer edge (the palm's back edge is square now)
    except Exception:
        pass
    # Nov 30: S6 is held by the plate alone. A block under the servo's body, and a stop behind its far end that keeps
    # the spline in the horn (no shims). Sized for a case-face-to-horn-top of 10.0-11.0 mm (measured 10.5).
    ys = s6_yc(C); f_lo, f_hi = s6_face_range()
    zb = C[2] - S6M_T / 2 - 0.2                          # servo underside
    block = cq.Workplane("XY").box(f_lo + S6M_LEN - 0.5 - (f_hi + 0.5), S6M_W - 4, zb - (-T), centered=False).translate((f_hi + 0.5, ys - S6M_W / 2 + 2, -T - 0.01))
    x_end = f_hi + S6_SLIDE + S6M_LEN + 0.3
    sx0 = f_hi + S6M_LEN + 0.25
    stop = cq.Workplane("XY").box(x_end - 0.3 - sx0, 16.0, C[2] + 4.0 - (-T), centered=False).translate((sx0, ys - 8.0, -T - 0.01))
    try:
        stop = stop.faces(">Z").edges().chamfer(0.8)     # finds the gap as the plate goes on
    except Exception:
        pass
    plate = plate.union(block).union(stop)
    for x, y in screws:
        plate = plate.cut(csk_hole((x, y, -T - PLATE_T), (0, 0, 1), PLATE_T + 1))
    for f in G["fingers"]:                               # FSR wires come out through the plate too
        Yd = -np.asarray(f["N"], float); Yd /= np.linalg.norm(Yd); Zd = np.cross(np.asarray(f["U"], float) / np.linalg.norm(f["U"]), Yd)
        plate = plate.cut(wire_hole(f, frame_loc(f["B"], f["U"], f["N"]), Yd, Zd, extra=PLATE_T + 2))
    return plate


# ----------------------------------------------------------------------------- S6 (thumb swing servo), measured Nov 28
# From Krish's ruler photos of the MG90S (scaled off its 22.8 mm case length): case 22.7 tall (along the shaft) x 22.8
# long x 12.2 thick; the shaft sits 6.2 mm from one end; the mounting ears are 2.7 thick, 1.6-4.3 mm below the shaft
# face, 32.7 tip to tip; the gear boss stands 5.8 mm proud of the face (r 6.0 round the shaft plus a lobe toward the case
# centre reaching ~8.8 mm); the spline stands 4.0 mm above the boss.
#
# How it goes in (nothing taken apart): the double-arm horn, with ONE arm snipped off, is pressed into the carrier's hub
# face first (remaining arm pointing to the back of the hand). The carrier goes into its notch and onto its pivot peg.
# The servo then drops into its pocket from the back of the palm S6_SLIDE further toward the fingers than its final spot,
# and slides toward the wrist so its spline goes into the horn. A stop on the back plate drops in behind the servo's
# far end and keeps it there (Nov 30: replaces the loose shims).
S6M_LEN, S6M_W, S6M_T = 22.7, 22.8, 12.2
S6M_SHAFT_END = 6.0         # photos: 5.9 and 6.2
S6M_EAR = (1.4, 5.0)         # photos: 1.4-4.1, 1.6-4.3, 1.6-5.0
S6M_EAR_SPAN = 32.6
S6M_BOSS_H = (5.0, 6.0)      # photos: 5.1 and 5.8, so the pocket takes either
S6M_BOSS_R, S6M_LOBE_R, S6M_LOBE_OFF = 6.0, 4.6, 4.2
S6_POCKET = (23.4, 12.8)     # same clearance as the tray frames
S6_HORN_ANG = -110.0         # horn arm direction at thumb-open, deg from +y in the y-z plane (-90 = straight to the back);
                             # tilted 20 deg so its 40 deg sweep stays centred under the carrier, well inside the palm edge
S6C_HORN_X = 12.5            # the horn's top (arm) face sits on the recess floor here
S6C_HUB_FACE = 15.0          # carrier hub face; the horn's hub boss stands proud of it toward the servo
S6_D_RANGE = (10.0, 11.0)    # case face to the top of the horn's arms, horn pressed fully on: measured 10.5 (Nov 30 photo)
S6_SLIDE = 4.5               # spline engagement (4.0) + 0.5
S6_PEG_X0 = 1.5              # pivot peg 2.5 mm into the wrist wall (it only locates)
PLATE_SCREWS_PRINTED = None  # Nov 30: the back plate is reprinted (servo stop built in), so its screws are picked afresh


def s6_yc(C):
    return C[1] - (S6M_W / 2 - S6M_SHAFT_END)       # case centre: the shaft end is toward the thumb (+y)


def s6_face_range():
    return S6C_HORN_X + S6_D_RANGE[0], S6C_HORN_X + S6_D_RANGE[1]


def s6_cuts(G, body):
    """Nov 29 clean-up: four plain cuts. Servo bay (body + gear boss + slide room) and ear slot, both open to the back
    with a 1 mm lead-in; a blind fan under the carrier for the horn arm's sweep; the cable's pocket at the bay's thumb
    end with one slot out through the thumb-side edge."""
    C = G["thumb"]["C"]; yc = s6_yc(C)
    f_lo, f_hi = s6_face_range()
    zb, zr = -T - 1, C[2] + S6M_T / 2 + S6_ROOF_GAP
    def bx(x0, x1, y0, y1, za, zb_):
        return cq.Workplane("XY").box(x1 - x0, y1 - y0, zb_ - za, centered=False).translate((x0, y0, za))
    def lead_in(x0, x1, y0, y1, c=1.0):                  # 45 deg chamfer round an opening in the back face
        return (cq.Workplane("XY").workplane(offset=-T - 0.01).center((x0 + x1) / 2, (y0 + y1) / 2)
                .rect(x1 - x0 + 2 * c, y1 - y0 + 2 * c).extrude(c, taper=45))
    x_end = f_hi + S6_SLIDE + S6M_LEN + 0.3
    hw = S6_POCKET[0] / 2
    xe0, xe1, he = f_lo + S6M_EAR[0] - 0.3, f_hi + S6_SLIDE + S6M_EAR[1] + 0.3, S6M_EAR_SPAN / 2 + 0.5
    cut = bx(S6C_HUB_FACE, x_end, yc - hw, yc + hw, zb, zr).union(bx(xe0, xe1, yc - he, yc + he, zb, zr))
    cut = cut.union(lead_in(S6C_HUB_FACE, x_end, yc - hw, yc + hw)).union(lead_in(xe0, xe1, yc - he, yc + he))
    # horn arm sweep: sector round the swing axis, 17 deg either side of the arm's 40 deg travel, r 16.6, below the notch floor
    a0, a1 = np.radians(S6_HORN_ANG - 17), np.radians(S6_HORN_ANG + 40 + 17)
    pts = [(0.0, 0.0)] + [(16.6 * np.cos(a), 16.6 * np.sin(a)) for a in np.linspace(a0, a1, 24)]
    pl = cq.Plane(origin=(S6C_HORN_X - 0.4, C[1], C[2]), xDir=(0, 1, 0), normal=(1, 0, 0))
    fan = cq.Workplane(pl).polyline(pts).close().extrude(S6C_HUB_FACE + 0.5 - (S6C_HORN_X - 0.4))
    cut = cut.union(fan.intersect(bx(0, 40, 0, 120, -T + 1.2, C[2] - 10.4)))         # blind: 1.2 mm of floor stays under it
    # cable: leaves the case's shaft end 2.8-5.1 mm from its bottom, mid-thickness
    xc0 = f_lo + S6M_LEN - 5.4
    cut = cut.union(bx(xc0, x_end, yc + hw - 0.01, yc + hw + 3.0, zb, C[2] + 1.0))
    cut = cut.union(bx(xc0 + 0.5, xc0 + 8.5, yc + hw + 2.9, G["y_hi"] + 20, zb, -T + 3.2))
    return body.cut(cut)


def thumb_carrier(G):
    """Hub on the swing axis (x through C) + arm + rev G knuckle clevis. Nov 28 rework for the measured MG90S:
    hub face at 15.0, a recess for the double-arm horn with one arm snipped (the other points to the back of the hand),
    the pivot peg 2.5 mm long, and the thumb tendon leaving the axis at x 4.6 so it passes clear of the horn."""
    F = HC.F
    th = G["thumb"]; C, m, n, Lm = th["C"], np.asarray(th["m"], float), th["n"], th["Lm"]
    loc = frame_loc(th["M"], m, n)
    arm = F.box(-(Lm - 6.0), -F.BASE_L + 1, -R, R, -W / 2 + 1, W / 2 - 1)
    part = wp(placed(F.base(), loc)).union(wp(placed(arm, loc)))
    part = part.union(wp(Solid.makeCylinder(9.4, S6C_HUB_FACE - 4.5, Vector(4.5, C[1], C[2]), Vector(1, 0, 0))))
    part = part.union(wp(Solid.makeCylinder(2.0, 4.8 - S6_PEG_X0, Vector(S6_PEG_X0, C[1], C[2]), Vector(1, 0, 0))))
    part = part.intersect(cq.Workplane("XY").box(400, 400, 400, centered=False).translate((S6_PEG_X0, -200, -200)))
    # nothing of the carrier where the servo, its boss and the horn's hub boss go
    part = part.cut(cq.Workplane("XY").box(40, 400, 400, centered=False).translate((S6C_HUB_FACE, -200, -200)).cut(
        cq.Workplane("XY").box(400, 400, 400, centered=False).translate((-50, -200, C[2] + 9.0))))
    # thumb tendon: down the axis through the peg, off it at x 4.6, straight to the arm's flexor channel, up the arm
    a_start = np.asarray(th["M"], float) + m * (-(Lm - 2.0)) + (-np.asarray(n, float)) * F.FLEX_Y
    p_arm = a_start + m * 8.0
    part = part.cut(wp(Solid.makeCylinder(1.1, 5.6, Vector(-1.0, C[1], C[2]), Vector(1, 0, 0))))
    part = part.cut(HC.rod(np.array([4.6, C[1], C[2]]), p_arm, 1.1))
    part = part.cut(wp(placed(F.cyl_x(F.FLEX_D, F.FLEX_Y, -(Lm - 2.0) + 8.0, -F.BASE_L + 2), loc)))
    # horn recess, pressed in from the hub face: hub r 3.9 + one arm toward -z (root 6.4, tip 4.6, reach 16.0)
    d = S6C_HUB_FACE + 0.5 - S6C_HORN_X
    pl = cq.Plane(origin=(S6C_HORN_X, C[1], C[2]), xDir=(0, 1, 0), normal=(1, 0, 0))
    ca, sa = np.cos(np.radians(S6_HORN_ANG + 90)), np.sin(np.radians(S6_HORN_ANG + 90))      # rotate the straight-down arm
    e = HORN_EXTRA
    arm_pts = [(u * ca - v * sa, u * sa + v * ca) for u, v in [(-HORN_W_ROOT / 2 - e, 0), (HORN_W_ROOT / 2 + e, 0), (HORN_W_TIP / 2 + e, -(HORN_REACH + 0.2 + e)), (-HORN_W_TIP / 2 - e, -(HORN_REACH + 0.2 + e))]]
    armc = cq.Workplane(pl).polyline(arm_pts).close().extrude(d)
    hubc = cq.Workplane(pl).circle(HORN_HUB_R + e).extrude(d)
    return part.cut(armc).cut(hubc)


# ----------------------------------------------------------------------------- forearm tray, spools, comb
SLOTS = HC.SLOTS
COMB_POST_Y = (39.5, -39.5)


def forearm_tray(G):
    C = G["thumb"]["C"]
    x0 = TRAY_X0
    plate = cq.Workplane("XY").box(-x0, 86, 5, centered=False).translate((x0, -43, -29)).edges("|Z").fillet(6)
    walls = cq.Workplane("XY").box(-x0, 3, 16, centered=False).translate((x0, 40, -27)).union(
        cq.Workplane("XY").box(-x0, 3, 16, centered=False).translate((x0, -43, -27)))
    tray = plate.union(walls)
    for sid, (sx, sy) in SLOTS.items():
        frame = cq.Workplane("XY").box(36, 16, TRAY_FRAME_H, centered=False).translate((sx - 18, sy - 8, -24))
        frame = frame.cut(cq.Workplane("XY").box(23.4, 12.8, 20, centered=False).translate((sx - 11.7, sy - 6.4, -25)))
        # Dec 1: the cable leaves the case's shaft end (+x), 2.8-5.1 mm up, and can't come off the servo, so that end wall
        # is slit full height: the servo drops in with its cable attached. Its ear rests on the two pillars, unscrewed;
        # the screw at the other end holds it down and the pocket stops it turning.
        frame = frame.cut(pilot_hole((sx - 13.8, sy, -24 + TRAY_FRAME_H - 8.0), (0, 0, 1), 8.0))
        frame = frame.cut(cq.Workplane("XY").box(7.0, CABLE_SLIT, TRAY_FRAME_H + 2, centered=False).translate((sx + 11.6, sy - CABLE_SLIT / 2, -25)))
        tray = tray.union(frame)
    for yy in COMB_POST_Y:                               # comb posts: pilot in the top for the comb screw
        post = cq.Workplane("XY").box(8, 5, 57, centered=False).translate((-36, yy - 2.5, -27))     # 8 deep (was 6): 1.8x stiffer
        for sx_, d in ((-36, -1), (-28, 1)):             # 3 mm gussets where the post leaves the side wall
            g = cq.Workplane("XZ").polyline([(sx_, -11), (sx_ + 3 * d, -11), (sx_, -8)]).close().extrude(-5).translate((0, yy - 2.5, 0))
            post = post.union(g)
        post = post.cut(pilot_hole((-32, yy, 30.01 - 8), (0, 0, 1), 8.0))
        tray = tray.union(post)
    # end wall: bolts to the palm's wrist face, one tendon hole per lane + the thumb axis
    wall = cq.Workplane("XY").box(4, 84, 29, centered=False).translate((-4, -42, -29))
    wall = wall.union(cq.Workplane("XY").box(4, 14, 10, centered=False).translate((-4, C[1] - 7, C[2] - 5)))
    tray = tray.union(wall)
    yc6 = C[1] - 5.9
    tray = tray.cut(cq.Workplane("XY").box(4.2, S6_LEAD[0], 4.5, centered=False).translate((-4.1, yc6 - S6_W / 2 - 0.2 - S6_LEAD[1], -T - 1)))   # S6 lead
    holes = [(y, LANE_Z) for y in LANES.values()] + [(C[1], C[2])]
    for y, z in holes:
        tray = tray.cut(wp(Solid.makeCylinder(1.3, 8, Vector(-6, y, z), Vector(1, 0, 0))))
        tray = tray.cut(wp(Solid.makeCone(2.3, 1.3, 1.0, Vector(-4.01, y, z), Vector(1, 0, 0))))   # lead-in on the tray side
    for y, z in TRAY_SCREWS:
        tray = tray.cut(csk_hole((-4.0, y, z), (1, 0, 0), 5.0))
    for x, y in STAND_SCREWS:                            # table stand (upright mounting)
        tray = tray.cut(csk_hole((x, y, -24.0), (0, 0, -1), 6.0))
    for x, y in BOARD_POSTS:                             # 50 x 70 perfboard (ESP32-S3 DevKit, dividers, servo headers, 5 V bus)
        post = wp(Solid.makeCylinder(3.0, 6.0, Vector(x, y, -24))).cut(pilot_hole((x, y, -24 + 6.01 - 6), (0, 0, 1), 6.0))
        tray = tray.union(post)
    return tray                                         # Dec 1: no lettering anywhere on the tray


CABLE_SLIT = 5.0                            # Dec 1: slit for the servo cable (3-wire ribbon ~3.5-4 wide)
TRAY_FRAME_H = 18.4                         # Nov 29: servo bottom on the plate to ear underside, measured (MG90S ears sit 4.3 below the case top; was 15.5)
TRAY_X0 = -218.0                            # 40 mm longer than v1's -178: room for the board behind S4
BOARD_POSTS = [(x, y) for x in (-214.0, -168.0) for y in (-33.0, 33.0)]   # 46 x 66 hole pattern of a 50 x 70 perfboard
STAND_SCREWS = [(x, y) for x in (-205.0, -180.0) for y in (-22.0, 22.0)]   # Nov 21: tray -> table stand, 4 x M2 x 10 down through the plate
                                                                              # (heads countersunk inside, under the perfboard)


def table_stand():
    """Dec 3 rework. Holds the hand upright on a table (forearm vertical) without clamps or screws into the table, and
    carries the ESP32-S3 terminal board. One flat base the whole hand stands on (the tray's end sits on it, so the hand
    is 5 mm higher): it runs 70 mm out in front of the tray under the palm side, because the old foot only stuck out
    behind and the hand tipped forward once the fingers curled. Behind the tray, 6 mm standoffs for the board in two
    hole sets, so its USB-C ports can face either side or straight back. Print base-down, no supports."""
    box = lambda x0, x1, y0, y1, z0, z1: wp(Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, Vector(x0, y0, z0)))
    xb, xt = STAND_BASE_X                                         # base: table at xb, top face (tray end, board) at xt
    z0, z1 = STAND_BASE_Z; yw = STAND_BASE_Y
    base = cq.Workplane("YZ").workplane(offset=xb).center(0, (z0 + z1) / 2).rect(2 * yw, z1 - z0).extrude(xt - xb).edges("|X").fillet(10.0)
    leg = box(xb, -168.0, -yw, yw, -35.0, -29.0)                  # bolts to the underside of the tray floor, as before; full base width so the gussets meet it
    st = base.union(leg)
    for y0 in (-yw, yw - 4.0):                                    # gussets at the base's edges, clear of the board either way round
        g = cq.Workplane("XZ").polyline([(xt - 0.01, -35.0), (xt - 0.01, -85.0), (-178.0, -35.0)]).close().extrude(-4.0).translate((0, y0, 0))
        st = st.union(g)
    for x, y in STAND_SCREWS:
        st = st.cut(pilot_hole((x, y, -29.0 + 0.01), (0, 0, -1), 6.5))
    zc = ESP_CENTER_Z
    for dy, dz in ESP_HOLES:                                      # M3 standoffs, pilot for a self-tapping M3 x 10
        post = wp(Solid.makeCylinder(3.6, ESP_STANDOFF + 0.01, Vector(xt - 0.01, dy, zc + dz), Vector(1, 0, 0)))
        st = st.union(post)
        st = st.cut(wp(Solid.makeCylinder(1.25, ESP_STANDOFF + 4.0, Vector(xt + ESP_STANDOFF - 10.0 + 0.01, dy, zc + dz), Vector(1, 0, 0))))
    return st


STAND_BASE_X = (-223.0, -218.0)              # Dec 3: 5 mm base under the tray's end (table plane moves from x -218 to -223)
STAND_BASE_Z = (-138.0, 70.0)                # from behind the board to 70 mm in front of the tray (anti-tip)
STAND_BASE_Y = 56.0                          # half width: 112 mm, wider than the 86 mm tray
ESP_CENTER_Z = -90.0                         # board centre, behind the tray
ESP_STANDOFF = 6.0                           # clears the 2.5 mm of solder pins under the board
ESP_HOLE_DX, ESP_HOLE_DY = 72.8, 32.8        # measured off Krish's ruler photo: M3 holes, 72.8 x 32.8 mm centres, 80 x 70 mm board
ESP_HOLES = ([(sy * ESP_HOLE_DX / 2, sz * ESP_HOLE_DY / 2) for sy in (-1, 1) for sz in (-1, 1)]       # long side across: USB to either side
             + [(sy * ESP_HOLE_DY / 2, sz * ESP_HOLE_DX / 2) for sy in (-1, 1) for sz in (-1, 1)])    # long side front-back: USB to the back


COMB_SLIT = 1.0      # Dec 7: lines are already tied to the spools, so each hole gets a slit up to the top face to drop the line in.
                     # The line bends down over the comb (spool below, wall hole below), so tension holds it at the bottom of its hole.


def tendon_comb():
    """Bar over the front servo row that lifts the back-row tendons clear of the front spools.
    Slits from each hole to the top face; a rib under the middle makes up the stiffness the slits take away.
    Prints upside down (top face on the bed)."""
    bar = cq.Workplane("XY").box(6, 84, 6, centered=False).translate((-35, -42, 30))
    bar = bar.union(cq.Workplane("XY").box(6, 68, 6, centered=False).translate((-35, -34, 24)))   # rib between the posts: clears the guide sleeves (|y| >= 35) and the front spools (top z 19.4)
    for y in (16.0, 5.6, -5.6, -16.0, SLOTS['S5'][1] + THUMB_SPOOL_R - 1.9):   # last one: thumb line, tangent off the r 13 spool
        bar = bar.cut(wp(Solid.makeCylinder(1.3, 10, Vector(-36, y, 33), Vector(1, 0, 0))))
        for side in (-35.0, -29.0):                      # lead-ins both faces
            d = 1 if side < -32 else -1
            bar = bar.cut(wp(Solid.makeCone(2.0, 1.3, 0.8, Vector(side - (0.01 if d > 0 else -0.01), y, 33), Vector(d, 0, 0))))
        bar = bar.cut(cq.Workplane("XY").box(8, COMB_SLIT, 4, centered=False).translate((-36, y - COMB_SLIT / 2, 33)))
        v = cq.Workplane("YZ").polyline([(y - 1.5, 36.01), (y + 1.5, 36.01), (y + COMB_SLIT / 2, 35.0), (y - COMB_SLIT / 2, 35.0)]).close().extrude(8).translate((-36, 0, 0))
        bar = bar.cut(v)                                 # V lead-in at the top of each slit
    for yy in COMB_POST_Y:
        bar = bar.cut(csk_hole((-32, yy, 36.0), (0, 0, -1), 7.0))
    return bar


FINGER_SPOOL_R = 14.0                       # Nov 30b: was 15.8. Outer edge is capped at ~18 (S1 and S2 sit 38 mm apart), so a smaller drum buys the deeper lip
SPOOL_LIP = 4.0                             # flange beyond the drum (was 2.0): finger spools 18.0 mm outer radius, 2.0 mm between S1 and S2
SPOOL_DRUM_TOP, SPOOL_TOP = 7.2, 12.2          # 4 mm of straight drum, then the 45 deg cone; same overall height as before
KNOT_HOLE_R = 0.7                           # Nov 30: same 1.4 mm closed knot hole as the finger wheels (0.9 mm of rim outside it)
THUMB_SPOOL_R = 13.0                        # was 10.1: needs ~29 mm of line to the stops (fits in 127 deg) and cuts thumb pin load ~25%
SPOOL_X = 5.5                               # MG90S shaft is 5.5 mm off the body centre; every shaft points at the palm (+x)


# Double-arm horn, measured off the ruler photo (Nov 21): 31 mm tip to tip, 7 mm hub. Sizes below include
# ~0.3 mm clearance a side. shortcut: photo-measured, so print horn_fit first and adjust these if it's tight or loose.
HORN_REACH, HORN_HUB_R, HORN_W_ROOT, HORN_W_TIP, HORN_DEPTH = 15.8, 3.9, 6.4, 4.6, 2.0


def horn_slot(e=0.0):
    """Bone-shaped pocket on the spool's bottom face, arms along x. 2.0 deep: arm ~1.6 thick + margin. e: extra clearance a side."""
    tip = HORN_REACH + e - (HORN_W_TIP / 2 + e)
    pts = [(0, HORN_W_ROOT / 2 + e), (tip, HORN_W_TIP / 2 + e), (tip, -HORN_W_TIP / 2 - e), (0, -HORN_W_ROOT / 2 - e),
           (-tip, -HORN_W_TIP / 2 - e), (-tip, HORN_W_TIP / 2 + e)]
    sl = cq.Workplane("XY").polyline(pts).close().extrude(HORN_DEPTH + 0.1).translate((0, 0, -0.1))
    for x in (tip, -tip):
        sl = sl.union(wp(Solid.makeCylinder(HORN_W_TIP / 2 + e, HORN_DEPTH + 0.1, Vector(x, 0, -0.1))))
    return sl.union(wp(Solid.makeCylinder(HORN_HUB_R + e, HORN_DEPTH + 0.1, Vector(0, 0, -0.1))))


HORN_EXTRA = 0.2                             # Nov 30: Krish had to sand the 0.3 mm-a-side carrier recess to fit the horn; spool pockets and the carrier recess get 0.5 a side
SPOOL_MOUTH_CHAMFER = 0.5


def horn_fit():
    """10-minute test: just the bottom flange of spool_32 with the horn slot. The horn should press in flush."""
    return spool(FINGER_SPOOL_R).intersect(cq.Workplane("XY").box(60, 60, 3.2, centered=(True, True, False)))


def spool(r):
    """Tendon spool for the MG90S double-arm horn (the kit has no round horn). Nov 30: tie-off like the finger wheels: the
    line goes up through a closed 1.4 mm hole in the top flange, right at the drum's surface, with a knot on top.
    Fine tension comes from OPEN[] in the firmware, not from where the knot lands. Nov 30b: 4 mm lips (was 2) so a
    slack line can't jump off; the top flange's underside is a 45 deg cone (prints without support), so the drum and
    the cone make a deep V the line sits in, and the spool is no taller than before."""
    lip, top = SPOOL_LIP, SPOOL_TOP
    fl_b = wp(Solid.makeCylinder(r + lip, 3.2, Vector(0, 0, 0)))
    drum = wp(Solid.makeCylinder(r, SPOOL_DRUM_TOP - 3.2 + 0.01, Vector(0, 0, 3.2)))
    fl_t = wp(Solid.makeCone(r, r + lip, lip, Vector(0, 0, SPOOL_DRUM_TOP))).union(wp(Solid.makeCylinder(r + lip, top - SPOOL_DRUM_TOP - lip, Vector(0, 0, SPOOL_DRUM_TOP + lip))))
    s = fl_b.union(drum).union(fl_t)
    s = s.cut(horn_slot(HORN_EXTRA))                                                # the arms in the slot carry the torque
    try:                                                 # Nov 30: the pocket prints on the bed, where elephant foot narrows its mouth
        s = s.edges(cq.selectors.BoxSelector((-r, -r, -0.05), (r, r, 0.05))).chamfer(SPOOL_MOUTH_CHAMFER)
    except Exception:                                    # thumb spool: the horn tips break through the rim
        pass
    s = s.cut(wp(Solid.makeCylinder(1.2, 20, Vector(0, 0, -1))))                     # horn screw
    s = s.cut(wp(Solid.makeCylinder(2.3, 20, Vector(0, 0, HORN_DEPTH + 1.5))))       # counterbore: 1.5 mm web, so the stock horn screw still reaches the shaft
    hx = r + KNOT_HOLE_R - 0.3                           # knot hole at +x: its inner edge 0.3 mm inside the drum, so the line leaves flush with the drum
    s = s.cut(wp(Solid.makeCylinder(KNOT_HOLE_R, top - SPOOL_DRUM_TOP + 1.5, Vector(hx, 0, SPOOL_DRUM_TOP - 0.5))))
    s = s.cut(wp(Solid.makeCone(KNOT_HOLE_R + 0.3, KNOT_HOLE_R, 0.3, Vector(hx, 0, SPOOL_DRUM_TOP - 0.01), Vector(0, 0, 1))))   # lead-in where the line bends up
    return s


# ----------------------------------------------------------------------------- build
QTY = {"palm": 1, "back_plate": 1, "finger_base": 5, **{f"{f}_{k}": 1 for f in ("index", "mid", "ring", "little") for k in ("proximal", "middle", "distal")},
       "thumb_carrier": 1, "thumb_proximal": 1, "thumb_distal": 1,
       "forearm_tray": 1, "tendon_comb": 1, "spool_32": 4, "spool_26": 1, "horn_fit": 1, "wheel": 16, "wheel_jig": 1, "table_stand": 1}


def build(params_path=os.path.join(HERE, "hand_params.json")):
    p = json.load(open(params_path))
    G = hand_geometry(p)
    parts = {}
    palm, x_front, screws = palm_part(G)
    parts["palm"] = palm
    parts["back_plate"] = back_plate(G, x_front, screws)
    parts["finger_base"] = FG.base()
    for pre, f in zip(HC.FINGER_PRE, G["fingers"]):      # every finger has its own lengths (scaled from Krish's hand)
        for k, v in FG.build(f["L"]).items():
            if k != "base":
                parts[f"{pre}_{k}"] = v
    parts["thumb_carrier"] = thumb_carrier(G)
    parts["thumb_proximal"] = FG.thumb_proximal(G["thumb"]["L"][0])
    parts["thumb_distal"] = FG.distal(G["thumb"]["L"][1])
    parts["forearm_tray"] = forearm_tray(G)
    parts["table_stand"] = table_stand()
    parts["tendon_comb"] = tendon_comb()
    parts["spool_32"] = spool(FINGER_SPOOL_R)          # file name kept; the drum is 28 mm now
    parts["spool_26"] = spool(THUMB_SPOOL_R)             # thumb: the horn tips break out of the r 14.8 rim by 1 mm, that's fine
    parts["horn_fit"] = horn_fit()
    parts["wheel"] = FG.wheel()
    parts["wheel_jig"] = FG.wheel_jig()[0]
    return p, G, parts, screws


def assembly(G, parts, curls=None, beta=0.0):
    q = dict(parts); q["s6_cover"] = parts["back_plate"]
    return HC.assembly(G, q, curls, beta)


# Nov 25: the human palm (shaped from Krish's hand photos) is the palm now; see palm_styles.py for the others.
import palm_styles as _PS
def _s6_guard_box(G):
    C = G["thumb"]["C"]; yc = s6_yc(C); f_lo, f_hi = s6_face_range()
    return (S6C_HUB_FACE - 2, f_hi + S6_SLIDE + S6M_LEN + 2.3, yc - S6M_W / 2 - 2.2, yc + S6M_W / 2 + 2.2)
_PS.use("human")


if __name__ == "__main__":
    p, G, parts, screws = build()
    od = os.path.join(HERE, "parts_v1"); os.makedirs(od, exist_ok=True)
    for name, s in parts.items():
        if RIGHT_HAND and name in MIRROR_PARTS:
            s = s.mirror("XZ")                       # y -> -y
        cq.exporters.export(s, os.path.join(od, f"{name}.stl"), tolerance=0.03, angularTolerance=0.15)
        v = s.val()
        print(f"{name:16s} x{QTY[name]:<2d} {v.Volume() / 1000:6.1f} cm3  valid={v.isValid()}  solids={len(s.solids().vals())}")
    print("plate screws at", [(round(x, 1), round(y, 1)) for x, y in screws])
