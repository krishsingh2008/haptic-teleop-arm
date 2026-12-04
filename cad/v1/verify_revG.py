import math
"""Checks for the rev G finger, little finger and thumb digits. Run: python verify_revG.py"""
import json, math
import cadquery as cq
from cadquery import Solid, Vector
import finger_revG as G, finger_revF as F, finger_revC as C, hand_cad as HC

HG = HC.hand_geometry(json.load(open("hand_params.json")))
FL = {n: f["L"] for n, f in zip(("index", "middle", "ring", "little"), HG["fingers"])}
TH = HG["thumb"]["L"]
WH = G.wheel()
fails = 0
def ok(c, m):
    global fails
    fails += not c
    print(("PASS " if c else "FAIL ") + m)
def solid_at(s, p, r=0.12): return s.intersect(Solid.makeSphere(r, Vector(*p))).Volume() > 1e-6
def overlap(a, b): return a.intersect(b).Volume()

# digits: list of (segment name, part, length to next pin, wheels [(x, side)], anchors [(x, side)])
def digit(kind):
    if kind == "thumb":
        L = TH
        return [("base", G.base(), 0.0, [], G.BASE_ANCHORS),
                ("proximal", G.thumb_proximal(L[0]), L[0], [(G.BASE_WHEEL_X, 1)], G.thumb_anchors(L[0])),
                ("distal", G.distal(L[1]), L[1], [(G.TIP_WHEEL_X, 1)], [])]
    L = FL[kind]
    return [("base", G.base(), 0.0, [], G.BASE_ANCHORS),
            ("proximal", G.proximal(L[0]), L[0], [(G.BASE_WHEEL_X, 1), (L[0] - G.MID_WHEEL_BACK, -1)], []),
            ("middle", G.middle(L[1]), L[1], [], G.middle_anchors(L[1])),
            ("distal", G.distal(L[2]), L[2], [(G.TIP_WHEEL_X, 1)], [])]

def wheel_at(x, side, turns):
    return WH.rotate((0, 0, 0), (0, 1, 0), -360 * turns).translate((x, F.START - 0.4 * turns, side * F.WHEEL_OFF)).val()

for kind in ("index", "middle", "ring", "little", "thumb"):
    segs = digit(kind)
    print(f"--- {kind}: " + " / ".join(f"{n} {L:.1f}" for n, _, L, _, _ in segs[1:]))
    P = {n: p.val() for n, p, *_ in segs}
    ok(all(s.isValid() and len(cq.Workplane().add(s).solids().vals()) == 1 for s in P.values()), f"{kind}: every segment is one valid solid")
    X0, x = {}, 0.0                                     # x of each segment's rear pin along the straight finger
    for n, _, L, _, _ in segs:
        X0[n] = x; x += L

    # anchors: cross pin (1.75 filament) free from the side face across the groove, tight blind hole in the far wall,
    # pocket under the pin for the strands, recess so the pin end sits below the side face
    for n, _, L, _, anchors in segs:
        for xa, s, ext in anchors:
            zs = [s * (C.W / 2 - 0.3 - 0.5 * k) for k in range(int((C.W / 2 + G.POCKET_HW) / 0.5))]          # side face -> far pocket wall
            ok(not any(solid_at(P[n], (xa, G.ANCHOR_Y, z), C.PIN_TIGHT / 2 + 0.03) for z in zs), f"{n} anchor x {xa:.1f}: {G.PIN_FREE:.2f} mm pin hole open from the side face across the groove")
            zfar = [-s * (G.POCKET_HW + 0.3 + 0.5 * k) for k in range(int((C.W / 2 - G.POCKET_HW - 0.3) / 0.5) + 1)]
            ok(not any(solid_at(P[n], (xa, G.ANCHOR_Y, z), C.PIN_TIGHT / 2 - 0.1) for z in zfar)
               and all(solid_at(P[n], (xa, G.ANCHOR_Y + C.PIN_TIGHT / 2 + 0.1, z), 0.05) for z in zfar[1:-2]),
               f"{n} anchor x {xa:.1f}: {C.PIN_TIGHT:.1f} mm tight hole right through the far wall to the other face")
            yu = G.ANCHOR_Y - G.PIN_FREE / 2 - G.UNDER / 2
            ok(all(not solid_at(P[n], (xa + dx, yu, dz), 0.3) for dx in (-2.2, 0, 2.2) for dz in (-0.7, 0, 0.7)), f"{n} anchor x {xa:.1f}: {G.UNDER:.1f} mm pocket under the pin for the strands")
            xs = [-2.2 - ext[0] + 0.5, 2.2 + ext[1] - 0.5]
            ok(all(not solid_at(P[n], (xa + dx, yu, 0), 0.3) for dx in xs), f"{n} anchor x {xa:.1f}: pocket runs {ext[0]:.1f} / {ext[1]:.1f} mm further behind / ahead for a pencil tip")
            ring = [(1.35 * math.cos(t), 1.35 * math.sin(t)) for t in [k * math.pi / 4 for k in range(8)]]
            ok(not any(solid_at(P[n], (xa + dx, G.ANCHOR_Y + dy, s * (C.W / 2 - d)), 0.15) for d in (0.3, 1.5, 2.8) for dx, dy in ring),
               f"{n} anchor x {xa:.1f}: recess {2 * G.CBORE_R:.1f} mm wide, {G.CBORE_D:.0f} mm deep: pin end below the side face")
            ok(C.R - (G.ANCHOR_Y + G.CBORE_R) >= 0.8 and solid_at(P[n], (xa, C.R - 0.4, s * (C.W / 2 - 1.5)), 0.25), f"{n} anchor x {xa:.1f}: {C.R - G.ANCHOR_Y - G.CBORE_R:.1f} mm of plastic over the recess")
    # each knuckle cord: open from its anchor to its wheel (straight finger), at groove height
    if kind == "thumb":
        cords = [("base", G.BASE_ANCHOR_X, "proximal", G.BASE_WHEEL_X, 1), ("proximal", TH[0] - G.TIP_ANCHOR_BACK, "distal", G.TIP_WHEEL_X, 1)]
    else:
        L = FL[kind]
        cords = [("base", G.BASE_ANCHOR_X, "proximal", G.BASE_WHEEL_X, 1), ("middle", G.MID_ANCHOR_X, "proximal", L[0] - G.MID_WHEEL_BACK, -1),
                 ("middle", L[1] - G.TIP_ANCHOR_BACK, "distal", G.TIP_WHEEL_X, 1)]
    for pa, xa, pw, xw, sw in cords:
        a, b = sorted((X0[pa] + xa, X0[pw] + xw))
        blocked = [(nn, round(xx, 1)) for k in range(int((b - a) / 0.5) + 1) for xx in [a + 0.5 * k] for nn in P
                   if solid_at(P[nn], (xx - X0[nn], C.EL_FLOOR + 0.55, 0), 0.4)]
        free = b - a
        ok(not blocked, f"cord {pa}@{xa:.1f} -> {pw} wheel@{xw:.1f}: groove open, free length {free:.1f} mm" + (f" (blocked {blocked[:3]})" if blocked else ""))
        anchor_dir = (X0[pa] + xa) - (X0[pw] + xw)
        th_contact = 0.0 if sw < 0 else math.pi
        ok(-(F.HUB_R * math.cos(th_contact)) * anchor_dir < 0, f"cord to {pw} wheel@{xw:.1f}: clockwise winds it on")


    # team-review fixes: cord wraps the round boss through a full fist, line exits are rounded, FSR wire path is open
    for n, _, L, _, _ in segs[1:]:
        arm = {"proximal": C.ARM[0], "middle": C.ARM[1], "distal": C.ARM[2]}[n] if kind != "thumb" else {"proximal": C.ARM[0], "distal": C.ARM[2]}[n]
        rr = C.DORSAL_FLOOR + 0.5
        bad = [d for d in range(90, 191, 10) if solid_at(P[n], (rr * math.cos(math.radians(d)), rr * math.sin(math.radians(d)), 0), 0.4)]
        ok(not bad, f"{n}: elastic wraps the r {C.DORSAL_FLOOR} boss from 90 to 190 deg with no corner" + (f" (solid at {bad})" if bad else ""))
        front = {"proximal": C.ARM[1] if kind != "thumb" else C.ARM[2], "middle": C.ARM[2], "distal": arm}[n]
        yc = C.line_y((0.0, -arm), (L, -front), C.GAP + 1) - (0.7 if n == "distal" else 1.0)
        ok(not solid_at(P[n], (C.GAP + 1 + 0.2 * G.LIP_R, yc - 0.2 * G.LIP_R, 0), 0.08), f"{n}: rear line exit rounded r {G.LIP_R}")
        ok(not any(solid_at(P[n], (x, 0, -C.W / 2 + 0.5), 0.3) for x in [C.GAP + 0.5 + k for k in range(int((min(L, G.FSR_X + 30 if n != "distal" else G.FSR_X) - C.GAP - 1)))]),
           f"{n}: FSR wire groove open along the -Z side at pin height")
    for n, _, L, _, _ in segs:
        if n == "distal": continue
        xp = L if n != "base" else 0.0
        ok(all(not solid_at(P[n], (xp + 5 * math.cos(math.radians(-d)), 5 * math.sin(math.radians(-d)), -C.W / 2 + 0.5), 0.3) for d in (5, 45, 85, 96)),
           f"{n}: wire sector recess on the -Z cheek open 0..-100 deg")
    D = P["distal"]
    ok(not solid_at(D, (G.FSR_X, -C.R + 0.2, -C.W / 2 + 0.3), 0.15) and not solid_at(D, (G.FSR_X, -2, -C.W / 2 + 0.6), 0.3),
       "distal: FSR tail path open over the palm edge and up to the tab recess")

    # wheels: free through the whole travel, side walls, clear of hinges
    for n, _, L, wheels, _ in segs:
        for xw, sw in wheels:
            worst = max(overlap(P[n], wheel_at(xw, sw, t)) for t in [F.TRAVEL / 0.4 * f for f in (0, 0.18, 0.4, 0.61, 0.83, 1.0)])
            ok(worst < 0.02, f"{n} wheel x {xw:.1f}: turns freely over its {F.TRAVEL / 0.4:.0f}-turn travel (worst {worst:.3f} mm3)")
            ok(C.W / 2 - (F.WHEEL_OFF + F.POCKET_R) >= 1.4, f"{n} wheel x {xw:.1f}: side wall {C.W / 2 - (F.WHEEL_OFF + F.POCKET_R):.1f} mm")
            ok(xw - F.POCKET_R - (C.GAP + 0.5) >= 0.4, f"{n} wheel x {xw:.1f}: pocket clear of the rear hinge ({xw - F.POCKET_R - C.GAP - 0.5:.1f} mm)")
            ok(all(not solid_at(P[n], (xw, y, sw * F.WHEEL_OFF), 0.35) for y in [F.FLOOR - 0.3 - 0.5 * k for k in range(int((F.FLOOR - F.PILOT_BOTTOM - 0.6) / 0.5))]),
               f"{n} wheel x {xw:.1f}: screw pilot open {F.FLOOR - F.PILOT_BOTTOM:.1f} mm deep with a lead-in")
        for xa, sa, *_ in segs[[k for k, s in enumerate(segs) if s[0] == n][0]][4]:
            for xw, sw in wheels:
                ok(abs(xa - xw) - G.CBORE_R - F.POCKET_R >= 0.8 or sa != sw, f"{n}: anchor x {xa:.1f} clear of wheel x {xw:.1f}")

    # whole digit through the curl, wheels (at 1 turn) riding on their segments
    def posed(curl):
        out = {"base": P["base"]}; loc = cq.Location()
        prev_L = 0.0
        for (n, _, L, wheels, _), a in zip(segs[1:], curl):
            loc = loc * cq.Location(Vector(prev_L, 0, 0)) * cq.Location(Vector(), Vector(0, 0, 1), -a)
            out[n] = P[n].moved(loc)
            for k, (xw, sw) in enumerate(wheels):
                out[f"{n}|wheel{k}"] = wheel_at(xw, sw, 1.0).moved(loc)
            prev_L = L
        return out
    curls = [(0, 0, 0), (30, 30, 20), (60, 60, 50), (90, 95, 80)] if kind != "thumb" else [(0, 0), (30, 30), (60, 50), (80, 70)]
    for curl in curls:
        q = posed(curl); ns = list(q)
        worst = max((q[a].intersect(q[b]).Volume(), a, b) for i, a in enumerate(ns) for b in ns[i + 1:]
                    if a.split("|")[0] != b.split("|")[0])
        ok(worst[0] < 0.5, f"{kind} curl {curl}: nothing collides (max {worst[0]:.2f} mm3 {worst[1]}/{worst[2]})")

# shared hardware facts
ok(G.PILOT_R * 2 == 1.8 and F.PILOT_R * 2 == 1.8 and G.WHEEL_PILOT_R * 2 == 1.8, "one pilot size everywhere, wheels too: 1.8 mm")
tip0 = F.START + F.H_TOP + G.HEAD_GAP + G.HEAD_H - F.SCREW_L    # head stops HEAD_GAP above the wheel (jig table stop)
bite0 = F.FLOOR - tip0
ok(bite0 >= 2.5, f"M2 x {F.SCREW_L:.0f} bites {bite0:.1f} mm into the finger at the start of travel, {bite0 + F.TRAVEL:.1f} at the end")
ok(tip0 - F.TRAVEL > F.PILOT_BOTTOM + 0.3, f"screw tip never reaches the pilot bottom ({tip0 - F.TRAVEL - F.PILOT_BOTTOM:.1f} mm spare)")
ok(G.HOLE_AT + G.HOLE_R <= F.FLANGE_R - 0.79, f"knot hole closed all round: {F.FLANGE_R - G.HOLE_AT - G.HOLE_R:.2f} mm wall to the rim on the first layer, no slot")
ok(G.HOLE_AT - G.HOLE_R >= 1.9, "knot hole clear of the screw head (r 1.9)")
web = G.HOLE_AT - G.HOLE_R - (G.WHEEL_PILOT_R + G.PILOT_LEAD)
ok(web >= 0.75, f"{web:.2f} mm (2 lines) between the pilot lead-in and the knot hole on the first layer, {G.HOLE_AT - G.HOLE_R - 1.0:.2f} mm to the thread below it")
J, jh = G.wheel_jig(); Jv = J.val(); jb = Jv.BoundingBox()
seat = WH.translate((0, jh - F.H_TOP, 0)).val()
ok(abs(jb.ymin) < 1e-6 and abs(jb.ymax - jh) < 1e-6 and Jv.intersect(seat).Volume() < 0.05, f"jig {jh:.1f} mm tall, wheel seats in it")
ok(abs((jh + G.HEAD_GAP + G.HEAD_H - F.SCREW_L)) < 1e-6, f"M2 x {F.SCREW_L:.0f} bottoms on the table with the head {G.HEAD_GAP} mm above the wheel")
WT = G.wheel_thick(); wt = WT.val(); JT, jth = G.wheel_jig_thick()
ok(wt.isValid() and len(WT.solids().vals()) == 1 and abs(wt.BoundingBox().ymax - (F.H_FLANGE + G.LIP_TEST)) < 1e-6, f"thick-lip test wheel: one solid, {G.LIP_TEST} mm lip")
ok(JT.val().intersect(WT.translate((0, jth - F.H_FLANGE - G.LIP_TEST, 0)).val()).Volume() < 0.05 and abs(jth - jh) < 1e-6, "thick-lip wheel seats in its own jig, same 8.6 mm screw stop")
JAB, _ = G.wheel_jig_ab(); jab = JAB.val()
ok(jab.isValid() and len(JAB.solids().vals()) == 1 and jab.intersect(seat).Volume() < 0.05
   and jab.intersect(WT.translate((0, jth - F.H_FLANGE - G.LIP_TEST, 20)).val()).Volume() < 0.05, "A/B test jig: one block, both wheels seat flush in their own seat")
bt = bite0 - (G.LIP_TEST - G.LIP_T)
ok(bt >= 1.8, f"thick-lip wheel: screw bites {bt:.1f} mm into the finger at the start of travel (standard {bite0:.1f})")
lipring = math.pi * (F.HUB_R ** 2 - G.WHEEL_PILOT_R ** 2)
ok(F.H_TOP - F.H_FLANGE >= 1.39 and lipring > 7.0, f"lip {F.H_TOP - F.H_FLANGE:.1f} mm thick, joined to the hub over {lipring:.1f} mm2 (old: 0.8 mm on a 0.6 mm ring)")
wv = WH.val()
ok(wv.isValid() and len(WH.solids().vals()) == 1, "wheel is one valid solid")
turns_in = bite0 / 0.4
ok(turns_in * F.PER_TURN > 30, f"(why the cord goes on after: driving a wheel to its start takes {turns_in:.0f} turns = {turns_in * F.PER_TURN:.0f} mm of cord)")
cl = {k: G.cord_lengths(L) for k, L in FL.items()}
ok(len({str(v) for v in cl.values()}) == 1, f"all four fingers have identical cord lengths {cl['index']}")
print("per turn %.1f mm, per quarter %.1f mm" % (F.PER_TURN, F.PER_TURN / 4))
print("ALL PASS" if not fails else f"{fails} FAILED")
