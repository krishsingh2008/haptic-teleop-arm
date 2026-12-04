"""
Haptic Teleop Hand - tendon-driven robot finger, rev F
Run:  python finger_revF.py      (writes revF_*.stl / .step next to this file)

What changed from rev E (and why):
  * No ratchet. Each knuckle's wheel is fixed to its screw (the screw self-taps into the wheel's tight centre
    hole, head seated in its countersink, plus a drop of superglue). Turn the screw clockwise with a screwdriver
    and the wheel winds the cord on: one turn = 14.5 mm of cord, a quarter turn = 3.6 mm.
  * The screw's thread in the finger holds the setting: an M2 thread has a ~4 deg lead angle, far below PLA-on-steel
    friction (~17 deg), so cord tension can't unscrew it.
  * Turning the screw also moves it 0.4 mm deeper per turn, so the wheel has 0.8 mm (2 turns, 29 mm of cord) of
    travel. The hub is tall enough that the cord stays on it over that range.
  * Knot hole in the wheel's top flange: 1.6 mm, with a 0.8 mm outer wall so it prints enclosed and bigger side tie-off holes (2.0 mm).
  * The distal fishing-line channel is 1.4 mm (was 2.0) so the tip screw has plastic between it and the line.
  * From the printed gauges: hinge pin spins in a 2.05 mm hole (was 2.15), screw pilots in the finger are 1.8 mm (was 1.6).
  * Unchanged from rev E: print BACK FACE UP, hinge fits, tendon moment arms, side-hole knots, M2 x 10 flat heads.

Axes (every part): X along the finger, Y back(+)/palm(-), Z across. Pins run along Z.
Wheel angle th is about +Y (from +Z toward +X). Clockwise seen from the back (-th) = screwing in = winding on.
"""
import math, os
import cadquery as cq
from cadquery import Solid, Vector
from finger_revC import (PIN_TIGHT, W, R, GAP, ARM, FLEX_D, TIP_KNOT_R, TIP_KNOT_DEPTH,
                         PROXIMAL_L, MIDDLE_L, DISTAL_L, BASE_L, FSR_D, FSR_X,
                         wp, box, cyl_z, cyl_y, cyl_line, line_y, mouth, tongue, clevis)
from finger_revD import groove
import finger_revC as _C
_C.PIN_FREE = 2.05                          # gauge test: 1.75 filament spins freely in 2.05 (was 2.15); tongue() reads this

M3 = 1.6                                    # base mount pilots for M2 x 16 from the stand (name kept for hand_cad.py)

# winch wheel (wheel frame: axis = Y, h = height above the wheel's bottom face)
HUB_R, FLANGE_R, LOWER_R = 1.8, 4.2, 3.0
H_LOWER = 0.4                               # lower rim; above it a 45 deg cone up to the hub (prints without support)
H_HUB = H_LOWER + (LOWER_R - HUB_R)
TRAVEL = 0.8                                # 2 turns of the screw
H_FLANGE = H_HUB + 1.0 + TRAVEL + 0.2       # cord (1 mm) stays on the hub over the whole travel
H_TOP = H_FLANGE + 0.8
WHEEL_PILOT_R = 0.8                         # screw self-taps into the wheel: that's what locks them together
CORD_HOLE_R, CORD_HOLE_AT = 0.8, 2.6      # 0.8 mm outer wall, 2 nozzle lines (a 0.3 mm wall printed as an open slot); knot sits on top, partly over the screw head
POCKET_R = FLANGE_R + 0.3
WHEEL_OFF = HUB_R + 0.5                     # cord leaves the hub tangentially into the centre-line groove
TOP = R - 0.1                               # wheel top / screw head at the start of travel
START = TOP - H_TOP                         # wheel bottom at the start of travel
FLOOR = START - TRAVEL - 0.3                # pocket floor, 0.3 under the wheel at the end of travel
CORD_Y = START + H_HUB + 0.6                # cord centre (fixed); the hub slides down past it
SCREW_L = 10.0
PILOT_R, PILOT_BOTTOM = 0.9, TOP - TRAVEL - SCREW_L - 0.3      # gauge test: 1.8 mm pilot grips best
PER_TURN = 2 * math.pi * (HUB_R + 0.5)
TIP_FLEX_D = 1.4                            # narrower fishing-line channel in the distal, clear of the tip screw

# anchors: cord goes out a side hole, stopper knot in a counterbore on the side face
ANCHOR_Y, ANCHOR_R, CBORE_R, CBORE_D = 5.0, 1.0, 1.5, 1.2

# layout. side: which side of the centre line the wheel sits (+1 = +Z). Chosen so clockwise winds on:
# anchor behind the wheel (-X) -> wheel on +Z; anchor ahead (+X) -> wheel on -Z.
WHEELS = {  # knuckle: (part, x, side)
    "base knuckle": ("proximal", 15.3, +1),
    "middle knuckle": ("proximal", 29.3, -1),
    "tip knuckle": ("distal", 14.95, +1),
}
ANCHORS = {  # knuckle: (part, x, side the knot comes out)
    "base knuckle": ("base", -17.0, +1),
    "middle knuckle": ("middle", 12.0, +1),
    "tip knuckle": ("middle", 18.0, -1),
}


def ycyl(r, h0, h1, x=0.0, z=0.0):
    return cyl_y(r, x, z, h0, h1)


def wheel():
    """The winch wheel in its own frame (axis on Y, bottom face at y = 0). Print it top-face down."""
    w = ycyl(LOWER_R, 0, H_LOWER)
    w = w.union(wp(Solid.makeCone(LOWER_R, HUB_R, H_HUB - H_LOWER, Vector(0, H_LOWER - 0.001, 0), Vector(0, 1, 0))))
    w = w.union(ycyl(HUB_R, H_HUB - 0.01, H_FLANGE + 0.01)).union(ycyl(FLANGE_R, H_FLANGE, H_TOP))
    w = w.cut(ycyl(WHEEL_PILOT_R, -1, H_TOP + 1))
    w = w.cut(wp(Solid.makeCone(WHEEL_PILOT_R, 2.0, 2.0 - WHEEL_PILOT_R, Vector(0, H_TOP - (2.0 - WHEEL_PILOT_R), 0), Vector(0, 1, 0))))   # 90 deg countersink
    w = w.cut(wp(Solid.makeCylinder(2.0, 1, Vector(0, H_TOP - 0.001, 0), Vector(0, 1, 0))))
    w = w.cut(ycyl(CORD_HOLE_R, H_FLANGE - 0.5, H_TOP + 1, 0.0, CORD_HOLE_AT))                                 # knot hole at th = 0
    for sx in (-1, 1):                                                         # two notches in the top lip: the jig's tabs hold the wheel still
        x0, x1 = sorted((sx * (FLANGE_R - NOTCH_D), sx * (FLANGE_R + 1)))
        w = w.cut(box(x0, x1, H_FLANGE - 0.01, H_TOP + 1, -NOTCH_W / 2, NOTCH_W / 2))
    return w


NOTCH_W, NOTCH_D = 2.0, 0.8                 # notch in the top lip, 90 deg either side of the knot hole
JIG_R, JIG_CLR = FLANGE_R + 0.3, 0.2        # jig recess for the lip; tabs leave 0.2 mm all round in the notches


def wheel_jig():
    """Block that holds a wheel still while you drive its screw in. Wheel drops in top up, lip on a ledge;
    two tabs sit in the lip's notches; the screw tip comes out through the bottom. Prints as is, flat side down."""
    H = SCREW_L + 1.5                             # jig top = wheel top; the screw tip stops 1.5 mm above the table
    j = box(-12, 12, 0, H, -12, 12)
    top = H
    j = j.cut(ycyl(JIG_R, top - (H_TOP - H_FLANGE), top + 1))                         # lip recess, lip rests on the ledge
    j = j.cut(ycyl(LOWER_R + 0.5, top - H_TOP - 0.6, top))                            # hub and cone hang below, touching nothing
    j = j.cut(ycyl(1.6, -1, top))                                                     # screw tip goes out the bottom
    for sx in (-1, 1):                                                                # tabs into the notches
        x0, x1 = sorted((sx * (FLANGE_R - NOTCH_D + JIG_CLR), sx * (JIG_R + 0.5)))
        j = j.union(box(x0, x1, top - (H_TOP - H_FLANGE), top, -NOTCH_W / 2 + JIG_CLR, NOTCH_W / 2 - JIG_CLR))
    j = j.cut(ycyl(LOWER_R + 0.5, top - H_TOP - 0.6, top - (H_TOP - H_FLANGE)))       # keep tabs out of the hub space
    return j, top


def pocket(part, xc, side):
    zc = side * WHEEL_OFF
    part = part.cut(ycyl(POCKET_R, FLOOR, R + 1, xc, zc))
    return part.cut(ycyl(PILOT_R, PILOT_BOTTOM, FLOOR + 0.01, xc, zc))


def anchor(part, x, side):
    z0, z1 = (0.0, W / 2 + 1) if side > 0 else (-W / 2 - 1, 0.0)
    part = part.cut(wp(Solid.makeCylinder(ANCHOR_R, z1 - z0, Vector(x, ANCHOR_Y, z0), Vector(0, 0, 1))))
    zc0 = W / 2 - CBORE_D if side > 0 else -W / 2 - 1
    return part.cut(wp(Solid.makeCylinder(CBORE_R, CBORE_D + 1, Vector(x, ANCHOR_Y, zc0), Vector(0, 0, 1))))


def features(part, name):
    for k, (p, x, s) in WHEELS.items():
        if p == name:
            part = pocket(part, x, s)
    for k, (p, x, s) in ANCHORS.items():
        if p == name:
            part = anchor(part, x, s)
    return part


def base():
    solid, slot = clevis(0)
    part = box(-BASE_L, 0, -R, R).union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, 0, 0, W + 2))
    p0, p1 = (-BASE_L - 1, -ARM[0]), (GAP + 2, -ARM[0])
    part = part.cut(cyl_line(FLEX_D, p0, p1))
    part = mouth(mouth(part, -R - 0.6, -ARM[0], +1), -BASE_L, -ARM[0], -1)
    part = groove(part, ANCHORS["base knuckle"][1] - 1.5, GAP + 2)
    for z in (-5.0, 5.0):
        part = part.cut(cyl_y(M3 / 2, -BASE_L / 2 - 2, z, -R - 1, R + 1))
    return features(part, "base")


def phalanx(L, arm_rear, arm_front, name):
    part = tongue(arm_rear).union(box(GAP, L - R - 1, -R, R))
    solid, slot = clevis(L)
    part = part.union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, L, 0, W + 2))
    p0, p1 = (0.0, -arm_rear), (L, -arm_front)
    a, b = (-R - 2, line_y(p0, p1, -R - 2)), (L + GAP + 2, line_y(p0, p1, L + GAP + 2))
    part = part.cut(cyl_line(FLEX_D, a, b))
    part = mouth(part, GAP, line_y(p0, p1, GAP), -1)
    part = mouth(part, L - R - 0.6, line_y(p0, p1, L - R - 0.6), +1)
    part = groove(part, GAP - 1, L + GAP + 2)
    return features(part, name)


def distal(L, arm):
    body = box(GAP, L, -R, R)
    body = body.edges(cq.selectors.BoxSelector((L - 0.1, -R - 1, -W), (L + 0.1, R + 1, W))).fillet(4.0)
    part = tongue(arm).union(body)
    part = part.cut(cyl_line(FLEX_D, (-R - 2, -arm), (GAP + 0.5, -arm)))               # full size through the hinge
    part = part.cut(cyl_line(TIP_FLEX_D, (GAP, -arm), (L + 1, -arm)))                 # narrower past the tip screw
    part = mouth(part, GAP, -arm, -1)
    part = part.cut(wp(Solid.makeCylinder(TIP_KNOT_R, TIP_KNOT_DEPTH + 1, Vector(L - TIP_KNOT_DEPTH, -arm, 0), Vector(1, 0, 0))))
    part = groove(part, GAP - 1, WHEELS["tip knuckle"][1])
    part = features(part, "distal")
    return part.cut(cyl_y(FSR_D / 2, FSR_X, 0, -R - 1, -R + 0.6))


def build(L=(PROXIMAL_L, MIDDLE_L, DISTAL_L)):
    L0, L1, L2 = L
    return {"base": base(), "proximal": phalanx(L0, ARM[0], ARM[1], "proximal"),
            "middle": phalanx(L1, ARM[1], ARM[2], "middle"), "distal": distal(L2, ARM[2])}


def placed_wheel(knuckle, w=None, turns=0.0):
    """Wheel in a part's frame after `turns` clockwise turns of its screw from the start of travel."""
    _, x, side = WHEELS[knuckle]
    w = w if w is not None else wheel()
    return w.rotate((0, 0, 0), (0, 1, 0), -360 * turns).translate((x, START - 0.4 * turns, side * WHEEL_OFF))


def cord_lengths(L=(PROXIMAL_L, MIDDLE_L, DISTAL_L)):
    """Free cord (mm, finger straight) from each knuckle's anchor to where it meets its wheel's hub."""
    L0, L1, L2 = L
    X0 = {"base": 0.0, "proximal": 0.0, "middle": L0, "distal": L0 + L1}
    return {k: round(abs((X0[WHEELS[k][0]] + WHEELS[k][1]) - (X0[ANCHORS[k][0]] + ANCHORS[k][1])), 1) for k in WHEELS}


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    parts = build()
    parts["wheel"] = wheel()
    for name, p in parts.items():
        v = p.val()
        print(name, "valid", v.isValid(), "solids", len(p.solids().vals()), "vol %.2f cm3" % (v.Volume() / 1000))
        cq.exporters.export(p, os.path.join(here, f"revF_{name}.stl"), tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(p, os.path.join(here, f"revF_{name}.step"))
