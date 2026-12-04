"""
Haptic Teleop Hand - tendon-driven robot finger, rev D
Run:  python finger_revD.py      (writes revD_*.stl / .step next to this file)

What changed from rev C (and why), from the first rev C build:
  * Elastic = ONE continuous 1 mm cord laid in a straight open groove down the whole back of the finger,
    held by 4 pinch clamps (base, long segment, middle segment, tip). Each clamp is an M2 x 6 flat-head screw
    with a printed washer that squeezes the cord flat against the pocket floor. No knots, no wrapping.
    Rev C wound the cord onto a screw, but the screw just spun inside the wraps, so turning it did nothing.
  * Tension is set by pulling the cord through a loosened clamp, then tightening the clamp. Each knuckle's
    stretch is a length you can see and measure (mark the cord, pull N mm, clamp), instead of screw turns.
  * The groove is straight and on the centreline the whole way (rev C jogged sideways into offset pockets,
    which lifted the cord out of the groove). It runs out of the back of the base and the front of the tip,
    so both cord tails can be pulled.
  * Screw pilot holes start with two 0.2 mm "sacrificial bridge" steps, so the slicer can't skin them over
    where the pocket floor is bridged (rev C's middle pilot came out sealed).
  * Unchanged from rev C: hinge fits, tendon moment arms (5.5 / 4.5 / 3.5 mm), and the fishing line going
    straight out of the fingertip into the knot pocket.

Axes (every part): X along the finger, Y back(+)/palm(-), Z across. Pins run along Z.
Print every part back face DOWN, no supports. Also print 4 washers (washer() below).
"""
import os
import cadquery as cq
from cadquery import Solid, Vector
from finger_revC import (PIN_TIGHT, PIN_FREE, W, D, R, GAP, ARM, FLEX_D, EL_W, EL_FLOOR, TIP_KNOT_R, TIP_KNOT_DEPTH,
                         PROXIMAL_L, MIDDLE_L, DISTAL_L, BASE_L, FSR_D, FSR_X,
                         wp, box, cyl_z, cyl_y, cyl_line, line_y, mouth, tongue, clevis)

M3 = 1.6                          # base mount pilots: M2 x 16 from the stand (name kept for hand_cad.py)
CLAMP_Z = 1.8                     # screw sits beside the cord: shank edge 0.8 mm off centre, cord edge 0.5
CLAMP_R = 3.4                     # pocket for a 6.2 mm washer
CLAMP_PILOT_R = 0.8               # 1.6 mm pilot for an M2 self-tapper
CLAMP_PILOT_BOTTOM = -1.0         # M2 x 6 flat head on a 1 mm washer ends at y ~ -0.65
WASHER_OD, WASHER_ID, WASHER_T = 6.2, 2.3, 1.0
LAYER = 0.2
CLAMP_X = dict(base=-17.6, proximal=22.0, middle=15.0, distal=15.5)


def groove(part, x0, x1):
    """Straight open groove for the cord along the centreline of the back."""
    return part.cut(box(x0, x1, EL_FLOOR, R + 1, -EL_W / 2, EL_W / 2))


def clamp(part, x):
    """Pinch clamp: pocket floor flush with the groove floor, pilot beside the cord, sacrificial bridge steps."""
    z = CLAMP_Z
    part = part.cut(cyl_y(CLAMP_R, x, z, EL_FLOOR, R + 1))
    # printed back face down, the pocket floor is a bridge. A slot then a square, one layer each, let the
    # slicer bridge cleanly around the pilot instead of sealing it.
    part = part.cut(box(x - CLAMP_R, x + CLAMP_R, EL_FLOOR - LAYER, EL_FLOOR + 0.01, z - CLAMP_PILOT_R, z + CLAMP_PILOT_R))
    part = part.cut(box(x - CLAMP_PILOT_R, x + CLAMP_PILOT_R, EL_FLOOR - 2 * LAYER, EL_FLOOR - LAYER + 0.01, z - CLAMP_PILOT_R, z + CLAMP_PILOT_R))
    return part.cut(cyl_y(CLAMP_PILOT_R, x, z, CLAMP_PILOT_BOTTOM, EL_FLOOR - 2 * LAYER + 0.01))


def base():
    solid, slot = clevis(0)
    part = box(-BASE_L, 0, -R, R).union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, 0, 0, W + 2))
    p0, p1 = (-BASE_L - 1, -ARM[0]), (GAP + 2, -ARM[0])
    part = part.cut(cyl_line(FLEX_D, p0, p1))
    part = mouth(mouth(part, -R - 0.6, -ARM[0], +1), -BASE_L, -ARM[0], -1)
    part = groove(part, -BASE_L - 1, GAP + 2)                 # runs out of the back so the tail can be pulled
    part = clamp(part, CLAMP_X["base"])
    for z in (-5.0, 5.0):
        part = part.cut(cyl_y(M3 / 2, -BASE_L / 2 - 2, z, -R - 1, R + 1))
    return part


def phalanx(L, arm_rear, arm_front, clamp_x):
    part = tongue(arm_rear).union(box(GAP, L - R - 1, -R, R))
    solid, slot = clevis(L)
    part = part.union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, L, 0, W + 2))
    p0, p1 = (0.0, -arm_rear), (L, -arm_front)
    a, b = (-R - 2, line_y(p0, p1, -R - 2)), (L + GAP + 2, line_y(p0, p1, L + GAP + 2))
    part = part.cut(cyl_line(FLEX_D, a, b))
    part = mouth(part, GAP, line_y(p0, p1, GAP), -1)
    part = mouth(part, L - R - 0.6, line_y(p0, p1, L - R - 0.6), +1)
    part = groove(part, GAP - 1, L + GAP + 2)
    return clamp(part, clamp_x)


def distal(L, arm, clamp_x):
    body = box(GAP, L, -R, R)
    body = body.edges(cq.selectors.BoxSelector((L - 0.1, -R - 1, -W), (L + 0.1, R + 1, W))).fillet(4.0)
    part = tongue(arm).union(body)
    part = part.cut(cyl_line(FLEX_D, (-R - 2, -arm), (L + 1, -arm)))          # straight out of the tip (kept from rev C)
    part = mouth(part, GAP, -arm, -1)
    part = part.cut(wp(Solid.makeCylinder(TIP_KNOT_R, TIP_KNOT_DEPTH + 1, Vector(L - TIP_KNOT_DEPTH, -arm, 0), Vector(1, 0, 0))))
    part = groove(part, GAP - 1, L + 1)                        # runs out of the tip so the tail can be pulled
    part = clamp(part, clamp_x)
    return part.cut(cyl_y(FSR_D / 2, FSR_X, 0, -R - 1, -R + 0.6))


def washer():
    return wp(Solid.makeCylinder(WASHER_OD / 2, WASHER_T, Vector(0, 0, 0), Vector(0, 0, 1))).cut(
        wp(Solid.makeCylinder(WASHER_ID / 2, WASHER_T + 1, Vector(0, 0, -0.5), Vector(0, 0, 1))))


def build(L=(PROXIMAL_L, MIDDLE_L, DISTAL_L)):
    L0, L1, L2 = L
    return {
        "base": base(),
        "proximal": phalanx(L0, ARM[0], ARM[1], CLAMP_X["proximal"]),
        "middle": phalanx(L1, ARM[1], ARM[2], CLAMP_X["middle"]),
        "distal": distal(L2, ARM[2], CLAMP_X["distal"]),
    }


def cord_sections(L=(PROXIMAL_L, MIDDLE_L, DISTAL_L)):
    """Free cord length (mm, finger straight) between neighbouring clamps, i.e. the piece that stretches for each knuckle."""
    L0, L1, L2 = L
    return {"base knuckle": -CLAMP_X["base"] + CLAMP_X["proximal"],
            "middle knuckle": (L0 - CLAMP_X["proximal"]) + CLAMP_X["middle"],
            "tip knuckle": (L1 - CLAMP_X["middle"]) + CLAMP_X["distal"]}


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    for name, p in build().items():
        v = p.val()
        print(name, "valid", v.isValid(), "solids", len(p.solids().vals()), "vol %.2f cm3" % (v.Volume() / 1000))
        cq.exporters.export(p, os.path.join(here, f"revD_{name}.stl"), tolerance=0.02, angularTolerance=0.1)
        cq.exporters.export(p, os.path.join(here, f"revD_{name}.step"))
