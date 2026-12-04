"""
Haptic Teleop Hand - tendon-driven robot finger, rev G (the hand v1 finger)
Run:  python finger_revG.py      (writes revG_*.stl next to this file for a quick look)

Rev F's screw-wheel winches stay exactly as they are. What changes is how the cord's other end is held:
  * Side-hole anchors as in rev E/F (cord out a 2 mm side hole, stopper knot pulled into a recess), but the recess
    is 3 mm deep so the knot sits fully below the side face. The wheel has 29 mm of take-up, so where you tie the
    knot only has to be roughly right.
  * The wheel goes into the finger with NO cord on it (driving it to flush takes ~11 turns = 160 mm of cord); the
    cord then drops down one of the lip notches, and the pocket wall closes the notch around it.
  * Every M2 pilot gets a 0.5 mm lead-in funnel so the screw finds it; one pilot size everywhere (1.8 mm,
    the gauge result), including the base mount holes.
  * Wheel and anchor positions are placed relative to each segment's ends, so the same features land in the
    same place on the standard fingers, the little finger and the thumb. Every knuckle cord in the hand has
    the same free length (base 32.3, middle 22.7, tip 22.0 mm), so one tuning table covers all of them.
  * The thumb gets its own proximal: a rear wheel for the thumb knuckle and a front anchor for the tip cord.

Axes (every part): X along the finger, Y back(+)/palm(-), Z across. Pins run along Z.
Print BACK FACE UP (as rev E/F), no supports.
"""
import math, os
import cadquery as cq
from cadquery import Solid, Vector
import finger_revC as _C
_C.PIN_FREE = 2.05                       # gauge: 1.75 filament spins freely in 2.05; tongue() reads this
# team review: cord rides a 4.7 mm boss over each knuckle (was 3.5) and a 4.7 floor along the back (was 3.6), so it sits at
# y 5.2 everywhere (same height as the wheel hub and the anchor hole) and the return is 1.7x stiffer
_C.DORSAL_FLOOR = _C.EL_FLOOR = 4.7
import finger_revD as _D
_D.EL_FLOOR = 4.7
import finger_revF as FF
# Nov 24: 4 turns of travel (was 2) with M2 x 12 screws (were 10), so each wheel takes up ~58 mm instead of 29. The hub band
# grows with the travel so the cord stays on the hub; the wheel bottom still starts at FF.START (cord height unchanged), so the
# pockets go 0.8 deeper and the lip stands further proud at the start. The longer screw makes up for the taller wheel
# (thick-lip wheel engages ~2.3 mm at the start of travel, 3.9 at the end).
FF.TRAVEL, FF.SCREW_L = 1.6, 12.0
FF.H_FLANGE = FF.H_HUB + 1.0 + FF.TRAVEL + 0.2
FF.FLOOR = FF.START - FF.TRAVEL - 0.3
FF.PILOT_BOTTOM -= 0.5                   # standard-lip wheel's 12 mm screw reaches 0.5 deeper than the old 10 mm did; keep 0.8 spare
FF.WHEEL_OFF = 2.6                       # was 2.3: 1.0 mm (not 0.7) of plastic between the wheel screw and the tendon channel
from finger_revC import (PIN_TIGHT, W, R, D, GAP, ARM, FLEX_D, TIP_KNOT_R, TIP_KNOT_DEPTH, BASE_L, FSR_D, FSR_X,
                         TONGUE, STOP_CLR, SLOT_W, wp, box, cyl_z, cyl_y, line_y, mouth, tongue, clevis)
from finger_revC import cyl_line as _round_line


def cyl_line(d, p0, p1, z=0.0):
    """Fishing-line channel with a teardrop section (Nov 25): the round hole plus a 45 deg peak toward +Y, which is up as
    the segments print (back face up). A round 2 mm hole lying sideways sagged at the top and came out narrow and rough;
    a 45 deg roof prints without support. The line still runs on the round part."""
    c = _round_line(d, p0, p1, z)
    ux, uy = p1[0] - p0[0], p1[1] - p0[1]
    L = math.hypot(ux, uy); ux, uy = ux / L, uy / L
    pl = cq.Plane(origin=(p0[0], p0[1], z), xDir=(0, 0, 1), normal=(ux, uy, 0))
    up = 1.0 if pl.yDir.y >= 0 else -1.0                   # plane y axis pointed toward +Y (print up)
    r = d / 2
    k = r / math.sqrt(2)
    peak = cq.Workplane(pl).polyline([(0, 0), (k, up * k), (0, up * r * math.sqrt(2)), (-k, up * k)]).close().extrude(L)
    return c.union(peak)
from finger_revD import groove
from finger_revF import (wheel_jig, WHEEL_OFF, POCKET_R, FLOOR, TOP, TRAVEL, START, PER_TURN, TIP_FLEX_D,
                         H_TOP, SCREW_L)

PIN_FREE = 2.05
PILOT_R = 0.9                            # 1.8 mm pilots for every M2 self-tapper (gauge result)
LEAD = 0.5                               # lead-in funnel on each pilot
M3 = 2 * PILOT_R                         # base mount pilots (name kept for hand_cad)
FLEX_Y = -ARM[0]                         # tendon height in the base (hand_cad reads this)

# side-hole anchor (rev E/F style, the one you liked): the cord leaves the centre-line groove through a 2 mm hole
# out the side, and a stopper knot pulls back into a counterbore. The counterbore is 3 mm deep (rev F: 1.2) so the
# knot sits fully below the side face: the base lives in a palm socket with 0.2 mm side clearance, and the fingers
# sit 1.9 mm apart.
ANCHOR_Y, ANCHOR_R = 5.0, 0.75           # Nov 21: same size as the wheel's knot hole, whose double knot holds (was 2.0 mm: knots
                                         # pulled through). 1.5 in CAD because a sideways hole prints ~0.1 small, so it comes out ~1.4

CBORE_R, CBORE_D = 1.6, 3.0              # 3.2 mm knot recess, 3 mm deep; 0.9 mm of plastic over it

# feature positions, relative to the segment ends (rev F's test finger: L = 40 / 25 / 20)
BASE_WHEEL_X = 15.3                      # proximal rear wheel (from the knuckle pin)
MID_WHEEL_BACK = 10.7                    # proximal front wheel, measured back from the front pin
BASE_ANCHOR_X = -17.0                    # on the base
MID_ANCHOR_X = 12.0                      # middle segment, rear (middle-knuckle cord)
TIP_ANCHOR_BACK = 9.5                    # middle segment, front (tip-knuckle cord), back from the front pin. Was 7.0, which put
                                         # the hole inside the clevis slot, where the cord rubbed the distal's tongue
LIP_R = 2.5                              # palm-side lip radius where the fishing line leaves a channel (was a sharp edge)
# FSR wire path: on the -Z side face at pin height (y = 0), where a hinge bend changes the wire length by ~0
WIRE_W, WIRE_D = 1.8, 1.0                # side groove: two 30 AWG silicone wires (0.8 mm) side by side
SECTOR_R, SECTOR_D = 7.6, 1.0            # recess on each -Z clevis cheek the wire swings through (pin cut 1 mm short there)
TIP_WHEEL_X = 14.95                      # distal


LIP_T = 1.4                              # top lip 1.4 mm (was 0.8): with the old countersink only a 0.6 mm ring held it to the hub,
FF.H_TOP = FF.H_FLANGE + LIP_T           # and the screw's cone head split it off. FF.wheel_jig() reads this, so the jig matches.
WHEEL_PILOT_R = 0.9                      # 1.8 mm, the gauge-tested size the finger pilots use (was 1.7: too tight, it split the top)
PILOT_LEAD = 0.3                         # lead-in on the pilot at the top: the top prints first and its squished first layer
                                         # narrows the hole, so the screw started in a tight ring right at the weakest spot
HEAD_GAP = 0.2                           # the screw head never presses on the wheel: the jig's table stops the screw first.
                                         # A cone head tightened onto the top wedges the pilot open (the v1 and v2 failure)
HEAD_H = 1.2                             # M2 flat head height
HOLE_R, HOLE_AT = 0.7, 2.7               # closed 1.4 mm knot hole, no slot: 2.0-3.4 mm from the axis. 0.8 mm (2 lines) to the rim even on the first layer; clear of the screw head (r 1.9)
# Same flange radius, hub and bottom as rev F, and the wheel bottom still starts at FF.START, so it drops into the pockets
# of fingers already printed. The lip now stands 0.6 mm proud of the finger at the start of travel and is flush at the end.


def wheel(hole_r=HOLE_R, dots=0, pilot_r=None, lead=PILOT_LEAD):
    """Winch wheel, wheel frame (axis Y, bottom at y = 0). Flat top; the screw's head stops HEAD_GAP above it (set by
    the jig), so nothing wedges the wheel: the screw's thread alone turns it. The cord goes down through the closed hole from the top after the wheel
    is in the finger, knot on top. Print it top-face down. dots = 1-3 dimples to tell test variants apart."""
    F_ = FF
    pilot_r = WHEEL_PILOT_R if pilot_r is None else pilot_r
    w = F_.ycyl(F_.LOWER_R, 0, F_.H_LOWER)
    w = w.union(wp(Solid.makeCone(F_.LOWER_R, F_.HUB_R, F_.H_HUB - F_.H_LOWER, Vector(0, F_.H_LOWER - 0.001, 0), Vector(0, 1, 0))))
    w = w.union(F_.ycyl(F_.HUB_R, F_.H_HUB - 0.01, F_.H_FLANGE + 0.01)).union(F_.ycyl(F_.FLANGE_R, F_.H_FLANGE, F_.H_TOP))
    w = w.cut(F_.ycyl(pilot_r, -1, F_.H_TOP + 1))
    if lead:
        w = w.cut(wp(Solid.makeCone(pilot_r, pilot_r + lead, lead, Vector(0, F_.H_TOP - lead, 0), Vector(0, 1, 0))))
    w = w.cut(F_.ycyl(hole_r, F_.H_FLANGE - 0.5, F_.H_TOP + 1, 0.0, HOLE_AT))
    # 0.2 mm lead-in under the lip where the cord bends. None on top: the top prints first (face down), and a wider hole
    # there thins the rim to a slot again, which is how the old wheel turned into a notch.
    w = w.cut(wp(Solid.makeCone(hole_r + 0.2, hole_r, 0.2, Vector(0, F_.H_FLANGE - 0.01, HOLE_AT), Vector(0, 1, 0))))
    for sx in (-1, 1):                                                         # jig notches, 90 deg either side of the hole
        x0, x1 = sorted((sx * (F_.FLANGE_R - F_.NOTCH_D), sx * (F_.FLANGE_R + 1)))
        w = w.cut(box(x0, x1, F_.H_FLANGE - 0.01, F_.H_TOP + 1, -F_.NOTCH_W / 2, F_.NOTCH_W / 2))
    for k in range(dots):
        a = math.pi + (k - (dots - 1) / 2) * 0.45
        w = w.cut(cyl_y(0.35, 3.3 * math.sin(a), 3.3 * math.cos(a), F_.H_TOP - 0.3, F_.H_TOP + 1))
    return w


def wheel_jig():
    """Rev F jig cut down so its table is the screw stop: with the wheel seated, the M2 x 10 tip touches the table when
    the head is HEAD_GAP above the wheel. Drive until it bottoms out, then stop."""
    j, top = FF.wheel_jig()
    H = FF.SCREW_L - HEAD_H - HEAD_GAP
    j = j.cut(box(-20, 20, -1, top - H, -20, 20)).translate((0, H - top, 0))
    return j, H                                              # through-hole: the tip stops on the table under the jig


# Thick-lip test variant (Nov 19): the same wheel with a 2.0 mm lip instead of 1.4, to print beside the standard one and
# compare. It's 0.6 mm taller, so it sits 1.2 mm proud at the start of travel (0.4 at the end) and the screw bites 0.6 mm
# less into the finger. It needs its own jig (the lip ledge is deeper); both carry 2 dimples so they don't get mixed up.
LIP_TEST = 2.0


def _with_lip(lip, fn):
    old = FF.H_TOP
    FF.H_TOP = FF.H_FLANGE + lip
    try:
        return fn()
    finally:
        FF.H_TOP = old


def wheel_thick():
    return _with_lip(LIP_TEST, lambda: wheel(dots=2))


def wheel_jig_thick():
    j, H = _with_lip(LIP_TEST, wheel_jig)
    for x in (-9, -6.5):                                     # 2 dimples on the top face = the thick-lip jig
        j = j.cut(cyl_y(0.8, x, -9, H - 0.5, H + 1))
    return j, H


def wheel_jig_ab():
    """One block, two seats for the A/B test: standard seat at z = 0, thick-lip seat (2 dimples) at z = +20.
    Each seat's ledge sits at its own lip depth, so both wheels end flush with the top and share the 8.6 mm screw stop."""
    a, H = wheel_jig()
    b, _ = wheel_jig_thick()
    return a.union(b.translate((0, 0, 20))), H


def cyl_x(d, y, x0, x1, z=0.0):
    return wp(Solid.makeCylinder(d / 2, x1 - x0, Vector(x0, y, z), Vector(1, 0, 0)))


def pilot(part, x, z, y_bottom, y_top):
    """M2 pilot from y_top down to y_bottom with a lead-in funnel at the top."""
    part = part.cut(cyl_y(PILOT_R, x, z, y_bottom, y_top + 0.01))
    return part.cut(wp(Solid.makeCone(PILOT_R, PILOT_R + LEAD, LEAD, Vector(x, y_top - LEAD, z), Vector(0, 1, 0))))


def wheel_pocket(part, x, side):
    zc = side * WHEEL_OFF
    part = part.cut(cyl_y(POCKET_R, x, zc, FLOOR, R + 1))
    return pilot(part, x, zc, FF.PILOT_BOTTOM, FLOOR)


def tongue(arm):
    """revC tongue, plus the back cut carried round below the pin to the palm groove, so at 95 deg the cord still
    wraps the round boss instead of riding the tongue's square corner."""
    gb = _C.BACK_GROOVE_W / 2
    y0 = -(arm - FLEX_D / 2 - 0.3)
    return _C.tongue(arm).cut(box(-R - 1, 0, y0, 0.01, -gb, gb).cut(cyl_z(_C.DORSAL_FLOOR, 0, 0, W + 2)))


def lip(part, xc, yc, s, half=1.0):
    """Round a channel's palm-side exit edge at (xc, yc); the plastic is on the s side of xc (s = +1: x > xc) and below yc."""
    x0, x1 = sorted((xc - s * 0.05, xc + s * LIP_R))
    e = 0.03                             # arc crosses both faces slightly: exact tangency makes an invalid solid
    corner = box(x0, x1, yc - LIP_R - 0.05, yc + 0.05, -half, half).cut(cyl_z(LIP_R, xc + s * (LIP_R - e), yc - LIP_R + e, 2 * half + 2))
    return part.cut(corner)


def wire_groove(part, x0, x1):
    return part.cut(box(x0, x1, -WIRE_W / 2, WIRE_W / 2, -W / 2 - 1, -W / 2 + WIRE_D))


def wire_sector(part, xp):
    """Quarter-and-a-bit recess on the -Z cheek around the pin at xp: the wire runs from the pin axis to the next
    segment's groove and swings through 0..-100 deg as the joint bends."""
    z0, z1 = -W / 2 - 1, -W / 2 + SECTOR_D
    q = box(xp, xp + SECTOR_R, -SECTOR_R, 0, z0, z1)
    q = q.union(box(xp, xp + SECTOR_R, -SECTOR_R, 0, z0, z1).rotate((xp, 0, 0), (xp, 0, 1), -10))
    return part.cut(q.intersect(cyl_z(SECTOR_R, xp, 0, 2 * W)))


def fsr_tail(part, x=FSR_X):
    """Distal: FSR 400 Short tail from the pocket out over the -Z palm edge and up the side to the solder-tab recess."""
    a, b = x - 2.75, x + 2.75
    part = part.cut(box(a, b, -R - 1, -R + 0.4, -W / 2 - 1, 0))                 # 0.4 deep across the palm face
    part = part.cut(box(a, b, -R - 1, -4.0, -W / 2 - 1, -W / 2 + 0.4))          # 0.4 deep up the side face
    edge = box(a, b, -R - 1, -R + 1.4, -W / 2 - 1, -W / 2 + 1.4).cut(
        wp(Solid.makeCylinder(1.0, b - a, Vector(a, -R + 1.4, -W / 2 + 1.4), Vector(1, 0, 0))))
    part = part.cut(edge)                                                        # R1 over the corner, no crease in the tail
    return part.cut(box(x - 3, x + 3, -4.0, 0.0, -W / 2 - 1, -W / 2 + 1.2))     # solder tabs + wire joints


# Cross-pin anchor (Nov 22): a 1.75 mm filament pin goes in from the side face, across the groove, and on through the far
# wall to the other side face, so it's held in both walls and can be pushed out to restring. The elastic loops round the pin
# (any number of strands) and no knot has to hold in a hole. Same layout as the knuckle pins: free on the way in, tight beyond.
POCKET_HX, POCKET_HW = 2.8, 1.2          # pocket in the groove floor round the pin: 5.6 long, 2.4 wide
UNDER = 1.7                              # room under the pin for 2 stacked strands
POCKET_BACK = 3.0                        # Nov 24: pocket runs this much further on the side away from the wheel, so a pencil
                                         # tip can hold the loop down behind the pin while the pin goes in
PIN_LEN = W - CBORE_D                    # filament length to cut: recess floor to the far face (20 mm)


def anchor(part, x, side, ext=(0.0, 0.0)):
    """Cross pin across the groove at x, inserted from the `side` face (+1 = +Z) through the knot recess.
    ext = (behind -x, ahead +x): extra pocket length past the pin, on the side away from the wheel."""
    zf = W / 2 + 1
    z0, z1 = (-POCKET_HW, zf) if side > 0 else (-zf, POCKET_HW)
    part = part.cut(wp(Solid.makeCylinder(PIN_FREE / 2, z1 - z0, Vector(x, ANCHOR_Y, z0), Vector(0, 0, 1))))
    zb = -zf if side > 0 else POCKET_HW - 0.01                          # tight from the far pocket wall out through the far face
    part = part.cut(wp(Solid.makeCylinder(PIN_TIGHT / 2, zf - POCKET_HW + 0.01, Vector(x, ANCHOR_Y, zb), Vector(0, 0, 1))))
    zc0 = W / 2 - CBORE_D if side > 0 else -W / 2 - 1                     # recess: the pin's end sits below the side face
    part = part.cut(wp(Solid.makeCylinder(CBORE_R, CBORE_D + 1, Vector(x, ANCHOR_Y, zc0), Vector(0, 0, 1))))
    y_floor = ANCHOR_Y - PIN_FREE / 2 - UNDER
    return part.cut(box(x - POCKET_HX - ext[0], x + POCKET_HX + ext[1], y_floor, _C.EL_FLOOR + 0.01, -POCKET_HW, POCKET_HW))


def features(part, wheels=(), anchors=()):
    for x, s in wheels:
        part = wheel_pocket(part, x, s)
    for x, s, *e in anchors:
        part = anchor(part, x, s, *e)
    return part


def base():
    solid, slot = clevis(0)
    part = box(-BASE_L, 0, -R, R).union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, 0, 0, W + 2))
    p0, p1 = (-BASE_L - 1, -ARM[0]), (GAP + 2, -ARM[0])
    part = part.cut(cyl_line(FLEX_D, p0, p1))
    part = mouth(mouth(part, -R - 0.6, -ARM[0], +1), -BASE_L, -ARM[0], -1)
    part = groove(part, BASE_ANCHOR_X - 1.5, GAP + 2)
    for z in (-5.0, 5.0):                # mount screws come up from the palm's back = this part's back (+Y) face
        part = pilot(part, -BASE_L / 2 - 2, z, -R - 1, R)
    part = lip(part, -R - 0.6, -ARM[0] - FLEX_D / 2, -1)
    part = wire_groove(part, WIRE_X_BASE - WIRE_W / 2, 0.0)              # FSR wires: along the side at pin height...
    part = part.cut(box(WIRE_X_BASE - WIRE_W / 2, WIRE_X_BASE + WIRE_W / 2, 0, R + 1, -W / 2 - 1, -W / 2 + WIRE_D))  # ...then up to the back face
    part = wire_sector(part, 0.0)
    return features(part, anchors=BASE_ANCHORS)


WIRE_X_BASE = -18.5                      # where the FSR wires turn up the base's side to the palm's back (hole in the socket floor)


def phalanx(L, arm_rear, arm_front, wheels=(), anchors=()):
    part = tongue(arm_rear).union(box(GAP, L - R - 1, -R, R))
    solid, slot = clevis(L)
    part = part.union(solid).cut(slot).cut(cyl_z(PIN_TIGHT / 2, L, 0, W + 2))
    p0, p1 = (0.0, -arm_rear), (L, -arm_front)
    a, b = (-R - 2, line_y(p0, p1, -R - 2)), (L + GAP + 2, line_y(p0, p1, L + GAP + 2))
    part = part.cut(cyl_line(FLEX_D, a, b))
    part = mouth(part, GAP, line_y(p0, p1, GAP), -1)
    part = mouth(part, L - R - 0.6, line_y(p0, p1, L - R - 0.6), +1)
    part = groove(part, GAP - 1, L + GAP + 2)
    part = lip(part, GAP + 1, line_y(p0, p1, GAP + 1) - FLEX_D / 2, +1)          # rear exit (tongue groove ends at GAP + 1)
    part = lip(part, L - R - 0.6, line_y(p0, p1, L - R - 0.6) - FLEX_D / 2, -1)  # front exit into the clevis slot
    part = wire_sector(wire_groove(part, GAP, L), L)
    return features(part, wheels, anchors)


def distal(L, arm=ARM[2]):
    body = box(GAP, L, -R, R)
    body = body.edges(cq.selectors.BoxSelector((L - 0.1, -R - 1, -W), (L + 0.1, R + 1, W))).fillet(4.0)
    part = tongue(arm).union(body)
    part = part.cut(cyl_line(FLEX_D, (-R - 2, -arm), (GAP + 0.5, -arm)))
    part = part.cut(cyl_line(TIP_FLEX_D, (GAP, -arm), (L + 1, -arm)))
    part = mouth(part, GAP, -arm, -1)
    part = part.cut(wp(Solid.makeCylinder(TIP_KNOT_R, TIP_KNOT_DEPTH + 1, Vector(L - TIP_KNOT_DEPTH, -arm, 0), Vector(1, 0, 0))))
    part = groove(part, GAP - 1, TIP_WHEEL_X)
    part = features(part, wheels=[(TIP_WHEEL_X, +1)])
    part = lip(part, GAP + 1, -arm - TIP_FLEX_D / 2, +1, half=0.7)
    part = part.cut(cyl_y(FSR_D / 2, FSR_X, 0, -R - 1, -R + 0.6))
    return fsr_tail(wire_groove(part, GAP, FSR_X), FSR_X)


# which side each feature sits on: rev F's rule, so clockwise always winds on
#   anchor behind the wheel (-X) -> wheel on +Z; anchor ahead (+X) -> wheel on -Z
def proximal(L):
    return phalanx(L, ARM[0], ARM[1], wheels=[(BASE_WHEEL_X, +1), (L - MID_WHEEL_BACK, -1)])


# base pin: the cord leaves forward, so the pocket grows backward, stopping 1 mm short of the base's rear face
BASE_ANCHORS = [(BASE_ANCHOR_X, +1, (min(3.0, BASE_ANCHOR_X - 2.8 + _C.BASE_L - 1.0), 0.0))]


def thumb_anchors(L):
    return [(L - TIP_ANCHOR_BACK, -1, (3.0, 0.0))]                   # tip cord leaves forward: pocket grows backward


def middle_anchors(L):
    """Middle segment pins. On short middles the two would cross (12.0 vs 12.5 on a 22 mm segment), so both cords share
    one pin halfway: the middle-knuckle strands loop round it from behind and the tip strand from the front."""
    a, b = MID_ANCHOR_X, L - TIP_ANCHOR_BACK
    if b - a < 3.0:
        return [((a + b) / 2, +1, (1.5, 1.5))]                          # shared pin: cords leave both ways, a little room each side
    return [(a, +1, (0.0, 3.0)), (b, -1, (3.0, 0.0))]                   # middle cord leaves backward, tip cord forward


def middle(L):
    return phalanx(L, ARM[1], ARM[2], anchors=middle_anchors(L))


def thumb_proximal(L):
    """Thumb has two joints: wheel at the rear for the thumb knuckle, anchor at the front for the tip cord."""
    return phalanx(L, ARM[0], ARM[2], wheels=[(BASE_WHEEL_X, +1)], anchors=thumb_anchors(L))


def build(L):
    """Standard / little finger: L = (proximal, middle, distal) lengths."""
    return {"base": base(), "proximal": proximal(L[0]), "middle": middle(L[1]), "distal": distal(L[2])}


def cord_lengths(L):
    """Free cord (mm, finger straight) from each anchor to its wheel: identical for every digit by design."""
    L0, L1, L2 = L
    return {"base knuckle": round(BASE_WHEEL_X - BASE_ANCHOR_X, 1),
            "middle knuckle": round((L0 + MID_ANCHOR_X) - (L0 - MID_WHEEL_BACK), 1),
            "tip knuckle": round((L0 + L1 + TIP_WHEEL_X) - (L0 + L1 - TIP_ANCHOR_BACK), 1)}


# hand_cad compatibility (it calls F.phalanx / F.distal / F.base / F.box / F.cyl_y / F.cyl_x)
STD_L = (42.7, 28.1, 23.7)


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    parts = build(STD_L)
    parts["thumb_proximal"] = thumb_proximal(45.3)
    for name, p in parts.items():
        v = p.val()
        print(name, "valid", v.isValid(), "solids", len(p.solids().vals()), "vol %.2f cm3" % (v.Volume() / 1000))
        cq.exporters.export(p, os.path.join(here, f"revG_{name}.stl"), tolerance=0.02, angularTolerance=0.1)
    print(cord_lengths(STD_L), "per turn %.1f mm" % PER_TURN)


# v4 test (Nov 21): v3 still split while the screw cut its thread, so stop cutting a thread into the wheel at all.
# The bore is the screw's own size (2.0) or just over (2.2); the screw slides through and thin superglue locks the wheel
# to it. The cord only needs ~0.01 N m to hold, so glue is plenty. Thick 2.0 lip, so the deep-seat jig you have fits.
def wheel_v4(bore, dots):
    return _with_lip(LIP_TEST, lambda: wheel(dots=dots, pilot_r=bore / 2, lead=0))

