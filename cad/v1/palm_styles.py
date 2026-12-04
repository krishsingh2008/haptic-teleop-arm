"""
Palm surface options (Nov 24). Each is a height map z(x, y) for the palm's grip face, swapped in for
hand_cad.palm_height. Everything functional (finger sockets, tendon slots, S6 pocket, thumb notch, screw holes,
wire holes) is cut after the surface, so only the surface changes. Two rules every style keeps:
  * >= 1.2 mm of plastic over the S6 pocket roof (z 2.76), so the thumb servo stays covered;
  * the rolled outer edge, but kept tall round the thumb pivot (the wrist wall there carries the pivot).
Usage: import palm_styles; palm_styles.use("panels")
"""
import numpy as np
import hand_cad as HC

S6_COVER_Z = 2.76 + 1.2


def _ss(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def _bell(x, y, cx, cy, rx, ry):
    rho = np.sqrt(((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2)
    return 0.5 * (1 + np.cos(np.pi * np.clip(rho, 0, 1)))


def _rrect(x, y, x0, x1, y0, y1, r):
    """Signed distance to a rounded rectangle (negative inside)."""
    cx, cy, hx, hy = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2 - r, (y1 - y0) / 2 - r
    qx, qy = np.abs(x - cx) - hx, np.abs(y - cy) - hy
    return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - r


def _ramp(d, w):
    """1 inside (d <= 0), a chamfer down to 0 over width w, its two ends rounded so the surface fit stays clean."""
    return _ss(1 - d / w)


def _edge_drop(G, x, y, inside_d):
    e = HC.EDGE_DROP * (1 - _ss(inside_d / HC.EDGE_W))
    return e * (1 - 0.75 * _bell(x, y, 0.0, G["thumb"]["C"][1], 12.0, 12.0))


def _s6_guard(G, x, y, z, soft=1.5):
    """Raise the surface to S6_COVER_Z over the S6 footprint (+2 mm margin), with a soft shoulder."""
    yc = G["thumb"]["C"][1] - 5.9
    box = getattr(HC, "S6_GUARD", None)                  # Nov 28: hand_v1 sets the measured pocket's footprint here
    d = _rrect(x, y, *box, 4.0) if box else _rrect(x, y, HC.S6_FACE - 2, HC.S6_FACE + HC.S6_LEN + 2, yc - HC.S6_W / 2 - 2, yc + HC.S6_W / 2 + 2, 4.0)
    g = S6_COVER_Z * (1 - _ss(d / soft))
    k = 0.4
    return k * np.log(np.exp(z / k) + np.exp(g / k))                      # smooth max


def style_original(G, x, y, inside_d):
    return ORIGINAL(G, x, y, inside_d)


def style_smooth(G, x, y, inside_d):
    """Same mounds as now, without the crease and the contour-line ripples."""
    return HC.palm_sculpted(G, x, y, inside_d)


def style_slab(G, x, y, inside_d):
    """Soft slab: one gentle cushion crown, like the flat faces of the fingers, rolled edges."""
    z = 2.0 + 1.6 * _bell(x, y, 58.0, 0.0, 62.0, 52.0)
    z = _s6_guard(G, x, y, z, soft=6.0)
    return z - _edge_drop(G, x, y, inside_d)


def style_panels(G, x, y, inside_d):
    """Machined panels: flat deck, a chamfered pocket in the middle, a raised thenar block over S6 and a
    knuckle bar behind the fingers. Straight faces and chamfers, the same language as the fingers."""
    yl, yh = G["y_lo"], G["y_hi"]
    xf = min(f["B"][0] for f in G["fingers"]) - HC.F.R - 1.5
    z = np.full_like(x, 2.4)                       # the chamfered pocket is cut as a solid afterwards (panels_post):
                                                   # in the height map its sharp walls blew the surface fit up
    bar = _ramp(_rrect(x, y, xf - 16.0, xf + 6.0, yl - 6.0, yh + 6.0, 3.0) + 1.2, 1.2)
    z = z + 1.0 * bar
    yc = G["thumb"]["C"][1] - 5.9
    th = _ramp(_rrect(x, y, HC.S6_FACE - 3, HC.S6_FACE + HC.S6_LEN + 3, yc - HC.S6_W / 2 - 3, yh + 6, 5.0) + 1.5, 1.5)
    z = np.maximum(z, np.where(th > 0, 2.4 + (S6_COVER_Z + 0.3 - 2.4) * th, -99.0))   # only inside the thenar block
    return z - _edge_drop(G, x, y, inside_d)


def style_pads(G, x, y, inside_d):
    """Grip pads: a flat palm with raised rounded pads where a hand has them (thenar, hypothenar, one behind each
    knuckle). Reads like a robot glove; the pads are where objects touch."""
    yl = G["y_lo"]
    def pad(cx, cy, hx, hy, h, r=4.0, w=1.4):
        return h * (1 - _ss(_rrect(x, y, cx - hx, cx + hx, cy - hy, cy + hy, r) / w + 1))
    yc = G["thumb"]["C"][1] - 5.9
    z = np.full_like(x, 1.6)
    ps = [pad(HC.S6_FACE + HC.S6_LEN / 2, yc + 1.0, HC.S6_LEN / 2 + 4.0, HC.S6_W / 2 + 4.0, S6_COVER_Z + 0.3 - 1.6, r=7.0),
          pad(46.0, yl + 13.0, 26.0, 7.5, 1.6, r=6.0)]
    xf = min(f["B"][0] for f in G["fingers"]) - HC.F.R - 1.5
    ps += [pad(xf - 11.0, f["B"][1], 7.0, 8.0, 1.6, r=5.0) for f in G["fingers"]]
    return z + np.max(ps, axis=0) - _edge_drop(G, x, y, inside_d)


def _seg_d(x, y, pts):
    """Distance from (x, y) to a polyline through pts."""
    d = np.full(np.shape(x), 1e9)
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        abx, aby = bx - ax, by - ay
        t = np.clip(((x - ax) * abx + (y - ay) * aby) / (abx * abx + aby * aby), 0, 1)
        d = np.minimum(d, np.hypot(x - ax - t * abx, y - ay - t * aby))
    return d


def _bez(p0, p1, p2, n=24):
    t = np.linspace(0, 1, n)[:, None]
    return list(map(tuple, (1 - t) ** 2 * np.array(p0) + 2 * (1 - t) * t * np.array(p1) + t ** 2 * np.array(p2)))


def _smax(*zs, k=1.2):
    return k * np.log(sum(np.exp(z / k) for z in zs) - (len(zs) - 1) * 0.0)


def style_human(G, x, y, inside_d):
    """A real palm, from Krish's hand photos (Nov 24): one big soft thenar mound at the thumb that rolls down to the
    wrist (it covers S6 by itself), a long low hypothenar pad down the little-finger side, a soft row of pads under
    the finger roots with faint dips between them, the two heel mounds meeting at the wrist with a shallow valley,
    a hollow just off centre toward the thumb, and the three main creases (heart, head and life lines) as wide,
    shallow grooves that fade out at their ends."""
    yl, yh = G["y_lo"], G["y_hi"]
    xf = min(f["B"][0] for f in G["fingers"]) - HC.F.R - 1.5
    r2 = ((x - 30.0) / 30.0) ** 2 + ((y - 36.0) / 25.0) ** 2
    thenar = 6.5 * np.exp(-r2 ** 1.4)                                           # flat-topped, no edge line
    hypo = 3.0 * np.exp(-(_seg_d(x, y, [(6.0, yl + 15.0), (44.0, yl + 13.0), (80.0, yl + 12.0)]) / 11.0) ** 2) \
        * (1 - 0.4 * np.clip((x - 6) / 74, 0, 1))
    xp = xf - 12.0
    pads = 1.9 * np.max([_bell(x, y, xp, f["B"][1], 12.0, 15.0) for f in G["fingers"]], axis=0)
    ridge = 1.1 * np.exp(-((x - xp) / 8.0) ** 2) * _ss((yh - 4 - np.abs(y)) / 10.0)
    z = 1.0 + _smax(thenar, hypo, pads, ridge, np.zeros_like(x), k=1.1)
    z = z - 2.8 * _bell(x, y, 64.0, 0.0, 30.0, 26.0) ** 0.85                     # the hollow
    z = z - 0.9 * _bell(x, y, 4.0, 4.0, 12.0, 15.0)                             # valley between the heel mounds
    def crease(p0, p1, p2, depth, w=2.6):
        d = _seg_d(x, y, _bez(p0, p1, p2, 32))
        ends = np.minimum(np.hypot(x - p0[0], y - p0[1]), np.hypot(x - p2[0], y - p2[1]))
        return depth * _ss(ends / 14.0) * np.exp(-(d / w) ** 2)                # tapers out at both ends
    fade = _ss(inside_d / 5.0)
    z = z - fade * (crease((80.0, yl + 1.0), (92.0, -14.0), (99.0, 27.0), 0.75)       # heart line
                    + crease((86.0, yh - 6.0), (70.0, 14.0), (50.0, yl + 13.0), 0.7)  # head line
                    + crease((87.0, yh - 7.0), (40.0, -2.0), (8.0, 18.0), 0.85))      # life line, round the thenar
    z = _s6_guard(G, x, y, z, soft=4.0) - _edge_drop(G, x, y, inside_d)
    # Clearance zones (Nov 25 hand check): where the thumb carrier swings, and where the fingertips land in a fist, the
    # surface may not stand above the old palm, which is known to clear them. Blended in over 4 mm so no edge shows.
    zo = HC.palm_sculpted(G, x, y, inside_d) - 0.4          # the old palm's smooth shape, minus its ripple height
    carrier = 1 - _ss(_rrect(x, y, -5.0, 26.0, 22.0, 65.0, 4.0) / 6.0)
    land = np.max([1 - _ss(_rrect(x, y, 86.0, 105.0, f["B"][1] - 11.0, f["B"][1] + 11.0, 6.0) / 5.0) for f in G["fingers"]], axis=0)
    z = z - carrier * np.maximum(0, z - zo)
    return z - land * np.maximum(0, z - 0.3)                 # fingertips land in a soft low spot

CUP = (30.0, 88.0, 14.0, 22.0, 6.0, 1.6)          # x0, x1, y0 above y_lo, y1, corner r, depth (45 deg chamfer = depth)


def panels_post(G, body):
    """Cut the panels style's middle pocket: flat floor 1.6 below the deck, 45 deg chamfered walls."""
    import cadquery as cq
    x0, x1, dy0, y1, r, dep = CUP
    y0 = G["y_lo"] + dy0
    zf = 2.4 - dep
    sk = (cq.Workplane("XY").workplane(offset=zf).center((x0 + x1) / 2, (y0 + y1) / 2)
          .rect(x1 - x0 - 2 * dep, y1 - y0 - 2 * dep).extrude(4.0, taper=-45))
    try:
        sk = sk.edges("|Z").fillet(r - dep)
    except Exception:
        pass
    return body.cut(sk)


POST = {"panels": panels_post}
ORIGINAL = HC.palm_height
_ORIG_BODY = HC.palm_body
STYLES = {"original": style_original, "smooth": style_smooth, "slab": style_slab, "panels": style_panels, "pads": style_pads, "human": style_human}


def use(name):
    """Swap the palm surface (and any extra cut) into hand_cad and hand_v1."""
    import hand_v1 as V
    HC.palm_height = STYLES[name]
    post = POST.get(name)
    def body(G, x_front, T, step=1.0):
        b = _ORIG_BODY(G, x_front, T, step)
        return post(G, b) if post else b
    HC.palm_body = V.palm_body = body
