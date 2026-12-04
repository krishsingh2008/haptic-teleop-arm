"""Dec 4: line guide for the front spools (S1 index, S2 middle).

Problem: the line leaves the spool drum about 25 mm above the hole it runs to in the tray's end wall. For the front
row (45 mm from the wall) that pulls the line down ~31 deg, so it drags over the bottom flange and drops under the
spool when it goes slack. The back row (ring, pinky, thumb curl) is lifted to z 33 by the comb, so it pulls UP into
the spool's top cone instead and needs no guide.

Fix without reprinting the tray: a rail at drum height just in front of the front spools. The line leaves the drum
level, runs through a 2.5 mm slot over the rail, and only drops toward the wall after it. The part slides down over
the two comb posts (sleeves) before the comb is screwed on, rests on the posts' gussets, and is trapped there by
the comb, so it needs no screws. The slot's keeper bar is open at one end: lay the line in there and slide it along.
Prints +x face down, no supports. Run: python line_guide.py OUT_DIR
"""
import os, sys
import numpy as np, cadquery as cq, trimesh

POST_X, POST_Y = (-36.0, -28.0), (37.0, 42.0)   # comb posts in the tray (CAD frame; mirrored pair at -y)
CLR = 0.25                                     # sleeve clearance a side around the post
SLEEVE_X0, SLEEVE_W = -38.0, 1.8               # sleeve back face, side walls
FRONT_X = -25.5                                # +x face (palm side): goes on the bed
RAIL_X0 = FRONT_X - 4.0                        # rail is 4 mm deep in x
RAIL_TOP = 12.8                                # drum is z 10.4-14.4 (spool bottom 7.2: case top -1.3 + horn 10.5 - pocket 2.0)
RAIL_H = 8.0
SLOT = 2.5                                     # gap between rail and keeper
KEEPER_T = 2.0
KEEPER_TIP_GAP = 1.5                           # opening at the keeper's free end, to lay the line in
SLEEVE_TOP = 29.4                              # comb underside is z 30
REST_Z = None                                  # set from the tray mesh: where the sleeves land on the gussets


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def line_guide(rest_z):
    y_in = POST_Y[0] - CLR - SLEEVE_W                         # 35.0: sleeve's inner face
    y_out = POST_Y[1] + CLR + SLEEVE_W                        # 44.0
    g = None
    for s in (1, -1):
        y0, y1 = sorted((s * y_in, s * y_out))
        sl = box(SLEEVE_X0, FRONT_X, y0, y1, rest_z, SLEEVE_TOP)
        g = sl if g is None else g.union(sl)
    rail = box(RAIL_X0, FRONT_X, -y_out, y_out, RAIL_TOP - RAIL_H, RAIL_TOP)
    rail = rail.edges("|Y and >Z").chamfer(1.0)              # both top edges: the line bears on these
    keeper = box(RAIL_X0, FRONT_X, -y_out, y_in - KEEPER_TIP_GAP, RAIL_TOP + SLOT, RAIL_TOP + SLOT + KEEPER_T)
    keeper = keeper.edges("|Y and <Z").chamfer(0.6)
    g = g.union(rail).union(keeper)
    for s in (1, -1):                                         # post holes, full height
        y0, y1 = sorted((s * (POST_Y[0] - CLR), s * (POST_Y[1] + CLR)))
        g = g.cut(box(POST_X[0] - CLR, POST_X[1] + CLR, y0, y1, rest_z - 1, SLEEVE_TOP + 1))
    return g


def rest_height(tray):
    """Highest tray surface under the sleeve walls (outside the post itself)."""
    hi = -1e9
    for s in (1, -1):
        for x in np.arange(SLEEVE_X0 + 0.1, FRONT_X, 0.25):
            for y in np.arange(POST_Y[0] - CLR - SLEEVE_W + 0.1, POST_Y[1] + CLR + SLEEVE_W, 0.25):
                if POST_X[0] - CLR <= x <= POST_X[1] + CLR and POST_Y[0] - CLR <= y <= POST_Y[1] + CLR:
                    continue
                loc, _, _ = tray.ray.intersects_location([[x, s * y, 0.0]], [[0, 0, -1]])
                if len(loc):
                    hi = max(hi, loc[:, 2].max())
    return hi


if __name__ == "__main__":
    out = sys.argv[1]
    here = os.path.dirname(os.path.abspath(__file__))
    tray = trimesh.load(os.path.join(here, "parts_v1", "forearm_tray_left.stl"))   # CAD frame
    rz = rest_height(tray) + 0.1
    print(f"sleeves rest at z {rz:.2f}")
    g = line_guide(rz)
    os.makedirs(out, exist_ok=True)
    cq.exporters.export(g, os.path.join(out, "line_guide.stl"), tolerance=0.02, angularTolerance=0.1)
    print("volume", round(g.val().Volume() / 1000, 2), "cm3, valid", g.val().isValid())
