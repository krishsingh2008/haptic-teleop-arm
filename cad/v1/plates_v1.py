"""Lay the v1 parts out on print plates (each part already in its print orientation), write a 3MF per plate,
and slice each with PrusaSlicer for a time / grams estimate. Run: python plates_v1.py OUT_DIR [SLICER_INI]"""
import os, sys, subprocess, re, zipfile
import numpy as np, trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = os.path.join(HERE, "parts_v1")
FLIP_UP = [(0, 90)]          # finger frame +Y (back / elastic side) -> up
WHEEL = [(0, -90)]           # wheel top face down
PLATES = {   # plate: [(part, copies, rotations about (axis index, deg))]
    "1_test_finger": [("finger_base", 1, FLIP_UP), ("mid_proximal", 1, FLIP_UP), ("mid_middle", 1, FLIP_UP), ("mid_distal", 1, FLIP_UP),   # the real middle finger
                      ("wheel_v4_20", 3, WHEEL), ("wheel_v4_22", 3, WHEEL)],   # Nov 22: cross-pin anchors (4/2/1 strands of the soft cord) + the v4 wheel test (use the deep-seat jig)
    "2_palm": [("palm", 1, []), ("back_plate", 1, [])],
    "3_digits": [("finger_base", 4, FLIP_UP)] + [(f"{f}_{k}", 1, FLIP_UP) for f in ("index", "ring", "little") for k in ("proximal", "middle", "distal")] + [
                 ("thumb_proximal", 1, FLIP_UP), ("thumb_distal", 1, FLIP_UP)],
    "6_wheels_v4": [("wheel_v4_20", 8, WHEEL), ("wheel_v4_22", 8, WHEEL), ("wheel_jig_thick", 1, FLIP_UP)],   # Nov 24: 4-turn glue-on wheels (M2 x 12) + their jig; 14 needed (your test finger's 3 too) + 2 spare
    "1c_test_finger_wheel_segments": [("mid_proximal", 1, FLIP_UP), ("mid_distal", 1, FLIP_UP)],   # Nov 24: your test finger's two wheel segments with the deeper 4-turn pockets
    "A_tray_wheels": [("forearm_tray", 1, []), ("tendon_comb", 1, []), ("spool_32", 4, []), ("spool_26", 1, []),
                      ("wheel_v4_20", 8, WHEEL), ("wheel_v4_22", 8, WHEEL), ("wheel_jig_thick", 1, FLIP_UP)],   # Nov 24 combo: plates 4 + 6
    "B_fingers_stand": [("table_stand", 1, [(1, -90)])] + [(n, 1, FLIP_UP) for n in ("index_proximal", "index_middle", "index_distal",
                        "ring_proximal", "ring_middle", "ring_distal", "little_proximal", "little_middle", "little_distal",
                        "thumb_proximal", "thumb_distal", "mid_proximal", "mid_distal")] + [("finger_base", 4, FLIP_UP)],   # plates 3 + 1c + 7
    "H1_palm": [("palm", 1, []), ("back_plate", 1, [])],   # Nov 25: human palm + full-size flat back plate
    "H1b_palm": [("palm", 1, []), ("back_plate", 1, [])],   # Nov 30: right-hand palm + back plate (stop built in); laid out by hand: plate turned 180 deg, nested (see h1b_layout.json)
    "H2_fingers_wheels": [(n, 1, FLIP_UP) for n in ("index_proximal", "index_middle", "index_distal", "ring_proximal", "ring_middle",
                          "ring_distal", "little_proximal", "little_middle", "little_distal", "thumb_proximal", "thumb_distal",
                          "mid_proximal", "mid_distal")] + [("finger_base", 4, FLIP_UP), ("wheel_v4_20", 24, WHEEL),
                          ("wheel_jig_thick", 1, FLIP_UP)],   # Nov 25 (as printed): teardrop tendon channels; middle finger finished on H3; 24 wheels, all 2.0 mm bore (14 needed, 10 spare). Pack with maxw=185 so it sits 35+ mm from every edge
    "H3_middle_finger": [("mid_middle", 1, FLIP_UP), ("finger_base", 1, FLIP_UP), ("thumb_carrier", 1, None)],   # Nov 27: rest of the new middle finger (H2 has its tip and lowest segment) + thumb carrier (supports on the carrier ONLY)
    "M_mount": [("forearm_tray", 1, []), ("tendon_comb", 1, []), ("spool_32", 4, []), ("spool_26", 1, []), ("table_stand", 1, [(1, -90)])],   # Nov 27: plates 4 + 7 on one bed (laid out by hand: tray row, then stand + 2x2 spools + comb)
    "N_stand": [("table_stand", 1, [(1, -90)]), ("tendon_comb", 1, [])],   # + the comb (Krish doesn't have one),   # Dec 3: wide anti-tip base + ESP32 terminal-board standoffs (two hole sets); base down, no supports
    "M4_tray": [("forearm_tray", 1, [])],   # Dec 1: right-hand tray with the cable slits; spools and stand from M3 printed fine
    "7_stand": [("table_stand", 1, [(1, -90)])],   # Nov 21: upright table mount, foot down
    "4_tray": [("forearm_tray", 1, []), ("tendon_comb", 1, []), ("spool_32", 4, []), ("spool_26", 1, [])],
    "4f_horn_fit": [("horn_fit", 1, [])],   # Nov 21: no round horn in the kit; 10-min check that the double-arm horn presses into the new spool slot
    "5_thumb_carrier": [("thumb_carrier", 1, None)],
    "6_wheels": [("wheel", 16, WHEEL), ("wheel_jig", 1, FLIP_UP)],   # closed-hole wheels: 14 for the hand + 2 spare, and the new jig
    "1b_middle_segment": [("mid_middle", 1, FLIP_UP)],   # Nov 21 reprint: 1.5 mm side holes (wheel knot-hole size) for the middle and tip elastics
    "6v4_wheel_test": [("wheel_v4_20", 3, WHEEL), ("wheel_v4_22", 3, WHEEL)],   # no-thread wheels: 2.0 bore (1 dot) vs 2.2 (2 dots); use the deep-seat jig
    "6t_wheel_test": [("wheel", 3, WHEEL), ("wheel_thick", 3, WHEEL), ("wheel_jig_thick", 1, FLIP_UP)],   # A/B: 1.4 vs 2.0 mm lip; both use the deep (2.0) seat
}
SUPPORTS = {"5_thumb_carrier"}  # the only part that needs supports (tree / organic, build plate only)
CARRIER_POSE = [[0.52323, 0.852191, 0.0, 0.0], [0.154434, -0.09482, 0.983443, 0.0], [0.838081, -0.514567, -0.18122, 22.950485], [0.0, 0.0, 0.0, 1.0]]
# thumb carrier: its most stable flat face down (1036 mm2 on the bed, 23 mm tall). The old y90 pose touched the bed
# with ~0 mm2 and floated on supports; this one keeps supports out of the horn recess and nearly off the pivot boss.


def oriented(name, rots):
    m = trimesh.load(os.path.join(PARTS, name + ".stl"))
    if rots is None:
        m.apply_transform(np.array(CARRIER_POSE))
    for ax, deg in (rots or []):
        axis = np.eye(3)[ax]
        m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(deg), axis))
    m.apply_translation(-m.bounds[0])
    return m


def pack(items, maxw=235.0, gap=6.0):
    """Shelf packing, biggest first. items: [(label, mesh)]."""
    items = sorted(items, key=lambda it: -it[1].extents[1] * 1000 - it[1].extents[0])
    x = y = rowh = 0.0; out = []
    for lab, m in items:
        w, h = m.extents[0], m.extents[1]
        if x > 0 and x + w > maxw:
            x = 0.0; y += rowh + gap; rowh = 0.0
        mm = m.copy(); mm.apply_translation([x, y, 0]); out.append((lab, mm))
        x += w + gap; rowh = max(rowh, h)
    allb = np.vstack([m.bounds for _, m in out]); lo, hi = allb.min(0), allb.max(0)
    for _, m in out:
        m.apply_translation([125 - (lo[0] + hi[0]) / 2, 105 - (lo[1] + hi[1]) / 2, 0])
    return out, hi - lo


def write_3mf(path, items, title):
    xml = ['<?xml version="1.0" encoding="UTF-8"?>', '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">',
           f' <metadata name="Title">{title}</metadata>', ' <resources>']
    for i, (lab, m) in enumerate(items, 1):
        xml.append(f'  <object id="{i}" name="{lab}" type="model"><mesh><vertices>')
        xml += [f'<vertex x="{a:.4f}" y="{b:.4f}" z="{c:.4f}"/>' for a, b, c in m.vertices]
        xml.append('</vertices><triangles>')
        xml += [f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in m.faces]
        xml.append('</triangles></mesh></object>')
    xml.append(' </resources>\n <build>')
    xml += [f'  <item objectid="{i}"/>' for i in range(1, len(items) + 1)]
    xml.append(' </build>\n</model>')
    ct = '<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>'
    rels = '<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct); z.writestr("_rels/.rels", rels); z.writestr("3D/3dmodel.model", "\n".join(xml))


if __name__ == "__main__":
    out = sys.argv[1]; ini = sys.argv[2] if len(sys.argv) > 2 else None
    os.makedirs(out, exist_ok=True)
    for plate, spec in PLATES.items():
        items = [(f"{name} {k + 1}" if n > 1 else name, oriented(name, rots)) for name, n, rots in spec for k in range(n)]
        placed, size = pack(items)
        write_3mf(os.path.join(out, f"plate_{plate}.3mf"), placed, f"Robot hand v1 - plate {plate}")
        stl = os.path.join(out, f"plate_{plate}.stl")
        trimesh.util.concatenate([m for _, m in placed]).export(stl)
        line = f"plate {plate}: {len(placed)} parts, {size[0]:.0f} x {size[1]:.0f} mm"
        if ini:
            g = os.path.join(out, f"plate_{plate}.gcode")
            extra = ["--support-material", "--support-material-buildplate-only", "--support-material-style", "organic"] if plate in SUPPORTS else []
            r = subprocess.run(["prusa-slicer", "--export-gcode", "--load", ini, "--dont-arrange"] + extra + ["-o", g, stl], capture_output=True, text=True)
            warn = [l for l in (r.stdout + r.stderr).splitlines() if "support" in l.lower() or "warning" in l.lower() or "error" in l.lower()]
            if os.path.exists(g):
                txt = open(g).read()
                t = re.search(r"estimated printing time \(normal mode\) = (.*)", txt); w = re.search(r"total filament used \[g\] = ([\d.]+)", txt)
                line += f" | {t.group(1) if t else '?'} | {w.group(1) if w else '?'} g"
                os.remove(g)
            line += (" | " + "; ".join(warn)) if warn else ""
        os.remove(stl)
        print(line, flush=True)
