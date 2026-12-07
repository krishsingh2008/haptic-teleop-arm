# CAD

## v1 hand (current, right hand): `v1/`

| Path | What it is |
|---|---|
| `v1/print/*.3mf` | Print plates for a Bambu P1S, in build order: `H1b` palm + back plate, `T` thumb carrier (tree supports), `H2` fingers + elastic wheels, `H3` middle finger, `M4` servo tray, `N` table stand + tendon comb, `G2` line guide + comb with slits (lines drop in from the top, so you don't have to untie them). PLA, 0.2 mm layers, 4 walls, 25% gyroid |
| `v1/stl/*.stl` | Every part on its own, for reprints. Spools: `spool_32` for the fingers, `spool_26` for the thumb |
| `hand_v1.py` | Parametric source (CadQuery). `python hand_v1.py` rebuilds every part |
| `plates_v1.py` | Lays the parts out on plates and writes the .3mf files |
| `verify_v1.py`, `verify_revG.py` | Geometry checks: tendon paths, screw pilots, servo frames and cable slits, finger clearances |
| `line_guide.py`, `verify_guide.py` | Rail at drum height in front of the index and middle spools, so their lines leave the spool level instead of dragging under it. Slides over the comb posts, held in by the comb |
| `finger_revB.py` … `finger_revG.py` | Finger part generators; each revision builds on the last |

The CAD is drawn left-handed. The palm, back plate, thumb carrier, tray, comb and stand are mirrored on export; fingers, wheels and spools are the same for both hands.

**Hardware:** 6 x MG90S, M2 x 10/12/16 screws, 1.75 mm filament for hinge and anchor pins, 1 mm elastic cord, braided or mono fishing line, ESP32-S3 N16R8 on a screw-terminal board.

## Earlier revisions

`parts/`, `parts_revC/` and the scripts in this folder are rev B and rev C, before the hand was scaled from my own and switched to a right hand. They're kept for the build log.
