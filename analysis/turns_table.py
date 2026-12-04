import numpy as np, itertools, sys
import model as M
from model import Finger, FIST, PER_TURN, R_EL, FREE
scale = float(sys.argv[1]); M.m = M.m*scale
q = [0.25*i for i in range(1, 10)]
def ev(F100, turns):
    nom = Finger(F100, (1,1,1), turns); weak = Finger(F100, (1,1,1), turns, creep=0.75)
    strain = (np.array(turns)*PER_TURN + R_EL*FIST)/FREE
    if strain.max() > 1.0: return None
    if np.degrees(weak.solve(0, FIST.copy(), up=True)).max() > 3: return None
    th = np.zeros(3)
    for F in np.arange(0, 6.01, 0.1):
        th = nom.solve(F, th)
        if np.all(th >= FIST*0.95): return round(F, 1)
    return None
for F100 in (3, 3.5, 4, 4.5, 5, 6, 7, 8):
    best = None
    for t in itertools.product(q, q, q):
        f = ev(F100, t)
        if f is None: continue
        # prefer the most margin: smallest fist force, then largest middle/tip preload (palm-down, bumps)
        key = (f, -t[1], -t[2])
        if best is None or key < best[0]: best = (key, t, f)
    print(f"mass x{scale} F100 {F100}: " + (f"turns base/mid/tip {best[1]}  fist pull {best[2]} N" if best else "no single-cord design"))
