"""Quasi-static model of one finger (the test finger: middle digit) mounted upright.
Geometry from finger_revC/revG: tendon bowstrings between mouths 8.1 mm before and 9.5 mm after each pin,
elastic wraps the knuckle on the back at r = 5.2 mm. Masses from the slicer. Units: N, mm, rad, g."""
import numpy as np
from scipy.optimize import minimize

g = 9.81e-3                                  # N per gram
L = np.array([51.61, 28.86, 31.98])          # pin-to-pin (distal: to the tip)
m = np.array([13.2, 7.6, 7.2])               # printed segment + screws/wheels/knots
c = np.array([30.2, 18.9, 18.0])             # CoM from each segment's rear pin
R_EL = 5.2
FREE = np.array([32.3, 22.7, 24.5])          # free elastic length per knuckle
PER_TURN = 14.5
FIST = np.radians([90, 95, 80])
MAXJ = np.radians([100, 105, 90])            # hard stops (segments touch)
# tendon mouths: parent exit (-8.1, y_a), child entry (9.5, y_b) relative to the pin
ya = np.array([-5.5, -4.66, -3.78]); yb = np.array([-5.5, -4.17, -3.5])

def tendon_len(th):
    s = 0
    for j in range(3):
        A = np.array([-8.1, ya[j]]); x, y = 9.5, yb[j]
        B = np.array([x*np.cos(th[j]) + y*np.sin(th[j]), -x*np.sin(th[j]) + y*np.cos(th[j])])
        s += np.linalg.norm(B - A)
    return s
L0 = tendon_len(np.zeros(3))

def arms(th, h=1e-5):
    a = np.zeros(3)
    for j in range(3):
        d = np.zeros(3); d[j] = h
        a[j] = -(tendon_len(th + d) - tendon_len(th - d)) / (2*h)
    return a

def gravity_torque(th, up=True):
    """closing-positive gravity torque about each knuckle. up: finger points up, flexes toward a horizontal
    direction. Otherwise palm-down: finger horizontal, flexion points down."""
    phi = np.cumsum(th)                       # each segment's angle from the base axis
    if up:   # base axis = +Y (up); flexion rotates toward +X (forward/palm side)
        d = np.stack([np.sin(phi), np.cos(phi)], 1)
    else:    # base axis = +X horizontal, palm faces down (-Y): flexion rotates toward -Y
        d = np.stack([np.cos(phi), -np.sin(phi)], 1)
    joint = np.zeros((4, 2))
    for k in range(3): joint[k+1] = joint[k] + L[k]*d[k]
    com = joint[:3] + c[:, None]*d
    t = np.zeros(3)
    for j in range(3):
        for k in range(j, 3):
            r = com[k] - joint[j]
            # weight acts in -Y. Torque that rotates toward flexion: flexion direction is "toward palm"
            # up: palm side = +X side, so a weight forward of the joint (r_x > 0) closes it
            # down: palm side = -Y; flexion = clockwise in this frame; weight at r_x > 0 closes it
            t[j] += m[k]*g*r[0]
    return t

class Finger:
    def __init__(s, F100=2.0, strands=(1, 1, 1), turns=(0.75, 0.5, 0.5), mu_line=0.25, mu_pin=0.3, creep=1.0):
        s.k = F100*np.array(strands)/FREE*creep          # N per mm of stretch
        s.pre = np.array(turns)*PER_TURN
        s.mu, s.mp = mu_line, mu_pin
    def el_tension(s, th): return s.k*(s.pre + R_EL*th)
    def el_torque(s, th): return s.el_tension(th)*R_EL   # opening
    def line_tension(s, F, th):
        """tension reaching each knuckle when pulling (capstan loss at each upstream joint's mouths)"""
        t = np.empty(3); f = F
        for j in range(3):
            t[j] = f; f = f*np.exp(-s.mu*th[j])
        return t
    def net_close(s, F, th, up=True):
        """net closing torque at each joint, before hinge friction"""
        return s.line_tension(F, th)*arms(th) + gravity_torque(th, up) - s.el_torque(th)
    def pin_fric(s, F, th):
        return s.mp*0.95*(s.line_tension(F, th) + s.el_tension(th))  # pin r 0.95, load ~ the two cords

    def solve(s, F, th0, up=True):
        """quasi-static: move each joint while its net torque beats friction, inside the stops"""
        th = th0.copy()
        for _ in range(4000):
            n = s.net_close(F, th, up); f = s.pin_fric(F, th)
            step = np.where(n > f, n - f, np.where(n < -f, n + f, 0.0))
            step = np.where((th <= 0) & (step < 0), 0, step); step = np.where((th >= MAXJ) & (step > 0), 0, step)
            if np.max(np.abs(step)) < 1e-4: break
            th = np.clip(th + 0.002*step, 0, MAXJ)
        return th
