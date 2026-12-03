"""
ME 696 magnetic robot actuation stage - STL generator.
All units mm. Run:  python3 make_stage.py   -> writes STLs into ./stl/

Key assumptions (check against your real parts, then edit and re-run):
  * All three servos are "standard size" (DS3225MG style): body 40 x 20 mm,
    mounting ears with holes 49.5 x 10 mm apart, ear plane 28 mm above the
    servo bottom, case height 40.5 mm, output shaft ~9.8 mm off body center.
  * Round aluminium horn: <= 25.4 mm diameter, outer face ~7 mm above the
    servo case top. Printed parts have a 2 mm deep centering recess for it;
    drill the screw holes using the horn itself as a template.
  * N52 cube magnet 19.05 mm.
"""
import numpy as np, struct, os, math
from scipy.spatial import Delaunay
from matplotlib.path import Path

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
os.makedirs(OUT, exist_ok=True)

# ----------------------------------------------------------- parameters
CLR = 0.3            # sliding / fit clearance
SERVO_L, SERVO_W = 40.0, 20.0
EAR_DX, EAR_DY = 49.5, 10.0      # ear hole spacing (along L, across W)
EAR_Z = 28.0                     # ear plane height above servo bottom
CASE_H = 40.5
SHAFT_OFF = 9.8                  # shaft offset from body center along L
HORN_D = 25.4                    # recess diameter for horn
HORN_H = 7.0                     # horn outer face above case top
EAR_HOLE = 4.5
M3 = 3.4
MAG = 19.05
MOD = 1.0                        # gear module
Z_PINION = 40
PA = math.radians(20)
BACKLASH = 0.1

# ----------------------------------------------------------- 2D helpers
def area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)

def orient(P, ccw=True):
    P = np.asarray(P, float)
    if (area(P) > 0) != ccw:
        P = P[::-1]
    return P

def rect(x0, y0, x1, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)

def circle(cx, cy, r, n=None):
    n = n or max(24, int(2 * math.pi * r / 0.5))
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[cx + r * np.cos(t), cy + r * np.sin(t)]

def slot(cx, cy, r, half_len, n=16):
    """capsule along u"""
    a1 = np.linspace(-math.pi / 2, math.pi / 2, n)
    a2 = np.linspace(math.pi / 2, 3 * math.pi / 2, n)
    right = np.c_[cx + half_len + r * np.cos(a1), cy + r * np.sin(a1)]
    left = np.c_[cx - half_len + r * np.cos(a2), cy + r * np.sin(a2)]
    return np.vstack([right, left])

def hexagon(cx, cy, flats):
    R = flats / math.sqrt(3)
    t = np.arange(6) * math.pi / 3
    return np.c_[cx + R * np.cos(t), cy + R * np.sin(t)]

def subdivide(P, maxlen):
    out = []
    for i in range(len(P)):
        a, b = P[i], P[(i + 1) % len(P)]
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / maxlen)))
        for k in range(n):
            out.append(a + (b - a) * k / n)
    return np.array(out)

def gear_profile(m, z, pa=PA, backlash=BACKLASH, n=10):
    rp = m * z / 2; rb = rp * math.cos(pa); ra = rp + m; rf = rp - 1.25 * m
    inv = lambda a: math.tan(a) - a
    psi = (math.pi * m / 2 - backlash) / (2 * rp)
    def theta(r):
        r = max(r, rb)
        return psi + inv(pa) - inv(math.acos(rb / r))
    rs = np.linspace(max(rf, 0), ra, n)
    pts = []
    for k in range(z):
        c = 2 * math.pi * k / z
        for r in rs:                                   # rising flank
            a = c - theta(r); pts.append((r * math.cos(a), r * math.sin(a)))
        for a in np.linspace(c - theta(ra), c + theta(ra), 4)[1:-1]:
            pts.append((ra * math.cos(a), ra * math.sin(a)))
        for r in rs[::-1]:                             # falling flank
            a = c + theta(r); pts.append((r * math.cos(a), r * math.sin(a)))
        c2 = 2 * math.pi * (k + 1) / z
        for a in np.linspace(c + theta(rf), c2 - theta(rf), 5)[1:-1]:
            pts.append((rf * math.cos(a), rf * math.sin(a)))
    return np.array(pts)

def rack_profile(x0, x1, y_pitch, y_back, m=MOD, pa=PA, backlash=BACKLASH):
    """teeth point toward -y, body toward +y"""
    p = math.pi * m; s = p / 2 - backlash
    yt, yr = y_pitch - m, y_pitch + 1.25 * m
    ht = s / 2 - m * math.tan(pa); hr = s / 2 + 1.25 * m * math.tan(pa)
    pts = [(x0, yr)]
    xc = x0 + p / 2
    while xc + hr <= x1:
        pts += [(xc - hr, yr), (xc - ht, yt), (xc + ht, yt), (xc + hr, yr)]
        xc += p
    pts += [(x1, yr), (x1, y_back), (x0, y_back)]
    return np.array(pts)

# ----------------------------------------------------------- 3D prisms
def tri_cap(outer, holes):
    loops = [outer] + holes
    pts = np.vstack(loops)
    tri = Delaunay(pts).simplices
    cen = pts[tri].mean(axis=1)
    keep = Path(outer).contains_points(cen)
    for h in holes:
        keep &= ~Path(h).contains_points(cen)
    tri = tri[keep]
    # fix orientation to CCW
    a = pts[tri]
    cr = (a[:, 1, 0] - a[:, 0, 0]) * (a[:, 2, 1] - a[:, 0, 1]) - (a[:, 1, 1] - a[:, 0, 1]) * (a[:, 2, 0] - a[:, 0, 0])
    tri[cr < 0] = tri[cr < 0][:, [0, 2, 1]]
    tri = tri[np.abs(cr) > 1e-12]
    # boundary check
    from collections import Counter
    E = Counter()
    for t in tri:
        for i in range(3):
            e = tuple(sorted((t[i], t[(i + 1) % 3]))); E[e] += 1
    off = 0; bset = set()
    for L in loops:
        n = len(L)
        for i in range(n):
            bset.add(tuple(sorted((off + i, off + (i + 1) % n))))
        off += n
    for e, c in E.items():
        if (e in bset and c != 1) or (e not in bset and c != 2):
            raise RuntimeError("cap triangulation failed")
    for e in bset:
        if E.get(e, 0) != 1:
            raise RuntimeError("cap boundary edge missing")
    return pts, tri

def to3d(uv, w, axis):
    u, v = uv[..., 0], uv[..., 1]
    W = np.full_like(u, w)
    if axis == 'z': return np.stack([u, v, W], -1)
    if axis == 'x': return np.stack([W, u, v], -1)
    if axis == 'y': return np.stack([v, W, u], -1)

def prism(outer, holes=(), axis='z', w0=0.0, w1=1.0, maxlen=0.6):
    outer = subdivide(orient(outer, True), maxlen)
    holes = [subdivide(orient(h, False), maxlen) for h in holes]
    for attempt in range(4):
        try:
            pts, tri = tri_cap(outer, holes); break
        except RuntimeError:
            maxlen *= 0.5
            outer = subdivide(outer, maxlen); holes = [subdivide(h, maxlen) for h in holes]
    else:
        raise RuntimeError("triangulation failed")
    T = []
    top = to3d(pts[tri], w1, axis); bot = to3d(pts[tri][:, ::-1], w0, axis)
    T += [top, bot]
    for L in [outer] + holes:
        q = np.roll(L, -1, axis=0)
        p0, q0, q1, p1 = to3d(L, w0, axis), to3d(q, w0, axis), to3d(q, w1, axis), to3d(L, w1, axis)
        T.append(np.stack([p0, q0, q1], 1)); T.append(np.stack([p0, q1, p1], 1))
    return np.concatenate(T)

def write_stl(name, tris):
    tris = np.asarray(tris, np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)
    path = os.path.join(OUT, name)
    with open(path, 'wb') as f:
        f.write(b'ME696 magnet stage'.ljust(80, b' ')); f.write(struct.pack('<I', len(tris)))
        data = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        data['n'] = n; data['v'] = tris; f.write(data.tobytes())
    return path

def drop(T):
    T = T.copy(); T[..., 2] -= T[..., 2].min(); return T

def rotz(T, deg):
    a = math.radians(deg); R = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    return T @ R.T

# ============================================================ GLOBAL LAYOUT
# Base top z=5, dovetail rail top z=36, carriage z 30.3..38.3
# X servo hangs inverted at carriage (-32, 33), shaft down -> pinion at z~14.8..20.8
# Yaw servo upright at carriage (25,-28), shaft (yaw axis) at carriage x=15.2
BASE_X = 110.0; BASE_Y0, BASE_Y1 = -45.0, 65.0; BASE_T = 5.0
RISER_W = 12.0; RAIL_Z0, RAIL_Z1 = 30.0, 36.0; RAIL_BOT, RAIL_TOP = 12.0, 20.0
CAR_Z0, CAR_T = 30.3, 8.0
CAR_X0, CAR_X1, CAR_Y0, CAR_Y1 = -64.0, 58.0, -45.0, 50.0
XS_C = (-32.0, 33.0)       # X servo body center (carriage coords)
YS_C = (25.0, -28.0)       # yaw servo body center
XS_SHAFT_X = XS_C[0] + SHAFT_OFF    # shaft toward +x end
YAW_X = YS_C[0] - SHAFT_OFF         # yaw shaft toward -x end -> x = 15.2
RP = MOD * Z_PINION / 2
RACK_PITCH_Y = XS_C[1] + RP + 0.15  # +0.15 mm extra centre distance for print tolerance
RACK_X0, RACK_X1, RACK_BACK = -90.0, 40.0, 62.0

parts = {}

# ---------------------------------------------------------------- 1 BASE
def base():
    T = []
    holes = [circle(sx * (BASE_X - 8), sy, 2.25) for sx in (-1, 1) for sy in (BASE_Y0 + 8, BASE_Y1 - 8)]
    T.append(prism(rect(-BASE_X, BASE_Y0, BASE_X, BASE_Y1), holes, 'z', 0, BASE_T))
    T.append(prism(rect(-BASE_X, -RISER_W / 2, BASE_X, RISER_W / 2), (), 'z', BASE_T - 0.5, RAIL_Z0))
    s = (RAIL_TOP - RAIL_BOT) / 2 / (RAIL_Z1 - RAIL_Z0)
    z0 = RAIL_Z0 - 0.5; hb = RAIL_BOT / 2 - s * 0.5
    dov = np.array([[-hb, z0], [hb, z0], [RAIL_TOP / 2, RAIL_Z1], [-RAIL_TOP / 2, RAIL_Z1]])
    T.append(prism(dov, (), 'x', -BASE_X, BASE_X))
    T.append(prism(rack_profile(RACK_X0, RACK_X1, RACK_PITCH_Y, RACK_BACK), (), 'z', BASE_T - 0.5, 27.0, maxlen=0.4))
    return np.concatenate(T)

# ---------------------------------------------------------------- 2 CARRIAGE
def servo_cut(cx, cy):
    """through-cut for a servo body (long axis along x) + 4 ear slots"""
    h = [rect(cx - SERVO_L / 2 - CLR, cy - SERVO_W / 2 - CLR, cx + SERVO_L / 2 + CLR, cy + SERVO_W / 2 + CLR)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            h.append(slot(cx + sx * EAR_DX / 2, cy + sy * EAR_DY / 2, EAR_HOLE / 2, 1.0))
    return h

def carriage():
    z0, z1 = CAR_Z0, CAR_Z0 + CAR_T
    T = []
    # centre strip with female dovetail, extruded along x
    s = (RAIL_TOP - RAIL_BOT) / 2 / (RAIL_Z1 - RAIL_Z0)
    wb = RAIL_BOT / 2 + s * (z0 - RAIL_Z0) + CLR       # half width at carriage bottom
    wt = RAIL_TOP / 2 + CLR                            # half width at ceiling
    zc = RAIL_Z1                                       # ceiling rests on rail top
    prof = np.array([[-14, z0], [-wb, z0], [-wt, zc], [wt, zc], [wb, z0], [14, z0], [14, z1], [-14, z1]])
    T.append(prism(prof, (), 'x', CAR_X0, CAR_X1))
    # side wings (z extrusion) with servo cut-outs
    T.append(prism(rect(CAR_X0, 13.5, CAR_X1, CAR_Y1), servo_cut(*XS_C), 'z', z0, z1))
    T.append(prism(rect(CAR_X0, CAR_Y0, CAR_X1, -13.5), servo_cut(*YS_C), 'z', z0, z1))
    return np.concatenate(T)

# ---------------------------------------------------------------- 3 PINION
def pinion():
    g = gear_profile(MOD, Z_PINION)
    return np.concatenate([prism(g, [circle(0, 0, 3.0)], 'z', 0, 4, maxlen=0.4),
                           prism(g, [circle(0, 0, HORN_D / 2)], 'z', 4, 6, maxlen=0.4)])

# ---------------------------------------------------------------- 4 YAW HUB (local z=0 at hub bottom)
HUB_R, HUB_H, HUB_BOLT_R = 22.0, 14.0, 17.5
hub_bolts = [(HUB_BOLT_R * math.cos(math.radians(a)), HUB_BOLT_R * math.sin(math.radians(a))) for a in (90, 210, 330)]
def hub():
    nuts = [hexagon(x, y, 5.8) for x, y in hub_bolts]
    return np.concatenate([
        prism(circle(0, 0, HUB_R), [circle(0, 0, HORN_D / 2)] + nuts, 'z', 0, 2),
        prism(circle(0, 0, HUB_R), [circle(0, 0, 4.0)] + nuts, 'z', 2, 2.6),
        prism(circle(0, 0, HUB_R), [circle(0, 0, 4.0)] + [circle(x, y, M3 / 2) for x, y in hub_bolts], 'z', 2.6, HUB_H)])

# ---------------------------------------------------------------- 5 HEAD BRACKET (local origin = yaw axis, z=0 at arm bottom)
ARM_T = 6.0
SPIN_Z = 30.0                 # spin axis height above arm bottom (global z = 70 + 30 = 100)
WALL_Y0 = -61.2; WALL_T = 6.0 # wall occupies y in [-61.2, -55.2]; servo ears bolt to its +y face
CS_CX = -SHAFT_OFF            # continuous servo body centre x (so its shaft sits on the yaw axis)
WALL_X0, WALL_X1, WALL_H = -40.0, 20.0, 44.0
def bracket():
    T = []
    bolt_holes = [circle(x, y, M3 / 2) for x, y in hub_bolts]
    # hub disc + centre access hole
    T.append(prism(circle(0, 0, HUB_R), [circle(0, 0, 4.0)] + bolt_holes, 'z', 0, ARM_T))
    # spine from hub to wall (keeps clear of centre hole; contains two bolt holes fully)
    spine_holes = [h for (x, y), h in zip(hub_bolts, bolt_holes) if y < -6]
    T.append(prism(rect(-21, WALL_Y0, 21, -6), spine_holes, 'z', 0, ARM_T))
    # foot under the full wall width
    T.append(prism(rect(WALL_X0, WALL_Y0, WALL_X1, WALL_Y0 + 16), (), 'z', 0, ARM_T))
    # wall, profile in (z, x), extruded along y
    zc = SPIN_Z
    cut = rect(zc - SERVO_W / 2 - CLR, CS_CX - SERVO_L / 2 - CLR, zc + SERVO_W / 2 + CLR, CS_CX + SERVO_L / 2 + CLR)
    ears = [circle(zc + sz * EAR_DY / 2, CS_CX + sx * EAR_DX / 2, EAR_HOLE / 2) for sx in (-1, 1) for sz in (-1, 1)]
    T.append(prism(rect(0, WALL_X0, WALL_H, WALL_X1), [cut] + ears, 'y', WALL_Y0, WALL_Y0 + WALL_T))
    # gussets on +y side at the wall ends, profile in (y,z) extruded along x
    g = np.array([[WALL_Y0 + WALL_T - 0.5, ARM_T - 0.5], [WALL_Y0 + WALL_T + 16, ARM_T - 0.5], [WALL_Y0 + WALL_T - 0.5, 24]])
    T.append(prism(g, (), 'x', WALL_X0, WALL_X0 + 3))
    T.append(prism(g, (), 'x', WALL_X1 - 3, WALL_X1))
    return np.concatenate(T)

# ---------------------------------------------------------------- 6 MAGNET HOLDER (local z = spin axis)
FL_R, FL_BOLT_R = 22.0, 18.5
fl_bolts = [(FL_BOLT_R * math.cos(math.radians(a)), FL_BOLT_R * math.sin(math.radians(a))) for a in (0, 90, 180, 270)]
TUBE_L = 14.0
def holder():
    return np.concatenate([
        prism(circle(0, 0, 20), [circle(0, 0, HORN_D / 2)], 'z', 0, 2),
        prism(circle(0, 0, 20), [], 'z', 2, 4),
        prism(circle(0, 0, 15), [circle(0, 0, 11)], 'z', 3.5, 4 + TUBE_L + 0.5),
        prism(circle(0, 0, FL_R), [circle(0, 0, 11)] + [circle(x, y, M3 / 2) for x, y in fl_bolts], 'z', 4 + TUBE_L, 8 + TUBE_L)])

POCKET = MAG + 0.3; CUP_WALL = 2.4
def cup():
    o = POCKET / 2 + CUP_WALL
    return np.concatenate([
        prism(circle(0, 0, FL_R), [circle(x, y, M3 / 2) for x, y in fl_bolts], 'z', 0, 4),
        prism(rect(-o, -o, o, o), [], 'z', 3.5, 6),
        prism(rect(-o, -o, o, o), [rect(-POCKET / 2, -POCKET / 2, POCKET / 2, POCKET / 2)], 'z', 6, 6 + POCKET)])

# ---------------------------------------------------------------- 7 BRIDGE (frame, legs, spacers)
LEG_XY = [(x, y) for x in (-45.0, 85.0) for y in (-133.0, 75.0)]
FRAME = (-55.0, -141.0, 95.0, 83.0); FRAME_T = 6.0
POCKET_RECT = (-50.0, -63.0, 90.0, 7.0); POCKET_D = 2.0   # 140 x 70 sheet, 2 mm (acrylic)
WINDOW = (-45.0, -58.0, 85.0, 2.0)
LEG_H = 126.0; LEG_S = 16.0; PIN_R, PIN_H = 2.5, 4.0
def frame():
    pins = [circle(x, y, PIN_R + 0.2) for x, y in LEG_XY]
    return np.concatenate([
        prism(rect(*FRAME), [rect(*WINDOW)] + pins, 'z', 0, FRAME_T - POCKET_D),
        prism(rect(*FRAME), [rect(*POCKET_RECT)] + pins, 'z', FRAME_T - POCKET_D, FRAME_T)])
def leg():
    s = LEG_S / 2
    return np.concatenate([prism(rect(-15, -15, 15, 15), [], 'z', 0, 5),
                           prism(rect(-s, -s, s, s), [], 'z', 4.5, LEG_H),
                           prism(circle(0, 0, PIN_R), [], 'z', LEG_H - 0.5, LEG_H + PIN_H)])
SPACER_H = 10.0
def spacer():
    s = LEG_S / 2
    return np.concatenate([prism(rect(-s, -s, s, s), [circle(0, 0, PIN_R + 0.2)], 'z', 0, PIN_H + 0.5),
                           prism(rect(-s, -s, s, s), [], 'z', PIN_H + 0.5, SPACER_H),
                           prism(circle(0, 0, PIN_R), [], 'z', SPACER_H - 0.5, SPACER_H + PIN_H)])

# ============================================================ BUILD
if __name__ == "__main__":
    P = {
        "01_base_rail_rack.stl": base(),
        "02_carriage.stl": carriage(),
        "03_pinion_m1_z40.stl": pinion(),
        "04_yaw_hub.stl": hub(),
        "05_head_bracket.stl": bracket(),
        "06_magnet_holder.stl": holder(),
        "07_magnet_cup.stl": cup(),
        "08_bridge_frame.stl": frame(),
        "09_bridge_leg_x4.stl": leg(),
        "10_spacer_10mm_x8.stl": spacer(),
    }
    np.save(os.path.join(OUT, "_parts.npy"), np.array([0]))
    for k, T in P.items():
        write_stl(k, drop(T))
        ext = T.reshape(-1, 3); print(f"{k:28s} {len(T):7d} tris  size {np.ptp(ext,0).round(1)}")
    import pickle
    pickle.dump(P, open(os.path.join(OUT, "_parts.pkl"), "wb"))
