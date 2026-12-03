"""
ME 696 magnet stage, SIMPLE VERSION (v2). All units mm.
Run: python3 make_stage_v2.py  -> STLs in ./stl_v2/

Servo and horn dimensions were measured from the team's own STL models:
  Servo (all 3 identical): body 40.2 x 20.4, case height 40.4, ear bottom face 28.0 above
  servo bottom, ears 3.2 thick, ear holes D4.55 at 49.66 x 10.04, a 2 mm rib on the ear
  centre line, shaft 10.0 off body centre, horn face 7.4 above case top.
  Horn: single-arm clamp horn, hub D14.8, arm 8 wide, tip 28 from shaft,
  tapped (D2.5) holes at 20 and 24 mm from the shaft.
"""
import numpy as np, math, os, pickle
import make_stage as M          # re-use the 2D/3D helpers
from make_stage import rect, circle, slot, prism, write_stl, drop, gear_profile, rack_profile

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl_v2")
os.makedirs(OUT, exist_ok=True)

# ---------------- measured servo / horn
SL, SW, SH = 40.2, 20.4, 40.4
EAR_BOT, EAR_TOP = 28.0, 31.2
EAR_DX, EAR_DY, EAR_D = 49.66, 10.04, 4.7
SHAFT = 10.0
HORN_FACE = 7.4               # above case top
HUB_R, ARM_HW, TIP_C = 7.4, 4.0, 24.0
HORN_HOLES = (20.0, 24.0)
HORN_SCREW_R = 3.5            # D7 clearance/access for the horn's centre screw head (horn counterbore D6.5)
CLR = 0.3; M3 = 3.4
MAG = 19.05

HORN_FILLET = 10.5            # measured: hub-to-arm blend radius on the real horn
def horn_outline(c=0.25, n=48):
    """horn top outline (shaft at origin, arm along +u) grown by clearance c, with the hub-arm fillets"""
    R, h, tc = HUB_R + c, ARM_HW + c, TIP_C
    fx, fy = 10.5, ARM_HW + HORN_FILLET          # fillet centres (fx, +/-fy); offset curves share centres
    rf = HORN_FILLET - c
    pts = [(fx, -h), (tc, -h)]
    for t in np.linspace(-math.pi / 2, math.pi / 2, n // 2)[1:-1]:
        pts.append((tc + h * math.cos(t), h * math.sin(t)))
    pts += [(tc, h), (fx, h)]
    a_up = math.atan2(-fy, -fx)                   # from upper fillet centre toward hub centre
    for t in np.linspace(-math.pi / 2, a_up, 14)[1:]:
        pts.append((fx + rf * math.cos(t), fy + rf * math.sin(t)))
    a0 = math.atan2(fy, fx)
    for t in np.linspace(a0, 2 * math.pi - a0, n)[1:-1]:
        pts.append((R * math.cos(t), R * math.sin(t)))
    a_lo = math.atan2(fy, -fx)
    for t in np.linspace(a_lo, math.pi / 2, 14)[:-1]:
        pts.append((fx + rf * math.cos(t), -fy + rf * math.sin(t)))
    return np.array(pts)

def blob_outline(R, h, tc, n=48):
    """circle R + bar half-width h to a rounded tip centred at tc (for plates around the horn)"""
    xi = math.sqrt(R * R - h * h); a0 = math.atan2(h, xi)
    pts = [(xi, -h), (tc, -h)]
    for t in np.linspace(-math.pi / 2, math.pi / 2, n // 2)[1:-1]:
        pts.append((tc + h * math.cos(t), h * math.sin(t)))
    pts += [(tc, h), (xi, h)]
    for t in np.linspace(a0, 2 * math.pi - a0, n)[1:-1]:
        pts.append((R * math.cos(t), R * math.sin(t)))
    return np.array(pts)

def rot2(P, deg):
    a = math.radians(deg); R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.asarray(P) @ R.T

def servo_cut(cx, cy, rib=False, ext_neg=0.0):
    """body cut-out (long axis x) + ear holes; optional rib slots and extension at -x end for the cable"""
    x0, x1 = cx - SL / 2 - CLR - ext_neg, cx + SL / 2 + CLR
    y0, y1 = cy - SW / 2 - CLR, cy + SW / 2 + CLR
    if rib:
        e = SL / 2 + 6.5; w = 1.4
        body = np.array([[x0, y0], [x1, y0], [x1, cy - w], [cx + e, cy - w], [cx + e, cy + w], [x1, cy + w],
                         [x1, y1], [x0, y1], [x0, cy + w], [cx - e, cy + w], [cx - e, cy - w], [x0, cy - w]])
    else:
        body = rect(x0, y0, x1, y1)
    holes = [body]
    for sx in (-1, 1):
        for sy in (-1, 1):
            holes.append(circle(cx + sx * EAR_DX / 2, cy + sy * EAR_DY / 2, EAR_D / 2))
    return holes

# ---------------- layout (global, carriage at centre of travel)
BASE_X, BASE_Y0, BASE_Y1, BASE_T = 100.0, -45.0, 90.0, 5.0
RISER_W = 12.0
RAIL_Z0, RAIL_Z1, RAIL_BOT, RAIL_TOP = 22.0, 28.0, 12.0, 20.0
CAR_Z0, CAR_T = 22.3, 8.0
CAR_TOP = CAR_Z0 + CAR_T                     # 30.3
CAR_X0, CAR_X1, CAR_Y0, CAR_Y1 = -62.0, 57.0, -45.0, 62.0
XS = (-32.0, 45.0)                            # drive servo body centre (hangs upside-down)
YS = (25.0, -28.0)                            # steering servo body centre (in pedestal)
PED_H = 16.0                                  # pedestal top above carriage top
PED_TOP = CAR_TOP + PED_H                     # 46.3
GEAR_X = XS[0] + SHAFT                        # -22
YAW = (YS[0] - SHAFT, YS[1])                  # (15, -28)

# drive side heights
X_FACE = CAR_TOP - (SH - EAR_TOP)             # shaft face (pointing down) 21.1
X_HORN = X_FACE - HORN_FACE                   # horn outer face 13.7
GEAR_T = 6.0; POCKET = 2.0
GEAR_TOPZ = X_HORN + POCKET                   # 15.7
GEAR_BOTZ = GEAR_TOPZ - GEAR_T                # 9.7
X_SERVO_TOP = CAR_TOP + EAR_TOP               # 61.5
# steering side
Y_CASE_TOP = PED_TOP + (SH - EAR_BOT)         # 58.7
Y_HORN = Y_CASE_TOP + HORN_FACE               # 66.1
BRK_Z = Y_HORN - POCKET                       # 64.1  bracket bottom
Z_GEAR = 64
RP = Z_GEAR / 2.0
RACK_PITCH_Y = XS[1] + RP + 0.15
RACK_X0, RACK_X1 = -74.0, 36.0

# ---------------- 1 TRACK
def track():
    T = []
    holes = [circle(sx * (BASE_X - 8), sy, 2.25) for sx in (-1, 1) for sy in (BASE_Y0 + 8, BASE_Y1 - 8)]
    T.append(prism(rect(-BASE_X, BASE_Y0, BASE_X, BASE_Y1), holes, 'z', 0, BASE_T))
    T.append(prism(rect(-BASE_X, -RISER_W / 2, BASE_X, RISER_W / 2), (), 'z', BASE_T - 0.5, RAIL_Z0))
    s = (RAIL_TOP - RAIL_BOT) / 2 / (RAIL_Z1 - RAIL_Z0)
    z0 = RAIL_Z0 - 0.5; hb = RAIL_BOT / 2 - s * 0.5
    T.append(prism(np.array([[-hb, z0], [hb, z0], [RAIL_TOP / 2, RAIL_Z1], [-RAIL_TOP / 2, RAIL_Z1]]), (), 'x', -BASE_X, BASE_X))
    T.append(prism(rack_profile(RACK_X0, RACK_X1, RACK_PITCH_Y, RACK_PITCH_Y + 9.0), (), 'z', BASE_T - 0.5, 20.0, maxlen=0.4))
    return np.concatenate(T)

# ---------------- 2 CART
def cart():
    z0, z1 = CAR_Z0, CAR_TOP
    s = (RAIL_TOP - RAIL_BOT) / 2 / (RAIL_Z1 - RAIL_Z0)
    wb = RAIL_BOT / 2 + s * (z0 - RAIL_Z0) + CLR; wt = RAIL_TOP / 2 + CLR
    prof = np.array([[-14, z0], [-wb, z0], [-wt, RAIL_Z1], [wt, RAIL_Z1], [wb, z0], [14, z0], [14, z1], [-14, z1]])
    T = [prism(prof, (), 'x', CAR_X0, CAR_X1)]
    T.append(prism(rect(CAR_X0, 13.5, CAR_X1, CAR_Y1), servo_cut(*XS, rib=True), 'z', z0, z1))
    # -y wing: the steering-servo opening (body + cable slot) runs out to the -y edge,
    # so the servo slides in sideways with its cable already attached
    cx, cy = YS; hw = SW / 2 + 0.2
    bx0 = cx - SL / 2 - CLR; bx1 = cx + SL / 2 + CLR; cab0 = bx0 - 7.0   # 7 mm notch for the wire grommet; cable bends down through it
    yopen = cy + SW / 2 + CLR                     # inner edge of the opening
    wing = np.array([[CAR_X0, CAR_Y0], [cab0, CAR_Y0], [cab0, yopen], [bx1, yopen], [bx1, CAR_Y0],
                     [CAR_X1, CAR_Y0], [CAR_X1, -13.5], [CAR_X0, -13.5]])
    T.append(prism(wing, (), 'z', z0, z1))
    # pedestal: full wall on +y side, two end pillars on -y side (gap between them = slide-in path)
    px0, px1 = cx - 34, cx + 30
    T.append(prism(rect(px0, cy + hw, px1, cy + hw + 3), (), 'z', z1 - 0.5, PED_TOP - 4))
    T.append(prism(rect(px0, cy - hw - 3, cab0, cy - hw), (), 'z', z1 - 0.5, PED_TOP - 4))   # pillar on solid plate
    T.append(prism(rect(bx1, cy - hw - 3, px1, cy - hw), (), 'z', z1 - 0.5, PED_TOP - 4))
    # top plate = two ear pads (with screw holes) joined by the +y strip; open toward -y between the pads
    top = np.array([[px0, cy - hw - 3], [bx0, cy - hw - 3], [bx0, cy + SW / 2 + CLR], [bx1, cy + SW / 2 + CLR],
                    [bx1, cy - hw - 3], [px1, cy - hw - 3], [px1, cy + hw + 3], [px0, cy + hw + 3]])
    ears = [circle(cx + sx * EAR_DX / 2, cy + sy * EAR_DY / 2, EAR_D / 2) for sx in (-1, 1) for sy in (-1, 1)]
    T.append(prism(top, ears, 'z', PED_TOP - 4, PED_TOP))
    return np.concatenate(T)

# ---------------- 3 GEAR (pocket side = top in print = faces the servo)
def gear():
    g = gear_profile(1.0, Z_GEAR)
    holes = [circle(r, 0, M3 / 2) for r in HORN_HOLES]
    return np.concatenate([prism(g, holes + [circle(0, 0, HORN_SCREW_R)], 'z', 0, GEAR_T - POCKET, maxlen=0.4),
                           prism(g, [horn_outline()], 'z', GEAR_T - POCKET, GEAR_T, maxlen=0.4)])

# ---------------- 4 HEAD BRACKET  (local: yaw axis at origin, z=0 = bracket bottom, horn arm along -y)
ARM_T = 6.0; WALL_T = 6.0
SPIN_Z = ARM_T + 34.0          # 40: horn sweep r=28 + holder plate r=31 clears the arm
HOLDER_TO_MAG = 40.1           # servo shaft face -> magnet centre
WALL_Y0 = -(WALL_T + (SH - EAR_BOT) + HOLDER_TO_MAG)   # -58.5
CS_X = -SHAFT                  # continuous servo body centre x (shaft on yaw axis)
WALL_X0, WALL_X1, WALL_H = -41.0, 21.0, 55.0
def bracket():
    T = []
    pocket = rot2(horn_outline(), -90)               # arm toward -y
    screw = [circle(0, -r, M3 / 2) for r in HORN_HOLES]
    T.append(prism(rect(-14, WALL_Y0, 14, 11), [pocket], 'z', 0, POCKET))
    T.append(prism(rect(-14, WALL_Y0, 14, 11), screw + [circle(0, 0, M3 / 2)], 'z', POCKET, ARM_T))   # D3.4 centre screw hole
    T.append(prism(rect(WALL_X0, WALL_Y0, WALL_X1, WALL_Y0 + WALL_T + 17), (), "z", 0, ARM_T))
    zc = SPIN_Z
    s0 = zc - SW / 2 - CLR; c0 = CS_X - SL / 2 - CLR; c1 = CS_X + SL / 2 + CLR
    wall = np.array([[0, WALL_X0], [0, WALL_X1], [WALL_H, WALL_X1], [WALL_H, c1], [s0, c1],
                     [s0, c0], [WALL_H, c0], [WALL_H, WALL_X0]])     # (z, x): U-slot open at the top
    ears = [circle(zc + sz * EAR_DY / 2, CS_X + sx * EAR_DX / 2, EAR_D / 2) for sx in (-1, 1) for sz in (-1, 1)]
    T.append(prism(wall, ears, 'y', WALL_Y0, WALL_Y0 + WALL_T))
    g = np.array([[WALL_Y0 + WALL_T - 0.5, ARM_T - 0.5], [WALL_Y0 + WALL_T + 16, ARM_T - 0.5], [WALL_Y0 + WALL_T - 0.5, 26]])
    T.append(prism(g, (), 'x', WALL_X0, WALL_X0 + 3))
    T.append(prism(g, (), 'x', WALL_X1 - 3, WALL_X1))
    return np.concatenate(T)

# ---------------- 5 MAGNET HOLDER (local z = spin axis, z=0 on the horn side)
PLATE_T = 5.0; COLUMN_L = 18.0; CUP_WALL = 2.4; CUP_FLOOR = 2.0
CUP_POCKET = MAG + 0.3
def holder():
    plate = blob_outline(10.6, 7.0, TIP_C)
    o = CUP_POCKET / 2 + CUP_WALL
    zc0 = PLATE_T + COLUMN_L
    return np.concatenate([
        prism(plate, [horn_outline()], 'z', 0, POCKET),
        prism(plate, [circle(r, 0, M3 / 2) for r in HORN_HOLES] + [circle(0, 0, HORN_SCREW_R)], 'z', POCKET, PLATE_T),
        prism(circle(0, 0, 7.0), [circle(0, 0, HORN_SCREW_R)], 'z', PLATE_T - 0.5, PLATE_T + 3.0),
        prism(circle(0, 0, 7.0), [], 'z', PLATE_T + 3.0, zc0 + 0.5),
        # 45-degree stepped chamfer from the column out to the cup, so it prints without supports
        *[prism(rect(-hw, -hw, hw, hw), [], 'z', zc0 - (o - hw) - 0.4, zc0 + 0.1)
          for hw in np.arange(5.0, o + 0.01, 0.4)],
        prism(rect(-o, -o, o, o), [], 'z', zc0, zc0 + CUP_FLOOR),
        prism(rect(-o, -o, o, o), [rect(-CUP_POCKET / 2, -CUP_POCKET / 2, CUP_POCKET / 2, CUP_POCKET / 2)], 'z',
              zc0 + CUP_FLOOR, zc0 + CUP_FLOOR + CUP_POCKET)])
MAG_FROM_HOLDER0 = PLATE_T + COLUMN_L + CUP_FLOOR + CUP_POCKET / 2      # 34.7
assert abs((HORN_FACE - POCKET) + MAG_FROM_HOLDER0 - HOLDER_TO_MAG) < 0.2

# ---------------- 6 LEGS (sheet: 9 x 12 in = 229 x 305 mm, 1/8 in = 3.2 mm acrylic)
MAG_Z = BRK_Z + SPIN_Z                       # 104.1 magnet centre above table
SHEET_T = 3.2
def leg(d):
    top = MAG_Z + d - SHEET_T                # sheet bottom
    return np.concatenate([
        prism(rect(-18, -18, 18, 18), [], 'z', 0, 5),
        prism(rect(-10, -10, 10, 10), [], 'z', 4.5, top),
        prism(rect(-10, -10, 10, -7), [], 'z', top - 0.5, top + 3),       # L-fence: two outer sides
        prism(rect(-10, -7.5, -7, 10), [], 'z', top - 0.5, top + 3)])

# ---------------- 8 PRINTED PLATFORM SHEET (replaces acrylic). 150 x 230 x 3.2, ruler ticks on both long edges
SHEET_X0, SHEET_X1, SHEET_Y0, SHEET_Y1 = -58.0, 92.0, -143.0, 119.0     # global placement
def sheet():
    t = SHEET_T; tick_d = 0.4
    ticks = []
    for i, x in enumerate(np.arange(SHEET_X0 + 15, SHEET_X1 - 14.9, 10.0)):
        L = 6.0 if i % 5 == 0 else 3.5
        for y_edge, sgn in ((SHEET_Y0 + 2, 1), (SHEET_Y1 - 2, -1)):
            y_a, y_b = sorted((y_edge, y_edge + sgn * L))
            ticks.append(rect(x - 0.3, y_a, x + 0.3, y_b))
    # centre line marks across the sheet ends (magnet path at y = -28)
    for x in (SHEET_X0 + 3, SHEET_X1 - 9):
        ticks.append(rect(x, YAW[1] - 0.3, x + 6, YAW[1] + 0.3))
    return np.concatenate([prism(rect(SHEET_X0, SHEET_Y0, SHEET_X1, SHEET_Y1), [], 'z', 0, t - tick_d),
                           prism(rect(SHEET_X0, SHEET_Y0, SHEET_X1, SHEET_Y1), ticks, 'z', t - tick_d, t)])

if __name__ == "__main__":
    P = {"01_track_rail_rack.stl": track(), "02_cart.stl": cart(), "03_gear_m1_z64.stl": gear(),
         "04_head_bracket.stl": bracket(), "05_magnet_holder.stl": holder(),
         "06_leg_40mm_x4.stl": leg(40.0), "07_leg_50mm_x4.stl": leg(50.0), "08_platform_sheet.stl": sheet()}
    M.OUT = OUT
    for k, T in P.items():
        write_stl(k, drop(T))
        print(f"{k:26s} {len(T):6d} tris  size {np.ptp(T.reshape(-1,3),0).round(1)}")
    pickle.dump(P, open(os.path.join(OUT, "_parts.pkl"), "wb"))
    print("magnet centre z", MAG_Z, " bracket bottom", BRK_Z, " drive servo top", X_SERVO_TOP,
          " gear z", GEAR_BOTZ, GEAR_TOPZ, " wall y0", WALL_Y0)
