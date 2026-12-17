#!/usr/bin/env python3
"""Slim enclosure for the FYSETC E4 on the X70 head, with nothing to buy but the 5.5 x 2.1 mm barrel jack.

- On the arm: the box's flat back sits on the front of the head's flat arm. Four printed cams under the box, beside
  the arm's two side edges and within the arm's thickness, press on those edges. Each turns on a shaft through the floor
  with its knob inside the box; the cams are self-locking spirals. Nothing goes behind the arm (the camera's tilt arm
  swings there), nothing slides along it, and nothing needs measuring: arms 28 to 40 mm wide and 4 mm or more thick fit.
- Motor wires: each motor's four thin wires drop from above into an S-shaped slot in the bottom wall, stacked in one
  column. The lid closes the slot and the S bends grip the wires, so nothing sticks out of the box.
- Board on printed push-rivets, snap-on lid, USB-B access on the side, vents over the drivers.

Board geometry from FYSETC's E4 V1.0 dimension drawing (90 x 67 mm, 4 x 3.2 mm holes on 83.5 x 60.5 mm; ESP32 module
overhangs the right edge by about 6.4 mm, USB-B by about 5 mm) and the board photos for connector positions.

Units mm. x across the arm, y along the arm (y = 0 is the face with the wire slots and the jack: it goes at the
bottom), z out of the arm (z = 0 is the box's back, flat on the arm).
Run: python3 e4_box.py [--arm-width 32] [--arm-thick 6] [--out DIR]   (needs: pip install manifold3d trimesh)
The arm size only places the arm in the picture; the printed parts don't depend on it.
"""
import argparse, json, math, os
import numpy as np
import manifold3d as mf
import trimesh

ap = argparse.ArgumentParser()
ap.add_argument('--arm-width', type=float, default=32.0, help="width of the head's flat arm (picture only)")
ap.add_argument('--arm-thick', type=float, default=6.0, help="thickness of the head's flat arm (picture only)")
ap.add_argument('--out', default='out')
A = ap.parse_args()
os.makedirs(A.out, exist_ok=True)
mf.set_circular_segments(64)
M, CS = mf.Manifold, mf.CrossSection

def box(x0, y0, z0, x1, y1, z1): return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))
def cyl(x, y, z0, h, r, r2=None, seg=0): return M.cylinder(h, r, r if r2 is None else r2, seg).translate((x, y, z0))
def cyl_y(x, y0, z, length, r, seg=0):            # along +y from y0
    return M.cylinder(length, r, r, seg).rotate((-90, 0, 0)).translate((x, y0, z))
def cyl_x(x0, y, z, length, r, seg=0):            # along +x from x0
    return M.cylinder(length, r, r, seg).rotate((0, 90, 0)).translate((x0, y, z))
def rrect(x0, y0, x1, y1, r, z0, h):
    cs = CS.square((x1 - x0 - 2 * r, y1 - y0 - 2 * r)).translate((r, r)).offset(r, mf.JoinType.Round)
    return cs.extrude(h).translate((x0, y0, z0))
def union(parts):
    out = parts[0]
    for p in parts[1:]: out = out + p
    return out

# ---------------- dimensions ----------------
T_WALL, T_FLOOR, T_LID, R_OUT = 2.2, 2.0, 2.0, 5.0
BW, BD, PCB = 90.0, 67.0, 1.6                      # board
BX, BY = 3.0, 15.5                                 # board origin in the cavity: 3 mm left (fuses), 15.5 mm wire bay
IW = BX + BW + 6.6 + 1.4                           # right: ESP32 module overhang 6.4 + room
ID = BY + BD + 17.0                                # back: reset button overhang 3.9, terminal wires, top clamp screws
Z_BOARD = T_FLOOR + 4.0                            # 4 mm standoffs
Z_PCB_TOP = Z_BOARD + PCB
H_IN = 30.0                                        # wall top (lid underside): Dupont motor plugs stand ~15.5 mm, plus their wires' bend
AW, AT = A.arm_width, A.arm_thick
CX = IW / 2
JACK_X, Z_FRONT = 10.5, 13.5
# barrel jack hole: fits the 11-12 mm thread kind (DC-099 type) directly; the 8 mm kind (DC-022 type) goes in the printed reducer
JACK_HOLE_R, RED_IN_R, RED_FLANGE_R, RED_FLANGE_T = 6.15, 4.15, 8.5, 1.2
HOLES = [(BX + 3.25 + dx, BY + 3.25 + dy) for dx in (0, 83.5) for dy in (0, 60.5)]
USB = (BY + 12.1, Z_PCB_TOP + 5.45)                # y, z centre of the USB-B port
SMA = (BY + 32.4, 18.0)
# printed threads: a round single-start thread made by twisting an off-centre circle (prints well upright in PETG)
PITCH, TDEPTH, TCLEAR = 2.0, 1.0, 0.35
# lid snap tabs: (wall, position along it)
TABS = [('back', 47.0), ('back', 91.0), ('front', 88.0), ('left', 80.0), ('right', 70.0)]
TAB_W, TAB_T, TAB_Z0, WIN_Z = 9.0, 1.4, 14.0, (15.0, 17.6)
# arm grip: four spiral cams beside the arm's side edges, in the arm's own thickness; knobs inside the box
CAM_DX = 25.0                                      # cam axes at CX -/+ 25
CAM_Y = (7.5, ID - 7.0)                            # bottom bay (beside the wire slots) and top bay
CAM_R0, CAM_R1 = 5.0, 11.0                         # spiral radius: arms 2*(25-11) = 28 to 2*(25-5) = 40 mm wide
CAM_K = math.tan(math.radians(8.0))                # 8 degree pressure angle: self-locking (PETG on aluminium, mu ~0.3)
CAM_SPAN = math.log(CAM_R1 / CAM_R0) / CAM_K       # radians of spiral (about 321 degrees)
CAM_T = 4.0                                        # cam thickness: stays inside a 4 mm or thicker arm, never behind it
SHAFT_R, SHAFT_FLAT = 3.0, 2.4                     # D-shaft (flat at 2.4 mm from the axis)
BOSS_R, BOSS_H = 6.6, 10.0                         # shaft bearings inside the box
KNOB_R, KNOB_H, KNOB_BORE = 6.5, 8.0, 6.0
# motor wire slots: S-shaped, in the bottom wall, open at the top, closed by the lid
ENTRY_X = (42.0, 59.0)                             # pan (X socket), tilt (Y socket)
CH_W, CH_Z0 = 1.9, 23.6                            # slot width (wires up to 1.7 mm), slot floor
WIRE_R, WIRE_PITCH = 0.65, 1.3                     # picture: 26 AWG motor wires, stacked
S_KNOTS = [(0.0, -4.0), (0.0, 0.4), (4.0, 3.0), (0.0, 6.0), (0.0, 10.0)]
BLOCK_X, BLOCK_D = (-3.6, 7.6), 10.0               # the block that carries the S, relative to the slot's x; depth into the box

def poly(pts):
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return CS([pts if a > 0 else pts[::-1]])
Q = {'seg': 64, 'slices': 24}                      # thread resolution; the 3D picture uses less than the print files
def thread(r_major, length, z0=0.0):
    cs = CS.circle(r_major - TDEPTH / 2, Q['seg']).translate((TDEPTH / 2, 0))
    return cs.extrude(length, int(length / PITCH * Q['slices']), 360.0 * length / PITCH).translate((0, 0, z0))
def chaikin(pts, n=4):
    """Corner-cutting smoothing of a polyline (any dimension), keeping its two ends."""
    for _ in range(n):
        out = [tuple(pts[0])]
        for a, b in zip(pts, pts[1:]):
            out += [tuple(0.75 * p + 0.25 * q for p, q in zip(a, b)), tuple(0.25 * p + 0.75 * q for p, q in zip(a, b))]
        out.append(tuple(pts[-1])); pts = out
    return pts
S_PATH = chaikin(S_KNOTS)
def s_slot(xe, w, z0, z1):
    segs = [(CS.circle(w / 2, 24).translate(a) + CS.circle(w / 2, 24).translate(b)).hull() for a, b in zip(S_PATH, S_PATH[1:])]
    cs = segs[0]
    for s in segs[1:]: cs = cs + s
    return cs.translate((xe, 0)).extrude(z1 - z0).translate((0, 0, z0))
def cams():
    """(x, y, side): side -1 is left of the arm (presses toward +x), +1 right (presses toward -x)."""
    return [(CX + side * CAM_DX, cy, side) for cy in CAM_Y for side in (-1, 1)]
def cam_turn(side, reach):
    """Rotation (degrees, about +z) that puts the spiral's radius `reach` toward the arm. Clockwise seen from the lid
    (negative) presses harder."""
    phi = math.log(max(CAM_R0, min(CAM_R1, reach)) / CAM_R0) / CAM_K
    toward = 0.0 if side < 0 else math.pi
    return math.degrees(toward - phi)

# ---------------- printed parts ----------------
def base(sma=False):
    outer = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, 0, H_IN)
    cavity = rrect(0, 0, IW, ID, R_OUT - T_WALL, T_FLOOR, H_IN)
    b = outer - cavity
    for (x, y) in HOLES:                            # standoffs with push-rivet holes (ledge 1.2 mm above the bottom)
        b = b + cyl(x, y, 0, Z_BOARD, 3.6)
        b = b - cyl(x, y, 1.2, Z_BOARD, 1.55) - cyl(x, y, -0.5, 1.7, 2.2)
    for xe in ENTRY_X:                              # S-slot blocks on the bottom wall, 45 degree underside: no supports
        x0, x1, zb = xe + BLOCK_X[0], xe + BLOCK_X[1], CH_Z0 - 2.4
        pts = [(x, y, z) for x in (x0, x1) for (y, z) in ((-0.1, H_IN), (BLOCK_D, H_IN), (BLOCK_D, zb), (-0.1, zb - BLOCK_D - 0.1))]
        b = b + M.hull_points(np.array(pts, float))
    for (x, y, s) in cams():                        # bearings for the cam shafts
        b = b + cyl(x, y, 0, BOSS_H, BOSS_R)
    for (x, y, s) in cams():
        b = b - cyl(x, y, -1, BOSS_H + 2, SHAFT_R + 0.25)
    for xe in ENTRY_X:
        b = b - s_slot(xe, CH_W, CH_Z0, H_IN + 1)
    b = b - cyl_y(JACK_X, -T_WALL - 1, Z_FRONT, T_WALL + 2, JACK_HOLE_R)            # barrel jack: 12.3 mm hole
    b = b - box(IW - 1, USB[0] - 8, USB[1] - 7, IW + T_WALL + 1, USB[0] + 8, USB[1] + 7)  # USB-B plug
    if sma: b = b - cyl_x(IW - 1, SMA[0], SMA[1], T_WALL + 2, 3.3)                     # SMA bulkhead
    for i in range(5):                              # side vents beside the drivers
        y = BY + 8 + i * 4.0
        b = b - box(-T_WALL - 1, y, 14, 1, y + 2.0, 22)
    for wall, pos in TABS:                          # windows the lid's snap tabs click into
        w = TAB_W + 1.0
        if wall == 'back':  b = b - box(pos - w / 2, ID - 1, WIN_Z[0], pos + w / 2, ID + T_WALL + 1, WIN_Z[1])
        if wall == 'front': b = b - box(pos - w / 2, -T_WALL - 1, WIN_Z[0], pos + w / 2, 1, WIN_Z[1])
        if wall == 'left':  b = b - box(-T_WALL - 1, pos - w / 2, WIN_Z[0], 1, pos + w / 2, WIN_Z[1])
        if wall == 'right': b = b - box(IW - 1, pos - w / 2, WIN_Z[0], IW + T_WALL + 1, pos + w / 2, WIN_Z[1])
    return b

def lid():
    plate = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, H_IN, T_LID)
    lip = rrect(0.25, 0.25, IW - 0.25, ID - 0.25, R_OUT - T_WALL - 0.25, H_IN - 2.0, 2.0) - \
          rrect(1.45, 1.45, IW - 1.45, ID - 1.45, max(0.5, R_OUT - T_WALL - 1.45), H_IN - 3, 4)
    for xe in ENTRY_X:                              # the lip steps over the S-slot blocks; the plate closes the slots
        lip = lip - box(xe + BLOCK_X[0] - 0.4, -1, H_IN - 3, xe + BLOCK_X[1] + 0.4, BLOCK_D + 0.4, H_IN + 0.01)
    l = plate + lip
    for i in range(9):                              # vents over the four drivers
        x = BX + 9 + i * 6.0
        l = l - rrect(x - 1.0, BY + 6, x + 1.0, BY + 26, 0.99, H_IN - 3, 6)
    for wall, pos in TABS:                          # snap tabs: springs with a 0.9 mm barb and a lead-in
        tab = box(-TAB_W / 2, 0, TAB_Z0, TAB_W / 2, TAB_T, H_IN)
        barb = poly([(0, WIN_Z[0] + 0.2), (0, WIN_Z[1] - 0.3), (-0.9, WIN_Z[1] - 0.3), (-0.9, WIN_Z[0] + 1.1)])  # (u outward, z)
        barb = barb.extrude(TAB_W).rotate((90, 0, 0)).rotate((0, 0, 90)).translate((-TAB_W / 2, 0, 0))
        t = tab + barb
        # tab built facing -y (barb toward -y); place it against each wall's inner face
        if wall == 'front': t = t.translate((pos, 0.25, 0))
        if wall == 'back':  t = t.rotate((0, 0, 180)).translate((pos, ID - 0.25, 0))
        if wall == 'left':  t = t.rotate((0, 0, -90)).translate((0.25, pos, 0))
        if wall == 'right': t = t.rotate((0, 0, 90)).translate((IW - 0.25, pos, 0))
        l = l + t
    return l

def d_profile(r, flat):
    return CS.circle(r, 48) ^ CS.square((2 * r + 2, r + flat + 1)).translate((-r - 1, -r - 1))

def cam():
    """Spiral cam with its D-shaft, one piece. Local frame: cam from z = -CAM_T to 0 (beside the arm, under the floor),
    shaft up through the floor and bearing into the knob. Radius grows counter-clockwise, so turning it clockwise (seen
    from the lid) presses harder."""
    n = 160
    pts = [(CAM_R0 * math.exp(CAM_K * CAM_SPAN * i / n) * math.cos(CAM_SPAN * i / n),
            CAM_R0 * math.exp(CAM_K * CAM_SPAN * i / n) * math.sin(CAM_SPAN * i / n)) for i in range(n + 1)]
    c = poly(pts).extrude(CAM_T).translate((0, 0, -CAM_T))
    shaft = d_profile(SHAFT_R, SHAFT_FLAT).extrude(BOSS_H + KNOB_BORE - 0.2).translate((0, 0, -0.01))
    return c + shaft

def knob():
    """Fluted knob pressed onto the D-shaft. Local frame: from z = 0 (resting on the bearing) to KNOB_H, bore from below."""
    k = cyl(0, 0, 0, KNOB_H, KNOB_R)
    for i in range(10):
        a = i * 2 * math.pi / 10
        k = k - cyl((KNOB_R + 0.5) * math.cos(a), (KNOB_R + 0.5) * math.sin(a), -1, KNOB_H + 2, 1.1, seg=12)
    k = k - (d_profile(SHAFT_R + 0.02, SHAFT_FLAT - 0.05).extrude(KNOB_BORE + 0.01).translate((0, 0, -0.01)))
    k = k - box(-0.7, -KNOB_R - 1, KNOB_H - 1.6, 0.7, KNOB_R + 1, KNOB_H + 1)   # slot: a coin or screwdriver turns it too
    # (the cam's lowest radius is at local +x; the dot sits there, the slot across it)
    k = k - cyl(KNOB_R - 1.6, 0, KNOB_H - 0.6, 1, 0.9)                            # dot: points where the cam is lowest
    return k

def jack_reducer():
    """For a jack with an 8 mm thread: sits in the 12.3 mm hole, flange outside under the jack's own flange.
    Local frame: flange from z = 0 to RED_FLANGE_T, sleeve above it (prints flange down)."""
    r = cyl(0, 0, 0, RED_FLANGE_T, RED_FLANGE_R) + cyl(0, 0, RED_FLANGE_T - 0.01, T_WALL + 0.01, JACK_HOLE_R - 0.15)
    return r - cyl(0, 0, -1, T_WALL + RED_FLANGE_T + 2, RED_IN_R)

def pcb_rivet():
    """Push-rivet for the board: head on the board, split shaft through the standoff, barb clicks under its ledge."""
    shaft = cyl(0, 0, 1.2, Z_PCB_TOP - 1.2, 1.5) + cyl(0, 0, Z_PCB_TOP, 1.4, 2.8)
    barb = M.cylinder(1.1, 1.3, 1.95, 32).translate((0, 0, 0.1))
    r = shaft + barb
    r = r - box(-0.45, -3, -1, 0.45, 3, 5.0)          # the split
    r = r ^ box(-3.5, -1.3, -1, 3.5, 1.3, 20)         # two flats: it prints lying on one
    return r

# ---------------- bought parts, the board and the head (for the picture only) ----------------
def pcb():
    p = box(0, 0, 0, BW, BD, PCB)
    for (x, y) in [(3.25, 3.25), (86.75, 3.25), (3.25, 63.75), (86.75, 63.75)]: p = p - cyl(x, y, -1, 4, 1.6)
    return p

MOTOR_X = (12.4, 26.1)                              # board x of the X and Y sockets
DUPONT_TOP = PCB + 15.5                             # board z of the top of a Dupont plug in a motor socket
def board_parts():
    """E4 V1.0 parts, positions from the FYSETC drawing and photos (board coordinates, z from the PCB top)."""
    P = []
    def add(name, m, col): P.append((name, m, col))
    zt = PCB
    add('pcb', pcb(), '#141414')
    # screw terminals PWR IN, HEATER, HOTBED: 6.8 to 37.4 mm along the top edge (FYSETC drawing)
    for i in range(3): add(f'terminal{i}', box(6.8 + i * 10.2, 55.1, zt, 6.8 + i * 10.2 + 10.1, 65.4, zt + 15.5), '#1f9e6a')
    for i in range(6): add(f'tscrew{i}', cyl(9.35 + i * 5.1, 59.0, zt + 15.5, 0.6, 1.6), '#c7cbd1')
    add('fuseholder', box(-0.5, 40.5, zt, 11.0, 53.2, zt + 3.0), '#202020')
    add('fuse75', box(-2.3, 41.0, zt + 3.0, 3.4, 52.7, zt + 7.0), '#8f2d22')
    add('fuse15', box(3.7, 41.0, zt + 3.0, 9.8, 52.7, zt + 7.0), '#4b8ee0')
    add('cap220', cyl(5.3, 34.0, zt, 10.5, 4.0), '#2c2c2c')
    for i, x in enumerate((13.5, 26.9, 40.4, 53.8)):
        add(f'cap100_{i}', cyl(x, 26.4, zt, 7.7, 3.15), '#2c2c2c')
        add(f'driver{i}', box(x - 2.5, 15.1, zt, x + 2.5, 20.1, zt + 0.9), '#0d0d0d')
    for i, x in enumerate((12.4, 26.1, 39.9, 53.8)):
        sock = box(x - 6.2, 0.2, zt, x + 6.2, 5.95, zt + 7.0)
        if i < 2: sock = sock - box(x - 5.3, 1.6, zt + 1.0, x + 5.3, 4.6, zt + 8.0)   # open shroud where a plug sits
        add(f'xh_mot{i}', sock, '#f1efe8')
    for i, x in enumerate((64.9, 73.7)):
        add(f'xh_t{i}', box(x - 3.7, 0.2, zt, x + 3.7, 5.95, zt + 7.0), '#f1efe8')
    for i, (x, w) in enumerate(((42.1, 7.4), (51.7, 9.9), (60.8, 9.9), (68.8, 9.9))):
        add(f'xh_top{i}', box(x - w / 2, 60.3, zt, x + w / 2, 66.05, zt + 7.0), '#f1efe8')
    add('reset', box(76.6, 63.3, zt, 81.9, 71.4, zt + 5.0), '#1a1a1a')
    add('sdcard', box(77.2, 44.6, zt, 91.8, 59.2, zt + 1.9), '#b9bdc4')
    add('esp32', box(71.6, 23.4, zt, 89.6, 41.4, zt + 0.9), '#0f2a4a')
    add('esp32can', box(72.6, 24.4, zt + 0.9, 88.6, 40.4, zt + 3.1), '#c9ccd2')
    add('esp32ant', box(89.6, 23.4, zt, 96.4, 41.4, zt + 0.9), '#111111')
    add('usbb', box(78.4, 5.7, zt, 95.0, 18.5, zt + 10.9), '#d4d7dc')
    add('hdr24v', box(0.6, 5.3, zt, 5.8, 14.1, zt + 8.5), '#e06a8a')
    add('hdrmid', box(61.0, 22.0, zt, 70.0, 33.0, zt + 8.5), '#111111')
    add('hdrright', box(73.0, 7.0, zt, 77.0, 21.0, zt + 8.5), '#111111')
    add('inductor', box(52.0, 37.0, zt, 58.5, 43.4, zt + 4.0), '#2a2a2a')
    add('mosfets', union([box(16.4, 44.5, zt, 27.5, 52.0, zt + 2.5), box(28.7, 44.5, zt, 39.8, 52.0, zt + 2.5)]), '#1d1d1d')
    # the motors' 1 x 4 Dupont plugs in X and Y (the usual end of a stepper cable), 15.5 mm tall
    for i, x in enumerate(MOTOR_X):
        add(f'plug{i}', box(x - 5.08, 1.8, zt + 1.5, x + 5.08, 4.34, DUPONT_TOP), '#1b1b1d')
    return P

def jack():
    """Picture of the larger (12 mm thread) kind: flange and thread outside, hex nut inside, short body with leads."""
    y0 = -T_WALL
    outside = union([cyl_y(JACK_X, y0 - 2.5, Z_FRONT, 2.5, 7.6), cyl_y(JACK_X, y0 - 7.5, Z_FRONT, 5.0, 6.0)])
    outside = outside - cyl_y(JACK_X, y0 - 8, Z_FRONT, 7, 2.75)
    nut = M.cylinder(2.4, 8.08, 8.08, 6).rotate((0, 0, 30)).rotate((-90, 0, 0)).translate((JACK_X, 0.0, Z_FRONT))
    body = cyl_y(JACK_X, y0, Z_FRONT, T_WALL + 9.0, 5.9) + nut + cyl_y(JACK_X, 9.0, Z_FRONT, 4.0, 4.2)
    return outside, body

def tube(points, r, seg=16):
    segs = []
    for (a, b) in zip(points, points[1:]):
        a, b = np.array(a, float), np.array(b, float); d = b - a; L = float(np.linalg.norm(d))
        if L < 1e-6: continue
        c = M.cylinder(L, r, r, seg)
        z = np.array([0, 0, 1.0]); v = d / L
        ax = np.cross(z, v); s = np.linalg.norm(ax); ang = math.degrees(math.atan2(s, float(np.dot(z, v))))
        if s > 1e-9:
            ax = ax / s
            Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            R = np.eye(3) + math.sin(math.radians(ang)) * Kx + (1 - math.cos(math.radians(ang))) * Kx @ Kx
        else:
            R = np.eye(3) if np.dot(z, v) > 0 else np.diag([1, -1, -1])
        Tm = np.hstack([R, a.reshape(3, 1)])
        segs.append(c.transform(Tm) + M.sphere(r, seg).translate(tuple(b)))
    return union(segs)

def sweep(points, r, n=8):
    """Light tube mesh for the picture: rings along the path (parallel-transported), no booleans."""
    P = np.array(points, float)
    keep = [0] + [i for i in range(1, len(P)) if np.linalg.norm(P[i] - P[i - 1]) > 1e-6]
    P = P[keep]
    T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]
    u = np.cross(T[0], [0, 0, 1.0] if abs(T[0][2]) < 0.9 else [1.0, 0, 0]); u /= np.linalg.norm(u)
    V, ang = [], np.linspace(0, 2 * math.pi, n, endpoint=False)
    for i, t in enumerate(T):
        if i: u = u - np.dot(u, t) * t; u /= np.linalg.norm(u)
        w = np.cross(t, u)
        V += [P[i] + r * (math.cos(a) * u + math.sin(a) * w) for a in ang]
    F = []
    for i in range(len(P) - 1):
        for j in range(n):
            a, b, c, d = i * n + j, i * n + (j + 1) % n, (i + 1) * n + j, (i + 1) * n + (j + 1) % n
            F += [(a, b, d), (a, d, c)]
    V += [P[0], P[-1]]; c0, c1 = len(V) - 2, len(V) - 1
    for j in range(n):
        F += [(c0, (j + 1) % n, j), (c1, (len(P) - 1) * n + j, (len(P) - 1) * n + (j + 1) % n)]
    return trimesh.Trimesh(vertices=np.array(V), faces=np.array(F), process=False)

ARM_Y = (-62.0, 205.0)                              # picture: arm from the joint to above the tilt motor
def arm():
    """The head's flat arm (black anodised), with its two staggered rows of hexagon cut-outs."""
    y0, y1 = ARM_Y
    a = box(CX - AW / 2, y0, -AT, CX + AW / 2, y1, 0)
    hexcs = CS.circle(1.0, 6).scale((5.0, 9.0))
    for i in range(14):
        x = CX + (-1 if i % 2 else 1) * AW * 0.2
        y = y0 + 52 + i * 17.0
        if y + 9 > y1 - 4: break
        a = a - hexcs.extrude(AT + 2).translate((x, y, -AT - 1))
    return a

def head_context():
    """Picture only, from the photos: the joint bracket bolted to the arm's lower back, and the tilt motor at its top."""
    y0, y1 = ARM_Y
    zb = -AT
    plate = box(CX - AW / 2, y0, zb - 5, CX + AW / 2, y0 + 46, zb)
    foot = box(CX - AW / 2 - 4, y0, zb - 78, CX + AW / 2 + 4, y0 + 6, zb)
    gus = M.hull_points(np.array([(x, y, z) for x in (CX - 2.5, CX + 2.5)
                                  for (y, z) in ((y0 + 6, zb - 5), (y0 + 44, zb - 5), (y0 + 6, zb - 74))], float))
    joint = plate + foot + gus
    motor = box(CX - 21, y1 - 50, zb - 40, CX + 21, y1 - 8, zb)
    return joint, motor

def wire_paths():
    """Centre lines of the four wires per motor: up out of the Dupont plug, over to the slot, through the S, out and down."""
    out = []
    for m, (xe, mx) in enumerate(zip(ENTRY_X, MOTOR_X)):
        px0 = BX + mx; yc = BY + 3.07
        for k in range(4):
            zk = CH_Z0 + 0.8 + k * WIRE_PITCH
            pk = px0 + (k - 1.5) * 2.54
            pts = [(pk, yc, Z_BOARD + DUPONT_TOP - 0.5), (pk, yc, zk - 1.2), (pk, yc - 1.2, zk), (pk + (xe - pk) * 0.3, yc - 3.5, zk),
                   (xe, S_PATH[-1][1] + 1.5, zk)]
            pts += [(xe + x, y, zk) for (x, y) in reversed(S_PATH)]
            pts += [(xe, -12, zk - 0.5), (xe + (k - 1.5) * 0.4, -30, zk - 5), (xe + (k - 1.5) * 0.6, -55, 8 + k * 0.9),
                    (xe + (k - 1.5) * 0.6, -90, 3 + k * 1.3)]
            out.append((m, k, pts))
    return out

# ---------------- write ----------------
def to_tm(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts), process=False)

# one plate, every printed part in print orientation and in the quantity to print (fits a 220 x 210 mm bed)
PLATE = [('base_pcb_antenna.stl', 'Base', 1), ('lid.stl', 'Lid', 1), ('cam.stl', 'Cam', 4), ('knob.stl', 'Knob', 4),
         ('jack_reducer.stl', 'Jack reducer (only for an 8 mm jack)', 1), ('pcb_rivet.stl', 'Push-rivet', 6)]
def write_3mf(path, parts):
    """Core 3MF (any slicer): one object per printed part, placed on a 220 x 210 mm plate, millimetres."""
    import zipfile, io
    items, x, y, row_h = [], 0.0, 0.0, 0.0
    for fname, label, qty in PLATE:
        t = to_tm(parts[fname])
        for q in range(qty):
            ext = t.extents
            if x + ext[0] > 220.0: x, y, row_h = 0.0, y + row_h + 6.0, 0.0
            v = np.asarray(t.vertices) - t.bounds[0] + [x, y, 0.0]
            items.append((label if qty == 1 else f'{label} {q + 1}', v, np.asarray(t.faces)))
            x += ext[0] + 6.0; row_h = max(row_h, ext[1])
    out = io.StringIO()
    out.write('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="en-US" '
              'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
              '<metadata name="Title">E4 head box</metadata>\n<metadata name="Description">PETG, 4 walls, 25% infill. '
              'Knob and cam fit first.</metadata>\n<resources>\n')
    for i, (label, v, f) in enumerate(items, 1):
        out.write(f'<object id="{i}" name="{label}" type="model"><mesh><vertices>\n')
        out.write(''.join(f'<vertex x="{a:.4f}" y="{b:.4f}" z="{c:.4f}"/>\n' for a, b, c in v))
        out.write('</vertices><triangles>\n')
        out.write(''.join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in f))
        out.write('</triangles></mesh></object>\n')
    out.write('</resources>\n<build>\n' + ''.join(f'<item objectid="{i}"/>\n' for i in range(1, len(items) + 1)) + '</build>\n</model>\n')
    with zipfile.ZipFile(path, 'w', zipfile.ZIP_DEFLATED) as z:
        z.writestr('[Content_Types].xml', '<?xml version="1.0" encoding="UTF-8"?>\n<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                   '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                   '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
        z.writestr('_rels/.rels', '<?xml version="1.0" encoding="UTF-8"?>\n<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                   '<Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr('3D/3dmodel.model', out.getvalue())
    print(os.path.basename(path), len(items), 'objects')

if __name__ == '__main__':
    # print orientations: base floor down; lid outside face down; cam flat, shaft up; knob top down; rivet on a flat
    stl = {'base_pcb_antenna.stl': base(False), 'base_sma_antenna.stl': base(True),
           'lid.stl': lid().rotate((180, 0, 0)), 'cam.stl': cam().translate((0, 0, CAM_T)),
           'knob.stl': knob().rotate((180, 0, 0)).translate((0, 0, KNOB_H)), 'jack_reducer.stl': jack_reducer(), 'pcb_rivet.stl': pcb_rivet().rotate((90, 0, 0))}
    for n, m in stl.items():
        t = to_tm(m); t.export(os.path.join(A.out, n))
        print(n, 'watertight' if t.is_watertight else 'NOT WATERTIGHT', [round(float(v), 1) for v in t.extents])

    write_3mf(os.path.join(A.out, 'e4_box_plate.3mf'), stl)

    Q.update(seg=28, slices=10); mf.set_circular_segments(28)   # lighter picture
    scene = trimesh.Scene()
    def mat(hexcol, metal=0.0, rough=0.6, alpha=1.0):
        def lin(v):                                    # glTF colours are linear; the hex values are sRGB
            v = v / 255.0
            return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
        c = [lin(int(hexcol[i:i + 2], 16)) for i in (1, 3, 5)] + [alpha]
        return trimesh.visual.material.PBRMaterial(baseColorFactor=c, metallicFactor=metal, roughnessFactor=rough,
                                                   alphaMode='BLEND' if alpha < 1 else 'OPAQUE', doubleSided=False)
    def put(name, man, col, metal=0.0, rough=0.6, alpha=1.0, at=None):
        t = man if isinstance(man, trimesh.Trimesh) else to_tm(man); t.visual = trimesh.visual.TextureVisuals(material=mat(col, metal, rough, alpha))
        T = np.eye(4)
        if at is not None: T[:3, 3] = at
        scene.add_geometry(t, node_name=name, geom_name=name, transform=T)

    PETG, PETG2, ACC = '#2d3138', '#3a3f47', '#e0703f'
    put('base', base(False), PETG, rough=0.75)
    put('lid', lid(), PETG2, rough=0.7)
    put('arm', arm(), '#111215', metal=0.3, rough=0.45)
    joint, motor = head_context()
    put('ctxjoint', joint, '#16171a', metal=0.3, rough=0.5)
    put('ctxmotor', motor, '#26292e', metal=0.4, rough=0.45)
    for k, (x, y) in enumerate(HOLES): put(f'rivet{k}', pcb_rivet().translate((x, y, 0)), ACC, rough=0.6)
    for name, m, col in board_parts():
        metal = 0.85 if col in ('#c7cbd1', '#b9bdc4', '#c9ccd2', '#d4d7dc') else 0.0
        put('board_' + name, m.translate((BX, BY, Z_BOARD)), col, metal=metal, rough=0.4 if metal else 0.6)
    for j, (x, y, side) in enumerate(cams()):        # cams turned to press a picture arm of width AW
        t = cam_turn(side, CX + CAM_DX - (CX + AW / 2) - 0.05)
        put(f'cam{j}', cam().rotate((0, 0, t)), ACC, rough=0.55, at=(x, y, 0))
        put(f'knob{j}', knob().rotate((0, 0, t)), ACC, rough=0.55, at=(x, y, BOSS_H + 0.2))
    jo, jb = jack()
    put('jacknut', jo, '#b4b8bf', metal=0.9, rough=0.3)
    put('jackbody', jb, '#141414', rough=0.5)
    COLS = ('#1c1c1c', '#2f9e44', '#d6392b', '#2f6fd6')         # stepper wires: black, green, red, blue
    for m, k, pts in wire_paths():
        put(f'cable{m}_{k}', sweep(chaikin(pts, 2), WIRE_R), COLS[k], rough=0.55)
    for k, (col, dx) in enumerate((('#c0392b', 0.0), ('#1c1c1c', 2.6))):
        pts = [(JACK_X - 1.3 + dx, 12.8, Z_FRONT), (JACK_X - 1.3 + dx, 15.0, 23.0), (1.6 + dx, 30.0, 24.0),
               (1.6 + dx, BY + 69.0, 24.0), (BX + 9.0 + dx * 2.2, BY + 69.0, Z_PCB_TOP + 12.0), (BX + 9.0 + dx * 2.2, BY + 66.0, Z_PCB_TOP + 6.0)]
        put(f'wire{k}', sweep(chaikin(pts, 3), 0.9, 10), col, rough=0.6)
    scene.export(os.path.join(A.out, 'e4_box.glb'))
    info = {'outer': [round(IW + 2 * T_WALL, 1), round(ID + 2 * T_WALL, 1), round(H_IN + T_LID, 1)], 'arm': [AW, AT],
            'entry_x': ENTRY_X, 'jack_x': JACK_X, 'z_front': Z_FRONT, 'cx': CX, 'id': ID, 'iw': IW, 'h_in': H_IN,
            'cams': [(round(x, 1), round(y, 1)) for x, y, _ in cams()],
            'cam_open_turn_rad': round(math.log((CAM_DX - AW / 2 - 0.05) / (CAM_R0 * 1.01)) / CAM_K, 3)}
    json.dump(info, open(os.path.join(A.out, 'e4_box_info.json'), 'w'))
    print(json.dumps(info))
