#!/usr/bin/env python3
"""Slim enclosure for the FYSETC E4 on the X70 head, with nothing to buy but the 5.5 x 2.1 mm barrel jack: printed
cable glands with compression caps, printed push-rivets holding the board, a snap-on lid, and snap-on clips that grip
the head's flat arm. USB-B access on the side, vents over the drivers.

Board geometry from FYSETC's E4 V1.0 dimension drawing (90 x 67 mm, 4 x 3.2 mm holes on 83.5 x 60.5 mm; ESP32 module
overhangs the right edge by about 6.4 mm, USB-B by about 5 mm) and the board photos for connector positions.

Units mm. x across, y along the arm (y = 0 is the face with glands and jack: put it at the bottom), z out of the arm.
Run: python3 e4_box.py [--arm-width 32] [--arm-thick 6] [--out DIR]   (needs: pip install manifold3d trimesh)
Print in PETG. Measure the arm with calipers first: the clips snap over its edges.
"""
import argparse, json, math, os
import numpy as np
import manifold3d as mf
import trimesh

ap = argparse.ArgumentParser()
ap.add_argument('--arm-width', type=float, default=32.0, help="width of the head's flat arm")
ap.add_argument('--arm-thick', type=float, default=6.0, help="thickness of the head's flat arm")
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
BX, BY = 3.0, 15.5                                 # board origin in the cavity: 3 mm left (fuses), 15.5 mm cable bay
IW = BX + BW + 6.6 + 1.4                           # right: ESP32 module overhang 6.4 + room
ID = BY + BD + 10.0                                # back: reset button overhang 3.9 + room for the terminal wires
Z_BOARD = T_FLOOR + 4.0                            # 4 mm standoffs
Z_PCB_TOP = Z_BOARD + PCB
H_IN = 26.0                                        # wall top (lid underside); tallest part: terminal plugs ~16 mm
AW, AT = A.arm_width, A.arm_thick
CX = IW / 2
GLAND_X, JACK_X, Z_FRONT = (34.0, 56.0), 14.0, 13.5
HOLES = [(BX + 3.25 + dx, BY + 3.25 + dy) for dx in (0, 83.5) for dy in (0, 60.5)]
USB = (BY + 12.1, Z_PCB_TOP + 5.45)                # y, z centre of the USB-B port
SMA = (BY + 32.4, 18.0)
# printed threads: a round single-start thread made by twisting an off-centre circle (prints well upright in PETG)
PITCH, TDEPTH, TCLEAR = 2.0, 1.0, 0.35
GA, GB = 6.5, 7.25                                 # gland: wall-side thread and cap-side thread, outer radius
G_BORE = 3.4                                       # cable bore radius (4 motor wires, bundle about 4.5 to 6.5 mm)
# lid snap tabs: (wall, position along it)
TABS = [('back', 25.0), ('back', 76.0), ('front', 88.0), ('left', 80.0), ('right', 70.0)]
TAB_W, TAB_T, TAB_Z0, WIN_Z = 9.0, 1.4, 14.0, (15.0, 17.6)
# dovetail rail on the back (clips slide in from the bottom face; the top end is closed, so the box hangs on them)
DT_W0, DT_W1, DT_D, RAIL_H, RAIL_HALF = 10.0, 14.0, 2.8, 4.0, 11.0
CLIP_LEN, CLIP_Y = 24.0, (20.0, 70.0)
PLATE = 5.0                                         # clip plate between the box rail and the arm

def poly(pts):
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    return CS([pts if a > 0 else pts[::-1]])
def hexagon(af, h, z0=0.0): return CS.circle(af / math.sqrt(3), 6).rotate(30).extrude(h).translate((0, 0, z0))
def thread(r_major, length, z0=0.0):
    cs = CS.circle(r_major - TDEPTH / 2, 64).translate((TDEPTH / 2, 0))
    return cs.extrude(length, int(length / PITCH * 24), 360.0 * length / PITCH).translate((0, 0, z0))

# ---------------- printed parts ----------------
def base(sma=False):
    outer = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, 0, H_IN)
    cavity = rrect(0, 0, IW, ID, R_OUT - T_WALL, T_FLOOR, H_IN)
    b = outer - cavity
    for (x, y) in HOLES:                            # standoffs with push-rivet holes (ledge 1.2 mm above the bottom)
        b = b + cyl(x, y, 0, Z_BOARD, 3.6)
        b = b - cyl(x, y, 1.2, Z_BOARD, 1.55) - cyl(x, y, -0.5, 1.7, 2.2)
    for gx in GLAND_X:                              # printed gland: 13.6 hole with a 45 degree seat on the outside
        b = b - cyl_y(gx, -T_WALL - 1, Z_FRONT, T_WALL + 2, GA + 0.3)
        b = b - M.cylinder(2.0, GA + 0.3 + 2.1, GA + 0.4, 64).rotate((-90, 0, 0)).translate((gx, -T_WALL - 0.1, Z_FRONT))
    b = b - cyl_y(JACK_X, -T_WALL - 1, Z_FRONT, T_WALL + 2, 4.1)                    # barrel jack M8 bush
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
    # back: dovetail rail along the box; open at the bottom face, closed 8 mm short of the top
    rail = box(CX - RAIL_HALF, -T_WALL + 2, -RAIL_H, CX + RAIL_HALF, ID + T_WALL - 2, 0)
    groove = poly([(-DT_W0 / 2, -RAIL_H - 0.1), (DT_W0 / 2, -RAIL_H - 0.1), (DT_W1 / 2, -RAIL_H + DT_D), (-DT_W1 / 2, -RAIL_H + DT_D)])
    groove = groove.extrude(ID - 8 + T_WALL + 1).rotate((90, 0, 0)).translate((CX, ID - 8, 0))
    b = b + (rail - groove)
    return b

def lid():
    plate = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, H_IN, T_LID)
    lip = rrect(0.25, 0.25, IW - 0.25, ID - 0.25, R_OUT - T_WALL - 0.25, H_IN - 2.0, 2.0) - \
          rrect(1.45, 1.45, IW - 1.45, ID - 1.45, max(0.5, R_OUT - T_WALL - 1.45), H_IN - 3, 4)
    l = plate + lip
    for i in range(9):                              # vents over the four drivers
        x = BX + 9 + i * 6.0
        l = l - rrect(x - 1.0, BY + 6, x + 1.0, BY + 26, 0.99, H_IN - 3, 6)
    for wall, pos in TABS:                          # snap tabs: 12 mm springs with a 0.9 mm barb and a lead-in
        tab = box(-TAB_W / 2, 0, TAB_Z0, TAB_W / 2, TAB_T, H_IN)
        barb = poly([(0, WIN_Z[0] + 0.2), (0, WIN_Z[1] - 0.3), (-0.9, WIN_Z[1] - 0.3), (-0.9, WIN_Z[0] + 1.1)])  # (u outward, z)
        barb = barb.extrude(TAB_W).rotate((90, 0, 0)).rotate((0, 0, 90)).translate((-TAB_W / 2, 0, 0))
        t = tab + barb.translate((0, 0, 0))
        # tab built facing -y (barb toward -y); place it against each wall's inner face
        if wall == 'front': t = t.translate((pos, 0.25, 0))
        if wall == 'back':  t = t.rotate((0, 0, 180)).translate((pos, ID - 0.25, 0))
        if wall == 'left':  t = t.rotate((0, 0, -90)).translate((0.25, pos, 0))
        if wall == 'right': t = t.rotate((0, 0, 90)).translate((IW - 0.25, pos, 0))
        l = l + t
    return l

def arm_clip():
    """Snaps over both edges of the flat arm: a stiff hook on the left, a sprung hook with a pull tab on the right.
    A 2D profile extruded along the arm, so it prints standing on its end with every feature in the strong plane.
    Profile coordinates: u across the arm (0 = its centre), v toward the box (0 = the face of the box rail)."""
    h, f = AW / 2, -(PLATE + AT)                    # arm edge; arm's far face
    tongue = poly([(-DT_W0 / 2 + 0.15, -0.01), (DT_W0 / 2 - 0.15, -0.01), (DT_W1 / 2 - 0.15, DT_D - 0.15), (-DT_W1 / 2 + 0.15, DT_D - 0.15)])
    plate = poly([(-h - 3.3, 0), (h - 0.7, 0), (h - 0.7, -PLATE), (-h - 3.3, -PLATE)])
    left = poly([(-h - 3.3, 0), (-h - 0.3, 0), (-h - 0.3, f - 0.15), (-h + 1.8, f - 0.15), (-h + 1.8, f - 1.6), (-h + 0.8, f - 2.2), (-h - 3.3, f - 2.2)])
    top = poly([(h - 0.7, 0), (h + 1.8, 0), (h + 1.8, -1.2), (h - 0.7, -1.2)])       # the hinge of the sprung side
    leg = poly([(h + 0.3, -1.2), (h + 1.8, -1.2), (h + 1.8, f - 0.4), (h + 7.8, f - 0.4), (h + 7.8, f - 2.2), (h + 0.3, f - 2.2)])
    barb = poly([(h + 0.3, f - 0.15), (h - 1.3, f - 0.15), (h + 0.3, f - 2.2)])
    prof = tongue + plate + left + top + leg + barb
    return prof.extrude(CLIP_LEN)                   # extruded along +z; placed with rotate((90,0,0))

def pcb_rivet():
    """Push-rivet for the board: head on the board, split shaft through the standoff, barb clicks under its ledge."""
    shaft = cyl(0, 0, 1.2, Z_PCB_TOP - 1.2, 1.5) + cyl(0, 0, Z_PCB_TOP, 1.4, 2.8)
    barb = M.cylinder(1.1, 1.3, 1.95, 32).translate((0, 0, 0.1))
    r = shaft + barb
    r = r - box(-0.45, -3, -1, 0.45, 3, 5.0)          # the split
    r = r ^ box(-3.5, -1.3, -1, 3.5, 1.3, 20)         # two flats: it prints lying on one
    return r

def gland_body():
    """Local z along the gland, outward. Wall thread below the flange, cap thread and collet fingers above."""
    a = thread(GA, 8.0, -8.0)
    seat = M.cylinder(1.8, GA + 0.3, GA + 0.3 + 1.8, 64).translate((0, 0, -1.8))
    flange = hexagon(18.0, 3.0, 0.0)
    b = thread(GB, 7.0, 3.0)
    fingers = M.cylinder(7.0, GB + TCLEAR - TDEPTH - 0.3, 5.2, 64).translate((0, 0, 10.0))   # under the cap's thread crests
    for k in range(6):
        fingers = fingers - box(-0.6, 0, 11.0, 0.6, 9, 17.5).rotate((0, 0, k * 60))
    g = a + seat + flange + b + fingers
    return g - cyl(0, 0, -9, 30, G_BORE)

def gland_cap(z0=-0.1):
    c = cyl(0, 0, 0, 15.0, 10.0)
    for k in range(18): c = c - cyl(10.6 * math.cos(k * math.pi / 9), 10.6 * math.sin(k * math.pi / 9), -1, 17, 1.2, seg=12)
    c = c - (thread(GB + TCLEAR, 7.6 + max(0, -z0 - 0.1) + 2, z0 - 2) ^ box(-20, -20, -0.1, 20, 20, 7.5))
    c = c - M.cylinder(6.0, GB + TCLEAR - TDEPTH, 4.2, 64).translate((0, 0, 7.5))      # squeezes the fingers shut
    c = c - cyl(0, 0, 13.0, 5, 3.3)
    return c

def gland_nut(z0=-0.1):
    n = hexagon(18.0, 4.5)
    return n - (thread(GA + TCLEAR, 8.0, z0 - 2.0) ^ box(-20, -20, -0.1, 20, 20, 4.6))

# ---------------- bought parts and the board (for the picture only) ----------------
def pcb():
    p = box(0, 0, 0, BW, BD, PCB)
    for (x, y) in [(3.25, 3.25), (86.75, 3.25), (3.25, 63.75), (86.75, 63.75)]: p = p - cyl(x, y, -1, 4, 1.6)
    return p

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
        add(f'xh_mot{i}', box(x - 6.2, 0.2, zt, x + 6.2, 5.95, zt + 7.0), '#f1efe8')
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
    # motor plugs in X and Y
    for i, x in enumerate((12.4, 26.1)):
        add(f'plug{i}', box(x - 5.9, 0.6, zt + 7.0, x + 5.9, 5.6, zt + 10.2), '#f6f4ee')
    return P

def jack():
    y0 = -T_WALL
    outside = union([cyl_y(JACK_X, y0 - 2.2, Z_FRONT, 2.2, 5.77, 6), cyl_y(JACK_X, y0 - 5.0, Z_FRONT, 2.8, 4.0)])
    outside = outside - cyl_y(JACK_X, y0 - 6, Z_FRONT, 5, 2.75)
    body = cyl_y(JACK_X, y0, Z_FRONT, T_WALL + 10.5, 4.0) + box(JACK_X - 0.4, 8.0, Z_FRONT - 4.5, JACK_X + 0.4, 12.5, Z_FRONT + 4.5)
    return outside, body

def tube(points, r):
    segs = []
    for (a, b) in zip(points, points[1:]):
        a, b = np.array(a, float), np.array(b, float); d = b - a; L = float(np.linalg.norm(d))
        if L < 1e-6: continue
        c = M.cylinder(L, r, r, 16)
        z = np.array([0, 0, 1.0]); v = d / L
        ax = np.cross(z, v); s = np.linalg.norm(ax); ang = math.degrees(math.atan2(s, float(np.dot(z, v))))
        if s > 1e-9:
            ax = ax / s
            Kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            R = np.eye(3) + math.sin(math.radians(ang)) * Kx + (1 - math.cos(math.radians(ang))) * Kx @ Kx
        else:
            R = np.eye(3) if np.dot(z, v) > 0 else np.diag([1, -1, -1])
        Tm = np.hstack([R, a.reshape(3, 1)])
        segs.append(c.transform(Tm) + M.sphere(r, 16).translate(tuple(b)))
    return union(segs)

def arm(length=230.0):
    """The head's flat arm (black anodised), with its two staggered rows of hexagon cut-outs, held by the clips."""
    y0, y1 = -70.0, length - 70.0
    zf = -RAIL_H - PLATE
    a = box(CX - AW / 2, y0, zf - AT, CX + AW / 2, y1, zf)
    hexcs = CS.circle(1.0, 6).scale((5.0, 9.0))
    for i in range(12):
        x = CX + (-1 if i % 2 else 1) * AW * 0.2
        y = y0 + 12 + i * 17.0
        a = a - hexcs.extrude(AT + 2).translate((x, y, zf - AT - 1))
    return a

# ---------------- write ----------------
def to_tm(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts), process=False)

# print orientations
stl = {'base_pcb_antenna.stl': base(False), 'base_sma_antenna.stl': base(True),
       'lid.stl': lid().rotate((180, 0, 0)), 'arm_clip.stl': arm_clip(),
       'gland_body.stl': gland_body(), 'gland_cap.stl': gland_cap().rotate((180, 0, 0)), 'gland_nut.stl': gland_nut(),
       'pcb_rivet.stl': pcb_rivet().rotate((90, 0, 0))}
for n, m in stl.items():
    t = to_tm(m); t.export(os.path.join(A.out, n))
    print(n, 'watertight' if t.is_watertight else 'NOT WATERTIGHT', [round(float(v), 1) for v in t.extents])

scene = trimesh.Scene()
def mat(hexcol, metal=0.0, rough=0.6, alpha=1.0):
    def lin(v):                                    # glTF colours are linear; the hex values are sRGB
        v = v / 255.0
        return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4
    c = [lin(int(hexcol[i:i + 2], 16)) for i in (1, 3, 5)] + [alpha]
    return trimesh.visual.material.PBRMaterial(baseColorFactor=c, metallicFactor=metal, roughnessFactor=rough,
                                               alphaMode='BLEND' if alpha < 1 else 'OPAQUE', doubleSided=False)
def put(name, man, col, metal=0.0, rough=0.6, alpha=1.0):
    t = to_tm(man); t.visual = trimesh.visual.TextureVisuals(material=mat(col, metal, rough, alpha))
    scene.add_geometry(t, node_name=name, geom_name=name)

PETG, PETG2, ACC = '#2d3138', '#3a3f47', '#e0703f'
def gland_place(m, gx): return m.rotate((90, 0, 0)).translate((gx, -T_WALL, Z_FRONT))
def clip_place(m, yc): return m.rotate((90, 0, 0)).translate((CX, yc + CLIP_LEN / 2, -RAIL_H))
put('base', base(False), PETG, rough=0.75)
put('lid', lid(), PETG2, rough=0.7)
for i, yc in enumerate(CLIP_Y): put(f'armclip{i}', clip_place(arm_clip(), yc), ACC, rough=0.6)
put('arm', arm(), '#111215', metal=0.3, rough=0.45)
for k, (x, y) in enumerate(HOLES): put(f'rivet{k}', pcb_rivet().translate((x, y, 0)), ACC, rough=0.6)
for name, m, col in board_parts():
    metal = 0.85 if col in ('#c7cbd1', '#b9bdc4', '#c9ccd2', '#d4d7dc') else 0.0
    put('board_' + name, m.translate((BX, BY, Z_BOARD)), col, metal=metal, rough=0.4 if metal else 0.6)
for i, gx in enumerate(GLAND_X):
    put(f'gland{i}', gland_place(gland_body(), gx), ACC, rough=0.6)
    put(f'glandcap{i}', gland_place(gland_cap(0.0).translate((0, 0, 5.0)), gx), ACC, rough=0.6)
    put(f'glandnut{i}', gland_place(gland_nut(-1.3).translate((0, 0, -T_WALL - 4.5)), gx), ACC, rough=0.6)
jo, jb = jack()
put('jacknut', jo, '#b4b8bf', metal=0.9, rough=0.3)
put('jackbody', jb, '#141414', rough=0.5)
zt = Z_PCB_TOP
for i, (gx, px) in enumerate(zip(GLAND_X, (BX + 12.4, BX + 26.1))):
    pts = [(gx, -T_WALL - 48, Z_FRONT - 10), (gx, -T_WALL - 30, Z_FRONT - 2), (gx, -T_WALL - 18, Z_FRONT), (gx, 7.0, Z_FRONT),
           (gx, 11.0, Z_FRONT + 6), (px, BY + 3.0, zt + 14.0), (px, BY + 3.1, zt + 10.2)]
    put(f'cable{i}', tube(pts, 2.4), '#3b3e44', rough=0.8)
for k, (col, dx) in enumerate((('#c0392b', 0.0), ('#1c1c1c', 2.6))):
    pts = [(JACK_X - 1.3 + dx, 12.0, Z_FRONT), (JACK_X - 1.3 + dx, 14.0, 23.0), (1.6 + dx, 30.0, 24.0),
           (1.6 + dx, BY + 66.0 + 4.0, 22.0), (BX + 5.8 + dx * 2.2, BY + 66.0 + 2.0, Z_BOARD + PCB + 12.0)]
    put(f'wire{k}', tube(pts, 0.9), col, rough=0.6)
scene.export(os.path.join(A.out, 'e4_box.glb'))
info = {'outer': [round(IW + 2 * T_WALL, 1), round(ID + 2 * T_WALL, 1), round(H_IN + T_LID, 1)], 'arm': [AW, AT],
        'gland_x': GLAND_X, 'jack_x': JACK_X, 'z_front': Z_FRONT, 'cx': CX, 'id': ID, 'iw': IW, 'h_in': H_IN}
json.dump(info, open(os.path.join(A.out, 'e4_box.json'), 'w'))
print(json.dumps(info))
