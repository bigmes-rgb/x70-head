#!/usr/bin/env python3
"""Slim enclosure for the FYSETC E4 on the X70 head: two PG7 cable glands and a 5.5 x 2.1 mm barrel jack on the
bottom face, USB-B access on the side, vents over the drivers, and two rails on the back that straddle the head's
flat arm, held by two clamp bars bolted into M4 nuts that slide in the rails.

Board geometry from FYSETC's E4 V1.0 dimension drawing (90 x 67 mm, 4 x 3.2 mm holes on 83.5 x 60.5 mm; ESP32 module
overhangs the right edge by about 6.4 mm, USB-B by about 5 mm) and the board photos for connector positions.

Units mm. x across, y along the arm (y = 0 is the face with glands and jack: put it at the bottom), z out of the arm.
Run: python3 e4_box.py [--arm-width 32] [--arm-thick 6] [--out DIR]   (needs: pip install manifold3d trimesh)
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
RAIL_H, RAIL_W = 6.0, 12.0
AW, AT = A.arm_width, A.arm_thick
CX = IW / 2
RAIL_X = AW / 2 + 1.0 + RAIL_W / 2                 # rail centre from CX: arm channel = AW + 2
GLAND_X, JACK_X, Z_FRONT = (34.0, 56.0), 14.0, 13.5
HOLES = [(BX + 3.25 + dx, BY + 3.25 + dy) for dx in (0, 83.5) for dy in (0, 60.5)]
POSTS = [(3.6, 3.6), (IW - 3.6, 3.6), (3.6, ID - 3.6), (IW - 3.6, ID - 3.6)]
USB = (BY + 12.1, Z_PCB_TOP + 5.45)                # y, z centre of the USB-B port
SMA = (BY + 32.4, 18.0)

# ---------------- printed parts ----------------
def base(sma=False):
    outer = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, 0, H_IN)
    cavity = rrect(0, 0, IW, ID, R_OUT - T_WALL, T_FLOOR, H_IN)
    b = outer - cavity
    for (x, y) in POSTS:                            # lid screw posts, M3 heat-set inserts (4.0 hole)
        b = b + cyl(x, y, 0, H_IN, 3.6) - cyl(x, y, H_IN - 6.5, 7, 2.0)
    for (x, y) in HOLES:                            # board standoffs, M3 heat-set inserts
        b = b + cyl(x, y, 0, Z_BOARD, 3.6) - cyl(x, y, 1.0, Z_BOARD, 2.0)
    for gx in GLAND_X: b = b - cyl_y(gx, -T_WALL - 1, Z_FRONT, T_WALL + 2, 6.35)   # PG7 (12.5 thread)
    b = b - cyl_y(JACK_X, -T_WALL - 1, Z_FRONT, T_WALL + 2, 4.1)                    # barrel jack M8 bush
    b = b - box(IW - 1, USB[0] - 8, USB[1] - 7, IW + T_WALL + 1, USB[0] + 8, USB[1] + 7)  # USB-B plug
    if sma: b = b - cyl_x(IW - 1, SMA[0], SMA[1], T_WALL + 2, 3.3)                     # SMA bulkhead
    # side vents beside the drivers (left wall) and above the module (right wall)
    for i in range(5):
        y = BY + 8 + i * 4.0
        b = b - box(-T_WALL - 1, y, 14, 1, y + 2.0, 22)
    # back: two rails that straddle the arm, each with a sliding M4-nut channel open at both ends
    for s in (-1, 1):
        rx = CX + s * RAIL_X
        rail = box(rx - RAIL_W / 2, -T_WALL + 3, -RAIL_H, rx + RAIL_W / 2, ID + T_WALL - 3, 0)
        rail = rail - box(rx - 3.75, -T_WALL, -4.1, rx + 3.75, ID + T_WALL, -0.5)    # nut channel (7 AF, 3.2 thick)
        rail = rail - box(rx - 2.25, -T_WALL, -RAIL_H - 1, rx + 2.25, ID + T_WALL, -3)  # bolt slot
        b = b + rail
    return b

def lid():
    plate = rrect(-T_WALL, -T_WALL, IW + T_WALL, ID + T_WALL, R_OUT, H_IN, T_LID)
    lip = rrect(0.25, 0.25, IW - 0.25, ID - 0.25, R_OUT - T_WALL - 0.25, H_IN - 2.0, 2.0) - \
          rrect(1.45, 1.45, IW - 1.45, ID - 1.45, max(0.5, R_OUT - T_WALL - 1.45), H_IN - 3, 4)
    l = plate + lip
    for (x, y) in POSTS:
        l = l - cyl(x, y, H_IN - 3, 6, 1.7) - cyl(x, y, H_IN + T_LID - 1.7, 1.71, 1.7, 3.3)   # M3 countersunk
        l = l - cyl(x, y, H_IN - 2.1, 2.1, 4.2)                                              # lip clears the post
    for i in range(9):                              # vents over the four drivers
        x = BX + 9 + i * 6.0
        l = l - rrect(x - 1.0, BY + 6, x + 1.0, BY + 26, 0.99, H_IN - 3, 6)
    return l

def clamp_bar():
    L = AW + 2 + 2 * RAIL_W + 6
    bar = rrect(-L / 2, -7, L / 2, 7, 3, 0, 7.0)
    boss = rrect(-(AW / 2 - 2), -7, AW / 2 - 2, 7, 1.5, 7.0, 2.5)       # presses the arm
    bar = bar + boss
    for s in (-1, 1):
        bar = bar - cyl(s * RAIL_X, 0, -1, 12, 2.25) - cyl(s * RAIL_X, 0, -1, 4.0, 3.9)  # M4 + head counterbore
    return bar   # printed boss up; in use the boss faces the arm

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
    for i in range(3): add(f'terminal{i}', box(2.9 + i * 11.5, 54.5, zt, 2.9 + i * 11.5 + 11.2, 65.8, zt + 15.5), '#1f9e6a')
    for i in range(6): add(f'tscrew{i}', cyl(5.8 + i * 5.75, 58.5, zt + 15.5, 0.6, 1.6), '#c7cbd1')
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

def gland(x):
    """PG7 cable gland: hex body and dome nut outside, thread through the wall, locknut inside."""
    y0 = -T_WALL
    outside = union([cyl_y(x, y0 - 5, Z_FRONT, 5, 8.66, 6).rotate((0, 0, 0)),
                     cyl_y(x, y0 - 14, Z_FRONT, 9, 7.0), cyl_y(x, y0 - 16, Z_FRONT, 2, 5.2)])
    thread = cyl_y(x, y0, Z_FRONT, T_WALL + 6.5, 6.2)
    nut = cyl_y(x, 0.2, Z_FRONT, 5, 8.66, 6) - cyl_y(x, -1, Z_FRONT, 8, 6.3)
    return outside + thread, nut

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
    """The head's flat arm (black anodised), with its two staggered rows of hexagon cutouts, under the box."""
    y0, y1 = -70.0, length - 70.0
    a = box(CX - AW / 2, y0, -AT, CX + AW / 2, y1, 0)
    hexcs = CS.circle(1.0, 6).scale((5.0, 9.0))
    for i in range(12):
        x = CX + (-1 if i % 2 else 1) * AW * 0.2
        y = y0 + 12 + i * 17.0
        a = a - hexcs.extrude(AT + 2).translate((x, y, -AT - 1))
    return a

# ---------------- write ----------------
def to_tm(man):
    mesh = man.to_mesh()
    return trimesh.Trimesh(vertices=np.asarray(mesh.vert_properties)[:, :3], faces=np.asarray(mesh.tri_verts), process=False)

stl = {'base_pcb_antenna.stl': base(False), 'base_sma_antenna.stl': base(True),
       'lid.stl': lid().rotate((180, 0, 0)), 'clamp_bar.stl': clamp_bar()}
for n, m in stl.items():
    t = to_tm(m); t.export(os.path.join(A.out, n))
    print(n, 'watertight' if t.is_watertight else 'NOT WATERTIGHT', [round(v, 1) for v in (t.extents)])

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

put('base', base(False), '#2d3138', rough=0.75)
put('lid', lid(), '#3a3f47', rough=0.7)
for i, (bx, rz) in enumerate(((0, 0), (0, 0))):
    yb = (22.0, ID - 22.0)[i]
    put(f'clampbar{i}', clamp_bar().rotate((180, 0, 0)).translate((CX, yb, -AT - 2.5 + 0.0)), '#2d3138', rough=0.75)
    for s in (-1, 1):
        x = CX + s * RAIL_X
        put(f'clampbolt{i}{"ab"[s > 0]}', cyl(x, yb, -AT - 2.5 - 7.0 - 4.0 + 3.0, 4.0, 3.5) + cyl(x, yb, -AT - 2.5 - 7.0 + 3.0, 16.0, 2.0),
            '#9aa0a8', metal=0.9, rough=0.35)
        put(f'railnut{i}{"ab"[s > 0]}', cyl(x, yb, -3.9, 3.2, 4.04, seg=6) - cyl(x, yb, -5, 6, 2.0), '#b8bcc3', metal=0.9, rough=0.4)
put('arm', arm(), '#111215', metal=0.3, rough=0.45)
for k, (x, y) in enumerate(POSTS):
    put(f'insert_lid{k}', cyl(x, y, H_IN - 5.0, 5.0, 2.1) - cyl(x, y, H_IN - 6, 7, 1.5), '#c9a14a', metal=1, rough=0.35)
    put(f'screw_lid{k}', cyl(x, y, H_IN + T_LID - 1.7, 1.7, 1.6, 3.0) + cyl(x, y, H_IN - 6.0, 4.4, 1.45), '#a9aeb6', metal=0.9, rough=0.3)
for k, (x, y) in enumerate(HOLES):
    put(f'insert_pcb{k}', cyl(x, y, Z_BOARD - 4.0, 4.0, 2.1) - cyl(x, y, Z_BOARD - 5, 6, 1.5), '#c9a14a', metal=1, rough=0.35)
    put(f'screw_pcb{k}', cyl(x, y, Z_PCB_TOP, 2.0, 2.75) + cyl(x, y, Z_BOARD - 4.0, 6.0, 1.45), '#a9aeb6', metal=0.9, rough=0.3)
for name, m, col in board_parts():
    metal = 0.85 if col in ('#c7cbd1', '#b9bdc4', '#c9ccd2', '#d4d7dc') else 0.0
    put('board_' + name, m.translate((BX, BY, Z_BOARD)), col, metal=metal, rough=0.4 if metal else 0.6)
for i, gx in enumerate(GLAND_X):
    body, nut = gland(gx)
    put(f'gland{i}', body, '#1b1b1d', rough=0.55)
    put(f'glandnut{i}', nut, '#1b1b1d', rough=0.55)
jo, jb = jack()
put('jacknut', jo, '#b4b8bf', metal=0.9, rough=0.3)
put('jackbody', jb, '#141414', rough=0.5)
# cables: two motor leads from the glands up to the X and Y plugs, and the 12 V pair from the jack to PWR IN
zt = Z_PCB_TOP
for i, (gx, px) in enumerate(zip(GLAND_X, (BX + 12.4, BX + 26.1))):
    pts = [(gx, -T_WALL - 48, Z_FRONT - 10), (gx, -T_WALL - 30, Z_FRONT - 2), (gx, -T_WALL - 16, Z_FRONT), (gx, 7.0, Z_FRONT), (gx, 11.0, Z_FRONT + 6),
           (px, BY + 3.0, zt + 14.0), (px, BY + 3.1, zt + 10.2)]
    put(f'cable{i}', tube(pts, 2.4), '#3b3e44', rough=0.8)
for k, (col, dx) in enumerate((('#c0392b', 0.0), ('#1c1c1c', 2.6))):
    pts = [(JACK_X - 1.3 + dx, 12.0, Z_FRONT), (JACK_X - 1.3 + dx, 14.0, 23.0), (1.6 + dx, 30.0, 24.0),
           (1.6 + dx, BY + 66.0 + 4.0, 22.0), (BX + 5.8 + dx * 2.2, BY + 66.0 + 2.0, Z_BOARD + PCB + 12.0)]
    put(f'wire{k}', tube(pts, 0.9), col, rough=0.6)
scene.export(os.path.join(A.out, 'e4_box.glb'))
info = {'outer': [round(IW + 2 * T_WALL, 1), round(ID + 2 * T_WALL, 1), round(H_IN + T_LID, 1)], 'rails': RAIL_H,
        'arm': [AW, AT], 'gland_x': GLAND_X, 'jack_x': JACK_X, 'z_front': Z_FRONT, 'cx': CX, 'id': ID, 'iw': IW,
        'h_in': H_IN, 'rail_x': RAIL_X}
json.dump(info, open(os.path.join(A.out, 'e4_box.json'), 'w'))
print(json.dumps(info))
