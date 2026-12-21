#!/usr/bin/env python3
"""Generator: arena 30x30 m (world SDF) + Lamborghini robot (URDF) + layout JSON + preview PNG.

Ubah parameter di bagian atas lalu jalankan:  python3 tools/generate.py
Butuh: numpy, scipy, matplotlib (hanya untuk generator, bukan untuk runtime).
"""
import json
import math
import os

import numpy as np
from scipy.interpolate import splprep, splev

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# --------------------------------------------------------------------------
# Konversi koordinat gambar (pixel) -> koordinat dunia (meter, pusat map = 0,0)
# --------------------------------------------------------------------------
S, CX, CY = 0.062, 245.0, 250.0


def P(px, py):
    return ((px - CX) * S, (CY - py) * S)


COL = {
    'green': (0.10, 0.70, 0.20), 'red': (0.85, 0.10, 0.10), 'blue': (0.10, 0.25, 0.90),
    'stone': (0.62, 0.60, 0.56), 'stone_dark': (0.45, 0.43, 0.40), 'roof': (0.60, 0.12, 0.10),
    'dark': (0.07, 0.07, 0.07), 'gold': (0.90, 0.70, 0.10), 'wood': (0.35, 0.20, 0.10),
    'floor': (0.80, 0.80, 0.77), 'line': (0.02, 0.02, 0.02), 'grass': (0.25, 0.45, 0.20),
    'white': (0.95, 0.95, 0.95),
}

prims = []


def add(kind, x, y, z, size, color, yaw=0.0, col=False):
    prims.append(dict(kind=kind, x=round(float(x), 3), y=round(float(y), 3), z=round(float(z), 3),
                      yaw=round(float(yaw), 4), size=[round(float(s), 3) for s in size],
                      color=color, collision=col))


# --------------------------------------------------------------------------
# 1. Lantai, dinding benteng, menara castle di 4 sudut
# --------------------------------------------------------------------------
add('box', 0, 0, -0.03, [30, 30, 0.06], 'floor', col=True)        # lantai 30 x 30 m

WALL_C, WALL_T, WALL_H = 14.8, 0.4, 1.2
add('box', 0, WALL_C, WALL_H / 2, [30, WALL_T, WALL_H], 'stone', col=True)
add('box', 0, -WALL_C, WALL_H / 2, [30, WALL_T, WALL_H], 'stone', col=True)
add('box', WALL_C, 0, WALL_H / 2, [WALL_T, 29.2, WALL_H], 'stone', col=True)
add('box', -WALL_C, 0, WALL_H / 2, [WALL_T, 29.2, WALL_H], 'stone', col=True)
# gerigi (crenellation) di atas dinding
for t in np.arange(-11.7, 11.8, 1.8):
    add('box', t, WALL_C, WALL_H + 0.225, [0.9, WALL_T, 0.45], 'stone')
    add('box', t, -WALL_C, WALL_H + 0.225, [0.9, WALL_T, 0.45], 'stone')
    add('box', WALL_C, t, WALL_H + 0.225, [WALL_T, 0.9, 0.45], 'stone')
    add('box', -WALL_C, t, WALL_H + 0.225, [WALL_T, 0.9, 0.45], 'stone')

TOWER_C = 13.8
banner_cols = ['red', 'blue', 'green', 'gold']
for i, (sx_, sy_) in enumerate([(1, 1), (-1, 1), (-1, -1), (1, -1)]):
    tx, ty = sx_ * TOWER_C, sy_ * TOWER_C
    add('cylinder', tx, ty, 0.25, [1.40, 0.5], 'stone_dark', col=True)       # plinth
    add('cylinder', tx, ty, 2.75, [1.20, 4.5], 'stone', col=True)            # badan menara
    add('cylinder', tx, ty, 5.175, [1.45, 0.35], 'stone_dark')               # corbel
    for k in range(8):                                                       # gerigi menara
        a = k * math.pi / 4
        add('box', tx + 1.28 * math.cos(a), ty + 1.28 * math.sin(a), 5.625,
            [0.5, 0.55, 0.55], 'stone', yaw=a)
    add('cone', tx, ty, 6.35, [1.0, 2.0], 'roof')                            # atap kerucut
    add('cylinder', tx, ty, 8.0, [0.03, 1.6], 'dark')                        # tiang bendera
    add('box', tx + 0.28, ty, 8.5, [0.5, 0.02, 0.3], banner_cols[i])         # bendera
    # pintu + jendela celah menghadap ke tengah map
    ux, uy = -sx_ / math.sqrt(2), -sy_ / math.sqrt(2)
    yaw = math.atan2(uy, ux)
    add('box', tx + ux * 1.2, ty + uy * 1.2, 0.55 + 0.5, [0.12, 0.6, 1.1], 'wood', yaw=yaw)
    add('box', tx + ux * 1.2, ty + uy * 1.2, 3.6, [0.1, 0.16, 0.8], 'dark', yaw=yaw)
    for off in (-0.55, 0.55):
        a = math.atan2(uy, ux) + off
        add('box', tx + 1.2 * math.cos(a), ty + 1.2 * math.sin(a), 3.6, [0.1, 0.16, 0.8],
            'dark', yaw=a)

# --------------------------------------------------------------------------
# 2. Lintasan (garis hitam) dari gambar
# --------------------------------------------------------------------------
TRACK_PX = [(419, 415), (418, 372), (414, 338), (400, 312), (396, 287), (408, 262), (416, 241),
            (424, 210), (418, 172), (390, 142), (340, 126), (290, 126), (240, 126), (185, 127),
            (135, 145), (100, 172), (85, 203), (61, 254), (58, 302), (66, 350), (68, 395),
            (85, 418), (130, 426), (190, 436), (250, 455), (310, 466), (360, 468), (400, 458),
            (418, 435)]
pts = np.array([P(*p) for p in TRACK_PX])
pts = np.vstack([pts, pts[:1]])
tck, _ = splprep([pts[:, 0], pts[:, 1]], s=0.05, per=True)
dense = np.array(splev(np.linspace(0, 1, 4000), tck)).T
seg = np.hypot(*np.diff(dense, axis=0).T)
arc = np.concatenate([[0], np.cumsum(seg)])
n = int(arc[-1] / 0.3)
u = np.linspace(0, arc[-1], n, endpoint=False)
track = np.stack([np.interp(u, arc, dense[:, 0]), np.interp(u, arc, dense[:, 1])], axis=1)
LINE_W = 0.36
for i in range(len(track)):
    a, b = track[i], track[(i + 1) % len(track)]
    d = b - a
    add('box', (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, 0.006,
        [float(np.hypot(*d)) + 0.06, LINE_W, 0.012], 'line', yaw=math.atan2(d[1], d[0]))

# --------------------------------------------------------------------------
# 3. Obstacle bola (hijau/merah/biru) dan kotak
# --------------------------------------------------------------------------
BALL_R = 0.25
line_y = P(0, 126)[1]


def ball(x, y, color, r=BALL_R):
    add('sphere', x, y, r, [r], color, col=True)


# gerbang atas: 4 bola hijau (luar) + 4 bola merah (dalam), jarak tepat 2 m
for px in (212, 241, 270, 299):
    x = P(px, 0)[0]
    ball(x, line_y + 1.0, 'green')
    ball(x, line_y - 1.0, 'red')
# sisi kanan: (dalam=merah, luar=hijau)
for (ix, iy), (ox, oy) in [((398, 337), (427, 338)), ((382, 285), (410, 287)),
                           ((402, 237), (430, 243))]:
    ball(*P(ix, iy), 'red')
    ball(*P(ox, oy), 'green')
# sisi kiri: (luar=hijau, dalam=merah)
for (ox, oy), (ix, iy) in [((70, 200), (99, 205)), ((47, 254), (75, 254)),
                           ((44, 304), (72, 300))]:
    ball(*P(ox, oy), 'green')
    ball(*P(ix, iy), 'red')
# 3 bola kecil di samping kotak biru besar (kanan bawah)
for py in (443, 455, 467):
    ball(*P(403, py), 'blue', r=0.18)

# kotak: biru kecil (kiri bawah), hijau kecil, biru besar (start/finish)
BOXES = []
for (bpx, bpy), (sx_, sy_, h_), colr in [((93, 391), (1.4, 0.75, 0.6), 'blue'),
                                         ((138, 440), (1.1, 0.55, 0.5), 'green'),
                                         ((415, 452), (1.6, 2.2, 1.0), 'blue')]:
    bx_, by_ = P(bpx, bpy)
    add('box', bx_, by_, h_ / 2, [sx_, sy_, h_], colr, col=True)
    BOXES.append(dict(color=colr, x=bx_, y=by_, sx=sx_, sy=sy_))

# Garis hitam di gambar berujung di kotak biru besar, jadi satu putaran berhenti SEBELUM kotak
BIG_BOX = (*P(415, 452), 1.6, 2.2)
SMALL_BALLS = [P(403, py) for py in (443, 455, 467)]
FINISH_CLEAR = 1.45        # jarak minimum poros belakang ke obstacle biru di garis finish


def clearance(pt):
    dx = max(abs(pt[0] - BIG_BOX[0]) - BIG_BOX[2] / 2, 0)
    dy = max(abs(pt[1] - BIG_BOX[1]) - BIG_BOX[3] / 2, 0)
    c = math.hypot(dx, dy)
    for bx, by in SMALL_BALLS:
        c = min(c, math.hypot(pt[0] - bx, pt[1] - by) - 0.18)
    return c


finish_index = next(i for i in range(10, len(track)) if clearance(track[i]) < FINISH_CLEAR)
for idx, colr in ((0, 'gold'), (finish_index, 'white')):
    a, b = track[idx], track[idx + 1]
    add('box', a[0], a[1], 0.0135, [0.25, 1.0, 0.003], colr,
        yaw=math.atan2(b[1] - a[1], b[0] - a[0]))

# ---------------------------------------------------------------- titik foto kotak
CAM_X = 0.42
route = track[:finish_index + 1]
route_psi = np.arctan2(np.gradient(route[:, 1]), np.gradient(route[:, 0]))
obst = []                                    # titik tepi semua bola & kotak (untuk cek ruang putar)
for pp in prims:
    if pp['collision'] and pp['color'] in ('red', 'green', 'blue'):
        if pp['kind'] == 'sphere':
            r_ = pp['size'][0]
            obst += [(pp['x'] + r_ * math.cos(a), pp['y'] + r_ * math.sin(a)) for a in np.linspace(0, 6.283, 24, endpoint=False)]
        elif pp['kind'] == 'box':
            for t_ in np.linspace(-.5, .5, 21):
                for a_, b_ in [(t_ * pp['size'][0], -pp['size'][1] / 2), (t_ * pp['size'][0], pp['size'][1] / 2),
                               (-pp['size'][0] / 2, t_ * pp['size'][1]), (pp['size'][0] / 2, t_ * pp['size'][1])]:
                    obst.append((pp['x'] + a_, pp['y'] + b_))
obst = np.array(obst)


def sweep_clear(x, y, yaw0, yaw1):
    """Jarak minimum badan mobil ke obstacle saat berputar di tempat dari yaw0 ke yaw1."""
    d = (yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi
    best = 9.0
    for a in yaw0 + np.linspace(0, d, 14):
        for off in (0.0, 0.3, 0.6):
            cx, cy = x + off * math.cos(a), y + off * math.sin(a)
            best = min(best, float(np.min(np.hypot(obst[:, 0] - cx, obst[:, 1] - cy))) - 0.28)
    return best


inspections = []
for b in BOXES:
    tgt = 1.0 + 0.4 * max(b['sx'], b['sy'])
    best = None
    for i in range(20, len(route)):
        x, y = route[i]
        if math.hypot(b['x'] - x, b['y'] - y) > 4.5:
            continue
        yaw = math.atan2(b['y'] - y, b['x'] - x)
        cx, cy = x + CAM_X * math.cos(yaw), y + CAM_X * math.sin(yaw)
        yaw = math.atan2(b['y'] - cy, b['x'] - cx)
        rel = math.hypot(b['x'] - cx, b['y'] - cy)
        face = rel - (abs(math.cos(yaw)) * b['sx'] / 2 + abs(math.sin(yaw)) * b['sy'] / 2)
        if not 0.9 <= face <= 3.0:
            continue
        clr = sweep_clear(x, y, route_psi[i], yaw)
        if clr < 0.12:
            continue
        cost = abs(face - tgt)
        if best is None or cost < best[0]:
            best = (cost, i, yaw, face, clr)
    assert best is not None, 'titik foto tidak ditemukan untuk kotak ' + str(b)
    _, i, yaw, face, clr = best
    inspections.append(dict(color={'blue': 'biru', 'green': 'hijau'}[b['color']], center=[round(b['x'], 3), round(b['y'], 3)],
                            size=[b['sx'], b['sy']], view_idx=int(i), view_xy=[round(float(route[i][0]), 3), round(float(route[i][1]), 3)],
                            look_yaw=round(float(yaw), 4), face_dist=round(float(face), 2), sweep_clear=round(float(clr), 2)))
inspections.sort(key=lambda d: d['view_idx'])
for n_, d_ in enumerate(inspections):
    d_['name'] = f"Kotak {n_ + 1} ({d_['color']})"
    print('foto:', d_['name'], 'idx', d_['view_idx'], d_['view_xy'], 'jarak muka', d_['face_dist'], 'ruang putar', d_['sweep_clear'])

_d = track[1] - track[0]
spawn = [round(float(track[0][0]), 3), round(float(track[0][1]), 3), round(math.atan2(_d[1], _d[0]), 4)]
WP_STEP = 1.5
_seg = np.hypot(*np.diff(track[:finish_index + 1], axis=0).T)
_arc = np.concatenate([[0.0], np.cumsum(_seg)])
_wp_idx = [int(np.searchsorted(_arc, d)) for d in np.arange(WP_STEP, _arc[-1], WP_STEP)]
_wp_idx = [i for i in _wp_idx if _arc[-1] - _arc[i] > 0.8] + [finish_index]
waypoints = [[round(float(track[i][0]), 3), round(float(track[i][1]), 3)] for i in _wp_idx]
layout = dict(world='uts_arena', spawn=spawn, finish_index=int(finish_index), waypoints=waypoints, inspections=inspections, prims=prims,
              track=[[round(float(x), 3), round(float(y), 3)] for x, y in track])


# --------------------------------------------------------------------------
# World SDF
# --------------------------------------------------------------------------
def geom(p):
    k, s = p['kind'], p['size']
    if k == 'box':
        return f"<box><size>{s[0]} {s[1]} {s[2]}</size></box>"
    if k == 'cylinder':
        return f"<cylinder><radius>{s[0]}</radius><length>{s[1]}</length></cylinder>"
    if k == 'sphere':
        return f"<sphere><radius>{s[0]}</radius></sphere>"
    return f"<cone><radius>{s[0]}</radius><length>{s[1]}</length></cone>"


def rgba(name, a=1.0):
    r, g, b = COL[name]
    return f"{r} {g} {b} {a}"


def write_world():
    vis = []
    for i, p in enumerate(prims):
        pose = f"{p['x']} {p['y']} {p['z']} 0 0 {p['yaw']}"
        c = rgba(p['color'])
        vis.append(f"""      <visual name="v{i}"><pose>{pose}</pose><geometry>{geom(p)}</geometry>
        <material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual>""")
        if p['collision']:
            vis.append(f"""      <collision name="c{i}"><pose>{pose}</pose><geometry>{geom(p)}</geometry></collision>""")
    body = "\n".join(vis)
    xml = f"""<?xml version="1.0" ?>
<!-- DIBUAT OTOMATIS oleh tools/generate.py -->
<sdf version="1.9">
  <world name="uts_arena">
    <physics name="1ms" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.6 0.6 0.6 1</ambient><background>0.55 0.75 0.95 1</background><shadows>true</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.3 -0.8</direction>
    </light>
    <model name="outer_grass"><static>true</static><pose>0 0 -0.07 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <material><ambient>{rgba('grass')}</ambient><diffuse>{rgba('grass')}</diffuse></material></visual>
      </link></model>
    <model name="arena"><static>true</static>
      <link name="link">
{body}
      </link></model>
  </world>
</sdf>
"""
    with open(os.path.join(ROOT, 'worlds', 'uts_arena.sdf'), 'w') as f:
        f.write(xml)


# --------------------------------------------------------------------------
# Robot URDF: mobil Lamborghini skala ~1:5 (panjang ~0.96 m)
# --------------------------------------------------------------------------
R_COL = {
    'orange': (1.0, 0.45, 0.0), 'black': (0.03, 0.03, 0.03), 'glass': (0.05, 0.08, 0.12),
    'silver': (0.75, 0.75, 0.78), 'yellow': (1.0, 0.85, 0.0), 'rlight': (0.9, 0.0, 0.0),
    'white': (0.95, 0.95, 0.95), 'gray': (0.3, 0.3, 0.32), 'gold': (0.9, 0.7, 0.1),
}
WR, WW = 0.085, 0.07          # radius, lebar roda
WX, WY = 0.30, 0.20           # setengah wheelbase, setengah lebar track
XOFF = 0.30                   # base_link = tengah poros belakang (titik rotasi diff-drive)


def fl(*v):
    return " ".join(f"{x:.4f}".rstrip('0').rstrip('.') if x else "0" for x in v)


def uvis(kind, xyz, rpy, size, mat):
    xyz = (xyz[0] + XOFF, xyz[1], xyz[2])
    if kind == 'box':
        g = f'<box size="{fl(*size)}"/>'
    elif kind == 'cyl':
        g = f'<cylinder radius="{size[0]}" length="{size[1]}"/>'
    else:
        g = f'<sphere radius="{size[0]}"/>'
    return (f'    <visual><origin xyz="{fl(*xyz)}" rpy="{fl(*rpy)}"/><geometry>{g}</geometry>'
            f'<material name="{mat}"/></visual>')


def box_inertia(m, x, y, z):
    return (m / 12 * (y * y + z * z), m / 12 * (x * x + z * z), m / 12 * (x * x + y * y))


def write_urdf():
    v = []
    # --- badan ---
    v.append(uvis('box', (0, 0, 0.012), (0, 0, 0), (0.94, 0.42, 0.08), 'orange'))        # tub bawah
    v.append(uvis('box', (0.31, 0, 0.068), (0, 0.13, 0), (0.42, 0.40, 0.03), 'orange'))  # kap mesin (wedge)
    v.append(uvis('box', (-0.30, 0, 0.082), (0, -0.07, 0), (0.30, 0.40, 0.03), 'orange'))  # dek belakang
    v.append(uvis('box', (-0.03, 0, 0.115), (0, 0, 0), (0.34, 0.36, 0.05), 'orange'))    # dasar kabin
    v.append(uvis('box', (0.13, 0, 0.115), (0, 0.55, 0), (0.22, 0.33, 0.012), 'glass'))  # kaca depan
    v.append(uvis('box', (-0.06, 0, 0.158), (0, 0.04, 0), (0.24, 0.30, 0.018), 'black'))  # atap
    v.append(uvis('box', (-0.20, 0, 0.125), (0, -0.45, 0), (0.12, 0.30, 0.012), 'glass'))  # kaca belakang
    for s in (1, -1):
        v.append(uvis('box', (-0.04, s * 0.178, 0.118), (0, 0, 0), (0.22, 0.008, 0.045), 'glass'))   # kaca samping
        v.append(uvis('box', (-0.17, s * 0.212, 0.045), (0, 0, 0), (0.17, 0.012, 0.05), 'black'))    # intake samping
        v.append(uvis('box', (0.43, s * 0.12, 0.072), (0, 0.13, s * 0.25), (0.07, 0.12, 0.014), 'white'))  # lampu depan
        v.append(uvis('box', (0.455, s * 0.075, 0.06), (0, 0.13, 0), (0.03, 0.10, 0.008), 'yellow'))   # DRL
        v.append(uvis('cyl', (-0.485, s * 0.07, 0.03), (0, math.pi / 2, 0), (0.016, 0.03), 'gray'))   # knalpot
        v.append(uvis('box', (-0.43, s * 0.14, 0.12), (0, 0, 0), (0.02, 0.02, 0.08), 'black'))       # tiang sayap
    v.append(uvis('box', (0.47, 0, -0.035), (0, 0, 0), (0.10, 0.40, 0.012), 'black'))   # front splitter
    v.append(uvis('box', (-0.48, 0, 0.065), (0, 0, 0), (0.012, 0.34, 0.02), 'rlight'))  # lampu belakang
    v.append(uvis('box', (-0.47, 0, -0.012), (0, 0, 0), (0.10, 0.30, 0.03), 'black'))   # diffuser
    v.append(uvis('box', (-0.455, 0, 0.165), (0, -0.1, 0), (0.12, 0.42, 0.012), 'black'))  # sayap belakang
    for k in range(3):                                                                    # louver mesin
        v.append(uvis('box', (-0.27 - 0.05 * k, 0, 0.1), (0, 0, 0), (0.025, 0.24, 0.01), 'black'))
    v.append(uvis('box', (0.475, 0, 0.055), (0, 0, 0), (0.01, 0.05, 0.03), 'gold'))     # badge
    v.append(uvis('box', (-0.06, 0, 0.0), (0, 0, 0), (0.96, 0.43, 0.01), 'black'))      # rocker
    # lidar + kamera
    v.append(uvis('cyl', (-0.06, 0, 0.205), (0, 0, 0), (0.04, 0.05), 'black'))
    v.append(uvis('box', (0.10, 0, 0.19), (0, 0, 0), (0.03, 0.06, 0.03), 'black'))
    ix, iy, iz = box_inertia(6.0, 0.95, 0.44, 0.2)
    mats = "\n".join(f'  <material name="{k}"><color rgba="{c[0]} {c[1]} {c[2]} 1"/></material>'
                     for k, c in {**R_COL, 'tire': (0.02, 0.02, 0.02)}.items())

    def wheel(name, x, y, mu):
        m, w_i = 0.3, None
        ia = 0.5 * m * WR ** 2
        ib = m / 12 * (3 * WR ** 2 + WW ** 2)
        rot = (math.pi / 2, 0, 0)
        return f"""
  <link name="{name}">
    <visual><origin xyz="0 0 0" rpy="{fl(*rot)}"/><geometry><cylinder radius="{WR}" length="{WW}"/></geometry><material name="tire"/></visual>
    <visual><origin xyz="0 0 0" rpy="{fl(*rot)}"/><geometry><cylinder radius="0.062" length="{WW + 0.004}"/></geometry><material name="silver"/></visual>
    <visual><origin xyz="0 0 0" rpy="{fl(*rot)}"/><geometry><cylinder radius="0.02" length="{WW + 0.008}"/></geometry><material name="gold"/></visual>
    <collision><origin xyz="0 0 0" rpy="{fl(*rot)}"/><geometry><cylinder radius="{WR}" length="{WW}"/></geometry></collision>
    <inertial><mass value="{m}"/><inertia ixx="{ib:.6f}" iyy="{ia:.6f}" izz="{ib:.6f}" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
  <joint name="{name}_joint" type="continuous">
    <parent link="base_link"/><child link="{name}"/>
    <origin xyz="{x} {y} 0" rpy="0 0 0"/><axis xyz="0 1 0"/><dynamics damping="0.002" friction="0.0"/>
  </joint>
  <gazebo reference="{name}"><mu1>{mu}</mu1><mu2>{mu}</mu2><kp>1000000.0</kp><kd>100.0</kd></gazebo>"""

    wheels = (wheel('rear_left_wheel', 0.0, WY, 1.0) + wheel('rear_right_wheel', 0.0, -WY, 1.0) +
              wheel('front_left_wheel', 2 * WX, WY, 0.02) + wheel('front_right_wheel', 2 * WX, -WY, 0.02))
    vis = "\n".join(v)
    urdf = f"""<?xml version="1.0"?>
<!-- DIBUAT OTOMATIS oleh tools/generate.py : mobil Lamborghini skala ~1:5, penggerak roda belakang (diff-drive) -->
<robot name="lambo">
{mats}

  <link name="base_link">
{vis}
    <collision><origin xyz="{XOFF} 0 0.01" rpy="0 0 0"/><geometry><box size="0.94 0.42 0.11"/></geometry></collision>
    <inertial><origin xyz="{XOFF} 0 0.02" rpy="0 0 0"/><mass value="6.0"/>
      <inertia ixx="{ix:.5f}" iyy="{iy:.5f}" izz="{iz:.5f}" ixy="0" ixz="0" iyz="0"/></inertial>
  </link>
{wheels}

  <link name="lidar_link"><inertial><mass value="0.05"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="lidar_joint" type="fixed"><parent link="base_link"/><child link="lidar_link"/><origin xyz="{-0.06 + XOFF:.2f} 0 0.24" rpy="0 0 0"/></joint>
  <link name="camera_link"><inertial><mass value="0.05"/><inertia ixx="1e-5" iyy="1e-5" izz="1e-5" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="camera_joint" type="fixed"><parent link="base_link"/><child link="camera_link"/><origin xyz="{0.12 + XOFF:.2f} 0 0.19" rpy="0 0 0"/></joint>
  <link name="imu_link"><inertial><mass value="0.01"/><inertia ixx="1e-6" iyy="1e-6" izz="1e-6" ixy="0" ixz="0" iyz="0"/></inertial></link>
  <joint name="imu_joint" type="fixed"><parent link="base_link"/><child link="imu_link"/><origin xyz="{XOFF} 0 0.03" rpy="0 0 0"/></joint>

  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>rear_left_wheel_joint</left_joint>
      <right_joint>rear_right_wheel_joint</right_joint>
      <wheel_separation>{2 * WY}</wheel_separation>
      <wheel_radius>{WR}</wheel_radius>
      <max_linear_velocity>3.0</max_linear_velocity>
      <max_angular_velocity>3.0</max_angular_velocity>
      <max_linear_acceleration>3.0</max_linear_acceleration>
      <odom_publish_frequency>50</odom_publish_frequency>
      <topic>cmd_vel</topic>
      <odom_topic>odom</odom_topic>
      <tf_topic>tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_link</child_frame_id>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <topic>joint_states</topic>
    </plugin>
  </gazebo>

  <gazebo reference="lidar_link">
    <sensor name="lidar" type="gpu_lidar">
      <topic>scan</topic><update_rate>10</update_rate><always_on>true</always_on><visualize>false</visualize>
      <gz_frame_id>lidar_link</gz_frame_id>
      <lidar>
        <scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal></scan>
        <range><min>0.12</min><max>12.0</max><resolution>0.01</resolution></range>
      </lidar>
    </sensor>
  </gazebo>
  <gazebo reference="camera_link">
    <sensor name="camera" type="camera">
      <topic>camera/image_raw</topic><update_rate>30</update_rate><always_on>true</always_on>
      <gz_frame_id>camera_link</gz_frame_id>
      <camera><horizontal_fov>1.396</horizontal_fov>
        <image><width>640</width><height>480</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>60</far></clip></camera>
    </sensor>
  </gazebo>
  <gazebo reference="imu_link">
    <sensor name="imu" type="imu">
      <topic>imu</topic><update_rate>50</update_rate><always_on>true</always_on>
      <gz_frame_id>imu_link</gz_frame_id>
    </sensor>
  </gazebo>
</robot>
"""
    with open(os.path.join(ROOT, 'urdf', 'lambo.urdf'), 'w') as f:
        f.write(urdf)


# --------------------------------------------------------------------------
# Preview PNG (tampak atas)
# --------------------------------------------------------------------------
def write_preview():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_facecolor(COL['grass'])
    order = sorted(prims, key=lambda p: (p['z'] + (p['size'][-1] / 2 if p['kind'] != 'sphere' else p['size'][0])))
    for p in order:
        c = COL[p['color']]
        if p['kind'] == 'box':
            sx, sy = p['size'][0], p['size'][1]
            co, si = math.cos(p['yaw']), math.sin(p['yaw'])
            corners = [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]
            poly = [(p['x'] + a * co - b * si, p['y'] + a * si + b * co) for a, b in corners]
            ax.add_patch(Polygon(poly, closed=True, fc=c, ec='none'))
        else:
            r = p['size'][0]
            ax.add_patch(Circle((p['x'], p['y']), r, fc=c, ec='k' if p['kind'] == 'sphere' else 'none', lw=0.4))
    ax.plot(*spawn[:2], 'w*', ms=14, mec='k')
    wp = np.array(waypoints)
    ax.plot(wp[:, 0], wp[:, 1], '.', color='cyan', ms=5)
    for d in inspections:
        vx, vy = d['view_xy']
        ax.annotate('', xy=(vx + 1.2 * math.cos(d['look_yaw']), vy + 1.2 * math.sin(d['look_yaw'])), xytext=(vx, vy),
                    arrowprops=dict(arrowstyle='->', color='orange', lw=2))
        ax.plot(vx, vy, 'o', color='orange', mec='k')
        ax.text(vx, vy - 0.9, d['name'], fontsize=7, ha='center', color='white')
    ax.set_xlim(-15.5, 15.5)
    ax.set_ylim(-15.5, 15.5)
    ax.set_aspect('equal')
    ax.set_title('UTS arena 30x30 m  -  * start, titik cyan = waypoint, oranye = titik foto kotak')
    ax.grid(alpha=0.2)
    fig.savefig(os.path.join(ROOT, 'docs', 'map_preview.png'), dpi=110, bbox_inches='tight')


if __name__ == '__main__':
    write_world()
    write_urdf()
    with open(os.path.join(ROOT, 'config', 'layout.json'), 'w') as f:
        json.dump(layout, f)
    write_preview()
    print('waypoint:', len(waypoints)); print('OK:', len(prims), 'primitif,', len(track), 'segmen garis, spawn', spawn, 'finish_index', finish_index, track[finish_index])
