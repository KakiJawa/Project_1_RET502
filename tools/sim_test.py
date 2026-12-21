#!/usr/bin/env python3
"""Uji offline navigasi v4 (tanpa ROS/Gazebo): mobil virtual + LiDAR virtual + odometri melenceng.

Pakai:  python3 tools/sim_test.py            (dengan koreksi LiDAR)
        python3 tools/sim_test.py --noloc    (odometri saja, untuk pembanding)
        python3 tools/sim_test.py --drift 2  (odometri 2x lebih melenceng)
"""
import argparse
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from nav_core import (CAM_X, LIDAR_X, LIDAR_Z, Mission, build_map_points, odom_to_map, wrap)  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--noloc', action='store_true')
ap.add_argument('--drift', type=float, default=1.0)
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--png', default='')
args = ap.parse_args()

import simworld as W  # noqa: E402
from simworld import Car, body_clear, lay, lidar, map_pts, prims, spawn, track, fin  # noqa: E402

W.rng = np.random.default_rng(args.seed)
W.drift = args.drift
print(f'titik map untuk pencocokan: {len(map_pts)}')

mis = Mission(track, fin, lay['inspections'], spawn, map_pts, use_loc=0.0 if args.noloc else 1.0)
car = Car()
dt, t, T_END = 0.05, 0.0, 600.0
scan = lidar(car.x, car.y, car.yaw)
ctes, loc_err, clears, trace, shots = [], [], [], [], []
shoot_t = None
states_seen = []
min_clear = 9.0
route_xy = track[:fin + 1]
rt = mis.route
s_true = 0.0
while t < T_END and mis.state != 'DONE':
    if int(round(t / dt)) % 2 == 0:               # LiDAR 10 Hz
        scan = lidar(car.x, car.y, car.yaw)
        mis.on_scan(car.odom_map(), scan)
    else:
        mis.on_odom(car.odom_map())
    v, w, info = mis.update(t, car.ov, car.ow, scan)
    if not states_seen or states_seen[-1][0] != mis.state:
        states_seen.append((mis.state, round(t, 1), info.get('name', '')))
    if info['event'] == 'capture':
        # periksa ARAH & JARAK kamera terhadap kotak berdasarkan POSE ASLI (bukan estimasi)
        d = mis.insp[mis.stop_i]
        cx, cy = car.x + CAM_X * math.cos(car.yaw), car.y + CAM_X * math.sin(car.yaw)
        bearing = float(wrap(math.atan2(d['center'][1] - cy, d['center'][0] - cx) - car.yaw))
        dist = math.hypot(d['center'][0] - cx, d['center'][1] - cy)
        nvis, dmin = mis.box_in_view(scan)
        shots.append(dict(name=d['name'], bearing_deg=math.degrees(bearing), dist=dist, lidar_pts=nvis, face=dmin,
                          pos_err=math.hypot(car.x - d['view_xy'][0], car.y - d['view_xy'][1])))
        shoot_t = t
    if mis.state == 'SHOOT' and shoot_t is not None and t - shoot_t >= 0.5:
        mis.photo_done(t, True, 'sim')
        shoot_t = None
    car.step(v, w, dt)
    t += dt
    s_true, cte_true, _ = rt.project(car.x, car.y, s_true, back=1.5, fwd=4.0)
    if mis.state == 'DRIVE':
        ctes.append(cte_true)
    ex, ey, eyaw = mis.pose
    loc_err.append(math.hypot(ex - car.x, ey - car.y))
    mc = body_clear(car.x, car.y, car.yaw)
    clears.append(mc)
    trace.append((car.x, car.y, mis.state))

ctes = np.abs(np.array(ctes))
print('\n=== HASIL UJI', '(TANPA koreksi LiDAR)' if args.noloc else '(dengan koreksi LiDAR)', f'drift x{args.drift} ===')
print(f'selesai          : {"YA" if mis.state == "DONE" else "TIDAK"}  waktu {t:.0f} s  panjang jalur {rt.s[-1]:.1f} m')
print(f'simpangan dari garis (saat jalan): rata-rata {ctes.mean()*100:.1f} cm   maks {ctes.max()*100:.1f} cm   p95 {np.percentile(ctes, 95)*100:.1f} cm')
print(f'error estimasi pose: rata-rata {np.mean(loc_err)*100:.1f} cm   maks {np.max(loc_err)*100:.1f} cm')
print(f'jarak badan ke obstacle terdekat: {min(clears)*100:.1f} cm  ({"AMAN" if min(clears) > 0 else "MENABRAK"})')
fx, fy = car.x, car.y
print(f'posisi akhir terhadap garis finish: {math.hypot(fx - route_xy[-1][0], fy - route_xy[-1][1])*100:.1f} cm')
print('urutan status:', ' > '.join(f'{a}@{b}s' for a, b, _ in states_seen))
for s in shots:
    print(f"foto {s['name']}: arah kamera ke pusat kotak {s['bearing_deg']:+.1f} deg, jarak {s['dist']:.2f} m, "
          f"titik LiDAR kotak {s['lidar_pts']}, jarak muka kotak {s['face']:.2f} m, meleset dari titik foto {s['pos_err']*100:.1f} cm")
print('log foto:', [(d['name'], d['ok']) for d in mis.photo_log])

if args.png:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 9))
    for p in prims:
        if p['collision'] and p['kind'] in ('sphere', 'box') and p['color'] in ('red', 'green', 'blue'):
            col = {'red': 'r', 'green': 'g', 'blue': 'b'}[p['color']]
            if p['kind'] == 'sphere':
                ax.add_patch(plt.Circle((p['x'], p['y']), p['size'][0], color=col))
            else:
                ax.add_patch(plt.Rectangle((p['x'] - p['size'][0] / 2, p['y'] - p['size'][1] / 2), p['size'][0], p['size'][1], color=col))
    ax.plot(route_xy[:, 0], route_xy[:, 1], 'k-', lw=3, alpha=.35, label='garis (rute)')
    tr = np.array([(a, b) for a, b, _ in trace])
    ax.plot(tr[:, 0], tr[:, 1], 'm-', lw=1, label='jejak mobil (pose asli)')
    for (a, b, st) in trace[::1]:
        pass
    for d in lay['inspections']:
        ax.plot(*d['view_xy'], 'o', color='orange', mec='k')
        ax.text(d['view_xy'][0], d['view_xy'][1] - 0.8, d['name'], fontsize=7, ha='center')
    ax.set_xlim(-15, 15); ax.set_ylim(-15, 15); ax.set_aspect('equal'); ax.legend(loc='upper right'); ax.grid(alpha=.3)
    ax.set_title(f'Uji offline v4  -  simpangan rata-rata {ctes.mean()*100:.1f} cm, maks {ctes.max()*100:.1f} cm')
    fig.savefig(args.png, dpi=100, bbox_inches='tight')
