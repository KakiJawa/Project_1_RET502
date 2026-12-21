"""Dunia virtual untuk uji offline: LiDAR ray-casting analitik + mobil dengan odometri melenceng."""
import json
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from nav_core import LIDAR_X, LIDAR_Z, build_map_points, odom_to_map, wrap  # noqa: E402

lay = json.load(open(os.path.join(ROOT, 'config', 'layout.json')))
prims, track, fin, spawn = lay['prims'], np.array(lay['track']), lay['finish_index'], lay['spawn']
map_pts = build_map_points(prims)
rng = np.random.default_rng(1)
drift = 1.0
CAM_X = 0.42

# ------------------------------------------------------------------ LiDAR virtual (ray casting analitik)
circles, boxes = [], []
for p in prims:
    if not p['collision']:
        continue
    s = p['size']
    if p['kind'] == 'sphere' and abs(LIDAR_Z - p['z']) < s[0]:
        circles.append((p['x'], p['y'], math.sqrt(s[0] ** 2 - (LIDAR_Z - p['z']) ** 2)))
    elif p['kind'] == 'cylinder' and p['z'] - s[1] / 2 < LIDAR_Z < p['z'] + s[1] / 2:
        circles.append((p['x'], p['y'], s[0]))
    elif p['kind'] == 'box' and p['z'] - s[2] / 2 < LIDAR_Z < p['z'] + s[2] / 2:
        boxes.append((p['x'], p['y'], p['yaw'], s[0] / 2, s[1] / 2))
ANG = np.linspace(-math.pi, math.pi, 360)


def lidar_raw(x, y, yaw):
    ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    dx, dy = np.cos(ANG + yaw), np.sin(ANG + yaw)
    best = np.full(len(ANG), 12.0)
    for cx, cy, r in circles:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - r * r)
        t = np.where(disc >= 0, -b - np.sqrt(np.maximum(disc, 0)), np.inf)
        best = np.where((t > 0.12) & (t < best), t, best)
    for bx, by, byaw, hx, hy in boxes:
        c, s = math.cos(-byaw), math.sin(-byaw)
        px, py = c * (ox - bx) - s * (oy - by), s * (ox - bx) + c * (oy - by)
        ux, uy = c * dx - s * dy, s * dx + c * dy
        with np.errstate(divide='ignore', invalid='ignore'):
            t1x, t2x = (-hx - px) / ux, (hx - px) / ux
            t1y, t2y = (-hy - py) / uy, (hy - py) / uy
        tn = np.maximum(np.minimum(t1x, t2x), np.minimum(t1y, t2y))
        tf = np.minimum(np.maximum(t1x, t2x), np.maximum(t1y, t2y))
        t = np.where((tf >= tn) & (tf > 0), np.where(tn > 0, tn, np.inf), np.inf)
        best = np.where((t > 0.12) & (t < best), t, best)
    return np.where(best < 11.9, best + rng.normal(0, 0.01, len(best)), np.inf)


def lidar(x, y, yaw):
    r = lidar_raw(x, y, yaw)
    ok = np.isfinite(r)
    return np.stack([r[ok] * np.cos(ANG[ok]) + LIDAR_X, r[ok] * np.sin(ANG[ok])], axis=1)


# ------------------------------------------------------------------ mobil virtual
class Car:
    def __init__(self):
        self.x, self.y, self.yaw = spawn
        self.v = self.w = 0.0
        self.ox = self.oy = self.oyaw = 0.0       # odometri (mulai dari 0, frame odom)
        self.ov = self.ow = 0.0

    def step(self, cv, cw, dt):
        a = dt / (0.18 + dt)                      # lag motor
        self.v += a * (cv - self.v)
        self.w += a * (cw - self.w)
        vs = self.v * (1 + rng.normal(0, 0.01))   # selip acak
        self.x += vs * math.cos(self.yaw) * dt
        self.y += vs * math.sin(self.yaw) * dt
        self.yaw = float(wrap(self.yaw + self.w * dt))
        # odometri melenceng: skala roda salah + bias putar + noise
        k = drift
        self.ov = self.v * (1 + 0.04 * k) + rng.normal(0, 0.005)
        self.ow = self.w * (1 + 0.03 * k) + 0.012 * k + rng.normal(0, 0.004)
        self.oyaw = float(wrap(self.oyaw + self.ow * dt))
        self.ox += self.ov * math.cos(self.oyaw) * dt
        self.oy += self.ov * math.sin(self.oyaw) * dt

    def odom_map(self):
        return odom_to_map(spawn, self.ox, self.oy, self.oyaw)


obst_all = np.array(map_pts)


def body_clear(x, y, yaw):
    best = 9.0
    for off in (0.0, 0.3, 0.6):
        cx, cy = x + off * math.cos(yaw), y + off * math.sin(yaw)
        best = min(best, float(np.min(np.hypot(obst_all[:, 0] - cx, obst_all[:, 1] - cy))) - 0.24)
    return best


