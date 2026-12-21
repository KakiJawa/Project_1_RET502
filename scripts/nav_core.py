"""Inti navigasi v4 (tanpa ROS, bisa diuji offline dengan tools/sim_test.py).

Tiga bagian:
  1. Route      : rute koordinat rapat (titik tiap 0.3 m, tidak memakai garis fisik di lantai) + profil kecepatan
                  (melambat di tikungan, berhenti tepat di titik foto & titik akhir rute).
  2. Localizer  : koreksi posisi. Odometri roda lama-lama melenceng, jadi titik LiDAR dicocokkan
                  (ICP) ke map yang diketahui (tembok, menara, bola, kotak) lalu pose dikoreksi.
  3. Mission    : mesin status  DRIVE -> ALIGN -> SETTLE -> SHOOT -> RETURN -> DRIVE ... -> DONE
                  Robot mengikuti rute koordinat, berhenti di titik foto tiap kotak, berputar menghadap kotak,
                  memotret, berputar kembali ke arah rute, lalu lanjut.
"""
import math

import numpy as np

# ---------------------------------------------------------------- geometri mobil (frame base_link)
LIDAR_X = 0.24        # posisi LiDAR di depan base_link (m)
CAM_X = 0.42          # posisi kamera di depan base_link (m)
LIDAR_Z = 0.33        # tinggi berkas LiDAR dari lantai (m)
FRONT_X = 0.77        # ujung depan bumper dari base_link (m)
HALF_W = 0.22         # setengah lebar badan (m)

DEFAULTS = dict(
    v_max=0.5,        # kecepatan maksimum di jalur lurus (m/s)
    a_lat=0.22,       # percepatan lateral maksimum -> membatasi kecepatan di tikungan (m/s^2)
    w_max=0.9,        # kecepatan putar maksimum saat mengikuti rute (rad/s)
    accel=0.35,       # batas percepatan (m/s^2)
    decel=0.45,       # batas perlambatan (m/s^2)
    k_head=2.2,       # gain koreksi sudut
    k_cte=1.4,        # gain koreksi simpangan dari rute (Stanley)
    rot_w=0.7,        # kecepatan putar maksimum saat berputar di tempat (rad/s)
    settle=0.8,       # waktu diam sebelum memotret (s)
    shoot_timeout=4.0,  # batas tunggu gambar kamera (s)
    use_loc=1.0,      # 1 = koreksi posisi LiDAR aktif, 0 = odometri saja
)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def odom_to_map(spawn, ox, oy, oyaw):
    """Pose odometri (odom dimulai dari pose spawn) -> pose di frame map / dunia Gazebo."""
    sx, sy, syaw = spawn
    c, s = math.cos(syaw), math.sin(syaw)
    return sx + c * ox - s * oy, sy + s * ox + c * oy, float(wrap(syaw + oyaw))


def cluster_scan(px, py, gap=0.30, min_pts=3):
    """Kelompokkan titik LiDAR (berurutan menurut sudut) menjadi objek -> list (cx, cy, radius, n)."""
    n = len(px)
    if n == 0:
        return []
    d = np.hypot(np.diff(px), np.diff(py))
    cuts = np.where(d > gap)[0] + 1
    objs = []
    for idx in np.split(np.arange(n), cuts):
        if len(idx) < min_pts:
            continue
        cx, cy = float(np.mean(px[idx])), float(np.mean(py[idx]))
        r = float(np.max(np.hypot(px[idx] - cx, py[idx] - cy)))
        objs.append((cx, cy, r, len(idx)))
    return objs


def look_yaw(x, y, bx, by):
    """Yaw base_link supaya KAMERA (CAM_X di depan) menghadap titik (bx, by)."""
    yaw = math.atan2(by - y, bx - x)
    for _ in range(4):
        cx, cy = x + CAM_X * math.cos(yaw), y + CAM_X * math.sin(yaw)
        yaw = math.atan2(by - cy, bx - cx)
    return yaw


# =============================================================================================
# 1. Peta untuk pencocokan LiDAR
# =============================================================================================
def build_map_points(prims, spacing=0.04):
    """Titik-titik permukaan objek yang terkena berkas LiDAR (pada tinggi LIDAR_Z), dari layout.json."""
    pts = []
    for p in prims:
        if not p['collision']:
            continue
        k, s = p['kind'], p['size']
        if k == 'box':
            z0, z1 = p['z'] - s[2] / 2, p['z'] + s[2] / 2
            if not z0 < LIDAR_Z < z1:
                continue
            co, si = math.cos(p['yaw']), math.sin(p['yaw'])
            hx, hy = s[0] / 2, s[1] / 2
            edges = []
            for a in np.linspace(-hx, hx, max(2, int(s[0] / spacing) + 1)):
                edges += [(a, -hy), (a, hy)]
            for b in np.linspace(-hy, hy, max(2, int(s[1] / spacing) + 1)):
                edges += [(-hx, b), (hx, b)]
            for a, b in edges:
                pts.append((p['x'] + a * co - b * si, p['y'] + a * si + b * co))
        elif k == 'sphere':
            r = s[0]
            dz = LIDAR_Z - p['z']
            if abs(dz) >= r:
                continue
            rr = math.sqrt(r * r - dz * dz)
            for a in np.linspace(0, 2 * math.pi, max(12, int(2 * math.pi * rr / spacing)), endpoint=False):
                pts.append((p['x'] + rr * math.cos(a), p['y'] + rr * math.sin(a)))
        elif k == 'cylinder':
            r, ln = s[0], s[1]
            if not p['z'] - ln / 2 < LIDAR_Z < p['z'] + ln / 2:
                continue
            for a in np.linspace(0, 2 * math.pi, max(12, int(2 * math.pi * r / spacing)), endpoint=False):
                pts.append((p['x'] + r * math.cos(a), p['y'] + r * math.sin(a)))
    return np.unique(np.round(np.array(pts), 3), axis=0)


# =============================================================================================
# 2. Koreksi posisi (ICP LiDAR -> map)
# =============================================================================================
def _nn(q, near, near_sq):
    """Tetangga terdekat (brute force, cepat lewat perkalian matriks) -> (indeks, jarak)."""
    d2 = (q * q).sum(1)[:, None] + near_sq[None, :] - 2.0 * (q @ near.T)
    j = d2.argmin(axis=1)
    return j, np.sqrt(np.maximum(d2[np.arange(len(q)), j], 0.0))


def _compose(a, b):
    """SE2: a o b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], float(wrap(a[2] + b[2])))


def _solve_corr(target, odom_map):
    """Cari corr sehingga corr o odom_map = target."""
    dth = float(wrap(target[2] - odom_map[2]))
    c, s = math.cos(dth), math.sin(dth)
    return (float(target[0] - (c * odom_map[0] - s * odom_map[1])),
            float(target[1] - (s * odom_map[0] + c * odom_map[1])), dth)


class Localizer:
    def __init__(self, map_pts, enabled=True):
        self.map = np.asarray(map_pts, dtype=float)
        self.corr = (0.0, 0.0, 0.0)          # pose_benar = corr o pose_odometri (frame map)
        self.enabled = enabled
        self.stats = dict(ok=False, n=0, rms=0.0, dx=0.0, dy=0.0, dyaw=0.0)

    def pose(self, odom_map):
        return _compose(self.corr, odom_map) if self.enabled else tuple(odom_map)

    def update(self, odom_map, scan_pts_robot):
        """scan_pts_robot: titik LiDAR (N,2) di frame base_link. Mengembalikan pose terkoreksi."""
        if not self.enabled:
            return tuple(odom_map)
        P = self.pose(odom_map)
        s = np.asarray(scan_pts_robot, dtype=float).reshape(-1, 2)
        if len(s):
            s = s[np.hypot(s[:, 0], s[:, 1]) < 9.0]
            if len(s) > 100:
                s = s[:: int(math.ceil(len(s) / 100))]
        self.stats = dict(ok=False, n=len(s), rms=0.0, dx=0.0, dy=0.0, dyaw=0.0)
        if len(s) < 25:
            return P
        near = self.map[np.hypot(self.map[:, 0] - P[0], self.map[:, 1] - P[1]) < 10.0]
        if len(near) < 20:
            return P
        near_sq = (near * near).sum(1)
        cur, gate = P, 0.6
        for _ in range(6):
            c, sn = math.cos(cur[2]), math.sin(cur[2])
            q = np.stack([cur[0] + c * s[:, 0] - sn * s[:, 1], cur[1] + sn * s[:, 0] + c * s[:, 1]], axis=1)
            j, dist = _nn(q, near, near_sq)
            m = dist < gate
            if m.sum() < 20:
                return P
            A, B = q[m], near[j[m]]
            ca, cb = A.mean(0), B.mean(0)
            U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
            R = Vt.T @ U.T
            if np.linalg.det(R) < 0:
                Vt[-1] *= -1
                R = Vt.T @ U.T
            t = cb - R @ ca
            cur = _compose((float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0])), cur)
            gate = max(0.15, gate * 0.6)
        c, sn = math.cos(cur[2]), math.sin(cur[2])
        q = np.stack([cur[0] + c * s[:, 0] - sn * s[:, 1], cur[1] + sn * s[:, 0] + c * s[:, 1]], axis=1)
        dist = _nn(q, near, near_sq)[1]
        inl = dist < 0.12
        rms = float(np.sqrt(np.mean(dist[inl] ** 2))) if inl.any() else 9.0
        ddx, ddy, ddyaw = cur[0] - P[0], cur[1] - P[1], float(wrap(cur[2] - P[2]))
        good = (inl.sum() >= 0.55 * len(s) and inl.sum() >= 25 and rms < 0.06
                and math.hypot(ddx, ddy) < 0.5 and abs(ddyaw) < 0.3)
        self.stats = dict(ok=bool(good), n=int(inl.sum()), rms=rms, dx=ddx, dy=ddy, dyaw=ddyaw)
        if not good:
            return P
        g = 0.6                                  # sebagian koreksi tiap scan -> halus, tidak melompat
        newP = (P[0] + g * ddx, P[1] + g * ddy, float(wrap(P[2] + g * ddyaw)))
        self.corr = _solve_corr(newP, odom_map)
        return newP


# =============================================================================================
# 3. Jalur + profil kecepatan
# =============================================================================================
class Route:
    def __init__(self, xy, stops, v_max, a_lat, w_max, decel):
        self.xy = np.asarray(xy, dtype=float)
        d = np.diff(self.xy, axis=0)
        self.s = np.concatenate([[0.0], np.cumsum(np.hypot(d[:, 0], d[:, 1]))])
        self.psi = np.unwrap(np.arctan2(np.gradient(self.xy[:, 1]), np.gradient(self.xy[:, 0])))
        k = np.gradient(self.psi, self.s)
        self.kappa = np.convolve(np.pad(k, 3, mode='edge'), np.ones(7) / 7.0, mode='valid')
        ak = np.maximum(np.abs(self.kappa), 1e-6)
        v = np.minimum(v_max, np.minimum(np.sqrt(a_lat / ak), w_max / ak))
        self.stop_s = [float(self.s[i]) for i in stops]
        for i in stops:
            v[i] = 0.0
        for i in range(len(v) - 2, -1, -1):                   # pengereman mundur dari tiap titik berhenti
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * decel * (self.s[i + 1] - self.s[i])))
        self.v_prof = v

    def project(self, x, y, s_hint, back=1.0, fwd=3.0):
        """Proyeksi (x,y) ke jalur di sekitar s_hint -> (s, cte, idx). cte>0 = robot di kiri jalur."""
        i0 = max(0, int(np.searchsorted(self.s, s_hint - back)) - 1)
        i1 = min(len(self.s) - 1, int(np.searchsorted(self.s, s_hint + fwd)) + 1)
        a, b = self.xy[i0:i1], self.xy[i0 + 1:i1 + 1]
        ab = b - a
        L2 = np.maximum((ab ** 2).sum(1), 1e-9)
        t = np.clip(((x - a[:, 0]) * ab[:, 0] + (y - a[:, 1]) * ab[:, 1]) / L2, 0.0, 1.0)
        px, py = a[:, 0] + t * ab[:, 0], a[:, 1] + t * ab[:, 1]
        k = int(np.argmin(np.hypot(px - x, py - y)))
        s = float(self.s[i0 + k] + t[k] * math.sqrt(L2[k]))
        ang = math.atan2(ab[k, 1], ab[k, 0])
        cte = float(-(x - px[k]) * math.sin(ang) + (y - py[k]) * math.cos(ang))
        return s, cte, i0 + k

    def at(self, s):
        s = float(np.clip(s, 0.0, self.s[-1]))
        return (float(np.interp(s, self.s, self.xy[:, 0])), float(np.interp(s, self.s, self.xy[:, 1])),
                float(np.interp(s, self.s, self.psi)), float(np.interp(s, self.s, self.kappa)),
                float(np.interp(s, self.s, self.v_prof)))


# =============================================================================================
# 4. Misi: ikuti rute koordinat + foto kotak
# =============================================================================================
class Mission:
    def __init__(self, track, finish_index, inspections, spawn, map_pts, **kw):
        self.p = {**DEFAULTS, **kw}
        p = self.p
        self.spawn = tuple(spawn)
        self.insp = sorted(inspections, key=lambda d: d['view_idx'])
        stops = [d['view_idx'] for d in self.insp] + [int(finish_index)]
        self.stop_kind = ['photo'] * len(self.insp) + ['finish']
        self.route = Route(np.asarray(track)[:finish_index + 1], stops, p['v_max'], p['a_lat'], p['w_max'], p['decel'])
        self.loc = Localizer(map_pts, enabled=p['use_loc'] > 0.5)
        self.stop_i = 0
        self.s = 0.0
        self.state = 'DRIVE'
        self.t_state = 0.0
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.t_last = None
        self.photo_log = []
        self.pose = tuple(spawn)

    # ------------------------------------------------------------------ sensor
    def on_odom(self, odom_map):
        self.pose = self.loc.pose(odom_map)

    def on_scan(self, odom_map, pts_robot):
        self.pose = self.loc.update(odom_map, pts_robot)
        return self.loc.stats

    # ------------------------------------------------------------------ util
    def _set(self, st, t):
        self.state, self.t_state = st, t

    def _ramp(self, v, w, dt):
        p = self.p
        lim = (p['accel'] if abs(v) > abs(self.v_cmd) else p['decel'] * 1.5) * dt
        self.v_cmd += float(np.clip(v - self.v_cmd, -lim, lim))
        self.w_cmd += float(np.clip(w - self.w_cmd, -3.0 * dt, 3.0 * dt))
        return self.v_cmd, self.w_cmd

    @staticmethod
    def _front_scale(pts):
        """Pelambat darurat bila ada objek di depan dalam lajur badan mobil."""
        if pts is None or len(pts) == 0:
            return 1.0
        pts = np.asarray(pts).reshape(-1, 2)
        m = (pts[:, 0] > FRONT_X - 0.1) & (pts[:, 0] < FRONT_X + 1.6) & (np.abs(pts[:, 1]) < HALF_W + 0.08)
        if not m.any():
            return 1.0
        return float(np.clip((float(pts[m, 0].min()) - FRONT_X - 0.12) / 0.7, 0.0, 1.0))

    @staticmethod
    def _rot(err, rot_w):
        return math.copysign(min(rot_w, max(0.12, 1.6 * abs(err))), err)

    # ------------------------------------------------------------------ kontrol utama
    def update(self, t, v_meas, w_meas, pts_robot):
        """Dipanggil ~20 Hz. Mengembalikan (v, w, info). info['event']=='capture' saat harus memotret."""
        p = self.p
        dt = 0.05 if self.t_last is None else float(np.clip(t - self.t_last, 1e-3, 0.3))
        self.t_last = t
        x, y, yaw = self.pose
        info = dict(state=self.state, stop=self.stop_i, event=None, cte=0.0, s_rem=0.0, yaw_err=0.0)
        if self.state == 'DONE':
            v, w = self._ramp(0.0, 0.0, dt)
            return v, w, info
        rt = self.route
        stop_s = rt.stop_s[self.stop_i]
        kind = self.stop_kind[self.stop_i]
        cur = self.insp[self.stop_i] if kind == 'photo' else None
        info['name'] = cur['name'] if cur else 'FINISH'

        if self.state == 'DRIVE':                               # Stanley + feedforward kelengkungan
            self.s, cte, _ = rt.project(x, y, self.s)
            s_rem = stop_s - self.s
            info.update(cte=cte, s_rem=s_rem)
            _, _, psi, kap, vprof = rt.at(self.s + 0.15)
            v_t = min(vprof, math.sqrt(2 * p['decel'] * 0.8 * max(s_rem, 0.0)))
            if s_rem > 0.03:
                v_t = max(v_t, 0.05)
            v_t *= float(np.clip(1.0 - abs(cte) / 0.45, 0.3, 1.0))
            v_t *= self._front_scale(pts_robot)
            tgt = psi - math.atan2(p['k_cte'] * cte, max(abs(self.v_cmd), 0.12) + 0.2)
            err = wrap(tgt - yaw)
            if abs(err) > 0.9:
                v_t = 0.0                                       # salah arah jauh -> putar dulu
            else:
                v_t *= float(np.clip(1.0 - abs(err) / 0.9, 0.25, 1.0))
            wl = p['rot_w'] if v_t == 0 else 1.4
            w_t = float(np.clip(self.v_cmd * kap + p['k_head'] * err, -wl, wl))
            v, w = self._ramp(v_t, w_t, dt)
            info['yaw_err'] = err
            if s_rem < 0.04 and abs(v_meas) < 0.05:
                self.v_cmd = 0.0
                if kind == 'finish':
                    self._set('DONE', t)
                    info['event'] = 'finish'
                else:
                    self._set('ALIGN', t)
            return v, w, info

        if self.state == 'ALIGN':                               # putar di tempat menghadap kotak
            err = wrap(look_yaw(x, y, *cur['center']) - yaw)
            v, w = self._ramp(0.0, self._rot(err, p['rot_w']) if abs(err) > 0.012 else 0.0, dt)
            if abs(err) < 0.02 and abs(w_meas) < 0.05:
                self.w_cmd = 0.0
                self._set('SETTLE', t)
            info['yaw_err'] = err
            return v, w, info

        if self.state == 'SETTLE':                              # diam sebentar supaya gambar tidak buram
            v, w = self._ramp(0.0, 0.0, dt)
            if t - self.t_state >= p['settle'] and abs(w_meas) < 0.03 and abs(v_meas) < 0.03:
                self._set('SHOOT', t)
                info['event'] = 'capture'
                info['view'] = dict(name=cur['name'], color=cur['color'], center=cur['center'], pose=(x, y, yaw))
            return v, w, info

        if self.state == 'SHOOT':                               # menunggu node menyimpan foto
            v, w = self._ramp(0.0, 0.0, dt)
            return v, w, info

        if self.state == 'RETURN':                              # putar kembali searah rute
            err = wrap(rt.at(stop_s)[2] - yaw)
            v, w = self._ramp(0.0, self._rot(err, p['rot_w']) if abs(err) > 0.02 else 0.0, dt)
            if abs(err) < 0.04 and abs(w_meas) < 0.05:
                self.w_cmd = 0.0
                self.stop_i += 1
                self.s = stop_s + 0.02
                self._set('DRIVE', t)
            info['yaw_err'] = err
            return v, w, info
        return 0.0, 0.0, info

    def photo_done(self, t, ok, path=''):
        """Dipanggil node setelah gambar disimpan -> robot kembali ke jalur."""
        if self.state == 'SHOOT':
            self.photo_log.append(dict(name=self.insp[self.stop_i]['name'], ok=bool(ok), path=path))
            self._set('RETURN', t)

    def box_in_view(self, pts_robot):
        """Cek dengan LiDAR: titik kotak target yang terlihat -> (jumlah titik, jarak terdekat dari kamera)."""
        d = self.insp[min(self.stop_i, len(self.insp) - 1)]
        x, y, yaw = self.pose
        pts = np.asarray(pts_robot).reshape(-1, 2)
        c, s = math.cos(yaw), math.sin(yaw)
        mx, my = x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]
        m = (np.abs(mx - d['center'][0]) < d['size'][0] / 2 + 0.15) & (np.abs(my - d['center'][1]) < d['size'][1] / 2 + 0.15)
        if not m.any():
            return 0, float('inf')
        return int(m.sum()), float(np.min(np.hypot(pts[m, 0] - CAM_X, pts[m, 1])))
