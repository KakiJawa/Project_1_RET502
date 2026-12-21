#!/usr/bin/env python3
"""Uji integrasi node ROS 2 TANPA ROS: modul rclpy/pesan ditiru, node asli (waypoint_navigator.py) dijalankan
penuh (callback odom/scan/kamera, state foto, simpan PNG) terhubung ke mobil + LiDAR virtual."""
import math
import os
import sys
import tempfile
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'scripts'))


class NS:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def mod(name, **kw):
    m = types.ModuleType(name)
    m.__dict__.update(kw)
    sys.modules[name] = m
    return m


class Vec3:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x, self.y, self.z = x, y, z


class Twist:
    def __init__(self):
        self.linear, self.angular = Vec3(), Vec3()


class Quat:
    def __init__(self):
        self.x = self.y = self.z = 0.0
        self.w = 1.0


class Marker:
    ADD, DELETEALL = 0, 3
    ARROW, SPHERE, CYLINDER, LINE_STRIP, SPHERE_LIST, TEXT_VIEW_FACING = 0, 2, 3, 4, 7, 9

    def __init__(self):
        self.header = NS(frame_id='')
        self.pose = NS(position=Vec3(), orientation=Quat())
        self.scale, self.color, self.points, self.text = Vec3(), NS(r=0, g=0, b=0, a=0), [], ''
        self.ns, self.id, self.type, self.action = '', 0, 0, 0


class MarkerArray:
    def __init__(self):
        self.markers = []


class Odometry:
    def __init__(self):
        self.pose = NS(pose=NS(position=Vec3(), orientation=Quat()))
        self.twist = NS(twist=NS(linear=Vec3(), angular=Vec3()))


class LaserScan:
    pass


class Image:
    pass


T_NOW = [0.0]
LOG = []


class Logger:
    def info(self, m):
        LOG.append(('I', T_NOW[0], m))

    warn = info

    def error(self, m):
        LOG.append(('E', T_NOW[0], m))


class Pub:
    def __init__(self):
        self.last, self.n = None, 0

    def publish(self, m):
        self.last = m
        self.n += 1


class Node:
    def __init__(self, name):
        self._p, self.timers, self.subs, self.pubs = {}, [], {}, {}

    def declare_parameter(self, k, v):
        self._p[k] = v

    def get_parameter(self, k):
        return NS(value=self._p[k])

    def create_publisher(self, typ, topic, qos):
        self.pubs[topic] = Pub()
        return self.pubs[topic]

    def create_subscription(self, typ, topic, cb, qos):
        self.subs[topic] = cb

    def create_timer(self, period, cb):
        self.timers.append((period, cb))

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=int(T_NOW[0] * 1e9)))

    def get_logger(self):
        return Logger()


mod('rclpy', init=lambda: None, spin=lambda n: None, try_shutdown=lambda: None)
mod('rclpy.node', Node=Node)
mod('rclpy.qos', DurabilityPolicy=NS(TRANSIENT_LOCAL=1), ReliabilityPolicy=NS(RELIABLE=1), QoSProfile=lambda **k: None,
    qos_profile_sensor_data=None)
mod('ament_index_python'); mod('ament_index_python.packages', get_package_share_directory=lambda p: ROOT)
mod('geometry_msgs'); mod('geometry_msgs.msg', Point=Vec3, Twist=Twist)
mod('nav_msgs'); mod('nav_msgs.msg', Odometry=Odometry)
mod('sensor_msgs'); mod('sensor_msgs.msg', Image=Image, LaserScan=LaserScan)
mod('visualization_msgs'); mod('visualization_msgs.msg', Marker=Marker, MarkerArray=MarkerArray)

import simworld as W  # noqa: E402
import waypoint_navigator as WN  # noqa: E402
from nav_core import wrap  # noqa: E402

W.rng = np.random.default_rng(5)
W.drift = 2.0
tmp = tempfile.mkdtemp()
node_cls = WN.NavNode
orig_init = node_cls.__init__
node = node_cls.__new__(node_cls)
Node.__init__(node, 'waypoint_navigator')
orig_init_body = node_cls.__init__
# NavNode.__init__ memanggil super().__init__('waypoint_navigator') -> pakai stub
node_cls.__init__(node)
node._p['photo_dir'] = tmp
node.photo_dir = tmp
os.makedirs(tmp, exist_ok=True)

car = W.Car()
dt, t = 0.05, 0.0
ang = W.ANG
cmd = node.pubs['cmd_vel']
cte_list = []
s_true = 0.0
rt = node.mis.route
frame = 0
while t < 400.0 and not node.finished:
    T_NOW[0] = t
    # --- sensor -> node
    o = Odometry()
    o.pose.pose.position.x, o.pose.pose.position.y = car.ox, car.oy
    o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(car.oyaw / 2), math.cos(car.oyaw / 2)
    o.twist.twist.linear.x, o.twist.twist.angular.z = car.ov, car.ow
    node.subs['odom'](o)
    if frame % 2 == 0:
        sc = LaserScan()
        sc.ranges = list(np.where(np.isfinite(r := W.lidar_raw(car.x, car.y, car.yaw)), r, float('inf')))
        sc.angle_min, sc.angle_increment, sc.range_min, sc.range_max = float(ang[0]), float(ang[1] - ang[0]), 0.12, 12.0
        node.subs['scan'](sc)
    im = Image()
    im.width, im.height, im.step, im.encoding = 64, 48, 64 * 3, 'rgb8'
    im.data = bytes(np.full((48, 64, 3), (frame * 3) % 255, dtype=np.uint8).tobytes())
    node.subs['camera/image_raw'](im)
    node.loop()
    cm = cmd.last
    v, w = (cm.linear.x, cm.angular.z) if cm else (0.0, 0.0)
    car.step(v, w, dt)
    t += dt
    frame += 1
    s_true, cte, _ = rt.project(car.x, car.y, s_true, back=1.5, fwd=4.0)
    if node.mis.state == 'DRIVE':
        cte_list.append(abs(cte))

print('--- cuplikan log node (peristiwa penting) ---')
for lvl, tt, m in LOG:
    if '[FOTO]' in m or 'SELESAI' in m or 'aktif' in m or lvl == 'E':
        print(f'{lvl} t={tt:6.1f}s  {m}')
print('--- contoh baris status berkala ---')
st = [m for lvl, tt, m in LOG if m.startswith(('DRIVE', 'ALIGN', 'SETTLE', 'RETURN'))]
for m in st[::max(1, len(st) // 4)][:4]:
    print(m)
files = sorted(os.listdir(tmp))
print('file foto:', files)
for f in files:
    d = open(os.path.join(tmp, f), 'rb').read()
    print(f'  {f}: {len(d)} byte, header PNG {"OK" if d[:8] == b"\x89PNG\r\n\x1a\n" else "RUSAK"}')
print('topik /inspection/photo dipublikasikan:', node.pubs['inspection/photo'].n, 'kali')
print(f'selesai: {node.finished}  waktu {t:.0f}s  simpangan garis rata-rata {np.mean(cte_list)*100:.1f} cm, maks {np.max(cte_list)*100:.1f} cm')
