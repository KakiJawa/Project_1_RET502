#!/usr/bin/env python3
"""Node ROS 2 v6: navigasi waypoint internal, koreksi LiDAR, deteksi visual objek, dan foto inspeksi.

Masukan : /odom, /scan, /camera/image_raw
Keluaran: /cmd_vel, /inspection/photo (foto terakhir)
Untuk RViz: /waypoints (titik inspeksi, tanpa garis rute), /detected_objects, /nav_debug (pose terkoreksi + status)
Foto disimpan di ~/uts_photos/ (ubah dengan parameter photo_dir).
"""
import json
import math
import os
import sys
import time

import numpy as np
try:
    import cv2
except ImportError:  # OpenCV diperlukan untuk deteksi visual
    cv2 = None
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_core import (DEFAULTS, LIDAR_X, Mission, build_map_points, cluster_scan, odom_to_map)  # noqa: E402
from photo_utils import image_to_rgb, write_png  # noqa: E402

PKG = 'uts_lambo_sim_v6'


def mk(ns, mid, mtype, rgba, scale, frame='map'):
    m = Marker()
    m.header.frame_id = frame
    m.ns, m.id, m.type, m.action = ns, int(mid), mtype, Marker.ADD
    m.pose.orientation.w = 1.0
    m.scale.x, m.scale.y, m.scale.z = float(scale[0]), float(scale[1]), float(scale[2])
    m.color.r, m.color.g, m.color.b, m.color.a = (float(c) for c in rgba)
    return m


def pt(x, y, z=0.05):
    return Point(x=float(x), y=float(y), z=float(z))


class NavNode(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, float(v))
        self.declare_parameter('start_delay', 3.0)
        self.declare_parameter('photo_dir', os.path.expanduser('~/uts_photos'))
        params = {k: float(self.get_parameter(k).value) for k in DEFAULTS}
        self.photo_dir = os.path.expanduser(str(self.get_parameter('photo_dir').value))
        os.makedirs(self.photo_dir, exist_ok=True)

        with open(os.path.join(get_package_share_directory(PKG), 'config', 'layout.json')) as f:
            lay = json.load(f)
        self.spawn = [float(x) for x in lay['spawn']]
        self.track = lay['track']
        self.fin = int(lay['finish_index'])
        self.insp = lay['inspections']
        self.mis = Mission(self.track, self.fin, self.insp, self.spawn, build_map_points(lay['prims']), **params)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_wp = self.create_publisher(MarkerArray, 'waypoints', latched)
        self.pub_obj = self.create_publisher(MarkerArray, 'detected_objects', 5)
        self.pub_dbg = self.create_publisher(MarkerArray, 'nav_debug', 5)
        self.pub_photo = self.create_publisher(Image, 'inspection/photo', latched)
        self.pub_detected_image = self.create_publisher(Image, 'camera/detections', 5)
        self.last_annotated_img = None
        self.last_detection_log = 0.0
        if cv2 is None:
            self.get_logger().error('OpenCV tidak ditemukan; deteksi warna/bentuk kamera tidak aktif. Install python3-opencv.')
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)

        self.odom_map = None
        self.v_meas = self.w_meas = 0.0
        self.pts = np.zeros((0, 2))
        self.n_obj = 0
        self.img = None
        self.img_n = 0
        self.cap = None
        self.t_ready = None
        self.last_log = 0.0
        self.finished = False
        self.warned_img = False
        self.pub_wp.publish(self.route_markers())
        self.create_timer(5.0, lambda: self.pub_wp.publish(self.route_markers()))
        self.create_timer(0.05, self.loop)
        self.get_logger().info(f'Navigator v4 aktif: rute {self.mis.route.s[-1]:.1f} m, {len(self.insp)} titik foto, '
                               f'koreksi LiDAR {"ON" if self.mis.loc.enabled else "OFF"}. Foto -> {self.photo_dir}')

    # ------------------------------------------------------------------ sensor
    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom_map = odom_to_map(self.spawn, p.x, p.y, oyaw)
        self.v_meas, self.w_meas = float(m.twist.twist.linear.x), float(m.twist.twist.angular.z)
        self.mis.on_odom(self.odom_map)

    def on_scan(self, m):
        r = np.asarray(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < min(m.range_max, 9.5))
        px, py = r[ok] * np.cos(a[ok]) + LIDAR_X, r[ok] * np.sin(a[ok])
        self.pts = np.stack([px, py], axis=1)
        if self.odom_map is None:
            return
        st = self.mis.on_scan(self.odom_map, self.pts)
        self.loc_ok = st['ok']
        objs = [o for o in cluster_scan(px, py) if o[2] < 1.0]
        self.n_obj = len(objs)
        x, y, yaw = self.mis.pose
        c, s = math.cos(yaw), math.sin(yaw)
        arr = MarkerArray()
        clear = Marker()
        clear.header.frame_id, clear.ns, clear.action = 'map', 'objek', Marker.DELETEALL
        arr.markers.append(clear)
        for i, (cx, cy, rad, n) in enumerate(objs):
            m2 = mk('objek', i + 1, Marker.CYLINDER, (0.0, 0.9, 1.0, 0.55), (0.45, 0.45, 0.6))
            m2.pose.position.x = float(x + c * cx - s * cy)
            m2.pose.position.y = float(y + s * cx + c * cy)
            m2.pose.position.z = 0.3
            arr.markers.append(m2)
        self.pub_obj.publish(arr)

    def on_image(self, m):
        self.img = m
        self.img_n += 1
        if cv2 is None:
            return
        try:
            rgb = image_to_rgb(m.width, m.height, m.step, m.encoding, m.data).copy()
            annotated, detections = self.detect_and_annotate(rgb)
            out = Image()
            out.header = m.header
            out.height, out.width = m.height, m.width
            out.encoding = 'rgb8'
            out.is_bigendian = 0
            out.step = m.width * 3
            out.data = annotated.tobytes()
            self.last_annotated_img = out
            self.pub_detected_image.publish(out)
            now = time.monotonic()
            if detections and now - self.last_detection_log > 2.0:
                self.last_detection_log = now
                summary = ', '.join(f"{d['color']} {d['shape']}" for d in detections[:5])
                self.get_logger().info(f'[DETEKSI KAMERA] {summary}')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'Deteksi kamera gagal memproses frame: {e}')

    @staticmethod
    def detect_and_annotate(rgb):
        """Deteksi objek berwarna sederhana; hasilnya kotak + label warna dan bentuk."""
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        # Rentang HSV OpenCV. Ini deteksi berbasis warna, bukan model AI terlatih.
        color_ranges = {
            'merah': [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
            'kuning': [((18, 80, 70), (38, 255, 255))],
            'hijau': [((38, 65, 45), (88, 255, 255))],
            'biru': [((90, 70, 45), (135, 255, 255))],
            'oranye': [((8, 100, 70), (20, 255, 255))],
        }
        canvas = rgb.copy()
        detections = []
        h, w = rgb.shape[:2]
        min_area = max(180, int(h * w * 0.0007))
        max_area = int(h * w * 0.35)
        for color, ranges in color_ranges.items():
            mask = np.zeros((h, w), dtype=np.uint8)
            for low, high in ranges:
                mask |= cv2.inRange(hsv, np.array(low, dtype=np.uint8), np.array(high, dtype=np.uint8))
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < min_area or area > max_area:
                    continue
                x, y, bw, bh = cv2.boundingRect(contour)
                perimeter = cv2.arcLength(contour, True)
                circularity = (4.0 * math.pi * area / (perimeter * perimeter)) if perimeter > 0 else 0.0
                approx = cv2.approxPolyDP(contour, 0.04 * perimeter, True)
                ratio = bw / float(max(bh, 1))
                if circularity > 0.78:
                    shape = 'bulat'
                elif len(approx) == 4 and 0.72 <= ratio <= 1.38:
                    shape = 'kotak'
                elif len(approx) == 4:
                    shape = 'persegi panjang'
                else:
                    shape = 'bentuk tak beraturan'
                # RGB untuk gambar yang ditampilkan di ROS Image.
                color_rgb = {'merah': (255, 60, 60), 'kuning': (255, 230, 40),
                             'hijau': (40, 255, 80), 'biru': (40, 150, 255),
                             'oranye': (255, 145, 30)}[color]
                label = f'{color} - {shape}'
                # Kotak dan label dibuat besar agar mudah dibaca di RViz.
                thickness = max(3, int(round(min(h, w) / 180)))
                font_scale = max(0.8, min(1.15, w / 600.0))
                font_thickness = max(2, int(round(font_scale * 2.5)))
                label_y = max(30, y - 12)
                (tw, th), baseline = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, font_thickness)
                cv2.rectangle(canvas, (x, y), (x + bw, y + bh), color_rgb, thickness)
                # Latar gelap membuat tulisan tetap terbaca pada objek berwarna terang.
                bg_top = max(0, label_y - th - baseline - 8)
                cv2.rectangle(canvas, (x, bg_top), (min(w - 1, x + tw + 12), label_y + baseline + 4), (20, 20, 20), -1)
                cv2.putText(canvas, label, (x + 5, label_y), cv2.FONT_HERSHEY_SIMPLEX,
                            font_scale, color_rgb, font_thickness, cv2.LINE_AA)
                detections.append({'color': color, 'shape': shape, 'bbox': (x, y, bw, bh), 'area': area})
        detections.sort(key=lambda d: d['area'], reverse=True)
        return canvas, detections

    # ------------------------------------------------------------------ RViz
    def route_markers(self):
        arr = MarkerArray()
        # Rute tetap dipakai secara internal untuk navigasi, tetapi tidak digambar
        # sebagai garis di RViz agar visualisasi tidak menyerupai line follower.
        for i, d in enumerate(self.insp):
            vx, vy = d['view_xy']
            sp = mk('titik_foto', 10 + i, Marker.SPHERE, (1.0, 0.5, 0.0, 0.95), (0.35, 0.35, 0.35))
            sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = vx, vy, 0.2
            ar = mk('arah_foto', 20 + i, Marker.ARROW, (1.0, 0.5, 0.0, 0.9), (0.9, 0.08, 0.08))
            ar.points = [pt(vx, vy, 0.25), pt(vx + 1.2 * math.cos(d['look_yaw']), vy + 1.2 * math.sin(d['look_yaw']), 0.25)]
            ar.pose.orientation.w = 1.0
            tx = mk('nama_foto', 30 + i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), (0.0, 0.0, 0.4))
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = vx, vy, 0.8
            tx.text = f"FOTO {d['name']}"
            arr.markers += [sp, ar, tx]
        return arr

    def debug_markers(self, info):
        arr = MarkerArray()
        x, y, yaw = self.mis.pose
        ar = mk('pose', 0, Marker.ARROW, (0.2, 1.0, 0.2, 1.0), (0.9, 0.12, 0.12))
        ar.points = [pt(x, y, 0.5), pt(x + 0.9 * math.cos(yaw), y + 0.9 * math.sin(yaw), 0.5)]
        tx = mk('status', 1, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 0.2, 1.0), (0.0, 0.0, 0.45))
        tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = x, y, 1.1
        names = {'DRIVE': 'JALAN', 'ALIGN': 'MENGHADAP KOTAK', 'SETTLE': 'DIAM', 'SHOOT': 'MEMOTRET',
                 'RETURN': 'KEMBALI KE RUTE', 'DONE': 'SELESAI'}
        tx.text = names.get(self.mis.state, self.mis.state)
        arr.markers += [ar, tx]
        return arr

    # ------------------------------------------------------------------ foto
    def begin_capture(self, view, t):
        n, dmin = self.mis.box_in_view(self.pts)
        dtxt = f'{dmin:.2f} m' if math.isfinite(dmin) else '-'
        self.cap = dict(view=view, t0=t, n0=self.img_n)
        self.get_logger().info(f"[FOTO] {view['name']}: robot berhenti & menghadap kotak "
                               f'(LiDAR melihat {n} titik kotak, jarak muka {dtxt}). Mengambil gambar ...')

    def handle_capture(self, t):
        cap = self.cap
        if cap is None:
            self.mis.photo_done(t, False)
            return
        if self.img is not None and self.img_n - cap['n0'] >= 2:
            name = cap['view']['name'].replace(' ', '').replace('(', '_').replace(')', '').lower()
            path = os.path.join(self.photo_dir, f"foto_{name}_{time.strftime('%Y%m%d_%H%M%S')}.png")
            try:
                m = self.last_annotated_img if self.last_annotated_img is not None else self.img
                write_png(path, image_to_rgb(m.width, m.height, m.step, m.encoding, m.data))
                self.pub_photo.publish(m)
                self.get_logger().info(f'[FOTO] tersimpan: {path}. Kembali mengikuti rute ...')
                self.mis.photo_done(t, True, path)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'[FOTO] gagal menyimpan: {e}')
                self.mis.photo_done(t, False)
            self.cap = None
        elif t - cap['t0'] > self.mis.p['shoot_timeout']:
            self.get_logger().error('[FOTO] tidak ada gambar dari /camera/image_raw (cek: ros2 topic hz /camera/image_raw). '
                                    'Lanjut mengikuti rute tanpa foto.')
            self.mis.photo_done(t, False)
            self.cap = None

    # ------------------------------------------------------------------ kontrol
    def send(self, v, w):
        c = Twist()
        c.linear.x, c.angular.z = float(v), float(w)
        self.pub_cmd.publish(c)

    def loop(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.odom_map is None:
            self.send(0.0, 0.0)
            if t - self.last_log > 3.0:
                self.last_log = t
                self.get_logger().warn('Belum ada data /odom. Cek: ros2 topic list | grep odom '
                                       '(bridge/Gazebo belum siap, atau simulasi di-pause).')
            return
        if self.t_ready is None:
            self.t_ready = t
            self.get_logger().info('/odom diterima, robot mulai bergerak sebentar lagi ...')
        if t - self.t_ready < self.get_parameter('start_delay').value:
            self.send(0.0, 0.0)
            return
        v, w, info = self.mis.update(t, self.v_meas, self.w_meas, self.pts)
        if info['event'] == 'capture':
            self.begin_capture(info['view'], t)
        if self.mis.state == 'SHOOT':
            self.handle_capture(t)
        self.send(v, w)
        self.pub_dbg.publish(self.debug_markers(info))
        if info['event'] == 'finish' and not self.finished:
            self.finished = True
            ok = sum(1 for d in self.mis.photo_log if d['ok'])
            self.get_logger().info(f'SELESAI: titik akhir rute tercapai. Foto berhasil {ok}/{len(self.insp)} di {self.photo_dir}')
        if t - self.last_log > 2.0 and not self.finished:
            self.last_log = t
            st = self.mis.loc.stats
            self.get_logger().info(
                f"{self.mis.state:6s} tujuan: {info.get('name', '')}  sisa {info['s_rem']:.1f} m  "
                f"simpangan rute {info['cte'] * 100:+.1f} cm  v {v:.2f}  w {w:.2f}  "
                f"koreksi LiDAR {'ok' if st['ok'] else 'tidak'} (geser {math.hypot(st['dx'], st['dy']) * 100:.1f} cm, "
                f'{st["n"]} titik cocok)')


def main():
    rclpy.init()
    node = NavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.send(0.0, 0.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
