#!/usr/bin/env python
# -*- coding: utf-8 -*-
from __future__ import print_function
import cv2
import json
import math
import os
import sys
import threading
import time
import SocketServer
from BaseHTTPServer import BaseHTTPRequestHandler, HTTPServer

import numpy as np
import rospy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped

try:
    import tf
except ImportError:
    tf = None

ROOT = os.path.expanduser('~/omni_chess')
PORT = int(os.environ.get('JETSON_MONITOR_PORT', '8765'))
# Expose the monitor on the Jetson LAN interface so a browser on the host
# machine can open it directly.  Override with JETSON_MONITOR_BIND=127.0.0.1
# when an SSH tunnel is preferred.
BIND = os.environ.get('JETSON_MONITOR_BIND', '0.0.0.0')


class State(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.status = ''
        self.diag = ''
        self.pose = None
        self.pose_stamp = 0.0
        self.map_grid = self._load_fallback_map()
        self.map_is_demo = True
        self.map_label = 'DEMO: waiting for /map'
        self.map_stamp = 0.0
        self.global_costmap = None
        self.global_costmap_stamp = 0.0
        self.local_costmap = None
        self.local_costmap_stamp = 0.0
        self.global_path = None
        self.local_path = None
        self.scan = None
        self.tf_listener = None
        self.scan_stamp = 0.0
        self.scan_count = 0
        self.scan_periods = []
        self.odom_stamp = 0.0
        self.odom_count = 0

    @staticmethod
    def _grid_from_values(values, width, height, resolution, origin_x, origin_y,
                          origin_yaw=0.0, frame_id='map', stamp=0.0):
        data = np.asarray(values, dtype=np.int16).reshape((int(height), int(width)))
        return {
            'data': data.copy(),
            'width': int(width),
            'height': int(height),
            'resolution': float(resolution),
            'origin': (float(origin_x), float(origin_y), float(origin_yaw)),
            'frame_id': frame_id or 'map',
            'stamp': float(stamp),
        }

    def _load_fallback_map(self):
        """Load the regulation pitch perimeter for the disconnected state.

        This fallback is used only before ROS delivers /map. The competition
        field has no fixed interior obstacles, so the monitor must never invent
        barriers when the real map is a perimeter-only OccupancyGrid.
        """
        path = os.path.join(ROOT, 'chess', 'pitch.pgm')
        image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if image is None:
            image = np.full((210, 310), 254, dtype=np.uint8)
            image[[0, -1], :] = 0
            image[:, [0, -1]] = 0
        height, width = image.shape[:2]
        resolution = 0.01
        origin_x, origin_y = -0.05, -0.05
        # PGM rows run top-to-bottom. OccupancyGrid rows run bottom-to-top.
        occupancy = np.flipud(np.where(image < 100, 100, 0).astype(np.int16))

        return self._grid_from_values(occupancy.ravel(), width, height, resolution,
                                      origin_x, origin_y, frame_id='map')

    @classmethod
    def _grid_from_message(cls, msg):
        origin = msg.info.origin
        q = origin.orientation
        # Occupancy maps normally have zero roll and pitch. Keep the yaw term
        # so rotated maps still line up with the base map in the monitor.
        yaw = 2.0 * math.atan2(q.z, q.w)
        stamp = msg.header.stamp.to_sec() if msg.header.stamp else 0.0
        return cls._grid_from_values(msg.data, msg.info.width, msg.info.height,
                                     msg.info.resolution, origin.position.x,
                                     origin.position.y, yaw, msg.header.frame_id,
                                     stamp)

    def map_cb(self, msg):
        incoming = self._grid_from_message(msg)
        with self.lock:
            # Always render the OccupancyGrid received from ROS. The
            # competition map is a perimeter-only map and must not be replaced
            # by a fabricated obstacle layout.
            self.map_grid = incoming
            self.map_is_demo = False
            self.map_label = '/map'
            self.map_stamp = time.time()

    @staticmethod
    def _is_perimeter_only_pitch(grid):
        if (grid['width'], grid['height']) != (310, 210):
            return False
        if abs(grid['resolution'] - 0.01) > 1e-6:
            return False
        band = max(2, int(round(0.12 / grid['resolution'])))
        if grid['height'] <= 2 * band or grid['width'] <= 2 * band:
            return False
        interior = grid['data'][band:-band, band:-band]
        return not np.any(interior >= 65)

    def global_costmap_cb(self, msg):
        with self.lock:
            self.global_costmap = self._grid_from_message(msg)
            self.global_costmap_stamp = time.time()

    def local_costmap_cb(self, msg):
        with self.lock:
            self.local_costmap = self._grid_from_message(msg)
            self.local_costmap_stamp = time.time()

    @staticmethod
    def _path_from_message(msg):
        stamp = msg.header.stamp.to_sec() if msg.header.stamp else 0.0
        return {
            'frame_id': msg.header.frame_id or 'map',
            'stamp': stamp,
            'points': [(float(p.pose.position.x), float(p.pose.position.y))
                       for p in msg.poses],
        }

    def global_path_cb(self, msg):
        with self.lock:
            self.global_path = self._path_from_message(msg)

    def local_path_cb(self, msg):
        with self.lock:
            self.local_path = self._path_from_message(msg)

    def status_cb(self, msg):
        with self.lock:
            self.status = msg.data

    def diag_cb(self, msg):
        with self.lock:
            self.diag = msg.data

    def scan_cb(self, msg):
        now = time.time()
        with self.lock:
            if self.scan_stamp:
                self.scan_periods.append(now - self.scan_stamp)
                self.scan_periods = self.scan_periods[-20:]
            self.scan_stamp = now
            self.scan_count += 1
            self.scan = {
                'ranges': np.asarray(msg.ranges, dtype=np.float32).copy(),
                'angle_min': float(msg.angle_min),
                'angle_increment': float(msg.angle_increment),
                'range_min': float(msg.range_min),
                'range_max': float(msg.range_max),
                'frame_id': msg.header.frame_id or 'base_link',
            }

    def odom_cb(self, msg):
        with self.lock:
            self.odom_stamp = time.time()
            self.odom_count += 1

    def pose_cb(self, msg):
        q = msg.pose.pose.orientation
        yaw = 2.0 * np.arctan2(q.z, q.w)
        with self.lock:
            self.pose = [msg.pose.pose.position.x, msg.pose.pose.position.y, float(yaw)]
            self.pose_stamp = time.time()

    def health(self, camera):
        with self.lock:
            periods = list(self.scan_periods)
            scan_hz = (1.0 / (sum(periods) / len(periods))) if periods else 0.0
            return {
                'status': self.status,
                'diag': self.diag,
                'pose': self.pose,
                'pose_age_s': (time.time() - self.pose_stamp) if self.pose_stamp else None,
                'scan_hz': round(scan_hz, 2),
                'scan_age_s': (time.time() - self.scan_stamp) if self.scan_stamp else None,
                'scan_count': self.scan_count,
                'odom_age_s': (time.time() - self.odom_stamp) if self.odom_stamp else None,
                'odom_count': self.odom_count,
                'map_source': self.map_label,
                'global_costmap': bool(self.global_costmap),
                'local_costmap': bool(self.local_costmap),
                'camera_fps': round(camera.fps, 2),
                'camera_age_s': camera.age(),
                'camera_error': camera.error,
                'ros_ok': not rospy.is_shutdown(),
            }

    @staticmethod
    def _grid_image(grid):
        data = grid['data']
        # Flip to image coordinates. OccupancyGrid y=0 is at the bottom.
        data = np.flipud(data)
        image = np.full((grid['height'], grid['width'], 3), 155, dtype=np.uint8)
        image[data == 0] = (248, 248, 248)
        unknown = data < 0
        image[unknown] = (135, 135, 135)
        partial = (data > 0) & (data < 65)
        if np.any(partial):
            shade = np.clip(248 - data[partial] * 2, 55, 248).astype(np.uint8)
            image[partial] = np.column_stack((shade, shade, shade))
        image[data >= 65] = (25, 25, 25)
        return image

    @staticmethod
    def _world_to_pixel(grid, x, y):
        ox, oy, yaw = grid['origin']
        dx, dy = np.asarray(x, dtype=np.float64) - ox, np.asarray(y, dtype=np.float64) - oy
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        return lx / grid['resolution'], grid['height'] - 1 - ly / grid['resolution']

    @staticmethod
    def _grid_cell_world(grid, xs, ys):
        ox, oy, yaw = grid['origin']
        r = grid['resolution']
        lx, ly = (np.asarray(xs, dtype=np.float64) + .5) * r, (np.asarray(ys, dtype=np.float64) + .5) * r
        c, s = math.cos(yaw), math.sin(yaw)
        return ox + c * lx - s * ly, oy + s * lx + c * ly

    def _frame_transform(self, frame_id, stamp):
        frame_id = (frame_id or '').lstrip('/')
        if not frame_id or frame_id == 'map':
            return 0., 0., 0.
        if self.tf_listener is None or tf is None:
            return None
        try:
            when = rospy.Time.from_sec(stamp) if stamp else rospy.Time(0)
            trans, quat = self.tf_listener.lookupTransform('map', frame_id, when)
            return (float(trans[0]), float(trans[1]),
                    2.0 * math.atan2(float(quat[2]), float(quat[3])))
        except Exception:
            return None

    @staticmethod
    def _apply_transform(x, y, transform):
        if transform is None:
            return None, None
        tx, ty, yaw = transform
        c, s = math.cos(yaw), math.sin(yaw)
        return tx + c * x - s * y, ty + s * x + c * y

    def _draw_costmap(self, image, base_grid, grid, label, color_alpha, transform=None):
        if grid is None:
            return False
        data = grid['data']
        ys, xs = np.where(data > 0)
        if len(xs) == 0:
            return False
        # Keep rendering bounded when a high-resolution map is published.
        step = max(1, int(math.ceil(len(xs) / 90000.0)))
        xs, ys, costs = xs[::step], ys[::step], data[ys, xs][::step]
        wx, wy = self._grid_cell_world(grid, xs, ys)
        if transform is not None:
            tx, ty, yaw = transform
            c, s = math.cos(yaw), math.sin(yaw)
            wx, wy = tx + c * wx - s * wy, ty + s * wx + c * wy
        px, py = self._world_to_pixel(base_grid, wx, wy)
        px = np.rint(px).astype(np.int32)
        py = np.rint(py).astype(np.int32)
        valid = ((px >= 0) & (px < image.shape[1]) & (py >= 0) & (py < image.shape[0]))
        px, py, costs = px[valid], py[valid], costs[valid]
        if not len(px):
            return False
        overlay = image.copy()
        for x, y, cost in zip(px, py, costs):
            value = min(1.0, max(0.0, float(cost) / 100.0))
            # Low inflation is green/cyan, high cost is orange/red, matching
            # the visual meaning of RViz's costmap color scheme.
            bgr = (int(40 * (1.0 - value)), int(225 * (1.0 - value)), int(255 * value))
            overlay[y, x] = bgr
        cv2.addWeighted(overlay, color_alpha, image, 1.0 - color_alpha, 0, image)
        return True

    @staticmethod
    def _derived_inflation(grid, radius=0.10):
        data = grid['data']
        obstacle = data >= 65
        if not np.any(obstacle):
            return None
        # costmap_2d's rule is distance from a lethal cell. Use the same
        # configured 0.10 m radius and exponential cost falloff (factor 7).
        free = (~obstacle).astype(np.uint8)
        distance = cv2.distanceTransform(free, cv2.DIST_L2, 5) * grid['resolution']
        result = np.zeros_like(data, dtype=np.int16)
        result[obstacle] = 100
        near = (~obstacle) & (distance <= radius)
        result[near] = np.clip(253.0 * np.exp(-7.0 * distance[near]), 1, 99).astype(np.int16)
        return dict(grid, data=result)

    def _draw_path(self, image, base_grid, path, color, width):
        if not path or not path['points']:
            return False
        transform = self._frame_transform(path['frame_id'], path['stamp'])
        if transform is None:
            return False
        points = []
        for x, y in path['points']:
            if path['frame_id'] != 'map':
                x, y = self._apply_transform(x, y, transform)
            px, py = self._world_to_pixel(base_grid, x, y)
            points.append((int(round(float(px))), int(round(float(py)))))
        if len(points) > 1:
            cv2.polylines(image, [np.asarray(points, dtype=np.int32)], False, color, width, cv2.LINE_AA)
            return True
        return False

    def _draw_laser(self, image, base_grid, pose, scan):
        if pose is None or scan is None:
            return False
        ranges = scan['ranges']
        angles = scan['angle_min'] + np.arange(len(ranges), dtype=np.float32) * scan['angle_increment']
        valid = np.isfinite(ranges) & (ranges >= scan['range_min']) & (ranges <= min(3.0, scan['range_max']))
        if not np.any(valid):
            return False
        x, y, yaw = pose
        ranges, angles = ranges[valid], angles[valid]
        wx = x + ranges * np.cos(yaw + angles)
        wy = y + ranges * np.sin(yaw + angles)
        px, py = self._world_to_pixel(base_grid, wx, wy)
        px, py = np.rint(px).astype(np.int32), np.rint(py).astype(np.int32)
        valid = ((px >= 0) & (px < image.shape[1]) & (py >= 0) & (py < image.shape[0]))
        image[py[valid], px[valid]] = (0, 128, 255)  # orange in BGR
        return bool(np.any(valid))

    def map_jpeg(self):
        with self.lock:
            base_grid = self.map_grid
            pose = self.pose
            global_costmap = self.global_costmap
            local_costmap = self.local_costmap
            global_path = self.global_path
            local_path = self.local_path
            scan = self.scan
            demo = self.map_is_demo
            demo_label = self.map_label
            tf_listener = self.tf_listener
        if base_grid is None:
            return b''
        # Rendering uses immutable snapshots captured under the lock. The TF
        # listener itself is thread-safe and is only read after the snapshot.
        image = self._grid_image(base_grid)
        global_transform = self._frame_transform(global_costmap['frame_id'], global_costmap['stamp']) if global_costmap else None
        local_transform = self._frame_transform(local_costmap['frame_id'], local_costmap['stamp']) if local_costmap else None
        self._draw_path(image, base_grid, global_path, (40, 170, 40), 2)
        self._draw_path(image, base_grid, local_path, (255, 190, 0), 2)

        if pose is not None:
            x, y, yaw = pose
            px, py = self._world_to_pixel(base_grid, x, y)
            px, py = int(round(float(px))), int(round(float(py)))
            if 0 <= px < image.shape[1] and 0 <= py < image.shape[0]:
                radius = max(5, int(round(.08 / base_grid['resolution'])))
                cv2.circle(image, (px, py), radius, (0, 0, 255), -1)
                ex = int(round(px + .20 * math.cos(yaw) / base_grid['resolution']))
                ey = int(round(py - .20 * math.sin(yaw) / base_grid['resolution']))
                cv2.arrowedLine(image, (px, py), (ex, ey), (0, 0, 255), max(2, radius // 3), 8, radius // 2)
                footprint = max(1, int(round(.10 / base_grid['resolution'])))
                cv2.circle(image, (px, py), footprint, (0, 255, 255), 1)

        # Keep the monitor legend aligned with the competition map. Costmaps
        # and laser data remain available for navigation and health checks but
        # are not painted over the rule map.
        legend_h = 37
        legend_w = 170
        cv2.rectangle(image, (4, 4), (legend_w, legend_h), (35, 35, 35), -1)
        entries = [('AMCL / footprint', (0, 0, 255)),
                   ('green/blue: planned path', (40, 170, 40))]
        for index, (text, color) in enumerate(entries):
            y = 15 + index * 11
            cv2.line(image, (8, y - 3), (20, y - 3), color, 2)
            cv2.putText(image, text, (25, y), cv2.FONT_HERSHEY_SIMPLEX, .28, (240, 240, 240), 1, cv2.LINE_AA)
        ok, encoded = cv2.imencode('.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        return encoded.tostring() if ok else b''


class Camera(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.frame = None
        self.stamp = 0.0
        self.fps = 0.0
        self.error = ''
        self.stop = False
        self.path = os.environ.get('JETSON_MONITOR_FRAME')
        self.thread = threading.Thread(target=self.run)
        self.thread.daemon = True

    def start(self):
        self.thread.start()

    def age(self):
        with self.lock:
            return (time.time() - self.stamp) if self.stamp else None

    def latest(self):
        with self.lock:
            return self.frame

    def run(self):
        if not self.path:
            cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            count = 0
            start = time.time()
            while not self.stop and not rospy.is_shutdown():
                ok, frame = cap.read()
                if not ok:
                    with self.lock:
                        self.error = 'camera read failed'
                    time.sleep(.2)
                    continue
                ok, encoded = cv2.imencode('.jpg', frame,
                                           [int(cv2.IMWRITE_JPEG_QUALITY), 78])
                if not ok:
                    continue
                now = time.time()
                with self.lock:
                    self.frame = encoded.tostring()
                    self.stamp = now
                    count += 1
                    if now - start >= 2.0:
                        self.fps = count / (now - start)
                        count = 0
                        start = now
                        self.error = ''
            cap.release()
            return
        count = 0
        start = time.time()
        last_mtime = 0.0
        while not self.stop and not rospy.is_shutdown():
            try:
                mtime = os.path.getmtime(self.path)
                if mtime <= last_mtime:
                    time.sleep(.05)
                    continue
                with open(self.path, 'rb') as stream:
                    encoded = stream.read()
                if not encoded:
                    time.sleep(.05)
                    continue
                last_mtime = mtime
                now = time.time()
                with self.lock:
                    self.frame = encoded
                    self.stamp = now
                    count += 1
                    if now - start >= 2.0:
                        self.fps = count / (now - start)
                        count = 0
                        start = now
                        self.error = ''
            except (IOError, OSError):
                with self.lock:
                    self.error = 'waiting for inference camera frame'
                time.sleep(.2)


HTML = u'''<!doctype html><html><head><meta charset="utf-8"><title>Jetson navigation monitor</title>
<style>body{background:#202124;color:#eee;font-family:Arial;margin:12px}h2{margin:0 0 8px}.grid{display:grid;grid-template-columns:2fr 1fr;gap:12px}img{max-width:100%;background:#111;border:1px solid #555;image-rendering:auto}.panel{background:#2b2c30;padding:10px;border-radius:6px}pre{white-space:pre-wrap;word-break:break-word;font-size:12px;line-height:1.35}#status{color:#9fdf9f}.hint{color:#bfc3c8;font-size:12px;margin:5px 0 8px}</style></head>
<body><h2>Jetson 实车只读监控</h2><div class="grid"><div class="panel"><h3>摄像头</h3><img src="/camera.mjpg"></div><div class="panel"><h3>比赛地图（直接订阅 /map）</h3><div class="hint">黑色为 /map 中的场地边界，红色为 AMCL 和车体余量，路径仅作辅助显示</div><img src="/map.jpg"><h3>健康状态</h3><pre id="status">加载中...</pre></div></div>
<script>function poll(){fetch('/health.json').then(r=>r.text()).then(t=>document.getElementById('status').textContent=t).catch(e=>document.getElementById('status').textContent=String(e));}poll();setInterval(poll,1000);</script></body></html>'''


class Handler(BaseHTTPRequestHandler):
    state = None
    camera = None

    def log_message(self, fmt, *args):
        pass

    def send_bytes(self, kind, body):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == '/':
            return self.send_bytes('text/html; charset=utf-8', HTML.encode('utf-8'))
        if self.path == '/health.json':
            body = json.dumps(self.state.health(self.camera), ensure_ascii=False, indent=2)
            return self.send_bytes('application/json; charset=utf-8', body.encode('utf-8'))
        if self.path == '/map.jpg':
            return self.send_bytes('image/jpeg', self.state.map_jpeg())
        if self.path == '/camera.jpg':
            return self.send_bytes('image/jpeg', self.camera.latest() or b'')
        if self.path == '/camera.mjpg':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            try:
                while not rospy.is_shutdown():
                    frame = self.camera.latest()
                    if frame:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(frame))
                        self.wfile.write(frame)
                        self.wfile.write(b'\r\n')
                        self.wfile.flush()
                    time.sleep(.08)
            except Exception:
                pass
            return
        self.send_error(404)


class ThreadingServer(SocketServer.ThreadingMixIn, HTTPServer):
    daemon_threads = True


def main():
    rospy.init_node('jetson_monitor', anonymous=True, disable_signals=True)
    state = State()
    if tf is not None:
        try:
            state.tf_listener = tf.TransformListener()
        except Exception:
            state.tf_listener = None
    camera = Camera()
    rospy.Subscriber('/navigation/status', String, state.status_cb, queue_size=1)
    rospy.Subscriber('/chassis/diag', String, state.diag_cb, queue_size=1)
    rospy.Subscriber('/scan', LaserScan, state.scan_cb, queue_size=1)
    rospy.Subscriber('/odom', Odometry, state.odom_cb, queue_size=1)
    rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, state.pose_cb, queue_size=1)
    rospy.Subscriber('/map', OccupancyGrid, state.map_cb, queue_size=1)
    rospy.Subscriber('/move_base/global_costmap/costmap', OccupancyGrid,
                     state.global_costmap_cb, queue_size=1)
    rospy.Subscriber('/move_base/local_costmap/costmap', OccupancyGrid,
                     state.local_costmap_cb, queue_size=1)
    rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, state.global_path_cb, queue_size=1)
    rospy.Subscriber('/move_base/DWAPlannerROS/local_plan', Path, state.local_path_cb, queue_size=1)
    camera.start()
    Handler.state = state
    Handler.camera = camera
    server = ThreadingServer((BIND, PORT), Handler)
    print('MONITOR http://%s:%d' % (BIND, PORT))
    sys.stdout.flush()
    try:
        server.serve_forever()
    finally:
        camera.stop = True
        server.server_close()


if __name__ == '__main__':
    main()
