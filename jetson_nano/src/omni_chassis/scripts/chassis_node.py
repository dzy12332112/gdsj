#!/usr/bin/env python
# coding: utf-8
# ROS1，串口设备由 ~port 指定。只向 track=5 且指令看门狗启用的下位机发运动目标。
import glob
import os
import re
import select
import math
import threading
import time
import rospy
import tf
import serial
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

clock = getattr(time, 'monotonic', lambda: os.times()[4])
# 三轴零速串口帧，依次为前后、横移（m/s）和旋转（rad/s）。
ZERO = b'V,0,0,0\n'
PORT_ERRORS = (serial.SerialException, IOError, OSError, select.error)
try:
    import termios
    PORT_ERRORS += (termios.error,)
except ImportError:
    pass


def stable_port(path):
    # On Linux a re-enumerated adapter may get a different ttyUSB number.
    # Only pin a link that points to the configured device, never scan by model.
    if re.match(r'^/dev/tty(USB|ACM)\d+$', path):
        for link in glob.glob('/dev/serial/by-path/*'):
            if os.path.realpath(link) == path:
                return link
    return path


def stationary(fields):
    try:
        v = list(map(float, fields[b'V'].split(b'/')))
        return (fields[b'ccr'] == b'0/0/0' and len(v) == 3 and not any(v) and
                all(abs(float(fields[key].split(b'/')[1])) < 4
                    for key in (b'M1', b'M2', b'M3')))
    except (KeyError, ValueError, IndexError):
        return False


def finite(value):
    # ROS Melodic also runs on Python 2.7.
    return not (math.isnan(value) or math.isinf(value))


def chassis_axes(x, y, yaw):
    """Convert between this STM32 and ROS in either direction.

    On this vehicle, physical forward, left and CCW are negative in V/O.
    Normalize the three channel polarities before integrating body motion.
    """
    return tuple(-v if v else 0.0 for v in (x, y, yaw))


def velocity_frame(v):
    # Keep the existing fixed-point format and the MCU's nine digits per field.
    fields = []
    for a in v:
        if not finite(a):
            raise ValueError("non-finite command")
        # 速度字段优先保留五位小数，串口协议每个字段最多容纳九位数字。
        field = '%.5f' % a
        if len(field.lstrip('-').replace('.', '')) > 9:
            # Use shorter fractional precision only for wider integer fields.
            places = 9 - len(field.lstrip('-').split('.')[0])
            if places < 0:
                raise ValueError("command does not fit V frame")
            field = '%.*f' % (places, a)
            if len(field.lstrip('-').replace('.', '')) > 9:
                raise ValueError("command rounded outside V frame")
        fields.append(field)
    return ('V,' + ','.join(fields) + '\n').encode('ascii')


class Bridge(object):
    def __init__(self):
        self.path = stable_port(rospy.get_param('~port', '/dev/ttyUSB0'))
        self.nav_odom_guard = rospy.get_param('~nav_odom_guard', False)
        self.tf = tf.TransformBroadcaster()
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.recovering = False
        self.recovery_done = threading.Event()
        self.reset_link()
        self.diag = rospy.Publisher("/chassis/diag", String, queue_size=5)
        self.pub = rospy.Publisher('/odom', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/cmd_vel', Twist, self.command, queue_size=1)
        self.recovery_service = rospy.Service('~recover', Trigger, self.recover)

    def reset_link(self):
        # Keep the ROS publishers and pose. The first new O frame has dt=0.
        self.port = self.write_error = None
        self.last = self.debug_origin = None
        self.odom_rejected = False
        self.control_ready = False
        self.odom_time = self.diag_time = self.last_status = None
        self.last_up = self.diag_rx = None
        self.begin_sync()

    def begin_sync(self):
        self.syncing = self.needs_zero = True
        self.last_motion = self.probe_time = self.probe_ok = None
        self.idle_frames = 0
        self.sync_since = None

    def sync_reason(self, fields, now):
        for key, allowed in ((b'fault', (b'0',)), (b'track', (b'5',)),
                             (b'hold', (b'0',)), (b'imu', (b'0', b'2', b'3')),
                             (b'wd', (b'200/0',))):
            value = fields.get(key, b'?')
            if value not in allowed:
                return (key + b'=' + value).decode('ascii', 'replace')
        if self.odom_time is None or not 0 <= now-self.odom_time < .25:
            return 'waiting for odom'
        try:
            ok = int(fields[b'ok'])
        except (KeyError, ValueError):
            return 'invalid ok counter'
        if self.probe_time is None or ok == self.probe_ok:
            return 'waiting for zero ack'
        if not stationary(fields):
            return 'waiting for standstill'
        return 'standstill %d/3' % self.idle_frames

    def write_locked(self, frame):
        # Only the reader closes the descriptor. A callback can fail while
        # read() is in progress, so stop all other writers until it returns.
        if self.port is None or self.write_error is not None:
            return False
        try:
            if self.port.write(frame) != len(frame):
                raise serial.SerialException('short write')
            return True
        except PORT_ERRORS as exc:
            self.write_error = exc
            self.control_ready = False
            self.begin_sync()
            return False

    def sync_locked(self, fields, healthy, now):
        # Prove two-way communication with the STM32 accepted-frame counter.
        # A zero also releases wd=200/1. Never acknowledge a chassis fault.
        try:
            ok = int(fields[b'ok'])
        except (KeyError, ValueError):
            self.idle_frames = 0
            return
        if (fields.get(b'track') != b'5' or self.odom_time is None
                or not 0 <= now-self.odom_time < .25):
            self.idle_frames = 0
            return
        if self.probe_time is None:
            if self.write_locked(ZERO):
                self.probe_time, self.probe_ok = now, ok
            return
        if ok == self.probe_ok:
            self.idle_frames = 0
            if now-self.probe_time >= 1.:
                raise serial.SerialException('no response to zero command')
            return
        self.idle_frames = self.idle_frames+1 if healthy and stationary(fields) else 0
        if self.idle_frames >= 3:
            self.syncing = False
            rospy.loginfo('Chassis ready on %s. Waiting for a fresh zero command.', self.path)
        elif not healthy and fields.get(b'wd') == b'200/1':
            self.probe_time = None

    def recover(self, _request):
        # Never reset under a live teleop or navigation publisher.
        if self.sub.get_num_connections():
            return TriggerResponse(False, 'Exit teleop/navigation first.')
        with self.lock:
            if self.recovering or not self.last_status or not self.control_ready:
                return TriggerResponse(False, 'Bridge busy or no chassis data.')
            stamp, fields = self.last_status
            now = clock()
            if (self.port is None or not self.port.is_open or not 0 <= now-stamp < .25 or
                    self.odom_time is None or not 0 <= now-self.odom_time < .25):
                return TriggerResponse(False, 'Stale chassis data.')
            if fields.get(b'ack') != b'1':
                return TriggerResponse(False, 'Firmware does not support manual recovery.')
            fault = fields.get(b'fault', b'')
            if fault not in (b'1', b'2', b'3', b'4', b'5', b'6', b'7',
                             b'21', b'22', b'23', b'24', b'25'):
                return TriggerResponse(False, 'No recognized fault to clear.')
            if (fields.get(b'ccr') != b'0/0/0' or
                    fields.get(b'imu') not in (b'0', b'2', b'3') or
                    self.sub.get_num_connections()):
                return TriggerResponse(False, 'Stop all motion before recovery.')
            self.recovering = True
            self.recovery_done.clear()
            port = self.port
            if not self.write_locked(ZERO + b'ACK,' + fault.zfill(2) + b'\n'):
                self.recovering = False
                return TriggerResponse(False, 'Chassis disconnected.')
        try:
            if not self.recovery_done.wait(1.0) or self.port is not port:
                return TriggerResponse(False, 'Not confirmed. Check wheel feedback and standstill.')
            return TriggerResponse(True, 'Fault cleared. Output is zero.')
        finally:
            with self.lock:
                self.recovering = False

    def command(self, msg):
        zero = not (msg.linear.x or msg.linear.y or msg.angular.z)
        v = chassis_axes(msg.linear.x, msg.linear.y, msg.angular.z)
        try:
            frame = velocity_frame(v)
        except ValueError as exc:
            frame = ZERO
            rospy.logwarn_throttle(1.0, 'Sending zero command: %s' % exc)
        with self.lock:
            if self.port is not None and not self.syncing and (self.control_ready or zero):
                now = clock()
                # 运动指令间隔达到 0.16 秒，或里程计、诊断数据任一过期（0.25 秒）时发零速。
                if zero:
                    self.needs_zero = False
                elif self.last_motion is not None and now-self.last_motion >= .16:
                    self.needs_zero = True
                if self.needs_zero or self.recovering or any(t is None or not 0 <= now-t < .25
                       for t in (self.odom_time, self.diag_time)):
                    if not zero and self.last_motion is not None:
                        self.needs_zero = True
                    frame = ZERO
                if self.write_locked(frame):
                    self.last_motion = None if zero or frame == ZERO else now

    def expire_motion(self):
        # 用独立时钟检查 0.16 秒的指令超时，早于下位机 200 毫秒的看门狗。
        with self.lock:
            if self.last_motion is not None and clock()-self.last_motion >= .16:
                self.needs_zero = True
                self.last_motion = None
                self.write_locked(ZERO)

    def feedback(self, line):
        if line.startswith(b'D,') and line.endswith(b'\n'):
            fields = dict(p.split(b'=', 1) for p in line.strip().split(b',')[1:] if b'=' in p)
            healthy = (fields.get(b'fault') == b'0' and fields.get(b'imu') in (b'0', b'2', b'3')
                       and fields.get(b'track') == b'5' and fields.get(b'hold') == b'0'
                       and fields.get(b'wd') == b'200/0')
            try:
                up = int(fields[b'up'])
            except (KeyError, ValueError):
                with self.lock:
                    self.diag_time = None
                    self.idle_frames = 0
                return
            with self.lock:
                if up == self.last_up or self.write_error is not None:
                    return
                now = clock()
                if self.last_up is not None and (up < self.last_up or up-self.last_up > 250 or
                                                 now-self.diag_rx >= .25):
                    self.begin_sync()
                self.last_up, self.diag_rx = up, now
                self.last_status = (now, fields)
                self.diag_time = now if healthy else None
                # RX can still work when TX has silently failed. Verify the
                # return path again before accepting any new movement.
                if fields.get(b'wd') == b'200/1' and not self.syncing:
                    self.begin_sync()
                if self.syncing:
                    self.sync_locked(fields, healthy, now)
                suffix = ''
                if self.syncing:
                    reason = self.sync_reason(fields, now)
                    suffix = ',bridge=sync,sync_reason=' + reason
                    if self.sync_since is None:
                        self.sync_since = now
                    if now-self.sync_since >= .5:
                        rospy.logwarn_throttle(3., 'Chassis sync: %s | %s' %
                                               (reason, line.decode('ascii','replace').strip()))
                if self.odom_rejected:
                    suffix += ',odom_rejected=1'
                    self.odom_rejected = False
                if (self.recovering and healthy and fields.get(b'ccr') == b'0/0/0'
                        and fields.get(b'V') == b'0.000/0.000/0.000'):
                    self.recovery_done.set()
            self.diag.publish(line.decode('ascii','replace').strip() + suffix)
            return
        # 旧固件 CH340 只有调试反馈，允许观察定位，不发送运动指令。
        if line.startswith(b'vx=') and not self.control_ready:
            m=re.match(br'^vx=(-?\d+\.\d{4}),vy=(-?\d+\.\d{4}),x=(-?\d+\.\d{4}),y=(-?\d+\.\d{4}),yaw=(-?\d+\.\d{4}) ',line)
            if not m: return
            vx,vy,x,y,yaw=map(float,m.groups())
            x,y,yaw=chassis_axes(x,y,yaw)
            vx,vy,_=chassis_axes(vx,vy,0.)
            if self.debug_origin is None:
                self.debug_origin=(x,y,yaw)
                rospy.logwarn('Debug telemetry only. Flash ROS firmware to enable commands.')
            self.diag_rx = self.odom_time = clock()
            a,b,h=self.debug_origin
            self.x=(x-a)*math.cos(h)+(y-b)*math.sin(h)
            self.y=(y-b)*math.cos(h)-(x-a)*math.sin(h)
            self.yaw=yaw-h
            self.publish(rospy.Time.now(),vx,vy,0.)
            return
        if not line.startswith(b'O,') or not line.endswith(b'\n'):
            return
        try:
            vx, vy, wz = map(float, line[2:].split(b','))
        except ValueError:
            return
        if not all(finite(a) for a in (vx, vy, wz)):
            return
        # Convert before integration so odom pose, TF, and twist agree.
        vx, vy, wz = chassis_axes(vx, vy, wz)
        now = rospy.Time.now()
        dt = (now - self.last).to_sec() if self.last is not None else 0
        self.last = now
        # Navigation is capped at 1.50 m/s. Discard implausible O frames
        # before integration without extending freshness or replaying dt.
        if getattr(self, 'nav_odom_guard', False) and math.hypot(vx, vy) > 1.8:
            with self.lock:
                self.odom_rejected = self.needs_zero = True
                self.last_motion = None
                self.write_locked(ZERO)
            rospy.logwarn_throttle(1., 'Rejected navigation odometry %.2f/%.2f m/s' % (vx, vy))
            return
        # 中点法将车体速度转到里程计坐标系，断线期间不外推
        # 只积分间隔小于 0.25 秒的有效里程计数据，避免跨断线时段推算位移。
        if 0 < dt < 0.25:
            a = self.yaw + 0.5 * wz * dt
            self.x += (vx * math.cos(a) - vy * math.sin(a)) * dt
            self.y += (vx * math.sin(a) + vy * math.cos(a)) * dt
            self.yaw += wz * dt
        with self.lock:
            stamp = clock()
            if self.odom_time is not None and stamp-self.odom_time >= .25:
                self.begin_sync()
            self.odom_time = stamp
            self.control_ready=True
        self.publish(now,vx,vy,wz)

    def publish(self,now,vx,vy,wz):
        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        pose = msg.pose.pose
        pose.position.x, pose.position.y = self.x, self.y
        pose.orientation.z = math.sin(self.yaw / 2)
        pose.orientation.w = math.cos(self.yaw / 2)
        twist = msg.twist.twist
        twist.linear.x, twist.linear.y, twist.angular.z = vx, vy, wz
        self.tf.sendTransform((self.x,self.y,0), (0,0,pose.orientation.z,pose.orientation.w),
                              now, 'base_link', 'odom')
        self.pub.publish(msg)

    def read_port(self, port):
        opened = clock()
        pending = b''
        while not rospy.is_shutdown():
            self.expire_motion()
            if self.write_error is not None:
                raise self.write_error
            block = port.read(max(1, min(port.in_waiting, 2048)))
            if self.write_error is not None:
                raise self.write_error
            parts = (pending + block).split(b'\n')
            pending = parts.pop()
            if len(pending) > 640:
                pending = b'?'
            for line in parts:
                if len(line) <= 640:
                    self.feedback(line+b'\n')
            if clock()-min(self.diag_rx or opened, self.odom_time or opened) >= 1.:
                raise serial.SerialException('missing or frozen chassis feedback')

    def run(self):
        # 串口重连初始等待 0.5 秒，连续失败时加倍，最长 2 秒。
        delay = .5
        while not rospy.is_shutdown():
            port = None
            try:
                # 底盘串口波特率 115200，读超时 0.05 秒，写超时 0.1 秒，独占打开。
                port = serial.Serial(self.path, 115200, timeout=.05, write_timeout=.1,
                                     exclusive=True)
                with self.lock:
                    self.port = port
                self.read_port(port)
            except PORT_ERRORS as exc:
                if not rospy.is_shutdown():
                    rospy.logwarn_throttle(15., 'Chassis %s disconnected (%s), retrying.'
                                           % (self.path, exc))
            finally:
                with self.lock:
                    if rospy.is_shutdown() and self.control_ready:
                        self.write_locked(ZERO)
                    if not self.syncing:
                        delay = .5
                    self.reset_link()
                if port is not None:
                    try:
                        port.close()
                    except PORT_ERRORS as exc:
                        rospy.logwarn_throttle(15., 'Closing chassis port: %s' % exc)
            if not rospy.is_shutdown():
                time.sleep(delay)
                delay = min(2., delay*2.)


if __name__ == '__main__':
    rospy.init_node('chassis_node')
    Bridge().run()
