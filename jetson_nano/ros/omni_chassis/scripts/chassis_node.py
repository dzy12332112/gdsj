#!/usr/bin/env python
# coding: utf-8
# ROS1，串口设备由 ~port 指定。只向 track=5 且指令看门狗启用的下位机发运动目标。
import re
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

clock = getattr(time, 'monotonic', time.time)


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


class Bridge:
    def __init__(self):
        self.port = serial.Serial(rospy.get_param('~port', '/dev/ttyUSB0'),
                                  115200, timeout=0.1, write_timeout=0.1)
        self.tf = tf.TransformBroadcaster()
        self.lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.last = None
        self.debug_origin = None
        self.control_ready = False
        self.odom_time = self.diag_time = None
        self.last_motion = None
        self.needs_zero = False
        self.last_status = None
        self.recovering = False
        self.recovery_done = threading.Event()
        self.diag = rospy.Publisher("/chassis/diag", String, queue_size=5)
        self.pub = rospy.Publisher('/odom', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/cmd_vel', Twist, self.command, queue_size=1)
        self.recovery_service = rospy.Service('~recover', Trigger, self.recover)

    def recover(self, _request):
        # Never reset under a live teleop or navigation publisher.
        if self.sub.get_num_connections():
            return TriggerResponse(False, 'Exit teleop/navigation first.')
        with self.lock:
            if self.recovering or not self.last_status or not self.control_ready:
                return TriggerResponse(False, 'Bridge busy or no chassis data.')
            stamp, fields = self.last_status
            now = clock()
            if (not self.port.is_open or not 0 <= now-stamp < .25 or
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
        try:
            with self.lock:
                self.port.write(b'V,0,0,0\nACK,' + fault.zfill(2) + b'\n')
            if not self.recovery_done.wait(1.0):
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
            frame = b'V,0,0,0\n'
            rospy.logwarn_throttle(1.0, 'Sending zero command: %s' % exc)
        with self.lock:
            if self.port.is_open and (self.control_ready or zero):
                now = clock()
                if zero:
                    self.needs_zero = False
                elif self.last_motion is not None and now-self.last_motion >= .16:
                    self.needs_zero = True
                if self.needs_zero or self.recovering or any(t is None or not 0 <= now-t < .25
                       for t in (self.odom_time, self.diag_time)):
                    if not zero and self.last_motion is not None:
                        self.needs_zero = True
                    frame = b'V,0,0,0\n'
                self.port.write(frame)
                self.last_motion = None if zero or frame == b'V,0,0,0\n' else now

    def expire_motion(self):
        # Independent of callbacks and simulated ROS time. Never resend motion.
        with self.lock:
            if self.last_motion is not None and clock()-self.last_motion >= .16:
                self.needs_zero = True
                self.last_motion = None
                if self.port.is_open:
                    self.port.write(b'V,0,0,0\n')

    def feedback(self, line):
        if line.startswith(b'D,') and line.endswith(b'\n'):
            fields = dict(p.split(b'=', 1) for p in line.strip().split(b',')[1:] if b'=' in p)
            healthy = (fields.get(b'fault') == b'0' and fields.get(b'imu') in (b'0', b'2', b'3')
                       and fields.get(b'track') == b'5' and fields.get(b'hold') == b'0'
                       and fields.get(b'wd') == b'200/0')
            with self.lock:
                self.last_status = (clock(), fields)
                self.diag_time = clock() if healthy else None
                if fields.get(b'wd') == b'200/1':
                    self.needs_zero = True
                if (self.recovering and healthy and fields.get(b'ccr') == b'0/0/0'
                        and fields.get(b'V') == b'0.000/0.000/0.000'):
                    self.recovery_done.set()
            self.diag.publish(line.decode('ascii','replace').strip())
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
        # 中点法将车体速度转到里程计坐标系，断线期间不外推
        if 0 < dt < 0.25:
            a = self.yaw + 0.5 * wz * dt
            self.x += (vx * math.cos(a) - vy * math.sin(a)) * dt
            self.y += (vx * math.sin(a) + vy * math.cos(a)) * dt
            self.yaw += wz * dt
        with self.lock:
            self.odom_time=clock()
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

    def run(self):
        try:
            while not rospy.is_shutdown():
                self.expire_motion()
                self.feedback(self.port.readline(640))
        finally:
            with self.lock:
                try:
                    self.port.write(b'V,0,0,0\n')
                finally:
                    self.port.close()


if __name__ == '__main__':
    rospy.init_node('chassis_node')
    Bridge().run()
