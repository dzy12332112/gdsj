#!/usr/bin/env python
# coding: utf-8
# ROS1，串口设备由 ~port 指定。关闭前需主动发送零速，断联保持最后的速度。
import re
import math
import threading
import rospy
import tf
import serial
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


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
        self.diag = rospy.Publisher("/chassis/diag", String, queue_size=5)
        self.pub = rospy.Publisher('/odom', Odometry, queue_size=10)
        self.sub = rospy.Subscriber('/cmd_vel', Twist, self.command, queue_size=1)

    def command(self, msg):
        v = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(abs(a) <= 100 for a in v):
            return
        with self.lock:
            if self.port.is_open and self.control_ready:
                self.port.write(('V,%.5f,%.5f,%.5f\n' % v).encode('ascii'))

    def feedback(self, line):
        if line.startswith(b'D,') and line.endswith(b'\n'):
            self.diag.publish(line.decode('ascii','replace').strip())
            return
        # 旧固件 CH340 只有调试反馈，允许观察定位，不发送运动指令。
        if line.startswith(b'vx=') and not self.control_ready:
            m=re.match(br'^vx=(-?\d+\.\d{4}),vy=(-?\d+\.\d{4}),x=(-?\d+\.\d{4}),y=(-?\d+\.\d{4}),yaw=(-?\d+\.\d{4}) ',line)
            if not m: return
            vx,vy,x,y,yaw=map(float,m.groups())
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
        if not all(abs(a) < 100 for a in (vx, vy, wz)):
            return
        now = rospy.Time.now()
        dt = (now - self.last).to_sec() if self.last is not None else 0
        self.last = now
        # 中点法将车体速度转到里程计坐标系，断线期间不外推
        if 0 < dt < 0.25:
            a = self.yaw + 0.5 * wz * dt
            self.x += (vx * math.cos(a) - vy * math.sin(a)) * dt
            self.y += (vx * math.sin(a) + vy * math.cos(a)) * dt
            self.yaw += wz * dt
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
                self.feedback(self.port.readline(384))
        finally:
            with self.lock:
                try:
                    self.port.write(b'V,0,0,0\n')
                finally:
                    self.port.close()


if __name__ == '__main__':
    rospy.init_node('chassis_node')
    Bridge().run()
