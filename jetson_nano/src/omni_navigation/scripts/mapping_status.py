#!/usr/bin/env python
# Read-only readiness check for both ROS Melodic and Noetic.
from __future__ import print_function
import sys
import time

import rospy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def check(wait):
    rospy.init_node('manual_mapping_check', anonymous=True)
    for topic, kind in [('/map', OccupancyGrid), ('/scan', LaserScan),
                        ('/odom', Odometry), ('/chassis/diag', String)]:
        try:
            msg = rospy.wait_for_message(topic, kind, timeout=20 if wait else 4)
        except rospy.ROSException:
            raise SystemExit('No data on %s. Check ROS and ~/omni/logs/mapping.log.' % topic)
        if topic == '/map':
            print('Map %d x %d, %.3f m/cell' % (msg.info.width, msg.info.height, msg.info.resolution))
        if topic == '/scan' and not msg.ranges:
            raise SystemExit('Empty laser scan.')
    end = time.time() + 25
    while True:
        f = dict(s.split('=', 1) for s in msg.data.split(',')[1:] if '=' in s)
        pending = f.get('imu') == '1' or f.get('bridge') == 'sync'
        if not (wait and f.get('fault') == '0' and pending and time.time() < end):
            break
        time.sleep(.5)
        try:
            msg = rospy.wait_for_message('/chassis/diag', String, timeout=3)
        except rospy.ROSException:
            raise SystemExit('Lost chassis diagnostics during startup.')
    print('fault=%s  imu=%s  PWM=%s  ack=%s  hold=%s  side=%s  track=%s' %
          (f.get('fault'), f.get('imu'), f.get('ccr'), f.get('ack', '0'),
           f.get('hold', '0'), f.get('side', '0'), f.get('track', '0')))
    if f.get('fault') in ('4', '5', '6'):
        raise SystemExit('M%d insufficient wheel response. Check drive and encoder. No automatic reset.'
                         % (int(f['fault']) - 3))
    if f.get('fault') != '0':
        raise SystemExit('Chassis fault. Check the vehicle. No automatic reset.')
    if f.get('bridge') == 'sync':
        raise SystemExit('Chassis reconnecting. Waiting for zero command and standstill.')
    if f.get('track') != '5' or f.get('hold') != '0' or f.get('wd') != '200/0':
        raise SystemExit('Requires track=5 hold=0 wd=200/0. Manual driving disabled.')
    try:
        rpm = [float(f['M%d' % i].split('/')[1]) for i in (1, 2, 3)]
        velocity = [float(v) for v in f['V'].split('/')]
        idle = (f['imu'] in ('0','2','3') and f['ccr'] == '0/0/0'
                and len(velocity) == 3 and not any(velocity)
                and all(abs(r) < 4 for r in rpm))
    except (KeyError, ValueError, IndexError):
        raise SystemExit('Invalid chassis diagnostics.')
    if not idle:
        raise SystemExit('Chassis is not idle. Check the vehicle.')
    pubs = rospy.get_master().getSystemState()[2][0]
    if any(topic == '/cmd_vel' and nodes for topic, nodes in pubs):
        raise SystemExit('Another velocity publisher is active.')
    print('Ready. No motion command sent.')


if __name__ == '__main__':
    check('--wait' in sys.argv)
