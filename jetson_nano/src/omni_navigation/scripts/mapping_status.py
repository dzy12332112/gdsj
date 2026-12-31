#!/usr/bin/env python
# Read-only readiness check for both ROS Melodic and Noetic.
from __future__ import print_function
import sys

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
        if topic == '/chassis/diag':
            f = dict(s.strip().split('=', 1) for s in msg.data.split(',') if '=' in s)
    print('imu=%s  PWM=%s  side=%s  track=%s' %
          (f.get('imu'), f.get('ccr'), f.get('side', '0'), f.get('track', '0')))
    print('Chassis report received.')


if __name__ == '__main__':
    check('--wait' in sys.argv)
