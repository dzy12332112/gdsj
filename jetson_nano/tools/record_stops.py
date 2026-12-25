#!/usr/bin/env python
"""Listen to an existing ROS session. Only subscribe to diagnostics and scans."""
from __future__ import print_function

import json
import math
import threading


def scan_row(t, scan):
    start = scan.header.stamp.to_sec()
    if (scan.header.frame_id != "laser_link" or not 0 < t - start < .25
            or not abs(scan.angle_increment * len(scan.ranges) - 2 * math.pi) < .05):
        return None
    mm = [int(round(x * 1000)) if .12 <= x <= 10 else 0 for x in scan.ranges]
    if sum(x > 0 for x in mm) < 180:
        return None
    return [t, "s", start, scan.angle_min, scan.angle_increment, mm]


def main():
    import rospy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    lock = threading.Lock()

    def record(msg, kind):
        with lock:
            t = rospy.get_time()
            row = scan_row(t, msg) if kind == "s" else [t, "d", msg.data.strip()]
            if row:
                print(json.dumps(row, separators=(",", ":")))

    rospy.init_node("stop_observer", anonymous=True, disable_rosout=True)
    rospy.Subscriber("/chassis/diag", String, record, callback_args="d", queue_size=50)
    rospy.Subscriber("/scan", LaserScan, record, callback_args="s", queue_size=10)
    rospy.spin()


if __name__ == "__main__":
    main()
