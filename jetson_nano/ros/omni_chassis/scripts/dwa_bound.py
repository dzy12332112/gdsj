#!/usr/bin/env python
# coding: utf-8
"""Print a numeric range endpoint for roslaunch, before move_base starts."""
from __future__ import print_function
import math
import sys


def bound(config, name):
    reverse = name in ('min_vel_x', 'min_vel_y')
    if not reverse and name not in ('max_vel_x', 'max_vel_y', 'max_vel_trans', 'max_vel_theta'):
        raise ValueError('unknown DWA velocity field: ' + name)
    limits = config.min if reverse else config.max
    value = float(limits[name])
    if math.isnan(value) or (value >= 0 if reverse else value <= 0):
        raise ValueError('invalid DWA range for ' + name)
    # An unspecified dynamic_reconfigure limit can be DBL_MAX. Do not
    # pass infinity to the float trajectory sampler. Use the V wire format
    # (at most nine decimal digits with five after the decimal point).
    magnitude = min(abs(value), 9999.99999)
    return -magnitude if reverse else magnitude


if __name__ == '__main__':
    from dwa_local_planner.cfg import DWAPlannerConfig
    print(bound(DWAPlannerConfig, sys.argv[1]))
