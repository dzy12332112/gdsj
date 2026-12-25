#!/usr/bin/env python
# coding: utf-8
"""Print a numeric range endpoint for roslaunch, before move_base starts."""
from __future__ import print_function
import math
import os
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


def navigation_bound(config, name):
    # DWA's generated range can be infinite. It is not a vehicle rating.
    limit = bound(config, name)
    angular = name == 'max_vel_theta'
    key = 'NAV_YAW_RATE' if angular else 'NAV_SPEED'
    value = float(os.environ.get(key, '0.60' if angular else '1.50'))
    if not angular and not .48 <= value <= 1.50:
        raise ValueError('NAV_SPEED must be between 0.48 and 1.50 m/s')
    if angular and not .30 <= value <= 9999.99999:
        raise ValueError('Invalid ' + key)
    return math.copysign(min(abs(limit), value), limit)


if __name__ == '__main__':
    from dwa_local_planner.cfg import DWAPlannerConfig
    print(navigation_bound(DWAPlannerConfig, sys.argv[1]))
