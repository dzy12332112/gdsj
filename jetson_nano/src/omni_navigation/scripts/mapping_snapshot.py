#!/usr/bin/env python
"""Save the keyboard's last complete OccupancyGrid if map_saver lost ROS."""
from __future__ import print_function
import math
import os
import sys


def save_grid(grid, path):
    info = grid.info
    w, h = info.width, info.height
    if not w or not h or len(grid.data) != w*h or not (0 < info.resolution < 1):
        raise ValueError('Invalid cached occupancy grid')
    p, q = info.origin.position, info.origin.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    image = os.path.splitext(path)[0]+'.pgm'
    # map_server trinary encoding, with the top row first in the PGM.
    colors = bytearray(254 if i <= 25 else 0 if 65 <= i <= 100 else 205
                       for i in range(256))
    with open(image, 'wb') as out:
        out.write(('P5\n# CREATOR: map_saver.cpp %.3f m/pix\n%d %d\n255\n' %
                   (info.resolution, w, h)).encode('ascii'))
        for y in range(h-1, -1, -1):
            out.write(bytearray(colors[v] for v in grid.data[y*w:(y+1)*w]))
    with open(path, 'w') as out:
        out.write('image: %s\nresolution: %f\norigin: [%f, %f, %f]\n'
                  'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n' %
                  (os.path.basename(image), info.resolution, p.x, p.y, yaw))


if __name__ == '__main__':
    from nav_msgs.msg import OccupancyGrid
    with open(sys.argv[1], 'rb') as stream:
        grid = OccupancyGrid().deserialize(stream.read())
    save_grid(grid, sys.argv[2])
