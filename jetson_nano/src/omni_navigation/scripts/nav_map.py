#!/usr/bin/env python
# coding: utf-8
"""Choose a map saved by map.sh or run.sh. Does not start ROS or open ports."""
from __future__ import print_function
import glob
import math
import os
import sys
import yaml


def candidates(folder):
    paths = glob.glob(os.path.join(folder, 'room_*.yaml'))
    site = os.path.join(folder, 'site.yaml')
    if os.path.isfile(site):
        paths.append(site)
    return sorted(paths, key=lambda p: (os.path.getmtime(p), p), reverse=True)


def choose(folder, explicit):
    if explicit:
        path = os.path.abspath(os.path.expanduser(explicit))
    else:
        paths = candidates(folder)
        if not paths:
            raise ValueError('No map. Save a map or set MAP=/path/to/site.yaml')
        path = paths[0]
    with open(path, 'rb') as stream:
        data = yaml.safe_load(stream)
    if (not isinstance(data, dict) or not data.get('image') or
            not .005 <= float(data['resolution']) < 1 or len(data['origin']) != 3 or
            any(math.isinf(float(v)) or math.isnan(float(v)) for v in data['origin']) or
            not 0 <= float(data['free_thresh']) < float(data['occupied_thresh']) <= 1):
        raise ValueError('Invalid map metadata: ' + path)
    image = os.path.join(os.path.dirname(path), data['image'])
    if not os.path.isfile(image) or not os.path.getsize(image):
        raise ValueError('Missing or empty map image: ' + image)
    return path


if __name__ == '__main__':
    folder = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'maps')
    try:
        if '--list' in sys.argv:
            for name in candidates(folder):
                print(name)
        else:
            print(choose(folder, os.getenv('MAP')))
    except (IOError, OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        sys.exit('Map error: %s' % exc)
