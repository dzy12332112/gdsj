#!/usr/bin/env python
# coding: utf-8
"""Switch only the mapping launcher serving the current ROS master."""
from __future__ import print_function
import os
import signal
import socket
import subprocess
import sys
try:
    from urllib.parse import urlparse
    from xmlrpc.client import ServerProxy
except ImportError:  # ROS Melodic
    from urlparse import urlparse
    from xmlrpclib import ServerProxy

import mapping_replace as session


def local_process(master, node):
    from rosgraph.network import is_local_address
    uri = master.lookupNode(node)
    if not is_local_address(urlparse(uri).hostname):
        raise SystemExit('非本机 ROS 节点，未接管 ' + node)
    code, _, pid = ServerProxy(uri).getPid('/nav_handoff')
    info = session.read_process(pid) if code == 1 else None
    if not info:
        raise SystemExit('无法确认节点归属，未接管 ' + node)
    return pid, info


def inspect_session(master, explicit=False):
    publishers, subscribers, services = master.getSystemState()
    pubs = dict(publishers)
    busy = {'/navigation', '/amcl', '/map_server', '/move_base'}
    if any(busy.intersection(nodes) for _, nodes in publishers + subscribers + services):
        raise SystemExit('已有定位或导航会话，未接管建图。')
    parents = set()
    for topic, node in (('/map', '/slam_gmapping'), ('/chassis/diag', '/chassis'),
                        ('/scan', '/lslidar_driver_node')):
        if pubs.get(topic) != [node]:
            raise SystemExit('缺少或存在多个数据源，未接管 ' + topic)
        _, info = local_process(master, node)
        parents.add(info[2])
    if len(parents) != 1:
        raise SystemExit('建图、底盘和雷达不属于同一会话，未接管。')
    pid = parents.pop()
    launch = session.read_process(pid)
    if not launch or launch[0] != 'mapping':
        raise SystemExit('当前建图不属于本项目，未接管。')
    if not explicit and (os.getsid(pid) != pid or os.readlink('/proc/%d/fd/0' % pid) != '/dev/null'):
        raise SystemExit('建图仍在前台。结束后可用 ~/nav.sh --from-map 切换。')
    keyboard = {}
    if pubs.get('/cmd_vel'):
        if pubs['/cmd_vel'] != ['/omni_keyboard']:
            raise SystemExit('另有速度发布者，未切换。请检查 rostopic info /cmd_vel。')
        if not explicit:
            raise SystemExit('遥控仍在运行。请先按空格结束遥控，Ctrl+C 存图退出后再运行 ~/nav.sh。')
        key_pid, key = local_process(master, '/omni_keyboard')
        if key[0] != 'keyboard':
            raise SystemExit('无法确认遥控属于本项目，未切换。')
        keyboard[key_pid] = key
    return {pid: launch}, keyboard


def check_map():
    import nav_map
    return nav_map.choose(os.path.join(session.NAV, 'maps'), os.getenv('MAP'))


def handoff(master, mode):
    explicit = mode == '--from-map'
    launch, keyboard = inspect_session(master, explicit)
    if mode == '--check':
        print('本项目后台建图仍在运行。~/nav.sh 将确认会话结束并另存地图后切换。')
        return
    if os.getenv('MAP'):
        check_map()
    print('检测到本项目建图，正在确认会话结束并另存地图…')
    if keyboard:
        session.stop(keyboard, signal.SIGINT, 5)
    session.confirm_stop()
    # Do not fall back to a snapshot inherited from a different keyboard.
    env = os.environ.copy()
    env.pop('OMNI_MAPPING_SNAPSHOT', None)
    try:
        subprocess.check_call(['bash', 'map.sh', '--save'], cwd=session.ROOT, env=env)
    except subprocess.CalledProcessError:
        raise SystemExit('存图失败，未结束建图。可用 ~/map.sh --save 重试。')
    check_map()
    # Saving may take several seconds. Never tear down a replacement session
    # or interrupt someone who started driving during the save.
    current, keyboard = inspect_session(master, explicit)
    if keyboard or current != launch:
        raise SystemExit('保存期间会话发生变化，已停止切换。')
    print('地图已保存，正在退出建图…')
    session.stop(launch, signal.SIGINT, 25)


if __name__ == '__main__':
    import rosgraph
    if len(sys.argv) != 2 or sys.argv[1] not in ('--auto', '--from-map', '--check'):
        sys.exit('Usage: nav_handoff.py --auto | --from-map | --check')
    socket.setdefaulttimeout(4)
    try:
        handoff(rosgraph.Master('/nav_handoff'), sys.argv[1])
    except Exception as exc:
        sys.exit('未启动导航，请检查建图状态和地图文件。%s' % exc)
