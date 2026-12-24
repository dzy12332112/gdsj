#!/usr/bin/env python
# coding: utf-8
"""Close only this checkout's previous ROS session, even after an X11 disconnect."""
from __future__ import print_function
import os
import signal
import subprocess
import time


ROOT = os.path.dirname(os.path.realpath(__file__))


def identify(argv, cwd):
    if not argv:
        return None
    exe = os.path.basename(argv[0])
    if exe.startswith('python') and len(argv) > 1:
        if os.path.realpath(os.path.join(cwd, argv[1])) == os.path.join(
                ROOT, 'ros', 'omni_keyboard', 'scripts', 'keys.py'):
            return 'keyboard'
        argv = argv[1:]
        exe = os.path.basename(argv[0])
    if cwd != ROOT:
        return None
    if exe == 'roslaunch' and argv[1:3] == ['omni_chassis', 'robot.launch']:
        return next((a[6:] for a in argv[3:] if a.startswith('mode:=')), 'mapping')
    if exe == 'rviz' and argv[1:3] == ['-d', os.path.join(ROOT, 'robot.rviz')]:
        return 'rviz'
    if (exe == 'xterm' and argv[1:3] == ['-T', 'ROS-Mapping-Keys']
            and argv[-3:] == ['-e', 'bash', './mapping_key.sh']):
        return 'terminal'
    if exe == 'bash' and argv[1:] == ['./mapping_key.sh']:
        return 'prompt'
    return None


def read_process(pid):
    path = '/proc/%d' % pid
    try:
        if os.stat(path).st_uid != os.getuid():
            return None
        cwd = os.readlink(path+'/cwd')
        with open(path+'/stat') as f:
            fields = f.read().rsplit(')', 1)[1].split()
        with open(path+'/cmdline', 'rb') as f:
            argv = f.read().decode('utf8', 'replace').rstrip('\0').split('\0')
        kind = identify(argv, cwd)
        if kind is None and os.path.basename(argv[0]) == 'move_base':
            kind = 'planner'
        return kind, fields[19], int(fields[1])
    except (IOError, OSError, IndexError, ValueError):
        return None


def stop(group, sig, seconds):
    # The old shell can exit with xterm, reparenting RViz and roslaunch.
    # Start time and role stay stable across reparenting, unlike PPID.
    def same_process(pid, info):
        current = read_process(pid)
        return current is not None and current[:2] == info[:2]

    for pid, info in group.items():
        if same_process(pid, info):
            try:
                os.kill(pid, sig)
            except OSError:
                if same_process(pid, info):
                    raise
    end = time.time()+seconds
    while any(same_process(pid, info) for pid, info in group.items()):
        if time.time() >= end:
            raise SystemExit('Previous ROS process did not exit: %s' % list(group))
        time.sleep(.1)


def confirm_stop():
    import rospy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
    rospy.init_node('mapping_handoff', anonymous=True)
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1, latch=False)
    try:
        end = time.time()+5
        stable = 0
        while time.time() < end:
            pub.publish(Twist())
            msg = rospy.wait_for_message('/chassis/diag', String, timeout=2)
            f = dict(pair.split('=', 1) for pair in msg.data.split(',') if '=' in pair)
            idle = (f.get('ccr') == '0/0/0' and len(f['V'].split('/')) == 3
                    and not any(map(float, f['V'].split('/')))
                    and all(abs(float(f['M%d' % i].split('/')[1])) < 4 for i in (1,2,3)))
            stable = stable+1 if idle else 0
            if stable >= 3:
                return
        raise SystemExit('No standstill confirmation. Check vehicle before restarting.')
    finally:
        pub.unregister()


def replace():
    procs = {int(n): read_process(int(n)) for n in os.listdir('/proc') if n.isdigit()}

    def group(*kinds):
        return {p: v for p, v in procs.items() if v and v[0] in kinds}

    launch = group('mapping', 'base', 'nav', 'amcl')
    planners = {p: v for p, v in group('planner').items() if v[2] in group('nav')}
    if launch or group('keyboard', 'terminal', 'rviz', 'prompt'):
        print('正在接管本项目的旧会话 …')
    stop(group('keyboard'), signal.SIGINT, 5)
    stop(planners, signal.SIGINT, 6)
    stop(group('prompt', 'terminal'), signal.SIGTERM, 4)
    if launch:
        confirm_stop()
        if group('mapping'):
            subprocess.check_call(['bash', 'map.sh', '--save'], cwd=ROOT)
    stop(group('rviz'), signal.SIGTERM, 6)
    stop(launch, signal.SIGINT, 25)


if __name__ == '__main__':
    replace()
