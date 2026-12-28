#!/usr/bin/env python
# coding: utf-8
"""Close only this checkout's previous ROS session, even after an X11 disconnect."""
from __future__ import print_function
import os
import signal
import subprocess
import sys
import time


NAV = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
ROOT = os.path.dirname(os.path.dirname(NAV))
WORKSPACE = os.path.realpath(os.environ.get('OMNI_WS', ROOT))


def identify(argv, cwd):
    if not argv:
        return None
    exe = os.path.basename(argv[0])
    if exe.startswith('python') and len(argv) > 1:
        script = os.path.realpath(os.path.join(cwd, argv[1]))
        if script in (os.path.join(ROOT, 'src', 'omni_keyboard', 'scripts', 'keys.py'),
                      os.path.join(WORKSPACE, 'devel', 'lib', 'omni_keyboard', 'keys.py')):
            return 'keyboard'
        argv = argv[1:]
        exe = os.path.basename(argv[0])
    if cwd != ROOT:
        return None
    if exe == 'roslaunch' and argv[1:3] == ['omni_chassis', 'robot.launch']:
        return next((a[6:] for a in argv[3:] if a.startswith('mode:=')), 'mapping')
    if exe == 'rviz' and argv[1:3] == ['-d', os.path.join(NAV, 'rviz', 'robot.rviz')]:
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


def owned_process(name, kind):
    # stop() checks the workspace, command and start time on every signal.
    prefix = 'OMNI_MAPPING_' + name
    pid = os.getenv(prefix + '_PID', '')
    start = os.getenv(prefix + '_START', '')
    if not (pid.isdigit() and int(pid) > 1 and start.isdigit()):
        return {}
    return {int(pid): (kind, start)}


def close_rviz():
    view = owned_process('RVIZ', 'rviz')
    if not view:
        return
    # Give ROS a chance to unregister before handling a stalled X11 client.
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            stop(view, sig, 1.5)
            return
        except SystemExit:
            continue
    stop(view, signal.SIGKILL, 2)


def tagged(pid, marker):
    path = '/proc/%d' % pid
    try:
        if pid <= 1 or os.stat(path).st_uid != os.getuid():
            return False
        with open(path + '/environ', 'rb') as f:
            return marker in f.read().split(b'\0')
    except (IOError, OSError):
        return False


def close_run(token, launcher):
    # roslaunch creates separate process groups for nodes. An inherited
    # per-run marker also covers orphans and a run.sh still starting up.
    if len(token) != 36 or any(c not in '0123456789abcdef-' for c in token):
        raise SystemExit('Invalid run token')
    marker = ('OMNI_RUN_ID=' + token).encode('ascii')

    def members():
        return [int(n) for n in os.listdir('/proc')
                if n.isdigit() and tagged(int(n), marker)]

    def send(pid, sig):
        if tagged(pid, marker):
            try:
                os.kill(pid, sig)
            except OSError:
                if tagged(pid, marker):
                    raise

    if launcher:
        # A background shell may inherit ignored SIGINT. roslaunch handles
        # SIGTERM with its normal shutdown sequence.
        send(launcher, signal.SIGTERM)
        end = time.time() + 15
        while tagged(launcher, marker) and time.time() < end:
            time.sleep(.1)
    for sig, seconds in ((signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        end = time.time() + seconds
        pending = members()
        for pid in pending:
            send(pid, sig)
        while pending and time.time() < end:
            time.sleep(.1)
            pending = [pid for pid in pending if tagged(pid, marker)]
        if not members():
            return
    raise SystemExit('ROS processes still running: %s' % members())


def close_session():
    token = os.getenv('OMNI_MAPPING_RUN')
    if token:
        close_run(token, int(os.getenv('OMNI_MAPPING_LAUNCH_PID', '0')))
        return
    try:
        close_rviz()
    finally:
        # roslaunch shuts down its own nodes and any master it started.
        # Never signal a shared master or kill individual drivers by name.
        launch = owned_process('LAUNCH', 'mapping')
        if launch:
            stop(launch, signal.SIGINT, 35)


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
    if sys.argv[1:2] in (['--close-session'], ['--close-rviz'], ['--close-run']):
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, signal.SIG_IGN)
    if len(sys.argv) == 4 and sys.argv[1] == '--close-run':
        close_run(sys.argv[2], int(sys.argv[3]))
    elif sys.argv[1:] == ['--close-session']:
        close_session()
    elif sys.argv[1:] == ['--close-rviz']:
        close_rviz()
    elif len(sys.argv) == 1:
        replace()
    else:
        sys.exit('Usage: mapping_replace.py [--close-rviz | --close-session]')
