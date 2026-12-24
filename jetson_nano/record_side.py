"""Read-only SSH capture of ROS chassis telemetry and the keyboard drive log."""
import datetime
import json
from pathlib import Path
import re
import subprocess
import sys


REMOTE = r"""
cd "$HOME/omni" || exit 1
source "${OMNI_WS:-$HOME/omni_nano_ws}/devel/setup.bash" || exit 1
py=python
if [ "$ROS_DISTRO" = noetic ]; then py=python3; fi
exec timeout 900 "$py" -Bu - <<'PY'
from __future__ import print_function
import glob, json, math, os, sys, threading, time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import rospy

lock = threading.Lock()
state = dict(command=None, pose=None)

def receive(msg, kind):
    with lock:
        if kind == 'command':
            state['command'] = [msg.linear.x, msg.linear.y, msg.angular.z]
        elif kind == 'pose':
            p = msg.pose.pose
            state['pose'] = [msg.header.stamp.to_sec(), p.position.x, p.position.y,
                2*math.atan2(p.orientation.z, p.orientation.w), msg.twist.twist.angular.z]
        else:
            print('live', json.dumps(dict(state, t=time.time(), diag=msg.data.strip())))

def keys():
    offsets = {}
    started = time.time()
    while True:
        files = sorted(glob.glob('logs/drive_*.jsonl'), key=os.path.getmtime)
        for name in files[-4:]:
            if os.path.getmtime(name) < started-3600:
                continue
            with open(name) as f:
                f.seek(offsets.get(name, 0))
                while True:
                    line = f.readline()
                    if not line.endswith('\n'):
                        break
                    with lock:
                        print(os.path.basename(name), line.rstrip())
                    offsets[name] = f.tell()
        time.sleep(.25)

worker = threading.Thread(target=keys)
worker.daemon = True
worker.start()
rospy.init_node('side_observer', anonymous=True, disable_rosout=True)
subs = [rospy.Subscriber(topic, cls, receive, callback_args=kind, queue_size=50)
        for topic, cls, kind in [('/cmd_vel', Twist, 'command'), ('/odom', Odometry, 'pose'),
                                 ('/chassis/diag', String, 'diag')]]
rospy.spin()
PY
"""


def record(host):
    dest = Path(__file__).resolve().parent / 'calibration' / datetime.datetime.now().strftime('side_%Y%m%d_%H%M%S')
    dest.mkdir()
    print('Jetson | Read-only A/D capture | Ctrl+C to stop\n', dest, flush=True)
    with subprocess.Popen(['ssh', '-T', '-o', 'StrictHostKeyChecking=yes', '-o', 'ConnectTimeout=10',
                           host, 'bash -s'], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as ssh:
        ssh.stdin.write(REMOTE.encode('ascii'))
        ssh.stdin.close()
        total = 0
        for raw in ssh.stdout:
            name, _, line = raw.decode('utf-8', 'replace').partition(' ')
            if name == 'live':
                name = 'live.jsonl'
            elif not re.fullmatch(r'drive_\d+_\d+\.jsonl', name):
                continue
            try:
                data = json.loads(line)
            except ValueError:
                continue
            with (dest / name).open('ab') as out:
                out.write(line.rstrip().encode('utf-8') + b'\n')
            if name == 'live.jsonl':
                total += 1
                if total % 20 == 1:
                    print('Recording | %d diag frames | %s' % (total, data['diag'].split('V=')[-1][:25]), flush=True)
        return ssh.wait()


if __name__ == '__main__':
    try:
        sys.exit(record(sys.argv[1]))
    except KeyboardInterrupt:
        pass
