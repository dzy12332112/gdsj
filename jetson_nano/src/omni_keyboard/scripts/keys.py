#!/usr/bin/env python
import curses, json, math, os, rospy, signal, threading, time
from collections import deque
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

clock = getattr(time, 'monotonic', lambda: os.times()[4])
mapping = os.environ.get('OMNI_MAPPING_KEYS') == '1'
rviz_pid = int(os.environ.get('OMNI_MAPPING_RVIZ_PID') or 0) if mapping else 0


class X11Link(object):
    """Check the same forwarded display as the keyboard xterm before motion."""
    def __init__(self):
        import ctypes as ct
        class Cookie(ct.Structure):
            _fields_ = [('sequence', ct.c_uint)]
        ptr = ct.c_void_p
        lib = self.lib = ct.CDLL('libxcb.so.1')
        lib.xcb_connect.argtypes = [ct.c_char_p, ptr]
        lib.xcb_connect.restype = ptr
        lib.xcb_get_input_focus.argtypes = [ptr]
        lib.xcb_get_input_focus.restype = Cookie
        lib.xcb_poll_for_reply.argtypes = [ptr, ct.c_uint, ct.POINTER(ptr), ct.POINTER(ptr)]
        lib.xcb_flush.argtypes = lib.xcb_connection_has_error.argtypes = [ptr]
        lib.xcb_disconnect.argtypes = [ptr]
        lib.xcb_disconnect.restype = None
        self.free = ct.CDLL(None).free
        self.free.argtypes = [ptr]
        self.free.restype = None
        self.display = lib.xcb_connect(None, None)
        if not self.display or lib.xcb_connection_has_error(self.display):
            if self.display:
                lib.xcb_disconnect(self.display)
            raise RuntimeError('No X11 connection for mapping keys')

        self.confirmed = None
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._probe)
        self.worker.daemon = True
        self.worker.start()

    def _probe(self):
        # Pipeline small round trips. Serial probes would leave a blind
        # interval every time two successive RTTs add up to over 140 ms.
        import ctypes as ct
        pending = deque()
        lib, display = self.lib, self.display
        last = None
        try:
            while not self.stop.is_set() and not lib.xcb_connection_has_error(display):
                now = clock()
                if len(pending) < 10 and (last is None or not 0 <= now-last < .025):
                    pending.append((now, lib.xcb_get_input_focus(display).sequence))
                    if lib.xcb_flush(display) <= 0:
                        break
                    last = now
                while pending:
                    start, seq = pending[0]
                    reply, error = ct.c_void_p(), ct.c_void_p()
                    if not lib.xcb_poll_for_reply(display, seq, ct.byref(reply), ct.byref(error)):
                        break
                    pending.popleft()
                    self.free(reply)
                    self.free(error)
                    if error or not reply:
                        return
                    # Never renew from the arrival time of a delayed reply.
                    self.confirmed = start
                self.stop.wait(.005 if pending else .025)
        finally:
            self.confirmed = None
            lib.xcb_disconnect(display)

    def fresh(self):
        stamp = self.confirmed
        return stamp is not None and 0 <= clock()-stamp < .14

    def close(self):
        self.stop.set()
        self.worker.join(.15)


def latest_key(win, ch, keys, link):
    if ch not in keys:
        return ch
    if not hasattr(win, 'nodelay'):
        return ch if not link or link.fresh() else ''
    # Coalesce auto-repeat instead of playing an old burst back one frame
    # at a time. Stop/exit have priority over any pending direction.
    win.nodelay(True)
    try:
        for _ in range(64):
            k = win.getch()
            if k < 0:
                break
            ch = chr(k).lower() if k < 128 else ''
            if ch not in keys:
                return ch
        else:
            curses.flushinp()
            return ''
    finally:
        win.timeout(100)
    if link and not link.fresh():
        curses.flushinp()
        return ''
    return ch


def bounded(value, limit):
    return max(-limit, min(limit, value))


class LineAssist(object):
    """Hold the starting line for manual cardinal moves in odom coordinates."""
    # On this load lateral travel loses about 0.10-0.16 m of forward
    # displacement per metre left, relative to encoder odometry.
    SIDE_SHEAR = .11

    def __init__(self):
        self.reset()

    def reset(self):
        self.origin = None
        self.errors = (0., 0.)
        self.key = None

    def command(self, key, requested, pose, now, imu_ok):
        vx, vy, wz = requested
        speed = math.hypot(vx, vy)
        if key not in ('w', 's', 'a', 'd') or not speed or wz:
            # A terminal timeout always sends zero. Retain only the reference
            # through the initial OS key-repeat delay, never the motion.
            if key:
                self.reset()
            return requested
        if pose is None or not 0 <= now-pose[0] < .18:
            self.reset()
            return requested
        _, x, y, yaw, rate = pose
        if self.key != key or not 0 <= now-self.last_key < .70:
            self.key = key
            self.origin = x, y, yaw
            self.started = now
        elif now-self.last_key > .20:
            self.started = now
        self.last_key = now
        ox, oy, h = self.origin
        # Direction and left normal of this particular move, including S/D.
        ux, uy = vx/speed, vy/speed
        nx = -uy*math.cos(h)-ux*math.sin(h)
        ny = -uy*math.sin(h)+ux*math.cos(h)
        cross = (x-ox)*nx + (y-oy)*ny
        # Positive cross track is left of travel for BOTH A and D.
        # Correct the measurement too, or feedback cancels the trim.
        shear = self.SIDE_SHEAR if key in ('a', 'd') else 0.
        along = (x-ox)*ny - (y-oy)*nx
        cross += shear*along
        angle = math.atan2(math.sin(yaw-h), math.cos(yaw-h))
        self.errors = (angle, cross)

        # Ease the initial wheel-speed step while retaining the selected cruise.
        cruise = min(speed, .20+1.5*(now-self.started))
        # Hold the line in the original frame, then rotate into base_link.
        # Keep the translational norm constant while correcting cross track.
        lateral = bounded(-1.45*cross, min(.050, .13*cruise))
        steer = bounded(math.atan2(lateral, cruise)-angle, .16) - math.atan(shear)
        cs, sn = math.cos(steer), math.sin(steer)
        correction = -3.3*angle-.38*rate
        if shear and imu_ok:
            # M1 reaches rolling speed earlier. Fade as the other wheels
            # catch up, and leave any opposite yaw to the feedback loop.
            start = max(0., 1.-(now-self.started)/.35)
            if uy*angle >= -.01 and uy*rate >= -.05:
                correction -= uy*min(.18, .45*cruise)*start
        if not imu_ok:
            correction *= .45
        turn = bounded(correction, min(.60, 1.25*cruise))
        return cruise*(ux*cs-uy*sn), cruise*(uy*cs+ux*sn), turn


class Feedback(object):
    """Latest odometry snapshot and matched diagnostic history."""
    def __init__(self):
        self.recent = deque(maxlen=100)
        self.last_fault = '0'
        self.key = '-'
        self.status = 'Waiting for chassis feedback'
        self.connection = (clock(), False, 0)
        self.saved = ''
        self.pose = None
        self.imu_ok = False
        self.board_tracking = False
        self.sent = (0.,0.,0.)
        self.errors = (0.,0.)
        self.log_until = 0.
        self.drive_file = 'drive_%d_%d.jsonl' % (int(time.time()*1000), os.getpid())
        self.log_failed = False

    def odometry(self, msg):
        p = msg.pose.pose
        q = p.orientation
        state = (msg.header.stamp.to_sec(), p.position.x, p.position.y,
                 2*math.atan2(q.z, q.w), msg.twist.twist.angular.z)
        self.pose = None if any(math.isnan(v) or math.isinf(v) for v in state) else state

    def log_drive(self, stamp, line):
        folder = os.environ.get('OMNI_LOG_DIR')
        if not folder or self.log_failed:
            return
        if self.key != '-':
            self.log_until = stamp+.65
        if stamp > self.log_until:
            return
        record = dict(t=stamp, key=self.key, command=self.sent, pose=self.pose,
                      input_state=getattr(self, 'input_state', None),
                      errors=self.errors, diag=line)
        try:
            if not os.path.isdir(folder):
                os.makedirs(folder)
            with open(os.path.join(folder, self.drive_file), 'a') as out:
                out.write(json.dumps(record, separators=(',',':'))+'\n')
        except (IOError, OSError):
            self.log_failed = True
            self.saved = 'Could not save drive log'

    def update(self, msg):
        stamp = time.time()
        self.recent.append('%.3f key=%s %s\n' % (stamp, self.key, msg.data.strip()))
        f = dict(p.split('=', 1) for p in msg.data.split(',') if '=' in p)
        previous, was_syncing, generation = self.connection
        now = clock()
        syncing = f.get('bridge') == 'sync'
        if now-previous >= .25 or (syncing and not was_syncing):
            generation += 1
        self.connection = (now, syncing, generation)
        self.imu_ok = f.get('imu') == '2'
        self.board_tracking = f.get('track') if f.get('track') in ('3','4','5') else False
        self.log_drive(stamp, msg.data.strip())
        fault = f.get('fault')
        if fault is None:
            self.status = 'Invalid chassis feedback'
            return
        if f.get('wd') == '200/1':
            self.status = 'Command timed out. Release keys and press SPACE.'
        elif fault == '0':
            self.status = 'M2 target/RPM/PWM/count  ' + f.get('M2', '-').strip()
        else:
            reason = {'1':'M1 reverse', '2':'M2 reverse', '3':'M3 reverse',
                      '4':'M1 low RPM', '5':'M2 low RPM', '6':'M3 low RPM',
                      '7':'M1 encoder'}.get(fault, 'chassis')
            self.status = 'STOP fault=%s %s | Ctrl+C exit, inspect vehicle' % (fault, reason)
            if fault != self.last_fault:
                self.save(stamp)
        self.last_fault = fault

    def save(self, stamp):
        folder = os.environ.get('OMNI_LOG_DIR', os.path.expanduser('~/omni/logs'))
        name = 'teleop_%d_%d.log' % (int(stamp * 1000), os.getpid())
        try:
            if not os.path.isdir(folder):
                os.makedirs(folder)
            with open(os.path.join(folder, name), 'w') as log:
                log.writelines(self.recent)
            self.saved = 'Log: ' + name
        except (IOError, OSError):
            self.saved = 'Could not save telemetry log'


def run(win):
    win.timeout(100)
    if mapping:
        # Do not execute keys typed while waiting for ROS, RViz or the IMU.
        curses.flushinp()
    exit_help = 'Ctrl+C save & exit' if mapping else 'Ctrl+C exit'
    win.addstr("W/S forward/back  A/D left/right  Q CW  E CCW  Z/C diagonals\n+/- speed  [/] yaw rate  SPACE stop  %s\n" % exit_help)
    # Integer steps avoid drift when adjusting the setpoint repeatedly.
    linear_steps, yaw_steps = 10, 16
    assist = LineAssist()
    last_draw = None
    last_key = None
    armed = 0

    # ROS base_link axes. The serial bridge alone handles STM32 polarity.
    keys = dict(w=(1,0,0),s=(-1,0,0),a=(0,1,0),d=(0,-1,0),
                q=(0,0,-1),e=(0,0,1),z=(.707,.707,0),c=(.707,-.707,0))
    while not rospy.is_shutdown():
        k=win.getch()
        # SSH may deliver SIGHUP only to the shell. On a closed PTY getch()
        # then keeps returning ERR immediately instead of waiting for input.
        if mapping and not os.isatty(0):
            break
        ch=chr(k).lower() if 0<=k<128 else ''
        direction = ch in keys
        ch = latest_key(win, ch, keys, link)
        stamp = link.confirmed if link else None
        feedback.input_state = dict(t=time.time(), timeout=k < 0,
            dropped=direction and not ch,
            x11_ms=None if stamp is None else round(1000*(clock()-stamp), 1))
        if ch in ('x', '\x03'): break
        if rviz_pid > 0:
            # Only monitor the RViz process started by this map.sh.
            try:
                os.kill(rviz_pid, 0)
            except OSError:
                break
        if ch==' ' and hasattr(curses,'flushinp'):
            curses.flushinp()
        # A held direction can auto-repeat through a disconnect. Only an
        # explicit stop after synchronization can arm this keyboard again.
        received, syncing, generation = feedback.connection
        status = feedback.status
        if not 0 <= clock()-received < .25:
            armed = None
            status = 'STOP: chassis offline. Reconnecting...'
        elif syncing:
            armed = None
            if feedback.last_fault == '0':
                status = 'STOP: checking connection and wheel standstill...'
        elif armed != generation:
            if ch == ' ':
                armed = generation
            else:
                status = 'Reconnected. Release direction keys and press SPACE.'
        if armed != generation:
            assist.reset()
            if ch in keys:
                ch = ''
                feedback.input_state['dropped'] = True
        if ch in ('+','=','-'):
            linear_steps=max(0, linear_steps + (1 if ch!='-' else -1))
        if ch in ('[',']'):
            yaw_steps=max(0, yaw_steps + (1 if ch==']' else -1))
        speed, yaw = linear_steps/20.0, yaw_steps/10.0
        x,y,w=keys.get(ch,(0,0,0))
        m=Twist()
        requested = (x*speed,y*speed,w*yaw)
        if feedback.board_tracking:
            assist.reset()
            sent = requested
        else:
            sent = assist.command(ch, requested, feedback.pose,
                                  time.time(), feedback.imu_ok)
        m.linear.x,m.linear.y,m.angular.z = sent
        feedback.sent, feedback.errors = sent, assist.errors
        feedback.key = ch if ch in keys else '-'
        pub.publish(m)
        # Keep terminal output small on the same SSH transport as RViz.
        now = clock()
        if ch == last_key and last_draw is not None and 0 <= now-last_draw < .15:
            continue
        last_key, last_draw = ch, now
        win.addstr(2,0,"%.2f m/s  %.1f rad/s   key: %s   "%(speed,yaw,ch or '-'))
        rows, cols = win.getmaxyx()
        if rows >= 6 and cols >= 2:
            for row, line in enumerate((status, feedback.saved), 3):
                win.addstr(row, 0, line[:cols-1].ljust(cols-1))
        if rows >= 7 and cols >= 2:
            if feedback.board_tracking:
                line = 'STM32 track=%s   Raw ROS commands   IMU ' % feedback.board_tracking + (
                    'OK' if feedback.imu_ok else 'unavailable')
            else:
                line = 'Yaw %+.1f deg   Cross %+.1f cm   Turn %+.2f rad/s' % (
                    math.degrees(assist.errors[0]),100.*assist.errors[1],sent[2])
            win.addstr(5, 0, line[:cols-1].ljust(cols-1))

rospy.init_node('omni_keyboard',disable_signals=True)
feedback = Feedback()
sub = rospy.Subscriber('/chassis/diag', String, feedback.update, queue_size=10)
odom_sub = rospy.Subscriber('/odom', Odometry, feedback.odometry, queue_size=1)
pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1,tcp_nodelay=True)
link = None
snapshot = os.getenv('OMNI_MAPPING_SNAPSHOT') if mapping else None
last_map = None


def remember_map(msg):
    global last_map
    if msg.info.width and msg.info.height and len(msg.data) == msg.info.width * msg.info.height:
        last_map = msg


def save_snapshot():
    grid = last_map
    if snapshot and grid is not None:
        from genpy import SerializationError
        try:
            with open(snapshot, 'wb') as stream:
                grid.serialize(stream)
        except (IOError, OSError, SerializationError) as exc:
            rospy.logwarn('Map snapshot unavailable: %s', exc)


def hangup(_signum, _frame):
    raise SystemExit(129)


try:
    if mapping:
        signal.signal(signal.SIGHUP, hangup)
    if snapshot:
        # Hold one complete grid in RAM. Never write maps in the control loop.
        from nav_msgs.msg import OccupancyGrid
        map_sub = rospy.Subscriber('/map', OccupancyGrid, remember_map, queue_size=1)
    if os.environ.get('OMNI_MAPPING_X11') == '1':
        link = X11Link()
    curses.wrapper(run)
except KeyboardInterrupt:
    pass
finally:
    if mapping:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        pub.publish(Twist())
        time.sleep(.15)
    except rospy.ROSException:
        if not rospy.is_shutdown():
            raise
    save_snapshot()
    rospy.signal_shutdown('exit')
    if link:
        link.close()
