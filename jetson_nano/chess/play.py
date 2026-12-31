"""Team entry point. Defaults to an offline simulation; no ROS publisher in check mode."""
import argparse
import json
import multiprocessing
import os
from pathlib import Path
import queue
import select
import signal
import socket
import subprocess
import sys
import threading
import time

# On Melodic, do not import ROS's Python 2 cv2.so into this Python 3 process.
# Keep PYTHONPATH in the environment for the ROS child.
sys.path[:] = [p for p in sys.path if '/python2.7/' not in p]

from calibrate import verified_range
from geometry import Camera, ROOT, load, load_camera, settings, simulation_settings
from match import Match, Halt
from strategy import Piece, angle, dist, start_pose
from servo import View, consensus, interpolate, map_pieces
from vision import Video, backend, locate, set_cpu_affinity


class MonitorWriter:
    """Encode the read-only monitor image away from the inference loop."""
    def __init__(self, path):
        self.path = path
        self.condition = threading.Condition()
        self.pending = None
        self.closed = False
        self.next_submit = 0.
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def submit(self, frame, boxes):
        now = time.monotonic()
        if now < self.next_submit:
            return
        self.next_submit = now + .15
        with self.condition:
            if self.closed:
                return
            self.pending = frame, boxes
            self.condition.notify()

    def run(self):
        try:
            import cv2
        except ImportError:
            return
        while True:
            with self.condition:
                while self.pending is None and not self.closed:
                    self.condition.wait(.2)
                if self.pending is None:
                    if self.closed:
                        return
                    continue
                frame, boxes = self.pending
                self.pending = None
            try:
                view = frame.copy()
                for label, box, confidence in boxes:
                    x, y, right, bottom = map(int, box)
                    colour = (40, 60, 255) if label == 'red' else (255, 245, 120)
                    cv2.rectangle(view, (x, y), (right, bottom), colour, 2)
                    cv2.putText(view, '%s %.2f' % (label, confidence),
                                (x, max(y-4, 15)), cv2.FONT_HERSHEY_SIMPLEX,
                                .55, colour, 1, cv2.LINE_AA)
                ok, encoded = cv2.imencode('.jpg', view,
                                           [int(cv2.IMWRITE_JPEG_QUALITY), 78])
                if ok:
                    temporary = '%s.%s.tmp' % (self.path, os.getpid())
                    with open(temporary, 'wb') as stream:
                        stream.write(encoded.tobytes())
                    os.replace(temporary, self.path)
            except Exception:
                # Monitoring is diagnostic and must never stop the control loop.
                pass

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = None
            self.condition.notify()
        self.thread.join(1.)


def infer(index, model, cfg, data, output, stop, frames=None):
    """Run the local TensorRT engine against the newest USB frame."""
    set_cpu_affinity()
    video = None
    publisher = None
    monitor = None
    try:
        cam = Camera(data)
        limits = verified_range(data, cfg)
        forward = backend(model)
        video = Video(index, cfg['image_size'], pipeline=True)
        if frames is not None:
            from camera_video import Publisher
            frames.cancel_join_thread()
            publisher = Publisher(frames)
        stamp = 0.
        seq = 0
        monitor_path = os.environ.get('JETSON_MONITOR_FRAME')
        if monitor_path:
            monitor = MonitorWriter(monitor_path)
        while not stop.is_set():
            stamp, frame, boxes = video.detect_latest(stamp, forward, cfg['confidence'])
            seq += 1
            if publisher is not None:
                publisher.submit(seq, frame, boxes)
            if monitor:
                # The web monitor must not open /dev/video0 a second time.
                monitor.submit(frame, boxes)
            found = locate(boxes, cam, cfg, (0., 0., 0.), limits)
            msg = (stamp, [Piece(xy, p.color) for p, xy, _, _ in found],
                   [tuple(map(int, box)) for _, _, _, box in found])
            try:
                output.put_nowait(msg)
            except queue.Full:
                # Discard backlog if the motion controller is planning or checking localization.
                try:
                    output.get_nowait()
                    output.put_nowait(msg)
                except (queue.Empty, queue.Full):
                    pass
    except Exception as exc:
        print('Vision stopped:', str(exc), file=sys.stderr, flush=True)
    finally:
        if publisher:
            publisher.close()
        if monitor:
            monitor.close()
        if video:
            video.close()


class Inference:
    def __init__(self, args, cfg, data):
        ctx = multiprocessing.get_context('spawn')
        self.queue, self.stop = ctx.Queue(3), ctx.Event()
        self.display = None
        if os.getenv('DISPLAY') and not args.no_video:
            from camera_video import Display
            self.display = Display(args.team)
        self.worker = ctx.Process(target=infer, args=(args.camera, args.model, cfg, data,
                                                      self.queue, self.stop, self.display.frames if self.display else None), daemon=True)
        self.worker.start()
        self.latest, self.limit = None, cfg['max_frame_age']

    def check(self, starting=False):
        deadline = time.monotonic()+(60. if starting else 0.)
        while self.worker.is_alive():
            try:
                self.latest = self.queue.get(timeout=.1) if starting else self.queue.get_nowait()
            except queue.Empty:
                if self.latest and 0 <= time.monotonic()-self.latest[0] <= self.limit:
                    return self.latest
                if time.monotonic() >= deadline:
                    break
            if self.latest and starting and time.monotonic()-self.latest[0] <= self.limit:
                return self.latest
        raise Halt('No recent inference. Check camera and inference latency before driving.')

    def close(self):
        self.stop.set()
        self.worker.join(2.)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join(1.)
        self.queue.close()
        if self.display:
            self.display.close()


class Vehicle:
    now = staticmethod(time.monotonic)

    def __init__(self, args, cfg, data, video):
        self.cfg, self.video = cfg, video
        self.history = []
        self.pending = []
        self.view = self.guide = None
        self.locks = 0
        self.servo_enabled = True
        self.near, self.far = verified_range(data, cfg)
        if self.near > .38 or self.far < .82:
            raise Halt('Check board through at least 0.82 m forward in base_link, near <=0.38 m')
        self.phase = 'ready'
        self.driving = False
        self.parent, child = socket.socketpair(socket.AF_UNIX, getattr(socket, 'SOCK_SEQPACKET', 5))
        self.parent.settimeout(15.)
        python = 'python3' if os.getenv('ROS_DISTRO') == 'noetic' else 'python'
        with child:
            self.process = subprocess.Popen(
                [python, '-B', str(ROOT/'ros_bridge.py'), str(child.fileno()),
                 'active' if args.execute else 'readonly', str(cfg['body_radius']),
                 'race' if cfg['race'] else 'standard'],
                pass_fds=(child.fileno(),))

    def exchange(self, cmd=(0., 0., 0.)):
        if self.driving and select.select([sys.stdin], [], [], 0)[0]:
            raise Halt('Console input or terminal closed')
        stamp, pieces, boxes = self.video.check()
        if any(cmd) and (self.view is None or self.now()-self.view.stamp > self.cfg['max_frame_age']):
            raise Halt('Cannot align image and TF timestamps')
        sent = self.now()
        self.parent.send(json.dumps(cmd, allow_nan=False).encode('ascii'))
        reply = self.parent.recv(4096)
        if not reply:
            raise Halt('ROS bridge stopped')
        result = json.loads(reply.decode('ascii'))
        if isinstance(result, str):
            raise Halt(result)
        self.position, self.idle = tuple(result[0]), result[1]
        # New-car control intentionally treats the opponent vehicle as
        # unknown. The bridge may still return the raw lidar diagnostic, but
        # it never enters the planner's contact or yielding logic.
        self.rival = None if self.cfg.get('ignore_rival_lidar') else (result[3] if len(result) > 3 else None)
        received = self.now()
        # ROS time and the monotonic clock have different origins. Only
        # subtract the TF age, never compare the two absolute timestamps.
        pose_time = (sent+received)*.5-result[2]
        if not self.history or pose_time > self.history[-1][0]+.002:
            self.history.append((pose_time, self.position))
            self.history = self.history[-64:]
        if ((not self.view or stamp > self.view.stamp)
                and (not self.pending or stamp > self.pending[-1][0])):
            self.pending.append((stamp, pieces, boxes))
        # A fast camera may deliver several frames before the next odom TF.
        # Keep them until both surrounding poses arrive.
        while self.pending and self.pending[0][0] <= self.history[-1][0]:
            frame_time, detections, bounds = self.pending.pop(0)
            at = interpolate(self.history, frame_time)
            if at is not None:
                self.view = View(frame_time, at, detections, bounds)

    def settle(self):
        until = self.now()+3.
        first = self.now()
        while True:
            self.exchange()
            if self.idle and self.now()-first > .36:
                return
            if self.now() > until:
                raise Halt('No confirmed standstill')
            time.sleep(.04)

    def pose(self):
        return self.position

    def check_timing(self):
        """Exercise the full camera + TF pipeline at standstill, including gaps."""
        start = self.now()
        peak = frames = 0
        last = None
        while self.now()-start < 4.:
            self.exchange()
            if not self.idle:
                raise Halt('Chassis moved during preflight')
            if self.view and self.view.stamp > start:
                peak = max(peak, self.now()-self.view.stamp)
                if peak > self.cfg['max_frame_age']:
                    raise Halt('Camera/TF delay too high during preflight')
                if self.view.stamp != last:
                    frames += 1
                    last = self.view.stamp
            time.sleep(.04)
        print('Live camera+TF: %d frames in 4 s, peak age %.0f ms, limit %.0f ms' %
              (frames, 1000*peak, 1000*self.cfg['max_frame_age']), flush=True)
        if frames < 3 or self.now()-last > self.cfg['max_frame_age']:
            raise Halt('Not enough recent frames paired with a valid TF')

    def begin_leg(self):
        before = self.pose()
        self.exchange()
        # A planning pause may have left no pose bracketing the latest frame.
        until = self.now()+1.5
        while self.view is None or self.now()-self.view.stamp > self.cfg['max_frame_age']:
            if self.now() >= until:
                raise Halt('Camera and vehicle timestamps unavailable')
            time.sleep(.03)
            self.exchange()
        if not self.idle:
            # Continue from measured feedback instead of terminating on transient pose change.
            self.exchange()

    def step(self, cmd):
        if self.guide and self.phase == 'push' and self.guide.stamp != getattr(self, 'logged', None):
            self.logged = self.guide.stamp
            print('servo=%s shift=%+.1f mm age=%.0f ms' %
                  (self.guide.mode, self.guide.shift*1000, (self.now()-self.logged)*1000), flush=True)
        self.exchange(cmd)
        time.sleep(.04)

    def vision(self):
        return self.view

    def observe(self):
        self.exchange()
        start = self.pose()
        samples = []
        after = self.now()
        until = after+4.
        while len(samples) < 3:
            self.exchange()
            pose = self.pose()
            if not self.idle or dist(start, pose) > .015 or abs(angle(pose[2]-start[2])) > .025:
                # Rebase observations after a closed-loop pose correction.
                start, samples = pose, []
            if self.view and self.view.stamp > after:
                samples.append(map_pieces(self.view, self.cfg))
                after = self.view.stamp
            if self.now() >= until:
                raise Halt('Need three fresh camera observations')
            time.sleep(.03)
        pieces = consensus(samples)
        print('map (m):', [(p.color, round(p.xy[0], 3), round(p.xy[1], 3))
                           for p in pieces], flush=True)
        return pieces

    def announce(self, plan):
        print('Push: group=%d own=%d predicted=%d yaw=%.3f stage=%s stop=%s' %
              (len(plan.group), plan.own, len(plan.forecast), plan.yaw, plan.stage, plan.stop),
              flush=True)

    def close(self):
        self.parent.close()
        try:
            self.process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=2)


def interrupt(signum, frame):
    # Operator stops must propagate through the bridge's retry loop.
    raise KeyboardInterrupt('Signal %d' % signum)


def stop_launch(launch):
    """Only signal the ROS group we started. Other sessions may now own the ports."""
    if launch is not None and launch.poll() is None:
        try:
            os.killpg(launch.pid, signal.SIGINT)
        except (OSError, AttributeError):
            try:
                launch.send_signal(signal.SIGINT)
            except OSError:
                pass
        try:
            launch.wait(timeout=25.)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(launch.pid, signal.SIGTERM)
            except (OSError, AttributeError):
                try:
                    launch.terminate()
                except OSError:
                    pass
            try:
                launch.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(launch.pid, signal.SIGKILL)
                except (OSError, AttributeError):
                    try:
                        launch.kill()
                    except OSError:
                        pass
                launch.wait()


def check_start(team, pose):
    expected = start_pose(team)
    if not (dist(pose, expected) <= .08 and abs(angle(pose[2]-expected[2])) <= .12):
        raise Halt('Unexpected start pose for %s: %r' % (team, pose))


def launch_match(args, cfg, data):
    # Use a private local ROS master so a new seed never resets another session.
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        address = sock.getsockname()
    os.environ['ROS_MASTER_URI'] = 'http://%s:%d' % address
    os.environ['CHESS_MASTER_PORT'] = str(address[1])
    os.environ['ROS_IP'] = '127.0.0.1'
    os.environ.pop('ROS_HOSTNAME', None)
    if getattr(args, 'bench_check', False):
        os.environ['OMNI_BENCH_CHECK'] = '1'
    monitor = None
    monitor_script = ROOT.parent/'tools/jetson_monitor.py'
    if getattr(args, 'monitor', False) is True and monitor_script.is_file():
        monitor_port = int(os.environ.get('JETSON_MONITOR_PORT', '8765'))
        # Keep an already occupied port usable by selecting the next local port.
        # The selected URL is printed for the operator to open through SSH.
        for candidate in range(monitor_port, monitor_port + 20):
            try:
                with socket.socket() as probe:
                    probe.bind(('127.0.0.1', candidate))
            except OSError:
                continue
            monitor_port = candidate
            break
        monitor_env = os.environ.copy()
        monitor_env['JETSON_MONITOR_PORT'] = str(monitor_port)
        monitor_env['JETSON_MONITOR_FRAME'] = '/tmp/omni_chess_camera.jpg'
        monitor_python = 'python3' if os.getenv('ROS_DISTRO') == 'noetic' else 'python'
        # The monitor imports rospy.  Start it through the ROS setup script so
        # Python 2 on Melodic receives ROS_PACKAGE_PATH and PYTHONPATH before
        # importing rospy.  Starting bare `python` prints a URL then exits.
        ros_distro = os.getenv('ROS_DISTRO', 'melodic')
        monitor_cmd = ('source /opt/ros/%s/setup.bash && exec %s -u %s' %
                       (ros_distro, monitor_python, str(monitor_script)))
        monitor = subprocess.Popen(['bash', '-lc', monitor_cmd],
                                   stdin=subprocess.DEVNULL, env=monitor_env,
                                   start_new_session=True)
        monitor_host = monitor_env.get('JETSON_MONITOR_HOST')
        if not monitor_host:
            try:
                # UDP connect only asks the kernel for the route's source
                # address. It does not send a packet and avoids hostname
                # resolution to Jetson's loopback alias 127.0.1.1.
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                    probe.connect(('8.8.8.8', 80))
                    monitor_host = probe.getsockname()[0]
            except socket.error:
                monitor_host = '127.0.0.1'
        print('Monitor http://%s:%d (map + camera + health)' %
              (monitor_host, monitor_port), flush=True)
        os.environ['JETSON_MONITOR_FRAME'] = monitor_env['JETSON_MONITOR_FRAME']
    # Start capture before AMCL. Localization can take a long time when the
    # first scan is weak, and the monitor must still show the live camera
    # during that period. The same inference worker owns /dev/video0 for the
    # whole session, so the monitor only reads its JPEG handoff file.
    video = launch = None
    try:
        video = Inference(args, cfg, data)
        pose = start_pose(args.team)
        print('Starting AMCL for %s at %r' % (args.team, pose), flush=True)
        launch = subprocess.Popen(['bash', str(ROOT/'jetson.sh'), 'amcl'],
                                  stdin=subprocess.DEVNULL, start_new_session=True)
        deadline = time.monotonic()+50.
        while True:
            if launch.poll() is not None:
                raise Halt('AMCL launch failed. Check ports and ROS logs.')
            if time.monotonic() >= deadline:
                raise Halt('ROS master startup timed out')
            try:
                with socket.create_connection(address, timeout=.3):
                    break
            except OSError:
                time.sleep(.2)
        python = 'python3' if os.getenv('ROS_DISTRO') == 'noetic' else 'python'
        # Localization may need more than one minute when the first scan is
        # weak. Keep waiting until the user interrupts the session or ROS
        # itself stops. The surrounding finally block still shuts down the
        # private master and monitor cleanly on Ctrl+C.
        seed_mode = '--seed-active' if args.execute else '--seed'
        subprocess.run([python, '-u', '-B', str(ROOT/'ros_bridge.py'), seed_mode]+
                       [str(v) for v in pose], check=True)
        if launch.poll() is not None:
            raise Halt('AMCL stopped during initialization')
        run_vehicle(args, cfg, data, video=video)
    finally:
        stop_launch(launch)
        if video is not None:
            video.close()
        if monitor is not None and monitor.poll() is None:
            monitor.terminate()
            try:
                monitor.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                monitor.kill()
                monitor.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('team', choices=['red', 'white'])
    parser.add_argument('--launch', action='store_true', help='Start AMCL and seed the team corner')
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--weight', type=float)
    parser.add_argument('--trips', type=int, help='limit number of pushes')
    parser.add_argument('--model', type=Path)
    parser.add_argument('--new-car', action='store_true',
                        help='Simulation only, Y chassis with two L-shaped side plates')
    rival_mode = parser.add_mutually_exclusive_group()
    rival_mode.add_argument('--reckless', action='store_true',
                            help='Simulation only, continue through rival contact and attack its goal')
    rival_mode.add_argument('--balanced', action='store_true',
                            help='Simulation only, avoid the rival except on an active push line')
    rival_mode.add_argument('--defensive', action='store_true',
                            help='Simulation only, keep rival yielding behavior')

    profile = parser.add_mutually_exclusive_group()
    profile.add_argument('--race', action='store_true', help='Use the race dimensions and speeds')
    profile.add_argument('--standard', action='store_true', help='Original centre bar and speeds')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--execute', action='store_true')
    mode.add_argument('--check', action='store_true')
    parser.add_argument('--no-video',action='store_true',help='Disable the SSH X11 camera window')
    parser.add_argument('--bench-check', action='store_true',
                        help='Read-only package check outside the pitch; ignores limited AMCL match and start corner')
    monitor_mode = parser.add_mutually_exclusive_group()
    monitor_mode.add_argument('--monitor', action='store_true',
                              help='Serve the map, camera and health page during a launched run')
    monitor_mode.add_argument('--no-monitor', action='store_true',
                              help='Do not start the local web monitor')
    args = parser.parse_args()
    simulation = not args.execute and not args.check
    if args.bench_check and not args.check:
        parser.error('--bench-check requires --check')
    if args.launch and simulation:
        parser.error('--launch requires --execute or --check')
    race = args.race or ((simulation or args.launch) and not args.standard)
    cfg = simulation_settings(race) if simulation else settings(race)
    if args.new_car:
        if not simulation:
            parser.error('--new-car is simulation-only until the new chassis is measured')
        from simulate import new_car_settings
        policy = ('aggressive' if args.reckless else
                  'defensive' if args.defensive else
                  'balanced' if args.balanced else None)
        cfg = new_car_settings(cfg, policy)
    print('Profile %s, %s %.1f mm, speed travel/push %.3f/%.3f m/s' %
          ('race' if race else 'standard', 'wing opening' if args.new_car else 'total bar',
           1000*cfg['bar_width'], cfg['travel_speed'], cfg['push_speed']))
    if args.weight is not None:
        if not 0 <= args.weight <= 1:
            parser.error('Weight must be in [0,1]')
        cfg['own_weight'] = args.weight
    if args.trips is not None and args.trips < 1:
        parser.error('Trips must be positive')
    if simulation:
        from duel import duel
        rival_cfg = simulation_settings(race)
        if args.new_car:
            rival_cfg = new_car_settings(rival_cfg)
        pitch, reason = duel(args.team, cfg, 0, args.trips, rival_cfg=rival_cfg)
        print('Simulation only:', reason, 'own inside:', pitch.scored(),
              'opponent inside:', pitch.arena.cars[1].scored())
        print('Tactics:', pitch.events)
        return
    if args.execute and cfg['measured'] is not True:
        raw = load(ROOT/'settings.json')
        missing = ['measured'] if raw.get('measured') is not True else []
        if race and raw['race'].get('measured') is not True:
            missing.append('race.measured')
        parser.error('Unconfirmed in %s: %s. Verify dimensions and braking before driving.'
                     % (ROOT/'settings.json', ', '.join(missing)))
    if args.execute and not sys.stdin.isatty():
        parser.error('Motion requires an interactive terminal (SSH with a TTY).')
    if sys.platform != 'linux' or os.getenv('ROS_DISTRO') not in ('melodic', 'noetic'):
        parser.error('Source devel/setup.bash on the robot and launch AMCL')
    if args.model is None:
        args.model = ROOT/'chess.engine'
    if args.execute and args.model and args.model.resolve() != (ROOT/'chess.engine').resolve():
        parser.error('Motion uses the verified TensorRT engine. Use --check for other models.')
    if args.model and args.model.resolve() == (ROOT/'chess.engine').resolve():
        from build_engine import current
        if not current():
            parser.error('Missing or stale TensorRT engine. Run bash chess/jetson.sh build')
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    data = load_camera(cfg)
    if data.get('source', 'local') != 'local':
        parser.error('Calibration belongs to a different camera. Recalibrate this source.')
    verified_range(data, cfg)
    if args.launch:
        return launch_match(args, cfg, data)
    run_vehicle(args, cfg, data)


def run_vehicle(args, cfg, data, video=None):
    owns_video = video is None
    if video is None:
        video = Inference(args, cfg, data)
    robot = None
    try:
        video.check(starting=True)
        robot = Vehicle(args, cfg, data, video)
        robot.exchange()
        robot.parent.settimeout(.45)
        robot.settle()
        robot.check_timing()
        print('team=%s weight=%.2f map_pose=%r' % (args.team, cfg['own_weight'], robot.pose()))
        if args.launch and getattr(args, 'bench_check', False) is not True:
            check_start(args.team, robot.pose())
        if args.check:
            robot.observe()
            print('Latest image age %.0f ms, %d detections in working range' %
                  (1000*(robot.now()-robot.view.stamp), len(robot.view.pieces)))
            print('Read-only check finished. No velocity publisher.')
            return
        robot.driving = True
        robot.exchange()
        if not robot.idle:
            raise Halt('Not stationary')
        if args.launch and getattr(args, 'bench_check', False) is not True:
            check_start(args.team, robot.pose())
        match = Match(robot, args.team, cfg)
        first_match = match
        # Recover the ROS/serial bridge inside the match instead of ending the run.
        while match.remaining() > 0:
            try:
                print(match.run(args.trips, initial=(match is first_match)))
                break
            except Halt as exc:
                message = str(exc)
                if ('Console input' in message or 'Time limit' in message or
                        'Check start box' in message):
                    raise
                print('Recovering closed-loop session: %s' % message, flush=True)
                deadline = match.deadline
                robot.close()
                time.sleep(.5)
                while True:
                    robot = None
                    try:
                        robot = Vehicle(args, cfg, data, video)
                        robot.exchange()
                        robot.parent.settimeout(.45)
                        robot.settle()
                        robot.driving = True
                        break
                    except (Halt, OSError, ValueError) as reconnect_error:
                        if robot is not None:
                            robot.close()
                            robot = None
                        print('Reconnect retry: %s' % reconnect_error, flush=True)
                        time.sleep(.75)
                        if time.monotonic() >= deadline:
                            raise
                match = Match(robot, args.team, cfg)
                match.deadline = deadline

    finally:
        if robot:
            robot.close()
        if owns_video:
            video.close()


if __name__ == '__main__':
    try:
        main()
    except (Halt, KeyboardInterrupt, OSError, ValueError, subprocess.SubprocessError) as error:
        sys.exit('Stopped: %s' % error)
