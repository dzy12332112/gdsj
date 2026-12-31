"""Deployment regressions without a camera, ROS master or CUDA device."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

import build_engine
from doctor import verify_boxes
from geometry import ROOT, settings
from package_jetson import content, manifest
from play import Vehicle
from servo import Halt, View
from vision import Engine


class DeploymentTests(unittest.TestCase):
    def test_startup_identifies_missing_confirmation_or_terminal(self):
        import io
        from play import main
        for top, race, tty, expected in (
                (False, True, True, 'settings.json: measured.'),
                (True, False, True, 'settings.json: race.measured.'),
                (False, False, True, 'settings.json: measured, race.measured.'),
                (True, True, False, 'interactive terminal')):
            raw = json.loads((ROOT/'settings.json').read_text(encoding='utf8'))
            raw['measured'], raw['race']['measured'] = top, race
            err = io.StringIO()
            with patch('sys.argv', ['play.py', 'white', '--execute', '--launch', '--race']), \
                    patch('geometry.load', return_value=raw), patch('play.load', return_value=raw), \
                    patch('sys.stdin') as term, patch('sys.stderr', err), patch('sys.stdout'), \
                    patch('play.launch_match') as launch:
                term.isatty.return_value = tty
                with self.assertRaises(SystemExit) as exc:
                    main()
                self.assertEqual(exc.exception.code, 2)
                self.assertIn(expected, err.getvalue())
                launch.assert_not_called()

    def test_one_terminal_start(self):
        from play import run_vehicle, check_start
        from strategy import start_pose
        import math
        for team in ('red', 'white'):
            pose = start_pose(team)
            args = Mock(team=team, launch=True, check=False, trips=None)
            with patch('play.Inference'), patch('play.Vehicle') as vehicle, patch('play.Match') as game, \
                    patch('builtins.input', side_effect=AssertionError('Unexpected prompt')):
                car = vehicle.return_value
                car.pose.return_value = pose
                car.idle = True
                game.return_value.remaining.return_value = 120.
                run_vehicle(args, settings(True), {})
                car.check_timing.assert_called_once_with()
                game.return_value.run.assert_called_once_with(None, initial=True)
                car.close.assert_called_once_with()
                game.reset_mock()
                car.pose.return_value = pose[:2]+(pose[2]+math.pi,)
                with self.assertRaises(Halt):
                    run_vehicle(args, settings(True), {})
                game.assert_not_called()
        check_start('white', (2.85, 1.85, -math.pi))
        with self.assertRaises(Halt):
            check_start('red', (2.85, 1.85, 0.))

    def test_launch_cleanup_on_seed_failure(self):
        import os
        from play import launch_match
        import subprocess
        with patch.dict(os.environ), patch('play.Inference') as camera, \
                patch('play.os.killpg', create=True, side_effect=OSError), \
                patch('play.subprocess.Popen') as popen, \
                patch('play.socket.create_connection'), patch('play.subprocess.run') as seed, \
                patch('play.run_vehicle') as run:
            launch = popen.return_value
            launch.poll.return_value = None
            seed.side_effect = subprocess.TimeoutExpired('seed', 60)
            with self.assertRaises(subprocess.TimeoutExpired):
                launch_match(Mock(team='red', execute=False), settings(True), {})
            run.assert_not_called()
            seed.assert_called_once()
            self.assertIn('--seed', seed.call_args[0][0])
            camera.return_value.close.assert_called_once_with()
            launch.send_signal.assert_called_once()
            launch.wait.assert_called_once()

    def test_interrupt_does_not_reconnect(self):
        from play import run_vehicle, interrupt
        with patch('play.Vehicle') as vehicle, patch('play.Match') as game:
            vehicle.return_value.idle = True
            game.return_value.remaining.return_value = 120.
            game.return_value.run.side_effect = lambda *a, **kw: interrupt(2, None)
            with self.assertRaises(KeyboardInterrupt):
                run_vehicle(Mock(team='red', launch=False, check=False), settings(True), {}, Mock())
            vehicle.assert_called_once()
            vehicle.return_value.close.assert_called_once_with()

    def test_seed_once_and_wait_for_full_ready(self):
        from ros_bridge import initialize_pitch
        from types import SimpleNamespace
        import math
        ros = Mock()
        pub = ros.Publisher.return_value
        pub.get_num_connections.side_effect = [1, 2]
        ros.is_shutdown.return_value = False
        wait = 'amcl | set 2D Pose Estimate |'
        ready = 'amcl | READY | std=0.02,0.02,0.03'
        ros.wait_for_message.side_effect = [SimpleNamespace(data=v) for v in
            (wait, wait, 'amcl | check laser/map alignment', ready+' | limited start', ready)]
        geom = Mock()
        pose = geom.PoseWithCovarianceStamped.return_value.pose
        pose.covariance = [0.]*36
        with patch.dict(sys.modules, {'rospy': ros, 'geometry_msgs.msg': geom, 'std_msgs.msg': Mock()}):
            initialize_pitch(2.85, 1.85, math.pi)
        pub.publish.assert_called_once()
        ros.Publisher.assert_called_once_with('/initialpose', geom.PoseWithCovarianceStamped, queue_size=1)
        self.assertEqual(ros.wait_for_message.call_count, 5)
        self.assertEqual(pose.pose.position.x, 2.85)
        self.assertEqual(pose.pose.orientation.z, 1.)

    def test_active_localization_interrupt_requests_stop(self):
        from ros_bridge import initialize_pitch
        from types import SimpleNamespace
        ros, geom = Mock(), Mock()
        pos, vel = Mock(), Mock()
        ros.Publisher.side_effect = [pos, vel]
        pos.get_num_connections.return_value = 2
        ros.is_shutdown.return_value = False
        ros.wait_for_message.side_effect = [SimpleNamespace(data=s) for s in
            ('amcl | set 2D Pose Estimate |', 'amcl | check laser/map alignment')]
        geom.PoseWithCovarianceStamped.return_value.pose.covariance = [0.]*36
        geom.Twist.side_effect = lambda: SimpleNamespace(linear=SimpleNamespace(x=0.))
        with patch.dict(sys.modules, {'rospy': ros, 'geometry_msgs.msg': geom, 'std_msgs.msg': Mock()}), \
                patch('ros_bridge.time.sleep', side_effect=KeyboardInterrupt):
            with self.assertRaises(KeyboardInterrupt):
                initialize_pitch(.15, .15, 0., active=True)
        self.assertEqual([call[0][0].linear.x for call in vel.publish.call_args_list], [.30, 0.])

    def test_clean_export(self):
        names = list(manifest())
        self.assertEqual(len(names), len(set(names)))
        for name in ['chess/chess.onnx', 'chess/reference.jpg', 'chess/jetson.sh',
                     'chess/calibrate.sh', 'chess/camera_calibration.py',
                     'chess/calibration_preview.py', 'chess/calibration_diagram.py',
                     'chess/pitch.pgm', 'src/omni_chassis/launch/robot.launch',
                     'src/omni_navigation/scripts/navigation.py', 'run.sh']:
            self.assertIn(name, names)
        self.assertFalse(any('/maps/' in n or '/tmp/' in n or n.endswith(
            ('.engine', 'intrinsics.json', 'camera.json', '.pyc')) for n in names))
        self.assertNotIn(b'\r', content('chess/jetson.sh'))
        export = json.loads(content('chess/settings.json').decode('utf8'))
        self.assertIs(export['measured'], False)
        self.assertIs(export['race']['measured'], False)
        self.assertEqual(cv2.imread(str(ROOT/'reference.jpg')).shape, (640, 640, 3))

    def test_reject_wrong_colour_or_location(self):
        with self.assertRaisesRegex(ValueError, '7 red'):
            verify_boxes([('white', np.zeros(4), .9)]*10)
        with self.assertRaisesRegex(ValueError, 'centre'):
            verify_boxes([('white', np.zeros(4), .9)]*3+[('red', np.zeros(4), .9)]*7)

    def test_engine_binding_and_memory_directions(self):
        cuda, trt = Mock(), Mock()
        cuda.alloc.side_effect = [40000000000, 60000000000]
        engine = trt.Runtime.return_value.deserialize_cuda_engine.return_value
        engine.num_bindings = 2
        engine.binding_is_input.side_effect = lambda i: i == 0
        engine.get_binding_shape.side_effect = [(1, 3, 640, 640), (1, 6, 8400)]
        engine.get_binding_dtype.return_value = trt.float32
        with patch.dict(sys.modules, {'tensorrt': trt}), patch('vision.Cuda', return_value=cuda):
            model = Engine(Mock())
        blob = np.zeros((1, 3, 640, 640), np.float32)
        with self.assertRaises(ValueError):
            model(blob[:, :, ::-1])
        out = model(blob)
        self.assertEqual(out.shape, (1, 6, 8400))
        cuda.copy.assert_any_call(40000000000, blob.ctypes.data, blob.nbytes, 1)
        cuda.copy.assert_any_call(out.ctypes.data, 60000000000, out.nbytes, 2)
        model.ctx.execute_v2.assert_called_once_with([40000000000, 60000000000])
        model.ctx.execute_v2.return_value = False
        with self.assertRaises(RuntimeError):
            model(blob)

    def test_bad_engine_preserves_installed_file(self):
        def fake_build(cmd):
            if '--output' in cmd:
                Path(cmd[cmd.index('--output')+1]).write_bytes(b'candidate')
            else:
                raise RuntimeError('Test image failed')
        with tempfile.TemporaryDirectory() as folder, patch.object(build_engine, 'ROOT', Path(folder)):
            current = Path(folder)/'chess.engine'
            current.write_bytes(b'known good')
            with patch('build_engine.subprocess.check_call', side_effect=fake_build):
                with self.assertRaisesRegex(RuntimeError, 'Test image failed'):
                    build_engine.install()
            self.assertEqual(current.read_bytes(), b'known good')
            self.assertEqual(list(Path(folder).iterdir()), [current])

    def test_live_latency_preflight(self):
        car = Vehicle.__new__(Vehicle)
        car.idle, car.cfg = True, settings()
        clock = [10.]
        car.now = lambda: clock[0]

        def tick():
            clock[0] += .04
            car.view = View(round(clock[0]*5)/5-.15, (0., 0., 0.), [], [])
        car.exchange = tick
        with patch('play.time.sleep'):
            car.check_timing()
            car.view = View(clock[0]+.02, (0., 0., 0.), [], [])
            car.exchange = lambda: clock.__setitem__(0, clock[0]+.04)
            with self.assertRaisesRegex(Halt, 'delay'):
                car.check_timing()
            car.idle = False
            with self.assertRaisesRegex(Halt, 'moved'):
                car.check_timing()


if __name__ == '__main__':
    unittest.main()
