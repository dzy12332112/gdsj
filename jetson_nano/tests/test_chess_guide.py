import tempfile
import multiprocessing
import threading
import time
from pathlib import Path
import unittest
from unittest.mock import patch, Mock
import os
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import camera_calibration as guide
    import geometry
    import numpy as np
    import cv2
except ImportError:
    raise unittest.SkipTest('requires OpenCV and NumPy')


class GuideTests(unittest.TestCase):
    def test_popup_reads_newest_frame_and_discards_stale_or_wrong_mode(self):
        from calibration_preview import LatestFrame
        ctx = multiprocessing.get_context('spawn')
        frames = LatestFrame(ctx, (1920, 1080), True)
        self.assertEqual(frames.size, (640, 360))
        raw = np.zeros((360, 640, 3), np.uint8)
        frames.put(time.monotonic(), False, raw)
        raw[:] = 55
        frames.put(time.monotonic(), False, raw)
        shown = frames.take(False)
        self.assertTrue((shown == 55).all())
        raw[:] = 22
        frames.put(time.monotonic(), True, raw)
        self.assertIsNone(frames.take(False))
        self.assertTrue((shown == 55).all())
        frames.put(time.monotonic()-1, True, raw)
        self.assertIsNone(frames.take(True))
        self.assertEqual(LatestFrame(ctx, (1280, 720), False).size, (1280, 720))

    def test_preview_does_not_wait_for_or_accumulate_searches(self):
        start, release = threading.Event(), threading.Event()
        def detect(*args, **kwargs):
            start.set()
            release.wait(2)
        preview = guide.Preview(Mock(), [1920, 1080])
        raw = np.zeros((1080, 1920, 3), np.uint8)
        try:
            with patch('calibration_preview.corners', side_effect=detect) as detector:
                preview.display(raw, False, (640, 360))
                self.assertTrue(start.wait(1))
                image = preview.display(raw, False, (640, 360))
                self.assertTrue(preview._detector.is_alive())
                detector.assert_called_once()
                self.assertEqual(image.shape, (360, 640, 3))
                self.assertTrue(image.any())
                self.assertFalse(preview.display(raw, True, (640, 360)).any())
                self.assertFalse(raw.any())
        finally:
            release.set()
            preview.close()

    def test_thick_guides_leave_raw_frame_unchanged(self):
        preview = guide.Preview(Mock(), [1920, 1080])
        raw = np.zeros((1080, 1920, 3), np.uint8)
        try:
            preview.set_guide((.25, .25, .75, .75), label='MOVE')
            frame = preview.display(raw, False, (640, 360))
            self.assertTrue((frame[179:182, 5, 1] > 150).all())
            self.assertTrue((frame[5, 319:322, 1] > 150).all())
            self.assertTrue((frame[88:93, 165, 2] > 150).all())
            self.assertFalse(frame[180, 15].any())
            self.assertFalse(preview.display(raw, True, (640, 360)).any())
            self.assertFalse(raw.any())
        finally:
            preview.close()

    def test_distant_board_uses_bounded_search_and_native_coordinates(self):
        raw = np.full((1080, 1920, 3), 210, np.uint8)
        for i in range(7):
            for j in range(10):
                if (i+j)%2 == 0:
                    raw[70+i*11:81+i*11, 1030+j*28:1058+j*28] = 10
        expected = [[1029.5+28*j, 69.5+11*i] for i in range(1, 7) for j in range(1, 10)]
        with patch.object(cv2, 'findChessboardCorners', wraps=cv2.findChessboardCorners) as search:
            np.testing.assert_allclose(guide.corners(raw), expected, atol=.6)
            self.assertIsNone(guide.corners(np.zeros_like(raw)))
            self.assertTrue(all(c[0][0].size <= 384*288 for c in search.call_args_list))

    def test_top_edge_board_needs_all_six_inner_rows(self):
        raw = np.full((1080, 1920), 215, np.uint8)
        for i in range(7):
            for j in range(10):
                if (i+j)%2 == 0:
                    raw[i*8:i*8+8, 830+j*23:853+j*23] = 10
        expected = [[829.5+23*j, 7.5+8*i] for i in range(6) for j in range(1, 10)]
        with patch.object(cv2, 'findChessboardCorners', wraps=cv2.findChessboardCorners) as search:
            np.testing.assert_allclose(guide.corners(raw), expected, atol=.6)
            self.assertIsNone(guide.corners(raw[9:]))
            self.assertTrue(all(c[0][0].size <= 384*288 for c in search.call_args_list))

    def test_capture_waits_for_all_png_writes_and_propagates_failure(self):
        stream = Mock(spec=guide.Preview)
        stream.window = Mock()
        frames = [np.full((36, 64, 3), i, np.uint8) for i in range(5)]
        with tempfile.TemporaryDirectory() as tmp, patch.object(guide, 'corners', return_value=np.zeros((54, 2))):
            stream.read.side_effect = [(True, frame) for frame in frames]
            result = guide.capture(stream, (64, 36), Path(tmp), 'mount', 4)
            self.assertEqual(result.shape, (4, 54, 2))
            for i in range(4):
                photo = cv2.imread(str(Path(tmp)/('mount-%d.png' % i)))
                np.testing.assert_array_equal(photo, frames[i+1])
            stream.read.side_effect = [(True, frame) for frame in frames]
            with patch.object(cv2, 'imwrite', return_value=False), self.assertRaises(OSError):
                guide.capture(stream, (64, 36), Path(tmp), 'mount', 4)

    def test_inner_corner_overlay(self):
        for size in ((1280, 720), (640, 480)):
            for i in range(6):
                left, top, right, bottom = guide.pose_box(i, size, .42)
                w, h = right-left, bottom-top
                self.assertAlmostEqual(w*size[0]/(h*size[1]), 8/5)
                self.assertGreater(min(left, 1-right), w/8)
                self.assertGreater(min(top, 1-bottom), h/5)
        stream = Mock()
        raw = np.full((720, 1280, 3), 255, np.uint8)
        for i in range(7):
            for j in range(10):
                if (i+j)%2 == 0:
                    raw[150+i*50:200+i*50, 300+j*50:350+j*50] = 0
        stream.read.return_value = True, raw
        preview = guide.Preview(stream, [1280, 720])
        try:
            np.testing.assert_allclose(preview.guide_shape, guide.pose_outline(0, preview.size))
            image = preview.frame()
            self.assertEqual(image.shape, raw.shape)
            self.assertEqual(len(preview._live_points), 54)
            for color in ((0, 165, 255), (75, 220, 110)):
                self.assertGreater(np.all(image[:330] == color, axis=2).sum(), 200)
        finally:
            preview.close()

    def test_guided_session(self):
        cfg = dict(geometry.settings(), image_size=[1280, 720])
        rng = np.random.RandomState(7)
        k = np.array([[820., 0, 638.], [0, 822., 356.], [0, 0, 1]])
        points = []
        for _ in range(8):
            points.append(cv2.projectPoints(geometry.board_points(0.), rng.uniform(-.6, .6, 3),
                          rng.uniform([-.40, -.11, .51], [.28, .13, .75]), k, None)[0].reshape(-1, 2))
        handheld = [None, points[0]] + points  # One miss and one duplicate.
        floor_samples = []
        s, c = np.sin(.42), np.cos(.42)
        r = np.array([[0., -1, 0], [-s, 0, -c], [c, 0, -s]])
        checks = [10, 20, 30, 50, 60, 70, 80]
        for gap in range(10, 81, 10):
            world = geometry.board_points(cfg['bar_x']+gap/100.)
            floor_samples.extend([cv2.projectPoints(world, cv2.Rodrigues(r)[0],
                          -r.dot([.058, -.013, .203]), k, None)[0].reshape(-1, 2)]*4)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            stream = Mock()
            with patch.multiple(guide, ROOT=root, settings=Mock(return_value=cfg),
                                open_camera=Mock(return_value=stream), read_frame=Mock(),
                                corners=Mock(side_effect=handheld+floor_samples),
                                pose_check=Mock(return_value=(True, ''))), \
                    patch.object(geometry, 'ROOT', root), patch('sys.argv', ['guide', '--manual']), \
                    patch.object(cv2, 'imwrite', return_value=True), patch('builtins.input', return_value=''), \
                    patch('builtins.print'), patch.dict(os.environ, DISPLAY='', SSH_CONNECTION=''):
                guide.main()
                stream.release.assert_called_once()
                data = geometry.load_camera(cfg)
                self.assertEqual([round((t['gap']+cfg['wheel_x']-cfg['bar_x'])*100)
                                  for t in data['checks']], checks)
                self.assertEqual(data['front_gap'], .40)
                self.assertAlmostEqual(data['gap']+cfg['wheel_x'], cfg['bar_x']+.40)
                np.testing.assert_allclose(data['center'], [.058, -.013, .203], atol=.0001)
                np.testing.assert_allclose(guide.verified_range(data, cfg),
                                           [cfg['bar_x']+.10, cfg['bar_x']+.80+.138])
                with self.assertRaises(ValueError):
                    guide.verified_range(data, dict(cfg, bar_x=cfg['bar_x']+.01))
                self.assertTrue(all(t['passed'] for t in data['checks']))
                saved = root/'intrinsics.json'
                for size, number in (([640, 480], 0), (cfg['image_size'], 1)):
                    with self.assertRaises(ValueError):
                        guide.saved_lens(size, number)
                modified = saved.stat().st_mtime_ns
                for argv, choice in ((['guide', '--mount-only'], ''), (['guide'], 'e')):
                    with patch('sys.argv', argv), patch('builtins.input', side_effect=[choice]+['']*(len(checks)+3)), \
                            patch.object(guide, 'corners', side_effect=floor_samples), \
                            patch.object(guide, 'lens', side_effect=AssertionError('lens called')):
                        guide.main()
                    self.assertEqual(saved.stat().st_mtime_ns, modified)
                    self.assertEqual(len(geometry.load_camera(cfg)['checks']), len(checks))
                old = [p.read_bytes() for p in sorted(root.glob('*.json'))]
                with patch.object(guide, 'load_camera', side_effect=ValueError), self.assertRaises(ValueError):
                    guide.install_extrinsics(dict(data, down_deg=17.), cfg, root/'captures')
                self.assertEqual(old, [p.read_bytes() for p in sorted(root.glob('*.json'))])
                with patch('builtins.input', side_effect=['', 'q']), self.assertRaises(KeyboardInterrupt):
                    guide.main()
                self.assertEqual(old, [p.read_bytes() for p in sorted(root.glob('*.json'))])

                # Full default session, including a bad range check and a retry.
                # No terminal input is available while the popup is active.
                sequence = [None]+[p for p in handheld[1:] for _ in range(2)]+floor_samples
                clock = Mock()
                clock.monotonic.side_effect = [i*.5 for i in range(len(sequence))]
                with patch.dict(os.environ, DISPLAY='localhost:10.0'), patch('sys.argv', ['guide']), \
                        patch('calibration_preview.Window') as popup, patch.object(guide, 'time', clock), \
                        patch('builtins.input', side_effect=AssertionError('terminal prompt')), \
                        patch.object(guide, 'corners', side_effect=sequence):
                    popup.return_value.show.return_value = ''
                    popup.return_value.skip_requested.return_value = False
                    guide.main()
                    calls = [c[0] for c in popup.return_value.show.call_args_list if c[1].get('wait', True)]
                    questions = [c for c in calls if c[-1]]
                    self.assertEqual(len(questions), len(checks)+5)
                    self.assertIn('内参拟合完成', questions[1][1])
                    self.assertEqual(questions[1][3][''], '安装内参并继续')
                    self.assertIn('推杆前沿', questions[2][1])
                    self.assertIn('第 1/8 站', questions[2][1])
                    self.assertIn('10 cm', questions[2][1])
                    self.assertIn('20 cm', questions[3][1])
                    for i, cm in enumerate(range(10, 81, 10), 1):
                        self.assertIn('%d cm' % cm, questions[1+i][1])
                    self.assertIn('7/7', questions[-2][1])
                    self.assertEqual(questions[-2][3][''], '确认安装外参')
                    self.assertIn('外参已安装', questions[-1][0])
                    self.assertEqual(geometry.load_camera(cfg)['views'], 8)
                    popup.return_value.close.assert_called_once()

    def test_ui_installs_only_confirmed_stage(self):
        cfg = dict(geometry.settings(), image_size=[1280, 720])
        intr = dict(size=cfg['image_size'], source='local', views=8, intrinsic_rms=.634,
                    K=[[820., 0., 638.], [0., 822., 356.], [0., 0., 1.]], dist=[0.]*5)
        # First choice, lens decision, expected installation, enter floor stage.
        for start, decision, installed, floor in [('i', 's', False, False), ('i', '', True, False),
                                                   ('', 'i', True, False), ('', '', True, True)]:
            with self.subTest(start=start, decision=decision), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                lens_path, mount_path = root/'intrinsics.json', root/'camera.json'
                old = dict(intr, intrinsic_rms=1.2)
                geometry.save(lens_path, old)
                mount_path.write_bytes(b'previous mount')

                def answer(stage, message, detail, actions, diagram, wait):
                    if not actions:
                        return
                    self.assertEqual(mount_path.read_bytes(), b'previous mount')
                    if '准备' in stage:
                        self.assertIn('i', actions)
                        self.assertIn('e', actions)
                        return start
                    if '待确认' in stage and '内参' in stage:
                        self.assertEqual(geometry.load(lens_path), old)
                        self.assertEqual(diagram[:3], ('result', '内参', 'intrinsics.json'))
                        self.assertIn(decision, actions)
                        return decision
                    self.assertEqual(geometry.load(lens_path), dict(intr, camera_index=0))
                    if '外参' in stage:
                        self.assertEqual(diagram[:3], ('result', '外参', 'camera.json'))
                        return 's'
                    self.assertIn('内参已安装', stage)
                    raise KeyboardInterrupt  # Closing the receipt must keep the installation.

                def measure(stream, config, folder, current):
                    self.assertEqual(geometry.load(lens_path), current)
                    self.assertEqual(geometry.load(folder/'old-intrinsics.json'), old)
                    return dict(current, wheel_x=cfg['wheel_x'], gap=.42, center=[0, 0, .2],
                                down_deg=23., mount_rms=.3, checks=[
                                    dict(gap=.62, mean_mm=1., max_mm=2., passed=True)])

                with patch.object(guide, 'ROOT', root), patch.object(geometry, 'ROOT', root), \
                        patch.object(guide, 'settings', return_value=cfg), patch('sys.argv', ['guide']), \
                        patch.dict(os.environ, DISPLAY='localhost:10.0'), patch('builtins.print'), \
                        patch.object(guide, 'open_camera'), patch('calibration_preview.Window') as popup, \
                        patch.object(guide, 'lens', return_value=intr.copy()), \
                        patch.object(guide, 'floor', side_effect=measure) as mount:
                    popup.return_value.show.side_effect = answer
                    guide.main()
                    self.assertEqual(mount.called, floor)
                    self.assertEqual(geometry.load(lens_path), dict(intr, camera_index=0) if installed else old)
                    self.assertEqual(mount_path.read_bytes(), b'previous mount')

    def test_failed_intrinsic_readback_rolls_back_only_intrinsics(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(guide, 'ROOT', Path(tmp)):
            root = Path(tmp)
            stage = root/'stage'
            stage.mkdir()
            lens_path = root/'intrinsics.json'
            (root/'camera.json').write_bytes(b'previous mount')
            for previous in (None, b'previous lens'):
                if previous:
                    lens_path.write_bytes(previous)
                with self.assertRaises(ValueError):
                    guide.install_intrinsics({}, stage, [1280, 720], 0)
                self.assertEqual(lens_path.read_bytes() if lens_path.exists() else None, previous)
                self.assertEqual((root/'camera.json').read_bytes(), b'previous mount')

    def test_auto_waits_for_still_and_distinct_view(self):
        old = np.zeros((54, 2), np.float32)
        series = [None, old, old+100, old+125, old+125, old+125]
        clock = Mock()
        clock.monotonic.side_effect = [0, .2, .3, .8, .9, 1.2]
        with patch.object(guide, 'read_frame', side_effect=range(6)), \
                patch.object(guide, 'corners', side_effect=series), patch.object(guide, 'time', clock), \
                patch.object(sys.stdin, 'isatty', return_value=False):
            frame, points = guide.auto_view(Mock(), [1280, 720], [old], '测试')
        self.assertEqual(frame, 5)
        np.testing.assert_array_equal(points, old+125)

    def test_pose_target_rejects_wrong_position_and_accepts_stable_target(self):
        points = np.asarray([[500+20*j, 250+15*i] for i in range(6) for j in range(9)], float)
        self.assertTrue(guide.pose_check(0, points, [1280, 720])[0])
        self.assertFalse(guide.pose_check(0, points+[300, 0], [1280, 720])[0])
        close = (points-points.mean(axis=0))*1.3+points.mean(axis=0)
        reference = guide.board_metrics(points, [1280, 720])['width']
        self.assertTrue(guide.pose_check(5, close, [1280, 720], reference)[0])

    def test_manual_view_rejects_invalid_position_before_save(self):
        stream = Mock()
        points = np.asarray([[800+20*j, 250+15*i] for i in range(6) for j in range(9)], float)
        with patch.object(guide, 'read_frame', return_value=np.zeros((720, 1280, 3), np.uint8)), \
                patch.object(guide, 'corners', return_value=points), \
                patch.object(guide, 'status') as status:
            self.assertIsNone(guide.manual_view(stream, [1280, 720], [], guide.POSES[0], 0, None))
        self.assertIn('目标框', status.call_args[0][2])

    def test_duplicate_view_marks_overlay_invalid(self):
        stream = Mock()
        points = np.asarray([[500+20*j, 250+15*i] for i in range(6) for j in range(9)], float)
        with patch.object(guide, 'read_frame', return_value=np.zeros((720, 1280, 3), np.uint8)), \
                patch.object(guide, 'corners', return_value=points), patch.object(guide, 'status'):
            self.assertIsNone(guide.manual_view(stream, [1280, 720], [points], guide.POSES[0], 0, None))
        self.assertFalse(stream.set_guide.call_args[0][2])
        self.assertEqual(stream.set_guide.call_args[0][3], 'MOVE')

    def test_duplicate_view_allows_nearby_tilt_or_position(self):
        points = np.asarray([[500+20*j, 250+15*i] for i in range(6) for j in range(9)], float)
        # A 20 px move is beyond the new 18 px duplicate gate at 1280x720.
        self.assertFalse(guide.duplicate(points + [20, 0], [points], [1280, 720]))
        # A real perspective change remains distinct even when the board
        # centre has barely moved.
        tilted = points.copy()
        tilted[-9:, 0] += np.linspace(0, 30, 9)
        self.assertFalse(guide.duplicate(tilted, [points], [1280, 720]))

    def test_auto_skip_advances_hint_without_saving(self):
        stream = Mock(spec=guide.Preview)
        stream.window = Mock()
        stream.window.skip_requested.return_value = True
        with patch.object(guide, 'read_frame'), patch.object(guide, 'corners', return_value=None), \
                patch.object(cv2, 'imwrite') as save:
            self.assertIsNone(guide.auto_view(stream, [1280, 720], [], '移到左上'))
            save.assert_not_called()
        with patch.object(guide, 'auto_view', side_effect=[None, KeyboardInterrupt]) as auto:
            with self.assertRaises(KeyboardInterrupt):
                guide.lens(stream, [1280, 720], Path('.'))
            self.assertEqual([item[0][3] for item in auto.call_args_list], list(guide.POSES[:2]))
            self.assertEqual(stream.diagram, ('hand', 1, guide.POSES[1]))

    def test_skip_mount_and_unseen_checks(self):
        cfg = dict(geometry.settings(), wheel_x=.13, bar_x=.15)
        for skipped, mount in enumerate(guide.MOUNT_CHOICES):
            answers = ['s']*skipped + ['']*(8-skipped)
            def measurement(data, samples, gap, left):
                return dict(gap=gap, left=left, passed=True, mean_mm=1., max_mm=2.)
            with patch.object(guide, 'prompt', side_effect=answers), patch.object(guide, 'capture', return_value=[1]) as capture, \
                    patch.object(guide, 'fit_front_mount', return_value=dict(size=cfg['image_size'], wheel_x=.13,
                        gap=mount/100.+.02, center=[0, 0, .20], down_deg=20, mount_rms=.1, checks=[])) as fit, \
                    patch.object(guide, 'check', side_effect=measurement), patch('builtins.print'):
                data = guide.floor(Mock(), cfg, Path('.'), {'intrinsic_rms': .25})
                self.assertAlmostEqual(fit.call_args[0][3], mount/100.)
                self.assertEqual([t['front_cm'] for t in data['skipped_checks']], list(range(10, mount, 10)))
                self.assertEqual(capture.call_count, 8-skipped)
                self.assertEqual([(round((t['gap']-.02)*100), round(t['left']*100))
                                  for t in data['checks']], [(cm, 0) for cm in range(10, 81, 10)
                                                              if cm != mount])

    def test_farthest_mount_retries_only_skipped_80_cm(self):
        cfg = dict(geometry.settings(), wheel_x=.13, bar_x=.15)
        data = dict(size=cfg['image_size'], wheel_x=.13, gap=.72, checks=[])
        answers = ['s', '', '']
        def measure(data, samples, gap, left):
            return dict(gap=gap, left=left, passed=True, mean_mm=1., max_mm=2.)
        with patch.object(guide, 'prompt', side_effect=answers), patch.object(guide, 'capture') as capture, \
                patch.object(guide, 'check', side_effect=measure), patch('builtins.print'):
            self.assertTrue(guide.check_stations(Mock(), cfg, Path('.'), data, 70))
        self.assertEqual([c[0][3] for c in capture.call_args_list], ['check-80-0'])
        self.assertEqual([t['front_cm'] for t in data['skipped_checks']], list(range(10, 70, 10)))

    def test_skip_cannot_erase_failure_or_bypass_range(self):
        cfg = dict(geometry.settings(), wheel_x=.13, bar_x=.15)
        for answers, results in ((['s', KeyboardInterrupt], []),
                                 (['', KeyboardInterrupt], [False])):
            data = dict(size=cfg['image_size'], wheel_x=.13, gap=.42, checks=[])
            outcomes = [dict(gap=.62, passed=p, mean_mm=1 if p else 10, max_mm=12)
                        for p in results]
            with patch.object(guide, 'prompt', side_effect=answers) as ask, \
                    patch.object(guide, 'capture', return_value=[1]), patch('builtins.print'), \
                    patch.object(guide, 'check', side_effect=outcomes), self.assertRaises(KeyboardInterrupt):
                guide.check_stations(Mock(), cfg, Path('.'), data, 40)
            self.assertGreaterEqual(ask.call_count, 1)
            self.assertEqual(data['checks'], [])

    def test_resume_rechecks_raw_images(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            dest = root/'new'
            dest.mkdir()
            board = np.full((720, 1280, 3), 255, np.uint8)
            for j in range(7):
                for i in range(10):
                    if (i+j) % 2 == 0:
                        board[80+70*j:150+70*j, 100+70*i:170+70*i] = 0
            paths = [root/('%d.png' % i) for i in range(3)]
            for path, image in zip(paths, (board, board.copy(), board[::2])):
                cv2.imwrite(str(path), image)
            points = guide.resume_views(paths, dest, [1280, 720])
            self.assertEqual(len(points), 1)
            self.assertEqual((dest/'lens-00-0.png').read_bytes(), paths[0].read_bytes())
            self.assertEqual(len(list(dest.iterdir())), 1)

    def test_mount_only_requires_intrinsics(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(guide, 'ROOT', Path(tmp)), \
                patch('sys.argv', ['guide', '--mount-only']), patch.object(guide, 'open_camera') as camera:
            for contents in (None, '{}', 'not JSON'):
                if contents is not None:
                    (Path(tmp)/'intrinsics.json').write_text(contents)
                with self.assertRaises(ValueError):
                    guide.main()
            camera.assert_not_called()

    def test_incompatible_lens_explained_before_mount(self):
        cfg = dict(geometry.settings(), image_size=[1920, 1080])
        with tempfile.TemporaryDirectory() as tmp, patch.object(guide, 'ROOT', Path(tmp)), \
                patch.object(guide, 'settings', return_value=cfg), patch('sys.argv', ['guide']), \
                patch.dict(os.environ, DISPLAY='localhost:10.0'), patch('builtins.print'), \
                patch.object(guide, 'open_camera'), patch('calibration_preview.Window') as popup:
            path = Path(tmp)/'intrinsics.json'
            geometry.save(path, dict(size=[1280, 720], views=8, camera_index=0, intrinsic_rms=.63,
                                     K=[[820, 0, 638], [0, 822, 356], [0, 0, 1]], dist=[0.]*5))
            old = path.read_bytes()
            popup.return_value.show.side_effect = KeyboardInterrupt
            with self.assertRaises(KeyboardInterrupt):
                guide.main()
            _, hint, _, actions = popup.return_value.show.call_args[0]
            self.assertIn('1280×720', hint)
            self.assertIn('1920×1080', hint)
            self.assertIn('i', actions)
            self.assertNotIn('e', actions)
            self.assertEqual(path.read_bytes(), old)

    def test_popup_before_first_input(self):
        with patch.dict(os.environ, DISPLAY='localhost:10.0'), patch('sys.argv', ['guide']), \
                patch.object(guide, 'open_camera') as camera, patch('calibration_preview.Window') as popup:
            popup.return_value.show.side_effect = KeyboardInterrupt
            with patch('builtins.input', side_effect=AssertionError), self.assertRaises(KeyboardInterrupt):
                guide.main()
            popup.return_value.wait_visible.assert_called_once()
            self.assertIn('', popup.return_value.show.call_args[0][-1])
            popup.return_value.close.assert_called_once()
            camera.return_value.release.assert_called_once()

    @unittest.skipUnless(sys.platform == 'win32' or os.environ.get('DISPLAY'), 'requires a desktop')
    def test_panel_keyboard_and_buttons(self):
        import tkinter as tk
        from calibration_preview import CalibrationPanel
        root = tk.Tk()
        self.addCleanup(root.destroy)
        answers, cancelled = [], []
        panel = CalibrationPanel(root, answers.append, lambda: cancelled.append(True))
        panel.view_width, panel.view_height = 960, 580
        panel.draw(np.zeros((360, 640, 3), np.uint8), (1920, 1080))
        panel.show(1, '准备', '手持棋盘', '四边完整入镜',
                   {'': '全程自动', 'c': '续拍 8 张', 'i': '只标内参', 'e': '只标外参'})
        root.update()
        root.focus_force()
        root.update()
        self.assertEqual(panel.display_size, (960, 540))
        self.assertEqual(panel.view.image.width(), 960)
        image = panel.view.image
        panel.x11 = False  # Check the Tk fallback even when XRender is available.
        panel.draw(np.full((360, 640, 3), 80, np.uint8), limit=384)
        self.assertIs(panel.view.image, image)
        self.assertEqual(panel.view.image.width(), 960)
        self.assertEqual(panel.view.image.height(), 540)
        self.assertEqual(panel.view.image.get(120, 60), (80, 80, 80))
        panel.x11 = Mock()
        panel.draw(np.zeros((360, 640, 3), np.uint8), limit=384)
        transfer, viewport = panel.x11.draw.call_args[0]
        self.assertEqual(transfer.shape[:2], (216, 384))
        self.assertEqual(viewport, (960, 540))
        panel.toggle.invoke()
        self.assertTrue(panel.original.is_set())
        panel.toggle.invoke()
        self.assertFalse(panel.original.is_set())
        self.assertGreater(panel.buttons[-1].winfo_width(), 80)
        root.event_generate('<Return>')
        root.event_generate('<Return>')
        self.assertEqual(answers, [(1, '')])
        panel.show(2, '自动', '等待', '', {'s': '跳过'}, ('hand', 6, '左边靠近镜头'))
        root.event_generate('<Return>')
        self.assertEqual(len(answers), 1)
        self.assertGreater(len(panel.sketch.find_all()), 35)
        root.event_generate('<KeyPress-s>')
        self.assertEqual(answers[-1], (2, 's'))
        panel.last_submit = -1
        panel.show(3, '外参', '摆板', '保持静止', {'': '拍摄 10 cm'}, ('floor', 10, 0))
        labels = [panel.sketch.itemcget(item, 'text') for item in panel.sketch.find_all()
                  if panel.sketch.type(item) == 'text']
        self.assertIn('10 cm', labels)
        panel.buttons[0].invoke()
        self.assertEqual(answers[-1], (3, ''))
        panel.show(4, '复测', '摆板', '', {'': '拍摄', 'm': '重做外参'})
        panel.last_submit = -1
        root.event_generate('<KeyPress-m>')
        self.assertEqual(answers[-1], (4, 'm'))
        panel.show(5, '内参', '待确认', '', {'': '确认安装内参', 's': '暂不安装'},
                   ('result', '内参', 'intrinsics.json', (('有效视角', '8 张'), ('重投影 RMS', '0.634 px'))))
        self.assertEqual(len(panel.buttons), 2)
        labels = [panel.sketch.itemcget(item, 'text') for item in panel.sketch.find_all()
                  if panel.sketch.type(item) == 'text']
        self.assertIn('0.634 px', labels)
        self.assertTrue(any('intrinsics.json' in label for label in labels))
        panel.buttons[1].invoke()
        self.assertEqual(answers[-1], (5, 's'))
        root.event_generate('<Escape>')
        self.assertEqual(cancelled, [True])

    def test_failed_popup_falls_back_to_browser(self):
        with patch.dict(os.environ, DISPLAY='localhost:10.0', SSH_CONNECTION=''), \
                patch('calibration_preview.Window') as popup:
            popup.return_value.wait_visible.return_value = False
            preview = guide.Preview(Mock(), [1280, 720], auto_window=True)
            try:
                self.assertIsNone(preview.window)
                self.assertTrue(preview.url.startswith('http://127.0.0.1:'))
                popup.return_value.close.assert_called_once()
            finally:
                preview.close()

    def test_preview(self):
        from urllib.request import build_opener, ProxyHandler
        from urllib.error import HTTPError
        from urllib.parse import unquote
        stream = Mock()
        raw = np.zeros((1080, 1920, 3), dtype=np.uint8)
        edges = [(0, 0), (0, -1), (-1, 0), (-1, -1)]
        for (i, j), value in zip(edges, (40, 90, 150, 220)):
            raw[slice(-32, None) if i else slice(32), slice(-32, None) if j else slice(32)] = value
        source = raw.copy()
        stream.read.return_value = (True, raw)
        client = build_opener(ProxyHandler({}))
        with patch.dict(os.environ, SSH_CONNECTION='127.0.0.1 3000 127.0.0.1 22'):
            preview = guide.Preview(stream, [1920, 1080])
        try:
            with patch('builtins.input', return_value=''):
                guide.prompt('左上角', stream=preview)
            with client.open(preview.url, timeout=3) as response:
                self.assertIn('实时预览', response.read().decode())
            for path in ('frame.jpg', 'raw.jpg', 'raw.png'):
                with client.open(preview.url+path, timeout=3) as response:
                    self.assertEqual(unquote(response.headers['X-Hint']), '左上角')
                    frame = cv2.imdecode(np.frombuffer(response.read(), np.uint8), 1)
                    self.assertEqual(frame.shape, source.shape)
                    for edge in edges:
                        np.testing.assert_allclose(frame[edge], source[edge], atol=2)
                    if path == 'raw.png':
                        np.testing.assert_array_equal(frame, source)
                    self.assertEqual(frame[100:-100].any(), path == 'frame.jpg')
            np.testing.assert_array_equal(raw, source)
            with self.assertRaises(HTTPError) as error:
                client.open(preview.url+'../settings.json')
            self.assertEqual(error.exception.code, 404)
            preview.allowed.clear()
            with self.assertRaises(HTTPError) as error:
                client.open(preview.url+'raw.png')
            self.assertEqual(error.exception.code, 403)
        finally:
            preview.close()
        self.assertFalse(preview.thread.is_alive())
