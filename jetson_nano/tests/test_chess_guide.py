import tempfile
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
            image = preview.frame(640)
            self.assertEqual(len(preview._live_points), 54)
            for color in ((0, 165, 255), (75, 220, 110)):
                self.assertGreater(np.all(image[:330] == color, axis=2).sum(), 200)
        finally:
            preview.close()

    def test_guided_session(self):
        cfg = geometry.settings()
        rng = np.random.RandomState(7)
        k = np.array([[820., 0, 638.], [0, 822., 356.], [0, 0, 1]])
        points = []
        for _ in range(12):
            points.append(cv2.projectPoints(geometry.board_points(0.), rng.uniform(-.6, .6, 3),
                          rng.uniform([-.40, -.11, .51], [.28, .13, .75]), k, None)[0].reshape(-1, 2))
        points.insert(1, points[0])
        points.insert(0, None)
        s, c = np.sin(.42), np.cos(.42)
        r = np.array([[0., -1, 0], [-s, 0, -c], [c, 0, -s]])
        for gap, left in [(40, 0), (50, 0)]+list(guide.CHECKS):
            world = geometry.board_points(cfg['bar_x']+gap/100., left/100.)
            points.extend([cv2.projectPoints(world, cv2.Rodrigues(r)[0],
                          -r.dot([.058, -.013, .203]), k, None)[0].reshape(-1, 2)]*8)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            stream = Mock()
            with patch.object(guide, 'ROOT', root), patch.object(geometry, 'ROOT', root), \
                    patch.object(guide, 'settings', return_value=cfg), patch('sys.argv', ['guide', '--manual']), \
                    patch.object(guide, 'open_camera', return_value=stream), \
                    patch.object(guide, 'read_frame'), patch.object(cv2, 'imwrite', return_value=True), \
                    patch.object(guide, 'corners', side_effect=points), patch('builtins.input', return_value=''), \
                    patch.object(guide, 'pose_check', return_value=(True, '')), \
                    patch('builtins.print'), patch.dict(os.environ, DISPLAY='', SSH_CONNECTION=''):
                guide.main()
                stream.release.assert_called_once()
                data = geometry.load_camera(cfg)
                self.assertEqual(len(data['checks']), 5)
                self.assertEqual(data['front_gap'], .40)
                self.assertAlmostEqual(data['gap']+cfg['wheel_x'], cfg['bar_x']+.40)
                np.testing.assert_allclose(data['center'], [.058, -.013, .203], atol=.0001)
                np.testing.assert_allclose(guide.verified_range(data, cfg),
                                           [cfg['bar_x']+.20, cfg['bar_x']+.938])
                with self.assertRaises(ValueError):
                    guide.verified_range(data, dict(cfg, bar_x=cfg['bar_x']+.01))
                self.assertTrue(all(t['passed'] for t in data['checks']))
                saved = root/'intrinsics.json'
                for size, number in (([640, 480], 0), (cfg['image_size'], 1)):
                    with self.assertRaises(ValueError):
                        guide.saved_lens(size, number)
                modified = saved.stat().st_mtime_ns
                for argv, choice in ((['guide', '--mount-only'], ''), (['guide'], 'e')):
                    with patch('sys.argv', argv), patch('builtins.input', side_effect=[choice]+['']*7), \
                            patch.object(guide, 'corners', side_effect=points[-56:]), \
                            patch.object(guide, 'lens', side_effect=AssertionError('lens called')):
                        guide.main()
                    self.assertEqual(saved.stat().st_mtime_ns, modified)
                    self.assertEqual(len(geometry.load_camera(cfg)['checks']), 5)
                old = [p.read_bytes() for p in sorted(root.glob('*.json'))]
                with patch.object(guide, 'load_camera', side_effect=ValueError), self.assertRaises(ValueError):
                    guide.install({}, {}, cfg, root/'captures')
                self.assertEqual(old, [p.read_bytes() for p in sorted(root.glob('*.json'))])
                with patch('builtins.input', side_effect=['', 'q']), self.assertRaises(KeyboardInterrupt):
                    guide.main()
                self.assertEqual(old, [p.read_bytes() for p in sorted(root.glob('*.json'))])

                # Full default session, including a bad range check and a retry.
                # No terminal input is available while the popup is active.
                sequence = [None]+[p for p in points[1:14] for _ in range(2)]+points[14:]
                clock = Mock()
                clock.monotonic.side_effect = [i*.5 for i in range(len(sequence))]
                with patch.dict(os.environ, DISPLAY='localhost:10.0'), patch('sys.argv', ['guide']), \
                        patch('calibration_preview.Window') as popup, patch.object(guide, 'time', clock), \
                        patch('builtins.input', side_effect=AssertionError('terminal prompt')), \
                        patch.object(guide, 'corners', side_effect=sequence), \
                        patch.object(guide, 'pose_check', return_value=(True, '')):
                    popup.return_value.show.return_value = ''
                    popup.return_value.skip_requested.return_value = False
                    guide.main()
                    calls = [c[0] for c in popup.return_value.show.call_args_list if c[1].get('wait', True)]
                    questions = [c for c in calls if c[-1]]
                    self.assertEqual(len(questions), 9)  # start, mount, 5 checks, retry, finish
                    self.assertIn('推杆前沿', questions[1][1])
                    self.assertIn('40 cm', questions[1][1])
                    self.assertIn('20 cm', questions[2][1])
                    self.assertTrue(any('超差' in c[0] for c in questions))
                    self.assertIn('标定完成', questions[-1][0])
                    self.assertEqual(geometry.load_camera(cfg)['views'], 12)
                    popup.return_value.close.assert_called_once()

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
        for mount, answers, stations, expected_skips in (
                (50, ['s', '', '', '', '', 's', 's'], [(20, 0), (60, 0), (80, 0)], 2),
                (40, ['', 's', '', '', '', '', '', ''],
                 [(60, 0), (80, 0), (60, 8), (60, -8), (23, 0)], 1),
                (40, ['', '', 's', 's', 's', 's', '', ''], [(20, 0), (70, 0)], 4)):
            def measurement(data, samples, gap, left):
                return dict(gap=gap, left=left, passed=True, mean_mm=1., max_mm=2.)
            with patch.object(guide, 'prompt', side_effect=answers), patch.object(guide, 'capture', return_value=[1]) as capture, \
                    patch.object(guide, 'fit_front_mount', return_value=dict(size=cfg['image_size'], wheel_x=.13,
                        gap=mount/100.+.02, center=[0, 0, .20], down_deg=20, mount_rms=.1, checks=[])) as fit, \
                    patch.object(guide, 'check', side_effect=measurement), patch('builtins.print'):
                data = guide.floor(Mock(), cfg, Path('.'), {'intrinsic_rms': .25})
                self.assertAlmostEqual(fit.call_args[0][3], mount/100.)
                self.assertEqual(len(data['skipped_checks']), expected_skips)
                self.assertEqual(capture.call_count, 1+len(stations))
                self.assertEqual([(round((t['gap']-.02)*100), round(t['left']*100))
                                  for t in data['checks']], stations)

    def test_skip_cannot_erase_failure_or_bypass_range(self):
        cfg = dict(geometry.settings(), wheel_x=.13, bar_x=.15)
        for answers, results in (
                (['s']*5+[KeyboardInterrupt], []),
                (['', '', '', 's', 's', 's', KeyboardInterrupt], [True, True, False])):
            data = dict(size=cfg['image_size'], wheel_x=.13, gap=.42, checks=[])
            outcomes = [dict(gap=x, passed=p, mean_mm=1 if p else 10, max_mm=12)
                        for x, p in zip([.22, .62, .82], results)]
            with patch.object(guide, 'prompt', side_effect=answers) as ask, \
                    patch.object(guide, 'capture', return_value=[1]), patch('builtins.print'), \
                    patch.object(guide, 'check', side_effect=outcomes), self.assertRaises(KeyboardInterrupt):
                guide.check_stations(Mock(), cfg, Path('.'), data, 40)
            self.assertIn('补测', ask.call_args[0][0])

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
        panel.draw(np.zeros((360, 640, 3), np.uint8))
        panel.show(1, '准备', '手持棋盘', '四边完整入镜',
                   {'': '开始自动采集', 'c': '续拍 12 张', 'e': '只标外参'})
        root.update()
        root.focus_force()
        root.update()
        self.assertEqual(panel.view.image.width(), 640)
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
        panel.show(3, '外参', '摆板', '保持静止', {'': '拍摄 40 cm'}, ('floor', 40, 0))
        labels = [panel.sketch.itemcget(item, 'text') for item in panel.sketch.find_all()
                  if panel.sketch.type(item) == 'text']
        self.assertIn('40 cm', labels)
        panel.buttons[0].invoke()
        self.assertEqual(answers[-1], (3, ''))
        panel.show(4, '复测', '摆板', '', {'': '拍摄', 'm': '重做外参'})
        panel.last_submit = -1
        root.event_generate('<KeyPress-m>')
        self.assertEqual(answers[-1], (4, 'm'))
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
        raw = np.zeros((720, 1280, 3), dtype=np.uint8)
        stream.read.return_value = (True, raw)
        client = build_opener(ProxyHandler({}))
        with patch.dict(os.environ, SSH_CONNECTION='127.0.0.1 3000 127.0.0.1 22'):
            preview = guide.Preview(stream, [1280, 720])
        try:
            with patch('builtins.input', return_value=''):
                guide.prompt('左上角', stream=preview)
            with client.open(preview.url, timeout=3) as response:
                self.assertIn('实时预览', response.read().decode())
            for i in range(2):
                with client.open(preview.url+'frame.jpg', timeout=3) as response:
                    self.assertEqual(unquote(response.headers['X-Hint']), '左上角')
                    frame = cv2.imdecode(np.frombuffer(response.read(), np.uint8), 1)
                    self.assertEqual(frame.shape, (540, 960, 3))
                    self.assertTrue(frame.any())
            self.assertFalse(raw.any())
            with self.assertRaises(HTTPError) as error:
                client.open(preview.url+'../settings.json')
            self.assertEqual(error.exception.code, 404)
            preview.allowed.clear()
            with self.assertRaises(HTTPError) as error:
                client.open(preview.url)
            self.assertEqual(error.exception.code, 403)
        finally:
            preview.close()
        self.assertFalse(preview.thread.is_alive())
