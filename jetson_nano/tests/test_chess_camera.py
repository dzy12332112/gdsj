import math
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('camera tests require Python 3 OpenCV and NumPy')

from geometry import Camera, settings, intrinsics, board_points, corners, fit_mount
from calibrate import check, verified_range
from vision import measure_single, locate, detect

SIZE = [1280, 720]


def synthetic(down=24., dist=(0.,)*5):
    theta = math.radians(down)
    s, c = math.sin(theta), math.cos(theta)
    rotation = np.array([[0., -1, 0], [-s, 0, -c], [c, 0, -s]])
    origin = np.array([.058, -.013, .203])
    return dict(size=SIZE, K=[[820., 0, 638.], [0, 822., 356.], [0, 0, 1]],
                dist=dist, tvec=-rotation.dot(origin), rvec=cv2.Rodrigues(rotation)[0])


def render(cam, gap, left=0., page=None):
    if page is None:
        page = np.full((2100, 2970), 255, np.uint8)
        for i in range(10):
            for j in range(7):
                if (i+j) % 2 == 0:
                    x, y = 335+230*i, 245+230*j
                    page[y:y+230, x:x+230] = 0
    src = np.float32([[0, 0], [2970, 0], [2970, 2100], [0, 2100]])
    dst = cam.project([[.13+gap+.1855-y/10000, left+.1485-x/10000, 0] for x, y in src])
    matrix = cv2.getPerspectiveTransform(src, np.float32(dst))
    return cv2.warpPerspective(page, matrix, tuple(SIZE), borderValue=152)


class CameraTests(unittest.TestCase):
    def test_front_mount_uses_actual_pusher_offset(self):
        from calibrate import axle_gap, fit_front_mount
        cfg = dict(settings(), wheel_x=.10, bar_x=.165)
        self.assertAlmostEqual(axle_gap(cfg, .40), .465)
        truth = Camera(synthetic())
        uv = truth.project(board_points(.565))
        data = fit_front_mount(synthetic(), np.asarray([uv]), cfg, .40)
        np.testing.assert_allclose(data['center'], truth.center, atol=1e-5)
        for cm in (20, 30, 50, 60, 70, 80):
            measured = truth.project(board_points(.165+cm/100.))
            result = check(data, [measured], axle_gap(cfg, cm/100.), 0.)
            self.assertTrue(result['passed'])

    def test_zero_distortion_still_needs_correct_focal_length(self):
        truth = Camera(synthetic())
        def observed(gap):
            return np.asarray([truth.project(board_points(.13+gap))])
        wrong = synthetic()
        wrong['K'][0][0] *= 1.05
        wrong['K'][1][1] *= 1.05
        # A plausible near pose can still have unacceptable range error.
        mount = fit_mount(wrong, observed(.20), .13, .20)
        self.assertLess(mount['mount_rms'], 1.)
        self.assertFalse(check(mount, observed(.80), .80, 0.)['passed'])
        correct = fit_mount(synthetic(), observed(.20), .13, .20)
        self.assertTrue(check(correct, observed(.80), .80, 0.)['passed'])

    def test_render_and_validation(self):
        cfg = dict(settings(), image_size=SIZE)
        for angle in (18, 24, 30):
            original = synthetic(angle)
            truth = Camera(original)
            p = corners(render(truth, .20))
            self.assertIsNotNone(p)
            data = fit_mount(original, np.array([p]), .13, .20)
            self.assertLess(np.linalg.norm(data['center']-truth.center), .004)
            with self.assertRaises(ValueError):
                verified_range(data, cfg)
            for gap in (.4, .6, .8):
                q = corners(render(truth, gap, .08))
                self.assertIsNotNone(q)
                result = check(data, [q], gap, .08)
                print('tilt %d, gap %.2f, mean/max %.2f/%.2f mm' %
                      (angle, gap, result['mean_mm'], result['max_mm']))
                self.assertTrue(result['passed'])
                data['checks'].append(result)
            verified_range(data, cfg)
            bad = check(data, [q], .9, 0)
            self.assertFalse(bad['passed'])
            data['checks'].append(bad)
            with self.assertRaises(ValueError):
                verified_range(data, cfg)

    def test_intrinsic(self):
        data = synthetic()
        rng = np.random.RandomState(7)
        pts = []
        for _ in range(25):
            p = cv2.projectPoints(board_points(0.), rng.uniform(-.6, .6, 3),
                                  rng.uniform([-.34, -.11, .51], [.20, .13, .75]),
                                  np.array(data['K']), None)[0].reshape(-1, 2)
            pts.append(p)
        recovered = intrinsics(pts, SIZE)
        np.testing.assert_allclose(recovered['K'], data['K'], atol=.01)
        with self.assertRaises(ValueError):
            intrinsics([pts[0]]*25, SIZE)

    def test_distorted_cylinder(self):
        cfg = settings()
        cam = Camera(synthetic(22, [-.22, .03, .001, -.002, 0]))
        for x in (.34, .5, .8, 1.1):
            for y in (-.1, .0, .1):
                uv = cam.project([(x+.0335*math.cos(a), y+.0335*math.sin(a), z)
                                  for a in np.arange(0, math.pi*2, .01) for z in (0, .017)])
                xy = cam.box_xy([uv.min(axis=0), uv.max(axis=0)], cfg)
                np.testing.assert_allclose(xy, [x, y], atol=.001)
        self.assertIsNone(cam.box_xy([0, 250, 110, 300], cfg))
        with self.assertRaises(ValueError):
            cam.plane([(640, -100)])

    def test_usb_camera_mode(self):
        from calibrate import open_camera, read_frame
        size = settings()['image_size']
        self.assertEqual(size, [1920, 1080])
        with patch('calibrate.cv2.VideoCapture') as capture, patch('camera_recording.threading.Thread.start'):
            wrapped = open_camera(0, size)
            stream = wrapped.camera
            self.assertIs(stream, capture.return_value)
            capture.assert_called_once_with(0,cv2.CAP_V4L2)
            stream.set.assert_any_call(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
            stream.set.assert_any_call(cv2.CAP_PROP_FRAME_WIDTH, 1920)
            stream.set.assert_any_call(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
            stream.read.return_value = (True, np.zeros((720, 1280, 3), np.uint8))
            with self.assertRaisesRegex(ValueError, '1280x720.*1920x1080'):
                read_frame(wrapped, size)

    def test_display_gets_entire_camera_frame(self):
        import camera_video
        import queue
        frames = queue.Queue(1)
        raw = np.zeros((1080, 1920, 3), np.uint8)
        raw[0, 0], raw[-1, -1] = 88, 212
        camera_video.publish(frames, 1, raw, None)
        camera_video.publish(frames, 2, raw, [])
        seq, frame, boxes, _ = frames.get_nowait()
        self.assertEqual(seq, 1)
        self.assertIsNone(boxes)
        np.testing.assert_array_equal(frame, raw)

    def test_display_publisher_keeps_latest_without_waiting(self):
        import camera_video
        started, release, done = threading.Event(), threading.Event(), threading.Event()
        calls = []

        def slow_publish(*item):
            calls.append(item)
            started.set()
            if item[1] == 3:
                done.set()
            release.wait(1.)

        with patch.object(camera_video, 'publish', side_effect=slow_publish):
            publisher = camera_video.Publisher(Mock())
            publisher.submit(1, 'first', [])
            self.assertTrue(started.wait(.5))
            publisher.submit(2, 'second', [])
            publisher.submit(3, 'latest', [])
            with publisher.condition:
                self.assertEqual(publisher.pending[0], 3)
            release.set()
            self.assertTrue(done.wait(.5))
            publisher.close()
        self.assertEqual([item[1] for item in calls], [1, 3])

    def test_rgb_and_padding(self):
        frame = np.full((720,1280,3),[17,34,51],np.uint8)
        net = Mock(return_value=np.zeros((1,6,8400),np.float32))
        self.assertEqual(detect(net,frame,.5),[])
        blob = net.call_args[0][0]
        self.assertEqual(blob.shape,(1,3,640,640))
        self.assertTrue(blob.flags.c_contiguous)
        np.testing.assert_allclose(blob[0,:,140,0]*255,[51,34,17],atol=.001)
        np.testing.assert_allclose(blob[0,:,139,0]*255,114,atol=.001)
        np.testing.assert_allclose(blob[0,:,500,0]*255,114,atol=.001)

    def test_piece_evaluation_from_letterboxed_detector(self):
        cfg, cam = dict(settings(), image_size=SIZE), Camera(synthetic())
        ring = [(x+.0335*math.cos(a), y+.0335*math.sin(a), z)
                for x, y in [(.53, .08)] for z in (0., .017) for a in np.arange(0, 6.29, .02)]
        uv = cam.project(ring)*.5+[0., 140.]
        mid, wh = (uv.min(axis=0)+uv.max(axis=0))*.5, np.ptp(uv, axis=0)
        output = np.zeros((1, 6, 8400), np.float32)
        output[0, :, 0] = [mid[0], mid[1], wh[0], wh[1], .01, .9]
        stream, net = Mock(), Mock(return_value=output)
        frame = np.zeros((720, 1280, 3), np.uint8)
        stream.read.return_value = (True, frame)
        measure_single(stream, cam, net, cfg, (.4, .08))
        self.assertEqual(stream.read.call_count, 12)
        with self.assertRaises(SystemExit):
            measure_single(stream, cam, net, cfg, (.5, .08))
        found = locate(detect(net, frame, .5), cam, cfg, (1., .4, math.pi/2))
        self.assertEqual(found[0][0].color, 'white')
        np.testing.assert_allclose(found[0][0].xy, [.92, .93], atol=.001)


if __name__ == '__main__':
    unittest.main()
