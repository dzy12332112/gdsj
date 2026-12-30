"""Exercise the live detector with a controlled frame source and no camera."""
from pathlib import Path
import queue
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

import vision
from servo import Halt


class Feed:
    def __init__(self):
        self.frames = queue.Queue()
        self.closed = False

    def read(self):
        frame = self.frames.get(timeout=3.)
        return frame is not None, frame

    def release(self):
        self.closed = True


class PipelineTests(unittest.TestCase):
    def test_camera_tensor_matches_letterbox(self):
        frame = np.random.RandomState(104).randint(256, size=(1080, 1920, 3), dtype=np.uint8)
        frame.setflags(write=False)
        image = np.full((640, 640, 3), 114, np.uint8)
        image[140:500] = cv2.resize(frame, (640, 360))
        expected = cv2.dnn.blobFromImage(image, 1./255., swapRB=True)
        blob, x, y, scale = vision.prepare(frame)
        self.assertEqual((x, y, scale), (0, 140, 1./3.))
        self.assertTrue(blob.flags.c_contiguous)
        np.testing.assert_array_equal(blob, expected)

    @patch.object(vision, 'time')
    def test_latest_replaces_pending_without_changing_inflight_input(self, clock):
        # Synthetic frames can arrive within a single Windows monotonic clock tick.
        clock.monotonic = time.perf_counter
        stream = Feed()
        frames = [np.full((360, 640, 3), v, np.uint8) for v in (10, 20, 30)]
        with patch.object(vision, 'open_camera', return_value=stream):
            video = vision.Video(0, [640, 360], pipeline=True)
        try:
            stream.frames.put(frames[0])
            stamp, raw, first, _ = video.input_frame(0.)
            self.assertIs(raw, frames[0])
            stream.frames.put(frames[1])
            stream.frames.put(frames[2])
            with video.changed:
                self.assertTrue(video.changed.wait_for(
                    lambda: video.latest[1] is frames[2], timeout=2.))
                captured = video.latest[0]

            def forward(blob):
                self.assertIs(threading.current_thread(), threading.main_thread())
                self.assertAlmostEqual(float(blob[0, 0, 320, 320])*255, 30, places=4)
                return np.zeros((1, 6, 8400), np.float32)

            newer, raw, boxes = video.detect_latest(stamp, forward, .5)
            self.assertIs(raw, frames[2])
            self.assertEqual(newer, captured)
            self.assertGreater(newer, stamp)
            self.assertEqual(boxes, [])
            self.assertAlmostEqual(float(first[0][0, 0, 320, 320])*255, 10, places=4)
            stream.frames.put(None)
            with self.assertRaisesRegex(Halt, 'Camera read failed'):
                video.input_frame(newer)
        finally:
            stream.frames.put(None)
            video.close()
        self.assertTrue(stream.closed)
        self.assertFalse(video.thread.is_alive())
        self.assertFalse(video.worker.is_alive())

    def test_preprocessing_error_wakes_consumer(self):
        stream = Feed()
        with patch.object(vision, 'open_camera', return_value=stream), \
                patch.object(vision, 'prepare', side_effect=ValueError('bad tensor')):
            video = vision.Video(0, [640, 360], pipeline=True)
            try:
                stream.frames.put(np.zeros((360, 640, 3), np.uint8))
                with self.assertRaisesRegex(Halt, 'bad tensor'):
                    video.input_frame(0.)
            finally:
                stream.frames.put(None)
                video.close()


if __name__ == '__main__':
    unittest.main()
