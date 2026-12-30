import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
import camera_recording as rec
import cv2
import numpy as np


class RecordingTest(unittest.TestCase):
    def test_stalled_worker_keeps_last_frame_only(self):
        camera = Mock()
        with patch.object(rec.RecordingCamera, 'feed', return_value=None):
            stream = rec.RecordingCamera(camera, (64, 48))
            for i in range(2000):
                frame = object()
                camera.read.return_value = True, frame
                stream.deadline = 0
                self.assertIs(stream.read()[1], frame)
            self.assertEqual(list(stream.pending), [frame])
            stream.release()
            camera.release.assert_called_once()

    def test_low_space(self):
        with tempfile.TemporaryDirectory() as folder, patch('camera_recording.shutil.disk_usage') as disk:
            disk.return_value.free = 0
            rec.encode(io.BytesIO(bytes(64*48*3)), Path(folder), 64, 48)
            self.assertFalse(list(Path(folder).iterdir()))

    def test_segments(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(rec, 'SECONDS', 1):
            rec.encode(io.BytesIO(bytes(64*48*3*12)), Path(folder), 64, 48)
            paths = sorted(Path(folder).glob('*.avi'))
            self.assertEqual(len(paths), 2)
            for path, count in zip(paths, (10, 2)):
                self.assertNotIn('partial', path.name)
                video = cv2.VideoCapture(str(path))
                try:
                    self.assertEqual(video.get(cv2.CAP_PROP_FRAME_COUNT), count)
                    self.assertTrue(video.read()[0])
                finally:
                    video.release()
