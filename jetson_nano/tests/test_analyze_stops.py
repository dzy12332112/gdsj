import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "calibration"))
import analyze_stops as audit
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from record_stops import scan_row


class StopAuditTests(unittest.TestCase):
    def setUp(self):
        self.run_frames = [
            audit.Frame(t, (-.5, 0, 0), False, (0, -150, 150), (0, 0, 0), None)
            for t in range(0, 350, 50)]
        self.zero = audit.Frame(350, (0, 0, 0), True, (0, -90, 100), (0, 0, 0), None)

    def result(self, *tail):
        events = list(audit.stops(self.run_frames + [self.zero] + list(tail), 350))
        self.assertEqual(len(events), 1)
        return events[0]

    def test_rolling_then_three_quiet_reports(self):
        tail = [self.zero._replace(up=400 + 50*i, rpm=(0, rpm, 0))
                for i, rpm in enumerate((3, -4, -3, 0, 1))]
        event = self.result(*tail)
        self.assertEqual(event[3], "quiet")
        self.assertEqual(event[4].up, 500)
        self.assertEqual(self.result(*tail[:-1])[3], "end")

    def test_incomplete_stops(self):
        for status, frame in (
                ("gap", self.zero._replace(up=450)),
                ("restart", self.run_frames[0]._replace(up=400)),
                ("output_at_zero", self.zero._replace(up=400, off=False))):
            self.assertEqual(self.result(frame)[3:5], (status, None))

    def test_wrapping_counts(self):
        last = self.zero._replace(counts=(0, 2**32 - 100, 100))
        expected = 100 * 2 * math.pi * 2.8 * (1/7480.8 + 1/7476.5) / math.sqrt(3)
        self.assertAlmostEqual(audit.encoder_cm(self.zero, last), expected, places=6)

    def test_duplicate_reports_do_not_count_as_quiet(self):
        diag = ("D,up=350,V=0/0/0,ccr=0/0/0,sum=0/0/0,"
                "M1=0/0/0%/0 ,M2=0/0/0%/0 ,M3=0/0/0%/0")
        frames, _ = audit.read_log([json.dumps({"diag": diag})] * 3)
        self.assertEqual(len(frames), 1)
        self.assertTrue(frames[0].off)

    def test_laser_window_requires_continuous_low_rpm(self):
        tail = [self.zero._replace(up=t, rpm=(0, 0, 0), stamp=t/1000)
                for t in range(400, 801, 50)]
        self.assertEqual(self.result(*tail)[-1], tail[-1])
        self.assertIsNone(self.result(*tail[:-1], tail[-1]._replace(rpm=(0, 5, 0)))[-1])

    def test_passive_scan_format_and_stale_scan(self):
        scan = SimpleNamespace(
            header=SimpleNamespace(frame_id="laser_link", stamp=SimpleNamespace(to_sec=lambda: 1)),
            angle_min=0, angle_increment=math.pi/180, ranges=[2.] * 359 + [math.inf])
        row = scan_row(1.125, scan)
        _, scans = audit.read_log([json.dumps(row)])
        self.assertEqual(scans[0][5][-2:], [2000, 0])
        self.assertIsNone(scan_row(1.5, scan))
