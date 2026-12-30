"""Check a known frame and report calibration coverage. No ROS or camera needed."""
import argparse
from collections import Counter
from pathlib import Path
import platform
import sys
import time

sys.path[:] = [p for p in sys.path if '/python2.7/' not in p]
import cv2
import numpy as np

from calibrate import verified_range
from geometry import Camera, ROOT, load_camera, settings, load
from build_engine import digest
from vision import backend, detect


def verify_boxes(detections):
    # Pixel centres from the labels of the supplied 640x640 test image.
    expected = {'white': [(439.5, 379), (306.5, 306), (171, 386.5)],
                'red': [(352, 356), (270.5, 375.5), (224, 333), (321.5, 230),
                        (211.5, 278), (302.5, 170.5), (219.5, 217)]}
    counts = Counter(c for c, _, _ in detections)
    if counts != {'white': 3, 'red': 7}:
        raise ValueError('Reference must give 7 red and 3 white, got %s' % counts)
    for color, box, _ in detections:
        mid = (box[:2]+box[2:])/2
        d, i = min((np.linalg.norm(mid-p), i) for i, p in enumerate(expected[color]))
        if d > 12:
            raise ValueError('Reference: wrong class or centre at %s' % mid)
        expected[color].pop(i)


def benchmark(model, cfg):
    frame = cv2.imread(str(ROOT/'reference.jpg'))
    if frame is None or frame.shape != (640, 640, 3):
        raise ValueError('Missing or invalid chess/reference.jpg')
    forward = backend(model)
    elapsed = []
    for i in range(6):
        start = time.monotonic()
        boxes = detect(forward, frame, .50)
        duration = time.monotonic()-start
        verify_boxes(boxes)
        if i:
            elapsed.append(duration)
    peak = max(elapsed)
    print('PASS %s  7 red, 3 white, locations OK. Median %.0f ms, max %.0f ms (5 frames).' %
          (model.name, 1000*np.median(elapsed), 1000*peak))
    if peak*2+.04 >= cfg['max_frame_age']:
        print('WARNING: little time for a second inference before the frame age limit. '
              'Check live frame ages with --check before any motion.')
    if peak >= cfg['max_frame_age']:
        raise ValueError('Inference alone exceeds the frame age limit')


def report_camera(cfg):
    print('Dimensions confirmed:', cfg['measured'])
    if not (ROOT/'intrinsics.json').is_file():
        print('PENDING: measure dimensions, then run chess/calibrate.py intrinsic')
        return
    if not (ROOT/'camera.json').is_file():
        print('PENDING: place the board 40 cm from the pusher face and run bash chess/calibrate.sh --mount-only')
        return
    try:
        data = load_camera(cfg)
        Camera(data)
        for item in data['checks']:
            print('gap %.0f mm, left %+.0f mm, remaining mean/max margins %+.1f/%+.1f mm' %
                  (item['gap']*1000, item['left']*1000,
                   8-item['mean_mm'], 15-item['max_mm']))
        near, far = verified_range(data, cfg)
        print('Forward coverage %.0f..%.0f mm from base_link. Need near <=380, far >=820 mm.' %
              (1000*near, 1000*far))
        if near > .38 or far < .82:
            print('PENDING: increase check coverage with chess/calibrate.py check')
        else:
            print('Board range OK. Check individual pieces and live ROS with --check.')
    except (KeyError, ValueError, OSError, cv2.error) as exc:
        print('PENDING: calibration:', exc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, default=ROOT/'chess.engine')
    args = parser.parse_args()
    info = load(ROOT/'model.json')
    if digest(ROOT/'chess.onnx') != info['onnx_sha256']:
        raise ValueError('ONNX checksum mismatch with model.json')
    print('Model %s epoch %d, %s' % (info['source'], info['epoch'], info['date']))
    cfg = settings()
    print('Python %s, %s, OpenCV %s, NumPy %s' % (
        platform.python_version(), platform.machine(), cv2.__version__, np.__version__))
    if args.model.suffix == '.engine' and not args.model.is_file():
        raise ValueError('Run bash chess/jetson.sh build on the Jetson first')
    benchmark(args.model, cfg)
    report_camera(cfg)
    print('Offline model test only. Camera, localization and chassis were not opened.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ImportError, ValueError, RuntimeError, cv2.error) as exc:
        sys.exit('FAILED: %s' % exc)
