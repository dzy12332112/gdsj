"""Measure fresh USB frames on the Jetson, without ROS or chassis access."""
import argparse
import time
import statistics
import cv2
import numpy as np
from geometry import ROOT, settings
from vision import Video, backend, detect_prepared, set_cpu_affinity


def main():
    set_cpu_affinity()
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--frames', type=int, default=150)
    ap.add_argument('--snapshot', action='store_true')
    ap.add_argument('--serial', action='store_true',
                    help='Run preprocessing in the inference thread for comparison')
    args = ap.parse_args()
    if args.frames <= 0:
        ap.error('Use a positive frame count')
    cfg = settings()
    forward = None if args.snapshot else backend(ROOT/'chess.engine')
    camera = Video(args.camera, cfg['image_size'], pipeline=not (args.snapshot or args.serial))
    stamp = 0.
    try:
        for _ in range(12):
            stamp, frame = camera.fresh(stamp)
        print('USB %dx%d' % tuple(frame.shape[1::-1]), flush=True)
        if args.snapshot:
            path = ROOT/'output/usb_latest.jpg'
            path.parent.mkdir(exist_ok=True)
            if not cv2.imwrite(str(path),frame):
                raise IOError('Could not save snapshot')
            print(path)
            return
        for _ in range(10):
            stamp, _, _ = camera.detect_latest(stamp, forward, cfg['confidence'])
        ages, times, prep, counts = [], [], [], []
        start = time.monotonic()
        for _ in range(args.frames):
            stamp, frame, prepared, duration = camera.input_frame(stamp)
            t = time.monotonic()
            boxes = detect_prepared(forward, prepared, cfg['confidence'])
            end = time.monotonic()
            prep.append(1000*duration)
            times.append(1000*(end-t))
            ages.append(1000*(end-stamp))
            counts.append(len(boxes))
        print('TensorRT 640x640 %s, %d frames, %.2f FPS, median prep %.1f ms, '
              'inference + postprocess %.1f ms, age since read median %.1f ms, '
              'p95 %.1f ms, max %.1f ms, frames with boxes %d' %
              ('serial' if args.serial else 'pipeline', args.frames, args.frames/(end-start),
               statistics.median(prep), statistics.median(times), statistics.median(ages),
               np.percentile(ages, 95), max(ages), sum(bool(n) for n in counts)))
        print('Last detections:',boxes[:10])
    finally:
        camera.close()


if __name__ == '__main__':
    main()
