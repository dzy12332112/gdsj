"""Measure fresh USB frames on the Jetson, without ROS or chassis access."""
import argparse
import time
import statistics
import cv2
from geometry import ROOT, settings
from play import Video
from vision import backend, detect


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--frames', type=int, default=150)
    ap.add_argument('--snapshot', action='store_true')
    args = ap.parse_args()
    if args.frames <= 0:
        ap.error('Use a positive frame count')
    cfg = settings()
    forward = None if args.snapshot else backend(ROOT/'chess.engine')
    camera = Video(args.camera, cfg['image_size'])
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
            stamp, frame = camera.fresh(stamp)
            detect(forward,frame,cfg['confidence'])
        ages, times, counts = [], [], []
        start = time.monotonic()
        for _ in range(args.frames):
            stamp, frame = camera.fresh(stamp)
            t = time.monotonic()
            boxes = detect(forward,frame,cfg['confidence'])
            end = time.monotonic()
            times.append(1000*(end-t))
            ages.append(1000*(end-stamp))
            counts.append(len(boxes))
        print('TensorRT 640x640, %d frames, %.2f FPS, detect median %.1f ms, '
              'age since read median %.1f ms, max %.1f ms, frames with boxes %d' %
              (args.frames,args.frames/(end-start),statistics.median(times),
               statistics.median(ages),max(ages),sum(bool(n) for n in counts)))
        print('Last detections:',boxes[:10])
    finally:
        camera.close()


if __name__ == '__main__':
    main()
