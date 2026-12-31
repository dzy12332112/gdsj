"""Red / white YOLO26, with no torch dependency on the vehicle."""
import argparse
import ctypes
from ctypes.util import find_library
from itertools import combinations
import os
from pathlib import Path
import sys
import threading
import time

sys.path[:] = [p for p in sys.path if '/python2.7/' not in p]
import cv2
import numpy as np

from calibrate import open_camera, read_frame
from geometry import Camera, ROOT, load_camera, settings
from servo import Halt
from strategy import Piece, dist, to_map


def set_cpu_affinity(variable='OMNI_INFER_CPUS'):
    """Optionally reserve selected Linux CPUs for one vision process.

    The Jetson launcher supplies this only for the live inference worker and
    benchmark. Leaving the variable unset keeps desktop and test behavior
    unchanged. Invalid or unavailable CPU lists are ignored safely.
    """
    setter = getattr(os, 'sched_setaffinity', None)
    getter = getattr(os, 'sched_getaffinity', None)
    if setter is None or getter is None:
        return False
    value = os.environ.get(variable, '').strip()
    if not value:
        return False
    try:
        wanted = {int(item.strip()) for item in value.split(',') if item.strip()}
        allowed = getter(0)
        selected = wanted & allowed
        if not selected:
            return False
        setter(0, selected)
        return True
    except (TypeError, ValueError, OSError):
        return False


class Cuda:
    """Synchronous CUDA runtime calls for JetPack's primary device context."""
    def __init__(self):
        void, size, integer = ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int
        self.lib = ctypes.CDLL(find_library('cudart') or 'libcudart.so.10.2')
        self.lib.cudaSetDevice.argtypes = [integer]
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(void), size]
        self.lib.cudaMemcpy.argtypes = [void, void, size, integer]
        self.lib.cudaFree.argtypes = [void]
        self.lib.cudaGetErrorString.argtypes = [integer]
        self.lib.cudaGetErrorString.restype = ctypes.c_char_p
        self.check(self.lib.cudaSetDevice(0))

    def check(self, code):
        if code:
            raise RuntimeError('CUDA %d: %s' % (code, self.lib.cudaGetErrorString(code)))

    def alloc(self, size):
        ptr = ctypes.c_void_p()
        self.check(self.lib.cudaMalloc(ctypes.byref(ptr), size))
        return ptr.value

    def copy(self, dst, src, size, kind):
        self.check(self.lib.cudaMemcpy(dst, src, size, kind))


class Engine:
    """Explicit batch, two FP32 bindings, TensorRT 8 on the original Nano."""
    def __init__(self, path):
        import tensorrt as trt
        self.cuda = Cuda()
        self.logger = trt.Logger(trt.Logger.WARNING)
        self.runtime = trt.Runtime(self.logger)
        self.engine = self.runtime.deserialize_cuda_engine(path.read_bytes())
        e = self.engine
        if (not e or e.num_bindings != 2 or not e.binding_is_input(0) or e.binding_is_input(1)
                or tuple(e.get_binding_shape(0)) != (1, 3, 640, 640)
                or tuple(e.get_binding_shape(1)) != (1, 6, 8400)
                or any(e.get_binding_dtype(i) != trt.float32 for i in range(2))):
            raise ValueError('Rebuild chess.engine from chess.onnx on this Nano')
        self.ctx = e.create_execution_context()
        if self.ctx is None:
            raise RuntimeError('Cannot allocate TensorRT execution context')
        self.host = np.empty((1, 6, 8400), dtype=np.float32)
        self.src = self.cuda.alloc(3*640*640*4)
        self.dst = self.cuda.alloc(self.host.nbytes)

    def __del__(self):
        for key in ('src', 'dst'):
            ptr = getattr(self, key, None)
            if ptr:
                self.cuda.lib.cudaFree(ptr)

    def __call__(self, blob):
        if (blob.dtype != np.float32 or blob.shape != (1, 3, 640, 640)
                or not blob.flags.c_contiguous):
            raise ValueError('Expected contiguous FP32 1x3x640x640')
        self.cuda.copy(self.src, blob.ctypes.data, blob.nbytes, 1)
        if not self.ctx.execute_v2([self.src, self.dst]):
            raise RuntimeError('TensorRT failed')
        self.cuda.copy(self.host.ctypes.data, self.dst, self.host.nbytes, 2)
        return self.host


def backend(model):
    if model is None:
        model = ROOT/'chess.engine' if (ROOT/'chess.engine').exists() else ROOT/'chess.onnx'
    if not model.is_file():
        raise FileNotFoundError('Copy chess.onnx or run export_model.py on the training PC')
    if model.suffix == '.engine':
        if model.resolve() == (ROOT/'chess.engine').resolve():
            from build_engine import current
            if not current():
                raise ValueError('Model or engine changed. Run bash chess/jetson.sh build')
        return Engine(model)
    try:
        import onnxruntime as ort
    except ImportError:
        net = cv2.dnn.readNetFromONNX(str(model))

        def forward(blob):
            net.setInput(blob)
            return net.forward()
        return forward
    session = ort.InferenceSession(str(model), providers=['CPUExecutionProvider'])
    key = session.get_inputs()[0].name
    return lambda blob: session.run(None, {key: blob})[0]


def prepare(frame):
    """Keep the tensor and its letterbox transform together, owned by one frame."""
    h, w = frame.shape[:2]
    if frame.shape == (1080, 1920, 3) and frame.dtype == np.uint8:
        # At exactly 3:1, INTER_LINEAR samples the middle pixel of each 3x3 block.
        # Write RGB directly into NCHW without a resized or padded BGR copy.
        k = np.float32(1./255.)
        blob = np.empty((1, 3, 640, 640), np.float32)
        blob[0, :, :140] = blob[0, :, 500:] = np.float32(114)*k
        rgb = frame[1::3, 1::3, ::-1].transpose(2, 0, 1)
        np.multiply(rgb, k, out=blob[0, :, 140:500])
        return blob, 0, 140, 1./3.
    scale = 640./max(w, h)
    a, b = int(round(w*scale)), int(round(h*scale))
    x, y = (640-a)//2, (640-b)//2
    image = np.full((640, 640, 3), 114, np.uint8)
    image[y:y+b, x:x+a] = cv2.resize(frame, (a, b))
    blob = cv2.dnn.blobFromImage(image, 1./255., swapRB=True)
    return blob, x, y, scale


def detect(forward, frame, threshold):
    return detect_prepared(forward, prepare(frame), threshold)


def detect_prepared(forward, prepared, threshold):
    blob, x, y, scale = prepared
    pred = forward(blob)
    if pred.shape != (1, 6, 8400) or not np.isfinite(pred).all():
        raise ValueError('Expected 1x6x8400 output from export_model.py')
    rows = pred[0].T[np.maximum(pred[0, 4], pred[0, 5]) >= threshold]
    if not len(rows):
        return []
    mid = rows[:, :2] - [x, y]
    sizes = rows[:, 2:4]/2
    boxes = np.column_stack((mid-sizes, mid+sizes))/scale
    score = rows[:, 4:].max(axis=1)
    order = np.argsort(-score)
    area = np.prod(boxes[:, 2:]-boxes[:, :2], axis=1)
    keep = []
    while len(order):
        i, order = order[0], order[1:]
        keep.append((('red', 'white')[int(rows[i, 4:].argmax())], boxes[i], float(score[i])))
        overlap = np.maximum(0., np.minimum(boxes[i, 2:], boxes[order, 2:]) -
                             np.maximum(boxes[i, :2], boxes[order, :2]))
        inter = np.prod(overlap, axis=1)
        order = order[inter < .45*(area[i]+area[order]-inter)]
    return keep


class Video:
    """Capture and optionally preprocess ahead. Only the caller runs TensorRT."""
    def __init__(self, index, size, pipeline=False):
        self.stream = open_camera(index, size)
        self.size = size
        self.changed = threading.Condition()
        self.stopped = False
        self.error = self.latest = self.ready = None
        self.thread = threading.Thread(target=self.grab, daemon=True)
        self.worker = threading.Thread(target=self.preprocess, daemon=True) if pipeline else None
        self.thread.start()
        if self.worker:
            self.worker.start()

    def _stop(self, error=None):
        with self.changed:
            if not self.stopped:
                self.error = error
            self.stopped = True
            self.changed.notify_all()

    def grab(self):
        try:
            while not self.stopped:
                frame = read_frame(self.stream, self.size)
                stamp = time.monotonic()
                with self.changed:
                    self.latest = stamp, frame
                    self.changed.notify_all()
        except Exception as exc:
            self._stop(exc)
        finally:
            self.stream.release()

    def preprocess(self):
        stamp = 0.
        try:
            while not self.stopped:
                stamp, frame = self.fresh(stamp)
                start = time.monotonic()
                prepared = prepare(frame)
                duration = time.monotonic()-start
                with self.changed:
                    self.ready = stamp, frame, prepared, duration
                    self.changed.notify_all()
        except Exception as exc:
            self._stop(exc)

    def _wait(self, after, prepared):
        with self.changed:
            # If a newer frame is being prepared, wait for it. Freeze this target
            # so a continuously advancing camera cannot starve inference.
            target = self.latest[0] if self.latest else after

            def available():
                item = self.ready if prepared else self.latest
                return self.stopped or (item is not None and item[0] > after and item[0] >= target)

            if not self.changed.wait_for(available, timeout=2.):
                raise Halt('No fresh camera frame')
            if self.stopped:
                raise Halt('Camera pipeline stopped: %s' % (self.error or 'closed'))
            return self.ready if prepared else self.latest

    def fresh(self, after):
        return self._wait(after, False)

    def input_frame(self, after):
        if self.worker:
            return self._wait(after, True)
        stamp, frame = self.fresh(after)
        start = time.monotonic()
        prepared = prepare(frame)
        return stamp, frame, prepared, time.monotonic()-start

    def detect_latest(self, after, forward, threshold):
        stamp, frame, prepared, _ = self.input_frame(after)
        return stamp, frame, detect_prepared(forward, prepared, threshold)

    def close(self):
        self._stop()
        if self.worker:
            self.worker.join(1.)
        self.thread.join(1.)


def locate(detections, cam, cfg, pose, limits=(0., 3.)):
    found = []
    points = cam.boxes_xy([box for _, box, _ in detections], cfg)
    for (color, box, score), xy in zip(detections, points):
        if xy is not None and limits[0] <= xy[0] <= limits[1]:
            found.append((Piece(to_map(xy, pose), color), xy, score, box))
    return found


def report(found, cfg):
    for i, (piece, (x, y), score, _) in enumerate(found):
        print('#%02d %5s %.2f  x=%+.3f y=%+.3f range=%.3f wheel_forward=%.3f '
              'bar_gap=%+.3f map=(%.3f,%.3f) m' %
              (i, piece.color, score, x, y, np.hypot(x, y), x-cfg['wheel_x'],
               x-cfg['bar_x']-cfg['piece_radius'], piece.xy[0], piece.xy[1]))
    for i, j in combinations(range(len(found)), 2):
        print('#%02d-#%02d %.1f mm' % (i, j, 1000*dist(found[i][1], found[j][1])))


def measure_single(stream, cam, forward, cfg, expected):
    """Use an isolated physical piece to include detector bias in validation."""
    goal = np.array([cfg['wheel_x']+expected[0], expected[1]])
    if not np.isfinite(goal).all() or expected[0] <= 0:
        raise ValueError('Expected forward and left offsets from the axle, in metres')
    points = []
    for _ in range(12):
        frame = read_frame(stream, cfg['image_size'])
        boxes = detect(forward, frame, cfg['confidence'])
        found = locate(boxes, cam, cfg, (0., 0., 0.))
        if len(boxes) == len(found) == 1:
            points.append(found[0][1])
    if len(points) < 9:
        raise ValueError('Only %d/12 single detections. Put one complete piece in view.' % len(points))
    errors = 1000*(np.array(points)-goal)
    mm = np.linalg.norm(errors, axis=1)
    print('%d/12 frames. Axle forward %.1f mm, left %.1f mm. Bias x/y %s mm.' %
          (len(points), 1000*expected[0], 1000*expected[1], errors.mean(axis=0).round(1)))
    print('Mean %.1f mm, max %.1f mm. Repeatability std x/y %s mm.' %
          (mm.mean(), mm.max(), errors.std(axis=0).round(1)))
    if mm.mean() > 10 or mm.max() > 20:
        raise SystemExit('Outside test target mean <=10 / max <=20 mm. Check geometry and boxes.')


def main():
    parser = argparse.ArgumentParser(description='Read-only camera check, no chassis connection')
    parser.add_argument('--image')
    parser.add_argument('--model', type=Path)
    parser.add_argument('--pose', type=float, nargs=3, default=(0., 0., 0.), metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--detect-only', action='store_true')
    parser.add_argument('--live', action='store_true')
    parser.add_argument('--verify-piece', type=float, nargs=2, metavar=('FORWARD', 'LEFT'),
                        help='12 stationary frames, one piece. Metres relative to front axle')
    args = parser.parse_args()
    if args.verify_piece and (args.detect_only or args.image or args.live):
        parser.error('Use --verify-piece alone with a calibrated camera')
    cfg = settings()
    size = cfg['image_size']
    cam = None if args.detect_only else Camera(load_camera(cfg))
    if not args.image and args.model is None:
        args.model = ROOT/'chess.engine'
    forward = backend(args.model)
    live = args.live and not args.image
    video = Video(args.camera, size, pipeline=True) if live else None
    stream = None if args.image or live else open_camera(args.camera, size)
    stamp = 0.
    try:
        if stream:
            for _ in range(6):
                read_frame(stream, size)
            if args.verify_piece:
                return measure_single(stream, cam, forward, cfg, args.verify_piece)
        if video:
            from camera_video import open_window
            open_window('Axle to centre / Esc', size)
        while True:
            if video:
                stamp, raw, boxes = video.detect_latest(stamp, forward, cfg['confidence'])
                print('%d detections, %.1f ms since read' % (len(boxes), 1000*(time.monotonic()-stamp)))
            else:
                raw = read_frame(stream, size) if stream else cv2.imread(args.image)
                if raw is None or (cam and list(raw.shape[1::-1]) != size):
                    raise ValueError('Check source and calibrated resolution')
                start = time.monotonic()
                boxes = detect(forward, raw, cfg['confidence'])
                print('%d detections in %.3f s' % (len(boxes), time.monotonic()-start))
            if cam:
                found = locate(boxes, cam, cfg, args.pose)
                report(found, cfg)
                labels = [(box, '#%d %s %.1f cm' % (i, piece.color, 100*(xy[0]-cfg['wheel_x'])))
                          for i, (piece, xy, _, box) in enumerate(found)]
            else:
                labels = [(box, '%s %.2f' % (color, score)) for color, box, score in boxes]
                for box, text in labels:
                    print(text, box.round(1))
            if not video:
                break
            raw = raw.copy()  # Keep annotations out of the asynchronous recording.
            for box, text in labels:
                x, y, x2, y2 = map(int, box)
                cv2.rectangle(raw, (x, y), (x2, y2), (70, 200, 255), 2)
                cv2.putText(raw, text, (x, max(20, y-4)), cv2.FONT_HERSHEY_SIMPLEX,
                            .55, (0, 150, 250), 2)
            cv2.imshow('Axle to centre / Esc', raw)
            if cv2.waitKey(1) & 255 in (27, ord('q')):
                break
    finally:
        if video:
            video.close()
        if stream:
            stream.release()
        if video:
            cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
