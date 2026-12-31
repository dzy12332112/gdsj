"""Best-effort camera recording. Only the pipe feeder may wait for the encoder."""
from collections import deque
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import uuid

FPS = 10
SECONDS = 60
RESERVE = 2 * 1024**3
FOLDER = Path.home() / 'camera_recordings'


class RecordingCamera:
    def __init__(self, camera, size, folder=FOLDER):
        self.camera = camera
        self.width, self.height = size
        self.pending = deque(maxlen=1)
        self.deadline = 0.
        self.closed = False
        self.process = None
        self.thread = threading.Thread(target=self.feed, args=(folder,), daemon=True)
        self.thread.start()

    def read(self):
        ok, frame = self.camera.read()
        return self._record(ok, frame)

    def read_latest(self):
        """Advance the V4L2 queue before decoding one current frame.

        OpenCV's MJPEG decoder is slower than the 1080p camera period on Nano.
        A buffered grab overlaps with that decoder and prevents the one-buffer
        path from repeatedly waiting for an already old frame. The fallback keeps
        mocked and non-V4L2 streams compatible with the normal read method.
        """
        if (type(self.camera).__name__ == 'VideoCapture'
                and type(self.camera).__module__ == 'cv2'
                and callable(getattr(self.camera, 'grab', None))
                and callable(getattr(self.camera, 'retrieve', None))):
            ok = False
            ok = self.camera.grab()
            if ok:
                ok, frame = self.camera.retrieve()
            else:
                frame = None
        else:
            ok, frame = self.camera.read()
        return self._record(ok, frame)

    def _record(self, ok, frame):
        now = time.monotonic()
        if ok and not self.closed and now >= self.deadline:
            self.deadline += 1./FPS
            if self.deadline <= now:
                self.deadline = now + 1./FPS
            # VideoCapture.read returns a fresh array. Consumers must treat it as read-only.
            self.pending.append(frame)
        return ok, frame

    def feed(self, folder):
        try:
            env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
            env.pop('PYTHONPATH', None)
            cmd = [sys.executable, '-B', __file__, str(folder), str(self.width), str(self.height)]
            with subprocess.Popen(cmd, stdin=subprocess.PIPE, env=env, start_new_session=True) as p:
                self.process = p
                with p.stdin:
                    while not self.closed or self.pending:
                        try:
                            frame = self.pending.popleft()
                        except IndexError:
                            time.sleep(.005)
                            continue
                        if frame.shape == (self.height, self.width, 3) and frame.itemsize == 1:
                            p.stdin.write(memoryview(frame).cast('B'))
        except Exception as exc:
            print('Recording stopped:', exc, file=sys.stderr, flush=True)
        finally:
            self.closed = True

    def release(self):
        self.closed = True
        self.camera.release()
        self.thread.join(1.25)
        if self.thread.is_alive() and self.process and self.process.poll() is None:
            self.process.kill()


def encode(source, folder, width, height):
    import cv2
    import numpy as np
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    session = time.strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:12]
    print('Recording:', folder/session, flush=True)
    length = width*height*3
    writer = path = None
    part = count = 0
    start = 0.
    try:
        while True:
            data = source.read(length)
            if len(data) != length:
                break
            if writer is not None and (count >= FPS*SECONDS or time.monotonic()-start >= SECONDS):
                finish(writer, path)
                writer = None
            if writer is None or count % FPS == 0:
                if shutil.disk_usage(str(folder)).free < RESERVE:
                    print('Recording stopped: less than 2 GiB free', file=sys.stderr, flush=True)
                    break
            if writer is None:
                part += 1
                path = folder / ('%s-%05d.partial.avi' % (session, part))
                writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'MJPG'), FPS, (width, height))
                if not writer.isOpened():
                    writer = None
                    raise IOError('Cannot open MJPEG writer')
                count, start = 0, time.monotonic()
            writer.write(np.frombuffer(data, np.uint8).reshape(height, width, 3))
            count += 1
    except BaseException:
        if writer is not None:
            writer.release()
        raise
    if writer is not None:
        finish(writer, path)


def finish(writer, path):
    writer.release()
    if not path.stat().st_size:
        raise IOError('Empty video')
    path.rename(path.with_suffix('').with_suffix('.avi'))


if __name__ == '__main__':
    if hasattr(os, 'nice'):
        os.nice(15)
    if sys.platform.startswith('linux') and shutil.which('ionice'):
        try:
            subprocess.call(['ionice', '-c', '3', '-p', str(os.getpid())], timeout=1)
        except (OSError, subprocess.TimeoutExpired):
            pass
    encode(sys.stdin.buffer, Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]))
