"""Live USB camera over the SSH session's X11 display, without opening a TCP service."""
import multiprocessing
import os
import queue
import sys
import threading
import time


def publish(frames, seq, image, boxes):
    # The display process receives a separate copy through the queue. Do not
    # modify this array here: the recorder can still be encoding the same frame.
    try:
        frames.put_nowait((seq, image, boxes, time.monotonic()))
    except queue.Full:
        pass


class Publisher:
    """Prepare display frames away from the inference/control loop.

    The display is diagnostic only.  Keep one pending source frame and let a
    worker handle the queue handoff.  A slow X11 client
    therefore cannot add image processing or a blocking queue operation to
    the real-time path.
    """
    def __init__(self, frames):
        self.frames = frames
        self.condition = threading.Condition()
        self.pending = None
        self.closed = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def submit(self, seq, image, boxes):
        with self.condition:
            if self.closed:
                return
            self.pending = (seq, image, boxes)
            self.condition.notify()

    def run(self):
        while True:
            with self.condition:
                while self.pending is None and not self.closed:
                    self.condition.wait(.2)
                if self.pending is None:
                    return
                item = self.pending
                self.pending = None
            publish(self.frames, *item)

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = None
            self.condition.notify()
        self.thread.join(.5)


def open_window(title, size):
    """Display the whole image, with scaling confined to the resizable window."""
    import cv2
    width, height = 1200, 675
    try:
        import tkinter as tk
    except ImportError:
        pass
    else:
        try:
            root = tk.Tk()
            root.withdraw()
            width, height = root.winfo_screenwidth()-80, root.winfo_screenheight()-140
            root.destroy()
        except tk.TclError:
            pass
    scale = min(1., max(1, width)/size[0], max(1, height)/size[1])
    cv2.namedWindow(title, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.resizeWindow(title, round(size[0]*scale), round(size[1]*scale))


def show(team, frames, stop):
    import cv2
    import numpy as np
    if hasattr(os, 'nice'):
        try:
            os.nice(10)
        except OSError:
            pass
    title = None
    overlays = True
    last = time.monotonic()
    try:
        while not stop.is_set():
            try:
                seq, im, boxes, stamp = frames.get(timeout=.1)
            except queue.Empty:
                if title is None:
                    continue
                if time.monotonic()-last > 2:
                    blank = np.zeros_like(im)
                    cv2.putText(blank,'Waiting for camera...', (40,140),0,.75,(220,220,220),2)
                    cv2.imshow(title,blank)
            else:
                if time.monotonic()-stamp > 1:
                    continue
                last = time.monotonic()
                if title is None:
                    w, h = im.shape[1::-1]
                    mode = 'RAW' if boxes is None else 'R toggles overlays'
                    title = 'USB Chess | %s | %dx%d | %s | Q closes video' % (team.upper(), w, h, mode)
                    open_window(title, (w, h))
                if overlays and boxes is not None:
                    for label, box, conf in boxes:
                        col = (40,60,255) if label=='red' else (255,245,120)
                        x, y, r, b = map(int, box)
                        cv2.rectangle(im,(x,y),(r,b),col,2)
                        cv2.putText(im,'%s %.2f'%(label,conf),(x,max(y-4,15)),0,.45,col,1)
                    cv2.rectangle(im,(0,0),(200,20),(25,25,25),-1)
                    cv2.putText(im,'%s   #%d   %d pieces'%(team.upper(),seq,len(boxes)),(5,15),0,.48,(255,255,255),1)
                cv2.imshow(title,im)
            key = cv2.waitKey(1) & 255
            if key in (27,ord('q'),ord('Q')):
                break
            if key in (ord('r'), ord('R')):
                overlays = not overlays
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()


class Display:
    def __init__(self, team):
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('Enable X11 forwarding in MobaXterm and reconnect via SSH')
        ctx = multiprocessing.get_context('spawn')
        self.frames = ctx.Queue(1)
        self.stop = ctx.Event()
        self.process = ctx.Process(target=show,args=(team,self.frames,self.stop),daemon=True)
        self.process.start()

    def close(self):
        self.stop.set()
        self.process.join(1)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(1)
        self.frames.cancel_join_thread()
        self.frames.close()


def main(team, camera, raw=False):
    from geometry import ROOT, settings
    from vision import Video, backend, set_cpu_affinity
    set_cpu_affinity()
    cfg = settings()
    forward = None if raw else backend(ROOT/'chess.engine')
    stream = Video(camera, cfg['image_size'], pipeline=not raw)
    display = None
    publisher = None
    try:
        display = Display(team)
        publisher = Publisher(display.frames)
        stamp, seq, count = 0., 0, 0
        start = time.monotonic()
        while display.process.is_alive():
            if raw:
                stamp, frame = stream.fresh(stamp)
                boxes = None
            else:
                stamp, frame, boxes = stream.detect_latest(stamp, forward, cfg['confidence'])
            seq += 1
            count += 1
            publisher.submit(seq, frame, boxes)
            now = time.monotonic()
            if now-start >= 5:
                mode = 'raw' if raw else 'TensorRT | %d pieces' % len(boxes)
                print('%s | USB %dx%d | %.2f FPS | %s' %
                      (team, frame.shape[1], frame.shape[0], count/(now-start), mode), flush=True)
                start,count = now,0
        if display.process.exitcode:
            raise RuntimeError('Camera window failed. Check MobaXterm X11 forwarding.')
    finally:
        if publisher:
            publisher.close()
        stream.close()
        if display:
            display.close()


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('team', choices=['red','white'])
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--raw', action='store_true', help='full camera view without inference or overlays')
    args = parser.parse_args()
    try:
        main(args.team, args.camera, args.raw)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        sys.exit(str(exc))
