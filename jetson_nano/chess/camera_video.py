"""Live USB camera over the SSH session's X11 display, without opening a TCP service."""
import multiprocessing
import os
import queue
import sys
import threading
import time


def publish(frames, seq, image, boxes):
    import cv2
    # Never wait for X11 in the inference process.
    try:
        h,w = image.shape[:2]
        small = cv2.resize(image,(480,round(h*480/w)))
        frames.put_nowait((seq,small,boxes,time.monotonic(),w,h))
    except queue.Full:
        pass


class Publisher:
    """Prepare display frames away from the inference/control loop.

    The display is diagnostic only.  Keep one pending source frame and let a
    low-priority worker do the resize and queue handoff.  A slow X11 client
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


def show(team, frames, stop):
    import cv2
    import numpy as np
    if hasattr(os, 'nice'):
        try:
            os.nice(10)
        except OSError:
            pass
    title = 'USB Chess | '+team.upper()+' | Q closes video'
    cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE)
    last = time.monotonic()
    try:
        while not stop.is_set():
            try:
                seq, im, boxes, stamp, width, height = frames.get(timeout=.1)
            except queue.Empty:
                if time.monotonic()-last > 2:
                    blank = np.zeros((270,480,3), dtype=np.uint8)
                    cv2.putText(blank,'Waiting for camera...', (40,140),0,.75,(220,220,220),2)
                    cv2.imshow(title,blank)
            else:
                if time.monotonic()-stamp > 1:
                    continue
                last = time.monotonic()
                h,w = im.shape[:2]
                for label, (x,y,r,b), conf in boxes:
                    col = (40,60,255) if label=='red' else (255,245,120)
                    x,y,r,b = int(x*w/width),int(y*h/height),int(r*w/width),int(b*h/height)
                    cv2.rectangle(im,(x,y),(r,b),col,2)
                    cv2.putText(im,'%s %.2f'%(label,conf),(x,max(y-4,15)),0,.45,col,1)
                cv2.rectangle(im,(0,0),(200,20),(25,25,25),-1)
                cv2.putText(im,'%s   #%d   %d pieces'%(team.upper(),seq,len(boxes)),(5,15),0,.48,(255,255,255),1)
                cv2.imshow(title,im)
            if cv2.waitKey(1)&255 in (27,ord('q'),ord('Q')):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()


class Display:
    def __init__(self, team):
        if not os.environ.get('DISPLAY'):
            raise RuntimeError('Enable X11 forwarding in MobaXterm and reconnect via SSH')
        ctx = multiprocessing.get_context('spawn')
        self.frames = ctx.Queue(2)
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


def main(team, camera):
    from play import Video
    from geometry import ROOT, settings
    from vision import backend, detect
    cfg = settings()
    forward = backend(ROOT/'chess.engine')
    stream = Video(camera, cfg['image_size'])
    display = None
    publisher = None
    try:
        display = Display(team)
        publisher = Publisher(display.frames)
        stamp, seq, count = 0., 0, 0
        start = time.monotonic()
        while display.process.is_alive():
            stamp, frame = stream.fresh(stamp)
            boxes = detect(forward,frame,cfg['confidence'])
            seq += 1
            count += 1
            publisher.submit(seq, frame, boxes)
            now = time.monotonic()
            if now-start >= 5:
                print('%s | TensorRT 640x640 | %.2f FPS | %d pieces' %
                      (team,count/(now-start),len(boxes)),flush=True)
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
    args = parser.parse_args()
    try:
        main(args.team, args.camera)
    except KeyboardInterrupt:
        pass
    except RuntimeError as exc:
        sys.exit(str(exc))
