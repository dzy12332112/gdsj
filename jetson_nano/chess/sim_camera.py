"""Synthetic forward-facing pinhole camera and a simple colour mask detector.

Only the renderer knows the simulator's bodies. The observation boundary is
a raster. There are no identity tags, map coordinates or depth in the image.
"""
import math
import cv2
import numpy as np

from geometry import Camera
from servo import View
from strategy import Piece, local


def optical_model(cfg):
    # Preserve the pixel scale used to tune the simulated noise and occlusions.
    width, height = cfg.get('simulation_image_size', cfg['image_size'])
    f = .64*width
    s, c = math.sin(math.radians(24)), math.cos(math.radians(24))
    rotation = np.array([[0., -1, 0], [-s, 0, -c], [c, 0, -s]])
    return Camera(dict(size=(width, height), K=[[f, 0., width/2], [0., f, height/2], [0., 0., 1]],
                       dist=[-.06, .01, 0., 0., 0.],
                       rvec=cv2.Rodrigues(rotation)[0],
                       tvec=-rotation.dot([.058, 0., .203])))


class SyntheticCamera:
    def __init__(self, cfg, seed, noise):
        self.cfg, self.cam = cfg, optical_model(cfg)
        self.rng = np.random.RandomState((seed+87691) % (2**32))
        self.noise = noise
        a = np.arange(24)*math.pi/12
        r = cfg['piece_radius']
        self.rim = np.column_stack((np.tile(np.cos(a)*r, 2), np.tile(np.sin(a)*r, 2),
                                    np.repeat([0., cfg['piece_height']], len(a))))
        self.near, self.far = .33, 1.068
        self.image = None
        self.occluder = None

    def render(self, truth, pieces):
        width, height = self.cam.size
        image = np.zeros((height, width), np.uint8)
        discs = sorted([(local(p.xy, truth), p.color) for p in pieces], reverse=True)
        discs = [(p, color) for p, color in discs
                 if .15 < p[0] < 3.4 and abs(p[1]) < p[0]+.12]
        if discs:
            positions = np.array([[p[0], p[1], 0.] for p, _ in discs])
            rims = positions[:, None]+self.rim
            pixels = self.cam.project(rims.reshape(-1, 3)).reshape(len(discs), -1, 2)
            # Paint far-to-near; a near disc can obscure a far disc.
            for (_, color), poly in zip(discs, pixels):
                contour = cv2.convexHull(np.int32(np.rint(poly)))
                cv2.fillConvexPoly(image, contour, 90 if color == 'red' else 230)
                cv2.polylines(image, [contour], True, 0, 2)
        if self.occluder is not None:
            x, y = local(self.occluder, truth)
            if x > .17 and abs(y) < .85*x+.18:
                a = np.arange(20)*math.pi/10
                body = [(x+.125*math.cos(t), y+.125*math.sin(t), z) for t in a
                        for z in (0., .18)]
                hull = cv2.convexHull(np.int32(np.clip(np.rint(self.cam.project(body)), -8000, 8000)))
                cv2.fillConvexPoly(image, hull, 48)
                for ((dx, _), color), poly in zip(discs, pixels if discs else ()):
                    if dx < x-.125:
                        contour = cv2.convexHull(np.int32(np.rint(poly)))
                        cv2.fillConvexPoly(image, contour, 90 if color == 'red' else 230)
                        cv2.polylines(image, [contour], True, 0, 2)
        return image

    def detect(self, image):
        mask = cv2.inRange(image, 80, 255) if self.occluder is not None else image
        contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[-2]
        height, width = image.shape[:2]
        boxes = []
        for curve in contours:
            x, y, w, h = cv2.boundingRect(curve)
            # Camera.boxes_xy requires a two-pixel border around the expanded
            # box. Clipped raster edges differ across OpenCV versions. Reject
            # them before they consume random draws for usable detections.
            if x-2 < 2 or y-2 < 2 or x+w+1 >= width-2 or y+h+1 >= height-2:
                continue
            if w < 10 or h < 7 or cv2.contourArea(curve) < .51*w*h:
                continue
            if self.rng.random_sample() < .055*self.noise:
                continue
            u, v = curve[0, 0]
            color = 'red' if image[v, u] == 90 else 'white'
            box = np.array([x-2., y-2., x+w+1, y+h+1])+self.rng.normal(0, .75*self.noise, 4)
            boxes.append((color, box))
        return boxes

    def capture(self, stamp, truth, estimate, pieces):
        self.image = self.render(truth, pieces)
        raw = self.detect(self.image)
        found, boxes = [], []
        for (color, box), xy in zip(raw, self.cam.boxes_xy([b for _, b in raw], self.cfg)):
            if xy is not None and self.near <= xy[0] <= self.far:
                found.append(Piece(xy, color))
                boxes.append(tuple(int(round(v)) for v in box))
        return View(stamp, estimate, found, boxes)
