"""OpenCV optical frame (right, down, forward) and base_link (forward, left, up)."""
import json
import math
from pathlib import Path
import sys

sys.path[:] = [p for p in sys.path if '/python2.7/' not in p]
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
PATTERN = (9, 6)
SQUARE = .023

# Corner detection jitters by only a few pixels. The relaxed gate accepts
# nearby hand-held views while still rejecting an identical frame.
VIEW_DUPLICATE_FRACTION = .012
VIEW_SHAPE_TOLERANCE = .12
# Low-threshold calibration mode. A complete corner pattern remains required,
# while the hand-held coverage and fit gates are intentionally forgiving.
CALIBRATION_MIN_VIEWS = 8
CALIBRATION_COVERAGE = .35
CALIBRATION_TILT_SPAN = .12
CALIBRATION_RMS_MAX = 2.5
MOUNT_RMS_MAX = 3.0


def _view_shape(points):
    p = np.asarray(points, dtype=float).reshape(6, 9, 2)
    top = np.linalg.norm(p[0, 0] - p[0, -1])
    bottom = np.linalg.norm(p[-1, 0] - p[-1, -1])
    left = np.linalg.norm(p[0, 0] - p[-1, 0])
    right = np.linalg.norm(p[0, -1] - p[-1, -1])
    # Log ratios make the comparison symmetric when the near edge changes.
    return np.array((math.log(max(top, 1e-6) / max(bottom, 1e-6)),
                     math.log(max(left, 1e-6) / max(right, 1e-6))))


def views_similar(p, q, size):
    """Return whether two detections are the same calibration view."""
    pixel_delta = np.linalg.norm(np.asarray(p) - np.asarray(q), axis=1).mean()
    if pixel_delta > min(size) * VIEW_DUPLICATE_FRACTION:
        return False
    return np.max(np.abs(_view_shape(p) - _view_shape(q))) <= VIEW_SHAPE_TOLERANCE


def load(path):
    with open(str(path), encoding='utf8') as f:
        return json.load(f)


def save(path, obj):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(obj, indent=2, allow_nan=False) + '\n', encoding='utf8')
    tmp.replace(path)


def load_camera(cfg):
    data = load(ROOT/'camera.json')
    intr = load(ROOT/'intrinsics.json')
    if (data.get('source', 'local') != intr.get('source', 'local')
            or data['wheel_x'] != cfg['wheel_x'] or data['size'] != cfg['image_size']
            or any(data[key] != intr[key] for key in ('K', 'dist', 'size'))):
        raise ValueError('Intrinsics, resolution or wheel reference changed. Run mount and check.')
    return data


def settings(race=False):
    return configure(load(ROOT / 'settings.json'), race)


def simulation_settings(race=True):
    cfg = settings(race)
    cfg['measured'] = False
    return cfg


def configure(raw, race=False):
    cfg = dict(raw)
    if 'simulation' in raw:
        raise ValueError('Migrate simulation speeds to race in settings.json and recheck measured flags')
    preset = cfg.pop('race', {})
    cfg['center_width'] = cfg['bar_width']
    cfg['side_rod_length'] = 0.
    cfg['pushrod_mode'] = 'continuous'
    cfg['pushrod_spacing'] = 0.
    cfg['pushrod_width'] = 0.
    cfg['pushrod_support_margin'] = 0.
    cfg['race'] = race
    if race:
        for key in ('side_rod_length', 'body_radius', 'travel_speed', 'push_speed',
                    'capture_speed', 'yaw_speed', 'attack_after_s', 'patrol_interval_s'):
            cfg[key] = preset[key]
        cfg['measured'] = raw['measured'] is True and preset['measured'] is True
        cfg['pushrod_mode'] = preset.get('pushrod_mode', 'continuous')
        cfg['pushrod_spacing'] = preset.get('pushrod_spacing', 0.)
        cfg['pushrod_width'] = preset.get('pushrod_width', 0.)
        if (cfg['side_rod_length'] < 0 or cfg['body_radius'] < raw['body_radius']
                or (cfg['pushrod_mode'] == 'dual_centerline' and cfg['side_rod_length'] == 0)):
            raise ValueError('Check the two side rods and the complete swept radius')
        # One continuous contact face, with two symmetric, collinear extensions.
        if cfg['pushrod_mode'] != 'dual_centerline':
            cfg['bar_width'] += 2*cfg['side_rod_length']
    if cfg['pushrod_mode'] == 'dual_centerline':
        if not (.01 <= cfg['pushrod_spacing'] <= .12 and .006 <= cfg['pushrod_width'] <= .04):
            raise ValueError('Check dual centerline pushrod spacing and width')
        cfg['pushrod_offsets'] = (-cfg['pushrod_spacing']/2, cfg['pushrod_spacing']/2)
    else:
        cfg['pushrod_offsets'] = (0.,)
    if not (0 < cfg['confidence'] <= 1 and 0 <= cfg['own_weight'] <= 1
            and .01 <= cfg['wheel_x'] <= cfg['bar_x'] <= .30
            and .06 <= cfg['bar_width'] <= .30
            and math.hypot(cfg['bar_x'], cfg['bar_width']/2) <= cfg['body_radius'] <= .32
            and .02 <= cfg['clearance'] <= .15
            and .005 <= cfg['edge_margin'] < cfg['bar_width']/2
            and .02 <= cfg['piece_radius'] <= .05 and .005 <= cfg['piece_height'] <= .04
            and .05 <= cfg['push_speed'] <= (.40 if race else .25)
            and cfg['push_speed'] <= cfg['travel_speed'] <= (.70 if race else .30)
            and cfg['capture_speed'] <= (.19 if race else .25)
            and .04 <= cfg['capture_speed'] <= cfg['push_speed'] and .12 <= cfg['max_frame_age'] <= .8
            and type(cfg['attack_enabled']) is bool and type(cfg['patrol_enabled']) is bool
            and 0 <= cfg['attack_after_s'] <= 120 and 5 <= cfg['patrol_interval_s'] <= 120
            and type(cfg['attack_remaining']) is int and 0 <= cfg['attack_remaining'] <= 32
            and 3 <= cfg['attack_cooldown_s'] <= 120 and 0 <= cfg['clear_friendly_cost'] <= 1
            and .4 <= cfg['yield_s'] <= 3.
            and .1 <= cfg['yaw_speed'] <= (1.8 if race else .7) and 0 < cfg['seconds'] <= 120):
        raise ValueError('Check settings.json, including the swept radius of both bar ends')
    return cfg


def board_points(near_x, left=0.):
    # Row 0 is at the far end, col 0 on the car's left. Origin of the tape
    # measure is the wheel axle, NOT the first inner corner or the paper edge.
    return np.float32([(near_x+(6-j)*SQUARE, left+(4-i)*SQUARE, 0.)
                       for j in range(6) for i in range(9)])


def _floor_region(gray):
    """Locate a dense group of corners without assuming the board's position."""
    h, w = gray.shape
    small = cv2.resize(gray, (640, 360), interpolation=cv2.INTER_AREA)
    features = cv2.goodFeaturesToTrack(small, 100, .05, 3)
    if features is None or len(features) < 12:
        return None
    xy = features.reshape(-1, 2)
    # A flat, distant checkerboard is much wider than it is high.
    delta = np.abs(xy[:, None] - xy[None, :])
    nearby = (delta[:, :, 0] < 60) & (delta[:, :, 1] < 22)
    cluster = nearby[nearby.sum(axis=1).argmax()]
    x, y = np.median(xy[cluster], axis=0) * (w/640., h/360.)
    return (max(0, round(x-w*.18)), max(0, round(y-h*.11)),
            min(w, round(x+w*.18)), min(h, round(y+h*.11)))


def _search_board(gray, region, size, top_margin=0):
    x, y, right, bottom = region
    crop = gray[y:bottom, x:right]
    small = cv2.resize(crop, size, interpolation=cv2.INTER_AREA)
    if top_margin:
        # Only replace the missing white paper margin on the search image.
        # Refinement and measurements always use the original photo.
        small = cv2.copyMakeBorder(small, top_margin, 0, 0, 0, cv2.BORDER_CONSTANT, value=255)
    ok, points = cv2.findChessboardCorners(small, PATTERN)
    if not ok:
        return None
    if top_margin:
        points[..., 1] -= top_margin
        if points[..., 1].min() < 1:
            return None
    # Invert resize at pixel centres. Only the initial search uses the proxy.
    points += .5
    points *= ((right-x)/size[0], (bottom-y)/size[1])
    points += (x-.5, y-.5)
    p = points.reshape(6, 9, 2)
    space = min(np.linalg.norm(np.diff(p, axis=a), axis=2).min() for a in (0, 1))
    shallow = space < 5
    if shallow:
        # Keep the original vertical interpolation for shallow views where
        # even a 5x5 refinement window would include adjacent rows.
        gray = cv2.resize(crop, None, fx=1, fy=3, interpolation=cv2.INTER_CUBIC)
        points -= (x, y)
        p[..., 1] = (p[..., 1]+.5)*3-.5
        space = min(np.linalg.norm(np.diff(p, axis=a), axis=2).min() for a in (0, 1))
        if space < 4:
            return None
    win = min(7, max(2, int(space*.4)))
    cv2.cornerSubPix(gray, points, (win, win), (-1, -1),
                     (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 35, .001))
    if shallow:
        p[..., 1] = (p[..., 1]+.5)/3-.5
        points += (x, y)
    if p[0, :, 1].mean() > p[-1, :, 1].mean():
        p = p[::-1]
    if p[:, 0, 0].mean() > p[:, -1, 0].mean():
        p = p[:, ::-1]
    return p.reshape(-1, 2).copy()


def corners(frame, stretch=True):
    """Bound the expensive OpenCV search, then refine all 54 points at native resolution."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
    h, w = gray.shape
    if stretch:
        # Stretch just the likely floor patch. A failed full-size search on
        # a 1920x3240 image can stall the Nano for over a minute.
        region = _floor_region(gray)
        if region is not None:
            # At 70–80 cm the frame edge can cut off the top of the
            # search margin. Avoid over-stretching this shorter crop.
            top_crop = region[1] == 0
            points = _search_board(gray, region, (384, 288) if top_crop else (288, 384))
            if points is None and top_crop:
                points = _search_board(gray, region, (384, 272), top_margin=16)
            if points is not None:
                return points
    # Full field for handheld views, close boards and missed floor regions.
    scale = min(1., 384./max(h, w))
    size = (384, 288) if stretch else (round(w*scale), round(h*scale))
    return _search_board(gray, (0, 0, w, h), size)


def intrinsics(samples, size):
    unique = []
    for p in samples:
        if all(not views_similar(p, q, size) for q in unique):
            unique.append(p)
    if len(unique) < CALIBRATION_MIN_VIEWS:
        raise ValueError('Need >=%d usable views, have %d.' % (CALIBRATION_MIN_VIEWS, len(unique)))
    pts = np.array(unique).reshape(-1, 2)
    if np.any(np.ptp(pts, axis=0) < np.array(size)*CALIBRATION_COVERAGE):
        raise ValueError('Move the board through a little more of the image')
    world = board_points(0)
    rms, k, dist, r, t = cv2.calibrateCamera([world]*len(unique), unique, tuple(size), None, None)
    # Repeated fronto-parallel views do not constrain focal length reliably.
    normals = np.array([cv2.Rodrigues(a)[0][:, 2] for a in r])
    normals *= np.sign(normals[:, 2:3])
    if np.max(np.ptp(normals[:, :2], axis=0)) < CALIBRATION_TILT_SPAN:
        raise ValueError('Show at least a small tilt change')
    if not (0 <= rms < CALIBRATION_RMS_MAX and .5 < k[0, 0]/k[1, 1] < 2.0
            and .2*size[0] < k[0, 0] < 3*size[0] and np.isfinite(dist).all()
            and np.all(np.abs(k[:2, 2]/size-.5) < .35)):
        raise ValueError('Unreliable intrinsics, RMS %.3f px. Retake views.' % rms)
    return dict(size=list(size), K=k.tolist(), dist=dist.ravel().tolist(),
                views=len(unique), intrinsic_rms=rms)


class Camera:
    def __init__(self, data):
        self.k = np.array(data['K'], dtype=float)
        self.d = np.array(data['dist'], dtype=float)
        self.size = tuple(data['size'])
        self.rvec = np.array(data['rvec'], dtype=float).reshape(3)
        self.t = np.array(data['tvec'], dtype=float).reshape(3)
        self.r = cv2.Rodrigues(self.rvec)[0]
        self.center = -self.r.T.dot(self.t)
        if not (.04 < self.center[2] < .50 and self.r[2, 0] > .1 and self.r[2, 2] < -.04
                and self.r[0, 1] < -.65 and np.linalg.norm(self.center[:2]) < .40):
            raise ValueError('Implausible camera mount. Check orientation, scale and reference edge.')

    def project(self, xyz):
        return cv2.projectPoints(np.asarray(xyz, dtype=float), self.rvec, self.t,
                                 self.k, self.d)[0].reshape(-1, 2)

    def plane(self, uv, height=0.):
        rays = cv2.undistortPoints(np.asarray(uv, dtype=float).reshape(-1, 1, 2),
                                   self.k, self.d).reshape(-1, 2)
        rays = np.column_stack((rays, np.ones(len(rays)))).dot(self.r)
        if not np.all(rays[:, 2] < -.025) or height >= self.center[2]:
            raise ValueError('Ray misses floor')
        return self.center[:2] + rays[:, :2]*((height-self.center[2])/rays[:, 2:3])

    def box_xy(self, box, cfg):
        return self.boxes_xy([box], cfg)[0]

    def boxes_xy(self, boxes, cfg):
        """Batched cylinder fit shared by synthetic and real detector boxes."""
        results = [None]*len(boxes)
        if not len(boxes):
            return results
        bounds = np.array(boxes, dtype=float).reshape(-1, 2, 2)
        lo, hi = bounds[:, 0], bounds[:, 1]
        valid = ((lo >= 2) & (hi < np.array(self.size)-2) & (hi-lo >= 6)).all(axis=1)
        h, r = cfg['piece_height'], cfg['piece_radius']
        if h >= self.center[2]:
            return results
        a = np.arange(32)*math.pi/16
        rim = np.column_stack((np.tile(r*np.cos(a), 2), np.tile(r*np.sin(a), 2),
                               np.repeat([0., h], len(a))))
        uv = (lo+hi)/2
        # Isolate rays above the horizon, so one invalid box cannot spoil a frame.
        def intersect(pixels):
            rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), self.k, self.d).reshape(-1, 2)
            rays = np.column_stack((rays, np.ones(len(rays)))).dot(self.r)
            valid[:] &= rays[:, 2] < -.025
            return self.center[:2]+rays[:, :2]*((h/2-self.center[2])/np.minimum(-.025, rays[:, 2:3]))

        xy = intersect(uv)
        for _ in range(3):
            center = np.column_stack((xy, np.zeros(len(xy))))
            xyz = (center[:, None]+rim).reshape(-1, 3)
            pixels = self.project(xyz).reshape(len(xy), len(rim), 2)
            error = uv-(pixels.min(axis=1)+pixels.max(axis=1))/2
            mid = self.project(center+[0., 0., h/2])
            xy = intersect(mid+error)
        ratio = (hi-lo)/np.maximum(np.ptp(pixels, axis=1), 1.)
        valid &= ((ratio > .57) & (ratio < 1.55)).all(axis=1) & (xy[:, 0] > .08) & (xy[:, 0] < 3)
        for i in np.flatnonzero(valid):
            results[i] = tuple(map(float, xy[i]))
        return results


def fit_mount(intr, samples, wheel, gap, left=0.):
    world = board_points(wheel+gap, left)
    uv = np.median(samples, axis=0)
    if np.max(np.linalg.norm(samples-uv, axis=2)) > 8:
        raise ValueError('Board/camera moved between frames')
    ok, r, t = cv2.solvePnP(world, uv, np.array(intr['K']), np.array(intr['dist']))
    if not ok:
        raise ValueError('PnP failed')
    result = dict(intr, rvec=r.ravel().tolist(), tvec=t.ravel().tolist(),
                  wheel_x=wheel, gap=gap, left=left, checks=[])
    cam = Camera(result)
    rms = float(np.sqrt(np.mean(np.sum((cam.project(world)-uv)**2, axis=1))))
    if not 0 <= rms < MOUNT_RMS_MAX:
        raise ValueError('Mount RMS %.3f px too large' % rms)
    result.update(center=cam.center.tolist(), mount_rms=rms,
                  down_deg=math.degrees(math.asin(-cam.r[2, 2])))
    return result
