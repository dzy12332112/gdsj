"""Time-aligned camera observations and lateral feedback in the push frame."""
from collections import namedtuple
import math

from strategy import Piece, add, angle, dist, dot, local, sub, to_map, unit, wall


class Halt(RuntimeError):
    pass


class AmbiguousView(Halt):
    """Conflicting tracks must be discarded together before re-observing."""


class LostTarget(Exception):
    """Recoverable by stopping and taking a new, independent observation."""


View = namedtuple('View', 'stamp pose pieces boxes')


def interpolate(history, stamp):
    """Interpolate base pose at the frame time, never across a long gap."""
    for (t0, a), (t1, b) in zip(history, history[1:]):
        if t0 <= stamp <= t1 and 0 < t1-t0 <= .15:
            ratio = (stamp-t0)/(t1-t0)
            return (a[0]+ratio*(b[0]-a[0]), a[1]+ratio*(b[1]-a[1]),
                    a[2]+ratio*angle(b[2]-a[2]))
    return None


def map_pieces(view, cfg):
    if not view:
        return []
    result = []
    for p in view.pieces:
        xy = to_map(p.xy, view.pose)
        if wall(xy) > cfg['piece_radius']:
            result.append(Piece(xy, p.color))
    return result


def consensus(frames):
    """One vote per image, require matching colour in two independent frames."""
    tracks = []
    for pieces in frames:
        taken = set()
        for piece in pieces:
            options = [(dist(t[-1].xy, piece.xy), i) for i, t in enumerate(tracks)
                       if t[-1].color == piece.color and i not in taken]
            d, i = min(options or [(float('inf'), -1)])
            if d > .027:
                i = len(tracks)
                tracks.append([])
            tracks[i].append(piece)
            taken.add(i)
    stable = []
    for group in tracks:
        if len(group) < 2:
            continue
        xy = tuple(sum(p.xy[k] for p in group)/len(group) for k in (0, 1))
        if any(dist(p.xy, xy) < .041 for p in stable):
            raise AmbiguousView('Ambiguous overlapping detections')
        stable.append(Piece(xy, group[0].color))
    if len(stable) > 32:
        raise Halt('More than 32 pieces, check detections')
    return stable


def clip(value, limit):
    return max(-limit, min(value, limit))


def row_matches(refs, observed):
    """Support one unambiguous lead, or a common displacement of two nearby row members."""
    if not refs or not observed:
        return False
    used, offsets = set(), []
    for k, ref in enumerate(refs):
        options = sorted((dist(ref.xy, q.xy), i) for i, q in enumerate(observed)
                         if i not in used and q.color == ref.color)
        if not options or options[0][0] > (.047 if not k else .037):
            continue
        if len(options) > 1 and options[1][0]-options[0][0] < .009:
            continue
        if not k:
            return True
        i = options[0][1]
        used.add(i)
        offset = sub(observed[i].xy, ref.xy)
        if any(dist(offset, prior) < .023 for prior in offsets):
            return True
        offsets.append(offset)
    return False


class Guidance:
    """Track the chosen contact line, not the centroid of everything in view."""
    def __init__(self, plan, cfg, near, enabled=True):
        self.cfg, self.near, self.plan = cfg, near, plan
        self.enabled = enabled
        self.u = unit(plan.yaw)
        self.n = -self.u[1], self.u[0]
        self.shift = self.forward = 0.
        self.stamp = self.last_lock = self.missing = None
        self.updates = 0
        self.confirmed = False
        self.mode = 'acquire'
        self.frames = []

    def sample(self, frame, now):
        """Keep only recent, individually time-aligned views of the final approach."""
        if not self.enabled or frame is None or not 0 <= now-frame.stamp <= self.cfg['max_frame_age']:
            return
        if self.frames and frame.stamp <= self.frames[-1].stamp:
            return
        if dist(frame.pose, self.plan.stage) > .15 or abs(angle(frame.pose[2]-self.plan.yaw)) > .20:
            return
        self.frames = self.frames[-2:]+[frame]

    def moving_observation(self, now):
        frames = [v for v in self.frames if 0 <= now-v.stamp <= min(.55, self.cfg['max_frame_age'])]
        if len(frames) < 2 or now-frames[-1].stamp > .30:
            return []
        mapped = [map_pieces(v, self.cfg) for v in frames]
        if not row_matches(self.plan.group, mapped[-1]):
            return []
        try:
            stable = consensus(mapped)
        except AmbiguousView:
            # Request the independent stationary confirmation in Match.confirm.
            return []
        return stable if row_matches(self.plan.group, stable) else []

    def update(self, frame, pose, now, phase):
        if not self.enabled:
            self.mode = 'map'
            return
        if frame is None or not 0 <= now-frame.stamp <= self.cfg['max_frame_age']:
            raise Halt('Camera inference stale')
        if self.stamp == frame.stamp:
            return
        self.stamp = frame.stamp
        if phase == 'approach':
            self.sample(frame, now)
        first = self.plan.group[0]
        # Match around the most recent visual correction, not around an
        # increasingly stale map point. Never jump a disc width on a dropout.
        offset = add((self.u[0]*self.forward, self.u[1]*self.forward), self.n, self.shift)
        tracked = self.last_lock is not None and frame.stamp-self.last_lock < .50
        expected = local(add(first.xy, offset), frame.pose)
        # Maintain the original per-disc lateral offsets in a multi-disc lane.
        # Do not snap to a different colour, to a distant neighbour or to
        # a moving disc already behind the near field.
        rows, longitudinal = [], []
        visible_first = expected[0] >= self.near+.012 and abs(expected[1]) < .15
        first_seen = False
        used = set()
        for ref in self.plan.group:
            x, y = local(add(ref.xy, offset), frame.pose)
            if x < self.near-.015 or abs(y) > .45:
                continue
            options = sorted((dist(p.xy, (x, y)), i) for i, p in enumerate(frame.pieces)
                             if p.color == ref.color and i not in used)
            if not options or options[0][0] > (.031 if tracked else .047):
                continue
            if len(options) > 1 and options[1][0]-options[0][0] < .009:
                continue
            _, idx = options[0]
            used.add(idx)
            measured = frame.pieces[idx]
            point = to_map(measured.xy, frame.pose)
            err = dot(sub(point, ref.xy), self.n)
            rows.append(err)
            longitudinal.append(dot(sub(point, ref.xy), self.u))
            if ref == first:
                first_seen = True
                self.confirmed = True
        # Do not rely on a single neighbour when the original lead is hidden.
        row_seen = (self.plan.task == 'score' and len(rows) >= 2 and
                    any(math.hypot(rows[i]-rows[j], longitudinal[i]-longitudinal[j]) < .023
                        for i in range(len(rows)) for j in range(i)))
        if row_seen:
            self.confirmed = True
        if phase in ('align', 'push') and visible_first and not (first_seen or row_seen):
            self.missing = self.missing if self.missing is not None else frame.stamp
            if frame.stamp-self.missing > .38:
                raise LostTarget('Lost the lead disc while it should be visible')
        else:
            self.missing = None
        if rows:
            # Robust consensus for several discs, closest confirmed disc gets
            # extra influence. Clamp cross-track corrections to a small lane.
            error = sorted(rows)[len(rows)//2]
            if first_seen:
                error = .65*rows[0]+.35*error
            self.forward += clip(sorted(longitudinal)[len(longitudinal)//2]-self.forward, .010)*.60
            self.forward = clip(self.forward, .025)
            self.shift += clip(error-self.shift, .016)*.76
            self.shift = clip(self.shift, .038 if phase == 'push' else .023)
            self.last_lock = frame.stamp
            self.updates += 1
            self.mode = 'camera'
        elif expected[0] < self.near+.012 and phase == 'push':
            self.mode = 'blind'
        else:
            self.mode = 'lost'
        if phase == 'push' and expected[0] > self.near+.012 and not self.confirmed:
            raise LostTarget('No confirmed contact target')

    def command(self, pose, cmd, phase):
        if phase != 'push':
            return cmd
        plan = self.plan
        target = self.shift
        # Once the group drops below the camera's near edge, hold the last
        # observed line, fading gently to the goal centre near the stop.
        left = dot(sub(plan.stop, pose), self.u)
        target *= min(1., max(0., left/.50))
        cross = dot(sub(pose, plan.stage), self.n)
        offset = target-cross
        policy = self.cfg.get('rival_policy')
        max_cross = .14 if policy == 'aggressive' else .095 if policy == 'balanced' else .046
        if abs(offset) > max_cross:
            raise Halt('Excessive cross-track error')
        yaw_error = angle(self.heading(plan.yaw)-pose[2])
        if self.missing is not None:
            return (0., 0., 0.)
        gain = 3.0 if self.cfg.get('race') else 1.65
        v = min(self.cfg['push_speed'], max(.055, left*gain))
        # Slow before contact or when the bar is not centred.
        x = local(plan.group[0].xy, pose)[0]+self.forward
        face = self.cfg['bar_x']
        if self.cfg.get('pushrod_mode') == 'side_wings':
            # Allow the outer discs to seat along the sloped chassis before
            # accelerating. The nose may have touched the centre disc earlier.
            face = self.cfg['wing_root_x']
        if x >= face+self.cfg['piece_radius']-.025:
            v = min(v, self.cfg['capture_speed'])
        if abs(offset) > .016 or abs(yaw_error) > .05:
            v = min(v, .05)
        side = clip(7.5*offset, .105) if self.cfg.get('race') else clip(5.5*offset, .072)
        c, s = unit(yaw_error)
        gain = min(1., self.cfg['push_speed']/math.hypot(v, side))
        return ((v*c-side*s)*gain, (v*s+side*c)*gain,
                clip(3.2*yaw_error, self.cfg['yaw_speed']) if abs(yaw_error) > .008 else 0.)

    def waypoint(self, xy, phase):
        if self.enabled and phase in ('approach', 'align') and dist(xy, self.plan.stage) < .001:
            return add(add(xy, self.n, self.shift), self.u, self.forward)
        return xy

    def heading(self, yaw):
        # Rotate the corrected line back towards the goal.
        return yaw-clip(math.atan2(self.shift, max(.8, dist(self.plan.aim, self.plan.stage))), .035)
