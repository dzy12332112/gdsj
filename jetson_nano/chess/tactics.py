"""Confidence comes from fresh camera observations, never from the simulator score."""
import math

from strategy import (Plan, add, angle, clear, deposited, dist, in_goal, local, mirror,
                      other, route, sub, unit, wall)


class GoalBook:
    """Small map of confirmed deposits. Estimates are conservative for unseen goals."""
    def __init__(self, team, cfg):
        self.team, self.cfg = team, cfg
        self.locked = []
        self.missed = []
        self.trigger = None
        self.opponent_goal_count = 0

    @property
    def remaining(self):
        return max(0, 32-len(self.locked))

    def should_attack(self, elapsed, remaining_time=None):
        cfg = self.cfg
        if not cfg['attack_enabled']:
            return False
        if remaining_time is None:
            remaining_time = cfg['seconds']-elapsed
        if remaining_time <= cfg.get('clear_last_s', 10):
            self.trigger = 'last_chance'
            return True
        # A side owns at most 16 discs in this match. Treat the configured
        # threshold as reached at the cap so the majority trigger is usable.
        if self.opponent_goal_count >= cfg.get('clear_opponent_threshold', 16):
            self.trigger = 'opponent_majority'
            return True
        if not self.trigger:
            if self.remaining <= cfg['attack_remaining']:
                self.trigger = 'remaining'
            elif elapsed >= cfg['attack_after_s']:
                self.trigger = 'time'
        return bool(self.trigger)

    def update(self, pieces, pose, near, far, inspect=False):
        r = self.cfg['piece_radius']
        enemy = other(self.team)
        self.opponent_goal_count = sum(
            p.color == enemy and in_goal(p.xy, enemy, r) for p in pieces)
        old = list(zip(self.locked, self.missed))
        self.locked, self.missed = [], []
        for p in pieces:
            options = [(dist(p.xy, q.xy), i) for i, (q, _) in enumerate(old)
                       if q.color == p.color and dist(p.xy, q.xy) < .046]
            if options:
                _, i = min(options)
                old.pop(i)
            if deposited(p.xy, r):
                self.locked.append(p)
                self.missed.append(0)
        for p, misses in old:
            x, y = local(p.xy, pose)
            # Two independent stationary checks with the point well inside
            # the frustum before forgetting a missing deposit.
            if inspect and near+.025 < x < far-.025 and abs(y) < .55*x-.04:
                misses += 1
            if misses < 2:
                self.locked.append(p)
                self.missed.append(misses)

    def obstacles(self, pieces):
        return list(pieces)+[p for p in self.locked if all(dist(q.xy, p.xy) > .045 for q in pieces)]

    def invalidate(self, target):
        # After contact the old location is unknown. Do not assume a successful clearance.
        for i, p in enumerate(self.locked):
            if p.color == target.color and dist(p.xy, target.xy) < .045:
                self.locked.pop(i)
                self.missed.pop(i)
                break

    def threatened(self, pieces):
        r = self.cfg['piece_radius']
        # A partially displaced disc is still worth recovering.
        return [p for p in pieces if p.color == self.team and not deposited(p.xy, r)
                and .05 < mirror(p.xy, self.team)[0] <= .65 and .51 <= p.xy[1] <= 1.49]


def authorized_clear(plan, p, team, cfg):
    """Only the current, colour-matched row inside the opposing goal may be disturbed."""
    return (plan.task == 'clear' and in_goal(p.xy, other(team), cfg['piece_radius'])
            and any(q.color == p.color and dist(p.xy, q.xy) < .045 for q in plan.group))


def sweep_goal(pose, pieces, team, cfg, standoff, reserve, original, task):
    """Sweep a confirmed row across a side line, inwards for a recovery."""
    rescue = task == 'recover'
    target = team if rescue else other(team)
    r = cfg['piece_radius']
    margin = cfg['body_radius']+cfg['clearance']
    span = cfg.get('capture_half', cfg['bar_width']/2-cfg['edge_margin'])
    if rescue:
        eligible = [p for p in pieces if p.color == team and not deposited(p.xy, r)
                    and .30 <= abs(p.xy[1]-1.) <= .45 and mirror(p.xy, team)[0] < .4]
    else:
        eligible = [p for p in pieces if in_goal(p.xy, target, r)]
        if not any(p.color == target for p in eligible):
            return None
    best, score = None, -float('inf')
    for x in (.30, .28, .27, .32, .35, .38, .26):
        axis = mirror((x, 1.), target)[0]
        aligned = [p for p in eligible if abs(p.xy[0]-axis) <= span]
        if not aligned:
            continue
        for sign in (-1, 1):
            group = tuple(sorted((p for p in aligned if not rescue or sign*(p.xy[1]-1.) < 0),
                                 key=lambda p: sign*p.xy[1]))
            if not group:
                continue
            own = sum(p.color == team for p in group)
            benefit = len(group) if rescue else len(group)-own-cfg['clear_friendly_cost']*own
            if benefit <= 0:
                continue
            if original and not rescue and not any(
                    p.color == target and q.color == target and dist(p.xy, q.xy) < .045
                    for p in group for q in original.group):
                continue
            yaw = sign*math.pi/2
            offset = min(standoff, max(.38, standoff-.04)) if rescue else standoff
            stage = axis, group[0].xy[1]-sign*offset
            lag = cfg['bar_x']-cfg['wing_root_x'] if cfg.get('pushrod_mode') == 'side_wings' else 0.
            aim = axis, 1.+sign*((-.12 if rescue else .36)+lag)
            if rescue and not all(in_goal((p.xy[0], aim[1]), team, r) for p in group):
                continue
            stop = axis, aim[1]-sign*(cfg['bar_x']+r)
            if min(wall(stage), wall(stop)) < margin:
                continue
            if original and (abs(angle(original.yaw-yaw)) > .06 or dist(pose, stage) > .055
                             or dist(original.group[0].xy, group[0].xy) > .04):
                continue
            others = list(reserve)+[p.xy for p in pieces if p not in group]
            if (not clear(stage, stop, others, cfg['body_radius']+r+.012)
                    or not clear(stage, aim, others, cfg['bar_width']/2+r+.02)):
                continue
            # Leave room for a column of discs ejected beyond the line.
            tip = (axis, aim[1]+sign*min(.58, 2*r*(len(group)-1)))
            if not clear(aim, tip, others, cfg['bar_width']/2+r+.02):
                continue
            path = route(pose[:2], stage, [p.xy for p in pieces]+list(reserve), cfg)
            if not path:
                continue
            cost = sum(dist(a, b) for a, b in zip([pose]+path, path))
            value = benefit-.3*cost-.12*abs(angle(yaw-pose[2]))-.3*dist(stage, stop)
            if not rescue:
                value -= 2.*max(0., margin+.03-wall(stage))
            if value > score:
                best = Plan(group, own, aim, stage, stop, yaw,
                            benefit, path, 0, group, task)
                score = value
    return best


def special_plan(pose, pieces, team, cfg, standoff, task, reserve=(), original=None):
    """Push across a side line, since there is rarely space behind a goal near its wall."""
    if task not in ('clear', 'recover'):
        raise ValueError('Unknown tactical action')
    if cfg.get('race') or task == 'clear':
        row = sweep_goal(pose, pieces, team, cfg, standoff, reserve, original, task)
        if row or (task == 'clear' and cfg.get('race')):
            return row
    target_team = other(team) if task == 'clear' else team
    r, radius = cfg['piece_radius'], cfg['body_radius']
    margin = radius+cfg['clearance']
    opts = []
    for p in pieces:
        if p.color != target_team:
            continue
        if original and dist(original.group[0].xy, p.xy) > .035:
            continue
        x, y = mirror(p.xy, target_team)
        if task == 'clear':
            if not in_goal(p.xy, target_team, r):
                continue
            destinations = [(x+delta, edge) for edge in (.64, 1.36) for delta in (0., -.04, .045)]
        else:
            if deposited(p.xy, r) or not (.05 < x <= .65 and .51 <= y <= 1.49):
                continue
            destinations = [(gx, min(1.18, max(.82, y))) for gx in (.27, .20, x)]
            destinations += [(.29, 1.)]
        if original:
            # Re-centre the same line on the new observation. Avoid flipping
            # to the opposite side of the goal on centimetre-scale pose drift.
            dest = add(original.aim, sub(p.xy, original.group[0].xy))
            destinations = [mirror(dest, target_team)]+destinations
        for dest in destinations:
            aim = mirror(dest, target_team)
            if wall(aim) < r+.02 or dist(aim, p.xy) < .06:
                continue
            if task == 'recover' and not in_goal(aim, team, r+.04):
                continue
            if task == 'clear' and .66 < aim[1] < 1.34:
                continue
            yaw = math.atan2(aim[1]-p.xy[1], aim[0]-p.xy[0])
            stage = add(p.xy, unit(yaw), -standoff)
            stop = add(aim, unit(yaw), -cfg['bar_x']-r)
            if min(wall(stage), wall(stop)) < margin:
                continue
            if original and (abs(angle(yaw-original.yaw)) > .09 or dist(stage, pose) > .055):
                continue
            # Never clear a friendly piece, or disturb other deposits on the way.
            others = [q.xy for q in pieces if q != p]
            if not clear(stage, stop, others+list(reserve), radius+r+.012):
                continue
            if not clear(p.xy, aim, others+list(reserve), 2*r+.013):
                continue
            path = route(pose[:2], stage, others+[p.xy]+list(reserve), cfg)
            if not path:
                continue
            cost = sum(dist(a, b) for a, b in zip([pose]+path, path))
            cost += dist(stage, stop)+.15*abs(angle(yaw-pose[2]))
            opts.append((cost, Plan((p,), int(task == 'recover'), aim, stage, stop, yaw,
                                    1., path, 0, (p,), task)))
    return min(opts, key=lambda row: row[0])[1] if opts else None
