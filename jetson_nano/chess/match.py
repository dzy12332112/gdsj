"""Shared match sequence and closed-loop motion for simulated and ROS vehicles."""
import math
from strategy import (CENTER, WING_RETURN_STANDOFF, add, angle, candidates, choose, clear, dist, dot,
                      local, mirror, other, rank, route, sub, unit, wall,
                      distance_to_segment, deposited, passing_lane)
from servo import AmbiguousView, Guidance, Halt, LostTarget, map_pieces, row_matches
from tactics import GoalBook, authorized_clear, special_plan


class RouteOccupied(LostTarget):
    """The laser saw another vehicle or obstacle in the planned corridor."""


class CollisionRecovery(LostTarget):
    """The rival contact invalidated the current leg and needs a fresh plan."""


def rival_attack_enabled(cfg):
    """Return true when the physics may resolve a vehicle contact."""
    return (cfg.get('rival_policy') == 'aggressive'
            or cfg.get('collision_mode') == 'push_through')


def aggressive_rival(cfg):
    """Return true when all rival yielding is disabled."""
    return cfg.get('rival_policy') == 'aggressive'


def contact_allowed(cfg, phase):
    """Allow contact on the active push line in the balanced policy."""
    return aggressive_rival(cfg) or (rival_attack_enabled(cfg) and phase == 'push')


def bearing(p, q):
    return math.atan2(q[1]-p[1], q[0]-p[0])


def refresh(plan, current, pieces, team, cfg, standoff, lane=False):
    """A second, independent observation is mandatory at the staging point."""
    if not row_matches(plan.group, pieces):
        return None
    valid = []
    for p in candidates(pieces, team, cfg, standoff, cfg.get('race') and not lane):
        if (abs(angle(p.yaw-plan.yaw)) < .10 and dist(p.stage, current) < .065
                and row_matches(plan.group, p.group)
                and clear(current, p.stage, [q.xy for q in pieces],
                          cfg['body_radius']+cfg['piece_radius']+cfg['clearance'])):
            valid.append(p)
    if not valid:
        return None
    if lane and cfg.get('race'):
        valid = passing_lane(valid, team, cfg)
    elif lane:
        preferred = [p for p in valid if mirror(p.aim, team)[1] <= .91
                     and mirror(p.stage, team)[1] < .83]
        valid = preferred or valid
    ranked = rank(valid, pieces, team, cfg, lambda p: p.value-.035*p.incidental
                  -dist(current, p.stage)-.3*abs(angle(p.yaw-plan.yaw)), 4)
    return ranked[0][1] if ranked else None


def velocity(pose, xy, yaw, speed, turn, pushing=False, fast=False):
    """Map goal to base_link velocity, saturating the norm of the translation."""
    err = angle(yaw-pose[2])
    # Heading error is corrected continuously by omega feedback.
    omega = math.copysign(min(turn, abs(err)*(4.8 if fast else 2.6)), err) if abs(err) > .018 else 0.
    x, y = local(xy, pose)
    d = math.hypot(x, y)
    if d < .012:
        return 0., 0., omega
    v = min(speed, max(.055, d*(3.8 if fast else 1.65)))
    return x*v/d, y*v/d, omega


class Match:
    def __init__(self, robot, team, cfg):
        if team not in ('red', 'white'):
            raise ValueError('Unknown team')
        self.robot, self.team, self.cfg = robot, team, cfg
        self.standoff = max(.42, cfg['body_radius']+cfg['clearance']+cfg['piece_radius']+.10,
                            robot.near+.065)
        self.plans = []
        self.book = GoalBook(team, cfg)
        self.last_patrol = -float('inf')
        self.edge_frame = self.edge_hint = [], -float('inf')
        self.looked = False
        self.waiting = False
        self.yielded_at = None
        self.opening_retry = False
        self.last_raid = None
        self.empty_raid = None
        self.clear_priority_announced = False
        self.repositions = 0
        self.search_round = 0
        self.inspected = False
        self.trail = []
        self.centre = self.reserve()
        self.contested = False
        self.events = robot.events = []
        self.deadline = robot.now()+cfg['seconds']

    def event(self, action, detail=''):
        self.events.append((round(self.robot.now(), 2), action, detail))
        if getattr(self.robot, 'driving', False):
            print('Tactic', action, detail, 'remaining estimate', self.book.remaining, flush=True)

    def observe(self, inspect=False):
        robot = self.robot
        for attempt in range(3):
            try:
                pieces = robot.observe()
                break
            except AmbiguousView:
                if attempt == 2 or self.remaining() <= 0:
                    raise
                self.event('recheck')
                robot.settle()
        self.book.update(pieces, robot.pose(), robot.near, robot.far, inspect)
        return pieces

    def contact(self):
        # The real strategy does not use the lidar return to yield to the
        # opponent. Keep the raw return available for diagnostics, while the
        # planner behaves as if the other car is unknown until contact.
        if self.cfg.get('ignore_rival_lidar'):
            return None
        return getattr(self.robot, 'rival', None)

    def remaining(self):
        return self.deadline-self.robot.now()

    def priority_clear(self):
        """Latch the end-game or opponent-majority clearing priority."""
        remaining = self.remaining()
        elapsed = self.cfg['seconds']-remaining
        active = self.book.should_attack(elapsed, remaining)
        if active and self.book.trigger in ('last_chance', 'opponent_majority'):
            if not self.clear_priority_announced:
                self.event('clear_priority', self.book.trigger)
                self.clear_priority_announced = True
            return True
        return False

    def wait_clear(self, goal, separation, guide=None):
        """Yield without abandoning a load in mid-field. Use only fresh laser returns."""
        robot = self.robot
        start = robot.now()
        progress = self.contact()
        limit = min(self.deadline, start+self.cfg['yield_s'])
        while robot.now() < limit:
            robot.step((0., 0., 0.))
            if guide and abs(dot(sub(robot.pose(), guide.plan.stage), guide.n)) > .043:
                # Stop the wait before drift eats the remaining lateral margin.
                # Require a fresh approach rather than resuming a stale line.
                return False
            if robot.now()-start < .24:
                continue
            view = robot.vision()
            if view is None or robot.now()-view.stamp > self.cfg['max_frame_age']:
                raise Halt('Camera inference stale')
            rival = self.contact()
            if not rival or distance_to_segment(rival, robot.pose(), goal) > separation+.025:
                return True
            # A vehicle already backing out needs time to release its row.
            # Extend only for measured movement away, never for a stationary return.
            if progress and (dist(rival, robot.pose())-dist(progress, robot.pose()) > .065 or
                    distance_to_segment(rival, robot.pose(), goal) >
                    distance_to_segment(progress, robot.pose(), goal)+.065):
                progress = rival
                limit = min(self.deadline, start+4.4, robot.now()+self.cfg['yield_s']+.65)
        return False

    def hold_load(self, pose, rival):
        # The car already farther through the middle keeps its line. A
        # consistent tie break prevents two matching controllers both waiting.
        x = mirror(pose, self.team)[0]
        rx = mirror(rival, self.team)[0]
        if not self.plans or x < 1.3:
            return x < 1.83
        return x+rx < 3.+(.05 if self.team == 'red' else -.05)

    def move(self, xy, yaw, phase, guide=None):
        robot, cfg = self.robot, self.cfg
        def fail(message, recover=False):
            if (recover and rival_attack_enabled(cfg) and phase != 'depart'):
                raise CollisionRecovery(message)
            raise Halt(message)
        speed = cfg['push_speed'] if phase in ('push', 'retreat', 'release') else cfg['travel_speed']
        robot.phase = phase
        robot.guide = guide
        robot.begin_leg()
        origin = robot.pose()
        last, stamp, best = origin, robot.now(), float('inf')
        limit = stamp+5.+2.*(dist(origin, xy)/speed+abs(angle(yaw-origin[2]))/cfg['yaw_speed'])
        goal = xy
        last_frame = None
        waited = False
        while True:
            pose = robot.pose()
            now = robot.now()
            if now >= min(self.deadline, limit):
                fail('Time limit during '+phase)
            if dist(last, pose) > .06 or abs(angle(last[2]-pose[2])) > .15:
                # AMCL may correct a map pose in one update. Rebase the closed loop.
                last, stamp, best = pose, now, float('inf')
            if phase != 'depart' and wall(pose) < cfg['body_radius']:
                fail('Wall clearance')
            # Keep measured positions from outside the reserved centre, even
            # when an interrupted push has already been retried mid-lane.
            if phase != 'release':
                buffer = cfg['body_radius']+cfg['clearance']+cfg['piece_radius']+.045
                if all(dist(pose, p) >= buffer for p in self.centre):
                    self.trail = [pose[:2]]
                elif not self.trail or dist(self.trail[-1], pose) >= .07:
                    # Erase loops left by a short reverse and retry. Otherwise
                    # retracing those repeats drives back into the same queue.
                    for j, point in enumerate(self.trail[:-1]):
                        if dist(pose, point) <= .06:
                            del self.trail[j+1:]
                            break
                    self.trail.append(pose[:2])
            last = pose
            view = robot.vision()
            if view is None or not 0 <= now-view.stamp <= cfg['max_frame_age']:
                fail('Camera inference stale')
            if guide is not None:
                before = guide.updates
                guide.update(view, pose, now, phase)
                robot.locks += guide.updates-before
                goal = guide.waypoint(xy, phase)
            rival = self.contact()
            if rival is not None and not contact_allowed(cfg, phase):
                self.contested = True
                separation = 2*cfg['body_radius']+.09
                if (phase not in ('depart', 'search') and dist(pose, rival) < separation+.16
                        and distance_to_segment(rival, pose, goal) < min(separation, dist(pose, rival)-.002)):
                    self.event('yield', phase)
                    if (not waited and (phase in ('retreat', 'release') or
                            (phase == 'push' and cfg.get('race') and self.hold_load(pose, rival)))):
                        waited = True
                        if self.wait_clear(goal, separation, guide if phase == 'push' else None):
                            stamp = robot.now()
                            limit += stamp-now
                            continue
                    if phase in ('retreat', 'release'):
                        raise RouteOccupied('Obstacle behind vehicle')
                    raise RouteOccupied('Moving obstacle on route')
            if phase in ('approach', 'bypass', 'observe', 'raid', 'release') and view.stamp != last_frame:
                last_frame = view.stamp
                remaining = dist(pose, goal)
                tip = add(pose, sub(goal, pose), min(1., .40/max(.001, remaining)))
                margin = cfg['body_radius']+cfg['piece_radius']+.018
                if not clear(pose, tip, [p.xy for p in map_pieces(view, cfg)], margin):
                    raise LostTarget('New piece in approach path')
            if phase == 'push' and guide and view.stamp != last_frame:
                last_frame = view.stamp
                self.glance(view, guide.plan)
                protected = [p for p in map_pieces(view, cfg) if deposited(p.xy, cfg['piece_radius'])]
                for p in self.book.locked+protected:
                    if authorized_clear(guide.plan, p, self.team, cfg):
                        continue
                    if (distance_to_segment(p.xy, pose, goal) < cfg['body_radius']+cfg['piece_radius']
                            or distance_to_segment(p.xy, pose, guide.plan.aim) < 2*cfg['piece_radius']+.018):
                        raise LostTarget('Protected piece on push line')
            if phase == 'push':
                n = (-math.sin(yaw), math.cos(yaw))
                line_limit = (.14 if aggressive_rival(cfg) else
                              .095 if rival_attack_enabled(cfg) else .052)
                if abs(dot(sub(pose, xy), n)) > line_limit:
                    # Cross-track error is corrected by the next velocity command.
                    pass
                if dot(sub(xy, pose), unit(yaw)) <= .012:
                    break
            effort = dist(pose, goal)+.18*abs(angle(yaw-pose[2]))
            if effort < best-.005:
                stamp, best = now, effort
            if now-stamp > 1.3:
                # Keep the closed loop alive while the measured pose catches up.
                stamp, best = now, float('inf')
            heading = guide.heading(yaw) if guide else yaw
            try:
                cmd = velocity(pose, goal, heading, speed, cfg['yaw_speed'], phase == 'push', cfg.get('race'))
            except Halt as exc:
                fail(str(exc), recover=phase in ('approach', 'align', 'push', 'retreat', 'release'))
            if guide is not None:
                cmd = guide.command(pose, cmd, phase)
            # The laser corridor only permits translation away from a start
            # wall until the turning envelope and its clearance fit.
            if phase == 'depart' and wall(pose) < cfg['body_radius'] + cfg['clearance']:
                cmd = cmd[:2] + (0.,)
            if not any(cmd):
                if phase in ('align', 'push') and guide and guide.missing is not None:
                    robot.step(cmd)
                    continue
                break
            robot.step(cmd)
        robot.settle()
        actual = robot.pose()
        # Do not terminate on residual stop error. The next leg re-plans from the measured pose.

    def recover_collision(self, phase, reason):
        """Break a stale contact without using an opponent position estimate."""
        robot = self.robot
        self.event('collision_recovery', phase+': '+str(reason))
        robot.settle()
        self.waiting = False
        self.edge_frame = self.edge_hint = [], -float('inf')
        self.looked = False
        self.trail = []
        pose = robot.pose()
        # An omni base can escape sideways from a head-on contact. Try both
        # sides, then a short reverse. No candidate depends on lidar data.
        candidates = [
            add(pose, unit(pose[2]+math.pi/2), .14),
            add(pose, unit(pose[2]-math.pi/2), .14),
            add(pose, unit(pose[2]), -.12),
        ]
        for target in candidates:
            if wall(target) < self.cfg['body_radius']+self.cfg['clearance']:
                continue
            try:
                self.move(target, pose[2], 'release')
                break
            except LostTarget:
                robot.settle()
        self.observe()

    def start(self):
        robot, team = self.robot, self.team
        initial = robot.pose()
        x, y = mirror(initial[:2], team)
        if not (.06 < x < .25 and .06 < y < .25):
            raise Halt('Check start box, team and map origin')
        exit_pt = mirror((.33, .33), team)
        self.move(exit_pt, initial[2], 'depart')
        # The empty start view gives us no individual coordinates. Approach
        # the perimeter of the rule-defined area, facing inwards to search.
        watch = mirror((1.30, .345), team)
        self.move(watch, bearing(watch, CENTER), 'observe')

    def inspect(self, pieces):
        # First sighting determines where to circle to; all start positions of
        # discs remain unknown. Never cut through the 600 mm placement box.
        if not pieces:
            return False
        observed = [mirror(p.xy, self.team) for p in pieces]
        y = sorted(p[1] for p in observed)[len(observed)//2]
        y = min(1.20, max(.80, y))
        if self.contested:
            y = .715 if self.cfg.get('race') else .79
        behind = max(1.8+self.cfg['body_radius']+self.cfg['clearance']+.08,
                     max(p[0] for p in observed)+self.standoff)
        view = mirror((min(2.35, behind), y), self.team)
        corner = mirror((max(2.13, behind), .35), self.team)
        for point in (corner, view):
            waypoints = route(self.robot.pose()[:2], point, [p.xy for p in pieces], self.cfg)
            if waypoints is None:
                return False
            for wp in waypoints:
                self.move(wp, bearing(wp, CENTER), 'bypass')
        return True

    def glance(self, view, plan):
        """Sample the edge during the homeward sweep. Never request a waypoint here."""
        if not self.cfg['patrol_enabled'] or plan.task != 'score':
            return
        if not .54 <= mirror(view.pose, self.team)[0] <= 1.12:
            return
        if view.stamp-self.last_patrol < self.cfg['patrol_interval_s']:
            return
        seen = [p for p in map_pieces(view, self.cfg)
                if mirror(p.xy, self.team)[0] <= .65 and .51 <= p.xy[1] <= 1.49]
        # Ignore pieces still being swept. A displaced piece outside the bar
        # must be seen in two independent frames at the same floor position.
        margin = self.cfg['bar_width']/2+self.cfg['piece_radius']+.025
        outside = [p for p in self.book.threatened(seen)
                   if distance_to_segment(p.xy, plan.stage, plan.aim) > margin]
        previous, stamp = self.edge_frame
        self.edge_frame = outside, view.stamp
        if not 0 < view.stamp-stamp <= self.cfg['max_frame_age']:
            return
        stable = [p for p in outside if any(dist(p.xy, q.xy) < .027 for q in previous)]
        if stable:
            self.edge_hint = stable, view.stamp
        if not self.looked:
            self.event('glance', round(mirror(view.pose, self.team)[0], 3))
            self.looked = True

    def raid(self, pieces):
        """Observe the opponent's goal before considering a side sweep."""
        robot, cfg = self.robot, self.cfg
        target = other(self.team)
        obstacles = [p.xy for p in self.book.obstacles(pieces)]+self.reserve()
        for offset, y in ((.87, 1.), (.79, .85), (.79, 1.15)):
            dest = mirror((offset, y), target)
            path = route(robot.pose()[:2], dest, obstacles, cfg)
            if path:
                break
        if not path:
            raise LostTarget('No safe path to goal viewpoint')
        for wp in path:
            yaw = bearing(dest, mirror((.20, 1.), target)) if wp == dest else bearing(robot.pose(), wp)
            self.move(wp, yaw, 'raid')
        seen = self.observe(True)
        self.event('raid', len(seen))
        self.move(dest, bearing(dest, mirror((.37, .89), target)), 'search')
        again = self.observe(True)
        return again+[p for p in seen if all(dist(p.xy, q.xy) > .045 for q in again)]

    def reserve(self):
        return [(1.5+dx, 1.+dy) for dx in (-.26, 0., .26) for dy in (-.26, 0., .26)]

    def tactic(self, pieces):
        robot, cfg = self.robot, self.cfg
        x = mirror(robot.pose(), self.team)[0]
        hints, stamp = self.edge_hint
        self.edge_hint = [], -float('inf')
        elapsed = cfg['seconds']-self.remaining()
        forced_clear = self.priority_clear()
        if forced_clear:
            # A priority clear ignores the normal raid cooldown. The vehicle
            # may be anywhere on the board, so first try the visible goal and
            # otherwise drive to the opponent goal for a fresh view.
            self.last_raid = robot.now()
            self.empty_raid = None
            plan = self.special(pieces, 'clear') if x > 1.89 else None
            if not plan:
                pieces = self.raid(pieces)
                plan = self.special(pieces, 'clear')
            if plan:
                return plan, pieces
            self.event('no_clear')
            target = mirror((2.78, 1.), other(self.team))
            self.move(robot.pose()[:2], bearing(robot.pose(), target), 'search')
            return None, self.observe()
        if x < 1.12 and cfg['patrol_enabled']:
            local = list(pieces)
            if 0 <= robot.now()-stamp < 3.5:
                local.extend(p for p in hints if all(dist(p.xy, q.xy) > .045 for q in pieces))
            threats = self.book.threatened(local)
            if threats:
                self.event('threat', len(threats))
                plan = self.special(local, 'recover')
                if plan:
                    self.event('recover', len(plan.group))
                    return plan, pieces
        ready = self.last_raid is None or robot.now()-self.last_raid >= cfg['attack_cooldown_s']
        if (cfg.get('pushrod_mode') == 'side_wings' and self.empty_raid is not None
                and self.last_raid is not None and robot.now()-self.last_raid < 2*cfg['attack_cooldown_s']):
            ready = False
        if (not cfg.get('race') and self.empty_raid is not None and
                dist(robot.pose(), self.empty_raid) < .18):
            ready = False
        aggressive = aggressive_rival(cfg) and cfg.get('aggressive_attack', False)
        # Finish at least one own push before leaving the scoring loop for a
        # raid.  Once a score exists, aggressive mode may raid from either
        # half of the board instead of waiting for the usual far-side gate.
        attack_gate = x > 1.89 or (aggressive and bool(self.plans))
        if aggressive and not self.plans:
            attack_gate = False
        if (self.book.should_attack(elapsed) and ready and
                (attack_gate or (not cfg.get('race') and self.last_raid is None)) and
                self.remaining() > (9 if cfg.get('race') else 21)):
            self.last_raid = robot.now()
            self.event('attack_'+self.book.trigger, self.book.remaining)
            plan = self.special(pieces, 'clear') if x > 1.89 else None
            self.empty_raid = None
            if not plan:
                pieces = self.raid(pieces)
                plan = self.special(pieces, 'clear')
            if plan:
                return plan, pieces
            self.event('no_clear')
            self.empty_raid = robot.pose()[:2]
            self.move(robot.pose()[:2], bearing(robot.pose(), CENTER), 'search')
            return None, self.observe()
        return None, pieces

    def shuttle(self, pieces):
        """Go back around the unknown centre on our own passing side."""
        robot, team, cfg = self.robot, self.team, self.cfg
        obstacles = [p.xy for p in self.book.obstacles(pieces)]+self.reserve()
        self.event('shuttle')
        for point in ((.92, .33), (2.16, .33), (2.16, .71)):
            dest = mirror(point, team)
            path = route(robot.pose()[:2], dest, obstacles, cfg)
            if not path:
                raise LostTarget('Blocked outside lane')
            for wp in path:
                self.move(wp, bearing(wp, CENTER), 'bypass')

    def give_way(self, pieces, reserve):
        """Clear the opponent's path from the staging end, then re-observe."""
        robot, cfg, team = self.robot, self.cfg, self.team
        if aggressive_rival(cfg):
            return False
        rival = self.contact()
        if rival is None or not cfg.get('race') or not self.plans:
            return False
        x, y = mirror(robot.pose(), team)[:2]
        rx, ry = mirror(rival, team)[:2]
        if (x < 2.0 or not (1.02 < rx and .54 < ry < 1.46)
                or y < .43 or y > 1.57
                or (self.yielded_at and dist(rival, self.yielded_at) < .20)):
            return False
        obstacles = reserve+[p.xy for p in self.book.obstacles(pieces)]
        for side in ((.30, 1.70) if y <= 1.18 else (1.70, .30)):
            dest = mirror((max(2.13, min(2.40, x)), side), team)
            path = route(robot.pose()[:2], dest, obstacles, cfg)
            if path:
                break
        if not path:
            return False
        self.yielded_at = rival
        self.event('sidestep')
        for wp in path:
            self.move(wp, bearing(wp, CENTER), 'bypass')
        until = min(self.deadline, robot.now()+cfg['yield_s'])
        while robot.now() < until:
            rival = self.contact()
            if not rival or not .54 < mirror(rival, team)[1] < 1.46:
                break
            robot.step((0., 0., 0.))
            view = robot.vision()
            if view is None or not 0 <= robot.now()-view.stamp <= cfg['max_frame_age']:
                raise Halt('Camera inference stale')
        return True

    def blocker(self):
        if aggressive_rival(self.cfg):
            return None
        rival = self.contact()
        if self.yielded_at and rival and dist(rival, self.yielded_at) < .20:
            return rival
        return None

    def confirm(self, plan, current, guide, distance):
        """Use two matching approach images first. Fall back to a stationary check."""
        robot, cfg = self.robot, self.cfg
        lane = self.contested and not self.plans and not aggressive_rival(cfg)
        if plan.task == 'score' and guide.enabled:
            latest = robot.vision()
            guide.sample(latest, robot.now())
            rolling = guide.moving_observation(robot.now())
            if rolling and latest and guide.frames[-1].stamp == latest.stamp:
                self.book.update(rolling, current, robot.near, robot.far)
                valid = refresh(plan, current, self.book.obstacles(rolling), self.team,
                                cfg, distance, lane)
                if valid:
                    self.event('rolling', len(rolling))
                    return valid
        observed = self.observe()
        if plan.task == 'score':
            return refresh(plan, current, self.book.obstacles(observed), self.team,
                           cfg, distance, lane)
        return self.special(observed, plan.task, plan)

    def special(self, pieces, task, original=None):
        reserve = [p.xy for p in self.book.locked if all(dist(p.xy, q.xy) > .045 for q in pieces)]
        return special_plan(self.robot.pose(), pieces, self.team, self.cfg,
                            self.standoff, task, reserve, original)

    def reposition(self, pieces, reserve):
        """Change viewpoint after a blocked lane; never use an unseen disc as a target."""
        robot, cfg = self.robot, self.cfg
        budget = 8 if cfg.get('race') else 17
        if not cfg.get('race') or self.repositions >= 2 or self.remaining() < budget+2:
            return False
        self.repositions += 1
        pose = robot.pose()
        _, y = mirror(pose[:2], self.team)
        flank = 1.33 if y <= 1. else .67
        points = [mirror((2.18, flank), self.team), mirror((2.19, 2.-flank), self.team)]
        obstacles = [p.xy for p in self.book.obstacles(pieces)]+reserve
        rival = self.contact()
        if rival and not aggressive_rival(cfg):
            separation = 2*cfg['body_radius']+.09
            obstacles.extend(add(rival, unit(i*math.pi/4), separation-.24) for i in range(8))
        for target in points:
            path = route(pose[:2], target, obstacles, cfg)
            if not path or dist(pose, target) < .12:
                continue
            length = sum(dist(a, b) for a, b in zip([pose]+path, path))
            if self.remaining() < budget+length/cfg['travel_speed']:
                continue
            self.event('press')
            try:
                for wp in path:
                    self.move(wp, bearing(wp, CENTER), 'bypass')
            except LostTarget:
                robot.settle()
            return True
        return False

    def run(self, trips=None, initial=True):
        robot = self.robot
        if initial:
            try:
                self.start()
            except LostTarget:
                robot.settle()
        while self.remaining() > 0:
            try:
                reason = self.play_round(trips)
            except LostTarget as exc:
                if isinstance(exc, CollisionRecovery):
                    try:
                        self.recover_collision('round', exc)
                    except LostTarget:
                        robot.settle()
                robot.settle()
                reason = str(exc)
            # A capped commissioning run stops after its bounded attempts.
            # A match always gets another observation until the actual buzzer.
            if trips is not None:
                return reason
            if self.remaining() <= 0:
                break
            self.repositions = 0
            self.waiting = False
            self.search_round += 1
            self.event('rescan', reason)
            try:
                self.find_view()
            except LostTarget as exc:
                robot.settle()
                self.event('blocked', str(exc))
        return 'Time limit'

    def release_lane(self, pieces):
        """Leave a blocked push lane without crossing the unseen centre."""
        robot, cfg = self.robot, self.cfg
        pose = robot.pose()
        margin = cfg['body_radius']+cfg['clearance']+cfg['piece_radius']
        fixed = [p.xy for p in self.book.obstacles(pieces)]
        reserve = self.reserve()
        if clear(pose, pose, fixed+reserve, margin) and wall(pose) >= margin-cfg['piece_radius']:
            return False
        # The centre reservation is virtual. Only retrace the last swept
        # segment through it. Check measured obstacles even on that segment.
        goals = []
        if not clear(pose, pose, reserve, margin):
            # Shortcuts must stay on the recorded track. Rejoin the prior
            # segment at each bend after multiple lost-target retries.
            trail = list(reversed(self.trail))
            while trail and dist(pose, trail[0]) < .06:
                trail.pop(0)
            if trail and dist(pose, trail[0]) < .20:
                for j, point in enumerate(trail):
                    if dist(pose, point) > .40 or any(
                            distance_to_segment(p, pose, point) > .04 for p in trail[:j]):
                        break
                    goals.insert(0, (point, fixed))
        # A disc can enter the planning buffer after a push. An exit has
        # to increase its clearance from the first millimetre, with no turn.
        for length in (.20, .31):
            for i in range(16):
                goals.append((add(pose, unit(i*math.pi/8), length), fixed+reserve))
        for goal, obstacles in goals:
            if wall(goal) < margin-cfg['piece_radius']:
                continue
            if any(distance_to_segment(p, pose, goal) < min(margin, dist(p, pose))-1.e-6
                   or dist(p, goal) < margin for p in obstacles):
                continue
            rival = self.contact()
            if rival and not aggressive_rival(cfg) and distance_to_segment(rival, pose, goal) < min(
                    2*cfg['body_radius']+.09, dist(pose, rival))-.001:
                continue
            self.event('release')
            self.move(goal, pose[2], 'release')
            if obstacles is fixed:
                self.trail = self.trail[:self.trail.index(goal)+1]
            return True
        return False

    def find_view(self):
        """After a blocked series change sides, always taking a fresh picture."""
        robot, cfg, team = self.robot, self.cfg, self.team
        pose = robot.pose()
        x, y = mirror(pose, team)[:2]
        side = 1 if y <= 1. else -1
        if self.search_round % 2 == 0:
            side = -side
        if self.remaining() < 1.1:
            self.observe()
            return
        if self.remaining() > 3.:
            pieces = self.observe()
            for _ in range(6):
                if self.remaining() < 3. or not self.release_lane(pieces):
                    break
                pose = robot.pose()
                x, y = mirror(pose, team)[:2]
                pieces = self.observe()
        yaw = bearing(pose, CENTER)
        if (x > 1.9 and
                (self.remaining() > (9 if cfg.get('race') else 21) or
                 self.book.trigger in ('last_chance', 'opponent_majority'))
                and self.book.should_attack(cfg['seconds']-self.remaining(), self.remaining())):
            if self.last_raid is None or robot.now()-self.last_raid >= cfg['attack_cooldown_s']:
                yaw = bearing(pose, mirror((2.78, 1.), team))
        self.move(pose[:2], yaw+.31*side, 'search')
        pieces = self.observe()
        if (self.remaining() < (5 if cfg.get('race') else 11)
                or not self.inspected or abs(angle(yaw-bearing(pose, CENTER))) > 1.):
            return
        pose = robot.pose()
        obstacles = [p.xy for p in self.book.obstacles(pieces)]+self.reserve()
        rival = self.contact()
        margin = 2*cfg['body_radius']+.09
        # Where two cars face each other in the same outside lane, reserve
        # the opponent's footprint in A* so it can find the other lane.
        if rival and not aggressive_rival(cfg) and dist(pose, rival) > margin+.035:
            ring = margin-cfg['body_radius']-cfg['clearance']-cfg['piece_radius']+.018
            obstacles.extend(add(rival, unit(i*math.pi/6), ring) for i in range(12))
        viewpoints = []
        for offset in (side*.52, -side*.52, 0.):
            viewpoints.append((2.26 if offset else 2.16, 1.+offset))
        # If the rival blocks all direct return routes, exit the contested
        # lane on our side and look across the pile from a new bearing.
        viewpoints.extend(((.86, .45), (.86, 1.55), (2.12, .32), (2.12, 1.68)))
        for point in viewpoints:
            dest = mirror(point, team)
            if dist(pose, dest) < .16:
                continue
            path = route(pose[:2], dest, obstacles, cfg)
            if not path:
                continue
            legs = list(zip([pose]+path, path))
            if rival and not aggressive_rival(cfg) and any(distance_to_segment(rival, a, b) < min(margin, dist(pose, rival))-.001
                             for a, b in legs):
                continue
            if self.remaining() < 3.+sum(dist(a, b) for a, b in legs)/cfg['travel_speed']:
                continue
            self.event('flank')
            for wp in path:
                self.move(wp, bearing(wp, CENTER), 'bypass')
            return

    def play_round(self, trips):
        team, cfg, robot = self.team, self.cfg, self.robot
        attempts = 0
        retry = False
        release_stage = None
        while self.remaining() > 1.1 and (trips is None or len(self.plans) < trips):
            pieces = self.observe()
            pose = robot.pose()
            if self.inspected:
                self.priority_clear()
            if not self.inspected and pieces:
                try:
                    self.inspected = self.inspect(pieces)
                except LostTarget:
                    robot.settle()
                attempts += int(not self.inspected)
                if attempts > 3:
                    return 'Inspection path blocked'
                continue
            # From the goal we cannot see the far edge of the original pile.
            # Reserve it even if the first sweep has moved all visible discs.
            reserve = self.reserve() if self.plans and not retry else []
            distance = max(.56, self.standoff) if reserve and cfg.get('race') else self.standoff
            if reserve and cfg.get('pushrod_mode') == 'side_wings':
                # The nearer half of the pile may already be gone. Leave the
                # entire swept envelope outside the reserved centre on return.
                distance = max(distance, WING_RETURN_STANDOFF)
            plan = None
            if self.inspected and not retry and (self.plans or
                    self.book.should_attack(cfg['seconds']-self.remaining(), self.remaining())):
                try:
                    if not self.waiting and self.give_way(pieces, reserve):
                        self.waiting = True
                        continue
                    self.waiting = False
                    plan, pieces = self.tactic(pieces)
                    if (plan is None and cfg.get('race') and self.plans and
                            mirror(robot.pose(), team)[0] < 1.05 and attempts == 0 and
                            self.remaining() > (13 if cfg.get('race') else 26)):
                        self.shuttle(pieces)
                        continue
                except LostTarget as exc:
                    if isinstance(exc, CollisionRecovery):
                        self.recover_collision('tactic', exc)
                        attempts = 0
                        continue
                    robot.settle()
                    self.event('blocked', str(exc))
                    self.waiting = True
                    attempts += 1
                    if attempts > 3:
                        if self.plans and self.reposition(self.observe(), reserve):
                            attempts = 0
                            continue
                        return 'Goal route blocked'
                    continue
                pose = robot.pose()
            if plan is None:
                if self.book.trigger in ('last_chance', 'opponent_majority'):
                    # Do not start another scoring trip after the priority
                    # switch. Keep looking toward the opponent goal until a
                    # clear plan is visible or the buzzer ends the round.
                    attempts += 1
                    target = mirror((2.78, 1.), other(team))
                    self.move(pose[:2], bearing(pose, target), 'search')
                    continue
                rival = None if retry or aggressive_rival(cfg) else self.blocker()
                plan = choose(pose, self.book.obstacles(pieces), team, cfg,
                              distance, reserve, self.contested and not self.plans, rival, retry)
            if plan and plan.task != 'clear' and self.priority_clear():
                # A route selected just before the cutoff must not become a
                # score push after the clear-only window has begun.
                continue
            if retry:
                retry = False
                if plan is None or dist(pose, plan.stage) > .16 or len(plan.route) != 1:
                    # End the short recheck outside the reserved centre. Only
                    # unwind a recently driven segment, with rear laser checks.
                    x = mirror(pose, team)[0]
                    if 1.65 < x < 2.05 and self.remaining() > 10:
                        step = min(dist(pose, release_stage), (2.1-x)/max(.8, abs(math.cos(pose[2]))))
                        if step > .035:
                            self.move(add(pose, unit(pose[2]), -step), pose[2], 'retreat')
                    continue
            if self.plans and plan and plan.task == 'score' and dist(pose, plan.route[0]) > .30:
                # A return trip often starts across the camera's blind flank.
                # Look into that first leg; use extra discs as obstacles only.
                offset = angle(bearing(pose, plan.route[0])-pose[2])
                if abs(offset) > .35:
                    yaw = pose[2]+max(-.65, min(.65, offset))
                    self.move(pose[:2], yaw, 'search')
                    side = self.observe()
                    reserve.extend(p.xy for p in side if all(dist(p.xy, q.xy) > .045 for q in pieces))
                    pose = robot.pose()
                    plan = choose(pose, self.book.obstacles(pieces), team, cfg, distance, reserve,
                                  rival=None if aggressive_rival(cfg) else self.blocker())
            if plan is None:
                # Look to both sides of the pile and then back to centre.
                attempts += 1
                if attempts >= 2 and self.reposition(pieces, reserve):
                    attempts = 0
                    continue
                if attempts > 3:
                    return 'No reachable target'
                self.move(pose[:2], bearing(pose, CENTER)+(.42, -.42, 0.)[attempts-1], 'search')
                continue
            leg = sum(dist(a, b) for a, b in zip([pose]+plan.route, plan.route))
            priority_clear = (plan.task == 'clear' and
                              self.book.trigger in ('last_chance', 'opponent_majority'))
            if (self.remaining() < (leg/cfg['travel_speed']+dist(plan.stage, plan.stop)/
                                    cfg['push_speed']+(2. if cfg.get('race') else 4.))
                    and not priority_clear):
                return 'Insufficient time for approach and push'
            guide = Guidance(plan, cfg, robot.near, robot.servo_enabled)
            try:
                for point in plan.route:
                    self.move(point, plan.yaw, 'approach', guide)
            except LostTarget as exc:
                if isinstance(exc, CollisionRecovery):
                    self.recover_collision('approach', exc)
                    attempts = 0
                    continue
                robot.settle()
                attempts += 1
                if attempts > 3:
                    if self.plans and self.reposition(self.observe(), reserve):
                        attempts = 0
                        continue
                    return 'Approach blocked'
                continue
            if plan.task != 'clear' and self.priority_clear():
                robot.settle()
                continue
            current = robot.pose()
            plan = self.confirm(plan, current, guide, distance)
            if not plan:
                attempts += 1
                if attempts > 3:
                    if self.plans and self.reposition(self.observe(), reserve):
                        attempts = 0
                        continue
                    return 'Target moved or occluded'
                continue
            guide = Guidance(plan, cfg, robot.near, robot.servo_enabled)
            try:
                # Skip a redundant stop if the last approach already aligned the bar.
                view = robot.vision()
                if (guide.enabled and view and 0 <= robot.now()-view.stamp <= cfg['max_frame_age']
                        and dist(current, plan.stage) < .022 and abs(angle(plan.yaw-current[2])) < .035):
                    guide.update(view, current, robot.now(), 'align')
                    robot.locks += guide.updates
                if not (guide.confirmed and guide.missing is None and
                        dist(current, guide.waypoint(plan.stage, 'align')) < .014):
                    self.move(plan.stage, plan.yaw, 'align', guide)
            except LostTarget as exc:
                if isinstance(exc, CollisionRecovery):
                    self.recover_collision('alignment', exc)
                    attempts = 0
                    continue
                robot.settle()
                attempts += 1
                if attempts > 3:
                    return 'Lost during alignment'
                continue
            pose = robot.pose()
            if (abs(angle(plan.yaw-pose[2])) > .045 or
                    abs(local(pose, plan.stage+(plan.yaw,))[1]-guide.shift) > .019 or
                    (guide.enabled and not guide.confirmed)):
                attempts += 1
                if attempts > 3:
                    return 'Unable to confirm alignment'
                continue
            if plan.task != 'clear' and self.priority_clear():
                robot.settle()
                continue
            if (self.remaining() < dist(pose, plan.stop)/cfg['push_speed']+
                    (1. if cfg.get('race') else 3.) and not priority_clear):
                return 'Insufficient time for a push'
            robot.announce(plan)
            self.event('push_'+plan.task, len(plan.group))
            self.looked = False
            self.edge_frame = self.edge_hint = [], -float('inf')
            try:
                self.move(plan.stop, plan.yaw, 'push', guide)
            except LostTarget as exc:
                if isinstance(exc, CollisionRecovery):
                    self.recover_collision('push', exc)
                    attempts = 0
                    retry = True
                    continue
                robot.settle()
                self.event('interrupted', str(exc))
                attempts += 1
                if attempts > 3:
                    if (isinstance(exc, RouteOccupied) and cfg.get('race') and not self.plans
                            and self.remaining() > 24 and not self.opening_retry and plan.task == 'score'):
                        # Two cars can start together and repeatedly stop each other.
                        # Stay stopped for a fresh observation window, once per opening.
                        self.opening_retry = True
                        self.event('reacquire')
                        attempts = 0
                        continue
                    return 'Target repeatedly lost'
                if (cfg.get('race') and self.plans and plan.task == 'score'
                        and dist(robot.pose(), plan.stage) > .08 and self.remaining() > 8):
                    # A short release brings the row back into camera range.
                    # Never reverse the whole way through the pile.
                    x = mirror(robot.pose(), team)[0]
                    release = max(.29, 2.10-x) if isinstance(exc, RouteOccupied) and x >= 1.60 else .29
                    release = min(release, dist(robot.pose(), plan.stage))
                    back = add(robot.pose(), unit(plan.yaw), -release)
                    self.move(back, plan.yaw, 'retreat')
                    if mirror(robot.pose(), team)[0] < 1.98:
                        release_stage = plan.stage
                        retry = True
                        continue
                    if isinstance(exc, RouteOccupied):
                        self.waiting = False
                        continue
                if cfg.get('race') and attempts >= 2 and self.reposition(self.observe(), reserve):
                    attempts = 0
                    continue
                continue
            attempts = 0
            self.repositions = 0
            self.yielded_at = None
            self.plans.append(plan)
            self.event('done_'+plan.task, len(plan.group))
            if hasattr(robot, 'finish_push'):
                robot.finish_push()
            if plan.task == 'clear':
                self.last_raid = robot.now()
                for target in plan.group:
                    self.book.invalidate(target)
            if trips is not None and len(self.plans) >= trips:
                break
            # Back off on the just-travelled line before rotating. Never reuse
            # old coordinates as targets after contact.
            if self.remaining() < 2:
                break
            release = .32 if self.looked and cfg.get('race') else .105
            if cfg.get('pushrod_mode') == 'side_wings':
                # Pull both open ends clear of the last pocket before turning.
                release = max(release, max(cfg['wing_left'], cfg['wing_right'])+cfg['clearance'])
            back = add(plan.stop, unit(plan.yaw), -min(release, dist(plan.stop, plan.stage)))
            self.move(back, plan.yaw, 'retreat')
            if self.looked:
                self.last_patrol = robot.now()
            if not self.looked or not cfg.get('race'):
                self.move(back, bearing(back, CENTER), 'search')
        return 'Finished'
