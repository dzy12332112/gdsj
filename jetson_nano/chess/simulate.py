"""Offline repeatable 2D pitch. No ROS imports or hardware access."""
import argparse
import math
import random
from collections import Counter

import numpy as np

from geometry import simulation_settings
from match import Halt, Match
from strategy import Piece, CENTER, start_pose, dist, in_goal, local, mirror, other, to_map
from sim_camera import SyntheticCamera
from servo import consensus, map_pieces
from wings import PlateContacts, configure_wings


def scatter(seed, r):
    rng = random.Random(seed)
    pieces = []
    for _ in range(10000):
        p = tuple(x+rng.uniform(r-.30, .30-r) for x in CENTER)
        if all(dist(p, q.xy) >= 2*r for q in pieces):
            pieces.append(Piece(p, ('red', 'white')[len(pieces) % 2]))
            if len(pieces) == 32:
                return pieces
    raise ValueError('Cannot fit the pieces')


class Pitch:
    near = .33
    far = 1.068

    def __init__(self, team, cfg, seed, error=1., servo=True):
        self.team, self.cfg = team, cfg
        self.initial = scatter(seed, cfg['piece_radius'])
        self.xy = np.array([p.xy for p in self.initial])
        self.pair = np.triu_indices(len(self.initial), 1)
        self.plates = PlateContacts(cfg) if cfg.get('pushrod_mode') == 'side_wings' else None
        self.t = 0.
        self.q = start_pose(team)
        self.phase, self.track, self.touched, self.sweeps = 'start', [], set(), []
        self.track.append((self.phase, self.q))
        self.error, self.servo_enabled = error, servo
        self.camera = SyntheticCamera(cfg, seed, error)
        self.bias_phase = seed*2.13
        self.sign = 1 if seed % 2 else -1
        self.motor = np.zeros(3)
        self.view, self.pending, self.guide = None, None, None
        self.locks, self.first_seen = 0, None
        self.arena, self.rival, self.events = None, None, []
        self.interlocks = 0
        self.collisions = 0
        self.collision_bump = False
        # Evaluation only. Count simultaneous bar contacts, not every disc
        # the planner nominated or a disc moved indirectly by its neighbours.
        self.indicators = []
        self.peak = 0
        self.multi_seconds = 0.
        self.carried = 0
        self.probe, self.errors = None, []
        self.next_frame = 0.
        self.capture()
        self.view, self.pending = self.pending, None

    def pose(self):
        # Slowly varying residual localization errors. Ground truth q is
        # accessible to physics, rasterization and evaluation only.
        t, a = self.t, self.bias_phase
        return (self.q[0]+self.error*.014*math.sin(.46*t+a),
                self.q[1]+self.error*.019*math.sin(.52*t+a+.3),
                self.q[2]+self.error*.023*math.cos(.37*t+a))

    def begin_leg(self):
        pass

    def now(self):
        return self.t

    def pieces(self):
        return [Piece(tuple(xy), p.color) for xy, p in zip(self.xy, self.initial)]

    def capture(self):
        self.pending = self.camera.capture(self.t, self.q, self.pose(), self.pieces())
        self.pending_image = self.camera.image
        self.next_frame = self.t+.16

    def vision(self):
        return self.view

    def tick_camera(self):
        if self.pending is not None and self.t-self.pending.stamp >= .119:
            self.view, self.pending = self.pending, None
            self.view_image = self.pending_image
            if self.view.pieces and self.first_seen is None:
                self.first_seen = self.t
        if self.t+1e-6 >= self.next_frame:
            self.capture()

    def observe(self):
        samples = []
        if self.arena:
            last = self.now()
            while len(samples) < 3:
                self.advance((0., 0., 0.))
                if self.view.stamp > last:
                    samples.append(map_pieces(self.view, self.cfg))
                    last = self.view.stamp
            return consensus(samples)
        for _ in range(3):
            self.capture()
            self.t += .14
            self.tick_camera()
            samples.append(map_pieces(self.view, self.cfg))
        return consensus(samples)

    def announce(self, plan):
        self.sweeps.append(plan)
        self.inside_at_start = self.goal_indices()
        self.enemy_at_start = self.enemy_indices()
        self.indicators.append(dict(time=round(self.t, 3), peak=0, carried=0,
                                    seconds=0., task=plan.task, inside=self.scored(),
                                    delivered=0, own_new=0, ejected=0))
        # Independent evaluator only. No reference to this probe is passed
        # to planning, vision, the feedback controller or the collision solver.
        first = plan.group[0]
        actual = min((p for p in self.pieces() if p.color == first.color),
                     key=lambda p: dist(p.xy, first.xy), default=None)
        self.probe = None
        if actual and dist(actual.xy, first.xy) < .05:
            self.probe = actual.xy, local(first.xy, plan.stage+(plan.yaw,))[1]

    def goal_indices(self):
        return {i for i, xy in enumerate(self.xy) if in_goal(xy, self.team, self.cfg['piece_radius'])}

    def enemy_indices(self):
        enemy = other(self.team)
        return {i for i, xy in enumerate(self.xy) if self.initial[i].color == enemy
                and in_goal(xy, enemy, self.cfg['piece_radius'])}

    def finish_push(self):
        """Evaluation only. Count new arrivals of either colour at a completed scoring stop."""
        info = self.indicators[-1]
        if info['task'] == 'score' and info['peak']:
            new = self.goal_indices()-self.inside_at_start
            info['delivered'] = len(new)
            info['own_new'] = sum(self.initial[i].color == self.team for i in new)
        elif info['task'] == 'clear' and info['peak']:
            info['ejected'] = len(self.enemy_at_start-self.enemy_indices())

    def settle(self):
        for _ in range(10):
            self.advance((0., 0., 0.))

    def advance(self, cmd):
        if self.arena:
            self.arena.step(self, cmd)
            return
        self.integrate(cmd)
        self.track.append((self.phase, self.q))
        self.resolve()
        self.tick_camera()

    def integrate(self, cmd):
        dt = .04
        self.t += dt
        e = self.error
        self.motor += (np.array(cmd)-self.motor)*(dt/(dt+.068*e))
        x, y, w = self.motor
        speed = math.hypot(x, y)
        # Unknown to the controller. An uncorrected 1 m forward run drifts
        # sideways and yaws, and does not cover the requested distance.
        slip = self.sign*e*(.13+.035*math.sin(.9*self.t))
        turn = self.sign*e*.18*speed
        body = ((1.-.15*e)*x-slip*y, (1.-.10*e)*y+slip*x)
        self.q = to_map((dt*body[0], dt*body[1]), self.q)+(self.q[2]+dt*(w+turn),)
        if self.phase == 'push' and self.probe and not self.plates:
            x, y = local(self.probe[0], self.q)
            if x <= self.cfg['bar_x']+self.cfg['piece_radius']:
                self.errors.append(abs(y-self.probe[1])*1000)
                self.probe = None

    def step(self, cmd):
        self.advance(cmd)

    def resolve(self):
        # Quasi-static floor friction: discs come to rest after each increment.
        # The historical bars have a round body proxy. The Y car uses the full
        # perimeter and both L brackets, including during approach and retreat.
        cfg, q, xy = self.cfg, self.q, self.xy
        r, half = cfg['piece_radius'], cfg['bar_width']/2
        dual = cfg.get('pushrod_mode') == 'dual_centerline'
        offsets = cfg.get('pushrod_offsets', (0.,))
        rod_r = cfg.get('pushrod_width', 0.)/2
        self.carried = 0
        u = np.array([math.cos(q[2]), math.sin(q[2])])
        n = np.array([-u[1], u[0]])
        delta = xy-q[:2]
        if np.min(np.sum(delta*delta, axis=1)) > (cfg['body_radius']+r)**2:
            return
        bar = q[:2]+u*cfg['bar_x']
        body = q[:2]-.025*u
        body_r = min(.118, cfg['bar_x']-.02)
        i, j = self.pair
        if self.plates and self.phase == 'push' and self.probe:
            x, y = local(self.probe[0], q)
            if self.plates.project(np.array([x]), np.array([y])):
                self.errors.append(abs(y-self.probe[1])*1000)
                self.probe = None
        for _ in range(8):
            changed = False
            contacts = []
            if self.plates:
                delta = xy-q[:2]
                hit = self.plates.project(delta.dot(u), delta.dot(n), -1.e-6)
                if hit:
                    (indices,), dx, dy, _edges = hit
                    changed = True
                    if self.phase != 'push':
                        self.touched.update(indices)
                    xy[indices] += dx[:, None]*u+dy[:, None]*n
            elif dual:
                along = np.clip((xy-q[:2]).dot(u), 0., cfg['bar_x'])
                contacts = [(xy-(q[:2] + along[:, None]*u + offset*n), r+rod_r)
                            for offset in offsets]
            else:
                side = np.clip((xy-bar).dot(n), -half, half)
                contacts = [(xy-bar-side[:, None]*n, r)]
            if not self.plates:
                contacts.append((xy-body, r+body_r))
            for v, rad in contacts:
                d = np.linalg.norm(v, axis=1)
                hit = d < rad-1e-6
                if hit.any():
                    changed = True
                    if self.phase != 'push':
                        self.touched.update(np.where(hit)[0])
                    xy[hit] += v[hit]*(rad/np.maximum(1e-8, d[hit])-1.)[:, None]
            if not changed and _ == 0:
                break
            v = xy[i]-xy[j]
            d = np.linalg.norm(v, axis=1)
            hit = d < 2*r-1e-6
            if not hit.any() and not changed:
                break
            shift = .5*v[hit]*(2*r/np.maximum(1e-8, d[hit])-1.)[:, None]
            np.add.at(xy, i[hit], shift)
            np.add.at(xy, j[hit], -shift)
            np.clip(xy, [r, r], [3.-r, 2.-r], out=xy)
        if self.phase == 'push' and self.indicators:
            across, ahead = (xy-bar).dot(n), (xy-bar).dot(u)
            if self.plates:
                delta = xy-q[:2]
                hit = self.plates.project(delta.dot(u), delta.dot(n), .0015)
                if hit:
                    # Nose, sloping sides and transverse returns carry a load.
                    # Brushing a longitudinal plate alone does not count.
                    self.carried = int(self.plates.supports[hit[3]].sum())
            elif dual:
                carried = np.logical_or.reduce([(np.abs(across-offset) <= r+rod_r) &
                                                (np.abs(ahead-r-rod_r) <= .003)
                                                for offset in offsets])
                self.carried = int(np.count_nonzero(carried))
            else:
                self.carried = int(np.count_nonzero((np.abs(across) <= half) &
                                                   (np.abs(ahead-r) <= .0015)))
            info = self.indicators[-1]
            if self.motor[0] > .025:
                info['peak'] = max(info['peak'], self.carried)
                self.peak = max(self.peak, self.carried)
                if self.carried >= 2:
                    self.multi_seconds += .04
                info['seconds'] += .04
                info['carried'] += self.carried*.04

    def scored(self):
        return sum(p.color == self.team and in_goal(p.xy, self.team, self.cfg['piece_radius'])
                   for p in self.pieces())


def simulate(team, cfg, seed, trips, error=1., servo=True):
    pitch = Pitch(team, cfg, seed, error, servo)
    match = Match(pitch, team, cfg)
    try:
        result = match.run(trips)
    except Halt as exc:
        result = str(exc)
    return pitch, result


def historical_wide_settings():
    """Original 80 mm extensions and yielding policy for historical replays only."""
    cfg = simulation_settings()
    cfg.update(side_rod_length=.080, bar_width=cfg['center_width'] + 2*.080,
               body_radius=.205, rival_policy='defensive', ignore_rival_lidar=False,
               aggressive_attack=False, collision_mode='yield')
    return cfg


def mixed_scene(team, seed=0, factory=Pitch):
    """Isolated repeat of the three detections at the previous 53.24 s goal visit."""
    class AtGoal(Match):
        def start(self):
            pass

        def inspect(self, pieces):
            return True

    cfg = dict(historical_wide_settings(), attack_after_s=0)
    car = factory(team, cfg, seed, 1., True)
    # Only the renderer and the evaluator receive the initial arrangement.
    car.initial = [Piece(mirror(xy, team), color) for xy, color in
                   [((2.786, .849), other(team)), ((2.804, .914), other(team)),
                    ((2.824, .977), team)]]
    car.xy = np.array([p.xy for p in car.initial])
    car.pair = np.triu_indices(len(car.initial), 1)
    car.q = mirror((2.141, 1.), team)+(.218+(math.pi if team == 'white' else 0.),)
    car.track = [('start', car.q)]
    car.capture()
    car.view, car.pending = car.pending, None
    car.view_image = car.camera.image
    if hasattr(car, 'reset_recording'):
        car.reset_recording()
    try:
        reason = AtGoal(car, team, cfg).run(1)
    except Halt as exc:
        reason = str(exc)
    return car, reason


def new_car_settings(cfg, aggressive=None):
    """Photo-based Y car, with the speed limits of the selected simulation."""
    if aggressive is None:
        return configure_wings(cfg)
    if isinstance(aggressive, str):
        policy = aggressive
    else:
        policy = 'aggressive' if aggressive else 'defensive'
    raw = dict(cfg)
    push_through = policy in ('aggressive', 'balanced')
    raw['new_car'] = dict(cfg['new_car'],
                          rival_policy=policy,
                          collision_mode='push_through' if push_through else 'interlock',
                          aggressive_attack=policy == 'aggressive')
    return configure_wings(raw)


def centerline_settings(cfg):
    """Previous narrow-rod hypothesis for repeatable comparisons."""
    cfg = dict(cfg)
    preset = cfg['centerline']
    cfg['pushrod_mode'] = preset.get('pushrod_mode', 'dual_centerline')
    cfg['pushrod_spacing'] = preset.get('pushrod_spacing', .050)
    cfg['pushrod_width'] = preset.get('pushrod_width', .018)
    cfg['pushrod_offsets'] = (-cfg['pushrod_spacing']/2, cfg['pushrod_spacing']/2)
    for key in ('travel_speed', 'push_speed', 'capture_speed', 'yaw_speed',
                'attack_after_s', 'patrol_interval_s'):
        if key in preset:
            cfg[key] = preset[key]
    # A disc may touch either narrow rod at its rim. Keep the full disc radius
    # in the planning gate, then let contact.predict reject unstable chains.
    cfg['pushrod_support_margin'] = cfg['piece_radius']
    cfg['side_rod_length'] = 0.
    cfg['bar_width'] = cfg['center_width']
    cfg['body_radius'] = preset.get('body_radius', .170)
    return cfg


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--team', choices=['red', 'white', 'both'], default='both')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--trips', type=int, help='Default full duel, one trip with --solo. 0 runs to deadline')
    parser.add_argument('--solo', action='store_true', help='single vehicle benchmark')
    parser.add_argument('--standard', action='store_true', help='Original speeds and narrow centre bar')
    model = parser.add_mutually_exclusive_group()
    model.add_argument('--new-car', action='store_true', help='Y chassis with two L-shaped side plates')
    model.add_argument('--centerline', action='store_true', help='Historical central rods')
    rival_mode = parser.add_mutually_exclusive_group()
    rival_mode.add_argument('--reckless', action='store_true',
                            help='Do not yield to the rival. Push through after contact and attack its goal')
    rival_mode.add_argument('--balanced', action='store_true',
                            help='Avoid the rival while travelling, allow contact only on a push line')
    rival_mode.add_argument('--defensive', action='store_true',
                            help='Keep rival yielding and avoidance behavior')
    parser.add_argument('--rod-spacing', type=float,
                        help='Plate or historical rod centre spacing in metres')
    parser.add_argument('--rod-support-margin', type=float,
                        help='Legacy --centerline margin beyond rod radius')
    parser.add_argument('--new-push-speed', type=float,
                        help='New-car push speed in metres per second')
    parser.add_argument('--vehicle-limits', action='store_true', help='Compatibility flag: simulations always use vehicle limits')
    parser.add_argument('--attack-after', type=float, help='seconds after start')
    parser.add_argument('--attack-remaining', type=int, help='estimated pieces outside both goals')
    parser.add_argument('--no-attack', action='store_true')
    parser.add_argument('--weight', type=float)
    parser.add_argument('--error', type=float, default=1., help='0 ideal motors, 1 nominal slip, up to 2')
    parser.add_argument('--no-servo', action='store_true', help='simulation control group only')
    args = parser.parse_args()
    if args.trips is None:
        args.trips = 1 if args.solo else 0
    if not 0 <= args.error <= 2:
        parser.error('Error multiplier must be 0..2')
    if args.runs < 1 or args.trips < 0 or (args.weight is not None and not 0 <= args.weight <= 1):
        parser.error('Expected runs >=1, trips >=0 and weight in [0,1]')
    cfg = simulation_settings(not args.standard)
    if args.rod_support_margin is not None and not args.centerline:
        parser.error('--rod-support-margin requires --centerline')
    if (args.rod_spacing is not None or args.new_push_speed is not None) and not (args.new_car or args.centerline):
        parser.error('Select --new-car or --centerline')
    if args.new_car:
        if args.rod_spacing is not None:
            cfg['new_car'] = dict(cfg['new_car'], wing_spacing=args.rod_spacing)
        try:
            mode = ('aggressive' if args.reckless else
                    'defensive' if args.defensive else
                    'balanced' if args.balanced else None)
            cfg = new_car_settings(cfg, mode)
        except ValueError as exc:
            parser.error(str(exc))
    elif args.centerline:
        cfg = centerline_settings(cfg)
        if args.rod_spacing is not None:
            if not .01 <= args.rod_spacing <= .12:
                parser.error('Expected rod-spacing in .01.. .12 m')
            cfg['pushrod_spacing'] = args.rod_spacing
            cfg['pushrod_offsets'] = (-args.rod_spacing/2, args.rod_spacing/2)
        if args.rod_support_margin is not None:
            if not 0 <= args.rod_support_margin <= .05:
                parser.error('Expected rod-support-margin in 0.. .05 m')
            cfg['pushrod_support_margin'] = args.rod_support_margin
    if args.new_push_speed is not None:
        if not .05 <= args.new_push_speed <= min(cfg['travel_speed'], .40):
            parser.error('Push speed must be 0.05..0.40 m/s and no faster than travel')
        cfg['push_speed'] = args.new_push_speed
        cfg['capture_speed'] = min(cfg['capture_speed'], args.new_push_speed)
    rival_cfg = dict(cfg)
    if args.attack_after is not None:
        if not 0 <= args.attack_after <= 120:
            parser.error('Expected attack-after in 0..120')
        cfg['attack_after_s'] = args.attack_after
    if args.attack_remaining is not None:
        if not 0 <= args.attack_remaining <= 32:
            parser.error('Expected attack-remaining in 0..32')
        cfg['attack_remaining'] = args.attack_remaining
    if args.no_attack:
        cfg['attack_enabled'] = False
    if args.weight is not None:
        cfg['own_weight'] = args.weight
    for team in (('red', 'white') if args.team == 'both' else (args.team,)):
        counts = Counter()
        errors = []
        for seed in range(args.seed, args.seed+args.runs):
            if args.solo:
                p, why = simulate(team, cfg, seed, args.trips or None, args.error, not args.no_servo)
            else:
                from duel import duel
                p, why = duel(team, cfg, seed, args.trips or None, args.error,
                              not args.no_servo, rival_cfg=rival_cfg)
                rival = p.arena.cars[1]
                print('duel %s seed=%d score=%d:%d separation=%.3fm bumper_ticks=%d collisions=%d' %
                      (team, seed, p.scored(), rival.scored(), p.arena.closest, p.interlocks,
                       p.collisions + rival.collisions))
                for car in p.arena.cars:
                    print(car.team, car.events, car.reason, 'decision end', car.ended, 'peak simultaneous', car.peak)
                counts.update(rival_inside=rival.scored(), bumper_ticks=p.interlocks)
            errors.extend(p.errors)
            chosen = sum(len(s.group) for s in p.sweeps)
            own = sum(s.own for s in p.sweeps)
            counts.update(dict(trials=1, pushes=len(p.sweeps),
                loaded_trips=sum(x['delivered'] > 0 for x in p.indicators), completed_score=sum(
                tag == 'done_score' for _, tag, _ in p.events), reached=int(p.scored()>0),
                               own_inside=p.scored(), touched_before=int(bool(p.touched))))
            print('%s seed=%d %.2fs sweeps=%d selected=%d own=%d inside=%d '
                  'nonpush_contacts=%d first_seen=%s locks=%d contact_mm=%s %s' %
                  (team, seed, p.now(), len(p.sweeps), chosen, own, p.scored(),
                   len(p.touched), round(p.first_seen, 2) if p.first_seen else '-', p.locks,
                   ','.join('%.1f' % e for e in p.errors) or '-', why),
                  flush=True)
        print(team, dict(counts), 'mean contact mm', round(float(np.mean(errors)), 2) if errors else '-')


if __name__ == '__main__':
    main()
