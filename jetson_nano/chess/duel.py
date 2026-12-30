"""Lockstep 25 Hz two-agent simulation. Only the physics and sensors share the world."""
import math
import threading
from types import SimpleNamespace

from match import Halt, Match
from ros_bridge import rival_return
from simulate import Pitch
from strategy import dist, local, other


def laser_observation(car, opponent):
    """Ray intersection with the opponent's body, 1 degree beams in the horizontal plane."""
    laser = (.09, 0., 0.)
    x, y = local(opponent.q, car.q)
    x -= laser[0]
    bearing = math.atan2(y, x)
    distance = math.hypot(x, y)
    if distance > 1.78:
        return None
    delta = math.pi/180.
    start = round(bearing/delta)*delta-.60
    ranges = []
    for i in range(70):
        angle = start+i*delta-bearing
        disc = .12**2-(distance*math.sin(angle))**2
        ranges.append(distance*math.cos(angle)-math.sqrt(disc) if disc >= 0 else float('inf'))
    scan = SimpleNamespace(ranges=ranges, range_min=.12, range_max=10.,
                           angle_min=start, angle_increment=delta)
    return rival_return(scan, laser, car.pose())


class Arena:
    def __init__(self, first, second):
        self.cars = first, second
        self.gate = threading.Barrier(2, action=self.update)
        self.ticks = 0
        self.closest = float('inf')
        second.initial, second.xy = first.initial, first.xy
        for car in self.cars:
            car.arena = self
            car.finished = False

    def step(self, car, cmd):
        if self.ticks >= round(self.cars[0].cfg['seconds']/.04):
            raise Halt('Time limit')
        car.request = cmd
        self.gate.wait(timeout=120.)

    def update(self):
        self.ticks += 1
        a, b = self.cars
        before = [car.q for car in self.cars]
        for car in self.cars:
            car.integrate(car.request)
        # A conservative physical bumper limits residual momentum after a stop.
        # Count every activation separately from the controller's laser yielding.
        if dist(a.q, b.q) < a.cfg['body_radius']+b.cfg['body_radius']+.015:
            for car, pose in zip(self.cars, before):
                car.q = pose
                car.motor.fill(0.)
                car.interlocks += 1
        self.closest = min(self.closest, dist(a.q, b.q))
        for car in self.cars:
            car.track.append((car.phase, car.q))
            car.resolve()
        for car, opponent in ((a, b), (b, a)):
            if self.ticks % 3 == 1:
                car.rival = laser_observation(car, opponent)
            car.camera.occluder = opponent.q
            car.tick_camera()


def duel(team, cfg, seed, trips=None, error=1., servo=True, factory=Pitch, rival_cfg=None):
    first = factory(team, cfg, seed, error, servo)
    second = Pitch(other(team), rival_cfg or dict(cfg), seed, error, True)
    # Different optical dropout stream and wheel calibration on a shared scatter.
    second.camera.rng.seed((seed+2813) % (2**32))
    second.bias_phase += 1.83
    second.sign *= -1
    arena = Arena(first, second)
    failures = []

    def drive(car):
        try:
            try:
                car.reason = Match(car, car.team, car.cfg).run(trips)
            except Halt as exc:
                car.reason = str(exc) or 'Time limit'
            car.ended = round(car.now(), 2)
            car.finished = True
            car.phase, car.guide = 'park', None
            # Both agents must participate in the same final clock tick even
            # if one loses a target, runs out of tasks or parks early.
            while arena.ticks < round(cfg['seconds']/.04):
                car.advance((0., 0., 0.))
        except threading.BrokenBarrierError:
            if not failures:
                failures.append(RuntimeError('Simulation clock timeout'))
        except BaseException as exc:
            failures.append(exc)
            arena.gate.abort()

    worker = threading.Thread(target=drive, args=(second,), daemon=True)
    worker.start()
    drive(first)
    worker.join()
    if failures:
        raise failures[0]
    return first, first.reason
