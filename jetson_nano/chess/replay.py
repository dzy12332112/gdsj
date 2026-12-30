"""Export measured simulation states into a self-contained local HTML replay."""
import base64
import argparse
import json
from pathlib import Path
from compare import idle_tail, longest_hold
from geometry import ROOT, settings, simulation_settings
from duel import duel
from servo import map_pieces
from simulate import Pitch, mixed_scene
from strategy import dist
import cv2


class Recorder(Pitch):
    def __init__(self, *args):
        super().__init__(*args)
        self.reset_recording()

    def reset_recording(self):
        self.frames, self.contacts, self.views = [], [], []
        self.last = {}
        self.record()

    def record(self):
        updates = []
        for i, p in enumerate(self.xy):
            xy = [int(round(1000*x)) for x in p]
            if self.last.get(i) != xy:
                self.last[i] = xy
                updates.append([i]+xy)
        if not self.views or self.views[-1][0] != self.view.stamp:
            image = getattr(self, 'view_image', self.camera.image)
            small = cv2.resize(image, (320, 180), interpolation=cv2.INTER_NEAREST)
            ok, png = cv2.imencode('.png', small, [cv2.IMWRITE_PNG_COMPRESSION, 3])
            if not ok:
                raise ValueError('Cannot encode camera frame')
            detected = [[round(p.xy[0], 4), round(p.xy[1], 4), int(p.color == 'red')]
                        for p in map_pieces(self.view, self.cfg)]
            self.views.append([self.view.stamp, detected, self.view.boxes,
                               base64.b64encode(png).decode('ascii')])
        feedback = self.guide
        enemy = self.arena.cars[1] if self.arena else None
        self.frames.append([round(self.now(), 2), self.phase, [round(v, 4) for v in self.q],
                            len(self.sweeps), int(self.scored()), updates, len(self.views)-1,
                            [round(v, 4) for v in self.pose()], feedback.mode if feedback else '',
                            round(feedback.shift*1000, 1) if feedback else 0, self.locks,
                            [round(x, 4) for x in enemy.q] if enemy else [],
                            int(enemy.scored()) if enemy else len(self.enemy_indices()),
                            [round(x, 4) for x in self.rival] if self.rival else [],
                            enemy.track[-1][0] if enemy else 'start',
                            self.carried, self.peak, round(dist(self.track[-2][1], self.q)/.04, 3)
                            if len(self.track) > 1 else 0.])

    def advance(self, cmd):
        count = len(self.touched)
        super().advance(cmd)
        if len(self.touched) > count:
            self.contacts.append(round(self.now(), 2))
        self.record()

    def observe(self):
        result = super().observe()
        self.record()
        return result

def recording(robot, reason, enemy=None):
    return dict(frames=robot.frames, contacts=robot.contacts, views=robot.views,
                errors=robot.errors, events=robot.events, rivals=enemy.events if enemy else [],
                reason=reason, ended=getattr(robot, 'ended', round(robot.now(), 2)),
                opponent_end=enemy.ended if enemy else None, opponent_reason=enemy.reason if enemy else '',
                idle=max(idle_tail(robot), idle_tail(enemy)) if enemy else 0,
                hold=max(longest_hold(robot), longest_hold(enemy)) if enemy else 0,
                bumper=robot.interlocks,
                colors=[p.color for p in robot.initial],
                plans=[dict(aim=p.aim, stage=p.stage, stop=p.stop, n=len(p.group),
                            own=p.own, task=p.task, delivered=i['delivered'], ejected=i['ejected'])
                       for p, i in zip(robot.sweeps, robot.indicators)])


def scenarios(cfg, seed, team):
    results = {}
    prefix = 'race-' if cfg['race'] else ''
    for weight, feedback in ((0, True), (.8, True), (1, True), (.8, False)):
        config = dict(cfg, own_weight=weight)
        robot, reason = duel(team, config, seed, servo=feedback, factory=Recorder, rival_cfg=cfg)
        enemy = robot.arena.cars[1]
        robot.frames[0][11] = enemy.track[0][1]
        key = prefix+team+(str(weight) if feedback else 'map')+('-%d' % seed if seed else '')
        print(key, reason, robot.scored(), enemy.scored(), robot.events, flush=True)
        results[key] = recording(robot, reason, enemy)
    return results


def render(cfg, results, output):
    text = (ROOT/'replay.template').read_text(encoding='utf8')
    examples = {team: recording(*mixed_scene(team, factory=Recorder)) for team in ('red', 'white')}
    payload = json.dumps(dict(config=cfg, standard=settings(), results=results, examples=examples),
                         separators=(',', ':'), allow_nan=False)
    output.write_text(text.replace('__DATA__', payload), encoding='utf8')


def main():
    from concurrent.futures import ProcessPoolExecutor
    parser = argparse.ArgumentParser()
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--output', type=Path, default=ROOT/'output/replay.html')
    args = parser.parse_args()
    results = {}
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [pool.submit(scenarios, simulation_settings(race), seed, team) for race in (True, False)
                for seed in (0, 2, 4) for team in ('red', 'white')]
        for job in jobs:
            results.update(job.result())
    render(simulation_settings(), results, args.output)


if __name__ == '__main__':
    main()
