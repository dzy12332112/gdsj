"""Repeat paired benchmarks on identical Y cars, without ROS or motor access."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import mean

import cv2

from compare import idle_tail
from duel import duel
from geometry import ROOT, simulation_settings
from match import Match, Halt
from simulate import Pitch, centerline_settings, new_car_settings


def run(case):
    seed, scenario, policy, spacing, speed, error = case
    cv2.setNumThreads(1)
    base = simulation_settings()
    if spacing is not None:
        base['new_car'] = dict(base['new_car'], wing_spacing=spacing)
    physical = new_car_settings(base)
    if speed is not None:
        physical.update(push_speed=speed, capture_speed=min(speed, physical['capture_speed']))
    # Identical wheel limits, swept radius and sensors for both controllers.
    profiles = dict(wings=physical, centerline=dict(centerline_settings(base),
                    body_radius=physical['body_radius'], push_speed=physical['push_speed'],
                    capture_speed=physical['capture_speed']))
    teams = dict(red=policy, white=policy)
    if scenario == 'versus':
        teams['white'] = 'centerline' if policy == 'wings' else 'wings'
    if scenario in ('duel', 'versus'):
        controllers = {team: profiles[name] for team, name in teams.items()}
        car, _ = duel('red', physical, seed, error=error, controllers=controllers)
        cars = car.arena.cars
    else:
        car = Pitch(scenario, physical, seed, error=error)
        try:
            car.reason = Match(car, scenario, profiles[policy]).run(1)
        except Halt as exc:
            car.reason = str(exc)
        cars = [car]
    return [dict(seed=seed, scenario=scenario, policy=teams[p.team], team=p.team,
                 spacing=physical['wing_spacing'], speed=physical['push_speed'], error=error,
                 end=round(getattr(p, 'ended', p.now()), 2), reason=p.reason,
                 own=p.scored(), pushes=len(p.sweeps), peak=p.peak,
                 deliveries=sum(i['own_new'] > 0 for i in p.indicators),
                 ejected=sum(i['ejected'] for i in p.indicators),
                 last_success=max([t for t, tag, _ in p.events if tag.startswith('done_')] or [0]),
                 idle_tail=idle_tail(p),
                 nonpush=len(p.touched), bumpers=p.interlocks,
                 collisions=p.collisions,
                 closest=round(p.arena.closest, 3) if p.arena else '',
                 contacts=len(p.errors), error_sum_mm=round(sum(p.errors), 2))
            for p in cars]


def summarize(rows):
    """Count each controller once per game. Keep direct matches paired."""
    for mode in ('solo', 'duel', 'versus'):
        selected = [r for r in rows if ('solo' if r['scenario'] in ('red', 'white')
                                         else r['scenario']) == mode]
        for policy in ('centerline', 'wings'):
            subset = [r for r in selected if r['policy'] == policy]
            if subset:
                print('%s %s n=%d mean_own=%.3f mean_nonpush=%.3f bumper_ticks=%d' %
                      (mode, policy, len(subset), mean(int(r['own']) for r in subset),
                       mean(r['nonpush'] for r in subset), sum(r['bumpers'] for r in subset)))
        if mode == 'versus' and selected:
            margins = [sum(int(r['own'])*(1 if r['policy'] == 'wings' else -1)
                           for r in selected[i:i+2]) for i in range(0, len(selected), 2)]
            print('Wings W/D/L: %d/%d/%d' % (sum(m > 0 for m in margins), margins.count(0),
                                             sum(m < 0 for m in margins)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'output/wing_comparison.csv')
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--runs', type=int, default=12)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--policy', nargs='+', choices=['centerline', 'wings'], default=['centerline', 'wings'])
    parser.add_argument('--scenario', nargs='+', choices=['red', 'white', 'duel', 'versus'],
                        default=['red', 'white', 'duel'],
                        help='versus swaps policies between teams on the same scatter')
    parser.add_argument('--spacing', type=float, nargs='+', default=[None])
    parser.add_argument('--speed', type=float, nargs='+', default=[None])
    parser.add_argument('--error', type=float, default=1.)
    args = parser.parse_args()
    if (min(args.jobs, args.runs) < 1 or not 0 <= args.error <= 2 or
            any(s is not None and not .05 <= s <= .40 for s in args.speed)):
        parser.error('Check jobs, runs, error and speed limits')
    cases = [(s, mode, policy, spacing, speed, args.error)
             for s in range(args.seed, args.seed+args.runs)
             for policy in args.policy for mode in args.scenario
             for spacing in args.spacing for speed in args.speed]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    results = []
    with ProcessPoolExecutor(args.jobs) as pool, args.output.open('w', newline='', encoding='utf8') as f:
        writer = None
        for rows in pool.map(run, cases):
            results.extend(rows)
            for row in rows:
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                print(row['policy'], row['seed'], row['scenario'], row['team'], row['own'],
                      row['nonpush'], row['end'], row['reason'], flush=True)
            f.flush()
    summarize(results)


if __name__ == '__main__':
    main()
