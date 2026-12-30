"""Paired duels. Each pair has the same scatter and the same simulated drive disturbances."""
import argparse
import json
from collections import Counter
from statistics import mean

from duel import duel
from geometry import simulation_settings
from strategy import angle, dist


def stationary(car):
    """Count near-standstill simulation ticks, including observation and settling."""
    ticks = Counter()
    for (_, before), (phase, after) in zip(car.track, car.track[1:]):
        if (phase != 'park' and dist(before, after) < .025*.04 and
                abs(angle(before[2]-after[2])) < .06*.04):
            ticks[phase] += 1
    return round(.04*(ticks['approach']+ticks['align']), 2), round(.04*sum(ticks.values()), 2)


def idle_tail(car):
    """Seconds from the last measured translation or turn to the final tick."""
    count = 0
    for (_, a), (_, b) in zip(reversed(car.track), reversed(car.track[:-1])):
        if dist(a, b) >= .025*.04 or abs(angle(a[2]-b[2])) >= .06*.04:
            break
        count += 1
    return round(.04*count, 2)


def longest_hold(car):
    """Detect prolonged scanning at a fixed spot, even if yaw keeps changing."""
    start, longest = 0, 0
    for tick, (_, pose) in enumerate(car.track):
        if dist(car.track[start][1], pose) >= .10:
            start = tick
        longest = max(longest, tick-start)
    return round(.04*longest, 2)


def measure(case):
    team, seed, race = case
    cfg = simulation_settings(race)
    car, reason = duel(team, cfg, seed)
    opponent = car.arena.cars[1]
    events = Counter(name for _, name, _ in car.events)
    prep, still = stationary(car)
    return dict(team=team, seed=seed, race=race,
                ended=car.ended, opponent_end=opponent.ended, opponent_reason=opponent.reason,
                idle_tail=max(idle_tail(car), idle_tail(opponent)),
                hold=max(longest_hold(car), longest_hold(opponent)), releases=events['release'],
                replans=events['rescan'], flank=events['flank'],
                last_push=max([i['time'] for i in car.indicators] or [0.]),
                last_success=max([t for t, name, _ in car.events if name.startswith('done_')] or [0.]),
                prep_s=prep, still_s=still, raids=events['raid'], rolling=events['rolling'],
                ejected=sum(i.get('ejected', 0) for i in car.indicators),
                first_s=car.indicators[0]['time'] if car.indicators else None,
                pushes=len(car.indicators), peak=car.peak,
                multi_s=round(car.multi_seconds, 2),
                inside=int(car.scored()), rival=int(opponent.scored()),
                contacts=len(car.touched), closest_m=round(car.arena.closest, 4),
                bumper_ticks=car.interlocks, yields=events['yield'],
                completed=events['done_score'], glances=events['glance'],
                loaded=sum(i['delivered'] > 0 for i in car.indicators),
                own_trips=sum(i['own_new'] > 0 for i in car.indicators),
                clear=events['done_clear'], recover=events['done_recover'], reason=reason)


def summarize(rows):
    for race in (False, True):
        games = [r for r in rows if r['race'] == race]
        if games:
            print('race' if race else 'standard', len(games), 'games')
            for key in ('ended', 'opponent_end', 'idle_tail', 'hold', 'releases', 'replans', 'flank', 'last_push',
                        'last_success', 'first_s', 'pushes', 'peak', 'multi_s', 'inside', 'rival', 'contacts',
                        'closest_m', 'bumper_ticks', 'yields', 'completed', 'loaded', 'own_trips',
                        'glances', 'clear', 'recover', 'prep_s', 'still_s', 'rolling', 'raids', 'ejected'):
                values = [r[key] for r in games if r[key] is not None]
                if values:
                    print(key, 'mean %.3f, min %.3f, max %.3f' %
                          (mean(values), min(values), max(values)))


def verify(rows):
    """Regression checks on both controllers. A padded arena clock cannot pass."""
    for row in rows:
        duration = simulation_settings(row['race'])['seconds']
        for end, reason in (('ended', 'reason'), ('opponent_end', 'opponent_reason')):
            if row[end] != duration or not row[reason].startswith('Time limit'):
                raise ValueError('Early stop or fault: %r' % row)
        if row['bumper_ticks'] or row['idle_tail'] > 3.:
            raise ValueError('Contact or long idle tail: %r' % row)
    games = [r for r in rows if r['race']]
    if len(games) >= 10:
        if mean(r['loaded'] for r in games) < 2.1 or mean(r['last_success'] for r in games) < 75.:
            raise ValueError('Insufficient deliveries or late activity')
    print('PASS: %d duels, both controllers checked' % len(rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--verify', action='store_true')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--only', choices=['standard', 'race'])
    args = parser.parse_args()
    if args.jobs < 1 or args.runs < 1:
        parser.error('Expected positive --jobs and --runs')
    cases = [(team, seed, race) for race in (False, True)
             if not args.only or race == (args.only == 'race')
             for seed in range(args.seed, args.seed+args.runs) for team in ('red', 'white')]
    from concurrent.futures import ProcessPoolExecutor
    rows = []
    with ProcessPoolExecutor(max_workers=args.jobs) as executor:
        for record in executor.map(measure, cases):
            rows.append(record)
            print(json.dumps(record, sort_keys=True), flush=True)
    summarize(rows)
    if args.verify:
        verify(rows)


if __name__ == '__main__':
    main()
