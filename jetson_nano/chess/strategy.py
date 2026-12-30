"""Metres in the regulation pitch. Origin at bottom left, red's goal on the left."""
from collections import namedtuple
from itertools import combinations
import heapq
import math

Piece = namedtuple('Piece', 'xy color')
Plan = namedtuple('Plan', 'group own aim stage stop yaw value route incidental forecast task')
Plan.__new__.__defaults__ = ('score',)
CENTER = (1.50, 1.00)
WING_RETURN_STANDOFF = .65


def add(p, v, t=1.):
    return p[0]+t*v[0], p[1]+t*v[1]


def sub(a, b):
    return a[0]-b[0], a[1]-b[1]


def dot(a, b):
    return a[0]*b[0]+a[1]*b[1]


def dist(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])


def unit(yaw):
    return math.cos(yaw), math.sin(yaw)


def angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def to_map(xy, pose):
    c, s = unit(pose[2])
    return pose[0]+xy[0]*c-xy[1]*s, pose[1]+xy[0]*s+xy[1]*c


def pushrod_support(side, cfg, margin=0.):
    """Whether a local lateral coordinate can be driven by the installed rods."""
    if cfg.get('pushrod_mode') == 'side_wings':
        # A disc must fit entirely between the plates. A glancing tip contact
        # can scatter a neighbour, but is never a planned pickup.
        return abs(side) <= cfg['capture_half']
    if cfg.get('pushrod_mode') == 'dual_centerline':
        half = cfg['pushrod_width']/2 + margin
        return any(abs(side-offset) <= half for offset in cfg['pushrod_offsets'])
    return abs(side) <= cfg['bar_width']/2 + margin


def local(xy, pose):
    c, s = unit(pose[2])
    x, y = sub(xy, pose)
    return x*c+y*s, -x*s+y*c


def start_pose(team):
    if team not in ('red', 'white'):
        raise ValueError('Invalid team')
    return mirror((.15, .15), team)+(0. if team == 'red' else math.pi,)


def mirror(p, team):
    return p if team == 'red' else (3.-p[0], 2.-p[1])


def other(team):
    return 'white' if team == 'red' else 'red'


def deposited(xy, r):
    return in_goal(xy, 'red', r) or in_goal(xy, 'white', r)


def in_goal(xy, team, r):
    x, y = mirror(xy, team)
    return r < x < .4-r and .7+r < y < 1.3-r


def wall(p):
    return min(p[0], p[1], 3.-p[0], 2.-p[1])


def distance_to_segment(p, a, b):
    v = sub(b, a)
    t = max(0., min(1., dot(sub(p, a), v)/max(1.e-12, dot(v, v))))
    return dist(p, add(a, v, t))


def clear(a, b, obstacles, radius):
    return all(distance_to_segment(p, a, b) >= radius for p in obstacles)


def route(start, end, obstacles, cfg):
    """8-neighbour A*, exact swept-disc test on every edge and every shortcut."""
    margin = cfg['body_radius']+cfg['clearance']
    radius = margin+cfg['piece_radius']
    if min(wall(start), wall(end)) < margin or not clear(end, end, obstacles, radius):
        return None
    if clear(start, end, obstacles, radius):
        return [end]
    step = .055
    queue = [(dist(start, end), 0., (0, 0))]
    cost, parent = {(0, 0): 0.}, {(0, 0): None}

    def point(k):
        return add(start, k, step)

    while queue:
        _, g, k = heapq.heappop(queue)
        if g != cost[k]:
            continue
        a = point(k)
        if clear(a, end, obstacles, radius):
            path = [end]
            while k is not None:
                path.append(point(k))
                k = parent[k]
            # Greedy simplification starting at the actual car.
            path.reverse()
            i, simplified = 0, []
            while i < len(path)-1:
                i = next(j for j in range(len(path)-1, i, -1)
                         if clear(path[i], path[j], obstacles, radius))
                simplified.append(path[i])
            return simplified
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                       (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nk = k[0]+dx, k[1]+dy
            b = point(nk)
            ng = g+step*math.hypot(dx, dy)
            if (ng+1e-9 >= cost.get(nk, 100.) or wall(b) < margin or
                    not clear(a, b, obstacles, radius)):
                continue
            cost[nk], parent[nk] = ng, k
            heapq.heappush(queue, (ng+dist(b, end), ng, nk))
    return None




def candidates(pieces, team, cfg, standoff, partial=False):
    r = cfg['piece_radius']
    winged = cfg.get('pushrod_mode') == 'side_wings'
    available = [p for p in pieces if wall(p.xy) >= r and not deposited(p.xy, r)]
    # Include paired midpoints: a lane through either centre alone can
    # miss the second disc. The pair distance and lateral span both matter.
    pivots = [p.xy for p in available]
    if winged:
        # Put a valuable disc beside the nose as well as directly ahead.
        # These seeds are only suggestions. Recompute the actual projection
        # on each angled lane and simulate the slide against both walls.
        pocket = cfg['capture_half']-.014
        for p in available:
            if p.color == team:
                pivots.extend((p.xy[0], p.xy[1]+sign*pocket) for sign in (-1, 1))
    for p, q in combinations(available, 2):
        if dist(p.xy, q.xy) <= .26:
            pivots.append(add(p.xy, sub(q.xy, p.xy), .5))
    goals = (1., .91, 1.09, .83, 1.17)
    if cfg.get('race') and available:
        # With the extra reach, the lane centre may run outside the pile:
        # the inside extension can still capture several discs on its edge.
        for y in ((.65, .666, .68, .69, .72, .76) if winged else (.676, .698, .72, .74, .76, .78)):
            pivots.append(mirror((1.5, y), team))
        goals += (.87, .95, 1.05, 1.13)
        if partial:
            goals += (.79, 1.21)
    for anchor in pivots:
        for goal_y in goals:
            depth = (.332 if partial else .225) if cfg.get('race') else .30
            if winged:
                # Seat both pockets on the first pass. On a full return to
                # the pile, aim just inside the goal to avoid earlier deposits.
                # Only credit discs the predictor actually sees cross the line.
                depth = .230 if partial else .165
                if partial and standoff >= WING_RETURN_STANDOFF:
                    depth = .315
            aim = mirror((depth, goal_y), team)
            yaw = math.atan2(*sub(aim, anchor)[::-1])
            u = unit(yaw)
            if u[0]*(-1 if team == 'red' else 1) < .58:
                continue
            n = (-u[1], u[0])
            # Use the appropriate contact span, then validate actual deposits
            # with the batched contact simulation below.
            hits = []
            for p in available:
                delta = sub(p.xy, aim)
                back, side = -dot(delta, u), dot(delta, n)
                support_margin = (cfg.get('pushrod_support_margin', cfg['piece_radius'])
                                  if cfg.get('pushrod_mode') == 'dual_centerline' else 0.)
                if back >= 0 and pushrod_support(side, cfg, support_margin):
                    hits.append((back, side, p))
            if not hits:
                continue
            hits.sort(key=lambda h: -h[0])
            stage = add(aim, u, -hits[0][0]-standoff)
            stop = add(aim, u, -cfg['bar_x']-r)
            margin = cfg['body_radius']+cfg['clearance']
            if min(wall(stage), wall(stop)) < margin:
                continue
            # Straight bars preserve lateral offsets. With a sloping nose the
            # discs slide into the corners, so only the predictor can pack them.
            if not winged and not partial:
                packed = []
                for _, side, p in hits:
                    ahead = max([0.] + [s+math.sqrt(max(0., (2*r)**2-(side-y)**2))
                                        for s, y in packed if abs(side-y) < 2*r])
                    if not in_goal(add(add(aim, u, ahead), n, side), team, r+.022):
                        break
                    packed.append((ahead, side))
                if len(packed) != len(hits):
                    continue
            # In a crowded goal even the leading disc may slide outside
            # while the others score. Keep visual lock on the whole row and
            # let the contact predictor decide which alternatives are viable.
            group = tuple(h[2] for h in hits)
            own = sum(p.color == team for p in group)
            w = cfg['own_weight']
            value = (1.-w)*len(group)+w*own
            if value <= 0:
                continue
            # Protect the approach strictly. During the actual sweep the wider
            # chassis may deflect other discs. Penalize them, never count them.
            incidental = [p for p in pieces if p not in group and
                          distance_to_segment(p.xy, stage, stop) < cfg['body_radius']+r]
            if any(deposited(p.xy, r) for p in incidental):
                continue
            yield Plan(group, own, aim, stage, stop, yaw, value, [], len(incidental), ())


def rank(plans, pieces, team, cfg, merit, count=14):
    from contact import predict
    shortlist = []
    for p in sorted(plans, key=merit, reverse=True):
        # Avoid spending the entire budget on almost identical axes.
        if any(dist(p.stage, q.stage) < .025 and abs(angle(p.yaw-q.yaw)) < .025
               for q in shortlist):
            continue
        shortlist.append(p)
        if len(shortlist) == count:
            break
    results = []
    # Evaluate two lateral misses as well as the nominal line. A narrow
    # "perfect" lane through the wrong colours can be extremely fragile.
    variants = list(shortlist)
    for shift in (-.014, .014):
        for p in shortlist:
            n = (-math.sin(p.yaw), math.cos(p.yaw))
            variants.append(p._replace(stage=add(p.stage, n, shift), stop=add(p.stop, n, shift)))
    outcomes = predict(variants, pieces, team, cfg, protect=True)
    w = cfg['own_weight']
    for i, p in enumerate(shortlist):
        keep = outcomes[i]
        if any(g is None for g in outcomes[i::len(shortlist)]):
            continue
        gains = [(1-w)*len(g)+w*sum(q.color == team for q in g)
                 for g in outcomes[i::len(shortlist)]]
        predicted = .42*gains[0]+.29*(gains[1]+gains[2])
        if cfg.get('pushrod_mode') == 'side_wings':
            # Reject an empty nominal push. Prefer a line that keeps its
            # yield when the vision servo misses to either side by 14 mm.
            if not gains[0] or (w >= .5 and not any(q.color == team for q in keep)):
                continue
            predicted = .68*predicted+.32*min(gains)
        if cfg.get('race') and not predicted:
            continue
        score = predicted+.10*merit(p)
        results.append((score, p._replace(forecast=keep)))
    return sorted(results, key=lambda t: -t[0])


def passing_lane(plans, team, cfg):
    """Reserve space for an equally wide approaching vehicle at the centre line."""
    plans = list(plans)
    if cfg.get('race'):
        def crossing(p):
            x, y = mirror(p.stage, team)
            ax, ay = mirror(p.aim, team)
            return y+(ay-y)*(x-1.50)/max(.01, x-ax)
        outside = [p for p in plans if crossing(p) <= 1.-cfg['body_radius']-.077
                   and mirror(p.aim, team)[1] <= .95]
        if outside:
            return outside
    outer = [p for p in plans if mirror(p.stage, team)[1] < .8
             and mirror(p.aim, team)[1] <= .91]
    return outer or [p for p in plans if mirror(p.stage, team)[1] < .85
                     and mirror(p.aim, team)[1] <= .91] or plans


def choose(pose, pieces, team, cfg, standoff=.42, reserve=(), lane=False, rival=None, retry=False):
    if team not in ('red', 'white') or not 0 <= cfg['own_weight'] <= 1:
        raise ValueError('Invalid team or own_weight')
    obstacles = [p.xy for p in pieces]+list(reserve)
    origin = pose[:2]
    # Prioritise weighted count; use exposure, travel and turning as costs.
    def merit(p):
        return (p.value-.035*p.incidental-.08*(dist(origin, p.stage)+dist(p.stage, p.stop))
                -.025*abs(angle(p.yaw-pose[2])))

    options = candidates(pieces, team, cfg, standoff, cfg.get('race') and (bool(reserve) or retry))
    if retry:
        options = (p for p in options if dist(origin, p.stage) <= .16
                   and abs(angle(p.yaw-pose[2])) < .22)
    if rival is not None:
        separation = 2*cfg['body_radius']+.09
        options = (p for p in options if distance_to_segment(rival, p.stage, p.stop) >= separation)
    if reserve:
        radius = cfg['body_radius']+cfg['clearance']+cfg['piece_radius']
        options = (p for p in options if clear(p.stage, p.stage, obstacles, radius))
    if lane:
        # Pass on opposite flanks when both cars are contesting the centre.
        options = passing_lane(options, team, cfg)
    plans = rank(options, pieces, team, cfg, merit)
    best, best_score = None, -float('inf')
    for bound, plan in plans:
        if bound <= best_score+1e-8:
            break
        path = route(origin, plan.stage, obstacles, cfg)
        if path is None:
            continue
        length = sum(dist(a, b) for a, b in zip([origin]+path, path))
        score = bound-.08*(length-dist(origin, plan.stage))
        if score > best_score:
            best, best_score = plan._replace(route=path), score
    return best
