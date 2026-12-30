"""Plan view in base_link metres. Each segment represents a thin rounded plate."""
import math

import numpy as np


def configure_wings(cfg):
    """Build the nose, sloping sides, L brackets and the rear of the Y chassis."""
    car = dict(cfg)
    for key in ('wing_spacing', 'wing_thickness', 'wing_root_x', 'wing_return',
                'wing_left', 'wing_right', 'nose_width'):
        car[key] = cfg['new_car'][key]
    for key in ('rival_policy', 'collision_mode', 'ignore_rival_lidar', 'aggressive_attack',
                'attack_after_s', 'attack_remaining', 'attack_cooldown_s',
                'clear_friendly_cost', 'yield_s'):
        if key in cfg['new_car']:
            car[key] = cfg['new_car'][key]
    car.update(pushrod_mode='side_wings', measured=False)
    half, skin = car['wing_spacing']/2, car['wing_thickness']/2
    nose, tip = car['nose_width']/2, car['bar_x']-skin
    root, inner = car['wing_root_x'], half-car['wing_return']
    left, right = car['wing_left'], car['wing_right']
    wheel = car['wheel_x']
    # Rear wheel centres are +/-120 degrees from the front wheel.
    rear = -wheel/2
    flank = math.sqrt(3)*wheel/2+.025
    if not (cfg['new_car']['pushrod_mode'] == 'side_wings' and
            .001 <= 2*skin <= .008 and .02 <= nose <= .05 and
            nose+car['piece_radius'] < half-skin <= .15-2*skin and
            nose < inner < half and .02 <= root < tip and
            .05 <= left <= .16 and .05 <= right <= .16 and
            root+min(left, right) >= tip and rear-.04 >= -.15 and flank+skin <= .15):
        raise ValueError('Check wing spacing, lengths, nose and start clearance')
    front = [((tip, -nose), (tip, nose))]
    wings = []
    back = []
    for sign, length in ((1, left), (-1, right)):
        shoulder = root, sign*inner
        corner = root, sign*half
        front.append(((tip, sign*nose), shoulder))
        wings.extend([(shoulder, corner), (corner, (root+length, sign*half))])
        back.extend([(shoulder, (rear+.025, sign*flank)),
                     ((rear+.025, sign*flank), (rear-.035, sign*(flank-.028)))])
    back.append(((rear-.035, flank-.028), (rear-.035, .028-flank)))
    segments = front+wings+back
    swept = max(math.hypot(*p) for edge in segments for p in edge)+skin
    car.update(body_radius=math.ceil(swept*1000)/1000, bar_width=2*(half-skin),
               side_rod_length=0., pushrod_offsets=(-half, half),
               front_edges=front, wing_edges=wings, rear_edges=back,
               capture_half=half-skin-car['piece_radius'])
    return car


class PlateContacts:
    """Closest point on each finite edge, with round ends. Inputs in car axes."""
    def __init__(self, cfg, rear=True):
        edges = cfg['front_edges']+cfg['wing_edges']
        # Only faces with a forward normal support a load in straight motion.
        self.supports = np.array([a[1] != b[1] for a, b in edges] +
                                 ([False]*len(cfg['rear_edges']) if rear else []))
        if rear:
            edges += cfg['rear_edges']
        self.radius = cfg['piece_radius']+cfg['wing_thickness']/2
        a, b = np.asarray(edges).transpose(1, 0, 2)
        self.ax, self.ay = a.T
        self.dx, self.dy = (b-a).T
        self.inv = 1./(self.dx**2+self.dy**2)
        self.max_x = max(b[:, 0].max(), a[:, 0].max())+self.radius
        self.min_x = min(b[:, 0].min(), a[:, 0].min())-self.radius
        self.max_y = max(abs(a[:, 1]).max(), abs(b[:, 1]).max())+self.radius

    def project(self, x, y, tolerance=0.):
        """Return indices and displacement at the deepest contact per disc."""
        idx = np.nonzero((x <= self.max_x+tolerance) & (x >= self.min_x-tolerance)
                         & (np.abs(y) <= self.max_y+tolerance))
        if not len(idx[0]):
            return None
        vx, vy = x[idx][:, None]-self.ax, y[idx][:, None]-self.ay
        t = np.clip((vx*self.dx+vy*self.dy)*self.inv, 0., 1.)
        vx -= t*self.dx
        vy -= t*self.dy
        d2 = vx*vx+vy*vy
        edge = d2.argmin(axis=1)
        rows = np.arange(len(edge))
        d = np.sqrt(d2[rows, edge])
        hit = d < self.radius+tolerance
        if not hit.any():
            return None
        key = rows[hit], edge[hit]
        scale = self.radius/np.maximum(1.e-10, d[hit])-1.
        dx, dy = vx[key]*scale, vy[key]*scale
        # A disc exactly on an edge has no radial normal. Use a perpendicular
        # so that even a degenerate initial placement separates immediately.
        zero = d[hit] < 1.e-10
        if zero.any():
            e = edge[hit][zero]
            norm = self.radius*np.sqrt(self.inv[e])
            dx[zero], dy[zero] = self.dy[e]*norm, -self.dx[e]*norm
        return tuple(i[hit] for i in idx), dx, dy, edge[hit]
