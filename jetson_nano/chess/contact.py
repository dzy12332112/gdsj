"""Short, batched estimates of which discs will slide off a straight push bar."""
import numpy as np


def predict(plans, pieces, team, cfg, protect=False):
    """Overdamped contacts in each lane's local frame, 12 mm per step.
    Ignore the wheels here. The independent simulation uses a round chassis,
    finer steps, limited visibility and the actual feedback controller.
    """
    if not plans:
        return []
    r, half = cfg['piece_radius'], cfg['bar_width']/2
    dual = cfg.get('pushrod_mode') == 'dual_centerline'
    offsets = cfg.get('pushrod_offsets', (0.,))
    rod_r = cfg.get('pushrod_width', 0.)/2
    start = np.array([p.stage for p in plans])[:, None, :]
    yaw = np.array([p.yaw for p in plans])
    axes = np.stack((np.cos(yaw), np.sin(yaw)), axis=1)
    rot = np.stack((axes, axes[:, ::-1]*[-1., 1.]), axis=1)
    pts = np.array([p.xy for p in pieces])
    xy = np.matmul(pts-start, rot.transpose(0, 2, 1))
    begin = xy.copy()
    if protect:
        from strategy import deposited
        locked = np.array([deposited(p.xy, r) for p in pieces], dtype=bool)
        unsafe = np.zeros(len(plans), dtype=bool)
    # Noisy detections of a stationary row may overlap by a few millimetres.
    # Only propagate collisions that originate at a moving push bar.
    linked = np.zeros(xy.shape[:2], dtype=bool) if protect and locked.any() and cfg.get('race') else None
    length = np.linalg.norm(np.array([p.stop for p in plans])-start[:, 0], axis=1)
    # Exclude pairs that cannot participate until a disc is displaced.
    i, j = np.triu_indices(len(pieces), 1)
    for step in np.arange(.012, length.max()+.012, .012):
        bar = cfg['bar_x']+np.minimum(length, step)[:, None]
        for _ in range(3):
            if dual:
                for offset in offsets:
                    vx = xy[:, :, 0]-bar
                    vy = xy[:, :, 1]-offset
                    scale = np.maximum(0., (r+rod_r)/np.sqrt(vx*vx+vy*vy+1e-14)-1.)
                    if linked is not None:
                        linked |= scale > 0.
                    xy[:, :, 0] += vx*scale
                    xy[:, :, 1] += vy*scale
            else:
                vx = xy[:, :, 0]-bar
                vy = xy[:, :, 1]-np.clip(xy[:, :, 1], -half, half)
                scale = np.maximum(0., r/np.sqrt(vx*vx+vy*vy+1e-14)-1.)
                if linked is not None:
                    linked |= scale > 0.
                xy[:, :, 0] += vx*scale
                xy[:, :, 1] += vy*scale
            if not len(i):
                break
            dx = xy[:, i, 0]-xy[:, j, 0]
            dy = xy[:, i, 1]-xy[:, j, 1]
            d2 = dx*dx+dy*dy
            b, k = np.where(d2 < (2*r-.0001)**2)
            if linked is not None:
                active = linked[b, i[k]] | linked[b, j[k]]
                b, k = b[active], k[active]
                linked[b, i[k]] = linked[b, j[k]] = True
                unsafe |= linked[:, locked].any(axis=1)
            if not len(k):
                break
            shift = (xy[b, i[k]]-xy[b, j[k]])*(r/np.sqrt(d2[b, k]+1e-14)-.5)[:, None]
            np.add.at(xy, (b, i[k]), shift)
            np.add.at(xy, (b, j[k]), -shift)
        if protect and locked.any():
            unsafe |= (np.abs(xy[:, locked]-begin[:, locked]) > .001).any(axis=(1, 2))
    final = np.matmul(xy, rot)+start
    x = final[:, :, 0] if team == 'red' else 3.-final[:, :, 0]
    y = final[:, :, 1]
    margin = r+.012
    inside = ((x > margin) & (x < .4-margin) & (y > .7+margin) & (y < 1.3-margin)
              & (xy[:, :, 0]-begin[:, :, 0] > .02))
    return [None if protect and unsafe[k] else tuple(p for p, ok in zip(pieces, mask) if ok)
            for k, mask in enumerate(inside)]
