"""Re-localize stationary pieces in this reviewed batch, using a verified keyframe per clip."""

import sys
import cv2
import numpy as np
from review_batch import OUT, REPORT, TARGET

# Verified references, frame numbers are zero-based. Dense groups need hand seeds:
# centers and radius of the printed ring (in the unpadded 640 x 360 frame).
SEEDS = {
    "16725": (
        346,
        [
            (275, 310, 28),
            (348, 309, 28),
            (244, 244, 27),
            (216, 179, 26),
            (191, 112, 25),
            (250, 79, 25),
            (316, 245, 27),
            (378, 207, 27),
            (285, 183, 26),
            (367, 139, 26),
            (303, 117, 25),
        ],
    ),
    "352e7": (
        649,
        [
            (277, 259, 23),
            (399, 248, 24),
            (337, 242, 24),
            (186, 205, 23),
            (365, 188, 23),
            (304, 178, 23),
            (256, 139, 23),
            (390, 132, 23),
            (222, 87, 23),
            (320, 302, 23),
            (211, 262, 23),
            (247, 204, 23),
            (195, 144, 23),
            (329, 120, 23),
            (282, 79, 23),
            (242, 313, 23),
        ],
    ),
    "d7bf5": (
        236,
        [
            (351, 338, 20),
            (299, 320, 20),
            (246, 309, 20),
            (275, 203, 19),
            (331, 188, 20),
            (384, 184, 20),
            (248, 158, 19),
            (367, 134, 20),
            (382, 82, 20),
            (340, 284, 20),
            (404, 270, 20),
            (266, 261, 20),
            (312, 238, 20),
            (364, 235, 20),
            (437, 185, 20),
            (298, 145, 20),
            (229, 228, 20),
        ],
    ),
}
REF = {
    "082a3": 118,
    "0c2ff": 101,
    "294ea": 348,
    "4f3ca": 142,
    "62499": 98,
    "6610e": 258,
    "78d9b": 124,
    "9f8c3": 69,
    "a099b": 343,
    "a76bd": 205,
    "aaa65": 396,
    "c5bbb": 191,
    "c8499": 342,
    "cf0d1": 92,
    "d2a3a": 146,
    "f7b14": 171,
}
angles = np.arange(48) * np.pi / 24
unit = np.stack([np.cos(angles), np.sin(angles)], 1)
basis = np.column_stack([np.ones(48), unit, np.cos(2 * angles), np.sin(2 * angles)])
radii = np.linspace(0.55, 1.45, 37)
outer = np.linspace(1.0, 2.25, 41)


def sample(channel, xy):
    return (
        cv2.remap(
            channel,
            xy.reshape(-1, xy.shape[-2], 2).astype("f"),
            None,
            cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )
        .reshape(xy.shape[:-1])
        .astype("f")
    )


def refine(image, cls, center, axes, start=False):
    b, g, r = cv2.split(image)
    red = cv2.subtract(r, cv2.max(b, g))
    for _ in range(5 if start else 2):
        vectors = unit @ axes
        points = (
            center[:, None, None, :]
            + vectors[:, :, None, :] * radii[None, None, :, None]
        )
        signal = np.where(
            cls[:, None, None] == 0, sample(red, points) * 1.8, sample(g, points)
        )
        # Ring contrast along each ray. Suppress the character and the light floor.
        score = signal[:, :, 5:-5] - 0.5 * (signal[:, :, :-10] + signal[:, :, 10:])
        score *= np.exp(-(((radii[5:-5] - 1) / (0.225 if start else 0.14)) ** 2))
        ix = score.argmax(2)
        weight = np.clip((score.max(2) - 14) / 70, 0, 1)
        delta = radii[5:-5][ix] - 1
        mat = basis.T * weight[:, None, :]
        coeff = np.linalg.solve(
            mat @ basis + np.eye(5) * 1.25, mat @ delta[:, :, None]
        )[:, :, 0]
        center += np.einsum("ij,ijk->ik", coeff[:, 1:3], axes) * 0.72
        scale, x, y = coeff[:, 0], coeff[:, 3], coeff[:, 4]
        change = np.stack([scale + x, y, y, scale - x], 1).reshape(-1, 2, 2)
        axes += 0.68 * change @ axes
    return center, axes, weight.mean(1)


def move(prev, gray, center, axes):
    pts = (center[:, None, :] + 0.84 * (unit[::4] @ axes)).reshape(-1, 2).astype("f")
    nxt, ok, err = cv2.calcOpticalFlowPyrLK(
        prev, gray, pts, None, winSize=(19, 19), maxLevel=2
    )
    valid = (
        (ok.ravel() > 0) & (err.ravel() < 32) & (np.linalg.norm(nxt - pts, axis=1) < 45)
    )
    if valid.sum() < 10:
        raise ValueError("insufficient optical flow")
    H, _ = cv2.findHomography(pts[valid], nxt[valid], cv2.RANSAC, 1.6)
    if H is None:
        raise ValueError("lost homography")
    # Differential of the map transports each ellipse, even across camera rotation.
    num = center @ H[:2, :2].T + H[:2, 2]
    den = center @ H[2, :2, None] + H[2, 2]
    center = num / den
    jac = (H[:2, :2] - center[:, :, None] * H[2, :2]) / den[:, :, None]
    return center, axes @ jac.transpose(0, 2, 1)


def boxes_for(gray, center, axes):
    vectors = unit @ axes
    pts = center[:, None, None, :] + vectors[:, :, None, :] * outer[None, None, :, None]
    light = sample(gray, pts) > 99
    # Estimate the direction and depth of the visible side wall from exposed arcs.
    edge = light[:, :, :-1] & light[:, :, 1:]
    dist = outer[edge.argmax(2)]
    valid = edge.any(2) & (dist >= 1.08) & (dist < 2.16)
    normals = unit @ np.linalg.inv(axes).transpose(0, 2, 1)
    radius = np.linalg.norm(axes, axis=1)
    major = np.linalg.svd(axes, compute_uv=False)[:, 0]
    a = normals * major[:, None, None]
    extra = np.clip(dist - 1.17, 0, 0.85)
    shift = np.zeros(2)
    for iteration in range(4):
        mask = valid if not iteration else valid & ((a @ shift) > -0.04)
        X = a[mask]
        if len(X) < 6:
            break
        shift = np.linalg.lstsq(X, extra[mask], rcond=None)[0]
        if np.linalg.norm(shift) > 0.7:
            shift *= 0.7 / np.linalg.norm(shift)
    offset = major[:, None] * shift
    low = center - 1.22 * radius + np.minimum(0, offset)
    high = center + 1.22 * radius + np.maximum(0, offset)
    return np.column_stack((low, high))


def track(key, files):
    if key in SEEDS:
        ref, seed = SEEDS[key]
        centers = np.array(seed, float)[:, :2]
        axes = np.array([np.eye(2) * s[2] for s in seed])
        cls = np.repeat([0, 1], list(map(int, TARGET[key])))
    else:
        ref = REF[key]
        boxes = np.loadtxt(files[ref])
        cls = boxes[:, 0].astype(int)
        centers = boxes[:, 1:3] * 640 - [0, 140]
        axes = np.array([np.diag(v) * 640 * 0.392 for v in boxes[:, 3:]])
    records = {}
    for direction in [1, -1]:
        center, ax = centers.copy(), axes.copy()
        prev = None
        for i in range(ref, len(files) if direction == 1 else -1, direction):
            im = cv2.imread(str(OUT / "images" / (files[i].stem + ".jpg")))[140:500]
            gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
            if prev is not None:
                center, ax = move(prev, gray, center, ax)
            center, ax, quality = refine(im, cls, center, ax, prev is None)
            boxes = boxes_for(gray, center, ax)
            records[i] = np.column_stack((cls, boxes, quality, center))
            prev = gray
    return np.stack([records[i] for i in range(len(files))])


def run(keys):
    cv2.setNumThreads(2)
    for key in keys:
        files = sorted((OUT / "labels").glob(key + "*.txt"))
        arr = track(key, files)
        np.save(REPORT / (key + ".npy"), arr)
        print(
            key,
            len(arr),
            np.round(np.percentile(arr[:, :, 5], [0, 5, 50]), 2),
            np.round(np.min(arr[:, :, 5], axis=0), 2),
            flush=True,
        )


if __name__ == "__main__":
    run(sys.argv[1:] or [*SEEDS, *REF])
