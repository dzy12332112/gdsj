"""Apply corrections to reviewed frames only, keeping the initial archive intact."""

import csv
import io
import zipfile
import cv2
import numpy as np
from track_batch import REPORT, OUT, REF, SEEDS


def fit(gray, tracks):
    # Prefer a complete silhouette when separated from its neighbors.
    mask = (gray < 92).astype("uint8")
    cs = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    contours = [(c, cv2.boundingRect(c)) for c in cs if cv2.contourArea(c) > 180]
    result = []
    for cls, x, y, a, b, q, cx, cy in tracks:
        w, h = a - x, b - y
        for c, (u, v, s, t) in contours:
            if not (
                0.81 * w < s < 1.32 * w
                and 0.81 * h < t < 1.5 * h
                and s * t < 1.65 * w * h
            ):
                continue
            if (
                abs(u + s / 2 - x - w / 2) > 0.29 * w
                or abs(v + t / 2 - y - h / 2) > 0.29 * h
            ):
                continue
            if not 0.53 < cv2.contourArea(c) / (s * t) < 0.91:
                continue
            if cv2.pointPolygonTest(c, (cx, cy), False) < 0:
                continue
            x, y, a, b = u, v, u + s, v + t
            break
        else:
            # Snap exposed sides of an otherwise touching piece to the floor boundary.
            for dim in (0, 1):
                m = mask if dim == 0 else mask.T
                lo, hi, mid, span = (x, a, cy, h) if dim == 0 else (y, b, cx, w)
                strip = m[max(0, round(mid - 0.24 * span)) : round(mid + 0.24 * span)]
                if not len(strip):
                    continue
                dist = max(3, round(0.16 * (hi - lo)))
                ends = []
                for side, d in [(lo, 1), (hi, -1)]:
                    start = max(1, round(side) - dist)
                    end = min(m.shape[1], round(side) + dist)
                    if start >= end:
                        ends.append(side)
                        continue
                    dif = (
                        strip[:, start:end].astype(int) - strip[:, start - 1 : end - 1]
                    ) * d
                    rows, cols = np.where(dif > 0)
                    if len(rows) > 0.3 * len(strip):
                        side = start + np.percentile(cols, 20 if d == 1 else 80)
                    ends.append(side)
                if dim == 0:
                    x, a = ends
                else:
                    y, b = ends
        x, a = np.clip(np.rint([x, a]), 0, 640).astype(int)
        y, b = np.clip(np.rint([y, b]), 0, 360).astype(int)
        if a - x < 6 or b - y < 6:
            continue
        result.append((int(cls), x, y, a, b))
    return result


def edge_piece(gray, cls):
    cs = cv2.findContours(
        (gray < 90).astype("uint8"), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )[0]
    hits = []
    for contour in cs:
        x, y, w, h = cv2.boundingRect(contour)
        if x < 60 and y < 120 and 23 <= w <= 60 and 24 <= h <= 58:
            hits.append((w * h, (cls, x, y, x + w, y + h)))
    if hits:
        return max(hits)[1]


def write(stem, im, boxes):
    rows = []
    for cls, x, y, a, b in boxes:
        y += 140
        b += 140
        color = [(0, 80, 255), (255, 210, 0)][cls]
        rows.append(
            f"{cls} {(x + a) / 1280:.8f} {(y + b) / 1280:.8f} {(a - x) / 640:.8f} {(b - y) / 640:.8f}\n"
        )
        cv2.rectangle(im, (x, y), (a - 1, b - 1), color, 2)
        cv2.putText(
            im,
            str(cls),
            (x + 2, y + 13),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.43,
            color,
            1,
            cv2.LINE_AA,
        )
    for folder, ext, buf in [
        (
            "preview",
            ".jpg",
            cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes(),
        ),
        ("labels", ".txt", "".join(rows).encode("ascii")),
    ]:
        dest = OUT / folder / (stem + ext)
        tmp = dest.with_suffix(".partial")
        tmp.write_bytes(buf)
        tmp.replace(dest)


def apply():
    cache = {}
    with zipfile.ZipFile(REPORT / "before_relabel.zip") as z:
        rows = list(
            csv.reader(io.StringIO(z.read("review/frames.csv").decode("utf-8-sig")))
        )[1:]
    changes = 0
    for name, idx, _, _, _, _, flags, stem in rows:
        key = name[:5]
        i = int(idx)
        extra = (key in ("7838f", "f57b9") and 108 <= i <= 137) or (
            key == "a76bd" and 332 <= i <= 382
        )
        # Include neighboring frames of the verified short runs of undersized rims.
        spans = {
            "082a3": (0, 55),
            "aaa65": (0, 62),
            "4f3ca": (208, 230),
            "c5bbb": (0, 125),
            "c8499": (190, 225),
            "d2a3a": (0, 110),
        }
        first, last = spans.get(key, (-1, -1))
        if not flags and not extra and not first <= i <= last:
            continue
        img = cv2.imread(str(OUT / "images" / (stem + ".jpg")))
        gray = cv2.cvtColor(img[140:500], cv2.COLOR_BGR2GRAY)
        if extra:
            cls = int(key == "a76bd")
            old = np.loadtxt(OUT / "labels" / (stem + ".txt")).reshape(-1, 5)
            boxes = [
                (
                    int(t),
                    round(640 * (x - w / 2)),
                    round(640 * (y - h / 2)) - 140,
                    round(640 * (x + w / 2)),
                    round(640 * (y + h / 2)) - 140,
                )
                for t, x, y, w, h in old
                if x > 0.17
            ]
            if key == "a76bd":
                if key not in cache:
                    cache[key] = np.load(REPORT / (key + ".npy"))
                boxes = fit(gray, cache[key][i])
            hit = edge_piece(gray, cls)
            if hit:
                boxes.append(hit)
        elif key in REF or key in SEEDS:
            if key not in cache:
                cache[key] = np.load(REPORT / (key + ".npy"))
            tracks = cache[key]
            current = tracks[i].copy()
            neighborhood = tracks[max(0, i - 3) : i + 4]
            offsets = neighborhood[:, :, 1:5] - np.tile(
                neighborhood[:, :, 6:8], (1, 1, 2)
            )
            current[:, 1:5] = np.tile(current[:, 6:8], (1, 2)) + np.median(
                offsets, axis=0
            )
            boxes = fit(gray, current)
        else:
            continue
        write(stem, img, boxes)
        changes += 1
    print(changes, "updated")


if __name__ == "__main__":
    apply()
