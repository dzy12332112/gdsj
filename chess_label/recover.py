"""Recheck the original isolated frames against silhouettes and adjacent labels."""

import csv
import zipfile
from collections import Counter
import numpy as np
import cv2
from review_batch import REPORT, OUT, TARGET
import relabel_batch

E = REPORT / "excluded"
R = REPORT / "recovery"
# Verified visible character intervals for pieces outside the main group.
EXTRA = {
    "7838f": (0, (0, 0, 105, 82), [(92, 96), (107, 139)]),
    "a76bd": (1, (0, 55, 95, 155), [(325, 384)]),
    "a19a9": (1, (450, 0, 600, 40), [(250, 272)]),
}
EXTRA["f57b9"] = EXTRA["7838f"]


def load(path):
    data = np.loadtxt(path).reshape(-1, 5)
    corners = np.rint(
        (data[:, [1, 2, 1, 2]] + data[:, [3, 4, 3, 4]] * [-0.5, -0.5, 0.5, 0.5]) * 640
    ) - [0, 140, 0, 140]
    return np.column_stack([data[:, 0], corners]).astype(int)


def nearby(stem, boxes):
    prefix, fr = stem.rsplit("_", 1)
    votes = np.zeros((len(boxes), 2), int)
    centers = (boxes[:, 1:3] + boxes[:, 3:]) / 2
    sizes = boxes[:, 3:] - boxes[:, 1:3]
    for offset in (-3, -1, 1, 3):
        filename = f"{prefix}_{int(fr) + offset:08d}.txt"
        path = E / "labels" / filename
        if not path.exists():
            path = OUT / "labels" / filename
        if not path.exists():
            continue
        other = load(path)
        xy = (other[:, 1:3] + other[:, 3:]) / 2
        distances = np.linalg.norm(
            (centers[:, None] - xy[None, :]) / sizes[:, None], axis=2
        )
        for i, j in enumerate(distances.argmin(axis=1)):
            if distances[i, j] < 0.43:
                votes[i, other[j, 0]] += 1
    return votes


def boundary(gray, box, cls):
    x, y, r, b = box
    contours = cv2.findContours(
        (gray[y:b, x:r] < 95).astype("uint8"),
        cv2.RETR_EXTERNAL,
        cv2.CHAIN_APPROX_SIMPLE,
    )[0]
    hits = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 120]
    if cls == 1 and x > 0:
        hits = [q for q in hits if q[1] == 0]
    if not hits:
        return None
    u, v, w, h = max(hits, key=lambda q: q[2] * q[3])
    return cls, x + u, y + v, x + u + w, y + v + h


def calibrate(stem, reason, im, old):
    key = stem[:5]
    i = int(stem.split("_")[-1])
    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    extra = None
    if reason.startswith("边缘"):
        cls, roi, ranges = EXTRA[key]
        if not any(lo <= i <= hi for lo, hi in ranges):
            return None, "边缘棋子只露出局部，无法可靠分色"
        x, y, r, b = roi
        old = np.array(
            [
                q
                for q in old
                if not (x <= (q[1] + q[3]) / 2 < r and y <= (q[2] + q[4]) / 2 < b)
            ]
        )
        extra = boundary(gray, roi, cls)
        if extra is None:
            return None, "边缘轮廓不连续"
    if list(np.bincount(old[:, 0], minlength=2)) != list(map(int, TARGET[key])):
        return None, "主体数量异常"
    votes = nearby(stem, old)
    out = []
    # Refit against actual pixels. Do not snap to an adjacent disk or to a character.
    contours = cv2.findContours(
        (gray < 94).astype("uint8"), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
    )[0]
    candidates = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 100]
    for j, (t, x, y, a, b) in enumerate(old):
        w, h = a - x, b - y
        for u, v, s, height in candidates:
            if (
                abs(x + w / 2 - u - s / 2) > 0.13 * w
                or abs(y + h / 2 - v - height / 2) > 0.13 * h
            ):
                continue
            if not 0.87 * w <= s <= 1.24 * w or not 0.87 * h <= height <= 1.24 * h:
                continue
            x, y, a, b = u, v, u + s, v + height
            break
        patch = cv2.resize(im[y:b, x:a], (40, 40))[4:36, 4:36]
        blue, green, red = cv2.split(patch)
        ratio = np.mean(cv2.subtract(red, cv2.max(blue, green)) > 16)
        light = np.mean(green > 109)
        unclear = (t == 0 and ratio < 0.045) or (
            t == 1 and (light < 0.055 or ratio > 0.15)
        )
        if unclear and (votes[j, t] < 2 or votes[j, 1 - t] > 0):
            return None, "字色与相邻帧无法交叉确认"
        if (a - x) * (b - y) < 150 or np.std(green) < 5:
            return None, "可见轮廓过小或无纹理"
        out.append((t, x, y, a, b))
    if extra:
        out.append(extra)
    return out, "已校正" if not np.array_equal(out, old) or extra else "已复核原框"


def stage():
    R.mkdir(exist_ok=True)
    for d in ["labels", "preview"]:
        (R / d).mkdir(exist_ok=True)
    relabel_batch.OUT = R
    entries = list(csv.reader(open(E / "excluded.csv", encoding="utf-8-sig")))[1:]
    results = []
    for stem, reason in entries:
        im = cv2.imread(str(E / "images" / (stem + ".jpg")))
        old = load(E / "labels" / (stem + ".txt"))
        boxes, note = calibrate(stem, reason, im[140:500], old)
        if boxes:
            relabel_batch.write(stem, im, boxes)
            assert np.array_equal(load(R / "labels" / (stem + ".txt")), boxes)
        results.append([stem, reason, note, len(old), len(boxes or [])])
    with open(R / "status.csv", "w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["文件名", "原移出原因", "复核结果", "原框数", "恢复框数"])
        w.writerows(results)
    print(Counter(r[2] for r in results), sum(r[4] - r[3] for r in results if r[4]))


def restore():
    entries = list(csv.reader(open(R / "status.csv", encoding="utf-8-sig")))[1:]
    todo = [s for s, _, _, _, n in entries if int(n)]
    assert len(set(todo)) == len(todo)
    for stem in todo:
        for folder, ext in [
            ("images", ".jpg"),
            ("labels", ".txt"),
            ("preview", ".jpg"),
        ]:
            assert (E / folder / (stem + ext)).is_file()
            assert not (OUT / folder / (stem + ext)).exists()
            if folder != "images":
                assert (R / folder / (stem + ext)).is_file()
    if not (R / "initial.zip").exists():
        with zipfile.ZipFile(R / "initial.zip", "x") as z:
            for folder in ("labels", "images", "preview"):
                for p in (E / folder).iterdir():
                    z.write(p, folder + "/" + p.name)
            for name in ("excluded.csv", "frames.csv", "index.html"):
                z.write(E / name, name)
    with zipfile.ZipFile(R / "initial.zip") as z:
        assert z.testzip() is None
    original = R / "original"
    for d in ("labels", "preview"):
        (original / d).mkdir(parents=True, exist_ok=True)
        assert not any((original / d).iterdir())
    moves = []
    for stem in todo:
        for d, ext in [("labels", ".txt"), ("preview", ".jpg")]:
            name = stem + ext
            moves.extend(
                [(E / d / name, original / d / name), (R / d / name, OUT / d / name)]
            )
        moves.append((E / "images" / (stem + ".jpg"), OUT / "images" / (stem + ".jpg")))
    completed = []
    try:
        for src, dst in moves:
            assert REPORT in src.resolve().parents and dst.resolve().parent.parent in (
                original,
                OUT,
            )
            src.rename(dst)
            completed.append((src, dst))
    except Exception:
        for src, dst in reversed(completed):
            dst.rename(src)
        raise
    with (E / "excluded.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["文件名", "移出原因"])
        writer.writerows((s, note) for s, _, note, _, n in entries if not int(n))
    print("Restored", len(todo), flush=True)


if __name__ == "__main__":
    import sys

    if "--restore" in sys.argv:
        restore()
    else:
        stage()
