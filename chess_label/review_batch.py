"""Audit this batch against manually reviewed board inventories. Never modify output."""

from pathlib import Path
from collections import defaultdict
import hashlib
import csv
import json
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "output"
REPORT = ROOT / "review"
# Red, white counts based on visible main groups in the reference frames.
TARGET = dict(
    item.split("=")
    for item in """
082a3=84 0c2ff=34 16725=65 294ea=73 352e7=97
4f3ca=57 5beeb=44 62499=65 64677=45 6610e=33
7838f=33 78d9b=98 9f8c3=42 a099b=97 a76bd=65
aaa65=33 c5bbb=52 c8499=66 ca88f=45 cf0d1=34
d2a3a=53 d625a=34 d7bf5=98 f57b9=33 f7b14=65
52423=56 54f1e=45 5a808=56 5c4f7=86 62ac4=33 a19a9=55 c5752=66
""".split()
)


def check(path, prev, target):
    boxes = np.array(
        [list(map(float, line.split())) for line in path.read_text().splitlines()]
    ).reshape(-1, 5)
    cls, x, y, w, h = boxes.T
    assert np.isin(cls, [0, 1]).all() and (w > 0).all() and (h > 0).all()
    assert (
        min(
            [
                1,
                *list(x - w / 2),
                *list(y - h / 2),
                *list(1 - x - w / 2),
                *list(1 - y - h / 2),
            ]
        )
        >= -1e-6
    )
    r, b = int(sum(cls == 0)), int(sum(cls == 1))
    flags = []
    if r + b < sum(target):
        flags.append("少框")
    elif r + b > sum(target):
        flags.append("多框")
    elif [r, b] != target:
        flags.append("配色数量异常")
    if len(boxes):
        area = w * h
        if max(area) > 2.55 * np.median(area) or min(area) < 0.34 * np.median(area):
            flags.append("框面积异常")
        if len(prev):
            d = np.linalg.norm(boxes[:, None, 1:3] - prev[None, :, 1:3], axis=2)
            j = d.argmin(1)
            near = d.min(1) < 0.32 * np.sqrt(area)
            if np.any(near & (prev[j, 0] != cls)):
                flags.append("相邻帧变色")
            ratio = area / (prev[j, 3] * prev[j, 4])
            if np.any(near & ((ratio < 0.6) | (ratio > 1.67))):
                flags.append("框大小突变")
        im = cv2.imread(str(OUT / "images" / f"{path.stem}.jpg"))
        assert im.shape == (640, 640, 3)
        for t, a, c, u, v in boxes:
            crop = im[
                round((c - 0.38 * v) * 640) : round((c + 0.38 * v) * 640),
                round((a - 0.38 * u) * 640) : round((a + 0.38 * u) * 640),
            ]
            blue, green, red = cv2.split(
                cv2.resize(crop, (24, 24), interpolation=cv2.INTER_AREA)
            )
            color = (cv2.subtract(red, cv2.max(blue, green)) > 27).mean()
            if (t == 1 and color > 0.12) or (t == 0 and color < 0.025):
                flags.append("字色可疑")
                break
    return [path.stem, r, b, flags], boxes


def main():
    REPORT.mkdir(exist_ok=True)
    files = defaultdict(list)
    for p in sorted((OUT / "labels").glob("*.txt")):
        files[p.stem.rsplit("_", 2)[0]].append(p)
    seen = {}
    results = []
    with (REPORT / "frames.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "视频",
                "帧号从0起",
                "预期红",
                "预期白",
                "检出红",
                "检出白",
                "疑点",
                "文件名",
            ]
        )
        # Preserve the original video numbering in the review page.
        order = {key: i for i, key in enumerate(TARGET)}
        for name, paths in sorted(files.items(), key=lambda item: order[item[0][:5]]):
            target = list(map(int, TARGET[name[:5]]))
            video = ROOT / "videos" / (name + ".mp4")
            digest = hashlib.sha256(video.read_bytes()).hexdigest()
            dup = seen.get(digest, "")
            seen.setdefault(digest, name)
            cap = cv2.VideoCapture(str(video))
            excluded = (REPORT / "excluded" / "labels").glob(
                paths[0].stem.rsplit("_", 1)[0] + "_*.txt"
            )
            ids = [int(p.stem.split("_")[-1]) for p in [*paths, *excluded]]
            assert sorted(ids) == list(range(int(cap.get(cv2.CAP_PROP_FRAME_COUNT))))
            cap.release()
            frames = []
            prev = []
            last = -2
            for path in paths:
                i = int(path.stem.split("_")[-1])
                if i != last + 1:
                    prev = []
                last = i
                row, prev = check(path, prev, target)
                frames.append(row)
                writer.writerow(
                    [name, i, *target, *row[1:3], "、".join(row[3]), row[0]]
                )
            stats = [
                sum(bool(a[3]) and a[3][0] == tag for a in frames)
                for tag in ("少框", "多框", "配色数量异常")
            ]
            stats.append(sum(bool(a[3]) for a in frames) - sum(stats))
            print(name[:5], target, len(frames), stats, dup[:5], flush=True)
            results.append(
                dict(name=name, target=target, dup=dup, frames=frames, stats=stats)
            )
    page = (ROOT / "review_template.html").read_text(encoding="utf8")
    (REPORT / "index.html").write_text(
        page.replace("/*DATA*/", json.dumps(results, ensure_ascii=False)),
        encoding="utf8",
    )


if __name__ == "__main__":
    main()
