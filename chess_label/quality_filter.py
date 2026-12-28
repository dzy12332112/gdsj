from review_batch import OUT, REPORT, cv2, np, csv
from collections import Counter


def scan():
    with open(REPORT / "quality.csv", "w", newline="", encoding="utf8") as f:
        writer = csv.writer(f)
        for row in list(csv.reader(open(REPORT / "frames.csv", encoding="utf-8-sig")))[
            1:
        ]:
            stem = row[-1]
            im = cv2.imread(str(OUT / "images" / (stem + ".jpg")))
            labels = np.loadtxt(OUT / "labels" / (stem + ".txt")).reshape(-1, 5)
            boxes = np.round(
                (
                    labels[:, [1, 2, 1, 2]]
                    + labels[:, [3, 4, 3, 4]] * [-0.5, -0.5, 0.5, 0.5]
                )
                * 640
            ).astype(int)
            margin = min(
                boxes[:, 1].min() - 140,
                500 - boxes[:, 3].max(),
                boxes[:, 0].min(),
                640 - boxes[:, 2].max(),
            )
            patches = np.stack(
                [cv2.resize(im[y:b, x:a], (28, 28)) for x, y, a, b in boxes]
            )
            gray = patches[:, :, :, 1]
            core = gray[:, 4:24, 4:24]
            red = patches[:, 4:24, 4:24, 2].astype(int) - np.maximum(
                patches[:, 4:24, 4:24, 0], core
            )
            strength = np.where(
                labels[:, 0] == 0, (red > 21).mean((1, 2)), (core > 120).mean((1, 2))
            )
            dark = gray < 99
            edges = np.stack(
                [
                    dark[:, 10:18, 1:5],
                    dark[:, 10:18, -5:-1],
                    dark[:, 1:5, 10:18].transpose(0, 2, 1),
                    dark[:, -5:-1, 10:18].transpose(0, 2, 1),
                ]
            )
            side = edges.mean((2, 3)).min()
            writer.writerow(
                [
                    stem,
                    row[6],
                    margin,
                    round(strength.min(), 4),
                    round(dark.mean((1, 2)).min(), 4),
                    round(side, 4),
                    round((core > 145).mean((1, 2)).max(), 4),
                ]
            )


def reason(stem, flags, margin, strength, dark, side, bright):
    key = stem[:5]
    i = int(stem.split("_")[-1])
    if (
        "多框" in flags
        or (key in ("7838f", "f57b9") and 90 <= i <= 145)
        or (key == "a76bd" and 323 <= i <= 386)
        or (key == "a19a9" and 246 <= i <= 275)
    ):
        return "边缘额外棋子或残缺入镜"
    if margin == 0:
        return "贴边或截断"
    if flags and not (key == "4f3ca" and flags == "框面积异常"):
        return "复核提示 " + flags
    if strength < 0.105:
        return "字色不清"
    if dark < 0.345 or bright > 0.65:
        return "强反光或框内底色过少"
    if side == 0 and dark < 0.45:
        return "疑似框偏或边缘过亮"
    return ""


def select():
    selected = {}
    with (REPORT / "quality.csv").open(encoding="utf8") as f:
        for stem, flags, *values in csv.reader(f):
            issue = reason(stem, flags, *map(float, values))
            if issue:
                selected[stem] = issue
    return selected


def quarantine(selected):
    import shutil

    dest = REPORT / "excluded"
    dest.mkdir(exist_ok=False)
    moves = []
    for folder, ext in [("labels", ".txt"), ("images", ".jpg"), ("preview", ".jpg")]:
        (dest / folder).mkdir()
        for stem in selected:
            src = OUT / folder / (stem + ext)
            assert src.resolve().parent == OUT / folder and src.is_file()
            moves.append((src, dest / folder / src.name))
    for file in ["frames.csv", "index.html"]:
        shutil.copy2(REPORT / file, dest / file)
    with (dest / "excluded.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["文件名", "移出原因"])
        w.writerows(selected.items())
    completed = []
    try:
        for src, target in moves:
            src.rename(target)
            completed.append((src, target))
    except Exception:
        for src, target in reversed(completed):
            target.rename(src)
        raise


if __name__ == "__main__":
    import sys

    scan()
    filtered = select()
    print(len(filtered), Counter(filtered.values()))
    if "--apply" in sys.argv:
        quarantine(filtered)
