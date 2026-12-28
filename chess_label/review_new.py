"""Follow verified first-frame identities in the seven additional clips."""

from review_batch import OUT, REPORT, TARGET, cv2, np
from scipy.optimize import linear_sum_assignment
from relabel_batch import write
import zipfile
import sys

KEYS = "52423 54f1e 5a808 5c4f7 62ac4 a19a9 c5752".split()
archive = REPORT / "before_new_review.zip"


def backup():
    with zipfile.ZipFile(archive, "x") as z:
        for key in KEYS:
            for p in sorted((OUT / "labels").glob(key + "*.txt")):
                for f in [p, OUT / "preview" / (p.stem + ".jpg")]:
                    z.write(f, f.name)


def advance(old, new, boxes):
    centers = boxes[:, 1:3]
    grid = np.array([(x, y) for x in [-0.27, 0, 0.27] for y in [-0.27, 0, 0.27]])
    pts = (centers[:, None] + grid * boxes[:, None, 3:]).reshape(-1, 2).astype("f")
    dst, ok, err = cv2.calcOpticalFlowPyrLK(
        old, new, pts, None, winSize=(19, 19), maxLevel=3
    )
    valid = (ok.ravel() > 0) & (err.ravel() < 38)
    assert valid.sum() >= 6
    H, _ = cv2.findHomography(pts[valid], dst[valid], cv2.RANSAC, 1.65)
    assert H is not None
    den = centers @ H[2, :2, None] + H[2, 2]
    centers = (centers @ H[:2, :2].T + H[:2, 2]) / den
    jac = (H[:2, :2] - centers[:, :, None] * H[2, :2]) / den[:, :, None]
    sizes = np.linalg.norm(jac * boxes[:, None, 3:], axis=2)
    return np.column_stack((boxes[:, 0], centers, sizes))


def correct(pred, seen):
    distance = np.linalg.norm(
        (pred[:, None, 1:3] - seen[None, :, 1:3]) / pred[:, None, 3:], axis=2
    )
    ratio = seen[None, :, 3:] / pred[:, None, 3:]
    score = distance + 0.3 * np.abs(np.log(ratio)).sum(2)
    i, j = linear_sum_assignment(score)
    keep = (
        (distance[i, j] < 0.4)
        & (ratio[i, j].min(1) > 0.74)
        & (ratio[i, j].max(1) < 1.34)
    )
    i, j = i[keep], j[keep]
    result = pred.copy()
    if len(i) >= 3:
        # Estimate camera-induced residual using the visible group.
        result[:, 1:3] += np.median(seen[j, 1:3] - pred[i, 1:3], axis=0)
        result[:, 3:] *= np.median(ratio[i, j], axis=0)
    result[i, 1:] = seen[j, 1:]
    return result, len(i)


def run(key, z):
    files = sorted((OUT / "labels").glob(key + "*.txt"))
    records = []
    prev = None
    matches = []
    for t, p in enumerate(files):
        im = cv2.imread(str(OUT / "images" / (p.stem + ".jpg")), cv2.IMREAD_GRAYSCALE)[
            140:500
        ]
        seen = np.fromstring(z.read(p.name).decode(), sep=" ").reshape(-1, 5)
        seen[:, 1:] *= 640
        seen[:, 2] -= 140
        if t == 0:
            assert list(np.bincount(seen[:, 0].astype(int))) == list(
                map(int, TARGET[key])
            )
            track = seen
            hits = len(track)
        else:
            pred = advance(prev, im, track)
            track, hits = correct(pred, seen)
        matches.append(hits)
        records.append(track)
        prev = im
    a = np.array(records)
    np.save(REPORT / (key + "_new.npy"), a)
    print(
        key,
        len(files),
        min(matches),
        np.where(np.array(matches) < len(track) * 0.65)[0][:16],
        np.round([a[:, :, 3:].min(), a[:, :, 3:].max()]),
        flush=True,
    )


def render(key):
    from relabel_batch import fit

    tracks = np.load(REPORT / (key + "_new.npy"))
    files = sorted((OUT / "labels").glob(key + "*.txt"))
    assert len(files) == len(tracks)
    for i, (p, track) in enumerate(zip(files, tracks)):
        im = cv2.imread(str(OUT / "images" / (p.stem + ".jpg")))
        gray = cv2.cvtColor(im[140:500], cv2.COLOR_BGR2GRAY)
        # Similar pieces on one plane: perspective scale varies smoothly over the group.
        centers = track[:, 1:3]
        A = np.column_stack([centers, np.ones(len(track))])
        sizes = np.median(tracks[max(i - 2, 0) : i + 3, :, 3:], axis=0)
        pred = np.median(sizes, axis=0)
        for _ in range(3):
            good = (np.abs(sizes / pred - 1) < 0.24).all(1)
            if good.sum() < 5:
                break
            pred = A @ np.linalg.lstsq(A[good], sizes[good], rcond=None)[0]
        sizes = np.where(np.abs(sizes / pred - 1) > 0.17, pred, sizes)
        estimates = np.column_stack(
            [
                track[:, 0],
                centers - sizes / 2,
                centers + sizes / 2,
                np.ones(len(track)),
                centers,
            ]
        )
        boxes = fit(gray, estimates)
        if key == "a19a9" and 254 <= i <= 268:
            # Another white piece partially enters at the upper edge.
            contours = cv2.findContours(
                (gray[:45, 450:590] < 90).astype("uint8"),
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE,
            )[0]
            x, y, w, h = max(
                (cv2.boundingRect(c) for c in contours if cv2.boundingRect(c)[1] == 0),
                key=lambda b: b[2] * b[3],
            )
            if w >= 28 and h >= 15:
                boxes.append((1, x + 450, y, x + w + 450, y + h))
        write(p.stem, im, boxes)
    print("rendered", key, len(files), flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(2)
    if not archive.exists():
        backup()
    with zipfile.ZipFile(archive) as z:
        for key in sys.argv[1:] or KEYS:
            if key not in KEYS:
                raise ValueError(key)
            run(key, z)
            render(key)
