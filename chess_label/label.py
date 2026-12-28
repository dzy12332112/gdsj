"""Batch video to 640x640 YOLO dataset for dark pieces with red/white markings."""

import argparse
import hashlib
import sys
from pathlib import Path

import cv2
import numpy as np
import torch

from model import WEIGHTS, network, patch, tensor

SIZE = 640
EXTENSIONS = set(
    ".mp4 .mov .mkv .avi .m4v .webm .mpg .mpeg .ts .mts .wmv .flv .3gp".split()
)
COLORS = [(0, 80, 255), (255, 210, 0)]  # BGR


def load_model():
    torch.set_num_threads(2)
    net = network()
    net.load_state_dict(torch.load(WEIGHTS, map_location="cpu", weights_only=True))
    return net.eval()


def candidates(image):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    # Fill enclosed lettering, keeping narrow channels between adjacent pieces.
    boxes = []
    for level in (78, 112):
        add_boxes(gray, boxes, level)
    return boxes


def add_boxes(gray, boxes, level):
    height, width = gray.shape
    mask = cv2.threshold(gray, level, 255, cv2.THRESH_BINARY_INV)[1]
    contours = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)[0]
    for c in contours:
        if 0 < cv2.contourArea(c, oriented=True) < gray.size * 0.12:
            cv2.drawContours(mask, [c], 0, 255, -1)
    distance = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    smooth = cv2.GaussianBlur(distance, (9, 9), 2)
    peaks = cv2.dilate(smooth, np.ones((17, 17), np.uint8))
    ys, xs = np.where((smooth == peaks) & (smooth > 10))
    for x, y in sorted(zip(xs, ys), key=lambda p: -distance[p[1], p[0]]):
        r = float(distance[y, x])
        if min(x, y, width - 1 - x, height - 1 - y) < r * 0.65:
            continue
        if any(
            abs(x - a - w / 2) < 0.41 * w and abs(y - b - h / 2) < 0.41 * h
            for a, b, w, h in boxes
        ):
            continue
        box = outline(mask, int(x), int(y), r)
        if box:
            a, b, w, h = box
            for i, j, u, v in boxes:
                if abs(a + w / 2 - i - u / 2) < 0.48 * max(w, u) and abs(
                    b + h / 2 - j - v / 2
                ) < 0.48 * max(h, v):
                    break
            else:
                boxes.append(box)


angles = np.linspace(0, 2 * np.pi, 96, endpoint=False)
rays = (
    np.stack((np.cos(angles), np.sin(angles)), axis=1)[:, None, :]
    * np.linspace(0.75, 2, 64)[None, :, None]
)


def outline(mask, x, y, r):
    height, width = mask.shape
    # Follow each ray to the first background pixel. Ignore rays entering neighbors.
    points = np.rint(rays * r + [x, y]).astype(np.int32)
    outside = (
        mask[points[:, :, 1].clip(0, height - 1), points[:, :, 0].clip(0, width - 1)]
        == 0
    )
    idx = outside.argmax(axis=1)
    valid = outside.any(axis=1) & (idx < 34)
    if valid.sum() < 30:
        return None
    edge = points[np.arange(len(idx)), idx][valid].astype(np.float32)
    for _ in range(2):
        (cx, cy), (w, h), angle = cv2.fitEllipseDirect(edge)
        if (
            not 1.25 * r < min(w, h)
            or max(w, h) > 4 * r
            or np.hypot(cx - x, cy - y) > 0.75 * r
        ):
            return None
        t = np.deg2rad(angle)
        c, s = np.cos(t), np.sin(t)
        u, v = (edge - [cx, cy]).T
        err = np.abs(np.hypot((u * c + v * s) / w, (v * c - u * s) / h) * 2 - 1)
        edge = edge[err < 0.11]
        if len(edge) < 28:
            return None
    a = np.hypot(w * c, h * s) / 2
    b = np.hypot(w * s, h * c) / 2
    left, top = max(0, round(cx - a)), max(0, round(cy - b))
    return left, top, min(width, round(cx + a)) - left, min(height, round(cy + b)) - top


@torch.inference_mode()
def detect(image, net, confidence):
    boxes = candidates(image)
    if not boxes:
        return []
    patches = [patch(image, b) for b in boxes]
    probs = net(tensor(patches)).softmax(1).numpy()
    found = []
    for (x, y, w, h), scores, p in zip(boxes, probs, patches):
        b, g, r = cv2.split(p[4:28, 4:28])
        red = np.mean(cv2.subtract(r, cv2.max(b, g)) > 30)
        base = float(np.percentile(g, 10))
        white = np.mean((g > base + 65) & (b > base + 55))
        if base > 82 or max(red, white) < 0.045:
            continue
        # Reject partial side views with no complete visible face.
        if (
            min(x, y, image.shape[1] - x - w, image.shape[0] - y - h) <= 1
            and max(red, white) < 0.16
        ):
            continue
        cls = int(scores.argmax())
        if cls == 2 or scores[cls] < confidence:
            if red > 0.09:
                cls = 0
            elif white > 0.09 and red < 0.02:
                cls = 1
            else:
                continue
        elif red > 0.12:
            cls = 0
        elif white > 0.10 and red < 0.02:
            cls = 1
        found.append((cls, x + w / 2, y + h / 2, w, h))
    return found


def stabilize(boxes, previous, im):
    height, width = im.shape[:2]
    gray = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    # Correct sudden rim loss only for a nearby, actually detected same-color piece.
    result = []
    for cls, x, y, w, h in boxes:
        for color, a, b, u, v in previous:
            if cls != color or abs(x - a) > 0.24 * u or abs(y - b) > 0.24 * v:
                continue
            if 0.28 * u * v < w * h < 0.68 * u * v and w < 0.88 * u and h < 0.88 * v:
                left, top = round(a - u / 2), round(b - v / 2)
                if 0 <= left <= width - u and 0 <= top <= height - v:
                    roi = gray[top : top + v, left : left + u]
                    if np.mean(roi < 95) > 0.44:
                        x, y, w, h = a, b, u, v
            break
        result.append((cls, x, y, w, h))
    previous[:] = result
    return result


def annotate(frame, net, confidence=0.8, swap=False, previous=None):
    height, width = frame.shape[:2]
    scale = SIZE / max(height, width)
    w, h = max(1, round(width * scale)), max(1, round(height * scale))
    dx, dy = (SIZE - w) // 2, (SIZE - h) // 2
    resized = cv2.resize(
        frame, (w, h), interpolation=cv2.INTER_AREA if scale < 1 else cv2.INTER_LINEAR
    )
    image = cv2.copyMakeBorder(
        resized,
        dy,
        SIZE - h - dy,
        dx,
        SIZE - w - dx,
        cv2.BORDER_CONSTANT,
        value=(114, 114, 114),
    )
    preview = image.copy()
    rows = []
    boxes = detect(resized, net, confidence)
    if previous is not None:
        boxes = stabilize(boxes, previous, resized)
    for cls, x, y, bw, bh in boxes:
        x, y = x + dx, y + dy
        label = cls ^ int(swap)
        rows.append(
            f"{label} {x / SIZE:.8f} {y / SIZE:.8f} {bw / SIZE:.8f} {bh / SIZE:.8f}\n"
        )
        left, top = int(x - bw / 2), int(y - bh / 2)
        color = COLORS[cls]
        cv2.rectangle(preview, (left, top), (left + bw - 1, top + bh - 1), color, 2)
        cv2.putText(
            preview,
            f"{label} {('red', 'white')[cls]}",
            (min(left, 575), top - 5 if top > 16 else top + 14),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            2,
            cv2.LINE_AA,
        )
    return image, "".join(rows), preview


def process(video, prefix, output, net, confidence, swap):
    cap = cv2.VideoCapture(str(video))
    quarantine = Path(__file__).resolve().parent / "review" / "excluded" / "labels"
    use_filter = output.resolve() == Path(__file__).resolve().parent / "output"
    previous = []
    count = empty = objects = skipped = 0
    try:
        if not cap.isOpened():
            raise ValueError("无法打开视频")
        expected = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            name = f"{prefix}_{count:08d}"
            targets = [
                output / folder / (name + ext)
                for folder, ext in (
                    ("images", ".jpg"),
                    ("preview", ".jpg"),
                    ("labels", ".txt"),
                )
            ]
            if (use_filter and (quarantine / (name + ".txt")).is_file()) or all(
                p.is_file() for p in targets
            ):
                count += 1
                skipped += 1
                continue
            image, labels, preview = annotate(frame, net, confidence, swap, previous)
            for folder, pixels in (("images", image), ("preview", preview)):
                if (output / folder / (name + ".jpg")).exists():
                    continue
                cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tofile(
                    str(output / folder / (name + ".jpg"))
                )
            if not targets[2].exists():
                targets[2].write_text(labels, encoding="ascii")
            count += 1
            empty += int(not labels)
            objects += labels.count("\n")
            if count % 100 == 0:
                print(f"{video.name}  {count}/{expected} 帧", flush=True)
        print(
            f"{video.name}  {count} 帧，跳过 {skipped} 帧，新处理 {objects} 个框，{empty} 帧未检出"
        )
        if not count or (expected > 0 and count < expected):
            raise ValueError(f"仅解码 {count} 帧，视频报告 {expected} 帧，请检查文件")
    finally:
        cap.release()


def run(source, output, confidence=0.8, swap=False):
    inputs = [source] if source.is_file() else source.rglob("*")
    videos = sorted(p for p in inputs if p.is_file() and p.suffix.lower() in EXTENSIONS)
    if not videos:
        raise ValueError(f"没有找到视频 {source}")
    folders = [output / d for d in ("images", "labels", "preview")]
    net = load_model()
    for d in folders:
        d.mkdir(parents=True, exist_ok=True)
    failed = 0
    for i, video in enumerate(videos, 1):
        print(f"[{i}/{len(videos)}] {video}", flush=True)
        try:
            identity = (
                str(video.resolve()).casefold()
                if sys.platform == "win32"
                else str(video.resolve())
            )
            digest = hashlib.sha256(identity.encode())
            with video.open("rb") as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(chunk)
            process(
                video,
                f"{video.stem[:64]}_{digest.hexdigest()[:12]}",
                output,
                net,
                confidence,
                swap,
            )
        except (ValueError, cv2.error) as exc:
            print(f"{video}  {exc}", file=sys.stderr)
            failed += 1
    return int(failed > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="视频文件夹")
    parser.add_argument("output", type=Path, help="输出目录")
    parser.add_argument("--confidence", type=float, default=0.8)
    parser.add_argument("--swap", action="store_true", help="白字 0，红字 1")
    args = parser.parse_args()
    if not 0 <= args.confidence <= 1:
        parser.error("--confidence 需在 0 到 1 之间")
    try:
        sys.exit(run(args.source, args.output, args.confidence, args.swap))
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
