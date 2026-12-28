"""Run with the supplied screenshot path as the only argument."""

import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

from label import run, annotate, load_model
from train import RED, WHITE


def check(sample):
    full = cv2.imdecode(np.fromfile(sample, np.uint8), cv2.IMREAD_COLOR)
    frame = full[35:985, 116:1804]
    net = load_model()
    for gain in (0.6, 1, 1.3):
        _, labels, _ = annotate(cv2.convertScaleAbs(full, alpha=gain), net)
        assert sorted(r[0] for r in labels.splitlines()) == list("000111")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        videos = root / "视频"
        output = root / "结果"
        for sub in ("A", "B"):
            folder = videos / sub
            folder.mkdir(parents=True)
            writer = cv2.VideoWriter(
                str(folder / "棋子.mp4"),
                cv2.VideoWriter_fourcc(*"mp4v"),
                10,
                (1688, 950),
            )
            assert writer.isOpened()
            for gain in (0.7, 1, 1.2):
                writer.write(cv2.convertScaleAbs(frame, alpha=gain))
            writer.write(np.full_like(frame, 165))
            writer.release()
        assert run(videos, output) == 0
        for folder in output.iterdir():
            assert len(list(folder.iterdir())) == 8
        for label in (output / "labels").glob("*.txt"):
            for sub in ("images", "preview"):
                image = cv2.imdecode(
                    np.fromfile(output / sub / (label.stem + ".jpg"), np.uint8),
                    cv2.IMREAD_COLOR,
                )
                assert image.shape == (640, 640, 3)
            rows = label.read_text().splitlines()
            if label.stem.endswith("00000003"):
                assert not rows
                continue
            assert len(rows) == 6, rows
            for cls, boxes in enumerate((RED, WHITE)):
                for x, y, w, h in boxes:
                    expected = np.array(
                        [
                            (x + w / 2 - 116) / 1688,
                            (y + h / 2 - 35) / 950 * 360 / 640 + 140 / 640,
                            w / 1688,
                            h / 950 * 360 / 640,
                        ]
                    )
                    assert any(
                        int(r[0]) == cls
                        and np.allclose(
                            np.array(r.split()[1:], float), expected, atol=0.012
                        )
                        for r in rows
                    ), rows
        assert {d.name for d in output.iterdir()} == {"images", "labels", "preview"}
        label = next((output / "labels").glob("*.txt"))
        label.write_text("0 0.5 0.5 0.2 0.2")
        preview = output / "preview" / (label.stem + ".jpg")
        preview.unlink()
        assert run(videos, output) == 0
        assert preview.is_file() and label.read_text() == "0 0.5 0.5 0.2 0.2"
        assert run(videos / "A" / "棋子.mp4", output) == 0
        for folder in output.iterdir():
            assert len(list(folder.iterdir())) == 8
    print("OK")


if __name__ == "__main__":
    check(sys.argv[1])
