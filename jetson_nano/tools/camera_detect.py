"""Live YOLO detection. Press Q or Esc to exit."""

import argparse
import time
import tkinter as tk
from pathlib import Path

import cv2
import torch
from PIL import Image, ImageTk
from ultralytics import YOLO


WEIGHTS = (Path.home() / "Desktop/ultralytics-main/ultralytics/models/yolo"
           / "detect/runs/detect/train6/weights/best.pt")
WINDOW = "YOLO - Q / Esc to exit"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", type=Path, default=WEIGHTS)
    parser.add_argument("--camera", type=int, default=0)
    parser.add_argument("--conf", type=float, default=0.25)
    parser.add_argument("--frames", type=int, default=0, help="0 runs until closed")
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error(f"Missing weights: {args.weights}")
    if not 0 <= args.conf <= 1:
        parser.error("--conf must be between 0 and 1")

    device = "cuda:0" if torch.cuda.is_available() else "cpu"
    print(f"Loading {args.weights} on {device}", flush=True)
    model = YOLO(str(args.weights))
    window = tk.Tk()
    window.title(WINDOW)
    display = tk.Label(window)
    display.pack()
    running = True

    def stop(event=None):
        nonlocal running
        running = False

    window.protocol("WM_DELETE_WINDOW", stop)
    for key in ("<Escape>", "q", "Q"):
        window.bind(key, stop)
    camera = cv2.VideoCapture(args.camera)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"Cannot open camera {args.camera}. Check camera permissions or try --camera 1.")
        count = 0
        fps = 0.0
        previous = time.perf_counter()
        while running and (not args.frames or count < args.frames):
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError("Camera frame read failed")
            result = model.predict(frame, imgsz=640, conf=args.conf, device=device,
                                   verbose=False, save=False)[0]
            view = result.plot()
            now = time.perf_counter()
            current = 1 / (now - previous)
            fps = current if count < 2 else 0.9 * fps + 0.1 * current
            previous = now
            count += 1
            cv2.putText(view, f"FPS {fps:.1f}   Objects {len(result.boxes)}",
                        (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            image = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(view, cv2.COLOR_BGR2RGB)))
            display.configure(image=image)
            window.update()
        print(f"Processed {count} frames")
    finally:
        camera.release()
        window.destroy()


if __name__ == "__main__":
    main()
