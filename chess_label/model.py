from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn

WEIGHTS = Path(__file__).with_name("pieces.pt")


def network():
    return nn.Sequential(
        nn.Conv2d(3, 12, 3, padding=1),
        nn.ReLU(),
        nn.MaxPool2d(2),
        nn.Conv2d(12, 24, 3, padding=1),
        nn.ReLU(),
        nn.MaxPool2d(2),
        nn.Conv2d(24, 32, 3, padding=1),
        nn.ReLU(),
        nn.AdaptiveAvgPool2d(2),
        nn.Flatten(),
        nn.Linear(128, 3),
    )


def tensor(patches):
    return torch.from_numpy(np.stack(patches)).permute(0, 3, 1, 2).float() / 255


def patch(image, box):
    x, y, w, h = box
    return cv2.resize(
        image[y : y + h, x : x + w], (32, 32), interpolation=cv2.INTER_AREA
    )
