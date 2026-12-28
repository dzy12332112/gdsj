"""Reproduce the bundled weights from the original 1917x1078 screenshot."""

import sys

from model import WEIGHTS, cv2, network, np, patch, tensor, torch

# Manual training boxes only. No frame coordinates are used at inference.
RED = [(644, 349, 162, 152), (876, 411, 165, 157), (736, 662, 181, 182)]
WHITE = [(888, 230, 154, 142), (1186, 388, 168, 157), (1002, 601, 178, 177)]


def train(path):
    im = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_COLOR)
    if im is None or im.shape[:2] != (1078, 1917):
        raise ValueError(
            "Expected the original screenshot. Adapt RED and WHITE for other images."
        )
    rng = np.random.default_rng(42)
    torch.manual_seed(42)
    torch.set_num_threads(4)
    data, labels = [], []
    for i in range(3600):
        cls = i % 3
        if cls < 2:
            p = patch(im, (RED, WHITE)[cls][rng.integers(3)])
        elif rng.random() < 0.5:
            p = patch(im, (rng.integers(120, 450), rng.integers(40, 820), 120, 120))
        else:
            p = np.full((32, 32, 3), rng.integers(100, 230), np.uint8)
            cv2.circle(p, (16, 16), 16, (35, 35, 35), -1)
            if rng.random() < 0.6:
                cv2.circle(p, (14, 10), int(rng.integers(1, 6)), (220, 220, 220), -1)
        m = cv2.getRotationMatrix2D(
            (15.5, 15.5), rng.uniform(0, 360), rng.uniform(0.92, 1.1)
        )
        m[:, 2] += rng.uniform(-1, 1, 2)
        p = cv2.warpAffine(p, m, (32, 32), borderMode=cv2.BORDER_REPLICATE)
        p = p * rng.uniform(0.65, 1.4) * rng.uniform(0.91, 1.09, 3) + rng.uniform(
            -18, 25
        )
        p = np.clip(p + rng.normal(0, 3, p.shape), 0, 255).astype(np.uint8)
        if rng.random() < 0.5:
            p = cv2.GaussianBlur(p, (3, 3), 0.8)
        data.append(p)
        labels.append(cls)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    x, y = tensor(data).to(device), torch.tensor(labels, device=device)
    net = network().to(device)
    opt = torch.optim.Adam(net.parameters(), lr=0.003)
    for epoch in range(14):
        for ids in torch.randperm(len(y), device=device).split(96):
            loss = torch.nn.functional.cross_entropy(net(x[ids]), y[ids])
            opt.zero_grad()
            loss.backward()
            opt.step()
    torch.save(net.cpu().state_dict(), WEIGHTS)


if __name__ == "__main__":
    train(sys.argv[1])
