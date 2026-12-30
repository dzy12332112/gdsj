"""PC only. Export the red/white model to a fixed-shape graph for Nano."""
import argparse
import hashlib
import json
import shutil
import tempfile
from pathlib import Path

from ultralytics import YOLO


def main():
    home = Path.home() / 'Desktop/ultralytics-main/ultralytics/models/yolo/detect'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('weights', nargs='?', type=Path,
                        default=home / 'runs/detect/train8/weights/best.pt')
    args = parser.parse_args()
    height,width = 640,640
    # Ultralytics exports next to the .pt. Keep training runs read-only.
    with tempfile.TemporaryDirectory() as d:
        src = Path(d) / 'chess.pt'
        shutil.copyfile(str(args.weights), str(src))
        model = YOLO(str(src))
        ckpt = model.ckpt
        epoch = ckpt.get('epoch', -1) + 1
        # Stripped best.pt files store epoch=-1 but retain the matching validation row.
        if not epoch:
            metric = 'metrics/mAP50-95(B)'
            history = ckpt.get('train_results') or {}
            score = (ckpt.get('train_metrics') or {}).get(metric)
            matches = [e for e, value in zip(history.get('epoch', []), history.get(metric, []))
                       if score is not None and score == value]
            if len(matches) == 1:
                epoch = int(matches[0])
        info = dict(source='/'.join(args.weights.parts[-3:]), epoch=epoch,
                    date=ckpt.get('date'), classes=['red', 'white'],
                    weights_sha256=hashlib.sha256(src.read_bytes()).hexdigest())
        if model.names != {0: 'red', 1: 'white'}:
            raise ValueError('Need exactly 0=red and 1=white, got %r' % model.names)
        dest = model.export(format='onnx', opset=12, dynamic=False, imgsz=[height,width],
                            end2end=False, simplify=True, device='cpu', nms=False)
        import onnxruntime as ort
        output = ort.InferenceSession(str(dest), providers=['CPUExecutionProvider']).get_outputs()
        if len(output) != 1 or output[0].shape != [1, 6, sum((height//i)*(width//i) for i in (8,16,32))]:
            raise ValueError('Unexpected model output: %s' % output[0].shape)
        target = Path(__file__).with_name('chess.onnx')
        info['onnx_sha256'] = hashlib.sha256(Path(dest).read_bytes()).hexdigest()
        shutil.copyfile(str(dest), str(target))
        target.with_name('model.json').write_text(json.dumps(info, indent=2)+'\n', encoding='utf8')
        print(info)


if __name__ == '__main__':
    main()
