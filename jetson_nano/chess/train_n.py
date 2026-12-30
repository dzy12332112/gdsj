from pathlib import Path

from ultralytics import YOLO


def main():
    root = Path(__file__).resolve().parent
    source = root if (root / "yolo26n.pt").is_file() else (
        Path.home() / "Desktop/ultralytics-main/ultralytics/models/yolo/detect"
    )
    model = YOLO(str(source / "yolo26n.pt"))
    model.train(
        data=str(source / "datasets" / "chess" / "data.yaml"),
        project=str(root / "training_n" / "runs"),
        name="chess26n",
        epochs=100,
        imgsz=640,
        device=0,
        workers=8,
        batch=8,
        patience=50,

        # 红字、白字是分类依据，保留色相和饱和度差异，适度模拟明暗变化。
        hsv_h=0.01,
        hsv_s=0.15,
        hsv_v=0.30,
        bgr=0.0,

        # 保留黑色棋身和椭圆轮廓，减少极端缩放、截断和不真实的拍摄角度。
        degrees=8.0,
        translate=0.10,
        scale=0.30,
        shear=1.0,
        perspective=0.0001,
        flipud=0.0,
        fliplr=0.5,

        # 减少拼接边界，避免叠图或剪切遮住棋面文字。
        mosaic=0.25,
        close_mosaic=20,
        mixup=0.0,
        cutmix=0.0,
        copy_paste=0.0,

        cos_lr=True,
        optimizer="auto",
    )


if __name__ == "__main__":
    main()
