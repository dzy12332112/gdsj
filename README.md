# 三轮全向车
- 上位机源码在 [jetson_nano](jetson_nano/)，部署见 [JETSON.md](jetson_nano/JETSON.md)。原 v2 压缩包中的 ground_cal_v2.py 对应 ground_cal.py。
- 象棋视觉使用 Jetson Nano 直连 USB 摄像头和 TensorRT，见 [部署与测速](jetson_nano/chess/README.md)。
- 下位机源码在 [stm32_f407](stm32_f407/)，运行其中的 build.ps1 生成 build/car.hex。Keil 和 CubeMX 工程名保留 guangdiansheji。
- archive 保存原始部署包和整理前的 GCC 构建产物。
