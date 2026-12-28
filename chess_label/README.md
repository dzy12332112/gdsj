# 象棋视频自动标注

把视频放进 videos 文件夹，双击 run.bat 即可处理全部视频。也可以将单个视频或文件夹拖到 run.bat。所有视频共用 output/images、output/labels、output/preview，直接写入这三个目录。也可以在本工具目录打开 PowerShell 指定输出位置。

    conda run --no-capture-output -n yolo26 python label.py "D:\视频" "D:\标注结果"

其他电脑可在 Python 3.10 环境安装依赖后用 python label.py 输入目录 输出目录 运行。

    python -m pip install numpy opencv-python "torch>=2.1"

- 递归读取视频，每帧生成同名 images/*.jpg、labels/*.txt、preview/*.jpg。文件名由视频名、路径与内容生成的标识、从零开始的帧号组成。同一路径的同一视频再次运行只补缺失文件，已有标签保留。移动或更改视频会产生新标识。需要更换类别顺序或重新标注时，请用命令行指定新的空输出目录。
- images 等比例缩放并用灰色补边至 640×640。YOLO 每行依次是类别、中心 x、中心 y、宽、高，按补边后的 640 归一化。空标签表示没有检出，请检查是否漏标。preview 只用于核对。
- 黑底红字 0（橙红框），黑底白字 1（青蓝框）。加 --swap 交换编号。--confidence 0.8 是默认分类阈值。
- OpenCV 在缩放后的有效画面寻找深色近圆轮廓，PyTorch 卷积网络区分红字、白字和背景。模型随工具提供，无需下载权重。只用一张截图的六枚棋子及增强样本训练。适合浅色背景、棋子分开的画面。相接、遮挡、较暗地面或短边小于 13 像素的棋子容易漏检。正式训练前抽查不同视频的 preview 和空标签帧。
- python verify.py 原截图路径 可复测。train.py 仅用于使用原始 1917×1078 截图重新训练，会覆盖 pieces.pt。换图需同步更新手工框和背景采样区域。

新版使用距离变换分离相接棋子，沿不同方向寻找外缘并拟合椭圆。结合网络和字色对比度分类，--confidence 控制网络分支的置信度阈值。遇到框突然缩小时会检查上一帧同色棋子的位置。画面边缘的残缺棋子仍需人工复核。


## 当前 25 段视频的复核
打开 review/index.html 查看。review/before_relabel.zip 保存第一次修正前的标签、预览和复核记录。track_batch.py 按本批参考帧做双向跟踪，relabel_batch.py 依据备份中的疑点和人工核对区间更新输出，review_batch.py 重新生成报告。前两步依赖本批视频和初始标注，重新执行会覆盖对应帧的后续修改。新视频仍使用 run.bat 的通用检测，不能沿用这批视频的坐标和数量。
