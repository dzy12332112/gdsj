# Jetson Nano 三轮全向车 · full1
默认原版 Nano、Ubuntu 18.04、JetPack 4.6.x、ROS1 Melodic desktop-full、串口版 N10。需先安装 ROS 和 JetPack，配置可用的软件源。脚本也可指定 ROS_DISTRO=noetic。将压缩包解压到无空格路径，所有命令在解压目录运行。

## 本版使用要点

先换用配套的 STM32 工程并重新编译烧录。保持车体固定，关闭其他指令源，运行 `bash run.sh diag` 查看 `fw=full1`。若仍是 `fw=cal3`，旧下位机还在执行原限速。未开启 ROS 节点时，此检查会发送零速帧。已启动节点时，会输出 `/chassis/diag`。

旧工作空间的软链接可能仍指向旧源码。若换目录解压，建议在每个终端先执行 `export OMNI_WS="$HOME/omni_nano_full1_ws"`，再按下文安装和启动。若继续使用旧工作空间，先用 `readlink -f` 核对 `src/omni_chassis` 和 `src/omni_keyboard`。安装脚本检测到路径冲突会退出。

| 入口 | 行为 |
|---|---|
| `bash run.sh key` | 初始平移 0.20 m/s、旋转 0.7 rad/s。+ 或 = 增加平移，- 降低，每次 0.05 m/s。] 增加旋转，[ 降低，每次 0.1 rad/s。可减到零，无原来的 0.45 m/s 上限。调档本身发零速。 |
| ROS `/cmd_vel` | 按原单位传递三轴指令。非有限或无法编码的数值改发零速。串口每字段最多 9 个十进制数字，通常保留 5 位小数。 |
| `bash run.sh nav` | `robot.launch` 在启动 move_base 前用 `scripts/dwa_bound.py` 读取本机 DWA 支持的各轴、平移合速度和角速度范围。请配套使用启动文件，单独加载 YAML 会遗漏这些参数。 |
| 诊断 | `V` 是收到的指令，`M1` 至 `M3` 依次显示目标 RPM、实测 RPM、PWM 和计数增量，`ccr` 为有符号千分比，±1000 为满幅。 |

导航仍使用动态窗口、加速度、局部地图和碰撞检查。它不会强制选择满速。动态参数如给出无穷大或极大浮点值，启动脚本用串口五位小数格式的有限范围代替。可在 ROS 终端运行 `rosparam get /move_base/DWAPlannerROS` 核对本机最终参数。手动和直接发布速度的控制链路不经过 DWA。

**先排查一号轮异常。** 旧记录 `calibration/low_172215.md` 显示 26% PWM 时曾接近停转。检查机械卡滞、供电、驱动限流、编码器方向和轮组允许转速，保持可靠固定、防护和独立断电。满幅输出和满载车速尚未通过实车验收。闭环在持续反向或疑似堵转时会锁停，故障码 1 至 3 表示对应轮反向，4 至 6 表示对应轮疑似堵转。先撤去指令并排查原因，再复位。

## 接线和固件
重新编译桌面工程并烧录，旧 HEX 可能仍会自动运动。默认 ROS_CH340=1，使用板载 CH340 的 Type-C 接 Jetson（USART3，115200 8N1），雷达接独立 USB。旧固件调试数据只供观察，不能通过 CH340 控制。改回 ROS_CH340=0 时 PA2 接 RX、PA3 接 TX，共地并改 BASE_PORT=/dev/ttyTHS1。确认串口未被 nvgetty 等进程占用。用户需有 dialout 和 video 权限，加入组后重新登录。端口和安装位姿可在每个终端设置，角度按 yaw pitch roll 弧度，位置按 x y z 米。
```bash
export BASE_PORT=/dev/ttyUSB0 LASER_PORT=/dev/ttyACM0
export LASER_POSE='0 0 0.20 0 0 0'
bash run.sh install
bash run.sh base
```
安装会联网拉取 https://github.com/Lslidar/Lslidar_ROS1_driver/tree/N10_V1.0 ，默认工作空间 ~/omni_nano_ws。另开终端 source ~/omni_nano_ws/devel/setup.bash，检查 rostopic hz /scan、rostopic hz /odom 和 rosrun tf tf_echo odom base_link。首次架空验证方向，正向、左移、逆时针分别对应正 x、y、yaw。确认前方物体在 laser_link 转换后位于车头正前。实测修改 nav.yaml 中两处 robot_radius，默认 0.22m 不代表实车尺寸。

## 运行
每次只开一个 base、mapping、amcl 或 nav。先 Ctrl+C 退出 base。
1. bash run.sh mapping，另开终端 bash run.sh key，W/S 前后、A/D 左右、Q/E 旋转、Z/C 前斜向、用 + / - 调整平移、[ / ] 调整旋转，按住连续运动，松手发送零速，空格停，X 退出。使用支持按键重复的终端。
2. 有图形桌面时另开 bash run.sh rviz。缓慢走完环境并回到起点。保持建图运行，另开 bash run.sh save 保存 maps/site.yaml 和 pgm，再退出键盘和建图。
3. bash run.sh amcl 仅定位，或 bash run.sh nav 同时定位导航。可用 MAP=/绝对路径/site.yaml 覆盖地图路径。重新开 RViz，在 2D Pose Estimate 拖出初始位置方向，确认激光和墙对齐，再用 2D Nav Goal。不要同时运行键盘和导航。
4. /cmd_vel 发送 V,vx,vy,wz 换行，/odom 来自 O,vx,vy,wz，单位 m/s、rad/s。TF 为 map 到 odom 到 base_link 到 laser_link。full1 固件在 450 ms 未收到有效速度更新后将闭环输出清零。仍需准备独立急停，断开前确认停车。可在 ROS 终端执行
```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```


## 标定和回归

### 三轮悬空批测

在 Jetson 脚本目录运行 `python3 batch_lift80.py` 只预览计划。实测须确认三轮可靠架空、无接触、可独立断电、没有其他控制源。仅在能收到 `m1raw` 且支持编码器回退的新版固件上运行 `python3 batch_lift80.py --lifted-ready /dev/ttyUSB0`。此命令会实际驱动电机。每档轮流测三轮双向的 400 ms 与 600 ms，按占空比递增。8% 到 80% 共 32 档、384 项，另外在低档插入 16 次 M1 独立闭环 A/B 短测。

每次停车后同步保存到 `calibration/batch80`。串口收发在 serial.tsv（时间、测点、收发、JSON 转义字节），诊断帧在 frames.tsv，结果和中断原因在 results.jsonl。原目录重跑时跳过已完成项及已被保护停止的轮子。IMU 关闭或掉线时保留诊断记录，使用编码器继续测速。上电校准期间保持静止。串口故障排查后可在原目录继续。更换固件或硬件后做独立对照时另选 `--output` 目录，勿覆盖旧结果。停止程序仍应核对车轮及实际输出归零。

测试结束后在相同目录运行 `python3 review_batch80.py` 从原始串口帧重算末四个区间均速、核对单轮输出，生成两张查表文件、配对误差和缺测清单。若指定了其他实验目录，用 `review_batch80.review(Path(...))` 并传入对应路径。400 ms 和 600 ms 的末段均值分别保留，不将两个时间窗口混成稳态曲线。

- `ground_cal.py` 中百分比可选 1 至 100，末尾可单独指定一个动作 F、B、L、R、A 或 C。省略动作会进行多段测试。单轮 `lift_batch.py` 可显式选择轮号与正负千分比，范围为 ±1 至 ±1000。原 24 点批次仍可重现。开环脉冲最长 400 ms，依赖静止检查、定时及零速取消，不使用闭环堵转判断。
- `cal3.py`、`verify_lift.py`、`recheck.py` 和地面测试脚本保留原实验测点。固定转速阈值不再中止采样，仍会检查指令、异常帧和停车等条件。旧标定报告和原始数据未改动，报告中的旧限制只描述当时的版本。
- 本目录运行 `python3 -B -m unittest discover -v` 即可离线验证。测试模拟 ROS、键盘和串口，不打开真实设备。
