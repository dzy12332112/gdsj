# Jetson Nano 三轮全向车 · full1
默认原版 Nano、Ubuntu 18.04、JetPack 4.6.x、ROS1 Melodic desktop-full、串口版 N10。需先安装 ROS 和 JetPack，配置可用的软件源。脚本也可指定 ROS_DISTRO=noetic。将压缩包解压到无空格路径，所有命令在解压目录运行。

## 本版使用要点

先换用配套的 STM32 工程并重新编译烧录。保持车体固定，关闭其他指令源，运行 `bash run.sh diag` 查看 `fw=full1`、`m2rev=12`、`gcal=3`、`lift=0` 和 `fault=0`。若仍是 `fw=cal3`，旧下位机还在执行原限速。未开启 ROS 节点时，此检查会发送零速帧。已启动节点时，会输出 `/chassis/diag`。

旧工作空间的软链接可能仍指向旧源码。若换目录解压，建议在每个终端先执行 `export OMNI_WS="$HOME/omni_nano_full1_ws"`，再按下文安装和启动。若继续使用旧工作空间，先用 `readlink -f` 核对 `src/omni_chassis` 和 `src/omni_keyboard`。安装脚本检测到路径冲突会退出。

| 入口 | 行为 |
|---|---|
| `bash run.sh key` | 初始平移 0.20 m/s、旋转 0.7 rad/s。+ 或 = 增加平移，- 降低，每次 0.05 m/s。] 增加旋转，[ 降低，每次 0.1 rad/s。可减到零，无原来的 0.45 m/s 上限。调档本身发零速。 |
| ROS `/cmd_vel` | 收到里程计和诊断帧后按原单位传递三轴指令。任一反馈超过 250 ms、故障、校准中或看门狗超时时，回调只发送零速。IMU 掉线可继续使用编码器。非有限或无法编码的数值改发零速。串口每字段最多 9 个十进制数字，通常保留 5 位小数。 |
| `bash run.sh nav` | `robot.launch` 在启动 move_base 前用 `scripts/dwa_bound.py` 读取本机 DWA 支持的各轴、平移合速度和角速度范围。请配套使用启动文件，单独加载 YAML 会遗漏这些参数。 |
| 诊断 | `V` 是收到的指令，`M1` 至 `M3` 依次显示目标 RPM、实测 RPM、PWM 和计数增量，`ccr` 为有符号千分比，±1000 为满幅。 |

导航仍使用动态窗口、加速度、局部地图和碰撞检查。它不会强制选择满速。动态参数如给出无穷大或极大浮点值，启动脚本用串口五位小数格式的有限范围代替。可在 ROS 终端运行 `rosparam get /move_base/DWAPlannerROS` 核对本机最终参数。手动和直接发布速度的控制链路不经过 DWA。

**先排查一号轮异常。** 旧记录 `calibration/low_172215.md` 显示 26% PWM 时曾接近停转。检查机械卡滞、供电、驱动限流、编码器方向和轮组允许转速，保持可靠固定、防护和独立断电。满幅输出和满载车速尚未通过实车验收。当前 `hold=1` 固件不会自动锁停，诊断中的 `fault=0` 不能证明轮组正常。

## 接线和固件
重新编译桌面工程并烧录，旧 HEX 可能仍会自动运动。默认 ROS_CH340=1，使用板载 CH340 的 Type-C 接 Jetson（USART3，115200 8N1），雷达接独立 USB。旧固件调试数据只供观察，不能通过 CH340 控制。改回 ROS_CH340=0 时 PA2 接 RX、PA3 接 TX，共地并改 BASE_PORT=/dev/ttyTHS1。确认串口未被 nvgetty 等进程占用。用户需有 dialout 和 video 权限，加入组后重新登录。端口和安装位姿可在每个终端设置，角度按 yaw pitch roll 弧度，位置按 x y z 米。
```bash
export BASE_PORT=/dev/ttyUSB0 LASER_PORT=/dev/ttyACM0
export LASER_POSE='0.03 0 0.15 0 0 0'
export IMU_POSE='-0.07 0.03 0 0 0 0'
bash run.sh install
bash run.sh base
```
安装会联网拉取 https://github.com/Lslidar/Lslidar_ROS1_driver/tree/N10_V1.0 ，默认工作空间 ~/omni_nano_ws。另开终端 source ~/omni_nano_ws/devel/setup.bash，检查 rostopic hz /scan、rostopic hz /odom 和 rosrun tf tf_echo odom base_link。首次架空验证方向，正向、左移、逆时针分别对应正 x、y、yaw。确认前方物体在 laser_link 转换后位于车头正前。实测修改 nav.yaml 中两处 robot_radius，默认 0.22m 不代表实车尺寸。

以质心的地面投影为 base_link 原点，X 向前、Y 向左、Z 向上。雷达中心在前方 3 cm、离地 15 cm。IMU 在后方 7 cm、左侧 3 cm，高度暂用 0。安装角沿用零值。平面里程计使用陀螺仪角速度，传感器平移偏置不参与角速度换算。

## 键盘方向与故障恢复

下位机报告 `track=3` 时，键盘窗口显示 `STM32 track=3`，键盘和导航都通过 /cmd_vel 向下位机传递原始目标。下位机统一负责起步和纠偏，键盘不再叠加补偿。松键超时、空格和退出仍发零速。切换前先退出旧键盘，烧录后重新启动。可用 `~/map.sh --check` 检查版本。运动和停车后约 0.65 秒内的按键、速度指令、里程计和下位机诊断保存在 `~/omni/logs/drive_*.jsonl`。日志中的 errors 只表示键盘自身的补偿，板端控制时为零。轮胎打滑时要结合激光和现场量测判断实际偏差。

旧固件回退到键盘直行纠偏，仅对 W、S、A、D 生效。每次按下以当时的车头为基准，根据里程计航向、角速度和横向偏移修正速度。默认从 0.20 m/s 起步，持续按键时约 0.20 秒升到 0.50 m/s。航向误差单位为弧度，横向误差单位为米。

Line assist v2 使用这次负载和地面的七段横移激光记录，将 A、D 的前后串扰按每米 0.11 米补偿。A 略向前给速，D 略向后给速，合速度不变。遥控内部同步修正横向误差估计，不改 ROS 的 /odom 和 TF。IMU 正常时横移起步提供反向角速度补偿，0.35 秒内退出。换负载或地面后应重测。按空格后始终发零，仍可能有机械滑行。

W 前进、S 后退、A 左移、D 右移，俯视 E 逆时针、Q 顺时针。键盘和导航使用 ROS 的前正、左正、逆时针正。实车这三个方向在下位机协议里均为负值。串口桥对发送的 V 帧和接收的 O 帧分别做一次符号换算，再用修正后的反馈积分位姿、发布里程计和 TF。所有按键的实际串口方向保持不变，Z/C 也同步换算。切换版本后从静止状态新建地图，不要沿用旧方向建出的地图。

默认遥控目标为 0.50 m/s 和 1.6 rad/s，每按一次 + 或 - 改变 0.05 m/s，每按一次 ] 或 [ 改变 0.1 rad/s。窗口显示 M2 目标转速、反馈转速、PWM 和计数。支持故障码的固件首次出现故障或故障码变化时，键盘节点将最近 100 帧底盘诊断和当时的按键写入 `~/omni/logs/teleop_*.log`。按键是收帧时的采样，实际下位机指令查看同一行的 V 字段。

横移起步调整版诊断帧含 `side=1`。该版 `hold=1, ack=0`，不支持软件解除故障。`bash run.sh recover` 仅供支持手动恢复的旧版 `ack=1` 固件在停车排障后使用。

## 运行
每次只开一个 base、mapping、amcl 或 nav。先 Ctrl+C 退出 base。
1. bash run.sh mapping，另开终端 bash run.sh key，W/S 前后、A/D 左右、Q/E 旋转、Z/C 前斜向、用 + / - 调整平移、[ / ] 调整旋转，按住连续运动，松手发送零速，空格停，X 退出。使用支持按键重复的终端。
2. 有图形桌面时另开 bash run.sh rviz。缓慢走完环境并回到起点。保持建图运行，另开 bash run.sh save 保存 maps/site.yaml 和 pgm，再退出键盘和建图。
3. bash run.sh amcl 仅定位，或 bash run.sh nav 同时定位导航。可用 MAP=/绝对路径/site.yaml 覆盖地图路径。重新开 RViz，在 2D Pose Estimate 拖出初始位置方向，确认激光和墙对齐，再用 2D Nav Goal。不要同时运行键盘和导航。
4. /cmd_vel 经坐标换算后发送 V 帧，/odom 来自 O 帧，单位 m/s、rad/s。TF 为 map 到 odom 到 base_link 到 laser_link。当前 hold=1 固件会持续执行最后指令，即使显示 wd=450/0 也不会在断联时清零。准备独立急停，断开前确认停车。可在 ROS 终端执行
```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```


### 在 Windows 上用 MobaXterm 遥控建图

**一键启动**　在开启 X11 转发的 MobaXterm SSH 终端运行 `~/map.sh`。项目目录内也可执行 `bash map.sh`。重复运行会接管本项目的旧会话，先停止旧遥控、确认车轮静止、另存旧图，再重启底盘、雷达和建图。每次都从新地图开始。若无法确认停稳或旧图保存失败，会保留原建图进程供排查。RViz 显示地图，`ROS-Mapping-Keys` 用于遥控。确认周围无人、可随时急停后按回车。空格停车，停稳后按 X 存图，看到 `Saved` 后按回车关闭键盘窗口。

- `~/map.sh --check` 仅读取地图、雷达、里程计及底盘状态。
- `~/map.sh --save` 单独另存地图到 `~/omni/maps/`，不需要开启图形显示。
- 启动日志在 `~/omni/logs/mapping.log` 和 `~/omni/logs/rviz.log`。新安装时可用 `chmod +x ~/omni/map.sh` 和 `ln -s ~/omni/map.sh ~/map.sh` 创建主目录入口。

#### 分步启动

保持 MobaXterm 的 X server 开启，用启用了 X11 转发的 SSH 会话进入 Jetson。以下命令都在 `~/omni` 下运行，每条命令使用独立终端。已有建图进程时跳过第一步。

1. `bash run.sh mapping` 启动底盘、雷达和 gmapping。
2. `LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 bash run.sh rviz` 打开地图。
3. `bash mapping_key.sh` 启动带存图功能的键盘控制。清场并准备好独立急停后，在这个终端切换到英文输入，按回车。程序检查地图、扫描、底盘静止状态和其他速度发布者，显示按键菜单后才可驾驶。
4. 按住方向键对应的字母行驶，空格停车。停稳后按 X，等待 `Saved` 提示。程序在 `~/omni/maps/` 下另存同名的 `room_日期_时间_进程号.yaml` 和 `.pgm`，建图节点继续运行。直接关闭窗口或断开 SSH 不会触发正常保存。若需补存，可在建图运行时执行 `MAP="$PWD/maps/room_$(date +%Y%m%d_%H%M%S).yaml" bash run.sh save`。

## 标定和回归

### ROS 速度执行与离线标定

`/cmd_vel` 直接给定速度，`nav` 模式下 move_base 结合里程计、地图和定位调整路径。直接遥控时不会自动修正位置。编码器打滑时里程计会有偏差，IMU 提供角速度。0.5 米短测仅用于独立验证，和 ROS 节点不能同时占用串口。

`python3 -B fit_ground.py` 在电脑上读取 calibration 目录的历史 short 日志并打印拟合结果，无串口操作。每段只取一票，剔除故障、起步后转速不足和不连续区间。运行中使用连续反馈帧的计数差，取目标上下 25% 内至少三帧的 PWM 中位数。每档至少需要三个可用行驶段。确认工况后可在完整源码目录执行 `python3 -B fit_ground.py --write-header`，生成 ground_fit.csv 与下位机 ground_fit.h，再重编译。历史日志混合了不同软硬件状态，复标当前负载时用 --logs 指定独立数据目录。CSV 中的起步值是成功段的观察值，不能据此推算电流。

### v9 至 v12 闭环验证

`short_ground.py` 用三轮累计编码器计数估算位移，结合可用的 IMU 角速度调整行驶方向和停止点。右后和左前分别用 Z 和 Q 表示。目标 0.24 m/s 的斜向测试从 0.19 m/s 起步，200 ms 后才开始升速。确认新版、清场、可随时急停后再分段实测。检查是否达到 0.5 m、侧偏、航向、M2 净计数和停车后的三轮输出。实际距离须用地面标记复核。

`loaded_start.py` 使用 V 指令反算 M1 或 M2 的单轮目标，核对另一侧输出和尾段净转速。v11 和 v12 仅在单轮 M2 反向 16 RPM 指令发出后的前 150 ms 允许读回最高 18% PWM，此后恢复 17% 校验。三轮行驶、单轮复查和保留的 M1 A/B 均由下位机调节转速。上位机不能强制指定 PWM。

### 旧标定数据

`batch_lift80.py`、`lift80.py`、`lift_batch.py`、`ground_cal.py` 和其他百分比实验仅适用于旧固件。v9 起禁用这些占空比指令。旧的 400 ms 和 600 ms 记录保留在 `calibration/batch80` 下。

测试结束后在相同目录运行 `python3 review_batch80.py` 从原始串口帧重算末四个区间均速、核对单轮输出，生成两张查表文件、配对误差和缺测清单。若指定了其他实验目录，用 `review_batch80.review(Path(...))` 并传入对应路径。400 ms 和 600 ms 的末段均值分别保留，不将两个时间窗口混成稳态曲线。

- 本目录运行 `python3 -B -m unittest discover -v` 即可离线验证。测试模拟 ROS、键盘和串口，不打开真实设备。
