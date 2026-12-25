# Jetson Nano 三轮全向车 · full1
默认原版 Nano、Ubuntu 18.04、JetPack 4.6.x、ROS1 Melodic desktop-full、串口版 N10。需先安装 ROS 和 JetPack，配置可用的软件源。脚本也可指定 ROS_DISTRO=noetic。将压缩包解压到无空格路径，所有命令在解压目录运行。

## 本版使用要点

先换用配套的 STM32 工程并重新编译烧录。保持车体固定，关闭其他指令源，运行 `bash run.sh diag` 查看 `fw=full1`、`m2rev=12`、`gcal=3`、`lift=0` 和 `fault=0`。若仍是 `fw=cal3`，旧下位机还在执行原限速。未开启 ROS 节点时，此检查会发送零速帧。已启动节点时，会输出 `/chassis/diag`。

旧工作空间的软链接可能仍指向旧源码。若换目录解压，建议在每个终端先执行 `export OMNI_WS="$HOME/omni_nano_full1_ws"`，再按下文安装和启动。若继续使用旧工作空间，先用 `readlink -f` 核对 `src/omni_chassis` 和 `src/omni_keyboard`。安装脚本检测到路径冲突会退出。

| 入口 | 行为 |
|---|---|
| `bash run.sh key` | 初始平移 0.50 m/s、旋转 1.6 rad/s。+ 或 = 增加平移，- 降低，每次 0.05 m/s。] 增加旋转，[ 降低，每次 0.1 rad/s。可减到零。调档本身发零速。 |
| ROS `/cmd_vel` | 收到里程计和诊断帧后按原单位传递三轴指令。任一反馈超过 250 ms、故障、校准中或看门狗超时时，回调只发送零速。IMU 掉线可继续使用编码器。非有限或无法编码的数值改发零速。串口每字段最多 9 个十进制数字，通常保留 5 位小数。 |
| `bash run.sh nav` | AMCL 定位、全局路径、全向 DWA 和导航状态检查。启动后需要人工设置初始位姿。图形入口见下方 `~/nav.sh`。 |
| 诊断 | `V` 是收到的指令，`M1` 至 `M3` 依次显示目标 RPM、实测 RPM、PWM 和计数增量，`ccr` 为有符号千分比，±1000 为满幅。 |

导航默认平移合速度不超过 0.20 m/s，角速度不超过 0.60 rad/s。可在启动前设置 `NAV_SPEED` 和 `NAV_YAW_RATE`。仅影响规划器，键盘速度不变。启动时还会按本机 DWA 参数范围约束速度。可在 ROS 终端运行 `rosparam get /move_base/DWAPlannerROS` 核对。机器人实测外接半径用环境变量 `ROBOT_RADIUS` 设置，单位为米，同时用于全局、局部代价地图和目标检查。默认 0.22 m 和上述速度仅为调试初值。

**先排查一号轮异常。** 旧记录 `calibration/low_172215.md` 显示 26% PWM 时曾接近停转。检查机械卡滞、供电、驱动限流、编码器方向和轮组允许转速，保持可靠固定、防护和独立断电。满幅输出和满载车速尚未通过实车验收。超时清零只撤驱，仍会有滑行。

## 接线和固件
重新编译桌面工程并烧录，旧 HEX 可能仍会自动运动。默认 ROS_CH340=1，使用板载 CH340 的 Type-C 接 Jetson（USART3，115200 8N1），雷达接独立 USB。旧固件调试数据只供观察，不能通过 CH340 控制。改回 ROS_CH340=0 时 PA2 接 RX、PA3 接 TX，共地并改 BASE_PORT=/dev/ttyTHS1。确认串口未被 nvgetty 等进程占用。用户需有 dialout 和 video 权限，加入组后重新登录。端口和安装位姿可在每个终端设置，角度按 yaw pitch roll 弧度，位置按 x y z 米。
```bash
export BASE_PORT=/dev/ttyUSB0 LASER_PORT=/dev/ttyACM0
export LASER_POSE='0.03 0 0.15 0 0 0'
export IMU_POSE='-0.07 0.03 0 0 0 0'
bash run.sh install
bash run.sh base
```
安装会联网拉取 https://github.com/Lslidar/Lslidar_ROS1_driver/tree/N10_V1.0 ，默认工作空间 ~/omni_nano_ws。另开终端 source ~/omni_nano_ws/devel/setup.bash，检查 rostopic hz /scan、rostopic hz /odom 和 rosrun tf tf_echo odom base_link。首次架空验证方向，正向、左移、逆时针分别对应正 x、y、yaw。确认前方物体在 laser_link 转换后位于车头正前。

以质心的地面投影为 base_link 原点，X 向前、Y 向左、Z 向上。雷达中心在前方 3 cm、离地 15 cm。IMU 在后方 7 cm、左侧 3 cm，高度暂用 0。安装角沿用零值。平面里程计使用陀螺仪角速度，传感器平移偏置不参与角速度换算。

## 键盘方向与故障恢复

下位机必须报告 `track=5, hold=0, wd=200/0` 才允许运动。键盘和规划器共用下位机闭环。串口桥检测到指令间隔达到 160 ms 时发送零速，并要求先收到新的零速指令。下位机独立检查 200 ms 超时，清零后需要新的零速帧才能再次接受运动。建图默认直接读取 SSH 终端按键，仅备用 xterm 窗口检查 X11 往返响应，合并积压的重复键，空格优先。持续按住可连续运动。退出时发零速。





W 前进、S 后退、A 左移、D 右移，俯视 E 逆时针、Q 顺时针。键盘和导航使用 ROS 的前正、左正、逆时针正。实车这三个方向在下位机协议里均为负值。串口桥对发送的 V 帧和接收的 O 帧分别做一次符号换算，再用修正后的反馈积分位姿、发布里程计和 TF。所有按键的实际串口方向保持不变，Z/C 也同步换算。切换版本后从静止状态新建地图，不要沿用旧方向建出的地图。

默认遥控目标为 0.50 m/s 和 1.6 rad/s，每按一次 + 或 - 改变 0.05 m/s，每按一次 ] 或 [ 改变 0.1 rad/s。窗口显示 M2 目标转速、反馈转速、PWM 和计数。支持故障码的固件首次出现故障或故障码变化时，键盘节点将最近 100 帧底盘诊断和当时的按键写入 `~/omni/logs/teleop_*.log`。按键是收帧时的采样，实际下位机指令查看同一行的 V 字段。

旧版 hold=1 只允许读取数据，不用于运动。诊断中 wd=200/1 表示曾超时且尚未收到新的零速帧。

## 运行
每次只开一个 base、mapping、amcl 或 nav。先 Ctrl+C 退出 base。
1. bash run.sh mapping，另开终端 bash run.sh key，W/S 前后、A/D 左右、Q/E 旋转、Z/C 前斜向、用 + / - 调整平移、[ / ] 调整旋转，按住连续运动，松手发送零速，空格停，X 退出。使用支持按键重复的终端。
2. 有图形桌面时另开 bash run.sh rviz。缓慢走完环境并回到起点。保持建图运行，另开 bash run.sh save 保存 maps/site.yaml 和 pgm，再退出键盘和建图。
3. bash run.sh amcl 仅定位，或 bash run.sh nav 同时定位导航。可用 MAP=/绝对路径/site.yaml 覆盖地图路径。重新开 RViz，在 2D Pose Estimate 拖出初始位置方向，确认激光和墙对齐，再用 2D Nav Goal。不要同时运行键盘和导航。
4. 非导航模式的 /cmd_vel 经坐标换算后发送 V 帧，/odom 来自 O 帧，单位 m/s、rad/s。TF 为 map 到 odom 到 base_link 到 laser_link。需要独立急停。可在 ROS 终端发送零速指令，导航模式收到该话题消息会取消目标。
```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```


### 保存地图后定位和导航

使用 MobaXterm 的 X11 转发。新安装时运行 `chmod +x ~/omni/nav.sh ~/omni/ros/omni_chassis/scripts/*.py` 和 `ln -s ~/omni/nav.sh ~/nav.sh`。必须保持终端和 RViz 打开。首次实车前应核对地图、车体半径、失联撤驱和滑行距离，保留独立断电能力。平面雷达无法覆盖全部低障碍和台阶。

| 命令 | 用途 |
|---|---|
| `~/nav.sh --maps` | 按修改时间列出 maps 下的 room_*.yaml 和 site.yaml。默认用第一项。地图或图像缺失时会退出。 |
| `~/nav.sh --check` | 无会话时只读检查地图和串口路径。有会话时打印当前位姿、标准差、匹配率和状态。 |
| `~/nav.sh --amcl` | 仅定位和显示。不会启动 move_base。 |
| `~/nav.sh --from-map` | 车已停稳且本项目的建图仍在运行时使用。退出旧遥控、确认停车、另存地图并退出建图，然后开始定位导航。 |
| `~/nav.sh` | 启动定位导航和专用 RViz。需要指定旧图时用 `MAP="$HOME/omni/maps/文件名.yaml" ~/nav.sh`。 |
| `~/nav.sh --cancel` | 另一个 SSH 终端取消目标、请求零速。软件取消不能替代断电急停。 |

1. Jetson 先上电时，入口默认等底盘和雷达 30 秒，可设置 `PORT_WAIT`。超时请核对下位机供电、USB 数据线和 `ls -l /dev/serial/by-id/`。可指定 `BASE_PORT` 和 `LASER_PORT`。不自动猜测端口，也不自动清故障。
2. 选定地图、启动会话后，在 RViz 用 **2D Pose Estimate** 从实际车心向车头拖动。保持静止，程序会请求 AMCL 用新扫描更新。终端显示的 x、y 单位为米，yaw 为弧度。核对雷达点与墙面重合、车头方向正确且出现 **READY**，再用 **2D Nav Goal** 拖出终点和朝向。仅接受 map 坐标系中落在已知空地、周围有车体余量的新目标。每次执行一个目标。换目标先取消、等停稳。
3. 关闭 RViz 或在启动终端按 Ctrl+C 结束会话。重新启动需重新定位，包括从仅定位切换到导航。串口掉线导致驱动退出时，检查车辆和连接后重新运行入口。日志在 `~/omni/logs/navigation.log` 和 `nav-rviz.log`。无显示器时可用 `bash run.sh nav` 或 `bash run.sh amcl` 配合远端 RViz。

导航使用 `/move_base_simple/goal` 接收 RViz 目标，通过 action 跟踪当前目标。DWA 的 `/navigation/planner_cmd` 经检查后才转发到 `/navigation/cmd_vel`。请勿向内部速度话题或 move_base action 直接发指令。普通 `/cmd_vel` 在导航期间只会触发取消。定位监控要求 `track=5,hold=0,wd=200/0,imu=2,fault=0`、新鲜里程计和 TF、初始化后至少两次 AMCL 估计，以及连续三帧雷达与地图匹配。默认标准差阈值为横纵各 0.25 m、航向 0.30 rad，匹配率阈值 40%。匹配率是扫描端点靠近地图障碍的比例，重复走廊可能误匹配，不能代替现场核对。

下位机计时回退或明显断档需要重新指定初始位姿。运动中底盘或里程计超过 250 ms、扫描或变换失效、定位不可靠、运动指令间隔达到 160 ms 时会请求零速并取消目标。通信恢复后需重新给目标。180° 掉头等动作仍需足够空间。以上为软件阈值，不能推算实车停车距离。

板上仿真可在 `~/omni` 下运行 `source ~/omni_nano_ws/devel/setup.bash` 后执行 `python -B nav_sim.py`（Noetic 用 python3）。脚本使用单独的本机 ROS master、模拟雷达和全向运动反馈，移除底盘和雷达驱动。覆盖未初始化拒绝目标、静止定位、雷达中断、取消、斜向到点调姿和下位机重启。离线单元测试的地图文件检查需要 PyYAML。

### 在 Windows 上用 MobaXterm 遥控建图

**一键启动**　在开启 X11 转发的 MobaXterm SSH 终端运行 `~/map.sh`。项目目录内也可执行 `bash map.sh`。重复运行会接管本项目的旧会话，先停止旧遥控、确认车轮静止、另存旧图，再重启底盘、雷达和建图。每次都从新地图开始。若无法确认停稳或旧图保存失败，会保留原建图进程供排查。RViz 以 5 帧/秒显示地图，在运行 `~/map.sh` 的 SSH 终端遥控。仅在无法直接使用 SSH 终端时回退到 `ROS-Mapping-Keys` 窗口。确认周围无人、可随时急停后按回车。空格停车，停稳后按 X 存图，看到 `Saved` 后按回车关闭键盘窗口。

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

遥控时 `/cmd_vel` 直接给定速度，`nav` 模式下 move_base 结合里程计、地图和定位调整路径。直接遥控时不会自动修正位置。编码器打滑时里程计会有偏差，IMU 提供角速度。0.5 米短测仅用于独立验证，和 ROS 节点不能同时占用串口。

`python3 -B fit_ground.py` 在电脑上读取 calibration 目录的历史 short 日志并打印拟合结果，无串口操作。每段只取一票，剔除故障、起步后转速不足和不连续区间。运行中使用连续反馈帧的计数差，取目标上下 25% 内至少三帧的 PWM 中位数。每档至少需要三个可用行驶段。确认工况后可在完整源码目录执行 `python3 -B fit_ground.py --write-header`，生成 ground_fit.csv 与下位机 ground_fit.h，再重编译。历史日志混合了不同软硬件状态，复标当前负载时用 --logs 指定独立数据目录。CSV 中的起步值是成功段的观察值，不能据此推算电流。

### v9 至 v12 闭环验证

`short_ground.py` 用三轮累计编码器计数估算位移，结合可用的 IMU 角速度调整行驶方向和停止点。右后和左前分别用 Z 和 Q 表示。目标 0.24 m/s 的斜向测试从 0.19 m/s 起步，200 ms 后才开始升速。确认新版、清场、可随时急停后再分段实测。检查是否达到 0.5 m、侧偏、航向、M2 净计数和停车后的三轮输出。实际距离须用地面标记复核。

`loaded_start.py` 使用 V 指令反算 M1 或 M2 的单轮目标，核对另一侧输出和尾段净转速。v11 和 v12 仅在单轮 M2 反向 16 RPM 指令发出后的前 150 ms 允许读回最高 18% PWM，此后恢复 17% 校验。三轮行驶、单轮复查和保留的 M1 A/B 均由下位机调节转速。上位机不能强制指定 PWM。

### 旧标定数据

`batch_lift80.py`、`lift80.py`、`lift_batch.py`、`ground_cal.py` 和其他百分比实验仅适用于旧固件。v9 起禁用这些占空比指令。旧的 400 ms 和 600 ms 记录保留在 `calibration/batch80` 下。

测试结束后在相同目录运行 `python3 review_batch80.py` 从原始串口帧重算末四个区间均速、核对单轮输出，生成两张查表文件、配对误差和缺测清单。若指定了其他实验目录，用 `review_batch80.review(Path(...))` 并传入对应路径。400 ms 和 600 ms 的末段均值分别保留，不将两个时间窗口混成稳态曲线。

- 本目录运行 `python3 -B -m unittest discover -v` 即可离线验证。测试模拟 ROS、键盘和串口，不打开真实设备。
