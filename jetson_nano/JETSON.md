# Jetson Nano 三轮全向车 · full1
默认原版 Nano、Ubuntu 18.04、JetPack 4.6.x、ROS1 Melodic desktop-full、串口版 N10。需先安装 ROS 和 JetPack，配置可用的软件源。脚本也可指定 ROS_DISTRO=noetic。将压缩包解压到无空格路径，所有命令在解压目录运行。

### 普通遥控和建图终端的按键

普通遥控或建图终端读取 W/S/A/D、Q/E 和斜向键。连续相同方向的短暂终端重复会合并，空格直接发送零速，退出时发送一次零速。`input_state` 只记录输入和 X11 往返时间，不作为底盘自动停车或重新武装条件。下位机版本及复测见 [长按掉速记录](calibration/forward_2048.md)。

## 光电象棋

相机标定、棋子测距、红白阵营入口和仿真回放见 [推棋操作说明](chess/README.md)。从 [A4 标定板](chess/output/pdf/board_A4.pdf) 开始。交互终端运行 `bash chess/red.sh` 或 `bash chess/white.sh` 会自动启动定位，检查通过后按竞速档直接发车（无侧杆，有效宽 112.58 mm，扫掠半径 212 mm），无需确认。离线仿真须加 `--sim`，一键只读检查加 `--launch --check`。实车联调使用配套赛场地图与 amcl 模式，勿同时启动导航或遥控。

推棋工作空间是 `~/omni_chess`。更新时请用 [同车同步和核对流程](chess/README.md#0更新与安装)，避免整份覆盖板上参数。新车安装包会清除两项实测确认。

导航模式已加入上位机安全门。规划指令、激光、里程计、底盘诊断或地图 TF 过期时，导航节点会发零速并保留目标，定位不确定持续一秒后触发 AMCL 全局重定位。底盘串口桥和下位机仍没有独立的硬件指令看门狗，实车必须保留独立急停。

## 工作空间和文件位置

Jetson 使用 ROS 1 Catkin 工作空间 `~/omni`。Windows 仓库中的 `jetson_nano` 对应这个目录。常用入口保留在工作空间根目录，`~/map.sh`、`~/nav.sh`、`~/sweep.sh` 指向相应入口。默认使用当前工程的 `devel/setup.bash`，切换旧终端时先 `unset OMNI_WS`。单独指定 `OMNI_WS` 时，安装脚本会在指定工作空间的 src 下建立三个包的软链接。

| 从 `~/omni/` 开始的路径 | 用途 |
|---|---|
| `src/omni_chassis/launch/robot.launch` | 总启动文件，保留 base、mapping、amcl、nav 四种模式 |
| `src/omni_chassis/scripts/` | STM32 串口、里程计和诊断工具 |
| `src/omni_keyboard/scripts/keys.py` | 键盘遥控 |
| `src/omni_navigation/launch/` | 建图、定位和导航的启动文件 |
| `src/omni_navigation/config/` | mapping.yaml 管建图，amcl.yaml 管定位，nav.yaml 管规划和代价地图 |
| **`src/omni_navigation/maps/`** | 每张地图的 YAML 和 PGM 保存在一起。旧的 `~/omni/maps` 指向这里 |
| `src/omni_navigation/scripts/` | nav_map.py 选图，navigation.py 处理导航目标和状态检查 |
| `src/omni_navigation/rviz/` | robot.rviz 用于建图，navigation.rviz 用于导航 |
| `src/omni_navigation/test/` | 无硬件的 ROS 集成仿真 |
| `src/n10/` | 安装时放入的雷达驱动源码 |
| `tools/`、`tests/`、`calibration/`、`logs/` | 独立工具、离线回归、标定记录和日志 |

首次安装用 `bash run.sh install`。已安装后如有新增节点、依赖或编译改动，在 Jetson 上运行

```bash
cd ~/omni
source /opt/ros/melodic/setup.bash
catkin_make -j2
source ~/omni/devel/setup.bash
rospack find omni_navigation
```

`build/` 和 `devel/` 由 Catkin 生成。修改 Python、YAML、RViz 文件时直接编辑 `src/` 下的源码，重启相关会话。备份地图时同时复制同名的 YAML 和 PGM，新地图的 image 字段使用同目录文件名。

## 本版使用要点

先换用配套的 STM32 工程并重新编译烧录。保持车体固定，关闭其他指令源，运行 `bash run.sh diag` 查看 `fw=full1`、`m2rev=12`、`gcal=3`、`lift=0` 和 `fault=0`。若仍是 `fw=cal3`，旧下位机还在执行原限速。未开启 ROS 节点时，此检查会发送零速帧。已启动节点时，会输出 `/chassis/diag`。

| 入口 | 行为 |
|---|---|
| `bash run.sh key` | 初始平移 0.50 m/s、旋转 1.6 rad/s。+ 或 = 增加平移，- 降低，每次 0.05 m/s。] 增加旋转，[ 降低，每次 0.1 rad/s。可减到零。调档本身发零速。 |
| ROS `/cmd_vel` | 当前串口桥在串口可写时转发指令。非有限或无法编码的指令会被丢弃。串口每字段最多 9 个十进制数字，通常保留 5 位小数。 |
| `bash run.sh nav` | AMCL 定位、全局路径、全向 DWA 和导航状态检查。启动后需要人工设置初始位姿。图形入口见下方 `~/nav.sh`。 |
| 诊断 | `V` 是收到的指令，`M1` 至 `M3` 依次显示目标 RPM、实测 RPM、PWM 和计数增量，`ccr` 为有符号千分比，±1000 为满幅。 |

导航默认平移合速度为 **0.40～0.70 m/s**，按车体 X、Y 两轴速度的平方和开方计算。允许完全停车和原地转向。角速度上限默认 0.60 rad/s。启动参数 `NAV_SPEED` 接受 0.48～1.50 m/s，`NAV_YAW_RATE` 至少为 0.30 rad/s。规划器和导航出口共同读取启动上限，出口对原地调姿也限速。运行中只改 DWA 参数不会更新出口上限。键盘速度不变。可用 `rosparam get /navigation` 和 `rosparam get /move_base/DWAPlannerROS` 核对。

**指令整形**　导航出口只对 move_base 的新鲜规划指令做速度上限、起步斜坡、匹配率和到点曲线整形。零速和纯转向按原指令转发，斜向指令保持方向和曲率。导航模式同时检查雷达、定位、底盘诊断、里程计和地图 TF 的新鲜度，异常时发零速。参数尚未实车标定。

车身半径 `ROBOT_RADIUS` 默认 0.10 m，同时用于全局、局部代价地图和目标检查。两张代价地图的障碍膨胀半径均为 0.10 m，从障碍物向外计算。实车运行前确认车轮和外露部件都在所设半径内。STM32 的 `BASE_R` 为运动学解算用的轮心安装半径，仍为 0.13 m，需单独核实机械尺寸。

里程计为零时，12.5 Hz 控制频率和每轴 6.0 m/s² 的规划加速度给出 ±0.48 m/s 的首周期窗口。每轴 5 个采样点，过滤低速后最小非零平移合速度为 0.48 m/s，斜向可能更高。DWA 的预测时间为 0.45 秒。导航出口遇到小于 0.40 m/s 的非零平移请求时发零速，超出 1.50 m/s 时取消目标。零速与纯转向不受平移下限影响。以上是指令值，实际车速受下位机起步斜坡、轮速闭环和负载影响。1.50 m/s 尚未做实车带载和制动距离验证。

**先排查一号轮异常。** 旧记录 `calibration/low_172215.md` 显示 26% PWM 时曾接近停转。检查机械卡滞、供电、驱动限流、编码器方向和轮组允许转速，保持可靠固定、防护和独立断电。满幅输出和满载车速尚未通过实车验收，现场不要把软件零速当作断电急停。

## 接线和固件
重新编译桌面工程并烧录，旧 HEX 可能仍会自动运动。默认 ROS_CH340=1，使用板载 CH340 的 Type-C 接 Jetson（USART3，115200 8N1），雷达接独立 USB。旧固件调试数据只供观察，不能通过 CH340 控制。改回 ROS_CH340=0 时 PA2 接 RX、PA3 接 TX，共地并改 BASE_PORT=/dev/ttyTHS1。确认串口未被 nvgetty 等进程占用。用户需有 dialout 和 video 权限，加入组后重新登录。端口和安装位姿可在每个终端设置，角度按 yaw pitch roll 弧度，位置按 x y z 米。
```bash
export BASE_PORT=/dev/ttyUSB0 LASER_PORT=/dev/ttyACM0
export LASER_POSE='0.09 0 0.15 0 0 0'
export IMU_POSE='-0.07 0.03 0 0 0 0'
bash run.sh install
bash run.sh base
```
安装会联网拉取 https://github.com/Lslidar/Lslidar_ROS1_driver/tree/N10_V1.0 ，默认工作空间 ~/omni。另开终端 source ~/omni/devel/setup.bash，检查 rostopic hz /scan、rostopic hz /odom 和 rosrun tf tf_echo odom base_link。首次架空验证方向，正向、左移、逆时针分别对应正 x、y、yaw。确认前方物体在 laser_link 转换后位于车头正前。

以质心的地面投影为 base_link 原点，X 向前、Y 向左、Z 向上。雷达中心在前方 9 cm、离地 15 cm。IMU 在后方 7 cm、左侧 3 cm，高度暂用 0。安装角沿用零值。平面里程计使用陀螺仪角速度，传感器平移偏置不参与角速度换算。

## 键盘方向与串口状态

旧版本有串口桥 160 ms、下位机 200 ms 超时清零机制。当前源码不包含这两项保护。建图默认直接读取 SSH 终端按键，仅备用 xterm 窗口检查 X11 往返响应，合并积压的重复键，空格优先。持续按住可连续运动。退出时发零速。
W 前进、S 后退、A 左移、D 右移，俯视 E 逆时针、Q 顺时针。键盘和导航使用 ROS 的前正、左正、逆时针正。实车这三个方向在下位机协议里均为负值。串口桥对发送的 V 帧和接收的 O 帧分别做一次符号换算，再用修正后的反馈积分位姿、发布里程计和 TF。所有按键的实际串口方向保持不变，Z/C 也同步换算。切换版本后从静止状态新建地图，不要沿用旧方向建出的地图。

默认遥控目标为 0.50 m/s 和 1.6 rad/s，每按一次 + 或 - 改变 0.05 m/s，每按一次 ] 或 [ 改变 0.1 rad/s。窗口显示 M2 目标转速、反馈转速、PWM 和计数。启用 `OMNI_LOG_DIR` 时可查看 `drive_*.jsonl`，按键是收帧时的采样，实际下位机指令查看同一行的 V 字段。

当前底盘诊断中的 `hold`、`wd` 和 `bridge` 字段只作为原始日志内容保留，键盘节点不会根据这些字段自动停车或锁定按键。

### 底盘 USB 断开后

串口节点会关闭失效设备并按 0.5、1、2 秒间隔重试，重连后保留进程内的里程计位置。当前版本没有底盘指令超时清零、握手锁定或自动恢复服务。串口断开期间可能仍有旧指令留在下位机，现场必须使用独立急停并确认实际速度。重连后请重新核对地图与定位，再决定是否继续发送指令。

在 Jetson 的 `~/omni` 下执行 `source devel/setup.bash`，再运行 `python -B src/omni_chassis/test/reconnect_sim.py 36`，可在独立 ROS master 和虚拟串口上模拟 36 秒断线、持续指令、重新连接和底盘进程退出。Noetic 使用 python3。测试不打开实车串口。

## 运行
每次只开一个 base、mapping、amcl 或 nav。先 Ctrl+C 退出 base。
1. bash run.sh mapping，另开终端 bash run.sh key，W/S 前后、A/D 左右、Q/E 旋转、Z/C 前斜向、用 + / - 调整平移、[ / ] 调整旋转，按住连续运动，松手发送零速，空格停，X 退出。使用支持按键重复的终端。
2. 有图形桌面时另开 bash run.sh rviz。缓慢走完环境并回到起点。保持建图运行，另开 bash run.sh save 保存 src/omni_navigation/maps/site.yaml 和 pgm，再退出键盘和建图。
3. bash run.sh amcl 仅定位，或 bash run.sh nav 同时定位导航。可用 MAP=/绝对路径/site.yaml 覆盖地图路径。重新开 RViz，在 2D Pose Estimate 拖出初始位置方向，确认激光和墙对齐，再用 2D Nav Goal。不要同时运行键盘和导航。
4. 非导航模式的 /cmd_vel 经坐标换算后发送 V 帧，/odom 来自 O 帧，单位 m/s、rad/s。TF 为 map 到 odom 到 base_link 到 laser_link。需要独立急停。可在 ROS 终端发送零速指令，导航模式收到该话题消息会取消目标。
```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```


### 保存地图后定位和导航

使用 MobaXterm 的 X11 转发。新安装时运行 `chmod +x ~/omni/nav.sh ~/omni/src/omni_*/scripts/*.py` 和 `ln -s ~/omni/nav.sh ~/nav.sh`。导航后台独立运行，使用 `~/nav.sh` 下发目标时需保持终端和 RViz 打开。首次实车前应核对地图、车体半径、失联撤驱和滑行距离，保留独立断电能力。平面雷达无法覆盖全部低障碍和台阶。

| 命令 | 用途 |
|---|---|
| `~/nav.sh --maps` | 按修改时间列出 src/omni_navigation/maps 下的 room_*.yaml 和 site.yaml。默认用第一项。地图或图像缺失时会退出。 |
| `~/nav.sh --check` | 只读检查。导航时显示当前定位状态，建图时检查会话归属和速度发布者，空闲时检查地图和串口路径。 |
| `~/nav.sh --amcl` | 仅定位和显示。按与导航相同的方式处理后台建图，不启动 move_base。 |
| `~/nav.sh --from-map` | 车已停稳且本项目仍在建图时，可显式结束本项目遥控并切换。没有建图会话时请直接用 `~/nav.sh`。 |
| `~/nav.sh` | 启动定位导航和专用 RViz。需要指定地图时用 `MAP="$HOME/omni/src/omni_navigation/maps/文件名.yaml" ~/nav.sh`。 |
| `~/nav.sh --cancel` | 另一个 SSH 终端取消目标、请求零速。软件取消不能替代断电急停。 |

普通启动不会接管前台建图、其他项目或仍在遥控的车辆。若提示遥控仍在运行，请在原终端结束对应会话并确认速度状态，再重试。指定 `MAP` 只影响导航选图。

1. Jetson 先上电时，入口默认等底盘和雷达 30 秒，可设置 `PORT_WAIT`。超时请核对下位机供电、USB 数据线和 `ls -l /dev/serial/by-id/`。可指定 `BASE_PORT` 和 `LASER_PORT`。不自动猜测端口，也不自动清故障。
2. 选定地图、启动会话后，在 RViz 用 **2D Pose Estimate** 从实际车心向车头拖动。保持静止，程序会请求 AMCL 用新扫描更新。终端显示的 x、y 单位为米，yaw 为弧度。核对雷达点与墙面重合、车头方向正确且出现 **READY**，再用 **2D Nav Goal** 拖出终点和朝向。仅接受 map 坐标系中落在已知空地、周围有车体余量的新目标。每次执行一个目标。换目标先取消、等停稳。
3. Ctrl+C 结束前台导航和本次启动的界面。它不会替代独立急停，也不会为断联或定位异常补发零速。关闭 RViz 或 SSH 中断后，后台节点的运行状态取决于 roslaunch 和底盘串口连接。使用 `~/nav.sh --stop` 结束后台后才能切换模式或重新建图。导航节点、规划器、地图服务、AMCL 和雷达驱动意外退出时，roslaunch 会在约 2 秒后尝试重启相应节点。重新连接后请核对地图、定位和速度状态。日志在 `~/omni/logs/navigation.log` 和 `nav-rviz.log`。无显示器时可用 `bash run.sh nav` 或 `bash run.sh amcl` 配合远端 RViz。

导航使用 `/move_base_simple/goal` 接收 RViz 目标，通过 action 跟踪当前目标。DWA 的 `/navigation/planner_cmd` 经速度整形后转发到 `/navigation/cmd_vel`。普通 `/cmd_vel` 在导航期间触发目标清理。AMCL 初始化仍检查地图、初始位姿、估计和扫描匹配，运行日志记录底盘诊断、里程计、扫描时间和规划器指令。匹配率是扫描端点靠近地图障碍的比例，重复走廊可能误匹配，不能代替现场核对。

**定位状态**　AMCL 启动阶段需要地图、初始位姿和有效估计，扫描匹配结果会写入状态和行驶日志。导航运行阶段检测到定位协方差持续超限或匹配丢失时会停车，调用 `/global_localization`，等待连续合格扫描后保留原目标重新规划。超过恢复时限会结束目标并保持零速。需要立即停止时仍应使用导航取消或独立急停。

N10 的时间戳是扫描开始时间。完整一圈的 N10 扫描按倒序下标计算每束光的采集时刻，用扫描期间 `odom → laser_link` 的位移和转角线性插值，修正匹配检查和目标净空检查使用的端点。缺少可用里程计变换或扫描时间时，按首束位姿计算。AMCL 更新阈值为 0.03 m 和 0.04 rad。此补偿不改写原始 /scan。

底盘、里程计和扫描时间戳会进入状态及日志。当前导航节点不把这些数据的过期作为自动停车条件。重复扫描和等待 TF 不刷新原始接收时间，排查时应查看 `nav_drive_*.jsonl`。

**碰撞和卡滞记录**　导航节点会用近距离激光点、近期非零规划指令和连续扫描中的位姿位移判断卡滞。确认卡滞后先刹停，再检查地图和激光扫掠净空，选择远离最近障碍的短距离平移，确认障碍消失后重新提交原目标。没有足够扫描覆盖、地图未知或连续两次恢复失败时保持停车，不盲目倒车。

这是雷达和定位联合判断，没有物理碰撞开关。雷达前移 9 cm，最小量程 12 cm，正前方贴近车身的物体可能进入盲区。低矮障碍、整机掉电、导航进程退出或串口断开时不能依靠自动脱困。实车先检查车体外廓、雷达位姿和实际滑行距离，在可随时断电的空地用可移动软障碍验证，勿主动撞墙。

全局规划只使用建图时保存的静态地图和膨胀层，禁止穿越未知区域。实时雷达点和残留标记不会阻断全局路径。局部 DWA 继续根据实时雷达生成规划，绿色全局路径不代表当前一定能通过。规划器短暂失败时导航节点最多自动重提交两次，仍失败才记录 `ended (状态)`、目标坐标和 action 原因。排查时保留本次 `~/omni/logs/navigation.log` 和对应的 `nav_drive_*.jsonl`。

RViz 默认叠加 `Global inflation` 和 `Local inflation`，可分别取消勾选查看另一张代价地图。绿色线表示全局路径，浅蓝线表示局部轨迹。GlobalPlanner 使用 Dijkstra 和栅格回溯，全局路径话题为 `/move_base/GlobalPlanner/plan`。终端的 `READY` 表示当前可以接收新目标，`last=` 表示上一次结果。目标箭头的起点是停车时的车心。除静态地图检查外，程序会用最新匹配扫描中 3 米内的障碍点检查车心余量。若显示 `rejected: laser obstacle`，查看显示的障碍距离和车体半径，重新选取离橙色雷达点和墙壁更远的空地。

导航出现啸叫但不走时，先取消目标。终端的 `active` 表示已转发规划器指令，包含零速。`ramp`、`match limit`、`approach` 和 `yaw limit` 分别表示起步限速、匹配率限速、接近目标减速和角速度限速。执行目标时每 0.5 秒显示一次 `cmd`（ROS 转发速度）、`V`（下位机最近收到的速度，三轴符号与 ROS 相反）、`rpm`（实测三轮转速）和 `ccr`（PWM 千分比）。`cmd=waiting` 表示当前没有新鲜指令。

每次导航会话的底盘诊断保存在 `~/omni/logs/nav_drive_*.jsonl`，可用 `OMNI_LOG_DIR` 指定目录。仅记录执行目标期间收到的反馈。每行包含接收时间 `t`、规划请求 `planner`、转发指令 `command`（缺失或超时为 null）、原始 `diag`、`match`（0～1）、`streak`、`scan_stamp`、`pose`、`goal`、`state` 和 `sweep_motion`（扫描期间地图坐标下的激光位移、转角及有效时间，未补偿为 null）。取消原因和取消时的匹配率、位姿见对应的 ROS navigation 节点日志。指令和反馈异步到达，需结合连续多帧的 `ok`、`age`、`V`、`M1`～`M3`、`ccr` 和累计计数 `sum` 判断。日志在后台约每 0.45 秒写入一次，队列保留最近 100 帧，退出时可能缺少末尾几帧。记录本身不会自动取消目标。

板上仿真可在 `~/omni` 下运行 `source ~/omni/devel/setup.bash` 后执行 `python -B src/omni_navigation/test/nav_sim.py`（Noetic 用 python3）。脚本使用单独的本机 ROS master、模拟雷达和全向运动反馈，移除底盘和雷达驱动。覆盖未初始化拒绝目标、静止定位、雷达中断、取消、斜向到点调姿和下位机重启。离线单元测试的地图文件检查需要 PyYAML。

### 在 Windows 上用 MobaXterm 遥控建图

**一键启动**　在开启 X11 转发的 MobaXterm SSH 终端运行 `~/map.sh`。项目目录内也可执行 `bash map.sh`。重复运行会接管本项目的旧会话，先停止旧遥控、确认车轮静止、另存旧图，再重启底盘、雷达和建图。每次都从新地图开始。若无法确认停稳或旧图保存失败，会保留原建图进程供排查。RViz 以 5 帧/秒显示地图，在运行 `~/map.sh` 的 SSH 终端遥控。仅在无法直接使用 SSH 终端时回退到 `ROS-Mapping-Keys` 窗口。

启动前确认周围无人、可随时急停。检查通过后直接进入遥控，启动过程中积压的按键会被丢弃。**空格停车，Ctrl+C 发送零速、自动另存地图，再关闭本次启动的 RViz、gmapping、雷达、底盘和随建图启动的 ROS 主进程。** 看到 `Saved` 和文件路径表示已生成同名的 YAML 和 PGM。等「本次建图会话已结束」再执行 `~/map.sh` 新建地图或 `~/nav.sh` 使用已保存的地图。按 X 或手动关闭本次 RViz 也会触发存图和退出。单独启动的 ROS 主进程和其他窗口不受影响。

启动时会尝试连接当前 SSH 会话的 X11，最多三次。若仍无响应，确认 MobaXterm 的 X server 与 SSH X11 转发已开启，换到新连接再运行 `~/map.sh`。显示检查失败不会重启旧建图。只需终端遥控时可运行 `~/map.sh --no-rviz`，同样会另存旧图并开始新图，Ctrl+C 仍自动存图。

遥控在内存中保留本次收到的最后一帧完整地图。退出时优先用 `map_saver` 保存实时地图，若节点提前退出或超时，会提示并保存缓存帧。缓存只包含已收到的数据。两种方式都失败时仍会关闭本次启动的窗口和后台节点。若有缓存，终端会列出保留的文件路径。可在 `~/omni` 下加载 `source devel/setup.bash`，再运行 `python -B src/omni_navigation/scripts/mapping_snapshot.py 缓存路径 src/omni_navigation/maps/room_recovered_$(date +%Y%m%d_%H%M%S).yaml` 恢复，Noetic 使用 python3。

- `~/map.sh --check` 仅读取地图、雷达、里程计及底盘状态。
- `~/map.sh --save` 单独另存地图到 `~/omni/src/omni_navigation/maps/`，不需要开启图形显示。
- 启动日志在 `~/omni/logs/mapping.log` 和 `~/omni/logs/rviz.log`。新安装时可用 `chmod +x ~/omni/map.sh` 和 `ln -s ~/omni/map.sh ~/map.sh` 创建主目录入口。

#### 分步启动

保持 MobaXterm 的 X server 开启，用启用了 X11 转发的 SSH 会话进入 Jetson。以下命令都在 `~/omni` 下运行，每条命令使用独立终端。已有建图进程时跳过第一步。

1. `bash run.sh mapping` 启动底盘、雷达和 gmapping。
2. `LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 bash run.sh rviz` 打开地图。
3. 清场、准备好独立急停并切换到英文输入，运行 `bash mapping_key.sh`。程序检查地图、扫描、底盘静止状态和其他速度发布者，检查通过后直接显示遥控界面。
4. 按住方向键对应的字母行驶，空格停车。按 Ctrl+C 或原快捷键 X 退出遥控，等待 `Saved` 提示。程序在 `~/omni/src/omni_navigation/maps/` 下另存同名的 `room_日期_时间_进程号.yaml` 和 `.pgm`，建图节点继续运行。SSH 终端挂断时会尝试存图，结果见 `~/omni/logs/mapping-exit.log`。突然断电、强制结束或网络断开时无法保证保存成功，建图仍运行时可用 `~/map.sh --save` 补存。

## 标定和回归

### ROS 速度执行与离线标定

遥控时 `/cmd_vel` 直接给定速度，`nav` 模式下 move_base 结合里程计、地图和定位调整路径。直接遥控时不会自动修正位置。编码器打滑时里程计会有偏差，IMU 提供角速度。0.5 米短测仅用于独立验证，和 ROS 节点不能同时占用串口。

`python3 -B tools/fit_ground.py` 在电脑上读取 calibration 目录的历史 short 日志并打印拟合结果，无串口操作。每段只取一票，剔除故障、起步后转速不足和不连续区间。运行中使用连续反馈帧的计数差，取目标上下 25% 内至少三帧的 PWM 中位数。每档至少需要三个可用行驶段。确认工况后可在完整源码目录执行 `python3 -B tools/fit_ground.py --write-header`，生成 ground_fit.csv 与下位机 ground_fit.h，再重编译。历史日志混合了不同软硬件状态，复标当前负载时用 --logs 指定独立数据目录。CSV 中的起步值是成功段的观察值，不能据此推算电流。

### v9 至 v12 闭环验证

`tools/short_ground.py` 用三轮累计编码器计数估算位移，结合可用的 IMU 角速度调整行驶方向和停止点。右后和左前分别用 Z 和 Q 表示。目标 0.24 m/s 的斜向测试从 0.19 m/s 起步，200 ms 后才开始升速。确认新版、清场、可随时急停后再分段实测。检查是否达到 0.5 m、侧偏、航向、M2 净计数和停车后的三轮输出。实际距离须用地面标记复核。

`tools/loaded_start.py` 使用 V 指令反算 M1 或 M2 的单轮目标，核对另一侧输出和尾段净转速。v11 和 v12 仅在单轮 M2 反向 16 RPM 指令发出后的前 150 ms 允许读回最高 18% PWM，此后恢复 17% 校验。三轮行驶、单轮复查和保留的 M1 A/B 均由下位机调节转速。上位机不能强制指定 PWM。

### 旧标定数据

`tools/batch_lift80.py`、`tools/lift80.py`、`tools/lift_batch.py`、`tools/ground_cal.py` 和其他百分比实验仅适用于旧固件。v9 起禁用这些占空比指令。旧的 400 ms 和 600 ms 记录保留在 `calibration/batch80` 下。

测试结束后在相同目录运行 `python3 tools/review_batch80.py` 从原始串口帧重算末四个区间均速、核对单轮输出，生成两张查表文件、配对误差和缺测清单。若指定了其他实验目录，用 `review_batch80.review(Path(...))` 并传入对应路径。400 ms 和 600 ms 的末段均值分别保留，不将两个时间窗口混成稳态曲线。

- 开发电脑在本目录运行 `python3 -B -m unittest discover -v` 即可离线验证。测试模拟 ROS、键盘和串口，不打开真实设备。
