# Jetson Nano 三轮全向车
默认原版 Nano、Ubuntu 18.04、JetPack 4.6.x、ROS1 Melodic desktop-full、串口版 N10。需先安装 ROS 和 JetPack，配置可用的软件源。脚本也可指定 ROS_DISTRO=noetic。将压缩包解压到无空格路径，所有命令在解压目录运行。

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
1. bash run.sh mapping，另开终端 bash run.sh key，W/S 前后、A/D 左右、Q/E 旋转、Z/C 前斜向、加减调速，按住连续运动，松手发送零速，空格停，X 退出。使用支持按键重复的终端。
2. 有图形桌面时另开 bash run.sh rviz。缓慢走完环境并回到起点。保持建图运行，另开 bash run.sh save 保存 maps/site.yaml 和 pgm，再退出键盘和建图。
3. bash run.sh amcl 仅定位，或 bash run.sh nav 同时定位导航。可用 MAP=/绝对路径/site.yaml 覆盖地图路径。重新开 RViz，在 2D Pose Estimate 拖出初始位置方向，确认激光和墙对齐，再用 2D Nav Goal。不要同时运行键盘和导航。
4. /cmd_vel 发送 V,vx,vy,wz 换行，/odom 来自 O,vx,vy,wz，单位 m/s、rad/s。TF 为 map 到 odom 到 base_link 到 laser_link。沿用下位机断联保持末速设置，节点崩溃或拔线可能持续运动。准备独立急停，断开前确认停车。可在 ROS 终端执行
```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```

