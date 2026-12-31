#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
root=$PWD
# OMNI_WS 指定 Catkin 工作空间，默认使用本脚本所在目录。
ws=${OMNI_WS:-$root}
nav=$root/src/omni_navigation
if [[ $1 == diag ]]; then
 port=${BASE_PORT:-/dev/ttyUSB0}
 if fuser "$port" >/dev/null 2>&1; then
  source "$ws/devel/setup.bash"
  exec rostopic echo /chassis/diag
 fi
 exec python3 "$root/src/omni_chassis/scripts/check_uart.py" "$port"
fi
# 第一个参数选择工作模式，默认建图。BASE_PORT 接底盘，LASER_PORT 接雷达。
mode=${1:-mapping}
# Prefer the udev names installed for this vehicle. Fall back to the kernel
# names for a fresh image or a temporarily missing udev link.
if [[ -z ${BASE_PORT:-} ]]; then
  if [[ -e /dev/stm32 ]]; then BASE_PORT=/dev/stm32; else BASE_PORT=/dev/ttyUSB0; fi
fi
if [[ -z ${LASER_PORT:-} ]]; then
  if [[ -e /dev/ydlidar ]]; then LASER_PORT=/dev/ydlidar; else LASER_PORT=/dev/ttyACM0; fi
fi
export BASE_PORT LASER_PORT
# MAP 指定地图路径。ROS_DISTRO 选择 ROS 版本，默认 Melodic。
map=${MAP:-$nav/maps/site.yaml}
d=${ROS_DISTRO:-melodic}
py=python
if [[ $d == noetic ]]; then py=python3; fi
if [[ $mode == maps ]]; then exec "$py" -B "$nav/scripts/nav_map.py" --list; fi
source "/opt/ros/$d/setup.bash"
if [[ $mode == install ]]; then
 mkdir -p "$nav/maps"
 if [[ ! -e maps && ! -L maps ]]; then ln -s src/omni_navigation/maps maps; fi
 if [[ ! maps -ef "$nav/maps" ]]; then
   echo "Existing maps directory: $root/maps. Preserve and migrate its YAML/PGM pairs to $nav/maps before installing." >&2
   exit 1
 fi
 sudo apt-get update
 sudo apt-get install -y git psmisc libpcap-dev "$py-serial" "$py-rospkg" "$py-yaml" ros-$d-{gmapping,navigation,dwa-local-planner,pcl-ros,pcl-conversions,diagnostic-updater,tf,tf2-ros}
 mkdir -p "$ws/src"
 for pkg in omni_chassis omni_keyboard omni_navigation; do
   chmod +x "$root/src/$pkg/scripts/"*.py
   if [[ ! -e "$ws/src/$pkg" && ! -L "$ws/src/$pkg" ]]; then ln -s "$root/src/$pkg" "$ws/src/$pkg"; fi
   [[ "$(readlink -f "$ws/src/$pkg")" == "$root/src/$pkg" ]] || { echo "Package conflict: $pkg"; exit 1; }
 done
 cd "$ws"
 [[ -d src/n10 ]] || git clone --depth 1 -b N10_V1.0 https://github.com/Lslidar/Lslidar_ROS1_driver.git src/n10
 # N10 消息头需要先生成
 f=src/n10/lslidar_driver/CMakeLists.txt
 if ! grep -q 'add_dependencies(lslidar_input' "$f"; then
   printf '\nadd_dependencies(lslidar_input lslidar_msgs_generate_messages_cpp)\nadd_dependencies(lslidar_serial lslidar_msgs_generate_messages_cpp)\n' >> "$f"
 fi
 # 退出前回收等待雷达数据的线程
 driver=src/n10/lslidar_driver/src/lslidar_driver.cc
 if ! grep -q 'pubscan_thread_->join' "$driver"; then
   sed -i '/LslidarDriver::~LslidarDriver()/,/^\s*}/s/return;/if (pubscan_thread_) { pubscan_thread_->interrupt(); pubscan_thread_->join(); delete pubscan_thread_; }/' "$driver"
 fi
 catkin_make -j2
 exit
fi
source "$ws/devel/setup.bash"
case "$mode" in
 recover)
   echo 'Inspect the wheels and encoders. Exit teleop/navigation and keep the chassis stationary.'
   read -r -p 'Type RESET after inspection to clear the fault at zero output: ' answer
   [[ "$answer" == RESET ]] || exit 1
   exec rosservice call /chassis/recover
   ;;
 key) exec rosrun omni_keyboard keys.py ;;
 save)
   # A basename makes map_saver write a portable, relative image path.
   mkdir -p "$(dirname "$map")"
   cd "$(dirname "$map")"
   exec rosrun map_server map_saver -f "$(basename "${map%.yaml}")"
   ;;
 rviz) exec rviz -d "$nav/rviz/robot.rviz" ;;
 nav-check)
   nodes=$(timeout 4 rosnode list 2>/dev/null || true)
   if grep -qx /navigation <<<"$nodes"; then
     exec timeout 8 rostopic echo -n 1 /navigation/status/data
   fi
   if grep -qx /slam_gmapping <<<"$nodes"; then
     "$py" -B "$nav/scripts/nav_handoff.py" --check
   fi
   if [[ -n ${MAP:-} ]] || ! grep -qx /slam_gmapping <<<"$nodes"; then
     map=$("$py" -B "$nav/scripts/nav_map.py")
     echo "Map: $map"
   fi
   ;;
 cancel) exec timeout 8 rosservice call /navigation/cancel ;;
 nav|amcl)
   map=$("$py" -B "$nav/scripts/nav_map.py")
   echo "Map: $map"
   if [[ $mode == nav ]]; then
     # 这里只显示启动信息。速度上限在 dwa_bound.py 中读取，车体半径在 robot.launch 中读取。
     echo "DWA: 0.40 to ${NAV_SPEED:-0.70} m/s, launch cap 0.48 m/s, ${NAV_YAW_RATE:-0.60} rad/s, radius ${ROBOT_RADIUS:-0.10} m"
   fi
   # PORT_WAIT 为等待底盘和雷达串口就绪的最长时间（整秒）。
   wait_s=${PORT_WAIT:-30}
   [[ $wait_s =~ ^[0-9]+$ ]] || { echo 'PORT_WAIT must be whole seconds'; exit 2; }
   end=$((SECONDS + 10#$wait_s))
   if [[ ! -c $BASE_PORT || ! -c $LASER_PORT ]]; then
     echo "Waiting up to $wait_s s for base=$BASE_PORT and laser=$LASER_PORT"
     while ((SECONDS < end)) && [[ ! -c $BASE_PORT || ! -c $LASER_PORT ]]; do sleep .5; done
   fi
   command -v fuser >/dev/null || { echo 'Install psmisc to check serial ports'; exit 1; }
   if fuser "$BASE_PORT" "$LASER_PORT" >/dev/null 2>&1; then
     echo 'Serial port busy. Stop mapping/base or other drivers before starting.' >&2
     exit 1
   fi
   ;;
 mapping|base) ;;
 *) echo "install | base | mapping | key | recover | save | maps | amcl | nav | nav-check | cancel | rviz"; exit 2 ;;
esac
for p in "$BASE_PORT" "$LASER_PORT"; do
 [[ -c $p && -r $p && -w $p ]] || { echo "Check serial port and dialout permissions: $p"; exit 1; }
done
[[ ! "$BASE_PORT" -ef "$LASER_PORT" ]] || { echo 'Serial ports must differ'; exit 1; }
if [[ $mode == nav-check ]]; then
  echo "Ports present: base=$BASE_PORT laser=$LASER_PORT. Feedback not checked."
  exit 0
fi
launch_args=()
if [[ $mode == amcl && -n ${CHESS_MASTER_PORT:-} ]]; then
  launch_args=(-p "$CHESS_MASTER_PORT")
fi
exec roslaunch "${launch_args[@]}" omni_chassis robot.launch mode:="$mode" map:="$map"
