#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
root=$PWD
if [[ $1 == diag ]]; then
 port=${BASE_PORT:-/dev/ttyUSB0}
 if fuser "$port" >/dev/null 2>&1; then
  source "${OMNI_WS:-$HOME/omni_nano_ws}/devel/setup.bash"
  exec rostopic echo /chassis/diag
 fi
 exec python3 "$root/check_uart.py" "$port"
fi
mode=${1:-mapping}
export BASE_PORT=${BASE_PORT:-/dev/ttyUSB0} LASER_PORT=${LASER_PORT:-/dev/ttyACM0}
map=${MAP:-$root/maps/site.yaml}
ws=${OMNI_WS:-$HOME/omni_nano_ws}
d=${ROS_DISTRO:-melodic}
source "/opt/ros/$d/setup.bash"
if [[ $mode == install ]]; then
 py=python
 if [[ $d == noetic ]]; then py=python3; fi
 sudo apt-get update
 sudo apt-get install -y git libpcap-dev "$py-serial" "$py-rospkg" ros-$d-{gmapping,navigation,dwa-local-planner,pcl-ros,pcl-conversions,diagnostic-updater,tf,tf2-ros}
 mkdir -p "$ws/src"
 for pkg in omni_chassis omni_keyboard; do
   chmod +x ros/$pkg/scripts/*.py
   if [[ ! -e "$ws/src/$pkg" ]]; then ln -s "$root/ros/$pkg" "$ws/src/$pkg"; fi
   [[ "$(readlink -f "$ws/src/$pkg")" == "$root/ros/$pkg" ]] || { echo "Package conflict: $pkg"; exit 1; }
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
 save) mkdir -p "$(dirname "$map")"; exec rosrun map_server map_saver -f "${map%.yaml}" ;;
 rviz) exec rviz -d "$root/robot.rviz" ;;
 nav|amcl) [[ -s $map ]] || { echo "Missing map: $map"; exit 1; } ;;
 mapping|base) ;;
 *) echo "install | base | mapping | key | recover | save | amcl | nav | rviz"; exit 2 ;;
esac
for p in "$BASE_PORT" "$LASER_PORT"; do
 [[ -c $p && -r $p && -w $p ]] || { echo "Check serial port and dialout permissions: $p"; exit 1; }
done
[[ ! "$BASE_PORT" -ef "$LASER_PORT" ]] || { echo 'Serial ports must differ'; exit 1; }
exec roslaunch omni_chassis robot.launch mode:="$mode" map:="$map"
