#!/usr/bin/env bash
# One supervised physical test session. Never reuse a running mapping bridge.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
[[ $# -le 1 ]] || exit 2
case "${1:-}" in
  --plan) exec python3 -B tools/sweep.py --plan ;;
  --status|--check|--from-map|'') ;;
  *) echo 'Usage: ~/sweep.sh [--from-map | --status | --plan | --check]'; exit 2 ;;
esac
mkdir -p "$HOME/sweep1584" logs
exec 8>"$HOME/sweep1584/batch.lock"
flock -n 8 || { echo '测试已运行。可读取 ~/sweep1584/results.csv 查看进度。'; exit 1; }
if [[ ${1:-} == --status ]]; then exec python3 -B tools/sweep.py --status; fi
source "${OMNI_WS:-$PWD}/devel/setup.bash"
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
export BASE_PORT="${BASE_PORT:-/dev/ttyUSB0}" LASER_PORT="${LASER_PORT:-/dev/ttyACM0}"
[[ -n ${DISPLAY:-} ]] || { echo '请开启 MobaXterm X11 转发。'; exit 1; }
if [[ ${1:-} != --check ]]; then
  [[ -t 0 && -t 1 ]] || { echo '需要交互式终端。'; exit 1; }
  timeout 5 xset q >/dev/null
fi
exec 9>logs/map.start.lock
flock -n 9 || { echo '建图正在启动，未接管。'; exit 1; }
command -v fuser >/dev/null
if [[ ${1:-} == --check ]] && fuser "$BASE_PORT" >/dev/null 2>&1; then
  exec "$py" -B -u tools/sweep_ros.py --topics
fi
if [[ ${1:-} == --from-map ]]; then
  "$py" -B -u src/omni_navigation/scripts/mapping_replace.py
fi
export ROS_MASTER_URI=http://127.0.0.1:11584 ROS_HOSTNAME=127.0.0.1
unset ROS_IP ROS_NAMESPACE
for p in "$BASE_PORT" "$LASER_PORT"; do
  [[ -c $p && -r $p && -w $p ]] || { echo "请检查串口 $p"; exit 1; }
  if fuser "$p" >/dev/null 2>&1; then
    echo "$p 已占用。若本项目正在建图，请停稳后用 ~/sweep.sh --from-map 保存地图并切换。"; exit 1
  fi
done
[[ ! $BASE_PORT -ef $LASER_PORT ]] || exit 1
if [[ ${1:-} == --check ]]; then exec "$py" -B -u tools/sweep_ros.py --check; fi
"$py" -B -c 'import sys; sys.path.insert(0, "tools"); import socket, rospy, sweep_ros, sqlite3; s=socket.socket(); s.bind(("127.0.0.1",11584))'
log="$HOME/sweep1584/launch_$(date +%Y%m%d_%H%M%S)_$$.log"
echo "ROS log $log"
roslaunch --port 11584 omni_chassis robot.launch mode:=base </dev/null >"$log" 2>&1 &
launch=$!
cleanup() {
  kill -TERM "$launch" 2>/dev/null || true
  wait "$launch" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
for ((i=0;i<30;i++)); do
  kill -0 "$launch" 2>/dev/null || { tail -n 12 "$log"; exit 1; }
  if timeout 3 rosnode list 2>/dev/null | grep -x /chassis >/dev/null; then
    "$py" -B -u tools/sweep_ros.py --run
    exit 0
  fi
  sleep 1
done
tail -n 12 "$log"
exit 1
