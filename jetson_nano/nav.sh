#!/usr/bin/env bash
# Foreground navigation session for the same X11/SSH setup as map.sh.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
mode=nav
from_map=0
case "${1:-}" in
  --amcl) mode=amcl ;;
  --from-map) from_map=1 ;;
  --check) exec bash run.sh nav-check ;;
  --cancel) exec bash run.sh cancel ;;
  --maps) exec bash run.sh maps ;;
  '') ;;
  *) echo 'Usage: ~/nav.sh [--amcl | --from-map | --maps | --check | --cancel]' >&2; exit 2 ;;
esac
source "${OMNI_WS:-$HOME/omni_nano_ws}/devel/setup.bash"
if [[ -z ${DISPLAY:-} ]] || ! timeout 8 xset q >/dev/null 2>&1; then
  echo '请启用 SSH X11 转发。无界面时可用 bash run.sh nav 或 bash run.sh amcl。' >&2
  exit 1
fi
mkdir -p logs
exec 9>logs/map.start.lock
flock -n 9 || { echo '建图或导航会话正在运行。'; exit 1; }
nodes=$(timeout 5 rosnode list 2>/dev/null || true)
if ((from_map)); then
  if ! grep -qx /slam_gmapping <<<"$nodes" || grep -Eq '^/(move_base|amcl|navigation)$' <<<"$nodes"; then
    echo '未检测到独立的建图会话，未进行切换。' >&2
    exit 1
  fi
  py=python
  if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
  "$py" -Bu mapping_replace.py
  nodes=$(timeout 5 rosnode list 2>/dev/null || true)
fi
if grep -Eq '^/(move_base|amcl|navigation|map_server|chassis|lslidar_driver_node|slam_gmapping)$' <<<"$nodes"; then
  echo '请先停车、保存需要的地图并结束旧 ROS 会话。' >&2
  exit 1
fi

launch= view= status=
cleanup() {
  trap - EXIT INT TERM HUP
  for pid in "$launch" "$view" "$status"; do
    if [[ -n $pid ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
bash run.sh "$mode" 9>&- >logs/navigation.log 2>&1 &
launch=$!
echo "正在启动 $mode，日志在 $PWD/logs/navigation.log"
wait_s=${PORT_WAIT:-30}
[[ $wait_s =~ ^[0-9]+$ ]] || { echo 'PORT_WAIT must be whole seconds'; exit 2; }
end=$((SECONDS + 10#$wait_s + 60))
until timeout 3 rosnode list 2>/dev/null | grep -x /navigation >/dev/null; do
  if ! kill -0 "$launch" 2>/dev/null || ((SECONDS >= end)); then
    tail -n 15 logs/navigation.log
    exit 1
  fi
  sleep 1
done
head -n 2 logs/navigation.log
LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 rviz -d "$PWD/navigation.rviz" 9>&- >logs/nav-rviz.log 2>&1 &
view=$!
echo '用 2D Pose Estimate 标出车的位置和朝向，等待 READY，核对雷达和墙面。'
if [[ $mode == nav ]]; then echo '2D Nav Goal 发送目标。另一终端用 ~/nav.sh --cancel 取消。'; fi
rostopic echo /navigation/status/data 9>&- &
status=$!
wait -n || true
echo '正在结束会话，详细信息见 logs/navigation.log 和 logs/nav-rviz.log。'
