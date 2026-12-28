#!/usr/bin/env bash
# Keep ROS independent of the SSH/X11 viewer.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
mode=nav
from_map=0
session=logs/navigation.session
# Check PID reuse and workspace ownership before attaching or stopping.
our_launch() {
  [[ -s $session ]] &&
    read -r launch token running_mode <"$session" &&
    [[ $launch =~ ^[1-9][0-9]*$ && $token =~ ^[0-9]+$ && $running_mode =~ ^(nav|amcl)$ ]] &&
    grep -Fzxq "OMNI_NAV_SESSION=$PWD/$running_mode/$token" "/proc/$launch/environ" 2>/dev/null
}
case "${1:-}" in
  --amcl) mode=amcl ;;
  --from-map) from_map=1 ;;
  --check) exec bash run.sh nav-check ;;
  --cancel) exec bash run.sh cancel ;;
  --stop)
    our_launch || { echo '未找到本目录的导航后台。' >&2; exit 1; }
    target="$launch:$token"
    if [[ $running_mode == nav ]]; then bash run.sh cancel || true; fi
    if our_launch && [[ "$launch:$token" == "$target" ]]; then kill -TERM "$launch"; fi
    exit 0 ;;
  --maps) exec bash run.sh maps ;;
  '') ;;
  *) echo 'Usage: ~/nav.sh [--amcl | --from-map | --maps | --check | --cancel | --stop]' >&2; exit 2 ;;
esac
source "${OMNI_WS:-$PWD}/devel/setup.bash"
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
wait_s=${PORT_WAIT:-30}
[[ $wait_s =~ ^[0-9]+$ ]] || { echo 'PORT_WAIT must be whole seconds'; exit 2; }
if [[ -z ${DISPLAY:-} ]] || ! timeout 8 xset q >/dev/null 2>&1; then
  echo '请启用 SSH X11 转发。无界面时可用 bash run.sh nav 或 bash run.sh amcl。' >&2
  exit 1
fi
mkdir -p logs
exec 9>logs/map.start.lock
flock -n 9 || { echo '建图或导航会话正在运行。'; exit 1; }
backend_id=
frontend_id=$(cat /proc/sys/kernel/random/uuid)
interrupted=0
cleanup() {
  local result=$?
  trap '' INT TERM HUP
  trap - EXIT
  : >logs/navigation.viewer
  if [[ $mode == nav ]] && our_launch; then
    bash run.sh cancel </dev/null >>logs/nav-detach.log 2>&1 || true
  fi
  local helper=src/omni_navigation/scripts/mapping_replace.py
  "$py" -B "$helper" --close-run "$frontend_id" 0 || result=1
  if [[ -n $backend_id ]] && (( interrupted || result != 0 )); then
    echo '正在关闭本次启动的导航后台，请稍候…'
    if "$py" -B "$helper" --close-run "$backend_id" "${owned_pid:-0}"; then
      if [[ -f $session && $(cat "$session") == "$owned_pid $owned_token $mode" ]]; then
        rm -f -- "$session"
      fi
      echo '本次导航后台已结束。'
    else
      result=1
    fi
  fi
  exit "$result"
}
arm_cleanup() {
  trap cleanup EXIT
  trap 'interrupted=1; exit 130' INT
  trap 'exit 0' TERM HUP
}
if our_launch; then
  if [[ $mode != "$running_mode" ]]; then
    echo "后台正在运行 $running_mode，切换模式前请执行 ~/nav.sh --stop。" >&2
    exit 1
  fi
  arm_cleanup
  echo "重新连接 $mode 后台。"
else
  nodes=$(timeout 5 rosnode list 2>/dev/null || true)
  if grep -Eq '^/(move_base|amcl|navigation|map_server)$' <<<"$nodes"; then
    echo '已有定位、导航或地图服务。请先在原终端退出该会话。' >&2
    exit 1
  fi
  if grep -qx /slam_gmapping <<<"$nodes"; then
    handoff=--auto
    if ((from_map)); then handoff=--from-map; fi
    "$py" -Bu src/omni_navigation/scripts/nav_handoff.py "$handoff"
    nodes=$(timeout 5 rosnode list 2>/dev/null || true)
  elif ((from_map)); then
    echo '没有正在运行的建图会话。使用已保存的地图请直接运行 ~/nav.sh。' >&2
    exit 1
  fi
  busy=$(grep -E '^/(move_base|amcl|navigation|map_server|chassis|lslidar_driver_node|slam_gmapping|omni_keyboard)$' <<<"$nodes" || true)
  if [[ -n $busy ]]; then
    echo "以下节点仍在运行，请先在原终端结束对应会话。" >&2
    echo "$busy" >&2
    exit 1
  fi
  token="$$${RANDOM}${RANDOM}${RANDOM}"
  export OMNI_NAV_SESSION="$PWD/$mode/$token"
  export OMNI_NAV_VIEWER="$PWD/logs/navigation.viewer"
  backend_id=$(cat /proc/sys/kernel/random/uuid)
  owned_token=$token
  owned_pid=
  arm_cleanup
  OMNI_RUN_ID=$backend_id nohup setsid bash run.sh "$mode" 9>&- </dev/null >logs/navigation.log 2>&1 &
  launch=$!
  owned_pid=$launch
  echo "$launch $token $mode" >"$session"
  echo "正在启动 $mode，日志在 $PWD/logs/navigation.log"
fi

end=$((SECONDS + 10#$wait_s + 60))
until timeout 3 rosnode list 2>/dev/null | grep -x /navigation >/dev/null; do
  if ! kill -0 "$launch" 2>/dev/null || ((SECONDS >= end)); then
    tail -n 15 logs/navigation.log
    exit 1
  fi
  sleep 0.2
done
if [[ -r logs/navigation.log ]]; then head -n 2 logs/navigation.log; fi
OMNI_RUN_ID=$frontend_id LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1 rviz -d "$PWD/src/omni_navigation/rviz/navigation.rviz" 9>&- >logs/nav-rviz.log 2>&1 &
view=$!
for pid in "$$" "$view"; do
  awk '{print $1, $22}' "/proc/$pid/stat"
done >logs/navigation.viewer
echo '用 2D Pose Estimate 标出车的位置和朝向，等待 READY，核对雷达和墙面。'
if [[ $mode == nav ]]; then echo '2D Nav Goal 发送目标。另一终端用 ~/nav.sh --cancel 取消。'; fi
OMNI_RUN_ID=$frontend_id rostopic echo /navigation/status/data 9>&- &
status=$!
if [[ -n $backend_id ]]; then
  echo 'Ctrl+C 停车并关闭本次启动的全部节点。仅关闭窗口则保留后台。'
else
  echo 'Ctrl+C 停车并断开界面。已有后台保留，彻底退出用 ~/nav.sh --stop。'
fi
while kill -0 "$launch" 2>/dev/null && kill -0 "$view" 2>/dev/null; do
  if ! kill -0 "$status" 2>/dev/null; then
    OMNI_RUN_ID=$frontend_id rostopic echo /navigation/status/data 9>&- &
    status=$!
  fi
  sleep 0.2
done
