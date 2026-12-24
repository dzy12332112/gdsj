#!/usr/bin/env bash
# Run from a MobaXterm SSH session with X11 forwarding enabled.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
source "${OMNI_WS:-$HOME/omni_nano_ws}/devel/setup.bash"
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
case "${1:-}" in
  --check) exec "$py" -B mapping_status.py ;;
  --save)
    export MAP="$PWD/maps/room_$(date +%Y%m%d_%H%M%S)_$$.yaml"
    timeout 15 bash run.sh save
    echo "Saved $MAP"
    exit 0 ;;
  '') ;;
  *) echo 'Usage: ~/map.sh [--check | --save]' >&2; exit 2 ;;
esac

if [[ -z ${DISPLAY:-} ]] || ! timeout 8 xset q >/dev/null 2>&1; then
  echo '无法连接图形显示。请开启 MobaXterm 的 X server 和 SSH 的 X11 forwarding，重新连接后运行 ~/map.sh。' >&2
  exit 1
fi
mkdir -p logs
exec 9>logs/map.start.lock
flock -w 90 9 || { echo '上次启动尚未完成，请检查 logs/mapping.log。'; exit 1; }
"$py" -B -u mapping_replace.py

nodes=$(timeout 6 rosnode list 2>/dev/null || true)
if grep -Eq '^/(move_base|amcl|map_server|chassis|lslidar_driver_node|slam_gmapping)$' <<<"$nodes" ||
   fuser "${BASE_PORT:-/dev/ttyUSB0}" "${LASER_PORT:-/dev/ttyACM0}" >/dev/null 2>&1; then
  echo '检测到其他工程正在使用 ROS 或串口，未强制结束。' >&2
  exit 1
fi
echo '正在启动底盘、雷达和新的 gmapping …'
nohup setsid bash run.sh mapping 9>&- </dev/null >logs/mapping.log 2>&1 &
launch=$!
for ((i=0;i<45;i++)); do
  kill -0 "$launch" 2>/dev/null || { tail -n 12 logs/mapping.log; exit 1; }
  if timeout 3 rosnode list 2>/dev/null | grep -x /slam_gmapping >/dev/null; then break; fi
  sleep 1
done

# A stale RViz registration in the ROS master is not an X11 window.
windows=$(timeout 8 xwininfo -root -tree 2>/dev/null || true)
if ! grep -Eq '"robot\.rviz\*? - RViz"' <<<"$windows"; then
  echo '正在通过 X11 打开 RViz …'
  export LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
  nohup setsid bash run.sh rviz 9>&- </dev/null >logs/rviz.log 2>&1 &
  view=$!
fi

if ! "$py" -B mapping_status.py --wait; then
  echo '未启用键盘。可用 ~/map.sh --save 单独保存地图。' >&2
  exit 1
fi
if [[ -n ${view:-} ]]; then
  # Keep the SSH command alive until OGRE finishes opening its extra X11
  # connections. A living RViz process alone can be an error dialog.
  if ! "$py" -B - "$view" <<'PY'
import os, sys, time, rosgraph
master = rosgraph.Master('/map_display_check')
end = time.time()+45
while time.time() < end:
    os.kill(int(sys.argv[1]), 0)
    with open('logs/rviz.log', 'rb') as log:
        if b'Unable to create the rendering window' in log.read():
            break
    subs = dict(master.getSystemState()[1]).get('/map', [])
    if any(n.startswith('/rviz') for n in subs):
        sys.exit(0)
    time.sleep(.4)
sys.exit(1)
PY
  then
    echo 'RViz 未连接到地图，请查看 logs/rviz.log。' >&2
    tail -n 3 logs/rviz.log >&2
    exit 1
  fi
fi
# Read keys directly from the interactive SSH PTY. Forwarded RViz draws
# can delay X11 replies even while stdin is receiving fresh key repeats.
if [[ -t 0 && -t 1 && -n ${SSH_TTY:-} && $(tty) == "$SSH_TTY" ]]; then
  exec 9>&-
  echo '请在当前 SSH 终端遥控，清场后按回车。RViz 仅用于显示。'
  exec bash ./mapping_key.sh
elif command -v xterm >/dev/null; then
  echo '请切到 ROS-Mapping-Keys，清场后按回车。'
  nohup setsid xterm -T ROS-Mapping-Keys -geometry 66x16+989+70 -fa Monospace -fs 10 \
    -bg grey12 -fg white -e bash ./mapping_key.sh 9>&- </dev/null >logs/keys.log 2>&1 &
  keys=$!
  sleep .5
  kill -0 "$keys" 2>/dev/null || { tail -n 12 logs/keys.log; exit 1; }
  exec 9>&-
  if [[ ! -t 0 ]]; then wait "$keys" || true; fi
else
  exec 9>&-
  bash ./mapping_key.sh
fi
