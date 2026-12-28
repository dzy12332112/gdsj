#!/usr/bin/env bash
# Run from a MobaXterm SSH session with X11 forwarding enabled.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
source "${OMNI_WS:-$PWD}/devel/setup.bash"
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
with_view=1
case "${1:-}" in
  --check) exec "$py" -B src/omni_navigation/scripts/mapping_status.py ;;
  --save)
    export MAP="$PWD/src/omni_navigation/maps/room_$(date +%Y%m%d_%H%M%S)_$$.yaml"
    if [[ -s ${OMNI_MAPPING_SNAPSHOT:-} ]]; then
      # gmapping usually publishes a latched /map immediately. If ROS has
      # already gone away, use only the last grid from this keyboard session.
      if ! timeout -k 2 5 bash run.sh save >logs/map-save.log 2>&1 || [[ ! -s $MAP || ! -s ${MAP%.yaml}.pgm ]]; then
        echo '实时存图失败，正在保存本次遥控收到的最后一帧地图…' >&2
        "$py" -B src/omni_navigation/scripts/mapping_snapshot.py "$OMNI_MAPPING_SNAPSHOT" "$MAP"
      fi
    else
      timeout -k 2 15 bash run.sh save
    fi
    [[ -s $MAP && -s ${MAP%.yaml}.pgm ]] || { echo "存图不完整 $MAP" >&2; exit 1; }
    echo "Saved $MAP"
    exit 0 ;;
  --no-rviz)
    [[ -t 0 && -t 1 ]] || { echo '无窗口建图需要交互终端。' >&2; exit 1; }
    with_view=0
    unset DISPLAY OMNI_MAPPING_X11 ;;
  '') ;;
  *) echo 'Usage: ~/map.sh [--check | --save | --no-rviz]' >&2; exit 2 ;;
esac

check_display() {
  # xset q queries many unrelated settings over SSH. Only check that a
  # new, authenticated X connection can be opened on this session's DISPLAY.
  local attempt
  if [[ -z ${DISPLAY:-} ]]; then
    echo '当前终端未设置 DISPLAY，未启动建图。' >&2
    return 1
  fi
  for attempt in 1 2 3; do
    if timeout 4 "$py" -B -c '
import ctypes as c
x = c.CDLL("libX11.so.6")
x.XOpenDisplay.restype = c.c_void_p
raise SystemExit(0 if x.XOpenDisplay(None) else 1)
'; then return 0; fi
    if ((attempt < 3)); then sleep .5; fi
  done
  echo "X11 连接 $DISPLAY 连续三次失败，未启动建图。" >&2
  return 1
}
if ((with_view)) && ! check_display; then
  echo '请开启 MobaXterm X server 和 SSH X11 转发后重连。仅在终端建图可运行 ~/map.sh --no-rviz。' >&2
  exit 1
fi
mkdir -p logs
exec 9>logs/map.start.lock
flock -w 90 9 || { echo '上次启动尚未完成，请检查 logs/mapping.log。'; exit 1; }
"$py" -B -u src/omni_navigation/scripts/mapping_replace.py

nodes=$(timeout 6 rosnode list 2>/dev/null || true)
if grep -Eq '^/(move_base|amcl|map_server|chassis|lslidar_driver_node|slam_gmapping)$' <<<"$nodes" ||
   fuser "${BASE_PORT:-/dev/ttyUSB0}" "${LASER_PORT:-/dev/ttyACM0}" >/dev/null 2>&1; then
  echo '检测到其他工程正在使用 ROS 或串口，未强制结束。' >&2
  exit 1
fi
echo '正在启动底盘、雷达和新的 gmapping …'
unset OMNI_MAPPING_RVIZ_PID OMNI_MAPPING_RVIZ_START
unset OMNI_MAPPING_LAUNCH_PID OMNI_MAPPING_LAUNCH_START
OMNI_MAPPING_RUN=$(cat /proc/sys/kernel/random/uuid)
export OMNI_MAPPING_RUN
cleanup() {
  trap '' INT TERM HUP
  echo '正在关闭本次建图会话，请稍候…'
  "$py" -B src/omni_navigation/scripts/mapping_replace.py --close-session
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
OMNI_RUN_ID=$OMNI_MAPPING_RUN nohup setsid bash run.sh mapping 9>&- </dev/null >logs/mapping.log 2>&1 &
launch=$!
export OMNI_MAPPING_LAUNCH_PID="$launch"
OMNI_MAPPING_LAUNCH_START=$(awk '{print $22}' "/proc/$launch/stat")
export OMNI_MAPPING_LAUNCH_START
for ((i=0;i<45;i++)); do
  kill -0 "$launch" 2>/dev/null || { tail -n 12 logs/mapping.log; exit 1; }
  if timeout 3 rosnode list 2>/dev/null | grep -x /slam_gmapping >/dev/null; then break; fi
  sleep 1
done

# mapping_replace already retired the old session. A window title alone
# cannot tell us which RViz to watch or close.
if ((with_view)); then
  echo '正在通过 X11 打开 RViz …'
  export LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1
  OMNI_RUN_ID=$OMNI_MAPPING_RUN nohup setsid bash run.sh rviz 9>&- </dev/null >logs/rviz.log 2>&1 &
  view=$!
  export OMNI_MAPPING_RVIZ_PID="$view"
  OMNI_MAPPING_RVIZ_START=$(awk '{print $22}' "/proc/$view/stat")
  export OMNI_MAPPING_RVIZ_START
fi

if ! "$py" -B src/omni_navigation/scripts/mapping_status.py --wait; then
  echo '未启用键盘，正在结束本次启动的建图会话。' >&2
  exit 1
fi
if ((with_view)); then
  # Keep the SSH command alive until OGRE finishes opening its extra X11
  # connections. A living RViz process alone can be an error dialog.
  if ! "$py" -B - "$view" <<'PY'
import os, socket, sys, time, rosgraph
try:
    from xmlrpc.client import ServerProxy, Error
except ImportError:
    from xmlrpclib import ServerProxy, Error
socket.setdefaulttimeout(2)
master = rosgraph.Master('/map_display_check')
pid = int(sys.argv[1])
end = time.time()+45
while time.time() < end:
    try:
        os.kill(pid, 0)
    except OSError:
        break
    with open('logs/rviz.log', 'rb') as log:
        if b'Unable to create the rendering window' in log.read():
            break
    subs = dict(master.getSystemState()[1]).get('/map', [])
    for node in subs:
        if node.startswith('/rviz'):
            # The master may still list a previous window after X11 died.
            try:
                server = ServerProxy(master.lookupNode(node))
                if server.getPid('/map_display_check')[2] == pid:
                    sys.exit(0)
            except (rosgraph.MasterError, socket.error, Error):
                continue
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
if ((!with_view)) || [[ -t 0 && -t 1 && -n ${SSH_TTY:-} && $(tty) == "$SSH_TTY" ]]; then
  exec 9>&-
  echo '检查通过后直接在此终端遥控。空格停车，Ctrl+C 存图后退出。'
  exec bash ./mapping_key.sh
elif command -v xterm >/dev/null; then
  echo '请切到 ROS-Mapping-Keys 直接遥控。空格停车，Ctrl+C 存图后退出。'
  nohup setsid xterm -T ROS-Mapping-Keys -geometry 66x16+989+70 -fa Monospace -fs 10 \
    -bg grey12 -fg white -e bash ./mapping_key.sh 9>&- </dev/null >logs/keys.log 2>&1 &
  keys=$!
  sleep .5
  kill -0 "$keys" 2>/dev/null || { tail -n 12 logs/keys.log; exit 1; }
  trap - EXIT  # mapping_key.sh now owns the session
  exec 9>&-
  if [[ ! -t 0 ]]; then wait "$keys" || true; fi
else
  exec 9>&-
  exec bash ./mapping_key.sh
fi
