#!/usr/bin/env bash
# Interactive SSH or X11 terminal for an existing mapping session.
set -eo pipefail
cd "$(dirname "$0")"
source "${OMNI_WS:-$PWD}/devel/setup.bash"
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
snapshot=
cleanup_mode=--close-session
cleanup() {
  trap '' INT HUP
  if [[ -n $snapshot ]]; then rm -f -- "$snapshot"; fi
  if [[ -n ${OMNI_MAPPING_LAUNCH_PID:-} || -n ${OMNI_MAPPING_RVIZ_PID:-} ]]; then
    "$py" -B src/omni_navigation/scripts/mapping_replace.py "$cleanup_mode"
    if [[ $cleanup_mode == --close-session ]]; then
      echo '本次建图会话已结束。'
    fi
  fi
}
trap cleanup EXIT
[[ -t 0 ]] || exit 1
if [[ -n ${SSH_TTY:-} && $(tty) == "$SSH_TTY" ]]; then
  unset OMNI_MAPPING_X11
elif [[ -n "$DISPLAY" ]]; then
  export OMNI_MAPPING_X11=1
fi
"$py" -B src/omni_navigation/scripts/mapping_status.py
mkdir -p logs
snapshot=$(mktemp "$PWD/logs/grid.XXXXXXXX")
export OMNI_MAPPING_SNAPSHOT="$snapshot"
export OMNI_LOG_DIR="$PWD/logs" OMNI_MAPPING_KEYS=1
# The foreground shell and keyboard receive Ctrl+C together. Let the keyboard
# publish zero and restore the terminal before saving from this shell.
status=0
detached=0
trap ':' INT
trap 'detached=1; exec </dev/null >>logs/mapping-exit.log 2>&1' HUP
# Keep an unsaved map alive on errors or while another launcher takes over.
cleanup_mode=--close-rviz
bash run.sh key || status=$?
trap '' INT  # A second Ctrl+C must not interrupt the save and window cleanup.
if (( !detached && status != 0 && status != 130 )); then exit "$status"; fi

# map.sh and nav.sh --from-map already save the old map under this lock.
exec 9>logs/map.start.lock
flock -n 9 || exit 0
echo '正在保存地图…'
if ! bash map.sh --save; then
  if [[ -s $snapshot ]]; then
    echo "已保留本次地图缓存 $snapshot" >&2
    snapshot=
  fi
  echo '存图失败，建图仍在运行时可用 ~/map.sh --save 重试。' >&2
  exit 1
fi
cleanup_mode=--close-session
if [[ -n ${OMNI_MAPPING_LAUNCH_PID:-} ]]; then
  echo '地图已保存，正在关闭本次建图窗口和后台节点…'
else
  echo '地图已保存，遥控已退出。'
fi
