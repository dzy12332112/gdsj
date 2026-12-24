#!/usr/bin/env bash
# Interactive SSH or X11 terminal for an existing mapping session.
set -eo pipefail
cd "$(dirname "$0")"
source "${OMNI_WS:-$HOME/omni_nano_ws}/devel/setup.bash"
[[ -t 0 ]] || exit 1
echo 'ROS mapping | manual driving'
echo 'Check clearance and keep the emergency stop ready.'
echo 'W/S forward/back   A/D left/right   Q clockwise   E CCW'
echo 'Z/C diagonals   +/- speed   [/] turn rate'
echo 'Default 0.50 m/s and 1.6 rad/s'
echo 'Requires STM32 track=5, hold=0 and 200 ms watchdog'
echo 'After timeout release keys and press SPACE.'
if [[ -n ${SSH_TTY:-} && $(tty) == "$SSH_TTY" ]]; then
  unset OMNI_MAPPING_X11
  echo 'SSH keyboard | keep this terminal focused'
elif [[ -n "$DISPLAY" ]]; then
  export OMNI_MAPPING_X11=1
fi
echo 'SPACE stop   X exit driving and save a new map'
echo 'Press ENTER to enable keys. Type x then ENTER to cancel.'
while true; do
  IFS= read -r answer || exit 1
  case "$answer" in
    x|X) exit 0 ;;
    '') break ;;
    *) echo 'Waiting for ENTER' ;;
  esac
done
py=python
if [[ ${ROS_DISTRO:-} == noetic ]]; then py=python3; fi
"$py" -B mapping_status.py
export OMNI_LOG_DIR="$PWD/logs"
bash run.sh key
echo 'Saving the current map...'
bash map.sh --save
echo 'Mapping stays active. Press ENTER to close this terminal.'
read -r
