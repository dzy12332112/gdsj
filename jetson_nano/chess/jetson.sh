#!/usr/bin/env bash
# Bare interactive team commands run the full match after automatic checks.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")/.."
export OMNI_WS="$PWD"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ $(uname -m) == aarch64 ]]; then
    export OPENBLAS_CORETYPE=${OPENBLAS_CORETYPE:-ARMV8}
fi
py=${PYTHON3:-python3}
d=${ROS_DISTRO:-melodic}
mode=${1:-help}
if (($#)); then shift; fi

ros_base() {
    case "$d" in melodic|noetic) ;; *) echo "Unsupported ROS_DISTRO=$d" >&2; exit 2;; esac
    [[ -r /opt/ros/$d/setup.bash ]] || { echo "Install ROS 1 $d first." >&2; exit 1; }
    source "/opt/ros/$d/setup.bash"
}
workspace() {
    ros_base
    [[ -r devel/setup.bash ]] || { echo 'Run bash chess/jetson.sh install first.' >&2; exit 1; }
    source "$OMNI_WS/devel/setup.bash"
}
ros_test() {
    local pkg path
    local ros_py=python
    if [[ $d == noetic ]]; then ros_py=python3; fi
    "$ros_py" -B -c 'import rospy, tf2_ros, serial, yaml, move_base_msgs.msg, sensor_msgs.msg'
    for pkg in omni_navigation omni_chassis lslidar_driver amcl map_server; do
        path=$(rospack find "$pkg")
        echo "$pkg $path"
        if [[ $pkg == omni_* && ! "$path" -ef "$OMNI_WS/src/$pkg" ]]; then
            echo "Another workspace is shadowing $pkg" >&2
            exit 1
        fi
    done
    MAP="$PWD/chess/pitch.yaml" "$ros_py" -B src/omni_navigation/scripts/nav_map.py
}
case "$mode" in
    install)
        ros_base
        [[ -s chess/chess.onnx ]] || { echo 'Missing chess/chess.onnx.' >&2; exit 1; }
        missing=()
        env -u PYTHONPATH "$py" -c 'import numpy' 2>/dev/null || missing+=(python3-numpy)
        env -u PYTHONPATH "$py" -c 'import cv2' 2>/dev/null || missing+=(python3-opencv)
        env -u PYTHONPATH "$py" -c 'import serial' 2>/dev/null || missing+=(python3-serial)
        if ((${#missing[@]})); then
            sudo apt-get update
            sudo apt-get install -y "${missing[@]}"
        fi
        if [[ ! -r devel/setup.bash || ! -d src/n10 ]]; then
            bash run.sh install
        fi
        workspace
        ros_test
        env -u PYTHONPATH "$py" -B chess/build_engine.py --current || env -u PYTHONPATH "$py" -B chess/build_engine.py
        ;;
    benchmark)
        export OMNI_INFER_CPUS=${OMNI_INFER_CPUS:-3}
        exec env -u PYTHONPATH "$py" -B chess/benchmark.py "$@"
        ;;
    build) exec env -u PYTHONPATH "$py" -B chess/build_engine.py "$@" ;;
    snapshot)
        exec env -u PYTHONPATH "$py" -B chess/benchmark.py --snapshot "$@"
        ;;
    calibrate|vision|simulate|compare|replay)
        if [[ $mode == vision ]]; then
            export OMNI_INFER_CPUS=${OMNI_INFER_CPUS:-3}
        fi
        exec env -u PYTHONPATH "$py" -B "chess/$mode.py" "$@"
        ;;
    doctor)
        workspace
        ros_test
        if (($#)); then exec env -u PYTHONPATH "$py" -B chess/doctor.py "$@"; fi
        exec env -u PYTHONPATH "$py" -B chess/vision.py --detect-only
        ;;
    test)
        env -u PYTHONPATH "$py" -B -c 'import cv2, numpy'
        exec env -u PYTHONPATH "$py" -B -m unittest discover -v -s tests -p 'test_chess*.py'
        ;;
    amcl)
        workspace
        export MAP="$PWD/chess/pitch.yaml"
        exec bash run.sh amcl
        ;;
    rviz)
        workspace
        exec rviz -d src/omni_navigation/rviz/navigation.rviz
        ;;
    status)
        workspace
        exec timeout 8 rostopic echo -n 1 /navigation/status/data
        ;;
    red|white)
        export OMNI_INFER_CPUS=${OMNI_INFER_CPUS:-3}
        if [[ $# -eq 0 && -t 0 ]]; then
            echo "AUTO START: $mode, race. Keep clear. Ctrl+C to stop."
            set -- --execute --race --launch
        fi
        # A launched real-car session owns the camera and private ROS master.
        # Start the same-session map/camera/health page unless explicitly disabled.
        has_launch=0
        has_monitor=0
        for flag in "$@"; do
            [[ $flag == --launch ]] && has_launch=1
            [[ $flag == --monitor || $flag == --no-monitor ]] && has_monitor=1
        done
        if ((has_launch && !has_monitor)); then
            set -- "$@" --monitor
        fi
        if [[ ${1:-} == --preview ]]; then
            shift
            exec env -u PYTHONPATH "$py" -B chess/camera_video.py "$mode" "$@"
        fi
        if [[ ${1:-} == --sim ]]; then
            shift
            for flag in "$@"; do
                [[ $flag != --execute && $flag != --check ]] || exit 2
            done
        fi
        for flag in "$@"; do
            if [[ $flag == --check || $flag == --execute ]]; then
                workspace
                break
            fi
        done
        exec "$py" -B chess/play.py "$mode" "$@"
        ;;
    *)
        echo 'bash chess/jetson.sh install | benchmark | build [--workspace 512] | doctor | test | amcl | rviz | status'
        echo 'bash chess/jetson.sh calibrate | vision | snapshot | simulate | compare | replay [options]'
        echo 'No arguments in an interactive terminal: automatic race start, no prompt!'
        echo 'bash chess/red.sh or bash chess/white.sh [--preview | --sim | --launch --check | --launch --execute --trips 1]'
        echo 'Launched real-car sessions also start the map + camera + health monitor.'
        if [[ $mode != help ]]; then exit 2; fi
        ;;
esac
