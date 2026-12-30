#!/usr/bin/env bash
# Standalone Jetson calibration. No ROS or chassis connection.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONIOENCODING=utf-8
if [[ $(uname -m) == aarch64 ]]; then
    export OPENBLAS_CORETYPE=${OPENBLAS_CORETYPE:-ARMV8}
fi
py=${PYTHON3:-python3}
if ! "$py" -B -c 'import cv2, numpy' 2>/dev/null; then
    export PYTHONNOUSERSITE=1
fi
exec "$py" -uB camera_calibration.py "$@"
