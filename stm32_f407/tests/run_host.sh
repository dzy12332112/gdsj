#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Itests/host -ICore/Inc \
  tests/host/test_encoder.c -o "$out/encoder"
"$out/encoder"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Itests/host -ICore/Inc \
  tests/host/test_control.c Core/Src/serial.c Core/Src/chassis.c Core/Src/pid.c Core/Src/motor.c \
  -lm -o "$out/test"
"$out/test"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Itests/host -ICore/Inc tests/host/test_battery.c -o "$out/battery"
"$out/battery"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DIMU_FREERTOS=1 \
  -Itests/host -Itests/host/rtos -ICore/Inc -IRTOS tests/host/test_imu_rtos.c -lm -o "$out/imu"
"$out/imu"
