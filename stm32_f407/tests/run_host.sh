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
"$out/test" m1spike
"$out/test" stall
"$out/test" reverse
"$out/test" m2stall
"$out/test" m2positive
"$out/test" m1low
"$out/test" brake
for wheel in 1 2 3; do "$out/test" "missing$wheel"; done
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -DIMU_FREERTOS=1 \
  -Itests/host -Itests/host/rtos -ICore/Inc -IRTOS tests/host/test_imu_rtos.c -lm -o "$out/imu"
"$out/imu"
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -ICore/Inc tests/host/test_stop_feedback.c -lm -o "$out/stop"
"$out/stop"
