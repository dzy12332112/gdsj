#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT
"${CC:-cc}" -std=c11 -O2 -Wall -Wextra -Werror -Itests/host -ICore/Inc \
  tests/host/test_control.c Core/Src/serial.c Core/Src/chassis.c Core/Src/pid.c Core/Src/motor.c \
  -lm -o "$out/test"
"$out/test"
"$out/test" stall
"$out/test" reverse
"$out/test" m2stall
"$out/test" m2positive
"$out/test" m1low
