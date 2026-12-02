#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
TMP_DIR=$(mktemp -d "${TMPDIR:-/tmp}/rk3588-host-tests.XXXXXX")
trap 'rm -rf "$TMP_DIR"' EXIT INT TERM

C_FLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined"
CXX_FLAGS="-std=c++17 -Wall -Wextra -Werror"

STM32_INC="
  -I$ROOT/tests/host/stubs
  -I$ROOT/stm32/board
  -I$ROOT/stm32/app/calib
  -I$ROOT/stm32/app/control
  -I$ROOT/stm32/app/bus
  -I$ROOT/stm32/app/sense
  -I$ROOT/stm32/app/console
"

echo "[1/4] Build and run STM32 bus tests (can_io.c + can_codec.c) [ASAN+UBSAN]"
# shellcheck disable=SC2086
clang $C_FLAGS $STM32_INC \
  "$ROOT/tests/host/test_stm32_bus.c" \
  "$ROOT/tests/host/stubs/stm32_stubs.c" \
  "$ROOT/stm32/app/bus/can_io.c" \
  "$ROOT/stm32/app/bus/can_codec.c" \
  "$ROOT/stm32/app/control/motor.c" \
  "$ROOT/stm32/app/control/encoder.c" \
  "$ROOT/stm32/app/control/pid.c" \
  -lm -o "$TMP_DIR/test_stm32_bus"
"$TMP_DIR/test_stm32_bus"

echo "[2/4] Build and run STM32 control and AHRS tests (motor.c + encoder.c + pid.c + madgwick.c) [ASAN+UBSAN]"
# shellcheck disable=SC2086
clang $C_FLAGS $STM32_INC \
  "$ROOT/tests/host/test_stm32_control.c" \
  "$ROOT/tests/host/stubs/stm32_stubs.c" \
  "$ROOT/stm32/app/control/motor.c" \
  "$ROOT/stm32/app/control/encoder.c" \
  "$ROOT/stm32/app/control/pid.c" \
  "$ROOT/stm32/app/sense/madgwick.c" \
  -lm -o "$TMP_DIR/test_stm32_control"
"$TMP_DIR/test_stm32_control"

echo "[3/4] Build and run robot_ai postproc and projection tests [O2]"
clang++ $CXX_FLAGS -O2 -Wno-unused-function -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/decode.cpp" \
  -o "$TMP_DIR/decode_o2.o"
clang++ $CXX_FLAGS -O2 -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/nms.cpp" \
  -o "$TMP_DIR/nms_o2.o"
clang++ $CXX_FLAGS -O2 -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/yolo_postprocess.cpp" \
  -o "$TMP_DIR/yolo_o2.o"
clang++ $CXX_FLAGS -O2 -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/tests/host/test_robot_ai.cpp" \
  -o "$TMP_DIR/test_robot_ai_o2.o"
clang++ $CXX_FLAGS -O2 \
  "$TMP_DIR/test_robot_ai_o2.o" "$TMP_DIR/decode_o2.o" "$TMP_DIR/nms_o2.o" "$TMP_DIR/yolo_o2.o" \
  -o "$TMP_DIR/test_robot_ai_o2"
"$TMP_DIR/test_robot_ai_o2"

echo "[4/4] Build and run robot_ai postproc and projection tests [ASAN+UBSAN]"
SAN_FLAGS="-O1 -g -fsanitize=address,undefined"
clang++ $CXX_FLAGS $SAN_FLAGS -Wno-unused-function -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/decode.cpp" \
  -o "$TMP_DIR/decode_san.o"
clang++ $CXX_FLAGS $SAN_FLAGS -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/nms.cpp" \
  -o "$TMP_DIR/nms_san.o"
clang++ $CXX_FLAGS $SAN_FLAGS -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/app/src/robot_ai/src/postproc/yolo_postprocess.cpp" \
  -o "$TMP_DIR/yolo_san.o"
clang++ $CXX_FLAGS $SAN_FLAGS -c \
  -I"$ROOT/app/src/robot_ai/include" \
  -I"$ROOT/app/src/robot_ai/src/postproc" \
  "$ROOT/tests/host/test_robot_ai.cpp" \
  -o "$TMP_DIR/test_robot_ai_san.o"
clang++ $CXX_FLAGS $SAN_FLAGS \
  "$TMP_DIR/test_robot_ai_san.o" "$TMP_DIR/decode_san.o" "$TMP_DIR/nms_san.o" "$TMP_DIR/yolo_san.o" \
  -o "$TMP_DIR/test_robot_ai_san"
"$TMP_DIR/test_robot_ai_san"

echo "ALL HOST TESTS PASSED"
