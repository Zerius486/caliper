#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "Usage: $0 <test_file.c> [extra gcc flags or extra .c files...]" >&2
  exit 2
fi

TEST_SRC="$1"
shift

if [ ! -f "$TEST_SRC" ]; then
  echo "Error: Test source '$TEST_SRC' not found." >&2
  exit 2
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
STUBS_DIR="$SCRIPT_DIR/stubs"

OUT_BIN="/tmp/caliper_host_test_bin_$$"
cleanup() {
  rm -f "$OUT_BIN"
}
trap cleanup EXIT

cd "$REPO_ROOT"

gcc -std=gnu11 -O1 -g -Wall -Wextra -Werror \
  -ffunction-sections -fdata-sections \
  -I"$STUBS_DIR" \
  -Icaliper/inc/algorithm \
  -Icaliper/inc/bsp \
  -Icaliper/inc/device \
  -Icaliper/inc/app \
  "$TEST_SRC" \
  "$STUBS_DIR/h7_host_stubs.c" \
  caliper/src/algorithm/*.c \
  caliper/src/bsp/bsp_stream.c \
  caliper/src/device/dev_peripheral.c \
  caliper/src/device/dev_bmi088.c \
  caliper/src/device/dev_dji_motor.c \
  caliper/src/device/dev_dm_motor.c \
  caliper/src/device/dev_lk_motor.c \
  caliper/src/device/dev_dji_dt7.c \
  caliper/src/app/app_referee.c \
  "$@" \
  -Wl,--gc-sections \
  -lm \
  -o "$OUT_BIN"

"$OUT_BIN"
