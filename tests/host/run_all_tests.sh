#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

cd "$REPO_ROOT"

echo "[1/8] test_smoke (RMUL)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c

echo "[2/8] test_smoke (RMUC)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[3/8] test_peripheral"
./tests/host/run_host_test.sh tests/host/test_peripheral.c

echo "[4/8] test_devices"
./tests/host/run_host_test.sh tests/host/test_devices.c

echo "[5/8] test_protocols (RMUL)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c

echo "[6/8] test_protocols (RMUC)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[7/8] test_algorithms"
./tests/host/run_host_test.sh tests/host/test_algorithms.c

echo "[8/8] test_ladrc"
./tests/host/run_host_test.sh tests/host/test_ladrc.c caliper/src/app/app_task.c

echo "All 8 host test runs passed."
