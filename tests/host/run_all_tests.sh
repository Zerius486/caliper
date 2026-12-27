#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

cd "$REPO_ROOT"

echo "[1/9] test_smoke (RMUL)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c

echo "[2/9] test_smoke (RMUC)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[3/9] test_peripheral"
./tests/host/run_host_test.sh tests/host/test_peripheral.c

echo "[4/9] test_devices"
./tests/host/run_host_test.sh tests/host/test_devices.c

echo "[5/9] test_protocols (RMUL)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c

echo "[6/9] test_protocols (RMUC)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[7/9] test_algorithms"
./tests/host/run_host_test.sh tests/host/test_algorithms.c

echo "[8/9] test_ladrc"
./tests/host/run_host_test.sh tests/host/test_ladrc.c caliper/src/app/app_task.c

echo "[9/9] test_seria_link"
./tests/host/run_host_test.sh tests/host/test_seria_link.c caliper/src/app/app_seria_link.c

echo "All 9 host test runs passed."
