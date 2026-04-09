#!/usr/bin/env bash
set -eo pipefail

# Start N ArduPilot SITL instances for multi-drone simulation.
# Usage: ./start_sitl.sh [NUM_INSTANCES] [BASE_PORT]
#   NUM_INSTANCES: number of SITL instances (default: 1)
#   BASE_PORT:     first MAVSDK port (default: 14540, increments by 10)

NUM=${1:-1}
BASE_PORT=${2:-14540}

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ARDUPILOT_DIR="${ARDUPILOT_HOME:-/opt/ardupilot}"
PARAMS_FILE="${SCRIPT_DIR}/default_params/copter.parm"

if [ ! -d "$ARDUPILOT_DIR" ]; then
    echo "[ERROR] ArduPilot not found at $ARDUPILOT_DIR"
    echo "        Set ARDUPILOT_HOME or use the Docker environment."
    exit 1
fi

echo "=== Starting ${NUM} SITL instance(s), base port ${BASE_PORT} ==="

PIDS=()
for i in $(seq 0 $((NUM - 1))); do
    PORT=$((BASE_PORT + i * 10))
    SYSID=$((i + 1))
    INSTANCE=$i

    INSTANCE_DIR="/tmp/sitl_instance_${i}"
    mkdir -p "$INSTANCE_DIR"

    TCP_PORT=$((5760 + i * 10))
    echo "[SITL-${i}] sysid=${SYSID} tcp_port=${TCP_PORT}"

    cd "$ARDUPILOT_DIR"
    python3 Tools/autotest/sim_vehicle.py \
        -v ArduCopter \
        --instance "$INSTANCE" \
        --sysid "$SYSID" \
        -f quad \
        --add-param-file "$PARAMS_FILE" \
        --no-mavproxy \
        -I "$INSTANCE" \
        --speedup 1 \
        -D \
        &
    PIDS+=($!)

    sleep 2
done

echo "=== All ${NUM} SITL instance(s) started ==="
echo "PIDs: ${PIDS[*]}"
echo "Connect drones at ports: $(seq -s ', ' $BASE_PORT 10 $((BASE_PORT + (NUM-1)*10)))"

trap 'echo "Stopping SITL..."; kill "${PIDS[@]}" 2>/dev/null; wait' EXIT

wait
