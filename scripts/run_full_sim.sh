#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

NUM_DRONES=${1:-6}
NUM_CRANES=${2:-3}

echo "=== Feikong Full Simulation ==="
echo "Drones: ${NUM_DRONES}, Cranes: ${NUM_CRANES}"

source /opt/ros/humble/setup.bash 2>/dev/null || true

export GAZEBO_MODEL_PATH="${PROJECT_DIR}/simulation/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="${PROJECT_DIR}/simulation/plugins/crane_controller/build:${PROJECT_DIR}/simulation/plugins/coil_attach/build:${GAZEBO_PLUGIN_PATH:-}"
export PYTHONPATH="${PROJECT_DIR}/src:${PYTHONPATH:-}"

PIDS=()
cleanup() {
    echo "Shutting down..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null
    echo "Done."
}
trap cleanup EXIT

echo "[1/5] Starting Gazebo..."
gazebo --verbose "${PROJECT_DIR}/simulation/worlds/steel_warehouse.world" \
    -s libgazebo_ros_factory.so &
PIDS+=($!)
sleep 5

echo "[2/5] Starting ${NUM_DRONES} SITL instances..."
bash "${PROJECT_DIR}/ardupilot_cfg/start_sitl.sh" "$NUM_DRONES" 14540 &
PIDS+=($!)
sleep 15

echo "[3/5] Starting drone controller nodes..."
for i in $(seq 0 $((NUM_DRONES - 1))); do
    PORT=$((14540 + i * 10))
    GRPC=$((50051 + i))
    python3 "${PROJECT_DIR}/src/nodes/drone_controller_node.py" \
        --ros-args -p drone_id:="$i" -p grpc_port:="$GRPC" -p connection:="udp://:${PORT}" &
    PIDS+=($!)
done
sleep 5

echo "[4/5] Starting core nodes..."
python3 "${PROJECT_DIR}/src/nodes/crane_monitor_node.py" \
    --ros-args -p crane_ids:="['1','2','3']" &
PIDS+=($!)

python3 "${PROJECT_DIR}/src/nodes/scheduler_node.py" \
    --ros-args -p num_drones:="$NUM_DRONES" \
    -p active_drones:="[0,1,2]" -p standby_drones:="[3,4,5]" &
PIDS+=($!)

python3 "${PROJECT_DIR}/src/nodes/vision_node.py" &
PIDS+=($!)

echo "[5/5] All nodes running. Press Ctrl+C to stop."
echo ""
echo "Monitor topics:"
echo "  ros2 topic echo /feikong/crane_event"
echo "  ros2 topic echo /feikong/ledger_entry"
echo "  ros2 topic echo /feikong/drone/0/status"
echo ""

wait
