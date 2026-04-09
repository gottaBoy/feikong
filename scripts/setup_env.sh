#!/usr/bin/env bash
set -euo pipefail

echo "=== Feikong Environment Setup ==="

if ! command -v ros2 &>/dev/null; then
    echo "[ERROR] ROS 2 Humble not found. Please use the Docker environment."
    echo "        cd docker && docker-compose up -d"
    exit 1
fi

echo "[1/4] Installing Python dependencies..."
pip3 install --no-cache-dir -r "$(dirname "$0")/../requirements.txt"

echo "[2/4] Building Gazebo plugins..."
for plugin_dir in "$(dirname "$0")/../simulation/plugins"/*/; do
    if [ -f "${plugin_dir}/CMakeLists.txt" ]; then
        plugin_name=$(basename "$plugin_dir")
        echo "  Building ${plugin_name}..."
        mkdir -p "${plugin_dir}/build"
        cd "${plugin_dir}/build"
        cmake .. -DCMAKE_BUILD_TYPE=Release
        make -j"$(nproc)"
        cd - >/dev/null
    fi
done

echo "[3/4] Setting environment variables..."
FEIKONG_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export GAZEBO_MODEL_PATH="${FEIKONG_ROOT}/simulation/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_PLUGIN_PATH="${FEIKONG_ROOT}/simulation/plugins/crane_controller/build:${FEIKONG_ROOT}/simulation/plugins/coil_attach/build:${GAZEBO_PLUGIN_PATH:-}"

echo "[4/4] Generating coil textures..."
python3 "${FEIKONG_ROOT}/scripts/generate_coil_textures.py"

echo "=== Setup Complete ==="
echo "GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}"
echo "GAZEBO_PLUGIN_PATH=${GAZEBO_PLUGIN_PATH}"
