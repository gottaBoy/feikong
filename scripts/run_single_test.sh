#!/usr/bin/env bash
set -o pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

echo "=== Feikong Single Drone Test (Headless) ==="
echo "Project: ${PROJECT_DIR}"

set +u
source /opt/ros/humble/setup.bash 2>/dev/null || true
set -u
export PYTHONPATH="${PROJECT_DIR}/src:${PYTHONPATH:-}"

echo ""
echo "[1/3] Starting ArduPilot SITL (built-in physics, no Gazebo)..."
bash "${PROJECT_DIR}/ardupilot_cfg/start_sitl.sh" 1 14540 &
SITL_PID=$!

echo "      Waiting 40s for SITL to initialize + GPS converge..."
sleep 40

echo "[2/3] Running single drone flight test..."
python3 -c "
import asyncio
import sys

async def test():
    from feikong.flight.drone import Drone

    d = Drone(drone_id=0)
    print('  Connecting to SITL...')
    await d.connect('tcp:127.0.0.1:5760')
    print('  Connected! Waiting for vehicle ready...')
    await d.wait_until_ready(timeout=90)
    print('  Vehicle ready! Arming...')
    await d.arm()
    print('  Armed! Taking off to 3m...')
    await d.takeoff(3.0)
    print('  Hovering at 3m...')
    await asyncio.sleep(3)

    # Warehouse layout (home=pad1 at x=1,y=1):
    #   A01: x=5.0, y=7.0  → NED offset north=6, east=4
    #   A02: x=8.5, y=7.0  → NED offset north=6, east=7.5
    # Fly at 5m altitude (indoor safe)

    print('  Flying to yard A01 (4m east, 6m north, 5m up)...')
    await d.goto(north=6.0, east=4.0, down=-5.0)
    await asyncio.sleep(3)
    print('  Flying to yard A02 (7.5m east, 6m north, 5m up)...')
    await d.goto(north=6.0, east=7.5, down=-5.0)
    await asyncio.sleep(3)
    print('  Return to pad1 and landing...')
    await d.land()
    await d.disconnect()
    print('  === TEST PASSED ===')

try:
    asyncio.run(test())
except Exception as e:
    print(f'  === TEST FAILED: {e} ===', file=sys.stderr)
    sys.exit(1)
"
TEST_RESULT=$?

echo ""
echo "[3/3] Cleaning up..."
kill $SITL_PID 2>/dev/null || true
wait 2>/dev/null

if [ $TEST_RESULT -eq 0 ]; then
    echo "=== All tests passed! ==="
else
    echo "=== Test failed (exit code: $TEST_RESULT) ==="
    exit $TEST_RESULT
fi
