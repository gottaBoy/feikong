# 仿真环境搭建与测试验证指南

## 前提条件

- Docker Desktop (macOS/Linux)
- X11 转发 (用于 Gazebo GUI)
- Python 3.10+ (本机单元测试)

---

## 测试验证总览

测试分为 3 个层级，从零依赖到完整仿真逐步推进：

```
Level 1: 单元测试 (本机, 无需 Docker/Gazebo/ROS)
  │  验证: 核心算法逻辑、数据结构、坐标转换
  │  耗时: < 1 分钟
  │
  ▼
Level 2: 组件验证 (Docker 容器内)
  │  验证: 贴图生成、Gazebo 场景加载、SITL 飞控、单机飞行
  │  耗时: 构建镜像 ~30 分钟, 验证 ~10 分钟
  │
  ▼
Level 3: 端到端仿真 (Docker 容器内, 全部节点)
  │  验证: 天车吊装→无人机跟拍→OCR识别→台账记录→多机轮换
  │  耗时: ~30 分钟完整流程
  │
  ▼
验证报告输出
  └─ docs/benchmark_report.md
```

---

## Level 1: 单元测试（本机直接跑）

**无需安装 Docker、ROS、Gazebo、MAVSDK**，所有外部依赖均已 mock。

### 1.1 安装最小依赖

```bash
cd feikong
python3 -m pip install pytest pytest-asyncio pyyaml aiohttp numpy
```

### 1.2 运行全部单元测试

```bash
export PYTHONPATH=$(pwd)/src:$PYTHONPATH
python3 -m pytest tests/ -v
```

### 1.3 测试文件说明

| 测试文件 | 覆盖模块 | 验证内容 |
|----------|----------|----------|
| `test_orbit_trajectory.py` | `flight/orbit.py`, `flight/safety.py` | 绕飞航点在圆上、yaw 朝向圆心、安全区域判定（地理围栏/限高/天车距离） |
| `test_scheduler.py` | `scheduler/mission_queue.py`, `scheduler/battery.py` | 任务入队/出队/标记完成、电量消耗/充电模拟、低电量轮换查找 |
| `test_e2e_workflow.py` | `crane/crane_state.py`, `inventory/coil_ledger.py`, `inventory/yard_map.py` | 状态机转换触发回调、台账持久化(JSON存/读)、坐标→垛位映射 |
| `test_drone_flight.py` | `flight/drone.py` | DroneState 默认值、ENU→NED 坐标转换 (`goto_local` 调用 `goto`) |
| `test_ocr_accuracy.py` | `vision/ocr.py` | 钢卷号正则 `[A-Z]{2}\d{6,8}` 匹配、OCR 结果解析与最佳匹配选取 |

### 1.4 预期输出

```
tests/test_drone_flight.py::TestDroneState::test_default_state PASSED
tests/test_drone_flight.py::TestDrone::test_init PASSED
tests/test_drone_flight.py::TestDrone::test_goto_local_converts_enu_to_ned PASSED
tests/test_e2e_workflow.py::TestEndToEndUnit::test_crane_lifting_triggers_mission PASSED
tests/test_e2e_workflow.py::TestEndToEndUnit::test_mission_to_ledger_record PASSED
tests/test_e2e_workflow.py::TestEndToEndUnit::test_yard_map_lookup PASSED
tests/test_e2e_workflow.py::TestEndToEndUnit::test_ledger_persistence PASSED
tests/test_ocr_accuracy.py::TestCoilIdPattern::test_valid_ids PASSED
tests/test_ocr_accuracy.py::TestCoilIdPattern::test_invalid_ids PASSED
tests/test_ocr_accuracy.py::TestOcrResult::test_valid_coil_id PASSED
tests/test_ocr_accuracy.py::TestOcrResult::test_invalid_coil_id PASSED
tests/test_ocr_accuracy.py::TestCoilOcr::test_read_finds_coil_id PASSED
tests/test_orbit_trajectory.py::TestOrbitWaypoints::test_waypoint_count PASSED
tests/test_orbit_trajectory.py::TestOrbitWaypoints::test_waypoints_form_circle PASSED
tests/test_orbit_trajectory.py::TestOrbitWaypoints::test_yaw_faces_center PASSED
tests/test_orbit_trajectory.py::TestSafetyMonitor::test_safe_position PASSED
tests/test_orbit_trajectory.py::TestSafetyMonitor::test_geofence_violation PASSED
tests/test_orbit_trajectory.py::TestSafetyMonitor::test_altitude_high PASSED
tests/test_orbit_trajectory.py::TestSafetyMonitor::test_crane_proximity PASSED
tests/test_orbit_trajectory.py::TestSafetyMonitor::test_low_battery PASSED
tests/test_scheduler.py::TestMissionQueue::test_enqueue_dequeue PASSED
tests/test_scheduler.py::TestMissionQueue::test_dequeue_timeout PASSED
tests/test_scheduler.py::TestMissionQueue::test_mark_complete PASSED
tests/test_scheduler.py::TestMissionQueue::test_mark_failed PASSED
tests/test_scheduler.py::TestBatteryManager::test_register_and_drain PASSED
tests/test_scheduler.py::TestBatteryManager::test_charge PASSED
tests/test_scheduler.py::TestBatteryManager::test_needs_swap PASSED
tests/test_scheduler.py::TestBatteryManager::test_find_replacement PASSED
```

**全部 PASSED = Level 1 通过，核心逻辑正确。**

---

## Level 2: 组件验证（Docker 容器内）

### 2.0 Docker 环境选择

项目提供两种 Docker 构建目标:

| 模式 | 构建命令 | 适用环境 | 包含组件 |
|------|---------|---------|---------|
| **headless** (默认) | `docker-compose build` | macOS / Linux (无 GPU) | SITL + ROS2 + pymavlink |
| **gazebo** (GPU) | `docker-compose --profile gpu build` | Linux + NVIDIA GPU | SITL + ROS2 + Gazebo + 相机渲染 |

```bash
# macOS 或无 GPU 的 Linux:
cd feikong/docker
docker-compose build             # 构建 headless 镜像
docker-compose up -d
docker exec -it feikong-sim bash

# Linux + NVIDIA GPU (需要 nvidia-container-toolkit):
cd feikong/docker
docker-compose --profile gpu build    # 构建 gazebo 镜像
docker-compose --profile gpu up -d
docker exec -it feikong-gazebo bash
```

> **注意**: Gazebo 模式要求宿主机已安装 [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html)，
> 并且运行 `xhost +local:docker` 允许 X11 转发。

### 2.1 构建 Docker 镜像

```bash
cd feikong/docker
docker-compose build       # 首次 ~30 分钟 (headless)
docker-compose up -d
docker exec -it feikong-sim bash
```

### 2.2 基础环境检查

```bash
# 在容器内执行
source /opt/ros/humble/setup.bash
export PYTHONPATH=/feikong/src:$PYTHONPATH

# 检查 ROS 2
ros2 --version
# 预期: ros2 (humble)

# 检查 ArduPilot SITL
python3 /opt/ardupilot/Tools/autotest/sim_vehicle.py --help | head -5
# 预期: 显示帮助信息

# 检查 Python 核心依赖
python3 -c "from pymavlink import mavutil; print('pymavlink OK')"
python3 -c "from feikong.flight.drone import Drone; print('Drone OK')"
```

### 2.3 ArduPilot SITL 启动

```bash
# 启动 1 个 SITL 实例（headless，无需 Gazebo）
bash ardupilot_cfg/start_sitl.sh 1 14540
# 等待 ~40s 让 SITL 编译 + GPS 收敛

# 验证 TCP 端口
lsof -i :5760
# 预期: arducopter 在监听
```

### 2.4 单机飞行验证

```bash
bash scripts/run_single_test.sh

# 预期输出:
# ✓ [pymavlink] EKF converged, flags=0x033F
# ✓ [pymavlink] armed (normal)
# ✓ [takeoff] accepted (alt=3.0m)
# ✓ Reached target! (dist=x.xm)   — 飞到 A01
# ✓ Reached target! (dist=x.xm)   — 飞到 A02
# ✓ === TEST PASSED ===
```

### 2.5 完整诊断（可选）

```bash
# 启动 SITL 后运行完整诊断脚本
python3 scripts/diag_full.py

# 预期:
# ✓ EK3_SRC1_POSXY = 3.0 (GPS)
# ✓ EKF converged  flags=0x033F
# ✓ ACK: cmd=400 result=0  (arm OK)
# ✓ 起飞→悬停→goto→降落 全流程通过
```

**全部通过 = Level 2 完成，飞行仿真环境可用。**

### 2.6 Gazebo 视觉仿真（Linux + GPU 环境）

> 以下步骤在 `feikong-gazebo` 容器内执行（需 `--profile gpu` 构建）

```bash
# 检查 GPU 是否可用
nvidia-smi
# 预期: 显示 NVIDIA GPU 信息

# 检查 Gazebo
gazebo --version
# 预期: Gazebo multi-robot simulator, version 11.x.x

# 加载库房场景
export GAZEBO_MODEL_PATH=/feikong/simulation/models
gazebo --verbose simulation/worlds/steel_warehouse.world &

# 验证:
# ✓ Gazebo GUI 显示库房模型 (50m×30m×12m)
# ✓ 可以看到垛位、钢卷（灰色圆柱体）
# ✓ 3 台黄色天车在轨道上
```

```bash
# 生成钢卷贴图
python3 scripts/generate_coil_textures.py
ls simulation/models/coil_textures/*.png | wc -l
# 预期: 30

# 构建 Gazebo 插件 (天车控制 + 钢卷吸附)
cd /feikong/simulation/plugins/crane_controller
mkdir -p build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)

cd /feikong/simulation/plugins/coil_attach
mkdir -p build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j$(nproc)
```

---

## Level 3: 端到端仿真验证

> **前提**: Level 3 需要 Gazebo 视觉渲染（相机拍摄 + OCR），
> 请使用 `feikong-gazebo` 容器（Linux + NVIDIA GPU 环境）。

### 3.1 启动完整仿真

```bash
# 一键启动 6 机仿真 + 3 天车 + 全部 ROS 节点
bash scripts/run_full_sim.sh 6 3

# 等待所有节点启动 (~20 秒)
# 终端显示 "All nodes running. Press Ctrl+C to stop."
```

### 3.2 监控关键 Topic（另开终端）

```bash
docker exec -it feikong-sim bash
source /opt/ros/humble/setup.bash

# 监控天车事件
ros2 topic echo /feikong/crane_event

# 监控识别记录
ros2 topic echo /feikong/ledger_entry

# 监控 0 号无人机状态
ros2 topic echo /feikong/drone/0/status
```

### 3.3 手动触发天车吊装

```bash
# 模拟天车 1 在 (10.0, 7.0, 5.0) 处起升
ros2 topic pub /crane/1/state std_msgs/String \
  "data: 'LIFTING 10.0 7.0 5.0'" --once

# 预期事件链:
# 1. /feikong/crane_event 出现:
#    {"crane_id":"1","old_state":"IDLE","new_state":"LIFTING","position":[10.0,7.0,5.0]}
#
# 2. scheduler_node 日志: "New mission M0001 for crane 1"
#    "Dispatched M0001 -> drone 0"
#
# 3. drone_controller_node 日志: "Mission: orbit"
#    无人机飞向 (10.0, 7.0, 5.0) 并执行绕飞
#
# 4. vision_node 日志: "OCR: 'SG240103' conf=0.92 latency=120ms"
#
# 5. /feikong/ledger_entry 出现:
#    {"coil_id":"SG240103","from_yard":"UNKNOWN","to_yard":"A02-L2","confidence":0.92,...}
```

### 3.4 多天车并行测试

```bash
# 同时触发 3 台天车
ros2 topic pub /crane/1/state std_msgs/String "data: 'LIFTING 10.0 7.0 5.0'" --once &
ros2 topic pub /crane/2/state std_msgs/String "data: 'LIFTING 15.0 20.0 3.0'" --once &
ros2 topic pub /crane/3/state std_msgs/String "data: 'LIFTING 20.0 7.0 4.0'" --once &

# 预期:
# ✓ 3 个 mission 同时入队
# ✓ 分别分配给 drone 0, 1, 2
# ✓ 3 架无人机各自飞向对应天车位置
# ✓ 3 条 ledger_entry 产生
```

### 3.5 电量轮换验证

```bash
# 监控电量
ros2 topic echo /feikong/drone/0/status | grep battery_pct

# 当 drone 0 电量 < 20% 时:
# ✓ scheduler 自动召回 drone 0
# ✓ 从 standby (3/4/5) 中选一架替换
# ✓ 新无人机绑定到 crane 1
```

### 3.6 OCR 基准测试

```bash
# 离线模式（用保存的测试图片）
python3 scripts/benchmark_ocr.py --mode offline --data-dir data/ocr_samples

# 输出示例:
# === OCR Benchmark Results ===
# Total images:       120
# Exact match rate:   88.3%
# Avg char accuracy:  94.1%
# Avg confidence:     0.891
# Avg latency:        85.2 ms
# Results saved to:   data/ocr_benchmark_results.json
```

**全部通过 = Level 3 完成，系统可用。**

---

## 验证检查清单

| # | 验证项 | 通过标准 | Level |
|---|--------|----------|-------|
| 1 | 单元测试全部通过 | 28/28 PASSED | 1 |
| 2 | 钢卷贴图生成 | 30 张 PNG 输出 | 2 |
| 3 | Gazebo 场景加载 | 库房+垛位+钢卷+天车可见 | 2 |
| 4 | SITL 启动 | 端口 14540 监听 | 2 |
| 5 | 单机起飞/航点/降落 | 无报错完成飞行 | 2 |
| 6 | Gazebo 插件编译 | `.so` 文件生成 | 2 |
| 7 | 天车 LIFTING → 无人机调度 | crane_event + mission 日志 | 3 |
| 8 | 绕飞 → OCR 识别 → 台账 | ledger_entry 出现正确钢卷号 | 3 |
| 9 | 3 天车并行 | 3 mission 同时执行不冲突 | 3 |
| 10 | 电量轮换 | 低电量自动切换 standby 机 | 3 |
| 11 | OCR 准确率 | 2~3m 距离 exact match > 85% | 3 |
| 12 | 响应时间 | 天车信号→无人机到位 < 15 秒 | 3 |

---

## 快速启动

### 1. Docker 环境

```bash
cd feikong/docker
docker-compose build       # 首次构建 ~30 min
docker-compose up -d       # 后台启动
docker exec -it feikong-sim bash
```

### 2. 单机测试

```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/feikong/src:$PYTHONPATH
bash scripts/run_single_test.sh
```

### 3. 完整 6 机仿真

```bash
bash scripts/run_full_sim.sh 6 3
```

---

## 环境变量

| 变量 | 说明 | 默认值 |
|------|------|--------|
| `GAZEBO_MODEL_PATH` | Gazebo 模型搜索路径 | `simulation/models` |
| `GAZEBO_PLUGIN_PATH` | Gazebo 插件路径 | `simulation/plugins/*/build` |
| `ARDUPILOT_HOME` | ArduPilot 源码路径 | `/opt/ardupilot` |
| `PYTHONPATH` | Python 模块搜索路径 | `src/` |

## 构建 Gazebo 插件

```bash
cd simulation/plugins/crane_controller
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

## 生成钢卷贴图

```bash
python3 scripts/generate_coil_textures.py
# 输出 30 张 SG240101~SG240130.png 到 simulation/models/coil_textures/
```

## macOS X11 转发

```bash
# 安装 XQuartz
brew install --cask xquartz
# 启动 XQuartz, 允许网络连接
xhost +local:docker
# docker-compose.yml 已配置 DISPLAY 和 X11 socket 挂载
```

---

## 常见问题

### SITL 连接超时
确保 `start_sitl.sh` 中的端口没有被占用，用 `lsof -i :5760` 检查。

### 单元测试 import 报错
确认 `PYTHONPATH` 包含 `src/` 目录：`export PYTHONPATH=$(pwd)/src:$PYTHONPATH`

### OCR 识别率低
1. 检查仿真相机分辨率是否足够 (建议 1920×1080+)
2. 确认拍摄距离 < 3m
3. 光照不足时在 `.world` 文件中增加光源

---

## ArduPilot SITL 踩坑指南

> 本节记录调试 SITL 仿真中遇到的关键问题及解决方案，避免后续重复踩坑。

### 1. EK3_SRC 参数枚举值（最关键！）

**现象**: 设置 `EK3_SRC1_POSXY=1` 后，EKF 始终报 `flags=0x00A7` (CONST_POS)，
arming 失败: `AHRS: Check EK3_SRC1_POSXY`。

**根因**: `EK3_SRC1_POSXY` 的枚举值中 **GPS = 3，不是 1**。值 1 在 SourceXY 枚举中
无有效映射（BARO=1 已被注释），落入 default case 被判定为非法值。

**正确枚举值** (源码 `AP_NavEKF_Source.h`):

```
SourceXY (用于 EK3_SRC*_POSXY):
  0 = None
  3 = GPS          ← 注意不是 1！
  4 = Beacon
  5 = OpticalFlow
  6 = ExternalNav
  7 = WheelEncoder

SourceZ (用于 EK3_SRC*_POSZ):
  0 = None
  1 = Baro         ← 这里 1 才是 Baro
  2 = Rangefinder
  3 = GPS
  6 = ExternalNav

SourceYaw (用于 EK3_SRC*_YAW):
  0 = None
  1 = Compass
  2 = GPS
  3 = GPS+Compass Fallback
  6 = ExternalNav
  8 = GSF (Gaussian Sum Filter)
```

**正确配置** (copter.parm):

```
EK3_SRC1_POSXY      3    # GPS
EK3_SRC1_POSZ       1    # Baro
EK3_SRC1_VELXY      3    # GPS
EK3_SRC1_VELZ       3    # GPS
EK3_SRC1_YAW        1    # Compass
```

### 2. SITL 多 IMU 导致 EKF 不收敛

**现象**: SITL 默认模拟 3 个 IMU，`-w`(wipe-eeprom) 清除校准数据后，
IMU 之间读数不一致: `Accels inconsistent` / `Gyros inconsistent`，
EKF3 初始化 3 条 lane 但无法收敛。

**解决**: 强制 EKF3 只用 1 个 IMU:

```
EK3_IMU_MASK        1    # 只用 IMU0（bitmask: bit0=IMU0）
INS_USE2            0    # 禁用 IMU1
INS_USE3            0    # 禁用 IMU2
INS_GYR_CAL         0    # 跳过陀螺仪自动校准
```

### 3. `-w` (wipe-eeprom) 标志的副作用

**现象**: `sim_vehicle.py -w` 导致 SITL 进入 "Loaded defaults" 无限循环，
或清除 IMU 校准数据后产生 inconsistent 错误。

**建议**:
- 日常启动 **不要用** `-w`
- 需要加载新参数时，使用 `--add-param-file` 配合干净的参数文件
- 如果必须 `-w`，同时设置 `EK3_IMU_MASK=1` 和 `INS_USE2/3=0`

### 4. `ARMING_CHECK` 参数已改名

**现象**: 设置 `ARMING_CHECK=0` 无效，参数实际值读回 `None`。

**原因**: 在 ArduPilot 4.4+ 中，`ARMING_CHECK` 已改名为 `ARMING_SKIPCHK`。
旧名称虽然能被接受但行为不确定。

**建议**: 在 SITL 中通过禁用具体 failsafe 来绕过检查，而非依赖 `ARMING_CHECK`:

```
FS_THR_ENABLE       0
FS_BATT_ENABLE      0
FS_GCS_ENABLE       0
BATT_MONITOR        0
BATT_FS_LOW_ACT     0
BATT_FS_CRT_ACT     0
```

### 5. pymavlink 消息缓冲区积压

**现象**: `recv_match(type="GLOBAL_POSITION_INT")` 返回的位置严重滞后，
无人机已在飞但报告位置始终为 (0,0,0)。

**原因**: pymavlink 连接的内部缓冲区在 sleep 期间会积攒大量消息。
`recv_match` 返回的是缓冲区中**最早的**匹配消息。

**解决**: 读取位置前先排空缓冲区，只取最新消息:

```python
def get_latest_position(conn):
    latest = None
    while True:
        m = conn.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=(latest is None),  # 第一次阻塞等待
            timeout=3,
        )
        if m is None:
            break
        latest = m
    return latest
```

### 6. GUIDED 模式需要持续发送位置目标

**现象**: `SET_POSITION_TARGET_GLOBAL_INT` 只发一次，无人机不移动。

**原因**: ArduPilot GUIDED 模式的位置目标有内部超时机制。

**解决**: 在等待到达目标期间，每秒重新发送一次位置指令:

```python
while not reached:
    send_position_target(lat, lon, alt)
    pos = get_latest_position()
    if distance(pos, target) < tolerance:
        break
    await asyncio.sleep(1)
```

### 7. MAVSDK 与 ArduPilot 的兼容性问题

**现象**: MAVSDK-Python 连接 ArduPilot SITL 后 arm 始终返回 `FAILED`，
即使所有预检条件已满足。

**原因**: MAVSDK 主要面向 PX4，对 ArduPilot 的 GUIDED 模式和 arm 流程兼容性有限。

**解决**: 使用 `pymavlink` 作为默认 backend:

```python
drone = Drone(drone_id=0, backend="pymavlink")  # 默认
await drone.connect("tcp:127.0.0.1:5760")
```

如需 PX4 支持，可切换 `backend="mavsdk"`（需安装 mavsdk 包）。

### 8. Docker macOS ARM64 注意事项

| 问题 | 解决 |
|------|------|
| Gazebo Classic 11 无 ARM64 包 | 使用 headless 模式，不依赖 Gazebo GUI |
| `ros-humble-gazebo-ros-pkgs` 不可用 | 改用 `ros-humble-ros-base` |
| GPU passthrough 不支持 | SITL 内置物理引擎足够飞行测试 |
| X11 转发不稳定 | 纯命令行操作，无需 GUI |

### 快速诊断脚本

容器内可用以下诊断工具:

```bash
# 完整飞行诊断 (连接→设参→EKF等待→arm→起飞→goto→降落)
python3 scripts/diag_full.py

# 参数读取诊断 (确认 EKF/IMU 参数是否正确加载)
python3 scripts/diag_params.py

# 实时 GPS/EKF 状态监控
python3 scripts/diag_monitor.py
```
