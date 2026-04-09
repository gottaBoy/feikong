# Feikong 系统架构

## 概述

Feikong 是一个基于无人机的钢卷号自动识别系统，采用 ArduPilot SITL (headless) 进行飞行仿真验证。

## 架构图

```
┌─────────────────────────────────────────────────────┐
│              ArduPilot SITL (内置物理引擎)              │
│                                                      │
│  ┌──────────────────────────────────────────────┐    │
│  │  虚拟无人机 (Quad-X)                           │    │
│  │  GPS / IMU / 气压计 / 罗盘 (模拟传感器)          │    │
│  └──────────────────┬───────────────────────────┘    │
│                     │ MAVLink TCP :5760              │
└─────────────────────┼────────────────────────────────┘
                      │
     ┌────────────────┴──── (可选, Linux + GPU) ──┐
     │        Gazebo Classic 11                    │
     │  钢卷模型 / 天车插件 / 相机渲染 / 3D 场景     │
     └─────────────────────────────────────────────┘
                      │
┌─────────────────────┼────────────────────────────────┐
│          飞行控制层 (Drone Facade)                      │
│  ┌──────────────────┴───────────────────────────┐     │
│  │  Drone  (backend-agnostic API)                │    │
│  │  ├─ PymavlinkBackend (默认, ArduPilot)        │    │
│  │  └─ MavsdkBackend    (可选, PX4)              │    │
│  └──────────────────┬───────────────────────────┘     │
│                     │                                 │
│              ROS 2 Humble 通信层                       │
│  ┌──────────────┐  ┌────────────────┐ ┌────────────┐  │
│  │CraneMonitor  │  │ DroneController│ │ VisionNode │  │
│  │  Node        │  │  Node (x6)     │ │            │  │
│  └──────┬───────┘  └────────┬───────┘ └─────┬──────┘  │
│         │ crane_event       │ mission        │ result  │
│  ┌──────┴───────────────────┴────────────────┴──────┐  │
│  │              SchedulerNode                        │  │
│  │  ┌──────────┐ ┌──────────┐ ┌───────────────────┐ │  │
│  │  │MissionQ  │ │Dispatcher│ │ BatteryManager    │ │  │
│  │  └──────────┘ └──────────┘ └───────────────────┘ │  │
│  └──────────────────────────────────────────────────┘  │
│         │                                              │
│  ┌──────┴──────────────────────────────────────────┐   │
│  │              Inventory Layer                      │  │
│  │  ┌──────────┐ ┌──────────┐ ┌──────────────────┐ │   │
│  │  │ YardMap  │ │CoilLedger│ │   WDS Client     │ │   │
│  │  └──────────┘ └──────────┘ └──────────────────┘ │   │
│  └──────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────┘
```

## 飞控 Backend 设计

`Drone` 类采用 Facade + Strategy 模式，上层 API 与底层飞控协议解耦:

```
DroneBackend (Protocol)
  ├── PymavlinkBackend   pymavlink 直连 ArduPilot (默认)
  │     └── TCP :5760, MAVLink 协议
  └── MavsdkBackend      MAVSDK gRPC → PX4 (预留)
        └── gRPC :50051
```

选择 backend:
```python
drone = Drone(drone_id=0, backend="pymavlink")  # ArduPilot (默认)
drone = Drone(drone_id=0, backend="mavsdk")     # PX4
```

## 数据流

1. **天车吊起钢卷** → CraneController 发布 `/crane/{id}/state = LIFTING`
2. **CraneMonitorNode** 检测到 LIFTING 状态 → 发布 `/feikong/crane_event`
3. **SchedulerNode** 收到事件 → 创建 ORBIT_CAPTURE 任务 → 分配给空闲无人机
4. **DroneControllerNode** 收到任务 → 通过 Drone (pymavlink) 控制无人机飞到目标 → 执行绕飞
5. **VisionNode** 在绕飞时捕获图像 → YOLO 检测钢卷区域 → PaddleOCR 读取钢卷号
6. **SchedulerNode** 收到识别结果 → 通过 YardMap 转换坐标 → 写入 CoilLedger
7. **WDS Client** 将结果同步到仓库调度系统

## 模块依赖

| 模块 | 依赖 | 说明 |
|------|------|------|
| `flight/drone.py` | pymavlink (默认) / MAVSDK (可选) | 无人机飞行控制 (Facade) |
| `flight/backend.py` | - | DroneBackend Protocol 定义 |
| `flight/backend_pymavlink.py` | pymavlink | ArduPilot backend (MAVLink) |
| `flight/backend_mavsdk.py` | mavsdk (可选) | PX4 backend (预留) |
| `flight/orbit.py` | `drone.py`, config | 绕飞轨迹计算 |
| `flight/safety.py` | config | 安全规则检查 |
| `vision/camera.py` | ROS 2 / OpenCV | 相机接口 |
| `vision/detector.py` | ultralytics | YOLO 目标检测 |
| `vision/ocr.py` | PaddleOCR | 钢卷号识别 |
| `scheduler/dispatcher.py` | flight, vision, safety | 任务分配 |
| `scheduler/battery.py` | config | 电量管理 |
| `crane/plc_interface.py` | ROS 2 | PLC 信号抽象 |
| `inventory/yard_map.py` | config | 坐标映射 |
| `inventory/coil_ledger.py` | - | 钢卷台账 |
| `inventory/wds_client.py` | aiohttp | WDS API |

## 硬件接口抽象

所有与硬件交互的模块均设计为 ABC 抽象类：

- `CameraBase` → `SimCamera` / `DeviceCamera`
- `PlcInterfaceBase` → `SimPlcInterface` / `ModbusPlcInterface`

仿真和真机各实现一套，上层代码零修改。
