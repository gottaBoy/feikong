# Feikong — 无人机钢卷号识别仿真系统

基于 ArduPilot SITL (headless) 的仿真验证平台，模拟无人机跟拍天车吊装并 OCR 识别钢卷号。

## 快速上手

### 1. 本机单元测试（无需 Docker）

```bash
pip install pytest pytest-asyncio pyyaml aiohttp numpy
export PYTHONPATH=$(pwd)/src:$PYTHONPATH
pytest tests/ -v
```

### 2. Docker 仿真环境

提供两种模式，按需选择:

```bash
# ── macOS / 无 GPU Linux (默认 headless) ──
cd docker && docker-compose build         # 首次 ~30 分钟
docker-compose up -d
docker exec -it feikong-sim bash
bash scripts/run_single_test.sh           # 单机飞行 (起飞→航点→降落)

# ── Linux + NVIDIA GPU (Gazebo 视觉仿真) ──
cd docker && docker-compose --profile gpu build
docker-compose --profile gpu up -d
docker exec -it feikong-gazebo bash
bash scripts/run_full_sim.sh 6 3          # 6机+3天车+相机+OCR
```

```bash
# 重跑前清理:
pkill -f arducopter; pkill -f sim_vehicle; sleep 2
bash scripts/run_single_test.sh
```

> 完整测试验证步骤见 [docs/simulation_guide.md](docs/simulation_guide.md)
> **踩坑必读**: simulation_guide.md 末尾的「ArduPilot SITL 踩坑指南」

## 项目结构

```
feikong/
├── docker/           # Docker 环境 (headless + Gazebo GPU 双模式)
├── simulation/       # Gazebo 场景、模型、插件 (GPU 模式)
├── ardupilot_cfg/    # ArduPilot SITL 配置 + 参数文件
├── src/feikong/      # Python 核心代码 (飞行/视觉/调度/天车/库存)
├── src/nodes/        # ROS 2 节点
├── scripts/          # 工具脚本 + 诊断脚本
├── tests/            # 单元测试 (28 个用例)
├── data/             # 数据集 & 模型权重
└── docs/             # 文档
```

## 模块

| 模块 | 说明 |
|------|------|
| `flight/` | 飞行控制 — pymavlink 默认 backend (ArduPilot)，可选 MAVSDK (PX4) |
| `vision/` | YOLOv8 目标检测 + PaddleOCR 钢卷号识别 |
| `scheduler/` | 多机调度 (任务分配/电量轮换) |
| `crane/` | 天车信号 (PLC 接口抽象/状态机) |
| `inventory/` | 库存管理 (垛位地图/钢卷台账/WDS 对接) |

## 文档

| 文档 | 说明 |
|------|------|
| [feikong.md](feikong.md) | 完整方案分析 (固定相机 vs 无人机、成本估算、选型) |
| [docs/implementation_plan.md](docs/implementation_plan.md) | 4 阶段实现计划 + 数据流 |
| [docs/simulation_guide.md](docs/simulation_guide.md) | 仿真环境搭建 + 3 级测试验证指南 |
| [docs/architecture.md](docs/architecture.md) | 系统架构 + 模块依赖 |
| [docs/api_reference.md](docs/api_reference.md) | API 文档 + ROS Topic 列表 |

## 技术栈

- ROS 2 Humble (ros-base, headless)
- ArduPilot SITL (Copter, 内置物理引擎)
- pymavlink (默认飞控 backend)
- MAVSDK-Python (可选, PX4 backend)
- YOLOv8 (ultralytics)
- PaddleOCR
- Docker (支持 macOS ARM64 / Linux)
