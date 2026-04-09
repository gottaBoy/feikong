# Feikong 仿真项目 — ArduPilot SITL + Gazebo 分阶段落地

## 项目目录结构

```
feikong/
├── README.md                          # 项目总览、快速上手
├── feikong.md                         # 已有的方案分析文档
├── docker/
│   ├── Dockerfile                     # Ubuntu 22.04 + ROS2 + Gazebo + ArduPilot SITL 一体镜像
│   └── docker-compose.yml             # 一键启动仿真环境 (含 Gazebo GUI 转发)
│
├── simulation/                        # ── Gazebo 仿真场景 ──
│   ├── worlds/
│   │   └── steel_warehouse.world      # 库房主场景 (50m x 30m x 12m)
│   ├── models/
│   │   ├── steel_coil/                # 钢卷模型 (圆柱体)
│   │   │   ├── model.sdf
│   │   │   ├── model.config
│   │   │   └── meshes/
│   │   │       └── coil.dae           # 3D 网格
│   │   ├── coil_textures/             # 钢卷号侧面贴图 (SG2401xx 系列)
│   │   │   ├── SG240101.png
│   │   │   ├── SG240102.png
│   │   │   └── generate_textures.py   # 批量生成带钢卷号的圆柱面贴图
│   │   ├── crane/                     # 天车模型 (桥架+吊具+钢丝绳)
│   │   │   ├── model.sdf
│   │   │   └── model.config
│   │   ├── warehouse/                 # 库房建筑 (墙壁+天车轨道+照明)
│   │   │   ├── model.sdf
│   │   │   └── model.config
│   │   └── stacking_yard/             # 垛位模型 (三层叠放支架)
│   │       ├── model.sdf
│   │       └── model.config
│   ├── plugins/
│   │   ├── crane_controller/          # Gazebo 插件: 天车运动控制
│   │   │   ├── CMakeLists.txt
│   │   │   └── crane_controller.cc    # 大车平移 + 小车横移 + 起升/下降
│   │   └── coil_attach/               # Gazebo 插件: 钢卷吸附/释放
│   │       ├── CMakeLists.txt
│   │       └── coil_attach.cc         # 模拟吊具夹持
│   ├── launch/
│   │   ├── warehouse_sim.launch.py    # 启动完整仿真场景
│   │   ├── single_drone.launch.py     # 单机测试
│   │   └── multi_drone.launch.py      # 6 机仿真
│   └── config/
│       ├── warehouse_layout.yaml      # 库房布局参数 (垛位坐标、过道宽度)
│       └── drone_params.yaml          # 无人机参数 (尺寸、相机参数、安全距离)
│
├── ardupilot_cfg/                     # ── ArduPilot SITL 配置 ──
│   ├── default_params/
│   │   └── copter.parm               # 四旋翼仿真参数 (模拟涵道机特性)
│   ├── gazebo-iris.parm              # Gazebo 对接参数
│   └── start_sitl.sh                 # 一键启动 N 个 SITL 实例 (支持多机)
│
├── src/                               # ── Python 核心代码 ──
│   ├── feikong/                       # 主包
│   │   ├── __init__.py
│   │   │
│   │   ├── flight/                    # 飞行控制模块
│   │   │   ├── __init__.py
│   │   │   ├── drone.py               # 单机控制 (MAVSDK 封装: 起飞/航点/绕飞/降落)
│   │   │   ├── orbit.py               # 绕飞策略 (绕悬空钢卷拍摄轨迹)
│   │   │   └── safety.py              # 安全规则 (禁飞区/天车避让/限高)
│   │   │
│   │   ├── vision/                    # 视觉识别模块
│   │   │   ├── __init__.py
│   │   │   ├── detector.py            # YOLOv8 目标检测 (钢卷/吊具/天车)
│   │   │   ├── ocr.py                 # PaddleOCR 钢卷号识别
│   │   │   ├── tracker.py             # 目标追踪 (ByteTrack, 跟踪天车吊具)
│   │   │   └── camera.py              # 相机接口 (仿真ROS话题 / 真机相机, 统一抽象)
│   │   │
│   │   ├── scheduler/                 # 多机调度模块
│   │   │   ├── __init__.py
│   │   │   ├── dispatcher.py          # 任务分配 (天车→无人机 1:1 绑定)
│   │   │   ├── battery.py             # 电量管理 + 轮换策略 (3飞3充)
│   │   │   └── mission_queue.py       # 吊装任务队列 (PLC信号 → 跟拍任务)
│   │   │
│   │   ├── crane/                     # 天车信号模块
│   │   │   ├── __init__.py
│   │   │   ├── plc_interface.py       # PLC 信号抽象 (仿真: ROS topic / 真机: Modbus)
│   │   │   └── crane_state.py         # 天车状态机 (空闲/定位/起升/平移/下放)
│   │   │
│   │   ├── inventory/                 # 库存管理模块
│   │   │   ├── __init__.py
│   │   │   ├── yard_map.py            # 垛位地图 (坐标→垛位编号映射)
│   │   │   ├── coil_ledger.py         # 钢卷台账 (识别记录、位置历史)
│   │   │   └── wds_client.py          # WDS API 对接 (复用现有接口)
│   │   │
│   │   └── config.py                  # 全局配置 (读取 YAML)
│   │
│   └── nodes/                         # ROS 2 节点 (仿真和真机共用)
│       ├── drone_controller_node.py   # 无人机控制节点
│       ├── vision_node.py             # 视觉识别节点
│       ├── scheduler_node.py          # 调度节点
│       └── crane_monitor_node.py      # 天车监听节点
│
├── scripts/                           # ── 工具脚本 ──
│   ├── setup_env.sh                   # 一键安装所有依赖 (ROS2/Gazebo/ArduPilot/Python包)
│   ├── generate_coil_textures.py      # 批量生成仿真钢卷号贴图
│   ├── run_single_test.sh             # 单次吊装仿真测试
│   ├── run_full_sim.sh                # 完整 6 机仿真
│   └── benchmark_ocr.py               # OCR 基准测试 (不同距离/角度/光照)
│
├── tests/                             # ── 测试 ──
│   ├── test_drone_flight.py           # 飞行控制单元测试
│   ├── test_ocr_accuracy.py           # OCR 识别率测试
│   ├── test_orbit_trajectory.py       # 绕飞轨迹碰撞检测
│   ├── test_scheduler.py              # 6 机调度逻辑测试
│   └── test_e2e_workflow.py           # 端到端: 天车吊起→识别→记录
│
├── data/                              # ── 数据 & 模型 ──
│   ├── yolo/
│   │   ├── dataset/                   # 标注数据集 (仿真截图)
│   │   │   ├── images/
│   │   │   └── labels/
│   │   ├── train.py                   # YOLO 训练脚本
│   │   └── best.pt                    # 训练好的模型 (gitignore)
│   └── ocr_samples/                   # OCR 测试样本
│       ├── distance_2m/
│       ├── distance_3m/
│       └── angle_45deg/
│
├── docs/                              # ── 文档 ──
│   ├── architecture.md                # 系统架构设计
│   ├── simulation_guide.md            # 仿真环境搭建指南
│   ├── api_reference.md               # 模块 API 文档
│   ├── implementation_plan.md         # 本文件：实现计划
│   └── benchmark_report.md            # 仿真验证报告模板
│
├── requirements.txt                   # Python 依赖
├── pyproject.toml                     # 项目元数据
└── .gitignore
```

## 分阶段实现计划

### Phase 1: 环境搭建 + 单机飞行 (Week 1)

**目标**: Gazebo 中看到库房场景，一架无人机能起飞、飞到指定点、降落

- 创建 `docker/Dockerfile` — 基于 `ubuntu:22.04`，安装 ROS 2 Humble + Gazebo Classic 11 + ArduPilot SITL + MAVSDK-Python，确保 `docker-compose up` 一键可用
- 搭建 `simulation/worlds/steel_warehouse.world` — 50m x 30m x 12m 库房，含天车轨道、照明光源、地面纹理
- 创建钢卷模型 `simulation/models/steel_coil/` — 标准圆柱体 (直径 1.2m, 高度 0.8m)，侧面 UV 映射钢卷号贴图
- 编写 `scripts/generate_coil_textures.py` — 用 Pillow 批量生成 "SG2401xx" 格式的圆柱面贴图 (模拟钢印/喷码)
- 搭建垛位场景 — 在 world 文件中按 `simulation/config/warehouse_layout.yaml` 定义排列垛位 (2排 x 6垛 x 三层叠放)
- 实现 `src/feikong/flight/drone.py` — MAVSDK 封装类: `connect()`, `arm()`, `takeoff()`, `goto(x, y, z)`, `land()`
- 编写 `ardupilot_cfg/start_sitl.sh` — 启动单实例 SITL 并连接 Gazebo
- 验证: 无人机在库房场景中起飞 → 飞到指定垛位上方 → 悬停 → 降落

### Phase 2: 视觉识别 + 天车模拟 (Week 2)

**目标**: 无人机能拍到钢卷侧面并 OCR 识别出钢卷号，天车能模拟吊装动作

- 实现 `src/feikong/vision/camera.py` — 订阅 Gazebo 仿真相机 ROS topic (`/drone/camera/image_raw`)，统一图像获取接口
- 实现 `src/feikong/vision/detector.py` — YOLOv8 检测钢卷区域 (先用仿真截图标注 ~200 张训练)
- 实现 `src/feikong/vision/ocr.py` — PaddleOCR 封装，输入裁剪后的钢卷侧面图 → 输出钢卷号字符串 + 置信度
- 编写 `scripts/benchmark_ocr.py` — 自动从不同距离 (1m/2m/3m) 和角度 (0/30/45/60 度) 截图并测 OCR 准确率
- 创建天车模型 `simulation/models/crane/` — 桥架 + 小车 + 吊具 + 钢丝绳，可沿 X 轴平移 (大车) + Y 轴横移 (小车) + Z 轴升降
- 实现 `simulation/plugins/crane_controller/` — Gazebo 插件，接收 ROS topic 指令控制天车运动
- 实现 `simulation/plugins/coil_attach/` — 模拟吊具夹持: 吊具接触钢卷时锁定为一体，释放时解除
- 实现 `src/feikong/crane/crane_state.py` — 天车状态机: IDLE -> POSITIONING -> LIFTING -> MOVING -> LOWERING -> IDLE
- 实现 `src/feikong/crane/plc_interface.py` — 仿真版: 发布/订阅 ROS topic `/crane/{id}/state`；预留 Modbus 真机接口
- 验证: 天车模拟吊起一个钢卷 → 无人机手动飞到侧面 → 截图 → OCR 输出正确钢卷号

### Phase 3: 自动跟拍 + 绕飞 (Week 3 前半)

**目标**: 天车吊起 → 无人机自动飞过去 → 绕飞拍摄 → OCR 识别 → 自动返回

- 实现 `src/feikong/flight/orbit.py` — 绕飞策略: 计算围绕悬空钢卷中心点的 3~4 个航点 (半径 2.5m, 高度 = 钢卷悬空高度), 逐点飞行 + 每点拍照
- 实现 `src/feikong/flight/safety.py` — 安全规则: 禁飞区 (钢丝绳 ±2m 圆柱体), 天车移动时退避 (>5m), 限高 (< 桥架下沿 -2m)
- 实现 `src/feikong/scheduler/mission_queue.py` — 监听天车 PLC "LIFTING" 事件 → 生成跟拍任务 → 推入队列
- 实现 `src/feikong/scheduler/dispatcher.py` — 从队列取任务 → 分配给空闲无人机 → 执行: 飞到 → 绕飞拍照 → OCR → 返回待命点
- 实现 `src/feikong/inventory/yard_map.py` — 垛位坐标映射 (Gazebo 世界坐标 → 垛位编号, 如 "A排-03垛-2层")
- 实现 `src/feikong/inventory/coil_ledger.py` — 记录每次识别: `{coil_id, from_yard, to_yard, timestamp, confidence}`
- 串联完整流程: `crane_monitor_node` → `scheduler_node` → `drone_controller_node` → `vision_node` → `coil_ledger`
- 验证: 不需要人工干预，天车执行一次完整吊装，系统自动完成识别和记录

### Phase 4: 多机调度 + 验证报告 (Week 3 后半)

**目标**: 3 台天车同时作业，6 架无人机轮换跟拍，跑出验证数据

- 修改 `ardupilot_cfg/start_sitl.sh` 支持启动 6 个 SITL 实例 (端口 14540~14545)
- 实现 `src/feikong/scheduler/battery.py` — 电量模拟 (每次飞行消耗 X%，充电速率 Y%/min)，低电量触发轮换: 召回当前机 + 派出充满机
- 扩展 `dispatcher.py` — 3 台天车各绑定 1 架活跃无人机 + 3 架备用，电量低时自动切换
- 在 `steel_warehouse.world` 中放置 3 台天车 (3 个跨位)，同时执行不同的吊装任务序列
- 实现 `src/feikong/inventory/wds_client.py` — 对接现有 WDS API (`/api/metrics/vehicles`, `/loading-points/by-type`)，将识别结果同步到 WDS
- 编写 `tests/test_e2e_workflow.py` — 自动化端到端测试: 启动仿真 → 运行 N 次吊装 → 收集 OCR 准确率/响应时间/遗漏率
- 编写 `scripts/run_full_sim.sh` — 一键启动完整 6 机仿真 (Gazebo + 6 SITL + 所有 ROS 节点)
- 输出 `docs/benchmark_report.md` — 包含所有验证指标数据

## 关键技术决策

- **ROS 2 Humble** 作为通信框架 — 仿真和真机代码统一，topic/service 接口不变
- **Gazebo Classic 11** (非 Ignition/Garden) — ArduPilot SITL 对接最成熟
- **MAVSDK-Python** 而非 DroneKit — MAVSDK 是 PX4/ArduPilot 官方推荐的新一代 SDK
- **Docker 封装环境** — 避免 Ubuntu/ROS/Gazebo 版本冲突，Mac 用户通过 Docker + X11 转发使用
- **Python 为主** — 快速验证，不追求性能；真机阶段性能敏感模块再用 C++ 重写
- **所有硬件接口抽象** — `camera.py` / `plc_interface.py` 设计为 ABC 抽象类，仿真和真机各实现一套，上层代码零修改

## 数据流

```mermaid
sequenceDiagram
    participant Crane as CranePlugin
    participant CraneMon as CraneMonitorNode
    participant Sched as SchedulerNode
    participant Drone as DroneControllerNode
    participant Vision as VisionNode
    participant Ledger as CoilLedger

    Crane->>CraneMon: ROS topic /crane/1/state = LIFTING
    CraneMon->>Sched: crane_event(crane_id=1, state=LIFTING, position)
    Sched->>Sched: find available drone
    Sched->>Drone: mission(drone_id=4, target=position, type=ORBIT_CAPTURE)
    Drone->>Drone: fly to target, orbit 3 waypoints
    Drone->>Vision: capture_request(image_raw)
    Vision->>Vision: YOLO detect coil region
    Vision->>Vision: PaddleOCR read "SG240125"
    Vision->>Ledger: record(coil_id="SG240125", yard="A03-L2", confidence=0.95)
    Vision->>Sched: mission_complete(drone_id=4, success=true)
    Sched->>Drone: return_to_standby(drone_id=4)
```
