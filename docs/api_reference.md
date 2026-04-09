# API Reference

## Flight Module

### `feikong.flight.drone.Drone`

| Method | Params | Description |
|--------|--------|-------------|
| `connect(address)` | `str` MAVSDK URI | 连接无人机 |
| `arm()` | - | 解锁电机 |
| `takeoff(altitude)` | `float` 米 | 起飞到指定高度 |
| `goto(n, e, d, yaw)` | NED 坐标 + 航向 | 飞到 NED 坐标 |
| `goto_local(x, y, z, yaw)` | ENU 坐标 + 航向 | 飞到 Gazebo 坐标 |
| `land()` | - | 降落 |
| `return_home()` | - | 返回起飞点 |
| `get_battery_percent()` | - | 返回电量百分比 |

### `feikong.flight.orbit`

| Function | Description |
|----------|-------------|
| `compute_orbit_waypoints(center, radius, num_points)` | 计算绕飞航点 |
| `execute_orbit(drone, center, on_waypoint_reached)` | 执行绕飞任务 |

### `feikong.flight.safety.SafetyMonitor`

| Method | Description |
|--------|-------------|
| `check_position(x, y, z)` | 检查位置是否安全 |
| `update_crane_state(id, pos, moving)` | 更新天车状态 |
| `check_low_battery(pct)` | 检查低电量 |

## Vision Module

### `feikong.vision.detector.CoilDetector`

| Method | Description |
|--------|-------------|
| `load()` | 加载 YOLO 模型 |
| `detect(frame)` | 检测所有目标 |
| `detect_coils(frame)` | 仅检测钢卷 |

### `feikong.vision.ocr.CoilOcr`

| Method | Description |
|--------|-------------|
| `load()` | 加载 PaddleOCR |
| `read(image)` | OCR 识别钢卷号 |

## Scheduler Module

### `feikong.scheduler.mission_queue.MissionQueue`

| Method | Description |
|--------|-------------|
| `enqueue_lifting_event(crane_id, position)` | 创建吊装任务 |
| `dequeue(timeout)` | 取出一个任务 |
| `mark_complete(id, result)` | 标记完成 |

### `feikong.scheduler.dispatcher.Dispatcher`

| Method | Description |
|--------|-------------|
| `register_drone(id, drone)` | 注册无人机 |
| `run()` | 启动调度循环 |
| `stop()` | 停止调度 |

### `feikong.scheduler.battery.BatteryManager`

| Method | Description |
|--------|-------------|
| `register_drone(id, pct)` | 注册无人机电量 |
| `update_flying(id, dt)` | 模拟飞行耗电 |
| `update_charging(id, dt)` | 模拟充电 |
| `needs_swap(id)` | 是否需要轮换 |
| `find_replacement(exclude)` | 找到可用替换机 |

## Crane Module

### `feikong.crane.crane_state.CraneStateMachine`

| Method | Description |
|--------|-------------|
| `transition_to(state)` | 状态转换 |
| `on_transition(callback)` | 注册回调 |
| `update_position(x, y, z)` | 更新位置 |

## Inventory Module

### `feikong.inventory.yard_map.YardMap`

| Method | Description |
|--------|-------------|
| `lookup(x, y, z)` | 坐标 → 垛位 |
| `get_all_yards()` | 所有垛位列表 |

### `feikong.inventory.coil_ledger.CoilLedger`

| Method | Description |
|--------|-------------|
| `record(coil_id, yard, ...)` | 记录识别事件 |
| `get_history(coil_id)` | 查询历史 |
| `get_inventory()` | 当前库存 |

### `feikong.inventory.wds_client.WdsClient`

| Method | Description |
|--------|-------------|
| `get_vehicles()` | 获取车辆列表 |
| `get_loading_points()` | 获取装载点 |
| `report_coil_identification(...)` | 上报识别结果 |

## ROS 2 Topics

| Topic | Type | Publisher | Subscriber |
|-------|------|-----------|------------|
| `/crane/{id}/state` | String | GazeboPlugin | CraneMonitor |
| `/crane/{id}/command` | String | CraneMonitor | GazeboPlugin |
| `/crane/{id}/attach_cmd` | String | Scheduler | GazeboPlugin |
| `/feikong/crane_event` | String (JSON) | CraneMonitor | Scheduler |
| `/feikong/drone/{id}/mission` | String (JSON) | Scheduler | DroneController |
| `/feikong/drone/{id}/status` | String (JSON) | DroneController | Scheduler |
| `/feikong/vision/capture_req` | String (JSON) | DroneController | Vision |
| `/feikong/vision/result` | String (JSON) | Vision | Scheduler |
| `/feikong/ledger_entry` | String (JSON) | Scheduler | - |
