# RoboCar 规划能力概览

## 结论

本项目**有自己实现的规划算法**，但不是完整的规划栈——缺的主要是"全局规划/行为决策"，所以从整体看容易显得像"对第三方库的集成"。

更准确的描述是：这是一个轻量的自研自动驾驶软件栈，规划部分只有局部规划器（MPPI）+ 简单状态机，全局规划用录制轨迹替代；整体架构高度依赖对第三方感知/驱动库的集成。

## 有的规划算法（自研，不是调用现成库）

### MPPI 局部规划器

采样型优化规划器的完整实现：

- `src/robocar/src/planning/mppi/mppi.cc` — OpenCL host 端：管理状态/输入/噪声/代价缓冲，执行求最小代价、指数加权（`exp(-(cost-min_cost)/lambda)`）、控制序列更新、Savitzky-Golay 五点平滑、输入序列前移做 warm start。
- `src/robocar/src/planning/mppi/mppi.cl` — GPU kernel：采样 `K = local_size * multiplier` 条轨迹，按运动学自行车模型推演，代价项包括 `c_min_dist`（障碍距离）、`c_target`（目标点）、`c_diff_yaw`、`c_diff_v`、`c_safe_dist`（RSS 安全距离）。
- `src/robocar/src/planning/planning_component.cc` — 障碍物转多圆覆盖、方向线碰撞检测、轨迹碰撞检测、障碍物相对速度滑动平均，以及 `STANDBY / DRIVE / KEEP_DIST` 状态机、红绿灯地图匹配 + 时序 FSM（`planning_component.cc:537`）。

这不是"集成"，是实打实的算法实现（GPU 并行采样 + 代价函数 + 最优控制）。

## 缺的规划部分

- **没有全局路径规划**：没有 A*、Dijkstra、lattice、RRT，也没有行为规划/变道/超车决策。路线来自预先录制的地图轨迹 `src/robocar/maps/*.geojson`。
- `map_component.cc` 只做"最近轨迹点匹配 → 取前方一段 → 按间距线性插值加密"（`map_component.cc:249-359`），本质是**沿录制好的轨迹取参考线**，不是规划出来的路径。
- 没有车道级地图/拓扑图，无法动态重路由。

## 第三方算法集成在哪

主要在感知和驱动层：

- `src/libs/linefit_ground_segmentation` — 地面分割
- `src/libs/ouster` — 激光雷达驱动
- `src/robocar_tfl_detector` — Ultralytics YOLO 红绿灯检测
- `src/libs/oscc` — 线控执行

控制层是 PID（速度）+ 转向控制律，也是自研的简单实现，不算"集成"。

## 规划数据流

```
录制地图 GeoJSON (src/robocar/maps/)
        │  load_waypoints()
        ▼
MapComponent ──"最近点匹配 + 前视抽取 + 线性插值"──► map/waypoints
                                                        │
Localization (localization/position) ───────────────┐   │
Lidar perception (objects3d) ───────────────────────┤   │
Traffic light detector (objects2d) ─────────────────┤   ▼
                                                    └► PlanningComponent
                                                         │ 障碍物转圆 + 碰撞检测 + 状态机
                                                         ▼
                                                    MPPI (OpenCL)
                                                         │
                                                         ▼
                                                    planning/trajectory
                                                         │
                                                         ▼
                                                 ControlComponent (PID + 转向控制)
                                                         │
                                                         ▼
                                                      车辆执行
```
