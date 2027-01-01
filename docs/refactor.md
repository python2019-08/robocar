# RoboCar 添加全局规划方案

## 结论

**可行，而且现有架构很适合**：组件注册 + `robocar.json` 配置 + topic 解耦，全局规划可以做成一个独立 component 插进去，**MPPI 和控制层完全不用改**。

但有一个前提要先说清楚：这不是"加一个 A* 算法"那么简单。现在的"地图"里没有路网拓扑——每个 GeoJSON feature 只是一个带 `name/lat/lon/heading/speed` 的 **Point**，kirchberg 就是 779 个点、约 3.2 km 的单条闭环。`MapComponent` 做的是"沿唯一闭环找最近点 → 取前方一段 → 插值"，本质是**路线选择 + 局部参考线生成合在一起**。所以要做全局规划，需要补三块：

1. **目标/终点接口**（现在没有目的地概念）
2. **带拓扑的路网**（lane / edge + 连接关系，现在只有一条点序列）
3. **全局规划器 + 重规划策略**

## 现状依据

- `map_component.cc:249-359`：最近点匹配（`get_closest_waypoint` 全表扫描 + 环回）→ 前视窗口 → 线性插值，发布 `map/waypoints`。
- `planning_component.cc:183`：只订阅 `map/waypoints`，转成 4 元组喂 MPPI。
- `mppi.cl:229,331-335`：MPPI 按最近 waypoint 算横向偏差和目标速度。所以**全局规划的最终输出必须是一段从当前位置向前、有序、带速度、无跳变的参考线**，不能直接把整条 route 丢给 MPPI。

## 推荐架构

在 `MapComponent` 和 `PlanningComponent` 之间插一层：

```
GeoJSON + 拓扑文件
      │
      ▼
GlobalPlannerComponent (新增)          ← planning/goal
  A* / Dijkstra                        ← localization/position
      │
      ▼  planning/route (Path，复用 MapWaypoint)
MapComponent (小改)
  沿 route 截取前视窗口 + 插值
      │
      ▼  map/waypoints（接口不变）
PlanningComponent / MPPI（零改动）
```

这样职责是干净的：全局层只回答"走哪条 lane、到哪个目标"；局部层回答"接下来 10~20 m 的参考线长什么样"。**不推荐**把全局逻辑直接塞进 `MapComponent`，虽然少一个组件，但地图服务和路线选择混在一起，后面加行为层会很难拆。

## 接口设计

| Topic | 类型 | 说明 |
|---|---|---|
| `planning/goal` | `geometry_msgs/PoseStamped`（推荐）或新增 `Goal.msg` | 复用 RViz 的 2D Goal Pose 工具即可测试 |
| `planning/route` | `robocar_msgs/Path` | 复用 `MapWaypoint[]`，末端即目标，省一次消息定义 |
| `viz/planning/route` | `visualization_msgs/Marker` | RViz 里和 `map/waypoints` 对比 |

## 分阶段实施

### Phase 0：最小闭环（约 1~2 天）

- 新增 `GlobalPlannerComponent`，图先只有一条 lane（把现有 `_trace` 当一个 edge）。A* 在单闭环上退化成"选到达目标的最短绕行方向"，但**目标投影、到达判定、重规划接口**全部打通。
- `MapComponent` 增加订阅 `planning/route`：有 route 时沿 route 取窗口，没有时回退原 `_trace` 行为，保证兼容。
- 用 RViz 2D Goal Pose 或 `ros2 topic pub` 给目标，sim launch group 下验证。

这一阶段的价值是把接口和数据流跑通，而不是算法本身。

### Phase 1：多车道 / 交叉口（约 1~2 周，数据工作是主要成本）

- 给地图补拓扑。两种方式，推荐第二种：
  - 在现有 GeoJSON properties 的 lane 端点加 `lane_id` / `next` 字段；
  - 或新增 sidecar `*_network.json`，和现有 geojson 解耦：

    ```json
    {
      "lanes": [
        {"id": 1, "waypoints": [0, 120], "successors": [2, 3],
         "oneway": true, "speed_limit": 8.0},
        {"id": 2, "waypoints": [121, 300], "successors": [4], "speed_limit": 6.0}
      ]
    }
    ```

    `waypoints` 用 geojson 里的 `name` 索引区间。

- 建图：节点 = lane 端点或 lane；边权 = `length / speed_limit + 转向惩罚`；单行道有向。
- A*（启发式 = 欧氏距离 / 最大限速）即可，这个规模 Dijkstra 都够。规划频率 1 Hz，不需要跟 25~40 ms 的组件同频。

### Phase 2：行为层

- 重规划触发：目标变化、偏离 route 超过阈值、长时间无进展、前方长期阻塞；限频（如 1 Hz）+ 防抖。
- 可选：基于障碍的 lane change / 局部重路由、禁行区。
- 让行、超车这类行为决策建议单独一层，不要和全局路径规划耦合。

## 文件级改动清单

| 文件 | 改动 |
|---|---|
| `src/robocar/include/robocar/planning/global_planner_component.h` | 新增类，继承 `robocar::Component` |
| `src/robocar/src/planning/global_planner_component.cc` | 路网加载、A*、目标投影、重规划 |
| `src/robocar/src/main.cc:44` 附近 | `register_component<...>("global_planner_component")` |
| `src/robocar/CMakeLists.txt:61` 附近 | 源文件加入 `add_executable(robocar ...)` |
| `src/robocar/config/robocar.json` | 新增组件段：`groups`、`period: 1000`、路网路径、`goal_tolerance`、`replan_dist` |
| `src/robocar/src/map/map_component.{h,cc}` | 订阅 route；最近点只在 route 上搜并缓存索引；窗口按**弧长**取，不再用 `_x_overlap_offset` 启发式 |
| `src/robocar/include/robocar/core/messages.h` | 若新增 `Goal.msg` 才需要 |
| `src/robocar/src/hmi/hmi_component.cc`（可选） | 增加设目标按键（仿照 `M` 键的 `QInputDialog`） |

组件写法完全照现有模式：构造函数里 `params.get(...)` 并校验，`serve()` 在组件线程按 `period` 跑，共享数据用 `_mtx`。

## 实现时的坑

1. **坐标系**：`geodesy::Geodesy::set_pos_ref` 用的是地图文件第一个 feature 的经纬度（`map_component.cc:167`）。如果目标是 GPS 坐标，必须用同一参考点；最省事是用 RViz 在 map 帧里点目标，直接是 x/y。
2. **topic 唯一性**：不要让 `GlobalPlannerComponent` 和 `MapComponent` 同时发布 `map/waypoints`，否则 `PlanningComponent` 会收到两路。route 走 `planning/route`，`map/waypoints` 仍由 `MapComponent` 唯一发布。
3. **`MapComponent` 的环回逻辑**：`get_closest_waypoint` 每次全表扫描并环回，多 lane 后要改成"在 route 上从上次索引附近搜"，否则转弯处会跳到别的 lane。
4. **route 重采样**：交叉口拼接处容易出现重复点或间距突变，MPPI 的最近点/目标点代价会抖。拼接后按固定间距（如 0.5 m）重采样并做速度平滑。
5. **重规划防抖**：偏离阈值 + 冷却时间，避免目标附近或 GPS 抖动导致每帧重规划。
6. **不建议整体引入 Nav2**：它的 costmap / TF / behavior tree 会和现在这套自定义组件架构冲突，A* + lane 图大约两三百行就够。

## 工作量

- Phase 0：1~2 天
- Phase 1：1~2 周，其中路网数据编辑往往比代码更耗时
- Phase 2：取决于行为复杂度

如果只需要"在 RViz 点个目标、车沿现有闭环走到目标点"，Phase 0 就够；如果要做真正的多路线/交叉口，Phase 1 的拓扑数据是绕不开的。

## 下一步

从 Phase 0 开始实现：新增 `GlobalPlannerComponent`、goal 接口、`MapComponent` 消费 route，并保证没有 goal 时行为不变。目标输入方式待定：RViz 点选（`/goal_pose`）或 HMI 按键输入。
