# 独立语义导航（仿真规则基线）

2026-10-09 更新：P0/P1 已新增风险 costmap 插件、对齐质量/跳变保护、静态物体停靠目标、候选路径评分及停止确认。
任务代理动作增加 `go_object`（schema 的 `region_id` 字段继续保存目标ID），仿真默认需要 motion_guard 与唯一租约。
最新运行命令、验证结果和适用边界见 [P0/P1 文档](../../docs/P0_P1_VALIDATION.md)。下文早期验证记录保留用于追溯。


不导入或启动 rm_plan/rm_plan_2。支持单条“去工作区 / 前往中央通道”等静态区域任务，以及显式 target_kind=entity 的静态物体周边任务，
通过 rm_semantic_memory 检索，而不是从固定坐标表直接生成目标。

链路：唯一名称匹配 → 新鲜且已对齐的目标证据 → 实时全局 costmap → 区域内或物体周边候选点
→ Nav2 ComputePathToPose → 再次校验证据 → 预览 READY 或 NavigateToPose → 到达检查。

多步骤 DeepSeek 规划由独立上层 [rm_task_agent](../rm_task_agent/README.md) 负责；本节点仍一次执行一个子任务。
任务接口新增可选 `expected_session_id`、`expected_region_signature`，用于拒绝上层确认后发生的证据变化。
`fixed_goal: {x,y,yaw}` 供上层返回程序采集的起点，仍强制区域内部 0.70 m 加标定平移余量、costmap 包络与路径检查；
固定目标的规划终点偏差最多 0.10 m，不能绕过几何可达性。该字段不开放给模型输出 schema。

## 启动

先按根目录 README 启动新扫描地图的仿真导航，保持静止等待语义标定完成，再分别运行：

```bash
cd . 
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90
ros2 launch rm_semantic_memory memory.launch.py
```

另一个同样 source 且设置 `ROS_DOMAIN_ID=90` 的终端：

```bash
ros2 launch rm_semantic_navigation navigation.launch.py
```

先监听状态（另一个终端）：

```bash
ros2 topic echo /semantic_navigation/status
```

预览，不移动：

```bash
ros2 topic pub --once /semantic_navigation/task std_msgs/msg/String \
  '{data: "{\"task_id\":\"preview-1\",\"map_id\":\"custom_room_v1\",\"instruction\":\"去工作区\",\"execute\":false}"}'
```

收到 READY 后，可查看 `/semantic_navigation/preview_path`（nav_msgs/Path，map 坐标），
再使用新的 task_id 显式执行；执行任务会重新检索和规划，不复用旧预览：

```bash
ros2 topic pub --once /semantic_navigation/task std_msgs/msg/String \
  '{data: "{\"task_id\":\"go-1\",\"map_id\":\"custom_room_v1\",\"instruction\":\"去工作区\",\"execute\":true}"}'
```

取消该任务（仅取消本节点持有的 action，不取消其他客户端）：

```bash
ros2 topic pub --once /semantic_navigation/cancel std_msgs/msg/String \
  '{data: "{\"task_id\":\"go-1\"}"}'
```

## 状态与边界

- 正常：QUERYING → PLANNING → VALIDATING → READY（预览）或 NAVIGATING → SUCCEEDED。
- 失败：REJECTED（未接纳）、FAILED；取消中 CANCELING，确认终止后 CANCELED。
- BLOCKED 表示 action 终止未确认，仍锁定任务，**不表示机器人已停止**。检查 Nav2，必要时手动停止仿真。
- 一次只接受一个任务，最近 1024 个已接纳 task_id 在进程内去重；重启后不持久去重。
- 默认 task_timeout_s=180 秒（墙钟），检索 3 秒、action 接收/规划 10 秒超时。
- 证据最多 2 秒有效；执行期间持续重查；会话、目标几何、风险或对齐改变将请求取消。
- 检查 map→base_link TF、全量 `/global_costmap/costmap` 的新鲜度。使用当前配置的 GridBased 规划器。
- 区域候选距边界至少 0.70 m 加标定平移余量；包络圆半径 0.45 m。unknown/100 在完整包络内拒绝，Nav2 已膨胀的99在中心拒绝，避免重复计算膨胀。
- 区域0.30 m采样，物体使用三圈候选；最多12个点覆盖不同位置，比较路径长度与代价。失败不代表整个区域不可达，不承诺全局最短路径。
- Nav2 成功后检查区域内0.45 m加标定余量或物体安全停靠范围，距目标不超过0.4 m；还须收到新的guard停稳确认。
- map_id 是配置约定，不能自动证明当前 map_server 地图内容正确；换图必须同步版本和语义配置。
- 目标区仍要求risk<0.65；沿途风险已通过costmap插件生效。直接执行器不解析“避开人群”等复杂条件或多步骤；物体目标须显式声明target_kind=entity，多步使用rm_task_agent。
- 这是规则执行器，不是LLM。默认观测地图保留unknown；标定样本离散度不等于独立配准误差，尚未获得真实held-out精度。
- 请勿同时从 RViz/其他 action 客户端下发目标，也勿同时遥控。节点不是全局运动仲裁器。
- 进程崩溃/SIGKILL/ROS 断联时不能保证 Nav2 停止；测试中优先使用取消接口并等待终态，再关闭节点。

## 构建与测试

```bash
cd . 
source /opt/ros/humble/setup.bash
colcon build --packages-select rm_semantic_navigation --symlink-install
source install/setup.bash
PYTHONPATH=$PWD/src/rm_semantic_navigation /usr/bin/python3 -m unittest discover \
  -s src/rm_semantic_navigation/test -p 'test_*.py' -v
```

隔离接口测试（假传感器/Nav2、真实记忆与任务节点，临时内存数据库）：

```bash
ROS_DOMAIN_ID=79 /usr/bin/python3 src/rm_semantic_navigation/test/ros_fixture.py
```

已启动仿真导航、记忆与任务节点后，可以运行下列烟雾测试；默认只预览，添加
`--execute` **会移动仿真机器人**。请确保 ROS_DOMAIN_ID 与运行节点相同：

```bash
/usr/bin/python3 src/rm_semantic_navigation/test/gazebo_smoke.py
# 明确执行：
/usr/bin/python3 src/rm_semantic_navigation/test/gazebo_smoke.py --execute
```

### 2026-09-29 验证记录

- 构建成功；目标落地 8 项单测通过。
- 隔离 ROS 接口：预览不移动、执行到达、重复/复杂任务拒绝、忙碌拒绝、取消、证据过期、
  风险变化、12 候选规划失败、规划请求被拒、会话重置、墙钟超时。
- 实际 Gazebo（独立 ROS_DOMAIN_ID=80）：工作区目标 map=(3.624, 0.877)，预览路径 177 点；
  显式执行在仿真时间 1500.738→1511.638 秒完成，Nav2 与语义到达检查均成功。
- 实际 Gazebo 工作区另一条短目标取消：NAVIGATING→CANCELING→CANCELED，终止确认成功。
- 返回中央通道尝试：当时 costmap 没有通过当前边界/包络检查的候选点，任务在规划前失败，未下发导航。
  **不声称全部静态区域已可达**，也不为通过测试而放宽间隙。
- 上述为单次仿真与受控接口测试，不是长期稳定性、急停可靠性或实机安全验证。
