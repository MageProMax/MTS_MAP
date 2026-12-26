# 时空语义记忆与检索

默认接收 `/semantic_sim/ground_truth` 的完整对齐快照，持久化到 SQLite。
可通过 `scene_topic:=/semantic_scene/current` 切换为人工静态区域 + 视觉实体；不要同时运行两份不同输入的记忆节点。
每次节点启动、仿真时间回退均创建新 session，旧数据不会混入当前仿真。
这是 RAG 的证据检索端：名称/别名关键词匹配加空间、时间和风险过滤，尚无 embedding、LLM 回答或导航决策。

## 启动

```bash
source /opt/ros/humble/setup.bash
source . /install/setup.bash
export ROS_DOMAIN_ID=90
ros2 launch rm_semantic_memory memory.launch.py
```

默认数据库 `~/.ros/rm_semantic_memory/semantic.sqlite3`，可用 `db_path:=...` 指定。
视觉模式建议单独数据库，启动步骤见 [视觉说明](../rm_visual_perception/README.md)。
启动仿真时需 `enable_semantic_ground_truth:=true`，等待 `Semantic alignment ready`。

## 查询

先在一个终端订阅结果（结果为非持久化话题，需先订阅）：

```bash
ros2 topic echo /semantic_memory/result
```

另一个已加载工作区的终端发送 JSON 查询：

```bash
ros2 topic pub --once /semantic_memory/query std_msgs/msg/String \
  "{data: '{\"request_id\":\"workspace-1\",\"map_id\":\"custom_room_v1\",\"text\":\"工作区\",\"limit\":3}'}"
```

请求字段：`request_id` 用于关联异步响应，`map_id` 必填。
`text` 匹配 id/label/aliases/model_name/traversability 中的关键词；不解析任意自然语言指令。
`kind` 为 `all`/`region`/`entity`，`risk_min`/`risk_max` 范围 0–1。
`near: {x: 1.0, y: 2.0, radius_m: 3.0}` 使用 map 米制坐标，按到区域边界或物体圆形范围的最短距离过滤。
`at_time` 为 ROS 仿真时间秒；查询旧 session 时必须同时传 `session_id` 与 `at_time`。
可从 `/semantic_memory/status` 获得当前 session、时间和最近快照时间。
历史 session 可从 SQLite 的 `sessions` 表读取。

默认只取查询时间之前最近的一张完整快照。删除或不可见的物体不会从更早记录中复活。
快照最大有效年龄默认 2 秒，动态区域还受 `ttl_s` 限制；过期返回 `stale` 或 `no_match`。
仿真暂停时 ROS 时间与 TTL 一起暂停；缺少消息而仿真继续运行时数据会过期。
结果包含 `evidence_id`、观测时间、有效期、来源、对齐质量和结构化事实。
默认模式的来源是仿真真值，虚拟人群不代表实体碰撞障碍，不应当作视觉检测结论。
视觉模式保留每条记录的 `source` 和 `observed_at`；过期按原观测时间而非合并快照时间计算。
视觉模式的人工区域不冒充视觉发现，物体真值与虚拟人群被剔除。
数据库保留完整历史，不自动清理；长期运行时需按实验管理数据库文件。

## 自然语言问答（本地规则基线）

同一个节点新增 `/semantic_memory/ask` 输入与 `/semantic_memory/answer` 输出，均为 JSON String。
后端标识为 `deterministic_template`，没有调用 LLM。它是检索与证据引用的可验证基线。
先监听回答，再发问：

```bash
ros2 topic echo /semantic_memory/answer
```

```bash
ros2 topic pub --once /semantic_memory/ask std_msgs/msg/String \
  "{data: '{\"request_id\":\"qa1\",\"map_id\":\"custom_room_v1\",\"question\":\"工作区在哪里？\"}'}"
```

支持示例：“工作区在哪里？”、“附近有哪些高风险区域？”、“附近2米内有哪些物体？”、“5秒前有哪些高风险区域？”。
高风险阈值 0.7，低风险阈值 0.3；附近默认半径 3 米，实际采用值在 `assumptions` 中返回。
当前附近查询优先用请求中的 `observer_position: {x,y}`，否则使用不超过 1 秒的 `map->base_link` TF。
历史附近查询必须显式提供历史参考位置，不拿当前位置代替。
可显式传 `at_time` 和 `session_id` 查询历史。区域位置回答为包围框，真实多边形保存在 `evidence` 中。
回答中的 `[1]` 等编号通过 `citations` 对应原始 `evidence_id`；`parsed_query` 给出实际检索条件。
未识别名称、模糊时间、不支持的排除/原因/最优目标问题返回 `needs_clarification`。
不发送 Nav2 目标。虚拟人群会标明来源，不当作真实检测；过期或缺失数据不会生成位置结论。
