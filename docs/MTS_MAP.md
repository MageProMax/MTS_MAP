MTS 地图：实现、使用与验证（更新于 2026-10-26）

失火厂房 `map_fire` 的在线感知、MTS 客户端导航和验证命令见
[MTS_ONLINE_FACTORY.md](MTS_ONLINE_FACTORY.md)。下文主要记录原 custom_room 场景。

当前已建立可运行的度量—拓扑—语义地图模块 `rm_mts_map`，并接入已有记忆、风险与语义导航。新入口不读取 Gazebo 物体真值，不调用模型或自动发送运动任务。

当前地图产物：[地图图像](../artifacts/mts_map_20261022/mts_map.png)、[矢量图](../artifacts/mts_map_20261022/mts_map.svg)、[完整地图包](../artifacts/mts_map_20261022/bundle/manifest.json)。本轮实测记录：[真实 Nav2 路径预览与失效测试](../artifacts/mts_map_20261022/ros_final/result.json)。

**实现内容**

| 层 | 数据与能力 | 当前默认地图结果 |
|---|---|---|
| M：度量 | Nav2 trinary 栅格、PCD 哈希绑定、地图原点/分辨率/旋转、机器人圆形包络与已知自由空间净空 | 401×248，0.05 m，13334 个未知格 |
| T：拓扑 | 自动栅格通行图压缩；边保存真实四连通路径；组件、净空、区域锚点与入口；入口封闭后重建 | 50 个节点、73 条边、2 个可通行组件 |
| S：语义 | 地图坐标下的区域、别名、入口接近区/封闭截面、静态物体、来源、风险与通行规则；位置、包含、邻接与附近候选查询 | 3 个区域、2 个入口、1 个注册静态物体 |
| 一致性 | 几何、拓扑、语义修订号及源实例；旧证据拒绝；当前 `/map` 与标注绑定核对 | 门口变化、地图变化、重启均有处理 |
| 执行接入 | MTS 连通性预检；每条 Nav2 候选路径通过 MTS 校验后择优；执行持续检查版本与服务状态 | 已完成当前房间的 Gazebo 三步导航、返航与停稳；见后续验收报告 |

第二个组件来自当前圆形包络和保守净空下的独立区域，不能因两点接近而强行连接。节点类型中的 passage/junction 是几何图结构，不代表视觉模型已经识别门或房间。

**生成方法与约束**

先从已知自由格计算到障碍、未知格和地图边界的净空，再按机器人半径与声明的标注不确定度生成可通行掩码。采用四连通栅格多源测地距离分区，将区域锚点、标注入口、规则采样点和每个组件的兜底点压缩成图。相邻分区之间的边通过前驱链还原实际栅格路径，因此不会把墙两边的近邻节点直接连线。

路线端点也通过已知自由栅格接入图，不做跨墙最近点吸附。路径校验遍历每段的 supercover 栅格，检查线段经过的空间，不只检查离散端点。拓扑用于粗层可达性与路线证据，Nav2 仍负责当前代价地图上的实际路径和控制。

地图清单中包含 `map_uuid`、`metric_revision`、`semantic_revision`、`topology_revision` 和总 `revision`。二维图与 PCD 的哈希绑定标识已审定的地图对，并不是独立配准精度测量。地图原生标注声明 0.05 m 位置不确定度，未伪造静止标定样本或声称测得 0.05 m 绝对精度。

**启动方式**

工作目录均为 `. `。旧的语义记忆、风险、执行和任务代理应先停止，避免重复启动。

编译相关包：

```bash
bash tools/build_system_ros.sh \
  rm_bnrobot_nav rm_mts_map rm_semantic_memory rm_semantic_navigation rm_task_agent
```

推荐用一个入口启动基础仿真与 MTS 任务栈：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh \
  ros2 launch rm_task_agent mts_system.launch.py \
  gui:=true use_rviz:=true
```

该入口根据 MTS 机器人包络、标注不确定度及栅格误差生成临时 Nav2 参数，同时应用于全局/局部 costmap；默认规划半径约 0.571 m，另保留 0.02 m padding，禁止规划未知区。真实机器人半径仍是 0.45 m，增加的是规划裕量。机器人 URDF 与语言模型参数分作用域；语言模型可通过 `llm_model:=...` 选择。启动本身不提交或确认任务。

如基础导航由外部系统提供，可单独启动任务栈：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh \
  ros2 launch rm_task_agent mts_task_stack.launch.py
```

新任务栈包含 MTS、记忆、风险、执行器和任务代理，记忆输入固定为 `/mts_map/scene`，执行器启用 MTS 版本门控。数据库默认使用独立的 `mts.sqlite3` 和 `mts_tasks.sqlite3`。已有 `.env` 的私有权限要求继续生效。

单独任务栈不会修改外部 Nav2 参数。外部规划包络须满足 MTS 净空预算；直接搭配旧基础参数可能导致窄通道路径被 MTS 拒绝。MTS 校验保持启用，不以降低校验标准解决参数不一致。

启动后等待定位和 Nav2 激活，并检查：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh \
  ros2 topic echo /mts_map/status std_msgs/msg/String --once
```

应看到 `ready: true`。基础地图和 MTS scene 均须只有一个发布者。RViz 默认配置新增 `MTS Map`，展示节点、边、区域和名称；地图失效时清空该显示。现有底盘运动保护仍保留。

只需要地图节点时：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh \
  ros2 launch rm_mts_map map.launch.py
```

此入口仍需要外部 `/map`，但不需要语义任务、Nav2 控制器或 Gazebo 真值。`use_sim_time:=false` 可用于正常系统时钟；实机仍需真实地图与反馈适配，不能直接套用默认仿真房间地图。

**查询接口**

`/mts_map/query` → `/mts_map/result` 使用 JSON `std_msgs/String`，客户端先订阅响应再发请求，通过 `request_id` 关联。查询不下发导航任务。

| operation | 关键参数 | 返回 |
|---|---|---|
| `regions` / `entities` | 可选 `target` | 区域/入口或静态对象及锚点 |
| `locate` | `point: [x,y]` | 包含该位置的语义区域 |
| `relations` | `target` | 几何包含关系与人工声明的邻接关系 |
| `near` | `target`、可选 `radius_m` | 附近的安全图节点候选；仍需路线/导航验证 |
| `neighbors` | `target` | 锚点的当前通行邻居 |
| `route` | `start`，以及 `target` 或 `goal` | 路径、图节点/边、长度和地图版本 |
| `validate_path` | `path: [[x,y], ...]` | 完整线段的当前几何/封闭状态校验 |

所有操作可带 `expected_version`，必须等于当前完整 `map_version`。目标仅接受唯一名称、ID 或别名；同名/缺失返回错误。`route` 可带 `forbidden_regions: [区域ID,...]`，在物理掩码中避开指定区域。这个接口能力不意味着语言代理已经支持任意避险句式。

例如在已订阅 `/mts_map/result` 后查询储物区路线：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh ros2 topic pub --once \
  /mts_map/query std_msgs/msg/String \
  '{data: "{\"request_id\":\"route-001\",\"operation\":\"route\",\"start\":[-1.96,-1.85],\"target\":\"west_storage\"}"}'
```

**门口关闭与重新开放**

发布到 `/mts_map/update`，响应为 `/mts_map/update_result`：

```json
{
  "request_id": "close-001",
  "expected_version": {"此处使用刚读取的完整map_version": "不能只提供revision字符串"},
  "portal_id": "northwest_entry",
  "blocked": true
}
```

上面是消息结构示意；`expected_version` 要替换成当前状态返回的真实对象。`blocked: false` 重新开放。接口只接受这四个字段，拒绝空/旧版本以及非布尔状态。

关闭将阻断整个 `gate_polygon` 及机器人/不确定度裕量，重新生成当前图，而不是只删除入口节点的一条边。关闭状态原子写入 `state_path`，重启后保持；没有“超时自动开门”。入口几何、对象和关闭状态当前来自标注及显式事件，未接视觉门状态识别。

门口状态改变会更新拓扑版本。记忆在版本变化时开启新会话，保留旧证据 ID 的不可变性，即使 ROS 时钟暂停也不覆盖旧事实。代理刷新检查和执行器会使旧计划失效。需要在新状态下重新检索、规划与确认。

**地图变化与恢复**

实时 `/map` 的尺寸、分辨率、原点、旋转和全部占用值必须与注册度量地图一致。内容不同、时间回退或源不唯一时停止提供有效执行证据；内容变化锁存为故障。旧图与旧标记不会继续作为可执行事实使用。

若是错误地图发布者，先停止它并恢复正确地图消息，再显式重载：

```bash
ROS_DOMAIN_ID=90 bash tools/run_system_ros.sh \
  ros2 service call /mts_map/reload std_srvs/srv/Trigger '{}'
```

若换了地图或回环修图，应先停止执行，复核标注坐标与配对 PCD，更新绑定后重新构建/启动。当前实现选择严格失效，不自动把旧标注套到新几何上，也不完成在线 PGO 的关键帧语义重投影。旧关闭状态文件与新地图不匹配时拒绝加载，须按实际门状态重新登记。

**离线构建、查询与导出**

现成地图包位于 `artifacts/mts_map_20261022/bundle/`，包含 `metric.npz`、`semantic.json`、`graph.json`、`manifest.json`。加载时校验文件哈希，并从度量/语义输入重建验证图与版本。离线查询无需 ROS 通信或模型：

```bash
bash tools/run_system_ros.sh ros2 run rm_mts_map mts_map_tools query \
  --bundle artifacts/mts_map_20261022/bundle \
  --request '{"operation":"route","start":[-1.96,-1.85],"target":"west_storage"}'
```

换地图时，先打印绑定值，审查并编写地图坐标下的标注，不能只复制哈希而不检查几何：

```bash
bash tools/run_system_ros.sh ros2 run rm_mts_map mts_map_tools binding \
  --map /path/to/map.yaml --pcd /path/to/map.pcd

bash tools/run_system_ros.sh ros2 run rm_mts_map mts_map_tools build \
  --map /path/to/map.yaml --pcd /path/to/map.pcd \
  --annotations /path/to/annotations.yaml --output /path/to/new_bundle

bash tools/run_system_ros.sh ros2 run rm_mts_map mts_map_tools render \
  --bundle /path/to/new_bundle --output /path/to/new_map.svg
```

构建和绘图拒绝覆盖已有输出。地图节点可传 `bundle:=/path/to/new_bundle` 使用已导出的包；仍须匹配正在运行的 `/map`。

**2026-10-22 修正与验证**

- 默认 `room.yaml` 的 `free_thresh` 从 0.25 改为 0.196，使灰度 205（占用概率约 0.196078）的像素保持未知。新 MTS 读取结果已与真实 Humble `map_server` 的逐格输出比对，13334 个未知格保留。阈值含义参考 [Nav2 地图模式说明](https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_keepout_filter/navigation2_with_keepout_filter/)。
- 新 MTS 标注将储物区限定到左上房间，修正旧多边形横跨墙体的问题；中央通道也按当前几何重新限定。旧仿真真值 YAML 保留，未伪装成检测结果。
- 5 个相关包构建通过；编译 stderr 为已有/未使用 CMake 参数提示。
- 全部 115 项 Python 测试通过，其中 MTS 新增 27 项，覆盖旋转、未知区、线段穿墙、入口封闭、绑定、持久化地图包和既有记忆兼容。
- 真实 `map_server`＋Nav2 planner＋MTS/记忆/风险/执行器联调通过：工作区 READY 预览；关闭入口后储物区断连；正在预检的旧任务失效；旧版本查询拒绝；节点重启保留关闭状态；变化地图阻断当前证据。
- 原语义导航 ROS fixture 回归通过。新 `mts_task_stack.launch.py` 的实际启动检查验证 MTS 输入与版本门控已接通，代理保持 IDLE；测试未调用云模型，也未启动运动源。

可复现检查：

```bash
bash tools/test_p0_p1.sh

ROS_DOMAIN_ID=193 bash tools/run_system_ros.sh /usr/bin/python3 \
  src/rm_mts_map/test/ros_fixture.py --output /tmp/mts_ros_new_run

ROS_DOMAIN_ID=194 bash tools/run_system_ros.sh /usr/bin/python3 \
  src/rm_mts_map/test/launch_fixture.py --output /tmp/mts_launch_new_run
```

输出目录应使用不存在的新路径，ROS 域应选未被其他系统使用的隔离值。

**当前边界**

已交付 MTS 数据、提取、查询、失效与导航接入；2026-10-26 继续完成实际 Gazebo 多区域运动验证，记录见 [执行验收报告](MTS_NAVIGATION_20261026.md)。语义区域和对象仍是地图坐标标注，自动视觉区域发现、跨帧对象融合、门状态感知属于后续感知阶段。当前默认底图源于仿真 SDF 碰撞几何，不能据此报告实测 SLAM 精度。二维圆形包络也不证明车体整个三维体积可通行，尚未验收实机任务。
