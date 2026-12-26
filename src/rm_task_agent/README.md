# DeepSeek 任务 RAG 与独立执行闭环

2026-10-09 更新：P0/P1 已新增风险 costmap 插件、对齐质量/跳变保护、静态物体停靠目标、候选路径评分及停止确认。
任务代理动作增加 `go_object`（schema 的 `region_id` 字段继续保存目标ID），仿真默认需要 motion_guard 与唯一租约。
最新运行命令、验证结果和适用边界见 [P0/P1 文档](../../docs/P0_P1_VALIDATION.md)。下文早期验证记录保留用于追溯。


新增独立 `rm_task_agent`；不导入原仓库决策层，不直接发布速度，不让模型生成导航坐标。
视觉保持现状；当前动作支持静态区域 `go_region`、已检索静态物体的 `go_object` 与安全采集起点的 `return_start`。

流程：用户请求 → 当前区域/静态物体证据检索 → DeepSeek JSON 计划 → 本地 schema/引用校验
→ 再次检索 → 用户确认具体 plan_id → 每一步前再次验证 → rm_semantic_navigation → Nav2
→ 结果持久化到任务记忆 → 进度查询或至多一次受确认的重新规划。

DeepSeek 使用官方 HTTPS `/chat/completions`、JSON Output，默认 `deepseek-flash`（可用 model 参数或
DEEPSEEK_MODEL 环境变量覆盖），thinking disabled；不读取/展示思维链。
依据：[JSON Output](https://api-docs.deepseek.com/guides/json_mode/)、[更新日志](https://api-docs.deepseek.com/updates/)。
检索采用已有词法/时空快照接口而非向量库；任务 RAG 提供安全静态区域、满足约束的静态物体与相关执行历史。

## 构建与启动

```bash
cd . 
source /opt/ros/humble/setup.bash
colcon build --packages-select rm_semantic_navigation rm_task_agent --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

先按根 README 启动仿真导航、**一份**语义记忆节点、独立任务执行节点：

```bash
ros2 launch rm_semantic_navigation navigation.launch.py
```

新终端加载同一工作区，并设置 `ROS_DOMAIN_ID=90`。项目根目录的 `.env` 已创建，权限为 `600`；
首次在本机无回显写入自己的密钥（不要把值粘贴到聊天或命令行）：

```bash
cd . 
export ROS_DOMAIN_ID=90
umask 077
read -rsp 'DeepSeek API Key: ' DEEPSEEK_API_KEY
printf '\n'
printf 'DEEPSEEK_API_KEY=%s\n' "$DEEPSEEK_API_KEY" > .env
unset DEEPSEEK_API_KEY
chmod 600 .env
ros2 launch rm_task_agent agent.launch.py
```

默认从当前工作目录的 `.env` 读取，且只传给任务代理子进程；统一启动时也只传给该节点。
如果从其他目录运行，请显式添加 `env_file:=. /.env`。
加载器拒绝符号链接、其他用户可读的权限、无效内容和重复条目。`.gitignore` 已忽略 `.env`；
当前目录没有 Git 仓库，复制或发布项目时仍须主动排除该文件。
仅任务节点需要密钥。不要在聊天、ROS 参数或日志中粘贴密钥。
云请求会发送用户指令、区域/静态物体 ID/名称/别名、风险与通行标签、证据 ID/时间/来源，以及相关失败历史。
不发送相机图像、完整地图、多边形、起点坐标或密钥到模型正文；请求可能产生账户费用。
真实付费服务联调需要本地有效密钥；不要通过 ROS 参数或日志验证密钥内容。

### 统一启动（新增，推荐用于新启动的会话）

先按根 README 启动 Gazebo、定位与 Nav2，保持机器人静止直到语义对齐就绪。
在已经 source 工作区、设置 `ROS_DOMAIN_ID=90`、按上文填写 `.env` 的终端运行：

```bash
ros2 launch rm_task_agent task_stack.launch.py
```

此入口一起启动 `semantic_memory`、`semantic_navigation`、`task_agent`，不启动 Gazebo、视觉或 Nav2，
不调用模型、不自动确认、不自动恢复旧任务，也不发送运动目标。
**不要与这三个节点的单独启动命令同时使用。** 已单独启动记忆和执行层时，仍只启动 `agent.launch.py`。
缺少密钥不影响节点启动，但提交规划请求会明确失败。

默认为仿真真值场景 `/semantic_sim/ground_truth`。如果已经启动视觉场景桥接且该话题有新鲜数据，可改为：

```bash
ros2 launch rm_task_agent task_stack.launch.py scene_topic:=/semantic_scene/current
```

切换来源不会自动启动视觉节点，也不会把仿真真值当成视觉结果。
支持 `use_sim_time`、`map_id`、`model`、`semantic_db_path`、`task_db_path`、`env_file` 参数；
默认保持仿真时间与原有持久数据库。不要为绕过停止锁而换数据库。

## 请求、确认与查询

推荐使用交互终端，自动生成唯一任务编号并使用当前计划编号，免去手动编辑 JSON：

```bash
cd . 
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90
ros2 run rm_task_agent task_cli "去工作区"
```

前提是仿真与一份 `task_stack.launch.py` 已运行。也可不带指令启动，再按提示输入中文。
看到计划后，在 60 秒内输入 `yes` 或“确认”并回车，机器人开始执行；输入 `n` 或“取消”放弃。
执行中输入“取消”或按一次 Ctrl+C，会请求取消并等待终态。再次 Ctrl+C 只退出客户端，不能证明机器人已停止。
输入流必须是交互终端；客户端显示计划前输入的文字会被丢弃，避免提前输入 yes 误确认。
启动时若连接超时不会提交请求，提交后若回执丢失不会自动重发。

任务结束时会显示编号及历史查询命令，例如查询已有成功任务：

```bash
ros2 run rm_task_agent task_cli --history mission-003
```

在另一终端取消当前任务（将 TASK_ID 换成客户端显示的编号）：

```bash
ros2 run rm_task_agent task_cli --cancel TASK_ID
```

客户端退出码：0 为执行成功或历史查询成功；1 为取消/澄清；2 为失败/拒绝/连接问题；
3 为停止未确认或 BLOCKED。退出客户端并不自动解除代理的任务锁。
测试多步时可用 `task_cli "先去工作区，再去储物区"`，但计划合法并不保证所有目标可达。
直接话题接口仍保留，以下为底层命令。

先监听：

```bash
ros2 topic echo /task_agent/status std_msgs/msg/String --full-length \
  --qos-durability transient_local --qos-reliability reliable --qos-depth 1
```

另一个已 source 的终端发请求（只规划，**不移动**）：

```bash
ros2 topic pub --once /task_agent/request std_msgs/msg/String \
  '{data: "{\"request_id\":\"mission-1\",\"map_id\":\"custom_room_v1\",\"instruction\":\"先去工作区，再去储物区\"}"}'
```

若返回 AWAITING_CONFIRMATION，检查计划顺序、目标及证据引用。复制输出的 plan_id，60 秒内确认：

```bash
ros2 topic pub --once /task_agent/confirm std_msgs/msg/String \
  '{data: "{\"request_id\":\"mission-1\",\"plan_id\":\"替换为当前plan_id\",\"approve\":true}"}'
```

**确认后才可能移动。** 坐标仍由已有目标落地模块确定，实际不可达的区域会失败，模型规划成功不代表可达。
不得同时从 RViz、其他任务节点或遥控器发起运动。

取消整个计划（只取消本计划持有的当前子任务，不取消其他客户端）：

```bash
ros2 topic pub --once /task_agent/cancel std_msgs/msg/String \
  '{data: "{\"request_id\":\"mission-1\"}"}'
```

先订阅 `/task_agent/history/answer`，再问完成到哪一步：

```bash
ros2 topic pub --once /task_agent/history/query std_msgs/msg/String \
  '{data: "{\"query_id\":\"progress-1\",\"task_id\":\"mission-1\"}"}'
```

回答来自实际 SQLite 事件与执行结果，含事件 ID、证据 ID、完成步骤和失败原因，不让模型编造完成情况。
任务记忆保存在 `~/.ros/rm_task_agent/tasks.sqlite3`（可用 task_db_path 参数修改），与有 TTL 的场景事实分开。
这是事件式长期任务记忆，不把一次到达误写成永久场景事实。

已确认失败后，可请求一次新建议；新计划仍需重新确认，不自动移动：

```bash
ros2 topic pub --once /task_agent/replan std_msgs/msg/String \
  '{data: "{\"request_id\":\"mission-1-retry\",\"failed_request_id\":\"mission-1\"}"}'
```

重新规划只允许保持尚未完成的动作与顺序，不能重复已完成步骤或擅自删改目标。
尚未生成合法计划的 API/校验失败需要修正配置后使用新的 request_id 请求，不属于执行恢复。

## 返回起点与安全边界

- `返回起点` 由程序记录 map→base_link 新鲜位姿；必须唯一位于一个安全静态区域内部且距边界至少 0.7 m。
  否则该动作不可用，需澄清，不偷换成“返回起点所在区域”。返回位姿仍需 costmap 与路径校验。
- 返回具有底层导航到达容差，不保证绝对原点或朝向；当前底盘配置不要求终点 yaw。
- 每计划最多 5 步，动作字段不允许坐标、脚本、工具调用或速度。证据 ID 必须来自本次检索。
- 模型响应后、确认后、每步前均重取证据。会话、目标几何、风险、对齐改变会使计划失效。
- 模型输出不等同用户授权：必须确认具体 plan_id。JSON 校验无法完全证明自然语言意图一致，需人工检查。
- 支持目录中的静态物体周边目标，风险插件影响沿途路径；未检索/动态物体、显式复杂避让条件、等待、循环巡逻或任意坐标仍须澄清，不能悄悄忽略条件。
- HTTP 在工作线程运行，ROS 取消不被模型请求阻塞；仅一个并发模型调用。超时/空响应/非法 JSON 均失败关闭。
- 计划确认 60 秒有效，检索 3 秒超时，模型阶段 35 秒，单个执行子任务最多等待 200 秒。
- 无执行 ACK 时请求取消且不盲目重发；停止未确认进入 BLOCKED，仍锁定任务，**不意味着机器人已停止**。
- 同一 request_id 持久去重；进程重启不自动恢复或重复执行旧计划。
- 如果重启时曾有执行中的任务，必须先人工确认旧 Nav2 目标已停止，再发：

```bash
ros2 topic pub --once /task_agent/acknowledge_stop std_msgs/msg/String \
  '{data: "{\"operator_confirmed_nav2_stopped\":true}"}'
```

此接口是操作者确认，不是自动急停检测。ROS 话题默认不是安全鉴权边界；不要暴露到不可信网络。
退出节点前应取消并等待终态；崩溃/SIGKILL/通信断联不能保证 Nav2 停止。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH=$PWD/src/rm_task_agent:$PWD/src/rm_semantic_navigation /usr/bin/python3 -m unittest discover \
  -s src/rm_task_agent/test -p 'test_*.py' -v
```

真实 DeepSeek 联调需要 Key；离线/接口测试不能作为真实云模型或实机执行成功的证据。

隔离 ROS 闭环测试（真实记忆、任务代理和执行节点；明确注入模型和 Nav2 替身，无云调用）：

```bash
ROS_DOMAIN_ID=84 /usr/bin/python3 src/rm_task_agent/test/ros_fixture.py
```

2026-10-08 验证：18 项代理核心单测（含 4 项私有环境文件测试）、9 项执行层单测通过；原执行层 ROS 回归通过；
三步顺序与返回采集起点、错误确认/编造坐标/会话变化拒绝、计划取消、失败历史引用、
一次剩余任务重新规划、确认过期与澄清流程通过隔离 ROS 测试。
2026-10-08 用户运行的 `mission-003` 已完成真实单步工作区导航；日志核对见 [验收记录](VALIDATION.md)。
上述隔离测试仍不代表真实 Gazebo 多步运动已经通过验收。

2026-10-10 新增实际房间验收脚本 `test/live_mission_acceptance.py`：先预检、再获取真实云计划，
默认等待与 request_id/plan_id 匹配的显式确认；已经审阅授权精确区域顺序时可提供 `--approved-sequence`，
只有新计划完全匹配才经生产确认接口执行。每次保留独立数据库、计划、状态、轨迹与退出结果，失败不重放。
本轮工作区→储物区任务首步 Nav2 重规划失败，执行器完成 STOPPING 确认后代理 FAILED，第二步未发送。
真实评测和失败边界见 [P0/P1 记录](../../docs/P0_P1_VALIDATION.md)，不能将预检 READY 计作运动成功。

新增故障注入回归（真实 ROS 记忆/代理；模型与执行器协议替身，不产生物理运动）：

```bash
ROS_DOMAIN_ID=85 /usr/bin/python3 src/rm_task_agent/test/fault_fixture.py
```

已通过以下故障场景：

- 模型调用未返回时取消；阻止并发请求，丢弃迟到响应。
- 模型服务报错时结束任务，不下发执行。
- 丢失执行 ACK 时不重发目标；迟到 ACK 后再次取消所属子任务。
- 停止未确认进入 BLOCKED，拒绝新任务；无关子任务终态不能解除锁。
- 取消与成功回执交错时，记录实际完成步骤，但不继续下一步。
- 节点重启后从磁盘恢复停止锁与请求去重；人工确认后也不重放旧任务。

测试通过直接调整内部截止时间触发超时分支，不代表生产超时时长或真实网络故障性能已实测。
HTTP 单测另外覆盖 401/429/503、超时、空/截断/非法编码响应、大小限制、拒绝重定向及密钥脱敏。
统一启动已在隔离 ROS 域、临时数据库下验证三个节点启动、代理 IDLE 持久状态与正常退出；
不等同于仿真依赖就绪或完整导航成功。

交互客户端 ROS 回归（包括实际终端输入与 Ctrl+C）：

```bash
ROS_DOMAIN_ID=89 /usr/bin/python3 src/rm_task_agent/test/client_fixture.py
```
