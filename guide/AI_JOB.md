# 给编程 AI 的完整开发任务书

## 0　直接执行的总指令

你正在接管 MTS_MAP，一套已经能运行的 ROS 2 Humble 移动机器人导航项目。用户要你在此仓库里把后续项目做完。阅读本文件、同目录 `STATUS.md` 与实际代码，先运行基线，然后从第一个未完成的工单开始写代码、构建、测试、修复和交付。持续推进所有具备条件的工单。每批用真实命令验证，在当前任务范围内自行处理普通工程选择。不要重复输出立项建议、只建空目录、只做页面、只生成伪代码或写完一个包就等待“继续”。

用户目标同时包含原有时空语义认知、RAG、语言导航、视觉避险、仿真到实机，以及新增的检修物流接驳。保留巡检作为可选功能与回归任务。新增场景用单台移动机器人，人工装卸，默认无机械臂、无车队、无现场生产系统。先完成可重复软件与仿真闭环，再单列实机验证与论文证据。工单、时限、主备规则是研究设定，允许配置，不能声称来自运营单位。

**第一轮从 H00 连续做到 H01 和 H02，具备条件就继续后续工单。** 工作中断后重读进度表和最近一次失败日志，核验上次成功项并接着做。更换 AI 或会话也执行同一条任务书。已有实现与本文不一致时先查代码和运行证据，保留已有用户改动。用户新指令优先。

### 怎么才算做完

| 交付层级 | 实际必须能演示的结果 |
|---|---|
| 开发内核 | 不开 ROS 就能输入任意受支持的小图工单，复核、主备判断、过期、撤回、幂等签收、重启恢复均有自动测试。 |
| 可运行软件 | 干净构建后，一条命令能以只读模式启动。能通过中文界面或 CLI 下工单，展示证据、计划、授权、姿态和失败原因。只有隔离仿真中显式选择执行才会移动。 |
| 完整仿真 | 带实际相机、点云、定位、地图、风险层和 Nav2，机器人从 S 出发，按需要主动观察，到 P 停稳，完成模拟人工装载、配置核实、送至 A 或合法的 B、签收和卸载。全过程有可复查轨迹和证据。旧巡检与语言导航仍可用。 |
| 实机 | 在获准场地和人员监督下独立验证真实传感器、执行反馈、载荷与交接。在证据收齐之前，明确标作“未实机验证”。 |
| 研究与结题 | 冻结测试协议、跨场景对照、失败复盘、可重跑统计、使用文档、演示记录和论文草稿。投稿、录用、授权是各自独立状态。 |

软件和仿真可在没有真实工单、API 密钥或底盘时继续。缺资源时写明受阻的最小步骤和复现命令，先交付适配器、录制回放、测试替身及其余可执行工作。测试替身只允许在显式测试模式下加载，前端和日志必须显示来源。不要自动操作实车、向外上传项目、读取或输出密钥、产生付费云调用或代为投稿。涉及实际设备运动、真实签收或外部调用时，核对用户授权与现场条件。只清理由本次运行创建的仿真进程和临时资源。

### 开始前定位

从仓库根目录执行，允许任意克隆路径。若仅收到本任务书或 ZIP，先在已有工作区查找 `src/rm_mts_map` 和 `tools/run_system_ros.sh`，找不到时需要用户提供原工作区。不要凭空重造已有系统。

依次阅读以下项目内材料。旧文档与当前行为冲突时以源码、运行命令和原始日志为依据。

1. `README.md` 的厂房和测试章节，`docs/project_delivery_workflow.md` 的原始目标，`docs/FACTORY_COVERAGE_IMPLEMENTATION.md` 的验收记录。
2. `docs/research_audit_20261226/README.md` 的缺口、单桶与三通道例子。
3. `docs/handoff_technical_plan_20261226/README.md` 的 05–16、18–24 章。其 `offline/` 是只读参考和离线小图，不能用来代替在线机器人。
4. `src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py` 是当前厂房组合入口。它加载 `mts/bundle_factory_v3`，派生 Nav2 参数，组合感知、记忆、MTS、风险层、网关、巡检代理和可选语言代理。新增接驳启动入口复用该链路。

```bash
# 在项目根目录执行。先完成 H00，后两条命令的含义不同。
bash guide/acceptance/baseline.sh
/usr/bin/python3 -I -B guide/acceptance/check_core.py --reference
/usr/bin/python3 -I -B guide/acceptance/check_core.py
```

前两条检查现有系统和测试工具。第三条在新包缺失时预期退出码 2，应在 H01 编码后通过。不能修改验收脚本、参考数据和历史日志让红灯变绿。如确有测试规格错误，先用独立最小反例说明，再保留原测试与更正记录。

## 1　统一任务与规则

### 贯穿全程的演示任务

“工单 M-017。限时从出发点到 P 领 1 件 07 号工具箱，送至 A。禁止进入 4 号作业区。仅当确认载件后到 A 物理断路、已有改送许可且 B 确认接收，才可申请改送 B。签收后结束。”

接驳模式从 `guide/acceptance/order.json` 读取样例。样例标识符必须映射到独立场景注册表，坐标、允许朝向、装卸空间、外廓、时限都可换。真实地图不存在的 ID 一律澄清。工单中描述改派条款不代表现场已授权。只有获准的业务适配器才能确认接收或登记实际装卸，LLM、UI 输入文字及公开话题没有授予现场权限的作用。

原任务也要覆盖“先去工作区，再去储物区，避开人群，最后回到起点”“去会议室门口附近”“找一个有证据表明比较安静的可达区域”。在登记相应实体的场景测试，不能把厂房没有的会议室强行绑定其他区域。没有声音测量或批准标注时返回证据不足。

### 固定的领域边界

- 地图描述环境，事实记录观测，工单描述规则，授权来自独立回执。语言模型只能输出受限结构，禁止生成任意坐标、执行代码和直接操控运动。
- 工单截止含端点，证据与授权到期不含端点。业务时间用同一时钟和历元。看门狗另用单调时钟。时间回跳、换图、来源会话变化和旧回执触发重新核对。
- 分别保存物理通行和业务允许通行。物理断路、仅因规则禁行、未知、可达但迟到、终点无装卸空间、系统故障必须区分。只有工单允许的断路类型满足时才检查 B。若 B 比 A 快且 A 可按期完成，仍去 A。
- A 的可行证据是一条经过完整检查的路径。物理断路证据要求在声明完整的作业空间中，把所有未决通道都假设可用仍无法连通，并说明阻断原因。路径搜索超时、K 条候选都失败、一个桶在位或数据过期均不足以证明。
- 载件后不允许无条件恢复空载外廓。签收、物料卸下、外廓恢复是不同事件。到达停止不等于签收。签收成功也不能覆盖先前违规。
- 网关作为唯一运动许可所有者，现有确认、定位健康、地图版本、风险、紧急停止、停止反馈全部保留。接驳任务不得另开独立速度发布器。影子模式只能读状态和发布决策记录。

### 拟实现的状态与事件

```text
RECEIVED → VALIDATED → AWAIT_CONFIRM → EMPTY_TRANSIT
  EMPTY_TRANSIT ↔ OBSERVING → AT_P_STOPPED → RECHECK
  RECHECK → OBSERVING / HOLD / WAIT_PERMISSION / READY_TO_LOAD
  READY_TO_LOAD → LOAD_CONFIRMED → PROFILE_SYNC → LOADED_RECHECK
  LOADED_RECHECK → LOADED_TRANSIT → ARRIVED_STOPPED → WAIT_SIGNATURE
  WAIT_SIGNATURE → SIGNED_ON_TIME / SIGNED_LATE / REFUSED
  POST_DELIVERY → UNLOAD_CONFIRMED → EMPTY_PROFILE_SYNC → IDLE
  任意运行态 → STOP_REQUESTED → STOPPED / STOP_UNCONFIRMED
```

业务结果和底盘状态分别落库。暂缓允许在有新证据时重新审查。取消或撤回后先撤销许可，确认停止，再记录终态。停止未确认时保留故障状态，禁止自动提交新目标。重启后核实实际装载情况，查询未完成动作回执，不静默重放装载、签收或导航。

工单以 `order_id + revision` 唯一。事件至少记录 `event_id, run_id, order_id, revision, plan_id, kind, source, session, observed_s, received_s, clock_epoch, payload`。运动上下文另含 `goal_uuid, map_revision, dynamic_revision, fact_revisions, profile_epoch, permit_revision, deny_regions, destination`。相同来源同一事件 ID 同内容只处理一次，内容冲突拒绝并记录。SQLite 事务记录前后状态、原因和待发动作，下游按动作号去重。订阅回调不得阻塞等待自身结果。

## 2　逐批编码任务

以下 `rm_handoff/` 下的模块都指拟新增的 `src/rm_handoff/rm_handoff/`。其余包均在 `src/`。每一批提交可运行的实现、该批测试、复现命令和结果。每一批完成后执行下一批，不能把提纲当交付。

### H00　固定可复现起点

检查工作区、解释器、ROS 发行版、资源与既有进程。先确定 Git 是否可用，不可用就只给本次将改的文件做摘要清单及可恢复副本。保护用户修改、`.env`、现有数据库、地图及模型原件。核对 `tools/build_system_ros.sh`、`tools/run_system_ros.sh`、`tools/test_p0_p1.sh`。原测试脚本会覆盖 PYTHONPATH，直接执行可能无法导入 std_msgs，采用前述 baseline.sh。记录版本、命令和日志到全新 `artifacts/handoff/<run_id>/H00/`，避免归档凭据。记录本机可否跑 Gazebo、视觉权重和 ROS 构建。缺一项继续无依赖工作。

### H01　先交付能判断一张工单的最小内核

1. 参照 `rm_task_agent/CMakeLists.txt` 创建 `src/rm_handoff/{CMakeLists.txt,package.xml,rm_handoff/__init__.py,scripts/,test/,config/,launch/}`，采用 ament_cmake_python。安装 Python 包、CLI、启动文件与配置。在构建脚本默认列表、运行脚本源码导入路径和新增测试入口中登记。旧测试仍须可单独执行。
2. 先写 `contract.py` 的工单校验、`policy.py` 的可行性判断、`search.py` 的有限查询、`offline_api.py` 的标准入口。离线代码仅用 Python 标准库，不初始化 ROS。可将上一轮离线算法迁移到包内公共函数，再增加独立校验。禁止生产代码从 docs 导入算法、查固定答案或依据任务名决定输出。
3. 实现 `events.py`、`journal.py`，覆盖版本、重复事件、错工位、迟签、漏签、许可过期、取消与重启。实现 `scripts/handoff_cli` 初始命令 `evaluate --input <file>`，打印一个 JSON。此阶段不能发运动请求。
4. 先跑下文核心验收，再做带独立事件的单测。生成首份报告，演示一单去 A、一单合法改 B、一单超时、一单补证。`H01_CORE_OK` 仅覆盖数学入口，状态机和包安装要另验。

**供自动验收的 Python 接口**

```python
from rm_handoff.offline_api import evaluate
out = evaluate(request)   # dict -> dict，不修改入参
```

样例 `acceptance/core_input.json`。模型含 1–4 个不同单字符变量，完整二值排列映射到 `[到A米数,到B米数]`。0 有障碍，1 腾空，未知变量不在 facts。距离为空表示模型中没有这条路线。移除障碍不得使可达变断路或距离增加。事实为 `变量: [0或1, 观测秒, 到期秒]`，按变量顺序指定观测代价。数值必须有限，速度和代价为正，时间非负，预算为 0–4 的整数，禁止用布尔型充当数值。非法输入抛 ValueError。

输出至少含 `decision, first, finish_s`。未建议目的地时 finish_s 为 null。装载和签收耗时计入完工时间。仅在离线参考中，保守要求使用的证据持续到签收。依次丢弃最早到期的一组事实再检验，避免无关事实拖累整条路线。未知补 0 求最坏路径，未知补 1 求最好路径。确认 A 可达又必晚时返回 HOLD_LATE_A。若 A 仍可能可达，不能转 B。状态枚举与归档 `offline/policy.py` 的 decide 对齐。

当前结论确定时 first 等于 decision。NEED_EVIDENCE 时递归选择 CHECK_变量 或 DEFER，每项最多问一次，复核后有效 600 s，等概率二值观测，仍有效的旧观测在静态模型刷新时取原值。先最大化按期建议概率，再最小化期望复核耗时，同值按变量顺序选择。无收益时不查。核心输入是单次离线评估，生产工单的身份与权限必须在外层另验。

```bash
/usr/bin/python3 -I -B guide/acceptance/check_core.py
# 以下三条是 H01 创建包之后必须可运行的入口
PYTHONPATH="$PWD/src/rm_handoff" /usr/bin/python3 -B -m unittest discover -s src/rm_handoff/test -p 'test_core*.py' -v
bash tools/build_system_ros.sh rm_handoff
bash tools/run_system_ros.sh ros2 run rm_handoff handoff_cli evaluate --input guide/acceptance/core_input.json
```

### H02　换成真实地图查询并修复约束缺口

在 `rm_mts_map/rm_mts_map/model.py` 提取 `constraint_mask` 供 route、validate_path、起终点、重规划与余程检查共用。当前 validate_path 没有消费 forbidden_regions。先增加一条路径中段穿过禁区的失败测试，再修代码。非法、未知、歧义禁区拒绝，不能静默忽略。新建 `profiles.py`，按地图版本、外廓和规则构造互不污染的几何视图，区分静态结构、硬禁令、已观测占用和未知。保留原始门注册表。

对照 `offline/shadow_topology.py` 调整 `topology.py`、`bundle.py`。D1 固定锚点不可用时，先搜索能连接两侧的同门备选锚点，失败就对该外廓标为未验证，保护门区并排除无效种子。手动封控始终有效。不要删门、减小半径或通过捕获异常返回空图。更新缓存和版本，加入换图、手动关闭、恢复及跨外廓隔离测试。

`rm_handoff/reachability.py` 输入真实掩膜、P/A/B 与配置，返回状态、路径或阻断边界、未决事实、证据依赖和原因。完整候选栅格复核断路，检查实际停靠区和装载空间。空载 0.45 m 的静态 v3 基线为 505 节点 919 边。较大测试半径 0.55、0.60、0.65 m 均须可生成有效视图，逐边验证。独立比较四邻接与禁止斜穿角的八邻接。历史单桶和三桶数据仅作固定图回归。不能将测试半径写死为实际载荷参数。

### H03　让传感器产生可用于判断的事实

调整 `rm_visual_perception/rm_visual_perception/{node.py,inspection.py}`、`rm_mts_map/rm_mts_map/{portal_observation.py,online.py,node.py}` 和 `rm_semantic_memory/rm_semantic_memory/store.py`。在新表中保存通道 ID、空间范围、高度带、自由区间、未知区间、占用区间、采集时间、有效期、来源会话、观测组、版本和证据引用，保留旧快照接口。数据库迁移先在副本完成，能回退。为 X/Y/Z 建独立通道截面，不复用 D1 标记。

用 RGB-D 内参、采集时 TF 和配准状态投影真实空间，雷达补充占用。检查前后深度及各高度上的共同可行中心区域。无效深度、遮挡、会话切换和观测不足返回未知。多帧相关证据去重。事实改变或到期让依赖该事实的路线失效，重新发布场景不能续期原观测。保留现有火源锁存、人员避险和雷达避障。

把 `probe_portal.py` 里的合成输入改造成独立回归。1.40 m 缩至 1.00 m 时，即便空车仍通过，宽件建议必须失效。只在 1.05、1.45 m 高度有遮挡时，受影响的载件不可直接放行。增加上下净空错位、深度缺失、手动关闭与相机重启测试。保留旧探针原结果用于前后对比。

### H04　实现真正的主动复核

新建 `rm_handoff/{views.py,belief.py,search.py,baselines.py,replay.py}`。复用 `rm_task_agent/rm_task_agent/coverage.py` 的 RegionSurvey 中视场、遮挡和可达检查，替换覆盖率目标。按如下顺序执行每轮决策。

1. 从当前空载位置预测 S→P，分别用载件配置检查 P→A 和条件许可时的 P→B。计算每段预计进出时间，包括停稳、取件、配置同步、等待和签收。在线版逐段检查证据时效，进入执行前重算。
2. 从可能路径、可达分量边界与可能阻断集合选待确认瓶颈，在两侧生成能停稳、看得到且还能返回 P 的视点。构建一个视点对多项事实的观测模型，允许结果为遮挡或未知。
3. 对照直接去 P 和经 v 去 P 的额外成本。小图用精确动态规划，大图先用 5 条不同路径、8 个候选视点、2 步前瞻作为可配置起点。预测各观测结果后的合法签收概率，比较滞留与复核代价。硬约束先过滤，任何收益都不能替代授权。保留直接走、暂缓和超时退出。
4. 每轮执行一个空载观察动作，收到新观测后更新局部信念与依赖。计算超时、反复看不到、预算耗尽均有上限，退回仍有效的合规方案或暂缓。先实现固定有效期，再用独立连续真值拟合时变概率。没有数据时报告未拟合。

在距离表上重现 `timing_study.json`，随后用地图求解器和记录的观测代价重做。等代价时 gates_65 先查 Z，Z 昂贵时先查 X 或 Y。若在 P 能直接看清 Z，记录无增益对照。严禁把示例的 193–217 秒窗口、桶编号或决定写入实际策略。

### H05　接 ROS 和业务回执，先只读联调

在 `rm_interfaces` 添加 `action/ExecuteHandoff.action`、`action/ConstrainedNavigate.action` 和必要消息，登记 CMakeLists、package.xml 及接口依赖。新增 `rm_handoff/{node.py,ros_adapter.py,order_adapter.py}`。不要修改标准 NavigateToPose 字段。先以 JSON 文件回放调通业务事件，再做类型化 ROS 接口。建议最小契约如下。

| 拟新增接口 | 内容 | 责任方 |
|---|---|---|
| `/handoff/execute` 动作 | 目标为已确认工单、版本及确认引用。反馈阶段、缺失事实、剩余时间。结果业务状态、停止状态、原因和事件索引 | 接驳协调器 |
| `/handoff/facts` 消息 | 地图版本、会话、通道、净空、未知、时效、证据 ID | 事实适配器 |
| `/handoff/decision` 与 `/handoff/events` | 建议、理由、所依赖版本与阶段事件，只供查看 | 接驳协调器 |
| `/handoff/profile_ack` | 组件标识、实际配置摘要、批次、地图、应用时间和结果 | 各配置消费者 |
| `/mts/constrained_navigate` 动作 | 目标姿态、观察或移动、行动上下文及约束，反馈及结果包含停止确认 | 现有 MTS 网关 |

复用 `/mts_map/scene`、`/mts_map/status`、`/mts_map/query`、`/mts_map/result`、`/semantic_vision/observations`、`/semantic_memory/query` 与 `/semantic_memory/result`。关联 request_id 和有效版本，快照和传感器分别匹配发布端 QoS。动作异步处理，支持取消、节点断联、迟到结果丢弃和超时恢复。新建 `launch/handoff.launch.py`，默认 mode:=shadow、enable_llm_agent:=false。影子模式没有动作执行路径，不允许它调用普通导航、接触速度接口或授予许可。端到端回放相同事件序列应产生相同决策。

### H06　打通受约束导航和外廓切换

在 `rm_mts_map/rm_mts_map/navigation_gateway.py` 的目标受理、preflight、query、execute、execute_inspection、tick 和 terminal_stop 共享同一任务所有权与约束检查。沿用 `/motion_guard/status`、`/localizer/registration_status`、风险状态、全局代价地图及实际 `/plan`。接驳期间拒绝普通 UI、`/goal_pose`、非授权巡检与旧目标抢占。检查直接 Nav2 请求是否可能复用其他任务的许可，若存在则隔离底层动作入口并验证。严禁将普通远处堵塞的宽限逻辑套到许可撤回或配置不一致。

静止时按“撤销许可→等待实际停稳→核实载荷→新 profile_epoch→应用配置→汇集实际应用回执→重验位置、路径、时效和授权→允许受约束目标”切换。第一版用保守圆形扫掠外廓，静止重配或重启关联组件。检查 `nav_profile.py`、`rm_semantic_navigation/rm_semantic_navigation/risk_node.py` 的缓存、`rm_semantic_navigation/src/semantic_risk_layer.cpp` 的消费状态、全局和局部代价地图、规划器和 MPPI。避免中心掩膜重复膨胀。车体真实旋转和 nav_base_link 不同，检查载件扫掠与观察动作可行性。

控制器停用、反馈缺失、旧批次回执、风险栅格滞后、真实外廓超预报、许可撤回、重新定位及重启未核载时必须阻止发车或触发停止流程。验证物理停止和恢复条件。用隔离仿真录制速度、许可、路径、配置与实际反馈，不能以发送零速代替停止证据。

### H07　补齐语言、混合检索和原始目标

在 `rm_task_agent/rm_task_agent/{planning.py,backend.py,node.py}` 增加独立接驳解析和校验，原 factory_patrol 与 semantic 继续工作。先使用规则解析和金标准工单，再接已有模型后端。保留 submit、evidence、confirm、dispatch 和 cancel 的确认刷新链。把原句要求拆为义务清单，逐项核对计划覆盖、步骤顺序、否定、禁区、工位、物料、授权条件和引用。拒绝漏步骤、伪造证据、额外动作、超时答复和歧义。保存原文片段与绑定出处。

在 `rm_semantic_memory` 加词法、稠密和混合检索接口。先做别名及中文二元组 BM25，再接可用本地多语言向量模型，记录模型名、版本、维度、索引重建和内存开销。候选经排名融合、几何关系和事实回查。强制约束直接按 ID 取全，候选替代不影响权限。现有目录上限 50，新增分页与截断处理，测试规模超过上限的目录。无模型权重时保留词法路径并明确降级，不用随机向量冒充真实检索。经授权才能使用指定云端接口，离线重放和真实调用分别报告。

验收至少包含原三类任务、M-017、改送条款相反的一对命令、同名工位、伪造引用、遗漏步骤和证据过期。增加独立语言评测集，按模板族划分，真实模型与模拟返回分开。

### H08　把完整项目交给使用者操作

扩展 `rm_bnrobot_function/src/nav_client_ui.py` 的 NavigationConsole，保留原功能。新增“备件接驳”页，按“输入任务→生成候选→证据与条件预览→确认→实时进度→签收结果→历史回放”组织。地图区分空载和载件路线、高亮待看通道和禁区。清楚显示模式、许可来源、到期倒计时、当前配置、缺失证据、停稳状态和无法继续的原因。未具备前提时禁用相关按钮，服务端同样校验。人工装载、卸载、接收和签收的模拟按钮仅在模拟器中出现。

提供同功能 CLI 与无界面测试。新增独立 `tools/run_handoff.sh` 和配置文件，复用厂房组合入口，避免启动两个 MTS、Nav2、地图源或网关。旧入口默认行为不变。演示环境独立 ROS 域、Gazebo 端口、运行目录与数据库，禁止默认连接实体设备。自测完整中文流程、取消、重启、迟到回执和离线查历史。

### H09　完成真实传感器驱动的 Gazebo 闭环

新建 `tools/tests/handoff_gazebo.py`。参考 `tools/tests/factory_patrol_gazebo.py` 和 `factory_entrance_gazebo.py` 的隔离、启动、回收与记录机制。保留 survey_depth、clearance_evidence 及必要的原始传感器记录。每次启动前检查域和端口冲突、磁盘、单一 TF 及地图、定位健康、相机、MTS、Nav2 生命周期和守护状态。关闭云代理，先走结构化工单。

首个场景用可控的双通道检修走廊，注册 S、P、A、B、备用路线、观察点和人工装卸区。建立 SDF 世界与单独的静态导航先验，保留一条只有空车能通过的捷径和另一条受临时遮挡影响的载件路径。由独立场景生成器检查两种外廓、起终点、宽度裕量和视野，避免所有结果依赖一厘米阈值。提供遮挡、封控时间和预期现场动作脚本。装卸事件来自可追溯模拟工位，在停稳后改变实际碰撞体或使用验证过的载件模型，更新可见遮挡和适用动力学。仅改导航半径的运行单列为几何验证。

第二个场景复用 v3 的 43 号桶固定布局例子，P=(8.9,−13.6)，A=(17.5,−17.4)，B=(11.625,−13.075)。第三个诊断用例改为 P=(11.625,−13.075)，A=(−0.8,−17.4)，没有 B，变量 X/Y/Z 为 43、44、216 号位置是否腾空。两个例子不能混用端点。转换到 Gazebo 前重验端点姿态、装卸空间、传感器与动态障碍，若不具备条件保留离线用例，另建可执行场景并说明变化。

逐项运行 `acceptance/scenarios.json`。执行侧只收到公开工单、已登记地图、传感器和当时实际发生的回执。仅评估器可读仿真物体状态、隐藏事件脚本、未来状态、理想路径和期望答案。禁止把整份验收清单、真值主题和 evaluator_only 数据提供给决策节点。每种方法独立闭环，固定日志回放仅用于相同视角判断。先自动跑 CLI，再通过真实 Qt 操作跑通一单。旧巡检另测默认配置和覆盖率，不用脚本退出成功代替任务完成。

### H10　实机适配与独立验收

从 H00 就可开始无运动硬件清单与接口设计。核对 `docs/sim_real_parity_20261014.md`、`src/rm_bringup`、`src/can_twist_node`、`src/can_control` 的实际协议。分开仿真与实机配置，明确真实时钟、TF、底盘停止反馈、独立急停、运动许可、定位和接收适配器，禁止把 `rm_bnrobot_sim/src/guarded_planar_move.cpp` 当硬件能力。准备硬件断开的单元测试、带时间戳的脱敏录包回放、接口对照表、人工接管与复位清单。

实机动作须另核实授权、现场监督、防护、载荷限制和停机条件。真实尺寸、安装偏心、视野和制动数据由现场提供。没有这些条件时，继续 H11/H12，明确列出实机待测项，不生成虚拟签到记录。获准后按受控环境的既定试验规范逐项记录静态标定、停止反馈、空载、多阶段和受控交接。实机结果与仿真分开。

### H11　做论文实验，允许出现负结果

实现 `tools/handoff_eval/` 下的任务生成、独立判定、成对运行、指标计算、绘图、复现入口。先固定测试集、盲测布局、调参范围和主对照。保留原演示场景以外的未见布局。原项目三类场地包含办公或工位区、窄门走廊、动态人群。加入临时围挡、上方障碍、接收窗口过期、事后突然关闭和在 P 直接可见的负对照。

- 统一预算、规则、可用传感器和底层控制。比较遇阻重规划、已知双外廓到 P 一次重规划、只在 P 主动复核、固定时效、全查、单位时间熵下降、任务导向主动查边、联合策略、小图精确参考。全信息参考仅供评估。报告对论文方法的适配与差异。
- 分别去掉提前选点、未来有效性、阻断集合选点、多步前瞻。另固定决策器，比较规则、全目录、词法、稠密和混合检索。所有实际闭环保留独立运动保护。
- 主指标为合法按期签收数除以全部有效分配工单数。另报装载后可预见滞留、拒绝、误放行、过期误用、复核代价、全程时间、干预、净空与计算延迟。保留配对原始计数及区间，按布局和任务分组。政策要求正确暂缓可通过功能测试，同时计入业务未完成。按期建议不能算签收。
- 原流程建议的早期检查为同一路线至少 10 次、初期目标 9/10，独立语言样例至少 100 条、结构合格率 95%、意图及约束正确率 90%。作为开发目标单列实测与差距，禁止当作论文充分样本量或用删失败凑数字。没有真实模型时报告独立缺口。
- 生成 `artifacts/handoff/<run_id>/evaluation/` 的任务清单、原始结果、失败分类、统计表、对照图、论文素材与可重算命令。不得捏造性能、优于基线、现场效果或论文录用。

### H12　做成接收者可以复建和演示的交付版本

提供依赖清单、受支持版本、从现有工作区构建与干净复建说明、地图注册工具、配置示例、故障恢复、用户手册、视频或录制命令、脱敏样本、研究报告、论文方法与实验稿。旧规划的结题 PPT 和知识产权技术说明按实测结果整理，不替用户对外提交。检查交付包无 .env、令牌、用户数据、运行数据库或未授权现场图像。

**以下为需要实现的最终命令，不是现有命令。** 在仓库根目录为每个入口提供 `--help`，所有默认入口避免硬件运动。验收脚本参数可扩展，保留这些最小用法。

```bash
bash tools/build_system_ros.sh rm_interfaces rm_mts_map rm_semantic_memory rm_semantic_navigation rm_visual_perception rm_task_agent rm_bnrobot_function rm_handoff
bash tools/run_handoff.sh --mode shadow
bash tools/run_handoff.sh --mode gazebo --scenario depot_two_routes --gui
bash tools/test_handoff.sh --suite unit
bash tools/test_handoff.sh --suite replay
bash tools/test_handoff.sh --suite ros
bash tools/test_handoff.sh --suite gazebo --case G01
bash tools/test_handoff.sh --suite gazebo --all
bash tools/test_handoff.sh --suite legacy
bash tools/test_handoff.sh --suite report
```

长驻启动命令与自动化测试分开运行。自动测试自行创建隔离实例和全新目录，结束后清理自己创建的实例。若需额外编译仿真包或其他依赖，按实际依赖补入构建入口和文档。禁止只有文件存在检查、永远返回 0、使用模拟程序顶替真实传感器闭环。

## 3　每次提交如何验收和续做

每个运行目录包含 `manifest.json`、`commands.log`、`events.jsonl`、`summary.json`、版本和必要原始证据。summary 至少有 `run_id, stage, case_id, mode, input_source, check_status, business_result, stop_confirmed, evidence_paths, failures`。例外是无运动的单测可将停止字段置 null。check_status 取 PASS、FAIL、BLOCKED、NOT_RUN。故障注入预期被正确拒绝时功能检查可以 PASS，但业务结果保留真实拒绝。测试未启动、进程超时和基础设施失败不能归为正确拒绝。

每完成一批更新 `guide/STATUS.md`，写改动文件、命令、运行目录、未验证内容和下一条可执行命令。已有不相关失败先保留基线和差异，再处理与本任务有关的问题。遇到失败给出最小复现、定位、修复、复跑。缺少真实外部输入时，先完成全部不受阻的部分。不要为等待下一批普通工程选择反复请求用户确认。用户中止或当前会话将结束时，用进度表交接。

最终回复用户时分别列出可以直接启动的命令、实际测试结果、已验证的仿真任务、实车状态、论文数据、剩余阻塞及文件路径。明确软件、仿真、硬件和研究结论各自的完成程度。
