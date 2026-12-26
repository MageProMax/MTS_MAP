# 失火厂房：在线感知与 MTS 客户端导航

当前入口将清洁的 PCD/二维地图与完整动态场景一起加载。场景仍有火焰、
往返行人和散落商品；这些对象不写入静态底图。

2026-10-28 更新：默认检测器已切换为训练后的六类 YOLO，新增商品长期记录、
深度空地清除、区域事件巡检和客户端计划确认／报告。
当前数据、评测与操作见 [六类感知与事件巡检](FACTORY_PERCEPTION_PATROL.md)。
本页下方的三类检测验收属于早期基线记录。

当前为结构先验 v3：保留墙体、门口、立柱、固定货架、四组大件固定货物及固定地形设施。
所有散落纸箱、桶、托盘、木板、斜靠板及小件货物均从 PCD 与二维先验移除，
导航仍加载完整原始场景。默认 MTS 包为 `bundle_factory_v3`，地图身份为
`map_fire_factory_v3`。旧数据已备份，版本间的 PCD/度量图/语义绑定不能混用。

## 启动和操作

```bash
cd . 
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 launch \
  ./src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py
```

启动前关闭同一 ROS 域中旧的导航仿真。等待定位、Nav2 和 MTS 就绪，通常需要
约 45–60 秒。客户端选择“多点导航 · 按列表执行”，添加或修改任意数量的点，
然后点击“开始 / 继续”。不要求 recovery / occupy / attack / defend 四种点名。
“应用配置”只应用并暂停；“开始”才执行。暂停、取消和急停继续使用现有按钮。

默认起点为 `(-0.8,-17.4,0)`。地图坐标单位米。目标需要位于有机器人净空的
自由空间；两个北侧小房间保持不可达，不通过缩小包络强行放行。

本入口已包含全部在线节点，不要再额外启动旧 `mts_system.launch.py` 或第二套
语义执行器。`navigation_test.launch.py` 仍是无 MTS 的对照入口。

## 数据与执行流程

| 环节 | 实际输入与行为 |
|---|---|
| 相机 | 480×360、10 Hz RGB-D；RGB/深度获取时间差 ≤30 ms；缓存独立 CameraInfo |
| 视觉 | 默认六类 YOLO；RGB 检测框结合注册深度和观测时刻 TF 投影到 map；旧 `factory_rgbd` 仍可显式选择对照 |
| MTS 在线层 | 两帧确认、连续目标关联、区域归属、动态阻塞掩码与图边可用状态 |
| 火源 | 用火焰底部像素与地面平面求交定位；2 m 配置危险半径；离开视野后保留，直到显式确认解除 |
| 行人 | 原始观测有效期 1 秒，估计移动／暂时静止状态；失去新观测后过期 |
| 商品／桶／托盘／木板 | 两帧确认后离视野保留记录；三次实际深度空地观测才清除；原 observed_at 不续期 |
| 语义风险 | `/mts_map/scene` → 语义记忆/风险网格 → 全局和局部代价地图 |
| 客户端目标 | 实际 C++ 客户端的 action_name 配置为 `/mts/navigate_to_pose` |
| 预检 | MTS start→goal 拓扑连通性 → Nav2 规划 → 完整候选路径 MTS 栅格校验 |
| 执行 | Nav2 运动；网关监护感知、风险、地图版本、源实例、动态修订号与剩余路径 |
| 阻塞/中断 | 撤销运动许可并取消后端目标；等待恢复后重新预检和规划；取消或换图终止当前任务 |

MTS 静态版本不随行人运动变化，动态变化单独发布 `dynamic_revision`。
已在先验占据格上的商品记录标注 `prior_geometry_present`，避免重复当成新增散落物膨胀。
物体颜色、二维框、深度、观测 TF、时间戳及检测器来源均保留；运行时不读取
Gazebo 模型坐标、对象名称、运动路径或预先写死的火源坐标。

对于行人/商品，深度表面点与估计中心分开保存；箱体中心使用图像宽度的形状
估计，记录 `center_offset_source`，不把该偏移声称为直接测得的深度。
远处新障碍出现时，只有接下来 2 米路径仍通过 MTS 才给 Nav2 最长 2 秒更新
完整路径；近处校验失败立即停车。新生成的 Nav2 路径也重新校验。

当前默认检测器训练于所给风格化仿真场景，分数不是校准后的概率。
风险半径来自类别配置，不是测得的真实危险传播范围。火源锁存属于当前运行实例；
重启后重新根据观测建立，历史记录不会冒充当前摄像头证据。火源地面定位假设地面 z=0，
存在遮挡和视野限制。当前结果不代表真实厂房中的通用视觉识别精度。颜色相近的固定物体仍可能造成
行人/商品误检；下文历史验收仅验证链路与到达。新模型的独立留出评测见顶部链接。

Nav2 使用圆形包络和四连通 SmacPlanner2D；禁止未知区通行，关闭路径平滑。
静态 MTS 中心可通行掩码与在线危险包络作为最后一层写入代价图，避免再次膨胀
已经包含机器人包络的约束。硬约束仍使用 0.45 m 半径、0.05 m 不确定度和栅格裕量；
硬边界外 0.35 m 为非致命软代价，只引导路径留出余量。PCD 与二维图共用更新后的结构先验。
车体视线跟随实际路径前方，转向期间暂停过大的侧向运动。

结构先验有意省略现场杂物，厂房配置将 GICP 粗/精匹配距离收紧至 0.35/0.18 m，
以给定仿真起点为初值，减少未建图杂物对固定结构匹配的干扰。
最小内点比例仍为 0.5，跟踪跳变保护仍为 0.30 m / 10°；没有放宽接受门槛。
当前厂房配置另按预测位姿筛选离地面且接近固定先验的源点，减少散落物误配准；
点数／占比支持门槛与测量字段见新版六类巡检说明。

## 查看运行状态

```bash
cd . 
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 topic echo /mts_map/status --once
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 topic echo /semantic_vision/status --once
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 topic echo /mts_navigation/status --once
```

MTS 状态应包含 `ready=true`、`online_semantics_enabled=true`。
视觉状态包含处理帧数、输入计数、检测数、被拒绝的深度原因及实际观测年龄。
客户端会显示 MTS 拓扑预检、路径校验、监护导航、障碍等待及重规划状态。
RViz 的 `MTS Map` 显示固定区域/拓扑，`MTS Online Objects` 显示在线目标和危险区。

直接提交单点的检查入口为：

```bash
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 action send_goal \
  /mts/navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 1.0}, orientation: {w: 1.0}}}}' --feedback
```

`/navigate_to_pose` 保留为 Nav2 后端接口；需要 MTS 检查时使用上面的 `/mts/` 入口。
RViz 发布的 `/goal_pose` 也由网关转入该检查入口。

## 验证入口与已有记录

验证脚本使用独立 ROS 域和 Gazebo 端口，结束时清理自身进程。

```bash
# 单元测试：几何、在线生命周期、证据时效与风险配置
bash tools/run_system_ros.sh /usr/bin/python3 -m pytest -q \
  src/rm_mts_map/test src/rm_visual_perception/test src/rm_semantic_memory/test

# ROS 接口契约：显式测试替身，验证失败/恢复/取消行为
ROS_DOMAIN_ID=191 bash tools/run_system_ros.sh /usr/bin/python3 tools/tests/mts_gateway_contract.py

# 真实 MTS/风险节点：掩码一致性、时效、软余量和感知中断
ROS_DOMAIN_ID=193 bash tools/run_system_ros.sh /usr/bin/python3 tools/tests/mts_center_risk_contract.py

# 完整 Gazebo：桌面客户端相同服务，实际两点往返
ROS_DOMAIN_ID=188 bash tools/run_system_ros.sh /usr/bin/python3 \
  tools/tests/map_fire_online_e2e.py --case south --client --seconds 240

# 完整 Gazebo：从火源南侧绕行到北侧
ROS_DOMAIN_ID=188 bash tools/run_system_ros.sh /usr/bin/python3 \
  tools/tests/map_fire_online_e2e.py --case fire --seconds 240

# 从默认起点执行默认整组巡检点
ROS_DOMAIN_ID=188 bash tools/run_system_ros.sh /usr/bin/python3 \
  tools/tests/map_fire_online_e2e.py --case factory --client --seconds 600
```

记录位于 `artifacts/mts_online/`：每个实际仿真目录有 result.json、
observations.json、queries.json、相机画面和 launch.log。
`gateway_contract.json` 仅代表接口替身测试，不冒充实际感知或运动结果。

已完成的实际测试包括客户端 `(-0.8,-17.4) → (1,-11) → (-0.8,-16.5)` 两点往返，
以及 `(0,1) → (0,8.8)` 绕火到达。两点往返两个动作均成功；绕火最终误差
约 0.11 m，轨迹到场景 F2 火源中心的最小距离约 3.15 m（定位坐标下的评估值）。
这些验证过程没有用仿真真值代替运行时感知输入。


历史 v2 完整场景验收（2026-10-28，先验收紧前）：从默认 `(-0.8,-17.4,0)` 起步，经真实客户端
配置/开始服务依次执行 `(0,1) → (0,8.8) → (-12.5,-4.1)`，三个目标全部成功并停稳。
总耗时约 188 秒（含启动），3 次拓扑预检、215 次路径校验，没有停车重规划。
最终位置误差约 0.11 m；实际相机处理观测年龄中位数约 0.195 秒。
火灾、行人和商品三类均有在线观测，两处火源进入 MTS 后保留危险区。
报告：[final_validation.json](../artifacts/mts_online/final_validation.json)，
轨迹：[factory_trajectory.png](../artifacts/mts_online/factory_trajectory.png)。
90 项单元测试、网关接口契约、MTS/风险一致性和离屏客户端操作测试均通过。
观测计数按帧累计，不能解读为独立物体数量；轨迹与距离来自定位坐标。


## 结构先验 v3 验证

```bash
bash tools/run_system_ros.sh /usr/bin/python3 tools/tests/map_fire_structural_prior_test.py
ROS_DOMAIN_ID=195 bash tools/run_system_ros.sh /usr/bin/python3 \
  tools/tests/map_fire_online_e2e.py --case factory --client --seconds 300 \
  --output artifacts/structural_prior_20261028/live_factory
```

几何检查覆盖二维逐格投影、67 个固定基元（含地面）的 PCD 表面、移除物的 251 个三维体积、
完整导航场景哈希不变，以及新 MTS 绑定和分区覆盖。先验占据从 80,383 格减少为 60,244 格；
新增的 20,139 格自由空间仅表示先验无固定障碍，实际是否可通过由在线障碍层与 MTS 校验。
对比图：[prior_comparison.png](../artifacts/structural_prior_20261028/prior_comparison.png)。

最终结构先验 v3 实跑（2026-10-28）：默认起点出发，客户端按 `(0,1) → (0,8.8) → (-12.5,-4.1)`
完成三个目标，约 219 秒（含启动）。火源、行人、商品三类均有真实相机观测，
共 235 次路径校验。收紧匹配距离后 489 次定位更新全部接受；只读仿真真值评估的
最大定位位置差约 0.192 m，末尾约 0.006 m。该差值表示定位与仿真位姿的一致性，
不等同于到目标的距离；末尾到最后目标约 0.157 m，满足本轮导航到达条件。
真值仅用于测试评估，没有输入感知或定位。
报告：[final_validation.json](../artifacts/structural_prior_20261028/final_validation.json)，
原始实跑：[live_factory_final/result.json](../artifacts/structural_prior_20261028/live_factory_final/result.json)。
