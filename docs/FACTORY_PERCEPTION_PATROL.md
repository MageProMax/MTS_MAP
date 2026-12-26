# 六类感知、商品记录与厂房事件巡检

## 启动与客户端操作

```bash
bash tools/start_factory.sh
```

完整原始厂房仍包含火焰、三名往返行人和全部事故散落物。PCD／二维先验仅有固定结构。
默认起点 `(-0.8,-17.4,0)`；等待相机、定位、Nav2 和 MTS 就绪。
客户端“现场影像”使用绿色矩形框、中文类别和置信度显示相机检测结果。每个框只绘制在
图像检测所用的 RGB 原帧上；推理延迟导致视频刷新率可能低于原始相机帧率。
未通过深度／定位校验的二维识别也会显示框，但不会因此自动成为地图中的三维目标；
识别暂停时画面回退到无框的原始视频，不沿用旧框。

客户端可继续使用“多点导航”添加任意多个坐标点；事件巡检选择“厂房事件巡检 · 按区域”，
添加厂房功能区域、调整初始顺序，再点“开始／继续”。应用配置不启动运动。
观察位置来自当前绑定的 MTS 节点，结合实时语义阻塞、连通性和 Nav2 代价筛选；
优先选择区域内部最近的安全观察位置。该模式执行有限区域观察任务，**尚不是全区域覆盖扫描**。

“任务规划”中可输入“先巡检中央物流交叉口，再巡检西侧转运通道”。
现有任务代理检索当前区域证据，生成具体初始计划；必须点击“确认计划”才交给区域巡检代理。
模型不能生成坐标、速度或直接控制机器人。云服务使用本地 `.env` 的私密配置；
启动本身不发起模型请求。`enable_llm_agent:=false` 可关闭云端规划节点，区域巡检仍可使用。

运行闭环：进入区域观察 → 相机发现火源 → MTS 危险区 → 本地事件报告 →
取消受影响的当前目标 → 重排未完成区域 → 经 MTS／Nav2 继续观察。
事件保存在 SQLite 并显示于“事件报告”，支持导出 JSON。
不可达区域会保留失败原因，最终 `PARTIAL`；只有所选区域全部观察完成才是 `SUCCEEDED`。
暂停、取消、急停均取消本代理拥有的目标；解除急停不会自动续跑。
切回按点导航并应用／开始时，客户端先确认旧巡检取消；恢复区域巡检时重新暂停按点执行器，
避免两个任务轮流抢占同一网关。

## 六类识别与数据

默认权重 `src/rm_visual_perception/models/factory_six_class_v1.pt`，
SHA256 `e914987d4c7add36cb87af8fac8daa3c144bb4325eb4d9fb033e2fcdb354fdaa`。
类别为 `fire/person/goods/drum/pallet/board`。推理使用现有 `.venv-vision`，默认 CPU。
运行时仅输入真实渲染 RGB、注册深度、相机标定及观测时刻 TF；不读取仿真对象名称或坐标。

标注数据在 `artifacts/factory_perception/dataset_v1/`：420 张实际 Gazebo RGB 图，
同时保存真实深度、实例掩码、YOLO 框和可复查的标注来源。
离线标注使用作者场景几何与渲染深度检查可见性，不用模型预测作为标签。
训练／验证／测试为 294／42／84 个独立随机视角，图片哈希跨划分无重复。
这仍是同一厂房与资产的视角留出，不能视为真实世界或陌生场景评测。
托盘及其载货作为一组，掉落木板堆作为一组；固定货架中的箱体也可被视觉分类为 goods，
位于先验占据位置的物品不会重复生成新增障碍风险。

YOLO11n 训练 35 轮；仅在验证集选择置信度 0.5，随后锁定权重与阈值评测测试集。
测试 mAP@0.5 **0.8510**，mAP@0.5:0.95 **0.7241**。
以下按帧内框统计，IoU≥0.5 且类别正确才计 TP，不是独立物体总数。

| 类别 | TP | 误检 FP | 漏检 FN | 精确率 | 召回率 |
|---|---:|---:|---:|---:|---:|
| 火焰 | 11 | 1 | 5 | 91.7% | 68.8% |
| 行人 | 12 | 2 | 5 | 85.7% | 70.6% |
| 纸箱商品 | 348 | 54 | 70 | 86.6% | 83.3% |
| 桶 | 122 | 5 | 23 | 96.1% | 84.1% |
| 托盘 | 53 | 3 | 12 | 94.6% | 81.5% |
| 木板 | 19 | 2 | 7 | 90.5% | 73.1% |
| 合计 | 565 | 67 | 122 | 89.4% | 82.2% |

完整评测为 [evaluation_v1.json](../artifacts/factory_perception/evaluation_v1.json)，
误检／漏检示例为 [errors_contact.jpg](../artifacts/factory_perception/error_review/errors_contact.jpg)。
小尺寸、遮挡和拥挤货架仍有明显漏检；例如测试集 9 个小托盘框全部漏检。
错误示例只用于评审，没有据此调整测试阈值。置信度不是校准后的概率，
上述框检测指标也不代表 3D 定位精度或完整导航成功率。

复现工具 `tools/factory_dataset/{capture,review,train,evaluate,error_review}.py`。
训练参数、权重、日志在 `artifacts/factory_perception/model_cpu_v1/`。

## 记录生命周期与物理避障

行人保留短时轨迹并估计速度，超过约 0.15 m/s 标为移动；静止人员不会变成商品。
商品、桶、托盘、木板经两帧确认后，离开视野仍保留最后占据记录。
客户端显示“记录 · 待复查”；`knowledge_asserted_at` 表示当前地图仍持有记录，
不改变实际 `observed_at`，不冒充当前视觉发现。

清除必须再次看到保存的物体表面：真实注册深度至少覆盖 70% 且不少于 6 个原表面采样，
每条有效射线均看到更远表面，连续三次观测间隔≥0.15 s、总跨度≥0.4 s。
保存样本会剔除检测框中远处背景簇。遮挡、无效深度、缺少检测、离开视野、换来源实例
均不能当作空地证据。风险网格同步保留／清除这些物品。

厂房启动默认 `incident_object_policy:=lidar`：纸箱、桶、托盘、木板保留语义记录，
新增物品风险为 0.55，提供软绕行代价，不用估计圆形范围直接封闭 MTS 通道。
雷达观测到的实体仍在 Nav2 中标记硬障碍并按射线清除；火源与行人仍为语义硬禁区。
可显式传 `incident_object_policy:=hard` 恢复旧的散落物硬禁行策略，但密集场景可能因此堵路。

雷达障碍层是独立机制：使用实际点云回波进行标记和射线清除，不因相机丢检而直接清空。
火源按独立危险区锁存，需要显式解除。所有类别半径与火源地面投影仍是配置／形状估计，
不是测得的火灾传播范围；火源地面投影假设 z=0。

## 结构先验定位

移除事故散落物后，大面积地面仍可能掩盖非结构回波造成的错误配准。
厂房配置在初始／LIO 预测位姿处筛选注册源点：map 高度≥0.20 m、到固定先验≤0.18 m，
至少 100 点且占离地点的 10%。实际 GICP 的内点门槛仍为所选结构点的 0.5；
粗／精对应距离仍为 0.35／0.18 m，跟踪跳变限制仍为 0.30 m／10°。
默认用最近 0.5 秒点云；仅当结构支持不足时，再用最多 1 秒、经 LIO 运动补偿的历史点云
重试一次。100 点／10% 结构支持、法向可观测性、内点比例和跳变门槛仍全部适用。
重试仍不满足就拒绝校正。
在缺少约束的长直通道中，根据匹配表面法向检查平面位置／航向的可观测性，
弱约束方向保留当前 LIO 预测，避免 ICP 沿通道滑移。
`/localizer/registration_status` 公布 `static_source_points/static_source_fraction/planar_observable_rank`、
具体失败 `reason` 和本次使用的时间窗 `accumulation_used_s`；告警日志也输出这些诊断信息。
这依赖接近正确的初值，不能替代未知起点的全局重定位；地面仍完整保留在 PCD 文件里。
厂房 MTS 网关要求最近 5 秒内至少有一次成功配准：若持续失败，则撤销运动许可、停止当前
Nav2 目标并等待恢复；恢复后重新检查路径再继续。客户端会显示定位配准异常。
保护只覆盖从该 MTS 网关下发的导航，且不能发现每一种错误的成功配准；当现场发现定位飘移、
触墙或异常接近障碍时，应停止任务并检查定位，不能把此机制视为碰撞绝对不会发生的证明。

## 验证入口

```bash
# 单元测试（分开运行，避免旧测试同名模块冲突）
bash tools/run_system_ros.sh /usr/bin/python3 -m pytest -q \
  src/rm_mts_map/test src/rm_visual_perception/test src/rm_semantic_memory/test
bash tools/run_system_ros.sh /usr/bin/python3 -m pytest -q src/rm_task_agent/test

# 真实 Qt 与 ROS 接口；模型、动作服务为明确测试替身，不产生实际运动
ROS_DOMAIN_ID=197 bash tools/run_system_ros.sh env QT_QPA_PLATFORM=offscreen \
  /usr/bin/python3 tools/tests/factory_patrol_contract.py --ui

# 实际渲染的可移除道具、真实检测器和 MTS／风险层；使用标定测试相机
ROS_DOMAIN_ID=199 bash tools/run_system_ros.sh \
  /usr/bin/python3 tools/tests/factory_memory_gazebo.py

# 原始完整厂房、真实 Qt／区域代理／MTS／Nav2，不注入检测或动作替身
ROS_DOMAIN_ID=198 bash tools/run_system_ros.sh env QT_QPA_PLATFORM=offscreen \
  /usr/bin/python3 tools/tests/factory_patrol_gazebo.py

# 原始厂房中的靠墙点导航，记录真值定位误差和先验地图固定障碍距离
ROS_DOMAIN_ID=198 bash tools/run_system_ros.sh env QT_QPA_PLATFORM=offscreen \
  /usr/bin/python3 tools/tests/factory_patrol_gazebo.py --case wall --output /tmp/factory_wall_check
```

实际记录存于 `artifacts/factory_perception/live_memory/`、`live_patrol/`；
失败试跑保留在 `*_trial*`，不能用接口替身通过代替真实相机／运动验证。
脚本需要空闲 ROS 域和独立 Gazebo 端口，结束时清理自身进程。
完整导航测试需要新的 SQLite 文件，重复运行用 `--output /tmp/factory_validation_新编号` 保存新结果。
