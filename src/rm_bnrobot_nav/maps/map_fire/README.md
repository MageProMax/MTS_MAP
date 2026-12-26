## 结构先验与在线 MTS 导航（2026-10-28）

先验现为 v3：只保留墙体、门框、立柱、固定货架、四组大件固定货物，以及固定坡道/平台/台阶。
桶、托盘、散落纸箱、木板、斜靠板和小件货物均由导航时的实时观测处理。
公开仓库保留启动所需 v3 地图，历史运行记录及备份未上传。

完整场景、在线感知和客户端 MTS 导航请使用：

```bash
cd . 
ROS_DOMAIN_ID=0 bash tools/run_system_ros.sh ros2 launch \
  ./src/rm_bnrobot_nav/maps/map_fire/navigation_mts.launch.py
```

客户端任意多点通过 `/mts/navigate_to_pose` 进入 MTS 网关：连通性检查、
Nav2 候选路径校验、执行时版本/动态障碍校验，最后由 Nav2 控制运动。
未配置视觉虚拟环境时使用厂房专用颜色与轮廓检测器。按[安装说明](../../../../README.md)可启用六类 YOLO，识别火焰、行人、纸箱商品、桶、托盘、木板。
火源危险区离开视野后保留，直到显式解除；行人短时过期；四类商品保留占据记录，
直到重新看到原位置并取得连续三次有效深度空地证据才清除。原始观测时间不续期。
客户端新增“厂房事件巡检 · 按区域”和“任务规划／事件报告”页面；区域任务通过同一 MTS 网关执行，
发现火源后报告、调整剩余区域顺序并继续。训练和评测仅覆盖同一仿真厂房，
不代表真实厂房泛化能力。详见 [六类感知与事件巡检](../../../../docs/FACTORY_PERCEPTION_PATROL.md)。
操作与验证见 [在线导航说明](../../../../docs/MTS_ONLINE_FACTORY.md)。

### 区域覆盖巡检

“任务规划”调用真实 DeepSeek 确定区域和初始顺序，坐标及观察朝向由本地 MTS 覆盖执行器生成。默认以区域固定自由格的 0.25 m、1.0 m 两个高度统计实际 RGB-D 覆盖，达到 95% 才完成；最多 64 次补看后仍不达标则返回部分完成及具体遗漏原因。无效深度、遮挡和路径经过不能代替覆盖证据。

客户端“巡检覆盖”显示进度和遗漏原因，“入口状态”显示真实深度支持的开放、门关闭几何推断、杂物阻塞或未知。直接选择区域开始和普通点导航不调用 DeepSeek。定位失败先确认停稳，再尝试原地图上的有界恢复；急停或取消不自动续跑。

实现定义与实景验收状态见[根 README](../../../../README.md)及[实施跟踪](../../../../docs/FACTORY_COVERAGE_IMPLEMENTATION.md)。当前尚未宣布全部实景验收完成。

厂房默认散落物策略为 `incident_object_policy:=lidar`：纸箱、桶、托盘和木板保留语义记录并提供
软绕行代价，实体硬避障由雷达负责；火源和行人仍保持语义硬禁区。
定位结构点不足时增加一次最多 1 秒的运动补偿历史点云配准尝试，原有门槛和停车保护保留。

下文 `navigation_test.launch.py` 是保留的无 MTS 对照入口，其中关于
“未新增火灾视觉能力”“语义风险层关闭”的说明仅适用于该对照入口。

# map_fire 清理后地图

## 导航新增障碍物测试

建图采用清理后的静态环境；导航运行采用完整原始场景。
`map.yaml` / `map.pcd` 保持无行人、无火灾禁行区、无散落纸箱，
`navigation_scene/navigation_lab_dynamic/` 从原压缩包提取完整 world 和原始模型资源，
包含三名行人、两处火焰及全部散落纸箱。完整场景文件保持原样，
哈希和资源检查见 `navigation_scene/source_checks.json`。

关闭旧仿真后，在终端运行：

```bash
cd . 
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch ./src/rm_bnrobot_nav/maps/map_fire/navigation_test.launch.py
```

启动文件自动加载完整场景、清理后的二维地图与 PCD、Gazebo、RViz、导航界面，
启用 `patrol_mode:=formal` 与正式决策节点，加载本地图的 `patrol_formal.yaml`。
客户端默认选择“多点导航 · 按列表执行”，支持任意正整数个目标点、任意有效点名，
按列表顺序执行，默认不循环。可添加、删除、调整顺序，选中一行后双击地图填写坐标，
点击开始自动应用并执行。正式决策服务仍可用；多点模式不接收其目标覆盖列表。
也可切换手动导航后在地图双击选点，点击开始执行单个目标。
启动链不包含 MTS。行人控制器使用 ROS 对应的系统 Python，随启动立即启动；
Gazebo 服务超时导致退出时，3 秒后自动重试，使行人往返运动。
不发布旧场景语义真值，也不加载火灾 keepout 掩膜。
使用独立的 `nav2_params_no_mts.yaml`，关闭全局和局部 costmap 的语义风险层，
避免没有 `/semantic_risk/grid` 发布者时 costmap 一直未就绪、规划器一直等待。
此配置不关闭激光障碍层，也不放宽 ICP 的 0.3 米跳变保护。
2026-10-27 隔离 Nav2 规划回归：无风险网格发布者时，旧配置 3 秒内未返回路径；
新配置返回成功路径（38 个位姿）。回归使用真实 planner_server、静态地图、
合成扫描和固定 TF，不等同于完整 Gazebo 导航实跑。
测试入口：`tools/tests/map_fire_planner_readiness.py`（需指定独立 ROS_DOMAIN_ID）。
全局、局部 costmap 均以 10 Hz 更新与发布，障碍层直接订阅 `/fastlio2/body_cloud`。
标记源使用 0.05–1.55 米高度的实际点；清除源使用 -0.15–5 米的实际回波，
包括地面及更高的背景回波，补充原 0.10–0.50 米二维切片缺少的清除方向。
两种源均使用 `livox_frame` 的实际传感器原点、零观测历史缓存；
标记距离 5 米，清除距离 8 米。未收到回波的方向不会生成虚构的清除射线。
`observation_persistence: 0.0` 表示仅使用最新观测，不是障碍栅格自动到期时间；
旧栅格仍需实际回波射线经过才能清除，遮挡区域可能保留占据。
2026-10-27 隔离真实 Nav2 障碍层回归：低高度切片缺少背景回波时，旧配置
3 秒后仍残留；新配置收到完整点云背景回波后约 0.13 秒清除旧位置，
新位置障碍、低矮箱体和静态墙均保留。该延迟为合成数据测试值，
实际仿真还受传感器频率、可见性、TF 和实时率影响。
回归脚本：`tools/tests/dynamic_obstacle_refresh.py`（指定独立 ROS_DOMAIN_ID）。

雷达近身假障碍修复：`LivoxOdeMultiRayShape::Init()` 曾只写入局部量程变量，
未初始化 Gazebo 基类的私有量程，基类仍使用 0/1000 米默认值。
实际射线从 0.1 米开始，`GetRange()` 却未补回该最小量程，测距因此少 0.1 米。
在 S0 空地复现时，前方约 0.63 米的地面被抬高至 0.05–0.06 米，
产生了 13 个近身致命栅格，并经膨胀延伸至车前；二维 `/scan` 本身未出现该近障碍。
已修复为调用基类初始化量程，同时跳过默认角度网格分配，仅保留 CSV 扫描射线。
保持 0.05 米标记下限和现有盲区，保留低矮箱体检测。
修改雷达动态库后须重启 Gazebo 才能生效；源地图采用几何重建，无需重新生成。
隔离仿真前后点云与代价地图记录在 `artifacts/map_fire_validation/near_cloud_20261027/`。
回归入口：`tools/tests/livox_ground_geometry_smoke.py`，需提供独立 ROS_DOMAIN_ID
及非默认端口的 GAZEBO_MASTER_URI。

RViz 中观察激光点、局部/全局 costmap 和路径变化，以判断新增障碍的感知与绕行。
多点预设使用 H0、H1、G4 坐标，可任意增删；正式决策预设仍为 S0、H0、H1、G4。

注意：原场景火焰、烟雾及警示标记只有视觉对象，没有实体碰撞体。
行人与纸箱可测试激光障碍感知和避障；火焰需接入视觉检测及语义风险层后才能
测试火灾识别和危险区域避让。本启动文件未新增火灾视觉识别能力。
行人运动已通过独立 Gazebo Classic 实测：约 3 秒仿真时间内三人分别位移
1.82、1.54、1.68 米，结果见工作空间 `artifacts/map_fire_validation/people_result.json`。
人物只有整体平移/转向，没有摆腿步态动画；仿真暂停时行人也暂停。
该段为早期无 MTS 对照记录；当前 MTS 完整实跑见顶部链接及新版在线验收目录。

## 失火厂房 MTS 情景分区

当前组合入口 `navigation_mts.launch.py` 默认加载 `mts/bundle_factory_v3`：
18 个厂房功能区域、505 节点、919 边。区域名称与边界依据见
[`mts/FACTORY_REGIONS.md`](mts/FACTORY_REGIONS.md)，中文预览为
[`mts/factory_regions_v3.png`](mts/factory_regions_v3.png)。
纸箱解释为事故中散落的商品，仍作为在线变化，不修改固定功能区域边界。

## 地图文件

来源：`<local>/navigation_lab_dynamic_ros2_humble(1).zip`。
采用压缩包内场景几何重建，未执行包内脚本；这是几何参考地图，非机器人实跑 SLAM 图。

当前先验移除三名行人、两处火焰及烟雾/警示装饰、火灾禁行掩膜，
并移除全部事故散落物（共 251 个碰撞基元）：76 组小纸箱及叠箱、72 个散落桶、
19 组托盘/托盘货物、掉落木板、支撑箱和斜靠板，以及原有三只小桶、两件低矮路障、
一件小货物。保留的 66 个静态基元包括建筑墙体/门口、立柱、固定货架和固定装卸结构；
货物只保留原有 Freight_0..3 四组固定大件，底面面积门槛为 1 m²。随机托盘货物即使较大也不列入先验。
Gazebo 的 static=true 仅表示仿真物理设置，不作为先验分类依据。

- `map.yaml` / `map.pgm`：Nav2 二维占据图，800×800，0.05 米/格，40×40 米。
- `map.png`：地图预览。
- `map.pcd`：三维定位参考点云，2,287,198 点，含 intensity 和法线，表面采样间距 0.05 米。
- `pcd_preview.png`：全场景三维点云预览（仅显示地面上方结构，PCD 本身保留地面）。
- `scene/`：清理后的 Classic / Fortress world、静态模型及坡道资源。
- `metadata.json`：源文件哈希、移除与保留实体、地图参数及连通性结果。
- `validation.json`：文件与 ROS 加载验证结果。
- `coverage.json`：全部 67 个静态基元（含地面）的点云表面覆盖核对结果，以及二维地图边界与自由空间检查。
- `rebuild.py`：可重复生成脚本，依赖工作空间 `tools/rebuild_custom_room_maps.py` 的表面采样函数。

坐标与源 Gazebo world 一致：米制，Z 向上，二维图左下角原点 `[-20, -20, 0]`。
二维图沿用源场景的低障碍和地形投影规则：底面高于 0.6 米的箱形结构不投影，
坡道、台阶及低障碍保留占据。PCD 包含地面、立体表面和上方结构。
门扇沿用源图的动态处理方式，不写入静态地图/点云；world 中保留默认开启的两扇门。
此目录不包含火灾禁行掩膜，使用时加载 `map.yaml`。

验证：二维占据与保留几何逐格一致，PCD 中核对全部 67 个固定基元表面，
并检查移除物原来的 251 个三维体积，确认没有遗留相应点云（与固定结构相交部分除外）。
相对上一版额外释放 20,139 个占据栅格，四周外墙完整，坐标、分辨率与原点不变。
完整导航场景及行人控制脚本的哈希逐项保持原值。MTS 新绑定匹配当前 PCD 和二维图，
仍采用 0.45 m 半径、0.05 m 不确定度，18 个功能区域完整覆盖自由栅格。
离线验证脚本：`tools/tests/map_fire_structural_prior_test.py`；报告为 `coverage.json` 和
`mts/factory_v3_validation.json`。在线验收记录在 `artifacts/structural_prior_20261028/`。

在工作空间根目录重新生成：

```bash
bash tools/run_system_ros.sh /usr/bin/python3 src/rm_bnrobot_nav/maps/map_fire/rebuild.py
```

清理后的场景入口为 `scene/navigation_classic.world` 或
`scene/navigation_fortress.world`；坡道使用当前目录的绝对文件 URI，
如迁移工作空间，应重新运行生成脚本以更新路径。
