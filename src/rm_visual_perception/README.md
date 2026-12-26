# RGB-D 视觉观测与 YOLO 接入

2026-10-28：失火厂房新增 `factory_rgbd` 场景专用颜色/形状检测器，识别火焰、
行人和商品，并通过 MTS 在线层接入记忆、风险代价地图和客户端导航检查。
完整入口见项目 `docs/MTS_ONLINE_FACTORY.md`。下文保留原 HOG/YOLO 对照流程的说明。

保留 `rm_semantic_navigation` 独立任务层，不接入旧决策层。
默认回退检测器为 OpenCV HOG；现已新增 **YOLO11n 多类别后端**，使用独立 Python 环境和本地权重。
YOLO 启动方式、实际评测及失败样例见 [YOLO 接入与评测](YOLO_EVALUATION.md)。尚无 VLM。
HOG 仅识别 person，分数为 SVM margin；YOLO 输出也不能当作经过校准的准确概率。

链路：同步 RGB/深度、缓存双方 camera_info → 图像检测 → 中央 ROI 有效深度中位数
→ 相机内参反投影 → 图像时间的 optical→map TF → 视觉实体 → 混合场景 → 时空记忆。

## 分阶段替换，不把真值伪装成视觉

- `/semantic_vision/observations`：只有图像检测的实体，含来源、原始观测时间、TTL、检测框、原始检测分数与变换。
- `/semantic_scene/current`：保留对齐后的**人工静态区域**；完全剔除 Gazebo 真值实体与虚拟动态人群，实体仅来自新鲜视觉观测。
- 没检测到人输出空实体；缺失深度/TF、时间不同步则 unavailable，绝不使用真值补齐。
- 记忆输入通过 `scene_topic` 显式选择；默认仍使用旧真值话题，便于回滚。
- 合并不会给旧实体“续命”：TTL 从图像时间计算，不从合并消息时间计算。
- 静态区域仍依赖现有人工配置与 Gazebo 对齐源，**尚未完全去除真值依赖**。
- 单帧 ID 不是跨帧跟踪；离开视野即不再返回当前实体，历史观测仍可查询。
- 当前任务层只接受静态区域，不能执行“去行人那里”，视觉风险也尚未写入 Nav2 costmap。

## 构建与运行

```bash
cd . 
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select rm_visual_perception rm_semantic_memory --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

按根 README 启动新扫描地图的 Gazebo 导航（启用相机和语义对齐），再新开终端：

```bash
ros2 launch rm_visual_perception visual.launch.py
```

停止旧的记忆节点，只运行**一份**新输入的记忆节点，建议新数据库隔离对照实验：

```bash
ros2 launch rm_semantic_memory memory.launch.py \
  scene_topic:=/semantic_scene/current \
  db_path:=/tmp/visual_semantic_memory.sqlite3
```

已有独立任务节点的启动方式不变：

```bash
ros2 launch rm_semantic_navigation navigation.launch.py
```

诊断：

```bash
ros2 topic echo /semantic_vision/status
ros2 topic echo /semantic_scene/status
ros2 topic echo /semantic_vision/observations
```

先在另一终端订阅 `/semantic_memory/result`，再查询视觉行人（没有检测就没有结果）：

```bash
ros2 topic pub --once /semantic_memory/query std_msgs/msg/String \
  '{data: "{\"request_id\":\"vision-1\",\"map_id\":\"custom_room_v1\",\"kind\":\"entity\",\"text\":\"行人\"}"}'
```

恢复旧模式：停止视觉模式的记忆节点，按原命令运行 `memory.launch.py`，默认仍订阅真值。
切换记忆来源会建立新 session，执行中的语义任务将请求取消；请先结束任务再切换。

## 输入与安全边界

- RGB、深度、两组内参要求同 optical frame、同尺寸、内参一致、无畸变；
  两幅图像获取时间差不超过 30 ms，未变化的 CameraInfo 可独立缓存。
  这适用于当前 Gazebo 对齐相机，实机必须先做深度对齐/去畸变，不能仅改 frame 名称。
- 支持 rgb8/bgr8、32FC1（米）/16UC1（毫米），处理行填充与大小端。
- 深度有效范围 0.15–10 m，中央区域至少 16 有效像素且占比 ≥50%，IQR ≤0.6 m。
- 发布速率最多约 2 Hz，视觉 TTL 1 秒；TF 使用图像时间，不使用“最新 TF”冒充同步变换。
- 三维点是可见表面近似，非精确人体中心；risk=.85 与 radius=.4 是配置先验，不是实测属性。
- 空检测不证明无人；HOG 对渲染人物、遮挡、坐姿、小目标可能漏检，也可能误检。
- 不改变底层避障，不提供视觉急停；没有物体目标导航、稳定跟踪、VLM、语义区域自动识别。

YOLO11n 已接入，保留三维投影、来源/TTL、记忆与任务接口。当前节点不自动下载权重。
现有场景出现局部桌面被识别成飞机的误检，过滤前报告已保留；类别白名单只限制记忆输入，不能证明识别可靠。

## 测试与已获得的结果（2026-09-29）

```bash
cd . 
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH=$PWD/src/rm_visual_perception /usr/bin/python3 -m unittest discover \
  -s src/rm_visual_perception/test -p 'test_*.py' -v
ROS_DOMAIN_ID=81 /usr/bin/python3 src/rm_visual_perception/test/ros_fixture.py
```

- 视觉核心 8 项单测通过；记忆 15 项和已有语义导航接口回归通过。
- ROS 测试正例使用**检测框桩**，验证 RGB-D → 指定时刻 TF → map=(1,2,5) → 场景 → 记忆查询，
  不能当作实际人物识别成功。空图分支使用真实 HOG；同时验证无效深度、缺失 TF、断流过期。
- 独立 Gazebo 域 82 使用真实图像、深度、内参与定位 TF，观察到 frames_processed=47、state=ok，
  场景包含 3 人工区域、0 视觉实体，记忆接收 149 条快照、last_error=null，实体查询 no_match。
  这验证了实际相机输入链路及不混入真值，不是实际人物检测正例测试。
- 本轮未下发运动任务。该隔离仿真还出现 Nav2 planner 生命周期响应超时，未把此次视觉联调
  当作导航全链路验收；独立任务层的隔离 ROS 回归仍通过。
- 后续需要带可见人物/目标物体的场景、标注和匹配模型，才能评价检测召回、误检与三维误差。
