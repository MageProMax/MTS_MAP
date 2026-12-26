# YOLO 接入与首轮评测

本阶段完成 YOLO11n 多类别推理接入、离线标注评测、只读 Gazebo 几何评测器和数据采集工具。
**三维定位准确率尚未验收：当前场景没有获得正确类别的有效几何匹配。**
现有独立任务层未修改；没有向机器人下发运动任务，也未添加人物或更改 Gazebo 场景。

## 1. 环境与模型

- 独立环境：工作区 `.venv-vision`，Python 3.10；系统 Python 和原 Conda 环境未替换。
- torch 2.5.1+cpu、torchvision 0.20.1+cpu、ultralytics 8.3.40、numpy 1.26.4、opencv-python 4.10.0.84。
- 权重：`artifacts/vision/models/yolo11n.pt`，COCO 多类别模型；此次使用 CPU、2 个 PyTorch 线程、输入尺寸 640、confidence=0.35。
- 权重 SHA256：`0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`。
- 权重来自 [Ultralytics 官方发布](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt)。
  参考 [模型文档](https://docs.ultralytics.com/models/yolo11/)和[许可说明](https://www.ultralytics.com/license)。依赖及权重许可不由本项目脚本的许可替代。
- GPU 检测到 RTX 4060 Laptop 8 GB，但当前安装的是 **CPU 版 PyTorch**；不能直接把 device 改成 0 就声称已启用 GPU。
- 模型必须是本地文件，不在节点启动时自动下载；只加载可信来源的 `.pt` 文件。

## 2. 启动 YOLO

按根 README 启动原有新地图仿真。停止旧视觉节点，再在新终端运行：

```bash
cd . 
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=90
export YOLO_CONFIG_DIR="$PWD/artifacts/vision/ultralytics_config"
ros2 launch rm_visual_perception visual.launch.py \
  detector:=yolo \
  model_path:=$PWD/artifacts/vision/models/yolo11n.pt \
  python_executable:=$PWD/.venv-vision/bin/python \
  device:=cpu confidence:=0.35
```

记忆节点仍使用 `scene_topic:=/semantic_scene/current`，且只运行一份；任务节点启动命令不变。
不传 `detector:=yolo` 时仍为 HOG，方便回滚。

观测新增 `detections_2d`、推理耗时、处理耗时、观测年龄及权重哈希。
二维原始结果保留全部模型类别供评测；进入语义实体的类别由节点参数 `allowed_labels` 限制，
默认：person、chair、dining table、couch、bottle、cup、book、laptop、tv、potted plant。
被拒类别统计在 `rejected_class`，不会进入 `entities`，但仍在 `detections_2d`。
白名单不解决允许类别内部的误检，不是识别准确率提升，也不是安全机制的充分条件。

## 3. 实际评测结果

### COCO8 标注样例：检测正例与延迟

报告：[coco8_val_cpu.json](../../artifacts/vision/reports/coco8_val_cpu.json)。
使用官方 COCO8 的 **4 张 val 图片、17 个标注目标**，未训练、未根据结果调参。
按 confidence=0.35、同类别 IoU≥0.5、一对一匹配：

| 指标 | 结果 |
|---|---:|
| 正确检测 TP | 8 |
| 误检 FP | 0 |
| 漏检 FN | 9 |
| Precision | 100% |
| Recall | 47.1% |
| 行人 Recall | 30%（3/10） |
| CPU 推理均值 / P95 | 27.8 / 33.0 ms |
| 三维位置误差 | 未测：图片无深度和对应三维真值 |

这是小样本通路核验，不是独立测试集泛化结果，更不是 mAP。
样例来源与预训练数据可能重叠，不能用 100% Precision 推断项目场景无误检。

重跑时输出文件必须是新路径（脚本使用独占创建，避免覆盖已有结果）：

```bash
PYTHONPATH=$PWD/src/rm_visual_perception .venv-vision/bin/python \
  src/rm_visual_perception/scripts/evaluate_yolo.py \
  --weights artifacts/vision/models/yolo11n.pt \
  --coco8-root artifacts/vision/datasets/coco8 --device cpu \
  --output artifacts/vision/reports/coco8_val_cpu_repeat.json
```

COCO8 来自[官方样例压缩包](https://github.com/ultralytics/assets/releases/download/v0.0.0/coco8.zip)，
SHA256：`54c67fe9ef88313e021ec0e92b73c200167bb0a86633e8df8658d832cca828c9`。

### Gazebo 当前场景：失败样例必须保留

报告：[gazebo_yolo_cpu.json](../../artifacts/vision/reports/gazebo_yolo_cpu.json)。
这是**新增类别过滤之前**的 35 秒原始记录，不代表过滤后实体数量。

- 46 条成功帧消息，18 条 unavailable；旧报告没有具体原因统计，新评测器已补充原因字段。
- 共 30 次二维检测和投影实体，原始标签均为 `airplane`。
- 实际画面为灰色墙面、地板及局部桌子，未见飞机，属于明显场景误检；没有把它记作正确识别。
- 推理均值/P95：32.2/39.9 ms；完整处理均值/P95：34.6/43.1 ms。
- 接收时观测年龄均值约 0.231 秒仿真时间；与墙钟推理耗时不是同一时间量。
- 桌子几何匹配样本数为 **0**，三维误差为 null，绝不是误差 0 米。
- 当前缺少逐帧可见目标框标注，Gazebo Precision/Recall 仍为 null。

过滤补丁之后，airplane 保留在原始评测数据，但禁止进入语义记忆；该行为已通过隔离 ROS 回归。
没有为掩盖问题而删除此前原始报告或只评估过滤后的输出。

## 4. 三维评测工具和剩余工作

只读 Gazebo 评测器订阅图像检测输出与仿真真值，**不会向检测器、记忆或导航发布真值**：

```bash
/usr/bin/python3 src/rm_visual_perception/scripts/evaluate_gazebo.py \
  --world src/rm_bnrobot_sim/world/custom_room.world --seconds 35 \
  --output artifacts/vision/reports/gazebo_yolo_repeat.json
```

目前只标记已有 cafe_table 的 box 几何。指标为观测表面点到最近同类别模型表面的距离代理，
不是点到模型中心的距离，也不是独立绝对定位精度。模型状态没有源时间戳，只能使用近期接收且静止的模型；
世界到地图标定误差和最近邻关联会影响结果。无有效匹配时明确记录未测。

可采集真实相机帧，离线独立标注后评测：

```bash
/usr/bin/python3 src/rm_visual_perception/scripts/capture_eval_frame.py \
  --output-dir artifacts/vision/datasets/gazebo_review_01
```

生成 RGB、米制深度数组、内参、图像时刻 TF 和 manifest 模板。必须独立标注可见目标，
填写 `annotations: [{"label":"dining table","bbox_xywh":[x,y,w,h]}]`，
并将顶层 `annotation_status` 设为 `reviewed`。空模板会被拒绝，不可直接视作无人/无物体真值。
若有独立测得的对应表面三维点，可增加 `surface_map_position: [x,y,z]`；不能从预测深度复制真值。

```bash
PYTHONPATH=$PWD/src/rm_visual_perception .venv-vision/bin/python \
  src/rm_visual_perception/scripts/evaluate_yolo.py \
  --weights artifacts/vision/models/yolo11n.pt \
  --manifest artifacts/vision/datasets/gazebo_review_01/manifest.json \
  --output artifacts/vision/reports/gazebo_review_01.json
```

剩余验收需要：当前相机中清晰可见且模型能识别的目标、独立二维标注、同一表面点的三维参照、
多个距离与视角。用户本轮选择了步骤 2、3，没有执行步骤 1（新增目标场景），因此不能声称已完成这部分验收。
在通过这些检查前，视觉实体仍仅用于记忆/查询，不接视觉目标导航或安全避障。

## 5. 环境复建与测试

以下仅用于新环境；当前已安装，不必重复执行：

```bash
/usr/bin/python3 -m venv --system-site-packages .venv-vision
.venv-vision/bin/python -m pip install torch==2.5.1+cpu torchvision==0.20.1+cpu \
  --index-url https://download.pytorch.org/whl/cpu
.venv-vision/bin/python -m pip install -r src/rm_visual_perception/requirements-yolo-cpu.txt
```

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select rm_visual_perception --symlink-install \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
PYTHONPATH=$PWD/src/rm_visual_perception /usr/bin/python3 -m unittest discover \
  -s src/rm_visual_perception/test -p 'test_*.py' -v
ROS_DOMAIN_ID=81 /usr/bin/python3 src/rm_visual_perception/test/ros_fixture.py
```

视觉核心/评测 13 项单测及 ROS 来源隔离、类别过滤、深度/TF/断流回归通过。
