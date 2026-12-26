# MTS_MAP

基于 ROS 2 Humble 的移动机器人度量、拓扑与语义地图导航项目。默认演示使用 Gazebo Classic 的动态厂房，包含 MID-360 雷达仿真、FAST-LIO、点云配准、RGB-D 观测、在线语义记忆、风险代价地图、Nav2 导航和区域巡检。

厂房 v3 包含 18 个语义区域、505 个拓扑节点和 919 条边。巡检和多点导航可以在本地运行。后续检修备件接驳、装载前复核和签收任务的开发方案见 [guide/](guide/README.md)。

## 首次构建

目标平台为 Ubuntu 22.04 x86_64、系统 Python 3.10、ROS 2 Humble 和 Gazebo Classic 11。请先安装 Git 并配置 Ubuntu Jammy 对应的 ROS 2 软件源。推荐使用没有空格的工作区路径。仓库内含运行地图、点云、模型、雷达扫描表和构建所需的第三方源码，无需 Git LFS 或递归拉取子模块。

```bash
git clone https://github.com/MageProMax/MTS_MAP.git
cd MTS_MAP
bash tools/install_humble_deps.sh
bash tools/build_system_ros.sh
bash tools/run_system_ros.sh /usr/bin/python3 -B tools/check_release.py
```

安装依赖需要联网和 sudo。已有依赖可先运行 `bash tools/install_humble_deps.sh --check`，退出码为 0 时可跳过安装。构建脚本使用系统环境，依次编译 Sophus、GTSAM 和 21 个 ROS 包。首次编译耗时较长。内存不足时运行 `MTS_JOBS=1 bash tools/build_system_ros.sh`。默认同时构建一个包，每包两个编译任务。保留 `build/vendor/`，运行脚本会加载其中的动态库。

看到 `PASS: installed nodes, factory map, scene, model` 就表示本机安装、厂房资源、地图一致性和路径查询通过检查。需要回归测试时运行 `bash guide/acceptance/baseline.sh`。

## 启动厂房仿真

在有图形桌面的终端，从仓库根目录执行以下命令。

```bash
ROS_LOCALHOST_ONLY=1 bash tools/start_factory.sh
```

等待地图、点云配准和 Nav2 就绪后，在中文客户端选择“多点导航”或“厂房事件巡检 · 按区域”。建议先在仿真中选择一个区域，点击“开始／继续”。使用 Ctrl+C 关闭。启动时构建拓扑和等待定位可能需要一到数分钟。

无桌面时可关闭三个窗口。Gazebo 的相机渲染仍需要可用的图形环境。

```bash
ROS_LOCALHOST_ONLY=1 bash tools/start_factory.sh gui:=false use_rviz:=false use_ui:=false
```

启动脚本默认使用 `ROS_DOMAIN_ID=86`。第二个终端可在仓库根目录运行 `ROS_LOCALHOST_ONLY=1 bash tools/run_system_ros.sh ros2 topic echo /mts_map/status --once`。如自定义了域号，请在所有终端使用相同的值。

以下测试会自行启动并关闭一套仿真，检查配准、雷达点云、模拟 CAN 心跳、地图和 Nav2 生命周期，不发送导航目标。请确认 ROS 域号 186 和本机端口 11497 空闲。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=186 bash tools/run_system_ros.sh \
  /usr/bin/python3 -B tools/tests/map_fire_mts_launch_smoke.py
```

测试输出放在 `artifacts/`。在线数据库、任务状态和闭塞记录在 `src/rm_bnrobot_nav/maps/map_fire/mts/runtime/` 首次启动时生成，后续运行会沿用。本地记录、日志和密钥均已忽略。

## 可选功能

### 六类 YOLO 视觉模型

没有 `.venv-vision/bin/python` 时使用 `factory_rgbd`，按当前仿真厂房的颜色与轮廓特征检测目标。这个基线不适合用来报告 YOLO 精度或真实火灾检测性能。仓库附带六类模型，可用下列命令建立独立的 CPU 推理环境。

```bash
/usr/bin/python3 -m venv --system-site-packages .venv-vision
.venv-vision/bin/python -m pip install --index-url https://download.pytorch.org/whl/cpu \
  torch==2.5.1+cpu torchvision==0.20.1+cpu
.venv-vision/bin/python -m pip install -r src/rm_visual_perception/requirements-yolo-cpu.txt
ROS_LOCALHOST_ONLY=1 bash tools/start_factory.sh visual_detector:=yolo
```

存在该虚拟环境时启动脚本自动选择 YOLO。可显式传入 `visual_detector:=factory_rgbd vision_python:=/usr/bin/python3` 恢复基线。模型训练时的机器路径已从副本元数据中移除，配套 JSON 中记录了发布文件的 SHA-256。

### 语言任务代理与硬件

- 默认关闭云端代理。需要语言任务时用 `cp -n .env.example .env` 创建本机配置，执行 `chmod 600 .env`，在本机编辑 `DEEPSEEK_API_KEY`，然后向启动脚本传入 `enable_llm_agent:=true`。使用云服务可能产生费用，切勿提交密钥。
- 仿真默认仅编译 Livox 消息接口。实体雷达需要单独安装 Livox-SDK2，并使用 `MTS_LIVOX_HARDWARE=ON bash tools/build_system_ros.sh` 重建。实机、云调用和硬件驱动不在本次仿真验收范围内。

## 开发资料

- [交给 AI 的直接指令](guide/START_HERE.txt) · [分阶段任务书](guide/AI_JOB.md) · [开发进度](guide/STATUS.md)
- [完整技术背景与实现路径](docs/handoff_technical_plan_20261226/README.md) · [研究规划审查](docs/research_audit_20261226/README.md)
- [厂房地图与导航](src/rm_bnrobot_nav/maps/map_fire/README.md) · [客户端与视觉巡检](docs/FACTORY_PERCEPTION_PATROL.md) · [覆盖判据](docs/FACTORY_COVERAGE_IMPLEMENTATION.md)

历史文档记录了旧场景、实验数据位置和早期环境配置。公开仓库不含本机实验归档、历史地图备份及调试目录，部分历史链接只记录当时的文件位置。首次构建和启动请以本页为准。

## 第三方源码

`third_party/` 包含构建所需的 [Sophus](https://github.com/strasdat/Sophus/tree/de0f8d3d92bf776271e16de56d1803940ebccab9) 和 [GTSAM](https://github.com/borglab/gtsam/tree/2f350750c862d3bedbe022eac443f303afebc480) 源码子集。相应许可见 [Sophus LICENSE](third_party/Sophus/LICENSE.txt) 和 [GTSAM LICENSE](third_party/gtsam/LICENSE)。各第三方组件保留原有版权与许可声明。
