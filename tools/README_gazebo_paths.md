# Gazebo 资源路径与界面启动

在工作区根目录运行：

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py gui:=true use_rviz:=true
```

`gui` 默认是 `false`；需要 Gazebo 窗口时必须传 `gui:=true`。
仅启动 Gazebo 和机器人可使用：

```bash
ros2 launch rm_bnrobot_sim gazebo_sim.launch.py gui:=true
```

本次资源修复：

- `rm_bnrobot_sim/package.xml` 仅导出 `${prefix}/models`，CMake 将 17 个完整
  模型目录安装到这里。每个模型都含 `model.config` 和其中指定的 SDF 文件，
  避免模型浏览器扫描 `ament_index`、`colcon-core` 或普通资源文件夹。
- Mid-360 mesh 使用 `file://$(find rm_bnrobot_sim)/meshes/mid360.stl`，
  由 xacro 动态展开当前安装目录，不需要导出整个 ROS 包的上级目录。
- `custom_room.world` 的 `cafe_table` 模型随包安装，包含原模型、mesh 和
  纹理；来自本机 Gazebo 模型缓存，模型作者为 Nate Koenig / OSRF。
- 旧 `RMUL2024_world.world` 的两个个人机器路径改为有效的 `<uri>model://...`。
- `RMUC2024_world/model.sdf` 的 visual URI 改为实际存在的 STL 文件。
- 旧赛场 world 的 mesh 统一引用专用模型目录；动态障碍物改为
  `model://obstacle1` 等，RMUL 的 `model.config` 补上 `model.sdf` 文件名。
- `spawn_entity.py` 使用已经加载 ROS 的 launch Python 解释器，避免 Conda
  改变脚本的 env shebang 解释器；移除硬编码的 Humble PATH。

搜索路径由安装包目录动态计算，不依赖个人 home 或旧工作区路径。
修改源文件后需要 `colcon build --packages-select rm_bnrobot_sim` 并重新
`source install/setup.bash`。

本次诊断与启动日志位于 `log/gazebo_gui_fix/`。最终验证使用独立的
Gazebo 端口 11375 与 ROS 域 75，避免与用户已有仿真冲突；正常启动无需这些设置。
世界几何和已经对齐的地图没有改动。

最终普通启动验证：Gazebo 与 RViz 窗口同时运行超过 70 秒，gzclient 内存约
350 MB，模型生成成功，无 mesh 找不到或客户端提前退出，导航节点激活。
此测试未设置显卡选择或在线模型数据库覆盖。RViz 的 GLSL 地图着色器报错
仍存在；本次修复验证的是 Gazebo 模型资源与图形客户端启动。
测试结束后已关闭所启动的仿真。

后续日志指出旧搜索路径过宽时，上述路径配置进一步改为专用 `models`
目录。逐个验证所有 17 个模型的配置文件与 SDF、各 world 的模型引用和
展开后机器人的 mesh，结果在 `log/model_path_audit/model_layout_validation.json`。
