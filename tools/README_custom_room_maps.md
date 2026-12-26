# custom_room 仿真地图

`rebuild_custom_room_maps.py` 从 `src/rm_bnrobot_sim/world/custom_room.world`
的碰撞几何重建地图。这是世界模型生成的几何参考图，不是机器人巡航采集的 SLAM 图。
两张地图都直接使用 Gazebo 世界坐标：`map` 的 x/y/z 轴、米制比例、原点与
world 一致；不叠加机器人出生位置，也不重复叠加 room 模型的位置。

生成文件：

- `src/rm_bnrobot_nav/maps/pcd/simmap_normal.pcd`：三维表面点、强度及解析法线。
- `src/rm_bnrobot_nav/maps/room.pgm`、`room.yaml`：5 cm 二维占据地图。
- `src/rm_bnrobot_nav/maps/custom_room_map_metadata.json`：世界文件哈希及对齐检查结果。

二维地图投影同一组碰撞实体在 z=0.10..1.50 m 内的占据范围，包含家具与障碍物；
地板不作为障碍物。与实体相交的栅格标为占据，室内可达空间标为自由，
封闭外墙以外标为未知。PCD 保留三维表面和室内地板，因此与二维图的点数、
高度覆盖范围不同。PGM 写入时翻转 y 轴，YAML origin 为图像左下角；
不进行额外平移、旋转或缩放。可移动方块和圆柱采用 world 文件定义的初始位置。

重建并更新安装目录：

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
python tools/rebuild_custom_room_maps.py
colcon build --packages-select rm_bnrobot_nav
source install/setup.bash
```

使用配对地图启动三维定位仿真：

```bash
ros2 launch sim_bringup sim_nav_3d_total.launch.py gui:=false use_rviz:=false
```

需要可视化时将 `use_rviz:=true`；Gazebo 客户端使用 `gui:=true`。
`sim_nav_total.launch.py` 的 AMCL 模式同样加载更新后的 `room.yaml`。
此操作不修改真实场地的地图或真实机器人启动配置。

2026-10-12 重建记录位于 `log/map_rebuild_20261012/`，包含旧地图备份、
生成参数、安装日志、叠加图以及仿真验证日志。

本次验证：新 PCD 共 983,444 点，二维图 401×248，原点
`[-11.0, -7.1, 0.0]`。503,493 个高度带内的 PCD 障碍点全部落在二维图
占据栅格；另行检查了四面外墙的世界坐标、方块、圆柱、出生点和图像 y 轴。
源文件与安装文件哈希一致，PCL 定位节点成功读取 PCD 并完成初始重定位，
Nav2 各节点激活。静止机器人有效采样的位置误差约 2.1–4.9 cm，
实时点云到参考 PCD 的距离中位数约 4.8 cm，95 分位约 13.8 cm。
测试未包含完整导航任务或动态障碍物变化；仿真测试已正常关闭。
