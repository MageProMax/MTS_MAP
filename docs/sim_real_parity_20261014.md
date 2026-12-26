# 仿真与实机导航链路检查（2026-10-14）

## 结论与适用范围

原先两条链路不一致：实机已有虚拟导航参考系和受击自旋仲裁，仿真仍直接向 Gazebo 下发普通速度。本次改为共用导航核心和运动仲裁，仿真可用于测试相同的定位、规划、速度变换、自旋、停止和超时软件逻辑。

软件共用不代表实车精度、轮滑和传感器误差已经得到验证。10 Hz 雷达的 Gazebo 真值验收发现定位与实际车体位置存在偏差，详情见下方结果。因此目前不能宣称完整的实机等效验收已经通过。

本报告仅适用于三维一键入口：

- 仿真：`ros2 launch sim_bringup sim_nav_3d_total.launch.py gui:=true use_rviz:=true`
- 实机：`ros2 launch real_bringup real_nav_3d_total.launch.py`

旧 AMCL 入口与单独 Gazebo 启动不覆盖下列完整链路。

## 共用的软件链路

```text
Livox CustomMsg + IMU
  → 同一个 FAST-LIO 程序
    ├→ body_cloud → 同一个 pointcloud_to_laserscan → /scan → 代价地图
    ├→ lio_odom + body_cloud → 同一个 ICP localizer → map→odom
    └→ lio_odom → 同一个 spin_navigation_adapter
         ├→ base_link→nav_base_link
         └→ /navigation/odom
  → 同一组 Nav2：全局规划、MPPI、行为树、恢复行为、速度平滑
  → /nav_cmd_vel → 车体 yaw 变换 → /cmd_vel
  → 同一个 can_twist_node：受击自旋、急停、250 ms 超时、0x120 编码
    ├→ 实机：USB-CAN → MCU
    └→ 仿真：/can_twist/command_frame → sim_can_bridge → /cmd_vel_sim → Gazebo
```

Gazebo `/odom` 仅用于真值对照，不输入 FAST-LIO/ICP 或 Nav2，也不发布 `odom→base_link`。避免仿真借助完美定位绕过实机问题。TF 发布者分别为 localizer、FAST-LIO、速度适配器和 robot_state_publisher。

| 项目 | 实机与仿真三维入口 |
|---|---|
| 共享启动 | `real_bringup/launch/navigation_3d_core.launch.py` |
| Nav2/定位参数 | 同一个 `real_bringup/config/real_nav2_params_3d.yaml` |
| 兼容参数文件 | `sim_nav2_params_3d.yaml` 仅保留时钟差异；主入口不依赖它 |
| MPPI | Omni、20 Hz、model_dt=0.05、同一组 critics |
| Nav2 车体参考系 | `nav_base_link`；跟随轴心、朝向固定于 odom |
| 三维定位输入 | 真实车体 `/fastlio2/lio_odom` 与 `/fastlio2/body_cloud` |
| Nav2 里程计 | `/navigation/odom` |
| 障碍切片 | 真实 `base_link` 下 z=0.10～0.50 m、距离 0.3～10 m |
| 自旋避障包络 | robot_radius=0.43 m、padding=0.02 m |
| 受击自旋 | reason=0 且血量下降；默认 1 rad/s、10 s；继续平移 |
| 运动仲裁启动 | 同一个 `motion_arbiter.launch.py` |
| MCU 速度编码 | 同一个程序：vx=-ROS vy、vy=ROS vx、wz 同符号、倍率 500 |
| 默认地图 | room.yaml + simmap_normal.pcd；custom_room 坐标系 |
| 雷达软件安装 | 轴心半径 0.22157 m、高 0.33018 m、pitch=0.7854 rad |
| 默认雷达发布频率 | 10 Hz |

安装位置是 URDF/FAST-LIO 外参一致性的检查结果，尚未用测量证明实车机械安装误差。

## 明确保留的差异

| 项目 | 实机 | 仿真及影响 |
|---|---|---|
| 时间 | ROS 系统时间；控制超时用单调时钟 | ROS `/clock`；自旋和指令有效期按仿真秒计算，暂停不会凭墙钟提前结束 |
| 雷达 | 真正的 Mid-360 逐点采集、驱动 offset_time | Gazebo 一次姿态 ray casting，offset_time=0；不能验证真实旋转扫描去畸变 |
| 点云密度/噪声 | 由硬件返回 | 降采样、理想碰撞几何；配置噪声不等于实际测量噪声 |
| IMU | 硬件采样、真实偏置和振动 | 100 Hz Gazebo IMU；初始化加速度离散阈值 0.15 g，实机 0.05 g，其余 LIO 参数相同 |
| 下发 | libusb 与 CAN/MCU | 同一编码载荷解码；不验证 USB 延迟、丢帧、实际 MCU 轴向或功率执行 |
| 底盘 | MCU、轮速闭环、摩擦与轮滑 | planar_move 速度执行；URDF 的 wheel 参数并不使这个插件成为真实麦轮闭环 |
| 车体碰撞模型 | 软件盒体 0.633×0.526×0.42 m | 盒体 0.633×0.526×0.21 m；平面 Nav2 包络相同，高度碰撞和自遮挡尚未等效 |
| 裁判/上层任务 | 硬件反馈 | 测试合成 `/own_para`；目标直接通过 Nav2 action 发送 |

后续已接入共用 `nav_pose` 客户端，将 `targetPose` 重映射到 `goal_pose`，并新增正式／测试两种模式和可切换地图目标文件，见 [巡检配置说明](patrol_navigation.md)。正式模式启动 nav_plan；测试模式由客户端按配置顺序巡检。下方原一致性测试仍是直接发送 Nav2 action 的历史记录，新增客户端测试另行保存。

实机默认仿真地图来自此前“先用仿真的那张地图”的明确要求。只有实车处于与地图对应的场地、且设置正确初值，才能据此做定位；异地运行仍需自己的配对地图。

## 验证与证据

使用 Conda `ros2_env` 编译修改包，通过。检查及测试日志在 [sim_real_parity_20261014](../log/sim_real_parity_20261014)。所有动态测试使用隔离 ROS 域，CAN dry-run；没有打开 USB 或启动实车雷达。

- [静态链路检查](../tools/tests/sim_real_parity_check.py)：通过。共享入口、参数、参考系、LIO 允许差异及默认雷达频率一致。
- [模型核对](../log/sim_real_parity_20261014/model_contract.json)：雷达/IMU 的数值安装变换一致，明确记录盒体高度差异。
- [慢仿真时钟测试](../tools/tests/spin_sim_clock_test.py)：通过。超过 2 秒墙钟但尚未达到 1 秒仿真时间时保持自旋；按仿真秒结束；验证实际 8 字节载荷的轴向、倍率和解码。
- [实机时钟回归](../tools/tests/spin_navigation_smoke.py)：dry-run 通过。三个车体朝向、首目标前/到点停留受击、急停、恢复、指令/里程计断流和非受击扣血。
- [ICP 跳变保护回归](../tools/tests/localizer_jump_smoke.py)：通过。拒绝 0.45 m 突变，接受里程计一致的正常运动，显式重定位仍可接受 0.45 m 新初值。
- [完整 Gazebo 测试](../tools/tests/gazebo_navigation_parity_test.py)：实际 Gazebo 点云/IMU → FAST-LIO → ICP → Nav2 → 编码载荷 → Gazebo；检查到点时的真实车体位置，失败仍保留结果，不放宽验收门限。

10 Hz 首次真值验收：Nav2 返回成功；定位到目标误差 0.218 m，Gazebo 车体到目标误差 **0.388 m**，定位与真值相差 **0.176 m**。未通过测试设置的 0.35 m 实际到点门限。见 [原始失败结果](../log/sim_real_parity_20261014/gazebo_10hz_first_failure.json)。这说明只检查 Nav2 返回成功会遗漏偏差，不能通过修改验收门限来认定精度达标。

10 Hz 两目标复测：

| 目标 | Nav2 返回 | 定位到目标误差 | 车体真值到目标误差 | 定位与真值差 |
|---|---|---|---|---|
| (1.04, -1.85) | 成功 | 0.333 m | **0.381 m，未通过** | 0.058 m |
| (-1.96, -1.85) | 成功 | 0.123 m | 0.206 m | 0.095 m |

自旋期间累计平移 5.83 m，一轮自旋观测时长 9.9 秒仿真时间，雷达观测频率 10.02 Hz，五个受检生命周期节点均 active。软件连通与自旋运动检查通过，实际到点验收整体失败。表中数据为 action 完成时刻采样，不是停止后平均值；定位输出/TF 的更新时差也需纳入后续精度分析。

最新两目标复测的完整位置、自旋和生命周期结果见 [gazebo_result.json](../log/sim_real_parity_20261014/gazebo_result.json)，脚本输出见 [gazebo_test.log](../log/sim_real_parity_20261014/gazebo_test.log)。当前未确定偏差由何种因素主导，需继续检查仿真传感器/地图匹配、初始化姿态、运动中 LIO/ICP 误差以及到点容差预算。

复现：

```bash
conda activate ros2_env
source /opt/ros/humble/setup.bash
source install/setup.bash
python tools/tests/sim_real_parity_check.py
ROS_DOMAIN_ID=195 ROS_LOCALHOST_ONLY=1 \
  GAZEBO_MASTER_URI=http://127.0.0.1:11495 GAZEBO_MODEL_DATABASE_URI='' \
  python tools/tests/gazebo_navigation_parity_test.py
```

## 仿真现在可以测试什么

可以检验真实传感器接口到动作下发的软件路径、MPPI/代价地图/行为树参数变更、连续受击自旋下的平移方向、停止规则、超时与仿真时钟，以及在这个世界中的定位和到点误差。对弱特征场景可继续用真值统计位置跳变和累计误差。

测试尚未覆盖动态障碍、狭窄通道、恢复行为完整执行、自动巡检决策闭环或实车反馈。实车仍需记录点云、IMU、LIO、map→odom、命令和底盘反馈进行低速对照；仿真通过不能替代这些验证。
