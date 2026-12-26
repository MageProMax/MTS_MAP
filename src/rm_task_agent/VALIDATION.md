# 2026-10-08 任务闭环与交互入口验收

## 用户运行的真实单步任务

用户在 ROS_DOMAIN_ID=90 完成真实 DeepSeek 任务规划、人工确认和 Gazebo 工作区导航，反馈测试通顺。
随后只读核对 `~/.ros/rm_task_agent/tasks.sqlite3`：

- 任务 `mission-003`，指令“去工作区”，最终状态 `SUCCEEDED`，完成 1 步。
- 计划目标 `east_workspace`，动作 `go_region`。
- 子任务 `agent-7e595f9090df428187a9c939f3d8b5fc`。
- 实际反馈为 `Nav2 success and fresh map-frame arrival confirmed`。
- map 目标坐标约 `(3.645056, 0.713973)`；没有验收精确终点朝向。
- 计划证据 `d5e73acd7557429b9d96680ca6e92a64:3423:region:east_workspace`；
  下发时刷新到快照 3525，到达时引用快照 3548。

| 日志事件 ID | 状态 | 仿真时间（秒） |
|---|---|---:|
| 11 | RETRIEVING | 1700.838 |
| 12 | MODELING | 1700.938 |
| 13–14 | REVALIDATING → AWAITING_CONFIRMATION | 1702.238 |
| 15–16 | 用户确认后 REVALIDATING → EXECUTING | 1751.738 |
| 17–18 | 子任务 SUCCEEDED → 整体 SUCCEEDED | 1763.238 |

执行阶段耗时约 11.5 秒仿真时间，不是墙钟 API 延迟。
先前 `mission-001` 因确认过期失败，`mission-002` 在代理重启后标记 INTERRUPTED；没有覆盖或清除这些记录。
本记录证明该次单步闭环成功；多区域连续运动、真实服务故障、长时运行与实机仍需独立验收。
数据库记录未单独保存每次 provider/model 配置和原始 HTTP 响应，因此不能仅靠该数据库评测 API 质量。

## 新增交互终端

入口 `ros2 run rm_task_agent task_cli "去工作区"`，自动生成唯一 request_id，等待并显示计划，
用户输入 `yes` 或“确认”后才发送当前 plan_id 的确认。通过既有话题接口调用任务代理。
用户可输入“取消”、按 Ctrl+C，或从另一终端运行 `--cancel TASK_ID`；客户端等待终态回执。
`--history TASK_ID` 查询已保存的结果，不调用模型。

在隔离域 89 中使用真实客户端、代理、记忆和独立执行节点，模型与 Nav2 为替身：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=89 /usr/bin/python3 src/rm_task_agent/test/client_fixture.py
```

已验证：确认前零运动；唯一编号；无关状态不影响本任务；迟到的重复提案不触发二次确认；
三步进度与日志查询；拒绝计划；确认过期；单独取消命令；回执缺失不会报告停止成功。
通过伪终端启动实际 task_cli 可执行文件，验证 `yes` 输入执行及 Ctrl+C 取消。
新增客户端的这些结果属于隔离 ROS 测试，尚未用它发起新的真实 DeepSeek/Gazebo 任务。


2026-10-10 P0/P1 补充：真实 DeepSeek 固定目录12项评测8项合法且符合预期意图，4项schema拒绝；
实际房间工作区无运动预览READY、真实Nav2风险对照、最小Gazebo看门狗以及新增停止锁/物体目标ROS回归已完成。
本轮没有测量房间多步运动成功率，完整报告见 [P0/P1 验证文档](../../docs/P0_P1_VALIDATION.md)。
