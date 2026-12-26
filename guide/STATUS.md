# MTS_MAP 接手与续做记录

本文件随每个开发批次更新。不要把交接材料完成当作软件开发完成。

## 本次交接时的状态

- 现有系统为厂房 v3、MTS、视觉语义、记忆库、DeepSeek 任务代理、Nav2 网关与区域巡检。已有旧版本运行证据。新接驳后端尚未写入 `src/`。
- 本机基线已跑通，6 组原工程测试 152 项，另有 12 项离线参考测试。`acceptance/baseline_snapshot.txt` 是本次摘要。接手后需要在实际运行环境重新生成 H00 日志。
- `acceptance/check_core.py --reference` 通过 385 组正常请求和 8 组错误请求。去掉 --reference 当前应返回退出码 2，缺少 `src/rm_handoff/rm_handoff/offline_api.py`。这就是应先实现的最小入口。
- 新场景尚未运行 Gazebo、真实云端或实车。示例外廓、时限、工位、接收与授权均为研究假设。
- 先检查 Git 状态。保留本地修改和其他人的提交。

## 最先执行

```bash
set -eo pipefail
mkdir -p artifacts/handoff
run=$(mktemp -d "$PWD/artifacts/handoff/run_XXXXXXXX")
mkdir -p "$run/H00"
/usr/bin/python3 --version | tee "$run/H00/python.log"
bash guide/acceptance/baseline.sh 2>&1 | tee "$run/H00/baseline.log"
/usr/bin/python3 -I -B guide/acceptance/check_core.py --reference 2>&1 | tee "$run/H00/reference.log"
```

接着运行无 --reference 的检查。初次预期缺文件，记录后直接编写 H01。已有源码时先验证实际结果，不得重写已有正确功能。样例输入 `acceptance/core_input.json` 的输出应为 `{"decision":"SUGGEST_B","first":"SUGGEST_B","finish_s":17.889}`，允许额外审计字段。

## 进度台账

| 编号 | 任务 | 当前状态 | 通过证据或下一步 |
|---|---|---|---|
| H00 | 建立接手环境基线 | 已在交接机验证 | 在目标机重跑并记录版本 |
| H01 | 离线工单内核、事件与 CLI | 待开发 | 核心检查、状态机、安装三个入口 |
| H02 | 双外廓地图与禁区一致性 | 待开发 | 先补中段穿禁区的红灯测试 |
| H03 | 通道观测和时空证据 | 待开发 | 宽度、高度、时效三组回归 |
| H04 | 主动查验、基线与时机 | 待开发 | 小图对齐、真实视点回放 |
| H05 | ROS 接口与影子模式 | 待开发 | 无运动输出、事件重放 |
| H06 | 网关和外廓切换 | 待开发 | 旧配置、撤回和停稳故障注入 |
| H07 | 工单、RAG 与多步语言任务 | 待开发 | 原功能已有，补接驳与复杂语义 |
| H08 | UI、CLI 与统一入口 | 待开发 | 保留原有操作，跑通新界面 |
| H09 | Gazebo 闭环 | 待开发 | 运行 G01–G20，保留每个子用例 |
| H10 | 实机适配及验收 | 待核实设备与授权 | 先做被动接口与录包测试 |
| H11 | 独立评测、对照与统计 | 待开发 | 固定开发集和盲测集 |
| H12 | 复建与最终交付 | 待开发 | 在独立环境复现，分层说明完成度 |

## 每轮更新格式

每条记录写运行 ID、工单 ID、代码变更、实际运行命令、通过数、失败数、日志相对路径、真实数据来源、未完成原因和下一条命令。使用追加方式保留历史，更新上表对应状态。缺实机不影响继续仿真，缺云模型不影响结构化工单回放，未跑的测试不能记通过。
