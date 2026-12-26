# 交给编程 AI 的材料

把整个仓库交给能读写文件和运行终端的编程 AI。先按[项目首页](../README.md)构建，然后复制 [START_HERE.txt](START_HERE.txt) 的第一段指令。换会话时使用同一文件末尾的恢复指令。

| 文件 | 用途 |
| --- | --- |
| [AI_JOB.md](AI_JOB.md) | H00–H12 工单、接口、场景、实验与交付条件 |
| [STATUS.md](STATUS.md) | 从第一项未通过的工单继续，记录命令、结果和阻塞原因 |
| [acceptance/](acceptance/) | 回归测试、核心验收、工单和场景输入 |
| [技术方案](../docs/handoff_technical_plan_20261226/README.md) · [PDF](../docs/handoff_technical_plan_20261226/guide.pdf) | 检修备件接驳、装载前复核、受约束送达和签收 |
| [研究分析](../docs/research_audit_20261226/README.md) | 原方案审查、对照实验及研究问题 |

在仓库根目录运行以下命令。

```bash
bash guide/acceptance/baseline.sh
/usr/bin/python3 -I -B guide/acceptance/check_core.py --reference
```

第一条验证已有软件和离线示例。第二条用归档参考实现检查验收程序。真正验收 H01 时执行 `/usr/bin/python3 -I -B guide/acceptance/check_core.py`。初始版本缺少 `src/rm_handoff/rm_handoff/offline_api.py`，该命令会退出并返回 2。开发完成后应通过正式验收。不要把参考实现的测试结果写成实车或新任务的完成证据。
