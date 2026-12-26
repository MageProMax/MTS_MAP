# 离线示例与项目复核

供组会演示、算法单测和参数敏感性检查使用。所有数字只描述特定离散模型或合成输入。本目录不会调用云模型、发布 ROS 消息、修改地图包或授予运动权限。

## 在任意电脑跑最小示例

使用 Python 3.10 或更高版本。进入含有 `demo.py` 的目录。以下命令只需标准库。Windows 可将 `python3` 换成 `py -3`，在命令提示符中用双引号包住问号。

```bash
python3 -B test_policy.py
python3 -B demo.py
python3 -B demo.py --case drum_60 --facts 0 --permit-b-until 100 --ready-b-until 90
python3 -B demo.py --case drum_60 --facts 1 --due 30 --permit-b-until 100 --ready-b-until 90
python3 -B demo.py --case gates_65 --facts '???' --costs 1,1,5
python3 -B timing_study.py --due 200
python3 -B timing_study.py --due 200 --passive Z
```

预期依次为单测通过、整组 JSON、建议 B、A 超时、先查 X、只在 P 查为 0/8 而可提前查为 3/8、两种方法均为 3/8。这里的分子是在规定时间内能提出有依据的目的地建议的静态世界数。目的是检验判据和复核时机，不能当成实车成功率。若要重算全部声明的窗口与负对照，直接运行 `python3 -B timing_study.py`。保留 Python 断言，勿使用 `-O`。

| 文件 | 含义 |
|---|---|
| `policy.py` | 单调距离表校验、部分观测、证据到期、权限制约、有限查询递归和简化签收序列。 |
| `models.json` | 7 个固定案例的完整距离表、变量和端点。每个世界行给出到 A、B 的距离。空值表示该世界在此图内无路，或本例没有 B。 |
| `demo.py` 与 `demo_result.json` | 在 P 判定可行性、比较证据和查询成本。屏幕显示时舍入浮点值，决策使用原始数据。 |
| `timing_study.py` 与 `timing_study.json` | 对照只能从 P 开始查与沿途可多一次机会的策略。两者可用的复核总次数上限相同，允许提前观察的版本也可以不去。 |
| `test_policy.py` 与 `test_result.txt` | 12 项单测，其中一项对 372 组条件分别枚举相容的世界。 |

## 修改条件

`--case` 支持 `drum_45`、`drum_60`、`barrier_45`、`barrier_60`、`gates_45`、`gates_60`、`gates_65`。后缀为示例名义半径的厘米数。D 为单桶，F 为合成围挡，XYZ 为三个桶位。1 表示该位置腾空，0 表示有障碍，? 表示未知。除变量外的场景按表固定。三桶案例与单桶案例的 P、A 不同。围挡例子只基于结构先验。

- `demo.py` 默认从已到达 P 的 0 秒算起。`--costs` 按变量顺序给每次复核往返及采集的总秒数。`--known-ttl` 为已有观测的有效时长，`--new-ttl` 为复核后证据持续的时间。`--budget` 限制可查询的次数。`--permit-b-until` 与 `--ready-b-until` 均为相对此任务起点的失效时刻，默认未批准。
- `timing_study.py` 从空载出发时计时。`--to-p` 为直接到 P 的秒数，`--early` 为在途中查 X、Y、Z 各自的额外秒数，`--at-p` 为从 P 查再返回的总秒数，`--passive` 可给在 P 自动可见的子集，例如 `XZ`。模型固定 600 秒有效期，命令行截止期小于该值。更换观测成本不会自动改变离线距离表。
- `NEED_EVIDENCE` 表示当前信息不足。`CHECK_*` 是下一项建议复核的事实。`DEFER` 表示在当前模型和预算下继续查询无法提高按期建议的概率。`SUGGEST_*` 不能作为运动或装载授权。
- 到达未签收对应 `INCOMPLETE`，目的地或顺序错误对应 `REJECTED`。合成回执只校验顺序、编号、会话、案例版本、目的地和时间条件。工单修订、身份验证、实际配置确认、物料查验和重复投递恢复仍需生产系统实现。

## 如何理解精确性

距离表来自固定障碍物移除枚举，假设其他几何不变，移除障碍不会让已有路径失效。最坏和最好两行可计算保守界限。算法只读已知变量，不知道正在评估的真实世界。程序将所有可能组合当作先验模型，未从现场学习该先验。完整图的路径见证、未知空间覆盖和断路证据需要在工程版重新计算。

每个未测二值事实独立等概率，完美查询，沿途观察至多一次，P 点每项至多查一次。优化顺序为先最大化按期建议概率、再最小化全部世界的平均复核时间。同代价时按枚举顺序择一。简化策略为保守起见要求相关证据到预计签收时仍有效。读取过期事实时按未知处理。它没有模拟传感器噪声、动态世界的完整后验、运动学、人员操作延迟或实际签收。

## 仅限原项目的复算

下列程序需要 MTS_MAP 工作区。`build_models.py` 使用上一轮归档，三个工程探针使用本地代码、v3 地图和安装环境。若拿到独立演示包，可直接使用上面的标准库示例。下面的 Linux 命令从工作区根目录运行，将结果写入新建的临时目录并逐个对照归档。

```bash
set -e
p=docs/handoff_technical_plan_20261226/offline
out=$(mktemp -d)
python3 -B "$p/build_models.py" > "$out/models.json"
cmp "$out/models.json" "$p/models.json"
for name in probe_portal probe_profiles shadow_topology
do
  bash tools/run_system_ros.sh /usr/bin/python3 -B "$p/$name.py" > "$out/$name.json"
  cmp "$out/$name.json" "$p/$name.json"
done
```

`probe_portal` 对项目单测夹具使用合成深度帧。`probe_profiles` 在内存中重建原始图，捕获三种外廓的 D1 锚点错误。`shadow_topology` 仅对静态结构图试验保守隔离，核对登记、手动封控和每条边。三项均不会启动导航。为避免覆盖归档，若结果不同请先比较地图版本、依赖、场景和代码差异。
