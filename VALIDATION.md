# 教学框架验收记录

验证日期：2026-09-29。本机环境：Windows，Anaconda `daily-data`，Python 3.12.14，SUMO / TraCI / sumolib 1.27.1。
以下结果来自真实 SUMO 运行。验证覆盖列出的场景，不代表任意学生算法都不会出错。

## 与课程 HTML 的对应

| 作业要求 | 提供内容 |
|---|---|
| 2 km 三车道、两座连续入口匝道 | 完整路网与可重建的节点、道路、连接文件 |
| HDV / CAV 混合交通 | 两种车辆模型，默认 40% CAV，固定车辆清单 |
| 主线 3600 veh/h、匝道脉冲 | 1800 秒主线 1800 辆、两匝道 375 / 275 辆，多阶段脉冲 |
| VSL、匝道信号、CAV 控制 | 实际执行限速、灯色、车辆目标速度与车道 |
| 集中 / 分布 / 分层三组 | 完整接口、注释与调度骨架，决策算法留空 |
| TTS、吞吐、速度震荡、急刹与时延 | 公共评测、CSV / JSON / SUMO 原始结果 |
| 渗透率与扰动压力测试 | 多种子 / 渗透率批测、车辆停驶扰动及恢复 |

## 已完成检查

- 28 项回归检查通过（包含 3 项真实 SUMO 检查）：固定需求与精确数量、渗透率端点、局部邻居边界、空模板、非法动作、急刹事件 / 入口等待、真实执行器 / 异常清理、停驶恢复，以及 group2 局部接口、Windows 独立环境和逐条件指标比较检查。
- 12 轮短时批测通过：baseline / group1 / group2 / group3 × 0% / 40% / 100% CAV。
  同一条件下四个控制器的需求 SHA256 与 TTS 相同；三个空模板保持未实现标记，未被当成正式算法。
- GUI 实际加载路网并执行 TraCI 短仿真：17 / 17 辆完成，碰撞 0，传送 0。
- 完整基线与完整事故压力场景结果如下。

| 场景 | seed | CAV | 完成车辆 | 排空时刻 | TTS veh·h | 碰撞 | 传送 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 无干预基线 | 42 | 40% | 2450 / 2450 | 1878.3s | 80.3503 | 0 | 0 |
| 默认停驶扰动 | 43 | 40% | 2450 / 2450 | 1880.7s | 79.9941 | 0 | 0 |

事故在 600.0s 触发，停驶任务持续 300s，全部车辆最终排空。
两个完整场景使用不同种子，因此两行 TTS 不用于估计事故的因果影响。

## 瓶颈可观察性

| 时间段 | 合流1平均速度 km/h | 合流2平均速度 km/h | 解释 |
|---|---:|---:|---|
| 100–300s | 88.61 | 88.63 | 预热阶段通畅 |
| 300–600s | 40.40 | 84.99 | 匝道1高峰导致第一处瓶颈 |
| 600–900s | 47.86 | 35.82 | 匝道2高峰，第二处瓶颈形成 |
| 900–1200s | 47.02 | 25.47 | 两匝道共同高峰，第二处持续拥堵 |
| 1500–1800s | 87.36 | 40.75 | 第一处已恢复，第二处随后在需求结束前恢复 |

高峰及其消散过程中，路网入口等待最多 71 辆，第二座匝道入口段停车队列最多 42 辆。
1800s 时仍有 84 辆在网，继续运行到 1878.3s 后全部完成；这些剩余车辆没有从评测中丢弃。

![基线速度与排队曲线](validation/baseline_bottleneck.png)

原始记录：`validation/baseline_metrics.csv`、`validation/baseline_summary.json`、
`validation/accident_summary.json`、`validation/batch_comparison.csv`。

## group2 局部接口验收

框架不向 group2 调用全局 `step_control`，改为逐 CAV 的 `vehicle_step` 和逐匝道的 `ramp_step`。
车辆只获得本车状态、100m 内 HDV / CAV 感知、150m 内 CAV 邻居 ID 和收到的消息；
匝道只获得对应入口段、对应瓶颈检测器和自身灯色。静态地图可公开，所有全局动态数据留在评测框架。
每个节点记忆独立保存并作值拷贝，车辆离网后删除；车辆动作只能作用于自己，匝道动作只能作用于本信号，VSL 保持默认。

新增检查覆盖：

- 全局字段 / 教师字段不泄漏；本地输入修改不影响原始观测，100m 感知与 150m 通信边界包含等号。
- 广播 / 单播在下一步投递一次，不因调用顺序提前送达，不自动多跳转发；超范围、未知 ID、HDV 和离网节点不投递。
- 车辆 / 匝道记忆独立，车辆离开再出现时重新从空记忆开始。
- 跨车辆 / 匝道 / VSL 动作、伪造消息发送者、NaN、过大 payload 和超量消息被拒绝。
- 真实 SUMO 验证局部感知、HDV 可见性、V2V 收发、本车调速和本地匝道灯控制；33 / 33 辆完成，碰撞 0、传送 0。
- 更新后重新完成 12 轮 0% / 40% / 100% CAV 批测；同条件需求 SHA256 和 TTS 一致，全部排空，碰撞 / 传送为 0，空算法保持不可正式比较。

- 完整 group2 空算法运行：seed=42、40% CAV、1800s 需求，2450 / 2450 辆完成，1878.3s 排空，
  TTS=80.35025 veh·h，吞吐=4732 veh/h，碰撞 0、传送 0；需求 SHA256、TTS、延误、速度标准差、急刹及排空时刻与同条件完整基线完全一致。
  该运行检验框架，不是学生算法成绩，`algorithm_implemented=False`、`valid_for_comparison=False`。

记录：`validation/distributed_batch_comparison.csv`、`validation/distributed_summary.json`。
这些约束由公开接口落实；本框架不提供不可信 Python 代码安全沙箱，自行调用 TraCI 或用全局变量绕过接口仍由课程规则和代码审查约束。
100m / 150m 范围、固定一步消息时序、每步 16 条 / 每条 4096 字节上限均为统一教学实验条件，不是 HTML 指定的参数。

## 按指标比较工具

正式条件与指标口径见 `EVALUATION.md`，不设置权重、百分制分数或加权总排名。
新增 9 项检查覆盖固定 18 条件、相同条件配对、改善率符号、基线为零、事故实际时刻差异、
重复 / 无效结果、三个种子的完整性及样本标准差、非有限指标拒绝，以及运行失败后继续其余条件。
算法、对应基线和改善率均保留逐次结果，汇总同时展示均值 / 样本标准差；时延只比较绝对值。

真实短时批测使用 baseline / group1 / group2 / group3、seed=42、40% CAV、15s 需求：
四轮均为 17 / 17 辆完成，碰撞 / 传送为 0；需求和公共场景指纹相同。
三个空模板被正确标记为 `algorithm_not_implemented`，有效算法配对为 0。
批测结束导出与 `compare_results.py` 重新汇总均通过。记录见 `validation/evaluation_batch_smoke.csv`。

完整基线矩阵已验证全部 18 条件：seed=42 / 43 / 44 × CAV=20% / 40% / 60% × 正常 / 事故。
每轮均为 2450 / 2450 辆完成，碰撞 / 传送为 0，排空时刻范围为 1874.7–2013.1s。
全部 9 个事故条件在 600.0s 触发；每对正常 / 事故场景的需求指纹一致，18 轮公共场景指纹及 SUMO 版本一致。
记录见 `validation/formal_baseline_matrix.csv` 和 `validation/formal_baseline_status.json`。
本次按种子并行验收交通完整性，时延未纳入该矩阵；正式算法评测仍须顺序执行并重新测量时延。

## GUI 环境检查

初次 GUI 检查出现 Windows `0xC0E90002`，Code Integrity 3077 / 3033 日志指向 SUMO 自带的
`osg161-osgUtil.dll`。后续补齐当前进程的 SUMO / Conda 依赖路径后，版本检查与真实 GUI 仿真均成功。
本次没有关闭或修改 Windows 安全策略。若其他电脑出现同类阻止，应按其本机策略处理安装。

## Windows 学生环境

学生统一使用 Windows 10 / 11（64 位），单独安装 Python 3.12.x（64 位）和 SUMO 1.27.1 标准版；不要求 Anaconda。
学生说明提供官方 Windows 安装入口、PowerShell 操作和 `SUMO_HOME` 设置方法，不提供 Linux / macOS 安装流程。
框架优先使用明确设置的 `SUMO_HOME`，然后查找 Windows 常见安装目录；错误的 `SUMO_HOME` 会直接报告。
没有 pip 版 TraCI 时，可直接加载选中 SUMO 的 `tools/traci`；`requirements.txt` 仅保留可选的 TraCI / sumolib。

已用非 Conda 的独立 Windows Python 3.12.14、未安装 pip 版 TraCI / sumo 的环境，通过 SUMO_HOME 连接现有 SUMO 原生程序。
SUMO 与 SUMO GUI 1.27.1 版本自检通过。本次没有在系统中重新安装 MSI；原生程序来源于本机已有的 SUMO 安装。
新增回归覆盖 `SUMO_HOME` 优先级、错误目录提示、常见 Windows 安装目录发现，以及无 pip / Conda 时的 tools 接口加载。
该独立 Python 模式下 19 项检查全部通过，包含局部 V2V / 执行接口、异常清理及停驶恢复三项真实 SUMO 检查，实际完成车辆为 33 / 33、50 / 50、132 / 132，碰撞 / 传送均为 0。

参考：[Microsoft App Control 事件说明](https://learn.microsoft.com/en-us/windows/security/application-security/application-control/app-control-for-business/operations/event-id-explanations)、
[SUMO 高速公路合流模型](https://sumo.dlr.de/docs/Simulation/Motorways.html)。
