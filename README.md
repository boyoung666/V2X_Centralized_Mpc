# v2x-centralized-mpc

[个人私有 GitHub 仓库](https://github.com/boyoung666/v2x-centralized-mpc)

个人私有仓库：车路协同课程第一组集中式 MPC 项目。源代码、SUMO 路网、实验数据、报告和图表统一保存在本仓库，历史版本通过 Git 管理。

# 《车路协同控制》课程项目

对应《大作业.html》：2 km 单向三车道走廊、约 800 m / 1400 m 两座入口匝道、混合 HDV / CAV、两处 VSL 和两座匝道信号灯。
合流区增加一条辅助车道，随后恢复三车道；匝道车辆通过换道完成汇入。

**本目录为第一组开发副本。** 第一组 MPC 已实现；2026-11-29 修正 CTM 几何，并在仿真导出中增加可选诊断与算法指纹。修复前成绩不能作为当前代码成绩，见 `report/修复验证_20261129.md`。

**课程提交的主要学生文件是自己组的控制器文件。** 路网、车流、数据采集、执行接口、评测、导出和基线均已提供。

## 1. 安装和启动

当前学生环境统一支持 **Windows 10 / 11（64 位）**，单独安装 **Python 3.12.x（64 位）** 和 **SUMO 1.27.1（64 位）**。
不要求 Anaconda / Conda，不要求学生新建虚拟环境。教师本机 `daily-data` 是已有验证环境，不是学生安装步骤。

1. 从 [Python 官方 3.12.10 下载页](https://www.python.org/downloads/release/python-31210/) 选择 `Windows installer (64-bit)`，
   安装时勾选 `Add python.exe to PATH`。已有 64 位 Python 3.12.x 时可直接使用。
2. 从 [SUMO 官方下载页](https://eclipse.dev/sumo/docs/Downloads.html#windows) 安装 `sumo-win64-1.27.1.msi` 标准版。
   安装目录应包含 `bin`、`tools`、`data`。无需安装 extra 版或每日开发版。
3. 解压学生发放包，在课程目录打开 PowerShell，先自检，再运行基线。

```powershell
cd "D:\课程\v2x_course"  # 替换为自己的解压目录
python --version
python run_simulation.py --check
python run_simulation.py --controller baseline
python run_simulation.py --controller baseline --gui
```

框架优先识别 `SUMO_HOME`，再识别 Windows 常见安装目录
`C:\Program Files (x86)\Eclipse\Sumo` / `C:\Program Files\Eclipse\Sumo`。
自定义安装目录时，可以在当前 PowerShell 窗口设置后再运行：

```powershell
$env:SUMO_HOME = "D:\软件\SUMO"  # 替换为包含 bin 和 tools 的安装根目录，不是 bin 子目录
python run_simulation.py --check
```

也可以在 Windows 用户环境变量中永久设置 `SUMO_HOME`，设置后重新打开终端。
无需把本机安装路径写入课程代码。`SUMO_HOME` 错误时会明确报出缺失文件，而不偷偷切换到另一份 SUMO。
框架也保留教师已有 Python SUMO 包和 PATH 的查找入口；显式 `--sumo-binary <程序路径>` 可用于排查环境。
默认直接加载 SUMO 自带的 `tools/traci`，学生不必再用 pip 安装一份 SUMO。
只有自检提示无法加载 Python 接口时，才运行 `python -m pip install -r requirements.txt`。
此文件仅包含 TraCI / sumolib，不安装 SUMO 主程序；学生算法需要额外求解器时自行声明依赖。
默认使用无界面 SUMO，`--gui` 打开 GUI 并自动开始。
Windows 下会为当前程序进程补齐 SUMO 的 DLL 搜索路径，并兼容教师已有 Conda 环境，不修改系统 PATH。
如果 `python` 无法识别，请重新打开终端并检查 Python 的 PATH；若启动了其他版本，可使用 `py -3.12` 替代上述 `python`。
如系统仍提示 `0xC0E90002`，请检查 Windows Code Integrity 日志中的具体阻止项；
该错误可能阻止 SUMO 的图形依赖加载。使用符合本机安全策略的 SUMO 安装，不需要关闭系统安全功能。

短时调试：`python run_simulation.py --duration 90 --drain-duration 180`。
`--duration` 截取原场景前 N 秒；90 秒只覆盖预热，正式比较使用默认 1800 秒。
需求结束后最多继续排空 900 秒；未排空的结果会明确标记，避免用截断成绩冒充完整结果。

## 2. 学生实现位置

| 组别 | 唯一需要修改的文件 | 核心工作 |
|---|---|---|
| group1 | `controllers/group1_centralized.py` | 全局优化 / MPC，协调 VSL 和两座匝道 |
| group2 | `controllers/group2_distributed.py` | 局部通信、协同让隙与本地匝道反馈 |
| group3 | `controllers/group3_hierarchical.py` | 低频宏观目标、高频微观跟踪与跨层补偿 |

老师原始包的三个文件均为空算法模板。本目录第一组已实现 MPC，第二、三组仍保留模板。
第一组已设置 `self.algorithm_implemented=True`；其他组完成算法后再设置。
未完成模板也可以运行检查接口，但不会被标记为可正式比较的算法。

```text
python run_simulation.py --controller group1 --gui
python run_simulation.py --controller group2
python run_simulation.py --controller group3
```

`initialize()` 可准备固定参数 / 求解器，`finalize()` 可清理资源。
group1 / group3 使用 `step_control(step, observations)`；group2 使用下文的逐车辆 / 匝道接口。
仿真框架在初始化前提供 `self.simulation_step_length` 和 `self.network_info`。
默认步长 0.1 秒：group1 每 10 步，group3 宏观每 100 步、微观每步。
学生可以在自己文件内调整算法周期，不需要修改仿真主程序。

## 3. 观测与动作

所有速度为 m/s，位置 / 距离为米，时间为秒，占有率为百分比；100 km/h 约为 27.78 m/s。
group1 / group3 的完整字段说明在 `base_controller.py`。全局观测包括：

- `cav_states`：所有 CAV 的位置、速度、加速度、道路 / 车道、车道内位置及前车信息。
- `loop_data`：上游和两处瓶颈主线跨三车道聚合的最近 10 秒线圈数据。无有效速度样本时 `speed=-1`、`valid=False`。
- `edge_data`：各路段平均速度、车辆数、停车数和每车道密度。
- `ramp_data`：各匝道入口段的车辆数、停车数和灯色。
- `vsl_states`、`meter_states`：当前限速和灯色。
- `v2v_neighbors`：150 m 通信范围内的邻居 CAV；这里只提供拓扑，没有编队 / 让隙算法。

**group2 不接收上述全局观测**，由框架提供下面的局部接口。
HDV 完整状态用于教师评测，不提供在 `cav_states` 中；CAV 前车观测可以包含车载感知的 HDV 速度。
车道索引随路段变化：普通主线为 0/1/2，合流段辅助车道为 0、主线为 1/2/3。

group1 / group3 返回以下三个动作字典，可留空或省略：

```python
return {
    "vsl_commands": {},      # VSL ID -> 目标限速
    "meter_commands": {},    # 匝道灯 ID -> "G" / "r" / "y"
    "cav_commands": {},      # CAV ID -> target_speed / target_lane
}
```

VSL 对应车道组由框架执行，不需要调用 TraCI 的 VSL 修改函数。
命令持续有效；省略表示保持之前的目标。CAV `target_speed=-1` 交还 SUMO 跟驰控制。
内部连接道路上换道指令会跳过，车辆正常路段上的车道越界会报出具体错误。
SUMO 跟驰、避碰和换道安全检查保持开启，学生无需关闭这些检查。

### group2：局部观测与通信接口

学生只编辑 `controllers/group2_distributed.py`，填写两个方法：

```python
def vehicle_step(self, local_observation, inbox, local_memory):
    return {}, [], local_memory  # 本车动作、待发送消息、更新后的本车记忆

def ramp_step(self, local_observation, local_memory):
    return {}, local_memory     # 本匝道动作、更新后的本匝道记忆
```

框架每 0.1s 对每辆在网 CAV 和两座匝道分别调用，学生无需编写逐车循环或通信路由。
同一步的所有节点使用同一时刻快照，输入字典为值拷贝。`local_memory` 初始为 `{}`，
由框架按车辆 ID / 匝道 ID 独立保存；车辆离开后删除。返回的记忆须为可深拷贝的字典。
共享 `self` 属性只用于固定参数，禁止用 `self` / 模块全局变量 / 文件交换节点动态信息。
`self.network_info` 提供公共静态路网结构，包括道路、车道长度、默认限速和合流位置，包含完整地图是允许的。

车辆局部输入字段：

| 字段 | 内容 |
|---|---|
| `node_id` | 本车 ID |
| `ego` | 本车位置、速度、加速度、车型、车长、道路、车道索引 / 位置 / 长度、当前允许速度及感知范围内前车 |
| `sensed_vehicles` | 欧氏距离 ≤100m 的 HDV / CAV 的可感知状态，包含车长，不含其内部记忆或消息 |
| `communication_neighbors` | 欧氏距离 ≤150m 的邻居 CAV ID；不直接公开邻居完整状态 |
| `current_step` / `sim_time` / `step_length` | 当前步、仿真时间、统一步长 |
| `sensing_range_m` / `communication_range_m` | 100m / 150m |

感知采用理想、无遮挡的圆形范围模型，可用于判断前车或相邻车道间隙；HDV 能被感知但不能发送 V2V 消息。
本车前车超出感知范围时 `leader=None`、`leader_speed=None`。范围内 CAV 可以通过 V2V 交换计划和状态。
车辆动作直接填写 `{"target_speed": ..., "target_lane": ...}`，字段可省略；不填车辆 ID，框架只应用到本车。
空动作保持之前的命令，`target_speed=-1` 释放人为调速。车辆不能控制其他车辆、匝道灯或 VSL。

每条待发送消息格式为 `{"recipient": 邻居ID或None, "payload": JSON字典}`：

- `recipient=None` 或省略向发送时范围内邻居广播；填写 ID 则单播。
- `payload` 由学生定义，须为可 JSON 序列化的字典，不允许 NaN / 无穷大。
  每辆车每步最多 16 条，每条 payload 的默认 JSON 编码 UTF-8 长度最多 4096 字节。
- 消息在下一步（0.1s 后）投递，每条只投递一次；发送和接收时均要求双方为在网 CAV 且距离 ≤150m。
  未知 ID、HDV、远处车辆、离网车辆均不投递；学生不会获得远处 ID 的存在性反馈。
- `inbox` 每条含 `sender`、`sent_time`、`received_time` 和 `payload`；发送者与时间由框架填写。
  框架不自动转发，多跳协同需学生用收到的消息自行设计转发和去重。

这是理想 V2V 教学模型：范围内可靠投递，采用固定一步时序，不模拟随机丢包、信道干扰或带宽竞争。
这些范围和时序是框架统一实验条件，原 HTML 没有规定具体数值，学生不需要修改 `config.py`。

匝道局部输入只包含本节点 `node_id`、时间字段、`ramp_edge`、`detector_id`、
对应 `ramp_data`、本信号 `signal` 和附近主线 `detector`：

| 匝道节点 | 本地入口段 | 可读取主线检测器 |
|---|---|---|
| `ramp1_meter` | `ramp1_app` | `loop_bottleneck1` |
| `ramp2_meter` | `ramp2_app` | `loop_bottleneck2` |

匝道动作是 `{}` 或 `{"signal": "G" / "r" / "y"}`，框架只应用到本匝道。
group2 的 VSL 保持场景默认限速。车辆和匝道的错误动作 / 消息会明确报错并清理仿真。
全局交通数据仍由教师评测模块采集，不进入 group2 的节点接口。

这里实施的是接口信息隔离，**不是不可信 Python 代码的安全沙箱**。
学生不得自行调用 TraCI、修改框架或绕过消息接口共享动态状态；这部分由作业规则和代码检查落实。
`summary.json` 会记录 `information_model=local_nodes`、通信范围、时序及消息发送 / 投递 / 丢弃计数。

## 4. 统一车流

主线固定 3600 veh/h，默认 CAV 占比 40%。两座匝道采用以下需求，需求与匝道信号放行控制分别设置。

| 秒数 | 匝道1 veh/h | 匝道2 veh/h |
|---|---:|---:|
| 0–300 | 225 | 100 |
| 300–600 | 1800 | 100 |
| 600–900 | 225 | 1450 |
| 900–1200 | 1800 | 1450 |
| 1200–1800 | 225 | 100 |

1800 秒内主线计划 1800 辆，匝道1计划 375 辆，匝道2计划 275 辆。
匝道时间平均需求为 750 / 550 veh/h；低峰预热、两次单独高峰、共同高峰和恢复阶段对应教学实验。
`network/corridor.rou.xml` 提供分段 flow，直接用 SUMO 加载配置也能运行。
Python 框架进一步生成固定车辆清单，固定每辆车的出发时刻、类型和路线；同 seed / 渗透率 / 时长下需求 SHA256 相同。
规划需求不等于实际插入流量；入口能力不足时，车辆在路网入口等待，评测会记录这部分等待。

## 5. 结果与评测口径

每轮结果单独保存在 `results/<控制器_种子_渗透率_时间>/`，避免覆盖：

- `summary.json`：汇总成绩、完整性、安全性、参数、需求 SHA256、算法源码 SHA256 和 SUMO 启动命令。第一组额外导出 `controller_diagnostics`，包含模型版本、元胞几何、参数覆盖和实际求解次数 / 失败数 / 时延均值 / P95 / 最大值。
- `metrics.csv`：每秒的速度、速度标准差、排队、入口等待、吞吐累计量和控制时延。
- `tripinfo.xml`：SUMO 行程记录，包含未完成车辆。
- `detectors.xml`：每 10 秒的原始检测数据。
- `demand.rou.xml`：这轮实际使用的固定车辆清单。
- `sumo_warnings.log`：SUMO 安全 / 拥堵诊断；异常运行另有 `failure.json`。

| 指标 | 口径 |
|---|---|
| TTS | 按 0.1s 积分的在网车辆时间 + 计划出发但尚未插入车辆的入口等待，单位 veh·h |
| 总延误 | SUMO `timeLoss` 总和 + 入口等待；与 TTS 分别报告 |
| 吞吐率 | 0–1800s 需求观测窗口内到达车辆数 / 窗口时长，折算 veh/h；短时调试用截取窗口 |
| 平顺性 | 每步在网车辆速度空间标准差的时间平均，另有每秒原始值 |
| 急刹 | 每辆车加速度从阈值外进入 `< -3.5 m/s²` 算一次；连续急刹不按每步重复计数 |
| 急刹率 | 每 1000 辆实际出发车辆的急刹事件数 |
| 实时性 | 每步学生决策的实际计算时延；group1 / group3 计整个 `step_control`，group2 计本步全部车辆 / 匝道回调时延之和，报告均值、P95、最大值；排除框架观测和消息路由 |

统一 `latency_*` 仍按每仿真步统计，包含非求解周期的空返回；第一组的 `controller_diagnostics.solve_latency_*` 只统计实际求解尝试（包括失败），两种均值不可混用。新增导出改变公共框架指纹，修复版必须重跑对应基线，不能与旧批次直接配对。

所有组使用相同需求和步长。残余车辆、碰撞、传送或未实现模板会影响 `valid_for_comparison`；不能只比较一个低 TTS 数字。
SUMO 提示合流段末端紧急停车，表示车辆未能及时找到合流间隙，这是该辅助车道终止场景的交通行为；
安全警告保留在日志中，碰撞和传送另行计数。程序异常会保存错误并清理连接。

## 6. 渗透率与扰动压力测试

**正式评测采用按指标比较，不设置权重或总分。** 固定种子 42 / 43 / 44、CAV 20% / 40% / 60%、正常 / 事故两类场景，共 18 个条件；完整口径见 `EVALUATION.md`。

```powershell
python run_experiments.py --formal --controllers baseline
python run_experiments.py --formal --controllers group1  # 算法完成后使用，自动加入对应基线
```

每次批测创建独立运行目录，并导出逐条件配对指标及三个种子的均值 / 标准差。
没有 `--formal` 的下面命令用于自定义调试和单场景测试：

```text
python run_experiments.py --controllers baseline group1 group2 group3 --seeds 42 43 44 --penetrations 0.2 0.4 0.6
python run_simulation.py --controller baseline --accident
python run_experiments.py --controllers baseline group1 --seeds 42 --penetrations 0.4 --accident
```

批测立即写入 `results/batch/batch_<时间>_<编号>/comparison.csv`；正式模式放在 `results/formal/`。
默认只测基线，学生完成算法后再加入对应组别。事故条件、实际触发时刻、版本和场景指纹均单独记录；不混用不同条件计算改善率。
扰动默认在 600s 后选取第一处合流段主线外侧车道上具有足够制动距离的车辆，停驶 300s。
未找到合适车辆时继续等待，报告实际发生时间；若最终没有发生，结果会标记为不可正式比较。
故障车辆的控制指令在停驶任务期间被保护，恢复后重新接受学生控制。

## 7. 框架检查与教师维护

```text
python -m unittest discover -s tests -v
```

真实 SUMO 接口回归（PowerShell）：

```powershell
$env:V2X_INTEGRATION = "1"
python -m unittest discover -s tests -v
```

Windows 命令提示符（cmd）使用 `set V2X_INTEGRATION=1` 后再运行测试命令。
测试覆盖固定需求、空模板、错误动作、局部感知 / 通信边界、节点独立记忆、消息时序 / 离网丢弃、
动作权限、真实执行器、异常清理和停驶恢复；测试探针仅用于检查接口，不提供三组算法答案。

现成 `.net.xml` 已随库提供，学生无需重建。
教师修改节点 / 道路 / 连接文件后，可执行 `python tools/prepare_network.py` 重新生成路网。
不要手动编辑生成的 `.net.xml` 内部路权结构。

验收记录见 `VALIDATION.md`；原课程说明在 `docs/course_assignment.html`。

## GitHub 版本管理

本项目只使用个人 Private 仓库，不添加协作者或公开发布。完成一批代码或报告修改后，运行相关检查，提交并推送到 GitHub；不再复制创建散落的备份目录。已有修复前文件保存在 Git 历史和 archive 标签中。

仓库保留当前完整 results/ 数据，后续实验结果只在有意义的阶段提交，不提交每秒变化的半成品。临时目录、Python 缓存及本地服务器凭据由 .gitignore 排除。

服务器配置使用 server.local.json（仅本机，已忽略），可以参考 server.example.json。也可设置 V2X_SERVER_HOST、V2X_SERVER_PORT、V2X_SERVER_USER、V2X_SERVER_PASSWORD 覆盖本地配置。密码不能写回源代码或提交记录。

当前实验仍按用户要求暂停。恢复实验需要用户明确要求，不会因上传 GitHub 自动启动。

历史标签：`archive/pre-geometry-fix-20261129` 保存修复前代码和报告；`archive/pre-learning-report-20261129` 保存图文学习报告改写前的旧稿。它们已替代原来的 E:/V2X_Control_backups 目录。
