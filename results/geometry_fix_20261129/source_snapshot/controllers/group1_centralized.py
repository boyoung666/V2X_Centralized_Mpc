"""第 1 组：集中式模型预测控制（MPC）。

文献框架（DOI 均已核对，对应关系见大作业报告）：
- 协调对象与滚动时域：Hegyi, De Schutter, Hellendoorn (2005), Transportation
  Research Part C, "Model predictive control for optimal coordination of ramp
  metering and variable speed limits" (DOI 10.1016/j.trc.2004.08.001)
- 预测模型：Daganzo (1994) 元胞传输模型 CTM 的需求-供给形式
  (DOI 10.1016/0191-2615(94)90002-7)
- 有限动作集（离散限速档 + 离散绿信比）：对应 Frejo et al. (2014),
  "Hybrid model predictive control for freeway traffic using discrete speed
  limit signals" (DOI 10.1016/j.trc.2014.06.005)；本实现用枚举代替
  MIQP 求解器，既避免第三方依赖，又保持毫秒级实时性。

控制结构（滚动时域三要素）：
1. 预测模型：5 个主线元胞（S1/M1/S2/M2/S3）+ 2 条匝道队列的状态由框架
   实测（edge_data 密度 / ramp_data 队列），边界需求在线估计；
   CTM 需求-供给递推，dt=5 s（满足 CFL：最短元胞 150 m / 100 km/h ≈ 5.4 s），
   预测时域 H=60 步 = 300 s。
2. 滚动优化：枚举有限动作集（两处 VSL 各 3 档 × 两处绿灯各 5 档，最多 225 个候选），
   在时域上 rollout，取
       J = Σ_t [ 预测在网车辆时间 + 入口等待超额 ] + λ·‖Δu‖²
   最小的候选；代价口径与评测 TTS 一致（车辆·小时）。
3. 反馈校正：每 1 s（10 步）用最新实测状态重解，只执行第一步动作。

下游供给通过元胞链天然耦合进上游决策——这正是"集中式全局协同"
相对两处局部反馈（ALINEA 式）的本质增益。
"""
import itertools
import os
import time
from collections import deque

from base_controller import BaseController
from metrics import percentile


class CentralizedController(BaseController):
    """集中式 MPC：CTM 预测 + 有限动作集滚动优化（学生实现区）。"""

    # ---------- 预测与动作集 ----------
    PREDICT_DT = 5.0            # 预测步长 (s)，CFL 限制
    # 时域 300 s：实测教训——120 s 短时域下，匝道排队代价立即发生而
    # 预防拥堵的收益要到高峰中后段才兑现，短时域系统性偏向"不动作"。
    HORIZON = 60                # 预测步数，可用 G1_MPC_HORIZON 覆盖
    # VSL 只保留浅三档（≥80 km/h）：实测持久深限速有害（合流2反而更差、
    # 主线全程延误），短暂浅位谐调才有利——与反馈版消融结论一致。
    VSL_LEVELS = (27.78, 25.0, 22.22)   # 100/90/80 km/h
    GREEN_LEVELS = (20, 15, 10, 5, 2)   # 绿灯秒数（周期20s）→1800/1350/900/450/180
    METER_PERIOD = 20.0         # 信号周期 (s)
    SATURATION = 1800.0         # 匝道饱和流率 (veh/h)
    RAMP_STORAGE = 40.0         # 单条匝道储存能力 (veh)，超出部分按入口等待计价
    METERS = ("ramp1_meter", "ramp2_meter")

    # ---------- CTM 元胞参数 ----------
    CELLS = ("main_sec1", "main_merge1", "main_sec2", "main_merge2", "main_sec3")
    CAP_LANE_MAIN = 2000.0      # 主线单车道通行能力 (veh/h)
    CAP_LANE_MERGE = 1400.0     # 合流元胞单车道能力（交织折减），可用 G1_MPC_CAP_MERGE 调
    K_JAM = 120.0               # 阻塞密度 (veh/km/lane)
    # 三角形 FD 自洽条件：k_crit = q_cap / v_free_nominal（否则需求支与
    # 供给支交点错位，会出现虚假均衡）。主线2000/100=20，合流1400/100=14。
    # 合流区容量跌落标定（第五轮，入流触发型）：
    # 现实的崩溃是"交织过载触发"——总入流≈5400 时合流冲突使放行跌到
    # 2500~3000，与密度无关（密度过低时上游会自动补流）。故触发条件用
    # 总入流而非密度：入流>5300 判为过载、放行×0.62（反推自实测
    # 2500~3000）；摩擦0.5 描述临界以下的渐进交织代价。
    # 关键性质：同时收紧两座匝道 → S2 需求下降 → 入流低于阈值 → 恢复，
    # 这正是"匝道配时协同创造空间"的机制。
    TRIGGER_INFLOW = 5100.0      # 交织过载触发入流 (veh/h)，可用 G1_MPC_TRIGGER 调
    DROP_FACTOR = 0.5           # 过载时放行能力系数，可用 G1_MPC_DROP 覆盖
    # 匝道摩擦：每辆汇入匝道车挤占的主线放行能力 (veh/h per veh/h)
    FRICTION = 0.5              # 可用 G1_MPC_FRICTION 调

    # ---------- 代价权重 ----------
    LAMBDA_MOVE = 0.4           # 控制移动惩罚（抑制抖动），可用 G1_MPC_LAMBDA 覆盖
    # VSL 驻留时间：改变后至少保持 N 个求解周期才允许再改。
    # 实测教训：在容量跌落边缘的短促 VSL 扰动会被交通流混沌放大
    # （几十秒的动作差异导致 TTS ±5），必须用驻留抑制抖动。
    VSL_DWELL = 30              # 驻留30个周期=30 s，可用 G1_MPC_DWELL 覆盖
    METER_DWELL = 30            # 匝道信号同样驻留，可用 G1_MPC_MDWELL 覆盖
    # 切换边际：当前动作享有代价减免，其他动作必须显著更优才切换——
    # 抑制"代价打平时的决策翻转"（实测需求噪声会让边际决策每秒翻转）
    SWITCH_MARGIN = 0.7          # 可用 G1_MPC_MARGIN 覆盖
    # 实测拥堵门控：瓶颈实测占有率低于该值时匝道锁定全绿，只有实测
    # 拥堵（≥门控值）才允许收紧——对应反馈版"紧急才介入"的结论；
    # 按各自瓶颈线圈分别门控，<=0 关闭门控。
    OCC_GATE = 16.0             # 可用 G1_MPC_GATE 覆盖（反馈版实测验证值）
    # VSL 实测门控（独立阈值，默认关闭）：实验记录——阈值10 能消除
    # seed44/60% 的"先发激活不退出"尾部（66.16→61.57），但同时砍掉
    # seed42/p0.4 的先发收益（75.50→80.17），三项净账为平——净收益不成立，
    # 故默认关闭、保留开关供复现（G1_MPC_VGATE=10）。
    VSL_GATE = 0.0              # 可用 G1_MPC_VGATE 覆盖，<=0 关闭

    # ---- 在线容量估计（ACD-MPC：自适应容量跌落 MPC）----
    # 现有交通 MPC 的容量/跌落参数离线标定且固定，而混合流真实容量随 CAV
    # 渗透率变化——固定参数会在高渗透率平顺流里"幻影预测过载"（实测
    # seed44/60% 曾 −31%）。这里在线识别真实容量：只用未饱和观测
    # (k ≤ k_sample_max) 的合流放行做滑动窗口极值估计，过载触发取
    # max(名义下限, 0.93×估计容量)——估计随实测抬升，幻影自然消失。
    # 对应 gap 文献：Cao2021(容量跌落入MPC,假设已知) / Li&Savla2308
    # (在线参数自适应,非容量) / Wei2026(渗透率不确定性)——组合点即本实现。
    CAP_WINDOW = 600.0           # 容量估计滑动窗 (s)
    K_SAMPLE_MAX = 20.0          # 只用 k≤该值的观测估容量 (veh/km/lane)
    CEMA = 0.1                   # 流量样本 EMA 系数：平滑瞬态尖峰
                                 # （k×v 在自由支上可瞬时超能力 40%），
                                 # 只保留"持续容量"信息；G1_MPC_CEMA
    TRIGGER_FRAC = 0.93          # 触发 = 0.93×估计容量（保留裕度），G1_MPC_TFRAC
    # 合流节点份额：匝道进入至少能挤占主线 γ×供给 的份额（当主线需求吃紧时），
    # 主线取剩余——匝道的进入会直接挤占主线空间，这正是"匝道配时
    # 能为主线创造空间"的机制来源（原"主线优先取剩余"模型里该机制缺失）。
    GAMMA = 0.2                 # 可用 G1_MPC_GAMMA 调

    # ---- 创新层 L1：扰动观测器 / 偏移消除 MPC（offset-free）----
    # 模型对合流放行能力的系统性偏差（摩擦、跌落、交织细节）用一个加性
    # 偏置 d 吸收：d 由"实测放行 - 模型预测放行"的残差经小增益观测器
    # 在线更新，并加回预测模型的合流能力项。等价于给 MPC 装积分作用
    # （ALINEA 的鲁棒性来源），但保留在预测框架内。
    DIST_GAIN = 0.0             # 观测器增益 L（G1_MPC_DGAIN；0=关闭）。
                                # 实测：三种子下 d 外溢到自由流会拉低吞吐，
                                # 开启后头部/尾部互抵（详见报告复现矩阵）。
    # ---- 创新层 L1'（改进版）：在线跌落系数辨识（drop-factor identification）----
    # 原加性偏置与既有"跌落×0.5"重复补偿（拥堵段过度悲观）；改为直接辨识
    # 跌落系数本身：仅当过载触发且拥堵时可测放电量/未跌落能力 → 更新 δ̂。
    # 未跌落区完全不改（保住正式#2 的行为），只修正"跌多深"。
    # 文献 gap：Cao2021 把跌落纳入 MPC 但假设系数已知——这里补"在线辨识"。
    DROP_GAIN = 0.03            # 辨识增益（G1_MPC_DROPGAIN）——三种子扫描最优
                                # （0.05→6.24%、0.03→7.23%、0.02→6.29%、0.01→4.44%）
    DROP_MIN = 0.25             # δ̂ 下界（G1_MPC_DROPMIN）
    DROP_MAX = 0.85             # δ̂ 上界（G1_MPC_DROPMAX）
    # ---- 创新层 L2'（改进版）：门控滞回带（约束形式，非代价形式）----
    # 占用率越 16% 开门、回落到 16%−HYST 才关门。实测：单独滞回对 p0.6
    # 有害（66.16→80.88）、在跌落辨识开启时无差别（N1=N2），故默认0。
    GATE_HYST = 0.0             # 滞回宽度 %（G1_MPC_GATEHYST）
    DIST_LIMIT_FRAC = 0.25      # 偏置限幅 = ±该比例×名义能力（G1_MPC_DLIM）
    # ---- 创新层 L2：占有率带软约束（预测版 ALINEA）----
    # 占用率标定：每车道 5m 车长时 occ% ≈ OCC_PER_DENSITY×k
    # （正式批测基线回归：合流1 0.54k、合流2 0.43k，取 0.5）。
    OCC_PER_DENSITY = 0.5       # occ% per (veh/km/lane)（G1_MPC_OCCK）
    BAND_LO = 10.0              # 带下界 %（低于则轻微惩罚"过度限制"）
    BAND_HI = 16.0              # 带上界 %（高于则惩罚，16% 为门控同源目标）
    BAND_W = 0.0                # 带惩罚权重（G1_MPC_BANDW；实测"占用率带作为
                                # 代价项"惩罚高占用=惩罚吞吐，头部条件灾难性
                                # 恶化（120.34），故默认关闭、仅留作复现）
    # L2'（替代编码）：无谓饥饿惩罚——合流未拥堵（k ≤ k_crit）时仍在压
    # 匝道只会白白排队（实测过限制病灶），按排队车辆数计价。
    # 只惩罚"没有收益的收紧"，不惩罚"拥堵时的必要收紧"，与吞吐不冲突。
    STARVE_W = 0.0              # 每排队车每步权重（G1_MPC_STARVE，0=关）
    # 预测折扣：第 i 步代价乘以 DISCOUNT^i（1.0=不折扣）。远期预测越来越不可信
    # （我们假设来车量恒定），折扣让长时域不至于被远期误差带偏——这是 MPC
    # 处理"远期不可信"的标准做法。G1_MPC_DISCOUNT
    DISCOUNT = 1.0

    def __init__(self):
        super().__init__(name="Group1_Centralized")
        self.algorithm_implemented = True  # 算法已完成，纳入正式比较
        self.control_interval = 10  # 每 10 步（1 s）求解一次

        # 运行期由 initialize 填充
        self.length_km = []      # 各元胞长度 (km)
        self.lanes = []          # 各元胞车道数
        self.n_cell = []         # 各元胞车道·km（密度->车辆数换算）
        self.vfree_default = []  # 无 VSL 时的自由流速度 (km/h)
        self.k_crit_cell = []    # 各元胞临界密度 = q_cap / v_f (veh/km/lane)
        self.q_lane = []         # 各元胞单车道名义能力 (veh/h)
        self.w_lane = []         # 拥堵波速斜率 (km/h/(veh/km/lane))
        self.dem_main = None     # 主线边界需求估计 (veh/h)
        self.queue_history = {"ramp1_meter": [], "ramp2_meter": []}  # (t, q) 估计匝道需求
        self.dem_ema = {"ramp1_meter": None, "ramp2_meter": None}  # 满载前需求滑动平均
        # 在线容量估计：各合流元胞未饱和放行的滑动窗口 (t, flow)
        self.merge_flow = {"main_merge1": deque(), "main_merge2": deque()}
        # L1 偏置观测器状态：d（veh/h）与上一轮模型首步放行预测（对比用）
        self.dist_bias = {"main_merge1": 0.0, "main_merge2": 0.0}
        self.last_pred_out = None   # {"main_merge1": out, "main_merge2": out}
        self.dist_events = 0        # 观测器更新次数（诊断用）
        self.meas_ema = {"main_merge1": None, "main_merge2": None}  # 实测放行平滑
        self.last_rate = {"ramp1_meter": self.SATURATION,
                          "ramp2_meter": self.SATURATION}
        self.prev_green = {"ramp1_meter": 20.0, "ramp2_meter": 20.0}
        self.meter_state = {"ramp1_meter": "G", "ramp2_meter": "G"}
        self.solve_count = 0
        self.solve_ms_total = 0.0
        self.solve_ms_max = 0.0
        self.solve_latencies_ms = []  # 仅记录实际求解，排除非控制周期的空返回
        self.error_count = 0

        # 消融/调参开关（正式评测不设置，即为定稿配置）
        self.disable_vsl = self.disable_meter = False
        self.disable_cav = self.disable_lane = False

    # ------------------------------------------------------------------
    def initialize(self):
        info = self.network_info or {}
        lanes = info.get("lanes", {})
        edge_lanes = info.get("edge_lanes") or {}

        # 消融开关与调参覆盖（先于元胞参数构建，供能力计算使用）
        disabled = {x.strip() for x in
                    os.environ.get("G1_DISABLE", "").split(",") if x.strip()}
        unknown = disabled - {"vsl", "meter", "cav", "lane"}
        if unknown:
            raise ValueError(f"G1_DISABLE 含未知子模块：{sorted(unknown)}")
        self.disable_vsl = "vsl" in disabled
        self.disable_meter = "meter" in disabled
        # cav/lane 引导已被消融否决（见报告4.2），保留开关仅为兼容旧命令
        self.disable_cav = True
        self.disable_lane = True
        self.horizon = self._env_int("G1_MPC_HORIZON", self.HORIZON)
        self.lambda_move = self._env_float("G1_MPC_LAMBDA", self.LAMBDA_MOVE)
        self.discount = self._env_float("G1_MPC_DISCOUNT", self.DISCOUNT)
        self.cap_lane_merge = self._env_float("G1_MPC_CAP_MERGE", self.CAP_LANE_MERGE)
        self.drop_factor = self._env_float("G1_MPC_DROP", self.DROP_FACTOR)
        self.trigger_inflow = self._env_float("G1_MPC_TRIGGER", self.TRIGGER_INFLOW)
        self.friction = self._env_float("G1_MPC_FRICTION", self.FRICTION)
        self.gamma = self._env_float("G1_MPC_GAMMA", self.GAMMA)
        self.vsl_dwell = self._env_int("G1_MPC_DWELL", self.VSL_DWELL)
        self.vsl_hold = [0, 0]   # 各 VSL 的剩余驻留周期
        self.meter_dwell = self._env_int("G1_MPC_MDWELL", self.METER_DWELL)
        self.meter_hold = {"ramp1_meter": 0, "ramp2_meter": 0}
        self.switch_margin = self._env_float("G1_MPC_MARGIN", self.SWITCH_MARGIN)
        self.occ_gate = self._env_float("G1_MPC_GATE", self.OCC_GATE)
        self.trigger_frac = self._env_float("G1_MPC_TFRAC", self.TRIGGER_FRAC)
        self.dist_gain = self._env_float("G1_MPC_DGAIN", self.DIST_GAIN)
        self.dist_limit_frac = self._env_float("G1_MPC_DLIM", self.DIST_LIMIT_FRAC)
        self.occ_per_density = self._env_float("G1_MPC_OCCK", self.OCC_PER_DENSITY)
        self.band_lo = self._env_float("G1_MPC_BANDLO", self.BAND_LO)
        self.band_hi = self._env_float("G1_MPC_BANDHI", self.BAND_HI)
        self.band_w = self._env_float("G1_MPC_BANDW", self.BAND_W)
        self.starve_w = self._env_float("G1_MPC_STARVE", self.STARVE_W)
        self.drop_gain = self._env_float("G1_MPC_DROPGAIN", self.DROP_GAIN)
        self.drop_min = self._env_float("G1_MPC_DROPMIN", self.DROP_MIN)
        self.drop_max = self._env_float("G1_MPC_DROPMAX", self.DROP_MAX)
        self.gate_hyst = self._env_float("G1_MPC_GATEHYST", self.GATE_HYST)
        # 在线跌落系数辨识状态（初始化为固定跌落系数，保证默认行为不变）
        self.drop_obs = {"main_merge1": self.drop_factor,
                         "main_merge2": self.drop_factor}
        self.gate_open = {"ramp1_meter": False, "ramp2_meter": False}
        self.cap_window = self._env_float("G1_MPC_CAPWIN", self.CAP_WINDOW)
        self.cema = self._env_float("G1_MPC_CEMA", self.CEMA)
        self.vsl_gate = self._env_float("G1_MPC_VGATE", self.VSL_GATE)
        self.flow_ema = {"main_merge1": None, "main_merge2": None}

        for edge in self.CELLS:
            ids = edge_lanes.get(edge) or []
            if not ids:
                raise ValueError(f"MPC 元胞缺少路段：{edge}")
            self.lanes.append(len(ids))
            # 框架密度以所有车道长度之和归一化，不能再乘一次车道数。
            lane_km = sum(lanes[i]["length"] for i in ids) / 1000.0
            self.length_km.append(lane_km / len(ids))  # 元胞平均纵向长度 (km)
            self.n_cell.append(lane_km)  # 车道·km；density * n_cell = 实际车辆数
            # 无 VSL 元胞的自由流速度 (m/s -> km/h)
            v_nominal = min(lanes[i]["default_speed"] for i in ids) * 3.6
            self.vfree_default.append(v_nominal)
            q_lane = (self.cap_lane_merge if "merge" in edge else self.CAP_LANE_MAIN)
            self.q_lane.append(q_lane)
            # 自洽三角形 FD：k_crit = q_cap / v_f；w = q_cap / (k_jam - k_crit)
            k_crit = q_lane / v_nominal
            self.k_crit_cell.append(k_crit)
            self.w_lane.append(q_lane / (self.K_JAM - k_crit))

        print(f"[{self.name}] MPC 就绪：1s 滚动求解 | CTM 元胞={len(self.CELLS)} "
              f"| 时域={self.horizon}步×{self.PREDICT_DT:g}s={self.horizon * self.PREDICT_DT:g}s "
              f"| 动作集={len(self.VSL_LEVELS)}×{len(self.VSL_LEVELS)}×"
              f"{len(self.GREEN_LEVELS)}×{len(self.GREEN_LEVELS)} | λ={self.lambda_move:g} "
              f"| 过载跌落={self.drop_factor:g}@入流>{self.trigger_inflow:g}"
              f"| 带=[{self.band_lo:g},{self.band_hi:g}]% w={self.band_w:g}"
              f"| δ辨识L={self.drop_gain:g} 门控滞回={self.gate_hyst:g}"
              + (f" | 消融禁用：{sorted(disabled)}" if disabled else ""))

    @staticmethod
    def _env_int(name, default):
        raw = os.environ.get(name)
        if raw is None:
            return default
        try:
            return int(raw)
        except ValueError as error:
            raise ValueError(f"{name}={raw!r} 不是整数") from error

    @staticmethod
    def _env_float(name, default):
        raw = os.environ.get(name)
        if raw is None:
            return default
        try:
            return float(raw)
        except ValueError as error:
            raise ValueError(f"{name}={raw!r} 不是数值") from error

    # ------------------------------------------------------------------
    # 在线需求估计
    def _estimate_demands(self, observations, now):
        """主线边界需求 + 两条匝道需求 (veh/h)。"""
        edges = observations.get("edge_data") or {}
        s1 = edges.get("main_sec1") or {}
        speed = s1.get("speed", -1)
        density = s1.get("density_veh_km_lane")
        # 主线需求只在 VSL_1 未激活或 S1 已排空时更新（激活且有车时
        # S1 通行量被限速压低，直接当需求会低估真实来流；
        # S1 排空说明上游已无车，此时测得≈0才是真实需求，如需求结束段）
        vsl1 = (observations.get("vsl_states") or {}).get("vsl_1", 27.78)
        if speed and speed > 0 and density and density >= 0 \
                and (vsl1 >= 27.78 or density < 1.0):
            measured = density * speed * 3.6 * self.lanes[0]
            if self.dem_main is None:
                self.dem_main = measured
            else:
                self.dem_main = 0.25 * measured + 0.75 * self.dem_main
        if self.dem_main is None:
            self.dem_main = 3600.0  # 场景主线标称需求

        demands = {}
        ramps = observations.get("ramp_data") or {}
        for index, meter in enumerate(self.METERS, start=1):
            queue = float((ramps.get(meter) or {}).get("vehicle_count", 0))
            history = self.queue_history[meter]
            history.append((now, queue))
            while len(history) > 2 and now - history[0][0] > 30.0:
                history.pop(0)
            # 队列微分 + 实际放行速率 -> 到达需求；队列很小时按比例缩放，
            # 避免"绿灯满放"状态下把放行速率误当成到达需求。
            # 历史元素为 (时间, 队列)
            t_prev, q_prev = history[0]
            dqdt = (queue - q_prev) * 3600.0 / max(1.0, now - t_prev) if now > t_prev else 0.0
            out_est = self.last_rate[meter] * min(1.0, queue / 10.0)
            raw = min(3000.0, max(0.0, dqdt) + out_est)
            ema = self.dem_ema[meter]
            if 2.0 < queue < 35.0:
                # 可靠区间：滑动平均抑制窗口微分噪声（实测噪声会让决策翻转）
                ema = raw if ema is None else 0.25 * raw + 0.75 * ema
                self.dem_ema[meter] = ema
                demand = ema
            elif queue >= 35.0:
                # 满载：微分归零（多余需求积压在入口不可见），冻结并托底
                demand = max(raw, ema) if ema is not None else raw
            else:
                # 队列近空：需求≈实际放行（低峰时≈0，对合流预测不敏感）
                demand = raw
            demands[index] = demand
        return self.dem_main, demands[1], demands[2]

    # ------------------------------------------------------------------
    def _update_capacity(self, observations, now):
        """在线容量估计（ACD-MPC 核心）：只用未饱和（k ≤ K_SAMPLE_MAX）的
        合流放行观测，先做 EMA 平滑（剔除瞬态尖峰、保留持续容量信息），
        再在滑动窗内取峰。崩溃期（k 大）观测被自然排除；高 CAV 渗透率
        抬升的真实持续容量会抬高过载触发线——幻影保护由此消除。"""
        edges = observations.get("edge_data") or {}
        for idx, cell in ((1, "main_merge1"), (3, "main_merge2")):
            window = self.merge_flow[cell]
            while window and now - window[0][0] > self.cap_window:
                window.popleft()
            data = edges.get(cell) or {}
            k = data.get("density_veh_km_lane")
            v = data.get("speed", -1)
            if k is None or v is None or k <= 2.0 or v <= 0:
                continue
            inst = k * v * 3.6 * self.lanes[idx]
            # 实测放行平滑（偏移观测器用；与 ACD 的"仅未饱和样本"不同，这里全量）
            ema_meas = self.meas_ema[cell]
            self.meas_ema[cell] = (inst if ema_meas is None
                                   else 0.2 * inst + 0.8 * ema_meas)
            if k > self.K_SAMPLE_MAX:
                continue
            ema = self.flow_ema[cell]
            ema = inst if ema is None else self.cema * inst + (1.0 - self.cema) * ema
            self.flow_ema[cell] = ema
            window.append((now, ema))

    def _trigger_for(self, cell):
        """过载触发线 = max(名义下限, TRIGGER_FRAC × 在线估计容量)。"""
        window = self.merge_flow[cell]
        cap_est = max((flow for _, flow in window), default=0.0)
        return max(self.trigger_inflow, cap_est * self.trigger_frac)

    # ------------------------------------------------------------------
    # CTM 滚动预测
    def _rollout(self, k0, q0, vsl1, vsl2, green1, green2,
                 dem_main, dem_r1, dem_r2, prev_action,
                 trig1=None, trig2=None, capture=None):
        """在时域上递推 CTM，返回预测代价（车辆·小时 + 移动惩罚 + 带惩罚）。

        动作在时域上零阶保持（只优化第一步动作，滚动时域每秒重解），
        因此能力/自由流速度整段不变，提出循环；移动惩罚只发生在首步。
        capture 非空时记录首步合流放行预测（供偏移观测器对比实测）。
        """
        dt_h = self.PREDICT_DT / 3600.0
        n, nL = self.lanes, self.n_cell
        if trig1 is None:
            trig1 = self.trigger_inflow
        if trig2 is None:
            trig2 = self.trigger_inflow
        k = list(k0)
        q1, q2 = q0
        rate1 = green1 / self.METER_PERIOD * self.SATURATION
        rate2 = green2 / self.METER_PERIOD * self.SATURATION
        jam = self.K_JAM

        # 自由流速度与元胞能力（时域内不变）。
        # 自洽三角形 FD：能力 = min(q_lane, v·k_crit)·n；供给斜率随之取值，
        # 保证需求支与供给支在能力点相交（修复两支错位导致的虚假均衡）。
        vfree = list(self.vfree_default)
        vfree[0] = vsl1 * 3.6
        vfree[2] = vsl2 * 3.6
        caps = [0.0] * 5
        wn = [0.0] * 5
        for i in range(5):
            cap_lane_i = self.q_lane[i]
            vcrit = vfree[i] * self.k_crit_cell[i]
            if vcrit < cap_lane_i:
                cap_lane_i = vcrit
            caps[i] = cap_lane_i * n[i]
            wn[i] = cap_lane_i / (jam - self.k_crit_cell[i]) * n[i]

        # 移动惩罚：零阶保持下只发生在首步（相对当前实际动作）。
        # 绿灯按全量程 20s 归一化（与 VSL 的 m/s 量纲不同，同除 5 会
        # 严重高估绿灯动作成本，导致配时永远选全绿）。
        pv1, pv2, pg1, pg2 = prev_action
        move = ((vsl1 - pv1) / 5.0) ** 2 + ((vsl2 - pv2) / 5.0) ** 2 \
            + ((green1 - pg1) / 20.0) ** 2 + ((green2 - pg2) / 20.0) ** 2

        cost = 0.0
        for step_idx in range(self.horizon):
            # 各元胞需求（非合流；总量 = v·k·车道数）
            d0 = vfree[0] * k[0] * n[0]
            d2 = vfree[2] * k[2] * n[2]
            d4 = vfree[4] * k[4] * n[4]
            if d0 > caps[0]:
                d0 = caps[0]
            if d2 > caps[2]:
                d2 = caps[2]
            if d4 > caps[4]:
                d4 = caps[4]
            # 各元胞供给 (veh/h)：k <= jam 保证 (jam-k) >= 0
            s0 = (jam - k[0]) * wn[0]
            s1 = (jam - k[1]) * wn[1]
            s2 = (jam - k[2]) * wn[2]
            s3 = (jam - k[3]) * wn[3]
            s4 = (jam - k[4]) * wn[4]
            if s0 > caps[0]:
                s0 = caps[0]
            if s1 > caps[1]:
                s1 = caps[1]
            if s2 > caps[2]:
                s2 = caps[2]
            if s3 > caps[3]:
                s3 = caps[3]
            if s4 > caps[4]:
                s4 = caps[4]

            # 边界入流（主线来流受 S1 供给约束）
            in_s1 = dem_main if dem_main < s0 else s0

            # 合流节点：匝道先取"份额"（信号限率 × 匝道需求 × γ供给份额下限），
            # 主线取剩余——匝道进入直接挤占主线供给（份额竞争）
            avail1 = dem_r1 + (q1 / dt_h if q1 > 0.0 else 0.0)
            share1 = s1 - d0
            if share1 < self.gamma * s1:
                share1 = self.gamma * s1
            f_ramp1 = rate1 if rate1 < avail1 else avail1
            if f_ramp1 > share1:
                f_ramp1 = share1
            if f_ramp1 < 0.0:
                f_ramp1 = 0.0
            f_main1 = d0 if d0 < s1 - f_ramp1 else s1 - f_ramp1
            if f_main1 < 0.0:
                f_main1 = 0.0

            avail2 = dem_r2 + (q2 / dt_h if q2 > 0.0 else 0.0)
            share2 = s3 - d2
            if share2 < self.gamma * s3:
                share2 = self.gamma * s3
            f_ramp2 = rate2 if rate2 < avail2 else avail2
            if f_ramp2 > share2:
                f_ramp2 = share2
            if f_ramp2 < 0.0:
                f_ramp2 = 0.0
            f_main2 = d2 if d2 < s3 - f_ramp2 else s3 - f_ramp2
            if f_main2 < 0.0:
                f_main2 = 0.0

            # 合流元胞放行能力：名义能力 - 匝道摩擦挤占；
            # 总入流超过在线估计的过载触发线时触发容量跌落——触发线来自
            # 在线容量估计（随真实容量/渗透率抬升），防止固定容量模型
            # 在平顺流里幻影预测过载。
            d1 = vfree[1] * k[1] * n[1]
            unbr1 = caps[1] - self.friction * f_ramp1
            fired1 = f_main1 + f_ramp1 > trig1
            eff1 = unbr1 * self.drop_obs["main_merge1"] if fired1 else unbr1
            if eff1 < 0.0:
                eff1 = 0.0
            if d1 > eff1:
                d1 = eff1
            if d1 < 0.0:
                d1 = 0.0
            d3 = vfree[3] * k[3] * n[3]
            unbr3 = caps[3] - self.friction * f_ramp2
            fired3 = f_main2 + f_ramp2 > trig2
            eff3 = unbr3 * self.drop_obs["main_merge2"] if fired3 else unbr3
            if eff3 < 0.0:
                eff3 = 0.0
            if d3 > eff3:
                d3 = eff3
            if d3 < 0.0:
                d3 = 0.0
            out_m1 = d1 if d1 < s2 else s2           # M1 -> S2
            out_m2 = d3 if d3 < s4 else s4           # M2 -> S3
            if capture is not None and step_idx == 0:
                capture["main_merge1"] = out_m1
                capture["main_merge2"] = out_m2
                capture["unbroken_m1"] = max(0.0, unbr1)
                capture["unbroken_m2"] = max(0.0, unbr3)
                capture["fired_m1"] = fired1
                capture["fired_m2"] = fired3

            # 元胞状态更新 (veh/h × h / (lanes × km) = veh/km/lane)
            nk0 = k[0] + dt_h * (in_s1 - f_main1) / nL[0]
            nk1 = k[1] + dt_h * (f_main1 + f_ramp1 - out_m1) / nL[1]
            nk2 = k[2] + dt_h * (out_m1 - f_main2) / nL[2]
            nk3 = k[3] + dt_h * (f_main2 + f_ramp2 - out_m2) / nL[3]
            nk4 = k[4] + dt_h * (out_m2 - d4) / nL[4]
            if nk0 < 0.0:
                nk0 = 0.0
            elif nk0 > jam:
                nk0 = jam
            if nk1 < 0.0:
                nk1 = 0.0
            elif nk1 > jam:
                nk1 = jam
            if nk2 < 0.0:
                nk2 = 0.0
            elif nk2 > jam:
                nk2 = jam
            if nk3 < 0.0:
                nk3 = 0.0
            elif nk3 > jam:
                nk3 = jam
            if nk4 < 0.0:
                nk4 = 0.0
            elif nk4 > jam:
                nk4 = jam
            k[0], k[1], k[2], k[3], k[4] = nk0, nk1, nk2, nk3, nk4

            q1 += dt_h * (dem_r1 - f_ramp1)
            if q1 < 0.0:
                q1 = 0.0
            q2 += dt_h * (dem_r2 - f_ramp2)
            if q2 < 0.0:
                q2 = 0.0

            # 代价：预测在网车辆时间（含匝道排队；排队超出储存能力的部分
            # 在现实中转为入口等待，评测口径与在网等价计费，故合并为 q 计）
            step_cost = (q1 + q2 + nL[0] * nk0 + nL[1] * nk1 + nL[2] * nk2
                         + nL[3] * nk3 + nL[4] * nk4) * dt_h
            # L2 占有率带软约束：把 ALINEA 的"目标占用率"写成预测态惩罚，
            # 上越（逼近容量跌落）与下越（过度限制、浪费能力）都罚，
            # 避免二值门控在阈值处的悬崖效应。
            occ1 = self.occ_per_density * nk1
            occ2 = self.occ_per_density * nk3
            band = 0.0
            if occ1 > self.band_hi:
                band += (occ1 - self.band_hi) ** 2
            elif occ1 < self.band_lo:
                band += (self.band_lo - occ1) ** 2
            if occ2 > self.band_hi:
                band += (occ2 - self.band_hi) ** 2
            elif occ2 < self.band_lo:
                band += (self.band_lo - occ2) ** 2
            step_cost += self.band_w * band
            # L2' 无谓饥饿惩罚：合流未拥堵却仍在排队 → 纯饿死，按车计价
            if self.starve_w > 0.0:
                if nk1 <= self.k_crit_cell[1]:
                    step_cost += self.starve_w * q1
                if nk3 <= self.k_crit_cell[3]:
                    step_cost += self.starve_w * q2
            # 远期折扣：DISCOUNT=1.0 时等价于原版（保证默认行为不变）
            cost += (self.discount ** step_idx) * step_cost

        return cost + self.lambda_move * move

    # ------------------------------------------------------------------
    def step_control(self, current_step: int, observations: dict) -> dict:
        actions = {"vsl_commands": {}, "meter_commands": {}, "cav_commands": {}}
        if current_step % self.control_interval != 0:
            return actions
        # 防御性校验：观测不完整时保持模板行为，不下发任何动作。
        loops = observations.get("loop_data")
        edges = observations.get("edge_data")
        ramps = observations.get("ramp_data")
        cavs = observations.get("cav_states")
        if not all(isinstance(item, dict) for item in (loops, edges, ramps, cavs)):
            return actions
        if any(group not in loops for group in
               ("loop_upstream", "loop_bottleneck1", "loop_bottleneck2")):
            return actions

        started = time.perf_counter()
        self.solve_count += 1
        try:
            self._solve_and_apply(observations, actions)
        except Exception as error:
            # 求解异常时保持既有动作（框架指令持续有效），不中断仿真；
            # 调参期打印前几次异常便于定位，之后低频打印避免刷屏。
            self.error_count += 1
            if self.error_count <= 5 or self.error_count % 100 == 0:
                print(f"[{self.name}] 求解异常 ×{self.error_count}: {error!r}")
            return actions
        finally:
            # 失败的求解也消耗时间，必须进入统计，不能只记录成功样本。
            elapsed = (time.perf_counter() - started) * 1000.0
            self.solve_latencies_ms.append(elapsed)
            self.solve_ms_total += elapsed
            self.solve_ms_max = max(self.solve_ms_max, elapsed)
        return actions

    def get_diagnostics(self):
        """补充实际求解统计；公共评测的每步调用耗时口径保持原样。"""
        return {
            "model_revision": "ctm_geometry_fix_20261129",
            "cell_length_km": dict(zip(self.CELLS, self.length_km)),
            "cell_lane_km": dict(zip(self.CELLS, self.n_cell)),
            "control_period_sec": self.control_interval * self.simulation_step_length,
            "prediction_horizon_sec": self.horizon * self.PREDICT_DT,
            "max_action_candidates": len(self.VSL_LEVELS) ** 2 * len(self.GREEN_LEVELS) ** 2,
            "solve_latency_scope": "actual_solve_attempts_including_failures",
            "solve_attempts": self.solve_count,
            "solve_failures": self.error_count,
            "solve_latency_mean_ms": self.solve_ms_total / self.solve_count if self.solve_count else 0.0,
            "solve_latency_p95_ms": percentile(self.solve_latencies_ms, 0.95),
            "solve_latency_max_ms": self.solve_ms_max,
            "parameter_overrides": {k: v for k, v in os.environ.items()
                                    if k.startswith("G1_MPC_") or k == "G1_DISABLE"},
        }

    def finalize(self):
        if self.solve_count:
            print(f"[{self.name}] MPC 求解 {self.solve_count} 次 | 单次均值 "
                  f"{self.solve_ms_total / self.solve_count:.2f} ms | P95 "
                  f"{percentile(self.solve_latencies_ms, 0.95):.2f} ms | 最大 "
                  f"{self.solve_ms_max:.2f} ms | 异常 {self.error_count} 次 "
                  f"| 跌落辨识 {self.dist_events} 次 "
                  f"δ=({self.drop_obs['main_merge1']:.2f},"
                  f"{self.drop_obs['main_merge2']:.2f})")

    def _solve_and_apply(self, observations, actions):
        edges = observations.get("edge_data") or {}
        now = float(observations.get("sim_time") or 0.0)

        # ---- 状态估计（实测）----
        k0 = []
        for cell in self.CELLS:
            density = (edges.get(cell) or {}).get("density_veh_km_lane")
            k0.append(min(self.K_JAM, max(0.0, float(density or 0.0))))
        ramps = observations.get("ramp_data") or {}
        q1 = float((ramps.get("ramp1_meter") or {}).get("vehicle_count", 0))
        q2 = float((ramps.get("ramp2_meter") or {}).get("vehicle_count", 0))
        dem_main, dem_r1, dem_r2 = self._estimate_demands(observations, now)

        # ---- L1' 在线跌落系数辨识（drop-factor identification）----
        # 只有"上一轮模型判定过载(fired) 且可测放电量"时才更新 δ̂：
        # δ̂ = 实测放电 / 未跌落能力（慢增益、限幅）。未跌落区完全不改，
        # 避免此前"加性偏置与跌落×0.5 重复补偿"的过度悲观（s42 退化根因）。
        if self.last_pred_out is not None:
            for idx, cell in ((1, "main_merge1"), (3, "main_merge2")):
                tag = "m1" if idx == 1 else "m2"
                unbroken = float(self.last_pred_out.get("unbroken_" + tag, 0.0))
                fired = bool(self.last_pred_out.get("fired_" + tag, False))
                measured = self.meas_ema.get(cell)
                if not fired or unbroken <= 100.0:
                    continue
                if measured is None or measured <= 50.0:
                    continue
                ratio = max(0.2, min(1.0, measured / unbroken))
                old = self.drop_obs[cell]
                new = (1.0 - self.drop_gain) * old + self.drop_gain * ratio
                self.drop_obs[cell] = max(self.drop_min, min(self.drop_max, new))
                self.dist_events += 1
        # 调试用：每 60 个控制周期（60 秒）打印一次 δ̂ 的当前估计，
        # 用于展示"在线辨识是在同一次运行里逐步收敛的"（G1_MPC_LOG=1 时）。
        if os.environ.get("G1_MPC_LOG") == "1" and self.solve_count % 60 == 0:
            print(f"[delta-hat t={now:.0f}s] "
                  f"{self.drop_obs['main_merge1']:.2f}, "
                  f"{self.drop_obs['main_merge2']:.2f}", flush=True)


        # ---- 当前实际动作（移动惩罚基准 + 消融/驻留限制）----
        vsl_states = observations.get("vsl_states") or {}
        cur1 = self._nearest_level(float(vsl_states.get("vsl_1", 27.78)))
        cur2 = self._nearest_level(float(vsl_states.get("vsl_2", 27.78)))
        # 驻留计时：改变后驻留周期内锁定该执行器
        if self.vsl_hold[0] > 0:
            self.vsl_hold[0] -= 1
        if self.vsl_hold[1] > 0:
            self.vsl_hold[1] -= 1
        for meter in self.METERS:
            if self.meter_hold[meter] > 0:
                self.meter_hold[meter] -= 1
        all_levels = list(range(len(self.VSL_LEVELS)))
        # 实测拥堵信号（配时门控与跌落实测武装共用）：模型负责算代价，
        # 实测负责"上膛"——容量跌落（模型的保护动机）只在该瓶颈实测
        # 占有率越阈后才启用。否则固定容量模型会在平顺流（如高 CAV
        # 渗透率）里幻影预测过载而全程压限速（seed44/60% 教训）。
        loops = observations.get("loop_data") or {}
        occ1 = float((loops.get("loop_bottleneck1") or {}).get("occupancy", 0.0))
        occ2 = float((loops.get("loop_bottleneck2") or {}).get("occupancy", 0.0))
        # 门控滞回带（L2' 改进版）：越 16% 开门，回落到 16%−HYST 才关门，
        # 抑制阈值附近的高频开合；HYST=0 时退化为原二值门控。
        for meter, occ_now in (("ramp1_meter", occ1), ("ramp2_meter", occ2)):
            if self.occ_gate <= 0 or occ_now >= self.occ_gate:
                self.gate_open[meter] = True
            elif occ_now < self.occ_gate - self.gate_hyst:
                self.gate_open[meter] = False
        gate1_open = self.occ_gate <= 0 or self.gate_open["ramp1_meter"]
        gate2_open = self.occ_gate <= 0 or self.gate_open["ramp2_meter"]
        # 在线容量估计 → 过载触发线（ACD-MPC）
        self._update_capacity(observations, now)
        trig1 = self._trigger_for("main_merge1")
        trig2 = self._trigger_for("main_merge2")
        # VSL 实测门控：占有率未越 VSL_GATE 时不允许新增限速，
        # 但允许从限速回到全速（挡住"先发激活后不退出"）；驻留锁定优先。
        def vsl_gated(cur, zone_occ, hold):
            if hold > 0:
                return [cur]                       # 驻留锁定
            if self.vsl_gate <= 0 or zone_occ >= self.vsl_gate:
                return all_levels                  # 实测越阈：交给优化
            if cur == 0:
                return [cur]                       # 已全速：保持
            return [0, cur]                        # 无实测拥堵：允许回全速

        choices1 = ([cur1] if (self.disable_vsl or self.vsl_hold[0] > 0)
                    else vsl_gated(cur1, occ1, self.vsl_hold[0]))
        choices2 = ([cur2] if (self.disable_vsl or self.vsl_hold[1] > 0)
                    else vsl_gated(cur2, occ2, self.vsl_hold[1]))
        prev_g1 = int(self.prev_green.get("ramp1_meter", 20.0))
        prev_g2 = int(self.prev_green.get("ramp2_meter", 20.0))
        all_greens = list(self.GREEN_LEVELS)

        def gated(prev, open_, hold):
            if hold > 0:
                return [prev]                       # 驻留锁定
            if open_:
                return all_greens                   # 实测拥堵：交给优化
            if prev == all_greens[0]:
                return [prev]                       # 已全绿：保持
            return [all_greens[0], prev]            # 缓解：允许回到全绿

        choices_g1 = ([prev_g1] if self.disable_meter
                      else gated(prev_g1, gate1_open,
                                 self.meter_hold["ramp1_meter"]))
        choices_g2 = ([prev_g2] if self.disable_meter
                      else gated(prev_g2, gate2_open,
                                 self.meter_hold["ramp2_meter"]))
        # 移动惩罚基准：VSL 用当前实测档位，绿灯用上一次下发的绿灯时长
        prev = (self.VSL_LEVELS[cur1], self.VSL_LEVELS[cur2],
                float(prev_g1), float(prev_g2))

        # ---- 滚动优化：有限动作集枚举 ----
        best_cost, best = float("inf"), None
        for lv1, lv2, g1, g2 in itertools.product(
                choices1, choices2, choices_g1, choices_g2):
            cost = self._rollout(k0, (q1, q2),
                                 self.VSL_LEVELS[lv1], self.VSL_LEVELS[lv2],
                                 float(g1), float(g2),
                                 dem_main, dem_r1, dem_r2, prev,
                                 trig1, trig2)
            # 切换边际：维持现状的动作享有减免，其他动作必须显著更优才切换
            if lv1 == cur1 and lv2 == cur2 and g1 == prev_g1 and g2 == prev_g2:
                cost -= self.switch_margin
            if cost < best_cost:
                best_cost, best = cost, (lv1, lv2, int(g1), int(g2))
        if best is None:
            return
        lv1, lv2, g1, g2 = best

        # 记录所选动作的模型首步放行预测（供下一轮偏移观测器对比实测）
        capture = {}
        self._rollout(k0, (q1, q2),
                      self.VSL_LEVELS[lv1], self.VSL_LEVELS[lv2],
                      float(g1), float(g2),
                      dem_main, dem_r1, dem_r2, prev,
                      trig1, trig2, capture=capture)
        self.last_pred_out = capture

        # 调试日志（G1_MPC_LOG=1 时打印动作切换事件）
        if os.environ.get("G1_MPC_LOG") == "1":
            if lv1 != cur1 or lv2 != cur2 or g1 != int(self.prev_green["ramp1_meter"]) \
                    or g2 != int(self.prev_green["ramp2_meter"]):
                print(f"[MPC t={now:.0f}s] VSL {self.VSL_LEVELS[cur1]:.1f}->{self.VSL_LEVELS[lv1]:.1f} / "
                      f"{self.VSL_LEVELS[cur2]:.1f}->{self.VSL_LEVELS[lv2]:.1f} | "
                      f"green {self.prev_green['ramp1_meter']:.0f}->{g1} / "
                      f"{self.prev_green['ramp2_meter']:.0f}->{g2} | "
                      f"k={[round(x,1) for x in k0]} q=({q1:.0f},{q2:.0f}) "
                      f"dem=({dem_main:.0f},{dem_r1:.0f},{dem_r2:.0f}) cost={best_cost:.3f}")

        # ---- 执行第一步动作 ----
        if not self.disable_vsl:
            if lv1 != cur1:
                actions["vsl_commands"]["vsl_1"] = self.VSL_LEVELS[lv1]
                self.vsl_hold[0] = self.vsl_dwell
            if lv2 != cur2:
                actions["vsl_commands"]["vsl_2"] = self.VSL_LEVELS[lv2]
                self.vsl_hold[1] = self.vsl_dwell
        for meter, green in (("ramp1_meter", g1), ("ramp2_meter", g2)):
            if self.disable_meter:
                break
            state = "G" if int(now) % int(self.METER_PERIOD) < green else "r"
            if state != self.meter_state[meter]:
                self.meter_state[meter] = state
                actions["meter_commands"][meter] = state
            if green != int(self.prev_green[meter]):
                self.meter_hold[meter] = self.meter_dwell
            self.prev_green[meter] = float(green)
            self.last_rate[meter] = green / self.METER_PERIOD * self.SATURATION

    def _nearest_level(self, value):
        return min(range(len(self.VSL_LEVELS)),
                   key=lambda i: abs(self.VSL_LEVELS[i] - value))
