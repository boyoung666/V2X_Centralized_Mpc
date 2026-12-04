"""SUMO 启动、感知、执行与评测由公共框架负责，学生实现此接口。"""
from abc import ABC, abstractmethod


class BaseController(ABC):
    def __init__(self, name: str):
        self.name = name
        # 仿真框架在 initialize 前填充。
        self.simulation_step_length = 0.1
        self.network_info = {}

    def initialize(self):
        """可选：初始化模型、算法参数、内部记忆。"""

    @abstractmethod
    def step_control(self, current_step: int, observations: dict) -> dict:
        """
        单位：秒、米、m/s、占有率百分比。
        cav_states: CAV 位置、速度、加速度、道路 / 车道、车道内位置、
                    前车 (ID, 净间距) 及车载感知的前车速度；无前车 leader=None。
        loop_data: 三个断面跨主线车道聚合的滚动检测值；空窗口 speed=-1。
        edge_data: 路段速度、车辆数、停车数、密度。
        ramp_data: 两座匝道的车辆数、停车数及信号状态。
        vsl_states / meter_states: 各限速区当前限速 / 匝道当前灯色。
        v2v_neighbors: 每辆 CAV 在 150m 半径内的邻居 CAV ID。
        sim_time / step_length / network_info: 时间与公共路网元数据。

        返回动作字典，各部分可省略，省略表示保持已有状态。
        vsl_commands: {"vsl_1": 限速}，范围 (0, 路网默认限速]。
        meter_commands: {"ramp1_meter": "G" 或 "r" 或 "y"}。
        cav_commands: {ID: {"target_speed": 速度, "target_lane": 车道索引}}。
        target_speed=-1 交还 SUMO 跟驰；内部连接上不执行换道。
        速度、信号与 VSL 指令持续有效；SUMO 安全检查保持开启。
        此全局接口用于 baseline / group1 / group3；group2 使用框架逐节点调用的
        vehicle_step / ramp_step，局部观测与通信规则见 distributed_runtime.py。
        """
        raise NotImplementedError

    def finalize(self):
        """可选：输出算法内部日志、释放资源。"""
