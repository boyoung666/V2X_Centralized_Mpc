"""教师提供的局部观测、逐节点调度和 V2V 通信；不包含学生决策算法。"""
import json
import math
import time
from abc import abstractmethod
from copy import deepcopy

from base_controller import BaseController
from config import Config
from sumo_runtime import ActionValidationError, find_neighbors


class DistributedControllerBase(BaseController):
    """group2 使用节点接口；框架不会向本类传递全局动态观测。"""

    def step_control(self, current_step, observations):
        raise RuntimeError("分布式控制器必须由框架通过 vehicle_step / ramp_step 调用。")

    @abstractmethod
    def vehicle_step(self, local_observation, inbox, local_memory):
        """返回 (本车动作, 待发送消息列表, 更新后的本车记忆)。"""
        raise NotImplementedError

    @abstractmethod
    def ramp_step(self, local_observation, local_memory):
        """返回 (本匝道动作, 更新后的本匝道记忆)。"""
        raise NotImplementedError


class DistributedDispatcher:
    """节点只获得值拷贝；动态全局状态、节点记忆和消息路由保留在框架。"""

    SENSOR_FIELDS = ("x", "y", "speed", "acceleration", "type", "lane", "edge",
                     "lane_index", "lane_position", "lane_length", "length")

    def __init__(self, controller):
        self.controller = controller
        self.vehicle_memory = {}
        self.ramp_memory = {meter: {} for meter in Config.RAMP_METER_IDS}
        self.pending_messages = []
        self.decision_latency_ms = 0.0
        self.stats = {"vehicle_node_calls": 0, "ramp_node_calls": 0,
                      "messages_sent": 0, "messages_delivered": 0,
                      "message_copies_dropped": 0}

    @staticmethod
    def _in_range(first, second, radius):
        return math.hypot(first["x"] - second["x"], first["y"] - second["y"]) <= radius

    @staticmethod
    def _memory(value, node):
        if not isinstance(value, dict):
            raise ActionValidationError(f"节点 {node} 的 local_memory 必须是字典。")
        return deepcopy(value)  # 避免不同节点的记忆共享对象引用。

    def _vehicle_result(self, result, node):
        if not isinstance(result, (tuple, list)) or len(result) != 3:
            raise ActionValidationError(f"车辆 {node} 必须返回 (action, messages, local_memory)。")
        action, messages, memory = result
        if not isinstance(action, dict) or set(action) - {"target_speed", "target_lane"}:
            raise ActionValidationError(f"车辆 {node} 只能返回本车 target_speed / target_lane。")
        if not isinstance(messages, list) or len(messages) > Config.MAX_V2V_MESSAGES:
            raise ActionValidationError(f"车辆 {node} 每步消息必须是列表，最多 {Config.MAX_V2V_MESSAGES} 条。")
        normalized = []
        for message in messages:
            if not isinstance(message, dict) or set(message) - {"recipient", "payload"}:
                raise ActionValidationError(f"车辆 {node} 消息只允许 recipient / payload 字段。")
            recipient = message.get("recipient")  # None / 省略：向当前邻居广播
            if recipient is not None and (not isinstance(recipient, str) or not recipient):
                raise ActionValidationError(f"车辆 {node} 的 recipient 必须是车辆 ID 或 None。")
            payload = message.get("payload")
            if not isinstance(payload, dict):
                raise ActionValidationError(f"车辆 {node} 消息 payload 必须是 JSON 字典。")
            try:
                encoded = json.dumps(payload, ensure_ascii=False, allow_nan=False)
            except (TypeError, ValueError, OverflowError, RecursionError) as error:
                raise ActionValidationError(f"车辆 {node} 消息 payload 必须是有限、可序列化的 JSON。") from error
            if len(encoded.encode("utf-8")) > Config.MAX_V2V_PAYLOAD_BYTES:
                raise ActionValidationError(f"车辆 {node} 消息 payload 超过 {Config.MAX_V2V_PAYLOAD_BYTES} 字节。")
            normalized.append((recipient, json.loads(encoded)))
        return deepcopy(action), normalized, self._memory(memory, node)

    def _ramp_result(self, result, node):
        if not isinstance(result, (tuple, list)) or len(result) != 2:
            raise ActionValidationError(f"匝道 {node} 必须返回 (action, local_memory)。")
        action, memory = result
        if not isinstance(action, dict) or set(action) - {"signal"}:
            raise ActionValidationError(f"匝道 {node} 只能返回自己的 signal 动作。")
        if "signal" in action and action["signal"] not in ("G", "r", "y"):
            raise ActionValidationError(f"匝道 {node} 的 signal 必须是 G / r / y。")
        return deepcopy(action), self._memory(memory, node)

    def _call(self, method, *arguments):
        started = time.perf_counter()
        try:
            return method(*arguments)
        finally:
            self.decision_latency_ms += (time.perf_counter() - started) * 1000

    def step(self, current_step, observations, all_vehicle_states):
        self.decision_latency_ms = 0.0
        cav_states = observations["cav_states"]
        now = observations["sim_time"]
        common = {"current_step": current_step, "sim_time": now,
                  "step_length": observations["step_length"]}
        self.vehicle_memory = {vid: memory for vid, memory in self.vehicle_memory.items() if vid in cav_states}
        senses = find_neighbors(all_vehicle_states, Config.SENSOR_RANGE, query_ids=cav_states)
        neighbors = observations.get("v2v_neighbors")
        if neighbors is None:
            neighbors = find_neighbors(cav_states, Config.COMM_RANGE)
        inboxes = {vid: [] for vid in cav_states}
        for receiver, message in self.pending_messages:
            sender = message["sender"]
            if (receiver in cav_states and sender in cav_states
                    and self._in_range(cav_states[receiver], cav_states[sender], Config.COMM_RANGE)):
                inboxes[receiver].append({**deepcopy(message), "received_time": now})
                self.stats["messages_delivered"] += 1
            else:
                self.stats["message_copies_dropped"] += 1

        actions = {"vsl_commands": {}, "meter_commands": {}, "cav_commands": {}}
        next_messages, next_vehicle_memory, next_ramp_memory = [], {}, {}
        # 同一快照、同步决策；当前发送消息不会进入本轮任何节点的 inbox。
        for vid in sorted(cav_states):
            # SENSOR_FIELDS 均为不可变标量，每个节点获得独立字典，不复制无关的评测数据。
            sensed = {other: {key: all_vehicle_states[other][key]
                              for key in self.SENSOR_FIELDS if key in all_vehicle_states[other]}
                      for other in senses.get(vid, [])}
            ego = {key: deepcopy(cav_states[vid][key]) for key in
                   (*self.SENSOR_FIELDS, "leader", "leader_speed", "allowed_speed") if key in cav_states[vid]}
            leader = ego.get("leader")
            if leader and leader[0] not in sensed:
                ego["leader"], ego["leader_speed"] = None, None
            local = {**common, "node_id": vid, "ego": ego, "sensed_vehicles": sensed,
                     "communication_neighbors": list(neighbors[vid]),
                     "sensing_range_m": Config.SENSOR_RANGE, "communication_range_m": Config.COMM_RANGE}
            result = self._call(self.controller.vehicle_step, local, deepcopy(inboxes[vid]),
                                deepcopy(self.vehicle_memory.get(vid, {})))
            action, messages, memory = self._vehicle_result(result, vid)
            next_vehicle_memory[vid] = memory
            self.stats["vehicle_node_calls"] += 1
            if action:
                actions["cav_commands"][vid] = action
            for recipient, payload in messages:
                self.stats["messages_sent"] += 1
                recipients = neighbors[vid] if recipient is None else [recipient]
                for receiver in recipients:
                    if receiver in neighbors[vid]:
                        next_messages.append((receiver, {"sender": vid, "sent_time": now,
                                                        "payload": deepcopy(payload)}))
                    else:
                        # 不向学生反馈未知 / 远处 ID 的存在性，两种情况均丢弃。
                        self.stats["message_copies_dropped"] += 1

        for meter in Config.RAMP_METER_IDS:
            mapping = Config.LOCAL_RAMP_SENSORS[meter]
            local = {**common, "node_id": meter,
                     "ramp_edge": mapping["ramp_edge"], "detector_id": mapping["detector"],
                     "ramp_data": deepcopy(observations["ramp_data"][meter]),
                     "detector": deepcopy(observations["loop_data"][mapping["detector"]]),
                     "signal": observations["meter_states"][meter]}
            result = self._call(self.controller.ramp_step, local, deepcopy(self.ramp_memory[meter]))
            action, memory = self._ramp_result(result, meter)
            next_ramp_memory[meter] = memory
            self.stats["ramp_node_calls"] += 1
            if action:
                actions["meter_commands"][meter] = action["signal"]
        self.vehicle_memory, self.ramp_memory = next_vehicle_memory, next_ramp_memory
        self.pending_messages = next_messages
        return actions

    def summary(self):
        return {"sensing_range_m": Config.SENSOR_RANGE, "communication_range_m": Config.COMM_RANGE,
                "message_delay_steps": 1, "message_range_checked_at": "send_and_receive",
                "max_messages_per_vehicle_step": Config.MAX_V2V_MESSAGES,
                "max_payload_bytes": Config.MAX_V2V_PAYLOAD_BYTES, **self.stats}
