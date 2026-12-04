"""局部信息边界、通信时序、动作权限和真实 SUMO 节点接口检查。"""
import os
import sys
import tempfile
import unittest
from copy import deepcopy
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config import Config
from controllers import CONTROLLERS
from distributed_runtime import DistributedControllerBase, DistributedDispatcher
from run_simulation import SimulationOptions, run_simulation
from sumo_runtime import ActionValidationError


def snapshot(positions=None, step=1):
    positions = positions or {"a": 0, "b": 150, "far": 300.01, "hdv": 100}
    states = {vid: {"x": x, "y": 0, "speed": 20, "acceleration": 0,
                    "type": "HDV" if vid == "hdv" else "CAV", "lane": "main_sec1_0",
                    "edge": "main_sec1", "lane_index": 0, "lane_position": x,
                    "lane_length": 800, "length": 5, "teacher_only": "hidden"}
              for vid, x in positions.items()}
    cav = {vid: {**state, "leader": ("far", 300), "leader_speed": 20, "allowed_speed": 27.78}
           for vid, state in states.items() if state["type"] == "CAV"}
    obs = {"sim_time": step * .1, "step_length": .1, "cav_states": cav,
           "edge_data": {"global_secret": 123}, "loop_data": {
               "loop_upstream": {"occupancy": 99}, "loop_bottleneck1": {"occupancy": 11},
               "loop_bottleneck2": {"occupancy": 22}},
           "ramp_data": {"ramp1_meter": {"halting_count": 1}, "ramp2_meter": {"halting_count": 2}},
           "meter_states": {"ramp1_meter": "G", "ramp2_meter": "r"}}
    return obs, states


class Recorder(DistributedControllerBase):
    def __init__(self):
        super().__init__("Distributed_Interface_Test")
        self.calls, self.ramps = {}, {}

    def vehicle_step(self, obs, inbox, memory):
        self.calls[(obs["current_step"], obs["node_id"])] = deepcopy((obs, inbox, memory))
        return {}, [], memory

    def ramp_step(self, obs, memory):
        self.ramps[(obs["current_step"], obs["node_id"])] = deepcopy((obs, memory))
        return {}, memory


class DistributedTests(unittest.TestCase):
    def test_local_observations_have_no_global_state_and_are_copied(self):
        class Mutator(Recorder):
            def vehicle_step(self, obs, inbox, memory):
                result = super().vehicle_step(obs, inbox, memory)
                obs["ego"]["speed"] = -999
                for info in obs["sensed_vehicles"].values():
                    info["speed"] = -999
                return result

            def ramp_step(self, obs, memory):
                result = super().ramp_step(obs, memory)
                obs["detector"]["occupancy"] = -999
                return result

        obs, states = snapshot()
        original = deepcopy((obs, states))
        probe = Mutator()
        DistributedDispatcher(probe).step(1, obs, states)
        local = probe.calls[(1, "a")][0]
        self.assertEqual(set(local["sensed_vehicles"]), {"hdv"})  # 感知边界包含 100m
        self.assertEqual(local["communication_neighbors"], ["b"])  # 通信边界包含 150m
        self.assertIsNone(local["ego"]["leader"])
        self.assertNotIn("teacher_only", local["ego"])
        self.assertNotIn("teacher_only", local["sensed_vehicles"]["hdv"])
        for field in ("cav_states", "edge_data", "loop_data", "ramp_data", "v2v_neighbors"):
            self.assertNotIn(field, local)
        for meter, expected in (("ramp1_meter", 11), ("ramp2_meter", 22)):
            local = probe.ramps[(1, meter)][0]
            self.assertEqual(local["detector"]["occupancy"], expected)
            self.assertNotIn("cav_states", local)
            self.assertNotIn("edge_data", local)
            self.assertNotIn("meter_states", local)
        self.assertEqual((obs, states), original)

    def test_messages_are_one_hop_and_delivered_next_step_once(self):
        class Sender(Recorder):
            def vehicle_step(self, obs, inbox, memory):
                super().vehicle_step(obs, inbox, memory)
                messages = [{"payload": {"tag": "probe"}}] if obs["node_id"] == "a" and obs["current_step"] == 1 else []
                return {}, messages, memory

        probe = Sender()
        dispatcher = DistributedDispatcher(probe)
        for step in (1, 2, 3):
            dispatcher.step(step, *snapshot({"a": 0, "b": 150, "c": 300}, step))
        self.assertEqual(probe.calls[(1, "b")][1], [])  # 即使 a 先调用，本步仍不能收到
        message, = probe.calls[(2, "b")][1]
        self.assertEqual(message, {"sender": "a", "sent_time": .1, "received_time": .2,
                                   "payload": {"tag": "probe"}})
        self.assertEqual(probe.calls[(2, "c")][1], [])  # 无自动转发
        self.assertEqual(probe.calls[(3, "b")][1], [])  # 不重复投递
        self.assertEqual(dispatcher.summary()["messages_delivered"], 1)

    def test_unicast_range_and_departure_drop_messages(self):
        class Sender(Recorder):
            def vehicle_step(self, obs, inbox, memory):
                super().vehicle_step(obs, inbox, memory)
                messages = []
                if obs["node_id"] == "a" and obs["current_step"] == 1:
                    messages = [{"recipient": target, "payload": {"tag": "probe"}}
                                for target in ("b", "far", "unknown", "hdv")]
                return {}, messages, memory

        for next_positions in ({"a": 0, "b": 150}, {"a": 0, "b": 150.01}, {"b": 150}, {"a": 0}):
            with self.subTest(positions=next_positions):
                probe = Sender()
                dispatcher = DistributedDispatcher(probe)
                dispatcher.step(1, *snapshot())
                dispatcher.step(2, *snapshot(next_positions, 2))
                delivered = len(probe.calls.get((2, "b"), (None, []))[1])
                self.assertEqual(delivered, int(next_positions == {"a": 0, "b": 150}))
                self.assertGreaterEqual(dispatcher.summary()["message_copies_dropped"], 3)

    def test_memories_are_per_node_and_removed_when_vehicle_leaves(self):
        class Counter(Recorder):
            def vehicle_step(self, obs, inbox, memory):
                super().vehicle_step(obs, inbox, memory)
                memory["visits"] = memory.get("visits", 0) + 1
                return {}, [], memory

            def ramp_step(self, obs, memory):
                super().ramp_step(obs, memory)
                memory["visits"] = memory.get("visits", 0) + 1
                return {}, memory

        probe = Counter()
        dispatcher = DistributedDispatcher(probe)
        dispatcher.step(1, *snapshot({"a": 0, "b": 10}))
        dispatcher.step(2, *snapshot({"b": 10}, 2))
        self.assertNotIn("a", dispatcher.vehicle_memory)
        dispatcher.step(3, *snapshot({"a": 0, "b": 10}, 3))
        self.assertEqual(probe.calls[(3, "a")][2], {})
        self.assertEqual(probe.calls[(3, "b")][2], {"visits": 2})
        self.assertIsNot(dispatcher.vehicle_memory["a"], dispatcher.vehicle_memory["b"])
        self.assertIsNot(dispatcher.ramp_memory["ramp1_meter"], dispatcher.ramp_memory["ramp2_meter"])

    def test_cross_node_actions_and_malformed_messages_are_rejected(self):
        invalid = [({"cav_commands": {"b": {"target_speed": 1}}}, []),
                   ({"vsl_commands": {"vsl_1": 10}}, []),
                   ({"meter_commands": {"ramp1_meter": "r"}}, []),
                   ({}, [{"sender": "fake", "payload": {}}]),
                   ({}, [{"payload": {"speed": float('nan')}}]),
                   ({}, [{"payload": {"text": "x" * Config.MAX_V2V_PAYLOAD_BYTES}}]),
                   ({}, [{"payload": {}}] * (Config.MAX_V2V_MESSAGES + 1))]
        for action, messages in invalid:
            with self.subTest(action=action, messages=len(messages)):
                class Broken(Recorder):
                    def vehicle_step(self, obs, inbox, memory):
                        return action, messages, memory
                with self.assertRaises(ActionValidationError):
                    DistributedDispatcher(Broken()).step(1, *snapshot())
        class WrongRamp(Recorder):
            def ramp_step(self, obs, memory):
                return {"ramp2_meter": "r"}, memory
        with self.assertRaises(ActionValidationError):
            DistributedDispatcher(WrongRamp()).step(1, *snapshot({"hdv": 0}))

    def test_actions_are_assigned_only_to_the_issuing_node(self):
        class Actuator(Recorder):
            def vehicle_step(self, obs, inbox, memory):
                return {"target_speed": -1}, [], memory
            def ramp_step(self, obs, memory):
                return {"signal": "r" if obs["node_id"] == "ramp1_meter" else "G"}, memory
        actions = DistributedDispatcher(Actuator()).step(1, *snapshot())
        self.assertEqual(actions["cav_commands"], {vid: {"target_speed": -1} for vid in ("a", "b", "far")})
        self.assertEqual(actions["meter_commands"], {"ramp1_meter": "r", "ramp2_meter": "G"})
        self.assertEqual(actions["vsl_commands"], {})
        with self.assertRaisesRegex(RuntimeError, "vehicle_step"):
            CONTROLLERS["group2"]().step_control(1, {})


@unittest.skipUnless(os.environ.get("V2X_INTEGRATION") == "1", "设置 V2X_INTEGRATION=1 运行真实 SUMO")
class DistributedSumoTests(unittest.TestCase):
    def test_real_local_interface_messages_and_actuators(self):
        test = self
        class Probe(Recorder):
            def __init__(self):
                super().__init__()
                self.received = self.hdv_seen = self.red_seen = self.speed_seen = False
                self.finalized = False

            def step_control(self, step, obs):
                raise AssertionError("group2 不应接收全局 step_control 调用")

            def vehicle_step(self, obs, inbox, memory):
                test.assertNotIn("cav_states", obs)
                test.assertNotIn("edge_data", obs)
                for info in obs["sensed_vehicles"].values():
                    test.assertLessEqual(((info["x"] - obs["ego"]["x"]) ** 2
                                         + (info["y"] - obs["ego"]["y"]) ** 2) ** .5, Config.SENSOR_RANGE)
                    self.hdv_seen |= info["type"].split("@")[0] == "HDV"
                for message in inbox:
                    test.assertAlmostEqual(obs["sim_time"] - message["sent_time"], .1)
                    test.assertNotEqual(message["sender"], obs["node_id"])
                    self.received = True
                self.speed_seen |= abs(obs["ego"]["speed"] - 18) < .2
                # 接口探针，不是协同决策示例；只检验消息与执行链路。
                return {"target_speed": 18 if obs["sim_time"] < 8 else -1}, [{"payload": {"probe": True}}], memory

            def ramp_step(self, obs, memory):
                expected = Config.LOCAL_RAMP_SENSORS[obs["node_id"]]["detector"]
                test.assertEqual(obs["detector_id"], expected)
                self.red_seen |= obs["node_id"] == "ramp1_meter" and obs["signal"] == "r"
                return {"signal": "r" if obs["node_id"] == "ramp1_meter" and obs["sim_time"] < 3 else "G"}, memory

            def finalize(self):
                self.finalized = True

        with tempfile.TemporaryDirectory() as directory:
            probe = Probe()
            result = run_simulation(probe, SimulationOptions(duration=30, drain_duration=180, output_dir=Path(directory)))
            self.assertTrue(all((probe.received, probe.hdv_seen, probe.red_seen, probe.speed_seen, probe.finalized)))
            self.assertEqual(result["information_model"], "local_nodes")
            self.assertGreater(result["distributed_interface"]["messages_delivered"], 0)
            self.assertTrue(result["cleared"])
            self.assertEqual(result["collision_events"], 0)
            self.assertEqual(result["teleport_events"], 0)


if __name__ == "__main__":
    unittest.main()
