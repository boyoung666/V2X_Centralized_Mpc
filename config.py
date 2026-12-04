"""教师提供的场景和评测默认值；学生无需修改此文件。"""
from pathlib import Path


class Config:
    BASE_DIR = Path(__file__).resolve().parent
    NET_DIR = BASE_DIR / "network"
    SUMO_CFG = NET_DIR / "corridor.sumocfg"
    ROUTE_TEMPLATE = NET_DIR / "corridor.rou.xml"
    OUTPUT_DIR = BASE_DIR / "results"
    USE_GUI = False
    SIM_STEP = 0.1
    DEMAND_DURATION = 1800.0
    DRAIN_DURATION = 900.0
    MAX_STEPS = 18000
    SEED = 42
    CAV_PENETRATION = 0.4
    LOG_INTERVAL = 10
    DETECTOR_WINDOW = 10.0
    COMM_RANGE = 150.0
    SENSOR_RANGE = 100.0
    MAX_V2V_MESSAGES = 16
    MAX_V2V_PAYLOAD_BYTES = 4096
    LOCAL_RAMP_SENSORS = {
        "ramp1_meter": {"ramp_edge": "ramp1_app", "detector": "loop_bottleneck1"},
        "ramp2_meter": {"ramp_edge": "ramp2_app", "detector": "loop_bottleneck2"},
    }
    HARD_BRAKING_THRESHOLD = -3.5
    LANE_CHANGE_DURATION = 1.0
    VSL_IDS = ("vsl_1", "vsl_2")
    RAMP_METER_IDS = ("ramp1_meter", "ramp2_meter")
    LOOP_GROUPS = {
        "loop_upstream": ("loop_upstream", "loop_upstream_0", "loop_upstream_2"),
        "loop_bottleneck1": ("loop_bottleneck1", "loop_bottleneck1_2", "loop_bottleneck1_3"),
        "loop_bottleneck2": ("loop_bottleneck2", "loop_bottleneck2_2", "loop_bottleneck2_3"),
    }
    EDGES = ("main_sec1", "main_merge1", "main_sec2", "main_merge2", "main_sec3",
             "ramp1_app", "ramp1_acc", "ramp2_app", "ramp2_acc")
    ACCIDENT_TEST = False
    ACCIDENT_TRIGGER_STEP = 6000
    ACCIDENT_LANE = "main_merge1_1"
    ACCIDENT_DURATION = 300.0
