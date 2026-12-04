from base_controller import BaseController

class DefaultBaselineController(BaseController):
    """基准对照控制器：不施加任何干预，VSL保持默认，匝道信号灯恒绿"""
    def __init__(self):
        super().__init__(name="Baseline_NoControl")

    def step_control(self, current_step: int, observations: dict) -> dict:
        # 不下发任何主动干预指令
        return {
            "vsl_commands": {},
            "meter_commands": {
                "ramp1_meter": "G",
                "ramp2_meter": "G"
            },
            "cav_commands": {}
        }