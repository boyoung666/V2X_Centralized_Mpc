from distributed_runtime import DistributedControllerBase


class DistributedController(DistributedControllerBase):
    """
    第 2 组：分布式共识协同控制器 (Distributed / Multi-Agent)

    【控制架构说明】
    1. 每辆 CAV 仅获得本车状态、100m 内车载感知和 150m 内 V2V 通信邻居；
    2. 主线 CAV 根据局部消息，自主设计让隙、变道或速度协调算法；
    3. 匝道信号仅依据对应入口段和附近主线检测器进行本地反馈。

    框架逐节点调用下列接口，维护各节点独立记忆并在下一步投递消息。
    全局车辆表、交通统计和其他节点记忆不会传入学生函数。
    静态道路信息可通过 self.network_info 使用；不要自行调用 TraCI，
    不要用 self 属性 / 全局变量交换节点动态状态，应使用 local_memory / 消息。
    决策算法全部留空；学生只需修改本文件。
    """

    def __init__(self):
        super().__init__(name="Group2_Distributed")
        self.algorithm_implemented = False  # 完成算法后改为 True，纳入正式比较
        self.gap_threshold = 25.0  # 固定参数占位，学生可调整

    def initialize(self):
        # TODO：设置所有节点共用的固定参数；动态记忆使用各节点 local_memory。
        if not self.algorithm_implemented:
            print(f"[{self.name}] 学生模板：分布式决策算法尚未实现，默认不下发控制动作。")

    def vehicle_step(self, local_observation: dict, inbox: list, local_memory: dict):
        """
        输入：
          ego：本车位置、速度、加速度、车道及感知范围内的前车信息。
          sensed_vehicles：100m 内 HDV / CAV 的车载感知，不是 V2V 消息。
          communication_neighbors：150m 内可通信 CAV 的 ID，没有远处状态。
          inbox：上一仿真步发出的消息，字段 sender / sent_time / received_time / payload。
          local_memory：框架保留的本车独立记忆，初次调用为 {}。

        返回 (action, messages, local_memory)：
          action 仅能填写本车 target_speed / target_lane；{} 表示不下发新动作。
          messages 为列表，每条 {"recipient": 邻居ID或None, "payload": JSON字典}；
          recipient=None / 省略向邻居广播；消息下一步送达，不转发则不会多跳传播。
          local_memory 返回更新后的本车记忆，车辆离开后由框架删除。
        单位：m、s、m/s。静态地图见 self.network_info；完整约定见 README.md。
        """
        action = {}
        messages = []

        # TODO：识别本车角色（主线 / 匝道）及合流意图，读取本地感知和 inbox。
        # 思考点 A：主线外侧车道 CAV 如何主动变道或调速创造安全间隙？
        # 思考点 B：匝道 CAV 如何通过局部通信选择间隙、请求和确认协同？
        # TODO：实现局部状态机、共识或博弈，并更新本车 local_memory。
        # TODO：填写本车动作与消息；不要直接给其他车辆下发动作。

        return action, messages, local_memory

    def ramp_step(self, local_observation: dict, local_memory: dict):
        """
        仅获得本节点 node_id、对应 ramp_data、附近主线 detector 和本信号 signal。
        返回 (action, local_memory)，action 为 {} 或 {"signal": "G" / "r" / "y"}。
        不获得另一匝道、全路网动态状态，也不能控制其他匝道或 VSL。
        """
        action = {}

        # TODO：根据本地占有率、速度及匝道排队设计自适应放行策略。
        # TODO：用本匝道 local_memory 保存周期、状态机及反馈参数。

        return action, local_memory
