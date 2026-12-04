"""
车路协同控制器模块包 (Controllers Package)

提供统一的控制器导出字典，供 run_simulation.py 动态挂载与评测。
"""

from .default_baseline import DefaultBaselineController
from .group1_centralized import CentralizedController
from .group2_distributed import DistributedController
from .group3_hierarchical import HierarchicalController

# 统一注册字典：键名为命令行或配置文件中使用的简称
CONTROLLERS = {
    "baseline": DefaultBaselineController,
    "group1": CentralizedController,
    "group2": DistributedController,
    "group3": HierarchicalController,
}

__all__ = [
    "CONTROLLERS",
    "DefaultBaselineController",
    "CentralizedController",
    "DistributedController",
    "HierarchicalController",
]