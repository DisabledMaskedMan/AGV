"""FirstAutoTestV8 的纯业务核心层。

核心层只包含数据模型、配置校验、几何和路线/布局规则；ROS、WebSocket
等副作用由上层 transport/control/workflows 负责。
"""

from .models import (
    BoxTask, CameraPickupPose, CameraRowSession, CarriageScanResult, Pose,
    RouteNode, RoutePlan,
)

__all__ = [
    "BoxTask", "CameraPickupPose", "CameraRowSession", "Pose",
    "RouteNode", "RoutePlan", "CarriageScanResult",
]
