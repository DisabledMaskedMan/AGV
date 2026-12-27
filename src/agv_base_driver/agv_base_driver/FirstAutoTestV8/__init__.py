"""FirstAutoTestV8 模块包。

新代码按 ``app/core/transport/control/workflows/persistence`` 分层；根目录
模块继续作为现场脚本兼容入口。导入本包不会初始化 ROS、连接 WebSocket
或向 AGV 下发命令。
"""

__all__ = [
    "app", "core", "transport", "control", "workflows", "persistence",
    "config", "lidar", "table_api", "safety", "route_control", "workflow",
    "recording", "main",
]
