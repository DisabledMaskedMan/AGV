"""雷达传输适配器；算法留在 lidar/core 几何层。"""


class LidarClient:
    def __init__(self, websocket=None):
        self.websocket = websocket

    def read_scan(self):
        from ..table_api import read_laser_from_ws

        return read_laser_from_ws(self.websocket)

    def read_scan4(self):
        from ..table_api import read_laser4_from_ws

        return read_laser4_from_ws()


__all__ = ["LidarClient"]
