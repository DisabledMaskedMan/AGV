"""地图管理协议客户端。

控制器的地图命令不是 TABLE 命令，响应格式在不同固件版本上略有差异。
本模块只把请求和基本成功判定集中起来，保留原始响应供上层记录诊断。
"""

from __future__ import annotations

import time

from .table_client import TableClient


class MapResponseError(RuntimeError):
    def __init__(self, response):
        self.response = response
        super().__init__(f"地图接口失败: {response}")


class MapClient:
    """通过已有 WebSocket 连接访问地图管理接口。"""

    def __init__(self, websocket, *, timeout=8.0, retries=0, sleep=time.sleep):
        self._client = TableClient(
            websocket, timeout=timeout, retries=retries, sleep=sleep,
        )
        self.last_response = None
        self.last_request = None

    @staticmethod
    def _check(response):
        if not isinstance(response, dict):
            raise RuntimeError(f"地图接口响应不是对象: {response!r}")
        code = response.get("code", response.get("status", 0))
        success = (code is None or code is True or
                   (not isinstance(code, bool) and code in (0, "0", "OK", "ok")))
        if not success:
            raise MapResponseError(response)
        return response

    def _request(self, payload, command):
        expected = {str(command), f"{command}_result"}

        def predicate(item):
            if not isinstance(item, dict):
                return False
            value = item.get("cmd", item.get("type"))
            return (
                isinstance(value, str) and value in expected
                or (value is None and ("data" in item or "code" in item or "status" in item))
            )

        self.last_request = payload
        self.last_response = None
        response = self._client.request(payload, predicate=predicate)
        self.last_response = response
        return self._check(response)

    def get_all_maps(self):
        data = self._request({"cmd": "getAllMaps"}, "getAllMaps").get("data", [])
        if isinstance(data, dict):
            data = data.get("maps", data.get("data", []))
        if not isinstance(data, (list, tuple)):
            raise RuntimeError(f"地图列表响应无效: {data!r}")
        return [
            next(
                (item.get(key) for key in ("mapName", "name", "mapname", "map_name")
                 if item.get(key) not in (None, "")),
                None,
            ) if isinstance(item, dict) else item
            for item in data
        ]

    def get_current_map(self):
        response = self._request({"cmd": "getMapDataRedis"}, "getMapDataRedis")
        data = response.get("data") or {}
        if not isinstance(data, dict):
            raise RuntimeError(f"当前地图数据无效: {response}")
        return data

    def get_map_data(self, map_name):
        return self._request(
            {"cmd": "getMapData", "mapName": str(map_name)}, "getMapData",
        )

    def start_mapping(self):
        return self._request({"cmd": "buildAMap"}, "buildAMap")

    def save_mapping_map(self, map_name, floor="1"):
        return self._request(
            {"cmd": "saveBuildMap", "mapName": str(map_name), "floor": str(floor)},
            "saveBuildMap",
        )

    def end_mapping(self):
        return self._request({"cmd": "endCreateMap"}, "endCreateMap")

    def switch_map_fast(self, map_name, pose=(0.0, 0.0, 0.0)):
        x, y, yaw = (float(value) for value in pose)
        return self._request(
            {"cmd": "mapSwitching", "data": {
                "mapName": str(map_name), "x": x, "y": y, "t": yaw,
            }},
            "mapSwitching",
        )

    def init_position(self, map_name, pose):
        x, y, yaw = (float(value) for value in pose)
        return self._request(
            {"cmd": "initPos", "data": {
                "mapName": str(map_name), "x": x, "y": y, "t": yaw,
            }},
            "initPos",
        )

    def delete_map(self, map_name):
        return self._request({"cmd": "delMap", "data": str(map_name)}, "delMap")


__all__ = ["MapClient", "MapResponseError"]
