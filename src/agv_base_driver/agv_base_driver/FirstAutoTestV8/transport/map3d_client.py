"""Controller 3D map API; projected 2D geometry remains usable by route code."""
import json
import math
import time
import urllib.request
from urllib.parse import urlsplit, urlunsplit

from .map_client import MapClient, MapResponseError
from ..table_api import get_agv_status, read_car_pose_from_ws

POSE_KEYS = ("x", "y", "z", "roll", "pitch", "yaw")


def pose6(value):
    result = tuple(float(value[key]) for key in POSE_KEYS) if isinstance(value, dict) else tuple(map(float, value))
    if len(result) != 6 or not all(math.isfinite(v) for v in result):
        raise ValueError("3D pose must contain six finite x/y/z/roll/pitch/yaw values")
    return result


class Map3DClient(MapClient):
    dimension = "3d"
    def __init__(self, websocket, *, sse_url, timeout=8.0, snapshot_reader=None, sleep=time.sleep):
        super().__init__(websocket, timeout=timeout, sleep=sleep)
        self.ws, self.sse_url = websocket, sse_url
        self.snapshot_reader = snapshot_reader
        self.expected_localization_dimension = "3d"

    def snapshot(self):
        if self.snapshot_reader is not None:
            data = self.snapshot_reader()
        else:
            data = None
            with urllib.request.urlopen(self.sse_url, timeout=min(3.0, self._client.timeout)) as stream:
                deadline = time.monotonic() + min(5.0, self._client.timeout)
                while time.monotonic() < deadline:
                    line = stream.readline(4 * 1024 * 1024)
                    if not line:
                        raise ConnectionError("3D state stream closed")
                    if not line.startswith(b"data:"):
                        continue
                    try:
                        item = json.loads(line[5:])
                    except ValueError:
                        continue
                    if isinstance(item, dict) and isinstance(item.get("location3d"), dict):
                        data = item
                        break
        if not isinstance(data, dict) or not data.get("mapName"):
            raise RuntimeError("3D state lacks map name/location")
        return {"name":str(data["mapName"]), "pose6d":pose6(data["location3d"])}

    def status(self):
        return get_agv_status(self.ws, timeout=self._client.timeout)

    def get_current_map(self):
        status = self.status()
        code = int(status.get("statuCode", -1))
        if code in (5, 6):
            result = self.snapshot()
            p = result["pose6d"]
            result.update(pose={"x":p[0], "y":p[1], "t":p[5]},
                          localization_dimension="3d" if code == 6 else "building3d")
        elif code == 2:
            result = super().get_current_map()
            p = read_car_pose_from_ws(self.ws)
            result.update(pose={"x":p["x"], "y":p["y"], "t":p["yaw"]},
                          localization_dimension="2d")
        else:
            result = {"name":None, "localization_dimension":"transition"}
        result["statuCode"] = code
        return result

    def get_all_maps(self):
        data = self._request({"cmd":"get3dMaps"}, "get3dMaps").get("data")
        if not isinstance(data, list) or not all(isinstance(n, str) for n in data):
            raise RuntimeError("Invalid get3dMaps response")
        return data

    def start_mapping(self):
        return self._request({"cmd":"buildMap3d"}, "buildMap3d")

    def save_mapping_map(self, name, floor="1"):
        return self._request({"cmd":"saveMap3d", "mapName":str(name)}, "saveMap3d")

    def save_projection(self, name):
        return self._request({"cmd":"save2dProjection", "data":{"mapName":str(name)}}, "save2dProjection")

    def get_projection_maps(self):
        return super().get_all_maps()

    def get_map_data(self, name):
        return super().get_map_data(name)  # Confirms the matching 2D projection, not the point cloud.

    def end_mapping(self):
        response = self._request({"cmd":"stopBuild"}, "stopBuild")
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if int(self.status().get("statuCode", -1)) in (0, 2, 6):
                return response
            self._client._sleep(.2)
        raise TimeoutError("stopBuild returned but 3D mapping remains active")

    def switch_map_fast(self, name, pose):
        p = pose6(pose)
        self.expected_localization_dimension = "3d"
        if int(self.status().get("statuCode", -1)) == 6:
            return self._request({"cmd":"switchMap3d", "data":dict(mapName=str(name), **dict(zip(POSE_KEYS,p)))}, "switchMap3d")
        # A stopped mapper has no localization process; startLocation3d launches it.
        return self._request({"cmd":"startLocation3d", "mapName":str(name)}, "startLocation3d")

    def init_position(self, name, pose):
        return self._request({"cmd":"initPos3d", "data":dict(zip(POSE_KEYS, pose6(pose)))}, "initPos3d")

    def switch_to_2d(self, name, pose):
        if int(self.status().get("statuCode", -1)) == 6:
            self._request({"cmd":"exitPositioning"}, "exitPositioning")
            deadline = time.monotonic() + 15
            while int(self.status().get("statuCode", -1)) == 6:
                if time.monotonic() >= deadline:
                    raise TimeoutError("3D localization did not exit")
                self._client._sleep(.2)
        self.expected_localization_dimension = "2d"
        return self._request({"cmd":"switchMap", "data":{"mapName":str(name)}}, "switchMap")

    def init_2d_position(self, name, pose):
        return super().init_position(name, pose)

    def delete_map(self, name):
        result = super().delete_map(name)
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if name not in self.get_all_maps() and name not in self.get_projection_maps():
                return result
            self._client._sleep(.2)
        raise RuntimeError("3D map or its 2D projection remains after deletion")


def make_map_client(ws, config, *, websocket_url=None, timeout=8.0):
    dimension = str(config.get("map_dimension", "2d")).lower()
    if dimension == "2d":
        return MapClient(ws, timeout=timeout)
    if dimension != "3d":
        raise ValueError("map_dimension must be 2d or 3d")
    url = config.get("map3d_sse_url")
    if not url:
        host = urlsplit(websocket_url or getattr(ws, "url", "")).hostname
        if not host:
            raise ValueError("3D mapping requires controller websocket URL or map3d_sse_url")
        host = "[" + host + "]" if ":" in host else host
        url = urlunsplit(("http", host + ":9999", "/events/3d_new_data", "", ""))
    return Map3DClient(ws, sse_url=url, timeout=timeout)
