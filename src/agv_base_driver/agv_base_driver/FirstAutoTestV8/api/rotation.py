"""Public map-heading and relative-rotation function (angles in degrees)."""
import math
import websocket
from ..control.rotation import rotate_in_place_to_yaw

def rotate(*, angle=None, target_yaw=None,
           table_url="ws://192.168.31.7:6060",
           drive_url="ws://192.168.31.7:1202",
           speed=None, timeout=None):
    """Turn relative ``angle`` degrees or to map heading ``target_yaw`` degrees.

    Positive relative angles are counterclockwise; negative are clockwise.
    Absolute headings take the shortest path. If neither is supplied, rotate
    counterclockwise 180 degrees. Return the controller's result dictionary.
    """
    if angle is not None and target_yaw is not None:
        raise ValueError("angle 和 target_yaw 不能同时指定")
    if angle is None and target_yaw is None:
        angle = 180.0
    value = angle if angle is not None else target_yaw
    if not math.isfinite(float(value)):
        raise ValueError("角度必须是有限数值（单位：度）")
    options = {"drive_url": drive_url}
    if angle is not None:
        options["angle"] = float(angle)
    else:
        options["target_yaw"] = float(target_yaw)
    if speed is not None:
        options["speed"] = float(speed)
    if timeout is not None:
        options["timeout"] = float(timeout)
    ws = websocket.create_connection(table_url, timeout=5)
    try:
        return rotate_in_place_to_yaw(ws, **options)
    finally:
        ws.close()
