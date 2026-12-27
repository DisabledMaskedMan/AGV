"""唯一的 c9 相机协议解析器和整排缓存。"""

import json
import math
import re

from .models import CameraPickupPose, CameraRowSession


def _number(value, field):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{field}必须是数值")
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{field}必须是有限数值")
    return value


def _pose(item, field, expected_point_id):
    if not isinstance(item, dict) or item.get("point_id") != expected_point_id:
        raise ValueError(f"{field}.point_id应为{expected_point_id}")
    return tuple(_number(item.get(axis), f"{field}.{axis}") for axis in ("x", "y", "theta"))


def parse_row_message(raw_message, expected_row_index, *, expected_distance=1.50):
    """解析并校验 RACK_PICKUP_ROW_POSES_V2 整排消息。"""
    if not isinstance(raw_message, str):
        raise ValueError("相机整排消息必须是JSON字符串")
    try:
        payload = json.loads(raw_message)
    except json.JSONDecodeError as exc:
        raise ValueError(f"相机整排消息不是有效JSON：{exc.msg}") from exc
    if not isinstance(payload, dict):
        raise ValueError("相机整排消息顶层必须是JSON对象")
    if payload.get("protocol") != "RACK_PICKUP_ROW_POSES_V2":
        raise ValueError("protocol必须为RACK_PICKUP_ROW_POSES_V2")
    if payload.get("coordinate_type") != "float_meter_rad":
        raise ValueError("coordinate_type必须为float_meter_rad")
    row = int(expected_row_index)
    if payload.get("row_index") != row:
        raise ValueError(f"row_index应为{row}，实际为{payload.get('row_index')!r}")
    if payload.get("row_rack_counts") != [2, 2, 2]:
        raise ValueError("row_rack_counts必须为[2, 2, 2]")
    racks = payload.get("racks")
    if payload.get("rack_count") != 2 or not isinstance(racks, list) or len(racks) != 2:
        raise ValueError("rack_count和racks必须表示两组货架")
    if payload.get("prepoint_id") != 55 or payload.get("pickup_point_id") != 1:
        raise ValueError("整排点编号必须为prepoint_id=55、pickup_point_id=1")

    result, y_values = {}, []
    global_start = (row - 1) * 2
    for offset, item in enumerate(racks, start=1):
        if not isinstance(item, dict):
            raise ValueError(f"racks[{offset - 1}]必须是JSON对象")
        global_index = global_start + offset
        if item.get("rack_index_in_row") != offset:
            raise ValueError(f"racks[{offset - 1}].rack_index_in_row错误")
        if item.get("rack_name") != f"r{row}{offset}":
            raise ValueError(f"racks[{offset - 1}].rack_name错误")
        if item.get("global_rack_name") != f"rack_{global_index}":
            raise ValueError(f"racks[{offset - 1}].global_rack_name错误")
        y_values.append(_number(item.get("agv_b_y_m"), f"rack_{global_index}.agv_b_y_m"))
        pre = _pose(item.get("prepoint_55"), f"rack_{global_index}.prepoint_55", 55)
        pickup = _pose(item.get("pickup_point_1"), f"rack_{global_index}.pickup_point_1", 1)
        distance = math.hypot(pre[0] - pickup[0], pre[1] - pickup[1])
        if abs(distance - float(expected_distance)) > 0.001:
            raise ValueError(f"rack_{global_index}的55->1距离={distance:.6f}m，不是{float(expected_distance):.3f}m")
        if abs(pre[2] - pickup[2]) > 1e-6:
            raise ValueError(f"rack_{global_index}的55/1航向差={abs(pre[2] - pickup[2]):.9f}rad")
        result[global_index] = CameraPickupPose(
            rack_index=global_index, prepoint_5=pre, pickup_point_1=pickup,
            raw_message=raw_message, protocol=payload.get("protocol"),
            sequence=payload.get("sequence"), rack_name=item.get("global_rack_name"),
            agv_b_y_m=y_values[-1],
        )
    if y_values != sorted(y_values):
        raise ValueError(f"agv_b_y_m必须升序，实际为{y_values!r}")
    return result


def parse_pickup_message(raw_message, expected_box_index, *, expected_distance=1.50):
    """解析兼容 rack_name/rack_index 的 RACK_PICKUP_POSE_V1 消息。"""
    if not isinstance(raw_message, str):
        raise ValueError("相机消息必须是JSON字符串")
    try:
        payload = json.loads(raw_message)
    except json.JSONDecodeError as exc:
        raise ValueError(f"相机消息不是有效JSON：{exc.msg}") from exc
    if not isinstance(payload, dict):
        raise ValueError("相机消息顶层必须是JSON对象")
    name_index = None
    if payload.get("rack_name") is not None:
        match = re.fullmatch(r"rack[_-](\d+)", str(payload["rack_name"]).strip())
        if match is None or int(match.group(1)) < 1:
            raise ValueError("相机消息rack_name格式无效")
        name_index = int(match.group(1))
    index = payload.get("rack_index")
    rack_index = int(index) if index is not None else name_index
    if rack_index is None or rack_index < 1 or (name_index is not None and rack_index != name_index):
        raise ValueError("相机消息箱号字段无效或不一致")
    if rack_index != int(expected_box_index):
        raise ValueError(f"相机消息箱号={rack_index}，与当前第{expected_box_index}箱不匹配")

    def point(field):
        value = payload.get(field)
        if not isinstance(value, dict):
            raise ValueError(f"相机消息缺少{field}")
        return tuple(_number(value.get(axis), f"{field}.{axis}") for axis in ("x", "y", "theta"))

    # V1 单箱消息的历史协议只校验箱号和坐标字段；55->1 的距离/航向
    # 校验属于 V2 整排协议，保持旧 V1 现场兼容行为。
    prepoint = point("prepoint_5")
    pickup = point("pickup_point_1")
    return CameraPickupPose(
        rack_index=rack_index, prepoint_5=prepoint,
        pickup_point_1=pickup, raw_message=raw_message,
        protocol=payload.get("protocol"), sequence=payload.get("sequence"),
        rack_name=payload.get("rack_name"),
    )


# 语义更明确的公开名称；旧 workflow 名称由兼容层转发。
parse_camera_row_message = parse_row_message
parse_camera_pickup_message = parse_pickup_message
parse_and_validate_row_message = parse_row_message

__all__ = [
    "CameraRowSession", "CameraPickupPose", "parse_row_message",
    "parse_pickup_message", "parse_camera_row_message",
    "parse_camera_pickup_message", "parse_and_validate_row_message",
]
