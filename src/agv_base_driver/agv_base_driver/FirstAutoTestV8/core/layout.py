"""箱位布局的纯函数入口。"""

import math

from dataclasses import replace

from .geometry import offset_point_to_right
from .models import BoxTask


def active_layout(config):
    name = config.get("active_box_layout", "three_rows_two_cols")
    if name not in config.get("box_layouts", {}):
        raise ValueError(f"未知车厢布局: {name!r}")
    if name != "three_rows_two_cols":
        raise ValueError("当前仅支持 three_rows_two_cols")
    return name


def box_offset(config, box_index):
    index = int(box_index)
    if not 1 <= index <= 6:
        raise ValueError("箱号必须为1到6")
    layout = config["box_layouts"][active_layout(config)]
    key = "箱位偏移" if layout.get("位置计算方式") == "保留旧版计算" else "箱位中心偏移"
    item = layout[key][index]
    return float(item["前后"]), float(item["横向"])


def theoretical_point20(config, base_point, box_index):
    forward, lateral = box_offset(config, box_index)
    yaw = float(base_point[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return (base_point[0] + forward * c - lateral * s,
            base_point[1] + forward * s + lateral * c, yaw)


def legacy_right_point20(base_point, right_offset):
    return offset_point_to_right(base_point, right_offset)


def build_layout_point20s(config, base_point):
    """按当前布局生成六个理论 POINT_20。"""
    return tuple(theoretical_point20(config, base_point, index) for index in range(1, 7))


def apply_pose_correction(point, planned_reference, actual_reference):
    """以实际参考点的平移和航向修正一个规划点。"""
    from .geometry import transform_point
    return transform_point(point, planned_reference, actual_reference)


def copy_task_with_point20(task, point20):
    """仅替换任务终点，供兼容层在修正后保留其余任务参数。"""
    return replace(task, point_20=tuple(point20))


def tasks_from_base(config, base_point, *, builder, carriage_length):
    """通过传入的任务构造器生成六箱任务，避免布局层依赖 transport。"""
    points = build_layout_point20s(config, base_point)
    return tuple(
        builder(
            base_point, None, carriage_length, box_index=index,
            target_point_20=points[index - 1],
        )
        for index in range(1, 7)
    )


def correction_from_previous(point, planned_previous, actual_previous):
    """按上一箱实际 POINT_20 修正当前点。"""
    return apply_pose_correction(point, planned_previous, actual_previous)


def correction_from_baseline(point, planned_a, planned_b, actual_a, actual_b):
    """按两箱基准线的平移和旋转修正当前点。"""
    import math

    planned_angle = math.atan2(
        float(planned_b[1]) - float(planned_a[1]),
        float(planned_b[0]) - float(planned_a[0]),
    )
    actual_angle = math.atan2(
        float(actual_b[1]) - float(actual_a[1]),
        float(actual_b[0]) - float(actual_a[0]),
    )
    corrected_reference = (
        float(actual_a[0]), float(actual_a[1]),
        float(planned_a[2]) + actual_angle - planned_angle,
    )
    return apply_pose_correction(point, planned_a, corrected_reference)
