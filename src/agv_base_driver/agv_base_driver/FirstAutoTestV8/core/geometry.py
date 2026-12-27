"""与设备无关的二维位姿几何。"""

import math


def normalize_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def heading_towards(start, end):
    dx = float(end[0]) - float(start[0])
    dy = float(end[1]) - float(start[1])
    if math.isclose(dx, 0.0, abs_tol=1e-12) and math.isclose(dy, 0.0, abs_tol=1e-12):
        raise ValueError("两个路线点不能重合，无法计算航向角")
    return math.atan2(dy, dx)


def reversed_heading_towards(start, end):
    return normalize_angle(heading_towards(start, end) + math.pi)


def offset_point(point, dx=0.0, dy=0.0):
    return (float(point[0]) + float(dx), float(point[1]) + float(dy), float(point[2]))


def offset_point_to_right(point, distance):
    x, y, yaw = (float(value) for value in point)
    return (x - distance * math.sin(yaw), y + distance * math.cos(yaw), yaw)


def transform_points(points, origin=(0.0, 0.0), angle=0.0, add_x=0.0, add_y=0.0):
    """把雷达坐标点变换到地图坐标，接受 dict 或 ``(x, y)`` 点。"""
    cos_a, sin_a = math.cos(float(angle)), math.sin(float(angle))
    ox, oy = float(origin[0]), float(origin[1])
    result = []
    for point in points:
        if isinstance(point, dict):
            x, y = float(point["x"]), float(point["y"])
        else:
            x, y = float(point[0]), float(point[1])
        result.append((
            x * cos_a - y * sin_a + ox + float(add_x),
            x * sin_a + y * cos_a + oy + float(add_y),
        ))
    return result


def calc_middle_points(final_point, *, yaw_offset=0.0, y_offset=0.2,
                       x_offset=2.0, carriage_length=6.0,
                       lateral_reference_point=None,
                       point18_lateral_offset=None,
                       point17_lateral_offset=None,
                       point16_lateral_offset=None,
                       point18_to_point20_distance=0.5):
    """生成 POINT_18、POINT_17、POINT_16（纯几何，不读 CONFIG）。"""
    fx, fy, final_yaw = (float(value) for value in final_point)
    yaw = final_yaw + math.radians(float(yaw_offset))
    c, s = math.cos(final_yaw), math.sin(final_yaw)
    ox, oy = (fx, fy) if lateral_reference_point is None else (
        float(lateral_reference_point[0]), float(lateral_reference_point[1])
    )
    p18_lateral = float(y_offset) * 2.0 / 5.0 if point18_lateral_offset is None else float(point18_lateral_offset)
    p16_lateral = float(y_offset) if point16_lateral_offset is None else float(point16_lateral_offset)
    p17_lateral = (
        float(y_offset) * 3.0 / 4.0
        if point17_lateral_offset is None and point18_lateral_offset is None and point16_lateral_offset is None
        else p18_lateral + (p16_lateral - p18_lateral) * 3.0 / 4.0
        if point17_lateral_offset is None else float(point17_lateral_offset)
    )

    def point(distance, lateral):
        return (ox + distance * c - lateral * s,
                oy + distance * s + lateral * c, yaw)

    total = float(carriage_length) + float(x_offset)
    return (
        point(float(point18_to_point20_distance), p18_lateral),
        point(total * 3.0 / 4.0, p17_lateral),
        point(total, p16_lateral),
    )


def transform_point(point, origin, actual_origin):
    """将相对 planned origin 的点按 actual origin 的平移/旋转修正。"""
    px, py, pyaw = (float(value) for value in point)
    ox, oy, oyaw = (float(value) for value in origin)
    ax, ay, ayaw = (float(value) for value in actual_origin)
    c, s = math.cos(ayaw - oyaw), math.sin(ayaw - oyaw)
    dx, dy = px - ox, py - oy
    return (ax + c * dx - s * dy, ay + s * dx + c * dy, normalize_angle(pyaw + ayaw - oyaw))
