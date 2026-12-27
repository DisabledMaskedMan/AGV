"""Planar navigation conversion. Six-dimensional localization poses stay intact."""
import math
from FirstAutoTestV8.core.geometry import transform_point, normalize_angle


def pose(value, length=3):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        raise ValueError("位姿字段数量错误")
    result = tuple(float(x) for x in value)
    if any(isinstance(x, bool) for x in value) or not all(math.isfinite(x) for x in result):
        raise ValueError("位姿必须为有限数字")
    return result


def planar(value):
    p = pose(value, 6)
    return p[0], p[1], p[5]


def residual(actual, target):
    a, b = pose(actual), pose(target)
    return math.hypot(a[0]-b[0], a[1]-b[1]), abs(normalize_angle(a[2]-b[2]))


def inside(actual, target, cfg):
    distance, angle = residual(actual, target)
    return distance <= cfg["position_tolerance_m"] and angle <= math.radians(cfg["yaw_tolerance_deg"])


def convert_via(global_s, local_s, via_global, cfg):
    s = pose(local_s) if len(local_s) == 3 else planar(local_s)
    result = transform_point(pose(via_global), pose(global_s), s)
    distance = math.hypot(s[0]-result[0], s[1]-result[1])
    if distance <= cfg["position_tolerance_m"]:
        raise ValueError("P与S过近，不能构成独立的前进直线段")
    heading = math.atan2(s[1]-result[1], s[0]-result[0])
    tolerance = math.radians(cfg["yaw_tolerance_deg"])
    if (abs(normalize_angle(heading-s[2])) > tolerance
            or abs(normalize_angle(result[2]-s[2])) > tolerance):
        raise ValueError("P不满足前进直线到S的方向条件；请调整P，不自动移动目标")
    return result
