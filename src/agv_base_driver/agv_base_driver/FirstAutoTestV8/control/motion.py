"""运动参数 profile 的统一入口。"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MotionProfile:
    max_speed: float
    steering_limited_speed: float
    acceleration: float
    deceleration: float
    steering_acceleration: float
    max_deceleration_distance: float
    first_deceleration_distance: float
    first_deceleration_speed: float
    second_deceleration_distance: float
    second_deceleration_speed: float

    @classmethod
    def from_mapping(cls, values):
        keys = ("最大速度", "最大转向角时线速度", "基本加速度", "基本减速度",
                "舵轮加速度", "最大减速距离", "一级减速距离", "一级减速速度",
                "二级减速距离", "二级减速速度")
        try:
            data = [float(values[key]) for key in keys]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("运动参数profile缺少有效字段") from exc
        return cls(*data)

    def as_table_values(self):
        return dict(zip(
            ("220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C"),
            (self.max_speed, self.steering_limited_speed, self.acceleration,
             self.deceleration, self.steering_acceleration,
             self.max_deceleration_distance, self.first_deceleration_distance,
             self.first_deceleration_speed, self.second_deceleration_distance,
             self.second_deceleration_speed),
        ))


def get_motion_profile(profile_name, config=None):
    if config is None:
        from ..config import CONFIG
        config = CONFIG
    try:
        values = config["fixed_route_parameters"][profile_name]
    except (KeyError, TypeError) as exc:
        raise KeyError(f"缺少运动参数profile: {profile_name}") from exc
    return MotionProfile.from_mapping(values)


def apply_motion_profile(ws, profile_name, config=None, writer=None):
    profile = get_motion_profile(profile_name, config)
    if writer is None:
        from ..table_api import write_table_float
        writer = write_table_float
    for address, value in profile.as_table_values().items():
        writer(ws, address, value)
    return profile


def get_node_speed(profile_name, config=None):
    """读取可选的节点速度；缺失/None不写2F0，有值时必须为有限正数。"""
    if config is None:
        from ..config import CONFIG
        config = CONFIG
    speed = config["fixed_route_parameters"][profile_name].get("节点速度")
    if speed is None:
        return None
    if (isinstance(speed, bool) or not isinstance(speed, (int, float))
            or not math.isfinite(speed) or speed <= 0.0):
        raise ValueError(f"{profile_name}节点速度必须为有限正数或None")
    return float(speed)


__all__ = ["MotionProfile", "get_motion_profile", "apply_motion_profile", "get_node_speed"]
