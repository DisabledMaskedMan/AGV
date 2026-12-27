"""Pure geometry and feedback checks for dynamic mapping (no I/O)."""

import math
from dataclasses import dataclass


DEFAULTS = {
    "entry_max_distance_m": 5.2,
    "radar_stable_samples": 3, "radar_jump_gate_m": 0.30,
    "radar_hard_age_s": 1.0, "radar_delay_speed_m_s": 0.05,
    "radar_delay_min_remaining_m": 0.20,
    "exit_past_start_m": 2.7, "radar_disable_before_start_m": 0.5,
    "heading_correction_enter_deg": 4.0, "heading_correction_exit_deg": 2.0,
    "correction_speed_m_s": 0.1, "steering_rate_rad_s": 0.35,
    "steering_polarity": 1, "cross_track_gain": 0.5,
    "max_cross_track_heading_deg": 10.0, "radar_odom_gate_m": 0.30,
    "radar_max_age_s": 0.5, "initial_wall_timeout_s": 10.0,
    "feedback_timeout_s": 1.0, "odom_read_timeout_s": 0.5,
    "origin_samples": 3, "origin_position_span_m": 0.02,
    "origin_yaw_span_deg": 0.5, "odom_jump_margin_m": 0.2,
    "odom_max_speed_m_s": 2.0, "odom_max_yaw_rate_rad_s": 3.0,
    "no_progress_timeout_s": 8.0, "no_progress_distance_m": 0.01,
    "stop_timeout_s": 5.0, "stop_speed_m_s": 0.02,
    "stop_pose_step_m": 0.005, "stop_yaw_step_deg": 0.5,
}


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wheel_config(config):
    values = dict(DEFAULTS)
    supplied = config.get("wheel_mapping", {})
    if not isinstance(supplied, dict):
        raise ValueError("wheel_mapping必须为字典")
    values.update(supplied)
    values.setdefault("entry_distance_limits_enabled", True)
    if not isinstance(values["entry_distance_limits_enabled"], bool):
        raise ValueError("entry_distance_limits_enabled必须为布尔值")
    for name in DEFAULTS:
        value = values[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError("wheel_mapping.%s必须为有限数值" % name)
        if name == "steering_polarity":
            if value not in (-1, 1):
                raise ValueError("steering_polarity只能为-1或1")
        elif name == "radar_disable_before_start_m":
            if value < 0:
                raise ValueError("radar_disable_before_start_m不能为负")
        elif value <= 0:
            raise ValueError("wheel_mapping.%s必须大于0" % name)
    if values["origin_samples"] < 2 or int(values["origin_samples"]) != values["origin_samples"]:
        raise ValueError("origin_samples必须为至少2的整数")
    if values["radar_stable_samples"] < 2 or int(values["radar_stable_samples"]) != values["radar_stable_samples"]:
        raise ValueError("radar_stable_samples必须为至少2的整数")
    if not (0 < values["heading_correction_exit_deg"] < values["heading_correction_enter_deg"] < 90):
        raise ValueError("纠偏角度必须满足0 < 恢复角度 < 触发角度 < 90")
    if values["max_cross_track_heading_deg"] >= 45:
        raise ValueError("max_cross_track_heading_deg必须小于45")
    if values["odom_read_timeout_s"] > values["feedback_timeout_s"]:
        raise ValueError("odom_read_timeout_s不能超过feedback_timeout_s")
    if values["radar_hard_age_s"] <= values["radar_max_age_s"]:
        raise ValueError("radar_hard_age_s必须大于radar_max_age_s")
    return values


@dataclass(frozen=True)
class MappingLine:
    x: float
    y: float
    yaw: float

    def project(self, pose):
        dx, dy = pose["x"] - self.x, pose["y"] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return dx * c + dy * s, -dx * s + dy * c


class WheelContinuity:
    """Reject impossible discontinuities, not ordinary accumulated errors."""

    def __init__(self, config):
        self.config = config
        self.previous = None

    def accept(self, pose):
        if not all(math.isfinite(pose[k]) for k in ("x", "y", "yaw", "received_at")):
            raise ValueError("轮式位姿包含非有限值")
        if self.previous is not None:
            dt = pose["received_at"] - self.previous["received_at"]
            if dt <= 0 or dt > self.config["feedback_timeout_s"]:
                raise RuntimeError("轮式反馈时间间隔异常或过期")
            distance = math.hypot(pose["x"] - self.previous["x"], pose["y"] - self.previous["y"])
            if distance > self.config["odom_jump_margin_m"] + self.config["odom_max_speed_m_s"] * dt:
                raise RuntimeError("轮式位姿跳变，疑似里程计重置")
            yaw_step = abs(wrap(pose["yaw"] - self.previous["yaw"]))
            if yaw_step > 0.15 + self.config["odom_max_yaw_rate_rad_s"] * dt:
                raise RuntimeError("轮式航向跳变，疑似里程计重置")
        self.previous = dict(pose)
        return pose


class LineSteering:
    def __init__(self, config, control):
        self.config, self.control = config, control
        self.correcting = False
        self.previous = 0.0

    def command(self, line, pose, lateral, direction, dt):
        error = wrap(line.yaw - pose["yaw"])
        deg = abs(math.degrees(error))
        if deg > self.config["heading_correction_enter_deg"]:
            self.correcting = True
        elif deg <= self.config["heading_correction_exit_deg"]:
            self.correcting = False
        limit = math.radians(self.config["max_cross_track_heading_deg"])
        # Reverse travel needs the opposite desired body heading to close e_y.
        offset = max(-limit, min(limit, -direction * math.atan(self.config["cross_track_gain"] * lateral)))
        desired_error = wrap(line.yaw + offset - pose["yaw"])
        steering = self.config["steering_polarity"] * direction * self.control.get("heading_kp", 0.8) * desired_error
        bound = float(self.control.get("max_steering_rad", 0.25))
        steering = max(-bound, min(bound, steering))
        delta = self.config["steering_rate_rad_s"] * max(0.0, dt)
        steering = max(self.previous - delta, min(self.previous + delta, steering))
        self.previous = steering
        return steering, error, self.correcting
