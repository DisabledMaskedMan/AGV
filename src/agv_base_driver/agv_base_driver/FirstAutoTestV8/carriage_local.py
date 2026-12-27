"""Carriage-relative 2D localization and low-speed 1202 path following."""

import math
import time
from dataclasses import dataclass

import numpy as np
import websocket

from .core.carriage_model import CarriageModelError, fit_carriage_model, voxel_downsample
from .core.geometry import normalize_angle
from .route_control import remoteControl, wait_until_route_idle
from .table_api import get_agv_status, read_laser_packet_from_ws


class LocalLocalizationError(RuntimeError):
    """A scan does not support safe carriage-relative motion."""


@dataclass(frozen=True)
class LocalPose:
    x: float
    y: float
    yaw: float
    rms_error_m: float
    inlier_count: int
    point_count: int

    def as_tuple(self):
        return (self.x, self.y, self.yaw)


@dataclass(frozen=True)
class LocalFrame:
    front_left_corner: tuple
    carriage_axis: tuple
    local_origin: tuple
    entry_pose: LocalPose


def validate_local_config(config, *, active=False):
    """Validate local settings without changing the global-map workflow."""
    if not isinstance(config, dict):
        raise ValueError("carriage_local必须是配置对象")
    if config.get("laser_source") != "getLaser":
        raise ValueError("carriage_local仅支持主2D雷达getLaser")
    if (config.get("origin"), config.get("x_positive"), config.get("y_positive")) != (
        "front_left_corner", "toward_opening", "toward_right_wall",
    ):
        raise ValueError("carriage_local坐标轴必须与车厢前左角定义一致")
    if config.get("inward_motion") != "reverse":
        raise ValueError("carriage_local当前仅支持倒车进库reverse")
    wall = config.get("wall_fit") or {}
    control = config.get("control") or {}
    positive = (
        (wall, "initial_samples"), (wall, "max_initial_position_spread_m"),
        (wall, "max_initial_yaw_spread_deg"), (wall, "max_scan_duration_s"),
        (wall, "min_points"), (wall, "min_front_coverage_m"),
        (wall, "min_side_coverage_m"), (wall, "min_total_inliers"),
        (wall, "max_rms_error_m"), (wall, "ransac_threshold_m"),
        (wall, "max_yaw_jump_deg"), (wall, "max_position_jump_m"),
        (control, "period_s"), (control, "segment_timeout_s"),
        (control, "motion_pulse_s"), (control, "max_pose_age_s"),
        (control, "max_speed_m_s"), (control, "min_speed_m_s"),
        (control, "max_acceleration_m_s2"), (control, "max_steering_rad"),
        (control, "steering_rate_rad_s"), (control, "heading_gain_s"),
        (control, "steering_speed_rad_s"),
        (control, "position_tolerance_m"), (control, "yaw_tolerance_deg"),
        (control, "max_heading_error_deg"), (control, "max_cross_track_error_m"),
        (control, "settle_samples"),
        (control, "stop_repeats"), (config, "boundary_margin_m"),
        (config, "entry_yaw_tolerance_deg"),
    )
    for group, name in positive:
        try:
            value = float(group[name])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"carriage_local.{name}缺少有效数值") from exc
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"carriage_local.{name}必须是有限正数")
    if float(control["min_speed_m_s"]) > float(control["max_speed_m_s"]):
        raise ValueError("局部最小速度不能超过最大速度")
    if float(control["motion_pulse_s"]) > float(control["max_pose_age_s"]):
        raise ValueError("局部运动脉冲不能长于定位有效时间")
    if float(control["max_speed_m_s"]) * float(control["motion_pulse_s"]) > float(config["boundary_margin_m"]):
        raise ValueError("单次局部运动距离不能超过边界安全余量")
    if active:
        for name, value in (
            ("global_entry_pose", config.get("global_entry_pose")),
            ("wheelbase_m", control.get("wheelbase_m")),
            ("loaded_half_width_m", config.get("loaded_half_width_m")),
            ("loaded_front_m", config.get("loaded_front_m")),
            ("loaded_rear_m", config.get("loaded_rear_m")),
        ):
            if value is None:
                raise ValueError(f"启用carriage_local前必须现场填写{name}")
        entry = config["global_entry_pose"]
        if len(entry) != 3 or not all(math.isfinite(float(v)) for v in entry):
            raise ValueError("global_entry_pose必须是三个有限数值")
        if not math.isfinite(float(control["wheelbase_m"])) or float(control["wheelbase_m"]) <= 0:
            raise ValueError("wheelbase_m必须是实测有限正数")
        for name in ("loaded_half_width_m", "loaded_front_m", "loaded_rear_m"):
            value = float(config[name])
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name}必须是实测有限正数")
    return config


def local_box_points(config, carriage_length, carriage_width, *, layout_name):
    """Reuse the established first-box offset and six-box layout in local axes."""
    if layout_name != "three_rows_two_cols":
        raise ValueError("carriage_local只支持三排两列")
    base = config["point20_base"]
    layout_config = config["box_layouts"][layout_name]
    layout = layout_config.get("箱位中心偏移", layout_config.get("箱位偏移"))
    if not isinstance(layout, dict) or set(layout) != set(range(1, 7)):
        raise ValueError("carriage_local箱位布局必须包含1到6箱偏移")
    default_geometry = config["turnaround_box_geometry"]
    geometry_by_box = config.get("turnaround_box_geometry_by_box", {}) or {}
    heading = normalize_angle(math.radians(float(base["yaw偏移"])))
    margin = float(config["carriage_local"]["boundary_margin_m"])
    results = []
    for index in range(1, 7):
        offset = layout[index]
        # The existing geometry uses carriage yaw pointing from the closed
        # front wall toward the opening. Both offsets have the same physical
        # positive directions as the frame in the user's drawing.
        x20 = float(base["前后偏移"]) + float(offset["前后"])
        y20 = float(base["横向偏移"]) + float(offset["横向"])
        geometry = geometry_by_box.get(index, default_geometry)
        if "side" in geometry:
            sign = 1.0 if str(geometry["side"]).lower() == "left" else -1.0
        else:
            sign = 1.0 if geometry["odd_box_side" if index % 2 else "even_box_side"] == "left" else -1.0
        d18 = float(geometry["point18_to_point20"])
        d17 = d18 + float(geometry["point17_to_point18"])
        d16 = d17 + float(geometry["point16_to_point17"])
        points = {
            20: (x20, y20, heading),
            18: (x20 + d18, y20 + sign * float(geometry["point18_lateral"]), heading),
            17: (x20 + d17, y20 + sign * float(geometry["point17_lateral"]), heading),
            16: (x20 + d16, y20 + sign * float(geometry["point16_lateral"]), heading),
        }
        if index == 2:
            points[15] = (points[16][0] - float(geometry["point15_to_point16"]),
                          points[16][1], heading)
        for node, (x, y, _yaw) in points.items():
            # 16/17/18 may be approach waypoints outside the open rear door.
            if not (x >= margin and
                    (node != 20 or x <= float(carriage_length) - margin) and
                    margin <= y <= float(carriage_width) - margin):
                raise ValueError(f"第{index}箱局部POINT_{node}超出车厢安全边界: ({x:.3f},{y:.3f})")
        results.append(points)
    return results


class LocalCarriageLocalizer:
    def __init__(self, config, *, length_m, width_m, packet_reader=None):
        self.config = validate_local_config(config)
        self.length_m = float(length_m)
        self.width_m = float(width_m)
        self.packet_reader = packet_reader or read_laser_packet_from_ws
        self.previous = None

    def _fit_packet(self, packet):
        scan = np.asarray(packet["scan"], dtype=float)
        angles = float(packet["angle_start"]) + np.arange(len(scan)) * float(packet["increment"])
        ranges = scan / 1000.0
        valid = np.isfinite(ranges) & (ranges >= float(packet["range_min"])) & (ranges <= float(packet["range_max"]))
        if int(valid.sum()) < int(self.config["wall_fit"]["min_points"]):
            raise LocalLocalizationError("局部雷达有效点不足")
        raw = np.column_stack((ranges[valid] * np.cos(angles[valid]),
                               ranges[valid] * np.sin(angles[valid])))
        extrinsic = self.config.get("laser_extrinsic") or packet["laser_offset"]
        if isinstance(extrinsic, dict):
            lx, ly, lyaw = (float(extrinsic[key]) for key in ("x", "y", "yaw"))
        else:
            lx, ly, lyaw = (float(value) for value in extrinsic)
        if not all(math.isfinite(v) for v in (lx, ly, lyaw)):
            raise LocalLocalizationError("雷达外参无效")
        c, s = math.cos(lyaw), math.sin(lyaw)
        points = raw @ np.array(((c, s), (-s, c))) + np.array((lx, ly))
        points = voxel_downsample(points, 0.025)
        fit = self.config["wall_fit"]
        try:
            estimate = fit_carriage_model(
                points, length_m=self.length_m, width_m=self.width_m,
                sensor_origin=(lx, ly),
                ransac_threshold_m=float(fit["ransac_threshold_m"]),
                ransac_iterations=300,
                min_line_inliers=max(8, int(fit["min_total_inliers"]) // 3),
                min_front_coverage_m=float(fit["min_front_coverage_m"]),
                min_side_coverage_m=float(fit["min_side_coverage_m"]),
                max_rms_error_m=float(fit["max_rms_error_m"]),
                min_total_inliers=int(fit["min_total_inliers"]),
                expected_yaw=(None if self.previous is None else -self.previous.yaw),
            )
        except CarriageModelError as exc:
            raise LocalLocalizationError(f"局部车厢墙面拟合失败: {exc}") from exc
        ex = (math.cos(estimate.yaw), math.sin(estimate.yaw))
        ey = (-ex[1], ex[0])
        corner = estimate.front_left
        pose = LocalPose(
            x=-(corner[0] * ex[0] + corner[1] * ex[1]),
            y=-(corner[0] * ey[0] + corner[1] * ey[1]),
            yaw=normalize_angle(-estimate.yaw),
            rms_error_m=estimate.rms_error_m,
            inlier_count=estimate.inlier_count,
            point_count=estimate.point_count,
        )
        return pose, corner, ex

    def quality_ok(self, pose):
        fit = self.config["wall_fit"]
        return (pose.point_count >= int(fit["min_points"]) and
                pose.inlier_count >= int(fit["min_total_inliers"]) and
                pose.rms_error_m <= float(fit["max_rms_error_m"]))

    def _read(self, ws):
        pose, corner, axis = self._fit_packet(self.packet_reader(ws))
        if not self.quality_ok(pose):
            raise LocalLocalizationError("局部定位质量不足")
        if self.previous is not None:
            fit = self.config["wall_fit"]
            if math.hypot(pose.x - self.previous.x, pose.y - self.previous.y) > float(fit["max_position_jump_m"]):
                raise LocalLocalizationError("局部定位位置突跳")
            if abs(normalize_angle(pose.yaw - self.previous.yaw)) > math.radians(float(fit["max_yaw_jump_deg"])):
                raise LocalLocalizationError("局部定位航向突跳")
        self.previous = pose
        return pose, corner, axis

    def initialize(self, ws):
        self.previous = None
        pose, corner, axis = self._read(ws)
        first = pose
        for _ in range(int(self.config["wall_fit"]["initial_samples"]) - 1):
            pose, corner, axis = self._read(ws)
            fit = self.config["wall_fit"]
            if math.hypot(pose.x - first.x, pose.y - first.y) > float(fit["max_initial_position_spread_m"]):
                raise LocalLocalizationError("入口局部定位多帧位置不稳定")
            if abs(normalize_angle(pose.yaw - first.yaw)) > math.radians(float(fit["max_initial_yaw_spread_deg"])):
                raise LocalLocalizationError("入口局部定位多帧航向不稳定")
        return LocalFrame(corner, axis, (0.0, 0.0), pose)

    def read_pose(self, ws):
        return self._read(ws)[0]


def _status_hazards(status):
    if not isinstance(status, dict):
        return ["底盘状态格式无效"]
    hazards = []
    for key in ("emgstop", "emgStop", "wheellock", "wheelLock", "issoftpause", "isSoftPause"):
        value = status.get(key)
        if value not in (None, False, 0, "0", "", [], {}):
            hazards.append(key)
    for key in ("errorcode", "errcode"):
        value = status.get(key)
        if isinstance(value, (list, tuple)):
            values = value
        elif isinstance(value, str) and value.strip().startswith("[") and value.strip().endswith("]"):
            values = [part.strip() for part in value.strip()[1:-1].split(",")]
        else:
            values = [value]
        if any(str(item).strip() not in ("None", "False", "0", "", "60001", "{}") for item in values):
            hazards.append(f"{key}={value}")
    return hazards


class LocalRouteExecutor:
    def __init__(self, ws, localizer, config, *, command_ws=None, clock=None, sleep=None):
        self.ws = ws
        self.localizer = localizer
        self.config = validate_local_config(config, active=True)["control"]
        self.wall_fit = config["wall_fit"]
        self.boundary_margin = float(config["boundary_margin_m"])
        self.carriage_length = localizer.length_m
        self.carriage_width = localizer.width_m
        self.loaded_half_width = float(config["loaded_half_width_m"])
        self.loaded_front = float(config["loaded_front_m"])
        self.loaded_rear = float(config["loaded_rear_m"])
        self.drive_url = config["drive_url"]
        self.command_ws = command_ws
        self.clock = clock or time.monotonic
        self.sleep = sleep or time.sleep
        self.previous_speed = 0.0
        self.previous_steering = 0.0

    def __enter__(self):
        wait_until_route_idle(self.ws)
        status = get_agv_status(self.ws)
        hazards = _status_hazards(status)
        if hazards or status.get("movement") not in (0, False, "0"):
            raise RuntimeError("局部控制接管前底盘未安全停车: " + ",".join(hazards))
        if self.command_ws is None:
            self.command_ws = websocket.create_connection(self.drive_url, timeout=5.0)
        return self

    def __exit__(self, _type, _value, _traceback):
        try:
            self.stop()
        finally:
            if self.command_ws is not None:
                self.command_ws.close()
                self.command_ws = None

    def stop(self, *, hold_steering=False):
        if self.command_ws is not None:
            steering = self.previous_steering if hold_steering else 0.0
            for _ in range(int(self.config["stop_repeats"])):
                remoteControl(self.command_ws, 0.0, steering, 0.0)
        self.previous_speed = 0.0
        if not hold_steering:
            self.previous_steering = 0.0

    def _command(self, pose, target, reverse):
        cfg = self.config
        dx, dy = target[0] - pose.x, target[1] - pose.y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)
        desired_heading = normalize_angle(bearing + (math.pi if reverse else 0.0))
        heading_error = normalize_angle(desired_heading - pose.yaw)
        if abs(heading_error) > math.radians(float(cfg["max_heading_error_deg"])):
            raise RuntimeError("局部路线航向误差超限")
        speed = min(float(cfg["max_speed_m_s"]),
                    max(float(cfg["min_speed_m_s"]), distance * 0.5))
        if reverse:
            speed = -speed
        period = float(cfg["period_s"])
        delta = float(cfg["max_acceleration_m_s2"]) * period
        speed = max(self.previous_speed - delta, min(self.previous_speed + delta, speed))
        if abs(speed) < 1e-6:
            steering = 0.0
        else:
            yaw_rate = float(cfg["heading_gain_s"]) * heading_error
            steering = math.atan(float(cfg["wheelbase_m"]) * yaw_rate / speed)
        steering = max(-float(cfg["max_steering_rad"]),
                       min(float(cfg["max_steering_rad"]), steering))
        max_delta = float(cfg["steering_rate_rad_s"]) * period
        steering = max(self.previous_steering - max_delta,
                       min(self.previous_steering + max_delta, steering))
        self.previous_speed, self.previous_steering = speed, steering
        return speed, steering

    def _check_clearance(self, pose):
        yaw = pose.yaw
        lateral = (self.loaded_half_width * abs(math.cos(yaw))
                   + max(self.loaded_front, self.loaded_rear) * abs(math.sin(yaw)))
        frontward = (self.loaded_front * abs(math.cos(yaw))
                     + self.loaded_half_width * abs(math.sin(yaw)))
        rearward = (self.loaded_rear * abs(math.cos(yaw))
                    + self.loaded_half_width * abs(math.sin(yaw)))
        toward_wall = rearward if math.cos(yaw) >= 0 else frontward
        if (pose.x - toward_wall < self.boundary_margin or
                pose.y - lateral < self.boundary_margin or
                pose.y + lateral > self.carriage_width - self.boundary_margin):
            raise RuntimeError("局部位姿车体包络接近车厢墙面")

    def execute_segment(self, target_pose, *, reverse=False, label="局部目标"):
        if self.command_ws is None:
            raise RuntimeError("局部控制器尚未接管1202")
        target = tuple(float(v) for v in target_pose)
        deadline = self.clock() + float(self.config["segment_timeout_s"])
        settled = 0
        start = None
        try:
            while self.clock() < deadline:
                hazards = _status_hazards(get_agv_status(self.ws))
                if hazards:
                    raise RuntimeError("底盘安全状态异常: " + ",".join(hazards))
                scan_started = self.clock()
                pose = self.localizer.read_pose(self.ws)
                scan_finished = self.clock()
                if scan_finished - scan_started > float(self.wall_fit["max_scan_duration_s"]):
                    raise LocalLocalizationError("局部雷达扫描和拟合超时")
                self._check_clearance(pose)
                if start is None:
                    start = pose
                line_dx, line_dy = target[0] - start.x, target[1] - start.y
                line_length = math.hypot(line_dx, line_dy)
                if line_length > float(self.config["position_tolerance_m"]):
                    cross_track = abs((pose.x - start.x) * line_dy -
                                      (pose.y - start.y) * line_dx) / line_length
                    if cross_track > float(self.config["max_cross_track_error_m"]):
                        raise RuntimeError(f"{label}横向偏离超限")
                distance = math.hypot(target[0] - pose.x, target[1] - pose.y)
                yaw_error = abs(normalize_angle(target[2] - pose.yaw))
                if (distance <= float(self.config["position_tolerance_m"]) and
                        yaw_error <= math.radians(float(self.config["yaw_tolerance_deg"]))):
                    settled += 1
                    self.stop()
                    if settled >= int(self.config["settle_samples"]):
                        return pose
                else:
                    settled = 0
                    pulse_end = min(scan_finished + float(self.config["motion_pulse_s"]), deadline)
                    while self.clock() < pulse_end:
                        if self.clock() - scan_finished > float(self.config["max_pose_age_s"]):
                            raise LocalLocalizationError("局部定位数据过期")
                        speed, steering = self._command(pose, target, reverse)
                        remoteControl(self.command_ws, speed, steering,
                                      float(self.config["steering_speed_rad_s"]))
                        self.sleep(min(float(self.config["period_s"]),
                                       pulse_end - self.clock()))
                    self.stop(hold_steering=True)
                if settled:
                    self.sleep(float(self.config["period_s"]))
            raise TimeoutError(f"{label}局部闭环超时")
        except BaseException:
            self.stop()
            raise

    def return_to_entry(self, entry_pose, *, via=(), reverse=True):
        for index, target in enumerate(via, start=1):
            self.execute_segment(target, reverse=reverse, label=f"返回节点{index}")
        return self.execute_segment(entry_pose.as_tuple(), reverse=reverse, label="返回入口")
