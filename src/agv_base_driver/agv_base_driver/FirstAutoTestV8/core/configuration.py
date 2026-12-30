"""类型化的配置访问和启动前校验。

旧版 ``config.CONFIG`` 仍是现场配置的唯一存储；本模块提供稳定、可测试
的读取边界，避免业务代码到处散落字符串键名。
"""

import math
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, Mapping


@dataclass(frozen=True)
class WorkflowConfig:
    operation_mode: str
    confirmation_mode: str
    active_layout: str
    standalone_box_index: int
    camera_use_fixed_box_correction: bool
    camera_pose_total_timeout: float
    point4_row_x_offset: float
    prepoint_5_node_id: int
    pickup_point_1_node_id: int
    turnaround_point_50: tuple = (2.89281, 0.0778256, 0.079257)
    first_photo_pose: tuple = (6.2225, 1.53981, -3.099)
    turnaround_use_yaw_correction: bool = True
    turnaround_box_geometry: Mapping[str, Any] = field(default_factory=dict)
    turnaround_box_geometry_by_box: Mapping[int, Mapping[str, Any]] = field(default_factory=dict)
    turnaround_stop_poll_interval: float = 0.05

    @property
    def is_camera(self):
        return self.confirmation_mode == "camera"

    @property
    def is_fixed(self):
        return self.confirmation_mode == "fixed"

    @classmethod
    def from_mapping(cls, config: Mapping[str, Any], *, return_points_required=True) -> "WorkflowConfig":
        default_turnaround_geometry = {
            "point16_lateral": 0.20,
            "point17_lateral": 0.15,
            "point18_lateral": 0.08,
            "point16_to_point17": 1.00,
            "point17_to_point18": 1.00,
            "point18_to_point20": 0.60,
            "odd_box_side": "right",
            "even_box_side": "left",
        }
        turnaround_geometry = default_turnaround_geometry.copy()
        turnaround_geometry.update(config.get("turnaround_box_geometry", {}) or {})
        by_box = {
            int(index): dict(values)
            for index, values in (config.get("turnaround_box_geometry_by_box", {}) or {}).items()
        }
        experimental = str(config.get("workflow_mode", "six_box")) in (
            "dynamic_single_box", "dynamic_map_batch"
        )
        legacy = config if experimental else {}
        value = cls(
            operation_mode=str(config.get("operation_mode", "normal")),
            confirmation_mode=str(config.get("point_4_confirmation_mode", "manual_turnaround")),
            active_layout=str(config.get("active_box_layout", "three_rows_two_cols")),
            standalone_box_index=int(config.get("standalone_box_index", 0)),
            camera_use_fixed_box_correction=bool(legacy.get("camera_use_fixed_box_correction", True)),
            camera_pose_total_timeout=float(legacy.get("camera_pose_total_timeout", 210.0)),
            point4_row_x_offset=float(legacy.get("point4_row_x_offset", 1.4)),
            prepoint_5_node_id=int(legacy.get("prepoint_5_node_id", 55)),
            pickup_point_1_node_id=int(legacy.get("pickup_point_1_node_id", 1)),
            turnaround_point_50=tuple(legacy.get(
                "turnaround_point_50", (2.89281, 0.0778256, 0.079257)
            )),
            first_photo_pose=tuple(legacy.get(
                "FIRST_PHOTO_POSE", (6.2225, 1.53981, -3.099)
            )),
            turnaround_use_yaw_correction=config.get(
                "turnaround_use_yaw_correction", True
            ),
            turnaround_box_geometry=turnaround_geometry,
            turnaround_box_geometry_by_box=by_box,
            turnaround_stop_poll_interval=float(config.get(
                "turnaround_stop_poll_interval", 0.05
            )),
        )
        return value.validate(config, return_points_required=return_points_required)

    def validate(self, raw=None, *, return_points_required=True) -> "WorkflowConfig":
        if self.operation_mode != "normal":
            raise ValueError("box_relocation 该流程已移除；operation_mode 只能是 normal")
        experimental = str((raw or {}).get("workflow_mode", "six_box")) in (
            "dynamic_single_box", "dynamic_map_batch"
        )
        allowed_modes = ("handshake_turnaround", "manual_turnaround")
        if experimental:
            allowed_modes += ("camera_turnaround",)
        if self.confirmation_mode not in allowed_modes:
            raise ValueError(
                "manual/camera/fixed 该流程已移除；point_4_confirmation_mode "
                "只能是 handshake_turnaround 或 manual_turnaround；"
                "camera_turnaround已退出正式六箱入口"
            )
        if self.active_layout != "three_rows_two_cols":
            raise ValueError("active_box_layout 只支持 three_rows_two_cols（三排两列）")
        if self.standalone_box_index != 0:
            raise ValueError("独立单箱流程已移除；standalone_box_index 必须为0")
        if self.camera_pose_total_timeout <= 0 or self.point4_row_x_offset < 0:
            raise ValueError("相机等待超时必须大于0，排间距不能为负数")
        if self.prepoint_5_node_id == self.pickup_point_1_node_id:
            raise ValueError("相机55点和1点编号不能相同")
        if len(self.turnaround_point_50) != 3 or not all(
            math.isfinite(float(value)) for value in self.turnaround_point_50
        ):
            raise ValueError("turnaround_point_50必须是三个有限数值")
        if len(self.first_photo_pose) != 3 or not all(
            math.isfinite(float(value)) for value in self.first_photo_pose
        ):
            raise ValueError("FIRST_PHOTO_POSE必须是三个有限数值(rad)")
        if not isinstance(self.turnaround_use_yaw_correction, bool):
            raise ValueError("turnaround_use_yaw_correction必须是bool")
        if (not math.isfinite(self.turnaround_stop_poll_interval) or
                self.turnaround_stop_poll_interval <= 0.0):
            raise ValueError("turnaround_stop_poll_interval必须是大于0的有限数值")
        geometry_names = (
            "point16_lateral", "point17_lateral", "point18_lateral",
            "point16_to_point17", "point17_to_point18", "point18_to_point20",
        )
        try:
            geometry_values = [float(self.turnaround_box_geometry[name]) for name in geometry_names]
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("turnaround_box_geometry缺少有效距离参数") from exc
        if any(not math.isfinite(value) for value in geometry_values):
            raise ValueError("turnaround_box_geometry距离必须是有限数值")
        for key in ("odd_box_side", "even_box_side"):
            if str(self.turnaround_box_geometry.get(key, "")).lower() not in ("left", "right"):
                raise ValueError(f"{key}必须为left或right")
        if self.turnaround_box_geometry_by_box:
            if set(self.turnaround_box_geometry_by_box) != set(range(1, 7)):
                raise ValueError("turnaround_box_geometry_by_box必须完整包含1到6箱")
            by_box_names = geometry_names
            for box_index, box_geometry in self.turnaround_box_geometry_by_box.items():
                if not isinstance(box_geometry, Mapping):
                    raise ValueError(f"第{box_index}箱turnaround_box_geometry必须是配置对象")
                try:
                    box_values = [float(box_geometry[name]) for name in by_box_names]
                except (KeyError, TypeError, ValueError) as exc:
                    raise ValueError(f"第{box_index}箱缺少有效基础几何参数") from exc
                if any(not math.isfinite(value) for value in box_values):
                    raise ValueError(f"第{box_index}箱基础几何参数必须是有限数值")
                if str(box_geometry.get("side", "")).lower() not in ("left", "right"):
                    raise ValueError(f"第{box_index}箱side必须为left或right")
        if experimental:
            compensation = ((raw or {}).get("pickup_lateral_compensation", {}) or {})
            if not isinstance(compensation.get("enabled", True), bool):
                raise ValueError("pickup_lateral_compensation.enabled必须是bool")
            if str(compensation.get("error_source", "map_y")) != "map_y":
                raise ValueError("pickup_lateral_compensation.error_source必须为map_y")
            try:
                message_timeout = float(compensation.get("message_timeout_s", 2.0))
                limits = compensation.get("limits_m", {}) or {}
                limit_values = [
                    float(limits[box_index][direction])
                    for box_index in range(1, 7)
                    for direction in ("carriage_left", "carriage_right")
                ]
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(
                    "pickup_lateral_compensation缺少1到6箱的"
                    "carriage_left/carriage_right限幅"
                ) from exc
            if not math.isfinite(message_timeout) or message_timeout < 0.0:
                raise ValueError("pickup_lateral_compensation.message_timeout_s必须是有限非负数")
            if any(not math.isfinite(value) or value < 0.0 for value in limit_values):
                raise ValueError(
                    "pickup_lateral_compensation的carriage_left/carriage_right"
                    "限幅必须是有限非负数"
                )
            paired = ((raw or {}).get("paired_box_spacing_compensation", {}) or {})
            if not isinstance(paired.get("enabled", True), bool):
                raise ValueError("paired_box_spacing_compensation.enabled必须是bool")
            if not isinstance(paired.get("include_point20_arrival_error", True), bool):
                raise ValueError(
                    "paired_box_spacing_compensation.include_point20_arrival_error必须是bool"
                )
            try:
                predecessors = {
                    int(successor): int(predecessor)
                    for successor, predecessor in (paired.get("predecessors", {}) or {}).items()
                }
                inherited_limit = float(paired["max_abs_inherited_offset_m"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("paired_box_spacing_compensation配置无效") from exc
            if predecessors != {2: 1, 4: 3, 6: 5}:
                raise ValueError(
                    "paired_box_spacing_compensation.predecessors必须为{2:1,4:3,6:5}"
                )
            if not math.isfinite(inherited_limit) or inherited_limit < 0.0:
                raise ValueError(
                    "paired_box_spacing_compensation.max_abs_inherited_offset_m"
                    "必须是有限非负数"
                )
        if not experimental:
            if (raw or {}).get("localization_mode", "global_map") != "global_map":
                raise ValueError("正式六箱只使用global_map；局部定位请使用独立实验入口")
            if return_points_required:
                validate_turnaround_return_points(raw or {})
            try:
                timeout = float((raw or {}).get("turnaround_confirmation_timeout", 210.0))
                angle = float((raw or {}).get("turnaround_rotation_angle_deg", 180.0))
            except (TypeError, ValueError) as exc:
                raise ValueError("掉头角度或握手超时无效") from exc
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("turnaround_confirmation_timeout必须是有限正数")
            if not math.isfinite(angle) or angle != 180.0:
                raise ValueError("正式六箱turnaround_rotation_angle_deg必须为相对180度")
            handoff_h = (raw or {}).get("turnaround_handoff_fork_height_m", 0.11)
            if (isinstance(handoff_h, bool) or not isinstance(handoff_h, (int, float))
                    or not math.isfinite(handoff_h) or handoff_h < 0):
                raise ValueError("turnaround_handoff_fork_height_m必须为非负有限数值")
            lift_r = (raw or {}).get("turnaround_return_lift_trigger_radius_m", 0.30)
            if (isinstance(lift_r, bool) or not isinstance(lift_r, (int, float))
                    or not math.isfinite(lift_r) or lift_r <= 0):
                raise ValueError("turnaround_return_lift_trigger_radius_m必须为有限正数")
            rotation = (raw or {}).get("rotate_in_place", {})
            try:
                rotation_timeout = float(rotation.get("timeout", 120.0))
            except (AttributeError, TypeError, ValueError) as exc:
                raise ValueError("rotate_in_place.timeout必须为有限正数") from exc
            if not math.isfinite(rotation_timeout) or rotation_timeout <= 0:
                raise ValueError("rotate_in_place.timeout必须为有限正数")
        return self


def validate_turnaround_return_points(raw):
    """Validate global-map base poses, refusing unset deployment coordinates."""
    points = raw.get("turnaround_return_points")
    if not isinstance(points, Mapping):
        raise ValueError("请配置turnaround_return_points的odd/even全局地图坐标")
    result = {}
    for key in ("odd", "even"):
        pose = points.get(key)
        try:
            if not isinstance(pose, (tuple, list)) or len(pose) != 3:
                raise ValueError()
            if any(isinstance(v, (bool, str)) for v in pose):
                raise ValueError()
            pose = tuple(float(v) for v in pose)
            if not all(math.isfinite(v) for v in pose):
                raise ValueError()
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"请配置turnaround_return_points.{key}=(x,y,yaw)：全局坐标，yaw为调头前弧度") from exc
        result[key] = pose
    raw_step = points.get("row_x_step_m")
    if isinstance(raw_step, (bool, str)):
        raise ValueError("turnaround_return_points.row_x_step_m必须为有限数值（单位米）")
    try:
        step = float(raw_step)
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError("turnaround_return_points.row_x_step_m必须为有限数值（单位米）") from exc
    if not math.isfinite(step):
        raise ValueError("turnaround_return_points.row_x_step_m必须为有限数值（单位米）")
    result["row_x_step_m"] = step
    yaw_mode = str(points.get("yaw_mode", "return")).strip().lower()
    if yaw_mode not in ("return", "pickup"):
        raise ValueError("turnaround_return_points.yaw_mode 必须为 'pickup' 或 'return'")
    result["yaw_mode"] = yaw_mode
    return result


def _flip_yaw_pi(yaw):
    angle = math.remainder(float(yaw) + math.pi, 2.0 * math.pi)
    if angle <= -math.pi + 1e-12:
        return math.pi
    return angle


def turnaround_return_pose(next_box_index, raw):
    """返回退库到 29/30 点（尚未空载调头）时的目标位姿。

    当 yaw_mode == "pickup" 时，自动把 odd/even 的取货朝向翻转 180° 作为退回朝向。
    """
    if type(next_box_index) is not int or next_box_index not in range(1, 7):
        raise ValueError("退回点的下一箱号必须为2到6")
    points = validate_turnaround_return_points(raw)
    key = "odd" if next_box_index % 2 else "even"
    x, y, yaw = points[key]
    if points["yaw_mode"] == "pickup":
        yaw = _flip_yaw_pi(yaw)
    x_offset = points["row_x_step_m"] if next_box_index >= 5 else 0.0
    return (x + x_offset, y, yaw)


def turnaround_pickup_pose(box_index, raw):
    """返回在 29/30 点面对货架准备取货时的目标位姿（用于第1箱首程等）。

    当 yaw_mode == "pickup" 时直接沿用 odd/even 朝向；
    当 yaw_mode == "return" 时自动把退回朝向翻转 180°。
    """
    if type(box_index) is not int or box_index not in range(1, 7):
        raise ValueError("取货箱号必须为1到6")
    points = validate_turnaround_return_points(raw)
    key = "odd" if box_index % 2 else "even"
    x, y, yaw = points[key]
    if points["yaw_mode"] == "return":
        yaw = _flip_yaw_pi(yaw)
    x_offset = points["row_x_step_m"] if box_index >= 5 else 0.0
    return (x + x_offset, y, yaw)


def load_config(raw=None, *, return_points_required=True):
    if raw is None:
        from ..config import CONFIG
        raw = CONFIG
    return WorkflowConfig.from_mapping(raw, return_points_required=return_points_required)


def validate_config(raw, *, experimental=False, return_points_required=True):
    """校验配置；仅当调用者已验证显式五点目标时跳过全局退回点输入。"""
    from .loading_safety import LoadingSafetyConfig
    safety = LoadingSafetyConfig.load(raw)
    if (safety.suspended_enabled or safety.person_detection_enabled) and (
            experimental or raw.get('workflow_mode', 'six_box') != 'six_box'):
        raise ValueError('门口悬空／视觉检测只支持正式六箱流程（全局图或局部图）')
    if experimental:
        raw = dict(raw, workflow_mode="dynamic_map_batch")
    if str((raw or {}).get("point_4_confirmation_mode")) in ("camera_turnaround", "handshake_turnaround", "manual_turnaround"):
        from ..control.motion import get_node_speed
        for stage in ("loading_route2", "return", "final_return"):
            get_node_speed(stage, config=raw)
    if (raw or {}).get("carriage_yaw_source", "left_wall") not in ("left_wall", "model"):
        raise ValueError("carriage_yaw_source必须是left_wall或model")
    first_pt = (raw or {}).get("first_handoff_point")
    if first_pt is not None:
        if (not isinstance(first_pt, (tuple, list)) or len(first_pt) != 3
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in first_pt)):
            raise ValueError("first_handoff_point 必须是包含 3 个有限数值的 (x, y, yaw) 元组或 None")
    door_wp_outside = (raw or {}).get("turnaround_return_door_waypoint_outside_m")
    if door_wp_outside is not None:
        if (isinstance(door_wp_outside, bool)
                or not isinstance(door_wp_outside, (int, float))
                or not math.isfinite(float(door_wp_outside))
                or float(door_wp_outside) < 0.1):
            raise ValueError("turnaround_return_door_waypoint_outside_m 必须是 >= 0.1 的有限正数")
    dynamic = (raw or {}).get("dynamic_single_box", {}) or {}
    workflow_mode = str((raw or {}).get("workflow_mode", "six_box"))
    if workflow_mode not in ("six_box", "dynamic_single_box", "dynamic_map_batch"):
        raise ValueError("workflow_mode必须是six_box、dynamic_single_box或dynamic_map_batch")
    if workflow_mode in ("dynamic_single_box", "dynamic_map_batch") or bool(dynamic.get("enabled", False)):
        if str(dynamic.get("pickup_mode", "manual")) not in ("manual", "camera"):
            raise ValueError("dynamic_single_box.pickup_mode必须是manual或camera")
        for name in (
            "map_switch_timeout_s", "localization_timeout_s", "route_timeout_s",
            "mapping_start_timeout_s", "mapping_preflight_timeout_s",
        ):
            try:
                value = float(dynamic.get(name))
            except (TypeError, ValueError) as exc:
                raise ValueError(f"dynamic_single_box.{name}必须是数值") from exc
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"dynamic_single_box.{name}必须大于0")
        try:
            stable_samples = int(dynamic.get("localization_stable_samples", 2))
        except (TypeError, ValueError) as exc:
            raise ValueError("dynamic_single_box.localization_stable_samples必须是整数") from exc
        if stable_samples <= 0:
            raise ValueError("dynamic_single_box.localization_stable_samples必须大于0")
        try:
            box_count = int(dynamic.get("box_count", 6))
            speed = float(dynamic.get("mapping_speed_m_s", 0.5))
        except (TypeError, ValueError) as exc:
            raise ValueError("dynamic_single_box.box_count或mapping_speed_m_s无效") from exc
        if box_count != 6:
            raise ValueError("动态地图批次当前必须执行六箱")
        if not math.isfinite(speed) or speed <= 0.0:
            raise ValueError("dynamic_single_box.mapping_speed_m_s必须大于0")
        try:
            settle = float(dynamic.get("mapping_start_settle_s", 1.0))
        except (TypeError, ValueError) as exc:
            raise ValueError("dynamic_single_box.mapping_start_settle_s必须是数值") from exc
        if not math.isfinite(settle) or settle < 0.0:
            raise ValueError("dynamic_single_box.mapping_start_settle_s必须是非负有限数")
        control_mode = str(dynamic.get("mapping_control_mode", "wall_distance"))
        dimension = str(dynamic.get("map_dimension", "2d"))
        if dimension not in ("2d", "3d"):
            raise ValueError("dynamic_single_box.map_dimension必须是2d或3d")
        if dimension == "3d" and control_mode != "wall_distance":
            raise ValueError("三维动态建图仅支持轮式/实时墙距控制，不使用旧地图路线")
        if control_mode not in ("wall_distance", "navigation", "table"):
            raise ValueError(
                "dynamic_single_box.mapping_control_mode必须是wall_distance、navigation或table"
            )
        targets = dynamic.get("wall_distance_targets_m", {}) or {}
        if control_mode == "wall_distance":
            from .wheel_mapping import wheel_config
            wheel_config(dynamic)
        for name in ("S", "A", "C"):
            try:
                value = float(targets[name])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(
                    f"dynamic_single_box.wall_distance_targets_m.{name}必须是数值"
                ) from exc
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"dynamic_single_box.wall_distance_targets_m.{name}必须是有限正数"
                )
        wall_control = dynamic.get("wall_distance_control", {}) or {}
        for name in (
            "speed_forward_m_s", "speed_backward_m_s", "max_speed_m_s",
            "distance_tolerance_m", "angle_tolerance_deg", "control_period_s",
            "segment_timeout_s", "wall_jump_limit_m", "wall_fit_threshold_m",
            "front_wall_fit_angle_limit_deg", "wall_angle_limit_deg",
            "sector_half_angle_deg", "max_range_m",
            "distance_kp", "heading_kp", "odom_correction_gain",
            "max_steering_rad",
        ):
            try:
                value = float(wall_control[name])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(
                    f"dynamic_single_box.wall_distance_control.{name}必须是数值"
                ) from exc
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(
                    f"dynamic_single_box.wall_distance_control.{name}必须是有限正数"
                )
        try:
            wall_min_points = int(wall_control["wall_fit_min_points"])
            wall_stable_samples = int(wall_control["stable_samples"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("wall_distance_control的点数参数必须是整数") from exc
        if wall_min_points < 2 or wall_stable_samples <= 0:
            raise ValueError("wall_distance_control的点数参数无效")
        points = dynamic.get("mapping_points", {}) or {}
        for name in ("S", "A", "C"):
            pose = points.get(name)
            if not isinstance(pose, (list, tuple)) or len(pose) != 3:
                raise ValueError(f"dynamic_single_box.mapping_points.{name}必须为[x,y,yaw]")
            try:
                values = [float(item) for item in pose]
            except (TypeError, ValueError) as exc:
                raise ValueError(f"dynamic_single_box.mapping_points.{name}无效") from exc
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f"dynamic_single_box.mapping_points.{name}必须为有限数")
        for name in ("mapping_route_in", "mapping_route_out"):
            routes = dynamic.get(name, [])
            if not isinstance(routes, (list, tuple)):
                raise ValueError(f"dynamic_single_box.{name}必须是数组")
            for index, item in enumerate(routes):
                if not isinstance(item, dict):
                    raise ValueError(f"dynamic_single_box.{name}[{index}]必须是对象")
                pose = item.get("pose")
                if not isinstance(pose, (list, tuple)) or len(pose) != 3:
                    raise ValueError(f"dynamic_single_box.{name}[{index}].pose必须为[x,y,yaw]")
                try:
                    values = [float(value) for value in pose]
                    route_type = int(item.get("route_type", 0))
                except (TypeError, ValueError) as exc:
                    raise ValueError(f"dynamic_single_box.{name}[{index}]数值无效") from exc
                if not all(math.isfinite(value) for value in values) or route_type not in (0, 2):
                    raise ValueError(f"dynamic_single_box.{name}[{index}]位姿或route_type无效")
    if workflow_mode == "six_box":
        validate_batch_start(raw)
        if raw.get("point_4_confirmation_mode") == "handshake_turnaround":
            validate_handshake_topics(raw)
    result = load_config(raw, return_points_required=return_points_required)
    mode = str(raw.get("localization_mode", "global_map"))
    if mode not in ("global_map", "carriage_local"):
        raise ValueError("localization_mode必须是global_map或carriage_local")
    if mode == "carriage_local":
        from ..carriage_local import validate_local_config, local_box_points
        validate_local_config(raw.get("carriage_local"), active=True)
        model = raw["carriage_model"]
        local_box_points(raw, model["length_m"], model["width_m"],
                         layout_name=result.active_layout)
    return result


def static_config(raw=None):
    """返回一份只读浅拷贝，明确不包含运行时扫描字段。"""
    if raw is None:
        from ..config import CONFIG
        raw = CONFIG
    runtime_keys = {
        "CarriageAngle", "CarriageLength", "CarriageWidth", "angle_start",
        "increment", "range_min", "range_max", "readed_param",
    }
    return MappingProxyType({key: value for key, value in raw.items() if key not in runtime_keys})


def validate_batch_start(raw):
    """CLI可选当前全局图或先建局部图；关闭的按钮坐标无需填写。"""
    start = raw.get("batch_start", {})
    if not isinstance(start, Mapping):
        raise ValueError("batch_start必须是配置对象")
    button = start.get("button", {})
    if not isinstance(button, Mapping):
        raise ValueError("batch_start.button必须是配置对象")
    if (start.get("trigger", "cli") != "cli"
            or type(start.get("use_local_map", False)) is not bool
            or button.get("enabled", False) is not False):
        raise ValueError("batch_start要求trigger=cli、布尔use_local_map及button.enabled=False；按钮派车未启用")
    expected_global = start.get("expected_global_map", None)
    if expected_global is not None and (not isinstance(expected_global, str) or not expected_global.strip()):
        raise ValueError("batch_start.expected_global_map必须是全局地图名称字符串或None")
    if start.get("use_local_map", False):
        if start.get("local_plan_mode", "saved_map_scan") not in ("saved_map_scan", "saved_map_registration", "mapping_scan"):
            raise ValueError("batch_start.local_plan_mode必须是saved_map_scan、saved_map_registration或mapping_scan")
        if raw.get("carriage_detection_mode") != "fixed_model" or raw.get("localization_mode", "global_map") != "global_map":
            raise ValueError("local mapping integration requires the flat fixed_model scanner")
        if not isinstance(start.get("local_mapping_config"), str) or not start['local_mapping_config'].strip():
            raise ValueError("local_mapping_config is required")
    return start


def validate_handshake_topics(raw):
    """正式流程使用两个独立绝对话题，防止本机请求变成完成确认。"""
    topics = [raw.get("pickup_status_topic"), raw.get("navigation_status_topic")]
    if any(not isinstance(t, str) or not t.startswith("/") or t == "/"
           or any(c.isspace() for c in t) for t in topics):
        raise ValueError("pickup_status_topic/navigation_status_topic必须为有效绝对话题")
    if topics[0] == topics[1]:
        raise ValueError("pickup_status_topic与navigation_status_topic必须不同")
    return tuple(topics)
