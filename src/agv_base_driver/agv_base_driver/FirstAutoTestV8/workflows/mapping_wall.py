"""前墙距离闭环建图控制。

建图模式下控制器可能不再提供有效的全局 TABLE 0x100 位姿。本模块只依赖
getLaser、getAgvStatus 的速度/安全状态和 1202 cmd_vel，使用里程积分作为
主进度，前墙法向距离作为闭环修正。
"""

from __future__ import annotations

import math
import json
import threading
import time
from dataclasses import dataclass, asdict
from pathlib import Path

import websocket

from ..route_control import remoteControl
from ..table_api import (
    control_state_is_idle, get_agv_status, get_control_state,
    RosScanSubscriber,
)
from ..core.carriage_model import CarriageModelError, fit_carriage_model


class WallDistanceError(RuntimeError):
    """墙距或底盘状态不满足安全运动条件。"""


@dataclass(frozen=True)
class WallEstimate:
    distance_m: float
    angle_error_rad: float
    point_count: int
    rms_error_m: float
    normal_x: float
    normal_y: float
    selector: str = "sector_line"
    front_coverage_m: float = 0.0
    left_coverage_m: float = 0.0
    right_coverage_m: float = 0.0
    inlier_count: int = 0
    rejected_count: int = 0
    depth_span_m: float = 0.0

    def as_dict(self):
        return asdict(self)


class FixedModelFrontWallTracker:
    """Track the carriage front wall using the existing fixed U model.

    This is deliberately separate from ``scan_carriage``.  It consumes one
    scan in the body frame and only returns the closed/front wall used by the
    motion loop; the production corner extraction code is untouched.
    """

    def __init__(self, config=None):
        self.config = dict(config or {})
        model = self.config.get("carriage_model") or {}
        self.model = dict(model)
        self.previous_distance = None
        self.previous_normal = None
        self.previous_carriage_yaw = None
        self.previous_timestamp = None

    @staticmethod
    def _yaw_delta(first, second):
        if first is None or second is None:
            return 0.0
        # The carriage long axis has 180 degree line symmetry.
        value = (float(first) - float(second) + math.pi / 2.0) % math.pi
        return abs(value - math.pi / 2.0)

    def _points_for_model(self, packet):
        points = laser_points_in_body(packet)
        model = self.model
        # The stationary carriage scan uses a narrow entrance ROI.  During
        # motion, especially at A (about 2.1 m from the front wall), the side
        # walls occupy the lateral sector and must remain available to validate
        # the U geometry.  This is a tracker-only ROI; corner extraction is
        # unchanged.
        angle_min = math.radians(float(self.config.get(
            "front_wall_roi_angle_min_deg", -180.0)))
        angle_max = math.radians(float(self.config.get(
            "front_wall_roi_angle_max_deg", 180.0)))
        range_min = float(model.get("roi_range_min_m", 0.5))
        range_max = float(model.get("roi_range_max_m", 15.0))
        return [
            point for point in points
            if range_min <= math.hypot(*point) <= range_max
            and angle_min <= math.atan2(point[1], point[0]) <= angle_max
        ]

    def estimate(self, packet, *, speed_m_s=0.0, timestamp=None):
        model = self.model
        points = self._points_for_model(packet)
        if not points:
            raise WallDistanceError("fixed_model前墙ROI没有有效点")
        expected_yaw = self.previous_carriage_yaw
        if expected_yaw is None and self.config.get("front_wall_expected_yaw_deg") is not None:
            expected_yaw = math.radians(float(
                self.config.get("front_wall_expected_yaw_deg", 0.0)
            ))
        try:
            estimate = fit_carriage_model(
                points,
                length_m=float(model.get("length_m", self.config.get(
                    "front_wall_expected_length_m", 4.2))),
                width_m=float(model.get("width_m", self.config.get(
                    "front_wall_expected_width_m", 2.1))),
                sensor_origin=(0.0, 0.0),
                ransac_threshold_m=float(model.get(
                    "ransac_threshold_m", self.config.get("wall_fit_threshold_m", 0.04))),
                ransac_iterations=int(model.get("ransac_iterations", 1200)),
                min_line_inliers=int(model.get("min_line_inliers", 8)),
                min_front_coverage_m=float(self.config.get(
                    "front_wall_min_coverage_m", model.get("min_front_coverage_m", 1.6))),
                min_side_coverage_m=float(self.config.get(
                    "front_wall_min_side_coverage_m", model.get("min_side_coverage_m", 2.5))),
                orthogonal_tolerance_deg=float(model.get("orthogonal_tolerance_deg", 8.0)),
                max_rms_error_m=float(model.get("max_rms_error_m", 0.05)),
                min_total_inliers=int(model.get(
                    "frame_min_total_inliers", model.get("min_total_inliers", 24))),
                random_seed=int(model.get("random_seed", 0)),
                expected_yaw=expected_yaw,
                expected_yaw_tolerance_deg=float(model.get(
                    "expected_axis_tolerance_deg", 20.0)),
                require_both_sides=True,
                width_tolerance_m=float(model.get("side_width_tolerance_m", 0.25)),
                dimension_tolerance_m=float(model.get("dimension_fit_tolerance_m", 0.12)),
                max_candidates=int(model.get("max_line_candidates", 64)),
                parallel_tolerance_deg=float(model.get("parallel_tolerance_deg", 12.0)),
            )
        except (CarriageModelError, ValueError, TypeError) as exc:
            diagnostics = getattr(exc, "diagnostics", {})
            detail = ", ".join("%s=%s" % item for item in diagnostics.items())
            raise WallDistanceError(
                "fixed_model前墙拟合失败%s: %s" % ((" (" + detail + ")") if detail else "", exc)
            ) from exc

        e_long = (math.cos(float(estimate.yaw)), math.sin(float(estimate.yaw)))
        e_left = (-e_long[1], e_long[0])
        observed_width = getattr(estimate, "observed_side_distance_m", None)
        if observed_width is None or not math.isfinite(float(observed_width)):
            observed_width = float(model.get("width_m", 2.1))
        # fit_carriage_model exposes the historical front-left endpoint.  The
        # opposite front endpoint is one width along its left axis.
        front_right = (
            float(estimate.front_left[0]) + float(observed_width) * e_left[0],
            float(estimate.front_left[1]) + float(observed_width) * e_left[1],
        )
        midpoint = (
            (float(estimate.front_left[0]) + front_right[0]) / 2.0,
            (float(estimate.front_left[1]) + front_right[1]) / 2.0,
        )
        normal = e_long
        projection = normal[0] * midpoint[0] + normal[1] * midpoint[1]
        if projection < 0.0:
            normal = (-normal[0], -normal[1])
            projection = -projection
        if not math.isfinite(projection) or projection <= 0.0:
            raise WallDistanceError("fixed_model前墙法向距离无效")
        now = self.previous_timestamp if timestamp is None else float(timestamp)
        if now is None:
            now = time.monotonic()
        if self.previous_distance is not None and self.previous_timestamp is not None:
            dt = max(0.0, min(1.0, now - self.previous_timestamp))
            predicted = self.previous_distance - float(speed_m_s) * dt
            noise = float(self.config.get("front_wall_tracking_noise_m", 0.08))
            timeout = float(self.config.get("front_wall_tracking_timeout_s", 1.0))
            allowed = noise + abs(float(speed_m_s)) * max(dt, 0.1) * 2.5
            if dt <= timeout and abs(projection - predicted) > allowed:
                raise WallDistanceError(
                    "fixed_model前墙候选不连续: current=%.3f predicted=%.3f "
                    "delta=%.3f allowed=%.3f" %
                    (projection, predicted, abs(projection - predicted), allowed)
                )
            yaw_limit = float(self.config.get("expected_axis_tolerance_deg", 20.0))
            if self._yaw_delta(float(estimate.yaw), self.previous_carriage_yaw) > math.radians(yaw_limit):
                raise WallDistanceError("fixed_model车库方向候选不连续")
            if self.previous_normal is not None:
                normal_dot = (
                    normal[0] * self.previous_normal[0]
                    + normal[1] * self.previous_normal[1]
                )
                if normal_dot < math.cos(math.radians(yaw_limit)):
                    raise WallDistanceError("fixed_model前墙法向候选不连续")

        result = WallEstimate(
            distance_m=float(projection),
            angle_error_rad=float(math.atan2(normal[1], normal[0])),
            point_count=int(estimate.point_count),
            rms_error_m=float(estimate.rms_error_m),
            normal_x=float(normal[0]), normal_y=float(normal[1]),
            selector="fixed_model",
            front_coverage_m=float(estimate.front_coverage_m),
            left_coverage_m=float(estimate.left_coverage_m),
            right_coverage_m=float(estimate.right_coverage_m),
            inlier_count=int(estimate.inlier_count),
        )
        self.previous_distance = result.distance_m
        self.previous_normal = (result.normal_x, result.normal_y)
        self.previous_carriage_yaw = float(estimate.yaw)
        self.previous_timestamp = now
        return result


def _fit_wall(points, *, direction, min_points=30, threshold=0.04,
              sector_half_angle_deg=25.0, max_range_m=30.0,
              candidate_angle_limit_deg=25.0,
              max_angle_error_deg=None):
    """在车体坐标系中拟合前/后方墙线。

    ``direction`` 为 +1（车头朝墙的正向行驶）或 -1（倒车离墙）。
    通过运动方向选择墙所在半平面，避免把左右侧墙误选为目标墙。
    """
    if direction not in (1, -1):
        raise ValueError("direction必须是1或-1")
    candidates = []
    half_angle = math.radians(float(sector_half_angle_deg))
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        distance = math.hypot(x, y)
        if distance <= 0.05 or distance > float(max_range_m):
            continue
        angle = math.atan2(y, x)
        # 正向时墙在车头，倒车时墙在车尾。角度窗口允许小幅偏航。
        center = 0.0 if direction == 1 else math.pi
        error = (angle - center + math.pi) % (2.0 * math.pi) - math.pi
        if abs(error) <= half_angle:
            candidates.append((float(x), float(y)))
    if len(candidates) < int(min_points):
        raise WallDistanceError(
            f"前墙有效点不足: {len(candidates)}/{int(min_points)}"
        )

    def fit_tls(work):
        cx = sum(p[0] for p in work) / len(work)
        cy = sum(p[1] for p in work) / len(work)
        sxx = sum((p[0] - cx) ** 2 for p in work)
        syy = sum((p[1] - cy) ** 2 for p in work)
        sxy = sum((p[0] - cx) * (p[1] - cy) for p in work)
        line_angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        nx, ny = -math.sin(line_angle), math.cos(line_angle)
        if direction * nx < 0.0:
            nx, ny = -nx, -ny
        signed_distance = nx * cx + ny * cy
        # RANSAC 取到的同一条直线法向可能整体反向。距离闭环只需要
        # 法向距离的正值；统一法向符号，避免瞬时符号翻转误报“距离无效”。
        if signed_distance < 0.0:
            nx, ny = -nx, -ny
            signed_distance = -signed_distance
        residuals = [nx * x + ny * y - signed_distance for x, y in work]
        rms = math.sqrt(sum(value * value for value in residuals) / len(residuals))
        return nx, ny, signed_distance, residuals, rms

    # Deterministic RANSAC prevents parallel side walls and obstacles from
    # dominating a least-squares fit over the entire forward scan sector.
    best = None
    count = len(candidates)
    # 建图车体沿车库方向直线行走。墙线角度只作为诊断和可选的拟合
    # 约束，不能因为车辆已经越过目标或墙线有小角度偏差而卡住流程。
    candidate_angle_limit = (
        None if candidate_angle_limit_deg in (None, 0, False)
        else math.radians(float(candidate_angle_limit_deg))
    )
    final_angle_limit = (
        None if max_angle_error_deg in (None, 0, False)
        else math.radians(float(max_angle_error_deg))
    )
    iterations = min(600, max(100, count * 2))
    for iteration in range(iterations):
        first = (iteration * 37) % count
        second = (first + 1 + (iteration * 101) % (count - 1)) % count
        x1, y1 = candidates[first]
        x2, y2 = candidates[second]
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length < 0.05:
            continue
        nx, ny = -dy / length, dx / length
        if direction * nx < 0.0:
            nx, ny = -nx, -ny
        angle_error = math.atan2(ny, direction * nx)
        if candidate_angle_limit is not None and abs(angle_error) > candidate_angle_limit:
            continue
        distance = nx * x1 + ny * y1
        # 即使关闭严格角度阈值，也不能接受法向投影在车辆后方的
        # 直线，否则侧墙/遮挡线可能被 RANSAC 选中并产生负距离。
        if distance <= 0.0:
            continue
        inliers = [p for p in candidates
                   if abs(nx * p[0] + ny * p[1] - distance) <= float(threshold)]
        if len(inliers) < int(min_points):
            continue
        fit = fit_tls(inliers)
        if fit[2] <= 0.0:
            continue
        candidate = (len(inliers), -fit[4], inliers)
        if best is None or candidate[:2] > best[:2]:
            best = candidate
    if best is None:
        raise WallDistanceError("前墙没有满足角度和残差阈值的直线")
    work = best[2]
    nx, ny, signed_distance, residuals, rms = fit_tls(work)
    refined = [point for point, residual in zip(work, residuals)
               if abs(residual) <= float(threshold)]
    if len(refined) >= int(min_points):
        work = refined
        nx, ny, signed_distance, residuals, rms = fit_tls(work)
    if rms > float(threshold):
        raise WallDistanceError(
            f"前墙拟合残差超限: rms={rms:.3f}m > {float(threshold):.3f}m"
        )
    if signed_distance <= 0.0:
        raise WallDistanceError("前墙法向距离无效")
    angle_error = math.atan2(ny, direction * nx)
    if final_angle_limit is not None and abs(angle_error) > final_angle_limit:
        raise WallDistanceError(
            "前墙角度超限: %.2fdeg" % math.degrees(angle_error)
        )
    return WallEstimate(
        distance_m=float(signed_distance),
        angle_error_rad=float(angle_error),
        point_count=len(work),
        rms_error_m=float(rms),
        normal_x=float(nx),
        normal_y=float(ny),
    )


def laser_points_in_body(packet):
    """把 getLaser packet 转为车体坐标点。"""
    scan = packet.get("scan", [])
    start = float(packet["angle_start"])
    increment = float(packet["increment"])
    range_min = float(packet.get("range_min", 0.05))
    range_max = float(packet.get("range_max", 30.0))
    offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
    if isinstance(offset, dict):
        lx, ly, lyaw = (float(offset[key]) for key in ("x", "y", "yaw"))
    else:
        lx, ly, lyaw = (float(value) for value in offset[:3])
    c, s = math.cos(lyaw), math.sin(lyaw)
    result = []
    for index, raw in enumerate(scan):
        try:
            radius = float(raw) / 1000.0
        except (TypeError, ValueError):
            continue
        if not math.isfinite(radius) or not (range_min <= radius <= range_max):
            continue
        angle = start + index * increment
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        result.append((x * c - y * s + lx, x * s + y * c + ly))
    return result


def estimate_front_wall(packet, *, direction=1, config=None):
    config = config or {}
    if str(config.get("front_wall_selector", "sector_line")).lower() == "patch_plane":
        return _estimate_patch_plane_wall(packet, direction=direction, config=config)
    if str(config.get("front_wall_selector", "sector_line")).lower() in (
        "center_ray", "center_point", "point",
    ):
        return _estimate_center_ray_wall(packet, direction=direction, config=config)
    # 默认不以墙线角度拒绝前墙。车体路线已经与车库平行，距离闭环
    # 才是建图段的停止条件；需要严格筛选时再显式打开该开关。
    enforce_angle = bool(config.get("enforce_wall_angle", False))
    return _fit_wall(
        laser_points_in_body(packet), direction=direction,
        min_points=int(config.get("wall_fit_min_points", 30)),
        threshold=float(config.get("wall_fit_threshold_m", 0.04)),
        # Keep the standalone helper's historical default; the dynamic batch
        # config explicitly sets the production motion window to +/-5 degrees.
        sector_half_angle_deg=float(config.get("sector_half_angle_deg", 25.0)),
        max_range_m=float(config.get("max_range_m", 30.0)),
        candidate_angle_limit_deg=float(
            config.get("front_wall_fit_angle_limit_deg", 25.0)
        ),
        max_angle_error_deg=(
            float(config.get("wall_angle_limit_deg", 12.0))
            if enforce_angle else None
        ),
    )


def _estimate_center_ray_wall(packet, *, direction=1, config=None):
    """Measure the wall with the ray closest to the vehicle's 0-degree axis.

    The dynamic mapping controller intentionally does not infer carriage
    geometry. Every valid ray inside the configured +/-5 degree window is
    projected onto the forward axis and averaged. The laser x extrinsic is
    used only to recover the ray depth; it is not added to the result.
    """
    config = config or {}
    if direction not in (1, -1):
        raise ValueError("方向必须是1或-1")
    packet_points = laser_points_in_body(packet)
    if isinstance(packet.get("laser_offset"), dict):
        laser_x = float(packet["laser_offset"].get("x", 0.0))
    else:
        offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
        laser_x = float(offset[0]) if offset else 0.0
    half_angle = math.radians(float(config.get("sector_half_angle_deg", 5.0)))
    max_range = float(config.get("max_range_m", 30.0))
    min_range = float(config.get("wall_range_min_m", 0.05))
    candidates = []
    for x, y in packet_points:
        radius = math.hypot(x - laser_x, y)
        angle = math.atan2(y, x - laser_x)
        # The packet points are already in body coordinates.  Subtracting the
        # laser x offset gives the ray depth measured from the laser itself.
        if min_range <= radius <= max_range and abs(angle) <= half_angle:
            candidates.append((abs(angle), radius, angle))
    if not candidates:
        raise WallDistanceError("0°前墙测距没有有效点")
    projected = [depth * math.cos(angle) for _, depth, angle in candidates]
    distance = sum(projected) / len(projected)
    ray_angle = sum(item[2] for item in candidates) / len(candidates)
    if not math.isfinite(distance) or distance <= 0.0:
        raise WallDistanceError("0°前墙法向距离无效")
    return WallEstimate(
        distance_m=float(distance),
        angle_error_rad=float(ray_angle),
        point_count=len(candidates),
        rms_error_m=0.0,
        normal_x=1.0,
        normal_y=0.0,
        selector="center_ray",
        inlier_count=len(candidates),
    )


def _estimate_patch_plane_wall(packet, *, direction=1, config=None):
    """Fit the small front-wall patch visible inside the +/-5 degree sector."""
    config = config or {}
    if direction not in (1, -1):
        raise ValueError("方向必须是1或-1")
    scan = packet.get("scan", [])
    angle_start = float(packet["angle_start"])
    increment = float(packet["increment"])
    range_min = float(packet.get("range_min", 0.05))
    range_max = min(float(packet.get("range_max", 30.0)),
                    float(config.get("max_range_m", 30.0)))
    half_angle = math.radians(float(config.get("sector_half_angle_deg", 5.0)))
    points = []
    depths = []
    angles = []
    for index, raw in enumerate(scan):
        try:
            depth = float(raw) / 1000.0
        except (TypeError, ValueError):
            continue
        angle = angle_start + index * increment
        if (not math.isfinite(depth) or not range_min <= depth <= range_max
                or abs(angle) > half_angle + 1e-9):
            continue
        points.append((depth * math.cos(angle), depth * math.sin(angle)))
        depths.append(depth)
        angles.append(angle)
    minimum = max(2, int(config.get("wall_patch_min_points", 10)))
    if len(points) < minimum:
        raise WallDistanceError(
            "前墙小面有效点不足: %d/%d" % (len(points), minimum)
        )

    def fit_tls(values):
        cx = sum(point[0] for point in values) / len(values)
        cy = sum(point[1] for point in values) / len(values)
        sxx = sum((point[0] - cx) ** 2 for point in values)
        syy = sum((point[1] - cy) ** 2 for point in values)
        sxy = sum((point[0] - cx) * (point[1] - cy) for point in values)
        line_angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        nx, ny = -math.sin(line_angle), math.cos(line_angle)
        if nx < 0.0:
            nx, ny = -nx, -ny
        distance = nx * cx + ny * cy
        residuals = [nx * x + ny * y - distance for x, y in values]
        rms = math.sqrt(sum(value * value for value in residuals) / len(values))
        return nx, ny, distance, residuals, rms

    threshold = float(config.get("wall_patch_fit_threshold_m", 0.05))
    # +/-5度内通常只有15到18条射线。先用点对生成候选直线并选择最大
    # 一致点簇，避免少量近处杂波把整体TLS拟合拉偏。
    max_hypothesis_points = max(
        2, int(config.get("wall_patch_max_hypothesis_points", 16))
    )
    stride = max(1, math.ceil(len(points) / max_hypothesis_points))
    hypothesis_points = points[::stride]
    if hypothesis_points[-1] is not points[-1]:
        hypothesis_points.append(points[-1])
    best = None
    for first in range(len(hypothesis_points)):
        x1, y1 = hypothesis_points[first]
        for second in range(first + 1, len(hypothesis_points)):
            x2, y2 = hypothesis_points[second]
            dx, dy = x2 - x1, y2 - y1
            length = math.hypot(dx, dy)
            if length < 1e-4:
                continue
            nx, ny = -dy / length, dx / length
            if nx < 0.0:
                nx, ny = -nx, -ny
            distance = nx * x1 + ny * y1
            if distance <= 0.0 or not math.isfinite(distance):
                continue
            inliers = [point for point in points
                       if abs(nx * point[0] + ny * point[1] - distance) <= threshold]
            if len(inliers) < minimum:
                continue
            fit = fit_tls(inliers)
            candidate = (len(inliers), -fit[4], -abs(fit[2] - distance), inliers)
            if best is None or candidate[:3] > best[:3]:
                best = candidate
    if best is None:
        raise WallDistanceError(
            "前墙小面没有满足一致性阈值的点簇: candidates=%d minimum=%d threshold=%.3f"
            % (len(points), minimum, threshold)
        )
    work = list(best[3])
    rejected = len(points) - len(work)
    for _ in range(max(0, int(config.get("wall_patch_outlier_passes", 1)))):
        nx, ny, distance, residuals, rms = fit_tls(work)
        kept = [point for point, residual in zip(work, residuals)
                if abs(residual) <= threshold]
        if len(kept) < minimum:
            break
        rejected += len(work) - len(kept)
        work = kept
    nx, ny, distance, residuals, rms = fit_tls(work)
    if rms > float(config.get("wall_patch_max_rms_m", 0.08)):
        raise WallDistanceError("前墙小面拟合残差超限: rms=%.3fm" % rms)
    if not math.isfinite(distance) or distance <= 0.0:
        raise WallDistanceError("前墙小面法向距离无效")
    laser_offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
    if isinstance(laser_offset, dict):
        laser_yaw = float(laser_offset.get("yaw", 0.0))
    else:
        laser_yaw = float(laser_offset[2]) if len(laser_offset) >= 3 else 0.0
    body_angle = math.atan2(
        math.sin(math.atan2(ny, nx) + laser_yaw),
        math.cos(math.atan2(ny, nx) + laser_yaw),
    )
    return WallEstimate(
        distance_m=float(distance), angle_error_rad=float(body_angle),
        point_count=len(work), rms_error_m=float(rms),
        normal_x=float(math.cos(body_angle)),
        normal_y=float(math.sin(body_angle)), selector="patch_plane",
        inlier_count=len(work), rejected_count=int(rejected),
        depth_span_m=float(max(depths) - min(depths)),
    )


def send_zero_velocity(config, *, repeats=3):
    """通过现有1202 cmd_vel接口发送零速，用于建图前/异常保护。"""
    drive_url = (config or {}).get("drive_url", "ws://192.168.31.7:1202")
    command_ws = websocket.create_connection(drive_url, timeout=3.0)
    try:
        for _ in range(int(repeats)):
            remoteControl(command_ws, 0.0, 0.0, 0.0)
            time.sleep(0.03)
    finally:
        command_ws.close()


def _error_codes(status):
    raw = status.get("errorcode") if isinstance(status, dict) else None
    if raw in (None, [], "", 0, False):
        raw = status.get("errcode") if isinstance(status, dict) else None
    values = raw if isinstance(raw, (list, tuple, set)) else [raw]
    result = set()
    for value in values:
        try:
            code = int(value)
            if code:
                result.add(code)
        except (TypeError, ValueError):
            continue
    return result


@dataclass
class SegmentResult:
    name: str
    direction: int
    target_distance_m: float
    start_distance_m: float
    final_distance_m: float
    odom_distance_m: float
    elapsed_s: float
    samples: int


class WallDistanceMappingController:
    """使用前墙距离和速度积分执行一个建图段。"""

    def __init__(self, status_ws, config, *, recorder=None, scan_url=None,
                 command_ws=None, scan_reader=None, sleep=time.sleep,
                 clock=time.monotonic):
        self.status_ws = status_ws
        self.config = dict(config or {})
        self.scan_url = scan_url
        self.recorder = recorder
        self.command_ws = command_ws
        self.scan_reader = scan_reader
        self.sleep = sleep
        self.clock = clock
        self.control = dict(self.config.get("wall_distance_control", {}) or {})
        self.scan_subscriber = None
        self.tracker = (
            FixedModelFrontWallTracker({**self.config, **self.control})
            if str(self.control.get("front_wall_selector", "sector_line")).lower()
            == "fixed_model" else None
        )
        self.last_estimate = None
        self._stale_timeout_allowed = None
        self._command_lock = threading.Lock()
        self._command_stop = None
        self._command_thread = None
        self._command_error = None
        self._desired_command = (0.0, 0.0)

    def _record(self, name, **payload):
        if self.recorder is not None and hasattr(self.recorder, "record_event"):
            self.recorder.record_event(name, phase="mapping_wall", **payload)

    def _read_wall_packet(self):
        if self.scan_reader is not None:
            return self.scan_reader()
        if self.scan_subscriber is None:
            scan_url = (
                self.config.get("ros_scan_websocket_url")
                or self.scan_url
                or getattr(self.status_ws, "url", None)
            )
            if not scan_url:
                raise WallDistanceError(
                    "无法确定ROS /scan WebSocket地址；请配置ros_scan_websocket_url"
                )
            self.scan_subscriber = RosScanSubscriber(
                scan_url,
                topic=self.config.get("wall_distance_scan_topic", "/scan"),
                scan_name=self.config.get("wall_distance_scan_name", "scan"),
                timeout=float(self.config.get("wall_distance_scan_timeout_s", 5.0)),
                latest_only=True,
            )
        return self.scan_subscriber.read_packet()

    def _status(self):
        status = get_agv_status(self.status_ws)
        errors = _error_codes(status)
        hard_errors = errors - {60001}
        if hard_errors:
            if hard_errors == {10060} and self._stale_timeout_allowed is not False:
                if self._stale_timeout_allowed is None:
                    try:
                        control_state = get_control_state(self.status_ws)
                        self._stale_timeout_allowed = control_state_is_idle(control_state)
                        if self._stale_timeout_allowed:
                            self._record(
                                "mapping_stale_route_timeout_allowed",
                                control_state=control_state,
                                reason="controlState无活动路线",
                            )
                    except Exception:
                        self._stale_timeout_allowed = False
                if self._stale_timeout_allowed:
                    hard_errors = set()
            if hard_errors:
                raise WallDistanceError(f"建图速度控制收到错误码: {sorted(hard_errors)}")
        if status.get("emgstop") or status.get("emgStop"):
            raise WallDistanceError("建图速度控制检测到急停")
        if status.get("issoftpause") or status.get("isSoftPause"):
            raise WallDistanceError("建图速度控制检测到软急停")
        if status.get("wheellock") or status.get("wheelLock"):
            raise WallDistanceError("建图速度控制检测到轮锁")
        return status

    def _send(self, speed, steering):
        command = (float(speed), float(steering))
        with self._command_lock:
            self._desired_command = command
            remoteControl(self.command_ws, command[0], command[1], 0.0)

    def _command_keepalive_loop(self, stop_event):
        period = max(0.03, float(self.control.get("command_period_s", 0.05)))
        while not stop_event.wait(period):
            with self._command_lock:
                speed, steering = self._desired_command
                try:
                    remoteControl(self.command_ws, speed, steering, 0.0)
                except BaseException as exc:  # surfaced by the control loop
                    self._command_error = exc
                    return

    def _start_command_keepalive(self):
        if not bool(self.control.get("command_keepalive", True)):
            return
        self._command_error = None
        self._command_stop = threading.Event()
        self._command_thread = threading.Thread(
            target=self._command_keepalive_loop,
            args=(self._command_stop,),
            name="mapping-1202-keepalive",
            daemon=True,
        )
        self._command_thread.start()

    def _stop_command_keepalive(self):
        stop_event = self._command_stop
        thread = self._command_thread
        self._command_stop = None
        self._command_thread = None
        if stop_event is not None:
            stop_event.set()
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def stop(self):
        if self.command_ws is not None:
            for _ in range(int(self.control.get("stop_repeats", 3))):
                self._send(0.0, 0.0)
                self.sleep(0.03)

    def _open(self):
        if self.command_ws is None:
            drive_url = self.config.get("drive_url", "ws://192.168.31.7:1202")
            self.command_ws = websocket.create_connection(drive_url, timeout=3.0)

    def _close(self):
        if self.scan_subscriber is not None:
            self.scan_subscriber.close()
            self.scan_subscriber = None
        if self.command_ws is not None:
            close = getattr(self.command_ws, "close", None)
            if close is not None:
                close()
            self.command_ws = None

    def run_segment(self, name, target_distance_m, *, direction):
        target = float(target_distance_m)
        if direction not in (1, -1):
            raise ValueError("建图段direction必须为1或-1")
        period = float(self.control.get("control_period_s", 0.10))
        timeout = float(self.control.get("segment_timeout_s", 180.0))
        tolerance = float(self.control.get("distance_tolerance_m", 0.05))
        stable_needed = max(1, int(self.control.get("stable_samples", 5)))
        invalid_scan_limit = max(
            1, int(self.control.get("wall_invalid_scan_limit", 5))
        )
        base_speed = float(self.control.get(
            "speed_forward_m_s" if direction == 1 else "speed_backward_m_s", 0.12,
        ))
        distance_kp = float(self.control.get("distance_kp", 0.8))
        odom_gain = float(self.control.get("odom_correction_gain", 0.25))
        max_speed = float(self.control.get("max_speed_m_s", 0.20))
        min_speed = float(self.control.get("min_speed_m_s", 0.03))
        log_period = float(self.control.get("progress_log_period_s", 1.0))
        start = None
        previous_time = self.clock()
        odom_progress = 0.0
        stable = 0
        samples = 0
        invalid_scans = 0
        started = self.clock()
        last_progress_log = started - log_period
        # Each leg starts from a fresh wall observation.  A stationary gap or
        # a scan refresh between legs must not be interpreted as a wall jump.
        self.last_estimate = None
        if self.tracker is not None:
            # A new segment starts with a fresh continuity baseline.  The
            # previous segment's last wall is still geometrically valid, but
            # its time gap must not be used as a motion prediction.
            self.tracker.previous_distance = None
            self.tracker.previous_normal = None
            self.tracker.previous_carriage_yaw = None
            self.tracker.previous_timestamp = None
        self._open()
        self._start_command_keepalive()
        try:
            status = self._status()
            if status.get("movement") not in (None, 0, False, "0"):
                raise WallDistanceError("建图段开始前车辆未停车")
            # buildAMap 刚切入建图模式时，第一帧 getLaser 可能仍是刷新前的
            # 半帧或异常拟合结果。车辆保持停车，允许短暂重读，不把首帧
            # 瞬态误判成前墙丢失。
            initial_attempt = 0
            while True:
                initial_attempt += 1
                packet = self._read_wall_packet()
                try:
                    # 车头朝向保持不变：倒车时仍从前向雷达扇区看同一面前墙。
                    estimate = (self.tracker.estimate(
                        packet, speed_m_s=0.0, timestamp=self.clock()
                    ) if self.tracker is not None else estimate_front_wall(
                        packet, direction=1, config=self.control,
                    ))
                    break
                except WallDistanceError as exc:
                    self.stop()
                    print(
                        "[墙距建图] %s 起始前墙拟合无效，停车重读 %d/%d：%s"
                        % (name, initial_attempt, invalid_scan_limit, exc),
                        flush=True,
                    )
                    if initial_attempt >= invalid_scan_limit:
                        raise
                    self.sleep(period)
            start = estimate.distance_m
            expected_progress = abs(target - start)
            if direction == 1 and target > start + tolerance:
                raise WallDistanceError(f"正向目标墙距未减小: start={start:.3f}, target={target:.3f}")
            if direction == -1 and target < start - tolerance:
                raise WallDistanceError(f"倒车目标墙距未增大: start={start:.3f}, target={target:.3f}")
            direction_name = "正向" if direction == 1 else "倒车"
            print(
                "[墙距建图] %s 开始：%s，当前墙距=%.3f m，目标=%.3f m"
                % (name, direction_name, start, target),
                flush=True,
            )
            if bool(self.control.get("command_keepalive", True)):
                print(
                    "[墙距建图] %s 已启动1202速度保持：%.0f Hz"
                    % (name, 1.0 / max(0.03, float(
                        self.control.get("command_period_s", 0.05)
                    ))),
                    flush=True,
                )
            if bool(self.control.get("straight_line_mode", False)):
                # 上一段可能留下舵轮角度；停车时先给一个明确的中位目标，
                # 等舵轮回正后再发送本段速度，避免段首出现小幅拐弯。
                settle_s = max(
                    0.0, float(self.control.get("straight_line_settle_s", 0.5))
                )
                self._send(0.0, 0.0)
                print(
                    "[墙距建图] %s 直线模式：wheelTheta=0，回正等待=%.2fs"
                    % (name, settle_s),
                    flush=True,
                )
                if settle_s > 0.0:
                    self.sleep(settle_s)
            self._record("mapping_segment_started", segment_name=name,
                         direction=direction, start_distance_m=start,
                         target_distance_m=target)
            while self.clock() - started < timeout:
                if self._command_error is not None:
                    raise WallDistanceError(
                        "1202速度保持线程失败: %s" % self._command_error
                    )
                status = self._status()
                now = self.clock()
                dt = max(0.0, min(0.5, now - previous_time))
                previous_time = now
                speed_feedback = (status.get("agvSpeed") or {}).get("x", 0.0)
                try:
                    speed_feedback = float(speed_feedback)
                except (TypeError, ValueError):
                    speed_feedback = 0.0
                odom_progress += speed_feedback * direction * dt
                packet = self._read_wall_packet()
                try:
                    estimate = (self.tracker.estimate(
                        # Controller agvSpeed.x is the longitudinal magnitude
                        # used by the existing odometry path; apply segment
                        # direction so reverse motion predicts an increasing
                        # front-wall distance.
                        packet, speed_m_s=speed_feedback * direction, timestamp=now
                    ) if self.tracker is not None else estimate_front_wall(
                        packet, direction=1, config=self.control,
                    ))
                except WallDistanceError as exc:
                    invalid_scans += 1
                    self.stop()
                    print(
                        "[墙距建图] %s 当前帧前墙拟合无效，已停车重试 %d/%d：%s"
                        % (name, invalid_scans, invalid_scan_limit, exc),
                        flush=True,
                    )
                    if invalid_scans >= invalid_scan_limit:
                        raise
                    self.sleep(period)
                    continue
                invalid_scans = 0
                if self.last_estimate is not None and self.tracker is None:
                    jump = abs(estimate.distance_m - self.last_estimate.distance_m)
                    if jump > float(self.control.get("wall_jump_limit_m", 0.30)):
                        raise WallDistanceError(
                            f"前墙距离突变: {jump:.3f}m"
                        )
                self.last_estimate = estimate
                samples += 1
                # A single scan may jump across the target.  The directional
                # bound prevents the vehicle from continuing to drive after
                # that crossing; the following samples are taken while stopped.
                target_reached = (
                    (direction == 1 and estimate.distance_m <= target + tolerance)
                    or (direction == -1 and estimate.distance_m >= target - tolerance)
                )
                wall_progress = (start - estimate.distance_m) * direction
                wall_remaining = max(0.0, expected_progress - wall_progress)
                odom_remaining = max(0.0, expected_progress - odom_progress)
                progress_request = (
                    (1.0 - odom_gain) * wall_remaining
                    + odom_gain * odom_remaining
                )
                if target_reached:
                    # Distance crossing is the segment completion condition.
                    # Heading correction remains active while travelling, but
                    # a valid wall angle must not block the next leg after the
                    # vehicle has already reached and stopped at the target.
                    stable += 1
                    self.stop()
                    print(
                        "[墙距建图] %s 已越过/到达目标：当前=%.3f m，目标=%.3f m，"
                        "角度=%.2f°，停车确认 %d/%d"
                        % (name, estimate.distance_m, target,
                           math.degrees(estimate.angle_error_rad), stable, stable_needed),
                        flush=True,
                    )
                    if stable >= stable_needed:
                        result = SegmentResult(
                            name=name, direction=direction,
                            target_distance_m=target,
                            start_distance_m=start,
                            final_distance_m=estimate.distance_m,
                            odom_distance_m=odom_progress,
                            elapsed_s=now - started, samples=samples,
                        )
                        completed_payload = asdict(result)
                        completed_payload["segment_name"] = completed_payload.pop("name")
                        self._record("mapping_segment_completed", **completed_payload,
                                     wall_estimate=estimate.as_dict())
                        print(
                            "[墙距建图] %s 完成：最终墙距=%.3f m，里程=%.3f m，"
                            "耗时=%.1f s"
                            % (name, result.final_distance_m, result.odom_distance_m,
                               result.elapsed_s),
                            flush=True,
                        )
                        return result
                    self.sleep(period)
                    continue
                stable = 0
                speed = min(
                    max_speed,
                    base_speed,
                    max(min_speed, distance_kp * progress_request),
                )
                if bool(self.control.get("straight_line_mode", False)):
                    # 现场已将车头与车库方向平行，建图段只发直行速度。
                    steering = 0.0
                else:
                    steering = max(
                        -float(self.control.get("max_steering_rad", 0.25)),
                        min(
                            float(self.control.get("max_steering_rad", 0.25)),
                            float(self.control.get("heading_kp", 0.8))
                            * estimate.angle_error_rad,
                        ),
                    )
                self._send(direction * speed, steering)
                if now - last_progress_log >= log_period:
                    last_progress_log = now
                    print(
                        "[墙距建图] %s 运行中：墙距=%.3f m，目标=%.3f m，"
                        "里程=%.3f m，速度=%.3f m/s"
                        % (name, estimate.distance_m, target, odom_progress,
                           direction * speed),
                        flush=True,
                    )
                self.sleep(period)
            raise TimeoutError(f"{name}墙距闭环超时，最后墙距={self.last_estimate}")
        except BaseException as exc:
            self.stop()
            print("[墙距建图] %s 失败：%s" % (name, exc), flush=True)
            self._record("mapping_segment_failed", segment_name=name, error=str(exc),
                         last_estimate=(self.last_estimate.as_dict()
                                        if self.last_estimate else None),
                         odom_distance_m=odom_progress)
            raise
        finally:
            self.stop()
            self._stop_command_keepalive()
            self._close()


def wall_test(status_ws, config, *, samples=10, websocket_url=None, sleep=time.sleep):
    """只读打印墙距诊断，不发送速度。"""
    root = dict(config or {})
    control = dict(root.get("wall_distance_control", {}) or {})
    scan_topic = root.get("wall_distance_scan_topic", "/scan")
    scan_name = root.get("wall_distance_scan_name", "scan")
    if str(control.get("front_wall_selector", "sector_line")).lower() == "fixed_model":
        tracker = FixedModelFrontWallTracker({**root, **control})
    else:
        tracker = None
    values = []
    output_dir = Path(root.get(
        "wall_test_output_dir",
        Path(__file__).resolve().parents[1] / "logs" / "wall_test",
    ))
    run_id = time.strftime("%Y%m%d_%H%M%S") + ("_%06d" % (time.time_ns() % 1_000_000))
    output_dir.mkdir(parents=True, exist_ok=True)
    frames = []
    scan_url = (
        root.get("ros_scan_websocket_url") or websocket_url
        or getattr(status_ws, "url", None)
    )
    if not scan_url:
        raise WallDistanceError(
            "无法确定ROS /scan WebSocket地址；请配置ros_scan_websocket_url"
        )
    subscriber = RosScanSubscriber(
        scan_url, topic=scan_topic, scan_name=scan_name,
        timeout=float(root.get("wall_distance_scan_timeout_s", 5.0)),
        latest_only=True,
    )
    for index in range(int(samples)):
        try:
            packet = subscriber.read_packet()
        except Exception as exc:
            failure = "读取ROS扫描失败: %s: %s" % (type(exc).__name__, exc)
            print(
                "[墙距测试] #%d source=%s[%s] 无效：%s" %
                (index + 1, scan_topic, scan_name, failure),
                flush=True,
            )
            frames.append({
                "sample_index": index + 1,
                "valid": False,
                "error": failure,
                "estimate": None,
                "packet": None,
                "png": None,
            })
            try:
                subscriber.close()
            except Exception:
                pass
            if index + 1 < int(samples):
                sleep(float(control.get("control_period_s", 0.10)))
                subscriber = RosScanSubscriber(
                    scan_url, topic=scan_topic, scan_name=scan_name,
                    timeout=float(root.get("wall_distance_scan_timeout_s", 5.0)),
                    latest_only=True,
                )
            continue
        estimate = None
        failure = None
        try:
            estimate = (tracker.estimate(packet, speed_m_s=0.0)
                        if tracker is not None else
                        estimate_front_wall(packet, direction=1, config=control))
        except WallDistanceError as exc:
            # wall-test is read-only: one bad frame is diagnostic information,
            # not a reason to abort the sampling run or send a stop command.
            print(
                "[墙距测试] #%d source=%s[%s] selector=%s 无效：%s" %
                (index + 1,
                 packet.get("source_topic", scan_topic),
                 packet.get("source_frame", "?"),
                 str(control.get("front_wall_selector", "sector_line")), exc),
                flush=True,
            )
            failure = str(exc)
        else:
            values.append(estimate.distance_m)
            print(
                "[墙距测试] #%d source=%s[%s] selector=%s distance=%.3f m angle=%.2f deg "
                "valid_points=%d rejected_points=%d depth_span=%.3f m rms=%.3f m" %
                (index + 1, packet.get("source_topic", scan_topic),
                 packet.get("source_frame", "?"), estimate.selector, estimate.distance_m,
                 math.degrees(estimate.angle_error_rad),
                 estimate.point_count, estimate.rejected_count,
                 estimate.depth_span_m, estimate.rms_error_m), flush=True,
            )
        image_path = output_dir / ("wall_test_%s_%03d_%s.png" % (
            run_id, index + 1, "ok" if estimate is not None else "invalid",
        ))
        try:
            from ..diagnostics.wall_patch_plot import plot_wall_patch
            plot_wall_patch(
                packet, image_path, config=control, estimate=estimate,
                error=failure, sample_index=index + 1,
            )
            print("[墙距测试] 扫描PNG：%s" % image_path, flush=True)
        except Exception as exc:
            print("[墙距测试] PNG生成失败：%s" % exc, flush=True)
        frames.append({
            "sample_index": index + 1,
            "valid": estimate is not None,
            "error": failure,
            "estimate": estimate.as_dict() if estimate is not None else None,
            "packet": packet,
            "png": str(image_path) if image_path.exists() else None,
        })
        if index + 1 < int(samples):
            sleep(float(control.get("control_period_s", 0.10)))
    subscriber.close()
    capture_path = output_dir / ("wall_test_%s.json" % run_id)
    capture_path.write_text(json.dumps({
        "run_id": run_id,
        "scan_topic": scan_topic,
        "scan_name": scan_name,
        "scan_frame": frames[0]["packet"].get("source_frame") if frames else None,
        "selector": control.get("front_wall_selector", "sector_line"),
        "sector_half_angle_deg": control.get("sector_half_angle_deg", 5.0),
        "frames": frames,
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    print("[墙距测试] 原始帧和拟合结果：%s" % capture_path, flush=True)
    if not values:
        raise WallDistanceError("wall-test连续采样没有得到通过几何校验的前墙")
    return values


__all__ = [
    "WallDistanceError", "WallEstimate", "SegmentResult",
    "FixedModelFrontWallTracker",
    "laser_points_in_body", "estimate_front_wall",
    "send_zero_velocity", "WallDistanceMappingController", "wall_test",
]
