"""FirstAutoTestV8 的程序入口。"""

import math
import json
import time
from datetime import datetime
from pathlib import Path
import sys
import argparse

import numpy as np
import websocket

from . import dynamic_roi_telemetry as roi_telemetry

from .config import (
    CONFIG, FORK_DOWN_HEIGHT, FORK_HEIGHT_TOLERANCE, FORK_UP_HEIGHT,
    FORK_HEIGHT, ROUTE_TIMEOUT, TABLE_TIMEOUT, ROUTE_STRAIGHT, ROUTE_LINE_CURVE,
)
from .recording import RunRecorder
from .persistence.scan_capture import ScanCapture
from .transport.scan_sampling import ScanSampler, six_scan_extrinsics
from .lidar import (
    CarriageCornerDetectionError, detect_carriage_corners, extract_radar_corner_points,
    point_from_line_distances, scan_to_xy,
)
from .table_api import (
    get_agv_status, parse_agv_pose_attitude,
    read_agv_pose_attitude_from_ws, read_car_pose_from_ws, read_fork_height,
    read_laser4_from_ws_filter, read_laser_from_ws, read_laser_from_ws_filter,
    read_laser_packet_from_ws,
    set_fork_height, transform_points, wait_for_fork,
)
from .workflow import (
    build_box_tasks,
    run_garage_return_workflow,
)
from .workflows.turnaround import (
    _format_pose_rad, prepare_placement_tasks, run as run_turnaround_workflow,
)
from . import runtime
from .core.carriage_axis import planning_yaw
from .core.models import CarriageScanResult
from .core.corner_intersection import fit_front_left_intersection
from .transport.map_client import MapClient
from .transport.map3d_client import make_map_client
from .workflows.dynamic_single_box import (
    DynamicSingleBoxWorkflow, DynamicMapBatchWorkflow, DynamicSingleBoxState,
    configured_route_points, execute_single_box,
)
from .workflows.mapping_wall import wall_test
from .workflows.mapping_wheel import WheelMappingController
from .core.carriage_model import (
    CarriageModelError, CarriageModelEstimate, fit_carriage_model,
    fit_left_wall_yaw,
    refine_carriage_estimate,
    quaternion_to_roll_pitch,
    evaluate_carriage_estimate,
    scan_points_to_map, scan_points_to_map_slope,
    voxel_downsample,
)
from .core import terminal


def handle_camera_pose_message(message):
    """接收c9发送的动态取货JSON，流程层负责按箱号校验。"""
    raw_text = str(message.data).strip()
    runtime.store_camera_pose_message(raw_text)


def handle_pickup_peer_state_message(message):
    """只读缓存师弟 /nav6/state JSON，用于启动预检和发 ok 前门控。"""
    runtime.store_pickup_peer_state(getattr(message, "data", ""))


def handle_navigation_status_message(message, message_info):
    """接收同门在 /agv/navigation_status 发布的握手文本。"""
    raw_text = str(message.data).strip()
    origin = runtime.navigation_status_message_origin(message_info)
    if origin == "local":
        runtime.consume_navigation_status_local_echo()
        return
    if (not runtime.navigation_status_experimental
            and str(CONFIG.get("workflow_mode", "six_box")) == "six_box"
            and str(CONFIG.get("point_4_confirmation_mode")) in
            ("handshake_turnaround", "manual_turnaround")):
        # Jazzy rclpy supplies a dict without publisher_gid on this board.
        # Accept unknown source only when the actual request/reply topics differ.
        info_is_dict = isinstance(message_info, dict)
        missing_gid = info_is_dict and not message_info.get("publisher_gid")
        publisher_topic = getattr(runtime.laser_publisher, "topic_name", None)
        subscriber_topic = getattr(runtime.navigation_status_subscription, "topic_name", None)
        separate_topics = (
            CONFIG.get("pickup_status_topic") != CONFIG.get("navigation_status_topic")
            and publisher_topic == CONFIG.get("pickup_status_topic")
            and subscriber_topic == CONFIG.get("navigation_status_topic")
        )
        verified = origin == "external" or (origin == "unknown" and missing_gid and separate_topics)
        timestamp = (message_info.get("received_timestamp", 0) if info_is_dict
                     else getattr(message_info, "received_timestamp", 0)) or 0
        accepted = runtime.store_navigation_handshake_ok(
            raw_text, verified_external=verified, received_timestamp=timestamp,
        )
        if raw_text == "ok":
            print("[\u53d6\u8d27\u63e1\u624b] \u6536\u5230\u56de\u590d ok: %s (origin=%s, separate_topics=%s)" %
                  ("\u5df2\u63a5\u53d7" if accepted else "\u5df2\u5ffd\u7565: \u7b49\u5f85\u72b6\u6001\u3001\u6765\u6e90\u6216\u65f6\u95f4\u6233\u4e0d\u7b26", origin, separate_topics),
                  flush=True)
        return
    if raw_text.startswith("{"):
        try:
            payload = json.loads(raw_text)
        except (TypeError, ValueError):
            payload = None
        if (
            isinstance(payload, dict)
            and payload.get("protocol") == "RACK_PICKUP_MOTION_ERROR_V1"
        ):
            result = runtime.store_pickup_error_message(raw_text)
            if result == "stored":
                if str(CONFIG.get("terminal_log_level", "core")).lower() == "debug":
                    print(
                        "收到第%s箱取货横向误差JSON：%s m。"
                        % (
                            payload.get("cycle", "?"),
                            payload.get("lateral_error_m", "?"),
                        ),
                        flush=True,
                    )
            elif result == "duplicate":
                if str(CONFIG.get("terminal_log_level", "core")).lower() == "debug":
                    print("忽略内容相同的取货误差重复消息。", flush=True)
            elif result == "conflict":
                print("同箱取货误差消息内容冲突，本箱将按0补偿。", flush=True)
            else:
                print("忽略非当前箱号或无效的取货误差消息。", flush=True)
            return
    runtime.store_navigation_status_message(
        raw_text, verified_external=(origin == "external")
    )


def handle_attitude_message(message):
    """Cache fused chassis roll/pitch from Imu or Odometry orientation."""
    covariance = getattr(message, "orientation_covariance", None)
    if covariance is not None and len(covariance) and float(covariance[0]) < 0.0:
        print("忽略未提供姿态估计的Imu消息", flush=True)
        return
    pose = getattr(message, "pose", None)
    pose = getattr(pose, "pose", None)
    orientation = getattr(pose, "orientation", None)
    if orientation is None:
        orientation = getattr(message, "orientation", None)
    if orientation is None:
        print("忽略不含orientation的底盘姿态消息", flush=True)
        return
    try:
        roll, pitch = quaternion_to_roll_pitch(
            orientation.x, orientation.y, orientation.z, orientation.w,
        )
    except (TypeError, ValueError) as exc:
        print(f"忽略无效底盘姿态消息：{exc}", flush=True)
        return
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None)
    source_stamp = None
    if stamp is not None:
        source_stamp = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    runtime.store_attitude(roll, pitch, source_stamp=source_stamp)


# 兼容旧测试或外部导入名称；正式订阅使用handle_camera_pose_message。
handle_command_message = handle_camera_pose_message

#*******run函数功能*******#
#初始化雷达数据，扫车厢10次，检测角点，提取角点，读当前位姿，
#转换地图坐标，计算车厢角度...，计算20点，取平均，计算车厢内部路线。

#****run内部的move_from_current_to_points****#
#从当前点(车库门口)移动到20点
#读当前坐标，构建第一段路线（取货），等待拍照消息回传，取货，第二次路线，
#从取货点到达18点。最后一段路线慢慢减速进去20点(pid)。

def ensure_fork_at_handoff_before_scan(ws):
    """正式六箱初始化11厘米；旧独立实验的3厘米扫描助手保持原样。"""
    from .control import fork_motion
    target = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    def emit(event, **data):
        if str(CONFIG.get("terminal_log_level", "core")).strip().lower() == "debug":
            print("[\u516d\u7bb1\u521d\u59cb\u5316] " + event + " " + json.dumps(data, ensure_ascii=False), flush=True)
        elif event == "fork_height_reached":
            terminal.detail("六箱初始化：货叉已到交接高度。", flush=True)
        elif event == "six_box_stop_confirmed" and data.get("clear_task_error"):
            print("\u516d\u7bb1\u521d\u59cb\u5316\uff1a\u505c\u8f66\u5df2\u786e\u8ba4\uff0c\u6e05\u4efb\u52a1\u672a\u786e\u8ba4\uff1a%s" % data["clear_task_error"], flush=True)
    try:
        fork_motion.confirm_parked(ws)
        current = fork_motion.read_height(ws)
        terminal.detail("六箱初始化：检查交接货叉高度。", flush=True)
        if abs(current - target) > FORK_HEIGHT_TOLERANCE:
            set_fork_height(ws, target)
        fork_motion.wait_height_parked(ws, target, emit)
    except BaseException:
        try:
            fork_motion.stop_failed_motion(ws, emit)
        except BaseException as stop_error:
            print(f"六箱初始化异常，停车确认失败：{stop_error}", flush=True)
        raise


def ensure_fork_lowered_before_scan(ws):
    """Check the configured fork height before scanning."""
    target = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    current_height = read_fork_height(ws)
    if abs(current_height - target) <= FORK_HEIGHT_TOLERANCE:
        print("货叉已处于扫描工作高度：%.3f m。" % current_height)
        return

    print(
        "扫描前检测到货叉高度为%.3f m，自动调整至%.3f m。"
        % (current_height, target)
    )
    set_fork_height(ws, target)
    wait_for_fork(ws, 10, target)
    print("货叉已调整至扫描工作高度。")


def _print_corner_detection_failure(sample_number, error):
    """打印门口扫描中可直接用于现场调参的角点失败诊断。"""
    diagnostics = error.diagnostics
    terminal.scan_detail(
        f"扫描第{sample_number}次角点检测失败：{error.stage}；{error}",
        flush=True,
    )
    terminal.scan_detail(
        "角点诊断："
        f"有效点={diagnostics['valid_point_count']}，"
        f"RANSAC阈值={diagnostics['ransac_threshold_m']:.3f}m，"
        f"最少内点={diagnostics['ransac_min_inliers']}，"
        f"直线角度阈值={diagnostics['line_angle_threshold_deg']:.1f}°，"
        f"后角跳变阈值={diagnostics['corner_threshold_m']:.3f}m",
        flush=True,
    )
    for name, region in diagnostics["regions"].items():
        terminal.scan_detail(
            f"  {name}: {region['angle_min_deg']:.0f}°~"
            f"{region['angle_max_deg']:.0f}°，有效点={region['point_count']}",
            flush=True,
        )


def _required_model_config():
    model = dict(CONFIG.get("carriage_model", {}) or {})
    missing = [
        name for name in ("length_m", "width_m")
        if model.get(name) in (None, "")
    ]
    if missing:
        raise ValueError(
            "fixed_model启用前必须填写车厢内壁尺寸：" + "、".join(missing)
        )
    for name in ("length_m", "width_m"):
        try:
            value = float(model[name])
        except (TypeError, ValueError) as exc:
            raise ValueError(f"carriage_model.{name}必须是有效数值") from exc
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f"carriage_model.{name}必须是大于0的有限数")
        model[name] = value
    return model


def _validate_scan_counts():
    try:
        total = int(CONFIG.get("scan_total_samples", 5))
        discarded = int(CONFIG.get("scan_discard_samples", 0))
    except (TypeError, ValueError) as exc:
        raise ValueError("scan_total_samples和scan_discard_samples必须是整数") from exc
    if total <= 0:
        raise ValueError("scan_total_samples必须大于0")
    if discarded < 0 or discarded >= total:
        raise ValueError("scan_discard_samples必须>=0且小于scan_total_samples")
    return total, discarded


def _validate_controller_attitude(sample, model):
    """Validate one synchronous getAgvStatus roll/pitch sample."""
    try:
        roll = float(sample["roll"])
        pitch = float(sample["pitch"])
        limit_deg = float(model.get("max_abs_tilt_deg", 7.0))
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("底盘倾角或最大倾角配置无效") from exc
    if not all(math.isfinite(value) for value in (roll, pitch, limit_deg)):
        raise ValueError("底盘倾角或最大倾角配置包含非有限值")
    if limit_deg <= 0.0:
        raise ValueError("max_abs_tilt_deg必须大于0")
    limit = math.radians(limit_deg)
    if abs(roll) > limit or abs(pitch) > limit:
        raise RuntimeError(
            "底盘倾角超出允许范围："
            f"roll={math.degrees(roll):.2f}°，"
            f"pitch={math.degrees(pitch):.2f}°，"
            f"限制=±{math.degrees(limit):.2f}°"
        )
    return {"roll": roll, "pitch": pitch}


def _read_raw_controller_attitude(posture):
    """Return finite controller roll/pitch without applying a persistent bias."""
    if not isinstance(posture, dict):
        raise ValueError("控制器posture必须是对象")
    try:
        roll, pitch = float(posture["roll"]), float(posture["pitch"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("控制器posture缺少有效roll/pitch") from exc
    if not all(math.isfinite(value) for value in (roll, pitch)):
        raise ValueError("控制器posture包含非有限roll/pitch")
    return roll, pitch


def _preflight_controller_attitude(ws, model):
    """Check controller posture before requesting any carriage laser scans."""
    attempts = []
    for attempt_number in range(1, 4):
        started = time.monotonic()
        entry = {
            "attempt": attempt_number,
            "request_time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "response_time": None,
            "data_keys": [],
            "pos_present": False,
            "posture_present": False,
            "posture_type": "unavailable",
            "controller_version": None,
        }
        try:
            status = get_agv_status(ws)
            entry["response_time"] = datetime.now().astimezone().isoformat(timespec="milliseconds")
            entry.update({
                "data_keys": sorted(str(key) for key in status) if isinstance(status, dict) else [],
                "pos_present": isinstance(status.get("pos"), dict) if isinstance(status, dict) else False,
                "posture_present": "posture" in status if isinstance(status, dict) else False,
                "posture_type": type(status.get("posture")).__name__ if isinstance(status, dict) else "unavailable",
                "controller_version": status.get("version") if isinstance(status, dict) else None,
            })
            sample = parse_agv_pose_attitude(status)
            _validate_controller_attitude(sample["attitude"], model)
            entry["result"] = "ok"
        except Exception as exc:
            entry["result"] = "failed"
            entry["reason"] = str(exc)
        entry["duration_ms"] = round((time.monotonic() - started) * 1000.0, 1)
        attempts.append(entry)
        print(f"车厢姿态预检 {attempt_number}/3：{entry}", flush=True)
        if entry["result"] == "ok":
            return attempts
        if attempt_number < 3:
            time.sleep(0.2)
    runtime.carriage_model_diagnostics = {
        "mode": "fixed_model",
        "corner_quality": "BAD",
        "failure_stage": "attitude_preflight",
        "attitude_preflight_attempts": attempts,
    }
    raise RuntimeError("控制器姿态预检失败：连续3次未取得有效的当前roll/pitch，停止车厢扫描")


def _read_flat_attitude(ws, model):
    """Read current posture without making it a prerequisite for level scans."""
    status = get_agv_status(ws)
    if not isinstance(status, dict):
        raise ValueError("getAgvStatus的data不是对象")
    posture = status.get("posture")
    if posture is None:
        print(
            "警告：控制器未返回 posture，fixed_model 按平地模式使用 "
            "roll=0°、pitch=0°；此结果不得当作坡度补偿",
            flush=True,
        )
        return {"roll": 0.0, "pitch": 0.0}, "flat_default_zero", False
    if not isinstance(posture, dict):
        raise ValueError("getAgvStatus.data.posture类型无效")
    return _validate_controller_attitude(posture, model), "controller_posture", True


def _calibrate_slope_zero(ws, model, slope_config):
    """Establish a per-run posture zero while the vehicle is on known level ground."""
    samples = int(slope_config.get("calibration_samples", 30))
    if samples < 2:
        raise ValueError("slope_compensation.calibration_samples必须至少为2")
    poses, attitudes = [], []
    for _ in range(samples):
        vehicle = read_agv_pose_attitude_from_ws(ws)
        pose, attitude = vehicle["pose"], vehicle["attitude"]
        poses.append((pose["x"], pose["y"]))
        attitudes.append((attitude["roll"], attitude["pitch"]))
    poses = np.asarray(poses, dtype=float)
    attitudes = np.asarray(attitudes, dtype=float)
    position_span = float(np.max(np.linalg.norm(poses - poses[0], axis=1)))
    attitude_span = np.ptp(attitudes, axis=0)
    max_position = float(slope_config.get("calibration_max_position_span_m", 0.02))
    max_attitude = float(slope_config.get("calibration_max_attitude_span_deg", 0.2))
    if position_span > max_position or np.max(attitude_span) > math.radians(max_attitude):
        raise RuntimeError("坡度零点标定期间车辆移动或姿态不稳定，拒绝扫描")
    zero = {"roll": float(np.median(attitudes[:, 0])),
            "pitch": float(np.median(attitudes[:, 1]))}
    print(
        "坡度模式本次平地零点：roll=%.3f°，pitch=%.3f°；高度候选=%.3fm；验收=%s"
        % (math.degrees(zero["roll"]), math.degrees(zero["pitch"]),
           float(slope_config["two_d_laser_effective_height_m"]),
           bool(slope_config.get("slope_compensation_verified", False))),
        flush=True,
    )
    return zero


def _normalize_yaw(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _expected_carriage_axis_yaw(model, pose, extrinsic):
    """Return the long-axis prior in map coordinates, modulo 180 degrees."""
    offset = math.radians(float(model.get("expected_axis_yaw_offset_deg", 0.0)))
    return _normalize_yaw(float(pose["yaw"]) + float(extrinsic["yaw"]) + offset)


def _fit_fixed_model_estimate(points, *, sensor_origin, model, expected_yaw=None,
                              min_total_inliers=None, strict=True):
    """Fit one frame with role-constrained U geometry."""
    threshold = float(model.get("ransac_threshold_m", 0.04))
    min_total = int(model.get("min_total_inliers", 24))
    if min_total_inliers is not None:
        min_total = int(min_total_inliers)
    return fit_carriage_model(
        points,
        length_m=float(model["length_m"]), width_m=float(model["width_m"]),
        sensor_origin=np.asarray(sensor_origin, dtype=float),
        ransac_threshold_m=threshold,
        ransac_iterations=int(model.get("ransac_iterations", 1200)),
        min_line_inliers=int(model.get("min_line_inliers", 8)),
        min_front_coverage_m=float(model.get(
            "frame_min_front_coverage_m" if not strict else "min_front_coverage_m",
            0.8,
        )),
        min_side_coverage_m=float(model.get(
            "frame_min_side_coverage_m" if not strict else "min_side_coverage_m",
            1.0,
        )),
        orthogonal_tolerance_deg=float(model.get("orthogonal_tolerance_deg", 8.0)),
        max_rms_error_m=float(model.get("max_rms_error_m", 0.05)),
        min_total_inliers=min_total,
        random_seed=int(model.get("random_seed", 0)),
        expected_yaw=expected_yaw,
        expected_yaw_tolerance_deg=float(model.get(
            "expected_axis_tolerance_deg", 20.0,
        )),
        require_both_sides=bool(model.get("require_both_sides", True)) if strict else False,
        width_tolerance_m=float(model.get("side_width_tolerance_m", 0.25)),
        dimension_tolerance_m=float(model.get("dimension_fit_tolerance_m", 0.12)),
        max_candidates=int(model.get("max_line_candidates", 64)),
        parallel_tolerance_deg=float(model.get("parallel_tolerance_deg", 12.0)),
    )


def _aggregate_frame_estimates(estimates, model):
    """Reject frame outliers and return a robust median carriage estimate."""
    if not estimates:
        raise CarriageModelError("没有任何帧通过车厢三墙拟合", {})
    minimum = int(model.get("min_consistent_frames", 3))
    max_yaw_span = math.radians(float(model.get("max_frame_yaw_span_deg", 4.0)))
    max_corner_spread = float(model.get("max_frame_corner_spread_m", 0.20))
    best_cluster = []
    for center in estimates:
        neighbors = []
        for candidate in estimates:
            yaw_delta = abs(_normalize_yaw(candidate.yaw - center.yaw))
            corner_delta = float(np.linalg.norm(
                np.asarray(candidate.front_left, dtype=float)
                - np.asarray(center.front_left, dtype=float),
            ))
            if yaw_delta <= max_yaw_span and corner_delta <= max_corner_spread:
                neighbors.append(candidate)
        if len(neighbors) > len(best_cluster):
            best_cluster = neighbors
    consistent = best_cluster
    if len(consistent) < minimum:
        raise CarriageModelError(
            "多帧车厢拟合结果不一致",
            {
                "frame_estimate_count": len(estimates),
                "consistent_frame_count": len(consistent),
                "required_consistent_frames": minimum,
                "max_frame_yaw_span_deg": math.degrees(max_yaw_span),
                "max_frame_corner_spread_m": max_corner_spread,
            },
        )
    corners = np.median(
        np.asarray([item.front_left for item in consistent], dtype=float), axis=0,
    )
    yaw = math.atan2(
        sum(math.sin(item.yaw) for item in consistent),
        sum(math.cos(item.yaw) for item in consistent),
    )
    median_value = lambda name: float(np.median([getattr(item, name) for item in consistent]))
    return CarriageModelEstimate(
        front_left=(float(corners[0]), float(corners[1])), yaw=float(yaw),
        rms_error_m=median_value("rms_error_m"),
        inlier_count=int(round(median_value("inlier_count"))),
        front_coverage_m=median_value("front_coverage_m"),
        left_coverage_m=median_value("left_coverage_m"),
        right_coverage_m=median_value("right_coverage_m"),
        point_count=int(round(median_value("point_count"))),
        observed_side_distance_m=median_value("observed_side_distance_m")
        if all(getattr(item, "observed_side_distance_m", None) is not None
               for item in consistent) else None,
        observed_length_m=median_value("observed_length_m")
        if all(getattr(item, "observed_length_m", None) is not None
               for item in consistent) else None,
    ), consistent


def _select_carriage_corner(points, estimate, model, yaw, diagnostics):
    """Keep the model intact by default; optionally select the measured intersection."""
    source = CONFIG.get('carriage_corner_source', 'three_wall')
    if source == 'three_wall':
        return estimate, yaw, diagnostics
    if source != 'two_wall' or CONFIG.get('carriage_yaw_source', 'left_wall') != 'left_wall':
        raise ValueError('two_wall corner requires carriage_yaw_source=left_wall')
    from dataclasses import replace
    started = time.perf_counter()
    try:
        corner, selected_yaw, reference, detail = fit_front_left_intersection(points, estimate, model)
    except Exception as exc:
        # Only recover this optional step; the already validated model, yaw and
        # wall reference are retained together. Interrupts are never swallowed.
        reference = diagnostics.get('wall_reference')
        if not isinstance(reference, dict) or not all(reference.get(k) is not None for k in ('front', 'side')):
            raise
        detail = dict(source='three_wall', requested_source='two_wall', fallback=True,
            fallback_reason_type=type(exc).__name__, fallback_reason=str(exc),
            raw_model_corner=list(map(float, estimate.front_left)),
            elapsed_ms=(time.perf_counter()-started)*1000)
        diagnostics = dict(diagnostics, corner_fit=detail)
        terminal.scan_detail('两墙角点计算失败，使用本次三墙结果继续：%s: %s' % (type(exc).__name__, exc), flush=True)
        return estimate, yaw, diagnostics
    diagnostics = dict(diagnostics, wall_reference=reference, corner_fit=detail,
        left_wall_yaw_rad=selected_yaw, selected_yaw_rad=selected_yaw,
        yaw_difference_deg=math.degrees(_normalize_yaw(selected_yaw-estimate.yaw)))
    terminal.detail('Corner source=two_wall; independent front/left TLS; %.3f ms' % detail['elapsed_ms'], flush=True)
    return replace(estimate, front_left=corner), selected_yaw, diagnostics


def _select_carriage_yaw(frame_pairs, estimate, model):
    """Select route yaw without modifying the validated three-wall model."""
    source = CONFIG.get("carriage_yaw_source", "left_wall")
    if source not in ("left_wall", "model"):
        raise ValueError("carriage_yaw_source必须是left_wall或model")
    walls = []
    failures = []
    for frame, frame_estimate in frame_pairs:
        try:
            walls.append(fit_left_wall_yaw(
                frame, frame_estimate,
                length_m=float(model["length_m"]), width_m=float(model["width_m"]),
                threshold_m=float(model.get("ransac_threshold_m", 0.04)),
                min_inliers=int(model.get("min_line_inliers", 8)),
                min_coverage_m=float(model.get("min_side_coverage_m", 1.0)),
                max_rms_error_m=float(model.get("max_rms_error_m", 0.05)),
                direction_tolerance_deg=float(model.get("parallel_tolerance_deg", 12.0)),
            ))
        except CarriageModelError as exc:
            if source == "left_wall":
                raise
            failures.append({"reason": str(exc), **exc.diagnostics})
    left_yaw = None
    if walls:
        left_yaw = math.atan2(
            sum(math.sin(wall.yaw) for wall in walls),
            sum(math.cos(wall.yaw) for wall in walls),
        )
        span = max(abs(_normalize_yaw(wall.yaw - left_yaw)) for wall in walls)
        if source == "left_wall" and span > math.radians(float(model.get("max_frame_yaw_span_deg", 4.0))):
            raise CarriageModelError("多帧左墙方向不一致，请重新扫描", {
                "left_wall_yaw_span_deg": math.degrees(span),
            })
    if source == "left_wall" and left_yaw is None:
        raise CarriageModelError("没有有效左墙方向，请重新扫描")
    selected = left_yaw if source == "left_wall" else estimate.yaw
    # Reuse existing TLS output; no new point selection or fitting here.
    reference = None
    if walls and all(wall.normal is not None and wall.offset is not None for wall in walls):
        n = np.array((-math.sin(left_yaw), math.cos(left_yaw)))
        corner = np.asarray(estimate.front_left, dtype=float)
        shifts, records = [], []
        for wall in walls:
            normal, offset = np.asarray(wall.normal, dtype=float), float(wall.offset)
            if float(normal @ n) < 0:
                normal, offset = -normal, -offset
            denominator = float(normal @ n)
            if denominator <= 1e-6:
                raise CarriageModelError("已有侧墙法向异常", {})
            shifts.append(-float(normal @ corner + offset)/denominator)
            records.append([float(normal[0]), float(normal[1]), offset])
        side_origin = corner + float(np.median(shifts))*n
        front_n = np.array((math.cos(estimate.yaw), math.sin(estimate.yaw)))
        reference = {
            "front": [float(front_n[0]), float(front_n[1]), -float(front_n @ corner)],
            "side": [float(n[0]), float(n[1]), -float(n @ side_origin)],
            "side_frame_lines": records,
            "front_source": "accepted_three_wall_model",
            "side_source": "existing_left_wall_tls",
            "raw_model_corner": [float(v) for v in corner],
            "orthogonal_tolerance_deg": float(model.get("orthogonal_tolerance_deg", 8.)),
        }
    return selected, {
        "source": source, "model_yaw_rad": estimate.yaw,
        "left_wall_yaw_rad": left_yaw, "selected_yaw_rad": selected,
        "yaw_difference_deg": (
            math.degrees(_normalize_yaw(left_yaw - estimate.yaw))
            if left_yaw is not None else None
        ),
        "left_wall_frames": [
            {"yaw_rad": wall.yaw, "rms_error_m": wall.rms_error_m,
             "inlier_count": wall.inlier_count, "coverage_m": wall.coverage_m}
            for wall in walls
        ],
        "left_wall_failures": failures,
        "wall_reference": reference,
    }


def _fit_fused_frame_estimate(frames, sensor_origins, expected_yaws, model,
                              frame_min_total, *, fused_points=None):
    """Fit the fused cloud, locally refine unique frames, and validate each U."""
    if not frames:
        return None
    fused = fused_points
    if fused is None:
        fused = voxel_downsample(
            np.vstack(frames), float(model.get("voxel_size_m", 0.025)),
        )
    finite_yaws = [float(value) for value in expected_yaws if value is not None]
    expected_yaw = None
    if finite_yaws:
        # Vehicle yaw also orients the long axis toward the opening; retain
        # its 360-degree orientation when combining the per-frame priors.
        expected_yaw = math.atan2(
            sum(math.sin(value) for value in finite_yaws),
            sum(math.cos(value) for value in finite_yaws),
        )
    estimate = _fit_fixed_model_estimate(
        fused,
        sensor_origin=np.mean(np.asarray(sensor_origins, dtype=float), axis=0),
        model=model,
        expected_yaw=expected_yaw,
        min_total_inliers=frame_min_total,
        strict=True,
    )
    threshold = float(model.get("ransac_threshold_m", 0.04))
    max_rms = float(model.get("max_rms_error_m", 0.05))
    min_front = float(model.get(
        "frame_min_front_coverage_m", model.get("min_front_coverage_m", 0.8),
    ))
    min_side = float(model.get(
        "frame_min_side_coverage_m", model.get("min_side_coverage_m", 1.0),
    ))
    frame_quality = []
    accepted_indices = []
    frame_estimates = []
    unique_estimates = {}
    unique_frames = []
    frame_to_unique = []
    signatures = {}
    for frame in frames:
        signature = (frame.shape, frame.tobytes())
        unique_index = signatures.get(signature)
        if unique_index is None:
            unique_index = len(unique_frames)
            signatures[signature] = unique_index
            unique_frames.append(frame)
        frame_to_unique.append(unique_index)
    for unique_index, frame in enumerate(unique_frames):
        try:
            unique_estimates[unique_index] = refine_carriage_estimate(
                frame, estimate, length_m=float(model["length_m"]),
                width_m=float(model["width_m"]),
                ransac_threshold_m=threshold,
                dimension_tolerance_m=float(model.get(
                    "dimension_fit_tolerance_m", 0.12,
                )),
            )
        except (CarriageModelError, ValueError):
            unique_estimates[unique_index] = None
    for index, frame in enumerate(frames):
        frame_estimate = unique_estimates.get(frame_to_unique[index])
        if frame_estimate is None:
            frame_quality.append({
                "frame_index": index, "inlier_count": 0,
                "rms_error_m": None, "front_coverage_m": 0.0,
                "left_coverage_m": 0.0, "right_coverage_m": 0.0,
                "accepted": False,
            })
            continue
        front = frame_estimate.front_coverage_m
        left = frame_estimate.left_coverage_m
        right = frame_estimate.right_coverage_m
        accepted = (
            frame_estimate.inlier_count >= int(frame_min_total)
            and frame_estimate.rms_error_m <= max_rms
            and front >= min_front
            and left >= min_side
            and right >= min_side
        )
        frame_quality.append({
            "frame_index": index,
            "inlier_count": int(frame_estimate.inlier_count),
            "rms_error_m": (
                float(frame_estimate.rms_error_m)
                if math.isfinite(frame_estimate.rms_error_m) else None
            ),
            "front_coverage_m": float(front),
            "left_coverage_m": float(left),
            "right_coverage_m": float(right),
            "front_left": tuple(float(value) for value in frame_estimate.front_left),
            "yaw": float(frame_estimate.yaw),
            "accepted": bool(accepted),
        })
        if accepted:
            accepted_indices.append(index)
            frame_estimates.append(frame_estimate)
    required = int(model.get("min_consistent_frames", 3))
    if len(accepted_indices) < required:
        return None, [], fused, frame_quality, []
    return (estimate, accepted_indices, fused, frame_quality, frame_estimates)


def _save_fixed_model_plots(points, roi_points, estimate, model, *, prefix,
                            rejected=None):
    """Save before/after fixed_model plots when explicitly enabled."""
    if not bool(model.get("diagnostic_plots_enabled", False)):
        return []

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        output_dir = Path(model.get("diagnostic_plots_dir", "diagnostics/output"))
        output_dir.mkdir(parents=True, exist_ok=True)
        points = np.asarray(points, dtype=float)
        roi_points = np.asarray(roi_points, dtype=float)
        paths = []
        fig, ax = plt.subplots(figsize=(10, 8))
        if len(points):
            ax.scatter(points[:, 0], points[:, 1], s=3, c="#9aa0a6", label="raw")
        if len(roi_points):
            ax.scatter(roi_points[:, 0], roi_points[:, 1], s=5, c="#1f77b4", label="ROI")
        ax.scatter([0], [0], c="black", marker="+", label="laser")
        if isinstance(rejected, dict):
            try:
                rejected_front_left = np.asarray(rejected["front_left"], dtype=float)
                rejected_yaw = math.radians(float(rejected["yaw_deg"]))
                rejected_long = np.array((math.cos(rejected_yaw), math.sin(rejected_yaw)))
                rejected_left = np.array((-rejected_long[1], rejected_long[0]))
                rejected_front_right = rejected_front_left + float(model["width_m"]) * rejected_left
                rejected_rear_left = rejected_front_left + float(model["length_m"]) * rejected_long
                rejected_rear_right = rejected_front_right + float(model["length_m"]) * rejected_long
                for start, end, label in (
                    (rejected_front_right, rejected_front_left, "rejected front"),
                    (rejected_front_left, rejected_rear_left, "rejected left side"),
                    (rejected_front_right, rejected_rear_right, "rejected right side"),
                ):
                    color = "#2ca02c" if "front" in label else (
                        "#ff7f0e" if "left" in label else "#d62728"
                    )
                    ax.plot([start[0], end[0]], [start[1], end[1]], "--",
                            c=color, lw=2.0, label=label)
                rejected_corners = np.vstack((
                    rejected_front_right, rejected_front_left,
                    rejected_rear_left, rejected_rear_right,
                ))
                ax.scatter(rejected_corners[:, 0], rejected_corners[:, 1],
                           c="black", marker="x", s=35, label="rejected corners")
            except (KeyError, TypeError, ValueError):
                pass
        ax.set_title("fixed_model before fit (map coordinates): raw points and ROI")
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.axis("equal"); ax.grid(alpha=.25); ax.legend()
        before = output_dir / f"{prefix}_before.png"; fig.savefig(before, dpi=160); plt.close(fig); paths.append(str(before))
        if estimate is not None:
            fig, ax = plt.subplots(figsize=(10, 8))
            ax.scatter(roi_points[:, 0], roi_points[:, 1], s=5, c="#9aa0a6", label="ROI points")
            try:
                from .core.carriage_model import _line_candidates
                candidate_lines = _line_candidates(
                    roi_points,
                    threshold=float(model.get("ransac_threshold_m", 0.025)),
                    iterations=int(model.get("ransac_iterations", 1200)),
                    min_inliers=int(model.get("min_line_inliers", 20)),
                    min_coverage=min(
                        float(model.get("min_front_coverage_m", 1.6)),
                        float(model.get("min_side_coverage_m", 2.5)),
                    ),
                    max_candidates=int(model.get("max_line_candidates", 64)),
                    random_seed=int(model.get("random_seed", 0)),
                )
                drawn_candidate_count = 0
                for line in candidate_lines:
                    axis_yaw = math.radians(float(model.get("expected_axis_yaw_offset_deg", 0.0)))
                    axis = np.array((math.cos(axis_yaw), math.sin(axis_yaw)))
                    normal_axis = np.array((-axis[1], axis[0]))
                    direction = np.asarray(line.direction, dtype=float)
                    direction_error = min(
                        math.degrees(math.acos(float(np.clip(abs(np.dot(direction, axis)), 0.0, 1.0)))),
                        math.degrees(math.acos(float(np.clip(abs(np.dot(direction, normal_axis)), 0.0, 1.0)))),
                    )
                    if direction_error > float(model.get("expected_axis_tolerance_deg", 20.0)):
                        continue
                    direction = np.asarray(line.direction, dtype=float)
                    normal = np.asarray(line.normal, dtype=float)
                    center = -float(line.d) * normal
                    mask = np.abs(roi_points @ normal + float(line.d)) <= float(
                        model.get("ransac_threshold_m", 0.025)
                    )
                    selected = roi_points[mask] if np.any(mask) else roi_points
                    along = selected @ direction
                    start = center + float(np.percentile(along, 1.0) - 0.15) * direction
                    end = center + float(np.percentile(along, 99.0) + 0.15) * direction
                    ax.plot(
                        [start[0], end[0]], [start[1], end[1]],
                        c="#9467bd", lw=0.7, alpha=0.25,
                        label="role-compatible candidate lines" if drawn_candidate_count == 0 else None,
                    )
                    drawn_candidate_count += 1
            except Exception:
                # Plotting diagnostics must never block a valid model result.
                pass
            front_left = np.asarray(estimate.front_left, dtype=float)
            e = np.array((math.cos(estimate.yaw), math.sin(estimate.yaw)))
            left_axis = np.array((-e[1], e[0]))
            fit_width = getattr(estimate, "observed_side_distance_m", None) or float(model["width_m"])
            fit_length = getattr(estimate, "observed_length_m", None) or float(model["length_m"])
            front_right = front_left + fit_width * left_axis
            rear_left = front_left + fit_length * e
            rear_right = front_right + fit_length * e
            for a, b, color, label in (
                (front_right, front_left, "#2ca02c", f"front {fit_width:.2f}m"),
                (front_left, rear_left, "#ff7f0e", f"left {fit_length:.2f}m"),
                (front_right, rear_right, "#d62728", f"right {fit_length:.2f}m"),
            ):
                ax.plot([a[0], b[0]], [a[1], b[1]], c=color, lw=2.5, label=label)
            corners = np.vstack((front_left, front_right, rear_right, rear_left)); ax.scatter(corners[:, 0], corners[:, 1], c="black", s=35, label="corners")
            ax.set_title("fixed_model after fit (map coordinates): selected U structure")
            ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.axis("equal"); ax.grid(alpha=.25); ax.legend()
            after = output_dir / f"{prefix}_after.png"; fig.savefig(after, dpi=160); plt.close(fig); paths.append(str(after))
        terminal.scan_detail("fixed_model诊断图片：" + "，".join(paths), flush=True)
        return paths
    except Exception as exc:
        terminal.scan_detail(f"fixed_model诊断图片生成失败（不影响角点提取）：{exc}", flush=True)
        return []


def _print_fixed_model_fit(estimate, model, plot_paths=()):
    """Print the fitted U geometry in the same coordinate frame as the scan."""
    e_long = np.array((math.cos(estimate.yaw), math.sin(estimate.yaw)))
    e_left = np.array((-e_long[1], e_long[0]))
    front_left = np.asarray(estimate.front_left, dtype=float)
    fit_width = getattr(estimate, "observed_side_distance_m", None) or float(model["width_m"])
    fit_length = getattr(estimate, "observed_length_m", None) or float(model["length_m"])
    front_right = front_left + fit_width * e_left
    rear_left = front_left + fit_length * e_long
    rear_right = front_right + fit_length * e_long
    terminal.scan_detail(
        "车厢拟合成功：\n"
        f"  正面左角=({front_left[0]:.3f},{front_left[1]:.3f})\n"
        f"  正面右角=({front_right[0]:.3f},{front_right[1]:.3f})\n"
        f"  后面左角=({rear_left[0]:.3f},{rear_left[1]:.3f})\n"
        f"  后面右角=({rear_right[0]:.3f},{rear_right[1]:.3f})\n"
        f"  yaw={math.degrees(estimate.yaw):.3f}°\n"
        f"  正面覆盖={estimate.front_coverage_m:.3f}/{float(model['min_front_coverage_m']):.3f}m\n"
        f"  左侧覆盖={estimate.left_coverage_m:.3f}/{float(model['min_side_coverage_m']):.3f}m\n"
        f"  右侧覆盖={estimate.right_coverage_m:.3f}/{float(model['min_side_coverage_m']):.3f}m\n"
        f"  左右墙间距={fit_width:.3f}/{float(model['width_m']):.3f}m\n"
        f"  侧墙拟合长度={fit_length:.3f}/{float(model['length_m']):.3f}m\n"
        f"  三墙RMS={estimate.rms_error_m:.4f}m，内点={estimate.inlier_count}",
        flush=True,
    )
    for path in plot_paths:
        terminal.scan_detail(f"  诊断图片={path}", flush=True)


def _scan_carriage_fixed_model(ws, *, slope=False, capture=None):
    """Fuse leveled scans and fit an open-rear carriage with size priors."""
    pipeline_started = time.perf_counter()
    phase_started = pipeline_started
    phase_timings_ms = {}
    fit_timings_ms = []

    def mark_phase(name):
        nonlocal phase_started
        now = time.perf_counter()
        phase_timings_ms[name] = round((now - phase_started) * 1000.0, 1)
        phase_started = now

    runtime.carriage_model_diagnostics = None
    model = _required_model_config()
    total_samples, discard_samples = _validate_scan_counts()
    try:
        min_successful_samples = int(CONFIG.get("scan_min_successful_samples", 1))
    except (TypeError, ValueError) as exc:
        raise ValueError("scan_min_successful_samples必须是整数") from exc
    retained_samples = total_samples - discard_samples
    if min_successful_samples < 1 or min_successful_samples > retained_samples:
        raise ValueError(
            "scan_min_successful_samples必须在1到参与计算次数之间"
        )
    frames = []
    frame_raw_packets = []
    attitudes = []
    poses = []
    sensor_origins = []
    extrinsics = []
    raw_point_counts = []
    roi_point_counts = []
    scan_sample_timings = []
    pose_yaws = []
    posture_samples = []
    yaw_span_deg = 0.0
    last_pose = None

    terminal.scan_detail(
        f"车厢扫描模式={'fixed_model_slope' if slope else 'fixed_model'}，固定内壁尺寸="
        f"{model['length_m']:.3f} x {model['width_m']:.3f} m",
        flush=True,
    )
    if not slope:
        terminal.scan_detail(
            "平地 fixed_model 使用旧版 TABLE 0x100 位姿；"
            "不读取高度/坡度，roll=0°、pitch=0°。",
            flush=True,
        )
    preflight_attempts = []
    slope_config = dict(CONFIG.get("slope_compensation", {}) or {}) if slope else {}
    slope_zero = None
    if slope:
        # Slope limits are relative to this run's level zero; do not reject a
        # fixed installation offset during the absolute preflight.
        preflight_model = dict(model)
        preflight_model["max_abs_tilt_deg"] = 180.0
        preflight_attempts = _preflight_controller_attitude(ws, preflight_model)
        slope_zero = _calibrate_slope_zero(ws, model, slope_config)
    read_laser4_from_ws_filter()
    read_laser_from_ws_filter(ws)
    sampler = ScanSampler(CONFIG, slope=slope, target=retained_samples)
    runtime.carriage_model_diagnostics = {"sampling": sampler.stats}
    for sample_index in range(total_samples):
        sample_started = time.perf_counter()
        packet = sampler.read(ws, read_laser_packet_from_ws,
                              discarded=sample_index < discard_samples)
        sample_number = sample_index + 1
        captured_frame = (
            capture.add_frame(packet, sample_number, sample_index < discard_samples)
            if capture is not None else None
        )
        sample_timing = {
            "sample_number": sample_number,
            "laser_request_ms": round((time.perf_counter() - sample_started) * 1000.0, 1),
        }
        if sample_index < discard_samples:
            sample_timing["discarded"] = True
            scan_sample_timings.append(sample_timing)
            continue
        sample_timing["discarded"] = False
        try:
            pose_started = time.perf_counter()
            pose = read_car_pose_from_ws(
                ws, context=f"fixed_model扫描第{sample_number}帧"
            )
            if captured_frame is not None:
                captured_frame["pose"] = {key: pose[key] for key in ("x", "y", "yaw")}
            if slope:
                vehicle = read_agv_pose_attitude_from_ws(ws)
                # Keep the TABLE pose as the sole map-pose source in both modes.
                raw_roll, raw_pitch = _read_raw_controller_attitude(vehicle["attitude"])
                attitude = {"roll": raw_roll, "pitch": raw_pitch}
                relative_limit = math.radians(float(
                    slope_config.get("max_relative_tilt_deg", 6.0)
                ))
                if any(abs(attitude[name] - slope_zero[name]) > relative_limit
                       for name in ("roll", "pitch")):
                    raise RuntimeError(
                        "相对平地零点坡度超过fixed_model_slope的±%.1f°限制"
                        % math.degrees(relative_limit)
                    )
                attitude_source, posture_present = "controller_posture", True
            else:
                # The accepted flat baseline only uses TABLE 0x100 and planar
                # laserOffset. Do not query getAgvStatus here: posture is not
                # part of the flat detector and a missing posture must not
                # interrupt the old working path.
                attitude = {"roll": 0.0, "pitch": 0.0}
                attitude_source, posture_present = "flat_default_zero", False
            if captured_frame is not None:
                captured_frame["attitude"] = dict(attitude)
            sample_timing["pose_read_ms"] = round(
                (time.perf_counter() - pose_started) * 1000.0, 1,
            )
        except Exception as exc:
            runtime.carriage_model_diagnostics = {
                "mode": "fixed_model_slope" if slope else "fixed_model",
                "corner_quality": "BAD",
                "failure_stage": "scan_attitude" if slope else "scan_pose",
                "failed_sample_number": sample_number,
                "attitude_preflight_attempts": preflight_attempts,
                "pose_source": "table_0x100",
            }
            raise RuntimeError(
                f"扫描第{sample_number}次位姿/姿态读取失败，拒绝输出POINT_20：{exc}"
            ) from exc
        extrinsic = packet["laser_offset"]
        if extrinsics:
            offset_delta = max(
                abs(float(extrinsic[name]) - float(extrinsics[0][name]))
                for name in ("x", "y", "yaw")
            )
            if offset_delta > 1e-6:
                raise RuntimeError("扫描期间控制器laserOffset发生变化，拒绝融合")
        extrinsics.append(dict(extrinsic))
        last_pose = dict(pose)
        polar_points = scan_to_xy(packet["scan"])
        raw_point_counts.append(len(polar_points))
        angle_min = float(model.get("roi_angle_min_deg", -100.0))
        angle_max = float(model.get("roi_angle_max_deg", 100.0))
        range_min = float(model.get("roi_range_min_m", 0.5))
        range_max = float(model.get("roi_range_max_m", 10.0))
        polar_points = [
            point for point in polar_points
            if angle_min <= math.degrees(point["angle"]) <= angle_max
            and range_min <= point["range"] <= range_max
        ]
        roi_point_counts.append(len(polar_points))
        if not polar_points:
            if not frames and not sampler.stats["empty_roi_frames"]:
                terminal.warning("[扫描] 暂未检测到车厢，扫描区域内没有有效点，正在继续采集。")
            sampler.record_empty_roi(min_successful_samples)
            terminal.scan_detail(f"扫描第{sample_number}次：模型ROI内没有有效点", flush=True)
            sample_timing["point_process_ms"] = round(
                (time.perf_counter() - sample_started) * 1000.0
                - sample_timing["laser_request_ms"]
                - sample_timing.get("pose_read_ms", 0.0), 1,
            )
            scan_sample_timings.append(sample_timing)
            continue
        xy = np.asarray([(point["x"], point["y"]) for point in polar_points])
        mapping_pose = dict(pose)
        transform = scan_points_to_map_slope if slope else scan_points_to_map
        transform_kwargs = {
            "pose": mapping_pose, "roll": attitude["roll"], "pitch": attitude["pitch"],
            "extrinsic": extrinsic,
        }
        if slope:
            transform_kwargs.update(
                reference_roll=slope_zero["roll"], reference_pitch=slope_zero["pitch"],
                laser_height_m=float(slope_config["two_d_laser_effective_height_m"]),
            )
        map_points = transform(xy, **transform_kwargs)
        sensor_origin = transform(np.zeros((1, 2), dtype=float), **transform_kwargs)[0]
        frames.append(map_points)
        frame_raw_packets.append(packet)
        attitudes.append((attitude["roll"], attitude["pitch"]))
        poses.append((float(pose["x"]), float(pose["y"])))
        pose_yaws.append(float(pose["yaw"]))
        posture_samples.append({
            "roll": math.degrees(attitude["roll"]),
            "pitch": math.degrees(attitude["pitch"]),
            "controller_posture_present": posture_present,
            "attitude_source": attitude_source,
            "pose": dict(pose),
            "mapping_pose": dict(mapping_pose),
        })
        sensor_origins.append(sensor_origin)
        sample_timing["point_process_ms"] = round(
            (time.perf_counter() - sample_started) * 1000.0
            - sample_timing["laser_request_ms"]
            - sample_timing.get("pose_read_ms", 0.0), 1,
        )
        scan_sample_timings.append(sample_timing)

    if sampler.enabled:
        terminal.scan_detail(
            f"不同点云={sampler.stats['retained']}/{retained_samples}，"
            f"跳过重复={sampler.stats['duplicates']}次，含预丢弃请求={sampler.stats['requests']}次",
            flush=True,
        )
    mark_phase("scan_capture_and_map_transform")

    if len(frames) < min_successful_samples:
        raise RuntimeError(
            "可用于车厢模型拟合的扫描帧不足："
            f"成功{len(frames)}帧，至少需要{min_successful_samples}帧"
        )
    attitudes_array = np.asarray(attitudes)
    tilt_span = np.ptp(attitudes_array, axis=0)
    if np.max(tilt_span) > math.radians(float(model.get("max_tilt_span_deg", 0.5))):
        raise RuntimeError(
            "扫描期间底盘姿态不稳定：roll/pitch跨度="
            f"{math.degrees(tilt_span[0]):.3f}°/{math.degrees(tilt_span[1]):.3f}°"
        )
    poses_array = np.asarray(poses)
    position_span = float(np.max(np.linalg.norm(poses_array - poses_array[0], axis=1)))
    if position_span > float(model.get("max_vehicle_position_span_m", 0.05)):
        raise RuntimeError(f"扫描期间车辆移动了{position_span:.3f}m，拒绝融合")
    if pose_yaws:
        yaw_reference = pose_yaws[0]
        yaw_deltas = [
            math.atan2(math.sin(value - yaw_reference), math.cos(value - yaw_reference))
            for value in pose_yaws
        ]
        yaw_span_deg = math.degrees(max(yaw_deltas) - min(yaw_deltas))
        if yaw_span_deg > float(model.get("max_vehicle_yaw_span_deg", 0.5)):
            raise RuntimeError(
                f"扫描期间地图yaw跨度为{yaw_span_deg:.3f}°，拒绝融合"
            )
    pre_voxel_point_count = int(sum(len(frame) for frame in frames))
    fused = voxel_downsample(np.vstack(frames), float(model.get("voxel_size_m", 0.025)))
    plot_prefix = datetime.now().strftime("fixed_model_%Y%m%d_%H%M%S_%f")
    diagnostic_plot_paths = _save_fixed_model_plots(
        fused, fused, None, model, prefix=plot_prefix,
    )
    mark_phase("voxel_fusion_and_before_plot")
    scan_diagnostics = {
        "mode": "fixed_model_slope" if slope else "fixed_model",
        "pose_source": "table_0x100",
        "attitude_source": posture_samples[-1]["attitude_source"],
        "carriage_length_m": float(model["length_m"]),
        "carriage_width_m": float(model["width_m"]),
        "roi_angle_min_deg": float(model.get("roi_angle_min_deg", -100.0)),
        "roi_angle_max_deg": float(model.get("roi_angle_max_deg", 100.0)),
        "roi_range_min_m": float(model.get("roi_range_min_m", 0.5)),
        "roi_range_max_m": float(model.get("roi_range_max_m", 10.0)),
        "raw_point_counts": list(raw_point_counts),
        "roi_point_counts": list(roi_point_counts),
        "pre_voxel_point_count": pre_voxel_point_count,
        "fused_point_count": int(len(fused)),
        "successful_frame_count": len(frames),
        "vehicle_position_span_m": position_span,
        "vehicle_yaw_span_deg": yaw_span_deg,
        "laser_offset": extrinsics[0],
        "pose_samples": [item["pose"] for item in posture_samples],
        "mapping_pose_samples": [item["mapping_pose"] for item in posture_samples],
        "scan_sample_timings_ms": scan_sample_timings,
        "sampling": sampler.stats,
    }
    terminal.scan_detail(
        "车厢点云统计："
        f"有效帧={len(frames)}/{retained_samples}，"
        f"各帧ROI点数={roi_point_counts}，"
        f"体素前点数={pre_voxel_point_count}，"
        f"体素后融合点数={len(fused)}，"
        f"体素尺寸={float(model.get('voxel_size_m', 0.025)):.3f}m",
        flush=True,
    )
    terminal.scan_detail(
        "扫描阶段耗时："
        f"getLaser={sum(item['laser_request_ms'] for item in scan_sample_timings):.0f}ms，"
        f"位姿读取={sum(item.get('pose_read_ms', 0.0) for item in scan_sample_timings):.0f}ms，"
        f"点云转换={sum(item.get('point_process_ms', 0.0) for item in scan_sample_timings):.0f}ms",
        flush=True,
    )
    try:
        frame_estimates = []
        frame_estimate_indices = []
        frame_failures = []
        frame_min_total = int(model.get(
            "frame_min_total_inliers",
            max(12, int(model.get("min_total_inliers", 24)) // 3),
        ))
        # Stationary scans frequently contain byte-for-byte duplicate clouds.
        # Fit each distinct cloud once, then reuse its estimate for the
        # duplicate frame indices so temporal consistency keeps all samples.
        unique_frames = []
        unique_frame_indices = []
        frame_to_unique = {}
        signatures = {}
        for frame_index, frame in enumerate(frames):
            signature = (frame.shape, frame.tobytes())
            unique_index = signatures.get(signature)
            if unique_index is None:
                unique_index = len(unique_frames)
                signatures[signature] = unique_index
                unique_frames.append(frame)
                unique_frame_indices.append(frame_index)
            frame_to_unique[frame_index] = unique_index
        unique_estimates = {}
        unique_failures = {}
        expected_yaws = [
            _expected_carriage_axis_yaw(
                model, posture_samples[index]["mapping_pose"], extrinsics[0],
            )
            for index in range(len(frames))
        ]
        def _run_fit_pass(active_model):
            nonlocal frame_estimates, frame_estimate_indices, frame_failures
            frame_estimates = []
            frame_estimate_indices = []
            frame_failures = []
            fused_fit_started = time.perf_counter()
            fast_estimate = None
            fast_accepted_indices = []
            fast_frame_quality = []
            fast_fit_failure = None
            fast_fused = None
            try:
                fast_result = _fit_fused_frame_estimate(
                    frames, sensor_origins, expected_yaws, active_model, frame_min_total,
                    fused_points=fused,
                )
                (fast_estimate, fast_accepted_indices, fast_fused,
                 fast_frame_quality, fast_frame_estimates) = fast_result
            except CarriageModelError as exc:
                fast_fit_failure = {"reason": exc.reason, "diagnostics": exc.diagnostics}
            fit_timings_ms.append({
                "fit_mode": "fused_cloud_frame_refine",
                "duration_ms": round((time.perf_counter() - fused_fit_started) * 1000.0, 1),
                "status": "ok" if fast_estimate is not None else "fallback",
                "point_count": int(len(fast_fused)) if fast_fused is not None else None,
            })
            if fast_estimate is not None:
                frame_estimate_indices = list(fast_accepted_indices)
                frame_estimates = list(fast_frame_estimates)
                frame_failures = [
                    {
                        "frame_index": item["frame_index"],
                        "reason": "该帧局部精修后的车厢模型质量不足",
                        "diagnostics": item,
                    }
                    for item in fast_frame_quality if not item["accepted"]
                ]
                scan_diagnostics["fused_fit_fast_path"] = True
                scan_diagnostics["fused_fit_frame_quality"] = fast_frame_quality
                scan_diagnostics["fused_fit_failure"] = None
            else:
                if fast_fit_failure is None:
                    fast_fit_failure = {
                        "reason": "融合模型未通过足够帧的独立质量检查",
                        "diagnostics": {"frame_quality": fast_frame_quality},
                    }
                scan_diagnostics["fused_fit_fast_path"] = False
                scan_diagnostics["fused_fit_frame_quality"] = fast_frame_quality
                scan_diagnostics["fused_fit_failure"] = fast_fit_failure
                for unique_index, frame in enumerate(unique_frames):
                    frame_index = unique_frame_indices[unique_index]
                    fit_started = time.perf_counter()
                    try:
                        unique_estimates[unique_index] = _fit_fixed_model_estimate(
                            frame,
                            sensor_origin=sensor_origins[frame_index],
                            model=active_model,
                            expected_yaw=expected_yaws[frame_index],
                            min_total_inliers=frame_min_total,
                            strict=True,
                        )
                    except CarriageModelError as exc:
                        unique_failures[unique_index] = {
                            "frame_index": frame_index,
                            "reason": exc.reason,
                            "diagnostics": exc.diagnostics,
                        }
                    fit_timings_ms.append({
                        "fit_mode": "individual_frame",
                        "unique_frame_index": unique_index,
                        "source_frame_index": frame_index,
                        "duration_ms": round((time.perf_counter() - fit_started) * 1000.0, 1),
                        "status": "ok" if unique_index in unique_estimates else "failed",
                        "point_count": int(len(frame)),
                    })
                for frame_index in range(len(frames)):
                    unique_index = frame_to_unique[frame_index]
                    if unique_index in unique_estimates:
                        frame_estimates.append(unique_estimates[unique_index])
                        frame_estimate_indices.append(frame_index)
                    elif unique_index in unique_failures:
                        failure = dict(unique_failures[unique_index])
                        failure["frame_index"] = frame_index
                        frame_failures.append(failure)
            mark_phase("unique_frame_fits")
            scan_diagnostics["unique_fit_frame_count"] = len(unique_frames)
            scan_diagnostics["ransac_fit_count"] = len(fit_timings_ms)
            if not frame_estimates:
                failure_diagnostics = {
                    "frame_fit_failures": frame_failures,
                }
                if frame_failures:
                    first_failure = frame_failures[0].get("diagnostics")
                    if isinstance(first_failure, dict):
                        # Keep the first concrete active_model diagnostic at the top
                        # level for existing log readers, while retaining all
                        # frame failures above for multi-frame analysis.
                        failure_diagnostics.update(first_failure)
                raise CarriageModelError(
                    "没有任何帧通过车厢三墙拟合",
                    failure_diagnostics,
                )
            estimate, consistent_estimates = _aggregate_frame_estimates(
                frame_estimates, active_model,
            )
            consistent_ids = {id(item) for item in consistent_estimates}
            consistent_corners = np.asarray(
                [item.front_left for item in consistent_estimates], dtype=float,
            )
            frame_corner_spread_m = float(np.max(np.linalg.norm(
                consistent_corners - np.asarray(estimate.front_left, dtype=float),
                axis=1,
            )))
            accepted_frame_indices = [
                frame_index
                for frame_index, frame_estimate in zip(
                    frame_estimate_indices, frame_estimates,
                )
                if id(frame_estimate) in consistent_ids
            ]
            if not accepted_frame_indices:
                raise CarriageModelError("一致帧没有可用点云", {})
            accepted_fused = voxel_downsample(
                np.vstack([frames[index] for index in accepted_frame_indices]),
                float(active_model.get("voxel_size_m", 0.025)),
            )
            fused_quality = evaluate_carriage_estimate(
                accepted_fused, estimate, length_m=float(active_model["length_m"]),
                width_m=float(active_model["width_m"]),
                threshold_m=float(active_model.get("ransac_threshold_m", 0.04)),
            )
            mark_phase("frame_aggregation_and_fused_quality")
            min_total = int(active_model.get("min_total_inliers", 24))
            min_front = float(active_model.get("min_front_coverage_m", 0.8))
            min_side = float(active_model.get("min_side_coverage_m", 1.0))
            max_rms_allowed = float(active_model.get("max_rms_error_m", 0.05))
            if (
                fast_estimate is not None
                and (
                    fused_quality["inlier_count"] < min_total
                    or fused_quality["rms"] > max_rms_allowed
                    or fused_quality["coverages"][0] < min_front
                    or fused_quality["coverages"][1] < min_side
                    or fused_quality["coverages"][2] < min_side
                )
            ):
                fast_quality = evaluate_carriage_estimate(
                    accepted_fused, fast_estimate, length_m=float(active_model["length_m"]),
                    width_m=float(active_model["width_m"]),
                    threshold_m=float(active_model.get("ransac_threshold_m", 0.04)),
                )
                if (
                    fast_quality["inlier_count"] >= min_total
                    and fast_quality["rms"] <= max_rms_allowed
                    and fast_quality["coverages"][0] >= min_front
                    and fast_quality["coverages"][1] >= min_side
                    and fast_quality["coverages"][2] >= min_side
                ):
                    estimate = fast_estimate
                    fused_quality = fast_quality
            if (
                fused_quality["inlier_count"] < min_total
                or fused_quality["rms"] > max_rms_allowed
                or fused_quality["coverages"][0] < min_front
                or fused_quality["coverages"][1] < min_side
                or fused_quality["coverages"][2] < min_side
            ):
                raise CarriageModelError(
                    "多帧聚合后的三墙模型质量不足",
                    {
                        "fused_quality": {
                            "inlier_count": fused_quality["inlier_count"],
                            "rms_error_m": fused_quality["rms"],
                            "front_coverage_m": fused_quality["coverages"][0],
                            "left_coverage_m": fused_quality["coverages"][1],
                            "right_coverage_m": fused_quality["coverages"][2],
                        },
                        "required_min_total_inliers": min_total,
                        "required_front_coverage_m": min_front,
                        "required_side_coverage_m": min_side,
                    },
                )
            # The frame median is the pose estimate.  Replace its quality fields
            # with the quality measured on the actually accepted fused cloud, then
            # save the after-fit image and expose the per-frame diagnostics.
            estimate = CarriageModelEstimate(
                front_left=estimate.front_left,
                yaw=estimate.yaw,
                rms_error_m=float(fused_quality["rms"]),
                inlier_count=int(fused_quality["inlier_count"]),
                front_coverage_m=float(fused_quality["coverages"][0]),
                left_coverage_m=float(fused_quality["coverages"][1]),
                right_coverage_m=float(fused_quality["coverages"][2]),
                point_count=len(accepted_fused),
                observed_side_distance_m=estimate.observed_side_distance_m,
                observed_length_m=estimate.observed_length_m,
            )
            return (estimate, consistent_estimates, frame_corner_spread_m,
                    accepted_frame_indices, accepted_fused, fused_quality)

        active_model = model
        try:
            (estimate, consistent_estimates, frame_corner_spread_m,
             accepted_frame_indices, accepted_fused, fused_quality) = _run_fit_pass(model)
        except CarriageModelError as tier1_exc:
            if slope:
                raise
            from FirstAutoTestV8.core.glare_guard import (
                make_glare_tier2_model, verify_glare_dropout,
            )
            tier2_model = make_glare_tier2_model(model)
            try:
                (estimate, consistent_estimates, frame_corner_spread_m,
                 accepted_frame_indices, accepted_fused, fused_quality) = _run_fit_pass(tier2_model)
            except CarriageModelError:
                raise tier1_exc
            glare_ok, glare_diag = verify_glare_dropout(
                [frame_raw_packets[i] for i in accepted_frame_indices],
                [posture_samples[i]['mapping_pose'] for i in accepted_frame_indices],
                [extrinsics[i] for i in accepted_frame_indices],
                estimate, model, fused_quality=fused_quality,
            )
            if not glare_ok:
                scan_diagnostics['glare_tier2_rejection'] = glare_diag
                raise tier1_exc
            active_model = tier2_model
            scan_diagnostics['glare_tier2_verification'] = glare_diag
            terminal.scan_detail(
                f"[反光印证通道] 物理零穿透验证通过：RMS={glare_diag['rms_error_m']*1000:.1f}mm，"
                f"前墙点密度={glare_diag['front_density_pts_m']:.0f}点/m，"
                f"穿透率(前/左/右)={glare_diag['walls']['front']['penetration_ratio']:.1%}/"
                f"{glare_diag['walls']['left']['penetration_ratio']:.1%}/"
                f"{glare_diag['walls']['right']['penetration_ratio']:.1%}",
                flush=True,
            )
        carriage_yaw, yaw_diagnostics = _select_carriage_yaw(
            [(frames[index], frame_estimate)
             for index, frame_estimate in zip(frame_estimate_indices, frame_estimates)
             if index in accepted_frame_indices],
            estimate, active_model,
        )
        estimate, carriage_yaw, yaw_diagnostics = _select_carriage_corner(
            accepted_fused, estimate, active_model, carriage_yaw, yaw_diagnostics,
        )
        diagnostic_plot_paths.extend(_save_fixed_model_plots(
            fused, accepted_fused, estimate, model, prefix=plot_prefix,
        ))
        mark_phase("after_fit_plot")
        scan_diagnostics.update({
            "frame_fit_count": len(frame_estimates),
            "frame_fit_failures": frame_failures,
            "consistent_frame_count": len(consistent_estimates),
            "frame_corner_spread_m": frame_corner_spread_m,
            "accepted_frame_indices": accepted_frame_indices,
            "accepted_fused_point_count": int(len(accepted_fused)),
            "frame_estimates": [
                {
                    "front_left": item.front_left,
                    "yaw": item.yaw,
                    "inlier_count": item.inlier_count,
                    "front_coverage_m": item.front_coverage_m,
                    "left_coverage_m": item.left_coverage_m,
                    "right_coverage_m": item.right_coverage_m,
                    "rms_error_m": item.rms_error_m,
                    "observed_side_distance_m": item.observed_side_distance_m,
                }
                for item in frame_estimates
            ],
            "diagnostic_plot_paths": diagnostic_plot_paths,
        })
    except CarriageModelError as exc:
        runtime.carriage_model_diagnostics = {
            **scan_diagnostics,
            "corner_quality": "BAD",
            "failure_stage": "model_fit",
            "model_failure_reason": exc.reason,
            "model_failure_diagnostics": exc.diagnostics,
        }
        diagnostics = exc.diagnostics or {}
        best = diagnostics.get("best_coverage_candidate")
        detail = ""
        if isinstance(best, dict):
            detail = (
                f"；最接近正面长度={float(best.get('front_length_m', 0.0)):.3f}m"
                f"；正面覆盖={float(best.get('front_coverage_m', 0.0)):.3f}m"
                f"；左侧覆盖={float(best.get('left_coverage_m', 0.0)):.3f}m"
                f"；右侧覆盖={float(best.get('right_coverage_m', 0.0)):.3f}m"
                f"；侧墙间距={float(best.get('side_distance_m', 0.0)):.3f}m"
            )
        terminal.scan_detail(
            "车厢拟合失败："
            f"候选线={diagnostics.get('line_candidates', '未知')}，"
            f"平行侧墙组合={diagnostics.get('side_pair_count', '未知')}，"
            f"垂直组合={diagnostics.get('orthogonal_pair_count', '未知')}，"
            f"最近侧墙间距={diagnostics.get('closest_side_distance_m', '未知')}，"
            f"最近侧墙间距误差={diagnostics.get('closest_side_distance_error_m', '未知')}，"
            f"最近正面长度={diagnostics.get('closest_front_length_m', '未知')}，"
            f"最接近候选={diagnostics.get('best_coverage_candidate', '无')}；"
            f"原因={exc.reason}{detail}", flush=True,
        )
        if isinstance(best, dict):
            rejected_paths = _save_fixed_model_plots(
                fused, fused, None, model,
                prefix=plot_prefix + "_rejected",
                rejected=best,
            )
            if rejected_paths:
                runtime.carriage_model_diagnostics["diagnostic_plot_paths"] = rejected_paths
                terminal.scan_detail("  最接近候选诊断图片=" + "，".join(rejected_paths), flush=True)
        if not frame_estimates:
            raise RuntimeError(
                "未检测到完整车厢轮廓：有点云，但未能识别前墙和两侧墙，请检查遮挡和停车位置后重扫"
            ) from exc
        raise RuntimeError(
            "车厢模型置信度不足，停止并要求重扫："
            f"{exc}；诊断={exc.diagnostics}"
        ) from exc

    point20_config = CONFIG.get("point20_base", {})
    point_20 = point_from_line_distances(
        carriage_yaw,
        float(point20_config.get("前后偏移", CONFIG["first_point_delX"])),
        float(point20_config.get("横向偏移", CONFIG["first_point_delY"])),
        estimate.front_left,
    )
    yaw_offset = math.radians(float(point20_config.get("yaw偏移", 0.0)))
    point_20 = (point_20[0], point_20[1], point_20[2] + yaw_offset)
    # 车厢模型的原始可见几何量和路线使用的 POINT_20 不能混为一谈。
    # front_left 是雷达拟合出来的车厢前左角；point_20 仅是在这个角上
    # 按 point20_base 的车厢局部前后/横向距离平移得到。后续取货误差
    # 补偿会在 workflow 中单独记录 before_points/after_points，不在此处
    # 改写扫描结果。
    point20_construction = {
        "raw_corner_front_left": estimate.front_left,
        "carriage_yaw_rad": carriage_yaw,
        "carriage_yaw_deg": math.degrees(carriage_yaw),
        "geometry_offset": {
            "longitudinal_m": float(point20_config.get(
                "前后偏移", CONFIG["first_point_delX"]
            )),
            "lateral_m": float(point20_config.get(
                "横向偏移", CONFIG["first_point_delY"]
            )),
            "yaw_offset_deg": float(point20_config.get("yaw偏移", 0.0)),
        },
        "point_20_after_geometry_offset": point_20,
        "later_pickup_compensation": "not_applied_at_scan",
    }
    front_left_sensor_xy = None
    if not slope:
        # Diagnostic only: compare scans taken from the same physical station
        # without mixing a changed map origin into the corner coordinates.
        sensor_map_origin = np.mean(sensor_origins, axis=0)
        map_yaw = math.atan2(
            float(np.mean([math.sin(item["mapping_pose"]["yaw"])
                           for item in posture_samples])),
            float(np.mean([math.cos(item["mapping_pose"]["yaw"])
                           for item in posture_samples])),
        )
        sensor_map_yaw = map_yaw + float(extrinsics[0]["yaw"])
        delta = np.asarray(estimate.front_left, dtype=float) - sensor_map_origin
        c, s = math.cos(sensor_map_yaw), math.sin(sensor_map_yaw)
        front_left_sensor_xy = (
            float(c * delta[0] + s * delta[1]),
            float(-s * delta[0] + c * delta[1]),
        )
    runtime.carriage_model_diagnostics = {
        **scan_diagnostics,
        "mode": "fixed_model_slope" if slope else "fixed_model",
        "attitude_preflight_attempts": preflight_attempts,
        "pose_source": "table_0x100",
        "attitude_source": posture_samples[-1]["attitude_source"] if posture_samples else None,
        "controller_posture_present": all(
            item["controller_posture_present"] for item in posture_samples
        ) if posture_samples else False,
        "pose_samples": [item["pose"] for item in posture_samples],
        "attitude_samples": posture_samples,
        "slope_reference": slope_zero,
        "two_d_laser_effective_height_m": (
            float(slope_config["two_d_laser_effective_height_m"])
            if slope else None
        ),
        "successful_frame_count": len(frames),
        "raw_point_counts": list(raw_point_counts),
        "roi_point_counts": list(roi_point_counts),
        "pre_voxel_point_count": pre_voxel_point_count,
        "fused_point_count": estimate.point_count,
        "inlier_count": estimate.inlier_count,
        "rms_error_m": estimate.rms_error_m,
        "front_coverage_m": estimate.front_coverage_m,
        "left_coverage_m": estimate.left_coverage_m,
        "right_coverage_m": estimate.right_coverage_m,
        "observed_side_distance_m": estimate.observed_side_distance_m,
        "observed_length_m": estimate.observed_length_m,
        "roll_samples_deg": [math.degrees(value[0]) for value in attitudes],
        "pitch_samples_deg": [math.degrees(value[1]) for value in attitudes],
        "vehicle_position_span_m": position_span,
        "vehicle_yaw_span_deg": yaw_span_deg,
        "laser_offset": extrinsics[0],
        "front_left": estimate.front_left,
        "front_left_sensor_xy": front_left_sensor_xy,
        "yaw": carriage_yaw,
        "yaw_selection": yaw_diagnostics,
        "point_20": point_20,
        "point20_construction": point20_construction,
        "phase_timings_ms": dict(phase_timings_ms),
        "fit_timings_ms": list(fit_timings_ms),
        "total_pipeline_ms": round((time.perf_counter() - pipeline_started) * 1000.0, 1),
    }
    _print_fixed_model_fit(estimate, model, diagnostic_plot_paths)
    CONFIG["CarriageAngle"] = carriage_yaw
    fitted_length = getattr(estimate, "observed_length_m", None) or float(model["length_m"])
    fitted_width = getattr(estimate, "observed_side_distance_m", None) or float(model["width_m"])
    CONFIG["CarriageLength"] = fitted_length
    CONFIG["CarriageWidth"] = fitted_width
    scan_pose = (last_pose["x"], last_pose["y"], last_pose["yaw"])
    terminal.scan_detail(
        "车厢模型拟合成功："
        f"点数={estimate.point_count}，内点={estimate.inlier_count}，"
        f"RMS={estimate.rms_error_m:.3f}m，"
        f"拟合尺寸={fitted_length:.3f}x{fitted_width:.3f}m，"
        f"前/左/右覆盖={estimate.front_coverage_m:.2f}/"
        f"{estimate.left_coverage_m:.2f}/{estimate.right_coverage_m:.2f}m，"
        f"yaw={math.degrees(estimate.yaw):.3f}°",
        flush=True,
    )
    left_yaw = yaw_diagnostics["left_wall_yaw_rad"]
    left_text = f"{math.degrees(left_yaw):.6f}°" if left_yaw is not None else "不可用"
    difference = yaw_diagnostics["yaw_difference_deg"]
    difference_text = f"{difference:+.6f}°" if difference is not None else "不可用"
    terminal.scan_detail(
        f"车厢航向：三墙={math.degrees(estimate.yaw):.6f}°，左墙={left_text}，"
        f"差值={difference_text}；采用{'左墙' if yaw_diagnostics['source'] == 'left_wall' else '三墙模型'}"
        f"={math.degrees(carriage_yaw):.6f}°",
        flush=True,
    )
    if not slope:
        terminal.scan_detail(
            "多帧角点稳定性："
            f"通过帧={len(consistent_estimates)}，"
            f"帧角点最大离散={frame_corner_spread_m * 1000.0:.1f}mm",
            flush=True,
        )
    total_pipeline_ms = round((time.perf_counter() - pipeline_started) * 1000.0, 1)
    phase_text = "，".join(
        f"{name}={duration:.0f}ms" for name, duration in phase_timings_ms.items()
    )
    fit_total_ms = sum(item["duration_ms"] for item in fit_timings_ms)
    terminal.scan_detail(
        "fixed_model耗时："
        f"总计={total_pipeline_ms:.0f}ms，"
        f"RANSAC={len(fit_timings_ms)}次/{fit_total_ms:.0f}ms，"
        f"输入唯一帧={len(unique_frames)}；阶段={phase_text}",
        flush=True,
    )
    terminal.scan_detail(
        "POINT_20构造（未做取货补偿）："
        f"原始前左角=({estimate.front_left[0]:.4f},{estimate.front_left[1]:.4f})"
        f" -> 局部偏移(前后={point20_construction['geometry_offset']['longitudinal_m']:.3f}m，"
        f"横向={point20_construction['geometry_offset']['lateral_m']:.3f}m)"
        f" -> 基础POINT_20=({point_20[0]:.4f},{point_20[1]:.4f},"
        f"{math.degrees(point_20[2]):.3f}°)",
        flush=True,
    )
    return CarriageScanResult(
        point_20=point_20, carriage_length=fitted_length,
        carriage_width=fitted_width, carriage_angle=carriage_yaw,
        scan_pose=scan_pose, front_left=estimate.front_left,
        wall_reference=yaw_diagnostics.get("wall_reference"),
    )


def scan_carriage(ws):
    """Scan the carriage using the explicitly configured detector."""
    if CONFIG.get("carriage_yaw_source", "left_wall") not in ("left_wall", "model"):
        raise ValueError("carriage_yaw_source必须是left_wall或model")
    mode = str(CONFIG.get("carriage_detection_mode", "legacy_corners"))
    if mode in ("fixed_model", "fixed_model_slope"):
        from contextlib import nullcontext
        from .scan_backend import scan_scope
        installed = getattr(runtime, 'head_scan_backend_installed', None)
        scope = (nullcontext(installed) if installed is not None else
                 scan_scope(CONFIG, sys.modules[__name__]))
        runtime.carriage_model_diagnostics = None
        capture = ScanCapture(CONFIG)
        result, error = None, None
        backend_info = None
        try:
            with scope as backend_info:
                terminal.scan_detail('车厢扫描计算后端：%s，版本：%s' %
                      (backend_info['backend'], backend_info.get('build_version', 'unknown')), flush=True)
                result = _scan_carriage_fixed_model(
                    ws, slope=mode == "fixed_model_slope", capture=capture,
                )
            if mode == "fixed_model_slope" and not bool((CONFIG.get("slope_compensation", {}) or {}).get(
                    "slope_compensation_verified", False)):
                diagnostics = runtime.carriage_model_diagnostics or {}
                diagnostics["candidate_point_20"] = result.point_20
                diagnostics["slope_compensation_verified"] = False
                runtime.carriage_model_diagnostics = diagnostics
                raise RuntimeError("fixed_model_slope尚未完成实车验收，候选POINT_20不进入路线")
            if mode == "fixed_model" and isinstance(runtime.carriage_model_diagnostics, dict):
                from .core.door_frame_preview import attach_measurement
                _alg2_cfg = CONFIG.get("point20_base_algorithm2", {}) or {}
                attach_measurement(
                    result, capture.frames, runtime.carriage_model_diagnostics,
                    save_plot=bool(_alg2_cfg.get("前壁加强筋自动出图", True)),
                    plot_offsets=_alg2_cfg, plot_config=CONFIG,
                )
            return result
        except BaseException as exc:
            error = exc
            raise
        finally:
            if backend_info is not None:
                if not isinstance(runtime.carriage_model_diagnostics, dict):
                    runtime.carriage_model_diagnostics = {}
                runtime.carriage_model_diagnostics['compute_backend'] = dict(backend_info)
            path = capture.save(result=result, error=error, diagnostics=runtime.carriage_model_diagnostics)
            if path and isinstance(runtime.carriage_model_diagnostics, dict):
                runtime.carriage_model_diagnostics["scan_capture_path"] = path
    if mode != "legacy_corners":
        raise ValueError("carriage_detection_mode必须是legacy_corners、fixed_model或fixed_model_slope")
    terminal.scan_detail('车厢扫描计算后端：python（legacy_corners）', flush=True)
    runtime.carriage_model_diagnostics = None
    return _scan_carriage_legacy(ws)


def _scan_carriage_legacy(ws):
    """扫描车厢并返回基础POINT_20、尺寸、角度和扫描结束位姿。"""
    final_points = []
    front_left_points = []
    try:
        total_samples = int(CONFIG.get("scan_total_samples", 5))
        discard_samples = int(CONFIG.get("scan_discard_samples", 0))
    except (TypeError, ValueError) as exc:
        raise ValueError(
            "scan_total_samples和scan_discard_samples必须是整数"
        ) from exc
    if total_samples <= 0:
        raise ValueError("scan_total_samples必须大于0")
    if discard_samples < 0:
        raise ValueError("scan_discard_samples不能为负数")
    if discard_samples >= total_samples:
        raise ValueError(
            "scan_discard_samples必须小于scan_total_samples，至少保留一次扫描"
        )
    retained_samples = total_samples - discard_samples
    try:
        min_successful_samples = int(CONFIG.get("scan_min_successful_samples", 1))
    except (TypeError, ValueError) as exc:
        raise ValueError("scan_min_successful_samples必须是整数") from exc
    if not 1 <= min_successful_samples <= retained_samples:
        raise ValueError(
            "scan_min_successful_samples必须在1到参与计算次数之间"
        )
    # # timeout_sec=0：立即返回，不等待。
    # # timeout_sec=None（默认）：阻塞直到有至少一个回调准备就绪并执行完。
    # # timeout_sec=0.1：最多等待 0.1 秒，超时若无回调则返回。
    # print("等待收到ROS控制消息...")
    # rclpy.spin_once(ros_node, timeout_sec=None)

    # # 告知camera已到达
    # msg = String()
    # msg.data = "ok"
    # laser_publisher.publish(msg)

    # # 等待camera取货
    # print("等待收到ROS控制消息...")
    # rclpy.spin_once(ros_node, timeout_sec=None)
    # print("收到ROS控制消息，开始执行路线。")
    # while True:
    #     pass
    
    # print(read_car_pose_from_ws(ws))
    # while True:
    #     pass

    read_laser4_from_ws_filter()
    CarriageAngleArr = []
    CarriageLengthArr= []
    CarriageWidthArr = []
    corner_failure_counts = {}
    read_laser_from_ws_filter(ws)
    for sample_index in range(total_samples):
        data = read_laser_from_ws(ws)
        sample_number = sample_index + 1
        if sample_index < discard_samples:
            continue

        try:
            corners, _ = detect_carriage_corners(data)
        except CarriageCornerDetectionError as exc:
            corner_failure_counts[exc.stage] = corner_failure_counts.get(exc.stage, 0) + 1
            _print_corner_detection_failure(sample_number, exc)
            continue

        radar_points = extract_radar_corner_points(corners)
        map_points = None
        pose = None

        try:
            pose = read_car_pose_from_ws(ws)
            # 注意建图时，Map坐标系改变时，transform_points该函数需修改
            map_points = transform_points(
                radar_points, 
                add_x=CONFIG["R2C_X"], 
                add_y=CONFIG["R2C_Y"], 
                origin=(pose["x"], pose["y"]), 
                angle=pose["yaw"])
        except Exception as exc:
            terminal.scan_detail(f"扫描第{sample_number}次地图坐标转换失败，跳过本次扫描: {exc}")
            terminal.scan_detail(
                "扫描诊断："
                f"radar_points类型={type(radar_points).__name__}, "
                f"首点={radar_points[0] if len(radar_points) else None}, "
                f"pose={pose}, R2C_X={CONFIG.get('R2C_X')!r}, "
                f"R2C_Y={CONFIG.get('R2C_Y')!r}"
            )

        # 读取位姿或坐标转换失败时，本轮没有可用 map_points，不能继续
        # 访问 map_points[0]，否则会触发二次 UnboundLocalError。
        if map_points is None:
            continue

        upLineAngle = np.arctan2(map_points[0][1] - map_points[1][1], map_points[0][0] - map_points[1][0])
        lowLineAngle = np.arctan2(map_points[3][1] - map_points[2][1], map_points[3][0] - map_points[2][0])
        
        # 直线方向具有 180° 等价性，先对角度加倍后求圆周均值，避免
        # upper_angle/lower_angle 跨越 ±pi 或拟合方向相反时直接平均失真。
        model_angle = math.atan2(
            math.sin(upLineAngle) + math.sin(lowLineAngle),
            math.cos(upLineAngle) + math.cos(lowLineAngle),
        )
        yaw_source = CONFIG.get("carriage_yaw_source", "left_wall")
        carriage_angle = upLineAngle if yaw_source == "left_wall" else model_angle
        difference = math.degrees(_normalize_yaw(upLineAngle - model_angle))
        terminal.scan_detail(
            f"车厢航向：两侧墙综合={math.degrees(model_angle):.6f}°，"
            f"左墙={math.degrees(upLineAngle):.6f}°，差值={difference:+.6f}°；"
            f"采用{'左墙' if yaw_source == 'left_wall' else '两侧墙综合'}"
            f"={math.degrees(carriage_angle):.6f}°"
        )
        CarriageAngleArr.append(carriage_angle)
        CarriageLengthArr.append(max(np.sqrt((map_points[0][0] - map_points[1][0]) ** 2 + (map_points[0][1] - map_points[1][1]) ** 2), 
                                    np.sqrt((map_points[3][0] - map_points[2][0]) ** 2 + (map_points[3][1] - map_points[2][1]) ** 2)))
        CarriageWidthArr.append(np.sqrt((map_points[2][0] - map_points[1][0]) ** 2 + (map_points[2][1] - map_points[1][1]) ** 2))

        point20_config = CONFIG.get("point20_base", {})
        first_point_del_x = point20_config.get(
            "前后偏移", CONFIG["first_point_delX"]
        )
        first_point_del_y = point20_config.get(
            "横向偏移", CONFIG["first_point_delY"]
        )
        first_point_yaw_offset = math.radians(
            float(point20_config.get("yaw偏移", 0.0))
        )
        final_point = point_from_line_distances(
            carriage_angle, first_point_del_x, first_point_del_y, map_points[1]
        )
        if first_point_yaw_offset:
            final_point = (
                final_point[0], final_point[1],
                final_point[2] + first_point_yaw_offset,
            )
        final_points.append(final_point)
        front_left_points.append(tuple(map(float, map_points[1])))
        # print(f"最终点坐标: {final_point}")

    terminal.scan_detail(
        f"扫描请求总次数：{total_samples}；前置丢弃次数：{discard_samples}；"
        f"参与计算次数：{retained_samples}；"
        f"有效计算次数：{len(final_points)}；"
        f"最低成功帧数：{min_successful_samples}",
        flush=True,
    )
    if corner_failure_counts:
        terminal.scan_detail(
            "角点失败统计：" + "，".join(
                f"{stage}={count}" for stage, count in corner_failure_counts.items()
            ),
            flush=True,
        )

    if len(final_points) >= min_successful_samples:
        avg_final_point = np.array([
            np.mean([point[0] for point in final_points]),
            np.mean([point[1] for point in final_points]),
            math.atan2(
                sum(math.sin(point[2]) for point in final_points),
                sum(math.cos(point[2]) for point in final_points),
            ),
        ])
        # print(f"平均 final_point: {avg_final_point}")
    else:
        terminal.scan_detail(
            f"成功角点帧不足：需要至少{min_successful_samples}帧，"
            f"实际只有{len(final_points)}帧"
        )

    if len(final_points) < min_successful_samples:
        raise RuntimeError(
            f"成功角点帧不足：需要至少{min_successful_samples}帧，"
            f"实际只有{len(final_points)}帧"
        )

    CONFIG["CarriageAngle"] = math.atan2(
        sum(math.sin(angle) for angle in CarriageAngleArr),
        sum(math.cos(angle) for angle in CarriageAngleArr),
    )
    CONFIG["CarriageLength"] = np.mean(CarriageLengthArr)
    CONFIG["CarriageWidth"] = np.mean(CarriageWidthArr)
    
    scan_pose_data = read_car_pose_from_ws(ws)
    if scan_pose_data is None:
        raise RuntimeError("扫描结束时无法读取车辆位姿")
    scan_pose = (
        scan_pose_data["x"],
        scan_pose_data["y"],
        scan_pose_data["yaw"],
    )
    return CarriageScanResult(
        point_20=tuple(avg_final_point),
        carriage_length=float(CONFIG["CarriageLength"]),
        carriage_width=float(CONFIG["CarriageWidth"]),
        carriage_angle=float(CONFIG["CarriageAngle"]),
        scan_pose=scan_pose,
        front_left=tuple(np.mean(front_left_points, axis=0)),
    )


def _print_six_clearances(scan, tasks, *, live=False, diagnostics=None, planning_config=None):
    from .core.box_clearance_preview import print_clearance_preview
    if live:
        diagnostics = runtime.carriage_model_diagnostics
    from .core.box_geometry import layout_algorithm, per_box_gaps
    config = CONFIG if planning_config is None else planning_config
    label = f"[六箱定位] 算法{layout_algorithm(config)}"
    if layout_algorithm(config) == 2:
        label += "｜逐箱中线" if per_box_gaps(config["point20_base_algorithm2"]) else "｜旧版偏移"
    print(label, flush=True)
    print_clearance_preview(scan, tasks, config, diagnostics=diagnostics)


def _scan_six_for_preview(ws):
    """Keep the original scan exception and never reuse an earlier preview."""
    try:
        result = scan_carriage(ws)
    except Exception:
        print("[算法2间隙] 本次扫描失败，无法计算", flush=True)
        raise
    if result.front_left is None or not all(math.isfinite(v) for v in
            (*result.front_left, result.carriage_angle)):
        print("[算法2间隙] 本次左前角或航向缺失，无法计算", flush=True)
    return result


def _print_scan_result(scan_result):
    corner = scan_result.front_left
    corner_text = ("左前角（地图 x, y, yaw）=" +
                   _format_pose_rad((*corner, scan_result.carriage_angle))
                   if corner is not None else "左前角坐标不可用")
    diag = runtime.carriage_model_diagnostics or {}
    gv = diag.get("glare_tier2_verification")
    if isinstance(gv, dict):
        w = gv.get("walls") or {}
        f_zero = float((w.get("front") or {}).get("zero_ratio", 0.0))
        f_occ = float((w.get("front") or {}).get("occluded", 0)) / max(1, int((w.get("front") or {}).get("rays", 1)))
        pf = float((w.get("front") or {}).get("penetration_ratio", 0.0))
        pl = float((w.get("left") or {}).get("penetration_ratio", 0.0))
        pr = float((w.get("right") or {}).get("penetration_ratio", 0.0))
        rms_mm = float(gv.get("rms_error_m", 0.0)) * 1000.0
        channel_line = (
            f"[扫描] 通道：反光/遮挡物理印证通道（检测到反光无回波 {f_zero:.1%} / 前方遮挡 {f_occ:.1%}，"
            f"穿透率前/左/右={pf:.1%}/{pl:.1%}/{pr:.1%}，RMS={rms_mm:.1f}mm）"
        )
    else:
        channel_line = "[扫描] 通道：标准原版通道（未检测到反光/遮挡丢点）"
    if terminal.concise():
        print(f"[扫描] 完成｜长 {scan_result.carriage_length:.3f} m｜宽 {scan_result.carriage_width:.3f} m"
              f"｜航向 {math.degrees(scan_result.carriage_angle):.3f}°", flush=True)
        print(f"[扫描] {corner_text}  (m, m, rad)", flush=True)
        print(channel_line, flush=True)
        return
    print(channel_line, flush=True)
    print(corner_text, flush=True)
    print(f"车厢长度: {scan_result.carriage_length:.3f} m")
    print(f"车厢宽度: {scan_result.carriage_width:.3f} m")
    print(f"车厢偏航角: {math.degrees(scan_result.carriage_angle):.6f}°")
    print(
        f"雷达扫描基础POINT_20:({scan_result.point_20[0]:.4f},"
        f"{scan_result.point_20[1]:.4f},{scan_result.point_20[2]:.4f})"
    )


def _mode_label(mode):
    return {
        "handshake_turnaround": "双向ok 原地调头",
        "camera_turnaround": "相机实验流程",
        "manual_turnaround": "manual 原地掉头",
    }.get(str(mode), str(mode))


def _layout_label(layout_name):
    return "三排两列" if layout_name == "three_rows_two_cols" else str(layout_name)


def print_workflow_preflight(recorder, box_index=None, *, map_context=None,
                             return_goals=None, confirmation_mode=None):
    """打印完整六箱原地掉头流程的扫描前确认摘要。"""
    from .core.configuration import validate_config
    mode = confirmation_mode or CONFIG["point_4_confirmation_mode"]
    validate_config(dict(CONFIG, point_4_confirmation_mode=mode),
                    return_points_required=return_goals is None)
    if terminal.active():
        return
    print("\n========== FirstAutoTestV8 运行确认 ==========")
    print(f"取货模式：{_mode_label(mode)}")
    print(f"箱位布局：{CONFIG['active_box_layout']}（三排两列）")
    print("执行箱数：六箱")
    localization_mode = map_context.frame if map_context is not None else CONFIG.get("localization_mode", "global_map")
    print(f"定位模式：{localization_mode}")
    if map_context is None or map_context.frame == "global_map":
        print("整批启动：命令行；本次不使用呼叫按钮、不建图、不切图、不删图")
    else:
        print(f"本批地图：{map_context.map_name}；扫描六箱接口沿用外层已准备地图")
    if localization_mode == "carriage_local":
        print(f"全局入口切换点：{CONFIG['carriage_local']['global_entry_pose']}")
    from .core.configuration import turnaround_return_pose
    print("流程：扫描后2直行29；交接收到OK后对齐车厢yaw；1～4箱2->16->17->18->20，5～6箱2->17->18->20")
    print("退出：1～4箱20->18->17->16->下一箱29/30；第5箱20->18->17->30；第6箱20->57")
    print(f"握手方向：发布 {CONFIG['pickup_status_topic']}；订阅 {CONFIG['navigation_status_topic']}；不限时等待")
    if map_context is None or map_context.frame == "global_map":
        for box in range(1, 7):
            pose = turnaround_return_pose(box, CONFIG)
            if box == 1:
                pose = (*pose[:2], 0.0)
            print(f"第{box}箱交接点ID={29 if box % 2 else 30} 全局(x,y,yaw)={pose}")
        print("首次扫描后2->29：目标yaw固定0rad；后续29/30使用配置yaw。")
    else:
        print("29/30路线仅支持全局地图")
    for name in ("approach", "loading_route2", "return", "final_return"):
        print(f"路线参数 {name}: {CONFIG['fixed_route_parameters'][name]}")
    print("箱位航向修正：%s" % (
        "启用" if CONFIG.get("turnaround_use_yaw_correction", True) else "禁用"
    ))
    print("扫描算法：%s" % CONFIG.get("carriage_detection_mode"))
    print(f"初始化/空载交接叉高：{CONFIG.get('turnaround_handoff_fork_height_m', 0.11) * 100:.0f}厘米；20点放货：{FORK_DOWN_HEIGHT * 100:.0f}厘米")
    print("师弟取货后保持货叉高度进库；前4箱在16点附近、第5箱在17点附近边走边升叉，到站后等待交接。")
    print("\n本次运行记录：")
def confirm_before_scan(recorder, box_index=None, **context):
    print_workflow_preflight(recorder, box_index=box_index, **context)
    prompt = ("回车开始扫描；输入 q 取消："
              if terminal.active() else "\n确认以上配置正确后按回车开始激光雷达扫描；输入 q/cancel 取消：\n")
    answer = input(prompt).strip().lower()
    if answer in {"q", "quit", "cancel"}:
        print("已取消，未执行货叉动作和激光雷达扫描。")
        return False
    return True


def _select_workflow_base_point_20(scan_point_20):
    """使用本次车厢扫描得到的POINT_20作为六箱布局基准。"""
    try:
        scan_point = tuple(float(value) for value in scan_point_20)
    except (TypeError, ValueError) as exc:
        raise ValueError("扫描POINT_20必须是包含x、y、yaw的三个数值") from exc
    if len(scan_point) != 3 or not all(math.isfinite(value) for value in scan_point):
        raise ValueError("扫描POINT_20必须是三个有限数值(x, y, yaw)")
    return scan_point


def _print_placement_points(tasks):
    """Show prepared map poses before confirmation and subsequent pickup corrections."""
    print("[进库点位] 地图坐标 (x, y, yaw)，单位 (m, m, rad)", flush=True)
    for task in tasks:
        print(f"[第{task.box_index}箱] 16={_format_pose_rad(task.point_16)}  "
              f"17={_format_pose_rad(task.point_17)}\n"
              f"         18={_format_pose_rad(task.point_18)}  "
              f"20={_format_pose_rad(task.point_20)}", flush=True)
    if terminal.concise():
        return
    base_point_20 = tasks[0].point_20
    terminal.detail(
        "本次六箱布局第1箱基准POINT_20："
        f"x={base_point_20[0]:.4f}, y={base_point_20[1]:.4f}, "
        f"yaw_rad={base_point_20[2]:.6f}, "
        f"yaw_deg={math.degrees(base_point_20[2]):.3f}"
    )
    terminal.detail("六箱计划POINT_20（相对第1箱局部前后/横向偏移）：")
    heading = base_point_20[2]
    for task in tasks:
        point_20 = task.point_20
        dx, dy = (point_20[j] - base_point_20[j] for j in (0, 1))
        forward = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = -dx * math.sin(heading) + dy * math.cos(heading)
        terminal.detail(
            f"第{task.box_index}箱：前后={forward:.4f}, 横向={lateral:.4f}；"
            f"POINT_20=(x={point_20[0]:.4f}, y={point_20[1]:.4f}, "
            f"yaw_rad={point_20[2]:.6f}, "
            f"yaw_deg={math.degrees(point_20[2]):.3f})"
        )


def run_selected_workflow(ws, tasks, box_index, scan_pose, timeout=3600.0,
                          recorder=None, carriage_yaw=None, placement_prepared=False,
                          map_context=None, return_goals=None, confirmation_mode=None, loading_safety=None, first_handoff_pose=None, exit_section_yaw=None, door_zone=None, start_box=1, start_stage='pickup'):
    """仅执行三排两列完整六箱原地掉头流程。"""
    from .core.configuration import validate_config
    validate_config(dict(CONFIG, point_4_confirmation_mode=(
        confirmation_mode or CONFIG["point_4_confirmation_mode"])),
        return_points_required=return_goals is None)
    if box_index != 0 or len(tasks) != 6:
        raise ValueError("原地掉头流程必须一次执行三排两列六箱")
    return run_turnaround_workflow(
        ws, tasks, start_pose=scan_pose, timeout=timeout, recorder=recorder,
        carriage_yaw=carriage_yaw, placement_prepared=placement_prepared,
        map_context=map_context, return_goals=return_goals,
        confirmation_mode=confirmation_mode,
        **({'first_handoff_pose': first_handoff_pose} if first_handoff_pose is not None else {}),
        **({'exit_section_yaw': exit_section_yaw} if exit_section_yaw is not None else {}),
        **({'loading_safety': loading_safety} if loading_safety is not None else {}),
        **({'door_zone': door_zone} if door_zone is not None else {}),
        **({'start_box': start_box} if type(start_box) is not int or start_box != 1 else {}),
        **({'start_stage': start_stage} if start_stage != 'pickup' else {}),
    )


def _dynamic_batch_config():
    """Return the batch configuration while accepting the legacy key."""
    value = CONFIG.get("dynamic_map_batch")
    if isinstance(value, dict):
        merged = dict(CONFIG.get("dynamic_single_box", {}) or {})
        merged.update(value)
        return merged
    return dict(CONFIG.get("dynamic_single_box", {}) or {})


def _parallel_mapping_yaw(current_yaw, carriage_yaw):
    """Choose the closest of the two equivalent carriage-axis headings."""
    candidates = [float(carriage_yaw), float(carriage_yaw) + math.pi,
                  float(carriage_yaw) - math.pi]
    target = min(candidates, key=lambda value: abs(
        (value - float(current_yaw) + math.pi) % (2.0 * math.pi) - math.pi
    ))
    return (target + math.pi) % (2.0 * math.pi) - math.pi


def _mapping_drive_url(ws, dynamic, websocket_url=None):
    from urllib.parse import urlsplit, urlunsplit
    if dynamic.get("drive_url"):
        return dynamic["drive_url"]
    source = websocket_url or getattr(ws, "url", None)
    if not source:
        raise ValueError("建图缺少控制器地址，不能确定1202目标")
    parsed = urlsplit(source)
    host = parsed.hostname
    if not host:
        raise ValueError("建图控制器地址无效")
    if ":" in host:
        host = "[" + host + "]"
    return urlunsplit((parsed.scheme, host + ":1202", "", "", ""))


def _pre_align_dynamic_mapping_start(ws, dynamic, recorder=None, *, websocket_url=None):
    """Fit the carriage axis at S and align the chassis before buildAMap."""
    ensure_fork_lowered_before_scan(ws)
    pose = read_car_pose_from_ws(ws, context="动态建图预对齐起始位姿")
    scan_result = scan_carriage(ws)
    carriage_yaw = float(scan_result.carriage_angle)
    current_yaw = float(pose["yaw"])
    # The carriage long axis is unoriented: yaw and yaw+pi are equivalent.
    target_yaw = _parallel_mapping_yaw(current_yaw, carriage_yaw)
    yaw_error = (target_yaw - current_yaw + math.pi) % (2.0 * math.pi) - math.pi
    print(
        "[动态建图] 车厢方向预对齐：当前yaw=%.3f°，拟合车厢轴=%.3f°，"
        "目标yaw=%.3f°，误差=%.3f°" % (
            math.degrees(current_yaw), math.degrees(carriage_yaw),
            math.degrees(target_yaw), math.degrees(yaw_error),
        ), flush=True,
    )
    if abs(yaw_error) > math.radians(float(
            dynamic.get("mapping_pre_align_yaw_tolerance_deg", 1.0))):
        from .route_control import rotate_in_place_to_yaw
        rotate_in_place_to_yaw(
            ws, target_yaw=math.degrees(target_yaw),
            timeout=float(dynamic.get("mapping_pre_align_timeout_s", 120.0)),
            drive_url=_mapping_drive_url(ws, dynamic, websocket_url),
        )
    aligned = read_car_pose_from_ws(ws, context="动态建图预对齐完成位姿")
    print(
        "[动态建图] 车厢方向已对齐，后续S/A/C使用轮式位姿及行驶纠偏；"
        "全局恢复位姿=(%.4f, %.4f, %.3f°)" % (
            float(aligned["x"]), float(aligned["y"]),
            math.degrees(float(aligned["yaw"])),
        ), flush=True,
    )
    if recorder is not None:
        recorder.record_event(
            "mapping_pre_aligned", phase="dynamic_map_batch",
            carriage_yaw=carriage_yaw, current_yaw=current_yaw,
            target_yaw=target_yaw, aligned_pose=dict(aligned),
        )
    return float(aligned["x"]), float(aligned["y"]), float(aligned["yaw"])


def _dynamic_route_executor(ws, recorder, timeout, *, websocket_url=None):
    """Build callbacks for the three global-map mapping legs."""
    from . import workflow as workflow_module
    from .route_control import (
        build_route, send_backward_navigation, send_navigation,
        wait_for_navigation, set_dynamic_mapping_parameters,
    )
    dynamic = _dynamic_batch_config()
    control_mode = str(dynamic.get("mapping_control_mode", "wall_distance")).lower()
    if control_mode == "wall_distance":
        dynamic["drive_url"] = _mapping_drive_url(ws, dynamic, websocket_url)
        if websocket_url and not dynamic.get("ros_scan_websocket_url"):
            dynamic["ros_scan_websocket_url"] = websocket_url
        controller = WheelMappingController(
            ws, dynamic, recorder=recorder, scan_url=websocket_url,
        )
        def forward(points, phase):
            return controller.run_segment(phase, direction=1)

        def backward(points, phase):
            return controller.run_segment(phase, direction=-1)

        return forward, backward

    def forward(points, phase):
        mode = control_mode
        if mode == "navigation":
            response = send_navigation(
                ws, points, speed=float(_dynamic_batch_config().get("mapping_speed_m_s", 0.5)),
                timeout=timeout,
            )
            print("[建图导航] phase=%s navigation响应=%s" % (phase, response), flush=True)
            wait_for_navigation(ws, points[-1], timeout=timeout)
            return
        if mode != "table":
            raise ValueError("mapping_control_mode必须是wall_distance、navigation或table")
        set_dynamic_mapping_parameters(
            ws, speed=float(_dynamic_batch_config().get("mapping_speed_m_s", 0.5)),
        )
        nodes = [(index, tuple(point), ROUTE_STRAIGHT)
                 for index, point in enumerate(points, start=1)]
        route = build_route(nodes, fork_height=FORK_HEIGHT, verbose=False)
        workflow_module._execute_route(
            ws, route, timeout, "no_radar", False, False,
            phase=phase, route_name=phase, recorder=recorder,
        )

    def backward(points, phase):
        send_backward_navigation(
            ws, points, speed=float(_dynamic_batch_config().get("mapping_speed_m_s", 0.5)),
            timeout=timeout,
        )
        workflow_module.wait_for_route_stop(ws, timeout, "no_radar", False, False)

    return forward, backward


def _run_dynamic_map_batch(ws, recorder, *, stage="full", session_path=None,
                           websocket_url=None, mapping_confirm_segments=False):
    """Run one explicit batch stage; all stages are safe to invoke separately."""
    from .core.configuration import validate_config

    validation_config = dict(CONFIG)
    validation_config["workflow_mode"] = "dynamic_map_batch"
    validate_config(validation_config)
    dynamic = _dynamic_batch_config()
    if mapping_confirm_segments:
        dynamic["mapping_confirm_segments"] = True
    if stage == "wall-test":
        control = dynamic.get("wall_distance_control", {}) or {}
        sample_count = int(control.get("diagnostic_samples", 10))
        values = wall_test(
            ws, dynamic, samples=sample_count, websocket_url=websocket_url,
        )
        recorder.record_event(
            "mapping_wall_test", phase="mapping_wall",
            samples=len(values), min_distance=min(values), max_distance=max(values),
            mean_distance=sum(values) / len(values),
        )
        return values
    if not session_path:
        session_path = "/tmp/dynamic_box_session.json"
    map_client = make_map_client(ws, dynamic, websocket_url=websocket_url, timeout=TABLE_TIMEOUT)
    if stage == "create-map" or not Path(session_path).exists():
        machine = DynamicMapBatchWorkflow(ws, map_client=map_client, config={
            "dynamic_single_box": dynamic,
        })
    else:
        machine = DynamicMapBatchWorkflow.from_session(
            ws, session_path, map_client=map_client,
            config={"dynamic_single_box": dynamic},
        )
        if machine.context.state == DynamicSingleBoxState.FAILED and bool(
                dynamic.get("block_after_cleanup_failure", True)):
            raise RuntimeError(
                "session处于FAILED，已阻止自动开始下一批；请人工确认地图和现场状态"
            )
    timeout = float(dynamic.get("mapping_route_timeout_s", dynamic.get("route_timeout_s", ROUTE_TIMEOUT)))
    forward, backward = _dynamic_route_executor(
        ws, recorder, timeout, websocket_url=websocket_url,
    )
    points = dynamic.get("mapping_points", {}) or {}
    wall_targets = dynamic.get("wall_distance_targets_m", {}) or {}
    wall_control = dynamic.get("wall_distance_control", {}) or {}
    print(
        "动态六箱批次：stage=%s，全局地图=%s，临时地图=%s，"
        "轮式模式：S为本次起点，S→A只用实时墙距到%s m，A→S按初始墙距退回，"
        "S→C继续倒车%s m，C→S返回；"
        "测距2D雷达=%s，前墙筛选=%s，速度正向/倒车/上限=%s/%s/%s m/s，旧直线开关=%s；"
        "地图维度=%s，临时图使用保存时定位位姿，取货模式=%s"
        % (
            stage, machine.context.global_map_name or dynamic.get("global_map_name") or "启动时读取",
            machine.context.temp_map_name or "建图后生成",
            wall_targets.get("A"), (dynamic.get("wheel_mapping", {}) or {}).get("exit_past_start_m", 2.7),
            dynamic.get("wall_distance_laser_frame", "未指定"),
            wall_control.get("front_wall_selector", "sector_line"),
            wall_control.get("speed_forward_m_s"),
            wall_control.get("speed_backward_m_s"),
            wall_control.get("max_speed_m_s"),
            wall_control.get("straight_line_mode", True),
            dynamic.get("map_dimension", "2d"), dynamic.get("pickup_mode", "manual"),
        ),
        flush=True,
    )

    def persist():
        machine.save_session(session_path)
        print(f"动态地图 session：{session_path}", flush=True)

    try:
        if stage in ("create-map", "full") and machine.context.state == DynamicSingleBoxState.GLOBAL_READY:
            status = get_agv_status(ws)
            if status.get("inbuildmap") or status.get("statuCode") in (5,"5"):
                raise RuntimeError("已有建图正在进行，不能重新预对齐或开启建图")
            pose = read_car_pose_from_ws(ws, context="动态批次建图开始S")
            global_start = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
            if bool(dynamic.get("mapping_pre_align_enabled", True)):
                machine.mapping_preflight(recorder=recorder, require_clean_timeout=True)
                global_start = _pre_align_dynamic_mapping_start(
                    ws, dynamic, recorder=recorder, websocket_url=websocket_url,
                )
            machine.create_map(
                global_start_pose=global_start,
                global_map_name=dynamic.get("global_map_name"),
                execute_forward=forward, execute_backward=backward,
                recorder=recorder,
            )
            persist()
            if stage == "create-map":
                return machine.context
        if stage == "switch-map":
            machine.switch_map(recorder=recorder)
            persist()
            return machine.context
        if stage in ("run-six", "full"):
            if machine.context.state == DynamicSingleBoxState.MAP_SAVED:
                machine.switch_map(recorder=recorder)
            if machine.context.state != DynamicSingleBoxState.LOCALIZED:
                raise RuntimeError("run-six要求当前已确认在临时地图并完成initPos")

            def scan_once():
                ensure_fork_lowered_before_scan(ws)
                result = _scan_six_for_preview(ws)
                _print_scan_result(result)
                return result

            def execute_six(scan_result, context):
                if scan_result is None:
                    raise RuntimeError("本进程没有可复用的车厢扫描结果，请重新执行run-six")
                context.local_work_start_pose = scan_result.scan_pose
                confirmation_mode = (
                    "camera_turnaround"
                    if str(dynamic.get("pickup_mode", "manual")).lower() == "camera"
                    else "manual_turnaround"
                )
                tasks = prepare_placement_tasks(scan_result, confirmation_mode=confirmation_mode,
                                                diagnostics=runtime.carriage_model_diagnostics)
                _print_six_clearances(scan_result, tasks, live=True)
                _print_placement_points(tasks)
                return run_turnaround_workflow(
                    ws, tasks, start_pose=scan_result.scan_pose,
                    timeout=ROUTE_TIMEOUT, recorder=recorder,
                    carriage_yaw=planning_yaw(scan_result, CONFIG, runtime.carriage_model_diagnostics),
                    dynamic_batch=True,
                    confirmation_mode=confirmation_mode, placement_prepared=True,
                )

            machine.run_six(scan_carriage=scan_once, execute_six=execute_six, recorder=recorder)
            persist()
            if stage == "run-six":
                return machine.context
        if stage in ("restore-global", "full"):
            if machine.context.state not in (
                DynamicSingleBoxState.BOX_EXITED,
                DynamicSingleBoxState.CARRIAGE_SCANNED,
            ):
                raise RuntimeError("restore-global要求六箱流程已结束")
            if machine.context.boxes_completed < 6:
                raise RuntimeError("restore-global要求六箱均已完成并返回动态点2")
            # 第六箱返回动态点2后，显式核对并在必要时恢复建图开始航向。
            current_pose = read_car_pose_from_ws(ws, context="恢复全局图前航向")
            target_yaw = float(machine.context.local_work_start_pose[2]
                               if machine.is_3d and machine.context.local_work_start_pose
                               else machine.context.start_yaw)
            yaw_error = (float(current_pose["yaw"]) - target_yaw + math.pi) % (2 * math.pi) - math.pi
            if abs(yaw_error) > math.radians(1.0):
                from .route_control import rotate_in_place_to_yaw
                rotate_in_place_to_yaw(ws, math.degrees(target_yaw))
            print("全局地图恢复前建图起始yaw已确认：%.6f rad" % target_yaw, flush=True)
            machine.switch_to_global(recorder=recorder)
            persist()
            if stage == "restore-global":
                return machine.context
        if stage in ("delete-map", "full"):
            if machine.context.state != DynamicSingleBoxState.GLOBAL_MAP_RESTORED:
                raise RuntimeError("删除临时地图前必须确认全局地图已恢复")
            machine.delete_temp_map(recorder=recorder)
            machine._transition(DynamicSingleBoxState.COMPLETED)
            persist()
            return machine.context
        raise ValueError(f"不支持的动态地图阶段：{stage}")
    except BaseException as exc:
        machine.context.last_error = str(exc) or type(exc).__name__
        machine._transition(DynamicSingleBoxState.FAILED)
        machine.recover(recorder=recorder)
        persist()
        raise


def _run_dynamic_single_box(ws, recorder):
    """执行一次动态车厢地图单箱闭环。"""
    from . import workflow as workflow_module
    from .route_control import build_route

    dynamic = CONFIG.get("dynamic_single_box", {}) or {}
    route_in = configured_route_points("mapping_route_in")
    route_out = configured_route_points("mapping_route_out")
    if not route_in or not route_out:
        raise ValueError(
            "dynamic_single_box.mapping_route_in和mapping_route_out必须填写全局地图路线"
        )
    start = read_car_pose_from_ws(ws, context="动态单箱建图开始")
    global_start_pose = (float(start["x"]), float(start["y"]), float(start["yaw"]))
    timeout = float(dynamic.get("route_timeout_s", ROUTE_TIMEOUT))
    map_client = MapClient(ws, timeout=TABLE_TIMEOUT)
    machine = DynamicSingleBoxWorkflow(
        ws, map_client=map_client, config=CONFIG, 
    )

    def execute_mapping_route(points, phase):
        if not points:
            raise ValueError(f"{phase}路线为空")
        # 建图开始位置由当前实测位姿作为动态起点，随后跟随配置的全局点位。
        nodes = list(points)
        if phase == "mapping_route_in":
            nodes.insert(0, (2, global_start_pose, ROUTE_LINE_CURVE))
        elif phase == "mapping_route_out":
            # 出图路线必须回到建图起点；配置可显式包含该点，也可由入口自动补上。
            last_pose = tuple(float(value) for value in nodes[-1][1])
            if any(
                abs(last_pose[index] - global_start_pose[index]) > 1e-6
                for index in range(3)
            ):
                nodes.append((2, global_start_pose, ROUTE_STRAIGHT))
        route = build_route(nodes, fork_height=FORK_HEIGHT, verbose=False)
        workflow_module._execute_route(
            ws, route, timeout, "no_radar", False, False,
            phase=phase, route_name=phase, recorder=recorder,
        )

    if recorder is not None:
        recorder.start_total()
    result = machine.run(
        global_start_pose=global_start_pose,
        global_map_name=dynamic.get("global_map_name"),
        mapping_route_in=route_in,
        mapping_route_out=route_out,
        execute_route=execute_mapping_route,
        scan_carriage=lambda: scan_carriage(ws),
        execute_box=lambda scan_result, context: execute_single_box(
            ws, scan_result, context, recorder=recorder,
        ),
        recorder=recorder,
    )
    if recorder is not None:
        recorder.finish_total()
    print(
        "动态单箱流程完成：全局地图=%s，临时地图=%s，状态=%s"
        % (result.global_map_name, result.temp_map_name, result.state.value),
        flush=True,
    )
    return result


def scan_and_execute_six(ws, *, map_context, return_goals, confirmation_mode,
                         recorder, timeout=3600.0, on_scan_start=None,
                         on_scan_finished=None, scan_confirmed=False, reuse_cached_scan=None):
    """复用业务入口：外层持有连接/ROS/日志，本文仅扫描一次并执行六箱。

    return_goals已在目标地图中生成；本函数不转换坐标、不改CONFIG、不管理地图。
    未来按钮调度器须先完成接单/建图/定位，再传入绑定本批锚点的上下文。
    """
    from .core.six_box import SixBoxMapContext, SixBoxReturnGoals, six_box_batch_guard
    from .core.configuration import validate_config
    if not isinstance(map_context, SixBoxMapContext):
        raise ValueError("六箱业务缺少地图上下文")
    if not isinstance(return_goals, SixBoxReturnGoals) or return_goals.context != map_context:
        raise ValueError("退回目标与本批地图上下文不一致")
    validate_config(dict(CONFIG, point_4_confirmation_mode=confirmation_mode),
                    return_points_required=False)
    with six_box_batch_guard():
        from .core.resume_state import (
            default_last_scan_path, load_last_scan, save_last_scan,
            prompt_scan_or_reuse, prompt_start_plan,
        )
        from .control import fork_motion as _fm_resume
        box_index = 0
        last_scan_path = default_last_scan_path()
        cached_scan = load_last_scan(
            last_scan_path, expected_map_name=map_context.map_name, expected_frame=map_context.frame)
        reused_scan = False
        if reuse_cached_scan is True and cached_scan is not None:
            reused_scan = True
            print(f"[续跑] 复用上次车厢扫描（{cached_scan['saved_at']}，地图 {cached_scan['map_name']}），跳过重新扫描。", flush=True)
        elif reuse_cached_scan is None and not scan_confirmed and cached_scan is not None:
            reused_scan = (prompt_scan_or_reuse(cached_scan) == "reuse")
        if reused_scan:
            tasks = cached_scan['tasks']
            door_zone = cached_scan['door_zone']
            scan_pose_for_run = cached_scan['scan_pose']
            carriage_yaw_for_run = cached_scan['carriage_yaw']
            scan_source = f"复用上次扫描（{cached_scan['saved_at']}）"
            if door_zone is not None:
                geometry = door_zone.describe()
                recorder.record_event('loading_safety_door_geometry', phase='scan',
                                      map_name=map_context.map_name, scan_source=scan_source, **geometry)
            recorder.record_event('carriage_scan_reused', phase='scan',
                                  map_name=map_context.map_name, saved_at=cached_scan['saved_at'])
            recorder.stop_phase = "扫描后确认"
            _print_placement_points(tasks)
        else:
            if not scan_confirmed and not confirm_before_scan(recorder, box_index=box_index, map_context=map_context,
                                       return_goals=return_goals, confirmation_mode=confirmation_mode):
                recorder.record_event("six_box_cancelled", phase="scan")
                return None
            if on_scan_start is not None:
                on_scan_start()
            ensure_fork_at_handoff_before_scan(ws)
            recorder.stop_phase = "扫描"
            print("[扫描] 开始", flush=True)
            terminal.reset_warnings()
            try:
                with six_scan_extrinsics(CONFIG, map_context.frame):
                    scan_result = _scan_six_for_preview(ws)
            except Exception as exc:
                print(f"[扫描] 失败｜{exc}", flush=True)
                raise
            recorder.stop_phase = "扫描后确认"
            if on_scan_finished is not None:
                on_scan_finished()
            if map_context.frame == "global_map":
                from dataclasses import replace
                from .core.wall_anchor import point_at_wall_distances, wall_distances
                base = CONFIG["point20_base"]
                xy = point_at_wall_distances(scan_result.wall_reference,
                                            base["前后偏移"], base["横向偏移"])
                scan_result = replace(scan_result, point_20=(*xy, scan_result.point_20[2]))
                if runtime.carriage_model_diagnostics is not None:
                    runtime.carriage_model_diagnostics = dict(runtime.carriage_model_diagnostics,
                        wall_anchored_base={"point_20": scan_result.point_20,
                            "wall_reference": scan_result.wall_reference,
                            "actual_distances_m": wall_distances(scan_result.wall_reference, xy)})
            tasks = prepare_placement_tasks(
                scan_result, confirmation_mode=confirmation_mode,
                diagnostics=runtime.carriage_model_diagnostics,
                wall_anchored=(map_context.frame == "global_map"))
            from .core.box_geometry import layout_algorithm
            if layout_algorithm(CONFIG) == 2:
                from dataclasses import replace
                scan_result = replace(scan_result, point_20=tasks[0].point_20)
            _print_scan_result(scan_result)
            from .core.loading_safety import LoadingSafetyConfig, LoadingSafetyError
            from .core.door_zone import DoorZone
            safety_cfg = LoadingSafetyConfig.load(CONFIG)
            try:
                door_zone = DoorZone.from_scan(scan_result, safety_cfg)
            except LoadingSafetyError as exc:
                if (safety_cfg.suspended_enabled or safety_cfg.person_detection_enabled
                        or CONFIG.get('laser_switch_at_dynamic_point2') or CONFIG.get('door_speed', {}).get('enabled')):
                    raise
                door_zone = None
                print(f'[门口] 坐标不可用: {exc}', flush=True)
            if door_zone is not None:
                geometry = door_zone.describe()
                terminal.detail(f"[门口] 地图={map_context.map_name}｜来源=全局开局扫描｜左角 {terminal.pose_xy(geometry['door_left'])}"
                      f"｜右角 {terminal.pose_xy(geometry['door_right'])}", flush=True)
                terminal.detail(f"[门口] 区域四角={geometry['corners']} 门内={door_zone.inside:.2f}m 门外={door_zone.outside:.2f}m",
                                flush=True)
                recorder.record_event('loading_safety_door_geometry', phase='scan',
                                      map_name=map_context.map_name, scan_source="全局开局扫描", **geometry)
            recorder.record_scan(
                scan_result.point_20, scan_result.carriage_length,
                scan_result.carriage_width, scan_result.carriage_angle,
                scan_result.scan_pose,
            )
            if runtime.carriage_model_diagnostics is not None:
                recorder.record_event(
                    "carriage_model_fit", phase="scan",
                    **runtime.carriage_model_diagnostics,
                )
            scan_pose_for_run = scan_result.scan_pose
            carriage_yaw_for_run = planning_yaw(scan_result, CONFIG, runtime.carriage_model_diagnostics)
            scan_source = "本次扫描"
            try:
                save_last_scan(
                    last_scan_path,
                    map_name=map_context.map_name,
                    frame=map_context.frame,
                    scan_pose=scan_pose_for_run,
                    carriage_yaw=carriage_yaw_for_run,
                    tasks=tasks,
                    door_zone=door_zone,
                )
            except Exception as exc:
                print(f'[续跑] 保存最近扫描缓存失败（不影响本次运行）：{exc}', flush=True)
            _print_six_clearances(scan_result, tasks, live=True)
            _print_placement_points(tasks)
        start_box, start_stage = prompt_start_plan(
            ws, tasks, carriage_yaw_for_run,
            scan_source=scan_source,
            read_pose_fn=_fm_resume.read_pose,
            read_height_fn=_fm_resume.read_height,
        )
        # 完整六箱流程的总时长从确认键返回这一刻开始；扫描和等待确认不计入。
        recorder.stop_phase = "六箱执行"
        recorder.start_total()
        result = run_selected_workflow(
            ws, tasks, box_index, scan_pose_for_run, timeout=timeout,
            recorder=recorder, carriage_yaw=carriage_yaw_for_run,
            placement_prepared=True, map_context=map_context,
            return_goals=return_goals, confirmation_mode=confirmation_mode, door_zone=door_zone,
            **({'start_box': start_box} if type(start_box) is not int or start_box != 1 else {}),
            **({'start_stage': start_stage} if start_stage != 'pickup' else {}),
        )
        return result


def _run(websocket_url, *, stage=None, session_path=None, mapping_confirm_segments=False):
    from .core.six_box import six_box_batch_guard
    from DynamicMapping3D.locking import RunLock
    # Same order as the integrated batch; nested mapping calls are reentrant.
    formal = not stage and CONFIG.get('workflow_mode', 'six_box') == 'six_box'
    with terminal.six_box_console(formal, CONFIG.get('terminal_log_level', 'core'), quiet_scan=True), six_box_batch_guard(), RunLock(websocket_url):
        if formal:
            safety = CONFIG.get('loading_safety', {})
            states = '｜'.join(f"{label}：{'开启' if safety.get(key) else '关闭'}" for label, key in (
                ('货箱', 'cargo_enabled'), ('悬空', 'suspended_enabled'), ('视觉', 'person_detection_enabled')))
            map_label = '局部图' if CONFIG['batch_start']['use_local_map'] else '全局图'
            print(f"[启动] {map_label}六箱｜取货：{_mode_label(CONFIG.get('point_4_confirmation_mode'))}｜{states}",
                  flush=True)
        from contextlib import nullcontext
        from .core.operator_pause import OperatorPause
        control = OperatorPause(websocket_url, CONFIG) if formal else nullcontext()
        with control as operator:
            if operator is not None:
                operator.initialize()
            return _run_unlocked(websocket_url, stage=stage, session_path=session_path,
                                 mapping_confirm_segments=mapping_confirm_segments)


def _run_unlocked(websocket_url, *, stage=None, session_path=None, mapping_confirm_segments=False):
    from .core.operator_pause import current as operator_pause
    from .core.manual_recovery import ExternalPickupCancelled, RecoveryCancelled
    recorder = RunRecorder(CONFIG.get("log_dir"))
    operator = operator_pause()
    from .core.stop_diagnostics import StopReporter
    stop_reporter = StopReporter(recorder) if terminal.active() else None
    ws = None
    try:
        # 在连接/运动前校验六箱退回坐标、握手方向和运动参数。
        from .core.configuration import validate_config
        validate_config(CONFIG, experimental=bool(stage))
        if stop_reporter is not None:
            stop_reporter.start()
        from .scan_backend import preflight as scan_backend_preflight
        if stage is None or stage in ('create-map', 'run-six', 'full'):
            scan_backend_preflight(CONFIG)
        if stage is None and CONFIG.get('batch_start', {}).get('use_local_map', False):
            from .local_map_batch import run_local_batch
            result=run_local_batch(websocket_url,recorder,mapping_confirm_segments=mapping_confirm_segments)
            recorder.finish('completed')
            return result
        ws = websocket.create_connection(websocket_url, timeout=TABLE_TIMEOUT)
        runtime.websocket_connection = ws
        workflow_mode = str(CONFIG.get("workflow_mode", "six_box"))
        if workflow_mode in ("dynamic_single_box", "dynamic_map_batch") or stage:
            if stage:
                _run_dynamic_map_batch(
                    ws, recorder, stage=stage, session_path=session_path,
                    websocket_url=websocket_url,
                    mapping_confirm_segments=mapping_confirm_segments,
                )
                recorder.finish("completed")
                return
            if workflow_mode == "dynamic_map_batch":
                _run_dynamic_map_batch(
                    ws, recorder, stage="full",
                    session_path=session_path or "/tmp/dynamic_box_session.json",
                    websocket_url=websocket_url,
                    mapping_confirm_segments=mapping_confirm_segments,
                )
                recorder.finish("completed")
                return
            command = input("\n回车开始动态建图单箱流程；输入 r 返回车库56点：\n").strip()
            garage_command = str(CONFIG.get("garage_return_command", "return_garage"))
            if command.lower() in ("r", garage_command.lower()):
                run_garage_return_workflow(ws, timeout=3600.0, recorder=recorder)
                recorder.finish("completed")
                return
            _run_dynamic_single_box(ws, recorder)
            recorder.finish("completed")
            return
        from .core.resume_state import default_last_scan_path, load_last_scan
        pre_status = get_agv_status(ws)
        pre_map = (pre_status.get('pos') or {}).get('mapname')
        cached_preview = load_last_scan(
            default_last_scan_path(), expected_map_name=pre_map, expected_frame='global_map')
        if cached_preview is not None:
            prompt_text = (
                f"\n检测到上次车厢扫描（{cached_preview['saved_at']}，地图 {cached_preview['map_name']}）：\n"
                "回车=重新扫描并执行六箱；c=复用上次扫描直接续跑；r=回到56点后自动扫描；q=退出：\n"
            )
        else:
            prompt_text = "\n回车开始扫描并执行六箱原地掉头；r 回到56点后自动扫描；q 退出：\n"
        command = input(prompt_text).strip()
        if command.lower() == "q":
            raise RecoveryCancelled("扫描前取消")
        reuse_cached_scan = (command.lower() == "c" and cached_preview is not None)
        garage_command = str(CONFIG.get("garage_return_command", "return_garage"))
        returned_to_56 = (not reuse_cached_scan) and command.lower() in ("r", garage_command.lower())
        if returned_to_56:
            recorder.stop_phase = "回库"
            run_garage_return_workflow(ws, timeout=3600.0, recorder=recorder)
        recorder.stop_phase = "扫描前检查"
        from .core.six_box import SixBoxMapContext, SixBoxReturnGoals
        initial_status = get_agv_status(ws)
        initial_map = (initial_status.get('pos') or {}).get('mapname')
        from DynamicMapping3D.session import is_local_map_name
        if (not initial_map or is_local_map_name(initial_map)
                or initial_status.get('statuCode') not in (2,6,'2','6')):
            raise RuntimeError('global six-box mode requires localization on an original global map')
        map_context = SixBoxMapContext(map_name=initial_map)
        return_goals = SixBoxReturnGoals.from_global_config(CONFIG, map_context)
        result = scan_and_execute_six(
            ws, map_context=map_context, return_goals=return_goals,
            confirmation_mode=CONFIG["point_4_confirmation_mode"], recorder=recorder,
            on_scan_start=lambda: (None if CONFIG.get('loading_safety', {}).get('cargo_enabled', False)
                                   else roi_telemetry.start(websocket_url)),
            on_scan_finished=roi_telemetry.finish_scan,
            scan_confirmed=returned_to_56,
            reuse_cached_scan=reuse_cached_scan,
        )
        if result is None:
            recorder.finish("cancelled")
            return None
        recorder.finish("completed")
        roi_telemetry.close(success=True)
        return result
    except ExternalPickupCancelled as exc:
        print(f'[六箱取消] {exc}', flush=True)
        recorder.finish_total(status="cancelled")
        recorder.record_event('external_pickup_cancelled', phase='pickup_wait', message=str(exc))
        recorder.finish("cancelled")
        return None
    except RecoveryCancelled as exc:
        print(f'[六箱取消] {exc}', flush=True)
        recorder.finish_total(status="cancelled")
        recorder.finish("cancelled")
        return None
    except KeyboardInterrupt as exc:
        recorder.finish_total(status="interrupted")
        recorder.record_exception(exc, phase="main")
        recorder.finish("interrupted")
        raise
    except Exception as exc:
        failed_scan = runtime.carriage_model_diagnostics
        if (
            isinstance(failed_scan, dict)
            and failed_scan.get("corner_quality") == "BAD"
        ):
            recorder.record_event(
                "carriage_model_fit", phase="scan", status="failed",
                message=str(exc), **failed_scan,
            )
        recorder.finish_total(status="failed")
        recorder.record_exception(exc, phase="main")
        recorder.finish("failed")
        raise
    finally:
        roi_telemetry.close()
        if stop_reporter is not None:
            stop_reporter.close()
        if operator is not None:
            for action in operator.events:
                recorder.record_event('operator_pause', phase='six_box', **action)
            operator.events.clear()
        try:
            recorder.export_route_report()
        except Exception as report_exc:
            print(f"警告：路线参数耗时报告生成失败，不影响主日志：{report_exc}")
        recorder.close()



def main(argv=None):
    """按模式初始化运行时并执行一次完整的 AGV 流程。

    ``manual_turnaround`` 不创建 ROS 节点；平地 fixed_model 使用 TABLE
    0x100 位姿及控制器二维雷达外参，不读取底盘姿态。
    """
    args = sys.argv[1:] if argv is None else list(argv)
    parser = argparse.ArgumentParser(description="FirstAutoTestV8")
    parser.add_argument("websocket_url", nargs="?", default="ws://192.168.31.7:6060")
    parser.add_argument("--stage", choices=("wall-test", "create-map", "switch-map", "run-six", "restore-global", "delete-map", "full"))
    parser.add_argument("--session", dest="session_path", default="/tmp/dynamic_box_session.json")
    parser.add_argument("--mapping-confirm-segments", action="store_true",
                        help="建图每段停车后按回车继续；Ctrl+C取消并恢复地图")
    parsed = parser.parse_args(args)
    websocket_url = parsed.websocket_url
    if parsed.mapping_confirm_segments:
        if parsed.stage not in ("create-map", "full") and not (
            parsed.stage is None and (str(CONFIG.get("workflow_mode")) == "dynamic_map_batch" or CONFIG.get('batch_start',{}).get('use_local_map',False))
        ):
            parser.error("--mapping-confirm-segments仅用于create-map/full建图")
    from .core.configuration import validate_config
    validate_config(CONFIG, experimental=bool(parsed.stage))
    manual_turnaround = (
        str(CONFIG.get("point_4_confirmation_mode", "manual_turnaround"))
        == "manual_turnaround"
    )
    dynamic_camera = (
        (str(CONFIG.get("workflow_mode", "six_box")) in ("dynamic_single_box", "dynamic_map_batch") or parsed.stage)
        and str(_dynamic_batch_config().get("pickup_mode", "manual"))
        == "camera"
    )
    manual_turnaround = manual_turnaround and not dynamic_camera
    mode = str(CONFIG.get("carriage_detection_mode", "legacy_corners"))
    model_config = _required_model_config() if mode != "legacy_corners" else None
    show_startup_details = (bool(parsed.stage) or CONFIG.get('workflow_mode', 'six_box') != 'six_box'
                            or str(CONFIG.get('terminal_log_level', 'core')).strip().lower() == 'debug')
    if show_startup_details and mode in ("fixed_model", "fixed_model_slope"):
        dynamic_mapping = bool(parsed.stage) or str(
            CONFIG.get("workflow_mode", "six_box")
        ) in ("dynamic_single_box", "dynamic_map_batch")
        dynamic_pose_text = (
            "建图阶段=轮式0x60+车厢内墙距+行驶纠偏（不读TABLE 0x100）"
            if dynamic_mapping and str(_dynamic_batch_config().get(
                "mapping_control_mode", "wall_distance"
            )).lower() == "wall_distance" else
            "地图位姿=TABLE 0x100"
        )
        print(
            f"启动配置：carriage_detection_mode={mode}，"
            f"车厢内壁={model_config['length_m']:.3f} x "
            f"{model_config['width_m']:.3f} m；{dynamic_pose_text}，"
            f"laserOffset=控制器，"
            f"姿态={'实时posture' if mode == 'fixed_model_slope' else '平地固定0°'}",
            flush=True,
        )
    elif show_startup_details:
        print("启动配置：carriage_detection_mode=legacy_corners", flush=True)
    runtime.navigation_status_experimental = bool(parsed.stage) or str(
        CONFIG.get("workflow_mode", "six_box")
    ) in ("dynamic_single_box", "dynamic_map_batch")
    runtime.finish_navigation_handshake()
    rclpy = None
    ros_initialized = False
    if not manual_turnaround and not parsed.stage:
        import rclpy as _rclpy
        from std_msgs.msg import String

        rclpy = _rclpy
        rclpy.init()
        ros_initialized = True
        runtime.ros_node = rclpy.create_node("navigation_control_node")
        runtime.laser_publisher = runtime.ros_node.create_publisher(
            String, (CONFIG["navigation_status_topic"]
                     if runtime.navigation_status_experimental else CONFIG["pickup_status_topic"]), 10
        )
        runtime.camera_subscription = None
        if dynamic_camera:
            runtime.camera_subscription = runtime.ros_node.create_subscription(
                String, CONFIG["camera_pose_topic"], handle_camera_pose_message, 10
            )
        runtime.navigation_status_subscription = runtime.ros_node.create_subscription(
            String, CONFIG["navigation_status_topic"],
            handle_navigation_status_message, 10,
        )
        runtime.pickup_peer_state_subscription = None
        runtime.clear_pickup_peer_state()
        if not runtime.navigation_status_experimental:
            peer_state_topic = str(CONFIG.get("pickup_peer_state_topic", "/nav6/state") or "").strip()
            if peer_state_topic:
                runtime.pickup_peer_state_subscription = runtime.ros_node.create_subscription(
                    String, peer_state_topic, handle_pickup_peer_state_message, 1,
                )
        print(
            "取货握手：发布 %s；订阅 %s（仅窗口内外部小写ok允许继续）"
            % (CONFIG["navigation_status_topic"] if runtime.navigation_status_experimental
               else CONFIG["pickup_status_topic"], CONFIG["navigation_status_topic"]), flush=True,
        )
        if not runtime.navigation_status_experimental:
            peer_timeout = float(CONFIG.get("pickup_peer_discovery_timeout_s", 2.0))
            peer_max_age = float(CONFIG.get("pickup_peer_state_max_age_s", 3.0))
            ready, reason, peer_warnings = runtime.wait_for_pickup_peer_ready(
                timeout_s=peer_timeout,
                pickup_topic=CONFIG["pickup_status_topic"],
                navigation_topic=CONFIG["navigation_status_topic"],
                state_topic=CONFIG.get("pickup_peer_state_topic", "/nav6/state"),
                state_max_age_s=peer_max_age,
                require_idle=True,
                box_index=1,
            )
            for warn in peer_warnings:
                print(f"[取货握手][提示] {warn}", flush=True)
            if not ready:
                print(f"[取货握手][阻断] 启动预检未通过：{reason}", flush=True)
                print("[取货握手][阻断] 请先启动师弟 nav6_node 并确认就绪后再重新启动本程序（未扫描、未发车、未发 ok）。", flush=True)
                if runtime.ros_node is not None:
                    runtime.ros_node.destroy_node()
                    runtime.ros_node = None
                runtime.laser_publisher = None
                runtime.navigation_status_subscription = None
                runtime.pickup_peer_state_subscription = None
                runtime.clear_pickup_peer_state()
                if ros_initialized and rclpy is not None and rclpy.ok():
                    rclpy.shutdown()
                return
            print("[取货握手] 启动预检通过：师弟取货节点在线且空闲。", flush=True)
        runtime.attitude_subscription = None
    else:
        # 防止同一进程重复调用main时沿用上一次模式留下的ROS句柄。
        runtime.ros_node = None
        runtime.laser_publisher = None
        runtime.camera_subscription = None
        runtime.navigation_status_subscription = None
        runtime.pickup_peer_state_subscription = None
        runtime.clear_pickup_peer_state()
        runtime.clear_pickup_error_messages()
        runtime.finish_navigation_handshake()
        runtime.attitude_subscription = None
    try:
        _run(websocket_url, stage=parsed.stage, session_path=parsed.session_path,
             mapping_confirm_segments=parsed.mapping_confirm_segments)
    except Exception as exc:
        print("\n[\u6545\u969c\u6682\u505c] %s: %s" % (type(exc).__name__, exc), flush=True)
        print("[\u6545\u969c\u6682\u505c] \u672c\u6b21\u4efb\u52a1\u5df2\u4e2d\u65ad\uff0c\u4e0d\u4f1a\u81ea\u52a8\u89e3\u9664\u6025\u505c\u6216\u7ee7\u7eed\u8fd0\u52a8\u3002", flush=True)
        print("[\u6545\u969c\u6682\u505c] \u8bf7\u73b0\u573a\u68c0\u67e5\u8f66\u8f86\u548c\u65e5\u5fd7\uff1b\u5904\u7406\u5b8c\u540e\u8f93\u5165 q \u5e76\u56de\u8f66\u9000\u51fa\uff0c\u5176\u4ed6\u8f93\u5165\u4fdd\u6301\u6682\u505c\u3002", flush=True)
        while True:
            try:
                command = input("[\u6545\u969c\u6682\u505c] > ").strip().lower()
            except EOFError:
                print("[\u6545\u969c\u6682\u505c] \u65e0\u53ef\u7528\u7ec8\u7aef\uff0c\u7ee7\u7eed\u4fdd\u6301\u6682\u505c\uff08Ctrl+C \u7ed3\u675f\uff09\u3002", flush=True)
                while True:
                    time.sleep(1.0)
            if command == "q":
                break
            print("[\u6545\u969c\u6682\u505c] \u4ecd\u5904\u4e8e\u6682\u505c\uff1b\u8f93\u5165 q \u9000\u51fa\u7a0b\u5e8f\u3002", flush=True)
    finally:
        if runtime.websocket_connection is not None:
            runtime.websocket_connection.close()
            runtime.websocket_connection = None
        if runtime.ros_node is not None:
            runtime.ros_node.destroy_node()
            runtime.ros_node = None
        runtime.laser_publisher = None
        runtime.camera_subscription = None
        runtime.navigation_status_subscription = None
        runtime.pickup_peer_state_subscription = None
        runtime.clear_pickup_peer_state()
        runtime.navigation_status_experimental = False
        runtime.attitude_subscription = None
        runtime.clear_attitude()
        runtime.clear_pickup_error_messages()
        runtime.finish_navigation_handshake()
        if ros_initialized and rclpy is not None:
            try:
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception as shutdown_exc:
                print(f"ROS2关闭时忽略异常：{shutdown_exc}")


if __name__ == "__main__":
    main()
    
