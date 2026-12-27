import math
import csv
import json
import importlib.util
from pathlib import Path

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.core.carriage_model import (
    CarriageModelError, fit_carriage_model, quaternion_to_roll_pitch,
    scan_points_to_map, scan_points_to_map_slope, voxel_downsample,
)
from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
from agv_base_driver.FirstAutoTestV8.lidar import (
    angle_difference,
    CarriageCornerDetectionError,
    line_intersection,
    normalize_angle,
    scan_to_xy,
)
from agv_base_driver.FirstAutoTestV8.route_control import build_route, rotate_in_place_to_yaw
from agv_base_driver.FirstAutoTestV8.route_control import (
    set_camera_loading_motion_parameters, set_camera_pickup_motion_parameters,
    set_fixed_approach_parameters, set_fixed_pickup_parameters,
    set_fixed_loading_route1_parameters, set_fixed_loading_route2_parameters,
    set_fixed_return_parameters, set_fixed_finish_parameters,
    set_loading_motion_parameters, set_point4_to_point5_motion_parameters,
    set_return_motion_parameters,
)
from agv_base_driver.FirstAutoTestV8.table_api import (
    get_agv_status, read_agv_pose_attitude_from_ws, read_car_pose_from_ws,
    read_fork_height, read_laser_packet_from_ws, transform_points,
)
from agv_base_driver.FirstAutoTestV8.workflow import (
    BoxTask, build_box_task, build_box_tasks, build_standalone_loading_route,
    build_current_to_point5_route, build_loading_route,
    build_loading_to_point18_route, build_return_to_point5_route,
    build_point4_to_point5_route, build_point5_to_point4_route,
    build_standalone_approach_route,
    build_camera_loading_route, build_camera_pickup_route,
    build_camera_loading_route2,
    build_camera_entry_pickup_route,
    build_camera_return_route, build_camera_entry_to_point4_route,
    build_fixed_first_pickup_route, build_fixed_pickup_route, build_fixed_loading_route1,
    build_fixed_loading_route2, build_fixed_return_route,
    build_fixed_standalone_approach_route, build_fixed_standalone_pickup_route,
    get_fixed_pickup_point, get_point_4_for_box,
    build_standalone_approach_route_for_task,
    print_first_box_loading_route,
    calculate_next_box_point_20, offset_point_to_right,
    _build_fixed_grid_point20, _build_fixed_grid_task_from_anchor,
    _run_one_box_cycle, heading_towards, reversed_heading_towards,
    parse_camera_pickup_message,
    parse_camera_row_message, CameraRowSession,
    get_camera_approach_entry, get_camera_loading_entry,
    run_standalone_box_workflow,
    wait_for_route_stop,
    _relocation_transition_nodes, _relocation_route_from_cached,
    _route_point_rows,
)
import agv_base_driver.FirstAutoTestV8.main as main_module
import agv_base_driver.FirstAutoTestV8.route_control as route_control
import agv_base_driver.FirstAutoTestV8.table_api as table_api
import agv_base_driver.FirstAutoTestV8.workflow as workflow
import agv_base_driver.FirstAutoTestV8.runtime as runtime


def _synthetic_carriage_points(*, include_right=True, noise=0.008,
                               front_distance=6.0):
    rng = np.random.default_rng(7)
    rear_observed = front_distance - 5.0
    front = np.column_stack((
        np.full(36, front_distance), np.linspace(1.6, -1.6, 36),
    ))
    left = np.column_stack((
        np.linspace(front_distance, rear_observed, 42), np.full(42, 1.6),
    ))
    walls = [front, left]
    if include_right:
        walls.append(np.column_stack((
            np.linspace(front_distance, rear_observed, 34), np.full(34, -1.6),
        )))
    points = np.vstack(walls)
    return points + rng.normal(0.0, noise, points.shape)


@pytest.mark.parametrize("front_distance", [3.0, 6.0, 10.0])
def test_fixed_carriage_model_fits_front_and_one_side_at_distance(front_distance):
    estimate = fit_carriage_model(
        _synthetic_carriage_points(
            include_right=False, front_distance=front_distance,
        ),
        length_m=6.0, width_m=3.2, sensor_origin=(0.0, 0.0),
        ransac_iterations=500, min_total_inliers=20, random_seed=2,
    )

    assert estimate.front_left == pytest.approx(
        (front_distance, 1.6), abs=0.03,
    )
    assert abs(normalize_angle(estimate.yaw - math.pi)) < math.radians(0.3)
    assert estimate.front_coverage_m >= 2.5
    assert max(estimate.left_coverage_m, estimate.right_coverage_m) >= 4.0
    assert min(estimate.left_coverage_m, estimate.right_coverage_m) == 0.0


def test_fixed_carriage_model_rejects_scene_without_orthogonal_front_wall():
    points = np.vstack((
        np.column_stack((np.linspace(3.0, 9.0, 30), np.full(30, 1.6))),
        np.column_stack((np.linspace(3.0, 9.0, 30), np.full(30, -1.6))),
    ))
    with pytest.raises(CarriageModelError, match="正交墙线|前墙"):
        fit_carriage_model(
            points, length_m=6.0, width_m=3.2,
            ransac_iterations=300, min_total_inliers=20, random_seed=3,
        )


def test_fixed_carriage_model_tolerates_sparse_outliers_at_ten_metres():
    points = _synthetic_carriage_points(
        include_right=False, front_distance=10.0,
    )
    outliers = np.random.default_rng(12).uniform(
        low=(2.0, -5.0), high=(16.0, 5.0), size=(16, 2),
    )
    estimate = fit_carriage_model(
        np.vstack((points, outliers)),
        length_m=6.0, width_m=3.2, sensor_origin=(0.0, 0.0),
        ransac_iterations=700, min_total_inliers=20, random_seed=5,
    )

    assert estimate.front_left == pytest.approx((10.0, 1.6), abs=0.05)
    assert abs(normalize_angle(estimate.yaw - math.pi)) < math.radians(1.0)


def test_attitude_projection_and_runtime_age_gate():
    half_angle = math.radians(6.0) / 2.0
    roll, pitch = quaternion_to_roll_pitch(0.0, math.sin(half_angle), 0.0,
                                            math.cos(half_angle))
    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(math.radians(6.0))

    projected = scan_points_to_map(
        np.array([[6.0, 0.0]]),
        pose={"x": 1.0, "y": 2.0, "yaw": math.pi / 2.0},
        roll=0.0, pitch=0.0,
        extrinsic={"x": 0.94, "y": 0.0, "yaw": 0.0},
    )
    assert projected[0] == pytest.approx((1.0, 8.94))

    runtime.store_attitude(roll, pitch, received_at=10.0)
    assert runtime.get_latest_attitude(max_age_s=0.5, now=10.4)["pitch"] == pytest.approx(pitch)
    with pytest.raises(RuntimeError, match="已过期"):
        runtime.get_latest_attitude(max_age_s=0.5, now=10.6)
    runtime.clear_attitude()


@pytest.mark.parametrize("pitch_deg", [-6.0, 6.0])
def test_six_degree_tilt_leveling_preserves_carriage_pose(pitch_deg):
    expected = _synthetic_carriage_points(include_right=False, noise=0.0)
    pitch = math.radians(pitch_deg)
    # A point emitted in the tilted laser plane projects by cos(pitch) onto
    # horizontal X. Build the raw scan that should level back to expected XY.
    raw_scan = expected.copy()
    raw_scan[:, 0] /= math.cos(pitch)
    leveled = scan_points_to_map(
        raw_scan,
        pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
        roll=0.0, pitch=pitch,
        extrinsic={"x": 0.0, "y": 0.0, "yaw": 0.0},
    )
    estimate = fit_carriage_model(
        leveled, length_m=6.0, width_m=3.2,
        ransac_iterations=400, min_total_inliers=20, random_seed=4,
    )

    assert estimate.front_left == pytest.approx((6.0, 1.6), abs=0.05)
    assert abs(normalize_angle(estimate.yaw - math.pi)) < math.radians(1.0)


def test_voxel_downsample_prevents_repeated_frames_inflating_support():
    points = np.array([[1.001, 2.001], [1.009, 2.009], [1.031, 2.031]])
    downsampled = voxel_downsample(points, 0.02)
    assert len(downsampled) == 2


class _QueuedWebSocket:
    def __init__(self, replies):
        self.replies = list(replies)
        self.sent = []
        self.timeouts = []

    def send(self, payload):
        self.sent.append(payload)

    def recv(self):
        return self.replies.pop(0)

    def settimeout(self, timeout):
        self.timeouts.append(timeout)


def test_controller_laser_packet_parses_planar_extrinsic(monkeypatch):
    reply = {
        "cmd": "subscriptionLaser_result",
        "data": [{
            "rame_id": "scan_link",
            "scan": [1000, 2000],
            "angle_start": -math.pi,
            "increment": 0.01,
            "range_min": 0.03,
            "range_max": 50.0,
            "laserOffset": [0.94, 0.0, 0.1],
        }],
    }
    ws = _QueuedWebSocket([json.dumps(reply)])

    packet = read_laser_packet_from_ws(ws)

    assert packet["scan"] == [1000, 2000]
    assert packet["laser_offset"] == pytest.approx({
        "x": 0.94, "y": 0.0, "yaw": 0.1,
    })
    assert CONFIG["range_max"] == 50.0


def test_controller_laser_packet_accepts_scan1_link_alias():
    reply = {
        "cmd": "subscriptionLaser_result",
        "data": [{
            "rame_id": "scan1_link",
            "scan": [1200],
            "angle_start": -1.0,
            "increment": 0.01,
            "range_min": 0.05,
            "range_max": 30.0,
            "laserOffset": [0.0, 0.0, 0.0],
        }, {
            "rame_id": "scan2_link",
            "scan": [999],
        }],
    }
    packet = read_laser_packet_from_ws(_QueuedWebSocket([json.dumps(reply)]))
    assert packet["scan"] == [1200]
    assert packet["laser_offset"] == pytest.approx({"x": 0.0, "y": 0.0, "yaw": 0.0})


def test_controller_laser_packet_prefers_scan4_link_over_scan1_link():
    reply = {
        "cmd": "subscriptionLaser_result",
        "data": [{
            "rame_id": "scan1_link", "scan": [1200],
            "angle_start": -1.0, "increment": 0.01,
            "range_min": 0.05, "range_max": 30.0,
            "laserOffset": [0.0, 0.0, 0.0],
        }, {
            "rame_id": "/scan4_link", "scan": [3400],
            "angle_start": -3.14, "increment": 0.01,
            "range_min": 0.05, "range_max": 30.0,
            "laserOffset": [0.94, 0.0, 0.0],
        }],
    }
    packet = read_laser_packet_from_ws(_QueuedWebSocket([json.dumps(reply)]))
    assert packet["scan"] == [3400]
    assert packet["laser_offset"] == pytest.approx({"x": 0.94, "y": 0.0, "yaw": 0.0})


def test_controller_pose_and_attitude_are_parsed_from_same_status_message():
    reply = {
        "cmd": "agvStatus_result",
        "data": {
            "pos": {"x": 1.2, "y": -0.4, "theta": 0.7},
            "posture": {"roll": 0.02, "pitch": -0.03, "yaw": 0.7},
        },
    }
    ws = _QueuedWebSocket([json.dumps(reply)])

    sample = read_agv_pose_attitude_from_ws(ws)

    assert sample == {
        "pose": {"x": 1.2, "y": -0.4, "yaw": 0.7},
        "attitude": {"roll": 0.02, "pitch": -0.03},
    }


def test_fixed_model_rejects_missing_controller_extrinsic_or_attitude():
    laser_reply = {
        "data": [{
            "rame_id": "scan_link", "scan": [], "angle_start": 0.0,
            "increment": 0.01, "range_min": 0.03, "range_max": 50.0,
        }],
    }
    with pytest.raises(ValueError, match="laserOffset"):
        read_laser_packet_from_ws(_QueuedWebSocket([json.dumps(laser_reply)]))

    status_reply = {
        "cmd": "agvStatus_result",
        "data": {"pos": {"x": 0.0, "y": 0.0, "theta": 0.0}},
    }
    with pytest.raises(ValueError, match="posture"):
        read_agv_pose_attitude_from_ws(
            _QueuedWebSocket([json.dumps(status_reply)]),
        )


def test_fixed_model_reads_raw_controller_attitude_without_persisted_bias():
    roll, pitch = main_module._read_raw_controller_attitude(
        {"roll": math.radians(7.1), "pitch": math.radians(-2.0)},
    )
    assert roll == pytest.approx(math.radians(7.1))
    assert pitch == pytest.approx(math.radians(-2.0))


def test_fixed_model_requires_configured_dimensions(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_model", {
        "length_m": None,
        "width_m": None,
    })
    with pytest.raises(ValueError, match="车厢内壁尺寸"):
        main_module.scan_carriage("table-ws")


def test_scan_carriage_rejects_unknown_detector_mode(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "unknown")
    with pytest.raises(ValueError, match="legacy_corners、fixed_model或fixed_model_slope"):
        main_module.scan_carriage("table-ws")


def test_legacy_mode_does_not_enter_fixed_model_controller_flow(monkeypatch):
    marker = object()
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    monkeypatch.setattr(main_module, "_scan_carriage_legacy", lambda _ws: marker)
    monkeypatch.setattr(
        main_module, "_scan_carriage_fixed_model",
        lambda _ws: pytest.fail("legacy模式不应进入fixed_model数据流"),
    )

    assert main_module.scan_carriage("table-ws") is marker


@pytest.mark.parametrize("front_distance", [6.0, 10.0])
def test_fixed_model_scan_branch_returns_existing_result_contract(
        monkeypatch, front_distance):
    model = dict(CONFIG["carriage_model"])
    model.update({
        "length_m": 6.0,
        "width_m": 3.2,
        "ransac_iterations": 400,
        "min_total_inliers": 20,
        "temporal_min_valid_frames": 2,
        "min_consistent_frames": 2,
    })
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_model", model)
    monkeypatch.setitem(CONFIG, "scan_total_samples", 3)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 2)
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(
        main_module, "read_laser_packet_from_ws",
        lambda _ws: {
            "scan": [1.0],
            "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        },
    )
    points = _synthetic_carriage_points(
        include_right=False, front_distance=front_distance,
    )
    monkeypatch.setattr(main_module, "scan_to_xy", lambda _data: [
        {"x": x, "y": y, "range": math.hypot(x, y),
         "angle": math.atan2(y, x)} for x, y in points
    ])
    monkeypatch.setattr(
        main_module, "read_agv_pose_attitude_from_ws",
        lambda _ws: {
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "attitude": {"roll": 0.0, "pitch": 0.0},
        },
    )

    result = main_module.scan_carriage("table-ws")

    assert result.point_20[:2] == pytest.approx(
        (front_distance - 0.84, 1.01), abs=0.04,
    )
    assert abs(normalize_angle(result.point_20[2] - math.pi)) < math.radians(1.0)
    assert result.carriage_length == 6.0
    assert result.carriage_width == 3.2
    assert abs(normalize_angle(result.carriage_angle - math.pi)) < math.radians(0.3)


def test_fixed_model_runs_one_model_fit_and_uses_no_height(monkeypatch):
    model = dict(CONFIG["carriage_model"])
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_model", model)
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main_module, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1.0], "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    })
    points = _synthetic_carriage_points(include_right=False)
    monkeypatch.setattr(main_module, "scan_to_xy", lambda _data: [
        {"x": x, "y": y, "range": math.hypot(x, y), "angle": math.atan2(y, x)}
        for x, y in points
    ])
    monkeypatch.setattr(main_module, "read_agv_pose_attitude_from_ws", lambda _ws: {
        "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "attitude": {"roll": 0.0, "pitch": 0.0},
    })
    actual_transform = main_module.scan_points_to_map
    def transform(*args, **kwargs):
        assert "laser_height_m" not in kwargs
        assert "reference_roll" not in kwargs
        assert "reference_pitch" not in kwargs
        return actual_transform(*args, **kwargs)
    calls = []
    actual_fit = main_module._fit_fixed_model_estimate
    def fit(*args, **kwargs):
        calls.append(True)
        return actual_fit(*args, **kwargs)
    monkeypatch.setattr(main_module, "scan_points_to_map", transform)
    monkeypatch.setattr(main_module, "_fit_fixed_model_estimate", fit)

    main_module.scan_carriage("table-ws")

    assert len(calls) == 1


def test_fixed_model_flat_transform_is_exact_9_20_v1_baseline():
    baseline_path = (
        Path(__file__).resolve().parents[1] / "agv_base_driver" / "9_20_v1"
        / "agv_base_driver" / "FirstAutoTestV8" / "core" / "carriage_model.py"
    )
    spec = importlib.util.spec_from_file_location("carriage_model_9_20_v1", baseline_path)
    baseline = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(baseline)
    points = np.array([[6.2, 1.8], [3.4, -1.1], [0.5, 0.0]])
    args = {
        "pose": {"x": -4.3, "y": 1.2, "yaw": math.radians(7.0)},
        "roll": math.radians(-0.8), "pitch": math.radians(1.3),
        "extrinsic": {"x": 0.94, "y": -0.02, "yaw": math.radians(1.0)},
    }
    assert scan_points_to_map(points, **args) == pytest.approx(
        baseline.scan_points_to_map(points, **args), abs=1e-12,
    )


def test_slope_mode_calibrates_then_blocks_unverified_candidate(monkeypatch):
    model = dict(CONFIG["carriage_model"])
    slope = dict(CONFIG["slope_compensation"])
    slope.update({"calibration_samples": 2, "slope_compensation_verified": False})
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model_slope")
    monkeypatch.setitem(CONFIG, "carriage_model", model)
    monkeypatch.setitem(CONFIG, "slope_compensation", slope)
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main_module, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1.0], "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    })
    points = _synthetic_carriage_points(include_right=False)
    monkeypatch.setattr(main_module, "scan_to_xy", lambda _data: [
        {"x": x, "y": y, "range": math.hypot(x, y), "angle": math.atan2(y, x)}
        for x, y in points
    ])
    samples = iter([
        {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "attitude": {"roll": 0.1, "pitch": -0.1}},
        {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "attitude": {"roll": 0.1, "pitch": -0.1}},
        {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0}, "attitude": {"roll": 0.1, "pitch": -0.1}},
    ])
    monkeypatch.setattr(main_module, "read_agv_pose_attitude_from_ws", lambda _ws: next(samples))

    with pytest.raises(RuntimeError, match="尚未完成实车验收"):
        main_module.scan_carriage("table-ws")
    assert runtime.carriage_model_diagnostics["candidate_point_20"]
    assert runtime.carriage_model_diagnostics["two_d_laser_effective_height_m"] == 1.83


@pytest.mark.parametrize("pitch_deg", [-6.0, 6.0])
def test_slope_transform_uses_relative_calibration_rotation(pitch_deg):
    points = np.array([[6.0, 0.0]])
    reference_pitch = math.radians(3.0)
    current_pitch = reference_pitch + math.radians(pitch_deg)
    result = scan_points_to_map_slope(
        points, pose={"x": 0.0, "y": 0.0, "yaw": 0.0},
        roll=0.0, pitch=current_pitch,
        reference_roll=0.0, reference_pitch=reference_pitch,
        extrinsic={"x": 0.0, "y": 0.0, "yaw": 0.0}, laser_height_m=1.83,
    )
    # The relative transform must use ±6° rather than the absolute 3±6°.
    expected_x = 6.0 * math.cos(math.radians(pitch_deg)) + 1.83 * math.sin(math.radians(pitch_deg))
    assert result[0, 0] == pytest.approx(expected_x, abs=1e-9)


@pytest.mark.parametrize(
    ("vehicle_samples", "expected_error"),
    [
        ([
            {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": 0.0}},
            {"pose": {"x": 0.06, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": 0.0}},
            {"pose": {"x": 0.06, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": 0.0}},
        ], "车辆移动"),
        ([
            {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": 0.0}},
            {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": math.radians(0.6)}},
            {"pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
             "attitude": {"roll": 0.0, "pitch": 0.0}},
        ], "姿态不稳定"),
    ],
)
def test_fixed_model_rejects_motion_or_tilt_change(
        monkeypatch, vehicle_samples, expected_error):
    model = dict(CONFIG["carriage_model"])
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_model", model)
    monkeypatch.setitem(CONFIG, "scan_total_samples", 3)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 3)
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(
        main_module, "read_laser_packet_from_ws",
        lambda _ws: {
            "scan": [1.0],
            "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        },
    )
    points = _synthetic_carriage_points(include_right=False)
    monkeypatch.setattr(main_module, "scan_to_xy", lambda _data: [
        {"x": x, "y": y, "range": math.hypot(x, y),
         "angle": math.atan2(y, x)} for x, y in points
    ])
    samples = iter(vehicle_samples)
    monkeypatch.setattr(
        main_module, "read_agv_pose_attitude_from_ws",
        lambda _ws: next(samples),
    )

    with pytest.raises(RuntimeError, match=expected_error):
        main_module.scan_carriage("table-ws")


def test_scan_carriage_discards_configured_prefix_and_uses_remaining_samples(monkeypatch, capsys):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    old_total = CONFIG.get("scan_total_samples")
    old_discard = CONFIG.get("scan_discard_samples")
    CONFIG["scan_total_samples"] = 7
    CONFIG["scan_discard_samples"] = 2
    laser_calls = []
    detected = []

    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(
        main_module, "read_laser_from_ws",
        lambda _ws: laser_calls.append(len(laser_calls) + 1) or {"sample": len(laser_calls)},
    )
    monkeypatch.setattr(
        main_module, "detect_carriage_corners",
        lambda data: (detected.append(data) or [(0.0, 0.0)] * 4, None),
    )
    monkeypatch.setattr(
        main_module, "extract_radar_corner_points",
        lambda corners: list(corners),
    )
    monkeypatch.setattr(
        main_module, "read_car_pose_from_ws",
        lambda _ws: {"x": 1.0, "y": 2.0, "yaw": 0.0},
    )
    monkeypatch.setattr(
        main_module, "transform_points",
        lambda points, **_kwargs: [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)],
    )
    monkeypatch.setattr(
        main_module, "point_from_line_distances",
        lambda _angle, longitudinal, lateral, origin: (
            origin[0] + longitudinal, origin[1] + lateral, 0.0,
        ),
    )
    try:
        result = main_module.scan_carriage("table-ws")
    finally:
        if old_total is None:
            CONFIG.pop("scan_total_samples", None)
        else:
            CONFIG["scan_total_samples"] = old_total
        if old_discard is None:
            CONFIG.pop("scan_discard_samples", None)
        else:
            CONFIG["scan_discard_samples"] = old_discard

    assert len(laser_calls) == 7
    assert len(detected) == 5
    assert [item["sample"] for item in detected] == [3, 4, 5, 6, 7]
    assert result.point_20[:2] == pytest.approx((1.84, 0.58))
    output = capsys.readouterr().out
    assert "扫描第1次：丢弃" in output
    assert "扫描第2次：丢弃" in output
    assert "扫描请求总次数：7" in output
    assert "参与计算次数：5" in output
    assert "有效计算次数：5" in output


@pytest.mark.parametrize(
    ("total", "discard"), [(0, 0), (5, -1), (5, 5), (2, 3)],
)
def test_scan_carriage_rejects_invalid_sample_configuration(monkeypatch, total, discard):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    old_total = CONFIG.get("scan_total_samples")
    old_discard = CONFIG.get("scan_discard_samples")
    CONFIG["scan_total_samples"] = total
    CONFIG["scan_discard_samples"] = discard
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    try:
        with pytest.raises(ValueError):
            main_module.scan_carriage("table-ws")
    finally:
        if old_total is None:
            CONFIG.pop("scan_total_samples", None)
        else:
            CONFIG["scan_total_samples"] = old_total
        if old_discard is None:
            CONFIG.pop("scan_discard_samples", None)
        else:
            CONFIG["scan_discard_samples"] = old_discard


def test_scan_carriage_skips_corner_failures_and_reports_diagnostics(monkeypatch, capsys):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    old_total = CONFIG.get("scan_total_samples")
    old_discard = CONFIG.get("scan_discard_samples")
    old_min_successes = CONFIG.get("scan_min_successful_samples")
    CONFIG["scan_total_samples"] = 6
    CONFIG["scan_discard_samples"] = 2
    CONFIG["scan_min_successful_samples"] = 3
    diagnostics = {
        "valid_point_count": 123,
        "regions": {
            "车厢左侧边线": {
                "angle_min_deg": 0.0, "angle_max_deg": 90.0, "point_count": 100,
            },
        },
        "ransac_threshold_m": 0.01,
        "ransac_min_inliers": 80,
        "line_angle_threshold_deg": 5.0,
        "corner_threshold_m": 0.05,
    }
    calls = []

    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(
        main_module, "read_laser_from_ws",
        lambda _ws: calls.append(len(calls) + 1) or {"sample": len(calls)},
    )

    def detect(data):
        if data["sample"] == 3:
            raise CarriageCornerDetectionError(
                "车厢后左角", "没有找到车厢后左角的轮廓跳变", diagnostics
            )
        return [(0.0, 0.0)] * 4, None

    monkeypatch.setattr(main_module, "detect_carriage_corners", detect)
    monkeypatch.setattr(main_module, "extract_radar_corner_points", lambda corners: list(corners))
    monkeypatch.setattr(main_module, "read_car_pose_from_ws", lambda _ws: {"x": 0.0, "y": 0.0, "yaw": 0.0})
    monkeypatch.setattr(
        main_module, "transform_points",
        lambda *_args, **_kwargs: [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)],
    )
    monkeypatch.setattr(
        main_module, "point_from_line_distances",
        lambda _angle, longitudinal, lateral, origin: (origin[0] + longitudinal, origin[1] + lateral, 0.0),
    )
    try:
        result = main_module.scan_carriage("table-ws")
    finally:
        CONFIG["scan_total_samples"] = old_total
        CONFIG["scan_discard_samples"] = old_discard
        CONFIG["scan_min_successful_samples"] = old_min_successes

    assert len(calls) == 6
    assert result.point_20[:2] == pytest.approx((1.84, 0.58))
    output = capsys.readouterr().out
    assert "扫描第3次角点检测失败：车厢后左角" in output
    assert "车厢左侧边线: 0°~90°，有效点=100" in output
    assert "角点失败统计：车厢后左角=1" in output
    assert "有效计算次数：3" in output


def test_scan_carriage_requires_configured_minimum_successes(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    old_total = CONFIG.get("scan_total_samples")
    old_discard = CONFIG.get("scan_discard_samples")
    old_min_successes = CONFIG.get("scan_min_successful_samples")
    CONFIG["scan_total_samples"] = 4
    CONFIG["scan_discard_samples"] = 1
    CONFIG["scan_min_successful_samples"] = 3
    diagnostics = {
        "valid_point_count": 0, "regions": {}, "ransac_threshold_m": 0.01,
        "ransac_min_inliers": 80, "line_angle_threshold_deg": 5.0,
        "corner_threshold_m": 0.05,
    }
    monkeypatch.setattr(main_module, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main_module, "read_laser_from_ws", lambda _ws: [])
    monkeypatch.setattr(
        main_module, "detect_carriage_corners",
        lambda _data: (_ for _ in ()).throw(CarriageCornerDetectionError(
            "车厢左侧边线", "RANSAC没有找到车厢左侧边线", diagnostics
        )),
    )
    try:
        with pytest.raises(RuntimeError, match="成功角点帧不足：需要至少3帧，实际只有0帧"):
            main_module.scan_carriage("table-ws")
    finally:
        CONFIG["scan_total_samples"] = old_total
        CONFIG["scan_discard_samples"] = old_discard
        CONFIG["scan_min_successful_samples"] = old_min_successes


def test_doorway_corner_regions_are_wide_and_non_overlapping():
    assert (CONFIG["UPPER_LINE_ANGLE_MIN_DEG"], CONFIG["UPPER_LINE_ANGLE_MAX_DEG"]) == (0.0, 90.0)
    assert (CONFIG["LOWER_LINE_ANGLE_MIN_DEG"], CONFIG["LOWER_LINE_ANGLE_MAX_DEG"]) == (-90.0, 0.0)
    assert (CONFIG["LEFT_UPPER_ANGLE_MIN_DEG"], CONFIG["LEFT_UPPER_ANGLE_MAX_DEG"]) == (45.0, 180.0)
    assert (CONFIG["LEFT_LOWER_ANGLE_MIN_DEG"], CONFIG["LEFT_LOWER_ANGLE_MAX_DEG"]) == (-180.0, -45.0)
    assert (CONFIG["FRONT_POINT_RANGE_MIN"], CONFIG["FRONT_POINT_RANGE_MAX"]) == (-45.0, 45.0)


def _mute_rotation_voice(monkeypatch):
    from agv_base_driver.FirstAutoTestV8.control import rotation
    monkeypatch.setattr(rotation, "_announce_rotation", lambda *a, **kw: None)


class _RotateCmdWS:
    def __init__(self):
        self.payloads = []
        self.closed = False

    def send(self, payload):
        self.payloads.append(json.loads(payload))

    def close(self):
        self.closed = True


class _FakeClock:
    def __init__(self, step=0.1):
        self.now = 0.0
        self.step = float(step)

    def monotonic(self):
        value = self.now
        self.now += self.step
        return value

    def sleep(self, seconds):
        self.now += float(seconds)


def _patch_rotate_io(monkeypatch, poses, *, steering_values=None,
                     command_ws=None, clock_step=0.1):
    _mute_rotation_voice(monkeypatch)
    pose_iter = iter(poses)
    steering_iter = iter(steering_values or [1.57] * 20 + [0.0] * 20)
    command_ws = command_ws or _RotateCmdWS()
    clock = _FakeClock(clock_step)
    monkeypatch.setattr(route_control, "read_car_pose_from_ws",
                        lambda *_args, **_kwargs: next(pose_iter))
    monkeypatch.setattr(route_control, "read_float_from_table",
                        lambda _ws, address, **_kwargs:
                        next(steering_iter) if str(address) == "24" else (0.0 if str(address) == "20" else 1.5))
    monkeypatch.setattr(route_control, "get_agv_status", lambda *_args, **_kwargs: {"movement": 0, "agvSpeed": {"x": 0, "t": 0}})
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args, **_kwargs: 0)
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(route_control.websocket, "create_connection",
                        lambda *_args, **_kwargs: command_ws)
    monkeypatch.setattr(route_control.time, "monotonic", clock.monotonic)
    monkeypatch.setattr(route_control.time, "sleep", clock.sleep)
    return command_ws


def test_rotate_in_place_default_target_and_stable_stop(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.1},
        {"x": 0.0, "y": 0.0, "yaw": 3.13},
        {"x": 0.0, "y": 0.0, "yaw": -3.13},
        *[{"x": 0.0, "y": 0.0, "yaw": -3.13}] * 20,
    ], steering_values=[1.57, 0.0], clock_step=0.03)
    result = rotate_in_place_to_yaw(
        "table-ws", timeout=20.0, control_period=0.0,
        stop_hold_time=0.2, stop_settle_samples=2,
    )
    assert result["target_yaw"] == pytest.approx(math.pi)
    assert result["target_yaw_deg"] == pytest.approx(180.0)
    assert "control_mode" not in result
    assert "actual_control_mode" not in result
    assert result["position_drift"] == pytest.approx(0.0)
    assert command_ws.closed
    prepare = [payload["msg"] for payload in command_ws.payloads
               if payload["msg"]["thetavel"] != 0.0]
    assert prepare and prepare[0]["xvel"] == 0.0 and prepare[0]["wheelTheta"] == 1.57
    assert any(payload["msg"]["xvel"] != 0.0 and payload["msg"]["wheelTheta"] == 1.57
               for payload in command_ws.payloads)
    assert all(p["msg"]["isRemote"] is True for p in command_ws.payloads)
    assert command_ws.payloads[-1]["msg"] == {
        "xvel": 0.0, "wheelTheta": 0.0, "thetavel": 0.0, "isRemote": True,
    }


@pytest.mark.parametrize(
    ("angle", "final_yaw", "expected_target", "expected_sign"),
    [(90.0, 1.56, math.pi / 2.0, 1.0),
     (-90.0, -1.56, -math.pi / 2.0, -1.0)],
)
def test_rotate_in_place_angle_sign_and_pure_rotation_commands(
    monkeypatch, angle, final_yaw, expected_target, expected_sign,
):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.1 if angle > 0 else -0.1},
        {"x": 0.0, "y": 0.0, "yaw": (1.58 if angle > 0 else -1.58)},
        *[{"x": 0.0, "y": 0.0, "yaw": (1.58 if angle > 0 else -1.58)}] * 20,
    ], steering_values=[1.57, 0.0])
    result = rotate_in_place_to_yaw(
        "table-ws", angle=angle, timeout=20.0, control_period=0.0,
        stop_hold_time=0.2, stop_settle_samples=2,
    )
    assert result["target_yaw"] == pytest.approx(expected_target)
    nonzero = [payload["msg"] for payload in command_ws.payloads
               if payload["msg"]["thetavel"] == 0.0
               and payload["msg"]["wheelTheta"] == 1.57
               and payload["msg"]["xvel"] != 0.0]
    assert nonzero
    assert all(math.copysign(1.0, msg["xvel"]) == expected_sign for msg in nonzero)
    assert command_ws.payloads[-1]["msg"]["thetavel"] == 0.0


def test_rotate_in_place_rejects_conflicting_target_arguments():
    with pytest.raises(ValueError):
        rotate_in_place_to_yaw("table-ws", target_yaw=0.0, angle=0.0)


def test_rotate_in_place_has_no_control_mode_argument():
    with pytest.raises(TypeError):
        rotate_in_place_to_yaw("table-ws", angle=90.0, control_mode="auto")


def test_rotate_in_place_slows_down_near_target(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        # Both samples precede the 10 degree stop lead.
        {"x": 0.0, "y": 0.0, "yaw": 1.16},
        {"x": 0.0, "y": 0.0, "yaw": 1.34},
        {"x": 0.0, "y": 0.0, "yaw": 1.56},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        *[{"x": 0.0, "y": 0.0, "yaw": 1.58}] * 20,
    ], steering_values=[1.57, 0.0])
    result = rotate_in_place_to_yaw(
        "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
        stop_hold_time=0.2, stop_settle_samples=2, slow_down_angle=0.5,
        speed=0.4, min_rotate_speed=0.05,
    )
    nonzero = [abs(p["msg"]["xvel"]) for p in command_ws.payloads
               if p["msg"]["xvel"] != 0.0]
    assert len(nonzero) >= 2
    assert min(nonzero) >= 0.05
    assert min(nonzero) < max(nonzero)
    assert result["yaw_error_deg"] == pytest.approx(math.degrees(math.pi / 2.0 - 1.58))


def test_rotate_in_place_stops_on_position_drift(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.5, "y": 0.0, "yaw": 0.1},
    ], steering_values=[1.57])
    with pytest.raises(RuntimeError, match="位置漂移"):
        rotate_in_place_to_yaw(
            "table-ws", angle=math.degrees(0.5),
            timeout=1.0, control_period=0.0, max_position_drift=0.3,
        )
    assert command_ws.closed
    assert command_ws.payloads[-1]["msg"]["thetavel"] == 0.0
    assert all(payload["msg"]["xvel"] == 0.0 for payload in command_ws.payloads[-3:])


def test_rotate_in_place_timeout_stops_and_closes(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    ], steering_values=[1.57])
    with pytest.raises(TimeoutError):
        rotate_in_place_to_yaw(
            "table-ws", angle=90.0, timeout=0.5, control_period=0.0,
        )
    assert command_ws.closed
    assert command_ws.payloads[-1]["msg"]["thetavel"] == 0.0


def test_rotate_in_place_communication_error_stops_and_closes(monkeypatch):
    _mute_rotation_voice(monkeypatch)
    command_ws = _RotateCmdWS()
    poses = iter([
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
    ])

    def read_pose(*_args, **_kwargs):
        try:
            return next(poses)
        except StopIteration as exc:
            raise OSError("模拟TABLE通信异常") from exc

    monkeypatch.setattr(route_control, "read_car_pose_from_ws", read_pose)
    monkeypatch.setattr(route_control, "read_float_from_table",
                        lambda _ws, address, **_kwargs: 1.57 if str(address) == "24" else 1.5)
    monkeypatch.setattr(route_control, "get_agv_status", lambda *_args, **_kwargs: {"movement": 0})
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(route_control.websocket, "create_connection",
                        lambda *_args, **_kwargs: command_ws)
    monkeypatch.setattr(route_control.time, "sleep", lambda _seconds: None)

    with pytest.raises(OSError, match="模拟TABLE通信异常"):
        rotate_in_place_to_yaw(
            "table-ws", angle=90.0, timeout=1.0, control_period=0.0,
        )
    assert command_ws.closed
    assert command_ws.payloads[-1]["msg"]["thetavel"] == 0.0


def test_rotate_in_place_does_not_call_soft_emergency_stop(monkeypatch):
    command_ws = _RotateCmdWS()
    _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.5, "y": 0.0, "yaw": 1.0},
    ], command_ws=command_ws)
    monkeypatch.setattr(
        route_control, "send_emergency_stop",
        lambda *_args, **_kwargs: pytest.fail("掉头不应调用软急停"),
    )
    monkeypatch.setattr(
        route_control, "clear_emergency_stop",
        lambda *_args, **_kwargs: pytest.fail("掉头不应清除软急停"),
    )
    with pytest.raises(RuntimeError, match="位置漂移"):
        rotate_in_place_to_yaw(
            "table-ws", angle=90.0, max_position_drift=0.3,
            timeout=1.0, control_period=0.0,
        )


def test_rotate_in_place_waits_for_steering_before_nonzero_xvel(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.2},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        *[{"x": 0.0, "y": 0.0, "yaw": 1.58}] * 20,
    ], steering_values=[0.0, 1.0, 1.57, 0.0])
    rotate_in_place_to_yaw(
        "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
        stop_hold_time=0.1, stop_settle_samples=1,
    )
    msgs = [payload["msg"] for payload in command_ws.payloads]
    first_nonzero = next(i for i, msg in enumerate(msgs) if msg["xvel"] != 0.0)
    assert all(msg["xvel"] == 0.0 for msg in msgs[:first_nonzero])


def test_rotate_in_place_stop_hold_blocks_return_until_yaw_stable(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        {"x": 0.0, "y": 0.0, "yaw": 1.68},  # 运动尚未稳定
        {"x": 0.0, "y": 0.0, "yaw": 1.68},
        {"x": 0.0, "y": 0.0, "yaw": 1.68},
        {"x": 0.0, "y": 0.0, "yaw": 1.68},
        *[{"x": 0.0, "y": 0.0, "yaw": 1.68}] * 10,
    ], steering_values=[1.57, 0.0], clock_step=0.1)
    rotate_in_place_to_yaw(
        "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
        stop_hold_time=0.2, max_stop_yaw_rate=0.02,
        stop_settle_samples=2,
    )
    msgs = [payload["msg"] for payload in command_ws.payloads]
    hold = [m for m in msgs if m["wheelTheta"] == 1.57 and m["xvel"] == 0.0]
    assert hold
    first_return = next(i for i, m in enumerate(msgs)
                        if m["wheelTheta"] == 0.0 and m["thetavel"] > 0.0)
    assert all(m["xvel"] == 0.0 for m in msgs[first_return:])
    assert any(m["wheelTheta"] == 1.57 for m in msgs[:first_return])
    assert all(m["xvel"] == 0.0 and m["wheelTheta"] == 1.57
               for m in msgs
               if m["wheelTheta"] == 1.57 and m["thetavel"] == 0.0
               and m["xvel"] == 0.0)
    assert not any(m["xvel"] < 0.0 for m in msgs
                   if m["wheelTheta"] == 1.57 and m["thetavel"] == 0.0)


def test_rotate_in_place_stop_hold_timeout_is_reported(monkeypatch, capsys):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        *[{"x": 0.0, "y": 0.0, "yaw": 1.68 + 0.1 * i} for i in range(20)],
    ], steering_values=[1.57], clock_step=0.1)
    with pytest.raises(TimeoutError, match="STOP_HOLD"):
        rotate_in_place_to_yaw(
            "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
            stop_hold_time=0.1, max_stop_yaw_rate=0.02,
            stop_settle_samples=2, stop_hold_timeout=0.4,
        )
    assert "停车等待超时" in capsys.readouterr().out
    assert all(payload["msg"]["xvel"] == 0.0
               for payload in command_ws.payloads[-3:])


def test_rotate_in_place_position_hold_disabled_by_default(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        *[{"x": 0.2, "y": 0.0, "yaw": 1.58}] * 20,
    ], steering_values=[1.57, 0.0])
    result = rotate_in_place_to_yaw(
        "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
        stop_hold_time=0.1, stop_settle_samples=1,
    )
    assert result["position_correction_reason"] == "disabled"
    # 默认关闭时，回舵完成后不会因XY偏移再发送非零xvel。
    assert all(payload["msg"]["xvel"] == 0.0
               for payload in command_ws.payloads
               if payload["msg"]["wheelTheta"] == 0.0)


def test_rotate_in_place_position_hold_runs_only_after_steer_return(monkeypatch):
    command_ws = _patch_rotate_io(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 1.58},
        {"x": 0.2, "y": 0.0, "yaw": 1.58},
        {"x": 0.2, "y": 0.0, "yaw": 1.58},
        *[{"x": 0.2, "y": 0.0, "yaw": 1.58}] * 20,
    ], steering_values=[1.57, 0.0])
    result = rotate_in_place_to_yaw(
        "table-ws", angle=90.0, timeout=20.0, control_period=0.0,
        stop_hold_time=0.1, stop_settle_samples=1,
        hold_position=True, position_correction_timeout=0.2,
    )
    assert result["position_correction_reason"] in {
        "timeout_continue", "correction_failed_continue", "completed",
    }
    msgs = [payload["msg"] for payload in command_ws.payloads]
    correction = [i for i, msg in enumerate(msgs)
                  if msg["xvel"] != 0.0 and msg["wheelTheta"] != 1.57]
    assert correction
    first_return = next(i for i, msg in enumerate(msgs)
                        if msg["wheelTheta"] == 0.0 and msg["thetavel"] > 0.0)
    assert min(correction) > first_return


def _run_cascade_rotation(monkeypatch, poses, *, clock_step=0.1):
    command_ws = _patch_rotate_io(
        monkeypatch, poses, steering_values=[1.57, 0.0], clock_step=clock_step,
    )
    result = rotate_in_place_to_yaw(
        "table-ws", angle=180.0, timeout=20.0, control_period=0.0,
        speed=0.4, cascade_control_enabled=True, stop_hold_time=0.1,
        stop_settle_samples=1, yaw_position_kp=1.0,
        max_desired_yaw_rate=0.8, yaw_rate_to_xvel_gain=0.5,
        yaw_rate_kp=0.20, yaw_rate_ki=0.05,
        yaw_rate_integral_limit=0.5,
    )
    rotate_msgs = [p["msg"] for p in command_ws.payloads
                   if p["msg"]["wheelTheta"] == 1.57
                   and p["msg"]["thetavel"] == 0.0
                   and p["msg"]["xvel"] != 0.0]
    return result, rotate_msgs


def test_rotate_in_place_cascade_low_yaw_rate_keeps_forward_speed(monkeypatch):
    result, rotate_msgs = _run_cascade_rotation(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 0.1},
        {"x": 0.0, "y": 0.0, "yaw": 0.5},
        {"x": 0.0, "y": 0.0, "yaw": 1.0},
        {"x": 0.0, "y": 0.0, "yaw": 2.0},
        {"x": 0.0, "y": 0.0, "yaw": 3.0},
        {"x": 0.0, "y": 0.0, "yaw": -3.08},
        *[{"x": 0.0, "y": 0.0, "yaw": -3.08}] * 12,
    ])
    assert result["cascade_control_enabled"] is True
    assert rotate_msgs
    assert all(0.0 < msg["xvel"] <= 0.4 for msg in rotate_msgs)


def test_rotate_in_place_cascade_high_yaw_rate_reduces_without_reverse(monkeypatch):
    result, rotate_msgs = _run_cascade_rotation(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        {"x": 0.0, "y": 0.0, "yaw": 2.5},
        {"x": 0.0, "y": 0.0, "yaw": 3.0},
        {"x": 0.0, "y": 0.0, "yaw": -3.08},
        *[{"x": 0.0, "y": 0.0, "yaw": -3.08}] * 12,
    ])
    assert result["cascade_control_enabled"] is True
    # 高 yaw_rate 时允许速度环将 xvel 压到0，但绝不能反向。
    assert all(msg["xvel"] >= 0.0 for msg in rotate_msgs)


def test_rotate_in_place_cascade_integral_is_limited(monkeypatch):
    result, _ = _run_cascade_rotation(monkeypatch, [
        {"x": 0.0, "y": 0.0, "yaw": 0.0},
        *[{"x": 0.0, "y": 0.0, "yaw": 0.5}] * 5,
        {"x": 0.0, "y": 0.0, "yaw": 3.0},
        {"x": 0.0, "y": 0.0, "yaw": -3.08},
        *[{"x": 0.0, "y": 0.0, "yaw": -3.08}] * 12,
    ])
    assert result["cascade_peak_rate_integral"] <= 0.5 + 1e-9


def test_run_recorder_writes_csv_json_and_terminal(capsys, tmp_path):
    ticks = iter([0.0, 2.5, 5.0, 5.0])
    recorder = RunRecorder(tmp_path, run_id="20260902_120000", clock=lambda: next(ticks))
    recorder.record_scan((1, 2, 0.1), 6, 2, 0.1, (3, 4, 0.2))
    recorder.start_box(2)
    route_writes = build_route([
        (20, (1.0, 2.0, 0.1), 0),
        (18, (1.1, 2.1, 0.1), 0),
        (17, (1.2, 2.2, 0.1), 0),
        (16, (1.3, 2.3, 0.1), 0),
        (5, (1.4, 2.4, 0.1), 0),
        (4, (1.5, 2.5, 0.1), 0),
    ], verbose=False)
    token = recorder.start_route(
        2, "return", "20->18->17->16->5->4",
        route_writes=route_writes, planned=(1, 2, 0.1),
    )
    recorder.record_route_attempt(token, route_writes)
    recorder.finish_route(token, actual=(1.1, 2.1, 0.2))
    recorder.finish_box(2, actual=(1.1, 2.1, 0.2))

    assert recorder.csv_path.exists()
    assert recorder.json_path.exists()
    with recorder.csv_path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    payload = json.loads(recorder.json_path.read_text(encoding="utf-8"))
    assert any(row["event_type"] == "route_completed" for row in rows)
    route_event = next(event for event in payload["events"]
                       if event["event_type"] == "route_completed")
    assert route_event["duration_s"] == 2.5
    assert [point["node_id"] for point in route_event["route_points"]] == [
        20, 18, 17, 16, 5, 4,
    ]
    assert route_event["route_points"][0]["pose"] == pytest.approx([1.0, 2.0, 0.1])
    assert route_event["route_attempts"] == [route_event["route_points"]]
    assert route_event["actual_pose"] == pytest.approx([1.1, 2.1, 0.2])
    assert payload["box_summaries"][0]["duration_s"] == 5.0
    output = capsys.readouterr().out
    assert "第2箱 路线 20->18->17->16->5->4 完成" in output
    assert "第2箱总耗时" in output
    recorder.close()


def test_read_car_pose_retries_incomplete_value(monkeypatch, capsys):
    class FakeWS:
        def __init__(self):
            self.responses = iter([
                {"cmd": "table_reads_result", "code": 0,
                 "data": [{"address": "100", "value": [0]}]},
                {"cmd": "table_reads_result", "code": 0,
                 "data": [{"address": "100", "value": [0]}]},
                {"cmd": "table_reads_result", "code": 0,
                 "data": [{"address": "100", "value": [1.0, 2.0, 0.3]}]},
            ])
            self.sent = 0
        def send(self, payload):
            self.sent += 1
        def settimeout(self, value):
            del value
        def recv(self):
            return json.dumps(next(self.responses))

    monkeypatch.setattr(table_api.time, "sleep", lambda _seconds: None)
    ws = FakeWS()
    pose = read_car_pose_from_ws(ws, timeout=1.0, retries=3, retry_delay=0.0)
    assert pose["x"] == 1.0 and pose["y"] == 2.0 and pose["yaw"] == 0.3
    assert ws.sent == 3
    output = capsys.readouterr().out
    assert "value=[0]" in output
    assert '"address": "100"' in output
    assert "已获得有效位姿" in output


def test_fixed_later_box_does_not_read_pose_before_fixed_pickup(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    started_routes = []
    pose_reads = []
    monkeypatch.setattr(workflow, "read_car_pose_from_ws",
                        lambda ws: pose_reads.append(ws) or (_ for _ in ()).throw(
                            AssertionError("fixed第2箱不应在取货路线前读取位姿")))
    monkeypatch.setattr(workflow, "start_route",
                        lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "_print_actual_pose",
                        lambda *args, **kwargs: (0.0, 0.0, 0.0))
    monkeypatch.setattr(workflow, "set_fixed_pickup_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_loading_route1_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_loading_route2_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_return_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(workflow, "calc_LR_Distance",
                        lambda *args, **kwargs: {"right": {"exists": False}, "left": {"exists": False}})
    monkeypatch.setattr(workflow, "_read_pose_after_unload",
                        lambda *args, **kwargs: ((-5.0, 1.0, 0.0), "loading_route_actual"))
    monkeypatch.setattr(workflow, "_return_box_to_point_4", lambda *args, **kwargs: None)
    workflow.move_from_current_to_points(
        "ws", point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16,
        measure_adjust_distance=False, task_index=2,
    )
    assert pose_reads == []
    assert [_route_node_ids(route) for route in started_routes] == [
        [5, 7, 10], [10, 7, 13], [13, 16, 17, 18, 20],
    ]


def test_run_recorder_does_not_overwrite_same_second(tmp_path):
    first = RunRecorder(tmp_path, run_id="same")
    second = RunRecorder(tmp_path, run_id="same")
    assert first.csv_path != second.csv_path
    assert first.json_path != second.json_path
    first.close()
    second.close()


def test_run_recorder_preserves_exception_snapshot(tmp_path):
    recorder = RunRecorder(tmp_path, run_id="failure")
    recorder.record_exception(RuntimeError("test failure"), box_index=3, phase="loading")
    recorder.finish("failed")
    payload = json.loads(recorder.json_path.read_text(encoding="utf-8"))
    assert payload["result"] == "failed"
    assert payload["events"][-1]["status"] == "failed"
    recorder.close()


def _camera_message(box_index=1):
    return json.dumps({
        "protocol": "RACK_PICKUP_POSE_V1",
        "rack_index": box_index,
        "rack_name": "rack-%d" % box_index,
        "prepoint_5": {"x": 10.014, "y": 1.090, "theta": -2.991},
        "pickup_point_1": {"x": 10.544, "y": 1.170, "theta": -2.991},
        "sequence": ["4_to_5", "5_to_1", "lift_rack", "1_to_5", "5_to_4"],
    })


def _camera_message_without_index(box_index=1):
    return json.dumps({
        "protocol": "RACK_PICKUP_POSE_V1",
        "rack_name": "rack_%d" % box_index,
        "prepoint_5": {"x": 10.427046127637533, "y": 1.1619005449108992,
                        "theta": -3.054592294569964},
        "pickup_point_1": {"x": 10.964060070769495, "y": 1.1736063076738517,
                            "theta": -3.054592294569964},
        "sequence": ["4_to_5", "5_to_1", "lift_rack", "1_to_5", "5_to_4"],
    })


def test_camera_message_uses_theta_and_filters_box_number():
    pose = parse_camera_pickup_message(_camera_message(2), 2)
    assert pose.prepoint_5 == (10.014, 1.09, -2.991)
    assert pose.pickup_point_1 == (10.544, 1.17, -2.991)
    with pytest.raises(ValueError, match="不匹配"):
        parse_camera_pickup_message(_camera_message(1), 2)


def test_camera_message_without_rack_index_uses_rack_name():
    pose = parse_camera_pickup_message(_camera_message_without_index(1), 1)
    assert pose.rack_index == 1
    assert pose.rack_name == "rack_1"
    assert pose.prepoint_5 == (10.427046127637533, 1.1619005449108992,
                               -3.054592294569964)
    assert pose.pickup_point_1 == (10.964060070769495, 1.1736063076738517,
                                   -3.054592294569964)


def test_camera_message_rack_name_filters_box_number():
    with pytest.raises(ValueError, match="不匹配"):
        parse_camera_pickup_message(_camera_message_without_index(1), 2)
    pose = parse_camera_pickup_message(_camera_message_without_index(2), 2)
    assert pose.rack_index == 2


def test_camera_message_supports_old_index_and_rejects_conflicting_identifiers():
    old_message = json.loads(_camera_message(1))
    old_message.pop("rack_name")
    pose = parse_camera_pickup_message(json.dumps(old_message), 1)
    assert pose.rack_index == 1

    conflicting = json.loads(_camera_message(1))
    conflicting["rack_name"] = "rack_2"
    with pytest.raises(ValueError, match="不一致"):
        parse_camera_pickup_message(json.dumps(conflicting), 1)


def test_camera_routes_have_expected_nodes_and_straight_dynamic_segments():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]
    pose = parse_camera_pickup_message(_camera_message(), 1)
    assert _route_node_ids(build_camera_pickup_route(pose)) == [4, 55, 1]
    pickup_types = [write["data"][0] for write in build_camera_pickup_route(pose)
                    if write["address"] == "253"]
    assert pickup_types == [0, 0, 0]
    assert _route_node_ids(build_camera_loading_route(pose, task, False)) == [1, 55, 5, 16, 17, 18]
    assert _route_node_ids(build_camera_loading_route(pose, task, True)) == [1, 55, 5, 16, 17, 18, 20]
    camera_loading_types = [write["data"][0] for write in build_camera_loading_route(pose, task, True)
                            if write["address"] == "253"]
    assert camera_loading_types == [0, 0, 2, 0, 0, 0, 0]


def test_camera_entry_pickup_routes_are_all_straight_for_later_boxes():
    pose = parse_camera_pickup_message(_camera_message(), 1)
    for box_index in (2, 4, 6):
        route = build_camera_entry_pickup_route(
            pose, 5, workflow.POINT_5, box_index=box_index
        )
        assert _route_node_ids(route) == [5, 55, 1]
        assert [write["data"][0] for write in route
                if write["address"] == "253"] == [0, 0, 0]


def test_camera_v14_all_boxes_pickup_from_row_point4_and_split_loading(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera")
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    pose = parse_camera_row_message(_camera_row_message(1), 1)[1]
    for box_index in range(1, 7):
        pickup = build_camera_pickup_route(
            pose, workflow.get_point_4_for_box(box_index), box_index=box_index
        )
        assert _route_node_ids(pickup) == [4, 55, 1]
        assert [write["data"][0] for write in pickup
                if write["address"] == "253"] == [0, 0, 0]
        entry_node, entry_point = get_camera_loading_entry(box_index)
        back = workflow.build_camera_loading_route1(pose, entry_node, entry_point)
        assert _route_node_ids(back) == [1, 55, entry_node]
        assert [write["data"][0] for write in back
                if write["address"] == "253"] == [0, 0, 2]
        route2 = build_camera_loading_route2(box_index, task)
        assert _route_node_ids(route2) == [entry_node, 16, 17, 18, 20]


def test_camera_final_return_is_two_point_route_to_57(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera")
    route = workflow.build_fixed_final_return_route((10.0, 2.0, 0.1), 1.25,
                                                    verbose=False)
    assert _route_node_ids(route) == [20, 57]
    assert _route_node_poses(route)[-1][0] == pytest.approx(1.25)


def test_camera_box6_final_return_skips_normal_camera_return(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera")
    monkeypatch.setattr(workflow, "use_camera_pickup_flow", lambda: True)
    monkeypatch.setattr(workflow, "use_fixed_pickup_flow", lambda: False)
    monkeypatch.setattr(workflow, "set_camera_final_return_parameters",
                        lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_return_parameters",
                        lambda *args: pytest.fail("第六箱不应调用普通camera返回参数"))
    calls = []
    monkeypatch.setattr(
        workflow, "_execute_route",
        lambda ws, route, *args, **kwargs: calls.append(
            (kwargs.get("phase"), _route_node_ids(route))
        ) or (1.0, 2.0, 0.0),
    )
    task = BoxTask((1, 1, 0), (1, 1, 0), (1, 1, 0), (1, 1, 0), box_index=6)
    workflow._return_box_to_point_4(
        "ws", task, timeout=10, box_index=6,
        final_return_start_pose=(1.25, 0.0, 0.0),
        current_pose=(5.0, 2.0, 0.3),
    )
    assert calls == [("camera_final_return", [20, 57])]


def test_camera_motion_parameter_groups_write_expected_registers(monkeypatch):
    calls = []
    monkeypatch.setattr(route_control, "write_table_float",
                        lambda ws, address, value: calls.append((address, value)))
    set_camera_pickup_motion_parameters("ws")
    assert calls == [("600", 0.3), ("604", 0.05), ("608", 0.3),
                     ("60C", 1.8), ("610", 1.8)]
    calls.clear()
    set_camera_loading_motion_parameters("ws")
    assert calls == [("224", 0.25), ("600", 1.0), ("604", 0.05),
                     ("608", 1.0), ("60C", 1.0), ("610", 1.0)]


def test_fixed_mode_has_the_six_configured_pickup_nodes_and_points(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    expected = {
        1: (9, (9.2599, 1.1971, -3.099)),
        2: (10, (9.2152, 2.2461, -3.099)),
        3: (6, (10.6586, 1.2567, -3.099)),
        4: (11, (10.6139, 2.3057, -3.099)),
        5: (8, (12.0573, 1.3163, -3.099)),
        6: (12, (12.0126, 2.3653, -3.099)),
    }
    for box_index, value in expected.items():
        assert get_fixed_pickup_point(box_index) == value
    assert get_point_4_for_box(1) == (7.65237, 1.12892, -3.099)
    assert get_point_4_for_box(2) == (7.6077, 2.178, -3.099)


def test_fixed_mode_builds_alternating_pickup_loading_and_return_routes(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    tasks = build_box_tasks((10.0, 20.0, 0.0),
                            (0.0, 2.1, 1.05, 0.0, 2.1, 1.05), 6.0)
    assert _route_node_ids(build_fixed_first_pickup_route((1.0, 2.0, 0.0))) == [2, 4, 9]
    assert _route_node_ids(build_fixed_pickup_route(1)) == [4, 9]
    assert _route_node_ids(build_fixed_pickup_route(2)) == [5, 7, 10]
    assert _route_node_ids(build_fixed_pickup_route(3)) == [13, 4, 6]
    assert _route_node_ids(build_fixed_pickup_route(4)) == [5, 7, 11]
    assert _route_node_ids(build_fixed_pickup_route(5)) == [13, 4, 8]
    assert _route_node_ids(build_fixed_pickup_route(6)) == [5, 7, 12]

    loading_route1 = [
        _route_node_ids(build_fixed_loading_route1(i, tasks[i - 1]))
        for i in range(1, 7)
    ]
    assert loading_route1 == [
        [9, 4, 5], [10, 7, 13], [6, 4, 5],
        [11, 7, 13], [8, 4, 5], [12, 7, 13],
    ]
    loading_route2 = [
        _route_node_ids(build_fixed_loading_route2(
            i, tasks[i - 1], include_point20=True
        )) for i in range(1, 7)
    ]
    assert loading_route2 == [
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
    ]

    assert _route_node_ids(build_fixed_return_route(1, tasks[0], (0, 0, 0))) == [20, 18, 17, 16, 5]
    assert _route_node_ids(build_fixed_return_route(2, tasks[1], (0, 0, 0))) == [20, 18, 17, 16, 13]
    assert _route_node_ids(build_fixed_return_route(3, tasks[2], (0, 0, 0))) == [20, 18, 17, 16, 5]
    assert _route_node_ids(build_fixed_return_route(4, tasks[3], (0, 0, 0))) == [20, 18, 17, 16, 13]
    assert _route_node_ids(build_fixed_return_route(5, tasks[4], (0, 0, 0))) == [20, 18, 17, 16, 5]
    assert _route_node_ids(build_fixed_return_route(6, tasks[5], (0, 0, 0), finish_at_point4=True)) == [20, 18, 17, 16, 13, 4]


def test_three_rows_two_cols_fixed_pickup_routes_follow_previous_return_entry(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")

    assert [
        _route_node_ids(build_fixed_pickup_route(index))
        for index in range(1, 7)
    ] == [
        [4, 9], [5, 7, 10], [13, 4, 6],
        [5, 7, 11], [13, 4, 8], [5, 7, 12],
    ]


def test_three_rows_two_cols_full_workflow_uses_alternating_loading_entries(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)

    loading_route1 = [
        _route_node_ids(build_fixed_loading_route1(
            box_index, tasks[box_index - 1], full_multi_box_workflow=True,
        ))
        for box_index in range(1, 7)
    ]
    loading_route2 = [
        _route_node_ids(build_fixed_loading_route2(
            box_index, tasks[box_index - 1], full_multi_box_workflow=True,
        ))
        for box_index in range(1, 7)
    ]

    assert loading_route1 == [
        [9, 4, 5], [10, 7, 13], [6, 4, 5],
        [11, 7, 13], [8, 4, 5], [12, 7, 13],
    ]
    assert loading_route2 == [
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
        [5, 16, 17, 18, 20], [13, 16, 17, 18, 20],
    ]


def test_relocation_transitions_keep_curve_at_loading_entry(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")

    def route(nodes):
        return [(node, (float(node), 0.0, 0.0), route_type)
                for node, route_type in nodes]

    boxes = {
        1: {"pickup_route": route([(5, 2), (4, 0), (9, 0)]),
            "loading_route2": route([(5, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
        2: {"pickup_route": route([(13, 2), (7, 0), (10, 0)]),
            "loading_route2": route([(13, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
        3: {"pickup_route": route([(13, 2), (4, 0), (6, 0)]),
            "loading_route2": route([(5, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
        4: {"pickup_route": route([(5, 2), (7, 0), (11, 0)]),
            "loading_route2": route([(13, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
        5: {"pickup_route": route([(13, 2), (4, 0), (8, 0)]),
            "loading_route2": route([(5, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
        6: {"pickup_route": route([(5, 2), (7, 0), (12, 0)]),
            "loading_route2": route([(13, 2), (16, 0), (17, 0), (18, 0), (20, 0)])},
    }
    expected = {
        (6, 5): ([12, 7, 5], [0, 2]),
        (5, 4): ([8, 4, 13], [0, 2]),
        (4, 3): ([11, 7, 5], [0, 2]),
        (3, 2): ([6, 9, 4, 13], [0, 0, 2]),
        (2, 1): ([10, 7, 5], [0, 2]),
    }
    for pair, (nodes_expected, types_expected) in expected.items():
        nodes = _relocation_transition_nodes(*pair, boxes, "three_rows_two_cols")
        assert [node for node, _pose, _type in nodes] == nodes_expected
        assert [route_type for _node, _pose, route_type in nodes[:-1]] == types_expected


def test_relocation_loading_uses_actual_transition_pose():
    cached = [
        (13, (5.7776, -0.7292, -1.5708), 2),
        (16, (3.7732, -0.0070, -0.0250), 0),
        (17, (1.7763, 0.0430, -0.0200), 0),
        (18, (-3.2157, 0.1430, 0.0), 0),
        (20, (-4.1813, 0.1104, 0.0567), 0),
    ]
    actual = (5.8589, -0.7528, -2.334979)
    rows = _route_point_rows(_relocation_route_from_cached(cached, actual))
    assert rows[0][:3] == (13, actual, 2)
    assert [row[0] for row in rows] == [13, 16, 17, 18, 20]


def test_fixed_standalone_three_rows_two_cols_keeps_previous_loading_entries(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)

    assert _route_node_ids(build_fixed_loading_route1(3, tasks[2])) == [6, 4, 5]
    assert _route_node_ids(build_fixed_loading_route2(3, tasks[2])) == [5, 16, 17, 18, 20]
    assert _route_node_ids(build_fixed_loading_route1(4, tasks[3])) == [11, 7, 13]
    assert _route_node_ids(build_fixed_loading_route2(4, tasks[3])) == [13, 16, 17, 18, 20]


def test_two_rows_three_cols_keeps_previous_loading_entries_in_full_workflow(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "two_rows_three_cols")
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)

    assert _route_node_ids(build_fixed_loading_route1(
        3, tasks[2], full_multi_box_workflow=True,
    )) == [6, 4, 13]
    assert _route_node_ids(build_fixed_loading_route2(
        4, tasks[3], full_multi_box_workflow=True,
    )) == [5, 16, 17, 18, 20]


def test_multi_box_workflow_marks_each_box_as_full_workflow(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    monkeypatch.setitem(CONFIG, "CarriageAngle", 0.0)
    monkeypatch.setitem(CONFIG, "CarriageLength", 6.0)
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    full_workflow_flags = []

    def fake_run_one_box_cycle(ws, task, timeout, task_index, adjust_distance, **kwargs):
        full_workflow_flags.append(kwargs["full_multi_box_workflow"])
        return 0.08, task.point_20

    monkeypatch.setattr(workflow, "_run_one_box_cycle", fake_run_one_box_cycle)

    workflow.run_multi_box_workflow("ws", tasks, timeout=10)

    assert full_workflow_flags == [True] * 6


def test_fixed_standalone_pickup_routes_start_at_current_point_and_are_straight(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")

    expected_routes = {
        1: [2, 4, 9],
        2: [2, 7, 10],
        3: [2, 4, 6],
        4: [2, 7, 11],
        5: [2, 4, 8],
        6: [2, 7, 12],
    }
    for box_index, expected in expected_routes.items():
        writes = build_fixed_standalone_pickup_route(
            box_index, current_pose=(1.0, 2.0, 0.0)
        )
        assert _route_node_ids(writes) == expected
        assert [write["data"][0] for write in writes
                if write["address"] == "253"] == [0, 0, 0]


def test_fixed_standalone_loading_is_split_after_initial_pickup_route(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[1]
    started_routes = []

    monkeypatch.setattr(
        workflow, "start_route",
        lambda ws, writes: started_routes.append(writes),
    )
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: {
        "x": 1.0, "y": 2.0, "yaw": 0.0,
    })
    for setter in (
        "set_fixed_pickup_parameters",
        "set_fixed_loading_route1_parameters",
        "set_fixed_loading_route2_parameters",
        "set_fixed_return_parameters",
    ):
        monkeypatch.setattr(workflow, setter, lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)

    run_standalone_box_workflow(
        "ws", task, (1.0, 2.0, 0.0), timeout=10,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 7, 10],
        [10, 7, 13],
        [13, 16, 17, 18, 20],
        [20, 18, 17, 16, 13],
    ]


def test_route_error_10020_is_recognized_from_both_status_fields():
    assert route_control._status_has_explicit_error(
        {"errorcode": [], "errcode": 10020}
    )
    assert route_control._status_has_explicit_error(
        {"errorcode": [10020], "errcode": 0}
    )


def test_fixed_mode_route_types_and_pickup_parameters(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    tasks = build_box_tasks(
        (10.0, 20.0, 0.0), (0.0, 2.1, 1.05, 0.0, 2.1, 1.05), 6.0
    )
    pickup_types = [write["data"][0] for write in build_fixed_pickup_route(2)
                    if write["address"] == "253"]
    pickup_types_3 = [write["data"][0] for write in build_fixed_pickup_route(3)
                      if write["address"] == "253"]
    pickup_types_5 = [write["data"][0] for write in build_fixed_pickup_route(5)
                      if write["address"] == "253"]
    pickup_types_4 = [write["data"][0] for write in build_fixed_pickup_route(4)
                      if write["address"] == "253"]
    pickup_types_6 = [write["data"][0] for write in build_fixed_pickup_route(6)
                      if write["address"] == "253"]
    loading_types = [write["data"][0] for write in build_fixed_loading_route2(2, tasks[1])
                     if write["address"] == "253"]
    loading_types_3 = [write["data"][0] for write in build_fixed_loading_route2(3, tasks[2])
                       if write["address"] == "253"]
    loading_types_6 = [write["data"][0] for write in build_fixed_loading_route2(6, tasks[5])
                       if write["address"] == "253"]
    assert pickup_types == [2, 0, 0]
    assert pickup_types_3 == [2, 0, 0]
    assert pickup_types_5 == [2, 0, 0]
    assert pickup_types_4 == [2, 0, 0]
    assert pickup_types_6 == [2, 0, 0]
    # POINT_13->POINT_16为圆弧；POINT_16->POINT_17、POINT_17->POINT_18、
    # POINT_18->POINT_20为直线。
    assert loading_types == [2, 0, 0, 0, 0]
    assert loading_types_3 == [2, 0, 0, 0, 0]
    assert loading_types_6 == [2, 0, 0, 0, 0]

    calls = []
    monkeypatch.setattr(route_control, "write_table_float",
                        lambda ws, address, value: calls.append((address, value)))
    parameter_addresses = (
        ("220", "最大速度"), ("224", "最大转向角时线速度"),
        ("600", "基本加速度"), ("604", "基本减速度"),
        ("608", "舵轮加速度"), ("60C", "最大减速距离"),
        ("610", "一级减速距离"), ("614", "一级减速速度"),
        ("618", "二级减速距离"), ("61C", "二级减速速度"),
    )
    for setter, stage in (
        (set_fixed_approach_parameters, "approach"),
        (set_fixed_pickup_parameters, "pickup"),
        (set_fixed_loading_route1_parameters, "loading_route1"),
        (set_fixed_loading_route2_parameters, "loading_route2"),
        (set_fixed_return_parameters, "return"),
        (set_fixed_finish_parameters, "final_return"),
    ):
        calls.clear()
        setter("ws")
        expected = CONFIG["fixed_route_parameters"][stage]
        assert calls == [(address, expected[name])
                         for address, name in parameter_addresses]


def test_camera_flow_uses_dynamic_pickup_and_first_box_pid(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]
    pose = parse_camera_pickup_message(_camera_message(), 1)
    started_routes = []
    fork_targets = []

    monkeypatch.setattr(workflow, "read_car_pose_from_ws",
                        lambda ws: {"x": 1.0, "y": 2.0, "yaw": 0.0})
    monkeypatch.setattr(workflow, "start_route",
                        lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_return_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_loading_route2_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "drive_to_point_with_right_wall", lambda *args, **kwargs: None)
    monkeypatch.setattr(workflow, "set_fork_height",
                        lambda ws, target: fork_targets.append(target))
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(workflow, "calc_LR_Distance",
                        lambda *args, **kwargs: {"right": {"exists": False}, "left": {"exists": False}})

    workflow.move_from_current_to_points(
        "ws", point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16,
        measure_adjust_distance=False, task_index=1, camera_pose=pose,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4], [4, 55, 1], [1, 55, 5], [5, 16, 17, 18, 20],
    ]
    assert fork_targets == [0.08]


def test_camera_flow_uses_complete_loading_route_for_later_box(monkeypatch):
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    pose = parse_camera_pickup_message(_camera_message(2), 2)
    started_routes = []
    fork_targets = []

    monkeypatch.setattr(workflow, "read_car_pose_from_ws",
                        lambda ws: {"x": 1.0, "y": 2.0, "yaw": 0.0})
    monkeypatch.setattr(workflow, "start_route",
                        lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_pickup_return_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_camera_loading_route2_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height",
                        lambda ws, target: fork_targets.append(target))
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)

    workflow.move_from_current_to_points(
        "ws", point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16,
        measure_adjust_distance=False, task_index=2, camera_pose=pose,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [5, 4], [4, 55, 1], [1, 55, 13], [13, 16, 17, 18, 20],
    ]
    assert fork_targets == [0.08]


def _camera_row_message(row_index):
    start = (row_index - 1) * 2
    racks = []
    for local_index, agv_y in enumerate((-0.4, 0.6), start=1):
        global_index = start + local_index
        racks.append({
            "rack_index_in_row": local_index,
            "rack_name": f"r{row_index}{local_index}",
            "global_rack_name": f"rack_{global_index}",
            "agv_b_y_m": agv_y,
            "prepoint_55": {"point_id": 55, "x": 9.0, "y": 1.0, "theta": 0.2},
            "pickup_point_1": {"point_id": 1, "x": 10.5, "y": 1.0, "theta": 0.2},
        })
    return json.dumps({
        "protocol": "RACK_PICKUP_ROW_POSES_V2",
        "coordinate_type": "float_meter_rad",
        "row_index": row_index,
        "row_rack_counts": [2, 2, 2],
        "rack_count": 2,
        "prepoint_id": 55,
        "pickup_point_id": 1,
        "racks": racks,
    })


def test_camera_row_protocol_maps_all_three_rows():
    for row_index, expected in ((1, (1, 2)), (2, (3, 4)), (3, (5, 6))):
        parsed = parse_camera_row_message(_camera_row_message(row_index), row_index)
        assert tuple(parsed) == expected
        assert all(p.prepoint_5[0] == 9.0 for p in parsed.values())


@pytest.mark.parametrize("field, value, message", [
    ("protocol", "RACK_PICKUP_POSE_V1", "protocol"),
    ("row_index", 2, "row_index"),
    ("coordinate_type", "float_meter_deg", "coordinate_type"),
])
def test_camera_row_protocol_rejects_invalid_header(field, value, message):
    payload = json.loads(_camera_row_message(1))
    payload[field] = value
    with pytest.raises(ValueError, match=message):
        parse_camera_row_message(json.dumps(payload), 1)


def test_camera_row_session_reuses_second_box_without_new_row():
    session = CameraRowSession()
    session.store(1, parse_camera_row_message(_camera_row_message(1), 1))
    assert session.get(1).rack_index == 1
    assert session.get(2).rack_index == 2
    assert session.get(3) is None
    with pytest.raises(ValueError, match="重复"):
        session.store(1, {})


def test_camera_row_entry_sequence_is_separate_from_loading_entry():
    assert [get_camera_approach_entry(i)[0] if get_camera_approach_entry(i) else None
            for i in range(1, 7)] == [None, 5, 13, 5, 13, 5]
    assert [get_camera_loading_entry(i)[0] for i in range(1, 7)] == [5, 13, 5, 13, 5, 13]


def test_camera_entries_use_fixed_points_not_legacy_camera_point13():
    """camera 的入口坐标必须与 fixed 完全一致，不能回退到旧 POINT_13。"""
    from agv_base_driver.FirstAutoTestV8.config import FIXED_POINT_13, POINT_5, POINT_13

    assert get_camera_loading_entry(1) == (5, POINT_5)
    assert get_camera_loading_entry(2) == (13, FIXED_POINT_13)
    assert get_camera_approach_entry(3) == (13, FIXED_POINT_13)
    assert get_camera_approach_entry(5) == (13, FIXED_POINT_13)
    assert get_camera_loading_entry(2)[1] != POINT_13


def test_camera_six_box_entry_route_coordinates_are_fixed_points():
    """所有 camera 入口/返回路线均写入 fixed 5/13 实际坐标。"""
    from agv_base_driver.FirstAutoTestV8.config import FIXED_POINT_13, POINT_5, POINT_13

    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    pose = parse_camera_row_message(_camera_row_message(1), 1)[1]
    for box_index in range(1, 7):
        entry_node, entry_point = get_camera_loading_entry(box_index)
        assert entry_point == (POINT_5 if entry_node == 5 else FIXED_POINT_13)
        loading = build_camera_loading_route2(box_index, task)
        loading_ids = _route_node_ids(loading)
        loading_poses = _route_node_poses(loading)
        assert loading_ids[0] == entry_node
        assert loading_poses[0] == list(entry_point)
        returned = build_camera_return_route(
            task, (10.0, 20.0, 0.0), entry_node, POINT_13
        )
        returned_ids = _route_node_ids(returned)
        returned_poses = _route_node_poses(returned)
        assert returned_ids[-1] == entry_node
        assert returned_poses[-1] == list(entry_point)

        if box_index % 2 == 0:
            pickup = build_camera_entry_pickup_route(
                pose, 5, POINT_13, box_index=box_index
            )
            pickup_ids = _route_node_ids(pickup)
            pickup_poses = _route_node_poses(pickup)
            assert pickup_ids[0] == 5
            assert pickup_poses[0] == list(POINT_5)


def test_camera_route_entry_nodes_follow_six_box_sequence():
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    pose = parse_camera_row_message(_camera_row_message(1), 1)[1]
    for box_index, approach_node, loading_node in (
        (1, 2, 5), (2, None, 13), (3, 13, 5),
        (4, None, 13), (5, 13, 5), (6, None, 13),
    ):
        point_4 = (6.2225 + ((box_index - 1) // 2) * 1.4, 1.53981, -3.05287)
        if box_index == 1:
            approach = build_standalone_approach_route((1.0, 2.0, 0.0), box_index, point_4)
            assert _route_node_ids(approach) == [2, 4]
        elif approach_node is not None:
            approach = build_camera_entry_to_point4_route(
                approach_node, get_camera_approach_entry(box_index)[1], point_4,
                intermediate_point_4=(6.2225, 1.53981, -3.099),
            )
            assert _route_node_ids(approach) == [approach_node, 4, 4]
        assert _route_node_ids(build_camera_return_route(
            task, (10.0, 20.0, 0.0), loading_node,
            get_camera_loading_entry(box_index)[1],
        ))[-1] == loading_node


def test_camera_row_approach_passes_through_original_point4():
    from agv_base_driver.FirstAutoTestV8.config import FIXED_POINT_13, POINT_4

    for box_index, row_x in ((3, 7.6225), (5, 9.0225)):
        target = (row_x, POINT_4[1], POINT_4[2])
        route = build_camera_entry_to_point4_route(
            13, FIXED_POINT_13, target, intermediate_point_4=POINT_4
        )
        assert _route_node_ids(route) == [13, 4, 4]
        assert _route_node_poses(route) == [
            list(FIXED_POINT_13), list(POINT_4), list(target)
        ]
        assert [write["data"][0] for write in route if write["address"] == "253"] == [2, 0, 0]


def test_camera_non_row_approach_keeps_two_point_route():
    route = build_camera_entry_to_point4_route(
        13, (999.0, 999.0, 0.0), (7.6225, 1.53981, -3.099)
    )
    assert _route_node_ids(route) == [13, 4]


def test_lidar_geometry_helpers():
    assert abs(normalize_angle(3 * math.pi) - math.pi) < 1e-8
    assert abs(angle_difference(-math.pi + 0.1, math.pi - 0.1) - 0.2) < 1e-8
    assert np.allclose(line_intersection((1, 0, -1), (0, 1, -2)), [1, 2])


def test_scan_conversion_uses_configured_scan_parameters():
    original = CONFIG.copy()
    try:
        CONFIG.update(
            range_min=0.1,
            range_max=2.0,
            angle_start=-math.pi / 2,
            increment=math.pi / 2,
        )
        points = scan_to_xy([1000, 1000, float("nan")])
    finally:
        CONFIG.clear()
        CONFIG.update(original)

    assert len(points) == 2
    assert np.allclose([points[0]["x"], points[0]["y"]], [0, -1])


def test_route_payload_and_coordinate_transform():
    transformed = transform_points([[1, 0]], origin=(2, 3), angle=math.pi / 2)
    writes = build_route([(1, (1, 2, 0), 0), (2, (3, 4, 1), 2)])

    assert np.allclose(transformed, [[2, 4]])
    assert writes[0]["data"] == [1]
    assert writes[-1]["data"] == [1]
    assert [write["data"][3] for write in writes if write["address"] == "260"] == [
        pytest.approx(0.04), pytest.approx(0.04),
    ]


def test_point18_to_point20_distance_is_half_meter_for_manual(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0,), 6.0)[0]
    assert np.isclose(task.point_20[0] - task.point_18[0], -0.5)


def test_point18_to_point20_distance_is_half_meter_for_camera(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0,), 6.0)[0]
    assert np.isclose(task.point_20[0] - task.point_18[0], -0.5)


def test_point18_to_point20_distance_is_one_meter_for_fixed(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0,), 6.0)[0]
    assert np.isclose(task.point_20[0] - task.point_18[0], -1.0)


def test_get_agv_status_parses_controller_response():
    class FakeWebSocket:
        def __init__(self):
            self.sent = []

        def send(self, payload):
            self.sent.append(payload)

        def settimeout(self, timeout):
            pass

        def recv(self):
            return (
                '{"cmd":"agvStatus_result","data":'
                '{"movement":1,"goalfinish":0,"currentpathsize":5}}'
            )

    ws = FakeWebSocket()
    status = get_agv_status(ws)

    assert status == {"movement": 1, "goalfinish": 0, "currentpathsize": 5}
    assert ws.sent == ['{"cmd": "getAgvStatus"}']


def test_box_task_contains_dynamic_route_points():
    task = BoxTask((1, 2, 0), (3, 4, 0), (5, 6, 0), (7, 8, 0))
    assert task.point_20 == (1, 2, 0)
    assert task.point_16 == (7, 8, 0)


def test_three_box_points_follow_carriage_lateral_direction():
    base_point = (10.0, 20.0, 0.0)
    tasks = build_box_tasks(base_point, (0.0, 2.1, 1.05), 6.0)

    assert np.allclose(tasks[0].point_20, [10.0, 20.0, 0.0])
    assert np.allclose(tasks[1].point_20, [10.0, 22.1, 0.0])
    assert np.allclose(tasks[2].point_20, [10.0, 21.05, 0.0])
    assert np.allclose(
        tasks[2].point_20[:2],
        np.mean([tasks[0].point_20[:2], tasks[1].point_20[:2]], axis=0),
    )


def test_subsequent_boxes_include_point18_for_complete_loading_route(monkeypatch):
    # 默认配置为 fixed，固定模式使用1m的POINT_18预对准距离。
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    tasks = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)

    assert tasks[0].point_18 is not None
    assert tasks[1].point_18 is not None
    assert tasks[2].point_18 is not None
    assert np.isclose(tasks[1].point_18[0], 11.0)
    assert np.isclose(tasks[0].point_16[1], 20.2)
    assert np.isclose(tasks[1].point_16[1], 21.95)
    assert np.isclose(tasks[2].point_16[1], 21.05)
    assert tasks[1].point16_to_17_route_type == 0
    assert tasks[1].point17_to_18_route_type == 0
    assert tasks[2].point16_to_17_route_type == 0
    assert tasks[2].point17_to_18_route_type == 0
    assert np.isclose(
        tasks[1].point_16[2],
        reversed_heading_towards(tasks[1].point_16, tasks[1].point_17),
    )
    assert np.isclose(
        tasks[2].point_16[2],
        reversed_heading_towards(tasks[2].point_16, tasks[2].point_17),
    )
    assert np.isfinite(tasks[1].point_17[2])
    assert np.isfinite(tasks[2].point_17[2])
    assert np.isclose(tasks[1].point16_lateral_offset, CONFIG["second_box_point16_lateral_offset"])
    assert np.isclose(tasks[1].point18_lateral_offset, 2.1)
    assert tasks[0].wait_mode == "radar"
    assert (tasks[0].wait_left_flag, tasks[0].wait_right_flag) == (True, False)
    assert (tasks[1].wait_left_flag, tasks[1].wait_right_flag) == (False, True)
    assert tasks[2].wait_mode == "no_radar"


def test_second_box_point16_uses_direct_coordinates_and_point17_is_midpoint():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]

    assert np.allclose(task.point_16[:2], [18.0, 21.95])
    assert np.allclose(task.point_17[:2], [16.0, 22.0])
    assert np.allclose(task.point_17[:2], [16.0, 22.0])
    assert np.isclose(task.point_16[0], task.point_20[0] + 8.0)
    assert np.isclose(task.point_16[1], task.point_20[1] - 0.15)


def test_second_box_direct_point16_does_not_rotate_offsets():
    point_20 = (-5.67, 1.1053, 0.032)
    task = workflow.build_box_task(
        point_20, 2.1, 6.0, box_index=2, target_point_20=point_20
    )

    assert np.allclose(task.point_16[:2], [2.2651147, 0.9553])


def test_first_box_loading_route_is_printed(capsys):
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]

    print_first_box_loading_route(task)

    output = capsys.readouterr().out
    assert "POINT_5" in output
    assert "POINT_16" in output
    assert "POINT_17" in output
    assert "POINT_18" in output
    assert "POINT_20" in output
    assert "POINT_18->POINT_20(右墙PID)" in output


def test_wait_mode_dispatches_radar_or_no_radar(monkeypatch):
    calls = []

    monkeypatch.setattr(
        workflow,
        "wait_until_stopped",
        lambda ws, timeout, left, right: calls.append(
            ("radar", ws, timeout, left, right)
        ),
    )
    monkeypatch.setattr(
        workflow,
        "wait_until_stopped2",
        lambda ws, timeout: calls.append(("no_radar", ws, timeout)),
    )

    wait_for_route_stop("ws", 10, "radar", True, False)
    wait_for_route_stop("ws", 10, "no_radar", False, False)

    assert calls == [
        ("radar", "ws", 10, True, False),
        ("no_radar", "ws", 10),
    ]


def test_subsequent_point17_heading_rotates_with_carriage_yaw(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    tasks = build_box_tasks((10.0, 20.0, math.pi / 2), (0.0, 2.1, 1.05), 6.0)

    for task in tasks[1:]:
        assert np.isclose(
            task.point_17[2],
            reversed_heading_towards(task.point_17, task.point_20),
        )


def test_right_offset_rotates_with_carriage_yaw():
    point = offset_point_to_right((1.0, 2.0, math.pi / 2), 2.1)
    assert np.allclose(point, [-1.1, 2.0, math.pi / 2])


def test_right_offset_uses_verified_field_direction():
    point = offset_point_to_right((1.0, 2.0, 0.0), 2.1)
    assert np.allclose(point, [1.0, 4.1, 0.0])


def test_point16_heading_is_reversed_for_second_and_third_boxes_only(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    tasks = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)

    assert np.isclose(
        tasks[1].point_16[2],
        reversed_heading_towards(tasks[1].point_16, tasks[1].point_17),
    )
    assert np.isclose(
        tasks[2].point_16[2],
        reversed_heading_towards(tasks[2].point_16, tasks[2].point_17),
    )
    assert np.isclose(tasks[0].point_16[2], tasks[0].point_20[2])


def test_next_box_point20_uses_actual_placements_for_middle_box():
    first_actual = (10.0, 20.0, 0.02)
    second_actual = (9.9, 22.25, 0.04)
    target = calculate_next_box_point_20(
        [(0.0, first_actual), (2.1, second_actual)],
        1.05,
    )

    assert np.allclose(target[:2], [9.95, 21.125])
    assert np.isclose(target[2], 0.03)


def test_subsequent_task_generates_point18():
    base = (10.0, 20.0, 0.0)
    actual_target = (9.95, 21.125, 0.03)
    task = workflow.build_box_task(
        base,
        1.05,
        6.0,
        box_index=3,
        target_point_20=actual_target,
    )
    assert task.point_18 is not None


def test_multi_box_workflow_rebuilds_tasks_from_actual_placements(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    planned_tasks = build_box_tasks(
        (10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0
    )
    actual_placements = [
        (10.0, 20.0, 0.01),
        (9.9, 22.3, 0.02),
        (9.95, 21.15, 0.015),
    ]
    executed_tasks = []

    monkeypatch.setitem(CONFIG, "CarriageLength", 6.0)
    monkeypatch.setattr(workflow, "get_point_4_confirmation_mode", lambda: "manual")

    def fake_run_one_box_cycle(ws, task, timeout, task_index, adjust_distance, **kwargs):
        executed_tasks.append(task)
        actual_pose = actual_placements[task_index - 1]
        return 0.08, actual_pose

    monkeypatch.setattr(workflow, "_run_one_box_cycle", fake_run_one_box_cycle)

    workflow.run_multi_box_workflow("ws", planned_tasks, timeout=10)

    assert np.allclose(
        executed_tasks[1].point_20,
        offset_point_to_right(actual_placements[0], 2.1),
    )
    assert np.allclose(executed_tasks[2].point_20[:2], [9.95, 21.15])


def test_reversed_heading_is_normalized():
    start = (0.0, 0.0, 0.0)
    end = (-1.0, 0.0, 0.0)

    assert np.isclose(heading_towards(start, end), math.pi)
    assert np.isclose(reversed_heading_towards(start, end), 0.0)


def _route_node_ids(writes):
    return [write["data"][0] for write in writes if write["address"] == "24c"]


def _route_node_poses(writes):
    return [write["data"][:3] for write in writes if write["address"] == "260"]


def _assert_loading_route_headings(writes):
    node_poses = _route_node_poses(writes)
    node_ids = _route_node_ids(writes)
    expected_headings = []
    for index, (node_id, start, end) in enumerate(
        zip(node_ids, node_poses, node_poses[1:])
    ):
        expected_headings.append(
            reversed_heading_towards(start, end)
            if node_id in (16, 17, 18)
            else heading_towards(start, end)
        )
    expected_headings.append(
        node_poses[-1][2] if node_ids[-1] == 20
        else reversed_heading_towards(node_poses[-2], node_poses[-1])
        if node_ids[-1] in (16, 17, 18)
        else heading_towards(node_poses[-2], node_poses[-1])
    )
    assert [pose[2] for pose in node_poses] == pytest.approx(expected_headings)


def test_standalone_routes_do_not_include_point_4_pickup_route():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]

    assert _route_node_ids(build_standalone_approach_route((1.0, 2.0, 0.0))) == [2, 4]
    approach_types = [
        write["data"][0]
        for write in build_standalone_approach_route((1.0, 2.0, 0.0))
        if write["address"] == "253"
    ]
    assert approach_types == [0, 0]
    assert _route_node_ids(build_standalone_loading_route(task)) == [5, 16, 17, 18, 20]


def test_standalone_loading_route_keeps_one_combined_route_for_second_box():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    writes = build_standalone_loading_route(task)
    route_types = [write["data"][0] for write in writes if write["address"] == "253"]

    assert route_types == [2, 0, 0, 0, 0]


def test_standalone_third_box_approach_is_curve_but_internal_entry_is_straight():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[2]
    writes = build_standalone_loading_route(task)
    route_types = [write["data"][0] for write in writes if write["address"] == "253"]

    assert route_types == [2, 0, 0, 0, 0]


def test_first_box_loading_route_does_not_repeat_point_4():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]
    writes = build_loading_to_point18_route(task)

    assert _route_node_ids(writes) == [5, 16, 17, 18]


def test_continuous_loading_and_return_routes_have_expected_nodes():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]

    assert _route_node_ids(build_current_to_point5_route((1.0, 2.0, 0.0))) == [2, 4, 5]
    assert _route_node_ids(build_point4_to_point5_route((1.0, 2.0, 0.0))) == [2, 4, 5]
    assert _route_node_ids(build_loading_route(task)) == [5, 16, 17, 18, 20]
    assert _route_node_ids(
        build_return_to_point5_route(task, (10.0, 20.0, 0.0))
    ) == [20, 18, 17, 16, 5, 4]
    assert _route_node_ids(build_point5_to_point4_route((10.0, 20.0, 0.0))) == [5, 4]


def test_loading_routes_write_reverse_heading_for_each_next_segment():
    # 该测试覆盖通用/相机路线的既有方向规则；fixed路线使用其专用
    # 入口方向规则，在下面单独验证。
    monkeypatch = pytest.MonkeyPatch()
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    camera_pose = parse_camera_pickup_message(_camera_message(), 1)

    routes = [
        build_camera_loading_route(camera_pose, task, True),
        build_loading_route(task),
        build_loading_to_point18_route(task),
        build_standalone_loading_route(task),
    ]
    for route in routes:
        _assert_loading_route_headings(route)
    monkeypatch.undo()


def test_fixed_loading_route2_uses_the_fixed_entry_heading_rule(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[1]
    route = build_fixed_loading_route2(2, task)
    poses = _route_node_poses(route)
    ids = _route_node_ids(route)

    assert ids == [13, 16, 17, 18, 20]
    # fixed入口点保持配置中的原始yaw，不随入口->16几何方向重算。
    assert poses[0][2] == pytest.approx(-1.5708)
    assert poses[1][2] == pytest.approx(
        reversed_heading_towards(poses[1], poses[2])
    )
    assert poses[2][2] == pytest.approx(
        reversed_heading_towards(poses[2], poses[3])
    )
    assert poses[3][2] == pytest.approx(
        reversed_heading_towards(poses[3], poses[4])
    )
    assert poses[4][2] == pytest.approx(task.point_20[2])


def test_fixed_return_route_preserves_original_node_headings(monkeypatch):
    """fixed出库只反转节点顺序，不再次按返回方向反转yaw。"""
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    current_pose = (30.0, 40.0, 1.234)

    for box_index, entry_node in ((1, 5), (2, 13)):
        task = tasks[box_index - 1]
        route = build_fixed_return_route(box_index, task, current_pose)
        assert _route_node_ids(route) == [20, 18, 17, 16, entry_node]
        expected_poses = [
            current_pose, task.point_18, task.point_17, task.point_16,
            (5.77757, -2.22915, -1.5708)
            if entry_node == 5 else (5.7776, -0.7292, -1.5708),
        ]
        assert np.allclose(_route_node_poses(route), expected_poses)
        assert [write["data"][0] for write in route if write["address"] == "253"] == [
            0, 0, 0, 2, 2
        ]


def test_loading_route_without_point20_reuses_last_segment_heading(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]
    route = build_loading_to_point18_route(task)
    poses = _route_node_poses(route)

    assert _route_node_ids(route) == [5, 16, 17, 18]
    assert poses[-1][2] == pytest.approx(
        reversed_heading_towards(poses[-2], poses[-1])
    )


def test_loading_route_keeps_point20_heading_parallel_to_carriage_side(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.123), (0.0, 2.1, 1.05), 6.0)[0]
    route = build_loading_route(task)
    poses = _route_node_poses(route)

    assert poses[-1][2] == pytest.approx(task.point_20[2])
    assert poses[-2][2] == pytest.approx(
        reversed_heading_towards(poses[-2], poses[-1])
    )


def test_second_box_transfer_and_loading_routes_use_line_curve():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]

    transfer_types = [
        write["data"][0]
        for write in build_standalone_approach_route_for_task(
            task, (1.0, 2.0, 0.0)
        )
        if write["address"] == "253"
    ]
    loading_types = [
        write["data"][0]
        for write in build_loading_route(task)
        if write["address"] == "253"
    ]

    assert transfer_types == [0, 0]
    assert loading_types == [2, 0, 0, 0, 0]


def test_subsequent_loading_and_return_use_line_curve_segments():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]

    loading_types = [
        write["data"][0]
        for write in build_loading_route(task)
        if write["address"] == "253"
    ]
    return_types = [
        write["data"][0]
        for write in build_return_to_point5_route(task, (10.0, 20.0, 0.0))
        if write["address"] == "253"
    ]

    assert loading_types == [2, 0, 0, 0, 0]
    assert return_types == [0, 0, 0, 2, 2, 0]


def test_first_box_return_keeps_point18():
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]

    assert _route_node_ids(
        build_return_to_point5_route(task, (10.0, 20.0, 0.0))
    ) == [20, 18, 17, 16, 5, 4]


def test_point4_to_point5_uses_line_curve_route_type():
    writes = build_point4_to_point5_route((1.0, 2.0, 0.0))
    route_types = [write["data"][0] for write in writes if write["address"] == "253"]

    assert route_types == [0, 2, 2]


def test_motion_parameter_groups_write_only_required_registers_in_order(monkeypatch):
    calls = []
    monkeypatch.setattr(route_control, "write_table_float",
                        lambda ws, address, value: calls.append((address, value)))

    set_point4_to_point5_motion_parameters("ws")
    assert calls == [("224", 1.0), ("600", 1.0), ("604", 1.0)]
    calls.clear()
    set_loading_motion_parameters("ws")
    assert calls == [("224", 0.25), ("600", 1.0), ("604", 0.05)]
    calls.clear()
    set_return_motion_parameters("ws")
    assert calls == [("224", 1.0), ("600", 1.0), ("604", 1.0)]


def test_point5_to_point4_uses_line_curve_route_type():
    writes = build_point5_to_point4_route((1.0, 2.0, 0.0))
    route_types = [write["data"][0] for write in writes if write["address"] == "253"]

    assert route_types == [2, 2]


def test_start_route_waits_for_previous_route_to_be_idle(monkeypatch):
    states = iter([1, 0])
    writes = []

    monkeypatch.setattr(
        route_control,
        "read_table_u8",
        lambda ws, address: next(states),
    )
    monkeypatch.setattr(
        route_control,
        "table_set",
        lambda ws, route_writes: writes.append(route_writes),
    )
    monkeypatch.setattr(
        route_control,
        "get_agv_status",
        lambda ws: {
            "movement": 1,
            "goalfinish": 0,
            "currentpathsize": 5,
            "doing_self_action": False,
            "errorcode": [],
        },
    )
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)

    route_control.start_route("ws", [{"address": "24c"}])

    assert writes == [
        [{"address": "24c"}],
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    ]


def test_start_route_rejects_controller_that_stays_idle(monkeypatch):
    monkeypatch.setattr(
        route_control,
        "get_agv_status",
        lambda ws: {
            "movement": 0,
            "goalfinish": -2,
            "currentpathsize": 0,
            "doing_self_action": False,
            "errorcode": [60001],
        },
    )
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda ws: None)
    monkeypatch.setattr(route_control, "table_set", lambda ws, writes: None)
    original_verify = route_control.verify_route_started
    monkeypatch.setattr(
        route_control,
        "verify_route_started",
        lambda ws: original_verify(ws, timeout=0.01),
    )

    with pytest.raises(RuntimeError, match="没有真正启动"):
        route_control.start_route("ws", [{"address": "24c"}])


def test_route_start_diagnostic_prints_only_changed_status(monkeypatch, capsys):
    statuses = iter([
        {"movement": 0, "goalfinish": 0, "currentpathsize": 0,
         "errorcode": [], "emgstop": 0, "wheellock": 0},
        {"movement": 0, "goalfinish": 0, "currentpathsize": 0,
         "errorcode": [], "emgstop": 0, "wheellock": 0},
        {"movement": 1, "goalfinish": 0, "currentpathsize": 3,
         "errorcode": [], "emgstop": 0, "wheellock": 0},
    ])
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: next(statuses))
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)
    route_control.set_route_diagnostic_context("13->16->18->20", "loading_route2")

    assert route_control.verify_route_started("ws", timeout=0.1)["movement"] == 1
    output = capsys.readouterr().out
    assert "status=" not in output
    assert "route=13->16->18->20" in output


def test_route_diagnostic_verbose_status_can_be_enabled(monkeypatch, capsys):
    monkeypatch.setitem(CONFIG, "route_diagnostic_verbose_status", True)
    route_control._print_route_diagnostic(
        {"movement": 1, "goalfinish": 0, "currentpathsize": 1,
         "errorcode": [], "errcode": 0}, "测试诊断", force=True
    )
    assert "status={" in capsys.readouterr().out


def test_point20_deviation_uses_xy_distance_and_normalized_yaw(capsys):
    workflow._print_point20_deviation(
        3, (1.0, 2.0, 0.1), (1.3, 2.4, -3.0)
    )
    output = capsys.readouterr().out
    assert "平面偏差距离=0.500000 m" in output
    assert "dx=0.300000 m, dy=0.400000 m" in output
    assert "dyaw=-3.100000 rad" in output


def test_route_start_waits_when_goalfinish_is_minus_two_without_error(monkeypatch):
    statuses = iter([
        {"movement": 0, "goalfinish": -2, "currentpathsize": None,
         "errorcode": []},
        {"movement": 1, "goalfinish": 0, "currentpathsize": 3,
         "errorcode": []},
    ])
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: next(statuses))
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)
    route_control.set_route_diagnostic_context("2->4->9", "fixed_pickup")

    status = route_control.verify_route_started("ws", timeout=0.1)

    assert status["movement"] == 1


def test_route_start_failure_prints_error_status_and_no_restart(monkeypatch, capsys):
    status = {
        "movement": 0, "goalfinish": -2, "currentpathsize": 0,
        "errorcode": [60001], "emgstop": 0, "wheellock": 0,
    }
    ticks = iter([0.0, 0.0, 1.0])
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: status)
    monkeypatch.setattr(route_control.time, "monotonic", lambda: next(ticks))
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)
    route_control.set_route_diagnostic_context("10->7->13", "loading_route1")

    with pytest.raises(RuntimeError, match="没有真正启动"):
        route_control.verify_route_started("ws", timeout=0.01)
    output = capsys.readouterr().out
    assert "errorcode=[60001]" in output
    assert "goalfinish=-2" in output
    assert "currentpathsize=0" in output
    assert "movement=0" in output
    assert "仅检测到残留errorcode=60001，不作为本次路线失败依据" in output


def test_route_start_ctrl_c_prints_cached_status_and_reraises(monkeypatch, capsys):
    status = {
        "movement": 0, "goalfinish": 0, "currentpathsize": 0,
        "errorcode": [], "emgstop": 0, "wheellock": 0,
    }
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: status)
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0)
    monkeypatch.setattr(route_control.time, "sleep",
                        lambda _seconds: (_ for _ in ()).throw(KeyboardInterrupt()))
    route_control.set_route_diagnostic_context("5->7->10", "fixed_pickup")

    with pytest.raises(KeyboardInterrupt):
        route_control.verify_route_started("ws", timeout=1.0)
    output = capsys.readouterr().out
    assert "Ctrl+C中断，最近一次控制器状态" in output
    assert 'status={"currentpathsize": 0' in output


def test_status_10020_during_motion_enters_route_resume_path(monkeypatch):
    status = {
        "movement": 1, "goalfinish": 0, "currentpathsize": 3,
        "errorcode": [10020], "errcode": 0,
    }
    pose = {"x": 1.0, "y": 2.0, "yaw": 0.3}
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws, timeout=5.0: status)
    monkeypatch.setattr(route_control, "read_car_pose_from_ws", lambda *args, **kwargs: pose)
    route_control.set_route_diagnostic_context("5->16->20", "loading_route2")
    with pytest.raises(route_control.RouteDeviationError) as caught:
        route_control._poll_route_status_for_deviation("ws")
    assert caught.value.value == 10020
    assert caught.value.pose == pose


def test_route_stop_goalfinish_minus_two_without_error_is_not_failure(monkeypatch):
    status = {
        "movement": 1, "goalfinish": -2, "currentpathsize": None,
        "errorcode": [],
    }
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: status)

    assert route_control._check_route_stop_status("ws") == status


def test_route_stop_ignores_only_stale_60001(monkeypatch):
    status = {
        "movement": 1, "goalfinish": -2, "currentpathsize": None,
        "errorcode": [60001], "errcode": 0,
    }
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: status)

    assert route_control._check_route_stop_status("ws") == status


@pytest.mark.parametrize("waiter_name", [
    "wait_until_stopped", "wait_until_stopped2",
])
def test_route_completion_does_not_wait_for_lagging_movement(
        monkeypatch, capsys, waiter_name):
    table_states = iter([1, 0])
    status = {"movement": 1, "goalfinish": -2, "errorcode": [60001]}
    status_reads = []
    monkeypatch.setattr(
        route_control, "read_table_u8",
        lambda _ws, address: next(table_states) if address == "211" else 0,
    )
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda _ws: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda _ws: None)
    monkeypatch.setattr(
        route_control, "get_agv_status",
        lambda _ws: status_reads.append(True) or status,
    )
    monkeypatch.setattr(
        route_control, "calc_LR_Distance",
        lambda *_args: {
            "left": {"exists": False}, "right": {"exists": False},
        },
    )
    monkeypatch.setattr(route_control.time, "sleep", lambda _seconds: None)
    route_control.set_route_diagnostic_context(
        "当前点2->16->17->18->20", "turnaround_forward"
    )

    getattr(route_control, waiter_name)("ws", timeout=1.0)

    assert len(status_reads) == 1
    output = capsys.readouterr().out
    assert "车辆已到达路线终点（0x211=0）" in output
    assert "等待底盘真正停车" not in output


def test_route_stop_still_rejects_real_error_with_60001(monkeypatch):
    status = {
        "movement": 0, "goalfinish": -2,
        "errorcode": [60001, 10000], "errcode": 0,
    }
    monkeypatch.setattr(route_control, "get_agv_status", lambda ws: status)

    with pytest.raises(RuntimeError, match="异常停车"):
        route_control._check_route_stop_status("ws")


def test_move_second_box_sends_point5_and_combined_loading_routes(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    started_routes = []

    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: {
        "x": 1.2, "y": 2.1, "yaw": 0.1,
    })
    monkeypatch.setattr(workflow, "set_AGV_vel", lambda *args: None)
    monkeypatch.setattr(workflow, "set_point4_to_point5_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "start_route", lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_point_4_confirmation", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    workflow.move_from_current_to_points(
        "ws",
        point_20=task.point_20,
        point_18=task.point_18,
        point_17=task.point_17,
        point_16=task.point_16,
        measure_adjust_distance=False,
        task_index=2,
        point16_to_17_route_type=task.point16_to_17_route_type,
        point17_to_18_route_type=task.point17_to_18_route_type,
        wait_mode=task.wait_mode,
        wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4], [2, 4, 5], [5, 16, 17, 18, 20],
    ]
    transfer_route_types = [write["data"][0] for write in started_routes[1]
                            if write["address"] == "253"]
    loading_route_types = [
        write["data"][0]
        for write in started_routes[2]
        if write["address"] == "253"
    ]
    assert transfer_route_types == [0, 2, 2]
    assert loading_route_types == [2, 0, 0, 0, 0]


def test_move_first_box_does_not_repeat_point4_after_pickup(monkeypatch):
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[0]
    started_routes = []
    pid_calls = []

    poses = iter([
        {"x": 1.0, "y": 2.0, "yaw": 0.0},
        {"x": 1.0, "y": 2.0, "yaw": 0.0},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
    ])
    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: next(poses))
    monkeypatch.setattr(workflow, "set_AGV_vel", lambda *args: None)
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    monkeypatch.setattr(workflow, "set_point4_to_point5_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "start_route", lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_point_4_confirmation", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(
        workflow,
        "drive_to_point_with_right_wall",
        lambda *args, **kwargs: pid_calls.append((args, kwargs)),
    )

    workflow.move_from_current_to_points(
        "ws",
        point_20=task.point_20,
        point_18=task.point_18,
        point_17=task.point_17,
        point_16=task.point_16,
        measure_adjust_distance=False,
        task_index=1,
        point16_to_17_route_type=task.point16_to_17_route_type,
        wait_mode=task.wait_mode,
        wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4], [2, 4, 5], [5, 16, 17, 18],
    ]
    assert len(pid_calls) == 1


def test_second_box_cycle_uses_continuous_return_without_return_pid(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    started_routes = []

    monkeypatch.setattr(workflow, "move_from_current_to_points", lambda **kwargs: 0.08)
    monkeypatch.setattr(
        workflow,
        "read_car_pose_from_ws",
        lambda ws: {"x": 10.0, "y": 20.0, "yaw": 0.0},
    )
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(workflow, "set_AGV_vel", lambda *args: None)
    monkeypatch.setattr(workflow, "set_point4_to_point5_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "start_route", lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_point_4_confirmation", lambda *args: None)

    _run_one_box_cycle("ws", task, timeout=10, task_index=2, adjust_distance=0.08)

    assert [_route_node_ids(route) for route in started_routes] == [
        [20, 18, 17, 16, 5, 4],
    ]


def test_manual_each_box_confirms_after_approach_and_re_reads_pickup_pose(monkeypatch):
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1), 6.0)[1]
    started_routes = []
    poses = iter([
        {"x": 1.0, "y": 2.0, "yaw": 0.0},
        {"x": 1.0, "y": 2.0, "yaw": 0.0},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
        {"x": 1.2, "y": 2.1, "yaw": 0.1},
    ])
    confirmation_calls = []

    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: next(poses))
    monkeypatch.setattr(workflow, "set_AGV_vel", lambda *args: None)
    monkeypatch.setattr(workflow, "set_point4_to_point5_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "start_route", lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(
        workflow,
        "wait_for_point_4_confirmation",
        lambda box_index: confirmation_calls.append(box_index),
    )

    workflow.move_from_current_to_points(
        "ws", point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16,
        measure_adjust_distance=False, task_index=2,
        point16_to_17_route_type=task.point16_to_17_route_type,
        point17_to_18_route_type=task.point17_to_18_route_type,
        wait_mode=task.wait_mode, wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4], [2, 4, 5], [5, 16, 17, 18, 20],
    ]
    assert confirmation_calls == [2]


def test_manual_multi_box_does_not_confirm_before_next_box_approach(monkeypatch):
    confirmations = []
    cycles = []

    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    monkeypatch.setattr(workflow, "move_from_current_to_points", lambda **kwargs: cycles.append(kwargs))
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: {"x": 1.0, "y": 2.0, "yaw": 0.0})
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "start_route", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_point_4_confirmation", lambda box: confirmations.append(box))

    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1), 6.0)[0]
    workflow._run_one_box_cycle(
        "ws", task, timeout=10, task_index=1, wait_for_next_confirmation=True
    )

    assert confirmations == []


def test_standalone_workflow_starts_two_routes_and_no_split_18_to_20(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual")
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0, 2.1, 1.05), 6.0)[1]
    started_routes = []

    monkeypatch.setattr(workflow, "start_route", lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "set_AGV_vel", lambda *args: None)
    monkeypatch.setattr(workflow, "set_point4_to_point5_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_loading_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_return_motion_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_point_4_confirmation", lambda *args: None)
    monkeypatch.setattr(
        workflow,
        "read_car_pose_from_ws",
        lambda ws: {"x": 10.0, "y": 20.0, "yaw": 0.0},
    )

    run_standalone_box_workflow("ws", task, (1.0, 2.0, 0.0), timeout=10)

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4],
        [2, 4, 5],
        [5, 16, 17, 18, 20],
        [20, 18, 17, 16, 5, 4],
    ]


def test_fixed_standalone_first_box_uses_fixed_point20_and_continuous_loading_route(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    fixed_point20 = (-5.5985, -0.9936, 0.030924)
    task = build_box_task(
        base_point_20=(10.0, 20.0, 0.0), right_offset=0.0,
        carriage_length=6.0, box_index=1, target_point_20=fixed_point20,
    )
    started_routes = []

    monkeypatch.setattr(workflow, "start_route",
                        lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: {
        "x": 1.0, "y": 2.0, "yaw": 0.0,
    })
    monkeypatch.setattr(workflow, "set_fixed_approach_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_pickup_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_loading_route1_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_loading_route2_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_return_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_finish_parameters", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)
    monkeypatch.setattr(
        workflow, "drive_to_point_with_right_wall",
        lambda *args, **kwargs: pytest.fail("独立第1箱不应执行18->20 PID"),
    )

    workflow.run_standalone_box_workflow(
        "ws", task, (1.0, 2.0, 0.0), timeout=10,
        skip_first_box_pid=True,
    )

    assert task.point_20 == fixed_point20
    assert all(np.isfinite(point).all() for point in (
        np.asarray(task.point_16), np.asarray(task.point_17), np.asarray(task.point_18),
    ))
    # 独立第一箱指定固定POINT_20后，16/17/18必须同样以固定终点为
    # 参考生成，不能继续围绕扫描得到的base_point_20构建。
    assert np.linalg.norm(
        np.asarray(task.point_18[:2]) - np.asarray(fixed_point20[:2])
    ) < 1.1
    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4, 9], [9, 4, 5], [5, 16, 17, 18, 20],
        [20, 18, 17, 16, 5],
    ]


def test_fixed_mode_uses_scanned_point20_as_all_box_layout_base(monkeypatch):
    scan_point20 = (10.0, 20.0, 0.5)
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")

    base_point20 = main_module._select_workflow_base_point_20(scan_point20)
    tasks = build_box_tasks(base_point20, None, 6.0)

    assert base_point20 == scan_point20
    assert tasks[0].point_20 == scan_point20
    forward, lateral = workflow.get_box_theoretical_offset(6)
    expected_last_point20 = (
        scan_point20[0] + forward * math.cos(scan_point20[2])
        - lateral * math.sin(scan_point20[2]),
        scan_point20[1] + forward * math.sin(scan_point20[2])
        + lateral * math.cos(scan_point20[2]),
        scan_point20[2],
    )
    assert np.allclose(tasks[5].point_20, expected_last_point20)


def test_manual_and_camera_modes_keep_scan_point20_as_layout_base(monkeypatch):
    scan_point20 = (10.0, 20.0, 0.5)

    for mode in ("manual", "camera"):
        monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", mode)
        assert main_module._select_workflow_base_point_20(scan_point20) == scan_point20


def test_three_rows_two_cols_uses_explicit_center_offsets(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    layout = CONFIG["box_layouts"]["three_rows_two_cols"]
    expected_offsets = tuple(
        (
            float(layout["箱位中心偏移"][index]["前后"]),
            float(layout["箱位中心偏移"][index]["横向"]),
        )
        for index in range(1, 7)
    )

    assert layout["箱位中心偏移"] == {
        index: {"前后": forward, "横向": lateral}
        for index, (forward, lateral) in enumerate(expected_offsets, start=1)
    }
    assert tuple(
        workflow.get_box_theoretical_offset(box_index)
        for box_index in range(1, 7)
    ) == expected_offsets


def test_fixed_grid_point20_uses_carriage_axes_for_center_distances(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    anchor = (10.0, 20.0, 0.37)
    points = [
        _build_fixed_grid_point20(anchor, anchor[2], index)
        for index in range(1, 7)
    ]
    length_axis = np.array([math.cos(anchor[2]), math.sin(anchor[2])])
    width_axis = np.array([-math.sin(anchor[2]), math.cos(anchor[2])])
    for first, second in ((0, 2), (2, 4)):
        delta = np.array(points[second][:2]) - np.array(points[first][:2])
        assert np.linalg.norm(delta) == pytest.approx(1.4)
        assert np.dot(delta, length_axis) == pytest.approx(1.4)
        assert np.dot(delta, width_axis) == pytest.approx(0.0)
    for first, second in ((0, 1), (2, 3), (4, 5)):
        delta = np.array(points[second][:2]) - np.array(points[first][:2])
        assert np.linalg.norm(delta) == pytest.approx(1.08)
        assert np.dot(delta, width_axis) == pytest.approx(1.08)
        assert np.dot(delta, length_axis) == pytest.approx(0.0)


def test_fixed_grid_task_uses_first_actual_anchor_without_rotating_by_later_boxes(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    planned = build_box_tasks((10.0, 20.0, 0.37), None, 6.0)
    anchor = (11.0, 21.0, 0.37)
    second = _build_fixed_grid_task_from_anchor(planned[1], anchor, 0.37, 6.0)
    third = _build_fixed_grid_task_from_anchor(planned[2], anchor, 0.37, 6.0)
    fourth = _build_fixed_grid_task_from_anchor(planned[3], anchor, 0.37, 6.0)
    assert np.linalg.norm(np.array(third.point_20[:2]) - np.array(anchor[:2])) == pytest.approx(1.4)
    assert np.linalg.norm(np.array(second.point_20[:2]) - np.array(anchor[:2])) == pytest.approx(1.08)
    assert np.linalg.norm(np.array(fourth.point_20[:2]) - np.array(third.point_20[:2])) == pytest.approx(1.08)
    assert third.point_20[2] == pytest.approx(anchor[2])


def test_fixed_grid_multi_box_uses_only_first_actual_anchor(monkeypatch):
    """完整 fixed 网格不应被第2箱及后续实际偏差重新旋转。"""
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    monkeypatch.setitem(CONFIG, "CarriageLength", 6.0)
    planned = build_box_tasks((10.0, 20.0, 0.37), None, 6.0)
    actual = [
        (11.0, 21.0, 0.90),
        (99.0, 88.0, -1.20),
        (7.0, 8.0, 0.10),
        (55.0, 66.0, 0.20),
        (123.0, 456.0, 0.30),
        (1.0, 2.0, 0.40),
    ]
    executed = []

    def fake_cycle(ws, task, *args, **kwargs):
        executed.append(task)
        return 0.1, actual[task.box_index - 1]

    monkeypatch.setattr(workflow, "_run_one_box_cycle", fake_cycle)
    monkeypatch.setattr(workflow, "print_point_4_for_box", lambda *args: None)

    workflow.run_multi_box_workflow("ws", planned, timeout=1.0)

    expected = [planned[0].point_20] + [
        _build_fixed_grid_point20(actual[0], 0.37, index)
        for index in range(2, 7)
    ]
    assert [task.point_20 for task in executed] == pytest.approx(expected)
    for task in executed[1:]:
        assert task.point_20[2] == pytest.approx(0.37)


def test_explicit_center_offset_only_changes_its_own_box_point20(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    layout = CONFIG["box_layouts"]["three_rows_two_cols"]
    monkeypatch.setitem(
        layout["箱位中心偏移"], 4, {"前后": 1.60, "横向": 1.15}
    )
    second_box_lateral = layout["箱位中心偏移"][2]["横向"]
    sixth_box_lateral = layout["箱位中心偏移"][6]["横向"]
    base_point20 = (10.0, 20.0, 0.0)
    tasks = build_box_tasks(base_point20, None, 6.0)

    assert np.allclose(tasks[3].point_20, (11.60, 21.15, 0.0))
    assert np.allclose(tasks[0].point_20, (10.0, 20.0, 0.0))
    assert np.allclose(tasks[1].point_20, (10.0, 20.0 + second_box_lateral, 0.0))
    third_box_forward = layout["箱位中心偏移"][3]["前后"]
    assert np.allclose(tasks[2].point_20, (10.0 + third_box_forward, 20.0, 0.0))
    fifth_box_forward = layout["箱位中心偏移"][5]["前后"]
    assert np.allclose(tasks[4].point_20, (10.0 + fifth_box_forward, 20.0, 0.0))
    assert np.allclose(
        tasks[5].point_20,
        (10.0 + layout["箱位中心偏移"][6]["前后"], 20.0 + sixth_box_lateral, 0.0),
    )


def test_three_rows_two_cols_third_box_inner_route_follows_its_point20(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    monkeypatch.setitem(CONFIG, "CarriageAngle", 0.0)
    monkeypatch.setitem(CONFIG, "CarriageLength", 6.0)
    layout = CONFIG["box_layouts"]["three_rows_two_cols"]
    monkeypatch.setitem(
        layout["箱位中心偏移"], 3, {"前后": 2.0, "横向": 0.0}
    )

    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    third_box = tasks[2]

    assert np.isclose(third_box.point_20[0], 12.0)
    assert np.isclose(third_box.point_18[0], third_box.point_20[0] + 1.0)
    assert np.isclose(third_box.point_17[0], third_box.point_20[0] + 6.0)
    assert np.isclose(third_box.point_16[0], third_box.point_20[0] + 8.0)


def test_layout_point20_print_includes_all_explicit_offsets(capsys, monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    base_point20 = (-5.5785, 0.0, 0.030924)
    tasks = build_box_tasks(base_point20, None, 6.0)

    main_module._print_layout_point_20s(base_point20, tasks)

    output = capsys.readouterr().out
    assert "六箱理论POINT_20" in output
    assert "第1箱：前后=0.0000, 横向=0.0000" in output
    assert "第6箱：前后=2.8000, 横向=1.0800" in output


def test_fixed_full_first_box_combines_approach_and_pickup(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "fixed")
    monkeypatch.setitem(CONFIG, "fixed_first_box_use_pid", False)
    task = build_box_tasks((10.0, 20.0, 0.0), (0.0,), 6.0)[0]
    started_routes = []
    parameter_calls = []
    fork_targets = []

    monkeypatch.setattr(workflow, "read_car_pose_from_ws", lambda ws: {
        "x": 1.0, "y": 2.0, "yaw": 0.0,
    })
    monkeypatch.setattr(workflow, "start_route",
                        lambda ws, writes: started_routes.append(writes))
    monkeypatch.setattr(workflow, "wait_for_route_stop", lambda *args: None)
    monkeypatch.setattr(workflow, "set_fixed_approach_parameters",
                        lambda *args: parameter_calls.append("approach"))
    monkeypatch.setattr(workflow, "set_fixed_pickup_parameters",
                        lambda *args: parameter_calls.append("pickup"))
    monkeypatch.setattr(workflow, "set_fixed_loading_route1_parameters",
                        lambda *args: parameter_calls.append("loading_route1"))
    monkeypatch.setattr(workflow, "set_fixed_loading_route2_parameters",
                        lambda *args: parameter_calls.append("loading_route2"))
    monkeypatch.setattr(workflow, "set_fork_height",
                        lambda ws, height: fork_targets.append(height))
    monkeypatch.setattr(workflow, "wait_for_fork", lambda *args: None)

    workflow.move_from_current_to_points(
        "ws", point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16,
        measure_adjust_distance=False, task_index=1,
    )

    assert [_route_node_ids(route) for route in started_routes] == [
        [2, 4, 9], [9, 4, 5], [5, 16, 17, 18, 20],
    ]
    assert parameter_calls == ["pickup", "loading_route1", "loading_route2"]
    assert fork_targets == [0.08]
    assert workflow._route_parameter_profile("fixed_pickup", "当前点->4->9") == "fixed_pickup"


def test_selected_workflow_dispatches_all_modes(monkeypatch):
    calls = []
    monkeypatch.setattr(main_module, "run_multi_box_workflow", lambda *args, **kwargs: calls.append(0))
    monkeypatch.setattr(main_module, "run_one_box_cycle", lambda *args, **kwargs: calls.append(1))
    monkeypatch.setattr(main_module, "run_standalone_box_workflow", lambda *args, **kwargs: calls.append(args[1].box_index))
    tasks = [BoxTask((0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0), box_index=index) for index in (1, 2, 3)]

    for box_index in (0, 1, 2, 3):
        main_module.run_selected_workflow("ws", tasks, box_index, (0, 0, 0), timeout=10)

    assert calls == [0, 1, 2, 3]


def test_read_fork_height_reads_table_address_28():
    class FakeWebSocket:
        def __init__(self):
            self.sent = []

        def send(self, message):
            self.sent.append(json.loads(message))

        def settimeout(self, timeout):
            pass

        def recv(self):
            return json.dumps({
                "cmd": "table_reads_result",
                "code": 0,
                "data": [{"address": "28", "value": [0.04]}],
            })

    ws = FakeWebSocket()

    assert read_fork_height(ws, timeout=1) == 0.04
    assert ws.sent == [{
        "cmd": "table",
        "command": "get",
        "reads": [{"address": "28", "len": 4, "type": "float", "cmd": "read"}],
    }]


@pytest.mark.parametrize("height", (0.025, 0.03, 0.035))
def test_pre_scan_fork_guard_accepts_work_height_tolerance(monkeypatch, height):
    commands = []
    monkeypatch.setattr(main_module, "read_fork_height", lambda ws: height)
    monkeypatch.setattr(
        main_module, "set_fork_height", lambda *args: commands.append("set")
    )
    monkeypatch.setattr(
        main_module, "wait_for_fork", lambda *args: commands.append("wait")
    )

    main_module.ensure_fork_lowered_before_scan("ws")

    assert commands == []


def test_pre_scan_fork_guard_lowers_fork_before_scan(monkeypatch):
    calls = []
    monkeypatch.setattr(main_module, "read_fork_height", lambda ws: 0.08)
    monkeypatch.setattr(
        main_module, "set_fork_height",
        lambda ws, target: calls.append(("set", ws, target)),
    )
    monkeypatch.setattr(
        main_module, "wait_for_fork",
        lambda ws, seconds, target: calls.append(("wait", ws, seconds, target)) or 0.0,
    )

    main_module.ensure_fork_lowered_before_scan("ws")

    assert calls == [("set", "ws", 0.03), ("wait", "ws", 10, 0.03)]


def test_pre_scan_fork_guard_failure_does_not_continue(monkeypatch):
    monkeypatch.setattr(
        main_module, "read_fork_height",
        lambda ws: (_ for _ in ()).throw(TimeoutError("读取货叉高度超时")),
    )
    monkeypatch.setattr(
        main_module, "set_fork_height",
        lambda *args: pytest.fail("读取失败时不得下发降叉命令"),
    )

    with pytest.raises(TimeoutError, match="读取货叉高度超时"):
        main_module.ensure_fork_lowered_before_scan("ws")


def test_pre_scan_fork_guard_wait_timeout_does_not_continue(monkeypatch):
    monkeypatch.setattr(main_module, "read_fork_height", lambda ws: 0.08)
    monkeypatch.setattr(main_module, "set_fork_height", lambda *args: None)
    monkeypatch.setattr(
        main_module, "wait_for_fork",
        lambda *args: (_ for _ in ()).throw(TimeoutError("等待货叉到位超时")),
    )

    with pytest.raises(TimeoutError, match="等待货叉到位超时"):
        main_module.ensure_fork_lowered_before_scan("ws")
