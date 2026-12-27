import math
from dataclasses import replace

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8 import fixed_main, main, runtime
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.core.carriage_model import (
    CarriageModelError, CarriageModelEstimate, fit_left_wall_yaw,
)
from agv_base_driver.FirstAutoTestV8.core.configuration import validate_config
from agv_base_driver.FirstAutoTestV8.core.models import CarriageScanResult
from agv_base_driver.FirstAutoTestV8.lidar import point_from_line_distances
from agv_base_driver.FirstAutoTestV8.workflows.turnaround import (
    apply_paired_spacing_compensation, build_turnaround_tasks, calculate_paired_box_residual,
)
from agv_base_driver.FirstAutoTestV8.workflow import build_box_tasks, reversed_heading_towards


MODEL = {
    "length_m": 4.2, "width_m": 2.1, "ransac_threshold_m": 0.025,
    "min_line_inliers": 20, "min_side_coverage_m": 2.5,
    "max_rms_error_m": 0.05, "max_frame_yaw_span_deg": 4.0,
}


def wall_frame(model_yaw=math.pi, left_delta=0.002, right_delta=-0.008):
    corner = np.array((8.5, 0.5))
    axis = np.array((math.cos(model_yaw), math.sin(model_yaw)))
    opposite = corner + 2.1 * np.array((-axis[1], axis[0]))
    along = np.linspace(0.0, 4.2, 180)
    left_yaw = model_yaw + left_delta
    right_yaw = model_yaw + right_delta
    physical_left = corner + along[:, None] * np.array((math.cos(left_yaw), math.sin(left_yaw)))
    physical_right = opposite + along[:, None] * np.array((math.cos(right_yaw), math.sin(right_yaw)))
    points = np.vstack((np.linspace(corner, opposite, 100), physical_left, physical_right))
    estimate = CarriageModelEstimate(
        front_left=tuple(corner), yaw=model_yaw, rms_error_m=0.01,
        inlier_count=len(points), front_coverage_m=2.0,
        left_coverage_m=3.8, right_coverage_m=3.8, point_count=len(points),
        observed_length_m=4.2, observed_side_distance_m=2.1,
    )
    return points, estimate


def fit_wall(points, estimate):
    return fit_left_wall_yaw(
        points, estimate, length_m=4.2, width_m=2.1,
        threshold_m=0.025, min_inliers=20, min_coverage_m=2.5,
        max_rms_error_m=0.05,
    )


@pytest.mark.parametrize("model_yaw", (0.0, 0.7, math.pi - 0.001, -math.pi + 0.001))
def test_physical_left_wall_does_not_use_opposite_side_or_reverse_direction(model_yaw):
    points, estimate = wall_frame(model_yaw)
    before = replace(estimate)
    result = fit_wall(points, estimate)
    difference = main._normalize_yaw(result.yaw - model_yaw)
    assert difference == pytest.approx(0.002, abs=1e-10)
    assert result.inlier_count >= 160
    assert result.coverage_m > 3.5
    assert result.rms_error_m < 1e-10
    assert estimate == before


def test_left_wall_fit_rejects_outliers_near_the_model_wall():
    points, estimate = wall_frame(left_delta=0.0)
    outliers = np.column_stack((np.linspace(8.0, 4.8, 30), np.full(30, 0.56)))
    result = fit_wall(np.vstack((points, outliers)), estimate)
    assert abs(main._normalize_yaw(result.yaw - math.pi)) < 1e-10
    assert result.rms_error_m < 1e-10


@pytest.mark.parametrize("missing", (True, False))
def test_left_wall_failure_does_not_fall_back_to_the_other_side(missing):
    points, estimate = wall_frame()
    if missing:
        points = points[:100].tolist() + points[280:].tolist()
    else:
        points = points[:100].tolist() + points[100:120].tolist() + points[280:].tolist()
    with pytest.raises(CarriageModelError, match="左墙.*重新扫描"):
        fit_wall(points, estimate)


def test_left_wall_yaw_uses_circular_average_and_preserves_model(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", "left_wall")
    pairs = [wall_frame(math.pi, delta) for delta in (-0.002, 0.002)]
    estimate = pairs[0][1]
    selected, diagnostics = main._select_carriage_yaw(pairs, estimate, MODEL)
    assert abs(main._normalize_yaw(selected - math.pi)) < 1e-10
    assert diagnostics["model_yaw_rad"] == estimate.yaw
    assert diagnostics["source"] == "left_wall"
    assert len(diagnostics["left_wall_frames"]) == 2


@pytest.mark.parametrize("source", ("left_wall", "model"))
def test_model_source_can_restore_previous_yaw_even_when_left_wall_is_missing(monkeypatch, source):
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", source)
    points, estimate = wall_frame()
    points = np.vstack((points[:100], points[280:]))
    if source == "left_wall":
        with pytest.raises(CarriageModelError, match="左墙"):
            main._select_carriage_yaw([(points, estimate)], estimate, MODEL)
    else:
        selected, diagnostics = main._select_carriage_yaw([(points, estimate)], estimate, MODEL)
        assert selected == estimate.yaw
        assert diagnostics["left_wall_yaw_rad"] is None
        assert diagnostics["left_wall_failures"]


def test_unknown_yaw_source_is_rejected_before_scanning(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", "right_wall")
    with pytest.raises(ValueError, match="carriage_yaw_source"):
        main.scan_carriage(None)
    with pytest.raises(ValueError, match="carriage_yaw_source"):
        validate_config(CONFIG)


def test_fixed_positions_remain_identical_when_only_carriage_yaw_changes(monkeypatch):
    monkeypatch.setattr(fixed_main, "PLACEMENT_OFFSETS_FOLLOW_YAW", False)
    monkeypatch.setitem(CONFIG, "point20_base", dict(fixed_main.POINT20_BASE))
    tasks_by_yaw = []
    for yaw in (math.pi - 0.003, -math.pi + 0.002):
        base = point_from_line_distances(
            yaw, fixed_main.POINT20_BASE["前后偏移"],
            fixed_main.POINT20_BASE["横向偏移"], (8.5, 0.5),
        )
        base = (*base[:2], base[2] + math.radians(fixed_main.POINT20_BASE.get("yaw偏移", 0.0)))
        scan = CarriageScanResult(base, 4.2, 2.1, yaw, (-2.0, 0.0, 0.0))
        tasks_by_yaw.append(fixed_main._build_fixed_placement_tasks(scan))
    for before, after in zip(*tasks_by_yaw):
        for node in (16, 17, 18, 20):
            assert getattr(after, f"point_{node}")[:2] == pytest.approx(getattr(before, f"point_{node}")[:2])
        assert main._normalize_yaw(after.point_20[2] - before.point_20[2]) == pytest.approx(0.005)
        for node in (16, 17, 18):
            assert getattr(after, f"point_{node}")[2] == pytest.approx(getattr(before, f"point_{node}")[2])


def test_nonfixed_geometry_follows_selected_left_wall_axis(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", "left_wall")
    monkeypatch.setitem(CONFIG, "turnaround_use_yaw_correction", True)
    points, estimate = wall_frame()
    yaw, _ = main._select_carriage_yaw([(points, estimate)], estimate, MODEL)
    monkeypatch.setitem(CONFIG, "CarriageAngle", yaw)
    base = point_from_line_distances(yaw, 0.8, 0.6, estimate.front_left)
    tasks = build_turnaround_tasks(build_box_tasks(base, None, 4.2), carriage_yaw=yaw)
    axis = (math.cos(yaw), math.sin(yaw))
    lateral_axis = (-axis[1], axis[0])
    for task in tasks:
        geometry = CONFIG["turnaround_box_geometry_by_box"][task.box_index]
        longitudinal = sum(geometry[name] for name in (
            "point16_to_point17", "point17_to_point18", "point18_to_point20",
        ))
        delta = np.array(task.point_16[:2]) - np.array(task.point_20[:2])
        assert np.dot(delta, axis) == pytest.approx(longitudinal)
        assert abs(np.dot(delta, lateral_axis)) == pytest.approx(geometry["point16_lateral"])
        assert task.point_20[2] == pytest.approx(base[2])
        for start, end in ((16, 17), (17, 18), (18, 20)):
            point = getattr(task, f"point_{start}")
            following = getattr(task, f"point_{end}")
            assert point[2] == pytest.approx(reversed_heading_towards(point, following))


@pytest.mark.parametrize("source", ("left_wall", "model"))
def test_scan_uses_selected_yaw_for_point20_and_retains_model_validation(monkeypatch, capsys, source):
    points, estimate = wall_frame()
    model = dict(CONFIG["carriage_model"])
    model.update(MODEL)
    model["diagnostic_plots_enabled"] = False
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", source)
    monkeypatch.setitem(CONFIG, "carriage_model", model)
    monkeypatch.setitem(CONFIG, "scan_total_samples", 3)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 3)
    monkeypatch.setitem(CONFIG, "point20_base", {"前后偏移": 0.8, "横向偏移": 0.6, "yaw偏移": 2.0})
    monkeypatch.setitem(CONFIG, "CarriageAngle", CONFIG["CarriageAngle"])
    monkeypatch.setitem(CONFIG, "CarriageLength", CONFIG["CarriageLength"])
    monkeypatch.setitem(CONFIG, "CarriageWidth", CONFIG["CarriageWidth"])
    monkeypatch.setattr(runtime, "carriage_model_diagnostics", None)
    monkeypatch.setattr(main, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1.0], "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    })
    monkeypatch.setattr(main, "read_car_pose_from_ws", lambda *_args, **_kwargs: {
        "x": 0.0, "y": 0.0, "yaw": 0.0,
    })
    monkeypatch.setattr(main, "scan_to_xy", lambda _data: [
        {"x": point[0], "y": point[1], "range": np.linalg.norm(point),
         "angle": math.atan2(point[1], point[0])} for point in points
    ])
    monkeypatch.setattr(main, "_fit_fused_frame_estimate", lambda frames, *_args, **_kwargs: (
        estimate, list(range(len(frames))), np.vstack(frames), [], [estimate] * len(frames),
    ))
    result = main.scan_carriage(None)
    expected_yaw = main._normalize_yaw(estimate.yaw + 0.002) if source == "left_wall" else estimate.yaw
    expected_point = point_from_line_distances(expected_yaw, 0.8, 0.6, estimate.front_left)
    assert result.carriage_angle == pytest.approx(expected_yaw)
    assert result.point_20[:2] == pytest.approx(expected_point[:2])
    assert result.point_20[2] == pytest.approx(expected_point[2] + math.radians(2.0))
    assert CONFIG["CarriageAngle"] == pytest.approx(expected_yaw)
    diagnostics = runtime.carriage_model_diagnostics
    assert diagnostics["front_left"] == estimate.front_left
    assert diagnostics["yaw_selection"]["model_yaw_rad"] == estimate.yaw
    assert diagnostics["yaw_selection"]["source"] == source
    output = capsys.readouterr().out
    assert "车厢航向：三墙=" in output and "左墙=" in output and "差值=" in output


def test_same_row_residual_projects_along_left_wall_without_changing_yaws(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", "left_wall")
    monkeypatch.setitem(CONFIG, "turnaround_use_yaw_correction", True)
    monkeypatch.setitem(CONFIG, "paired_box_spacing_compensation", {
        "include_point20_arrival_error": True, "max_abs_inherited_offset_m": 0.05,
    })
    points, estimate = wall_frame(model_yaw=0.7)
    yaw, _ = main._select_carriage_yaw([(points, estimate)], estimate, MODEL)
    monkeypatch.setitem(CONFIG, "CarriageAngle", yaw)
    tasks = build_turnaround_tasks(build_box_tasks((8.5, 0.5, yaw), None, 4.2), carriage_yaw=yaw)
    axis = np.array((math.cos(yaw), math.sin(yaw)))
    lateral_axis = np.array((-axis[1], axis[0]))
    actual_xy = np.array(tasks[0].point_20[:2]) + 0.2 * axis + 0.07 * lateral_axis
    residual = calculate_paired_box_residual(
        tasks[0], (*actual_xy, tasks[0].point_20[2]), {}, successor_box_index=2,
        carriage_yaw=yaw,
    )
    assert residual["point20_arrival_error_m"] == pytest.approx(0.07)
    assert residual["inherited_offset_m"] == pytest.approx(0.05)
    assert residual["carriage_yaw_rad"] == pytest.approx(yaw)
    shifted, _ = apply_paired_spacing_compensation(tasks[1], tasks[0], residual, carriage_yaw=yaw)
    for node in (16, 17, 18, 20):
        before = getattr(tasks[1], f"point_{node}")
        after = getattr(shifted, f"point_{node}")
        assert np.array(after[:2]) - np.array(before[:2]) == pytest.approx(0.05 * lateral_axis)
        assert after[2] == before[2]
