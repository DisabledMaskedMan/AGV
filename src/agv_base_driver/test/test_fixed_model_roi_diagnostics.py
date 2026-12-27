"""Focused regression checks for the flat fixed-model scan boundary."""

import math

import pytest

from agv_base_driver.FirstAutoTestV8 import main, runtime
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.core.carriage_model import CarriageModelError
from agv_base_driver.FirstAutoTestV8.core.carriage_model import CarriageModelEstimate


def test_flat_fit_failure_persists_scan_evidence(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setattr(main, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1000], "laser_offset": {"x": 0.94, "y": 0.0, "yaw": 0.0},
    })
    monkeypatch.setattr(main, "read_car_pose_from_ws", lambda _ws, **_kwargs: {
        "x": 1.0, "y": 2.0, "yaw": 0.0,
    })
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: pytest.fail(
        "flat fixed_model must not require controller posture"
    ))
    monkeypatch.setattr(main, "scan_to_xy", lambda _scan: [
        {"x": 3.0, "y": 0.0, "angle": 0.0, "range": 3.0},
        {"x": 3.0, "y": 3.0, "angle": math.pi / 4.0, "range": 4.25},
        {"x": 3.0, "y": 6.0, "angle": math.pi / 2.0, "range": 6.7},
    ])
    monkeypatch.setattr(main, "fit_carriage_model", lambda *_args, **_kwargs: (
        (_ for _ in ()).throw(CarriageModelError(
            "缺少足够覆盖的前墙和侧墙", {"line_candidates": 12}
        ))
    ))

    with pytest.raises(RuntimeError, match="车厢模型置信度不足"):
        main.scan_carriage("table-ws")

    diagnostics = runtime.carriage_model_diagnostics
    assert diagnostics["corner_quality"] == "BAD"
    assert diagnostics["failure_stage"] == "model_fit"
    assert diagnostics["pose_source"] == "table_0x100"
    assert diagnostics["attitude_source"] == "flat_default_zero"
    assert diagnostics["raw_point_counts"] == [3]
    assert diagnostics["roi_point_counts"] == [1]
    assert diagnostics["fused_point_count"] == 1
    assert diagnostics["model_failure_diagnostics"]["line_candidates"] == 12
    assert "point_20" not in diagnostics


def test_flat_success_records_map_independent_corner(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "carriage_yaw_source", "model")
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setitem(CONFIG["carriage_model"], "min_consistent_frames", 1)
    monkeypatch.setitem(CONFIG["carriage_model"], "min_total_inliers", 0)
    monkeypatch.setitem(CONFIG["carriage_model"], "min_front_coverage_m", 0.0)
    monkeypatch.setitem(CONFIG["carriage_model"], "min_side_coverage_m", 0.0)
    raw_pose = {"x": 1.0, "y": 2.0, "yaw": 0.0}
    mapping_pose = dict(raw_pose)
    c, s = math.cos(mapping_pose["yaw"]), math.sin(mapping_pose["yaw"])
    corner = (mapping_pose["x"] + 3.0 * c - s,
              mapping_pose["y"] + 3.0 * s + c)
    monkeypatch.setattr(main, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1000], "laser_offset": {"x": 0.94, "y": 0.0, "yaw": 0.0},
    })
    monkeypatch.setattr(main, "read_car_pose_from_ws", lambda _ws, **_kwargs: {
        "x": 1.0, "y": 2.0, "yaw": 0.0,
    })
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: pytest.fail(
        "flat fixed_model must not require controller posture"
    ))
    monkeypatch.setattr(main, "scan_to_xy", lambda _scan: [
        {"x": 2.06, "y": 1.0, "angle": 0.0, "range": 2.29},
    ])
    monkeypatch.setattr(main, "fit_carriage_model", lambda *_args, **_kwargs:
                        CarriageModelEstimate(
                            front_left=corner, yaw=mapping_pose["yaw"], rms_error_m=0.01,
                            inlier_count=100, front_coverage_m=1.5,
                            left_coverage_m=3.0, right_coverage_m=0.0,
                            point_count=1,
                        ))

    result = main.scan_carriage("table-ws")
    diagnostics = runtime.carriage_model_diagnostics
    assert diagnostics["front_left_sensor_xy"] == pytest.approx((2.06, 1.0))
    assert diagnostics["pose_source"] == "table_0x100"
    assert diagnostics["front_left"] == pytest.approx(corner)
    assert diagnostics["pose_samples"] == [raw_pose]
    assert diagnostics["mapping_pose_samples"] == [mapping_pose]
    assert result.scan_pose == (1.0, 2.0, 0.0)
