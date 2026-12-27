"""Safety checks for the fixed-model controller attitude preflight."""

import json

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8 import main, runtime
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.core.carriage_model import CarriageModelEstimate
from agv_base_driver.FirstAutoTestV8.recording import RunRecorder


def _status(posture=None):
    result = {
        "pos": {"x": 1.0, "y": 2.0, "theta": 0.1},
        "version": "test-firmware",
    }
    if posture is not None:
        result["posture"] = posture
    return result


@pytest.mark.parametrize("statuses,expected_attempts", [
    ([_status()] * 3, 3),
    ([_status({"roll": "not-a-number", "pitch": 0.0})] * 3, 3),
])
def test_missing_or_invalid_posture_stops_before_laser(
        monkeypatch, statuses, expected_attempts):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    samples = iter(statuses)
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(main.time, "sleep", lambda _seconds: None)
    monkeypatch.setattr(
        main, "read_laser_from_ws_filter",
        lambda _ws: pytest.fail("姿态预检失败时不得请求激光雷达"),
    )
    monkeypatch.setattr(
        main, "read_laser4_from_ws_filter",
        lambda: pytest.fail("姿态预检失败时不得请求激光雷达"),
    )

    with pytest.raises(RuntimeError, match="姿态预检失败"):
        main.scan_carriage("table-ws")

    diagnostics = runtime.carriage_model_diagnostics
    assert diagnostics["corner_quality"] == "BAD"
    assert diagnostics["failure_stage"] == "attitude_preflight"
    assert len(diagnostics["attitude_preflight_attempts"]) == expected_attempts
    assert all(item["result"] == "failed" for item in diagnostics["attitude_preflight_attempts"])
    assert all(item["controller_version"] == "test-firmware" for item in diagnostics["attitude_preflight_attempts"])
    assert "point_20" not in diagnostics


def test_transient_missing_posture_recovers_without_changing_fit(monkeypatch):
    samples = iter([_status(), _status({"roll": 0.01, "pitch": -0.02})])
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(main.time, "sleep", lambda _seconds: None)

    attempts = main._preflight_controller_attitude("table-ws", CONFIG["carriage_model"])

    assert [item["result"] for item in attempts] == ["failed", "ok"]
    assert attempts[1]["posture_present"] is True


def test_posture_lost_during_scan_stops_without_fit(monkeypatch):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: _status({"roll": 0.0, "pitch": 0.0}))
    monkeypatch.setattr(main, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1.0], "laser_offset": {"x": 0.94, "y": 0.0, "yaw": 0.0},
    })
    monkeypatch.setattr(
        main, "read_agv_pose_attitude_from_ws",
        lambda _ws: (_ for _ in ()).throw(ValueError("getAgvStatus缺少data.posture融合姿态")),
    )
    monkeypatch.setattr(
        main, "fit_carriage_model",
        lambda *_args, **_kwargs: pytest.fail("姿态缺失时不得拟合车厢"),
    )

    with pytest.raises(RuntimeError, match="拒绝输出POINT_20"):
        main.scan_carriage("table-ws")
    assert runtime.carriage_model_diagnostics["failure_stage"] == "scan_attitude"


def test_valid_preflight_keeps_single_fit_and_point20(monkeypatch, capsys):
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "fixed_model")
    monkeypatch.setitem(CONFIG, "scan_total_samples", 1)
    monkeypatch.setitem(CONFIG, "scan_discard_samples", 0)
    monkeypatch.setitem(CONFIG, "scan_min_successful_samples", 1)
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: _status({"roll": 0.0, "pitch": 0.0}))
    monkeypatch.setattr(main, "read_laser4_from_ws_filter", lambda: None)
    monkeypatch.setattr(main, "read_laser_from_ws_filter", lambda _ws: None)
    monkeypatch.setattr(main, "read_laser_packet_from_ws", lambda _ws: {
        "scan": [1.0], "laser_offset": {"x": 0.94, "y": 0.0, "yaw": 0.0},
    })
    monkeypatch.setattr(main, "read_agv_pose_attitude_from_ws", lambda _ws: {
        "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "attitude": {"roll": 0.0, "pitch": 0.0},
    })
    monkeypatch.setattr(main, "scan_to_xy", lambda _scan: [
        {"x": 3.0, "y": 0.0, "range": 3.0, "angle": 0.0},
    ])
    fit_inputs = []

    def fit(points, **_kwargs):
        fit_inputs.append(np.asarray(points))
        return CarriageModelEstimate(
            front_left=(4.0, 1.0), yaw=0.0, rms_error_m=0.01,
            inlier_count=100, front_coverage_m=1.5, left_coverage_m=2.7,
            right_coverage_m=0.0, point_count=len(points),
        )

    monkeypatch.setattr(main, "fit_carriage_model", fit)
    result = main.scan_carriage("table-ws")

    assert len(fit_inputs) == 1
    assert fit_inputs[0][0] == pytest.approx([3.94, 0.0])
    assert result.point_20 == pytest.approx((4.84, 1.6, 0.0))
    assert runtime.carriage_model_diagnostics["attitude_preflight_attempts"][0]["result"] == "ok"
    assert "体素后融合点数=1" in capsys.readouterr().out


def test_failed_preflight_diagnostics_are_json_serializable(monkeypatch, tmp_path):
    monkeypatch.setattr(main, "get_agv_status", lambda _ws: _status())
    monkeypatch.setattr(main.time, "sleep", lambda _seconds: None)
    with pytest.raises(RuntimeError, match="姿态预检失败"):
        main._preflight_controller_attitude("table-ws", CONFIG["carriage_model"])

    recorder = RunRecorder(tmp_path)
    try:
        recorder.record_event(
            "carriage_model_fit", phase="scan", status="failed",
            **runtime.carriage_model_diagnostics,
        )
        stored = json.loads(recorder.json_path.read_text(encoding="utf-8"))
    finally:
        recorder.close()
    event = stored["events"][0]
    assert event["failure_stage"] == "attitude_preflight"
    assert len(event["attitude_preflight_attempts"]) == 3
    assert all(item["response_time"] for item in event["attitude_preflight_attempts"])


def test_legacy_corners_never_calls_attitude_preflight(monkeypatch):
    marker = object()
    monkeypatch.setitem(CONFIG, "carriage_detection_mode", "legacy_corners")
    monkeypatch.setattr(main, "_scan_carriage_legacy", lambda _ws: marker)
    monkeypatch.setattr(
        main, "_preflight_controller_attitude",
        lambda *_args: pytest.fail("旧角点模式不得读取姿态预检"),
    )

    assert main.scan_carriage("table-ws") is marker
