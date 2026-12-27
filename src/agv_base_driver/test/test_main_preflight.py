import math

from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.main import (
    _parallel_mapping_yaw, confirm_before_scan, print_workflow_preflight,
)
from agv_base_driver.FirstAutoTestV8 import workflow
import pytest


@pytest.fixture(autouse=True)
def _configured_return_points(monkeypatch):
    monkeypatch.setitem(CONFIG, "turnaround_return_points", {
        "odd": (8.0, 3.0, 0.2), "even": (9.0, 4.0, -0.3), "row_x_step_m": -1.35,
    })


class _Recorder:
    csv_path = "/tmp/test-run.csv"
    json_path = "/tmp/test-run.json"


def test_parallel_mapping_yaw_uses_closest_equivalent_heading():
    target = _parallel_mapping_yaw(
        current_yaw=math.radians(179.0), carriage_yaw=math.radians(-2.0),
    )
    error = (target - math.radians(179.0) + math.pi) % (2.0 * math.pi) - math.pi
    assert abs(math.degrees(error)) == pytest.approx(1.0)


def test_removed_configuration_keys_are_not_published():
    removed = {
        "go_straight_action", "turnaround_point_50_id",
        "turnaround_point_55", "turnaround_point_55_id",
        "standalone_first_box_point_20", "second_box_loading_deceleration",
        "relocation_cache_file", "relocation_start_box",
    }
    assert removed.isdisjoint(CONFIG)


def test_preflight_prints_turnaround_mode(capsys):
    old_mode = CONFIG.get("point_4_confirmation_mode")
    old_layout = CONFIG.get("active_box_layout")
    old_correction = CONFIG.get("camera_use_fixed_box_correction")
    try:
        CONFIG["point_4_confirmation_mode"] = "handshake_turnaround"
        CONFIG["active_box_layout"] = "three_rows_two_cols"
        CONFIG["camera_use_fixed_box_correction"] = True
        print_workflow_preflight(_Recorder(), box_index=0)
        output = capsys.readouterr().out
        assert "取货模式：双向ok 原地调头" in output
        assert "流程：扫描后2直行29；交接收到OK后对齐车厢yaw；1～4箱2->16->17->18->20，5～6箱2->17->18->20" in output
        assert "首次扫描后2->29：目标yaw固定0rad；后续29/30使用配置yaw。" in output
        assert "CSV：/tmp/test-run.csv" in output
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode
        CONFIG["active_box_layout"] = old_layout
        CONFIG["camera_use_fixed_box_correction"] = old_correction


def test_cancel_before_scan_returns_false(monkeypatch, capsys):
    monkeypatch.setattr("builtins.input", lambda _prompt: "q")
    assert confirm_before_scan(_Recorder(), box_index=0) is False
    assert "未执行货叉动作和激光雷达扫描" in capsys.readouterr().out


@pytest.mark.parametrize(
    "name,args",
    [
        ("run_one_box_cycle", (None, None)),
        ("run_standalone_box_workflow", (None, None, None)),
        ("run_multi_box_workflow", (None, [])),
        ("run_box_relocation_workflow", (None, {})),
    ],
)
def test_removed_workflow_compatibility_entries_raise_clear_error(name, args):
    with pytest.raises(RuntimeError, match="流程已移除"):
        getattr(workflow, name)(*args)


def test_removed_three_rows_layout_is_not_configured():
    assert CONFIG["active_box_layout"] == "three_rows_two_cols"
    assert set(CONFIG["box_layouts"]) == {"three_rows_two_cols"}
