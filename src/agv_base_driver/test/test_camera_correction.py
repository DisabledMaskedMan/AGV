import math

import pytest

from agv_base_driver.FirstAutoTestV8 import workflow
from agv_base_driver.FirstAutoTestV8.config import CONFIG


def _route_rows(writes):
    return workflow._route_point_rows(writes)


def test_camera_first_pickup_uses_straight_4_to_55():
    pose = workflow.CameraPickupPose(
        1, (7.7, 1.1, -3.09), (9.0, 1.1, -3.09), "{}"
    )
    assert [row[2] for row in _route_rows(
        workflow.build_camera_pickup_route(pose, box_index=1)
    )] == [0, 0, 0]
    assert [row[2] for row in _route_rows(
        workflow.build_camera_pickup_route(pose, box_index=3)
    )] == [0, 0, 0]


def test_camera_direct_offset_mode_uses_first_actual_point_without_rotation():
    old_mode = CONFIG.get("point_4_confirmation_mode")
    old_layout = CONFIG.get("active_box_layout")
    old_correction = CONFIG.get("camera_use_fixed_box_correction")
    try:
        CONFIG["point_4_confirmation_mode"] = "camera"
        CONFIG["active_box_layout"] = "three_rows_two_cols"
        CONFIG["camera_use_fixed_box_correction"] = False
        tasks = workflow.build_box_tasks((10.0, 20.0, math.pi / 2), None, 6.0)
        task = workflow._build_camera_direct_offset_task_from_anchor(
            tasks[3], (10.5, 20.25, 0.4), 6.0
        )
        assert task.point_20[0] == pytest.approx(11.9)
        assert task.point_20[1] == pytest.approx(21.33)
        assert task.point_20[2] == pytest.approx(tasks[3].point_20[2])
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode
        CONFIG["active_box_layout"] = old_layout
        CONFIG["camera_use_fixed_box_correction"] = old_correction


def test_camera_fixed_correction_mode_rotates_configured_offsets():
    old_mode = CONFIG.get("point_4_confirmation_mode")
    old_layout = CONFIG.get("active_box_layout")
    old_correction = CONFIG.get("camera_use_fixed_box_correction")
    try:
        CONFIG["point_4_confirmation_mode"] = "camera"
        CONFIG["active_box_layout"] = "three_rows_two_cols"
        CONFIG["camera_use_fixed_box_correction"] = True
        tasks = workflow.build_box_tasks((10.0, 20.0, math.pi / 2), None, 6.0)
        task = workflow._build_fixed_grid_task_from_anchor(
            tasks[1], (10.5, 20.25, 0.4), 0.4, 6.0
        )
        assert task.point_20[0] == pytest.approx(10.5 - 1.08 * math.sin(0.4))
        assert task.point_20[1] == pytest.approx(20.25 + 1.08 * math.cos(0.4))
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode
        CONFIG["active_box_layout"] = old_layout
        CONFIG["camera_use_fixed_box_correction"] = old_correction
