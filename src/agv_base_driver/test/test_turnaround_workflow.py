import math
import json
import time
from copy import deepcopy

import pytest

from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.workflow import build_box_tasks
from agv_base_driver.FirstAutoTestV8.workflows import turnaround
from agv_base_driver.FirstAutoTestV8.core.configuration import validate_config
from agv_base_driver.FirstAutoTestV8.lidar import point_from_line_distances
from agv_base_driver.FirstAutoTestV8 import runtime
from agv_base_driver.FirstAutoTestV8 import route_control, workflow
from agv_base_driver.FirstAutoTestV8.recording import RunRecorder


@pytest.fixture(autouse=True)
def _enable_compensation_for_algorithm_tests(monkeypatch):
    """算法用例显式开启，避免单项测试依赖外部现场配置状态。"""
    monkeypatch.setitem(CONFIG, "turnaround_return_points", {
        "odd": (8.0, 3.0, 0.2), "even": (9.0, 4.0, -0.3), "row_x_step_m": -1.35,
    })
    monkeypatch.setitem(CONFIG["pickup_lateral_compensation"], "enabled", True)
    monkeypatch.setitem(
        CONFIG["paired_box_spacing_compensation"], "enabled", True,
    )


def _nodes(writes):
    """Decode the canonical seven-register node blocks used by build_route."""
    return [
        (int(writes[offset]["data"][0]),
         tuple(float(value) for value in writes[offset + 1]["data"][:3]),
         int(writes[offset + 4]["data"][0]))
        for offset in range(0, len(writes), 7)
    ]


def _point_types(writes):
    """Decode TABLE 0x256 point attributes from canonical node blocks."""
    return [int(writes[offset + 3]["data"][0])
            for offset in range(0, len(writes), 7)]


def _fork_heights(writes):
    """Decode TABLE 0x260 fork heights from canonical node blocks."""
    return [float(writes[offset + 1]["data"][3])
            for offset in range(0, len(writes), 7)]


@pytest.mark.parametrize(
    ("side", "intersects", "expected_clear"),
    [("right", True, True), ("right", False, True),
     ("left", True, False), ("left", False, False)],
)
def test_route_wait_preserves_legacy_laser_stop(monkeypatch, side, intersects,
                                                expected_clear):
    calls = []
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args, **_kwargs: 1)
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda _ws: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda _ws: None)
    monkeypatch.setattr(route_control, "send_emergency_stop", lambda _ws: calls.append("stop"))
    monkeypatch.setattr(route_control, "write_table_u8", lambda _ws, address, value: calls.append((address, value)))
    monkeypatch.setattr(route_control.time, "sleep", lambda _seconds: None)
    laser = {
        "left": {"exists": side == "left", "intersects": intersects,
                 "intersection_point": (0.0, 0.0), "min_distance": 0.01},
        "right": {"exists": side == "right", "intersects": intersects,
                  "intersection_point": (0.0, 0.0), "min_distance": 0.01},
    }
    monkeypatch.setattr(route_control, "calc_LR_Distance", lambda *_args: laser)
    monkeypatch.setitem(CONFIG, "emergency_stop", 0)

    route_control.wait_until_stopped("offline-ws", timeout=0.1)

    assert calls[0] == "stop"
    assert (("1f", 1) in calls) is expected_clear
    assert CONFIG["emergency_stop"] == (1 if expected_clear else 0)


@pytest.mark.parametrize(
    ("deviation", "errorcode", "softpause", "expected"),
    [(1, [], False, "route_deviation"),
     (0, [10020], False, "route_deviation"),
     (0, [10003], True, "soft_stop"),
     (0, [10030], False, "controller_error")],
)
def test_turnaround_snapshot_classifies_controller_signals(
        monkeypatch, deviation, errorcode, softpause, expected):
    events = []

    class Recorder:
        def record_event(self, name, **kwargs):
            events.append((name, kwargs))

    monkeypatch.setattr(
        workflow, "read_table_u8",
        lambda _ws, address, **_kwargs: 0 if address == "211" else deviation,
    )
    monkeypatch.setattr(
        workflow, "get_agv_status",
        lambda _ws, **_kwargs: {
            "errorcode": errorcode, "issoftpause": softpause, "movement": 0,
        },
    )
    workflow._record_turnaround_route_snapshot(
        "offline-ws", Recorder(), 1, "turnaround_forward", "2->20",
        actual=(1.0, 2.0, 0.0),
    )

    assert events[0][0] == "route_status_snapshot"
    assert events[0][1]["classification"] == expected
    assert events[0][1]["table_0x212"] == deviation
    assert events[0][1]["actual_pose"] == (1.0, 2.0, 0.0)


def test_route_deviation_detection_keeps_0x212_and_10020(monkeypatch):
    pose = {"x": 1.0, "y": 2.0, "yaw": 0.3}
    monkeypatch.setattr(
        route_control, "read_car_pose_from_ws", lambda *_args, **_kwargs: pose,
    )
    route_control.set_route_diagnostic_context("2->20", "turnaround_forward")

    with pytest.raises(route_control.RouteDeviationError) as table_error:
        route_control._raise_route_deviation_if_needed("offline-ws", 1)
    assert table_error.value.value == 1
    assert table_error.value.pose == pose

    with pytest.raises(route_control.RouteDeviationError) as status_error:
        route_control._raise_route_deviation_from_status(
            "offline-ws", {"errorcode": [10020]},
        )
    assert status_error.value.value == 10020
    assert status_error.value.pose == pose


def test_point20_offsets_follow_carriage_axes_without_scaling_by_yaw():
    origin = (10.0, 20.0)
    longitudinal = 0.84
    lateral = 0.59

    at_zero = point_from_line_distances(0.0, longitudinal, lateral, origin)
    assert at_zero[:2] == pytest.approx((10.84, 20.59))

    at_ninety = point_from_line_distances(
        math.pi / 2.0, longitudinal, lateral, origin,
    )
    assert at_ninety[:2] == pytest.approx((9.41, 20.84))

    at_angle = point_from_line_distances(
        math.pi / 4.0, longitudinal, lateral, origin,
    )
    dx = at_angle[0] - origin[0]
    dy = at_angle[1] - origin[1]
    assert math.hypot(dx, dy) == pytest.approx(math.hypot(longitudinal, lateral))
    # The longitudinal/lateral projections remain the configured metre values.
    assert dx * math.cos(math.pi / 4.0) + dy * math.sin(math.pi / 4.0) == pytest.approx(longitudinal)
    assert -dx * math.sin(math.pi / 4.0) + dy * math.cos(math.pi / 4.0) == pytest.approx(lateral)


def test_point20_yaw_offset_changes_heading_only():
    origin = (1.0, 2.0)
    point = point_from_line_distances(math.pi / 6.0, 0.84, 0.59, origin)
    point_with_yaw_offset = (point[0], point[1], point[2] + math.radians(5.0))
    assert point_with_yaw_offset[:2] == pytest.approx(point[:2])
    assert point_with_yaw_offset[2] == pytest.approx(point[2] + math.radians(5.0))


def test_turnaround_routes_use_dynamic_forward_start_and_original_yaws_on_return():
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    scan = turnaround.build_scan_to_50_route((1.0, 2.0, 0.7))
    assert _nodes(scan)[-1] == (50, turnaround.POINT_50, 0)

    forward = turnaround.build_forward_route(tasks[0], (2.8, 0.1, 0.2))
    assert [node for node, _pose, _kind in _nodes(forward)] == [2, 16, 17, 18, 20]
    assert [kind for _node, _pose, kind in _nodes(forward)] == [0, 0, 0, 0, 0]
    assert _nodes(forward)[0][1] == pytest.approx((2.8, 0.1, 0.2))

    return_start = (2.8, 0.1, 0.2)
    returned = turnaround.build_return_route(tasks[0], tasks[0].point_20, return_start)
    rows = _nodes(returned)
    assert [node for node, _pose, _kind in rows] == [20, 18, 17, 16, 2]
    assert [kind for _node, _pose, kind in rows] == [0, 0, 0, 0, 0]
    assert rows[-1][1] == pytest.approx(return_start)
    for (_node, pose, _kind), forward_pose in zip(
        rows[:4],
        (tasks[0].point_20, tasks[0].point_18,
         tasks[0].point_17, tasks[0].point_16),
    ):
        assert pose == pytest.approx(forward_pose)


def test_turnaround_geometry_uses_scanned_carriage_axes(monkeypatch):
    old_switch = CONFIG.get("turnaround_use_yaw_correction")
    old_angle = CONFIG.get("CarriageAngle")
    try:
        CONFIG["turnaround_use_yaw_correction"] = True
        CONFIG["CarriageAngle"] = math.pi / 2.0
        tasks = build_box_tasks((10.0, 20.0, math.pi / 2.0), None, 6.0)
        first = turnaround.build_turnaround_task(tasks[0], carriage_yaw=math.pi / 2.0)
        second = turnaround.build_turnaround_task(tasks[1], carriage_yaw=math.pi / 2.0)

        # eL=(0,1), eW=(-1,0)；横向符号跟随当前配置的奇偶箱侧别。
        odd_sign = 1.0 if CONFIG["turnaround_box_geometry"]["odd_box_side"] == "left" else -1.0
        even_sign = 1.0 if CONFIG["turnaround_box_geometry"]["even_box_side"] == "left" else -1.0
        geometry = CONFIG["turnaround_box_geometry"]
        d18 = float(geometry["point18_to_point20"])
        d17 = d18 + float(geometry["point17_to_point18"])
        d16 = d17 + float(geometry["point16_to_point17"])
        p18_lateral = float(geometry["point18_lateral"])
        p17_lateral = float(geometry["point17_lateral"])
        p16_lateral = float(geometry["point16_lateral"])
        assert first.point_18[:2] == pytest.approx((10.0 - odd_sign * p18_lateral, 20.0 + d18))
        assert first.point_17[:2] == pytest.approx((10.0 - odd_sign * p17_lateral, 20.0 + d17))
        assert first.point_16[:2] == pytest.approx((10.0 - odd_sign * p16_lateral, 20.0 + d16))
        # 第2箱始终以它自身的POINT_20为基准；列距由当前布局配置决定。
        assert second.point_18[:2] == pytest.approx((
            second.point_20[0] - even_sign * p18_lateral,
            second.point_20[1] + d18,
        ))
        assert second.point_17[:2] == pytest.approx((
            second.point_20[0] - even_sign * p17_lateral,
            second.point_20[1] + d17,
        ))
        assert second.point_16[:2] == pytest.approx((
            second.point_20[0] - even_sign * p16_lateral,
            second.point_20[1] + d16,
        ))

        def projection(a, b):
            return ((b[0] - a[0]) * 0.0 + (b[1] - a[1]) * 1.0)

        assert projection(first.point_18, first.point_17) == pytest.approx(1.0)
        assert projection(first.point_17, first.point_16) == pytest.approx(
            float(geometry["point16_to_point17"])
        )
        assert projection(tasks[0].point_20, first.point_18) == pytest.approx(d18)
        assert first.point_20[2] == pytest.approx(math.pi / 2.0)
        assert first.point_16[2] == pytest.approx(
            turnaround.reverse_yaw(math.atan2(
                first.point_17[1] - first.point_16[1],
                first.point_17[0] - first.point_16[0],
            ))
        )
    finally:
        CONFIG["turnaround_use_yaw_correction"] = old_switch
        CONFIG["CarriageAngle"] = old_angle


def test_turnaround_odd_even_boxes_share_lateral_magnitudes_and_reverse_signs():
    yaw = 0.37
    tasks = build_box_tasks((10.0, 20.0, yaw), None, 6.0)
    converted = [
        turnaround.build_turnaround_task(task, carriage_yaw=yaw)
        for task in tasks
    ]
    left_axis = (-math.sin(yaw), math.cos(yaw))
    for odd, even in ((1, 2), (3, 4), (5, 6)):
        odd_task = converted[odd - 1]
        even_task = converted[even - 1]
        assert odd_task.point_20 == tasks[odd - 1].point_20
        assert even_task.point_20 == tasks[even - 1].point_20
        for node_id in (16, 17, 18):
            odd_geometry = CONFIG["turnaround_box_geometry_by_box"][odd]
            even_geometry = CONFIG["turnaround_box_geometry_by_box"][even]
            odd_lateral_abs = float(odd_geometry[f"point{node_id}_lateral"])
            even_lateral_abs = float(even_geometry[f"point{node_id}_lateral"])
            odd_point = getattr(odd_task, f"point_{node_id}")
            even_point = getattr(even_task, f"point_{node_id}")
            odd_lateral = (
                (odd_point[0] - odd_task.point_20[0]) * left_axis[0]
                + (odd_point[1] - odd_task.point_20[1]) * left_axis[1]
            )
            even_lateral = (
                (even_point[0] - even_task.point_20[0]) * left_axis[0]
                + (even_point[1] - even_task.point_20[1]) * left_axis[1]
            )
            assert abs(odd_lateral) == pytest.approx(odd_lateral_abs)
            assert abs(even_lateral) == pytest.approx(even_lateral_abs)
            if odd_lateral_abs > 1e-12 and even_lateral_abs > 1e-12:
                assert odd_lateral * even_lateral <= 0.0


def test_pickup_compensation_clamps_sign_and_rigidly_translates_current_box(monkeypatch):
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )
    original = tasks[0]
    following = tasks[1]

    left_limit = float(
        CONFIG["pickup_lateral_compensation"]["limits_m"][1]["carriage_left"]
    )
    left, left_info = turnaround.apply_pickup_lateral_compensation(
        original, left_limit + 0.01, carriage_yaw=0.0,
    )
    assert left_info["requested_right_offset_m"] == pytest.approx(-(left_limit + 0.01))
    assert left_info["applied_right_offset_m"] == pytest.approx(-left_limit)
    assert left_info["direction"] == "carriage_left"
    right_limit = float(
        CONFIG["pickup_lateral_compensation"]["limits_m"][1]["carriage_right"]
    )
    right, right_info = turnaround.apply_pickup_lateral_compensation(
        original, -(right_limit + 0.01), carriage_yaw=0.0,
    )
    assert right_info["requested_right_offset_m"] == pytest.approx(right_limit + 0.01)
    assert right_info["applied_right_offset_m"] == pytest.approx(right_limit)
    assert right_info["direction"] == "carriage_right"

    names = ("point_16", "point_17", "point_18", "point_20")
    for name in names:
        before = getattr(original, name)
        after = getattr(left, name)
        assert after[:2] == pytest.approx((before[0], before[1] - left_limit))
        assert after[2] == before[2]
        right_after = getattr(right, name)
        assert right_after[:2] == pytest.approx((before[0], before[1] + right_limit))
        assert right_after[2] == before[2]

    for first, second in zip(names, names[1:]):
        before_distance = math.dist(getattr(original, first)[:2], getattr(original, second)[:2])
        after_distance = math.dist(getattr(left, first)[:2], getattr(left, second)[:2])
        assert after_distance == pytest.approx(before_distance)
    assert tasks[1] == following


def test_pickup_compensation_projects_along_nonzero_carriage_right_axis():
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, math.pi / 2.0), None, 6.0),
        carriage_yaw=math.pi / 2.0,
    )[0]
    shifted, info = turnaround.apply_pickup_lateral_compensation(
        task, -0.005, carriage_yaw=math.pi / 2.0,
    )
    assert info["map_offset_m"] == pytest.approx([-0.005, 0.0], abs=1e-12)
    assert shifted.point_20[:2] == pytest.approx((task.point_20[0] - 0.005, task.point_20[1]))


def test_fourth_box_field_error_moves_carriage_right_towards_positive_map_y():
    carriage_yaw = 0.049123
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((-4.0, 0.15, carriage_yaw), None, 6.0),
        carriage_yaw=carriage_yaw,
    )[3]
    shifted, info = turnaround.apply_pickup_lateral_compensation(
        task, -0.011892786624086469, carriage_yaw=carriage_yaw,
    )

    assert info["direction"] == "carriage_right"
    assert info["applied_right_offset_m"] == pytest.approx(0.011892786624086469)
    assert info["map_offset_m"][0] < 0.0
    assert info["map_offset_m"][1] > 0.0
    assert shifted.point_20[1] > task.point_20[1]
    assert math.dist(shifted.point_20[:2], task.point_20[:2]) == pytest.approx(
        0.011892786624086469
    )


def test_paired_spacing_inherits_four_cm_visual_residual_and_keeps_center_distance():
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )
    first, first_compensation = turnaround.apply_pickup_lateral_compensation(
        tasks[0], 0.05, carriage_yaw=0.0,
    )
    assert first_compensation["applied_right_offset_m"] == pytest.approx(-0.01)
    residual = turnaround.calculate_paired_box_residual(
        first, first.point_20, first_compensation,
        successor_box_index=2, carriage_yaw=0.0,
    )
    second, info = turnaround.apply_paired_spacing_compensation(
        tasks[1], tasks[0], residual, carriage_yaw=0.0,
    )

    assert residual["visual_residual_m"] == pytest.approx(0.04)
    assert residual["point20_arrival_error_m"] == pytest.approx(0.0)
    assert residual["inherited_offset_m"] == pytest.approx(0.04)
    assert second.point_20[:2] == pytest.approx((
        tasks[1].point_20[0], tasks[1].point_20[1] + 0.04,
    ))
    assert info["estimated_spacing_after_m"] == pytest.approx(
        info["configured_center_distance_m"]
    )


def test_paired_spacing_adds_point20_arrival_error_and_uses_zero_visual_fallback():
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )
    first, first_compensation = turnaround.apply_pickup_lateral_compensation(
        tasks[0], 0.05, carriage_yaw=0.0,
    )
    actual = (first.point_20[0], first.point_20[1] + 0.005, first.point_20[2])
    residual = turnaround.calculate_paired_box_residual(
        first, actual, first_compensation,
        successor_box_index=2, carriage_yaw=0.0,
    )
    assert residual["visual_residual_m"] == pytest.approx(0.04)
    assert residual["point20_arrival_error_m"] == pytest.approx(0.005)
    assert residual["total_residual_m"] == pytest.approx(0.045)
    assert residual["inherited_offset_m"] == pytest.approx(0.045)

    zero_visual = {
        "raw_lateral_error_m": 0.0,
        "applied_right_offset_m": 0.0,
    }
    arrival_only = turnaround.calculate_paired_box_residual(
        tasks[0],
        (tasks[0].point_20[0], tasks[0].point_20[1] + 0.006, tasks[0].point_20[2]),
        zero_visual,
        successor_box_index=2,
        carriage_yaw=0.0,
    )
    assert arrival_only["visual_residual_m"] == pytest.approx(0.0)
    assert arrival_only["inherited_offset_m"] == pytest.approx(0.006)


@pytest.mark.parametrize(("raw", "expected"), [
    (0.10, 0.05),
    (-0.12, -0.05),
])
def test_paired_spacing_clamps_inherited_residual_in_both_directions(raw, expected):
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[0]
    shifted, compensation = turnaround.apply_pickup_lateral_compensation(
        task, raw, carriage_yaw=0.0,
    )
    residual = turnaround.calculate_paired_box_residual(
        shifted, shifted.point_20, compensation,
        successor_box_index=2, carriage_yaw=0.0,
    )
    assert residual["inherited_offset_m"] == pytest.approx(expected)
    assert residual["clamped"] is True


def test_paired_spacing_precedes_own_compensation_and_rigidly_shifts_route_points():
    yaw = math.pi / 6.0
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, yaw), None, 6.0), carriage_yaw=yaw,
    )
    residual = {
        "predecessor_box_index": 1,
        "successor_box_index": 2,
        "total_residual_m": 0.04,
        "inherited_offset_m": 0.04,
        "max_abs_inherited_offset_m": 0.05,
        "clamped": False,
    }
    inherited, info = turnaround.apply_paired_spacing_compensation(
        tasks[1], tasks[0], residual, carriage_yaw=yaw,
    )
    final, own = turnaround.apply_pickup_lateral_compensation(
        inherited, -0.02, carriage_yaw=yaw,
    )
    right_axis = (-math.sin(yaw), math.cos(yaw))
    expected_offset = tuple(0.06 * value for value in right_axis)
    names = ("point_16", "point_17", "point_18", "point_20")
    for name in names:
        before = getattr(tasks[1], name)
        after = getattr(final, name)
        assert after[:2] == pytest.approx((
            before[0] + expected_offset[0], before[1] + expected_offset[1],
        ))
        assert after[2] == before[2]
    assert info["map_offset_m"] == pytest.approx([
        0.04 * right_axis[0], 0.04 * right_axis[1],
    ])
    assert own["applied_right_offset_m"] == pytest.approx(0.02)
    route = turnaround.build_forward_route(final, (2.8, 0.1, 0.2))
    decoded = turnaround._assert_route_points(route, {
        16: final.point_16,
        17: final.point_17,
        18: final.point_18,
        20: final.point_20,
    }, "paired final route")
    assert {node_id: pose for node_id, pose, _kind, _type in decoded}[20] == (
        final.point_20
    )
    # 1->2的继承不修改第3箱，也不会跨到下一排。
    assert tasks[2] == turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, yaw), None, 6.0), carriage_yaw=yaw,
    )[2]


def test_camera_turnaround_two_box_run_encodes_inherited_and_own_compensation(
        monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera_turnaround")
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    raw_tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[:2]
    base_tasks = turnaround.build_turnaround_tasks(raw_tasks, carriage_yaw=0.0)
    first_target, _first_info = turnaround.apply_pickup_lateral_compensation(
        base_tasks[0], 0.05, carriage_yaw=0.0,
    )
    # 第一箱残留向右4 cm；第二箱自身误差再要求向右补2 cm。
    expected_second = turnaround.apply_pickup_lateral_compensation(
        turnaround.apply_paired_spacing_compensation(
            base_tasks[1],
            base_tasks[0],
            {
                "total_residual_m": 0.04,
                "inherited_offset_m": 0.04,
            },
            carriage_yaw=0.0,
        )[0],
        -0.02,
        carriage_yaw=0.0,
    )[0]
    forward_routes = []

    monkeypatch.setattr(
        turnaround, "_wait_camera_ok",
        lambda box, **_kwargs: {
            "lateral_error_m": 0.05 if box == 1 else -0.02,
            "map_x_error_m": 0.12,
            "map_y_error_m": 0.05 if box == 1 else -0.02,
        },
    )
    monkeypatch.setattr(
        turnaround, "_rotate",
        lambda *_args, **_kwargs: (2.8, 0.1, 0.2),
    )

    def fake_actual_pose(_workflow, _ws, context, fallback=None):
        if context == "第1箱降叉后POINT_20":
            return first_target.point_20
        if context == "第2箱降叉后POINT_20":
            return expected_second.point_20
        return (2.8, 0.1, 0.2)

    monkeypatch.setattr(turnaround, "_read_actual_pose", fake_actual_pose)
    monkeypatch.setattr(turnaround, "set_AGV_vel", lambda *_args: None)
    monkeypatch.setattr(turnaround, "set_fork_height", lambda *_args: None)
    monkeypatch.setattr(turnaround, "wait_for_fork", lambda *_args: None)
    monkeypatch.setattr(
        turnaround, "set_fixed_loading_route2_parameters", lambda *_args: None,
    )
    monkeypatch.setattr(
        turnaround, "set_fixed_return_parameters", lambda *_args: None,
    )

    def fake_execute(_ws, route, *_args, **kwargs):
        if kwargs.get("phase") == "turnaround_forward":
            forward_routes.append(route)

    monkeypatch.setattr(
        "agv_base_driver.FirstAutoTestV8.workflow._execute_route", fake_execute,
    )

    turnaround.run(
        "offline-ws", raw_tasks, start_pose=(0.0, 0.0, 0.0), carriage_yaw=0.0,
    )

    assert len(forward_routes) == 2
    second_encoded = {
        node_id: pose for node_id, pose, _route_type in _nodes(forward_routes[1])
    }
    for node_id, point in (
        (16, expected_second.point_16),
        (17, expected_second.point_17),
        (18, expected_second.point_18),
        (20, expected_second.point_20),
    ):
        assert second_encoded[node_id] == pytest.approx(point)
        base_point = getattr(base_tasks[1], f"point_{node_id}")
        assert point[0] == pytest.approx(base_point[0])
        assert point[1] == pytest.approx(base_point[1] + 0.06)
        assert point[2] == pytest.approx(base_point[2])


def test_camera_and_manual_modes_share_box_geometry_and_box2_route_encoding(monkeypatch):
    raw_tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    manual = turnaround.build_turnaround_tasks(raw_tasks, carriage_yaw=0.0)
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera_turnaround")
    camera = turnaround.build_turnaround_tasks(raw_tasks, carriage_yaw=0.0)
    for manual_task, camera_task in zip(manual, camera):
        assert camera_task.point_16 == manual_task.point_16
        assert camera_task.point_17 == manual_task.point_17
        assert camera_task.point_18 == manual_task.point_18
        assert camera_task.point_20 == manual_task.point_20
        assert camera_task.point_15 is manual_task.point_15 is None

    forward = _nodes(turnaround.build_forward_route(camera[1], (1.0, 2.0, 0.0)))
    returned = _nodes(turnaround.build_return_route(
        camera[1], camera[1].point_20, (1.0, 2.0, 0.0),
    ))
    assert [node for node, _pose, _kind in forward] == [2, 16, 17, 18, 20]
    assert [kind for _node, _pose, kind in forward] == [0, 0, 0, 0, 0]
    assert [node for node, _pose, _kind in returned] == [20, 18, 17, 16, 2]
    assert [kind for _node, _pose, kind in returned] == [0, 0, 0, 0, 0]


def test_camera_box2_compensation_shifts_four_points_without_point15(monkeypatch):
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "camera_turnaround")
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[1]
    shifted, info = turnaround.apply_pickup_lateral_compensation(
        task, -0.02, carriage_yaw=0.0,
    )
    assert shifted.point_15 is task.point_15 is None
    assert "POINT_15" not in info["before"]
    assert "POINT_15" not in info["after"]
    for name in ("point_16", "point_17", "point_18", "point_20"):
        before = getattr(task, name)
        after = getattr(shifted, name)
        assert after[:2] == pytest.approx((before[0], before[1] + 0.02))


def test_run_recorder_box_plan_keeps_empty_point15_compatibility_field(tmp_path):
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[1]
    recorder = RunRecorder(tmp_path, run_id="point15")
    entry = recorder.record_box_plan(2, 1, (0.0, 0.0, 0.0), task)
    recorder.close()
    assert entry["point_15"] is None
    payload = json.loads((tmp_path / "run_point15.json").read_text())
    assert payload["relocation_cache"]["boxes"]["2"]["point_15"] is None


def test_paired_spacing_only_enables_for_camera_turnaround_three_rows_two_cols(monkeypatch):
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    assert turnaround._paired_spacing_enabled(True) is True
    assert turnaround._paired_spacing_enabled(False) is False
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    assert turnaround._paired_spacing_enabled(True) is True


def test_disabled_compensation_keeps_current_and_paired_routes_unchanged(monkeypatch):
    monkeypatch.setitem(CONFIG["pickup_lateral_compensation"], "enabled", False)
    monkeypatch.setitem(
        CONFIG["paired_box_spacing_compensation"], "enabled", False,
    )
    monkeypatch.setitem(CONFIG, "active_box_layout", "three_rows_two_cols")
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[0]

    unchanged, info = turnaround.apply_pickup_lateral_compensation(
        task, -0.05, carriage_yaw=0.0,
    )

    assert unchanged == task
    assert info["applied_right_offset_m"] == pytest.approx(0.0)
    assert turnaround._paired_spacing_enabled(True) is False


def test_pickup_compensation_core_log_is_concise(monkeypatch, capsys):
    monkeypatch.setitem(CONFIG, "terminal_log_level", "core")
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[0]
    shifted, info = turnaround.apply_pickup_lateral_compensation(
        task, 0.005, carriage_yaw=0.0,
    )
    turnaround._print_pickup_compensation_summary(
        1, {"lateral_error_m": 0.005}, info,
    )
    output = capsys.readouterr().out
    assert "[第1箱拍照补偿] 已应用" in output
    assert "POINT_20：" in output
    assert "当前箱16/17/18/20已整体更新" in output
    assert "补偿前四点" not in output
    assert shifted.point_20 != task.point_20


def _pickup_error_json(cycle, lateral=0.01):
    return json.dumps({
        "protocol": "RACK_PICKUP_MOTION_ERROR_V1",
        "cycle": cycle,
        "row": (cycle - 1) // 2 + 1,
        "column": (cycle - 1) % 2 + 1,
        "rack_name": "r%d%d" % ((cycle - 1) // 2 + 1, (cycle - 1) % 2 + 1),
        "planned_pickup_pose": [1.0, 2.0, 0.0],
        "actual_pickup_pose": [1.0, 2.0 - lateral, 0.0],
        "lateral_error_m": lateral,
        "longitudinal_error_m": 0.0,
        "heading_error_rad": 0.0,
        "lateral_positive_direction": "pickup_facing_left",
    })


def test_pickup_payload_uses_strict_map_y_and_keeps_visual_projection():
    raw = json.dumps({
        "protocol": "RACK_PICKUP_MOTION_ERROR_V1",
        "cycle": 1,
        "row": 1,
        "column": 1,
        "rack_name": "r11",
        "planned_pickup_pose": [0.0, 1.0, 1.2],
        "actual_pickup_pose": [0.12, 1.2, 1.2],
        "lateral_error_m": 0.0393731394,
        "longitudinal_error_m": -0.2298907477,
        "heading_error_rad": 0.0,
        "lateral_positive_direction": "pickup_facing_left",
    })

    payload = turnaround._parse_pickup_error_payload(raw, 1)

    assert payload["map_x_error_m"] == pytest.approx(0.12)
    assert payload["map_y_error_m"] == pytest.approx(0.20)
    assert payload["lateral_error_m"] == pytest.approx(0.0393731394)


def test_map_x_error_alone_never_moves_pickup_compensation_route():
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.7,
    )[0]

    unchanged, info = turnaround.apply_pickup_lateral_compensation(
        task,
        0.0,
        carriage_yaw=0.7,
        map_x_error_m=0.12,
        visual_lateral_error_m=0.08,
    )

    assert unchanged == task
    assert info["raw_map_y_error_m"] == pytest.approx(0.0)
    assert info["map_x_error_m"] == pytest.approx(0.12)
    assert info["visual_lateral_error_m"] == pytest.approx(0.08)
    assert info["applied_right_offset_m"] == pytest.approx(0.0)


def test_pickup_error_cache_rejects_old_future_and_conflicting_messages():
    runtime.clear_pickup_error_messages()
    try:
        runtime.begin_pickup_error_cycle(2)
        assert runtime.store_pickup_error_message(_pickup_error_json(1)) == "wrong_cycle"
        assert runtime.store_pickup_error_message(_pickup_error_json(3)) == "wrong_cycle"
        current = _pickup_error_json(2, 0.01)
        assert runtime.store_pickup_error_message(current) == "stored"
        assert runtime.store_pickup_error_message(current) == "duplicate"
        assert runtime.store_pickup_error_message(_pickup_error_json(2, -0.01)) == "conflict"
        assert runtime.pickup_error_cycle_conflicted(2)
        assert runtime.pop_pickup_error_message(2) is None

        runtime.begin_pickup_error_cycle(3)
        assert runtime.pop_pickup_error_message(3) is None
        assert runtime.store_pickup_error_message(_pickup_error_json(3)) == "stored"
        assert runtime.pop_pickup_error_message(3) is not None
    finally:
        runtime.clear_pickup_error_messages()


def test_turnaround_geometry_without_yaw_correction_uses_map_xy(monkeypatch):
    old_switch = CONFIG.get("turnaround_use_yaw_correction")
    old_angle = CONFIG.get("CarriageAngle")
    try:
        CONFIG["turnaround_use_yaw_correction"] = False
        CONFIG["CarriageAngle"] = math.pi / 3.0
        tasks = build_box_tasks((10.0, 20.0, math.pi / 3.0), None, 6.0)
        first = turnaround.build_turnaround_task(tasks[0], carriage_yaw=math.pi / 3.0)
        second = turnaround.build_turnaround_task(tasks[1], carriage_yaw=math.pi / 3.0)
        odd_sign = 1.0 if CONFIG["turnaround_box_geometry"]["odd_box_side"] == "left" else -1.0
        even_sign = 1.0 if CONFIG["turnaround_box_geometry"]["even_box_side"] == "left" else -1.0
        geometry = CONFIG["turnaround_box_geometry"]
        d18 = float(geometry["point18_to_point20"])
        d17 = d18 + float(geometry["point17_to_point18"])
        d16 = d17 + float(geometry["point16_to_point17"])
        p18_lateral = float(geometry["point18_lateral"])
        p17_lateral = float(geometry["point17_lateral"])
        p16_lateral = float(geometry["point16_lateral"])
        assert first.point_18[:2] == pytest.approx((10.0 + d18, 20.0 + odd_sign * p18_lateral))
        assert first.point_17[:2] == pytest.approx((10.0 + d17, 20.0 + odd_sign * p17_lateral))
        assert first.point_16[:2] == pytest.approx((10.0 + d16, 20.0 + odd_sign * p16_lateral))
        assert second.point_18[:2] == pytest.approx((
            second.point_20[0] + d18,
            second.point_20[1] + even_sign * p18_lateral,
        ))
        assert second.point_17[:2] == pytest.approx((
            second.point_20[0] + d17,
            second.point_20[1] + even_sign * p17_lateral,
        ))
        assert second.point_16[:2] == pytest.approx((
            second.point_20[0] + d16,
            second.point_20[1] + even_sign * p16_lateral,
        ))
    finally:
        CONFIG["turnaround_use_yaw_correction"] = old_switch
        CONFIG["CarriageAngle"] = old_angle


def test_turnaround_yaw_correction_switch_is_strictly_boolean():
    config = dict(CONFIG)
    assert validate_config(config).turnaround_use_yaw_correction is True
    config["turnaround_use_yaw_correction"] = False
    assert validate_config(config).turnaround_use_yaw_correction is False
    config["turnaround_use_yaw_correction"] = "false"
    with pytest.raises(ValueError, match="turnaround_use_yaw_correction"):
        validate_config(config)


def test_pickup_compensation_config_requires_explicit_carriage_directions():
    config = deepcopy(CONFIG)
    config["pickup_lateral_compensation"]["limits_m"][1] = {
        "left": 0.01,
        "right": 0.05,
    }
    with pytest.raises(ValueError, match="carriage_left/carriage_right"):
        validate_config(config, experimental=True)


def test_paired_spacing_config_requires_exact_three_row_pairs_and_valid_limit():
    config = deepcopy(CONFIG)
    assert validate_config(config, experimental=True)
    assert turnaround._paired_predecessors() == {2: 1, 4: 3, 6: 5}

    config["paired_box_spacing_compensation"]["predecessors"] = {2: 1, 4: 3}
    with pytest.raises(ValueError, match="predecessors"):
        validate_config(config, experimental=True)

    config = deepcopy(CONFIG)
    config["paired_box_spacing_compensation"]["max_abs_inherited_offset_m"] = -0.01
    with pytest.raises(ValueError, match="max_abs_inherited_offset_m"):
        validate_config(config, experimental=True)


def test_turnaround_final_return_keeps_node_57_pose_logic():
    route = turnaround.build_final_return_route(
        (8.0, 4.5, -0.3), (1.25, 9.0, 0.8)
    )
    assert _nodes(route) == [
        (20, (8.0, 4.5, -0.3), 0),
        (57, (1.25, 4.5, -0.3), 0),
    ]


def test_sixth_box_lowers_fork_before_final_return(monkeypatch, capsys):
    old_mode = CONFIG.get("point_4_confirmation_mode")
    events = []
    try:
        CONFIG["point_4_confirmation_mode"] = "manual_turnaround"
        tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
        monkeypatch.setattr(turnaround, "set_AGV_vel", lambda *_args: None)
        monkeypatch.setattr(turnaround, "_manual_confirm", lambda *_args: None)
        monkeypatch.setattr(
            turnaround, "_rotate",
            lambda *_args, **_kwargs: {"final_pose": (2.8, 0.1, 0.2)},
        )
        monkeypatch.setattr(
            turnaround, "_read_actual_pose",
            lambda *_args, **_kwargs: (2.8, 0.1, 0.2),
        )
        monkeypatch.setattr(
            turnaround, "set_fixed_loading_route2_parameters", lambda *_args: None,
        )
        monkeypatch.setattr(
            turnaround, "set_fixed_return_parameters", lambda *_args: None,
        )
        monkeypatch.setattr(
            turnaround, "set_fixed_final_return_parameters", lambda *_args: None,
        )
        monkeypatch.setattr(
            turnaround, "set_fork_height",
            lambda *_args: events.append("fork_command"),
        )
        monkeypatch.setattr(
            turnaround, "wait_for_fork",
            lambda *_args: events.append("fork_ready"),
        )

        def fake_execute(_ws, _route, *_args, **kwargs):
            events.append(("route", kwargs.get("box_index"), kwargs.get("phase")))

        monkeypatch.setattr(
            "agv_base_driver.FirstAutoTestV8.workflow._execute_route", fake_execute,
        )

        turnaround.run("offline-ws", tasks, start_pose=(0.0, 0.0, 0.0))

        sixth_forward = events.index(("route", 6, "turnaround_forward"))
        fork_command = events.index("fork_command", sixth_forward)
        fork_ready = events.index("fork_ready", fork_command)
        final_return = events.index(("route", 6, "turnaround_final_return"))
        assert sixth_forward < fork_command < fork_ready < final_return
        output = capsys.readouterr().out
        assert "第6箱已到达POINT_20，开始降叉至0.030 m" in output
        assert "第6箱降叉至0.030 m指令已发送" in output
        assert "第6箱货叉已降至0.030 m" in output
        assert "第6箱开始执行20->57" in output
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode


def test_turnaround_return_uses_dynamic_forward_start_endpoint():
    tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)
    # POINT_20 的实测位置可偏离理论点；返回末节点使用进库动态起点2。
    return_start = (2.81, 0.11, 2.95)
    rows = _nodes(turnaround.build_return_route(
        tasks[0], (11.2, 19.4, 1.7), return_start
    ))
    assert [node for node, _pose, _kind in rows] == [20, 18, 17, 16, 2]
    assert rows[0][1] == pytest.approx((11.2, 19.4, 1.7))
    assert rows[-1][1] == pytest.approx(return_start)


def test_reverse_photo_yaw_uses_point2_to_photo_bearing_plus_pi():
    target, bearing, distance = turnaround._reverse_yaw_towards_photo(
        (2.9428592, 0.19142203, 0.09168555),
        (6.2225, 1.53981, -3.099),
    )
    expected_bearing = math.atan2(1.53981 - 0.19142203,
                                  6.2225 - 2.9428592)
    assert bearing == pytest.approx(expected_bearing)
    assert target == pytest.approx(turnaround.normalize_angle(expected_bearing + math.pi))
    assert distance == pytest.approx(math.hypot(6.2225 - 2.9428592,
                                                1.53981 - 0.19142203))


def test_reverse_photo_yaw_ignores_photo_pose_yaw():
    first = turnaround._reverse_yaw_towards_photo(
        (2.0, 1.0, 0.0), (5.0, 1.0, -3.099)
    )[0]
    second = turnaround._reverse_yaw_towards_photo(
        (2.0, 1.0, 0.0), (5.0, 1.0, 1.234)
    )[0]
    assert first == pytest.approx(second)


def test_reverse_photo_yaw_rejects_coincident_points():
    with pytest.raises(ValueError, match="坐标重合"):
        turnaround._reverse_yaw_towards_photo(
            (6.2225, 1.53981, 0.0), (6.2225, 1.53981, -3.099)
        )


def test_turnaround_routes_use_three_cm_unload_and_eight_cm_loaded_height():
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    scan_route = turnaround.build_scan_to_50_route((2.0, 0.0, 0.0))
    forward_route = turnaround.build_forward_route(task, (2.0, 0.0, 0.0))
    return_route = turnaround.build_return_route(task, task.point_20, (2.0, 0.0, 0.0))

    assert _fork_heights(scan_route) == pytest.approx([0.04, 0.04])
    assert _fork_heights(forward_route) == pytest.approx([0.08] * 5)
    assert _fork_heights(return_route) == pytest.approx([0.03] * 5)


def test_turnaround_preview_has_no_point15_and_finishes_with_node57(capsys):
    result = turnaround.print_turnaround_simulation(
        front_left=(8.5, 0.5), carriage_yaw=-3.1, start_pose=(-2.6, 1.8, 1.5),
    )
    assert result["task"].box_index == 6
    assert [node for node, _pose, _kind in _nodes(result["return_route"])] == [20, 57]
    assert _fork_heights(result["return_route"]) == pytest.approx([0.03, 0.03])
    output = capsys.readouterr().out
    assert "模拟最终返回：20->57" in output
    assert "node=15," not in output
    assert "15->" not in output


def test_compensated_forward_route_matches_task_and_rejects_stale_table_pose():
    task = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 6.0), carriage_yaw=0.0,
    )[0]
    shifted, _info = turnaround.apply_pickup_lateral_compensation(
        task, -0.02, carriage_yaw=0.0,
    )
    route = turnaround.build_forward_route(shifted, (2.8, 0.1, 0.2))
    expected = {
        16: shifted.point_16,
        17: shifted.point_17,
        18: shifted.point_18,
        20: shifted.point_20,
    }
    decoded = turnaround._assert_route_points(route, expected, "test route")
    assert {node_id: pose for node_id, pose, _kind, _point_type in decoded}[20] == (
        shifted.point_20
    )

    stale_route = [dict(write) for write in route]
    point20_offset = next(
        offset for offset in range(0, len(stale_route), 7)
        if int(stale_route[offset]["data"][0]) == 20
    )
    stale_route[point20_offset + 1] = dict(stale_route[point20_offset + 1])
    stale_route[point20_offset + 1]["data"] = list(task.point_20) + [0.08]
    with pytest.raises(RuntimeError, match="未使用补偿后点位"):
        turnaround._assert_route_points(stale_route, expected, "test route")


def test_turnaround_return_dynamic_point2_is_always_endpoint():
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    route = turnaround.build_return_route(task, task.point_20, (2.8, 0.1, 0.2))
    assert _point_types(route) == [0, 1, 1, 1, 3]
    assert _nodes(route)[-1][1] == pytest.approx((2.8, 0.1, 0.2))


def test_turnaround_forward_and_final_routes_keep_endpoints():
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    forward = turnaround.build_forward_route(task, (2.8, 0.1, 0.2))
    final = turnaround.build_final_return_route((8.0, 4.5, -0.3), (1.25, 9.0, 0.8))
    assert _point_types(forward) == [0, 1, 1, 1, 3]
    assert _point_types(final) == [0, 3]


def test_turnaround_route_preview_shows_point_attributes(capsys):
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    route = turnaround.build_return_route(task, task.point_20, (2.8, 0.1, 0.2))
    turnaround.print_route_preview("返回测试", route)
    output = capsys.readouterr().out
    assert "node=2" in output
    assert "节点属性=终点" in output


def test_formal_manual_rejects_partial_task_list_before_confirmation(monkeypatch):
    task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
    monkeypatch.setattr(turnaround, "_manual_confirm", lambda *_a: pytest.fail("partial task must not start"))
    with pytest.raises(ValueError, match="完整六箱"):
        turnaround.run("offline", [task], start_pose=(0., 0., 0.),
                       confirmation_mode="manual_turnaround")


def test_dynamic_batch_sixth_box_returns_to_its_dynamic_point2(monkeypatch):
    monkeypatch.setitem(CONFIG, "turnaround_wait_mode", "no_radar")
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((10.0, 20.0, 0.0), None, 4.2), carriage_yaw=0.0,
    )
    route_calls = []
    start_poses = [(1.0 + index, 2.0, 0.1 * index) for index in range(6)]
    start_index = 0

    monkeypatch.setattr(turnaround, "set_fixed_loading_route2_parameters", lambda *_args: None)
    monkeypatch.setattr(turnaround, "set_fixed_return_parameters", lambda *_args: None)
    monkeypatch.setattr(turnaround, "set_fixed_final_return_parameters", lambda *_args: None)
    monkeypatch.setattr(turnaround, "set_fork_height", lambda *_args: None)
    monkeypatch.setattr(turnaround, "wait_for_fork", lambda *_args: None)
    monkeypatch.setattr(turnaround, "_manual_confirm", lambda *_args: None)

    def read_pose(_workflow, _ws, context, fallback=None):
        nonlocal start_index
        if "起点" in context and "降叉后POINT_20" not in context:
            pose = start_poses[start_index]
            start_index += 1
            return pose
        if "降叉后POINT_20" in context:
            return (10.0, 20.0 + start_index, 0.0)
        if fallback is not None:
            return fallback
        return start_poses[-1]

    monkeypatch.setattr(turnaround, "_read_actual_pose", read_pose)
    monkeypatch.setattr(
        "agv_base_driver.FirstAutoTestV8.workflow._execute_route",
        lambda _ws, route, *_args, **kwargs: route_calls.append((kwargs, _nodes(route))),
    )

    result = turnaround.run(
        "offline-ws", tasks, start_pose=(0.0, 0.0, 0.0),
        dynamic_batch=True, confirmation_mode="manual_turnaround",
    )

    forward_routes = [nodes for kwargs, nodes in route_calls
                      if kwargs.get("phase") == "turnaround_forward"]
    return_routes = [nodes for kwargs, nodes in route_calls
                     if kwargs.get("phase") == "turnaround_return"]
    assert len(result) == 6
    assert len(forward_routes) == len(return_routes) == 6
    assert [nodes[-1][0] for nodes in return_routes] == [2] * 6
    assert [nodes[-1][1] for nodes in return_routes] == start_poses
    assert not any(kwargs.get("phase") == "turnaround_final_return"
                   for kwargs, _nodes_value in route_calls)


def test_experimental_camera_first_box_skips_50_and_uses_scan_pose_without_rotation(monkeypatch):
    old_mode = CONFIG.get("point_4_confirmation_mode")
    events = []
    try:
        CONFIG["point_4_confirmation_mode"] = "camera_turnaround"
        task = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[0]
        scan_pose = (1.25, 2.5, 1.7)

        monkeypatch.setattr(turnaround, "_wait_camera_ok", lambda box, **kwargs: events.append(("ok", box)))
        monkeypatch.setattr(
            turnaround, "_rotate",
            lambda *_args, **_kwargs: pytest.fail("camera_turnaround must not rotate"),
        )
        monkeypatch.setattr(
            turnaround, "_read_actual_pose",
            lambda _workflow, _ws, context, fallback=None: events.append(("pose", context)) or scan_pose,
        )
        monkeypatch.setattr(turnaround, "set_fixed_loading_route2_parameters", lambda *_args: None)
        monkeypatch.setattr(turnaround, "set_fixed_return_parameters", lambda *_args: None)
        monkeypatch.setattr(turnaround, "set_fixed_final_return_parameters", lambda *_args: None)
        monkeypatch.setattr(turnaround, "set_fork_height", lambda *_args: None)
        monkeypatch.setattr(turnaround, "wait_for_fork", lambda *_args: None)
        monkeypatch.setattr(
            "agv_base_driver.FirstAutoTestV8.workflow._execute_route",
            lambda _ws, route, *_args, **kwargs: events.append(("route", kwargs.get("phase"), _nodes(route))),
        )

        turnaround.run("offline-ws", [task], start_pose=(0.0, 0.0, 0.0), dynamic_batch=True)

        assert all(event[0] != "route" or event[1] != "turnaround_approach" for event in events)
        assert events[0] == ("ok", 1)
        assert events[1] == ("pose", "第1箱扫描结束动态起点")
        forward = next(event for event in events if event[0] == "route" and event[1] == "turnaround_forward")
        assert forward[2][0][1] == pytest.approx(scan_pose)
        assert events.index(("ok", 1)) < events.index(events[1]) < events.index(forward)
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode


def test_rotate_timeout_is_recorded_and_allows_followup(monkeypatch, capsys):
    events = []

    class Recorder:
        def record_event(self, *args, **kwargs):
            events.append((args, kwargs))

    monkeypatch.setattr(
        turnaround, "rotate_in_place_to_yaw",
        lambda *_args, **_kwargs: (_ for _ in ()).throw(
            TimeoutError("原地旋转在15.0秒内未达到目标航向")
        ),
    )

    result = turnaround._rotate(
        object(), "offline-ws", Recorder(), 2, "turnaround_after_return",
    )

    assert result is None
    assert events
    assert events[0][0][0] == "turnaround_timeout_continued"
    assert events[0][1]["box_index"] == 2
    assert events[0][1]["phase"] == "turnaround_after_return"
    assert "继续执行后续路线" in capsys.readouterr().out


def test_rotate_without_target_keeps_relative_180_degree_call(monkeypatch):
    calls = []
    monkeypatch.setattr(
        turnaround, "rotate_in_place_to_yaw",
        lambda *_args, **kwargs: calls.append(kwargs) or {"final_pose": None},
    )

    assert turnaround._rotate(
        object(), "offline-ws", None, 1, "turnaround_after_return",
    ) is None
    assert calls == [{
        "angle": 180.0,
        "timeout": float(CONFIG.get("rotate_in_place", {}).get("timeout", 120.0)),
    }]


def test_rotate_non_timeout_exception_still_propagates(monkeypatch):
    error = RuntimeError("1202通信失败")
    monkeypatch.setattr(
        turnaround, "rotate_in_place_to_yaw",
        lambda *_args, **_kwargs: (_ for _ in ()).throw(error),
    )

    with pytest.raises(RuntimeError, match="1202通信失败"):
        turnaround._rotate(
            object(), "offline-ws", None, 1, "turnaround_before_box",
        )


class _StatusWebSocket:
    """Marker object that exercises the real-websocket branch of the wait."""

    def send(self, _payload):
        return None

    def recv(self):
        return "{}"


def test_turnaround_waits_for_movement_zero_before_rotation(monkeypatch):
    statuses = iter([
        {"movement": 1, "errorcode": []},
        {"movement": 1, "errorcode": []},
        {"movement": 0, "errorcode": []},
    ])
    reads = []
    rotations = []

    def fake_status(_ws, timeout=None):
        reads.append(timeout)
        return next(statuses)

    monkeypatch.setattr(turnaround, "get_agv_status", fake_status)
    monkeypatch.setattr(turnaround.time, "sleep", lambda _seconds: None)
    monkeypatch.setattr(
        turnaround, "rotate_in_place_to_yaw",
        lambda *_args, **_kwargs: rotations.append(True) or {"final_pose": None},
    )

    turnaround._rotate(None, _StatusWebSocket(), None, 1, "test")

    assert len(reads) == 3
    assert rotations == [True]


def test_turnaround_wait_does_not_rotate_while_movement_nonzero(monkeypatch):
    def fake_status(_ws, timeout=None):
        return {"movement": 1, "errorcode": []}

    monkeypatch.setattr(turnaround, "get_agv_status", fake_status)
    monkeypatch.setattr(turnaround.time, "sleep", lambda _seconds: (_ for _ in ()).throw(KeyboardInterrupt))
    rotations = []
    monkeypatch.setattr(
        turnaround, "rotate_in_place_to_yaw",
        lambda *_args, **_kwargs: rotations.append(True),
    )

    with pytest.raises(KeyboardInterrupt):
        turnaround._rotate(None, _StatusWebSocket(), None, 1, "test")
    assert rotations == []


@pytest.mark.parametrize("status", [
    {"movement": 0, "emgstop": 1, "errorcode": []},
    {"movement": 0, "wheellock": 1, "errorcode": []},
    {"movement": 0, "issoftpause": 1, "errorcode": []},
    {"movement": 0, "errorcode": [10000]},
])
def test_turnaround_wait_rejects_safety_hazards(monkeypatch, status):
    monkeypatch.setattr(
        turnaround, "get_agv_status", lambda _ws, timeout=None: status,
    )
    with pytest.raises(RuntimeError, match="1202"):
        turnaround._wait_for_turnaround_stop(_StatusWebSocket())


def test_turnaround_wait_accepts_stale_clear_task_error(monkeypatch):
    monkeypatch.setattr(
        turnaround, "get_agv_status",
        lambda _ws, timeout=None: {"movement": 0, "errorcode": [60001]},
    )
    monkeypatch.setattr(turnaround, "time", type(
        "_Clock", (), {
            "monotonic": staticmethod(time.monotonic),
            "sleep": staticmethod(lambda _seconds: None),
        },
    ))
    # The helper should return immediately; no exception means 60001 was
    # treated as the documented stale clearTask status.
    turnaround._wait_for_turnaround_stop(_StatusWebSocket())


def test_navigation_status_local_echo_is_not_external_ack():
    """The first local echo is discarded; the following external ok remains."""
    old_subscription = runtime.navigation_status_subscription
    try:
        runtime.navigation_status_subscription = object()
        runtime.clear_navigation_status_messages()
        with runtime.navigation_status_lock:
            runtime.navigation_status_local_echoes = 1
            runtime.navigation_status_local_echo_deadline = time.monotonic() + 1.0

        runtime.store_navigation_status_message("ok")
        assert runtime.pop_navigation_status_message() is None

        runtime.store_navigation_status_message("ok")
        assert runtime.pop_navigation_status_message() == "ok"

        # Publisher metadata takes precedence over the fallback echo budget,
        # so a fast external reply cannot be discarded as the local echo.
        with runtime.navigation_status_lock:
            runtime.navigation_status_local_echoes = 1
            runtime.navigation_status_local_echo_deadline = time.monotonic() + 1.0
        runtime.store_navigation_status_message("ok", verified_external=True)
        assert runtime.pop_navigation_status_message() == "ok"
    finally:
        runtime.navigation_status_subscription = old_subscription
        runtime.clear_navigation_status_messages()


def test_camera_turnaround_publishes_before_waiting_for_external_ok(monkeypatch):
    old_node = runtime.ros_node
    old_subscription = runtime.navigation_status_subscription
    events = []
    replies = iter([None, "ok"])
    try:
        monkeypatch.setitem(
            CONFIG["pickup_lateral_compensation"], "message_timeout_s", 0.0,
        )
        runtime.ros_node = object()
        runtime.navigation_status_subscription = object()
        monkeypatch.setattr(
            runtime, "clear_navigation_status_messages",
            lambda: events.append("clear"),
        )
        monkeypatch.setattr(
            runtime, "publish_navigation_status",
            lambda value: events.append(("publish", value)) or True,
        )
        monkeypatch.setattr(
            runtime, "pop_navigation_status_message",
            lambda: events.append("pop") or next(replies),
        )
        monkeypatch.setattr(
            runtime, "spin_once",
            lambda **_kwargs: events.append("spin"),
        )

        turnaround._wait_camera_ok(1)

        assert events == [
            "clear", ("publish", "ok"), "pop", "spin", "pop",
        ]
    finally:
        runtime.ros_node = old_node
        runtime.navigation_status_subscription = old_subscription


def test_camera_turnaround_returns_matching_json_and_legacy_ok_uses_zero(monkeypatch):
    old_node = runtime.ros_node
    old_subscription = runtime.navigation_status_subscription
    try:
        runtime.ros_node = object()
        runtime.navigation_status_subscription = object()
        monkeypatch.setattr(runtime, "publish_navigation_status", lambda _value: True)
        monkeypatch.setattr(runtime, "spin_once", lambda **_kwargs: None)

        replies = iter(["ok"])
        monkeypatch.setattr(runtime, "pop_navigation_status_message", lambda: next(replies))
        original_begin = runtime.begin_pickup_error_cycle

        def begin_with_json(cycle):
            original_begin(cycle)
            assert runtime.store_pickup_error_message(_pickup_error_json(cycle, -0.02)) == "stored"

        monkeypatch.setattr(runtime, "begin_pickup_error_cycle", begin_with_json)
        payload = turnaround._wait_camera_ok(1)
        assert payload["cycle"] == 1
        assert payload["lateral_error_m"] == pytest.approx(-0.02)

        monkeypatch.setattr(runtime, "begin_pickup_error_cycle", original_begin)
        monkeypatch.setitem(CONFIG["pickup_lateral_compensation"], "message_timeout_s", 0.0)
        replies = iter(["ok"])
        monkeypatch.setattr(runtime, "pop_navigation_status_message", lambda: next(replies))
        assert turnaround._wait_camera_ok(2) is None
    finally:
        runtime.ros_node = old_node
        runtime.navigation_status_subscription = old_subscription
        runtime.clear_navigation_status_messages()
        runtime.clear_pickup_error_messages()


def test_camera_turnaround_missing_json_waits_configured_two_seconds(monkeypatch):
    old_node = runtime.ros_node
    old_subscription = runtime.navigation_status_subscription
    clock = [10.0]
    try:
        runtime.ros_node = object()
        runtime.navigation_status_subscription = object()
        monkeypatch.setitem(CONFIG["pickup_lateral_compensation"], "message_timeout_s", 2.0)
        monkeypatch.setattr(runtime, "publish_navigation_status", lambda _value: True)
        monkeypatch.setattr(runtime, "pop_navigation_status_message", lambda: "ok")
        monkeypatch.setattr(turnaround.time, "monotonic", lambda: clock[0])
        monkeypatch.setattr(
            runtime, "spin_once",
            lambda **kwargs: clock.__setitem__(0, clock[0] + kwargs["timeout_sec"]),
        )

        assert turnaround._wait_camera_ok(1) is None
        assert clock[0] == pytest.approx(12.0)
    finally:
        runtime.ros_node = old_node
        runtime.navigation_status_subscription = old_subscription
        runtime.clear_navigation_status_messages()
        runtime.clear_pickup_error_messages()


def test_experimental_camera_turnaround_return_handshake_precedes_next_route_without_rotation(monkeypatch):
    old_mode = CONFIG.get("point_4_confirmation_mode")
    events = []
    try:
        CONFIG["point_4_confirmation_mode"] = "camera_turnaround"
        tasks = build_box_tasks((10.0, 20.0, 0.0), None, 6.0)[:2]
        monkeypatch.setattr(turnaround, "set_fork_height", lambda *_args: None)
        monkeypatch.setattr(turnaround, "wait_for_fork", lambda *_args: None)
        monkeypatch.setattr(
            turnaround, "set_fixed_loading_route2_parameters", lambda *_args: None,
        )
        monkeypatch.setattr(
            turnaround, "set_fixed_return_parameters", lambda *_args: None,
        )
        monkeypatch.setattr(
            turnaround, "_read_actual_pose",
            lambda *_args, **_kwargs: (2.8, 0.1, 0.2),
        )
        monkeypatch.setattr(
            turnaround, "_wait_camera_ok",
            lambda box, **_kwargs: events.append(("wait_ok", box)),
        )
        monkeypatch.setattr(
            turnaround, "_rotate",
            lambda *_args, **_kwargs: pytest.fail("camera_turnaround must not rotate"),
        )
        monkeypatch.setattr(
            "agv_base_driver.FirstAutoTestV8.workflow._execute_route",
            lambda _ws, _route, *_args, **kwargs:
                events.append(("route", kwargs.get("phase"))),
        )

        turnaround.run("offline-ws", tasks, start_pose=(0.0, 0.0, 0.0), dynamic_batch=True)

        first_return = events.index(("route", "turnaround_return"))
        handshake = events.index(("wait_ok", 2))
        next_forward = events.index(("route", "turnaround_forward"), first_return + 1)
        assert first_return < handshake < next_forward
    finally:
        CONFIG["point_4_confirmation_mode"] = old_mode
