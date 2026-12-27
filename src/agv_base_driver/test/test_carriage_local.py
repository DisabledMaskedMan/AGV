import math
from copy import deepcopy

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.carriage_local import (
    LocalCarriageLocalizer, LocalFrame, LocalLocalizationError,
    LocalPose, LocalRouteExecutor, _status_hazards, local_box_points,
    validate_local_config,
)
from agv_base_driver.FirstAutoTestV8.core.configuration import validate_config
from agv_base_driver.FirstAutoTestV8.workflow import build_box_tasks
from agv_base_driver.FirstAutoTestV8.workflows import carriage_local as local_workflow
from agv_base_driver.FirstAutoTestV8.workflows import turnaround
import agv_base_driver.FirstAutoTestV8.carriage_local as local_module


def _ready_config():
    config = deepcopy(CONFIG)
    config["localization_mode"] = "carriage_local"
    config["point_4_confirmation_mode"] = "manual_turnaround"
    config["carriage_local"]["global_entry_pose"] = (3.0, 0.2, 0.0)
    config["carriage_local"]["control"]["wheelbase_m"] = 1.2
    config["carriage_local"]["loaded_half_width_m"] = 0.30
    config["carriage_local"]["loaded_front_m"] = 0.35
    config["carriage_local"]["loaded_rear_m"] = 0.25
    config["carriage_model"]["width_m"] = 3.2
    return config


def _wall_packet():
    # Front wall x=8 and both sides y=+/-1.05 in the vehicle laser frame.
    # Here the vehicle faces the closed wall, so its local yaw is pi.
    front = np.column_stack((np.full(300, 8.0), np.linspace(-1.05, 1.05, 300)))
    sides = [np.column_stack((np.linspace(3.8, 8.0, 400), np.full(400, y)))
             for y in (-1.05, 1.05)]
    points = np.vstack((front, *sides))
    angle_start = -math.pi
    increment = 2.0 * math.pi / 3600
    scan = np.zeros(3600)
    for x, y in points:
        index = int(round((math.atan2(y, x) - angle_start) / increment)) % len(scan)
        distance_mm = math.hypot(x, y) * 1000.0
        if scan[index] == 0.0 or distance_mm < scan[index]:
            scan[index] = distance_mm
    return {
        "scan": scan, "angle_start": angle_start, "increment": increment,
        "range_min": 0.1, "range_max": 50.0,
        "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
    }


def test_local_box_geometry_follows_existing_outward_and_right_axes():
    points = local_box_points(CONFIG, 4.2, 3.2, layout_name=CONFIG["active_box_layout"])
    assert points[0][20][:2] == pytest.approx((0.84, 0.60))
    assert points[1][20][:2] == pytest.approx((0.84, 2.71))
    assert points[4][20][:2] == pytest.approx((2.19, 2.71))
    assert points[0][16][0] > points[0][20][0]
    assert points[4][16][0] > 4.2  # Approach point outside the open rear door.


def test_local_mode_requires_site_entry_and_steering_calibration():
    config = _ready_config()
    assert validate_local_config(config["carriage_local"], active=True)
    config["carriage_local"]["global_entry_pose"] = None
    with pytest.raises(ValueError, match="global_entry_pose"):
        validate_local_config(config["carriage_local"], active=True)
    config = _ready_config()
    config["carriage_local"]["control"]["wheelbase_m"] = None
    with pytest.raises(ValueError, match="wheelbase_m"):
        validate_local_config(config["carriage_local"], active=True)
    config = _ready_config()
    config["carriage_local"]["loaded_half_width_m"] = None
    with pytest.raises(ValueError, match="loaded_half_width_m"):
        validate_config(config, experimental=True)
    config = _ready_config()
    config["carriage_local"]["inward_motion"] = "forward"
    with pytest.raises(ValueError, match="reverse"):
        validate_config(config, experimental=True)


def test_current_entry_accepts_local_mode_with_manual_and_camera_pickup():
    config = _ready_config()
    assert validate_config(config, experimental=True)
    config["point_4_confirmation_mode"] = "camera_turnaround"
    assert validate_config(config, experimental=True)


def test_localizer_recovers_pose_from_wall_scan_without_global_position():
    packet = _wall_packet()
    localizer = LocalCarriageLocalizer(
        CONFIG["carriage_local"], length_m=4.2, width_m=2.1,
        packet_reader=lambda _ws: packet,
    )
    frame = localizer.initialize(object())
    assert frame.front_left_corner == pytest.approx((8.0, 1.05), abs=0.08)
    assert frame.entry_pose.x == pytest.approx(8.0, abs=0.08)
    assert frame.entry_pose.y == pytest.approx(1.05, abs=0.08)
    assert abs(abs(frame.entry_pose.yaw) - math.pi) < math.radians(2)
    assert localizer.read_pose(object()).x == pytest.approx(8.0, abs=0.08)


def test_localizer_rejects_missing_wall_and_pose_jump():
    packet = _wall_packet()
    localizer = LocalCarriageLocalizer(
        CONFIG["carriage_local"], length_m=4.2, width_m=2.1,
        packet_reader=lambda _ws: packet,
    )
    localizer.initialize(object())
    localizer.previous = LocalPose(2.0, 1.05, math.pi, 0.01, 100, 100)
    with pytest.raises(LocalLocalizationError, match="位置突跳"):
        localizer.read_pose(object())
    packet["scan"] = np.zeros(3600)
    with pytest.raises(LocalLocalizationError, match="有效点不足"):
        localizer.initialize(object())


def test_rotated_carriage_model_keeps_origin_and_axis_direction():
    from agv_base_driver.FirstAutoTestV8.core.carriage_model import fit_carriage_model

    packet = _wall_packet()
    scan = np.asarray(packet["scan"])
    angles = packet["angle_start"] + np.arange(len(scan)) * packet["increment"]
    valid = scan > 0
    points = np.column_stack((scan[valid] * np.cos(angles[valid]),
                              scan[valid] * np.sin(angles[valid]))) / 1000.0
    angle = math.radians(14)
    rotation = np.array(((math.cos(angle), math.sin(angle)),
                         (-math.sin(angle), math.cos(angle))))
    rotated = points @ rotation + np.array((0.3, -0.2))
    estimate = fit_carriage_model(
        rotated, length_m=4.2, width_m=2.1,
        sensor_origin=(0.3, -0.2), min_total_inliers=45,
    )
    assert estimate.front_left == pytest.approx(
        tuple(np.array((8.0, 1.05)) @ rotation + (0.3, -0.2)), abs=0.08,
    )
    assert abs(math.remainder(estimate.yaw - (-math.pi + angle), 2 * math.pi)) < math.radians(2)


def test_inside_carriage_one_visible_side_preserves_axis_from_previous_scan():
    from agv_base_driver.FirstAutoTestV8.core.carriage_model import fit_carriage_model

    front = np.column_stack((np.full(100, 2.0), np.linspace(-1.05, 1.05, 100)))
    side = np.column_stack((np.linspace(-2.2, 2.0, 150), np.full(150, 1.05)))
    estimate = fit_carriage_model(
        np.vstack((front, side)), length_m=4.2, width_m=2.1,
        sensor_origin=(0.0, 0.0), expected_yaw=math.pi,
        min_total_inliers=45, ransac_iterations=100,
    )
    assert estimate.front_left == pytest.approx((2.0, 1.05), abs=0.03)
    assert abs(math.remainder(estimate.yaw - math.pi, 2 * math.pi)) < math.radians(1)


def test_status_accepts_stale_clear_code_but_rejects_active_error():
    assert _status_hazards({"errorcode": [60001], "errcode": "[60001]"}) == []
    assert _status_hazards({"errorcode": [60001, 10020]})
    assert _status_hazards({"emgstop": 1}) == ["emgstop"]


class _CommandSocket:
    def __init__(self):
        self.commands = []

    def send(self, payload):
        import json
        self.commands.append(json.loads(payload)["msg"])

    def close(self):
        pass


def test_local_executor_stops_on_scan_failure(monkeypatch):
    config = _ready_config()["carriage_local"]
    socket = _CommandSocket()
    poses = [LocalPose(3.0, 0.6, math.pi, 0.01, 100, 120)]

    class Localizer:
        length_m = 4.2
        width_m = 2.1

        def read_pose(self, _ws):
            if poses:
                return poses.pop(0)
            raise LocalLocalizationError("墙面丢失")

    monkeypatch.setattr(local_module, "get_agv_status", lambda _ws: {"movement": 0})
    now = [0.0]
    executor = LocalRouteExecutor(
        object(), Localizer(), config, command_ws=socket,
        clock=lambda: now[0], sleep=lambda seconds: now.__setitem__(0, now[0] + seconds),
    )
    with pytest.raises(LocalLocalizationError, match="墙面丢失"):
        executor.execute_segment((2.0, 0.6, math.pi))
    assert any(command["xvel"] > 0 for command in socket.commands)
    assert any(command["thetavel"] > 0 for command in socket.commands if command["xvel"] > 0)
    assert socket.commands[-1]["xvel"] == 0.0
    assert socket.commands[-1]["wheelTheta"] == 0.0


def test_local_executor_limits_command_and_stops_on_chassis_fault(monkeypatch):
    config = _ready_config()["carriage_local"]
    socket = _CommandSocket()
    status = {"movement": 0}
    monkeypatch.setattr(local_module, "get_agv_status", lambda _ws: status)

    class Localizer:
        length_m = 4.2
        width_m = 2.1

        def read_pose(self, _ws):
            return LocalPose(3.0, 0.6, math.pi, 0.01, 100, 120)

    now = [0.0]

    def advance(seconds):
        now[0] += seconds
        status["emgstop"] = 1

    executor = LocalRouteExecutor(
        object(), Localizer(), config, command_ws=socket,
        clock=lambda: now[0], sleep=advance,
    )
    with pytest.raises(RuntimeError, match="底盘安全状态异常"):
        executor.execute_segment((2.0, 0.65, math.pi))
    moving = [command for command in socket.commands if command["xvel"]]
    assert moving
    assert max(abs(command["xvel"]) for command in moving) <= config["control"]["max_speed_m_s"]
    assert max(abs(command["wheelTheta"]) for command in moving) <= config["control"]["max_steering_rad"]
    assert socket.commands[-1]["xvel"] == 0.0


def test_local_executor_stops_when_cross_track_error_exceeds_limit(monkeypatch):
    config = _ready_config()["carriage_local"]
    socket = _CommandSocket()
    monkeypatch.setattr(local_module, "get_agv_status", lambda _ws: {"movement": 0})
    poses = [LocalPose(3.0, 0.6, math.pi, 0.01, 100, 120),
             LocalPose(2.9, 0.9, math.pi, 0.01, 100, 120)]

    class Localizer:
        length_m = 4.2
        width_m = 2.1

        def read_pose(self, _ws):
            return poses.pop(0)

    now = [0.0]
    executor = LocalRouteExecutor(
        object(), Localizer(), config, command_ws=socket,
        clock=lambda: now[0], sleep=lambda seconds: now.__setitem__(0, now[0] + seconds),
    )
    with pytest.raises(RuntimeError, match="横向偏离超限"):
        executor.execute_segment((2.0, 0.6, math.pi))
    assert socket.commands[-1]["xvel"] == 0.0


def test_local_executor_requires_consecutive_arrivals_and_returns_to_recorded_entry(monkeypatch):
    config = _ready_config()["carriage_local"]
    socket = _CommandSocket()
    monkeypatch.setattr(local_module, "get_agv_status", lambda _ws: {"movement": 0})
    poses = [LocalPose(8.0, 1.0, math.pi, 0.01, 100, 120)] * 3

    class Localizer:
        length_m = 4.2
        width_m = 2.1

        def read_pose(self, _ws):
            return poses.pop(0)

    now = [0.0]
    executor = LocalRouteExecutor(
        object(), Localizer(), config, command_ws=socket,
        clock=lambda: now[0], sleep=lambda seconds: now.__setitem__(0, now[0] + seconds),
    )
    entry = LocalPose(8.0, 1.0, math.pi, 0.01, 100, 120)
    assert executor.return_to_entry(entry).as_tuple() == entry.as_tuple()
    assert len(poses) == 0
    assert all(command["xvel"] == 0.0 for command in socket.commands)


def test_local_box_handoff_drives_reverse_and_returns_forward(monkeypatch):
    tasks = turnaround.build_turnaround_tasks(
        build_box_tasks((0.84, 0.6, 0.0), None, 4.2), carriage_yaw=0.0,
    )
    events = []
    monkeypatch.setitem(CONFIG["carriage_local"], "global_entry_pose", (3.0, 0.2, 0.0))
    monkeypatch.setitem(CONFIG["carriage_local"]["control"], "wheelbase_m", 1.2)
    for name, value in (("loaded_half_width_m", 0.30), ("loaded_front_m", 0.35),
                        ("loaded_rear_m", 0.25)):
        monkeypatch.setitem(CONFIG["carriage_local"], name, value)
    monkeypatch.setitem(CONFIG, "CarriageLength", 4.2)
    monkeypatch.setitem(CONFIG, "CarriageWidth", 2.1)
    monkeypatch.setattr(local_workflow, "set_fixed_loading_route2_parameters", lambda _ws: None)
    monkeypatch.setattr(local_workflow, "set_fork_height", lambda *_args: events.append(("lower",)))
    monkeypatch.setattr(local_workflow, "wait_for_fork", lambda *_args: None)
    monkeypatch.setattr("agv_base_driver.FirstAutoTestV8.workflow._execute_route",
                        lambda _ws, _route, *_args, **kwargs: events.append(("global", kwargs["phase"])))

    class Localizer:
        def __init__(self, *_args, **_kwargs):
            pass

        def initialize(self, _ws):
            events.append(("initialize",))
            entry = LocalPose(8.0, 1.0, 0.0, 0.01, 100, 120)
            return LocalFrame((0.0, 0.0), (1.0, 0.0), (0.0, 0.0), entry)

        def read_pose(self, _ws):
            return LocalPose(0.84, 0.6, 0.0, 0.01, 100, 120)

    class Executor:
        def __init__(self, *_args, **_kwargs):
            pass

        def __enter__(self):
            events.append(("enter",))
            return self

        def __exit__(self, *_args):
            events.append(("release",))

        def execute_segment(self, target, **kwargs):
            events.append(("local", target, kwargs["reverse"]))
            return LocalPose(*target, 0.01, 100, 120)

        def return_to_entry(self, entry, **kwargs):
            events.append(("exit", entry.as_tuple(), kwargs["reverse"]))

    monkeypatch.setattr(local_workflow, "LocalCarriageLocalizer", Localizer)
    monkeypatch.setattr(local_workflow, "LocalRouteExecutor", Executor)
    result = local_workflow.execute_local_box(
        object(), tasks[0], first_point20=tasks[0].point_20,
        carriage_yaw=0.0, forward_start=(1.0, 0.0, 0.0),
        timeout=10.0,
    )
    assert result[:2] == pytest.approx(tasks[0].point_20[:2])
    assert events[0] == ("global", "local_global_entry")
    assert events.count(("initialize",)) == 1
    assert len([event for event in events if event[0] == "local" and event[2]]) == 4
    assert events.index(("lower",)) > events.index(("local", local_workflow._local_points(tasks[0], tasks[0].point_20, 0.0)[20], True))
    assert events[-2] == ("exit", (8.0, 1.0, 0.0), False)
    assert events[-1] == ("release",)


def test_local_box_rejects_loaded_envelope_at_side_wall():
    config = _ready_config()
    from agv_base_driver.FirstAutoTestV8.workflows.carriage_local import _validate_path

    points = {node: (x, 0.25, 0.0) for node, x in ((16, 4.04), (17, 2.84),
                                                     (18, 1.84), (20, 0.84))}
    entry = LocalPose(8.0, 0.25, 0.0, 0.01, 100, 120)
    old = {name: CONFIG["carriage_local"].get(name) for name in
           ("loaded_half_width_m", "loaded_front_m", "loaded_rear_m")}
    try:
        for name in old:
            CONFIG["carriage_local"][name] = config["carriage_local"][name]
        with pytest.raises(ValueError, match="通行范围"):
            _validate_path(points, entry)
    finally:
        CONFIG["carriage_local"].update(old)


@pytest.mark.parametrize("mode", ["manual_turnaround", "camera_turnaround"])
def test_six_box_workflow_reinitializes_and_releases_before_final_map_route(monkeypatch, mode):
    tasks = build_box_tasks((0.84, 0.6, 0.0), None, 4.2)
    events = []
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", mode)
    monkeypatch.setattr(turnaround, "_manual_confirm", lambda index, _msg: events.append(("confirm", index)))
    monkeypatch.setattr(turnaround, "_wait_camera_ok", lambda index, **_kw: events.append(("confirm", index)))
    monkeypatch.setattr(turnaround, "_read_actual_pose", lambda *_args, **_kw: (8.0, 1.0, 0.0))
    monkeypatch.setattr(turnaround, "set_camera_final_return_parameters", lambda _ws: None)
    monkeypatch.setattr(turnaround, "set_fixed_final_return_parameters", lambda _ws: None)
    monkeypatch.setattr(local_workflow, "execute_local_box",
                        lambda _ws, task, **_kw: events.append(("local_complete", task.box_index)) or task.point_20)
    monkeypatch.setattr("agv_base_driver.FirstAutoTestV8.workflow._execute_route",
                        lambda _ws, _route, *_args, **kw: events.append(("global", kw["phase"])))
    result = local_workflow.run_carriage_local_workflow(
        object(), tasks, start_pose=(1.0, 0.0, 0.0), carriage_yaw=0.0,
    )
    assert len(result) == 6
    assert [event for event in events if event[0] == "local_complete"] == [
        ("local_complete", index) for index in range(1, 7)
    ]
    assert [event for event in events if event[0] == "confirm"] == [
        ("confirm", index) for index in range(1, 7)
    ]
    assert events[-2:] == [("local_complete", 6), ("global", "local_final_return")]
