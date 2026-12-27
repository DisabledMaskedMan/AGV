"""Global-map turnaround integration tests: never connect to vehicle or ROS."""
from copy import deepcopy
from types import SimpleNamespace
import math

import pytest

from agv_base_driver.FirstAutoTestV8 import runtime, workflow, main
from agv_base_driver.FirstAutoTestV8.config import CONFIG, FORK_DOWN_HEIGHT
from agv_base_driver.FirstAutoTestV8.core.configuration import (
    turnaround_return_pose, validate_config, validate_turnaround_return_points,
)
from agv_base_driver.FirstAutoTestV8.core.models import CarriageScanResult
from agv_base_driver.FirstAutoTestV8.workflows import turnaround
from agv_base_driver.FirstAutoTestV8.core.moving_fork import MovingForkSample


@pytest.fixture
def global_config(monkeypatch):
    monkeypatch.setitem(CONFIG, "workflow_mode", "six_box")
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "handshake_turnaround")
    monkeypatch.setitem(CONFIG, "turnaround_return_points", {
        "odd": (8.0, 3.0, 0.2), "even": (9.0, 4.0, -0.3), "row_x_step_m": -1.35,
    })
    monkeypatch.setitem(CONFIG, "turnaround_wait_mode", "no_radar")
    runtime.finish_navigation_handshake()
    yield CONFIG
    runtime.finish_navigation_handshake()


@pytest.fixture
def simulated(global_config, monkeypatch):
    events = []
    scan = CarriageScanResult((10., 2., .4), 4.2, 2.2, .4,
                             (1.0, 2.0, .7), front_left=(12., 1.),
                             wall_reference={
                                 "front": [math.cos(.4), math.sin(.4), -(12*math.cos(.4)+math.sin(.4))],
                                 "side": [-math.sin(.4), math.cos(.4), 12*math.sin(.4)-math.cos(.4)]})
    tasks = turnaround.prepare_placement_tasks(scan)
    monkeypatch.setattr(runtime, "ros_node", object())
    monkeypatch.setattr(runtime, "navigation_status_subscription", object())
    monkeypatch.setattr(runtime, "navigation_status_message_origin", lambda info: info.origin)

    def receive(value, origin="external", stamp=0):
        main.handle_navigation_status_message(SimpleNamespace(data=value),
                                              SimpleNamespace(origin=origin, received_timestamp=stamp))

    def publish(value):
        events.append(("send", value))
        receive(value, "local")
        assert not runtime.navigation_handshake_received()
        return True

    def spin(**kwargs):
        if runtime.handshake_waiting:
            receive('{"protocol":"RACK_PICKUP_MOTION_ERROR_V1"}')
            receive("ok", "unknown")
            assert not runtime.navigation_handshake_received()
            receive("ok")
            events.append(("ack",))
        else:
            receive("ok")  # queued callbacks during drain cannot arm the next box

    monkeypatch.setattr(runtime, "publish_pickup_status", publish)
    monkeypatch.setattr(runtime, "spin_once", spin)
    monkeypatch.setattr(turnaround, "_manual_confirm", lambda box, _msg: events.append(("manual", box)))
    monkeypatch.setattr(turnaround, "_wait_camera_ok", lambda *_a, **_k: pytest.fail("formal flow used camera"))
    monkeypatch.setattr(turnaround, "apply_pickup_lateral_compensation", lambda *_a, **_k: pytest.fail("visual correction used"))
    monkeypatch.setattr(turnaround, "apply_paired_spacing_compensation", lambda *_a, **_k: pytest.fail("pair inheritance used"))
    monkeypatch.setattr(turnaround, "_wait_for_turnaround_stop",
                        lambda _ws, **kw: events.append(("stop", kw["endpoint"])))
    rotations = []

    def rotate(_ws, **kwargs):
        if "target_yaw" in kwargs:
            assert kwargs["target_yaw"] == pytest.approx(math.degrees(scan.carriage_angle))
        else:
            assert kwargs["angle"] == pytest.approx(180.)
        assert kwargs["require_route_idle"] is True
        rotations.append(kwargs)
        events.append(("rotate", len(rotations)))
        return {"state": "DONE", "final_pose": (99., 99., .9)}

    monkeypatch.setattr(turnaround, "rotate_in_place_to_yaw", rotate)
    starts = [(2.+i*.1, 6.+i*.2, -1.+i*.1) for i in range(6)]
    actual20 = [(t.point_20[0]+.01, t.point_20[1]-.02, t.point_20[2]) for t in tasks]
    poses = iter([scan.scan_pose] + [pose for pair in zip(starts, actual20) for pose in pair])

    def read(_ws, context):
        pose = next(poses)
        events.append(("pose", context, pose))
        return dict(zip(("x", "y", "yaw"), pose))

    monkeypatch.setattr(workflow, "_read_pose_with_context", read)
    routes = []
    sample_queue = []
    clock = [0.0]
    monkeypatch.setattr(turnaround.fork_motion, "confirm_parked", lambda _ws: events.append(("parked",)))
    monkeypatch.setattr(turnaround.fork_motion, "read_height", lambda _ws: .137)
    monkeypatch.setattr(turnaround.fork_motion, "take_sample", lambda _ws: sample_queue.pop(0))
    monkeypatch.setattr(turnaround.fork_motion, "wait_height_parked",
                        lambda _ws, h, _emit: events.append(("fork_done", h)))
    monkeypatch.setattr(turnaround.fork_motion, "stop_failed_motion",
                        lambda _ws, _emit: events.append(("abort_stop",)))

    def execute(_ws, route, _timeout, wait, left, right, **kw):
        assert (wait, left, right) == ("no_radar", False, False)
        assert "node_speed" in kw
        nodes = turnaround._route_nodes(route)
        from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes
        expected_height = .137 if kw["phase"] == "turnaround_forward" else .11 if kw["phase"] == "turnaround_approach" else .03
        assert all(node.fork_height == expected_height for node in decode_route_writes(route))
        events.append(("route", kw["box_index"], kw["phase"]))
        routes.append((kw, nodes))
        assert kw["retry_deviation"] is False
        if kw.get("on_poll") is not None:
            for node in nodes:
                clock[0] += 1.
                sample_queue.append(MovingForkSample(clock[0], node[1], .03, True, True))
                kw["on_poll"](_ws)

    monkeypatch.setattr(workflow, "_execute_route", execute)
    for name in ("set_fixed_approach_parameters", "set_fixed_loading_route1_parameters", "set_fixed_loading_route2_parameters", "set_fixed_return_parameters", "set_fixed_final_return_parameters"):
        monkeypatch.setattr(turnaround, name, lambda *_a: None)
    monkeypatch.setattr(turnaround, "set_fork_height", lambda _ws, h: events.append(("lift" if h == .11 else "lower", h)))
    monkeypatch.setattr(turnaround, "wait_for_fork", lambda _ws, _t, h: events.append(("fork_done", h)))
    return SimpleNamespace(events=events, scan=scan, tasks=tasks, starts=starts,
                           actual20=actual20, routes=routes, rotations=rotations,
                           receive=receive)


@pytest.mark.parametrize("mode", ["handshake_turnaround", "manual_turnaround"])
def test_full_six_box_sequence_and_unchanged_placement(simulated, monkeypatch, mode):
    s = simulated
    before = deepcopy(s.tasks)
    if mode == "manual_turnaround":
        monkeypatch.setattr(runtime, "ros_node", None)
        monkeypatch.setattr(runtime, "publish_pickup_status", lambda *_a: pytest.fail("manual used ROS"))
        monkeypatch.setattr(runtime, "spin_once", lambda **_kw: pytest.fail("manual used ROS"))
    result = turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                            carriage_yaw=s.scan.carriage_angle, confirmation_mode=mode,
                            placement_prepared=True)
    assert result == s.actual20
    assert s.tasks == before
    assert len(s.rotations) == (11 if mode == "handshake_turnaround" else 6)
    assert len(s.routes) == 13
    approach_kw, approach = s.routes[0]
    assert approach_kw["phase"] == "turnaround_approach"
    assert [n[0] for n in approach] == [2, 29]
    assert approach[-1][1] == pytest.approx((*turnaround_return_pose(1, CONFIG)[:2], 0.0))
    from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes
    assert decode_route_writes(turnaround.build_route([(2, s.scan.scan_pose, 0), (29, approach[-1][1], 0)], fork_height=.1, verbose=False))[0].route_type == 0
    sends = [e for e in s.events if e[0] == "send"]
    assert sends == ([("send", "ok")] * 6 if mode == "handshake_turnaround" else [])
    assert sum(e[0] == "ack" for e in s.events) == (6 if mode == "handshake_turnaround" else 0)
    assert sum(e[0] == "manual" for e in s.events) == (6 if mode == "manual_turnaround" else 0)
    for i in range(6):
        forward_kw, forward = s.routes[1 + i * 2]
        assert forward_kw["phase"] == "turnaround_forward"
        expected_ids = [2, 16, 17, 18, 20] if i < 4 else [2, 17, 18, 20]
        assert [n[0] for n in forward] == expected_ids
        assert forward[0][1] == pytest.approx(s.starts[i])
        assert all(node[2] == 0 for node in forward)
        for node in forward[1:]:
            assert node[1] == pytest.approx(getattr(before[i], f"point_{node[0]}"))
        return_kw, returned = s.routes[2 + i * 2]
        if i < 5:
            expected_return = ([20, 18, 17, 16, 30 if i % 2 == 0 else 29]
                               if i < 4 else [20, 18, 17, 30])
            assert [n[0] for n in returned] == expected_return
            assert all(node[2] == 0 for node in returned)
            assert returned[-1][1] == pytest.approx(turnaround_return_pose(i + 2, CONFIG))
        else:
            assert return_kw["phase"] == "turnaround_final_return"
            assert [n[0] for n in returned] == [20, 57]
            expected = turnaround._route_nodes(turnaround.build_final_return_route(
                s.actual20[i], s.scan.scan_pose, carriage_yaw=s.scan.carriage_angle))
            assert returned == expected
    meaningful = [e[0] if e[0] != "route" else e[2] for e in s.events
                  if e[0] in ("send", "ack", "manual", "rotate", "route", "lower", "lift", "fork_done")]
    expected = ["turnaround_approach"]
    for i in range(6):
        if mode == "handshake_turnaround":
            expected += ["fork_done"]
            if i > 0:
                expected += ["rotate"]
        expected += (["send", "ack"] if mode == "handshake_turnaround" else ["manual"])
        expected += ["rotate", "turnaround_forward", "lower", "fork_done"]
        expected += (["turnaround_return", "lift", "fork_done"] if i < 5 else ["turnaround_final_return"])
    assert meaningful == expected


def test_scan_layout_prints_each_box_global_xy_and_carriage_relative_deltas(
        global_config, capsys):
    scan = CarriageScanResult(
        (9.52, .56, -3.14), 4.2, 2.2, -3.14, (1., 2., 0.),
        front_left=(10.32, 1.05),
    )
    tasks = turnaround.prepare_placement_tasks(scan)
    output = capsys.readouterr().out
    for task in tasks:
        for name in ("point_16", "point_17", "point_18"):
            point = getattr(task, name)
            dx, dy = point[0] - task.point_20[0], point[1] - task.point_20[1]
            assert f"{name[-2:]}  {dx:+.4f}  {dy:+.4f}" in output
    assert "车厢纵向(m)  车厢横向(m)" in output
    assert "20  +0.0000  +0.0000" in output


def test_fifth_box_lifts_at_17_not_16(simulated, monkeypatch):
    s = simulated
    previous_sample = turnaround.fork_motion.take_sample
    previous_send = turnaround.set_fork_height
    latest = [None]
    lifts = []
    def sample(ws):
        value = previous_sample(ws)
        latest[0] = value.pose
        return value
    def send(ws, height):
        if height == .11:
            lifts.append(latest[0])
        return previous_send(ws, height)
    monkeypatch.setattr(turnaround.fork_motion, "take_sample", sample)
    monkeypatch.setattr(turnaround, "set_fork_height", send)
    turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                   carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    assert len(lifts) == 5
    point17 = s.tasks[4].point_17
    point16 = s.tasks[4].point_16
    assert math.hypot(lifts[4][0]-point17[0], lifts[4][1]-point17[1]) <= .30
    assert math.hypot(lifts[4][0]-point16[0], lifts[4][1]-point16[1]) > .30


def test_fifth_box_missing_17_lift_aborts_before_sixth_request(simulated, monkeypatch):
    s = simulated
    previous = turnaround.fork_motion.take_sample
    def sample(ws):
        value = previous(ws)
        if sum(event[0] == 'send' for event in s.events) == 5:
            return MovingForkSample(value.at, (999., 999., 0.), value.height,
                                    value.route_active, value.moving)
        return value
    monkeypatch.setattr(turnaround.fork_motion, 'take_sample', sample)
    with pytest.raises(RuntimeError, match='17'):
        turnaround.run('offline', s.tasks, start_pose=s.scan.scan_pose,
                       carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    assert sum(event[0] == 'send' for event in s.events) == 5
    assert s.events[-1] == ('abort_stop',)


@pytest.mark.parametrize("next_box,expected", [
    (2, (9., 4., -.3)), (3, (6.65, 3., .2)), (4, (7.65, 4., -.3)),
    (5, (5.3, 3., .2)), (6, (6.3, 4., -.3)),
])
def test_return_selected_by_next_box_and_global_negative_x(global_config, next_box, expected):
    assert turnaround_return_pose(next_box, CONFIG) == pytest.approx(expected)


@pytest.mark.parametrize("pose", [None, (1, 2), (1, 2, float('nan')), (1, float('inf'), 0), (True, 0, 0), ("1", 2, 0)])
def test_return_config_rejects_missing_or_invalid_values_before_motion(global_config, pose, monkeypatch):
    monkeypatch.setitem(CONFIG["turnaround_return_points"], "odd", pose)
    with pytest.raises(ValueError, match="turnaround_return_points.odd"):
        validate_config(CONFIG)


def test_formal_mode_rejects_camera_and_accepts_manual(global_config):
    with pytest.raises(ValueError, match="camera_turnaround"):
        validate_config(dict(CONFIG, point_4_confirmation_mode="camera_turnaround"))
    assert validate_config(dict(CONFIG, point_4_confirmation_mode="manual_turnaround"))


@pytest.mark.parametrize("failure", ["loaded_timeout", "not_done", "fresh_pose"])
def test_failure_aborts_without_next_route_or_handoff(simulated, monkeypatch, failure):
    s = simulated
    if failure == "fresh_pose":
        monkeypatch.setattr(workflow, "_read_pose_with_context", lambda *_a: (_ for _ in ()).throw(RuntimeError("pose unavailable")))
    else:
        count = 0
        original = turnaround.rotate_in_place_to_yaw
        def rotate(*a, **kw):
            nonlocal count
            count += 1
            if failure == "not_done" and count == 1:
                return {"state": "FAILED"}
            if failure == "loaded_timeout" and count == 1:
                raise TimeoutError("rotation failed")
            return original(*a, **kw)
        monkeypatch.setattr(turnaround, "rotate_in_place_to_yaw", rotate)
    with pytest.raises((TimeoutError, RuntimeError)):
        turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                       carriage_yaw=.4, placement_prepared=True)
    assert [e for e in s.events if e[0] == "send"] == ([] if failure == "fresh_pose" else [("send", "ok")])
    assert len(s.routes) == (0 if failure == "fresh_pose" else 1)
    assert not runtime.handshake_waiting


def test_scoped_ack_discards_own_unknown_stale_duplicate_and_json(global_config):
    runtime.finish_navigation_handshake()
    assert not runtime.store_navigation_handshake_ok("ok", verified_external=True)
    runtime.begin_navigation_handshake()
    started = runtime.handshake_started_ns
    assert not runtime.store_navigation_handshake_ok("ok", verified_external=False)
    assert not runtime.store_navigation_handshake_ok("{}", verified_external=True)
    assert not runtime.store_navigation_handshake_ok("OK", verified_external=True)
    assert not runtime.store_navigation_handshake_ok("ok", verified_external=True, received_timestamp=started-1)
    assert runtime.store_navigation_handshake_ok("ok", verified_external=True, received_timestamp=started+1)
    assert not runtime.store_navigation_handshake_ok("ok", verified_external=True)
    runtime.finish_navigation_handshake()
    assert not runtime.navigation_handshake_received()


def test_handshake_waits_and_publish_failure_closes_window(global_config, monkeypatch):
    runtime.finish_navigation_handshake()
    monkeypatch.setattr(runtime, "ros_node", object())
    monkeypatch.setattr(runtime, "navigation_status_subscription", object())
    monkeypatch.setitem(CONFIG, "turnaround_confirmation_timeout", .01)
    published = []
    monkeypatch.setattr(runtime, "publish_pickup_status", lambda v: published.append(v) or True)
    spins = []
    def spin_once(**kwargs):
        if runtime.handshake_waiting:
            spins.append(kwargs)
            if len(spins) == 3:
                runtime.store_navigation_handshake_ok("ok", verified_external=True)
    monkeypatch.setattr(runtime, "spin_once", spin_once)
    monkeypatch.setattr(turnaround.time, "monotonic", lambda: 1000000.0 * len(spins))
    turnaround._wait_handshake_ok(1)
    assert len(spins) == 3
    assert published == ["ok"]
    assert not runtime.handshake_waiting
    monkeypatch.setattr(runtime, "publish_pickup_status", lambda _v: False)
    with pytest.raises(RuntimeError):
        turnaround._wait_handshake_ok(1)
    assert not runtime.handshake_waiting


@pytest.mark.parametrize("initial_missing", [False, True])
def test_pickup_laser_loss_keeps_one_handshake_until_external_ack(
        global_config, monkeypatch, initial_missing):
    import socket
    from agv_base_driver.FirstAutoTestV8.core import manual_recovery
    monkeypatch.setattr(socket.socket, "connect", lambda *_a: pytest.fail("vehicle/network I/O"))
    monkeypatch.setattr(manual_recovery, "await_confirmation",
                        lambda *_a, **_kw: pytest.fail("10050 interrupted pickup"))
    monkeypatch.setattr(runtime, "ros_node", object())
    monkeypatch.setattr(runtime, "navigation_status_subscription", object())
    published, spins, records, reads = [], [], [], []
    base = {"statuCode": 6, "pos": {"mapname": "local"}, "movement": 1}

    def status(missing):
        return dict(deepcopy(base), errorcode=[10050] if missing else [],
                    errcode=10050 if missing else 0, scanhz=0 if missing else 10)

    statuses = [status(initial_missing)] + [status(v) for v in (True, True, False, True, True)]
    before = deepcopy(statuses)
    def read(_ws, **_kw):
        assert _ws == "offline"
        reads.append(len(reads))
        return statuses[len(reads)-1]
    def spin(**_kw):
        if runtime.handshake_waiting:
            spins.append(1)
            if len(spins) == 5:
                assert runtime.store_navigation_handshake_ok("ok", verified_external=True)
    monkeypatch.setattr(turnaround, "get_agv_status", read)
    monkeypatch.setattr(runtime, "spin_once", spin)
    monkeypatch.setattr(runtime, "publish_pickup_status", lambda v: published.append(v) or True)
    monkeypatch.setattr(turnaround.time, "monotonic", lambda: len(spins)*2.0)
    recorder = SimpleNamespace(record_event=lambda name, **kw: records.append((name, kw)))
    turnaround._wait_handshake_ok(2, recorder=recorder, ws="offline",
                                  expected_map="local", require_3d=True)
    assert published == ["ok"] and len(spins) == 5 and len(reads) == 6
    assert not runtime.handshake_waiting
    assert statuses == before  # Never strip error fields from the diagnostic feedback.
    transitions = [name for name, _kw in records if name.startswith("pickup_navigation_laser_")]
    assert transitions == ["pickup_navigation_laser_missing", "pickup_navigation_laser_recovered",
                           "pickup_navigation_laser_missing"]
    assert records[-1][0] == "pickup_acknowledged"
    # Even if external ok arrives during laser loss, our next motion check stays strict.
    with pytest.raises(RuntimeError, match="10050"):
        turnaround.fork_motion.check_status(statuses[-1])


@pytest.mark.parametrize("change", [
    {"errorcode": [10050, 10010]}, {"errcode": 10010}, {"emgstop": True},
    {"issoftpause": True}, {"collisionwarning": True},
    {"pos": {"mapname": "other"}}, {"statuCode": 2}, {"statuCode": 0},
])
def test_pickup_laser_exception_preserves_other_poll_checks(global_config, monkeypatch, change):
    import socket
    from agv_base_driver.FirstAutoTestV8.core import manual_recovery
    monkeypatch.setattr(socket.socket, "connect", lambda *_a: pytest.fail("vehicle/network I/O"))
    monkeypatch.setattr(runtime, "ros_node", object())
    monkeypatch.setattr(runtime, "navigation_status_subscription", object())
    good = {"statuCode": 6, "pos": {"mapname": "local"}, "movement": 0}
    bad = dict(deepcopy(good), errorcode=[10050], errcode=10050)
    bad.update(change)
    statuses = iter([good, bad])
    published, pauses = [], []
    monkeypatch.setattr(turnaround, "get_agv_status", lambda *_a, **_kw: next(statuses))
    monkeypatch.setattr(turnaround, "_capture_paused_pose", lambda *_a: (1., 2., 0.))
    def pause(exc, *_a):
        pauses.append(str(exc))
        raise RuntimeError("manual pause retained")
    monkeypatch.setattr(manual_recovery, "await_confirmation", pause)
    monkeypatch.setattr(runtime, "publish_pickup_status", lambda v: published.append(v) or True)
    monkeypatch.setattr(runtime, "spin_once", lambda **_kw: None)
    with pytest.raises(RuntimeError, match="manual pause retained"):
        turnaround._wait_handshake_ok(2, ws="offline", expected_map="local", require_3d=True)
    assert len(pauses) == 1 and published == ["ok"]
    assert not runtime.handshake_waiting


def test_preview_has_six_placements_five_configured_returns_and_final57(global_config, capsys):
    preview = turnaround.print_turnaround_simulation()
    assert len(preview["boxes"]) == 6
    for i, box in enumerate(preview["boxes"]):
        assert box["loaded_rotation_deg"] is None
        assert math.isfinite(box["target_yaw"])
        if i < 5:
            assert box["return_pose"] == pytest.approx(turnaround_return_pose(i+2, CONFIG))
            assert box["empty_rotation_deg"] is None
            assert turnaround._route_nodes(box["return_route"])[-1][0] == (30 if i % 2 == 0 else 29)
        else:
            assert box["empty_rotation_deg"] is None
            assert turnaround._route_nodes(box["return_route"])[-1][0] == 57
    assert "车厢yaw" in capsys.readouterr().out


def test_preview_unconfigured_returns_stay_unresolved(global_config, monkeypatch):
    monkeypatch.setitem(CONFIG["turnaround_return_points"], "odd", None)
    preview = turnaround.print_turnaround_simulation()
    assert all(box["return_route"] is None for box in preview["boxes"][:5])
    assert preview["boxes"][5]["return_route"] is not None


@pytest.mark.parametrize("mode", ["handshake_turnaround", "manual_turnaround"])
def test_main_initializes_only_required_ros_topics(global_config, monkeypatch, mode):
    import sys
    from types import ModuleType
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", mode)
    monkeypatch.setattr(main, "_run", lambda *_a, **_kw: None)
    monkeypatch.setattr(runtime, "websocket_connection", None)
    subscriptions, publications = [], []
    class Node:
        def create_publisher(self, _type, topic, _depth):
            publications.append(topic)
            return object()
        def create_subscription(self, _type, topic, callback, _depth):
            subscriptions.append(topic)
            return object()
        def destroy_node(self):
            pass
    ros = ModuleType('rclpy')
    ros.init = lambda: None
    ros.create_node = lambda _name: Node()
    ros.ok = lambda: True
    ros.shutdown = lambda: None
    std = ModuleType('std_msgs')
    msg = ModuleType('std_msgs.msg')
    msg.String = type('String', (), {})
    if mode == "manual_turnaround":
        # Importing rclpy in manual mode would raise immediately.
        monkeypatch.setitem(sys.modules, 'rclpy', None)
        monkeypatch.setitem(sys.modules, 'std_msgs.msg', None)
    else:
        monkeypatch.setitem(sys.modules, 'rclpy', ros)
        monkeypatch.setitem(sys.modules, 'std_msgs', std)
        monkeypatch.setitem(sys.modules, 'std_msgs.msg', msg)
    main.main([])
    expected = [CONFIG["navigation_status_topic"]] if mode == "handshake_turnaround" else []
    assert subscriptions == expected
    assert publications == ([CONFIG["pickup_status_topic"]] if mode == "handshake_turnaround" else [])
    assert runtime.camera_subscription is None
    assert runtime.laser_publisher is None
    assert not runtime.handshake_waiting


def test_unset_return_points_abort_main_before_ros_or_vehicle(global_config, monkeypatch):
    monkeypatch.setitem(CONFIG["turnaround_return_points"], "even", None)
    monkeypatch.setattr(main, "_run", lambda *_a, **_kw: pytest.fail("invalid config entered vehicle workflow"))
    with pytest.raises(ValueError, match="turnaround_return_points.even"):
        main.main([])


@pytest.mark.parametrize('failure', ['approach', 'park'])
def test_initial_approach_failure_never_requests_pickup(simulated, monkeypatch, failure):
    if failure == 'approach':
        execute = workflow._execute_route
        def fail_approach(*args, **kwargs):
            if kwargs['phase'] == 'turnaround_approach':
                raise RuntimeError('approach failed')
            return execute(*args, **kwargs)
        monkeypatch.setattr(workflow, '_execute_route', fail_approach)
    else:
        monkeypatch.setattr(turnaround.fork_motion, 'confirm_parked',
                            lambda *_: (_ for _ in ()).throw(RuntimeError('park failed')))
    with pytest.raises(RuntimeError):
        turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                       carriage_yaw=simulated.scan.carriage_angle, placement_prepared=True)
    assert not any(event[0] in ('send', 'rotate') for event in simulated.events)
    assert simulated.events[-1] == ('abort_stop',)


@pytest.mark.parametrize("failure", ["fork", "return_route", "fresh_nan"])
def test_downstream_failure_never_sends_next_ok(simulated, monkeypatch, failure):
    if failure == "fork":
        original_wait = turnaround.fork_motion.wait_height_parked
        def fail_after_pickup(ws, height, emit):
            if height == FORK_DOWN_HEIGHT:
                raise TimeoutError("fork")
            return original_wait(ws, height, emit)
        monkeypatch.setattr(turnaround.fork_motion, "wait_height_parked", fail_after_pickup)
    elif failure == "return_route":
        execute = workflow._execute_route
        def fail_return(*a, **kw):
            if kw['phase'] == 'turnaround_return':
                raise RuntimeError("return failed")
            return execute(*a, **kw)
        monkeypatch.setattr(workflow, "_execute_route", fail_return)
    else:
        monkeypatch.setattr(workflow, "_read_pose_with_context", lambda *_a: {'x': float('nan'), 'y': 0, 'yaw': 0})
    s = simulated
    with pytest.raises((TimeoutError, RuntimeError, ValueError)):
        turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                       carriage_yaw=.4, placement_prepared=True)
    assert [e for e in s.events if e[0] == "send"] == ([] if failure == "fresh_nan" else [("send", "ok")])
    assert len(s.rotations) == (0 if failure == "fresh_nan" else 1)
    assert not runtime.handshake_waiting


def test_formal_validation_ignores_removed_visual_configuration(global_config):
    config = dict(CONFIG, pickup_lateral_compensation=None,
                  paired_box_spacing_compensation=None, camera_pose_total_timeout=None,
                  turnaround_point_50=None, FIRST_PHOTO_POSE=None)
    assert validate_config(config)


def test_formal_global_flow_rejects_local_mode(global_config):
    with pytest.raises(ValueError, match="global_map"):
        validate_config(dict(CONFIG, localization_mode="carriage_local"))


def test_parking_timeout_never_starts_rotation(global_config, monkeypatch):
    class Socket:
        def send(self, _data): pass
        def recv(self): pass
    monkeypatch.setattr(turnaround, "get_agv_status", lambda *_a, **_k: {"movement": 1})
    monkeypatch.setattr(turnaround, "rotate_in_place_to_yaw", lambda *_a, **_kw: pytest.fail("moving chassis rotated"))
    monkeypatch.setitem(CONFIG['rotate_in_place'], 'timeout', .01)
    with pytest.raises(TimeoutError, match="停车超时"):
        turnaround._rotate(workflow, Socket(), None, 1, "turnaround_loaded", strict=True)


def test_main_scans_once_and_keeps_current_global_map(simulated, monkeypatch, tmp_path):
    from agv_base_driver.FirstAutoTestV8 import scan_backend
    from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
    s = simulated
    monkeypatch.setattr(main, "RunRecorder", lambda _path: RunRecorder(str(tmp_path)))
    monkeypatch.setattr(scan_backend, "preflight", lambda _config: None)
    monkeypatch.setattr(main.websocket, "create_connection", lambda *_a, **_kw: "offline")
    monkeypatch.setattr(main, "confirm_before_scan", lambda *_a, **_kw: True)
    monkeypatch.setattr("builtins.input", lambda _prompt: "")
    monkeypatch.setattr(main, "ensure_fork_at_handoff_before_scan", lambda _ws: None)
    for name in ("start", "finish_scan", "close"):
        monkeypatch.setattr(main.roi_telemetry, name, lambda *_a, **_kw: None)
    monkeypatch.setattr(runtime, "carriage_model_diagnostics", None)
    scans = []
    monkeypatch.setattr(main, "scan_carriage", lambda _ws: scans.append("scan") or s.scan)
    monkeypatch.setattr(main, "make_map_client", lambda *_a, **_kw: pytest.fail("global run created map client"))
    for name in ("MapClient", "DynamicSingleBoxWorkflow", "DynamicMapBatchWorkflow", "WheelMappingController"):
        monkeypatch.setattr(main, name, lambda *_a, **_kw: pytest.fail("global run initialized mapping"))
    from agv_base_driver import lora_caller
    monkeypatch.setattr(lora_caller, "SerialPort", lambda *_a, **_kw: pytest.fail("global run opened caller serial"))
    monkeypatch.setattr(main, "_run_dynamic_single_box", lambda *_a, **_kw: pytest.fail("global run entered single-box mapping"))
    monkeypatch.setattr(main, "_run_dynamic_map_batch", lambda *_a, **_kw: pytest.fail("global run entered mapping"))
    try:
        result = main._run("offline")
    finally:
        runtime.websocket_connection = None
    assert scans == ["scan"]
    assert result == s.actual20
    assert len(s.rotations) == 11
    assert len(s.routes) == 13


@pytest.mark.parametrize("value", [None, -1, 0, float('nan'), float('inf')])
def test_rotation_timeout_is_validated_before_start(global_config, value):
    rotation = dict(CONFIG["rotate_in_place"], timeout=value)
    with pytest.raises(ValueError, match="rotate_in_place.timeout"):
        validate_config(dict(CONFIG, rotate_in_place=rotation))


@pytest.mark.parametrize("mode", ["handshake_turnaround", "manual_turnaround"])
def test_node_speed_invalid_in_both_formal_modes(global_config, mode):
    config = deepcopy(CONFIG)
    config['point_4_confirmation_mode'] = mode
    config['fixed_route_parameters']['return']['节点速度'] = -1
    with pytest.raises(ValueError, match="节点速度"):
        validate_config(config)


@pytest.mark.parametrize("key,value", [
    ("pickup_status_topic", "/agv/navigation_status"),
    ("pickup_status_topic", None), ("navigation_status_topic", "relative"),
    ("pickup_status_topic", "/bad topic"),
])
def test_handshake_topics_fail_before_connection(global_config, key, value):
    with pytest.raises(ValueError, match="topic"):
        validate_config(dict(CONFIG, **{key: value}))


def test_button_placeholder_does_not_require_future_start(global_config):
    assert CONFIG['batch_start'] == {
        'trigger': 'cli', 'map_preparation': 'current_global',
        'button': {'enabled': False, 'caller_id': 2, 'button_id': 1,
                   'global_mapping_start_pose': None},
    }
    assert validate_config(CONFIG)


@pytest.mark.parametrize("change", [
    {'trigger': 'button'}, {'map_preparation': 'build_batch'},
    {'button': {'enabled': True, 'global_mapping_start_pose': (1., 2., 0.)}},
])
def test_reserved_button_activation_fails_closed(global_config, change):
    start = dict(CONFIG['batch_start'], **change)
    with pytest.raises(ValueError, match="按钮建图入口尚未启用"):
        validate_config(dict(CONFIG, batch_start=start))


def test_pickup_publication_uses_string_without_echo_budget(global_config, monkeypatch):
    import sys
    from types import ModuleType
    msg = ModuleType('std_msgs.msg')
    msg.String = type('String', (), {})
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', msg)
    sent = []
    publisher = SimpleNamespace(topic_name=CONFIG['pickup_status_topic'],
                                publish=lambda m: sent.append((CONFIG['pickup_status_topic'], m.data)))
    monkeypatch.setattr(runtime, 'laser_publisher', publisher)
    monkeypatch.setattr(runtime, 'navigation_status_subscription', object())
    monkeypatch.setattr(runtime, 'navigation_status_local_echoes', 0)
    assert runtime.publish_pickup_status('ok')
    assert sent == [('/agv/pickup_status', 'ok')]
    assert runtime.navigation_status_local_echoes == 0


@pytest.mark.parametrize('source,expected', [('peer', 'external'), ('own', 'local'),
                                            ('missing', 'unknown'), ('zero', 'unknown')])
def test_message_origin_looks_up_receive_topic_only(global_config, monkeypatch, source, expected):
    queries = []
    endpoints = [SimpleNamespace(node_name='peer', node_namespace='/', endpoint_gid=[1, 2]),
                 SimpleNamespace(node_name='navigation_control_node', node_namespace='/', endpoint_gid=[3, 4])]
    def lookup(topic):
        queries.append(topic)
        assert topic == '/agv/navigation_status'
        return endpoints
    monkeypatch.setattr(runtime, 'ros_node', SimpleNamespace(
        get_name=lambda: 'navigation_control_node', get_namespace=lambda: '/',
        get_publishers_info_by_topic=lookup))
    monkeypatch.setattr(runtime, 'laser_publisher', None)  # TX discovery is not needed
    monkeypatch.setattr(runtime, 'navigation_status_subscription',
                        SimpleNamespace(topic_name='/agv/navigation_status'))
    gid = {'peer': [1, 2], 'own': [3, 4], 'missing': [5, 6], 'zero': [0, 0]}[source]
    assert runtime.navigation_status_message_origin(SimpleNamespace(publisher_gid=gid)) == expected
    assert queries == ([] if source == 'zero' else ['/agv/navigation_status'])


def test_explicit_return_goals_do_not_read_or_mutate_global_configuration(simulated, monkeypatch):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    s = simulated
    context = SixBoxMapContext()
    goals = SixBoxReturnGoals(context, tuple((50. + i, 8., .5) for i in range(5)))
    before = deepcopy(CONFIG)
    result = turnaround.run('offline', s.tasks, start_pose=s.scan.scan_pose,
                            carriage_yaw=.4, placement_prepared=True,
                            map_context=context, return_goals=goals,
                            confirmation_mode='handshake_turnaround')
    assert result == s.actual20
    assert CONFIG == before
    for i in range(5):
        assert s.routes[2*i + 2][1][-1][1] == goals.for_next_box(i + 2)


def test_future_batch_map_rejects_unbound_anchor_and_global_goals(simulated):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    with pytest.raises(ValueError, match='可信转换锚点'):
        SixBoxMapContext(frame='batch_map', map_name='batch')
    local = SixBoxMapContext(frame='batch_map', map_name='map1', batch_id='batch1', anchor_id='paired-S')
    with pytest.raises(ValueError, match='先计算全局X偏移'):
        SixBoxReturnGoals.from_global_config(CONFIG, local)
    global_goals = SixBoxReturnGoals.from_global_config(CONFIG)
    with pytest.raises(ValueError, match='上下文不一致'):
        turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                       placement_prepared=True, map_context=local, return_goals=global_goals)
    assert simulated.events == []


@pytest.mark.parametrize('poses', [[], [(1., 2., 0.)] * 4,
                                  [(1., 2., float('nan'))] * 5,
                                  [(True, 2., 0.)] * 5])
def test_explicit_goals_reject_incomplete_or_invalid_values(poses):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    with pytest.raises(ValueError):
        SixBoxReturnGoals(SixBoxMapContext(), poses)


def test_batch_guard_blocks_other_threads_and_processes(tmp_path, monkeypatch):
    import concurrent.futures
    import fcntl
    from agv_base_driver.FirstAutoTestV8.core import six_box
    lock_path = str(tmp_path / 'batch.lock')
    monkeypatch.setattr(six_box, 'BATCH_LOCK_PATH', lock_path)
    with six_box.six_box_batch_guard():
        with six_box.six_box_batch_guard():  # entrypoint -> runner nesting
            pass
        def competing_thread():
            with six_box.six_box_batch_guard():
                pytest.fail('concurrent batch entered')
        with concurrent.futures.ThreadPoolExecutor(max_workers=1) as pool:
            with pytest.raises(RuntimeError, match='正在执行'):
                pool.submit(competing_thread).result(timeout=1)
        with open(lock_path, 'a+') as separate_process_handle:
            with pytest.raises(BlockingIOError):
                fcntl.flock(separate_process_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    with open(lock_path, 'a+') as other_handle:
        fcntl.flock(other_handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(RuntimeError, match='另一进程'):
            with six_box.six_box_batch_guard():
                pytest.fail('entered while external lock held')
    with six_box.six_box_batch_guard():
        pass


def test_scan_api_reuses_external_resources_and_persists_handshakes(simulated, monkeypatch, tmp_path):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
    import json
    s = simulated
    context = SixBoxMapContext()
    goals = SixBoxReturnGoals.from_global_config(CONFIG, context)
    monkeypatch.setitem(CONFIG, 'point_4_confirmation_mode', 'manual_turnaround')
    before = deepcopy(CONFIG)
    events = []
    monkeypatch.setattr('builtins.input', lambda _prompt: '')
    monkeypatch.setattr(main, 'ensure_fork_at_handoff_before_scan', lambda _ws: events.append('fork'))
    monkeypatch.setattr(main, 'scan_carriage', lambda _ws: events.append('scan') or s.scan)
    monkeypatch.setattr(runtime, 'carriage_model_diagnostics', None)
    monkeypatch.setattr(main.websocket, 'create_connection', lambda *_a, **_k: pytest.fail('API reconnected'))
    monkeypatch.setattr(main, 'RunRecorder', lambda *_a: pytest.fail('API recreated recorder'))
    recorder = RunRecorder(str(tmp_path))
    try:
        result = main.scan_and_execute_six('offline', map_context=context, return_goals=goals,
                                           confirmation_mode='handshake_turnaround', recorder=recorder,
                                           on_scan_start=lambda: events.append('scan_start'),
                                           on_scan_finished=lambda: events.append('scan_end'))
        log = json.loads(recorder.json_path.read_text())
    finally:
        recorder.close()
    assert result == s.actual20
    assert CONFIG == before
    assert events == ['scan_start', 'fork', 'scan', 'scan_end']
    intents = [e for e in log['events'] if e['event_type'] == 'pickup_request_intent']
    replies = [e for e in log['events'] if e['event_type'] == 'pickup_acknowledged']
    assert [e['box_index'] for e in intents] == list(range(1, 7))
    assert [e['box_index'] for e in replies] == list(range(1, 7))
    assert all(e['topic'] == '/agv/pickup_status' for e in intents)
    assert all(e['topic'] == '/agv/navigation_status' for e in replies)


@pytest.mark.parametrize('phase', ['turnaround_forward', 'turnaround_return', 'turnaround_final_return'])
def test_any_route_failure_propagates_without_further_request(simulated, monkeypatch, phase):
    original = workflow._execute_route
    def fail(*a, **kw):
        if kw['phase'] == phase:
            raise RuntimeError('route failed')
        return original(*a, **kw)
    monkeypatch.setattr(workflow, '_execute_route', fail)
    with pytest.raises(RuntimeError, match='route failed'):
        turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                       carriage_yaw=.4, placement_prepared=True)
    assert sum(e[0] == 'send' for e in simulated.events) == (6 if phase == 'turnaround_final_return' else 1)
    assert not runtime.handshake_waiting


def test_first_stop_failure_does_not_publish(simulated, monkeypatch):
    def fail(*_a, **_kw):
        raise TimeoutError('not stopped')
    monkeypatch.setattr(turnaround, '_wait_for_turnaround_stop', fail)
    with pytest.raises(TimeoutError, match='not stopped'):
        turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                       carriage_yaw=.4, placement_prepared=True)
    assert simulated.events == [("abort_stop",)]


def test_batch_map_uses_supplied_transformed_goals_without_local_x_offset(simulated, monkeypatch):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    context = SixBoxMapContext(frame='batch_map', map_name='new_map', batch_id='batch1', anchor_id='paired-S')
    # Example converted goals: global-X row offsets become local-Y offsets.
    poses = ((3., 4., .1), (2., 5.35, .2), (3., 5.35, .1), (2., 6.7, .2), (3., 6.7, .1))
    goals = SixBoxReturnGoals(context, poses)
    monkeypatch.setitem(CONFIG, 'turnaround_return_points', {'odd': None, 'even': None})
    before = deepcopy(CONFIG)
    original_read = workflow._read_pose_with_context
    original_read('offline', 'discard global approach fixture pose')
    turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                   carriage_yaw=.4, placement_prepared=True, map_context=context, return_goals=goals)
    for i, pose in enumerate(poses):
        assert simulated.routes[2*i + 1][1][-1][1] == pose
    assert CONFIG == before


def test_scan_api_cancel_does_not_scan_move_or_publish(simulated, monkeypatch, tmp_path):
    from agv_base_driver.FirstAutoTestV8.core.six_box import SixBoxMapContext, SixBoxReturnGoals
    from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
    context = SixBoxMapContext()
    monkeypatch.setattr('builtins.input', lambda _prompt: 'q')
    monkeypatch.setattr(main, 'ensure_fork_at_handoff_before_scan', lambda *_a: pytest.fail('cancel moved forks'))
    monkeypatch.setattr(main, 'scan_carriage', lambda *_a: pytest.fail('cancel scanned'))
    recorder = RunRecorder(str(tmp_path))
    try:
        assert main.scan_and_execute_six('offline', map_context=context,
                                         return_goals=SixBoxReturnGoals.from_global_config(CONFIG, context),
                                         confirmation_mode='handshake_turnaround', recorder=recorder) is None
    finally:
        recorder.close()
    assert simulated.events == []


def test_each_next_request_waits_for_rotation_cleanup(simulated, monkeypatch):
    original = turnaround.rotate_in_place_to_yaw
    cleanups = []
    def rotate(*a, **kw):
        result = original(*a, **kw)
        cleanups.append(len(cleanups) + 1)  # models return from the 1202 finally cleanup
        return result
    monkeypatch.setattr(turnaround, 'rotate_in_place_to_yaw', rotate)
    publish = runtime.publish_pickup_status
    def request(value):
        request_index = sum(e[0] == 'send' for e in simulated.events)
        assert len(cleanups) == 2 * request_index
        return publish(value)
    monkeypatch.setattr(runtime, 'publish_pickup_status', request)
    turnaround.run('offline', simulated.tasks, start_pose=simulated.scan.scan_pose,
                   carriage_yaw=.4, placement_prepared=True)
    assert len(cleanups) == 11


def test_cli_batch_trigger_keeps_manual_confirmation_independent(simulated, monkeypatch, tmp_path):
    from agv_base_driver.FirstAutoTestV8 import scan_backend
    from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
    monkeypatch.setitem(CONFIG, 'point_4_confirmation_mode', 'manual_turnaround')
    monkeypatch.setattr(main, 'RunRecorder', lambda _path: RunRecorder(str(tmp_path)))
    monkeypatch.setattr(scan_backend, 'preflight', lambda _config: None)
    monkeypatch.setattr(main.websocket, 'create_connection', lambda *_a, **_k: 'offline')
    monkeypatch.setattr('builtins.input', lambda _prompt: '')
    monkeypatch.setattr(main, 'ensure_fork_at_handoff_before_scan', lambda _ws: None)
    scans = []
    monkeypatch.setattr(main, 'scan_carriage', lambda _ws: scans.append(1) or simulated.scan)
    monkeypatch.setattr(runtime, 'carriage_model_diagnostics', None)
    for name in ('start', 'finish_scan', 'close'):
        monkeypatch.setattr(main.roi_telemetry, name, lambda *_a, **_k: None)
    monkeypatch.setattr(runtime, 'publish_pickup_status', lambda *_a: pytest.fail('manual published ok'))
    try:
        assert main._run('offline') == simulated.actual20
    finally:
        runtime.websocket_connection = None
    assert scans == [1]
    assert sum(e[0] == 'manual' for e in simulated.events) == 6
    assert len(simulated.rotations) == 6


@pytest.mark.parametrize("key", ["turnaround_handoff_fork_height_m", "turnaround_return_lift_trigger_radius_m"])
@pytest.mark.parametrize("value", [None, True, 0, -1, float("nan"), float("inf"), "0.1"])
def test_fork_handoff_configuration_requires_finite_positive_values(global_config, key, value):
    with pytest.raises(ValueError, match=key):
        validate_config(dict(CONFIG, **{key: value}))


def test_forward_route_uses_measured_loaded_height_and_only_empty_returns_lift(simulated):
    from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes
    s = simulated
    turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose, carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    assert [e for e in s.events if e[0] == "lift"] == [("lift", .11)] * 5
    assert [e for e in s.events if e[0] == "lower"] == [("lower", .03)] * 6
    for task, pose in zip(s.tasks, s.starts):
        nodes = decode_route_writes(turnaround.build_forward_route(task, pose, fork_height=.137))
        assert [node.fork_height for node in nodes] == [.137] * 5
    assert sum(e == ("fork_done", .11) for e in s.events) == 11
    returned = s.events.index(("route", 1, "turnaround_return"))
    next_rotation = s.events.index(("rotate", 2))
    assert any(e == ("fork_done", .11) for e in s.events[returned:next_rotation])


@pytest.mark.parametrize("failure", ["missed16", "pose", "height", "lift_ack", "arrival_height", "interrupt"])
def test_return_lift_failure_stops_without_empty_rotation_or_next_request(simulated, monkeypatch, failure):
    s = simulated
    if failure == "missed16":
        # Samples stay at20: route may finish but cannot manufacture a late lift.
        count = [0]
        def sample(_ws):
            count[0] += 1
            return MovingForkSample(count[0], (999., 999., 0.), .03, True, True)
        monkeypatch.setattr(turnaround.fork_motion, "take_sample", sample)
    elif failure in ("pose", "height", "interrupt"):
        def sample(_ws):
            if failure == "interrupt":
                raise KeyboardInterrupt()
            raise RuntimeError(failure + " unavailable")
        monkeypatch.setattr(turnaround.fork_motion, "take_sample", sample)
    elif failure == "lift_ack":
        original = turnaround.set_fork_height
        def send(ws, height):
            if height == .11:
                raise TimeoutError("lift ack lost")
            return original(ws, height)
        monkeypatch.setattr(turnaround, "set_fork_height", send)
    else:
        original = turnaround.fork_motion.wait_height_parked
        def wait(ws, height, emit):
            if height == .11 and any(e[:3] == ("route", 1, "turnaround_return") for e in s.events):
                raise TimeoutError("handoff fork timeout")
            return original(ws, height, emit)
        monkeypatch.setattr(turnaround.fork_motion, "wait_height_parked", wait)
    with pytest.raises((RuntimeError, TimeoutError, KeyboardInterrupt)):
        turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose, carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    assert len(s.rotations) == 1
    assert [e for e in s.events if e[0] == "send"] == [("send", "ok")]
    assert s.events[-1] == ("abort_stop",)


@pytest.mark.parametrize("initial,commands", [(.03, [.11]), (.11, []), (.15, [.11])])
def test_formal_initialization_uses_eleven_centimeters_without_three_centimeter_step(global_config, monkeypatch, initial, commands):
    events = []
    monkeypatch.setattr(turnaround.fork_motion, "confirm_parked", lambda _ws: events.append("parked"))
    monkeypatch.setattr(turnaround.fork_motion, "read_height", lambda _ws: initial)
    monkeypatch.setattr(main, "set_fork_height", lambda _ws, h: events.append(h))
    monkeypatch.setattr(turnaround.fork_motion, "wait_height_parked", lambda _ws, h, _emit: events.append(("wait", h)))
    main.ensure_fork_at_handoff_before_scan("offline")
    assert events == ["parked", *commands, ("wait", .11)]


@pytest.mark.parametrize("mode", ["radar", "no_radar"])
def test_route_wait_forwards_monitor_and_started_state(monkeypatch, mode):
    calls = []
    monitor = object()
    def wait(*args, **kwargs):
        calls.append((args, kwargs))
    monkeypatch.setattr(workflow, "wait_until_stopped", wait)
    monkeypatch.setattr(workflow, "wait_until_stopped2", wait)
    workflow.wait_for_route_stop("ws", 42, mode, True, False,
                                on_poll=monitor, poll_interval=.1, route_started=True)
    assert calls == [(("ws", 42) if mode == "no_radar" else ("ws", 42, True, False),
                      dict(on_poll=monitor, poll_interval=.1, route_started=True))]


@pytest.mark.parametrize("mode", ["radar", "no_radar"])
def test_execute_route_monitored_start_is_confirmed_by_table_and_monitor_runs_before_finish(monkeypatch, mode):
    events = []
    monitor = lambda ws: events.append(("monitor", ws))
    monkeypatch.setattr(workflow, "set_route_diagnostic_context", lambda **_kw: None)
    monkeypatch.setattr(workflow, "start_route", lambda ws, route, **kw: events.append(("start", kw)))
    def wait(ws, timeout, wait_mode, left, right, **kw):
        assert kw == dict(on_poll=monitor, poll_interval=.1, route_started=True)
        assert wait_mode == mode
        kw["on_poll"](ws)
        events.append(("finish",))
    monkeypatch.setattr(workflow, "wait_for_route_stop", wait)
    monkeypatch.setattr(workflow, "_print_actual_pose", lambda *_a: (1., 2., 0.))
    monkeypatch.setattr(workflow, "_record_turnaround_route_snapshot", lambda *_a, **_kw: None)
    assert workflow._execute_route("same_ws", [], 42, mode, False, False,
                                   on_poll=monitor, poll_interval=.1,
                                   retry_deviation=False) == (1., 2., 0.)
    assert events == [("start", {"use_table_state": True}), ("monitor", "same_ws"), ("finish",)]


def test_initialization_failure_stops_and_prevents_scan(global_config, monkeypatch):
    events = []
    monkeypatch.setattr(turnaround.fork_motion, "confirm_parked", lambda _ws: None)
    monkeypatch.setattr(turnaround.fork_motion, "read_height", lambda _ws: .03)
    monkeypatch.setattr(main, "set_fork_height", lambda _ws, h: events.append(("command", h)))
    monkeypatch.setattr(turnaround.fork_motion, "wait_height_parked",
                        lambda *_a: (_ for _ in ()).throw(TimeoutError("fork timeout")))
    monkeypatch.setattr(turnaround.fork_motion, "stop_failed_motion", lambda _ws, _emit: events.append("stop"))
    with pytest.raises(TimeoutError):
        main.ensure_fork_at_handoff_before_scan("offline")
    assert events == [("command", .11), "stop"]


def test_production_sample_brackets_pose_and_height_with_actual_moving_state(monkeypatch):
    f = turnaround.fork_motion
    routes = iter([1, 0])
    statuses = iter([{"movement": 1}, {"movement": 1}])
    monkeypatch.setattr(f, "read_route_state", lambda _ws: next(routes))
    monkeypatch.setattr(f, "read_status", lambda _ws: next(statuses))
    monkeypatch.setattr(f, "read_pose", lambda _ws: (1., 2., .3))
    monkeypatch.setattr(f, "read_height", lambda _ws: .04)
    sample = f.take_sample("same_ws")
    assert not sample.route_active and sample.moving
    assert sample.pose == (1., 2., .3) and sample.height == .04


@pytest.mark.parametrize("status", [
    {"statuCode": 6, "pos": {"mapname": "11009_1"}, "innavmap": False, "movement": 1},
    {"statuCode": 2, "pos": {"mapname": "flat"}, "innavmap": True, "movement": 0},
])
def test_production_fork_feedback_accepts_existing_2d_and_3d_states(status):
    assert turnaround.fork_motion.check_status(status) is status


@pytest.mark.parametrize("height", [float("nan"), -1., True])
def test_production_height_rejects_invalid_feedback(monkeypatch, height):
    from agv_base_driver.FirstAutoTestV8 import table_api
    monkeypatch.setattr(table_api, "read_fork_height", lambda *_a, **_kw: height)
    with pytest.raises(ValueError):
        turnaround.fork_motion.read_height("ws")


def test_production_handoff_wait_checks_parked_without_resending(monkeypatch):
    f = turnaround.fork_motion
    heights = iter([.03, .07, .112])
    monkeypatch.setattr(f, "read_status", lambda _ws: {"movement": 0})
    monkeypatch.setattr(f, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(f, "read_height", lambda _ws: next(heights))
    monkeypatch.setattr(f.time, "sleep", lambda _s: None)
    from agv_base_driver.FirstAutoTestV8 import table_api
    monkeypatch.setattr(table_api, "set_fork_height", lambda *_a: pytest.fail("wait resent fork command"))
    assert f.wait_height_parked("ws", .11, lambda *_a, **_kw: None) == .112


@pytest.mark.parametrize("cmd", ["clearTask_result", "clearTaskResult"])
def test_production_abort_uses_same_connection_and_confirms_idle(monkeypatch, cmd):
    from agv_base_driver.FirstAutoTestV8 import table_api
    from agv_base_driver.FirstAutoTestV8.transport.table_client import TableClient
    events = []
    monkeypatch.setattr(table_api, "send_emergency_stop", lambda ws, **_kw: events.append(("stop", ws)))
    def request(self, payload, **kwargs):
        assert self.websocket == "same_ws" and self.retries == 0
        assert payload == {"cmd": "clearTask"}
        response = {"cmd": cmd, "code": 0}
        assert kwargs["predicate"](response)
        events.append(("clear", self.websocket))
        return response
    monkeypatch.setattr(TableClient, "request", request)
    monkeypatch.setattr(table_api, "get_agv_status", lambda *_a, **_kw: {"movement": 0})
    monkeypatch.setattr(table_api, "read_table_u8", lambda *_a, **_kw: 0)
    turnaround.fork_motion.stop_failed_motion("same_ws", lambda event, **kw: events.append((event, kw)))
    assert events == [("stop", "same_ws"), ("clear", "same_ws"),
                      ("six_box_stop_confirmed", {"clear_task_error": None})]


@pytest.mark.parametrize("mode", ["handshake_turnaround", "manual_turnaround"])
@pytest.mark.parametrize("odd_yaw,even_yaw", [(1.2, -.8), (-2.4, .6)])
def test_only_initial_scan_to29_overrides_yaw_and_keeps_later_configuration(
        simulated, monkeypatch, mode, odd_yaw, even_yaw):
    s = simulated
    points = dict(CONFIG["turnaround_return_points"],
                  odd=(8., 3., odd_yaw), even=(9., 4., even_yaw))
    monkeypatch.setitem(CONFIG, "turnaround_return_points", points)
    before = deepcopy(CONFIG)
    turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                   carriage_yaw=s.scan.carriage_angle, placement_prepared=True,
                   confirmation_mode=mode)
    assert s.routes[0][1][0][1] == s.scan.scan_pose  # preserve actual start yaw
    assert s.routes[0][1][-1][0] == 29
    assert s.routes[0][1][-1][1] == (8., 3., 0.)
    assert s.events.index(("route", 1, "turnaround_approach")) < next(
        i for i, e in enumerate(s.events) if e[0] in ("send", "manual"))
    for index in range(1, 6):
        kw, nodes = s.routes[index * 2]
        assert kw["phase"] == "turnaround_return"
        assert nodes[-1][1] == pytest.approx(turnaround_return_pose(index + 1, CONFIG))
        assert nodes[-1][1][2] == (even_yaw if (index + 1) % 2 == 0 else odd_yaw)
    assert CONFIG == before


def test_preflight_shows_initial29_yaw_zero_and_later_configured_yaw(global_config, capsys):
    main.print_workflow_preflight(SimpleNamespace(csv_path="offline.csv", json_path="offline.json"))
    output = capsys.readouterr().out
    assert "第1箱交接点ID=29 全局(x,y,yaw)=(8.0, 3.0, 0.0)" in output
    assert "第2箱交接点ID=30 全局(x,y,yaw)=(9.0, 4.0, -0.3)" in output
    assert "第3箱交接点ID=29 全局(x,y,yaw)=(6.65, 3.0, 0.2)" in output
    assert "首次扫描后2->29：目标yaw固定0rad；后续29/30使用配置yaw。" in output
    assert "初始化/空载交接叉高：11厘米" in output


def test_formal_handshake_accepts_jazzy_dict_only_on_separate_topics(global_config, monkeypatch):
    import time
    monkeypatch.setattr(runtime, "navigation_status_experimental", False)
    monkeypatch.setattr(runtime, "ros_node", object())
    monkeypatch.setattr(runtime, "laser_publisher", SimpleNamespace(topic_name=CONFIG["pickup_status_topic"]))
    monkeypatch.setattr(runtime, "navigation_status_subscription", SimpleNamespace(topic_name=CONFIG["navigation_status_topic"]))
    monkeypatch.setattr(runtime, "navigation_status_message_origin", lambda info: "unknown")
    info = {"received_timestamp": time.time_ns()}
    main.handle_navigation_status_message(SimpleNamespace(data="ok"), info)
    assert not runtime.navigation_handshake_received()
    runtime.begin_navigation_handshake()
    info["received_timestamp"] = runtime.handshake_started_ns - 1
    main.handle_navigation_status_message(SimpleNamespace(data="ok"), info)
    assert not runtime.navigation_handshake_received()
    info["received_timestamp"] = time.time_ns()
    main.handle_navigation_status_message(SimpleNamespace(data="OK"), info)
    assert not runtime.navigation_handshake_received()
    runtime.laser_publisher.topic_name = CONFIG["navigation_status_topic"]
    main.handle_navigation_status_message(SimpleNamespace(data="ok"), info)
    assert not runtime.navigation_handshake_received()
    runtime.laser_publisher.topic_name = CONFIG["pickup_status_topic"]
    main.handle_navigation_status_message(SimpleNamespace(data="ok"), info)
    assert runtime.navigation_handshake_received()
    runtime.finish_navigation_handshake()


@pytest.mark.parametrize("include_point16", [True, False])
def test_forward_and_return_routes_are_all_straight(simulated, include_point16):
    from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes
    task = simulated.tasks[0]
    start = (1.0, 2.0, 0.0)
    forward = turnaround.build_forward_route(task, start, include_point16=include_point16)
    backward = turnaround.build_return_route(task, task.point_20, return_pose=start,
                                             endpoint_id=29, include_point16=include_point16)
    for route in (forward, backward):
        assert all(node.route_type == 0 for node in decode_route_writes(route))


@pytest.mark.parametrize("cycle", range(2, 7))
@pytest.mark.parametrize("failure", ["timeout", "not_done", "interrupt"])
def test_pre_pickup_rotation_failure_never_sends_current_ok(simulated, monkeypatch, cycle, failure):
    s = simulated
    original = turnaround.rotate_in_place_to_yaw
    seen = 0
    def rotate(*args, **kwargs):
        nonlocal seen
        if "angle" in kwargs:
            seen += 1
            if seen == cycle - 1:
                if failure == "timeout":
                    raise TimeoutError("empty rotation timeout")
                if failure == "interrupt":
                    raise KeyboardInterrupt()
                return {"state": "FAILED"}
        return original(*args, **kwargs)
    monkeypatch.setattr(turnaround, "rotate_in_place_to_yaw", rotate)
    with pytest.raises((TimeoutError, RuntimeError, KeyboardInterrupt)):
        turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose,
                       carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    assert sum(e[0] == "send" for e in s.events) == cycle - 1
    assert s.events[-1] == ("abort_stop",)
    assert not runtime.handshake_waiting


def test_pre_pickup_post_rotation_stop_failure_does_not_send_ok(simulated, monkeypatch):
    original_rotate = turnaround.rotate_in_place_to_yaw
    original_confirm = turnaround.fork_motion.confirm_parked
    completed = False
    def rotate(*args, **kwargs):
        nonlocal completed
        result = original_rotate(*args, **kwargs)
        if "angle" in kwargs:
            completed = True
        return result
    def confirm(ws):
        if completed:
            raise RuntimeError("post rotation stop failed")
        return original_confirm(ws)
    monkeypatch.setattr(turnaround, "rotate_in_place_to_yaw", rotate)
    monkeypatch.setattr(turnaround.fork_motion, "confirm_parked", confirm)
    with pytest.raises(RuntimeError, match="post rotation stop"):
        turnaround.run("offline", simulated.tasks, start_pose=simulated.scan.scan_pose,
                       carriage_yaw=simulated.scan.carriage_angle, placement_prepared=True)
    assert [e for e in simulated.events if e[0] == "send"] == [("send", "ok")]
    assert simulated.events[-1] == ("abort_stop",)


def test_global_handoff_console_omits_fork_height_values(simulated, capsys):
    s = simulated
    turnaround.run("offline", s.tasks, start_pose=s.scan.scan_pose, carriage_yaw=s.scan.carriage_angle, placement_prepared=True)
    lines = [line for line in capsys.readouterr().out.splitlines() if line.startswith("[六箱升叉]")]
    assert lines
    assert all('"height"' not in line and '"target_height"' not in line and '"fork_rise_m"' not in line for line in lines)


def test_voice_follows_ack_once_before_loaded_turn(simulated, monkeypatch):
    from contextlib import nullcontext
    from agv_base_driver.FirstAutoTestV8.control import rotation
    monkeypatch.setattr(turnaround, "entry_warning", lambda ws: nullcontext())
    monkeypatch.setattr(rotation, "_announce_rotation", lambda *args: simulated.events.append(("voice",)))
    turnaround.run("offline", simulated.tasks, start_pose=simulated.scan.scan_pose,
                   carriage_yaw=simulated.scan.carriage_angle,
                   confirmation_mode="handshake_turnaround", placement_prepared=True)
    events = simulated.events
    for i, event in enumerate(events):
        if event == ("ack",):
            assert events[i + 1] == ("voice",)
    assert sum(event == ("voice",) for event in events) == 6
    loaded = [kw for kw in simulated.rotations if "target_yaw" in kw]
    assert len(loaded) == 6 and all(kw.get("announce_voice") is False for kw in loaded)
    assert all("announce_voice" not in kw for kw in simulated.rotations if "target_yaw" not in kw)
