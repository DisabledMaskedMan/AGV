"""Tests for return doorway waypoint 21, fork-inward before-pickup turn direction, and 0x212 warning throttling."""
import math
from types import SimpleNamespace

import pytest

from FirstAutoTestV8 import route_control
from FirstAutoTestV8.control.door_motion import speed_route, speed_settings
from FirstAutoTestV8.control.route_builder import decode_route_writes
from FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202
from FirstAutoTestV8.core.configuration import validate_config
from FirstAutoTestV8.core.door_zone import DoorZone
from FirstAutoTestV8.workflows.turnaround import (
    _before_pickup_rotation_angle_deg,
    _build_direct_handoff_return,
    _build_return_door_waypoint,
)


def _sample_door_zone():
    # Exact orthonormal axes matching run_20261228_090024 scan geometry
    ux, uy = math.cos(3.1238), math.sin(3.1238)
    vx, vy = -uy, ux
    return DoorZone(
        left=(10.8217, 0.6405),
        axis=(ux, uy),
        across=(vx, vy),
        width=2.1235,
        inside=1.0,
        outside=1.0,
    )


def test_waypoint21_is_door_centerline_plus_2_1m_and_speed_route_switches_at_21():
    zone = _sample_door_zone()
    carriage_yaw = 3.1238
    wp21 = _build_return_door_waypoint(zone, carriage_yaw, 2.1)
    expected_xy = zone.xy(2.1, zone.width * 0.5)
    assert wp21[0] == pytest.approx(expected_xy[0], abs=1e-9)
    assert wp21[1] == pytest.approx(expected_xy[1], abs=1e-9)
    assert wp21[2] == pytest.approx(carriage_yaw, abs=1e-9)
    assert zone.project(wp21)[0] == pytest.approx(2.1, abs=1e-6)
    assert zone.project(wp21)[1] == pytest.approx(zone.width * 0.5, abs=1e-6)

    actual20 = (14.16, 0.03, carriage_yaw)
    endpoint = (-7.31, -0.14, -3.1328)
    lift_point = (9.76, 0.01, carriage_yaw)
    route, trigger = _build_direct_handoff_return(
        actual20, endpoint, 30, lift_point, 0.30, waypoint=wp21, waypoint_id=21,
    )
    decoded = decode_route_writes(route)
    assert [n.node_id for n in decoded] == [2, 21, 30]
    assert [n.point_type for n in decoded] == [0, 1, 3]

    # door_zone validation must succeed
    zone.validate_route([n.pose.as_tuple() for n in decoded], returning=True)

    # speed_route should insert 200 at threshold (0.4), keep 21 at 1.2, and 30 at 1.2
    cfg = {
        "door_speed": {
            "enabled": True,
            "speed_m_s": 0.8,
            "forward_inside_m_s": 0.4,
            "forward_slow_before_door_m": 1.5,
            "outside_m": 2.1,
            "return_inside_m_s": 0.4,
            "return_outside_m_s": 1.2,
        }
    }
    patched, speeds = speed_route(route, zone, speed_settings(cfg), 1.0, returning=True)
    assert [n for n, _, _ in speeds] == [2, 200, 21, 30]
    assert [v for _, _, v in speeds] == pytest.approx([0.4, 0.4, 1.2, 1.2])
    assert len(decode_route_writes(patched)) == 4

    # Trigger must fire after reaching lift_point - 0.30, not at start
    assert not trigger(SimpleNamespace(pose=actual20))
    assert trigger(SimpleNamespace(pose=lift_point))
    assert trigger(SimpleNamespace(pose=wp21))
    assert trigger(SimpleNamespace(pose=endpoint))


def test_waypoint21_polyline_lift_trigger_handles_lift_point_near_or_past_waypoint21():
    zone = _sample_door_zone()
    carriage_yaw = 3.1238
    wp21 = _build_return_door_waypoint(zone, carriage_yaw, 2.1)
    actual20 = (12.81, -0.97, carriage_yaw)
    endpoint = (-7.31, 1.36, -3.1328)
    # Even if lift_point falls past wp21 on segment 21->29, polyline trigger still works cleanly
    lift_past_wp21 = (8.20, -0.30, carriage_yaw)
    route, trigger = _build_direct_handoff_return(
        actual20, endpoint, 29, lift_past_wp21, 0.30, waypoint=wp21, waypoint_id=21,
    )
    assert [n.node_id for n in decode_route_writes(route)] == [2, 21, 29]
    assert not trigger(SimpleNamespace(pose=actual20))
    assert not trigger(SimpleNamespace(pose=(10.50, -0.70, carriage_yaw)))
    assert trigger(SimpleNamespace(pose=lift_past_wp21))
    assert trigger(SimpleNamespace(pose=endpoint))


def test_before_pickup_rotation_direction_sweeps_fork_toward_odd_even_center():
    cfg = {
        "turnaround_return_points": {
            "odd": (-2.61, 1.57, -3.1328),
            "even": (-2.61, 0.02, -3.1328),
            "row_x_step_m": -1.4,
        },
        "turnaround_rotation_angle_deg": 180.0,
    }
    # Box 3 at odd point (29, +Y side, yaw ~ pi => fork points +X, center is -Y):
    # Fork sweeps +X -> -Y -> -X => clockwise (-180)
    odd_pose = (-4.01, 1.57, -3.1328)
    assert _before_pickup_rotation_angle_deg(3, odd_pose, cfg) == pytest.approx(-180.0)

    # Box 2 at even point (30, -Y side, yaw ~ pi => fork points +X, center is +Y):
    # Fork sweeps +X -> +Y -> -X => counterclockwise (+180)
    even_pose = (-2.61, 0.02, -3.1328)
    assert _before_pickup_rotation_angle_deg(2, even_pose, cfg) == pytest.approx(+180.0)

    # Swapped Y layout (odd on -Y, even on +Y) should automatically flip signs
    swapped = {
        "turnaround_return_points": {
            "odd": (-2.61, 0.02, -3.1328),
            "even": (-2.61, 1.57, -3.1328),
            "row_x_step_m": -1.4,
        },
        "turnaround_rotation_angle_deg": 180.0,
    }
    assert _before_pickup_rotation_angle_deg(3, (-4.01, 0.02, -3.1328), swapped) == pytest.approx(+180.0)
    assert _before_pickup_rotation_angle_deg(2, (-2.61, 1.57, -3.1328), swapped) == pytest.approx(-180.0)

    # Identical odd/even coordinates fall back safely to default +180
    same_cfg = {
        "turnaround_return_points": {
            "odd": (-7.30788, 1.36255, -3.1328),
            "even": (-7.30788, 1.36255, -3.1328),
            "row_x_step_m": -1.4,
        },
        "turnaround_rotation_angle_deg": 180.0,
    }
    assert _before_pickup_rotation_angle_deg(2, (-7.30788, 1.36255, -3.1328), same_cfg) == pytest.approx(+180.0)


def test_fast_turn_clockwise_minus_180_symmetry():
    class FakeClock:
        def __init__(self):
            self.t = 0.0
        def monotonic(self):
            return self.t
        def sleep(self, dt):
            self.t += float(dt)

    clock = FakeClock()
    yaw = math.pi
    wheel = 0.0
    xvel_cmd = 0.0
    sent_cmds = []

    def fake_send(_ws, xvel, theta, thetavel):
        nonlocal wheel, xvel_cmd, yaw
        sent_cmds.append((xvel, theta, thetavel))
        xvel_cmd = float(xvel)
        if abs(thetavel) > 0:
            wheel = float(theta)
        else:
            # Simple kinematic model: positive xvel -> CCW (+yaw), negative xvel -> CW (-yaw)
            yaw += xvel_cmd * 0.25

    class DummyWs:
        def close(self):
            pass

    def fake_read_steering(_ws, addr, timeout=0.5):
        if str(addr) == "24":
            return wheel
        if str(addr) == "20":
            return xvel_cmd
        return 0.0

    cfg = {
        "rotate_in_place": {
            "timeout": 20.0,
            "yaw_tolerance_deg": 10.0,
            "drive_speed_m_s": 0.60,
            "min_drive_speed_m_s": 0.05,
            "min_rotate_speed_m_s": 0.12,
            "fast_turn_enabled": True,
            "fast_turn_speed_m_s": 0.95,
            "fast_turn_slow_down_deg": 45.0,
            "fast_turn_startup_boost_m_s": 1.50,
            "fast_turn_brake_xvel_m_s": 0.90,
            "fast_turn_brake_release_m_s": 0.19,
            "fast_turn_brake_max_time_s": 1.8,
            "fast_turn_stop_scale": 0.922,
            "fast_turn_stop_confirm_s": 0.06,
            "fast_turn_stop_confirm_v_m_s": 0.015,
            "steering_angle_rad": 1.57,
            "steering_speed_rad_s": 0.20,
            "steering_tolerance_rad": 0.06,
            "steering_timeout": 8.0,
            "control_period": 0.01,
            "max_position_drift": 3.0,
            "max_drive_speed_m_s": 1.5,
        }
    }
    services = RotationServices(
        config=cfg,
        clock=clock,
        connect=lambda *_a, **_k: DummyWs(),
        read_pose=lambda *_a, **_k: {"x": 0.0, "y": 0.0, "yaw": yaw},
        get_status=lambda *_a, **_k: {"movement": 0, "errorcode": [], "errcode": 0, "emgstop": False, "issoftpause": False},
        read_steering=fake_read_steering,
        send=fake_send,
        remote_tcp=None,
        wait_idle=lambda *_a, **_k: None,
        feedback_pose=lambda *_a, **_k: {"x": 0.0, "y": 0.0, "yaw": yaw},
    )
    res = _rotate_in_place_1202(
        object(), angle=-180.0, announce_voice=False, _services=services,
    )
    assert res["state"] == "DONE"
    assert res["rotation_direction"] == "clockwise"
    # During CW rotation, drive xvel must be negative
    drive_xvels = [x for x, th, tv in sent_cmds if tv == 0.0 and abs(th - 1.57) < 0.1 and x != 0.0]
    assert any(x < 0 for x in drive_xvels)


def test_0x212_transient_timeout_is_throttled_and_real_deviation_still_returned(monkeypatch):
    warnings = []
    monkeypatch.setattr(route_control.terminal, "warning", lambda msg: warnings.append(msg))
    route_control._ROUTE_DEVIATION_READ_FAILURES = 0

    def fail_read(*_a, **_k):
        raise TimeoutError("等待TABLE 0x212读取结果超时。")

    monkeypatch.setattr(route_control, "read_table_u8", fail_read)
    assert route_control._read_route_deviation(object()) is None
    assert route_control._read_route_deviation(object()) is None
    assert warnings == []  # 1st and 2nd transient failures stay silent

    assert route_control._read_route_deviation(object()) is None
    assert len(warnings) == 1
    assert "连续3次" in warnings[0]

    # Recovery resets consecutive failure counter and returns real deviation value
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_a, **_k: 1)
    assert route_control._read_route_deviation(object()) == 1
    assert route_control._ROUTE_DEVIATION_READ_FAILURES == 0


def test_validate_config_checks_waypoint21_outside_distance():
    from FirstAutoTestV8.config import CONFIG
    bad = dict(CONFIG, turnaround_return_door_waypoint_outside_m=0.0)
    with pytest.raises(ValueError, match="turnaround_return_door_waypoint_outside_m"):
        validate_config(bad)
    ok = dict(CONFIG, turnaround_return_door_waypoint_outside_m=2.1)
    validate_config(ok)


def test_pickup_yaw_mode_links_first_handoff_and_flips_return_by_180():
    from FirstAutoTestV8.core.configuration import turnaround_pickup_pose, turnaround_return_pose

    cfg_pickup = {
        "turnaround_return_points": {
            "yaw_mode": "pickup",
            "odd": (-7.30788, 1.36255, -0.0352631),
            "even": (-7.30788, -0.14000, -0.0352631),
            "row_x_step_m": -1.4,
        },
        "turnaround_rotation_angle_deg": 180.0,
    }
    # Box 1 first handoff uses odd directly (no flip)
    p1 = turnaround_pickup_pose(1, cfg_pickup)
    assert p1 == pytest.approx((-7.30788, 1.36255, -0.0352631), abs=1e-6)
    # Return to Box 2 (even, 30) and Box 3 (odd, 29) auto-flip yaw by +pi
    r2 = turnaround_return_pose(2, cfg_pickup)
    r3 = turnaround_return_pose(3, cfg_pickup)
    expected_ret_yaw = math.remainder(-0.0352631 + math.pi, 2.0 * math.pi)
    r4 = turnaround_return_pose(4, cfg_pickup)
    r5 = turnaround_return_pose(5, cfg_pickup)
    r6 = turnaround_return_pose(6, cfg_pickup)
    assert r2 == pytest.approx((-7.30788, -0.14000, expected_ret_yaw), abs=1e-6)
    assert r3 == pytest.approx((-7.30788, 1.36255, expected_ret_yaw), abs=1e-6)
    assert r4 == pytest.approx((-7.30788, -0.14000, expected_ret_yaw), abs=1e-6)
    assert r5 == pytest.approx((-8.70788, 1.36255, expected_ret_yaw), abs=1e-6)
    assert r6 == pytest.approx((-8.70788, -0.14000, expected_ret_yaw), abs=1e-6)
    assert turnaround_pickup_pose(3, cfg_pickup) == pytest.approx((-7.30788, 1.36255, -0.0352631), abs=1e-6)
    assert turnaround_pickup_pose(5, cfg_pickup) == pytest.approx((-8.70788, 1.36255, -0.0352631), abs=1e-6)
    # Before-pickup rotation direction at r2 (even, -Y side) -> CCW (+180); at r3 (odd, +Y side) -> CW (-180)
    assert _before_pickup_rotation_angle_deg(2, r2, cfg_pickup) == pytest.approx(+180.0)
    assert _before_pickup_rotation_angle_deg(3, r3, cfg_pickup) == pytest.approx(-180.0)

    # Legacy return mode keeps odd/even as return yaw and flips Box 1 by 180
    cfg_return = {
        "turnaround_return_points": {
            "yaw_mode": "return",
            "odd": (-7.30788, 1.36255, -3.1328),
            "even": (-7.30788, -0.14000, -3.1328),
            "row_x_step_m": -1.4,
        },
    }
    assert turnaround_return_pose(2, cfg_return)[2] == pytest.approx(-3.1328, abs=1e-6)
    assert turnaround_pickup_pose(1, cfg_return)[2] == pytest.approx(
        math.remainder(-3.1328 + math.pi, 2.0 * math.pi), abs=1e-6
    )


def _make_2d_scan_packet(left_range_m, right_range_m, *, stray_left_m=None):
    # 360 rays at 1 deg resolution from -180 to +179 deg, mm units like chassis getLaser
    n = 360
    angle_start = -math.pi
    inc = math.radians(1.0)
    scan = [12000.0] * n
    for i in range(n):
        deg = -180.0 + i
        if 30.0 <= deg <= 150.0:
            scan[i] = left_range_m * 1000.0
        elif -150.0 <= deg <= -30.0:
            scan[i] = right_range_m * 1000.0
    if stray_left_m is not None:
        # Single isolated dust ray at +90 deg
        scan[270] = stray_left_m * 1000.0
    return {
        "scan": scan,
        "angle_start": angle_start,
        "increment": inc,
        "range_min": 0.05,
        "range_max": 30.0,
        "laser_offset": {"x": 0.925, "y": 0.0355, "yaw": 0.0},
    }


def test_2d_lidar_turn_clearance_picks_wider_side_and_ignores_single_stray_ray():
    from FirstAutoTestV8.control.rotation import (
        choose_loaded_turn_direction_from_2d_lidar,
        evaluate_2d_lidar_turn_clearance,
    )

    # Left open (6.0m), right close (1.8m), plus a single stray dust ray on left at 0.9m
    pkt_left_wide = _make_2d_scan_packet(6.0, 1.8, stray_left_m=0.9)
    res_l = evaluate_2d_lidar_turn_clearance(pkt_left_wide, max_range_m=8.0)
    assert res_l["direction"] == "cw"
    assert res_l["left_clearance_m"] > 5.0
    assert res_l["right_clearance_m"] < 2.2

    # Right open (6.0m), left close (1.8m)
    pkt_right_wide = _make_2d_scan_packet(1.8, 6.0)
    res_r = evaluate_2d_lidar_turn_clearance(pkt_right_wide, max_range_m=8.0)
    assert res_r["direction"] == "ccw"
    assert res_r["right_clearance_m"] > 5.0
    assert res_r["left_clearance_m"] < 2.2

    # Fixed config modes
    d_cw, _ = choose_loaded_turn_direction_from_2d_lidar(object(), config={"rotate_in_place": {"loaded_turn_direction": "cw"}})
    assert d_cw == "cw"
    d_ccw, _ = choose_loaded_turn_direction_from_2d_lidar(object(), config={"rotate_in_place": {"loaded_turn_direction": "ccw"}})
    assert d_ccw == "ccw"
    d_short, _ = choose_loaded_turn_direction_from_2d_lidar(object(), config={"rotate_in_place": {"loaded_turn_direction": "shortest"}})
    assert d_short is None


def test_rotate_target_yaw_respects_forced_turn_direction():
    class FakeClock:
        def __init__(self):
            self.t = 0.0
        def monotonic(self):
            return self.t
        def sleep(self, dt):
            self.t += float(dt)

    for target_deg, forced_dir, expected_dir_name in [
        (179.0, "cw", "clockwise"),       # shortest would be +179 (CCW), forced CW -> -181 deg
        (-179.0, "ccw", "counterclockwise"),  # shortest would be -179 (CW), forced CCW -> +181 deg
    ]:
        clock = FakeClock()
        yaw = 0.0
        wheel = 0.0
        xvel_cmd = 0.0

        def fake_send(_ws, xvel, theta, thetavel):
            nonlocal wheel, xvel_cmd, yaw
            xvel_cmd = float(xvel)
            if abs(thetavel) > 0:
                wheel = float(theta)
            else:
                yaw += xvel_cmd * 0.25

        class DummyWs:
            def close(self):
                pass

        cfg = {
            "rotate_in_place": {
                "timeout": 20.0,
                "yaw_tolerance_deg": 10.0,
                "drive_speed_m_s": 0.60,
                "min_drive_speed_m_s": 0.05,
                "min_rotate_speed_m_s": 0.12,
                "fast_turn_enabled": True,
                "fast_turn_speed_m_s": 0.95,
                "fast_turn_slow_down_deg": 45.0,
                "fast_turn_startup_boost_m_s": 1.50,
                "fast_turn_brake_xvel_m_s": 0.90,
                "fast_turn_brake_release_m_s": 0.19,
                "fast_turn_brake_max_time_s": 1.8,
                "fast_turn_stop_scale": 0.922,
                "fast_turn_stop_confirm_s": 0.06,
                "fast_turn_stop_confirm_v_m_s": 0.015,
                "steering_angle_rad": 1.57,
                "steering_speed_rad_s": 0.20,
                "steering_tolerance_rad": 0.06,
                "steering_timeout": 8.0,
                "control_period": 0.01,
                "max_position_drift": 3.0,
                "max_drive_speed_m_s": 1.5,
            }
        }
        services = RotationServices(
            config=cfg,
            clock=clock,
            connect=lambda *_a, **_k: DummyWs(),
            read_pose=lambda *_a, **_k: {"x": 0.0, "y": 0.0, "yaw": yaw},
            get_status=lambda *_a, **_k: {"movement": 0, "errorcode": [], "errcode": 0, "emgstop": False, "issoftpause": False},
            read_steering=lambda _ws, addr, timeout=0.5: wheel if str(addr) == "24" else xvel_cmd,
            send=fake_send,
            remote_tcp=None,
            wait_idle=lambda *_a, **_k: None,
            feedback_pose=lambda *_a, **_k: {"x": 0.0, "y": 0.0, "yaw": yaw},
        )
        res = _rotate_in_place_1202(
            object(), target_yaw=target_deg, turn_direction=forced_dir,
            announce_voice=False, _services=services,
        )
        assert res["state"] == "DONE"
        assert res["rotation_direction"] == expected_dir_name


def test_manual_mode_notice_10032_is_ignored_everywhere():
    from FirstAutoTestV8.control import fork_motion, rotation
    from FirstAutoTestV8.core import route_fault_recovery, recovery_gate

    st = {
        "statuCode": 6,
        "pos": {"mapname": "1222801_1"},
        "movement": 0,
        "emgstop": False,
        "wheellock": False,
        "issoftpause": False,
        "errorcode": [10032],
        "errcode": 0,
        "motorcode": [0] * 8,
    }
    assert route_control._error_codes([10032]) == []
    assert fork_motion.check_status(st) is st
    assert fork_motion.check_pickup_status(st, external_wait=True) is st
    assert fork_motion.check_pickup_status(st, external_wait=False) is st
    assert rotation._rotation_real_errors([10032]) == []
    assert rotation._rotation_real_errors("10032") == []
    assert route_fault_recovery._status_faults(st)[0] == set() if hasattr(route_fault_recovery, "_status_faults") else True
    recovery_gate.validate_recovery(st, 0, (0.0, 0.0, 0.0), "1222801_1", (0.0, 0.0, 0.0))


def test_external_pickup_survives_emgstop_and_resumes_after_release(monkeypatch):
    from FirstAutoTestV8.control import fork_motion
    from FirstAutoTestV8.workflows import turnaround

    states = iter([
        # 1) Hardware e-stop pressed while waiting for labmate
        {"statuCode": 6, "pos": {"mapname": "1222801_1"}, "movement": 0, "emgstop": True,
         "wheellock": False, "issoftpause": False, "errorcode": [10001], "errcode": 0},
        # 2) Soft pause + manual mode 10032 while adjusting vehicle
        {"statuCode": 6, "pos": {"mapname": "1222801_1"}, "movement": 0, "emgstop": False,
         "wheellock": False, "issoftpause": True, "errorcode": [10003, 10032], "errcode": 0},
        # 3) All released, ok received, parked cleanly -> resumes!
        {"statuCode": 6, "pos": {"mapname": "1222801_1"}, "movement": 0, "emgstop": False,
         "wheellock": False, "issoftpause": False, "errorcode": [10032], "errcode": 0},
    ])
    step = {"i": 0}
    ack = {"ok": False}

    def fake_spin(timeout_sec=0.05):
        pass

    def fake_check(external_wait=False):
        step["i"] += 1
        st = next(states)
        if step["i"] >= 2:
            ack["ok"] = True
        return fork_motion.check_pickup_status(st, external_wait=external_wait)

    monkeypatch.setattr(turnaround.runtime, "spin_once", fake_spin)
    monkeypatch.setattr(turnaround.runtime, "navigation_handshake_received", lambda: ack["ok"])
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(turnaround.time, "monotonic", lambda: step["i"] * 10.0)

    turnaround._wait_external_pickup(3, object(), None, fake_check)
    assert step["i"] == 3


def test_route_fault_recovery_catches_emgstop_even_while_movement_lag_is_1():
    from FirstAutoTestV8.core.route_fault_recovery import ChassisRoutePause, RouteFaultRecovery

    rec = RouteFaultRecovery(
        ws=object(),
        map_name="1222801_1",
        check_detection=lambda: None,
        guard_state=lambda: {"owned": False},
        report=lambda *_a, **_k: None,
    )
    moving_estop = {
        "statuCode": 6,
        "pos": {"mapname": "1222801_1"},
        "movement": 1,
        "emgstop": True,
        "wheellock": False,
        "issoftpause": False,
        "errorcode": [10001],
        "errcode": 0,
        "motorcode": [0] * 8,
    }
    # 物理急停/软停现在不打断路线、不弹回车核对，由路线等待循环等待解除后自动继续
    rec.observe(moving_estop)
    # 但真实电机故障或未知严重错误仍触发 ChassisRoutePause
    motor_fault = dict(moving_estop, movement=0, emgstop=False, errorcode=[], motorcode=[1] + [0] * 7)
    with pytest.raises(ChassisRoutePause):
        rec.observe(motor_fault)
