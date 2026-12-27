"""Offline checks for the supervised in-place turn feedback path."""
import json
import math

import pytest

from agv_base_driver.FirstAutoTestV8 import route_control as rc


def test_rotation_and_general_cmd_vel_flags():
    from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices

    class Socket:
        def send(self, data):
            self.packet = json.loads(data)

    ws = Socket()
    for send in (RotationServices().send, rc._rotation_services().send, rc.remoteControl):
        for x, wheel, rate in ((-0.2336948842, 0, 0.6), (0, 1.57, 0.2),
                               (0.6, 1.57, 0), (0, 1.57, 0), (0, 0, 0)):
            send(ws, x, wheel, rate)
            assert ws.packet["packet"] == {"cmd": "region", "region": "cmd_vel", "index": 1}
            assert ws.packet["msg"]["isRemote"] is True
            assert ws.packet["msg"] == dict(xvel=x, wheelTheta=wheel, thetavel=rate, isRemote=True)


@pytest.mark.parametrize("status", [
    {}, {"emgstop": True}, {"wheellock": True}, {"issoftpause": True},
    {"errorcode": [10020]}, {"errcode": 10032},
])
def test_table_yaw_keeps_status_safety(monkeypatch, status):
    monkeypatch.setattr(rc, "read_car_pose_from_ws", lambda *a, **k: dict(x=1, y=2, yaw=0.1))
    monkeypatch.setattr(rc, "get_agv_status", lambda *a, **k: status)
    with pytest.raises(RuntimeError):
        rc._rotation_feedback_pose(object(), "table")


def test_status_feedback_uses_status_map_yaw_and_table_xy(monkeypatch):
    monkeypatch.setattr(rc, "read_car_pose_from_ws", lambda *a, **k: {"x": 1, "y": 2, "yaw": 0.1})
    monkeypatch.setattr(rc, "get_agv_status", lambda *a, **k: {"pos": {"theta": 0.7}})
    assert rc._rotation_feedback_pose(object(), "status") == {"x": 1, "y": 2, "yaw": 0.7}
    assert rc._rotation_feedback_pose(object(), "table")["yaw"] == 0.1


@pytest.mark.parametrize("status", [
    {"pos": {"theta": float("nan")}},
    {"pos": {}},
    {"pos": {"theta": 0}, "emgstop": True},
    {"pos": {"theta": 0}, "errorcode": [10020]},
])
def test_bad_rotation_feedback_fails_closed(monkeypatch, status):
    monkeypatch.setattr(rc, "read_car_pose_from_ws", lambda *a, **k: {"x": 0, "y": 0, "yaw": 0})
    monkeypatch.setattr(rc, "get_agv_status", lambda *a, **k: status)
    with pytest.raises(RuntimeError):
        rc._rotation_feedback_pose(object(), "status")


def test_stalled_rotation_sends_zero_and_closes(monkeypatch):
    clock = [0.0]
    commands = []
    class Socket:
        closed = False
        def send(self, data):
            msg = json.loads(data)["msg"]
            assert msg["isRemote"] is True
            commands.append((msg["xvel"], msg["wheelTheta"], msg["thetavel"]))

        def close(self):
            self.closed = True
    sock = Socket()
    def monotonic():
        clock[0] += 0.01
        return clock[0]
    def sleep(seconds):
        clock[0] += seconds
    monkeypatch.setattr(rc.time, "monotonic", monotonic)
    monkeypatch.setattr(rc.time, "sleep", sleep)
    monkeypatch.setattr(rc, "_rotation_feedback_pose", lambda *a, **k: {"x": 0, "y": 0, "yaw": 0})
    monkeypatch.setattr(rc, "get_agv_status", lambda *a, **k: {"movement": 0})
    monkeypatch.setattr(rc, "wait_until_route_idle", lambda *a, **k: None)
    monkeypatch.setattr(rc, "read_float_from_table", lambda *a, **k: 1.57)
    monkeypatch.setattr(rc.websocket, "create_connection", lambda *a, **k: sock)
    with pytest.raises(RuntimeError, match="连续4秒"):
        rc.rotate_in_place_to_yaw(object(), angle=45, timeout=15, control_period=0.05, announce_voice=False,
                                  cascade_control_enabled=False, fast_turn=False, speed=0.2, min_speed=0.05,
                                  min_rotate_speed=0.1)
    assert any(x > 0 for x, _, _ in commands)
    assert all(x == 0 for x, _, _ in commands[-3:])
    assert sock.closed


def test_rotation_ignores_only_60001_and_zero_in_mixed_lists():
    from agv_base_driver.FirstAutoTestV8.control.rotation import _rotation_real_errors
    assert _rotation_real_errors(60001) == []
    assert _rotation_real_errors([0, 60001, "60001"]) == []
    assert _rotation_real_errors([60001, 10032]) == [10032]
    assert _rotation_real_errors("unexpected") == ["unexpected"]


def test_rotation_feedback_mixed_60001_only_ignores_notice():
    import pytest
    from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, read_rotation_feedback_pose
    services = RotationServices(read_pose=lambda *a, **k: dict(x=0.,y=0.,yaw=0.), get_status=lambda *a, **k: dict(errorcode=[0,60001],pos=dict(theta=.3)))
    assert read_rotation_feedback_pose(None, "status", services)["yaw"] == .3
    services.get_status = lambda *a, **k: dict(errorcode=[60001,10032],pos=dict(theta=.3))
    with pytest.raises(RuntimeError, match="10032") as e:
        read_rotation_feedback_pose(None, "status", services)
    assert "60001" not in str(e.value)

def test_fork_status_does_not_hide_other_faults_with_60001():
    import pytest
    from agv_base_driver.FirstAutoTestV8.control.fork_motion import check_status
    with pytest.raises(RuntimeError, match="10032") as e:
        check_status(dict(statuCode=6,movement=0,pos=dict(mapname="test"),errorcode=[60001,10032]))
    assert "60001" not in str(e.value)


def test_rotation_and_fork_reject_other_error_even_if_60001_in_separate_field():
    import pytest
    from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, read_rotation_feedback_pose
    from agv_base_driver.FirstAutoTestV8.control.fork_motion import check_status
    status = dict(statuCode=6,movement=0,pos=dict(mapname="test",theta=.3),errorcode=[60001],errcode=[10032])
    services = RotationServices(read_pose=lambda *a, **k: dict(x=0.,y=0.,yaw=0.), get_status=lambda *a, **k: status)
    with pytest.raises(RuntimeError, match="10032"):
        read_rotation_feedback_pose(None, "status", services)
    with pytest.raises(RuntimeError, match="10032"):
        check_status(status)
