import builtins

import pytest

from agv_base_driver.FirstAutoTestV8 import route_control, table_api


class FakeClock:
    def __init__(self):
        self.seconds = 0.0

    def now(self):
        return self.seconds

    def sleep(self, seconds):
        self.seconds += max(seconds, 0.1)


@pytest.fixture
def clock(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(table_api.time, "time", clock.now)
    monkeypatch.setattr(table_api.time, "monotonic", clock.now)
    monkeypatch.setattr(table_api.time, "sleep", clock.sleep)
    monkeypatch.setattr(route_control, "STATUS_INTERVAL", 0.1)
    monkeypatch.setattr(builtins, "input", lambda *_args: pytest.fail("不得要求回车"))
    return clock


def status(emergency=False, movement=0, errors=None):
    return {"emgstop": emergency, "movement": movement,
            "errorcode": errors or [], "goalfinish": -2}


@pytest.mark.parametrize("value,expected", [
    ({"emgstop": True}, True),
    ({"emgStop": "1"}, True),
    ({"emgstop": "false", "emgStop": "0"}, False),
    ({"errorcode": "[10001]"}, True),
    ({"errcode": 10003}, True),
    ({"errorcode": [10020]}, False),
])
def test_emergency_detection(value, expected):
    assert table_api.status_has_emergency(value) is expected


def test_start_confirmation_pauses_longer_than_timeout(monkeypatch, clock):
    samples = iter([status(True, errors=[10001])] * 10 + [status(movement=1)])
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: next(samples))
    result = route_control.verify_route_started(
        "ws", timeout=0.5, pause_on_emergency=True,
    )
    assert clock.seconds > 0.5
    assert result["movement"] == 1


def test_idle_without_emergency_still_fails(monkeypatch, clock):
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: status())
    with pytest.raises(RuntimeError, match="没有真正启动"):
        route_control.verify_route_started("ws", timeout=0.5, pause_on_emergency=True)


def test_other_start_errors_still_fail(monkeypatch, clock):
    monkeypatch.setattr(route_control, "get_agv_status",
                        lambda _ws: status(errors=[10020]))
    monkeypatch.setattr(route_control, "_print_actual_pose_diagnostic", lambda *_args: None)
    with pytest.raises(RuntimeError, match="控制器拒绝"):
        route_control.verify_route_started("ws", pause_on_emergency=True)


def test_default_start_still_rejects_emergency(monkeypatch, clock):
    monkeypatch.setattr(route_control, "get_agv_status",
                        lambda _ws: status(True, errors=[10001]))
    with pytest.raises(RuntimeError, match="控制器拒绝"):
        route_control.verify_route_started("ws")


def test_route_pause_does_not_complete_on_emergency_stop(monkeypatch, clock):
    samples = iter([status(movement=1)] + [status(True)] * 10
                   + [status(), status(), status(movement=1), status(), status()])
    motions = iter([1, 0, 1, 0])
    observed = []
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(route_control, "read_table_u8",
                        lambda *_args: observed.append(True) or next(motions))
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda _ws: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda _ws: None)
    route_control.wait_until_stopped2("ws", timeout=1.0, pause_on_emergency=True)
    assert len(observed) == 4
    assert clock.seconds > 1.0


def test_emergency_at_completion_is_paused(monkeypatch, clock):
    samples = iter([status(movement=1), status(), status(True), status(),
                    status(movement=1), status(), status()])
    motions = iter([1, 0, 1, 0])
    observed = []
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(route_control, "read_table_u8",
                        lambda *_args: observed.append(True) or next(motions))
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda _ws: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda _ws: None)
    route_control.wait_until_stopped2("ws", timeout=2.0, pause_on_emergency=True)
    assert len(observed) == 4


def test_fork_wait_excludes_emergency_time(monkeypatch, clock):
    samples = iter([status(True)] * 10 + [status(), status()])
    monkeypatch.setattr(table_api, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(table_api, "read_fork_height", lambda *_args, **_kwargs: 0.08)
    assert table_api.wait_for_fork(
        "ws", 0.5, 0.08, pause_on_emergency=True,
    ) == 0.08
    assert clock.seconds > 0.5


def test_start_waits_for_release_without_resending_route(monkeypatch, clock):
    writes = []
    monkeypatch.setattr(route_control, "get_agv_status",
                        lambda _ws: status(clock.seconds < 2.0, movement=1))
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args: 0)
    monkeypatch.setattr(route_control, "table_set",
                        lambda _ws, value: writes.append((clock.seconds, value)))
    route = [{"address": "24c"}]
    route_control.start_route("ws", route, pause_on_emergency=True)
    assert len(writes) == 2
    assert writes[0][1] == route
    assert all(timestamp >= 2.0 for timestamp, _value in writes)


def test_table_start_accepts_running_route_with_idle_status(monkeypatch, clock):
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: status())
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args: 1)
    assert route_control.verify_route_started(
        "ws", use_table_state=True, pause_on_emergency=True,
    )["movement"] == 0


def test_table_idle_does_not_prove_start(monkeypatch, clock):
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: status(movement=1))
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args: 0)
    with pytest.raises(RuntimeError, match="没有真正启动"):
        route_control.verify_route_started("ws", timeout=0.5, use_table_state=True)


def test_completion_remembers_verified_start(monkeypatch, clock):
    reads = []
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: status())
    monkeypatch.setattr(route_control, "read_table_u8",
                        lambda *_args: reads.append(True) or 0)
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda _ws: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda _ws: None)
    route_control.wait_until_stopped2(
        "ws", timeout=1.0, pause_on_emergency=True, route_started=True,
    )
    assert len(reads) == 1


def test_table_start_still_pauses_for_emergency(monkeypatch, clock):
    samples = iter([status(True)] * 10 + [status()])
    monkeypatch.setattr(route_control, "get_agv_status", lambda _ws: next(samples))
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args: 1)
    route_control.verify_route_started(
        "ws", timeout=0.5, use_table_state=True, pause_on_emergency=True,
    )
    assert clock.seconds > 0.5
