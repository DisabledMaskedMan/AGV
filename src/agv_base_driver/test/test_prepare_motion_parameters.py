from types import SimpleNamespace

import pytest

from agv_base_driver.FirstAutoTestV8 import prepare_motion_parameters as script
from agv_base_driver.FirstAutoTestV8.control.motion import MotionProfile


@pytest.fixture
def preparation(monkeypatch):
    state = SimpleNamespace(events=[], closed=False, failure=None)
    connection = SimpleNamespace(close=lambda: setattr(state, "closed", True))
    monkeypatch.setattr(script.websocket, "create_connection", lambda *_args, **_kwargs: connection)

    def idle(ws, **kwargs):
        assert ws is connection
        assert kwargs == {"pause_on_emergency": True}
        state.events.append(("idle",))
        if state.failure == "idle":
            raise TimeoutError("路线未完成")

    def write(ws, address, value):
        assert ws is connection
        state.events.append(("write", address, value))
        if state.failure == "write":
            raise RuntimeError("写入失败")

    def read(ws, address, **kwargs):
        assert ws is connection
        assert kwargs == {"timeout": script.MOTION_PARAMETER_READBACK_TIMEOUT}
        state.events.append(("read", address))
        if state.failure == "read":
            raise TimeoutError("读取失败")
        if state.failure == "mismatch":
            return 99.0
        if state.failure == "nan":
            return float("nan")
        return next(entry[2] for entry in state.events if entry[0] == "write" and entry[1] == address)

    monkeypatch.setattr(script, "wait_until_route_idle", idle)
    monkeypatch.setattr(script, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(script, "write_table_float", write)
    monkeypatch.setattr(script, "read_float_from_table", read)
    return state


@pytest.mark.parametrize("name", list(script.ROUTE_PARAMETERS))
def test_all_ten_written_even_when_equal_and_connection_closed(preparation, name):
    expected = MotionProfile.from_mapping(script.ROUTE_PARAMETERS[name]).as_table_values()
    script.main(["--profile-name", name])
    assert preparation.events == (
        [("idle",)]
        + [("write", address, value) for address, value in expected.items()]
        + [("read", address) for address in expected]
    )
    assert preparation.closed


@pytest.mark.parametrize("failure", ["idle", "write", "read", "mismatch", "nan"])
def test_failure_closes_connection_without_success_message(preparation, capsys, failure):
    preparation.failure = failure
    with pytest.raises((TimeoutError, RuntimeError)):
        script.main([])
    assert preparation.closed
    assert "十项参数核对完成" not in capsys.readouterr().out
    if failure == "idle":
        assert preparation.events == [("idle",)]


def test_dry_run_does_not_connect(monkeypatch, capsys):
    def forbidden(*_args, **_kwargs):
        pytest.fail("干运行不能连接车辆")

    monkeypatch.setattr(script.websocket, "create_connection", forbidden)
    script.main(["--dry-run"])
    assert "干运行未连接车辆" in capsys.readouterr().out
