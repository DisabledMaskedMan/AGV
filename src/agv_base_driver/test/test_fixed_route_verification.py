import builtins
import json
import math
from types import SimpleNamespace

import pytest
import websocket

from agv_base_driver.FirstAutoTestV8 import fixed_config, fixed_main, route_control, table_api
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.control.motion import MotionProfile
from agv_base_driver.FirstAutoTestV8.control.route_builder import add_node_speed, decode_route_writes
from agv_base_driver.FirstAutoTestV8.recording import RunRecorder
from agv_base_driver.FirstAutoTestV8.core.models import CarriageScanResult


class FakeWebSocket:
    def __init__(self, responses):
        self.responses = iter(responses)
        self.sent = []

    def send(self, payload):
        self.sent.append(json.loads(payload))

    def settimeout(self, timeout):
        pass

    def recv(self):
        try:
            return json.dumps(next(self.responses))
        except StopIteration:
            raise websocket.WebSocketTimeoutException()


def test_all_fixed_profiles_default_to_ten_values_without_node_speed():
    assert fixed_config.validate()
    for values in fixed_config.ROUTE_PARAMETERS.values():
        assert len(values) == 10
        assert "节点速度" not in values
        assert len(MotionProfile.from_mapping(values).as_table_values()) == 10


@pytest.mark.parametrize("speed", [None, 0.8])
def test_fixed_config_accepts_optional_node_speed(monkeypatch, speed):
    for values in fixed_config.ROUTE_PARAMETERS.values():
        monkeypatch.setitem(values, "节点速度", speed)
    assert fixed_config.validate()


@pytest.mark.parametrize("key", ["最大速度", "基本减速度"])
def test_fixed_config_still_requires_global_parameters(monkeypatch, key):
    monkeypatch.delitem(fixed_config.ROUTE_PARAMETERS["pickup"], key)
    with pytest.raises(ValueError, match="缺少或多出pickup参数"):
        fixed_config.validate()


@pytest.mark.parametrize("speed", [0, -1, float("nan"), float("inf"), True])
def test_fixed_config_rejects_invalid_node_speed(monkeypatch, speed):
    monkeypatch.setitem(fixed_config.ROUTE_PARAMETERS["pickup"], "节点速度", speed)
    with pytest.raises(ValueError):
        fixed_config.validate()


def test_node_speed_extension_preserves_all_node_decoders():
    route = fixed_main.build_route([
        (5, (0, 0, 0), 2), (16, (1, 0, 0), 0), (20, (2, 0, 0), 0),
    ], fork_height=0.08, verbose=False)
    augmented = add_node_speed(route, 2.0)
    assert len(route) == 21 and len(augmented) == 24
    assert decode_route_writes(augmented) == decode_route_writes(route)
    assert fixed_main._route_rows(augmented) == fixed_main._route_rows(route)
    assert RunRecorder._route_points(augmented) == RunRecorder._route_points(route)


def test_switching_fixed_paths_uses_each_profiles_node_speed(monkeypatch):
    sent = []
    records = []
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", lambda *_a, **_k: None)
    monkeypatch.setattr(fixed_main, "_profile", lambda *_a: {})
    monkeypatch.setattr(fixed_main, "start_route", lambda _ws, route, **_k: sent.append(route))
    monkeypatch.setattr(fixed_main, "wait_until_stopped2", lambda *_a, **_k: None)
    monkeypatch.setattr(fixed_main, "_current_pose", lambda *_a: (1, 0, 0))
    recorder = SimpleNamespace(record_event=lambda event, **kw: records.append((event, kw)))
    route = fixed_main.build_route([(5, (0, 0, 0), 2), (16, (0.5, 0, 0), 0),
                                   (20, (1, 0, 0), 0)], verbose=False)
    for profile, speed in [("pickup", 0.6), ("loading_route2", 0.8), ("return", 1.7)]:
        monkeypatch.setitem(fixed_config.ROUTE_PARAMETERS[profile], "节点速度", speed)
        fixed_main._execute_fixed_route(
            None, route, box_index=1, phase=profile, route_name="5->16->20",
            profile_name=profile, task=None, timeout=1, recorder=recorder,
        )
        assert [row["data"] for row in sent[-1] if row["address"] == "2f0"] == [[speed]] * 3
        assert [row for row in sent[-1] if row["address"] != "2f0"] == route
        assert records[-1][1]["node_speed_m_s"] == speed
        assert records[-1][1]["route_nodes"] == [5, 16, 20]
    assert not any(row["address"] == "2f0" for row in route)


def test_rejected_fixed_node_speed_route_prevents_start_and_records_failure(monkeypatch):
    monkeypatch.setitem(fixed_config.ROUTE_PARAMETERS["pickup"], "节点速度", 2.0)
    writes, records = [], []
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", lambda *_a, **_k: None)
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda *_a, **_k: None)
    monkeypatch.setattr(route_control, "wait_for_emergency_release", lambda *_a, **_k: ({}, 0.0))
    monkeypatch.setattr(fixed_main, "_profile", lambda *_a: {})
    monkeypatch.setattr(fixed_main, "diagnose_route_status", lambda *_a, **_k: None)

    def reject(_ws, route):
        writes.append(route)
        raise RuntimeError("2F0路线写入失败")

    monkeypatch.setattr(route_control, "table_set", reject)
    recorder = SimpleNamespace(record_event=lambda event, **kw: records.append((event, kw)))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    with pytest.raises(RuntimeError, match="2F0路线写入失败"):
        fixed_main._execute_fixed_route(
            None, route, box_index=1, phase="fixed_pickup", route_name="2->9",
            profile_name="pickup", task=None, timeout=1, recorder=recorder,
        )
    assert len(writes) == 1
    assert len([row for row in writes[0] if row["address"] == "2f0"]) == 2
    assert not any(row["address"] == "250" for row in writes[0])
    assert records[-1][0] == "route_failed"
    assert records[-1][1]["node_speed_m_s"] == 2.0
    assert records[-1][1]["route_nodes"] == [2, 9]


def table_reply(*items):
    return {"cmd": "table_reads_result", "code": 0, "data": [
        {"address": address, "value": [value]} for address, value in items
    ]}


@pytest.mark.parametrize("reader,address,expected", [
    (table_api.read_table_u8, "211", 1),
    (table_api.read_float_from_table, "220", 1.5),
])
@pytest.mark.parametrize("suffix", ["", "h"])
def test_table_read_ignores_other_address_and_selects_matching_item(
    reader, address, expected, suffix,
):
    ws = FakeWebSocket([
        table_reply(("212", 0)),
        table_reply(("212", 0), ("0x" + address + suffix, expected)),
    ])
    assert reader(ws, address) == expected
    assert len(ws.sent) == 1


def test_table_read_with_missing_address_never_accepts_value():
    ws = FakeWebSocket([table_reply((None, 0))])
    with pytest.raises(TimeoutError):
        table_api.read_table_u8(ws, "211", timeout=0.01, retries=0)


def test_pose_read_ignores_unrelated_table_reply_without_retry():
    ws = FakeWebSocket([
        table_reply(("211", 0)),
        {"cmd": "table_reads_result", "code": 0,
         "data": [{"address": "100h", "value": [1.0, 2.0, 0.3]}]},
    ])
    pose = table_api.read_car_pose_from_ws(ws)
    assert (pose["x"], pose["y"], pose["yaw"]) == (1.0, 2.0, 0.3)
    assert len(ws.sent) == 1


@pytest.mark.parametrize("name", list(fixed_config.ROUTE_PARAMETERS))
def test_profile_really_writes_and_reads_all_ten_registers(monkeypatch, capsys, name):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS[name]).as_table_values()
    write_order = list(expected) + ["220"]
    responses = [{"cmd": "table_writes_result", "code": 0} for _ in expected]
    responses.extend(table_reply((address, value)) for address, value in expected.items())
    responses.extend([
        {"cmd": "table_writes_result", "code": 0},
        table_reply(("220", expected["220"])),
    ])
    ws = FakeWebSocket(responses)
    sleeps = []
    monkeypatch.setattr(fixed_main.time, "sleep",
                        lambda seconds: sleeps.append((seconds, len(ws.sent))))
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    result = fixed_main._profile(ws, name)
    assert capsys.readouterr().out == ""
    assert result["requested"] == result["readback"] == result["full_readback"] == expected
    assert result["full_write_order"] == list(expected)
    assert result["write_order"] == write_order
    assert result["speed_refresh"] == {
        "address": "220", "requested": expected["220"], "readback": expected["220"],
    }
    assert result["preparation_duration_s"] >= 0
    assert len(ws.sent) == 22
    assert sleeps == []
    writes = [packet["writes"] for packet in ws.sent if "writes" in packet]
    assert len(writes) == 11
    for entries, address in zip(writes, write_order):
        assert len(entries) == 1
        write = entries[0]
        assert write == {"address": address, "len": 4, "type": "float",
                         "cmd": "write", "data": [expected[address]]}
    assert all("writes" in packet for packet in ws.sent[:10])
    assert [packet["reads"][0]["address"] for packet in ws.sent[10:20]] == list(expected)
    assert ws.sent[-1]["reads"][0]["address"] == "220"


@pytest.mark.parametrize("node_speed", [None, 0.8])
@pytest.mark.parametrize("name", list(fixed_config.ROUTE_PARAMETERS))
def test_fixed_route_prepares_parameters_once_before_sending_and_starting(
    monkeypatch, capsys, name, node_speed,
):
    if node_speed is not None:
        monkeypatch.setitem(fixed_config.ROUTE_PARAMETERS[name], "节点速度", node_speed)
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS[name]).as_table_values()
    responses = [{"cmd": "table_writes_result", "code": 0} for _ in expected]
    responses.extend(table_reply((address, value)) for address, value in expected.items())
    responses.extend([
        {"cmd": "table_writes_result", "code": 0},
        table_reply(("220", expected["220"])),
    ])
    ws = FakeWebSocket(responses)
    events = []
    records = []
    original_send = ws.send

    def send(payload):
        packet = json.loads(payload)
        operation = "write" if "writes" in packet else "read"
        address = packet["writes" if operation == "write" else "reads"][0]["address"]
        events.append((operation, address))
        original_send(payload)

    def idle(connection, **kwargs):
        assert connection is ws
        assert kwargs == {"pause_on_emergency": True}
        events.append(("idle", None))

    def table_set(connection, writes):
        assert connection is ws
        if writes[0]["address"] == "250":
            assert writes == [{"address": "250", "len": 1, "type": "int8", "data": [1]}]
            events.append(("start", "250"))
        else:
            assert [row for row in writes if row["address"] != "2f0"] == route
            commits = [i for i, row in enumerate(writes) if row["address"] == "251"]
            assert len(commits) == 2
            if node_speed is None:
                assert writes == route
            else:
                for i in commits:
                    assert writes[i - 1] == {
                        "address": "2f0", "len": 4, "type": "float",
                        "data": [node_speed],
                    }
            events.append(("route", None))

    def wait_stopped(connection, timeout, **kwargs):
        assert connection is ws
        assert timeout == 1
        assert kwargs == {"pause_on_emergency": True, "route_started": True}
        events.append(("wait", None))

    ws.send = send
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", idle)
    monkeypatch.setattr(route_control, "wait_until_route_idle", idle)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(route_control, "wait_for_emergency_release", lambda *_args, **_kwargs: ({}, 0.0))
    monkeypatch.setattr(route_control, "table_set", table_set)
    monkeypatch.setattr(route_control, "verify_route_started", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "wait_until_stopped2", wait_stopped)
    monkeypatch.setattr(fixed_main, "_current_pose", lambda *_: (1, 0, 0))
    monkeypatch.setattr(fixed_main.time, "sleep", lambda *_: pytest.fail("不得增加固定等待"))
    recorder = SimpleNamespace(record_event=lambda event, **kwargs: records.append((event, kwargs)))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    actual = fixed_main._execute_fixed_route(
        ws, route, box_index=1, phase="fixed_pickup", route_name="2->9",
        profile_name=name, task=None, timeout=1, recorder=recorder,
    )
    assert actual == (1, 0, 0)
    assert events == (
        [("idle", None)]
        + [("write", address) for address in expected]
        + [("read", address) for address in expected]
        + [("write", "220"), ("read", "220"), ("idle", None),
           ("route", None), ("start", "250"), ("wait", None)]
    )
    assert [event for event, _ in records] == ["motion_parameters_verified", "route_completed"]
    verification = records[0][1]["parameter_verification"]
    assert verification["write_order"] == list(expected) + ["220"]
    assert verification["full_readback"] == expected
    assert verification["speed_refresh"]["readback"] == expected["220"]
    assert verification["preparation_duration_s"] >= 0
    assert records[1][1]["parameter_verification"] == verification
    assert records[1][1]["node_speed_m_s"] == node_speed
    assert records[1][1]["route_nodes"] == [2, 9]
    assert records[1][1]["route_points"][-1]["node_id"] == 9
    output = capsys.readouterr().out
    assert "node=2," in output and "node=9," in output
    assert "route_type=0, point_type=" in output and "fork_height=0.030m" in output
    assert "参数" not in output
    if node_speed is None:
        assert "本次不向节点写入2F0" in output
    else:
        assert "每节点2F0请求=" in output


def test_busy_route_prevents_parameter_writes_and_route_start(monkeypatch):
    ws = FakeWebSocket([])

    def idle(*_args, **_kwargs):
        raise TimeoutError("上一条路线未完成")

    monkeypatch.setattr(fixed_main, "wait_until_route_idle", idle)
    monkeypatch.setattr(fixed_main, "diagnose_route_status", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "start_route", lambda *_args, **_kwargs: pytest.fail("不得启动"))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    with pytest.raises(TimeoutError, match="上一条路线未完成"):
        fixed_main._execute_fixed_route(
            ws, route, box_index=1, phase="fixed_pickup", route_name="2->9",
            profile_name="pickup", task=None, timeout=1, recorder=None,
        )
    assert ws.sent == []


def test_parameter_readback_mismatch_prevents_route_start(monkeypatch):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS["pickup"]).as_table_values()
    ws = FakeWebSocket(
        [{"cmd": "table_writes_result", "code": 0} for _ in expected]
        + [table_reply(("220", expected["220"])), table_reply(("224", 0.1))]
    )
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main, "diagnose_route_status", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "start_route", lambda *_args, **_kwargs: pytest.fail("不得启动"))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    with pytest.raises(RuntimeError, match="回读不一致"):
        fixed_main._execute_fixed_route(
            ws, route, box_index=1, phase="fixed_pickup", route_name="2->9",
            profile_name="pickup", task=None, timeout=1, recorder=None,
        )


@pytest.mark.parametrize("address", ["604", "220"])
@pytest.mark.parametrize("failure", ["ack", "readback"])
def test_fixed_parameter_failure_never_starts_route(monkeypatch, address, failure):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS["return"]).as_table_values()
    responses = []
    for key in expected:
        responses.append({"cmd": "table_writes_result",
                          "code": 1 if key == address and failure == "ack" else 0})
        if key == address and failure == "ack":
            break
    if failure == "readback":
        for key, value in expected.items():
            responses.append(table_reply((key, value + 0.1 if key == address else value)))
            if key == address:
                break
    ws = FakeWebSocket(responses)
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main.time, "sleep", lambda *_: None)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main, "diagnose_route_status", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "start_route", lambda *_args, **_kwargs: pytest.fail("不得启动"))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    with pytest.raises(RuntimeError, match="写入失败|回读不一致"):
        fixed_main._execute_fixed_route(
            ws, route, box_index=1, phase="fixed_pickup", route_name="2->9",
            profile_name="return", task=None, timeout=1, recorder=None,
        )


@pytest.mark.parametrize("failure", ["ack", "readback"])
def test_fixed_extra_speed_write_failure_never_starts_route(monkeypatch, failure):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS["return"]).as_table_values()
    responses = [{"cmd": "table_writes_result", "code": 0} for _ in expected]
    responses.extend(table_reply((address, value)) for address, value in expected.items())
    responses.append({"cmd": "table_writes_result", "code": 1 if failure == "ack" else 0})
    if failure == "readback":
        responses.append(table_reply(("220", expected["220"] - 0.5)))
    ws = FakeWebSocket(responses)
    monkeypatch.setattr(fixed_main, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main, "diagnose_route_status", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(fixed_main, "start_route", lambda *_args, **_kwargs: pytest.fail("不得启动"))
    route = fixed_main._build_pickup_route(2, (0, 0, 0), 9, (1, 0, 0))
    with pytest.raises(RuntimeError, match="写入失败|0x220回读不一致"):
        fixed_main._execute_fixed_route(
            ws, route, box_index=1, phase="fixed_pickup", route_name="2->9",
            profile_name="return", task=None, timeout=1, recorder=None,
        )
    assert len([packet for packet in ws.sent if "writes" in packet]) == 11


@pytest.mark.parametrize("source", list(fixed_config.ROUTE_PARAMETERS))
@pytest.mark.parametrize("target", list(fixed_config.ROUTE_PARAMETERS))
def test_fixed_stage_switch_writes_all_parameters_then_refreshes_speed(monkeypatch, capsys, source, target):
    current = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS[source]).as_table_values()
    requested = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS[target]).as_table_values()
    events = []

    def read_parameter(_ws, address, **_kwargs):
        events.append(("read", address))
        return current[address]

    def write_parameter(_ws, address, value):
        events.append(("write", address, value))
        current[address] = value

    monkeypatch.setattr(fixed_main, "read_float_from_table", read_parameter)
    monkeypatch.setattr(fixed_main, "write_table_float", write_parameter)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main.time, "sleep", lambda seconds: events.append(("sleep", seconds)))
    result = fixed_main._profile(None, target)
    assert current == requested
    assert result["requested"] == result["readback"] == result["full_readback"] == requested
    assert events == (
        [("write", address, value) for address, value in requested.items()]
        + [("read", address) for address in requested]
        + [("write", "220", requested["220"]), ("read", "220")]
    )
    assert capsys.readouterr().out == ""


def test_fixed_profile_accepts_readback_within_tolerance_and_writes_all(monkeypatch):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS["return"]).as_table_values()
    responses = [{"cmd": "table_writes_result", "code": 0} for _ in expected]
    responses.extend(table_reply((address, value + 1e-8)) for address, value in expected.items())
    responses.extend([
        {"cmd": "table_writes_result", "code": 0}, table_reply(("220", expected["220"])),
    ])
    ws = FakeWebSocket(responses)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main.time, "sleep", lambda *_: None)
    fixed_main._profile(ws, "return")
    writes = [packet["writes"] for packet in ws.sent if "writes" in packet]
    assert [entries[0]["address"] for entries in writes] == list(expected) + ["220"]


def test_fixed_nonfinite_readback_prevents_extra_speed_write(monkeypatch):
    expected = MotionProfile.from_mapping(fixed_config.ROUTE_PARAMETERS["return"]).as_table_values()
    ws = FakeWebSocket(
        [{"cmd": "table_writes_result", "code": 0} for _ in expected]
        + [table_reply(("220", float("nan")))]
    )
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    with pytest.raises(RuntimeError, match="回读不一致"):
        fixed_main._profile(ws, "return")
    assert len([packet for packet in ws.sent if "writes" in packet]) == 10


@pytest.mark.parametrize("seconds", [-1, 61, float("nan"), float("inf")])
@pytest.mark.parametrize("setting", ["MOTION_PARAMETER_SETTLE_SECONDS", "MOTION_PARAMETER_PRE_SPEED_SETTLE_SECONDS"])
def test_fixed_parameter_settle_time_is_validated(monkeypatch, seconds, setting):
    monkeypatch.setattr(fixed_config, setting, seconds)
    with pytest.raises(ValueError, match=setting):
        fixed_config.validate()


@pytest.fixture
def arrival_clock(monkeypatch):
    clock = SimpleNamespace(seconds=0.0)
    monkeypatch.setattr(fixed_main.time, "monotonic", lambda: clock.seconds)
    monkeypatch.setattr(fixed_main.time, "sleep",
                        lambda seconds: setattr(clock, "seconds", clock.seconds + seconds))
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", lambda *_: ({}, 0.0))
    monkeypatch.setattr(fixed_main, "read_table_u8", lambda *_: 0)
    return clock


def test_logged_point5_error_is_diagnostic_only(monkeypatch, arrival_clock):
    monkeypatch.setattr(fixed_main, "_current_pose",
                        lambda *_: (-0.03735925, 4.4112782, 1.5642426))
    result = fixed_main._verify_route_arrival(
        None, (-0.011477, 4.0165, 1.54934), "9->24->5"
    )
    assert result["position_verification"] == "diagnostic_only"
    assert result["position_error_m"] == pytest.approx(0.3959, abs=0.001)


def test_arrival_requires_consecutive_valid_samples_and_wrapped_yaw(monkeypatch, arrival_clock):
    monkeypatch.setattr(fixed_main, "ENFORCE_ROUTE_ARRIVAL_POSITION", True)
    poses = iter([(0.01, 0, -math.pi + 0.01), (0.2, 0, math.pi),
                  (0, 0, -math.pi + 0.01)]
                 + [(0, 0, -math.pi + 0.01)] * 2)
    reads = []

    def pose_reader(*_):
        reads.append(True)
        return next(poses)

    monkeypatch.setattr(fixed_main, "_current_pose", pose_reader)
    result = fixed_main._verify_route_arrival(None, (0, 0, math.pi), "route")
    assert len(reads) == 5
    assert result["stable_samples"] == 3
    assert result["yaw_error_rad"] == pytest.approx(0.01)


def test_arrival_does_not_pass_while_controller_is_running(monkeypatch, arrival_clock):
    monkeypatch.setattr(fixed_main, "ENFORCE_ROUTE_ARRIVAL_POSITION", True)
    monkeypatch.setattr(fixed_main, "_current_pose", lambda *_: (0, 0, 0))
    monkeypatch.setattr(fixed_main, "read_table_u8", lambda *_: 1)
    with pytest.raises(RuntimeError, match="到点校验失败"):
        fixed_main._verify_route_arrival(None, (0, 0, 0), "route")


def test_arrival_read_failure_cannot_be_marked_complete(monkeypatch, arrival_clock):
    def failed_read(*_):
        raise TimeoutError("pose unavailable")

    monkeypatch.setattr(fixed_main, "_current_pose", failed_read)
    with pytest.raises(TimeoutError, match="pose unavailable"):
        fixed_main._verify_route_arrival(None, (0, 0, 0), "route")


def test_arrival_emergency_pause_excludes_time_and_resets_samples(monkeypatch, arrival_clock):
    monkeypatch.setattr(fixed_main, "ENFORCE_ROUTE_ARRIVAL_POSITION", True)
    monkeypatch.setattr(fixed_main, "_current_pose", lambda *_: (0, 0, 0))
    calls = []

    def pause_reader(*_):
        calls.append(True)
        if len(calls) == 3:
            arrival_clock.seconds += 20.0
            return {}, 20.0
        return {}, 0.0

    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", pause_reader)
    result = fixed_main._verify_route_arrival(None, (0, 0, 0), "route")
    assert arrival_clock.seconds > 20.0
    assert result["stable_samples"] == 3
    assert len(calls) == 8


def test_loading_route_starts_from_actual_transition_pose():
    task = SimpleNamespace(
        point_16=(2.0, 0.0, 0.0), point_17=(1.0, 0.0, 0.0),
        point_18=(0.5, 0.0, 0.0), point_20=(0.0, 0.0, 0.0),
    )
    actual = (-0.03735925, 4.4112782, 1.5642426)
    rows = fixed_main._route_rows(fixed_main._build_loading_route(task, actual))
    assert rows[0][0] == 5
    assert rows[0][1] == actual
    assert rows[1][0] == 16


@pytest.mark.parametrize("pair_enabled,master_enabled,include_arrival,pickup_drift,offsets", [
    (True, True, True, 0.0, {1: 0.02, 3: -0.03, 5: 0.12}),
    (True, True, True, 0.8, {1: 0.02, 3: -0.03, 5: 0.12}),
    (True, True, True, 0.0, {1: 0.04, 3: 0.0, 5: 0.0}),
    (True, True, True, 0.0, {1: 0.0, 3: -0.09, 5: 0.0}),
    (True, True, True, 0.0, {1: 0.0, 3: 0.0, 5: -0.04}),
    (False, True, True, 0.0, {1: 0.02, 3: -0.03, 5: 0.12}),
    (True, False, True, 0.0, {1: 0.02, 3: -0.03, 5: 0.12}),
    (True, True, False, 0.0, {1: 0.02, 3: -0.03, 5: 0.12}),
])
def test_complete_fixed_workflow_only_inherits_same_row_unload_residual(
    monkeypatch, capsys, pair_enabled, master_enabled, include_arrival, pickup_drift, offsets,
):
    scan = CarriageScanResult((8, 1, 0.37), 6.0, 3.2, 0.37, (-2, 0, 0))
    routes = []
    fork_calls = []
    recorded_plans = []
    events = []
    actual_unloads = []
    right_axis = (-math.sin(scan.carriage_angle), math.cos(scan.carriage_angle))
    forward_axis = (math.cos(scan.carriage_angle), math.sin(scan.carriage_angle))
    monkeypatch.setitem(CONFIG, "point_4_confirmation_mode", "manual_turnaround")
    monkeypatch.setitem(CONFIG, "paired_box_spacing_compensation", {
        "enabled": pair_enabled, "predecessors": {2: 1, 4: 3, 6: 5},
        "include_point20_arrival_error": include_arrival,
        "max_abs_inherited_offset_m": 0.05,
    })
    monkeypatch.setattr(fixed_main, "USE_PLACEMENT_ANCHOR_CORRECTION", master_enabled)
    theoretical_tasks = fixed_main._build_fixed_placement_tasks(scan)

    class FakeRecorder:
        csv_path = json_path = "offline"

        def record_box_plan(self, box_index, row, point5, task, **kwargs):
            recorded_plans.append(task)

        def record_event(self, event, **kwargs):
            events.append((event, kwargs))

        def export_route_report(self):
            return "offline", "offline"

        def __getattr__(self, name):
            return lambda *_args, **_kwargs: None

    def execute(_ws, route, **kwargs):
        rows = fixed_main._route_rows(route)
        routes.append((kwargs["box_index"], kwargs["profile_name"], rows))
        if kwargs["profile_name"] == "pickup":
            target = rows[-1][1]
            return (target[0] + pickup_drift, target[1] - pickup_drift, target[2] + 0.1)
        return rows[-1][1]

    def unload_pose(_ws, context):
        task = recorded_plans[-1]
        assert context == f"第{task.box_index}箱降叉后"
        assert fork_calls[-1] == (task.box_index, 0.03)
        lateral = offsets.get(task.box_index, 0.2)
        actual = (
            task.point_20[0] + 0.17 * forward_axis[0] + lateral * right_axis[0],
            task.point_20[1] + 0.17 * forward_axis[1] + lateral * right_axis[1],
            task.point_20[2] + 0.04,
        )
        actual_unloads.append(actual)
        return actual

    monkeypatch.setitem(CONFIG, "point20_base", dict(CONFIG["point20_base"]))
    monkeypatch.setattr(fixed_main, "RunRecorder", FakeRecorder)
    monkeypatch.setattr(fixed_main.websocket, "create_connection",
                        lambda *_args, **_kwargs: SimpleNamespace(close=lambda: None))
    monkeypatch.setattr(fixed_main, "_ensure_fork_lowered_before_scan", lambda *_: None)
    monkeypatch.setattr(fixed_main, "scan_carriage", lambda *_: scan)
    monkeypatch.setattr(builtins, "input", lambda *_: "")
    monkeypatch.setattr(fixed_main, "_execute_fixed_route", execute)
    monkeypatch.setattr(fixed_main, "_raise_fork", lambda _ws, box: fork_calls.append((box, 0.08)))
    monkeypatch.setattr(fixed_main, "_lower_fork", lambda _ws, box: fork_calls.append((box, 0.03)))
    monkeypatch.setattr(fixed_main, "_current_pose", unload_pose)
    assert fixed_main.run_fixed_workflow("offline") is True
    assert len(routes) == 24
    assert fork_calls == [(box, height) for box in range(1, 7) for height in (0.08, 0.03)]
    expected_pickups = [[2, 9], [5, 23, 10], [5, 24, 6],
                        [5, 23, 11], [5, 24, 8], [5, 23, 12]]
    for box, task in enumerate(recorded_plans, start=1):
        theory = theoretical_tasks[box - 1]
        assert task.point_15 is None
        inherited = 0.0
        if box % 2 == 0 and pair_enabled and master_enabled and include_arrival:
            inherited = max(-0.05, min(offsets[box - 1], 0.05))
        if box % 2 or not (pair_enabled and master_enabled):
            assert task == theory
        for name in ("point_16", "point_17", "point_18", "point_20"):
            before = getattr(theory, name)
            after = getattr(task, name)
            assert after == pytest.approx((
                before[0] + inherited * right_axis[0],
                before[1] + inherited * right_axis[1], before[2],
            ))
        phases = routes[(box - 1) * 4:box * 4]
        assert [phase[1] for phase in phases] == [
            "pickup", "loading_route1", "loading_route2",
            "return" if box < 6 else "final_return",
        ]
        pickup_rows = phases[0][2]
        assert [row[0] for row in pickup_rows] == expected_pickups[box - 1]
        assert [row[2] for row in pickup_rows[:-1]] == ([0] if box == 1 else [2, 0])
        assert all(row[4] == 0.03 for row in pickup_rows)
        expected_return = (
            list(reversed(expected_pickups[box - 1])) if box > 1 else [9, 24, 5]
        )
        assert [row[0] for row in phases[1][2]] == expected_return
        assert [row[2] for row in phases[1][2][:-1]] == [0, 2]
        assert [row[0] for row in phases[2][2]] == [5, 16, 17, 18, 20]
        assert [row[2] for row in phases[2][2][:-1]] == [2, 0, 0, 0]
        assert all(row[4] == 0.08 for phase in phases[1:3] for row in phase[2])
        assert [row[1] for row in phases[2][2][1:]] == [
            task.point_16, task.point_17, task.point_18, task.point_20,
        ]
        assert pickup_rows[-1][1] == fixed_config.pickup_node(box)[1]
        assert phases[1][2][0][1] == fixed_config.pickup_node(box)[1]
        assert [row[0] for row in phases[3][2]] == ([20, 18, 17, 16, 5] if box < 6 else [20, 57])
        assert [row[2] for row in phases[3][2]] == ([0, 0, 0, 2, 0] if box < 6 else [0, 0])
        assert all(row[4] == 0.03 for row in phases[3][2])
        assert phases[3][2][0][1] == actual_unloads[box - 1]
        if box < 6:
            assert [row[1] for row in phases[3][2][1:4]] == [
                task.point_18, task.point_17, task.point_16,
            ]
        if box > 1:
            assert task.point_16 != recorded_plans[0].point_16
    assert routes[-1][2][-1][1] == (scan.scan_pose[0], *actual_unloads[-1][1:])
    assert not any(event == "placement_anchor_correction" for event, _ in events)
    compensations = [details for event, details in events if event == "paired_box_spacing_compensation"]
    estimates = [details for event, details in events if event == "paired_box_residual_estimated"]
    if pair_enabled and master_enabled:
        assert [details["box_index"] for details in compensations] == [2, 4, 6]
        assert [details["predecessor_box_index"] for details in compensations] == [1, 3, 5]
        assert [details["box_index"] for details in estimates] == [1, 3, 5]
        for details in compensations:
            assert details["applied"]["visual_residual_m"] == 0.0
            assert details["after_points"]["POINT_20"] == list(recorded_plans[details["box_index"] - 1].point_20)
    else:
        assert compensations == estimates == []
    output = capsys.readouterr().out
    assert "固定锚点" not in output
    assert "取货补偿" not in output
    if pair_enabled and master_enabled:
        assert "[同排放货补偿] 第1箱 -> 第2箱" in output
        assert "[同排放货补偿] 第3箱 -> 第4箱" in output
        assert "[同排放货补偿] 第5箱 -> 第6箱" in output
        if include_arrival and any(abs(value) > 0.05 for value in offsets.values()):
            assert "已按±50.0 mm限幅" in output


def test_fixed_route_print_keeps_coordinates_types_and_height(capsys):
    route = fixed_main._build_pickup_route(
        5, (-0.942413, 3.20242, 1.54934), 10, (-10.2547, -1.0702, 0),
        23, (-3.85904, -1, 0),
    )
    fixed_main._print_route("5->23->10", route)
    output = capsys.readouterr().out
    assert "node=5, (-0.9424, 3.2024, 1.549340), route_type=2, point_type=0" in output
    assert "node=23, (-3.8590, -1.0000, 0.000000), route_type=0, point_type=1" in output
    assert "node=10, (-10.2547, -1.0702, 0.000000), route_type=0, point_type=3" in output
    assert output.count("fork_height=0.030m") == 3
    assert "到23：直线+圆弧" in output
    assert "到10：直线" in output


@pytest.mark.parametrize("box_index", range(1, 7))
def test_fixed_and_nonfixed_routes_share_loading_and_unload_segments(box_index):
    from agv_base_driver.FirstAutoTestV8.workflows import turnaround

    task = turnaround.build_turnaround_tasks(
        fixed_main.build_box_tasks((8.0, 0.5, -3.1), None, 4.2), carriage_yaw=-3.1,
    )[box_index - 1]
    start = (-2.6, 1.8, 1.5)
    actual20 = (task.point_20[0] + 0.02, task.point_20[1] - 0.03, task.point_20[2] + 0.01)
    assert task.point_15 is None
    for route, endpoint in (
        (fixed_main._build_loading_route(task, start), 5),
        (turnaround.build_forward_route(task, start), 2),
    ):
        rows = fixed_main._route_rows(route)
        assert [row[0] for row in rows] == [endpoint, 16, 17, 18, 20]
        assert [row[2] for row in rows] == [2, 0, 0, 0, 0]
        assert rows[0][1] == start
        assert all(row[4] == 0.08 for row in rows)
    for route, endpoint, endpoint_pose in (
        (fixed_main._build_return_route(task, actual20), 5, fixed_config.POINT_5),
        (turnaround.build_return_route(task, actual20, start), 2, start),
    ):
        rows = fixed_main._route_rows(route)
        assert [row[0] for row in rows] == [20, 18, 17, 16, endpoint]
        assert [row[2] for row in rows] == [0, 0, 0, 2, 0]
        assert [row[3] for row in rows] == [0, 1, 1, 1, 3]
        assert rows[0][1] == actual20
        assert [row[1] for row in rows[1:4]] == [task.point_18, task.point_17, task.point_16]
        assert rows[-1][1] == endpoint_pose
        assert all(row[4] == 0.03 for row in rows)
    for route in (
        fixed_main._build_final_return_route(actual20, start),
        turnaround.build_final_return_route(actual20, start),
    ):
        rows = fixed_main._route_rows(route)
        assert [row[0] for row in rows] == [20, 57]
        assert [row[2] for row in rows] == [0, 0]
        assert rows[0][1] == actual20
        assert rows[-1][1] == (start[0], actual20[1], actual20[2])
        assert all(row[4] == 0.03 for row in rows)


def test_unified_configuration_and_nonfixed_scan_height(monkeypatch):
    from agv_base_driver.FirstAutoTestV8 import main
    from agv_base_driver.FirstAutoTestV8.core.configuration import validate_config

    assert CONFIG["point20_base"] == fixed_config.POINT20_BASE == {
        "前后偏移": 0.80, "横向偏移": 0.59, "yaw偏移": 0.0,
    }
    assert validate_config(CONFIG)
    assert fixed_config.validate()
    assert not any(name.startswith("point15") for name in CONFIG["turnaround_box_geometry_by_box"][2])
    calls = []
    monkeypatch.setattr(main, "read_fork_height", lambda _ws: 0.08)
    monkeypatch.setattr(main, "set_fork_height", lambda _ws, height: calls.append(("set", height)))
    monkeypatch.setattr(main, "wait_for_fork", lambda _ws, timeout, height: calls.append(("wait", height)))
    main.ensure_fork_lowered_before_scan(None)
    assert calls == [("set", 0.03), ("wait", 0.03)]


def test_fixed_dry_run_reports_same_row_compensation_without_connecting(monkeypatch, capsys):
    def forbidden(*_args, **_kwargs):
        pytest.fail("干运行不应连接车辆")

    monkeypatch.setattr(fixed_main.websocket, "create_connection", forbidden)
    fixed_main.main(["--dry-run"])
    output = capsys.readouterr().out
    assert "第1/3/5箱使用扫描理论点" in output
    assert "不做取货修正" in output
    assert "摆放锚点修正" not in output
