"""独立直线脚本的离线协议检查，不连接车辆。"""

import json

import pytest

from agv_base_driver.FirstAutoTestV8 import route_control
from agv_base_driver.FirstAutoTestV8 import straight_3_to_28 as script
from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes


class FakeWebSocket:
    def __init__(self, failed_address=None):
        self.sent = []
        self.pending = []
        self.failed_address = failed_address
        self.values = {"28": 0.137}

    def send(self, raw):
        payload = json.loads(raw)
        self.sent.append(payload)
        if payload["command"] == "get":
            address = payload["reads"][0]["address"]
            self.pending.append({
                "cmd": "table_reads_result", "code": 0,
                "data": [{"address": address, "value": [self.values[address]]}],
            })
        else:
            address = payload["writes"][0]["address"]
            for index, value in enumerate(payload["writes"][0]["data"]):
                key = format(int(address, 16) + 4 * index, "X")
                self.values[key] = value
            self.pending.append({
                "cmd": "table_writes_result",
                "code": -1 if address == self.failed_address else 0,
            })

    def recv(self):
        return json.dumps(self.pending.pop(0))

    def settimeout(self, seconds):
        pass


def forbid_connection(*args, **kwargs):
    pytest.fail("离线检查不允许连接控制器")


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
    monkeypatch.setattr(script.websocket, "create_connection", forbid_connection)


@pytest.fixture
def route_checks(monkeypatch):
    monkeypatch.setattr(script, "wait_until_route_idle", lambda ws: None)
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda ws: None)
    monkeypatch.setattr(route_control, "verify_route_started", lambda ws: None)


def test_full_wire_order_and_exact_values(monkeypatch, route_checks):
    ws = FakeWebSocket()
    waited = []
    monkeypatch.setattr(script, "wait_until_stopped2",
                        lambda ws, **kwargs: waited.append(kwargs))
    script.run_route(ws, timeout=90.0, max_speed=1.5)
    # 实际货叉高度读取 -> 十项参数 -> 两节点路线 -> 启动位。
    writes = [message["writes"] for message in ws.sent if message["command"] == "set"]
    assert len(writes) == 12
    assert [rows[0]["address"] for rows in writes[:10]] == [
        "220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C",
    ]
    assert [rows[0]["data"][0] for rows in writes[:10]] == [
        1.5, 0.65, 2.0, 2.0, 1.0, 1.2, 1.2, 0.5, 0.3, 0.0,
    ]
    route = decode_route_writes(writes[10])
    assert [node.node_id for node in route] == [3, 28]
    assert [node.pose.as_tuple() for node in route] == [
        (-7.26176, -0.466243, -0.0160024),
        (1.43408, -0.461246, -0.030706),
    ]
    assert [node.route_type for node in route] == [0, 0]
    assert [node.point_type for node in route] == [0, 3]
    assert [node.fork_height for node in route] == [0.137, 0.137]
    assert writes[11] == [{"address": "250", "len": 1, "type": "int8", "data": [1]}]
    assert waited == [{"timeout": 90.0, "route_started": True}]


def test_failed_parameter_does_not_submit_route(monkeypatch, route_checks):
    ws = FakeWebSocket(failed_address="604")
    monkeypatch.setattr(script, "start_route", lambda *args: pytest.fail("不能启动"))
    with pytest.raises(RuntimeError, match="TABLE写入失败"):
        script.run_route(ws)
    assert [message["writes"][0]["address"] for message in ws.sent
            if message["command"] == "set"] == ["220", "224", "600", "604"]


@pytest.mark.parametrize("exception", [RuntimeError("启动失败"), KeyboardInterrupt()])
def test_start_failure_stops_vehicle(monkeypatch, route_checks, exception):
    ws = FakeWebSocket()
    stopped = []

    def fail_start(*args):
        raise exception

    monkeypatch.setattr(script, "start_route", fail_start)
    monkeypatch.setattr(script, "send_emergency_stop", lambda ws: stopped.append(ws))
    with pytest.raises(type(exception)):
        script.run_route(ws)
    assert stopped == [ws]


def test_wait_failure_stops_vehicle(monkeypatch, route_checks):
    ws = FakeWebSocket()
    stopped = []

    def fail_wait(*args, **kwargs):
        raise TimeoutError("等待超时")

    monkeypatch.setattr(script, "wait_until_stopped2", fail_wait)
    monkeypatch.setattr(script, "send_emergency_stop", lambda ws: stopped.append(ws))
    with pytest.raises(TimeoutError):
        script.run_route(ws)
    assert stopped == [ws]


def test_dry_run_does_not_connect(capsys):
    assert script.main(["--dry-run"]) == 0
    preview = capsys.readouterr().out
    data = json.loads(preview[preview.index("{"):])
    assert data["parameters"][0]["value"] == script.CONFIG["return"]["最大速度"]
    assert len(data["route_writes"]) == 14


def test_readback_mismatch_blocks_start(monkeypatch, route_checks):
    ws = FakeWebSocket()
    original = script.read_float_from_table

    def clamped_read(connection, address):
        actual = original(connection, address)
        return 1.0 if address == "220" else actual

    monkeypatch.setattr(script, "read_float_from_table", clamped_read)
    monkeypatch.setattr(script, "start_route", lambda *args: pytest.fail("回读不一致不能启动"))
    with pytest.raises(RuntimeError, match="0x220 参数回读不一致"):
        script.run_route(ws, max_speed=1.5)


def test_keep_controller_parameters_submits_same_route_without_parameter_writes(monkeypatch, route_checks):
    ws = FakeWebSocket()
    monkeypatch.setattr(script, "wait_until_stopped2", lambda *args, **kwargs: None)
    script.run_route(ws, keep_controller_parameters=True)
    writes = [message["writes"] for message in ws.sent if message["command"] == "set"]
    assert len(writes) == 2
    assert [node.node_id for node in decode_route_writes(writes[0])] == [3, 28]
    assert writes[1][0]["address"] == "250"


def test_max_speed_override_does_not_change_config(capsys):
    original = script.CONFIG["return"]["最大速度"]
    assert script.main(["--max-speed", "1.5", "--dry-run"]) == 0
    preview = capsys.readouterr().out
    data = json.loads(preview[preview.index("{"):])
    assert data["parameters"][0]["value"] == 1.5
    assert script.CONFIG["return"]["最大速度"] == original


def test_diagnostic_poll_attached_to_route_wait(monkeypatch, route_checks):
    ws = FakeWebSocket()
    waited = []

    class Trace:
        def __init__(self):
            self.phases = []

        def mark(self, phase):
            self.phases.append(phase)

        def poll(self, *args, **kwargs):
            pass

    trace = Trace()
    monkeypatch.setattr(script, "wait_until_stopped2", lambda ws, **kwargs: waited.append(kwargs))
    script.run_route(ws, max_speed=1.5, trace=trace)
    assert waited[0]["on_poll"] == trace.poll
    assert trace.phases[-3:] == ["route_start", "route_running", "route_completed"]


@pytest.mark.parametrize("order", ["speed-first", "speed-last"])
@pytest.mark.parametrize("layout", ["scalar", "paired"])
def test_parameter_orders_and_paired_wire_values(monkeypatch, route_checks, order, layout):
    ws = FakeWebSocket()
    monkeypatch.setattr(script, "wait_until_stopped2", lambda *args, **kwargs: None)
    script.run_route(ws, max_speed=1.5, parameter_order=order, parameter_layout=layout)
    writes = [message["writes"] for message in ws.sent if message["command"] == "set"]
    parameters = [rows[0] for rows in writes[:-2]]
    assert parameters == script.parameter_writes(1.5, order=order, layout=layout)
    assert parameters[0 if order == "speed-first" else -1] == {
        "address": "220", "len": 4, "type": "float", "cmd": "write", "data": [1.5],
    }
    if layout == "paired":
        assert len(parameters) == 8
        assert next(row for row in parameters if row["address"] == "610") == {
            "address": "610", "len": 8, "type": "float", "cmd": "write", "data": [1.2, 0.5],
        }
        assert next(row for row in parameters if row["address"] == "618") == {
            "address": "618", "len": 8, "type": "float", "cmd": "write", "data": [0.3, 0.0],
        }
    assert not any(row["address"] in ("20", "40") for rows in writes for row in rows)
    assert [node.node_id for node in decode_route_writes(writes[-2])] == [3, 28]


def test_paired_write_failure_never_starts(monkeypatch, route_checks):
    ws = FakeWebSocket(failed_address="610")
    monkeypatch.setattr(script, "start_route", lambda *args: pytest.fail("不能启动"))
    with pytest.raises(RuntimeError, match="TABLE写入失败"):
        script.run_route(ws, max_speed=1.5, parameter_layout="paired")
    assert "250" not in [row["address"] for msg in ws.sent for row in msg.get("writes", [])]


def test_speed_only_keeps_other_nine_parameters_and_same_route(monkeypatch, route_checks):
    ws = FakeWebSocket()
    ws.values.update({"224": 0.3, "600": 3.0, "604": 0.7})
    monkeypatch.setattr(script, "wait_until_stopped2", lambda *args, **kwargs: None)
    script.run_route(ws, max_speed=1.5, speed_only=True)
    writes = [message["writes"] for message in ws.sent if message["command"] == "set"]
    assert len(writes) == 3
    assert writes[0] == [{"address": "220", "len": 4, "type": "float",
                          "cmd": "write", "data": [1.5]}]
    assert [node.node_id for node in decode_route_writes(writes[1])] == [3, 28]
    assert ws.values["224"] == 0.3
    assert ws.values["600"] == 3.0
    assert ws.values["604"] == 0.7


def test_speed_only_readback_mismatch_blocks_route(monkeypatch, route_checks):
    ws = FakeWebSocket()
    monkeypatch.setattr(script, "read_float_from_table", lambda *args: 1.0)
    monkeypatch.setattr(script, "start_route", lambda *args: pytest.fail("不能启动"))
    with pytest.raises(RuntimeError, match="0x220 参数回读不一致"):
        script.run_route(ws, max_speed=1.5, speed_only=True)


@pytest.mark.parametrize("flags,addresses", [
    (["--max-speed", "1.5", "--write-speed-only"], ["220"]),
    (["--keep-controller-parameters"], []),
])
def test_preview_matches_parameter_writes(capsys, flags, addresses):
    assert script.main([*flags, "--dry-run"]) == 0
    output = capsys.readouterr().out
    data = json.loads(output[output.index("{"):])
    assert [row["address"] for row in data["parameter_writes"]] == addresses


class LegTrace:
    def __init__(self):
        self.started = []
        self.reports = []
        self.records = []

    def mark(self, phase):
        pass

    def poll(self, *args, **kwargs):
        pass

    def begin_leg(self, index, start_node, end_node):
        self.current = {"index": index, "start_node": start_node, "end_node": end_node}
        self.started.append(self.current)

    def end_leg(self):
        result = {"leg": self.current, "peaks": {"20": 1.5, "40": 1.5},
                  "sample_counts": {"20": 3, "40": 3}}
        self.reports.append(result)
        return result

    def record(self, kind, **data):
        self.records.append((kind, data))


@pytest.mark.parametrize("origin", [3, 28])
def test_three_round_trips_write_speed_once_and_return_to_origin(monkeypatch, route_checks, origin):
    ws = FakeWebSocket()
    ws.values["20"] = 0.0
    state = {"pose": script.POINT_3 if origin == 3 else script.POINT_28}
    trace = LegTrace()
    monkeypatch.setattr(script, "current_pose", lambda ws: state["pose"])
    monkeypatch.setattr(script.time, "sleep", lambda seconds: None)

    def completed(connection, **kwargs):
        route = [msg["writes"] for msg in connection.sent
                 if msg.get("command") == "set" and len(msg.get("writes", [])) == 14][-1]
        state["pose"] = decode_route_writes(route)[-1].pose.as_tuple()
        kwargs["on_poll"](connection)

    monkeypatch.setattr(script, "wait_until_stopped2", completed)
    results = script.run_round_trips(ws, 3, trace=trace, max_speed=1.5, speed_only=True)
    writes = [msg["writes"] for msg in ws.sent if msg.get("command") == "set"]
    assert len(writes) == 13  # 一次220 + 六次路线 + 六次启动
    assert sum(rows[0]["address"] == "220" for rows in writes) == 1
    assert not any(row["address"] in ("224", "600", "604", "40")
                   for rows in writes for row in rows)
    routes = [decode_route_writes(rows) for rows in writes if len(rows) == 14]
    other = 28 if origin == 3 else 3
    assert [[node.node_id for node in route] for route in routes] == [[origin, other], [other, origin]] * 3
    assert state["pose"] == (script.POINT_3 if origin == 3 else script.POINT_28)
    assert len(results) == len(trace.reports) == 6


def test_round_trip_stops_after_failed_leg(monkeypatch, route_checks):
    ws = FakeWebSocket()
    trace = LegTrace()
    calls = []
    monkeypatch.setattr(script, "current_pose", lambda ws: script.POINT_28)
    monkeypatch.setattr(script, "wait_feedback_still", lambda ws: None)

    def failed_leg(*args, **kwargs):
        calls.append(kwargs["nodes"])
        raise RuntimeError("路线失败")

    monkeypatch.setattr(script, "run_route", failed_leg)
    with pytest.raises(RuntimeError, match="路线失败"):
        script.run_round_trips(ws, 3, trace=trace, max_speed=1.5, speed_only=True)
    assert len(calls) == 1
    assert len(trace.started) == 1
    assert not trace.reports


def test_round_trips_require_vehicle_at_one_endpoint(monkeypatch):
    monkeypatch.setattr(script, "current_pose", lambda ws: (0, 5, 0))
    monkeypatch.setattr(script, "run_route", lambda *args, **kwargs: pytest.fail("不能发路线"))
    with pytest.raises(RuntimeError, match="0.5m范围内"):
        script.run_round_trips(FakeWebSocket(), 3, trace=LegTrace())


def test_feedback_must_be_stable_before_reversing(monkeypatch):
    values = iter([0.08, 0.04, 0.1, 0.01, 0.02])
    reads = []

    def read(ws, address):
        reads.append(address)
        return next(values)

    monkeypatch.setattr(script, "read_float_from_table", read)
    monkeypatch.setattr(script.time, "sleep", lambda seconds: None)
    script.wait_feedback_still(None)
    assert reads == ["20"] * 5


def test_probe_rewrites_actual_value_once_between_first_and_second_leg(monkeypatch, route_checks):
    ws = FakeWebSocket()
    ws.values.update({"20": 0.0, "600": 1.7})
    state = {"pose": script.POINT_28}
    trace = LegTrace()
    monkeypatch.setattr(script, "current_pose", lambda ws: state["pose"])
    monkeypatch.setattr(script.time, "sleep", lambda seconds: None)

    def completed(connection, **kwargs):
        route = [msg["writes"] for msg in connection.sent
                 if msg.get("command") == "set" and len(msg.get("writes", [])) == 14][-1]
        state["pose"] = decode_route_writes(route)[-1].pose.as_tuple()

    monkeypatch.setattr(script, "wait_until_stopped2", completed)
    results = script.run_round_trips(ws, 2, trace=trace, max_speed=1.5,
                                    speed_only=True, probe_register="600")
    writes = [msg["writes"] for msg in ws.sent if msg.get("command") == "set"]
    assert len(results) == 4
    assert len(writes) == 10  # 220 + 四次路线/启动 + 单次600
    assert [rows[0]["address"] for rows in writes[:5]] == ["220", "24c", "250", "600", "24c"]
    assert writes[3] == [{"address": "600", "len": 4, "type": "float",
                          "cmd": "write", "data": [1.7]}]
    assert sum(rows[0]["address"] == "220" for rows in writes) == 1
    assert not any(row["address"] in ("20", "40", "224", "604") for rows in writes for row in rows)
    assert ("parameter_probe", {"address": "600", "value": 1.7}) in trace.records
    assert state["pose"] == script.POINT_28


def test_probe_requires_successful_baseline_before_writing(monkeypatch):
    ws = FakeWebSocket()
    trace = LegTrace()
    calls = []
    state = {"pose": script.POINT_28}
    monkeypatch.setattr(script, "current_pose", lambda ws: state["pose"])
    monkeypatch.setattr(script, "wait_feedback_still", lambda ws: None)
    def no_speed_route(*args, **kwargs):
        calls.append(kwargs)
        state["pose"] = script.POINT_3 if len(calls) == 1 else script.POINT_28
    monkeypatch.setattr(script, "run_route", no_speed_route)
    trace.end_leg = lambda: {"leg": trace.current, "peaks": {"40": 1.0}}
    with pytest.raises(RuntimeError, match="第1程未采样到"):
        script.run_round_trips(ws, 2, trace=trace, max_speed=1.5,
                               speed_only=True, probe_register="600")
    assert len(calls) == 1
    assert ws.sent == []  # 不写探测项，也不发送第二条路线


@pytest.mark.parametrize("value", [float('nan'), -1.0])
def test_invalid_probe_value_cannot_be_written(value):
    ws = FakeWebSocket()
    ws.values["600"] = value
    with pytest.raises(ValueError, match="当前值无效"):
        script.rewrite_probe_parameter(ws, "600", trace=LegTrace())
    assert not any(msg.get("command") == "set" for msg in ws.sent)


def test_probe_readback_failure_aborts(monkeypatch):
    ws = FakeWebSocket()
    values = iter([1.7, 2.0])
    monkeypatch.setattr(script, "read_float_from_table", lambda *args: next(values))
    with pytest.raises(RuntimeError, match="单项排查回读不一致"):
        script.rewrite_probe_parameter(ws, "600", trace=LegTrace())
    assert ws.sent == [{"cmd": "table", "command": "set", "writes": [
        {"address": "600", "len": 4, "type": "float", "cmd": "write", "data": [1.7]}]}]


@pytest.mark.parametrize("flags", [
    ["--probe-register", "40"],
    ["--probe-register", "220"],
    ["--probe-register", "600", "--write-speed-only", "--round-trips", "2"],
    ["--probe-register", "600", "--max-speed", "1.5", "--round-trips", "2"],
    ["--probe-register", "600", "--max-speed", "1.5", "--write-speed-only", "--round-trips", "1"],
])
def test_invalid_probe_options_rejected_before_connection(flags):
    with pytest.raises(SystemExit) as error:
        script.main(flags)
    assert error.value.code == 2


def test_probe_preview_separates_initial_write_from_later_probe(capsys):
    assert script.main(["--max-speed", "1.5", "--write-speed-only", "--round-trips", "3",
                        "--probe-register", "0x600", "--dry-run"]) == 0
    output = capsys.readouterr().out
    data = json.loads(output[output.index("{"):])
    assert data["probe_register"] == "600"
    assert [row["address"] for row in data["parameter_writes"]] == ["220"]
