from types import SimpleNamespace
import json

import pytest

from agv_base_driver.FirstAutoTestV8 import return_to_28_test as script
from agv_base_driver.FirstAutoTestV8 import fixed_main, route_control
from agv_base_driver.FirstAutoTestV8.control.motion import MotionProfile


@pytest.fixture(autouse=True)
def stable_speed_configuration(monkeypatch):
    """用固定测试配置验证逻辑，不受现场调速影响，也不修改磁盘配置。"""
    monkeypatch.setitem(script.ROUTE_PARAMETERS, "return", {
        **script.ROUTE_PARAMETERS["return"], "最大速度": 1.5,
    })
    monkeypatch.setitem(script.ROUTE_PARAMETERS["return"], "节点速度", 1.5)


@pytest.mark.parametrize("arguments,speeds,expected", [
    ([], [0.2, 1.5, 0.0], "已采样到达到1.5m/s"),
    (["--return"], [-0.2, -1.5, 0.0], "已采样到达到1.5m/s"),
    ([], [0.2, 1.2, 0.0], "未采样到达到1.5m/s"),
    ([], [0.2, 1.4999, 0.0], "已采样到接近1.5m/s"),
    ([], [TimeoutError("no speed"), float("nan")], "无法判断是否达到1.5m/s"),
])
def test_speed_sampling_and_summary(monkeypatch, capsys, arguments, speeds, expected):
    profile = MotionProfile.from_mapping(script.ROUTE_PARAMETERS["return"])
    parameters = profile.as_table_values()
    speed_values = iter(speeds)
    connection = SimpleNamespace(close=lambda: None)
    monkeypatch.setattr(script.websocket, "create_connection", lambda *_args, **_kwargs: connection)
    monkeypatch.setattr(script, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(script, "wait_for_emergency_release", lambda *_args: None)
    monkeypatch.setattr(script, "write_table_float",
                        lambda *_args, **_kwargs: pytest.fail("参数一致时不应写入"))
    monkeypatch.setattr(script, "start_route", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(script, "get_control_state", lambda *_args, **_kwargs: {
        "current_max_fv": 0.65, "current_max_bv": -1,
    })
    monkeypatch.setattr(script, "read_car_pose_from_ws",
                        lambda *_args, **_kwargs: {"x": 1.4, "y": -0.46, "yaw": -0.03})
    monkeypatch.setattr(script, "read_fork_height", lambda *_args: 0.03)

    def read_float(_connection, address, **_kwargs):
        if address != "40":
            return parameters[address]
        value = next(speed_values)
        if isinstance(value, Exception):
            raise value
        return value

    def wait_for_route(_connection, _timeout, **kwargs):
        for _sample in speeds:
            kwargs["on_poll"](_connection)

    monkeypatch.setattr(script, "read_float_from_table", read_float)
    monkeypatch.setattr(script, "wait_until_stopped2", wait_for_route)
    script.main(arguments)
    output = capsys.readouterr().out
    assert expected in output
    if expected != "无法判断是否达到1.5m/s":
        assert "路线启动后0x220：1.5" in output
        assert "'current_max_fv': 0.65" in output
    if arguments:
        assert "0x40当前速度：-1.5000m/s" in output


def test_inspect_parameters_only_reads(monkeypatch, capsys):
    closed = []
    addresses = []
    connection = SimpleNamespace(close=lambda: closed.append(True))
    monkeypatch.setattr(script.websocket, "create_connection", lambda *_args, **_kwargs: connection)

    def forbidden(*_args, **_kwargs):
        pytest.fail("只读检查不应写参数、启动路线或等待运动")

    for name in ("apply_motion_profile", "write_table_float", "start_route", "wait_until_stopped2",
                 "wait_until_route_idle", "wait_for_emergency_release"):
        monkeypatch.setattr(script, name, forbidden)

    def read_float(_connection, address, **_kwargs):
        addresses.append(address)
        return 0.0 if address == "40" else 1.5

    monkeypatch.setattr(script, "read_float_from_table", read_float)
    monkeypatch.setattr(script, "get_control_state", lambda *_args, **_kwargs: {
        "current_max_fv": 0.8,
    })
    script.main(["--inspect-parameters"])
    assert addresses == ["220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C", "40"]
    output = capsys.readouterr().out
    assert "'current_max_fv': 0.8" in output
    assert "'current_max_bv': '未提供'" in output
    assert "未写参数、未发送路线" in output
    assert closed == [True]


def test_speed_diagnostics_preserve_obstacle_and_route_state(parameter_diagnostic, monkeypatch, capsys):
    controller_state = {
        "collisionwarning": 0, "collision_shutdown_": False, "collision_type": 0,
        "min_obs_slow_down_vel": 0.9, "freedetect": 2.0,
        "nav_model": "TRACKING", "newpathget": False, "pathid": 12,
        "result_index": 7, "currentnodeindex": 0, "currentpathsize": 2,
        "stop_value": 0, "stop_vel_pub": False,
    }
    reads = []

    def get_state(*_args, **_kwargs):
        reads.append(True)
        return controller_state

    monkeypatch.setattr(script, "get_control_state", get_state)
    script.main(["--keep-controller-parameters"])
    output = capsys.readouterr().out
    for field, value in controller_state.items():
        assert f"'{field}': {value!r}" in output
    assert reads == [True]
    assert parameter_diagnostic.writes == []


def test_keep_controller_parameters_still_sends_same_route(monkeypatch, capsys):
    routes = []
    connection = SimpleNamespace(close=lambda: None)
    monkeypatch.setattr(script.websocket, "create_connection", lambda *_args, **_kwargs: connection)
    monkeypatch.setattr(script, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(script, "wait_for_emergency_release", lambda *_args: None)

    def forbidden(*_args, **_kwargs):
        pytest.fail("保留控制器参数时不应写入return参数")

    monkeypatch.setattr(script, "apply_motion_profile", forbidden)
    monkeypatch.setattr(script, "write_table_float", forbidden)
    monkeypatch.setattr(script, "read_float_from_table", lambda *_args, **_kwargs: 1.5)
    monkeypatch.setattr(script, "read_car_pose_from_ws",
                        lambda *_args, **_kwargs: {"x": -6.94693, "y": -0.386347, "yaw": 0.0413902})
    monkeypatch.setattr(script, "read_fork_height", lambda *_args: 0.03)
    monkeypatch.setattr(script, "start_route", lambda _connection, route, **_kwargs: routes.append(route))
    monkeypatch.setattr(script, "get_control_state", lambda *_args, **_kwargs: {})
    monkeypatch.setattr(script, "wait_until_stopped2",
                        lambda _connection, _timeout, **kwargs: kwargs["on_poll"](_connection))
    script.main(["--keep-controller-parameters"])
    assert len(routes) == 1
    assert routes[0][0]["data"] == [2]
    assert routes[0][8]["data"] == [28]
    assert routes[0][9]["data"][:3] == list(script.NODE_28_POSE)
    assert "本次不写return参数" in capsys.readouterr().out


@pytest.fixture
def parameter_diagnostic(monkeypatch):
    state = SimpleNamespace(
        parameters=MotionProfile.from_mapping(script.ROUTE_PARAMETERS["return"]).as_table_values(),
        writes=[], routes=[], closed=False, failed_readback=None,
    )
    connection = SimpleNamespace(close=lambda: setattr(state, "closed", True))
    monkeypatch.setattr(script.websocket, "create_connection", lambda *_args, **_kwargs: connection)
    monkeypatch.setattr(script, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(script, "wait_for_emergency_release", lambda *_args: None)
    monkeypatch.setattr(script, "get_control_state", lambda *_args, **_kwargs: {})
    monkeypatch.setattr(script, "read_car_pose_from_ws",
                        lambda *_args, **_kwargs: {"x": -7, "y": -0.4, "yaw": 0})
    monkeypatch.setattr(script, "read_fork_height", lambda *_args: 0.03)
    monkeypatch.setattr(script, "start_route",
                        lambda _connection, route, **_kwargs: state.routes.append(route))
    monkeypatch.setattr(script, "wait_until_stopped2",
                        lambda _connection, _timeout, **kwargs: kwargs["on_poll"](_connection))

    def read_float(_connection, address, **_kwargs):
        if address in ("40", "20"):
            return 1.5
        if address == state.failed_readback and state.writes:
            return state.parameters[address] + 0.1
        return state.parameters[address]

    def write_float(_connection, address, value):
        state.writes.append((address, value))
        state.parameters[address] = value

    monkeypatch.setattr(script, "read_float_from_table", read_float)
    monkeypatch.setattr(script, "write_table_float", write_float)
    return state


def test_default_skips_all_unchanged_registers(parameter_diagnostic, capsys):
    state = parameter_diagnostic
    state.parameters["224"] += 1e-8
    script.main([])
    assert state.writes == []
    assert len(state.routes) == 1
    output = capsys.readouterr().out
    assert output.count("与配置一致，跳过写入") == 10
    assert "本次实际写入0项参数" in output
    assert state.closed


@pytest.mark.parametrize("address", ["220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C"])
def test_default_only_writes_changed_register(parameter_diagnostic, address):
    state = parameter_diagnostic
    expected = dict(state.parameters)
    state.parameters[address] += 0.2
    script.main([])
    assert state.writes == [(address, expected[address])]
    assert state.parameters == expected
    assert len(state.routes) == 1


@pytest.mark.parametrize("address", ["220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C"])
def test_single_rewrite_preserves_all_parameter_values(parameter_diagnostic, capsys, address):
    state = parameter_diagnostic
    state.parameters[address] += 0.2
    original = dict(state.parameters)
    script.main(["--return", "--rewrite-register", "0x" + address.lower()])
    assert state.writes == [(address, original[address])]
    assert state.parameters == original
    assert len(state.routes) == 1
    assert state.routes[0][0]["data"] == [28]
    assert state.routes[0][8]["data"] == [2]
    assert f"单项重写0x{address}" in capsys.readouterr().out


def test_force_rewrite_all_reproduces_original_write_order(parameter_diagnostic):
    state = parameter_diagnostic
    expected = dict(state.parameters)
    script.main(["--force-rewrite-all"])
    assert state.writes == list(expected.items())
    assert len(state.routes) == 1


@pytest.mark.parametrize("return_arguments", [[], ["--return"]])
def test_write_profile_uses_fixed_writer_with_extra_speed_write(parameter_diagnostic, monkeypatch, return_arguments):
    state = parameter_diagnostic
    expected = dict(state.parameters)
    sleeps = []
    monkeypatch.setattr(fixed_main, "write_table_float", script.write_table_float)
    monkeypatch.setattr(fixed_main, "read_float_from_table", script.read_float_from_table)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", script.wait_for_emergency_release)
    monkeypatch.setattr(fixed_main.time, "sleep",
                        lambda seconds: sleeps.append((seconds, list(state.writes))))
    script.main(return_arguments + ["--write-profile"])
    assert state.writes == list(expected.items()) + [("220", expected["220"])]
    assert sleeps == []
    assert len(state.routes) == 1
    assert state.routes[0][0]["data"] == ([28] if return_arguments else [2])
    assert state.closed


def test_write_profile_readback_failure_prevents_motion(parameter_diagnostic, monkeypatch):
    state = parameter_diagnostic
    state.failed_readback = "220"
    monkeypatch.setattr(fixed_main, "write_table_float", script.write_table_float)
    monkeypatch.setattr(fixed_main, "read_float_from_table", script.read_float_from_table)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", script.wait_for_emergency_release)
    monkeypatch.setattr(fixed_main.time, "sleep", lambda *_: None)
    with pytest.raises(RuntimeError, match="0x220回读不一致"):
        script.main(["--write-profile"])
    assert state.routes == []
    assert state.closed


@pytest.mark.parametrize("name", list(script.ROUTE_PARAMETERS))
def test_write_profile_selects_real_stage_parameters(parameter_diagnostic, monkeypatch, capsys, name):
    state = parameter_diagnostic
    requested = MotionProfile.from_mapping(script.ROUTE_PARAMETERS[name]).as_table_values()
    monkeypatch.setattr(fixed_main, "write_table_float", script.write_table_float)
    monkeypatch.setattr(fixed_main, "read_float_from_table", script.read_float_from_table)
    monkeypatch.setattr(fixed_main, "wait_for_emergency_release", script.wait_for_emergency_release)
    monkeypatch.setattr(fixed_main.time, "sleep", lambda *_: None)
    script.main(["--write-profile", "--profile-name", name, "--no-node-speed"])
    assert state.parameters == requested
    assert state.writes == list(requested.items()) + [("220", requested["220"])]
    assert len(state.routes) == 1
    assert f"本次最大速度设置：{requested['220']:g}m/s" in capsys.readouterr().out


@pytest.mark.parametrize("name", list(script.ROUTE_PARAMETERS))
def test_keep_controller_parameters_can_display_selected_profile(parameter_diagnostic, capsys, name):
    state = parameter_diagnostic
    expected = MotionProfile.from_mapping(script.ROUTE_PARAMETERS[name]).as_table_values()
    state.parameters = dict(expected)
    script.main(["--profile-name", name, "--keep-controller-parameters", "--no-node-speed"])
    assert state.parameters == expected
    assert state.writes == []
    assert len(state.routes) == 1
    output = capsys.readouterr().out
    assert f"本次不写{name}参数" in output
    assert f"本次最大速度设置：{expected['220']:g}m/s" in output


def test_nondefault_profile_requires_fixed_writer_or_keep_mode(parameter_diagnostic):
    with pytest.raises(SystemExit):
        script.main(["--profile-name", "loading_route2"])
    assert parameter_diagnostic.routes == parameter_diagnostic.writes == []


def test_write_profile_dry_run_never_connects(monkeypatch, capsys):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("干运行不得连接车辆"))
    script.main(["--write-profile", "--dry-run"])
    assert "最后单独写0x220" in capsys.readouterr().out


def test_prepare_profile_writes_nine_and_closes_without_motion(parameter_diagnostic, monkeypatch, capsys):
    state = parameter_diagnostic
    expected = dict(state.parameters)
    monkeypatch.setattr(script, "start_route", lambda *_args, **_kwargs: pytest.fail("准备命令不得发路线"))
    monkeypatch.setattr(script, "read_car_pose_from_ws",
                        lambda *_args, **_kwargs: pytest.fail("准备命令不应构造路线"))
    script.main(["--prepare-profile"])
    assert state.writes == [(address, value) for address, value in expected.items() if address != "220"]
    assert state.parameters == expected
    assert state.routes == []
    assert state.closed
    assert "未写0x220、未下发路线" in capsys.readouterr().out


def test_prepare_profile_failure_closes_without_motion(parameter_diagnostic):
    state = parameter_diagnostic
    state.failed_readback = "604"
    with pytest.raises(RuntimeError, match="准备参数回读不一致"):
        script.main(["--prepare-profile"])
    assert state.routes == []
    assert state.closed


def test_prepare_profile_dry_run_never_connects(monkeypatch):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("干运行不得连接车辆"))
    script.main(["--prepare-profile", "--dry-run"])


@pytest.mark.parametrize("arguments", [[], ["--return"]])
def test_round_trips_alternate_with_one_write_and_connection(
    parameter_diagnostic, monkeypatch, capsys, arguments,
):
    state = parameter_diagnostic
    connections = []
    closures = []
    connection = SimpleNamespace(close=lambda: closures.append(True))
    events = []
    poses = [
        {"x": float(index), "y": index / 10, "yaw": index / 100}
        for index in range(8)
    ]
    pose_values = iter(poses)
    peaks = iter([1.0, -1.0, 1.5, -1.5])
    read_float = script.read_float_from_table

    def connect(*_args, **_kwargs):
        connections.append(connection)
        return connection

    def start_route(actual_connection, route, **kwargs):
        assert actual_connection is connection
        assert kwargs == {"pause_on_emergency": True, "use_table_state": True}
        assert state.writes == list(state.parameters.items())
        events.append("start")
        state.routes.append(route)

    def wait_for_route(actual_connection, _timeout, **kwargs):
        assert actual_connection is connection
        assert kwargs["pause_on_emergency"] and kwargs["route_started"]
        kwargs["on_poll"](actual_connection)
        events.append("stop")

    monkeypatch.setattr(script.websocket, "create_connection", connect)
    monkeypatch.setattr(script, "read_car_pose_from_ws", lambda *_args, **_kwargs: next(pose_values))
    monkeypatch.setattr(script, "start_route", start_route)
    monkeypatch.setattr(script, "wait_until_stopped2", wait_for_route)
    monkeypatch.setattr(script, "read_float_from_table", lambda actual_connection, address, **kwargs:
                        next(peaks) if address == "40" else read_float(actual_connection, address, **kwargs))

    script.main(arguments + ["--force-rewrite-all", "--round-trips", "2"])

    assert connections == [connection]
    assert closures == [True]
    assert events == ["start", "stop"] * 4
    assert state.writes == list(state.parameters.items())
    pairs = [(28, 2), (2, 28)] if arguments else [(2, 28), (28, 2)]
    for leg_index, route in enumerate(state.routes):
        start_id, target_id = pairs[leg_index % 2]
        assert route[0]["data"] == [start_id]
        assert route[8]["data"] == [target_id]
        pose = poses[leg_index * 2]
        assert route[1]["data"][:3] == [pose["x"], pose["y"], pose["yaw"]]
        expected_target = list(script.NODE_28_POSE if target_id == 28 else script.NODE_2_POSE)
        assert route[9]["data"][:3] == expected_target
    output = capsys.readouterr().out
    assert output.count("速度统计：1次有效采样") == 4
    summary = output.split("连续往返速度汇总")[-1]
    for leg_index, peak in enumerate([1.0, 1.0, 1.5, 1.5], start=1):
        start_id, target_id = pairs[(leg_index - 1) % 2]
        assert f"第{leg_index}程 {start_id}->{target_id}：最高速度={peak:.4f}m/s" in summary


def test_round_trips_fixed_profile_written_once(parameter_diagnostic, monkeypatch):
    calls = []

    def write_profile(connection, name):
        calls.append(name)
        parameters = dict(parameter_diagnostic.parameters)
        return {
            "requested": parameters, "readback": parameters,
            "full_write_order": list(parameters),
            "speed_refresh": {"address": "220", "requested": parameters["220"],
                              "readback": parameters["220"]},
            "preparation_duration_s": 0.0,
        }

    monkeypatch.setattr(fixed_main, "_profile", write_profile)
    script.main(["--write-profile", "--round-trips", "2"])
    assert calls == ["return"]
    assert len(parameter_diagnostic.routes) == 4
    assert parameter_diagnostic.closed


def test_round_trips_route_failure_aborts_remaining_legs(parameter_diagnostic, monkeypatch):
    def wait_for_route(*_args, **_kwargs):
        raise RuntimeError("模拟路线失败")

    monkeypatch.setattr(script, "wait_until_stopped2", wait_for_route)
    with pytest.raises(RuntimeError, match="模拟路线失败"):
        script.main(["--keep-controller-parameters", "--round-trips", "2"])
    assert len(parameter_diagnostic.routes) == 1
    assert parameter_diagnostic.closed
    assert parameter_diagnostic.writes == []


@pytest.mark.parametrize("arguments,first_pair", [([], "2->28"), (["--return"], "28->2")])
def test_round_trips_dry_run_never_connects(monkeypatch, capsys, arguments, first_pair):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("干运行不得连接车辆"))
    script.main(arguments + ["--round-trips", "2", "--dry-run"])
    output = capsys.readouterr().out
    assert "共4程；参数仅开始写一次，不换连接" in output
    assert f"第1程：{first_pair}" in output
    assert "第4程：" in output


@pytest.mark.parametrize("arguments", [
    ["--round-trips", "-1"], ["--round-trips", "6"], ["--round-trips", "1.5"],
    ["--round-trips", "1", "--inspect-parameters"],
    ["--round-trips", "1", "--prepare-profile"],
])
def test_invalid_round_trips_never_connect(monkeypatch, arguments):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("无效选项不得连接车辆"))
    with pytest.raises(SystemExit):
        script.main(arguments)


def test_selected_parameters_are_written_in_one_table_packet(parameter_diagnostic, monkeypatch, capsys):
    state = parameter_diagnostic
    batches = []

    def batch_set(_connection, writes):
        batches.append(writes)
        for write in writes:
            state.parameters[write["address"]] = write["data"][0]

    monkeypatch.setattr(script, "table_set", batch_set)
    script.main(["--write-parameters", "220=1.0", "224=0.6", "--no-node-speed"])

    assert state.writes == []
    assert len(batches) == 1
    assert batches[0] == [
        {"address": "220", "len": 4, "type": "float", "cmd": "write", "data": [1.0]},
        {"address": "224", "len": 4, "type": "float", "cmd": "write", "data": [0.6]},
    ]
    assert len(state.routes) == 1
    output = capsys.readouterr().out
    assert "一个TABLE报文只写入2项" in output
    assert "本次最大速度设置：1m/s" in output


def test_selected_parameter_readback_mismatch_prevents_motion(parameter_diagnostic, monkeypatch):
    state = parameter_diagnostic

    def batch_set(_connection, writes):
        state.writes.append(("batch", len(writes)))
        for write in writes:
            state.parameters[write["address"]] = write["data"][0]

    monkeypatch.setattr(script, "table_set", batch_set)
    state.failed_readback = "224"
    with pytest.raises(RuntimeError, match="回读不一致"):
        script.main(["--write-parameters", "220=1.0", "224=0.6", "--no-node-speed"])
    assert state.routes == []


@pytest.mark.parametrize("arguments", [[], ["--rewrite-register", "220"], ["--force-rewrite-all"]])
def test_parameter_readback_mismatch_prevents_motion(parameter_diagnostic, arguments):
    state = parameter_diagnostic
    state.failed_readback = "220"
    if not arguments:
        state.parameters["220"] += 0.2
    with pytest.raises(RuntimeError, match="回读不一致"):
        script.main(arguments)
    assert state.routes == []
    assert state.closed


@pytest.mark.parametrize("arguments", [[], ["--rewrite-register", "220"]])
def test_nonfinite_parameter_prevents_writes_and_motion(parameter_diagnostic, arguments):
    state = parameter_diagnostic
    state.parameters["220"] = float("nan")
    with pytest.raises(RuntimeError, match="不是有限值"):
        script.main(arguments)
    assert state.writes == state.routes == []
    assert state.closed


def test_parameter_modes_are_mutually_exclusive(parameter_diagnostic):
    with pytest.raises(SystemExit):
        script.main(["--keep-controller-parameters", "--rewrite-register", "220"])
    assert parameter_diagnostic.writes == parameter_diagnostic.routes == []


def test_route_wait_polls_speed_until_completion(monkeypatch):
    states = iter([1, 1, 0])
    samples = []
    monkeypatch.setattr(route_control, "read_table_u8", lambda *_args: next(states))
    monkeypatch.setattr(route_control, "_read_route_deviation", lambda *_args: 0)
    monkeypatch.setattr(route_control, "_poll_route_status_for_deviation", lambda *_args: None)
    monkeypatch.setattr(route_control, "_check_route_stop_status", lambda *_args: None)
    monkeypatch.setattr(route_control.time, "sleep", lambda *_args: None)
    route_control.wait_until_stopped2(
        "offline", timeout=1.0, route_started=True, on_poll=samples.append,
    )
    assert samples == ["offline"] * 3


def test_node_speed_preserves_route_and_precedes_each_commit():
    route = script.build_route([
        (28, (1.4, -0.46, -0.03), 0), (2, (-6.94, -0.38, 0.04), 0),
    ], fork_height=0.137, verbose=False)
    original = json.loads(json.dumps(route))
    experiment = script.add_node_speed(route, 1.5)
    assert route == original
    assert [row for row in experiment if row["address"] != "2f0"] == route
    assert len(experiment) == len(route) + 2
    commits = [index for index, row in enumerate(experiment) if row["address"] == "251"]
    assert len(commits) == 2
    for index in commits:
        assert experiment[index - 1] == {
            "address": "2f0", "len": 4, "type": "float", "data": [1.5],
        }


@pytest.mark.parametrize("arguments", [
    ["--node-speed", "0"], ["--node-speed", "-1"],
    ["--node-speed", "nan"], ["--node-speed", "inf"],
    ["--node-speed", "1.5", "--inspect-parameters"],
    ["--node-speed", "1.5", "--prepare-profile"],
])
def test_invalid_node_speed_options_never_connect(monkeypatch, arguments):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("无效选项不得连接车辆"))
    with pytest.raises(SystemExit) as exc:
        script.main(arguments)
    assert exc.value.code == 2


def test_node_speed_dry_run_prints_route_without_connection(monkeypatch, capsys):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_args, **_kwargs: pytest.fail("干运行不得连接车辆"))
    script.main(["--return", "--force-rewrite-all", "--round-trips", "2",
                 "--node-speed", "1.5", "--dry-run"])
    output = capsys.readouterr().out
    preview, _ = json.JSONDecoder().raw_decode(output[output.index('{\n'):])
    writes = preview["writes"]
    assert [row["data"][0] for row in writes if row["address"] == "24c"] == [28, 2]
    assert len([row for row in writes if row["address"] == "2f0"]) == 2
    assert "起点使用示例坐标" in output
    assert "共4程；参数仅开始写一次，不换连接" in output


@pytest.mark.parametrize("reverse", [False, True])
def test_node_speed_is_sent_each_leg_with_separate_feedback(
    parameter_diagnostic, monkeypatch, capsys, reverse,
):
    state = parameter_diagnostic
    read_float = script.read_float_from_table
    monkeypatch.setattr(script, "read_float_from_table", lambda ws, address, **kwargs:
                        -1.42 if address == "20" else read_float(ws, address, **kwargs))
    arguments = ["--force-rewrite-all", "--round-trips", "2", "--node-speed", "1.5"]
    script.main(arguments + (["--return"] if reverse else []))
    assert state.writes == list(state.parameters.items())
    assert len(state.routes) == 4
    for index, route in enumerate(state.routes):
        ids = [row["data"][0] for row in route if row["address"] == "24c"]
        assert ids == ([28, 2] if reverse != bool(index % 2) else [2, 28])
        commits = [i for i, row in enumerate(route) if row["address"] == "251"]
        assert len(commits) == 2
        for i in commits:
            assert route[i - 1]["address"] == "2f0"
            assert route[i - 1]["data"] == [1.5]
    output = capsys.readouterr().out
    assert output.count("0x20反馈统计：1次有效采样，最高速度=1.4200m/s") == 4
    assert output.count("速度统计：1次有效采样，最高速度=1.5000m/s") == 4
    assert state.closed


@pytest.mark.parametrize("mode", [
    ["--keep-controller-parameters"], ["--rewrite-register", "224"],
    ["--write-parameters", "224=0.65"],
])
def test_node_speed_checks_finite_controller_limit_before_writes(parameter_diagnostic, mode):
    state = parameter_diagnostic
    state.parameters["220"] = float("nan")
    with pytest.raises(RuntimeError, match="不是有限值"):
        script.main(mode + ["--node-speed", "1.5"])
    assert state.writes == state.routes == []
    assert state.closed


def test_missing_feedback_does_not_borrow_control_speed(parameter_diagnostic, monkeypatch, capsys):
    read_float = script.read_float_from_table

    def read(ws, address, **kwargs):
        if address == "20":
            raise TimeoutError("feedback unavailable")
        return read_float(ws, address, **kwargs)

    monkeypatch.setattr(script, "read_float_from_table", read)
    script.main(["--node-speed", "1.5"])
    output = capsys.readouterr().out
    assert "0x20反馈统计：0次有效采样，无有效采样；读取失败1次" in output
    assert "速度统计：1次有效采样，最高速度=1.5000m/s" in output


def test_rejected_node_speed_route_never_starts_or_retries(parameter_diagnostic, monkeypatch):
    writes = []

    def table_set(_connection, rows):
        writes.append(rows)
        raise RuntimeError("TABLE拒绝2F0")

    monkeypatch.setattr(script, "start_route", route_control.start_route)
    monkeypatch.setattr(route_control, "wait_until_route_idle", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(route_control, "wait_for_emergency_release", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(route_control, "table_set", table_set)
    with pytest.raises(RuntimeError, match="TABLE拒绝2F0"):
        script.main(["--node-speed", "1.5", "--round-trips", "2"])
    assert len(writes) == 1
    assert any(row["address"] == "2f0" for row in writes[0])
    assert not any(row["address"] == "250" for row in writes[0])
    assert parameter_diagnostic.closed


@pytest.mark.parametrize("changed_limit", [1.0, float("nan"), TimeoutError("read failed")])
def test_speed_limit_changed_after_parameter_preparation_prevents_route(
    parameter_diagnostic, monkeypatch, changed_limit,
):
    original_read = script.read_float_from_table
    route_ready = False

    def pose(*_args, **_kwargs):
        nonlocal route_ready
        route_ready = True
        return {"x": 0, "y": 0, "yaw": 0}

    def read(ws, address, **kwargs):
        if route_ready and address == "220":
            if isinstance(changed_limit, Exception):
                raise changed_limit
            return changed_limit
        return original_read(ws, address, **kwargs)

    monkeypatch.setattr(script, "read_car_pose_from_ws", pose)
    monkeypatch.setattr(script, "read_float_from_table", read)
    with pytest.raises(RuntimeError, match="不发送本程路线"):
        script.main(["--force-rewrite-all", "--node-speed", "1.5"])
    assert parameter_diagnostic.routes == []
    assert parameter_diagnostic.closed


@pytest.mark.parametrize("arguments,expected", [
    (["--force-rewrite-all"], "本次写入已收到成功回执并通过参数回读核对"),
    (["--keep-controller-parameters"], "本次沿用控制器已有值，未写入0x220"),
    ([], "本次沿用控制器已有值，未写入0x220"),
])
def test_speed_write_status_distinguishes_retained_value(parameter_diagnostic, capsys, arguments, expected):
    script.main(arguments)
    output = capsys.readouterr().out
    assert expected in output
    assert "本程0x220核验汇总：一致3次、不一致0次、读取失败0次" in output


def test_speed_limit_drift_in_motion_is_reported_without_rewrite(parameter_diagnostic, monkeypatch, capsys):
    state = parameter_diagnostic

    def wait(_connection, _timeout, **kwargs):
        state.parameters["220"] = 1.0
        kwargs["on_poll"](_connection)

    monkeypatch.setattr(script, "wait_until_stopped2", wait)
    script.main(["--keep-controller-parameters", "--round-trips", "0"])
    assert state.writes == []
    assert len(state.routes) == 1
    output = capsys.readouterr().out
    assert "本程0x220核验汇总：一致1次、不一致2次、读取失败0次" in output
    assert "路线启动后0x220核验：目标=1.5，回读=1" in output


@pytest.mark.parametrize("speed", [1.4947, 1.4999, 1.4978, 1.4983, -1.4947])
def test_user_speed_peaks_are_reported_as_close_to_target(speed):
    result = script.speed_sample_summary([0.2, speed, 0.0], 1.5)
    assert "目标±0.01m/s内1/3次；采样到接近目标" in result


def test_speed_summary_reports_missing_below_target_and_overspeed():
    assert "无法判断" in script.speed_sample_summary([], 1.5)
    assert "未采样到接近目标" in script.speed_sample_summary([1.0], 1.5)
    assert "采样峰值超过目标容差" in script.speed_sample_summary([1.6], 1.5)


def test_lower_node_speed_is_used_for_motion_comparison(parameter_diagnostic, monkeypatch, capsys):
    original_read = script.read_float_from_table
    monkeypatch.setattr(script, "read_float_from_table", lambda ws, address, **kwargs:
                        0.999 if address in ("40", "20") else original_read(ws, address, **kwargs))
    script.main(["--node-speed", "1.0", "--round-trips", "1"])
    output = capsys.readouterr().out
    assert "速度采样对比目标：1m/s" in output
    assert "参数与速度核验汇总" in output
    assert "0x20反馈：最高=0.9990m/s" in output
    assert "全局最大速度0x220：本次沿用" in output


@pytest.mark.parametrize("configured_speed", [1.0, 1.5])
def test_configured_node_speed_is_written_each_leg_without_cli_override(
    parameter_diagnostic, monkeypatch, capsys, configured_speed,
):
    state = parameter_diagnostic
    monkeypatch.setitem(script.ROUTE_PARAMETERS["return"], "节点速度", configured_speed)
    script.main(["--force-rewrite-all", "--round-trips", "1"])
    assert len(state.routes) == 2
    assert state.writes == list(state.parameters.items())  # 仍只有原有十项全局参数。
    assert len(state.writes) == 10
    for route in state.routes:
        commits = [i for i, row in enumerate(route) if row["address"] == "251"]
        assert len(commits) == 2
        for i in commits:
            assert route[i - 1] == {
                "address": "2f0", "len": 4, "type": "float", "data": [configured_speed],
            }
    assert "节点速度来源：配置 fixed_config.ROUTE_PARAMETERS" in capsys.readouterr().out


def test_cli_overrides_config_without_changing_it(parameter_diagnostic, monkeypatch, capsys):
    monkeypatch.setitem(script.ROUTE_PARAMETERS["return"], "节点速度", 1.5)
    script.main(["--node-speed", "1.0"])
    route = parameter_diagnostic.routes[0]
    assert [row["data"] for row in route if row["address"] == "2f0"] == [[1.0], [1.0]]
    assert script.ROUTE_PARAMETERS["return"]["节点速度"] == 1.5
    assert "节点速度来源：命令行 --node-speed" in capsys.readouterr().out


def test_no_node_speed_sends_original_route_without_changing_config(parameter_diagnostic, capsys):
    configured_speed = script.ROUTE_PARAMETERS["return"]["节点速度"]
    script.main(["--no-node-speed", "--round-trips", "1"])
    for route in parameter_diagnostic.routes:
        assert len(route) == 14
        assert not any(row["address"] == "2f0" for row in route)
    assert script.ROUTE_PARAMETERS["return"]["节点速度"] == configured_speed
    assert "本次不向节点写入2F0" in capsys.readouterr().out


def test_none_config_disables_node_speed(parameter_diagnostic, monkeypatch):
    monkeypatch.setitem(script.ROUTE_PARAMETERS["return"], "节点速度", None)
    script.main([])
    assert not any(row["address"] == "2f0" for row in parameter_diagnostic.routes[0])


def test_missing_config_disables_node_speed(parameter_diagnostic, monkeypatch):
    monkeypatch.delitem(script.ROUTE_PARAMETERS["return"], "节点速度")
    script.main([])
    assert not any(row["address"] == "2f0" for row in parameter_diagnostic.routes[0])


@pytest.mark.parametrize("configured_speed", [0, -1, float("nan"), float("inf"), True, "invalid"])
def test_invalid_node_speed_config_never_connects(monkeypatch, configured_speed):
    monkeypatch.setitem(script.ROUTE_PARAMETERS["return"], "节点速度", configured_speed)
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_a, **_k: pytest.fail("无效节点速度配置不得连接车辆"))
    with pytest.raises(SystemExit) as exc:
        script.main([])
    assert exc.value.code == 2


def test_node_speed_cli_options_are_mutually_exclusive(monkeypatch):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_a, **_k: pytest.fail("冲突选项不得连接车辆"))
    with pytest.raises(SystemExit):
        script.main(["--node-speed", "1.0", "--no-node-speed"])


def test_config_dry_run_generates_node_speed_packet_without_connection(monkeypatch, capsys):
    monkeypatch.setattr(script.websocket, "create_connection",
                        lambda *_a, **_k: pytest.fail("干运行不得连接车辆"))
    script.main(["--round-trips", "1", "--dry-run"])
    output = capsys.readouterr().out
    packet, _ = json.JSONDecoder().raw_decode(output[output.index('{\n'):])
    assert [row["data"] for row in packet["writes"] if row["address"] == "2f0"] == [[1.5], [1.5]]
    assert "节点速度来源：配置" in output


@pytest.mark.parametrize("reverse", [False, True])
def test_each_leg_timer_includes_start_and_excludes_preparation_and_post_reads(
    parameter_diagnostic, monkeypatch, capsys, reverse,
):
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(script.time, "monotonic", lambda: clock.now)
    write_float = script.write_table_float

    def write(ws, address, value):
        clock.now += 3.0  # 参数准备不应计入。
        write_float(ws, address, value)

    def read_pose(*_args, **_kwargs):
        clock.now += 50.0  # 起点读取和结束位姿回读不应计入。
        return {"x": 0, "y": 0, "yaw": 0}

    start_delays = iter([2.0, 3.0])
    travel_delays = iter([8.0, 11.0])

    def start(_ws, route, **_kwargs):
        parameter_diagnostic.routes.append(route)
        clock.now += next(start_delays)

    def wait(ws, _timeout, **kwargs):
        clock.now += next(travel_delays)
        kwargs["on_poll"](ws)

    monkeypatch.setattr(script, "write_table_float", write)
    monkeypatch.setattr(script, "read_car_pose_from_ws", read_pose)
    monkeypatch.setattr(script, "start_route", start)
    monkeypatch.setattr(script, "wait_until_stopped2", wait)
    script.main(["--force-rewrite-all", "--round-trips", "1"] + (["--return"] if reverse else []))
    output = capsys.readouterr().out
    pairs = ["28->2", "2->28"] if reverse else ["2->28", "28->2"]
    assert f"{pairs[0]}路线用时=10.000s" in output
    assert f"{pairs[1]}路线用时=14.000s" in output
    summary = output.split("连续往返速度汇总")[-1]
    assert f"第1程 {pairs[0]}：最高速度=1.5000m/s；用时=10.000s" in summary
    assert f"第2程 {pairs[1]}：最高速度=1.5000m/s；用时=14.000s" in summary
    assert "已完成各程用时合计=24.000s" in output
    assert parameter_diagnostic.closed


@pytest.mark.parametrize("phase,error", [
    ("start_route", RuntimeError("启动失败")),
    ("wait_until_stopped2", TimeoutError("路线超时")),
    ("wait_until_stopped2", KeyboardInterrupt()),
])
def test_failed_route_reports_elapsed_without_completion_time(
    parameter_diagnostic, monkeypatch, capsys, phase, error,
):
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(script.time, "monotonic", lambda: clock.now)

    def fail(*_args, **_kwargs):
        clock.now += 7.25
        raise error

    monkeypatch.setattr(script, phase, fail)
    with pytest.raises(type(error)):
        script.main([])
    output = capsys.readouterr().out
    assert "已用时=7.250s；不计为完成用时" in output
    assert "2->28路线用时=" not in output
    assert parameter_diagnostic.closed
