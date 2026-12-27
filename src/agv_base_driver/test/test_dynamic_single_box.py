import json

import pytest

from agv_base_driver.FirstAutoTestV8.transport.map_client import MapClient
from agv_base_driver.FirstAutoTestV8.workflows.dynamic_single_box import (
    DynamicMapBatchWorkflow, DynamicSingleBoxState, DynamicSingleBoxWorkflow,
)


class FakeWebSocket:
    def __init__(self, replies):
        self.replies = list(replies)
        self.sent = []

    def send(self, payload):
        self.sent.append(json.loads(payload))

    def recv(self):
        if not self.replies:
            raise AssertionError("fake websocket response queue exhausted")
        return json.dumps(self.replies.pop(0))

    def settimeout(self, _timeout):
        return None


def test_map_client_uses_documented_payloads():
    ws = FakeWebSocket([
        {"cmd": "getAllMaps_result", "code": 0, "data": ["global"]},
        {"cmd": "getMapDataRedis_result", "code": 0, "data": {"name": "global"}},
        {"cmd": "buildAMap_result", "code": 0},
        {"cmd": "saveBuildMap_result", "code": 0},
        {"cmd": "getMapData_result", "code": 0, "data": {"mapName": "tmp"}},
        {"cmd": "endCreateMap_result", "code": 0},
        {"cmd": "mapSwitching_result", "code": 0},
        {"cmd": "initPos_result", "code": 0},
        {"cmd": "delMap_result", "code": 0},
    ])
    client = MapClient(ws, timeout=0.1)
    assert client.get_all_maps() == ["global"]
    assert client.get_current_map()["name"] == "global"
    client.start_mapping()
    client.save_mapping_map("tmp", "1")
    assert client.get_map_data("tmp")["data"]["mapName"] == "tmp"
    client.end_mapping()
    client.switch_map_fast("tmp", (0, 0, 0))
    client.init_position("tmp", (0, 0, 0))
    client.delete_map("tmp")
    assert ws.sent == [
        {"cmd": "getAllMaps"},
        {"cmd": "getMapDataRedis"},
        {"cmd": "buildAMap"},
        {"cmd": "saveBuildMap", "mapName": "tmp", "floor": "1"},
        {"cmd": "getMapData", "mapName": "tmp"},
        {"cmd": "endCreateMap"},
        {"cmd": "mapSwitching", "data": {"mapName": "tmp", "x": 0.0, "y": 0.0, "t": 0.0}},
        {"cmd": "initPos", "data": {"mapName": "tmp", "x": 0.0, "y": 0.0, "t": 0.0}},
        {"cmd": "delMap", "data": "tmp"},
    ]


class FakeMapClient:
    def __init__(self):
        self.calls = []
        self.current = "global"

    def get_all_maps(self):
        return ["global"]

    def get_current_map(self):
        return {"name": self.current}

    def start_mapping(self):
        self.calls.append("buildAMap")

    def save_mapping_map(self, name, floor):
        self.calls.append(("saveBuildMap", name, floor))

    def get_map_data(self, name):
        self.calls.append(("getMapData", name))
        return {"data": {"mapName": name}}

    def end_mapping(self):
        self.calls.append("endCreateMap")

    def switch_map_fast(self, name, pose):
        self.calls.append(("mapSwitching", name, tuple(pose)))
        self.current = name

    def init_position(self, name, pose):
        self.calls.append(("initPos", name, tuple(pose)))

    def delete_map(self, name):
        self.calls.append(("delMap", name))


class MappingStatusSocket:
    def __init__(self, statuses):
        self.statuses = list(statuses)
        self.sent = []
        self.replies = []

    def send(self, payload):
        request = json.loads(payload)
        self.sent.append(request)
        if request.get("cmd") == "getAgvStatus":
            self.replies.append({
                "cmd": "agvStatus_result",
                "data": self.statuses.pop(0) if self.statuses else {
                    "inbuildmap": True, "errorcode": [], "errcode": 0,
                },
            })

    def recv(self):
        if not self.replies:
            raise AssertionError("status response queue exhausted")
        return json.dumps(self.replies.pop(0))

    def settimeout(self, _timeout):
        return None


def _machine(fake):
    return DynamicSingleBoxWorkflow(
        object(), map_client=fake,
        config={"dynamic_single_box": {
            "temp_map_prefix": "tmp",
            "localization_stable_samples": 1,
            "localization_timeout_s": 0.1,
        }},
        sleep=lambda _seconds: None,
    )


def test_dynamic_workflow_save_switch_restore_delete_order():
    fake = FakeMapClient()
    machine = _machine(fake)
    phases = []
    result = machine.run(
        global_start_pose=(1.0, 2.0, 0.5),
        mapping_route_in=[(1, (1, 2, 0), 0)],
        mapping_route_out=[(2, (1, 2, 0), 0)],
        execute_route=lambda _points, phase: phases.append(phase),
        scan_carriage=lambda: object(),
        execute_box=lambda _scan, _context: None,
        recorder=None,
    )
    assert result.state == DynamicSingleBoxState.COMPLETED
    assert phases == ["mapping_route_in", "mapping_route_out"]
    names = [call[0] if isinstance(call, tuple) else call for call in fake.calls]
    assert names.index("saveBuildMap") < names.index("getMapData") < names.index("endCreateMap")
    assert ("mapSwitching", "global", (1.0, 2.0, 0.5)) in fake.calls
    assert any(call[0] == "delMap" for call in fake.calls if isinstance(call, tuple))


def test_start_mapping_waits_until_controller_reports_build_mode():
    fake_map = FakeMapClient()
    ws = MappingStatusSocket([
        {"inbuildmap": False, "errorcode": [], "errcode": 0},
        {"inbuildmap": True, "errorcode": [], "errcode": 0},
    ])
    machine = DynamicSingleBoxWorkflow(
        ws, map_client=fake_map,
        config={"dynamic_single_box": {"mapping_start_timeout_s": 0.1}},
        sleep=lambda _seconds: None,
    )
    machine.start_mapping()
    assert machine.context.state == DynamicSingleBoxState.MAPPING_STARTED
    assert [item["cmd"] for item in ws.sent] == ["getAgvStatus", "getAgvStatus"]


def test_start_mapping_rejects_error_even_when_build_mode_is_true():
    fake_map = FakeMapClient()
    ws = MappingStatusSocket([
        {"inbuildmap": True, "errorcode": [60001, 10060], "errcode": 10060},
    ])
    machine = DynamicSingleBoxWorkflow(
        ws, map_client=fake_map,
        config={"dynamic_single_box": {"mapping_start_timeout_s": 0.1}},
        sleep=lambda _seconds: None,
    )
    with pytest.raises(RuntimeError, match="10060"):
        machine.start_mapping()


def test_mapping_preflight_does_not_clear_idle_controller(monkeypatch):
    class IdleControllerSocket:
        def __init__(self):
            self.sent = []
            self.replies = []

        def send(self, payload):
            request = json.loads(payload)
            self.sent.append(request)
            if request.get("cmd") == "getControlState":
                self.replies.append({
                    "cmd": "controlState_result",
                    "data": {
                        "action_exist": False, "c_action_exist": False,
                        "currentpathsize": 0, "nav_model": "FREE", "result": -2,
                    },
                })
            elif request.get("cmd") == "getAgvStatus":
                self.replies.append({
                    "cmd": "agvStatus_result",
                    "data": {
                        "errorcode": [60001, 10060], "errcode": 10060,
                        "movement": 0, "issoftpause": False, "wheellock": False,
                    },
                })

        def recv(self):
            return json.dumps(self.replies.pop(0))

        def settimeout(self, _timeout):
            return None

    from agv_base_driver.FirstAutoTestV8.workflows import mapping_wall

    ws = IdleControllerSocket()
    monkeypatch.setattr(mapping_wall, "send_zero_velocity", lambda _config: None)
    machine = DynamicSingleBoxWorkflow(
        ws, map_client=FakeMapClient(),
        config={"dynamic_single_box": {
            "mapping_preflight_timeout_s": 0.1,
            "mapping_preflight_stable_samples": 1,
        }},
        sleep=lambda _seconds: None,
    )
    machine.mapping_preflight()
    assert not any(item.get("cmd") == "clearTask" for item in ws.sent)
    assert machine._allow_stale_route_timeout is True


def test_dynamic_workflow_failure_restores_global_and_keeps_temp_map():
    fake = FakeMapClient()
    machine = _machine(fake)
    with pytest.raises(RuntimeError, match="box failed"):
        machine.run(
            global_start_pose=(1, 2, 0.5),
            mapping_route_in=[(1, (1, 2, 0), 0)],
            mapping_route_out=[(2, (1, 2, 0), 0)],
            execute_route=lambda _points, _phase: None,
            scan_carriage=lambda: object(),
            execute_box=lambda _scan, _context: (_ for _ in ()).throw(RuntimeError("box failed")),
        )
    assert machine.context.state == DynamicSingleBoxState.FAILED
    assert fake.current == "global"
    assert not any(call[0] == "delMap" for call in fake.calls if isinstance(call, tuple))


def test_batch_wall_mapping_and_six_box_lifecycle_is_shared():
    fake = FakeMapClient()
    machine = DynamicMapBatchWorkflow(
        object(), map_client=fake,
        config={"dynamic_single_box": {
            "temp_map_prefix": "batch",
            "mapping_control_mode": "wall_distance",
            "localization_stable_samples": 1,
            "localization_timeout_s": 0.1,
        }},
        sleep=lambda _seconds: None,
    )
    mapping_calls = []
    machine.create_map(
        global_start_pose=(1.0, 2.0, 0.5),
        execute_forward=lambda points, phase: mapping_calls.append(("forward", points, phase)),
        execute_backward=lambda points, phase: mapping_calls.append(("backward", points, phase)),
    )
    assert [item[2] for item in mapping_calls] == [
        "mapping_s_to_a", "mapping_a_to_c", "mapping_c_to_s",
    ]
    assert all(item[1] == [] for item in mapping_calls)
    assert machine.context.state == DynamicSingleBoxState.MAP_SAVED

    machine.switch_map()
    scan_calls = []
    execute_calls = []
    machine.run_six(
        scan_carriage=lambda: scan_calls.append("scan") or object(),
        execute_six=lambda scan, _context: execute_calls.append(scan),
    )
    assert scan_calls == ["scan"]
    assert len(execute_calls) == 1
    assert machine.context.boxes_completed == 6
    assert machine.context.state == DynamicSingleBoxState.BOX_EXITED

    machine.switch_to_global()
    machine.delete_temp_map()
    assert machine.context.state == DynamicSingleBoxState.TEMP_MAP_DELETED
    assert ("delMap", machine.context.temp_map_name) in fake.calls
