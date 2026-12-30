"""Offline tests for six-box resume (pickup/place, start_box 1..6, and last-scan cache)."""
import math
from types import SimpleNamespace
import pytest

from FirstAutoTestV8.config import CONFIG
from FirstAutoTestV8.core.configuration import turnaround_pickup_pose
from FirstAutoTestV8.core.door_zone import DoorZone
from FirstAutoTestV8.core.manual_recovery import RecoveryCancelled
from FirstAutoTestV8.core.models import BoxTask
from FirstAutoTestV8.core.resume_state import (
    load_last_scan,
    prompt_scan_or_reuse,
    prompt_start_plan,
    save_last_scan,
)
from FirstAutoTestV8.workflows import turnaround


def _make_tasks():
    tasks = []
    for i in range(1, 7):
        x = 14.0 - (i - 1) * 0.5
        y = 0.7 if i % 2 else -0.3
        tasks.append(
            BoxTask(
                box_index=i,
                point_16=(x - 4.0, y, -math.pi),
                point_17=(x - 2.0, y, -math.pi),
                point_18=(x - 0.6, y, -math.pi),
                point_20=(x, y, -math.pi),
            )
        )
    return tasks


def _run_mocked_turnaround(monkeypatch, *, start_box=1, start_stage="pickup", initial_pose=(4.0, 0.0, 0.0)):
    monkeypatch.setitem(CONFIG, "door_speed", {"enabled": False})
    monkeypatch.setitem(CONFIG, "laser_switch_at_dynamic_point2", False)
    tasks = _make_tasks()
    dispatched = []
    rotations = []
    handshakes = []
    last_pose = [initial_pose]

    valid_status = {
        "statuCode": 6,
        "pos": {"mapname": "test_map", "x": initial_pose[0], "y": initial_pose[1], "theta": initial_pose[2]},
        "movement": 0,
        "issoftpause": False,
        "emgstop": False,
        "wheellock": False,
        "errorcode": [],
        "errcode": 0,
        "motorcode": [0] * 8,
    }
    monkeypatch.setattr(turnaround, "get_agv_status", lambda ws, timeout=0.5: valid_status)
    monkeypatch.setattr(turnaround, "_wait_for_turnaround_stop", lambda *a, **k: None)
    monkeypatch.setattr(turnaround, "_read_actual_pose", lambda *a, **k: last_pose[0])
    monkeypatch.setattr(turnaround, "set_fixed_loading_route1_parameters", lambda ws: None)
    monkeypatch.setattr(turnaround, "set_fixed_loading_route2_parameters", lambda ws: None)
    monkeypatch.setattr(turnaround, "set_fixed_return_parameters", lambda ws: None)
    monkeypatch.setattr(turnaround, "set_fixed_final_return_parameters", lambda ws: None)
    monkeypatch.setattr(turnaround, "_wait_fork_with_manual_recovery", lambda *a, **k: None)
    monkeypatch.setattr(turnaround, "_wait_handshake_ok", lambda box, **k: handshakes.append(box))
    monkeypatch.setattr(turnaround, "_rotate", lambda wf, ws, rec, box, phase, **k: rotations.append((box, phase)))
    monkeypatch.setattr(turnaround.fork_motion, "confirm_parked", lambda *a, **k: None)
    monkeypatch.setattr(turnaround.fork_motion, "read_height", lambda *a, **k: 0.08)
    monkeypatch.setattr(turnaround.fork_motion, "read_status", lambda *a, **k: valid_status)
    monkeypatch.setattr(turnaround.fork_motion, "read_pose", lambda *a, **k: last_pose[0])
    monkeypatch.setattr(turnaround, "_announce_rotation", lambda *a, **k: None, raising=False)

    from FirstAutoTestV8.control import rotation as rot_mod
    monkeypatch.setattr(rot_mod, "_announce_rotation", lambda *a, **k: None)
    monkeypatch.setattr(rot_mod, "choose_loaded_turn_direction_from_2d_lidar", lambda *a, **k: (None, None))

    from FirstAutoTestV8.control import loading_safety as ls_mod
    monkeypatch.setattr(ls_mod, "create", lambda *a, **k: None)

    from FirstAutoTestV8.control import motion as motion_mod
    monkeypatch.setattr(motion_mod, "apply_motion_profile", lambda *a, **k: None)

    from FirstAutoTestV8 import workflow as wf_mod
    def fake_execute_route(ws, writes, timeout, wait_mode, left, right, **kw):
        nodes = wf_mod._decode_route_writes(writes)
        dispatched.append((kw.get("box_index"), kw.get("phase"), kw.get("route_name"), [n[0] for n in nodes], nodes[-1][1]))
        last_pose[0] = nodes[-1][1]
        return nodes[-1][1]
    monkeypatch.setattr(wf_mod, "_execute_route", fake_execute_route)

    from FirstAutoTestV8.core import route_fault_recovery as rfr_mod
    monkeypatch.setattr(rfr_mod, "wait_for_owned_obstacle_release", lambda ws, **k: (valid_status, 0.0))

    monkeypatch.setattr(turnaround.MovingForkMonitor, "__call__", lambda self, ws: None)
    orig_init = turnaround.MovingForkMonitor.__init__
    def patched_init(self, *a, **k):
        orig_init(self, *a, **k)
        self.triggered = True
        self.acknowledged = True
    monkeypatch.setattr(turnaround.MovingForkMonitor, "__init__", patched_init)

    turnaround.run(
        object(),
        tasks,
        start_pose=(4.0, 0.0, 0.0),
        carriage_yaw=-math.pi,
        confirmation_mode="handshake_turnaround",
        placement_prepared=True,
        start_box=start_box,
        start_stage=start_stage,
    )
    return dispatched, rotations, handshakes


@pytest.mark.parametrize("start_box,expected_handoff_id", [
    (1, 29), (2, 30), (3, 29), (4, 30), (5, 29), (6, 30),
])
def test_start_box_pickup_approach_and_loop(monkeypatch, start_box, expected_handoff_id):
    dispatched, rotations, handshakes = _run_mocked_turnaround(
        monkeypatch, start_box=start_box, start_stage="pickup",
    )
    approach = dispatched[0]
    assert approach[0] == start_box
    assert approach[1] == "turnaround_approach"
    assert approach[2] == f"2->{expected_handoff_id}"
    assert approach[3] == [2, expected_handoff_id]
    expected_pose = turnaround_pickup_pose(start_box, CONFIG)
    if start_box > 1 or CONFIG.get("first_handoff_point") is None:
        assert approach[4] == pytest.approx(expected_pose)

    assert handshakes == list(range(start_box, 7))
    assert [b for b, p in rotations if p == "turnaround_before_pickup"] == list(range(start_box + 1, 7))
    assert [b for b, p in rotations if p == "turnaround_loaded"] == list(range(start_box, 7))
    assert dispatched[-1][0] == 6 and dispatched[-1][1] == "turnaround_final_return"


@pytest.mark.parametrize("start_box", [1, 3, 6])
def test_direct_place_aligned_skips_approach_handshake_and_loaded_turn(monkeypatch, start_box):
    # Aligned with carriage_yaw (-pi): diff ~ 5 deg <= 45 deg -> skip loaded turn!
    dispatched, rotations, handshakes = _run_mocked_turnaround(
        monkeypatch,
        start_box=start_box,
        start_stage="place",
        initial_pose=(4.0, 0.0, -math.pi + math.radians(5.0)),
    )
    assert dispatched[0][0] == start_box
    assert dispatched[0][1] == "turnaround_forward"
    assert dispatched[0][3] == [2, 16, 17, 18, 20]
    assert handshakes == list(range(start_box + 1, 7))
    assert [b for b, p in rotations if p == "turnaround_before_pickup"] == list(range(start_box + 1, 7))
    assert [b for b, p in rotations if p == "turnaround_loaded"] == list(range(start_box + 1, 7))
    assert dispatched[-1][0] == 6 and dispatched[-1][1] == "turnaround_final_return"


def test_direct_place_misaligned_runs_loaded_turn_first(monkeypatch):
    # Facing away from carriage (0.0 vs -pi): diff = 180 deg > 45 deg -> run loaded turn!
    dispatched, rotations, handshakes = _run_mocked_turnaround(
        monkeypatch,
        start_box=3,
        start_stage="place",
        initial_pose=(4.0, 0.0, 0.0),
    )
    assert dispatched[0][0] == 3
    assert dispatched[0][1] == "turnaround_forward"
    assert dispatched[0][3] == [2, 16, 17, 18, 20]
    assert handshakes == [4, 5, 6]
    assert [b for b, p in rotations if p == "turnaround_loaded"] == [3, 4, 5, 6]
    assert [b for b, p in rotations if p == "turnaround_before_pickup"] == [4, 5, 6]


@pytest.mark.parametrize("bad", [0, 7, -1, "2", True])
def test_invalid_start_box_rejected(bad):
    with pytest.raises(ValueError, match="start_box"):
        turnaround.run(
            object(), _make_tasks(), start_pose=(4.0, 0.0, 0.0),
            carriage_yaw=-math.pi, confirmation_mode="handshake_turnaround",
            placement_prepared=True, start_box=bad,
        )


def test_invalid_start_stage_rejected():
    with pytest.raises(ValueError, match="start_stage"):
        turnaround.run(
            object(), _make_tasks(), start_pose=(4.0, 0.0, 0.0),
            carriage_yaw=-math.pi, confirmation_mode="handshake_turnaround",
            placement_prepared=True, start_stage="invalid",
        )


def test_last_scan_cache_roundtrip_and_map_mismatch(tmp_path):
    cache_file = tmp_path / "last_carriage_scan.json"
    tasks = [
        BoxTask(
            box_index=t.box_index,
            point_16=t.point_16,
            point_17=t.point_17,
            point_18=t.point_18,
            point_20=t.point_20,
            right_offset=None,
        )
        for t in _make_tasks()
    ]
    dz = DoorZone((10.8, 1.2), (-1.0, 0.0), (0.0, -1.0), 2.1, 1.0, 1.0)
    save_last_scan(
        cache_file,
        map_name="1230_1",
        frame="global_map",
        scan_pose=(4.5, 0.2, -0.05),
        carriage_yaw=-math.pi,
        tasks=tasks,
        door_zone=dz,
    )
    loaded = load_last_scan(cache_file, expected_map_name="1230_1", expected_frame="global_map")
    assert loaded is not None
    assert loaded["map_name"] == "1230_1"
    assert [t.box_index for t in loaded["tasks"]] == [1, 2, 3, 4, 5, 6]
    assert loaded["tasks"][2].point_20 == pytest.approx(tasks[2].point_20)
    assert loaded["door_zone"] == dz
    assert load_last_scan(cache_file, expected_map_name="other_map", expected_frame="global_map") is None


def test_prompts_normal_and_resume_flows():
    tasks = _make_tasks()
    assert prompt_scan_or_reuse({"saved_at": "20:00", "map_name": "m1"}, ask=lambda _: "") == "scan"
    assert prompt_scan_or_reuse({"saved_at": "20:00", "map_name": "m1"}, ask=lambda _: "c") == "reuse"
    with pytest.raises(RecoveryCancelled):
        prompt_scan_or_reuse({"saved_at": "20:00", "map_name": "m1"}, ask=lambda _: "q")

    # Default Enter -> box 1 pickup
    assert prompt_start_plan(None, tasks, -math.pi, ask=lambda _: "") == (1, "pickup")

    # Resume -> place box 3 -> confirm
    answers = iter(["r", "2", "3", ""])
    reports = []
    res = prompt_start_plan(
        None,
        tasks,
        -math.pi,
        scan_source="复用上次扫描",
        ask=lambda _: next(answers),
        report=lambda msg, **kw: reports.append(msg),
        read_pose_fn=lambda ws: (4.0, 0.0, -math.pi),
        read_height_fn=lambda ws: 0.01,
    )
    assert res == (3, "place")
    joined = "\n".join(reports)
    assert "第 3 箱【直接放货】" in joined
    assert "不调头" in joined
    assert "警告" in joined
