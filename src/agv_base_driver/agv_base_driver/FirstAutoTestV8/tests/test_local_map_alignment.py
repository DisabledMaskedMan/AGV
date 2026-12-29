"""专项单测：全局地图名配置化、局部图首箱29朝向转换、局部图2~6箱取货前调头定向。"""
import copy
import math
from types import SimpleNamespace

import numpy as np
import pytest

from FirstAutoTestV8.config import CONFIG
from FirstAutoTestV8.core.batch_plan import (
    build_saved_map_scan_plan,
    freeze_global,
    load_local_plan,
    persist_plan,
    sealed,
)
from FirstAutoTestV8.core.configuration import (
    turnaround_pickup_pose,
    turnaround_return_pose,
    validate_batch_start,
)
from FirstAutoTestV8.core.models import CarriageScanResult
from FirstAutoTestV8.workflows.turnaround import _before_pickup_rotation_angle_deg


def _make_config(*, odd=(-7.24631, 1.21552, -0.0845615), even=(-7.24631, 0.5, -0.0845615),
                 yaw_mode="pickup", first_handoff_point=None, row_x_step_m=-1.4):
    cfg = copy.deepcopy(CONFIG)
    cfg["turnaround_return_points"] = {
        "yaw_mode": yaw_mode,
        "odd": odd,
        "even": even,
        "row_x_step_m": row_x_step_m,
    }
    cfg["first_handoff_point"] = first_handoff_point
    return cfg


def _make_scan(front_left=(15.0, 0.6), yaw=math.pi):
    # 车厢朝向 yaw=pi 表示从前墙指向门口（-X 方向）
    u = (math.cos(yaw), math.sin(yaw))
    v = (-math.sin(yaw), math.cos(yaw))
    # 法线满足 n·p + d = 0，车厢内点在正侧：front 法线 = u，side 法线 = v
    front = [u[0], u[1], -(u[0] * front_left[0] + u[1] * front_left[1])]
    side = [v[0], v[1], -(v[0] * front_left[0] + v[1] * front_left[1])]
    return CarriageScanResult(
        point_20=(front_left[0] - 0.89, front_left[1] - 0.54, yaw),
        carriage_length=4.2,
        carriage_width=2.12,
        carriage_angle=yaw,
        scan_pose=(4.6, -0.2, 0.0),
        front_left=front_left,
        wall_reference={
            "front": front,
            "side": side,
            "left_wall_yaw": yaw,
            "raw_model_corner": front_left,
        },
    )


def _se2_transform(dx, dy, dtheta):
    c, s = math.cos(dtheta), math.sin(dtheta)
    mat = np.array([[c, -s, dx], [s, c, dy], [0.0, 0.0, 1.0]])
    inv = np.linalg.inv(mat)
    return mat, inv


def _apply_se2_pose(mat, dtheta, pose):
    xy = mat @ np.array([pose[0], pose[1], 1.0])
    yaw = math.atan2(math.sin(pose[2] + dtheta), math.cos(pose[2] + dtheta))
    return (float(xy[0]), float(xy[1]), float(yaw))


def _make_saved_map_session(tmp_path, cfg, *, dx=12.5, dy=-4.3, dtheta=0.73):
    from DynamicMapping3D.head_lidar.map_session import Session, relation
    from DynamicMapping3D.head_lidar.rigid_transform import frame_relation

    global_s3 = [4.6, -0.2, 0.1]
    global_s6 = [4.6, -0.2, 0.0, 0.0, 0.0, 0.1]
    mat, _ = _se2_transform(dx, dy, dtheta)
    lx, ly, lyaw = _apply_se2_pose(mat, dtheta, tuple(global_s3))
    local_s3 = [lx, ly, lyaw]
    local_s6 = [lx, ly, 0.0, 0.0, 0.0, lyaw]

    s = Session(batch_id="d261229_testbatch", global_map="1222801_1", local_map="d261229_01")
    s.phase = "LOCALIZED"
    s.global_mode = "3d"
    s.global_s = global_s3
    s.global_s_3d = global_s6
    s.local_s = local_s6
    rel = relation(global_s3, local_s6)
    rigid = frame_relation(s)

    scan = _make_scan()
    src = freeze_global(scan, "1222801_1", cfg, {"two_wall": True}, "/tmp/global_scan.json", scan_run_id="run-1")

    local_scan = _make_scan(front_left=(10.5, 1.1), yaw=math.atan2(math.sin(math.pi + dtheta), math.cos(math.pi + dtheta)))
    from dataclasses import asdict
    snap = sealed({
        "purpose": "saved_map_scan",
        "local_frame": {
            "batch_id": s.batch_id,
            "global_map": s.global_map,
            "local_map": s.local_map,
            "frame": "final_local_map",
            "pose_epoch": 3,
            "pose_source": "controller_table_0x100",
            "run_id": "local-rescan-1",
        },
        "scan_result": asdict(local_scan),
        "scan_capture_path": "/tmp/local_scan.json",
        "scan_guard": {"stationary": True},
        "scan_diagnostics": {"two_wall": True},
    })

    s.head_mapping.update({
        "pose_policy": "controller_table_0x100_v1",
        "pose_epoch": 3,
        "local_plan_mode": "saved_map_scan",
        "final_frame_policy": "s_anchor_no_registration_v1",
        "final_frame_required": False,
        "frame_relation": rel,
        "rigid_frame_relation": rigid,
        "alignment_completion": {"run_id": "run-1"},
        "global_planning_snapshot": src,
        "saved_map_scan_snapshot": snap,
        "saved_map_scan_projection": {
            "batch_id": s.batch_id,
            "local_map": s.local_map,
            "path": str(tmp_path / "local_projection.json"),
            "digest": "digest-ok",
        },
        "saved_map_scan_return": {"saved_s_return": {"accepted": True}},
        "initialization": {"command_accepted": True},
        "initialization_feedback": {
            "map_name": s.local_map,
            "statuCode": 6,
            "stationary_safe": True,
            "feedback_stable": True,
        },
    })
    return s, src, mat, dtheta


# ---------------------------------------------------------------------------
# 1. batch_start.expected_global_map 配置校验与透传
# ---------------------------------------------------------------------------
def test_validate_batch_start_expected_global_map():
    base = copy.deepcopy(CONFIG)
    base["batch_start"]["expected_global_map"] = None
    assert validate_batch_start(base)["expected_global_map"] is None

    base["batch_start"]["expected_global_map"] = "1222801_1"
    assert validate_batch_start(base)["expected_global_map"] == "1222801_1"

    for bad in ("", "   ", 123, False):
        bad_cfg = copy.deepcopy(CONFIG)
        bad_cfg["batch_start"]["expected_global_map"] = bad
        with pytest.raises(ValueError, match="expected_global_map"):
            validate_batch_start(bad_cfg)


def test_create_local_map_passes_expected_global_map_override(monkeypatch, tmp_path):
    from DynamicMapping3D import api
    from DynamicMapping3D.head_lidar import service

    captured = {}

    def fake_run_operation(cfg, stage, **kwargs):
        captured["cfg"] = copy.deepcopy(cfg)
        captured["stage"] = stage
        wc = service.workflow_config(cfg)
        if "expected_global_map_override" in cfg:
            wc["expected_global_map"] = cfg["expected_global_map_override"]
        captured["wc_expected"] = wc["expected_global_map"]
        return SimpleNamespace(ok=True)

    monkeypatch.setattr(api, "run_operation", fake_run_operation)
    sasc_cfg = "/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/DynamicMapping3D/head_lidar/config.sasc_test.json"

    api.create_local_map(sasc_cfg, runs_dir=tmp_path, plan_six=True, expected_global_map="1222801_1")
    assert captured["wc_expected"] == "1222801_1"

    api.create_local_map(sasc_cfg, runs_dir=tmp_path, plan_six=True, expected_global_map=None)
    assert captured["wc_expected"] is None

    with pytest.raises(ValueError, match="expected_global_map"):
        api.create_local_map(sasc_cfg, runs_dir=tmp_path, expected_global_map="  ")


# ---------------------------------------------------------------------------
# 2. 局部图首箱 29 点朝向按 odd 取货朝向 / first_handoff_point 正确转换
# ---------------------------------------------------------------------------
def test_saved_map_scan_first_handoff_uses_pickup_yaw_and_roundtrips(tmp_path, monkeypatch):
    cfg = _make_config(
        odd=(-7.24631, 1.21552, -0.0845615),
        even=(-7.24631, 0.5, -0.0845615),
        yaw_mode="pickup",
    )
    s, src, _, _ = _make_saved_map_session(tmp_path, cfg, dx=8.0, dy=-3.0, dtheta=0.42)
    plan = build_saved_map_scan_plan(src, s)

    T = np.asarray(plan["transform"]["T_local_global"], float)
    dyaw = float(plan["transform"]["yaw_offset_rad"])
    expected_global = turnaround_pickup_pose(1, cfg)
    expected_local = _apply_se2_pose(T, dyaw, expected_global)

    assert plan["first_handoff_global_pose"] == pytest.approx(expected_global)
    assert plan["first_handoff_pose"] == pytest.approx(expected_local)
    # 明确验证不再被硬编码成 0 + dyaw
    assert abs(plan["first_handoff_pose"][2] - dyaw) > 0.05

    from DynamicMapping3D.head_lidar import saved_map_scan as sms
    monkeypatch.setattr(sms, "render_review", lambda *a, **kw: None)
    session_path = tmp_path / "session.json"
    s.save(session_path)
    plan_path = persist_plan(s, session_path)
    loaded, _, _, _, _ = load_local_plan(plan_path, s)
    assert loaded == plan


def test_saved_map_scan_first_handoff_respects_explicit_override(tmp_path):
    explicit = (-6.5, 1.1, 0.35)
    cfg = _make_config(first_handoff_point=explicit)
    s, src, _, _ = _make_saved_map_session(tmp_path, cfg, dx=-5.0, dy=2.0, dtheta=-0.6)
    plan = build_saved_map_scan_plan(src, s)

    T = np.asarray(plan["transform"]["T_local_global"], float)
    dyaw = float(plan["transform"]["yaw_offset_rad"])
    expected_local = _apply_se2_pose(T, dyaw, explicit)
    assert plan["first_handoff_global_pose"] == pytest.approx(explicit)
    assert plan["first_handoff_pose"] == pytest.approx(expected_local)


# ---------------------------------------------------------------------------
# 3. 局部图任意平移 + 旋转下，2~6 箱取货前调头方向始终与全局图一致（货叉朝奇偶中点扫过）
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("dx,dy,dtheta", [
    (0.0, 0.0, 0.0),
    (15.0, -20.0, 0.0),
    (-12.3, 9.8, math.pi / 2),
    (7.4, 11.2, math.pi),
    (-3.2, -14.5, -2.35),
    (4.6, -0.2, 0.52),
])
def test_before_pickup_rotation_direction_invariant_in_local_map(dx, dy, dtheta):
    cfg = _make_config(
        odd=(-7.24631, 1.21552, -0.0845615),
        even=(-7.24631, 0.5, -0.0845615),
        yaw_mode="pickup",
    )
    mat, _ = _se2_transform(dx, dy, dtheta)

    global_returns = {i: turnaround_return_pose(i + 1, cfg) for i in range(1, 6)}
    local_returns = {i: _apply_se2_pose(mat, dtheta, pose) for i, pose in global_returns.items()}

    for box_index in range(2, 7):
        expected_dir = _before_pickup_rotation_angle_deg(
            box_index, global_returns[box_index - 1], cfg, return_poses=global_returns
        )
        local_dir = _before_pickup_rotation_angle_deg(
            box_index, local_returns[box_index - 1], cfg, return_poses=local_returns
        )
        # 偶数箱(2,4,6) 在 -Y 侧 -> +180° (CCW)；奇数箱(3,5) 在 +Y 侧 -> -180° (CW)
        assert expected_dir == (180.0 if box_index % 2 == 0 else -180.0)
        assert local_dir == expected_dir, (
            f"box={box_index} local transform=({dx},{dy},{dtheta}): "
            f"expected {expected_dir}, got {local_dir}"
        )


# ---------------------------------------------------------------------------
# 4. 方案A：自主建图期间不提前开启搬运安全；悬空调头窗口不强依赖底盘激光切区
# ---------------------------------------------------------------------------
def test_run_local_batch_does_not_open_loading_safety_during_mapping(monkeypatch, tmp_path):
    from contextlib import nullcontext
    from FirstAutoTestV8 import local_map_batch as lmb
    from FirstAutoTestV8.control import loading_safety as ls_mod
    from DynamicMapping3D import api as dm_api
    from DynamicMapping3D import locking as dm_locking
    from DynamicMapping3D.head_lidar import map_session as ms_mod

    events = []

    def fail_if_called(*a, **kw):
        raise AssertionError("建图阶段不应提前创建 LoadingSafety 会话")

    monkeypatch.setattr(ls_mod, "create", fail_if_called)
    monkeypatch.setattr("builtins.input", lambda *a, **kw: "")
    monkeypatch.setattr(lmb, "six_box_batch_guard", lambda: nullcontext())
    monkeypatch.setattr(dm_locking, "RunLock", lambda url: nullcontext())
    monkeypatch.setattr(lmb, "require_feedback", lambda *a, **kw: None)

    session_file = tmp_path / "session.json"
    sess = ms_mod.Session(
        batch_id="261229_01_a6ac633fbee044c5a846ea3469780aec",
        global_map="1222801_1",
        local_map="261229_01",
    )
    sess.head_mapping = {"version": 2, "batch_id": sess.batch_id, "route": "SASC"}
    sess.save(session_file)

    fake_batch = SimpleNamespace(
        batch_id=sess.batch_id,
        session_path=str(session_file),
        global_map="1222801_1",
        local_map="261229_01",
    )

    def fake_create_local_map(*a, **kw):
        events.append("create_local_map")
        kw["on_progress"]({"event": "mapping_moving"})
        return fake_batch

    def fake_execute_local_six(ws, batch, recorder, **kw):
        events.append(("execute_local_six", kw))
        return [(0.0, 0.0, 0.0)] * 6

    def fake_restore_global(batch, **kw):
        events.append("restore_global")
        return fake_batch

    monkeypatch.setattr(dm_api, "create_local_map", fake_create_local_map)
    monkeypatch.setattr(dm_api, "restore_global", fake_restore_global)
    monkeypatch.setattr(lmb, "execute_local_six", fake_execute_local_six)
    import websocket
    monkeypatch.setattr(websocket, "create_connection", lambda *a, **kw: SimpleNamespace(close=lambda: None))

    rec = SimpleNamespace(record_event=lambda *a, **kw: None)
    result = lmb.run_local_batch("ws://192.168.31.7:6060", rec)
    assert len(result) == 6
    assert events == ["create_local_map", ("execute_local_six", {}), "restore_global"]


def test_door_loading_turn_window_works_without_laser():
    from FirstAutoTestV8.control.door_loading import DoorLoadingSafety
    from FirstAutoTestV8.core.loading_safety import LoadingSafetyConfig

    state = {
        "connected": True,
        "age_s": 0.01,
        "sample_age_s": 0.01,
        "active": True,
        "armed": True,
        "paused": False,
        "aborted": False,
        "ended": False,
        "manual_hold": False,
        "manual_confirmation_required": False,
        "session_id": "s1",
        "guard_instance": "guard-1",
        "guard_state": "clear",
        "guard_owned": False,
        "soft_stop": False,
        "emergency": False,
        "turn": None,
        "gate_active_channels": ["suspended143", "suspended110"],
        "channels": {
            "suspended143": {"enabled": True, "monitored": True},
            "suspended110": {"enabled": True, "monitored": True},
        },
        "sensors": {
            "suspended143": {"obstacle": False, "valid": True, "fresh": True},
            "suspended110": {"obstacle": False, "valid": True, "fresh": True},
        },
    }
    calls = []

    class FakeSession:
        def status(self):
            return copy.deepcopy(state)

        def turn_detection(self, turning, box, phase):
            calls.append((turning, box, phase))
            if turning:
                state["turn"] = {"box": box, "phase": phase}
                state["gate_active_channels"] = []
                for k in ("suspended143", "suspended110"):
                    state["channels"][k] = {"enabled": False, "monitored": False}
            else:
                state["turn"] = None
                state["gate_active_channels"] = ["suspended143", "suspended110"]
                for k in ("suspended143", "suspended110"):
                    state["channels"][k] = {"enabled": True, "monitored": True}
            return copy.deepcopy(state)

        def close(self):
            pass

    class FakeClient:
        def open(self, **kw):
            return FakeSession()

    cfg = LoadingSafetyConfig(suspended_enabled=True, cargo_enabled=False, person_detection_enabled=False)
    dls = DoorLoadingSafety(
        "ws-mock",
        cfg,
        "1222801_1",
        FakeClient(),
        door_zone=object(),
        status_reader=lambda ws: {"pos": {"mapname": "1222801_1"}, "statuCode": 6, "movement": 0},
        parked=lambda ws: None,
    )
    dls._check_channels = lambda s: None
    dls._controller = lambda: None
    dls.wait_if_paused = lambda ws: 0.0

    with dls.turn_window(None, 2, "turnaround_before_pickup") as check:
        check()

    assert calls == [
        (True, 2, "turnaround_before_pickup"),
        (False, 2, "turnaround_before_pickup"),
    ]
    assert dls.active_channels == {"suspended143", "suspended110"}
    dls.pool.shutdown(wait=True)


# ---------------------------------------------------------------------------
# 5. 建图切图/复扫移除过严停稳、3秒稳定窗口和 _same_pose 微抖动拦截
# ---------------------------------------------------------------------------
def test_relaxed_mapping_feedback_and_saved_map_status():
    from FirstAutoTestV8.local_map_batch import require_feedback
    from DynamicMapping3D.head_lidar.startup import validate_saved_map_status

    # 即使 stationary_safe / feedback_stable 为 False，只要 map_name 和 statuCode=6 就放行
    res = SimpleNamespace(
        initialization_accepted=True,
        feedback={"map_name": "261229_01", "statuCode": 6, "stationary_safe": False, "feedback_stable": False},
    )
    require_feedback(res, "261229_01")

    # 即使 agvSpeed 有微小噪声且含 10032 手动提示码，validate_saved_map_status 也正常放行
    st = {
        "statuCode": 6,
        "inbuildmap": False,
        "pos": {"mapname": "261229_01"},
        "movement": 0,
        "agvSpeed": {"x": 0.015, "t": -0.02},
        "errorcode": [0, 10032],
    }
    assert validate_saved_map_status(st, "261229_01") is st


def test_same_pose_ignores_small_3d_jitter_within_same_frame():
    from DynamicMapping3D.head_lidar.map_handoff import MapHandoff, _boot_id

    class DummyHandoff(MapHandoff):
        def __init__(self):
            self.cfg = {"anchor_position_span_m": 0.02, "anchor_yaw_span_deg": 0.5}

        def _pose_guard(self):
            return {
                "pose": [4.65, -0.15, 0.08],
                "source": "controller_table_0x100",
                "frame": {"epoch": 1, "mode": 6, "map_name": "261229_01"},
                "boot_id": _boot_id(),
            }

    recorded = {
        "pose": [4.60, -0.20, 0.00],
        "source": "controller_table_0x100",
        "frame": {"epoch": 1, "mode": 6, "map_name": "261229_01"},
        "boot_id": _boot_id(),
    }
    cur = DummyHandoff()._same_pose(recorded)
    assert cur["pose"] == [4.65, -0.15, 0.08]


