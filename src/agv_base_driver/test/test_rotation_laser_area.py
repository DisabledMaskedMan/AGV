"""Offline tests for chassis laser anti-collision area switching & hold-steer pause during rotation."""
import math
from types import SimpleNamespace
import pytest

from agv_base_driver.FirstAutoTestV8.control.rotation import (
    RotationServices,
    _rotate_in_place_1202,
)


def _run_turn(
    *,
    laser_mask=0,
    write_fail_on=None,
    readback_override=None,
    fail_during_rotation=False,
    config_override=None,
    status_fn=None,
    fast_turn=False,
    quick_return=True,
):
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    headings = iter([0.0, 10.0, 40.0, 105.0, 145.0, 161.0])
    commands = []
    events = []
    current_area = [0]

    def pose(*args, **kw):
        yaw = next(headings, 180.0)
        return dict(x=0.0, y=0.0, yaw=math.radians(yaw))

    def read_table(ws, key, **kw):
        if key == "20":
            return 0.0
        return commands[-1][2] if commands else 1.57

    def status(*a, **k):
        if status_fn is not None:
            return status_fn(clock.t)
        return dict(movement=0, agvSpeed=dict(x=0, t=0))

    def send_cmd(ws, x, w, v):
        if fail_during_rotation and abs(x) > 0:
            raise RuntimeError("simulated rotation failure")
        events.append(("cmd", clock.t, x, w))
        commands.append((clock.t, x, w, v))

    def read_mask(ws):
        events.append(("read_mask", laser_mask))
        return laser_mask

    def write_area(ws, area):
        events.append(("write_area", area))
        if write_fail_on is not None and area == write_fail_on:
            raise OSError(f"write {area} failed")
        current_area[0] = area

    def read_area(ws):
        if readback_override is not None:
            return readback_override(current_area[0])
        return current_area[0]

    cfg = {"rotate_in_place": dict(config_override or {})}
    svc = RotationServices(
        config=cfg if config_override is not None else RotationServices().config,
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=pose,
        read_steering=read_table,
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=send_cmd,
        read_laser_mask=read_mask,
        read_laser_area=read_area,
        write_laser_area=write_area,
    )
    result = _rotate_in_place_1202(
        None,
        angle=180,
        quick_return=quick_return,
        fast_turn=fast_turn,
        announce_voice=False,
        _services=svc,
        control_period=0.02,
    )
    return result, events, current_area[0]


def test_rotation_switches_to_channel_3_and_restores_channel_0_when_enabled():
    result, events, final_area = _run_turn(laser_mask=0)
    assert result["state"] == "DONE"
    assert final_area == 0
    writes = [e[1] for e in events if e[0] == "write_area"]
    assert writes == [3, 0]
    first_write_idx = next(i for i, e in enumerate(events) if e == ("write_area", 3))
    first_cmd_idx = next(i for i, e in enumerate(events) if e[0] == "cmd")
    last_cmd_idx = max(i for i, e in enumerate(events) if e[0] == "cmd")
    restore_idx = next(i for i, e in enumerate(events) if e == ("write_area", 0))
    assert first_write_idx < first_cmd_idx
    assert restore_idx > last_cmd_idx


def test_rotation_skips_channel_switch_when_laser_masked():
    result, events, final_area = _run_turn(laser_mask=1)
    assert result["state"] == "DONE"
    assert final_area == 0
    writes = [e for e in events if e[0] == "write_area"]
    assert writes == []


def test_rotation_restores_channel_0_on_exception():
    events_ref = []
    with pytest.raises(RuntimeError, match="simulated rotation failure"):
        clock = SimpleNamespace(t=0.0)
        clock.monotonic = lambda: clock.t
        clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
        commands = []
        current_area = [0]

        def send_cmd(ws, x, w, v):
            if abs(x) > 0:
                raise RuntimeError("simulated rotation failure")
            commands.append((clock.t, x, w, v))

        def write_area(ws, area):
            events_ref.append(("write_area", area))
            current_area[0] = area

        svc = RotationServices(
            clock=clock,
            connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
            read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=0.0),
            read_steering=lambda ws, key, **kw: 0.0 if key == "20" else commands[-1][2],
            wait_idle=lambda *a, **k: None,
            get_status=lambda *a, **k: dict(movement=0, agvSpeed=dict(x=0, t=0)),
            send=send_cmd,
            read_laser_mask=lambda ws: 0,
            read_laser_area=lambda ws: current_area[0],
            write_laser_area=write_area,
        )
        _rotate_in_place_1202(
            None,
            angle=180,
            quick_return=True,
            fast_turn=False,
            announce_voice=False,
            _services=svc,
            control_period=0.02,
        )
    assert events_ref == [("write_area", 3), ("write_area", 0)]


def test_rotation_aborts_before_motion_if_channel_3_unconfirmed():
    with pytest.raises(RuntimeError, match="0x480 期望 3"):
        _run_turn(laser_mask=0, readback_override=lambda area: 0)


def test_rotation_raises_if_restore_to_channel_0_unconfirmed():
    with pytest.raises(RuntimeError, match="0x480 期望 0"):
        _run_turn(laser_mask=0, readback_override=lambda area: 3)


def test_soft_stop_mid_rotation_holds_steer_keeps_channel_3_and_auto_resumes():
    """6-second soft stop mid-turn must NOT trigger 3s/4s abort, must keep 0x480=3, and resume cleanly."""
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    yaw_deg = [0.0]
    events = []
    current_area = [0]
    last_steer = [0.0]

    def pose(*a, **k):
        return dict(x=0.0, y=0.0, yaw=math.radians(yaw_deg[0]))

    def status(*a, **k):
        # Active soft-stop from t=0.06s to t=6.06s (6 seconds, > 3s startup & > 4s stall guard!)
        paused = 0.06 <= clock.t < 6.06
        return dict(
            movement=0,
            agvSpeed=dict(x=0, t=0),
            issoftpause=paused,
            errorcode=[10003] if paused else [],
            errcode=0,
        )

    def send_cmd(ws, x, w, v):
        last_steer[0] = w
        events.append(("cmd", clock.t, x, w, current_area[0]))
        # Advance yaw only when driving and not paused
        if abs(x) > 0.01 and not (0.06 <= clock.t < 6.06):
            yaw_deg[0] = min(180.0, yaw_deg[0] + 15.0)

    def write_area(ws, area):
        events.append(("write_area", clock.t, area))
        current_area[0] = area

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=pose,
        read_steering=lambda ws, key, **kw: 0.0 if key == "20" else last_steer[0],
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=send_cmd,
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: current_area[0],
        write_laser_area=write_area,
    )
    res = _rotate_in_place_1202(
        None, angle=180, quick_return=True, fast_turn=False,
        announce_voice=False, _services=svc, control_period=0.02,
    )
    assert res["state"] == "DONE"
    assert current_area[0] == 0
    # Exactly one switch to 3 at start and one restore to 0 at end
    area_writes = [e[2] for e in events if e[0] == "write_area"]
    assert area_writes == [3, 0]
    # During the 6-second pause window, every command must be zero wheel speed, holding 1.57 steer, with 0x480==3
    pause_cmds = [e for e in events if e[0] == "cmd" and 0.10 <= e[1] <= 6.00]
    assert len(pause_cmds) > 10
    assert all(e[2] == 0.0 and abs(e[3] - 1.57) < 1e-6 and e[4] == 3 for e in pause_cmds)


def test_collision_warning_mid_rotation_holds_channel_3_and_auto_resumes():
    """5-second collisionWarning mid-turn holds steer + channel 3 and finishes once cleared."""
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    yaw_deg = [0.0]
    area_writes = []
    current_area = [0]
    last_steer = [0.0]

    def status(*a, **k):
        blocked = 0.08 <= clock.t < 5.08
        return dict(movement=0, agvSpeed=dict(x=0, t=0), collisionwarning=blocked)

    def send_cmd(ws, x, w, v):
        last_steer[0] = w
        if abs(x) > 0.01 and not (0.08 <= clock.t < 5.08):
            yaw_deg[0] = min(180.0, yaw_deg[0] + 15.0)

    def write_area(ws, area):
        area_writes.append(area)
        current_area[0] = area

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=math.radians(yaw_deg[0])),
        read_steering=lambda ws, key, **kw: 0.0 if key == "20" else last_steer[0],
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=send_cmd,
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: current_area[0],
        write_laser_area=write_area,
    )
    res = _rotate_in_place_1202(
        None, angle=180, quick_return=True, fast_turn=False,
        announce_voice=False, _services=svc, control_period=0.02,
    )
    assert res["state"] == "DONE"
    assert area_writes == [3, 0]


def test_hard_estop_during_pause_aborts_and_restores_channel_0():
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    area_writes = []
    current_area = [0]
    last_steer = [0.0]

    def status(*a, **k):
        if clock.t >= 0.50:
            return dict(movement=0, agvSpeed=dict(x=0, t=0), emgstop=True)
        if clock.t >= 0.06:
            return dict(movement=0, agvSpeed=dict(x=0, t=0), issoftpause=True)
        return dict(movement=0, agvSpeed=dict(x=0, t=0))

    def write_area(ws, area):
        area_writes.append(area)
        current_area[0] = area

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=0.0),
        read_steering=lambda ws, key, **kw: 0.0 if key == "20" else last_steer[0],
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=lambda ws, x, w, v: last_steer.__setitem__(0, w),
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: current_area[0],
        write_laser_area=write_area,
    )
    with pytest.raises(RuntimeError, match="急停"):
        _rotate_in_place_1202(
            None, angle=180, quick_return=True, fast_turn=False,
            announce_voice=False, _services=svc, control_period=0.02,
        )
    assert area_writes == [3, 0]


def test_soft_stop_causing_steering_drop_pauses_and_realigns_instead_of_aborting():
    """When soft-stop hits right before 0x24 check and drops steering to 73.87 deg, pause & realign to 90 deg."""
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    yaw_deg = [0.0]
    area_writes = []
    current_area = [0]
    last_steer = [0.0]
    # Simulate soft-stop triggering inside the same iteration right before 0x24 read!
    soft_active = [False]
    wheel_calls = [0]

    def read_table(ws, key, **kw):
        if key == "20":
            return 0.0
        wheel_calls[0] += 1
        # On the first in-loop 0x24 check (call #2), soft-stop activates and drops steer to 73.87 deg
        if wheel_calls[0] == 2:
            soft_active[0] = True
            last_steer[0] = math.radians(73.87)
            return last_steer[0]
        return last_steer[0]

    def status(*a, **k):
        if soft_active[0] and clock.t < 1.2:
            return dict(movement=0, agvSpeed=dict(x=0, t=0), issoftpause=True, errorcode=[10003], errcode=10003)
        soft_active[0] = False
        return dict(movement=0, agvSpeed=dict(x=0, t=0), issoftpause=False, errorcode=[], errcode=0)

    def send_cmd(ws, x, w, v):
        # Steer moves back toward commanded w once soft-stop is cleared
        if not soft_active[0]:
            last_steer[0] = w
        if abs(x) > 0.01 and not soft_active[0]:
            yaw_deg[0] = min(180.0, yaw_deg[0] + 20.0)

    def write_area(ws, area):
        area_writes.append(area)
        current_area[0] = area

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=math.radians(yaw_deg[0])),
        read_steering=read_table,
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=send_cmd,
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: current_area[0],
        write_laser_area=write_area,
    )
    res = _rotate_in_place_1202(
        None, angle=180, quick_return=True, fast_turn=False,
        announce_voice=False, _services=svc, control_period=0.02,
    )
    assert res["state"] == "DONE"
    assert area_writes == [3, 0]


def test_delayed_issoftpause_lag_after_steering_drop_auto_resumes():
    """Reproduce real 1.2s issoftpause lag: 0x24 drops to 80.40 deg first, issoftpause turns True 0.8s later."""
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    yaw_deg = [0.0]
    area_writes = []
    current_area = [0]
    last_steer = [0.0]
    drop_t = [None]
    wheel_calls = [0]

    def read_table(ws, key, **kw):
        if key == "20":
            return 0.0
        wheel_calls[0] += 1
        if wheel_calls[0] == 2 and drop_t[0] is None:
            drop_t[0] = clock.t
            last_steer[0] = math.radians(80.40)
            return last_steer[0]
        return last_steer[0]

    def status(*a, **k):
        # Soft-stop flag lags 0.8s behind the steering drop, then stays active until +2.5s
        if drop_t[0] is not None and (drop_t[0] + 0.8 <= clock.t < drop_t[0] + 2.5):
            return dict(movement=0, agvSpeed=dict(x=0, t=0), issoftpause=True, errorcode=[10003], errcode=10003)
        return dict(movement=0, agvSpeed=dict(x=0, t=0), issoftpause=False, errorcode=[], errcode=0)

    def send_cmd(ws, x, w, v):
        # While soft-stop is taking effect (drop_t .. drop_t+2.5), chassis ignores steer commands
        in_soft_effect = drop_t[0] is not None and (drop_t[0] <= clock.t < drop_t[0] + 2.5)
        if not in_soft_effect:
            last_steer[0] = w
        if abs(x) > 0.01 and not in_soft_effect:
            yaw_deg[0] = min(180.0, yaw_deg[0] + 20.0)

    def write_area(ws, area):
        area_writes.append(area)
        current_area[0] = area

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=math.radians(yaw_deg[0])),
        read_steering=read_table,
        wait_idle=lambda *a, **k: None,
        get_status=status,
        send=send_cmd,
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: current_area[0],
        write_laser_area=write_area,
    )
    res = _rotate_in_place_1202(
        None, angle=180, quick_return=True, fast_turn=False,
        announce_voice=False, _services=svc, control_period=0.02,
    )
    assert res["state"] == "DONE"
    assert area_writes == [3, 0]


def test_rotation_restore_laser_area_transitions_directly_to_area_2_on_success_and_0_on_abort():
    """Loaded turn switches 3 -> 2 on clean completion, but still falls back to 0 on hard abort."""
    # 1. Clean completion -> 3 then 2
    clock = SimpleNamespace(t=0.0)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, "t", clock.t + dt)
    headings = iter([0.0, 40.0, 120.0, 165.0])
    writes = []
    cur = [0]
    steer = [0.0]
    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=math.radians(next(headings, 180.0))),
        read_steering=lambda ws, key, **kw: 0.0 if key == "20" else steer[0],
        wait_idle=lambda *a, **k: None,
        get_status=lambda *a, **k: dict(movement=0, agvSpeed=dict(x=0, t=0)),
        send=lambda ws, x, w, v: steer.__setitem__(0, w),
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: cur[0],
        write_laser_area=lambda ws, a: (writes.append(a), cur.__setitem__(0, a)),
    )
    res = _rotate_in_place_1202(
        None, angle=180, quick_return=True, fast_turn=False,
        announce_voice=False, _services=svc, control_period=0.02,
        restore_laser_area=2,
    )
    assert res["state"] == "DONE"
    assert writes == [3, 2]

    # 2. Hard abort -> 3 then 0 (safe fallback)
    writes_abort = []
    cur_abort = [0]
    svc_abort = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=0.0),
        read_steering=lambda ws, key, **kw: 0.0 if key == "20" else 1.57,
        wait_idle=lambda *a, **k: None,
        get_status=lambda *a, **k: dict(movement=0, agvSpeed=dict(x=0, t=0), emgstop=(len(writes_abort) > 0)),
        send=lambda ws, x, w, v: None,
        read_laser_mask=lambda ws: 0,
        read_laser_area=lambda ws: cur_abort[0],
        write_laser_area=lambda ws, a: (writes_abort.append(a), cur_abort.__setitem__(0, a)),
    )
    with pytest.raises(RuntimeError, match="急停"):
        _rotate_in_place_1202(
            None, angle=180, quick_return=True, fast_turn=False,
            announce_voice=False, _services=svc_abort, control_period=0.02,
            restore_laser_area=2,
        )
    assert writes_abort == [3, 0]
