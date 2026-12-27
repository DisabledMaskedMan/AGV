"""Offline tests for fast_turn mode: startup boost, 0x20-guarded active braking, and fast 0x20 settle."""
import math
from types import SimpleNamespace
import pytest
from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202


def _run_plant(angle=180.0, **kwargs):
    """Simulate the identified 20Hz first-order chassis plant with 1.0s lagged status."""
    clock = SimpleNamespace(t=0.0)
    state = dict(v=0.0, yaw=0.0, wheel=0.0, last_cmd=(0.0, 0.0, 0.0), q=[0.0] * 15)
    cmds = []
    # 0.02s step => 15 steps = 0.30s delay
    A_UP = 0.980 ** (0.02 / 0.05)
    A_DN = 0.973 ** (0.02 / 0.05)
    R = 0.935

    def step(dt):
        clock.t += dt
        xvel, w_tgt, _ = state["last_cmd"]
        # Steering actuator ~1.6 rad/s
        diff = w_tgt - state["wheel"]
        max_dw = 1.6 * dt
        if abs(diff) <= max_dw:
            state["wheel"] = w_tgt
        else:
            state["wheel"] += math.copysign(max_dw, diff)
        # Drive wheel LPF + 0.047 m/s snap
        state["q"].append(xvel)
        u_eff = state["q"].pop(0)
        v = state["v"]
        if abs(state["wheel"]) > 1.0:
            if (u_eff == 0.0 or u_eff * v < 0) and abs(v) < 0.047:
                if abs(v) <= 0.18 * dt:
                    v = 0.0
                else:
                    v -= math.copysign(0.18 * dt, v)
            else:
                a = A_UP if abs(u_eff) > abs(v) and u_eff * v >= 0 else A_DN
                v = a * v + (1.0 - a) * u_eff
            state["v"] = v
            state["yaw"] += (v / R) * dt

    clock.monotonic = lambda: clock.t
    clock.sleep = step

    def send(ws, x, w, tv):
        state["last_cmd"] = (x, w, tv)
        cmds.append((clock.t, x, w, tv))

    def read_reg(ws, reg, **kw):
        if reg == "24":
            return state["wheel"]
        if reg == "20":
            return state["v"]
        return 0.0

    # Simulate 1.0s lagged getAgvStatus (still reports moving even when 0x20 == 0!)
    def get_status(*a, **k):
        return dict(movement=1, agvSpeed=dict(x=0.0, t=0.06)) if clock.t > 0.3 else dict(movement=0, agvSpeed=dict(x=0.0, t=0.0))

    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=state["yaw"]),
        get_status=get_status,
        read_steering=read_reg,
        send=send,
        wait_idle=lambda *a, **k: None,
    )
    res = _rotate_in_place_1202(
        None, angle=angle, fast_turn=True, announce_voice=False,
        control_period=0.02, _services=svc, **kwargs,
    )
    return res, cmds


def test_fast_turn_180_active_brake_no_reverse_and_fast():
    res, cmds = _run_plant(angle=180.0)
    assert res["fast_turn"] is True
    assert res["state"] == "DONE"
    # Active braking must have occurred and released safely without reversing wheel
    assert res["active_brake_elapsed_s"] > 0.2
    assert res["min_hold_wheel_speed_m_s"] >= -0.005
    # Must finish significantly faster than 14.5s (even though getAgvStatus stayed lagged!)
    assert res["elapsed"] < 11.0
    assert res["stop_hold_elapsed_s"] < 2.2
    # Must never send reverse xvel once steering returns to 0
    assert all(x == 0.0 for _, x, w, _ in cmds if w == 0.0)


def test_fast_turn_zero_brake_still_fast_settle():
    res, cmds = _run_plant(angle=180.0, brake_xvel=0.0, boost_xvel=0.0)
    assert res["active_brake_elapsed_s"] == 0.0
    assert all(x >= 0.0 for _, x, _, _ in cmds)
    assert res["state"] == "DONE"


def test_fast_turn_90_works_too():
    res, cmds = _run_plant(angle=90.0)
    assert res["state"] == "DONE"
    assert res["elapsed"] < 8.5
    assert res["min_hold_wheel_speed_m_s"] >= -0.005


def test_default_enables_fast_turn_and_waits_for_stale_movement():
    """Back-to-back turn: stale movement=1 clears while 0x20==0, and fast_turn defaults to True."""
    clock = SimpleNamespace(t=0.0)
    state = dict(v=0.0, yaw=0.0, wheel=0.0, last_cmd=(0.0, 0.0, 0.0), q=[0.0] * 15)
    A_UP = 0.980 ** (0.02 / 0.05)
    A_DN = 0.973 ** (0.02 / 0.05)

    def step(dt):
        clock.t += dt
        xvel, w_tgt, _ = state["last_cmd"]
        diff = w_tgt - state["wheel"]
        state["wheel"] = w_tgt if abs(diff) <= 1.6 * dt else state["wheel"] + math.copysign(1.6 * dt, diff)
        state["q"].append(xvel)
        u_eff = state["q"].pop(0)
        v = state["v"]
        if abs(state["wheel"]) > 1.0:
            if (u_eff == 0.0 or u_eff * v < 0) and abs(v) < 0.047:
                v = 0.0 if abs(v) <= 0.18 * dt else v - math.copysign(0.18 * dt, v)
            else:
                a = A_UP if abs(u_eff) > abs(v) and u_eff * v >= 0 else A_DN
                v = a * v + (1.0 - a) * u_eff
            state["v"] = v
            state["yaw"] += (v / 0.935) * dt

    clock.monotonic = lambda: clock.t
    clock.sleep = step
    svc = RotationServices(
        clock=clock,
        connect=lambda *a, **k: SimpleNamespace(close=lambda: None),
        read_pose=lambda *a, **k: dict(x=0.0, y=0.0, yaw=state["yaw"]),
        get_status=lambda *a, **k: dict(movement=1 if clock.t < 0.35 else 0, agvSpeed=dict(x=0.0, t=0.0)),
        read_steering=lambda ws, reg, **kw: state["wheel"] if reg == "24" else state["v"],
        send=lambda ws, x, w, tv: state.__setitem__("last_cmd", (x, w, tv)),
        wait_idle=lambda *a, **k: None,
    )
    res = _rotate_in_place_1202(None, angle=180.0, announce_voice=False, control_period=0.02, _services=svc)
    assert res["fast_turn"] is True
    assert res["state"] == "DONE"
    assert res["elapsed"] < 9.5
