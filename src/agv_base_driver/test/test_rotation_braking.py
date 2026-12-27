"""No sockets. Feed synthetic state and commands into the production state machine."""
import math
from types import SimpleNamespace
import pytest
from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202

IDLE = dict(movement=0, agvSpeed=dict(x=0, t=0))


def simulate(commands, status, poses=(0, 20, 40, 155, 161, 180), speed20=0., wheel_feedback=None, **options):
    clock = SimpleNamespace(t=0.)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, 't', clock.t + dt)
    headings = iter(poses)
    sock = SimpleNamespace(close=lambda: None)
    services = RotationServices(
        clock=clock, connect=lambda *a, **k: sock, wait_idle=lambda *a, **k: None,
        read_steering=lambda ws, reg, **k: (wheel_feedback() if wheel_feedback else commands[-1][2]) if reg == "24" else (speed20() if callable(speed20) else speed20),
        send=lambda ws, x, w, v: commands.append((clock.t, x, w)),
        read_pose=lambda *a, **k: dict(x=0, y=0, yaw=math.radians(next(headings, poses[-1]))),
        get_status=lambda *a, **k: status(clock.t) if clock.t >= .3 else IDLE)
    options.setdefault("fast_turn", False)
    return _rotate_in_place_1202(None, _services=services, announce_voice=False,
                                 control_period=.05, **options)


@pytest.mark.parametrize("bad", [
    dict(movement=1, agvSpeed=dict(x=0, t=0)),
    dict(movement=0, agvSpeed=dict(x=0, t=.029)),
    dict(movement=0, agvSpeed=dict(x=-.02, t=0)),
    dict(movement=0), dict(agvSpeed=dict(x=0, t=0)),
    dict(movement=0, agvSpeed=dict(x=0, t=float("nan"))),
])
def test_frozen_heading_never_releases_steering(bad):
    cmd = []
    with pytest.raises(TimeoutError, match="STOP_HOLD") as exc:
        simulate(cmd, lambda _: bad)
    assert exc.value.rotation_state == 'STOP_HOLD'
    assert all(w == 1.57 for _, _, w in cmd)
    assert all(x == 0 for _, x, _ in cmd[-3:])


def test_late_stop_and_transient_idle():
    cmd = []
    result = simulate(cmd, lambda t: IDLE if 3.3 <= t < 3.5 or t >= 5.4
                      else dict(movement=1, agvSpeed=dict(x=0, t=.03)))
    assert 5.74 <= next(t for t, x, w in cmd if w == 0) < 6.0
    assert result['slow_down_angle_deg'] == pytest.approx(150)
    assert result['stop_lead_angle_deg'] == pytest.approx(20)
    assert [x for _, x, _ in cmd if x] == pytest.approx([.6, .56, .12])
    assert result['state'] == 'DONE'


@pytest.mark.parametrize("opts,poses,slow", [
    (dict(angle=-180), (0, -20, -158, -175, -180), 60),
    (dict(angle=90), (0, 20, 80, 90), 60),
    (dict(speed=.4), (0, 20, 158, 175, 180), 60),
    (dict(slow_down_angle=math.radians(100)), (0, 20, 158, 175, 180), 100),
])
def test_other_profiles(opts, poses, slow):
    cmd = []
    result = simulate(cmd, lambda _: IDLE, poses, **opts)
    assert result['slow_down_angle_deg'] == pytest.approx(slow)
    assert result['stop_lead_angle_deg'] == pytest.approx(10)
    assert all(x*poses[-1] >= 0 for _, x, _ in cmd)


def test_legacy_workflow_cannot_continue_after_unconfirmed_stop(monkeypatch):
    from agv_base_driver.FirstAutoTestV8.workflows import turnaround
    monkeypatch.setattr(turnaround, '_wait_for_turnaround_stop', lambda *a, **k: None)
    def fail(*a, **k):
        exc = TimeoutError('STOP_HOLD')
        exc.rotation_state = 'STOP_HOLD'
        raise exc
    monkeypatch.setattr(turnaround, 'rotate_in_place_to_yaw', fail)
    with pytest.raises(TimeoutError, match='STOP_HOLD'):
        turnaround._rotate_impl(None, None, None, 1, 'turnaround_before_box', strict=False)


@pytest.mark.parametrize("speed20", [.025, -.02, float('nan'), None])
def test_wheel_speed_blocks_home(speed20):
    cmd = []
    with pytest.raises(TimeoutError, match="STOP_HOLD"):
        simulate(cmd, lambda _: IDLE, poses=(0, 40, 180), speed20=speed20)
    assert all(w == 1.57 for _, _, w in cmd)


def test_manual_lead_preserved():
    cmd = []
    result = simulate(cmd, lambda _: IDLE, stop_lead_angle_deg=12)
    assert result["stop_lead_angle_deg"] == pytest.approx(12)


@pytest.mark.parametrize("wheel,lead", [(.123, 11.5), (.2, 18.), (.30, 22.), (.0, 20.)])
def test_measured_coast_and_stop_latch(wheel, lead):
    cmd = []
    poses = [0, 25, 135, 150, 151, 152, 153, 154, 155, 156, 157, 158, 159,
             160, 161, 162, 163, 164, 165, 166, 167, 168, 169, 170, 175, 180]
    def measure():
        return wheel if cmd[-1][1] > 0 else 0.
    result = simulate(cmd, lambda _: IDLE, poses=poses, speed20=measure)
    assert result['stop_lead_angle_deg'] == pytest.approx(lead)
    assert lead - 1.01 <= result['remaining_at_zero_deg'] <= lead + 1e-6
    first_zero = next(i for i in range(2,len(cmd)) if not cmd[i][1])
    assert all(x == 0 for _, x, _ in cmd[first_zero:])


@pytest.mark.parametrize('bad', [None, float('nan')])
def test_bad_moving_wheel_data_stops(bad):
    cmd = []
    with pytest.raises(RuntimeError, match='0x20'):
        simulate(cmd, lambda _: IDLE, speed20=bad)
    assert all(x == 0 and w == 1.57 for _, x, w in cmd[-3:])


def test_spike_does_not_trigger_early_stop():
    cmd = []
    readings = iter([.125, .125, .45, .125, .125, .125, .125])
    result = simulate(cmd, lambda _: IDLE, poses=[0, 40, 150, 155, 159, 161, 164, 167, 169, 180],
                      speed20=lambda: next(readings, 0.))
    assert result['stop_lead_angle_deg'] == pytest.approx(11.5)

@pytest.mark.parametrize("wrong", [1.25, float('nan'), None])
def test_steering_disturbance_aborts_drive(wrong):
    cmd = []
    wheel = iter([1.57, wrong])
    with pytest.raises(RuntimeError, match="舵角"):
        simulate(cmd, lambda _: IDLE, poses=list(range(40)), wheel_feedback=lambda: next(wheel))
    assert any(x > 0 for _, x, _ in cmd)
    assert all(x == 0 and w == 1.57 for _, x, w in cmd[-3:])
    assert cmd[-1][0] < .5


def test_creeping_start_is_not_normal_progress():
    cmd = []
    with pytest.raises(RuntimeError, match="起转异常"):
        simulate(cmd, lambda _: IDLE, poses=[i*.015 for i in range(100)])
    assert all(x == 0 and w == 1.57 for _, x, w in cmd[-3:])
    assert cmd[-1][0] < 3.4
