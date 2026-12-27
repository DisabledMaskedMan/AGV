"""Offline tests for the independent manual return comparison."""
from types import SimpleNamespace
import json, math
import pytest
from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202
from agv_base_driver import rotate_in_place_test as cli


def turn(cmd, quick=True, busy_until=0., rolling_until=0., yaw_until=0., fail_home=False):
    clock = SimpleNamespace(t=0.)
    clock.monotonic = lambda: clock.t
    clock.sleep = lambda dt: setattr(clock, 't', clock.t + dt)
    headings = iter([0., 10., 40., 105., 145., 161.])
    def pose(*args, **kw):
        yaw = next(headings, 180 + max(yaw_until-clock.t,0)*2)
        return dict(x=0., y=0., yaw=math.radians(yaw))
    def read(ws, key, **kw):
        if key == '20':
            return .02 if clock.t < rolling_until else 0.
        if not cmd[-1][2] and fail_home:
            raise OSError('test')
        return cmd[-1][2]
    def status(*a, **k):
        busy = .3 < clock.t < busy_until
        return dict(movement=int(busy), agvSpeed=dict(x=0, t=0))
    svc = RotationServices(clock=clock, connect=lambda *a,**k:SimpleNamespace(close=lambda:None),
        read_pose=pose, read_steering=read, wait_idle=lambda *a,**k:None, get_status=status,
        send=lambda ws,x,w,v:cmd.append((clock.t,x,w,v)))
    return _rotate_in_place_1202(None, angle=180, quick_return=quick, fast_turn=False, announce_voice=False,
                                 _services=svc, control_period=.02)


def test_return_only_and_timing(tmp_path):
    a,b=[],[]
    old=turn(a,False)
    new=turn(b)
    assert [x for x in a if x[1]] == [x for x in b if x[1]]
    assert a[0] == b[0] and b[0][3] == .2
    assert [x[3] for x in a if x[2]==0 and x[3]] == [.2]
    assert [x[3] for x in b if x[2]==0 and x[3]] == [.24]
    assert old["stop_hold_elapsed_s"] >= 3.
    assert 1.5 <= new["stop_hold_elapsed_s"] < 1.6
    assert all(x[1]==0 for x in b if x[2]==0)
    row=json.loads(cli._record_timing(new,tmp_path).read_text())
    assert row['quick_return'] and row['steer_home_confirmed']
    assert row['steer_return_elapsed_s'] == pytest.approx(.02)


@pytest.mark.parametrize('kw,earliest',[
    (dict(busy_until=3.5),3.85),(dict(rolling_until=3.4),3.7),(dict(yaw_until=3.2),3.49)])
def test_return_waits_for_all_inputs(kw,earliest):
    cmd=[]
    turn(cmd, **kw)
    assert next(t for t,x,w,v in cmd if w==0) >= earliest-1e-6


def test_return_never_on_motion():
    cmd=[]
    with pytest.raises(TimeoutError,match='STOP_HOLD'):
        turn(cmd,busy_until=15)
    assert all(w>0 for t,x,w,v in cmd)


def test_failed_home_not_reported_as_done():
    with pytest.raises(RuntimeError,match='回舵反馈'):
        turn([],fail_home=True)


@pytest.mark.parametrize("argv", [["--angle","-180"],["--target-yaw","0"],["--speed","0.8"],["--hold-position"]])
def test_fast_cli_rejects_incompatible_options_before_connect(monkeypatch,argv):
    monkeypatch.setattr(cli.sys, 'argv', ['test','--quick-return',*argv])
    monkeypatch.setattr(cli.websocket,'create_connection',lambda *a,**k:pytest.fail('connected'))
    with pytest.raises(SystemExit) as e:
        cli.main()
    assert e.value.code==2
