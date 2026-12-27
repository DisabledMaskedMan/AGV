"""Offline service simulation. No network connections or physical commands."""
import math
from unittest.mock import Mock
import pytest
from agv_base_driver.FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202

@pytest.mark.parametrize("case", ["settle","moving","bad","missing","legacy","rebound","gap"])
def test_single_turn_feedback_hold(case):
    t=0.0
    history=[]
    clock=Mock()
    def advance(dt):
        nonlocal t
        t+=dt
    clock.monotonic=lambda: t
    clock.sleep=advance
    def send(ws,v,w,r):
        history.append((t,v,w))
    def pose(ws,source):
        # Fresh yaw samples at first, then a repeated pose even while wheel speed is nonzero.
        angle=min(171,sum(bool(x[1]) for x in history)*2)
        return dict(x=0,y=0,yaw=math.radians(angle))
    def first_stop():
        return next(i for i in range(1,len(history)) if history[i-1][1] and not history[i][1])
    def read(ws,addr,timeout):
        if addr=="24":
            return history[-1][2]
        assert addr=="20" and case!="legacy"
        elapsed=t-history[first_stop()][0]
        if case=="bad":return float('nan')
        if case=="missing":raise TimeoutError()
        if case=="moving" or elapsed<3.25:return -.022
        if case=="rebound" and 3.44<elapsed<3.50:return .014
        if case=="gap" and 3.44<elapsed<3.50:advance(.15)
        return 0.0
    services=RotationServices(clock=clock,connect=Mock(return_value=Mock()),
        read_steering=read,get_status=lambda *a,**k:dict(movement=0),
        feedback_pose=pose,send=send,wait_idle=lambda *a,**k:None)
    def run():
        return _rotate_in_place_1202(object(),angle=180,speed=.60,slow_down_angle=math.radians(150),
            announce_voice=False,_services=services,stop_hold_time=3,stop_hold_timeout=5,
            stop_lead_angle_deg=20,verify_stop_speed=case!="legacy")
    if case in ("bad","missing","moving"):
        with pytest.raises(TimeoutError,match="STOP_HOLD"):
            run()
        assert not any(w==0 for _,_,w in history)
    else:
        run()
        elapsed=next(u for u,_,w in history if not w)-history[first_stop()][0]
        if case=="legacy":assert 3<=elapsed<3.2
        elif case in ("rebound","gap"):assert elapsed>=3.79
        else:assert 3.55<=elapsed<3.8
    assert sum(bool(v) for _,v,w in history)==80
    assert not any(v for u,v,w in history[first_stop():])
