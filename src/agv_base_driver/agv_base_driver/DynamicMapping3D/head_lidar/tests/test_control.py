import copy
import math
import pytest
from DynamicMapping3D.head_lidar.config import SIDE_DEFAULTS
from DynamicMapping3D.head_lidar.control import SideWallControl
from DynamicMapping3D.head_lidar.geometry import Walls

def config(**changes):
    c=copy.deepcopy(SIDE_DEFAULTS);c.update(changes);return c

def wall(t,*,left=1.05,width=2.1,yaw=0,valid=True,frame=None):
    return Walls(str(t) if frame is None else frame,t,valid,'ok' if valid else 'missing_side_wall',
                 left,width-left,width,yaw,yaw,100,100,.001,True)

def step(c,t,*,w=None,progress=1,yaw=0,direction=1,phase='entry',**kw):
    return c.step(w or wall(t),now=t,yaw=yaw,progress=progress,direction=direction,phase=phase,**kw)

def acquire(c,*,left=1.05,width=2.1,yaw=0,progress=1):
    for t in (0,.25,.5):
        d=step(c,t,w=wall(t,left=left,width=width,yaw=yaw),progress=progress)
    return d

def test_initial_missing_walls_keeps_straight_but_stale_scan_stops():
    c=SideWallControl(config())
    d=step(c,0,w=wall(0,valid=False))
    assert d.state=='INITIAL_STRAIGHT' and d.speed==.2 and d.steering==0
    assert step(c,1.1,w=wall(0,valid=False)).speed==0
    assert step(c,1.2,w=wall(1.2,valid=False)).speed==.2


@pytest.mark.parametrize('entry',[1,-1])
def test_ahead_pair_then_mismatch_continues_straight_until_wall_support_beside(entry):
    from dataclasses import replace
    c=SideWallControl(config(),entry)
    for i in range(12):
        t=i*.2
        w=replace(wall(t,left=.7),beside_sensor=False)
        if i in (5,6,8):w=replace(w,valid=False,reason='width_or_parallel_mismatch')
        d=step(c,t,w=w,direction=entry)
        assert c.target is None and d.state=='INITIAL_STRAIGHT'
        assert d.speed==entry*.2 and d.steering==0
    for t in (2.4,2.65,2.9):
        d=step(c,t,w=wall(t,left=.7),direction=entry)
    assert c.target==pytest.approx(1.05) and d.state=='BLENDING'
    d=step(c,3.,w=replace(wall(3.,valid=False),reason='width_or_parallel_mismatch'),
           direction=entry)
    assert d.speed==0 and d.state=='WAIT_WALL'

@pytest.mark.parametrize('age',[.6,.9,1.0,1.01])
def test_scan_age_window_keeps_tracking_until_one_second(age):
    c=SideWallControl(config());acquire(c)
    d=step(c,.5+age,w=wall(.5))
    assert d.speed==(.2 if age<=1.0 else 0)
    if age>1.0:
        assert d.reason=='scan_unavailable_or_stale'
    else:
        assert d.state in ('BLENDING','WALL_TRACKING')

def test_width_median_is_frozen_for_trip_and_recovery():
    c=SideWallControl(config())
    acquire(c,width=2.16,left=1.08)
    assert c.width==pytest.approx(2.16) and c.target==pytest.approx(1.08)
    step(c,.6,w=wall(.6,valid=False))
    assert c.state=='WAIT_WALL'
    for t in (.7,.95,1.2):
        d=step(c,t,w=wall(t,left=1.05,width=2.1))
    assert d.state=='BLENDING' and d.speed==.2
    assert c.target==pytest.approx(1.08)

def test_duplicate_frames_cannot_initialize_or_resume():
    c=SideWallControl(config())
    for t in (0,.2,.4): step(c,t,w=wall(0,frame='a'))
    assert c.target is None
    assert c.state=='INITIAL_STRAIGHT'
    c=SideWallControl(config())
    acquire(c)
    step(c,.6,w=wall(.6,valid=False))
    for t in (.7,.8,.9):
        d=step(c,t,w=wall(.7,frame='b'))
    assert d.speed==0 and c.state=='WAIT_WALL'

@pytest.mark.parametrize('direction',[1,-1])
@pytest.mark.parametrize('left,expected',[(1.25,1),(.85,-1)])
def test_distance_feedback_closes_error_in_both_directions(direction,left,expected):
    c=SideWallControl(config())
    acquire(c,left=left)
    d=step(c,1.5,w=wall(1.5,left=left),direction=direction,phase='exit' if direction<0 else 'entry',progress=2)
    assert d.speed==direction*.2
    # Initial steering for lateral displacement has the same sign in reverse;
    # the required desired heading and the yaw plant both change direction.
    assert math.copysign(1,d.steering)==expected

@pytest.mark.parametrize('direction',[1,-1])
def test_heading_feedback_changes_sign_for_reverse(direction):
    c=SideWallControl(config())
    acquire(c,yaw=.04)
    d=step(c,1.5,w=wall(1.5,yaw=.04),direction=direction,progress=2)
    assert d.steering*direction>0

@pytest.mark.parametrize('left',[1.041,1.05,1.059])
def test_center_deadband_keeps_only_heading(left):
    c=SideWallControl(config());acquire(c,left=left)
    d=step(c,1.5,w=wall(1.5,left=left))
    assert d.steering==pytest.approx(0)

@pytest.mark.parametrize('direction',[1,-1])
@pytest.mark.parametrize('error',[-.02,-.011,-.01,-.009,.009,.01,.011,.02])
def test_distance_correction_starts_above_one_centimeter(direction,error):
    c=SideWallControl(config());acquire(c)
    left=1.05+error
    d=step(c,1.5,w=wall(1.5,left=left),direction=direction,progress=2,
           phase='entry' if direction>0 else 'exit')
    if abs(error) > .01:
        assert d.steering*error>0
    else:
        assert d.steering==pytest.approx(0,abs=1e-12)
    assert abs(d.heading_correction_rad)==pytest.approx(math.atan(.5*max(0,abs(error)-.01)))

def test_blend_is_continuous_and_bounded():
    c=SideWallControl(config());d=acquire(c,left=1.3)
    assert d.blend==0 and d.steering==0
    old=0
    for i in range(1,12):
        t=.5+i*.1;d=step(c,t,w=wall(t,left=1.3))
        assert abs(d.steering-old)<=c.cfg['steering_rate_rad_s']*.1+1e-9
        assert abs(d.steering)<=c.cfg['max_steering_rad']
        old=d.steering
    assert d.state=='WALL_TRACKING'

def test_loss_deep_inside_waits_but_exit_beyond_acquisition_goes_straight():
    c=SideWallControl(config());acquire(c,progress=1.2)
    d=step(c,.6,w=wall(.6,valid=False),phase='exit',direction=-1,progress=2)
    assert d.speed==0 and d.state=='WAIT_WALL'
    d=step(c,.7,w=wall(.7,valid=False),phase='exit',direction=-1,progress=1.1,yaw=.02)
    assert d.state=='OUTSIDE_STRAIGHT' and d.speed==-.2 and d.steering==0
    assert step(c,.8,w=wall(.8,valid=False),phase='exit',direction=-1,progress=1).speed==-.2

def test_exit_no_scan_stops_even_beyond_exit_reference():
    c=SideWallControl(config());acquire(c)
    assert step(c,1.6,w=wall(.5,valid=False),phase='exit',direction=-1,progress=.8).speed==0

def test_invalid_wall_width_does_not_acquire():
    c=SideWallControl(config())
    for t in (0,.25,.5): d=step(c,t,w=wall(t,width=2.4))
    assert c.target is None and d.state=='INITIAL_STRAIGHT'

def test_permanent_wall_jump_cannot_reinitialize_target():
    c=SideWallControl(config());acquire(c)
    for t in (.6,.9,1.2):
        d=step(c,t,w=wall(t,left=1.7))
        assert d.speed==0
    assert c.target==1.05

@pytest.mark.parametrize('entry',[1,-1])
def test_signed_entry_and_exit_without_rotation(entry):
    c=SideWallControl(config(),entry)
    assert step(c,0,w=wall(0,valid=False),direction=entry).speed==entry*.2
    assert step(c,.1,w=wall(.1,valid=False),direction=-entry,phase='exit').speed==-entry*.2

def test_external_fault_cannot_be_automatically_released():
    c=SideWallControl(config());acquire(c)
    assert step(c,.6,fault='manual_estop').speed==0
    d=step(c,1.0)
    assert d.state=='FAULT' and d.speed==0 and d.reason=='manual_estop'

@pytest.mark.parametrize('progress,expected',[(1.2,'WAIT_WALL'),(.8,'OUTSIDE_STRAIGHT')])
def test_exit_pair_failure_requires_crossing_recorded_entrance(progress,expected):
    from dataclasses import replace
    c=SideWallControl(config());acquire(c)
    w=replace(wall(.6,valid=False),reason='width_or_parallel_mismatch')
    d=step(c,.6,w=w,phase='exit',direction=-1,progress=progress)
    assert d.state==expected and d.speed==(0 if expected=='WAIT_WALL' else -.2)

def test_exit_ambiguous_pair_still_waits_beyond_entrance():
    from dataclasses import replace
    c=SideWallControl(config());acquire(c)
    w=replace(wall(.6,valid=False),reason='ambiguous_wall_pair')
    d=step(c,.6,w=w,phase='exit',direction=-1,progress=.8)
    assert d.state=='WAIT_WALL' and d.speed==0

def test_outside_wheel_leg_does_not_require_scan():
    c=SideWallControl(config());acquire(c)
    d=c.step(None,now=2,yaw=.03,progress=-1,direction=-1,phase='outside',scan_ok=False)
    assert d.state=='OUTSIDE_STRAIGHT' and d.speed==-.2

@pytest.mark.parametrize('direction',[1,-1])
@pytest.mark.parametrize('y0',[-.25,.25])
@pytest.mark.parametrize('yaw0',[-.07,.07])
def test_bicycle_closed_loop_converges_to_center_band_and_parallel(direction,y0,yaw0):
    c=SideWallControl(config());acquire(c)
    y,yaw=y0,yaw0
    dt=.1
    for i in range(3000):
        t=.6+i*dt
        w=wall(t,left=1.05-y,yaw=-yaw)
        d=step(c,t,w=w,yaw=yaw,direction=direction,progress=2,
               phase='entry' if direction>0 else 'exit')
        assert d.speed!=0
        y+=d.speed*math.sin(yaw)*dt
        yaw+=d.speed*math.tan(d.steering)/1.2*dt
        assert abs(y)<.4
    assert abs(y)<=.025
    assert abs(yaw)<math.radians(2)
