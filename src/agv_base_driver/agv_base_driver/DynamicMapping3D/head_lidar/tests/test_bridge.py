"""Bridge front dropouts use fresh scans and heading, never synthetic ranges."""
import json
from types import SimpleNamespace,MethodType
import pytest
from DynamicMapping3D.head_lidar.config import load
from DynamicMapping3D.head_lidar.motion import run_motion_trip
from DynamicMapping3D.head_lidar.mapping import HeadMotionController
from DynamicMapping3D.head_lidar.tests.test_motion import motion_world,Journal
from DynamicMapping3D.head_lidar.tests.test_mapping_integration import SimMotionController


@pytest.mark.parametrize('entry',[1,-1])
def test_bridge_both_legs_continue_without_front_then_stop_at_real_endpoints(motion_world,entry):
    world=motion_world;world.entry=entry;world.gap_finished=True
    c=SimMotionController(world);reader=c.snapshot_reader
    def slopes():
        snap=reader();progress=entry*world.x
        if ((not c.completed_legs and .03<progress<.25)
                or (c.completed_legs and .04<progress<.26)):
            snap['front']=None;snap['front_error']='slope: no front plane'
        return snap
    c.snapshot_reader=slopes
    results=run_motion_trip(c,lambda:{},lambda:None,Journal())
    assert c.completed_legs==['mapping_s_to_a','mapping_a_to_s']
    assert abs(world.x)<.011 and world.speed==0
    assert abs(results[0]['final_wall_m']-.5)<.011
    assert abs(results[1]['final_wall_m']-1.2)<.011
    for leg in c.completed_legs:
        bridge=[s for s in c.samples if s['segment_name']==leg
                and s['side']['state']=='BRIDGE_STRAIGHT']
        assert bridge and all(s['speed_m_s']*entry*(1 if leg=='mapping_s_to_a' else -1)>0 for s in bridge)
        unseen=[s for s in bridge if s['front_wall_m'] is None]
        assert unseen and all(s['remaining_m'] is None for s in unseen)
    # Acquisition is postponed while crossing the entrance slope.
    assert c.side.acquired_progress>=.25


@pytest.mark.parametrize('failure',['scan_stale','scan_disconnected','jump'])
def test_bridge_does_not_override_stale_disconnected_or_rejected_front(motion_world,failure):
    c=SimMotionController(motion_world)
    c.reference_anchor=(0.,1.2)
    c._bridge_active=True
    c._front_reject_reason='front_range_discontinuity' if failure=='jump' else None
    allowed,reason=c._bridge_front_mode({'front':None},front=None,
        scan_ok=failure=='jump',phase='entry',progress=.05,entry_ready=True,target=.5)
    assert not allowed
    if failure=='jump': assert reason=='front_range_discontinuity'


@pytest.mark.parametrize('phase,progress,acquired,ready',[
    ('entry',.05,None,False),('entry',.5,.2,True),('exit',.5,.2,True)])
def test_bridge_requires_reference_and_stays_out_of_carriage_interior(
        motion_world,phase,progress,acquired,ready):
    c=SimMotionController(motion_world);c.reference_anchor=(0.,1.2)
    if acquired is not None:
        c.side.target=1.05;c.side.acquired_progress=acquired
    allowed,_=c._bridge_front_mode({'front':None},front=None,scan_ok=True,
        phase=phase,progress=progress,entry_ready=ready,target=.5)
    assert not allowed


@pytest.mark.parametrize('phase,value,target',[('entry',.49,.5),('exit',1.21,1.2)])
def test_newly_visible_endpoint_stops_before_stable_confirmation(motion_world,phase,value,target):
    c=SimMotionController(motion_world);c.reference_anchor=(0.,1.2);c._bridge_active=True
    if phase=='exit': c.side.target=1.05;c.side.acquired_progress=.2
    allowed,reason=c._bridge_front_mode({'front':SimpleNamespace(distance_m=value)},
        front=None,scan_ok=True,phase=phase,progress=.05,entry_ready=True,target=target)
    assert not allowed and reason=='front_reacquiring_endpoint'


def test_disabled_bridge_preserves_front_wait(motion_world):
    c=SimMotionController(motion_world);c.bridge_front_dropout_enabled=False
    c.reference_anchor=(0.,1.2)
    assert not c._bridge_front_mode({'front':None},front=None,scan_ok=True,
        phase='entry',progress=.05,entry_ready=True,target=.5)[0]


def test_bridge_has_no_dropout_duration_or_distance_limit(motion_world):
    c=SimMotionController(motion_world);c.reference_anchor=(0.,20.)
    for progress in (1.,5.,10.,30.):
        motion_world.now+=60
        assert c._bridge_front_mode({'front':None},front=None,scan_ok=True,
            phase='entry',progress=progress,entry_ready=True,target=.5)[0]


def test_bridge_heading_control_respects_speed_sign_and_steering_limits(motion_world):
    c=SimMotionController(motion_world);wall=motion_world.snapshot()['walls']
    c.side.hold_yaw=0.
    for direction in (1,-1):
        c.side.previous_steering=0.;c.side.last_now=None
        result=c.side.step(wall,now=0.,yaw=.1,progress=0.,direction=direction,
                           phase='entry',bridge_straight=True,
                           pose={'x':0.,'y':0.,'yaw':.1,'received_at':0.})
        assert result.speed*direction>0 and result.steering*direction<0
        assert abs(result.steering)<=c.side_cfg['steering_rate_rad_s']*.05+1e-9
        stale=c.side.step(wall,now=10.,yaw=.1,progress=0.,direction=direction,
                          phase='entry',bridge_straight=True)
        assert stale.speed==0


def test_bridge_config_is_boolean_and_enabled_by_default(tmp_path):
    assert load()['bridge_front_dropout_enabled'] is False
    p=tmp_path/'cfg.json'
    p.write_text(json.dumps({'bridge_front_dropout_enabled':False}))
    assert load(p)['bridge_front_dropout_enabled'] is False
    p.write_text(json.dumps({'bridge_front_dropout_enabled':1}))
    with pytest.raises(ValueError,match='boolean'):load(p)


def test_bridge_control_and_actual_commands_keep_missing_range_explicit(motion_world):
    """Exercise production diagnostics; replay must not show stale range as live."""
    world=motion_world;world.gap_finished=True
    c=SimMotionController(world);reader=c.snapshot_reader
    def slope():
        snap=reader()
        if not c.completed_legs and .03<world.x<.25:snap['front']=None
        return snap
    class Recorder:
        error=None
        def __init__(self):self.rows=[]
        def put(self,kind,**row):self.rows.append({'kind':kind,**row});return True
        def check(self):pass
    rec=Recorder();c.diagnostics_recorder=rec
    c.snapshot_reader=slope
    c._sample=MethodType(HeadMotionController._sample,c)
    run_motion_trip(c,lambda:{},lambda:None,Journal())
    moving=[r for r in rec.rows if r['kind']=='control' and r['bridge_heading_only']]
    assert moving
    assert any(r['front_wall_m'] is None and r['remaining_m'] is None for r in moving)
    assert all(r['front_mode']=='bridge_front_unavailable' and r['speed_m_s']>0 for r in moving)
    commands=[r for r in rec.rows if r['kind']=='command' and r['speed_m_s']
              and r.get('bridge_heading_only')]
    assert commands and all(r['speed_m_s']==.2 for r in commands)
    assert any(r.get('event')=='head_front_mode' and r.get('front_mode')=='measured'
               for r in rec.rows)
