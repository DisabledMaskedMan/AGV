"""Entry continuity and measured endpoints on deterministic fake chassis I/O."""
import copy
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from DynamicMapping3D.head_lidar.front_fusion import FRONT_DEFAULTS
from DynamicMapping3D.head_lidar.reference import sensor_position
from DynamicMapping3D.head_lidar.tests.test_front_fusion import lock_tracker, measurement, pose
from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld, SimController


class EntryWorld(FakeWorld):
    def __init__(self, entry=1):
        super().__init__(entry)
        self.base_distance=4.2
        self.transform=lambda snap:snap

    def snapshot(self):
        out=super().snapshot()
        out['walls']=replace(out['walls'],valid=True,reason='ok',
            left_m=1.15,right_m=.95,beside_sensor=self.entry*self.x>=.6)
        out.update(front=SimpleNamespace(distance_m=self.base_distance-self.entry*self.x,
            angle_error_rad=0. if self.entry==1 else math.pi),
            front_pose={'x':self.x,'y':0.,'yaw':0.,'received_at':self.now},
            laser_offset=(0,0,0),front_fusion={'measured_valid':True})
        return self.transform(out)


def controller(world):
    c=SimController(world)
    c.front_guided=True;c.front_cfg=copy.deepcopy(FRONT_DEFAULTS)
    c.config['wall_distance_targets_m']['A']=2.1
    c.control['segment_timeout_s']=30
    original=c._sample
    def sample(now,summary,**payload):
        payload.update(front_mode=c._diagnostic_context.get('front_mode'),
            front_source=c._diagnostic_context.get('front_source'),
            front_prediction_m=c.front_tracker.predicted)
        original(now,summary,**payload)
    c._sample=sample
    c._terminal.emit=lambda text:None
    return c


def missing(snap,reason='front_direction_rejected'):
    snap['front']=None;snap['front_fusion']['measured_valid']=False
    snap['front_error']=reason
    return snap


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('reason',['front_direction_rejected','front_too_few_points',
    'front_geometry_rejected','corridor_confirming','front_complex_scene'])
def test_front_loss_through_physical_entrance_keeps_side_steering_and_recovers(entry,reason):
    w=EntryWorld(entry)
    def transform(s):
        return missing(s,reason) if .25<entry*w.x<.8 else s
    w.transform=transform;c=controller(w)
    result=c.run_segment('mapping_s_to_a',direction=entry)
    during=[s for s in c.samples if .3<entry*s['wheel_pose']['x']<.75]
    assert during and all(s['speed_m_s']*entry>0 for s in during)
    assert all(s['front_wall_m'] is None for s in during)
    assert all(s['front_mode']=='odometry_prediction' for s in during)
    assert all(s['side']['state']!='BRIDGE_STRAIGHT' for s in during)
    assert any(abs(s['steering_rad'])>0 for s in during)
    first=next(i for i,(_,v,_) in enumerate(c.commands) if v)
    last=max(i for i,(_,v,_) in enumerate(c.commands) if v)
    assert all(v*entry>0 for _,v,_ in c.commands[first:last+1])
    assert result['final_wall_m']==pytest.approx(2.1,abs=.011)
    start_reference=c.reference_anchor
    # This entry-only dropout must not be reapplied forever on reverse travel:
    # exit deliberately retains its existing measured-distance requirement.
    w.transform=lambda s:s
    returned=c.run_segment('mapping_a_to_s',direction=-entry)
    assert c.reference_anchor==start_reference
    assert returned['target_wall_m']==pytest.approx(4.2)
    assert returned['final_wall_m']==pytest.approx(4.2,abs=.011)
    assert w.speed==0


def test_missing_front_never_moves_without_initial_real_reference():
    w=EntryWorld();w.transform=missing;c=controller(w)
    c.control['segment_timeout_s']=2
    with pytest.raises(TimeoutError):c.run_segment('mapping_s_to_a',direction=1)
    assert not any(v for _,v,_ in c.commands)
    assert c.reference_anchor is None


@pytest.mark.parametrize('entry',[1,-1])
def test_never_restored_front_stops_at_strict_zone_without_arrival(entry):
    w=EntryWorld(entry)
    w.transform=lambda s:missing(s) if entry*w.x>.25 else s
    c=controller(w);c.control['segment_timeout_s']=15
    with pytest.raises(TimeoutError):c.run_segment('mapping_s_to_a',direction=entry)
    assert 1.59<=entry*w.x<=1.63
    assert c.completed_legs==[] and w.speed==0
    assert any(s.get('wait_reason')=='front_near_target_wait' for s in c.samples)
    assert all(s['front_wall_m'] is None for s in c.samples
               if s.get('wait_reason')=='front_near_target_wait')


def test_credible_contradiction_stops_and_missing_frames_cannot_unlatch_it():
    w=EntryWorld();began=[None]
    def transform(s):
        if w.x<.4:return s
        if began[0] is None:began[0]=w.now
        elapsed=w.now-began[0]
        if elapsed<.15:s['front'].distance_m=.5
        elif elapsed<.8:return missing(s)
        return s
    w.transform=transform;c=controller(w)
    c.run_segment('mapping_s_to_a',direction=1)
    assert began[0] is not None
    assert all(v==0 for t,v,_ in c.commands if began[0]<=t<began[0]+.8)
    assert any(v>0 for t,v,_ in c.commands if t>began[0]+1.)
    assert any(s.get('wait_reason')=='front_range_discontinuity' for s in c.samples)


def test_real_near_endpoint_candidate_stops_before_recovery_confirmation():
    w=EntryWorld();started=[None];candidate_frames=[]
    def transform(s):
        if w.x<1.9:return s
        if started[0] is None:started[0]=w.now
        if w.now-started[0]<.25:return missing(s)
        s['front'].distance_m=2.105
        candidate_frames.append((w.now,s['frame_id']))
        return s
    w.transform=transform;c=controller(w)
    result=c.run_segment('mapping_s_to_a',direction=1)
    assert len({frame for _,frame in candidate_frames})>=3
    assert all(v==0 for t,v,_ in c.commands if t>=candidate_frames[0][0])
    assert any(s.get('wait_reason')=='front_endpoint_confirming' for s in c.samples)
    assert result['final_wall_m']==pytest.approx(2.105)


def policy(c,tr,snap,front=None,x=0.,target=2.1,ready=True,scan_ok=True):
    c.front_tracker=tr
    return c._entry_front_mode(snap,front=front,pose=pose(snap['timestamp'],x=x),
        scan_ok=scan_ok,entry_ready=ready,target=target)


def test_prediction_uses_current_pose_not_delayed_scan_and_includes_sensor_rotation():
    tr=lock_tracker();w=EntryWorld();c=controller(w)
    snap=measurement(.3,4.2);snap['front']=None
    tr.update(snap,.3,1)
    allowed,mode,distance=policy(c,tr,snap,x=1.)
    assert allowed and mode=='odometry_prediction' and distance==pytest.approx(3.2)
    assert tr.predicted==pytest.approx(3.2)
    offset={'x':.94,'y':.2,'yaw':.3}
    p={'x':.5,'y':.4,'yaw':math.pi/2,'received_at':.4}
    x,_=sensor_position(p,offset)
    assert tr.prediction_at(p,offset)==pytest.approx(4.2-x)


def test_continuous_measurements_refresh_anchor_but_do_not_change_start_reference():
    w=EntryWorld();c=controller(w)
    for i in range(3):c._front_distance(measurement(i*.1),i*.1,traveled_m=0)
    initial=c.reference_anchor
    # Small innovations accumulate beyond the original fixed-anchor gate;
    # every step is anchored by a fresh real measurement, not by prediction.
    for i in range(1,8):
        t=.2+i*.1
        value=c._front_distance(measurement(t,4.2+.08*i),t,traveled_m=0)
        assert value==pytest.approx(4.2+.08*i)
    assert c.front_tracker.prediction_at(pose(2))==pytest.approx(4.76)
    assert c.reference_anchor==initial==(0.,4.2)


def test_duplicate_and_delayed_frames_never_update_latest_real_anchor():
    tr=lock_tracker()
    tr.update(measurement(.3,4.1,x=.1),.3,1)
    saved=tr.anchor
    assert tr.update(measurement(.3,4.0,x=.1),.4,1)==pytest.approx(4.1)
    assert tr.anchor is saved
    assert tr.update(measurement(.25,1.),.4,1) is None
    assert tr.reason=='front_result_out_of_order' and tr.anchor is saved


def test_near_zone_latches_and_no_predicted_value_can_confirm_arrival():
    c=controller(EntryWorld());tr=lock_tracker()
    s=measurement(.3);s['front']=None;tr.update(s,.3,1)
    assert policy(c,tr,s,x=1.)[0]
    assert policy(c,tr,s,x=1.61)[0] is False
    assert c._front_requires_measurement
    assert policy(c,tr,s,x=0.)[0] is False
    assert policy(c,tr,s,x=2.2)[0] is False
    assert tr.accepted==4.2  # Prediction never changes the accepted measurement.


@pytest.mark.parametrize('reason',['front_ambiguous','corridor_conflict'])
def test_geometric_ambiguity_and_reference_conflict_require_real_recovery(reason):
    c=controller(EntryWorld());tr=lock_tracker()
    s=measurement(.3);missing(s,reason);tr.update(s,.3,1)
    assert not policy(c,tr,s)[0]
    s=measurement(.4);missing(s);tr.update(s,.4,1)
    assert not policy(c,tr,s)[0]
    for t in (.5,.6):
        assert tr.update(measurement(t),t,1) is None
        assert not policy(c,tr,measurement(t))[0]
    front=tr.update(measurement(.7),.7,1)
    assert policy(c,tr,measurement(.7),front=front)[0]


def test_scan_loss_overrides_far_away_prediction():
    c=controller(EntryWorld());tr=lock_tracker()
    assert not policy(c,tr,measurement(.3),scan_ok=False)[0]


def test_stale_ambiguity_stops_for_scan_loss_without_creating_a_fresh_conflict():
    c=controller(EntryWorld());tr=lock_tracker()
    s=measurement(.3);missing(s,'front_ambiguous')
    assert tr.update(s,1.31,1) is None
    assert not tr.conflict
    assert not policy(c,tr,s,scan_ok=False)[0]
    s=measurement(1.4);missing(s);tr.update(s,1.4,1)
    assert policy(c,tr,s)[0]


def test_rejected_close_plane_does_not_latch_near_zone_after_true_wall_recovers():
    c=controller(EntryWorld());tr=lock_tracker()
    s=measurement(.3,.5)
    assert tr.update(s,.3,1) is None
    assert not policy(c,tr,s)[0] and tr.conflict
    assert not c._front_requires_measurement
    for t in (.4,.5,.6):front=tr.update(measurement(t),t,1)
    assert policy(c,tr,measurement(.6),front=front)[0]
    s=measurement(.7);missing(s);tr.update(s,.7,1)
    assert policy(c,tr,s)[0] and not c._front_requires_measurement


def test_delayed_result_cannot_finish_recovery_after_newer_pending_frame():
    tr=lock_tracker()
    s=measurement(.3);missing(s);tr.update(s,.3,1)
    assert tr.update(measurement(.5),.5,1) is None
    assert tr.update(measurement(.7),.7,1) is None
    assert tr.update(measurement(.6),.8,1) is None
    assert tr.reason=='front_result_out_of_order' and tr.recovering
    assert len(tr.pending)==2
    assert tr.update(measurement(.9),.9,1)==pytest.approx(4.2)


def test_current_projection_at_endpoint_waits_for_actual_delayed_scan_to_catch_up():
    c=controller(EntryWorld());tr=lock_tracker()
    s=measurement(.3,2.13,x=2.07)
    front=tr.update(s,.3,1)
    allowed,mode,_=policy(c,tr,s,front=front,x=2.1)
    assert not allowed and mode=='front_endpoint_confirming'
    s=measurement(.4,2.1,x=2.1)
    front=tr.update(s,.4,1)
    assert policy(c,tr,s,front=front,x=2.1)[0]


def test_existing_side_stop_overrides_front_prediction():
    w=EntryWorld()
    def transform(s):
        if w.x>.7:
            missing(s)
            s['walls']=replace(s['walls'],valid=False,reason='missing_side_wall')
        return s
    w.transform=transform;c=controller(w);c.control['segment_timeout_s']=8
    with pytest.raises(TimeoutError):c.run_segment('mapping_s_to_a',direction=1)
    assert .69<=w.x<=.74 and w.speed==0
    assert any(s.get('wait_reason')=='missing_side_wall' for s in c.samples)
