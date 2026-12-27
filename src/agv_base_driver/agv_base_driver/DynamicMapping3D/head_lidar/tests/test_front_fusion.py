"""Geometry, ambiguity, receive-time association and measured-only stopping."""
import copy
from dataclasses import replace
import math
from types import SimpleNamespace
import numpy as np
import pytest
from DynamicMapping3D.head_lidar.config import load,motion_config,SIDE_DEFAULTS
from DynamicMapping3D.head_lidar.geometry import WallDetector,Walls
from DynamicMapping3D.head_lidar.front_fusion import (
    FRONT_DEFAULTS,FrontFusionFitter,FrontMeasurementTracker,fit_guided_front,associated_pose)
from DynamicMapping3D.head_lidar.front_diagnostics import estimate_front_wall,WallDistanceError
from DynamicMapping3D.head_lidar.recording import compact_observation,expand_observation
from DynamicMapping3D.head_lidar.mapping import HeadMotionController


def scene(front=4.2,yaw=0.,offset=0.,entry=1):
    sides=[np.column_stack((np.linspace(-1,front,180)*entry,np.full(180,y))) for y in (1.05,-1.05)]
    end=np.column_stack((np.full(180,entry*front),np.linspace(-1.05,1.05,180)))
    p=np.vstack(sides+[end]);p[:,1]-=offset
    c,s=math.cos(yaw),math.sin(yaw)
    return p@np.array([[c,-s],[s,c]])


def corridor(yaw=0.,offset=0.):
    return dict(left_m=1.05-offset,right_m=1.05+offset,left_yaw=-yaw,right_yaw=-yaw)


def pose(t,x=0.,path=0.,yaw=0.):
    return dict(received_at=t,x=x,y=0.,yaw=yaw,path_m=path)


def context(t,x=0.,path=0.):
    return {'issued_at':t+.01,'feedback_timeout_s':1.,
            'poses':[pose(t-.01,x,path),pose(t+.01,x,path)]}


def estimate(fitter,t,points=None,wall=None,diag=None,path=0.,x=0.):
    points=scene() if points is None else points
    diagnostics={}
    if wall is None:
        wall=WallDetector(copy.deepcopy(SIDE_DEFAULTS)).estimate(points,frame_id=str(t),timestamp=t,diagnostics=diagnostics)
    else: diagnostics=diag or {}
    out={}
    result=fitter.estimate(points,wall,diagnostics,{'range_max':30.,'laser_offset':(0,0,0)},context(t,x,path),out)
    return result,out


def established():
    fitter=FrontFusionFitter(copy.deepcopy(SIDE_DEFAULTS),FRONT_DEFAULTS)
    for t in (0.,.25):
        with pytest.raises(WallDistanceError,match='corridor_confirming'):estimate(fitter,t)
    r,d=estimate(fitter,.5)
    assert r.distance_m==pytest.approx(4.2)
    return fitter


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('degrees',[0,-5,5,-10,10,-15,15,-20,20])
@pytest.mark.parametrize('offset',[-.6,0,.6])
@pytest.mark.parametrize('front',[2.1,4.2,6.,8.])
def test_guided_geometry_across_offsets_headings_lengths(entry,degrees,offset,front):
    yaw=math.radians(degrees);diag={}
    r=fit_guided_front(scene(front,yaw,offset,entry),corridor(yaw,offset),FRONT_DEFAULTS,entry,30,diag)
    assert r.distance_m==pytest.approx(front,abs=1e-8)
    assert diag['coverage_m']>=.5
    assert diag['perpendicular_error_deg']<1e-5
    assert diag['hypothesis_count']<=496


def test_old_algorithm_accepts_only_tilted_side_new_algorithm_does_not():
    angles=np.radians(np.linspace(-5,5,31));den=np.sin(angles)+.1*np.cos(angles)
    packet={'scan':(500/den).tolist(),'angle_start':angles[0],'increment':angles[1]-angles[0],
            'range_min':.03,'range_max':30.,'laser_offset':(0,0,0)}
    old=estimate_front_wall(packet,config={'front_wall_selector':'patch_plane'})
    assert old.distance_m==pytest.approx(.5/math.sqrt(1.01))
    assert abs(math.degrees(old.angle_error_rad))>80
    points=np.column_stack((np.linspace(1,10,200),.5-.1*np.linspace(1,10,200)))
    with pytest.raises(WallDistanceError):
        fit_guided_front(points,corridor(),FRONT_DEFAULTS,1,30,{})


def test_corner_side_density_cannot_pull_front_towards_side():
    p=scene()
    p=np.vstack([p,np.repeat(p[:360],8,axis=0)])
    diag={};r=fit_guided_front(p,corridor(),FRONT_DEFAULTS,1,30,diag)
    assert r.distance_m==pytest.approx(4.2)
    assert len(diag['excluded_points'])>0
    assert all(abs(p[0]-4.2)<1e-8 for p in diag['inliers'])


def test_front_short_patch_and_two_comparable_planes_are_rejected():
    short=np.column_stack((np.full(50,4.2),np.linspace(-.2,.2,50)))
    with pytest.raises(WallDistanceError,match='front_geometry_rejected'):
        fit_guided_front(short,corridor(),FRONT_DEFAULTS,1,30,{})
    p=np.vstack([np.column_stack((np.full(80,x),np.linspace(-.85,.85,80))) for x in (4.2,5.)])
    with pytest.raises(WallDistanceError,match='front_ambiguous'):
        fit_guided_front(p,corridor(),FRONT_DEFAULTS,1,30,{})


def test_corridor_requires_unique_frames_and_half_second():
    fitter=FrontFusionFitter(copy.deepcopy(SIDE_DEFAULTS),FRONT_DEFAULTS)
    for t in (0.,0.,.1,.2):
        with pytest.raises(WallDistanceError,match='corridor_confirming'):estimate(fitter,t)
    r,d=estimate(fitter,.5)
    assert d['corridor_source']=='current_pair' and d['measured_valid']


@pytest.mark.parametrize('failure',['age','travel','both','conflict'])
def test_reference_assistance_limits_and_conflicts(failure):
    f=established();t=.7;path=.1
    missing=Walls('single',t,False,'missing_side_wall')
    diag={'candidates':{'left':[{'reason':'eligible','offset_m':1.05,'yaw':0}], 'right':[]}}
    _,out=estimate(f,t,wall=missing,diag=diag,path=path)
    assert out['corridor_source']=='reference_assisted'
    if failure=='age':t=1.501
    if failure=='travel':path=.201
    if failure=='both':diag['candidates']['left']=[]
    if failure=='conflict':diag['candidates']['left'][0]['offset_m']=1.5
    with pytest.raises(WallDistanceError):
        estimate(f,t,wall=replace(missing,frame_id='later',timestamp=t),diag=diag,path=path)


def test_pose_association_preserves_real_path_length_without_interpolation():
    ctx={'poses':[pose(0,path=0),pose(.125,path=.3)],'feedback_timeout_s':1.}
    assert associated_pose(ctx,.0625)['path_m']==0.
    assert associated_pose(ctx,.07)['path_m']==.3
    assert associated_pose(ctx,.07)['received_at']==.125
    assert associated_pose(ctx,.226) is None
    assert associated_pose(ctx,-.101) is None


def measurement(t,distance=4.2,x=0.,frame=None):
    return {'scan_ok':True,'timestamp':t,'frame_id':str(t) if frame is None else frame,
            'front':SimpleNamespace(distance_m=distance,angle_error_rad=0.),
            'front_pose':pose(t,x=x),'laser_offset':(0,0,0),
            'front_fusion':{'measured_valid':True}}


def lock_tracker():
    tracker=FrontMeasurementTracker()
    assert tracker.update(measurement(0),0,1) is None
    assert tracker.update(measurement(.1),.1,1) is None
    assert tracker.update(measurement(.2),.2,1)==pytest.approx(4.2)
    return tracker


def test_signed_translation_predicts_real_front_and_never_authorizes_blind_motion():
    tr=lock_tracker()
    assert tr.update(measurement(.3,3.2,x=1.),.3,1)==pytest.approx(3.2)
    assert tr.update(measurement(.4,4.7,x=-.5),.4,1)==pytest.approx(4.7)
    snap=measurement(.5,3.2,x=1.);snap['front']=None
    assert tr.update(snap,.5,1) is None
    assert tr.predicted==pytest.approx(3.2)
    # A repeated frame cannot finish recovery, nor can three constant false ranges.
    for t in (.6,.7,.8,1.,2.,3.):
        assert tr.update(measurement(t,.5,x=1),t,1) is None
        assert tr.reason=='front_range_discontinuity'
    assert tr.update(measurement(3.1,3.2,x=1),3.1,1) is None
    assert tr.update(measurement(3.2,3.2,x=1,frame='3.1'),3.2,1) is None
    assert tr.update(measurement(3.3,3.2,x=1),3.3,1) is None
    assert tr.update(measurement(3.4,3.2,x=1),3.4,1)==pytest.approx(3.2)


def test_stale_or_predicted_only_measurements_never_confirm_arrival():
    tr=lock_tracker()
    assert tr.update(measurement(.3),1.31,1) is None
    snap=measurement(2,2.1,x=2.1);snap['front_fusion']['measured_valid']=False
    for i in range(5):
        snap['frame_id']=str(i)
        assert tr.update(snap,2,1) is None


def test_front_confirmation_is_invariant_to_large_odometry_origin():
    tr=FrontMeasurementTracker()
    for i,degrees in enumerate((0,.5,-.5)):
        snap=measurement(i*.1)
        snap['front_pose'].update(x=1.e6,y=-2.e6)
        snap['front'].angle_error_rad=math.radians(degrees)
        result=tr.update(snap,i*.1,1.)
    assert result==pytest.approx(4.2)
    snap=measurement(.3)
    snap['front_pose'].update(x=1.e6,y=-2.e6+.2)
    assert tr.update(snap,.3,1.)==pytest.approx(4.2)


def test_new_mode_cannot_enable_bridge_blind_driving():
    cfg=load();settings=motion_config(cfg)
    c=HeadMotionController(None,settings,side_config=cfg['side_wall'])
    c.bridge_front_dropout_enabled=True
    c.reference_anchor=(0,4.2)
    bridge,reason=c._bridge_front_mode({'front':None},front=None,scan_ok=True,
        phase='entry',progress=0,entry_ready=True,target=2.1)
    assert not bridge
    assert reason=='front_unavailable'


def test_new_diagnostics_round_trip_and_old_fields_survive():
    row={'kind':'observation','points':[[1.,2.],[3.,4.]],'side_diagnostics':{},
         'front_diagnostics':{'selector':'side_guided','points':[[1.,2.]],'inliers':[[1.,2.]],
                              'excluded_points':[[3.,4.]],'roi_polygon':[[0,0],[1,1],[2,0]]}}
    compact=compact_observation(row)
    assert 'points_indices' in compact['front_diagnostics']
    assert expand_observation(compact)['front_diagnostics']==row['front_diagnostics']


def test_nominal_length_is_only_metadata_and_not_a_fixed_geometry_gate():
    assert load()['front_wall']['nominal_length_m']==4.2
    for length in (3.,4.2,7.):
        r=fit_guided_front(scene(length),corridor(),FRONT_DEFAULTS,1,30,{})
        assert r.distance_m==pytest.approx(length)


def test_create_map_configuration_also_carries_fusion_settings():
    from DynamicMapping3D.head_lidar.config import workflow_config
    cfg=load()
    assert workflow_config(cfg)['mapping']['head_front_fusion']==cfg['front_wall']


def test_mapping_hardware_uses_process_capture_and_closes_it(monkeypatch,tmp_path):
    from contextlib import nullcontext
    from DynamicMapping3D.head_lidar.hardware import HeadHardware,Hardware
    events=[]
    class Controller:
        def __init__(self,*args,**kw):self.front_guided=True;self.completed_legs=[]
        def run_segment(self,*args,**kw):return 'fake leg'
        def close_pose_sampling(self):events.append('pose close')
    class Recorder:
        def __init__(self,*args):events.append('recorder');self.cfg=args[1]
        def put(self,kind,**values):events.append('map stage '+values['phase'])
        def close(self,status):events.append('record close '+status)
    class Capture:
        def __init__(self,*args):pass
        def start(self):events.append('capture start')
        def read(self):return {}
        def close(self):events.append('capture close')
    monkeypatch.setattr('DynamicMapping3D.head_lidar.mapping.HeadMappingController',Controller)
    monkeypatch.setattr('DynamicMapping3D.head_lidar.capture.ProcessCaptureService',Capture)
    monkeypatch.setattr('DynamicMapping3D.head_lidar.recording.ProcessRunRecorder',Recorder)
    monkeypatch.setattr(Hardware,'close',lambda self:events.append('hardware close'))
    h=object.__new__(HeadHardware);h.experiment=load();h.experiment['log_dir']=str(tmp_path)
    h.stationary=False;h.startup={};h.wheel=None;h.front_capture=h.front_recorder=None
    h.ws=None;h.mapping_config={};h.cfg={'websocket_url':'synthetic://no-network'}
    h.log=SimpleNamespace(capture=lambda:nullcontext())
    h.s=SimpleNamespace(phase='MAPPING',local_map='dm3d_test',global_map='global_test')
    assert h.mapping_leg('mapping_s_to_a',1)=='fake leg'
    assert h.wheel.snapshot_reader()=={}
    assert h.wheel.bridge_front_dropout_enabled is False
    h.close()
    assert events==['recorder','capture start','pose close','capture close','map stage MAPPING','record close interrupted','hardware close']


@pytest.mark.parametrize('entry',[1,-1])
def test_process_capture_dropout_continues_until_strict_zone_and_returns_on_real_measurements(tmp_path,entry):
    from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld,SimController
    from DynamicMapping3D.head_lidar.tests.diagnostic_fake import FakeCapture
    from DynamicMapping3D.head_lidar.recording import RunRecorder
    class World(FakeWorld):
        def snapshot(self):
            out=super().snapshot()
            out['walls']=replace(out['walls'],valid=True,reason='ok',beside_sensor=self.entry*self.x>.1)
            return out
    class Capture(FakeCapture):
        def read(self):
            snap=super().read()
            if 2.<self.world.now<2.8:
                snap['front']=None;snap['front_error']='synthetic front dropout'
            return snap
    world=World(entry);c=SimController(world)
    c.front_guided=True;c.front_cfg=copy.deepcopy(FRONT_DEFAULTS)
    c.front_fitter=FrontFusionFitter(c.side_cfg,c.front_cfg,entry)
    cfg=load();cfg['simulation']=True
    rec=RunRecorder(tmp_path,cfg,c.config,clock=lambda:world.now)
    cap=Capture(c,rec);c.snapshot_reader=cap.read;c.diagnostics_recorder=rec
    try:
        result=c.run_segment('mapping_s_to_a',direction=entry)
        assert result['final_wall_m']==pytest.approx(.5,abs=.011)
        assert any(2.<t<2.8 for t,v,_ in c.commands)
        assert any(v!=0 for t,v,_ in c.commands if 2.<t<2.8)
        assert any(s.get('wait_reason')=='front_near_target_wait' for s in c.samples)
        assert all(s['speed_m_s']==0 for s in c.samples
                   if s.get('wait_reason')=='front_near_target_wait')
        result=c.run_segment('mapping_a_to_s',direction=-entry)
        assert result['final_wall_m']==pytest.approx(1.2,abs=.011)
        assert world.speed==0
    finally:
        cap.close();rec.close('completed')
