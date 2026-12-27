"""One-second TABLE anchors and wheel-only interpolation, without vehicle writes."""
import copy
import math
import threading
import time
from types import SimpleNamespace

import pytest
from agv_base_driver.FirstAutoTestV8.second_box_motion import ImmediateEstimator
from agv_base_driver.FirstAutoTestV8.second_box_sampling import ControllerSampler, InputsNotReady
from test_second_box_motion import sample
from test_second_box_sampling import Peer


def anchor(t=0., progress=0., raw=None, seq=1, yaw=math.pi):
    s=sample(t,progress,raw,yaw=yaw)
    return dict(sequence=seq,map=s['table']['100'],wheel=s['table']['60'],
                stamp=s['stamp'],monotonic=t)


def tick(e,t,progress,a,*,speed=.1):
    s=sample(t,progress,yaw=a['map'][2],speed=speed)
    s['map_anchor']=copy.deepcopy(a)
    s['table']['100']=list(a['map'])
    s['sources']=dict(wheel=dict(observation_midpoint=s['stamp']))
    return e.update(s)


def test_first_sample_tracks_then_only_wheel_moves_for_a_full_second():
    e=ImmediateEstimator((2.,0.,math.pi),'6:map');a=anchor()
    for i in range(20):
        v=tick(e,i*.05,i*.005,a)
        assert v['stage']=='tracking' and v['valid'] and not v['qualified']
        assert v['raw_remaining']==pytest.approx(2.)
        assert v['estimated_remaining']==pytest.approx(2.-i*.005)
        assert v['anchor_stamp']==1000. and v['anchor_sequence']==1
    assert v['anchor_age_s']==pytest.approx(.95)


def test_new_anchor_corrects_map_without_reapplying_old_wheel_delta():
    e=ImmediateEstimator((2.,0.,math.pi),'6:map');a=anchor()
    for i in range(20):tick(e,i*.05,i*.005,a)
    a=anchor(1.,.1,raw=.12,seq=2)
    v=tick(e,1.,.1,a)
    assert v['estimated_remaining']==pytest.approx(1.88)
    assert v['anchor_correction_xy'][0]==pytest.approx(.02)
    assert v['map_match_residual_m']==pytest.approx(.02)
    assert tick(e,1.05,.105,a)['estimated_remaining']==pytest.approx(1.875)


def test_identical_map_new_read_reanchors_once_and_cache_does_not_refresh_age():
    e=ImmediateEstimator((2.,0.,math.pi),'6:map');a=anchor()
    for i in range(20):tick(e,i*.05,i*.005,a)
    a=anchor(1.,.1,raw=0.,seq=2)
    assert tick(e,1.,.1,a)['estimated_remaining']==pytest.approx(2.)
    v=tick(e,1.05,.105,a)
    assert v['estimated_remaining']==pytest.approx(1.995)
    assert v['anchor_age_s']==pytest.approx(.05) and v['anchor_stamp']==1001.
    a['stamp']+=.01
    with pytest.raises(ValueError,match='同一0x100'):tick(e,1.1,.11,a)


@pytest.mark.parametrize('yaw',[math.pi,-math.pi/2])
def test_frame_rotation_reverse_and_overshoot(yaw):
    target=(.01,0.,yaw) if yaw==math.pi else (0.,.01,yaw)
    e=ImmediateEstimator(target,'6:map');a=anchor(yaw=yaw)
    tick(e,0.,0.,a)
    v=tick(e,.05,.02,a)
    assert v['estimated_remaining']==pytest.approx(-.01)
    assert v['predicted_max_x']==pytest.approx(1.51)
    assert tick(e,.1,.015,a,speed=-.1)['estimated_remaining']==pytest.approx(-.005)


def test_immediate_has_no_entry_heading_cross_track_or_two_meter_gate():
    e=ImmediateEstimator((8.,2.,0.),'6:map')
    assert tick(e,0.,0.,anchor(yaw=1.))['stage']=='tracking'


@pytest.mark.parametrize('fault',['map','reset','stream','anchor','sequence'])
def test_immediate_retains_input_protections(fault):
    e=ImmediateEstimator((2.,0.,math.pi),'6:map');a=anchor()
    tick(e,0.,0.,a)
    if fault=='map':e.map_id='6:changed'
    if fault=='reset':
        with pytest.raises(ValueError,match='跳变'):tick(e,.05,3.,a)
    elif fault=='stream':
        with pytest.raises(ValueError,match='时间不连续'):tick(e,.6,.01,a)
    elif fault=='anchor':
        with pytest.raises(ValueError,match='1.5秒'):
            for i in range(1,33):tick(e,i*.05,i*.005,a)
    elif fault=='sequence':
        a['sequence']=0
        with pytest.raises(ValueError,match='序号倒退'):tick(e,.05,.005,a)
    else:
        with pytest.raises(ValueError,match='地图'):tick(e,.05,.005,a)
    assert e.stage=='fault'


def test_sampler_reads_map_one_hz_and_keeps_anchor_metadata_between_reads():
    peer=Peer();stop=threading.Event()
    sampler=ControllerSampler('unused',stop,peer.connect,map_period=1.)
    sampler.start();samples=[]
    try:
        until=time.monotonic()+1.3
        while time.monotonic()<until:
            start=time.monotonic()
            try:samples.append(sampler.read_motion())
            except InputsNotReady:pass
            stop.wait(max(0.,.05-(time.monotonic()-start)))
    finally:sampler.close()
    assert len(peer.motion_times)>=24
    assert sampler.map_sequence==2
    assert sum('100' in reads for reads in peer.motion_reads)==2
    assert all('60' in reads for reads in peer.motion_reads)
    assert {s['map_anchor']['sequence'] for s in samples}=={1,2}
    for seq in (1,2):
        group=[s for s in samples if s['map_anchor']['sequence']==seq]
        assert all(s['map_anchor']==group[0]['map_anchor'] for s in group)
        assert all(s['sources']['map']==group[0]['sources']['map'] for s in group)
        assert all(s['map_anchor']['wheel']==s['table']['60'] for s in group)
    assert samples[-1]['sources']['wheel']['sequence']>samples[-1]['sources']['map']['sequence']


def test_live_monitor_immediate_is_response_driven_without_20hz_sleep(monkeypatch):
    from agv_base_driver.FirstAutoTestV8 import second_box_motion as mod
    times=[]
    class FastSampler:
        def __init__(self,url,stop,*,map_period):
            assert map_period==1.
            self.stop=stop;self.anchor=None
        def start(self):pass
        def read_motion(self):
            time.sleep(.002)
            now=time.monotonic();stamp=time.time();times.append(now)
            if self.anchor is None:
                self.anchor=dict(sequence=1,map=[0.,0.,math.pi],wheel=[0.,0.,0.],
                    stamp=stamp,monotonic=now)
            if len(times)>=30:self.stop.set()
            return dict(map_id='map',map_anchor=self.anchor,stamp=stamp,monotonic=now,
                table={'60':[0.,0.,0.],'20':[0.]},status={'agvSpeed':{'x':0.,'t':0.}},
                sources={'wheel':{'observation_midpoint':stamp}})
        def close(self):pass
    monkeypatch.setattr(mod,'ControllerSampler',FastSampler)
    monitor=mod.MotionMonitor('unused',(1.,0.,math.pi),'map',mode='on',motion_start='immediate')
    monitor.thread.join(timeout=3);monitor.close()
    assert len(times)==30 and times[-1]-times[0]<.6
    assert monitor.snapshot()['valid']


@pytest.mark.parametrize('start,valid,accepted',[('immediate',True,True),
    ('immediate',False,False),('rolling',True,False)])
def test_supervisor_allows_unqualified_only_for_explicit_immediate(monkeypatch,start,valid,accepted):
    from agv_base_driver.FirstAutoTestV8 import second_box_supervisor as mod
    monkeypatch.setattr(mod,'validated_telemetry',lambda *a,**kw:dict(x=0.,target_x=10.))
    aborted=[]
    guard=SimpleNamespace(heartbeat=lambda *a:dict(armed=True,selected={'3d':True},
        automatic_release_available=False),abort=aborted.append)
    s=mod.Supervisor(guard,None,'token',map_id='map',session='test',version=1,
        start_pose=[0,0,0],motion_start=start)
    motion=dict(mode='on',valid=valid,stage='tracking',qualified=False)
    if accepted:assert s.step({}, {}, motion)['motion']==motion and not aborted
    else:
        with pytest.raises(RuntimeError,match='运动估计失效'):s.step({}, {}, motion)
        assert aborted


@pytest.mark.parametrize('reason', ['只读运动采样超时：TABLE', '运动输入超过0.3秒未更新'])
def test_supervisor_keeps_test_alive_during_recoverable_immediate_input_gap(monkeypatch,reason):
    from agv_base_driver.FirstAutoTestV8 import second_box_supervisor as mod
    monkeypatch.setattr(mod,'validated_telemetry',lambda *a,**kw:dict(x=0.,target_x=10.))
    aborted=[]
    guard=SimpleNamespace(heartbeat=lambda *a:dict(armed=True,selected={'3d':True}),abort=aborted.append)
    s=mod.Supervisor(guard,None,'token',map_id='map',session='test',version=1,
        start_pose=[0,0,0],motion_start='immediate')
    motion=dict(mode='on',valid=False,stage='fault',qualified=False,reason=reason)
    assert s.step({}, {}, motion)['motion']==motion and not aborted


def test_conservative_telemetry_keeps_detection_active_and_distance_invalid():
    from agv_base_driver.FirstAutoTestV8.second_box_policy import validated_telemetry
    pose=dict(received=10.,acquisition=0.,valid=True,binding_invalidated=False,
              map_id='map',reference_point='controller_table_0x100',x=0.,y=0.)
    dynamic=dict(received=10.,enabled=True,fault=False,evaluation_valid=True,mode='conservative',
                 map_id='map',session_id='run',box_index=2,target_version=1,phase='loading',
                 remaining_distance=.2,effective_max_x=2.205,target_x=1.,target_y=0.,
                 remaining_valid=False,motion_health='conservative')
    data=validated_telemetry(pose,dynamic,now=10.,expected_map='map',expected_session='run',
                             expected_version=1,start_pose=[0,0,0])
    assert data['valid'] and not data['remaining_valid'] and data['effective_max_x']==2.205
