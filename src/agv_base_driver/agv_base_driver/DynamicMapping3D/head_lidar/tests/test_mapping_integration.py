"""Real segment loop and stop confirmation on deterministic fake I/O."""
import copy
import json
import math
import threading
from types import SimpleNamespace
import pytest
from DynamicMapping3D.head_lidar.config import SIDE_DEFAULTS,load
from DynamicMapping3D.head_lidar.geometry import Walls
from DynamicMapping3D.head_lidar.mapping import HeadMappingController,HeadMotionController
from DynamicMapping3D.head_lidar.main import main

class FakeSocket:
    def __init__(self): self.sent=[];self.closed=False
    def send(self,text): self.sent.append(json.loads(text))
    def close(self): self.closed=True

class FakeWorld:
    def __init__(self,entry):
        self.now=0.;self.x=0.;self.entry=entry;self.speed=0.;self.controller=None
        self.gap_started=None;self.gap_finished=False
    def sleep(self,dt):
        self.x+=self.speed*dt;self.now+=dt
    def pose(self,*args,**kw):
        self.sleep(.001)  # A new wheel-feedback reception, never the same sample twice.
        return {'x':self.x,'y':0.,'yaw':0.,'received_at':self.now}
    def snapshot(self):
        progress=self.entry*self.x
        side_valid=progress>.10
        if progress>.3 and not self.gap_finished:
            if self.gap_started is None: self.gap_started=self.now
            if self.now-self.gap_started<.8: side_valid=False
            else: self.gap_finished=True
        w=Walls(str(self.now),self.now,side_valid,'ok' if side_valid else 'missing_side_wall',
                1.05,1.05,2.1,0,0,50,50,.001,True)
        return {'scan_ok':True,'timestamp':self.now,'frame_id':str(self.now),'walls':w,
                'front':SimpleNamespace(distance_m=1.2-progress),'freshness_basis':'synthetic_test'}

class SimulationIO:
    def __init__(self,world,**kw):
        self.world=world;self.commands=[];self.samples=[]
        super().__init__(None,{
            'map_dimension':'3d','wall_distance_targets_m':{'A':.5},
            'wall_distance_control':{'control_period_s':.1,'distance_tolerance_m':.01,
                'stable_samples':3,'segment_timeout_s':180,'command_keepalive':False},
            'wheel_mapping':{'exit_past_start_m':.15,'entry_distance_limits_enabled':False}},
            side_config=copy.deepcopy(SIDE_DEFAULTS),entry_direction=world.entry,
            command_ws=FakeSocket(),pose_reader=world.pose,snapshot_reader=world.snapshot,
            clock=lambda:world.now,sleep=world.sleep,**kw)
        world.controller=self
    def fake_status(self):
        return {'movement':bool(self.world.speed),'agvSpeed':{'x':self.world.speed}}
    def _open(self):
        if self.command_ws is None: self.command_ws=FakeSocket()
    def _send(self,speed,steering):
        super()._send(speed,steering)
        self.world.speed=speed;self.commands.append((self.world.now,speed,steering))
    def _sample(self,now,summary,**payload): self.samples.append(payload)

class SimController(SimulationIO,HeadMappingController):
    _mapping_status=SimulationIO.fake_status

class SimMotionController(SimulationIO,HeadMotionController):
    pass

@pytest.mark.parametrize('entry',[1,-1])
def test_real_four_segment_loop_with_wall_loss_and_recovery(entry):
    world=FakeWorld(entry);controller=SimController(world)
    results=[]
    for name,direction in [('mapping_s_to_a',entry),('mapping_a_to_s',-entry),
                           ('mapping_s_to_c',-entry),('mapping_c_to_s',entry)]:
        results.append(controller.run_segment(name,direction=direction))
        assert world.speed==0
        assert controller._radar_thread is None and controller._command_thread is None
        assert controller.command_ws is None
    assert len(controller.completed_legs)==4
    assert controller.side.target==pytest.approx(1.05)
    assert world.gap_finished
    states=[x.get('side',{}).get('state') for x in controller.samples if x.get('side')]
    assert 'INITIAL_STRAIGHT' in states and 'WAIT_WALL' in states
    assert 'WALL_TRACKING' in states and 'OUTSIDE_STRAIGHT' in states
    assert any(x.get('wait_reason')=='missing_side_wall' for x in controller.samples)
    assert abs(results[0]['final_wall_m']-.5)<=.011
    assert abs(results[1]['final_wall_m']-1.2)<=.011
    assert results[1]['target_wall_m']==pytest.approx(1.2)
    assert results[2]['target_longitudinal_m']==pytest.approx(-entry * .15)
    assert results[3]['target_longitudinal_m']==pytest.approx(0.)
    assert abs(results[-1]['longitudinal_m'])<.005
    assert max(abs(command[1]) for command in controller.commands)<=.2

@pytest.mark.parametrize('entry',[1,-1])
def test_sasc_exits_continuously_to_absolute_x_with_side_wall_fallback(entry):
    world=FakeWorld(entry)
    controller=SimController(world)
    controller.config['head_route']='SASC'
    controller.config['head_c_map_x_m']=-entry*.8
    controller.segment_names=('mapping_s_to_a','mapping_a_to_c')
    controller.run_segment('mapping_s_to_a',direction=entry)
    world.gap_finished=True
    result=controller.run_segment('mapping_a_to_c',direction=-entry)
    assert controller.completed_legs==['mapping_s_to_a','mapping_a_to_c']
    assert abs(world.x+entry*.8)<=.011
    assert result['target_map_x_m']==pytest.approx(-entry*.8)
    assert world.speed==0

def test_sasc_rejects_target_on_wrong_x_side():
    world=FakeWorld(1); controller=SimController(world)
    controller.config['head_route']='SASC'
    controller.config['head_c_map_x_m']=.8
    controller.segment_names=('mapping_s_to_a','mapping_a_to_c')
    controller.run_segment('mapping_s_to_a',direction=1)
    with pytest.raises(RuntimeError,match='C点X不在出库方向'):
        controller.run_segment('mapping_a_to_c',direction=-1)
    assert world.speed==0

def test_front_failure_stops_instead_of_continuing_without_endpoint():
    world=FakeWorld(1);controller=SimController(world)
    controller.control['segment_timeout_s']=1
    snapshot=world.snapshot
    def missing_front():
        value=snapshot();value['front']=None;return value
    controller.snapshot_reader=missing_front
    with pytest.raises(TimeoutError): controller.run_segment('mapping_s_to_a',direction=1)
    assert not any(speed for _,speed,_ in controller.commands)
    assert world.x==0 and world.speed==0

def test_transport_stale_stop_preserves_trip_and_times_out_cleanly():
    world=FakeWorld(1);controller=SimController(world)
    controller.control['segment_timeout_s']=1
    controller.snapshot_reader=lambda:{'scan_ok':False,'error':'disconnected'}
    with pytest.raises(TimeoutError): controller.run_segment('mapping_s_to_a',direction=1)
    assert world.speed==0
    assert controller.command_ws is None and controller._command_thread is None

def test_soft_stop_status_raises_and_zero_is_sent():
    world=FakeWorld(1);controller=SimController(world)
    count=[0];original=controller._mapping_status
    def status():
        count[0]+=1
        if count[0]>10: raise RuntimeError('manual soft stop')
        return original()
    controller._mapping_status=status
    with pytest.raises(RuntimeError,match='manual soft stop'):
        controller.run_segment('mapping_s_to_a',direction=1)
    assert world.speed==0 and controller.commands[-1][1]==0

def test_wrong_segment_order_and_wrong_signed_direction_rejected_before_motion():
    controller=SimController(FakeWorld(-1))
    with pytest.raises(ValueError): controller.run_segment('mapping_a_to_s',direction=1)
    with pytest.raises(ValueError): controller.run_segment('mapping_s_to_a',direction=1)
    assert controller.commands==[]

def test_cli_requires_explicit_control_and_real_without_connecting(monkeypatch):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network connection attempted'))
    assert main(['--stage','create-map'])==1
    assert main(['--mode','control','--stage','create-map'])==1
    assert main(['--mode','control'])==1

def test_cli_replay_is_offline_even_with_control_config(tmp_path,monkeypatch,capsys):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network connection attempted'))
    p=tmp_path/'scan.jsonl'
    p.write_text(json.dumps({'timestamp':0,'points':[[1,1],[2,2]]})+'\n')
    assert main(['--mode','control','--replay',str(p)])==0
    assert '"commands_sent": false' in capsys.readouterr().out

@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('laser_yaw',[0,.3,-.3])
def test_front_patch_handles_full_scan_seam_and_upstream_yaw(entry,laser_yaw):
    controller=SimController(FakeWorld(entry))
    controller.control.update(front_wall_selector='patch_plane',sector_half_angle_deg=5,wall_patch_min_points=10)
    count=1440;increment=2*math.pi/count;values=[]
    for i in range(count):
        angle=-math.pi+i*increment+laser_yaw
        projection=entry*math.cos(angle)
        values.append(3000/projection if projection>.5 else math.inf)
    packet={'angle_start':-math.pi,'increment':increment,'scan':values,'range_min':.05,
            'range_max':30,'laser_offset':{'x':.94,'y':.2,'yaw':laser_yaw}}
    result=controller._front_estimate(packet)
    assert result.distance_m==pytest.approx(3,abs=1e-6)
    assert result.point_count>=39
    assert packet['laser_offset']['yaw']==laser_yaw

@pytest.mark.parametrize('chassis_stale',[True,False])
def test_keepalive_sends_zero_when_control_loop_cannot_refresh_feedback(monkeypatch,chassis_stale):
    controller=SimController(FakeWorld(1))
    controller.world.now=10
    controller._desired_command=(.05,.02)
    controller._radar_active=True
    controller._last_feedback_received=0 if chassis_stale else 10
    controller._scan_health_at=0
    sent=[]
    monkeypatch.setattr('FirstAutoTestV8.route_control.remoteControl',lambda ws,*args:sent.append(args))
    class SingleTick:
        count=0
        def wait(self,period):
            self.count+=1
            return self.count>1
    controller._command_keepalive_loop(SingleTick())
    assert sent==[(0.,0.,0.)]
    assert controller._desired_command==(0.,0.)
    assert (controller._command_error is not None)==chassis_stale

@pytest.mark.parametrize('age',[.6,.9,1.0,1.01])
def test_front_range_and_keepalive_share_one_second_scan_window(monkeypatch,age):
    controller=SimController(FakeWorld(1))
    # First establish a reliable front reference from independent frames.
    for t in (0,.25,.5):
        snap={'scan_ok':True,'timestamp':t,'frame_id':str(t),
              'front':SimpleNamespace(distance_m=3.)}
        front=controller._front_distance(snap,t,traveled_m=0)
    assert front==3.
    controller.world.now=.5+age
    front=controller._front_distance(snap,controller.world.now,traveled_m=0)
    assert front==(3. if age<=1.0 else None)
    controller._desired_command=(.2,.02)
    controller._radar_active=True
    controller._last_feedback_received=controller.world.now
    controller._scan_health_at=.5
    sent=[]
    monkeypatch.setattr('FirstAutoTestV8.route_control.remoteControl',lambda ws,*args:sent.append(args))
    class SingleTick:
        count=0
        def wait(self,period):
            self.count+=1
            return self.count>1
    controller._command_keepalive_loop(SingleTick())
    assert sent==([(.2,.02,0.)] if age<=1.0 else [(0.,0.,0.)])
    assert controller._command_error is None

@pytest.mark.parametrize('entry',[1,-1])
def test_original_workflow_saves_map_then_switches_localization_with_new_controller(tmp_path,entry):
    from DynamicMapping3D.head_lidar.config import workflow_config
    from DynamicMapping3D.head_lidar.hardware import make_workflow
    from DynamicMapping3D.workflow import Workflow
    cfg=load();cfg['entry_direction']=entry;cfg['session']=str(tmp_path/'session.json')
    wc=workflow_config(cfg)
    world=FakeWorld(entry);controller=SimController(world);events=[]
    class Journal:
        def update(self,**kw): pass
        def say(self,message): pass
        def record_event(self,name,**kw): events.append(name)
    class Hardware:
        localized=False
        def attach(self,session): self.session=session
        def preflight(self,**kw): assert world.speed==0
        def pre_align(self): events.append('scan_and_align')
        def current(self):
            if self.localized:
                return {'name':self.session.local_map,'localization_dimension':'3d',
                        'pose6d':self.session.local_e}
            return {'name':'global_test','localization_dimension':'3d',
                    'pose6d':(0.,0.,.3,.01,-.02,.1),'pose':{'x':0,'y':0,'t':.1}}
        def prepare_mapping(self): events.append('prepare_mapping')
        def reserve_map(self): return 'dm3d_'+self.session.batch_id
        def start_mapping(self,**kw): events.append('start_mapping')
        def stopped(self): return world.speed==0
        def mapping_pose(self): return (world.x,0,0,0,0,0)
        def mapping_leg(self,name,direction): controller.run_segment(name,direction=direction)
        def finish_mapping(self):
            assert len(controller.completed_legs)==2 and world.speed==0
            events.append('save_3d_and_projection')
            return self.mapping_pose()
        def switch_local(self,pose):
            assert events[-1]=='dm3d_switching_local'
            self.localized=True;events.append('switch_localization')
    hw=Hardware()
    workflow=make_workflow(hw,wc,Journal(),cfg,clock=lambda:world.now,sleep=world.sleep)
    workflow.execute('create-map')
    assert workflow.s.phase=='MAP_SAVED'
    assert workflow.s.global_map=='global_test' and workflow.s.local_e is not None
    assert events.index('scan_and_align')<events.index('dm3d_global_recorded')<events.index('start_mapping')
    assert 'save_3d_and_projection' in events
    assert not hw.localized
    workflow.execute('switch-map')
    assert workflow.s.phase=='LOCALIZED' and hw.localized
    assert Workflow.legs[0][1]==1  # Per-instance direction injection preserves the original entry.
