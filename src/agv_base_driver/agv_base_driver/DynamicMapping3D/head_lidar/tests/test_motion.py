"""Independent motion on real state guards with fake transports only."""
import copy
from types import SimpleNamespace
import pytest
from DynamicMapping3D.head_lidar.config import load,motion_config
from DynamicMapping3D.head_lidar.main import main
from DynamicMapping3D.head_lidar.mapping import HeadMotionController,HeadMappingController
from DynamicMapping3D.head_lidar.motion import run_motion_trip,run_motion_test,responsive_threads
from DynamicMapping3D.head_lidar.tests.test_mapping_integration import (
    FakeWorld,FakeSocket,SimMotionController)


class Journal:
    def __init__(self): self.events=[];self.messages=[];self.latest={}
    def say(self,text): self.messages.append(text)
    def update(self,**kw): self.latest.update(kw)
    def record_event(self,event,**kw): self.events.append((event,kw))


def test_motion_scheduling_is_scoped_and_restored_on_failure():
    import sys
    previous=sys.getswitchinterval()
    with pytest.raises(RuntimeError):
        with responsive_threads():
            assert sys.getswitchinterval()<=.0005
            raise RuntimeError('cancelled')
    assert sys.getswitchinterval()==previous


@pytest.fixture
def motion_world(monkeypatch):
    world=FakeWorld(1)
    def status(ws):
        return {'movement':bool(world.speed),'agvSpeed':{'x':world.speed,'t':0},
                'inbuildmap':False,'statuCode':0,'errorcode':[]}
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',status)
    monkeypatch.setattr('FirstAutoTestV8.table_api.get_control_state',
                        lambda ws,**kw:{'nav_model':'FREE','result':1})
    # Any accidental transport use in these tests is a failure.
    monkeypatch.setattr('socket.socket.connect',lambda *a,**kw:pytest.fail('live network'))
    return world


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('cap',[.2,.05])
def test_motion_round_trip_waits_at_a_and_uses_signed_configurable_speed(motion_world,entry,cap):
    world=motion_world;world.entry=entry
    c=SimMotionController(world);c.side_cfg['speed_m_s']=cap
    log=Journal();confirmations=[];scans=[]
    def startup(): scans.append(world.x);return {'centerline':{'yaw':0}}
    def confirm():
        assert c.completed_legs==['mapping_s_to_a']
        assert world.speed==0 and c.command_ws is None
        assert c._radar_thread is None and c._command_thread is None
        assert world.entry*world.x>.6
        confirmations.append(world.x)
        world.sleep(30)  # Human delay must not cause cross-segment wheel timeout.
    results=run_motion_trip(c,startup,confirm,log)
    assert scans==[0] and len(confirmations)==1
    assert c.completed_legs==['mapping_s_to_a','mapping_a_to_s']
    assert abs(results[0]['final_wall_m']-.5)<=.011
    assert abs(results[1]['final_wall_m']-1.2)<=.011
    assert abs(world.x)<=.011 and world.speed==0
    assert max(abs(speed) for _,speed,_ in c.commands)==pytest.approx(cap)
    before=[speed for t,speed,_ in c.commands if t<30 and speed]
    after=[speed for t,speed,_ in c.commands if t>30 and speed]
    assert all(speed*entry>0 for speed in before)
    assert all(speed*entry<0 for speed in after)
    assert any(0<abs(speed)<cap for speed in before)
    assert c.side.target==pytest.approx(1.05) and world.gap_finished
    assert any(s.get('wait_reason')=='missing_side_wall' for s in c.samples)


def test_cancel_at_a_does_not_start_exit(motion_world):
    c=SimMotionController(motion_world)
    def cancel(): raise KeyboardInterrupt()
    with pytest.raises(KeyboardInterrupt):
        run_motion_trip(c,lambda:{},cancel,Journal())
    assert c.completed_legs==['mapping_s_to_a']
    assert motion_world.speed==0 and c.command_ws is None
    assert not any(speed<0 for _,speed,_ in c.commands)


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('leg',['entry','exit'])
def test_range_jump_past_endpoint_stops_without_reporting_completion(motion_world,entry,leg):
    world=motion_world;world.entry=entry
    c=SimMotionController(world);reader=c.snapshot_reader
    def jumping_range():
        snap=reader()
        progress=world.entry*world.x
        if leg=='entry' and progress>.6:
            snap['front'].distance_m=.47  # A target is .5; outside the stop tolerance.
        if leg=='exit' and c.completed_legs and progress<.2:
            snap['front'].distance_m=1.23  # S reference is 1.2.
        return snap
    c.snapshot_reader=jumping_range
    with pytest.raises(RuntimeError,match='越过终点容差'):
        run_motion_trip(c,lambda:{},lambda:None,Journal())
    assert c.completed_legs==([] if leg=='entry' else ['mapping_s_to_a'])
    assert world.speed==0 and c.command_ws is None
    assert c._command_thread is None and c._radar_thread is None


def test_stationary_front_jump_never_rebases_merely_because_frames_are_stable(motion_world):
    c=SimMotionController(motion_world)
    def sample(frame,value,travel=0):
        return c._front_distance({'scan_ok':True,'timestamp':frame*.1,'frame_id':str(frame),
                                  'front':SimpleNamespace(distance_m=value)},frame*.1,traveled_m=travel)
    for frame in range(1,4):result=sample(frame,2.423)
    assert result==pytest.approx(2.423)
    # Reproduce the logged large range change with no wheel movement. Even
    # many independent stable frames cannot turn it into a valid new target.
    for frame in range(4,34):
        assert sample(frame,.621) is None
        assert c._front_reject_reason=='front_range_discontinuity'
    assert c._front_accepted==pytest.approx(2.423)
    for frame in range(34,37):result=sample(frame,2.423)
    assert result==pytest.approx(2.423) and c._front_reject_reason is None


def test_front_change_can_recover_when_actual_wheel_travel_explains_it(motion_world):
    c=SimMotionController(motion_world)
    for frame in range(1,7):
        value,travel=(2.423,0) if frame<4 else (.621,1.802)
        result=c._front_distance({'scan_ok':True,'timestamp':frame*.1,'frame_id':str(frame),
            'front':SimpleNamespace(distance_m=value)},frame*.1,traveled_m=travel)
    assert result==pytest.approx(.621)


@pytest.mark.parametrize('distance',[.4,.5,.505,.51])
def test_insufficient_initial_front_range_rejects_before_nonzero_velocity(motion_world,distance):
    c=SimMotionController(motion_world);original=c.snapshot_reader
    def close_front():
        snap=original();snap['front'].distance_m=distance;return snap
    c.snapshot_reader=close_front
    with pytest.raises(RuntimeError,match='起点前墙距离不足'):
        c.run_segment('mapping_s_to_a',direction=1)
    assert not any(speed for _,speed,_ in c.commands)
    assert motion_world.x==0 and c.command_ws is None


def test_initial_scan_failure_stops_and_never_runs_entry(motion_world):
    c=SimMotionController(motion_world)
    def fail(): raise RuntimeError('scan failed')
    with pytest.raises(RuntimeError,match='scan failed'):
        run_motion_trip(c,fail,lambda:pytest.fail('confirmation reached'),Journal())
    c.stop();c._close()
    assert not any(speed for _,speed,_ in c.commands)
    assert not c.completed_legs


def test_vehicle_moved_while_waiting_at_a_does_not_reverse(motion_world):
    c=SimMotionController(motion_world)
    def move_at_a(): motion_world.x+=.1
    with pytest.raises(RuntimeError,match='vehicle moved'):
        run_motion_trip(c,lambda:{},move_at_a,Journal())
    assert c.completed_legs==['mapping_s_to_a']
    assert not any(speed<0 for _,speed,_ in c.commands)
    assert motion_world.speed==0


@pytest.mark.parametrize('failure',['scan_stale','front_missing'])
def test_moving_motion_stops_for_feedback_gap_and_recovers(motion_world,failure):
    c=SimMotionController(motion_world);reader=c.snapshot_reader
    gap=[None]
    def interrupted():
        snap=reader()
        if motion_world.x>.3 and gap[0] is None: gap[0]=motion_world.now
        if gap[0] is not None and motion_world.now-gap[0]<.8:
            if failure=='scan_stale': snap['timestamp']=motion_world.now-c.side_cfg['max_scan_age_s']-.1
            else: snap['front']=None
        return snap
    c.snapshot_reader=interrupted
    run_motion_trip(c,lambda:{},lambda:None,Journal())
    assert c.completed_legs==['mapping_s_to_a','mapping_a_to_s']
    assert motion_world.speed==0 and abs(motion_world.x)<.011
    assert any(s.get('wait_reason')=='front_unavailable' for s in c.samples)
    assert c.side.target==pytest.approx(1.05)


@pytest.mark.parametrize('state,expected',[
    ({'inbuildmap':True},'建图状态'),({'statuCode':5},'建图状态'),
    ({'emgstop':True},'急停'),({'issoftpause':True},'软急停'),
    ({'wheellock':True},'轮锁'),({'errorcode':[12345]},'错误码')])
def test_motion_state_protections_remain_active(motion_world,monkeypatch,state,expected):
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',
                        lambda ws:{'movement':False,'agvSpeed':{'x':0,'t':0},**state})
    with pytest.raises(RuntimeError,match=expected): SimMotionController(motion_world).preflight()


def test_active_route_is_rejected_without_motion(motion_world,monkeypatch):
    monkeypatch.setattr('FirstAutoTestV8.table_api.get_control_state',
                        lambda ws,**kw:{'action_exist':True})
    c=SimMotionController(motion_world)
    with pytest.raises(RuntimeError,match='活动路线'): c.preflight()
    assert c.commands==[]


def test_preflight_waits_minutes_for_alignment_to_settle_without_commands(motion_world,monkeypatch):
    c=SimMotionController(motion_world);events=[]
    c._terminal.emit=lambda text:None
    c._record=lambda event,**payload:events.append((event,payload))
    def status(ws):
        moving=motion_world.now<125
        return {'movement':int(moving),'agvSpeed':{'x':-.0046 if moving else 0.,'t':-.002 if moving else 0.}}
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',status)
    c.preflight()
    assert 126<=motion_world.now<127
    assert c.commands==[] and c.completed_legs==[]
    assert events[-1][0]=='head_standstill_confirmed'
    assert events[-1][1]['stable_s']>=1.-1e-9
    assert any(event=='head_standstill_wait' for event,_ in events)


def test_preflight_resets_stability_on_motion_and_missing_speed(motion_world,monkeypatch):
    c=SimMotionController(motion_world);c._terminal.emit=lambda text:None
    def status(ws):
        t=motion_world.now
        if .6<=t<1.: return {'movement':1,'agvSpeed':{'x':0,'t':0}}
        if 1.4<=t<1.8: return {'movement':0,'agvSpeed':{'x':None}}
        return {'movement':0,'agvSpeed':{'x':0,'t':0}}
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',status)
    c.preflight()
    assert motion_world.now>=2.8-1e-9 and c.commands==[]


def test_preflight_times_out_without_forcing_motion(motion_world,monkeypatch):
    c=SimMotionController(motion_world);c.standstill_wait_timeout_s=2
    c._terminal.emit=lambda text:None
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',
                        lambda ws:{'movement':1,'agvSpeed':{'x':.0046,'t':0}})
    with pytest.raises(RuntimeError,match='等待停稳超时'):c.preflight()
    assert motion_world.now==pytest.approx(2) and c.commands==[]


@pytest.mark.parametrize('failure',['fault','route','communication','cancel','recording'])
def test_preflight_wait_does_not_retry_faults_or_cancellation(motion_world,monkeypatch,failure):
    c=SimMotionController(motion_world);c._terminal.emit=lambda text:None
    def status(ws):
        if motion_world.now>=.6:
            if failure=='fault':return {'errorcode':[12345]}
            if failure=='communication':raise TimeoutError('feedback timeout')
            if failure=='cancel':raise KeyboardInterrupt()
        return {'movement':1,'agvSpeed':{'x':.0046,'t':0}}
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',status)
    if failure=='route':
        monkeypatch.setattr('FirstAutoTestV8.table_api.get_control_state',
            lambda ws,**kw:{'action_exist':True} if motion_world.now>=.6 else {'nav_model':'FREE','result':1})
    if failure=='recording':
        def check():
            if motion_world.now>=.6:raise RuntimeError('记录失败')
        c.diagnostics_recorder=SimpleNamespace(check=check,put=lambda *a,**kw:None)
    expected={'fault':Exception,'route':RuntimeError,'communication':TimeoutError,
              'cancel':KeyboardInterrupt,'recording':RuntimeError}[failure]
    with pytest.raises(expected):c.preflight()
    assert motion_world.now<1 and c.commands==[]


def test_standstill_wait_config_defaults_and_validation(tmp_path):
    import json
    assert load()['standstill_wait_timeout_s']==180
    p=tmp_path/'wait.json'
    for value in (300,0,-1,True,'180',float('inf')):
        p.write_text(json.dumps({'standstill_wait_timeout_s':value}))
        if value==300:assert load(p)['standstill_wait_timeout_s']==300
        else:
            with pytest.raises(ValueError,match='standstill_wait_timeout_s'):load(p)


@pytest.mark.parametrize('codes',[[10032],['10032'],10032])
def test_operator_10032_exception_retains_original_status(motion_world,monkeypatch,codes):
    status={'movement':0,'agvSpeed':{'x':0,'t':0},'errorcode':codes}
    before=copy.deepcopy(status)
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',lambda ws:status)
    c=SimMotionController(motion_world)
    c.preflight()
    assert c._status() is status and status==before


@pytest.mark.parametrize('extra,expected',[
    ({'errorcode':[10032,12345]},'错误码'),
    ({'errcode':12345},'错误码'),
    ({'emgstop':True},'急停'),({'issoftpause':True},'软急停'),
    ({'wheellock':True},'轮锁')])
def test_10032_never_masks_other_faults(motion_world,monkeypatch,extra,expected):
    status={'movement':0,'agvSpeed':{'x':0,'t':0},'errorcode':[10032],**extra}
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wall.get_agv_status',lambda ws:status)
    with pytest.raises(RuntimeError,match=expected): SimMotionController(motion_world).preflight()


def test_rotation_validation_filters_only_10032_without_mutating_input():
    from DynamicMapping3D.head_lidar.status_policy import without_10032
    status={'errorcode':'[10032, 12345]','errcode':10032,'emgstop':True}
    before=copy.deepcopy(status)
    assert without_10032(status)=={'errorcode':[12345],'errcode':[],'emgstop':True}
    assert status==before


def test_mapping_requires_real_map_state_and_motion_disallows_extra_legs(motion_world):
    c=SimMotionController(motion_world)
    assert c._mapping_status()['statuCode']==0
    with pytest.raises(RuntimeError,match='建图状态'):
        HeadMappingController._mapping_status(c)
    with pytest.raises(ValueError): c.run_segment('mapping_s_to_c',direction=-1)


@pytest.mark.parametrize('argv',[
    ['--stage','motion-test'],['--mode','control','--stage','motion-test'],
    ['--real','--stage','motion-test']])
def test_motion_cli_requires_explicit_control_and_real(motion_world,argv):
    assert main(argv)==1


def test_default_speed_and_motion_config_does_not_mutate_legacy():
    from FirstAutoTestV8.config import CONFIG
    before=copy.deepcopy(CONFIG)
    cfg=load();settings=motion_config(cfg)
    assert cfg['side_wall']['speed_m_s']==.2
    assert settings['wall_distance_targets_m']['A']==2.1
    assert settings['wall_distance_control']['segment_timeout_s']==180
    settings['wall_distance_targets_m']['A']=9
    assert CONFIG==before


def test_real_cli_dispatches_motion_without_mapping_adapter(motion_world,monkeypatch):
    calls=[]
    monkeypatch.setattr('DynamicMapping3D.head_lidar.motion.run_motion_test',
                        lambda cfg,args:calls.append((cfg,args.stage)) or 0)
    monkeypatch.setattr('DynamicMapping3D.head_lidar.main.run_mapping',
                        lambda *a,**kw:pytest.fail('mapping adapter constructed'))
    assert main(['--mode','control','--real','--stage','motion-test'])==0
    assert calls[0][1]=='motion-test'


@pytest.mark.parametrize('outcome',['success','scan_failure','cancel_at_a','entry_failure'])
def test_full_motion_runner_has_no_map_session_or_lifecycle_and_always_cleans_up(
        motion_world,monkeypatch,tmp_path,outcome):
    from DynamicMapping3D.adapters import Hardware
    from DynamicMapping3D.session import Session
    from DynamicMapping3D.workflow import Workflow
    from DynamicMapping3D.journal import Journal as RealJournal
    # Keep the real logger and endpoint lock. Trap creation of any map owner.
    def forbidden(*a,**kw): pytest.fail('map/session/lifecycle was constructed')
    monkeypatch.setattr(Hardware,'__init__',forbidden)
    monkeypatch.setattr(Workflow,'__init__',forbidden)
    monkeypatch.setattr(Session,'__init__',forbidden)
    monkeypatch.setattr('DynamicMapping3D.locking.check_legacy_processes',lambda:None)
    sockets=[];controllers=[];loggers=[]
    def connect(*a,**kw):
        ws=FakeSocket();sockets.append(ws);return ws
    monkeypatch.setattr('websocket.create_connection',connect)
    def journal(directory,**kw):
        obj=RealJournal(directory,**kw);loggers.append(obj);return obj
    monkeypatch.setattr('DynamicMapping3D.journal.Journal',journal)
    def make_controller(ws,settings,**kw):
        c=SimMotionController(motion_world)
        c.recorder=kw['recorder']
        if outcome=='entry_failure':
            original=c._mapping_status
            def status():
                if motion_world.x>.2: raise RuntimeError('manual stop during entry')
                return original()
            c._mapping_status=status
        controllers.append(c);return c
    def scan(cfg,settings,**kw):
        assert kw['align'] is True and motion_world.speed==0
        assert cfg['log_dir'].startswith(str(tmp_path/'logs'))
        if outcome=='scan_failure': raise RuntimeError('cannot scan carriage')
        return {'centerline':{'x':0,'y':0,'yaw':0},'entry_direction':1}
    confirmed=[]
    def confirm():
        confirmed.append(True)
        if outcome=='cancel_at_a': raise KeyboardInterrupt()
    cfg=load();cfg['session']=str(tmp_path/'session_must_not_exist.json')
    cfg['log_dir']=str(tmp_path/'logs')
    code=run_motion_test(cfg,SimpleNamespace(verbose=False),controller_factory=make_controller,
                         startup_prepare=scan,confirm=confirm,
                         viewer_start=lambda *a:'http://fake-read-only/',
                         capture_factory=FakeTripCapture)
    assert code==({'success':0,'cancel_at_a':130}.get(outcome,1))
    assert all(ws.closed for ws in sockets)
    c=controllers[0]
    assert c.command_ws is None and c._radar_thread is None and c._command_thread is None
    assert motion_world.speed==0
    assert loggers[0]._detail.closed
    assert not (tmp_path/'session_must_not_exist.json').exists()
    assert confirmed==([True] if outcome in ('success','cancel_at_a') else [])
    assert len(c.completed_legs)==({'success':2,'cancel_at_a':1}.get(outcome,0))
    assert all(not any(message.get('cmd','') in ('buildMap3d','saveMap3d','startLocation3d')
                       for message in ws.sent) for ws in sockets)


class FakeTripCapture:
    def __init__(self,controller,recorder): self.read=controller.snapshot_reader
    def start(self): pass
    def close(self): pass
