"""Map lifecycle and coordinates are checked without a real socket or vehicle."""
import copy
import json
import math
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
import pytest

from DynamicMapping3D.head_lidar.map_session import Session,relation,preview,initialization_pose
from DynamicMapping3D.head_lidar.map_workflow import Workflow
from DynamicMapping3D.head_lidar.map_handoff import MapHandoff
from DynamicMapping3D.head_lidar.hardware import make_workflow
from DynamicMapping3D.head_lidar.config import load,workflow_config
from DynamicMapping3D.head_lidar.main import main,run_mapping
from DynamicMapping3D.workflow import Workflow as OriginalWorkflow
from FirstAutoTestV8.core.geometry import transform_point


G=(10.,-4.,.3,.01,-.02,1.2)
S=(1.,2.,.2,.01,.02,-.4)
E=(1.15,2.08,.21,.01,.02,-.39)


class Clock:
    now=0.
    def __call__(self): return self.now
    def sleep(self,dt): self.now+=dt


class Log:
    def __init__(self): self.events=[];self.messages=[]
    def update(self,**kw): pass
    def record_event(self,event,**kw): self.events.append((event,kw))
    def say(self,message): self.messages.append(message)
    def capture(self): return nullcontext()


class FakeHardware:
    def __init__(self):
        self.calls=[];self.name='original';self.mode='3d';self.value=G
        self.moving=False;self.wrong_map=False;self.bad_init=False
    def attach(self,s): self.s=s
    def preflight(self,**kw): assert not self.moving
    def current(self):
        return dict(name=self.name,localization_dimension=self.mode,pose6d=self.value,
                    pose=dict(x=self.value[0],y=self.value[1],t=self.value[5]))
    def stopped(self): return not self.moving
    def pre_align(self): self.calls.append('align')
    def prepare_mapping(self): self.calls.append('prepare')
    def reserve_map(self): return 'dm3d_'+self.s.batch_id
    def start_mapping(self,**kw):
        self.calls.append('build');self.mode='building3d';self.value=S
    def mapping_pose(self): return self.value
    def mapping_leg(self,name,direction): self.calls.append((name,direction))
    def finish_mapping(self):
        self.calls.append('save');self.mode='idle';self.value=E;return E
    def switch_local(self,p):
        self.calls.append(('init',p));self.mode='3d'
        self.name='wrong' if self.wrong_map else self.s.local_map
        self.value=G if self.bad_init else p
        return dict(cmd='initPos3d_result',code=0,data=None)
    def initialization_feedback(self):
        return dict(available=True,map_name=self.name,statuCode=6,
                    pose6d=list(self.value),pose_probability=.42)
    def stop_owned_activity(self,**kw): self.calls.append('stop')
    def restore_global(self): self.calls.append('restore')
    def delete_map(self): self.calls.append('delete')


def make_case(tmp_path,entry=1):
    cfg=load();cfg.update(session=str(tmp_path/'session.json'),log_dir=str(tmp_path/'logs'),
                         compute_backend='python',entry_direction=entry)
    wc=workflow_config(cfg);clock=Clock();hw=FakeHardware()
    wc.update(stationary_hold_s=1.,confirmation_timeout_s=1.)
    wf=make_workflow(hw,wc,Log(),cfg,clock=clock,sleep=clock.sleep)
    return wf,hw,clock,cfg


@pytest.mark.parametrize('entry',[1,-1])
def test_mapping_only_two_legs_and_switch_uses_actual_nonzero_E(tmp_path,entry):
    wf,hw,clock,cfg=make_case(tmp_path,entry)
    wf.execute('create-map')
    assert [c for c in hw.calls if isinstance(c,tuple)]==[
        ('mapping_s_to_a',entry),('mapping_a_to_s',-entry)]
    assert wf.s.phase=='MAP_SAVED' and wf.s.global_s_3d==G and wf.s.local_s==S and wf.s.local_e==E
    assert len(OriginalWorkflow.legs)==4
    saved=Session.load(cfg['session'])
    assert saved.head_mapping['frame_relation']==relation((G[0],G[1],G[5]),S)
    wf.execute('switch-map')
    assert wf.s.phase=='LOCALIZED' and hw.calls[-1]==('init',E)
    assert 'restore' not in hw.calls and 'delete' not in hw.calls
    assert not wf.s.head_mapping['frame_relation']['independently_verified']


def test_stationary_keeps_new_map_without_alignment_motion_or_cleanup(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path)
    wf.execute('stationary-test')
    assert wf.s.stationary and wf.s.phase=='LOCALIZED'
    assert hw.calls==['prepare','build','save',('init',E)]
    assert wf.s.head_mapping['route']=='stationary'
    # E can differ from S. Initialization must use E, never S or hardcoded zero.
    assert wf.s.local_s==S and wf.s.local_e==E


def test_moving_before_initialization_is_blocked(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path)
    wf.execute('create-map');hw.moving=True
    with pytest.raises((RuntimeError,TimeoutError)): wf.execute('switch-map')
    assert wf.s.phase!='LOCALIZED'
    assert not any(c in hw.calls for c in ('restore','delete'))


@pytest.mark.parametrize('fault',['wrong_map','bad_init','feedback_missing'])
def test_post_ack_feedback_is_diagnostic_only(tmp_path,fault):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    before=clock.now
    if fault=='feedback_missing':
        def missing(): raise TimeoutError('no feedback')
        hw.initialization_feedback=missing
    else:setattr(hw,fault,True)
    wf.execute('switch-map')
    assert wf.s.phase=='LOCALIZED'
    assert wf.s.head_mapping['initialization']['command_accepted']
    assert wf.s.head_mapping['initialization']['quality_evaluated'] is False
    assert clock.now==before  # No post-init convergence wait.
    assert not any(c in hw.calls for c in ('restore','delete'))
    if fault=='feedback_missing':assert '[匹配度] 暂无反馈' in wf.log.messages


def test_fixed_start_z_preserves_raw_end_and_survives_session_reload(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    wf.s.local_e=E[:2]+(.95,)+E[3:]
    raw=wf.s.local_e
    wf.execute('switch-map')
    saved=Session.load(cfg['session']);record=saved.head_mapping['initialization']
    assert record['initial_pose6d']==list(E[:2]+(S[2],)+E[3:])
    assert saved.local_e==raw and record['raw_end_pose6d']==list(raw)
    assert record['z_source']=='local_s' and not record['quality_evaluated']


def test_missing_start_z_blocks_before_any_initialization(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map');wf.s.local_s=None
    with pytest.raises(ValueError,match='起始位姿S'):wf.execute('switch-map')
    assert not any(isinstance(c,tuple) and c[0]=='init' for c in hw.calls)


def test_historical_session_is_readable_but_cannot_resume_with_new_pose_policy(tmp_path):
    fixture=json.loads((Path(__file__).parent/'fixtures/initialization_timeout_20261107.json').read_text())
    wf,hw,clock,cfg=make_case(tmp_path)
    Path(cfg['session']).write_text(json.dumps(fixture['session']))
    wf.s=Session.load(cfg['session']);hw.attach(wf.s)
    hw.initialization_feedback=lambda:fixture['feedback']
    raw=wf.s.local_e
    assert abs(fixture['feedback']['pose6d'][2]-raw[2])>.05
    with pytest.raises(ValueError,match='旧会话'):
        wf.execute('switch-map')
    assert wf.s.local_e==raw
    assert not any(isinstance(c,tuple) and c[0]=='init' for c in hw.calls)


def test_fixed_z_seed_uses_existing_six_field_wire_format(tmp_path):
    from FirstAutoTestV8.transport.map3d_client import Map3DClient
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    client=Map3DClient(None,sse_url='unused');sent=[]
    def request(payload,command):
        sent.append(payload);return dict(cmd=command+'_result',code=0,data=None)
    client._request=request
    client.init_position(wf.s.local_map,initialization_pose(wf.s))
    assert sent==[dict(cmd='initPos3d',data=dict(x=E[0],y=E[1],z=S[2],roll=E[3],pitch=E[4],yaw=E[5]))]


def test_initialization_command_error_is_not_hidden(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    def rejected(p):raise RuntimeError('initPos3d rejected')
    hw.switch_local=rejected
    with pytest.raises(RuntimeError,match='initPos3d rejected'):wf.execute('switch-map')
    assert wf.s.phase=='SWITCHING_LOCAL'
    assert not wf.s.head_mapping['initialization']['command_accepted']


def test_save_failure_keeps_anchors_and_does_not_switch(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path)
    def fail(): raise TimeoutError('projection missing')
    hw.finish_mapping=fail
    with pytest.raises(TimeoutError): wf.execute('stationary-test')
    assert wf.s.local_s==S and wf.s.global_s_3d==G
    assert not any(isinstance(c,tuple) and c[0]=='init' for c in hw.calls)


def test_transform_inverse_and_known_point_agree_with_existing_geometry(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    p=(12.,-2.,.9)
    data=preview(Session.load(cfg['session']));frame=data['frame_relation']
    expected=transform_point(p,wf.s.global_s,(S[0],S[1],S[5]))
    a=frame['T_local_global'];b=frame['T_global_local']
    local=(a[0][0]*p[0]+a[0][1]*p[1]+a[0][2],a[1][0]*p[0]+a[1][1]*p[1]+a[1][2])
    assert local==pytest.approx(expected[:2],abs=1e-12)
    assert (b[0][0]*local[0]+b[0][1]*local[1]+b[0][2],
            b[1][0]*local[0]+b[1][1]*local[1]+b[1][2])==pytest.approx(p[:2],abs=1e-12)
    wf.s.local_e=G
    assert preview(wf.s)['frame_relation']==frame  # E cannot move the transform.


def test_preview_is_offline_and_does_not_load_cpp(tmp_path,monkeypatch,capsys):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network'))
    monkeypatch.setattr('DynamicMapping3D.head_lidar.compute.preflight',lambda *a:pytest.fail('compute'))
    assert main(['--stage','transform-preview','--session',cfg['session']])==0
    assert json.loads(capsys.readouterr().out)['local_E_6d']==list(E)


def test_corrupt_transform_or_batch_is_rejected(tmp_path):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    path=tmp_path/'session.json';data=json.loads(path.read_text())
    data['head_mapping']['frame_relation']['yaw_offset_rad']+=.1
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError): Session.load(path)


@pytest.mark.parametrize('fault',['map','pose','flag'])
def test_saved_end_metadata_is_validated_when_reloading(tmp_path,fault):
    wf,hw,clock,cfg=make_case(tmp_path);wf.execute('create-map')
    wf.s.head_mapping['saved_end']=dict(accepted=True,local_map=wf.s.local_map,
        after_save=dict(pose6d=E),wheel=dict(pose=[0.,0.,0.]))
    wf.s.save(cfg['session'])
    Session.load(cfg['session'])
    if fault=='map': wf.s.head_mapping['saved_end']['local_map']='other'
    elif fault=='pose': wf.s.head_mapping['saved_end']['after_save']['pose6d']=G
    else: wf.s.head_mapping['saved_end']['accepted']='true'
    wf.s.save(cfg['session'])
    with pytest.raises(ValueError): Session.load(cfg['session'])


class ParentHandoff:
    def prepare_mapping(self): pass
    def finish_mapping(self):
        # Exercise the actual shared save/projection/stop lifecycle.
        self.life._finish_mapping_3d(recorder=self.log)
        self.s.local_e=self.life.context.temp_localization_pose_3d
        return self.s.local_e
    def attach(self,s):
        self.s=s;self.life.context.temp_map_name=s.local_map


class Handoff(MapHandoff,ParentHandoff):
    def __init__(self,tmp_path):
        from DynamicMapping3D.config import load as base_config
        from FirstAutoTestV8.workflows.dynamic_single_box import DynamicSingleBoxWorkflow
        self.cfg=base_config();self.cfg['session']=str(tmp_path/'handoff.json')
        self.s=Session();self.s.local_map='dm3d_'+self.s.batch_id;self.s.head_mapping={};self.s.local_s=S
        self.log=Log();self.commands=[];self.xyz=S;self.wheel=(0.,0.,0.)
        self.mapping_config={'map_switch_timeout_s':1.};self.ready=False;self.reject=False
        self.clock=Clock();self._handoff_clock=self.clock;self._handoff_sleep=self.clock.sleep
        owner=self
        class Client:
            saved=False;projected=False
            def snapshot(self):
                owner.commands.append('snapshot');return dict(name='mapping_frame',pose6d=owner.xyz)
            def get_all_maps(self): return [owner.s.local_map] if self.saved else []
            def get_projection_maps(self): return [owner.s.local_map] if self.projected else []
            def save_mapping_map(self,name): owner.commands.append('saveMap3d');self.saved=True
            def save_projection(self,name):
                owner.commands.append('save2dProjection');self.projected=True
            def get_map_data(self,name): owner.commands.append('projection_read');return dict(data=dict(name=name))
            def end_mapping(self): owner.commands.append('stopBuild')
            def switch_map_fast(self,name,p):
                owner.commands.append(('startLocation3d',name));owner.ready=True
            def init_position(self,name,p):
                owner.commands.append(('initPos3d',p))
                if owner.reject:raise RuntimeError('initPos3d rejected')
                return dict(cmd='initPos3d_result',code=0,data=None)
        self.client=Client()
        self.life=DynamicSingleBoxWorkflow(None,map_client=self.client,config={'dynamic_single_box':{}},sleep=self.clock.sleep)
        self.life.context.temp_map_name=self.s.local_map
    def stopped(self): return True
    def _status(self): return {'statuCode':5}
    def _pose_guard(self):
        from DynamicMapping3D.head_lidar.map_handoff import _boot_id
        return dict(pose=list(self.wheel),received_at='test',boot_id=_boot_id(),
                    source='controller_table_0x100',frame=dict(epoch=self.s.head_mapping.get('pose_epoch',0)))
    def current(self):
        self.commands.append('read_ready')
        return dict(name=self.s.local_map,localization_dimension='3d' if self.ready else 'transition')


def test_real_save_protocol_stable_E_persisted_before_stop_and_seed(tmp_path):
    hw=Handoff(tmp_path);original=hw.client.snapshot
    def stop():
        persisted=json.loads((tmp_path/'handoff.json').read_text())
        assert persisted['head_mapping']['saved_end']['accepted']
        hw.commands.append('stopBuild')
    hw.client.end_mapping=stop
    result=hw.finish_mapping()
    assert hw.client.snapshot==original
    assert result==S
    assert hw.commands[:3]==['snapshot']*3
    assert hw.commands.index('saveMap3d')<hw.commands.index('save2dProjection')<hw.commands.index('projection_read')
    assert hw.commands[-4:]==['snapshot']*3+['stopBuild']
    hw.switch_local(result)
    assert hw.commands[-1]==('initPos3d',S)
    assert hw.commands[-2]=='read_ready'  # No map or pose polling after ACK.


def test_hardware_sends_fixed_start_z_after_readiness_without_mutating_E(tmp_path):
    hw=Handoff(tmp_path);hw.xyz=E;raw=hw.finish_mapping()
    response=hw.switch_local(raw)
    assert response==dict(cmd='initPos3d_result',code=0,data=None)
    assert hw.commands[-1]==('initPos3d',E[:2]+(S[2],)+E[3:])
    assert hw.s.local_e==E
    assert hw.s.head_mapping['saved_end']['after_save']['pose6d']==E


def test_hardware_propagates_command_rejection(tmp_path):
    hw=Handoff(tmp_path);raw=hw.finish_mapping();hw.reject=True
    with pytest.raises(RuntimeError,match='initPos3d rejected'):hw.switch_local(raw)


def test_readiness_timeout_never_sends_initialization(tmp_path):
    hw=Handoff(tmp_path);raw=hw.finish_mapping()
    hw.current=lambda:dict(name='wrong',localization_dimension='3d')
    with pytest.raises(TimeoutError,match='发送前'):hw.switch_local(raw)
    assert not any(isinstance(c,tuple) and c[0]=='initPos3d' for c in hw.commands)


@pytest.mark.parametrize('fault',['move','reset','seed','batch','missing','not_stopped'])
def test_saved_E_guard_blocks_wrong_seed_and_motion_before_any_init(tmp_path,fault):
    hw=Handoff(tmp_path);result=hw.finish_mapping()
    if fault=='move': hw.stopped=lambda:False
    elif fault=='reset': hw.s.head_mapping['saved_end']['pose_guard']['boot_id']='rebooted'
    elif fault=='seed': result=E
    elif fault=='batch': hw.s.head_mapping['saved_end']['local_map']='other'
    elif fault=='missing': hw.s.head_mapping.clear()
    else: hw.stopped=lambda:False
    with pytest.raises(RuntimeError): hw.switch_local(result)
    assert not any(isinstance(c,tuple) for c in hw.commands)


def test_save_frame_jump_is_recorded_and_never_accepted(tmp_path):
    hw=Handoff(tmp_path)
    save=hw.client.save_mapping_map
    def shifted(name): save(name);hw.xyz=G
    hw.client.save_mapping_map=shifted
    with pytest.raises(RuntimeError): hw.finish_mapping()
    assert hw.s.head_mapping['saved_end']['accepted'] is False
    assert 'stopBuild' not in hw.commands  # Normal failure cleanup owns stopping.
    assert hw.client.snapshot.__name__=='snapshot'


def test_initial_S_guard_detects_motion_while_starting_mapper(tmp_path):
    hw=Handoff(tmp_path);hw.prepare_mapping();hw.wheel=(.05,0.,0.)
    with pytest.raises(RuntimeError): hw.check_start_anchor()


@pytest.mark.parametrize('stage',['stationary-test','create-map'])
def test_new_stages_require_explicit_real_control_without_network(stage,monkeypatch):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network'))
    assert main(['--compute-backend','python','--stage',stage])==1


def test_auto_switch_flag_rejected_on_other_stage_without_network(monkeypatch):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network'))
    assert main(['--stage','stationary-test','--switch-after-save'])==1


@pytest.mark.parametrize('stage,auto_switch,expected_phase',[
    ('stationary-test',False,'LOCALIZED'),('create-map',False,'MAP_SAVED'),('create-map',True,'LOCALIZED')])
def test_cli_orchestration_passes_stationary_flag_and_keeps_session(tmp_path,monkeypatch,stage,auto_switch,expected_phase):
    wf,hw,clock,cfg=make_case(tmp_path)
    actual=[]
    class CliHardware(FakeHardware):
        def __init__(self,settings,log,*,experiment,stationary):
            super().__init__();self.stationary=stationary;actual.append(self)
        def close(self): self.calls.append('close')
    import DynamicMapping3D.head_lidar.hardware as module
    original=module.make_workflow
    def factory(*args,**kwargs):
        return original(*args,**kwargs,clock=clock,sleep=clock.sleep)
    monkeypatch.setattr(module,'make_workflow',factory)
    monkeypatch.setattr('socket.socket.connect',lambda *a,**k:pytest.fail('network'))
    args=SimpleNamespace(stage=stage,verbose=False,confirm_segments=False,switch_after_save=auto_switch)
    assert run_mapping(cfg,args,hardware_factory=CliHardware)==0
    result=Session.load(cfg['session'])
    assert result.phase==expected_phase
    assert actual[0].stationary==(stage=='stationary-test')
    assert not any(c in actual[0].calls for c in ('restore','delete'))
    assert actual[0].calls[-1]=='close'


@pytest.mark.parametrize('stage',['create-map','stationary-test','motion-test'])
@pytest.mark.parametrize('joined',[False,True])
def test_observer_suspends_for_both_new_mapping_stages(tmp_path,stage,joined):
    from DynamicMapping3D.head_lidar.dashboard_server import motion_process_active
    proc=tmp_path/'proc';pid=proc/'42';pid.mkdir(parents=True)
    args=['/usr/bin/python3','-m','DynamicMapping3D.head_lidar']
    args+=['--stage='+stage] if joined else ['--stage',stage]
    (pid/'cmdline').write_bytes(b'\0'.join(x.encode() for x in args)+b'\0')
    assert motion_process_active(proc)
    (pid/'cmdline').write_bytes(b'python\0-m\0DynamicMapping3D.head_lidar.dashboard_server\0')
    assert not motion_process_active(proc)


@pytest.mark.parametrize('phase,count,expected',[
    ('MAP_SAVED',2,'completed'),('LOCALIZED',2,'completed'),
    ('FAILED',2,'interrupted'),('MAPPING',1,'interrupted')])
def test_recorder_completion_uses_two_legs_and_map_phase(phase,count,expected):
    from DynamicMapping3D.head_lidar.hardware import HeadHardware
    hw=HeadHardware.__new__(HeadHardware);events=[]
    hw.front_capture=SimpleNamespace(close=lambda:events.append('capture_closed'))
    hw.front_recorder=SimpleNamespace(put=lambda *a,**kw:events.append(kw),
                                     close=lambda status:events.append(status))
    hw.wheel=SimpleNamespace(completed_legs=list(range(count)))
    hw.s=SimpleNamespace(phase=phase,local_map='new',global_map='old')
    hw._ros=None;hw._raw=SimpleNamespace(close=lambda:events.append('transport_closed'))
    hw.close()
    assert events[0]=='capture_closed' and events[-2:]==[expected,'transport_closed']


@pytest.mark.parametrize('payload',[
    {'cmd':'remoteControl'},{'cmd':'forkControl'},{'cmd':'table','command':'set'},
    {'cmd':'globalLocalize'},{'cmd':'relocalize'}])
def test_stationary_transport_cannot_write_motion_or_search(payload):
    from DynamicMapping3D.journal import SocketLog
    sent=[]
    raw=SimpleNamespace(send=lambda value:sent.append(value))
    log=SimpleNamespace(raw=lambda *a:None)
    transport=SocketLog(raw,log,stationary=True)
    with pytest.raises(RuntimeError): transport.send(json.dumps(payload))
    assert not sent
