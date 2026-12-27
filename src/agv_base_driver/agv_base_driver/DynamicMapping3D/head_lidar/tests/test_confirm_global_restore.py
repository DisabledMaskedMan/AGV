"""CLI confirmation is offline until the operator releases it."""
from types import SimpleNamespace
import builtins
import pytest
from DynamicMapping3D.head_lidar.main import main, run_mapping
from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready
from DynamicMapping3D.head_lidar import service


def args(confirm=True,stage='restore-global'):
    return SimpleNamespace(stage=stage,confirm_before_global_restore=confirm,config='config.json',
        switch_after_save=False,confirm_segments=False,confirm_global_localization=False,verbose=False)


def test_wait_then_read_after_operator_move(tmp_path,monkeypatch,capsys):
    flow,cfg=ready(tmp_path);before=flow.s.batch_id
    device={'pose':(0.,0.),'calls':[]}
    def prompt(text):
        assert device['calls']==[]
        device['pose']=(4.,3.)  # user moved while the CLI was waiting
        return ''
    def fake_run(cfg,stage,**kwargs):
        device['calls'].append((stage,device['pose'],kwargs['expected_batch_id']))
    monkeypatch.setattr(builtins,'input',prompt);monkeypatch.setattr(service,'run_operation',fake_run)
    assert run_mapping(cfg,args())==0
    assert device['calls']==[('restore-global',(4.,3.),before)]
    output=capsys.readouterr().out
    assert flow.s.local_map in output and flow.s.global_map in output and str(tmp_path/'session.json') in output


def test_interrupt_and_eof_do_not_run_restore(tmp_path,monkeypatch):
    flow,cfg=ready(tmp_path);calls=[]
    monkeypatch.setattr(service,'run_operation',lambda *a,**kw:calls.append(True))
    def interrupt(prompt):raise KeyboardInterrupt()
    monkeypatch.setattr(builtins,'input',interrupt)
    assert run_mapping(cfg,args())==130 and calls==[]
    def eof(prompt):raise EOFError()
    monkeypatch.setattr(builtins,'input',eof)
    with pytest.raises(EOFError):run_mapping(cfg,args())
    assert calls==[]


def test_bad_session_or_wrong_controller_fails_before_prompt(tmp_path,monkeypatch):
    flow,cfg=ready(tmp_path);calls=[]
    monkeypatch.setattr(builtins,'input',lambda p:calls.append('input'))
    monkeypatch.setattr(service,'run_operation',lambda *a,**kw:calls.append('run'))
    flow.s.head_mapping['api_environment']={'websocket_url':'ws://different:6060'};flow.save()
    with pytest.raises(ValueError,match='控制器地址'):run_mapping(cfg,args())
    assert calls==[]


def test_without_flag_keeps_existing_no_prompt(tmp_path,monkeypatch):
    flow,cfg=ready(tmp_path);calls=[]
    monkeypatch.setattr(builtins,'input',lambda p:pytest.fail('unexpected prompt'))
    monkeypatch.setattr(service,'run_operation',lambda *a,**kw:calls.append(kw))
    assert run_mapping(cfg,args(False))==0
    assert calls[0]['expected_batch_id'] is None


def test_option_rejects_other_stages_before_device_use():
    assert main(['--stage','create-map','--confirm-before-global-restore'])==1


def test_cli_accepts_full_create_switch_and_confirm(monkeypatch):
    import DynamicMapping3D.head_lidar.main as cli
    from DynamicMapping3D.head_lidar import compute
    captured=[]
    monkeypatch.setattr(compute,'preflight',lambda backend:{'backend':backend})
    monkeypatch.setattr(cli,'run_mapping',lambda cfg,args,**kw:(captured.append(args) or 0))
    assert cli.main(['--mode','control','--real','--stage','create-map','--switch-after-save',
                     '--confirm-before-global-restore'])==0
    assert captured[0].switch_after_save and captured[0].confirm_before_global_restore


def test_full_create_wait_move_then_restore_with_same_batch(tmp_path,monkeypatch):
    cfg={'session':str(tmp_path/'new.json')};calls=[];position=[0.]
    result=SimpleNamespace(session_path=cfg['session'],batch_id='batch-1',local_map='local',global_map='global',initialization_accepted=True)
    opts=args(True,'create-map');opts.switch_after_save=True
    def operation(config,stage,**kwargs):
        calls.append((stage,position[0],kwargs.get('expected_batch_id')))
        return result
    def confirm(prompt):
        assert calls == [('create-map',0.,None)]
        position[0]=2.5
        return ''
    monkeypatch.setattr(service,'run_operation',operation);monkeypatch.setattr(builtins,'input',confirm)
    assert run_mapping(cfg,opts)==0
    assert calls==[('create-map',0.,None),('restore-global',2.5,'batch-1')]


def test_full_create_interrupt_at_prompt_does_not_restore(monkeypatch,tmp_path):
    cfg={'session':str(tmp_path/'new.json')};calls=[];opts=args(True,'create-map');opts.switch_after_save=True
    result=SimpleNamespace(session_path=cfg['session'],batch_id='batch-1',local_map='local',global_map='global',initialization_accepted=True)
    monkeypatch.setattr(service,'run_operation',lambda cfg,stage,**kw:(calls.append(stage) or result))
    def interrupt(prompt):raise KeyboardInterrupt()
    monkeypatch.setattr(builtins,'input',interrupt)
    assert run_mapping(cfg,opts)==130
    assert calls==['create-map']


def test_full_create_failed_local_initialization_never_prompts_or_restores(monkeypatch,tmp_path):
    cfg={'session':str(tmp_path/'new.json')};calls=[];opts=args(True,'create-map');opts.switch_after_save=True
    result=SimpleNamespace(session_path=cfg['session'],batch_id='batch-1',local_map='local',global_map='global',initialization_accepted=False)
    monkeypatch.setattr(service,'run_operation',lambda cfg,stage,**kw:(calls.append(stage) or result))
    monkeypatch.setattr(builtins,'input',lambda prompt:pytest.fail('unexpected prompt'))
    with pytest.raises(ValueError,match='局部地图初始化'):run_mapping(cfg,opts)
    assert calls==['create-map']


def test_real_service_full_flow_with_fake_hardware_reads_moved_pose(monkeypatch,tmp_path):
    from DynamicMapping3D.head_lidar.tests.test_map_handoff import make_case, FakeHardware
    from DynamicMapping3D.head_lidar.map_session import Session
    from DynamicMapping3D.head_lidar import hardware
    import DynamicMapping3D.locking as locking
    flow,_,clock,cfg=make_case(tmp_path)
    cfg['websocket_url']='ws://offline-confirm-test.invalid:6060'
    moved=[2.,3.,.2,.01,.02,.4]; events=[]
    class Hardware(FakeHardware):
        def __init__(self,settings,log,*,experiment,stationary):
            super().__init__();events.append('open')
        def close(self):events.append('close')
        def capture_global_return(self):
            events.append(('capture',tuple(moved)))
            return {'pose6d':list(moved),'map_name':self.s.local_map}
        def restore_global_at_current(self,record):
            assert record['local_pose6d']==list(moved)
            events.append('init-global');self.name=self.s.global_map;self.value=tuple(record['initial_pose6d'])
            return {'cmd':'initPos3d_result','code':0}
    original=hardware.make_workflow
    monkeypatch.setattr(hardware,'make_workflow',lambda *a,**kw:original(*a,**kw,clock=clock,sleep=clock.sleep))
    monkeypatch.setattr(locking,'check_legacy_processes',lambda:None)
    def wait(prompt):
        assert events==['open','close']  # mapping connection closed while moving
        moved[:]=[4.,-3.,.3,.02,.01,-.5]
        return ''
    monkeypatch.setattr(builtins,'input',wait)
    opts=args(True,'create-map');opts.switch_after_save=True
    assert run_mapping(cfg,opts,hardware_factory=Hardware)==0
    saved=Session.load(cfg['session'])
    assert saved.phase=='GLOBAL_RESTORED'
    assert saved.head_mapping['global_initialization']['local_pose6d']==moved
    assert events==['open','close','open',('capture',tuple(moved)),'init-global','close']
