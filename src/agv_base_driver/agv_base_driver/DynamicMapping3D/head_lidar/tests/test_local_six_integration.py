import copy
from dataclasses import replace
import json
import math
from types import SimpleNamespace
import numpy as np
import pytest
from FirstAutoTestV8.config import CONFIG
from FirstAutoTestV8.core.batch_plan import freeze_global, transform_plan, transform_mapping_scan_plan, load_local_plan, persist_plan, verify
from FirstAutoTestV8.core.models import CarriageScanResult
from FirstAutoTestV8.core.wall_anchor import wall_distances
from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready


@pytest.fixture(autouse=True)
def no_vehicle_network(monkeypatch):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**kw:pytest.fail('offline test attempted network'))


def source():
    scan=CarriageScanResult((7.2,.5,math.pi),4.2,2.1,math.pi,(1.,0.,0.),
        front_left=(8.,1.),wall_reference={'front':[-1.,0.,8.],'side':[0.,-1.,1.],'orthogonal_tolerance_deg':8.})
    return freeze_global(scan,'original',CONFIG,{'example':True},'/tmp/saved_scan.json')


def test_plan_transform_preserves_all_geometry_and_source(tmp_path):
    flow,cfg=ready(tmp_path);src=source();before=copy.deepcopy(src)
    local=transform_plan(src,flow.s)
    assert src==before
    flow.s.head_mapping['global_planning_snapshot']=src
    p=persist_plan(flow.s,cfg['session']);flow.save()
    plan,context,scan,tasks,goals=load_local_plan(p,flow.s)
    assert context.frame=='batch_map' and context.map_name==flow.s.local_map
    T=np.array(local['transform']['T_local_global']);delta=local['transform']['yaw_offset_rad']
    for original,task in zip(src['tasks'],tasks):
        for name in ('point_16','point_17','point_18','point_20'):
            g=original[name];l=getattr(task,name)
            assert l[:2]==pytest.approx((T@[*g[:2],1])[:2])
            assert math.atan2(math.sin(l[2]-g[2]-delta),math.cos(l[2]-g[2]-delta))==pytest.approx(0,abs=1e-10)
    assert wall_distances(scan.wall_reference,tasks[0].point_20)==pytest.approx((.8,.5))
    assert goals.poses[0][:2]==pytest.approx((T@[*src['return_goals'][0][:2],1])[:2])
    assert scan.scan_pose[:2]==pytest.approx((T@[*src['scan']['scan_pose'][:2],1])[:2])
    bad=copy.deepcopy(plan);bad['tasks'][0]['point_20'][0]+=1
    with pytest.raises(ValueError):verify(bad)
    with pytest.raises(ValueError):transform_plan(plan,flow.s)


def test_mapping_scan_plan_uses_direct_local_geometry_and_keeps_s_registration_diagnostic(tmp_path):
    flow,cfg=ready(tmp_path);src=source();flow.s.head_mapping['global_planning_snapshot']=src
    flow.s.head_mapping['local_plan_mode']='mapping_scan'
    flow.s.head_mapping['mapping_scan_snapshot']=dict(purpose='mapping_scan',
        mapping_frame=dict(global_map=flow.s.global_map,local_map=flow.s.local_map,
            pose_epoch=flow.s.head_mapping.get('pose_epoch',0),run_id='local-run'),
        scan_result=src['raw_scan'],scan_diagnostics=src['diagnostics'],scan_capture_path='/tmp/local.json')
    plan=transform_mapping_scan_plan(src,flow.s)
    assert plan['mode']=='mapping_scan' and plan['mapping_scan']['mapping_frame']['run_id']=='local-run'
    # The scan frame is already the local planning frame; its fitted corner is not
    # transformed through the global S anchor a second time.
    assert plan['scan']['front_left']==pytest.approx(src['raw_scan']['front_left'])
    assert plan['registration_comparison']['scan']['front_left']!=pytest.approx(plan['scan']['front_left'])
    path=persist_plan(flow.s,cfg['session']);flow.save()
    loaded,context,scan,tasks,goals=load_local_plan(path,flow.s)
    assert loaded['mode']=='mapping_scan' and context.map_name==flow.s.local_map
    assert scan.front_left==pytest.approx(src['raw_scan']['front_left'])
    assert len(tasks)==6 and len(goals.poses)==5
    bad=json.loads(open(path,encoding='utf8').read());bad['tasks'][0]['point_20'][0]+=.1
    with open(path,'w',encoding='utf8') as stream:json.dump(bad,stream)
    with pytest.raises(ValueError):load_local_plan(path,flow.s)


def test_mapping_scan_projection_snapshot_does_not_require_registration(tmp_path,monkeypatch):
    from DynamicMapping3D.head_lidar import saved_frame
    data=dict(mapName='original',offx=0.,offy=0.,resolution=.05,width=1,height=1,base64='')
    response={'data':data};session=SimpleNamespace(batch_id='batch',global_map='original',
        head_mapping={'global_planning_snapshot':{'diagnostics':{'mode':'fixed_model'}}},global_s=(1.,2.,0.))
    events=[];hardware=SimpleNamespace(s=session,stopped=lambda:True,
        client=SimpleNamespace(get_map_data=lambda name:response),
        cfg={'session':str(tmp_path/'session.json')},
        log=SimpleNamespace(record_event=lambda *a,**kw:events.append((a,kw))))
    monkeypatch.setattr(saved_frame,'checked_projection',lambda *a:(data,None,None))
    saved_frame.capture_global(hardware,required=False)
    assert session.head_mapping['final_frame_required'] is False
    assert session.head_mapping['final_frame_inputs']['required'] is False


def test_plan_wrong_source_or_batch_rejected(tmp_path):
    from FirstAutoTestV8.core.batch_plan import sealed
    flow,cfg=ready(tmp_path);src=source();src['map_name']='wrong';src.pop('integrity_digest');src=sealed(src)
    with pytest.raises(ValueError):transform_plan(src,flow.s)
    p=persist_plan_for_test(flow,cfg)
    flow.s.batch_id='other'
    with pytest.raises(ValueError):load_local_plan(p,flow.s)


def test_plan_cannot_substitute_another_scan_on_the_same_global_map(tmp_path):
    flow,_=ready(tmp_path)
    flow.s.head_mapping['alignment_completion']=dict(run_id='current-startup')
    with pytest.raises(ValueError,match='another startup scan'):
        transform_plan(source(),flow.s)


@pytest.mark.parametrize('g,l',[
    ((10.,-9.,3.13),(-3.,4.,-3.12)),
    ((-7.,2.,-1.8),(8.,-5.,1.1)),
    ((0.,0.,0.),(4.,8.,math.pi/2)),
    ((9.,4.,.8),(9.,4.,.8)),
])
def test_arbitrary_nonzero_anchors_distance_inverse_and_metadata(tmp_path,g,l):
    from DynamicMapping3D.head_lidar.map_session import relation
    from DynamicMapping3D.head_lidar.rigid_transform import frame_relation
    flow,_=ready(tmp_path);s=flow.s
    s.global_s=g;s.global_s_3d=(*g[:2],.3,0.,0.,g[2]);s.local_s=(*l[:2],-.2,0.,0.,l[2])
    s.head_mapping['frame_relation']=relation(g,s.local_s)
    s.head_mapping['rigid_frame_relation']=frame_relation(s)
    src=source();plan=transform_plan(src,s)
    matrix=np.array(plan['transform']['T_local_global']);inverse=np.linalg.inv(matrix)
    for old,new in zip(src['tasks'],plan['tasks']):
        for name in ('point_16','point_17','point_18','point_20'):
            assert (inverse@[*new[name][:2],1])[:2]==pytest.approx(old[name][:2],abs=1e-10)
        for name in old:
            if not name.startswith('point_'):assert old[name]==new[name]
        assert wall_distances(src['scan']['wall_reference'],old['point_20'])==pytest.approx(
            wall_distances(plan['scan']['wall_reference'],new['point_20']),abs=1e-10)
    assert np.linalg.norm(np.subtract(src['tasks'][0]['point_20'][:2],src['tasks'][-1]['point_20'][:2]))==pytest.approx(
        np.linalg.norm(np.subtract(plan['tasks'][0]['point_20'][:2],plan['tasks'][-1]['point_20'][:2])),abs=1e-10)
    # Row displacement was applied in G, so its image follows R times global X.
    step=np.subtract(src['return_goals'][2][:2],src['return_goals'][0][:2])
    assert np.subtract(plan['return_goals'][2][:2],plan['return_goals'][0][:2])==pytest.approx(matrix[:2,:2]@step)


@pytest.mark.parametrize('backend,fallback',[('python',False),('cpp',False),('cpp',True)])
def test_startup_exports_complete_single_scan_before_alignment(tmp_path,monkeypatch,backend,fallback):
    from FirstAutoTestV8 import main,runtime
    from DynamicMapping3D.head_lidar import startup,compute,pose_source
    from FirstAutoTestV8 import table_api
    import websocket
    captured=tmp_path/'cloud.json';captured.write_text('{}')
    diagnostics=dict(front_left=[8.,1.],yaw_selection=dict(corner_fit=dict(fallback=fallback)),scan_capture_path=str(captured))
    scan=CarriageScanResult(**source()['raw_scan']);calls=[]
    monkeypatch.setattr(compute,'install_startup',lambda *a:None)
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    monkeypatch.setattr(table_api,'get_agv_status',lambda *a,**kw:dict(statuCode=6,pos=dict(mapname='original')))
    monkeypatch.setattr(main,'ensure_fork_lowered_before_scan',lambda ws:None)
    monkeypatch.setattr(main,'read_car_pose_from_ws',lambda *a,**kw:dict(x=1.,y=0.,yaw=math.pi))
    monkeypatch.setattr(main,'scan_carriage',lambda ws:(calls.append('scan') or scan))
    monkeypatch.setattr(runtime,'carriage_model_diagnostics',diagnostics)
    monkeypatch.setattr(runtime,'head_scan_backend_installed',None,raising=False)
    monkeypatch.setattr(pose_source,'read_pose',lambda ws:dict(x=1.,y=0.,z=0.,roll=0.,pitch=0.,yaw=math.pi))
    monkeypatch.setitem(CONFIG,'log_dir',str(tmp_path));monkeypatch.setitem(CONFIG,'carriage_model',copy.deepcopy(CONFIG['carriage_model']))
    request=tmp_path/'request.json';out=tmp_path/'out.json'
    request.write_text(json.dumps(dict(startup_run_id='scan-run',log_dir=str(tmp_path),websocket_url='ws://offline.invalid',
        compute_backend=backend,mapping_config={},entry_direction=1,align=True,plan_six=True)))
    startup.worker(request,out)
    result=json.loads(out.read_text());snapshot=verify(result['planning_snapshot'])
    assert calls==['scan'] and snapshot['scan_run_id']=='scan-run'
    assert snapshot['raw_scan']['scan_pose']==list(scan.scan_pose)
    assert snapshot['diagnostics']['yaw_selection']['corner_fit']['fallback'] is fallback
    assert len(snapshot['tasks'])==6 and snapshot['scan_capture_path']==str(captured)
    assert snapshot['planning_config']['point20_base']==CONFIG['point20_base']


def test_mapping_scan_worker_accepts_mapping_phase_and_exports_separate_provenance(tmp_path,monkeypatch):
    from FirstAutoTestV8 import main,runtime,table_api
    from DynamicMapping3D.head_lidar import startup,compute,pose_source
    import websocket
    captured=tmp_path/'second-scan.json';captured.write_text('{}')
    diagnostics=dict(front_left=[8.,1.],yaw_selection=dict(corner_fit=dict(fallback=False)),scan_capture_path=str(captured))
    scan=CarriageScanResult(**source()['raw_scan']);calls=[]
    monkeypatch.setattr(compute,'install_startup',lambda *a:None)
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    monkeypatch.setattr(table_api,'get_agv_status',lambda *a,**kw:dict(statuCode=5,movement=0,
        agvSpeed={'x':0.,'t':0.},errorcode=[],pos=dict(mapname='original')))
    monkeypatch.setattr(main,'read_car_pose_from_ws',lambda *a,**kw:dict(x=0.,y=0.,yaw=0.))
    monkeypatch.setattr(main,'scan_carriage',lambda ws:(calls.append('scan') or scan))
    monkeypatch.setattr(runtime,'carriage_model_diagnostics',diagnostics)
    monkeypatch.setattr(runtime,'head_scan_backend_installed',None,raising=False)
    monkeypatch.setattr(pose_source,'read_pose',lambda ws:dict(x=0.,y=0.,yaw=0.))
    monkeypatch.setitem(CONFIG,'log_dir',str(tmp_path));monkeypatch.setitem(CONFIG,'carriage_model',copy.deepcopy(CONFIG['carriage_model']))
    request=tmp_path/'request.json';out=tmp_path/'out.json'
    request.write_text(json.dumps(dict(purpose='mapping_scan',startup_run_id='local-run',log_dir=str(tmp_path),
        websocket_url='ws://offline.invalid',compute_backend='python',mapping_config={},entry_direction=1,
        align=False,global_map='original',local_map='dm3d_batch',pose_epoch=7)))
    startup.worker(request,out)
    result=json.loads(out.read_text())
    assert calls==['scan'] and result['purpose']=='mapping_scan'
    assert result['mapping_frame']==dict(global_map='original',local_map='dm3d_batch',run_id='local-run',
        pose_epoch=7,pose_source='controller_table_0x100',captured_at=result['mapping_frame']['captured_at'])
    assert result['scan_result']['scan_pose']==list(scan.scan_pose)
    assert result['scan_capture_path']==str(captured)


def persist_plan_for_test(flow,cfg):
    flow.s.head_mapping['global_planning_snapshot']=source()
    return persist_plan(flow.s,cfg['session'])


def test_nested_endpoint_lock_cannot_be_taken_by_other_thread():
    from DynamicMapping3D.locking import RunLock,controller_lock_held
    import threading
    url='ws://offline-local-six-test.invalid:6060';failed=[]
    def other(shared=False):
        try:
            with (lock if shared else RunLock(url)):failed.append(False)
        except RuntimeError:failed.append(True)
    lock=RunLock(url)
    with lock:
        with lock:
            with RunLock(url):assert controller_lock_held(url)
        assert controller_lock_held(url)
        thread=threading.Thread(target=other);thread.start();thread.join()
        assert failed==[True]
        thread=threading.Thread(target=lambda:other(True));thread.start();thread.join()
        assert failed==[True,True] and controller_lock_held(url)
    assert not controller_lock_held(url)


def test_readiness_requires_stable_current_map():
    from FirstAutoTestV8.local_map_batch import require_feedback
    result=SimpleNamespace(initialization_accepted=True,feedback=dict(map_name='local',statuCode=6,stationary_safe=True,feedback_stable=True))
    require_feedback(result,'local')
    for field,value in [('feedback_stable',False),('map_name','wrong'),('stationary_safe',False)]:
        changed=SimpleNamespace(**vars(result));changed.feedback=dict(result.feedback,**{field:value})
        with pytest.raises(RuntimeError):require_feedback(changed,'local')


def test_complete_orchestrator_and_no_restore_on_incomplete_six(tmp_path,monkeypatch):
    import FirstAutoTestV8.local_map_batch as batch_module
    import DynamicMapping3D.api as api
    from DynamicMapping3D.head_lidar.map_session import Session
    import websocket
    flow,cfg=ready(tmp_path)
    p=persist_plan_for_test(flow,cfg);flow.save()
    result=SimpleNamespace(session_path=cfg['session'],batch_id=flow.s.batch_id,local_map=flow.s.local_map,
        global_map=flow.s.global_map,planning_snapshot_path=p,initialization_accepted=True,
        feedback=dict(map_name=flow.s.local_map,statuCode=6,stationary_safe=True,feedback_stable=True))
    events=[]
    monkeypatch.setitem(CONFIG,'batch_start',dict(use_local_map=True,local_mapping_config='DynamicMapping3D/head_lidar/config.sasc_test.json'))
    monkeypatch.setattr('DynamicMapping3D.head_lidar.config.load',lambda p:dict(websocket_url='ws://offline-local-batch.invalid:6060',route='SASC'))
    monkeypatch.setattr(api,'create_local_map',lambda *a,**kw:(events.append(('create',kw['plan_six'],kw['local_plan_mode'])) or result))
    def restore(value,**kw):
        events.append('restore');assert value is result
        return SimpleNamespace(initialization_accepted=True,feedback=dict(map_name=flow.s.global_map,statuCode=6,stationary_safe=True,feedback_stable=True))
    monkeypatch.setattr(api,'restore_global',restore)
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:events.append('close')))
    monkeypatch.setattr('builtins.input',lambda p:'')
    monkeypatch.setattr(batch_module,'execute_local_six',lambda *a:([0]*6))
    recorder=SimpleNamespace(record_event=lambda *a,**kw:None)
    assert len(batch_module.run_local_batch('ws://offline-local-batch.invalid:6060',recorder))==6
    assert events==[('create',True,'saved_map_scan'),'close','restore']
    meta=Session.load(cfg['session']).head_mapping['integration']
    assert all(key in meta for key in ('mapping_elapsed_s','six_box_elapsed_s','restore_elapsed_s','total_elapsed_s'))
    events.clear();monkeypatch.setattr(batch_module,'execute_local_six',lambda *a:([0]*5))
    with pytest.raises(RuntimeError):batch_module.run_local_batch('ws://offline-local-batch.invalid:6060',recorder)
    assert 'restore' not in events


@pytest.mark.parametrize('fault',['unstable','disconnect','restore_failure'])
def test_integrated_failure_never_replays_actions(tmp_path,monkeypatch,fault):
    from FirstAutoTestV8 import local_map_batch as b
    from DynamicMapping3D import api
    from DynamicMapping3D.head_lidar.map_session import Session
    import websocket
    flow,cfg=ready(tmp_path);path=persist_plan_for_test(flow,cfg);flow.save();events=[]
    result=SimpleNamespace(session_path=cfg['session'],batch_id=flow.s.batch_id,local_map=flow.s.local_map,
        global_map=flow.s.global_map,planning_snapshot_path=path,initialization_accepted=True,
        feedback=dict(map_name=flow.s.local_map,statuCode=6,stationary_safe=True,feedback_stable=fault!='unstable'))
    monkeypatch.setattr('DynamicMapping3D.head_lidar.config.load',lambda p:dict(websocket_url='ws://offline-fault.invalid',route='SASC'))
    monkeypatch.setattr('builtins.input',lambda p:'')
    monkeypatch.setattr(api,'create_local_map',lambda *a,**kw:(events.append('create') or result))
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    def six(*a):
        events.append('six')
        if fault=='disconnect':raise ConnectionError('disconnected')
        return [0]*6
    def restore(*a,**kw):events.append('restore');raise RuntimeError('restore failed')
    monkeypatch.setattr(b,'execute_local_six',six);monkeypatch.setattr(api,'restore_global',restore)
    recorder=SimpleNamespace(record_event=lambda *a,**kw:None)
    with pytest.raises((RuntimeError,ConnectionError)):b.run_local_batch('ws://offline-fault.invalid',recorder)
    assert events==(['create'] if fault=='unstable' else ['create','six'] if fault=='disconnect' else ['create','six','restore'])
    saved=Session.load(cfg['session'])
    assert saved.head_mapping['integration']['phase']=='failed'
    assert saved.local_map==flow.s.local_map and json.loads(open(path).read())['source']==source()


@pytest.mark.parametrize('map_name,code',[('wrong',6),('expected',2)])
def test_local_handshake_wrong_identity_never_sends_ok(monkeypatch,map_name,code):
    from FirstAutoTestV8 import runtime
    from FirstAutoTestV8.workflows import turnaround as t
    monkeypatch.setattr(runtime,'ros_node',object());monkeypatch.setattr(runtime,'navigation_status_subscription',object())
    monkeypatch.setattr(t,'get_agv_status',lambda *a,**kw:dict(pos=dict(mapname=map_name),statuCode=code))
    monkeypatch.setattr(t.fork_motion,'check_status',lambda *a:None)
    monkeypatch.setattr(t,'_readonly_with_manual_recovery',lambda ws,op,*a,**kw:op())
    monkeypatch.setattr(runtime,'publish_pickup_status',lambda *a:pytest.fail('premature ok'))
    with pytest.raises(RuntimeError):t._wait_handshake_ok(1,ws='offline',expected_map='expected',require_3d=True)


def test_default_global_entry_never_calls_mapping(monkeypatch):
    from FirstAutoTestV8 import main
    from DynamicMapping3D import api
    monkeypatch.setitem(CONFIG,'batch_start',dict(trigger='cli',use_local_map=False,button=dict(enabled=False)))
    for name in ('create_local_map','restore_global','cleanup_local_map'):
        monkeypatch.setattr(api,name,lambda *a,**kw:pytest.fail('global mode called mapping'))
    monkeypatch.setattr('FirstAutoTestV8.scan_backend.preflight',lambda *a:None)
    monkeypatch.setattr(main.websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    monkeypatch.setattr(main,'get_agv_status',lambda *a,**kw:dict(pos=dict(mapname='original'),statuCode=6))
    monkeypatch.setattr('builtins.input',lambda p:'')
    recorder=SimpleNamespace(finish=lambda *a,**kw:None,finish_total=lambda *a,**kw:None,
        record_exception=lambda *a,**kw:None,close=lambda:None,csv_path='offline',json_path='offline',export_route_report=lambda:('offline','offline'))
    monkeypatch.setattr(main,'RunRecorder',lambda *a:recorder)
    seen=[]
    monkeypatch.setattr(main,'scan_and_execute_six',lambda ws,**kw:(seen.append(kw['map_context']) or [0]*6))
    assert len(main._run('ws://offline-global.invalid'))==6
    assert len(seen)==1 and seen[0].frame=='global_map' and seen[0].map_name=='original'
    monkeypatch.setattr(main,'get_agv_status',lambda *a,**kw:dict(pos=dict(mapname='dm3d_leftover'),statuCode=6))
    with pytest.raises(RuntimeError):main._run('ws://offline-global.invalid')
    assert len(seen)==1


def test_local_plan_mode_is_an_explicit_validated_choice():
    from FirstAutoTestV8.core.configuration import validate_batch_start
    from FirstAutoTestV8.config import CONFIG
    raw=copy.deepcopy(CONFIG);raw['batch_start'].update(use_local_map=True,
        local_mapping_config='DynamicMapping3D/head_lidar/config.sasc_test.json')
    assert validate_batch_start(raw)['local_plan_mode']=='saved_map_scan'
    raw['batch_start']['local_plan_mode']='mapping_scan'
    assert validate_batch_start(raw)['local_plan_mode']=='mapping_scan'
    raw['batch_start']['local_plan_mode']='silent_fallback'
    with pytest.raises(ValueError,match='local_plan_mode'):
        validate_batch_start(raw)


def test_real_mapping_runner_exports_bound_plan_after_sasc(tmp_path,monkeypatch):
    from DynamicMapping3D.head_lidar import service,hardware
    from DynamicMapping3D.head_lidar.config import load
    from DynamicMapping3D.head_lidar.map_session import Session
    from DynamicMapping3D.head_lidar.tests.test_map_handoff import FakeHardware,Clock
    cfg=load();cfg.update(route='SASC',plan_six=True,compute_backend='python',
        session=str(tmp_path/'batch'/'session.json'),log_dir=str(tmp_path/'logs'))
    clock=Clock();original=hardware.make_workflow;devices=[]
    def make(*a,**kw):return original(*a,**kw,clock=clock,sleep=clock.sleep)
    monkeypatch.setattr(hardware,'make_workflow',make)
    def factory(*a,**kw):
        dev=FakeHardware();devices.append(dev)
        from types import SimpleNamespace
        dev.client=SimpleNamespace(get_all_maps=lambda: ['261116_01'],
                                   get_projection_maps=lambda: ['261116_02'])
        def prepare():
            dev.s.head_mapping['global_planning_snapshot']=source()
            dev.calls.append('prepare')
        dev.prepare_mapping=prepare
        dev.initialization_feedback_window=lambda **kw:dict(available=True,map_name=dev.s.local_map,
            statuCode=6,pose6d=list(dev.value),stationary_safe=True,feedback_stable=True,
            valid_window_samples=10,window_samples=10,score_min=None,score_max=None)
        dev.close=lambda:dev.calls.append('close')
        return dev
    result=service.run_operation(cfg,'create-map',switch_after_save=True,hardware_factory=factory)
    assert result.phase=='LOCALIZED' and result.initialization_accepted
    session=Session.load(result.session_path)
    plan,context,scan,tasks,goals=load_local_plan(result.planning_snapshot_path,session)
    assert context.batch_id==result.batch_id and context.map_name==result.local_map
    assert [c for c in devices[0].calls if isinstance(c,tuple) and c[0].startswith('mapping_')]==[
        ('mapping_s_to_a',1),('mapping_a_to_c',-1)]
    assert devices[0].calls.count('align')==1 and devices[0].calls[-1]=='close'


@pytest.mark.parametrize('local_mode',[False,True,'saved_map_scan'])
def test_production_six_routes_dynamic_starts_and_original_exit_plane(tmp_path,monkeypatch,local_mode):
    from contextlib import nullcontext
    from FirstAutoTestV8 import workflow
    from FirstAutoTestV8.workflows import turnaround as t
    from FirstAutoTestV8.core.models import BoxTask
    from FirstAutoTestV8.core.six_box import SixBoxMapContext,SixBoxReturnGoals
    from FirstAutoTestV8.control.route_builder import decode_route_writes
    from FirstAutoTestV8.control import rotation
    flow,cfg=ready(tmp_path)
    if local_mode:
        if local_mode=='saved_map_scan':
            from DynamicMapping3D.head_lidar.tests.test_saved_map_scan import prepared
            from DynamicMapping3D.head_lidar import saved_map_scan
            flow,cfg,_=prepared(tmp_path)
            monkeypatch.setattr(saved_map_scan,'render_review',lambda *a:None)
            path=persist_plan(flow.s,cfg['session'])
        else:
            path=persist_plan_for_test(flow,cfg)
        plan,context,scan,tasks,goals=load_local_plan(path,flow.s)
        plane=scan.scan_pose;yaw=scan.carriage_angle
    else:
        src=source();tasks=tuple(BoxTask(**task) for task in src['tasks'])
        context=SixBoxMapContext(map_name='original')
        goals=SixBoxReturnGoals.from_global_config(CONFIG,context)
        plane=src['scan']['scan_pose'];yaw=src['scan']['carriage_angle']
    state={'pose':(-6.,3.,.2),'height':.11};routes=[];handshakes=[];rotations=[]
    monkeypatch.setitem(CONFIG,'point_4_confirmation_mode','handshake_turnaround')
    monkeypatch.setattr(t,'get_agv_status',lambda *a,**kw:dict(pos=dict(mapname=context.map_name),statuCode=6,movement=0))
    monkeypatch.setattr(t,'_readonly_with_manual_recovery',lambda ws,op,*a,**kw:op())
    def fail(exc):raise exc
    monkeypatch.setattr(t,'_hold_unknown_recovery',fail)
    monkeypatch.setattr(t.fork_motion,'read_status',lambda ws:{})
    monkeypatch.setattr(t.fork_motion,'check_status',lambda status:None)
    monkeypatch.setattr(t.fork_motion,'confirm_parked',lambda ws:None)
    monkeypatch.setattr(t.fork_motion,'read_height',lambda ws:state['height'])
    monkeypatch.setattr(t,'_wait_for_turnaround_stop',lambda *a,**kw:None)
    monkeypatch.setattr(t,'_wait_fork_with_manual_recovery',lambda ws,h,*a,**kw:state.update(height=h))
    def handshake(i,**kw):
        if i==1 and local_mode=='saved_map_scan':
            assert state['pose']==pytest.approx(plan['first_handoff_pose'])
        handshakes.append(i)
    monkeypatch.setattr(t,'_wait_handshake_ok',handshake)
    monkeypatch.setattr(rotation,'_announce_rotation',lambda *a:None)
    def rotate(*a,**kw):
        rotations.append(kw)
        state['pose']=(*state['pose'][:2],kw.get('target_yaw',state['pose'][2]+math.pi))
    monkeypatch.setattr(t,'_rotate',rotate)
    monkeypatch.setattr(t,'entry_warning',lambda ws:nullcontext())
    for name in ('set_fixed_loading_route1_parameters','set_fixed_loading_route2_parameters','set_fixed_return_parameters','set_fixed_final_return_parameters'):
        monkeypatch.setattr(t,name,lambda *a:None)
    monkeypatch.setattr(workflow,'_read_pose_with_context',lambda *a:dict(zip(('x','y','yaw'),state['pose'])))
    class Monitor:
        def __init__(self,**kw):self.triggered=self.acknowledged=self.overlap_observed=False
    monkeypatch.setattr(t,'MovingForkMonitor',Monitor)
    def execute(ws,writes,*a,**kw):
        nodes=decode_route_writes(writes)
        routes.append((kw,nodes))
        if kw['phase']=='turnaround_forward':
            assert nodes[0].pose.as_tuple()==pytest.approx(state['pose'])
        state['pose']=nodes[-1].pose.as_tuple()
        if kw.get('on_poll'):
            kw['on_poll'].triggered=kw['on_poll'].acknowledged=True
    monkeypatch.setattr(workflow,'_execute_route',execute)
    result=t.run('offline',tasks,start_pose=plane,carriage_yaw=yaw,placement_prepared=True,
                 map_context=context,return_goals=goals,confirmation_mode='handshake_turnaround',
                 **(dict(first_handoff_pose=plan['first_handoff_pose'],exit_section_yaw=plan['exit_section_yaw'])
                    if local_mode=='saved_map_scan' else {}))
    assert len(result)==6 and handshakes==list(range(1,7))
    assert len(routes)==(12 if local_mode is True else 13)
    assert len(rotations)==11
    if local_mode is not True:
        approach=routes.pop(0)[1]
        assert [n.node_id for n in approach]==[2,29]
        if local_mode=='saved_map_scan':
            assert approach[-1].pose.as_tuple()==pytest.approx(plan['first_handoff_pose'])
    for i in range(6):
        forward=routes[2*i][1];back=routes[2*i+1][1]
        assert [n.node_id for n in forward]==([2,16,17,18,20] if i<4 else [2,17,18,20])
        assert forward[-1].pose.as_tuple()==pytest.approx(tasks[i].point_20)
        if i<5:
            assert [n.node_id for n in back]==([20,18,17,16] if i<4 else [20,18,17])+[30 if i%2==0 else 29]
            assert back[-1].pose.as_tuple()==pytest.approx(goals.poses[i])
        else:
            assert [n.node_id for n in back]==[20,57]
            exit_yaw=plan['exit_section_yaw'] if local_mode=='saved_map_scan' else yaw
            axis=np.array([math.cos(exit_yaw),math.sin(exit_yaw)])
            assert axis@np.subtract(back[-1].pose.as_tuple()[:2],plane[:2])==pytest.approx(0,abs=1e-5)
            assert axis@np.subtract(back[-1].pose.as_tuple()[:2],(-6.,3.))!=pytest.approx(0,abs=1e-3)
