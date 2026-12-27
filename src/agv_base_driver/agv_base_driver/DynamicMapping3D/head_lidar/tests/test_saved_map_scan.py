"""Final-map rescan tests: fake transports only; any network access is a failure."""
import copy
import json
import math
from dataclasses import asdict
from types import SimpleNamespace

import numpy as np
import pytest

from FirstAutoTestV8.config import CONFIG
from FirstAutoTestV8.core.batch_plan import (
    build_saved_map_scan_plan,load_local_plan,persist_plan,sealed,transform_plan,verify,
)
from FirstAutoTestV8.core.wall_anchor import wall_distances
from DynamicMapping3D.head_lidar import saved_map_scan as module
from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready
from DynamicMapping3D.head_lidar.tests.test_local_six_integration import source


@pytest.fixture(autouse=True)
def offline_only(monkeypatch):
    from contextlib import nullcontext
    monkeypatch.setattr('FirstAutoTestV8.control.entry_voice.entry_warning',lambda *a,**kw:nullcontext())
    monkeypatch.setattr('socket.socket.connect',lambda *a,**kw:pytest.fail('unexpected vehicle/network access'))


def bind_final(session):
    from DynamicMapping3D.head_lidar.saved_frame import seal,digest,inverse
    from DynamicMapping3D.head_lidar.map_session import relation
    angle=.21;c=math.cos(angle);s=math.sin(angle)
    matrix=np.array([[c,-s,1.3],[s,c,-.7],[0.,0.,1.]])
    session.head_mapping['final_frame_required']=True
    session.head_mapping['final_frame_relation']=seal(dict(schema_version=1,dimensions='x_y_yaw',
        batch_id=session.batch_id,global_map=session.global_map,local_map=session.local_map,
        mapping_relation_digest=digest(relation(session.global_s,session.local_s)),
        rigid_relation_digest=digest(session.head_mapping.get('rigid_frame_relation')),
        T_local_global=matrix.tolist(),T_global_local=inverse(matrix).tolist(),yaw_offset_rad=angle,
        metrics=dict(geometry_checks_passed=True)))


def prepared(tmp_path, *, registered=False):
    flow,cfg=ready(tmp_path);s=flow.s
    if registered:
        bind_final(s)
    else:
        s.head_mapping.update(final_frame_policy='s_anchor_no_registration_v1',final_frame_required=False)
        s.head_mapping['saved_map_scan_projection']=dict(batch_id=s.batch_id,local_map=s.local_map,
            path=str(tmp_path/'saved_map_scan/local_projection.json'),digest='test-raster-digest')
    from DynamicMapping3D.head_lidar.map_session import initialization_pose
    s.head_mapping['initialization']['initial_pose6d']=list(initialization_pose(s))
    src=source();s.head_mapping['global_planning_snapshot']=src
    s.head_mapping['local_plan_mode']='saved_map_scan'
    s.head_mapping['pose_epoch']=7
    frame=dict(batch_id=s.batch_id,global_map=s.global_map,local_map=s.local_map,pose_epoch=7,
        frame='final_local_map',pose_source='controller_table_0x100',run_id='final-local-scan')
    raw=copy.deepcopy(src['raw_scan']);raw['scan_pose']=[2.5,-1.1,.23]
    result=sealed(dict(purpose='saved_map_scan',local_frame=frame,scan_result=raw,
        scan_capture_path='/tmp/final-local-scan.json',scan_guard=dict(stationary=True),
        scan_diagnostics=dict(two_wall=True)))
    s.head_mapping['saved_map_scan_snapshot']=result
    s.head_mapping['saved_map_scan_return']=dict(saved_s_return=dict(accepted=True))
    s.head_mapping['initialization_feedback']=dict(map_name=s.local_map,statuCode=6,
        stationary_safe=True,feedback_stable=True)
    return flow,cfg,result


def test_final_scan_plan_direct_geometry_and_separate_exit_and_handoffs(tmp_path,monkeypatch):
    from FirstAutoTestV8.core.configuration import turnaround_return_pose
    flow,cfg,snapshot=prepared(tmp_path);s=flow.s;src=s.head_mapping['global_planning_snapshot']
    frozen=copy.deepcopy(src);plan=build_saved_map_scan_plan(src,s)
    registered=transform_plan(src,s);matrix=np.array(plan['transform']['T_local_global'])
    assert plan['schema_version']==4 and plan['mode']=='saved_map_scan'
    assert plan['registration_comparison']['mode']=='s_anchor_transform'
    assert 'final_frame_relation' not in s.head_mapping
    assert plan['scan']['front_left']==snapshot['scan_result']['front_left']
    assert plan['scan']['front_left']!=registered['scan']['front_left']
    assert plan['scan']['scan_pose']==plan['exit_scan_pose']==registered['scan']['scan_pose']
    assert plan['scan']['scan_pose']!=snapshot['scan_result']['scan_pose']
    assert wall_distances(plan['scan']['wall_reference'],plan['tasks'][0]['point_20'])==pytest.approx((.8,.5))
    global_29=(*turnaround_return_pose(1,src['planning_config'])[:2],0.)
    assert plan['first_handoff_pose'][:2]==pytest.approx((matrix@[*global_29[:2],1.])[:2])
    assert plan['first_handoff_pose'][2]==pytest.approx(plan['transform']['yaw_offset_rad'])
    assert plan['return_goals']==registered['return_goals'] and len(plan['return_goals'])==5
    assert src==frozen
    monkeypatch.setattr(module,'render_review',lambda *a:None)
    path=persist_plan(s,cfg['session']);flow.save()
    loaded,context,scan,tasks,goals=load_local_plan(path,s)
    assert loaded==plan and context.map_name==s.local_map and len(tasks)==6
    assert scan.scan_pose==pytest.approx(plan['exit_scan_pose'])
    # Recompute checks bind snapshots even if a modified plan is re-sealed.
    altered=copy.deepcopy(plan);altered['first_handoff_pose'][0]+=.2
    altered=sealed({k:v for k,v in altered.items() if k!='integrity_digest'})
    with open(path,'w') as stream:json.dump(altered,stream)
    with pytest.raises(ValueError):load_local_plan(path,s)


@pytest.mark.parametrize('field,value',[('batch_id','other'),('local_map','wrong'),('global_map','wrong'),
    ('pose_epoch',8),('frame','mapping_frame'),('pose_source','old_global_pose')])
def test_snapshot_cannot_cross_map_batch_or_epoch(tmp_path,field,value):
    flow,_,snapshot=prepared(tmp_path);raw=copy.deepcopy(snapshot);raw['local_frame'][field]=value
    raw=sealed({k:v for k,v in raw.items() if k!='integrity_digest'})
    flow.s.head_mapping['saved_map_scan_snapshot']=raw
    with pytest.raises(ValueError):build_saved_map_scan_plan(flow.s.head_mapping['global_planning_snapshot'],flow.s)


def test_final_relation_and_source_required(tmp_path):
    flow,_,_=prepared(tmp_path,registered=True);s=flow.s
    del s.head_mapping['final_frame_relation']
    with pytest.raises(ValueError,match='最终地图变换'):build_saved_map_scan_plan(source(),s)


def test_unregistered_final_scan_plan_roundtrip_restore_and_render(tmp_path,monkeypatch):
    import base64,io
    from PIL import Image
    from DynamicMapping3D.head_lidar import saved_frame
    from DynamicMapping3D.head_lidar.map_session import initialization_pose,relation,Session
    from DynamicMapping3D.head_lidar.rigid_transform import global_initialization,matrix_pose,pose_matrix
    flow,cfg,snapshot=prepared(tmp_path);s=flow.s
    s.head_mapping.pop('final_frame_relation',None)
    s.head_mapping.update(final_frame_required=False,final_frame_policy='s_anchor_no_registration_v1')
    s.head_mapping['initialization']['initial_pose6d']=list(initialization_pose(s))
    def forbidden(*a,**kw):pytest.fail('unexpected map registration')
    monkeypatch.setattr(saved_frame,'solve',forbidden)
    monkeypatch.setattr(saved_frame,'resolve_final',forbidden)
    image=io.BytesIO();Image.new('L',(20,20),255).save(image,format='PNG')
    response=dict(data=dict(mapName=s.local_map,offx=0.,offy=0.,resolution=.05,width=20,height=20,
        base64=base64.b64encode(image.getvalue()).decode()))
    guard=dict(pose=[2.5,-1.1,.23],frame=dict(epoch=7,mode=6,map_name=s.local_map))
    status=dict(statuCode=6,pos=dict(mapname=s.local_map),movement=0,agvSpeed=dict(x=0.,t=0.))
    device=SimpleNamespace(client=SimpleNamespace(get_map_data=lambda name:response),
        _pose_guard=lambda:guard,_same_pose=lambda _:guard,_status=lambda:status,stopped=lambda:True)
    module.capture_projection(s,device,cfg['session'])
    module.require_ready(s)
    src=s.head_mapping['global_planning_snapshot']
    plan=build_saved_map_scan_plan(src,s)
    assert plan['scan']['front_left']==snapshot['scan_result']['front_left']
    assert plan['transform']['T_local_global']==relation(s.global_s,s.local_s)['T_local_global']
    assert plan['registration_comparison']['mode']=='s_anchor_transform'
    assert initialization_pose(s)[:2]==s.local_e[:2]
    local_pose=(4.,-2.,.3,.01,.02,.4)
    _,computed,_=global_initialization(s,local_pose)
    expected=matrix_pose(np.array(s.head_mapping['rigid_frame_relation']['T_global_from_local'])@pose_matrix(local_pose))
    assert computed==pytest.approx(expected)
    path=persist_plan(s,cfg['session']);flow.save()
    reloaded=Session.load(cfg['session'])
    assert load_local_plan(path,reloaded)[0]==plan
    assert (tmp_path/'review'/(s.local_map+'_saved_map_scan_fit.png')).is_file()
    assert (tmp_path/'review'/(s.local_map+'_saved_map_scan_full.png')).is_file()
    s.head_mapping['saved_map_scan_projection']['local_map']='other'
    with pytest.raises(ValueError,match='栅格快照'):build_saved_map_scan_plan(src,s)


@pytest.mark.parametrize('fault',['feedback','return','moving','map','epoch','scan'])
def test_capture_faults_never_select_legacy_plan_or_retry(tmp_path,monkeypatch,fault):
    flow,cfg,snapshot=prepared(tmp_path);s=flow.s
    s.head_mapping.pop('saved_map_scan_snapshot');events=[]
    guard=dict(frame=dict(epoch=7,mode=6,map_name=s.local_map),pose=[2.5,-1.1,.23])
    status=dict(statuCode=6,pos=dict(mapname=s.local_map),movement=0,agvSpeed=dict(x=0.,t=0.))
    hardware=SimpleNamespace(experiment=cfg,cfg=cfg,mapping_config={},_pose_guard=lambda:guard,
        _same_pose=lambda _:guard,_status=lambda:status,stopped=lambda:True)
    journal=SimpleNamespace(say=lambda *a:None,record_event=lambda *a,**kw:events.append(a))
    def scan(*a,**kw):
        events.append('scan')
        if fault=='epoch':s.head_mapping['pose_epoch']+=1
        if fault=='scan':raise RuntimeError('fit failed')
        kw['health']()
        return {k:v for k,v in snapshot.items() if k!='integrity_digest'}
    monkeypatch.setattr('DynamicMapping3D.head_lidar.startup.prepare_saved_map_scan',scan)
    if fault=='feedback':s.head_mapping['initialization_feedback']['feedback_stable']=False
    if fault=='return':s.head_mapping['saved_map_scan_return']={}
    if fault=='moving':status['movement']=1
    if fault=='map':status['pos']['mapname']='old'
    with pytest.raises((RuntimeError,ValueError)):module.capture_saved_map_scan(s,hardware,cfg['session'],journal)
    assert 'saved_map_scan_snapshot' not in s.head_mapping
    if s.head_mapping.get('saved_map_scan_attempt'):
        with pytest.raises(RuntimeError):module.capture_saved_map_scan(s,hardware,cfg['session'],journal)
        assert events.count('scan')==1


def test_capture_success_is_bound_and_not_repeatable(tmp_path,monkeypatch):
    flow,cfg,snapshot=prepared(tmp_path);s=flow.s;s.head_mapping.pop('saved_map_scan_snapshot')
    guard=dict(frame=dict(epoch=7,mode=6,map_name=s.local_map),pose=[2.5,-1.1,.23])
    hardware=SimpleNamespace(experiment=cfg,cfg=cfg,mapping_config={},_pose_guard=lambda:guard,
        _same_pose=lambda _:guard,_status=lambda:dict(statuCode=6,pos=dict(mapname=s.local_map),
        movement=0,agvSpeed=dict(x=0.,t=0.)),stopped=lambda:True)
    monkeypatch.setattr('DynamicMapping3D.head_lidar.startup.prepare_saved_map_scan',lambda *a,**kw:{k:v for k,v in snapshot.items() if k!='integrity_digest'})
    log=SimpleNamespace(say=lambda *a:None,record_event=lambda *a,**kw:None)
    assert module.capture_saved_map_scan(s,hardware,cfg['session'],log)==snapshot
    assert s.head_mapping['saved_map_scan_attempt']['state']=='completed'
    with pytest.raises(RuntimeError,match='不自动重试'):module.capture_saved_map_scan(s,hardware,cfg['session'],log)


@pytest.mark.parametrize('status',[dict(statuCode=5),dict(statuCode=6,pos=dict(mapname='old')),
    dict(statuCode=6,pos=dict(mapname='L'),movement=0,agvSpeed=dict(x=float('nan'),t=0.)),
    dict(statuCode=6,pos=dict(mapname='L'),movement=0,agvSpeed=dict(x=0.,t=0.),emgstop=True)])
def test_worker_status_rejects_invalid_map_motion_and_faults(status):
    from DynamicMapping3D.head_lidar.startup import validate_saved_map_status
    with pytest.raises(RuntimeError):validate_saved_map_status(status,'L')


def test_worker_uses_final_map_and_does_not_command_fork_or_alignment(tmp_path,monkeypatch):
    from FirstAutoTestV8 import main,runtime,table_api
    from FirstAutoTestV8.core.models import CarriageScanResult
    from DynamicMapping3D.head_lidar import startup,compute,pose_source
    import websocket
    captured=tmp_path/'cloud.json';captured.write_text('{}');events=[]
    scan=CarriageScanResult(**source()['raw_scan'])
    monkeypatch.setattr(compute,'install_startup',lambda *a:None)
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    monkeypatch.setattr(table_api,'get_agv_status',lambda *a,**kw:dict(statuCode=6,pos=dict(mapname='L'),
        movement=0,agvSpeed=dict(x=0.,t=0.)))
    monkeypatch.setattr(main,'ensure_fork_lowered_before_scan',lambda *a:pytest.fail('fork command'))
    monkeypatch.setattr(startup,'rotate_in_place_to_yaw',lambda *a:pytest.fail('rotation'),raising=False)
    monkeypatch.setattr(main,'read_car_pose_from_ws',lambda *a,**kw:dict(x=2.5,y=-1.1,yaw=.23))
    monkeypatch.setattr(pose_source,'read_pose',lambda *a,**kw:dict(x=2.5,y=-1.1,yaw=.23))
    monkeypatch.setattr(main,'scan_carriage',lambda *a:(events.append('scan') or scan))
    monkeypatch.setattr(runtime,'carriage_model_diagnostics',dict(scan_capture_path=str(captured)))
    monkeypatch.setattr(runtime,'head_scan_backend_installed',None,raising=False)
    monkeypatch.setitem(CONFIG,'log_dir',str(tmp_path));monkeypatch.setitem(CONFIG,'carriage_model',copy.deepcopy(CONFIG['carriage_model']))
    request=tmp_path/'request.json';out=tmp_path/'out.json'
    request.write_text(json.dumps(dict(purpose='saved_map_scan',startup_run_id='run',batch_id='batch',
        global_map='G',local_map='L',pose_epoch=7,log_dir=str(tmp_path),websocket_url='ws://offline.invalid',
        compute_backend='python',mapping_config={},entry_direction=1,align=False,plan_six=True)))
    startup.worker(request,out);result=json.loads(out.read_text())
    assert events==['scan'] and 'planning_snapshot' not in result and 'mapping_frame' not in result
    assert result['local_frame']['frame']=='final_local_map' and result['local_frame']['pose_epoch']==7
    assert result['controller_pose']==dict(x=2.5,y=-1.1,yaw=.23)


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('yaw',[0.,.6])
def test_real_c_to_s_loop_returns_to_recorded_nonzero_s(entry,yaw):
    from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld,SimController
    from FirstAutoTestV8.core.wheel_mapping import MappingLine
    world=FakeWorld(entry);controller=SimController(world)
    controller.config['head_route']='SASC'
    s=(2.,-1.,.2,0.,0.,yaw)
    controller.configure_saved_map_return(s,position_tolerance_m=.05,yaw_tolerance_deg=2.)
    # Simulate completed S->A->C and retain continuous fake TABLE feedback.
    controller.completed_legs=['mapping_s_to_a','mapping_a_to_c']
    world.x=-entry*.8
    def pose(*a,**kw):
        world.sleep(.001)
        return dict(x=s[0]+world.x*math.cos(yaw),y=s[1]+world.x*math.sin(yaw),yaw=yaw,received_at=world.now)
    controller.pose_reader=pose;controller.line=MappingLine(*[s[i] for i in (0,1,5)])
    controller.outside_start_s=world.x;controller.guard.accept(pose())
    result=controller.run_segment('mapping_c_to_s',direction=entry)
    assert world.speed==0 and abs(world.x)<=.05
    assert result['target_longitudinal_m']==0.
    assert result['saved_s_return']['target_pose']==[s[0],s[1],s[5]]
    assert result['saved_s_return']['accepted'] is True


def test_overlay_uses_original_raster_and_produces_small_markers(tmp_path):
    import base64,io
    from PIL import Image
    flow,cfg,_=prepared(tmp_path);plan=build_saved_map_scan_plan(source(),flow.s)
    pixels=np.full((200,240),255,dtype=np.uint8);pixels[50:53,:]=0;pixels[:,160:163]=0
    buffer=io.BytesIO();Image.fromarray(pixels).save(buffer,format='PNG')
    response=dict(data=dict(mapName=flow.s.local_map,width=240,height=200,offx=0.,offy=-5.,resolution=.05,
        base64=base64.b64encode(buffer.getvalue()).decode()))
    from DynamicMapping3D.head_lidar.saved_frame import checked_projection,digest
    directory=tmp_path/'saved_map_scan';directory.mkdir()
    (directory/'local_projection.json').write_text(json.dumps(response))
    flow.s.head_mapping['saved_map_scan_projection']['digest']=digest(checked_projection(response,flow.s.local_map)[0])
    plan=build_saved_map_scan_plan(source(),flow.s)
    output=module.render_review(flow.s,plan,cfg['session'])
    assert Image.open(output).width>1000
    assert (tmp_path/'review/saved_map_scan_metrics.json').exists()


@pytest.mark.parametrize('fault',['lateral','yaw','past_s','wrong_direction'])
def test_return_deviation_stops_without_accepted_segment(fault):
    from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld,SimController
    from FirstAutoTestV8.core.wheel_mapping import MappingLine
    world=FakeWorld(1);controller=SimController(world);controller.config['head_route']='SASC'
    controller.configure_saved_map_return((0.,0.,0.,0.,0.,0.),position_tolerance_m=.05,yaw_tolerance_deg=2.)
    controller.completed_legs=['mapping_s_to_a','mapping_a_to_c'];world.x=-.8
    controller.line=MappingLine(0.,0.,0.);controller.outside_start_s=-.8
    lateral=.4 if fault=='lateral' else 0.
    yaw=.4 if fault=='yaw' else 0.
    if fault=='past_s':world.x=.1
    def pose(*a,**kw):
        world.sleep(.001)
        return dict(x=world.x,y=lateral,yaw=yaw,received_at=world.now)
    controller.pose_reader=pose;controller.guard.accept(pose())
    with pytest.raises((RuntimeError,ValueError)):
        controller.run_segment('mapping_c_to_s',direction=-1 if fault=='wrong_direction' else 1)
    assert world.speed==0 and controller.completed_legs==['mapping_s_to_a','mapping_a_to_c']


@pytest.mark.parametrize('fault',[None,'projection','localization','rescan'])
def test_full_service_orders_return_save_transform_init_and_scan(tmp_path,monkeypatch,fault):
    from DynamicMapping3D.head_lidar import service,hardware,saved_frame,startup
    from DynamicMapping3D.head_lidar.config import load
    from DynamicMapping3D.head_lidar.map_session import Session
    from DynamicMapping3D.head_lidar.tests.test_map_handoff import FakeHardware,Clock
    cfg=load();cfg.update(route='SASC',plan_six=True,local_plan_mode='saved_map_scan',compute_backend='python',
        session=str(tmp_path/'batch/session.json'),log_dir=str(tmp_path/'logs'))
    clock=Clock();original=hardware.make_workflow;events=[];devices=[]
    monkeypatch.setattr(hardware,'make_workflow',lambda *a,**kw:original(*a,**kw,clock=clock,sleep=clock.sleep))
    def forbidden(*a,**kw):pytest.fail('saved_map_scan must never register environment')
    monkeypatch.setattr(saved_frame,'resolve_final',forbidden)
    monkeypatch.setattr(saved_frame,'capture_global',forbidden)
    monkeypatch.setattr(saved_frame,'diagnose_saved_map_registration',forbidden)
    monkeypatch.setattr(module,'render_review',lambda *a:None)
    def factory(wc,journal,*,experiment,stationary):
        dev=FakeHardware();devices.append(dev);dev.experiment=experiment;dev.cfg=wc;dev.mapping_config={}
        def projection(name):
            import base64,io
            from PIL import Image
            events.append('projection')
            if fault=='projection':raise RuntimeError('local projection unavailable')
            assert name==dev.s.local_map
            buf=io.BytesIO();Image.new('L',(10,10),255).save(buf,format='PNG')
            return dict(data=dict(mapName=name,offx=0.,offy=0.,resolution=.05,width=10,height=10,
                base64=base64.b64encode(buf.getvalue()).decode()))
        dev.client=SimpleNamespace(get_all_maps=lambda:[],get_projection_maps=lambda:[],get_map_data=projection)
        def prepare():
            dev.s.head_mapping['global_planning_snapshot']=source();events.append('first_scan')
        dev.prepare_mapping=prepare
        def leg(name,direction):
            events.append(name)
            if name=='mapping_c_to_s':dev.s.head_mapping['saved_map_scan_return']=dict(saved_s_return=dict(accepted=True))
        dev.mapping_leg=leg
        finish=dev.finish_mapping
        def save():events.append('save');return finish()
        dev.finish_mapping=save
        switch=dev.switch_local
        def init(p):events.append('init');return switch(p)
        dev.switch_local=init
        def feedback(**kw):
            events.append('stable_window')
            return dict(available=True,map_name=dev.s.local_map,statuCode=6,pose6d=list(dev.value),
                stationary_safe=True,feedback_stable=fault!='localization',valid_window_samples=10,
                window_samples=10,score_min=None,score_max=None)
        dev.initialization_feedback_window=feedback
        dev._pose_guard=lambda:dict(pose=[dev.value[0],dev.value[1],dev.value[5]],
            frame=dict(epoch=dev.s.head_mapping['pose_epoch'],mode=6,map_name=dev.s.local_map))
        dev._same_pose=lambda _:dev._pose_guard()
        dev._status=lambda:dict(statuCode=6,pos=dict(mapname=dev.s.local_map),movement=0,agvSpeed=dict(x=0.,t=0.))
        dev.close=lambda:events.append('close')
        return dev
    def scan(*a,**kw):
        events.append('second_scan');kw['health']()
        if fault=='rescan':raise RuntimeError('fit failed')
        return dict(purpose='saved_map_scan',local_frame=dict(batch_id=kw['batch_id'],global_map=kw['global_map'],
            local_map=kw['local_map'],pose_epoch=kw['pose_epoch'],frame='final_local_map',
            pose_source='controller_table_0x100',run_id='service-scan'),scan_result=source()['raw_scan'],
            scan_capture_path='/tmp/service-scan.json',scan_guard=dict(stationary=True))
    monkeypatch.setattr(startup,'prepare_saved_map_scan',scan)
    if fault:
        with pytest.raises(service.MappingOperationError):
            service.run_operation(cfg,'create-map',switch_after_save=True,hardware_factory=factory)
        assert not (tmp_path/'batch/six_box_plan.json').exists()
        assert events.count('second_scan')==(1 if fault=='rescan' else 0)
        assert events.count('init')==1
    else:
        result=service.run_operation(cfg,'create-map',switch_after_save=True,hardware_factory=factory)
        s=Session.load(result.session_path)
        plan,context,scan,tasks,goals=load_local_plan(result.planning_snapshot_path,s)
        assert plan['mode']=='saved_map_scan' and len(tasks)==6
        assert s.head_mapping['final_frame_policy']=='s_anchor_no_registration_v1'
        assert s.head_mapping['final_frame_required'] is False
        assert 'final_frame_relation' not in s.head_mapping
        assert plan['transform']['basis']=='same_physical_S_before_motion'
        assert plan['registration_comparison']['mode']=='s_anchor_transform'
        assert events==['first_scan','mapping_s_to_a','mapping_a_to_c','mapping_c_to_s',
                        'save','init','stable_window','projection','second_scan','close']
        assert result.initialization_accepted and s.local_e!=s.local_s


def test_frozen_plan_replay_does_not_read_changed_runtime_layout(tmp_path,monkeypatch):
    flow,_,_=prepared(tmp_path);src=flow.s.head_mapping['global_planning_snapshot']
    before=build_saved_map_scan_plan(src,flow.s)
    monkeypatch.setitem(CONFIG,'point20_base',dict(前后偏移=3.,横向偏移=1.,yaw偏移=30.))
    monkeypatch.setitem(CONFIG,'turnaround_box_geometry_by_box',{})
    monkeypatch.setitem(CONFIG,'turnaround_box_geometry',{})
    monkeypatch.setitem(CONFIG,'box_layouts',{})
    assert build_saved_map_scan_plan(src,flow.s)==before


@pytest.mark.parametrize('entry',[1,-1])
def test_real_three_leg_sasc_then_return(entry):
    from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld,SimController
    world=FakeWorld(entry);controller=SimController(world)
    controller.config.update(head_route='SASC',head_c_map_x_m=-entry*.8)
    controller.configure_saved_map_return((0.,0.,.2,0.,0.,0.),position_tolerance_m=.05,yaw_tolerance_deg=2.)
    for name,direction in [('mapping_s_to_a',entry),('mapping_a_to_c',-entry),('mapping_c_to_s',entry)]:
        result=controller.run_segment(name,direction=direction)
        assert world.speed==0
    assert controller.completed_legs==['mapping_s_to_a','mapping_a_to_c','mapping_c_to_s']
    assert result['saved_s_return']['accepted'] and abs(world.x)<.05


def test_execution_loads_v4_and_passes_handoff_and_exit_to_real_dispatcher(tmp_path,monkeypatch):
    from FirstAutoTestV8 import local_map_batch,main
    from FirstAutoTestV8.control import fork_motion
    flow,cfg,_=prepared(tmp_path);s=flow.s
    monkeypatch.setattr(module,'render_review',lambda *a:None)
    path=persist_plan(s,cfg['session']);flow.save()
    expected=build_saved_map_scan_plan(s.head_mapping['global_planning_snapshot'],s)
    monkeypatch.setattr('builtins.input',lambda *a:'')
    monkeypatch.setattr(main,'get_agv_status',lambda *a:dict(statuCode=6,pos=dict(mapname=s.local_map)))
    monkeypatch.setattr(fork_motion,'confirm_parked',lambda *a:None)
    monkeypatch.setattr(main,'ensure_fork_at_handoff_before_scan',lambda *a:None)
    monkeypatch.setattr(main,'_print_scan_result',lambda *a:None)
    calls=[]
    def run(*a,**kw):calls.append((a,kw));return [None]*6
    monkeypatch.setattr(main,'run_turnaround_workflow',run)
    recorder=SimpleNamespace(record_event=lambda *a,**kw:None,record_scan=lambda *a:None,start_total=lambda:None)
    batch=SimpleNamespace(batch_id=s.batch_id,session_path=cfg['session'],local_map=s.local_map,planning_snapshot_path=path)
    assert len(local_map_batch.execute_local_six('offline',batch,recorder))==6
    assert len(calls)==1
    args,kw=calls[0]
    assert kw['first_handoff_pose']==expected['first_handoff_pose']
    assert kw['exit_section_yaw']==expected['exit_section_yaw']
    assert kw['start_pose']==pytest.approx(expected['exit_scan_pose'])


def test_worker_guard_latches_transient_movement_even_if_fitter_discards_frame(tmp_path,monkeypatch):
    from FirstAutoTestV8 import main,runtime,table_api
    from FirstAutoTestV8.core.models import CarriageScanResult
    from DynamicMapping3D.head_lidar import startup,compute,pose_source
    import websocket
    original=main.read_car_pose_from_ws;calls=[];movement=[0]
    captured=tmp_path/'cloud.json';captured.write_text('{}')
    scan=CarriageScanResult(**source()['raw_scan'])
    monkeypatch.setattr(compute,'install_startup',lambda *a:None)
    monkeypatch.setattr(websocket,'create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    monkeypatch.setattr(table_api,'get_agv_status',lambda *a,**kw:dict(statuCode=6,pos=dict(mapname='L'),
        movement=movement[0],agvSpeed=dict(x=0.,t=0.)))
    monkeypatch.setattr(pose_source,'read_pose',lambda *a,**kw:dict(x=2.,y=1.,yaw=.3))
    monkeypatch.setattr(main,'ensure_fork_lowered_before_scan',lambda *a:pytest.fail('fork'))
    def scan_with_bad_frame(ws):
        movement[0]=1
        with pytest.raises(RuntimeError):main.read_car_pose_from_ws(ws)
        movement[0]=0
        return scan
    monkeypatch.setattr(main,'scan_carriage',scan_with_bad_frame)
    monkeypatch.setattr(runtime,'carriage_model_diagnostics',dict(scan_capture_path=str(captured)))
    monkeypatch.setattr(runtime,'head_scan_backend_installed',None,raising=False)
    monkeypatch.setitem(CONFIG,'log_dir',str(tmp_path));monkeypatch.setitem(CONFIG,'carriage_model',copy.deepcopy(CONFIG['carriage_model']))
    request=tmp_path/'request.json';output=tmp_path/'out.json'
    request.write_text(json.dumps(dict(purpose='saved_map_scan',startup_run_id='run',batch_id='batch',
        global_map='G',local_map='L',pose_epoch=7,log_dir=str(tmp_path),websocket_url='ws://offline.invalid',
        compute_backend='python',mapping_config={},entry_direction=1,align=False)))
    with pytest.raises(RuntimeError,match='已有位姿或状态异常'):startup.worker(request,output)
    assert json.loads(output.read_text())['status']=='failed'
    assert main.read_car_pose_from_ws is original


def test_registered_v3_history_retains_original_relation_and_loads(tmp_path,monkeypatch):
    flow,cfg,_=prepared(tmp_path,registered=True);s=flow.s
    monkeypatch.setattr(module,'render_review',lambda *a:None)
    plan=build_saved_map_scan_plan(source(),s)
    assert plan['schema_version']==3
    assert plan['registration_comparison']['mode']=='saved_map_registration'
    assert plan['transform']==s.head_mapping['final_frame_relation']
    path=persist_plan(s,cfg['session']);flow.save()
    assert load_local_plan(path,s)[0]==plan
    assert 'final_frame_policy' not in s.head_mapping


@pytest.mark.parametrize('corrupt',['required','final','policy','anchors','projection'])
def test_no_registration_policy_is_explicit_and_cannot_mix_frames(tmp_path,corrupt):
    flow,_,_=prepared(tmp_path);s=flow.s
    if corrupt=='required':s.head_mapping['final_frame_required']=True
    if corrupt=='final':bind_final(s)
    if corrupt=='policy':s.head_mapping['final_frame_policy']='unknown'
    if corrupt=='anchors':s.local_s=(s.local_s[0]+.1,*s.local_s[1:])
    if corrupt=='projection':s.head_mapping['saved_map_scan_projection']['local_map']='other'
    with pytest.raises(ValueError):build_saved_map_scan_plan(source(),s)


def test_no_registration_initializes_actual_e_and_restores_using_s_pair(tmp_path):
    from DynamicMapping3D.head_lidar.map_session import initialization_pose
    from DynamicMapping3D.head_lidar.rigid_transform import global_initialization,pose_matrix
    flow,_,_=prepared(tmp_path);s=flow.s
    assert initialization_pose(s)==s.local_e[:2]+(s.local_s[2],)+s.local_e[3:]
    actual=(5.,-2.,.4,.01,-.02,.6)
    _,raw,initial=global_initialization(s,actual)
    expected=pose_matrix(s.global_s_3d)@np.linalg.inv(pose_matrix(s.local_s))@pose_matrix(actual)
    assert np.allclose(pose_matrix(raw),expected)
    assert initial[2]==s.global_s_3d[2]
    assert initial[:2]==raw[:2] and initial[3:]==raw[3:]


def test_real_prepare_mapping_has_no_global_projection_dependency(tmp_path,monkeypatch):
    from DynamicMapping3D.head_lidar.hardware import HeadHardware
    from DynamicMapping3D.adapters import Hardware
    from DynamicMapping3D.head_lidar import saved_frame
    flow,cfg,_=prepared(tmp_path);s=flow.s;src=s.head_mapping['global_planning_snapshot']
    hw=HeadHardware.__new__(HeadHardware)
    hw.s=s;hw.stationary=False;hw.cfg=cfg
    hw.experiment=dict(plan_six=True,local_plan_mode='saved_map_scan')
    completion=dict(run_id=src['scan_run_id'],state='completed',alignment_requested=True)
    hw.startup=dict(planning_snapshot=src,alignment_completion=completion)
    hw.alignment_completion=completion;hw._global_anchor_pose={'pose':[1.,2.,.3]}
    hw._require_alignment_completion=lambda:None;hw._same_pose=lambda _:None
    hw._pose_guard=lambda:hw._global_anchor_pose
    def forbidden(*a,**kw):pytest.fail('no global map projection or environment registration allowed')
    hw.client=SimpleNamespace(get_map_data=forbidden)
    monkeypatch.setattr(saved_frame,'capture_global',forbidden)
    monkeypatch.setattr(saved_frame,'solve',forbidden)
    monkeypatch.setattr(Hardware,'prepare_mapping',lambda *a:None)
    HeadHardware.prepare_mapping(hw)
    assert s.head_mapping['global_planning_snapshot']==src
    assert s.head_mapping['final_frame_required'] is False
    assert s.head_mapping['final_frame_policy']=='s_anchor_no_registration_v1'
    assert 'final_frame_inputs' not in s.head_mapping
