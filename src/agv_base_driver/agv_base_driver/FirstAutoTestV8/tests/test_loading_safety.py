import copy
from dataclasses import replace
import time
from types import SimpleNamespace
import pytest
from FirstAutoTestV8.core.loading_safety import LoadingSafetyConfig,LoadingSafetyError,EntryTrigger
from FirstAutoTestV8.control import loading_safety as module
from FirstAutoTestV8.core.models import BoxTask


@pytest.fixture(autouse=True)
def no_vehicle_connections(monkeypatch):
    monkeypatch.setattr('socket.socket.connect',lambda *a,**kw:pytest.fail('Unit test attempted a live connection'))


class Session:
    def __init__(self,channels):
        self.channels=channels;self.events=[]
        self.value=dict(session_id='offline-session',sources=dict(dynamic='program'),connected=True,age_s=0.,sample_age_s=0.,active=True,paused=False,aborted=False,
            error=None,guard_instance='test-guard',guard_owned=False,manual_hold=False,
            manual_confirmation_required=False,soft_stop=False,guard_state='off',gate_enabled=False,
            task_generation=0,task=None,armed=False,channels={k:dict(enabled=False,monitored=False) for k in channels},
            sensors={('3d' if k=='cargo' else k):dict(fresh=True,valid=False) for k in channels})
    def status(self):return copy.deepcopy(self.value)
    def prepare_task(self,box,p18,p20,map_id):
        v=self.value;v['task_generation']+=1
        v['task']=dict(box_index=box,point18=list(p18),point20=list(p20),map_id=map_id,generation=v['task_generation'])
        if 'cargo' in self.channels:
            v['dynamic']=dict(session_id=v['session_id']+':'+str(v['task_generation']),box_index=box,
                map_id=map_id,enabled=True,age_s=0.,fault=False)
        self.events.append(('prepare',box,map_id));return self.status()
    def switch_loading(self,enabled,generation,**kw):
        assert generation==self.value['task_generation']
        self.events.append(('switch',enabled,generation))
        self.value.update(gate_enabled=enabled,armed=enabled,guard_state='clear' if enabled else 'off')
        for k in self.channels:
            self.value['channels'][k].update(enabled=enabled,monitored=enabled)
            self.value['sensors']['3d' if k=='cargo' else k]['valid']=enabled
        return self.status()
    def end_task(self):self.events.append(('end',));self.value['task']=None
    def finish(self):self.events.append(('finish',));self.value['active']=False
    def abort(self,reason):self.events.append(('abort',reason));self.value['aborted']=True
    def close(self):self.events.append(('close',));self.value['connected']=False


class Vehicle:
    def __init__(self,name='local'):
        self.name=name;self.pose=(-2.,0.,0.);self.soft=False;self.movement=0
    def status(self,ws=None,**kw):
        return dict(statuCode=6,pos=dict(mapname=self.name),movement=self.movement,issoftpause=self.soft,
            emgstop=False,collisionwarning=False,errorcode=[10003] if self.soft else [])


def make(config=None,**kwargs):
    cfg=config or LoadingSafetyConfig(True,True)
    s=Session(cfg.channels);v=Vehicle();rec=SimpleNamespace(record_event=lambda *a,**kw:None)
    client=SimpleNamespace(open=lambda **kw:s)
    m=module.LoadingSafety('offline',cfg,v.name,client,rec,status_reader=v.status,
        pose_reader=lambda ws:v.pose,parked=lambda ws:None,**kwargs)
    return m,s,v


def task(box=1):return BoxTask((3.,0.,0.),(2.,0.,0.),(1.,0.,0.),(0.,0.,0.),box_index=box)


def test_second_box_holds_minimum_before_fork_and_restores_after_heads():
    from FirstAutoTestV8.control.door_loading import DoorLoadingSafety, SUSPENDED

    control = object.__new__(DoorLoadingSafety)
    events = []
    control.ws = 'offline'
    control.task = task(2)
    control.generation = 2
    control.zone = SimpleNamespace(project=lambda pose: (2. - pose[0], pose[1]),
                                   within_width=lambda offset: True)
    control.batch_cargo = control.roi_deferred = control.roi_active = True
    control.returning = control.failed = False
    control.door_phase = 'done'
    control.pending = None
    pose = control.task.point_20
    control.pose_reader = lambda ws: pose
    control._controller = lambda: None
    control._status = lambda: {}
    control._check_channels = lambda state: None
    control._emit = lambda *a, **kw: None
    control._collect = lambda pose: None
    control.wait_if_paused = lambda ws: 0.
    control.parked = lambda ws: events.append('parked')

    def hold(generation):
        assert generation == 2
        events.append('hold')
        return dict(task_generation=2, dynamic=dict(mode='held', evaluation_valid=True, effective_max_x=1.47))

    control.session = SimpleNamespace(hold_loading_minimum=hold)
    control.end_traversal()
    assert events == ['parked', 'hold']
    control.begin(control.task, pose, returning=True)

    def submit(channels, enabled, actual):
        events.append((channels, enabled))
        if channels == SUSPENDED:
            control.pending = (channels, enabled)
        else:
            control.roi_active = False

    control._submit = submit
    for x in (3., 2.6, 2.01):
        pose = (x, 0., 0.)
        control._poll(control.ws)
    assert events == ['parked', 'hold']
    pose = (2., 0., 0.)
    control._poll(control.ws)
    control._poll(control.ws)
    assert events[-1] == (SUSPENDED, True)
    assert len(events) == 3
    control.pending = None
    control.door_phase = 'on'
    control._poll(control.ws)
    control._poll(control.ws)
    assert events == ['parked', 'hold', (SUSPENDED, True), (('cargo',), False)]


@pytest.mark.parametrize('box', (1, 3, 5))
def test_odd_box_cargo_y_limit_switches_at_three_meters_once(box):
    from FirstAutoTestV8.control.door_loading import (
        CARGO_Y_LIMIT_DISTANCE_M, DoorLoadingSafety,
    )

    control = object.__new__(DoorLoadingSafety)
    control.batch_cargo = True
    control.task = task(box)
    control.generation = box
    control.returning = False
    control.cargo_y_limited = False
    calls = []
    control.session = SimpleNamespace(
        switch_cargo_y_limit=lambda generation, limited:
            calls.append((generation, limited)) or {'limited': limited})
    control._emit = lambda *args, **kwargs: None

    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M + .01)
    assert calls == []
    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M)
    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M - .1)
    assert calls == [(box, True)]
    assert control.cargo_y_limited

    control.returning = True
    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M - .01)
    assert control.cargo_y_limited
    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M)
    control._switch_cargo_y_at_boundary(CARGO_Y_LIMIT_DISTANCE_M + .1)
    assert calls == [(box, True), (box, False)]
    assert not control.cargo_y_limited


@pytest.mark.parametrize('box', (2, 4, 6))
def test_even_box_does_not_switch_cargo_y_limit(box):
    from FirstAutoTestV8.control.door_loading import DoorLoadingSafety

    control = object.__new__(DoorLoadingSafety)
    control.batch_cargo = True
    control.task = task(box)
    control.generation = box
    control.returning = False
    control.cargo_y_limited = False
    control.session = SimpleNamespace(
        switch_cargo_y_limit=lambda *args: pytest.fail('unexpected cargo Y limit change'))
    control._switch_cargo_y_at_boundary(2.0)


def activate(m,v):
    target=m.task.point_16 if m.task.box_index<=4 else m.task.point_17
    v.pose=(target[0]-.2,target[1],target[2]);m('offline')
    assert m.phase=='enabling'
    m.future.result(timeout=1);m('offline')
    assert m.phase=='active'


def test_disabled_is_zero_external_resources(monkeypatch):
    monkeypatch.setattr(module,'peer',lambda *a:pytest.fail('disabled safety loaded external SDK'))
    assert module.create('offline',{},'original') is None


@pytest.mark.parametrize('bad',[{'cargo_enabled':1},{'suspended_enabled':None},{'enable_distance_m':0},
    {'switch_timeout_s':float('nan')},{'control_url':'http://localhost'}])
def test_invalid_config_fails_before_resources(bad):
    with pytest.raises((ValueError,TypeError)):LoadingSafetyConfig.load(dict(loading_safety=bad))


def test_trigger_boundary_and_crossed_sample():
    assert EntryTrigger((-2,0),(0,0),.3).sample((-.3,0))
    assert not EntryTrigger((-2,0),(0,0),.3).sample((-.31,0))
    with pytest.raises(LoadingSafetyError):EntryTrigger((-2,0),(0,0),.3).sample((1,0))


@pytest.mark.parametrize('cfg',[LoadingSafetyConfig(True,False),LoadingSafetyConfig(False,True),LoadingSafetyConfig(True,True)])
@pytest.mark.parametrize('box',range(1,7))
def test_each_box_trigger_and_off_before_drop(cfg,box):
    m,s,v=make(cfg);m.prepare(task(box),v.pose)
    assert m.trigger_node==(16 if box<=4 else 17)
    assert not any(e[0]=='switch' for e in s.events)
    activate(m,v)
    v.pose=(3.,0.,0.);m.arrive()
    assert not s.value['gate_enabled'] and s.value['task'] is None
    assert [e[1] for e in s.events if e[0]=='switch']==[True,False]
    m.finish()


@pytest.mark.parametrize('change',[dict(connected=False),dict(age_s=2.),dict(paused=True),dict(guard_instance='other'),
    dict(manual_hold=True)])
def test_bad_status_never_opens_next_detection(change):
    m,s,v=make();m.prepare(task(),v.pose);s.value.update(change)
    with pytest.raises(LoadingSafetyError):m('offline')
    assert not any(e[0]=='switch' for e in s.events)
    m.abort('failed')


def test_wrong_map_or_task_rejected_and_no_second_conversion():
    m,s,v=make();m.prepare(task(),v.pose)
    assert s.events[0]==('prepare',1,'6:local')
    assert s.value['task']['point20']==[3.,0.,0.]
    s.value['task']['generation']+=1
    with pytest.raises(LoadingSafetyError):m('offline')
    m.abort('wrong task')
    m,s,v=make();m.prepare(task(),v.pose);v.name='wrong'
    with pytest.raises(LoadingSafetyError):m('offline')
    m.abort('wrong map')


def test_missed_trigger_and_unprotected_arrival_fail():
    m,s,v=make();m.prepare(task(),v.pose);v.pose=(2.,0.,0.)
    with pytest.raises(LoadingSafetyError):m('offline')
    assert not any(e[0]=='switch' for e in s.events)
    with pytest.raises(LoadingSafetyError):m.arrive()
    m.abort('missed')


def test_activation_timeout_and_late_reply_are_not_accepted():
    clock=[10.];m,s,v=make(clock=lambda:clock[0]);m.prepare(task(),v.pose)
    activate_pose=(-.2,0.,0.);v.pose=activate_pose
    original=s.switch_loading
    def late(*a,**kw):clock[0]+=2;return original(*a,**kw)
    s.switch_loading=late;m('offline');m.future.result(timeout=1)
    with pytest.raises(LoadingSafetyError):m('offline')
    assert m.failed
    m.abort('late');assert not s.value['connected']


def test_owned_obstacle_pause_preserves_route_and_accounts_time():
    clock=[10.]
    def sleep(dt):
        clock[0]+=dt
        if clock[0]>=10.8:
            s.value.update(guard_owned=False,soft_stop=False,guard_state='clear');v.soft=False
    m,s,v=make(clock=lambda:clock[0],sleep=sleep);m.prepare(task(),v.pose);activate(m,v)
    s.value.update(guard_owned=True,soft_stop=True,guard_state='stopped');v.soft=True
    paused=m.wait_if_paused('offline')
    assert paused>=.8 and m.phase=='active'
    assert len([e for e in s.events if e[0]=='switch'])==1
    v.pose=(3.,0.,0.);m.arrive();m.finish()


def test_foreign_soft_stop_never_auto_resumes():
    m,s,v=make();m.prepare(task(),v.pose);activate(m,v)
    s.value.update(guard_owned=False,soft_stop=True);v.soft=True
    with pytest.raises(LoadingSafetyError):m.wait_if_paused('offline')
    m.abort('external stop')


def test_sdk_old_gateway_fails_before_legacy_open(monkeypatch):
    sdk=module.peer('obstacle_control');calls=[]
    class Old:
        def __init__(self,*a):pass
        def _rpc(self,cmd,**kw):calls.append(cmd);raise sdk.NotReady('unknown command')
        def close(self):calls.append('close')
    monkeypatch.setattr(sdk,'ObstacleSession',Old)
    with pytest.raises(sdk.NotReady):sdk.ObstacleClient('ws://offline.invalid').open(channels=['cargo'],start_enabled=False)
    assert calls==['capabilities','close']


def test_idle_session_cannot_be_enabled_during_mapping():
    m,s,v=make();m.map_name='';m.ws=None;m.idle()
    assert not any(e[0]=='switch' for e in s.events)
    m.attach('offline','local');assert m.map_name=='local'
    s.value['channels']['cargo']['enabled']=True
    with pytest.raises(LoadingSafetyError):m.idle()
    m.abort('external enable')


@pytest.mark.parametrize('failure',[None,'mapping','preflight'])
def test_local_mapping_reserves_off_session_before_any_mapping_motion(tmp_path,monkeypatch,failure):
    from FirstAutoTestV8 import local_map_batch as b
    from FirstAutoTestV8.config import CONFIG
    from DynamicMapping3D import api
    from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready
    flow,cfg=ready(tmp_path);events=[]
    monkeypatch.setitem(CONFIG,'loading_safety',dict(suspended_enabled=True,cargo_enabled=True))
    monkeypatch.setattr('builtins.input',lambda p:'')
    monkeypatch.setattr('DynamicMapping3D.head_lidar.config.load',lambda p:dict(websocket_url='ws://offline-map.invalid',route='SASC'))
    m=SimpleNamespace(closed=False)
    def idle():
        events.append('idle')
        if failure=='mapping' and 'map' in events:raise RuntimeError('external detection')
    def finish():events.append('finish');m.closed=True
    def abort(exc):events.append('abort');m.closed=True
    m.idle=idle;m.finish=finish;m.abort=abort
    def factory(ws,raw,map_name,recorder):
        assert ws is None and map_name=='';events.append('safety')
        if failure=='preflight':raise RuntimeError('conflict')
        return m
    monkeypatch.setattr(module,'create',factory)
    result=SimpleNamespace(session_path=cfg['session'],batch_id=flow.s.batch_id,local_map=flow.s.local_map,
        global_map=flow.s.global_map,initialization_accepted=True,
        feedback=dict(map_name=flow.s.local_map,statuCode=6,stationary_safe=True,feedback_stable=True))
    def create(*a,**kw):events.append('map');kw['on_progress'](dict(phase='building'));return result
    monkeypatch.setattr(api,'create_local_map',create)
    def six(ws,batch,recorder,**kw):assert kw['loading_safety'] is m;events.append('six');return [0]*6
    monkeypatch.setattr(b,'execute_local_six',six)
    def restore(*a,**kw):
        assert m.closed;events.append('restore');kw['on_progress'](dict(phase='restore'))
        return SimpleNamespace(initialization_accepted=True,feedback=dict(map_name=flow.s.global_map,
            statuCode=6,stationary_safe=True,feedback_stable=True))
    monkeypatch.setattr(api,'restore_global',restore)
    monkeypatch.setattr('websocket.create_connection',lambda *a,**kw:SimpleNamespace(close=lambda:None))
    recorder=SimpleNamespace(record_event=lambda *a,**kw:None)
    if failure:
        with pytest.raises(RuntimeError):b.run_local_batch('ws://offline-map.invalid',recorder)
        assert 'six' not in events and 'restore' not in events
        assert events.count('abort')==(1 if failure=='mapping' else 0)
    else:
        assert len(b.run_local_batch('ws://offline-map.invalid',recorder))==6
        assert events==['safety','idle','map','idle','six','finish','restore']


def test_controller_stop_precedes_gateway_ownership_update():
    clock=[10.]
    def sleep(dt):
        clock[0]+=dt
        if clock[0]>=10.2:s.value.update(guard_owned=True,soft_stop=True,guard_state='stopped')
        if clock[0]>=11.4:
            s.value.update(guard_owned=False,soft_stop=False,guard_state='clear');v.soft=False
    m,s,v=make(clock=lambda:clock[0],sleep=sleep);m.prepare(task(),v.pose);activate(m,v)
    v.soft=True  # Gateway still reports the preceding clear snapshot.
    m('offline')
    assert m.wait_if_paused('offline')>=1.4
    assert m.wait_if_paused('offline')==0
    assert not m.failed and len([e for e in s.events if e[0]=='switch'])==1
    v.pose=(3.,0.,0.);m.arrive();m.finish()


@pytest.mark.parametrize('late_in_callback',[False,True])
def test_route_wait_extends_timeout_and_rereads_completion(monkeypatch,late_in_callback):
    from FirstAutoTestV8 import route_control as r
    clock=SimpleNamespace(now=0.)
    clock.time=lambda:clock.now
    clock.sleep=lambda seconds:setattr(clock,'now',clock.now+seconds)
    monkeypatch.setattr(r,'time',clock)
    states=iter([1,0,0]);checks=[]
    monkeypatch.setattr(r,'read_table_u8',lambda *a:next(states))
    monkeypatch.setattr(r,'_read_route_deviation',lambda *a:None)
    monkeypatch.setattr(r,'_raise_route_deviation_if_needed',lambda *a:None)
    monkeypatch.setattr(r,'_poll_route_status_for_deviation',lambda *a:None)
    monkeypatch.setattr(r,'_check_route_stop_status',lambda *a:checks.append(clock.now))
    class Poll:
        count=0;credit=0.;used=False
        def __call__(self,ws):
            self.count+=1
            if late_in_callback and self.count==2:
                self.credit=2.;clock.now+=2
        def wait_if_paused(self,ws):
            if not late_in_callback and not self.used:
                self.used=True;clock.now+=2;return 2.
            value=self.credit;self.credit=0.;return value
    r.wait_until_stopped2('offline',timeout=1.,on_poll=Poll())
    assert len(checks)==1 and checks[0]>=2.


@pytest.mark.parametrize('local_mode',[False,True])
@pytest.mark.parametrize('cargo,suspended',[(True,False),(False,True),(True,True)])
@pytest.mark.parametrize('fault',[None,'activation','shutdown','map','connection'])
def test_formal_six_executor_with_loading_safety(tmp_path,monkeypatch,local_mode,cargo,suspended,fault):
    from contextlib import nullcontext
    from dataclasses import asdict
    from FirstAutoTestV8 import workflow,table_api
    from FirstAutoTestV8.config import CONFIG,FORK_DOWN_HEIGHT
    from FirstAutoTestV8.workflows import turnaround as t
    from FirstAutoTestV8.core.six_box import SixBoxMapContext,SixBoxReturnGoals
    from FirstAutoTestV8.control.route_builder import decode_route_writes
    from FirstAutoTestV8.control import rotation
    from DynamicMapping3D.head_lidar.tests.test_local_six_integration import source,persist_plan_for_test
    from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready
    from FirstAutoTestV8.core.batch_plan import load_local_plan
    cfg=LoadingSafetyConfig(suspended,cargo)
    monkeypatch.setitem(CONFIG,'loading_safety',asdict(cfg))
    if local_mode:
        flow,config=ready(tmp_path);p=persist_plan_for_test(flow,config)
        plan,ctx,scan,tasks,goals=load_local_plan(p,flow.s)
        plane=scan.scan_pose;yaw=scan.carriage_angle
    else:
        src=source();tasks=tuple(BoxTask(**value) for value in src['tasks'])
        ctx=SixBoxMapContext(map_name='original');goals=SixBoxReturnGoals.from_global_config(CONFIG,ctx)
        plane=src['scan']['scan_pose'];yaw=src['scan']['carriage_angle']
    v=Vehicle(ctx.map_name);v.pose=(-6.,3.,.2);s=Session(cfg.channels)
    original_switch=s.switch_loading
    def switch(enabled,generation,**kw):
        if (fault=='activation' and enabled) or (fault=='shutdown' and not enabled):
            s.events.append(('failed_switch',enabled));raise RuntimeError('simulated switch failure')
        result=original_switch(enabled,generation,**kw)
        if fault=='connection' and enabled:s.value['connected']=False
        return result
    s.switch_loading=switch
    monkeypatch.setattr(module,'peer',lambda name:SimpleNamespace(ObstacleClient=lambda *a,**kw:SimpleNamespace(open=lambda **kw:s)))
    monkeypatch.setattr(table_api,'get_agv_status',v.status);monkeypatch.setattr(t,'get_agv_status',v.status)
    stops=[]
    monkeypatch.setattr(table_api,'send_emergency_stop',lambda *a,**kw:stops.append(True))
    monkeypatch.setattr(t,'_readonly_with_manual_recovery',lambda ws,operation,*a,**kw:operation())
    def fail(exc):raise exc
    monkeypatch.setattr(t,'_hold_unknown_recovery',fail)
    monkeypatch.setattr(t.fork_motion,'read_status',lambda ws:v.status())
    monkeypatch.setattr(t.fork_motion,'read_pose',lambda ws:v.pose)
    monkeypatch.setattr(t.fork_motion,'read_height',lambda ws:.11)
    def parked(ws):assert v.movement==0
    monkeypatch.setattr(t.fork_motion,'confirm_parked',parked)
    lowers=[];handshakes=[];routes=[]
    def fork(ws,height,*a,**kw):
        if kw.get('send'):
            assert height==FORK_DOWN_HEIGHT and not s.value['gate_enabled'] and s.value['task'] is None
            lowers.append(height)
    monkeypatch.setattr(t,'_wait_fork_with_manual_recovery',fork)
    monkeypatch.setattr(t,'_wait_for_turnaround_stop',lambda *a,**kw:None)
    def handshake(index,**kw):
        assert not s.value['gate_enabled'] and s.value['task'] is None
        handshakes.append(index)
    monkeypatch.setattr(t,'_wait_handshake_ok',handshake)
    def rotate(*a,**kw):v.pose=(*v.pose[:2],kw.get('target_yaw',v.pose[2]+3.141592653589793))
    monkeypatch.setattr(t,'_rotate',rotate);monkeypatch.setattr(rotation,'_announce_rotation',lambda *a:None)
    monkeypatch.setattr(t,'entry_warning',lambda ws:nullcontext())
    for name in ('set_fixed_loading_route1_parameters','set_fixed_loading_route2_parameters','set_fixed_return_parameters','set_fixed_final_return_parameters'):
        monkeypatch.setattr(t,name,lambda *a:None)
    monkeypatch.setattr(workflow,'_read_pose_with_context',lambda *a:dict(zip(('x','y','yaw'),v.pose)))
    class Monitor:
        def __init__(self,**kw):self.triggered=self.acknowledged=self.overlap_observed=False
    monkeypatch.setattr(t,'MovingForkMonitor',Monitor)
    def execute(ws,writes,*a,**kw):
        nodes=decode_route_writes(writes);routes.append([n.node_id for n in nodes]);monitor=kw.get('on_poll')
        for node in nodes:
            v.pose=node.pose.as_tuple();v.movement=int(node is not nodes[-1])
            if isinstance(monitor,module.LoadingSafety):
                if fault=='map' and node.node_id==monitor.trigger_node:v.name='another-map'
                monitor(ws)
                if monitor.future is not None:
                    try:monitor.future.result(timeout=1)
                    except RuntimeError:pass
                    monitor(ws)
            elif monitor is not None:monitor.triggered=monitor.acknowledged=True
    monkeypatch.setattr(workflow,'_execute_route',execute)
    def run():return t.run('offline',tasks,start_pose=plane,carriage_yaw=yaw,placement_prepared=True,
                 map_context=ctx,return_goals=goals,confirmation_mode='handshake_turnaround')
    skipped_first = cargo or suspended
    if fault:
        with pytest.raises(RuntimeError):run()
        assert handshakes == ([1, 2] if skipped_first else [1])
        assert len(lowers) == int(skipped_first) and stops == [True]
        assert len([e for e in s.events if e[0]=='prepare'])==1
        assert not any(e[0]=='finish' for e in s.events)
        assert s.value['connected'] is False
        return
    result=run()
    assert len(result)==6 and len(lowers)==6 and handshakes==list(range(1,7))
    assert len(routes)==(12 if local_mode else 13)
    events=s.events
    prepared_boxes = list(range(2 if skipped_first else 1, 7))
    assert [e[1] for e in events if e[0]=='prepare'] == prepared_boxes
    assert [e[1] for e in events if e[0]=='switch'] == [True,False]*len(prepared_boxes)
    assert all(e[2]=='6:'+ctx.map_name for e in events if e[0]=='prepare')
    assert events[-1]==('finish',) and not any(e[0]=='abort' for e in events)
