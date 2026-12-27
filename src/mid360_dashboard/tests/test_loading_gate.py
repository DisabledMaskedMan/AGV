import asyncio
import copy
import functools
import pytest
from mid360_dashboard.obstacle_control import ControlError
from test_obstacle_control import Backend, Dynamic


def async_test(function):
    @functools.wraps(function)
    def run(*args,**kwargs):return asyncio.run(function(*args,**kwargs))
    return run


class PreparedDynamic(Dynamic):
    def enable_prepared(self):self.enable()
    def disable_prepared(self):self.disable()


class MinimumDynamic(PreparedDynamic):
    def __init__(self):
        super().__init__()
        self.fixed_attempts = 0
        self.fixed_cloud = True

    def hold_minimum(self):
        self.state.update(phase='hold_min', mode='held', effective_max_x=1.47, evaluation_valid=True)

    def restore_fixed(self):
        self.fixed_attempts += 1
        if not self.fixed_cloud:
            raise TimeoutError('等待固定框的新鲜有效点云')
        self.disable()


class LiveBackend(Backend):
    def __init__(self):
        super().__init__();self.frame=1
        self.guard.update(instance_id='test-guard',owned=False,manual_hold=False,
            emergency=False,manual_confirmation_required=False,detector_enabled=dict(self.detectors),
            sensors={k:dict(valid=False,fresh=True,frame_stamp=[1,0]) for k in self.detectors})
    async def set_detector(self,name,on):
        await super().set_detector(name,on)
        self.frame+=1
        self.guard['detector_enabled'][name]=on
        self.guard['sensors'][name]=dict(valid=on,fresh=True,frame_stamp=[self.frame,0])
    async def abort_guard(self,reason):
        await super().abort_guard(reason)
        self.guard.update(owned=True,soft_stop=True,manual_hold=True,state='manual')


def setup():
    b=LiveBackend();c=b.control(dynamic_factory=PreparedDynamic);owner=object()
    return b,c,owner


def spec(box=1,map_id='6:local'):
    return dict(box_index=box,point18=[2.,0.,0.],point20=[3.,0.,0.],map_id=map_id)


@async_test
@pytest.mark.parametrize('abort', [False, True])
async def test_batch_minimum_restores_after_door_or_confirmed_abort(abort):
    b = LiveBackend()
    c = b.control(dynamic_factory=MinimumDynamic)
    o = object()
    heads = ['suspended143', 'suspended110']
    await c.open(o, dict(channels=['cargo', *heads], start_enabled=False,
                         batch_suspended=True, batch_cargo=True))
    prepared = await c.prepare_loading(o, dict(spec(2), defer_dynamic=True))
    generation = prepared['task_generation']
    await c.warm_loading(o, dict(generation=generation))
    await c.session['roi_warm_job']
    detector = c.dynamic
    assert detector.state['phase'] == 'loading_min'
    await c.switch_loading(o, dict(generation=generation, enabled=True, channels=['cargo']))
    await c.switch_loading(o, dict(generation=generation, enabled=False, channels=heads))
    with pytest.raises(ControlError):
        await c.hold_loading_minimum(o, generation - 1)
    held = await c.hold_loading_minimum(o, generation)
    assert held['dynamic']['mode'] == 'held'
    assert held['dynamic']['effective_max_x'] == 1.47
    assert b.detectors['3d'] and b.guard['selected']['3d']
    if not abort:
        await c.switch_loading(o, dict(generation=generation, enabled=True, channels=heads))
        await c.switch_loading(o, dict(generation=generation, enabled=False, channels=['cargo']))
        assert b.detectors['3d'] and b.guard['selected']['3d']
        await c.end_task(o)
        assert detector.fixed_attempts == 1 and detector.closed is True
        assert b.stops == []
        return

    reason = '路线脱离：TABLE 0x212=1，phase=turnaround_return，route=2->29'
    await c.abort(o, reason)
    await c.disconnect(o)
    b.guard['soft_stop'] = False
    await c.retry_roi_cleanup()
    assert detector.fixed_attempts == 0 and detector.closed is None
    assert c.roi_cleanup_pending() and '等待底盘' in c.status()['roi_cleanup']

    b.guard['soft_stop'] = True
    c.session['roi_cleanup_retry_at'] = 0
    detector.fixed_cloud = False
    await c.retry_roi_cleanup()
    assert detector.fixed_attempts == 1 and detector.closed is None
    assert '等待固定框' in c.status()['roi_cleanup']
    assert b.detectors['3d'] and b.guard['selected']['3d']
    assert c.status()['pause_reason'] == reason

    c.session['roi_cleanup_retry_at'] = 0
    detector.fixed_cloud = True
    await c.retry_roi_cleanup()
    assert detector.closed is True and not c.roi_cleanup_pending()
    assert c.status()['pause_reason'] == reason and b.stops == [reason]
    assert b.detectors['3d'] and b.guard['selected']['3d']


@async_test
@pytest.mark.parametrize('channels',[['cargo'],['suspended143','suspended110'],['cargo','suspended143','suspended110']])
async def test_deferred_open_prepare_six_boxes_and_ordered_off(channels):
    b,c,o=setup();await c.open(o,dict(channels=channels,start_enabled=False))
    assert not any(e[0]=='detector' for e in b.events)
    for box in range(1,7):
        value=await c.prepare_loading(o,spec(box))
        assert not any(b.detectors.values()) and not b.guard['armed']
        assert (c.dynamic is not None)==('cargo' in channels)
        generation=value['task_generation']
        on=await c.switch_loading(o,dict(enabled=True,generation=generation,timeout_s=1.))
        assert on['gate_enabled'] and all(on['channels'][k]['monitored'] for k in channels)
        before=len(b.events)
        off=await c.switch_loading(o,dict(enabled=False,generation=generation,timeout_s=1.))
        events=b.events[before:]
        assert events[0][0]=='guard' and not any(events[0][2].values())
        assert not off['gate_enabled'] and not any(b.detectors.values())
        await c.end_task(o)
    await c.finish(o)
    assert not c.status()['active'] and b.stops==[]


@async_test
async def test_conflicting_open_never_takes_ownership_or_aborts():
    b,c,o=setup();b.detectors['3d']=True
    with pytest.raises(ControlError):await c.open(o,dict(channels=['cargo'],start_enabled=False))
    await c.disconnect(o)
    assert c.session is None and b.stops==[] and b.detectors['3d']


@async_test
async def test_wrong_generation_and_web_takeover_cannot_enable():
    b,c,o=setup();await c.open(o,dict(channels=['cargo'],start_enabled=False))
    value=await c.prepare_loading(o,spec(2));events=copy.deepcopy(b.events)
    with pytest.raises(ControlError):await c.switch_loading(o,dict(enabled=True,generation=value['task_generation']-1))
    assert b.events==events
    c.web_change(channels=['cargo'],shutdown=True)
    with pytest.raises(ControlError):await c.switch_loading(o,dict(enabled=True,generation=value['task_generation']))
    assert b.events==events


@async_test
async def test_stale_latched_frame_is_not_activation_confirmation():
    b,c,o=setup();await c.open(o,dict(channels=['cargo'],start_enabled=False))
    value=await c.prepare_loading(o,spec())
    original=b.set_detector
    old_stamp=b.guard['sensors']['3d']['frame_stamp']
    async def stale(name,on):
        await original(name,on)
        if on:b.guard['sensors'][name]['frame_stamp']=old_stamp
    c.set_detector=stale
    with pytest.raises(TimeoutError):
        await c.switch_loading(o,dict(enabled=True,generation=value['task_generation'],timeout_s=.05))
    assert c.session['aborted'] and not b.detectors['3d'] and len(b.stops)==1
    assert not any(e[0]=='guard' and e[1] for e in b.events)


@async_test
async def test_late_enable_after_timeout_is_drained_before_false_cleanup():
    b,c,o=setup();await c.open(o,dict(channels=['cargo'],start_enabled=False))
    value=await c.prepare_loading(o,spec());original=b.set_detector
    async def late(name,on):
        if on:
            try:await asyncio.sleep(.2)
            except asyncio.CancelledError:pass  # A backend that already submitted the Bool.
        await original(name,on)
    c.set_detector=late
    with pytest.raises(TimeoutError):
        await c.switch_loading(o,dict(enabled=True,generation=value['task_generation'],timeout_s=.03))
    assert [e[2] for e in b.events if e[0]=='detector']==[True,False]
    assert not b.detectors['3d'] and c.session['aborted'] and len(b.stops)==1
    with pytest.raises(ControlError):await c.prepare_loading(o,spec(2))


@async_test
async def test_off_failure_cannot_end_task_as_success():
    b,c,o=setup();await c.open(o,dict(channels=['cargo'],start_enabled=False))
    v=await c.prepare_loading(o,spec());g=v['task_generation']
    await c.switch_loading(o,dict(enabled=True,generation=g))
    b.fail_detector='3d'
    with pytest.raises(RuntimeError):await c.switch_loading(o,dict(enabled=False,generation=g))
    with pytest.raises(ControlError):await c.finish(o)
    assert c.session['aborted'] and len(b.stops)==1


@async_test
async def test_coordinator_restart_rejected_before_switch():
    b,c,o=setup();await c.open(o,dict(channels=['cargo'],start_enabled=False))
    v=await c.prepare_loading(o,spec());b.guard['instance_id']='another'
    with pytest.raises(ControlError):await c.switch_loading(o,dict(enabled=True,generation=v['task_generation']))
    assert not b.detectors['3d'] and c.session['aborted']


@async_test
async def test_odd_box_y_limit_cleanup_after_lost_ack():
    b, c, owner = setup()
    calls = []
    heads = ['suspended143', 'suspended110']

    async def set_limit(limited):
        calls.append(limited)
        if limited:
            raise TimeoutError('切换回执丢失')

    c.set_cargo_y_limit = set_limit
    await c.open(owner, dict(channels=['cargo', *heads],
                            start_enabled=False, batch_suspended=True, batch_cargo=True))
    prepared = await c.prepare_loading(owner, dict(spec(3), channels=heads))
    generation = prepared['task_generation']
    with pytest.raises(ControlError):
        await c.switch_cargo_y_limit(owner, generation - 1, True)
    with pytest.raises(TimeoutError):
        await c.switch_cargo_y_limit(owner, generation, True)
    await c.abort(owner, '货箱 Y 上限切换未确认')
    b.guard['soft_stop'] = False
    await c.retry_roi_cleanup()
    assert calls == [True]
    b.guard['soft_stop'] = True
    c.session['roi_cleanup_retry_at'] = 0
    await c.retry_roi_cleanup()
    assert calls == [True, False]
    assert not c.roi_cleanup_pending()



@async_test
async def test_batch_adopts_running_unselected_cargo_after_fresh_cloud():
    b, c, owner = setup()
    await b.set_detector('3d', True)
    before = len(b.events)
    original_wait = c.wait_valid

    async def wait_valid(selected):
        await original_wait(selected)
        b.guard['sensors']['3d']['frame_stamp'] = [b.frame + 1, 0]

    c.wait_valid = wait_valid
    result = await c.open(owner, dict(channels=['cargo', 'suspended143', 'suspended110'],
                                     start_enabled=False, batch_suspended=True, batch_cargo=True))
    assert result['channels']['cargo']['enabled'] and result['channels']['cargo']['monitored']
    assert not any(e[:2] == ('detector', '3d') for e in b.events[before:])
    assert b.stops == []
    await c.finish(owner)
    assert b.detectors['3d'] and not b.guard['selected']['3d']
