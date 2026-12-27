import asyncio
import copy
import unittest

from mid360_dashboard.obstacle_control import ObstacleControl, ControlError, task_spec


class Backend:
    def __init__(self):
        self.detectors = dict.fromkeys(('3d','suspended143','suspended110'), False)
        self.guard = dict(armed=False, selected=dict.fromkeys(('2d',*self.detectors),False),
                          state='off', soft_stop=False)
        self.events, self.stops = [], []
        self.fail_detector = None
    async def guard_state(self): return copy.deepcopy(self.guard)
    async def detector_states(self): return dict(self.detectors)
    async def set_detector(self, name, on):
        self.events.append(('detector', name, on))
        if name == self.fail_detector: raise RuntimeError('unconfirmed')
        self.detectors[name] = on
    async def configure_guard(self, armed, selected):
        self.events.append(('guard', armed, dict(selected)))
        self.guard.update(armed=armed, selected=dict(selected), state='clear' if armed else 'off')
    async def wait_valid(self, selected):
        self.events.append(('valid', dict(selected)))
        if any(on and not self.detectors.get(k) for k,on in selected.items()): raise RuntimeError('invalid')
    async def abort_guard(self, reason): self.stops.append(reason)
    async def stationary(self): self.events.append(('stationary',))
    def control(self, **kwargs):
        names=('guard_state','detector_states','set_detector','configure_guard','wait_valid','abort_guard','stationary')
        return ObstacleControl(**{n:getattr(self,n) for n in names}, **kwargs)


class Dynamic:
    def __init__(self): self.state={'enabled':False}; self.closed=None
    def snapshot(self): return dict(self.state)
    def prepare(self, session, spec): self.state.update(session_id=session, **spec)
    def enable(self): self.state['enabled']=True
    def disable(self): self.state['enabled']=False
    def set_phase(self, phase): self.state['phase']=phase
    def close(self, success): self.closed=success


class ControlTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.b=Backend();self.c=self.b.control(dynamic_factory=Dynamic);self.owner=object()
    async def open(self, names=None, **kwargs):
        return await self.c.open(self.owner, dict(channels=names or ['cargo'], **kwargs))
    async def test_explicit_channels_and_no_omitted_changes(self):
        self.b.detectors['suspended110']=True
        await self.open()
        self.assertEqual(self.b.detectors, {'3d':True,'suspended143':False,'suspended110':True})
        self.assertTrue(self.b.guard['selected']['3d'])
        self.assertFalse(self.b.guard['selected']['suspended110'])
        await self.c.finish(self.owner)
        self.assertEqual(self.b.detectors, {'3d':False,'suspended143':False,'suspended110':True})
        self.assertFalse(self.b.guard['armed'])
    async def test_monitor_false_and_partial_changes(self):
        await self.open(monitor=False)
        self.assertFalse(self.b.guard['armed'])
        await self.c.set_channels(self.owner, {'suspended110':True})
        self.assertTrue(self.b.detectors['3d'])
        self.assertTrue(self.b.detectors['suspended110'])
        self.assertFalse(self.b.detectors['suspended143'])
    async def test_web_shutdown_requires_explicit_resume(self):
        await self.open()
        self.c.web_change(channels=['cargo'],monitor=True,shutdown=True)
        await self.b.set_detector('3d',False)
        self.c.detectors['3d']=False
        await self.b.configure_guard(False,dict.fromkeys(self.b.guard['selected'],False))
        with self.assertRaises(ControlError) as cm: await self.c.set_channels(self.owner,{'cargo':True})
        self.assertEqual(cm.exception.code,'web_paused')
        await self.c.resume(self.owner,['cargo'])
        self.assertTrue(self.b.guard['armed'])
    async def test_finish_preserves_web_changes_and_parameters(self):
        await self.open(['cargo','suspended110'])
        self.c.web_change(channels=['suspended110'],monitor=True)
        await self.c.finish(self.owner)
        self.assertFalse(self.b.detectors['3d'])
        self.assertTrue(self.b.detectors['suspended110'])
        self.assertTrue(self.b.guard['armed'])
    async def test_conflicting_program_does_not_abort_owner(self):
        await self.open()
        with self.assertRaises(ControlError) as cm:
            await self.c.open(object(),dict(channels=['suspended143']))
        self.assertEqual(cm.exception.code,'conflict')
        await self.c.disconnect(object())
        self.assertEqual(self.b.stops,[])
        self.assertTrue(self.c.status()['active'])
    async def test_abort_once_and_disconnect_cleanup(self):
        await self.open()
        await self.c.abort(self.owner,'failed')
        await self.c.abort(self.owner,'again')
        await self.c.disconnect(self.owner)
        self.assertEqual(self.b.stops,['failed'])
        self.assertFalse(self.c.status()['active'])
    async def test_partial_failure_not_success(self):
        self.b.fail_detector='suspended110'
        with self.assertRaises(RuntimeError): await self.open(['cargo','suspended110'])
        await self.c.disconnect(self.owner)
        self.assertEqual(len(self.b.stops),1)
    async def test_task_binding_phase_end_and_restore(self):
        await self.open()
        spec=dict(box_index=2,point18=[0,0,0],point20=[1,1,0],map_id='6:test',phase='loading')
        await self.c.bind(self.owner,spec)
        dynamic=self.c.dynamic
        self.assertTrue(dynamic.state['enabled'])
        await self.c.phase(self.owner,'unloading')
        self.assertEqual(dynamic.state['phase'],'unloading')
        await self.c.end_task(self.owner)
        self.assertFalse(dynamic.state['enabled'])
        self.assertTrue(dynamic.closed)
        self.assertTrue(self.b.detectors['3d'])
        # Transition always deselects before changing mode; rearm follows valid frame.
        self.assertTrue(any(e[0]=='guard' and not e[2]['3d'] for e in self.b.events if e[0]=='guard'))
        await self.c.finish(self.owner)
    async def test_task_requires_cargo_and_valid_points(self):
        await self.open(['suspended143'])
        with self.assertRaises(ControlError):
            await self.c.bind(self.owner,dict(box_index=2,point18=[0,0,0],point20=[1,0,0],map_id='6:test'))
        with self.assertRaises(ControlError): task_spec(dict(box_index=2,point18=[0,0,0],point20=[0,0,0],map_id='6:test'))
    async def test_web_dynamic_off_can_finish_without_reenabling(self):
        await self.open()
        await self.c.bind(self.owner,dict(box_index=2,point18=[0,0,0],point20=[1,0,0],map_id='6:test'))
        self.c.web_change(dynamic=True,shutdown=True)
        self.c.dynamic.disable()
        await self.c.finish(self.owner)
        self.assertFalse(self.c.status()['active'])
    async def test_new_web_channel_keeps_monitor_on_finish(self):
        await self.open()
        self.c.web_change(channels=['suspended143'])
        await self.b.set_detector('suspended143',True)
        self.b.guard['selected']['suspended143']=True
        await self.c.finish(self.owner)
        self.assertTrue(self.b.detectors['suspended143'])
        self.assertTrue(self.b.guard['armed'])
        self.assertFalse(self.b.detectors['3d'])
    async def test_direct_backend_shutdown_is_observed_and_pauses(self):
        await self.open()
        self.b.guard['detector_enabled']={'3d':False,'suspended143':False,'suspended110':False}
        await self.c.sample(observe=True)
        self.assertTrue(self.c.status()['paused'])
        with self.assertRaises(ControlError): await self.c.set_channels(self.owner,{'cargo':True})
    async def test_rebind_same_program_session_uses_new_task_identity(self):
        await self.open()
        spec=dict(box_index=2,point18=[0,0,0],point20=[1,0,0],map_id='6:test')
        await self.c.bind(self.owner,spec)
        first=self.c.dynamic.state['session_id']
        await self.c.end_task(self.owner)
        spec['point20']=[2,0,0]
        await self.c.bind(self.owner,spec)
        self.assertNotEqual(first,self.c.dynamic.state['session_id'])
        await self.c.finish(self.owner)
    async def test_unconfirmed_abort_never_becomes_success_on_retry(self):
        await self.open()
        async def fail(reason):
            self.b.stops.append(reason)
            raise RuntimeError('network unavailable')
        self.c.abort_guard=fail
        with self.assertRaises(RuntimeError): await self.c.abort(self.owner,'failed')
        with self.assertRaises(ControlError): await self.c.abort(self.owner,'again')
        self.assertEqual(self.b.stops,['failed'])
