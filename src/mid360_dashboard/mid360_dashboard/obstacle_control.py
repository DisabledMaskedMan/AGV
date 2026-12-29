"""Program sessions and webpage controls share the gateway's mutation lock."""
import asyncio
import copy
import math
import time
import uuid
from .loading_gate import LoadingGate

CHANNELS = {'cargo': '3d', 'suspended143': 'suspended143', 'suspended110': 'suspended110'}
PHASES = {'idle', 'pickup', 'loading', 'unloading', 'return', 'complete'}


class ControlError(ValueError):
    def __init__(self, message, code='not_ready'):
        super().__init__(message)
        self.code = code


def selected_channels(value):
    if not isinstance(value, list) or not value or any(not isinstance(x, str) or x not in CHANNELS for x in value) or len(set(value)) != len(value):
        raise ControlError('必须明确选择 cargo / suspended143 / suspended110')
    return value


def task_spec(value, *, all_boxes=False):
    box = value.get('box_index')
    if type(box) is not int or box not in (range(1, 7) if all_boxes else (2, 4, 6)):
        raise ControlError('动态任务箱号仅支持2、4、6')
    points = []
    for key in ('point18', 'point20'):
        p = value.get(key)
        if not isinstance(p, list) or len(p) != 3 or any(type(x) not in (int, float) or not math.isfinite(x) for x in p):
            raise ControlError(key+'须为实际最终路线的[x,y,yaw]')
        points.append(p)
    if math.hypot(points[1][0]-points[0][0], points[1][1]-points[0][1]) < 1e-6:
        raise ControlError('点18与点20不能重合')
    if not isinstance(value.get('map_id'), str) or not value['map_id'] or len(value['map_id']) > 256:
        raise ControlError('需要控制器完整地图身份，如6:mapname')
    if value.get('phase', 'loading') not in PHASES:
        raise ControlError('未知任务阶段')
    return dict(box_index=box, point18=list(map(float,points[0])), point20=list(map(float,points[1])),
                map_id=value['map_id'], phase=value.get('phase','loading'))


class ObstacleControl(LoadingGate):
    def __init__(self, *, guard_state, detector_states, set_detector, configure_guard,
                 wait_valid, abort_guard, stationary, dynamic_factory=None, set_cargo_y_limit=None):
        self.guard_state, self.detector_states = guard_state, detector_states
        self.set_detector, self.configure_guard, self.wait_valid = set_detector, configure_guard, wait_valid
        self.abort_guard, self.stationary = abort_guard, stationary
        if dynamic_factory is None:
            from .obstacle_ros import DynamicTask
            dynamic_factory = DynamicTask
        self.dynamic_factory = dynamic_factory
        self.set_cargo_y_limit = set_cargo_y_limit
        self.session = self.dynamic = None
        self.revisions = dict.fromkeys((*CHANNELS, 'monitor', 'dynamic'), 0)
        self.sources = dict.fromkeys(self.revisions, 'web')
        self.cached_guard, self.detectors = {}, {}
        self.sample_at, self.error = None, None
        self.expected_dynamic = None

    def touch(self, keys, source):
        for key in keys:
            self.revisions[key] += 1
            self.sources[key] = source
            if self.session and source == 'program':
                self.session['owned'][key] = self.revisions[key]

    def web_change(self, *, channels=(), monitor=False, shutdown=False, dynamic=False):
        self.touch(list(channels) + (['monitor'] if monitor else []) + (['dynamic'] if dynamic else []), 'web')
        if self.session and not self.session['ended'] and not self.session['aborted'] and shutdown:
            self.session['paused'] = True
            self.session['pause_reason'] = '网页已关闭检测或监控；须显式resume'

    async def sample(self, observe=False):
        try:
            state = await self.guard_state()
            if observe and self.session and not self.session['ended']:
                # Also respect manual changes made through the individual backend ports.
                actual = state.get('detector_enabled', {})
                for key,name in CHANNELS.items():
                    enabled = actual.get(name)
                    if type(enabled) is bool and enabled != self.detectors.get(name):
                        self.web_change(channels=[key], shutdown=not enabled)
                        self.detectors[name] = enabled
                previous = self.cached_guard
                if previous and (state['armed'] != previous.get('armed') or state['selected'] != previous.get('selected')):
                    changed = [k for k,v in CHANNELS.items() if state['selected'].get(v) != previous.get('selected',{}).get(v)]
                    self.web_change(channels=changed, monitor=state['armed'] != previous.get('armed'),
                        shutdown=(previous.get('armed') and not state['armed']) or
                            any(previous.get('selected',{}).get(CHANNELS[k]) and not state['selected'].get(CHANNELS[k]) for k in changed))
                if self.dynamic and self.expected_dynamic is not None:
                    enabled = self.dynamic.snapshot().get('enabled')
                    if type(enabled) is bool and enabled != self.expected_dynamic:
                        self.web_change(dynamic=True, shutdown=not enabled)
                        self.expected_dynamic = enabled
            self.cached_guard = state
            self.sample_at, self.error = time.monotonic(), None
        except Exception as exc:
            self.error = str(exc)

    def status(self):
        s, g = self.session, self.cached_guard
        value = dict(session_id=s['id'] if s else None, mode=s['mode'] if s else 'web',
            source='program' if s and not s['ended'] else 'web', paused=bool(s and s['paused']),
            pause_reason=s.get('pause_reason', '') if s else '', active=bool(s and not s['ended']),
            aborted=bool(s and s['aborted']), task=copy.deepcopy(s.get('task')) if s else None,
            revisions=dict(self.revisions), sources=dict(self.sources),
            channels={k:dict(enabled=self.detectors.get(v), monitored=g.get('selected', {}).get(v, False)) for k,v in CHANNELS.items()},
            armed=g.get('armed'), guard_state=g.get('state'), soft_stop=g.get('soft_stop'),
            sample_age_s=None if self.sample_at is None else time.monotonic()-self.sample_at, error=self.error)
        value.update(loading_gate_version=1, loading_channel_gate_version=1,
            turn=s.get('turn') if s else None,
            gate_active_channels=s.get('gate_active_channels', []) if s else [], task_generation=s.get('task_generation') if s else None,
            gated=bool(s and s.get('gated')), gate_enabled=bool(s and s.get('gate_enabled')),
            guard_owned=g.get('owned'), manual_hold=g.get('manual_hold'),
            manual_confirmation_required=g.get('manual_confirmation_required'),
            guard_instance=g.get('instance_id'), emergency=g.get('emergency'),
            external_pause_seq=g.get('external_pause_seq'), external_pause_reason=g.get('external_pause_reason'),
            guard_reason=g.get('reason'), hold_reason=g.get('hold_reason'), status_retrying=g.get('status_retrying'),
            automatic_release_available=g.get('automatic_release_available'), sensors=copy.deepcopy(g.get('sensors', {})))
        if s and s.get('defer_dynamic'):
            value['roi_warm_state'] = s['roi_warm_state']
            value['roi_warm_error'] = s['roi_warm_error']
        if s and s.get('gate_cleanup_error'):value['gate_cleanup_error']=s['gate_cleanup_error']
        if s and s.get('roi_cleanup'): value['roi_cleanup'] = s['roi_cleanup']
        if self.dynamic: value['dynamic'] = self.dynamic.snapshot()
        return value

    def require(self, owner, *, allow_paused=False):
        s = self.session
        if not s or s['owner'] is not owner or s['ended']:
            raise ControlError('没有本连接持有的活动会话', 'conflict')
        if s['aborted'] and not allow_paused:
            raise ControlError('会话已异常停止，不能恢复', 'not_ready')
        if s['paused'] and not allow_paused:
            raise ControlError(s['pause_reason'], 'web_paused')
        return s

    async def open(self, owner, value):
        names = selected_channels(value.get('channels'))
        if type(value.get('monitor', True)) is not bool: raise ControlError('monitor必须是布尔值')
        if self.session and not self.session['ended']: raise ControlError('已有程序会话；网页仍可操作', 'conflict')
        g, detectors = await self.guard_state(), await self.detector_states()
        if g.get('test_active') or g.get('manual_hold') or g.get('selected', {}).get('2d'):
            raise ControlError('旧测试、人工锁定或旧二维选择未结束')
        if any(type(detectors.get(CHANNELS[x])) is not bool for x in names): raise ControlError('所选检测服务状态未就绪')
        start_enabled=value.get('start_enabled', True)
        if type(start_enabled) is not bool: raise ControlError('start_enabled must be Bool')
        batch_suspended = value.get('batch_suspended', False)
        if type(batch_suspended) is not bool or (batch_suspended and (
                start_enabled or not {'suspended143', 'suspended110'} <= set(names))):
            raise ControlError('Invalid batch suspended detection configuration')
        batch_cargo = value.get('batch_cargo', False)
        if type(batch_cargo) is not bool or (batch_cargo and (not batch_suspended or 'cargo' not in names)):
            raise ControlError('Invalid batch cargo detection configuration')
        if not start_enabled:
            if value.get('monitor',True) is not True:
                raise ControlError('Deferred loading requires monitor=True')
            initial_channels = self.initial_loading_channels(batch_suspended, batch_cargo)
            # Refuse before acquiring ownership: opening a conflicting session must not stop its owner.
            if (g.get('soft_stop') is not False or g.get('emergency', False) is not False or g.get('owned')
                    or g.get('manual_confirmation_required') or
                    any(g['selected'].get(CHANNELS[k]) or (detectors[CHANNELS[k]] and k not in initial_channels) for k in names)):
                raise ControlError('检测通道已有监控归属、未计划在批次开始时开启，或底盘状态异常', 'conflict')
            await self.stationary()
        self.cached_guard, self.detectors = g, dict(detectors)
        self.session = dict(id=uuid.uuid4().hex, owner=owner, mode=str(value.get('mode', 'program'))[:80],
            monitor=value.get('monitor', True), paused=False, aborted=False, ended=False, task=None, owned={},
            before=dict(guard=copy.deepcopy(g), detectors=dict(detectors)), start_revisions=dict(self.revisions), task_generation=0)
        # Retain ownership on partial failure so disconnect cannot silently leave an unmanaged session.
        if not start_enabled:
            return await self.open_loading(owner, names, batch_suspended=batch_suspended, batch_cargo=batch_cargo)
        return await self.set_channels(owner, {k:True for k in names})

    async def set_channels(self, owner, changes):
        s = self.require(owner)
        if s.get('gated'): raise ControlError('Use prepare_task/switch_loading for a deferred session')
        if not isinstance(changes, dict) or not changes or any(k not in CHANNELS or type(v) is not bool for k,v in changes.items()):
            raise ControlError('通道修改须为非空名称/布尔值字典')
        if s['task'] and changes.get('cargo') is False: raise ControlError('请先end_task再关闭货箱检测')
        if any(type(s['before']['detectors'].get(CHANNELS[k])) is not bool for k in changes):
            actual = await self.detector_states()
            for key in changes:
                name = CHANNELS[key]
                if type(s['before']['detectors'].get(name)) is not bool:
                    if type(actual.get(name)) is not bool: raise ControlError('所选检测服务状态未就绪：'+key)
                    s['before']['detectors'][name] = actual[name]
        g = await self.guard_state()
        selected = dict(g['selected'])
        for key,on in changes.items():
            self.touch([key], 'program')
            if not on or not s['monitor']: selected[CHANNELS[key]] = False
        if selected != g['selected']:
            await self.configure_guard(g['armed'] and any(selected.values()), selected)
        for key,on in changes.items():
            name = CHANNELS[key]
            await self.set_detector(name, on)
            self.detectors[name] = on
            if on and s['monitor']: selected[name] = True
        if s['monitor'] and any(changes.values()):
            await self.wait_valid({CHANNELS[k]:on for k,on in changes.items()})
        armed = (g['armed'] or (s['monitor'] and any(changes.values()))) and any(selected.values())
        if armed != g['armed']: self.touch(['monitor'], 'program')
        await self.configure_guard(armed, selected)
        await self.sample()
        return self.status()

    async def resume(self, owner, names):
        selected_channels(names)
        s = self.require(owner, allow_paused=True)
        if s.get('gated'): raise ControlError('Deferred loading cannot resume a manually changed session')
        if s['aborted']: raise ControlError('异常停止不能resume')
        s['paused'] = False
        try:
            if self.dynamic and s['task'] and 'cargo' in names and self.sources['dynamic'] == 'web':
                # Re-enable while stationary before arming a channel that may be awaiting a new cloud.
                await self.transition(owner, self.dynamic.enable)
            await self.set_channels(owner, {k:True for k in names})
            s['pause_reason'] = ''
            return self.status()
        except BaseException:
            s['paused'] = True
            raise

    async def transition(self, owner, operation, *, allow_paused=False):
        s = self.require(owner, allow_paused=allow_paused)
        await self.stationary()
        g = await self.guard_state()
        if g.get('soft_stop') is not False: raise ControlError('动态模式切换须停稳且无软急停；不自动解除停车')
        selection = dict(g['selected'])
        monitored = selection.get('3d') is True
        if monitored:
            selection['3d'] = False
            await self.configure_guard(g['armed'] and any(selection.values()), selection)
        try:
            await asyncio.to_thread(operation)
            if self.detectors.get('3d'): await self.wait_valid({'3d':True})
        except BaseException:
            await self.abort(owner, '动态任务切换未确认')
            raise
        if monitored:
            selection['3d'] = True
            await self.configure_guard(g['armed'], selection)
        self.touch(['dynamic'], 'program')
        if self.dynamic: self.expected_dynamic = self.dynamic.snapshot().get('enabled')
        await self.sample()

    async def bind(self, owner, value):
        spec, s = task_spec(value), self.require(owner)
        if self.detectors.get('3d') is not True: raise ControlError('绑定任务前须开启cargo')
        if self.dynamic: raise ControlError('已有动态任务；先end_task', 'conflict')
        await self.stationary()
        self.dynamic = await asyncio.to_thread(self.dynamic_factory)
        try:
            s['task'] = spec
            s['task_generation'] += 1
            task_session = s['id']+':'+str(s['task_generation'])
            def bind_and_enable():
                self.dynamic.prepare(task_session, spec)
                self.dynamic.enable()
            await self.transition(owner, bind_and_enable)
        except BaseException:
            if not s['aborted']: await self.abort(owner, '动态任务绑定失败')
            raise
        return self.status()

    async def phase(self, owner, phase):
        if phase not in PHASES: raise ControlError('未知任务阶段')
        s = self.require(owner)
        if s.get('gated'): raise ControlError('Deferred loading phase belongs to prepare_task/end_task')
        if not self.dynamic or not s['task']: raise ControlError('尚未绑定任务')
        await self.transition(owner, lambda: self.dynamic.set_phase(phase))
        s['task']['phase'] = phase
        return self.status()

    async def end_task(self, owner):
        s = self.require(owner, allow_paused=True)
        if s.get('gated') and not self.loading_idle_channels(s):
            raise ControlError('Switch loading detection off before ending its task')
        if s.get('cargo_y_restore'):
            raise ControlError('货箱 Y 上限尚未恢复')
        await self.settle_loading_roi(s)
        if self.dynamic:
            state = self.dynamic.snapshot()
            if self.sources['dynamic'] == 'web' and state.get('enabled'):
                raise ControlError('动态开关已由网页接管；请先在网页关闭动态模式')
            if state.get('enabled'):
                if s.get('batch_cargo'):
                    raise ControlError('Restore the fixed cargo ROI before ending the task')
                disable=self.dynamic.disable_prepared if s.get('gated') else self.dynamic.disable
                await self.transition(owner, disable, allow_paused=True)
            await asyncio.to_thread(self.dynamic.close, True)
            self.dynamic = None
        s['task'] = None
        return self.status()

    async def finish(self, owner):
        s = self.require(owner, allow_paused=True)
        if s['aborted']: raise ControlError('失败会话不能按正常结束恢复')
        if s.get('cargo_y_restore'):
            raise ControlError('货箱 Y 上限尚未恢复')
        if s.get('gated'):
            self.require_loading(owner)
            if not self.loading_idle_channels(s): raise ControlError('Loading detection is still enabled')
            if s.get('batch_suspended'): await self.stationary()
        if self.dynamic: await self.end_task(owner)
        g = await self.guard_state()
        before, selected = s['before'], dict(g['selected'])
        restore = [k for k in CHANNELS if s['owned'].get(k) == self.revisions[k] and self.sources[k] == 'program']
        for key in restore: selected[CHANNELS[key]] = False
        if selected != g['selected']: await self.configure_guard(g['armed'] and any(selected.values()), selected)
        for key in restore:
            name, on = CHANNELS[key], before['detectors'][CHANNELS[key]]
            await self.set_detector(name, on)
            self.detectors[name] = on
            selected[name] = before['guard']['selected'][name]
        armed = g['armed']
        if s['owned'].get('monitor') == self.revisions['monitor'] and self.sources['monitor'] == 'program':
            armed = before['guard']['armed']
            if any(selected[CHANNELS[k]] and self.sources[k] == 'web' and
                   self.revisions[k] > s['start_revisions'][k] for k in CHANNELS):
                armed = g['armed']
        armed = armed and any(selected.values())
        if armed: await self.wait_valid(selected)
        await self.configure_guard(armed, selected)
        for key in restore: self.touch([key], 'restored')
        s['ended'] = True
        await self.sample()
        return self.status()

    async def abort(self, owner, reason):
        s = self.require(owner, allow_paused=True)
        if not isinstance(reason, str) or not reason or len(reason) > 500: raise ControlError('需要1至500字的异常原因')
        if not s['aborted']:
            s['aborted'], s['paused'], s['pause_reason'] = True, True, reason
            try:
                await self.abort_guard(reason)
                s['abort_confirmed'] = True
            except Exception as exc:
                s['abort_error'] = str(exc)
                raise
            finally:
                if s.get('cargo_y_restore'):
                    s['roi_cleanup'] = '等待底盘确认停车'
                await self.settle_loading_roi(s)
                if self.dynamic:
                    if (s.get('batch_cargo') and s.get('defer_dynamic')
                            and s['task']['box_index'] == 2):
                        s['roi_cleanup'] = '等待底盘确认停车'
                    else:
                        await asyncio.to_thread(self.dynamic.close, False)
                        self.dynamic = None
        if not s.get('abort_confirmed'):
            raise ControlError('异常停车未确认：'+s.get('abort_error','未知错误'), 'communication')
        await self.sample()
        return self.status()

    def roi_cleanup_pending(self):
        s = self.session
        return bool(s and s.get('roi_cleanup') and not s['ended'])

    async def retry_roi_cleanup(self):
        if not self.roi_cleanup_pending():
            return
        s = self.session
        if time.monotonic() < s.get('roi_cleanup_retry_at', 0):
            return
        try:
            s['roi_cleanup'] = '等待底盘确认停车'
            if (await self.guard_state()).get('soft_stop') is not True:
                return
            await self.stationary()
            if s.get('cargo_y_restore'):
                s['roi_cleanup'] = '等待恢复货箱 Y 上限'
                await self.set_cargo_y_limit(False)
                s['cargo_y_restore'] = False
            if self.dynamic:
                s['roi_cleanup'] = '等待固定框的有效点云'
                await self.restore_batch_cargo_roi(s)
                await asyncio.to_thread(self.dynamic.close, True)
                self.dynamic = None
            s.update(roi_cleanup='', ended=True, task=None)
        except Exception as exc:
            s['roi_cleanup'] += ' · ' + str(exc)
        finally:
            s['roi_cleanup_retry_at'] = time.monotonic() + .5

    def passive_pickup_idle(self, s):
        return (s.get('gated') is True and s.get('external_pickup') is True
                and not s.get('aborted') and not s.get('task') and not self.dynamic
                and not s.get('gate_enabled') and not s.get('gate_active_channels'))

    async def external_pickup(self, owner, active):
        s = self.require_loading(owner)
        if type(active) is not bool:
            raise ControlError('外部取货等待状态必须是布尔值')
        if not s.get('gated') or s.get('task') or self.dynamic or not self.loading_idle_channels(s):
            raise ControlError('只允许在检测空闲时设置外部取货等待', 'conflict')
        if active:
            await self.sample(observe=True)
            self.require_loading(owner)
            if self.error or not self.loading_channels_match(s, self.detectors, self.cached_guard):
                raise ControlError('检测通道关闭状态无法确认', 'conflict')
        s['external_pickup'] = active
        return self.status()

    def end_passive_pickup(self, s):
        for name in s['gate_channels']:
            if self.sources[name] == 'program' and s['owned'].get(name) == self.revisions[name]:
                self.touch([name], 'restored')
        s['ended'] = True

    async def release_external_pickup(self, owner):
        s = self.require(owner, allow_paused=True)
        if s.get('batch_suspended') and s.get('external_pickup') and not s['task'] and not self.dynamic:
            return await self.finish(owner)
        if not self.passive_pickup_idle(s):
            raise ControlError('外部取货会话不在空闲等待', 'conflict')
        self.end_passive_pickup(s)
        return self.status()

    async def disconnect(self, owner):
        if self.session and self.session['owner'] is owner and not self.session['ended']:
            if self.passive_pickup_idle(self.session):
                self.end_passive_pickup(self.session)
                return
            try: await self.abort(owner, '程序控制连接中断；保持停车，不自动恢复')
            finally:
                if not self.roi_cleanup_pending():
                    self.session['ended'] = True

    async def command(self, owner, value):
        command = value.get('command')
        if command == 'capabilities':
            return dict(loading_gate_version=1, loading_channel_gate_version=1,
                        external_pickup_wait_version=1, deferred_dynamic_version=1, batch_suspended_version=1, batch_cargo_version=1, cargo_y_limit_version=1, turn_detection_version=1)
        if command == 'open': return await self.open(owner, value)
        if command == 'turn_detection': return await self.turn_detection(owner, value)
        if command == 'prepare_task': return await self.prepare_loading(owner, value)
        if command == 'warm_loading': return await self.warm_loading(owner, value)
        if command == 'hold_loading_minimum': return await self.hold_loading_minimum(owner, value.get('generation'))
        if command == 'switch_cargo_y_limit':
            return await self.switch_cargo_y_limit(owner, value.get('generation'), value.get('limited'))
        if command == 'switch_loading': return await self.switch_loading(owner, value)
        if command == 'set_channels': return await self.set_channels(owner, value.get('channels'))
        if command == 'resume': return await self.resume(owner, value.get('channels'))
        if command == 'bind_task': return await self.bind(owner, value)
        if command == 'set_phase': return await self.phase(owner, value.get('phase'))
        if command == 'end_task': return await self.end_task(owner)
        if command == 'external_pickup': return await self.external_pickup(owner, value.get('active'))
        if command == 'release_external_pickup': return await self.release_external_pickup(owner)
        if command == 'finish': return await self.finish(owner)
        if command == 'abort': return await self.abort(owner, value.get('reason'))
        raise ControlError('未知接口命令')
