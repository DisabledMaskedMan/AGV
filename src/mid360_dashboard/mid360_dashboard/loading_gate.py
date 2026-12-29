"""Deferred loading detection, serialized by the existing gateway mutation lock."""
import asyncio
import math
import logging
import time


def error(message, code='not_ready'):
    from .obstacle_control import ControlError
    return ControlError(message, code)


SUSPENDED = ('suspended143', 'suspended110')


class LoadingGate:
    @staticmethod
    def initial_loading_channels(batch_suspended, batch_cargo):
        if batch_cargo:
            return (*SUSPENDED, 'cargo')
        return SUSPENDED if batch_suspended else ()

    @staticmethod
    def loading_idle_channels(s):
        expected = set(SUSPENDED) if s.get('batch_suspended') else set()
        if s.get('batch_cargo'):
            expected.add('cargo')
        return set(s.get('gate_active_channels', ())) == expected

    @staticmethod
    def loading_channels_match(s, detectors, guard):
        from .obstacle_control import CHANNELS
        active = set(s.get('gate_active_channels', ()))
        for name in s['gate_channels']:
            on = name in active
            key = CHANNELS[name]
            if detectors.get(key) is not on or bool(guard['selected'].get(key)) is not on:
                return False
        return True

    def require_loading(self, owner, generation=None):
        s = self.require(owner)
        if not s.get('gated'):
            raise error('This operation requires start_enabled=False')
        if generation is not None and (type(generation) is not int or generation != s['task_generation'] or not s['task']):
            raise error('Loading task generation mismatch', 'conflict')
        for name in s['gate_channels']:
            if self.sources[name] != 'program' or s['owned'].get(name) != self.revisions[name]:
                raise error('Loading channel was taken over: '+name, 'web_paused')
        return s

    async def open_loading(self, owner, names, *, batch_suspended=False, batch_cargo=False):
        s = self.require(owner)
        g = self.cached_guard
        from .obstacle_control import CHANNELS
        if g.get('soft_stop') is not False or g.get('emergency', False) is not False or g.get('owned') or g.get('manual_confirmation_required'):
            raise error('Loading safety requires a healthy, released controller')
        channels = self.initial_loading_channels(batch_suspended, batch_cargo)
        if any(g['selected'].get(CHANNELS[k]) or
               (self.detectors[CHANNELS[k]] and k not in channels) for k in names):
            raise error('Selected loading detectors must already be off; existing control is not taken over', 'conflict')
        await self.stationary()
        s.update(gated=True, gate_channels=list(names), gate_enabled=False,
                 guard_instance=g.get('instance_id'))
        s.update(batch_suspended=batch_suspended, batch_cargo=batch_cargo, gate_active_channels=[])
        self.touch(names, 'program')
        if batch_suspended:
            try:
                return await self._loading_switch_body(owner, None, channels, True,
                                                       time.monotonic()+5.)
            except Exception:
                await self.abort(owner, 'Initial suspended detection not confirmed')
                raise
        await self.sample()
        return self.status()

    async def prepare_loading(self, owner, value):
        from .obstacle_control import task_spec, CHANNELS, selected_channels
        s = self.require_loading(owner)
        if s.get('external_pickup') or s['task'] or self.dynamic or not self.loading_idle_channels(s):
            raise error('Finish the previous loading task first', 'conflict')
        names = selected_channels(value['channels']) if 'channels' in value else s['gate_channels']
        if not set(names) <= set(s['gate_channels']):
            raise error('Task channels are not owned by the session', 'conflict')
        spec = task_spec(value, all_boxes=True)
        if spec['phase']!='loading':raise error('Deferred tasks must prepare the loading phase')
        def waitable_stop(guard):
            return (s['mode'] == 'six_box_loading' and guard.get('owned') is True
                    and guard.get('manual_hold') is False and guard.get('instance_id') == s['guard_instance']
                    and guard.get('state') in ('stopping', 'stopped', 'releasing'))
        if s['mode'] == 'six_box_loading' and waitable_stop(await self.guard_state()):
            raise error('等待本箱雷达清障后登记', 'preparation_obstacle_pause')
        try:
            await self.stationary()
        except Exception:
            if s['mode'] == 'six_box_loading' and waitable_stop(await self.guard_state()):
                raise error('等待本箱雷达清障后登记', 'preparation_obstacle_pause')
            raise
        await self.sample(observe=True)
        self.require_loading(owner)
        g = self.cached_guard
        if waitable_stop(g):
            raise error('等待本箱雷达清障后登记', 'preparation_obstacle_pause')
        if g.get('soft_stop') is not False or g.get('manual_hold') or g.get('owned'):
            raise error('Loading preparation requires an unpaused controller')
        if g.get('instance_id') != s['guard_instance']:
            raise error('Safety coordinator restarted', 'conflict')
        actual = await self.detector_states()
        if not self.loading_channels_match(s, actual, g):
            raise error('Loading channels changed outside this task', 'conflict')
        s['task_generation'] += 1
        s['task'] = dict(spec, generation=s['task_generation'])
        s['task_channels'] = tuple(names)
        deferred = value.get('defer_dynamic') is True and 'cargo' in names
        s['defer_dynamic'] = deferred
        s['heads_confirmed'] = set(SUSPENDED) <= set(s['gate_active_channels'])
        s['roi_warm_state'] = 'idle'
        s['roi_warm_error'] = ''
        s['roi_activation'] = None
        if deferred:
            await self.sample()
            return self.status()
        try:
            if 'cargo' in names and not s.get('batch_cargo'):
                self.dynamic = await asyncio.to_thread(self.dynamic_factory)
                def prepare():
                    self.dynamic.prepare(s['id']+':'+str(s['task_generation']), spec)
                    self.dynamic.enable_prepared()
                # Configure only the dynamic geometry. Detectors and guard stay off.
                await self.transition(owner, prepare)
            await self.sample()
            return self.status()
        except BaseException:
            await self.abort(owner, 'Loading task preparation failed')
            raise

    async def warm_loading(self, owner, value):
        s = self.require_loading(owner, value.get('generation'))
        if not s.get('defer_dynamic') or type(value.get('generation')) is not int:
            raise error('当前任务未启用后台动态 ROI')
        if s.get('roi_warm_state') in ('preparing', 'ready'):
            return self.status()
        if s.get('roi_warm_state') == 'cleanup_failed':
            raise error(s['roi_warm_error'])
        generation = s['task_generation']
        spec = dict(s['task'])
        if s.get('batch_cargo') and spec['box_index'] == 2:
            spec['phase'] = 'loading_min'
        s['roi_warm_state'], s['roi_warm_error'] = 'preparing', ''

        async def prepare():
            dynamic = None
            try:
                dynamic = await asyncio.to_thread(self.dynamic_factory)
                await asyncio.to_thread(dynamic.prepare, f"{s['id']}:{generation}", spec)
                if (self.require_loading(owner, generation) is not s or self.dynamic is not None
                        or dynamic.snapshot().get('enabled') is not False):
                    raise error('后台绑定期间任务身份或动态模式改变', 'conflict')
                self.dynamic = dynamic
                dynamic = None
                self.expected_dynamic = False
                self.touch(['dynamic'], 'program')
                s['roi_warm_state'] = 'ready'
            except Exception as exc:
                s['roi_warm_error'] = str(exc) or type(exc).__name__
                logging.getLogger(__name__).warning('第%s箱后台绑定动态 ROI 失败：%s', spec['box_index'], s['roi_warm_error'])
            finally:
                if dynamic is not None:
                    try:
                        await asyncio.to_thread(dynamic.close, spec['phase'] == 'loading_min')
                    except Exception as exc:
                        s['roi_warm_error'] += f'；清理动态任务失败：{exc}'
                        s['roi_warm_state'] = 'cleanup_failed'
                if s['roi_warm_state'] == 'preparing':
                    s['roi_warm_state'] = 'failed'

        s['roi_warm_job'] = asyncio.create_task(prepare())
        return self.status()

    async def settle_loading_roi(self, s):
        for key in ('roi_warm_job', 'roi_activation'):
            job = s.get(key)
            if job is not None:
                await asyncio.gather(asyncio.shield(job), return_exceptions=True)
                s[key] = None

    async def _enable_loading_roi(self, s):
        if s.get('roi_warm_state') != 'ready' or self.dynamic is None:
            raise error(s.get('roi_warm_error') or '动态 ROI 后台绑定尚未确认')
        if self.sources['dynamic'] != 'program' or s['owned'].get('dynamic') != self.revisions['dynamic']:
            raise error('动态 ROI 已由网页接管', 'web_paused')
        previous = s.get('roi_activation')
        if previous is not None and not previous.done():
            raise error('上一条动态模式指令仍在确认')
        if previous is not None:
            await asyncio.gather(previous, return_exceptions=True)
        self.expected_dynamic = None  # An in-flight ROS response is still program-owned.
        enable = self.dynamic.enable if s.get('batch_cargo') else self.dynamic.enable_prepared
        activation = asyncio.create_task(asyncio.to_thread(enable))
        s['roi_activation'] = activation

        def log_failure(job):
            if not job.cancelled() and job.exception() is not None:
                logging.getLogger(__name__).warning('第%s箱动态模式开启失败：%s',
                                                     s['task']['box_index'], job.exception())

        activation.add_done_callback(log_failure)
        # A failed RPC cannot arm cargo after its deadline, even if ROS replies late.
        await asyncio.shield(activation)
        self.expected_dynamic = True
        self.touch(['dynamic'], 'program')

    async def configure_loading_guard(self, s, armed, selected):
        if s['mode'] == 'six_box_loading':
            return await self.configure_guard(armed, selected, route_resume=True)
        return await self.configure_guard(armed, selected)

    async def _rollback_loading_cargo(self, s):
        from .obstacle_control import CHANNELS
        g = await self.guard_state()
        selected = dict(g['selected'])
        selected[CHANNELS['cargo']] = False
        if selected != g['selected']:
            await self.configure_loading_guard(s, g['armed'] and any(selected.values()), selected)
        if self.detectors.get(CHANNELS['cargo']) is not False or g.get('detector_enabled', {}).get(CHANNELS['cargo']) is not False:
            await self.set_detector(CHANNELS['cargo'], False)
        self.detectors[CHANNELS['cargo']] = False
        s['gate_active_channels'] = [name for name in s['gate_active_channels'] if name != 'cargo']
        s['gate_enabled'] = bool(s['gate_active_channels'])
        await self.sample()

    async def _loading_switch_body(self, owner, generation, names, enabled, deadline, *, retry_stopped=False):
        from .obstacle_control import CHANNELS
        s = self.require_loading(owner, generation)
        def current():
            self.require_loading(owner, generation)
            if time.monotonic() >= deadline:
                raise TimeoutError('Loading switch deadline expired')
        g = await self.guard_state()
        current()
        if (g.get('instance_id') != s['guard_instance'] or g.get('manual_hold')
                or (retry_stopped and (g.get('owned') or g.get('emergency') is not False
                                     or g.get('manual_confirmation_required')))
                or g.get('soft_stop') is not retry_stopped):
            raise error('Loading switch requires a confirmed controller state')
        if retry_stopped:
            await self.stationary()
            current()
        if generation is not None and enabled and s.get('defer_dynamic') and 'cargo' in names:
            if {'suspended143', 'suspended110'} <= set(s['task_channels']) and not s['heads_confirmed']:
                raise error('须先确认头顶双雷达开启')
            await self._enable_loading_roi(s)
            current()
        before = {CHANNELS[k]: g.get('sensors', {}).get(CHANNELS[k], {}).get('frame_stamp') for k in names}
        selected = dict(g['selected'])
        for k in names:
            self.touch([k], 'program')
            selected[CHANNELS[k]] = False
        if not enabled:
            await self.configure_loading_guard(s, g['armed'] and any(selected.values()), selected)
            current()
        for k in names:
            current()
            detector = CHANNELS[k]
            if generation is None and enabled and self.detectors[detector]:
                continue  # Preserve detection already running at batch start.
            await self.set_detector(detector, enabled)
            self.detectors[detector] = enabled
            current()
        if enabled:
            await self.wait_valid({CHANNELS[k]: True for k in names})
            current()
            # Enabled Bool alone is insufficient: accept a newly evaluated cloud.
            while True:
                actual = await self.guard_state()
                current()
                if all(actual.get('detector_enabled', {}).get(CHANNELS[k]) is True and
                       actual.get('sensors', {}).get(CHANNELS[k], {}).get('valid') is True and
                       actual['sensors'][CHANNELS[k]].get('fresh') is True and
                       actual['sensors'][CHANNELS[k]].get('frame_stamp') is not None and
                       actual['sensors'][CHANNELS[k]]['frame_stamp'] != before[CHANNELS[k]]
                       for k in names):
                    break
                await asyncio.sleep(.02)
            for k in names:
                selected[CHANNELS[k]] = True
            await self.configure_loading_guard(s, True, selected)
            current()
            while True:
                actual = await self.guard_state()
                current()
                if actual.get('armed') is True and all(
                        actual.get('selected', {}).get(CHANNELS[k]) is True and
                        actual.get('detector_enabled', {}).get(CHANNELS[k]) is True and
                        actual.get('sensors', {}).get(CHANNELS[k], {}).get('fresh') is True and
                        actual.get('sensors', {}).get(CHANNELS[k], {}).get('valid') is True for k in names):
                    break
                await asyncio.sleep(.02)
            self.touch(['monitor'], 'program')
        else:
            while True:
                actual = await self.guard_state()
                current()
                if all(actual.get('detector_enabled', {}).get(CHANNELS[k]) is False and
                       actual.get('selected', {}).get(CHANNELS[k]) is False for k in names):
                    break
                await asyncio.sleep(.02)
        current()
        active = set(s['gate_active_channels'])
        active = active.union(names) if enabled else active.difference(names)
        s['gate_active_channels'] = sorted(active)
        s['gate_enabled'] = bool(active)
        if {'suspended143', 'suspended110'} <= active:
            s['heads_confirmed'] = True
        await self.sample()
        current()
        return self.status()

    async def turn_detection(self, owner, value):
        """Only a parked six-box session between tasks may enter or leave a turn."""
        s = self.require_loading(owner)
        turning = value.get('turning')
        box, phase = value.get('box'), value.get('phase')
        if (s['mode'] != 'six_box_loading' or not s.get('batch_suspended')
                or s['task'] or self.dynamic or s.get('external_pickup') or s.get('cargo_y_restore')
                or type(turning) is not bool or type(box) is not int or not 1 <= box <= 6
                or box != s['task_generation'] + 1
                or phase not in ('turnaround_before_pickup', 'turnaround_loaded')
                or (box == 1 and phase == 'turnaround_before_pickup')):
            raise error('调头仅允许在六箱交接停车期间切换检测', 'conflict')
        from .obstacle_control import CHANNELS
        marker = dict(box=box, phase=phase)
        if turning:
            if s.get('turn') or not self.loading_idle_channels(s):
                raise error('调头前检测状态异常', 'conflict')
        elif s.get('turn') != marker or s['gate_active_channels']:
            raise error('调头恢复与当前箱次或阶段不符', 'conflict')
        names = self.initial_loading_channels(True, s.get('batch_cargo'))
        await self.stationary()
        await self.sample(observe=True)
        self.require_loading(owner)
        g = self.cached_guard
        if (self.error or g.get('owned') or g.get('manual_confirmation_required')
                or g.get('emergency') is not False or g.get('soft_stop') is not False
                or not self.loading_channels_match(s, await self.detector_states(), g)):
            raise error('调头检测切换前的停车或通道状态未确认')
        if turning:
            readings = [g.get('sensors', {}).get(CHANNELS[k], {}) for k in names]
            if (g.get('armed') is not True or g.get('state') != 'clear'
                    or any(r.get('valid') is not True or r.get('fresh') is not True
                           or r.get('obstacle') is not False for r in readings)):
                raise error('调头前检测未确认清障，保持原监控')
        try:
            # No task generation here. A previous box's dynamic ROI must stay closed.
            await asyncio.wait_for(self._loading_switch_body(
                owner, None, names, not turning, time.monotonic()+5.), 5.)
            s['turn'] = marker if turning else None
            if self.error or not self.loading_channels_match(s, self.detectors, self.cached_guard):
                raise error('调头检测切换未确认')
            return self.status()
        except BaseException:
            await self.abort(owner, '调头检测切换失败，保持停车')
            raise

    async def switch_cargo_y_limit(self, owner, generation, limited):
        if type(generation) is not int or type(limited) is not bool:
            raise error('货箱 Y 上限切换需要任务代号和布尔值')
        s = self.require_loading(owner, generation)
        if not s.get('batch_cargo') or s['task']['box_index'] not in (1, 3, 5):
            raise error('当前任务不使用奇数箱货箱 Y 上限', 'conflict')
        if self.set_cargo_y_limit is None:
            raise error('货箱 Y 上限切换服务不可用')
        # Remember the restore obligation before sending a request whose reply may be lost.
        if limited:
            s['cargo_y_restore'] = True
        await self.set_cargo_y_limit(limited)
        s['cargo_y_restore'] = limited
        return dict(self.status(), limited=limited)

    async def switch_batch_cargo_roi(self, s, enabled):
        if not s.get('defer_dynamic') or s['task']['box_index'] != 2:
            raise error('This box does not use dynamic cargo ROI', 'conflict')
        if 'cargo' not in s['gate_active_channels']:
            raise error('Batch cargo monitoring is unavailable')
        if enabled:
            try:
                await self._enable_loading_roi(s)
            except Exception:
                # Activation can have changed the ROS mode before its readback failed.
                await self.restore_batch_cargo_roi(s)
                raise
        else:
            await self.restore_batch_cargo_roi(s)
        await self.sample()
        return self.status()

    async def hold_loading_minimum(self, owner, generation):
        if type(generation) is not int:
            raise error('最小框锁定需要当前任务编号')
        s = self.require_loading(owner, generation)
        if (not s.get('batch_cargo') or not s.get('defer_dynamic') or s['task']['box_index'] != 2
                or 'cargo' not in s['gate_active_channels'] or self.dynamic is None
                or not self.expected_dynamic or self.sources['dynamic'] != 'program'
                or s['owned'].get('dynamic') != self.revisions['dynamic']):
            raise error('当前任务没有可锁定的第二箱动态框', 'conflict')
        await asyncio.to_thread(self.dynamic.hold_minimum)
        return self.status()

    async def restore_batch_cargo_roi(self, s):
        if self.dynamic is None:
            return
        if self.sources['dynamic'] != 'program' or s['owned'].get('dynamic') != self.revisions['dynamic']:
            raise error('Dynamic ROI was taken over', 'web_paused')
        s['roi_activation'] = None
        self.expected_dynamic = None
        await asyncio.to_thread(self.dynamic.restore_fixed)
        self.expected_dynamic = False
        self.touch(['dynamic'], 'program')

    async def switch_loading(self, owner, value):
        if type(value.get('generation')) is not int:
            raise error('Loading switch requires its task generation', 'conflict')
        s = self.require_loading(owner, value.get('generation'))
        enabled, timeout = value.get('enabled'), value.get('timeout_s', 1.)
        if type(enabled) is not bool or type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise error('Loading switch requires a Bool and a finite positive timeout')
        from .obstacle_control import selected_channels
        names = selected_channels(value['channels']) if 'channels' in value else s['task_channels']
        if not set(names) <= set(s['task_channels']):
            raise error('Switch channels are not assigned to this task', 'conflict')
        first_box_crossing = s['task']['box_index'] == 1 and set(names) == {*SUSPENDED, 'cargo'}
        if s.get('batch_cargo') and 'cargo' in names and not first_box_crossing:
            if tuple(names) != ('cargo',):
                raise error('Switch cargo ROI separately from suspended detectors', 'conflict')
            return await self.switch_batch_cargo_roi(s, enabled)
        if any((name in s['gate_active_channels']) == enabled for name in names):
            raise error('Duplicate loading switch rejected', 'conflict')
        deferred_cargo = s.get('defer_dynamic') is True and enabled and tuple(names) == ('cargo',)
        retry_stopped = value.get('retry_stopped', False)
        if type(retry_stopped) is not bool or (retry_stopped and not deferred_cargo):
            raise error('仅本箱货箱动态 ROI 支持停车重试')
        try:
            return await asyncio.wait_for(self._loading_switch_body(owner, value['generation'], names, enabled,
                                          time.monotonic()+timeout, retry_stopped=retry_stopped), timeout)
        except BaseException as exc:
            if deferred_cargo:
                detail = str(exc) or type(exc).__name__
                try:
                    await self._rollback_loading_cargo(s)
                except Exception as cleanup_error:
                    detail += f'；货箱通道清理未确认：{cleanup_error}'
                raise error('动态 ROI / 货箱检测未确认：'+detail) from exc
            # Cancellation finishes before cleanup; a late enable cannot arm a new task.
            try:
                await self.abort(owner, 'Loading detection switch failed or timed out')
            finally:
                from .obstacle_control import CHANNELS
                for k in s['gate_channels']:
                    if self.sources[k] == 'program' and s['owned'].get(k) == self.revisions[k]:
                        try:
                            await self.set_detector(CHANNELS[k], False)
                            self.detectors[CHANNELS[k]] = False
                        except Exception as cleanup_error:
                            s['gate_cleanup_error'] = str(cleanup_error)
            if isinstance(exc,TimeoutError):
                raise TimeoutError('Loading detection switch was not confirmed within %gs'%timeout) from exc
            raise
