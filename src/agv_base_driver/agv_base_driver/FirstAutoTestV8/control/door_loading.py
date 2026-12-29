"""Independent doorway and cargo switches on the existing loading session."""
import math
from contextlib import contextmanager

from .loading_safety import LoadingSafety
from ..core.loading_safety import EntryTrigger
from ..core import terminal
from ..core.route_fault_recovery import ChassisRoutePause
from ..transport.table_client import TableClient


SUSPENDED = ('suspended143', 'suspended110')
CARGO_Y_LIMIT_DISTANCE_M = 3.0
CARGO_Y_LIMIT_MAX_M = 0.05


class DoorLoadingSafety(LoadingSafety):
    def __init__(self, *args, door_zone, **kwargs):
        self.zone = door_zone
        self.active_channels = set(SUSPENDED)
        self.pending = None
        self.returning = False
        self.roi_deferred = False
        self.roi_paused = False
        self.roi_active = False
        super().__init__(*args, require_channel_gate=True, batch_suspended=True, **kwargs)
        if self.batch_cargo:
            self.active_channels.add('cargo')
        self.idle()

    def _wait_turn_ready(self):
        # Re-arming takes several clean frames. Do not start the next operation
        # until the coordinator has confirmed clear, including after a real stop.
        deadline = self.clock() + 5.
        while True:
            deadline += self.wait_if_paused(self.ws)
            state = self._status()
            self._check_channels(state)
            if (state.get('guard_state') == 'clear' and state.get('guard_owned') is False
                    and state.get('soft_stop') is False and state.get('emergency') is False
                    and all(state['sensors']['3d' if name == 'cargo' else name].get('obstacle') is False
                            for name in self.active_channels)):
                return
            if self.clock() >= deadline:
                self._fail('调头前后未确认监控恢复正常，保持停车')
            self.sleep(.05)

    @contextmanager
    def turn_window(self, laser, box, phase):
        """Pause only our batch channels for one stationary-to-stationary turn."""
        if laser is not None and laser.selection != 0:
            self._fail('调头需要底盘激光防撞区域 0')
        self._wait_turn_ready()
        self.parked(self.ws)
        self._controller()
        self.idle()
        if laser is not None:
            laser.verify(0)
        marker = dict(box=box, phase=phase)
        before = set(self.active_channels)
        if before != set(self.cfg.channels) or self.pending:
            self._fail('调头前有未完成的检测切换')
        def switch(turning):
            reply = self.session.turn_detection(turning, box, phase)
            expected = set() if turning else before
            if (reply.get('turn') != (marker if turning else None)
                    or set(reply['gate_active_channels']) != expected
                    or reply.get('guard_instance') != self.instance):
                self._fail('调头检测切换回执不符')
            self.active_channels = expected
            self._check_channels(self._status())
            action = '已暂停' if turning else '已恢复'
            print(f'[第{box}箱][调头] {action}检测与监控：{", ".join(sorted(before))}', flush=True)
            self._emit('turn_detection', turn_box=box, turn_phase=phase,
                       enabled=not turning, channels=sorted(before))
        def check():
            # Only inspect the SDK push cache in the steering loop.
            state = self._status()
            if (state.get('turn') != marker or state.get('gate_active_channels')
                    or state.get('guard_owned') or state.get('soft_stop') is not False
                    or state.get('emergency') is not False):
                self._fail('调头期间停车状态或检测归属变化')
            self._check_channels(state)
        switch(True)
        try:
            if laser is not None:
                laser.verify(0)
            check()
            yield check
        finally:
            # The rotation driver sends zero speed on error. Never resume a route
            # on an unverified stop, stale scan, or a rejected restoration.
            self.parked(self.ws)
            switch(False)
            if laser is not None:
                laser.verify(0)
            self._wait_turn_ready()
            self.idle()

    def _door_event(self, event, **data):
        direction = '退库' if self.returning else '进库'
        if not terminal.active():
            print(f'[门口检测] 第{self.task.box_index}箱 {direction} {event} {data}', flush=True)
        self._emit('door_' + event, direction=direction, **data)

    def attach(self, ws, map_name, *, door_zone):
        if door_zone is None:
            self._fail('局部悬空检测需要本批门口坐标')
        super().attach(ws, map_name)
        self.zone = door_zone

    def idle(self):
        state = self._status()
        if self.task is not None or self.phase != 'off':
            self._fail('Loading safety is not between tasks')
        self._check_channels(state)

    def begin(self, task, start, *, returning=False, defer_dynamic=False):
        if self.zone is None:
            self._fail('Missing doorway coordinates')
        depth, _ = self.zone.project(start)
        if returning:
            if self.task is not task or self.door_phase != 'done' or depth >= 0:
                self._fail('Return must start inside with the same task and the heads off')
            self.wait_if_paused(self.ws)
            self._controller()
            self._check_channels(self._status())
            self.returning = True
            return
        if depth <= 0:
            self._fail('Loading must start outside the doorway')
        self.idle()
        self.returning = False
        self.door_phase = 'on'
        self.cargo_triggered = False
        self.cargo_y_limited = False
        dynamic_box = task.box_index == 2
        self.task_channels = (self.cfg.channels if dynamic_box or (task.box_index == 1 and self.batch_cargo)
                              else SUSPENDED)
        self.roi_deferred = defer_dynamic and dynamic_box and 'cargo' in self.task_channels
        self.roi_active = False
        self.heads_confirmed = True
        self.roi_paused = False
        self.warm_request = None
        self.warm_error = ''
        self._prepare_task(task, channels=self.task_channels, defer_dynamic=self.roi_deferred)
        self.phase = 'active'
        self._switch_cargo_y_at_boundary(depth)
        if self.roi_deferred:
            self.trigger = EntryTrigger(start, getattr(task, f'point_{self.trigger_node}'),
                                        self.cfg.enable_distance_m)
            self.cargo_triggered = self.trigger.sample(start)
            if self.cargo_triggered and not self.roi_deferred:
                self._submit(('cargo',), True, start)

    def warm_roi_after_start(self):
        if self.roi_deferred and self.warm_request is None:
            print(f'[第{self.task.box_index}箱][动态ROI] 已发进库路线，后台绑定本箱区域', flush=True)
            self.warm_request = self.pool.submit(self.session.warm_loading, self.generation)

    def _warm_state(self, state):
        detail = state.get('roi_warm_error', '')
        if self.warm_request is not None and self.warm_request.done():
            error = self.warm_request.exception()
            if error is not None:
                detail = str(error)
        if detail and detail != self.warm_error:
            self.warm_error = detail
            print(f'[第{self.task.box_index}箱][动态ROI] 后台绑定失败：{detail}', flush=True)
            self._emit('roi_warm_failed', message=detail)
        return state.get('roi_warm_state')

    def _pause_roi(self, detail):
        self.roi_paused = True
        print(f'[第{self.task.box_index}箱][动态ROI] {detail}，保留当前路线等待重试', flush=True)
        self._emit('roi_pause', message=str(detail))
        reply = TableClient(self.ws, timeout=1.2).request(
            {'cmd': 'softScram', 'data': True},
            predicate=lambda value: value.get('cmd') == 'softScram_result')
        if reply.get('code') != 0:
            self._fail(f'动态 ROI 异常后的软急停请求未确认：{reply}')
        deadline = self.clock() + 2.
        while self.clock() < deadline:
            status = self.status_reader(self.ws)
            speed = status.get('agvSpeed') or {}
            if (status.get('issoftpause') is True and status.get('movement') == 0
                    and speed.get('x') == 0 and speed.get('t') == 0):
                raise ChassisRoutePause(f'动态 ROI 暂停：{detail}。回车重试本箱，等待提示后再现场解除')
            self.sleep(.05)
        self._fail('动态 ROI 异常后未读到车辆停稳和软急停确认')

    def retry_roi(self, pose):
        if not self.roi_paused:
            return
        if not self.heads_confirmed:
            raise RuntimeError('头顶双雷达未确认开启，不能恢复货箱动态 ROI')
        if self.pending is not None and not self.future.done():
            raise RuntimeError('上一条货箱检测请求仍在确认，请稍后回车')
        if self.warm_request is not None and not self.warm_request.done():
            raise RuntimeError('动态 ROI 绑定请求仍在确认，请稍后回车')
        if self.pending is not None and self.future.done():
            try:
                self.future.result()
            except Exception as exc:
                print(f'[第{self.task.box_index}箱][动态ROI] 上次开启失败：{exc}', flush=True)
            self.pending = self.future = None
        state = self._status()
        self._check_channels(state, ignore=('cargo',))
        if self._warm_state(state) != 'ready':
            state = self.session.warm_loading(self.generation)
            if self._warm_state(state) != 'ready':
                raise RuntimeError(state.get('roi_warm_error') or '正在重新绑定本箱动态 ROI，完成后再回车')
        if not self.roi_active:
            state = self.session.switch_loading(True, self.generation, channels=('cargo',),
                                                timeout_s=8., retry_stopped=True)
        self._confirm_roi(state, pose)
        self.pending = self.future = None
        self.roi_paused = False

    def _confirm_roi(self, state, pose):
        expected = self.active_channels | {'cargo'}
        sample = state.get('sensors', {}).get('3d', {})
        dynamic = state.get('dynamic') or {}
        if (state.get('task_generation') != self.generation
                or set(state.get('gate_active_channels', ())) != expected
                or not sample.get('fresh') or not sample.get('valid')
                or dynamic.get('enabled') is not True or not dynamic.get('evaluation_valid')
                or dynamic.get('fault')
                or dynamic.get('session_id') != f"{state.get('session_id')}:{self.generation}"
                or dynamic.get('map_id') != self.map_id or dynamic.get('box_index') != self.task.box_index):
            raise RuntimeError('动态 ROI 模式、货箱点云或任务回执未确认')
        self.active_channels = expected
        self.roi_active = True
        print(f'[第{self.task.box_index}箱][动态ROI] 已确认开启｜{pose}', flush=True)
        self._emit('switch_confirmed', channels=('cargo',), enabled=True, pose=pose,
                   direction='进库', trigger_node=self.trigger_node)

    def confirm_roi_before_dropoff(self):
        if not self.roi_deferred or self.returning:
            return
        pose = self.pose_reader(self.ws)
        while self.pending is not None and self.pending[:2] == (('cargo',), True):
            self._collect(pose)
            if self.pending is not None:
                self.sleep(.01)
        if not self.roi_active:
            if not self.cargo_triggered or not self.heads_confirmed:
                self._fail('到达放货点前未确认头顶双雷达或未经过货箱触发点')
            self._pause_roi(self.warm_error or '到达放货点前货箱检测未确认')

    def _submit(self, names, enabled, pose):
        now = self.clock()
        self.pending = (tuple(names), enabled, now)
        if any(name in SUSPENDED for name in names):
            self._door_event('开启请求' if enabled else '关闭请求', pose=pose)
        self._emit('switch_intent', channels=names, enabled=enabled, pose=pose,
                   direction='退库' if self.returning else '进库',
                   trigger_node=self.trigger_node if enabled and names == ('cargo',) else None)
        generation = self.generation

        def switch():
            reply = self.session.switch_loading(enabled, generation, channels=names,
                                               timeout_s=self.cfg.switch_timeout_s)
            return reply, self.clock()

        self.future = self.pool.submit(switch)

    def _collect(self, pose):
        if self.pending is None:
            return
        names, enabled, started = self.pending
        deferred_cargo = self.roi_deferred and enabled and names == ('cargo',)
        if deferred_cargo:
            if not self.future.done():
                if self.clock() - started > self.cfg.switch_timeout_s:
                    self._pause_roi('开启确认超时，工作台详细错误将在回车重试时读取')
                return
            try:
                reply, completed = self.future.result()
                if completed - started > self.cfg.switch_timeout_s:
                    raise RuntimeError('动态 ROI 开启回执超过确认期限')
                self._confirm_roi(reply, pose)
            except Exception as exc:
                self._pause_roi(exc)
            self.pending = self.future = None
            return
        if not self.future.done():
            if self.clock() - started > self.cfg.switch_timeout_s:
                self._fail('检测启停确认超时')
            return
        reply, completed = self.future.result()
        if names == ('cargo',) and self.batch_cargo:
            expected = self.active_channels
            dynamic = reply.get('dynamic') or {}
            if dynamic.get('enabled') is not False or not dynamic.get('evaluation_valid'):
                self._fail('Fixed cargo ROI was not confirmed')
            self.roi_active = False
        else:
            expected = self.active_channels.union(names) if enabled else self.active_channels.difference(names)
        if (completed - started > self.cfg.switch_timeout_s
                or reply.get('task_generation') != self.generation
                or set(reply.get('gate_active_channels', ())) != expected):
            self._fail('检测启停回执超时或与当前任务不符')
        self.active_channels = expected
        self.pending = self.future = None
        self._emit('switch_confirmed', channels=names, enabled=enabled, pose=pose,
                   elapsed_s=completed-started, direction='退库' if self.returning else '进库',
                   trigger_node=self.trigger_node if enabled and names == ('cargo',) else None)
        if any(name in SUSPENDED for name in names):
            if enabled:
                self.heads_confirmed = True
            self.door_phase = 'on' if enabled else 'done'
            self._door_event('已开启' if enabled else '已关闭', pose=pose,
                             elapsed_s=round(completed-started, 3))

    def _check_channels(self, state, *, ignore=()):
        changing = (self.pending[0] if self.pending else ()) + tuple(ignore)
        if self.batch_cargo and not (self.pending and len(self.pending[0]) > 1):
            changing = tuple(name for name in changing if name != 'cargo')
        for name in self.cfg.channels:
            if name in changing:
                continue
            active = name in self.active_channels
            channel = state.get('channels', {}).get(name, {})
            if channel.get('enabled') is not active or channel.get('monitored') is not active:
                self._fail('检测通道实际状态异常: ' + name)
            if active:
                key = '3d' if name == 'cargo' else name
                sample = state.get('sensors', {}).get(key, {})
                if state.get('armed') is not True or not sample.get('valid') or not sample.get('fresh'):
                    self._fail('检测监控或点云失效: ' + name)

    def __call__(self, ws):
        try:
            if self.task is None:
                self.wait_if_paused(ws)
                self.idle()
            else:
                self._poll(ws)
        except ChassisRoutePause:
            raise
        except Exception as exc:
            if self.failed:
                raise
            self._fail(exc)

    def _switch_cargo_y_at_boundary(self, depth):
        if not self.batch_cargo or self.task.box_index not in (1, 3, 5):
            return
        limited = not self.returning
        reached = (depth >= CARGO_Y_LIMIT_DISTANCE_M if self.returning
                   else depth <= CARGO_Y_LIMIT_DISTANCE_M)
        if reached and self.cargo_y_limited != limited:
            reply = self.session.switch_cargo_y_limit(self.generation, limited)
            if reply.get('limited') is not limited:
                self._fail('货箱 Y 上限切换未确认')
            self.cargo_y_limited = limited
            self._emit('cargo_y_limit',
                       max_y=CARGO_Y_LIMIT_MAX_M if limited else 0.18, depth=depth)

    def _poll(self, ws):
        self.pause_credit = self.wait_if_paused(ws)
        self._controller()
        pose = self.pose_reader(ws)
        depth, offset = self.zone.project(pose)
        self._collect(pose)
        state = self._status()
        self._check_channels(state)
        warm = self._warm_state(state) if self.roi_deferred and not self.returning else None
        if not self.returning and self.roi_deferred and not self.cargo_triggered:
            self.cargo_triggered = self.trigger.sample(pose)
        if self.pending is not None:
            return
        self._switch_cargo_y_at_boundary(depth)
        crossing = (self.door_phase == 'done' and depth >= 0 if self.returning
                    else self.door_phase == 'on' and depth <= 0)
        if crossing:
            if not self.zone.within_width(offset):
                self._fail('Doorway crossing is outside its scanned width')
            channels = (*SUSPENDED, 'cargo') if self.task.box_index == 1 and self.batch_cargo else SUSPENDED
            self._submit(channels, self.returning, pose)
            return
        if self.returning and depth >= 0 and self.door_phase == 'on' and self.roi_active:
            self._submit(('cargo',), False, pose)
            return
        if not self.returning and self.cargo_triggered and not self.roi_active:
            if self.roi_deferred and warm != 'ready':
                self._pause_roi(self.warm_error or 'Dynamic ROI not ready at the cargo trigger')
            self._submit(('cargo',), True, pose)

    def _wait_for_switch(self, pose):
        while self.pending is not None:
            self._collect(pose)
            if self.pending is not None:
                self.sleep(.01)

    def end_traversal(self):
        try:
            self.wait_if_paused(self.ws)
            self._controller()
            self.parked(self.ws)
            pose = self.pose_reader(self.ws)
            # A closing operation may finish just after the controller reports
            # arrival. Poll only while waiting for that actual acknowledgement.
            self._wait_for_switch(pose)
            self._switch_cargo_y_at_boundary(self.zone.project(pose)[0])
            if self.returning and self.cargo_y_limited:
                self._fail('退库终点未到达门框外 3.0 米，货箱 Y 上限尚未恢复')
            expected_phase = 'on' if self.returning else 'done'
            if self.door_phase != expected_phase:
                self._fail('Doorway detector transition was not confirmed')
            if not self.returning:
                if not terminal.active() and math.dist(pose[:2], self.task.point_20[:2]) > .10:
                    self._fail('POINT_20 arrival is outside 0.10m tolerance')
                if self.roi_deferred and not self.roi_active:
                    self._fail('Dynamic cargo ROI was not confirmed at dropoff')
                if self.batch_cargo and self.roi_active:
                    reply = self.session.hold_loading_minimum(self.generation)
                    dynamic = reply.get('dynamic') or {}
                    if (reply.get('task_generation') != self.generation
                            or dynamic.get('mode') != 'held' or not dynamic.get('evaluation_valid')):
                        self._fail('Second box minimum ROI was not confirmed')
                    self._emit('roi_minimum_held', max_x=dynamic['effective_max_x'], pose=pose)
            elif self.roi_active:
                if self.zone.project(pose)[0] < 0:
                    self._fail('Cannot restore fixed cargo ROI inside the doorway')
                # The route may finish just after the heads' enable acknowledgement.
                self._submit(('cargo',), False, pose)
                self._wait_for_switch(pose)
            self._check_channels(self._status())
            if not self.returning:
                return
            self.session.end_task()
            self.task = None
            self.phase = 'off'
        except Exception as exc:
            if self.failed:
                raise
            self._fail(exc)

    def with_fork_monitor(self, monitor):
        def poll(ws):
            self(ws)
            monitor(ws)
        poll.wait_if_paused = self.wait_if_paused
        return poll
