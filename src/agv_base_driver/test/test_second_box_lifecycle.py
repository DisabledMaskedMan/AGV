"""Failure ownership, stopped cleanup and reverse-target behavior without hardware."""
import math
import signal
import threading
import time
from types import SimpleNamespace

import pytest

from agv_base_driver.global_obstacle_guard import Coordinator, SENSOR_NAMES
from agv_base_driver.FirstAutoTestV8.dynamic_roi_telemetry import Reporter
from agv_base_driver.FirstAutoTestV8.second_box_session import (
    SessionStore, cleanup_saved_test, finish_failed_guard, reference_point18,
)
from agv_base_driver.FirstAutoTestV8.second_box_test import external_commands, interrupted, require_external_stopped
from agv_base_driver.FirstAutoTestV8.second_box_policy import without_route_clear_notice
from test_global_obstacle_guard import Clock, Controller


def prepared(arm=True, begin=True, route_clear_notice=False):
    clock, controller = Clock(), Controller()
    if route_clear_notice:
        original_status = controller.status
        def status_with_notice(**kw):
            status = original_status(**kw)
            status['errorcode'].append(60001)
            return status
        controller.status = status_with_notice
    guard = Coordinator(controller, clock)
    for name in SENSOR_NAMES:
        guard.update_sensor(name, True, False)
    guard.configure(False, {'2d': False, '3d': True, 'suspended143': False, 'suspended110': False})
    guard.tick()
    token = 'a'*32
    original = guard.snapshot()
    guard.prepare_manual_test('run-a', token, original['revision'], original['instance_id'])
    if arm:
        guard.arm_prepared_test(token, 'run-a')
        guard.tick()
        clock.now += 1.1
        for name in SENSOR_NAMES:
            guard.update_sensor(name, True, False)
        guard.tick()
    if begin:
        assert guard.begin_manual_test('run-a') == token
    record = dict(session_id='run-a', token=token, guard_instance=guard.instance_id,
                  guard_revision=original['revision'], target_version=1)
    return clock, controller, guard, record


@pytest.mark.parametrize('errors', [
    {'errorcode': [60001], 'errcode': 0},
    {'errorcode': '[60001]', 'errcode': '0'},
    {'errorcode': [], 'errcode': '60001'},
    {'errorcode': [60001, 10020], 'errcode': 10003},
    {'errorcode': [60001], 'errcode': 'unknown fault'},
])
def test_notice_classification_preserves_other_errors_and_raw_status(errors):
    from agv_base_driver.FirstAutoTestV8.speed_test import error_info
    raw = Controller().status() | errors
    before = repr(raw)
    original_codes, original_unknown = error_info(raw)
    filtered = without_route_clear_notice(raw)
    codes, unknown = error_info(filtered)
    assert repr(raw) == before
    assert unknown == original_unknown
    assert codes == (original_codes if unknown else original_codes - {60001})


@pytest.mark.parametrize('errors,blocked', [
    ({'errorcode': [60001], 'errcode': 0}, False),
    ({'errorcode': [], 'errcode': '60001'}, False),
    ({'errorcode': [10032], 'errcode': 0}, False),
    ({'errorcode': [60001, 10032], 'errcode': 0}, False),
    ({'errorcode': [10032, 10020], 'errcode': 0}, True),
    ({'errorcode': [60001, 10020]}, True),
    ({'errorcode': [60001], 'errcode': 10020}, True),
    ({'errorcode': [60001], 'errcode': 'unknown fault'}, True),
])
def test_external_stopped_check_handles_notice_without_hiding_faults(monkeypatch, errors, blocked):
    from agv_base_driver.FirstAutoTestV8 import table_api
    raw = Controller().status() | errors
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _: raw)
    monkeypatch.setattr(table_api, 'get_control_state', lambda _: object())
    monkeypatch.setattr(table_api, 'control_state_is_idle', lambda _: True)
    if blocked:
        with pytest.raises(RuntimeError):
            require_external_stopped(None)
    else:
        assert require_external_stopped(None) is raw


@pytest.mark.parametrize('field,value', [
    ('emgstop', True), ('issoftpause', True), ('collisionwarning', True),
    ('movement', 1), ('agvSpeed', {'x': .006, 't': 0}),
    ('agvSpeed', {'x': float('nan'), 't': 0}),
])
def test_notice_never_bypasses_external_stop_checks(monkeypatch, field, value):
    from agv_base_driver.FirstAutoTestV8 import table_api
    raw = Controller().status() | {'errorcode': [60001], field: value}
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _: raw)
    monkeypatch.setattr(table_api, 'get_control_state', lambda _: object())
    monkeypatch.setattr(table_api, 'control_state_is_idle', lambda _: True)
    with pytest.raises(RuntimeError):
        require_external_stopped(None)


def test_notice_remains_nonblocking_after_normal_end_without_releasing_chassis():
    _, controller, guard, record = prepared(route_clear_notice=True)
    assert guard.state == 'clear'
    assert guard.chassis['errorcode'] == [60001]
    assert guard.chassis_safe(guard.chassis)
    assert controller.safe(guard.chassis)
    for fault in ({'errorcode': [60001, 10020]}, {'errcode': 10020},
                  {'errcode': 'unknown fault'}, {'emgstop': True},
                  {'collisionwarning': True}, {'issoftpause': True}):
        assert not guard.chassis_safe(guard.chassis | fault)
    guard.end_manual_test(record['token'], expected_revision=guard.epoch)
    assert guard.chassis_safe(guard.chassis)
    assert controller.commands == []


def test_notice_failure_cleanup_keeps_soft_stop_without_manual_hold():
    _, controller, guard, record = prepared(route_clear_notice=True)
    abort_and_stop(guard)
    finish(guard, record)
    assert controller.soft and not guard.manual_hold and guard.manual_confirmation_required and not guard.armed
    assert guard.last_stop['acknowledged']
    assert controller.commands == [True]


def finish(guard, record, **overrides):
    values = dict(token=record['token'], session_id=record['session_id'],
                  instance_id=record['guard_instance'], expected_revision=guard.epoch)
    values.update(overrides)
    guard.finish_failed_test(**values)


def abort_and_stop(guard):
    guard.abort_test('injected failure')
    guard.tick()
    guard.tick()
    assert guard.state == 'stopped' and not guard.manual_hold


@pytest.mark.parametrize('speed', [.101, -.101, .1330172, -.1330172, .5, -.5])
def test_valid_speed_above_test_setting_does_not_stop_or_hold(speed):
    _, controller, guard, _ = prepared()
    original_status = controller.status
    def moving_status(**kw):
        return original_status(**kw) | {'movement': 1, 'agvSpeed': {'x': speed, 't': 0.}}
    controller.status = moving_status
    for _ in range(3):
        guard.tick()
    assert guard.state == 'clear' and not guard.manual_hold
    assert not guard.abort_pending and controller.commands == []
    assert guard.test_token


@pytest.mark.parametrize('speed', [None, {}, {'x': float('nan')},
    {'x': float('inf')}, {'x': 'bad'}, {'t': 0.}])
def test_invalid_speed_still_stops_without_manual_hold(speed):
    _, controller, guard, _ = prepared()
    original_status = controller.status
    controller.status = lambda **kw: original_status(**kw) | {'agvSpeed': speed}
    guard.tick()
    assert controller.commands == [True] and not guard.manual_hold
    assert guard.manual_confirmation_required
    assert '实际线速度无效' in guard.reason


def test_obstacle_still_stops_above_test_speed_setting():
    _, controller, guard, _ = prepared()
    original_status = controller.status
    controller.status = lambda **kw: original_status(**kw) | {'agvSpeed': {'x': -.14, 't': 0.}}
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    assert controller.commands == [True]
    assert guard.last_stop['acknowledged'] and '3d' in guard.last_stop['sources']


@pytest.mark.parametrize('arm,begin', [(False, False), (True, False), (True, True)])
def test_failure_cleanup_at_each_startup_stage_keeps_stop(arm, begin):
    _, controller, guard, record = prepared(arm, begin)
    with pytest.raises(ValueError):
        finish(guard, record)
    abort_and_stop(guard)
    event = guard.last_stop.copy()
    finish(guard, record)
    assert not guard.armed and not any(guard.selected.values())
    assert not guard.manual_hold and guard.manual_confirmation_required
    assert controller.soft and guard.last_stop == event
    assert guard.test_token is None and guard.test_session_id is None
    for _ in range(3):
        guard.tick()
    assert False not in controller.commands


@pytest.mark.parametrize('overrides', [
    {'token': 'wrong'}, {'session_id': 'other'}, {'expected_revision': -1}, {'instance_id': 'old'},
])
def test_wrong_cleanup_identity_never_changes_state(overrides):
    _, controller, guard, record = prepared()
    abort_and_stop(guard)
    before = guard.snapshot()
    with pytest.raises(ValueError):
        finish(guard, record, **overrides)
    assert guard.snapshot() == before
    assert False not in controller.commands


@pytest.mark.parametrize('field,value', [('movement', 1), ('issoftpause', False),
    ('emgstop', True), ('agvSpeed', {'x': .006, 't': 0}),
    ('agvSpeed', {'x': float('nan'), 't': 0}), ('agvSpeed', {})])
def test_cleanup_requires_confirmed_stopped_chassis(field, value):
    _, _, guard, record = prepared()
    abort_and_stop(guard)
    guard.chassis[field] = value
    with pytest.raises(ValueError):
        finish(guard, record)
    assert guard.armed


def test_stale_status_or_missing_stop_ack_prevents_cleanup():
    clock, _, guard, record = prepared()
    abort_and_stop(guard)
    guard.last_stop['acknowledged'] = False
    with pytest.raises(ValueError):
        finish(guard, record)
    guard.last_stop['acknowledged'] = True
    clock.now += 1.1
    with pytest.raises(ValueError):
        finish(guard, record)


def test_retire_failed_test_keeps_selection_without_manual_hold():
    _, _, guard, record = prepared()
    abort_and_stop(guard)
    guard.retire_failed_test(record['token'])
    assert guard.armed and guard.selected['3d'] and not guard.manual_hold
    assert guard.manual_confirmation_required
    guard.configure(False, dict.fromkeys(SENSOR_NAMES, False))
    assert not guard.armed and not guard.manual_hold


def test_normal_finish_requires_zero_speed_and_restores_configuration_policy():
    _, controller, guard, record = prepared()
    guard.chassis['agvSpeed']['x'] = .02
    with pytest.raises(ValueError):
        guard.end_manual_test(record['token'])
    guard.chassis['agvSpeed']['x'] = 0
    guard.end_manual_test(record['token'])
    assert not guard.armed and guard.auto_resume is True
    assert controller.commands == [] and guard.test_session_id is None


def test_test_obstacle_stop_auto_releases_after_one_second_clear():
    clock, controller, guard, record = prepared()
    guard.update_sensor('3d', True, True, 'detected')
    guard.tick()
    guard.tick()
    assert controller.commands == [True] and guard.owned and not guard.manual_hold
    guard.update_sensor('3d', True, False, 'clear')
    guard.tick()
    clock.now += .8
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    clock.now += .3
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    assert controller.commands == [True, False]
    assert not controller.soft and not guard.manual_hold


def test_test_sensor_outage_stop_is_not_auto_released():
    clock, controller, guard, record = prepared()
    guard.update_sensor('3d', False, False, 'cloud timeout')
    guard.tick()
    guard.tick()
    assert controller.commands == [True] and guard.manual_confirmation_required
    guard.update_sensor('3d', True, False, 'clear')
    clock.now += .8
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    clock.now += .3
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    assert controller.commands == [True] and controller.soft


def test_test_uses_web_selection_and_restores_it_after_success():
    clock, controller = Clock(), Controller()
    guard = Coordinator(controller, clock)
    for name in SENSOR_NAMES:
        guard.update_sensor(name, True, False)
    selected = {'2d': False, '3d': True, 'suspended143': False, 'suspended110': False}
    guard.configure(True, selected)
    guard.tick()
    clock.now += 1.1
    for name in SENSOR_NAMES:
        guard.update_sensor(name, True, False)
    guard.tick()
    token = 'b'*32
    snapshot = guard.snapshot()
    guard.prepare_manual_test('web-selection', token, snapshot['revision'], snapshot['instance_id'])
    guard.arm_prepared_test(token, 'web-selection')
    guard.tick()
    clock.now += 1.1
    for name in SENSOR_NAMES:
        guard.update_sensor(name, True, False)
    guard.tick()
    guard.begin_manual_test('web-selection')
    guard.configure(True, {'2d': False, '3d': True, 'suspended143': True, 'suspended110': False})
    assert guard.test_token == token and guard.selected['suspended143']
    guard.chassis_at = clock.now
    guard.end_manual_test(token)
    assert guard.armed and guard.selected == selected and guard.test_token is None


@pytest.mark.parametrize('before_begin', [False, True])
def test_process_loss_watchdog_stops_without_releasing(before_begin):
    clock, controller, guard, _ = prepared(True, not before_begin)
    clock.now += 31 if before_begin else 1.1
    for name in SENSOR_NAMES:
        guard.update_sensor(name, True, False)
    guard.tick()
    guard.tick()
    if before_begin:
        assert not controller.commands and not guard.manual_hold
        return
    assert controller.soft and not guard.manual_hold and guard.manual_confirmation_required
    assert controller.commands == [True]


def test_reservation_rejects_another_test_and_manual_reconfiguration():
    _, _, guard, record = prepared(False, False)
    with pytest.raises(ValueError):
        guard.prepare_manual_test('other', 'b'*32, guard.epoch, guard.instance_id)
    guard.configure(False, {'2d': False, '3d': True, 'suspended143': True, 'suspended110': False})
    assert guard.selected['suspended143'] and guard.test_session_id == record['session_id']
    with pytest.raises(ValueError):
        guard.arm_prepared_test('wrong', record['session_id'])


@pytest.mark.parametrize('yaw', [0, math.pi/2, math.pi, -.73])
def test_target_reference_preserves_reverse_projection_and_overshoot(yaw):
    target = (12., -4., yaw)
    p18 = reference_point18(target)
    u = (-math.cos(yaw), -math.sin(yaw))
    assert math.hypot(target[0]-p18[0], target[1]-p18[1]) == pytest.approx(1)
    for distance in (.8, .2, 0, -.05):
        pose = (target[0]-distance*u[0], target[1]-distance*u[1])
        actual = ((target[0]-pose[0])*(target[0]-p18[0]) +
                  (target[1]-pose[1])*(target[1]-p18[1]))
        assert actual == pytest.approx(distance)
        assert min(2.205, 1.52+actual) == pytest.approx(min(2.205, 1.52+distance))


def test_publisher_error_is_reported_to_owner(caplog):
    from agv_base_driver.FirstAutoTestV8.dynamic_roi_telemetry import LOGGER
    LOGGER.addHandler(caplog.handler)
    reporter = Reporter('unused', map_reader=lambda _: 'map', start_ros=False)
    reporter.message_type = lambda **_: (_ for _ in ()).throw(RuntimeError('injected publish error'))
    reporter.run()
    assert reporter.snapshot()['phase'] == 'fault'
    with pytest.raises(RuntimeError, match='injected publish error'):
        reporter.check_health()
    assert '任务心跳发布线程退出' in caplog.text
    LOGGER.removeHandler(caplog.handler)


@pytest.mark.parametrize('sig', [signal.SIGTERM, signal.SIGHUP])
def test_shutdown_signals_enter_exception_cleanup(sig):
    with pytest.raises(KeyboardInterrupt):
        interrupted(sig, None)


def test_eof_and_watcher_failure_are_not_treated_as_finish():
    supervisor = SimpleNamespace(failure=None)
    def closed(_):
        raise EOFError()
    with pytest.raises(RuntimeError, match='终端断开'):
        next(external_commands(supervisor, threading.Event(), closed))
    supervisor.failure = 'task heartbeat missing'
    with pytest.raises(RuntimeError, match='task heartbeat missing'):
        next(external_commands(supervisor, threading.Event(), closed))


class GuardAdapter:
    def __init__(self, guard):
        self.guard = guard
        self.actions = []
    def state(self):
        return self.guard.snapshot()
    def control(self, action, **kw):
        self.actions.append(action)
        getattr(self.guard, action)(**kw)
        self.guard.tick()
        self.guard.tick()
        return self.state()


class Ros:
    def __init__(self, publishers=0, session='run-a'):
        self.publishers = publishers
        self.state = dict(enabled=True, session_id=session, target_version=1, received=time.monotonic())
        self.commands = []
    def publisher_counts(self):
        return {'loading_context': self.publishers, 'vehicle_pose': 1}
    def inputs(self):
        return None, self.state.copy()
    def set_dynamic(self, enabled, **kw):
        assert kw['expected_session'] == self.state['session_id']
        self.commands.append(enabled)
        self.state['enabled'] = enabled


def test_crash_cleanup_orders_stop_before_dynamic_disable(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    store = SessionStore()
    store.acquire()
    try:
        _, controller, guard, record = prepared()
        store.write(record)
        adapter, ros = GuardAdapter(guard), Ros()
        cleanup_saved_test(adapter, ros, store, record)
        assert adapter.actions == ['abort_failed_test', 'finish_failed_test']
        assert ros.commands == [False] and store.read() is None
        assert controller.soft and not guard.manual_hold and guard.manual_confirmation_required and not guard.armed
    finally:
        store.close()


@pytest.mark.parametrize('publishers,session', [(1, 'run-a'), (0, 'other')])
def test_cleanup_refuses_live_or_different_task(tmp_path, monkeypatch, publishers, session):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    store = SessionStore()
    _, controller, guard, record = prepared()
    adapter, ros = GuardAdapter(guard), Ros(publishers, session)
    with pytest.raises(RuntimeError):
        cleanup_saved_test(adapter, ros, store, record)
    assert adapter.actions == [] and ros.commands == [] and controller.commands == []


def test_cleanup_refuses_guard_restart_or_intervening_configuration():
    _, _, guard, record = prepared()
    adapter = GuardAdapter(guard)
    with pytest.raises(RuntimeError, match='重启'):
        finish_failed_guard(adapter, dict(record, guard_instance='old'))
    guard.test_session_id = None
    guard.test_token = None
    guard.armed = False
    with pytest.raises(RuntimeError):
        finish_failed_guard(adapter, record)
    assert adapter.actions == []


def test_single_instance_and_private_recovery_record(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    first, second = SessionStore(), SessionStore()
    first.acquire()
    try:
        with pytest.raises(RuntimeError, match='重复启动'):
            second.acquire()
        first.write({'token': 'secret'})
        assert first.path.stat().st_mode & 0o077 == 0
        assert first.read() == {'token': 'secret'}
    finally:
        first.close()
    second.acquire()
    second.close()


@pytest.mark.parametrize('scenario', ['normal', 'eof', 'enable_ack_lost', 'end_ack_lost', 'heartbeat_error', 'sigterm'])
@pytest.mark.parametrize('route_clear_notice', [False, True])
@pytest.mark.parametrize('motion_mode', ['off'])
def test_complete_external_entrypoint_cleanup_order(tmp_path, monkeypatch, scenario, route_clear_notice, motion_mode):
    import builtins
    import websocket
    from agv_base_driver.FirstAutoTestV8 import second_box_test as entry
    from agv_base_driver.FirstAutoTestV8 import second_box_ros, dynamic_roi_telemetry, table_api
    from agv_base_driver.FirstAutoTestV8 import second_box_motion
    clock, controller = Clock(), Controller()
    if route_clear_notice:
        original_status = controller.status
        def status_with_notice(**kw):
            status = original_status(**kw)
            status['errorcode'].append(60001)
            return status
        controller.status = status_with_notice
    coordinator = Coordinator(controller, clock)
    for name in SENSOR_NAMES:
        coordinator.update_sensor(name, True, False)
    coordinator.configure(False, {'2d': False, '3d': True, 'suspended143': False, 'suspended110': False})
    events, reporters = [], []

    class Client(GuardAdapter):
        def state(self):
            clock.now += .03
            for name in SENSOR_NAMES:
                coordinator.update_sensor(name, True, False)
            coordinator.tick()
            return coordinator.snapshot()
        def control(self, action, **kw):
            self.actions.append(action)
            events.append(action)
            result = getattr(coordinator, action)(**kw)
            coordinator.tick()
            coordinator.tick()
            state = self.state()
            if action == 'end_manual_test' and scenario == 'end_ack_lost':
                raise TimeoutError('injected lost finish acknowledgement')
            if action in ('prepare_manual_test', 'begin_manual_test'):
                state['test_token'] = result
            return state
        def heartbeat(self, token, data):
            return self.control('test_heartbeat', token=token, data=data)
        def abort(self, reason):
            return self.control('abort', reason=reason)

    client = Client(coordinator)

    class FakeReporter(Reporter):
        def __init__(self, url, **kwargs):
            super().__init__(url, map_reader=lambda _: '6:map', start_ros=False, **kwargs)
            reporters.append(self)
        def check_health(self):
            if scenario == 'heartbeat_error' and coordinator.test_token:
                raise RuntimeError('injected heartbeat error')
            super().check_health()
        def close(self, success=False):
            events.append('reporter_close')
            super().close(success)

    class FakeRos:
        def __init__(self, target):
            self.target = target
            self.enabled = False
            self.detectors = dict.fromkeys(('3d', 'suspended143', 'suspended110'), False)
            self.detectors['3d'] = True
        def record_guard(self, state):
            pass
        def observations(self):
            return {}
        def publish_motion(self, state):
            pass
        def inputs(self):
            snapshot = reporters[-1].snapshot() if reporters else dict(
                session_id='', target_version=0, map_id='')
            pose = dict(received=time.monotonic(), valid=True, binding_invalidated=False,
                x=3., y=0., acquisition=.01, map_id='6:map', reference_point='controller_table_0x100')
            dynamic = dict(received=time.monotonic(), enabled=self.enabled, fault=False,
                evaluation_valid=True, mode='dynamic' if self.enabled else 'preview',
                map_id=snapshot['map_id'], session_id=snapshot['session_id'],
                target_version=snapshot['target_version'], phase='loading', box_index=2,
                remaining_distance=3., effective_max_x=2.205, target_x=0., target_y=0.,
                context_age=.01, pose_age=.01, reason='')
            return pose, dynamic
        def publisher_counts(self):
            return dict(loading_context=int(bool(reporters)), vehicle_pose=1)
        def detection_state(self, name):
            return self.detectors[name]
        def set_detection(self, name, enabled):
            self.detectors[name] = enabled
        def set_dynamic(self, enabled, **kw):
            self.enabled = enabled
            events.append('dynamic_on' if enabled else 'dynamic_off')
            if enabled and scenario == 'enable_ack_lost':
                raise TimeoutError('injected lost enable acknowledgement')
        def close(self):
            events.append('ros_close')

    class Socket:
        def close(self):
            pass

    class FakeMotion:
        def __init__(self, *args, **kwargs):
            pass
        def snapshot(self):
            return dict(mode='shadow', valid=True, qualified=False, received=time.monotonic())
        def expect_parameters(self, values):
            pass
        def close(self):
            events.append('motion_close')

    def operator(_=''):
        if scenario == 'sigterm':
            signal.raise_signal(signal.SIGTERM)
            raise EOFError()
        if scenario == 'eof':
            raise EOFError()
        return 'finish'

    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path/'state'))
    monkeypatch.setattr(entry, '__file__', str(tmp_path/'entry.py'))
    monkeypatch.setattr(entry, 'GuardClient', lambda *_: client)
    monkeypatch.setattr(entry, 'write_speed_limits', lambda _: events.append('speed_limits'))
    monkeypatch.setattr(second_box_ros, 'TestRos', FakeRos)
    monkeypatch.setattr(second_box_motion, 'MotionMonitor', FakeMotion)
    monkeypatch.setattr(dynamic_roi_telemetry, 'Reporter', FakeReporter)
    monkeypatch.setattr(dynamic_roi_telemetry, 'read_map_identity', lambda _: '6:map')
    monkeypatch.setattr(websocket, 'create_connection', lambda *_, **__: Socket())
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _: controller.status())
    monkeypatch.setattr(table_api, 'get_control_state', lambda _: {})
    monkeypatch.setattr(table_api, 'control_state_is_idle', lambda _: True)
    monkeypatch.setattr(table_api, 'read_car_pose_from_ws', lambda _, context: dict(
        x=0. if '终点' in context else 3., y=0., yaw=0.))
    monkeypatch.setattr(builtins, 'input', operator)
    arguments = ['--external-dispatch', '--point20', '0', '0', '0', '--motion-compensation', motion_mode]
    if scenario == 'normal':
        entry.main(arguments)
        assert controller.commands == []
        assert events.index('end_manual_test') < events.index('dynamic_off')
    elif scenario == 'end_ack_lost':
        with pytest.raises(TimeoutError):
            entry.main(arguments)
        assert controller.commands == []
        assert events.index('end_manual_test') < events.index('dynamic_off')
    else:
        with pytest.raises((RuntimeError, TimeoutError, KeyboardInterrupt)):
            entry.main(arguments)
        assert controller.soft and not coordinator.manual_hold and coordinator.manual_confirmation_required
        assert 'finish_failed_test' in events
        assert events.index('finish_failed_test') < events.index('dynamic_off')
    assert events.index('dynamic_off') < events.index('reporter_close') < events.index('ros_close')
    if motion_mode == 'shadow':
        assert events.index('dynamic_off') < events.index('motion_close') < events.index('reporter_close')
    assert not coordinator.armed and not coordinator.test_token
    assert False not in controller.commands
    assert not (tmp_path/'state/second_box_dynamic/session.json').exists()


def test_lost_failed_cleanup_reply_can_be_recovered(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path))
    _, controller, coordinator, record = prepared()
    class LostReply(GuardAdapter):
        lost = False
        def control(self, action, **kw):
            result = super().control(action, **kw)
            if action == 'finish_failed_test' and not self.lost:
                self.lost = True
                raise TimeoutError('lost cleanup reply')
            return result
    adapter, ros, store = LostReply(coordinator), Ros(), SessionStore()
    store.write(record)
    cleanup_saved_test(adapter, ros, store, record)
    assert not coordinator.armed and controller.soft and not ros.state['enabled']
    assert ros.commands == [False] and store.read() is None
    assert controller.soft and not coordinator.manual_hold and coordinator.manual_confirmation_required


def test_same_fault_updates_do_not_conflict_with_owned_cleanup():
    _, controller, guard, record = prepared()
    abort_and_stop(guard)
    revision = guard.snapshot()['lifecycle_revision']
    for _ in range(400):
        guard.update_sensor('3d', True, True, 'same dynamic input fault', frame_stamp=[10, 0])
    assert guard.epoch == revision and guard.sensor_revision == 400
    guard.tick()
    guard.finish_failed_test(record['token'], record['session_id'], revision, record['guard_instance'])
    assert not guard.armed and not guard.manual_hold
    assert guard.manual_confirmation_required and controller.soft
    assert controller.commands == [True]
    guard.finish_failed_test(record['token'], record['session_id'], revision, record['guard_instance'])
    guard.abort_failed_test(record['token'], record['session_id'], guard.epoch, record['guard_instance'])
    assert controller.commands == [True]
    with pytest.raises(ValueError):
        guard.finish_failed_test('wrong-token', record['session_id'], guard.epoch, record['guard_instance'])


def test_abort_revision_conflict_and_lost_reply_are_retried():
    _, controller, guard, record = prepared()
    class Conflict(GuardAdapter):
        first = True
        def control(self, action, **kw):
            if action == 'abort_failed_test' and self.first:
                self.first = False
                raise ValueError('测试生命周期版本已变化，请刷新后重试')
            return super().control(action, **kw)
    adapter = Conflict(guard)
    finish_failed_guard(adapter, record)
    assert not guard.armed and not guard.manual_hold and guard.manual_confirmation_required and controller.commands == [True]


def test_owned_obstacle_stop_during_deceleration_does_not_require_manual_reset():
    clock, controller, guard, record = prepared()
    guard.update_sensor('3d', True, True, 'detected')
    guard.tick()
    original_status = controller.status
    controller.status = lambda **kw: original_status(**kw) | {'movement': 1, 'agvSpeed': {'x': .07, 't': 0.}}
    guard.tick()
    assert controller.commands == [True] and guard.owned
    assert not guard.manual_confirmation_required and guard.auto_resume and not guard.manual_hold
    guard.update_sensor('3d', True, False, 'clear')
    guard.tick()
    assert guard.state == 'stopped' and '停稳' in guard.reason
    assert not guard.manual_confirmation_required and guard.auto_resume
    assert controller.commands == [True]
    controller.status = original_status
    guard.tick()
    clock.now += .8
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    clock.now += .3
    guard.update_sensor('3d', True, False, 'clear')
    guard.test_heartbeat(record['token'], dict(valid=True, x=0., y=0., target_x=0., target_y=0.,
        remaining=0., effective_max_x=1.52, map_id='map'))
    guard.tick()
    assert controller.commands == [True, False] and not controller.soft
    assert not guard.manual_confirmation_required and not guard.manual_hold


def test_heartbeat_timeout_requests_only_one_stop_and_cannot_revive_old_session():
    clock, controller, guard, record = prepared()
    clock.now += 1.1
    guard.update_sensor('3d', True, False, 'clear')
    guard.tick()
    assert controller.commands == [True]
    assert guard.test_aborted and guard.manual_confirmation_required and not guard.auto_resume
    epoch = guard.epoch
    for _ in range(25):
        clock.now += .1
        guard.update_sensor('3d', True, False, 'clear')
        guard.tick()
        guard.stop_on_obstacle()
    assert guard.epoch == epoch and controller.commands == [True] and guard.owned
    assert len(guard.stop_history) == 0
    with pytest.raises(ValueError, match='已中止'):
        guard.test_heartbeat(record['token'], dict(valid=True))
    assert controller.soft


def test_abort_when_already_stopped_preserves_ownership_and_does_not_resend():
    _, controller, guard, record = prepared()
    guard.update_sensor('3d', True, True, 'detected')
    guard.tick()
    guard.tick()
    assert guard.owned and controller.commands == [True]
    guard.abort_test('test closed')
    epoch = guard.epoch
    for _ in range(10):
        guard.abort_test('late duplicate abort')
        guard.stop_on_obstacle()
        guard.tick()
    assert guard.epoch == epoch and guard.owned
    assert guard.last_stop['acknowledged'] and controller.commands == [True]
    assert not guard.abort_pending and guard.manual_confirmation_required
    finish(guard, record)
    assert not guard.test_token and controller.soft and not guard.armed
