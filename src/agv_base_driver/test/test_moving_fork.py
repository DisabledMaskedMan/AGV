"""Standalone fork test: mocks only, never connect to vehicle or ROS."""
from copy import deepcopy
import json
from types import SimpleNamespace

import pytest

from agv_base_driver.FirstAutoTestV8 import moving_fork_test as script
from agv_base_driver.FirstAutoTestV8 import route_control, table_api
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.control.route_builder import decode_route_writes
from agv_base_driver.FirstAutoTestV8.core.moving_fork import MovingForkMonitor, MovingForkSample


def sample(t, x, height=.03, *, active=True, moving=True):
    return MovingForkSample(t, (x, 2., -.7), height, active, moving)


@pytest.mark.parametrize('yaw', [0., .7, -3.14159])
def test_route_uses_global_x_plus_five_and_original_yaw(yaw):
    end, writes = script.build_test_route((10., 2., yaw))
    assert end == (15., 2., yaw)
    nodes = decode_route_writes(writes)
    assert [n.node_id for n in nodes] == [2, 3]
    assert [n.pose.as_tuple() for n in nodes] == [(10., 2., yaw), end]
    assert [n.route_type for n in nodes] == [0, 0]
    assert [n.point_type for n in nodes] == [0, 3]
    assert [n.fork_height for n in nodes] == [.03, .03]
    assert [w['data'] for w in writes if w['address'] == '257'] == [[6], [6]]


@pytest.mark.parametrize('speed', [None, .73])
def test_route_node_speed_only_comes_from_pickup(speed):
    config = deepcopy(CONFIG)
    config['fixed_route_parameters']['pickup']['节点速度'] = speed
    _, writes = script.build_test_route((1., 2., 0.), config=config)
    assert [w['data'] for w in writes if w['address'] == '2f0'] == ([] if speed is None else [[speed], [speed]])


@pytest.mark.parametrize('pose', [(1, 2), (float('nan'), 2, 0), (1, 2, True)])
def test_invalid_pose_never_generates_route(pose):
    with pytest.raises(ValueError):
        script.build_test_route(pose)


def make_monitor(samples, send=None):
    samples = iter(samples)
    sent, events = [], []
    monitor = MovingForkMonitor(sample=lambda _ws: next(samples),
                                trigger=lambda s: s.pose[0] >= .5,
                                send_height=send or (lambda ws, h: sent.append((ws, h))),
                                emit=lambda event, **kw: events.append((event, kw)))
    return monitor, sent, events


def test_single_shot_lift_runs_before_arrival_and_requires_real_overlap():
    monitor, sent, events = make_monitor([
        sample(1, .1), sample(2, .5), sample(3, .8, .055),
        sample(4, 1.2, .11), sample(5, 5, .11, active=False, moving=False)])
    monitor('ws')
    assert sent == []
    monitor('ws')
    assert sent == [('ws', .11)]
    assert not monitor.overlap_observed
    with pytest.raises(RuntimeError, match='未观察到'):
        monitor.require_verified()
    monitor('ws')
    monitor('ws')
    monitor('ws')
    monitor.require_verified()
    assert len(sent) == 1
    assert [e[0] for e in events].count('moving_lift_observed') == 1
    assert monitor.last.route_active is False


@pytest.mark.parametrize('active,moving,x', [(False, True, .8), (True, False, .8),
                                            (False, False, 5.), (True, True, .49)])
def test_not_running_or_below_trigger_never_sends(active, moving, x):
    monitor, sent, _ = make_monitor([sample(1, x, active=active, moving=moving)])
    monitor('ws')
    assert sent == []
    with pytest.raises(RuntimeError, match='未触发'):
        monitor.require_verified()


@pytest.mark.parametrize('second', [sample(2, .8, .03), sample(2, .5, .11),
                                    sample(2, .8, .11, active=False),
                                    sample(2, .8, .11, moving=False)])
def test_command_ack_or_stationary_height_change_does_not_prove_overlap(second):
    monitor, sent, _ = make_monitor([sample(1, .5), second])
    monitor('ws')
    monitor('ws')
    assert len(sent) == 1
    with pytest.raises(RuntimeError, match='未观察到'):
        monitor.require_verified()


def test_lost_fork_ack_is_never_retried():
    calls = []
    def fail(ws, height):
        calls.append(height)
        raise TimeoutError('fork ack lost')
    monitor, _, _ = make_monitor([sample(1, .5), sample(2, .8)], send=fail)
    with pytest.raises(TimeoutError):
        monitor('ws')
    monitor('ws')
    assert calls == [.11]
    assert monitor.triggered and not monitor.acknowledged


@pytest.mark.parametrize('height', [float('nan'), float('inf'), -1, True])
def test_invalid_height_fails_sample(height):
    with pytest.raises(ValueError):
        sample(1, .5, height)


def test_stale_sample_fails_closed():
    monitor, _, _ = make_monitor([sample(1, .1), sample(1, .6)])
    monitor('ws')
    with pytest.raises(ValueError, match='时间未递增'):
        monitor('ws')


@pytest.fixture
def simulated(monkeypatch):
    events = []
    monkeypatch.setattr(script, 'confirm_parked', lambda *_a, **_k: events.append('parked'))
    monkeypatch.setattr(script, 'read_pose', lambda _ws: (0., 2., -.7))
    monkeypatch.setattr(script, 'read_height', lambda _ws: .03)
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _ws, **_kw: {'innavmap': True, 'movement': 0})
    monkeypatch.setattr(route_control, 'set_fixed_pickup_parameters', lambda _ws: events.append('pickup_parameters'))
    monkeypatch.setattr(table_api, 'set_fork_height', lambda _ws, h: events.append(('fork_command', h)))
    monkeypatch.setattr(script, 'wait_height_parked', lambda _ws, h, _emit: events.append(('wait_fork', h)))
    monkeypatch.setattr(script, 'stop_failed_test', lambda _ws, _emit: events.append('stop'))
    writes = []
    def start(_ws, route, **kwargs):
        events.append('route_start')
        writes.append(route)
        assert kwargs == {'use_table_state': True}
    monkeypatch.setattr(route_control, 'start_route', start)
    samples = iter([sample(1, .1), sample(2, .5), sample(3, .8, .055), sample(4, 1.2, .1),
                    sample(5, 5., .1, active=False, moving=False)])
    monkeypatch.setattr(script, 'take_sample', lambda _ws: next(samples))
    def wait(_ws, _timeout, **kwargs):
        assert kwargs['route_started'] is True
        assert kwargs['poll_interval'] == .1
        for _ in range(5):
            events.append('poll')
            kwargs['on_poll'](_ws)
        # Finish callback updates final actual read only after route wait returns.
        monkeypatch.setattr(script, 'read_pose', lambda _ws: (5., 2., -.7))
        events.append('route_done')
    monkeypatch.setattr(route_control, 'wait_until_stopped2', wait)
    log = []
    return SimpleNamespace(events=events, writes=writes,
                           emit=lambda event, **kw: log.append((event, kw)), log=log)


def test_run_starts_then_lifts_without_waiting_until_route_finishes(simulated):
    s = simulated
    result = script.run_test('offline', emit=s.emit, confirm=lambda _prompt: '')
    assert result['passed'] is True and result['stage_two_enabled'] is False
    assert s.events.index(('fork_command', .11)) > s.events.index('route_start')
    assert s.events.index(('fork_command', .11)) < s.events.index('route_done')
    assert s.events.index(('wait_fork', .11)) > s.events.index('route_done')
    assert s.events.count(('fork_command', .11)) == 1
    assert 'pickup_parameters' in s.events
    assert 'stop' not in s.events
    assert [e[0] for e in s.log].index('lift_command_acknowledged') < [e[0] for e in s.log].index('route_stopped')


def test_configured_handoff_height_controls_standalone_lift_and_arrival(simulated, monkeypatch):
    monkeypatch.setitem(CONFIG, 'turnaround_handoff_fork_height_m', .14)
    script.run_test('offline', emit=simulated.emit, confirm=lambda _prompt: '')
    assert ('fork_command', .14) in simulated.events
    assert ('wait_fork', .14) in simulated.events
    assert next(data['target_height'] for event, data in simulated.log if event == 'plan') == .14


@pytest.mark.parametrize('value', [0, -1, True, float('nan'), '0.11'])
def test_invalid_handoff_height_rejected_before_connecting(value, monkeypatch):
    import websocket
    monkeypatch.setitem(CONFIG, 'turnaround_handoff_fork_height_m', value)
    monkeypatch.setattr(websocket, 'create_connection', lambda *_a, **_kw: pytest.fail('connected'))
    with pytest.raises(SystemExit):
        script.main(['--execute'])


def test_initial_height_is_three_cm_before_route_start(simulated, monkeypatch):
    monkeypatch.setattr(script, 'read_height', lambda _ws: .12)
    script.run_test('offline', emit=simulated.emit, confirm=lambda _prompt: '')
    events = simulated.events
    assert events.index(('fork_command', .03)) < events.index(('wait_fork', .03)) < events.index('route_start')


@pytest.mark.parametrize('failure', ['route_start', 'wait', 'sample', 'fork_command', 'fork_wait', 'log', 'interrupt'])
def test_any_failure_stops_without_retry(simulated, monkeypatch, failure):
    def fail(*_a, **_kw):
        raise RuntimeError(failure)
    if failure == 'route_start':
        monkeypatch.setattr(route_control, 'start_route', fail)
    elif failure == 'wait':
        monkeypatch.setattr(route_control, 'wait_until_stopped2', fail)
    elif failure == 'sample':
        monkeypatch.setattr(script, 'take_sample', fail)
    elif failure == 'fork_command':
        monkeypatch.setattr(table_api, 'set_fork_height', fail)
    elif failure == 'fork_wait':
        monkeypatch.setattr(script, 'wait_height_parked', fail)
    elif failure == 'interrupt':
        monkeypatch.setattr(route_control, 'wait_until_stopped2',
                            lambda *_a, **_kw: (_ for _ in ()).throw(KeyboardInterrupt()))
    emit = simulated.emit
    if failure == 'log':
        def emit(event, **kw):
            if event in ('route_start_intent', 'failed', 'stop_requested'):
                raise OSError('disk full')
            simulated.emit(event, **kw)
    with pytest.raises((RuntimeError, OSError, KeyboardInterrupt)):
        script.run_test('offline', emit=emit, confirm=lambda _prompt: '')
    assert simulated.events.count('stop') == 1
    assert simulated.events.count('route_start') <= 1


def test_cancel_does_not_change_profile_forks_or_route(simulated):
    assert script.run_test('offline', emit=simulated.emit, confirm=lambda _p: 'q') is None
    assert simulated.events == ['parked']


def test_no_moving_overlap_fails_even_if_final_height_reached(simulated, monkeypatch):
    samples = iter([sample(i, x) for i, x in enumerate((.1, .5, .8, 1.2, 5.), 1)])
    monkeypatch.setattr(script, 'take_sample', lambda _ws: next(samples))
    with pytest.raises(RuntimeError, match='未观察到'):
        script.run_test('offline', emit=simulated.emit, confirm=lambda _p: '')
    assert 'stop' in simulated.events


def test_preview_never_connects_or_creates_log(monkeypatch, capsys):
    import websocket
    monkeypatch.setattr(websocket, 'create_connection', lambda *_a, **_kw: pytest.fail('connected'))
    monkeypatch.setattr(script, 'EventLog', lambda *_a: pytest.fail('created log'))
    assert script.main([]) == 0
    output = capsys.readouterr().out
    assert 'pickup' in output and 'x₀+5.0' in output and '0.50m' in output and '0.11m' in output


@pytest.mark.parametrize('timeout', ['0', '-1', 'nan', 'inf'])
def test_invalid_timeout_rejected_without_connection(timeout):
    with pytest.raises(SystemExit):
        script.main(['--timeout-s', timeout])


@pytest.mark.parametrize('outcome', ['success', 'failure', 'interrupt', 'cancel'])
def test_execute_closes_resources_without_enabling_stage_two(tmp_path, monkeypatch, outcome):
    import websocket
    events = []
    ws = SimpleNamespace(close=lambda: events.append('close'))
    monkeypatch.setattr(websocket, 'create_connection', lambda *_a, **_kw: ws)
    def run(*_a, **_kw):
        if outcome == 'failure':
            raise RuntimeError('test failed')
        if outcome == 'interrupt':
            raise KeyboardInterrupt
        return None if outcome == 'cancel' else {'passed': True}
    monkeypatch.setattr(script, 'run_test', run)
    assert script.main(['--execute', '--log-dir', str(tmp_path)]) == {
        'success': 0, 'failure': 1, 'interrupt': 130, 'cancel': 2}[outcome]
    assert events == ['close']
    rows = [json.loads(line) for line in next(tmp_path.glob('*.jsonl')).read_text().splitlines()]
    assert rows[0]['stage_two_enabled'] is False


@pytest.mark.parametrize('interval', [None, .1])
def test_wait_loop_poll_interval_is_optional_and_callbacks_precede_completion(monkeypatch, interval):
    states = iter([1, 0])
    sleeps, polls = [], []
    monkeypatch.setattr(route_control, 'read_table_u8', lambda *_a: next(states))
    monkeypatch.setattr(route_control, '_read_route_deviation', lambda *_a: 0)
    monkeypatch.setattr(route_control, '_raise_route_deviation_if_needed', lambda *_a: None)
    monkeypatch.setattr(route_control, '_poll_route_status_for_deviation', lambda *_a: None)
    monkeypatch.setattr(route_control, '_check_route_stop_status', lambda *_a: None)
    monkeypatch.setattr(route_control.time, 'sleep', sleeps.append)
    route_control.wait_until_stopped2('offline', timeout=5., route_started=True,
                                     on_poll=polls.append, poll_interval=interval)
    assert polls == ['offline', 'offline']
    assert sleeps == [route_control.STATUS_INTERVAL if interval is None else interval]


@pytest.mark.parametrize('interval', [0, -1, float('nan'), True])
def test_invalid_poll_interval_does_not_start_wait(interval):
    with pytest.raises(ValueError):
        route_control.wait_until_stopped2('offline', poll_interval=interval)


@pytest.mark.parametrize('first,last,movement_after,expected', [(1, 1, 1, True), (1, 0, 1, False),
                                                              (0, 1, 1, False), (1, 1, 0, False)])
def test_sampling_requires_route_and_movement_before_and_after_feedback(monkeypatch, first, last,
                                                                      movement_after, expected):
    states = iter([first, last])
    statuses = iter([{'movement': 1}, {'movement': movement_after}])
    monkeypatch.setattr(script, 'read_route_state', lambda _ws: next(states))
    monkeypatch.setattr(script, 'read_status', lambda _ws: next(statuses))
    monkeypatch.setattr(script, 'read_pose', lambda _ws: (1., 2., .3))
    monkeypatch.setattr(script, 'read_height', lambda _ws: .07)
    value = script.take_sample('ws')
    assert (value.route_active and value.moving) is expected
    assert value.pose == (1., 2., .3) and value.height == .07


@pytest.mark.parametrize('status', [
    {}, {'innavmap': False, 'movement': 0}, {'innavmap': True},
    {'innavmap': True, 'movement': 1, 'emgstop': True},
    {'innavmap': True, 'movement': 1, 'wheellock': True},
    {'innavmap': True, 'movement': 1, 'collisionwarning': True},
    {'innavmap': True, 'movement': 1, 'errorcode': [10020]},
])
def test_invalid_or_hazardous_feedback_fails_closed(status):
    with pytest.raises(RuntimeError):
        script.check_status(status)


@pytest.mark.parametrize('code', [[], [0], [60001]])
def test_stale_clear_notice_is_not_active_error(code):
    assert script.check_status({'innavmap': True, 'movement': 0, 'errorcode': code})


@pytest.mark.parametrize('response_cmd', ['clearTask_result', 'clearTaskResult'])
def test_abort_uses_existing_stop_and_clear_protocol_then_checks_actual_parked(monkeypatch, response_cmd):
    from agv_base_driver.FirstAutoTestV8 import speed_test
    events = []
    monkeypatch.setattr(table_api, 'send_emergency_stop', lambda _ws, **_kw: events.append('soft_stop'))
    def request(self, payload, matches):
        assert self.ws == 'same_ws'
        assert payload == {'cmd': 'clearTask'}
        response = {'cmd': response_cmd, 'code': 0}
        assert matches(response)
        events.append('clear_task')
        return response
    monkeypatch.setattr(speed_test.TableClient, 'request', request)
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _ws, **_kw: {'movement': 0})
    monkeypatch.setattr(table_api, 'read_table_u8', lambda *_a, **_kw: 0)
    script.stop_failed_test('same_ws', lambda event, **_kw: events.append(event))
    assert events == ['stop_requested', 'soft_stop', 'clear_task', 'stop_confirmed']


def test_abort_reports_unconfirmed_stop_even_if_commands_acknowledge(monkeypatch):
    from agv_base_driver.FirstAutoTestV8 import speed_test
    times = iter([0., 6.])
    monkeypatch.setattr(script.time, 'monotonic', lambda: next(times))
    monkeypatch.setattr(table_api, 'send_emergency_stop', lambda *_a, **_kw: None)
    monkeypatch.setattr(speed_test.TableClient, 'request', lambda *_a: {'code': 0})
    with pytest.raises(RuntimeError, match='未确认车辆停车'):
        script.stop_failed_test('ws', lambda *_a, **_kw: None)


def test_final_fork_timeout_requires_parked_and_does_not_reissue_command(monkeypatch):
    times = iter([0., 0., 11.])
    monkeypatch.setattr(script.time, 'monotonic', lambda: next(times))
    monkeypatch.setattr(script.time, 'sleep', lambda *_a: None)
    monkeypatch.setattr(script, 'read_status', lambda _ws: {'movement': 0})
    monkeypatch.setattr(script, 'read_route_state', lambda _ws: 0)
    monkeypatch.setattr(script, 'read_height', lambda _ws: .03)
    monkeypatch.setattr(table_api, 'set_fork_height', lambda *_a: pytest.fail('reissued fork command'))
    with pytest.raises(TimeoutError, match='货叉未到'):
        script.wait_height_parked('ws', .11, lambda *_a, **_kw: None)


@pytest.mark.parametrize('nav_value', [False, None, 'missing'])
def test_startup_reads_and_prints_pose_before_localization_refusal(monkeypatch, capsys, nav_value):
    order, events = [], []
    monkeypatch.setattr(script, 'read_pose', lambda _ws: order.append('pose') or (1., 2., .3))
    status = {'movement': 0, 'pos': {'mapname': 'test_map'}}
    if nav_value != 'missing':
        status['innavmap'] = nav_value
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _ws, **_kw: order.append('status') or status)
    monkeypatch.setattr(route_control, 'start_route', lambda *_a, **_kw: pytest.fail('refusal started route'))
    monkeypatch.setattr(table_api, 'set_fork_height', lambda *_a, **_kw: pytest.fail('refusal moved fork'))
    with pytest.raises(RuntimeError, match='innavmap='):
        script.run_test('offline', emit=lambda event, **kw: events.append((event, kw)),
                        confirm=lambda _p: pytest.fail('invalid state reached confirmation'))
    assert order == ['pose', 'status']
    assert [event for event, _ in events] == ['startup_pose_read', 'startup_status_read']
    assert events[-1][1]['innavmap_present'] == (nav_value != 'missing')
    assert events[-1][1]['mapname'] == 'test_map'
    output = capsys.readouterr().out
    assert '已读取当前全局坐标' in output and 'innavmap' in output


def test_startup_pose_failure_is_distinct_from_localization_flag(monkeypatch):
    def fail(_ws):
        raise TimeoutError('pose timeout')
    monkeypatch.setattr(script, 'read_pose', fail)
    monkeypatch.setattr(table_api, 'get_agv_status', lambda *_a, **_kw: pytest.fail('read status before pose'))
    events = []
    with pytest.raises(RuntimeError, match='坐标读取失败.*0x100'):
        script.read_startup_pose('ws', lambda event, **kw: events.append(event))
    assert events == ['startup_pose_failed']


def test_startup_status_failure_retains_successful_pose(monkeypatch):
    monkeypatch.setattr(script, 'read_pose', lambda _ws: (1., 2., .3))
    def fail(*_a, **_kw):
        raise TimeoutError('status timeout')
    monkeypatch.setattr(table_api, 'get_agv_status', fail)
    events = []
    with pytest.raises(RuntimeError, match='坐标已读取.*状态读取失败'):
        script.read_startup_pose('ws', lambda event, **kw: events.append(event))
    assert events == ['startup_pose_read', 'startup_status_failed']


@pytest.mark.parametrize('code,dimension', [(2, '2d'), (6, '3d')])
def test_localization_uses_controller_mode_even_when_innavmap_false(code, dimension):
    status = {'statuCode': code, 'innavmap': False, 'inbuildmap': False,
              'pos': {'mapname': '11009_1'}, 'movement': 0,
              'pose_probability': .6069505784837975, 'errorcode': [60001]}
    assert script.localization_dimension(status) == dimension
    assert script.check_status(status) is status


@pytest.mark.parametrize('code', [0, 1, 3, 4, 5, 7, None, True, 6.0, '6'])
def test_explicit_invalid_mode_does_not_fall_back_to_innavmap(code):
    with pytest.raises(RuntimeError, match='statuCode='):
        script.check_status({'statuCode': code, 'innavmap': True, 'movement': 0,
                             'pos': {'mapname': 'map'}})


@pytest.mark.parametrize('position', [None, {}, {'mapname': ''}, {'mapname': '  '}, {'mapname': 123}])
def test_mode_code_requires_current_map_identity(position):
    with pytest.raises(RuntimeError, match='地图名'):
        script.check_status({'statuCode': 6, 'innavmap': False, 'movement': 0, 'pos': position})


def test_building_is_not_localized_even_with_legacy_flag():
    with pytest.raises(RuntimeError, match='正在建图'):
        script.check_status({'innavmap': True, 'inbuildmap': True, 'movement': 0})


def test_actual_3d_status_allows_readonly_startup_diagnostics(monkeypatch, capsys):
    pose = (-6.9653587, .28063586, .033862796)
    status = {'statuCode': 6, 'innavmap': False, 'inbuildmap': False,
              'movement': 0, 'pos': {'mapname': '11009_1'},
              'pose_probability': .6069505784837975, 'errorcode': [60001],
              'errcode': 0, 'emgstop': False, 'wheellock': False}
    monkeypatch.setattr(script, 'read_pose', lambda _ws: pose)
    monkeypatch.setattr(table_api, 'get_agv_status', lambda _ws, **_kw: status)
    events = []
    assert script.read_startup_pose('offline', lambda event, **kw: events.append((event, kw))) == pose
    assert events[-1] == ('startup_localization_confirmed',
                           {'dimension': '3d', 'statuCode': 6, 'innavmap': False})
    assert events[1][1]['statuCode'] == 6
    assert '"statuCode": 6' in capsys.readouterr().out


def test_terminal_explains_actual_height_overlap_and_success(tmp_path, capsys):
    log = script.EventLog(tmp_path)
    try:
        log.emit("fork_height_reached", height=.027111985, target_height=.03)
        log.emit("lift_command_acknowledged", target_height=.11)
        log.emit("moving_lift_observed", travelled_m=.098, fork_rise_m=.0098)
        log.emit("result", passed=True, overlap_observed=True, stage_two_enabled=False)
    finally:
        log.close()
    output = capsys.readouterr().out
    assert "目标3.0厘米，实测2.71厘米" in output
    assert "车辆继续行驶" in output
    assert "实际叉高同时上升" in output
    assert "测试通过：已确认边走边抬叉" in output
    rows = [json.loads(line) for line in log.path.read_text().splitlines()]
    assert rows[-1]["passed"] is True
