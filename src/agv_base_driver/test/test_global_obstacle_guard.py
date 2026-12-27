import pytest
import asyncio
import time

from agv_base_driver.global_obstacle_guard import (
    Controller as GuardController, Coordinator, StatusReadTimeout,
    FAST_STATUS_READ_TIMEOUT, STOPPED_STATUS_READ_TIMEOUT, STATUS_RECOVERY_TIMEOUT,
)


class Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


class Controller:
    def __init__(self):
        self.soft = False
        self.emergency = False
        self.fault = False
        self.commands = []
        self.status_error = None
        self.fail_stop = False
        self.fail_release = False
        self.read_timeouts = []

    def status(self, timeout=FAST_STATUS_READ_TIMEOUT):
        self.read_timeouts.append(timeout)
        if self.status_error is not None:
            raise self.status_error
        return {
            'issoftpause': self.soft,
            'emgstop': self.emergency,
            'errorcode': ([10003] if self.soft else []) + ([10020] if self.fault else []),
            'collisionwarning': False,
            'movement': 0,
            'agvSpeed': {'x': 0.0, 't': 0.0},
            'fault': self.fault,
        }

    def safe(self, status, allow_soft=False):
        return GuardController.safe(self, status, allow_soft)

    def stop(self):
        self.commands.append(True)
        if self.fail_stop:
            raise TimeoutError('stop acknowledgement missing')
        self.soft = True

    def release(self):
        self.commands.append(False)
        if self.fail_release:
            raise TimeoutError('release acknowledgement missing')
        self.soft = False


@pytest.mark.parametrize('soft', [False, True])
def test_manual_acknowledgement_accepts_route_clear_notice_without_releasing(soft):
    controller, clock = Controller(), Clock()
    controller.soft = soft
    guard = Coordinator(controller, clock)
    guard.tick()
    guard.chassis['errorcode'].append(60001)
    raw = repr(guard.chassis)
    guard.hold('previous test stopped')
    guard.acknowledge()
    assert guard.state == 'off' and not guard.manual_hold and not guard.armed
    assert controller.soft is soft and controller.commands == []
    assert repr(guard.chassis) == raw
    assert controller.safe(guard.chassis, allow_soft=soft)


@pytest.mark.parametrize('overrides', [
    {'errorcode': [60001, 10020]}, {'errcode': 10020}, {'errcode': 'unknown fault'},
    {'emgstop': True}, {'collisionwarning': True}, {'movement': 1},
    {'agvSpeed': {'x': .006, 't': 0.}}, {'agvSpeed': {'x': 0., 't': .006}},
    {'agvSpeed': {'x': float('nan'), 't': 0.}}, {'agvSpeed': {}},
])
def test_manual_acknowledgement_keeps_lock_on_fault_or_motion(overrides):
    controller, clock = Controller(), Clock()
    guard = Coordinator(controller, clock)
    guard.tick()
    guard.chassis.update(errorcode=[60001])
    guard.chassis.update(overrides)
    guard.hold('previous test stopped')
    with pytest.raises(ValueError):
        guard.acknowledge()
    assert guard.manual_hold and controller.commands == []


@pytest.mark.parametrize('age', [-.1, 1.01])
def test_manual_acknowledgement_rejects_stale_or_future_status(age):
    controller, clock = Controller(), Clock()
    guard = Coordinator(controller, clock)
    guard.tick()
    guard.chassis_at = clock.now - age
    guard.hold('previous test stopped')
    with pytest.raises(ValueError):
        guard.acknowledge()
    assert guard.manual_hold and controller.commands == []


@pytest.mark.parametrize('field,value', [
    ('armed', True), ('test_session_id', 'active'), ('test_token', 'active'),
    ('abort_pending', True), ('pending_stop', {'3d'}),
])
def test_manual_acknowledgement_cannot_take_over_active_monitor(field, value):
    controller, clock = Controller(), Clock()
    guard = Coordinator(controller, clock)
    guard.tick()
    guard.hold('previous test stopped')
    setattr(guard, field, value)
    with pytest.raises(ValueError):
        guard.acknowledge()
    assert guard.manual_hold and controller.commands == []


def make_guard():
    clock = Clock()
    controller = Controller()
    guard = Coordinator(controller, clock)
    guard.update_sensor('2d', True, False, 'clear')
    guard.update_sensor('3d', True, False, 'clear')
    guard.configure(True, {'2d': True, '3d': True})
    return clock, controller, guard


def refresh_clear(guard):
    guard.update_sensor('2d', True, False, 'clear')
    guard.update_sensor('3d', True, False, 'clear')


def test_obstacle_soft_stops_and_clear_auto_resumes_without_route_state():
    clock, controller, guard = make_guard()
    guard.update_sensor('2d', True, True, 'detected')
    guard.tick()
    assert controller.commands == [True]

    guard.tick()
    assert guard.state == 'stopped'
    guard.update_sensor('2d', True, False, 'clear')
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True]

    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False]
    assert controller.soft is False
    assert guard.owned is False


def test_existing_soft_stop_is_never_claimed_or_released():
    clock = Clock()
    controller = Controller()
    controller.soft = True
    guard = Coordinator(controller, clock)
    guard.update_sensor('2d', True, True, 'detected')
    guard.configure(True, {'2d': True, '3d': False})
    guard.tick()
    refresh_clear(guard)
    clock.now += 2
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == []
    assert guard.manual_hold is True


def test_other_chassis_fault_prevents_auto_release():
    clock, controller, guard = make_guard()
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    controller.fault = True
    guard.update_sensor('3d', True, False, 'clear')
    refresh_clear(guard)
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True]
    assert guard.manual_hold is True


@pytest.mark.parametrize('blocked', [('2d',), ('3d',), ('2d', '3d')])
def test_long_obstacle_wait_has_no_manual_lock_timeout(blocked):
    clock, controller, guard = make_guard()
    for _ in range(600):
        clock.now += .1
        refresh_clear(guard)
        for name in blocked:
            guard.update_sensor(name, True, True, 'obstacle')
        guard.tick()
        assert not guard.manual_hold
    assert controller.commands == [True]
    refresh_clear(guard)
    guard.tick()
    for _ in range(12):
        clock.now += .1
        refresh_clear(guard)
        guard.tick()
    assert controller.commands == [True, False]
    assert guard.snapshot()['state'] == 'clear'


def test_single_status_timeout_during_long_stop_recovers_after_fresh_clear():
    clock, controller, guard = make_guard()
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    guard.tick()  # Confirm our stop before allowing read retries.
    for _ in range(300):
        clock.now += .1
        refresh_clear(guard)
        guard.update_sensor('3d', True, True, 'obstacle')
        guard.tick()
    controller.status_error = StatusReadTimeout('read timed out once')
    clock.now += .1
    guard.tick()
    assert guard.state == 'fault'
    assert guard.snapshot()['status_retrying'] is True
    assert guard.manual_hold is False
    assert controller.commands == [True]
    controller.status_error = None
    clock.now += .1
    refresh_clear(guard)
    guard.tick()
    for _ in range(12):
        clock.now += .1
        refresh_clear(guard)
        guard.tick()
    assert controller.commands == [True, False]
    assert not guard.manual_hold


@pytest.mark.parametrize('error', [ConnectionError('disconnected'),
                                 ValueError('invalid controller state')])
def test_disconnect_or_invalid_status_latches_and_preserves_cause(error):
    clock, controller, guard = make_guard()
    guard.update_sensor('2d', True, True, 'obstacle')
    guard.tick()
    guard.tick()
    controller.status_error = error
    guard.tick()
    cause = guard.snapshot()['hold_reason']
    controller.status_error = None
    for _ in range(20):
        clock.now += .1
        refresh_clear(guard)
        guard.tick()
    assert controller.commands == [True]
    assert guard.manual_hold
    assert str(error) in cause
    assert cause in guard.snapshot()['reason']


def test_timeout_recovery_after_outage_limit_still_latches():
    clock, controller, guard = make_guard()
    guard.update_sensor('2d', True, True, 'obstacle')
    guard.tick()
    guard.tick()
    controller.status_error = StatusReadTimeout('read timeout')
    clock.now += .1
    guard.tick()
    controller.status_error = None
    clock.now += STATUS_RECOVERY_TIMEOUT + .1
    refresh_clear(guard)
    guard.tick()
    assert guard.manual_hold
    assert controller.commands == [True]
    assert '5 秒' in guard.hold_reason


@pytest.mark.parametrize('phase', ['stop', 'release'])
def test_command_timeouts_are_never_treated_as_recoverable_reads(phase):
    clock, controller, guard = make_guard()
    controller.fail_stop = phase == 'stop'
    guard.update_sensor('2d', True, True, 'obstacle')
    guard.tick()
    if phase == 'release':
        guard.tick()
        controller.fail_release = True
        refresh_clear(guard)
        guard.tick()
        clock.now += 1.1
        refresh_clear(guard)
        guard.tick()
    assert guard.manual_hold
    assert not guard.read_timeout_recovery


def test_unselected_paused_detector_does_not_block_stable_clear_timer():
    clock, controller, guard = make_guard()
    guard.configure(True, {'2d': False, '3d': True})
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    for _ in range(15):
        clock.now += .1
        guard.update_sensor('2d', False, False, 'paused')
        guard.update_sensor('3d', True, False, 'clear')
        guard.tick()
    assert controller.commands == [True, False]


def test_demo_waits_for_bounded_status_retry_instead_of_latching_abort():
    from agv_base_driver.dual_lidar_waypoint_demo import RealRouteRunner

    class Guard:
        def state(self):
            return {'armed': True, 'state': 'fault', 'status_retrying': True,
                    'manual_hold': False, 'chassis_age': .7, 'reason': 'read timeout'}

    runner = RealRouteRunner(None, None, (), guard=Guard())
    assert runner.sensor_clear() == (False, 'read timeout')


@pytest.mark.parametrize('error', [TimeoutError('timeout'), ConnectionError('disconnected')])
def test_controller_classifies_read_timeouts_and_closes_connection(error):
    class Client:
        closed = False

        def read_state(self, timeout=None):
            raise error

        def close(self):
            self.closed = True

    controller = GuardController('unused')
    client = Client()
    controller.client = client
    expected = StatusReadTimeout if isinstance(error, TimeoutError) else ConnectionError
    with pytest.raises(expected):
        controller.status()
    assert client.closed
    assert controller.client is None


def test_confirmed_stop_uses_two_second_reads_and_handles_slow_reply():
    clock, controller, guard = make_guard()
    guard.tick()
    assert controller.read_timeouts == [FAST_STATUS_READ_TIMEOUT]
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    guard.tick()  # Read back the stop before extending the next read.
    original_status = controller.status

    def slow_status(timeout):
        assert timeout == STOPPED_STATUS_READ_TIMEOUT == 2.0
        clock.now += 1.5
        refresh_clear(guard)
        assert guard.snapshot()['state'] == 'stopped'
        assert guard.snapshot()['chassis_timeout_s'] == 5.0
        return original_status(timeout)

    controller.status = slow_status
    guard.tick()
    assert not guard.manual_hold
    assert controller.commands == [True]
    controller.status = original_status
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False]


def test_stopped_read_timeout_can_recover_after_more_than_one_second():
    clock, controller, guard = make_guard()
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    guard.tick()
    controller.status_error = StatusReadTimeout('late reply')
    clock.now += 2.1
    guard.tick()
    assert controller.read_timeouts[-1] == 2.0
    assert guard.read_timeout_recovery
    assert not guard.manual_hold
    controller.status_error = None
    clock.now += 1.0
    refresh_clear(guard)
    guard.tick()
    assert not guard.manual_hold
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False]


def test_demo_accepts_guard_five_second_retry_window():
    from agv_base_driver.dual_lidar_waypoint_demo import RealRouteRunner

    class Guard:
        def state(self):
            return {'armed': True, 'state': 'fault', 'status_retrying': True,
                    'manual_hold': False, 'chassis_age': 3.2,
                    'chassis_timeout_s': 5.0, 'reason': 'waiting for fresh status'}

    runner = RealRouteRunner(None, None, (), guard=Guard())
    assert runner.sensor_clear() == (False, 'waiting for fresh status')


def test_controller_passes_longer_wait_to_read_without_changing_command_timeout():
    class Client:
        timeout = .5
        read_timeout = None

        def read_state(self, timeout=None):
            self.read_timeout = timeout
            return {'issoftpause': True}

    controller = GuardController('unused')
    client = Client()
    controller.client = client
    controller.status(timeout=2.0)
    assert client.read_timeout == 2.0
    assert client.timeout == .5


@pytest.mark.parametrize('sensor', ['2d', '3d'])
def test_brief_obstacle_is_latched_until_stop_even_if_next_frame_is_clear(sensor):
    clock, controller, guard = make_guard()
    guard.tick()
    guard.update_sensor(sensor, True, True, 'obstacle')
    refresh_clear(guard)
    assert guard.stop_on_obstacle()
    assert controller.commands == [True]
    assert guard.owned
    guard.tick()
    assert controller.commands == [True]
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False]


def test_event_stop_ignores_unselected_sensor_and_preserves_existing_stop():
    _, controller, guard = make_guard()
    guard.configure(True, {'2d': False, '3d': True})
    guard.tick()
    guard.update_sensor('2d', True, True, 'obstacle')
    assert not guard.stop_on_obstacle()
    assert controller.commands == []
    controller.soft = True
    guard.tick()
    guard.update_sensor('3d', True, True, 'obstacle')
    assert not guard.stop_on_obstacle()
    assert controller.commands == []
    assert guard.manual_hold and not guard.owned


def test_event_stop_with_unknown_chassis_stops_but_does_not_claim_release():
    _, controller, guard = make_guard()
    guard.update_sensor('3d', True, True, 'obstacle')
    assert guard.stop_on_obstacle()
    assert controller.commands == [True]
    assert guard.manual_hold and not guard.owned


def test_unconfirmed_fast_stop_is_not_repeated_on_each_lidar_frame():
    _, controller, guard = make_guard()
    guard.tick()
    controller.fail_stop = True
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.stop_on_obstacle()
    for _ in range(5):
        guard.update_sensor('3d', True, True, 'obstacle')
        guard.stop_on_obstacle()
        guard.tick()
    assert controller.commands == [True]
    assert guard.manual_hold


def test_obstacle_events_during_stopped_read_retry_do_not_create_manual_hold():
    clock, controller, guard = make_guard()
    guard.tick()
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.stop_on_obstacle()
    guard.tick()
    controller.status_error = StatusReadTimeout('late reply')
    clock.now += 2.1
    guard.tick()
    assert guard.read_timeout_recovery and guard.chassis is None
    for _ in range(5):
        guard.update_sensor('3d', True, True, 'obstacle')
        assert not guard.stop_on_obstacle()
    assert not guard.manual_hold
    assert controller.commands == [True]
    controller.status_error = None
    refresh_clear(guard)
    guard.tick()
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False]


def test_new_obstacle_immediately_reasserts_stop_during_release_confirmation():
    clock, controller, guard = make_guard()
    guard.tick()
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.stop_on_obstacle()
    guard.tick()
    refresh_clear(guard)
    guard.tick()
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert guard.state == 'releasing'
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.stop_on_obstacle()
    assert controller.commands == [True, False, True]
    assert guard.owned and not guard.manual_hold


@pytest.mark.parametrize('read_finishes', [True, False])
def test_event_stop_socket_bypasses_blocked_read_and_stale_reply(read_finishes):
    """Real production sockets against a loopback chassis; no vehicle commands."""
    from aiohttp import web, WSMsgType
    from aiohttp.test_utils import TestServer
    from agv_base_driver.global_obstacle_guard import create_app

    async def scenario():
        reading, unblock, stopped = asyncio.Event(), asyncio.Event(), asyncio.Event()
        commands, sockets, delays = [], [], []
        soft, should_block = False, False
        triggered_at = 0.0

        async def socket(request):
            nonlocal soft, should_block
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            sockets.append(ws)
            async for message in ws:
                if message.type != WSMsgType.TEXT:
                    continue
                value = message.json()
                if value['cmd'] == 'getAgvStatus':
                    old_soft = soft
                    if should_block:
                        should_block = False
                        reading.set()
                        await unblock.wait()
                    try:
                        await ws.send_json({'cmd': 'agvStatus_result', 'data': {
                            'issoftpause': old_soft, 'emgstop': False,
                            'errorcode': [10003] if old_soft else [],
                            'collisionwarning': False, 'movement': 0,
                            'agvSpeed': {'x': 0, 't': 0}}})
                    except ConnectionResetError:
                        break
                else:
                    assert value['cmd'] == 'softScram'
                    soft = value['data']
                    commands.append(soft)
                    if soft:
                        delays.append((time.monotonic() - triggered_at) * 1000)
                        stopped.set()
                    await ws.send_json({'cmd': 'softScram_result', 'code': 0})
            return ws

        async def until(predicate):
            async with asyncio.timeout(2):
                while not predicate():
                    await asyncio.sleep(.005)

        app = web.Application()
        app.router.add_get('/', socket)
        chassis = TestServer(app)
        await chassis.start_server()
        controller = GuardController(str(chassis.make_url('/')).replace('http:', 'ws:'))
        guard = Coordinator(controller)
        server = TestServer(create_app(guard))
        await server.start_server()
        try:
            await until(lambda: guard.chassis is not None)
            refresh_clear(guard)
            guard.configure(True, {'2d': False, '3d': True})
            should_block = True
            await asyncio.wait_for(reading.wait(), timeout=1)
            triggered_at = time.monotonic()
            # ROS callbacks run on another thread in production.
            await asyncio.to_thread(guard.update_sensor, '3d', True, True, 'obstacle')
            await asyncio.wait_for(stopped.wait(), timeout=.3)
            assert not unblock.is_set()  # Command reached chassis before its read replied.
            await until(lambda: guard.owned)
            for _ in range(3):
                guard.update_sensor('3d', True, True, 'obstacle')
                await asyncio.sleep(.02)
            assert commands == [True]
            if not read_finishes:
                await asyncio.sleep(.5)  # The old read times out, then reconnects.
            unblock.set()
            await until(lambda: guard.state == 'stopped')
            assert not guard.manual_hold
            assert commands == [True]
            print('Loopback radar-to-command: %.2f ms (blocked read finishes=%s)' %
                  (delays[0], read_finishes))
            # Clear recovery still needs a complete second of live clear frames.
            deadline = time.monotonic() + 1.8
            while time.monotonic() < deadline and commands == [True]:
                refresh_clear(guard)
                await asyncio.sleep(.04)
            assert commands == [True, False]
            assert not guard.manual_hold
        finally:
            unblock.set()
            guard.configure(False, {'2d': False, '3d': True})
            await asyncio.sleep(.08)
            await server.close()
            for client in (controller.client, controller.command_client):
                if client is not None:
                    await asyncio.to_thread(client.close)
            for ws in sockets:
                await ws.close()
            await chassis.close()

    asyncio.run(scenario())


@pytest.mark.parametrize('errors', [
    {'errorcode': [60001]}, {'errorcode': '[60001]'},
    {'errorcode': [], 'errcode': '60001'}, {'errorcode': [60001, 10032]},
])
def test_route_clear_notice_does_not_lock_ordinary_monitor_or_mutate_raw_status(errors):
    clock, controller, guard = make_guard()
    original_status = controller.status
    controller.status = lambda **kw: original_status(**kw) | errors
    guard.tick()
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert guard.state == 'clear' and not guard.manual_hold
    assert controller.commands == []
    assert guard.chassis['errorcode'] == errors['errorcode']


def test_route_clear_notice_during_owned_obstacle_stop_still_auto_releases():
    clock, controller, guard = make_guard()
    original_status = controller.status
    def with_notice(**kw):
        status = original_status(**kw)
        status['errorcode'].append(60001)
        return status
    controller.status = with_notice
    guard.update_sensor('3d', True, True, 'obstacle')
    guard.tick()
    guard.tick()
    assert guard.owned and not guard.manual_hold and controller.commands == [True]
    refresh_clear(guard)
    guard.tick()
    clock.now += 1.1
    refresh_clear(guard)
    guard.tick()
    assert controller.commands == [True, False] and not controller.soft
    assert not guard.manual_hold
    guard.tick()
    assert guard.state == 'clear'
    assert guard.chassis['errorcode'] == [60001]


@pytest.mark.parametrize('overrides', [
    {'errorcode': [60001, 10020]}, {'errcode': 10020}, {'errcode': 'unknown fault'},
    {'emgstop': True}, {'collisionwarning': True}, {'issoftpause': True},
])
def test_route_clear_notice_never_hides_other_faults(overrides):
    raw = Controller().status() | {'errorcode': [60001]} | overrides
    before = repr(raw)
    assert not GuardController('').safe(raw)
    assert repr(raw) == before
