"""Six-box turns with the real gateway, SDK and rotation wrapper, fake hardware."""
import asyncio
from types import SimpleNamespace

import pytest
from aiohttp.test_utils import TestClient, TestServer
from agv_base_driver.obstacle_control import ObstacleClient
from mid360_dashboard.obstacle_control import ControlError
from mid360_dashboard.server import make_app
from test_loading_gate import LiveBackend, MinimumDynamic, async_test, spec

HEADS = ['suspended143', 'suspended110']
LOADED = 'turnaround_loaded'
EMPTY = 'turnaround_before_pickup'


class Backend(LiveBackend):
    async def set_detector(self, name, on):
        await super().set_detector(name, on)
        self.guard['sensors'][name]['obstacle'] = False

    async def configure_guard(self, armed, selected, *, route_resume=False):
        assert route_resume or not armed
        await super().configure_guard(armed, selected)


def options(cargo=True):
    return dict(channels=HEADS + (['cargo'] if cargo else []), batch_suspended=True,
                batch_cargo=cargo, start_enabled=False)


@async_test
@pytest.mark.parametrize('cargo', [True, False])
async def test_eleven_turns(cargo):
    b = Backend()
    c = b.control(dynamic_factory=MinimumDynamic)
    owner = object()
    await c.open(owner, dict(mode='six_box_loading', **options(cargo)))
    expected = dict(suspended143=True, suspended110=True, **{'3d': cargo})
    turns = []
    for box in range(1, 7):
        for phase in ([EMPTY, LOADED] if box > 1 else [LOADED]):
            cmd = dict(command='turn_detection', box=box, phase=phase)
            assert b.detectors == expected
            await c.command(owner, dict(cmd, turning=True))
            assert not any(b.detectors.values()) and not b.guard['armed']
            with pytest.raises(ControlError):
                await c.prepare_loading(owner, spec(box))
            await c.command(owner, dict(cmd, turning=False))
            assert b.detectors == expected and b.guard['armed']
            turns.append((box, phase))
        dynamic = cargo and box == 2
        await c.prepare_loading(owner, dict(spec(box), channels=options(cargo)['channels']
                                if dynamic or box == 1 else HEADS, defer_dynamic=dynamic))
        if dynamic:
            await c.warm_loading(owner, dict(generation=box))
            await c.session['roi_warm_job']
            await c.switch_loading(owner, dict(generation=box, enabled=True, channels=['cargo']))
        names = options(cargo)['channels'] if box == 1 else HEADS
        await c.switch_loading(owner, dict(generation=box, enabled=False, channels=names))
        if dynamic:
            await c.hold_loading_minimum(owner, box)
        await c.switch_loading(owner, dict(generation=box, enabled=True, channels=names))
        if dynamic:
            await c.switch_loading(owner, dict(generation=box, enabled=False, channels=['cargo']))
        await c.end_task(owner)
    assert len(turns) == 11 and not b.stops
    await c.finish(owner)
    assert not any(b.detectors.values())


@async_test
@pytest.mark.parametrize('fault', ['moving', 'web', 'wrong_box', 'pickup', 'restore', 'off', 'obstacle'])
async def test_unsafe_transition(fault):
    b = Backend()
    c = b.control()
    o = object()
    await c.open(o, dict(mode='six_box_loading', **options()))
    cmd = dict(command='turn_detection', box=1, phase=LOADED, turning=True)
    if fault == 'obstacle':
        b.guard['sensors']['3d']['obstacle'] = True
    if fault == 'moving':
        async def moving():
            raise ControlError('moving')
        c.stationary = moving
    if fault == 'pickup':
        await c.external_pickup(o, True)
    if fault == 'wrong_box':
        cmd['box'] = 2
    if fault in ('web', 'restore'):
        await c.command(o, cmd)
        cmd['turning'] = False
    if fault == 'web':
        c.web_change(channels=['cargo'], shutdown=True)
    if fault in ('restore', 'off'):
        b.fail_detector = 'suspended110'
    with pytest.raises((ControlError, RuntimeError)):
        await c.command(o, cmd)
    if fault in ('restore', 'off'):
        assert b.stops and c.session['aborted']
    elif fault == 'web':
        assert not any(b.detectors.values())
    else:
        assert all(b.detectors.values())


@async_test
@pytest.mark.parametrize('fault', ['none', 'laser', 'rotation', 'stale'])
async def test_turn_socket_and_vehicle(monkeypatch, fault):
    from FirstAutoTestV8.control.door_loading import DoorLoadingSafety
    from FirstAutoTestV8.core.loading_safety import LoadingSafetyConfig, LoadingSafetyError
    from FirstAutoTestV8.workflows import turnaround as t
    b = Backend()
    offline = 'http://127.0.0.1:1'
    app = make_app(control_factory=lambda **kw: b.control(), guard_url=offline,
                   lidar_url=offline, scan_url=offline, suspended143_url=offline, suspended110_url=offline)
    client = TestClient(TestServer(app))
    await client.start_server()
    sdk = ObstacleClient(str(client.make_url('/api/obstacle-control/ws')).replace('http:', 'ws:'),
                         timeout=8, mode='six_box_loading')
    steps = []
    def verify(area):
        assert area == 0
        steps.append('laser')
        if fault == 'laser':
            raise LoadingSafetyError('laser')
    def rotate(ws, *, turn_check, **kw):
        assert not any(b.detectors.values())
        steps.append('turn')
        turn_check()
        if fault == 'rotation':
            raise RuntimeError('injected')
        if fault == 'stale':
            with safety.session._lock:
                safety.session._received -= 4
            turn_check()
        return dict(state='DONE')
    monkeypatch.setattr(t, 'rotate_in_place_to_yaw', rotate)
    monkeypatch.setattr(t, '_wait_for_turnaround_stop', lambda *a, **kw: None)
    safety = None
    def batch():
        nonlocal safety
        safety = DoorLoadingSafety(None, LoadingSafetyConfig(True, True), 'local', sdk,
            door_zone=object(), parked=lambda ws: steps.append('parked'),
            status_reader=lambda ws: dict(statuCode=6, pos=dict(mapname='local'), movement=0,
                                           issoftpause=False, emgstop=False, errorcode=[]))
        laser = SimpleNamespace(verify=verify, selection=0)
        try:
            t._rotate_impl(None, None, None, 1, LOADED, strict=True,
                           turn_window=lambda box, phase: safety.turn_window(laser, box, phase))
        finally:
            assert all(b.detectors.values())
            safety.finish()
    try:
        if fault == 'none':
            await asyncio.to_thread(batch)
        else:
            with pytest.raises(RuntimeError, match={'laser':'laser','rotation':'injected','stale':'Loading safety'}[fault]):
                await asyncio.to_thread(batch)
        assert ('turn' in steps) == (fault != 'laser')
        assert steps[0] == 'parked'
        if fault != 'laser':
            assert steps[-2:] == ['parked','laser']
    finally:
        if safety and not safety.closed:
            await asyncio.to_thread(safety.session.close)
        await client.close()

def test_lost_turn_confirmation_still_sends_zero_speed():
    from FirstAutoTestV8.control.rotation import RotationServices, _rotate_in_place_1202
    from FirstAutoTestV8.core.loading_safety import LoadingSafetyError
    sent = []
    closed = []
    drive = SimpleNamespace(close=lambda: closed.append(True))
    services = RotationServices(
        connect=lambda *a, **k: drive, send=lambda ws, x, wheel, t: sent.append((x, t)),
        get_status=lambda ws: dict(movement=0, errorcode=[]),
        feedback_pose=lambda *a: dict(x=0., y=0., yaw=0.),
        wait_idle=lambda *a, **k: None, read_steering=lambda *a, **k: 1.57)
    def check():
        if sent:
            raise LoadingSafetyError('lost turn confirmation')
    with pytest.raises(LoadingSafetyError, match='lost turn confirmation'):
        _rotate_in_place_1202(None, angle=180., announce_voice=False, _services=services,
                              turn_check=check, fast_turn=False, steering_angle=1.57)
    assert len(sent) >= 4 and sent[-3:] == [(0., 0.)]*3 and closed == [True]
    assert all(x == 0 for x, t in sent)
