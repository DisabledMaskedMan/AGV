"""Public API and cleanup checks with simulated devices only."""
import builtins
from pathlib import Path
import pytest

from DynamicMapping3D import api
from DynamicMapping3D.head_lidar.tests.test_global_handoff import ready, Device


def restored(tmp_path):
    flow, cfg = ready(tmp_path)
    dev = flow.hw = Device(flow)
    flow.restore_global()
    dev.present = {'3d': True, 'projection': True}
    dev.client.get_all_maps = lambda: ([flow.s.global_map] +
                                      ([flow.s.local_map] if dev.present['3d'] else []))
    dev.client.get_projection_maps = lambda: [flow.s.local_map] if dev.present['projection'] else []
    def delete(name):
        dev.calls.append(('delete', name))
        dev.present = {'3d': False, 'projection': False}
        return {'code': 0}
    dev.client.delete_map = delete
    return flow, dev, cfg


@pytest.mark.parametrize('fault', ['confirmation', 'local', 'moving', '2d', 'ownership', 'ack'])
def test_cleanup_guards_never_delete(tmp_path, fault):
    flow, dev, cfg = restored(tmp_path)
    confirm = True
    if fault == 'confirmation': confirm = False
    elif fault == 'local': dev.name = flow.s.local_map
    elif fault == 'moving': dev.moving = True
    elif fault == '2d': dev.mode = '2d'
    elif fault == 'ownership': flow.s.local_map = 'another_batch'
    elif fault == 'ack': flow.s.head_mapping['global_initialization']['command_accepted'] = False
    with pytest.raises((ValueError, RuntimeError)):
        flow.cleanup_local_map(global_localization_confirmed=confirm)
    assert not any(call[0] == 'delete' for call in dev.calls)


def test_cleanup_is_idempotent_and_does_not_reinitialize(tmp_path):
    flow, dev, cfg = restored(tmp_path)
    before = list(dev.calls)
    flow.cleanup_local_map(global_localization_confirmed=True)
    flow.cleanup_local_map(global_localization_confirmed=True)
    assert dev.calls == before + [('delete', flow.s.local_map)]
    assert flow.s.phase == 'COMPLETED'
    assert Path(cfg['session']).is_file()


def test_projection_remaining_requires_separate_cleanup_retry(tmp_path):
    flow, dev, cfg = restored(tmp_path)
    def partial(name):
        dev.calls.append(('delete', name))
        dev.present['3d'] = False
        return {'code': 0}
    dev.client.delete_map = partial
    before = list(dev.calls)
    with pytest.raises(RuntimeError, match='二维投影'):
        flow.cleanup_local_map(global_localization_confirmed=True)
    assert flow.s.head_mapping['cleanup']['state'] == 'failed'
    def finish(name):
        dev.calls.append(('delete', name))
        dev.present['projection'] = False
        return {'code': 0}
    dev.client.delete_map = finish
    flow.cleanup_local_map(global_localization_confirmed=True)
    assert dev.calls == before + [('delete', flow.s.local_map)] * 2


def test_lost_delete_ack_queries_once_and_does_not_resend(tmp_path):
    flow, dev, cfg = restored(tmp_path)
    def lost(name):
        dev.calls.append(('delete', name))
        dev.present = {'3d': False, 'projection': False}
        raise TimeoutError('lost ACK')
    dev.client.delete_map = lost
    flow.cleanup_local_map(global_localization_confirmed=True)
    assert flow.s.head_mapping['cleanup']['state'] == 'completed'
    assert sum(call[0] == 'delete' for call in dev.calls) == 1


def test_public_functions_share_runner_and_create_unique_sessions(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(builtins, 'input', lambda *a: pytest.fail('API requested input'))
    def run(cfg, stage, **kwargs):
        calls.append((dict(cfg), stage, kwargs))
        return api.MappingResult('batch', cfg['session'], kwargs['config_path'], 'global', 'local',
                                 'LOCALIZED', stage, True, None, False, False)
    monkeypatch.setattr(api, 'run_operation', run)
    a = api.create_local_map(runs_dir=tmp_path)
    b = api.create_local_map(runs_dir=tmp_path)
    assert a.session_path != b.session_path
    assert all(call[0]['local_plan_mode'] == 'saved_map_scan' for call in calls)
    assert calls[0][2]['switch_after_save'] is True
    assert 'confirm' not in calls[0][2] and 'viewer' not in calls[0][2]
    api.restore_global(a)
    api.cleanup_local_map(a, global_localization_confirmed=True)
    assert [c[1] for c in calls] == ['create-map', 'create-map', 'restore-global', 'delete-map']
    assert calls[2][0]['session'] == a.session_path
    assert calls[2][2]['expected_batch_id'] == 'batch'
    assert calls[3][2]['global_localization_confirmed'] is True


def test_controller_lock_is_observable_without_connecting(tmp_path, monkeypatch):
    from DynamicMapping3D import locking
    monkeypatch.setattr(locking.tempfile, 'gettempdir', lambda: str(tmp_path))
    endpoint = 'ws://example.invalid:6060'
    assert not locking.controller_lock_held(endpoint)
    with locking.RunLock(endpoint):
        assert locking.controller_lock_held(endpoint)
    assert not locking.controller_lock_held(endpoint)


def test_old_viewer_is_rejected_and_lock_aware_viewer_suspended(tmp_path, monkeypatch):
    import io
    import json
    from DynamicMapping3D.head_lidar import dashboard_server as dash
    process = tmp_path/'123'
    process.mkdir()
    (process/'cmdline').write_bytes(b'\0'.join([b'python', b'-m', b'DynamicMapping3D.head_lidar.dashboard_server', b'--port', b'18766', b'']))
    identity = {'service': dash.IDENTITY}
    monkeypatch.setattr(dash, 'urlopen', lambda *a, **kw: io.BytesIO(json.dumps(identity).encode()))
    suspended = []
    monkeypatch.setattr(dash, 'suspend_observer', suspended.append)
    with pytest.raises(RuntimeError, match='作业锁'):
        dash.suspend_active_viewers(tmp_path)
    identity['controller_lock_aware'] = True
    dash.suspend_active_viewers(tmp_path)
    assert suspended == [18766]


def test_service_closes_owned_resources_after_failure(tmp_path, monkeypatch):
    from DynamicMapping3D.head_lidar import service
    from DynamicMapping3D.head_lidar.config import load
    import DynamicMapping3D.head_lidar.hardware as module
    import DynamicMapping3D.locking as locking
    from DynamicMapping3D.head_lidar.tests.test_map_handoff import Clock, FakeHardware
    monkeypatch.setattr(locking.tempfile, 'gettempdir', lambda: str(tmp_path))
    cfg = load()
    cfg.update(session=str(tmp_path/'trip'/'session.json'), log_dir=str(tmp_path/'logs'),
               compute_backend='python')
    original = module.make_workflow
    clock = Clock()
    def make(*args, **kwargs):
        kwargs.update(clock=clock, sleep=clock.sleep)
        return original(*args, **kwargs)
    monkeypatch.setattr(module, 'make_workflow', make)
    devices = []
    def factory(*args, **kwargs):
        dev = FakeHardware()
        dev.close = lambda: dev.calls.append('close')
        def fail(): raise RuntimeError('alignment failed')
        dev.pre_align = fail
        devices.append(dev)
        return dev
    with pytest.raises(service.MappingOperationError) as caught:
        service.run_operation(cfg, 'create-map', hardware_factory=factory)
    assert caught.value.stage == 'create-map'
    assert caught.value.session_path == cfg['session']
    assert devices[0].calls[-1] == 'close'
    assert not locking.controller_lock_held(cfg['websocket_url'])


def test_hardware_constructor_closes_connection_on_failure(monkeypatch):
    from DynamicMapping3D import adapters
    from DynamicMapping3D.head_lidar.hardware import HeadHardware
    closed = []
    class Raw:
        def close(self): closed.append(True)
    def broken(self, *args, **kwargs):
        self._raw = Raw()
        raise RuntimeError('initialization failed')
    monkeypatch.setattr(adapters.Hardware, '__init__', broken)
    with pytest.raises(RuntimeError, match='initialization failed'):
        HeadHardware({}, None, experiment={'compute_backend': 'python'})
    assert closed == [True]
