"""Controller idle never substitutes for the startup code completion signal."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from DynamicMapping3D.head_lidar import startup
from DynamicMapping3D.head_lidar.tests.test_alignment_wait import hardware, ready_status


def completion(run_id='this_run', **changes):
    return dict(dict(run_id=run_id, state='completed', alignment_requested=True,
        rotation_performed=True), **changes)


@pytest.mark.parametrize('method', ['preflight', 'prepare_mapping'])
def test_idle_controller_without_code_signal_cannot_release_mapping(monkeypatch, method):
    hw, clock = hardware(monkeypatch, lambda t: ready_status())
    hw.startup = {'aligned': True}
    hw.alignment_completion = None
    with pytest.raises(RuntimeError, match='完成标志'):
        getattr(hw, method)()
    assert clock.now == 0


def test_inconsistent_completion_record_cannot_release_mapping(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status())
    hw.startup['alignment_completion'] = completion('different_run')
    with pytest.raises(RuntimeError, match='完成标志'): hw.preflight()


@pytest.mark.parametrize('marker', [None, completion('previous_run'),
    completion(state='running'), completion(alignment_requested=False),
    completion(rotation_performed=None)])
def test_invalid_or_stale_signal_is_rejected(marker):
    with pytest.raises(RuntimeError, match='完成标志'):
        startup.require_alignment_completion({'alignment_completion': marker}, 'this_run')


@pytest.mark.parametrize('result_code, marker_kind', [(0, 'valid'), (0, 'missing'),
    (0, 'stale'), (0, 'running'), (7, 'valid')])
def test_parent_requires_zero_exit_and_this_request_completion(tmp_path, monkeypatch, result_code, marker_kind):
    monkeypatch.setattr(startup, 'ROOT', tmp_path)
    monkeypatch.setattr('DynamicMapping3D.head_lidar.compute.preflight', lambda *a: {})
    monkeypatch.setattr(startup.time, 'sleep', lambda *a: None)
    processes, health = [], []

    class Process:
        def __init__(self, args, **kw):
            self.args, self.returncode, self.poll_count = args, None, 0
            request = json.loads(Path(args[args.index('--startup-worker')+1]).read_text())
            self.request_id = request['startup_run_id']
            result = {'centerline': {}}
            if marker_kind != 'missing':
                result['alignment_completion'] = completion(
                    'previous_run' if marker_kind == 'stale' else self.request_id,
                    state='running' if marker_kind == 'running' else 'completed')
            # Even a completed file cannot release the parent while code runs.
            Path(args[args.index('--output')+1]).write_text(json.dumps(result))
            processes.append(self)
        def poll(self):
            self.poll_count += 1
            if self.poll_count >= 2: self.returncode = result_code
            return self.returncode

    monkeypatch.setattr(startup.subprocess, 'Popen', Process)
    cfg = dict(log_dir=str(tmp_path), websocket_url='ws://fake', entry_direction=1)
    call = lambda: startup.prepare(cfg, {}, health=lambda: health.append(processes[0].returncode))
    if result_code:
        with pytest.raises(startup.subprocess.CalledProcessError): call()
    elif marker_kind != 'valid':
        with pytest.raises(RuntimeError, match='完成标志'): call()
    else:
        result = call()
        assert result['alignment_completion']['run_id'] == processes[0].request_id
    assert processes[0].poll_count >= 2
    assert health[0] is None


@pytest.mark.parametrize('rotation_needed, fail_rotation', [(True, False), (False, False), (True, True)])
def test_worker_signals_only_after_rotation_code_returns(tmp_path, monkeypatch, rotation_needed, fail_rotation):
    from FirstAutoTestV8 import main, runtime, config
    from FirstAutoTestV8.control import rotation
    output = tmp_path/'startup.json'
    capture = tmp_path/'scan.json'
    capture.write_text('{}')
    monkeypatch.setattr(config, 'CONFIG', dict(log_dir=str(tmp_path), carriage_model={},
        point20_base={}, first_point_delX=.8, first_point_delY=.55,
        angle_start=-1., increment=.01, range_min=.1, range_max=15.))
    monkeypatch.setattr(runtime, 'carriage_model_diagnostics',
        dict(scan_capture_path=str(capture), front_left=[0., 1.05]))
    monkeypatch.setattr('DynamicMapping3D.head_lidar.compute.preflight', lambda *a: {'backend': 'python'})
    monkeypatch.setattr('DynamicMapping3D.head_lidar.compute.install_startup', lambda *a: None)
    socket = SimpleNamespace(closed=False)
    socket.close = lambda: setattr(socket, 'closed', True)
    monkeypatch.setattr('websocket.create_connection', lambda *a, **kw: socket)
    monkeypatch.setattr('socket.socket.connect', lambda *a, **kw: pytest.fail('live network'))
    monkeypatch.setattr(main, 'ensure_fork_lowered_before_scan', lambda *a: None)
    monkeypatch.setattr(main, 'read_car_pose_from_ws', lambda *a, **kw: dict(x=0., y=0., yaw=0.))
    monkeypatch.setattr(main, 'scan_carriage', lambda *a: SimpleNamespace(carriage_angle=.1,
        carriage_width=2.1, carriage_length=4.2, point_20=(0., 0., 0.), scan_pose=(0., 0., 0.)))
    monkeypatch.setattr(main, '_parallel_mapping_yaw', lambda *a: .1 if rotation_needed else 0.)
    monkeypatch.setattr(main, '_mapping_drive_url', lambda *a: 'ws://fake-drive')
    monkeypatch.setattr('DynamicMapping3D.head_lidar.pose_source.read_pose', lambda *a: dict(x=0., y=0., yaw=0.))
    # Idle is true for the entire operation, including while rotation code runs.
    monkeypatch.setattr('FirstAutoTestV8.table_api.get_agv_status', lambda *a, **kw: ready_status())
    calls = []
    def rotate(*a, **kw):
        assert not output.exists()
        assert kw['_services'].get_status(socket)['movement'] == 0
        calls.append('rotation_code_running')
        if fail_rotation: raise RuntimeError('rotation failed')
        calls.append('steering_return_and_code_finished')
        assert not output.exists()
    monkeypatch.setattr(rotation, 'rotate_in_place_to_yaw', rotate)
    request = tmp_path/'request.json'
    request.write_text(json.dumps(dict(log_dir=str(tmp_path), websocket_url='ws://fake',
        compute_backend='python', mapping_config={}, entry_direction=1, align=True,
        startup_run_id='this_worker_run')))
    if fail_rotation:
        with pytest.raises(RuntimeError, match='rotation failed'): startup.worker(request, output)
        assert 'alignment_completion' not in json.loads(output.read_text())
    else:
        startup.worker(request, output)
        result = json.loads(output.read_text())
        flag = startup.require_alignment_completion(result, 'this_worker_run')
        assert flag['rotation_performed'] == rotation_needed
        assert calls == (['rotation_code_running', 'steering_return_and_code_finished'] if rotation_needed else [])
    assert socket.closed


def test_hardware_logs_completion_before_allowing_preflight(tmp_path, monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status())
    hw.cfg['pre_align'] = True
    hw.mapping_config = {}
    signal = completion('new_startup')
    monkeypatch.setattr(startup, 'prepare', lambda *a, **kw: dict(alignment_completion=signal))
    hw.pre_align()
    assert hw.alignment_completion == signal
    assert hw.log.events[0] == ('head_alignment_code_completed', signal)
    hw.preflight()
    assert clock.now >= 1.0-1e-9
