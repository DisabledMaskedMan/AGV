"""Real handoff orchestration with fake transports; never connects to the AGV."""
import copy
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from DynamicMapping3D.head_lidar.rigid_transform import (
    pose_matrix, matrix_pose, rigid_inverse, frame_relation,
    require_relation, global_initialization,
)
from DynamicMapping3D.head_lidar.map_handoff import MapHandoff
from DynamicMapping3D.head_lidar.map_session import Session
from DynamicMapping3D.head_lidar.tests.test_map_handoff import make_case, Clock


def ready(tmp_path):
    flow, _, _, cfg = make_case(tmp_path)
    flow.create_map()
    flow.switch_map()
    return flow, cfg


class Device(MapHandoff):
    def __init__(self, flow):
        self.s, self.cfg, self.log = flow.s, flow.cfg, flow.log
        self.mapping_config = {'map_switch_timeout_s': .8}
        clock = Clock()
        self._handoff_clock, self._handoff_sleep = clock, clock.sleep
        self.name = self.s.local_map
        self.value = (5., -3., .8, -.17, .23, -math.pi+.01)
        self.moving, self.wheel_moved, self.available = False, False, True
        self.mode = '3d'
        self.reads, self.ready_after = 0, 2
        self.calls, self.init_error, self.switch_error = [], None, None
        self.move_on_switch, self.wrong_ready_map = False, False
        self.life = SimpleNamespace(context=SimpleNamespace(current_map_name=self.name))
        self.client = SimpleNamespace(get_all_maps=lambda: [self.s.global_map] if self.available else [],
            switch_map_fast=self.switch, init_position=self.init)

    def stopped(self): return not self.moving

    def current(self):
        name = self.name
        if name == self.s.global_map:
            self.reads += 1
            if self.reads <= self.ready_after or self.wrong_ready_map: name = 'starting'
        return dict(name=name, localization_dimension=self.mode, pose6d=self.value)

    def _pose_guard(self):
        from DynamicMapping3D.head_lidar.map_handoff import _boot_id
        return dict(pose=[.2 if self.wheel_moved else 0., 0., 0.], boot_id=_boot_id(),
                    source='controller_table_0x100',frame=dict(epoch=0,map_name=self.name))

    def switch(self, name, initial):
        self.calls.append(('switch', name, initial))
        if self.switch_error: raise self.switch_error
        self.name = name
        if self.move_on_switch: self.moving = True

    def init(self, name, initial):
        assert self.reads > self.ready_after
        self.calls.append(('init', name, initial))
        if self.init_error: raise self.init_error
        return {'cmd': 'initPos3d_result', 'code': 0, 'data': None}

    def initialization_feedback(self):
        raise ConnectionError('no feedback')


def test_arbitrary_exit_pose_uses_current_five_and_global_start_z(tmp_path):
    flow, cfg = ready(tmp_path)
    original_s, original_e = flow.s.local_s, flow.s.local_e
    device = flow.hw = Device(flow)
    local = device.value
    g = pose_matrix(flow.s.global_s_3d)
    l = pose_matrix(original_s)
    expected = g @ np.linalg.inv(l) @ pose_matrix(local)
    flow.restore_global()
    record = flow.s.head_mapping['global_initialization']
    sent = record['initial_pose6d']
    assert np.allclose(sent[:2], expected[:2, 3])
    assert sent[2] == flow.s.global_s_3d[2]
    assert sent[2] != pytest.approx(expected[2, 3])
    expected_rotation = Rotation.from_matrix(expected[:3, :3])
    assert np.allclose(Rotation.from_euler('xyz', sent[3:]).as_matrix(), expected_rotation.as_matrix())
    assert record['local_pose6d'] == list(local)
    assert flow.s.local_s == original_s and flow.s.local_e == original_e
    assert flow.s.phase == 'GLOBAL_RESTORED'
    assert record['command_accepted'] and record['quality_evaluated'] is False
    assert device.calls == [('switch', flow.s.global_map, tuple(sent)),
                            ('init', flow.s.global_map, tuple(sent))]
    assert flow.s.head_mapping['global_initialization_feedback']['available'] is False
    assert any('暂无反馈' in s for s in flow.log.messages)
    loaded = Session.load(cfg['session'])
    assert loaded.head_mapping['global_initialization'] == record
    with pytest.raises(ValueError): flow.restore_global()
    assert len(device.calls) == 2


@pytest.mark.parametrize('error', [RuntimeError('API rejected'), TimeoutError('lost ACK')])
def test_interface_error_preserves_intent_and_does_not_retry(tmp_path, error):
    flow, cfg = ready(tmp_path)
    device = flow.hw = Device(flow)
    device.init_error = error
    with pytest.raises(type(error), match=str(error)): flow.restore_global()
    record = Session.load(cfg['session']).head_mapping['global_initialization']
    assert record['command_accepted'] is False
    assert flow.s.phase == 'RESTORING_GLOBAL'
    with pytest.raises(ValueError): flow.restore_global()
    assert len(device.calls) == 2


@pytest.mark.parametrize('case', ['moving','wrong_map','missing_pose','missing_global_map',
                                  'wheel_moved_on_switch','not_ready','wrong_mode'])
def test_invalid_state_never_sends_init(tmp_path, case):
    flow, _ = ready(tmp_path)
    device = flow.hw = Device(flow)
    if case == 'moving': device.moving = True
    elif case == 'wrong_map': device.name = 'different_local'
    elif case == 'missing_pose': device.value = None
    elif case == 'missing_global_map': device.available = False
    elif case == 'wheel_moved_on_switch': device.move_on_switch = True
    elif case == 'not_ready': device.wrong_ready_map = True
    elif case == 'wrong_mode': device.mode = '2d'
    with pytest.raises((ValueError, RuntimeError, TypeError, TimeoutError)):
        flow.restore_global()
    assert not any(c[0] == 'init' for c in device.calls)


def test_old_session_cannot_acquire_a_transform_by_loading_or_saving(tmp_path):
    flow, cfg = ready(tmp_path)
    flow.s.head_mapping['version'] = 1
    del flow.s.head_mapping['rigid_frame_relation']
    flow.save()
    old = Session.load(cfg['session'])
    with pytest.raises(ValueError, match='旧会话'): require_relation(old)
    flow.hw = Device(flow)
    with pytest.raises(ValueError, match='旧会话'): flow.restore_global()
    assert not flow.hw.calls


def test_2d_global_start_is_rejected_before_alignment_or_mapping(tmp_path):
    flow, hw, _, _ = make_case(tmp_path)
    hw.mode = '2d'
    with pytest.raises(RuntimeError, match='三维定位'): flow.create_map()
    assert not hw.calls and flow.s.phase == 'NEW'


@pytest.mark.parametrize('field', ['global_map','local_map','batch_id','global_S_6d','convention'])
def test_cross_batch_or_changed_anchor_is_rejected(tmp_path, field):
    flow, cfg = ready(tmp_path)
    value = flow.s.head_mapping['rigid_frame_relation']
    value[field] = [1]*6 if field=='global_S_6d' else 'changed'
    flow.s.save(cfg['session'])
    with pytest.raises(ValueError): Session.load(cfg['session'])


def test_transform_is_independent_of_E_and_preserves_anchor(tmp_path):
    flow, _ = ready(tmp_path)
    before = copy.deepcopy(require_relation(flow.s))
    local, raw, initial = global_initialization(flow.s, flow.s.local_s)
    assert np.allclose(pose_matrix(raw), pose_matrix(flow.s.global_s_3d))
    flow.s.local_e = (100., 200., -5., .2, -.3, 2.)
    assert frame_relation(flow.s) == before
    assert before['independently_verified'] is False


@pytest.mark.parametrize('pitch', [0., .7, -1.1, math.pi/2, -math.pi/2])
def test_rotation_convention_and_singularities_against_scipy(pitch):
    value = (2., -8., 4., .3, pitch, math.pi+.02)
    m = pose_matrix(value)
    assert np.allclose(m[:3, :3], Rotation.from_euler('xyz', value[3:]).as_matrix())
    assert np.allclose(pose_matrix(matrix_pose(m)), m)


def test_random_noncommuting_transform_round_trips_against_independent_oracle():
    rng = np.random.default_rng(97)
    for _ in range(100):
        g, l, p = map(tuple, rng.normal(size=(3, 6)))
        def oracle(v):
            result = np.eye(4)
            result[:3, :3] = Rotation.from_euler('xyz', v[3:]).as_matrix()
            result[:3, 3] = v[:3]
            return result
        t = pose_matrix(g) @ rigid_inverse(pose_matrix(l))
        got = t @ pose_matrix(p)
        assert np.allclose(got, oracle(g) @ np.linalg.inv(oracle(l)) @ oracle(p))
        assert np.allclose(rigid_inverse(t) @ got, pose_matrix(p))
        assert np.allclose(pose_matrix(matrix_pose(got)), got)


def test_formal_entry_dispatches_without_experiments_package(tmp_path, monkeypatch):
    import DynamicMapping3D.main as entry
    from DynamicMapping3D.head_lidar import main as head
    calls = []
    monkeypatch.setattr(head, 'main', lambda args, **kw: calls.append((args, kw)) or 19)
    assert entry.main(['--profile', 'head-lidar', '--stage', 'status']) == 19
    assert calls[0][0] == ['--stage', 'status']


def test_formal_worker_dispatch_uses_integrated_code(monkeypatch):
    from DynamicMapping3D.main import main
    from DynamicMapping3D.head_lidar import startup
    calls = []
    monkeypatch.setattr(startup, 'worker', lambda *args: calls.append(args))
    assert main(['--profile','head-lidar','--startup-worker','request.json','--output','result.json']) == 0
    assert calls == [('request.json','result.json')]


def test_global_feedback_deviation_is_observation_only(tmp_path):
    flow, _ = ready(tmp_path)
    device = flow.hw = Device(flow)
    device.initialization_feedback = lambda **kwargs: dict(available=True, pose_probability=0.,
        pose6d=[100.,200.,-20.,1.,-1.,3.])
    flow.restore_global()
    assert flow.s.phase == 'GLOBAL_RESTORED'
    feedback = flow.s.head_mapping['global_initialization_feedback']
    assert feedback['pose_probability'] == 0.
    assert flow.s.head_mapping['global_initialization']['quality_evaluated'] is False


def test_recursive_bundle_keeps_runtime_and_excludes_head_sessions(tmp_path):
    from DynamicMapping3D.deploy import build
    from DynamicMapping3D.remote_installer import validate_bundle
    folder = tmp_path/'DynamicMapping3D'
    fixtures = {'main.py':'x=1', 'head_lidar/map_handoff.py':'x=2',
                'head_lidar/native/CMakeLists.txt':'cmake_minimum_required(VERSION 3.0)',
                'head_lidar/_native.cpython-312-aarch64-linux-gnu.so':'binary',
                'head_lidar/dashboard/app.js':'const x=1;',
                'head_lidar/runs/session.py':'secret=1',
                'head_lidar/settings.json':'{}', 'token.txt':'secret'}
    for name, value in fixtures.items():
        path=folder/name;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(value)
    archive, manifest = build(folder)
    _, data = validate_bundle(archive)
    assert set(data) == {'DynamicMapping3D/'+k for k in fixtures
                        if 'runs' not in k and 'settings.json' not in k and k != 'token.txt'}


@pytest.mark.parametrize('stage', ['run-six','return-start','delete-map','full'])
def test_head_profile_cannot_dispatch_unrequested_work(tmp_path, stage):
    flow, _ = ready(tmp_path)
    with pytest.raises(ValueError): flow.execute(stage)
