"""Alignment must settle before recording S or sending buildMap3d."""
import pytest

from DynamicMapping3D.head_lidar.hardware import HeadHardware, make_workflow
from DynamicMapping3D.head_lidar.config import load, workflow_config
from DynamicMapping3D.head_lidar.tests.test_map_handoff import FakeHardware, Log


class Clock:
    def __init__(self): self.now = 0.0
    def __call__(self): return self.now
    def sleep(self, seconds): self.now += seconds


def ready_status(**changes):
    return dict(dict(statuCode=6, movement=0, agvSpeed=dict(x=0., t=0.),
        errorcode=[], inbuildmap=False), **changes)


def hardware(monkeypatch, status, control=None, timeout=3.):
    from DynamicMapping3D.config import load as base_config
    hw = HeadHardware.__new__(HeadHardware)
    clock = Clock()
    hw.alignment_completion = dict(run_id='this_startup', state='completed',
        alignment_requested=True, rotation_performed=True)
    hw.startup = {'aligned': True, 'alignment_completion': hw.alignment_completion}
    hw.stationary = False
    hw.ws = object()
    hw.cfg = base_config()
    hw.experiment = {'standstill_wait_timeout_s': timeout}
    hw.log = Log()
    hw._status = lambda: status(clock.now)
    hw._standstill_clock, hw._standstill_sleep = clock, clock.sleep
    monkeypatch.setattr('FirstAutoTestV8.table_api.get_control_state',
        lambda *a, **kw: control(clock.now) if control else {'result': -2, 'nav_model': 'FREE'})
    monkeypatch.setattr('socket.socket.connect', lambda *a, **kw: pytest.fail('live network'))
    return hw, clock


def test_logged_coasting_speed_waits_until_continuous_standstill(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(
        movement=1, agvSpeed=dict(x=.005463901907205582, t=0)) if t < .6 else ready_status())
    hw.preflight()
    assert clock.now >= 1.6-1e-9
    assert hw.log.events[-1][0] == 'head_alignment_standstill_confirmed'
    assert hw.log.events[-1][1]['stable_s'] >= 1.0-1e-9


def test_motion_between_good_samples_resets_entire_standstill_window(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(
        agvSpeed=dict(x=0, t=.01)) if .4 <= t < .8 else ready_status())
    hw.preflight()
    assert clock.now >= 1.8-1e-9


def test_active_controller_must_become_idle_before_stable_window(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(),
        lambda t: {'action_exist': t < .6, 'result': -2, 'nav_model': 'FREE'})
    hw.preflight()
    assert clock.now >= 1.6-1e-9


@pytest.mark.parametrize('changes', [
    {'emgstop': True}, {'issoftpause': True}, {'wheellock': True}, {'errorcode': [10040]},
])
def test_real_fault_during_wait_still_aborts_immediately(monkeypatch, changes):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(**changes) if t >= .4 else
        ready_status(movement=1, agvSpeed=dict(x=.005, t=0)))
    with pytest.raises(RuntimeError): hw.preflight()
    assert clock.now < .8
    assert not any(event == 'head_alignment_standstill_confirmed' for event, _ in hw.log.events)


@pytest.mark.parametrize('changes', [{'inbuildmap': True}, {'statuCode': 5}])
def test_existing_mapping_is_never_waited_out_or_restarted(monkeypatch, changes):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(**changes))
    with pytest.raises(RuntimeError, match='已有建图'): hw.preflight()
    assert clock.now == 0


def test_persistent_motion_times_out_without_continuing(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(movement=1), timeout=1.)
    with pytest.raises(TimeoutError, match='未启动建图'): hw.preflight()
    assert clock.now == pytest.approx(1.)
    assert hw.log.events[-1][0] == 'head_alignment_standstill_timeout'


def test_communication_failure_is_not_swallowed_as_motion(monkeypatch):
    def disconnected(t): raise ConnectionError('status disconnected')
    hw, clock = hardware(monkeypatch, disconnected)
    with pytest.raises(ConnectionError): hw.preflight()
    assert clock.now == 0


def test_initial_check_before_alignment_keeps_original_fail_fast_behavior(monkeypatch):
    hw, clock = hardware(monkeypatch, lambda t: ready_status(movement=1))
    hw.startup = None
    with pytest.raises(RuntimeError, match='车辆未停稳'): hw.preflight()
    assert clock.now == 0


@pytest.mark.parametrize('failure', [False, True])
def test_workflow_order_align_wait_record_then_build(tmp_path, monkeypatch, failure):
    cfg = load()
    cfg.update(session=str(tmp_path/'session.json'), log_dir=str(tmp_path/'logs'), compute_backend='python')
    settings = workflow_config(cfg)
    settings['session'] = cfg['session']
    clock = Clock()
    events = []

    class OrderedHardware(FakeHardware):
        def __init__(self):
            super().__init__()
            self.startup = None
            self.after_alignment = False
            self.stationary = False
            self.cfg, self.experiment, self.log = settings, cfg, Log()
            self.ws = object()
            self._standstill_clock, self._standstill_sleep = clock, clock.sleep
        def _status(self):
            return ready_status(movement=1) if failure or clock.now < .6 else ready_status()
        def preflight(self, **kw):
            if self.after_alignment:
                HeadHardware.preflight(self, **kw)
                events.append(('settled', clock.now))
        _safe = HeadHardware._safe
        _require_alignment_completion = HeadHardware._require_alignment_completion
        def stopped(self):
            return self._status()['movement'] == 0 if self.after_alignment else True
        def pre_align(self):
            events.append(('align', clock.now))
            self.alignment_completion = dict(run_id='ordered_startup', state='completed',
                alignment_requested=True, rotation_performed=True)
            self.startup = {'aligned': True, 'alignment_completion': self.alignment_completion}
            self.after_alignment = True
        def current(self):
            if self.after_alignment: events.append(('record_global_S', clock.now))
            return super().current()
        def start_mapping(self, **kw):
            events.append(('build', clock.now))
            # The remainder is covered by the existing map handoff suite.
            raise RuntimeError('test stops at build')

    cfg['standstill_wait_timeout_s'] = 2.
    hw = OrderedHardware()
    wf = make_workflow(hw, settings, Log(), cfg, clock=clock, sleep=clock.sleep)
    with pytest.raises((RuntimeError, TimeoutError)):
        wf.create_map()
    if failure:
        assert [name for name, _ in events] == ['align']
        assert wf.s.global_s is None and wf.s.local_s is None
    else:
        assert [name for name, _ in events] == ['align', 'settled', 'record_global_S', 'build']
        assert events[-1][1] >= 1.6-1e-9
