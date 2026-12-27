"""Only fake transports: bounded acquisition, cache-only control and real samples."""
import copy
import json
import threading
import time
from types import SimpleNamespace

import pytest

from DynamicMapping3D.head_lidar.pose_source import PoseSource, SharedPoseHistory, read_pose
from DynamicMapping3D.head_lidar.reference import PoseHistory
from DynamicMapping3D.head_lidar.config import SIDE_DEFAULTS
from DynamicMapping3D.head_lidar.mapping import HeadMappingController
from FirstAutoTestV8.core.wheel_mapping import WheelContinuity, wheel_config


class Socket:
    def __init__(self, values=None):
        self.values = [1., 2., .3] if values is None else values
        self.sent = []
        self.closed = False

    def send(self, value):
        self.sent.append(json.loads(value))

    def settimeout(self, value):
        self.timeout = value

    def recv(self):
        return json.dumps({'cmd': 'table_reads_result', 'code': 0,
                           'data': [{'address': '100', 'value': self.values}]})

    def close(self, **kwargs):
        self.closed = True


def source(**kwargs):
    return PoseSource('synthetic://no-network', validate=WheelContinuity(wheel_config({})).accept,
                      **kwargs)


def wait_for(predicate, timeout=2):
    deadline = time.monotonic()+timeout
    while not predicate():
        if time.monotonic() > deadline:
            pytest.fail('fake acquisition did not reach the expected state')
        time.sleep(.002)


def test_source_reads_only_table_100_and_uses_own_persistent_connection():
    sock = Socket()
    connects = []
    def connector(url, **kw):
        connects.append(url)
        return sock
    s = source(connector=connector)
    try:
        s.start();s.wait_ready()
        wait_for(lambda: len(s.history()) >= 4)
        assert connects == ['synthetic://no-network']
        assert all(r['command'] == 'get' and r['reads'][0]['address'] == '100' for r in sock.sent)
        assert s.latest()['source'] == 'controller_table_0x100'
        samples = s.history()
        assert all(a['sequence'] < b['sequence'] for a, b in zip(samples, samples[1:]))
        assert all(p['path_m'] == 0 for p in samples)  # Identical stationary coordinates are valid.
    finally:
        s.close()
    assert sock.closed and not s._thread.is_alive()


@pytest.mark.parametrize('values', [[1., 2.], [True, 2., 3.], [1., float('nan'), 0.]])
def test_invalid_table_pose_is_never_published(values):
    with pytest.raises(ValueError):
        read_pose(Socket(values))


def test_cache_reads_do_not_wait_for_blocked_network_or_notification():
    blocked = threading.Event();release = threading.Event();calls = []
    def reader(ws, timeout):
        calls.append(1)
        if len(calls) > 1:
            blocked.set();release.wait(.4)
        return dict(x=0., y=0., yaw=0.)
    s = source(connector=lambda *a, **kw: Socket(), reader=reader)
    try:
        s.start();s.wait_ready()
        assert blocked.wait(1)
        start = time.monotonic()
        snapshots = [s.latest() for _ in range(100)]
        assert time.monotonic()-start < .1
        assert len({p['sequence'] for p in snapshots}) == 1
        # Notification is also outside the cache lock.
        s.on_samples = lambda samples: (blocked.set(), release.wait(.4))
        release.set()
    finally:
        release.set();s.close()


def test_disconnect_reconnect_has_no_stale_success_or_overlapping_requests():
    failed = threading.Event();reconnect = threading.Event();sockets = [];calls = []
    def connector(*args, **kw):
        sock = Socket();sockets.append(sock)
        return sock
    def reader(ws, timeout):
        calls.append(time.monotonic())
        if len(calls) == 2:
            failed.set()
            raise TimeoutError('synthetic timeout')
        if len(sockets) > 1:
            reconnect.wait(.4)
        return dict(x=0., y=0., yaw=0.)
    s = source(connector=connector, reader=reader)
    try:
        s.start();s.wait_ready()
        assert failed.wait(1)
        wait_for(lambda: s._error is not None)
        with pytest.raises(RuntimeError, match='synthetic timeout'):
            s.latest()
        reconnect.set()
        wait_for(lambda: len(sockets) == 2 and s._error is None)
        assert sockets[0].closed and s.latest()['sequence'] >= 2
        assert calls[2]-calls[1] >= .09  # Error path cannot busy-spin.
    finally:
        reconnect.set();s.close()


def test_response_time_is_deducted_from_cycle_and_slow_reads_do_not_stack():
    starts = [];active = [];maximum = []
    def reader(ws, timeout):
        starts.append(time.monotonic());active.append(1);maximum.append(len(active))
        time.sleep(.03)
        active.pop()
        return dict(x=0., y=0., yaw=0.)
    s = source(connector=lambda *a, **kw: Socket(), reader=reader)
    try:
        s.start();s.wait_ready()
        wait_for(lambda: len(starts) >= 5)
    finally:
        s.close()
    assert max(maximum) == 1
    # A 30 ms response must not be followed by another fixed 20 ms sleep.
    assert (starts[-1]-starts[0])/(len(starts)-1) < .045


def test_jump_latches_failure_instead_of_reanchoring_after_reconnect():
    calls = []
    def reader(ws, timeout):
        calls.append(1)
        return dict(x=0. if len(calls) == 1 else 10., y=0., yaw=0.)
    s = source(connector=lambda *a, **kw: Socket(), reader=reader)
    try:
        s.start();s.wait_ready()
        wait_for(lambda: s._fatal is not None)
        with pytest.raises(RuntimeError, match='跳变'):
            s.latest()
        assert len(s.history()) == 1
    finally:
        s.close()


def test_cache_expiry_keeps_original_receive_time_and_buffer_is_bounded():
    now = [1.]
    s = source(connector=lambda *a, **kw: Socket(), clock=lambda: now[0])
    for i in range(300):
        s._samples.append(dict(x=0., y=0., yaw=0., received_at=i*.02, sequence=i))
    assert len(s.history()) == 256
    now[0] = 6.
    assert s.latest()['received_at'] == 5.98
    now[0] = 7.
    with pytest.raises(RuntimeError, match='stale'):
        s.latest()


def test_controller_uses_high_rate_real_history_and_repeats_are_not_new_feedback():
    now = [1.]
    c = HeadMappingController(None, {}, side_config=copy.deepcopy(SIDE_DEFAULTS), clock=lambda: now[0])
    c._use_pose_source = True
    s = source(connector=lambda *a, **kw: Socket(), clock=lambda: now[0])
    for seq in range(1, 6):
        s._samples.append(dict(x=seq*.001, y=0., yaw=0., received_at=.9+seq*.02,
                               sequence=seq, path_m=seq*.001))
    c._pose_source = s
    first = c._pose()
    previous = c.guard.previous
    now[0] = 1.05
    assert c._pose() == first
    assert c.guard.previous is previous
    assert c._last_feedback_received == 1.  # Cache consumption cannot refresh data age.
    assert len(c.side.history.samples) == 5
    assert c.side.history.at(.94, 1.)['sequence'] == 2


def test_production_controller_opens_a_dedicated_pose_connection_and_closes_it(monkeypatch):
    sock = Socket();contexts = []
    monkeypatch.setattr('websocket.create_connection', lambda *a, **kw: sock)
    monkeypatch.setattr('FirstAutoTestV8.workflows.mapping_wheel.WheelMappingController._open', lambda self: None)
    c = HeadMappingController(object(), {'head_front_fusion': {'mode': 'side_guided'}},
        side_config=copy.deepcopy(SIDE_DEFAULTS), scan_url='synthetic://no-network')
    c.fusion_context_writer = contexts.append
    try:
        c._open()
        p = c._pose()
        assert (p['x'], p['y'], p['yaw']) == (1., 2., .3)
        assert p['source'] == 'controller_table_0x100'
        consumed_at = c._last_feedback_received
        wait_for(lambda: len(contexts) >= 4)
        assert c._last_feedback_received == consumed_at
        assert len(contexts[-1]['poses']) >= 4  # Delivery runs at acquisition, not control rate.
        assert c._pose_source.latest()['sequence'] > p['sequence']
    finally:
        c.close_pose_sampling()
    assert sock.closed and not c._pose_source._thread.is_alive()


def test_producer_cannot_refresh_a_blocked_control_loop_heartbeat(monkeypatch):
    c = HeadMappingController(None, {}, side_config=copy.deepcopy(SIDE_DEFAULTS), clock=lambda: 3.)
    c._pose_source = SimpleNamespace(latest=lambda: dict(received_at=3.))
    c._last_feedback_received = 1.
    c._desired_command = (.2, 0.)
    c.command_ws = object()
    sent = []
    monkeypatch.setattr('FirstAutoTestV8.route_control.remoteControl', lambda ws, speed, *a: sent.append(speed))
    stop = SimpleNamespace(wait=lambda period: False)
    c._command_keepalive_loop(stop)
    assert sent == [0.]
    assert c._command_error is not None


def test_nearest_sample_retains_real_yaw_path_and_timestamp():
    h = PoseHistory()
    for i in range(300):
        h.add(dict(x=float(i), y=0., yaw=(-1 if i % 2 else 1)*3.13,
                   received_at=i*.02, path_m=float(i), sequence=i))
    assert len(h.samples) <= 256
    p = h.at(5.973, 1.)
    assert p['sequence'] == 299 and p['x'] == p['path_m'] == 299.
    assert p['received_at'] == 5.98 and p['yaw'] == -3.13


def test_compact_process_context_matches_real_sample_selection():
    import numpy as np
    from DynamicMapping3D.head_lidar.front_fusion import associated_pose
    c = HeadMappingController(None, {'head_front_fusion': {'mode': 'side_guided'}},
                              side_config=copy.deepcopy(SIDE_DEFAULTS))
    contexts = []
    c.fusion_context_writer = contexts.append
    rows = [dict(x=1., y=2., yaw=3.13, received_at=1., path_m=.3, sequence=1,
                 source='controller_table_0x100'),
            dict(x=2., y=3., yaw=-3.13, received_at=1.125, path_m=.6, sequence=2,
                 source='controller_table_0x100')]
    c._publish_pose_context(rows)
    context = contexts[0]
    assert isinstance(context['poses'], np.ndarray) and context['poses'].shape == (2, 6)
    for stamp in (1., 1.0625, 1.08, 1.22, 1.226):
        compact = associated_pose(context, stamp)
        plain = associated_pose({'poses': rows}, stamp)
        assert compact == plain


def shared_reader(history, ready, result):
    ready.wait(5)
    result.put(history.read().tolist())


def test_shared_pose_history_is_visible_after_spawn_and_never_waits_on_contention():
    import multiprocessing
    import numpy as np
    ctx = multiprocessing.get_context('spawn')
    history = SharedPoseHistory(ctx)
    ready = ctx.Event();result = ctx.Queue(1)
    worker = ctx.Process(target=shared_reader, args=(history, ready, result))
    worker.start()
    try:
        rows = np.arange(18, dtype=float).reshape(3, 6)
        assert history.publish(rows)
        history.lock.acquire()
        try:
            assert history.read() is None
            assert history.publish(rows) is False
        finally:
            history.lock.release()
        ready.set()
        assert result.get(timeout=8) == rows.tolist()
        worker.join(timeout=3)
        assert worker.exitcode == 0
    finally:
        if worker.is_alive():worker.terminate();worker.join()
        result.cancel_join_thread();result.close()


def test_process_cache_updates_at_sample_rate_without_queueing_pose_histories():
    import multiprocessing
    import queue
    import numpy as np
    from DynamicMapping3D.head_lidar.capture import ProcessCaptureService
    cap = object.__new__(ProcessCaptureService)
    cap.contexts = queue.Queue(1)
    cap.pose_history = SharedPoseHistory(multiprocessing.get_context('spawn'))
    cap._pose_metadata = None
    for i in range(100):
        cap.update_context(dict(poses=np.array([[i, 0., 0., i*.02, i*.01, i]]),
            issued_at=i*.02, feedback_timeout_s=1., pose_source='controller_table_0x100'))
    assert cap.contexts.qsize() == 1
    assert 'poses' not in cap.contexts.get_nowait()
    assert cap.pose_history.read()[0, 5] == 99


def test_fit_does_not_wait_for_future_pose_context(monkeypatch):
    import queue
    from DynamicMapping3D.head_lidar.capture import _fit_process
    from DynamicMapping3D.head_lidar.config import load, motion_config
    from DynamicMapping3D.head_lidar.tests.test_recording_dashboard import packet
    monkeypatch.setattr('signal.signal', lambda *args: None)
    cfg = load();cfg['compute_backend'] = 'python'
    settings = motion_config(cfg)
    p = packet(1);p['scan_received_at'] = time.monotonic()
    packets = queue.Queue();packets.put(p)
    contexts = queue.Queue()
    class Stop:
        stopped = False
        def is_set(self):return self.stopped
        def wait(self, seconds):pytest.fail('fitter waited for a future pose')
    stop = Stop()
    class Results:
        def __init__(self):self.rows = []
        def put(self, row, **kwargs):self.rows.append(row);stop.stopped = True
    results = Results()
    _fit_process(settings, cfg['side_wall'], 1, packets, results, stop, contexts)
    assert results.rows[0][0] == 'observation'
    assert results.rows[0][1]['front_error'] == 'front_pose_unavailable'
