"""Read-only TABLE 0x100 acquisition on its own connection and worker.

Consumers only copy bounded memory; neither latest() nor history() performs I/O.
Receive timestamps describe host reception, not the controller's sensor clock.
"""
from collections import deque
import math
import threading
import time


def read_pose(ws, timeout=.3):
    from FirstAutoTestV8.transport.table_client import TableClient
    values = TableClient(ws, timeout=timeout).read('100', 12, 'float')
    if (not isinstance(values, (list, tuple)) or len(values) != 3
            or any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in values)):
        raise ValueError('TABLE 0x100 must contain three finite x/y/yaw values')
    return dict(zip(('x', 'y', 'yaw'), map(float, values)))


def read_controller_pose(ws, timeout=.3):
    return dict(read_pose(ws, timeout), received_at=time.monotonic(),
                source='controller_table_0x100')


class PoseContinuity:
    """Bounded controller-pose changes within one coordinate phase."""
    def __init__(self, config):
        self.config, self.previous = config, None

    def accept(self, pose):
        if not all(math.isfinite(pose[k]) for k in ('x','y','yaw','received_at')):
            raise ValueError('控制器融合位姿包含非有限值')
        if self.previous is not None:
            dt=pose['received_at']-self.previous['received_at']
            if dt<=0 or dt>self.config['feedback_timeout_s']:
                raise RuntimeError('控制器融合位姿反馈过期或时间异常')
            step=math.hypot(pose['x']-self.previous['x'],pose['y']-self.previous['y'])
            if step>self.config['odom_jump_margin_m']+self.config['odom_max_speed_m_s']*dt:
                raise RuntimeError('控制器融合位姿跳变，禁止自动重建基准')
            delta=pose['yaw']-self.previous['yaw']
            if abs(math.atan2(math.sin(delta),math.cos(delta)))>.15+self.config['odom_max_yaw_rate_rad_s']*dt:
                raise RuntimeError('控制器融合航向跳变，禁止自动重建基准')
        self.previous=dict(pose)
        return pose


class SharedPoseHistory:
    """Bounded private IPC cache; neither producer nor fitter waits for a lock.

    RawArray storage is shared by multiprocessing spawn, with no extra worker,
    file, or per-sample queue serialization. Locks cover only a small memory copy.
    """

    def __init__(self, context):
        self.data = context.RawArray('d', 256*6)
        self.count = context.RawValue('i', 0)
        self.lock = context.Lock()

    def publish(self, samples):
        import numpy as np
        if not self.lock.acquire(False):
            return False
        try:
            recent = samples[-256:]
            target = np.frombuffer(self.data, dtype=np.float64).reshape(256, 6)
            target[:len(recent)] = recent
            self.count.value = len(recent)
            return True
        finally:
            self.lock.release()

    def read(self):
        import numpy as np
        if not self.lock.acquire(False):
            return None
        try:
            return np.frombuffer(self.data, dtype=np.float64).reshape(256, 6)[:self.count.value].copy()
        finally:
            self.lock.release()


class PoseSource:
    """One in-flight read, at most 50 Hz, no request or history backlog."""

    def __init__(self, url, *, validate, on_samples=None, hz=50., timeout=.3,
                 max_age=1., connector=None, reader=read_pose, clock=time.monotonic):
        if (not math.isfinite(hz) or not 0 < hz <= 50
                or not math.isfinite(timeout) or not 0 < timeout <= .5
                or not math.isfinite(max_age) or max_age <= 0):
            raise ValueError('invalid pose acquisition timing')
        if connector is None:
            import websocket
            connector = websocket.create_connection
        self.url, self.hz, self.timeout, self.max_age = url, hz, timeout, max_age
        self.validate, self.on_samples = validate, on_samples
        self.connector, self.reader, self.clock = connector, reader, clock
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._samples = deque(maxlen=256)
        self._error = None
        self._fatal = None
        self._thread = None
        self._socket = None

    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name='head-pose-0x100', daemon=True)
        self._thread.start()

    def wait_ready(self, timeout=.5):
        """Preparation only, while stopped and before entering the motion loop."""
        if not self._ready.wait(timeout):
            raise TimeoutError('waiting for the first TABLE 0x100 sample')
        return self.latest()

    def latest(self):
        with self._lock:
            error = self._fatal or self._error
            sample = dict(self._samples[-1]) if self._samples else None
        return self._checked(sample, error)

    def snapshot(self):
        """Latest and history from one generation, for the control consumer."""
        with self._lock:
            error = self._fatal or self._error
            samples = tuple(self._samples)
        latest = dict(samples[-1]) if samples else None
        return self._checked(latest, error), samples

    def _checked(self, sample, error):
        if error is not None:
            raise RuntimeError('TABLE 0x100 acquisition failed: ' + str(error)) from error
        if sample is None or not 0 <= self.clock()-sample['received_at'] <= self.max_age:
            raise RuntimeError('TABLE 0x100 pose unavailable or stale')
        return sample

    def history(self):
        with self._lock:
            samples = tuple(self._samples)
        return [dict(p) for p in samples]

    @staticmethod
    def _close_socket(ws):
        if ws is not None:
            try:
                ws.close(timeout=0)
            except TypeError:
                ws.close()
            except Exception:
                pass

    def _run(self):
        ws, previous, path, sequence = None, None, 0., 0
        try:
            while not self._stop.is_set():
                started = self.clock()
                try:
                    if ws is None:
                        # This socket has exactly one I/O owner. recv() still
                        # decodes UTF-8 strictly and json.loads validates JSON;
                        # avoid the WebSocket layer's duplicate Python UTF-8 scan.
                        ws = self.connector(self.url, timeout=self.timeout,
                                            enable_multithread=False, skip_utf8_validation=True)
                        self._socket = ws
                    value = self.reader(ws, self.timeout)
                    received = self.clock()
                except Exception as exc:
                    with self._lock:
                        self._error = exc
                    self._close_socket(ws)
                    ws = self._socket = None
                    self._stop.wait(.1)
                    continue
                if self._stop.is_set():
                    break
                sequence += 1
                sample = dict(value, received_at=received, sequence=sequence,
                              source='controller_table_0x100')
                try:
                    self.validate(sample)
                    if previous is not None:
                        path += math.hypot(sample['x']-previous['x'], sample['y']-previous['y'])
                    sample['path_m'] = path
                    previous = sample
                    with self._lock:
                        self._samples.append(sample)
                        self._error = None
                        samples = tuple(self._samples)
                    # Notification and serialization never hold the cache lock.
                    if self.on_samples is not None:
                        self.on_samples(samples)
                except Exception as exc:
                    # Coordinate discontinuities cannot be healed by reconnecting.
                    with self._lock:
                        self._fatal = exc
                    self._ready.set()
                    return
                self._ready.set()
                self._stop.wait(max(0., 1/self.hz-(self.clock()-started)))
        finally:
            self._close_socket(ws)
            self._socket = None

    def close(self):
        self._stop.set()
        if self._thread is None:
            return
        self._thread.join(self.timeout+.2)
        if self._thread.is_alive():
            ws = self._socket
            if ws is not None and hasattr(ws, 'abort'):
                ws.abort()
            self._thread.join(self.timeout+.2)
        if self._thread.is_alive():
            raise RuntimeError('TABLE 0x100 acquisition worker did not stop')
