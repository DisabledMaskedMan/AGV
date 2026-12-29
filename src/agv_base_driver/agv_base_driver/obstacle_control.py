"""Synchronous obstacle SDK: one WebSocket/receiver, no ROS or cloud I/O."""
import copy
import json
import queue
import threading
import time

CHANNELS = ('cargo', 'suspended143', 'suspended110')


class ObstacleControlError(RuntimeError):
    def __init__(self, message, *, state=None):
        super().__init__(message)
        self.state = state


class NotReady(ObstacleControlError): pass
class WebPaused(ObstacleControlError): pass
class TaskConflict(ObstacleControlError): pass
class CommunicationError(ObstacleControlError): pass
class PreparationObstaclePause(ObstacleControlError): pass

_ERRORS = {'not_ready': NotReady, 'web_paused': WebPaused, 'conflict': TaskConflict,
           'communication': CommunicationError, 'preparation_obstacle_pause': PreparationObstaclePause}


def _channels(value):
    if isinstance(value, str):
        raise ValueError('channels must be an explicit nonempty list')
    result = list(value)
    if not result or len(set(result)) != len(result) or any(x not in CHANNELS for x in result):
        raise ValueError('Choose cargo, suspended143 and/or suspended110 explicitly')
    return result


class ObstacleClient:
    def __init__(self, url='ws://127.0.0.1:8090/api/obstacle-control/ws', *, timeout=20, mode='program'):
        self.url, self.timeout, self.mode = url, timeout, mode

    def open(self, *, channels, monitor=True, start_enabled=True, require_channel_gate=False,
             require_external_pickup=False, batch_suspended=False, batch_cargo=False):
        selected = _channels(channels)
        if type(monitor) is not bool:
            raise ValueError('monitor must be bool')
        if type(start_enabled) is not bool:
            raise ValueError('start_enabled must be bool')
        session = ObstacleSession(self.url, self.timeout)
        try:
            options={}
            if not start_enabled:
                # An old gateway must fail before its legacy open can enable detectors.
                capabilities=session._rpc('capabilities')
                if capabilities.get('loading_gate_version')!=1:
                    raise NotReady('Reload the workbench: deferred loading detection is unavailable')
                if require_channel_gate and capabilities.get('loading_channel_gate_version') != 1:
                    raise NotReady('Reload the workbench: per-channel loading detection is unavailable')
                if require_external_pickup and capabilities.get('external_pickup_wait_version') != 1:
                    raise NotReady('请更新点云工作台，当前版本缺少外部取货空闲释放接口')
                if batch_suspended:
                    if self.mode == 'six_box_loading' and capabilities.get('turn_detection_version') != 1:
                        raise NotReady('请更新点云工作台，当前版本缺少调头检测切换接口')
                    if capabilities.get('batch_suspended_version') != 1:
                        raise NotReady('Reload the workbench: batch suspended detection is unavailable')
                    options['batch_suspended'] = True
                if batch_cargo:
                    if capabilities.get('batch_cargo_version') != 1:
                        raise NotReady('Reload the workbench: batch cargo detection is unavailable')
                    if capabilities.get('cargo_y_limit_version') != 1:
                        raise NotReady('请更新并重启点云工作台，当前版本缺少货箱 Y 上限切换接口')
                    options['batch_cargo'] = True
                options['start_enabled']=False
            session._rpc('open', channels=selected, monitor=monitor, mode=self.mode, **options)
            return session
        except BaseException:
            session.close()
            raise


class ObstacleSession:
    def __init__(self, url, timeout):
        import websocket
        self.timeout = timeout
        try:
            self._ws = websocket.create_connection(url, timeout=timeout, enable_multithread=True)
            self._ws.settimeout(1)
        except Exception as exc:
            raise CommunicationError(str(exc)) from exc
        self._lock, self._request_lock = threading.Lock(), threading.Lock()
        self._stop = threading.Event()
        self._pending = None
        self._sequence = 0
        self._state, self._received = {}, None
        self._error = None
        self._thread = threading.Thread(target=self._receive, name='obstacle-control-receive', daemon=True)
        self._thread.start()

    def _receive(self):
        import websocket
        try:
            while not self._stop.is_set():
                try:
                    raw = self._ws.recv()
                except websocket.WebSocketTimeoutException:
                    continue
                if not raw:
                    raise CommunicationError('Obstacle control connection closed')
                value = json.loads(raw)
                with self._lock:
                    if isinstance(value.get('state'), dict):
                        self._state, self._received = value['state'], time.monotonic()
                    pending = self._pending
                    if value.get('type') == 'reply' and pending and value.get('id') == pending[0]:
                        pending[1].put_nowait(value)
        except Exception as exc:
            with self._lock:
                self._error = CommunicationError(str(exc))
                if self._pending:
                    try: self._pending[1].put_nowait(self._error)
                    except queue.Full: pass
        finally:
            self._stop.set()

    def _rpc(self, command, **arguments):
        with self._request_lock:
            with self._lock:
                if self._error or self._stop.is_set():
                    raise self._error or CommunicationError('Session is closed')
                self._sequence += 1
                sequence, mailbox = self._sequence, queue.Queue(maxsize=1)
                self._pending = sequence, mailbox
            try:
                self._ws.send(json.dumps(dict(id=sequence, command=command, **arguments)))
                reply = mailbox.get(timeout=self.timeout)
            except Exception as exc:
                self.close()
                raise CommunicationError('Operation not confirmed; inspect actual state: '+str(exc), state=self.status()) from exc
            finally:
                with self._lock: self._pending = None
            if isinstance(reply, Exception):
                raise reply
            if reply.get('success') is not True:
                raise _ERRORS.get(reply.get('code'), ObstacleControlError)(reply.get('error', 'Operation failed'), state=reply.get('state'))
            return reply.get('state', {})

    def status(self):
        """Latest pushed snapshot, without a controller request."""
        with self._lock:
            value = copy.deepcopy(self._state)
            value['age_s'] = None if self._received is None else time.monotonic()-self._received
            value['connected'] = not self._stop.is_set()
            if self._error: value['communication_error'] = str(self._error)
            return value

    def set_channels(self, changes): return self._rpc('set_channels', channels=dict(changes))
    def prepare_task(self, box_index, point18, point20, map_id, *, channels=None, defer_dynamic=False):
        options = {} if channels is None else {'channels': _channels(channels)}
        if defer_dynamic:
            options['defer_dynamic'] = True
        return self._rpc('prepare_task', box_index=box_index, point18=list(point18),
                         point20=list(point20), map_id=map_id, phase='loading', **options)
    def warm_loading(self, generation):
        return self._rpc('warm_loading', generation=generation)

    def turn_detection(self, turning, box, phase):
        return self._rpc('turn_detection', turning=turning, box=box, phase=phase)

    def switch_cargo_y_limit(self, generation, limited):
        return self._rpc('switch_cargo_y_limit', generation=generation, limited=limited)

    def hold_loading_minimum(self, generation):
        return self._rpc('hold_loading_minimum', generation=generation)

    def switch_loading(self, enabled, generation, *, timeout_s=1., channels=None, retry_stopped=False):
        options = {} if channels is None else {'channels': _channels(channels)}
        if retry_stopped:
            options['retry_stopped'] = True
        return self._rpc('switch_loading', enabled=enabled, generation=generation, timeout_s=timeout_s, **options)
    def bind_task(self, box_index, point18, point20, map_id, phase='loading'):
        return self._rpc('bind_task', box_index=box_index, point18=list(point18), point20=list(point20), map_id=map_id, phase=phase)
    def set_phase(self, phase): return self._rpc('set_phase', phase=phase)
    def end_task(self): return self._rpc('end_task')
    def external_pickup(self, active): return self._rpc('external_pickup', active=active)
    def release_external_pickup(self): return self._rpc('release_external_pickup')
    def resume(self, *, channels): return self._rpc('resume', channels=_channels(channels))
    def finish(self):
        result = self._rpc('finish')
        self.close()
        return result
    def abort(self, reason):
        result = self._rpc('abort', reason=reason)
        self.close()
        return result
    def close(self):
        """Close the socket. The server handles the owned session according to its current phase."""
        self._stop.set()
        try: self._ws.close()
        except Exception: pass
        if threading.current_thread() is not self._thread:
            self._thread.join(timeout=2)
    def __enter__(self): return self
    def __exit__(self, kind, value, traceback):
        try:
            if kind is None:
                self.finish()
            else:
                self.abort((str(value) or type(value).__name__)[:500])
        finally:
            self.close()
