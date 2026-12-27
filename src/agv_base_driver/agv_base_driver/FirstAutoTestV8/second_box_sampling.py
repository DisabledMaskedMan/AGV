"""Independent, read-only controller channels and bounded asynchronous logging.

Transport intervals are observations of controller caches, not acquisition times.
No undocumented response field is promoted to a source timestamp.
"""
from collections import deque
import copy
import json
import math
from pathlib import Path
import queue
import threading
import time

PARAMETERS = ('220', '224', '600', '604', '608', '60C', '610', '614', '618', '61C')
MOTION_READS = (('100', 12), ('60', 12), ('20', 4), ('40', 16))
LOG_SCHEMA = 2


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def request(ws, payload, expected, timeout=1.0):  # 优化：默认超时从0.3秒提升到1.0秒
    start, wall = time.monotonic(), time.time()
    ws.send(json.dumps(payload))
    while True:
        left = timeout - (time.monotonic() - start)
        if left <= 0:
            raise TimeoutError('只读运动采样超时：' + expected)
        ws.settimeout(left)
        reply = json.loads(ws.recv())
        if reply.get('cmd') != expected:
            continue
        if reply.get('code', 0) not in (0, '0', None):
            raise ValueError('控制器拒绝只读采样：' + expected)
        return dict(data=reply.get('data'), start=start, end=time.monotonic(),
                    wall_start=wall, wall_end=time.time(),
                    raw_time={k: v for k, v in reply.items()
                              if any(x in k.lower() for x in ('time', 'stamp', 'seq'))})


def read_table(ws, reads):
    reply = request(ws, dict(cmd='table', command='get', reads=[
        dict(address=a, len=n, type='float', cmd='read') for a, n in reads]), 'table_reads_result')
    values, rows = {}, {}
    if not isinstance(reply['data'], list):
        raise ValueError('TABLE返回值不是数组')
    for row in reply['data']:
        key = str(row.get('address', '')).lower().removeprefix('0x')
        if key in values:
            raise ValueError('重复TABLE地址：' + key)
        values[key], rows[key] = row.get('value'), row
    for a, size in reads:
        value = values.get(a.lower())
        if not isinstance(value, list) or len(value) != size // 4 or not all(map(finite, value)):
            raise ValueError('运动输入无效：0x' + a)
    reply['values'], reply['rows'] = values, rows
    return reply


def timing(reply):
    return {k: copy.deepcopy(reply[k]) for k in ('start', 'end', 'wall_start', 'wall_end', 'raw_time')}


class ObservationTimes:
    def __init__(self):
        self.values, self.last, self.first = {}, {}, {}

    def record(self, name, value, reply, sequence, raw_time=None):
        interval = [reply['wall_start'], reply['wall_end']]
        changed = name not in self.values or value != self.values[name]
        if changed:
            # The cache changed after the last observation and by this receipt.
            # Its underlying measurement can be older: that delay is UNKNOWN.
            self.first[name] = dict(first_observed_interval=interval,
                cache_change_observation_interval=[self.last.get(name, interval[0]), interval[1]])
            self.values[name] = copy.deepcopy(value)
        # The previous cache read can have occurred anywhere in its request
        # interval; using its receipt as the lower bound would be too narrow.
        self.last[name] = interval[0]
        return dict(timing(reply), sequence=sequence, changed=changed,
                    **copy.deepcopy(self.first[name]),
                    received_at=reply['end'], received_wall=reply['wall_end'],
                    observation_midpoint=sum(interval)/2,
                    source_stamp=None, source_sequence=None,
                    time_basis='receipt_unverified', internal_delay_bound_s=None,
                    raw_source_time=copy.deepcopy(raw_time or {}))


def validate_status(reply):
    s = reply['data']
    position = s.get('pos') if isinstance(s, dict) else None
    name = position.get('mapname') if isinstance(position, dict) else None
    if (not isinstance(s, dict) or type(s.get('statuCode')) is not int or
            s['statuCode'] not in (2, 6) or not isinstance(name, str) or not name.strip()):
        raise ValueError('地图或定位状态无效')
    return s


def sample_controller(ws, parameters=False):
    """Compatibility one-shot read; the live monitor uses ControllerSampler."""
    reads = list(MOTION_READS) + ([(a, 4) for a in PARAMETERS] if parameters else [])
    table = read_table(ws, reads)
    status = request(ws, dict(cmd='getAgvStatus'), 'agvStatus_result')
    s = validate_status(status)
    return dict(table=table['values'], status=s, table_timing=timing(table),
                status_timing=timing(status), map_id=str(s['statuCode'])+':'+s['pos']['mapname'],
                stamp=(table['wall_start']+table['wall_end'])/2,
                monotonic=(table['start']+table['end'])/2, source_timestamp_known=False)


class InputsNotReady(Exception):
    pass


class ControllerSampler:
    """Each socket has exactly one owner and one outstanding request."""
    def __init__(self, url, stop, connect=None, *, map_period=None):
        if connect is None:
            import websocket
            connect = websocket.create_connection
        self.url, self.stop, self.connect = url, stop, connect
        self.lock = threading.Lock()
        self.status = self.parameters = None
        self.status_error = self.parameter_error = None
        self.times = ObservationTimes()
        self.sequence = 0
        self.motion_ws = None
        self.map_period = map_period
        self.map_anchor = self.map_metadata = None
        self.map_sequence = 0
        self.last_map_read = -float('inf')
        self.threads = [threading.Thread(target=self._poll, args=(name, period), daemon=True,
                                        name='box2-'+name)
                        for name, period in (('status', .1), ('parameters', 1.))]

    def start(self):
        for t in self.threads:
            t.start()

    def _poll(self, name, period):
        from websocket import WebSocketException

        ws, sequence = None, 0
        observed = ObservationTimes()
        consecutive_errors = 0  # 连续错误计数
        try:
            while not self.stop.is_set():
                start = time.monotonic()
                try:
                    if ws is None:
                        ws = self.connect(self.url, timeout=1.0)  # 优化：超时从0.3秒提升到1.0秒
                    sequence += 1
                    if name == 'status':
                        reply = request(ws, dict(cmd='getAgvStatus'), 'agvStatus_result', timeout=1.0)  # 优化：超时提升
                        value = validate_status(reply)
                        consecutive_errors = 0  # 重置错误计数
                    else:
                        reply = read_table(ws, [(a, 4) for a in PARAMETERS])
                        value = reply['values']
                        consecutive_errors = 0
                    record = dict(value=value, timing=timing(reply),
                                  metadata=observed.record(name, value, reply, sequence))
                    with self.lock:
                        setattr(self, name, record)
                        setattr(self, 'status_error' if name == 'status' else 'parameter_error', None)
                except Exception as exc:
                    consecutive_errors += 1
                    # Only a transport interruption can retain the old sample,
                    # with its original timestamp and the existing age limit.
                    # An invalid localization/response is immediately visible.
                    transport_error = isinstance(exc, (TimeoutError, OSError, WebSocketException))
                    if not transport_error or consecutive_errors >= 2:
                        with self.lock:
                            setattr(self, 'status_error' if name == 'status' else 'parameter_error',
                                   f'连续{consecutive_errors}次失败: {str(exc)}')
                            # Never keep an invalid map/status as though it were current.
                            if name == 'status':
                                self.status = None
                    else:
                        # 首次失败：保持上次有效值，不设置错误
                        print(f"⚠️ {name}读取失败(第{consecutive_errors}次)，使用缓存降级: {exc}")
                    if ws:
                        ws.close(timeout=0)
                    ws = None
                self.stop.wait(max(0., period-(time.monotonic()-start)))
        finally:
            if ws:
                ws.close(timeout=0)

    def read_motion(self):
        if self.motion_ws is None:
            self.motion_ws = self.connect(self.url, timeout=1.0)  # 优化：超时从0.3秒提升到1.0秒
        self.sequence += 1
        read_map = self.map_period is None or time.monotonic()-self.last_map_read >= self.map_period
        reads = MOTION_READS if read_map else tuple(r for r in MOTION_READS if r[0] != '100')
        try:
            table = read_table(self.motion_ws, reads)
        except Exception:
            self.motion_ws.close(timeout=0)
            self.motion_ws = None
            raise
        sources = {}
        for name, address in (('map', '100'), ('wheel', '60'), ('feedback', '20'), ('control', '40')):
            if address not in table['values']:
                continue
            row = table['rows'][address]
            raw = {k:v for k,v in row.items() if any(x in k.lower() for x in ('time', 'stamp', 'seq'))}
            if name == 'map' and self.map_period is not None:
                self.map_sequence += 1
            seq = self.map_sequence if name == 'map' and self.map_period is not None else self.sequence
            sources[name] = self.times.record(name, table['values'][address], table, seq, raw)
        if self.map_period is not None:
            if read_map:
                self.last_map_read = table['start']
                self.map_metadata = copy.deepcopy(sources['map'])
                self.map_anchor = dict(sequence=self.map_sequence,
                    map=list(table['values']['100']), wheel=list(table['values']['60']),
                    stamp=(table['wall_start']+table['wall_end'])/2,
                    monotonic=(table['start']+table['end'])/2)
            sources['map'] = copy.deepcopy(self.map_metadata)
            table['values']['100'] = list(self.map_anchor['map'])
        with self.lock:
            status, params = copy.deepcopy(self.status), copy.deepcopy(self.parameters)
            se, pe = self.status_error, self.parameter_error
        if status is None:
            raise InputsNotReady('状态输入尚未就绪：'+str(se or '等待首次返回'))
        # 优化：状态过期检查从0.5秒放宽到1.0秒
        if time.monotonic()-status['timing']['end'] > 1.0:
            raise ValueError('状态输入接收超过1.0秒未更新')
        sources['status'] = status['metadata']
        if params:
            sources['parameters'] = params['metadata']
        s = status['value']
        return dict(schema=LOG_SCHEMA, table=table['values'], status=s,
                    map_anchor=copy.deepcopy(self.map_anchor),
                    table_timing=timing(table), status_timing=status['timing'],
                    parameter_sample=params, parameter_error=pe,
                    sources=sources, map_id=str(s['statuCode'])+':'+s['pos']['mapname'],
                    stamp=(table['wall_start']+table['wall_end'])/2,
                    monotonic=(table['start']+table['end'])/2,
                    source_timestamp_known=False)

    def close(self):
        self.stop.set()
        for t in self.threads:
            t.join(timeout=2)
        if self.motion_ws:
            self.motion_ws.close(timeout=0)
        if any(t.is_alive() for t in self.threads):
            raise RuntimeError('运动辅助采样线程未退出')


class AsyncMotionLog:
    def __init__(self, path, observations=None, capacity=128):
        self.file = Path(path).open('x', encoding='utf-8')
        self.queue = queue.Queue(maxsize=capacity)
        self.observations = observations
        self.stop = threading.Event()
        self.dropped = 0
        self.error = None
        self.thread = threading.Thread(target=self._write, daemon=True, name='box2-log')
        self.thread.start()

    @property
    def complete(self):
        return self.dropped == 0 and self.error is None

    def submit(self, record):
        try:
            self.queue.put_nowait(record)
        except queue.Full:
            self.dropped += 1

    def _write(self):
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try:
                    row = self.queue.get(timeout=.05)
                except queue.Empty:
                    continue
                # Auxiliary observations are collected here, not at the queued
                # motion sample's capture time. Keep their own times for replay.
                if self.observations:
                    row['observations'] = self.observations()
                    row['observations_captured_at'] = time.time()
                self.file.write(json.dumps(row, ensure_ascii=False, allow_nan=False)+'\n')
                self.file.flush()
        except Exception as exc:
            self.error = str(exc)
        finally:
            try:
                self.file.write(json.dumps(dict(schema=LOG_SCHEMA, kind='log_summary',
                    logging_complete=self.complete, dropped_records=self.dropped,
                    error=self.error), ensure_ascii=False)+'\n')
                self.file.flush()
            except Exception as exc:
                self.error = self.error or str(exc)
            self.file.close()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            self.error = '运动日志线程未完成排空'
            raise RuntimeError(self.error)
