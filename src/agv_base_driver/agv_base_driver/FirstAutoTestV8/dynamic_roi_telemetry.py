"""Opt-in, read-only task telemetry for MID360. Does not control navigation.

Set MID360_DYNAMIC_ROI_TELEMETRY=1 before either six-box entrypoint.
ROS imports and controller connections are absent when this option is off.
"""
import copy
from contextlib import closing
import json
import math
import logging
import os
import threading
import time
import uuid

LOGGER = logging.getLogger(__name__)
_reporter = None


def read_map_identity(url):
    import websocket
    with closing(websocket.create_connection(url, timeout=.3)) as ws:
        ws.send(json.dumps({'cmd': 'getAgvStatus'}))
        deadline = time.monotonic() + .3
        while time.monotonic() < deadline:
            ws.settimeout(max(.01, deadline-time.monotonic()))
            reply = json.loads(ws.recv())
            if reply.get('cmd') != 'agvStatus_result':
                continue
            data = reply.get('data', {})
            name = data.get('pos', {}).get('mapname')
            if data.get('statuCode') not in (2, 6) or not isinstance(name, str) or not name:
                raise ValueError('No identified localization map')
            return str(data['statuCode'])+':'+name
    raise TimeoutError('Map identity unavailable')


class Reporter:
    def __init__(self, url, *, map_reader=read_map_identity, start_ros=True, direct_pose=False):
        self.url, self.map_reader = url, map_reader
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.sequence = 0
        self.state = dict(session_id=uuid.uuid4().hex, target_version=0, box_index=0,
            phase='idle', map_id='', direct_pose=direct_pose, reference_point='controller_table_0x100', valid=False,
            reason='Map binding not established', point18=[0.]*3, point20=[0.]*3)
        try:
            self.state.update(map_id=map_reader(url), valid=True, reason='')
        except Exception as exc:
            self.state['reason'] = str(exc)
        self.worker = None
        self.error = None
        if start_ros:
            # A private context/executor avoids touching the camera handshake runtime.
            import rclpy
            from rclpy.context import Context
            from mid360_obstacle_avoidance.msg import LoadingRoiContext
            self.message_type = LoadingRoiContext
            self.context = Context()
            rclpy.init(context=self.context)
            self.node = rclpy.create_node('mid360_loading_telemetry', context=self.context)
            self.publisher = self.node.create_publisher(LoadingRoiContext,
                '/mid360_obstacle_avoidance/loading_context', 1)
            self.worker = threading.Thread(target=self.run, daemon=True)
            self.worker.start()

    def snapshot(self):
        with self.lock:
            self.sequence += 1
            return dict(copy.deepcopy(self.state), sequence=self.sequence)

    def finish_scan(self):
        try:
            after = self.map_reader(self.url)
            with self.lock:
                if not self.state['valid'] or after != self.state['map_id']:
                    raise ValueError('Map changed or was unknown during target generation')
        except Exception as exc:
            self.fail(str(exc))

    def set_task(self, box, p18, p20, phase):
        try:
            box = int(box)
            p18, p20 = list(map(float, p18)), list(map(float, p20))
            if box not in range(1, 7) or len(p18) != 3 or len(p20) != 3 or not all(map(math.isfinite, p18+p20)):
                raise ValueError('Invalid final loading task')
            with self.lock:
                changed = (box, p18, p20) != (self.state['box_index'], self.state['point18'], self.state['point20'])
                if changed:
                    self.state['target_version'] += 1
                self.state.update(box_index=box, point18=p18, point20=p20, phase=phase)
        except Exception as exc:
            self.fail(str(exc))

    def phase(self, phase):
        with self.lock:
            if self.state['phase'] != 'fault':
                self.state['phase'] = phase

    def fail(self, reason):
        with self.lock:
            self.state.update(valid=False, phase='fault', reason=str(reason))

    def run(self):
        while not self.stopping.is_set():
            try:
                msg = self.message_type(**self.snapshot())
                msg.header.stamp = self.node.get_clock().now().to_msg()
                msg.header.frame_id = 'controller_map'
                self.publisher.publish(msg)
            except Exception as exc:
                self.error = str(exc) or type(exc).__name__
                self.fail('Task heartbeat publisher failed: ' + self.error)
                LOGGER.exception('任务心跳发布线程退出')
                return
            self.stopping.wait(.1)

    def check_health(self):
        if self.error is not None:
            raise RuntimeError('任务心跳发布线程异常：' + self.error)
        if self.worker is not None and not self.stopping.is_set() and not self.worker.is_alive():
            raise RuntimeError('任务心跳发布线程已停止')

    def close(self, success=False):
        if success:
            self.phase('complete')
        else:
            self.fail('Workflow exited before normal completion')
        if self.worker:
            # Deliver the final state, then stop; no old heartbeat survives process exit.
            time.sleep(.12)
            self.stopping.set()
            self.worker.join(timeout=1)
            self.node.destroy_node()
            self.context.shutdown()


def start(url):
    global _reporter
    if os.environ.get('MID360_DYNAMIC_ROI_TELEMETRY') != '1':
        return
    if _reporter is not None:
        raise RuntimeError('Loading telemetry is already running')
    _reporter = Reporter(url)


def finish_scan():
    if _reporter:
        _reporter.finish_scan()


def task(task, box, phase='pickup'):
    if _reporter:
        _reporter.set_task(box, task.point_18, task.point_20, phase)


def loading_route(route, box):
    if _reporter:
        try:
            from .control.route_builder import decode_route_writes
            nodes = {n.node_id: n.pose.as_tuple() for n in decode_route_writes(route)}
            _reporter.set_task(box, nodes[18], nodes[20], 'loading')
        except Exception as exc:
            _reporter.fail('Final route telemetry: '+str(exc))


def phase(value):
    if _reporter:
        _reporter.phase(value)


def fail(reason):
    if _reporter:
        _reporter.fail(reason)


def close(success=False):
    global _reporter
    if _reporter:
        _reporter.close(success)
        _reporter = None
