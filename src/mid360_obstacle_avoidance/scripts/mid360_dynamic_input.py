#!/usr/bin/python3
"""Optional read-only 0x100 adapter. Own socket; never sends TABLE writes."""
import json
import math
import threading
import time
import uuid


class BindingError(ValueError):
    pass


def exchange(ws, payload, expected, deadline):
    ws.send(json.dumps(payload))
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('Controller read deadline expired')
        ws.settimeout(remaining)
        reply = json.loads(ws.recv())
        if isinstance(reply, dict) and reply.get('cmd') == expected:
            if reply.get('code', 0) not in (0, '0'):
                raise ValueError('Controller rejected read')
            return reply


def read_status(ws, deadline):
    data = exchange(ws, {'cmd': 'getAgvStatus'}, 'agvStatus_result', deadline).get('data', {})
    if not isinstance(data, dict):
        raise ValueError('Invalid controller status')
    state = data.get('statuCode')
    pos = data.get('pos', {})
    name = pos.get('mapname') if isinstance(pos, dict) else None
    if type(state) is not int or state not in (2, 6) or not isinstance(name, str) or not name.strip():
        raise BindingError('Controller is not localized on an identified map')
    return name, state


def read_sample(ws, timeout=.3):
    deadline = time.monotonic() + timeout
    reply = exchange(ws, {'cmd': 'table', 'command': 'get', 'reads': [
        {'address': '100', 'len': 12, 'type': 'float', 'cmd': 'read'}]},
        'table_reads_result', deadline)
    rows = reply.get('data')
    if not isinstance(rows, list):
        raise ValueError('Invalid TABLE response')
    entries = [r for r in rows if isinstance(r, dict) and
               str(r.get('address', '')).lower().removeprefix('0x') == '100']
    value = entries[0].get('value') if len(entries) == 1 else None
    if (not isinstance(value, (list, tuple)) or len(value) != 3 or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError('Invalid finite TABLE 0x100 pose')
    return dict(x=float(value[0]), y=float(value[1]), yaw=float(value[2]))


def main(args=None):
    import websocket
    import rclpy
    from rclpy.node import Node
    from mid360_obstacle_avoidance.msg import VehiclePoseInput
    from std_msgs.msg import String

    class Adapter(Node):
        def __init__(self):
            super().__init__('mid360_dynamic_input')
            self.url = self.declare_parameter('controller_url', 'ws://192.168.31.7:6060').value
            self.hz = self.declare_parameter('sample_hz', 24.0).value
            self.status_hz = self.declare_parameter('status_hz', 2.0).value
            self.timeout = self.declare_parameter('request_timeout', .3).value
            self.timing_enabled = self.declare_parameter('timing_enabled', False).value
            self.timing_pub = self.create_publisher(String, '/mid360_dynamic_input/timing', 1) if self.timing_enabled else None
            if not self.url.startswith(('ws://', 'wss://')) or not math.isfinite(self.hz) or not 0 < self.hz <= 50 or not math.isfinite(self.status_hz) or not 0 < self.status_hz <= 10 or not 0 < self.timeout < .5:
                raise ValueError('Invalid dynamic input parameters')
            self.publisher = self.create_publisher(VehiclePoseInput,
                '/mid360_obstacle_avoidance/vehicle_pose', 1)
            self.stopping = threading.Event()
            self.ws = None
            self.status_lock = threading.Lock()
            self.status = None
            self.status_error = None
            self.status_thread = threading.Thread(target=self.poll_status, daemon=True)
            self.status_thread.start()
            self.worker = threading.Thread(target=self.run, daemon=True)
            self.worker.start()

        def poll_status(self):
            ws = None
            while not self.stopping.is_set():
                start = time.monotonic()
                try:
                    if ws is None:
                        ws = websocket.create_connection(self.url, timeout=self.timeout)
                    value = read_status(ws, time.monotonic()+self.timeout)
                    with self.status_lock:
                        self.status = (value, time.monotonic())
                        self.status_error = None
                except Exception as exc:
                    with self.status_lock:
                        self.status_error = exc
                        if isinstance(exc, BindingError):
                            self.status = None
                    if ws is not None:
                        ws.close(timeout=0)
                    ws = None
                self.stopping.wait(max(0, 1/self.status_hz-(time.monotonic()-start)))
            if ws is not None:
                ws.close(timeout=0)

        def run(self):
            source = uuid.uuid4().hex
            sequence = 0
            while not self.stopping.is_set():
                start = time.monotonic()
                sequence += 1
                msg = VehiclePoseInput(source_id=source, sequence=sequence,
                    reference_point='controller_table_0x100')
                request_started = response_received = None
                try:
                    if self.ws is None:
                        self.ws = websocket.create_connection(self.url, timeout=self.timeout)
                    with self.status_lock:
                        status, status_error = self.status, self.status_error
                    if isinstance(status_error, BindingError):
                        raise status_error
                    if status is None or time.monotonic()-status[1] > 2.0:
                        raise TimeoutError('Map status unavailable; waiting for status refresh')
                    before = status[0]
                    acquisition = time.monotonic()
                    request_started = time.monotonic()
                    sample = read_sample(self.ws, self.timeout)
                    response_received = time.monotonic()
                    with self.status_lock:
                        after, status_error = self.status, self.status_error
                    if isinstance(status_error, BindingError):
                        raise status_error
                    if after is None or after[0] != before:
                        raise BindingError('Map/localization changed during pose acquisition')
                    sample.update(map_id=str(before[1])+':'+before[0], localization_state=before[1])
                    for key, value in sample.items():
                        setattr(msg, key, value)
                    msg.valid = True
                    msg.acquisition_seconds = time.monotonic() - acquisition
                except Exception as exc:
                    msg.valid = False
                    msg.binding_invalidated = isinstance(exc, BindingError)
                    msg.reason = str(exc)
                    if self.ws is not None:
                        try:
                            self.ws.close(timeout=0)
                        except Exception:
                            pass
                    self.ws = None
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'controller_map'
                if not self.stopping.is_set():
                    self.publisher.publish(msg)
                    if self.timing_pub is not None:
                        self.timing_pub.publish(String(data=json.dumps(dict(
                            stage='pose_input', source=source, sequence=sequence, valid=msg.valid,
                            reason=msg.reason, cycle_started=start, request_started=request_started,
                            response_received=response_received, published=time.monotonic()))))
                self.stopping.wait(max(0, 1/self.hz - (time.monotonic()-start)))

        def close(self):
            self.stopping.set()
            self.worker.join(timeout=2)
            self.status_thread.join(timeout=2)
            if self.ws is not None:
                self.ws.close(timeout=0)
            self.destroy_node()

    rclpy.init(args=args)
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
