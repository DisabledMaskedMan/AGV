#!/usr/bin/python3
"""Loopback HTTP/WebSocket bridge. ROS callbacks never wait on browser traffic."""
import asyncio
import contextlib
import json
import math
import os
from pathlib import Path
import re
import threading
from types import SimpleNamespace
import time

import numpy as np
from aiohttp import web, WSMsgType
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker
from std_srvs.srv import SetBool, Trigger
from mid360_obstacle_avoidance.msg import ObstacleStatus, RoiState, RoiCollection, DetectorConfig, DynamicRoiState, SecondBoxDetectionState
from mid360_obstacle_avoidance.srv import SetRoiBoundary, ApplyDetectorConfig, ManageRois, SetDynamicRoiMode

BOUNDS = ('min_x', 'max_x', 'min_y', 'max_y', 'min_z', 'max_z')
ALGORITHM = ('cluster_distance_threshold', 'min_obstacle_points', 'min_cluster_diagonal',
             'min_cluster_volume', 'cloud_timeout')
TOPICS = {'status': ('mid360_obstacle_avoidance/msg/ObstacleStatus', False),
          'stop_required': ('std_msgs/msg/Bool', False),
          'detection_enabled': ('std_msgs/msg/Bool', False),
          'roi_state': ('mid360_obstacle_avoidance/msg/RoiState', True),
          'detector_config': ('mid360_obstacle_avoidance/msg/DetectorConfig', True),
          'pointcloud': ('sensor_msgs/msg/PointCloud2', False),
          'roi_marker': ('visualization_msgs/msg/Marker', True)}


def owned_shm_ports(proc=Path('/proc/self')):
    """Only inspect FastDDS receive ports owned by this web process.

    Another participant can replace a damaged port while our receiver still
    maps its old inode. An HTTP connection then stays alive with frozen ROS
    data. Foreign participants' mappings must never trigger our recovery.
    """
    owned = set()
    for fd in (proc/'fd').iterdir():
        try:
            target = os.readlink(fd).removesuffix(' (deleted)')
        except OSError:
            continue
        if re.fullmatch(r'/dev/shm/fastrtps_port[0-9]+_el', target):
            owned.add(target[:-3])
    ports = {}
    for line in (proc/'maps').read_text().splitlines():
        fields = line.split(maxsplit=5)
        if len(fields) == 6:
            path = fields[5].removesuffix(' (deleted)')
            if path in owned:
                ports[path] = int(fields[4])
    return ports


def changed_shm_ports(ports):
    changed = []
    for path, inode in ports.items():
        try:
            current = os.stat(path).st_ino
        except FileNotFoundError:
            current = None
        if current != inode:
            changed.append(path)
    return tuple(sorted(changed))


def recover_web_process(bridge, reason):
    # The launch action respawns only this HTTP/ROS bridge. Never publish a
    # detection command, touch detector processes or clear shared-memory files.
    bridge.get_logger().error('WEB_ROS_RECOVERY: '+reason+'; restarting web bridge only')
    os._exit(75)


async def watch_ros_transport(bridge):
    ports = owned_shm_ports()
    previous = ()
    while True:
        await asyncio.sleep(2.0)
        changed = changed_shm_ports(ports)
        if changed:
            # Re-read mappings on a change: a receiver which has already
            # remapped the new file does not need restarting.
            ports = owned_shm_ports()
            changed = changed_shm_ports(ports)
        if changed and changed == previous:
            recover_web_process(bridge, 'FastDDS receive-port inode changed: '+', '.join(changed))
            return
        previous = changed


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return 'NaN' if math.isnan(value) else '+inf' if value > 0 else '-inf'
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(v) for v in value]
    return value


def message_value(value):
    """Convert known ROS values without repeated type parsing and OrderedDict passes."""
    if hasattr(value, 'get_fields_and_field_types'):
        return {name: message_value(getattr(value, name)) for name in value.get_fields_and_field_types()}
    if isinstance(value, (list, tuple)):
        return [message_value(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return 'NaN' if math.isnan(value) else '+inf' if value > 0 else '-inf'
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value


def config_dict(msg):
    return message_value(msg)


def roi_dict(msg):
    return dict({k: getattr(msg, k) for k in BOUNDS}, frame=msg.header.frame_id,
                revision=msg.revision, cloud_timeout=msg.cloud_timeout)


def collection_dict(msg):
    return dict(rois=[roi_dict(roi) for roi in msg.rois], frame=msg.header.frame_id,
                revision=msg.revision)


def cloud_cdr_metadata(raw, include_view=False):
    import struct
    if len(raw) < 12 or raw[:2] not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('Unsupported PointCloud2 CDR encoding')
    order = '<' if raw[1] == 1 else '>'
    offset = 4
    def read(fmt, alignment=4):
        nonlocal offset
        offset += (-(offset-4)) % alignment
        size = struct.calcsize(fmt)
        if offset+size > len(raw):
            raise ValueError('Truncated PointCloud2 CDR')
        value = struct.unpack_from(order+fmt, raw, offset)
        offset += size
        return value[0] if len(value) == 1 else value
    def string():
        nonlocal offset
        size = read('I')
        if size < 1 or offset+size > len(raw) or raw[offset+size-1] != 0:
            raise ValueError('Invalid CDR string')
        value = raw[offset:offset+size-1].decode('utf-8')
        offset += size
        return value
    sec, nanosec = read('iI')
    frame = string()
    height, width = read('II')
    count = read('I')
    if count > 128:
        raise ValueError('Too many PointCloud2 fields')
    fields = []
    for _ in range(count):
        name = string(); field_offset = read('I'); datatype = read('B', 1); field_count = read('I')
        fields.append(dict(name=name, offset=field_offset, datatype=datatype, count=field_count))
    big = bool(read('B', 1)); point_step, row_step = read('II'); length = read('I')
    if offset+length+1 > len(raw) or row_step*height > length:
        raise ValueError('Invalid PointCloud2 data length')
    dense = bool(raw[offset+length])
    result = (dict(points=width*height, frame=frame, sec=sec, nanosec=nanosec),
            dict(header=dict(stamp=dict(sec=sec, nanosec=nanosec), frame_id=frame),
                 height=height, width=width, is_dense=dense, is_bigendian=big,
                 point_step=point_step, row_step=row_step, fields=fields, data_bytes=length))
    if include_view:
        view = SimpleNamespace(height=height, width=width, point_step=point_step, row_step=row_step,
            is_bigendian=big, fields=[SimpleNamespace(**f) for f in fields],
            data=memoryview(raw)[offset:offset+length])
        return (*result, view)
    return result


def pack_frame(msg, include_obstacles=True):
    """Decode a cloud once; share XYZ and finite checks for both display layers."""
    if not msg.width or not msg.height:
        return b'', b''
    fields = {f.name: f for f in msg.fields}
    for name in ('x', 'y', 'z'):
        if name not in fields or fields[name].datatype != 7 or fields[name].count != 1:
            raise ValueError('Expected float32 XYZ fields')
        if fields[name].offset + 4 > msg.point_step:
            raise ValueError('Invalid field offset')
    if msg.row_step < msg.width * msg.point_step:
        raise ValueError('Invalid row stride')
    names = ['x', 'y', 'z']
    if include_obstacles and 'obstacle' in fields:
        field = fields['obstacle']
        if field.datatype != 7 or field.count != 1 or field.offset + 4 > msg.point_step:
            raise ValueError('Invalid obstacle field')
        names.append('obstacle')
    dtype = np.dtype({'names': names,
                      'formats': [('>' if msg.is_bigendian else '<') + 'f4'] * len(names),
                      'offsets': [fields[n].offset for n in names],
                      'itemsize': msg.point_step})
    points = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step))
    offsets = [fields[n].offset for n in ('x', 'y', 'z')]
    if msg.height == 1 and offsets == [offsets[0], offsets[0]+4, offsets[0]+8]:
        xyz = np.ndarray((msg.width, 3), dtype=('>' if msg.is_bigendian else '<')+'f4',
                         buffer=msg.data, offset=offsets[0], strides=(msg.point_step, 4))
    else:
        xyz = np.stack([points[n].ravel() for n in ('x', 'y', 'z')], axis=1)
    # Elementwise column masks avoid slow axis reductions on the ARM board.
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    valid = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & ((x != 0) | (y != 0) | (z != 0))
    filtered = xyz if valid.all() else xyz[valid]
    payload = filtered.astype('<f4', copy=False).tobytes()
    obstacles = xyz[valid & (points['obstacle'].ravel() > .5)].astype('<f4', copy=False).tobytes() if 'obstacle' in names else b''
    return payload, obstacles


def pack_xyz(msg):
    """Honor offsets, point padding, row padding and endianness; return LE XYZ."""
    return pack_frame(msg, include_obstacles=False)[0]


def pack_obstacles(msg):
    """Extract detector-labelled points from the same cloud frame as XYZ."""
    return pack_frame(msg)[1]


def validate_display_settings(public_mode, fps, background_points):
    if not isinstance(public_mode, bool):
        raise ValueError('web_public_mode must be boolean')
    if isinstance(fps, bool) or not isinstance(fps, (int, float)) or not math.isfinite(fps) or not 1 <= fps <= 10:
        raise ValueError('web_public_fps must be finite and from 1 to 10')
    if isinstance(background_points, bool) or not isinstance(background_points, int) or not 0 <= background_points <= 50000:
        raise ValueError('web_public_background_points must be an integer from 0 to 50000')


def display_cloud(payload, roi, public_mode, background_points):
    """Sample background only. Preserve input order, ROI boundaries and duplicates.

    Compare against float32 boundaries, as the C++ detector does.
    Unknown ROI is deliberately lossless; a display budget never caps ROI points.
    """
    xyz = np.frombuffer(payload, dtype='<f4').reshape(-1, 3)
    count = len(xyz)
    metadata = dict(source_points=count, display_points=count, roi_points=None,
                    background_points=None, background_display_points=None,
                    roi_revision=roi['revision'] if roi else None,
                    roi_available=roi is not None)
    if roi is None:
        return payload, metadata
    inside = np.zeros(count, dtype=bool)
    for bounds in roi.get('rois', [roi]):
        region = np.ones(count, dtype=bool)
        for index, axis in enumerate('xyz'):
            values = xyz[:, index]
            region &= (values >= np.float32(bounds['min_'+axis])) & (values <= np.float32(bounds['max_'+axis]))
        inside |= region
    roi_count = int(np.count_nonzero(inside))
    background_count = count - roi_count
    selected_count = min(background_count, background_points) if public_mode else background_count
    metadata.update(roi_points=roi_count, background_points=background_count,
                    background_display_points=selected_count,
                    display_points=roi_count+selected_count)
    if selected_count == background_count:
        return payload, metadata
    outside = np.flatnonzero(~inside)
    if selected_count:
        inside[outside[np.linspace(0, len(outside)-1, selected_count, dtype=np.int64)]] = True
    return xyz[inside].tobytes(), metadata


class Bridge(Node):
    def __init__(self):
        super().__init__('mid360_web_editor')
        self.host = self.declare_parameter('web_host', '127.0.0.1').value
        self.port = self.declare_parameter('web_port', 8080).value
        if not self.host or not 1 <= self.port <= 65535:
            raise ValueError('Invalid web_host/web_port')
        readonly = ParameterDescriptor(read_only=True)
        self.ros_recovery_enabled = self.declare_parameter('web_ros_recovery', False, readonly).value
        self.timing_enabled = self.declare_parameter('timing_enabled', False, readonly).value
        self.timing_pub = self.create_publisher(String, '~/timing', 1) if self.timing_enabled else None
        self.lazy_cloud = self.declare_parameter('web_lazy_cloud', False, readonly).value
        self.public_mode = self.declare_parameter('web_public_mode', False, readonly).value
        self.public_fps = self.declare_parameter('web_public_fps', 3.0, readonly).value
        self.background_points = self.declare_parameter('web_public_background_points', 3000, readonly).value
        validate_display_settings(self.public_mode, self.public_fps, self.background_points)
        self.lock = threading.Lock()
        self.state = {'roi': None, 'rois': None, 'status': None, 'cloud': None, 'detection': None,
                      'config': None, 'stop': None, 'dynamic': None, 'detection_snapshot': None}
        self.fast_key = None
        self.fast_version = 0
        self.fast_json = None
        self.fast_serialized_version = -1
        self.fast_packet = None
        self.full_json = None
        self.full_json_at = -1.0
        self.display_cache = {}
        self.binary_cache = {}
        self.topics = {name: None for name in TOPICS}
        self.cloud = (0, b'')
        self.obstacles = b''
        self.raw_cloud = None
        self.raw_sequence = 0
        self.decoded_info = None
        self.cloud_demand = {}
        self.cloud_listeners = {}
        self.cloud_condition = threading.Condition(self.lock)
        self.cloud_stopping = False
        self.decode_count = 0
        self.decode_worker = None
        if self.lazy_cloud:
            self.decode_worker = threading.Thread(target=self._decode_clouds, name='roi-cloud-decode', daemon=True)
            self.decode_worker.start()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        detector = self.declare_parameter('detector_prefix', '/mid360_obstacle_avoidance').value
        if not isinstance(detector, str) or not detector.startswith('/') or '..' in detector:
            raise ValueError('detector_prefix must be an absolute ROS name')
        prefix = detector.rstrip('/') + '/'
        self.create_subscription(DynamicRoiState, prefix+'dynamic_roi_state', self.on_dynamic, latched)
        self.create_subscription(SecondBoxDetectionState, prefix+'second_box_detection_state', self.on_detection_snapshot, latched)
        self.create_subscription(RoiState, prefix+'roi_state', self.on_roi, latched)
        self.create_subscription(RoiCollection, prefix+'roi_collection', self.on_rois, latched)
        self.create_subscription(ObstacleStatus, prefix+'status', self.on_status, latched)
        self.create_subscription(Bool, prefix+'detection_enabled', self.on_detection, latched)
        self.create_subscription(Bool, prefix+'stop_required', self.on_stop, latched)
        self.create_subscription(DetectorConfig, prefix+'detector_config', self.on_config, latched)
        self.create_subscription(Marker, prefix+'roi_marker', self.on_marker, latched)
        self.create_subscription(PointCloud2, prefix+'pointcloud', self.on_cloud,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                                 raw=self.lazy_cloud)
        self.detection_control = self.create_publisher(
            Bool, prefix+'enable_detection',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))
        self.roi_clients = {
            'set_cargo_y_limit': self.create_client(SetBool, prefix+'set_cargo_y_limit'),
            'set_dynamic_roi': self.create_client(SetDynamicRoiMode, prefix+'set_dynamic_roi_mode'),
            'set': self.create_client(SetRoiBoundary, prefix+'set_roi_boundary'),
            'manage_rois': self.create_client(ManageRois, prefix+'manage_rois'),
            'save': self.create_client(Trigger, prefix+'save_roi'),
            'reset': self.create_client(Trigger, prefix+'reset_roi'),
            'apply_config': self.create_client(ApplyDetectorConfig, prefix+'apply_detector_config'),
        }

    def timing(self, stage, **values):
        if self.timing_pub is not None:
            self.timing_pub.publish(String(data=json.dumps(dict(stage=stage, at=time.monotonic(), **values))))

    def latest_cloud_sequence(self):
        with self.lock:
            return self.raw_sequence if self.lazy_cloud else self.cloud[0]

    def record_topic(self, name, payload):
        """Called while holding lock; retain one immutable message per topic."""
        previous = self.topics[name]
        self.topics[name] = dict(message=json_safe(payload), received=time.monotonic(),
            received_time=time.time(), count=1 if previous is None else previous['count']+1)

    def on_dynamic(self, msg):
        value = config_dict(msg)
        value['effective_rois'] = collection_dict(msg.effective_rois)
        value['received'] = time.monotonic()
        bounds = value['effective_rois']
        # Ages and source sequence do not make an unchanged box a new update.
        key = (msg.session_id, msg.target_version, msg.config_revision,
               msg.direct_pose, msg.holding_pose, msg.enabled, msg.mode, msg.fault,
               msg.evaluation_valid, value['remaining_distance'], value['effective_max_x'],
               msg.reason, tuple(tuple(r[k] for k in BOUNDS) for r in bounds['rois']))
        with self.lock:
            self.state['dynamic'] = value
            if key != self.fast_key:
                self.fast_key = key
                self.fast_version += 1
                packet = {k: value[k] for k in (
                    'session_id', 'target_version', 'map_id', 'box_index', 'phase',
                    'config_revision', 'effective_sequence', 'direct_pose', 'holding_pose',
                    'enabled', 'mode', 'fault', 'evaluation_valid', 'remaining_valid',
                    'reason', 'remaining_distance', 'calculated_max_x', 'effective_max_x',
                    'context_age', 'pose_age')}
                packet.update(type='roi_update', update_sequence=self.fast_version,
                              effective_rois=bounds, sent_time=time.time())
                self.fast_packet = packet

    def on_detection_snapshot(self, msg):
        value = config_dict(msg)
        value['cloud_stamp'] = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        with self.lock:
            self.state['detection_snapshot'] = value

    def fast_snapshot(self):
        with self.lock:
            if self.fast_packet is not None and self.fast_serialized_version != self.fast_version:
                self.fast_json = json.dumps(self.fast_packet, separators=(',', ':'), ensure_ascii=False)
                self.fast_serialized_version = self.fast_version
            return self.fast_version, self.fast_json

    def state_json(self):
        # Serialize diagnostics once per 200 ms for all connected browsers.
        now = time.monotonic()
        if self.full_json is None or now-self.full_json_at >= .2:
            state, _ = self.snapshot()
            state.update(type='state', display_defaults=dict(public_mode=self.public_mode,
                public_fps=self.public_fps, background_points=self.background_points))
            self.full_json = json.dumps(state, separators=(',', ':'), ensure_ascii=False)
            self.full_json_at = now
        return self.full_json

    def display_frame(self, seq, payload, roi, mode):
        key = (seq, roi['revision'] if roi else None, mode, self.background_points)
        cached = self.display_cache.get(key)
        if cached is None:
            cached = display_cloud(payload, roi, mode, self.background_points)
            # At most one frame for each of the two display modes.
            self.display_cache = {k: v for k, v in self.display_cache.items() if k[0] == seq}
            self.display_cache[key] = cached
        return cached[0], dict(cached[1])

    def binary_frame(self, seq, payload, roi, mode, obstacles):
        key = (seq, roi['revision'] if roi else None, mode, self.background_points)
        result = self.binary_cache.get(key)
        if result is None:
            selected, metadata = self.display_frame(seq, payload, roi, mode)
            result = (selected + obstacles, metadata)
            self.binary_cache = {k:v for k,v in self.binary_cache.items() if k[0] == seq}
            self.binary_cache[key] = result
        return result[0], dict(result[1])

    def on_roi(self, msg):
        with self.lock:
            self.state['roi'] = roi_dict(msg)
            self.record_topic('roi_state', message_value(msg))

    def on_rois(self, msg):
        with self.lock:
            self.state['rois'] = collection_dict(msg)

    def on_config(self, msg):
        with self.lock:
            self.state['config'] = config_dict(msg)
            self.record_topic('detector_config', self.state['config'])

    def on_marker(self, msg):
        with self.lock:
            self.record_topic('roi_marker', {k: message_value(getattr(msg, k))
                if k in ('header', 'pose', 'scale', 'color') else getattr(msg, k)
                for k in ('header', 'ns', 'id', 'type', 'action', 'pose', 'scale', 'color')})

    def on_stop(self, msg):
        with self.lock:
            self.state['stop'] = dict(data=msg.data, received=time.monotonic())
            self.record_topic('stop_required', {'data': msg.data})

    def on_status(self, msg):
        nearest = msg.nearest_distance
        with self.lock:
            self.state['status'] = dict(data_valid=msg.data_valid,
                stop_required=msg.stop_required, obstacle_detected=msg.obstacle_detected,
                obstacle_points=msg.obstacle_points,
                nearest_distance=nearest if math.isfinite(nearest) else None,
                nearest_kind=json_safe(nearest) if not math.isfinite(nearest) else 'finite',
                header=message_value(msg.header),
                stop_zone_points=msg.stop_zone_points,
                received=time.monotonic())
            self.record_topic('status', message_value(msg))

    def on_detection(self, msg):
        with self.lock:
            self.state['detection'] = dict(enabled=msg.data, received=time.monotonic())
            self.record_topic('detection_enabled', {'data': msg.data})

    def _cloud_info(self, msg, sequence, received):
        return dict(sequence=sequence, points=msg.width*msg.height,
                    frame=msg.header.frame_id, sec=msg.header.stamp.sec,
                    nanosec=msg.header.stamp.nanosec, received=received)

    def _record_cloud(self, msg):
        self.record_topic('pointcloud', dict(header=message_value(msg.header),
            height=msg.height, width=msg.width, is_dense=msg.is_dense,
            is_bigendian=msg.is_bigendian, point_step=msg.point_step, row_step=msg.row_step,
            fields=[message_value(f) for f in msg.fields], data_bytes=len(msg.data)))

    def on_cloud(self, msg):
        received = time.monotonic()
        if self.lazy_cloud and isinstance(msg, bytes):
            # DDS bytes are retained once; allocate PointCloud2 only when displayed.
            try:
                info, diagnostics, view = cloud_cdr_metadata(msg, include_view=True)
            except (ValueError, UnicodeDecodeError) as exc:
                self.get_logger().error(f'Invalid visualization cloud: {exc}')
                return
            with self.cloud_condition:
                self.raw_sequence += 1
                info.update(sequence=self.raw_sequence, received=received)
                self.raw_cloud = (self.raw_sequence, view, info)
                self.state['cloud'] = info
                self.record_topic('pointcloud', diagnostics)
                self.cloud_condition.notify()
            if self.timing_enabled:
                self.timing('web_received', sequence=info['sequence'], sec=info['sec'], nanosec=info['nanosec'], received=received)
            return
        if self.lazy_cloud:
            with self.cloud_condition:
                self.raw_sequence += 1
                info = self._cloud_info(msg, self.raw_sequence, received)
                self.raw_cloud = (self.raw_sequence, msg, info)
                self.state['cloud'] = info
                self._record_cloud(msg)
                self.cloud_condition.notify()
            if self.timing_enabled:
                self.timing('web_received', sequence=info['sequence'], sec=info['sec'], nanosec=info['nanosec'], received=received)
            return
        try:
            payload, obstacles = pack_frame(msg)
        except (ValueError, TypeError, BufferError) as exc:
            self.get_logger().error(f'Invalid visualization cloud: {exc}')
            return
        with self.lock:
            seq = self.cloud[0] + 1
            self.cloud = (seq, payload)
            self.obstacles = obstacles
            info = self._cloud_info(msg, seq, received)
            info['points'] = len(payload)//12
            self.state['cloud'] = self.decoded_info = info
            self._record_cloud(msg)

    def add_cloud_listener(self, client, loop, event):
        with self.lock:
            self.cloud_listeners[client] = (loop, event)

    def remove_cloud_listener(self, client):
        with self.lock:
            self.cloud_listeners.pop(client, None)

    def set_cloud_demand(self, client, active, public_mode=False):
        if not self.lazy_cloud:
            return
        with self.cloud_condition:
            if active:
                self.cloud_demand[client] = public_mode
            else:
                self.cloud_demand.pop(client, None)
            self.cloud_condition.notify()

    def _decode_clouds(self):
        attempted, last_started = -1, -1.0
        while True:
            with self.cloud_condition:
                while not self.cloud_stopping:
                    if self.cloud_demand and self.raw_cloud and self.raw_cloud[0] != attempted:
                        interval = 1.0/(self.public_fps if all(self.cloud_demand.values()) else 10.0)
                        delay = interval-(time.monotonic()-last_started)
                        if delay <= 0:
                            break
                        self.cloud_condition.wait(delay)
                    else:
                        self.cloud_condition.wait()
                if self.cloud_stopping:
                    return
                seq, msg, info = self.raw_cloud
                attempted, last_started = seq, time.monotonic()
            decode_started = time.monotonic()
            try:
                if isinstance(msg, bytes):
                    msg = deserialize_message(msg, PointCloud2)
                payload, obstacles = pack_frame(msg)
            except (ValueError, TypeError, BufferError) as exc:
                self.get_logger().error(f'Invalid visualization cloud: {exc}')
                continue
            with self.cloud_condition:
                self.decode_count += 1
                # A worker holds only one frame; a newer raw arrival remains in the slot.
                # Decoded metadata always belongs to this frame, never the newer raw slot.
                if seq > self.cloud[0]:
                    self.cloud = (seq, payload)
                    self.obstacles = obstacles
                    self.decoded_info = dict(info, points=len(payload)//12)
                listeners = tuple(self.cloud_listeners.values())
            for loop, event in listeners:
                with contextlib.suppress(RuntimeError):
                    loop.call_soon_threadsafe(event.set)
            if self.timing_enabled:
                self.timing('web_decoded', sequence=seq, sec=info['sec'], nanosec=info['nanosec'], received=info['received'], started=decode_started)

    def close_cloud_worker(self):
        with self.cloud_condition:
            self.cloud_stopping = True
            self.cloud_demand.clear()
            self.cloud_condition.notify_all()
        if self.decode_worker:
            self.decode_worker.join(timeout=3)

    def snapshot(self):
        with self.lock:
            state = {k: dict(v) if v else None for k, v in self.state.items()}
            cloud = self.cloud
            topics = {k: dict(v) if v else None for k, v in self.topics.items()}
        now = time.monotonic()
        for key in ('status', 'cloud', 'detection', 'stop', 'dynamic'):
            if state[key]:
                state[key]['age'] = now - state[key].pop('received')
        dynamic = state.get('dynamic')
        if dynamic and state['rois'] and dynamic['config_revision'] == state['rois']['revision']:
            state['rois'] = dynamic['effective_rois']
            state['roi'] = state['rois']['rois'][0]
        state['topics'] = {}
        for name, (kind, latched) in TOPICS.items():
            entry = topics[name]
            if entry:
                entry['age'] = now - entry.pop('received')
            state['topics'][name] = dict(topic='/mid360_obstacle_avoidance/'+name,
                type=kind, latched=latched, sample=entry)
        return state, cloud

    def cloud_snapshot(self):
        # These values are replaced, never modified, by the ROS callbacks.
        with self.lock:
            return self.cloud, self.state['rois'] or self.state['roi'], dict(self.decoded_info, obstacles=self.obstacles) if self.decoded_info else None

    async def command(self, data):
        command = data.get('command')
        if command == 'set_detection':
            return await self.set_detection(data)
        if command not in self.roi_clients:
            raise ValueError('Unknown command')
        client = self.roi_clients[command]
        if not client.service_is_ready():
            raise ValueError('Detector service unavailable')
        if command == 'set_dynamic_roi':
            enabled, revision = data.get('enabled'), data.get('revision')
            if type(enabled) is not bool or type(revision) is not int or revision < 0:
                raise ValueError('Invalid dynamic mode/revision')
            request = SetDynamicRoiMode.Request(enabled=enabled, expected_revision=revision)
        elif command == 'set_cargo_y_limit':
            limited = data.get('limited')
            if type(limited) is not bool:
                raise ValueError('Invalid cargo Y limit flag')
            request = SetBool.Request(data=limited)
        elif command == 'set':
            value = data.get('value')
            name = data.get('boundary')
            if name not in ['roi_'+k for k in BOUNDS] or isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value):
                raise ValueError('Invalid boundary/value')
            request = SetRoiBoundary.Request(boundary=name, value=float(value))
        elif command == 'manage_rois':
            action, index, revision = data.get('action'), data.get('index'), data.get('revision')
            boundary, value = data.get('boundary', ''), data.get('value', 0.0)
            if (action not in ('add', 'delete', 'set') or type(index) is not int or
                    not 0 <= index < 8 or type(revision) is not int or revision < 0 or
                    not isinstance(boundary, str) or isinstance(value, bool) or
                    not isinstance(value, (int, float)) or not math.isfinite(value)):
                raise ValueError('Invalid ROI operation')
            request = ManageRois.Request(action=action, index=index, boundary=boundary,
                                         value=float(value), expected_revision=revision)
        elif command == 'apply_config':
            values = data.get('parameters')
            if not isinstance(values, dict) or set(values) != set(ALGORITHM):
                raise ValueError('Exactly five algorithm parameters are required')
            for name, value in values.items():
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError('Invalid finite numeric parameter: '+name)
                if name == 'min_obstacle_points':
                    if int(value) != value or not 1 <= value <= 4294967295:
                        raise ValueError('min_obstacle_points must be an integer from 1 to 4294967295')
                elif value < 0 or (name in ('cluster_distance_threshold', 'cloud_timeout') and value == 0):
                    raise ValueError('Invalid parameter range: '+name)
            request = ApplyDetectorConfig.Request(**{k: int(v) if k == 'min_obstacle_points'
                else float(v) for k, v in values.items()})
        else:
            request = Trigger.Request()
        loop = asyncio.get_running_loop()
        result = loop.create_future()
        ros_future = client.call_async(request)
        def finished(future):
            def complete():
                if not result.done():
                    try:
                        result.set_result(future.result())
                    except Exception as exc:
                        result.set_exception(exc)
            loop.call_soon_threadsafe(complete)
        ros_future.add_done_callback(finished)
        response = await asyncio.wait_for(result, 5.0)
        reply = dict(type='ack', id=data.get('id'), success=response.success,
                     message=response.message)
        if command == 'set_dynamic_roi':
            reply['dynamic'] = config_dict(response.state)
            reply['dynamic']['effective_rois'] = collection_dict(response.state.effective_rois)
        if command == 'set':
            reply['roi'] = roi_dict(response.roi)
        if command == 'apply_config':
            reply['config'] = config_dict(response.config)
        if command == 'manage_rois':
            reply['collection'] = collection_dict(response.collection)
        return reply

    async def set_detection(self, data):
        enabled = data.get('enabled')
        if type(enabled) is not bool:
            raise ValueError('检测启停值必须为布尔值')
        if self.detection_control.get_subscription_count() == 0:
            raise ValueError('检测节点未连接，无法发送启停指令')
        with self.lock:
            now = time.monotonic()
            detection = self.state['detection']
            status = self.state['status']
            if enabled and (not detection or not status or
                    now-detection['received'] > 1 or now-status['received'] > 1):
                raise ValueError('检测节点状态未就绪，请等待状态恢复')
            # Record before publish while callbacks hold the same lock. A previously
            # latched state must never count as acknowledgement of a new command.
            published_at = time.monotonic()
            self.detection_control.publish(Bool(data=enabled))
        deadline = time.monotonic()+3.0
        while time.monotonic() < deadline:
            with self.lock:
                current = self.state['detection']
                confirmed = (current and current['received'] >= published_at and
                             current['enabled'] == enabled)
            if confirmed:
                return dict(type='ack', id=data.get('id'), success=True,
                            message='检测已开始' if enabled else '检测已停止', enabled=enabled)
            await asyncio.sleep(.05)
        raise asyncio.TimeoutError('指令已发送但未收到状态确认，请查看实际检测状态')


def make_app(bridge, assets=None):
    @web.middleware
    async def revalidate(request, handler):
        response = await handler(request)
        if request.path == '/' or request.path.endswith(('.js', '.html')):
            response.headers['Cache-Control'] = 'no-cache'
        return response
    app = web.Application(client_max_size=4096, middlewares=[revalidate])
    app['command_lock'] = asyncio.Lock()
    app['sockets'] = set()
    if getattr(bridge, 'ros_recovery_enabled', False):
        async def transport_lifecycle(_):
            worker = asyncio.create_task(watch_ros_transport(bridge))
            try:
                yield
            finally:
                worker.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await worker
        app.cleanup_ctx.append(transport_lifecycle)
    root = Path(assets or Path(get_package_share_directory('mid360_obstacle_avoidance'))/'web')
    # Resolve the installed index symlink to serve its sibling source assets safely.
    root = (root/'index.html').resolve(strict=True).parent

    def check_origin(request):
        origin = request.headers.get('Origin')
        if origin and origin != request.scheme+'://'+request.host:
            raise web.HTTPForbidden(text='Cross-origin WebSocket denied')

    async def socket(request):
        check_origin(request)
        ws = web.WebSocketResponse(heartbeat=10, max_msg_size=4096, compress=False)
        await ws.prepare(request)
        app['sockets'].add(ws)
        send_lock = asyncio.Lock()
        visible = True
        async def stream():
            last_full, last_fast, last_version = -1.0, -1.0, -1
            while not ws.closed:
                now = time.monotonic()
                if now-last_full >= (.2 if visible else 1.0):
                    payload = bridge.state_json()
                    async with send_lock:
                        async with asyncio.timeout(2):
                            await ws.send_str(payload)
                    last_full = time.monotonic()
                if visible and now-last_fast >= 1/15:
                    version, payload = bridge.fast_snapshot()
                    if payload is not None and version != last_version:
                        async with send_lock:
                            async with asyncio.timeout(2):
                                await ws.send_str(payload)
                        last_version = version
                    last_fast = time.monotonic()
                await asyncio.sleep(1/15 if visible else .2)
        async def supervise():
            try:
                await stream()
            except (ConnectionError, asyncio.TimeoutError, RuntimeError):
                await ws.close()
        sender = asyncio.create_task(supervise())
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                data = {}
                try:
                    data = json.loads(msg.data)
                    if not isinstance(data, dict):
                        raise ValueError('Expected an object')
                    if data.get('command') == 'visibility':
                        if type(data.get('visible')) is not bool:
                            raise ValueError('Expected boolean visibility')
                        visible = data['visible']
                        continue
                    async with app['command_lock']:
                        reply = await bridge.command(data)
                except (ValueError, TypeError, asyncio.TimeoutError) as exc:
                    reply = dict(type='ack', id=data.get('id') if isinstance(data,dict) else None,
                                 success=False, message=str(exc) or 'Service timeout; verify ROI before retry')
                async with send_lock:
                    async with asyncio.timeout(2):
                        await ws.send_json(reply)
        finally:
            sender.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await sender
            app['sockets'].discard(ws)
        return ws

    async def cloud_socket(request):
        check_origin(request)
        ws = web.WebSocketResponse(heartbeat=10, max_msg_size=4096, compress=False)
        await ws.prepare(request)
        app['sockets'].add(ws)
        changed = asyncio.Event()
        mode, generation, announced = bridge.public_mode, -1, -2
        pending = None
        visible = True
        last_key, last_send = None, 0.0
        demand_client = object()
        minimum_sequence = 0
        resume_after = 0
        if hasattr(bridge, 'add_cloud_listener'):
            bridge.add_cloud_listener(demand_client, asyncio.get_running_loop(), changed)
        def update_demand():
            if hasattr(bridge, 'set_cloud_demand'):
                bridge.set_cloud_demand(demand_client, visible and generation >= 0 and pending is None, mode)
        acknowledgement_timeout = 10.0

        async def stream_clouds():
            nonlocal pending, last_key, last_send, announced
            while not ws.closed:
                changed.clear()
                if generation >= 0 and announced != generation:
                    announcement = generation
                    async with asyncio.timeout(2):
                        await ws.send_json(dict(type='display', public_mode=mode,
                            generation=announcement, fps=bridge.public_fps if mode else 10,
                            background_points=bridge.background_points))
                    announced = announcement
                now = time.monotonic()
                if pending and now-pending['sent'] >= acknowledgement_timeout:
                    await ws.close(code=1008, message=b'Cloud acknowledgement timeout')
                    return
                interval = 1.0 / (bridge.public_fps if mode else 10.0)
                if visible and generation >= 0 and pending is None and now-last_send >= interval:
                    (seq, payload), roi, info = bridge.cloud_snapshot()
                    obstacles = info.get('obstacles', b'') if info else b''
                    key = (seq, roi['revision'] if roi else None, generation)
                    if seq and seq >= minimum_sequence and key != last_key:
                        binary, metadata = bridge.binary_frame(seq, payload, roi, mode, obstacles)
                        metadata.update(obstacle_display_points=len(obstacles)//12, type='cloud_frame', sequence=seq, generation=generation,
                            public_mode=mode, frame=info['frame'], sec=info['sec'],
                            nanosec=info['nanosec'], source_age=max(0., time.monotonic()-info['received']))
                        # Set before the first await: an early ACK cannot race publication.
                        pending = dict(sequence=seq, generation=generation, sent=now)
                        update_demand()
                        async with asyncio.timeout(2):
                            await ws.send_json(metadata)
                        async with asyncio.timeout(acknowledgement_timeout):
                            await ws.send_bytes(binary)
                        last_key, last_send = key, time.monotonic()
                        if getattr(bridge, 'timing_enabled', False):
                            bridge.timing('web_sent', sequence=seq, sec=info['sec'], nanosec=info['nanosec'], received=info['received'])
                try:
                    delay = max(.02, interval-(time.monotonic()-last_send)) if time.monotonic()-last_send < interval else interval
                    async with asyncio.timeout(delay if visible else 1.0):
                        await changed.wait()
                except asyncio.TimeoutError:
                    pass

        async def supervise_clouds():
            try:
                await stream_clouds()
            except (ConnectionError, asyncio.TimeoutError, RuntimeError):
                await ws.close()

        sender = asyncio.create_task(supervise_clouds())
        try:
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    data = json.loads(msg.data)
                    if not isinstance(data, dict):
                        raise ValueError('Expected an object')
                    if data.get('type') == 'visibility':
                        if type(data.get('visible')) is not bool:
                            raise ValueError('Expected boolean visibility')
                        if data['visible'] and not visible and hasattr(bridge, 'latest_cloud_sequence'):
                            resume_after = bridge.latest_cloud_sequence() + 1
                            minimum_sequence = resume_after
                        visible = data['visible']
                        update_demand()
                        changed.set()
                        continue
                    if data.get('type') == 'configure':
                        new_mode, version = data.get('public_mode'), data.get('generation')
                        if not isinstance(new_mode, bool) or type(version) is not int or version < 0:
                            raise ValueError('Invalid display mode/generation')
                        if version > generation:
                            mode, generation = new_mode, version
                            if hasattr(bridge, 'latest_cloud_sequence'):
                                minimum_sequence = max(resume_after, bridge.latest_cloud_sequence())
                    elif data.get('type') == 'cloud_ack':
                        if pending and data.get('sequence') == pending['sequence'] and data.get('generation') == pending['generation']:
                            pending = None
                    else:
                        raise ValueError('Unknown cloud command')
                    update_demand()
                    changed.set()
                except (ValueError, TypeError):
                    await ws.close(code=1008, message=b'Invalid cloud command')
        finally:
            if hasattr(bridge, 'set_cloud_demand'):
                bridge.set_cloud_demand(demand_client, False)
            if hasattr(bridge, 'remove_cloud_listener'):
                bridge.remove_cloud_listener(demand_client)
            sender.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await sender
            app['sockets'].discard(ws)
        return ws

    async def index(_):
        return web.FileResponse(root/'index.html', headers={'Cache-Control':'no-cache'})

    async def shutdown(_):
        await asyncio.gather(*(ws.close(code=1001) for ws in list(app['sockets'])))
    app.on_shutdown.append(shutdown)
    app.router.add_get('/ws', socket)
    app.router.add_get('/ws/cloud', cloud_socket)
    app.router.add_get('/', index)
    app.router.add_static('/', root, show_index=False)
    return app


def main():
    rclpy.init()
    bridge = Bridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    def spin():
        try:
            if bridge.ros_recovery_enabled:
                # A finite wait also avoids leaving the executor asleep
                # indefinitely after a missed notification; no polling ROS API.
                while rclpy.ok():
                    executor.spin_once(timeout_sec=.2)
            else:
                executor.spin()
        except ExternalShutdownException:
            pass
        except Exception as exc:
            if bridge.ros_recovery_enabled and rclpy.ok():
                recover_web_process(bridge, 'ROS executor failed: '+repr(exc))
            raise
    worker = threading.Thread(target=spin, daemon=True)
    worker.start()
    bridge.get_logger().info(f'Web ROI editor: http://{bridge.host}:{bridge.port} (forward port in VS Code)')
    try:
        web.run_app(make_app(bridge), host=bridge.host, port=bridge.port, handle_signals=True, access_log=None)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        worker.join(timeout=3)
        executor.shutdown(timeout_sec=2)
        bridge.close_cloud_worker()
        bridge.destroy_node()


if __name__ == '__main__':
    main()
