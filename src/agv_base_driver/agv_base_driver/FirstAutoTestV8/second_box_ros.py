"""ROS I/O for the isolated second-box test; no vehicle commands."""
import threading
import time
import copy
import math
import struct


def decode_cloud_timing(raw):
    """CDR1 CustomMsg header/span without deserializing 20k Python points."""
    import numpy as np
    if len(raw) < 16 or raw[:2] not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('不支持的点云序列化格式')
    endian = '<' if raw[1] == 1 else '>'
    sec, nano, frame_size = struct.unpack_from(endian+'iII', raw, 4)
    if nano >= 1000000000 or frame_size < 1 or frame_size > len(raw)-16:
        raise ValueError('点云头部时间或坐标系长度无效')
    # CDR alignment is relative to the end of the four-byte encapsulation.
    pos = 4+((16+frame_size-4+7)//8)*8
    timebase, point_num = struct.unpack_from(endian+'QI', raw, pos)
    pos += 16  # timebase, point_num, lidar_id and rsvd[3]
    count, = struct.unpack_from(endian+'I', raw, pos)
    pos += 4
    if count != point_num or count > 1000000 or (count and pos+(count-1)*20+19 > len(raw)):
        raise ValueError('点云点数与序列化内容不匹配')
    offsets = np.ndarray((count,), dtype=endian+'u4', buffer=raw, offset=pos, strides=(20,))
    maximum = int(offsets.max()) if count else 0
    stamp = sec+nano/1e9
    return dict(stamp=stamp, timebase=timebase, max_offset_ns=maximum,
                span_s=maximum/1e9, point_num=point_num,
                header_timebase_agree=abs(timebase/1e9-stamp) < 1e-6,
                clock_basis='driver_clock_unverified')


class TestRos:
    def __init__(self, target, *, read_only=False):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import Bool, String
        from livox_ros_driver2.msg import CustomMsg
        from mid360_obstacle_avoidance.msg import SecondBoxMotion, SecondBoxDetectionState
        from mid360_obstacle_avoidance.msg import DynamicRoiState, VehiclePoseInput
        from mid360_obstacle_avoidance.srv import SetDynamicRoiMode

        self.rclpy, self.target, self.Bool = rclpy, tuple(target), Bool
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('second_box_test_monitor', context=self.context)
        self.lock = threading.Lock()
        self.stopping = threading.Event()
        self.error = None
        self.pose = self.dynamic = self.detection_snapshot = None
        self.detectors = {}
        self.motion_observations = dict(clouds={}, diagnostics={}, guard=None)
        self.motion_type = SecondBoxMotion
        self.motion_publisher = None
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        live = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
        self.node.create_subscription(VehiclePoseInput, '/mid360_obstacle_avoidance/vehicle_pose', self._pose, live)
        self.node.create_subscription(DynamicRoiState, '/mid360_obstacle_avoidance/dynamic_roi_state', self._dynamic, latched)
        self.node.create_subscription(SecondBoxDetectionState,
            '/mid360_obstacle_avoidance/second_box_detection_state', self._detection, latched)
        self.publishers = {}
        for key, prefix in (('3d', '/mid360_obstacle_avoidance'), ('suspended143', '/suspended_143'),
                            ('suspended110', '/suspended_110')):
            self.node.create_subscription(Bool, prefix + '/detection_enabled',
                                          lambda m, n=key: self._enabled(n, m), latched)
            if not read_only:
                self.publishers[key] = self.node.create_publisher(Bool, prefix + '/enable_detection', live)
        self.service_type = SetDynamicRoiMode
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, topic in (('143', '/livox/lidar'), ('110', '/livox/lidar_192_168_1_110')):
            self.node.create_subscription(CustomMsg, topic,
                lambda raw, n=name: self._cloud_stamp(raw, n), best_effort, raw=True)
        for name, prefix in (('3d', '/mid360_obstacle_avoidance'),
                             ('143', '/suspended_143'), ('110', '/suspended_110')):
            self.node.create_subscription(String, prefix+'/roi_diagnostics',
                lambda m, n=name: self._diagnostic(m, n), latched)
        self.service = None if read_only else self.node.create_client(
            SetDynamicRoiMode, '/mid360_obstacle_avoidance/set_dynamic_roi_mode')
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        try:
            while not self.stopping.is_set():
                self.executor.spin_once(timeout_sec=.1)
        except Exception as exc:
            if not self.stopping.is_set():
                self.error = exc

    def _cloud_stamp(self, raw, name):
        try:
            value = decode_cloud_timing(raw)
        except (ValueError, struct.error):
            return
        with self.lock:
            received=time.time()
            self.motion_observations['clouds'][name] = dict(
                value, received=received, monotonic=time.monotonic(),
                observed_header_age_s=received-value['stamp'],
                nominal_after_last_point_s=received-value['stamp']-value['span_s'])

    def _diagnostic(self, msg, name):
        import json
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.motion_observations['diagnostics'][name] = value

    def record_guard(self, state):
        with self.lock:
            self.motion_observations['guard'] = copy.deepcopy(state)

    def observations(self):
        with self.lock:
            value = copy.deepcopy(self.motion_observations)
            value.update(target=list(self.target), dynamic=copy.deepcopy(self.dynamic))
        # ROS uses NaN for uninitialised derived values; JSON logs use explicit null.
        def clean(v):
            if isinstance(v, float) and not math.isfinite(v): return None
            if isinstance(v, dict): return {k:clean(x) for k,x in v.items()}
            if isinstance(v, (list, tuple)): return [clean(x) for x in v]
            return v
        return clean(value)

    def publish_motion(self, value):
        if self.motion_publisher is None:
            self.motion_publisher = self.node.create_publisher(self.motion_type,
                '/mid360_obstacle_avoidance/second_box_motion', 1)
        msg = self.motion_type()
        msg.motion_start = value.get('motion_start', 'rolling')
        for key in ('source_id', 'sequence', 'session_id', 'target_version', 'map_id', 'mode', 'motion_start',
                    'input_source', 'reason', 'valid', 'qualified', 'raw_remaining',
                    'estimated_remaining', 'feedback_speed', 'uncertainty_m',
                    'clock_uncertainty_s', 'source_age_s', 'qualification_id', 'stage', 'anchor_age_s', 'window_displacement_m', 'stopped_displacement_m', 'timing_error_s', 'map_time_basis', 'wheel_time_basis'):
            if key in value: setattr(msg, key, value[key])
        sec = math.floor(value['stamp'])
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, int((value['stamp']-sec)*1e9)
        msg.header.frame_id = 'controller_map'
        self.motion_publisher.publish(msg)

    def _pose(self, m):
        value = dict(received=time.monotonic(), acquisition=m.acquisition_seconds, valid=m.valid,
                     binding_invalidated=m.binding_invalidated, map_id=m.map_id,
                     reference_point=m.reference_point, x=m.x, y=m.y, frame_id=m.header.frame_id,
                     localization_state=m.localization_state, reason=m.reason)
        if value['frame_id'] != 'controller_map' or value['localization_state'] not in (2, 6):
            value['valid'] = False
        with self.lock: self.pose = value

    def _dynamic(self, m):
        value = dict(received=time.monotonic(), direct_pose=m.direct_pose, holding_pose=m.holding_pose, enabled=m.enabled, fault=m.fault,
                     evaluation_valid=m.evaluation_valid, mode=m.mode, map_id=m.map_id,
                     motion_health=m.motion_health, remaining_valid=m.remaining_valid,
                     session_id=m.session_id, box_index=m.box_index, phase=m.phase,
                     target_version=m.target_version,
                     remaining_distance=m.remaining_distance, effective_max_x=m.effective_max_x,
                     target_x=float(self.target[0]), target_y=float(self.target[1]),
                     geometry_verified=m.geometry_verified, pose_semantics_verified=m.pose_semantics_verified,
                     config_revision=m.config_revision, reason=m.reason)
        value.update(context_age=m.context_age, pose_age=m.pose_age)
        with self.lock:
            self.dynamic = value
            self._attach_detection()

    def _detection(self, m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
        with self.lock:
            self.detection_snapshot = dict(valid=m.valid, remaining_valid=m.remaining_valid, session_id=m.session_id,
                target_version=m.target_version, map_id=m.map_id, cloud_stamp=stamp,
                position_source=m.position_source, motion_source=m.motion_source,
                motion_sequence=m.motion_sequence, remaining=m.remaining_distance,
                max_x=m.max_x, uncertainty_m=m.uncertainty_m, timebase=m.timebase,
                max_offset_ns=m.max_offset_ns, cloud_span_s=m.cloud_span_s,
                header_timebase_agree=m.header_timebase_agree)
            self._attach_detection()

    def _attach_detection(self):
        # Both callbacks hold self.lock; reject a latched frame from an old task.
        if not self.dynamic or not self.detection_snapshot:
            return
        d, s = self.dynamic, self.detection_snapshot
        if (d['session_id'],d['target_version'],d['map_id']) != (s['session_id'],s['target_version'],s['map_id']):
            d['detection_snapshot'] = None
            return
        d['detection_snapshot'] = dict(s, age_s=time.time()-s['cloud_stamp'])

    def _enabled(self, name, m):
        with self.lock: self.detectors[name] = (bool(m.data), time.monotonic())

    def inputs(self):
        if self.error is not None:
            raise RuntimeError('ROS监听线程异常：' + str(self.error))
        with self.lock:
            return (dict(self.pose) if self.pose else None,
                    dict(self.dynamic) if self.dynamic else None)

    def detection_state(self, name):
        with self.lock: value = self.detectors.get(name)
        if value is None or time.monotonic() - value[1] > 1:
            return None
        return value[0]

    def pause_heads(self):
        for name in ('suspended143', 'suspended110'):
            self.set_detection(name, False)

    def set_detection(self, name, enabled):
        msg = self.Bool(); msg.data = bool(enabled)
        self.publishers[name].publish(msg)

    def heads_paused(self):
        return all(self.detection_state(name) is False for name in ('suspended143', 'suspended110'))

    def publisher_counts(self):
        return {key: self.node.count_publishers('/mid360_obstacle_avoidance/' + key)
                for key in ('loading_context', 'vehicle_pose')}

    def set_dynamic(self, enabled, *, expected_session=None, expected_version=None):
        _, state = self.inputs()
        if not state or time.monotonic() - state['received'] > 1:
            raise RuntimeError('动态检测状态不可用')
        if expected_session is not None and (state['session_id'] != expected_session or
                (expected_version is not None and state['target_version'] != expected_version)):
            raise RuntimeError('动态范围已属于其他会话或目标，拒绝切换')
        if enabled and (not state['geometry_verified'] or not state['pose_semantics_verified']):
            raise RuntimeError('安装几何或控制器定位语义尚未现场核实')
        if not self.service.wait_for_service(timeout_sec=2):
            raise RuntimeError('动态检测服务不可用')
        request = self.service_type.Request()
        request.enabled, request.expected_revision = enabled, state['config_revision']
        future = self.service.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3):
            raise TimeoutError('动态检测切换未确认')
        response = future.result()
        if not response.success or response.state.enabled is not enabled:
            raise RuntimeError('动态检测切换失败：' + response.message)
        if expected_session is not None and response.state.session_id != expected_session:
            raise RuntimeError('动态检测返回了其他会话，必须检查状态')
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            current = self.inputs()[1]
            if (current and current['enabled'] is enabled and
                    current['config_revision'] == response.state.config_revision and
                    (expected_session is None or current['session_id'] == expected_session)):
                return response
            time.sleep(.02)
        raise TimeoutError('动态检测状态回读未确认')

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError('ROS监听线程未停止；保留上下文以避免并发销毁')
        self.executor.shutdown(timeout_sec=2)
        self.node.destroy_node()
        self.context.shutdown()
