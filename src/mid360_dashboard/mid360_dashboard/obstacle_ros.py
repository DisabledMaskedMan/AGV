"""Lazy task ROS adapter; uses existing pose/detection outputs, never raw clouds."""
import copy
import math
import threading
import time
from .obstacle_control import ControlError


class DynamicTask:
    def __init__(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.event_handler import SubscriptionEventCallbacks, PublisherEventCallbacks
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from mid360_obstacle_avoidance.msg import LoadingRoiContext, DynamicRoiState, SecondBoxDetectionState
        from mid360_obstacle_avoidance.srv import SetDynamicRoiMode
        self.lock, self.stop = threading.Lock(), threading.Event()
        self.state, self.pose, self.detection, self.task = None, None, None, None
        self.error, self.sequence, self.publisher = None, 0, None
        self.context = Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node('obstacle_control_task', context=self.context)
        self.context_type, self.service_type = LoadingRoiContext, SetDynamicRoiMode
        self.publisher_events = PublisherEventCallbacks(use_default_callbacks=False)
        subscription_events = SubscriptionEventCallbacks(use_default_callbacks=False)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(DynamicRoiState, '/mid360_obstacle_avoidance/dynamic_roi_state', self.on_state, latched,event_callbacks=subscription_events)
        self.node.create_subscription(SecondBoxDetectionState, '/mid360_obstacle_avoidance/second_box_detection_state', self.on_detection, latched,event_callbacks=subscription_events)
        self.service = self.node.create_client(SetDynamicRoiMode, '/mid360_obstacle_avoidance/set_dynamic_roi_mode')
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.spin, name='obstacle-control-ros', daemon=True)
        self.thread.start()

    def spin(self):
        try:
            observed_at = -1.0
            # These are control/readback observations, not coordinate calculations.
            # Observe at the same 5 Hz as SDK status; publish task validity at 10 Hz.
            while not self.stop.is_set():
                started=time.monotonic()
                self.publish()
                if started-observed_at >= .19:
                    for _ in range(3): self.executor.spin_once(timeout_sec=0)
                    observed_at = started
                self.stop.wait(max(0,.1-(time.monotonic()-started)))
        except Exception as exc:
            if not self.stop.is_set(): self.error = str(exc)

    def on_state(self, m):
        keys = ('enabled', 'direct_pose', 'holding_pose', 'geometry_verified', 'pose_semantics_verified',
                'mode', 'fault', 'evaluation_valid', 'remaining_valid', 'reason', 'session_id',
                'target_version', 'box_index', 'phase', 'map_id', 'remaining_distance',
                'effective_max_x', 'manual_max_x', 'config_revision', 'effective_sequence', 'pose_age', 'context_age')
        with self.lock: self.state = dict({k:getattr(m,k) for k in keys}, received=time.monotonic())

    def on_detection(self, m):
        with self.lock:
            stamp = m.header.stamp.sec+m.header.stamp.nanosec/1e9
            if self.detection and all(self.detection[k] == v for k,v in (
                    ('cloud_stamp',stamp),('session_id',m.session_id),('target_version',m.target_version))):
                return  # State-timer repeats are not a newly received cloud.
            self.detection = dict(valid=m.valid, session_id=m.session_id, target_version=m.target_version,
                map_id=m.map_id, max_x=m.max_x, remaining=m.remaining_distance, position_source=m.position_source,
                cloud_stamp=stamp, received=time.monotonic())

    def snapshot(self):
        with self.lock:
            value = copy.deepcopy(self.state or {})
            detection = copy.deepcopy(self.detection)
        now = time.monotonic()
        if value:
            value['age_s'] = now-value.pop('received')
            # Preserve the engine's real pose age; this status receipt is not a new coordinate.
            age=value.get('pose_age')
            value['pose'] = dict(map_id=value.get('map_id'),
                age_s=None if age is None else age+value['age_s'],
                valid=isinstance(age,(int,float)) and math.isfinite(age) and not value.get('fault'))
        if detection and all(detection.get(k) == value.get(k) for k in ('session_id','target_version','map_id')):
            detection['age_s'] = now-detection.pop('received')
            value['detection'] = detection
        if self.error: value['error'] = self.error
        def clean(x):
            if isinstance(x, float) and not math.isfinite(x): return None
            if isinstance(x, dict): return {k:clean(v) for k,v in x.items()}
            return x
        return clean(value)

    def wait(self, predicate, description, timeout=5):
        end = time.monotonic()+timeout
        while time.monotonic() < end:
            if self.error: raise RuntimeError(self.error)
            value = self.snapshot()
            if predicate(value): return value
            if self.stop.wait(.02): raise RuntimeError('ROS任务已关闭')
        raise TimeoutError(description)

    def prepare(self, session_id, spec):
        state = self.wait(lambda s:s and s.get('age_s', 99)<1, '未收到动态检测状态')
        if state['enabled']: raise ControlError('已有动态模式，不接管现有任务', 'conflict')
        if not state['geometry_verified'] or not state['pose_semantics_verified']:
            raise ControlError('现有安装几何或定位语义尚未核实')
        # Discovery can lag initial state delivery; require a quiet publisher graph.
        self.wait(lambda _:self.node.count_publishers('/mid360_obstacle_avoidance/vehicle_pose') == 1, '定位发布者数量须为1')
        if self.node.count_publishers('/mid360_obstacle_avoidance/loading_context'):
            raise ControlError('已有其他任务发布者，拒绝冲突', 'conflict')
        self.initial_revision = state['config_revision']
        self.bound_at = time.monotonic()
        with self.lock:
            self.task = dict(session_id=session_id, target_version=1, box_index=spec['box_index'],
                phase=spec['phase'], map_id=spec['map_id'], point18=spec['point18'], point20=spec['point20'],
                direct_pose=spec['box_index']==2, valid=True, reference_point='controller_table_0x100', reason='')
            self.publisher = self.node.create_publisher(self.context_type, '/mid360_obstacle_avoidance/loading_context', 1,event_callbacks=self.publisher_events)
        self.wait(lambda s:s.get('session_id') == session_id and s.get('target_version') == 1 and
            (spec['box_index'] not in (2,4,6) or spec['phase'] not in ('loading','unloading','loading_min') or s.get('remaining_distance') is not None) and s.get('map_id') == spec['map_id'] and
            s.get('pose',{}).get('valid') and s['pose']['map_id'] == spec['map_id'] and
            s['pose']['age_s'] < min(1, time.monotonic()-self.bound_at) and not s.get('fault'), '等待新任务的新有效坐标超时')
        # The detector increments once when it accepts this new task binding.
        if self.snapshot()['config_revision'] != self.initial_revision+1:
            raise RuntimeError('任务准备期间配置已变化，请重新绑定')

    def publish(self):
        with self.lock:
            if not self.task or not self.publisher: return
            self.sequence += 1
            value, publisher = dict(self.task, sequence=self.sequence), self.publisher
        msg = self.context_type(**value)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'controller_map'
        publisher.publish(msg)

    def mode(self, enabled, *, require_cloud=True):
        state = self.snapshot()
        with self.lock: task = dict(self.task or {})
        if state.get('age_s',99)>1 or any(state.get(k)!=task.get(k) for k in ('session_id','target_version','map_id')):
            raise RuntimeError('动态状态过期或已属于其他任务')
        if state.get('enabled') is enabled:
            if require_cloud:
                self.wait(lambda s:s.get('enabled') is enabled and s.get('evaluation_valid')
                          and not s.get('fault'), 'No valid cloud confirmed under requested ROI')
            return
        if not self.service.wait_for_service(timeout_sec=2): raise RuntimeError('动态服务不可用')
        request = self.service_type.Request()
        request.enabled, request.expected_revision = enabled, state['config_revision']
        future = self.service.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _:done.set())
        if not done.wait(3): raise TimeoutError('动态切换未确认')
        response = future.result()
        if not response.success or response.state.enabled is not enabled or response.state.session_id != task['session_id']:
            raise RuntimeError('动态切换失败：'+response.message)
        self.wait(lambda s:s.get('enabled') is enabled and s.get('config_revision') == response.state.config_revision and
            s.get('session_id') == task['session_id'], '动态切换回读未确认')
        if require_cloud:
            self.wait(lambda s:s.get('evaluation_valid') and not s.get('fault'), '等待新框的有效点云超时')

    def enable_prepared(self):
        self.mode(True, require_cloud=False)
        # Raw clouds still update geometry while clustering is disabled. Wait for
        # recovery here, at standstill, rather than failing on its first status.
        self.wait(lambda s:s.get('enabled') and not s.get('fault') and s.get('pose',{}).get('valid'),
                  'Prepared loading geometry did not become valid')
    def disable_prepared(self): self.mode(False, require_cloud=False)

    def enable(self): self.mode(True)
    def disable(self): self.mode(False)
    def restore_fixed(self):
        self.mode(False)
        with self.lock: task = dict(self.task)
        self.wait(lambda s: s.get('session_id') == task['session_id'] and not s.get('enabled')
                  and s.get('evaluation_valid') and self.applied_frame(s, 'fixed', s.get('manual_max_x')),
                  '等待固定框的新鲜有效点云')

    @staticmethod
    def applied_frame(state, source, max_x, *, after=-1):
        frame = state.get('detection') or {}
        return (max_x is not None and frame.get('valid') is True and frame.get('position_source') == source
                and frame.get('max_x') == max_x and frame.get('age_s', 99) < .5
                and frame.get('cloud_stamp', -1) > after)

    def hold_minimum(self):
        before = self.snapshot()
        with self.lock:
            if self.task['phase'] not in ('loading_min', 'hold_min'):
                raise ControlError('当前任务未启用第二箱最小框')
            self.task['phase'] = 'hold_min'
            session_id = self.task['session_id']
        after = (before.get('detection') or {}).get('cloud_stamp', -1)
        self.wait(lambda s: s.get('session_id') == session_id and s.get('enabled') is True
                  and s.get('phase') == 'hold_min' and s.get('mode') == 'held'
                  and s.get('evaluation_valid') and self.applied_frame(s, 'held', s.get('effective_max_x'), after=after),
                  '等待第二箱最小框的新鲜有效点云')

    def set_phase(self, phase):
        with self.lock: self.task['phase'] = phase
        self.wait(lambda s:s.get('phase')==phase and not s.get('fault') and s.get('evaluation_valid'), '阶段更新未确认')

    def close(self, success):
        if self.stop.is_set(): return
        with self.lock:
            if self.task: self.task.update(phase='complete' if success else 'fault', valid=bool(success),
                reason='' if success else 'Program session aborted')
        self.publish()
        time.sleep(.12)
        self.stop.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive(): raise RuntimeError('ROS线程未停止')
        self.executor.shutdown(timeout_sec=2)
        self.node.destroy_node()
        self.context.shutdown()
