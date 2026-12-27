"""Switch the external ROS pedestrian detector once per box."""
import time

from ..core.loading_safety import LoadingSafetyError
from . import fork_motion

TOPIC = '/person_detect'


class PersonDetection:
    def __init__(self, ws, zone, map_name, recorder):
        from .. import runtime
        import rclpy
        from rclpy.context import Context
        from std_msgs.msg import Bool

        self.ws, self.zone, self.map_name = ws, zone, map_name
        self.recorder, self.message = recorder, Bool
        self.phase, self.box, self.last_pose = 'off', None, None
        self.needs_off = False
        self.context = None
        self.node = runtime.ros_node
        self.publisher = None
        try:
            if self.node is None:
                self.context = Context()
                rclpy.init(context=self.context)
                self.node = rclpy.create_node('six_box_person_detection', context=self.context)
            self.publisher = self.node.create_publisher(Bool, TOPIC, 10)
            deadline = time.monotonic() + 2.0
            while not self.publisher.get_subscription_count() and time.monotonic() < deadline:
                time.sleep(.05)
            self._require_subscriber()
        except BaseException:
            self.close()
            raise

    def _require_subscriber(self):
        if not self.publisher.get_subscription_count():
            raise LoadingSafetyError(f'{TOPIC} 没有匹配的 Bool 订阅端')

    def _publish(self, enabled, pose, *, reason):
        if enabled:
            self._require_subscriber()
            # A publish failure can leave delivery uncertain.
            self.needs_off = True
        self.publisher.publish(self.message(data=enabled))
        if not enabled:
            self.needs_off = False
        print(f'[视觉行人检测] 第{self.box}箱 {reason} 位置={pose} '
              f'已向 {TOPIC} 发布 {enabled}', flush=True)
        if self.recorder is not None:
            self.recorder.record_event('person_detection_published', phase='loading_safety',
                                       box_index=self.box, topic=TOPIC, enabled=enabled,
                                       pose=pose, reason=reason)

    def _pose(self):
        from ..table_api import get_agv_status
        status = get_agv_status(self.ws, timeout=.5)
        fork_motion.localization_dimension(status)
        if (status.get('pos') or {}).get('mapname') != self.map_name:
            raise LoadingSafetyError('视觉检测期间底盘地图与门口坐标不符')
        if status.get('statuCode') != self.localization_code:
            raise LoadingSafetyError('视觉检测期间底盘定位模式改变')
        self.last_pose = fork_motion.read_pose(self.ws)
        return self.last_pose

    def begin(self, box, start):
        if self.phase not in ('off', 'done') or self.needs_off:
            raise LoadingSafetyError('上一箱视觉检测未关闭')
        from ..table_api import get_agv_status
        status = get_agv_status(self.ws, timeout=.5)
        fork_motion.localization_dimension(status)
        if (status.get('pos') or {}).get('mapname') != self.map_name:
            raise LoadingSafetyError('视觉检测开始时底盘地图与门口坐标不符')
        self.localization_code = status.get('statuCode')
        self.box, self.phase, self.last_pose = box, 'waiting', start
        self._require_subscriber()

    def _poll(self, returning):
        try:
            self._require_subscriber()
            pose = self._pose()
            depth, offset = self.zone.project(pose)
            if 0 <= depth <= self.zone.outside and not self.zone.within_width(offset):
                raise LoadingSafetyError('视觉检测期间实际路线超出门宽')
            if not returning:
                if self.phase == 'waiting' and depth <= self.zone.outside:
                    if depth <= 0 or not self.zone.within_width(offset):
                        raise LoadingSafetyError('进库漏过视觉开启区或超出门宽')
                    self._publish(True, pose, reason='进库')
                    self.phase = 'on'
                elif self.phase == 'on' and depth > self.zone.outside + .05:
                    raise LoadingSafetyError('进库开启视觉后反向离开门口区域')
            elif self.phase == 'on' and depth > self.zone.outside:
                self._publish(False, pose, reason='退库')
                self.phase = 'done'
            elif self.phase == 'done' and depth < self.zone.outside - .05:
                raise LoadingSafetyError('关闭视觉后重新进入门口区域')
        except Exception as exc:
            raise LoadingSafetyError(f'第{self.box}箱视觉门口控制失败: {exc}') from exc

    def wrap(self, on_poll, *, returning=False):
        def poll(ws):
            self._poll(returning)
            if on_poll is not None:
                on_poll(ws)
        wait = getattr(on_poll, 'wait_if_paused', None)
        if wait is not None:
            poll.wait_if_paused = wait
        return poll

    def at_dropoff(self):
        if self.phase != 'on':
            raise LoadingSafetyError('到20点时未在门口发布视觉检测启动')
        self._require_subscriber()

    def finish_box(self):
        if self.phase != 'done':
            raise LoadingSafetyError('退库结束时未越过视觉检测关闭边界')

    def abort(self):
        if self.needs_off:
            fork_motion.confirm_parked(self.ws)
            self._publish(False, self.last_pose, reason='异常停车后清理')
            from rclpy.duration import Duration
            self.publisher.wait_for_all_acked(Duration(seconds=.2))

    def close(self):
        try:
            if self.node is not None:
                if self.context is None and self.publisher is not None:
                    self.node.destroy_publisher(self.publisher)
                elif self.context is not None:
                    self.node.destroy_node()
        finally:
            if self.context is not None:
                self.context.try_shutdown()
