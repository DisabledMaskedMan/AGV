"""Safety state machine for a second-box test, independent of ROS transport."""
import time

from .second_box_policy import validated_telemetry


class Supervisor:
    def __init__(self, guard, detector, token, *, map_id, session, version, start_pose, clock=time.monotonic, motion_start='rolling', direct_pose=False):
        self.guard, self.detector, self.token = guard, detector, token
        self.map_id, self.session, self.start_pose, self.clock = map_id, session, start_pose, clock
        self.version = version
        self.direct_pose = direct_pose
        self.last_pose = None
        if motion_start not in ('rolling', 'immediate'):
            raise ValueError('无效的运动接管模式')
        self.motion_start = motion_start
        self.failure = None

    def step(self, pose, dynamic, motion=None):
        try:
            now = self.clock()
            if self.direct_pose:
                if pose and pose.get('valid') and not pose.get('binding_invalidated'):
                    self.last_pose = dict(pose)
                elif pose and pose.get('binding_invalidated'):
                    raise ValueError('车辆定位或地图绑定已失效')
                pose = self.last_pose
            data = validated_telemetry(pose, dynamic, now=now, expected_map=self.map_id,
                                       expected_session=self.session, expected_version=self.version,
                                       start_pose=self.start_pose, direct_pose=self.direct_pose)
            if motion is not None:
                allowed = (motion.get('stage') == 'tracking' if self.motion_start == 'immediate'
                           else motion.get('stage') in ('waiting', 'tracking') and motion.get('qualified'))
                reason = str(motion.get('reason') or '')
                temporary_input_gap = (self.motion_start == 'immediate' and
                    motion.get('stage') == 'fault' and not motion.get('valid') and
                    any(key in reason for key in ('超时', '未就绪', '未更新', '只读')))
                if motion.get('mode') == 'on' and (not motion.get('valid') or not allowed) and not temporary_input_gap:
                    raise RuntimeError('第二箱运动估计失效：'+str(motion.get('reason')))
                data['motion'] = motion
            state = self.guard.heartbeat(self.token, data)
            if not state.get('armed') or not state.get('selected', {}).get('3d'):
                raise RuntimeError('货箱三维避障或全局监控已关闭，测试停止')
            return data
        except Exception as exc:
            self.failure = str(exc)
            try:
                self.guard.abort('第二箱监控异常：' + self.failure)
            finally:
                raise
