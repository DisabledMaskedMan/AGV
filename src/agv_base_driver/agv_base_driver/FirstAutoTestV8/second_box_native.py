"""Native controller ROS candidate input, isolated from qualification of TABLE.

TF broadcast stamps are validity times, not localization acquisition times.
This adapter preserves that distinction and never grants live qualification.
"""
from bisect import bisect_right
from collections import deque
import copy
import json
import math
import queue
import threading
import time

from .diagnostics.native_motion_timing import rigid_point, source_stamp
from .second_box_sampling import ControllerSampler, InputsNotReady, LOG_SCHEMA

ALGORITHM = 'native_tf_odom_v1_shadow'


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('原始ROS输入含无效数值')
    return float(value)


def quaternion(q):
    values = [number(q[k]) for k in ('x', 'y', 'z', 'w')]
    norm = math.sqrt(sum(v*v for v in values))
    if abs(norm-1) > .001:
        raise ValueError('原始ROS姿态四元数未归一化')
    return [v/norm for v in values]


def composed_yaw(transform, pose):
    ax, ay, az, aw = quaternion(transform['rotation'])
    bx, by, bz, bw = quaternion(pose['orientation'])
    x = aw*bx+ax*bw+ay*bz-az*by
    y = aw*by-ax*bz+ay*bw+az*bx
    z = aw*bz+ax*by-ay*bx+az*bw
    w = aw*bw-ax*bx-ay*by-az*bz
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


class NativeBuffer:
    """Consume in arrival order. Never pair with TF that has not arrived yet."""
    def __init__(self):
        self.transforms = deque()
        self.last_odom = self.last_tf = None
        self.last_clock = None
        self.stale_dropped = 0
        self.sequence_gaps = 0
        self.started = False
        self.zero_history = deque()

    def feed(self, message, wall, mono):
        number(wall); number(mono)
        if self.last_clock:
            dw, dm = wall-self.last_clock[0], mono-self.last_clock[1]
            if dm < 0 or abs(dw-dm) > .02:
                raise ValueError('原始ROS接收主机时钟跳变')
        self.last_clock = wall, mono
        if message.get('op') == 'status' and message.get('level') == 'error':
            raise ValueError('控制器ROS桥拒绝订阅：'+str(message.get('message')))
        if message.get('op') != 'publish':
            return None
        msg = message.get('msg', {})
        topic = message.get('topic')
        if topic == '/tf':
            for item in msg.get('transforms', []):
                if (item.get('header', {}).get('frame_id'), item.get('child_frame_id')) != ('map','odom'):
                    continue
                stamp = source_stamp(item['header'])
                # Only startup cached messages may be discarded. Later stale
                # input is a fault, not a silent refresh of an old transform.
                if wall-stamp > .3:
                    if self.started:
                        raise ValueError('地图TF接收的是过期消息')
                    self.stale_dropped += 1
                    continue
                if stamp-wall > .1:
                    raise ValueError('地图TF与主机时间相差超过0.1秒')
                transform = item['transform']
                quaternion(transform['rotation'])
                for v in transform['translation'].values(): number(v)
                if self.last_tf:
                    if stamp < self.last_tf[0]:
                        raise ValueError('地图TF源时间倒退')
                    if stamp == self.last_tf[0]:
                        if transform != self.last_tf[1]:
                            raise ValueError('同一TF时间对应不同变换')
                        continue
                self.transforms.append((stamp, copy.deepcopy(transform), mono))
                self.last_tf = stamp, copy.deepcopy(transform)
                while len(self.transforms)>1 and stamp-self.transforms[0][0] > 3.:
                    self.transforms.popleft()
            return None
        if topic != '/odom':
            return None
        if (msg.get('header', {}).get('frame_id'), msg.get('child_frame_id')) != ('odom','base_link'):
            raise ValueError('原始里程计坐标系不匹配')
        stamp = source_stamp(msg['header'])
        if wall-stamp > .3:
            if self.started:
                raise ValueError('原始里程计接收的是过期消息')
            self.stale_dropped += 1
            return None
        if stamp-wall > .02:
            raise ValueError('里程计时间超前主机超过0.02秒')
        seq = msg['header']['seq']
        if type(seq) is not int or not 0 <= seq < 2**32:
            raise ValueError('原始里程计序号无效')
        pose = msg['pose']['pose']
        quaternion(pose['orientation'])
        xyz = [number(pose['position'][k]) for k in ('x','y','z')]
        speed = number(msg['twist']['twist']['linear']['x'])
        angular = number(msg['twist']['twist']['angular']['z'])
        if self.last_odom:
            pt, ps, pp, previous_msg = self.last_odom
            if stamp < pt:
                raise ValueError('原始里程计源时间倒退')
            if stamp == pt:
                if msg != previous_msg:
                    raise ValueError('相同里程计时间对应不同内容')
                return None
            dt = stamp-pt
            if dt > .15:
                raise ValueError('原始里程计输入缺口超过0.15秒')
            delta = (seq-ps) % 2**32
            if delta == 0 or delta >= 2**31:
                raise ValueError('原始里程计序号倒退或重启')
            self.sequence_gaps += max(0, delta-1)
            if math.dist(xyz, pp) > .03+2*dt:
                raise ValueError('原始里程计跳变或重置')
        self.last_odom = stamp, seq, xyz, copy.deepcopy(msg)
        if abs(speed)<=.005 and abs(angular)<=.005:
            self.zero_history.append((stamp,xyz))
            while self.zero_history and stamp-self.zero_history[0][0] > .3:
                self.zero_history.popleft()
        else:
            self.zero_history.clear()
        drift = max((math.dist(xyz[:2],p[:2]) for t,p in self.zero_history), default=0.)
        warning = ('里程计自身零速反馈与位移不一致；不能据此确认底盘停稳' if drift>.005 else '')
        index = bisect_right([t[0] for t in self.transforms],stamp)-1
        if index < 0 or stamp-self.transforms[index][0] > .1:
            if self.started:
                raise ValueError('里程计时刻没有已到达且不晚于它的地图TF')
            return None
        tf_stamp, transform, tf_received = self.transforms[index]
        if mono-tf_received > .3:
            raise ValueError('地图TF接收超过0.3秒未更新')
        position = rigid_point(transform, pose['position'])
        yaw = composed_yaw(transform,pose)
        self.started = True
        return dict(stamp=stamp, received_wall=wall, monotonic=mono,
            source_sequence=seq, odom=copy.deepcopy(msg), transform=copy.deepcopy(transform),
            tf_stamp=tf_stamp, tf_age_s=stamp-tf_stamp, position=position, yaw=yaw,
            speed=speed, angular_speed=angular, stopped_displacement_m=drift,
            diagnostic_warning=warning, stale_dropped=self.stale_dropped,
            source_sequence_gaps=self.sequence_gaps)


class NativeSampler(ControllerSampler):
    """ROS reader owns one socket; status and parameters retain separate sockets."""
    def __init__(self, url, stop, native_url):
        super().__init__(url, stop)
        self.native_url = native_url
        self.buffer = NativeBuffer()
        self.samples = queue.Queue(maxsize=128)
        self.reader_error = None
        self.threads.append(threading.Thread(target=self._receive, daemon=True, name='box2-native-ros'))

    def _receive(self):
        ws = None
        try:
            import websocket
            ws = websocket.create_connection(self.native_url, timeout=.2)
            for topic, typ in (('/odom','nav_msgs/Odometry'),('/tf','tf2_msgs/TFMessage')):
                ws.send(json.dumps(dict(op='subscribe',topic=topic,type=typ,queue_length=1)))
            while not self.stop.is_set():
                try:
                    raw = ws.recv()
                except websocket.WebSocketTimeoutException:
                    continue
                wall, mono = time.time(), time.monotonic()
                value = self.buffer.feed(json.loads(raw),wall,mono)
                if value:
                    try:
                        self.samples.put_nowait(value)
                    except queue.Full as exc:
                        raise ValueError('原始里程计处理队列溢出') from exc
        except Exception as exc:
            self.reader_error = str(exc)
        finally:
            if ws:
                ws.close(timeout=0)

    def read_motion(self):
        if self.reader_error:
            raise ValueError('原始ROS读取退出：'+self.reader_error)
        try:
            native = self.samples.get(timeout=.15)
        except queue.Empty as exc:
            raise InputsNotReady('等待原始里程计与地图TF配对') from exc
        if time.monotonic()-native['monotonic'] > .15:
            raise ValueError('原始里程计处理积压超过0.15秒')
        with self.lock:
            status, params = copy.deepcopy(self.status), copy.deepcopy(self.parameters)
            se, pe = self.status_error, self.parameter_error
        if status is None:
            raise InputsNotReady('状态输入尚未就绪：'+str(se or '等待首次返回'))
        if time.monotonic()-status['timing']['end'] > .5:
            raise ValueError('状态输入接收超过0.5秒未更新')
        s = status['value']
        return dict(schema=LOG_SCHEMA, native=native, status=s,
            status_timing=status['timing'], parameter_sample=params, parameter_error=pe,
            map_id=str(s['statuCode'])+':'+s['pos']['mapname'],
            stamp=native['stamp'], monotonic=native['monotonic'])


class NativeEstimator:
    def __init__(self, target, map_id):
        self.target, self.map_id = tuple(target), map_id
        self.u = (-math.cos(target[2]),-math.sin(target[2]))
        self.stage, self.error = 'waiting', None
        self.candidates = 0
        self.previous_transform = None
        self.stop_displacement = 0.
        self.warnings_seen = []

    def distance(self, p):
        return sum((self.target[i]-p[i])*self.u[i] for i in (0,1))

    def update(self, s):
        if self.error:
            raise ValueError(self.error)
        try:
            return self._update(s)
        except Exception as exc:
            self.stage, self.error = 'fault', str(exc)
            raise

    def _update(self, s):
        if s['map_id'] != self.map_id:
            raise ValueError('原始ROS运动采样地图绑定变化')
        n = s['native']; p = n['position']; d = self.distance(p)
        yaw_error = abs(math.remainder(n['yaw']-self.target[2],2*math.pi))
        cross = -(p[0]-self.target[0])*self.u[1]+(p[1]-self.target[1])*self.u[0]
        aligned = yaw_error<=math.radians(3) and abs(cross)<=.05
        changed = n['transform'] != self.previous_transform
        correction = 0.
        if changed and self.previous_transform:
            prior = rigid_point(self.previous_transform,n['odom']['pose']['pose']['position'])
            correction = self.distance(prior)-d
        # TF restamping does not count as a new correction. This is a shadow
        # entry candidate, not proof of three new localization measurements.
        if self.stage == 'waiting':
            if not aligned or not 0<=d<=2:
                self.candidates = 0
            elif changed:
                self.candidates += 1
                if self.candidates>=3:
                    self.stage = 'tracking'
        elif not aligned:
            raise ValueError('原始补点跟踪方向或横向偏差超限')
        self.previous_transform = copy.deepcopy(n['transform'])
        warning = n['diagnostic_warning']
        if abs(correction)>.02:
            warning += ('；' if warning else '')+'地图变换校正超过0.02米'
        if warning and warning not in self.warnings_seen:
            self.warnings_seen.append(warning)
        self.stop_displacement = n['stopped_displacement_m']
        # Do not freeze pose merely because twist is zero. No velocity
        # integration/extrapolation is used; unchanged odom/TF stays unchanged.
        raw_pose = s['status'].get('pos',{})
        raw = self.distance([number(raw_pose['x']),number(raw_pose['y'])])
        return dict(stage=self.stage,valid=True,qualified=False,input_source='native_odom_tf',
            reason='原始ROS旁路；控制器时钟与TF测量语义尚未验证'+('；'+warning if warning else ''),
            raw_remaining=raw,raw_position_basis='getAgvStatus_cache',estimated_remaining=d,
            compensation_m=raw-d,predicted_max_x=min(2.205,1.52+d),
            feedback_speed=n['speed']*(math.cos(n['yaw'])*self.u[0]+math.sin(n['yaw'])*self.u[1]),
            uncertainty_m=.03,clock_uncertainty_s=-1.,source_age_s=max(0.,n['received_wall']-n['stamp']),
            stamp=n['stamp'],qualification_id='',source_timestamp_known=True,
            map_time_basis='controller_tf_broadcast_unverified',wheel_time_basis='controller_odom_stamp',
            timing_error_s=-1.,anchor_age_s=n['tf_age_s'],anchor_stamp=n['tf_stamp'],
            window_displacement_m=0.,stopped_displacement_m=self.stop_displacement,
            map_match_residual_m=abs(correction),entry_samples=self.candidates,
            diagnostic_warning=warning,diagnostic_warnings_seen=list(self.warnings_seen),
            feedback_alignment_valid=False,feedback_timing_reason='底盘状态没有测量时间，零速仅为odom自身反馈',
            native_source_sequence=n['source_sequence'],stale_dropped=n['stale_dropped'],
            source_sequence_gaps=n['source_sequence_gaps'],native_position=list(p),native_yaw=n['yaw'],
            clock_error_bound_s=None,tf_measurement_age_s=None)
