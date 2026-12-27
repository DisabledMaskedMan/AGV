"""Read-only motion sampling, bounded estimates and evidence for box-two tests.

All controller requests in this module are reads. A qualification file is explicit
calibration evidence, not an automatic conclusion drawn from fresh HTTP replies.
"""
from collections import deque
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid


from .second_box_sampling import (
    PARAMETERS, LOG_SCHEMA, request, sample_controller, ControllerSampler,
    InputsNotReady, AsyncMotionLog,
)

# Test profile acceleration bound; also account for motion while the latest
# feedback happens to be zero during starting/stopping.
ACCELERATION_BOUND = 1.0


def write_display_state(directory, session, guard_instance, estimate):
    """No ownership tokens; gateway validates session/instance and sample age."""
    temporary = Path(directory)/'motion_display.tmp'
    fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as f:
        json.dump(dict(session_id=session, guard_instance=guard_instance, motion=estimate),
                  f, ensure_ascii=False, allow_nan=False)
    os.replace(temporary, Path(directory)/'motion_display.json')


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)




ALGORITHM = 'rolling_map_v3_timing'


def qualification(path, map_id, target, required_distance=0):
    d = json.loads(Path(path).read_text())
    expected = d.pop('qualification_id', None)
    digest = hashlib.sha256(json.dumps(d, sort_keys=True, allow_nan=False).encode()).hexdigest()
    if expected != digest or d.get('schema') != 2 or d.get('algorithm') != ALGORITHM or d.get('eligible') is not True:
        raise ValueError('新版滚动锚点运动校验证据无效或尚未通过；旧报告不能启用')
    if d.get('map_id') != map_id or d.get('target') != list(target):
        raise ValueError('运动校验证据与地图或目标不匹配')
    for key in ('map_delay_s', 'wheel_delay_s', 'map_time_error_s', 'wheel_time_error_s',
                'clock_error_s', 'map_error_m', 'wheel_error_m', 'window_error_m',
                'max_speed_m_s', 'max_acceleration_m_s2'):
        if not finite(d.get(key)) or d[key] < 0:
            raise ValueError('运动校验字段无效：'+key)
    if (d.get('source') != 'wheel' or not .9 <= d.get('scale', 0) <= 1.1 or
            d['window_error_m'] >= .02 or d['map_error_m']+d['wheel_error_m'] >= .02 or
            d['clock_error_s'] > .02 or d['wheel_delay_s'] > .1 or d['max_acceleration_m_s2'] > ACCELERATION_BOUND or
            d.get('window_count', 0) < 20 or not d.get('reference_sha256') or
            not d.get('timing_evidence_id') or d.get('validated_window_s') != 1.3):
        raise ValueError('输入来源、独立窗口测量或时间校验未通过')
    d['qualification_id'] = digest
    return d


def stopped_feedback(s):
    speed=s['status'].get('agvSpeed', {})
    return (s['status'].get('movement')==0 and abs(s['table']['20'][0])<=.005 and
            all(finite(speed.get(k)) and abs(speed[k])<=.005 for k in ('x','t')))


def observe_standstill(history, s, stamp):
    if not stopped_feedback(s):
        history.clear()
        return 0.
    w=s['table']['60']
    history.append((stamp,list(w)))
    while history and stamp-history[0][0]>.3+1e-6: history.popleft()
    return max((math.hypot(w[0]-v[0],w[1]-v[1]) for _,v in history),default=0.)


class Estimator:
    """Rolling map anchors; time alignment never inferred by matching positions.

    Missing source clocks use *separate* measured map/wheel delays. In shadow,
    receipt times only give a visibly unqualified candidate, never a certificate.
    """
    def __init__(self, target, map_id, *, evidence=None, timing=None, diagnostic_only=False):
        self.target, self.map_id, self.evidence = tuple(target), map_id, evidence
        self.diagnostic_only = diagnostic_only
        self.diagnostic_warnings = []
        self.diagnostic_warnings_seen = []
        self.timing = evidence or timing
        self.u = (-math.cos(target[2]), -math.sin(target[2]))
        self.anchor = self.previous = None
        self.history, self.pending, self.stopped = deque(), deque(), deque()
        self.feedback_history = deque()
        self.speed_history = deque()
        self.last_status_stamp = None
        self.error = None
        self.stage = 'waiting'
        self.candidates = 0
        self.last_map = self.last_wheel = None
        self.last_map_change = self.last_wheel_change = None
        self.last_map_stamp = None
        self.frozen = None
        self.stop_displacement = 0.
        self.anchor_residual = 0.

    def raw_distance(self, p):
        return sum((self.target[i]-p[i])*self.u[i] for i in (0, 1))

    def cross_track(self, p):
        return -(p[0]-self.target[0])*self.u[1]+(p[1]-self.target[1])*self.u[0]

    def fail(self, reason):
        self.stage, self.error = 'fault', reason
        raise ValueError(reason)

    def update(self, s):
        self.diagnostic_warnings = []
        if self.error:
            raise ValueError(self.error)
        try:
            return self._update(s)
        except Exception as exc:
            self.stage, self.error = 'fault', str(exc)
            raise

    def consistency_warning(self, reason):
        # Shadow candidates never control the detector. Keep observing a full
        # route when feedback disagrees; strict replay and on still fail closed.
        if not self.diagnostic_only:
            raise ValueError(reason)
        self.diagnostic_warnings.append(reason)
        if reason not in self.diagnostic_warnings_seen:
            self.diagnostic_warnings_seen.append(reason)

    def measurement_time(self, s, source):
        stamp = s.get(source+'_stamp')
        meta = s.get('sources', {}).get(source, {})
        if stamp is None:
            stamp = meta.get('source_stamp')
        if stamp is not None:
            if not finite(stamp) or stamp > s['stamp']+.02 or s['stamp']-stamp > 1.3:
                raise ValueError(source+'源时间戳无效')
            return stamp, 'source_stamp'
        # Different channels have different observation intervals. Even a
        # shared TABLE batch does not establish simultaneous acquisition.
        observed = meta.get('observation_midpoint', s['stamp'])
        delay = self.timing[source+'_delay_s'] if self.timing else 0.
        basis = 'receipt_unverified' if s.get('schema') == LOG_SCHEMA else 'legacy_receipt_unverified'
        return observed-delay, 'verified_delay' if self.timing else basis

    def feedback_time(self, s, source):
        meta = s.get('sources', {}).get(source, {})
        stamp = s.get(source+'_stamp', meta.get('source_stamp'))
        if stamp is not None:
            if not finite(stamp) or stamp > s['stamp']+.02 or s['stamp']-stamp > 1.3:
                raise ValueError(source+'反馈源时间戳无效')
            return stamp
        ev = self.timing or {}
        delay, error = ev.get(source+'_delay_s'), ev.get(source+'_time_error_s')
        if not (finite(delay) and 0 <= delay <= 1.3 and finite(error) and 0 <= error <= .02
                and ev.get('feedback_timing_evidence_id')):
            return None
        if source == 'status':
            observed = meta.get('observation_midpoint')
            if observed is None and s.get('status_timing'):
                t = s['status_timing']
                observed = (t['wall_start']+t['wall_end'])/2
        else:
            observed = meta.get('observation_midpoint', s['stamp'])
        return observed-delay if finite(observed) else None

    def aligned_feedback(self, s, wt, wheel_basis):
        """Compare feedback at its measured time, never at fresh receipt time."""
        ft, st = self.feedback_time(s, 'feedback'), self.feedback_time(s, 'status')
        if ft is not None:
            if self.speed_history and ft < self.speed_history[-1][0]:
                raise ValueError('反馈速度时间戳倒退')
            value = s['table']['20'][0]
            if not self.speed_history or ft > self.speed_history[-1][0]:
                self.speed_history.append((ft, value))
            elif value != self.speed_history[-1][1]:
                raise ValueError('相同反馈时间戳对应不同速度')
            while len(self.speed_history)>1 and ft-self.speed_history[1][0] > 3.:
                self.speed_history.popleft()
        if ft is None or st is None or wheel_basis not in ('source_stamp', 'verified_delay'):
            self.stopped.clear()
            return False, False, '反馈时序不确定：缺少轮式、速度或状态的测量时间依据'
        if self.last_status_stamp is not None and st < self.last_status_stamp:
            raise ValueError('状态反馈时间戳倒退')
        # Freshly received status can describe an older physical instant.
        # Query BOTH wheel and feedback speed at that instant.
        try:
            aw, _ = self.wheel_at(st)
            v = None
            for i, (t, speed) in enumerate(self.speed_history):
                if abs(t-st) < 1e-6:
                    v = speed
                    break
                if t > st and i:
                    t0, v0 = self.speed_history[i-1]
                    if t-t0 > .15:
                        raise ValueError('反馈历史间隔超过0.15秒')
                    v = v0+(speed-v0)*(st-t0)/(t-t0)
                    break
            if v is None or abs(ft-wt) > .02 or wt-st > .15:
                raise ValueError('反馈时刻未被运动历史覆盖或两路相差过大')
        except ValueError as exc:
            self.stopped.clear()
            return False, False, '反馈时序不确定：'+str(exc)
        aligned = copy.deepcopy(s)
        aligned['table']['60'], aligned['table']['20'] = aw, [v]
        if self.last_status_stamp != st:
            self.stop_displacement = observe_standstill(self.stopped, aligned, st)
        self.last_status_stamp = st
        # A stop measured in the past must not freeze a vehicle that has since
        # started moving. The latest wheel and speed are independently checked.
        displacement = math.hypot(s['table']['60'][0]-aw[0], s['table']['60'][1]-aw[1])
        stopped = stopped_feedback(aligned) and abs(s['table']['20'][0]) <= .005 and displacement <= .005
        return True, stopped, ''

    def wheel_at(self, stamp):
        if not self.history or stamp < self.history[0][0]-1e-6:
            raise ValueError('地图时刻超出三秒轮式历史，无法时间对齐')
        # Status and map queries interleave and need not be chronological.
        # A deque index also moves when its oldest sample is pruned. Walk the
        # bounded history once, and interpolate only inside a verified bracket.
        previous = None
        for t, p in self.history:
            if abs(t-stamp) < 1e-6:
                return list(p), 0.
            if t > stamp and previous is not None:
                t0, p0 = previous
                gap = t-t0
                if gap > .15:
                    raise ValueError('轮式历史间隔超过0.15秒')
                ratio = (stamp-t0)/gap
                return [p0[0]+ratio*(p[0]-p0[0]), p0[1]+ratio*(p[1]-p0[1]),
                        p0[2]+ratio*math.remainder(p[2]-p0[2], 2*math.pi)], gap*gap/8
            previous = (t, p)
        raise ValueError('地图时刻尚未有对应轮式输入')

    def position(self, w, anchor=None):
        a = anchor or self.anchor
        dx, dy = w[0]-a['wheel'][0], w[1]-a['wheel'][1]
        angle = a['map'][2]-a['wheel'][2]
        scale = self.evidence['scale'] if self.evidence else 1.

        # 优化：缓存三角函数计算结果（角度变化时才重新计算）
        cache_key = (id(a), angle)
        if not hasattr(self, '_trig_cache') or self._trig_cache_key != cache_key:
            self._trig_cache_key = cache_key
            self._trig_cache = (math.cos(angle), math.sin(angle))

        cos_angle, sin_angle = self._trig_cache
        return [a['map'][0]+scale*(cos_angle*dx-sin_angle*dy),
                a['map'][1]+scale*(sin_angle*dx+cos_angle*dy),
                a['map'][2]+math.remainder(w[2]-a['wheel'][2], 2*math.pi)]

    def _update(self, s):
        if s['map_id'] != self.map_id:
            raise ValueError('运动采样地图绑定变化')
        p, w, speed = s['table']['100'], s['table']['60'], s['table']['20'][0]
        if not all(finite(x) for x in [*p, *w, speed, s['stamp'], s['monotonic']]):
            raise ValueError('非有限运动输入')
        now, raw = s['monotonic'], self.raw_distance(p)
        wt, wb = self.measurement_time(s, 'wheel')
        mt, mb = self.measurement_time(s, 'map')
        ev = self.evidence
        if self.previous:
            dt = now-self.previous['monotonic']
            if dt <= 0 or dt > .5:
                raise ValueError('运动采样时间不连续')
            if abs((s['stamp']-self.previous['stamp'])-dt) > .02:
                raise ValueError('主机时钟跳变')
            pw = self.previous['table']['60']
            step = math.hypot(w[0]-pw[0], w[1]-pw[1])
            if step > .03+2*dt or abs(math.remainder(w[2]-pw[2], 2*math.pi)) > .05+dt:
                raise ValueError('轮式坐标跳变或重置')
            if self.stage == 'tracking' and ev and step > abs(speed)*dt+.02:
                raise ValueError('轮式单次位移与反馈速度不一致或发生小幅重置')
        if self.history and wt < self.history[-1][0]:
            raise ValueError('轮式源时间戳倒退')
        if not self.history or wt > self.history[-1][0]:
            self.history.append((wt, list(w)))
        elif w != self.history[-1][1]:
            raise ValueError('相同轮式时间戳对应不同位置')
        while len(self.history)>1 and wt-self.history[1][0] > 3.:
            self.history.popleft()
        if self.last_wheel is None or math.hypot(w[0]-self.last_wheel[0], w[1]-self.last_wheel[1]) > .0001:
            self.last_wheel, self.last_wheel_change = list(w), now
        # Two *feedback* sources and movement state; 0x40 is deliberately absent.
        status_speed=s['status'].get('agvSpeed', {})
        if not all(finite(status_speed.get(k)) for k in ('x','t')):
            raise ValueError('控制器运动状态反馈速度缺失或无效')
        aligned, stopped, feedback_reason = self.aligned_feedback(s, wt, wb)
        if not aligned:
            self.stop_displacement = 0.
            if ev:
                raise ValueError(feedback_reason)
            # Unverified shadow estimates may continue, but do not diagnose
            # physical standstill drift using a cached zero-speed status.
        if self.stop_displacement > .005:
            self.consistency_warning('停稳与轮式位移矛盾：0.3秒窗口位移超过5毫米')
        if not stopped: self.frozen = None
        self.feedback_history.append((wt, list(w), speed))
        while len(self.feedback_history)>1 and wt-self.feedback_history[0][0]>.3+1e-6:
            self.feedback_history.popleft()
        if self.stage == 'tracking':
            prior_pos = self.position(w)
            if abs(math.remainder(prior_pos[2]-self.target[2],2*math.pi)) > math.radians(3):
                raise ValueError('补点跟踪期间转向超过3度')
            if abs(self.cross_track(prior_pos)) > .05:
                raise ValueError('补点跟踪横向偏差超过0.05米')
            feedback = list(self.feedback_history)
            if aligned and len(feedback)>1 and wt-feedback[0][0]>=.2:
                fx=fy=0.
                for (t0,w0,v0),(t1,w1,v1) in zip(feedback,feedback[1:]):
                    fx+=(v0*math.cos(w0[2])+v1*math.cos(w1[2]))*.5*(t1-t0)
                    fy+=(v0*math.sin(w0[2])+v1*math.sin(w1[2]))*.5*(t1-t0)
                scale=ev['scale'] if ev else 1.
                if math.hypot(scale*(w[0]-feedback[0][1][0])-fx,
                              scale*(w[1]-feedback[0][1][1])-fy) > .02:
                    self.consistency_warning('0.3秒轮式位移与0x20反馈速度方向或距离不一致')
            if ev and self.previous:
                dt=now-self.previous['monotonic']
                if abs(speed-self.previous['table']['20'][0])/dt > ACCELERATION_BOUND+1e-6:
                    raise ValueError('反馈加速度超出已验证传播误差模型')
        changed = (self.last_map is None or math.hypot(p[0]-self.last_map[0],p[1]-self.last_map[1]) > 1e-6 or
                   abs(math.remainder(p[2]-self.last_map[2], 2*math.pi)) > 1e-6)
        if changed:
            if self.last_map_stamp is not None and mt <= self.last_map_stamp:
                raise ValueError('新地图测量的时间戳倒退')
            self.last_map, self.last_map_change, self.last_map_stamp = list(p), now, mt
            eligible = (0 < raw <= 2. and abs(self.cross_track(p)) <= .05 and
                        abs(math.remainder(p[2]-self.target[2], 2*math.pi)) <= math.radians(3))
            if self.stage == 'waiting':
                self.candidates = self.candidates+1 if eligible else 0
                if not eligible: self.pending.clear()
            self.pending.append(dict(stamp=mt, map=list(p), candidate=eligible,
                                     enter=self.stage=='waiting' and self.candidates >= 3))
        while self.pending and self.pending[0]['stamp'] <= wt+1e-6:
            new = self.pending.popleft()
            if self.stage == 'waiting' and not new['enter']:
                continue
            aw, interpolation_error = self.wheel_at(new['stamp'])
            if self.anchor:
                expected = self.position(aw)
                self.anchor_residual = math.hypot(expected[0]-new['map'][0], expected[1]-new['map'][1])
                if ev and self.anchor_residual > .02:
                    raise ValueError('新地图与时间对齐轮式锚点不一致，禁止回跳')
            self.anchor = dict(map=new['map'], wheel=aw, stamp=new['stamp'], error=interpolation_error)
            self.stage = 'tracking'
        self.previous = copy.deepcopy(s)
        yaw = self.position(w)[2] if self.anchor else p[2]
        approach_speed = speed*(math.cos(yaw)*self.u[0]+math.sin(yaw)*self.u[1])
        if stopped: approach_speed = 0.
        age = max(0., wt-self.anchor['stamp']) if self.anchor else 0.
        uncertainty = .03
        timing_error = 0.
        if ev:
            rtt = (s['table_timing']['end']-s['table_timing']['start'])/2
            timing_error = ev['map_time_error_s']+ev['wheel_time_error_s']+ev['clock_error_s']+2*rtt
            uncertainty = ev['map_error_m']+ev['wheel_error_m']+abs(speed)*timing_error+.5*ACCELERATION_BOUND*timing_error**2
            if self.anchor: uncertainty += self.anchor['error']
        estimated, window, freeze_error = raw, 0., 0.
        if self.stage == 'tracking':
            recent = [pw for pt,pw in self.history if wt-pt <= .3]
            wheel_moving = any(math.hypot(w[0]-pw[0], w[1]-pw[1]) > .005 for pw in recent)
            moving = not stopped and (abs(speed) > .005 or abs(status_speed['x']) > .005 or wheel_moving)
            if moving and age > 1.3:
                raise ValueError('运动中地图锚点超过1.3秒')
            if not stopped and abs(speed) > .02 and now-self.last_wheel_change > .15:
                raise ValueError('车辆运动但轮式坐标停止更新')
            pos = self.position(w)
            if abs(math.remainder(pos[2]-self.target[2], 2*math.pi)) > math.radians(3):
                raise ValueError('补点跟踪期间转向超过3度')
            if abs(self.cross_track(pos)) > .05:
                raise ValueError('补点跟踪横向偏差超过0.05米')
            estimated = self.raw_distance(pos)
            if stopped:
                if self.frozen is None: self.frozen = estimated
                freeze_error=abs(estimated-self.frozen)
                uncertainty+=freeze_error
                estimated = self.frozen
            if ev and uncertainty > .02:
                raise ValueError('运动估计误差预算超过0.02米')
            window = self.raw_distance(self.anchor['map'])-estimated
        reason = ('等待末段三次新地图样本' if self.stage == 'waiting' else
                  '' if ev else '旁路估计；输入时序和窗口误差尚未校验')
        if self.diagnostic_warnings:
            reason += '；旁路告警：'+'；'.join(self.diagnostic_warnings)
        if feedback_reason:
            reason += '；'+feedback_reason
        return dict(stage=self.stage, valid=True,
                    qualified=ev is not None and aligned and not self.diagnostic_warnings_seen,
                    feedback_alignment_valid=aligned, feedback_timing_reason=feedback_reason,
                    diagnostic_warning='；'.join(self.diagnostic_warnings),
                    diagnostic_warnings_seen=list(self.diagnostic_warnings_seen),
                    input_source='wheel', reason=reason,
                    raw_remaining=raw, estimated_remaining=estimated, feedback_speed=approach_speed,
                    compensation_m=raw-estimated, predicted_max_x=min(2.205,1.52+estimated),
                    uncertainty_m=uncertainty, clock_uncertainty_s=ev['clock_error_s'] if ev else 0.,
                    source_age_s=max(0., s['stamp']-wt), stamp=wt,
                    qualification_id=ev['qualification_id'] if ev else '',
                    source_timestamp_known=wb==mb=='source_stamp', map_time_basis=mb, wheel_time_basis=wb,
                    freeze_error_m=freeze_error, wheel_to_map_yaw=self.anchor['map'][2]-self.anchor['wheel'][2] if self.anchor else 0.,
                    alignment_interpolation_error_m=self.anchor['error'] if self.anchor else 0.,
                    anchor_age_s=age, anchor_stamp=self.anchor['stamp'] if self.anchor else 0., window_displacement_m=window, stopped_displacement_m=self.stop_displacement,
                    timing_error_s=timing_error, map_match_residual_m=self.anchor_residual,
                    entry_samples=self.candidates, map_unchanged_s=now-self.last_map_change)

class ImmediateEstimator(Estimator):
    """One TABLE map/wheel anchor each second; wheel deltas fill the interval."""
    def __init__(self, target, map_id):
        super().__init__(target, map_id)
        self.anchor_sequence = 0

    def _update(self, s):
        if s['map_id'] != self.map_id:
            raise ValueError('运动采样地图绑定变化')
        w, speed = s['table']['60'], s['table']['20'][0]
        a = s.get('map_anchor')
        if not a or not all(finite(v) for v in [*w, speed, s['stamp'], s['monotonic'],
                                               *a['map'], *a['wheel'], a['stamp'], a['monotonic']]):
            raise ValueError('每秒定位基准或轮式输入无效')
        status_speed = s['status'].get('agvSpeed', {})
        if not all(finite(status_speed.get(k)) for k in ('x', 't')):
            raise ValueError('控制器运动状态反馈速度缺失或无效')
        wt = s['sources']['wheel']['observation_midpoint']
        now = s['monotonic']
        if not finite(wt) or s['stamp']-wt > .15 or wt-s['stamp'] > .02:
            raise ValueError('轮式观测时间无效或过期')
        if self.previous:
            dt = now-self.previous['monotonic']
            if dt <= 0 or dt > .5:
                raise ValueError('运动采样时间不连续')
            if abs((s['stamp']-self.previous['stamp'])-dt) > .02:
                raise ValueError('主机时钟跳变')
            pw = self.previous['table']['60']
            if math.hypot(w[0]-pw[0], w[1]-pw[1]) > .03+2*dt or abs(math.remainder(w[2]-pw[2], 2*math.pi)) > .05+dt:
                raise ValueError('轮式坐标跳变或重置')
            if wt <= self.previous['sources']['wheel']['observation_midpoint']:
                raise ValueError('轮式观测时间戳倒退')
        age = now-a['monotonic']
        if age < -.02 or age > 1.5:
            raise ValueError('0x100基准读取超过1.5秒未更新或时间倒退')
        if type(a['sequence']) is not int or a['sequence'] < self.anchor_sequence:
            raise ValueError('0x100读取序号倒退')
        if a['sequence'] != self.anchor_sequence:
            if self.anchor and a['stamp'] <= self.anchor['stamp']:
                raise ValueError('0x100新基准时间戳倒退')
            correction = [0., 0.]
            if self.anchor:
                expected = self.position(a['wheel'])
                correction = [a['map'][i]-expected[i] for i in (0, 1)]
            self.anchor_residual = math.hypot(*correction)
            self.anchor_correction = correction
            self.anchor = dict(map=list(a['map']), wheel=list(a['wheel']), stamp=a['stamp'],
                               monotonic=a['monotonic'], error=0.)
            self.anchor_sequence = a['sequence']
        elif self.anchor and (a['map'] != self.anchor['map'] or a['wheel'] != self.anchor['wheel'] or
                              a['stamp'] != self.anchor['stamp'] or a['monotonic'] != self.anchor['monotonic']):
            raise ValueError('同一0x100读取序号的基准发生变化')
        if self.anchor is None:
            raise ValueError('缺少首次0x100定位基准')
        if self.last_wheel is None or math.hypot(w[0]-self.last_wheel[0], w[1]-self.last_wheel[1]) > .0001:
            self.last_wheel, self.last_wheel_change = list(w), now
        if abs(speed) > .02 and now-self.last_wheel_change > .15:
            raise ValueError('车辆运动但轮式坐标停止更新')
        pos = self.position(w)
        raw, estimated = self.raw_distance(a['map']), self.raw_distance(pos)
        self.stage = 'tracking'
        self.previous = copy.deepcopy(s)
        return dict(stage='tracking', valid=True, qualified=False, motion_start='immediate',
                    feedback_alignment_valid=False, feedback_timing_reason='TABLE请求中点；采集时延未校验',
                    input_source='wheel', reason='每秒0x100校正 + 轮式增量补点；观测时序未校验',
                    raw_remaining=raw, estimated_remaining=estimated,
                    feedback_speed=speed*(math.cos(pos[2])*self.u[0]+math.sin(pos[2])*self.u[1]),
                    compensation_m=raw-estimated, predicted_max_x=min(2.205, 1.52+estimated),
                    uncertainty_m=.03, clock_uncertainty_s=0., source_age_s=max(0., s['stamp']-wt), stamp=wt,
                    qualification_id='', source_timestamp_known=False,
                    map_time_basis='receipt_unverified', wheel_time_basis='receipt_unverified',
                    anchor_age_s=age, anchor_stamp=a['stamp'], anchor_sequence=self.anchor_sequence,
                    estimated_position=pos, anchor_correction_xy=self.anchor_correction,
                    map_match_residual_m=self.anchor_residual,
                    window_displacement_m=raw-estimated, stopped_displacement_m=0., timing_error_s=-1.,
                    diagnostic_warning='', diagnostic_warnings_seen=[], map_unchanged_s=age)


class MotionMonitor:
    def __init__(self, url, target, map_id, *, mode='shadow', evidence=None,
                 session_id='', version=0, output=None, publish=None, observations=None,
                 motion_input='table', native_url='ws://192.168.31.7:9090', motion_start='rolling'):
        if motion_input not in ('table', 'native'):
            raise ValueError('未知运动输入')
        if motion_input == 'native' and (mode != 'shadow' or evidence is not None):
            raise ValueError('原始ROS输入仅支持shadow验证；TABLE校验报告不适用')
        if motion_start not in ('rolling', 'immediate') or (motion_start == 'immediate' and motion_input != 'table'):
            raise ValueError('immediate补点仅支持TABLE轮式输入')
        # immediate uses receipt-time anchors and explicitly remains unqualified.
        # Its validity/freshness protections stay active; rolling keeps its own checks.
        self.url, self.mode, self.publish = url, mode, publish
        self.motion_input, self.native_url = motion_input, native_url
        self.motion_start = motion_start
        self.algorithm = ALGORITHM
        if motion_input == 'native':
            from .second_box_native import NativeEstimator, ALGORITHM as NATIVE_ALGORITHM
            self.estimator = NativeEstimator(target, map_id)
            self.algorithm = NATIVE_ALGORITHM
        elif motion_start == 'immediate':
            self.estimator = ImmediateEstimator(target, map_id)
            self.algorithm = 'table_1hz_anchor_wheel_v1'
        else:
            self.estimator = Estimator(target, map_id, evidence=evidence,
                                       diagnostic_only=mode == 'shadow')
        self.session, self.version = session_id, version
        self.source = uuid.uuid4().hex
        self.output, self.observations = output, observations
        self.lock, self.stopping = threading.Lock(), threading.Event()
        self.latest, self.expected_parameters = None, None
        self.expected_since = float('inf')
        self.parameters_overridden = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def expect_parameters(self, values):
        with self.lock:
            self.expected_parameters = {k.lower():v for k,v in values.items()}
            self.expected_since = time.monotonic()

    def snapshot(self):
        with self.lock:
            result = copy.deepcopy(self.latest)
        if result and time.monotonic()-result['received'] > .3:
            result.update(stage='fault', valid=False, reason='运动输入超过0.3秒未更新')
        return result

    def run(self):
        sampler, log = None, None
        sequence, prepared = 0, False
        startup = time.monotonic()
        try:
            if self.output:
                log = AsyncMotionLog(self.output, self.observations)
            if self.motion_input == 'native':
                from .second_box_native import NativeSampler
                sampler = NativeSampler(self.url, self.stopping, self.native_url)
            else:
                sampler = (ControllerSampler(self.url, self.stopping, map_period=1.)
                           if self.motion_start == 'immediate' else ControllerSampler(self.url, self.stopping))
            sampler.start()
            while not self.stopping.is_set():
                start = time.monotonic()
                sequence += 1
                s, expected = None, None
                try:
                    s = sampler.read_motion()
                    prepared = True
                    with self.lock:
                        expected = copy.deepcopy(self.expected_parameters)
                        expected_since = self.expected_since
                    ps = s.get('parameter_sample')
                    if expected and ps and ps['timing']['start'] >= expected_since:
                        if any(abs(ps['value'][k][0]-v) > 1e-5 for k,v in expected.items()):
                            self.parameters_overridden = True
                    if expected and time.monotonic()-expected_since > 2.5:
                        if not ps or ps['timing']['start'] < expected_since or time.monotonic()-ps['timing']['end'] > 2.5:
                            raise ValueError('测试运动参数回读超过2.5秒未更新')
                    value = self.estimator.update(s)
                except InputsNotReady as exc:
                    # Startup may wait for the first status, but motion reads
                    # continue independently at 20Hz. Later loss is a fault.
                    if not prepared and time.monotonic()-startup < (2. if self.motion_input == 'native' else .5):
                        self.stopping.wait(max(0., .05-(time.monotonic()-start)))
                        continue
                    value = self._fault(str(exc))
                except Exception as exc:
                    value = self._fault(str(exc))
                value.update(mode=self.mode, motion_start=self.motion_start, source_id=self.source, sequence=sequence,
                             session_id=self.session, target_version=self.version,
                             map_id=self.estimator.map_id, received=time.monotonic(),
                             parameters_overridden=self.parameters_overridden,
                             logging_complete=log.complete if log else True,
                             dropped_records=log.dropped if log else 0,
                             logging_error=log.error if log else None)
                if not value['logging_complete']:
                    value.update(qualified=False, reason='运动记录不完整：日志丢记录或写入失败')
                if self.mode == 'on' and self.parameters_overridden:
                    value.update(stage='fault', valid=False, qualified=False,
                                 reason='测试运动参数被覆盖，主动补偿的运动误差假设失效')
                with self.lock:
                    self.latest = copy.deepcopy(value)
                # A publisher error must be visible, not silently stop the loop.
                if self.publish:
                    self.publish(value)
                if log:
                    log.submit(dict(schema=LOG_SCHEMA, algorithm=self.algorithm, sample=s,
                                    estimate=value, target=list(self.estimator.target),
                                    expected_parameters=copy.deepcopy(expected)))
                # Native reads block for the next source sample, preserving
                # ~38Hz source cadence instead of throttling it to TABLE's 20Hz.
                if self.motion_input == 'table' and self.motion_start == 'rolling':
                    self.stopping.wait(max(0., .05-(time.monotonic()-start)))
                elif not value['valid']:
                    self.stopping.wait(.05)
        except Exception as exc:
            with self.lock:
                self.latest = dict(stage='fault', valid=False, qualified=False,
                    reason='运动采样线程退出：'+str(exc), mode=self.mode, received=time.monotonic())
        finally:
            cleanup_errors = []
            for resource in (sampler, log):
                if resource:
                    try:
                        resource.close()
                    except Exception as exc:
                        cleanup_errors.append(str(exc))
            if log and not log.complete:
                cleanup_errors.append('运动记录不完整：'+str(log.error or '日志队列丢记录'))
                with self.lock:
                    if self.latest:
                        self.latest.update(logging_complete=False, dropped_records=log.dropped,
                                           logging_error=log.error, qualified=False)
            if cleanup_errors:
                with self.lock:
                    self.latest = dict(self.latest or {}, stage='fault', valid=False, qualified=False,
                        reason='；'.join(cleanup_errors), mode=self.mode, received=time.monotonic())

    def _fault(self, reason):
        self.estimator.error, self.estimator.stage = reason, 'fault'
        return dict(stage='fault', valid=False, qualified=False, input_source='', reason=reason,
                    stopped_displacement_m=self.estimator.stop_displacement,
                    stamp=time.time(), source_age_s=0.)

    def close(self):
        self.stopping.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive():
            raise RuntimeError('运动采样线程未退出')
        if self.latest and self.latest.get('logging_complete') is False:
            raise RuntimeError('运动记录不完整：'+str(self.latest.get('logging_error') or '日志队列丢记录'))


def analyze(path, *, measured_travel=None, source_latency=None, clock_error=None,
            measurement_error=.01, source='auto', reference=None,
            map_delay=None, wheel_delay=None, map_time_error=None, wheel_time_error=None,
            timing_evidence_id=None, feedback_delay=None, status_delay=None,
            feedback_time_error=None, status_time_error=None, feedback_timing_evidence_id=None):
    """Replay v3 and audit *every* overlapping <=1.3 s wheel window.

    Endpoint distance and the legacy shared latency are diagnostic only. An
    independent timestamped reference and separate measured timing bounds are
    mandatory for an eligible report. No position-based lag fitting is done.
    """
    raw = Path(path).read_bytes()
    rows = [json.loads(line) for line in raw.splitlines()]
    if any((r.get('sample') or {}).get('native') for r in rows):
        raise ValueError('原始ROS记录必须使用native重放；不能生成TABLE校验报告')
    samples = [r['sample'] for r in rows if r.get('sample')]
    if len(samples) < 20:
        raise ValueError('至少需要20个有效同步样本')
    target = next((r.get('target') or (r.get('observations') or {}).get('target') for r in rows
                   if r.get('target') or (r.get('observations') or {}).get('target')), None)
    if not target:
        raise ValueError('记录缺少绑定目标')
    reasons = []
    def reject(reason):
        if reason not in reasons: reasons.append(reason)
    if source not in ('auto','wheel'):
        reject('新版仅校验地图锚点加短时轮式增量；旧map来源报告不能启用')
    timing = dict(map_delay_s=map_delay, wheel_delay_s=wheel_delay,
                  map_time_error_s=map_time_error, wheel_time_error_s=wheel_time_error)
    timing_valid = all(finite(v) and 0 <= v <= 1.3 for v in timing.values()) and bool(timing_evidence_id)
    if not timing_valid:
        reject('缺少地图与轮式各自独立验证的延迟、时间误差及依据编号')
        timing = {k:0. for k in timing}
    if timing['wheel_delay_s'] > .1: reject('轮式延迟超过0.1秒短时传播能力')
    feedback_timing = dict(feedback_delay_s=feedback_delay, status_delay_s=status_delay,
                          feedback_time_error_s=feedback_time_error, status_time_error_s=status_time_error)
    feedback_valid = (all(finite(v) and 0 <= v <= (1.3 if 'delay' in k else .02)
                          for k,v in feedback_timing.items()) and bool(feedback_timing_evidence_id))
    if feedback_valid:
        timing.update(feedback_timing, feedback_timing_evidence_id=feedback_timing_evidence_id)
    if not finite(clock_error) or not 0 <= clock_error <= .02:
        reject('缺少≤0.02秒的点云/主机时钟误差验证')
        clock_error = 0.
    replay = Estimator(target, samples[0]['map_id'], timing=timing if timing_valid else None)
    shadow_replay = Estimator(target, samples[0]['map_id'], timing=timing if timing_valid else None,
                              diagnostic_only=True)
    shadow_transitions, shadow_warning_counts = [], {}
    shadow_tracking_samples, shadow_last_stage = 0, None
    transitions, estimates, fault = [], [], None
    max_stopped = 0.
    last_stage = None
    stopped_audit=Estimator(target, samples[0]['map_id'], timing=timing if timing_valid else None,
                            diagnostic_only=True)
    standstill_violations=[]
    previously_violating=False
    for s in samples:
        try:
            observed = shadow_replay.update(s)
        except ValueError as exc:
            observed = dict(stage='fault', reason=str(exc))
        # A consistency warning can precede a hard fault in the same sample.
        # Read the estimator history even when update did not return a value.
        for warning in shadow_replay.diagnostic_warnings_seen:
            if warning not in shadow_warning_counts:
                shadow_warning_counts[warning] = dict(first_stamp=s['stamp'], samples=0)
        for warning in shadow_replay.diagnostic_warnings:
            shadow_warning_counts[warning]['samples'] += 1
        if observed['stage'] != shadow_last_stage:
            shadow_transitions.append(dict(stamp=s['stamp'], stage=observed['stage'],
                                           reason=observed.get('reason', '')))
            shadow_last_stage = observed['stage']
        shadow_tracking_samples += observed['stage'] == 'tracking'
        # Do not turn an un-timed cached zero into a physical stop claim.
        # Run a separate audit even after either main replay has latched.
        try:
            stamp, basis = stopped_audit.measurement_time(s, 'wheel')
            if stopped_audit.history and stamp < stopped_audit.history[-1][0]:
                raise ValueError('停稳审计轮式时间倒退')
            if not stopped_audit.history or stamp > stopped_audit.history[-1][0]:
                stopped_audit.history.append((stamp, s['table']['60']))
            while len(stopped_audit.history)>1 and stamp-stopped_audit.history[1][0] > 3.:
                stopped_audit.history.popleft()
            aligned, _, _ = stopped_audit.aligned_feedback(s, stamp, basis)
            drift = stopped_audit.stop_displacement if aligned else 0.
        except (ValueError, KeyError):
            drift = 0.
        max_stopped=max(max_stopped,drift)
        if drift>.005 and not previously_violating:
            standstill_violations.append(dict(stamp=s['stamp'],displacement_m=drift,
                reason='停稳与轮式位移矛盾'))
        previously_violating=drift>.005
        try:
            v = replay.update(s)
        except ValueError as exc:
            v = dict(stage='fault', valid=False, reason=str(exc), stamp=s['stamp'])
            fault = fault or str(exc)
        if v['stage'] != last_stage:
            transitions.append(dict(stamp=s['stamp'], stage=v['stage'], reason=v.get('reason', '')))
            last_stage = v['stage']
        max_stopped = max(max_stopped, replay.stop_displacement)
        estimates.append((s, v))
    if fault: reject('新版重放故障：'+fault)
    if standstill_violations: reject('停稳与轮式位移矛盾：原始样本0.3秒窗口位移超过5毫米')
    if any(not r.get('sample') for r in rows if r.get('kind') != 'log_summary'): reject('采样存在读取中断')
    summaries = [r for r in rows if r.get('kind') == 'log_summary']
    if any(r.get('logging_complete') is False or r.get('estimate', {}).get('logging_complete') is False for r in rows):
        reject('日志丢记录或写入失败，记录不完整')
    if any(r.get('schema') == LOG_SCHEMA for r in rows) and not summaries:
        reject('新版日志缺少正常关闭摘要，记录可能被截断')
    if any(not v.get('feedback_alignment_valid') for _,v in estimates if v.get('stage') != 'fault'):
        reject('反馈时序不确定：不能用缓存状态判断物理停稳')
    if any(r.get('estimate', {}).get('parameters_overridden') for r in rows): reject('测试运动参数被覆盖')
    if len({s['map_id'] for s in samples}) != 1: reject('地图发生变化')
    tracking = [(s,v) for s,v in estimates if v['stage']=='tracking']
    tracking_travel=sum(math.hypot(b['table']['60'][0]-a['table']['60'][0], b['table']['60'][1]-a['table']['60'][1]) for (a,_),(b,_) in zip(tracking,tracking[1:]))
    if tracking_travel<.2: reject('末段跟踪的运动距离不足0.2米')
    if len(tracking) < 20: reject('末段补点跟踪样本不足20个')
    if tracking and tracking[-1][0]['stamp']-tracking[0][0]['stamp'] < 3.:
        reject('末段跟踪不足3秒，无法验证滚动锚点窗口')
    continuous_stop, has_stop = None, False
    for s in samples:
        q=s['status'].get('agvSpeed', {})
        stopped=(s['status'].get('movement')==0 and abs(s['table']['20'][0])<=.005 and
                 all(finite(q.get(k)) and abs(q[k])<=.005 for k in ('x','t')))
        continuous_stop = (s['stamp'] if continuous_stop is None else continuous_stop) if stopped else None
        if continuous_stop is not None and s['stamp']-continuous_stop >= .3: has_stop=True
    if not has_stop: reject('缺少两处反馈均为零的连续0.3秒停稳对照')
    def intervals(address):
        out, previous, last = [], None, None
        for s in samples:
            p=s['table'][address]
            if previous is None or math.hypot(p[0]-previous[0],p[1]-previous[1])>.0001:
                if last is not None and abs(s['table']['20'][0])>.02: out.append(s['monotonic']-last)
                previous,last=p,s['monotonic']
        return out
    def p95(xs): return sorted(xs)[math.ceil(.95*len(xs))-1] if xs else None
    updates = {a:intervals(a) for a in ('100','60')}
    if len(updates['60']) < 20 or p95(updates['60']) > .15:
        reject('运动轮式有效更新不足或P95间隔超过0.15秒')
    gaps=[b['monotonic']-a['monotonic'] for a,b in zip(samples,samples[1:])]
    if max(gaps) > .15: reject('采样接收间隔超过0.15秒')
    if not any((r.get('observations') or {}).get('clouds') for r in rows): reject('记录缺少同期点云时序')
    ref, refhash, ref_error, ref_time_error = [], '', 0., 0.
    if reference:
        contents=Path(reference).read_bytes(); info=json.loads(contents)
        refhash=hashlib.sha256(contents).hexdigest()
        if (info.get('schema')!=1 or info.get('source')!='independent_measurement' or not info.get('measurement_id') or
                info.get('map_id')!=samples[0]['map_id'] or info.get('target')!=target):
            raise ValueError('独立位移参考缺少来源/编号或地图、目标不匹配')
        ref_error,ref_time_error=info.get('error_m'),info.get('time_error_s')
        if not all(finite(v) and 0<=v<.02 for v in (ref_error,ref_time_error)):
            raise ValueError('独立参考误差/时间误差无效')
        ref=info.get('samples',[])
        if len(ref)<20 or any(not all(finite(r.get(k)) for k in ('stamp','x','y')) for r in ref):
            raise ValueError('独立参考至少20个有限的stamp,x,y样本')
        if any(not 0<b['stamp']-a['stamp']<=.15 for a,b in zip(ref,ref[1:])):
            raise ValueError('独立参考时间必须递增且间隔不超过0.15秒')
    else: reject('缺少带时间戳的独立实测轨迹；整趟终点位移不能验证1.3秒窗口')
    import bisect
    ref_times=[r['stamp'] for r in ref]
    def reference_at(t):
        idx=bisect.bisect_left(ref_times,t)
        if idx<len(ref) and abs(ref_times[idx]-t)<1e-6: return [ref[idx]['x'],ref[idx]['y']]
        if idx==0 or idx==len(ref): raise ValueError('独立参考未覆盖地图/轮式测量时刻')
        a,b=ref[idx-1],ref[idx]; ratio=(t-a['stamp'])/(b['stamp']-a['stamp'])
        return [a[k]+ratio*(b[k]-a[k]) for k in ('x','y')]
    map_error=wheel_error=absolute_error=0.
    windows=0
    checked=[]
    checked_map=None
    if ref and timing_valid:
        try:
            for s,v in tracking:
                rp=reference_at(v['stamp'])
                distance=replay.raw_distance(rp)
                absolute_error=max(absolute_error, abs(v['estimated_remaining']-distance))
                if s['table']['100'] != checked_map:
                    mt,_=replay.measurement_time(s,'map')
                    mp=reference_at(mt)
                    map_error=max(map_error, math.hypot(mp[0]-s['table']['100'][0],mp[1]-s['table']['100'][1]))
                    checked_map=s['table']['100']
                w=s['table']['60']; angle=v['wheel_to_map_yaw']
                for old_t,old_w,old_r,old_angle in reversed(checked):
                    dt=v['stamp']-old_t
                    if dt>1.3+1e-6: break
                    dx,dy=w[0]-old_w[0],w[1]-old_w[1]
                    wx,wy=math.cos(old_angle)*dx-math.sin(old_angle)*dy,math.sin(old_angle)*dx+math.cos(old_angle)*dy
                    wheel_error=max(wheel_error,math.hypot(wx-(rp[0]-old_r[0]),wy-(rp[1]-old_r[1])))
                    windows+=1
                checked.append((v['stamp'],w,rp,angle))
        except ValueError as exc: reject(str(exc))
    map_error+=ref_error
    wheel_error+=2*ref_error
    absolute_error+=ref_error
    maxspeed=max(abs(s['table']['20'][0]) for s in samples)
    maxaccel=max((abs(b['table']['20'][0]-a['table']['20'][0])/(b['monotonic']-a['monotonic'])
                  for a,b in zip(samples,samples[1:])), default=0.)
    if maxaccel>ACCELERATION_BOUND+1e-6: reject('反馈加速度超出1米/秒²传播误差模型')
    maxrtt=max(s['table_timing']['end']-s['table_timing']['start'] for s in samples)
    terror=timing['map_time_error_s']+timing['wheel_time_error_s']+clock_error+maxrtt+2*ref_time_error
    alignment_error=max((v.get('alignment_interpolation_error_m',0.) for _,v in tracking),default=0.)
    cloud_alignment_error=cloud_span_error=max_cloud_span=0.
    cloud_count=0
    cloud_seen=set()
    if tracking:
        times=[v['stamp'] for _,v in tracking]
        for row in rows:
            sample=row.get('sample')
            if not sample or not times[0]<=sample['stamp']<=times[-1]+.15: continue
            cloud=((row.get('observations') or {}).get('clouds') or {}).get('143',{})
            stamp=cloud.get('stamp')
            if not finite(stamp):
                reject('末段跟踪缺少主雷达143的点云时间');continue
            # Asynchronous observations have their own capture time. They are
            # NOT simultaneous with the motion sample queued for disk writing.
            received=cloud.get('received', row.get('observations_captured_at', sample['stamp']))
            if not finite(received) or received-stamp>.5 or stamp-received>.02:
                reject('点云时钟或新鲜度与运动记录不一致');continue
            if stamp in cloud_seen:continue
            cloud_seen.add(stamp)
            span=cloud.get('span_s')
            if (not finite(span) or not 0 <= span <= .15 or
                    not finite(cloud.get('timebase')) or cloud.get('header_timebase_agree') is not True or
                    not finite(cloud.get('max_offset_ns')) or abs(span-cloud['max_offset_ns']/1e9)>1e-9):
                reject('点云缺少有效timebase、帧跨度或头部时间一致性证据');continue
            max_cloud_span=max(max_cloud_span,span)
            idx=bisect.bisect_left(times,stamp)
            if idx==0: continue  # cloud was acquired before takeover
            if idx==len(times):
                dt=stamp-times[-1];advance=maxspeed*dt
                if dt>.1 or advance>.02: reject('点云需要的速度传播超过0.1秒/0.02米')
                error=advance+.5*dt*dt
                header_speed_bound=maxspeed+ACCELERATION_BOUND*dt
            else:
                gap=times[idx]-times[idx-1]
                if gap>.15: reject('点云时刻的运动历史间隙超过0.15秒')
                error=gap*gap/8
                header_speed_bound=maxspeed+ACCELERATION_BOUND*gap/2
            cloud_span_error=max(cloud_span_error,header_speed_bound*span+.5*ACCELERATION_BOUND*span*span)
            cloud_alignment_error=max(cloud_alignment_error,error);cloud_count+=1
        if cloud_count<20: reject('点云时刻与运动历史的有效对照不足20帧')
    budget=map_error+wheel_error+maxspeed*terror+.5*ACCELERATION_BOUND*terror**2+alignment_error+cloud_alignment_error+cloud_span_error
    # Carry the independent reference's time uncertainty into runtime bounds.
    timing['map_time_error_s']+=ref_time_error
    timing['wheel_time_error_s']+=ref_time_error
    if budget>=.02 or absolute_error>=.02: reject('最长1.3秒窗口或位置总误差预算达到0.02米')
    if windows<20: reject('独立窗口比对不足20组')
    duration=samples[-1]['monotonic']-samples[0]['monotonic']
    report=dict(schema=2,algorithm=ALGORITHM,eligible=not reasons,reasons=reasons,
        map_id=samples[0]['map_id'],target=target,source='wheel',scale=1.,
        **timing,clock_error_s=clock_error,map_error_m=map_error,wheel_error_m=wheel_error,
        window_error_m=max(budget,absolute_error),max_speed_m_s=maxspeed,
        max_acceleration_m_s2=min(maxaccel, ACCELERATION_BOUND) if maxaccel<=ACCELERATION_BOUND+1e-6 else maxaccel,validated_window_s=1.3,window_count=windows,
        reference_sha256=refhash,timing_evidence_id=timing_evidence_id or '',
        dataset_sha256=hashlib.sha256(raw).hexdigest(),samples=len(samples),
        read_frequency_hz=(len(samples)-1)/duration,receipt_gap_p95_s=p95(gaps),
        moving_position_updates={a:len(xs) for a,xs in updates.items()},
        change_p95_s={a:p95(xs) for a,xs in updates.items()},
        stage_transitions=transitions,tracking_samples=len(tracking),tracking_travel_m=tracking_travel,
        shadow_stage_transitions=shadow_transitions,shadow_tracking_samples=shadow_tracking_samples,
        shadow_warning_counts=shadow_warning_counts,
        max_stopped_displacement_m=max_stopped,standstill_violations=standstill_violations,error_budget_m=budget,
        maximum_position_error_m=absolute_error,alignment_interpolation_error_m=alignment_error,
        cloud_alignment_error_m=cloud_alignment_error,cloud_span_error_m=cloud_span_error,
        max_cloud_span_s=max_cloud_span,cloud_comparison_frames=cloud_count,
        feedback_time_evidence='verified_delay' if feedback_valid else 'per_sample_source_stamp_required',
        legacy_endpoint_measurement_m=measured_travel,
        note='无源时间戳时按分别验证的固定延迟对齐；未进行位置匹配反推时间')
    report['qualification_id']=hashlib.sha256(json.dumps(report,sort_keys=True,allow_nan=False).encode()).hexdigest()
    return report
