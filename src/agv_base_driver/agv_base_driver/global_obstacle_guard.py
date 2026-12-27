#!/usr/bin/env python3
"""双雷达全局软急停协调器；启动时始终关闭，不修改导航路线。"""
import asyncio
import copy
import json
import logging
import math
import os
import threading
import time
import secrets
from dataclasses import dataclass

TIMEOUT = 1.0
CLEAR_TIME = 1.0
FAST_STATUS_READ_TIMEOUT = 0.5
STOPPED_STATUS_READ_TIMEOUT = 2.0
STATUS_RECOVERY_TIMEOUT = 5.0
STATUS_POLL_INTERVAL = 0.05
SENSOR_NAMES = ('2d', '3d', 'suspended143', 'suspended110')
SUSPENDED_SENSORS = ('suspended143', 'suspended110')
LOGGER = logging.getLogger(__name__)


class IncompleteFeedback(ValueError):
    """One missing status field. Never use partial feedback to authorize release."""


class StatusReadTimeout(TimeoutError):
    """A read timed out; no control command was being submitted."""


@dataclass
class Sensor:
    at: float = 0.0
    valid: bool = False
    obstacle: bool = False
    detail: str = '等待数据'
    frame_stamp: object = None


class Coordinator:
    """只有此对象拥有软急停解除权；重启、故障和配置变化均不继承解除权。"""
    def __init__(self, controller, clock=time.monotonic, *, auto_resume=True):
        self.controller, self.clock = controller, clock
        self.lock = threading.RLock()
        self.sensors = {name: Sensor() for name in SENSOR_NAMES}
        self.selected = {name: False for name in SENSOR_NAMES}
        self.detector_enabled = {name: None for name in ('3d','suspended143','suspended110')}
        self.armed = False
        self.owned = False
        self.manual_hold = False
        self.hold_reason = ''
        self.next_hold_recheck = 0.0
        self.read_timeout_recovery = False
        self.abort_pending = False
        self.clear_since = None
        self.state = 'off'
        self.reason = '全局监控未开启'
        self.chassis = None
        self.chassis_at = 0.0
        self.epoch = 0
        self.sensor_revision = 0
        self.cleanup_completed = None
        # Release only a stop acknowledged in this process/session. This is
        # application ownership, not controller-provided sender identity.
        self.auto_resume = auto_resume
        self.stop_at = 0.0
        self.stop_requested_at = None
        self.last_obstacle_release = None
        self.release_at = 0.0
        self.release_version = None
        self.reassert_stop_version = None
        self.route_resume = False
        self.external_pause_seq = 0
        self.external_pause_reason = ''
        self.last_tick = self.clock()
        self.chassis_timeout_s = TIMEOUT
        self.command_version = 0
        self.pending_stop = set()
        self.pending_events = {}
        self.pending_stop_at = None
        self.wake_stop = lambda: None
        self.wake_voice = lambda: None
        self.pending_obstacle_voice = None
        self.obstacle_voice_queue = []
        self.last_stop = None
        self.stop_history = []
        self.stop_failed = False
        self.test_token = None
        self.test_heartbeat_at = None
        self.test_aborted = False
        self.test_heads_paused = False
        self.test_previous_auto_resume = None
        self.test_previous_armed = None
        self.test_previous_selected = None
        self.test_data = None
        self.test_first_stop = None
        self.test_clear_since = None
        self.instance_id = secrets.token_hex(16)
        self.test_session_id = None
        self.test_cleanup_token = None
        self.test_preparation_at = None
        self.manual_confirmation_required = False

    def chassis_safe(self, status, allow_soft=False, *, preparing_test=False):
        """Use the same chassis classification during ordinary and test monitoring."""
        return self.controller.safe(status, allow_soft=allow_soft)

    def test_in_progress(self):
        return bool(self.test_token or self.test_session_id or
                    self.test_preparation_at is not None)

    def prepare_manual_test(self, session_id, cleanup_token, expected_revision, instance_id):
        with self.lock:
            if (not isinstance(session_id, str) or not session_id or len(session_id) > 128 or
                    not isinstance(cleanup_token, str) or not 24 <= len(cleanup_token) <= 128 or
                    instance_id != self.instance_id or expected_revision != self.epoch or
                    self.test_session_id or self.manual_hold or self.owned):
                raise ValueError('已有监控、锁定或测试会话，拒绝准备')
            if self.armed and (self.state != 'clear' or not self.selected['3d']):
                raise ValueError('当前网页监控必须处于正常状态并选择货箱三维检测')
            if (not self.chassis or not 0 <= self.clock()-self.chassis_at <= TIMEOUT or
                    self.chassis.get('movement') != 0 or
                    not self.chassis_safe(self.chassis, allow_soft=False, preparing_test=True)):
                raise ValueError('底盘状态不满足测试准备条件')
            self.test_session_id = session_id
            self.test_cleanup_token = cleanup_token
            self.test_preparation_at = self.clock()
            self.test_aborted = False
            self.manual_confirmation_required = False
            self.test_previous_auto_resume = self.auto_resume
            self.test_previous_armed = self.armed
            self.test_previous_selected = dict(self.selected)
            self.auto_resume = True
            self.epoch += 1
            return self.test_cleanup_token

    def arm_prepared_test(self, token, session_id):
        with self.lock:
            if (session_id != self.test_session_id or not self.test_cleanup_token or
                    not isinstance(token, str) or not secrets.compare_digest(token, self.test_cleanup_token) or
                    self.test_token or self.manual_hold):
                raise ValueError('测试准备会话无效或已停止')
            health = self.selected_health(self.clock())
            if (not self.selected['3d'] or
                    any(v['selected'] and (not v['valid'] or v['obstacle']) for v in health.values())):
                raise ValueError('货箱三维检测未开启，或网页所选通道尚未就绪')
            self.configure(True, dict(self.selected))

    def begin_manual_test(self, session_id=None):
        """Acquire an exclusive test session while monitoring is already healthy."""
        with self.lock:
            if self.test_token:
                raise ValueError('已有测试会话')
            if session_id is not None and (not isinstance(session_id, str) or not session_id or len(session_id) > 128):
                raise ValueError('测试会话标识无效')
            if self.test_session_id and session_id != self.test_session_id:
                raise ValueError('已有其他测试准备会话')
            if (not self.armed or not self.selected['3d'] or self.state != 'clear' or
                    self.owned or self.manual_hold or self.pending_stop):
                raise ValueError('测试前必须开启货箱三维监控并确认当前所选通道正常')
            if any(v['selected'] and (not v['valid'] or v['obstacle'])
                   for v in self.selected_health(self.clock()).values()):
                raise ValueError('所选传感器状态无效或存在障碍')
            if (not self.chassis or self.clock() - self.chassis_at > TIMEOUT or
                    self.chassis.get('movement') != 0 or
                    not self.chassis_safe(self.chassis, allow_soft=False)):
                raise ValueError('底盘状态不满足测试条件')
            if self.test_preparation_at is None:
                self.test_previous_auto_resume = self.auto_resume
            self.auto_resume = True
            if self.last_stop:
                self.stop_history.append(self.last_stop)
                self.stop_history = self.stop_history[-20:]
                self.last_stop = None
            self.test_token = self.test_cleanup_token or secrets.token_urlsafe(24)
            self.manual_confirmation_required = False
            self.test_cleanup_token = self.test_token
            self.test_session_id = session_id or secrets.token_hex(16)
            self.epoch += 1
            self.test_heartbeat_at = self.clock()
            self.test_aborted = False
            self.test_preparation_at = None
            self.test_heads_paused = False
            self.test_data = None
            self.test_first_stop = None
            self.test_clear_since = None
            return self.test_token

    def _check_test_token(self, token):
        if not self.test_token or not isinstance(token, str) or not secrets.compare_digest(token, self.test_token):
            raise ValueError('测试会话无效')

    def test_heartbeat(self, token, data):
        with self.lock:
            self._check_test_token(token)
            if self.test_aborted:
                raise ValueError('测试已中止，不能续接旧会话')
            if self.clock() - self.test_heartbeat_at > TIMEOUT:
                raise ValueError('测试会话心跳已经超时')
            if not isinstance(data, dict) or data.get('valid') is not True:
                raise ValueError('测试位姿或动态范围无效')
            values = ('x', 'y', 'target_x', 'target_y', 'remaining', 'effective_max_x')
            if any(type(data.get(k)) not in (int, float) or not math.isfinite(data[k]) for k in values):
                raise ValueError('测试位姿或目标无效')
            if not isinstance(data.get('map_id'), str) or not data['map_id']:
                raise ValueError('测试地图无效')
            if self.test_data and any(data[k] != self.test_data[k] for k in ('map_id', 'target_x', 'target_y')):
                raise ValueError('测试期间地图或目标变化')
            self.test_data = {k: data[k] for k in (*values, 'map_id')}
            self.test_data['start_pose'] = data.get('start_pose')
            self.test_data['phase'] = data.get('phase', 'loading')
            self.test_data['remaining_valid'] = data.get('remaining_valid', True)
            self.test_data['motion_health'] = data.get('motion_health', 'normal')
            for key in ('direct_pose', 'holding_pose', 'detection_snapshot'):
                if key in data:
                    self.test_data[key] = data[key]
            motion = data.get('motion')
            if isinstance(motion, dict):
                self.test_data['motion'] = {k: motion[k] for k in (
                    'mode', 'valid', 'qualified', 'input_source', 'reason', 'raw_remaining',
                    'estimated_remaining', 'compensation_m', 'predicted_max_x', 'feedback_speed',
                    'uncertainty_m', 'source_age_s', 'source_timestamp_known',
                    'parameters_overridden', 'map_unchanged_s', 'stage', 'anchor_age_s',
                    'window_displacement_m', 'stopped_displacement_m', 'timing_error_s',
                    'map_time_basis', 'wheel_time_basis', 'diagnostic_warning',
                    'diagnostic_warnings_seen') if k in motion}
            self.test_data['x_difference'] = abs(data['x'] - data['target_x'])
            self.test_heartbeat_at = self.clock()

    def pause_test_heads(self, token):
        """Remove the heads only if their last selected events are safely resolved."""
        with self.lock:
            self._check_test_token(token)
            if self.test_heads_paused:
                return
            health = self.selected_health(self.clock())
            if (not self.test_data or self.test_data['x_difference'] > 2.5 or
                    self.clock() - self.test_heartbeat_at > .5 or not self.armed or
                    self.state != 'clear' or self.pending_stop or self.abort_pending or
                    self.owned or self.manual_hold or any(
                        v['selected'] and (not v['valid'] or v['obstacle']) for v in health.values())):
                raise ValueError('存在停车事件或监控异常，不能切换头顶检测')
            self.selected['suspended143'] = self.selected['suspended110'] = False
            self.test_heads_paused = True
            self.clear_since = None
            self.test_clear_since = None
            self.epoch += 1
            self.wake_stop()

    def release_test_stop(self, token):
        with self.lock:
            self._check_test_token(token)
            now = self.clock()
            health = self.selected_health(now)
            if (now - self.test_heartbeat_at > .5 or not self.armed or not self.owned or
                    not self.chassis or now - self.chassis_at > self.chassis_timeout_s or
                    self.chassis.get('issoftpause') is not True or
                    not self.chassis_safe(self.chassis, allow_soft=True) or
                    self.pending_stop or self.abort_pending or self.stop_failed or
                    any(v['selected'] and (not v['valid'] or v['obstacle']) for v in health.values()) or
                    self.test_clear_since is None or now-self.test_clear_since < CLEAR_TIME or
                    (self.manual_hold and self.hold_reason != '自动恢复未启用')):
                raise ValueError('停车来源、底盘状态或传感器未满足人工继续条件')
            self.command_version += 1
            try:
                self.controller.release()
            except Exception:
                self.hold('人工解除结果不明确')
                raise
            self.owned = False
            self.manual_hold = False
            self.hold_reason = ''
            self.test_clear_since = None
            self.state, self.reason = 'releasing', '人工解除请求已确认，等待底盘状态'
            self.release_at = now

    def end_manual_test(self, token, expected_revision=None):
        with self.lock:
            self._check_test_token(token)
            finished_session = self.test_session_id
            before_revision = self.epoch
            if expected_revision is not None and expected_revision != self.epoch:
                raise ValueError('测试结束前状态版本已变化')
            now = self.clock()
            speed = (self.chassis or {}).get('agvSpeed') or {}
            try:
                stopped = all(math.isfinite(float(speed[k])) and abs(float(speed[k])) <= .005
                              for k in ('x', 't'))
            except (KeyError, ValueError, TypeError):
                stopped = False
            if (self.pending_stop or self.abort_pending or self.owned or self.manual_hold or
                    not self.chassis or not 0 <= now-self.chassis_at <= self.chassis_timeout_s or
                    self.chassis.get('movement') != 0 or not stopped or
                    not self.chassis_safe(self.chassis, allow_soft=False)):
                raise ValueError('测试结束前须确认车辆停稳且无未处理停车')
            self.armed = False
            self.selected = (dict(self.test_previous_selected) if self.test_previous_selected
                             else dict.fromkeys(SENSOR_NAMES, False))
            self.armed = bool(self.test_previous_armed and self.selected.get('3d'))
            self.auto_resume = self.test_previous_auto_resume
            self.test_token = None
            self.test_heartbeat_at = None
            self.manual_confirmation_required = False
            self.test_heads_paused = False
            self.test_data = None
            self.state = 'arming' if self.armed else 'off'
            self.reason = ('测试结束，恢复8090原监控选择' if self.armed else
                           '测试结束，全局监控保持关闭')
            self.test_session_id = self.test_cleanup_token = None
            self.test_preparation_at = None
            self.test_previous_armed = self.test_previous_selected = None
            self.epoch += 1
            if self.armed:
                self.wake_stop()
            self.cleanup_completed = dict(session_id=finished_session, token=token,
                                          before_revision=before_revision, revision=self.epoch)

    def retire_failed_test(self, token):
        """Retire an aborted lease while retaining the confirmed stop for the operator."""
        with self.lock:
            self._check_test_token(token)
            now = self.clock()
            speed = (self.chassis or {}).get('agvSpeed') or {}
            try:
                stopped = all(math.isfinite(float(speed[k])) and abs(float(speed[k])) <= .005
                              for k in ('x', 't'))
            except (KeyError, ValueError, TypeError):
                stopped = False
            if (not self.armed or self.manual_hold or self.state != 'stopped' or
                    self.abort_pending or self.pending_stop or self.stop_failed or
                    not self.chassis or now - self.chassis_at > TIMEOUT or
                    self.chassis.get('movement') != 0 or not stopped or
                    self.chassis.get('issoftpause') is not True or
                    not self.chassis_safe(self.chassis, allow_soft=True) or
                    not self.last_stop or not self.last_stop.get('acknowledged')):
                raise ValueError('必须先确认底盘软急停、车辆停稳且停车事件已记录')
            self.test_token = None
            self.test_heartbeat_at = None
            self.auto_resume = False
            self.manual_confirmation_required = True
            self.epoch += 1

    def validate_cleanup_owner(self, token, session_id, expected_revision, instance_id):
        if (instance_id != self.instance_id or
                not self.test_session_id or session_id != self.test_session_id or
                not isinstance(token, str) or not self.test_cleanup_token or
                not secrets.compare_digest(token, self.test_cleanup_token)):
            raise ValueError('测试会话所有权不匹配，拒绝清理')
        if expected_revision != self.epoch:
            raise ValueError('测试生命周期版本已变化，请刷新后重试')

    def cleanup_already_completed(self, token, session_id, expected_revision, instance_id):
        done = self.cleanup_completed
        return bool(done and instance_id == self.instance_id and
                    session_id == done['session_id'] and not self.test_session_id and
                    self.epoch == done['revision'] and
                    expected_revision in (done['before_revision'], done['revision']) and
                    isinstance(token, str) and secrets.compare_digest(token, done['token']))

    def abort_failed_test(self, token, session_id, expected_revision, instance_id):
        with self.lock:
            if self.cleanup_already_completed(token, session_id, expected_revision, instance_id):
                return
            self.validate_cleanup_owner(token, session_id, expected_revision, instance_id)
            acknowledged_hold = (self.owned and not self.manual_hold and self.last_stop and
                                 self.last_stop.get('acknowledged') and
                                 self.chassis and self.chassis.get('issoftpause') is True and
                                 0 <= self.clock()-self.chassis_at <= self.chassis_timeout_s)
            if not acknowledged_hold and not self.abort_pending:
                self.abort_test('第二箱测试退出或失败，等待人工确认')

    def finish_failed_test(self, token, session_id, expected_revision, instance_id):
        """Close a failed test after a confirmed stop; leave release to the operator."""
        with self.lock:
            if self.cleanup_already_completed(token, session_id, expected_revision, instance_id):
                return
            self.validate_cleanup_owner(token, session_id, expected_revision, instance_id)
            now = self.clock()
            speed = (self.chassis or {}).get('agvSpeed') or {}
            try:
                stopped = all(math.isfinite(float(speed[k])) and abs(float(speed[k])) <= .005
                              for k in ('x', 't'))
            except (KeyError, ValueError, TypeError):
                stopped = False
            if (not self.owned or self.manual_hold or self.state not in ('stopped', 'manual') or
                    self.abort_pending or self.pending_stop or self.stop_failed or
                    not self.chassis or not 0 <= now-self.chassis_at <= TIMEOUT or
                    self.chassis.get('movement') != 0 or not stopped or
                    self.chassis.get('issoftpause') is not True or
                    not self.chassis_safe(self.chassis, allow_soft=True) or
                    not self.last_stop or not self.last_stop.get('acknowledged')):
                raise ValueError('必须先确认底盘软急停、车辆停稳且停车事件已记录')
            self.armed = False
            self.selected = dict.fromkeys(SENSOR_NAMES, False)
            self.auto_resume = False
            self.test_token = self.test_heartbeat_at = None
            self.test_session_id = self.test_cleanup_token = None
            self.test_preparation_at = None
            self.test_heads_paused = False
            self.manual_confirmation_required = True
            self.state, self.reason = 'manual', '失败测试已结束；底盘软急停保持，等待人工确认'
            self.epoch += 1
            self.cleanup_completed = dict(session_id=session_id, token=token,
                                          before_revision=expected_revision, revision=self.epoch)

    def hold(self, reason):
        if self.test_in_progress() or self.manual_confirmation_required:
            self.manual_confirmation_required = True
            self.auto_resume = False
            LOGGER.warning('测试停车等待人工确认：%s；owned=%s selected=%s',
                           reason, self.owned, self.selected)
            return
        # Keep the first cause instead of overwriting it on the next tick.
        if not self.manual_hold:
            self.hold_reason = reason
            self.next_hold_recheck = self.clock() + .5
            snap = ({k: self.chassis.get(k) for k in ('emgstop', 'issoftpause', 'collisionwarning', 'errorcode', 'errcode', 'movement', 'wheellock')}
                    if isinstance(self.chassis, dict) else None)
            LOGGER.warning('人工锁定：%s；owned=%s selected=%s chassis=%s', reason, self.owned, self.selected, snap)
        self.manual_hold = True

    def report_external_pause(self, reason):
        """Leave the controller stop in place without latching the six-box session."""
        if (not self.route_resume or self.manual_hold or self.manual_confirmation_required
                or self.test_in_progress() or self.abort_pending or self.stop_failed
                or not self.chassis or not Controller.fault_free(self.chassis, allow_soft=True)):
            return False
        if self.state != 'external_pause':
            self.external_pause_seq += 1
            self.external_pause_reason = reason
            LOGGER.warning('六箱暂停：%s；等待当前工序核对', reason)
        self.owned = False
        self.clear_since = None
        self.state, self.reason = 'external_pause', reason
        return True

    def manual_reason(self):
        return '需人工处理：' + (self.hold_reason or '已有人工锁定')

    def update_sensor(self, name, valid, obstacle, detail='', diagnostics=None, frame_stamp=None):
        received_at = self.clock()
        with self.lock:
            self.sensors[name] = Sensor(received_at, bool(valid), bool(obstacle), detail, frame_stamp)
            if self.selected[name] and (not valid or obstacle):
                self.clear_since = None
                self.test_clear_since = None
                self.sensor_revision += 1
                confirmed_held = (self.manual_hold and self.owned and
                                  self.state == 'manual' and self.chassis and
                                  0 <= received_at-self.chassis_at <= self.chassis_timeout_s and
                                  self.chassis.get('issoftpause') is True and
                                  self.last_stop and self.last_stop.get('acknowledged'))
                if self.armed and confirmed_held:
                    event = {'sensor': name, 'valid': bool(valid), 'obstacle': bool(obstacle),
                             'detail': detail, 'diagnostics': diagnostics, 'frame_stamp': frame_stamp,
                             'monotonic': received_at}
                    self.last_stop.setdefault('sources', {}).setdefault(name, event)
                elif self.armed:
                    self.pending_stop.add(name)
                    event = {'sensor': name, 'valid': bool(valid), 'obstacle': bool(obstacle),
                             'detail': detail, 'diagnostics': diagnostics, 'frame_stamp': frame_stamp,
                             'monotonic': received_at}
                    self.pending_events.setdefault(name, event)
                    if self.last_stop and self.owned:
                        self.last_stop.setdefault('sources', {}).setdefault(name, event)
                    if self.pending_stop_at is None:
                        self.pending_stop_at = received_at
                    self.wake_stop()

    def update_diagnostics(self, name, diagnostic):
        """Attach only diagnostics from the exact cloud that produced the event."""
        stamp = [diagnostic.get('stamp_sec'), diagnostic.get('stamp_nanosec')]
        with self.lock:
            events = [self.pending_events.get(name)]
            if self.last_stop:
                events.append(self.last_stop.get('sources', {}).get(name))
            if self.test_first_stop:
                events.append(self.test_first_stop.get('sources', {}).get(name))
            for event in events:
                if event and event.get('frame_stamp') == stamp:
                    event['diagnostics'] = diagnostic

    def configure(self, armed, selected, *, route_resume=False):
        if type(route_resume) is not bool:
            raise ValueError('六箱续跑标志无效')
        if not isinstance(selected, dict) or type(armed) is not bool or any(type(x) is not bool for x in selected.values()):
            raise ValueError('监控配置无效')
        legacy = set(selected) == {'2d', '3d'}
        if legacy:
            selected = {**selected, 'suspended143': False, 'suspended110': False}
        elif set(selected) != set(SENSOR_NAMES):
            raise ValueError('监控配置无效')
        if armed and not any(selected.values()):
            raise ValueError('至少选择一路雷达')
        with self.lock:
            if legacy and (self.selected['suspended143'] or self.selected['suspended110']):
                raise ValueError('旧版客户端不能更改已选的新雷达')
            if armed:
                health = self.selected_health(self.clock())
                invalid = [name for name, on in selected.items() if on and not health[name]['valid']]
                if invalid:
                    raise ValueError('所选雷达未开启或数据无效：' + ', '.join(invalid))
            changed = selected != self.selected or armed != self.armed
            if changed and not self.test_in_progress():
                self.test_session_id = self.test_cleanup_token = None
            if changed and self.owned and not self.test_token:
                self.hold('停车期间更改了监控开关或雷达选择')
            self.armed, self.selected = armed, dict(selected)
            self.route_resume = armed and route_resume
            if self.test_token and (not armed or not selected.get('3d', False)):
                self.abort_test('货箱三维检测或全局避障已由网页关闭')
            self.clear_since = None
            self.test_clear_since = None
            self.epoch += int(changed)
            if changed:
                self.pending_stop.clear()
                self.pending_events.clear()
                self.pending_stop_at = None
            if armed:
                self.wake_stop()
            if not armed:
                self.state = 'manual' if self.owned or self.manual_hold else 'off'
                self.reason = '已停用；急停保持，需人工处理' if self.state == 'manual' else '全局监控未开启'

    def abort(self, reason):
        with self.lock:
            if self.test_in_progress():
                self.abort_test(reason or '测试请求停车，等待人工确认')
                return
            self.hold(reason or '业务程序请求停止')
            self.abort_pending = True
            self.epoch += 1
            self.reason = reason or '业务程序请求停止'
            self.wake_stop()

    def abort_test(self, reason):
        """Abort a test and request a stop without creating a manual lock."""
        with self.lock:
            if not self.test_token and self.test_session_id is None and self.test_preparation_at is None:
                raise ValueError('测试会话无效')
            if self.test_aborted:
                return  # A failed session requests one stop, not one per timer tick.
            self.test_aborted = True
            self.manual_confirmation_required = True
            self.auto_resume = False
            self.abort_pending = True
            self.epoch += 1
            self.reason = reason or '测试请求停车，等待人工确认'
            self.wake_stop()

    def acknowledge(self):
        from FirstAutoTestV8.second_box_policy import without_route_clear_notice
        with self.lock:
            now = self.clock()
            if (self.armed or self.test_session_id or self.test_token or
                    self.abort_pending or self.pending_stop):
                raise ValueError('请先关闭全局监控，再人工处理底盘状态')
            status = self.chassis or {}
            speed = status.get('agvSpeed') or {}
            try:
                stopped = all(math.isfinite(float(speed[k])) and abs(float(speed[k])) <= .005
                              for k in ('x', 't'))
            except (KeyError, ValueError, TypeError):
                stopped = False
            # Manual confirmation can acknowledge the route-clear notice, but
            # never clears controller faults or sends a chassis release command.
            if (not self.chassis or not 0 <= now - self.chassis_at <= TIMEOUT or
                    status.get('movement') != 0 or not stopped or
                    not self.controller.safe(without_route_clear_notice(status),
                                             allow_soft=status.get('issoftpause') is True)):
                raise ValueError('底盘未停稳、存在其他故障或状态不明确')
            self.owned = False
            self.manual_hold = False
            self.hold_reason = ''
            self.manual_confirmation_required = False
            self.stop_failed = False
            self.state, self.reason = 'off', '人工处理已确认；监控仍未开启'

    def can_recheck_manual_hold(self):
        return (self.manual_hold and not self.manual_confirmation_required
                and not self.test_in_progress() and not self.abort_pending
                and not self.pending_stop)

    def can_retire_manual_hold(self, status, now):
        if not self.can_recheck_manual_hold() or not self.chassis_safe(status):
            return False
        if status.get('movement') != 0 or status.get('wheellock') is not False:
            return False
        speed = status.get('agvSpeed')
        try:
            if not all(math.isfinite(float(speed[k])) and abs(float(speed[k])) <= .005
                       for k in ('x', 't')):
                return False
        except (KeyError, ValueError, TypeError):
            return False
        return not self.armed or all(
            not view['selected'] or (view['valid'] and view['obstacle'] is False)
            for view in self.selected_health(now).values())

    def selected_health(self, now):
        result = {}
        for name, sensor in self.sensors.items():
            age = now - sensor.at if sensor.at else None
            fresh = age is not None and 0 <= age <= TIMEOUT
            result[name] = {'selected': self.selected[name], 'fresh': fresh,
                            'valid': fresh and sensor.valid, 'obstacle': sensor.obstacle if fresh else None,
                            'age': round(age, 3) if age is not None else None, 'detail': sensor.detail,
                            'frame_stamp': sensor.frame_stamp}
        return result

    def snapshot(self, compact=False):
        with self.lock:
            now = self.clock()
            age = now - self.chassis_at if self.chassis_at else None
            stale = now - self.last_tick > self.chassis_timeout_s
            chassis_stale = age is None or age > self.chassis_timeout_s or age < 0
            health = self.selected_health(now)
            unsafe = any(v['selected'] and (not v['valid'] or v['obstacle']) for v in health.values())
            state = 'fault' if stale or (self.armed and chassis_stale) else 'arming' if self.state == 'clear' and unsafe else self.state
            return {'armed': self.armed, 'state': state,
                    'instance_id': self.instance_id, 'revision': self.epoch,
                    'lifecycle_revision': self.epoch, 'sensor_revision': self.sensor_revision,
                    'cleanup_receipt': ({k: self.cleanup_completed[k] for k in ('session_id', 'revision')}
                                        if self.cleanup_completed else None),
                    'test_session_id': self.test_session_id,
                    'reason': '监控循环无响应' if stale else '底盘状态过期' if self.armed and chassis_stale else '雷达状态变化，等待停车处理' if state == 'arming' and unsafe else self.reason,
                    'selected': dict(self.selected), 'sensors': health,
                    'detector_enabled': dict(self.detector_enabled),
                    'owned': self.owned, 'manual_hold': self.manual_hold,
                    'manual_confirmation_required': self.manual_confirmation_required,
                    'hold_reason': self.hold_reason,
                    'status_retrying': self.read_timeout_recovery and not self.manual_hold,
                    'chassis_timeout_s': self.chassis_timeout_s,
                    'stopped_status_read_timeout_s': STOPPED_STATUS_READ_TIMEOUT,
                    'status_recovery_timeout_s': STATUS_RECOVERY_TIMEOUT,
                    'status_poll_interval_s': STATUS_POLL_INTERVAL,
                    'obstacle_stop_mode': 'event',
                    'last_stop': copy.deepcopy(self.last_stop) if self.last_stop and not compact else None,
                    'stop_history': [{'reason': e.get('reason'), 'acknowledged': e.get('acknowledged'),
                                      'sources': sorted(e.get('sources', {}))} for e in self.stop_history],
                    'automatic_release_available': self.auto_resume,
                    'test_active': self.test_token is not None,
                    'test_heads_paused': self.test_heads_paused,
                    'test_data': dict(self.test_data) if self.test_data and not compact else None,
                    'test_first_stop': None if compact else copy.deepcopy(self.test_first_stop),
                    'test_data_age': (round(now - self.test_heartbeat_at, 3)
                                      if self.test_heartbeat_at is not None else None),
                    'last_obstacle_release': self.last_obstacle_release,
                    'external_pause_seq': self.external_pause_seq,
                    'external_pause_reason': self.external_pause_reason,
                    'soft_stop': self.chassis.get('issoftpause') if self.chassis and age is not None and age <= self.chassis_timeout_s else None,
                    'emergency': self.chassis.get('emgstop') if self.chassis and not chassis_stale else None,
                    'chassis_age': round(age, 3) if age is not None else None}

    def recent_stop_events(self, after, include_continuations=False):
        with self.lock:
            events = [*self.stop_history, self.last_stop]
            cutoff = self.clock() - .2
            return copy.deepcopy([
                event for event in events
                if event and after < event.get('event_at', 0) <= cutoff
                and (include_continuations or not event.get('continuation'))
            ])

    def submit_stop(self, status, now, reason):
        """Caller holds lock. Only confirmed commands may create release ownership."""
        # A just-released stop can be reasserted before its cached state changes.
        releasing = (self.release_version == self.command_version
                     or (self.state == 'releasing' and (self.owned or now - self.release_at <= 2.0)))
        owned_release = releasing and self.owned and not self.manual_hold
        preexisting = (
            status is None or not 0 <= now - self.chassis_at <= TIMEOUT or
            not (Controller.fault_free(status, allow_soft=True) if owned_release else
                 self.chassis_safe(status, allow_soft=releasing))
        )
        detected_at = self.pending_stop_at
        events = dict(self.pending_events)
        self.pending_obstacle_voice = None
        hits = set()
        if self.armed and not self.abort_pending and not preexisting:
            for name, sensor in self.sensors.items():
                event = events.get(name, {})
                if self.selected[name] and (
                    (sensor.valid and sensor.obstacle and 0 <= now - sensor.at <= TIMEOUT)
                    or (event.get('valid') is True and event.get('obstacle') is True
                        and 0 <= now - event.get('monotonic', -math.inf) <= TIMEOUT)
                ):
                    hits.add(name)
        self.pending_stop.clear()
        self.pending_events.clear()
        self.pending_stop_at = None
        self.clear_since = None
        self.command_version += 1
        self.release_version = None
        self.reassert_stop_version = self.command_version if owned_release else None
        self.owned = False
        self.reason = reason
        started = self.clock()
        self.stop_requested_at = started
        delay = round((started - detected_at) * 1000, 2) if detected_at is not None else None
        if self.last_stop:
            self.stop_history.append(self.last_stop)
            self.stop_history = self.stop_history[-20:]
        self.last_stop = {'reason': reason, 'acknowledged': False,
                          'event_at': started, 'triggered_at': time.time(),
                          'chassis_pose': None,
                          'continuation': bool(owned_release and status and status.get('issoftpause')),
                          'dispatch_delay_ms': delay, 'ack_ms': None, 'sources': events}
        if self.test_token and self.test_first_stop is None:
            self.test_first_stop = self.last_stop
        LOGGER.info('下发软急停：%s；雷达回调到调用停车=%s ms', reason, delay)
        try:
            self.controller.stop()
            self.last_stop['acknowledged'] = True
            self.abort_pending = False
            if not preexisting:
                self.owned = True
                files = tuple(name for name, matched in (
                    ('floating.mp3', bool(hits.intersection(SUSPENDED_SENSORS))),
                    ('cargo.mp3', '3d' in hits),
                ) if matched)
                if files:
                    self.pending_obstacle_voice = (self.command_version, files)
            else:
                self.hold('发送停车前底盘状态不明确或已有急停/故障')
            self.state = 'stopping'
            self.stop_at = self.clock()
        except Exception as exc:
            self.stop_failed = True
            self.abort_pending = False
            self.last_stop['error'] = str(exc)
            self.hold('停车请求未确认：' + str(exc))
            self.state, self.reason = 'fault', '停车请求未确认：' + str(exc)
        finally:
            self.last_stop['ack_ms'] = round((self.clock() - started) * 1000, 2)
            missing_sources = {}
            if reason.startswith('雷达障碍或数据无效：'):
                for name in reason.split('：', 1)[1].split(', '):
                    if name not in events and name in self.sensors:
                        sample = self.sensors[name]
                        valid = sample.valid and 0 <= started - sample.at <= TIMEOUT
                        missing_sources[name] = {
                            'sensor': name, 'valid': valid, 'obstacle': sample.obstacle,
                            'detail': sample.detail if valid else '点云无效或状态超时',
                            'frame_stamp': sample.frame_stamp,
                        }
            if missing_sources:
                self.last_stop['missing_sources'] = missing_sources
            pose = (status or {}).get('pos')
            age = started - self.chassis_at if self.chassis_at else None
            if isinstance(pose, dict) and age is not None:
                self.last_stop['chassis_pose'] = {
                    'age_s': age, 'fresh': 0 <= age <= TIMEOUT,
                    'map': pose.get('mapname'), 'x': pose.get('x'),
                    'y': pose.get('y'), 'yaw': pose.get('theta', pose.get('z')),
                }

    def stop_on_obstacle(self):
        """Event worker: send via the command socket without waiting for a status read."""
        with self.lock:
            if not self.armed and not self.abort_pending:
                self.pending_stop.clear()
                self.pending_events.clear()
                self.pending_stop_at = None
                return False
            if self.stop_failed:
                return False
            now = self.clock()
            health = self.selected_health(now)
            failed = sorted(self.pending_stop | {n for n, v in health.items()
                            if v['selected'] and (not v['valid'] or v['obstacle'])})
            if not failed and not self.abort_pending:
                return False
            status = self.chassis
            if (self.abort_pending and self.owned and self.state != 'releasing' and status and status.get('issoftpause') is True and
                    0 <= now-self.chassis_at <= self.chassis_timeout_s and
                    self.last_stop and self.last_stop.get('acknowledged')):
                # An acknowledged held stop already satisfies a subsequent test abort.
                # Keep ownership for cleanup; never issue another stop or release here.
                self.abort_pending = False
                self.pending_stop.clear()
                self.pending_events.clear()
                self.pending_stop_at = None
                self.state = 'stopped'
                return False
            if not self.abort_pending:
                releasing = self.state == 'releasing' or self.release_version == self.command_version
                if ((self.state == 'stopping' and now - self.stop_at <= 2.0) or
                        (self.owned and not releasing and
                         (status is None or status.get('issoftpause') is True))):
                    self.pending_stop.clear()
                    self.pending_events.clear()
                    self.pending_stop_at = None
                    return False
                if status and status.get('issoftpause') is True and not releasing:
                    if not self.report_external_pause('已有软急停的来源无法确认'):
                        self.hold('已有软急停的来源无法确认')
                        self.state, self.reason = 'manual', self.manual_reason()
                    self.pending_stop.clear()
                    self.pending_events.clear()
                    self.pending_stop_at = None
                    return False
            reason = '雷达障碍或数据无效：' + ', '.join(failed) if failed else self.reason
            self.submit_stop(status, now, reason)
            return True

    def can_retry_idle_sample(self, now):
        # Exactly one missed read before any stop (parked or moving). Never carry
        # authority over a feedback gap: a simultaneous obstacle still stops, without release.
        last = self.chassis
        return (self.armed and not self.owned and not self.manual_hold
                and not self.manual_confirmation_required and not self.test_in_progress()
                and not self.abort_pending and not self.pending_stop and not self.stop_failed
                and self.release_version is None and self.state in ('clear', 'arming')
                and last is not None and 0 <= now - self.chassis_at <= TIMEOUT
                and last.get('issoftpause') is False and last.get('wheellock') is False
                and self.chassis_safe(last, allow_soft=False))

    def tick(self):
        now = self.clock()
        with self.lock:
            self.last_tick = now
            if (self.test_token and self.test_heartbeat_at is not None and not self.test_aborted and
                    now - self.test_heartbeat_at > TIMEOUT and not self.manual_hold):
                self.abort_test('测试会话心跳超时')
            confirmed_stop = (self.owned and not self.manual_hold and
                              (self.read_timeout_recovery or
                               (self.chassis is not None and self.chassis.get('issoftpause') is True and
                                self.chassis_safe(self.chassis, allow_soft=True))))
            self.chassis_timeout_s = STATUS_RECOVERY_TIMEOUT if confirmed_stop else TIMEOUT
            read_timeout = STOPPED_STATUS_READ_TIMEOUT if confirmed_stop else FAST_STATUS_READ_TIMEOUT
            read_version = self.command_version
            hold_epoch = self.epoch
        try:
            status = self.controller.status(timeout=read_timeout)
            if not isinstance(status, dict) or type(status.get('issoftpause')) is not bool or type(status.get('emgstop')) is not bool:
                raise ValueError('底盘急停状态未知')
            if (status.get('errorcode') is None
                    and status['issoftpause'] is confirmed_stop
                    and Controller.only_missing_feedback(status)):
                raise IncompleteFeedback('底盘反馈不完整，等待新状态')
        except Exception as exc:
            with self.lock:
                if read_version != self.command_version:
                    return  # This read started before a concurrent stop command.
                # An isolated feedback gap while our confirmed stop is active
                # must not turn a long obstacle wait into a permanent lock.
                # Disconnection, uncertain commands and outages beyond the
                # recovery window latch. Radar freshness stays at TIMEOUT.
                transient_read = isinstance(exc, (StatusReadTimeout, IncompleteFeedback))
                can_retry = (transient_read and self.owned and
                             not self.manual_hold and not self.abort_pending and
                             self.state != 'releasing' and
                             (self.read_timeout_recovery or
                              (self.chassis is not None and self.chassis.get('issoftpause') is True and
                               self.chassis_safe(self.chassis, allow_soft=True))) and
                             0 <= self.clock() - self.chassis_at <= STATUS_RECOVERY_TIMEOUT)
                idle_gap = transient_read and self.can_retry_idle_sample(self.clock())
                self.clear_since = None
                self.read_timeout_recovery = can_retry
                if (self.armed or self.owned or self.abort_pending) and not (can_retry or idle_gap):
                    if self.test_in_progress() or self.manual_confirmation_required:
                        self.manual_confirmation_required = True
                        self.auto_resume = False
                    else:
                        self.hold('底盘通信异常：' + str(exc))
                self.abort_pending = False
                self.chassis = None
                self.state, self.reason = 'fault', '底盘通信异常：' + str(exc)
                if self.test_in_progress() or self.manual_confirmation_required:
                    self.abort_pending = True
                    self.reason = '测试停车状态无法确认：' + str(exc)
                    self.wake_stop()
                else:
                    self.abort_pending = False
                LOGGER.warning('%s；短暂读取超时可重试=%s', self.reason, can_retry or idle_gap)
            return
        # Auto-retire manual_hold once E-stop/fault cleared, no soft-stop,
        # vehicle is at standstill, and all selected radars are clear (never
        # sends a release command and never queries unavailable route fields).
        with self.lock:
            if read_version != self.command_version:
                return  # Never apply pre-command state after a new stop/release.
            # Sensor callbacks can run during the blocking controller request.
            # Sample time after acquiring the lock so newly received messages
            # cannot appear to come from the future.
            now = self.clock()
            if self.read_timeout_recovery:
                if (not 0 <= now - self.chassis_at <= STATUS_RECOVERY_TIMEOUT or
                        status['issoftpause'] is not True or
                        not self.chassis_safe(status, allow_soft=True)):
                    self.hold(f'读取超时后停车状态未在 {STATUS_RECOVERY_TIMEOUT:g} 秒内安全确认')
                self.read_timeout_recovery = False
                self.clear_since = None
            self.chassis, self.chassis_at = status, now
            voice = self.pending_obstacle_voice
            if voice is not None:
                if voice[0] != read_version or not self.owned or self.manual_hold or status['emgstop']:
                    self.pending_obstacle_voice = None
                elif status['issoftpause'] is True:
                    self.pending_obstacle_voice = None
                    self.obstacle_voice_queue.extend(voice[1])
                    self.wake_voice()

            if (self.manual_hold and hold_epoch == self.epoch
                    and now >= self.next_hold_recheck
                    and self.can_retire_manual_hold(status, now)):
                LOGGER.info('急停已旋开、无软停、车已停稳且雷达无障碍，自动清除监控锁：%s', self.hold_reason)
                self.manual_hold = False
                self.hold_reason = ''
                self.stop_failed = False
                self.owned = False
                self.clear_since = None
                self.epoch += 1
            if self.test_token and not self.manual_hold:
                speed = status.get('agvSpeed')
                try:
                    linear_speed = float(speed['x']) if isinstance(speed, dict) else float('nan')
                except (KeyError, TypeError, ValueError):
                    linear_speed = float('nan')
                if not math.isfinite(linear_speed):
                    self.abort_test('第二箱测试实际线速度无效：' + repr(speed))
            if not self.armed and not self.abort_pending:
                if self.manual_confirmation_required:
                    self.state, self.reason = 'stopped', '软急停保持，等待人工确认'
                else:
                    self.state = 'manual' if self.manual_hold or self.owned else 'off'
                    self.reason = (self.manual_reason() if self.state == 'manual' else
                                   '全局监控未开启')
                return
            health = self.selected_health(now)
            if self.test_token and self.owned and status['issoftpause']:
                if any(v['selected'] and (not v['valid'] or v['obstacle']) for v in health.values()):
                    self.test_clear_since = None
                elif self.test_clear_since is None:
                    self.test_clear_since = now
            failed = sorted(self.pending_stop | {n for n,v in health.items()
                            if v['selected'] and (not v['valid'] or v['obstacle'])})
            active = self.armed and any(self.selected.values())
            should_stop = (self.armed and bool(failed)) or self.abort_pending
            if not active and not self.abort_pending:
                self.state, self.reason = 'off', '全局监控未开启'
                return
            release_confirmed = False
            if self.release_version == self.command_version:
                if not status['issoftpause']:
                    release_confirmed = self.owned
                    if release_confirmed and self.stop_requested_at is not None:
                        self.last_obstacle_release = {
                            'stop_at': self.stop_requested_at, 'confirmed_at': now,
                            'external_pause_seq': self.external_pause_seq,
                        }
                    self.release_at = 0.0
                    self.release_version = None
                    self.owned = False
                    self.state = 'arming'
                elif self.owned:
                    # Keep ownership while the automatic release is in flight.
                    # A fresh, safe, stopped sample may request release again below.
                    self.state = 'releasing'
                elif not should_stop:
                    if now - self.release_at <= 2.0:
                        self.state = 'releasing'
                        return
                    self.release_version = None
                    self.hold('解除状态未确认')
                    self.state, self.reason = 'manual', self.manual_reason()
                    return
                else:
                    self.state = 'releasing'
            if should_stop:
                self.clear_since = None
                if failed:
                    self.reason = '雷达障碍或数据无效：' + ', '.join(failed)
                if self.state == 'releasing' and self.owned and not self.manual_hold:
                    self.submit_stop(status, now, self.reason)
                    return
                if status['issoftpause']:
                    self.pending_stop.clear()
                    self.pending_events.clear()
                    self.pending_stop_at = None
                    self.abort_pending = False
                    test_obstacle_only = (self.test_token and self.owned and not status['emgstop'] and
                                          Controller.fault_free(status, allow_soft=True) and
                                          bool(failed) and all(health[n]['valid'] and health[n]['obstacle']
                                                               for n in failed))
                    if self.test_token and self.owned and not status['emgstop'] and test_obstacle_only:
                        self.state = 'stopped'
                        self.reason = '障碍停车，等待所选通道连续清空'
                    elif self.test_token or self.manual_confirmation_required:
                        self.manual_confirmation_required = True
                        self.auto_resume = False
                        self.state = 'stopped'
                        self.reason = ('实体急停已触发' if status['emgstop'] else
                                       '软急停来源不明，等待人工确认')
                    elif self.manual_hold or not self.owned or status['emgstop']:
                        if (status['emgstop']
                                or not self.report_external_pause('已有软急停的来源无法确认')):
                            self.hold('实体急停已触发' if status['emgstop'] else '已有软急停的来源无法确认')
                            self.state = 'manual'
                            self.reason = self.manual_reason()
                    elif not Controller.fault_free(status, allow_soft=True):
                        # Do not miss a separate fault that clears before the obstacle.
                        self.hold('避障停车期间存在其他急停或底盘故障')
                        self.state, self.reason = 'manual', self.manual_reason()
                    elif self.chassis_safe(status, allow_soft=True):
                        self.state = 'stopped'
                    else:
                        self.state = 'stopping'
                    return
                if self.state == 'stopping' and now - self.stop_at <= 2.0:
                    self.pending_stop.clear()
                    self.pending_events.clear()
                    self.pending_stop_at = None
                    return
                if self.stop_failed:
                    self.manual_confirmation_required = bool(self.test_token) or self.manual_confirmation_required
                    self.state = 'fault'
                    self.reason = '软急停请求未确认，需人工检查底盘状态'
                    return
                self.submit_stop(status, now, self.reason)
                return
            if self.manual_hold:
                self.state, self.reason = 'manual', self.manual_reason()
                return
            if self.state == 'releasing':
                if not status['issoftpause']:
                    self.release_at = 0.0
                    release_confirmed = self.owned
                    self.owned = False
                elif not self.owned and now - self.release_at <= 2.0:
                    return
                elif not self.owned:
                    self.hold('解除状态未确认')
                    self.state, self.reason = 'manual', self.manual_reason()
                    return
            if status['issoftpause']:
                if not self.owned:
                    if self.report_external_pause('已有软急停的来源无法确认'):
                        return
                    self.hold('已有软急停的来源无法确认')
                    self.state, self.reason = 'manual', self.manual_reason()
                    return
                if not self.auto_resume:
                    if self.test_token or self.manual_confirmation_required:
                        self.state, self.reason = 'stopped', '软急停保持，等待人工确认'
                        return
                    self.hold('自动恢复未启用')
                    self.state, self.reason = 'manual', '自动恢复未启用，保持停车并等待人工处理'
                    return
                if not self.chassis_safe(status, allow_soft=True):
                    if Controller.fault_free(status, allow_soft=True):
                        # The acknowledged obstacle stop may still be decelerating.
                        # Waiting for standstill is not an unknown-stop/fault latch.
                        if self.state == 'releasing':
                            # Motion feedback can change before the soft-stop flag.
                            return
                        self.clear_since = None
                        self.state, self.reason = 'stopped', '障碍已清空，等待底盘停稳'
                        return
                    self.hold('解除前存在其他急停或底盘故障')
                    self.state, self.reason = 'manual', '存在其他急停或底盘故障'
                    return
                # Keep the clear timestamp for the monitoring state display.
                # It never delays release of our acknowledged radar stop.
                if self.clear_since is None:
                    self.clear_since = now
                # The lock is held from the health checks through submission.
                try:
                    self.command_version += 1
                    self.controller.release()
                    self.release_version = self.command_version
                    self.state, self.reason = 'releasing', '雷达已清空，自动解除请求已确认，等待底盘状态'
                    self.release_at = now
                except Exception as exc:
                    self.owned = False
                    self.hold('解除结果不明确：' + str(exc))
                    self.state, self.reason = 'fault', '解除结果不明确：' + str(exc)
                return
            if self.owned:
                if (self.state == 'stopping' or self.reassert_stop_version == self.command_version
                        ) and now - self.stop_at <= 2.0:
                    self.state = 'stopping'
                    return
                self.owned = False
                if self.report_external_pause('软急停被外部解除，等待当前路线核对'):
                    return
                self.hold('软急停被外部解除，需人工核查')
                self.state, self.reason = 'manual', '软急停被外部解除，需人工核查'
                return
            if not self.chassis_safe(status, allow_soft=False):
                self.hold('存在实体急停或底盘故障')
                self.state, self.reason = 'fault', '存在实体急停或底盘故障'
                return
            if self.clear_since is None:
                self.clear_since = now
            self.state = 'clear' if release_confirmed or now - self.clear_since >= CLEAR_TIME else 'arming'
            self.reason = '监控正常' if self.state == 'clear' else '等待数据持续正常'


class Controller:
    def __init__(self, url):
        self.url = url
        self.client = None
        self.command_client = None
        self.command_lock = threading.Lock()

    def status(self, timeout=FAST_STATUS_READ_TIMEOUT):
        return self.read_feedback(timeout=timeout)

    def control_state(self):
        return self.read_feedback(control=True, timeout=.35)

    def read_feedback(self, *, control=False, timeout=FAST_STATUS_READ_TIMEOUT):
        from FirstAutoTestV8.speed_test import TableClient
        from websocket import WebSocketTimeoutException
        started = time.monotonic()
        try:
            if self.client is None:
                self.client = TableClient(self.url, timeout=FAST_STATUS_READ_TIMEOUT)
                self.client.open()
            if control:
                return self.client.read_state(control=True, timeout=timeout)
            return self.client.read_state(timeout=timeout)
        except Exception as exc:
            if self.client is not None:
                try: self.client.close()
                except Exception: pass
            self.client = None
            if isinstance(exc, (TimeoutError, WebSocketTimeoutException)):
                raise StatusReadTimeout(str(exc)) from exc
            raise
        finally:
            elapsed = time.monotonic() - started
            if elapsed >= FAST_STATUS_READ_TIMEOUT:
                LOGGER.warning('底盘状态读取耗时 %.3f 秒；本次回复等待上限 %.1f 秒', elapsed, timeout)

    @staticmethod
    def allowed_codes(allow_soft):
        # 60001 is a route-clear receipt; 20202 is a non-fatal chassis notice observed
        # alongside 10003 during normal obstacle stops; 10003 is expected while stopped.
        return {10032, 20202, 60001, 10003} if allow_soft else {10032, 20202, 60001}

    @staticmethod
    def only_missing_feedback(status):
        # Reject incomplete samples. Retry only when all reported signals
        # are consistent with the previous safe/stop state (standstill required when stopped).
        from FirstAutoTestV8.speed_test import error_info
        codes, unknown = error_info(status)
        allowed = Controller.allowed_codes(status['issoftpause'])
        stopped_ok = (status.get('movement') == 0) if status['issoftpause'] else True
        return (status['emgstop'] is False
                and stopped_ok and status.get('wheellock') is False
                and not unknown and codes <= allowed)

    @staticmethod
    def fault_free(status, allow_soft=False):
        """Fault classification only; ignore chassis collisionwarning, enforce emgstop & errorcode."""
        from FirstAutoTestV8.speed_test import error_info, flag
        if (status.get('errorcode') is None or
                any(k not in status for k in ('emgstop', 'issoftpause')) or
                type(status['emgstop']) is not bool or type(status['issoftpause']) is not bool):
            return False
        codes, unknown = error_info(status)
        if unknown or codes - Controller.allowed_codes(allow_soft): return False
        if flag(status['emgstop']): return False
        if status['issoftpause'] and not allow_soft: return False
        return True

    def safe(self, status, allow_soft=False):
        if not Controller.fault_free(status, allow_soft):
            return False
        if allow_soft:
            speed = status.get('agvSpeed')
            if status.get('movement') != 0 or not isinstance(speed, dict): return False
            try:
                values = [float(speed[k]) for k in ('x', 't')]
                if not all(math.isfinite(x) and abs(x) <= .02 for x in values): return False
            except (TypeError, ValueError, KeyError): return False
        return True

    def request(self, value):
        from FirstAutoTestV8.speed_test import check_result
        with self.command_lock:
            try:
                if value is True:
                    # An idle command socket may have been closed by the chassis.
                    # Drop it without waiting for a close handshake, and establish
                    # a new connection before sending the single stop command.
                    previous, self.command_client = self.command_client, None
                    if previous is not None:
                        try:
                            if previous.ws is not None:
                                previous.ws.close(timeout=0)
                                previous.ws = None
                        except Exception:
                            LOGGER.warning('关闭旧停车连接失败', exc_info=True)
                    # A connect failure occurs before any command is sent; only
                    # this safe-to-repeat step gets one additional attempt.
                    try:
                        self.prepare_commands()
                    except Exception:
                        LOGGER.warning('建立停车连接失败，重新连接一次', exc_info=True)
                        self.prepare_commands()
                else:
                    self.prepare_commands()
                reply = self.command_client.request({'cmd': 'softScram', 'data': value},
                                            lambda x: x.get('cmd') == 'softScram_result')
                check_result(reply, '软急停', required=True)
            except Exception:
                if self.command_client is not None:
                    try: self.command_client.close()
                    except Exception: pass
                self.command_client = None
                raise  # Never retry an unconfirmed command automatically.

    def prepare_commands(self):
        from FirstAutoTestV8.speed_test import TableClient
        if self.command_client is None:
            client = TableClient(self.url, timeout=FAST_STATUS_READ_TIMEOUT)
            try:
                client.open()
            except Exception:
                client.close()
                raise
            self.command_client = client

    def stop(self): self.request(True)
    def release(self): self.request(False)


OBSTACLE_VOICE_GAP_S = 4.0  # Playback guard interval until file durations are measured.


def request_obstacle_voice(url, filename):
    """Send the vehicle audio filename on a connection independent of stopping."""
    import websocket
    from FirstAutoTestV8.transport.table_client import TableClient

    if len(filename.encode('ascii')) >= 16:
        raise ValueError('Voice filename does not fit the TABLE field')
    ws = websocket.create_connection(url, timeout=1.0)
    try:
        reply = TableClient(ws, timeout=1.0, retries=0).write([{
            'address': '350', 'len': 16, 'type': 'string',
            'cmd': 'write', 'data': [filename],
        }])
        if reply.get('code') not in (0, '0'):
            raise RuntimeError(f'Unconfirmed voice request: {reply}')
    finally:
        ws.close(timeout=0)


def create_app(coordinator):
    from aiohttp import web
    app = web.Application(client_max_size=4096)

    async def state(request):
        return web.json_response(coordinator.snapshot(compact=request.query.get('compact') == '1'), headers={'Cache-Control': 'no-store'})

    async def control(request):
        try:
            value = await request.json()
            if not isinstance(value, dict): raise ValueError('请求无效')
            test_token = None
            if value.get('action') == 'abort':
                reason = value.get('reason', '业务程序请求停车，等待人工处理')
                if not isinstance(reason, str) or len(reason) > 500:
                    raise ValueError('停车原因无效')
                coordinator.abort(reason)
            elif value.get('action') == 'abort_test':
                reason = value.get('reason', '测试请求停车，等待人工确认')
                if not isinstance(reason, str) or len(reason) > 500:
                    raise ValueError('停车原因无效')
                coordinator.abort_test(reason)
            elif value.get('action') == 'acknowledge':
                coordinator.acknowledge()
            elif value.get('action') == 'configure':
                coordinator.configure(value.get('armed'), value.get('selected', {}),
                                      route_resume=value.get('route_resume', False))
            elif value.get('action') == 'begin_manual_test':
                test_token = coordinator.begin_manual_test(value.get('session_id'))
            elif value.get('action') == 'prepare_manual_test':
                test_token = coordinator.prepare_manual_test(value.get('session_id'),
                    value.get('cleanup_token'), value.get('expected_revision'), value.get('instance_id'))
            elif value.get('action') == 'arm_prepared_test':
                coordinator.arm_prepared_test(value.get('token'), value.get('session_id'))
            elif value.get('action') == 'test_heartbeat':
                coordinator.test_heartbeat(value.get('token'), value.get('data'))
            elif value.get('action') == 'pause_test_heads':
                coordinator.pause_test_heads(value.get('token'))
            elif value.get('action') == 'release_test_stop':
                coordinator.release_test_stop(value.get('token'))
            elif value.get('action') == 'end_manual_test':
                coordinator.end_manual_test(value.get('token'), value.get('expected_revision'))
            elif value.get('action') == 'retire_failed_test':
                coordinator.retire_failed_test(value.get('token'))
            elif value.get('action') == 'finish_failed_test':
                coordinator.finish_failed_test(value.get('token'), value.get('session_id'),
                    value.get('expected_revision'), value.get('instance_id'))
            elif value.get('action') == 'abort_failed_test':
                coordinator.abort_failed_test(value.get('token'), value.get('session_id'),
                    value.get('expected_revision'), value.get('instance_id'))
            else: raise ValueError('未知操作')
            result = coordinator.snapshot()
            if test_token is not None: result['test_token'] = test_token
            return web.json_response(result, headers={'Cache-Control': 'no-store'})
        except (ValueError, TypeError, KeyError) as exc:
            return web.json_response({'error': str(exc)}, status=400)

    async def loop(application):
        stop_event, status_event = asyncio.Event(), asyncio.Event()
        voice_event = asyncio.Event()
        event_loop = asyncio.get_running_loop()
        coordinator.wake_stop = lambda: event_loop.call_soon_threadsafe(stop_event.set)
        stop_event.set()
        coordinator.wake_voice = lambda: event_loop.call_soon_threadsafe(voice_event.set)

        async def voice_work():
            while True:
                await voice_event.wait()
                voice_event.clear()
                while True:
                    with coordinator.lock:
                        queue = coordinator.obstacle_voice_queue
                        filename = queue.pop(0) if queue else None
                    if filename is None:
                        break
                    try:
                        await asyncio.to_thread(request_obstacle_voice, coordinator.controller.url, filename)
                        LOGGER.info('Obstacle voice request acknowledged: %s', filename)
                    except Exception as exc:
                        LOGGER.warning('Obstacle voice request failed for %s: %s', filename, exc)
                    await asyncio.sleep(OBSTACLE_VOICE_GAP_S)

        async def stop_work():
            while True:
                await stop_event.wait()
                stop_event.clear()
                try:
                    if await asyncio.to_thread(coordinator.stop_on_obstacle):
                        status_event.set()
                except Exception as exc:
                    with coordinator.lock:
                        coordinator.hold('停车线程异常：' + str(exc))
                    LOGGER.exception('停车线程异常')

        async def work():
            previous = None
            last_logged_stop = 0.0
            while True:
                try:
                    await asyncio.to_thread(coordinator.tick)
                except Exception as exc:
                    with coordinator.lock:
                        coordinator.hold('监控异常：' + str(exc))
                        coordinator.state, coordinator.reason = 'fault', '监控异常：' + str(exc)
                state = coordinator.snapshot()
                for event in coordinator.recent_stop_events(last_logged_stop, include_continuations=True):
                    LOGGER.info('软急停定位事件：%s', json.dumps(event, ensure_ascii=False))
                    last_logged_stop = event['event_at']
                transition = (state['state'], state['reason'], state['owned'], state['manual_hold'])
                if transition != previous:
                    LOGGER.info('监控状态：%s', json.dumps(state, ensure_ascii=False))
                    previous = transition
                try:
                    await asyncio.wait_for(status_event.wait(), timeout=STATUS_POLL_INTERVAL)
                except asyncio.TimeoutError:
                    pass
                status_event.clear()
        # Establish the command socket before monitoring can be armed.
        if hasattr(coordinator.controller, 'prepare_commands'):
            try:
                await asyncio.to_thread(coordinator.controller.prepare_commands)
            except Exception as exc:
                LOGGER.warning('停车连接预建立失败：%s', exc)
        task = asyncio.create_task(work())
        stop_task = asyncio.create_task(stop_work())
        voice_task = asyncio.create_task(voice_work())
        yield
        coordinator.wake_stop = coordinator.wake_voice = lambda: None
        for pending in (task, stop_task, voice_task):
            pending.cancel()
        await asyncio.gather(task, stop_task, voice_task, return_exceptions=True)

    async def stop_events(request):
        try:
            after = float(request.query.get('after', 0))
        except ValueError:
            return web.json_response({'error': 'invalid event cursor'}, status=400)
        return web.json_response(coordinator.recent_stop_events(after),
                                 headers={'Cache-Control': 'no-store'})

    app.router.add_get('/stop-events', stop_events)
    app.router.add_get('/state', state)
    app.router.add_post('/control', control)
    app.cleanup_ctx.append(loop)
    return app


def main():
    import argparse
    import fcntl
    import os
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from std_msgs.msg import Bool, String
    from mid360_obstacle_avoidance.msg import DetectorConfig, ObstacleStatus
    from mid360_obstacle_avoidance.msg import DynamicRoiState
    from mid360_suspended_object_detection.msg import LargestObstacle
    from aiohttp import web

    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')

    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8777)
    parser.add_argument('--controller', default='ws://192.168.31.7:6060')
    parser.add_argument('--no-auto-resume', action='store_true',
                        help='关闭障碍清除后的自动恢复；默认仅自动解除本次监控触发的停车')
    parser.add_argument('--test-ownership', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--test-lock-file', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.test_lock_file and not args.test_ownership:
        raise ValueError('测试锁文件仅用于回环控制器隔离测试')
    if args.test_ownership:
        from urllib.parse import urlsplit
        if urlsplit(args.controller).hostname not in ('127.0.0.1', 'localhost', '::1'):
            raise ValueError('模拟所有权仅允许回环控制器')
    lock = open(args.test_lock_file or '/tmp/global_obstacle_guard.lock', 'w')
    try: fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError: raise RuntimeError('全局监控已在运行')
    coord = Coordinator(Controller(args.controller), auto_resume=not args.no_auto_resume)
    # A controlled maintenance restart may carry the previous manual lock
    # forward. Never carry ownership of the shared soft-stop across a restart.
    restore_hold = '/tmp/global_obstacle_guard_restore_manual_hold'
    if not args.test_ownership and os.path.isfile(restore_hold):
        os.unlink(restore_hold)
        coord.hold('维护重启前保留的人工锁定')

    class Monitor(Node):
        def __init__(self):
            super().__init__('global_obstacle_guard')
            self.clouds = {name: {'enabled': None, 'enabled_at': 0.0, 'cloud': None, 'cloud_at': 0.0,
                                  'last_evaluated_frame': None, 'latest_input': None, 'enable_floor': None}
                           for name in ('3d', 'suspended143', 'suspended110')}
            self.diagnostics = {}
            self.detector_thresholds = {}
            self.dynamic = None
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            live = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(LargestObstacle, '/mid360_suspended_object_detection/largest_obstacle', self.scan, live)
            for name, prefix in (('3d', '/mid360_obstacle_avoidance'),
                                 ('suspended143', '/suspended_143'),
                                 ('suspended110', '/suspended_110')):
                self.create_subscription(ObstacleStatus, prefix + '/status',
                                         lambda msg, n=name: self.status(n, msg), latched)
                self.create_subscription(Bool, prefix + '/detection_enabled',
                                         lambda msg, n=name: self.enable(n, msg), latched)
                self.create_subscription(DetectorConfig, prefix + '/detector_config',
                                         lambda msg, n=name: self.detector_config(n, msg), latched)
                self.create_subscription(String, prefix + '/roi_diagnostics',
                                         lambda msg, n=name: self.diagnostic(n, msg), latched)
            self.create_subscription(DynamicRoiState, '/mid360_obstacle_avoidance/dynamic_roi_state',
                                     self.dynamic_state, latched)

        def dynamic_state(self, msg):
            self.dynamic = msg

        def detector_config(self, name, msg):
            self.detector_thresholds[name] = int(msg.min_obstacle_points)

        def diagnostic(self, name, msg):
            try:
                value = json.loads(msg.data)
                if not isinstance(value, dict) or not isinstance(value.get('rois'), list): return
                if name in self.detector_thresholds:
                    value.setdefault('min_obstacle_points', self.detector_thresholds[name])
                self.diagnostics[name] = value
                coord.update_diagnostics(name, value)
            except (ValueError, TypeError):
                LOGGER.warning('无效的检测框诊断: %s', name)

        def scan(self, msg):
            coord.update_sensor('2d', msg.data_valid and msg.status in ('clear', 'detected'), msg.detected, msg.status)

        def enable(self, name, msg):
            data = self.clouds[name]
            if bool(msg.data) and data['enabled'] is not True:
                # A Bool acknowledgement is never an evaluated frame.
                data['enable_floor'] = data.get('latest_input')
                data['last_evaluated_frame'] = None
            data.update(enabled=bool(msg.data), enabled_at=time.monotonic())
            with coord.lock: coord.detector_enabled[name] = bool(msg.data)
            self.update_cloud(name)

        def status(self, name, msg):
            data = self.clouds[name]
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            sec, nsec = stamp
            age = self.get_clock().now().nanoseconds*1e-9 - (sec+nsec*1e-9)
            # A corrupt far-future stamp must not poison the high-water mark.
            if -1 <= age <= TIMEOUT and (data.get('latest_input') is None or stamp > data['latest_input']):
                data['latest_input'] = stamp
                # If enable arrived before any usable input, the first status
                # may be the transient-local cache. Use it as the baseline.
                if data.get('enabled') and data.get('enable_floor') is None:
                    data['enable_floor'] = stamp
            data.update(cloud=msg, cloud_at=time.monotonic())
            self.update_cloud(name)

        def update_cloud(self, name):
            now = time.monotonic()
            data = self.clouds[name]
            cloud, enabled = data['cloud'], data['enabled']
            if cloud is None or enabled is None: return
            stamp = cloud.header.stamp.sec + cloud.header.stamp.nanosec * 1e-9
            age = self.get_clock().now().nanoseconds * 1e-9 - stamp
            key = (cloud.header.stamp.sec, cloud.header.stamp.nanosec)
            floor = data.get('enable_floor')
            # NaN denotes paused/invalid/pending. +inf is an evaluated clear frame.
            evaluated = math.isfinite(cloud.nearest_distance) or cloud.nearest_distance == math.inf
            valid = (enabled and evaluated and (floor is None or key > floor)
                     and key == data.get('latest_input') and cloud.data_valid and stamp > 0 and -1 <= age <= TIMEOUT
                     and now - data['enabled_at'] <= TIMEOUT and now - data['cloud_at'] <= TIMEOUT)
            frame_stamp = [cloud.header.stamp.sec, cloud.header.stamp.nanosec]
            if valid:
                data['last_evaluated_frame'] = frame_stamp
            elif not enabled:
                frame_stamp = list(data['latest_input']) if data.get('latest_input') is not None else None
            diagnostic = self.diagnostics.get(name)
            if diagnostic and [diagnostic.get('stamp_sec'), diagnostic.get('stamp_nanosec')] != frame_stamp:
                diagnostic = None
            detail = ('未开启或点云无效/超时' if not valid else
                      '检测框内障碍' if cloud.obstacle_detected else
                      '动态范围输入异常：' + self.dynamic.reason if name == '3d' and self.dynamic and self.dynamic.fault else
                      '等待新点云或检测状态异常' if cloud.stop_required else '正常')
            coord.update_sensor(name, valid, cloud.stop_required or cloud.obstacle_detected,
                                detail, diagnostic, frame_stamp)

    rclpy.init()
    node = Monitor()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        web.run_app(create_app(coord), host='127.0.0.1', port=args.port, access_log=None)
    finally:
        executor.shutdown(timeout_sec=2)
        thread.join(timeout=2)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        lock.close()


if __name__ == '__main__': main()

