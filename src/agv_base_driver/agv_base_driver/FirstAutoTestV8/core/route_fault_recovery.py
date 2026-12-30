import math
import time
from contextlib import contextmanager
from contextvars import ContextVar

from .manual_recovery import RecoveryCancelled
from .recovery_gate import RecoveryBlocked, require_controller_idle, validate_recovery
from ..control import fork_motion


_route_status_observer = ContextVar('six_box_route_status_observer', default=None)


class ChassisRoutePause(RuntimeError):
    """A confirmed stopped chassis fault during an already dispatched route."""


@contextmanager
def watch_route_faults(observer):
    wait_context = [observer, 0.]
    token = _route_status_observer.set(wait_context)
    try:
        yield
    except ChassisRoutePause as exc:
        exc.pause_credit = wait_context[1]
        raise
    finally:
        _route_status_observer.reset(token)


def credit_route_pause(seconds):
    context = _route_status_observer.get()
    if context is not None:
        context[1] += seconds


def watching_route_faults():
    return _route_status_observer.get() is not None


def observe_route_status(status):
    context = _route_status_observer.get()
    if context is not None and isinstance(status, dict):
        context[0](status)


def read_obstacle_guard():
    import json
    from urllib.request import urlopen

    with urlopen('http://127.0.0.1:8777/state?compact=1', timeout=.5) as response:
        return json.load(response)


def wait_for_owned_obstacle_release(ws, status=None, *, status_reader=None, check_guard=False):
    """Wait for the guard's own stop to clear; never issue a controller command."""
    from ..table_api import get_agv_status

    if status_reader is None:
        status_reader = lambda connection: get_agv_status(connection, timeout=.5)
    if status is None:
        status = status_reader(ws)
    pause_flags = {'issoftpause', 'isSoftPause', 'emgstop', 'emgStop', 'wheellock', 'wheelLock'}
    pause_codes = {10001, 10003, 20215}
    is_paused_init = any(fork_motion._flag(status.get(k)) for k in pause_flags)
    if not is_paused_init and not check_guard:
        return status, 0.
    began = time.monotonic()
    instance = None
    pause_announced = False
    while True:
        try:
            guard = read_obstacle_guard()
        except Exception:
            guard = {}
        codes, flags, motors = chassis_faults(status)
        if codes - pause_codes or set(flags) - pause_flags or motors:
            return status, time.monotonic() - began if (instance or pause_announced) else 0.
        is_paused = bool(set(flags) & pause_flags) or bool(codes & pause_codes)
        if guard.get('owned') is True and guard.get('manual_hold') is False and (
                guard.get('state') in ('stopping', 'stopped', 'releasing', 'clear') or guard.get('status_retrying')):
            if instance is None:
                instance = guard.get('instance_id')
                if not instance:
                    raise RecoveryBlocked('避障停车服务身份无法确认')
                print('[六箱避障] 等待雷达清障后自动继续当前工序', flush=True)
            elif guard.get('instance_id') != instance:
                raise RecoveryBlocked('停车等待期间避障服务已重启')
        elif (instance is not None and guard.get('instance_id') == instance
              and guard.get('owned') is False and guard.get('manual_hold') is False
              and guard.get('state') in ('clear', 'arming', 'off')):
            # A release reply alone is insufficient; re-read the live latch.
            status = status_reader(ws)
            if status.get('issoftpause') is False:
                print('[六箱避障] 底盘已解除软急停，继续当前工序', flush=True)
                return status, time.monotonic() - began
            return status, time.monotonic() - began
        elif instance is not None:
            raise RecoveryBlocked('避障停车状态改变：' + str(guard.get('reason')))
        elif is_paused:
            # 急停/软急停/锁轮：耐心等待现场解除后自动继续，不退出也不弹回车核对。
            if not pause_announced:
                pause_announced = True
                print('[急停/软停] 检测到急停或软急停，等待现场解除后自动继续...', flush=True)
        else:
            if pause_announced:
                print('[急停/软停] 已解除，继续当前工序', flush=True)
                return status, time.monotonic() - began
            return status, 0.
        time.sleep(.05)
        status = status_reader(ws)


def recover_owned_obstacle_stop(ws, error, expected_map):
    """Retry only an observed soft stop that is attributable to the guard."""
    from ..table_api import get_agv_status

    if not isinstance(error, fork_motion.ObservedSoftStop):
        return False
    status = error.status
    codes, flags, motors = chassis_faults(status)
    if (not flags or codes - {10003, 20215} or motors
            or set(flags) - {'issoftpause', 'isSoftPause'}
            or status.get('pos', {}).get('mapname') != expected_map):
        return False
    def released_after_observation(guard):
        receipt = guard.get('last_obstacle_release') or {}
        start, end = receipt.get('stop_at'), receipt.get('confirmed_at')
        return (guard.get('state') in ('clear', 'arming')
                and guard.get('owned') is False and guard.get('manual_hold') is False
                and guard.get('soft_stop') is False
                and receipt.get('external_pause_seq') == guard.get('external_pause_seq')
                and isinstance(start, (int, float)) and isinstance(end, (int, float))
                and start <= error.observed_at <= end)
    guard = read_obstacle_guard()
    instance = guard.get('instance_id')
    if not instance or guard.get('manual_hold') is not False:
        return False
    observed_release = released_after_observation(guard)
    if not observed_release:
        status, _ = wait_for_owned_obstacle_release(ws, status, check_guard=True)
        guard = read_obstacle_guard()
        observed_release = guard.get('instance_id') == instance and released_after_observation(guard)
    if not observed_release:
        return False
    fresh = get_agv_status(ws, timeout=.5)
    if (fresh.get('pos', {}).get('mapname') != expected_map
            or fresh.get('issoftpause') is not False):
        return False
    fork_motion.check_status(fresh)
    return True


def pause_for_external_guard_event(ws, reason):
    from ..table_api import get_agv_status
    from ..transport.table_client import TableClient

    status = get_agv_status(ws, timeout=.5)
    if status.get('issoftpause') is not True:
        reply = TableClient(ws, timeout=1.2).request(
            {'cmd': 'softScram', 'data': True},
            predicate=lambda response: response.get('cmd') == 'softScram_result')
        if reply.get('code') != 0:
            raise RecoveryBlocked(f'重新请求停车未确认：{reply}')
    end = time.monotonic() + 2.
    while time.monotonic() < end:
        status = get_agv_status(ws, timeout=.5)
        speed = status.get('agvSpeed') or {}
        if (status.get('issoftpause') is True and status.get('movement') == 0
                and speed.get('x') == 0 and speed.get('t') == 0):
            raise ChassisRoutePause(reason or '外部软急停，保留当前路线')
        time.sleep(.05)
    raise RecoveryBlocked('外部解除后未确认底盘重新停稳')


def chassis_faults(status):
    from ..route_control import _error_codes

    codes = set(_error_codes(status.get('errorcode')) + _error_codes(status.get('errcode')))
    flags = [key for key in ('issoftpause', 'isSoftPause', 'emgstop', 'emgStop',
                             'wheellock', 'wheelLock', 'collisionwarning', 'collisionWarning')
             if fork_motion._flag(status.get(key))]
    motors = status.get('motorcode') or ()
    motor_fault = any(value not in (0, '0') for value in motors) if isinstance(motors, (list, tuple)) else True
    return codes - {0, 60001, 10032, 20202, 20215}, flags, motor_fault


def remaining_route(writes, saved, pose):
    from ..config import POINT_START, ROUTE_STRAIGHT
    from ..control.route_builder import decode_route_writes

    nodes = decode_route_writes(writes)
    blocks = []
    block = []
    for row in writes:
        block.append(row)
        if int(row['address'], 16) == 0x251:
            blocks.append(block)
            block = []
    index = saved['index']
    if block or len(nodes) != len(blocks) or len(nodes) != saved['size'] or not 0 <= index < len(nodes) - 1:
        raise RecoveryBlocked('没有可靠的剩余节点进度')

    source, target = nodes[index:index + 2]
    fields = {int(row['address'], 16): row['data'] for row in blocks[index]}
    if source.route_type != ROUTE_STRAIGHT or fields.get(0x257) != [6] or fields.get(0x290) != ['']:
        raise RecoveryBlocked('当前段是曲线或包含执行状态不明的节点动作')
    ax, ay, yaw = source.pose.as_tuple()
    bx, by, end_yaw = target.pose.as_tuple()
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy)
    if length <= .02:
        raise RecoveryBlocked('当前段长度不足，无法确认接入位置')
    x, y, actual_yaw = pose
    along = ((x - ax) * dx + (y - ay) * dy) / length
    lateral = abs((x - ax) * dy - (y - ay) * dx) / length
    expected_yaw = yaw + (along / length) * math.remainder(end_yaw - yaw, 2 * math.pi)
    if not .01 <= along <= length - .01 or lateral > .05 or (
            abs(math.remainder(actual_yaw - expected_yaw, 2 * math.pi)) > math.radians(5)):
        raise RecoveryBlocked('实测位姿无法确认位于原路线当前直线段内')

    remaining_ids = {node.node_id for node in nodes[index + 1:]}
    # A return-to-2 segment keeps its real destination 2; otherwise use 2
    # as the fresh start point. The START point type identifies the role.
    start_id = 0 if 2 in remaining_ids else 2
    if start_id in remaining_ids:
        raise RecoveryBlocked('剩余节点占用了恢复起点编号')
    updates = {0x24c: [start_id], 0x260: [*pose, source.fork_height], 0x256: [POINT_START]}
    result = []
    preview = []
    for number, rows in enumerate(blocks[index:]):
        changes = {**updates, 0x251: [number]} if number == 0 else {0x251: [number]}
        result.extend(dict(row, data=changes[int(row['address'], 16)])
                      if int(row['address'], 16) in changes else row for row in rows)
        if number:
            values = {int(row['address'], 16): row['data'] for row in rows}
            preview.append({'node': nodes[index + number].node_id,
                            'action': values.get(0x257), 'action_name': values.get(0x290),
                            'speed': values.get(0x2f0), 'fork_height': nodes[index + number].fork_height})
    return result, preview


class RouteFaultRecovery:
    def __init__(self, ws, map_name, check_detection, guard_state, report, *, before_completion=None):
        self.ws = ws
        self.map_name = map_name
        self.expected_nodes = 0
        self.check_detection = check_detection
        self.guard_state = guard_state
        self.report = report
        self.before_completion = before_completion
        self.identity = None
        self.next_sample = 0.
        self.resumed = False

    def observe(self, status):
        codes, flags, motors = chassis_faults(status)
        if not (codes or flags or motors):
            return
        if 10020 in codes:
            return  # Existing route-deviation handling owns this diagnosis.
        # 物理急停/锁轮/软急停（emgstop/wheellock/issoftpause，错误码 10001/10003/20215，无电机故障或其他硬故障）：
        # 不中断路线、不弹“回车核对”、不退出程序，交由路线等待循环原地等待解除后自动继续。
        pause_flags = {'issoftpause', 'isSoftPause', 'emgstop', 'emgStop', 'wheellock', 'wheelLock'}
        pause_codes = {10001, 10003, 20215}
        if (not motors
                and not (codes - pause_codes)
                and not (set(flags) - pause_flags)):
            return
        if fork_motion._moving(status):
            return
        try:
            if self.guard_state().get('owned') is True:
                return  # Existing coordinator wait/abort rules own this stop.
        except Exception:
            pass
        raise ChassisRoutePause(f'底盘急停/停车｜故障码 {sorted(codes)}｜信号 {flags}｜电机码 {status.get("motorcode")}')

    def started(self, count):
        self.expected_nodes = count
        self.identity = None
        # A slow controller can acknowledge 0x211 before the task identity appears.
        self.sample_progress(force=True)

    def sample_progress(self, *, force=False):
        from .route_recovery import capture_identity, matches_identity
        from ..table_api import get_control_state

        now = time.monotonic()
        if not force and now < self.next_sample:
            return
        self.next_sample = now + .35
        try:
            control = get_control_state(self.ws, timeout=.2)
        except TimeoutError:
            return
        candidate = capture_identity(control, self.expected_nodes)
        if candidate and (self.identity is None or matches_identity(self.identity, control)):
            self.identity = candidate

    def _read(self):
        from ..table_api import get_agv_status, get_control_state

        status = get_agv_status(self.ws, timeout=.5)
        route = fork_motion.read_route_state(self.ws)
        control = get_control_state(self.ws, timeout=.5)
        return status, route, control

    def _validate(self, status, pose, *, allow_soft):
        codes, flags, motors = chassis_faults(status)
        if motors or codes - ({10003, 20215} if allow_soft else set()) or (
                set(flags) - ({'issoftpause', 'isSoftPause'} if allow_soft else set())):
            raise RecoveryBlocked(f'故障仍在：{sorted(codes)} {flags}，电机码 {status.get("motorcode")}')
        checked = status
        if allow_soft:
            from ..route_control import _error_codes

            checked = dict(status)
            for key in ('issoftpause', 'isSoftPause'):
                if key in status and fork_motion._flag(status[key]):
                    checked[key] = False
            for key in ('errorcode', 'errcode'):
                if any(c in (10003, 20215) for c in _error_codes(status.get(key))):
                    checked[key] = [n for n in _error_codes(status[key]) if n not in (10003, 20215)]
        validate_recovery(checked, 0, pose, self.map_name, pose)
        speed = status.get('agvSpeed') or {}
        if speed.get('x') != 0 or speed.get('t') != 0:
            raise RecoveryBlocked('车速尚未归零')
        self._check_protection()

    def _check_protection(self):
        try:
            guard = self.guard_state()
        except Exception:
            self.check_detection()
            return
        if not isinstance(guard, dict) or not guard:
            self.check_detection()
            return
        if (guard.get('owned') is not False or guard.get('manual_hold') is not False
                or guard.get('manual_confirmation_required') is not False
                or guard.get('state') in ('manual', 'fault', 'stopping', 'stopped', 'releasing')
                or guard.get('chassis_age') is None or guard['chassis_age'] > 1.):
            raise RecoveryBlocked('防撞协调器状态或停车归属未确认')
        for name, selected in guard.get('selected', {}).items():
            if selected:
                sensor = guard.get('sensors', {}).get(name, {})
                if not sensor.get('fresh') or not sensor.get('valid') or sensor.get('obstacle') is not False:
                    raise RecoveryBlocked(f'{name} 仍有障碍或数据异常')
        self.check_detection()

    def completed(self, route, control):
        return (self.identity is not None and route == 0 and control.get('result') == 1
                and control.get('result_index') == self.identity['run']
                and control.get('pathid') in (-1, self.identity['pathid']))

    def verify_completion(self):
        if self.before_completion is not None:
            self.before_completion()
        if not self.resumed:
            return  # The route waiter has already confirmed the normal 0x211 completion.
        if self.identity is None:
            return  # 该固件 getControlState 无任务身份字段，以 0x211==0 完成为准。
        from ..table_api import get_control_state

        # A manually recovered route must still match the original controller result.
        route_state = fork_motion.read_route_state(self.ws)
        if not self.completed(route_state, get_control_state(self.ws, timeout=.5)):
            raise ChassisRoutePause('恢复后的路线完成状态未确认')

    @staticmethod
    def _confirm(prompt):
        try:
            choice = input(prompt).strip().lower()
        except EOFError as exc:
            raise RecoveryCancelled('终端关闭，保留停车') from exc
        if choice == 'q':
            raise RecoveryCancelled('操作员结束本批，保留停车')
        return not choice

    def recover(self, fault, writes):
        from .route_recovery import matches_identity
        from ..transport.table_client import read_table_u8

        self.report('manual_recovery_pause', message=str(fault), identity=self.identity)
        while True:
            if not self._confirm('回车核对 / q 结束：'):
                continue
            try:
                status, route, control = self._read()
                if fork_motion._moving(status):
                    raise ChassisRoutePause('现场尚未确认续跑时车辆已移动，需重新停车')
                pose = fork_motion.read_pose(self.ws)
                self._validate(status, pose, allow_soft=True)
                soft = any(fork_motion._flag(status.get(key)) for key in ('issoftpause', 'isSoftPause'))
                if self.completed(route, control):
                    if soft:
                        raise RecoveryBlocked('路线已完成，请现场解除软急停后再次回车')
                    self.resumed = True
                    return None
                if route > 0:
                    if self.identity is not None and not matches_identity(self.identity, control):
                        raise RecoveryBlocked('原路线身份或节点进度未确认')
                    if soft:
                        self.report('manual_recovery_ready', message='原路线已核对，请现场解除软急停')
                        for _ in range(100):
                            time.sleep(.2)
                            try:
                                status, route, control = self._read()
                            except Exception as exc:
                                raise ChassisRoutePause('等待现场解除期间无法读取底盘，需重新停车') from exc
                            if not any(fork_motion._flag(status.get(key)) for key in ('issoftpause', 'isSoftPause')):
                                break
                            if not (route > 0 and (self.identity is None or matches_identity(self.identity, control))):
                                raise RecoveryBlocked('等待解除期间原路线状态变化，请重新核对')
                        else:
                            raise RecoveryBlocked('仍保持软急停，可再次回车核对')
                    codes, flags, motors = chassis_faults(status)
                    if (codes or flags or motors or (status.get('pos') or {}).get('mapname') != self.map_name
                            or not (route > 0 and (self.identity is None or matches_identity(self.identity, control))
                                    or self.completed(route, control)
                                    or (self.identity is None and route == 0))):
                        if fork_motion._moving(status):
                            raise ChassisRoutePause('解除后路线或底盘状态改变，需重新停车')
                        raise RecoveryBlocked('解除后原路线未确认或底盘仍有故障')
                    try:
                        self._check_protection()
                    except Exception as exc:
                        if fork_motion._moving(status):
                            raise ChassisRoutePause('解除后检测状态异常，需重新停车') from exc
                        raise
                    self.resumed = True
                    self.report('manual_recovery_continue', message='继续监看控制器保留的原路线', identity=self.identity)
                    return None

                if soft:
                    raise RecoveryBlocked('原路线未活动，请现场解除软急停后再次回车')
                require_controller_idle(control)
                if self.identity is None or read_table_u8(self.ws, '212', timeout=.5, retries=0) != 0:
                    raise RecoveryBlocked('缺少可信原路线进度，或路线偏差尚未消除')
                replacement, preview = remaining_route(writes, self.identity, pose)
                self.report('manual_recovery_preview', message='当前实测位置（动态2点）接回原路线剩余节点', nodes=preview)
                if not self._confirm('回车发送以上剩余段 / q 结束：'):
                    continue
                status, route, control = self._read()
                actual = fork_motion.read_pose(self.ws)
                self._validate(status, actual, allow_soft=False)
                require_controller_idle(control)
                if (route != 0 or read_table_u8(self.ws, '212', timeout=.5, retries=0) != 0
                        or math.dist(pose[:2], actual[:2]) > .01
                        or abs(math.remainder(pose[2] - actual[2], 2 * math.pi)) > math.radians(1)):
                    raise RecoveryBlocked('确认期间位置或路线状态发生变化，请重新核对')
                replacement, _ = remaining_route(writes, self.identity, actual)
                self.resumed = True
                self.report('manual_recovery_dispatch', message='已确认发送原路线剩余段', nodes=preview)
                return replacement
            except ChassisRoutePause:
                raise
            except Exception as exc:
                self.report('manual_recovery_blocked', message=str(exc))
