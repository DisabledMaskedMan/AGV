"""In-process operator pause for the formal six-box CLI."""
from contextlib import contextmanager, nullcontext
from contextvars import ContextVar
import json
import os
import signal
import time
import urllib.request
from urllib.parse import urlsplit

import websocket

from .manual_recovery import RecoveryCancelled
from .recovery_gate import RecoveryBlocked, validate_recovery
from .route_recovery import matches_identity
from ..control import fork_motion
from ..transport.table_client import TableClient, read_table_u8


_current = ContextVar('six_box_operator_pause', default=None)


def _say(message):
    os.write(1, (message + '\n').encode('utf-8'))


def current():
    return _current.get()


def waiting(map_name, *, route_identity=None, check=None):
    operator = current()
    if operator is None:
        return nullcontext()
    return operator.waiting(map_name, route_identity, check)


def command_callback(callback, *args):
    operator = current()
    if operator is None:
        return callback(*args)
    previous, operator.checkpoint = operator.checkpoint, None
    try:
        return callback(*args)
    finally:
        operator.checkpoint = previous


class OperatorPause:
    def __init__(self, url, config):
        self.ws = websocket.create_connection(url, timeout=1.5)
        self.checkpoint = None
        self.pausing = False
        self.seconds = 0.
        self.generation = 0
        self.events = []
        self.config = config
        url = urlsplit(config.get('loading_safety', {}).get('control_url',
                       'ws://127.0.0.1:8090/api/obstacle-control/ws'))
        self.guard_url = ('https' if url.scheme == 'wss' else 'http') + '://' + url.netloc + '/api/global-safety'

    def __enter__(self):
        self.token = _current.set(self)
        self.previous_handler = signal.signal(signal.SIGINT, self.interrupt)
        return self

    def __exit__(self, *exc):
        signal.signal(signal.SIGINT, self.previous_handler)
        _current.reset(self.token)
        self.ws.close()

    @contextmanager
    def waiting(self, map_name, route_identity, check):
        previous = self.checkpoint
        self.checkpoint = (map_name, route_identity, check)
        try:
            yield
        finally:
            self.checkpoint = previous

    def _status(self):
        from ..table_api import get_agv_status
        return get_agv_status(self.ws, timeout=.5)

    def _route(self):
        return read_table_u8(self.ws, '211', timeout=.5, retries=0)

    def _laser(self):
        return read_table_u8(self.ws, '162', timeout=.5, retries=0)

    def _soft(self, status, expected):
        values = [status[k] for k in ('issoftpause','isSoftPause') if k in status]
        accepted = (True, 1, '1') if expected else (False, 0, '0')
        return bool(values) and all(value is not None and value in accepted for value in values)

    def _write_stop(self, enabled):
        reply = TableClient(self.ws, timeout=1.2).request(
            {'cmd':'softScram','data':enabled},
            predicate=lambda msg: msg.get('cmd') == 'softScram_result')
        if type(reply.get('code')) is not int or reply['code'] != 0:
            raise RecoveryBlocked(f'软急停请求回执未确认，code={reply.get("code")!r}')

    def _parked(self):
        deadline = time.monotonic()+4.
        while time.monotonic()<deadline:
            status=self._status()
            if self._soft(status, True) and not fork_motion._moving(status):
                return status
            time.sleep(.10)
        raise RecoveryBlocked('未读到软急停已生效且车辆停稳的反馈')

    def _guard(self):
        with urllib.request.urlopen(self.guard_url, timeout=1.4) as response:
            state=json.load(response)
        if (not isinstance(state,dict) or not state.get('instance_id')
                or state.get('owned') is not False or state.get('manual_hold') is not False
                or state.get('manual_confirmation_required') is not False
                or state.get('state') in ('manual','fault','stopping','stopped','releasing')):
            raise RecoveryBlocked('防撞协调器已有停车、锁定，或归属无法核对')
        selected = state.get('selected')
        if not isinstance(selected,dict) or type(state.get('armed')) is not bool:
            raise RecoveryBlocked('防撞监控状态缺失')
        for name, on in selected.items():
            if on:
                channel=state.get('sensors',{}).get(name,{})
                if channel.get('fresh') is not True or channel.get('valid') is not True or channel.get('obstacle') is not False:
                    raise RecoveryBlocked(f'{name} 防撞通道有障碍或数据失效')
        task=state.get('obstacle_control') or {}
        if task.get('paused') or task.get('aborted'):
            raise RecoveryBlocked('检测任务已暂停或中止')
        return (state['instance_id'], state.get('revision'), state['armed'],
                selected, task.get('session_id'), task.get('task_generation'),
                task.get('channels'), state.get('detector_enabled'))

    def _validate(self, map_name, identity, paused_pose, laser, guard):
        from ..table_api import get_control_state
        from .recovery_gate import require_controller_idle
        status = self._status()
        if not self._soft(status, True):
            raise RecoveryBlocked('本次软急停保持状态丢失')
        # Ignore only the confirmed software latch from this interrupt.
        sanitized = dict(status)
        for key in ('issoftpause','isSoftPause'):
            if key in sanitized: sanitized[key]=False
        from ..route_control import _error_codes
        codes = _error_codes(status.get('errorcode'))+_error_codes(status.get('errcode'))
        if codes and any(code not in (0,10003,20215,60001,10032,20202) for code in codes):
            raise RecoveryBlocked(f'底盘存在其他故障：{codes}')
        for key in ('errorcode','errcode'):
            if key in sanitized and sanitized[key] is not None:
                # Preserve malformed feedback so validate_recovery rejects it.
                code = sanitized[key]
                if isinstance(code,(list,tuple)) and all(type(x) is int for x in code):
                    sanitized[key]=[x for x in code if x not in (10003, 20215)]
                elif type(code) is int and code in (10003, 20215):
                    sanitized[key]=0
        pose=fork_motion.read_pose(self.ws)
        validate_recovery(sanitized,0,pose,map_name,paused_pose)
        if self._laser()!=laser:
            raise RecoveryBlocked('激光防撞状态已改变')
        route=self._route()
        if identity is None:
            if route != 0:
                raise RecoveryBlocked('交接时控制器仍有活动任务')
            require_controller_idle(get_control_state(self.ws,timeout=.5))
        elif route == 0 or not matches_identity(identity,get_control_state(self.ws,timeout=.5)):
            raise RecoveryBlocked('原控制器路线已丢失或身份不一致')
        if self._guard() != guard:
            raise RecoveryBlocked('停车期间防撞通道或任务身份已改变')
        status=self._status()
        if not self._soft(status, True) or fork_motion._moving(status):
            raise RecoveryBlocked('解除前车辆停稳状态改变')
        if (status.get('pos') or {}).get('mapname') != map_name:
            raise RecoveryBlocked('解除前地图改变')
        if any(fork_motion._flag(status.get(k)) for k in (
                'emgstop', 'emgStop','wheellock','wheelLock','collisionwarning','collisionWarning')):
            raise RecoveryBlocked('解除前出现其他急停、锁轮或碰撞信号')
        if any(code not in (0,10003,20215,60001,10032,20202) for code in
               _error_codes(status.get('errorcode'))+_error_codes(status.get('errcode'))):
            raise RecoveryBlocked('解除前出现其他控制器故障')

    def interrupt(self, signum, frame):
        if self.pausing:
            return
        self.pausing=True
        started=time.monotonic()
        checkpoint=self.checkpoint
        try:
            owns=False
            laser=None
            if checkpoint is not None:
                try:
                    before=self._status()
                    owns=(self._soft(before, False)
                          and all(not fork_motion._flag(before.get(k)) for k in ('emgstop','emgStop'))
                          and (before.get('pos') or {}).get('mapname') == checkpoint[0])
                except Exception:
                    pass
            _say('[Ctrl+C] 请求软急停')
            try:
                self._write_stop(True)
                _say('[Ctrl+C] 软急停指令收到成功回执')
                self._parked()
                self.events.append({'action':'stop', 'status':'confirmed'})
                _say('[Ctrl+C] 已回读确认软急停生效、车辆停稳')
            except Exception as exc:
                owns=False
                self.events.append({'action':'stop', 'status':'unconfirmed', 'message':str(exc)})
                _say(f'[Ctrl+C] 未确认停车：{exc}；请现场使用实体急停')
            if owns and checkpoint is not None:
                try:
                    map_name, identity_reader, check=checkpoint
                    identity=identity_reader() if identity_reader is not None else None
                    if identity_reader is not None and not identity:
                        raise RecoveryBlocked('原路线下发状态无可核对的身份')
                    if check is not None:
                        check()
                    laser=self._laser()
                    if self.config.get('laser_switch_at_dynamic_point2') and laser not in (0,1):
                        raise RecoveryBlocked('无法确认软停时的激光防撞状态')
                    pose=fork_motion.read_pose(self.ws)
                    guard=self._guard()
                    self._validate(map_name,identity,pose,laser,guard)
                except Exception as exc:
                    owns=False
                    _say(f'[Ctrl+C] 保持停车，不能确认可续跑：{exc}')
            else:
                _say('[Ctrl+C] 当前步骤不能确认可续跑，保留软急停')
            while True:
                try:
                    answer=input('回车继续 / q 结束：').strip().lower()
                except EOFError:
                    raise RecoveryCancelled('终端关闭；保留软急停')
                if answer=='q':
                    self.events.append({'action':'quit', 'status':'cancelled'})
                    raise RecoveryCancelled('操作员结束本批；保留软急停')
                if answer:
                    continue
                if not owns:
                    _say('无法核对本次软急停或原任务，保持停车；输入 q 结束')
                    continue
                try:
                    if check is not None:
                        check()
                    self._validate(map_name,identity,pose,laser,guard)
                except Exception as exc:
                    _say(f'无法继续，保持停车：{exc}')
                    continue
                try:
                    self._write_stop(False)
                    if not self._soft(self._status(), False):
                        raise RecoveryBlocked('解除软急停未回读确认')
                except Exception as exc:
                    owns=False
                    _say(f'解除结果不明，重新请求停车：{exc}')
                    try:
                        self._write_stop(True)
                        self._parked()
                    except Exception as stop_error:
                        _say(f'重新停车未确认：{stop_error}；请现场使用实体急停')
                    continue
                self.seconds += time.monotonic()-started
                self.generation += 1
                self.events.append({'action':'resume','status':'confirmed','paused_s':time.monotonic()-started})
                _say('[Ctrl+C] 已核对并解除本次软停，继续原任务')
                return
        finally:
            self.pausing=False

    def initialize(self):
        from DynamicMapping3D.session import is_local_map_name
        from .. import runtime
        from ..control.door_motion import LaserProtection
        status=self._status()
        if self._soft(status,True):
            raise RecoveryBlocked('开局仍有软急停，请现场处理；程序不会解除')
        fork_motion.check_status(status)
        name=(status.get('pos') or {}).get('mapname')
        if not name or is_local_map_name(name):
            raise RecoveryBlocked('正式六箱开局需要定位在原全局地图')
        if fork_motion._moving(status) or self._route()!=0:
            raise RecoveryBlocked('开局底盘未停稳或路线未空闲')
        if self.config.get('laser_switch_at_dynamic_point2'):
            frame = 'batch_map' if self.config.get('batch_start', {}).get('use_local_map') else 'global_map'
            LaserProtection(self.ws, None, config=self.config, frame=frame).reset_at_start()
        runtime.clear_pickup_error_messages()
        runtime.finish_navigation_handshake()
        _say(f'[初始化] 地图={name}，车辆已停稳、路线空闲，取货握手已重置')
