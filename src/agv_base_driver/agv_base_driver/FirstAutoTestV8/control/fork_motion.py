"""六箱行驶升叉反馈；沿用独立实测的串行采样与停车确认，不创建线程。"""
import time
from ..config import FORK_HEIGHT_TOLERANCE
from ..core.moving_fork import MovingForkSample, finite_number
POLL_INTERVAL_S = 0.10
FAST_STOP_POLL_INTERVAL_S = 0.05
WHEEL_STOP_SPEED_M_S = 0.010
WHEEL_STOP_SAMPLES = 2
WHEEL_STOP_SAMPLE_GAP_S = 0.02
FEEDBACK_TIMEOUT_S = 0.5
FORK_TIMEOUT_S = 60.0

class ObservedSoftStop(RuntimeError):
    def __init__(self, message, status):
        super().__init__(message)
        self.status = status
        self.observed_at = time.monotonic()


def pose_tuple(value):
    if isinstance(value, dict):
        value = (value['x'], value['y'], value['yaw'])
    values = tuple(value)
    if len(values) != 3:
        raise ValueError('实时全局位姿必须是(x,y,yaw)')
    return tuple(finite_number(v, '实时全局位姿') for v in values)


def _flag(value):
    return value is True or value == 1 or value == '1'


def _moving(status):
    value = status.get('movement')
    if value in (0, '0', False):
        return False
    if value in (1, '1', True):
        return True
    raise RuntimeError('底盘movement状态不可用')


def localization_dimension(status):
    """沿用项目现有状态码：2=二维定位，6=三维定位；innavmap不覆盖3D状态。

    与second_box_sampling.validate_status一致，状态码存在时还要有实际地图名。
    只有旧固件完全没有statuCode时，才使用原innavmap确认方式。
    """
    if not isinstance(status, dict):
        raise RuntimeError('底盘状态格式无效，不能确认定位状态')
    if _flag(status.get('inbuildmap')):
        raise RuntimeError('当前正在建图，不能执行全局地图路线测试')
    if 'statuCode' in status:
        code = status['statuCode']
        if type(code) is not int or code not in (2, 6):
            raise RuntimeError(f'定位状态未确认：statuCode={code!r}，要求2(二维定位)或6(三维定位)；暂不下发运动')
        pos = status.get('pos')
        name = pos.get('mapname') if isinstance(pos, dict) else None
        if not isinstance(name, str) or not name.strip():
            raise RuntimeError('定位状态码有效，但当前地图名pos.mapname缺失，暂不下发运动')
        return '3d' if code == 6 else '2d'
    if _flag(status.get('innavmap')):
        return 'legacy_2d'
    value = repr(status['innavmap']) if 'innavmap' in status else '缺失'
    raise RuntimeError(f'定位状态未确认：statuCode缺失，getAgvStatus.innavmap={value}；这不是坐标读取失败，暂不下发运动')


def _check_status(status, allowed_errors, *, allow_soft=False, allow_external_pause=False):
    from ..route_control import _error_codes
    if not isinstance(status, dict):
        raise RuntimeError('底盘状态格式无效，不能确认定位状态')
    localization_dimension(status)
    pause_keys = ('emgstop', 'emgStop', 'wheellock', 'wheelLock', 'issoftpause',
                  'isSoftPause', 'collisionwarning', 'collisionWarning')
    for key in pause_keys:
        if _flag(status.get(key)):
            if allow_external_pause:
                continue
            if allow_soft and key in ('issoftpause', 'isSoftPause'):
                continue
            if key in ('issoftpause', 'isSoftPause'):
                raise ObservedSoftStop('底盘异常状态：' + key, status)
            raise RuntimeError('底盘异常状态：' + key)
    errors = _error_codes(status.get('errorcode')) + _error_codes(status.get('errcode'))
    real_errors = [code for code in errors if code not in allowed_errors]
    if real_errors:
        raise RuntimeError('底盘错误：' + str(real_errors))
    _moving(status)
    return status


def check_status(status):
    from ..core.route_fault_recovery import observe_route_status
    observe_route_status(status)
    return _check_status(status, (0, 60001, 10060, 10032, 20202, 20215))


def check_pickup_status(status, *, external_wait=False):
    """校验取货状态。外部控制期间允许物理急停/软停等待，真正接管前仍由 check_status 严格把关。"""
    return _check_status(
        status,
        (0, 60001, 10050, 10001, 10003, 20215, 10032, 20202) if external_wait else (0, 60001, 10050, 10032, 20202, 20215),
        allow_soft=external_wait,
        allow_external_pause=external_wait,
    )


def read_status(ws):
    from ..table_api import get_agv_status
    return check_status(get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S))


def read_pose(ws):
    from ..table_api import read_car_pose_from_ws
    return pose_tuple(read_car_pose_from_ws(ws, timeout=FEEDBACK_TIMEOUT_S,
                                           retries=0, context='六箱行驶升叉反馈'))


def read_height(ws):
    from ..table_api import read_fork_height
    height = finite_number(read_fork_height(ws, timeout=FEEDBACK_TIMEOUT_S), '实际叉高')
    if height < 0:
        raise ValueError('实际叉高不能为负')
    return height


def read_route_state(ws):
    from ..table_api import read_table_u8
    state = read_table_u8(ws, '211', timeout=FEEDBACK_TIMEOUT_S, retries=0)
    if isinstance(state, bool) or not isinstance(state, int) or not 0 <= state <= 255:
        raise RuntimeError('路线状态0x211无效')
    return state


def _read_route_poll_status(ws):
    from ..table_api import get_agv_status
    from ..core.route_fault_recovery import observe_route_status
    status = get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S)
    observe_route_status(status)
    return _check_status(
        status,
        (0, 60001, 10060, 10032, 20202, 10001, 10003, 20215),
        allow_soft=True,
        allow_external_pause=True,
    )


def take_sample(ws):
    active_before = read_route_state(ws) != 0
    status = _read_route_poll_status(ws)
    pose = read_pose(ws)
    height = read_height(ws)
    status_after = _read_route_poll_status(ws)
    active_after = read_route_state(ws) != 0
    return MovingForkSample(time.monotonic(), pose, height,
                            active_before and active_after,
                            _moving(status) and _moving(status_after))


def _read_parked_status(ws, obstacle_wait):
    if obstacle_wait is None:
        return read_status(ws), 0.
    status, paused_seconds = obstacle_wait(ws)
    return check_status(status), paused_seconds


def wheel_speed_stopped(ws, *, max_speed=WHEEL_STOP_SPEED_M_S, samples=WHEEL_STOP_SAMPLES):
    """通过高频 TABLE 0x20 真实轮速快速确认已停稳，规避 getAgvStatus.movement 约 1s 滞后。

    仅在真实 WebSocket 连接上启用；测试桩或读取失败时返回 False，安全回退到 movement==0。
    """
    if not hasattr(ws, 'send') or not hasattr(ws, 'recv'):
        return False
    from ..table_api import read_float_from_table
    try:
        for idx in range(int(samples)):
            speed = float(read_float_from_table(ws, '20', timeout=0.15))
            if not (speed == speed) or abs(speed) >= float(max_speed):
                return False
            if idx + 1 < int(samples):
                time.sleep(WHEEL_STOP_SAMPLE_GAP_S)
        return True
    except Exception:
        return False


def confirm_parked(ws, timeout=10.0, *, obstacle_wait=None):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status, paused_seconds = _read_parked_status(ws, obstacle_wait)
        deadline += paused_seconds
        if not _moving(status) and read_route_state(ws) == 0:
            return
        time.sleep(FAST_STOP_POLL_INTERVAL_S)
    raise TimeoutError('车辆未确认停车或路线未空闲')


def wait_height_parked(ws, target, emit, *, obstacle_wait=None):
    from ..table_api import set_fork_height
    deadline = time.monotonic() + FORK_TIMEOUT_S
    while time.monotonic() < deadline:
        status, paused_seconds = _read_parked_status(ws, obstacle_wait)
        deadline += paused_seconds
        if paused_seconds > 0.0 and hasattr(ws, 'send') and hasattr(ws, 'recv'):
            try:
                set_fork_height(ws, target)
            except Exception:
                pass
        if _moving(status) or read_route_state(ws) != 0:
            raise RuntimeError('货叉到位检查时车辆应保持停车')
        height = read_height(ws)
        emit('parked_fork_sample', height=height, target_height=target)
        if abs(height - target) <= FORK_HEIGHT_TOLERANCE:
            emit('fork_height_reached', height=height, target_height=target)
            return height
        time.sleep(POLL_INTERVAL_S)
    raise TimeoutError(f'停车后{FORK_TIMEOUT_S:.0f}秒内货叉未到{target:.2f}米')


def stop_failed_motion(ws, emit):
    """异常时软急停并清任务，读回确认停车；不解锁、不恢复、不重发。"""
    from ..table_api import get_agv_status, read_table_u8, send_emergency_stop
    from ..transport.table_client import TableClient
    send_emergency_stop(ws, timeout=2.0)
    clear_error = None
    try:
        response = TableClient(ws, timeout=1.0, retries=0).request(
            {'cmd': 'clearTask'}, predicate=lambda item:
            isinstance(item, dict) and item.get('cmd') in ('clearTask_result', 'clearTaskResult'))
        success = False
        for key in ('code', 'status'):
            if key in response:
                value = response[key]
                if value not in (None, '') and (isinstance(value, bool) or value not in (0, '0')):
                    raise RuntimeError('清任务失败：' + str(response))
                success = success or (not isinstance(value, bool) and value in (0, '0'))
        if not success:
            raise RuntimeError('清任务缺少成功回执')
    except Exception as exc:
        clear_error = str(exc)
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        try:
            status = get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S)
            if not _moving(status) and read_table_u8(ws, '211', timeout=FEEDBACK_TIMEOUT_S, retries=0) == 0:
                emit('six_box_stop_confirmed', clear_task_error=clear_error)
                return
        except Exception:
            pass
        time.sleep(POLL_INTERVAL_S)
    raise RuntimeError('六箱异常后未确认车辆停车/路线空闲，请现场处理；清任务：' + str(clear_error))
