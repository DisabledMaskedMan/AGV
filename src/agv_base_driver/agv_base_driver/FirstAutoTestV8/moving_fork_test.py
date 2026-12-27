"""独立边走边抬叉测试；默认离线预览，--execute才连接实车。

当前地图(x,y,yaw) -> (x+5,y,yaw)，全套pickup参数；全局X前进0.5m后
下发配置的交接叉高。此脚本仅执行独立验证，不启动正式六箱流程。
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time

from .config import CONFIG, FORK_HEIGHT_TOLERANCE, POINT_END, POINT_START
from .control.motion import get_motion_profile, get_node_speed
from .control.route_builder import add_node_speed, build_route
from .core.models import RouteNode
from .core.moving_fork import MovingForkMonitor, MovingForkSample, finite_number
from .core.six_box import six_box_batch_guard

DISTANCE_M = 5.0
LIFT_AFTER_X_M = 0.50
INITIAL_HEIGHT_M = 0.03
POLL_INTERVAL_S = 0.10
FEEDBACK_TIMEOUT_S = 0.5
FORK_TIMEOUT_S = 10.0
GOAL_TOLERANCE_M = 0.15


def handoff_height():
    value = finite_number(CONFIG.get('turnaround_handoff_fork_height_m', 0.11),
                          'turnaround_handoff_fork_height_m')
    if value <= 0:
        raise ValueError('turnaround_handoff_fork_height_m必须为有限正数')
    return value


def pose_tuple(value):
    if isinstance(value, dict):
        value = (value['x'], value['y'], value['yaw'])
    values = tuple(value)
    if len(values) != 3:
        raise ValueError('实时全局位姿必须是(x,y,yaw)')
    return tuple(finite_number(v, '实时全局位姿') for v in values)


def build_test_route(start_pose, *, config=None):
    start = pose_tuple(start_pose)
    end = (start[0] + DISTANCE_M, start[1], start[2])
    route = build_route([
        RouteNode(2, start, 0, POINT_START, INITIAL_HEIGHT_M),
        RouteNode(3, end, 0, POINT_END, INITIAL_HEIGHT_M),
    ])
    speed = get_node_speed('pickup', config=CONFIG if config is None else config)
    if speed is not None:
        route = add_node_speed(route, speed)
    return end, route


class EventLog:
    """JSONL每条同步落盘；任何日志写入失败都会向上抛出。"""
    def __init__(self, directory):
        folder = Path(directory)
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S_%f')
        self.path = folder / ('moving_fork_' + stamp + '.jsonl')
        self.stream = self.path.open('x', encoding='utf-8')
        self.started = time.monotonic()

    def emit(self, event, **data):
        item = {'event': event, 'utc': datetime.now(timezone.utc).isoformat(),
                'elapsed_s': time.monotonic() - self.started, **data}
        self.stream.write(json.dumps(item, ensure_ascii=False, allow_nan=False) + '\n')
        self.stream.flush()
        os.fsync(self.stream.fileno())
        if event != 'sample':
            print(json.dumps(item, ensure_ascii=False), flush=True)
            if event == 'fork_height_reached':
                print(f"货叉到位：目标{data['target_height'] * 100:.1f}厘米，实测{data['height'] * 100:.2f}厘米。", flush=True)
            elif event == 'lift_command_acknowledged':
                print(f"{data['target_height'] * 100:g}厘米升叉命令已确认；车辆继续行驶，正在监测实际叉高。", flush=True)
            elif event == 'moving_lift_observed':
                print('已观测到车辆行驶期间，实际叉高同时上升。', flush=True)
            elif event == 'result' and data.get('passed'):
                print('测试通过：已确认边走边抬叉，并在终点停车、叉高到目标高度；本脚本到此结束。', flush=True)

    def close(self):
        self.stream.close()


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


def check_status(status):
    from .route_control import _error_codes
    if not isinstance(status, dict):
        raise RuntimeError('底盘状态格式无效，不能确认定位状态')
    localization_dimension(status)
    for key in ('emgstop', 'emgStop', 'wheellock', 'wheelLock', 'issoftpause',
                'isSoftPause', 'collisionwarning', 'collisionWarning'):
        if _flag(status.get(key)):
            raise RuntimeError('底盘异常状态：' + key)
    errors = _error_codes(status.get('errorcode') or status.get('errcode'))
    if any(code not in (0, 60001) for code in errors):
        raise RuntimeError('底盘错误：' + str(errors))
    _moving(status)
    return status


def read_status(ws):
    from .table_api import get_agv_status
    return check_status(get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S))


def read_pose(ws):
    from .table_api import read_car_pose_from_ws
    return pose_tuple(read_car_pose_from_ws(ws, timeout=FEEDBACK_TIMEOUT_S,
                                           retries=0, context='独立边走边抬叉测试'))


def read_startup_pose(ws, emit):
    """先读TABLE坐标，再独立显示/验证状态，避免把状态拒绝误报为读坐标失败。"""
    from .table_api import get_agv_status
    try:
        pose = read_pose(ws)
    except Exception as exc:
        emit('startup_pose_failed', source='TABLE 0x100', message=str(exc))
        raise RuntimeError('当前全局坐标读取失败（TABLE 0x100）：' + str(exc)) from exc
    emit('startup_pose_read', source='TABLE 0x100', pose=pose)
    print(f'已读取当前全局坐标：x={pose[0]:.4f}，y={pose[1]:.4f}，yaw={pose[2]:.6f} rad', flush=True)
    try:
        status = get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S)
    except Exception as exc:
        emit('startup_status_failed', pose=pose, message=str(exc))
        raise RuntimeError('坐标已读取，但底盘定位/停车状态读取失败：' + str(exc)) from exc
    if isinstance(status, dict):
        position = status.get('pos')
        summary = {key: status.get(key) for key in
                   ('statuCode', 'innavmap', 'inbuildmap', 'movement', 'pose_probability',
                    'errorcode', 'errcode', 'emgstop', 'wheellock')}
        summary['mapname'] = position.get('mapname') if isinstance(position, dict) else None
        summary['innavmap_present'] = 'innavmap' in status
        emit('startup_status_read', pose=pose, **summary)
        print('底盘定位/停车状态：' + json.dumps(summary, ensure_ascii=False), flush=True)
    else:
        emit('startup_status_invalid', value=repr(status))
    check_status(status)
    emit('startup_localization_confirmed', dimension=localization_dimension(status),
         statuCode=status.get('statuCode'), innavmap=status.get('innavmap'))
    return pose


def read_height(ws):
    from .table_api import read_fork_height
    height = finite_number(read_fork_height(ws, timeout=FEEDBACK_TIMEOUT_S), '实际叉高')
    if height < 0:
        raise ValueError('实际叉高不能为负')
    return height


def read_route_state(ws):
    from .table_api import read_table_u8
    state = read_table_u8(ws, '211', timeout=FEEDBACK_TIMEOUT_S, retries=0)
    if isinstance(state, bool) or not isinstance(state, int) or not 0 <= state <= 255:
        raise RuntimeError('路线状态0x211无效')
    return state


def take_sample(ws):
    active_before = read_route_state(ws) != 0
    status = read_status(ws)
    pose = read_pose(ws)
    height = read_height(ws)
    status_after = read_status(ws)
    active_after = read_route_state(ws) != 0
    return MovingForkSample(time.monotonic(), pose, height,
                            active_before and active_after,
                            _moving(status) and _moving(status_after))


def confirm_parked(ws, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = read_status(ws)
        if not _moving(status) and read_route_state(ws) == 0:
            return
        time.sleep(POLL_INTERVAL_S)
    raise TimeoutError('车辆未确认停车或路线未空闲')


def wait_height_parked(ws, target, emit):
    deadline = time.monotonic() + FORK_TIMEOUT_S
    while time.monotonic() < deadline:
        if _moving(read_status(ws)) or read_route_state(ws) != 0:
            raise RuntimeError('货叉到位检查时车辆应保持停车')
        height = read_height(ws)
        emit('parked_fork_sample', height=height, target_height=target)
        if abs(height - target) <= FORK_HEIGHT_TOLERANCE:
            emit('fork_height_reached', height=height, target_height=target)
            return height
        time.sleep(POLL_INTERVAL_S)
    raise TimeoutError(f'停车后{FORK_TIMEOUT_S:.0f}秒内货叉未到{target:.2f}米')


def stop_failed_test(ws, emit):
    """不解除急停、不自动续跑；应答失败仍检查实际movement和路线空闲。"""
    from .table_api import get_agv_status, read_table_u8, send_emergency_stop
    emit('stop_requested')
    send_emergency_stop(ws, timeout=2.0)
    # 清任务使用已有协议；不自动重试写入。
    # 复用独立速度诊断中已使用的串行请求/应答匹配器，不创建第二连接。
    from .speed_test import TableClient
    client = TableClient('', timeout=1.0)
    client.ws = ws
    try:
        response = client.request({'cmd': 'clearTask'},
                                  lambda item: item.get('cmd') in ('clearTask_result', 'clearTaskResult'))
        from .speed_test import check_result
        check_result(response, '清任务', required=True)
    except Exception as exc:
        emit('clear_task_failed', message=str(exc))
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        try:
            status = get_agv_status(ws, timeout=FEEDBACK_TIMEOUT_S)
            if not _moving(status) and read_table_u8(ws, '211', timeout=FEEDBACK_TIMEOUT_S,
                                                   retries=0) == 0:
                emit('stop_confirmed')
                return
        except Exception:
            pass
        time.sleep(POLL_INTERVAL_S)
    raise RuntimeError('停止命令已尝试，但未确认车辆停车/路线空闲，需现场处理；不会解除急停')


def run_test(ws, *, emit, timeout=120.0, confirm=input):
    from .route_control import (set_fixed_pickup_parameters, start_route,
                                wait_until_stopped2)
    from .table_api import set_fork_height
    target_height = handoff_height()
    start = read_startup_pose(ws, emit)
    confirm_parked(ws)
    end, route = build_test_route(start)
    emit('plan', start=start, end=end, profile='pickup',
         parameters=CONFIG['fixed_route_parameters']['pickup'],
         initial_height=INITIAL_HEIGHT_M, target_height=target_height,
         lift_after_global_x_m=LIFT_AFTER_X_M)
    print(f'实际起点 {start} -> 终点 {end}；保持Y/yaw，全局X增加5米。', flush=True)
    print('全套使用pickup参数；确认空载、全程无人无障碍且人员持有急停。', flush=True)
    answer = confirm('回车执行；输入q取消：').strip().lower()
    if answer:
        emit('cancelled')
        return None
    touched = False
    try:
        confirm_parked(ws)
        current = read_pose(ws)
        if math.hypot(current[0] - start[0], current[1] - start[1]) > 0.05 or abs(
                (current[2] - start[2] + math.pi) % (2 * math.pi) - math.pi) > 0.05:
            raise RuntimeError('确认期间车辆位姿发生变化，请重新启动测试读取起点')
        # 在任何可能改变控制器/货叉/路线的调用前标记，捕获应答丢失的情况。
        touched = True
        set_fixed_pickup_parameters(ws)
        height = read_height(ws)
        emit('initial_fork_height', height=height)
        if abs(height - INITIAL_HEIGHT_M) > FORK_HEIGHT_TOLERANCE:
            emit('initial_fork_command_intent', target_height=INITIAL_HEIGHT_M)
            set_fork_height(ws, INITIAL_HEIGHT_M)
        wait_height_parked(ws, INITIAL_HEIGHT_M, emit)
        monitor = MovingForkMonitor(
            sample=take_sample,
            trigger=lambda s: s.pose[0] - start[0] >= LIFT_AFTER_X_M,
            send_height=set_fork_height, target_height=target_height, emit=emit)
        emit('route_start_intent', start=start, end=end)
        start_route(ws, route, use_table_state=True)
        emit('route_started')
        wait_until_stopped2(ws, timeout, route_started=True,
                            on_poll=monitor, poll_interval=POLL_INTERVAL_S)
        confirm_parked(ws)
        actual = read_pose(ws)
        emit('route_stopped', pose=actual)
        if math.hypot(actual[0] - end[0], actual[1] - end[1]) > GOAL_TOLERANCE_M:
            raise RuntimeError('路线结束但实际位置未到5米目标范围')
        if not monitor.triggered:
            monitor.require_verified()
        wait_height_parked(ws, target_height, emit)
        monitor.require_verified()
        result = {'passed': True, 'overlap_observed': True, 'actual_end': actual,
                  'samples': monitor.samples, 'stage_two_enabled': False}
        emit('result', **result)
        return result
    except BaseException as exc:
        try:
            emit('failed', error_type=type(exc).__name__, message=str(exc))
        finally:
            if touched:
                # 安全停车不能被日志写入失败阻止。
                def safe_emit(event, **data):
                    try:
                        emit(event, **data)
                    except Exception:
                        print(event, data, flush=True)
                try:
                    stop_failed_test(ws, safe_emit)
                except Exception as stop_exc:
                    safe_emit('stop_unconfirmed', message=str(stop_exc))
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='连接实车并经回车确认后执行')
    parser.add_argument('--url', default='ws://192.168.31.7:6060')
    parser.add_argument('--timeout-s', type=float, default=120.0)
    parser.add_argument('--log-dir', default=str(Path(__file__).parent / 'logs' / 'moving_fork'))
    args = parser.parse_args(argv)
    if not math.isfinite(args.timeout_s) or args.timeout_s <= 0:
        parser.error('--timeout-s必须为有限正数')
    try:
        target_height = handoff_height()
    except ValueError as exc:
        parser.error(str(exc))
    profile = get_motion_profile('pickup')
    node_speed = get_node_speed('pickup')
    print('路线：(x₀,y₀,yaw₀) -> (x₀+5.0,y₀,yaw₀)；直线，保持原yaw。')
    print('pickup参数：' + json.dumps(CONFIG['fixed_route_parameters']['pickup'], ensure_ascii=False))
    print(f'pickup寄存器：{profile.as_table_values()}；节点速度={node_speed}')
    print(f'起始叉高0.03m；实际全局X增加0.50m且路线运行时升至{target_height:.2f}m；不等待叉到位再行驶。')
    if any(not math.isfinite(v) or v < 0 for v in profile.as_table_values().values()):
        parser.error('pickup参数必须为有限非负数')
    if not args.execute:
        print('离线预览：未连接车辆、未创建日志、未发送命令。加--execute才执行。')
        return 0
    import websocket
    with six_box_batch_guard():
        log = EventLog(args.log_dir)
        ws = None
        try:
            log.emit('test_started', kind='standalone_moving_fork', stage_two_enabled=False)
            ws = websocket.create_connection(args.url, timeout=2.0)
            result = run_test(ws, emit=log.emit, timeout=args.timeout_s, confirm=input)
            return 0 if result is not None else 2
        except KeyboardInterrupt:
            try:
                log.emit('test_interrupted', message='用户中断测试')
            except Exception:
                pass
            print('独立测试中断；未启动六箱任务，请核对停车状态。', flush=True)
            return 130
        except Exception as exc:
            try:
                log.emit('test_failed', error_type=type(exc).__name__, message=str(exc))
            except Exception:
                pass
            print('测试未通过：' + str(exc), flush=True)
            return 1
        finally:
            try:
                if ws is not None:
                    ws.close()
            finally:
                log.close()
                print('测试日志：' + str(log.path), flush=True)


if __name__ == '__main__':
    raise SystemExit(main())
