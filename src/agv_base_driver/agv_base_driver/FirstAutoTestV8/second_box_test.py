"""Second-box entry test. Requires verified geometry and explicit operator start."""
import argparse
from contextlib import closing
import json
import math
import queue
import secrets
import signal
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

from .second_box_preview import prepare
from .second_box_session import (SessionStore, cleanup_saved_test, finish_failed_guard,
                                 reference_point18, disable_owned_dynamic, end_owned_test)
from .second_box_supervisor import Supervisor
from .second_box_policy import without_route_clear_notice


class GuardClient:
    def __init__(self, url='http://127.0.0.1:8777'):
        self.url = url.rstrip('/')

    def _request(self, path, body=None, timeout=.5):
        raw = None if body is None else json.dumps(body).encode()
        req = urllib.request.Request(self.url + path, data=raw,
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=timeout) as response:
                return json.loads(response.read())
        except urllib.error.HTTPError as exc:
            raise ValueError(exc.read().decode('utf-8', 'replace')) from exc

    def state(self): return self._request('/state')
    def control(self, action, **kw):
        return self._request('/control', dict(action=action, **kw),
                             timeout=3 if action == 'release_test_stop' else .5)
    def heartbeat(self, token, data): return self.control('test_heartbeat', token=token, data=data)
    def pause_heads(self, token): return self.control('pause_test_heads', token=token)
    def abort(self, reason): return self.control('abort', reason=reason)
    def abort_test(self, reason): return self.control('abort_test', reason=reason)


def wait_until(predicate, timeout, description):
    end = None if timeout is None else time.monotonic() + timeout
    while end is None or time.monotonic() < end:
        result = predicate()
        if result: return result
        time.sleep(.1)
    raise TimeoutError(description)


def interrupted(_signum, _frame):
    raise KeyboardInterrupt('测试收到退出信号')


def external_commands(supervisor, worker_stop, read_input=input):
    """Input must not hide a failed safety watcher or a disconnected terminal."""
    commands = queue.Queue()

    def reader():
        while not worker_stop.is_set():
            try:
                commands.put(('command', read_input('').strip()))
            except (EOFError, OSError) as exc:
                commands.put(('closed', str(exc)))
                return

    threading.Thread(target=reader, daemon=True).start()
    while not worker_stop.is_set():
        if supervisor.failure:
            raise RuntimeError('安全监控异常：' + supervisor.failure)
        try:
            kind, value = commands.get(timeout=.1)
        except queue.Empty:
            continue
        if supervisor.failure:
            raise RuntimeError('安全监控异常：' + supervisor.failure)
        if kind == 'closed':
            raise RuntimeError('人工操作终端断开，测试保持停车')
        yield value


def test_motion_profile():
    from .config import CONFIG
    from .second_box_motion import PARAMETERS
    fields = ('最大速度', '最大转向角时线速度', '基本加速度', '基本减速度', '舵轮加速度',
              '最大减速距离', '一级减速距离', '一级减速速度', '二级减速距离', '二级减速速度')
    profile = dict(CONFIG['fixed_route_parameters']['loading_route2'])
    profile.update({'最大速度': .1, '最大转向角时线速度': .1, '最大减速距离': 10.,
                    '一级减速速度': min(profile['一级减速速度'], .1),
                    '二级减速速度': min(profile['二级减速速度'], .05)})
    result = dict(zip(PARAMETERS, (float(profile[k]) for k in fields)))
    if any(not math.isfinite(v) or v < 0 for v in result.values()):
        raise ValueError('第二箱低速测试参数无效')
    return result


def status_line(data, state, estimate):
    def number(value, digits=3):
        return f'{value:.{digits}f}' if isinstance(value, (int, float)) and math.isfinite(value) else '—'
    parts = [f'剩余 {number(data.get("remaining"))}m',
             f'最新坐标框 {number(data.get("effective_max_x"))}m']
    if data.get('holding_pose'):
        parts.append('保持上次框，等待坐标')
    applied = data.get('detection_snapshot') or {}
    if applied.get('valid'):
        parts.append('最近点云框 '+number(applied.get('max_x'))+'m')
    if estimate:
        parts += [dict(waiting='等待直线段', tracking='补点跟踪', fault='预测故障').get(estimate.get('stage'), '等待输入'),
                  f'原始0x100 {number(estimate.get("raw_remaining"))}m',
                  f'预测 {number(estimate.get("estimated_remaining"))}m',
                  f'预测边界 {number(estimate.get("predicted_max_x"))}m',
                  f'速度 {number(estimate.get("feedback_speed"), 2)}m/s']
        if estimate.get('diagnostic_warning'):
            parts.append('旁路告警')
        if estimate.get('feedback_alignment_valid') is False:
            parts.append('反馈时序待核实')
        detected = estimate.get('detection_snapshot') or {}
        if detected.get('valid'):
            age=detected.get('age_s')
            label='检测实用' if isinstance(age,(int,float)) and -.02<=age<=.5 else '历史检测'
            parts.append(label+' '+number(detected.get('max_x'))+'m')
            parts.append('position_source='+str(detected.get('position_source', 'unknown')))
        if estimate.get('logging_complete') is False:
            parts.append('日志不完整')
    if data.get('remaining_valid') is False:
        parts.append('保守范围检测；剩余距离未更新')
    parts.append('监控 '+str(state.get('state', '未知')))
    return ' | '.join(parts)


def stop_line(stop):
    labels = {'3d':'主雷达', '2d':'二维雷达', 'suspended143':'悬空143', 'suspended110':'悬空110'}
    details = []
    for name, source in (stop.get('sources') or {}).items():
        clusters = [c for roi in (source.get('diagnostics') or {}).get('rois', [])
                    for c in roi.get('clusters', [])]
        detail = labels.get(name, name)+('：障碍点簇' if source.get('obstacle') else '：输入无效')
        if clusters:
            detail += f' {sum(c["points"] for c in clusters)}点，最近X={min(c["min"][0] for c in clusters):.3f}m'
        details.append(detail)
    return '停车：'+('；'.join(details) or stop.get('reason', '原因未知'))+(
        '；底盘已确认' if stop.get('acknowledged') else '；底盘尚未确认')


def write_speed_limits(ws):
    from .table_api import read_float_from_table, write_table_float
    limits = test_motion_profile()
    for address, value in limits.items():
        write_table_float(ws, address, value)
        actual = read_float_from_table(ws, address)
        if not math.isfinite(actual) or abs(actual-value) > 1e-5:
            raise RuntimeError('运动参数回读失败：0x' + address)
    write_table_float(ws, '220', limits['220'])
    actual = read_float_from_table(ws, '220')
    if not math.isfinite(actual) or abs(actual-limits['220']) > 1e-5:
        raise RuntimeError('最后刷新速度上限0x220失败')
    return limits


def require_external_stopped(ws):
    from .speed_test import error_info
    from .table_api import get_agv_status, get_control_state, control_state_is_idle
    status = get_agv_status(ws)
    codes, unknown = error_info(without_route_clear_notice(status))
    codes = codes - {10032}  # Installation's manual-mode notice; retain raw status.
    speed = status.get('agvSpeed')
    try:
        velocities = [float(speed[k]) for k in ('x', 't')]
    except (TypeError, KeyError, ValueError):
        velocities = [float('nan')]
    if (status.get('movement') != 0 or status.get('issoftpause') is not False or
            status.get('emgstop') is not False or status.get('collisionwarning') is not False or
            codes or unknown or any(not math.isfinite(v) or abs(v) > .005 for v in velocities) or
            not control_state_is_idle(get_control_state(ws))):
        raise RuntimeError('底盘未停稳、存在故障或路线控制器非空闲：'
                           f'movement={status.get("movement")}，速度={speed}，'
                           f'故障码={sorted(codes)}，未知故障={unknown}，'
                           f'软急停={status.get("issoftpause")}，急停={status.get("emgstop")}，'
                           f'碰撞={status.get("collisionwarning")}')
    return status


def prepare_external(ws, controller_url, reporter, expected_map, point18, point20):
    """Bind a fixed, operator-supplied target without scanning or writing a route."""
    from types import SimpleNamespace
    from .dynamic_roi_telemetry import read_map_identity
    from .table_api import read_car_pose_from_ws
    before_map = read_map_identity(controller_url)
    if expected_map is not None and before_map.split(':', 1)[-1] != expected_map:
        raise RuntimeError('当前地图与本次确认的地图不一致')
    if point18 is None:
        point18 = reference_point18(point20)
    if (any(not math.isfinite(v) for v in (*point18, *point20)) or
            math.hypot(point20[0]-point18[0], point20[1]-point18[1]) < 1e-6):
        raise ValueError('本次目标点无效或18点和20点重合')
    status = require_external_stopped(ws)
    from .speed_test import error_info
    if 60001 in error_info(status)[0]:
        print('底盘提示60001：收到清除路线任务指令，停车。本次测试不将此提示视为故障；原始状态保留，不解除停车。', flush=True)
    pose = read_car_pose_from_ws(ws, context='第二箱外部调度起点')
    start = [float(pose[k]) for k in ('x', 'y', 'yaw')]
    if not all(map(math.isfinite, start)) or read_map_identity(controller_url) != before_map:
        raise RuntimeError('当前位姿或地图无效')
    task = SimpleNamespace(point_18=tuple(point18), point_20=tuple(point20))
    result = dict(mode='external_dispatch_monitor', map_id=before_map, start_pose=start,
                  target_point18=list(task.point_18), target_point20=list(task.point_20), max_speed_m_s=.1,
                  note='外部调度模式不发送路线或运动命令')
    print('目标20：({:.4f}, {:.4f}, {:.5f})；地图：{}'.format(*task.point_20, before_map), flush=True)
    return result, task, None


def main(argv=None):
    import websocket
    from .dynamic_roi_telemetry import Reporter
    from .second_box_ros import TestRos
    from .route_control import start_route, wait_until_stopped2
    from .dynamic_roi_telemetry import read_map_identity
    from .table_api import read_car_pose_from_ws, get_agv_status

    parser = argparse.ArgumentParser(description='第二箱动态范围专项实车测试')
    parser.add_argument('controller_url', nargs='?', default='ws://192.168.31.7:6060')
    parser.add_argument('--guard-url', default='http://127.0.0.1:8777')
    parser.add_argument('--external-dispatch', action='store_true', help='仅监控外部调度，使用本次现场确认的地图和点位')
    parser.add_argument('--map-id', help='本次现场确认的地图名')
    parser.add_argument('--point18', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--point20', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--cleanup', action='store_true', help='清理本机记录且已停稳的失败会话')
    parser.add_argument('--motion-compensation', choices=('off', 'shadow', 'on'), default='off')
    parser.add_argument('--motion-start', choices=('rolling', 'immediate'), default='rolling')
    parser.add_argument('--motion-input', choices=('table', 'native'), default='table',
                        help='native使用原始/odom和map→odom，当前仅供shadow验证')
    parser.add_argument('--native-ros-url', default='ws://192.168.31.7:9090')
    parser.add_argument('--motion-qualification', help='可选的滚动锚点运动/时钟校验JSON')
    args = parser.parse_args(argv)
    if args.motion_compensation != 'off' or args.motion_start != 'rolling' or args.motion_input != 'table' or args.motion_qualification:
        parser.error('第二箱测试已改为TABLE 0x100直接坐标缩框；旧运动补偿参数已停用，请去掉这些参数')
    if args.external_dispatch and args.point20 is None and not args.cleanup:
        raw = input('输入点20的 x y yaw（米、弧度）：').split()
        if len(raw) != 3:
            parser.error('点20需要三个数值：x y yaw')
        try:
            args.point20 = list(map(float, raw))
        except ValueError:
            parser.error('点20需要三个有效数值')
    if args.point20 is not None:
        reference_point18(args.point20)
    guard, reporter, ros, token = GuardClient(args.guard_url), None, None, None
    store = SessionStore()
    store.acquire()
    try:
        previous_session = store.read()
    except Exception:
        store.close()
        raise
    if args.cleanup:
        if previous_session is None:
            store.close()
            raise RuntimeError('本机没有可清理的失败会话')
        reporter = None
        ros = TestRos((0., 0., 0.))
        try:
            wait_until(lambda: ros.inputs()[1], 5, '动态检测状态未收到')
            time.sleep(.5)
            cleanup_saved_test(guard, ros, store, previous_session)
            print('已清理本次失败会话；底盘软急停和人工锁定保持。')
            return
        finally:
            ros.close()
            store.close()
    if previous_session:
        store.close()
        raise RuntimeError('检测到未完成的测试会话，请先运行 --cleanup')
    worker_stop = threading.Event()
    watcher = None
    motion = None
    session_armed = False
    completed = False
    dynamic_started = False
    initial_dynamic_off = False
    session_record = None
    original_signals = {sig: signal.getsignal(sig) for sig in (signal.SIGTERM, signal.SIGHUP)}
    for sig in original_signals:
        signal.signal(sig, interrupted)
    log_dir = Path(__file__).parent / 'logs' / 'second_box_roi_test'
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / (time.strftime('%Y%m%d_%H%M%S') + '.jsonl')
    print('测试记录：', log_path, flush=True)
    try:
        initial_guard = guard.state()
        if not initial_guard.get('instance_id') or 'revision' not in initial_guard:
            raise RuntimeError('全局监控尚未加载会话清理接口，需要先更新服务')
        if (initial_guard.get('manual_hold') or
                initial_guard.get('test_active') or initial_guard.get('test_session_id') or
                initial_guard.get('soft_stop') is not False or initial_guard.get('emergency') is not False):
            raise RuntimeError('监控未关闭、人工锁定未处理或底盘急停状态不明确，拒绝测试准备')
        if initial_guard.get('armed') and (initial_guard.get('state') != 'clear' or
                not initial_guard.get('selected', {}).get('3d')):
            raise RuntimeError('8090全局监控已开启时，必须选择货箱三维且监控状态正常')
        ros = TestRos(args.point20 or (0., 0., 0.))
        wait_until(lambda: ros.inputs()[1], 5, '动态检测状态未收到')
        if ros.inputs()[1]['enabled']:
            raise RuntimeError('动态模式已被其他会话启用，拒绝接管')
        time.sleep(.5)
        if ros.publisher_counts()['loading_context'] != 0:
            raise RuntimeError('已有任务心跳发布者，拒绝启动第二个测试')
        reporter = Reporter(args.controller_url, direct_pose=True)
        with closing(websocket.create_connection(args.controller_url, timeout=5)) as ws:
            result, task, route = (prepare_external(ws, args.controller_url, reporter,
                                                   args.map_id, args.point18, args.point20)
                                   if args.external_dispatch else prepare(ws, args.controller_url, reporter=reporter))
            snapshot = reporter.snapshot()
            if not snapshot['valid'] or snapshot['map_id'] != result['map_id']:
                raise RuntimeError('扫描会话地图绑定无效')
            reporter.set_task(2, task.point_18, task.point_20, 'loading')
            snapshot = reporter.snapshot()
            if not snapshot['valid']:
                raise RuntimeError('第二箱目标上报无效')
            reporter.check_health()
            ros.target = tuple(task.point_20)
            print('第二箱直接坐标缩框：TABLE 0x100；缺少新坐标时保持上次框。', flush=True)
            wait_until(lambda: ros.publisher_counts() == {'loading_context': 1, 'vehicle_pose': 1},
                       5, '动态输入发布者数量不是各一个')
            wait_until(lambda: ros.detection_state('3d') is not None,
                       5, '未收到货箱三维检测状态')
            if ros.detection_state('3d') is not True:
                raise RuntimeError('请先在8090开启货箱三维检测；其他检测通道由网页当前选择决定')
            wait_until(lambda: ros.inputs()[1], 5, '动态检测状态未收到')
            if ros.inputs()[1]['enabled']:
                raise RuntimeError('原三维动态模式已在其他会话中启用，拒绝接管')
            initial_dynamic_off = True
            def input_ready():
                reporter.check_health()
                pose, dynamic = ros.inputs()
                return bool(pose and dynamic and pose['valid'] and not pose['binding_invalidated'] and
                    pose['map_id'] == result['map_id'] and dynamic['map_id'] == result['map_id'] and
                    dynamic['session_id'] == snapshot['session_id'] and
                    dynamic['target_version'] == snapshot['target_version'] and
                    time.monotonic()-pose['received']+pose['acquisition'] <= .5 and
                    dynamic['context_age'] <= .5 and dynamic['pose_age'] <= .5)
            wait_until(input_ready, 5, '任务心跳、定位或地图绑定尚未就绪')
            nonce = secrets.token_urlsafe(32)
            state = guard.state()
            session_record = dict(session_id=snapshot['session_id'], token=nonce,
                target_version=snapshot['target_version'], map_id=result['map_id'],
                guard_instance=state['instance_id'], guard_revision=state['revision'])
            store.write(session_record)
            # Mark before the request: even a lost response needs ownership-checked cleanup.
            session_armed = True
            guard.control('prepare_manual_test', session_id=session_record['session_id'], cleanup_token=nonce,
                          expected_revision=state['revision'], instance_id=state['instance_id'])
            ros.set_dynamic(True, expected_session=snapshot['session_id'],
                            expected_version=snapshot['target_version'])
            dynamic_started = True
            def dynamic_ready():
                pose, dynamic = ros.inputs()
                return bool(pose and pose['valid'] and dynamic and dynamic['mode'] in ('dynamic', 'conservative') and
                            dynamic['evaluation_valid'] and not dynamic['fault'] and
                            dynamic['session_id'] == snapshot['session_id'])
            last_wait_notice = [0.0]
            def dynamic_ready_verbose():
                pose, dynamic = ros.inputs()
                if dynamic_ready():
                    return True
                if dynamic and dynamic.get('fault'):
                    raise RuntimeError('动态检测报告真实故障：' + str(dynamic.get('reason') or '原因未知'))
                if time.monotonic() - last_wait_notice[0] < 3:
                    return False
                last_wait_notice[0] = time.monotonic()
                reasons = []
                if not pose or not pose.get('valid'):
                    reasons.append('位姿无效')
                if dynamic:
                    if dynamic.get('mode') not in ('dynamic', 'conservative'):
                        reasons.append(f'mode={dynamic.get("mode")}')
                    if not dynamic.get('evaluation_valid'):
                        reasons.append('evaluation_valid=False')
                    if dynamic.get('fault'):
                        reasons.append(f'fault={dynamic.get("reason")}')
                    if dynamic.get('session_id') != snapshot['session_id']:
                        reasons.append('session_id不匹配')
                else:
                    reasons.append('dynamic状态未收到')
                print('等待动态范围就绪：' + '；'.join(reasons), flush=True)
                return False
            wait_until(dynamic_ready_verbose, None, '动态范围尚未进入有效状态')
            guard.control('arm_prepared_test', token=nonce, session_id=session_record['session_id'])
            wait_until(lambda: guard.state().get('state') == 'clear', 5, '全局监控未就绪')
            begun = guard.control('begin_manual_test', session_id=session_record['session_id'])
            token = begun['test_token']
            if token != session_record['token']:
                raise RuntimeError('测试会话凭据不匹配')
            supervisor = Supervisor(guard, ros, token, map_id=result['map_id'],
                                    session=snapshot['session_id'], version=snapshot['target_version'],
                                    start_pose=result['start_pose'], motion_start=args.motion_start, direct_pose=True)
            ready = threading.Event()

            def watch():
                last_stop = None
                last_motion_state = None
                reported_motion_warnings = set()
                last_display = 0
                try:
                    with log_path.open('a', encoding='utf-8') as log:
                        while not worker_stop.is_set():
                            reporter.check_health()
                            pose, dynamic = ros.inputs()
                            estimate = motion.snapshot() if motion else None
                            if estimate and dynamic:
                                estimate['detection_snapshot'] = dynamic.get('detection_snapshot')
                            data = supervisor.step(pose, dynamic, estimate)
                            if estimate:
                                from .second_box_motion import write_display_state
                                write_display_state(store.directory, session_record['session_id'],
                                                    session_record['guard_instance'], estimate)
                            state = guard.state()
                            ros.record_guard(state)
                            stop = state.get('last_stop')
                            # Point samples may change while the same stop remains active.
                            event = stop_line(stop) if stop else None
                            log.write(json.dumps({'time': time.time(), 'data': data, 'guard': state},
                                                 ensure_ascii=False) + '\n')
                            log.flush()
                            if event != last_stop and stop:
                                print(event, flush=True)
                            last_stop = event
                            if estimate:
                                for warning in estimate.get('diagnostic_warnings_seen', []):
                                    if warning not in reported_motion_warnings:
                                        print('旁路告警（继续记录）：'+warning, flush=True)
                                        reported_motion_warnings.add(warning)
                                motion_state = (estimate.get('stage'), estimate.get('valid'), estimate.get('reason'),
                                                estimate.get('parameters_overridden'))
                                if motion_state != last_motion_state:
                                    if not last_motion_state or motion_state[0] != last_motion_state[0]:
                                        print('运动阶段：'+dict(waiting='等待末段直线', tracking='补点跟踪', fault='故障').get(estimate.get('stage'), '等待输入'), flush=True)
                                    if not estimate.get('valid'):
                                        print('预测不可用：'+str(estimate.get('reason'))+
                                              ('；旁路中，实际检测仍使用原始位置' if estimate.get('mode') == 'shadow' else ''), flush=True)
                                    if estimate.get('parameters_overridden'):
                                        print('运动参数被覆盖：本轮不能验收低速配置。', flush=True)
                                last_motion_state = motion_state
                            if time.monotonic()-last_display >= 2:
                                print(status_line(data, state, estimate), flush=True)
                                last_display = time.monotonic()
                            ready.set()
                            worker_stop.wait(.1)
                except Exception as exc:
                    supervisor.failure = str(exc)
                    try:
                        guard.abort_test('第二箱安全监控异常：' + supervisor.failure)
                    except Exception as stop_exc:
                        print('监控异常停车请求未确认：', stop_exc, flush=True)
                    print('第二箱安全监控异常：', exc, flush=True)
                    ready.set()

            watcher = threading.Thread(target=watch, daemon=True)
            watcher.start()
            if not ready.wait(3) or supervisor.failure:
                raise RuntimeError('测试安全监控未就绪：' + str(supervisor.failure))
            if args.external_dispatch:
                if read_map_identity(args.controller_url) != result['map_id']:
                    raise RuntimeError('准备速度上限前地图已变化')
                fresh = read_car_pose_from_ws(ws, context='外部调度监控就绪前核对')
                old = result['start_pose']
                if (math.hypot(fresh['x']-old[0], fresh['y']-old[1]) > .03 or
                        abs(math.remainder(fresh['yaw']-old[2], 2*math.pi)) > math.radians(3)):
                    raise RuntimeError('车辆已离开预览起点，必须重新准备')
                require_external_stopped(ws)
                if guard.state().get('state') != 'clear':
                    raise RuntimeError('车辆或安全监控未处于可准备状态')
                limits = write_speed_limits(ws)
                if motion: motion.expect_parameters(limits)
                if supervisor.failure or guard.state().get('state') != 'clear':
                    raise RuntimeError('速度准备期间安全状态改变')
                print('减速参数已回读：上限0.10m/s；1.5m→0.10m/s；0.5m→0.05m/s；最大减速距离10m。', flush=True)
                print('动态范围和监控已就绪；现在可从外部调度软件发送路线。启动速度参数设为0.10米/秒，实际速度超过此值不单独触发软急停。', flush=True)
                print('可在8090观察并切换其他检测通道；障碍清除且检测恢复后会自动解除本测试发出的软急停。到达目标并停稳后输入 finish。详细数据写入日志。', flush=True)
                for command in external_commands(supervisor, worker_stop, read_input=input):
                    if command == 'finish':
                        from .speed_test import error_info
                        from .table_api import get_control_state, control_state_is_idle
                        actual = read_car_pose_from_ws(ws, context='外部调度终点核对')
                        status = get_agv_status(ws)
                        state = guard.state()
                        codes, unknown = error_info(without_route_clear_notice(status))
                        codes = codes - {10032}
                        current_dynamic = ros.inputs()[1] or {}
                        if (status.get('movement') != 0 or status.get('issoftpause') is not False or
                                status.get('emgstop') is not False or codes or unknown or
                                not control_state_is_idle(get_control_state(ws)) or
                                read_map_identity(args.controller_url) != result['map_id'] or
                                state.get('state') != 'clear' or
                                current_dynamic.get('remaining_valid', True) is not True or
                                math.hypot(actual['x']-task.point_20[0], actual['y']-task.point_20[1]) > .05):
                            print('尚未停稳到达目标或监控未恢复，继续监控。', flush=True)
                            continue
                        require_external_stopped(ws)
                        break
                if supervisor.failure:
                    raise RuntimeError('安全监控异常：' + supervisor.failure)
                if motion and motion.snapshot().get('parameters_overridden'):
                    print('运动参数曾被调度覆盖：本轮低速参数验收不通过，记录保留。', flush=True)
                worker_stop.set()
                watcher.join(timeout=2)
                end_owned_test(guard, session_record, store)
                session_armed = False
                disable_owned_dynamic(ros, session_record)
                dynamic_started = False
                store.clear()
                completed = True
                print('外部调度测试结束，监控已关闭。日志：', log_path, flush=True)
                return
            print('请核对上述路线、0.10米/秒上限和现场；输入 START 开始，其他输入取消：', flush=True)
            if input().strip() != 'START':
                raise RuntimeError('操作员取消测试')
            if supervisor.failure:
                raise RuntimeError('安全监控异常：' + supervisor.failure)
            if read_map_identity(args.controller_url) != result['map_id']:
                raise RuntimeError('启动前地图已变化')
            fresh = read_car_pose_from_ws(ws, context='第二箱启动前核对')
            old = result['start_pose']
            if (math.hypot(fresh['x']-old[0], fresh['y']-old[1]) > .03 or
                    abs(math.remainder(fresh['yaw']-old[2], 2*math.pi)) > math.radians(3)):
                raise RuntimeError('车辆已离开预览起点，必须重新扫描')
            status = get_agv_status(ws)
            if status.get('movement') != 0 or guard.state().get('state') != 'clear':
                raise RuntimeError('车辆或安全监控未处于可启动状态')
            limits = write_speed_limits(ws)
            if motion: motion.expect_parameters(limits)
            print('测试减速参数已完整回读。', flush=True)
            if supervisor.failure or guard.state().get('state') != 'clear':
                raise RuntimeError('速度准备期间安全状态改变')
            threading.Thread(target=operator, daemon=True).start()
            start_route(ws, route, pause_on_emergency=True, use_table_state=True)
            wait_until_stopped2(ws, timeout=3600, pause_on_emergency=True, route_started=True)
            if supervisor.failure:
                raise RuntimeError('路线结束时安全监控异常：' + supervisor.failure)
            actual = read_car_pose_from_ws(ws, context='第二箱路线终点')
            if math.hypot(actual['x']-task.point_20[0], actual['y']-task.point_20[1]) > .05:
                raise RuntimeError('停车位置距离第二箱目标超过0.05米')
            worker_stop.set()
            watcher.join(timeout=2)
            end_owned_test(guard, session_record, store)
            session_armed = False
            disable_owned_dynamic(ros, session_record)
            dynamic_started = False
            store.clear()
            completed = True
            print('第二箱测试结束，车辆已停；全局监控已关闭。日志：', log_path, flush=True)
    finally:
        worker_stop.set()
        if watcher: watcher.join(timeout=3)
        if session_armed and not completed:
            try:
                finish_failed_guard(guard, session_record, save_record=store.write)
                store.write(session_record)
                if ros and initial_dynamic_off:
                    disable_owned_dynamic(ros, session_record)
                    dynamic_started = False
                store.clear()
                print('失败测试已结束；未设置人工锁定，软急停保持并等待人工确认。', flush=True)
            except Exception as exc:
                print('停车或失败会话退出未确认，恢复记录已保留：', exc, flush=True)
                print('车辆停稳后执行 ./scripts/test_second_box_dynamic.sh --cleanup；不会解除软急停。', flush=True)
        if ros and not session_armed and not completed:
            try:
                if guard.state().get('armed') is False:
                    current_dynamic = ros.inputs()[1]
                    if initial_dynamic_off and (dynamic_started or not current_dynamic or current_dynamic['enabled']):
                        ros.set_dynamic(False, expected_session=snapshot['session_id'],
                                        expected_version=snapshot['target_version'])
                        dynamic_started = False
                    if session_record:
                        store.clear()
            except Exception as exc:
                print('测试准备状态恢复未确认，请检查工作台：', exc, flush=True)
        try:
            try:
                if motion: motion.close()
            finally:
                if reporter: reporter.close(success=completed)
        finally:
            try:
                if ros: ros.close()
            finally:
                store.close()
                for sig, handler in original_signals.items():
                    signal.signal(sig, handler)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('测试已中断；请核对上方停车及清理结果。', flush=True)
        raise SystemExit(130)
    except (RuntimeError, ValueError, TimeoutError) as exc:
        print('测试未完成：'+str(exc), flush=True)
        raise SystemExit(1)
