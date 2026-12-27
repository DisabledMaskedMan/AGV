"""External-route second-box test using the public obstacle facade. No route dispatch."""
import argparse
from contextlib import closing
import json
import math
from pathlib import Path
import queue
import signal
import threading
import time

from .obstacle_control import ObstacleClient


def parser():
    p = argparse.ArgumentParser(description='第二箱直接坐标测试：统一接口，路线由操作员另外发送')
    p.add_argument('controller_url', nargs='?', default='ws://192.168.31.7:6060')
    p.add_argument('--guard-url', default='http://127.0.0.1:8777')
    p.add_argument('--control-url', default='ws://127.0.0.1:8090/api/obstacle-control/ws')
    p.add_argument('--external-dispatch', action='store_true')
    p.add_argument('--map-id')
    p.add_argument('--point18', type=float, nargs=3)
    p.add_argument('--point20', type=float, nargs=3)
    p.add_argument('--cleanup', action='store_true')
    p.add_argument('--motion-compensation', choices=('off','shadow','on'), default='off')
    p.add_argument('--motion-start', choices=('rolling','immediate'), default='rolling')
    p.add_argument('--motion-input', choices=('table','native'), default='table')
    p.add_argument('--native-ros-url', default='ws://192.168.31.7:9090')
    p.add_argument('--motion-qualification')
    return p


def main(argv=None):
    p = parser()
    args = p.parse_args(argv)
    if args.cleanup:
        # Historical cleanup receipts remain supported; never release a held stop here.
        from .FirstAutoTestV8.second_box_test import main as legacy
        return legacy([args.controller_url, '--guard-url', args.guard_url, '--external-dispatch', '--cleanup'])
    if args.motion_compensation != 'off' or args.motion_start != 'rolling' or args.motion_input != 'table' or args.motion_qualification:
        p.error('第二箱固定使用TABLE 0x100直接坐标，旧补偿启用参数已停用')
    if args.point20 is None:
        try: args.point20 = list(map(float, input('输入点20的 x y yaw（米、弧度）：').split()))
        except ValueError: p.error('点20须输入三个数值')
    if len(args.point20) != 3 or not all(map(math.isfinite, args.point20)):
        p.error('点20须输入三个有限数值')
    from .FirstAutoTestV8.second_box_test import prepare_external, require_external_stopped, write_speed_limits
    from .FirstAutoTestV8.second_box_session import SessionStore
    from .FirstAutoTestV8.table_api import read_car_pose_from_ws
    from .FirstAutoTestV8.dynamic_roi_telemetry import read_map_identity
    import websocket
    store = SessionStore()
    store.acquire()
    session = None
    commands, stopping = queue.Queue(maxsize=8), threading.Event()
    handlers = {}
    def interrupted(signum, frame): raise KeyboardInterrupt('测试退出')
    try:
        if store.read(): raise RuntimeError('存在旧测试恢复记录；先执行 --cleanup')
        for sig in (signal.SIGTERM, signal.SIGHUP):
            handlers[sig] = signal.signal(sig, interrupted)
        with closing(websocket.create_connection(args.controller_url, timeout=2)) as ws:
            result, task, _ = prepare_external(ws, args.controller_url, None, args.map_id, args.point18, args.point20)
            session = ObstacleClient(args.control_url, mode='second_box_external').open(channels=['cargo'], monitor=True)
            session.bind_task(2, task.point_18, task.point_20, result['map_id'])
            require_external_stopped(ws)
            write_speed_limits(ws)
            logdir = Path.home()/'.local/state/second_box_dynamic/facade_logs'
            logdir.mkdir(parents=True, exist_ok=True)
            logpath = logdir/(time.strftime('%Y%m%d_%H%M%S')+'.jsonl')
            print('统一接口及直接坐标缩框已就绪；低速0.10m/s参数已回读。现在由你另外发送路线。', flush=True)
            print('停稳结束后输入 finish；网页关闭后输入 resume 显式恢复货箱通道。', flush=True)
            print('日志：'+str(logpath), flush=True)
            def read_commands():
                while not stopping.is_set():
                    try: value = input().strip()
                    except (EOFError,OSError): value = '__closed__'
                    try: commands.put(value, timeout=.2)
                    except queue.Full: continue
                    if value == '__closed__': return
            threading.Thread(target=read_commands, name='second-box-console', daemon=True).start()
            with logpath.open('a') as log:
                last_display, last_log = 0., 0.
                while True:
                    state = session.status()
                    if not state['connected'] or state.get('age_s') is None or state['age_s'] > 3:
                        raise RuntimeError('统一接口状态不可用')
                    if state.get('aborted'): raise RuntimeError(state.get('pause_reason','任务已异常停止'))
                    now = time.monotonic()
                    if now-last_log >= .2:
                        log.write(json.dumps(dict(time=time.time(), state=state), ensure_ascii=False)+'\n')
                        last_log = now
                    if now-last_display >= 2:
                        d = state.get('dynamic') or {}
                        print('框={}m 剩余={}m 点云实用框={}m 监控={} {}'.format(
                            d.get('effective_max_x'), d.get('remaining_distance'),
                            (d.get('detection') or {}).get('max_x'), state.get('guard_state'),
                            state.get('pause_reason') or ('保持上次框，等待坐标' if d.get('holding_pose') else '')), flush=True)
                        last_display = now
                    try: command = commands.get(timeout=.1)
                    except queue.Empty: continue
                    if command == '__closed__': raise RuntimeError('操作终端已关闭')
                    if command == 'resume':
                        session.resume(channels=['cargo'])
                    elif command == 'finish':
                        try:
                            require_external_stopped(ws)
                            if read_map_identity(args.controller_url) != result['map_id']: raise RuntimeError('地图已改变')
                            pose = read_car_pose_from_ws(ws, context='统一接口第二箱终点')
                            if math.hypot(pose['x']-task.point_20[0], pose['y']-task.point_20[1]) > .05:
                                raise RuntimeError('距离目标仍超过0.05米')
                            session.finish()
                        except Exception as exc:
                            print('尚不能结束：'+str(exc), flush=True)
                            continue
                        session = None
                        print('测试结束：动态框关闭，仍由程序持有的通道恢复测试前状态，网页修改保留。', flush=True)
                        return
    except BaseException as exc:
        if session:
            try: session.abort('第二箱测试退出：'+str(exc)[:400])
            except Exception as stop_exc: print('异常停车未确认：'+str(stop_exc), flush=True)
        raise
    finally:
        stopping.set()
        if session: session.close()
        store.close()
        for sig, handler in handlers.items(): signal.signal(sig, handler)


if __name__ == '__main__':
    try: main()
    except KeyboardInterrupt: raise SystemExit(130)
    except Exception as exc:
        print('第二箱测试未完成：'+str(exc), flush=True)
        raise SystemExit(1)
