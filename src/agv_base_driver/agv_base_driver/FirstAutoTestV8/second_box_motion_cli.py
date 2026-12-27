"""Collect/replay independent second-box evidence, without vehicle writes."""
import argparse
import json
from pathlib import Path
import time
import urllib.request

from .second_box_motion import MotionMonitor, analyze, sample_controller


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--controller-url', default='ws://192.168.31.7:6060')
    p.add_argument('--guard-url', default='http://127.0.0.1:8777')
    p.add_argument('--point20', nargs=3, type=float)
    p.add_argument('--duration', type=float, default=60.)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--analyze', type=Path, help='离线分析已有motion.jsonl，不连接控制器')
    p.add_argument('--timing-report', action='store_true', help='配合--analyze只输出时序诊断，不生成启用资格')
    p.add_argument('--measured-travel', type=float, help='旧版终点位移，仅作记录，不能提供新版启用资格')
    p.add_argument('--verified-source-latency', type=float, help='旧版共用延迟；新版须分别验证地图和轮式时序')
    p.add_argument('--verified-clock-error', type=float, help='已验证的雷达/主机时钟误差上界，秒')
    p.add_argument('--measurement-error', type=float, default=.01)
    p.add_argument('--source', choices=('auto', 'map', 'wheel'), default='auto')
    p.add_argument('--reference', type=Path, help='独立、带时间戳的测量轨迹JSON')
    p.add_argument('--verified-map-delay', type=float)
    p.add_argument('--verified-wheel-delay', type=float)
    p.add_argument('--verified-map-time-error', type=float)
    p.add_argument('--verified-wheel-time-error', type=float)
    p.add_argument('--timing-evidence-id', help='分别验证两路时序的记录编号')
    p.add_argument('--verified-feedback-delay', type=float)
    p.add_argument('--verified-status-delay', type=float)
    p.add_argument('--verified-feedback-time-error', type=float)
    p.add_argument('--verified-status-time-error', type=float)
    p.add_argument('--feedback-timing-evidence-id', help='分别验证TABLE20与状态反馈时序的记录编号')
    args = p.parse_args(argv)
    if args.timing_report:
        if not args.analyze:
            p.error('--timing-report需要--analyze')
        from .second_box_timing_report import timing_report
        report=timing_report(args.analyze)
        with args.output.open('x') as f:
            json.dump(report,f,ensure_ascii=False,indent=2,allow_nan=False)
        t=report['motion_read_interval_s']
        print(f'时序诊断：{report["samples"]}样本；采样间隔中位数{t["median"]:.3f}秒，最大{t["maximum"]:.3f}秒')
        print('报告：'+str(args.output)+'；本报告不提供实车on资格')
        return
    if args.analyze:
        report = analyze(args.analyze, measured_travel=args.measured_travel,
                         source_latency=args.verified_source_latency,
                         clock_error=args.verified_clock_error,
                         measurement_error=args.measurement_error, source=args.source,
                         reference=args.reference, map_delay=args.verified_map_delay,
                         wheel_delay=args.verified_wheel_delay,
                         map_time_error=args.verified_map_time_error,
                         wheel_time_error=args.verified_wheel_time_error,
                         timing_evidence_id=args.timing_evidence_id,
                         feedback_delay=args.verified_feedback_delay, status_delay=args.verified_status_delay,
                         feedback_time_error=args.verified_feedback_time_error,
                         status_time_error=args.verified_status_time_error,
                         feedback_timing_evidence_id=args.feedback_timing_evidence_id)
        with args.output.open('x') as f:
            json.dump(report, f, ensure_ascii=False, indent=2, allow_nan=False)
        print('新版校验：'+('通过' if report['eligible'] else '未通过')+'；报告：'+str(args.output))
        for reason in report['reasons']: print('  '+reason)
        return
    import websocket
    import math
    if not args.point20 or not all(map(math.isfinite,args.point20)) or not math.isfinite(args.duration) or not 1 <= args.duration <= 3600:
        p.error('采样需要有限的 --point20 X Y YAW，duration范围1至3600秒')
    if args.output.exists():
        p.error('输出文件已存在，请换一个名称')
    from .second_box_ros import TestRos
    ros, monitor = TestRos(args.point20, read_only=True), None
    cached_guard, last_guard = None, 0.
    def observe():
        nonlocal cached_guard, last_guard
        if time.monotonic()-last_guard >= .5:
            last_guard = time.monotonic()
            try:
                with urllib.request.urlopen(args.guard_url+'/state', timeout=.1) as reply:
                    cached_guard = json.load(reply)
                ros.record_guard(cached_guard)
            except Exception:
                pass
        return ros.observations()
    try:
        ws = websocket.create_connection(args.controller_url, timeout=.3)
        try:
            s = sample_controller(ws)
        finally:
            ws.close(timeout=0)
        monitor = MotionMonitor(args.controller_url, args.point20, s['map_id'],
                                output=args.output, observations=observe)
        print('只读采样已开始；不准备速度参数、不启停检测、不发路线。记录：', args.output, flush=True)
        until = time.monotonic()+args.duration
        while time.monotonic()<until:
            time.sleep(min(.5, max(0, until-time.monotonic())))
            state = monitor.snapshot()
            if state and not monitor.thread.is_alive():
                raise RuntimeError(state.get('reason'))
    except KeyboardInterrupt:
        print('结束只读采样；车辆由原有控制系统管理。')
    finally:
        try:
            if monitor: monitor.close()
        finally:
            ros.close()


if __name__ == '__main__':
    main()
