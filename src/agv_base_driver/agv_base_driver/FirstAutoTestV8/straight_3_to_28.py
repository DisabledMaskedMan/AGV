"""独立执行 ID3 -> ID28 直线路线，按 0830/v14 的顺序逐项写入参数。

运行：python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 [ws_url]
预览：在运行命令后加 --dry-run，不连接控制器。
坐标属于控制器当前地图；实车运行前应在 ID3 附近且已正确定位。
"""

import argparse
import json
import math
from pathlib import Path
import sys
import time

# 同时支持 python3 /path/to/straight_3_to_28.py。
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "agv_base_driver.FirstAutoTestV8"

import websocket

from .control.route_builder import build_route
from .diagnostics.speed_trace import SpeedTrace, default_log_path
from .route_control import start_route, wait_until_route_idle, wait_until_stopped2
from .table_api import (
    read_car_pose_from_ws, read_float_from_table, read_fork_height, send_emergency_stop,
    table_set, write_table_float,
)


DEFAULT_URL = "ws://192.168.31.7:6060"
POINT_3 = (-7.26176, -0.466243, -0.0160024)
POINT_28 = (1.43408, -0.461246, -0.030706)
ROUTE_NODES = ((3, POINT_3, 0), (28, POINT_28, 0))

# 本脚本专用参数；修改这里即可，不读取 fixed_main/config 的运动参数。
CONFIG = {
    "return": {
        "最大速度": 0.8,
        "最大转向角时线速度": 0.65,
        "基本加速度": 2.0,
        "基本减速度": 2.0,
        "舵轮加速度": 1.0,
        "最大减速距离": 1.2,
        "一级减速距离": 1.2,
        "一级减速速度": 0.5,
        "二级减速距离": 0.3,
        "二级减速速度": 0.0,
    },
}

# 顺序与 FirstAutoTest0830.set_AGV_vel / v14 一致，全部写入、逐项等待响应。
PARAMETER_ADDRESSES = (
    ("220", "最大速度"),
    ("224", "最大转向角时线速度"),
    ("600", "基本加速度"),
    ("604", "基本减速度"),
    ("608", "舵轮加速度"),
    ("60C", "最大减速距离"),
    ("610", "一级减速距离"),
    ("614", "一级减速速度"),
    ("618", "二级减速距离"),
    ("61C", "二级减速速度"),
)
PROBE_ADDRESSES = tuple(address for address, _ in PARAMETER_ADDRESSES if address != "220")


def parameter_values(max_speed=None):
    values = [(address, name, float(CONFIG["return"][name]))
              for address, name in PARAMETER_ADDRESSES]
    if max_speed is not None:
        values[0] = ("220", "最大速度", float(max_speed))
    for address, name, value in values:
        if not math.isfinite(value) or value < 0:
            raise ValueError(f"0x{address} {name} 必须是有限非负数")
    return values


def parameter_writes(max_speed=None, *, order="speed-first", layout="scalar", speed_only=False):
    """仅生成写入计划；paired按现场定义成对写终点减速距离/速度。"""
    if order not in ("speed-first", "speed-last"):
        raise ValueError(f"不支持的参数顺序：{order}")
    if layout not in ("scalar", "paired"):
        raise ValueError(f"不支持的参数格式：{layout}")
    values = parameter_values(max_speed)
    if speed_only:
        values = values[:1]
    by_address = {address: value for address, _, value in values}
    writes = []
    for address, _, value in values:
        if layout == "paired" and address in ("614", "61C"):
            continue
        data = [value]
        if layout == "paired" and address in ("610", "618"):
            data.append(by_address["614" if address == "610" else "61C"])
        writes.append({"address": address, "len": 4 * len(data), "type": "float",
                       "cmd": "write", "data": data})
    if order == "speed-last":
        writes = writes[1:] + writes[:1]
    return writes


def apply_parameters(ws, *, max_speed=None, trace=None,
                     parameter_order="speed-first", parameter_layout="scalar", speed_only=False):
    values = parameter_values(max_speed)
    if speed_only:
        values = values[:1]
    writes = parameter_writes(max_speed, order=parameter_order, layout=parameter_layout,
                              speed_only=speed_only)
    print(f"[参数下发] order={parameter_order}，layout={parameter_layout}，"
          f"speed_only={speed_only}", flush=True)
    for row in writes:
        address = row["address"]
        if trace is not None:
            trace.mark(f"write_0x{address}")
        if len(row["data"]) == 1:
            write_table_float(ws, address, row["data"][0])
        else:
            table_set(ws, [row])
        print(f"[参数已写入] 0x{address} len={row['len']} data={row['data']}", flush=True)
    # 成功回执不等于回读一致；全部核对后才允许启动路线。
    for address, name, expected in values:
        actual = read_float_from_table(ws, address)
        print(f"[参数回读] 0x{address} {name}={actual}，预期={expected}", flush=True)
        if not math.isfinite(actual) or not math.isclose(actual, expected, rel_tol=0, abs_tol=1e-5):
            raise RuntimeError(f"0x{address} 参数回读不一致：预期={expected}，实际={actual}")


def run_route(ws, timeout=120.0, *, max_speed=None, keep_controller_parameters=False, trace=None,
              parameter_order="speed-first", parameter_layout="scalar", speed_only=False,
              nodes=None):
    """只执行一条路线，无分段调速、参数重写或自动重发。"""
    if keep_controller_parameters and speed_only:
        raise ValueError("保留参数与只写速度两种模式不能同时使用")
    nodes = ROUTE_NODES if nodes is None else nodes
    label = f"{nodes[0][0]}->{nodes[-1][0]}"
    print(f"[{label}] 等待路线控制器空闲", flush=True)
    wait_until_route_idle(ws)
    height = float(read_fork_height(ws))
    if not math.isfinite(height) or height < 0:
        raise ValueError(f"读取的货叉高度无效：{height}")
    route = build_route(nodes, fork_height=height, verbose=True)
    if trace is not None:
        trace.mark("before_parameters")
        trace.poll(force=True)
    if keep_controller_parameters:
        print(f"[{label}] 保留控制器当前运动参数，本次不写速度参数", flush=True)
    else:
        apply_parameters(ws, max_speed=max_speed, trace=trace,
                         parameter_order=parameter_order, parameter_layout=parameter_layout,
                         speed_only=speed_only)
    if trace is not None:
        trace.mark("before_route")
        trace.poll(force=True)
    print(f"[{label}] 当前货叉高度={height:.3f} m，准备启动直线路线", flush=True)
    # 从此刻起，启动异常也可能发生在控制器已收到启动位之后。
    try:
        if trace is not None:
            trace.mark("route_start")
        start_route(ws, route)
        if trace is None:
            wait_until_stopped2(ws, timeout=timeout, route_started=True)
        else:
            trace.mark("route_running")
            trace.poll(force=True)
            wait_until_stopped2(ws, timeout=timeout, route_started=True, on_poll=trace.poll)
            trace.mark("route_completed")
            trace.poll(force=True)
    except (Exception, KeyboardInterrupt):
        print(f"[{label}] 路线异常或中断，发送软急停", flush=True)
        try:
            result = send_emergency_stop(ws)
            print(f"[{label}] 软急停结果：{result}", flush=True)
        except Exception as stop_error:
            print(f"[{label}] 软急停发送失败：{stop_error}", flush=True)
        raise
    print(f"[{label}] 路线完成", flush=True)


def current_pose(ws):
    pose = read_car_pose_from_ws(ws, context="3↔28往返测试")
    result = tuple(float(pose[key]) for key in ("x", "y", "yaw"))
    if not all(math.isfinite(value) for value in result):
        raise ValueError(f"往返测试位姿无效：{result}")
    return result


def wait_feedback_still(ws, timeout=5.0):
    """反向前确认实际反馈线速度连续两次接近零，不写控制命令。"""
    deadline = time.monotonic() + timeout
    stable = 0
    while time.monotonic() < deadline:
        speed = read_float_from_table(ws, "20")
        stable = stable + 1 if math.isfinite(speed) and abs(speed) <= 0.05 else 0
        if stable >= 2:
            return
        time.sleep(0.1)
    raise TimeoutError("反向前未确认反馈速度接近零，已取消后续往返")


def rewrite_probe_parameter(ws, address, *, trace):
    """保持参数值不变，只测试一次单项写入；不写控制速度40。"""
    if address not in PROBE_ADDRESSES:
        raise ValueError(f"不支持排查寄存器：{address}")
    trace.mark(f"probe_before_0x{address}")
    trace.poll(force=True)
    value = read_float_from_table(ws, address)
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"0x{address} 当前值无效：{value}，未执行单项重写")
    trace.record("parameter_probe", address=address, value=value)
    print(f"[单项排查] 第2程前只重写0x{address}当前值={value}，不再写220", flush=True)
    write_table_float(ws, address, value)
    actual = read_float_from_table(ws, address)
    if not math.isfinite(actual) or not math.isclose(actual, value, rel_tol=0, abs_tol=1e-5):
        raise RuntimeError(f"0x{address} 单项排查回读不一致：预期={value}，实际={actual}")
    trace.mark(f"probe_after_0x{address}")
    trace.poll(force=True)


def run_round_trips(ws, count, *, trace, timeout=120.0, max_speed=None,
                    keep_controller_parameters=False, speed_only=False,
                    parameter_order="speed-first", parameter_layout="scalar", probe_register=None):
    """同一连接执行2*count程，参数仅在第一程前写入。"""
    if not 1 <= count <= 5:
        raise ValueError("往返次数必须在1到5之间")
    if probe_register is not None and (
        probe_register not in PROBE_ADDRESSES or count < 2 or not speed_only
        or keep_controller_parameters or max_speed is None
        or not math.isfinite(max_speed) or max_speed <= 0
    ):
        raise ValueError("单项排查需要有效寄存器、至少2个往返、只写速度及显式最大速度")
    endpoints = {3: POINT_3, 28: POINT_28}
    pose = current_pose(ws)
    distance = lambda point: math.hypot(pose[0] - point[0], pose[1] - point[1])
    start = min(endpoints, key=lambda node: distance(endpoints[node]))
    if distance(endpoints[start]) > 0.5:
        raise RuntimeError(f"车辆不在3或28点的0.5m范围内，未发送往返路线：{pose}")
    origin = start
    results = []
    for index in range(1, 2 * count + 1):
        wait_feedback_still(ws)
        pose = current_pose(ws)
        if distance(endpoints[start]) > 0.5:
            raise RuntimeError(f"车辆未回到预期节点{start}附近，取消后续路线：{pose}")
        target = 28 if start == 3 else 3
        print(f"[往返测试] 第{index}/{2 * count}程：{start}->{target}，"
              f"{'正向' if start == 3 else '倒车'}，起点实际位姿={pose}", flush=True)
        trace.begin_leg(index, start, target)
        if probe_register is not None and index == 2:
            baseline_peak = results[0]["peaks"].get("40")
            if baseline_peak is None or baseline_peak < 0.95 * max_speed:
                raise RuntimeError("第1程未采样到接近设置值的控制速度，取消单项排查和后续路线")
            rewrite_probe_parameter(ws, probe_register, trace=trace)
        run_route(ws, timeout=timeout, max_speed=max_speed, trace=trace,
                  keep_controller_parameters=keep_controller_parameters or index > 1,
                  speed_only=speed_only and index == 1,
                  parameter_order=parameter_order, parameter_layout=parameter_layout,
                  nodes=((start, pose, 0), (target, endpoints[target], 0)))
        wait_feedback_still(ws)
        actual = current_pose(ws)
        error = math.hypot(actual[0] - endpoints[target][0], actual[1] - endpoints[target][1])
        if error > 0.5:
            raise RuntimeError(f"第{index}程结束位置距节点{target}为{error:.3f}m，取消后续路线")
        result = trace.end_leg()
        results.append(result)
        print(f"[往返结果] 第{index}程{start}->{target}："
              f"反馈20峰值={result['peaks'].get('20', '无有效采样')}，"
              f"控制40峰值={result['peaks'].get('40', '无有效采样')}", flush=True)
        start = target
    trace.record("round_trip_summary", results=results, origin_node=origin,
                 probe_register=probe_register)
    print(f"[往返测试] {count}个往返全部完成，返回节点{origin}", flush=True)
    for result in results:
        leg = result["leg"]
        print(f"  第{leg['index']}程 {leg['start_node']}->{leg['end_node']}："
              f"反馈20={result['peaks'].get('20', '无有效采样')}，"
              f"控制40={result['peaks'].get('40', '无有效采样')}", flush=True)
    return results


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("超时必须为有限正数")
    return seconds


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("websocket_url", nargs="?", default=DEFAULT_URL)
    parser.add_argument("--timeout", type=positive_seconds, default=120.0,
                        help="路线完成等待超时，单位秒（默认120）")
    parser.add_argument("--dry-run", action="store_true",
                        help="只预览路线和参数，不连接、不运动")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--max-speed", type=positive_seconds,
                       help="本次临时覆盖最大速度(m/s)，不改文件中的CONFIG")
    modes.add_argument("--keep-controller-parameters", action="store_true",
                       help="执行同一条3->28路线，但保留控制器参数，用于调度软件对照")
    parser.add_argument("--diagnose-speed", action="store_true",
                        help="记录0x20/40速度、参数回读和原始通信到JSONL")
    parser.add_argument("--speed-log", type=Path,
                        help="诊断JSONL路径（默认logs/speed_straight_*.jsonl）")
    parser.add_argument("--parameter-order", choices=("speed-first", "speed-last"),
                        default="speed-first", help="0x220最先或最后写入，默认沿用旧顺序")
    parser.add_argument("--parameter-layout", choices=("scalar", "paired"), default="scalar",
                        help="scalar逐个float写；paired把610/614、618/61C各合为一个8字节写入")
    parser.add_argument("--write-speed-only", action="store_true",
                        help="只写0x220并回读，其余九项保留控制器值；仍执行3->28路线")
    parser.add_argument("--round-trips", type=int, choices=range(1, 6),
                        help="自动从3或28附近开始往返1至5次；开始写一次参数，每程记录速度")
    parser.add_argument("--probe-register", type=lambda value: value.removeprefix("0x").upper(),
                        choices=PROBE_ADDRESSES,
                        help="第1程基准后、第2程前重写指定寄存器当前值一次；需只写速度、显式最大速度和至少2个往返")
    args = parser.parse_args(argv)
    if args.speed_log is not None and not (args.diagnose_speed or args.round_trips):
        parser.error("--speed-log 需要同时传 --diagnose-speed 或 --round-trips")
    if args.keep_controller_parameters and args.write_speed_only:
        parser.error("--keep-controller-parameters 与 --write-speed-only 不能同时使用")
    if args.probe_register is not None and (
        not args.write_speed_only or args.max_speed is None
        or args.round_trips is None or args.round_trips < 2
    ):
        parser.error("--probe-register 需要 --write-speed-only、--max-speed 和 --round-trips 至少2")
    print(f"[3->28] ID3={POINT_3} -> ID28={POINT_28}，yaw单位=rad", flush=True)
    values = parameter_values(args.max_speed)
    if args.dry_run:
        print(json.dumps({
            "parameters": [{"address": address, "name": name, "value": value}
                           for address, name, value in values],
            "route_writes": build_route(ROUTE_NODES, fork_height=0.0),
            "fork_height_note": "预览高度0仅为占位；运行时读取TABLE 0x28实际高度",
            "write_parameters": not args.keep_controller_parameters,
            "diagnose_speed": args.diagnose_speed,
            "round_trips": args.round_trips,
            "probe_register": args.probe_register,
            "probe_note": "启用单项排查时，第1程为基准，第2程前只重写指定寄存器当前值；后续不写参数",
            "round_trip_note": "往返模式运行时从3或28附近自动选出发端，每程读取实际起点；2N程结束回出发端",
            "parameter_writes": [] if args.keep_controller_parameters else parameter_writes(
                args.max_speed, order=args.parameter_order, layout=args.parameter_layout,
                speed_only=args.write_speed_only),
        }, ensure_ascii=False, indent=2))
        return 0

    ws = None
    trace = None
    try:
        ws = websocket.create_connection(args.websocket_url, timeout=5.0)
        if args.diagnose_speed or args.round_trips:
            trace = SpeedTrace(ws, args.speed_log or default_log_path("straight"))
        runner = run_route if args.round_trips is None else run_round_trips
        extra = {} if args.round_trips is None else {
            "count": args.round_trips, "probe_register": args.probe_register}
        runner(trace or ws, timeout=args.timeout, max_speed=args.max_speed,
               keep_controller_parameters=args.keep_controller_parameters, trace=trace,
               parameter_order=args.parameter_order, parameter_layout=args.parameter_layout,
               speed_only=args.write_speed_only, **extra)
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f"[3->28] 失败：{error}", file=sys.stderr, flush=True)
        return 1
    finally:
        if trace is not None:
            trace.finish()
        if ws is not None:
            ws.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
