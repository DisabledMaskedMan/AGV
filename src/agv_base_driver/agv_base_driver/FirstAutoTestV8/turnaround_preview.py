#!/usr/bin/env python3
"""全局地图六箱调头路线离线预览。

只计算并打印点位，不连接 TABLE/1202，也不会向 AGV 写入任何寄存器。
默认示例使用最近一次有完整路线记录的原始角点、扫描 yaw 和首箱路线起点。
输出位姿统一为 ``(x, y, yaw)``，其中 yaw 使用 rad。
"""

import argparse
import math
import sys
from pathlib import Path

# 允许从 FirstAutoTestV8 目录直接执行。
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from agv_base_driver.FirstAutoTestV8.workflows.turnaround import (
    print_turnaround_simulation,
)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="全局地图六箱调头16/17/18/20路线离线预览（不会控制车辆）"
    )
    parser.add_argument("--point20-x", type=float, default=None,
                        help="直接输入 POINT_20 x；不传则从原始角点计算")
    parser.add_argument("--point20-y", type=float, default=None,
                        help="直接输入 POINT_20 y；不传则从原始角点计算")
    parser.add_argument("--point20-yaw", type=float, default=None,
                        help="POINT_20航向，输入单位度；输出位姿中的yaw为rad")
    parser.add_argument("--front-left-x", type=float, default=None,
                        help="原始车厢前左角x；不传则使用最近扫描日志样例")
    parser.add_argument("--front-left-y", type=float, default=None,
                        help="原始车厢前左角y；不传则使用最近扫描日志样例")
    parser.add_argument("--carriage-length", type=float, default=None,
                        help="车厢长度，单位m；不传则使用最近一次雷达扫描结果")
    parser.add_argument("--carriage-yaw", type=float, default=None,
                        help="车厢长轴角度，输入单位度；默认使用日志样例 yaw")
    parser.add_argument("--start-x", type=float, default=None,
                        help="路线起点2的x；不传则使用首箱日志样例")
    parser.add_argument("--start-y", type=float, default=None,
                        help="路线起点2的y；不传则使用首箱日志样例")
    parser.add_argument("--start-yaw", type=float, default=None,
                        help="掉头后动态起点航向，输入单位度；输出位姿中的yaw为rad")
    parser.add_argument("--box-index", type=int, default=None,
                        help="只模拟指定箱号1~6；不传则打印全部六箱")
    args = parser.parse_args(argv)

    point20 = None
    if any(value is not None for value in
           (args.point20_x, args.point20_y, args.point20_yaw)):
        if any(value is None for value in
               (args.point20_x, args.point20_y, args.point20_yaw)):
            parser.error("--point20-x/--point20-y/--point20-yaw 必须同时传入")
        point20 = (
            args.point20_x, args.point20_y, math.radians(args.point20_yaw)
        )
    front_left = None
    if any(value is not None for value in
           (args.front_left_x, args.front_left_y)):
        if any(value is None for value in
               (args.front_left_x, args.front_left_y)):
            parser.error("--front-left-x/--front-left-y 必须同时传入")
        if point20 is not None:
            parser.error("不能同时传入 POINT_20 和原始前左角")
        front_left = (args.front_left_x, args.front_left_y)
    start_pose = None
    if any(value is not None for value in
           (args.start_x, args.start_y, args.start_yaw)):
        if any(value is None for value in
               (args.start_x, args.start_y, args.start_yaw)):
            parser.error("--start-x/--start-y/--start-yaw 必须同时传入")
        start_pose = (
            args.start_x, args.start_y, math.radians(args.start_yaw)
        )
    carriage_yaw = (
        None if args.carriage_yaw is None else math.radians(args.carriage_yaw)
    )
    print_turnaround_simulation(
        point20,
        front_left=front_left,
        carriage_length=args.carriage_length,
        carriage_yaw=carriage_yaw,
        start_pose=start_pose,
        box_index=args.box_index,
    )


if __name__ == "__main__":
    main()
