#!/usr/bin/env python3
"""单货架计时优化版：9→4取货→6放货→13返回。

完整路线：
  9 -> 4
  到4点停车，货叉升至默认0.05 m。
  4 -> 9 -> 26 -> 7 -> 22 -> 6
  到6点停车，货叉降至0.00 m。
  6 -> 22 -> 7 -> 26 -> 13

优化原则：
  1. 取货、放货、返回各自按一条完整多节点路线下发，中间点不停车。
  2. 货叉默认只抬升0.05 m，可通过命令行调整。
  3. 不再设置固定等待；轮询0x48实际高度，到位后立即继续。
     无法确认到位或超过安全超时则中止任务，绝不继续行驶。
  4. 自动记录各阶段和总任务耗时，生成JSON报告。
  5. 不写速度寄存器，不写0x162；导航速度和激光区域仍由控制器工程负责。

首次运行必须空载/低速验证22点坐标、路线方向和5 cm是否足以安全托起货架，
并确认0x48回读值会随货叉实际运动逐渐变化，而不是目标值立即回显。
由现场人员手持急停。确认无误后再带货计时。
"""

import argparse
import datetime as dt
import json
import math
import sys
import time

try:
    import websocket
except ModuleNotFoundError:
    websocket = None


# 已在六货架成功代码中使用的地图点位：(X, Y, T)
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)
POINT_6 = (10.868952751159668, -0.8241362571716309, -3.1329867839813232)
POINT_7 = (3.0267460346221924, -0.8318303823471069, -3.1329867839813232)
POINT_9 = (2.469755172729492, 2.906484842300415, -3.124000072479248)
POINT_13 = (2.4832005500793457, 1.8684908151626587, -3.1246328353881836)
POINT_22 = (5.032674789428711, -0.8145672082901001, -3.1329867839813232)
POINT_26 = (0.17326213419437408, -1.4163950681686401, -1.5674582719802856)

# 货叉高度
FORK_DOWN_HEIGHT = 0.0
DEFAULT_FORK_UP_HEIGHT = 0.05

# TABLE路线参数
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 安全与通信参数
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30
TABLE_TIMEOUT = 8.0
PICKUP_ROUTE_TIMEOUT = 180.0
LOADED_ROUTE_TIMEOUT = 360.0
RETURN_ROUTE_TIMEOUT = 360.0
DEFAULT_STATUS_INTERVAL = 0.25

# 货叉到位判断参数
DEFAULT_FORK_MAX_WAIT = 15.0
DEFAULT_FORK_TOLERANCE = 0.008
FORK_STABLE_SAMPLES = 2


def receive_table_write(ws, timeout=TABLE_TIMEOUT):
    """等待TABLE写入结果。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        print("收到:", json.dumps(reply, ensure_ascii=False))
        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
    raise TimeoutError("等待TABLE写入响应超时")


def table_set(ws, writes):
    """发送一组TABLE写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def read_fork_height(ws, timeout=60.0):
    """读取0x48回读高度值；是否为实时位置需以控制器现场行为确认。"""
    command = {
        "cmd": "table",
        "command": "get",
        "reads": [
            {
                "address": "48",
                "len": 4,
                "type": "float",
                "cmd": "read",
            }
        ],
    }
    ws.send(json.dumps(command))
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        if reply.get("cmd") != "table_reads_result":
            continue
        if reply.get("code") != 0:
            raise RuntimeError("读取0x48失败：%s" % reply)

        for item in reply.get("data", []):
            address = str(item.get("address", "")).lower()
            if address not in ("48", "0x48"):
                continue
            values = item.get("value", item.get("data"))
            if isinstance(values, list) and values:
                return float(values[0])
            if values is not None:
                return float(values)
        raise RuntimeError("0x48读取结果中没有有效高度：%s" % reply)

    raise TimeoutError("等待0x48读取结果超时")


def get_status(ws, timeout=5.0):
    """读取AGV当前状态。"""
    ws.send(json.dumps({"cmd": "getAgvStatus"}))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ws.settimeout(max(0.1, deadline - time.monotonic()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "agvStatus_result":
            return reply["data"]
    raise TimeoutError("等待agvStatus_result超时")


def current_pose(status):
    pos = status["pos"]
    return float(pos["x"]), float(pos["y"]), float(pos["theta"])


def distance_between(pose_a, pose_b):
    return math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1])


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_error(angle_a, angle_b):
    return abs(normalize_angle(angle_a - angle_b))


def status_flag(status, *names):
    for name in names:
        if name in status:
            return bool(status.get(name))
    return False


def check_hard_safety(status):
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """字段缺失时不误判为已停车。"""
    return status.get("movement") in (0, False, "0")


def validate_start(status):
    """确认车辆停在9点附近。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_9)
    heading_error = angle_error(pose[2], POINT_9[2])
    print(
        "当前位置距9点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )
    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在9点 %.2f m范围内，禁止启动。" % START_TOLERANCE
        )
    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与9点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )
    if not movement_stopped(status):
        raise RuntimeError("车辆当前没有停车，禁止启动新任务。")


def node_writes(node_id, pose, route_type, point_type, index, fork_height):
    """生成一个路线节点，节点自身不触发货叉动作。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [pose[0], pose[1], pose[2], fork_height],
        },
        {"address": "257", "len": 1, "type": "int8", "data": [ACTION_NONE]},
        {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {"address": "290", "len": 16, "type": "string", "data": [""]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def build_route(nodes, fork_height):
    """nodes元素：(节点ID, 坐标, 路线类型)。"""
    writes = []
    last_index = len(nodes) - 1
    for index, (node_id, pose, route_type) in enumerate(nodes):
        if index == 0:
            point_type = POINT_START
        elif index == last_index:
            point_type = POINT_END
        else:
            point_type = POINT_MIDDLE
        writes += node_writes(
            node_id,
            pose,
            route_type,
            point_type,
            index,
            fork_height,
        )
    return writes


def build_pickup_route():
    return build_route(
        [
            (9, POINT_9, ROUTE_STRAIGHT),
            (4, POINT_4, ROUTE_STRAIGHT),
        ],
        FORK_DOWN_HEIGHT,
    )


def build_loaded_route(fork_up_height):
    """4→9直退/直行，9→26→7转弯，7→22→6直线进入放货位。"""
    return build_route(
        [
            (4, POINT_4, ROUTE_STRAIGHT),
            (9, POINT_9, ROUTE_CURVE),
            (26, POINT_26, ROUTE_CURVE),
            (7, POINT_7, ROUTE_STRAIGHT),
            (22, POINT_22, ROUTE_STRAIGHT),
            (6, POINT_6, ROUTE_STRAIGHT),
        ],
        fork_up_height,
    )


def build_return_route():
    """6→22→7直线退出，7→26→13使用原成功代码的转弯组合。"""
    return build_route(
        [
            (6, POINT_6, ROUTE_STRAIGHT),
            (22, POINT_22, ROUTE_STRAIGHT),
            (7, POINT_7, ROUTE_CURVE),
            (26, POINT_26, ROUTE_CURVE),
            (13, POINT_13, ROUTE_STRAIGHT),
        ],
        FORK_DOWN_HEIGHT,
    )


def start_route(ws, route_writes, route_name):
    print("\n准备下发%s。" % route_name)
    table_set(ws, route_writes)
    table_set(
        ws,
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    )
    print("%s已启动。" % route_name)


def wait_until_stopped_at(ws, goal, goal_name, timeout, status_interval):
    """等待目标停车，并检测接近后又离开的异常。"""
    deadline = time.monotonic() + timeout
    closest_distance = float("inf")
    entered_goal_area = False

    while time.monotonic() < deadline:
        time.sleep(status_interval)
        status = get_status(ws)
        check_hard_safety(status)
        pose = current_pose(status)
        remain = distance_between(pose, goal)
        closest_distance = min(closest_distance, remain)
        if remain <= GOAL_TOLERANCE:
            entered_goal_area = True

        print(
            "x=%.3f, y=%.3f, t=%.3f；距%s=%.3f m；movement=%s；errorcode=%s"
            % (
                pose[0],
                pose[1],
                pose[2],
                goal_name,
                remain,
                status.get("movement"),
                status.get("errorcode"),
            )
        )
        if remain <= GOAL_TOLERANCE and movement_stopped(status):
            print("车辆已到达%s并停车。" % goal_name)
            return
        if entered_goal_area and remain > closest_distance + RETREAT_ABORT_DISTANCE:
            raise RuntimeError("车辆接近%s后又反向离开。" % goal_name)
    raise TimeoutError("%.0f秒内未在%s停车。" % (timeout, goal_name))


def execute_route(ws, route_writes, route_name, goal, goal_name, timeout, interval):
    started = time.monotonic()
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(ws, goal, goal_name, timeout, interval)
    elapsed = time.monotonic() - started
    print("%s耗时：%.2f秒。" % (route_name, elapsed))
    return elapsed


def set_fork_height(ws, target_height, action_name):
    print("\n发送%s命令：0x48=%.3f m。" % (action_name, target_height))
    table_set(
        ws,
        [
            {
                "address": "48",
                "len": 4,
                "type": "float",
                "cmd": "write",
                "data": [target_height],
            }
        ],
    )


def wait_for_fork_target(
    ws,
    target_height,
    action_name,
    max_wait,
    tolerance,
    status_interval,
):
    """连续两次实际高度到位后立即继续；不能确认到位时中止任务。"""
    started = time.monotonic()
    stable_count = 0
    read_failures = 0
    last_height = None

    while True:
        elapsed = time.monotonic() - started
        if elapsed >= max_wait:
            raise TimeoutError(
                "%s在%.1f秒内无法确认到达%.3f m；最后回读=%s。"
                "为防止货叉未到位时行驶，任务已中止。"
                % (action_name, max_wait, target_height, last_height)
            )

        status = get_status(ws)
        check_hard_safety(status)

        try:
            last_height = read_fork_height(ws)
            read_failures = 0
            error = abs(last_height - target_height)
            print(
                "%s的0x48回读：%.4f m；目标：%.4f m；误差：%.1f mm。"
                % (action_name, last_height, target_height, error * 1000.0)
            )
            if error <= tolerance:
                stable_count += 1
            else:
                stable_count = 0
            if stable_count >= FORK_STABLE_SAMPLES:
                elapsed = time.monotonic() - started
                print("%s确认到位，耗时%.2f秒。" % (action_name, elapsed))
                return elapsed, last_height, "two_stable_height_samples"
        except (RuntimeError, TimeoutError, KeyError, ValueError) as error:
            read_failures += 1
            print("%s高度读取失败(%d/2)：%s" % (action_name, read_failures, error))
            if read_failures >= 2:
                raise RuntimeError(
                    "%s连续两次无法读取0x48，无法确认货叉是否到位；"
                    "为防止未到位时行驶，任务已中止。" % action_name
                ) from error

        remaining = max_wait - (time.monotonic() - started)
        if remaining > 0:
            time.sleep(min(status_interval, remaining))


def clear_task(ws):
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def save_timing_report(
    path,
    started_at,
    fork_up_height,
    phases,
    completed,
    task_total_seconds,
):
    phase_total = sum(item["seconds"] for item in phases)
    report = {
        "completed": completed,
        "started_at": started_at,
        "route": "9->4->9->26->7->22->6->22->7->26->13",
        "point_22": {"x": POINT_22[0], "y": POINT_22[1], "theta": POINT_22[2]},
        "fork_up_height_m": fork_up_height,
        "phases": phases,
        "task_total_seconds": task_total_seconds,
        "recorded_phase_total_seconds": phase_total,
    }
    with open(path, "w", encoding="utf-8") as file:
        json.dump(report, file, ensure_ascii=False, indent=2)
    print("计时报告已保存：%s" % path)


def parse_args():
    parser = argparse.ArgumentParser(
        description="单货架快速计时：9取4放6，最后经22、7、26返回13。"
    )
    parser.add_argument("--url", required=True, help="例如 ws://192.168.31.7:6060")
    parser.add_argument(
        "--fork-up-height",
        type=float,
        default=DEFAULT_FORK_UP_HEIGHT,
        help="取货抬升高度，默认0.05 m",
    )
    parser.add_argument(
        "--fork-max-wait",
        type=float,
        default=DEFAULT_FORK_MAX_WAIT,
        help="货叉到位安全超时，默认15秒；超时中止而不是继续",
    )
    parser.add_argument(
        "--fork-tolerance",
        type=float,
        default=DEFAULT_FORK_TOLERANCE,
        help="货叉到位容差，默认0.008 m",
    )
    parser.add_argument(
        "--status-interval",
        type=float,
        default=DEFAULT_STATUS_INTERVAL,
        help="状态轮询间隔，默认0.25秒",
    )
    parser.add_argument(
        "--timing-report",
        default="agv_one_shelf_timing.json",
        help="计时报告路径",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先执行：pip install websocket-client")
    if not (0.01 <= args.fork_up_height <= 0.10):
        raise ValueError("--fork-up-height必须在0.01～0.10 m内。")
    if args.fork_max_wait < 2.0:
        raise ValueError("--fork-max-wait不得小于2.0秒。")
    if not (0.001 <= args.fork_tolerance <= 0.02):
        raise ValueError("--fork-tolerance必须在0.001～0.02 m内。")
    if not (0.10 <= args.status_interval <= 1.0):
        raise ValueError("--status-interval必须在0.10～1.0秒内。")

    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    route_started = False
    completed = False
    phases = []
    started_at = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    task_started = None
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print("当前坐标：x=%.3f, y=%.3f, t=%.3f" % pose)
        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")
        check_hard_safety(status)
        validate_start(status)

        print("\n任务路线：9→4→9→26→7→22→6→22→7→26→13")
        print("22点：X=%.6f, Y=%.6f, T=%.6f" % POINT_22)
        print("货叉抬升高度：%.3f m" % args.fork_up_height)
        print("代码不修改控制器导航速度，也不写激光屏蔽寄存器0x162。")
        print(
            "重要：只有确认0x48是实际高度反馈时，才能用它判断货叉到位；"
            "若写入后立即跳到目标值，则必须停止使用本自动流程并向厂家确认实际高度接口。"
        )
        input(
            "\n确认路线无人无障碍、22点坐标正确、5 cm足以托起货架，"
            "并已验证0x48会随货叉实际运动逐渐变化，"
            "现场人员手持急停后按回车开始计时；Ctrl+C取消：\n"
        )

        route_started = True
        task_started = time.monotonic()

        seconds = execute_route(
            ws,
            build_pickup_route(),
            "第1/3段：9→4取货",
            POINT_4,
            "取货点4",
            PICKUP_ROUTE_TIMEOUT,
            args.status_interval,
        )
        phases.append({"name": "9_to_4_pickup_navigation", "seconds": seconds})

        fork_started = time.monotonic()
        set_fork_height(ws, args.fork_up_height, "升叉")
        _, feedback, mode = wait_for_fork_target(
            ws,
            args.fork_up_height,
            "升叉",
            args.fork_max_wait,
            args.fork_tolerance,
            args.status_interval,
        )
        phases.append(
            {
                "name": "fork_lift",
                "seconds": time.monotonic() - fork_started,
                "wait_mode": mode,
                "last_feedback_m": feedback,
            }
        )

        seconds = execute_route(
            ws,
            build_loaded_route(args.fork_up_height),
            "第2/3段：4→9→26→7→22→6带货放货",
            POINT_6,
            "放货点6",
            LOADED_ROUTE_TIMEOUT,
            args.status_interval,
        )
        phases.append({"name": "4_to_6_loaded_navigation", "seconds": seconds})

        fork_started = time.monotonic()
        set_fork_height(ws, FORK_DOWN_HEIGHT, "降叉")
        _, feedback, mode = wait_for_fork_target(
            ws,
            FORK_DOWN_HEIGHT,
            "降叉",
            args.fork_max_wait,
            args.fork_tolerance,
            args.status_interval,
        )
        phases.append(
            {
                "name": "fork_lower",
                "seconds": time.monotonic() - fork_started,
                "wait_mode": mode,
                "last_feedback_m": feedback,
            }
        )

        seconds = execute_route(
            ws,
            build_return_route(),
            "第3/3段：6→22→7→26→13返回",
            POINT_13,
            "最终点13",
            RETURN_ROUTE_TIMEOUT,
            args.status_interval,
        )
        phases.append({"name": "6_to_13_return_navigation", "seconds": seconds})

        total_seconds = time.monotonic() - task_started
        completed = True
        print("\n单货架搬运任务完成，AGV已到达13点。")
        print("自动任务总耗时：%.2f秒（%.2f分钟）。" % (total_seconds, total_seconds / 60.0))
        print("\n阶段耗时：")
        for item in phases:
            print("  %-30s %.2f秒" % (item["name"], item["seconds"]))

    except KeyboardInterrupt:
        print("\n用户取消任务。")
        exit_code = 130
    except Exception as error:
        print("任务中止：%s" % error)
        exit_code = 1
    finally:
        try:
            save_timing_report(
                args.timing_report,
                started_at,
                args.fork_up_height,
                phases,
                completed,
                None if task_started is None else time.monotonic() - task_started,
            )
        except Exception as error:
            print("保存计时报告失败：%s" % error)
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as error:
                print("发送clearTask失败：%s" % error)
        ws.close()

    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
