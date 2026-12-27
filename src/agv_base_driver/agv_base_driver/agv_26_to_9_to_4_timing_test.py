#!/usr/bin/env python3
"""AGV空载路线计时：26 -> 9 -> 4。

路线属性：
  - 26是起点，0x253=2，控制26->9使用直线圆弧混合。
  - 9是途中点，0x253=0，控制9->4使用直线。
  - 4是终点，车辆到4点停车后任务结束。

本脚本只下发一条连续路线，只触发一次0x250=1。9点不人为停车，
这样可避免额外TABLE下发和停顿，更适合与ScheduleEdit调度软件的同一路线比较。

全程要求：
  - 空载运行，不取货、不放货。
  - 0x257始终为6（无动作）。
  - 不写0x48，不发送任何升叉/降叉命令。
  - 不读写0x162，激光策略保持调度工程/控制器现有配置。

计时口径：
  1. command_to_stop_seconds：开始写路线到车辆在4点停车，包含TABLE下发时间。
  2. trigger_to_stop_seconds：0x250启动确认后到4点停车。
  3. motion_to_stop_seconds：首次检测到movement=1后到4点停车。
  4. motion_to_node9_seconds：首次运动到首次进入9点0.30 m范围，属于近似分段时间。
  5. node9_to_stop_seconds：经过9点后到4点停车，属于近似分段时间。

运行：
  python3 agv_26_to_9_to_4_timing_test.py \
      --url ws://192.168.31.7:6060

首次执行前应清空路线，由现场人员手持急停。为了公平比较，调度软件测试应使用
同一点位、同一路线属性、相同起始姿态，并采用相同的计时起止口径。
"""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

try:
    import websocket
except ModuleNotFoundError:
    websocket = None


# 地图点位：(X, Y, T)，与已成功运行的六货架脚本保持一致。
POINT_26 = (0.17326213419437408, -1.4163950681686401, -1.5674582719802856)
POINT_9 = (2.469755172729492, 2.906484842300415, -3.124000072479248)
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)

# 本任务不操作货叉。0x260仍需要填写高度参数，但0x257=6，不执行升降动作。
ROUTE_FORK_HEIGHT = 0.0
ACTION_NONE = 6

# 0x253路线类型。
ROUTE_STRAIGHT = 0
ROUTE_CURVE_MIXED = 2

# 0x256点属性。
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 判断与超时参数。
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
NODE_9_PASS_TOLERANCE = 0.30
RETREAT_ABORT_DISTANCE = 0.30
TABLE_TIMEOUT = 8
ROUTE_TIMEOUT = 240
STATUS_INTERVAL = 0.5


def receive_table_write(ws, timeout=TABLE_TIMEOUT):
    if __package__:
        from .FirstAutoTestV8.transport.table_client import wait_table_write_reply
    else:
        from FirstAutoTestV8.transport.table_client import wait_table_write_reply
    return wait_table_write_reply(ws, timeout, error_prefix='TABLE写入失败：',
                                  timeout_message='等待TABLE写入响应超时', clock=time,
                                  websocket_module=websocket)


def table_set(ws, writes):
    """发送一组WebSocket TABLE写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def get_status(ws, timeout=5):
    """读取AGV状态。"""
    ws.send(json.dumps({"cmd": "getAgvStatus"}))
    deadline = time.time() + timeout

    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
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
    """兼容状态字段大小写差异。"""
    for name in names:
        if name in status:
            return bool(status.get(name))
    return False


def check_hard_safety(status):
    """检查不能绕过的急停和轮锁状态。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    return status.get("movement") in (0, False, "0", None)


def validate_start_at_26(status):
    """只允许车辆从26点附近、正确朝向开始。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_26)
    heading_error = angle_error(pose[2], POINT_26[2])

    print(
        "当前位置距26点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在26点 %.2f m范围内，禁止启动。" % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与26点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def node_writes(node_id, pose, route_type, point_type, index):
    """生成一个无动作路线节点。0x253表示从本节点出发的路线类型。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [pose[0], pose[1], pose[2], ROUTE_FORK_HEIGHT],
        },
        {"address": "257", "len": 1, "type": "int8", "data": [ACTION_NONE]},
        {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {"address": "290", "len": 16, "type": "string", "data": [""]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def build_route_26_to_9_to_4():
    """生成26→9混合、9→4直线的一条连续路线。"""
    writes = []
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE_MIXED,
        POINT_START,
        0,
    )
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        1,
    )
    writes += node_writes(
        4,
        POINT_4,
        ROUTE_STRAIGHT,
        POINT_END,
        2,
    )
    return writes


def start_route(ws, route_writes):
    """写入并启动连续路线，返回0x250确认后的单调时钟。"""
    print("\n准备下发空载计时路线26→9→4。")
    print("路线属性：26→9混合(2)，9→4直线(0)。")
    print("本脚本不写0x48、不写0x162、不执行任何取放货动作。")

    table_set(ws, route_writes)
    table_set(
        ws,
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    )
    trigger_confirmed_at = time.monotonic()
    print("连续路线已启动。")
    return trigger_confirmed_at


def wait_and_measure(ws, command_started_at, trigger_confirmed_at):
    """等待4点停车，并记录运动开始及经过9点的时间。"""
    deadline = time.monotonic() + ROUTE_TIMEOUT
    closest_distance_to_4 = float("inf")
    entered_goal_area = False
    motion_started_at = None
    node9_passed_at = None
    minimum_distance_to_9 = float("inf")

    while time.monotonic() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        check_hard_safety(status)

        now = time.monotonic()
        pose = current_pose(status)
        distance_to_9 = distance_between(pose, POINT_9)
        distance_to_4 = distance_between(pose, POINT_4)

        minimum_distance_to_9 = min(minimum_distance_to_9, distance_to_9)
        closest_distance_to_4 = min(closest_distance_to_4, distance_to_4)

        if motion_started_at is None and not movement_stopped(status):
            motion_started_at = now
            print("检测到车辆开始运动，开始记录纯运动时间。")

        if node9_passed_at is None and distance_to_9 <= NODE_9_PASS_TOLERANCE:
            node9_passed_at = now
            print("车辆首次进入9点 %.2f m范围，记录分段时刻。" % NODE_9_PASS_TOLERANCE)

        if distance_to_4 <= GOAL_TOLERANCE:
            entered_goal_area = True

        print(
            "x=%.3f, y=%.3f, t=%.3f；距9点=%.3f m；距4点=%.3f m；"
            "movement=%s；errorcode=%s"
            % (
                pose[0],
                pose[1],
                pose[2],
                distance_to_9,
                distance_to_4,
                status.get("movement"),
                status.get("errorcode"),
            )
        )

        if distance_to_4 <= GOAL_TOLERANCE and movement_stopped(status):
            stopped_at = now
            print("车辆已到达4点并停车。")

            return {
                "command_to_stop_seconds": stopped_at - command_started_at,
                "trigger_to_stop_seconds": stopped_at - trigger_confirmed_at,
                "motion_to_stop_seconds": (
                    stopped_at - motion_started_at
                    if motion_started_at is not None
                    else None
                ),
                "motion_to_node9_seconds": (
                    node9_passed_at - motion_started_at
                    if node9_passed_at is not None and motion_started_at is not None
                    else None
                ),
                "node9_to_stop_seconds": (
                    stopped_at - node9_passed_at
                    if node9_passed_at is not None
                    else None
                ),
                "minimum_distance_to_node9_m": minimum_distance_to_9,
                "final_distance_to_node4_m": distance_to_4,
                "final_pose": {
                    "x": pose[0],
                    "y": pose[1],
                    "theta": pose[2],
                },
                "final_errorcode": status.get("errorcode"),
            }

        if entered_goal_area and distance_to_4 > closest_distance_to_4 + RETREAT_ABORT_DISTANCE:
            raise RuntimeError("车辆接近4点后又反向离开，停止继续等待。")

    raise TimeoutError("%d秒内未在4点停车。" % ROUTE_TIMEOUT)


def clear_task(ws):
    """异常或取消时清除当前底盘任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。注意：现场急停才是紧急制动手段。")


def write_report(output_path, measurements):
    """保存便于和调度软件比较的JSON报告。"""
    report = {
        "test_name": "python_table_empty_route_26_to_9_to_4",
        "recorded_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "route": [26, 9, 4],
        "load": "empty",
        "actions": "none",
        "route_segments": [
            {"from": 26, "to": 9, "route_type": 2, "name": "straight_curve_mixed"},
            {"from": 9, "to": 4, "route_type": 0, "name": "straight"},
        ],
        "timing_definition": {
            "command_to_stop_seconds": "开始写TABLE路线至4点停车",
            "trigger_to_stop_seconds": "0x250启动确认至4点停车",
            "motion_to_stop_seconds": "首次检测到底盘运动至4点停车",
            "motion_to_node9_seconds": "首次运动至进入9点0.30米范围",
            "node9_to_stop_seconds": "进入9点0.30米范围至4点停车",
        },
        "measurements": measurements,
    }

    output_path.write_text(
        json.dumps(report, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print("计时报告已保存：%s" % output_path)


def print_measurements(measurements):
    print("\n" + "=" * 64)
    print("Python TABLE空载路线26→9→4计时结果")
    print("=" * 64)

    labels = [
        ("开始写路线→4点停车", "command_to_stop_seconds"),
        ("0x250确认→4点停车", "trigger_to_stop_seconds"),
        ("车辆开始运动→4点停车", "motion_to_stop_seconds"),
        ("车辆开始运动→经过9点", "motion_to_node9_seconds"),
        ("经过9点→4点停车", "node9_to_stop_seconds"),
    ]

    for label, key in labels:
        value = measurements.get(key)
        if value is None:
            print("%-24s：未记录" % label)
        else:
            print("%-24s：%.2f秒" % (label, value))

    print("距9点最近距离：%.3f m" % measurements["minimum_distance_to_node9_m"])
    print("4点停车误差：%.3f m" % measurements["final_distance_to_node4_m"])
    print("=" * 64)


def main():
    parser = argparse.ArgumentParser(
        description="空载计时：26→9混合路线，9→4直线路线，无取放货动作"
    )
    parser.add_argument(
        "--url",
        required=True,
        help="AGV WebSocket地址，例如ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--output",
        default="agv_26_9_4_python_timing.json",
        help="计时报告JSON路径，默认当前目录下agv_26_9_4_python_timing.json",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装：pip3 install websocket-client")

    output_path = Path(args.output).expanduser()
    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    route_started = False
    completed = False
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print("当前坐标：x=%.3f, y=%.3f, t=%.3f" % pose)
        print("测试路线：26→9直线圆弧混合，9→4直线；空载、无动作。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start_at_26(status)

        input(
            "\n确认车辆空载、货叉处于安全行驶高度，确认26→9→4路线无人无障碍，"
            "并由现场人员手持急停后，按回车直接实车运行；Ctrl+C取消：\n"
        )

        route_started = True
        route_writes = build_route_26_to_9_to_4()

        # 计时从开始写路线之前启动，不包含人工确认等待。
        command_started_at = time.monotonic()
        trigger_confirmed_at = start_route(ws, route_writes)
        measurements = wait_and_measure(
            ws,
            command_started_at,
            trigger_confirmed_at,
        )

        completed = True
        print_measurements(measurements)
        write_report(output_path, measurements)
        print("空载测试完成：车辆停在4点，没有执行取货、放货或货叉升降。")

    except KeyboardInterrupt:
        exit_code = 130
        print("\n用户取消任务。")
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as clear_error:
                print("发送clearTask失败：%s" % clear_error)

    except Exception as error:
        exit_code = 1
        print("\n任务异常：%s" % error)
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as clear_error:
                print("发送clearTask失败：%s" % clear_error)

    finally:
        ws.close()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
