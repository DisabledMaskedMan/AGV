#!/usr/bin/env python3
"""六货架逐边取放货：整条路线拆成76条两节点路线依次执行。

设计目的：
  不再向控制器一次下发多节点长路线。完整路线中的每一对相邻点，
  都作为一条独立的两节点直接路线执行。例如：
  13->12、12->13、13->26、26->7……

六个货架路线：
  第一货架：13->12->13->26->7->22->23->15->10
              ->15->23->22->7->26->9
  第二货架：9->4->9->26->7->22->6->22->7->26->5
  第三货架：5->3->5->26->7->22->28->24->1
              ->24->28->22->7->26->13
  第四货架：13->18->13->26->7->22->23->15->21
              ->15->23->22->7->26->9
  第五货架：9->17->9->26->7->22->20->22->7->26->5
  第六货架：5->16->5->26->7->22->28->24->19
              ->24->28->22->7->26->13

货叉动作：
  到12、4、3、18、17、16停车后，独立写0x48=0.1升叉。
  到10、6、1、21、20、19停车后，独立写0x48=0.0降叉。
  路线节点本身只写ACTION_NONE=6，不在节点内执行升降叉。

路线类型：
  取放货预备点与取放货点之间双向使用直线，0x253=0。
  其余相邻点之间使用叉车直线圆弧混合，0x253=2。
  每条两节点路线的两个节点使用相同的0x253，避免固件对路线类型
  属于起点还是终点的解释差异。

激光防撞：
  本脚本不读写0x162。取放货直线段的激光屏蔽，完全依赖已经上传
  到AGV的调度工程配置和真实地图点位ID。

运行：
  python3 agv_six_shelves_edge_by_edge_pickup_drop.py --url ws://192.168.31.7:6060

首次执行必须低速、空载验证，并由现场人员手持急停。
"""

import argparse
import json
import math
import sys
import time

try:
    import websocket
except ModuleNotFoundError:
    websocket = None


# 地图点位：(X, Y, T)。全部从本次上传的pointrelationship.json提取。
POINTS = {
    1: (10.871979713439941, 0.14244426786899567, 3.1373355388641357),
    3: (4.943999767303467, 4.126160144805908, -3.1184399127960205),
    4: (4.942999839782715, 2.950000047683716, -3.124000072479248),
    5: (2.4316561222076416, 4.067982196807861, -3.1184399127960205),
    6: (10.868952751159668, -0.8241362571716309, -3.1329867839813232),
    7: (3.0267460346221924, -0.8318303823471069, -3.1329867839813232),
    9: (2.469755172729492, 2.906484842300415, -3.124000072479248),
    10: (10.82800006866455, -1.8489999771118164, 3.1459999084472656),
    12: (4.973999977111816, 1.899999976158142, -3.125999927520752),
    13: (2.4832005500793457, 1.8684908151626587, -3.1246328353881836),
    15: (8.213035583496094, -1.8584951162338257, 3.106410264968872),
    16: (6.323629856109619, 4.158108234405518, -3.1184399127960205),
    17: (6.3227858543396, 2.9742770195007324, -3.124000072479248),
    18: (6.353831768035889, 1.921517014503479, -3.125999927520752),
    19: (9.492012023925781, 0.1483130007982254, 3.1373400688171387),
    20: (9.48905086517334, -0.8360080122947693, -3.105508804321289),
    21: (9.448013305664062, -1.8550820350646973, 3.1459999084472656),
    22: (5.032674789428711, -0.8145672082901001, -3.1329867839813232),
    23: (6.597988605499268, -1.1544076204299927, 2.6816868782043457),
    24: (8.222579956054688, 0.1483130007982254, 3.1373400688171387),
    26: (0.17326213419437408, -1.4163950681686401, -1.5674582719802856),
    28: (6.598563194274902, -0.33479902148246765, -2.801344871520996),
}


# 六个货架的完整点位顺序。每个相邻点对都单独下发一次。
SHELF_TASKS = (
    {
        "name": "第一货架",
        "pickup": 12,
        "drop": 10,
        "route": (13, 12, 13, 26, 7, 22, 23, 15, 10,
                  15, 23, 22, 7, 26, 9),
    },
    {
        "name": "第二货架",
        "pickup": 4,
        "drop": 6,
        "route": (9, 4, 9, 26, 7, 22, 6, 22, 7, 26, 5),
    },
    {
        "name": "第三货架",
        "pickup": 3,
        "drop": 1,
        "route": (5, 3, 5, 26, 7, 22, 28, 24, 1,
                  24, 28, 22, 7, 26, 13),
    },
    {
        "name": "第四货架",
        "pickup": 18,
        "drop": 21,
        "route": (13, 18, 13, 26, 7, 22, 23, 15, 21,
                  15, 23, 22, 7, 26, 9),
    },
    {
        "name": "第五货架",
        "pickup": 17,
        "drop": 20,
        "route": (9, 17, 9, 26, 7, 22, 20, 22, 7, 26, 5),
    },
    {
        "name": "第六货架",
        "pickup": 16,
        "drop": 19,
        "route": (5, 16, 5, 26, 7, 22, 28, 24, 19,
                  24, 28, 22, 7, 26, 13),
    },
)


# 这些点对双向均为取货/放货直线段，其余点对均使用直线圆弧混合。
STRAIGHT_PAIRS = {
    frozenset((13, 12)),
    frozenset((13, 18)),
    frozenset((9, 4)),
    frozenset((9, 17)),
    frozenset((5, 3)),
    frozenset((5, 16)),
    frozenset((15, 21)),
    frozenset((15, 10)),
    frozenset((24, 19)),
    frozenset((24, 1)),
    frozenset((22, 20)),
    frozenset((22, 6)),
}

PICKUP_POINTS = (12, 4, 3, 18, 17, 16)
DROP_POINTS = (10, 6, 1, 21, 20, 19)

# 货叉高度
FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.1

# TABLE路线参数
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_END = 3

# 运行参数
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30

TABLE_TIMEOUT = 8
SEGMENT_ROUTE_TIMEOUT = 180
STATUS_INTERVAL = 0.5
DEFAULT_FORK_WAIT = 8.0
DEFAULT_SEGMENT_WAIT = 2.0
CONTROLLER_READY_TIMEOUT = 30.0
ROUTE_START_VERIFY_TIMEOUT = 12.0


def receive_table_write(ws, timeout=TABLE_TIMEOUT):
    if __package__:
        from .FirstAutoTestV8.transport.table_client import wait_table_write_reply
    else:
        from FirstAutoTestV8.transport.table_client import wait_table_write_reply
    return wait_table_write_reply(ws, timeout, error_prefix='TABLE写入失败：',
                                  timeout_message='等待TABLE写入响应超时', clock=time,
                                  websocket_module=websocket)


def table_set(ws, writes):
    """发送一组TABLE写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def get_status(ws, timeout=5):
    """读取AGV当前状态。"""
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
    """读取状态中的x、y、theta。"""
    pos = status["pos"]
    return (
        float(pos["x"]),
        float(pos["y"]),
        float(pos["theta"]),
    )


def distance_between(pose_a, pose_b):
    """计算两个坐标之间的平面距离。"""
    return math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1])


def normalize_angle(angle):
    """将弧度角归一化到[-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_error(angle_a, angle_b):
    """计算两个朝向角之间的最小绝对误差。"""
    return abs(normalize_angle(angle_a - angle_b))


def status_flag(status, *names):
    """兼容状态字段的不同大小写。"""
    for name in names:
        if name in status:
            return bool(status.get(name))
    return False


def check_hard_safety(status):
    """检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """判断底盘是否停止。"""
    return status.get("movement") in (0, False, "0", None)


def controller_state_text(status):
    """输出路线控制器关键状态。"""
    return (
        "movement=%s，goalfinish=%s，currentpathsize=%s，"
        "currentnodeindex=%s，doing_self_action=%s，errorcode=%s"
        % (
            status.get("movement"),
            status.get("goalfinish"),
            status.get("currentpathsize"),
            status.get("currentnodeindex"),
            status.get("doing_self_action"),
            status.get("errorcode"),
        )
    )


def validate_start(status):
    """确认小车空载停在13点附近。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINTS[13])
    heading_error = angle_error(pose[2], POINTS[13][2])

    print(
        "当前位置距13点%.3f m；朝向误差%.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在13点%.2f m范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与13点朝向相差%.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def edge_route_type(start_id, end_id):
    """判断一对相邻点使用直线还是直线圆弧混合。"""
    if frozenset((start_id, end_id)) in STRAIGHT_PAIRS:
        return ROUTE_STRAIGHT
    return ROUTE_CURVE


def node_writes(node_id, pose, route_type, point_type, index, route_fork_height):
    if __package__:
        from .FirstAutoTestV8.core.route_encoding import encode_route_node
    else:
        from FirstAutoTestV8.core.route_encoding import encode_route_node
    return encode_route_node(node_id, pose, route_type, point_type, index,
                             route_fork_height, action_none=ACTION_NONE)


def build_two_point_route(start_id, end_id, fork_height):
    """生成一条只有起点、终点的独立路线。"""
    route_type = edge_route_type(start_id, end_id)
    writes = []
    writes += node_writes(
        start_id,
        POINTS[start_id],
        route_type,
        POINT_START,
        0,
        fork_height,
    )
    writes += node_writes(
        end_id,
        POINTS[end_id],
        route_type,
        POINT_END,
        1,
        fork_height,
    )
    return writes


def wait_until_controller_accepts_route(ws, route_name):
    """等待控制器退出自处理状态，再下发下一条路线。"""
    deadline = time.time() + CONTROLLER_READY_TIMEOUT

    while time.time() < deadline:
        status = get_status(ws)
        check_hard_safety(status)

        if not status_flag(status, "doing_self_action", "doingSelfAction"):
            print(
                "%s下发前控制器状态：%s"
                % (route_name, controller_state_text(status))
            )
            return

        print(
            "%s暂不下发：控制器仍在执行自处理动作；%s"
            % (route_name, controller_state_text(status))
        )
        time.sleep(STATUS_INTERVAL)

    raise TimeoutError("%s等待控制器退出自处理状态超时。" % route_name)


def verify_route_started(ws, route_name):
    """验证0x250=1后，两节点路线确实被控制器接受。"""
    started_at = time.time()
    deadline = time.time() + ROUTE_START_VERIFY_TIMEOUT
    last_status = None

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        last_status = status
        check_hard_safety(status)

        goalfinish = status.get("goalfinish")
        path_size = status.get("currentpathsize")
        path_present = path_size not in (None, 0, "0")

        if (
            not movement_stopped(status)
            or goalfinish in (0, "0")
            or path_present
        ):
            print(
                "%s已被控制器接受：%s"
                % (route_name, controller_state_text(status))
            )
            return

        error_codes = status.get("errorcode") or []
        if not isinstance(error_codes, (list, tuple, set)):
            error_codes = [error_codes]
        normalized_codes = {str(code) for code in error_codes}

        if "60003" in normalized_codes or "60004" in normalized_codes:
            raise RuntimeError(
                "%s规划或执行失败；%s"
                % (route_name, controller_state_text(status))
            )

        if (
            "60001" in normalized_codes
            and goalfinish in (-2, "-2", None)
            and time.time() - started_at >= 8.0
        ):
            raise RuntimeError(
                "%s没有真正启动：控制器仍为清路线空闲状态；%s"
                % (route_name, controller_state_text(status))
            )

    if last_status is None:
        raise TimeoutError("%s启动后未读取到AGV状态。" % route_name)

    raise TimeoutError(
        "%s写入成功，但%.1f秒内没有确认路线开始；%s"
        % (
            route_name,
            ROUTE_START_VERIFY_TIMEOUT,
            controller_state_text(last_status),
        )
    )


def start_route(ws, route_writes, route_name):
    """写入、启动并验证一条两节点路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("本脚本不会写入0x162。")

    wait_until_controller_accepts_route(ws, route_name)
    table_set(ws, route_writes)
    table_set(
        ws,
        [
            {
                "address": "250",
                "len": 1,
                "type": "int8",
                "data": [1],
            }
        ],
    )
    print("%s启动命令已写入，正在确认控制器是否执行。" % route_name)
    verify_route_started(ws, route_name)


def wait_until_stopped_at(ws, goal, goal_name, timeout):
    """等待到达目标，并检测接近目标后又反向离开的异常。"""
    deadline = time.time() + timeout
    closest_distance = float("inf")
    entered_goal_area = False

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        check_hard_safety(status)

        pose = current_pose(status)
        remain = distance_between(pose, goal)
        closest_distance = min(closest_distance, remain)

        if remain <= GOAL_TOLERANCE:
            entered_goal_area = True

        print(
            "x=%.3f, y=%.3f, t=%.3f；距%s=%.3f m；"
            "movement=%s；errorcode=%s"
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

        if (
            entered_goal_area
            and remain > closest_distance + RETREAT_ABORT_DISTANCE
        ):
            raise RuntimeError(
                "车辆接近%s后又反向离开，已停止继续等待。"
                % goal_name
            )

    raise TimeoutError("%d秒内未在%s停车。" % (timeout, goal_name))


def execute_edge_route(
    ws,
    start_id,
    end_id,
    fork_height,
    segment_index,
    segment_total,
    shelf_name,
):
    """执行一条独立的两节点路线。"""
    route_type = edge_route_type(start_id, end_id)
    type_name = "直线" if route_type == ROUTE_STRAIGHT else "直线圆弧混合"
    route_name = (
        "第%d/%d条两节点路线：%s %d->%d（%s）"
        % (
            segment_index,
            segment_total,
            shelf_name,
            start_id,
            end_id,
            type_name,
        )
    )

    start_route(
        ws,
        build_two_point_route(start_id, end_id, fork_height),
        route_name,
    )
    wait_until_stopped_at(
        ws,
        POINTS[end_id],
        "%d点" % end_id,
        SEGMENT_ROUTE_TIMEOUT,
    )


def set_fork_height(ws, target_height, action_name):
    """通过独立的0x48 TABLE写入控制货叉高度。"""
    writes = [
        {
            "address": "48",
            "len": 4,
            "type": "float",
            "cmd": "write",
            "data": [target_height],
        }
    ]

    print(
        "\n车辆已停车，发送%s命令：0x48=%.3f。"
        % (action_name, target_height)
    )
    table_set(ws, writes)


def wait_for_fork(ws, seconds, action_name):
    """固定等待货叉完成动作，期间持续检查急停和轮锁。"""
    print("%s命令已发送，等待%.1f秒。" % (action_name, seconds))
    deadline = time.time() + seconds
    last_remaining = None

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            print("%s等待剩余%d秒。" % (action_name, remaining))
            last_remaining = remaining

        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))
        status = get_status(ws)
        check_hard_safety(status)

    print("%s等待结束。" % action_name)


def wait_between_segments(ws, seconds, previous_edge):
    """两条独立路线之间短暂等待，避免路线表连续覆盖。"""
    if seconds <= 0:
        return

    print(
        "%s已停车，等待%.1f秒后下发下一条两节点路线。"
        % (previous_edge, seconds)
    )
    deadline = time.time() + seconds
    last_status = None

    while time.time() < deadline:
        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))
        last_status = get_status(ws)
        check_hard_safety(last_status)

    if last_status is None:
        raise RuntimeError("路线间等待期间没有读取到AGV状态。")

    print("路线间等待结束：%s" % controller_state_text(last_status))


def clear_task(ws):
    """异常或取消时清除当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def validate_task_definition():
    """静态校验路线、点位、动作点和直线约束。"""
    expected_starts = (13, 9, 5, 13, 9, 5)
    expected_ends = (9, 5, 13, 9, 5, 13)
    segment_total = 0

    if tuple(task["pickup"] for task in SHELF_TASKS) != PICKUP_POINTS:
        raise ValueError("六个取货点顺序与任务定义不一致。")
    if tuple(task["drop"] for task in SHELF_TASKS) != DROP_POINTS:
        raise ValueError("六个放货点顺序与任务定义不一致。")

    for index, task in enumerate(SHELF_TASKS):
        route = task["route"]
        pickup = task["pickup"]
        drop = task["drop"]

        if route[0] != expected_starts[index]:
            raise ValueError("%s起点不正确。" % task["name"])
        if route[-1] != expected_ends[index]:
            raise ValueError("%s终点不正确。" % task["name"])
        if route.count(pickup) != 1 or route.count(drop) != 1:
            raise ValueError("%s取货点或放货点出现次数不正确。" % task["name"])
        if route.index(pickup) >= route.index(drop):
            raise ValueError("%s必须先取货再放货。" % task["name"])

        for point_id in route:
            if point_id not in POINTS:
                raise ValueError("缺少%d点坐标。" % point_id)

        pickup_index = route.index(pickup)
        drop_index = route.index(drop)
        for action_index in (pickup_index, drop_index):
            if action_index == 0 or action_index == len(route) - 1:
                raise ValueError("%s取放货点缺少双向路线。" % task["name"])
            before_pair = frozenset((route[action_index - 1], route[action_index]))
            after_pair = frozenset((route[action_index], route[action_index + 1]))
            if before_pair not in STRAIGHT_PAIRS or after_pair not in STRAIGHT_PAIRS:
                raise ValueError("%s取放货进出段不是直线。" % task["name"])

        segment_total += len(route) - 1

    if segment_total != 76:
        raise ValueError("两节点路线总数应为76，实际为%d。" % segment_total)

    return segment_total


def main():
    parser = argparse.ArgumentParser(
        description=(
            "六货架逐边取放货：把完整路线拆成76条两节点路线，"
            "在6个取货点升叉，在6个放货点降叉"
        )
    )
    parser.add_argument(
        "--url",
        required=True,
        help="例如ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--fork-wait",
        type=float,
        default=DEFAULT_FORK_WAIT,
        help="发送升降叉命令后的等待秒数，默认8秒",
    )
    parser.add_argument(
        "--segment-wait",
        type=float,
        default=DEFAULT_SEGMENT_WAIT,
        help="相邻两节点路线之间的等待秒数，默认2秒；可设为0",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装websocket-client。")
    if args.fork_wait <= 0:
        raise ValueError("--fork-wait必须大于0。")
    if args.segment_wait < 0:
        raise ValueError("--segment-wait不能小于0。")

    segment_total = validate_task_definition()
    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    route_started = False
    completed = False
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print(
            "当前坐标：x=%.3f, y=%.3f, t=%.3f"
            % (pose[0], pose[1], pose[2])
        )
        print("任务将执行%d条独立的两节点路线。" % segment_total)
        print("取货点：%s；到点升叉至0.1 m。" % (PICKUP_POINTS,))
        print("放货点：%s；到点降叉至0 m。" % (DROP_POINTS,))
        print("激光状态由调度工程处理，代码不写0x162。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认小车空载停在13点、货叉已降到0，"
            "确认全部76条分段路线无人无障碍，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        current_fork_height = FORK_DOWN_HEIGHT
        segment_index = 0
        completed_pickups = []
        completed_drops = []
        route_started = True

        for task_index, task in enumerate(SHELF_TASKS, start=1):
            shelf_name = task["name"]
            route = task["route"]
            pickup = task["pickup"]
            drop = task["drop"]

            print(
                "\n========== 开始第%d/6个任务：%s =========="
                % (task_index, shelf_name)
            )

            for start_id, end_id in zip(route, route[1:]):
                segment_index += 1
                execute_edge_route(
                    ws,
                    start_id,
                    end_id,
                    current_fork_height,
                    segment_index,
                    segment_total,
                    shelf_name,
                )

                if end_id == pickup:
                    if current_fork_height != FORK_DOWN_HEIGHT:
                        raise RuntimeError("到达取货点时货叉状态不是下降状态。")
                    action_name = "%s在%d点升叉" % (shelf_name, pickup)
                    set_fork_height(ws, FORK_UP_HEIGHT, action_name)
                    wait_for_fork(ws, args.fork_wait, action_name)
                    current_fork_height = FORK_UP_HEIGHT
                    completed_pickups.append(pickup)

                if end_id == drop:
                    if current_fork_height != FORK_UP_HEIGHT:
                        raise RuntimeError("到达放货点时货叉状态不是上升状态。")
                    action_name = "%s在%d点降叉" % (shelf_name, drop)
                    set_fork_height(ws, FORK_DOWN_HEIGHT, action_name)
                    wait_for_fork(ws, args.fork_wait, action_name)
                    current_fork_height = FORK_DOWN_HEIGHT
                    completed_drops.append(drop)

                if segment_index < segment_total:
                    wait_between_segments(
                        ws,
                        args.segment_wait,
                        "%d->%d" % (start_id, end_id),
                    )

            if current_fork_height != FORK_DOWN_HEIGHT:
                raise RuntimeError("%s结束后货叉仍处于升起状态。" % shelf_name)

            print(
                "%s完成；取货点%d、放货点%d均已执行货叉动作。"
                % (shelf_name, pickup, drop)
            )

        if tuple(completed_pickups) != PICKUP_POINTS:
            raise RuntimeError("实际升叉点顺序不完整：%s" % completed_pickups)
        if tuple(completed_drops) != DROP_POINTS:
            raise RuntimeError("实际降叉点顺序不完整：%s" % completed_drops)
        if current_fork_height != FORK_DOWN_HEIGHT:
            raise RuntimeError("任务结束时货叉目标高度不是0。")

        completed = True
        print(
            "\n任务完成：76条两节点路线全部执行，"
            "6次升叉和6次降叉均已完成，AGV已返回13点。"
        )

    except KeyboardInterrupt:
        print("\n用户取消任务。")
    except Exception as exc:
        print("任务中止：%s" % exc)
        exit_code = 1
    finally:
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as exc:
                print("发送clearTask失败：%s" % exc)
        ws.close()

    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
