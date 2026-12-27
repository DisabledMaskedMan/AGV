#!/usr/bin/env python3
"""六个货架从车厢搬回原位置：从7点出发，按后进先出顺序卸货。

第一货架（第二排左侧）：
  7 -> 22 -> 23 -> 15 -> 21
  到21点停车，单独写0x48=0.1升叉。
  21 -> 15 -> 23 -> 22 -> 7 -> 26 -> 13 -> 18
  到18点停车，单独写0x48=0.0降叉。
  18 -> 13 -> 26 -> 7

第二货架（第二排中间）：
  7 -> 22 -> 20，升叉。
  20 -> 22 -> 7 -> 26 -> 9 -> 17，降叉。
  17 -> 9 -> 26 -> 7

第三货架（第二排右侧）：
  7 -> 22 -> 28 -> 24 -> 19，升叉。
  19 -> 24 -> 28 -> 22 -> 7 -> 26 -> 5 -> 16，降叉。
  16 -> 5 -> 26 -> 7

第四货架（第一排左侧）：
  7 -> 22 -> 23 -> 15 -> 10，升叉。
  10 -> 15 -> 23 -> 22 -> 7 -> 26 -> 13 -> 12，降叉。
  12 -> 13 -> 26 -> 7

第五货架（第一排中间）：
  7 -> 22 -> 6，升叉。
  6 -> 22 -> 7 -> 26 -> 9 -> 4，降叉。
  4 -> 9 -> 26 -> 7

第六货架（第一排右侧）：
  7 -> 22 -> 28 -> 24 -> 1，升叉。
  1 -> 24 -> 28 -> 22 -> 7 -> 26 -> 5 -> 3，降叉。
  3 -> 5，最终停在5点。

路线形式：
  7<->22使用直线。
  预备点与对应取货/放货点之间双向使用直线。
  其他转场路段使用叉车直线圆弧混合。

货叉与激光：
  到车厢搬运点21、20、19、10、6、1后，独立写0x48=0.1。
  到外部放货点18、17、16、12、4、3后，独立写0x48=0.0。
  本脚本不读写0x162，激光防撞由已经上传的调度工程处理。

运行：
  python3 agv_six_shelves_trailer_unload_to_original.py --url ws://192.168.31.7:6060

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


# 地图点位：(X, Y, T)，与已跑通的7<->22直线修正版保持一致。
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
    15: (8.222579956054688, -1.855080008506775, 3.1459999084472656),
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

# 货叉高度
FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.1

# TABLE路线参数
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 双向直线路段。frozenset表示两个方向采用同一种路线形式。
STRAIGHT_EDGES = {
    frozenset((7, 22)),
    frozenset((15, 21)),
    frozenset((22, 20)),
    frozenset((24, 19)),
    frozenset((15, 10)),
    frozenset((22, 6)),
    frozenset((24, 1)),
    frozenset((13, 18)),
    frozenset((9, 17)),
    frozenset((5, 16)),
    frozenset((13, 12)),
    frozenset((9, 4)),
    frozenset((5, 3)),
}

# 六个逻辑任务，每个任务分成取货、载货放货、空叉退出三段。
# 前五个任务回到7点；第六个任务严格按用户给定路线，最终停在5点。
UNLOAD_TASKS = [
    {
        "name": "第一货架（21搬到18）",
        "pickup_point": 21,
        "drop_point": 18,
        "pickup_route": [7, 22, 23, 15, 21],
        "delivery_route": [21, 15, 23, 22, 7, 26, 13, 18],
        "return_route": [18, 13, 26, 7],
    },
    {
        "name": "第二货架（20搬到17）",
        "pickup_point": 20,
        "drop_point": 17,
        "pickup_route": [7, 22, 20],
        "delivery_route": [20, 22, 7, 26, 9, 17],
        "return_route": [17, 9, 26, 7],
    },
    {
        "name": "第三货架（19搬到16）",
        "pickup_point": 19,
        "drop_point": 16,
        "pickup_route": [7, 22, 28, 24, 19],
        "delivery_route": [19, 24, 28, 22, 7, 26, 5, 16],
        "return_route": [16, 5, 26, 7],
    },
    {
        "name": "第四货架（10搬到12）",
        "pickup_point": 10,
        "drop_point": 12,
        "pickup_route": [7, 22, 23, 15, 10],
        "delivery_route": [10, 15, 23, 22, 7, 26, 13, 12],
        "return_route": [12, 13, 26, 7],
    },
    {
        "name": "第五货架（6搬到4）",
        "pickup_point": 6,
        "drop_point": 4,
        "pickup_route": [7, 22, 6],
        "delivery_route": [6, 22, 7, 26, 9, 4],
        "return_route": [4, 9, 26, 7],
    },
    {
        "name": "第六货架（1搬到3）",
        "pickup_point": 1,
        "drop_point": 3,
        "pickup_route": [7, 22, 28, 24, 1],
        "delivery_route": [1, 24, 28, 22, 7, 26, 5, 3],
        "return_route": [3, 5],
    },
]

# 运行参数
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30
TABLE_TIMEOUT = 8
PICKUP_ROUTE_TIMEOUT = 360
DELIVERY_ROUTE_TIMEOUT = 360
RETURN_ROUTE_TIMEOUT = 360
STATUS_INTERVAL = 0.5
DEFAULT_FORK_WAIT = 8.0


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
    return float(pos["x"]), float(pos["y"]), float(pos["theta"])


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
    """无论调度工程是否屏蔽激光，都检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """判断底盘是否停止。"""
    return status.get("movement") in (0, False, "0", None)


def validate_start(status):
    """确认小车停在7点附近，避免从错误位置启动固定路线。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINTS[7])
    heading_error = angle_error(pose[2], POINTS[7][2])

    print(
        "当前位置距7点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在7点 %.2f m范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与7点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def route_type_for_edge(start_id, end_id):
    """根据相邻点ID选择直线或叉车直线圆弧混合。"""
    if frozenset((start_id, end_id)) in STRAIGHT_EDGES:
        return ROUTE_STRAIGHT
    return ROUTE_CURVE


def node_writes(node_id, pose, route_type, point_type, index, route_fork_height):
    if __package__:
        from .FirstAutoTestV8.core.route_encoding import encode_route_node
    else:
        from FirstAutoTestV8.core.route_encoding import encode_route_node
    return encode_route_node(node_id, pose, route_type, point_type, index,
                             route_fork_height, action_none=ACTION_NONE)


def build_route(node_ids, route_fork_height):
    """根据点位列表生成一段完整TABLE路线。"""
    if len(node_ids) < 2:
        raise ValueError("一段路线至少需要起点和终点。")

    missing_ids = [node_id for node_id in node_ids if node_id not in POINTS]
    if missing_ids:
        raise ValueError("路线包含未知点位：%s" % missing_ids)

    writes = []
    last_index = len(node_ids) - 1

    for index, node_id in enumerate(node_ids):
        if index == 0:
            point_type = POINT_START
        elif index == last_index:
            point_type = POINT_END
        else:
            point_type = POINT_MIDDLE

        if index < last_index:
            route_type = route_type_for_edge(node_id, node_ids[index + 1])
        else:
            # 终点后面没有线段；沿用直线值0，控制器不会再从终点出发。
            route_type = ROUTE_STRAIGHT

        writes += node_writes(
            node_id,
            POINTS[node_id],
            route_type,
            point_type,
            index,
            route_fork_height,
        )

    return writes


def validate_task_definitions():
    """启动前静态检查六个任务的连续性和取放货终点。"""
    expected_pairs = [(21, 18), (20, 17), (19, 16), (10, 12), (6, 4), (1, 3)]

    if len(UNLOAD_TASKS) != len(expected_pairs):
        raise ValueError("卸货任务数量不是6个。")

    for index, (task, expected_pair) in enumerate(zip(UNLOAD_TASKS, expected_pairs), 1):
        pickup_point, drop_point = expected_pair
        pickup_route = task["pickup_route"]
        delivery_route = task["delivery_route"]
        return_route = task["return_route"]

        if (task["pickup_point"], task["drop_point"]) != expected_pair:
            raise ValueError("第%d个任务的取放货点不正确。" % index)
        if pickup_route[0] != 7 or pickup_route[-1] != pickup_point:
            raise ValueError("第%d个任务的取货路线首尾不正确。" % index)
        if delivery_route[0] != pickup_point or delivery_route[-1] != drop_point:
            raise ValueError("第%d个任务的载货路线首尾不正确。" % index)
        if return_route[0] != drop_point:
            raise ValueError("第%d个任务的空叉退出路线起点不正确。" % index)
        if index < 6 and return_route[-1] != 7:
            raise ValueError("第%d个任务没有返回7点。" % index)
        if index == 6 and return_route[-1] != 5:
            raise ValueError("第六个任务没有按要求停在5点。")


def start_route(ws, route_writes, route_name):
    """写入并启动一段直接路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("本脚本不会写入0x162。")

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
    print("%s已启动。" % route_name)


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

        if entered_goal_area and remain > closest_distance + RETREAT_ABORT_DISTANCE:
            raise RuntimeError("车辆接近%s后又反向离开。" % goal_name)

    raise TimeoutError("%d秒内未在%s停车。" % (timeout, goal_name))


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
    print("%s命令已发送，等待 %.1f 秒。" % (action_name, seconds))
    deadline = time.time() + seconds
    last_remaining = None

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            print("%s等待剩余 %d 秒。" % (action_name, remaining))
            last_remaining = remaining

        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))
        status = get_status(ws)
        check_hard_safety(status)

    print("%s等待结束。" % action_name)


def clear_task(ws):
    """异常或取消时清除当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def execute_route(ws, node_ids, fork_height, route_name, timeout):
    """生成、启动一段路线，并等待车辆在该段终点停车。"""
    goal_id = node_ids[-1]
    start_route(ws, build_route(node_ids, fork_height), route_name)
    wait_until_stopped_at(
        ws,
        POINTS[goal_id],
        "%d点" % goal_id,
        timeout,
    )


def execute_unload_task(ws, task, task_index, fork_wait):
    """执行一个货架的进车厢取货、外部放货和空叉退出。"""
    first_segment = (task_index - 1) * 3 + 1
    pickup_point = task["pickup_point"]
    drop_point = task["drop_point"]

    print("\n========== 开始%s ==========" % task["name"])

    execute_route(
        ws,
        task["pickup_route"],
        FORK_DOWN_HEIGHT,
        "第%d/18段：进入车厢取货 %s"
        % (first_segment, "->".join(map(str, task["pickup_route"]))),
        PICKUP_ROUTE_TIMEOUT,
    )

    set_fork_height(ws, FORK_UP_HEIGHT, "第%d货架升叉" % task_index)
    wait_for_fork(ws, fork_wait, "第%d货架升叉" % task_index)

    execute_route(
        ws,
        task["delivery_route"],
        FORK_UP_HEIGHT,
        "第%d/18段：载货送到原位置 %s"
        % (first_segment + 1, "->".join(map(str, task["delivery_route"]))),
        DELIVERY_ROUTE_TIMEOUT,
    )

    set_fork_height(ws, FORK_DOWN_HEIGHT, "第%d货架降叉" % task_index)
    wait_for_fork(ws, fork_wait, "第%d货架降叉" % task_index)

    execute_route(
        ws,
        task["return_route"],
        FORK_DOWN_HEIGHT,
        "第%d/18段：空叉退出 %s"
        % (first_segment + 2, "->".join(map(str, task["return_route"]))),
        RETURN_ROUTE_TIMEOUT,
    )

    print(
        "%s完成：已在%d点取货，在%d点放货。"
        % (task["name"], pickup_point, drop_point)
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "六个货架从车厢搬回原位置：7点出发，"
            "依次执行21->18、20->17、19->16、"
            "10->12、6->4、1->3，最终停在5点"
        )
    )
    parser.add_argument(
        "--url",
        required=True,
        help="例如 ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--fork-wait",
        type=float,
        default=DEFAULT_FORK_WAIT,
        help="发送升降叉命令后等待的秒数，默认8秒",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装websocket-client。")
    if args.fork_wait <= 0:
        raise ValueError("--fork-wait必须大于0。")

    validate_task_definitions()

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
        print(
            "卸货顺序：21->18，20->17，19->16，"
            "10->12，6->4，1->3。"
        )
        print("起点为7点，前五个任务回到7点，第六个任务结束在5点。")
        print("激光状态由调度工程处理，代码不写入0x162。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认车厢内21、20、19、10、6、1点可以取货，"
            "外部18、17、16、12、4、3点可以放货，"
            "全部路线无人无障碍，并由现场人员手持急停后，"
            "按回车启动；Ctrl+C取消：\n"
        )

        route_started = True
        for task_index, task in enumerate(UNLOAD_TASKS, 1):
            execute_unload_task(ws, task, task_index, args.fork_wait)

        completed = True
        print(
            "\n连续卸货任务完成：六个货架均已从车厢搬回原位置，"
            "AGV最终停在5点。"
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
