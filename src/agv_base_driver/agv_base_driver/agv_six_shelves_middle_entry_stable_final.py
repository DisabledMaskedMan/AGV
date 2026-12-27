#!/usr/bin/env python3
"""六货架中间进入连续取放货最终稳健版。

本版采用已经实车跑通的safe版本结构：每个货架只下发三段路线：
  1. 预备点 -> 取货点；到点后0x48=0.1升叉。
  2. 取货点 -> 连续中间点 -> 放货点；到点后0x48=0.0降叉。
  3. 放货点 -> 连续中间点 -> 下一个货架预备点。

中间点只写0x256=1，车辆不会在26、7、22、23、28等点停车。
程序不检查历史60001，不在正常路线之间发送clearTask，也没有额外路线等待。
正常等待仅为每次升降叉命令后的8秒。

关键修正：
  实车日志证明13->26和26->7的0x253=2可以正常运行，但7->22使用
  两节点0x253=2时无法启动。7点与22点的Y和T几乎相同，因此本版把
  7<->22明确设为直线0x253=0。其余路线类型按相邻点实际关系设置。

完整路线：
  1: 13->12->13->26->7->22->23->15->10->15->23->22->7->26->9
  2: 9->4->9->26->7->22->6->22->7->26->5
  3: 5->3->5->26->7->22->28->24->1->24->28->22->7->26->13
  4: 13->18->13->26->7->22->23->15->21->15->23->22->7->26->9
  5: 9->17->9->26->7->22->20->22->7->26->5
  6: 5->16->5->26->7->22->28->24->19->24->28->22->7->26->13

货叉动作：
  12、4、3、18、17、16点停车后升叉至0.1 m。
  10、6、1、21、20、19点停车后降叉至0 m。

激光防撞：
  本脚本不读写0x162。取放货直线段的激光屏蔽由已经上传到AGV的
  调度工程配置和真实地图点位ID处理。

运行：
  python3 agv_six_shelves_middle_entry_stable_final.py --url ws://192.168.31.7:6060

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


# 地图点位：(X, Y, T)，全部从本次pointrelationship.json提取。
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


# 双向直线段。7<->22是依据本次实车失败日志新增的关键修正。
STRAIGHT_PAIRS = {
    frozenset((13, 12)),
    frozenset((13, 18)),
    frozenset((9, 4)),
    frozenset((9, 17)),
    frozenset((5, 3)),
    frozenset((5, 16)),
    frozenset((7, 22)),
    frozenset((15, 21)),
    frozenset((15, 10)),
    frozenset((24, 19)),
    frozenset((24, 1)),
    frozenset((22, 20)),
    frozenset((22, 6)),
}

PICKUP_POINTS = (12, 4, 3, 18, 17, 16)
DROP_POINTS = (10, 6, 1, 21, 20, 19)

FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.1

ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30

TABLE_TIMEOUT = 8
PICKUP_ROUTE_TIMEOUT = 180
DROP_ROUTE_TIMEOUT = 360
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
    return (
        float(pos["x"]),
        float(pos["y"]),
        float(pos["theta"]),
    )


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
    """无论调度工程是否屏蔽激光，都检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    return status.get("movement") in (0, False, "0", None)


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
    """返回相邻两点之间的0x253路线类型。"""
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


def build_route(point_ids, fork_height):
    """生成一条连续多节点路线，0x253描述从当前节点到下一节点。"""
    if len(point_ids) < 2:
        raise ValueError("一条路线至少需要两个节点。")

    writes = []
    last_index = len(point_ids) - 1

    for index, point_id in enumerate(point_ids):
        if index == 0:
            point_type = POINT_START
        elif index == last_index:
            point_type = POINT_END
        else:
            point_type = POINT_MIDDLE

        if index < last_index:
            route_type = edge_route_type(point_id, point_ids[index + 1])
        else:
            # 与safe版本保持一致：终点没有后继线段，固定写直线0。
            route_type = ROUTE_STRAIGHT

        writes += node_writes(
            point_id,
            POINTS[point_id],
            route_type,
            point_type,
            index,
            fork_height,
        )

    return writes


def task_stage_routes(task):
    """按取货点和放货点把一个货架拆成三条safe式连续路线。"""
    route = task["route"]
    pickup_index = route.index(task["pickup"])
    drop_index = route.index(task["drop"])
    return (
        route[: pickup_index + 1],
        route[pickup_index : drop_index + 1],
        route[drop_index:],
    )


def validate_task_definition():
    """静态校验六货架顺序、18段路线和直线约束。"""
    expected_starts = (13, 9, 5, 13, 9, 5)
    expected_ends = (9, 5, 13, 9, 5, 13)
    stage_count = 0

    if tuple(task["pickup"] for task in SHELF_TASKS) != PICKUP_POINTS:
        raise ValueError("取货点顺序错误。")
    if tuple(task["drop"] for task in SHELF_TASKS) != DROP_POINTS:
        raise ValueError("放货点顺序错误。")

    for index, task in enumerate(SHELF_TASKS):
        route = task["route"]
        pickup = task["pickup"]
        drop = task["drop"]

        if route[0] != expected_starts[index] or route[-1] != expected_ends[index]:
            raise ValueError("%s起点或终点错误。" % task["name"])
        if route.count(pickup) != 1 or route.count(drop) != 1:
            raise ValueError("%s取货点或放货点次数错误。" % task["name"])
        if route.index(pickup) >= route.index(drop):
            raise ValueError("%s取放货顺序错误。" % task["name"])
        if any(point_id not in POINTS for point_id in route):
            raise ValueError("%s存在缺少坐标的点。" % task["name"])

        pickup_route, drop_route, transfer_route = task_stage_routes(task)
        if pickup_route[-1] != pickup or drop_route[-1] != drop:
            raise ValueError("%s三段路线边界错误。" % task["name"])
        if transfer_route[0] != drop:
            raise ValueError("%s转场路线没有从放货点开始。" % task["name"])

        for action_route in (pickup_route, drop_route):
            final_pair = frozenset(action_route[-2:])
            if final_pair not in STRAIGHT_PAIRS:
                raise ValueError("%s取货或放货进入段不是直线。" % task["name"])

        # 取货退出和放货退出也必须为直线。
        if frozenset(drop_route[:2]) not in STRAIGHT_PAIRS:
            raise ValueError("%s取货退出段不是直线。" % task["name"])
        if frozenset(transfer_route[:2]) not in STRAIGHT_PAIRS:
            raise ValueError("%s放货退出段不是直线。" % task["name"])

        stage_count += 3

    if stage_count != 18:
        raise ValueError("连续路线应为18段。")

    # 本次实车故障点必须固定为直线，防止再次写成0x253=2。
    if edge_route_type(7, 22) != ROUTE_STRAIGHT:
        raise ValueError("7<->22必须设置为直线。")

    return stage_count


def start_route(ws, route_writes, route_name):
    """完全沿用safe版本：写入路线后直接写0x250=1启动。"""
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
            raise RuntimeError(
                "车辆接近%s后又反向离开，已停止继续等待。" % goal_name
            )

    raise TimeoutError("%d秒内未在%s停车。" % (timeout, goal_name))


def execute_route(ws, point_ids, fork_height, route_name, goal_name, timeout):
    """启动一条连续路线并等待终点停车。"""
    goal_id = point_ids[-1]
    start_route(ws, build_route(point_ids, fork_height), route_name)
    wait_until_stopped_at(ws, POINTS[goal_id], goal_name, timeout)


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


def clear_task(ws):
    """仅在异常或用户取消时清除当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def main():
    parser = argparse.ArgumentParser(
        description=(
            "六货架中间进入连续取放最终稳健版：18段safe式连续路线，"
            "仅在取货点和放货点执行货叉动作"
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
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装websocket-client。")
    if args.fork_wait <= 0:
        raise ValueError("--fork-wait必须大于0。")

    stage_total = validate_task_definition()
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
        print("任务共18段连续路线，中间点不会停车。")
        print("7<->22已固定为直线0x253=0。")
        print("代码不写0x162，激光状态由调度工程处理。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认AGV空载停在13点、货叉已降到0，"
            "确认六货架全部路线无人无障碍，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        stage_index = 0
        completed_pickups = []
        completed_drops = []
        route_started = True

        for task_index, task in enumerate(SHELF_TASKS, start=1):
            name = task["name"]
            pickup = task["pickup"]
            drop = task["drop"]
            pickup_route, drop_route, transfer_route = task_stage_routes(task)

            print(
                "\n========== 第%d/6个任务：%s =========="
                % (task_index, name)
            )

            stage_index += 1
            execute_route(
                ws,
                pickup_route,
                FORK_DOWN_HEIGHT,
                "第%d/%d段：%s取货 %s"
                % (
                    stage_index,
                    stage_total,
                    name,
                    "->".join(str(value) for value in pickup_route),
                ),
                "%s取货点%d" % (name, pickup),
                PICKUP_ROUTE_TIMEOUT,
            )

            set_fork_height(ws, FORK_UP_HEIGHT, "%s升叉" % name)
            wait_for_fork(ws, args.fork_wait, "%s升叉" % name)
            completed_pickups.append(pickup)

            stage_index += 1
            execute_route(
                ws,
                drop_route,
                FORK_UP_HEIGHT,
                "第%d/%d段：%s连续放货 %s"
                % (
                    stage_index,
                    stage_total,
                    name,
                    "->".join(str(value) for value in drop_route),
                ),
                "%s放货点%d" % (name, drop),
                DROP_ROUTE_TIMEOUT,
            )

            set_fork_height(ws, FORK_DOWN_HEIGHT, "%s降叉" % name)
            wait_for_fork(ws, args.fork_wait, "%s降叉" % name)
            completed_drops.append(drop)

            stage_index += 1
            execute_route(
                ws,
                transfer_route,
                FORK_DOWN_HEIGHT,
                "第%d/%d段：%s连续转场 %s"
                % (
                    stage_index,
                    stage_total,
                    name,
                    "->".join(str(value) for value in transfer_route),
                ),
                "%s返回终点%d" % (name, transfer_route[-1]),
                RETURN_ROUTE_TIMEOUT,
            )

            print(
                "%s完成：%d点升叉、%d点降叉。"
                % (name, pickup, drop)
            )

        if tuple(completed_pickups) != PICKUP_POINTS:
            raise RuntimeError("升叉点顺序不完整：%s" % completed_pickups)
        if tuple(completed_drops) != DROP_POINTS:
            raise RuntimeError("降叉点顺序不完整：%s" % completed_drops)
        if stage_index != stage_total:
            raise RuntimeError("实际执行路线段数不是18。")

        completed = True
        print(
            "\n任务完成：六个货架均已取放，"
            "6次升叉、6次降叉均已执行，AGV已返回13点。"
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
