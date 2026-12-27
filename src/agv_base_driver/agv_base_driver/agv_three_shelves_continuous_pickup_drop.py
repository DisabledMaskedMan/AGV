#!/usr/bin/env python3
"""三个货架连续取放货：从14点出发，最终返回14点。

第一货架：
  14 -> 13 -> 12
  到12点停车，0x48=0.1升叉。
  12 -> 13 -> 8 -> 11 -> 10
  到10点停车，0x48=0.0降叉。
  10 -> 11 -> 8 -> 9

第二货架：
  到达9点后自动继续，不等待人工确认。
  9 -> 4
  到4点停车，0x48=0.1升叉。
  4 -> 9 -> 8 -> 7 -> 6
  到6点停车，0x48=0.0降叉。
  6 -> 7 -> 8 -> 5

第三货架：
  到达5点后自动继续，不等待人工确认。
  5 -> 3
  到3点停车，0x48=0.1升叉。
  3 -> 5 -> 8 -> 2 -> 1
  到1点停车，0x48=0.0降叉。
  1 -> 2 -> 8 -> 14

路线类型：
  取货预备点到取货点、放货预备点到放货点均保持原脚本的直线。
  其他过渡路段保持原脚本的叉车直线圆弧混合设置。
  每一小段路线的0x256属性均为：起点=0、途中点=1、终点=3。

激光防撞：
  本脚本不读写 0x162，也不调用其他激光屏蔽接口。
  取货和放货区域的激光屏蔽由已上传的调度工程配置处理。
  路线必须继续使用真实地图点位ID。

运行：
  python3 agv_three_shelves_continuous_pickup_drop.py \
      --url ws://192.168.31.7:6060

首次执行必须低速、空载验证路线，并由现场人员手持急停。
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


# 地图点位：(X, Y, T)
POINT_14 = (0.219598, 2.21161, 3.11356)
POINT_13 = (3.01098, 1.86939, -3.126)
POINT_12 = (4.974, 1.9, -3.126)
POINT_11 = (3.03663, -1.83334, 3.146)
POINT_10 = (10.828, -1.799, 3.146)
POINT_9 = (3.12852, 2.91808, -3.124)
POINT_8 = (1.61749, 1.38071, 1.25947)
POINT_7 = (3.02675, -0.83183, -3.13299)
POINT_6 = (10.869, -0.824136, -3.13299)
POINT_5 = (1.79795, 4.01601, -3.11682)
POINT_4 = (4.943, 2.95, -3.124)
POINT_3 = (4.944, 4.12616, -3.11844)
POINT_2 = (3.04279, 0.185902, 3.13592)
POINT_1 = (10.872, 0.142444, 3.13734)

# 货叉高度
FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.1

# TABLE 路线参数
ACTION_NONE = 6

ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2

POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 运行参数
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
    return wait_table_write_reply(ws, timeout, error_prefix='TABLE 写入失败：',
                                  timeout_message='等待 TABLE 写入响应超时', clock=time,
                                  websocket_module=websocket)


def table_set(ws, writes):
    """发送一组 TABLE 写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def get_status(ws, timeout=5):
    """读取 AGV 当前状态。"""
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

    raise TimeoutError("等待 agvStatus_result 超时")


def current_pose(status):
    """读取状态中的 x、y、theta。"""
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
    """将弧度角归一化到 [-pi, pi]。"""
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
    """无论是否屏蔽激光，都检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """判断底盘是否停止。"""
    return status.get("movement") in (0, False, "0", None)


def validate_start(status):
    """确认小车停在 14 点附近。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_14)
    heading_error = angle_error(pose[2], POINT_14[2])

    print(
        "当前位置距 14 点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在 14 点 %.2f m 范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与 14 点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def node_writes(node_id, pose, route_type, point_type, index, route_fork_height):
    if __package__:
        from .FirstAutoTestV8.core.route_encoding import encode_route_node
    else:
        from FirstAutoTestV8.core.route_encoding import encode_route_node
    return encode_route_node(node_id, pose, route_type, point_type, index,
                             route_fork_height, action_none=ACTION_NONE)


def build_first_pickup_route():
    """生成第一货架 14 -> 13 -> 12 取货路线。"""
    writes = []
    writes += node_writes(
        14,
        POINT_14,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        12,
        POINT_12,
        ROUTE_STRAIGHT,
        POINT_END,
        2,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_first_drop_route():
    """生成第一货架 12 -> 13 -> 8 -> 11 -> 10 放货路线。"""
    writes = []
    writes += node_writes(
        12,
        POINT_12,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        11,
        POINT_11,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        10,
        POINT_10,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_UP_HEIGHT,
    )
    return writes


def build_first_transfer_route():
    """生成第一货架放货后 10 -> 11 -> 8 -> 9 转场路线。"""
    writes = []
    writes += node_writes(
        10,
        POINT_10,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        11,
        POINT_11,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_END,
        3,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_second_pickup_route():
    """生成第二货架 9 -> 4 取货路线。"""
    writes = []
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        4,
        POINT_4,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_second_drop_route():
    """生成第二货架 4 -> 9 -> 8 -> 7 -> 6 放货路线。"""
    writes = []
    writes += node_writes(
        4,
        POINT_4,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        6,
        POINT_6,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_UP_HEIGHT,
    )
    return writes


def build_second_transfer_route():
    """生成第二货架放货后 6 -> 7 -> 8 -> 5 转场路线。"""
    writes = []
    writes += node_writes(
        6,
        POINT_6,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_END,
        3,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_third_pickup_route():
    """生成第三货架 5 -> 3 取货路线。"""
    writes = []
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        3,
        POINT_3,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_third_drop_route():
    """生成第三货架 3 -> 5 -> 8 -> 2 -> 1 放货路线。"""
    writes = []
    writes += node_writes(
        3,
        POINT_3,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        2,
        POINT_2,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        1,
        POINT_1,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_UP_HEIGHT,
    )
    return writes


def build_third_return_route():
    """生成第三货架放货后 1 -> 2 -> 8 -> 14 返回路线。"""
    writes = []
    writes += node_writes(
        1,
        POINT_1,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        2,
        POINT_2,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        8,
        POINT_8,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        14,
        POINT_14,
        ROUTE_STRAIGHT,
        POINT_END,
        3,
        FORK_DOWN_HEIGHT,
    )
    return writes


def start_route(ws, route_writes, route_name):
    """写入并启动一段直接路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("本脚本不会写入 0x162。")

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
    if __package__:
        from .FirstAutoTestV8.control.goal_wait import wait_until_stopped_at_goal
    else:
        from FirstAutoTestV8.control.goal_wait import wait_until_stopped_at_goal
    return wait_until_stopped_at_goal(
        ws, goal, goal_name, timeout, get_status=get_status,
        check_hard_safety=check_hard_safety, current_pose=current_pose,
        distance_between=distance_between, movement_stopped=movement_stopped,
        status_interval=STATUS_INTERVAL, goal_tolerance=GOAL_TOLERANCE,
        retreat_abort_distance=RETREAT_ABORT_DISTANCE, clock=time,
    )


def set_fork_height(ws, target_height, action_name):
    """通过独立的 0x48 TABLE 写入控制货叉高度。"""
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
    print("已发送 clearTask。")


def execute_route(
    ws,
    route_writes,
    route_name,
    goal,
    goal_name,
    timeout,
):
    """启动一段路线并等待车辆在指定终点停车。"""
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(
        ws,
        goal,
        goal_name,
        timeout,
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "三个货架连续取放：14点出发，"
            "依次完成12、4、3点取货和10、6、1点放货，"
            "最终返回14点"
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
        raise RuntimeError(
            "缺少 websocket-client，请先安装 websocket-client。"
        )

    if args.fork_wait <= 0:
        raise ValueError("--fork-wait 必须大于0。")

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
            "连续任务：第一货架14->...->12取货->...->10放货；"
            "第二货架->9->4取货->...->6放货；"
            "第三货架->5->3取货->...->1放货；"
            "最后1->2->8->14返回。"
        )
        print("中途到达9点和5点后将自动继续，不再等待按回车。")
        print("激光状态由调度工程处理，代码不做任何设置。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认三个货架的全部取货、放货和转场路线无人无障碍，"
            "确认12、4、3点可以取货，10、6、1点可以放货，"
            "确认最终1->2->8->14返回路线安全，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        # ==================== 第一货架 ====================
        route_started = True
        execute_route(
            ws,
            build_first_pickup_route(),
            "第1/9段：第一货架取货 14->13->12",
            POINT_12,
            "第一货架取货点12",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第一货架升叉")
        wait_for_fork(ws, args.fork_wait, "第一货架升叉")

        execute_route(
            ws,
            build_first_drop_route(),
            "第2/9段：第一货架放货 12->13->8->11->10",
            POINT_10,
            "第一货架放货点10",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第一货架降叉")
        wait_for_fork(ws, args.fork_wait, "第一货架降叉")

        execute_route(
            ws,
            build_first_transfer_route(),
            "第3/9段：转场到第二货架 10->11->8->9",
            POINT_9,
            "第二取货预备点9",
            RETURN_ROUTE_TIMEOUT,
        )

        # ==================== 第二货架 ====================
        print("\n第一货架完成，自动开始第二货架任务。")
        execute_route(
            ws,
            build_second_pickup_route(),
            "第4/9段：第二货架取货 9->4",
            POINT_4,
            "第二货架取货点4",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第二货架升叉")
        wait_for_fork(ws, args.fork_wait, "第二货架升叉")

        execute_route(
            ws,
            build_second_drop_route(),
            "第5/9段：第二货架放货 4->9->8->7->6",
            POINT_6,
            "第二货架放货点6",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第二货架降叉")
        wait_for_fork(ws, args.fork_wait, "第二货架降叉")

        execute_route(
            ws,
            build_second_transfer_route(),
            "第6/9段：转场到第三货架 6->7->8->5",
            POINT_5,
            "第三取货预备点5",
            RETURN_ROUTE_TIMEOUT,
        )

        # ==================== 第三货架 ====================
        print("\n第二货架完成，自动开始第三货架任务。")
        execute_route(
            ws,
            build_third_pickup_route(),
            "第7/9段：第三货架取货 5->3",
            POINT_3,
            "第三货架取货点3",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第三货架升叉")
        wait_for_fork(ws, args.fork_wait, "第三货架升叉")

        execute_route(
            ws,
            build_third_drop_route(),
            "第8/9段：第三货架放货 3->5->8->2->1",
            POINT_1,
            "第三货架放货点1",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第三货架降叉")
        wait_for_fork(ws, args.fork_wait, "第三货架降叉")

        execute_route(
            ws,
            build_third_return_route(),
            "第9/9段：最终返回 1->2->8->14",
            POINT_14,
            "最终返回点14",
            RETURN_ROUTE_TIMEOUT,
        )

        completed = True
        print(
            "\n连续任务完成：三个货架均已完成取货和放货，"
            "AGV已返回14点。"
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
