#!/usr/bin/env python3
"""单货物取放并返回第二取货预备点：
14 -> 13 -> 12 -> 13 -> 8 -> 11 -> 10 -> 11 -> 8 -> 9。

第一段取货路线：
  14：起点，0x256=0
  13：途中点，0x256=1
  12：终点，0x256=3

  14 -> 13：直线
  13 -> 12：直线
  到达 12 并停车后，单独写 0x48=0.1，将货叉升至 0.1 m。

第二段放货路线：
  12：起点，0x256=0
  13：途中点，0x256=1
   8：途中点，0x256=1
  11：途中点，0x256=1
  10：终点，0x256=3

  12 -> 13：直线
  13 -> 8：叉车直线圆弧混合
   8 -> 11：叉车直线圆弧混合
  11 -> 10：直线
  到达 10 并停车后，单独写 0x48=0.0，将货叉降至 0 m。

第三段返回路线：
  10：起点，0x256=0
  11：途中点，0x256=1
   8：途中点，0x256=1
   9：终点，0x256=3

  10 -> 11：直线
  11 -> 8：叉车直线圆弧混合
   8 -> 9：叉车直线圆弧混合
  到达 9 并停车，等待后续第二个货架取货任务。

激光防撞：
  本脚本不读写 0x162，也不调用其他激光屏蔽接口。
  13 <-> 12 和 11 -> 10 的激光屏蔽由已上传的调度工程配置处理。
  路线中必须使用真实地图点位 ID 14、13、12、8、11、10、9。

运行：
  python3 agv_single_pickup_drop_return_to_point9.py \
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
POINT_13 = (3.99999, 1.93704, 3.12771)
POINT_12 = (4.974, 1.949, -3.096)
POINT_8 = (1.61749,1.38071,1.25947)
POINT_11 = (3.03663, -1.83334, 3.146)
POINT_10 = (10.828, -1.799, 3.146)
POINT_9 = (3.12852,2.91808,-3.124)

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


def build_pickup_route():
    """生成第一段 14 -> 13 -> 12 取货路线。"""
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


def build_drop_route():
    """生成第二段 12 -> 13 -> 8 -> 11 -> 10 放货路线。"""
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


def build_return_route():
    """生成第三段 10 -> 11 -> 8 -> 9 返回路线。"""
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


def main():
    parser = argparse.ArgumentParser(
        description=(
            "正式单货物取放：14->13->12升叉"
            "->13->8->11->10降叉"
            "->11->8->9返回第二取货预备点"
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
            "完整任务：14->13->12，升叉0.1 m，"
            "12->13->8->11->10，降叉到0 m，"
            "再经10->11->8->9返回第二取货预备点。"
        )
        print("激光状态由调度工程处理，代码不做任何设置。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认完整路线无人无障碍、12点可以取货、10点可以放货，"
            "并确认10->11->8->9返回路线安全，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        # 第一段：14 -> 13 -> 12。
        start_route(
            ws,
            build_pickup_route(),
            "第一段取货路线 14->13->12",
        )
        route_started = True

        wait_until_stopped_at(
            ws,
            POINT_12,
            "取货点12",
            PICKUP_ROUTE_TIMEOUT,
        )

        # 到达12并停车后，独立升叉至0.1 m。
        set_fork_height(ws, FORK_UP_HEIGHT, "升叉")
        wait_for_fork(ws, args.fork_wait, "升叉")

        # 第二段：12 -> 13 -> 8 -> 11 -> 10。
        start_route(
            ws,
            build_drop_route(),
            "第二段放货路线 12->13->8->11->10",
        )

        wait_until_stopped_at(
            ws,
            POINT_10,
            "放货点10",
            DROP_ROUTE_TIMEOUT,
        )

        # 到达10并停车后，独立降叉至0 m。
        set_fork_height(ws, FORK_DOWN_HEIGHT, "降叉")
        wait_for_fork(ws, args.fork_wait, "降叉")

        # 第三段：10 -> 11 -> 8 -> 9。
        start_route(
            ws,
            build_return_route(),
            "第三段返回路线 10->11->8->9",
        )

        wait_until_stopped_at(
            ws,
            POINT_9,
            "第二取货预备点9",
            RETURN_ROUTE_TIMEOUT,
        )

        completed = True
        print(
            "\n任务完成：已在12点升叉取货，"
            "在10点降叉放货，并返回第二取货预备点9。"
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
