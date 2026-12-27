#!/usr/bin/env python3
"""通过 WebSocket 读写 TABLE，完成单个货物的取货和放货。

现场点位（2026-07-29 重新确认）：
  14：任务起点
  12：取货点
  13：取货预备点
   8：圆弧过渡点
  11：放货预备点
  10：放货点

执行流程：
  1. 从 14 沿直线到达取货预备点 13；
     保持激光防撞开启。
  2. 从 13 沿直线进入取货点 12；
     屏蔽激光，到达 12 后静止升叉。
  3. 从 12 沿直线退回 13；
     保持激光屏蔽。
  4. 从 13 经 8 到达 11；
     两段均使用叉车直线圆弧混合，恢复激光防撞。
  5. 从 11 沿直线进入 10；
     屏蔽激光，到达 10 后静止降叉。

说明：
  - 0x260.data = [X, Y, T, 货叉目标高度(m)]
  - 0x253：0=直线，2=叉车直线圆弧混合
  - 0x257：2=执行静止动作，6=无动作
  - 0x162：1=屏蔽激光防撞，0=恢复激光防撞
  - 0x250：1=启动直接下发路线

运行示例：
  python3 agv_single_pickup_drop_table.py \
      --url ws://192.168.31.7:6060

重要：
  第一次运行必须空载、低速测试，并由现场人员手持急停。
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


# ---------------------------------------------------------------------------
# 地图点位：(X, Y, T)，X/Y 单位为米，T 单位为弧度
# ---------------------------------------------------------------------------

DROP_POINT_10 = (10.828, -1.769, 3.126)
DROP_READY_11 = (3.92829, -1.66141, 3.126)
PICKUP_POINT_12 = (4.974, 1.949, -3.096)
PICKUP_READY_13 = (3.99999, 1.93704, 3.12771)
START_POINT_14 = (0.219598, 2.21161, 3.11356)
TRANSITION_POINT_8 = (2.77453, 1.65884, 1.25947)


# ---------------------------------------------------------------------------
# 货叉高度与运行参数
# ---------------------------------------------------------------------------

FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.1

GOAL_TOLERANCE = 0.15
ROUTE_TIMEOUT = 300

# 当前车必须停在 14 点附近，才允许启动固定路线。
START_POSITION_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)

# getAgvStatus 暂未提供可靠的货叉实时高度，本脚本在静止动作后固定等待。
DEFAULT_FORK_ACTION_WAIT = 8.0

TABLE_WRITE_TIMEOUT = 8
STATUS_TIMEOUT = 5
STATUS_POLL_INTERVAL = 0.5


# ---------------------------------------------------------------------------
# TABLE 常量
# ---------------------------------------------------------------------------

ACTION_EXECUTE = 2
ACTION_NONE = 6

ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2

# 当前协议中 0x256 已弃用，统一写 0。
POINT_ATTRIBUTE = 0

LASER_BLOCK = 1
LASER_RESTORE = 0


def receive_table_write(ws, timeout=TABLE_WRITE_TIMEOUT):
    """等待控制器确认 TABLE 写入成功。"""
    deadline = time.time() + timeout

    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        print("收到:", json.dumps(reply, ensure_ascii=False))

        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE 写入失败：%s" % reply)
            return

        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError("TABLE 写入失败：%s" % reply)
            return

    raise TimeoutError("等待 TABLE 写入响应超时")


def table_set(ws, writes):
    """向控制器发送一组 TABLE 写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def single_write(address, length, data_type, data):
    """生成单个 TABLE 地址的写入数据。"""
    return [
        {
            "address": address,
            "len": length,
            "type": data_type,
            "data": [data],
        }
    ]


def get_status(ws, timeout=STATUS_TIMEOUT):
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


def status_flag(status, *names):
    """兼容不同版本状态字段的大小写。"""
    for name in names:
        if name in status:
            return bool(status.get(name))
    return False


def check_hard_safety(status):
    """无论是否屏蔽激光，都必须检查的硬安全状态。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def check_motion_safety(status, laser_blocked):
    """运行中检查安全状态；未屏蔽时同时检查激光防撞。"""
    check_hard_safety(status)

    if not laser_blocked and status_flag(
        status, "collisionwarning", "collisionWarning"
    ):
        raise RuntimeError("未屏蔽路段检测到激光防撞触发。")


def current_pose(status):
    """从状态中读取当前地图坐标。"""
    pos = status["pos"]
    return (
        float(pos["x"]),
        float(pos["y"]),
        float(pos["theta"]),
    )


def distance_to(status, point):
    """计算车辆当前位置到目标点的平面距离。"""
    pose = current_pose(status)
    return math.hypot(pose[0] - point[0], pose[1] - point[1])


def movement_stopped(status):
    """判断底盘是否已经停止。"""
    movement = status.get("movement")
    return movement in (0, False, "0", None)


def normalize_angle(angle):
    """把角度归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_difference(angle_a, angle_b):
    """计算两个弧度角之间的最小绝对差值。"""
    return abs(normalize_angle(angle_a - angle_b))


def validate_initial_pose(pose):
    """确认当前车辆确实停在任务起点 14 附近。"""
    position_error = math.hypot(
        pose[0] - START_POINT_14[0],
        pose[1] - START_POINT_14[1],
    )
    heading_error = angle_difference(pose[2], START_POINT_14[2])

    print(
        "当前点距任务起点 14 为 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_POSITION_TOLERANCE:
        raise RuntimeError(
            "当前位置距离 14 点 %.3f m，超过 %.2f m 启动范围，禁止执行。"
            % (position_error, START_POSITION_TOLERANCE)
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前车体朝向与 14 点朝向相差 %.1f°，禁止启动固定路线。"
            % math.degrees(heading_error)
        )


def node_writes(
    node_id,
    coordinate,
    height,
    action_type,
    route_type,
    index,
    action_command="",
):
    """生成一个直接路线节点的 TABLE 写入数据。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [
                coordinate[0],
                coordinate[1],
                coordinate[2],
                height,
            ],
        },
        {
            "address": "257",
            "len": 1,
            "type": "int8",
            "data": [action_type],
        },
        {
            "address": "256",
            "len": 1,
            "type": "int8",
            "data": [POINT_ATTRIBUTE],
        },
        {
            "address": "253",
            "len": 1,
            "type": "int8",
            "data": [route_type],
        },
        {
            "address": "290",
            "len": 16,
            "type": "string",
            "data": [action_command],
        },
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def set_laser_block(ws, enabled):
    """通过 0x162 屏蔽或恢复激光防撞。"""
    value = LASER_BLOCK if enabled else LASER_RESTORE
    table_set(ws, single_write("162", 1, "int8", value))
    print("激光防撞状态：%s。" % ("已屏蔽" if enabled else "已恢复"))


def send_route(ws, nodes, route_name, laser_blocked):
    """写入并启动一段路线，同时设置该段要求的激光状态。"""
    writes = []
    for index, node in enumerate(nodes):
        writes += node_writes(
            node_id=node["id"],
            coordinate=node["pose"],
            height=node["height"],
            action_type=node["action"],
            route_type=node["route_type"],
            index=index,
            action_command=node.get("event", ""),
        )

    print("\n准备发送：%s，共 %d 个节点。" % (route_name, len(nodes)))
    table_set(ws, writes)

    # 先在车辆运动前设定激光状态。
    set_laser_block(ws, laser_blocked)

    # 启动直接下发路线。
    table_set(ws, single_write("250", 1, "int8", 1))

    # 0x250 启动路线后，控制器可能按点位逻辑重新计算 0x162；
    # 再写一次用于保持本段要求的状态。真实点位 ID 仍必须与地图工程一致。
    set_laser_block(ws, laser_blocked)
    print("%s已启动。" % route_name)


def wait_until_stopped_at(
    ws,
    goal,
    goal_name,
    timeout,
    laser_blocked,
):
    """等待车辆到达目标点并停止。"""
    deadline = time.time() + timeout

    while time.time() < deadline:
        time.sleep(STATUS_POLL_INTERVAL)
        status = get_status(ws)
        check_motion_safety(status, laser_blocked)

        pose = current_pose(status)
        remain = distance_to(status, goal)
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
            print("已到达%s并停车。" % goal_name)
            return status

    raise TimeoutError("%d 秒内未到达%s。" % (timeout, goal_name))


def wait_for_fork_action(ws, seconds, action_name):
    """在激光保持屏蔽的情况下，等待静止升降叉动作完成。"""
    print(
        "%s已触发；激光继续保持屏蔽，固定等待 %.1f 秒。"
        % (action_name, seconds)
    )
    deadline = time.time() + seconds
    last_printed = None

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_printed:
            print("%s等待剩余 %d 秒。" % (action_name, remaining))
            last_printed = remaining

        time.sleep(min(STATUS_POLL_INTERVAL, max(0.05, deadline - time.time())))
        status = get_status(ws)
        check_hard_safety(status)

    print("%s等待结束。" % action_name)


def make_node(
    node_id,
    pose,
    height,
    action=ACTION_NONE,
    route_type=ROUTE_STRAIGHT,
    event="",
):
    """使用清晰的字段名创建路线节点。"""
    return {
        "id": node_id,
        "pose": pose,
        "height": height,
        "action": action,
        "route_type": route_type,
        "event": event,
    }


def main():
    parser = argparse.ArgumentParser(
        description="TABLE 单货物自动取货放货：14->13->12->13->8->11->10"
    )
    parser.add_argument(
        "--url",
        required=True,
        help="例如 ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--fork-wait",
        type=float,
        default=DEFAULT_FORK_ACTION_WAIT,
        help="升叉或降叉触发后固定等待秒数，默认 8 秒",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError(
            "缺少 websocket-client，请先执行："
            "python3 -m pip install websocket-client"
        )

    if args.fork_wait <= 0:
        raise ValueError("--fork-wait 必须大于 0。")

    ws = websocket.create_connection(args.url, timeout=TABLE_WRITE_TIMEOUT)
    any_route_started = False
    completed = False
    laser_blocked = False
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)

        print(
            "当前坐标：x=%.3f, y=%.3f, t=%.3f"
            % (pose[0], pose[1], pose[2])
        )
        print("任务路线：14 -> 13 -> 12 -> 13 -> 8 -> 11 -> 10。")
        print("屏蔽路段：13 -> 12、12 -> 13、11 -> 10。")
        print("激光正常路段：14 -> 13、13 -> 8 -> 11。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV 未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_initial_pose(pose)
        check_motion_safety(status, laser_blocked=False)

        input(
            "\n请确认：\n"
            "1. 车辆确实停在 14 点附近；\n"
            "2. 12 点有待取货物，10 点可以放货；\n"
            "3. 路线无人无障碍，现场人员手持急停；\n"
            "确认后按回车启动，Ctrl+C 取消：\n"
        )

        # 第一段：14 -> 13。该段已经由调度软件验证为直线，
        # 保持激光防撞正常开启，货叉保持最低。
        approach_pickup_route = [
            make_node(
                14,
                START_POINT_14,
                FORK_DOWN_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
            make_node(
                13,
                PICKUP_READY_13,
                FORK_DOWN_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
        ]

        laser_blocked = False
        send_route(
            ws,
            approach_pickup_route,
            "第一段：起点 14 直线到取货预备点 13",
            laser_blocked=False,
        )
        any_route_started = True
        wait_until_stopped_at(
            ws,
            PICKUP_READY_13,
            "取货预备点 13",
            ROUTE_TIMEOUT,
            laser_blocked=False,
        )

        # 第二段：13 -> 12。到达 13 并停稳后屏蔽激光，
        # 再沿取货直线进入 12，在 12 静止升叉。
        pickup_route = [
            make_node(
                13,
                PICKUP_READY_13,
                FORK_DOWN_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
            make_node(
                12,
                PICKUP_POINT_12,
                FORK_UP_HEIGHT,
                action=ACTION_EXECUTE,
                route_type=ROUTE_STRAIGHT,
            ),
        ]

        laser_blocked = True
        send_route(
            ws,
            pickup_route,
            "第二段：取货预备点 13 直线进入取货点 12",
            laser_blocked=True,
        )
        wait_until_stopped_at(
            ws,
            PICKUP_POINT_12,
            "取货点 12",
            ROUTE_TIMEOUT,
            laser_blocked=True,
        )
        wait_for_fork_action(ws, args.fork_wait, "取货升叉")

        # 第三段：12 -> 13。货叉保持升起，直线退出取货区。
        leave_pickup_route = [
            make_node(
                12,
                PICKUP_POINT_12,
                FORK_UP_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
            make_node(
                13,
                PICKUP_READY_13,
                FORK_UP_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
        ]

        send_route(
            ws,
            leave_pickup_route,
            "第三段：取货点 12 直线退出至预备点 13",
            laser_blocked=True,
        )
        wait_until_stopped_at(
            ws,
            PICKUP_READY_13,
            "取货预备点 13",
            ROUTE_TIMEOUT,
            laser_blocked=True,
        )

        # 第四段：13 -> 8 -> 11。两段使用叉车直线圆弧混合，
        # 并恢复激光防撞。
        transfer_route = [
            make_node(
                13,
                PICKUP_READY_13,
                FORK_UP_HEIGHT,
                route_type=ROUTE_CURVE,
            ),
            make_node(
                8,
                TRANSITION_POINT_8,
                FORK_UP_HEIGHT,
                route_type=ROUTE_CURVE,
            ),
            make_node(
                11,
                DROP_READY_11,
                FORK_UP_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
        ]

        laser_blocked = False
        send_route(
            ws,
            transfer_route,
            "第四段：13 经圆弧过渡点 8 到放货预备点 11",
            laser_blocked=False,
        )
        wait_until_stopped_at(
            ws,
            DROP_READY_11,
            "放货预备点 11",
            ROUTE_TIMEOUT,
            laser_blocked=False,
        )

        # 第五段：11 -> 10。直线进入放货点，在 10 静止降叉。
        drop_route = [
            make_node(
                11,
                DROP_READY_11,
                FORK_UP_HEIGHT,
                route_type=ROUTE_STRAIGHT,
            ),
            make_node(
                10,
                DROP_POINT_10,
                FORK_DOWN_HEIGHT,
                action=ACTION_EXECUTE,
                route_type=ROUTE_STRAIGHT,
            ),
        ]

        laser_blocked = True
        send_route(
            ws,
            drop_route,
            "第五段：放货预备点 11 直线进入放货点 10",
            laser_blocked=True,
        )
        wait_until_stopped_at(
            ws,
            DROP_POINT_10,
            "放货点 10",
            ROUTE_TIMEOUT,
            laser_blocked=True,
        )
        wait_for_fork_action(ws, args.fork_wait, "放货降叉")

        # 降叉等待结束后再恢复激光，避免降货架过程中触发激光停车。
        set_laser_block(ws, False)
        laser_blocked = False

        completed = True
        print(
            "\n单个货物取放任务完成："
            "已在 12 点取货，并在 10 点放货；激光防撞已恢复。"
        )

    except KeyboardInterrupt:
        print("\n用户取消任务。")
    except Exception as exc:
        print("任务中止：%s" % exc)
        exit_code = 1
    finally:
        if any_route_started and not completed:
            try:
                ws.send(json.dumps({"cmd": "clearTask"}))
                print("异常/取消后已发送 clearTask。")
            except Exception as exc:
                print("发送 clearTask 失败：%s" % exc)

        if laser_blocked or not completed:
            try:
                set_laser_block(ws, False)
                laser_blocked = False
            except Exception as exc:
                print("警告：自动恢复激光失败，请立即人工检查：%s" % exc)

        ws.close()

    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
