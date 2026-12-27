#!/usr/bin/env python3
"""TABLE 最小取货测试：14 -> 13 -> 12，到达 12 后升叉 0.1 m。

路线：
  14：起点，0x256=0
  13：途中点，0x256=1
  12：终点，0x256=3

14 -> 13 和 13 -> 12 均使用直线。

激光防撞说明：
  本脚本不读写 0x162，也不调用其他激光屏蔽接口。
  13 -> 12 的激光屏蔽完全依赖已经上传到 AGV 的调度工程配置。

货叉说明：
  路线运行期间不执行升降叉动作。
  确认车辆到达 12 点并停车后，单独向 TABLE 地址 0x48 写入 0.1，
  将货叉升至 0.1 m。

运行：
  python3 agv_14_to_12_pickup_test.py \
      --url ws://192.168.31.7:6060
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


POINT_14 = (0.219598, 2.21161, 3.11356)
POINT_13 = (3.99999, 1.93704, 3.12771)
POINT_12 = (4.974, 1.949, -3.096)

FORK_HEIGHT_DURING_ROUTE = 0.0
FORK_TARGET_HEIGHT = 0.1

ACTION_NONE = 6
ROUTE_STRAIGHT = 0

POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30

TABLE_TIMEOUT = 8
ROUTE_TIMEOUT = 180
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
    """计算两个点之间的平面距离。"""
    return math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1])


def normalize_angle(angle):
    """将弧度角归一化到 [-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_error(angle_a, angle_b):
    """计算两个角度的最小绝对差。"""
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


def validate_start(status):
    """确认小车在 14 点附近，避免从错误位置启动固定路线。"""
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


def node_writes(
    node_id,
    pose,
    point_type,
    index,
):
    """生成一个路线节点，明确写入起点/途中点/终点属性。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [
                pose[0],
                pose[1],
                pose[2],
                FORK_HEIGHT_DURING_ROUTE,
            ],
        },
        {
            "address": "257",
            "len": 1,
            "type": "int8",
            "data": [ACTION_NONE],
        },
        {
            "address": "256",
            "len": 1,
            "type": "int8",
            "data": [point_type],
        },
        {
            "address": "253",
            "len": 1,
            "type": "int8",
            "data": [ROUTE_STRAIGHT],
        },
        {
            "address": "290",
            "len": 16,
            "type": "string",
            "data": [""],
        },
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def build_route_writes():
    """生成 14 -> 13 -> 12 的完整路线。"""
    writes = []
    writes += node_writes(14, POINT_14, POINT_START, 0)
    writes += node_writes(13, POINT_13, POINT_MIDDLE, 1)
    writes += node_writes(12, POINT_12, POINT_END, 2)
    return writes


def start_route(ws):
    """写入并启动直接路线；本函数不设置激光状态。"""
    writes = build_route_writes()

    print("\n准备下发路线：14 -> 13 -> 12。")
    print("0x256 节点属性：14=0，13=1，12=3。")
    print("本脚本不会写入 0x162。")

    table_set(ws, writes)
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
    print("路线已启动。")


def wait_until_stopped_at_12(ws):
    """等待到达 12，并检测接近目标后又反向离开的异常。"""
    deadline = time.time() + ROUTE_TIMEOUT
    closest_distance = float("inf")
    entered_goal_area = False

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        check_hard_safety(status)

        pose = current_pose(status)
        remain = distance_between(pose, POINT_12)
        closest_distance = min(closest_distance, remain)

        if remain <= GOAL_TOLERANCE:
            entered_goal_area = True

        print(
            "x=%.3f, y=%.3f, t=%.3f；距12点=%.3f m；"
            "movement=%s；errorcode=%s"
            % (
                pose[0],
                pose[1],
                pose[2],
                remain,
                status.get("movement"),
                status.get("errorcode"),
            )
        )

        if remain <= GOAL_TOLERANCE and movement_stopped(status):
            print("车辆已到达 12 点并停车。")
            return

        if (
            entered_goal_area
            and remain > closest_distance + RETREAT_ABORT_DISTANCE
        ):
            raise RuntimeError(
                "车辆接近 12 点后又反向离开，已停止继续等待。"
            )

    raise TimeoutError("%d 秒内未在 12 点停车。" % ROUTE_TIMEOUT)


def raise_fork_to_01(ws):
    """使用用户提供的 0x48 命令，把货叉升至 0.1 m。"""
    writes = [
        {
            "address": "48",
            "len": 4,
            "type": "float",
            "cmd": "write",
            "data": [FORK_TARGET_HEIGHT],
        }
    ]

    print("\n车辆已在 12 点停车，发送独立升叉命令：0x48=0.1。")
    table_set(ws, writes)


def wait_for_fork(seconds):
    """固定等待货叉完成上升。"""
    print("升叉命令已发送，等待 %.1f 秒。" % seconds)
    deadline = time.time() + seconds

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        print("\r升叉等待剩余 %d 秒" % remaining, end="", flush=True)
        time.sleep(min(0.5, max(0.05, deadline - time.time())))

    print("\n升叉等待结束。")


def clear_task(ws):
    """异常或取消时清除当前路线。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送 clearTask。")


def main():
    parser = argparse.ArgumentParser(
        description="TABLE 最小取货测试：14->13->12，停车后0x48升叉"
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
        help="发送0x48=0.1后等待的秒数，默认8秒",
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
        print("测试任务：14 -> 13 -> 12，停车后货叉升至0.1 m。")
        print("激光状态由调度工程处理，代码不做任何设置。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认14到12路线无人无障碍、12点可以取货，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        start_route(ws)
        route_started = True

        wait_until_stopped_at_12(ws)
        raise_fork_to_01(ws)
        wait_for_fork(args.fork_wait)

        completed = True
        print("\n测试完成：车辆已停在12点，货叉目标高度已写为0.1 m。")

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
