#!/usr/bin/env python3
"""固定点高位码垛对齐试验：9 -> 4 -> 9 -> 17。

执行流程：
  1. 从9点直线进入4点，货叉保持0 m。
  2. 到4点停车后，独立写0x48=1.5147347，将货叉升到实测最高位置。
  3. 持续读取0x48，确认高度反馈接近目标值。
  4. 从4点直线退回9点并停车，利用9点位姿重新校正。
  5. 再从9点直线进入17点并停车。
  6. 到17点后不发送降叉命令，等待现场人员观察和手动操作。

注意：
  货架高度为1.49 m，货叉最高反馈为1.5147347 m，名义高度差只有
  0.0247347 m（约2.47 cm）。货叉高度不等于被搬货架最低面的实际高度，
  首次测试必须低速、空载或使用安全试验件，并从侧面确认真实净空。

激光防撞：
  本脚本不读写0x162，相关直线路段的屏蔽由已上传的调度工程处理。

运行：
  python3 agv_stacking_alignment_test_9_4_9_17.py --url ws://192.168.31.7:6060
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


# 地图点位：(X, Y, T)，沿用已经跑通的六货架工程坐标。
POINT_9 = (2.469755172729492, 2.906484842300415, -3.124000072479248)
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)
POINT_17 = (6.3227858543396, 2.9742770195007324, -3.124000072479248)

# 货叉与货架参数（单位：m）。
FORK_DOWN_HEIGHT = 0.0
FORK_MAX_HEIGHT = 1.5147347
SHELF_HEIGHT = 1.49
NOMINAL_CLEARANCE = FORK_MAX_HEIGHT - SHELF_HEIGHT

# 高度反馈判定。
FORK_HEIGHT_TOLERANCE = 0.005
MINIMUM_LIFT_WAIT = 8.0
FORK_LIFT_TIMEOUT = 120.0

# TABLE路线参数。
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
POINT_START = 0
POINT_END = 3

# 运行参数。
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30
TABLE_TIMEOUT = 8
ROUTE_TIMEOUT = 180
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
    """发送一组TABLE写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def receive_table_read(ws, timeout=TABLE_TIMEOUT):
    """等待TABLE读取结果并返回data列表。"""
    deadline = time.time() + timeout

    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        print("收到:", json.dumps(reply, ensure_ascii=False))

        if reply.get("cmd") == "table_reads_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE读取失败：%s" % reply)
            return reply.get("data", [])

        if reply.get("type") == "table_get_result":
            if reply.get("status") != 0:
                raise RuntimeError("TABLE读取失败：%s" % reply)
            return reply.get("data", [])

    raise TimeoutError("等待TABLE读取响应超时")


def table_get(ws, reads):
    """发送一组TABLE读取请求。"""
    command = {"cmd": "table", "command": "get", "reads": reads}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    return receive_table_read(ws)


def read_fork_height(ws):
    """读取0x48货叉高度反馈。"""
    data = table_get(
        ws,
        [
            {
                "address": "48",
                "len": 4,
                "type": "float",
                "cmd": "read",
            }
        ],
    )

    for item in data:
        if str(item.get("address")).lower() == "48":
            values = item.get("value", [])
            if not values:
                break
            return float(values[0])

    raise RuntimeError("0x48读取结果中没有有效高度：%s" % data)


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
    """检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """判断底盘是否停止。"""
    return status.get("movement") in (0, False, "0", None)


def validate_start(status):
    """确认小车停在9点附近。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_9)
    heading_error = angle_error(pose[2], POINT_9[2])

    print(
        "当前位置距9点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在9点 %.2f m范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与9点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def node_writes(node_id, pose, point_type, index, route_fork_height):
    """生成一个直线路线节点，路线节点本身不执行货叉动作。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [pose[0], pose[1], pose[2], route_fork_height],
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


def build_straight_route(start_id, start_pose, goal_id, goal_pose, fork_height):
    """生成一段两点直线路线。"""
    writes = []
    writes += node_writes(start_id, start_pose, POINT_START, 0, fork_height)
    writes += node_writes(goal_id, goal_pose, POINT_END, 1, fork_height)
    return writes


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


def wait_until_stopped_at(ws, goal, goal_name, timeout=ROUTE_TIMEOUT):
    """等待车辆到达目标并停车。"""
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


def execute_straight_route(
    ws,
    start_id,
    start_pose,
    goal_id,
    goal_pose,
    fork_height,
    route_name,
):
    """执行一段两点直线路线并等待停车。"""
    route_writes = build_straight_route(
        start_id,
        start_pose,
        goal_id,
        goal_pose,
        fork_height,
    )
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(ws, goal_pose, "%d点" % goal_id)


def set_fork_height(ws, target_height):
    """通过独立的0x48写入货叉目标高度。"""
    writes = [
        {
            "address": "48",
            "len": 4,
            "type": "float",
            "cmd": "write",
            "data": [target_height],
        }
    ]
    print("\n发送高位升叉命令：0x48=%.7f。" % target_height)
    table_set(ws, writes)


def wait_for_fork_max(ws):
    """读取0x48，等待货叉达到最高目标附近，并至少等待8秒。"""
    started_at = time.time()
    deadline = started_at + FORK_LIFT_TIMEOUT

    while time.time() < deadline:
        status = get_status(ws)
        check_hard_safety(status)
        height = read_fork_height(ws)
        elapsed = time.time() - started_at

        print(
            "货叉反馈=%.7f m；目标=%.7f m；已等待=%.1f s。"
            % (height, FORK_MAX_HEIGHT, elapsed)
        )

        height_reached = height >= FORK_MAX_HEIGHT - FORK_HEIGHT_TOLERANCE
        minimum_wait_done = elapsed >= MINIMUM_LIFT_WAIT
        if height_reached and minimum_wait_done:
            print("货叉高度反馈已达到最高目标附近。")
            return height

        time.sleep(STATUS_INTERVAL)

    raise TimeoutError(
        "%.0f秒内货叉高度未达到 %.7f±%.3f m。"
        % (FORK_LIFT_TIMEOUT, FORK_MAX_HEIGHT, FORK_HEIGHT_TOLERANCE)
    )


def verify_fork_still_high(ws, location_name):
    """在9点和17点停车后重新确认货叉没有明显下降。"""
    height = read_fork_height(ws)
    print("%s货叉反馈高度：%.7f m。" % (location_name, height))
    if height < FORK_MAX_HEIGHT - FORK_HEIGHT_TOLERANCE:
        raise RuntimeError(
            "%s货叉高度低于要求：%.7f m。" % (location_name, height)
        )
    return height


def clear_task(ws):
    """异常或取消时清除当前路线，不自动降低货叉。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask；货叉不会自动下降。")


def main():
    parser = argparse.ArgumentParser(
        description=(
            "高位码垛对齐试验：9->4取货，升至1.5147347 m，"
            "4->9停车校正，再9->17停车且不降叉"
        )
    )
    parser.add_argument(
        "--url",
        required=True,
        help="例如 ws://192.168.31.7:6060",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装websocket-client。")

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
        print("试验路线：9->4，升到最高，4->9停车，再9->17停车。")
        print("到17点后程序不会发送任何降叉命令。")
        print(
            "货架高度=%.3f m；货叉最高反馈=%.7f m；名义高度差=%.4f m（%.2f cm）。"
            % (
                SHELF_HEIGHT,
                FORK_MAX_HEIGHT,
                NOMINAL_CLEARANCE,
                NOMINAL_CLEARANCE * 100.0,
            )
        )
        print("激光状态由调度工程处理，代码不写入0x162。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n确认9->4、4->9、9->17三段直线路线无人无障碍，"
            "确认17点处有人员从侧面观察真实净空，"
            "确认货叉高位移动已设置最低测试速度，"
            "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
        )

        # 第一段：9 -> 4，低位直线取货。
        route_started = True
        execute_straight_route(
            ws,
            9,
            POINT_9,
            4,
            POINT_4,
            FORK_DOWN_HEIGHT,
            "第1/3段：9->4直线取货",
        )

        # 到4点停车后，独立升到实测最高高度并读取反馈确认。
        set_fork_height(ws, FORK_MAX_HEIGHT)
        wait_for_fork_max(ws)

        # 第二段：4 -> 9，保持最高高度，退回9点并停车校正。
        execute_straight_route(
            ws,
            4,
            POINT_4,
            9,
            POINT_9,
            FORK_MAX_HEIGHT,
            "第2/3段：4->9高位直线退出并校正",
        )
        verify_fork_still_high(ws, "9点")

        # 第三段：9 -> 17，保持最高高度直线进入，停车后不降叉。
        execute_straight_route(
            ws,
            9,
            POINT_9,
            17,
            POINT_17,
            FORK_MAX_HEIGHT,
            "第3/3段：9->17高位直线对齐",
        )
        final_height = verify_fork_still_high(ws, "17点")

        completed = True
        print(
            "\n试验完成：AGV已停在17点，货叉反馈高度为%.7f m。"
            % final_height
        )
        print("程序没有发送降叉命令，请由现场人员观察后手动降叉。")

    except KeyboardInterrupt:
        print("\n用户取消任务；程序不会自动降低货叉。")
    except Exception as exc:
        print("任务中止：%s" % exc)
        print("注意：货叉可能仍处于高位，请现场确认。")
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
