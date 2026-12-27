#!/usr/bin/env python3
"""AGV堆垛对齐试验：9 -> 4取货 -> 9 -> 17，到17后保持最高货叉。

任务流程：
  1. 确认车辆停在9点附近。
  2. 9 -> 4直线行驶，到4点停车取货。
  3. 独立写入0x48=1.5147347 m，命令货叉升至已测最高位置。
  4. 不使用0x48回读值自动放行。操作员现场确认货叉已经到顶并稳定，
     输入MAX后，才允许车辆继续运动。
  5. 4 -> 9直线退回，到9点停车。
  6. 9 -> 17直线行驶，到17点停车。
  7. 不发送降叉命令，货叉保持1.5147347 m，等待人工观察对齐情况。

说明：
  - 本脚本不读写0x162，取货区域的激光策略仍由调度工程处理。
  - 三段路线分别下发，确保车辆确实在9点停车后再前往17点。
  - 0x48可能只是目标值寄存器，因此不能仅凭回读到1.5147347就认定
    货叉已经实际升到最高。本脚本采用现场人工确认作为放行条件。
  - 到17点后，无论正常结束还是程序关闭，都不会自动下降货叉。

运行示例：
  python3 agv_stack_test_9_4_9_17_max_lift.py \
      --url ws://192.168.31.7:6060

首次执行必须低速，清空路线及高位货架周边人员，并由现场人员手持急停。
高位载货行驶存在倾覆、碰撞和货物坠落风险，只能用于受控现场试验。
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


# 地图点位：(X, Y, T)。保持与已成功运行的六货架脚本一致。
POINT_9 = (2.469755172729492, 2.906484842300415, -3.124000072479248)
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)
POINT_17 = (6.3227858543396, 2.9742770195007324, -3.124000072479248)

# 货叉目标高度。
FORK_DOWN_HEIGHT = 0.0
FORK_MAX_HEIGHT = 1.5147347

# TABLE路线参数。
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
POINT_START = 0
POINT_END = 3

# 安全与等待参数。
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
    """返回当前(x, y, theta)。"""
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


def validate_start_at_9(status):
    """只允许车辆从9点附近、正确朝向开始。"""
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


def node_writes(node_id, pose, point_type, index, fork_height):
    """生成一个直线路线节点；节点本身不触发升降叉动作。"""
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
        {"address": "253", "len": 1, "type": "int8", "data": [ROUTE_STRAIGHT]},
        {"address": "290", "len": 16, "type": "string", "data": [""]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def build_two_point_route(start_id, start_pose, end_id, end_pose, fork_height):
    """生成一段起点到终点的直线路线。"""
    writes = []
    writes += node_writes(start_id, start_pose, POINT_START, 0, fork_height)
    writes += node_writes(end_id, end_pose, POINT_END, 1, fork_height)
    return writes


def build_9_to_4_route():
    return build_two_point_route(9, POINT_9, 4, POINT_4, FORK_DOWN_HEIGHT)


def build_4_to_9_route():
    return build_two_point_route(4, POINT_4, 9, POINT_9, FORK_MAX_HEIGHT)


def build_9_to_17_route():
    return build_two_point_route(9, POINT_9, 17, POINT_17, FORK_MAX_HEIGHT)


def start_route(ws, route_writes, route_name):
    """写入并启动一段直接路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("本脚本不会写入0x162。")

    table_set(ws, route_writes)
    table_set(
        ws,
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    )
    print("%s已启动。" % route_name)


def wait_until_stopped_at(ws, goal, goal_name, timeout=ROUTE_TIMEOUT):
    """等待到达目标并停车，同时检测接近目标后反向离开的异常。"""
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
            raise RuntimeError("车辆接近%s后又反向离开，停止后续任务。" % goal_name)

    raise TimeoutError("%d秒内未在%s停车。" % (timeout, goal_name))


def execute_route(ws, route_writes, route_name, goal, goal_name):
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(ws, goal, goal_name)


def set_fork_height(ws, target_height, action_name):
    """通过独立0x48写入控制货叉高度。"""
    writes = [
        {
            "address": "48",
            "len": 4,
            "type": "float",
            "cmd": "write",
            "data": [target_height],
        }
    ]

    print("\n车辆已停车，发送%s命令：0x48=%.7f m。" % (action_name, target_height))
    table_set(ws, writes)


def require_max_lift_confirmation(ws):
    """等待操作员确认货叉实际到顶；没有确认就绝不继续行驶。"""
    print("\n" + "=" * 68)
    print("最高升叉命令已发送。")
    print("请现场观察货叉持续上升，确认以下条件全部满足：")
    print("  1. 货叉已经实际停止上升并到达最高位置；")
    print("  2. 货架已完全离地、没有卡住、倾斜或明显晃动；")
    print("  3. 4→9→17沿途及上方空间无人、无障碍；")
    print("  4. 现场人员手持急停。")
    print("注意：这里只相信人工观察，不把0x48目标值回读当作实际到位。")
    print("=" * 68)

    while True:
        answer = input(
            "确认货叉已经实际升到最高并稳定后，输入大写MAX继续；"
            "输入其他内容将继续保持停车：\n"
        ).strip()

        status = get_status(ws)
        check_hard_safety(status)

        if not movement_stopped(status):
            raise RuntimeError("确认升叉时检测到底盘仍在运动，禁止继续。")

        if answer == "MAX":
            print("已收到最高位人工确认，允许执行4→9。")
            return

        print("未输入MAX，车辆继续停在4点，不启动带货路线。")


def clear_task(ws):
    """异常或取消时清除底盘路线任务；不会发送降叉命令。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask停止/清除底盘任务；未发送任何降叉命令。")


def print_dry_run():
    """只打印计划，不连接AGV。"""
    print("DRY RUN：不会连接或控制AGV。")
    print("9点 :", POINT_9)
    print("4点 :", POINT_4)
    print("17点:", POINT_17)
    print("最高货叉高度：%.7f m" % FORK_MAX_HEIGHT)
    print("阶段1：9→4，直线，货叉高度参数0.0 m")
    print("阶段2：4点独立写入0x48=1.5147347 m，等待人工输入MAX")
    print("阶段3：4→9，直线，保持1.5147347 m")
    print("阶段4：9→17，直线，保持1.5147347 m")
    print("结束：停在17点，不降叉、不返回。")


def main():
    parser = argparse.ArgumentParser(
        description="堆垛对齐试验：9→4取货，最高升叉，4→9→17后保持货叉"
    )
    parser.add_argument(
        "--url",
        help="AGV WebSocket地址，例如ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只检查并打印任务计划，不连接AGV",
    )
    args = parser.parse_args()

    if args.dry_run:
        print_dry_run()
        return 0

    if not args.url:
        parser.error("实车运行必须提供--url；建议先执行--dry-run。")

    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先安装：pip3 install websocket-client")

    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    route_started = False
    completed = False
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print("当前坐标：x=%.3f, y=%.3f, t=%.3f" % pose)
        print("任务：9→4取货→最高升叉→9→17，到17后保持高位，不降叉。")
        print("警告：这是高位载货移动试验，不得使用高速参数。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start_at_9(status)

        input(
            "\n确认4点货架可取、4→9→17及上方空间完全无障碍，"
            "确认17点只观察不落叉，并由现场人员手持急停后，"
            "按回车启动；Ctrl+C取消：\n"
        )

        route_started = True

        # 第1段：9→4空载取货。
        execute_route(
            ws,
            build_9_to_4_route(),
            "第1/3段：9→4直线取货",
            POINT_4,
            "取货点4",
        )

        # 在4点停车后升至最高。没有人工MAX确认，绝不下发后续路线。
        set_fork_height(ws, FORK_MAX_HEIGHT, "最高升叉")
        require_max_lift_confirmation(ws)

        # 第2段：4→9直线退回，并在9点实际停车。
        execute_route(
            ws,
            build_4_to_9_route(),
            "第2/3段：4→9高位带货直线退回",
            POINT_9,
            "校正点9",
        )

        # 第3段：从已停车的9点重新发往17点。
        execute_route(
            ws,
            build_9_to_17_route(),
            "第3/3段：9→17高位带货直线对齐",
            POINT_17,
            "堆垛观察点17",
        )

        completed = True
        print("\n" + "=" * 68)
        print("任务完成：AGV已到达17点并停车。")
        print("货叉目标仍保持在最高位置1.5147347 m。")
        print("本程序没有发送降叉命令，也不会自动返回。")
        print("请人工观察货架对齐情况；确认安全后再使用手动方式下降货叉。")
        print("=" * 68)

    except KeyboardInterrupt:
        exit_code = 130
        print("\n用户取消任务。")
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as clear_error:
                print("发送clearTask失败：%s" % clear_error)
        print("注意：程序取消不会自动下降货叉。")

    except Exception as error:
        exit_code = 1
        print("\n任务异常：%s" % error)
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as clear_error:
                print("发送clearTask失败：%s" % clear_error)
        print("注意：异常处理只清除底盘任务，不会自动下降货叉。")

    finally:
        ws.close()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
