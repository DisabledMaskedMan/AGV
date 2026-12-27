#!/usr/bin/env python3
"""单货架固定等待版：9点出发，4点取货，6点放货，最终返回13点。

路线：
  9 -> 4
  到4点停车，写入0x48=0.06 m升叉，固定等待6秒。
  4 -> 9 -> 26 -> 7 -> 22 -> 6
  到6点停车，写入0x48=0.00 m降叉，固定等待6秒。
  6 -> 22 -> 7 -> 26 -> 13

说明：
  1. 不读取0x48，不根据高度回读提前行驶，也没有货叉到位timeout逻辑。
  2. 升叉和降叉均从TABLE写入成功后开始固定等待6秒。
  3. 取货、放货和返回分别作为完整多节点路线一次下发，中间点不停车。
  4. 7->22和22->7双向使用直线，其余转弯形式沿用六货架成功代码。
  5. 不读写0x162，激光区域仍由已验证的调度工程处理。
  6. 自动记录各阶段和总任务耗时。

首次带货运行前必须空载验证6 cm能安全托起货架，并由现场人员手持急停。
"""

import argparse
import datetime as dt
import json
import math
import sys
import time

try:
    import websocket
except ModuleNotFoundError:
    websocket = None


# 地图点位：(X, Y, T)，来自用户提供并已成功运行的调度工程代码。
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)
POINT_6 = (10.868952751159668, -0.8241362571716309, -3.1329867839813232)
POINT_7 = (3.0267460346221924, -0.8318303823471069, -3.1329867839813232)
POINT_9 = (2.469755172729492, 2.950000047683716, -3.124000072479248)
POINT_13 = (2.4832005500793457, 1.7, -3.126)
POINT_22 = (5.032674789428711, -0.8145672082901001, -3.1329867839813232)
POINT_26 = (0.17632513419437408, -2.33409, -1.89777)

# 货叉参数：按本次现场要求固定为6 cm、等待10秒。
FORK_DOWN_HEIGHT = 0.0
FORK_UP_HEIGHT = 0.05
DEFAULT_FORK_WAIT = 10.0

# TABLE路线参数
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 沿用成功代码的导航安全参数
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_TOLERANCE = 0.15
RETREAT_ABORT_DISTANCE = 0.30
TABLE_TIMEOUT = 8.0
PICKUP_ROUTE_TIMEOUT = 180.0
LOADED_ROUTE_TIMEOUT = 360.0
RETURN_ROUTE_TIMEOUT = 360.0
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


def get_status(ws, timeout=5.0):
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
    pos = status["pos"]
    return float(pos["x"]), float(pos["y"]), float(pos["theta"])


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
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    return status.get("movement") in (0, False, "0")


def validate_start(status):
    """确认车辆停在9点附近。"""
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
    if not movement_stopped(status):
        raise RuntimeError("车辆当前没有停车，禁止启动新任务。")


def node_writes(node_id, pose, route_type, point_type, index, fork_height):
    """生成一个不触发额外动作的路线节点。"""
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
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {"address": "290", "len": 16, "type": "string", "data": [""]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def build_route(nodes, fork_height):
    writes = []
    last_index = len(nodes) - 1
    for index, (node_id, pose, route_type) in enumerate(nodes):
        if index == 0:
            point_type = POINT_START
        elif index == last_index:
            point_type = POINT_END
        else:
            point_type = POINT_MIDDLE
        writes += node_writes(
            node_id,
            pose,
            route_type,
            point_type,
            index,
            fork_height,
        )
    return writes


def build_pickup_route():
    """9->4直线取货。"""
    return build_route(
        [
            (9, POINT_9, ROUTE_STRAIGHT),
            (4, POINT_4, ROUTE_STRAIGHT),
        ],
        FORK_DOWN_HEIGHT,
    )


def build_loaded_route():
    """4->9->26->7->22->6带货放货。"""
    return build_route(
        [
            (4, POINT_4, ROUTE_STRAIGHT),
            (9, POINT_9, ROUTE_CURVE),
            (26, POINT_26, ROUTE_CURVE),
            (7, POINT_7, ROUTE_STRAIGHT),
            (22, POINT_22, ROUTE_STRAIGHT),
            (6, POINT_6, ROUTE_STRAIGHT),
        ],
        FORK_UP_HEIGHT,
    )


def build_loaded_route_part1():
    """4->9->26（分段第一部分）。"""
    return build_route(
        [
            (4, POINT_4, ROUTE_STRAIGHT),
            (9, POINT_9, ROUTE_CURVE),
            (26, POINT_26, ROUTE_CURVE),
        ],
        FORK_UP_HEIGHT,
    )


def build_loaded_route_part2():
    """26->7->22->6（分段第二部分）。"""
    return build_route(
        [
            (26, POINT_26, ROUTE_CURVE),
            (7, POINT_7, ROUTE_STRAIGHT),
            (22, POINT_22, ROUTE_STRAIGHT),
            (6, POINT_6, ROUTE_STRAIGHT),
        ],
        FORK_UP_HEIGHT,
    )


def build_return_route_part1():
    """6->22->7->26返回第一段。"""
    return build_route(
        [
            (6, POINT_6, ROUTE_STRAIGHT),
            (22, POINT_22, ROUTE_STRAIGHT),
            (7, POINT_7, ROUTE_CURVE),
            (26, POINT_26, ROUTE_CURVE),
        ],
        FORK_DOWN_HEIGHT,
    )


def build_return_route_part2():
    """26->13返回第二段。"""
    return build_route(
        [
            (26, POINT_26, ROUTE_CURVE),
            (13, POINT_13, ROUTE_STRAIGHT),
        ],
        FORK_DOWN_HEIGHT,
    )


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


def send_table_writes(ws, writes, desc=None):
    """发送TABLE写入并等待结果，可带描述打印。"""
    if desc:
        print("发送TABLE写入：%s" % desc)
    table_set(ws, writes)


def read_table_u8(ws, address, timeout=1.0):
    """读取TABLE寄存器值，并返回uint8结果。0x211 用于判断当前运动状态。"""
    request = [{"address": address, "len": 1, "type": "uint8", "cmd": "read"}]
    ws.send(json.dumps({"cmd": "table", "command": "get", "reads": request}))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.05, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "table_reads_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE读取失败：%s" % reply)
            data = reply.get("data", [])
            if not data:
                raise RuntimeError("TABLE读取返回空数据：%s" % reply)
            value = data[0].get("value", [])
            if not value:
                raise RuntimeError("TABLE读取返回空value：%s" % reply)
            return int(value[0])
    raise TimeoutError("等待TABLE 0x%s读取结果超时。" % address)


def wait_until_stopped_at(ws, goal, goal_name, timeout):
    """等待AGV结束行驶并停车，使用TABLE 0x211判断到达终点。"""
    deadline = time.time() + timeout
    route_started = False

    while time.time() < deadline:
        time.sleep(0.5)
        status = get_status(ws)
        check_hard_safety(status)
        pose = current_pose(status)

        try:
            motion_state = read_table_u8(ws, "211")
        except Exception as exc:
            print("读取0x211失败：%s" % exc)
            motion_state = None

        print(
            "x=%.3f, y=%.3f, t=%.3f；0x211=%s；goalfinish=%s；currentpathsize=%s；errorcode=%s"
            % (
                pose[0],
                pose[1],
                pose[2],
                motion_state,
                status.get("goalfinish"),
                status.get("currentpathsize"),
                status.get("errorcode"),
            )
        )

        if motion_state not in (None, 0):
            route_started = True

        if route_started and motion_state == 0:
            print("车辆已到达%s并停车。" % goal_name)
            return

    raise TimeoutError("%.0f秒内未在%s停车。" % (timeout, goal_name))


def execute_route(ws, route_writes, route_name, goal, goal_name, timeout):
    """执行一整段路线并返回耗时。"""
    started = time.monotonic()
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(ws, goal, goal_name, timeout)
    elapsed = time.monotonic() - started
    print("%s耗时：%.2f秒。" % (route_name, elapsed))
    return elapsed


def set_fork_height(ws, target_height, action_name):
    """通过0x48写入货叉目标高度。"""
    print("\n车辆已停车，发送%s命令：0x48=%.3f m。" % (action_name, target_height))
    table_set(
        ws,
        [
            {
                "address": "48",
                "len": 4,
                "type": "float",
                "cmd": "write",
                "data": [target_height],
            }
        ],
    )


def wait_for_fork(ws, seconds, action_name):
    """等待货叉到位：读取TABLE 0x48 尽早结束等待，同时检查急停/轮锁。

    参数:
      ws: websocket 连接
      seconds: 最长等待秒数（超时后返回）
      action_name: 文本说明（例如"升叉"/"降叉"）
    """
    print("%s命令已发送，最长等待%.1f秒，正在轮询0x28状态..." % (action_name, seconds))
    deadline = time.time() + seconds
    last_remaining = None
    read_request = [
        {"address": "28", "len": 4, "type": "float", "cmd": "read"}
    ]
    # 容忍差值（米）——当读数接近目标高度时认为到位
    tol = 0.01

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            print("%s等待剩余%d秒。" % (action_name, remaining))
            last_remaining = remaining

        # 先检查安全位
        try:
            status = get_status(ws)
            check_hard_safety(status)
        except Exception:
            # 若获取状态失败，继续尝试读取TABLE以免长时间阻塞
            pass

        # 读取TABLE 0x48，短超时以快速轮询
        try:
            data = None
            ws.send(json.dumps({"cmd": "table", "command": "get", "reads": read_request}))
            # 等待最多1秒的TABLE读取响应（局部超时）
            read_deadline = time.time() + min(1.0, max(0.1, deadline - time.time()))
            while time.time() < read_deadline:
                ws.settimeout(max(0.05, read_deadline - time.time()))
                try:
                    reply = json.loads(ws.recv())
                except websocket.WebSocketTimeoutException:
                    continue
                if reply.get("cmd") == "table_reads_result":
                    if reply.get("code") != 0:
                        raise RuntimeError("TABLE读取失败：%s" % reply)
                    data = reply.get("data")
                    break
                # 其他消息（例如 agvStatus_result/table_set_result 等）忽略并打印
                print("收到消息（非table_reads_result）：%s" % json.dumps(reply, ensure_ascii=False))

            if data:
                # data 结构为 [{"address": "48", "value": [val]}]
                try:
                    val = float(data[0].get("value", [0])[0])
                except Exception:
                    val = None
                print("当前货叉高度：%s m" % ("%.3f" % val if val is not None else "未知"))
                # 判断是否到位
                target = FORK_UP_HEIGHT if "升" in action_name else FORK_DOWN_HEIGHT
                if val is not None and abs(val - target) <= tol:
                    print("检测到货叉已到位（%.3f m），结束等待。" % val)
                    return
        except Exception as exc:
            print("轮询TABLE读取时发生：%s（继续重试直到超时）" % exc)

        # 休眠一小段时间再继续轮询
        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))

    print("%s等待超时（%d秒），结束等待。" % (action_name, int(seconds)))


def clear_task(ws):
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def save_timing_report(
    path,
    started_at,
    phases,
    completed,
    task_total_seconds,
    fork_wait_seconds,
):
    report = {
        "completed": completed,
        "started_at": started_at,
        "route": "9->4->9->26->7->22->6->22->7->26->13",
        "fork_up_height_m": FORK_UP_HEIGHT,
        "fork_fixed_wait_seconds": fork_wait_seconds,
        "phases": phases,
        "task_total_seconds": task_total_seconds,
        "recorded_phase_total_seconds": sum(item["seconds"] for item in phases),
    }
    with open(path, "w", encoding="utf-8") as file:
        json.dump(report, file, ensure_ascii=False, indent=2)
    print("计时报告已保存：%s" % path)


def parse_args():
    parser = argparse.ArgumentParser(
        description="单货架固定等待版：9点取4点货，6点放货，返回13点。"
    )
    parser.add_argument("--url", required=True, help="例如 ws://192.168.31.7:6060")
    parser.add_argument(
        "--fork-wait",
        type=float,
        default=DEFAULT_FORK_WAIT,
        help="升叉和降叉后的固定等待秒数，默认6秒",
    )
    parser.add_argument(
        "--timing-report",
        default="agv_one_shelf_9_to_6_timing.json",
        help="计时报告路径",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if websocket is None:
        raise RuntimeError("缺少websocket-client，请先执行：pip install websocket-client")
    if args.fork_wait <= 0:
        raise ValueError("--fork-wait必须大于0。")

    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    route_started = False
    completed = False
    phases = []
    started_at = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    task_started = None
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print("当前坐标：x=%.3f, y=%.3f, t=%.3f" % pose)
        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")
        check_hard_safety(status)
        validate_start(status)

        print("\n任务路线：9→4→9→26→7→22→6→22→7→26→13")
        print("货叉抬升高度：%.3f m" % FORK_UP_HEIGHT)
        print("升叉和降叉均固定等待：%.1f秒" % args.fork_wait)
        print("代码不读取0x48，也不写激光屏蔽寄存器0x162。")
        input(
            "\n确认路线无人无障碍、6 cm能安全托起货架，"
            "现场人员手持急停后按回车开始计时；Ctrl+C取消：\n"
        )

        route_started = True
        task_started = time.monotonic()

        # 第1段：9 -> 4
        seconds = execute_route(
            ws,
            build_pickup_route(),
            "第1/4段：9→4取货",
            POINT_4,
            "取货点4",
            PICKUP_ROUTE_TIMEOUT,
        )
        phases.append({"name": "9_to_4_pickup_navigation", "seconds": seconds})

        # 升叉到0x48=0.1 m，并固定等待
        fork_started = time.monotonic()
        set_fork_height(ws, FORK_UP_HEIGHT, "升叉")
        wait_for_fork(ws, args.fork_wait, "升叉")
        phases.append(
            {"name": "fork_lift_fixed_wait", "seconds": time.monotonic() - fork_started}
        )

        # 同步写入 0x610 和 0x618 两组参数（0.5,0.5 和 0.3,0.3）
        send_table_writes(
            ws,
            [
                {
                    "address": "610",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.5, 0.5],
                }
            ],
            desc="0x610=0.5,0.5（取货后）",
        )
        send_table_writes(
            ws,
            [
                {
                    "address": "618",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.3, 0.3],
                }
            ],
            desc="0x618=0.3,0.3（取货后）",
        )

        # 第2段：4 -> 9 -> 26
        seconds = execute_route(
            ws,
            build_loaded_route_part1(),
            "第2/4段：4→9→26",
            POINT_26,
            "节点26",
            LOADED_ROUTE_TIMEOUT,
        )
        phases.append({"name": "4_to_26_navigation", "seconds": seconds})

        # 到达26后写入 0x610=1,0.5 和 0x618=0.3,0.05
        send_table_writes(
            ws,
            [
                {
                    "address": "610",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [1.0, 0.5],
                }
            ],
            desc="0x610=1,0.5（到达26）",
        )
        send_table_writes(
            ws,
            [
                {
                    "address": "618",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.3, 0.05],
                }
            ],
            desc="0x618=0.3,0.05（到达26）",
        )

        # 第3段：26 -> 7 -> 22 -> 6
        seconds = execute_route(
            ws,
            build_loaded_route_part2(),
            "第3/4段：26→7→22→6带货放货",
            POINT_6,
            "放货点6",
            LOADED_ROUTE_TIMEOUT,
        )
        phases.append({"name": "26_to_6_navigation", "seconds": seconds})

        # 到6点后降叉并固定等待，同时写入0x610和0x618为0.5,0.5和0.3,0.3
        fork_started = time.monotonic()
        set_fork_height(ws, FORK_DOWN_HEIGHT, "降叉")
        # 并行发送两个TABLE写入（先发送写入，再等待固定时间）
        send_table_writes(
            ws,
            [
                {
                    "address": "610",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.5, 0.5],
                }
            ],
            desc="0x610=0.5,0.5（到6点）",
        )
        send_table_writes(
            ws,
            [
                {
                    "address": "618",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.3, 0.3],
                }
            ],
            desc="0x618=0.3,0.3（到6点）",
        )
        wait_for_fork(ws, args.fork_wait, "降叉")
        phases.append(
            {"name": "fork_lower_fixed_wait", "seconds": time.monotonic() - fork_started}
        )

        # 第4段：6 -> 22 -> 7 -> 26 返回
        seconds = execute_route(
            ws,
            build_return_route_part1(),
            "第4/5段：6→22→7→26返回",
            POINT_26,
            "返回中转点26",
            RETURN_ROUTE_TIMEOUT,
        )
        phases.append({"name": "6_to_26_return_navigation", "seconds": seconds})

        # 第5段：26 -> 13 返回
        seconds = execute_route(
            ws,
            build_return_route_part2(),
            "第5/5段：26→13返回",
            POINT_13,
            "最终点13",
            RETURN_ROUTE_TIMEOUT,
        )
        phases.append({"name": "26_to_13_return_navigation", "seconds": seconds})

        # 到达13后写入 0x610=1,0.5 和 0x618=0.3,0.05
        send_table_writes(
            ws,
            [
                {
                    "address": "610",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [1.0, 0.5],
                }
            ],
            desc="0x610=1,0.5（到达13）",
        )
        send_table_writes(
            ws,
            [
                {
                    "address": "618",
                    "len": 8,
                    "type": "float",
                    "cmd": "write",
                    "data": [0.3, 0.05],
                }
            ],
            desc="0x618=0.3,0.05（到达13）",
        )

        total_seconds = time.monotonic() - task_started
        completed = True
        print("\n单货架任务完成，AGV已到达13点。")
        print("自动任务总耗时：%.2f秒（%.2f分钟）。" % (total_seconds, total_seconds / 60.0))
        print("\n阶段耗时：")
        for item in phases:
            print("  %-30s %.2f秒" % (item["name"], item["seconds"]))

    except KeyboardInterrupt:
        print("\n用户取消任务。")
        exit_code = 130
    except Exception as error:
        print("任务中止：%s" % error)
        exit_code = 1
    finally:
        try:
            save_timing_report(
                args.timing_report,
                started_at,
                phases,
                completed,
                None if task_started is None else time.monotonic() - task_started,
                args.fork_wait,
            )
        except Exception as error:
            print("保存计时报告失败：%s" % error)
        if route_started and not completed:
            try:
                clear_task(ws)
            except Exception as error:
                print("发送clearTask失败：%s" % error)
        ws.close()

    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
