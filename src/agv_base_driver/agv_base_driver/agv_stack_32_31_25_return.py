#!/usr/bin/env python3
"""AGV 单次码垛：32 -> 31 -> 25 -> 31 -> 32。

动作顺序：
  1. 从32点直线进入31点取货，货叉保持1.45835 m。
  2. 在31点停车，向TABLE 0x48写入1.51375 m；轮询0x28实际高度，
     最长等待60秒，到位后立即结束等待。
  3. 从31点直线行驶到25点，货叉保持1.51375 m。
  4. 在25点停车，向TABLE 0x48写入1.45835 m；轮询0x28实际高度，
     最长等待60秒，到位后立即结束等待，完成码垛。
  5. 从25点直线退回31点，再从31点直线退回32点，
     货叉保持1.45835 m。

路线与激光：
  - 32->31、31->25、25->31、31->32全部使用直线（0x253=0）。
  - 32<->31、31<->25双向激光屏蔽由调度工程预先配置。
  - 本脚本不读取、不写入0x162，也不调用其他激光屏蔽接口。
  - 代码不会覆盖或恢复调度工程设置的激光状态。
  - 运行期间仍持续检查急停和轮锁。

点位坐标来自用户上传的 pointrelationship(1).json。

运行：
  python3 agv_stack_32_31_25_return.py --url ws://192.168.31.7:6060

首次执行必须低速、空载验证，清空路线区域，并由现场人员手持急停。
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


# 地图点位：(X, Y, T)，来自 pointrelationship(1).json 的 nodes 数组。
POINT_25 = (
    3.501323699951172,
    0.6696089506149292,
    -1.5758520364761353,
)
POINT_31 = (
    3.573551893234253,
    -0.7377901673316956,
    -1.533281922340393,
)
POINT_32 = (
    3.6298000812530518,
    -2.2367000579833984,
    -1.5333000421524048,
)

# 货叉高度（米）。
FORK_DOWN_HEIGHT = 1.45835
FORK_UP_HEIGHT = 1.51375
FORK_HEIGHT_TOLERANCE = 0.01
FORK_WAIT_SECONDS = 60.0

# TABLE 路线参数。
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


def single_write(address, length, data_type, value):
    """生成一个TABLE单寄存器写入。"""
    return [
        {
            "address": address,
            "len": length,
            "type": data_type,
            "data": [value],
        }
    ]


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

        print(
            "收到消息（非agvStatus_result）：%s"
            % json.dumps(reply, ensure_ascii=False)
        )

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
    """无论调度工程如何配置激光，都必须检查急停和轮锁。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    """判断底盘是否停止。"""
    return status.get("movement") in (0, False, "0", None)


def validate_start(status):
    """确认车辆停在32点附近且朝向正确。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_32)
    heading_error = angle_error(pose[2], POINT_32[2])

    print(
        "当前位置距32点%.3f m；朝向误差%.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在32点%.2f m范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与32点朝向相差%.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def node_writes(
    node_id,
    pose,
    point_type,
    index,
    route_fork_height,
):
    """生成一个直线路线节点，路线中不执行升降叉动作。"""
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


def build_straight_route(
    start_id,
    start_pose,
    end_id,
    end_pose,
    fork_height,
):
    """生成一段只有起点和终点的直线路线。"""
    writes = []
    writes += node_writes(
        start_id,
        start_pose,
        POINT_START,
        0,
        fork_height,
    )
    writes += node_writes(
        end_id,
        end_pose,
        POINT_END,
        1,
        fork_height,
    )
    return writes


def start_route(ws, route_writes, route_name):
    """写入并启动一段直线路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("激光屏蔽由调度工程配置，本脚本不会写入0x162。")
    table_set(ws, route_writes)

    # 0x250=1启动直接下发路线。
    table_set(ws, single_write("250", 1, "int8", 1))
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

        if (
            entered_goal_area
            and remain > closest_distance + RETREAT_ABORT_DISTANCE
        ):
            raise RuntimeError(
                "车辆接近%s后又反向离开，已停止继续等待。"
                % goal_name
            )

    raise TimeoutError("%d秒内未在%s停车。" % (timeout, goal_name))


def set_fork_height(ws, target_height, action_name):
    """通过独立的TABLE 0x48写入目标货叉高度。"""
    print(
        "\n车辆已停车，发送%s命令：0x48=%.5f m。"
        % (action_name, target_height)
    )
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
    """等待货叉到位：轮询TABLE 0x28，同时检查急停和轮锁。

    0x48用于写入目标高度；按用户提供的反馈读取逻辑，从0x28读取
    当前实际高度。到达目标高度±0.01 m时立即结束等待。
    """
    print(
        "%s命令已发送，最长等待%.1f秒，正在轮询0x28实际高度..."
        % (action_name, seconds)
    )
    deadline = time.time() + seconds
    last_remaining = None
    read_request = [
        {"address": "28", "len": 4, "type": "float", "cmd": "read"}
    ]

    target = FORK_UP_HEIGHT if "升" in action_name else FORK_DOWN_HEIGHT

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            print("%s等待剩余%d秒。" % (action_name, remaining))
            last_remaining = remaining

        # 状态读取失败时继续尝试高度反馈；一旦成功读取状态，
        # 急停或轮锁异常必须向外抛出，不能被吞掉。
        try:
            status = get_status(ws)
        except Exception as exc:
            print("读取AGV状态时发生：%s（继续读取货叉高度）" % exc)
        else:
            check_hard_safety(status)

        try:
            data = None
            request = {
                "cmd": "table",
                "command": "get",
                "reads": read_request,
            }
            ws.send(json.dumps(request))

            # 每次最多等待1秒TABLE读取响应。
            read_deadline = time.time() + min(
                1.0,
                max(0.1, deadline - time.time()),
            )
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

                print(
                    "收到消息（非table_reads_result）：%s"
                    % json.dumps(reply, ensure_ascii=False)
                )

            if data:
                try:
                    value_list = data[0].get("value", [])
                    value = float(value_list[0])
                except (IndexError, KeyError, TypeError, ValueError):
                    value = None

                print(
                    "当前货叉高度：%s m"
                    % ("%.5f" % value if value is not None else "未知")
                )

                if (
                    value is not None
                    and abs(value - target) <= FORK_HEIGHT_TOLERANCE
                ):
                    print(
                        "检测到货叉已到位（%.5f m，目标%.5f m），结束等待。"
                        % (value, target)
                    )
                    return
        except Exception as exc:
            print("轮询TABLE读取时发生：%s（继续重试直到超时）" % exc)

        time.sleep(
            min(
                STATUS_INTERVAL,
                max(0.05, deadline - time.time()),
            )
        )

    # 未到位时不能继续运行下一段路线。
    raise TimeoutError(
        "%s等待超时（%d秒），货叉未确认到位，任务停止。"
        % (action_name, int(seconds))
    )


def clear_task(ws):
    """异常或取消时清除当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def execute_route(
    ws,
    start_id,
    start_pose,
    end_id,
    end_pose,
    fork_height,
    route_name,
):
    """生成、启动并等待完成一段两点直线路线。"""
    route_writes = build_straight_route(
        start_id,
        start_pose,
        end_id,
        end_pose,
        fork_height,
    )
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(
        ws,
        end_pose,
        "%d点" % end_id,
        ROUTE_TIMEOUT,
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "32点出发，在31点取货升至1.51375 m，"
            "到25点降至1.45835 m完成码垛，再经31点返回32点"
        )
    )
    parser.add_argument(
        "--url",
        required=True,
        help="例如 ws://192.168.31.7:6060",
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError(
            "缺少websocket-client，请先安装：pip3 install websocket-client"
        )

    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    task_started = False
    completed = False
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print(
            "当前坐标：x=%.3f, y=%.3f, t=%.3f"
            % (pose[0], pose[1], pose[2])
        )
        print("任务路线：32 -> 31 -> 25 -> 31 -> 32，四段全部直线。")
        print(
            "32<->31、31<->25双向激光屏蔽必须由调度工程预先配置；"
            "本脚本不读写0x162。"
        )
        print(
            "31点升叉：%.5f m；25点降叉：%.5f m；"
            "升降均读取实际高度，最长等待%d秒。"
            % (
                FORK_UP_HEIGHT,
                FORK_DOWN_HEIGHT,
                int(FORK_WAIT_SECONDS),
            )
        )

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        input(
            "\n请确认：\n"
            "1. 车辆已停在32点附近，当前货叉高度约为1.45835 m；\n"
            "2. 31点货物与25点码垛位置均已准备好；\n"
            "3. 调度工程已配置32<->31、31<->25双向屏蔽激光；\n"
            "4. 四段路线已清空，现场人员手持急停；\n"
            "确认后按回车启动，Ctrl+C取消：\n"
        )

        task_started = True

        execute_route(
            ws,
            32,
            POINT_32,
            31,
            POINT_31,
            FORK_DOWN_HEIGHT,
            "第一段：32->31直线取货路线（调度工程屏蔽激光）",
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "31点取货升叉")
        wait_for_fork(ws, FORK_WAIT_SECONDS, "31点取货升叉")

        execute_route(
            ws,
            31,
            POINT_31,
            25,
            POINT_25,
            FORK_UP_HEIGHT,
            "第二段：31->25直线码垛路线（调度工程屏蔽激光）",
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "25点码垛降叉")
        wait_for_fork(ws, FORK_WAIT_SECONDS, "25点码垛降叉")
        print("25点降叉到位，本次码垛动作完成。")

        execute_route(
            ws,
            25,
            POINT_25,
            31,
            POINT_31,
            FORK_DOWN_HEIGHT,
            "第三段：25->31直线退出路线（调度工程屏蔽激光）",
        )

        execute_route(
            ws,
            31,
            POINT_31,
            32,
            POINT_32,
            FORK_DOWN_HEIGHT,
            "第四段：31->32直线返回路线（调度工程屏蔽激光）",
        )

        completed = True
        print("\n单次码垛任务完成，车辆已返回32点。")

    except KeyboardInterrupt:
        exit_code = 130
        print("\n用户取消任务。")
    except Exception as exc:
        exit_code = 1
        print("\n任务失败：%s" % exc, file=sys.stderr)
    finally:
        if task_started and not completed:
            try:
                clear_task(ws)
            except Exception as exc:
                print("发送clearTask失败：%s" % exc, file=sys.stderr)

        ws.close()

    return exit_code


if __name__ == "__main__":
    sys.exit(main())
