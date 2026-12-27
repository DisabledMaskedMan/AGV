#!/usr/bin/env python3
"""TABLE 两阶段往返充电路线。

第一段：
  起始点 --直线--> 取货中间点 --曲线--> 充电中间点
  --曲线--> 充电预备点（ID 12，OpenCharge）
  --直线--> 充电点（ID 7，OpenCharge，终点）

车辆在充电点停车后等待 30 秒。

第二段：
  充电点（ID 7，CloseCharge）--直线-->
  充电预备点（ID 12，CloseCharge）--原路返回-->
  充电中间点 --> 取货中间点 --> 起始点（终点）

节点格式：
  0x24c.data=[节点ID]
  0x260.data=[X, Y, T, 货叉目标高度(m)]
  0x257：无动作=6，执行动作=2
  0x256：起始点=0，途中点=1，终点=3
  0x253：直线=0，曲线=2（沿用原脚本的路线类型）
  0x290：动作字符串；
         第一段节点 12、7 使用 "OpenCharge"；
         第二段节点 7、12 使用 "CloseCharge"

注意：
  充电预备点使用 AGV 地图节点 ID 12；
  充电点使用 AGV 地图节点 ID 7。
  激光屏蔽由 AGV 中为节点 12、7 配置的“屏蔽激光点”自动处理；
  本脚本不再读写 0x162。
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


START = (-3.389, -3.006, 2.677)
PICKUP_MIDDLE = (-0.816, -4.296, 2.677)
CHARGE_MIDDLE = (0.513185, -6.80909, 1.5708)
CHARGE_READY = (2.54089, -7.76037, -3.11834)
CHARGE_POINT = (5.06802, -7.76193, -3.08296)

FORK_HEIGHT = 0.0

START_TOLERANCE = 0.30
GOAL_TOLERANCE = 0.15
FIRST_ROUTE_TIMEOUT = 480
SECOND_ROUTE_TIMEOUT = 480
CHARGE_WAIT_SECONDS = 30

ACTION_NONE = 6
ACTION_EXECUTE = 2
OPEN_CHARGE = "OpenCharge"
CLOSE_CHARGE = "CloseCharge"
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3


def receive_table_write(ws, timeout=5):
    """等待 TABLE 写入结果。"""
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
    """发送一组 TABLE 写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def single_writes(addr, length, data_type, data):
    """生成单地址写入列表，格式与原路线代码保持一致。"""
    return [
        {
            "address": addr,
            "len": length,
            "type": data_type,
            "data": [data],
        }
    ]


def get_status(ws, timeout=5):
    """读取AGV状态。"""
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


def distance_to(status, node):
    """计算车辆当前位置与指定节点的平面距离。"""
    pos = status["pos"]
    return math.hypot(float(pos["x"]) - node[0], float(pos["y"]) - node[1])


def check_safety(status):
    """检查未被主动屏蔽的基础安全状态。"""
    if status.get("emgstop") or status.get("collisionwarning") or status.get("wheellock"):
        raise RuntimeError("检测到急停、防撞条或轮锁状态。")


def node_writes(
    node_id,
    coordinate,
    height,
    action_type,
    route_type,
    point_type,
    index,
    action_command="",
):
    """生成一个路线节点的 TABLE 写入数据。"""
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {
            "address": "260",
            "len": 16,
            "type": "float",
            "data": [coordinate[0], coordinate[1], coordinate[2], height],
        },
        {"address": "257", "len": 1, "type": "int8", "data": [action_type]},
        {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {
            "address": "290",
            "len": 16,
            "type": "string",
            "data": [action_command],
        },
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def send_route(ws, nodes, route_name):
    """写入并启动一段路线。"""
    writes = []
    for node in nodes:
        writes += node_writes(*node)

    print("\n准备发送%s，共 %d 个节点。" % (route_name, len(nodes)))
    table_set(ws, writes)
    table_set(ws, single_writes("250", 1, "int8", 1))
    print("%s已启动。" % route_name)


def wait_until_stopped_at(ws, goal, goal_name, timeout):
    """等待车辆到达指定坐标并停止。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        time.sleep(0.5)
        status = get_status(ws)
        check_safety(status)

        pos = status["pos"]
        remain = distance_to(status, goal)
        print(
            "x=%.3f, y=%.3f, t=%.3f；距%s=%.3f m；movement=%s；errorcode=%s"
            % (
                float(pos["x"]),
                float(pos["y"]),
                float(pos["theta"]),
                goal_name,
                remain,
                status.get("movement"),
                status.get("errorcode"),
            )
        )

        if remain <= GOAL_TOLERANCE and status.get("movement") == 0:
            print("已到达%s并停车。" % goal_name)
            return status

    raise TimeoutError("%d 秒内未到达%s。" % (timeout, goal_name))


def wait_before_return(seconds):
    """在充电点停车等待指定秒数，期间允许 Ctrl+C 取消。"""
    print("\n车辆已到达充电点，等待 %d 秒后发送返回路线。" % seconds)
    for remaining in range(seconds, 0, -1):
        if remaining == seconds or remaining % 5 == 0 or remaining <= 3:
            print("距离发送返回路线还有 %d 秒。" % remaining)
        time.sleep(1)
    print("等待结束，准备发送第二段返回路线。")


def main():
    parser = argparse.ArgumentParser(description="TABLE 两阶段往返充电路线")
    parser.add_argument("--url", required=True, help="例如 ws://192.168.31.7:6060")
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError(
            "缺少 websocket-client，请先执行：python3 -m pip install websocket-client"
        )

    first_route = [
        # 当前节点的 route_type 表示从当前节点前往下一节点的路线类型。
        (71, START, FORK_HEIGHT, ACTION_NONE, ROUTE_STRAIGHT, POINT_START, 0),
        (
            72,
            PICKUP_MIDDLE,
            FORK_HEIGHT,
            ACTION_NONE,
            ROUTE_CURVE,
            POINT_MIDDLE,
            1,
        ),
        (
            73,
            CHARGE_MIDDLE,
            FORK_HEIGHT,
            ACTION_NONE,
            ROUTE_CURVE,
            POINT_MIDDLE,
            2,
        ),
        (
            12,
            CHARGE_READY,
            FORK_HEIGHT,
            ACTION_EXECUTE,
            ROUTE_STRAIGHT,
            POINT_MIDDLE,
            3,
            OPEN_CHARGE,
        ),
        (
            7,
            CHARGE_POINT,
            FORK_HEIGHT,
            ACTION_EXECUTE,
            ROUTE_STRAIGHT,
            POINT_END,
            4,
            OPEN_CHARGE,
        ),
    ]

    second_route = [
        # 第二段从充电点原路返回，节点 ID 保持不变。
        (
            7,
            CHARGE_POINT,
            FORK_HEIGHT,
            ACTION_EXECUTE,
            ROUTE_STRAIGHT,
            POINT_START,
            0,
            CLOSE_CHARGE,
        ),
        (
            12,
            CHARGE_READY,
            FORK_HEIGHT,
            ACTION_EXECUTE,
            ROUTE_CURVE,
            POINT_MIDDLE,
            1,
            CLOSE_CHARGE,
        ),
        (
            73,
            CHARGE_MIDDLE,
            FORK_HEIGHT,
            ACTION_NONE,
            ROUTE_CURVE,
            POINT_MIDDLE,
            2,
        ),
        (
            72,
            PICKUP_MIDDLE,
            FORK_HEIGHT,
            ACTION_NONE,
            ROUTE_STRAIGHT,
            POINT_MIDDLE,
            3,
        ),
        (
            71,
            START,
            FORK_HEIGHT,
            ACTION_NONE,
            ROUTE_STRAIGHT,
            POINT_END,
            4,
        ),
    ]

    ws = websocket.create_connection(args.url, timeout=5)
    route_started = False
    completed = False

    try:
        status = get_status(ws)
        pos = status["pos"]
        print(
            "当前坐标: x=%.3f, y=%.3f, t=%.3f"
            % (float(pos["x"]), float(pos["y"]), float(pos["theta"]))
        )
        print(
            "第一段：71 -> 72 -> 73 -> 12(OpenCharge) -> 7(OpenCharge)"
        )
        print(
            "停车等待30秒后，第二段："
            "7(CloseCharge) -> 12(CloseCharge) -> 73 -> 72 -> 71"
        )
        print("节点 12、7 的激光屏蔽由 AGV 内部配置自动处理。")

        if not status.get("innavmap"):
            raise RuntimeError("未进入地图定位状态，禁止启动。")
        check_safety(status)
        if distance_to(status, START) > START_TOLERANCE:
            raise RuntimeError("车辆未在起始点 0.30 m 范围内，禁止启动。")

        input(
            "确认两段路线及充电区域无人无障碍，并有人员握住急停后，"
            "按回车启动；Ctrl+C 取消：\n"
        )

        send_route(ws, first_route, "第一段充电路线")
        route_started = True
        wait_until_stopped_at(
            ws,
            CHARGE_POINT,
            "充电点",
            FIRST_ROUTE_TIMEOUT,
        )

        wait_before_return(CHARGE_WAIT_SECONDS)

        send_route(ws, second_route, "第二段返回路线")
        wait_until_stopped_at(
            ws,
            START,
            "返回起始点",
            SECOND_ROUTE_TIMEOUT,
        )

        completed = True
        print(
            "\n两阶段往返充电路线执行完成，车辆已返回起始点（ID 71）。"
            "激光屏蔽由 AGV 节点配置处理，本脚本未读写 0x162，"
            "充电动作由 OpenCharge/CloseCharge 处理。"
        )

    except KeyboardInterrupt:
        print("\n用户取消。")
    except Exception as exc:
        print("任务中止：%s" % exc)
        sys.exit(1)
    finally:
        if route_started and not completed:
            try:
                ws.send(json.dumps({"cmd": "clearTask"}))
                print("已发送 clearTask。")
            except Exception:
                pass

        ws.close()


if __name__ == "__main__":
    main()
