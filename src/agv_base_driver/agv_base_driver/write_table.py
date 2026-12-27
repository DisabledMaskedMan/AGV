#!/usr/bin/env python3
"""TABLE 单阶段路线：取货升叉、放货降叉、返回放货中间点。

节点格式：0x24c.data=[节点ID]；0x260.data=[X, Y, T, 货叉目标高度(m)]。
0x256：起始点=0，途中点=1，终点=3。

路线：
  起始 -> 取货中间 -> 取货点（升 0.1 m）
  -> 曲线至放货中间 -> 直线至放货点（降至 0.0 m）
  -> 直线返回放货中间点（终点）。
"""

import argparse
import json
import math
import sys
import time

import websocket


START = (-3.389, -3.006, 2.677)
PICKUP_MIDDLE = (-0.816, -4.296, 2.677)
PICKUP = (1.327, -5.359, 2.677)
DROP_MIDDLE = (5.020, -5.099, -3.046)
DROP = (6.923, -4.918, -3.046)
RETURN_DROP_MIDDLE = (5.020, -5.099, -3.046)

HEIGHT_START = 0.0
HEIGHT_PICKUP_MIDDLE = 0.0
HEIGHT_PICKUP = 0.1
HEIGHT_DROP_MIDDLE = 0.1
HEIGHT_DROP = 0.0
HEIGHT_RETURN_DROP_MIDDLE = 0.0

START_TOLERANCE = 0.30
GOAL_TOLERANCE = 0.15


def receive_table_write(ws, timeout=5):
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
                raise RuntimeError("路线节点写入失败：%s" % reply)
            return
        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError("TABLE 写入失败：%s" % reply)
            return
    raise TimeoutError("等待 TABLE 写入响应超时")


def table_set(ws, writes):
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def get_status(ws, timeout=5):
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
    pos = status["pos"]
    return math.hypot(float(pos["x"]) - node[0], float(pos["y"]) - node[1])


def check_safety(status):
    if status.get("emgstop") or status.get("collisionwarning") or status.get("wheellock"):
        raise RuntimeError("检测到急停、防撞或轮锁状态。")


def node_writes(node_id, coordinate, height, action_type, route_type, point_type, index):
    return [
        {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
        {"address": "260", "len": 16, "type": "float",
         "data": [coordinate[0], coordinate[1], coordinate[2], height]},
        {"address": "257", "len": 1, "type": "int8", "data": [action_type]},
        {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]

def single_writes(addr, length, dataType, data):
    return [
        {"address": addr, "len": length, "type": dataType, "data": [data]}
    ]

def main():
    parser = argparse.ArgumentParser(description="TABLE 单阶段：取货、放货、返回放货中间点")
    parser.add_argument("--url", required=True, help="例如 ws://192.168.31.7:6060")
    args = parser.parse_args()

    ws = websocket.create_connection(args.url, timeout=5)
    route_started = False
    completed = False
    try:
        status = get_status(ws)
        pos = status["pos"]
        print("当前坐标: x=%.3f, y=%.3f, t=%.3f" %
              (float(pos["x"]), float(pos["y"]), float(pos["theta"])))

        writes = []
        writes += single_writes("162", 1, "int8", 0)
        table_set(ws, writes)
        '''
        print("路线：取货升叉 -> 放货降叉 -> 返回放货中间点。")

        if not status.get("innavmap"):
            raise RuntimeError("未进入地图定位状态，禁止启动。")
        check_safety(status)
        if distance_to(status, START) > START_TOLERANCE:
            raise RuntimeError("车辆未在起始点 0.30 m 范围内，禁止启动。")

        input("确认全路线、放货点及返回段无人无障碍后，按回车启动；Ctrl+C 取消：\n")

        writes = []
        
        writes += node_writes(61, START, HEIGHT_START, 6, 0, 0, 0)
        writes += node_writes(62, PICKUP_MIDDLE, HEIGHT_PICKUP_MIDDLE, 6, 0, 1, 1)
        # 取货点升叉；到下一节点使用叉车直线圆弧。
        writes += node_writes(63, PICKUP, HEIGHT_PICKUP, 2, 2, 1, 2)
        # 放货中间点至放货点走直线。
        writes += node_writes(64, DROP_MIDDLE, HEIGHT_DROP_MIDDLE, 6, 0, 1, 3)
        # 放货点是途中点：静止降叉后，继续直线返回放货中间点。
        writes += node_writes(65, DROP, HEIGHT_DROP, 2, 0, 1, 4)
        # 返回点是整条路线终点，货叉保持在 0.0 m。
        writes += node_writes(
            66, RETURN_DROP_MIDDLE, HEIGHT_RETURN_DROP_MIDDLE, 6, 0, 3, 5)
        table_set(ws, writes)
        table_set(ws, [{"address": "250", "len": 1, "type": "int8", "data": [1]}])
        route_started = True
        print("路线已启动，开始监控最终返回点。")

        deadline = time.time() + 300
        while time.time() < deadline:
            time.sleep(0.5)
            status = get_status(ws)
            check_safety(status)
            pos = status["pos"]
            remain = distance_to(status, RETURN_DROP_MIDDLE)
            print("x=%.3f, y=%.3f, t=%.3f；距返回点=%.3f m；movement=%s；errorcode=%s" % (
                float(pos["x"]), float(pos["y"]), float(pos["theta"]), remain,
                status.get("movement"), status.get("errorcode")))
            if remain <= GOAL_TOLERANCE and status.get("movement") == 0:
                completed = True
                print("路线完成：已在放货点降叉，并返回放货中间点。")
                return
        raise TimeoutError("300 秒内未完成路线。")
        '''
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
