#!/usr/bin/env python3
"""TABLE 两节点直线路线：起始点 -> 取货中间点。

只启用 START 和 PICKUP_MIDDLE；其余取放货节点保留为注释，避免误执行。
发送前会将完整的 TABLE writes 数组以与厂家示例相同的 JSON 形式打印。

运行：
    python3 agv_table_start_to_pickup_middle.py --url ws://192.168.31.7:6060
"""

import argparse
import json
import math
import sys
import time

import websocket


# 本次只使用这两个点；请勿改动坐标。
START = (-3.389, -3.006, 2.677)
PICKUP_MIDDLE = (-0.816, -4.296, 2.677)

# 其余路线点暂不写入 TABLE。
# PICKUP = (1.327, -5.359, 2.677)
# DROP_MIDDLE = (5.020, -5.099, -3.046)
# DROP = (6.923, -4.918, -3.046)
# RETURN_DROP_MIDDLE = (5.020, -5.099, -3.046)

HEIGHT_START = 0.0
HEIGHT_PICKUP_MIDDLE = 0.0

START_TOLERANCE = 0.30
GOAL_TOLERANCE = 0.15


def receive_table_write(ws, timeout=8):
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


def table_set(ws, writes, show_writes=False):
    command = {"cmd": "table", "command": "set", "writes": writes}
    if show_writes:
        print("\n路线发送内容（与厂家示例相同的 writes 数组）：")
        print(json.dumps(writes, ensure_ascii=False, indent=2))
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


def distance_to(status, point):
    pos = status["pos"]
    return math.hypot(float(pos["x"]) - point[0], float(pos["y"]) - point[1])


def node_writes(node_id, point, height, action, route_type, point_type, index):
    return [
        {"address": "24c", "len": 4, "type": "int32", "data": [node_id]},
        {"address": "260", "len": 16, "type": "float",
         "data": [point[0], point[1], point[2], height]},
        {"address": "257", "len": 1, "type": "int8", "data": [action]},
        {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
        {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
        {"address": "251", "len": 1, "type": "int8", "data": [index]},
    ]


def main():
    parser = argparse.ArgumentParser(description="TABLE：起始点直线到取货中间点")
    parser.add_argument("--url", required=True, help="例如 ws://192.168.31.7:6060")
    args = parser.parse_args()

    ws = websocket.create_connection(args.url, timeout=8)
    route_started = False
    completed = False
    try:
        status = get_status(ws)
        pos = status["pos"]
        print("当前坐标: x=%.3f, y=%.3f, t=%.3f" %
              (float(pos["x"]), float(pos["y"]), float(pos["theta"])))
        print("本次路线: START -> PICKUP_MIDDLE（直线、无货叉动作）。")

        if not status.get("innavmap"):
            raise RuntimeError("未进入地图定位状态，禁止启动。")
        if status.get("emgstop") or status.get("collisionwarning") or status.get("wheellock"):
            raise RuntimeError("检测到急停、防撞或轮锁状态，禁止启动。")
        if distance_to(status, START) > START_TOLERANCE:
            raise RuntimeError("车辆未在起始点 0.30 m 范围内，禁止启动。")

        input("确认起始点至取货中间点直线路径无人、无障碍后，按回车发送；Ctrl+C 取消：\n")

        writes = []
        # 起始节点：0x256=0。
        writes += node_writes(61, START, HEIGHT_START, 6, 0, 0, 0)
        # 终点：0x256=3。0x253=0 表示直线。
        writes += node_writes(62, PICKUP_MIDDLE, HEIGHT_PICKUP_MIDDLE, 6, 0, 3, 1)

        table_set(ws, writes, show_writes=True)
        table_set(ws, [{"address": "250", "len": 1, "type": "int8", "data": [2]}])
        route_started = True
        print("路线已启动，开始监控取货中间点。")

        deadline = time.time() + 180
        while time.time() < deadline:
            time.sleep(0.5)
            status = get_status(ws)
            pos = status["pos"]
            remain = distance_to(status, PICKUP_MIDDLE)
            print("x=%.3f, y=%.3f, t=%.3f；距取货中间点=%.3f m；movement=%s；errorcode=%s" % (
                float(pos["x"]), float(pos["y"]), float(pos["theta"]), remain,
                status.get("movement"), status.get("errorcode")))
            if remain <= GOAL_TOLERANCE and status.get("movement") == 0:
                completed = True
                print("已到达取货中间点附近，路线完成。")
                return
            if status.get("emgstop") or status.get("collisionwarning") or status.get("wheellock"):
                raise RuntimeError("运动中检测到急停、防撞或轮锁。")
        raise TimeoutError("180 秒内未到达取货中间点。")
    except KeyboardInterrupt:
        print("\n用户取消。")
    except Exception as exc:
        print("任务中止：%s" % exc)
        sys.exit(1)
    finally:
        # 仅在中断/异常时清任务；成功到点时不额外发送指令。
        if route_started and not completed:
            try:
                ws.send(json.dumps({"cmd": "clearTask"}))
            except Exception:
                pass
        ws.close()


if __name__ == "__main__":
    main()
