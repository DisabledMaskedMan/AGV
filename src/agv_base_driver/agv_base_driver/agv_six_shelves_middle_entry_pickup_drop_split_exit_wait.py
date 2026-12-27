#!/usr/bin/env python3
"""六个货架连续取放货中间进入路线（退出拆分+路线清理等待版）。

本版专门处理“升叉完成后长路线写入成功，但AGV没有退出取货点”的问题：
每次升叉后，先单独执行一条只有两个节点的直线退出路线；确认车辆已经
退回取货预备点并停车后，再下发后续放货路线。

本版在两个连续运动路线之间增加默认8秒等待，让上一条路线完成内部清理后
再写入下一条路线。等待期间只读取状态，不写0x162，也不修改0x253。

如果上一版已经完成第一货架取货和12->13退出，车辆正停在13点且货叉已经
升至0.1 m，可以添加 --resume-first-drop，从第一货架放货路线继续执行。

第一货架：
  13 -> 12
  到12点停车，0x48=0.1升叉。
  12 -> 13（单独下发，两点均设置0x253=0）
  13 -> 26 -> 7 -> 22 -> 23 -> 15 -> 10
  到10点停车，0x48=0.0降叉。
  10 -> 15 -> 23 -> 22 -> 7 -> 26 -> 9

第二货架：
  到达9点后自动继续，不等待人工确认。
  9 -> 4
  到4点停车，0x48=0.1升叉。
  4 -> 9（单独下发，两点均设置0x253=0）
  9 -> 26 -> 7 -> 22 -> 6
  到6点停车，0x48=0.0降叉。
  6 -> 22 -> 7 -> 26 -> 5

第三货架：
  到达5点后自动继续，不等待人工确认。
  5 -> 3
  到3点停车，0x48=0.1升叉。
  3 -> 5（单独下发，两点均设置0x253=0）
  5 -> 26 -> 7 -> 22 -> 28 -> 24 -> 1
  到1点停车，0x48=0.0降叉。
  1 -> 24 -> 28 -> 22 -> 7 -> 26 -> 13

第四货架：
  回到13点后自动继续，不等待人工确认。
  13 -> 18
  到18点停车，0x48=0.1升叉。
  18 -> 13（单独下发，两点均设置0x253=0）
  13 -> 26 -> 7 -> 22 -> 23 -> 15 -> 21
  到21点停车，0x48=0.0降叉。
  21 -> 15 -> 23 -> 22 -> 7 -> 26 -> 9

第五货架：
  到达9点后自动继续，不等待人工确认。
  9 -> 17
  到17点停车，0x48=0.1升叉。
  17 -> 9（单独下发，两点均设置0x253=0）
  9 -> 26 -> 7 -> 22 -> 20
  到20点停车，0x48=0.0降叉。
  20 -> 22 -> 7 -> 26 -> 5

第六货架：
  到达5点后自动继续，不等待人工确认。
  5 -> 16
  到16点停车，0x48=0.1升叉。
  16 -> 5（单独下发，两点均设置0x253=0）
  5 -> 26 -> 7 -> 22 -> 28 -> 24 -> 19
  到19点停车，0x48=0.0降叉。
  19 -> 24 -> 28 -> 22 -> 7 -> 26 -> 13

路线类型：
  取货进入/退出、放货进入/退出均使用直线。
  指定的取货和放货进出段双向使用直线。
  其他经过26、7、22、23、15、28、24的转场路段使用叉车直线圆弧混合。
  每一小段路线的0x256属性均为：起点=0、途中点=1、终点=3。

激光防撞：
  本脚本不读写 0x162，也不调用其他激光屏蔽接口。
  取货和放货区域的激光屏蔽由已上传的调度工程配置处理。
  路线必须继续使用真实地图点位ID。

运行：
  python3 agv_six_shelves_middle_entry_pickup_drop_split_exit_wait.py \
      --url ws://192.168.31.7:6060

从13点、第一货架已取起的状态继续：
  python3 agv_six_shelves_middle_entry_pickup_drop_split_exit_wait.py \
      --url ws://192.168.31.7:6060 --resume-first-drop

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


# 地图点位：(X, Y, T)，全部从本次用户提供的工程JSON提取。
POINT_1 = (10.871979713439941, 0.14244426786899567, 3.1373355388641357)
POINT_3 = (4.943999767303467, 4.126160144805908, -3.1184399127960205)
POINT_4 = (4.942999839782715, 2.950000047683716, -3.124000072479248)
POINT_5 = (2.4316561222076416, 4.067982196807861, -3.1184399127960205)
POINT_6 = (10.868952751159668, -0.8241362571716309, -3.1329867839813232)
POINT_7 = (3.0267460346221924, -0.8318303823471069, -3.1329867839813232)
POINT_9 = (2.469755172729492, 2.906484842300415, -3.124000072479248)
POINT_10 = (10.82800006866455, -1.8489999771118164, 3.1459999084472656)
POINT_12 = (4.973999977111816, 1.899999976158142, -3.125999927520752)
POINT_13 = (2.4832005500793457, 1.8684908151626587, -3.1246328353881836)
POINT_15 = (8.222579956054688, -1.855080008506775, 3.1459999084472656)
POINT_16 = (6.323629856109619, 4.158108234405518, -3.1184399127960205)
POINT_17 = (6.3227858543396, 2.9742770195007324, -3.124000072479248)
POINT_18 = (6.353831768035889, 1.921517014503479, -3.125999927520752)
POINT_19 = (9.492012023925781, 0.1483130007982254, 3.1373400688171387)
POINT_20 = (9.48905086517334, -0.8360080122947693, -3.105508804321289)
POINT_21 = (9.448013305664062, -1.8550820350646973, 3.1459999084472656)
POINT_22 = (5.032674789428711, -0.8145672082901001, -3.1329867839813232)
POINT_23 = (6.597988605499268, -1.1544076204299927, 2.6816868782043457)
POINT_24 = (8.222579956054688, 0.1483130007982254, 3.1373400688171387)
POINT_26 = (0.17326213419437408, -1.4163950681686401, -1.5674582719802856)
POINT_28 = (6.598563194274902, -0.33479902148246765, -2.801344871520996)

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
CONTROLLER_READY_TIMEOUT = 30.0
ROUTE_START_VERIFY_TIMEOUT = 12.0
DEFAULT_ROUTE_WAIT = 8.0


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


def controller_state_text(status):
    """提取判断路线是否真正启动所需的控制器状态。"""
    return (
        "movement=%s，goalfinish=%s，currentpathsize=%s，"
        "currentnodeindex=%s，doing_self_action=%s，errorcode=%s"
        % (
            status.get("movement"),
            status.get("goalfinish"),
            status.get("currentpathsize"),
            status.get("currentnodeindex"),
            status.get("doing_self_action"),
            status.get("errorcode"),
        )
    )


def wait_until_controller_accepts_route(ws, route_name):
    """升降叉后等待控制器退出自处理状态，再允许下发路线。"""
    deadline = time.time() + CONTROLLER_READY_TIMEOUT

    while time.time() < deadline:
        status = get_status(ws)
        check_hard_safety(status)

        if not status_flag(
            status,
            "doing_self_action",
            "doingSelfAction",
        ):
            print(
                "%s下发前控制器状态：%s"
                % (route_name, controller_state_text(status))
            )
            return

        print(
            "%s暂不下发：控制器仍在执行自处理动作；%s"
            % (route_name, controller_state_text(status))
        )
        time.sleep(STATUS_INTERVAL)

    raise TimeoutError(
        "%s等待控制器退出自处理状态超时。" % route_name
    )


def verify_route_started(ws, route_name):
    """验证0x250=1后路线确实进入运行状态，而不只判断写表成功。"""
    started_at = time.time()
    deadline = time.time() + ROUTE_START_VERIFY_TIMEOUT
    last_status = None

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        last_status = status
        check_hard_safety(status)

        goalfinish = status.get("goalfinish")
        if not movement_stopped(status) or goalfinish in (0, "0"):
            print(
                "%s已被控制器接受：%s"
                % (route_name, controller_state_text(status))
            )
            return

        error_codes = status.get("errorcode") or []
        if not isinstance(error_codes, (list, tuple, set)):
            error_codes = [error_codes]
        normalized_codes = {str(code) for code in error_codes}
        if (
            "60001" in normalized_codes
            and goalfinish in (-2, "-2", None)
            and time.time() - started_at >= 8.0
        ):
            raise RuntimeError(
                "%s没有真正启动：控制器报告60001（路线已被清除）；%s"
                % (route_name, controller_state_text(status))
            )

    if last_status is None:
        raise TimeoutError("%s启动后未读取到AGV状态。" % route_name)

    raise TimeoutError(
        "%s写入成功，但%.1f秒内没有确认路线开始运行；%s"
        % (
            route_name,
            ROUTE_START_VERIFY_TIMEOUT,
            controller_state_text(last_status),
        )
    )


def validate_start(status):
    """确认小车停在 13 点附近。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINT_13)
    heading_error = angle_error(pose[2], POINT_13[2])

    print(
        "当前位置距 13 点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在 13 点 %.2f m 范围内，禁止启动。"
            % START_TOLERANCE
        )

    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与 13 点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )


def node_writes(node_id, pose, route_type, point_type, index, route_fork_height):
    if __package__:
        from .FirstAutoTestV8.core.route_encoding import encode_route_node
    else:
        from FirstAutoTestV8.core.route_encoding import encode_route_node
    return encode_route_node(node_id, pose, route_type, point_type, index,
                             route_fork_height, action_none=ACTION_NONE)


def build_straight_exit_route(
    start_id,
    start_pose,
    end_id,
    end_pose,
):
    """生成取货后的两点直线退出路线。

    两个节点的0x253都写0，避免不同固件对“路线类型属于前一段还是
    后一段”的解释差异；0x251严格为0、1，0x256严格为0、3。
    """
    writes = []
    writes += node_writes(
        start_id,
        start_pose,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        end_id,
        end_pose,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_UP_HEIGHT,
    )
    return writes


def build_first_pickup_route():
    """生成第一货架 13 -> 12 直线取货路线。"""
    writes = []
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        12,
        POINT_12,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_first_drop_route():
    """生成第一货架 13->26->7->22->23->15->10 放货路线。"""
    writes = []
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        23,
        POINT_23,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        15,
        POINT_15,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        5,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        10,
        POINT_10,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_UP_HEIGHT,
    )
    return writes


def build_first_transfer_route():
    """生成第一货架放货后 10->15->23->22->7->26->9 转场路线。"""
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
        15,
        POINT_15,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        23,
        POINT_23,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        5,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_second_pickup_route():
    """生成第二货架 9 -> 4 取货路线。"""
    writes = []
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        4,
        POINT_4,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_second_drop_route():
    """生成第二货架 9->26->7->22->6 放货路线。"""
    writes = []
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        6,
        POINT_6,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_UP_HEIGHT,
    )
    return writes


def build_second_transfer_route():
    """生成第二货架放货后 6->22->7->26->5 转场路线。"""
    writes = []
    writes += node_writes(
        6,
        POINT_6,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_third_pickup_route():
    """生成第三货架 5 -> 3 取货路线。"""
    writes = []
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        3,
        POINT_3,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_third_drop_route():
    """生成第三货架 5->26->7->22->28->24->1 放货路线。"""
    writes = []
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        28,
        POINT_28,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        24,
        POINT_24,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        5,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        1,
        POINT_1,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_UP_HEIGHT,
    )
    return writes


def build_third_return_route():
    """生成第三货架放货后 1->24->28->22->7->26->13 返回路线。"""
    writes = []
    writes += node_writes(
        1,
        POINT_1,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        24,
        POINT_24,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        28,
        POINT_28,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        5,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_fourth_pickup_route():
    """生成第四货架 13 -> 18 直线取货路线。"""
    writes = []
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        18,
        POINT_18,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_fourth_drop_route():
    """生成第四货架 13->26->7->22->23->15->21 放货路线。"""
    writes = []
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        23,
        POINT_23,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        15,
        POINT_15,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        5,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        21,
        POINT_21,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_UP_HEIGHT,
    )
    return writes


def build_fourth_transfer_route():
    """生成第四货架放货后 21->15->23->22->7->26->9 转场路线。"""
    writes = []
    writes += node_writes(
        21,
        POINT_21,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        15,
        POINT_15,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        23,
        POINT_23,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        5,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_fifth_pickup_route():
    """生成第五货架 9 -> 17 直线取货路线。"""
    writes = []
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        17,
        POINT_17,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_fifth_drop_route():
    """生成第五货架 9->26->7->22->20 放货路线。"""
    writes = []
    writes += node_writes(
        9,
        POINT_9,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        20,
        POINT_20,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_UP_HEIGHT,
    )
    return writes


def build_fifth_transfer_route():
    """生成第五货架放货后 20->22->7->26->5 转场路线。"""
    writes = []
    writes += node_writes(
        20,
        POINT_20,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_END,
        4,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_sixth_pickup_route():
    """生成第六货架 5 -> 16 直线取货路线。"""
    writes = []
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        16,
        POINT_16,
        ROUTE_STRAIGHT,
        POINT_END,
        1,
        FORK_DOWN_HEIGHT,
    )
    return writes


def build_sixth_drop_route():
    """生成第六货架 5->26->7->22->28->24->19 放货路线。"""
    writes = []
    writes += node_writes(
        5,
        POINT_5,
        ROUTE_CURVE,
        POINT_START,
        0,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        28,
        POINT_28,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        24,
        POINT_24,
        ROUTE_STRAIGHT,
        POINT_MIDDLE,
        5,
        FORK_UP_HEIGHT,
    )
    writes += node_writes(
        19,
        POINT_19,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_UP_HEIGHT,
    )
    return writes


def build_sixth_return_route():
    """生成第六货架放货后 19->24->28->22->7->26->13 返回路线。"""
    writes = []
    writes += node_writes(
        19,
        POINT_19,
        ROUTE_STRAIGHT,
        POINT_START,
        0,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        24,
        POINT_24,
        ROUTE_CURVE,
        POINT_MIDDLE,
        1,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        28,
        POINT_28,
        ROUTE_CURVE,
        POINT_MIDDLE,
        2,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        22,
        POINT_22,
        ROUTE_CURVE,
        POINT_MIDDLE,
        3,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        7,
        POINT_7,
        ROUTE_CURVE,
        POINT_MIDDLE,
        4,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        26,
        POINT_26,
        ROUTE_CURVE,
        POINT_MIDDLE,
        5,
        FORK_DOWN_HEIGHT,
    )
    writes += node_writes(
        13,
        POINT_13,
        ROUTE_STRAIGHT,
        POINT_END,
        6,
        FORK_DOWN_HEIGHT,
    )
    return writes


def start_route(ws, route_writes, route_name):
    """写入、启动并验证一段直接路线；不设置激光状态。"""
    print("\n准备下发%s。" % route_name)
    print("本脚本不会写入 0x162。")

    wait_until_controller_accepts_route(ws, route_name)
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
    print("%s启动命令已写入，正在确认控制器是否真正执行。" % route_name)
    verify_route_started(ws, route_name)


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


def wait_for_route_controller_settle(ws, seconds, route_name):
    """两条连续运动路线之间固定等待，让上一条路线完成内部清理。"""
    print(
        "\n%s已停车，等待路线控制器清理 %.1f 秒。"
        % (route_name, seconds)
    )
    deadline = time.time() + seconds
    last_remaining = None
    last_status = None

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            if last_status is None:
                print("路线清理等待剩余 %d 秒。" % remaining)
            else:
                print(
                    "路线清理等待剩余 %d 秒；%s"
                    % (remaining, controller_state_text(last_status))
                )
            last_remaining = remaining

        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))
        last_status = get_status(ws)
        check_hard_safety(last_status)

    if last_status is None:
        raise RuntimeError("路线清理等待期间没有读取到AGV状态。")

    print(
        "路线清理等待结束；准备下发下一条路线：%s"
        % controller_state_text(last_status)
    )


def clear_task(ws):
    """异常或取消时清除当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送 clearTask。")


def execute_route(
    ws,
    route_writes,
    route_name,
    goal,
    goal_name,
    timeout,
):
    """启动一段路线并等待车辆在指定终点停车。"""
    start_route(ws, route_writes, route_name)
    wait_until_stopped_at(
        ws,
        goal,
        goal_name,
        timeout,
    )


def main():
    parser = argparse.ArgumentParser(
        description=(
            "六个货架从中间进入车厢连续取放：13点出发，"
            "依次完成12、4、3、18、17、16点取货，"
            "并在10、6、1、21、20、19点放货，"
            "最终返回13点"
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
    parser.add_argument(
        "--route-wait",
        type=float,
        default=DEFAULT_ROUTE_WAIT,
        help="两条连续运动路线之间的清理等待秒数，默认8秒",
    )
    parser.add_argument(
        "--resume-first-drop",
        action="store_true",
        help=(
            "车辆已停在13点、第一货架已取起时，"
            "跳过13->12取货和12->13退出，从第一货架放货继续"
        ),
    )
    args = parser.parse_args()

    if websocket is None:
        raise RuntimeError(
            "缺少 websocket-client，请先安装 websocket-client。"
        )

    if args.fork_wait <= 0:
        raise ValueError("--fork-wait 必须大于0。")

    if args.route_wait <= 0:
        raise ValueError("--route-wait 必须大于0。")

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
            "连续任务：第一行完成12、4、3点取货和10、6、1点放货；"
            "返回13点后，第二行继续完成18、17、16点取货"
            "和21、20、19点放货；最终返回13点。"
        )
        print("整个任务只在开始前确认一次，中途到达13、9、5点均自动继续。")
        print("激光状态由调度工程处理，代码不做任何设置。")

        if not status.get("innavmap"):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")

        check_hard_safety(status)
        validate_start(status)

        if args.resume_first_drop:
            input(
                "\n恢复模式：必须确认车辆停在13点、第一货架已经取起、"
                "货叉高度为0.1 m；程序将直接执行第一货架放货路线。"
                "确认后由现场人员手持急停并按回车继续；Ctrl+C取消：\n"
            )
        else:
            input(
                "\n确认六个货架的全部取货、放货和转场路线无人无障碍，"
                "确认12、4、3、18、17、16点可以取货，"
                "确认10、6、1、21、20、19点可以放货，"
                "确认所有返回路线安全，"
                "并由现场人员手持急停后，按回车启动；Ctrl+C取消：\n"
            )

        # ==================== 第一货架 ====================
        route_started = True
        if args.resume_first_drop:
            print(
                "\n已选择恢复模式：跳过第1、2段，"
                "从第3/24段第一货架放货开始。"
            )
            wait_for_route_controller_settle(
                ws,
                args.route_wait,
                "恢复模式下的上一条路线",
            )
        else:
            execute_route(
                ws,
                build_first_pickup_route(),
                "第1/24段：第一货架取货 13->12",
                POINT_12,
                "第一货架取货点12",
                PICKUP_ROUTE_TIMEOUT,
            )

            set_fork_height(ws, FORK_UP_HEIGHT, "第一货架升叉")
            wait_for_fork(ws, args.fork_wait, "第一货架升叉")

            execute_route(
                ws,
                build_straight_exit_route(12, POINT_12, 13, POINT_13),
                "第2/24段：第一货架直线退出 12->13",
                POINT_13,
                "第一货架取货预备点13",
                PICKUP_ROUTE_TIMEOUT,
            )
            wait_for_route_controller_settle(
                ws,
                args.route_wait,
                "第2/24段：第一货架直线退出 12->13",
            )

        execute_route(
            ws,
            build_first_drop_route(),
            "第3/24段：第一货架放货 13->26->7->22->23->15->10",
            POINT_10,
            "第一货架放货点10",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第一货架降叉")
        wait_for_fork(ws, args.fork_wait, "第一货架降叉")

        execute_route(
            ws,
            build_first_transfer_route(),
            "第4/24段：转场到第二货架 10->15->23->22->7->26->9",
            POINT_9,
            "第二取货预备点9",
            RETURN_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第4/24段：转场到第二货架",
        )

        # ==================== 第二货架 ====================
        print("\n第一货架完成，自动开始第二货架任务。")
        execute_route(
            ws,
            build_second_pickup_route(),
            "第5/24段：第二货架取货 9->4",
            POINT_4,
            "第二货架取货点4",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第二货架升叉")
        wait_for_fork(ws, args.fork_wait, "第二货架升叉")

        execute_route(
            ws,
            build_straight_exit_route(4, POINT_4, 9, POINT_9),
            "第6/24段：第二货架直线退出 4->9",
            POINT_9,
            "第二货架取货预备点9",
            PICKUP_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第6/24段：第二货架直线退出 4->9",
        )

        execute_route(
            ws,
            build_second_drop_route(),
            "第7/24段：第二货架放货 9->26->7->22->6",
            POINT_6,
            "第二货架放货点6",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第二货架降叉")
        wait_for_fork(ws, args.fork_wait, "第二货架降叉")

        execute_route(
            ws,
            build_second_transfer_route(),
            "第8/24段：转场到第三货架 6->22->7->26->5",
            POINT_5,
            "第三取货预备点5",
            RETURN_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第8/24段：转场到第三货架",
        )

        # ==================== 第三货架 ====================
        print("\n第二货架完成，自动开始第三货架任务。")
        execute_route(
            ws,
            build_third_pickup_route(),
            "第9/24段：第三货架取货 5->3",
            POINT_3,
            "第三货架取货点3",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第三货架升叉")
        wait_for_fork(ws, args.fork_wait, "第三货架升叉")

        execute_route(
            ws,
            build_straight_exit_route(3, POINT_3, 5, POINT_5),
            "第10/24段：第三货架直线退出 3->5",
            POINT_5,
            "第三货架取货预备点5",
            PICKUP_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第10/24段：第三货架直线退出 3->5",
        )

        execute_route(
            ws,
            build_third_drop_route(),
            "第11/24段：第三货架放货 5->26->7->22->28->24->1",
            POINT_1,
            "第三货架放货点1",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第三货架降叉")
        wait_for_fork(ws, args.fork_wait, "第三货架降叉")

        execute_route(
            ws,
            build_third_return_route(),
            "第12/24段：第一行完成后返回 1->24->28->22->7->26->13",
            POINT_13,
            "第四货架起始点13",
            RETURN_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第12/24段：第一行完成后返回13点",
        )

        # ==================== 第四货架 ====================
        print("\n前三个货架完成并返回13点，自动开始第四货架任务。")
        execute_route(
            ws,
            build_fourth_pickup_route(),
            "第13/24段：第四货架取货 13->18",
            POINT_18,
            "第四货架取货点18",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第四货架升叉")
        wait_for_fork(ws, args.fork_wait, "第四货架升叉")

        execute_route(
            ws,
            build_straight_exit_route(18, POINT_18, 13, POINT_13),
            "第14/24段：第四货架直线退出 18->13",
            POINT_13,
            "第四货架取货预备点13",
            PICKUP_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第14/24段：第四货架直线退出 18->13",
        )

        execute_route(
            ws,
            build_fourth_drop_route(),
            "第15/24段：第四货架放货 13->26->7->22->23->15->21",
            POINT_21,
            "第四货架放货点21",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第四货架降叉")
        wait_for_fork(ws, args.fork_wait, "第四货架降叉")

        execute_route(
            ws,
            build_fourth_transfer_route(),
            "第16/24段：转场到第五货架 21->15->23->22->7->26->9",
            POINT_9,
            "第五取货预备点9",
            RETURN_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第16/24段：转场到第五货架",
        )

        # ==================== 第五货架 ====================
        print("\n第四货架完成，自动开始第五货架任务。")
        execute_route(
            ws,
            build_fifth_pickup_route(),
            "第17/24段：第五货架取货 9->17",
            POINT_17,
            "第五货架取货点17",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第五货架升叉")
        wait_for_fork(ws, args.fork_wait, "第五货架升叉")

        execute_route(
            ws,
            build_straight_exit_route(17, POINT_17, 9, POINT_9),
            "第18/24段：第五货架直线退出 17->9",
            POINT_9,
            "第五货架取货预备点9",
            PICKUP_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第18/24段：第五货架直线退出 17->9",
        )

        execute_route(
            ws,
            build_fifth_drop_route(),
            "第19/24段：第五货架放货 9->26->7->22->20",
            POINT_20,
            "第五货架放货点20",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第五货架降叉")
        wait_for_fork(ws, args.fork_wait, "第五货架降叉")

        execute_route(
            ws,
            build_fifth_transfer_route(),
            "第20/24段：转场到第六货架 20->22->7->26->5",
            POINT_5,
            "第六取货预备点5",
            RETURN_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第20/24段：转场到第六货架",
        )

        # ==================== 第六货架 ====================
        print("\n第五货架完成，自动开始第六货架任务。")
        execute_route(
            ws,
            build_sixth_pickup_route(),
            "第21/24段：第六货架取货 5->16",
            POINT_16,
            "第六货架取货点16",
            PICKUP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_UP_HEIGHT, "第六货架升叉")
        wait_for_fork(ws, args.fork_wait, "第六货架升叉")

        execute_route(
            ws,
            build_straight_exit_route(16, POINT_16, 5, POINT_5),
            "第22/24段：第六货架直线退出 16->5",
            POINT_5,
            "第六货架取货预备点5",
            PICKUP_ROUTE_TIMEOUT,
        )
        wait_for_route_controller_settle(
            ws,
            args.route_wait,
            "第22/24段：第六货架直线退出 16->5",
        )

        execute_route(
            ws,
            build_sixth_drop_route(),
            "第23/24段：第六货架放货 5->26->7->22->28->24->19",
            POINT_19,
            "第六货架放货点19",
            DROP_ROUTE_TIMEOUT,
        )

        set_fork_height(ws, FORK_DOWN_HEIGHT, "第六货架降叉")
        wait_for_fork(ws, args.fork_wait, "第六货架降叉")

        execute_route(
            ws,
            build_sixth_return_route(),
            "第24/24段：最终返回 19->24->28->22->7->26->13",
            POINT_13,
            "最终返回点13",
            RETURN_ROUTE_TIMEOUT,
        )

        completed = True
        print(
            "\n连续任务完成：六个货架均已完成取货和放货，"
            "AGV已返回13点。"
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
