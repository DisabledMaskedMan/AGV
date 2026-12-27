#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""三个货架从38点依次搬入车厢，并在每次经过30点时强制停车。

完整任务路线（与现场给出的路线一致）：

  第1个货架：
    38 -> 36 -> 38 -> 35 -> 30 -> 7 -> 22 -> 23 -> 15 -> 10
       -> 15 -> 23 -> 22 -> 7 -> 30 -> 35 -> 38

  第2个货架：
    38 -> 34 -> 38 -> 35 -> 30 -> 7 -> 22 -> 6
       -> 22 -> 7 -> 30 -> 35 -> 38

  第3个货架：
    38 -> 37 -> 38 -> 35 -> 30 -> 7 -> 22 -> 28 -> 24 -> 1
       -> 24 -> 28 -> 22 -> 7 -> 30 -> 35 -> 38

关键控制逻辑：

1. 36、34、37分别是三个取货点；到达取货点并由0x211确认停车后，
   才向TABLE地址48写入0.05 m升叉命令。

2. 10、6、1分别是三个放货点；到达放货点并停车后，向地址48写入
   0.00 m降叉命令。

3. 升叉和降叉不再固定等待8秒。脚本轮询实际高度，读到目标高度
   （默认误差不超过0.01 m）后立即继续；最长等待60秒。若60秒仍未
   到位，脚本报错并终止，不会带着未到位的货叉继续行驶。

4. 点30必须是真正的路线终点，不允许作为一条长路线中的途中点。
   所以每个货架的去程和回程都在30点拆成两段，共在30点停车两次。

5. 每次下发“以30点为终点”的路线之前，分别写入：
      0x610 = [0.5, 0.5]
      0x618 = [0.3, 0.3]
   到达30点停车后，参考提速单货架中26点的成功逻辑，分别写入：
      0x610 = [1.0, 0.5]
      0x618 = [0.3, 0.05]
   然后才下发从30点离开的下一段路线。

6. 到达路线终点使用TABLE 0x211判断。只有本次路线确实出现过非0状态，
   随后又回到0，才认为本段路线执行结束并停车。

7. 激光屏蔽完全沿用上传的六货架成功代码：本脚本不读取、不写入0x162，
   也不调用其他激光屏蔽接口。取货/放货区域的屏蔽必须由调度工程配置。

8. 38->34和38->37按现场给出的路线直接下发为直线。上传的
   pointrelationship文件没有列出这两个直接边，因此带货运行前必须在
   调度软件中确认这两条直线路线及其激光屏蔽已经配置并做空载验证。

建议首次运行：

  # 只打印全部路线、坐标和直线/曲线类型，不连接车辆
  python3 agv_three_shelves_38_to_truck.py --dry-run

  # 先只空载验证第1个货架路线
  python3 agv_three_shelves_38_to_truck.py \
      --url ws://192.168.31.7:6060 --only-shelf 1

  # 三个货架连续运行
  python3 agv_three_shelves_38_to_truck.py \
      --url ws://192.168.31.7:6060

首次带货运行必须由现场人员手持急停，并先低速、空载检查全部路线。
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


# ---------------------------------------------------------------------------
# 一、地图点位
# ---------------------------------------------------------------------------
# 下列坐标全部从最新的 pointrelationship(6).json 的 nodes 数组提取，
# 没有沿用旧工程中可能已经变化的坐标。

POINTS = {
    1: (10.871641159057617, 0.18244299292564392, -3.1329870223999023),
    6: (10.869000434875488, -0.8341360092163086, -3.1329898834228516),
    7: (3.0267460346221924, -0.8318303823471069, -3.1329867839813232),
    10: (10.82800006866455, -1.8489999771118164, -3.1329898834228516),
    15: (8.213035583496094, -1.8584951162338257, 3.106410264968872),
    22: (5.032674789428711, -0.8145672082901001, -3.1329867839813232),
    23: (6.597988605499268, -1.1544076204299927, 2.6816868782043457),
    24: (8.222579956054688, 0.1483130007982254, 3.1373400688171387),
    28: (6.598563194274902, -0.33479902148246765, -2.801344871520996),
    30: (1.6863120794296265, 0.17999006807804108, 1.9232714176177979),
    34: (-5.964300155639648, -1.9092999696731567, 0.007000000216066837),
    35: (-0.9645000100135803, -1.8662999868392944, 0.007000000216066837),
    36: (-4.464300155639648, -1.898800015449524, 0.007000000216066837),
    37: (-7.464300155639648, -1.919800043106079, 0.007000000216066837),
    38: (-2.9642999172210693, -1.8882999420166016, 0.007000000216066837),
}


# ---------------------------------------------------------------------------
# 二、货叉、路线和运行参数
# ---------------------------------------------------------------------------

# 本次三个货架的统一升叉高度：5 cm。
FORK_UP_HEIGHT = 0.05
FORK_DOWN_HEIGHT = 0.0

# 按用户此前给出的要求，货叉最多等待60秒；读到位后立即提前结束。
DEFAULT_FORK_WAIT = 60.0
FORK_TOLERANCE = 0.01

# 用户提供的参考代码：目标高度写地址"48"，实际高度从地址"28"读取。
# 如果现场确认实际高度也应从"48"读取，可在运行时加：
#   --fork-feedback-address 48
FORK_COMMAND_ADDRESS = "48"
DEFAULT_FORK_FEEDBACK_ADDRESS = "28"

# TABLE路线参数。
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
ROUTE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3

# 启动和终点二次核对参数。
START_TOLERANCE = 0.30
START_HEADING_TOLERANCE = math.radians(25.0)
GOAL_VERIFY_TOLERANCE = 0.50

# 通信与路线超时。
TABLE_TIMEOUT = 8.0
PICKUP_ROUTE_TIMEOUT = 180.0
TRANSFER_ROUTE_TIMEOUT = 360.0
STATUS_INTERVAL = 0.5


# ---------------------------------------------------------------------------
# 三、直线/曲线路段定义
# ---------------------------------------------------------------------------
# 0x253描述“从当前节点到下一个节点”的路线形式。
# 为避免误把路线类型写到错误节点，这里把实际会使用的有向线段逐条列出。

SEGMENT_TYPES = {
    # 三个取货点进出：按用户要求均为直线。
    (38, 36): ROUTE_STRAIGHT,
    (36, 38): ROUTE_STRAIGHT,
    (38, 34): ROUTE_STRAIGHT,
    (34, 38): ROUTE_STRAIGHT,
    (38, 37): ROUTE_STRAIGHT,
    (37, 38): ROUTE_STRAIGHT,

    # 取货区公共出口。
    (38, 35): ROUTE_STRAIGHT,
    (35, 38): ROUTE_STRAIGHT,
    (35, 30): ROUTE_CURVE,
    (30, 35): ROUTE_CURVE,
    (30, 7): ROUTE_CURVE,
    (7, 30): ROUTE_CURVE,

    # 六货架成功代码明确要求7<->22双向均为直线。
    (7, 22): ROUTE_STRAIGHT,
    (22, 7): ROUTE_STRAIGHT,

    # 进入10号放货位及其反向退出。
    (22, 23): ROUTE_CURVE,
    (23, 22): ROUTE_CURVE,
    (23, 15): ROUTE_CURVE,
    (15, 23): ROUTE_CURVE,
    (15, 10): ROUTE_STRAIGHT,
    (10, 15): ROUTE_STRAIGHT,

    # 进入6号放货位及其反向退出。
    (22, 6): ROUTE_STRAIGHT,
    (6, 22): ROUTE_STRAIGHT,

    # 进入1号放货位及其反向退出。
    (22, 28): ROUTE_CURVE,
    (28, 22): ROUTE_CURVE,
    (28, 24): ROUTE_CURVE,
    (24, 28): ROUTE_CURVE,
    (24, 1): ROUTE_STRAIGHT,
    (1, 24): ROUTE_STRAIGHT,
}


# ---------------------------------------------------------------------------
# 四、三个货架任务表
# ---------------------------------------------------------------------------
# full_route只用于启动前核对。
# loaded_after_30是从30点到放货点的带货路线。
# return_to_30是从放货点返回30点的空载路线。

SHELF_TASKS = [
    {
        "number": 1,
        "pickup": 36,
        "drop": 10,
        "full_route": [
            38, 36, 38, 35, 30, 7, 22, 23, 15, 10,
            15, 23, 22, 7, 30, 35, 38,
        ],
        "loaded_after_30": [30, 7, 22, 23, 15, 10],
        "return_to_30": [10, 15, 23, 22, 7, 30],
    },
    {
        "number": 2,
        "pickup": 34,
        "drop": 6,
        "full_route": [
            38, 34, 38, 35, 30, 7, 22, 6,
            22, 7, 30, 35, 38,
        ],
        "loaded_after_30": [30, 7, 22, 6],
        "return_to_30": [6, 22, 7, 30],
    },
    {
        "number": 3,
        "pickup": 37,
        "drop": 1,
        "full_route": [
            38, 37, 38, 35, 30, 7, 22, 28, 24, 1,
            24, 28, 22, 7, 30, 35, 38,
        ],
        "loaded_after_30": [30, 7, 22, 28, 24, 1],
        "return_to_30": [1, 24, 28, 22, 7, 30],
    },
]


# ---------------------------------------------------------------------------
# 五、WebSocket和TABLE基础函数
# ---------------------------------------------------------------------------

def receive_table_write(ws, timeout=TABLE_TIMEOUT):
    if __package__:
        from .FirstAutoTestV8.transport.table_client import wait_table_write_reply
    else:
        from FirstAutoTestV8.transport.table_client import wait_table_write_reply
    return wait_table_write_reply(ws, timeout, error_prefix='TABLE写入失败：',
                                  timeout_message='等待TABLE写入响应超时。', clock=time,
                                  websocket_module=websocket)


def table_set(ws, writes):
    """下发一组TABLE写入，并等待控制器确认。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)


def get_status(ws, timeout=5.0):
    """获取AGV状态。"""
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

        print("收到消息（非agvStatus_result）：%s" % json.dumps(reply, ensure_ascii=False))

    raise TimeoutError("等待agvStatus_result超时。")


def read_table_value(ws, address, length, value_type, timeout=1.0):
    """读取一个TABLE值；地址沿用现场代码中的十六进制字符串写法。"""
    request = [
        {
            "address": str(address),
            "len": length,
            "type": value_type,
            "cmd": "read",
        }
    ]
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
                raise RuntimeError("TABLE读取返回空data：%s" % reply)
            values = data[0].get("value", [])
            if not values:
                raise RuntimeError("TABLE读取返回空value：%s" % reply)
            return values[0]

        print("收到消息（非table_reads_result）：%s" % json.dumps(reply, ensure_ascii=False))

    raise TimeoutError("等待TABLE 0x%s读取结果超时。" % address)


def read_table_u8(ws, address, timeout=1.0):
    """读取uint8 TABLE值；本脚本用它读取0x211运动状态。"""
    return int(read_table_value(ws, address, 1, "uint8", timeout))


def read_table_float(ws, address, timeout=1.0):
    """读取float TABLE值；本脚本用它读取货叉实际高度。"""
    return float(read_table_value(ws, address, 4, "float", timeout))


# ---------------------------------------------------------------------------
# 六、状态与安全检查
# ---------------------------------------------------------------------------

def current_pose(status):
    """从AGV状态中提取(x, y, theta)。"""
    pos = status["pos"]
    return float(pos["x"]), float(pos["y"]), float(pos["theta"])


def distance_between(pose_a, pose_b):
    return math.hypot(pose_a[0] - pose_b[0], pose_a[1] - pose_b[1])


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_error(angle_a, angle_b):
    return abs(normalize_angle(angle_a - angle_b))


def value_is_true(value):
    """兼容0/1、True/False和字符串形式的状态值。"""
    if isinstance(value, str):
        return value.strip().lower() not in ("", "0", "false", "none")
    return bool(value)


def status_flag(status, *names):
    for name in names:
        if name in status:
            return value_is_true(status.get(name))
    return False


def check_hard_safety(status):
    """无论调度软件是否屏蔽激光，急停和轮锁都必须始终检查。"""
    if status_flag(status, "emgstop", "emgStop"):
        raise RuntimeError("检测到急停状态。")
    if status_flag(status, "wheellock", "wheelLock"):
        raise RuntimeError("检测到轮锁状态。")


def movement_stopped(status):
    return status.get("movement") in (0, False, "0", None)


def validate_start(status):
    """启动总任务前确认车辆位于38点附近、朝向正确且已经停车。"""
    pose = current_pose(status)
    position_error = distance_between(pose, POINTS[38])
    heading_error = angle_error(pose[2], POINTS[38][2])

    print(
        "当前位置距38点 %.3f m；朝向误差 %.1f°。"
        % (position_error, math.degrees(heading_error))
    )

    if position_error > START_TOLERANCE:
        raise RuntimeError(
            "当前位置不在38点 %.2f m范围内，禁止启动。" % START_TOLERANCE
        )
    if heading_error > START_HEADING_TOLERANCE:
        raise RuntimeError(
            "当前朝向与38点朝向相差 %.1f°，禁止启动。"
            % math.degrees(heading_error)
        )
    if not movement_stopped(status):
        raise RuntimeError("车辆当前没有停车，禁止启动新任务。")


def verify_goal_pose(ws, goal, goal_name):
    """0x211确认停车后，再核对车辆没有停在离目标很远的位置。"""
    status = get_status(ws)
    check_hard_safety(status)
    pose = current_pose(status)
    error = distance_between(pose, goal)
    print("%s停车位置复核：距目标坐标 %.3f m。" % (goal_name, error))
    if error > GOAL_VERIFY_TOLERANCE:
        raise RuntimeError(
            "%s虽然0x211已回到0，但车辆距目标仍有%.3f m，禁止继续任务。"
            % (goal_name, error)
        )


# ---------------------------------------------------------------------------
# 七、路线构造与启动
# ---------------------------------------------------------------------------

def node_writes(node_id, route_type, point_type, index, fork_height):
    """生成一个路线节点；路线中不执行升降叉或激光动作。"""
    pose = POINTS[node_id]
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


def get_segment_type(start_id, end_id):
    """读取一条有向线段的0x253类型；未显式配置时拒绝生成路线。"""
    key = (start_id, end_id)
    if key not in SEGMENT_TYPES:
        raise ValueError("未配置线段%d->%d的直线/曲线类型。" % key)
    return SEGMENT_TYPES[key]


def build_route(node_ids, fork_height):
    """把点位ID列表转换为TABLE路线写入，首/中/末属性为0/1/3。"""
    if len(node_ids) < 2:
        raise ValueError("一段路线至少需要两个点。")

    writes = []
    last_index = len(node_ids) - 1

    for index, node_id in enumerate(node_ids):
        if node_id not in POINTS:
            raise ValueError("点位%d没有坐标。" % node_id)

        if index == 0:
            point_type = POINT_START
        elif index == last_index:
            point_type = POINT_END
        else:
            point_type = POINT_MIDDLE

        # 0x253写在当前节点，描述当前节点到下一个节点的路线类型。
        # 最后一个节点没有下一段，沿用进入它的线段类型即可。
        if index < last_index:
            route_type = get_segment_type(node_id, node_ids[index + 1])
        else:
            route_type = get_segment_type(node_ids[index - 1], node_id)

        writes += node_writes(
            node_id,
            route_type,
            point_type,
            index,
            fork_height,
        )

    return writes


def start_route(ws, node_ids, fork_height, route_name):
    """下发并启动一段路线；这里绝不读写激光屏蔽寄存器0x162。"""
    print("\n准备下发%s。" % route_name)
    print("路线：%s" % "→".join(str(node) for node in node_ids))
    print("本脚本不写0x162，激光屏蔽由调度工程处理。")

    route_writes = build_route(node_ids, fork_height)
    table_set(ws, route_writes)
    table_set(
        ws,
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    )
    print("%s已启动。" % route_name)


def wait_until_stopped_at(ws, goal, goal_name, timeout):
    """等待AGV结束行驶并停车，严格使用TABLE 0x211判断到达终点。

    判断规则与用户提供的提速代码保持一致：
      1. 本次路线启动后，0x211必须至少出现一次非0；
      2. 随后0x211回到0，才判断车辆已结束该段路线并停车。
    """
    deadline = time.time() + timeout
    route_started = False

    while time.time() < deadline:
        time.sleep(STATUS_INTERVAL)
        status = get_status(ws)
        check_hard_safety(status)
        pose = current_pose(status)

        try:
            motion_state = read_table_u8(ws, "211")
        except Exception as exc:
            print("读取0x211失败：%s" % exc)
            motion_state = None

        print(
            "x=%.3f, y=%.3f, t=%.3f；0x211=%s；goalfinish=%s；"
            "currentpathsize=%s；errorcode=%s"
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


def execute_route(ws, node_ids, fork_height, route_name, timeout):
    """启动一段路线，等待0x211停车，再复核终点位置并返回耗时。"""
    started = time.monotonic()
    goal_id = node_ids[-1]
    goal_name = "点%d" % goal_id

    # 对30点做代码级保护：只要路线包含30，它就只能是本段最后一个点。
    if 30 in node_ids and goal_id != 30 and node_ids[0] != 30:
        raise ValueError(
            "路线%s把30点作为途中点，已拒绝下发。"
            % "→".join(str(node) for node in node_ids)
        )

    start_route(ws, node_ids, fork_height, route_name)
    wait_until_stopped_at(ws, POINTS[goal_id], goal_name, timeout)
    verify_goal_pose(ws, POINTS[goal_id], goal_name)

    elapsed = time.monotonic() - started
    print("%s耗时：%.2f秒。" % (route_name, elapsed))
    return elapsed


# ---------------------------------------------------------------------------
# 八、30点前后的提速参数
# ---------------------------------------------------------------------------

def send_speed_pair(ws, address, values, description):
    """按用户给出的JSON格式单独写一组float参数。"""
    print("发送速度参数：%s" % description)
    table_set(
        ws,
        [
            {
                "address": address,
                "len": 8,
                "type": "float",
                "cmd": "write",
                "data": list(values),
            }
        ],
    )


def set_profile_before_route_to_30(ws, context):
    """下发任何以30点为终点的路线前，先写用户指定的两组参数。"""
    print("\n%s：下一段路线以30点为终点，先切换进入30点的参数。" % context)
    send_speed_pair(ws, "610", (0.5, 0.5), "0x610=[0.5, 0.5]")
    send_speed_pair(ws, "618", (0.3, 0.3), "0x618=[0.3, 0.3]")


def set_profile_after_stopped_at_30(ws, context):
    """30点确认停车后，沿用参考代码中26点离开前的参数。"""
    print("\n%s：已经在30点停车，切换离开30点的参数。" % context)
    send_speed_pair(ws, "610", (1.0, 0.5), "0x610=[1.0, 0.5]")
    send_speed_pair(ws, "618", (0.3, 0.05), "0x618=[0.3, 0.05]")


# ---------------------------------------------------------------------------
# 九、货叉控制：到位即走，不固定等待8秒
# ---------------------------------------------------------------------------

def set_fork_height(ws, target_height, action_name):
    """车辆停车后，通过TABLE地址48写入货叉目标高度。"""
    print(
        "\n车辆已停车，发送%s命令：0x%s=%.3f m。"
        % (action_name, FORK_COMMAND_ADDRESS, target_height)
    )
    table_set(
        ws,
        [
            {
                "address": FORK_COMMAND_ADDRESS,
                "len": 4,
                "type": "float",
                "cmd": "write",
                "data": [target_height],
            }
        ],
    )


def wait_for_fork(
    ws,
    target_height,
    seconds,
    action_name,
    feedback_address,
    tolerance,
):
    """轮询货叉实际高度，读到位立即返回，超时则中止任务。

    与固定sleep不同，本函数在每轮中：
      1. 获取AGV状态并检查急停/轮锁；
      2. 从指定TABLE地址读取float高度；
      3. abs(当前高度-目标高度)<=容差时立即结束等待。
    """
    print(
        "%s命令已发送，最长等待%.1f秒；轮询0x%s，目标%.3f±%.3f m。"
        % (
            action_name,
            seconds,
            feedback_address,
            target_height,
            tolerance,
        )
    )
    deadline = time.time() + seconds
    last_remaining = None
    last_height = None

    while time.time() < deadline:
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            print("%s等待剩余%d秒。" % (action_name, remaining))
            last_remaining = remaining

        # 通信失败可以继续重试，但急停/轮锁异常不能被这里的异常处理吞掉。
        try:
            status = get_status(ws)
        except Exception as exc:
            print("读取AGV状态失败：%s（继续重试）" % exc)
        else:
            check_hard_safety(status)

        try:
            last_height = read_table_float(ws, feedback_address, timeout=1.0)
            print("当前货叉高度：%.4f m" % last_height)
            if abs(last_height - target_height) <= tolerance:
                print(
                    "检测到货叉已到位（%.4f m），不再等待。" % last_height
                )
                return
        except Exception as exc:
            print("读取货叉高度失败：%s（继续重试）" % exc)

        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))

    raise TimeoutError(
        "%s在%.0f秒内未到位；目标%.3f m，最后读数%s。任务已中止。"
        % (
            action_name,
            seconds,
            target_height,
            "未知" if last_height is None else "%.4f m" % last_height,
        )
    )


# ---------------------------------------------------------------------------
# 十、任务定义校验、打印与执行
# ---------------------------------------------------------------------------

def validate_task_definitions():
    """程序启动前校验三条完整路线和所有线段配置，防止代码笔误。"""
    for task in SHELF_TASKS:
        pickup = task["pickup"]

        reconstructed = [38, pickup, 38, 35, 30]
        reconstructed += task["loaded_after_30"][1:]
        reconstructed += task["return_to_30"][1:]
        reconstructed += [35, 38]

        if reconstructed != task["full_route"]:
            raise ValueError(
                "第%d个货架的分段路线与完整路线不一致。" % task["number"]
            )

        # 实际下发的五段路线。
        route_parts = [
            [38, pickup],
            [pickup, 38, 35, 30],
            task["loaded_after_30"],
            task["return_to_30"],
            [30, 35, 38],
        ]

        for nodes in route_parts:
            for start_id, end_id in zip(nodes, nodes[1:]):
                if start_id not in POINTS or end_id not in POINTS:
                    raise ValueError("路线使用了没有坐标的点。")
                get_segment_type(start_id, end_id)

            # 30只能是路线的起点或终点，不能处于中间。
            if 30 in nodes[1:-1]:
                raise ValueError("路线%s把30点作为了途中点。" % nodes)


def print_task_plan(tasks, feedback_address, fork_height, fork_wait):
    """运行前清晰打印路线、坐标和每条线段类型，方便人工复核。"""
    print("\n================ 三货架任务计划 ================")
    print("升叉高度：%.3f m（%.1f cm）" % (fork_height, fork_height * 100.0))
    print("降叉高度：%.3f m" % FORK_DOWN_HEIGHT)
    print("货叉高度回读地址：0x%s" % feedback_address)
    print("货叉最长等待：%.1f秒，到位立即继续" % fork_wait)
    print("终点停车判断：TABLE 0x211")
    print("激光屏蔽：调度工程负责；代码不读写0x162")

    for task in tasks:
        print("\n第%d个货架：" % task["number"])
        print("  取货点：%d，放货点：%d" % (task["pickup"], task["drop"]))
        print("  完整路线：%s" % "→".join(map(str, task["full_route"])))

        route_parts = [
            [38, task["pickup"]],
            [task["pickup"], 38, 35, 30],
            task["loaded_after_30"],
            task["return_to_30"],
            [30, 35, 38],
        ]
        for part_index, nodes in enumerate(route_parts, 1):
            print("  分段%d：%s" % (part_index, "→".join(map(str, nodes))))
            for start_id, end_id in zip(nodes, nodes[1:]):
                kind = (
                    "直线"
                    if get_segment_type(start_id, end_id) == ROUTE_STRAIGHT
                    else "曲线"
                )
                print("          %d→%d：%s" % (start_id, end_id, kind))

    print("\n点位坐标：")
    used_ids = sorted({node for task in tasks for node in task["full_route"]})
    for node_id in used_ids:
        pose = POINTS[node_id]
        print(
            "  %2d: x=% .9f, y=% .9f, t=% .9f"
            % (node_id, pose[0], pose[1], pose[2])
        )
    print("==================================================\n")


def add_phase(phases, shelf_number, name, seconds):
    phases.append(
        {
            "shelf": shelf_number,
            "name": name,
            "seconds": seconds,
        }
    )


def execute_shelf_task(ws, task, args, phases):
    """完整执行一个货架的五段路线和两次货叉动作。"""
    number = task["number"]
    pickup = task["pickup"]
    drop = task["drop"]

    print("\n\n##################################################")
    print("开始第%d个货架：38点出发，%d点取货，%d点放货。" % (number, pickup, drop))
    print("##################################################")

    # 第1段：38 -> 取货点。取货进入路线保持直线，货叉保持下降高度。
    seconds = execute_route(
        ws,
        [38, pickup],
        FORK_DOWN_HEIGHT,
        "第%d货架-分段1：38→%d取货" % (number, pickup),
        PICKUP_ROUTE_TIMEOUT,
    )
    add_phase(phases, number, "pickup_navigation", seconds)

    # 必须先确认已经进入取货点并停车，才允许升叉。
    fork_started = time.monotonic()
    set_fork_height(ws, args.fork_height, "第%d货架升叉" % number)
    wait_for_fork(
        ws,
        args.fork_height,
        args.fork_wait,
        "第%d货架升叉" % number,
        args.fork_feedback_address,
        args.fork_tolerance,
    )
    add_phase(phases, number, "fork_up", time.monotonic() - fork_started)

    # 第2段终点必须是30：下发前先写用户指定的0x610/0x618参数。
    set_profile_before_route_to_30(ws, "第%d货架去程" % number)
    seconds = execute_route(
        ws,
        [pickup, 38, 35, 30],
        args.fork_height,
        "第%d货架-分段2：%d→38→35→30（30为终点）" % (number, pickup),
        TRANSFER_ROUTE_TIMEOUT,
    )
    add_phase(phases, number, "loaded_to_30", seconds)

    # 30点已由0x211确认停车，切换参考26点的离开参数。
    set_profile_after_stopped_at_30(ws, "第%d货架去程" % number)

    # 第3段：30 -> 放货点，货叉保持0.05 m带货高度。
    seconds = execute_route(
        ws,
        task["loaded_after_30"],
        args.fork_height,
        "第%d货架-分段3：30→%d带货放货" % (number, drop),
        TRANSFER_ROUTE_TIMEOUT,
    )
    add_phase(phases, number, "loaded_30_to_drop", seconds)

    # 放货点确认停车后降叉。读到0.00 m附近才允许退出放货位。
    fork_started = time.monotonic()
    set_fork_height(ws, FORK_DOWN_HEIGHT, "第%d货架降叉" % number)
    wait_for_fork(
        ws,
        FORK_DOWN_HEIGHT,
        args.fork_wait,
        "第%d货架降叉" % number,
        args.fork_feedback_address,
        args.fork_tolerance,
    )
    add_phase(phases, number, "fork_down", time.monotonic() - fork_started)

    # 第4段同样以30点为真正终点，因此返回前再次写入指定参数。
    set_profile_before_route_to_30(ws, "第%d货架回程" % number)
    seconds = execute_route(
        ws,
        task["return_to_30"],
        FORK_DOWN_HEIGHT,
        "第%d货架-分段4：%d→30返回（30为终点）" % (number, drop),
        TRANSFER_ROUTE_TIMEOUT,
    )
    add_phase(phases, number, "empty_return_to_30", seconds)

    # 30点再次停车，切换离开参数后，最后返回38点。
    set_profile_after_stopped_at_30(ws, "第%d货架回程" % number)
    seconds = execute_route(
        ws,
        [30, 35, 38],
        FORK_DOWN_HEIGHT,
        "第%d货架-分段5：30→35→38返回" % number,
        TRANSFER_ROUTE_TIMEOUT,
    )
    add_phase(phases, number, "30_to_38_return", seconds)

    print("\n第%d个货架搬运完成，AGV已返回38点。" % number)


def clear_task(ws):
    """异常或人工取消时清除控制器当前任务。"""
    ws.send(json.dumps({"cmd": "clearTask"}))
    print("已发送clearTask。")


def save_timing_report(path, started_at, tasks, phases, completed, total_seconds, args):
    """保存各阶段耗时，方便现场比较提速前后的运行时间。"""
    report = {
        "completed": completed,
        "started_at": started_at,
        "shelves": [task["number"] for task in tasks],
        "routes": [task["full_route"] for task in tasks],
        "fork_up_height_m": args.fork_height,
        "fork_down_height_m": FORK_DOWN_HEIGHT,
        "fork_feedback_address": args.fork_feedback_address,
        "fork_max_wait_seconds": args.fork_wait,
        "fork_tolerance_m": args.fork_tolerance,
        "laser_masking": "scheduler_project; script_does_not_access_0x162",
        "phases": phases,
        "task_total_seconds": total_seconds,
        "recorded_phase_total_seconds": sum(item["seconds"] for item in phases),
    }
    with open(path, "w", encoding="utf-8") as file:
        json.dump(report, file, ensure_ascii=False, indent=2)
    print("计时报告已保存：%s" % path)


def parse_args():
    parser = argparse.ArgumentParser(
        description="三个货架：38点出发，36/34/37取货，10/6/1放货，每次在30点强制停车。"
    )
    parser.add_argument(
        "--url",
        default="ws://192.168.31.7:6060",
        help="AGV WebSocket地址，默认ws://192.168.31.7:6060",
    )
    parser.add_argument(
        "--fork-height",
        type=float,
        default=FORK_UP_HEIGHT,
        help="取货升叉高度，默认0.05 m",
    )
    parser.add_argument(
        "--fork-wait",
        type=float,
        default=DEFAULT_FORK_WAIT,
        help="货叉最长到位等待时间，默认60秒；到位后立即继续",
    )
    parser.add_argument(
        "--fork-tolerance",
        type=float,
        default=FORK_TOLERANCE,
        help="货叉到位容差，默认0.01 m",
    )
    parser.add_argument(
        "--fork-feedback-address",
        default=DEFAULT_FORK_FEEDBACK_ADDRESS,
        help="货叉实际高度回读地址，按参考代码默认28",
    )
    parser.add_argument(
        "--only-shelf",
        type=int,
        choices=(1, 2, 3),
        help="只运行指定的一个货架；不填则连续运行三个",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="只打印并校验路线，不连接AGV、不发送任何命令",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="跳过启动前人工回车确认（现场正式运行不建议使用）",
    )
    parser.add_argument(
        "--timing-report",
        default="agv_three_shelves_38_to_truck_timing.json",
        help="计时报告文件路径",
    )
    args = parser.parse_args()

    # 兼容用户输入28或0x28，实际下发给接口的都是"28"。
    address = str(args.fork_feedback_address).strip()
    if address.lower().startswith("0x"):
        address = address[2:]
    if not address:
        parser.error("--fork-feedback-address不能为空。")
    args.fork_feedback_address = address

    if args.fork_height <= FORK_DOWN_HEIGHT:
        parser.error("--fork-height必须大于0。")
    if args.fork_wait <= 0:
        parser.error("--fork-wait必须大于0。")
    if args.fork_tolerance <= 0:
        parser.error("--fork-tolerance必须大于0。")

    return args


def main():
    args = parse_args()
    validate_task_definitions()

    if args.only_shelf is None:
        tasks = SHELF_TASKS
    else:
        tasks = [
            task for task in SHELF_TASKS if task["number"] == args.only_shelf
        ]

    print_task_plan(
        tasks,
        args.fork_feedback_address,
        args.fork_height,
        args.fork_wait,
    )

    if args.dry_run:
        print("dry-run校验通过：没有连接AGV，也没有发送任何TABLE命令。")
        return

    if websocket is None:
        raise RuntimeError(
            "缺少websocket-client，请先执行：pip install websocket-client"
        )

    if not args.yes:
        input(
            "请确认：调度工程已配置激光屏蔽；38->34、38->37直线已验证；"
            "车辆周围无人无障碍；现场人员手持急停。确认后按回车开始，Ctrl+C取消：\n"
        )

    ws = websocket.create_connection(args.url, timeout=TABLE_TIMEOUT)
    any_route_started = False
    completed = False
    phases = []
    task_started = None
    started_at = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    exit_code = 0

    try:
        status = get_status(ws)
        pose = current_pose(status)
        print("当前坐标：x=%.3f, y=%.3f, t=%.3f" % pose)
        if not value_is_true(status.get("innavmap")):
            raise RuntimeError("AGV未进入地图定位状态，禁止启动。")
        check_hard_safety(status)
        validate_start(status)

        task_started = time.monotonic()
        any_route_started = True

        for task in tasks:
            execute_shelf_task(ws, task, args, phases)

        total_seconds = time.monotonic() - task_started
        completed = True

        print("\n全部指定货架任务完成，AGV已返回38点。")
        print(
            "自动任务总耗时：%.2f秒（%.2f分钟）。"
            % (total_seconds, total_seconds / 60.0)
        )
        print("\n阶段耗时：")
        for item in phases:
            print(
                "  货架%d %-28s %.2f秒"
                % (item["shelf"], item["name"], item["seconds"])
            )

    except KeyboardInterrupt:
        print("\n用户取消任务。")
        exit_code = 130
    except Exception as error:
        print("任务中止：%s" % error)
        exit_code = 1
    finally:
        total_seconds = (
            None if task_started is None else time.monotonic() - task_started
        )
        try:
            save_timing_report(
                args.timing_report,
                started_at,
                tasks,
                phases,
                completed,
                total_seconds,
                args,
            )
        except Exception as error:
            print("保存计时报告失败：%s" % error)

        if any_route_started and not completed:
            try:
                clear_task(ws)
            except Exception as error:
                print("发送clearTask失败：%s" % error)

        ws.close()

    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
