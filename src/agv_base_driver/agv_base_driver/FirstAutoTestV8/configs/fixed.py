# 用途：独立定点六箱配置：取货点、放货基准和各段速度，供 fixed_main 使用。
"""独立定点取货流程配置。

该文件供 ``fixed_main`` 和独立定点测试使用，不改变正式的原地掉头流程配置。
距离单位为米，速度单位为米/秒，yaw单位为弧度。
"""

import math

from ._assemble import (
    FORK_HEIGHT_TOLERANCE,
    FORK_UP_HEIGHT,
    ROUTE_TIMEOUT,
)


# 扫描车厢前左角到第1箱POINT_20的局部偏移，单位为米，yaw单位为度。
# 默认值复用主config.py；定点模式以后只修改这里。
POINT20_BASE = {
    "前后偏移": 0.80,
    "横向偏移": 0.55,
    "yaw偏移": 0.0,
}


PLACEMENT_OFFSETS_FOLLOW_YAW = False
PLACEMENT_FIXED_AXIS_YAW = -math.pi

POINT_5 = (-2.97195,1.99041,1.53103)

PICKUP_POINTS = {
    1: (9, (-9.3262,-0.1317,0)),
    2: (10, (-9.32,-1.1267,0)),
    3: (6, (-10.712,-0.13,0)),
    4: (11, (-10.6862,-1.141,0)),
    5: (8, (-12.0862,-0.1267,0)),
    6: (12, (-12.0962,-1.141,0)),
}

PICKUP_APPROACH_POINTS = {
    23: (-5.00852,-1.1367,0),
    24: (-7.33729,-0.1317,0),
}

ROUTE_STRAIGHT = 0
ROUTE_LINE_CURVE = 2

# 这些参数是当前主配置中 fixed_route_parameters 的独立副本。
# 定点流程以后只需要修改本文件，不影响正式流程。
# 每组保留10项全局参数；节点速度可选，注释、删除或设为None时不写2F0。
# 启用节点速度后，在每个节点251前写2F0；该请求值独立于220上限。
ROUTE_PARAMETERS = {
    "pickup": {
        # "节点速度": 1.0,
        "最大速度": 1, "最大转向角时线速度": 1,
        "基本加速度": 1, "基本减速度": 0.5,
        "舵轮加速度": 0.7, "最大减速距离": 2,
        "一级减速距离": 1.5, "一级减速速度": 0.35,
        "二级减速距离": 0.4, "二级减速速度": 0.05,
    },
    "loading_route1": {
            "节点速度": 1,
            "最大速度": 1, "最大转向角时线速度": 0.6,
            "基本加速度": 2, "基本减速度": 4,
            "舵轮加速度": 1.0, "最大减速距离": 1.2,
            "一级减速距离": 0.2, "一级减速速度": 0.1,
            "二级减速距离": 0.1, "二级减速速度": 0.0,
     },
    "loading_route2": {
        # "节点速度": 1.0,
        "最大速度": 1, "最大转向角时线速度": 1.0,
        "基本加速度": 1.0, "基本减速度": 0.8,
        "舵轮加速度": 0.6, "最大减速距离": 1.8,
        "一级减速距离": 1.5, "一级减速速度": 0.45,
        "二级减速距离": 0.5, "二级减速速度": 0.05,
    },
    "return": {
        "节点速度": 0.8,
        "最大速度": 0.8, "最大转向角时线速度": 0.65,
        "基本加速度": 2.0, "基本减速度": 2.0,
        "舵轮加速度": 1.0, "最大减速距离": 1.2,
        "一级减速距离": 0.3, "一级减速速度": 0.2,
        "二级减速距离": 0.1, "二级减速速度": 0.0,
    },
    "final_return": {
        "节点速度": 2,
        "最大速度": 2, "最大转向角时线速度": 0.4,
        "基本加速度": 2.0, "基本减速度": 4.0,
        "舵轮加速度": 1.0, "最大减速距离": 1.0,
        "一级减速距离": 0.3, "一级减速速度": 0.3,
        "二级减速距离": 0.2, "二级减速速度": 0.0,
    },
}

FINAL_RETURN_NODE_ID = 57

ROUTE_TIMEOUT_SECONDS = float(ROUTE_TIMEOUT)
WAIT_MODE = "task"
MOTION_PARAMETER_READBACK_TIMEOUT = 1.0
MOTION_PARAMETER_READBACK_TOLERANCE = 1e-5
MOTION_PARAMETER_PRE_SPEED_SETTLE_SECONDS = 0.0
MOTION_PARAMETER_SETTLE_SECONDS = 0.0
ROUTE_ARRIVAL_POSITION_TOLERANCE_M = 0.05
ROUTE_ARRIVAL_YAW_TOLERANCE_RAD = math.radians(5.0)
ROUTE_ARRIVAL_TIMEOUT_SECONDS = 3.0
ROUTE_ARRIVAL_SAMPLE_INTERVAL_SECONDS = 0.1
ROUTE_ARRIVAL_STABLE_SAMPLES = 3
# 定点模式只记录路线终点位姿误差，不因距离/航向误差阻断后续动作。
ENFORCE_ROUTE_ARRIVAL_POSITION = False
USE_PLACEMENT_ANCHOR_CORRECTION = True

# 定点模式扫描、空载行驶和放货后的货叉高度。
FORK_INITIAL_HEIGHT = 0.03
FORK_HEIGHT_TOLERANCE = float(FORK_HEIGHT_TOLERANCE)

# 末箱到POINT_20放货后仍然降叉，然后沿final_return返回节点57。
FORK_PICKUP_HEIGHT = float(FORK_UP_HEIGHT)
FORK_UNLOAD_HEIGHT = FORK_INITIAL_HEIGHT


def pickup_node(box_index):
    """返回箱号对应的固定节点和坐标。"""
    try:
        node_id, point = PICKUP_POINTS[int(box_index)]
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("定点模式箱号必须为1到6") from exc
    return int(node_id), tuple(float(value) for value in point)


def pickup_approach_node(box_index):
    """返回箱号对应的23/24取货前置点。"""
    approach_node_id = 24 if int(box_index) % 2 else 23
    try:
        point = PICKUP_APPROACH_POINTS[approach_node_id]
    except KeyError as exc:
        raise ValueError(
            f"缺少定点模式取货前置点{approach_node_id}配置"
        ) from exc
    return approach_node_id, tuple(float(value) for value in point)


def validate():
    """校验定点配置，启动前调用。"""
    for name, value in {
        "MOTION_PARAMETER_PRE_SPEED_SETTLE_SECONDS": MOTION_PARAMETER_PRE_SPEED_SETTLE_SECONDS,
        "MOTION_PARAMETER_SETTLE_SECONDS": MOTION_PARAMETER_SETTLE_SECONDS,
    }.items():
        if not math.isfinite(float(value)) or not 0.0 <= float(value) <= 60.0:
            raise ValueError(f"{name}必须为0到60之间的有限秒数")
    for name, value in {
        "MOTION_PARAMETER_READBACK_TIMEOUT": MOTION_PARAMETER_READBACK_TIMEOUT,
        "MOTION_PARAMETER_READBACK_TOLERANCE": MOTION_PARAMETER_READBACK_TOLERANCE,
        "ROUTE_ARRIVAL_POSITION_TOLERANCE_M": ROUTE_ARRIVAL_POSITION_TOLERANCE_M,
        "ROUTE_ARRIVAL_YAW_TOLERANCE_RAD": ROUTE_ARRIVAL_YAW_TOLERANCE_RAD,
        "ROUTE_ARRIVAL_TIMEOUT_SECONDS": ROUTE_ARRIVAL_TIMEOUT_SECONDS,
        "ROUTE_ARRIVAL_SAMPLE_INTERVAL_SECONDS": ROUTE_ARRIVAL_SAMPLE_INTERVAL_SECONDS,
    }.items():
        if not math.isfinite(float(value)) or float(value) <= 0.0:
            raise ValueError(f"{name}必须为有限正数")
    if (not isinstance(ROUTE_ARRIVAL_STABLE_SAMPLES, int)
            or ROUTE_ARRIVAL_STABLE_SAMPLES < 2):
        raise ValueError("ROUTE_ARRIVAL_STABLE_SAMPLES必须为至少2的整数")
    required_point20_keys = {"前后偏移", "横向偏移", "yaw偏移"}
    if set(POINT20_BASE) != required_point20_keys:
        raise ValueError("POINT20_BASE必须包含前后偏移、横向偏移、yaw偏移")
    if any(float(value) < 0.0 for key, value in POINT20_BASE.items()
           if key != "yaw偏移"):
        raise ValueError("POINT20_BASE的前后/横向偏移不能为负数")
    for value in POINT20_BASE.values():
        if not isinstance(value, (int, float)):
            raise ValueError("POINT20_BASE参数必须是数字")
    if set(PICKUP_POINTS) != set(range(1, 7)):
        raise ValueError("PICKUP_POINTS必须完整包含1到6箱")
    if len(POINT_5) != 3:
        raise ValueError("POINT_5必须包含x、y、yaw")
    if set(PICKUP_APPROACH_POINTS) != {23, 24}:
        raise ValueError("PICKUP_APPROACH_POINTS必须包含23和24")
    if any(len(point) != 3 for point in PICKUP_APPROACH_POINTS.values()):
        raise ValueError("PICKUP_APPROACH_POINTS中的坐标必须包含x、y、yaw")
    required = {
        "最大速度", "最大转向角时线速度", "基本加速度", "基本减速度",
        "舵轮加速度", "最大减速距离", "一级减速距离", "一级减速速度",
        "二级减速距离", "二级减速速度",
    }
    for stage in (
        "pickup", "loading_route1", "loading_route2", "return",
        "final_return",
    ):
        values = ROUTE_PARAMETERS.get(stage)
        if (not isinstance(values, dict) or not required <= set(values)
                or set(values) - required - {"节点速度"}):
            raise ValueError(f"ROUTE_PARAMETERS缺少或多出{stage}参数")
        if any(not math.isfinite(float(value)) or float(value) < 0.0
               for key, value in values.items()
               if key != "节点速度" or value is not None):
            raise ValueError(f"{stage}参数必须为有限非负数")
        node_speed = values.get("节点速度")
        if node_speed is not None and (isinstance(node_speed, bool) or float(node_speed) <= 0):
            raise ValueError(f"{stage}节点速度必须为有限正数")
    return True
