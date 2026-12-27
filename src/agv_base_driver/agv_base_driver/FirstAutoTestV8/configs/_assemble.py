# 用途：程序组装层：合并配置、维护运行时初值和旧接口派生键；日常调参请查 README.md。
"""兼容组装层：运行时字段、协议常量和旧接口的派生值。"""

from .operation import OPERATION as _OPERATION
from .safety import SAFETY as _SAFETY
from .scan import SCAN as _SCAN
from .layout import LAYOUT as _LAYOUT
from .motion import (
    MOTION as _MOTION,
    FORK_HEIGHT,
    FORK_UP_HEIGHT,
    FORK_DOWN_HEIGHT,
    FORK_HEIGHT_TOLERANCE,
)
from .rotation import ROTATION as _ROTATION, ROTATION_CONFIG
from .experimental import EXPERIMENTAL as _EXPERIMENTAL, DYNAMIC_SINGLE_BOX

import numpy as np
from shapely.geometry import LineString


# 以下雷达字段由扫描流程更新，请勿手动填写。
_RUNTIME = {
    "CarriageAngle": 0.0,
    "CarriageLength": 0.0,
    "CarriageWidth": 0.0,
    "range_min": 0.0,
    "range_max": 0.0,
    "angle_start": 0.0,
    "increment": 0.0,
    "range_min4": 0.0,
    "range_max4": 0.0,
    "angle_start4": 0.0,
    "increment4": 0.0,
    "readed_param": False,
}


# 所有旧入口读取同一个 CONFIG；各配置字典中的嵌套值保留原引用。
CONFIG = {}
for _section in (_OPERATION, _SAFETY, _SCAN, _LAYOUT, _MOTION, _ROTATION, _EXPERIMENTAL, _RUNTIME):
    _duplicates = CONFIG.keys() & _section.keys()
    if _duplicates:
        raise ValueError(f"配置字段重复：{sorted(_duplicates)}")
    CONFIG.update(_section)

# ============================================================================
# 9. 地图固定点和机器人几何（不属于 CONFIG 字典）
# ============================================================================
ROBOT_VERTICES = np.array([[0.18, -0.5], [0.18, 0.5], [-1.70, 0.5], [-1.70, -0.5]], dtype=float)
LEFT_EDGE = LineString([ROBOT_VERTICES[1], ROBOT_VERTICES[2]])
RIGHT_EDGE = LineString([ROBOT_VERTICES[3], ROBOT_VERTICES[0]])

POINT_5 = (5.77757, -2.22915, -1.5708)
# 相机/手动模式拍照点。fixed模式使用下方独立的FIXED_POINT_4。
POINT_4 = (6.2225, 1.53981, -3.099)
POINT_21 = (3.02084, -0.583914, 0.0)

# 定点模式专用取货区点位。保留上面的旧POINT_4，避免改变
# 手动模式和相机模式的既有地图配置。
FIXED_POINT_4 = (7.65237, 1.12892, -3.099)
FIXED_POINT_7 = (7.6077, 2.178, -3.099)
FIXED_POINT_13 = (5.7776, -0.7292, -1.5708)
FIXED_PICKUP_NODE_IDS = (9, 10, 6, 11, 8, 12)

# ============================================================================
# 10. 系统常量、运行记录和货叉参数
# ============================================================================
ACTION_NONE = 6
ROUTE_STRAIGHT = 0
# TABLE路线类型2：直线+圆弧。
ROUTE_CURVE = 2
ROUTE_LINE_CURVE = 2
POINT_START = 0
POINT_MIDDLE = 1
POINT_END = 3
TABLE_TIMEOUT = 8.0
ROUTE_TIMEOUT = 360.0
STATUS_INTERVAL = 0.5
# ============================================================================
# 11. 兼容旧调用的自动生成键（不要直接修改）
# 以下参数由上面的正式配置自动生成；如需调整，请修改正式配置。
# ============================================================================
_legacy_layout = CONFIG["box_layouts"]["three_rows_two_cols"]
SIX_BOX_RIGHT_OFFSETS = tuple(
    _legacy_layout["箱位中心偏移"][index]["横向"] for index in range(1, 7)
)
THREE_BOX_RIGHT_OFFSETS = SIX_BOX_RIGHT_OFFSETS[:3]
CONFIG["first_point_delX"] = CONFIG["point20_base"]["前后偏移"]
CONFIG["first_point_delY"] = CONFIG["point20_base"]["横向偏移"]
CONFIG["stack_box_longitudinal_offset"] = _legacy_layout["箱位中心偏移"][4]["前后"]
