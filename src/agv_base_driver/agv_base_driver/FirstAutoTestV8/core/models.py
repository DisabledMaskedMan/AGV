"""路线、箱位、扫描和相机业务对象。

这些对象不依赖 ROS、WebSocket 或全局运行状态，便于仿真、日志和单元
测试复用。兼容层仍可把它们转换成旧版 tuple、dict 和 TABLE write-list。
"""

from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Tuple


PoseTuple = Tuple[float, float, float]


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def as_tuple(self) -> PoseTuple:
        return (float(self.x), float(self.y), float(self.yaw))

    @classmethod
    def from_value(cls, value: Any) -> "Pose":
        if isinstance(value, cls):
            return value
        if isinstance(value, Mapping):
            return cls(float(value["x"]), float(value["y"]), float(value["yaw"]))
        x, y, yaw = value
        return cls(float(x), float(y), float(yaw))

    def __iter__(self):
        return iter(self.as_tuple())


@dataclass(frozen=True)
class RouteNode:
    node_id: int
    pose: Pose
    route_type: int = 0
    point_type: Optional[int] = None
    fork_height: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "node_id", int(self.node_id))
        object.__setattr__(self, "pose", Pose.from_value(self.pose))
        object.__setattr__(self, "route_type", int(self.route_type))


@dataclass(frozen=True)
class RoutePlan:
    """一段待执行路线；route_type 表示当前节点到下一节点。"""

    name: str = ""
    phase: str = ""
    nodes: Tuple[RouteNode, ...] = field(default_factory=tuple)
    wait_policy: str = "route"
    motion_profile: Optional[str] = None
    fork_height: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "nodes", tuple(self.nodes))

    @property
    def node_ids(self):
        return tuple(node.node_id for node in self.nodes)

    def validate(self) -> "RoutePlan":
        if not self.nodes:
            raise ValueError("路线至少需要一个节点")
        for node in self.nodes:
            if node.route_type not in (0, 2):
                raise ValueError("TABLE路线类型只能是0（直线）或2（直线+圆弧）")
        return self

    def as_tuples(self):
        """兼容旧路线构造器的 ``(node, pose, route_type)`` 序列。"""
        return tuple((node.node_id, node.pose.as_tuple(), node.route_type)
                     for node in self.nodes)


@dataclass(frozen=True)
class BoxTask:
    point_20: PoseTuple
    point_18: PoseTuple
    point_17: PoseTuple
    point_16: PoseTuple
    right_offset: float = 0.0
    point18_lateral_offset: Optional[float] = None
    point16_lateral_offset: Optional[float] = None
    box_index: int = 1
    approach_mode: str = "right_wall_pid"
    point16_to_17_route_type: int = 0
    point17_to_18_route_type: int = 0
    wait_mode: str = "radar"
    wait_left_flag: bool = True
    wait_right_flag: bool = False
    point_15: Optional[PoseTuple] = None

    def __post_init__(self):
        for name in ("point_20", "point_18", "point_17", "point_16"):
            object.__setattr__(self, name, Pose.from_value(getattr(self, name)).as_tuple())
        if self.point_15 is not None:
            object.__setattr__(self, "point_15", Pose.from_value(self.point_15).as_tuple())
        object.__setattr__(self, "box_index", int(self.box_index))


@dataclass(frozen=True)
class CameraPickupPose:
    rack_index: int
    prepoint_5: PoseTuple
    pickup_point_1: PoseTuple
    raw_message: str = ""
    protocol: object = None
    sequence: object = None
    rack_name: object = None
    agv_b_y_m: Optional[float] = None

    def __post_init__(self):
        object.__setattr__(self, "rack_index", int(self.rack_index))
        object.__setattr__(self, "prepoint_5", Pose.from_value(self.prepoint_5).as_tuple())
        object.__setattr__(self, "pickup_point_1", Pose.from_value(self.pickup_point_1).as_tuple())
        if self.agv_b_y_m is not None:
            object.__setattr__(self, "agv_b_y_m", float(self.agv_b_y_m))


@dataclass(frozen=True)
class CarriageScanResult:
    """一次车厢扫描的不可变结果，不写入全局配置。"""

    point_20: PoseTuple
    carriage_length: float
    carriage_width: float
    carriage_angle: float
    scan_pose: PoseTuple
    front_left: Optional[Tuple[float, float]] = None
    wall_reference: Optional[Mapping[str, Any]] = None

    def __post_init__(self):
        object.__setattr__(self, "point_20", Pose.from_value(self.point_20).as_tuple())
        object.__setattr__(self, "scan_pose", Pose.from_value(self.scan_pose).as_tuple())
        object.__setattr__(self, "carriage_length", float(self.carriage_length))
        object.__setattr__(self, "carriage_width", float(self.carriage_width))
        object.__setattr__(self, "carriage_angle", float(self.carriage_angle))
        if self.front_left is not None:
            import math
            corner = tuple(float(v) for v in self.front_left)
            if len(corner) != 2 or not all(math.isfinite(v) for v in corner):
                raise ValueError("车厢前左角必须是两个有限数值")
            object.__setattr__(self, "front_left", corner)


class CameraRowSession:
    """整排相机坐标缓存：同一排只应成功接收一次。"""

    def __init__(self):
        self.rows = {}

    def get(self, box_index):
        return self.rows.get((int(box_index) - 1) // 2 + 1, {}).get(int(box_index))

    def store(self, row_index, poses):
        row_index = int(row_index)
        if row_index in self.rows:
            raise ValueError(f"相机第{row_index}排坐标重复收到")
        self.rows[row_index] = dict(poses)
