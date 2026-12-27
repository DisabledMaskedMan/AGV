"""Pure SE(2) geometry. Device-bound data uses FramedData, never naked tuples."""
import copy
from dataclasses import dataclass, field, replace
import hashlib
import json
import math

from FirstAutoTestV8.core.geometry import normalize_angle, transform_point as _pose_transform


def numbers(value, size):
    if not isinstance(value, (tuple, list)) or len(value) != size:
        raise ValueError("坐标字段数量错误")
    if any(isinstance(v, bool) for v in value):
        raise ValueError("坐标不能为布尔值")
    result = tuple(float(v) for v in value)
    if not all(math.isfinite(v) for v in result):
        raise ValueError("坐标必须是有限数字")
    return result


def pose2(value):
    x, y, yaw = numbers(value, 3)
    return x, y, normalize_angle(yaw)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, ensure_ascii=False,
                                     allow_nan=False, separators=(",", ":")).encode()).hexdigest()


@dataclass(frozen=True)
class FrameRef:
    map_id: str
    batch_id: str

    def __post_init__(self):
        if any(not isinstance(v, str) or not v.strip() for v in (self.map_id, self.batch_id)):
            raise ValueError("地图ID和批次不能为空")


@dataclass(frozen=True)
class FramedData:
    data_id: str
    frame: FrameRef
    kind: str
    value: object
    original: object = None
    history: tuple = field(default_factory=tuple)

    def __post_init__(self):
        if not isinstance(self.data_id, str) or not self.data_id.strip():
            raise ValueError("点位原始ID不能为空")
        if not isinstance(self.frame, FrameRef):
            raise ValueError("缺少坐标系身份")
        object.__setattr__(self, "value", copy.deepcopy(self.value))
        object.__setattr__(self, "original", copy.deepcopy(self.value if self.original is None else self.original))
        object.__setattr__(self, "history", tuple(self.history))

    def to_dict(self):
        return dict(data_id=self.data_id, frame=dict(map_id=self.frame.map_id, batch_id=self.frame.batch_id),
                    kind=self.kind, value=copy.deepcopy(self.value), original=copy.deepcopy(self.original),
                    history=list(self.history))

    @classmethod
    def from_dict(cls, data):
        return cls(data["data_id"], FrameRef(**data["frame"]), data["kind"], data["value"],
                   data.get("original"), tuple(data.get("history", ())))


@dataclass(frozen=True)
class MapTransform2D:
    source: FrameRef
    target: FrameRef
    translation: tuple
    angle: float
    version: str

    def __post_init__(self):
        if not isinstance(self.source, FrameRef) or not isinstance(self.target, FrameRef):
            raise ValueError("变换缺少地图身份")
        if self.source == self.target or self.source.batch_id != self.target.batch_id:
            raise ValueError("变换源目标相同或批次不同")
        object.__setattr__(self, "translation", numbers(self.translation, 2))
        object.__setattr__(self, "angle", pose2((0, 0, self.angle))[2])
        if not isinstance(self.version, str) or not self.version:
            raise ValueError("缺少变换版本")

    @classmethod
    def from_pose_pair(cls, source_pose, target_pose, source, target, *, version=None):
        a, b = pose2(source_pose), pose2(target_pose)
        angle = normalize_angle(b[2]-a[2])
        c, s = math.cos(angle), math.sin(angle)
        translation = (b[0]-c*a[0]+s*a[1], b[1]-s*a[0]-c*a[1])
        version = version or digest([source.__dict__, target.__dict__, a, b])
        return cls(source, target, translation, angle, version)

    def inverse(self):
        x, y = self.translation
        c, s = math.cos(self.angle), math.sin(self.angle)
        return MapTransform2D(self.target, self.source, (-c*x-s*y, s*x-c*y), -self.angle, self.version)

    # These tuple functions are mathematical primitives. Application boundaries
    # must use apply(), which validates provenance and prevents double conversion.
    def transform_pose(self, value):
        return _pose_transform(pose2(value), (0, 0, 0), (*self.translation, self.angle))

    def transform_point(self, value):
        x, y = numbers(value, 2)
        return self.transform_pose((x, y, 0))[:2]

    def transform_direction(self, value):
        return normalize_angle(pose2((0, 0, value))[2]+self.angle)

    def rotate_vector(self, value):
        x, y = numbers(value, 2)
        c, s = math.cos(self.angle), math.sin(self.angle)
        return c*x-s*y, s*x+c*y

    def transform_node(self, node):
        from FirstAutoTestV8.core.models import Pose, RouteNode
        if not isinstance(node, RouteNode):
            raise ValueError("需要RouteNode")
        return replace(node, pose=Pose(*self.transform_pose(node.pose.as_tuple())))

    def transform_route(self, route):
        from FirstAutoTestV8.core.models import RoutePlan, RouteNode
        if isinstance(route, RoutePlan):
            return replace(route, nodes=tuple(self.transform_node(n) for n in route.nodes))
        if not isinstance(route, (list, tuple)) or not route:
            raise ValueError("路线不能为空")
        if all(isinstance(n, RouteNode) for n in route):
            return tuple(self.transform_node(n) for n in route)
        # Preserve all optional TABLE rows, order, actions, heights and speeds.
        result = copy.deepcopy(list(route))
        count = 0
        for row in result:
            if not isinstance(row, dict) or "address" not in row:
                raise ValueError("路线不是完整TABLE写入列表")
            if int(str(row["address"]), 16) == 0x260:
                values = row.get("data")
                if not isinstance(values, (list, tuple)) or len(values) < 4:
                    raise ValueError("路线260缺少坐标或货叉高度")
                row["data"] = [*self.transform_pose(values[:3]), *copy.deepcopy(values[3:])]
                count += 1
        if not count:
            raise ValueError("路线没有260坐标")
        return result

    def apply(self, item):
        if not isinstance(item, FramedData) or item.frame != self.source:
            raise ValueError("变换方向、地图ID、批次不匹配，或点位已转换")
        operations = {"pose": self.transform_pose, "point": self.transform_point,
                      "direction": self.transform_direction, "vector": self.rotate_vector,
                      "route": self.transform_route, "geometry": copy.deepcopy}
        if item.kind not in operations:
            raise ValueError("未知坐标类型："+item.kind)
        return FramedData(item.data_id, self.target, item.kind, operations[item.kind](item.value),
                          item.original, (*item.history, dict(version=self.version,
                          source=self.source.map_id, target=self.target.map_id)))

    def to_dict(self):
        return dict(source=self.source.__dict__, target=self.target.__dict__,
                    translation=self.translation, angle=self.angle, version=self.version)

    @classmethod
    def from_dict(cls, value):
        return cls(FrameRef(**value["source"]), FrameRef(**value["target"]),
                   value["translation"], value["angle"], value["version"])
