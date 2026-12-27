"""Atomic, separately namespaced sessions. No legacy session import or migration."""
import json
import os
import re
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from .geometry import pose


def local_map_name(batch_id):
    match = re.fullmatch(r"([0-9]{6}_[0-9]{2,})_[0-9a-f]{32}", batch_id)
    if match:
        return match.group(1)
    if len(batch_id) == 39 and batch_id.startswith("d") and batch_id[1:7].isascii() and batch_id[1:7].isdigit():
        return batch_id[1:7]
    return batch_id if len(batch_id) == 6 and batch_id.isascii() and batch_id.isdigit() else "dm3d_" + batch_id


def matches_local_map(name, batch_id):
    return name in (local_map_name(batch_id), "dm3d_" + batch_id)


def is_local_map_name(name):
    return isinstance(name, str) and (name.startswith("dm3d_") or bool(re.fullmatch(r"[0-9]{6}_[0-9]{2,}", name)) or (len(name) == 6 and name.isascii() and name.isdigit()))


def next_daily_map_name(date, existing):
    if not re.fullmatch(r"[0-9]{6}", date):
        raise ValueError("地图日期必须为六位数字")
    occupied = set(existing)
    for index in range(1, 10000):
        candidate = f"{date}_{index:02d}"
        if candidate not in occupied:
            return candidate
    raise RuntimeError("当天地图编号已用完")


class WaitingForReturn(RuntimeError):
    """Operator-resolvable wait; CLI saves progress and returns exit code 3."""


@dataclass
class Session:
    owner: str = "DynamicMapping3D"
    version: int = 1
    batch_id: str = field(default_factory=lambda: uuid.uuid4().hex)
    phase: str = "NEW"
    last_good_phase: str = "NEW"
    global_map: str | None = None
    global_mode: str | None = None
    global_s: tuple | None = None
    global_s_3d: tuple | None = None
    local_map: str | None = None
    local_s: tuple | None = None
    local_e: tuple | None = None
    via_global: tuple | None = None
    via_local: tuple | None = None
    via_map: str | None = None
    boxes_completed: int = 0
    return_progress: str = "none"
    position_uncertain: bool = False
    error: str | None = None
    stationary: bool = False
    timestamps: dict = field(default_factory=dict)
    coordinate_sync: dict | None = None
    handoff: dict | None = None

    def save(self, path):
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_name(target.name + "." + uuid.uuid4().hex + ".tmp")
        temporary.write_text(json.dumps(asdict(self), ensure_ascii=False, indent=2), encoding="utf-8")
        os.replace(temporary, target)

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        if data.get("owner") != "DynamicMapping3D" or data.get("version") != 1:
            raise ValueError("不是本模块的session，拒绝读取旧模式的数据")
        if set(data) - set(cls.__dataclass_fields__):
            raise ValueError("session有未知字段")
        result = cls(**data)
        if result.handoff is not None:
            h = result.handoff
            if (not isinstance(h, dict) or h.get("batch_id") != result.batch_id
                    or h.get("local_map") != result.local_map or h.get("mode") != "ok_only"
                    or type(h.get("cycle")) is not int or not 1 <= h["cycle"] <= 6
                    or h.get("state") not in ("send_intent", "waiting", "completed", "failed")):
                raise ValueError("纯ok交接记录的批次、地图或阶段无效")
        sync = result.coordinate_sync
        if sync is not None:
            if (not isinstance(sync,dict) or sync.get("schema_version") != 1
                    or sync.get("batch_id") != result.batch_id
                    or sync.get("global_map") != result.global_map
                    or sync.get("local_map") != result.local_map):
                raise ValueError("坐标同步记录的版本、地图或批次不匹配")
        local_size = 3 if sync is not None else 6
        for key, size in (("global_s",3),("global_s_3d",6),("local_s",local_size),
                          ("local_e",local_size),("via_global",3),("via_local",3)):
            value = getattr(result, key)
            if value is not None:
                setattr(result,key,pose(value,size))
        if (result.global_mode not in (None,"2d","3d")
                or isinstance(result.boxes_completed,bool) or not isinstance(result.boxes_completed,int)
                or not 0 <= result.boxes_completed <= 6):
            raise ValueError("session中的定位模式或箱数无效")
        if result.local_map is not None and not matches_local_map(result.local_map, result.batch_id):
            raise ValueError("临时地图不属于本模块")
        phases = {"NEW","GLOBAL_RECORDED","MAPPING","MAP_SAVED","SWITCHING_LOCAL","LOCALIZED",
                  "WORKING","BOXES_DONE","RETURN_TO_P","RETURN_TO_S","AT_LOCAL_S",
                  "RESTORING_GLOBAL","GLOBAL_RESTORED","COMPLETED","WAITING_RETURN","WAITING_FRAME","FAILED"}
        if result.phase not in phases or not isinstance(result.stationary,bool) or not isinstance(result.position_uncertain,bool):
            raise ValueError("session状态无效")
        return result
