"""六箱业务的地图边界；不连接ROS、串口或建图模块。"""
from contextlib import contextmanager
from dataclasses import dataclass
import math
import threading
import fcntl
import os
import tempfile

from .models import Pose


@dataclass(frozen=True)
class SixBoxMapContext:
    frame: str = "global_map"
    map_name: str = ""
    batch_id: str = ""
    anchor_id: str = ""

    def __post_init__(self):
        if not isinstance(self.frame, str) or self.frame not in ("global_map", "batch_map"):
            raise ValueError("六箱地图frame必须为global_map或batch_map")
        if self.frame == "batch_map" and not all(
                isinstance(v, str) and v.strip()
                for v in (self.map_name, self.batch_id, self.anchor_id)):
            raise ValueError("本批地图必须绑定地图名、批次和可信转换锚点")


@dataclass(frozen=True)
class SixBoxReturnGoals:
    """next_box=2..6的五个目标，均属于context；yaw为到站调头前。"""
    context: SixBoxMapContext
    poses: tuple

    def __post_init__(self):
        if not isinstance(self.context, SixBoxMapContext):
            raise ValueError("退回目标必须绑定SixBoxMapContext")
        if len(self.poses) != 5:
            raise ValueError("六箱必须提供下一箱2到6的五个退回目标")
        converted = []
        for value in self.poses:
            try:
                values = tuple(value)
                if len(values) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                                           or not math.isfinite(v) for v in values):
                    raise ValueError
                converted.append(Pose.from_value(values).as_tuple())
            except (TypeError, ValueError, OverflowError) as exc:
                raise ValueError("退回目标必须为有限数值(x,y,yaw)") from exc
        object.__setattr__(self, "poses", tuple(converted))

    def for_next_box(self, next_box):
        if type(next_box) is not int or next_box not in range(2, 7):
            raise ValueError("下一箱号必须为2到6")
        return self.poses[next_box - 2]

    @classmethod
    def from_global_config(cls, raw, context=None):
        from .configuration import turnaround_return_pose
        context = context or SixBoxMapContext()
        if context.frame != "global_map":
            raise ValueError("全局配置只能生成全局目标；先计算全局X偏移，再由建图层转换")
        return cls(context, tuple(turnaround_return_pose(i, raw) for i in range(2, 7)))


# 覆盖扫描到57点收尾。外层业务入口和底层执行允许同线程嵌套。
_batch_lock = threading.RLock()
_batch_depth = threading.local()
BATCH_LOCK_PATH = os.path.join(tempfile.gettempdir(), "agv_six_box_batch.lock")


@contextmanager
def six_box_batch_guard():
    if not _batch_lock.acquire(blocking=False):
        raise RuntimeError("六箱整批正在执行，拒绝重复启动")
    stream = None
    entered = False
    try:
        depth = getattr(_batch_depth, "value", 0)
        if depth == 0:
            # 保留锁文件本身，避免unlink产生两个inode而失去跨进程互斥。
            stream = open(BATCH_LOCK_PATH, "a+")
            try:
                fcntl.flock(stream.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("另一进程正在执行六箱，拒绝重复启动") from exc
        _batch_depth.value = depth + 1
        entered = True
        yield
    finally:
        if entered:
            _batch_depth.value -= 1
        if stream is not None:
            stream.close()
        _batch_lock.release()
