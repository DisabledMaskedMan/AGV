"""Shared, read-only carriage geometry for the live and offline previews."""
from dataclasses import dataclass, replace
import math

from ..lidar import offset_point_by_carriage_axes

POINTS = (16, 17, 18, 20)


def local_xy(scan, point):
    """Map position to carriage coordinates measured from front left."""
    theta = scan.carriage_angle
    c, s = math.cos(theta), math.sin(theta)
    dx, dy = point[0] - scan.front_left[0], point[1] - scan.front_left[1]
    return (dx*c + dy*s, -dx*s + dy*c)


def layout_algorithm(config):
    value = config.get("六箱定位算法", 1)
    if type(value) is not int or value not in (1, 2):
        raise ValueError("六箱定位算法必须是整数 1 或 2")
    return value


def front_geometry(scan):
    left = scan.front_left
    width = scan.carriage_width
    if left is None or not math.isfinite(width) or width <= 0:
        raise ValueError("缺少有效左前角或拟合宽度，无法推算前墙中点")
    right = offset_point_by_carriage_axes(left, scan.carriage_angle, 0., width)
    mid = tuple((a+b)/2 for a, b in zip(left, right))
    return left, mid, right


# 预览只提示，不移动布局。1 nm 容差用于消除旋转投影的浮点残差。
SIDE_NOTICE_M = 0.03
EPS_M = 1e-9


def _switch(config, name):
    value = config.get(name, False)
    if type(value) is not bool:
        raise ValueError(f"{name}必须是布尔值 True 或 False")
    return value


def per_box_gaps(config):
    """Return six ordered gaps in metres, or None for legacy snapshots."""
    if not _switch(config, "逐箱中线定位生效"):
        return None
    values = config.get("各箱地脚距中线间隙_cm")
    if not isinstance(values, dict) or len(values) != 6 or any(
            type(k) not in (int, str) or str(k) not in ("1", "2", "3", "4", "5", "6")
            for k in values):
        raise ValueError("各箱地脚距中线间隙_cm 必须按箱号 1～6 各配置一次")
    gaps = []
    for i in range(1, 7):
        value = values.get(i, values.get(str(i)))
        if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
            raise ValueError(f"第{i}箱地脚距中线间隙_cm 必须为有限非负数")
        gaps.append(value / 100)
    return tuple(gaps)


def foot_geometry(config):
    width = float(config["笼车地脚外宽"])
    gaps = per_box_gaps(config)
    gap = gaps[0] if gaps else float(config["地脚距中线间隙_cm"]) / 100
    if not math.isfinite(width) or width <= 0 or not math.isfinite(gap) or gap < 0:
        raise ValueError("笼车地脚外宽应为正数，地脚距中线间隙应为非负数，均需有限")
    return width, gap


def clearance_status(distance):
    if distance <= EPS_M:
        return "不可用（接触或重叠）"
    if distance < SIDE_NOTICE_M - EPS_M:
        return "注意（侧墙间隙不足 3 cm）"
    return "侧墙间隙达标"


def foot_clearances(scan, tasks, width):
    """Local transverse margins, in metres, for parallel cages centred on point 20."""
    front_geometry(scan)
    if not math.isfinite(width) or width <= 0:
        raise ValueError("地脚外宽无效")
    margins = []
    for task in tasks:
        y = local_xy(scan, task.point_20)[1]
        if not math.isfinite(y):
            raise ValueError("箱位横坐标无效")
        left, right = y - width/2, scan.carriage_width - y - width/2
        margins.append(tuple(0. if abs(v) <= EPS_M else v for v in (left, right)))
    return margins


def layout_status(margins, carriage_width):
    # 每排两箱。外宽改大后还需区分同排地脚互碰与侧墙接触。
    status = clearance_status(min(min(pair) for pair in margins))
    for left, right in zip(margins[::2], margins[1::2]):
        if left[1] + right[0] - carriage_width <= EPS_M:
            return "不可用（同排地脚接触或重叠）"
    return status


@dataclass(frozen=True)
class RearReference:
    # None means the pair was not measured reliably. Zero is a valid flush edge.
    left_m: float | None = None
    right_m: float | None = None
    gap_m: float | None = None

    @property
    def use_door(self):
        return self.gap_m is not None

    @property
    def measured(self):
        return self.left_m is not None and self.right_m is not None

    @property
    def mode(self):
        return "门框中线" if self.use_door else "原第一箱相对偏移"

    @property
    def shift_m(self):
        return (self.left_m - self.right_m) / 2 if self.measured else None

    def opening(self, scan):
        if self.measured:
            return scan.carriage_width - self.left_m - self.right_m
        return None

    def side_gaps(self, left, right):
        # Both values come from the same reference. Never mix one jamb and one wall.
        if not self.measured:
            return left, right
        return left - self.left_m, right - self.right_m


def rear_reference(scan, offsets, door):
    """Select a reference from this scan only, before any coordinate rounding."""
    if (not isinstance(door, dict) or door.get("width_m") != scan.carriage_width
            or door.get("length_m") != scan.carriage_length):
        return RearReference()
    left, right = door.get("left_m"), door.get("right_m")
    if any(isinstance(v, bool) or not isinstance(v, (float, int))
           or not math.isfinite(v) or v < 0 for v in (left, right)):
        return RearReference()
    if left + right >= scan.carriage_width:
        return RearReference()
    if per_box_gaps(offsets) or not bool(offsets.get("第三排门框定位生效", True)):
        return RearReference(left, right)
    threshold = float(offsets.get("门框突出判定阈值_cm", 2.0)) / 100
    if not math.isfinite(threshold) or threshold <= 0:
        raise ValueError("门框突出判定阈值须为正的有限数值")
    if max(left, right) < threshold:
        return RearReference(left, right)
    gap = float(offsets.get("第5箱地脚距门框中线间隙_cm", 2.0)) / 100
    if not math.isfinite(gap) or gap < 0:
        raise ValueError("第5箱地脚距门框中线间隙须为非负有限数值")
    return RearReference(left, right, gap)


def _translate_task(task, dx, dy):
    def shifted(p):
        return None if p is None else (p[0]+dx, p[1]+dy, p[2])

    return replace(task, **{f"point_{i}": shifted(getattr(task, f"point_{i}"))
                            for i in (15, *POINTS)})


def centered_tasks(scan, original, offsets, *, rear=None):
    """Place the front row, then optionally re-anchor the last pair laterally."""
    if [t.box_index for t in original] != list(range(1, 7)):
        raise ValueError("需要按顺序排列的六箱任务")
    _, mid, _ = front_geometry(scan)
    width, gap = foot_geometry(offsets)
    x = float(offsets["前后偏移"])
    if not math.isfinite(x):
        raise ValueError("前后偏移必须为有限数值")
    gaps = per_box_gaps(offsets)
    if gaps:
        # The caller has already rotated every point into the selected axis.
        # Preserve the row depths and translate each complete approach rigidly.
        c, s = math.cos(scan.carriage_angle), math.sin(scan.carriage_angle)
        dx = x - local_xy(scan, original[0].point_20)[0]
        tasks = []
        for task, gap_i in zip(original, gaps):
            sign = -1 if task.box_index % 2 else 1
            y = scan.carriage_width / 2 + sign * (width / 2 + gap_i)
            dy = y - local_xy(scan, task.point_20)[1]
            tasks.append(_translate_task(task, c*dx - s*dy, s*dx + c*dy))
        return tasks
    first = offset_point_by_carriage_axes(
        mid, scan.carriage_angle, x, -(width/2 + gap))
    dx, dy = (first[i] - original[0].point_20[i] for i in (0, 1))
    tasks = [_translate_task(t, dx, dy) for t in original]
    if rear is not None and rear.use_door:
        # Replace the old Y5 rather than adding the former -2 cm correction.
        # A common displacement preserves the configured 6-to-5 spacing and all headings.
        target_y5 = scan.carriage_width/2 + rear.shift_m - width/2 - rear.gap_m
        delta = target_y5 - local_xy(scan, tasks[4].point_20)[1]
        du = -math.sin(scan.carriage_angle)*delta
        dv = math.cos(scan.carriage_angle)*delta
        tasks[4:] = [_translate_task(t, du, dv) for t in tasks[4:]]
    return tasks
