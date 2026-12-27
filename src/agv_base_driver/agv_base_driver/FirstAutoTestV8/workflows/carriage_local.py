"""Global entrance handoff and carriage-relative loading for turnaround pickup."""

import math

from ..carriage_local import LocalCarriageLocalizer, LocalRouteExecutor
from ..config import CONFIG, FORK_DOWN_HEIGHT, FORK_UP_HEIGHT, ROUTE_LINE_CURVE, ROUTE_STRAIGHT
from ..core.geometry import normalize_angle
from ..route_control import build_route, set_fixed_loading_route2_parameters
from ..table_api import set_fork_height, wait_for_fork


def _local_points(task, first_point20, carriage_yaw):
    """Project the already corrected global task into the scanned carriage axes."""
    base = CONFIG["point20_base"]
    origin_x = float(first_point20[0]) - (
        float(base["前后偏移"]) * math.cos(carriage_yaw)
        - float(base["横向偏移"]) * math.sin(carriage_yaw)
    )
    origin_y = float(first_point20[1]) - (
        float(base["前后偏移"]) * math.sin(carriage_yaw)
        + float(base["横向偏移"]) * math.cos(carriage_yaw)
    )
    c, s = math.cos(carriage_yaw), math.sin(carriage_yaw)
    points = {}
    nodes = (15, 16, 17, 18, 20) if int(task.box_index) == 2 else (16, 17, 18, 20)
    for node in nodes:
        point = getattr(task, f"point_{node}")
        if point is None:
            raise ValueError(f"第{task.box_index}箱缺少POINT_{node}")
        dx, dy = float(point[0]) - origin_x, float(point[1]) - origin_y
        points[node] = (dx * c + dy * s, -dx * s + dy * c,
                        normalize_angle(float(point[2]) - carriage_yaw))
    return points


def _validate_path(points, entry_pose):
    cfg = CONFIG["carriage_local"]
    length = float(CONFIG["CarriageLength"])
    width = float(CONFIG["CarriageWidth"])
    margin = float(cfg["boundary_margin_m"])
    half_width = float(cfg["loaded_half_width_m"])
    front = float(cfg["loaded_front_m"])
    rear = float(cfg["loaded_rear_m"])
    node_order = (15, 16, 17, 18, 20) if 15 in points else (16, 17, 18, 20)
    travel = [entry_pose.as_tuple(), *(points[node] for node in node_order)]
    if travel[0][0] <= max(point[0] for point in travel[1:]):
        raise ValueError("局部入口未位于所有进库引导点外侧")
    if abs(normalize_angle(entry_pose.yaw)) > math.radians(float(cfg["entry_yaw_tolerance_deg"])):
        raise ValueError("局部入口车头未朝向车门，禁止倒车进库")
    for node, point in (("入口", travel[0]), *((str(n), points[n]) for n in node_order)):
        x, y, yaw = point
        if not all(math.isfinite(value) for value in point):
            raise ValueError(f"局部节点{node}含无效坐标")
        lateral_radius = half_width * abs(math.cos(yaw)) + max(front, rear) * abs(math.sin(yaw))
        inward_radius = ((rear if math.cos(yaw) >= 0 else front) * abs(math.cos(yaw))
                         + half_width * abs(math.sin(yaw)))
        if x - inward_radius < margin or y - lateral_radius < margin or y + lateral_radius > width - margin:
            raise ValueError(f"局部节点{node}超出车厢通行范围")
        if node == "20" and x > length - margin:
            raise ValueError("POINT_20位于车门外")
        if abs(normalize_angle(yaw)) > math.radians(float(cfg["entry_yaw_tolerance_deg"])):
            raise ValueError(f"局部节点{node}车头航向不适合倒车进库")
    # The route is followed as short straight segments. Every interpolated
    # vehicle envelope must clear the front and side walls.
    for start, end in zip(travel, travel[1:]):
        count = max(1, math.ceil(math.hypot(end[0] - start[0], end[1] - start[1]) / 0.05))
        for step in range(count + 1):
            fraction = step / count
            x = start[0] + fraction * (end[0] - start[0])
            y = start[1] + fraction * (end[1] - start[1])
            yaw = normalize_angle(start[2] + fraction * normalize_angle(end[2] - start[2]))
            lateral_radius = half_width * abs(math.cos(yaw)) + max(front, rear) * abs(math.sin(yaw))
            inward_radius = ((rear if math.cos(yaw) >= 0 else front) * abs(math.cos(yaw))
                             + half_width * abs(math.sin(yaw)))
            if x - inward_radius < margin or y - lateral_radius < margin or y + lateral_radius > width - margin:
                raise ValueError("局部路线车体包络穿越车厢墙面")
    return points


def _actual_map_pose(actual_local, target_local, target_map, carriage_yaw):
    """Convert only the stopping residual for the existing camera bookkeeping."""
    dx, dy = actual_local.x - target_local[0], actual_local.y - target_local[1]
    c, s = math.cos(carriage_yaw), math.sin(carriage_yaw)
    return (target_map[0] + dx * c - dy * s,
            target_map[1] + dx * s + dy * c,
            normalize_angle(target_map[2] + normalize_angle(actual_local.yaw - target_local[2])))


def execute_local_box(ws, task, *, first_point20, carriage_yaw, forward_start,
                      timeout, recorder=None):
    """Stop at the map entrance, load locally, return there, then release 1202."""
    from .. import workflow

    cfg = CONFIG["carriage_local"]
    entry = tuple(float(value) for value in cfg["global_entry_pose"])
    set_fixed_loading_route2_parameters(ws)
    route = build_route([
        (2, forward_start, ROUTE_LINE_CURVE),
        (50, entry, ROUTE_STRAIGHT),
    ], fork_height=FORK_UP_HEIGHT, verbose=False)
    workflow._execute_route(
        ws, route, timeout, task.wait_mode, task.wait_left_flag,
        task.wait_right_flag, box_index=task.box_index, phase="local_global_entry",
        route_name="动态2点->车厢入口切换点", recorder=recorder,
    )
    points = _local_points(task, first_point20, carriage_yaw)
    localizer = LocalCarriageLocalizer(
        cfg, length_m=CONFIG["CarriageLength"], width_m=CONFIG["CarriageWidth"],
    )
    with LocalRouteExecutor(ws, localizer, cfg) as executor:
        frame = localizer.initialize(ws)
        _validate_path(points, frame.entry_pose)
        if recorder is not None:
            recorder.record_event(
                "carriage_local_handoff", box_index=task.box_index, phase="local_entry",
                actual=frame.entry_pose.as_tuple(),
                planned={f"POINT_{node}": point for node, point in points.items()},
            )
        node_order = (15, 16, 17, 18, 20) if int(task.box_index) == 2 else (16, 17, 18, 20)
        for node in node_order:
            actual = executor.execute_segment(points[node], reverse=True,
                                              label=f"POINT_{node}")
            if recorder is not None:
                recorder.record_event(
                    "carriage_local_arrival", box_index=task.box_index,
                    phase=f"local_point_{node}", planned=points[node],
                    actual=actual.as_tuple(),
                )
        # A stationary scan after unloading records the actual stop location.
        set_fork_height(ws, FORK_DOWN_HEIGHT)
        wait_for_fork(ws, 10, FORK_DOWN_HEIGHT)
        actual20 = localizer.read_pose(ws)
        return_order = (points[16], points[15]) if int(task.box_index) == 2 else (
            points[18], points[17], points[16]
        )
        executor.return_to_entry(frame.entry_pose, via=return_order, reverse=False)
    if recorder is not None:
        recorder.record_event(
            "carriage_local_exit", box_index=task.box_index, phase="local_exit",
            planned=frame.entry_pose.as_tuple(), message="已停车并释放1202控制",
        )
    return _actual_map_pose(actual20, points[20], task.point_20, carriage_yaw)


def run_carriage_local_workflow(ws, tasks, *, start_pose, timeout=3600.0,
                                recorder=None, carriage_yaw=None):
    """Preserve turnaround pickup and confirmation; replace only carriage travel."""
    from .turnaround import run

    return run(ws, tasks, start_pose=start_pose, timeout=timeout,
               recorder=recorder, carriage_yaw=carriage_yaw,
               local_navigation=True)
