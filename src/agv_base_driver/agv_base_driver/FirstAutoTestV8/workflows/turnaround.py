"""全局地图六箱原地调头流程及独立的局部建图实验兼容入口。

正式模式 handshake_turnaround / manual_turnaround 复用扫描放货布局，
每次取货后调头进库，按下一箱号退回车外配置点再调头交接。
"""

import math
import json
import re
import time
from dataclasses import replace
from typing import Iterable

from .. import runtime
from ..config import (
    CONFIG, FORK_DOWN_HEIGHT, FORK_HEIGHT, FORK_UP_HEIGHT,
    POINT_END, POINT_MIDDLE, POINT_START, ROUTE_STRAIGHT,
    ROUTE_TIMEOUT,
)
from ..lidar import normalize_angle, point_from_line_distances
from ..core.geometry import reversed_heading_towards
from ..core.models import RouteNode
from ..control.motion import get_node_speed
from ..control.entry_voice import entry_warning
from ..control import fork_motion
from ..core.moving_fork import MovingForkMonitor
from ..route_control import build_route, rotate_in_place_to_yaw
from ..table_api import get_agv_status
from ..route_control import (
    set_AGV_vel,
    # 旧名称保留为测试及外部调用的兼容导入；50点流程不再调用它们。
    set_loading_motion_parameters,
    set_return_motion_parameters,
    set_camera_final_return_parameters,
    set_fixed_final_return_parameters,
    set_fixed_approach_parameters,
    set_fixed_loading_route1_parameters,
    set_fixed_loading_route2_parameters,
    set_fixed_return_parameters,
)
from ..table_api import set_fork_height, wait_for_fork
from ..core import terminal


# 最近一次正式扫描日志中的原始车厢前左角和车厢方向。
# 离线模拟必须先从这个角点按 point20_base 重算基础 POINT_20，不能把已经
# 算好的 POINT_20 再当成原始角点使用。该样例来自 run_20260926_105727.json。
_DEFAULT_RADAR_FRONT_LEFT = (8.540530695736537, 0.6264269812836081)
_DEFAULT_RADAR_CARRIAGE_YAW = -3.1338370242933795
_DEFAULT_RADAR_CARRIAGE_LENGTH = 4.2
_DEFAULT_RADAR_TURNAROUND_START = (0.73646486, 3.878375, 1.5817077)
_DEFAULT_POINT_50 = (2.89281, 0.0778256, 0.079257)
POINT_50 = tuple(CONFIG.get("turnaround_point_50", _DEFAULT_POINT_50))


def reverse_yaw(forward_yaw):
    """返回路线正向航向对应的反向航向。"""
    return normalize_angle(float(forward_yaw) + math.pi)


def _pose(value):
    if isinstance(value, dict):
        value = (value["x"], value["y"], value["yaw"])
    result = tuple(float(item) for item in value)
    if len(result) != 3 or not all(math.isfinite(v) for v in result):
        raise ValueError("位姿必须包含(x,y,yaw)")
    return result


def _format_pose_rad(value):
    """把位姿统一格式化为 ``(x, y, yaw)``，yaw 保持弧度。"""
    x, y, yaw = _pose(value)
    return "(%.4f, %.4f, %.6f)" % (x, y, yaw)


def _debug_logging_enabled():
    """是否显示路线逐点、原始消息等调试细节。"""
    return str(CONFIG.get("terminal_log_level", "core")).strip().lower() == "debug"


def _display_fork_event(event, data, box_index):
    """显示简明进度，原始事件由 recorder 保存。"""
    if _debug_logging_enabled():
        print("[六箱升叉] " + event + " " + json.dumps(data, ensure_ascii=False), flush=True)
        return
    messages = {
        "loaded_fork_height_preserved": "已确认取货后叉高",
        "lift_command_intent": "准备发送升叉命令",
        "lift_command_acknowledged": "升叉命令已确认",
        "moving_lift_observed": "已观察到行驶中升叉",
        "fork_height_reached": "货叉已到目标高度",
        "return_handoff_ready": "返回交接点，货叉已到位",
        "six_box_stop_confirmed": "已确认停车",
    }
    if event in messages:
        suffix = "；清任务未确认：%s" % data["clear_task_error"] if data.get("clear_task_error") else ""
        print("[第%s箱] %s%s" % (data.get("box_index", box_index), messages[event], suffix), flush=True)
    elif event not in ("sample", "parked_fork_sample"):
        output = print if any(word in event for word in ("fail", "error", "timeout", "fault")) else terminal.detail
        output("[第%s箱] 货叉事件 %s：%s" % (data.get("box_index", box_index), event, json.dumps(data, ensure_ascii=False)), flush=True)


def _pickup_error_direction(value):
    if float(value) > 0.0:
        return "取货车面对货架向左偏"
    if float(value) < 0.0:
        return "取货车面对货架向右偏"
    return "无取货横向误差"


def _compensation_direction(value):
    if float(value) > 0.0:
        return "车厢右侧"
    if float(value) < 0.0:
        return "车厢左侧"
    return "无横向补偿"


def _print_pickup_compensation_summary(box_index, payload, info):
    """打印当前箱相机补偿的简洁、可核对结果。"""
    if payload is None:
        print(
            f"[第{box_index}箱拍照补偿] 未应用：未收到当前箱有效误差，路线保持原样",
            flush=True,
        )
        return

    raw = float(info.get("raw_map_y_error_m", info.get("raw_m", 0.0)))
    map_x_error = float(info.get("map_x_error_m", 0.0))
    visual_lateral = float(info.get("visual_lateral_error_m", raw))
    requested = float(info.get("requested_right_offset_m", -raw))
    applied = float(info.get("applied_right_offset_m", info.get("applied_m", 0.0)))
    before = info.get("before", {}).get("POINT_20")
    after = info.get("after", {}).get("POINT_20")
    clamped = bool(info.get("clamped", False))
    direction = _compensation_direction(applied if applied else requested)
    if abs(applied) <= 1e-12:
        status = "未应用"
        detail = "补偿开关关闭或误差为0，路线保持原样"
    else:
        status = "已应用（已限幅）" if clamped else "已应用"
        detail = "当前箱16/17/18/20已整体更新"

    print(f"[第{box_index}箱拍照补偿] {status}", flush=True)
    print(
        "  取货位姿地图误差：dx=%+.1f mm，dy=%+.1f mm；"
        "视觉横向投影=%+.1f mm，采用地图dy=%+.1f mm，差值=%+.1f mm"
        % (
            map_x_error * 1000.0,
            raw * 1000.0,
            visual_lateral * 1000.0,
            raw * 1000.0,
            (raw - visual_lateral) * 1000.0,
        ),
        flush=True,
    )
    print(
        f"  取反后请求：{requested * 1000:+.1f} mm（"
        f"{_compensation_direction(requested)}）",
        flush=True,
    )
    print(
        f"  实际补偿：{applied * 1000:+.1f} mm（{direction}）"
        + ("，超过安全限幅" if clamped else ""),
        flush=True,
    )
    print(
        "  限幅：车厢右侧 %.1f mm，车厢左侧 %.1f mm；"
        "CarriageAngle=%.6f rad"
        % (
            float(info.get("carriage_right_limit_m", 0.0)) * 1000.0,
            float(info.get("carriage_left_limit_m", 0.0)) * 1000.0,
            float(info.get("carriage_yaw_rad", 0.0)),
        ),
        flush=True,
    )
    if before is not None and after is not None:
        dx_mm = (float(after[0]) - float(before[0])) * 1000.0
        dy_mm = (float(after[1]) - float(before[1])) * 1000.0
        print(
            "  POINT_20：(%.4f, %.4f) → (%.4f, %.4f)；"
            "地图位移 dx=%+.1f mm，dy=%+.1f mm"
            % (before[0], before[1], after[0], after[1], dx_mm, dy_mm),
            flush=True,
        )
    print(f"  结果：{detail}", flush=True)


def _print_paired_spacing_summary(info):
    """打印同排前后箱之间的残差继承结果。"""
    predecessor = int(info["predecessor_box_index"])
    successor = int(info["successor_box_index"])
    print(
        f"[同排间距补偿] 第{predecessor}箱 -> 第{successor}箱",
        flush=True,
    )
    print(
        "  前箱地图dy残差=%+.1f mm，视觉横向投影=%+.1f mm，"
        "停车横向误差=%+.1f mm，最终残差=%+.1f mm"
        % (
            float(info["visual_residual_m"]) * 1000.0,
            float(info.get("visual_lateral_error_m", info["visual_residual_m"])) * 1000.0,
            float(info["point20_arrival_error_m"]) * 1000.0,
            float(info["total_residual_m"]) * 1000.0,
        ),
        flush=True,
    )
    print(
        "  后箱继承=%+.1f mm%s；地图位移 dx=%+.1f mm，dy=%+.1f mm"
        % (
            float(info["inherited_offset_m"]) * 1000.0,
            "（已按%.1f mm安全限幅）" % (
                float(info["max_abs_inherited_offset_m"]) * 1000.0
            ) if info.get("clamped") else "",
            float(info["map_offset_m"][0]) * 1000.0,
            float(info["map_offset_m"][1]) * 1000.0,
        ),
        flush=True,
    )
    print(
        "  中心距：配置=%.1f mm，继承前估算=%.1f mm，继承后估算=%.1f mm"
        % (
            float(info["configured_center_distance_m"]) * 1000.0,
            float(info["estimated_spacing_before_m"]) * 1000.0,
            float(info["estimated_spacing_after_m"]) * 1000.0,
        ),
        flush=True,
    )


def _point_50():
    """读取并校验配置中的 50 点。"""
    configured = CONFIG.get("turnaround_point_50", POINT_50)
    if configured is None:
        raise ValueError("turnaround_point_50 不能为 None")
    point = _pose(configured)
    if not all(math.isfinite(value) for value in point):
        raise ValueError("turnaround_point_50 必须是三个有限数值")
    return point


def _first_photo_pose():
    """读取并校验返回路线后使用的拍照点位姿；yaw 单位为 rad。"""
    configured = CONFIG.get("FIRST_PHOTO_POSE")
    if configured is None:
        raise ValueError("FIRST_PHOTO_POSE 未配置，不能执行返回路线后的掉头")
    pose = _pose(configured)
    if not all(math.isfinite(value) for value in pose):
        raise ValueError("FIRST_PHOTO_POSE 必须是三个有限数值(rad)")
    return pose


def _reverse_yaw_towards_photo(point2_pose, photo_pose, minimum_distance=1e-6):
    """返回车头背对拍照点、倒车朝向拍照点的目标 yaw。"""
    point2 = _pose(point2_pose)
    photo = _pose(photo_pose)
    dx = photo[0] - point2[0]
    dy = photo[1] - point2[1]
    distance = math.hypot(dx, dy)
    if distance <= float(minimum_distance):
        raise ValueError("动态点2与FIRST_PHOTO_POSE坐标重合，无法计算掉头朝向")
    bearing = math.atan2(dy, dx)
    return normalize_angle(bearing + math.pi), bearing, distance


def _turnaround_geometry(box_index=None, *, config=None):
    config = CONFIG if config is None else config
    by_box = config.get("turnaround_box_geometry_by_box", {}) or {}
    geometry = by_box.get(int(box_index), by_box.get(str(box_index))) if box_index is not None else None
    if geometry is None:
        geometry = config.get("turnaround_box_geometry", {})
    names = (
        "point16_lateral", "point17_lateral", "point18_lateral",
        "point16_to_point17", "point17_to_point18",
        "point18_to_point20",
    )
    try:
        values = {name: float(geometry[name]) for name in names}
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("turnaround_box_geometry 缺少有效距离参数") from exc
    if any(not math.isfinite(value) for value in values.values()):
        raise ValueError("turnaround_box_geometry 距离必须是有限数值")
    if "side" in geometry:
        side = str(geometry["side"]).strip().lower()
        if side not in ("left", "right"):
            raise ValueError("side 必须为 left 或 right")
        values["side_sign"] = 1.0 if side == "left" else -1.0
    else:
        odd_side = str(geometry.get("odd_box_side", "right")).strip().lower()
        even_side = str(geometry.get("even_box_side", "left")).strip().lower()
        if odd_side not in ("left", "right") or even_side not in ("left", "right"):
            raise ValueError("odd_box_side/even_box_side 必须为 left 或 right")
        values["odd_side_sign"] = 1.0 if odd_side == "left" else -1.0
        values["even_side_sign"] = 1.0 if even_side == "left" else -1.0
        values["side_sign"] = (
            values["odd_side_sign"] if int(box_index or 1) % 2
            else values["even_side_sign"]
        )
    return values


def _carriage_axes(carriage_yaw=None):
    """返回扫描车厢的地图长轴和左法向单位向量。

    50 点只是路线入口，不能用于推导车厢方向；车厢方向唯一来自扫描
    得到的 ``CarriageAngle``（直接调用测试构造器时回退到CONFIG）。
    """
    yaw = float(CONFIG.get("CarriageAngle", 0.0) if carriage_yaw is None else carriage_yaw)
    if not math.isfinite(yaw):
        raise ValueError("carriage_yaw必须是有限数值")
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (cos_yaw, sin_yaw), (-sin_yaw, cos_yaw), yaw


def _carriage_right_axis(carriage_yaw=None):
    """Return the field-confirmed carriage-right unit vector."""
    yaw = float(CONFIG.get("CarriageAngle", 0.0) if carriage_yaw is None else carriage_yaw)
    if not math.isfinite(yaw):
        raise ValueError("carriage_yaw必须是有限数值")
    return (-math.sin(yaw), math.cos(yaw)), yaw


def build_turnaround_task(task, reference_point20=None, carriage_yaw=None, *, config=None):
    """用车厢法向重建 50 点流程的 16/17/18，保留任务的 POINT_20。

    纵向坐标沿车厢长轴从POINT_20向POINT_16方向递增；横向坐标按奇偶
    箱左右交替。``reference_point20`` 仅为兼容旧调用保留，不参与方向计算。
    """
    # 兼容可能把新参数作为第二个位置参数传入的调用：旧版第二参数
    # 是POINT_20参考元组，新版第二参数通常直接传carriage_yaw标量。
    if carriage_yaw is None and isinstance(reference_point20, (int, float)):
        carriage_yaw = reference_point20
    (ux, uy), (nx, ny), carriage_yaw = _carriage_axes(carriage_yaw)
    cfg = _turnaround_geometry(task.box_index, config=config)
    side_sign = cfg["side_sign"]
    # All six-box entrypoints use the measured carriage axis.
    use_yaw_correction = True

    def local_point(longitudinal, lateral, use_yaw):
        if use_yaw:
            # 局部车厢长/宽轴转换到地图坐标；纵向距离为正表示从20
            # 点朝16点方向，横向正负表示车厢左/右侧。
            x = float(task.point_20[0]) + longitudinal * ux + side_sign * lateral * nx
            y = float(task.point_20[1]) + longitudinal * uy + side_sign * lateral * ny
        else:
            # 不按车厢 yaw 修正时，纵向对应地图+X，横向对应地图+Y。
            x = float(task.point_20[0]) + longitudinal
            y = float(task.point_20[1]) + side_sign * lateral
        return (x, y, float(task.point_20[2]))

    d18 = cfg["point18_to_point20"]
    d17 = d18 + cfg["point17_to_point18"]
    d16 = d17 + cfg["point16_to_point17"]
    raw_points = {
        "POINT_18": local_point(d18, cfg["point18_lateral"], False),
        "POINT_17": local_point(d17, cfg["point17_lateral"], False),
        "POINT_16": local_point(d16, cfg["point16_lateral"], False),
    }
    yaw_points = {
        "POINT_18": local_point(d18, cfg["point18_lateral"], True),
        "POINT_17": local_point(d17, cfg["point17_lateral"], True),
        "POINT_16": local_point(d16, cfg["point16_lateral"], True),
    }
    selected_points = yaw_points if use_yaw_correction else raw_points
    if _debug_logging_enabled():
        print(
            f"50点yaw坐标修正，第{task.box_index}箱："
            f"CarriageAngle={carriage_yaw:.6f} rad，"
            f"实际采用={'按车厢yaw' if use_yaw_correction else '未按车厢yaw'}"
        )
        for name in ("POINT_16", "POINT_17", "POINT_18"):
            before = raw_points[name]
            after = yaw_points[name]
            dx = after[0] - before[0]
            dy = after[1] - before[1]
            print(
                f"  {name}: 修正前={_format_pose_rad(before)}，"
                f"修正后={_format_pose_rad(after)}，"
                f"dx={dx:.4f}m，dy={dy:.4f}m，"
                f"距离={math.hypot(dx, dy):.4f}m"
            )
    point18 = selected_points["POINT_18"]
    point17 = selected_points["POINT_17"]
    point16 = selected_points["POINT_16"]
    # 航向沿用现有进库规则：16/17/18分别反向于驶向下一个节点的路线
    # 方向；POINT_20保留箱位/车厢yaw。横向偏移不会使点位姿态歪斜。
    point16 = (*point16[:2], reversed_heading_towards(point16, point17))
    point17 = (*point17[:2], reversed_heading_towards(point17, point18))
    point18 = (*point18[:2], reversed_heading_towards(point18, task.point_20))
    return replace(task, point_15=None, point_16=point16, point_17=point17, point_18=point18)


def build_turnaround_tasks(tasks, carriage_yaw=None):
    """批量生成 50 点流程任务，并打印局部距离/横向偏移诊断。"""
    tasks = list(tasks)
    if not tasks:
        return tasks
    reference = tasks[0].point_20
    converted = [
        build_turnaround_task(task, reference, carriage_yaw=carriage_yaw)
        for task in tasks[:6]
    ]
    if not _debug_logging_enabled():
        return converted
    (ux, uy), (nx, ny), carriage_yaw = _carriage_axes(carriage_yaw)
    use_yaw_correction = True
    for task in converted:
        def longitudinal(point):
            dx = point[0] - task.point_20[0]
            dy = point[1] - task.point_20[1]
            return dx * ux + dy * uy if use_yaw_correction else dx
        def lateral(point):
            dx = point[0] - task.point_20[0]
            dy = point[1] - task.point_20[1]
            return dx * nx + dy * ny if use_yaw_correction else dy
        print(
            f"第{task.box_index}箱各点相对20点偏差（地图坐标）："
            "点位    ΔX(m)     ΔY(m)    车厢纵向(m)  车厢横向(m)"
        )
        for name in ("point_16", "point_17", "point_18"):
            point = getattr(task, name)
            dx = point[0] - task.point_20[0]
            dy = point[1] - task.point_20[1]
            print(
                f"  {name[-2:]:>2}  {dx:+.4f}  {dy:+.4f}"
                f"      {longitudinal(point):+.4f}       {lateral(point):+.4f}"
            )
        print("  20  +0.0000  +0.0000      +0.0000       +0.0000")
        print(
            f"50点流程第{task.box_index}箱动态点："
            f"16={_format_pose_rad(task.point_16)}, "
            f"17={_format_pose_rad(task.point_17)}, "
            f"18={_format_pose_rad(task.point_18)}, "
            f"20={_format_pose_rad(task.point_20)}；"
            f"纵向(16/17/18)={longitudinal(task.point_16):.3f}/"
            f"{longitudinal(task.point_17):.3f}/{longitudinal(task.point_18):.3f}m，"
            f"横向={lateral(task.point_16):.3f}/{lateral(task.point_17):.3f}/"
            f"{lateral(task.point_18):.3f}m；"
            f"yaw修正={'启用' if use_yaw_correction else '禁用'}，"
            f"CarriageAngle={carriage_yaw:.6f} rad"
        )
    return converted


def prepare_placement_tasks(scan_result, *, confirmation_mode=None, wall_anchored=False,
                            planning_config=None, template_tasks=None, diagnostics=None,
                            baseline_only=False):
    """Select once per scan. Never use live measurements for a frozen scan."""
    from ..core.box_geometry import layout_algorithm, rear_reference
    from ..core.carriage_axis import place, selected
    config = CONFIG if planning_config is None else planning_config
    algorithm = 1 if baseline_only else layout_algorithm(config)
    tasks = _baseline_tasks(scan_result, confirmation_mode=confirmation_mode,
                            wall_anchored=wall_anchored, planning_config=planning_config,
                            template_tasks=template_tasks, show_details=algorithm == 1)
    if algorithm == 1:
        return tasks
    from ..core.front_rib_reference import effective_front_shift_m
    offsets = config["point20_base_algorithm2"]
    front_shift = effective_front_shift_m(scan_result, offsets, diagnostics)
    eff_offsets = (
        dict(offsets, 前后偏移=float(offsets["前后偏移"]) + front_shift)
        if front_shift > 0.0 else offsets
    )
    rear = rear_reference(scan_result, eff_offsets, (diagnostics or {}).get("door_frame_preview"))
    return place(scan_result, tasks, eff_offsets, rear, selected(scan_result, eff_offsets, diagnostics))


def _baseline_tasks(scan_result, *, confirmation_mode=None, wall_anchored=False,
                            planning_config=None, template_tasks=None, show_details=True):
    """Generate six tasks from the measured physical corner and carriage axis."""
    from .. import workflow
    detail = terminal.detail if show_details else lambda *args, **kwargs: None
    corner = getattr(scan_result, 'front_left', None)
    yaw = float(scan_result.carriage_angle)
    if corner is None or len(corner) != 2 or not all(math.isfinite(float(v)) for v in (*corner, yaw)):
        raise ValueError('缺少有效的本次扫描车厢前左角或方向，禁止生成六箱路线')
    config = CONFIG if planning_config is None else planning_config
    base_cfg = config['point20_base']
    layout = (workflow.get_active_box_layout_config() if planning_config is None else
              config['box_layouts'][config.get('active_box_layout','three_rows_two_cols')])
    if template_tasks is not None and [task.box_index for task in template_tasks]!=list(range(1,7)):
        raise ValueError('frozen task templates must contain six ordered boxes')
    heading = yaw + math.radians(float(base_cfg.get('yaw偏移', 0.0)) +
                                 float(layout.get('箱位yaw偏移', 0.0)))
    base_s, base_t = float(base_cfg['前后偏移']), float(base_cfg['横向偏移'])
    u, v = (math.cos(yaw), math.sin(yaw)), (-math.sin(yaw), math.cos(yaw))
    anchor = None
    if wall_anchored:
        from ..core.wall_anchor import point_at_wall_distances, wall_distances
        reference = scan_result.wall_reference
        anchor = point_at_wall_distances(reference, base_s, base_t)
        detail("首箱墙线锚定：前墙=%s；侧墙=%s；首箱=(%.6f, %.6f)，目标垂距=(%.3f, %.3f)m" %
              (reference["front"], reference["side"], *anchor, base_s, base_t), flush=True)
    tasks = []
    detail('车厢基准：前左角=(%.4f, %.4f)，方向=%.6f rad' % (*corner, yaw), flush=True)
    for index in range(1, 7):
        if planning_config is None:
            ds, dt = workflow.get_box_theoretical_offset(index)
        else:
            offsets=layout['箱位偏移' if layout.get('位置计算方式')=='保留旧版计算' else '箱位中心偏移']
            offset=offsets.get(index,offsets.get(str(index)))
            ds,dt=float(offset['前后']),float(offset['横向'])
        s, t = base_s + ds, base_t + dt
        if anchor is None:
            point = (corner[0] + s*u[0] + t*v[0], corner[1] + s*u[1] + t*v[1], heading)
        else:
            point = (anchor[0] + ds*u[0] + dt*v[0], anchor[1] + ds*u[1] + dt*v[1], heading)
            front_actual, side_actual = wall_distances(reference, point)
            detail("第%d箱相对首箱=(%.4f, %.4f)m，墙距核对前/侧=(%.6f, %.6f)m" %
                  (index, ds, dt, front_actual, side_actual), flush=True)
        task = (template_tasks[index-1] if template_tasks is not None else
                workflow.build_box_task(point, None, scan_result.carriage_length,
                                        box_index=index, target_point_20=point))
        # The legacy builder adds a stack offset for boxes 4–6 even when an
        # explicit target is supplied.  The layout already contains that offset.
        task = replace(task, point_20=point)
        tasks.append(build_turnaround_task(task, carriage_yaw=yaw, config=planning_config))
        detail('第%d箱局部20=(%.4f, %.4f)，地图20=(%.4f, %.4f, %.6f)' %
              (index, s, t, *point), flush=True)
        for name in ('point_16', 'point_17', 'point_18'):
            x, y, angle = getattr(tasks[-1], name)
            local_s = (x-corner[0])*u[0] + (y-corner[1])*u[1]
            local_t = (x-corner[0])*v[0] + (y-corner[1])*v[1]
            detail('  %s局部=(%.4f, %.4f)，地图=(%.4f, %.4f, %.6f)' %
                  (name.upper(), local_s, local_t, x, y, angle), flush=True)
    return tasks


def apply_pickup_lateral_compensation(
    task, map_y_error_m, *, carriage_yaw=None, map_x_error_m=None,
    visual_lateral_error_m=None,
):
    """将同一地图的完整取货误差投影到车厢横轴。"""
    cfg = CONFIG.get("pickup_lateral_compensation", {}) or {}
    raw = float(map_y_error_m)
    if map_x_error_m is None and bool(cfg.get("enabled", True)):
        raise ValueError("启用取货补偿时必须提供同一地图中的X和Y误差")
    map_x_error = 0.0 if map_x_error_m is None else float(map_x_error_m)
    visual_lateral = (
        raw if visual_lateral_error_m is None else float(visual_lateral_error_m)
    )
    if not all(math.isfinite(value) for value in (raw, map_x_error, visual_lateral)):
        raise ValueError("取货地图X/Y误差和视觉横向投影必须是有限数值")
    (right_x, right_y), used_yaw = _carriage_right_axis(carriage_yaw)
    requested = map_x_error * right_x + raw * right_y
    if not bool(cfg.get("enabled", True)):
        return task, {
            "error_source": "map_y",
            "raw_map_y_error_m": raw,
            "map_x_error_m": map_x_error,
            "visual_lateral_error_m": visual_lateral,
            "visual_minus_map_y_m": visual_lateral - raw,
            "raw_lateral_error_m": -requested,
            "requested_right_offset_m": requested,
            "applied_right_offset_m": 0.0,
            "raw_m": raw,
            "applied_m": 0.0,
            "clamped": False,
            "direction": "none",
        }
    limits = (cfg.get("limits_m", {}) or {}).get(int(task.box_index), {}) or {}
    try:
        right = float(limits["carriage_right"])
        left = float(limits["carriage_left"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(
            "取货横向补偿缺少carriage_right/carriage_left限幅"
        ) from exc
    if not all(math.isfinite(value) and value >= 0.0 for value in (left, right)):
        raise ValueError(
            "取货横向补偿的carriage_right/carriage_left限幅"
            "必须是有限非负数"
        )
    applied = min(requested, right) if requested >= 0.0 else max(requested, -left)
    dx, dy = applied * right_x, applied * right_y
    shifted = replace(
        task,
        point_16=(task.point_16[0] + dx, task.point_16[1] + dy, task.point_16[2]),
        point_17=(task.point_17[0] + dx, task.point_17[1] + dy, task.point_17[2]),
        point_18=(task.point_18[0] + dx, task.point_18[1] + dy, task.point_18[2]),
        point_20=(task.point_20[0] + dx, task.point_20[1] + dy, task.point_20[2]),
        point_15=(
            None if task.point_15 is None else
            (task.point_15[0] + dx, task.point_15[1] + dy, task.point_15[2])
        ),
    )
    point_names = (("point_15", "point_16", "point_17", "point_18", "point_20")
                   if task.point_15 is not None else
                   ("point_16", "point_17", "point_18", "point_20"))
    return shifted, {
        "error_source": "map_xy_projected",
        "raw_map_y_error_m": raw,
        "map_x_error_m": map_x_error,
        "visual_lateral_error_m": visual_lateral,
        "visual_minus_map_y_m": visual_lateral - raw,
        "raw_lateral_error_m": -requested,
        "requested_right_offset_m": requested,
        "applied_right_offset_m": applied,
        # 保留历史字段，便于旧日志工具读取；方向以上面新字段为准。
        "raw_m": raw,
        "applied_m": applied,
        "carriage_right_limit_m": right,
        "carriage_left_limit_m": left,
        "carriage_yaw_rad": used_yaw,
        "carriage_right_axis": [right_x, right_y],
        "clamped": abs(applied - requested) > 1e-12,
        "map_offset_m": [dx, dy],
        "direction": "carriage_right" if applied > 0.0 else (
            "carriage_left" if applied < 0.0 else "none"
        ),
        "before": {name.upper(): list(getattr(task, name)) for name in point_names},
        "after": {name.upper(): list(getattr(shifted, name)) for name in point_names},
    }


def _paired_spacing_enabled(camera):
    cfg = CONFIG.get("paired_box_spacing_compensation", {}) or {}
    return (
        bool(camera)
        and bool(cfg.get("enabled", True))
        and str(CONFIG.get("active_box_layout", "")) == "three_rows_two_cols"
    )


def _paired_predecessors():
    cfg = CONFIG.get("paired_box_spacing_compensation", {}) or {}
    return {
        int(successor): int(predecessor)
        for successor, predecessor in (cfg.get("predecessors", {}) or {}).items()
    }


def calculate_paired_box_residual(
    task, actual_point20, compensation_info, *, successor_box_index,
    carriage_yaw=None,
):
    """估算前箱最终横向残差，正值表示现场定义的车厢右侧。"""
    cfg = CONFIG.get("paired_box_spacing_compensation", {}) or {}
    raw = float(compensation_info.get(
        "raw_map_y_error_m",
        compensation_info.get("raw_lateral_error_m", compensation_info.get("raw_m", 0.0)),
    ))
    applied = float(compensation_info.get(
        "applied_right_offset_m", compensation_info.get("applied_m", 0.0)
    ))
    if not all(math.isfinite(value) for value in (raw, applied)):
        raise ValueError("同排间距补偿的视觉误差或已应用补偿不是有限数值")

    target = _pose(task.point_20)
    actual = _pose(actual_point20)
    (right_x, right_y), used_yaw = _carriage_right_axis(carriage_yaw)
    arrival_error = (
        (actual[0] - target[0]) * right_x
        + (actual[1] - target[1]) * right_y
    )
    if not bool(cfg.get("include_point20_arrival_error", True)):
        arrival_error = 0.0

    visual_residual = raw + applied
    total_residual = visual_residual + arrival_error
    limit = float(cfg.get("max_abs_inherited_offset_m", 0.05))
    if not math.isfinite(limit) or limit < 0.0:
        raise ValueError("同排间距补偿最大继承量必须是有限非负数")
    inherited = max(-limit, min(total_residual, limit))
    dx, dy = inherited * right_x, inherited * right_y
    return {
        "predecessor_box_index": int(task.box_index),
        "successor_box_index": int(successor_box_index),
        "raw_map_y_error_m": raw,
        "raw_lateral_error_m": raw,
        "visual_lateral_error_m": float(
            compensation_info.get("visual_lateral_error_m", raw)
        ),
        "applied_right_offset_m": applied,
        "visual_residual_m": visual_residual,
        "point20_target": list(target),
        "point20_actual": list(actual),
        "point20_arrival_error_m": arrival_error,
        "total_residual_m": total_residual,
        "max_abs_inherited_offset_m": limit,
        "inherited_offset_m": inherited,
        "clamped": abs(inherited - total_residual) > 1e-12,
        "carriage_yaw_rad": used_yaw,
        "carriage_right_axis": [right_x, right_y],
        "map_offset_m": [dx, dy],
        "direction": "carriage_right" if inherited > 0.0 else (
            "carriage_left" if inherited < 0.0 else "none"
        ),
    }


def apply_paired_spacing_compensation(
    task, predecessor_task, residual_info, *, carriage_yaw=None,
):
    """先继承同排前箱残差，再由调用方应用本箱自己的视觉补偿。"""
    inherited = float(residual_info["inherited_offset_m"])
    if not math.isfinite(inherited):
        raise ValueError("同排间距补偿继承量必须是有限数值")
    (right_x, right_y), used_yaw = _carriage_right_axis(carriage_yaw)
    dx, dy = inherited * right_x, inherited * right_y
    point_names = (("point_15", "point_16", "point_17", "point_18", "point_20")
                   if task.point_15 is not None else
                   ("point_16", "point_17", "point_18", "point_20"))
    shifted = replace(
        task,
        point_16=(task.point_16[0] + dx, task.point_16[1] + dy, task.point_16[2]),
        point_17=(task.point_17[0] + dx, task.point_17[1] + dy, task.point_17[2]),
        point_18=(task.point_18[0] + dx, task.point_18[1] + dy, task.point_18[2]),
        point_20=(task.point_20[0] + dx, task.point_20[1] + dy, task.point_20[2]),
        point_15=(
            None if task.point_15 is None else
            (task.point_15[0] + dx, task.point_15[1] + dy, task.point_15[2])
        ),
    )

    predecessor_point20 = _pose(predecessor_task.point_20)
    current_point20 = _pose(task.point_20)
    configured_spacing = (
        (current_point20[0] - predecessor_point20[0]) * right_x
        + (current_point20[1] - predecessor_point20[1]) * right_y
    )
    total_residual = float(residual_info["total_residual_m"])
    info = dict(residual_info)
    info.update({
        "carriage_yaw_rad": used_yaw,
        "carriage_right_axis": [right_x, right_y],
        "map_offset_m": [dx, dy],
        "configured_center_distance_m": configured_spacing,
        "estimated_spacing_before_m": configured_spacing - total_residual,
        "estimated_spacing_after_m": configured_spacing + inherited - total_residual,
        "before": {name.upper(): list(getattr(task, name)) for name in point_names},
        "after": {name.upper(): list(getattr(shifted, name)) for name in point_names},
    })
    return shifted, info


def _route_nodes(route_writes):
    """从 build_route 生成的 TABLE 写入列表提取节点预览信息。"""
    nodes = []
    for offset in range(0, len(route_writes or []), 7):
        block = route_writes[offset:offset + 7]
        if len(block) < 7:
            continue
        try:
            node_id = int(block[0]["data"][0])
            pose = tuple(float(value) for value in block[1]["data"][:3])
            point_type = int(block[3]["data"][0])
            route_type = int(block[4]["data"][0])
        except (KeyError, IndexError, TypeError, ValueError):
            continue
        nodes.append((node_id, pose, route_type, point_type))
    return nodes


def _assert_route_points(route_writes, expected_points, route_name):
    """Ensure TABLE encoding contains the exact compensated task poses."""
    decoded = _route_nodes(route_writes)
    by_id = {}
    for node_id, pose, _route_type, _point_type in decoded:
        if node_id in by_id:
            raise RuntimeError(f"{route_name}包含重复节点{node_id}，禁止下发")
        by_id[node_id] = pose

    problems = []
    for node_id, expected in expected_points.items():
        actual = by_id.get(int(node_id))
        if actual is None:
            problems.append(f"缺少节点{node_id}")
            continue
        target = _pose(expected)
        if any(
            not math.isclose(actual[index], target[index], rel_tol=0.0, abs_tol=1e-9)
            for index in range(3)
        ):
            problems.append(
                "节点%d TABLE=%s，补偿后任务=%s"
                % (node_id, _format_pose_rad(actual), _format_pose_rad(target))
            )
    if problems:
        raise RuntimeError(
            f"{route_name}未使用补偿后点位，已在启动车辆前停止："
            + "；".join(problems)
        )
    return decoded


def _print_verified_route_points(box_index, phase, decoded, node_ids):
    selected = {
        node_id: pose for node_id, pose, _route_type, _point_type in decoded
        if node_id in node_ids
    }
    detail = "，".join(
        f"{node_id}={_format_pose_rad(selected[node_id])}"
        for node_id in node_ids if node_id in selected
    )
    print(
        f"[第{box_index}箱路线校验] {phase}实际TABLE编码：{detail}",
        flush=True,
    )


def print_route_preview(route_name, route_writes):
    """打印即将下发的路线点位；只读路线数据，不连接设备或启动路线。"""
    nodes = _route_nodes(route_writes)
    type_names = {0: "直线", 2: "直线+圆弧"}
    point_names = {POINT_START: "起点", POINT_MIDDLE: "途经点", POINT_END: "终点"}
    print(f"\n[50点路线预览] {route_name}（仅打印，不执行）")
    for index, (node_id, pose, route_type, point_type) in enumerate(nodes):
        distance = ""
        if index + 1 < len(nodes):
            next_pose = nodes[index + 1][1]
            distance = "，到下一点距离=%.3f m" % math.hypot(
                next_pose[0] - pose[0], next_pose[1] - pose[1]
            )
        print(
            "  %d. node=%s: %s，类型=%s，节点属性=%s%s"
            % (
                index + 1, node_id, _format_pose_rad(pose),
                type_names.get(route_type, f"未知({route_type})"),
                point_names.get(point_type, f"未知({point_type})"), distance,
            )
        )
    if not nodes:
        print("  （路线中没有可解析的节点）")


def print_turnaround_simulation(
    point20=None,
    *,
    front_left=None,
    carriage_length=None,
    carriage_yaw=None,
    start_pose=None,
    box_index=None,
):
    """离线打印掉头进库/出库点位，不连接设备也不执行路线。

    默认从原始车厢前左角和扫描 yaw 按 ``point20_base`` 构造基础
    ``POINT_20``，再打印六个箱号的布局点位和箱内点位。显式传入
    ``point20`` 时保留旧的直接模拟方式；显式传入 ``front_left`` 时
    始终按扫描角点重新计算。坐标统一显示为 ``(x, y, yaw)``，yaw 为弧度。
    """
    from ..config import CONFIG
    from ..workflow import build_box_tasks

    if point20 is not None and front_left is not None:
        raise ValueError("不能同时传入 point20 和 front_left")
    point20_was_provided = point20 is not None
    if carriage_yaw is None and point20 is not None:
        carriage_yaw = _pose(point20)[2]
    if carriage_yaw is None:
        carriage_yaw = _DEFAULT_RADAR_CARRIAGE_YAW
    carriage_yaw = float(carriage_yaw)
    if not math.isfinite(carriage_yaw):
        raise ValueError("carriage_yaw 必须是有限数值")

    if front_left is not None:
        front_left = tuple(float(value) for value in front_left)
        if len(front_left) != 2 or not all(math.isfinite(value) for value in front_left):
            raise ValueError("front_left 必须包含两个有限数值")
        point20_config = CONFIG.get("point20_base", {})
        longitudinal = float(point20_config.get("前后偏移", CONFIG["first_point_delX"]))
        lateral = float(point20_config.get("横向偏移", CONFIG["first_point_delY"]))
        yaw_offset = math.radians(float(point20_config.get("yaw偏移", 0.0)))
        point20 = point_from_line_distances(
            carriage_yaw, longitudinal, lateral, front_left,
        )
        point20 = (point20[0], point20[1], point20[2] + yaw_offset)
        point20_was_provided = False
    elif point20 is None:
        front_left = _DEFAULT_RADAR_FRONT_LEFT
        point20_config = CONFIG.get("point20_base", {})
        longitudinal = float(point20_config.get("前后偏移", CONFIG["first_point_delX"]))
        lateral = float(point20_config.get("横向偏移", CONFIG["first_point_delY"]))
        yaw_offset = math.radians(float(point20_config.get("yaw偏移", 0.0)))
        point20 = point_from_line_distances(
            carriage_yaw, longitudinal, lateral, front_left,
        )
        point20 = (point20[0], point20[1], point20[2] + yaw_offset)
    else:
        point20 = _pose(point20)

    if carriage_length is None:
        carriage_length = _DEFAULT_RADAR_CARRIAGE_LENGTH
    if start_pose is None:
        start_pose = _DEFAULT_RADAR_TURNAROUND_START
    point20 = _pose(point20)
    start_pose = _pose(start_pose)

    # Offline previews must use exactly the same geometry as formal runs.
    # A caller may supply POINT_20 directly, so reconstruct an anchor only for
    # this preview; formal scans always carry the measured physical corner.
    from ..core.models import CarriageScanResult
    from .. import workflow
    if point20_was_provided:
        first_s, first_t = workflow.get_box_theoretical_offset(1)
        base = CONFIG.get("point20_base", {})
        first_s += float(base.get("前后偏移", 0.0))
        first_t += float(base.get("横向偏移", 0.0))
        ux, uy = math.cos(carriage_yaw), math.sin(carriage_yaw)
        front_left = (point20[0] - first_s*ux + first_t*uy,
                      point20[1] - first_s*uy - first_t*ux)
    preview_scan = CarriageScanResult(point20, float(carriage_length), 0.0,
                                     carriage_yaw, start_pose, front_left=front_left)
    tasks = prepare_placement_tasks(preview_scan, baseline_only=True)
    if point20_was_provided:
        tasks = [replace(t, point_20=(*t.point_20[:2], point20[2])) for t in tasks]
    print("\n========== 全局地图六箱调头离线模拟（仅打印，不执行） ==========")
    if front_left is not None and not point20_was_provided:
        print(
            "原始前左角=%s，CarriageAngle=%.6f rad；"
            "point20_base(前后=%.3f m，横向=%.3f m)"
            % (
                "(%.4f, %.4f)" % (front_left[0], front_left[1]),
                carriage_yaw, longitudinal, lateral,
            )
        )
        print("基础 POINT_20（原始角点+局部偏移）=%s" % _format_pose_rad(point20))
    else:
        print("直接输入 POINT_20=%s" % _format_pose_rad(point20))
        print("CarriageAngle=%.6f rad" % carriage_yaw)
    print(
        "车厢长度=%.3f m，首箱路线样例起点2=%s"
        % (float(carriage_length), _format_pose_rad(start_pose))
    )

    converted_tasks = tasks
    print("\n六箱 POINT_20 布局：")
    for task in tasks[:6]:
        print("  第%d箱 POINT_20=%s" % (task.box_index, _format_pose_rad(task.point_20)))

    selected_index = None if box_index is None else int(box_index)
    if selected_index is not None and not 1 <= selected_index <= 6:
        raise ValueError("box_index 必须在1到6之间")
    from ..core.configuration import turnaround_return_pose
    previews = []
    print("首箱扫描后2直行29；每箱收到ok/人工确认后按扫描车厢yaw调头，再以实测点2进库")
    print("前五箱：降叉 -> 下一箱29/30交接，收到ok后调头；第6箱20->57收尾")
    print("进库点2仅为样例，实车必须在每次重载调头后重新读取，不由配置推算。")
    for task in converted_tasks:
        if selected_index is not None and task.box_index != selected_index:
            continue
        print(
            "\n第%d箱车厢内点位（进库顺序16→17→18→20）：16=%s，17=%s，"
            "18=%s，20=%s"
            % (
                task.box_index,
                _format_pose_rad(task.point_16), _format_pose_rad(task.point_17),
                _format_pose_rad(task.point_18), _format_pose_rad(task.point_20),
            )
        )
        forward_route = build_forward_route(task, start_pose, include_point16=True)
        endpoint = None
        if task.box_index == 6:
            return_route = build_final_return_route(task.point_20, start_pose, carriage_yaw=carriage_yaw)
        else:
            try:
                endpoint = turnaround_return_pose(task.box_index + 1, CONFIG)
            except ValueError as exc:
                print(f"车外退回点未配置：{exc}；本箱返回路线暂不生成，正式启动将拒绝。")
                return_route = None
            else:
                print(f"下一箱{task.box_index+1}退回目标（到站调头前）={_format_pose_rad(endpoint)}")
                return_route = build_return_route(task, task.point_20, endpoint, endpoint_id=(29 if (task.box_index + 1) % 2 else 30), include_point16=True)
        previews.append({"task": task, "forward_route": forward_route,
                         "return_route": return_route, "return_pose": endpoint,
                         "loaded_rotation_deg": None,
                         "target_yaw": carriage_yaw, "empty_rotation_deg": None})
        print_route_preview(
            "模拟进库：动态起点2->16->17->18->20", forward_route
        )
        if return_route is not None:
            print_route_preview(
                "模拟最终返回：20->57" if task.box_index == 6
                else ("模拟出库：20->18->17->16->配置交接点29/30" if task.box_index <= 4
                      else "模拟出库：20->18->17->配置交接点30"), return_route
            )
    print("========== 模拟结束：未创建WebSocket，未写寄存器，未调用start_route ==========")
    return {
        "task": task,
        "forward_route": forward_route,
        "return_route": return_route,
        "boxes": previews,
    }


def build_scan_to_50_route(scan_pose):
    """扫描结束位姿直线到固定 50 点，保持 50 点原始 yaw。"""
    return build_route([
        (2, _pose(scan_pose), ROUTE_STRAIGHT),
        (50, _point_50(), ROUTE_STRAIGHT),
    ], fork_height=FORK_HEIGHT, verbose=False)


def build_forward_route(task, start_pose, *, fork_height=FORK_UP_HEIGHT, include_point16=True):
    """构建六箱共用的动态起点进库路线。

    节点2是临时动态起点，仅携带车辆掉头完成后的实时位姿；它不代表
    配置中的50点；正式流程不经过50点，返回节点2使用下一箱配置退回点。
    """
    task_start = _pose(start_pose)
    nodes = [
        # Route type belongs to the departure node; all segments are straight.
        (2, task_start, ROUTE_STRAIGHT),
    ]
    if include_point16:
        nodes.append((16, _pose(task.point_16), ROUTE_STRAIGHT))
    nodes.extend([
        (17, _pose(task.point_17), ROUTE_STRAIGHT),
        (18, _pose(task.point_18), ROUTE_STRAIGHT),
        (20, _pose(task.point_20), ROUTE_STRAIGHT),
    ])
    return build_route(nodes, fork_height=fork_height, verbose=False)


def build_return_route(task, current_pose, return_pose=None, *, endpoint_id=2, include_point16=True):
    """构建降叉后20->18->17->16->2的倒退路线。

    正式流程传入下一箱的配置退回点，yaw为到站尚未空载调头的朝向。
    节点2固定编码为终点；不传return_pose仅兼容旧实验调用。
    """
    current = _pose(current_pose)
    endpoint = current if return_pose is None else _pose(return_pose)
    point18 = _pose(task.point_18)
    point17 = _pose(task.point_17)
    point16 = _pose(task.point_16)
    nodes = [
        RouteNode(20, current, ROUTE_STRAIGHT, POINT_START, FORK_DOWN_HEIGHT),
        RouteNode(18, point18, ROUTE_STRAIGHT, POINT_MIDDLE, FORK_DOWN_HEIGHT),
        RouteNode(17, point17, ROUTE_STRAIGHT, POINT_MIDDLE, FORK_DOWN_HEIGHT),
    ]
    if include_point16:
        nodes.append(RouteNode(16, point16, ROUTE_STRAIGHT, POINT_MIDDLE, FORK_DOWN_HEIGHT))
    nodes.append(RouteNode(endpoint_id, endpoint, ROUTE_STRAIGHT, POINT_END, FORK_DOWN_HEIGHT))
    return build_route(nodes, fork_height=FORK_DOWN_HEIGHT, verbose=False)


def _build_return_door_waypoint(door_zone, carriage_yaw, outside_m=2.1):
    """计算车厢门口中线中心点往门外 outside_m 米的 21 号途径点位姿。"""
    if door_zone is None:
        return None
    dist = float(outside_m)
    if not math.isfinite(dist) or dist <= 0.0:
        raise LoadingSafetyError("门口途径点外延距离必须为有限正数")
    x, y = door_zone.xy(dist, door_zone.width * 0.5)
    return (float(x), float(y), float(carriage_yaw))


def _before_pickup_rotation_angle_deg(box_index, current_pose, config=None, *, return_poses=None):
    """计算取货前在奇/偶交接点原地 180° 调头的带符号角度，使货叉端朝奇偶点中心扫过。

    车体 yaw 指向舵轮/车头端，货叉指向 yaw + pi。
    优先使用当前执行地图坐标系下的本批退回点 return_poses（兼容全局图与新建局部图），
    未传入时回退到配置中的全局奇偶点。
    取当前排奇数点与偶数点中点 M，以叉积 u_fork x (M - P_cur) 决定方向：
      > 0 -> 逆时针 (+angle_deg)
      < 0 -> 顺时针 (-angle_deg)
    若奇偶点坐标重合或配置缺失，则安全回退到默认角度。
    """
    cfg = CONFIG if config is None else config
    default_angle = float(cfg.get("turnaround_rotation_angle_deg", 180.0))
    mag = abs(default_angle)
    if mag <= 0.0:
        return default_angle
    row_odd = row_even = None
    idx = int(box_index)
    if return_poses is not None:
        try:
            if idx == 2 and all(k in return_poses for k in (1, 2, 3)):
                # return_poses 键为已放完箱号 1..5，值为下一箱 2..6 的当前地图退回位姿：
                # 第2箱(偶)在 return_poses[1]，同排奇偶相对向量与第2排 (box3 - box4) 严格一致。
                p_even = _pose(return_poses[1])
                p3 = _pose(return_poses[2])
                p4 = _pose(return_poses[3])
                row_even = p_even
                row_odd = (p_even[0] + (p3[0] - p4[0]), p_even[1] + (p3[1] - p4[1]), p_even[2])
            elif idx in (3, 4) and 2 in return_poses and 3 in return_poses:
                row_odd = _pose(return_poses[2])
                row_even = _pose(return_poses[3])
            elif idx in (5, 6) and 4 in return_poses and 5 in return_poses:
                row_odd = _pose(return_poses[4])
                row_even = _pose(return_poses[5])
        except Exception:
            row_odd = row_even = None
    if row_odd is None or row_even is None:
        try:
            from ..core.configuration import turnaround_return_pose
            row_base = 2 * ((idx - 1) // 2) + 1
            row_odd = _pose(turnaround_return_pose(row_base, cfg))
            row_even = _pose(turnaround_return_pose(row_base + 1, cfg))
        except Exception:
            return default_angle
    cur = _pose(current_pose)
    mid_x = 0.5 * (row_odd[0] + row_even[0])
    mid_y = 0.5 * (row_odd[1] + row_even[1])
    vx = mid_x - cur[0]
    vy = mid_y - cur[1]
    if math.hypot(vx, vy) < 1e-3:
        return default_angle
    # 货叉端朝向 = yaw + pi => (-cos(yaw), -sin(yaw))
    fx = -math.cos(cur[2])
    fy = -math.sin(cur[2])
    cross = fx * vy - fy * vx
    if abs(cross) <= 1e-4:
        return default_angle
    return mag if cross > 0.0 else -mag


def _build_direct_handoff_return(current, goal, goal_id, lift_point, lift_radius,
                                 *, waypoint=None, waypoint_id=21):
    """Encode return route (2->21->29/30 when waypoint is set, else 2->29/30) and lift trigger."""
    current, goal, lift_point = map(_pose, (current, goal, lift_point))
    if waypoint is None:
        dx, dy = goal[0] - current[0], goal[1] - current[1]
        length = math.hypot(dx, dy)
        if not math.isfinite(length) or length <= 0.0:
            raise LoadingSafetyError("Invalid direct return length")
        ux, uy = dx / length, dy / length

        def progress(pose):
            return (pose[0] - current[0]) * ux + (pose[1] - current[1]) * uy

        lift_at = progress(lift_point) - lift_radius
        if not 0 < lift_at < length:
            raise LoadingSafetyError("Return route does not contain the moving fork lift trigger")
        route = build_route([(2, current, ROUTE_STRAIGHT), (goal_id, goal, ROUTE_STRAIGHT)],
                            fork_height=FORK_DOWN_HEIGHT, verbose=False)
        return route, lambda sample: progress(sample.pose) >= lift_at

    wp = _pose(waypoint)
    seg1_dx, seg1_dy = wp[0] - current[0], wp[1] - current[1]
    len1 = math.hypot(seg1_dx, seg1_dy)
    seg2_dx, seg2_dy = goal[0] - wp[0], goal[1] - wp[1]
    len2 = math.hypot(seg2_dx, seg2_dy)
    if not (math.isfinite(len1) and len1 > 0.0 and math.isfinite(len2) and len2 > 0.0):
        raise LoadingSafetyError("Invalid waypoint return length")
    u1x, u1y = seg1_dx / len1, seg1_dy / len1
    u2x, u2y = seg2_dx / len2, seg2_dy / len2
    total_length = len1 + len2

    def progress(pose):
        px, py = pose[0], pose[1]
        # 段1: current -> wp
        t1 = (px - current[0]) * u1x + (py - current[1]) * u1y
        c1 = max(0.0, min(len1, t1))
        d1 = math.hypot(px - (current[0] + c1 * u1x), py - (current[1] + c1 * u1y))
        # 段2: wp -> goal
        t2 = (px - wp[0]) * u2x + (py - wp[1]) * u2y
        c2 = max(0.0, min(len2, t2))
        d2 = math.hypot(px - (wp[0] + c2 * u2x), py - (wp[1] + c2 * u2y))
        return (len1 + t2) if d2 < d1 else t1

    lift_at = progress(lift_point) - lift_radius
    if not 0 < lift_at < total_length:
        raise LoadingSafetyError("Return route does not contain the moving fork lift trigger")
    route = build_route(
        [
            (2, current, ROUTE_STRAIGHT),
            (int(waypoint_id), wp, ROUTE_STRAIGHT),
            (goal_id, goal, ROUTE_STRAIGHT),
        ],
        fork_height=FORK_DOWN_HEIGHT,
        verbose=False,
    )
    return route, lambda sample: progress(sample.pose) >= lift_at


def build_final_return_route(current_pose, start_pose, *, carriage_yaw=None):
    """第六箱沿车厢长轴退出至扫描起点所在的横向截面。"""
    current = _pose(current_pose)
    start = _pose(start_pose)
    (ux, uy), _, _ = _carriage_axes(carriage_yaw)
    distance = (start[0] - current[0]) * ux + (start[1] - current[1]) * uy
    return build_route([
        (20, current, ROUTE_STRAIGHT),
        (int(CONFIG.get("fixed_final_return_node_id", 57)),
         (current[0] + distance * ux, current[1] + distance * uy, current[2]), ROUTE_STRAIGHT),
    ], fork_height=FORK_DOWN_HEIGHT, verbose=False)


def _read_actual_pose(workflow, ws, context, fallback=None):
    try:
        return workflow._pose_tuple(workflow._read_pose_with_context(ws, context))
    except Exception as exc:
        if fallback is not None:
            print(f"警告：{context}读取失败，沿用最近实测位姿：{exc}")
            return _pose(fallback)
        raise


def _status_value_is_set(value):
    """Return whether a controller safety flag is asserted."""
    if value is None or value is False:
        return False
    if isinstance(value, (list, tuple, set)):
        return bool(value) and any(_status_value_is_set(item) for item in value)
    if isinstance(value, dict):
        return bool(value) and any(_status_value_is_set(item) for item in value.values())
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("", "0", "false", "none", "null", "[]", "{}"):
            return False
        try:
            return abs(float(text)) > 1e-9
        except ValueError:
            return True
    try:
        return abs(float(value)) > 1e-9
    except (TypeError, ValueError):
        return bool(value)


def _status_error_codes(status):
    """Normalize errorcode/errcode values returned by different firmwares."""
    if not isinstance(status, dict):
        return []
    raw = status.get("errorcode")
    if not _status_value_is_set(raw):
        raw = status.get("errcode")
    if not _status_value_is_set(raw):
        return []
    values = raw if isinstance(raw, (list, tuple, set)) else [raw]
    codes = []
    for value in values:
        try:
            codes.append(int(value))
            continue
        except (TypeError, ValueError):
            pass
        codes.extend(int(item) for item in re.findall(r"\d+", str(value)))
    return codes


class _TurnaroundSafetyError(RuntimeError):
    """A controller safety condition that must stop the 50-point flow."""


def _movement_is_zero(value):
    """Only an explicitly reported numeric zero counts as stopped."""
    if value is None:
        return False
    if value is False:
        return True
    if isinstance(value, (list, tuple, set)):
        return bool(value) and all(_movement_is_zero(item) for item in value)
    if isinstance(value, dict):
        return bool(value) and all(_movement_is_zero(item) for item in value.values())
    if isinstance(value, str) and not value.strip():
        return False
    try:
        return abs(float(value)) <= 1e-9
    except (TypeError, ValueError):
        return False


def _wait_for_turnaround_stop(ws, endpoint="当前路线终点", timeout=None):
    """Wait until the chassis reports ``movement=0`` before sending 1202.

    Route completion (TABLE 0x211=0) and the chassis motion flag are not
    simultaneous on all firmware versions.  This hand-off is intentionally
    local to the 50-point workflow: it never relaxes the safety checks inside
    ``rotate_in_place_to_yaw`` and never treats a failed status read as a
    stopped vehicle.
    """
    # Offline/unit-test callers historically pass a marker string instead of
    # a websocket.  There is no status channel to poll in that case; leave the
    # existing mocked rotation path untouched.  A real websocket always has
    # send/recv and therefore takes the strict safety path below.
    if not hasattr(ws, "send") or not hasattr(ws, "recv"):
        print("[原地掉头] 未连接状态WebSocket，跳过停车交接（仅限离线调用）", flush=True)
        return

    configured_interval = CONFIG.get("turnaround_stop_poll_interval", 0.05)
    try:
        poll_interval = float(configured_interval)
    except (TypeError, ValueError):
        poll_interval = 0.05
    if not math.isfinite(poll_interval) or poll_interval <= 0.0:
        poll_interval = 0.05

    print(
        "[原地掉头] 等待底盘停车（movement=0，上一条路线终点=%s）"
        % endpoint,
        flush=True,
    )
    deadline = None if timeout is None else time.monotonic() + float(timeout)
    last_read_warning = 0.0
    while True:
        if deadline is not None and time.monotonic() >= deadline:
            raise TimeoutError("等待底盘停车超时，禁止继续调头或握手")
        try:
            # Keep each status request short so a transient transport problem
            # does not turn a 50ms polling loop into a multi-second delay.
            status_timeout = max(0.05, min(1.0, poll_interval))
            try:
                status = get_agv_status(ws, timeout=status_timeout)
            except TypeError as exc:
                # Keep compatibility with lightweight test/dummy status
                # providers that implement the historical ``get(ws)`` shape.
                if "timeout" not in str(exc):
                    raise
                status = get_agv_status(ws)
            if not isinstance(status, dict):
                raise ValueError("底盘状态格式无效")

            hazards = []
            if _status_value_is_set(status.get("emgstop")) or _status_value_is_set(
                status.get("emgStop")
            ):
                hazards.append("急停")
            if _status_value_is_set(status.get("wheellock")) or _status_value_is_set(
                status.get("wheelLock")
            ):
                hazards.append("轮锁")
            if _status_value_is_set(status.get("issoftpause")) or _status_value_is_set(
                status.get("isSoftPause")
            ):
                hazards.append("软暂停")

            error_codes = _status_error_codes(status)
            # 60001 is the documented stale clearTask notice; numeric zero is
            # also returned in a list by a few firmware versions and is not an
            # active error.
            real_errors = [code for code in error_codes if code not in (0, 60001, 20202, 10032, 20215)]
            if real_errors:
                hazards.append("errorcode=%s" % real_errors)
            if hazards:
                if any(fork_motion._flag(status.get(key)) for key in ('issoftpause', 'isSoftPause')):
                    raise fork_motion.ObservedSoftStop("1202 blocked by soft stop", status)
                raise _TurnaroundSafetyError(
                    "底盘当前不能接受1202命令：%s" % "、".join(hazards)
                )

            if _movement_is_zero(status.get("movement")):
                terminal.detail("[原地掉头] 底盘已停车，开始1202掉头", flush=True)
                return
            try:
                route_idle = fork_motion.read_route_state(ws) == 0
            except Exception:
                route_idle = False
            if route_idle and fork_motion.wheel_speed_stopped(ws):
                terminal.detail("[原地掉头] 0x211=0 且 0x20 实测零速，跳过 movement 滞后开始1202掉头", flush=True)
                return
        except (_TurnaroundSafetyError, fork_motion.ObservedSoftStop):
            raise
        except Exception as exc:
            now = time.monotonic()
            # A broken/slow status endpoint must not flood the console at 20Hz.
            if now - last_read_warning >= 1.0:
                terminal.warning("[原地掉头] 读取底盘停车状态失败，继续重试：%s" % exc, flush=True)
                last_read_warning = now
        time.sleep(poll_interval)


def _hold_unknown_recovery(reason):
    from ..core.manual_recovery import RecoveryCancelled
    print('[\u6545\u969c\u6682\u505c] '+str(reason), flush=True)
    print('\u72b6\u6001\u65e0\u6cd5\u53ef\u9760\u6838\u5b9e\uff0c\u4e0d\u4f1a\u7ee7\u7eed\u4e0b\u53d1\u52a8\u4f5c\uff1b\u8f93\u5165q\u9000\u51fa', flush=True)
    while True:
        try:
            answer = input('> ').strip().lower()
        except EOFError:
            time.sleep(1.0)
            continue
        if answer == 'q':
            raise RecoveryCancelled('operator cancelled')


def _capture_paused_pose(ws, expected_map, reason):
    try:
        deadline = time.monotonic() + 3.0
        while True:
            status = get_agv_status(ws, timeout=0.5)
            if (not isinstance(status, dict)
                or status.get('pos', {}).get('mapname') != expected_map):
                raise RuntimeError('pause identity unknown')
            movement = status.get('movement')
            if movement in (0, '0') and movement is not None:
                return fork_motion.read_pose(ws)
            if movement not in (1, '1'):
                raise RuntimeError('pause stopped state unknown')
            if time.monotonic() >= deadline:
                raise RuntimeError('vehicle did not confirm stop')
            time.sleep(0.1)
    except Exception as exc:
        _hold_unknown_recovery(str(reason) + '; ' + str(exc))


def _read_recovery_idle_state(ws):
    from ..table_api import get_control_state
    from ..core.recovery_gate import require_controller_idle
    status = get_agv_status(ws, timeout=0.5)
    state = fork_motion.read_route_state(ws)
    pose = fork_motion.read_pose(ws)
    control = get_control_state(ws, timeout=0.5)
    require_controller_idle(control)
    return status, state, pose


def _rotate_with_manual_recovery(workflow, ws, recorder, box_index, phase,
                                 target_yaw=None, target_label=None, strict=False, announce_voice=True, expected_map=None, turn_window=None, angle_deg=None, turn_direction=None, restore_laser_area=None):
    """Preserve the original rotation target through a verified manual stop."""
    from ..core.manual_recovery import await_confirmation
    from ..core.route_fault_recovery import recover_owned_obstacle_stop, wait_for_owned_obstacle_release
    from ..core.recovery_gate import RecoveryBlocked
    # Experimental/mocked callers retain legacy behavior; only real six-box paths use this.
    if not strict:
        return _rotate_impl(workflow, ws, recorder, box_index, phase,
                            target_yaw=target_yaw, target_label=target_label, strict=strict, announce_voice=announce_voice, angle_deg=angle_deg, turn_direction=turn_direction, restore_laser_area=restore_laser_area)
    def rotation_precheck():
        status, _ = wait_for_owned_obstacle_release(ws, check_guard=True)
        fork_motion.check_status(status)
        if expected_map and status.get('pos', {}).get('mapname') != expected_map:
            raise RecoveryBlocked('rotation map changed')
        return status
    status = (_readonly_with_manual_recovery(ws, rotation_precheck, expected_map,
              'rotation_precheck', recorder=recorder, box_index=box_index, resume_obstacle=True)
              if expected_map else rotation_precheck())
    map_name = status.get('pos', {}).get('mapname')
    if not map_name:
        raise RecoveryBlocked('map unavailable before rotation')
    current_target = target_yaw
    goal = None
    while True:
        try:
            return _rotate_impl(workflow, ws, recorder, box_index, phase,
                                target_yaw=current_target, target_label=target_label, strict=strict,
                                announce_voice=announce_voice, turn_window=turn_window, angle_deg=angle_deg,
                                turn_direction=turn_direction if current_target == target_yaw else None,
                                restore_laser_area=restore_laser_area)
        except Exception as exc:
            from ..core.loading_safety import LoadingSafetyError
            if isinstance(exc, LoadingSafetyError):
                raise
            # Only a target captured inside the state machine can be resumed safely.
            exact_target = getattr(exc, 'rotation_target_yaw', None)
            if recover_owned_obstacle_stop(ws, exc, map_name):
                if exact_target is not None:
                    if not math.isfinite(float(exact_target)):
                        raise RecoveryBlocked('rotation target unavailable; do not guess') from exc
                    current_target = normalize_angle(float(exact_target))
                    target_label = 'original_rotation_target'
                announce_voice = False
                if recorder is not None:
                    recorder.record_event('rotation_obstacle_resumed', box_index=box_index,
                                          phase=phase, target_yaw=current_target)
                continue
            if exact_target is None or not math.isfinite(float(exact_target)):
                raise RecoveryBlocked('rotation target unavailable; do not guess') from exc
            goal = normalize_angle(float(exact_target))
            # _rotate_impl has already sent zero speed and closed the drive channel.
            pause_pose = _capture_paused_pose(ws, map_name, exc)
            snapshot = {'map': map_name, 'pause_pose': pause_pose}
            def read_current():
                return _read_recovery_idle_state(ws)
            if recorder is not None:
                recorder.record_event('manual_recovery_pause', box_index=box_index,
                                      phase=phase, message=str(exc), target_yaw=goal)
            await_confirmation(exc, snapshot, read_current)
            if recorder is not None:
                recorder.record_event('manual_recovery_continue', box_index=box_index,
                                      phase=phase, target_yaw=goal)
            current_target = goal
            target_label = 'original_rotation_target'


def _rotate(workflow, ws, recorder, box_index, phase, target_yaw=None,
            target_label=None, strict=False, announce_voice=True, expected_map=None, turn_window=None, angle_deg=None, turn_direction=None, restore_laser_area=None):
    """计时包含旋转前停车确认及旋转执行。"""
    started = time.monotonic()
    labels = {"turnaround_before_pickup": "取货前调头",
              "turnaround_before_box": "进库前调头",
              "turnaround_empty": "返回后空车调头"}
    label = labels.get(phase, "进库前重载调头" if phase == 'turnaround_loaded' else "原地调头")
    if terminal.active():
        terminal.reset_warnings()
        print(f"[第{box_index}箱] {label}开始", flush=True)
    status = "completed"
    try:
        result = _rotate_with_manual_recovery(workflow, ws, recorder, box_index, phase,
                              target_yaw=target_yaw, target_label=target_label,
                              strict=strict, announce_voice=announce_voice,
                              expected_map=expected_map, turn_window=turn_window, angle_deg=angle_deg,
                              turn_direction=turn_direction, restore_laser_area=restore_laser_area)
        if result is None:
            status = "unconfirmed"
        return result
    except BaseException as exc:
        status = "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
        raise
    finally:
        duration = max(0.0, time.monotonic() - started)
        description = {"completed": "完成", "unconfirmed": "结束，结果未确认",
                       "interrupted": "中断", "failed": "失败"}[status]
        print(f"[耗时] 第{box_index}箱 {label} {description}：{duration:.2f} 秒", flush=True)
        if recorder is not None:
            recorder.record_event("turnaround_timing", box_index=box_index, phase=phase,
                                  status=status, duration_s=duration)


def _rotate_impl(workflow, ws, recorder, box_index, phase, target_yaw=None,
            target_label=None, strict=False, announce_voice=True, turn_window=None, angle_deg=None, turn_direction=None, restore_laser_area=None):
    # 正式流程两次均相对当前位置调头；严格检查路线空闲和DONE。
    # 旧实验调用保留原兼容行为。
    endpoint = (f"handoff-{29 if box_index % 2 else 30}" if phase == "turnaround_before_pickup"
                else "50点" if phase == "turnaround_before_box" else "动态点2")
    options = CONFIG.get("rotate_in_place", {})
    if strict:
        _wait_for_turnaround_stop(ws, endpoint=endpoint, timeout=float(options.get("timeout", 120.0)))
    else:
        _wait_for_turnaround_stop(ws, endpoint=endpoint)
    target_label = target_label or (
        "POINT_20.yaw" if target_yaw is not None else "relative_angle"
    )
    planned_target = {
        "target": target_label,
        "target_yaw": None if target_yaw is None else float(target_yaw),
    }
    if target_yaw is not None:
        print(
            f"第{box_index}箱掉头目标：{target_label}，"
            f"目标yaw={float(target_yaw):.6f} rad",
            flush=True,
        )
    try:
        rotate_kwargs = {
            "timeout": float(options.get("timeout", 120.0)),
        }
        if strict:
            rotate_kwargs["require_route_idle"] = True
        if target_yaw is None:
            rotate_kwargs["angle"] = float(
                CONFIG.get("turnaround_rotation_angle_deg", 180.0)
                if angle_deg is None else angle_deg
            )
        else:
            rotate_kwargs["target_yaw"] = math.degrees(float(target_yaw))
        if turn_direction is not None:
            rotate_kwargs["turn_direction"] = turn_direction
        if not announce_voice:
            rotate_kwargs["announce_voice"] = False
        if restore_laser_area is not None:
            rotate_kwargs["restore_laser_area"] = int(restore_laser_area)
        if turn_window is None:
            result = rotate_in_place_to_yaw(ws, **rotate_kwargs)
        else:
            with turn_window(box_index, phase) as turn_check:
                result = rotate_in_place_to_yaw(ws, turn_check=turn_check, **rotate_kwargs)
    except TimeoutError as exc:
        # Never advance a legacy route while still waiting for a confirmed stop.
        if strict or getattr(exc, "rotation_state", None) == "STOP_HOLD":
            if recorder is not None:
                recorder.record_event("turnaround_failed", box_index=box_index,
                                      phase=phase, message=str(exc))
            raise
        # rotate_in_place_to_yaw 已在异常路径发送零速度并关闭内部
        # 1202 连接。超时不假设车辆已经完成目标角度；run() 后续会
        # 重新读取 TABLE 实际位姿，再以该位姿生成下一段路线。
        print(
            f"[原地掉头] 第{box_index}箱阶段{phase}掉头超时：{exc}；"
            "车辆已停止，继续执行后续路线（使用当前实际位姿）",
            flush=True,
        )
        if recorder is not None:
            recorder.record_event(
                "turnaround_timeout_continued",
                box_index=box_index,
                phase=phase,
                planned=planned_target,
                actual=None,
                message=(
                    "原地旋转超时；已停止并继续后续路线，"
                    "下一段路线使用重新读取的实时位姿"
                ),
            )
        return None
    if strict and (not isinstance(result, dict) or result.get("state") != "DONE"):
        raise RuntimeError(f"第{box_index}箱{phase}调头未报告DONE，禁止继续")
    final_pose = result.get("final_pose") if isinstance(result, dict) else None
    if final_pose is not None:
        print(
            f"第{box_index}箱掉头完成，实际yaw={_pose(final_pose)[2]:.6f}；"
            "yaw误差仅记录，不阻断后续路线"
        )
    if recorder is not None:
        recorder.record_event(
            "turnaround_completed", box_index=box_index, phase=phase,
            planned=planned_target, actual=final_pose,
            message=(
                f"原地旋转完成；目标为{target_label}"
                if target_yaw is not None
                else "原地旋转完成；后续路线使用实时起点且不做yaw阻断"
            ),
        )
    return final_pose


def _parse_pickup_error_payload(raw, box_index):
    """Validate the complete V1 payload for the current six-box cycle."""
    payload = json.loads(raw)
    if not isinstance(payload, dict):
        raise ValueError("误差消息必须是JSON对象")
    cycle = int(payload.get("cycle"))
    row = int(payload.get("row"))
    column = int(payload.get("column"))
    planned = tuple(float(v) for v in payload["planned_pickup_pose"])
    actual = tuple(float(v) for v in payload["actual_pickup_pose"])
    errors = tuple(float(payload[name]) for name in (
        "lateral_error_m", "longitudinal_error_m", "heading_error_rad",
    ))
    expected_row_column = (
        (int(box_index) - 1) // 2 + 1,
        (int(box_index) - 1) % 2 + 1,
    )
    if (
        payload.get("protocol") != "RACK_PICKUP_MOTION_ERROR_V1"
        or cycle != int(box_index)
        or (row, column) != expected_row_column
        or len(planned) != 3 or len(actual) != 3
        or not all(math.isfinite(v) for v in (*planned, *actual, *errors))
        or payload.get("lateral_positive_direction") != "pickup_facing_left"
    ):
        raise ValueError("误差消息字段无效或箱号/行列不匹配")
    # 驱动放箱补偿的是纯地图Y差值。协议中的lateral_error_m仍保留，
    # 用于和视觉侧横向投影做日志对照。
    payload["map_x_error_m"] = actual[0] - planned[0]
    payload["map_y_error_m"] = actual[1] - planned[1]
    return payload


def _wait_camera_ok(box_index, *, publish=True, log_prefix="50点握手"):
    """向握手话题发送 ``ok``，再等待同门返回纯文本 ``ok``。

    这里不能继续使用相机坐标队列：相机坐标订阅的是
    ``/agv/rack_pickup_pose``，而 50 点握手由同门发布到导航状态话题。
    本节点自己的发布由runtime层做本地回环抑制，不能被误认为外部确认。
    """
    if getattr(runtime, "ros_node", None) is None or getattr(
        runtime, "navigation_status_subscription", None
    ) is None:
        raise RuntimeError(
            "50点camera流程未建立 /agv/navigation_status 订阅，"
            "禁止在未收到同门ok的情况下继续"
        )
    runtime.begin_pickup_error_cycle(box_index)
    runtime.clear_navigation_status_messages()
    if publish:
        topic = CONFIG.get("navigation_status_topic", "/agv/navigation_status")
        if not runtime.publish_navigation_status("ok"):
            runtime.finish_pickup_error_cycle(box_index)
            raise RuntimeError("无法向%s发布50点握手ok" % topic)
        print(
            f"[{log_prefix}] 第{box_index}箱已发布 {topic}: ok",
            flush=True,
        )
    print(
        f"[{log_prefix}] 第{box_index}箱等待同门返回外部 ok",
        flush=True,
    )
    deadline = time.monotonic() + float(CONFIG.get("turnaround_confirmation_timeout", 210.0))
    received_ok = False
    while time.monotonic() < deadline:
        raw = runtime.pop_navigation_status_message()
        if raw is not None and str(raw).strip().lower() == "ok":
            print(
                f"[{log_prefix}] 第{box_index}箱收到外部 ok，允许原地掉头",
                flush=True,
            )
            received_ok = True
            break
        runtime.spin_once(timeout_sec=CONFIG.get("camera_pose_wait_timeout", 0.5))
    if not received_ok:
        runtime.finish_pickup_error_cycle(box_index)
        raise TimeoutError(f"等待第{box_index}箱50点纯文本ok超时")

    # c9按“误差JSON -> ok”顺序发布；允许短暂的ROS回调调度延迟，
    # 只消费当前箱号，旧箱/乱序消息不会污染本箱补偿。
    comp_cfg = CONFIG.get("pickup_lateral_compensation", {}) or {}
    if not bool(comp_cfg.get("enabled", True)):
        runtime.finish_pickup_error_cycle(box_index)
        return None
    wait_seconds = max(0.0, float(comp_cfg.get("message_timeout_s", 2.0)))
    comp_deadline = time.monotonic() + wait_seconds
    while True:
        if runtime.pickup_error_cycle_conflicted(box_index):
            print(
                f"[{log_prefix}] 第{box_index}箱收到冲突重复误差JSON，按0补偿。",
                flush=True,
            )
            runtime.finish_pickup_error_cycle(box_index)
            return None
        raw_error = runtime.pop_pickup_error_message(box_index)
        if raw_error is not None:
            try:
                payload = _parse_pickup_error_payload(raw_error, box_index)
                runtime.finish_pickup_error_cycle(box_index)
                return payload
            except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
                print(f"[{log_prefix}] 第{box_index}箱误差JSON无效，按0补偿：{exc}", flush=True)
                runtime.finish_pickup_error_cycle(box_index)
                return None
        remaining = comp_deadline - time.monotonic()
        if remaining <= 0.0:
            break
        runtime.spin_once(timeout_sec=min(0.1, remaining))
    print(
        f"[{log_prefix}] 第{box_index}箱未收到误差JSON，按0补偿继续。",
        flush=True,
    )
    runtime.finish_pickup_error_cycle(box_index)
    return None


def _manual_confirm(box_index, message):
    input(f"第{box_index}箱{message}，人工确认完成后按回车：")


def _wait_handshake_ok(box_index, recorder=None, ws=None, expected_map=None, require_3d=False,
                       *, external=False, loading_safety=None):
    """Publish once, then accept one external plain ok in this pickup window."""
    if runtime.ros_node is None or runtime.navigation_status_subscription is None:
        raise RuntimeError("握手流程未建立 /agv/navigation_status 订阅")
    if ws is not None:
        laser_missing = False

        def pickup_status_check(*, external_wait=False):
            nonlocal laser_missing
            if not external_wait and getattr(loading_safety, 'batch_suspended', False):
                from ..core.route_fault_recovery import wait_for_owned_obstacle_release
                initial, _ = wait_for_owned_obstacle_release(ws, check_guard=True)
            else:
                initial = get_agv_status(ws, timeout=0.5)
            if external_wait:
                if loading_safety is not None and getattr(loading_safety, "batch_suspended", False):
                    loading_safety.idle()
                fork_motion.check_pickup_status(initial, external_wait=True)
            else:
                fork_motion.check_pickup_status(initial)
            if expected_map and initial.get('pos', {}).get('mapname') != expected_map:
                raise RuntimeError('handshake map differs from batch plan')
            if require_3d and initial.get('statuCode') not in (6,'6'):
                raise RuntimeError('local handoff requires 3D localization')
            from ..route_control import _error_codes
            missing = 10050 in (_error_codes(initial.get('errorcode')) +
                                _error_codes(initial.get('errcode')))
            if missing != laser_missing:
                event = ('pickup_navigation_laser_missing' if missing else
                         'pickup_navigation_laser_recovered')
                message = ('导航激光丢失(10050)，保留握手，继续等待取货完成ok' if missing else
                           '导航激光丢失报警已消失，继续等待取货完成ok')
                print(f'[取货握手] 第{box_index}箱{message}', flush=True)
                if recorder is not None:
                    recorder.record_event(event, box_index=box_index, phase='pickup_wait',
                                          message=message, controller_status=initial)
                laser_missing = missing
            return initial
        initial_status = (_readonly_with_manual_recovery(ws, pickup_status_check, expected_map,
                            'handshake_precheck', recorder=recorder, box_index=box_index,
                            resume_obstacle=getattr(loading_safety, 'batch_suspended', False))
                          if expected_map else pickup_status_check())
        expected_map = initial_status.get('pos', {}).get('mapname')
        if not expected_map:
            raise RuntimeError('handshake map unavailable')
    runtime.finish_navigation_handshake()
    runtime.clear_pickup_error_messages()
    # Drain DDS callbacks queued while driving, before opening this box's window.
    for _ in range(32):
        runtime.spin_once(timeout_sec=0.0)
    try:
        # 先持久记录发送意图；重启后不得按日志自动重发。
        if recorder is not None:
            recorder.record_event("pickup_request_intent", box_index=box_index,
                                  phase="pickup_wait", topic=CONFIG["pickup_status_topic"])
        _ensure_pickup_peer_ready_before_ok(box_index, recorder=recorder)
        if external and loading_safety is not None:
            loading_safety.external_pickup(True)
        runtime.begin_navigation_handshake()
        if not runtime.publish_pickup_status("ok"):
            raise RuntimeError("无法发布取货握手ok")
        print(f"[取货握手] 第{box_index}箱已发送ok，等待师弟取货完成后回发ok", flush=True)
        from ..core.operator_pause import waiting
        next_check = time.monotonic()
        if external:
            print(f'[取货握手] 第{box_index}箱外部取货等待中，输入 q 后回车可结束本批', flush=True)
            with waiting(expected_map):
                _wait_external_pickup(box_index, ws, recorder, pickup_status_check)
            if loading_safety is not None:
                loading_safety.external_pickup(False)
        else:
            with waiting(expected_map):
                while not runtime.navigation_handshake_received():
                    runtime.spin_once(timeout_sec=0.1)
                    if ws is not None and time.monotonic() >= next_check:
                        next_check = time.monotonic() + 1.0
                        try:
                            pickup_status_check()
                        except Exception as exc:
                            from ..core.manual_recovery import await_confirmation
                            snapshot = {'map': expected_map, 'pause_pose': _capture_paused_pose(ws, expected_map, exc)}
                            def read_current():
                                return _read_recovery_idle_state(ws)
                            if recorder is not None:
                                recorder.record_event('manual_recovery_pause', box_index=box_index,
                                                      phase='pickup_wait', message=str(exc))
                            await_confirmation(exc, snapshot, read_current)
                            if recorder is not None:
                                recorder.record_event('manual_recovery_continue', box_index=box_index,
                                                      phase='pickup_wait')
        if terminal.active():
            print(f"[取货握手] 第{box_index}箱收到回 ok，取货完成", flush=True)
        if recorder is not None:
            recorder.record_event("pickup_acknowledged", box_index=box_index,
                                  phase="pickup_wait", topic=CONFIG["navigation_status_topic"])
    finally:
        runtime.finish_navigation_handshake()


def _ensure_pickup_peer_ready_before_ok(box_index, *, recorder=None):
    """发送 ok 前门控：若检测到师弟 nav6 未运行/正忙/扫描异常，则不发 ok。"""
    import sys
    from ..core.manual_recovery import ExternalPickupCancelled

    state_max_age = float(CONFIG.get("pickup_peer_state_max_age_s", 3.0))
    timeout_s = min(1.5, float(CONFIG.get("pickup_peer_discovery_timeout_s", 2.0)))
    while True:
        ready, reason, warnings = runtime.wait_for_pickup_peer_ready(
            timeout_s=timeout_s,
            pickup_topic=CONFIG["pickup_status_topic"],
            navigation_topic=CONFIG["navigation_status_topic"],
            state_topic=CONFIG.get("pickup_peer_state_topic", "/nav6/state"),
            state_max_age_s=state_max_age,
            require_idle=True,
            box_index=box_index,
        )
        for warn in warnings:
            print(f"[取货握手][提示] 第{box_index}箱：{warn}", flush=True)
        if ready:
            return
        print(f"[取货握手][阻断] 第{box_index}箱未发送 ok：{reason}", flush=True)
        if recorder is not None:
            recorder.record_event(
                "pickup_peer_not_ready", box_index=box_index,
                phase="pickup_wait", message=reason,
            )
        if not sys.stdin.isatty():
            raise RuntimeError(f"第{box_index}箱发送 ok 前师弟节点未就绪：{reason}")
        try:
            answer = input(
                f"[取货握手] 第{box_index}箱未发 ok，请确认师弟 nav6_node 已启动并空闲后按回车重检（输入 q 回车退出）："
            )
        except EOFError as exc:
            raise ExternalPickupCancelled(f"第{box_index}箱师弟节点未就绪，已取消握手（未发 ok）") from exc
        if answer.strip().lower() == "q":
            raise ExternalPickupCancelled(f"第{box_index}箱师弟节点未就绪，人工取消（未发 ok）")


def _wait_external_pickup(box, ws, recorder, check):
    """Watch the external handoff without taking ownership of its stop."""
    import select
    import sys
    from ..core.manual_recovery import ExternalPickupCancelled

    soft_was_set = False
    emg_was_set = False
    next_check = 0.
    prompt_shown = False
    ack_fast_triggered = False
    while True:
        runtime.spin_once(timeout_sec=.05)
        if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
            answer = sys.stdin.readline()
            if not answer or answer.strip().lower() == 'q':
                raise ExternalPickupCancelled('外部取货等待取消；未发送停车或清任务指令')
        ack_received = runtime.navigation_handshake_received()
        now = time.monotonic()
        if ack_received and not ack_fast_triggered:
            # 收到回 ok 立刻打破 0.5s 节流，第一时间验收停稳并接管。
            ack_fast_triggered = True
            next_check = 0.
        if now < next_check:
            continue
        next_check = now + (.05 if ack_received else .5)
        status = check(external_wait=True)
        from ..route_control import _error_codes
        all_codes = _error_codes(status.get('errorcode')) + _error_codes(status.get('errcode'))
        soft_flags = [status[key] for key in ('issoftpause', 'isSoftPause') if key in status]
        soft_error = 10003 in all_codes
        soft = soft_error or any(fork_motion._flag(value) for value in soft_flags)
        soft_released = bool(soft_flags) and all(value in (False, 0, '0') for value in soft_flags)
        emg_keys = ('emgstop', 'emgStop', 'wheellock', 'wheelLock', 'collisionwarning', 'collisionWarning')
        emg = (10001 in all_codes) or (20215 in all_codes) or any(fork_motion._flag(status.get(key)) for key in emg_keys)
        if emg != emg_was_set:
            emg_msg = '外部取货急停/安全暂停，继续等解除及原箱回 ok；输入 q 后回车退出' if emg else '外部急停/安全暂停已解除，保留原取货握手'
            print(f'[取货握手] 第{box}箱 {emg_msg}', flush=True)
            if recorder is not None:
                recorder.record_event('pickup_external_emg_pause' if emg else 'pickup_external_emg_clear',
                                      phase='pickup_wait', box_index=box, message=emg_msg)
            emg_was_set = emg
        if soft != soft_was_set:
            message = '外部取货软急停，继续等原箱回 ok；输入 q 后回车退出' if soft else '外部软急停已解除，保留原取货握手'
            print(f'[取货握手] 第{box}箱 {message}', flush=True)
            if recorder is not None:
                recorder.record_event('pickup_external_soft_pause' if soft else 'pickup_external_soft_clear',
                                      phase='pickup_wait', box_index=box, message=message)
            soft_was_set = soft
        if not ack_received:
            continue
        route_idle = fork_motion.read_route_state(ws) == 0
        stopped = route_idle and (not fork_motion._moving(status) or fork_motion.wheel_speed_stopped(ws))
        if emg or soft or not soft_released or not stopped:
            if not prompt_shown:
                print(f'[取货握手] 第{box}箱已收到回 ok，等车辆解除急停/软停并停稳；输入 q 后回车退出', flush=True)
                prompt_shown = True
            continue
        fork_motion.check_status(status)
        return


def _run_legacy_batch_turnaround(ws, tasks, *, start_pose, timeout, recorder,
                           carriage_yaw, mode, placement_prepared, map_context=None, return_goals=None):
    """Scan layout stays fixed; only pickup starts and outside returns vary."""
    from .. import workflow
    from ..core.configuration import validate_config
    from ..core.six_box import SixBoxMapContext, SixBoxReturnGoals

    map_context = map_context or SixBoxMapContext()
    if not isinstance(map_context, SixBoxMapContext):
        raise ValueError("六箱必须显式使用有效地图上下文")
    config = dict(CONFIG, workflow_mode="six_box", point_4_confirmation_mode=mode)
    validate_config(config, return_points_required=return_goals is None)
    if return_goals is None:
        return_goals = SixBoxReturnGoals.from_global_config(config, map_context)
    if not isinstance(return_goals, SixBoxReturnGoals) or return_goals.context != map_context:
        raise ValueError("退回目标与本批地图上下文不一致")
    tasks = list(tasks)
    if len(tasks) != 6 or [t.box_index for t in tasks] != list(range(1, 7)):
        raise ValueError("正式原地调头流程必须按1到6箱顺序执行完整六箱")
    if not placement_prepared:
        tasks = build_turnaround_tasks(tasks, carriage_yaw=carriage_yaw)
    start = _pose(start_pose)
    wait_mode = str(CONFIG.get("turnaround_wait_mode", "no_radar")).lower()
    if wait_mode not in ("radar", "no_radar"):
        raise ValueError("turnaround_wait_mode必须为radar或no_radar")
    profiles = {"turnaround_forward": "loading_route2",
                "turnaround_return": "return", "turnaround_final_return": "final_return"}
    node_speeds = {phase: get_node_speed(profile) for phase, profile in profiles.items()}
    returns = {index: return_goals.for_next_box(index + 1) for index in range(1, 6)}
    for task in tasks:
        for name in ("point_16", "point_17", "point_18", "point_20"):
            _pose(getattr(task, name))

    handoff_height = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    return_fork_height = float(CONFIG.get("turnaround_return_moving_fork_height_m", handoff_height))
    lift_radius = float(CONFIG.get("turnaround_return_lift_trigger_radius_m", 0.30))

    # Keep the live terminal summary compact and column-aligned.  These are
    # frozen local-map planning poses; actual arrival poses are logged per box.
    print("\n[六箱规划点位] 坐标系=%s；单位=m，yaw=rad" % map_context.frame, flush=True)
    print("箱号 | POINT_16 (x,y,yaw)              | POINT_17 (x,y,yaw)              | POINT_18 (x,y,yaw)                 | POINT_20 (x,y,yaw)", flush=True)
    print("-----+---------------------------------+---------------------------------+---------------------------------+---------------------------------", flush=True)
    for task in tasks:
        def fmt(p):
            return "(%8.3f,%8.3f,%7.2f)" % (p[0], p[1], p[2])
        print("%4d | %-31s | %-31s | %-31s | %-31s" % (
            task.box_index, fmt(task.point_16), fmt(task.point_17),
            fmt(task.point_18), fmt(task.point_20)), flush=True)
    print("[六箱规划点位] 实际到达20点会在每箱完成后单独打印误差。", flush=True)

    index = 1
    def emit(event, **data):
        _display_fork_event(event, data, index)
        if recorder is not None:
            recorder.record_event(event, phase="turnaround_fork", **data)

    def execute(route, task, phase, label, *, on_poll=None):
        left = bool(task.wait_left_flag) if wait_mode == "radar" else False
        right = bool(task.wait_right_flag) if wait_mode == "radar" else False
        return workflow._execute_route(
            ws, route, timeout, wait_mode, left, right,
            box_index=task.box_index, phase=phase, route_name=label,
            recorder=recorder, node_speed=node_speeds[phase],
            on_poll=on_poll, poll_interval=fork_motion.POLL_INTERVAL_S,
            retry_deviation=False,
        )

    try:
        terminal.detail(f"六箱地图={map_context.frame}：扫描点2交接；取货后相对180°调头；放货后退回再调头", flush=True)
        if recorder is not None:
            recorder.record_event("six_box_started", phase="six_box", map_context=vars(map_context),
                                  return_goals=return_goals.poses, confirmation_mode=mode, start_box=start_box, start_stage=start_stage)
        _wait_for_turnaround_stop(ws, endpoint="扫描结束点2",
                                  timeout=float(CONFIG.get("rotate_in_place", {}).get("timeout", 120.0)))
        results = []
        for index, task in enumerate(tasks, 1):
            if recorder is not None:
                recorder.record_box_plan(index, (index - 1) // 2 + 1,
                                         start if index == 1 else returns[index - 1], task)
                recorder.start_box(index)
            if mode == "handshake_turnaround":
                _wait_handshake_ok(index, recorder=recorder, ws=ws)
            else:
                _manual_confirm(index, "师弟取货并停车完成后")
            fork_motion.confirm_parked(ws)
            loaded_height = fork_motion.read_height(ws)
            emit("loaded_fork_height_preserved", box_index=index, height=loaded_height)
            _rotate(workflow, ws, recorder, index, "turnaround_loaded", strict=True)
            # Never reuse the scan/return goal if this fresh controller read fails.
            forward_start = _pose(_read_actual_pose(workflow, ws, f"第{index}箱重载调头后实时点2"))
            print(f"[动态点2] 第{index}箱调头后实际起点：{_format_pose_rad(forward_start)}", flush=True)
            forward = build_forward_route(task, forward_start, fork_height=loaded_height)
            _assert_route_points(forward, {2: forward_start, 16: task.point_16,
                                 17: task.point_17, 18: task.point_18, 20: task.point_20},
                                 f"第{index}箱进库")
            set_fixed_loading_route2_parameters(ws)
            execute(forward, task, "turnaround_forward", "当前点2->16->17->18->20")
            print(f"第{index}箱已到达POINT_20，开始降叉至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
            fork_motion.confirm_parked(ws)
            set_fork_height(ws, FORK_DOWN_HEIGHT)
            print(f"第{index}箱降叉至{FORK_DOWN_HEIGHT:.3f} m指令已发送", flush=True)
            fork_motion.wait_height_parked(ws, FORK_DOWN_HEIGHT, emit)
            print(f"第{index}箱货叉已降至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
            actual20 = _pose(_read_actual_pose(workflow, ws, f"第{index}箱降叉后POINT_20"))
            if index == 6:
                print("第6箱开始执行20->57", flush=True)
                set_fixed_final_return_parameters(ws)
                route = build_final_return_route(actual20, start, carriage_yaw=carriage_yaw)
                _assert_route_points(route, {20: actual20}, "第6箱最终返回")
                execute(route, task, "turnaround_final_return", "POINT_20实际位姿->扫描截面(57)")
                _wait_for_turnaround_stop(ws, endpoint="最终57点",
                                          timeout=float(CONFIG.get("rotate_in_place", {}).get("timeout", 120.0)))
            else:
                endpoint = returns[index]
                print(f"第{index}箱退回下一箱{index+1}交接点（调头前）：{_format_pose_rad(endpoint)}", flush=True)
                route = build_return_route(task, actual20, endpoint)
                _assert_route_points(route, {20: actual20, 18: task.point_18,
                                     17: task.point_17, 16: task.point_16, 2: endpoint},
                                     f"第{index}箱出库")
                set_fixed_return_parameters(ws)
                point16 = _pose(task.point_16)
                monitor = MovingForkMonitor(
                    sample=fork_motion.take_sample,
                    trigger=lambda sample, p=point16: math.hypot(
                        sample.pose[0] - p[0], sample.pose[1] - p[1]) <= lift_radius,
                    send_height=set_fork_height, target_height=return_fork_height,
                    emit=lambda event, **data: emit(event, box_index=index, **data),
                )
                execute(route, task, "turnaround_return", "20->18->17->16->配置退回点2",
                        on_poll=monitor)
                if not monitor.triggered or not monitor.acknowledged:
                    raise RuntimeError(f"第{index}箱出库未在16点附近行驶时确认调叉，停止后续交接")
                fork_motion.confirm_parked(ws)
                fork_motion.wait_height_parked(ws, return_fork_height, emit)
                emit("return_handoff_ready", box_index=index, target_height=return_fork_height,
                     overlap_observed=monitor.overlap_observed)
                _rotate(workflow, ws, recorder, index, "turnaround_empty", strict=True)
            results.append(actual20)
            if recorder is not None:
                recorder.finish_box(index, actual=actual20)
        if recorder is not None:
            recorder.finish_total()
        return results
    except BaseException:
        try:
            fork_motion.stop_failed_motion(ws, emit)
        except BaseException as stop_error:
            print(f"六箱异常后停车确认失败，请现场处理：{stop_error}", flush=True)
        raise


def _readonly_with_manual_recovery(ws, operation, expected_map, label, *, recorder=None, box_index=None):
    """Retry only read-only checks; unknown pause state cannot cause a motion."""
    from ..core.manual_recovery import await_confirmation, RecoveryCancelled
    while True:
        try:
            return operation()
        except Exception as exc:
            try:
                status = get_agv_status(ws, timeout=0.5)
                if (not isinstance(status, dict) or status.get('movement') not in (0, '0')
                    or status.get('movement') is None
                    or status.get('pos', {}).get('mapname') != expected_map):
                    raise RuntimeError('pause identity or stopped state unknown')
                paused_pose = fork_motion.read_pose(ws)
            except Exception as capture_error:
                print('[\u6545\u969c\u6682\u505c] %s: %s; %s' % (label, exc, capture_error), flush=True)
                print('\u6682\u505c\u72b6\u6001\u65e0\u6cd5\u6838\u5b9e\uff0c\u7981\u6b62\u81ea\u52a8\u6062\u590d\uff1b\u8f93\u5165q\u9000\u51fa', flush=True)
                while True:
                    try:
                        answer = input('> ').strip().lower()
                    except EOFError:
                        time.sleep(1.0)
                        continue
                    if answer == 'q':
                        raise RecoveryCancelled('operator cancelled') from exc
            snapshot = {'map':expected_map, 'pause_pose':paused_pose}
            if recorder is not None:
                recorder.record_event('manual_recovery_pause', box_index=box_index,
                                      phase=label, message=str(exc))
            await_confirmation(exc, snapshot, lambda:_read_recovery_idle_state(ws))
            if recorder is not None:
                recorder.record_event('manual_recovery_continue', box_index=box_index,
                                      phase=label)


def _wait_fork_with_manual_recovery(ws, target, emit, *, send=False, recorder=None,
                                    box_index=None, expected_map=None, obstacle_wait=None):
    from ..core.fork_recovery import recover_fork
    from ..config import FORK_HEIGHT_TOLERANCE
    def check_before():
        if obstacle_wait is None:
            before = get_agv_status(ws, timeout=.5)
        else:
            before, _ = obstacle_wait(ws, check_guard=True)
        fork_motion.check_status(before)
        if expected_map and before.get('pos', {}).get('mapname') != expected_map:
            raise RuntimeError('fork map differs from batch plan')
        return before
    before = (_readonly_with_manual_recovery(ws, check_before, expected_map, 'fork_precheck',
                                              recorder=recorder, box_index=box_index)
              if expected_map else check_before())
    map_name = before.get('pos', {}).get('mapname')
    if not map_name:
        raise RuntimeError('fork map unavailable')
    acknowledged = not send
    try:
        if send:
            set_fork_height(ws, target)
            acknowledged = True
            if terminal.active():
                print(f"[第{box_index}箱] 降叉指令已确认｜目标 {target:.3f} m", flush=True)
        return fork_motion.wait_height_parked(ws, target, emit, obstacle_wait=obstacle_wait)
    except Exception as exc:
        snapshot = {'map':map_name, 'pause_pose':_capture_paused_pose(ws, map_name, exc)}
        if recorder is not None:
            recorder.record_event('manual_recovery_pause', box_index=box_index,
                                  phase='fork_height', message=str(exc),
                                  target_height=target, command_acknowledged=acknowledged)
        def read_current():
            return _read_recovery_idle_state(ws)
        def resend_and_wait(value):
            if send:
                set_fork_height(ws, value)
            return fork_motion.wait_height_parked(ws, value, emit, obstacle_wait=obstacle_wait)
        return recover_fork(exc, snapshot, read_current,
                            lambda:fork_motion.read_height(ws), target,
                            FORK_HEIGHT_TOLERANCE, command_acknowledged=True,
                            wait_for_target=resend_and_wait)


def _readonly_with_manual_recovery(ws, operation, expected_map, label, *, recorder=None, box_index=None, resume_obstacle=False):
    """Retry only read-only checks; unknown pause state cannot cause a motion."""
    from ..core.manual_recovery import await_confirmation, RecoveryCancelled
    from ..core.route_fault_recovery import recover_owned_obstacle_stop
    while True:
        try:
            return operation()
        except Exception as exc:
            if resume_obstacle and recover_owned_obstacle_stop(ws, exc, expected_map):
                if recorder is not None:
                    recorder.record_event('precheck_obstacle_resumed', box_index=box_index, phase=label)
                continue
            try:
                status = get_agv_status(ws, timeout=0.5)
                if (not isinstance(status, dict) or status.get('movement') not in (0, '0')
                    or status.get('movement') is None
                    or status.get('pos', {}).get('mapname') != expected_map):
                    raise RuntimeError('pause identity or stopped state unknown')
                paused_pose = fork_motion.read_pose(ws)
            except Exception as capture_error:
                print('[\u6545\u969c\u6682\u505c] %s: %s; %s' % (label, exc, capture_error), flush=True)
                print('\u6682\u505c\u72b6\u6001\u65e0\u6cd5\u6838\u5b9e\uff0c\u7981\u6b62\u81ea\u52a8\u6062\u590d\uff1b\u8f93\u5165q\u9000\u51fa', flush=True)
                while True:
                    try:
                        answer = input('> ').strip().lower()
                    except EOFError:
                        time.sleep(1.0)
                        continue
                    if answer == 'q':
                        raise RecoveryCancelled('operator cancelled') from exc
            snapshot = {'map':expected_map, 'pause_pose':paused_pose}
            if recorder is not None:
                recorder.record_event('manual_recovery_pause', box_index=box_index,
                                      phase=label, message=str(exc))
            await_confirmation(exc, snapshot, lambda:_read_recovery_idle_state(ws))
            if recorder is not None:
                recorder.record_event('manual_recovery_continue', box_index=box_index,
                                      phase=label)


def _run_global_turnaround(ws, tasks, *, start_pose, timeout, recorder,
                           carriage_yaw, mode, placement_prepared, map_context=None, return_goals=None, loading_safety=None, first_handoff_pose=None, exit_section_yaw=None, door_zone=None, start_box=1, start_stage='pickup'):
    """Scan layout stays fixed; only pickup starts and outside returns vary."""
    if type(start_box) is not int or start_box not in range(1, 7):
        raise ValueError("起始箱号 start_box 必须为 1 到 6 的整数")
    if start_stage not in ('pickup', 'place'):
        raise ValueError("起始阶段 start_stage 必须为 pickup 或 place")
    from .. import workflow
    from ..core.configuration import validate_config
    from ..core.six_box import SixBoxMapContext, SixBoxReturnGoals

    map_context = map_context or SixBoxMapContext()
    if not isinstance(map_context, SixBoxMapContext):
        raise ValueError("六箱必须显式使用有效地图上下文")
    config = dict(CONFIG, workflow_mode="six_box", point_4_confirmation_mode=mode)
    validate_config(config, return_points_required=return_goals is None)
    if return_goals is None:
        return_goals = SixBoxReturnGoals.from_global_config(config, map_context)
    if not isinstance(return_goals, SixBoxReturnGoals) or return_goals.context != map_context:
        raise ValueError("退回目标与本批地图上下文不一致")
    tasks = list(tasks)
    if len(tasks) != 6 or [t.box_index for t in tasks] != list(range(1, 7)):
        raise ValueError("正式原地调头流程必须按1到6箱顺序执行完整六箱")
    if not placement_prepared:
        tasks = build_turnaround_tasks(tasks, carriage_yaw=carriage_yaw)
    start = _pose(start_pose)
    wait_mode = str(CONFIG.get("turnaround_wait_mode", "no_radar")).lower()
    if wait_mode not in ("radar", "no_radar"):
        raise ValueError("turnaround_wait_mode必须为radar或no_radar")
    profiles = {"turnaround_approach": "loading_route1", "turnaround_forward": "loading_route2",
                "turnaround_return": "return", "turnaround_final_return": "final_return"}
    node_speeds = {phase: get_node_speed(profile) for phase, profile in profiles.items()}
    from ..core.configuration import turnaround_pickup_pose, turnaround_return_pose
    local_batch = map_context.frame == "batch_map"
    # 扫完后的首程 2->29 / 2->30：第1箱优先用显式参数或 configs/motion.py 的 first_handoff_point；
    # 第2~6箱续跑直接按 turnaround_pickup_pose(start_box, config) 生成对应29/30交接点取货朝向。
    first_handoff_id = 29 if start_box % 2 else 30
    configured_first = config.get("first_handoff_point") if start_box == 1 else None
    first_handoff = (_pose(first_handoff_pose) if first_handoff_pose is not None else
                     None if local_batch else
                     _pose(configured_first) if configured_first is not None else
                     turnaround_pickup_pose(start_box, config))
    if carriage_yaw is None or not math.isfinite(float(carriage_yaw)):
        raise ValueError("缺少有效扫描车厢yaw，禁止执行六箱")
    if exit_section_yaw is not None and not math.isfinite(float(exit_section_yaw)):
        raise ValueError("原扫描退出截面的yaw无效")
    returns = {index: return_goals.for_next_box(index + 1) for index in range(1, 6)}
    for task in tasks:
        for name in ("point_16", "point_17", "point_18", "point_20"):
            _pose(getattr(task, name))

    from ..core.loading_safety import LoadingSafetyError
    from ..core.manual_recovery import ExternalPickupCancelled, RecoveryCancelled
    safety_config = config.get('loading_safety', {})
    use_door_gate = safety_config.get('suspended_enabled', False)
    use_person_detection = safety_config.get('person_detection_enabled', False)
    from ..control.door_motion import (
        LaserProtection, speed_route, speed_settings,
        switch_laser_area_if_enabled, wrap_return_laser_restore,
    )
    carriage_laser_area = int(config.get('laser_carriage_area', 2))
    laser_exit_m = float(((config.get('laser_switch_distances') or {}).get(map_context.frame) or {}).get('exit_m', 1.1))
    from ..core.route_fault_recovery import wait_for_owned_obstacle_release
    use_laser = config.get('laser_switch_at_dynamic_point2', False)
    if type(use_laser) is not bool:
        raise ValueError('激光防撞区域切换开关必须是布尔值')
    door_speed = speed_settings(config)

    def set_six_box_return_profile(stage):
        from ..control.motion import apply_motion_profile
        values = dict(config['fixed_route_parameters'][stage])
        if door_speed is not None:
            _, _, inside_speed, outside_speed = door_speed[:4]
            legacy_speed = get_node_speed(stage, config)
            if legacy_speed is None:
                legacy_speed = float(values['最大速度'])
            values['最大速度'] = max(legacy_speed if inside_speed is None else inside_speed,
                                 legacy_speed if outside_speed is None else outside_speed)
        profile_config = {'fixed_route_parameters': {stage: values}}
        apply_motion_profile(ws, stage, config=profile_config)
    if (use_laser or door_speed is not None) and door_zone is None:
        raise LoadingSafetyError('动态2点退库或门口限速需要本批门口坐标')
    if use_laser or use_door_gate:
        from dataclasses import replace
        opening = replace(door_zone, inside=0., outside=0.)
    if (use_door_gate or use_person_detection) and door_zone is None:
        raise LoadingSafetyError('门口悬空／视觉检测需要本批定位地图内的门口坐标')
    person_zone = None
    if use_person_detection:
        from dataclasses import replace
        person_zone = replace(door_zone, inside=0.0)

    def validate_door_route(route, *, returning=False, zone=door_zone, allow_inside_stop=False):
        zone.validate_route([node[1] for node in workflow._decode_route_writes(route)],
                            returning, allow_inside_stop=allow_inside_stop)

    handoff_height = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    return_fork_height = float(CONFIG.get("turnaround_return_moving_fork_height_m", handoff_height))
    lift_radius = float(CONFIG.get("turnaround_return_lift_trigger_radius_m", 0.30))

    try:
        initial_status = get_agv_status(ws, timeout=0.5)
        batch_map = initial_status.get('pos', {}).get('mapname')
        if not batch_map:
            raise RuntimeError('batch map unavailable')
        if map_context.map_name and map_context.map_name != batch_map:
            raise RuntimeError('execution map differs from planning context')
        _readonly_with_manual_recovery(ws, lambda: fork_motion.read_status(ws), batch_map,
                                       'batch_precheck', recorder=recorder, box_index=1)
    except Exception as exc:
        _hold_unknown_recovery(exc)
    safety = None
    person_detection = None
    laser = (LaserProtection(ws, recorder, config=config, frame=map_context.frame)
             if use_laser else None)
    index = 1
    def turn_window(box, phase):
        return safety.turn_window(laser, box, phase)

    turn_options = {'turn_window': turn_window} if use_door_gate else {}
    def checked(operation, label):
        def in_batch_frame():
            if local_batch:
                status=get_agv_status(ws,timeout=0.5)
                if (status.get('pos',{}).get('mapname')!=map_context.map_name
                        or status.get('statuCode') not in (6,'6')):
                    raise RuntimeError('local batch map/localization changed')
            value=operation()
            if local_batch:
                status=get_agv_status(ws,timeout=0.5)
                if (status.get('pos',{}).get('mapname')!=map_context.map_name
                        or status.get('statuCode') not in (6,'6')):
                    raise RuntimeError('local batch map/localization changed during read')
            return value
        return _readonly_with_manual_recovery(ws, in_batch_frame, batch_map, label,
                                              recorder=recorder, box_index=index,
                                              resume_obstacle=True)

    def confirm_batch_parked():
        fork_motion.confirm_parked(ws, obstacle_wait=wait_for_owned_obstacle_release)
    def emit(event, **data):
        _display_fork_event(event, data, index)
        if recorder is not None:
            recorder.record_event(event, phase="turnaround_fork", **data)

    def execute(route, task, phase, label, *, on_poll=None, continuation=False):
        from ..core.route_recovery import recover_route
        from ..core.route_fault_recovery import RouteFaultRecovery, read_obstacle_guard
        from ..core.recovery_gate import RecoveryBlocked, validate_recovery
        from ..table_api import get_control_state
        terminal.reset_warnings()
        managed = laser is not None and phase != 'turnaround_approach'
        patched = door_speed is not None and phase != 'turnaround_approach'
        if patched:
            original_speed = node_speeds[phase]
            if original_speed is None:
                original_speed = float(config['fixed_route_parameters'][profiles[phase]]['最大速度'])
            route, speeds = speed_route(route, door_zone, door_speed, original_speed,
                                       returning=phase != 'turnaround_forward', continuation=continuation)
            for node, pose, value in speeds:
                print(f"[第{task.box_index}箱][节点速度] {node} {_format_pose_rad(pose)}"
                      f"｜2F0请求 {value:.3f} m/s", flush=True)
            if recorder is not None:
                recorder.record_event('carriage_speed_requests', phase=phase, box_index=task.box_index,
                                      node_speeds=speeds, measured_speed=None)
        if managed:
            laser.verify(laser.selection)
            on_poll = laser.wrap(on_poll, door_zone, returning=phase != 'turnaround_forward')
        stage = {"turnaround_approach": "前往交接点", "turnaround_forward": "进库",
                 "turnaround_return": "退库", "turnaround_final_return": "退库至57点"}[phase]
        if terminal.active():
            print(f"[第{task.box_index}箱] {stage}开始｜{label}", flush=True)
        left = bool(task.wait_left_flag) if wait_mode == "radar" else False
        right = bool(task.wait_right_flag) if wait_mode == "radar" else False
        def route_precheck():
            status, _ = wait_for_owned_obstacle_release(ws, check_guard=True)
            fork_motion.check_status(status)
            return status
        before = checked(route_precheck, 'route_precheck')
        map_name = before.get('pos', {}).get('mapname')
        if not map_name:
            raise RecoveryBlocked('route map unavailable')
        from ..core import operator_pause

        def check_detection_phase(*, recovery=False):
            if safety is not None:
                if recovery:
                    if safety.failed or safety.closed:
                        raise LoadingSafetyError('原检测会话已失败或关闭')
                    if safety.task is not None:
                        if phase == 'turnaround_forward' and getattr(safety, 'roi_paused', False):
                            safety.retry_roi(fork_motion.read_pose(ws))
                        if hasattr(safety, '_collect'):
                            if safety.pending is not None:
                                safety._collect(fork_motion.read_pose(ws))
                        else:
                            safety._enabled()
                    state = safety._status()
                    seq = state.get('external_pause_seq')
                    if type(seq) is int:
                        safety.external_pause_seq = seq
                    if hasattr(safety, '_check_channels'):
                        safety._check_channels(state)
                    elif safety.task is not None and safety.phase == 'active':
                        for name in getattr(safety, 'task_channels', safety.cfg.channels):
                            channel = state.get('channels', {}).get(name, {})
                            if channel.get('enabled') is not True or channel.get('monitored') is not True:
                                raise LoadingSafetyError(f'原检测通道状态异常：{name}')
                future = getattr(safety, 'future', None)
                if getattr(safety, 'pending', None) is not None or (future is not None and not future.done()):
                    raise LoadingSafetyError('检测启停仍有未确认指令')
            if recovery and person_detection is not None:
                person_detection._require_subscriber()
            if laser is not None:
                connection = None if recovery else operator_pause.current().ws
                laser.verify(laser.selection, ws=connection)

        def report_recovery(event, *, message, **data):
            print(f'[第{task.box_index}箱][{stage}][路线恢复] {message}'
                  + (f'｜{data}' if data else ''), flush=True)
            if recorder is not None:
                recorder.record_event(event, phase=phase, box_index=task.box_index,
                                      message=message, **data)

        roi_phase = phase == 'turnaround_forward' and getattr(safety, 'roi_deferred', False)
        recovery = RouteFaultRecovery(ws, map_name,
                                      lambda: check_detection_phase(recovery=True),
                                      read_obstacle_guard, report_recovery,
                                      before_completion=safety.confirm_roi_before_dropoff if roi_phase else None)
        route_poll = on_poll

        def poll(poll_ws):
            if route_poll is not None:
                route_poll(poll_ws)
            recovery.sample_progress()

        pause = getattr(route_poll, 'wait_if_paused', None)
        next_guard_check = 0.

        def wait_for_running_route(poll_ws):
            nonlocal next_guard_check
            if pause is not None:
                elapsed = pause(poll_ws)
            elif time.monotonic() >= next_guard_check:
                next_guard_check = time.monotonic() + .2
                if read_obstacle_guard().get('owned') is True:
                    _, elapsed = wait_for_owned_obstacle_release(poll_ws, check_guard=True)
                else:
                    elapsed = 0.
            else:
                elapsed = 0.
            return elapsed

        poll.wait_if_paused = wait_for_running_route

        def track_started(_ws):
            if roi_phase:
                safety.warm_roi_after_start()
            if managed:
                laser.verify(laser.selection, announce=True)

        def invoke(writes):
            pause_option = {}
            if operator_pause.current() is not None:
                pause_option['operator_wait'] = lambda: operator_pause.waiting(
                    map_name, route_identity=lambda: recovery.identity, check=check_detection_phase)
            return workflow._execute_route(
                ws, writes, timeout, wait_mode, left, right,
                box_index=task.box_index, phase=phase, route_name=label,
                recorder=recorder, node_speed=None if patched else node_speeds[phase],
                **pause_option,
                on_poll=poll, poll_interval=fork_motion.POLL_INTERVAL_S,
                retry_deviation=False, on_started=track_started, fault_recovery=recovery,
            )
        try:
            actual = invoke(route)
            if managed:
                returning = phase != 'turnaround_forward'
                if laser.selection != (0 if returning else laser.carriage_area):
                    pose = actual if actual is not None else fork_motion.read_pose(ws)
                    laser.switch_at_boundary(_pose(pose), door_zone, returning=returning)
                laser.verify(laser.selection)
            return actual
        except Exception as exc:
            from ..core.loading_safety import LoadingSafetyError
            if managed or patched or isinstance(exc, LoadingSafetyError) or (safety is not None and safety.failed):
                raise
            snapshot = {'map': map_name, 'pause_pose': None if terminal.active() else _capture_paused_pose(ws, map_name, exc)}
            if recorder is not None:
                recorder.record_event('manual_recovery_pause', box_index=task.box_index,
                                      phase=phase, message=str(exc))
            def read_current():
                return (get_agv_status(ws, timeout=0.5), fork_motion.read_route_state(ws),
                        None if terminal.active() else fork_motion.read_pose(ws), get_control_state(ws, timeout=0.5))
            def resume_original():
                from ..core.route_recovery import matches_identity
                status, state, pose, control = read_current()
                validate_recovery(status, 0, pose, map_name, snapshot['pause_pose'])
                if type(state) is not int or state <= 0 or not matches_identity(recovery.identity, control):
                    raise RecoveryBlocked('retained route cannot be confirmed')
                if recorder is not None:
                    recorder.record_event('manual_recovery_continue', box_index=task.box_index,
                                          phase=phase, message='retained controller task')
                workflow.wait_for_route_stop(ws, timeout, wait_mode, left, right,
                                             on_poll=on_poll, poll_interval=fork_motion.POLL_INTERVAL_S,
                                             route_started=True)
                fork_motion.confirm_parked(ws)
                status, state, pose, control = read_current()
                nodes = workflow._decode_route_writes(route)
                if not nodes or not recovery.identity or type(state) is not int or state != 0:
                    raise RecoveryBlocked('route completion not confirmed')
                if (control.get('result') != 1 or control.get('result_index') != recovery.identity['run']):
                    raise RecoveryBlocked('controller route completion identity unknown')
                validate_recovery(status, state, pose, map_name, pose)
                if terminal.active():
                    pose = fork_motion.read_pose(ws)
                if recorder is not None:
                    recorder.record_event('manual_recovery_completed', box_index=task.box_index,
                                          phase=phase, actual_pose=pose)
                return pose
            return recover_route(exc, snapshot, read_current,
                                 saved_identity=recovery.identity, resume_route=resume_original)


    def exit_routes(task, current, dynamic2, goal, goal_id, include16):
        # Both the restored position and next endpoint must remain on the
        # outside of the same doorway plane; the continuation is straight.
        if min(door_zone.project(pose)[0] for pose in (dynamic2, goal)) <= 0:
            raise LoadingSafetyError('动态2点或退库终点不在车厢门外')
        first = build_return_route(task, current, dynamic2, endpoint_id=2,
                                   include_point16=include16)
        opening.validate_route([node[1] for node in workflow._decode_route_writes(first)], True)
        if math.dist(dynamic2[:2], goal[:2]) <= .02:
            if abs(math.remainder(dynamic2[2]-goal[2], 2*math.pi)) > math.radians(5):
                raise LoadingSafetyError('动态2点与原退库终点重合，但航向不一致')
            tail = None
        else:
            tail = build_route([(2, dynamic2, ROUTE_STRAIGHT), (goal_id, goal, ROUTE_STRAIGHT)],
                               fork_height=return_fork_height if task.box_index < 6 else FORK_DOWN_HEIGHT,
                               verbose=False)
        return first, tail

    def validate_return_monitor(task, route, current, dynamic2, include16, zone):
        allow_inside_stop = zone is door_zone and task.box_index in (5, 6)
        if laser is None or task.box_index < 6:
            validate_door_route(route, returning=True, zone=zone,
                                allow_inside_stop=allow_inside_stop)
            return
        goal_id, goal, _ = workflow._decode_route_writes(route)[-1]
        first, tail = exit_routes(task, current, dynamic2, goal, goal_id, include16)
        coords = [node[1] for node in workflow._decode_route_writes(first)]
        if tail is not None:
            coords.extend(node[1] for node in workflow._decode_route_writes(tail)[1:])
        zone.validate_route(coords, True, allow_inside_stop=allow_inside_stop)

    def return_via_dynamic2(task, current, dynamic2, route, phase, include16, on_poll,
                            *, lift_monitor=None):
        goal_id, goal, _ = workflow._decode_route_writes(route)[-1]
        first, tail = exit_routes(task, current, dynamic2, goal, goal_id, include16)
        execute(first, task, phase, '20→本箱动态2点', on_poll=on_poll)
        fork_motion.confirm_parked(ws)
        pose = _pose(_read_actual_pose(workflow, ws, '动态2点恢复激光防撞'))
        status = get_agv_status(ws, timeout=.5)
        fork_motion.check_status(status)
        if status.get('pos', {}).get('mapname') != batch_map:
            raise LoadingSafetyError('退回动态2点后地图改变，禁止开始下一段')
        if door_zone.project(pose)[0] <= 0:
            raise LoadingSafetyError('退库后车辆仍在门内，禁止开始下一段')
        print(f"[第{task.box_index}箱] 动态2点已停稳｜实际 {_format_pose_rad(pose)}", flush=True)
        if lift_monitor is not None:
            if not lift_monitor.triggered or not lift_monitor.acknowledged:
                raise LoadingSafetyError('未在退回动态2点前确认行驶升叉')
            _wait_fork_with_manual_recovery(ws, return_fork_height, emit, recorder=recorder,
                                            box_index=task.box_index, expected_map=batch_map)
        if tail is not None:
            # Rebuild from the measured stop, without changing the original goal.
            tail = build_route([(2, pose, ROUTE_STRAIGHT), (goal_id, goal, ROUTE_STRAIGHT)],
                               fork_height=return_fork_height if task.box_index < 6 else FORK_DOWN_HEIGHT,
                               verbose=False)
            print(f"[第{task.box_index}箱] 继续到{goal_id}点 {_format_pose_rad(goal)}", flush=True)
            execute(tail, task, phase, f'本箱动态2点→{goal_id}', on_poll=on_poll, continuation=True)
        laser.verify(0)

    try:
        if mode == "handshake_turnaround":
            first_description=f"先2→{first_handoff_id}再交接" if first_handoff_pose is not None or not local_batch else "当前位置交接"
            terminal.detail(f"六箱地图={map_context.frame}：从第{start_box}箱开始，首程{first_description}；后续交接点先空车调头再握手；取货完成后对齐车厢yaw", flush=True)
        else:
            terminal.detail(f"六箱地图={map_context.frame}：到交接点人工确认取货，完成后对齐车厢yaw", flush=True)
        if recorder is not None:
            recorder.record_event("six_box_started", phase="six_box", map_context=vars(map_context),
                                  return_goals=return_goals.poses, confirmation_mode=mode)
        _wait_for_turnaround_stop(ws, endpoint="扫描结束点2",
                                  timeout=float(CONFIG.get("rotate_in_place", {}).get("timeout", 120.0)))
        from ..control.loading_safety import create as create_loading_safety
        options = {'door_zone': door_zone} if use_door_gate else {}
        safety = loading_safety if loading_safety is not None else create_loading_safety(ws, config, batch_map, recorder, **options)
        if safety is not None and safety.map_name != batch_map:
            raise LoadingSafetyError('Safety session differs from the execution map')
        if use_door_gate and (safety is None or getattr(safety, 'zone', None) != door_zone):
            raise LoadingSafetyError('悬空检测会话与本批门口坐标未绑定')
        if use_person_detection:
            from ..control.person_detection import PersonDetection
            person_detection = PersonDetection(ws, person_zone, batch_map, recorder)
        if laser is not None:
            laser.ensure_restored_at_start()
        first_start = _pose(checked(lambda: _read_actual_pose(workflow, ws, f"第{start_box}箱2到{first_handoff_id}实际起点"), "first_start"))
        initial_move = (start_stage == 'pickup') and not (local_batch and first_handoff_pose is None)
        if not initial_move:
            first_handoff = first_start  # legacy local modes hand off at current C
        if use_door_gate or use_person_detection:
            from ..control.door_loading import CARGO_Y_LIMIT_DISTANCE_M
            waypoint_outside_m = float(config.get("turnaround_return_door_waypoint_outside_m", 2.1))
            waypoint21_preview = (_build_return_door_waypoint(door_zone, carriage_yaw, waypoint_outside_m)
                                  if door_zone is not None else None)
            for task in tasks[start_box - 1:]:
                box = task.box_index
                include16 = True
                outside_pose = (first_start if start_stage == 'place' else first_handoff) if box == start_box else returns[box-1]
                try:
                    forward = build_forward_route(task, outside_pose, include_point16=include16)
                    if box == 6:
                        route = build_final_return_route(task.point_20, start, carriage_yaw=(
                            carriage_yaw if exit_section_yaw is None else exit_section_yaw))
                    else:
                        endpoint_id = 29 if (box + 1) % 2 else 30
                        lift_point = task.point_16 if include16 else task.point_17
                        route, _ = _build_direct_handoff_return(
                            task.point_20, returns[box], endpoint_id, lift_point, lift_radius,
                            waypoint=waypoint21_preview, waypoint_id=21)
                    if use_door_gate:
                        if (getattr(safety, 'batch_cargo', False) and box in (1, 3, 5)):
                            endpoint = workflow._decode_route_writes(route)[-1][1]
                            endpoint_depth = door_zone.project(endpoint)[0]
                            if endpoint_depth < CARGO_Y_LIMIT_DISTANCE_M:
                                raise LoadingSafetyError(
                                    f'第{box}箱返程终点距门框仅{endpoint_depth:.2f}米，'
                                    '不足3.0米，无法恢复货箱Y上限')
                        validate_door_route(forward, zone=opening)
                        validate_return_monitor(task, route, task.point_20, outside_pose, include16, opening)
                    if use_person_detection:
                        validate_door_route(forward, zone=person_zone)
                        validate_return_monitor(task, route, task.point_20, outside_pose, include16, person_zone)
                except LoadingSafetyError as exc:
                    raise LoadingSafetyError(f'第{box}箱门口路线校验失败: {exc}') from exc
        if initial_move:
            first_route = build_route([(2, first_start, ROUTE_STRAIGHT),
                                       (first_handoff_id, first_handoff, ROUTE_STRAIGHT)],
                                      fork_height=handoff_height, verbose=False)
            _assert_route_points(first_route, {2: first_start, first_handoff_id: first_handoff}, f"第{start_box}箱交接")
            set_fixed_loading_route1_parameters(ws)
            execute(first_route, tasks[start_box - 1], "turnaround_approach", f"2->{first_handoff_id}",
                    on_poll=safety if use_door_gate else None)
            checked(confirm_batch_parked, "confirm_parked")
        batch_started = time.monotonic()
        box_durations = []
        results = []
        for task in tasks[start_box - 1:]:
            index = task.box_index
            box_started = time.monotonic()
            pickup_elapsed = 0.0
            loaded_turn_elapsed = 0.0
            forward_elapsed = 0.0
            return_elapsed = 0.0
            if recorder is not None:
                recorder.record_box_plan(index, (index - 1) // 2 + 1,
                                         first_handoff if index == start_box else returns[index - 1], task)
                recorder.start_box(index)
            direct_place_this_box = (start_stage == 'place' and index == start_box)
            need_loaded_turn = True
            if direct_place_this_box:
                checked(confirm_batch_parked, "confirm_parked")
                loaded_height = checked(lambda: fork_motion.read_height(ws), "read_loaded_height")
                emit("loaded_fork_height_preserved", box_index=index, height=loaded_height)
                from ..core.resume_state import direct_place_needs_loaded_turn
                place_pose = _pose(checked(lambda: _read_actual_pose(workflow, ws, f"第{index}箱直接放货起点"), "direct_place_start"))
                need_loaded_turn, yaw_diff_deg = direct_place_needs_loaded_turn(place_pose[2], float(carriage_yaw))
                if need_loaded_turn:
                    print(f"[续跑放货] 第{index}箱车头与车厢夹角 {yaw_diff_deg:.1f}°（>45°），先执行重载调头再进库", flush=True)
                else:
                    print(f"[续跑放货] 第{index}箱车头已对准车厢（偏差 {yaw_diff_deg:.1f}° ≤45°），跳过重载调头，直接进库 2->16->17->18->20", flush=True)
            else:
                if mode == "handshake_turnaround":
                    # 后续箱在上一箱出库结束时已刚确认停稳与目标叉高，相同高度下跳过紧邻重复轮询。
                    if index == start_box or abs(return_fork_height - handoff_height) > 1e-6:
                        checked(confirm_batch_parked, "confirm_parked")
                        _wait_fork_with_manual_recovery(ws, handoff_height, emit, recorder=recorder, box_index=index,
                                                       expected_map=batch_map, obstacle_wait=wait_for_owned_obstacle_release)
                    if index > start_box:
                        bp_angle = _before_pickup_rotation_angle_deg(index, returns[index - 1], config, return_poses=returns)
                        bp_dir = "逆时针" if bp_angle > 0 else "顺时针"
                        print(f"[第{index}箱] 取货前调头方向：{bp_dir} {bp_angle:+.1f}°（货叉朝奇偶点中心扫过）", flush=True)
                        _rotate(workflow, ws, recorder, index, "turnaround_before_pickup", strict=True, expected_map=batch_map, angle_deg=bp_angle, **turn_options)
                        checked(confirm_batch_parked, "confirm_parked")
                    _t_pickup = time.monotonic()
                    _wait_handshake_ok(index, recorder=recorder, ws=ws, expected_map=batch_map,
                                       require_3d=local_batch, external=True, loading_safety=safety)
                    pickup_elapsed = max(0.0, time.monotonic() - _t_pickup)
                    from ..control.rotation import _announce_rotation, RotationServices
                    _announce_rotation(ws, CONFIG, RotationServices().voice_connect)
                else:
                    if index > start_box:
                        bp_angle = _before_pickup_rotation_angle_deg(index, returns[index - 1], config, return_poses=returns)
                        bp_dir = "逆时针" if bp_angle > 0 else "顺时针"
                        print(f"[第{index}箱] 取货前调头方向：{bp_dir} {bp_angle:+.1f}°（货叉朝奇偶点中心扫过）", flush=True)
                        _rotate(workflow, ws, recorder, index, "turnaround_before_pickup", strict=True, expected_map=batch_map, angle_deg=bp_angle, **turn_options)
                        checked(confirm_batch_parked, "confirm_parked")
                    _t_pickup = time.monotonic()
                    _manual_confirm(index, "师弟取货并停车完成后")
                    pickup_elapsed = max(0.0, time.monotonic() - _t_pickup)
                # 实车外部握手返回前已严格确认 0x211==0、软停解除且停稳，避免紧邻重复 RPC 轮询。
                if mode != "handshake_turnaround" or not (hasattr(ws, "send") and hasattr(ws, "recv")):
                    checked(confirm_batch_parked, "confirm_parked")
                loaded_height = checked(lambda: fork_motion.read_height(ws), "read_loaded_height")
                emit("loaded_fork_height_preserved", box_index=index, height=loaded_height)
            if need_loaded_turn:
                from ..control.rotation import choose_loaded_turn_direction_from_2d_lidar
                loaded_turn_dir, loaded_lidar_info = choose_loaded_turn_direction_from_2d_lidar(ws, config=config)
                if loaded_lidar_info and loaded_lidar_info.get("mode") == "auto_2d_lidar":
                    if loaded_turn_dir is not None:
                        d_left = float(loaded_lidar_info["left_clearance_m"])
                        d_right = float(loaded_lidar_info["right_clearance_m"])
                        min_safe = float((config.get("rotate_in_place") or {}).get("loaded_turn_lidar_min_safe_m", 1.8))
                        dir_cn = "顺时针转（货叉向车头左手边空地摆过去）" if loaded_turn_dir == "cw" else "逆时针转（货叉向车头右手边空地摆过去）"
                        warn = "｜[注意：两侧净空均偏窄，已选较宽侧]" if max(d_left, d_right) < min_safe else ""
                        print(
                            f"[第{index}箱] 重载调头2D雷达净空：左侧 {d_left:.2f} m｜右侧 {d_right:.2f} m"
                            f" → {dir_cn}{warn}",
                            flush=True,
                        )
                    elif loaded_lidar_info.get("fallback") not in (None, "mock_ws"):
                        print(
                            f"[第{index}箱] 重载调头2D雷达读数不可用（{loaded_lidar_info.get('fallback')}），回退默认方向",
                            flush=True,
                        )
                elif loaded_turn_dir is not None:
                    dir_cn = "顺时针转（货叉向车头左手边摆）" if loaded_turn_dir == "cw" else "逆时针转（货叉向车头右手边摆）"
                    print(f"[第{index}箱] 重载调头方向（配置固定）：{dir_cn}", flush=True)
                _t_turn = time.monotonic()
                loaded_restore = ({} if use_door_gate else {"restore_laser_area": carriage_laser_area})
                _rotate(workflow, ws, recorder, index, "turnaround_loaded",
                        target_yaw=float(carriage_yaw), target_label="carriage_yaw", strict=True,
                        announce_voice=(mode != "handshake_turnaround"), expected_map=batch_map,
                        turn_direction=loaded_turn_dir, **loaded_restore, **turn_options)
                if laser is not None and not use_door_gate:
                    laser.selection = carriage_laser_area
                loaded_turn_elapsed = max(0.0, time.monotonic() - _t_turn)
            # Never reuse the scan/return goal if this fresh controller read fails.
            forward_start = _pose(checked(lambda: _read_actual_pose(workflow, ws, f"第{index}箱重载调头后实时点2"), "forward_start"))
            terminal.detail(f"[动态点2] 第{index}箱调头后实际起点：{_format_pose_rad(forward_start)}", flush=True)
            include_point16 = True
            forward = build_forward_route(task, forward_start, fork_height=loaded_height,
                                          include_point16=include_point16)
            forward_points = {2: forward_start, 17: task.point_17,
                              18: task.point_18, 20: task.point_20}
            if include_point16:
                forward_points[16] = task.point_16
            _assert_route_points(forward, forward_points, f"第{index}箱进库")
            if _debug_logging_enabled():
                points = " → ".join(f"{node}={_format_pose_rad(forward_points[node])}"
                                    for node in sorted(forward_points))
                print(f"[第{index}箱] 进库点位 (x, y, yaw；米、米、弧度)｜{points}", flush=True)
            if laser is not None:
                opening.validate_route([node[1] for node in workflow._decode_route_writes(forward)], False)
                if index == 6:
                    anticipated = build_final_return_route(task.point_20, start, carriage_yaw=(
                        carriage_yaw if exit_section_yaw is None else exit_section_yaw))
                    goal_id, goal, _ = workflow._decode_route_writes(anticipated)[-1]
                    exit_routes(task, task.point_20, forward_start, goal, goal_id, include_point16)
            entry_safety = safety if index != 1 or use_door_gate else None
            if index == 1 and not getattr(safety, "batch_cargo", False):
                if terminal.active():
                    print("[第1箱] 跳过货箱检测", flush=True)
                if safety is not None:
                    emit("loading_safety_skipped", box_index=index, reason="first_box",
                         channels=("cargo",))
            door_safety = entry_safety if use_door_gate else None
            if door_safety is not None:
                validate_door_route(forward, zone=opening)
                door_safety.begin(task, forward_start, defer_dynamic=True)
            elif entry_safety is not None:
                entry_safety.prepare(task, forward_start)
            set_fixed_loading_route2_parameters(ws)
            forward_label = ("当前点2->16->17->18->20" if include_point16
                             else "当前点2->17->18->20")
            forward_poll = entry_safety
            if person_detection is not None:
                validate_door_route(forward, zone=person_zone)
                person_detection.begin(index, forward_start)
                forward_poll = person_detection.wrap(forward_poll)
            if laser is not None:
                print(f"[第{index}箱] 动态2点 (x,y,yaw)={_format_pose_rad(forward_start)}", flush=True)
                laser.box = index
                laser.switch_to(carriage_laser_area, reason=f"放货进库全程使用区域 {carriage_laser_area}")
            else:
                switch_laser_area_if_enabled(
                    ws, carriage_laser_area,
                    reason=f"放货进库全程使用区域 {carriage_laser_area}", box=index,
                )
            _t_fwd = time.monotonic()
            with entry_warning(ws):
                arrival = execute(forward, task, "turnaround_forward", forward_label,
                                  on_poll=forward_poll)
                if laser is not None:
                    laser.verify(laser.carriage_area)
                if door_safety is not None:
                    door_safety.end_traversal()
                elif entry_safety is not None:
                    entry_safety.arrive()
                if person_detection is not None:
                    person_detection.at_dropoff()
                checked(lambda: fork_motion.confirm_parked(ws, obstacle_wait=wait_for_owned_obstacle_release),
                        "confirm_parked")
                if terminal.active():
                    planned = _format_pose_rad(task.point_20)
                    measured = _format_pose_rad(arrival) if arrival is not None else "未读到到站位姿"
                    error = (f"｜平面偏差 {math.dist(arrival[:2], task.point_20[:2]):.3f} m"
                             if arrival is not None else "")
                    print(f"[第{index}箱] 20点已停稳 (x, y, yaw；米、米、弧度)"
                          f"｜目标 {planned}｜实际 {measured}{error}", flush=True)
                print(f"[第{index}箱] 准备降叉至 {FORK_DOWN_HEIGHT:.3f} m", flush=True)
                _wait_fork_with_manual_recovery(ws, FORK_DOWN_HEIGHT, emit, send=True,
                                                recorder=recorder, box_index=index, expected_map=batch_map,
                                                obstacle_wait=wait_for_owned_obstacle_release)
                print(f"第{index}箱货叉已降至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
            forward_elapsed = max(0.0, time.monotonic() - _t_fwd)
            actual20 = _pose(checked(lambda: _read_actual_pose(workflow, ws, f"第{index}箱降叉后POINT_20"), "actual20"))
            _t_ret = time.monotonic()
            if terminal.active() and arrival is None:
                print(f"[第{index}箱] 20点降叉后实测 (x, y, yaw；米、米、弧度)"
                      f"｜{_format_pose_rad(actual20)}", flush=True)
            if index == 6:
                terminal.detail("第6箱开始执行20->57", flush=True)
                set_six_box_return_profile('final_return')
                route = build_final_return_route(actual20, start, carriage_yaw=(
                    carriage_yaw if exit_section_yaw is None else exit_section_yaw))
                _assert_route_points(route, {20: actual20}, "第6箱最终返回")
                if door_safety is not None:
                    validate_return_monitor(task, route, actual20, forward_start, include_point16, opening)
                    door_safety.begin(task, actual20, returning=True)
                return_poll = door_safety
                if person_detection is not None:
                    validate_return_monitor(task, route, actual20, forward_start, include_point16, person_zone)
                    return_poll = person_detection.wrap(return_poll, returning=True)
                if laser is not None:
                    return_via_dynamic2(task, actual20, forward_start, route, "turnaround_final_return",
                                        include_point16, return_poll)
                else:
                    return_poll = wrap_return_laser_restore(return_poll, door_zone, laser_exit_m, box=index)
                    execute(route, task, "turnaround_final_return", "POINT_20实际位姿->扫描截面(57)",
                            on_poll=return_poll)
                    switch_laser_area_if_enabled(ws, 0, reason="第6箱退库完成恢复区域 0", box=index)
                if door_safety is not None:
                    door_safety.end_traversal()
                _wait_for_turnaround_stop(ws, endpoint="最终57点",
                                          timeout=float(CONFIG.get("rotate_in_place", {}).get("timeout", 120.0)))
                if terminal.active():
                    print("[第6箱] 已退到57点并停稳", flush=True)
            else:
                endpoint = returns[index]
                terminal.detail(f"第{index}箱退回下一箱{index+1}交接点（调头前）：{_format_pose_rad(endpoint)}", flush=True)
                endpoint_id = 29 if (index + 1) % 2 else 30
                lift_node = 16 if include_point16 else 17
                lift_point = task.point_16 if include_point16 else task.point_17
                waypoint_outside_m = float(config.get("turnaround_return_door_waypoint_outside_m", 2.1))
                waypoint21 = (_build_return_door_waypoint(door_zone, carriage_yaw, waypoint_outside_m)
                              if door_zone is not None else None)
                route, lift_trigger = _build_direct_handoff_return(
                    actual20, endpoint, endpoint_id, lift_point, lift_radius,
                    waypoint=waypoint21, waypoint_id=21)
                return_points = ({2: actual20, 21: waypoint21, endpoint_id: endpoint}
                                 if waypoint21 is not None else {2: actual20, endpoint_id: endpoint})
                if laser is not None:
                    validate_door_route(route, returning=True, zone=opening)
                    if door_zone.project(endpoint)[0] <= laser.exit_m:
                        raise LoadingSafetyError("Direct return ends before laser area restoration")
                _assert_route_points(route, return_points, f"第{index}箱出库")
                set_six_box_return_profile('return')
                monitor = MovingForkMonitor(
                    sample=fork_motion.take_sample, trigger=lift_trigger,
                    send_height=set_fork_height, target_height=return_fork_height,
                    emit=lambda event, **data: emit(event, box_index=index, **data),
                )
                return_poll = monitor
                if door_safety is not None:
                    validate_return_monitor(task, route, actual20, forward_start, include_point16, opening)
                    door_safety.begin(task, actual20, returning=True)
                    return_poll = door_safety.with_fork_monitor(monitor)
                if person_detection is not None:
                    validate_return_monitor(task, route, actual20, forward_start, include_point16, person_zone)
                    return_poll = person_detection.wrap(return_poll, returning=True)
                return_label = f"2->21->{endpoint_id}" if waypoint21 is not None else f"2->{endpoint_id}"
                if laser is None:
                    return_poll = wrap_return_laser_restore(return_poll, door_zone, laser_exit_m, box=index)
                execute(route, task, "turnaround_return", return_label, on_poll=return_poll)
                if laser is not None:
                    laser.verify(0)
                else:
                    switch_laser_area_if_enabled(ws, 0, reason="退库完成恢复正常行走区域 0", box=index)
                if door_safety is not None:
                    door_safety.end_traversal()
                if not monitor.triggered or not monitor.acknowledged:
                    raise RuntimeError(f"第{index}箱出库未在{lift_node}点附近行驶时确认升叉，停止后续交接")
                checked(confirm_batch_parked, "confirm_parked")
                _wait_fork_with_manual_recovery(ws, return_fork_height, emit, recorder=recorder, box_index=index,
                                               expected_map=batch_map, obstacle_wait=wait_for_owned_obstacle_release)
                emit("return_handoff_ready", box_index=index, target_height=return_fork_height,
                     overlap_observed=monitor.overlap_observed)
            if person_detection is not None:
                person_detection.finish_box()
            return_elapsed = max(0.0, time.monotonic() - _t_ret)
            box_elapsed = max(0.0, time.monotonic() - box_started)
            total_so_far = max(0.0, time.monotonic() - batch_started)
            box_durations.append((index, box_elapsed))
            print(
                f"[耗时] 第{index}箱完成：{box_elapsed:.2f} 秒"
                f"（取货 {pickup_elapsed:.2f}s｜重载调头 {loaded_turn_elapsed:.2f}s"
                f"｜进库放货 {forward_elapsed:.2f}s｜退库 {return_elapsed:.2f}s）"
                f"｜六箱累计 {total_so_far:.2f} 秒",
                flush=True,
            )
            results.append(actual20)
            if recorder is not None:
                recorder.finish_box(index, actual=actual20)
        if box_durations:
            total_elapsed = max(0.0, time.monotonic() - batch_started)
            avg_box = total_elapsed / len(box_durations)
            pph = (3600.0 / avg_box) if avg_box > 0 else 0.0
            detail = " / ".join(f"{i}箱{d:.1f}s" for i, d in box_durations)
            print(
                f"[耗时汇总] 六箱总耗时：{total_elapsed:.2f} 秒｜单箱均耗：{avg_box:.2f} 秒"
                f"（折合 {pph:.1f} 箱/小时）｜各箱：{detail}",
                flush=True,
            )
        if safety is not None:
            safety.finish()
        if recorder is not None:
            recorder.finish_total()
        return results
    except Exception as exc:
        # Unknown phase is not safe to retry. Request a stop without clearing
        # the original controller task; remain in the terminal until exit.
        try:
            from ..table_api import send_emergency_stop
            send_emergency_stop(ws, timeout=2.0)
        except Exception as stop_error:
            print('[stop request failed] '+str(stop_error), flush=True)
        if safety is not None:
            try: safety.abort(exc)
            except Exception as cleanup_error: print("[loading safety abort]", cleanup_error, flush=True)
        if recorder is not None:
            recorder.record_event('manual_recovery_unknown', box_index=index,
                                  phase='six_box', message=str(exc))
        if person_detection is not None:
            _cleanup_person_detection(person_detection)
            person_detection = None
        if terminal.active() and recorder is not None:
            print(f"[故障暂停] 第{index}箱｜详细日志：{recorder.json_path}", flush=True)
        _hold_unknown_recovery(exc)
    except ExternalPickupCancelled:
        if safety is not None and not safety.closed:
            try:
                safety.cancel_external_pickup()
            except Exception as cleanup_error:
                print(f'[外部取货退出] 空闲会话释放回执未确认：{cleanup_error}', flush=True)
        raise
    except RecoveryCancelled as exc:
        if safety is not None and not safety.closed:
            try:
                if safety.task is None and safety.phase == 'off':
                    safety.finish()
                else:
                    safety.abort(exc)
            except Exception as cleanup_error:
                print('[退出] 检测会话清理未确认：'+str(cleanup_error), flush=True)
        if person_detection is not None:
            _cleanup_person_detection(person_detection)
            person_detection = None
        raise
    except BaseException as exc:
        try:
            fork_motion.stop_failed_motion(ws, emit)
        except BaseException as stop_error:
            print('[stop confirmation failed] '+str(stop_error), flush=True)
        if safety is not None:
            try: safety.abort(exc)
            except Exception as cleanup_error: print('[loading safety abort]', cleanup_error, flush=True)
        if person_detection is not None:
            _cleanup_person_detection(person_detection)
            person_detection = None
        raise
    finally:
        if person_detection is not None:
            person_detection.close()


def _cleanup_person_detection(detector):
    try:
        detector.abort()
    except Exception as exc:
        print(f'[视觉行人检测] 异常退出，未能完成停止清理: {exc}', flush=True)
        if detector.recorder is not None:
            detector.recorder.record_event('person_detection_cleanup_failed', phase='loading_safety',
                                           box_index=detector.box, message=str(exc))
    finally:
        detector.close()


def run(ws, tasks: Iterable, *, start_pose, timeout=ROUTE_TIMEOUT, recorder=None,
        carriage_yaw=None, local_navigation=False, dynamic_batch=False,
        confirmation_mode=None, placement_prepared=False, map_context=None, return_goals=None, loading_safety=None, first_handoff_pose=None, exit_section_yaw=None, door_zone=None, start_box=1, start_stage='pickup'):
    """执行完整六箱流程；placement_prepared保留扫描阶段已生成的点位。"""
    from .. import workflow

    mode = str(confirmation_mode or CONFIG.get("point_4_confirmation_mode", "manual"))
    if not local_navigation and not dynamic_batch:
        if mode not in ("handshake_turnaround", "manual_turnaround"):
            raise ValueError("正式六箱请使用handshake_turnaround/manual_turnaround；camera_turnaround已移除")
        from ..core.six_box import six_box_batch_guard
        with six_box_batch_guard():
            runner = _run_global_turnaround
            return runner(
                ws, tasks, start_pose=start_pose, timeout=timeout, recorder=recorder,
                carriage_yaw=carriage_yaw, mode=mode, placement_prepared=placement_prepared,
                map_context=map_context, return_goals=return_goals,
                **({'first_handoff_pose':first_handoff_pose} if first_handoff_pose is not None else {}),
                **({'exit_section_yaw':exit_section_yaw} if exit_section_yaw is not None else {}),
                **({'loading_safety':loading_safety} if loading_safety is not None else {}),
                **({'door_zone':door_zone} if door_zone is not None else {}),
                **({'start_box':start_box} if type(start_box) is not int or start_box != 1 else {}),
                **({'start_stage':start_stage} if start_stage != 'pickup' else {}),
            )
    if mode in ("manual", "fixed"):
        mode = "manual_turnaround"
    elif mode == "camera":
        mode = "camera_turnaround"
    if mode not in ("camera_turnaround", "manual_turnaround"):
        raise ValueError("50点掉头流程仅支持 camera_turnaround/manual_turnaround")
    camera = mode == "camera_turnaround"
    node_speed_profiles = {
        "turnaround_forward": "loading_route2",
        "turnaround_return": "return",
        "turnaround_final_return": "final_return",
    }
    # 在本流程任何路线/握手之前校验，包含confirmation_mode临时指定相机的情况。
    node_speeds = {
        phase: get_node_speed(profile)
        for phase, profile in node_speed_profiles.items()
    } if camera else {}

    def _execute_route(*args, **kwargs):
        phase = kwargs.get("phase")
        if camera and phase in node_speeds:
            speed = node_speeds[phase]
            kwargs["node_speed"] = speed
            detail = (
                "未配置，不写2F0" if speed is None else
                f"{speed:g}m/s，每个节点251提交前写2F0"
            )
            print(f"相机节点速度 {node_speed_profiles[phase]}：{detail}", flush=True)
        return workflow._execute_route(*args, **kwargs)

    tasks = list(tasks)
    if not tasks:
        return []
    if not placement_prepared:
        tasks = build_turnaround_tasks(tasks, carriage_yaw=carriage_yaw)
    if local_navigation and len(tasks) != 6:
        raise ValueError("车厢局部定位需要完整六箱任务")
    start = _pose(start_pose)
    wait_mode = str(CONFIG.get("turnaround_wait_mode", "no_radar")).strip().lower()
    if wait_mode not in ("radar", "no_radar"):
        raise ValueError("turnaround_wait_mode必须为 'radar' 或 'no_radar'")
    print(
        "六箱路线等待策略：%s；%s"
        % (
            wait_mode,
            "不调用2D边线停车检测，仅使用0x211/0x212/10020"
            if wait_mode == "no_radar"
            else "保留任务配置的2D边线停车检测",
        ),
        flush=True,
    )

    def _route_wait_args(task):
        """Return the wait policy for this new six-box route.

        ``no_radar`` deliberately bypasses the legacy 2D edge-line branch;
        controller route completion and 0x212/10020 deviation checks remain
        active in both modes.
        """
        if wait_mode == "no_radar":
            return "no_radar", False, False
        return "radar", bool(task.wait_left_flag), bool(task.wait_right_flag)
    results = []
    current_at_50 = start
    pair_enabled = _paired_spacing_enabled(camera)
    pair_predecessors = _paired_predecessors() if pair_enabled else {}
    pair_successors = {
        predecessor: successor
        for successor, predecessor in pair_predecessors.items()
    }
    pending_pair_residuals = {}

    # 两种新流程都停在扫描结束位置，不经过POINT_50，也不原地旋转。
    # camera由同门握手，manual由终端回车确认；当前实时位姿直接作为动态点2。
    if camera:
        print(
            "扫描完成，首箱不经过50点；将在当前扫描位置发布并等待同门ok。",
            flush=True,
        )
    else:
        print(
            "扫描完成，首箱停在当前位置，不经过50点、不原地旋转，等待人工确认。",
            flush=True,
        )
    current_at_50 = start

    for index, task in enumerate(tasks[:6], start=1):
        compensation_payload = None
        compensation_info = {
            "raw_lateral_error_m": 0.0,
            "requested_right_offset_m": 0.0,
            "applied_right_offset_m": 0.0,
            "raw_m": 0.0,
            "applied_m": 0.0,
            "clamped": False,
        }
        paired_spacing_info = None
        predecessor_index = pair_predecessors.get(index)
        if predecessor_index is not None:
            residual_info = pending_pair_residuals.pop(index, None)
            if residual_info is None:
                print(
                    f"[同排间距补偿] 第{predecessor_index}箱残差不可用，"
                    f"第{index}箱保持原理论中心点。",
                    flush=True,
                )
            else:
                task, paired_spacing_info = apply_paired_spacing_compensation(
                    task,
                    tasks[predecessor_index - 1],
                    residual_info,
                    carriage_yaw=carriage_yaw,
                )
                _print_paired_spacing_summary(paired_spacing_info)
        if recorder is not None:
            recorder.record_box_plan(
                index, (index - 1) // 2 + 1, _point_50(), task,
            )
            recorder.start_box(index)

        if index == 1:
            if camera:
                # 首箱停留在扫描结束位置，不经过50；同门确认后直接掉头。
                compensation_payload = _wait_camera_ok(index, log_prefix="首箱扫描结束握手")
            else:
                _manual_confirm(index, "扫描结束已停在当前点，同门取箱完成后")
            if compensation_payload is not None:
                task, compensation_info = apply_pickup_lateral_compensation(
                    task,
                    compensation_payload["map_y_error_m"],
                    carriage_yaw=carriage_yaw,
                    map_x_error_m=compensation_payload["map_x_error_m"],
                    visual_lateral_error_m=compensation_payload["lateral_error_m"],
                )
        else:
            print(
                f"[返回2点握手] 第{index - 1}箱已返回动态点2，准备第{index}箱",
                flush=True,
            )
            if camera:
                compensation_payload = _wait_camera_ok(index, log_prefix="返回握手")
            else:
                _manual_confirm(index, "返回动态2点后，师兄取下一箱并回到2点")
            if compensation_payload is not None:
                task, compensation_info = apply_pickup_lateral_compensation(
                    task,
                    compensation_payload["map_y_error_m"],
                    carriage_yaw=carriage_yaw,
                    map_x_error_m=compensation_payload["map_x_error_m"],
                    visual_lateral_error_m=compensation_payload["lateral_error_m"],
                )

        if camera:
            _print_pickup_compensation_summary(
                index, compensation_payload, compensation_info,
            )
            if compensation_payload is not None and _debug_logging_enabled():
                print(
                    "第%d箱取货位姿：planned=%s，actual=%s；补偿前4点=%s；补偿后4点=%s"
                    % (
                        index,
                        compensation_payload.get("planned_pickup_pose"),
                        compensation_payload.get("actual_pickup_pose"),
                        compensation_info.get("before"),
                        compensation_info.get("after"),
                    ),
                    flush=True,
                )
        # 当前实时位姿作为动态节点2->16的起点；读取失败时使用最近一次位姿。
        forward_start_context = (
            "第1箱扫描结束动态起点"
            if index == 1 else f"第{index}箱返回动态点2起点"
        )
        forward_start = _read_actual_pose(
            workflow, ws, forward_start_context,
            fallback=current_at_50,
        )
        print(
            f"[动态点2] 第{index}箱进库起点实时位姿：{_format_pose_rad(forward_start)}",
            flush=True,
        )
        if local_navigation:
            from .carriage_local import execute_local_box

            actual20 = execute_local_box(
                ws, task, first_point20=tasks[0].point_20,
                carriage_yaw=float(carriage_yaw), forward_start=forward_start,
                timeout=timeout, recorder=recorder,
            )
            successor_index = pair_successors.get(index)
            if successor_index is not None:
                residual_info = calculate_paired_box_residual(
                    task, actual20, compensation_info,
                    successor_box_index=successor_index,
                    carriage_yaw=carriage_yaw,
                )
                pending_pair_residuals[successor_index] = residual_info
                if recorder is not None:
                    recorder.record_event(
                        "paired_box_residual_estimated", box_index=index,
                        phase="carriage_local", successor_box_index=successor_index,
                        residual=residual_info,
                    )
            # execute_local_box has stopped and closed 1202 before this read.
            global_exit = _read_actual_pose(
                workflow, ws, f"第{index}箱局部退出后全局位姿"
            )
            results.append(actual20)
            if index == 6 and not dynamic_batch:
                if camera:
                    set_camera_final_return_parameters(ws)
                else:
                    set_fixed_final_return_parameters(ws)
                final_route = build_final_return_route(global_exit, start, carriage_yaw=carriage_yaw)
                route_wait_mode, route_left_flag, route_right_flag = _route_wait_args(task)
                _execute_route(
                    ws, final_route, timeout, route_wait_mode,
                    route_left_flag, route_right_flag,
                    box_index=index, phase="turnaround_final_return",
                    route_name="车厢入口->节点57", recorder=recorder,
                )
            current_at_50 = global_exit
            if recorder is not None:
                recorder.finish_box(index, actual=actual20)
            continue
        # 当前点2->16->17->18->20 使用 fixed 配置中的 loading_route2 完整参数组。
        # 该函数会一次写入 0x220/0x224/0x600/0x604/0x608 及各级减速参数。
        set_fixed_loading_route2_parameters(ws)
        forward_route = build_forward_route(task, forward_start)
        forward_expected = {
            2: forward_start,
            16: task.point_16,
            17: task.point_17,
            18: task.point_18,
            20: task.point_20,
        }
        forward_node_ids = [2, 16, 17, 18, 20]
        verified_forward = _assert_route_points(
            forward_route, forward_expected,
            f"第{index}箱进库路线",
        )
        _print_verified_route_points(
            index, "进库", verified_forward, forward_node_ids
        )
        if camera and recorder is not None:
            encoded_points = {
                f"POINT_{node_id}": list(pose)
                for node_id, pose, _route_type, _point_type in verified_forward
                if node_id in (16, 17, 18, 20)
            }
            recorder.record_event(
                "pickup_lateral_compensation",
                box_index=index,
                phase="turnaround_forward",
                planned=(
                    None if compensation_payload is None
                    else compensation_payload.get("planned_pickup_pose")
                ),
                actual=(
                    None if compensation_payload is None
                    else compensation_payload.get("actual_pickup_pose")
                ),
                applied=compensation_info,
                before_points=compensation_info.get("before"),
                after_points=compensation_info.get("after"),
                paired_spacing=paired_spacing_info,
                encoded_table_points=encoded_points,
                message=(
                    "当前箱四个箱内点已补偿并确认TABLE编码一致；"
                    + "同排后一箱仅继承放货后的最终残差"
                    if compensation_payload is not None else
                    "当前箱按0补偿继续，TABLE编码已校验"
                ),
            )
            if paired_spacing_info is not None:
                recorder.record_event(
                    "paired_box_spacing_compensation",
                    box_index=index,
                    phase="turnaround_forward",
                    predecessor_box_index=predecessor_index,
                    inherited=paired_spacing_info,
                    own_pickup_compensation=compensation_info,
                    encoded_table_points=encoded_points,
                    message=(
                        "已先继承同排前箱最终残差，再应用本箱视觉补偿，"
                        "TABLE编码一致"
                    ),
                )
        if _debug_logging_enabled():
            print_route_preview(
                f"第{index}箱 当前点2->16->17->18->20", forward_route
            )
        route_wait_mode, route_left_flag, route_right_flag = _route_wait_args(task)
        _execute_route(
            ws, forward_route, timeout,
            route_wait_mode, route_left_flag, route_right_flag,
            box_index=index, phase="turnaround_forward",
            route_name="当前点2->16->17->18->20", recorder=recorder,
        )
        print(f"第{index}箱已到达POINT_20，开始降叉至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
        set_fork_height(ws, FORK_DOWN_HEIGHT)
        print(f"第{index}箱降叉至{FORK_DOWN_HEIGHT:.3f} m指令已发送", flush=True)
        wait_for_fork(ws, 10, FORK_DOWN_HEIGHT)
        print(f"第{index}箱货叉已降至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
        actual20 = _read_actual_pose(workflow, ws, f"第{index}箱降叉后POINT_20")

        successor_index = pair_successors.get(index)
        if successor_index is not None:
            residual_info = calculate_paired_box_residual(
                task,
                actual20,
                compensation_info,
                successor_box_index=successor_index,
                carriage_yaw=carriage_yaw,
            )
            pending_pair_residuals[successor_index] = residual_info
            print(
                "[同排间距估算] 第%d箱最终残差=%+.1f mm（视觉=%+.1f mm，"
                "停车=%+.1f mm），第%d箱最多继承%+.1f mm"
                % (
                    index,
                    residual_info["total_residual_m"] * 1000.0,
                    residual_info["visual_residual_m"] * 1000.0,
                    residual_info["point20_arrival_error_m"] * 1000.0,
                    successor_index,
                    residual_info["inherited_offset_m"] * 1000.0,
                ),
                flush=True,
            )
            if recorder is not None:
                recorder.record_event(
                    "paired_box_residual_estimated",
                    box_index=index,
                    phase="turnaround_forward",
                    successor_box_index=successor_index,
                    residual=residual_info,
                    message="前箱最终横向残差已估算，等待同排后一箱继承",
                )

        if index == 6 and not dynamic_batch:
            if camera:
                set_camera_final_return_parameters(ws)
            else:
                set_fixed_final_return_parameters(ws)
            final_return_route = build_final_return_route(actual20, start, carriage_yaw=carriage_yaw)
            print("第6箱开始执行20->57", flush=True)
            route_wait_mode, route_left_flag, route_right_flag = _route_wait_args(task)
            _execute_route(
                ws, final_return_route, timeout, route_wait_mode,
                route_left_flag, route_right_flag,
                box_index=index, phase="turnaround_final_return",
                route_name="POINT_20实际位姿->扫描截面(57)", recorder=recorder,
            )
            results.append(actual20)
            if recorder is not None:
                recorder.finish_box(index, actual=actual20)
            break

        # 20->18->17->16->2 使用 fixed 配置中的 return 完整参数组；
        # 末节点2就是本箱进库时的动态起点，保持掉头后的原始姿态。
        set_fixed_return_parameters(ws)
        return_route = build_return_route(task, actual20, forward_start)
        return_expected = {
            20: actual20,
            18: task.point_18,
            17: task.point_17,
            16: task.point_16,
        }
        return_node_ids = [20, 18, 17, 16, 2]
        verified_return = _assert_route_points(
            return_route, return_expected,
            f"第{index}箱返回路线",
        )
        _print_verified_route_points(
            index, "返回", verified_return, return_node_ids
        )
        if _debug_logging_enabled():
            print_route_preview(
                f"第{index}箱 20->18->17->16->2", return_route
            )
        route_wait_mode, route_left_flag, route_right_flag = _route_wait_args(task)
        _execute_route(
            ws, return_route, timeout,
            route_wait_mode, route_left_flag, route_right_flag,
            box_index=index, phase="turnaround_return",
            route_name="20->18->17->16->2", recorder=recorder,
        )
        current_at_50 = _read_actual_pose(
            workflow, ws, f"第{index}箱返回动态2点后", fallback=forward_start,
        )
        results.append(actual20)
        if recorder is not None:
            recorder.finish_box(index, actual=actual20)

    if recorder is not None:
        recorder.finish_total()
    return results


__all__ = [
    "POINT_50", "reverse_yaw",
    "build_turnaround_task", "build_turnaround_tasks",
    "build_scan_to_50_route", "build_forward_route", "build_return_route",
    "build_final_return_route", "prepare_placement_tasks", "print_route_preview",
    "print_turnaround_simulation", "run",
]
