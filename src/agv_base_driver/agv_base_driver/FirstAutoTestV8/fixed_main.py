"""新版车厢扫描 + 独立定点六箱流程入口。

该入口不改变 ``main.py`` 的正式原地掉头流程，也不读取正式流程的
``point_4_confirmation_mode``。它复用新版扫描、箱内点位生成、TABLE通信、
路线等待和货叉控制，但取货路线使用独立配置的23/24前置点。
"""

import argparse
import math
import sys
import time
from dataclasses import replace

import websocket

from . import runtime
from .core.carriage_axis import planning_yaw
from . import dynamic_roi_telemetry as roi_telemetry
from .config import CONFIG, TABLE_TIMEOUT
from .fixed_config import (
    FINAL_RETURN_NODE_ID,
    FORK_HEIGHT_TOLERANCE,
    FORK_INITIAL_HEIGHT,
    FORK_PICKUP_HEIGHT,
    FORK_UNLOAD_HEIGHT,
    MOTION_PARAMETER_READBACK_TIMEOUT,
    MOTION_PARAMETER_READBACK_TOLERANCE,
    POINT_5,
    POINT20_BASE,
    PLACEMENT_OFFSETS_FOLLOW_YAW,
    PLACEMENT_FIXED_AXIS_YAW,
    ROUTE_LINE_CURVE,
    ROUTE_PARAMETERS,
    ROUTE_STRAIGHT,
    ROUTE_TIMEOUT_SECONDS,
    ROUTE_ARRIVAL_POSITION_TOLERANCE_M,
    ROUTE_ARRIVAL_YAW_TOLERANCE_RAD,
    ROUTE_ARRIVAL_TIMEOUT_SECONDS,
    ROUTE_ARRIVAL_SAMPLE_INTERVAL_SECONDS,
    ROUTE_ARRIVAL_STABLE_SAMPLES,
    ENFORCE_ROUTE_ARRIVAL_POSITION,
    USE_PLACEMENT_ANCHOR_CORRECTION,
    pickup_approach_node,
    pickup_node,
    validate as validate_fixed_config,
)
from .main import scan_carriage
from .recording import RunRecorder
from .route_control import (
    diagnose_route_status,
    set_route_diagnostic_context,
    start_route,
    wait_until_route_idle,
    wait_until_stopped2,
)
from .control.motion import get_motion_profile
from .control.route_builder import add_node_speed, decode_route_writes
from .route_control import build_route
from .table_api import (
    read_car_pose_from_ws,
    read_float_from_table,
    read_table_u8,
    read_fork_height,
    set_fork_height,
    wait_for_fork,
    wait_for_emergency_release,
    write_table_float,
)
from .workflow import (
    _pose_tuple,
    build_box_tasks,
)
from .workflows.turnaround import (
    apply_paired_spacing_compensation,
    build_turnaround_tasks,
    calculate_paired_box_residual,
)


def _format_pose(point):
    return (
        f"({float(point[0]):.4f}, {float(point[1]):.4f}, "
        f"{float(point[2]):.6f})"
    )


def _route_rows(route_writes):
    return [(node.node_id, node.pose.as_tuple(), node.route_type, node.point_type, node.fork_height)
            for node in decode_route_writes(route_writes)]


def _print_route(route_name, route_writes):
    rows = _route_rows(route_writes)
    print(f"定点路线 {route_name}：" + "->".join(str(row[0]) for row in rows))
    for index, (node_id, pose, route_type, point_type, fork_height) in enumerate(rows):
        if index + 1 < len(rows):
            direction = "直线" if route_type == ROUTE_STRAIGHT else "直线+圆弧"
            suffix = f"到{rows[index + 1][0]}：{direction}"
        else:
            suffix = "终点"
        print(
            f"  node={node_id}, {_format_pose(pose)}, "
            f"route_type={route_type}, point_type={point_type}, "
            f"fork_height={fork_height:.3f}m, {suffix}"
        )


def _profile(ws, name):
    started = time.monotonic()
    readback = {}

    def verify_parameter(address, value):
        wait_for_emergency_release(ws)
        actual = read_float_from_table(
            ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
        )
        if not math.isfinite(actual) or not math.isclose(
            actual, value, rel_tol=0.0, abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
        ):
            raise RuntimeError(
                f"定点运动参数{name} 0x{address}回读不一致："
                f"写入={value:g}，回读={actual:g}"
            )
        readback[address] = actual

    profile = get_motion_profile(name, config={"fixed_route_parameters": ROUTE_PARAMETERS})
    requested = profile.as_table_values()
    if not all(math.isfinite(value) and value >= 0 for value in requested.values()):
        raise ValueError(f"定点运动参数{name}必须为有限非负数")
    for address, value in requested.items():
        wait_for_emergency_release(ws)
        write_table_float(ws, address, value)
    for address, value in requested.items():
        verify_parameter(address, value)
    full_readback = dict(readback)
    wait_for_emergency_release(ws)
    write_table_float(ws, "220", requested["220"])
    verify_parameter("220", requested["220"])
    return {
        "requested": requested,
        "readback": readback,
        "full_write_order": list(requested),
        "full_readback": full_readback,
        "speed_refresh": {
            "address": "220", "requested": requested["220"],
            "readback": readback["220"],
        },
        "write_order": list(requested) + ["220"],
        "preparation_duration_s": max(0.0, time.monotonic() - started),
    }


def _verify_route_arrival(ws, target, route_name):
    target = tuple(float(value) for value in target)
    if not all(math.isfinite(value) for value in target):
        raise ValueError(f"{route_name}目标位姿包含非有限值")
    if not ENFORCE_ROUTE_ARRIVAL_POSITION:
        actual = _current_pose(ws, f"{route_name}到点记录")
        if not all(math.isfinite(value) for value in actual):
            raise RuntimeError(f"{route_name}实际位姿包含非有限值")
        xy_error = math.hypot(actual[0] - target[0], actual[1] - target[1])
        yaw_error = abs(math.atan2(
            math.sin(actual[2] - target[2]), math.cos(actual[2] - target[2]),
        ))
        print(
            f"{route_name}到点位姿记录（不做误差阻断）："
            f"目标={_format_pose(target)}，实际={_format_pose(actual)}，"
            f"位置误差={xy_error:.3f}m，yaw误差={yaw_error:.6f}rad"
        )
        return {
            "target_pose": target, "actual_pose": actual,
            "position_error_m": xy_error, "yaw_error_rad": yaw_error,
            "position_verification": "diagnostic_only",
        }
    deadline = time.monotonic() + ROUTE_ARRIVAL_TIMEOUT_SECONDS
    stable_samples = 0
    actual = None
    xy_error = yaw_error = float("inf")
    while time.monotonic() < deadline:
        _, paused_seconds = wait_for_emergency_release(ws)
        deadline += paused_seconds
        if paused_seconds > 0.0:
            stable_samples = 0
        actual = _current_pose(ws, f"{route_name}到点校验")
        if not all(math.isfinite(value) for value in actual):
            raise RuntimeError(f"{route_name}实际位姿包含非有限值")
        xy_error = math.hypot(actual[0] - target[0], actual[1] - target[1])
        yaw_error = abs(math.atan2(
            math.sin(actual[2] - target[2]), math.cos(actual[2] - target[2]),
        ))
        motion_state = read_table_u8(ws, "211")
        _, paused_seconds = wait_for_emergency_release(ws)
        deadline += paused_seconds
        if (paused_seconds == 0.0 and motion_state == 0
                and xy_error <= ROUTE_ARRIVAL_POSITION_TOLERANCE_M
                and yaw_error <= ROUTE_ARRIVAL_YAW_TOLERANCE_RAD):
            stable_samples += 1
        else:
            stable_samples = 0
        if stable_samples >= ROUTE_ARRIVAL_STABLE_SAMPLES:
            print(
                f"{route_name}到点核对：目标={_format_pose(target)}，"
                f"实际={_format_pose(actual)}，位置误差={xy_error:.3f}m，"
                f"yaw误差={yaw_error:.6f}rad"
            )
            return {
                "target_pose": target, "actual_pose": actual,
                "position_error_m": xy_error, "yaw_error_rad": yaw_error,
                "stable_samples": stable_samples,
            }
        time.sleep(ROUTE_ARRIVAL_SAMPLE_INTERVAL_SECONDS)
    raise RuntimeError(
        f"{route_name}停车后到点校验失败：目标={_format_pose(target)}，"
        f"实际={_format_pose(actual) if actual is not None else '未读取'}，"
        f"位置误差={xy_error:.3f}m（允许{ROUTE_ARRIVAL_POSITION_TOLERANCE_M:.3f}m），"
        f"yaw误差={yaw_error:.6f}rad（允许{ROUTE_ARRIVAL_YAW_TOLERANCE_RAD:.6f}rad）；"
        "未确认到达，不执行后续货叉和路线动作"
    )


def _print_placement_compensation(info):
    print(
        f"[同排放货补偿] 第{info['predecessor_box_index']}箱 -> "
        f"第{info['successor_box_index']}箱\n"
        f"  前箱停车横向残差：{info['point20_arrival_error_m'] * 1000:+.1f} mm\n"
        f"  后箱实际继承：{info['inherited_offset_m'] * 1000:+.1f} mm"
        + (f"（已按±{info['max_abs_inherited_offset_m'] * 1000:.1f} mm限幅）"
           if info['clamped'] else "（未限幅）")
        + f"\n  地图位移：dx={info['map_offset_m'][0] * 1000:+.1f} mm，"
        f"dy={info['map_offset_m'][1] * 1000:+.1f} mm\n"
        "  当前箱16/17/18/20已更新"
    )


def _execute_fixed_route(
    ws,
    route_writes,
    *,
    box_index,
    phase,
    route_name,
    profile_name,
    task,
    timeout,
    recorder,
):
    """写参数、下发并等待一条独立定点路线。"""
    node_speed = ROUTE_PARAMETERS[profile_name].get("节点速度")
    if node_speed is not None:
        route_writes = add_node_speed(route_writes, node_speed)
    if phase == "fixed_loading_route2":
        roi_telemetry.loading_route(route_writes, box_index)
    _print_route(route_name, route_writes)
    node_speed_description = (
        f"每节点2F0请求={node_speed:g}m/s（各节点251前写入）"
        if node_speed is not None else "未配置节点速度，本次不向节点写入2F0"
    )
    print(f"定点速度 {profile_name}：220上限={ROUTE_PARAMETERS[profile_name]['最大速度']:g}m/s，"
          f"{node_speed_description}。")
    started = time.monotonic()
    set_route_diagnostic_context(
        route_name=route_name,
        phase=phase,
        route_writes=route_writes,
    )
    route_nodes = [row[0] for row in _route_rows(route_writes)]
    route_points = [
        {
            "node_id": row[0],
            "pose": list(row[1]),
            "route_type": row[2],
            "point_type": row[3],
            "node_speed_m_s": node_speed,
        }
        for row in _route_rows(route_writes)
    ]
    parameter_verification = None
    try:
        wait_until_route_idle(ws, pause_on_emergency=True)
        parameter_verification = _profile(ws, profile_name)
        if recorder is not None:
            recorder.record_event(
                "motion_parameters_verified", box_index=box_index, phase=phase,
                parameter_profile=profile_name,
                parameter_verification=parameter_verification,
                node_speed_m_s=node_speed,
            )
        start_route(ws, route_writes, pause_on_emergency=True, use_table_state=True)
        wait_until_stopped2(ws, timeout, pause_on_emergency=True, route_started=True)
        actual = _current_pose(ws, f"第{box_index}箱{route_name}完成后")
        if route_points[-1]["node_id"] == 5:
            arrival = {
                "target_pose": tuple(route_points[-1]["pose"]),
                "actual_pose": actual,
                "position_verification": "transition_point_not_required",
            }
            print(
                f"{route_name}已停车，节点5作为过渡点不做精确位置判定；"
                f"下一条路线从实际位姿{_format_pose(actual)}开始。"
            )
        else:
            arrival = _verify_route_arrival(ws, route_points[-1]["pose"], route_name)
            actual = arrival["actual_pose"]
        if recorder is not None:
            recorder.record_event(
                "route_completed",
                box_index=box_index,
                phase=phase,
                route_nodes=route_nodes,
                parameter_profile=profile_name,
                parameters=dict(ROUTE_PARAMETERS[profile_name]),
                parameter_verification=parameter_verification,
                node_speed_m_s=node_speed,
                route_points=route_points,
                actual_pose=actual,
                arrival_verification=arrival,
                duration_s=max(0.0, time.monotonic() - started),
            )
        return actual
    except BaseException as exc:
        try:
            diagnose_route_status(ws, reason=f"{route_name}执行异常", force=True)
        except Exception as diagnostic_exc:
            print(f"路线诊断失败：{diagnostic_exc}")
        if recorder is not None:
            recorder.record_event(
                "route_failed",
                box_index=box_index,
                phase=phase,
                route_nodes=route_nodes,
                status="interrupted" if isinstance(exc, KeyboardInterrupt) else "failed",
                message=str(exc),
                parameter_profile=profile_name,
                parameters=dict(ROUTE_PARAMETERS[profile_name]),
                parameter_verification=parameter_verification,
                node_speed_m_s=node_speed,
                route_points=route_points,
                duration_s=max(0.0, time.monotonic() - started),
            )
        raise


def _current_pose(ws, context):
    return _pose_tuple(read_car_pose_from_ws(ws, context=context))


def _raise_fork(ws, box_index):
    wait_for_emergency_release(ws)
    print(
        f"第{box_index}箱取货完成，货叉抬升至{FORK_PICKUP_HEIGHT:.3f}m",
        flush=True,
    )
    set_fork_height(ws, FORK_PICKUP_HEIGHT)
    wait_for_fork(ws, 10, FORK_PICKUP_HEIGHT, pause_on_emergency=True)


def _lower_fork(ws, box_index):
    wait_for_emergency_release(ws)
    print(
        f"第{box_index}箱到达POINT_20，货叉下降至{FORK_UNLOAD_HEIGHT:.3f}m",
        flush=True,
    )
    set_fork_height(ws, FORK_UNLOAD_HEIGHT)
    wait_for_fork(ws, 10, FORK_UNLOAD_HEIGHT, pause_on_emergency=True)


def _ensure_fork_lowered_before_scan(ws):
    """Check the configured fork height before scanning."""
    target = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    wait_for_emergency_release(ws)
    current_height = read_fork_height(ws)
    if abs(current_height - target) <= FORK_HEIGHT_TOLERANCE:
        print(f"货叉已处于定点扫描工作高度：{current_height:.3f}m。")
        return
    print(
        f"扫描前检测到货叉高度为{current_height:.3f}m，"
        f"自动调整至{target:.3f}m。"
    )
    set_fork_height(ws, target)
    wait_for_fork(ws, 10, target, pause_on_emergency=True)
    print("货叉已调整至定点扫描工作高度。")


def _build_pickup_route(
    start_node, start_pose, pickup_node_id, pickup_pose,
    approach_node_id=None, approach_pose=None,
):
    start_route_type = (
        ROUTE_LINE_CURVE if approach_node_id is not None else ROUTE_STRAIGHT
    )
    nodes = [(start_node, start_pose, start_route_type)]
    if approach_node_id is not None:
        if approach_pose is None:
            raise ValueError("取货前置点编号和坐标必须同时提供")
        nodes.append((approach_node_id, approach_pose, ROUTE_STRAIGHT))
    nodes.append((pickup_node_id, pickup_pose, ROUTE_STRAIGHT))
    return build_route(
        nodes,
        fork_height=FORK_INITIAL_HEIGHT,
        verbose=False,
    )


def _build_pickup_return_route(
    pickup_node_id, pickup_pose, approach_node_id, approach_pose,
):
    nodes = [(pickup_node_id, pickup_pose, ROUTE_STRAIGHT)]
    nodes.extend([
        (approach_node_id, approach_pose, ROUTE_LINE_CURVE),
        (5, POINT_5, ROUTE_STRAIGHT),
    ])
    return build_route(
        nodes,
        fork_height=FORK_PICKUP_HEIGHT,
        verbose=False,
    )


def _build_loading_route(task, start_pose=None):
    start = POINT_5 if start_pose is None else tuple(float(value) for value in start_pose)
    return build_route(
        [
            (5, start, ROUTE_LINE_CURVE),
            (16, task.point_16, ROUTE_STRAIGHT),
            (17, task.point_17, ROUTE_STRAIGHT),
            (18, task.point_18, ROUTE_STRAIGHT),
            (20, task.point_20, ROUTE_STRAIGHT),
        ],
        fork_height=FORK_PICKUP_HEIGHT,
        verbose=False,
    )


def _build_return_route(task, actual_point_20):
    return build_route(
        [
            (20, actual_point_20, ROUTE_STRAIGHT),
            (18, task.point_18, ROUTE_STRAIGHT),
            (17, task.point_17, ROUTE_STRAIGHT),
            (16, task.point_16, ROUTE_LINE_CURVE),
            (5, POINT_5, ROUTE_STRAIGHT),
        ],
        fork_height=FORK_UNLOAD_HEIGHT,
        verbose=False,
    )


def _build_final_return_route(actual_point_20, scan_pose, *, carriage_yaw=None):
    """沿车厢纵轴退出到扫描起点所在截面。"""
    actual = tuple(float(value) for value in actual_point_20)
    start = tuple(float(value) for value in scan_pose)
    yaw = float(CONFIG.get("CarriageAngle", 0.0) if carriage_yaw is None else carriage_yaw)
    ux, uy = math.cos(yaw), math.sin(yaw)
    distance = (start[0] - actual[0]) * ux + (start[1] - actual[1]) * uy
    return build_route(
        [
            (20, actual, ROUTE_STRAIGHT),
            (
                FINAL_RETURN_NODE_ID,
                (actual[0] + distance * ux, actual[1] + distance * uy, actual[2]),
                ROUTE_STRAIGHT,
            ),
        ],
        fork_height=FORK_UNLOAD_HEIGHT,
        verbose=False,
    )


def _dry_run():
    validate_fixed_config()
    print("========== 独立定点流程干运行 ==========")
    print("第1箱：2->9；9->24->5；5->16->17->18->20；20->18->17->16->5")
    for box_index in range(2, 7):
        node_id, _ = pickup_node(box_index)
        approach_node_id, _ = pickup_approach_node(box_index)
        print(
            f"第{box_index}箱："
            f"5->{approach_node_id}->{node_id}；"
            f"{node_id}->{approach_node_id}->5；"
            "5->16->17->18->20"
            + (
                "；20->18->17->16->5" if box_index < 6
                else f"；20->{FINAL_RETURN_NODE_ID}(起点X，当前y/yaw)"
            )
        )
    base_key = "point20_base_algorithm2" if CONFIG.get("六箱定位算法", 1) == 2 else "point20_base"
    print(f"第1箱POINT_20扫描偏移：{CONFIG[base_key]}")
    pair_config = CONFIG.get("paired_box_spacing_compensation", {}) or {}
    pair_enabled = USE_PLACEMENT_ANCHOR_CORRECTION and bool(pair_config.get("enabled", True))
    print(
        f"同排放货补偿：{'开启' if pair_enabled else '关闭'}；"
        f"配对={pair_config.get('predecessors', {})}，"
        f"最大继承量=±{float(pair_config.get('max_abs_inherited_offset_m', 0.05)):.3f}m。"
    )
    print("第1/3/5箱使用扫描理论点；同排后箱仅继承前箱放货横向残差，不做取货修正。")
    if ENFORCE_ROUTE_ARRIVAL_POSITION:
        print(
            f"到点校验：位置误差≤{ROUTE_ARRIVAL_POSITION_TOLERANCE_M:.3f}m，"
            f"yaw误差≤{ROUTE_ARRIVAL_YAW_TOLERANCE_RAD:.6f}rad，"
            f"连续{ROUTE_ARRIVAL_STABLE_SAMPLES}次停车采样，超限阻断。"
        )
    else:
        print("到点位姿误差：仅记录，不阻断后续货叉和路线动作。")
    for name, values in ROUTE_PARAMETERS.items():
        print(f"运动参数 {name}：{values}")
    print("每组支持10项全局参数及可选的节点速度；全局参数先写并核对，"
          "仅配置节点速度时才在每节点251前写2F0，注释或省略时不写；"
          "实际车速仍受控制器限制。")
    print(f"货叉抬升：{FORK_PICKUP_HEIGHT:.3f}m，放货后高度：{FORK_UNLOAD_HEIGHT:.3f}m")
    print("干运行未连接WebSocket，未扫描、未写TABLE、未下发路线。")


def _build_fixed_placement_tasks(scan_result):
    from .workflows.turnaround import prepare_placement_tasks
    return prepare_placement_tasks(scan_result, confirmation_mode='fixed', diagnostics=runtime.carriage_model_diagnostics)


def run_fixed_workflow(websocket_url, *, timeout=ROUTE_TIMEOUT_SECONDS):
    from .core.six_box import six_box_batch_guard
    from DynamicMapping3D.locking import RunLock
    with six_box_batch_guard(), RunLock(websocket_url):
        return _run_fixed_workflow(websocket_url, timeout=timeout)


def _run_fixed_workflow(websocket_url, *, timeout=ROUTE_TIMEOUT_SECONDS):
    validate_fixed_config()
    from .scan_backend import preflight as scan_backend_preflight
    scan_backend_preflight(CONFIG)
    recorder = RunRecorder()
    ws = None
    try:
        ws = websocket.create_connection(websocket_url, timeout=TABLE_TIMEOUT)
        runtime.websocket_connection = ws
        roi_telemetry.start(websocket_url)
        _ensure_fork_lowered_before_scan(ws)
        scan_result = scan_carriage(ws)
        roi_telemetry.finish_scan()
        if runtime.carriage_model_diagnostics is not None:
            recorder.record_event(
                "carriage_model_fit", phase="scan",
                **runtime.carriage_model_diagnostics,
            )
        print(
            f"扫描完成：车厢长度={scan_result.carriage_length:.3f}m，"
            f"宽度={scan_result.carriage_width:.3f}m，"
            f"车厢yaw={math.degrees(scan_result.carriage_angle):.3f}°"
        )
        print(f"扫描结束位姿：{_format_pose(scan_result.scan_pose)}")
        tasks = _build_fixed_placement_tasks(scan_result)
        from .main import _print_six_clearances, _print_placement_points
        _print_six_clearances(scan_result, tasks, live=True)
        _print_placement_points(tasks)
        print("摆放偏移方向：实测车厢坐标系")
        print(f"基础POINT_20：{_format_pose(tasks[0].point_20)}")
        if len(tasks) != 6:
            raise RuntimeError(f"期望生成6个箱子任务，实际为{len(tasks)}个")

        input(
            "\n确认路线无人无障碍、现场人员手持急停后按回车开始定点流程；"
            "Ctrl+C取消：\n"
        )
        recorder.start_total()
        pair_config = CONFIG.get("paired_box_spacing_compensation", {}) or {}
        pair_enabled = USE_PLACEMENT_ANCHOR_CORRECTION and bool(pair_config.get("enabled", True))
        pair_predecessors = {
            int(successor): int(predecessor)
            for successor, predecessor in (pair_config.get("predecessors", {}) or {}).items()
        } if pair_enabled else {}
        pair_successors = {
            predecessor: successor for successor, predecessor in pair_predecessors.items()
        }
        pending_pair_residuals = {}
        print(f"[同排放货补偿] {'开启' if pair_enabled else '关闭'}；不做取货修正。")

        current_pose = tuple(float(value) for value in scan_result.scan_pose)
        for box_index, planned_task in enumerate(tasks, start=1):
            task = planned_task
            predecessor_index = pair_predecessors.get(box_index)
            if predecessor_index is not None:
                residual_info = pending_pair_residuals.pop(box_index, None)
                if residual_info is None:
                    print(
                        f"[同排放货补偿] 第{predecessor_index}箱残差不可用，"
                        f"第{box_index}箱使用理论点。"
                    )
                else:
                    task, compensation_info = apply_paired_spacing_compensation(
                        planned_task, tasks[predecessor_index - 1], residual_info,
                        carriage_yaw=planning_yaw(scan_result, CONFIG, runtime.carriage_model_diagnostics),
                    )
                    _print_placement_compensation(compensation_info)
                    recorder.record_event(
                        "paired_box_spacing_compensation", box_index=box_index,
                        phase="fixed_planning", predecessor_box_index=predecessor_index,
                        applied=compensation_info,
                        before_points=compensation_info["before"],
                        after_points=compensation_info["after"],
                    )
            roi_telemetry.task(task, box_index)
            node_id, pickup_pose = pickup_node(box_index)
            approach_node_id, approach_pose = pickup_approach_node(box_index)
            recorder.record_box_plan(
                box_index, (box_index - 1) // 2 + 1, POINT_5, task,
                dynamic=(task is not planned_task),
            )
            recorder.start_box(box_index)
            print(f"\n========== 开始第{box_index}箱 ==========")
            print(f"POINT_16：{_format_pose(task.point_16)}")
            print(f"POINT_17：{_format_pose(task.point_17)}")
            print(f"POINT_18：{_format_pose(task.point_18)}")
            print(f"POINT_20：{_format_pose(task.point_20)}")

            if box_index == 1:
                pickup_route = _build_pickup_route(2, current_pose, node_id, pickup_pose)
                pickup_name = "2->9"
            else:
                pickup_route = _build_pickup_route(
                    5, current_pose, node_id, pickup_pose,
                    approach_node_id, approach_pose,
                )
                pickup_name = f"5->{approach_node_id}->{node_id}"
            _execute_fixed_route(
                ws, pickup_route, box_index=box_index, phase="fixed_pickup",
                route_name=pickup_name, profile_name="pickup", task=task,
                timeout=timeout, recorder=recorder,
            )

            _raise_fork(ws, box_index)
            pickup_return = _build_pickup_return_route(
                node_id, pickup_pose, approach_node_id, approach_pose,
            )
            pickup_return_actual = _execute_fixed_route(
                ws, pickup_return, box_index=box_index,
                phase="fixed_loading_route1",
                route_name=f"{node_id}->{approach_node_id}->5",
                profile_name="loading_route1", task=task,
                timeout=timeout, recorder=recorder,
            )

            loading_route = _build_loading_route(task, start_pose=pickup_return_actual)
            loading_actual = _execute_fixed_route(
                ws, loading_route, box_index=box_index,
                phase="fixed_loading_route2",
                route_name="5->16->17->18->20", profile_name="loading_route2",
                task=task, timeout=timeout, recorder=recorder,
            )
            actual_point_20 = loading_actual or _current_pose(
                ws, f"第{box_index}箱进库完成后"
            )
            roi_telemetry.phase("unloading")
            _lower_fork(ws, box_index)
            roi_telemetry.phase("return")
            actual_point_20 = _current_pose(ws, f"第{box_index}箱降叉后")
            recorder.record_event(
                "unload_completed", box_index=box_index, phase="unload",
                planned=task.point_20, actual=actual_point_20,
            )
            successor_index = pair_successors.get(box_index)
            if successor_index is not None:
                residual_info = calculate_paired_box_residual(
                    task, actual_point_20, {}, successor_box_index=successor_index,
                    carriage_yaw=planning_yaw(scan_result, CONFIG, runtime.carriage_model_diagnostics),
                )
                pending_pair_residuals[successor_index] = residual_info
                print(
                    f"[同排放货估算] 第{box_index}箱停车横向残差="
                    f"{residual_info['point20_arrival_error_m'] * 1000:+.1f} mm，"
                    f"第{successor_index}箱将继承"
                    f"{residual_info['inherited_offset_m'] * 1000:+.1f} mm。"
                )
                recorder.record_event(
                    "paired_box_residual_estimated", box_index=box_index,
                    phase="unload", successor_box_index=successor_index,
                    residual=residual_info,
                )

            if box_index < 6:
                return_route = _build_return_route(task, actual_point_20)
                return_actual = _execute_fixed_route(
                    ws, return_route, box_index=box_index,
                    phase="fixed_return", route_name="20->18->17->16->5",
                    profile_name="return", task=task,
                    timeout=timeout, recorder=recorder,
                )
                current_pose = return_actual or _current_pose(
                    ws, f"第{box_index}箱返回节点5后"
                )
            else:
                final_return_route = _build_final_return_route(
                    actual_point_20, scan_result.scan_pose, carriage_yaw=planning_yaw(scan_result, CONFIG, runtime.carriage_model_diagnostics),
                )
                _execute_fixed_route(
                    ws, final_return_route, box_index=box_index,
                    phase="fixed_final_return",
                    route_name=f"20->{FINAL_RETURN_NODE_ID}",
                    profile_name="final_return", task=task,
                    timeout=timeout, recorder=recorder,
                )
                print(
                    f"第6箱完成放货并降叉，已沿直线返回节点"
                    f"{FINAL_RETURN_NODE_ID}的扫描起点X位置。"
                )

            recorder.finish_box(box_index, actual=actual_point_20)

        recorder.finish_total()
        recorder.finish("completed")
        roi_telemetry.close(success=True)
        return True
    except KeyboardInterrupt as exc:
        roi_telemetry.fail(str(exc))
        recorder.finish_total(status="interrupted")
        recorder.record_exception(exc, phase="fixed_main")
        recorder.finish("interrupted")
        raise
    except Exception as exc:
        roi_telemetry.fail(str(exc))
        recorder.finish_total(status="failed")
        recorder.record_exception(exc, phase="fixed_main")
        recorder.finish("failed")
        raise
    finally:
        roi_telemetry.close()
        try:
            report_csv, report_html = recorder.export_route_report()
            print(f"路线参数耗时CSV：{report_csv}")
            print(f"路线参数耗时HTML：{report_html}")
        except Exception as report_exc:
            print(f"警告：路线参数耗时报告生成失败：{report_exc}")
        recorder.close()
        print(f"CSV记录：{recorder.csv_path}")
        print(f"JSON记录：{recorder.json_path}")
        if ws is not None:
            ws.close()
        runtime.websocket_connection = None


def main(argv=None):
    parser = argparse.ArgumentParser(description="FirstAutoTestV8独立定点六箱流程")
    parser.add_argument(
        "websocket_url", nargs="?", default="ws://192.168.31.7:6060"
    )
    parser.add_argument(
        "--dry-run", action="store_true",
        help="只打印定点路线，不连接WebSocket、不扫描、不下发TABLE",
    )
    parser.add_argument(
        "--timeout", type=float, default=ROUTE_TIMEOUT_SECONDS,
        help="单条路线等待超时时间（秒）",
    )
    args = parser.parse_args(sys.argv[1:] if argv is None else argv)
    if args.dry_run:
        _dry_run()
        return
    run_fixed_workflow(args.websocket_url, timeout=args.timeout)


if __name__ == "__main__":
    main()
