"""一次完整的取货、运输、放货和返回流程。"""

from . import dynamic_roi_telemetry as roi_telemetry

import json
import math
import time
from dataclasses import replace
from typing import Iterable

from .config import (
    CONFIG, FIXED_PICKUP_NODE_IDS, FIXED_POINT_4, FIXED_POINT_7,
    FIXED_POINT_13, POINT_4, POINT_5, ROUTE_CURVE, ROUTE_LINE_CURVE,
    ROUTE_STRAIGHT, ROUTE_TIMEOUT, FORK_UP_HEIGHT, FORK_DOWN_HEIGHT,
)
from .route_control import (
    EstopRouteClearedError,
    build_route, drive_to_point_with_right_wall,
    set_AGV_vel, set_loading_motion_parameters, set_motion_parameters,
    set_camera_loading_motion_parameters, set_camera_pickup_motion_parameters,
    set_fixed_approach_parameters, set_fixed_pickup_parameters,
    set_fixed_loading_route1_parameters, set_fixed_loading_route2_parameters,
    set_fixed_return_parameters, set_fixed_finish_parameters,
    set_fixed_final_return_parameters,
    set_camera_approach_parameters, set_camera_pickup_parameters,
    set_camera_pickup_return_parameters, set_camera_loading_route2_parameters,
    set_camera_return_parameters, set_camera_final_return_parameters,
    set_garage_return_parameters,
    set_point4_to_point5_motion_parameters, set_return_motion_parameters,
    diagnose_route_status, print_cached_route_diagnostic,
    set_route_diagnostic_context,
    start_route,
    wait_until_route_idle,
    wait_until_stopped, wait_until_stopped2,
    RouteDeviationError, _error_codes,
)
from .lidar import normalize_angle
from .safety import calc_LR_Distance
from .table_api import (
    clac_Middle_points_with_yaws, get_agv_status, read_car_pose_from_ws, set_fork_height,
    wait_for_fork, read_table_u8,
)
from . import runtime
from .core.camera_protocol import (
    parse_pickup_message as _parse_camera_pickup_message,
    parse_row_message as _parse_camera_row_message,
)
from .core.models import (
    BoxTask as _CoreBoxTask,
    CameraPickupPose as _CoreCameraPickupPose,
    CameraRowSession as _CoreCameraRowSession,
)
from .control.route_builder import add_node_speed
from .core import terminal


# Canonical business objects live in core.models.  These aliases preserve the
# old workflow import surface while preventing a second implementation here.
BoxTask = _CoreBoxTask
CameraPickupPose = _CoreCameraPickupPose
CameraRowSession = _CoreCameraRowSession


def _format_pose(point):
    return "(%.6f, %.6f, %.6f)" % tuple(float(v) for v in point)


def _print_task_correction(before_task, after_task, label):
    """输出任务几何修正前后的坐标及差值。"""
    print(f"{label}：")
    for name, before, after in (
        ("POINT_20", before_task.point_20, after_task.point_20),
        ("POINT_18", before_task.point_18, after_task.point_18),
        ("POINT_17", before_task.point_17, after_task.point_17),
        ("POINT_16", before_task.point_16, after_task.point_16),
    ):
        dx = float(after[0]) - float(before[0])
        dy = float(after[1]) - float(before[1])
        dyaw = normalize_angle(float(after[2]) - float(before[2]))
        print(
            f"  {name}: 修正前={_format_pose(before)}，修正后={_format_pose(after)}，"
            f"dx={dx:.4f}m，dy={dy:.4f}m，距离={math.hypot(dx, dy):.4f}m，"
            f"dyaw={dyaw:.6f}rad/{math.degrees(dyaw):.3f}°"
        )


def _raise_fork_after_pickup(ws, box_index):
    """取货完成后升至带货运输高度。"""
    print(f"第{box_index}箱取货完成，货叉抬升至{FORK_UP_HEIGHT:.3f} m", flush=True)
    set_fork_height(ws, FORK_UP_HEIGHT)
    wait_for_fork(ws, 10, FORK_UP_HEIGHT)


def _lower_fork_after_unload(ws, box_index=None):
    """放货、普通行驶和回库前统一回到4厘米工作高度。"""
    prefix = "货叉" if box_index is None else f"第{box_index}箱货叉"
    print(f"{prefix}下降至{FORK_DOWN_HEIGHT:.3f} m", flush=True)
    set_fork_height(ws, FORK_DOWN_HEIGHT)
    wait_for_fork(ws, 10, FORK_DOWN_HEIGHT)


def _print_camera_route(route_name, route_writes):
    rows = _route_point_rows(route_writes)
    type_names = {0: "直线", 2: "直线+圆弧"}
    print(f"相机路线 {route_name}：{' -> '.join(str(row[0]) for row in rows)}")
    for index, (node_id, point, route_type, _point_type) in enumerate(rows):
        suffix = "终点" if index == len(rows) - 1 else (
            f"-> {rows[index + 1][0]}：{type_names.get(route_type, str(route_type))}"
        )
        print(f"  node={node_id:<2} {_format_pose(point)} {suffix}")


def _route_point_rows(route_writes):
    rows = []
    for offset in range(0, len(route_writes), 7):
        block = route_writes[offset:offset + 7]
        if len(block) < 7:
            continue
        rows.append((int(block[0]["data"][0]),
                     tuple(float(v) for v in block[1]["data"][:3]),
                     int(block[4]["data"][0]), int(block[3]["data"][0])))
    return rows


def _cache_route_nodes(route_writes):
    """将TABLE路线写入转换为可持久化的节点记录。"""
    return [
        {"node": int(node), "pose": [float(v) for v in pose],
         "route_type": int(route_type), "point_type": int(point_type)}
        for node, pose, route_type, point_type in _route_point_rows(route_writes)
    ]


def _nodes_from_cache(value):
    result = []
    for item in value or []:
        if isinstance(item, dict):
            result.append((int(item["node"]), tuple(float(v) for v in item["pose"]),
                           int(item.get("route_type", ROUTE_STRAIGHT))))
        else:
            # 兼容早期简单的[node, x, y, yaw, type]记录
            result.append((int(item[0]), tuple(float(v) for v in item[1]),
                           int(item[2]) if len(item) > 2 else ROUTE_STRAIGHT))
    return result


# Canonical parser compatibility facade. Keep old names and argument shape.
def parse_camera_row_message(raw_message, expected_row_index):
    return _parse_camera_row_message(
        raw_message, expected_row_index,
        expected_distance=float(CONFIG.get("camera_prepoint_distance_m", 1.50)),
    )


def parse_camera_pickup_message(raw_message, expected_box_index):
    return _parse_camera_pickup_message(
        raw_message, expected_box_index,
        expected_distance=float(CONFIG.get("camera_prepoint_distance_m", 1.50)),
    )


# These names remain import-compatible for existing callers while the core
# module owns the data implementation.
CameraPickupPose = _CoreCameraPickupPose
CameraRowSession = _CoreCameraRowSession


def offset_point_to_right(point, distance):
    """按第二次准确运行的现场方向向右偏移地图点，保持原yaw不变。"""
    x, y, yaw = point
    return (
        x - distance * math.sin(yaw),
        y + distance * math.cos(yaw),
        yaw,
    )


def get_active_box_layout():
    """返回当前启用的车厢布局名称，并校验配置。"""
    name = CONFIG.get("active_box_layout", "three_rows_two_cols")
    layouts = CONFIG.get("box_layouts", {})
    if name != "three_rows_two_cols":
        raise ValueError(
            "active_box_layout 只支持 three_rows_two_cols"
        )
    if name not in layouts:
        raise ValueError(f"未知车厢布局: {name!r}")
    return name


def get_active_box_layout_config():
    """返回当前启用的车厢布局配置。"""
    return CONFIG["box_layouts"][get_active_box_layout()]


def get_box_theoretical_offset(box_index):
    """按当前布局返回箱子相对第1箱的局部(前后、横向)理论偏移。"""
    box_index = int(box_index)
    layout = get_active_box_layout_config()
    if box_index not in range(1, 7):
        raise ValueError("箱号必须为1到6")
    if layout.get("位置计算方式") == "保留旧版计算":
        item = layout["箱位偏移"][box_index]
        return float(item["前后"]), float(item["横向"])
    try:
        item = layout["箱位中心偏移"][box_index]
        return float(item["前后"]), float(item["横向"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(
            "显式中心点偏移配置必须为箱号1到6分别提供前后和横向数值"
        ) from exc


def build_layout_box_tasks(base_point_20, carriage_length):
    """使用配置中的当前布局生成六个理论箱位任务。"""
    return build_box_tasks(base_point_20, right_offsets=None,
                           carriage_length=carriage_length)


def _build_layout_point20(base_point_20, box_index):
    """由基础POINT_20按当前布局生成某箱理论POINT_20。"""
    forward, lateral = get_box_theoretical_offset(box_index)
    yaw = float(base_point_20[2])
    layout = get_active_box_layout_config()
    yaw += math.radians(float(layout.get("箱位yaw偏移", 0.0)))
    # 理论布局偏移跟随基础POINT_20的车厢方向；测试调用或扫描尚未
    # 写回CONFIG时，也不能被旧的CarriageAngle状态影响。
    carriage_yaw = float(base_point_20[2])
    cos_yaw = math.cos(carriage_yaw)
    sin_yaw = math.sin(carriage_yaw)
    return (
        float(base_point_20[0]) + forward * cos_yaw - lateral * sin_yaw,
        float(base_point_20[1]) + forward * sin_yaw + lateral * cos_yaw,
        yaw,
    )


def _build_fixed_grid_point20(anchor_point_20, axis_yaw, box_index):
    """按 fixed 车厢坐标轴生成某箱 POINT_20。

    ``anchor_point_20`` 是第1箱放货后的实际位置；前后/横向偏移仍从
    当前布局配置读取，但统一使用首箱车厢 yaw 旋转到地图坐标。这样后续
    箱子的间距不会因某个中间箱实际放置偏差再次旋转或拉伸。
    """
    forward, lateral = get_box_theoretical_offset(box_index)
    axis_yaw = float(axis_yaw)
    cos_yaw = math.cos(axis_yaw)
    sin_yaw = math.sin(axis_yaw)
    return (
        float(anchor_point_20[0]) + forward * cos_yaw - lateral * sin_yaw,
        float(anchor_point_20[1]) + forward * sin_yaw + lateral * cos_yaw,
        axis_yaw,
    )


def _build_fixed_grid_task_from_anchor(
    planned_task: "BoxTask", anchor_point_20, axis_yaw, carriage_length,
    *, print_correction=True,
):
    """由第1箱实际锚点重建 fixed 后续箱任务。"""
    target_point_20 = _build_fixed_grid_point20(
        anchor_point_20, axis_yaw, planned_task.box_index
    )
    # 锚点只修正箱位中心；16/17/18必须重新使用定点模式逐箱几何表，
    # 不能在这里退回通用 build_box_task 的模板几何。
    anchored_task = replace(planned_task, point_20=target_point_20)
    from .workflows.turnaround import build_turnaround_task
    corrected_task = build_turnaround_task(
        anchored_task, carriage_yaw=axis_yaw,
    )
    if print_correction:
        _print_task_correction(
            planned_task, corrected_task, "按第1箱实际POINT_20固定锚点修正"
        )
    return corrected_task


def _build_camera_direct_offset_task_from_anchor(
    planned_task: "BoxTask", anchor_point_20, carriage_length
):
    """由首箱实际POINT_20按地图X/Y直接偏移生成camera后续箱任务。

    此模式明确不旋转偏移、不使用逐排基准线，也不累计中间箱实际误差。
    配置中的“前后”直接对应地图dx，“横向”直接对应地图dy。
    """
    forward, lateral = get_box_theoretical_offset(planned_task.box_index)
    anchor = tuple(float(v) for v in anchor_point_20)
    target_point_20 = (
        anchor[0] + float(forward),
        anchor[1] + float(lateral),
        float(planned_task.point_20[2]),
    )
    return build_box_task(
        target_point_20,
        lateral,
        carriage_length,
        box_index=planned_task.box_index,
        target_point_20=target_point_20,
    )


def _pose_tuple(pose_data):
    """将TABLE位姿响应转换为(x, y, yaw)元组。"""
    if pose_data is None:
        raise RuntimeError("无法读取AGV当前位姿")
    return (
        float(pose_data["x"]),
        float(pose_data["y"]),
        float(pose_data["yaw"]),
    )


def _read_pose_with_context(ws, context):
    """读取位姿并附带诊断上下文；兼容旧版测试替身。"""
    try:
        return read_car_pose_from_ws(ws, context=context)
    except TypeError as exc:
        # 旧调用替身可能只接受ws参数；真实读取函数支持context。
        if "context" not in str(exc):
            raise
        return read_car_pose_from_ws(ws)


def _print_actual_pose(ws, box_index, stage):
    """读取并打印现场车辆实际位姿，供每箱路线复盘。"""
    pose = _pose_tuple(_read_pose_with_context(ws, stage))
    if use_camera_pickup_flow():
        terminal.detail(f"第{box_index}箱 {stage}实际位姿: {_format_pose(pose)}")
    else:
        terminal.detail(
            f"第{box_index}箱 {stage}实际位姿: "
            f"x={pose[0]:.4f}, y={pose[1]:.4f}, "
            f"yaw_rad={pose[2]:.6f}, yaw_deg={math.degrees(pose[2]):.3f}"
        )
    return pose


def _try_print_actual_pose(ws, box_index, stage):
    """尽力读取并打印位姿；失败只告警，不影响已完成的动作。"""
    try:
        return _print_actual_pose(ws, box_index, stage)
    except Exception as exc:
        print(f"警告：{stage}动作已完成，但实际位姿读取失败：{exc}")
        return None


def _print_point20_deviation(box_index, theoretical, actual, planned=None,
                             pose_source=None):
    """打印理论/规划POINT_20与实际点的XY平面偏差及航向偏差。"""
    theoretical = tuple(float(v) for v in theoretical)
    actual = tuple(float(v) for v in actual)

    def report(label, reference):
        reference = tuple(float(v) for v in reference)
        dx = actual[0] - reference[0]
        dy = actual[1] - reference[1]
        distance = math.hypot(dx, dy)
        dyaw = normalize_angle(actual[2] - reference[2])
        print(
            f"  相对{label}：dx={dx:.6f} m, dy={dy:.6f} m, "
            f"平面偏差距离={distance:.6f} m, "
            f"dyaw={dyaw:.6f} rad ({math.degrees(dyaw):.3f} deg)"
        )
        return dx, dy, distance, dyaw

    print(f"第{int(box_index)}箱 POINT_20偏差：")
    print(f"  理论值：{_format_pose(theoretical)}")
    if planned is not None and tuple(float(v) for v in planned) != theoretical:
        print(f"  规划值：{_format_pose(planned)}")
    print(f"  实际值：{_format_pose(actual)}")
    report("理论值", theoretical)
    if planned is not None and tuple(float(v) for v in planned) != theoretical:
        report("规划值", planned)
    if pose_source and pose_source != "actual_0x100":
        print(f"  实际位姿来源：{pose_source}")


def _read_pose_after_unload(ws, box_index, fallback_pose=None):
    """读取放货降叉后的校正位姿，失败时回退到本箱进库终点实测位姿。"""
    try:
        pose = _pose_tuple(
            _read_pose_with_context(ws, f"第{box_index}箱放货降叉后")
        )
        if use_camera_pickup_flow():
            print(f"第{box_index}箱 POINT_20精确值: {_format_pose(pose)}")
        else:
            print(
                f"第{box_index}箱 放货降叉完成后的POINT_20实际位姿: "
                f"x={pose[0]:.4f}, y={pose[1]:.4f}, "
                f"yaw_rad={pose[2]:.6f}, yaw_deg={math.degrees(pose[2]):.3f}"
            )
        return pose, "actual_0x100"
    except Exception as exc:
        if fallback_pose is not None:
            fallback_pose = tuple(float(value) for value in fallback_pose)
            print(
                f"警告：第{box_index}箱放货后0x100读取失败：{exc}；"
                "沿用本箱进库结束时的最近实测位姿进行校正"
            )
            return fallback_pose, "loading_route_actual"
        raise RuntimeError(
            f"第{box_index}箱放货后无法获得可靠实际位姿，"
            "已暂停后续流程，未使用计划坐标替代校正"
        ) from exc


def _record_turnaround_route_snapshot(ws, recorder, box_index, phase, route_name,
                                      actual=None, outcome="completed"):
    """只读记录路线收尾状态；读取失败不改变路线控制结果。"""
    if recorder is None or not phase.startswith("turnaround_"):
        return
    snapshot = {"table_0x211": None, "table_0x212": None,
                "errorcode": None, "issoftpause": None, "movement": None,
                "actual_pose": actual}
    warnings = []
    for address in ("211", "212"):
        try:
            snapshot["table_0x" + address] = read_table_u8(
                ws, address, timeout=0.3, retries=0,
            )
        except Exception as exc:
            warnings.append("0x%s读取失败：%s" % (address, exc))
    try:
        status = get_agv_status(ws, timeout=0.5)
        if not isinstance(status, dict):
            raise ValueError("状态不是对象")
        snapshot.update({key: status.get(key) for key in
                         ("errorcode", "issoftpause", "movement")})
        if snapshot["errorcode"] in (None, [], "", 0):
            snapshot["errorcode"] = status.get("errcode")
    except Exception as exc:
        warnings.append("控制器状态读取失败：%s" % exc)
    if snapshot["actual_pose"] is None:
        try:
            pose = read_car_pose_from_ws(
                ws, timeout=0.5, retries=0, context="路线收尾诊断",
            )
            snapshot["actual_pose"] = _pose_tuple(pose)
        except Exception as exc:
            warnings.append("实际位姿读取失败：%s" % exc)

    codes = _error_codes(snapshot["errorcode"])
    if snapshot["table_0x212"] not in (None, 0, "0") or 10020 in codes:
        classification = "route_deviation"
    elif 10003 in codes or snapshot["issoftpause"] is True:
        classification = "soft_stop"
    elif any(code not in (0, 60001) for code in codes):
        classification = "controller_error"
    else:
        classification = "no_deviation_signal"
    output = terminal.detail if outcome == "completed" and not warnings and classification == "no_deviation_signal" else print
    output(
        "[路线状态快照] phase=%s route=%s outcome=%s 0x211=%s 0x212=%s "
        "errorcode=%s issoftpause=%s movement=%s actual=%s classification=%s"
        % (phase, route_name, outcome, snapshot["table_0x211"],
           snapshot["table_0x212"], snapshot["errorcode"],
           snapshot["issoftpause"], snapshot["movement"],
           snapshot["actual_pose"], classification),
        flush=True,
    )
    recorder.record_event(
        "route_status_snapshot", box_index=box_index, phase=phase,
        route_nodes=route_name, outcome=outcome, classification=classification,
        message="；".join(warnings), **snapshot,
    )


def _execute_route(ws, route_writes, timeout, wait_mode, left_flag, right_flag,
                   box_index=None, phase="route", route_name="", recorder=None,
                   node_speed=None, *, on_poll=None, poll_interval=None,
                   retry_deviation=True, on_started=None, operator_wait=None, fault_recovery=None):
    """下发一条TABLE路线、等待停车，并统一记录耗时和终点位姿。"""
    if node_speed is not None:
        route_writes = add_node_speed(route_writes, node_speed)
    if phase in ("loading_route2", "camera_loading_route2", "loading"):
        roi_telemetry.loading_route(route_writes, box_index)
    token = None
    set_route_diagnostic_context(
        route_name=route_name, phase=phase, route_writes=route_writes
    )
    if recorder is not None:
        profile = _route_parameter_profile(phase, route_name)
        token = recorder.start_route(
            box_index, phase, route_name, route_writes=route_writes,
            parameter_profile=profile,
        )
        if isinstance(token, dict):
            token.setdefault("parameters", {})["节点速度"] = node_speed
    from .core.route_fault_recovery import ChassisRoutePause, watch_route_faults, wait_for_owned_obstacle_release

    try:
        retry_count = 0
        active_writes = route_writes
        remaining_timeout = timeout
        while True:
            try:
                if (recorder is not None and token is not None and
                        hasattr(recorder, "record_route_attempt")):
                    recorder.record_route_attempt(token, active_writes)
                if fault_recovery is not None:
                    start_route(ws, active_writes, use_table_state=True,
                                obstacle_wait=wait_for_owned_obstacle_release)
                elif on_poll is not None:
                    start_route(ws, active_writes, use_table_state=True)
                else:
                    start_route(ws, active_writes)
                if on_started is not None:
                    on_started(ws)
                poll_options = {}
                if on_poll is not None:
                    poll_options = dict(on_poll=on_poll, poll_interval=poll_interval,
                                        route_started=True)
                if fault_recovery is None:
                    if operator_wait is None:
                        wait_for_route_stop(ws, timeout, wait_mode, left_flag, right_flag,
                                            **poll_options)
                    else:
                        with operator_wait():
                            wait_for_route_stop(ws, timeout, wait_mode, left_flag, right_flag,
                                                **poll_options)
                    break

                from contextlib import nullcontext
                from .core import operator_pause
                count = sum(int(row['address'], 16) == 0x251 for row in active_writes)
                fault_recovery.started(count)
                replacement = None
                while True:
                    operator = operator_pause.current()
                    prior_pause = operator.seconds if operator is not None else 0.
                    started_at = time.monotonic()
                    try:
                        with watch_route_faults(fault_recovery.observe), (
                                operator_wait() if operator_wait is not None else nullcontext()):
                            wait_for_route_stop(ws, remaining_timeout, wait_mode, left_flag, right_flag,
                                                **poll_options)
                            fault_recovery.verify_completion()
                    except ChassisRoutePause as exc:
                        operator_credit = (operator.seconds - prior_pause) if operator is not None else 0.
                        remaining_timeout -= max(0., time.monotonic() - started_at
                                                 - operator_credit - exc.pause_credit)
                        if remaining_timeout <= 0:
                            raise TimeoutError('暂停前路线已耗尽等待时间') from exc
                        replacement = fault_recovery.recover(exc, active_writes)
                        if replacement is None:
                            continue
                        active_writes = replacement
                        break
                    break
                if replacement is not None:
                    continue
                break
            except EstopRouteClearedError:
                try:
                    cur_pose = _pose_tuple(_read_pose_with_context(ws, '急停解除后续跑'))
                except Exception as pose_exc:
                    raise RuntimeError(f'急停解除后读取当前位姿失败：{pose_exc}') from pose_exc
                resumed = _build_resume_route_preserving_speeds(active_writes, cur_pose)
                if resumed is None:
                    print('[路线提示] 急停解除后当前位置已在目标点附近，视为路线完成。', flush=True)
                    break
                print('[路线提示] 急停解除后自动从当前位置续发剩余路线。', flush=True)
                active_writes = resumed
                continue
            except RouteDeviationError as exc:
                if not retry_deviation:
                    raise
                max_retries = max(0, int(CONFIG.get("route_deviation_max_retries", 1)))
                if retry_count >= max_retries or not exc.pose:
                    if retry_count >= max_retries:
                        print("路线脱离自动重发次数已用尽，停止重发。")
                    raise
                retry_count += 1
                print(
                    "路线脱离后自动重发剩余路线（第%d/%d次）" %
                    (retry_count, max_retries)
                )
                active_writes = _build_resume_route_writes(
                    active_writes,
                    (float(exc.pose["x"]), float(exc.pose["y"]),
                     float(exc.pose["yaw"])),
                )
                if node_speed is not None:
                    active_writes = add_node_speed(active_writes, node_speed)
                _wait_for_route_deviation_clear(ws, timeout=min(timeout, 5.0))
        # 到达/停车判断与停车后的实际位姿回读分开处理。
        # 控制器偶尔会在0x100返回不完整的value（例如[0]）。
        # 这种情况不应把已经成功停车的路线误判为失败；实际位姿仅用于
        # 打印和记录，失败时返回None，后续需要当前位置的流程仍会单独读取。
        actual = None
        pose_warning = ""
        try:
            actual = _print_actual_pose(ws, box_index or 0, route_name or phase)
        except Exception as pose_exc:
            pose_warning = f"；实际位姿读取失败：{pose_exc}"
            print(
                f"警告：{route_name or phase}已到达并停车，"
                f"但无法读取停车后的实际位姿{pose_warning}"
            )
        _record_turnaround_route_snapshot(
            ws, recorder, box_index, phase, route_name, actual=actual,
        )
        if recorder is not None:
            recorder.finish_route(token, actual=actual, message=pose_warning.lstrip("；"))
        return actual
    except BaseException as exc:
        if isinstance(exc, KeyboardInterrupt):
            diagnostic_status = print_cached_route_diagnostic(
                "Ctrl+C中断路线执行，最近一次控制器状态"
            )
        else:
            diagnostic_status = diagnose_route_status(
                ws,
                reason="%s执行异常：%s" % (route_name or phase, type(exc).__name__),
                force=True,
            )
        if not isinstance(exc, KeyboardInterrupt):
            _record_turnaround_route_snapshot(
                ws, recorder, box_index, phase, route_name, outcome="failed",
            )
        if recorder is not None:
            diagnostic_message = (
                json.dumps(diagnostic_status, ensure_ascii=False, sort_keys=True,
                           default=str)
                if diagnostic_status is not None else str(exc)
            )
            recorder.record_event(
                "controller_diagnostic", box_index=box_index, phase=phase,
                route_nodes=route_name, status=(
                    "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
                ), message=diagnostic_message,
            )
        if recorder is not None and token is not None:
            recorder.finish_route(
                token,
                status="interrupted" if isinstance(exc, KeyboardInterrupt) else "failed",
                message=str(exc),
            )
        raise


def _record_fixed_placed_box(recorder, task, box_index, actual_point_20,
                             pickup_route=None, loading_route1=None,
                             loading_route2=None, return_route=None):
    """在放货、降叉并成功读取实际POINT_20后写入搬箱缓存。"""
    if recorder is None or not use_fixed_pickup_flow():
        return
    try:
        if pickup_route is None:
            pickup_route = build_fixed_pickup_route(box_index)
        if loading_route1 is None:
            loading_route1 = build_fixed_loading_route1(box_index, task, True)
        if loading_route2 is None:
            loading_route2 = build_fixed_loading_route2(box_index, task, True)
        if return_route is None:
            return_route = build_fixed_return_route(box_index, task, actual_point_20)
        # 放货后的实测POINT_20是搬箱模式的真实目标；历史进库路线末节点同步为该值。
        loading_route2_rows = _cache_route_nodes(loading_route2)
        for row in loading_route2_rows:
            if row["node"] == 20:
                row["pose"] = [float(v) for v in actual_point_20]
        entry_node, entry_point = get_fixed_loading_entry(box_index)
        pickup_node, pickup_point = get_fixed_pickup_point(box_index)
        prepoint = (FIXED_POINT_4 if box_index % 2 else FIXED_POINT_7)
        recorder.record_placed_box(
            box_index, task.point_20, actual_point_20,
            task.point_16, task.point_17, task.point_18,
            loading_entry={"node": entry_node, "pose": entry_point},
            pickup_route=_cache_route_nodes(pickup_route),
            pickup_prepoint={"node": 4 if box_index % 2 else 7, "pose": prepoint},
            pickup_point={"node": pickup_node, "pose": pickup_point},
            loading_route1=_cache_route_nodes(loading_route1),
            loading_route2=loading_route2_rows,
            return_route=_cache_route_nodes(return_route),
            route_types={"loading_route1": _cache_route_nodes(loading_route1),
                         "loading_route2": loading_route2_rows},
            layout=get_active_box_layout(),
        )
    except Exception as exc:
        print(f"警告：第{box_index}箱搬箱缓存写入失败：{exc}")


def _record_camera_placed_box(recorder, task, box_index, actual_point_20,
                              camera_pose, loading_route=None, return_route=None,
                              final_return_start_pose=None,
                              full_multi_box_workflow=False):
    """缓存相机箱的公共车厢路线和历史55/1动态取货点。"""
    if recorder is None or camera_pose is None:
        return
    try:
        entry_node, entry_point = get_camera_loading_entry(box_index)
        # 缓存中的 loading_route2 只保存入口->16->17->18->20；动态
        # 1->55->入口返回段单独记录为 loading_route1。完整六箱偶数箱
        # 的 pickup_route 则记录实际发送的入口->4->55->1合并路线。
        loading_route = loading_route or build_camera_loading_route2(
            box_index, task, include_point20=True,
        )
        return_route = return_route or build_camera_return_route(
            task, actual_point_20, entry_node, entry_point
        )
        final_return_route = None
        if int(box_index) == 6 and final_return_start_pose is not None:
            final_return_route = build_fixed_final_return_route(
                actual_point_20, float(final_return_start_pose[0]), verbose=False
            )
        if full_multi_box_workflow and int(box_index) in (2, 4, 6):
            # 完整六箱 camera 的偶数箱实际从入口一次性走到动态1点；
            # loading_route1 仍单独记录取货后的 1->55->入口返回段。
            approach_entry = get_camera_approach_entry(box_index)
            if approach_entry is None:
                raise ValueError(f"第{box_index}箱缺少合并路线的上一箱入口")
            pickup_route = build_camera_merged_entry_to_pickup_route(
                camera_pose, approach_entry[0], approach_entry[1],
                get_point_4_for_box(box_index),
            )
        else:
            pickup_route = build_camera_pickup_route(
                camera_pose, get_point_4_for_box(box_index),
                start_node=4, box_index=box_index,
            )
        loading_route1 = build_camera_loading_route1(
            camera_pose, entry_node, entry_point
        )
        loading_route2_rows = _cache_route_nodes(loading_route)
        for row in loading_route2_rows:
            if row["node"] == 20:
                row["pose"] = [float(v) for v in actual_point_20]
        recorder.record_placed_box(
            box_index, task.point_20, actual_point_20,
            task.point_16, task.point_17, task.point_18,
            loading_entry={"node": entry_node, "pose": entry_point},
            pickup_route=_cache_route_nodes(pickup_route),
            pickup_prepoint={"node": int(CONFIG["prepoint_5_node_id"]), "pose": camera_pose.prepoint_5},
            pickup_point={"node": int(CONFIG["pickup_point_1_node_id"]), "pose": camera_pose.pickup_point_1},
            loading_route1=_cache_route_nodes(loading_route1),
            loading_route2=loading_route2_rows,
            return_route=_cache_route_nodes(return_route),
            route_types={"loading_route1": _cache_route_nodes(loading_route1),
                         "loading_route2": loading_route2_rows,
                         "return_route": _cache_route_nodes(return_route),
                         "final_return_route": _cache_route_nodes(final_return_route)
                         if final_return_route else None},
            layout=get_active_box_layout(), source_mode="camera",
            final_return_route=_cache_route_nodes(final_return_route)
            if final_return_route else None,
            camera_pose={
                "prepoint_55": list(camera_pose.prepoint_5),
                "pickup_point_1": list(camera_pose.pickup_point_1),
            },
        )
    except Exception as exc:
        print(f"警告：第{box_index}箱相机搬箱缓存写入失败：{exc}")


def _route_parameter_profile(phase, route_name=""):
    """将路线阶段映射到启动时实际生效的参数组。"""
    phase = str(phase or "")
    name = str(route_name or "")
    if phase == "approach":
        if use_fixed_pickup_flow():
            return "fixed_approach"
        # 相机模式进场阶段不写入专用运动参数，控制器沿用当前值。
        return "camera_approach" if use_camera_pickup_flow() else "manual_fast"
    if phase == "fixed_pickup":
        return "fixed_pickup"
    if phase == "loading_route1":
        return "fixed_loading_route1"
    if phase == "loading_route2":
        return "fixed_loading_route2"
    if phase == "return":
        return "fixed_final_return" if "第六箱" in name else ("fixed_return" if use_fixed_pickup_flow() else "manual_return")
    if phase == "garage_return":
        return "fixed_garage_return"
    if phase in ("mapping_s_to_a", "mapping_c_to_s"):
        return "dynamic_mapping"
    if phase == "pickup":
        return "manual_pickup"
    if phase == "camera_pickup":
        return "fixed_pickup"
    if phase == "camera_pickup_return":
        return "fixed_loading_route1"
    if phase == "camera_loading_route1":
        return "fixed_loading_route1"
    if phase == "camera_approach":
        return "fixed_pickup"
    if phase == "camera_loading_route2":
        return "fixed_loading_route2"
    if phase == "camera_final_return":
        return "fixed_final_return"
    if phase == "camera_return":
        return "fixed_return"
    if phase == "loading":
        return "camera_loading" if use_camera_pickup_flow() else "manual_loading"
    if phase == "turnaround_approach":
        return "fixed_loading_route1"
    if phase == "turnaround_forward":
        # 50点掉头流程进入车厢时实际写入 loading_route2 完整参数组。
        return "fixed_loading_route2"
    if phase == "turnaround_return":
        # 50点掉头流程出车厢时实际写入 return 完整参数组。
        return "fixed_return"
    if phase == "turnaround_final_return":
        return "fixed_final_return"
    return None


def _decode_route_writes(route_writes):
    """从TABLE节点写入列表恢复节点号、位姿和路线类型。"""
    # build_route 按节点连续写入 7 个寄存器；按 0x251 序号收集，
    # 同时允许测试/上层传入缺少无关寄存器的精简写入列表。
    grouped = {}
    current = None
    for item in route_writes or []:
        address = str(item.get("address", "")).lower().removeprefix("0x")
        data = item.get("data", [])
        if address == "24c" and data:
            current = {"id": int(data[0])}
            grouped[len(grouped)] = current
        elif current is not None and address == "260" and len(data) >= 3:
            current["pose"] = tuple(float(v) for v in data[:3])
        elif current is not None and address == "253" and data:
            current["type"] = int(data[0])
        elif current is not None and address == "251" and data:
            current["index"] = int(data[0])
    nodes = []
    for item in sorted(grouped.values(), key=lambda value: value.get("index", 10**9)):
        if "id" in item and "pose" in item:
            nodes.append((item["id"], item["pose"], item.get("type", ROUTE_STRAIGHT)))
    return nodes


def _build_resume_route_writes(route_writes, current_pose):
    """以当前位姿接回原路线最近的未完成节点并保留后续节点。"""
    nodes = _decode_route_writes(route_writes)
    if not nodes:
        raise RuntimeError("无法解析原路线节点，不能自动续跑")
    cx, cy = float(current_pose[0]), float(current_pose[1])
    nearest = min(range(len(nodes)), key=lambda i: (nodes[i][1][0] - cx) ** 2 + (nodes[i][1][1] - cy) ** 2)
    remaining = nodes[nearest:]
    if remaining and math.hypot(remaining[0][1][0] - cx, remaining[0][1][1] - cy) < 1e-6:
        remaining = remaining[1:]
    if not remaining:
        return build_route([(0, tuple(current_pose), ROUTE_STRAIGHT)])
    # 动态起点使用保留节点号0；控制器通过 START点类型识别起点，
    # 后续节点的坐标、yaw、路线类型和顺序完全沿用原路线。
    return build_route([(0, tuple(current_pose), remaining[0][2])] + remaining)


def _build_resume_route_preserving_speeds(route_writes, current_pose, *, arrival_tol_m=0.30):
    """急停清路线后按当前位姿接回原路线剩余节点，并保留原 2F0 节点速度与叉高。

    若当前位姿已在最终目标点 arrival_tol_m 内，返回 None 表示已到站无需重发。
    """
    from .control.route_builder import decode_route_writes
    nodes = decode_route_writes(route_writes)
    if not nodes:
        return None
    cx, cy = float(current_pose[0]), float(current_pose[1])
    end_pose = nodes[-1].pose.as_tuple()
    if math.hypot(end_pose[0] - cx, end_pose[1] - cy) <= float(arrival_tol_m):
        return None
    # 拆分原始 251 节点块以保留 2F0 速度和节点属性
    blocks = []
    cur_block = []
    for row in route_writes:
        cur_block.append(dict(row))
        if int(row['address'], 16) == 0x251:
            blocks.append(cur_block)
            cur_block = []
    if len(blocks) != len(nodes):
        return _build_resume_route_writes(route_writes, current_pose)
    # 找到当前位置所在的后续段：优先选投影落在线段内的段，否则选最近节点之后
    seg_next = None
    best_perp = float('inf')
    for idx in range(len(nodes) - 1):
        ax, ay = nodes[idx].pose.as_tuple()[:2]
        bx, by = nodes[idx + 1].pose.as_tuple()[:2]
        dx, dy = bx - ax, by - ay
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        proj = ((cx - ax) * dx + (cy - ay) * dy) / length
        if -0.2 <= proj <= length + 0.2:
            perp = abs((cx - ax) * dy - (cy - ay) * dx) / length
            if perp < best_perp:
                best_perp = perp
                seg_next = idx + 1
    if seg_next is None:
        nearest = min(range(len(nodes)), key=lambda i: (nodes[i].pose.x - cx) ** 2 + (nodes[i].pose.y - cy) ** 2)
        seg_next = min(len(nodes) - 1, nearest + 1 if nearest < len(nodes) - 1 else nearest)
    # 如果离 seg_next 太近且后面还有节点，直接跳到下一个节点
    while seg_next < len(nodes) - 1 and math.hypot(nodes[seg_next].pose.x - cx, nodes[seg_next].pose.y - cy) < 0.15:
        seg_next += 1
    start_block_src = blocks[max(0, seg_next - 1)]
    used_ids = {nodes[i].node_id for i in range(seg_next, len(nodes))}
    start_id = 0 if 2 in used_ids else 2
    fork_h = nodes[max(0, seg_next - 1)].fork_height
    rebuilt = []
    for num, blk in enumerate([start_block_src] + blocks[seg_next:]):
        for row in blk:
            addr = int(row['address'], 16)
            r = dict(row)
            if num == 0:
                if addr == 0x24c:
                    r['data'] = [start_id]
                elif addr == 0x260:
                    r['data'] = [float(current_pose[0]), float(current_pose[1]), float(current_pose[2]), float(fork_h)]
                elif addr == 0x256:
                    r['data'] = [0]
            if addr == 0x251:
                r['data'] = [num]
            rebuilt.append(r)
    return rebuilt


def _wait_for_route_deviation_clear(ws, timeout=5.0):
    """等待控制器清除0x212并回到可重新下发路线的空闲状态。"""
    deadline = time.monotonic() + max(0.1, float(timeout))
    while time.monotonic() < deadline:
        try:
            try:
                deviation = read_table_u8(ws, "212", timeout=0.2, retries=0)
            except TypeError:
                deviation = read_table_u8(ws, "212")
            if deviation in (0, None):
                # 0x212清除后还要确认0x211回到idle，避免覆盖控制器仍在
                # 清理上一条路线时的路线表。
                try:
                    idle = read_table_u8(ws, "211", timeout=0.2, retries=0)
                except TypeError:
                    idle = read_table_u8(ws, "211")
                if idle in (0, None):
                    return
        except Exception as exc:
            print("等待0x212清除失败：%s" % exc)
        time.sleep(0.1)
    print("等待0x212清除超时，继续尝试重发路线。")


def run_garage_return_workflow(ws, timeout=ROUTE_TIMEOUT, recorder=None):
    """降叉后从当前位姿沿普通TABLE路线返回车库节点56。"""
    current_pose_data = _read_pose_with_context(ws, "回库当前点->56开始前")
    current_pose = _pose_tuple(current_pose_data)
    target_point = tuple(float(v) for v in CONFIG["garage_return_point_56"])
    if recorder is not None:
        recorder.record_event(
            "garage_return_started", phase="garage_return",
            route_nodes=[56], message="收到return_garage指令",
        )
    fork_height = float(CONFIG.get("turnaround_handoff_fork_height_m", 0.11))
    print(f"\u56de\u5e93\u524d\u8c03\u6574\u8d27\u53c9\u81f3 {fork_height:.3f} m", flush=True)
    set_fork_height(ws, fork_height)
    wait_for_fork(ws, 10, fork_height)
    if recorder is not None:
        recorder.record_event(
            "garage_return_fork_lowered", phase="garage_return",
            route_nodes=[56], message=f"\u56de\u5e93\u524d\u8d27\u53c9\u5df2\u5230\u4f4d\uff0c\u76ee\u6807 {fork_height:.3f} m",
        )
    set_garage_return_parameters(ws)
    route_writes = build_route([
        (2, current_pose, ROUTE_STRAIGHT),
        (56, target_point, ROUTE_STRAIGHT),
    ], fork_height=fork_height)
    actual = _execute_route(
        ws, route_writes, timeout, "no_radar", False, False,
        box_index=None, phase="garage_return", route_name="当前点->56",
        recorder=recorder,
    )
    print(
        "已返回车库56点：x=%.4f, y=%.4f, yaw_rad=%.6f" %
        (actual[0], actual[1], actual[2])
    )
    return actual


def _transform_point_by_pose_correction(point, planned_reference, actual_reference):
    """用上一箱的实际位姿误差对路线点做SE(2)刚体校正。"""
    planned_x, planned_y, planned_yaw = planned_reference
    actual_x, actual_y, actual_yaw = actual_reference
    yaw_delta = normalize_angle(actual_yaw - planned_yaw)
    cos_delta = math.cos(yaw_delta)
    sin_delta = math.sin(yaw_delta)
    rel_x = float(point[0]) - planned_x
    rel_y = float(point[1]) - planned_y
    return (
        actual_x + cos_delta * rel_x - sin_delta * rel_y,
        actual_y + sin_delta * rel_x + cos_delta * rel_y,
        normalize_angle(float(point[2]) + yaw_delta),
    )


def _set_box_inner_point_y_offsets(point16, point17, point18, point20, box_index=None):
    """将第2/3箱的16/17/18点y锁定为相对POINT_20的固定地图偏移。"""
    point20_y = float(point20[1])
    point16_offset = (
        0.0 if box_index == 3
        else CONFIG["point16_y_offset_from_point20"]
    )
    point17_offset = (
        0.0 if box_index == 3
        else CONFIG["point17_y_offset_from_point20"]
    )
    point16 = (float(point16[0]), point20_y + point16_offset, float(point16[2]))
    point17 = (float(point17[0]), point20_y + point17_offset, float(point17[2]))
    point18 = (float(point18[0]), point20_y + CONFIG["point18_y_offset_from_point20"], float(point18[2]))
    return point16, point17, point18


def transform_box_task_by_pose_correction(
    task: "BoxTask", planned_reference, actual_reference
):
    """将一个计划箱位整体变换到上一箱放下后的实际坐标系。"""
    point_20 = _transform_point_by_pose_correction(
            task.point_20, planned_reference, actual_reference
        )
    point_18 = _transform_point_by_pose_correction(
            task.point_18, planned_reference, actual_reference
        )
    point_17 = _transform_point_by_pose_correction(
            task.point_17, planned_reference, actual_reference
        )
    point_16 = _transform_point_by_pose_correction(
        task.point_16, planned_reference, actual_reference
    )
    point_15 = None if task.point_15 is None else _transform_point_by_pose_correction(
        task.point_15, planned_reference, actual_reference
    )
    layout_name = get_active_box_layout()
    template_index = ((int(task.box_index) - 1) % 2) + 1
    if template_index == 2:
        point_16, point_17, point_18 = _set_box_inner_point_y_offsets(
            point_16, point_17, point_18, point_20, box_index=task.box_index
        )
        # POINT_17车头方向 = (POINT_17 -> POINT_18)方向 + 180度。
        point_17 = (
            *point_17[:2],
            reversed_heading_towards(point_17, point_18),
        )
        point_16 = (
            *point_16[:2],
            reversed_heading_towards(point_16, point_17),
        )
    if use_fixed_pickup_flow():
        point_16, point_17, point_18, point_20 = _apply_fixed_box_task_headings(
            point_16, point_17, point_18, point_20
        )
    corrected_task = BoxTask(
        point_20=point_20,
        point_18=point_18,
        point_17=point_17,
        point_16=point_16,
        point_15=point_15,
        right_offset=task.right_offset,
        point18_lateral_offset=task.point18_lateral_offset,
        point16_lateral_offset=task.point16_lateral_offset,
        box_index=task.box_index,
        approach_mode=task.approach_mode,
        point16_to_17_route_type=task.point16_to_17_route_type,
        point17_to_18_route_type=task.point17_to_18_route_type,
        wait_mode=task.wait_mode,
        wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag,
    )
    _print_task_correction(task, corrected_task, "按上一箱实际位姿修正")
    return corrected_task


def _transform_point20_by_baseline(
    point, planned_a, planned_b, actual_a, actual_b
):
    """按两箱实际基准线将理论点做二维刚体变换。

    基准线同时携带横向方向和纵向误差，适合六箱网格中
    第3/4/5/6箱的逐排修正。
    """
    planned_dx = float(planned_b[0]) - float(planned_a[0])
    planned_dy = float(planned_b[1]) - float(planned_a[1])
    actual_dx = float(actual_b[0]) - float(actual_a[0])
    actual_dy = float(actual_b[1]) - float(actual_a[1])
    planned_angle = math.atan2(planned_dy, planned_dx)
    actual_angle = math.atan2(actual_dy, actual_dx)
    yaw_delta = normalize_angle(actual_angle - planned_angle)
    cos_delta = math.cos(yaw_delta)
    sin_delta = math.sin(yaw_delta)
    rel_x = float(point[0]) - float(planned_a[0])
    rel_y = float(point[1]) - float(planned_a[1])
    return (
        float(actual_a[0]) + cos_delta * rel_x - sin_delta * rel_y,
        float(actual_a[1]) + sin_delta * rel_x + cos_delta * rel_y,
        normalize_angle(float(point[2]) + yaw_delta),
    )


def transform_box_task_by_baseline(task, planned_a, planned_b,
                                   actual_a, actual_b):
    """按两箱基准线整体修正一个箱子的全部路线点。"""
    points = [task.point_20, task.point_18, task.point_17, task.point_16]
    point_15 = None if task.point_15 is None else _transform_point20_by_baseline(
        task.point_15, planned_a, planned_b, actual_a, actual_b
    )
    corrected = [
        _transform_point20_by_baseline(point, planned_a, planned_b,
                                       actual_a, actual_b)
        for point in points
    ]
    point_20, point_18, point_17, point_16 = corrected
    if use_fixed_pickup_flow():
        point_16, point_17, point_18, point_20 = _apply_fixed_box_task_headings(
            point16=point_16, point17=point_17,
            point18=point_18, point20=point_20,
        )
    corrected_task = BoxTask(
        point_20=point_20, point_18=point_18,
        point_17=point_17, point_16=point_16,
        point_15=point_15,
        right_offset=task.right_offset,
        point18_lateral_offset=task.point18_lateral_offset,
        point16_lateral_offset=task.point16_lateral_offset,
        box_index=task.box_index, approach_mode=task.approach_mode,
        point16_to_17_route_type=task.point16_to_17_route_type,
        point17_to_18_route_type=task.point17_to_18_route_type,
        wait_mode=task.wait_mode, wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag,
    )
    _print_task_correction(task, corrected_task, "按两箱实际基准线修正")
    return corrected_task


def _print_box_task_points(task: "BoxTask"):
    """打印箱位的动态路线点。"""
    points = [("POINT_16", task.point_16), ("POINT_17", task.point_17),
              ("POINT_18", task.point_18), ("POINT_20", task.point_20)]
    if task.point_15 is not None:
        points.insert(0, ("POINT_15", task.point_15))
    for name, point in points:
        print(
            f"{name}: x={point[0]:.4f}, y={point[1]:.4f}, "
            f"yaw_rad={point[2]:.6f}, yaw_deg={math.degrees(point[2]):.3f}"
        )


def heading_towards(start_point, end_point):
    """计算从一个路线点驶向下一个路线点的地图航向角。"""
    dx = end_point[0] - start_point[0]
    dy = end_point[1] - start_point[1]
    if math.isclose(dx, 0.0, abs_tol=1e-12) and math.isclose(
        dy, 0.0, abs_tol=1e-12
    ):
        raise ValueError("两个路线点不能重合，无法计算航向角")
    return math.atan2(dy, dx)


def reversed_heading_towards(start_point, end_point):
    """计算路线方向反向180度后的AGV车头航向。"""
    return normalize_angle(heading_towards(start_point, end_point) + math.pi)


def _apply_fixed_box_task_headings(point16, point17, point18, point20):
    """按 fixed 进库规则设置箱位四点航向。

    16/17/18 的车头方向分别反向于驶向下一点的路线方向；20 保留
    箱位原始（车厢）姿态。坐标保持不变，仅替换 yaw。
    """
    point16 = (*point16[:2], reversed_heading_towards(point16, point17))
    point17 = (*point17[:2], reversed_heading_towards(point17, point18))
    point18 = (*point18[:2], reversed_heading_towards(point18, point20))
    return point16, point17, point18, point20


def _apply_fixed_loading_route_headings(nodes):
    """生成 fixed 进库路线航向。

    只有 POINT_16/17/18 按驶向下一节点的方向反向 180 度；入口点
    POINT_5/POINT_13 与终点 POINT_20 均保留配置/任务中的原始 yaw。
    """
    if len(nodes) < 2:
        raise ValueError("进库路线至少需要两个节点才能计算航向")

    headed_nodes = []
    for index, (node_id, point, route_type) in enumerate(nodes):
        heading = (
            reversed_heading_towards(point, nodes[index + 1][1])
            if node_id in (16, 17, 18) and index < len(nodes) - 1
            else float(point[2])
        )
        headed_nodes.append((
            node_id,
            (float(point[0]), float(point[1]), heading),
            route_type,
        ))
    return headed_nodes


def _apply_fixed_return_route_headings(nodes):
    """生成fixed返回路线的出库航向。"""
    if len(nodes) < 2:
        raise ValueError("fixed返回路线至少需要两个节点才能计算航向")

    headed_nodes = []
    for index, (node_id, point, route_type) in enumerate(nodes):
        heading = (
            reversed_heading_towards(point, nodes[index + 1][1])
            if index < len(nodes) - 1
            else float(point[2])
        )
        headed_nodes.append((
            node_id,
            (float(point[0]), float(point[1]), heading),
            route_type,
        ))
    return headed_nodes


def build_box_task(base_point_20, right_offset, carriage_length, box_index=1,
                   target_point_20=None):
    """由精确POINT_20生成指定箱位的全部动态点。"""
    box_index = int(box_index)
    layout_name = get_active_box_layout()
    # 三排两列按两列复用一组路线模板。
    template_index = ((box_index - 1) % 2) + 1
    layout_driven = right_offset is None and target_point_20 is None
    if layout_driven:
        # 新配置生成的箱位仍需把横向偏移传给路线点生成逻辑；否则
        # 第2/3箱的POINT_16/18会错误地退回旧默认y_offset。
        _, right_offset = get_box_theoretical_offset(box_index)
    point_20 = (
        tuple(float(value) for value in target_point_20)
        if target_point_20 is not None
        else (_build_layout_point20(base_point_20, box_index)
              if layout_driven else offset_point_to_right(base_point_20, right_offset))
    )
    if box_index >= 4 and not layout_driven and layout_name == "three_rows_two_cols":
        carriage_yaw = float(CONFIG["CarriageAngle"])
        stack_offset = float(CONFIG["stack_box_longitudinal_offset"])
        point_20 = (
            point_20[0] + stack_offset * math.cos(carriage_yaw),
            point_20[1] + stack_offset * math.sin(carriage_yaw),
            point_20[2],
        )
    if template_index == 1:
        point18_lateral_offset = None
        point16_lateral_offset = None
        approach_mode = "right_wall_pid" if box_index == 1 else "straight"
        point16_to_17_route_type = ROUTE_STRAIGHT
        point17_to_18_route_type = ROUTE_STRAIGHT
        wait_mode = "radar"
        wait_left_flag = True
        wait_right_flag = False
    elif template_index == 2:
        point18_lateral_offset = right_offset
        point16_lateral_offset = CONFIG["second_box_point16_lateral_offset"]
        approach_mode = "straight"
        # 第二箱：5->16、17->18使用直线+圆弧，16->17保持直线。
        point16_to_17_route_type = ROUTE_STRAIGHT
        point17_to_18_route_type = ROUTE_STRAIGHT
        wait_mode = "radar"
        wait_left_flag = False
        wait_right_flag = True
    else:
        point18_lateral_offset = right_offset
        point16_lateral_offset = right_offset
        approach_mode = "straight"
        point16_to_17_route_type = ROUTE_STRAIGHT
        point17_to_18_route_type = ROUTE_STRAIGHT
        wait_mode = "no_radar"
        wait_left_flag = False
        wait_right_flag = False

    # 独立第一箱指定
    # target_point_20 时，16/17/18也必须跟随该固定终点，避免进库路线
    # 前段仍指向扫描点、最后一段突然跳到固定POINT_20。
    lateral_reference = (
        point_20
        if (
            box_index >= 4
            or target_point_20 is not None
        )
        else base_point_20
    )
    point_18, point_17, point_16 = clac_Middle_points_with_yaws(
        point_20,
        yaw_offset=CONFIG["yaw_offset"],
        y_offset=CONFIG["y_offset"],
        x_offset=CONFIG["x_offset"],
        CarriageLen=carriage_length,
        lateral_reference_point=lateral_reference,
        point18_lateral_offset=point18_lateral_offset,
        point16_lateral_offset=point16_lateral_offset,
        point18_to_point20_distance=_point18_to_point20_distance(),
    )
    if template_index == 2:
        point_16, point_17, point_18 = _set_box_inner_point_y_offsets(
            point_16, point_17, point_18, point_20, box_index=template_index
        )
    if template_index == 2:
        point_16 = (
            *point_16[:2],
            reversed_heading_towards(point_16, point_17),
        )
    if template_index == 2:
        point_17 = (
            *point_17[:2],
            reversed_heading_towards(point_17, point_18),
        )
    if use_fixed_pickup_flow():
        point_16, point_17, point_18, point_20 = _apply_fixed_box_task_headings(
            point_16, point_17, point_18, point_20
        )
    return BoxTask(
        point_20=point_20,
        point_18=point_18,
        point_17=point_17,
        point_16=point_16,
        right_offset=right_offset,
        point18_lateral_offset=point18_lateral_offset,
        point16_lateral_offset=point16_lateral_offset,
        box_index=box_index,
        approach_mode=approach_mode,
        point16_to_17_route_type=point16_to_17_route_type,
        point17_to_18_route_type=point17_to_18_route_type,
        wait_mode=wait_mode,
        wait_left_flag=wait_left_flag,
        wait_right_flag=wait_right_flag,
    )


def build_third_box_task(point_20, carriage_length, right_offset=0.0, box_index=3):
    """构建第三箱任务。

    POINT_20 由调用方提供（完整流程使用前两箱实际位置中点，独立流程使用扫描理论点）。
    16/17/18/20 四点均位于同一条与车厢侧面平行的直线上。fixed 模式下
    16/17/18 使用相邻点反向航向，POINT_20 保留传入姿态；其它模式保持旧逻辑。
    """
    point_20 = tuple(float(value) for value in point_20)
    carriage_yaw = float(CONFIG["CarriageAngle"])
    total_offset = float(carriage_length) + float(CONFIG["x_offset"])
    cos_yaw = math.cos(carriage_yaw)
    sin_yaw = math.sin(carriage_yaw)

    def along_carriage(distance):
        return (
            point_20[0] + distance * cos_yaw,
            point_20[1] + distance * sin_yaw,
            carriage_yaw,
        )

    point_18 = along_carriage(_point18_to_point20_distance())
    point_17 = along_carriage(total_offset * 3.0 / 4.0)
    point_16 = along_carriage(total_offset)
    point_20_task = (*point_20[:2], carriage_yaw)
    if use_fixed_pickup_flow():
        point_20_task = (*point_20[:2], point_20[2])
        point_16, point_17, point_18, point_20_task = _apply_fixed_box_task_headings(
            point_16, point_17, point_18, point_20_task
        )
    return BoxTask(
        point_20=point_20_task,
        point_18=point_18,
        point_17=point_17,
        point_16=point_16,
        right_offset=right_offset,
        point18_lateral_offset=0.0,
        point16_lateral_offset=0.0,
        box_index=box_index,
        approach_mode="straight",
        point16_to_17_route_type=ROUTE_STRAIGHT,
        point17_to_18_route_type=ROUTE_STRAIGHT,
        wait_mode="no_radar",
        wait_left_flag=False,
        wait_right_flag=False,
    )


def build_third_box_task_from_actual_positions(
    first_actual_point_20, second_actual_point_20, carriage_length
):
    """用第一、第二箱实际POINT_20的x/y中点构建第三箱任务。"""
    midpoint = (
        (float(first_actual_point_20[0]) + float(second_actual_point_20[0])) / 2.0,
        (float(first_actual_point_20[1]) + float(second_actual_point_20[1])) / 2.0,
        float(CONFIG["CarriageAngle"]),
    )
    return build_third_box_task(midpoint, carriage_length)


def build_box_tasks(base_point_20, right_offsets, carriage_length):
    """按给定顺序生成多个现场右侧箱位任务。"""
    if right_offsets is None:
        right_offsets = [None] * 6
    tasks = [build_box_task(base_point_20, offset, carriage_length, box_index=index)
             for index, offset in enumerate(right_offsets, start=1)]
    return tasks


def calculate_next_box_point_20(actual_point_20s, right_offset):
    """根据已经完成箱子的实际POINT_20计算下一箱理论位置。

    ``actual_point_20s`` 可为 ``[(offset, pose), ...]``，兼容现场调试和
    测试调用；偏移沿车厢/车辆yaw的右侧方向计算。
    """
    placements = [pose for _offset, pose in actual_point_20s]
    if not placements:
        raise ValueError("至少需要一个实际POINT_20")
    if len(placements) == 1:
        return offset_point_to_right(placements[0], right_offset)
    x = sum(float(p[0]) for p in placements) / len(placements)
    y = sum(float(p[1]) for p in placements) / len(placements)
    yaw = sum(float(p[2]) for p in placements) / len(placements)
    # 两个实际箱位的中点就是中间箱位；单个实际箱位才沿右侧方向偏移。
    return ((x, y, yaw) if len(placements) > 1
            else offset_point_to_right((x, y, yaw), right_offset))


def get_point_4_confirmation_mode():
    """读取并校验POINT_4确认模式。"""
    mode = CONFIG["point_4_confirmation_mode"]
    # camera_turnaround is only for geometry/experimental compatibility.
    # Formal main/run entrypoints reject it before connecting or moving.
    allowed = ("handshake_turnaround", "manual_turnaround", "camera_turnaround")
    if mode not in allowed:
        raise ValueError(
            "旧 manual/camera/fixed 流程已移除；CONFIG['point_4_confirmation_mode'] "
            "必须为 handshake_turnaround 或 manual_turnaround；camera_turnaround已退出正式入口"
        )
    return mode


def use_turnaround_pickup_flow():
    """是否启用独立的50点原地掉头取货流程。"""
    return get_point_4_confirmation_mode() in ("handshake_turnaround", "camera_turnaround", "manual_turnaround")


def use_turnaround_camera_flow():
    return get_point_4_confirmation_mode() == "camera_turnaround"


def _turnaround_point(name, *, required=True):
    from .workflows.turnaround import POINT_50
    if name != "turnaround_point_50":
        if required:
            raise ValueError("新50点掉头流程不使用55点")
        return None
    configured = CONFIG.get(name, POINT_50)
    if configured is None:
        raise ValueError("turnaround_point_50不能为None")
    point = tuple(float(item) for item in configured)
    if len(point) != 3 or not all(math.isfinite(item) for item in point):
        raise ValueError("turnaround_point_50必须是三个有限数值")
    return point


def build_turnaround_approach_route(scan_pose):
    from .workflows.turnaround import build_scan_to_50_route
    return build_scan_to_50_route(scan_pose)


def build_turnaround_pickup_route(point_55):
    raise ValueError("新50点掉头流程不经过55点；请使用build_turnaround_box_route(task)")


def build_turnaround_box_route(point_55=None, task: BoxTask = None, *, current_pose=None):
    """构建掉头后的动态进库路线。

    ``current_pose`` 是掉头完成后读取的车辆实时位姿；``point_55`` 参数名
    保留用于兼容旧调用（现在其值按实时起点解释），不再把配置50点伪装成
    进库起点。
    """
    if task is None:
        raise TypeError("build_turnaround_box_route需要task参数")
    if current_pose is None:
        current_pose = point_55
    if current_pose is None:
        raise ValueError("build_turnaround_box_route需要掉头后的实时位姿")
    from .workflows.turnaround import build_forward_route
    from .workflows.turnaround import build_turnaround_task
    return build_forward_route(
        build_turnaround_task(task), current_pose
    )


def build_turnaround_return_route(task: BoxTask, current_pose, point_50=None,
                                  return_pose=None):
    from .workflows.turnaround import build_return_route
    return build_return_route(task, current_pose, return_pose)


def build_turnaround_final_return_route(current_pose, start_pose):
    from .workflows.turnaround import build_final_return_route
    return build_final_return_route(current_pose, start_pose)


def run_turnaround_multi_box_workflow(ws, tasks: Iterable[BoxTask], *, start_pose,
                                      timeout=ROUTE_TIMEOUT, recorder=None,
                                      carriage_yaw=None):
    """兼容旧导入名；实际流程位于独立 ``workflows.turnaround`` 模块。"""
    from .workflows.turnaround import run
    return run(
        ws, tasks, start_pose=start_pose, timeout=timeout, recorder=recorder,
        carriage_yaw=carriage_yaw,
    )


def _point18_to_point20_distance():
    """返回当前模式使用的POINT_18到POINT_20距离。"""
    if CONFIG["point_4_confirmation_mode"] == "fixed":
        return float(CONFIG["fixed_point18_to_point20_distance"])
    return float(CONFIG["point18_to_point20_distance"])


def get_standalone_box_index():
    """读取并校验单箱测试选择。"""
    box_index = CONFIG["standalone_box_index"]
    if box_index not in (0, 1, 2, 3, 4, 5, 6):
        raise ValueError(
            "CONFIG['standalone_box_index'] 必须为 0、1、2、3、4、5 或 6"
        )
    return box_index


def get_point_4_for_box(box_index, base_point_4=POINT_4):
    """按箱号返回对应排的取货4点。

    每排放两个箱子，箱号3/4前移一排，箱号5/6前移两排；只改变地图x，
    保持POINT_4的y和yaw不变。
    """
    box_index = int(box_index)
    if box_index < 1:
        raise ValueError("box_index必须从1开始")
    if get_point_4_confirmation_mode() == "fixed":
        return FIXED_POINT_4 if box_index % 2 == 1 else FIXED_POINT_7
    row_index = (box_index - 1) // 2
    x, y, yaw = (float(base_point_4[0]), float(base_point_4[1]), float(base_point_4[2]))
    return (x + row_index * float(CONFIG["point4_row_x_offset"]), y, yaw)


def get_camera_loading_entry(box_index):
    """返回相机模式当前箱子使用的 fixed 入口。

    camera 与 fixed 按箱号选择 5/13；13使用
    fixed 的 ``FIXED_POINT_13``。
    """
    box_index = int(box_index)
    return (5, POINT_5) if box_index % 2 else (13, FIXED_POINT_13)


def get_camera_approach_entry(box_index):
    """返回相机模式到当前排POINT_4前的上一箱 fixed 入口点。

    第1箱从扫描结束位姿进入；第2箱起从上一箱返回的入口前往当前排
    POINT_4，因此每个箱子都在本排 POINT_4 完成相机握手。
    """
    box_index = int(box_index)
    if box_index <= 1:
        return None
    return get_camera_loading_entry(box_index - 1)


def print_point_4_for_box(box_index, point_4):
    """打印指定箱号对应的取货排和动态POINT_4。"""
    row_index = (int(box_index) - 1) // 2
    print(
        f"第{box_index}个箱子使用第{row_index + 1}排POINT_4: "
        f"x={point_4[0]:.4f}, y={point_4[1]:.4f}, "
        f"yaw_rad={point_4[2]:.6f}, yaw_deg={math.degrees(point_4[2]):.3f}"
    )


def wait_for_point_4_confirmation(box_index):
    """货箱返回POINT_4后，等待人工或相机确认。"""
    mode = get_point_4_confirmation_mode()
    if mode == "manual":
        input(
            f"\n第{box_index}个箱子已完成并返回4点，"
            "确认可以继续后按回车；Ctrl+C取消：\n"
        )
        return

    if mode == "camera":
        print(f"第{box_index}个箱子已完成并返回4点，等待相机确认...")
        runtime.publish_navigation_status(CONFIG["camera_trigger_message"])
        runtime.spin_once()
        print("收到相机确认，继续执行。")
        return


def wait_for_camera_pickup_pose(box_index):
    """向c9请求当前箱坐标，并等待匹配的JSON消息。"""
    runtime.clear_camera_pose_messages()
    runtime.publish_navigation_status(CONFIG["camera_trigger_message"])
    print(
        f"第{box_index}箱已到达POINT_4，已发送一次"
        f"{CONFIG['camera_trigger_message']!r}，等待相机取货坐标..."
    )
    while True:
        raw_message = runtime.pop_camera_pose_message()
        if raw_message is not None:
            try:
                pose = parse_camera_pickup_message(raw_message, box_index)
            except (TypeError, ValueError, json.JSONDecodeError) as exc:
                print(f"忽略相机消息：{exc}")
                continue
            print(
                f"第{box_index}箱采用相机点位："
                f"55={_format_pose(pose.prepoint_5)}，1={_format_pose(pose.pickup_point_1)}"
            )
            return pose
        runtime.spin_once(timeout_sec=CONFIG["camera_pose_wait_timeout"])


def wait_for_camera_row_pose(box_index, session):
    """按排向c9请求一次整排坐标，并返回当前箱对应的动态点。"""
    if session is None:
        session = CameraRowSession()
    box_index = int(box_index)
    row_index = (box_index - 1) // 2 + 1
    cached = session.get(box_index)
    if cached is not None:
        print(f"第{box_index}箱使用第{row_index}排缓存 rack_{box_index}，不重复发送ok")
        return cached
    runtime.clear_camera_pose_messages()
    runtime.publish_navigation_status(CONFIG["camera_trigger_message"])
    print(
        f"第{box_index}箱（第{row_index}排）已发送一次"
        f"{CONFIG['camera_trigger_message']!r}，等待相机整排取货坐标..."
    )
    deadline = time.monotonic() + float(CONFIG.get("camera_pose_total_timeout", 210.0))
    while time.monotonic() < deadline:
        raw_message = runtime.pop_camera_pose_message()
        if raw_message is not None:
            try:
                poses = parse_camera_row_message(raw_message, row_index)
            except (TypeError, ValueError, json.JSONDecodeError) as exc:
                print(f"忽略相机整排消息：{exc}")
                continue
            session.store(row_index, poses)
            print(f"第{row_index}排相机坐标解析成功")
            for rack_index, pose in sorted(poses.items()):
                distance = math.hypot(
                    pose.prepoint_5[0] - pose.pickup_point_1[0],
                    pose.prepoint_5[1] - pose.pickup_point_1[1],
                )
                theta_diff = abs(pose.prepoint_5[2] - pose.pickup_point_1[2])
                print(f"  rack_{rack_index}")
                print(f"    点55：{_format_pose(pose.prepoint_5)}")
                print(f"    点1 ：{_format_pose(pose.pickup_point_1)}")
                print(f"    55->1距离：{distance:.6f}m，航向差：{theta_diff:.9f}rad")
            return session.get(box_index)
        runtime.spin_once(timeout_sec=CONFIG["camera_pose_wait_timeout"])
    timeout = float(CONFIG.get("camera_pose_total_timeout", 210.0))
    raise TimeoutError(f"等待第{row_index}排相机坐标超时（{timeout:.0f}秒）")


def use_camera_pickup_flow():
    """判断是否启用c9动态取货流程；manual模式保留旧流程回退。"""
    # 正式现场入口会先初始化ROS节点；无ROS环境的旧单元测试和兼容调用
    # 继续使用原有手动/固定点流程。
    return get_point_4_confirmation_mode() == "camera" and runtime.ros_node is not None


def get_fixed_pickup_point(box_index):
    """返回定点模式当前箱子的固定取货点和节点号。"""
    box_index = int(box_index)
    if box_index < 1 or box_index > len(FIXED_PICKUP_NODE_IDS):
        raise ValueError("定点模式箱号必须为1到6")
    point = CONFIG["fixed_pickup_points"][box_index]
    return FIXED_PICKUP_NODE_IDS[box_index - 1], tuple(float(v) for v in point)


def use_fixed_pickup_flow():
    """判断是否启用定点取货流程。"""
    return get_point_4_confirmation_mode() == "fixed"


def wait_for_route_stop(
    ws, timeout, wait_mode="radar", left_flag=False, right_flag=False,
    *, on_poll=None, poll_interval=None, route_started=False,
):
    """按当前箱子的安全模式等待路线结束。"""
    options = {}
    if on_poll is not None:
        options.update(on_poll=on_poll, poll_interval=poll_interval)
    if route_started:
        options["route_started"] = True
    if wait_mode == "no_radar":
        return wait_until_stopped2(ws, timeout, **options)
    if wait_mode != "radar":
        raise ValueError("wait_mode 必须为 'radar' 或 'no_radar'")
    return wait_until_stopped(ws, timeout, left_flag, right_flag, **options)


def build_standalone_approach_route(scan_pose, box_index=3, point_4=None,
                                    reverse_start_heading=False,
                                    route_type=ROUTE_STRAIGHT):
    """构建扫描结束位姿到对应POINT_4的路线。

    ``route_type`` 默认保留旧调用的直线类型。相机首箱通过专用包装
    函数使用类型2（直线+圆弧），并保留车辆起步时的实际yaw。
    """
    if point_4 is None:
        point_4 = get_point_4_for_box(box_index)
    start_point = tuple(float(value) for value in scan_pose)
    if reverse_start_heading:
        start_point = (
            start_point[0], start_point[1],
            reversed_heading_towards(start_point, point_4),
        )
    return build_route([
        (2, start_point, route_type),
        (4, point_4, route_type),
    ])


def build_camera_current_to_point4_route(current_pose, point_4):
    """相机首箱：按v14规则从当前节点2直线驶向POINT_4。

    节点2保留扫描结束时控制器返回的实际yaw，节点2和节点4的
    TABLE路线类型均为0。不要按两点连线重算yaw，也不要改成类型2。
    """
    return build_standalone_approach_route(
        current_pose, point_4=point_4, route_type=ROUTE_STRAIGHT,
    )


def build_standalone_approach_route_for_task(task: BoxTask, scan_pose):
    """按任务箱号构建独立测试的扫描点到POINT_4路线。"""
    return build_standalone_approach_route(
        scan_pose, box_index=task.box_index,
        point_4=get_point_4_for_box(task.box_index),
    )


def build_fixed_standalone_approach_route(scan_pose, box_index):
    """构建定点独立测试从扫描位到当前箱取货起点的路线。"""
    box_index = int(box_index)
    if box_index == 1:
        start_node, start_point = 4, FIXED_POINT_4
    elif box_index == 2:
        # 独立第2箱从车库/扫描结束位置直接到POINT_7；
        # 不能先去POINT_5，因为POINT_5是完整六箱流程中第1箱返回后的衔接点。
        start_node, start_point = 7, FIXED_POINT_7
    elif box_index in (3, 4, 6):
        start_node, start_point = 13, FIXED_POINT_13
    elif box_index == 5:
        start_node, start_point = 5, POINT_5
    else:
        raise ValueError("定点独立流程只支持第1至第6箱")
    return build_route([
        (2, scan_pose, ROUTE_STRAIGHT),
        (start_node, start_point, ROUTE_STRAIGHT),
    ])


def build_fixed_standalone_pickup_route(box_index, current_pose):
    """构建独立定点测试的一次性直线取货路线。

    独立测试每次都从扫描结束时的实际位姿（节点2）开始，
    经过本箱对应的POINT_4或POINT_7，再到固定箱位。
    该函数只用于独立单箱流程；完整六箱仍使用build_fixed_pickup_route。
    """
    box_index = int(box_index)
    pickup_node, pickup_point = get_fixed_pickup_point(box_index)
    prepoint_node, prepoint = (
        (4, FIXED_POINT_4) if box_index % 2 == 1
        else (7, FIXED_POINT_7)
    )
    start_point = tuple(float(value) for value in current_pose)
    return build_route([
        (2, start_point, ROUTE_STRAIGHT),
        (prepoint_node, prepoint, ROUTE_STRAIGHT),
        (pickup_node, pickup_point, ROUTE_STRAIGHT),
    ])


def build_fixed_first_pickup_route(current_pose):
    """定点第一箱从当前扫描位置经POINT_4连续驶向固定取货点9。"""
    pickup_node, pickup_point = get_fixed_pickup_point(1)
    return build_route([
        (2, current_pose, ROUTE_STRAIGHT),
        (4, FIXED_POINT_4, ROUTE_STRAIGHT),
        (pickup_node, pickup_point, ROUTE_STRAIGHT),
    ])


def build_point4_to_point5_route(current_pose, point_4=POINT_4):
    """构建当前位姿经过POINT_4到POINT_5的路线。"""
    return build_route([
        (2, current_pose, ROUTE_STRAIGHT),
        (4, point_4, ROUTE_LINE_CURVE),
        (5, POINT_5, ROUTE_LINE_CURVE),
    ])


def build_current_to_point5_route(current_pose, point_4=POINT_4):
    """兼容旧调用，构建当前位姿经过POINT_4到POINT_5的路线。"""
    return build_point4_to_point5_route(current_pose, point_4)


def build_direct_point4_to_point5_route(point_4=POINT_4):
    """构建已在POINT_4完成确认后直接驶向POINT_5的路线。"""
    return build_route([
        (4, point_4, ROUTE_LINE_CURVE),
        (5, POINT_5, ROUTE_LINE_CURVE),
    ])


def build_camera_pickup_route(camera_pose, point_4=POINT_4,
                              start_node=4, start_point=None, box_index=1):
    """构建POINT_4->prepoint_5(55)->pickup_point_1(1)全直线路线。

    camera 的动态取货段不使用 fixed 的入口圆弧参数：无论是首排还是
    后续排，POINT_4（或显式传入的入口）到55、55到1都使用类型0。
    """
    if int(start_node) in (5, 13):
        start_node, start_point = _camera_fixed_entry_point(start_node, start_point)
    if start_point is None:
        start_point = point_4
    return build_route([
        (int(start_node), start_point, ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5, ROUTE_STRAIGHT),
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1, ROUTE_STRAIGHT),
    ], verbose=False)


def _camera_fixed_entry_point(entry_node, entry_point=None):
    """规范化 camera 的入口节点为 fixed POINT_5/POINT_13。

    旧版本曾把节点13改写成 POINT_5。新 camera 流程必须保留 fixed 的
    5/13 交替入口，避免把 fixed POINT_13 与旧 camera POINT_13 混用。
    """
    entry_node = int(entry_node)
    if entry_node == 5:
        return 5, POINT_5
    if entry_node == 13:
        return 13, FIXED_POINT_13
    if entry_point is None:
        raise ValueError(f"camera入口节点{entry_node}缺少坐标")
    return entry_node, tuple(float(v) for v in entry_point)


def _camera_entry_label(entry_node):
    """返回 camera 日志中明确的 fixed 入口名称。"""
    entry_node = int(entry_node)
    return f"fixed POINT_{entry_node}" if entry_node in (5, 13) else f"node {entry_node}"


def build_camera_entry_pickup_route(camera_pose, entry_node, entry_point,
                                    box_index=2):
    """相机第二箱/后续箱：入口->动态55->动态1，全程直线。"""
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    return build_route([
        (int(entry_node), entry_point, ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5, ROUTE_STRAIGHT),
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1, ROUTE_STRAIGHT),
    ], verbose=False)


def build_camera_pickup_return_route(camera_pose, entry_node, entry_point):
    """相机取货后：动态1->动态55->入口。"""
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    return build_route([
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1, ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5, ROUTE_LINE_CURVE),
        (int(entry_node), entry_point, ROUTE_LINE_CURVE),
    ], verbose=False)


def build_camera_loading_route(camera_pose, task: BoxTask, include_point20=True,
                               entry_node=5, entry_point=POINT_5):
    """构建取货点1->预备点55->当前排入口->车厢进库路线。

    相机模式的POINT_16->POINT_17保持直线类型0。
    """
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    nodes = [
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1, ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5, ROUTE_STRAIGHT),
        (int(entry_node), entry_point, ROUTE_LINE_CURVE),
        (16, task.point_16, ROUTE_STRAIGHT),
        (17, task.point_17, task.point17_to_18_route_type),
        (18, task.point_18, ROUTE_STRAIGHT),
    ]
    if include_point20:
        nodes.append((20, task.point_20, ROUTE_STRAIGHT))
    return build_route(nodes, fork_height=FORK_UP_HEIGHT, verbose=False)


def build_camera_return_route(task: BoxTask, current_pose,
                              entry_node, entry_point):
    """构建相机模式放货后返回当前排入口点的路线。"""
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    return build_route([
        (20, current_pose, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
        (17, task.point_17, ROUTE_STRAIGHT),
        (16, task.point_16, ROUTE_LINE_CURVE),
        (int(entry_node), entry_point, ROUTE_LINE_CURVE),
    ], verbose=False)


def build_camera_entry_to_point4_route(
    entry_node, entry_point, point_4, intermediate_point_4=None
):
    """构建相机模式从入口到当前排POINT_4的路线。

    第3/5箱需要先经过原始拍照点 ``POINT_4``，再沿地图x方向直线
    到当前排拍照点；其它箱号保持原来的两点路线。
    """
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    nodes = [(int(entry_node), entry_point, ROUTE_LINE_CURVE)]
    if intermediate_point_4 is not None:
        nodes.append((4, tuple(float(v) for v in intermediate_point_4), ROUTE_STRAIGHT))
        nodes.append((4, point_4, ROUTE_STRAIGHT))
    else:
        nodes.append((4, point_4, ROUTE_LINE_CURVE))
    return build_route(nodes, verbose=False)


def build_camera_merged_entry_to_pickup_route(
    camera_pose, entry_node, entry_point, point_4
):
    """构建完整六箱 camera 第2/4/6箱的一次性取货路线。

    这些箱子已经位于上一箱返回的5/13入口，且本排的相机坐标已经
    缓存在 ``CameraRowSession`` 中，因此可以一次下发：
    ``5/13 -> 当前排POINT_4 -> 动态55 -> 动态1``。

    路线类型沿用原分段路线的实际含义：入口到POINT_4为类型2，
    POINT_4到55、55到1为类型0。末节点的类型不参与后续路段，仍
    写成类型0以保持旧路线节点接口的一致性。
    """
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    return build_route([
        (int(entry_node), entry_point, ROUTE_LINE_CURVE),
        (4, tuple(float(v) for v in point_4), ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5,
         ROUTE_STRAIGHT),
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1,
         ROUTE_STRAIGHT),
    ], verbose=False)


def build_fixed_pickup_route(box_index):
    """构建定点模式的取货路线。

    完整 fixed 多箱流程中，第2箱起点是上一箱进库路线的入口点；
    当前箱再根据奇偶经过对应的固定预备点（奇数4、偶数7）到箱位。
    三排两列入口序列为5/13/5/13/5。第1箱仍为4->9。
    """
    box_index = int(box_index)
    pickup_node, pickup_point = get_fixed_pickup_point(box_index)
    if box_index == 1:
        return build_route([
            (4, FIXED_POINT_4, ROUTE_STRAIGHT),
            (pickup_node, pickup_point, ROUTE_STRAIGHT),
        ])

    # 取货车辆位于上一箱返回后的进库入口。入口分配统一复用
    # get_fixed_loading_entry，集中维护三排两列入口规则。
    entry_node, entry_point = get_fixed_loading_entry(box_index - 1)
    prepoint_node, prepoint = (
        (4, FIXED_POINT_4) if box_index % 2 == 1
        else (7, FIXED_POINT_7)
    )
    return build_route([
        (entry_node, entry_point, ROUTE_LINE_CURVE),
        (prepoint_node, prepoint, ROUTE_STRAIGHT),
        (pickup_node, pickup_point, ROUTE_STRAIGHT),
    ])


def get_fixed_loading_entry(box_index, full_multi_box_workflow=False):
    """返回定点进库路线使用的入口节点和坐标。

    三排两列完整六箱流程按箱号奇偶选择入口。
    """
    box_index = int(box_index)
    return (5, POINT_5) if box_index % 2 else (13, FIXED_POINT_13)


def build_fixed_loading_route(box_index, task: BoxTask, include_point20=True,
                              full_multi_box_workflow=False):
    """构建定点模式取货后进库路线。

    固定箱位到预备点为直线，预备点到入口点为圆弧。
    """
    pickup_node, pickup_point = get_fixed_pickup_point(box_index)
    if int(box_index) % 2 == 0:
        prepoint_node, prepoint = 7, FIXED_POINT_7
    else:
        prepoint_node, prepoint = 4, FIXED_POINT_4

    entry_node, entry_point = get_fixed_loading_entry(
        box_index, full_multi_box_workflow
    )
    nodes = [
        (pickup_node, pickup_point, ROUTE_STRAIGHT),
        # 固定箱位->预备点走直线；预备点->POINT_5/POINT_13走圆弧。
        (prepoint_node, prepoint, ROUTE_LINE_CURVE),
        (entry_node, entry_point, ROUTE_LINE_CURVE),
        # 预备点->POINT_5/POINT_13、POINT_5/POINT_13->POINT_16为圆弧；
        # POINT_16->POINT_17必须直线。路线类型记录在当前节点上。
        (16, task.point_16, ROUTE_STRAIGHT),
        (17, task.point_17, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
    ]
    if include_point20:
        nodes.append((20, task.point_20, ROUTE_STRAIGHT))
    return build_route(
        _apply_fixed_loading_route_headings(nodes),
        fork_height=FORK_UP_HEIGHT,
    )


def build_fixed_loading_route1(box_index, task: BoxTask,
                               full_multi_box_workflow=False):
    """构建定点模式进库路线1：箱位->预备点->POINT_5/POINT_13。"""
    pickup_node, pickup_point = get_fixed_pickup_point(box_index)
    if int(box_index) % 2 == 0:
        prepoint_node, prepoint = 7, FIXED_POINT_7
    else:
        prepoint_node, prepoint = 4, FIXED_POINT_4
    entry_node, entry_point = get_fixed_loading_entry(
        box_index, full_multi_box_workflow
    )
    return build_route([
        (pickup_node, pickup_point, ROUTE_STRAIGHT),
        (prepoint_node, prepoint, ROUTE_LINE_CURVE),
        (entry_node, entry_point, ROUTE_LINE_CURVE),
    ], fork_height=FORK_UP_HEIGHT)


def build_fixed_loading_route2(box_index, task: BoxTask, include_point20=True,
                               full_multi_box_workflow=False):
    """构建定点模式进库路线2；恢复经过POINT_17的连续路线。"""
    entry_node, entry_point = get_fixed_loading_entry(
        box_index, full_multi_box_workflow
    )
    nodes = [
        (entry_node, entry_point, ROUTE_LINE_CURVE),
        (16, task.point_16, ROUTE_STRAIGHT),
    ]
    # 定点模式进库路线2恢复为入口->16->17->18；16->17和17->18
    # 均使用直线类型0。
    nodes.append((17, task.point_17, ROUTE_STRAIGHT))
    nodes.append((18, task.point_18, ROUTE_STRAIGHT))
    if include_point20:
        nodes.append((20, task.point_20, ROUTE_STRAIGHT))
    return build_route(
        _apply_fixed_loading_route_headings(nodes), fork_height=FORK_UP_HEIGHT
    )


def build_camera_loading_route2(box_index, task: BoxTask, include_point20=True):
    """构建相机模式进库路线2。

    路线的运动参数和入口坐标均沿用 fixed ``loading_route2``。
    camera 只替换取货区的 POINT_4 与动态 55/1 点；这里统一使用
    fixed POINT_5/POINT_13 交替入口。
    动态取货点已经在前一条 ``1->55->入口`` 路线中完成，这里只负责
    入口到 16->17->18->20 的进库段。
    """
    entry_node, entry_point = _camera_fixed_entry_point(
        *get_camera_loading_entry(box_index)
    )
    nodes = [
        (entry_node, entry_point, ROUTE_LINE_CURVE),
        (16, task.point_16, ROUTE_STRAIGHT),
        (17, task.point_17, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
    ]
    if include_point20:
        nodes.append((20, task.point_20, ROUTE_STRAIGHT))
    return build_route(
        _apply_fixed_loading_route_headings(nodes), fork_height=FORK_UP_HEIGHT,
        verbose=False,
    )


def build_camera_loading_route1(camera_pose, entry_node, entry_point):
    """构建相机取货后的 v14 回退路线 1->55->fixed 5/13。"""
    entry_node, entry_point = _camera_fixed_entry_point(entry_node, entry_point)
    return build_route([
        (int(CONFIG["pickup_point_1_node_id"]), camera_pose.pickup_point_1, ROUTE_STRAIGHT),
        (int(CONFIG["prepoint_5_node_id"]), camera_pose.prepoint_5, ROUTE_LINE_CURVE),
        (int(entry_node), entry_point, ROUTE_LINE_CURVE),
    ], fork_height=FORK_UP_HEIGHT, verbose=False)


def build_loading_route(task: BoxTask):
    """构建一次性下发的POINT_5到POINT_20进库路线。"""
    point5_to_16_route_type = ROUTE_LINE_CURVE
    return build_route([
        (5, POINT_5, point5_to_16_route_type),
        (16, task.point_16, task.point16_to_17_route_type),
        (17, task.point_17, task.point17_to_18_route_type),
        (18, task.point_18, ROUTE_STRAIGHT),
        (20, task.point_20, ROUTE_STRAIGHT),
    ])


def build_loading_to_point18_route(task: BoxTask):
    """构建第一箱从POINT_5到POINT_18的路线。"""
    return build_route([
        (5, POINT_5, ROUTE_LINE_CURVE),
        (16, task.point_16, task.point16_to_17_route_type),
        (17, task.point_17, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
    ])


def print_first_box_loading_route(task: BoxTask):
    """兼容现场调试入口，打印首箱5->16->17->18及18->20 PID说明。"""
    print("首箱进库路线：POINT_5->POINT_16->POINT_17->POINT_18")
    for name, point in (("POINT_5", POINT_5), ("POINT_16", task.point_16),
                        ("POINT_17", task.point_17), ("POINT_18", task.point_18),
                        ("POINT_20", task.point_20)):
        print(
            f"{name}: x={point[0]:.4f}, y={point[1]:.4f}, "
            f"yaw_rad={point[2]:.6f}, yaw_deg={math.degrees(point[2]):.3f}"
        )
    print("POINT_18->POINT_20(右墙PID), distance=%.3fm" %
          _point18_to_point20_distance())


def build_return_to_point5_route(task: BoxTask, current_pose, point_4=POINT_4):
    """构建放货后一次性返回POINT_4的完整TABLE路线。"""
    return build_route([
        (20, current_pose, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
        (17, task.point_17, ROUTE_STRAIGHT),
        (16, task.point_16, ROUTE_LINE_CURVE),
        (5, POINT_5, ROUTE_LINE_CURVE),
        (4, point_4, ROUTE_STRAIGHT),
    ])


def build_fixed_return_route(box_index, task: BoxTask, current_pose,
                             finish_at_point4=False):
    """构建定点模式按进库路线反向返回的路线。

    独立第六箱可在返回POINT_13后继续到固定POINT_4；完整六箱的
    第六箱仍由现有最终返回逻辑负责，不使用这个开关。

    返回时只反转节点顺序，保留每个节点原有的姿态。TABLE路线本身
    按节点顺序执行出库，不需要再根据返回方向重算或额外反转yaw。
    """
    nodes = [
        (20, current_pose, ROUTE_STRAIGHT),
        (18, task.point_18, ROUTE_STRAIGHT),
        (17, task.point_17, ROUTE_STRAIGHT),
        (16, task.point_16, ROUTE_LINE_CURVE),
    ]
    destination = (get_fixed_loading_entry(box_index),)
    for node_id, point in destination:
        nodes.append((node_id, point, ROUTE_LINE_CURVE))
    if finish_at_point4:
        nodes.append((4, FIXED_POINT_4, ROUTE_LINE_CURVE))
    return build_route(nodes)


def build_fixed_final_return_route(current_pose, start_x, verbose=True):
    """构建第六箱降叉后直接返回起始X坐标的两点路线。"""
    current_pose = tuple(float(value) for value in current_pose)
    target_pose = (float(start_x), current_pose[1], current_pose[2])
    target_node_id = int(CONFIG.get("fixed_final_return_node_id", 57))
    return build_route([
        (20, current_pose, ROUTE_STRAIGHT),
        (target_node_id, target_pose, ROUTE_STRAIGHT),
    ], verbose=verbose)


def build_point5_to_point4_route(current_pose, point_4=POINT_4):
    """构建从POINT_5返回POINT_4的路线。"""
    return build_route([
        (5, current_pose, ROUTE_LINE_CURVE),
        (4, point_4, ROUTE_LINE_CURVE),
    ])


def build_standalone_loading_route(task: BoxTask):
    """构建独立测试一次性下发的POINT_5到POINT_20进库路线。"""
    return build_loading_route(task)


def _return_box_to_point_4(ws, task, timeout, y_distance=None, point_4=POINT_4,
                           box_index=None, recorder=None,
                           final_return_start_pose=None, current_pose=None):
    """降叉后执行当前模式对应的完整返回路线。"""
    box_index = box_index or task.box_index
    if current_pose is None:
        current_pose_data = _read_pose_with_context(
            ws, f"第{box_index}箱返回路线开始前"
        )
        current_pose = (
            current_pose_data["x"],
            current_pose_data["y"],
            current_pose_data["yaw"],
        )
    else:
        current_pose = tuple(float(value) for value in current_pose)
    fixed_flow = use_fixed_pickup_flow()
    camera_flow = use_camera_pickup_flow()
    final_return = (
        (fixed_flow or camera_flow) and int(box_index) == 6
        and final_return_start_pose is not None
    )
    final_target_pose = None
    if final_return:
        final_target_pose = (
            float(final_return_start_pose[0]),
            current_pose[1],
            current_pose[2],
        )
        route_writes = build_fixed_final_return_route(
            current_pose, final_return_start_pose[0], verbose=not camera_flow
        )
        route_name = "第六箱当前点->起始X位置57"
        if camera_flow:
            _print_camera_route(route_name, route_writes)
    elif fixed_flow:
        standalone_final_return = (
            int(box_index) == 6 and final_return_start_pose is None
        )
        route_writes = build_fixed_return_route(
            box_index, task, current_pose,
            finish_at_point4=standalone_final_return,
        )
        return_entry_node = get_fixed_loading_entry(box_index)[0]
        route_name = {
            1: "20->18->17->16->5",
            2: "20->18->17->16->13",
            3: "20->18->17->16->5",
            4: "20->18->17->16->13",
            5: "20->18->17->16->5",
            6: "20->18->17->16->13",
        }[int(box_index)]
        if standalone_final_return:
            route_name = "20->18->17->16->13->4"
        elif int(box_index) != 6:
            route_name = f"20->18->17->16->{return_entry_node}"
    elif camera_flow and not final_return:
        entry_node, entry_point = get_camera_loading_entry(box_index)
        route_writes = build_camera_return_route(
            task, current_pose, entry_node, entry_point
        )
        route_name = f"20->18->17->16->{entry_node}"
        _print_camera_route(
            f"第{box_index}箱 返回（{_camera_entry_label(entry_node)}）",
            route_writes,
        )
    elif not final_return:
        route_writes = build_return_to_point5_route(task, current_pose, point_4)
        route_name = "20->18->17->16->5->4"
    else:
        # final_return 已在首个分支构造当前POINT_20->节点57路线。
        route_writes = build_fixed_final_return_route(
            current_pose, final_return_start_pose[0], verbose=not camera_flow
        )
        route_name = "第六箱当前点->起始X位置57"
    if fixed_flow:
        if final_return:
            set_fixed_final_return_parameters(ws)
        else:
            set_fixed_return_parameters(ws)
    elif final_return:
        set_camera_final_return_parameters(ws)
    elif camera_flow:
        set_camera_return_parameters(ws)
    else:
        set_return_motion_parameters(ws)
    actual = _execute_route(
        ws, route_writes, timeout, task.wait_mode,
        task.wait_left_flag, task.wait_right_flag,
        box_index=box_index,
        phase=("camera_final_return" if (camera_flow and final_return) else
               ("camera_return" if camera_flow else "return")),
        route_name=route_name,
        recorder=recorder,
    )
    if recorder is not None:
        camera_entry_node = (
            get_camera_loading_entry(box_index)[0] if camera_flow else None
        )
        destination = (
            "动态起始X位置57" if final_return else
            "固定POINT_4" if fixed_flow and int(box_index) == 6 and final_return_start_pose is None else
            ("POINT_5" if (get_fixed_loading_entry(box_index)[0] if fixed_flow
                            else camera_entry_node) == 5 else
             "POINT_13" if (get_fixed_loading_entry(box_index)[0] if fixed_flow
                             else camera_entry_node) == 13
             else "固定POINT_4")
            if (fixed_flow or camera_flow) else "POINT_4"
        )
        if camera_flow and not final_return:
            destination = _camera_entry_label(camera_entry_node)
        recorder.record_event(
            "return_point4", box_index=box_index,
        phase=("camera_return" if camera_flow and not final_return else
               ("camera_final_return" if camera_flow else "return")),
            planned=(final_target_pose if final_return else
                     FIXED_POINT_4 if fixed_flow and int(box_index) == 6 and final_return_start_pose is None else
                     POINT_5 if (fixed_flow or camera_flow) and
                     (get_fixed_loading_entry(box_index)[0] if fixed_flow
                      else get_camera_loading_entry(box_index)[0]) == 5
                     else FIXED_POINT_13
                     if (fixed_flow or camera_flow) else point_4),
            actual=actual,
            message=f"返回{destination}，最终实际位姿已记录",
        )
    return y_distance


def run_standalone_box_workflow(ws, task: BoxTask, scan_pose, timeout=ROUTE_TIMEOUT,
                                recorder=None, skip_first_box_pid=False):
    """兼容入口：旧独立单箱流程已移除。"""
    raise RuntimeError("旧流程已移除：run_standalone_box_workflow 仅保留兼容入口")
    if task.box_index not in (1, 2, 3, 4, 5, 6):
        raise ValueError("独立流程只支持第一至第六箱")
    # 这个开关只约束 fixed 独立流程。camera 已统一走 fixed
    # loading_route2 到 POINT_20，从不执行首箱右墙 PID。
    if task.box_index == 1 and use_fixed_pickup_flow() and not skip_first_box_pid:
        raise ValueError("独立第一箱必须明确设置skip_first_box_pid=True")
    if task.box_index >= 3:
        print(
            f"独立第{task.box_index}箱无前序实际中点，使用扫描理论基准生成路线。"
        )

    point_4 = get_point_4_for_box(task.box_index)
    print_point_4_for_box(task.box_index, point_4)
    if recorder is not None:
        recorder.record_box_plan(task.box_index, (task.box_index - 1) // 2 + 1,
                                 point_4, task)
        recorder.start_box(task.box_index)
    camera_pose = None
    camera_session = CameraRowSession() if use_camera_pickup_flow() else None
    loading_end_pose = None
    if use_camera_pickup_flow():
        # 独立测试同样遵循c9握手：到达4点后发送一次ok再取动态点位。
        set_camera_approach_parameters(ws)
        approach_route = build_camera_current_to_point4_route(scan_pose, point_4)
        _print_camera_route(f"第{task.box_index}箱 到拍照点4", approach_route)
        _execute_route(
            ws, approach_route,
            timeout, task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index,
            phase=("camera_approach" if use_camera_pickup_flow() else "approach"),
            route_name="当前点->4",
            recorder=recorder,
        )
        camera_pose = wait_for_camera_row_pose(task.box_index, camera_session)
    elif use_fixed_pickup_flow():
        # 独立fixed测试的取货路线一次性从扫描实际位置（节点2）
        # 经过POINT_4/POINT_7到固定箱位；不再先单独发送到5或13。
        pass
    else:
        set_AGV_vel(ws, "fast")
        _execute_route(
            ws, build_standalone_approach_route(scan_pose, task.box_index, point_4),
            timeout, task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="approach", route_name="当前点->4",
            recorder=recorder,
        )
        wait_for_point_4_confirmation(task.box_index)
    if use_fixed_pickup_flow():
        set_fixed_pickup_parameters(ws)
        pickup_node, pickup_point = get_fixed_pickup_point(task.box_index)
        # 六个独立箱统一从扫描结束实际位姿节点2出发；
        # 完整六箱流程不经过此函数，因此其取货路线不受影响。
        pickup_route = build_fixed_standalone_pickup_route(
            task.box_index, current_pose=scan_pose
        )
        _execute_route(
            ws, pickup_route, timeout, task.wait_mode, task.wait_left_flag,
            task.wait_right_flag, box_index=task.box_index,
            phase="fixed_pickup", route_name={
                1: "当前点->4->9", 2: "当前点->7->10", 3: "当前点->4->6",
                4: "当前点->7->11", 5: "当前点->4->8", 6: "当前点->7->12",
            }[task.box_index], recorder=recorder,
        )
        _raise_fork_after_pickup(ws, task.box_index)
    elif camera_pose is None:
        # 手动取货后人员可能移动了车辆，必须重新读取实际位姿，
        # 再发送“当前新位置->POINT_4->POINT_5”，不能直接使用4->5。
        pickup_pose = _pose_tuple(
            _read_pose_with_context(ws, f"第{task.box_index}箱手动取货后")
        )
        set_point4_to_point5_motion_parameters(ws)
        _execute_route(
            ws, build_point4_to_point5_route(pickup_pose, point_4), timeout,
            task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="pickup",
            route_name="当前新位置->4->5",
            recorder=recorder,
        )
        _raise_fork_after_pickup(ws, task.box_index)
    else:
        entry_node, entry_point = get_camera_loading_entry(task.box_index)
        set_camera_pickup_parameters(ws)
        # 独立流程与完整六箱流程一致：每个箱子都从对应排 POINT_4
        # 执行 4->55->1，入口 5/13 只用于取货后回退。
        pickup_route = build_camera_pickup_route(
            camera_pose, point_4, box_index=task.box_index
        )
        pickup_route_name = "4->55->1"
        pickup_label = "camera POINT_4"
        _print_camera_route(
            f"第{task.box_index}箱 取货（{pickup_label}）", pickup_route
        )
        _execute_route(
            ws, pickup_route, timeout,
            task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="camera_pickup",
            route_name=pickup_route_name,
            recorder=recorder,
        )
        _raise_fork_after_pickup(ws, task.box_index)
        set_camera_pickup_return_parameters(ws)
        pickup_return = build_camera_loading_route1(camera_pose, entry_node, entry_point)
        _print_camera_route(
            f"第{task.box_index}箱 取货后返回（{_camera_entry_label(entry_node)}）",
            pickup_return,
        )
        _execute_route(ws, pickup_return, timeout, task.wait_mode,
                       task.wait_left_flag, task.wait_right_flag,
                       box_index=task.box_index, phase="camera_loading_route1",
                       route_name=f"1->55->{entry_node}", recorder=recorder)

    if use_fixed_pickup_flow():
        set_fixed_loading_route1_parameters(ws)
        entry_node, _entry_point = get_fixed_loading_entry(task.box_index)
        _execute_route(
            ws, build_fixed_loading_route1(task.box_index, task),
            timeout, task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="loading_route1",
            route_name=(
                f"{get_fixed_pickup_point(task.box_index)[0]}->"
                f"{4 if task.box_index % 2 else 7}->{entry_node}"
            ), recorder=recorder,
        )
        set_fixed_loading_route2_parameters(ws)
        loading_end_pose = _execute_route(
            ws, build_fixed_loading_route2(
                task.box_index, task, include_point20=True
            ),
            timeout, task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="loading_route2",
            route_name=(
                f"{entry_node}->16->17->18->20"
            ), recorder=recorder,
        )
    elif camera_pose is None:
        loading_end_pose = _execute_route(
            ws, build_standalone_loading_route(task), timeout,
            task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="loading", route_name="5->16->17->18->20",
            recorder=recorder,
        )
    else:
        entry_node, _entry_point = get_camera_loading_entry(task.box_index)
        set_camera_loading_route2_parameters(ws)
        loading_route = build_camera_loading_route2(
            task.box_index, task, include_point20=True,
        )
        _print_camera_route(
            f"第{task.box_index}箱 进库（{_camera_entry_label(entry_node)}）",
            loading_route,
        )
        loading_end_pose = _execute_route(
            ws, loading_route,
            timeout, task.wait_mode, task.wait_left_flag, task.wait_right_flag,
            box_index=task.box_index, phase="camera_loading_route2",
            route_name=f"{entry_node}->16->17->18->20", recorder=recorder,
        )

    if CONFIG["emergency_stop"] == 1:
        raise RuntimeError("AGV已经紧急停车，等待人工处理。")

    _lower_fork_after_unload(ws, task.box_index)
    actual_pose, pose_source = _read_pose_after_unload(
        ws, task.box_index, fallback_pose=loading_end_pose
    )
    if recorder is not None:
        recorder.record_event("unload_completed", box_index=task.box_index,
                              phase="unload", actual=actual_pose,
                              planned=task.point_20,
                              message=f"放货降叉完成；位姿来源={pose_source}")
        _record_fixed_placed_box(recorder, task, task.box_index, actual_pose)
        if use_camera_pickup_flow():
            _record_camera_placed_box(
                recorder, task, task.box_index, actual_pose, camera_pose,
                final_return_start_pose=(scan_pose if task.box_index == 6 else None),
            )
    if use_fixed_pickup_flow() or use_camera_pickup_flow():
        _print_point20_deviation(task.box_index, task.point_20, actual_pose,
                                 pose_source=pose_source)
    y_distance = _return_box_to_point_4(
        ws, task, timeout, point_4=point_4, box_index=task.box_index
        , recorder=recorder, current_pose=actual_pose,
        final_return_start_pose=(scan_pose if use_camera_pickup_flow()
                                 and task.box_index == 6 else None),
    )
    if recorder is not None:
        recorder.finish_box(task.box_index, actual=actual_pose)
    print(f"独立第{task.box_index}个箱子流程完成。")
    return y_distance

def move_from_current_to_points(
    ws,
    point_20=None,
    point_18=None,
    point_17=None,
    point_16=None,
    timeout=ROUTE_TIMEOUT,
    target_distance=None,
    adjust_distance=None,
    measure_adjust_distance=True,
    approach_mode="right_wall_pid",
    point16_to_17_route_type=ROUTE_STRAIGHT,
    point17_to_18_route_type=ROUTE_STRAIGHT,
    wait_mode="radar",
    wait_left_flag=True,
    wait_right_flag=False,
    task_index=1,
    point_4=POINT_4,
    recorder=None,
    camera_pose=None,
    camera_session=None,
    full_multi_box_workflow=False,
    return_pose=False):
    # 检查必须的点位
    if point_20 is None or point_18 is None or point_17 is None or point_16 is None:
        raise ValueError("必须提供 point_20, point_18, point_17, point_16 坐标")
    
    try:
        camera_flow = use_camera_pickup_flow() or camera_pose is not None
        # 显式传入camera_pose时优先走相机流程；fixed仅在没有动态坐标时生效。
        fixed_flow = use_fixed_pickup_flow() and camera_pose is None
        merged_camera_flow = (
            camera_flow and full_multi_box_workflow and
            camera_session is not None and task_index in (2, 4, 6)
        )
        if merged_camera_flow:
            # 第2/4/6箱已经由同排的第1/3/5箱取得相机坐标；从上一箱
            # 返回的5/13入口一次性发送到当前排POINT_4、动态55和1点。
            camera_pose = camera_session.get(task_index)
            if camera_pose is None:
                raise RuntimeError(
                    f"第{task_index}箱缺少已缓存的相机整排坐标，"
                    "不能合并发送入口->POINT_4->55->1路线"
                )
        # 定点模式第2～6箱的取货路线起点是固定POINT_5/POINT_13，
        # 不需要额外读取当前位姿；第1箱和manual流程仍保留原读取。
        need_current_pose = task_index == 1 or (not camera_flow and not fixed_flow)
        current_pose = None
        if need_current_pose:
            current_pose_data = _read_pose_with_context(
                ws, f"第{task_index}箱开始前"
            )
            current_pose = (
                current_pose_data["x"],
                current_pose_data["y"],
                current_pose_data["yaw"]
            )
        if not camera_flow and not fixed_flow:
            set_AGV_vel(ws, "fast")
        # 定点第一箱不再单独发送当前点->4；下面会使用pickup参数一次
        # 下发当前点->4->9。manual/camera仍保持原有进场路线。
        if task_index == 1 and fixed_flow:
            pass
        elif task_index == 1 or (not camera_flow and not fixed_flow):
            route_to_pickup = (
                build_camera_current_to_point4_route(current_pose, point_4)
                if camera_flow else build_route([
                    (2, current_pose, ROUTE_STRAIGHT),
                    (4, point_4, ROUTE_STRAIGHT),
                ], verbose=not camera_flow)
            )
            if fixed_flow:
                set_fixed_approach_parameters(ws)
            elif camera_flow:
                set_camera_approach_parameters(ws)
            if camera_flow:
                _print_camera_route(f"第{task_index}箱 到拍照点4", route_to_pickup)
            _execute_route(
                ws, route_to_pickup, timeout, wait_mode, wait_left_flag,
                wait_right_flag, box_index=task_index,
                phase=("camera_approach" if camera_flow else "approach"),
                route_name="当前点->4", recorder=recorder,
            )
            if not camera_flow:
                wait_for_point_4_confirmation(task_index)
        elif camera_flow and not merged_camera_flow:
            approach_entry = get_camera_approach_entry(task_index)
            if approach_entry is None:
                raise RuntimeError("相机模式非首箱缺少上一箱 fixed 入口拍照点")
            entry_node, entry_point = approach_entry
            set_camera_approach_parameters(ws)
            # 第3/5箱跨排时沿用现场约定，先经过原始 POINT_4 再直线
            # 到当前排 POINT_4；同排第2/4/6箱只需入口直接到本排4点。
            intermediate_point_4 = POINT_4 if task_index in (3, 5) else None
            approach_route = build_camera_entry_to_point4_route(
                entry_node, entry_point, point_4,
                intermediate_point_4=intermediate_point_4,
            )
            _print_camera_route(
                f"第{task_index}箱 到拍照点4",
                approach_route,
            )
            _execute_route(
                ws, approach_route, timeout, wait_mode, wait_left_flag, wait_right_flag,
                box_index=task_index, phase="camera_approach",
                route_name=f"{entry_node}->4", recorder=recorder,
            )

        if camera_flow and camera_pose is None:
            camera_pose = (
                wait_for_camera_row_pose(task_index, camera_session)
                if camera_session is not None else wait_for_camera_pickup_pose(task_index)
            )

        loading_task = BoxTask(
            point_20, point_18, point_17, point_16,
            point16_to_17_route_type=point16_to_17_route_type,
            point17_to_18_route_type=point17_to_18_route_type,
        )
        roi_telemetry.task(loading_task, task_index)
        loading_end_pose = None

        if fixed_flow:
            set_fixed_pickup_parameters(ws)
            pickup_route = (
                    build_fixed_first_pickup_route(current_pose)
                    if task_index == 1
                    else build_fixed_pickup_route(task_index)
            )
            if task_index == 1:
                pickup_route_name = "当前点->4->9"
            else:
                pickup_route_name = "->".join(
                    str(row[0]) for row in _route_point_rows(pickup_route)
                )
            _execute_route(
                ws, pickup_route, timeout,
                wait_mode, wait_left_flag, wait_right_flag,
                box_index=task_index, phase="fixed_pickup",
                route_name=pickup_route_name, recorder=recorder,
            )
            _raise_fork_after_pickup(ws, task_index)
        elif camera_pose is None:
            # 人工在POINT_4取货后车辆位置可能发生变化；重新读取位姿，
            # 发送当前新位置->POINT_4->POINT_5。
            pickup_pose = _pose_tuple(
                _read_pose_with_context(ws, f"第{task_index}箱手动取货后")
            )
            set_point4_to_point5_motion_parameters(ws)
            _execute_route(
                ws, build_point4_to_point5_route(pickup_pose, point_4), timeout,
                wait_mode, wait_left_flag, wait_right_flag, box_index=task_index,
                phase="pickup", route_name="当前新位置->4->5", recorder=recorder,
            )
            _raise_fork_after_pickup(ws, task_index)
        else:
            # v14 camera 结构：每个箱子都在当前排 POINT_4 取货；
            # fixed 5/13 只用于取货后回退和后续 loading_route2。
            pickup_start_node, pickup_start_point = 4, point_4
            entry_node, entry_point = get_camera_loading_entry(task_index)
            set_camera_pickup_parameters(ws)
            if merged_camera_flow:
                approach_entry = get_camera_approach_entry(task_index)
                if approach_entry is None:
                    raise RuntimeError(
                        f"第{task_index}箱缺少合并路线的上一箱入口"
                    )
                pickup_route = build_camera_merged_entry_to_pickup_route(
                    camera_pose, approach_entry[0], approach_entry[1], point_4
                )
                pickup_route_name = f"{approach_entry[0]}->4->55->1"
            else:
                pickup_route = build_camera_pickup_route(
                    camera_pose, pickup_start_point, box_index=task_index
                )
                pickup_route_name = "4->55->1"
            pickup_log_node = entry_node if merged_camera_flow else pickup_start_node
            _print_camera_route(
                f"第{task_index}箱 取货（{_camera_entry_label(pickup_log_node)}）",
                pickup_route,
            )
            _execute_route(
                ws, pickup_route, timeout,
                wait_mode, wait_left_flag, wait_right_flag, box_index=task_index,
                phase="camera_pickup", route_name=pickup_route_name, recorder=recorder,
            )
            _raise_fork_after_pickup(ws, task_index)

            set_camera_pickup_return_parameters(ws)
            pickup_return = build_camera_loading_route1(
                camera_pose, entry_node, entry_point
            )
            _print_camera_route(
                f"第{task_index}箱 取货后返回（{_camera_entry_label(entry_node)}）",
                pickup_return,
            )
            _execute_route(
                ws, pickup_return, timeout,
                wait_mode, wait_left_flag, wait_right_flag,
                box_index=task_index, phase="camera_loading_route1",
                route_name=f"1->55->{entry_node}", recorder=recorder,
            )

        if CONFIG["emergency_stop"] == 1:
            print("AGV已经紧急停车，等待人工处理。")
            return

        # set_AGV_vel(ws, "slow")
        # # 告知camera已到达
        # runtime.publish_navigation_status("ok")

        # # 等待camera取货
        # print("等待收到ROS控制消息...")
        # runtime.spin_once()
        # print("收到ROS控制消息，开始执行路线。")
        
        # set_fork_height(ws, 0.04)
        # wait_for_fork(ws, 10, 0.04)

        if fixed_flow:
            entry_node, _entry_point = get_fixed_loading_entry(
                task_index, full_multi_box_workflow
            )
            loading_route1_name = {
                1: "9->4", 2: "10->7", 3: "6->4",
                4: "11->7", 5: "8->4", 6: "12->7",
            }[task_index] + f"->{entry_node}"
            set_fixed_loading_route1_parameters(ws)
            _execute_route(
                ws,
                build_fixed_loading_route1(
                    task_index, loading_task, full_multi_box_workflow
                ),
                timeout, wait_mode, wait_left_flag, wait_right_flag,
                box_index=task_index, phase="loading_route1",
                route_name=loading_route1_name, recorder=recorder,
            )
            set_fixed_loading_route2_parameters(ws)
            fixed_first_box_use_pid = bool(
                CONFIG.get("fixed_first_box_use_pid", False)
            )
            include_point20 = task_index != 1 or not fixed_first_box_use_pid
            loading_route_actual = _execute_route(
                ws,
                build_fixed_loading_route2(
                    task_index,
                    loading_task,
                    include_point20=include_point20,
                    full_multi_box_workflow=full_multi_box_workflow,
                ),
                timeout, wait_mode, wait_left_flag, wait_right_flag,
                box_index=task_index, phase="loading_route2",
                route_name=(
                    f"{entry_node}->16->17->18"
                    + ("" if not include_point20 else "->20")
                ), recorder=recorder,
            )
            if include_point20:
                loading_end_pose = loading_route_actual
            # 只有配置启用时，第一箱才会在18点之后使用PID；
            # PID前恢复同一组进库参数。
            if task_index == 1 and fixed_first_box_use_pid:
                set_fixed_loading_route2_parameters(ws)
        elif camera_pose is not None:
            entry_node, _entry_point = get_camera_loading_entry(task_index)
            set_camera_loading_route2_parameters(ws)
            loading_route = build_camera_loading_route2(
                task_index, loading_task, include_point20=True,
            )
            _print_camera_route(f"第{task_index}箱 进库路线2", loading_route)
            loading_route_actual = _execute_route(
                ws, loading_route, timeout, wait_mode, wait_left_flag,
                wait_right_flag, box_index=task_index,
                phase="camera_loading_route2",
                route_name=f"{entry_node}->16->17->18->20",
                recorder=recorder,
            )
            loading_end_pose = loading_route_actual
        elif task_index == 1:
            set_loading_motion_parameters(ws)
            _execute_route(
                ws, build_loading_to_point18_route(loading_task), timeout,
                wait_mode, wait_left_flag, wait_right_flag, box_index=task_index,
                phase="loading", route_name="5->16->17->18", recorder=recorder,
            )
            # PID 18->20 仍保持同一组进库参数。
            set_loading_motion_parameters(ws)
        else:
            set_loading_motion_parameters(ws)
            loading_end_pose = _execute_route(
                ws, build_loading_route(loading_task), timeout,
                wait_mode, wait_left_flag, wait_right_flag, box_index=task_index,
                phase="loading", route_name="5->16->17->18->20", recorder=recorder,
            )

        if CONFIG["emergency_stop"] == 1:
            print("AGV已经紧急停车，等待人工处理。")

        if measure_adjust_distance:
            # 只在第一个货箱测量一次，后续货箱复用这个回程基准。
            i = 0
            adjust_distance = 0.0
            while True:
                results = calc_LR_Distance(left_flag=False, right_flag=True)
                if results['right']['exists']:
                    if (results['right']['min_distance'] is not None) and (results['right']['max_distance'] is not None):
                        adjust_distance += ((results['right']['min_distance'] + results['right']['max_distance']) / 2.0)
                        i += 1
                        if i == 3:
                            adjust_distance = adjust_distance / 3.0
                            break

        if task_index == 1 and not fixed_flow and camera_pose is None:
            if target_distance is None:
                target_distance = CONFIG["right_wall_target_distance"]
            pid_token = None
            if recorder is not None:
                pid_token = recorder.start_route(
                    task_index, "loading", "18->20 PID",
                    route_nodes=[18, 20], planned=point_20,
                )
            try:
                if fixed_flow:
                    set_fixed_loading_route2_parameters(ws)
                drive_to_point_with_right_wall(
                    ws, point_20[0], target_distance=target_distance,
                )
                # PID到达与实际位姿打印解耦；位姿回读失败不否定已完成的PID动作。
                actual = _try_print_actual_pose(ws, task_index, "PID到达POINT_20")
                if actual is not None:
                    loading_end_pose = actual
                if recorder is not None:
                    recorder.finish_route(pid_token, actual=actual)
            except BaseException as exc:
                if recorder is not None and pid_token is not None:
                    recorder.finish_route(
                        pid_token,
                        status="interrupted" if isinstance(exc, KeyboardInterrupt) else "failed",
                        message=str(exc),
                    )
                raise

        if return_pose:
            return adjust_distance, loading_end_pose
        return adjust_distance
        
    except BaseException as exc:
        print(f"路线执行失败：{exc}")
        if recorder is not None:
            recorder.record_exception(exc, box_index=task_index, phase="route")
        raise


def _run_one_box_cycle(
    ws, task: BoxTask, timeout=ROUTE_TIMEOUT, task_index=1,
    adjust_distance=None,
    pickup_point_4=POINT_4,
    return_point_4=POINT_4,
    wait_for_next_confirmation=True,
    recorder=None,
    final_return_start_pose=None,
    full_multi_box_workflow=False,
    camera_session=None,
):
    """执行一个货箱周期，并返回首箱测得的回程基准和放箱后的实际位置。"""
    get_point_4_confirmation_mode()
    camera_pose = None
    move_result = move_from_current_to_points(
        ws=ws, point_20=task.point_20, point_18=task.point_18,
        point_17=task.point_17, point_16=task.point_16, timeout=timeout,
        target_distance=CONFIG["right_wall_target_distance"],
        adjust_distance=adjust_distance, measure_adjust_distance=(task_index == 1),
        approach_mode=task.approach_mode,
        point16_to_17_route_type=task.point16_to_17_route_type,
        point17_to_18_route_type=task.point17_to_18_route_type,
        wait_mode=task.wait_mode, wait_left_flag=task.wait_left_flag,
        wait_right_flag=task.wait_right_flag, task_index=task_index,
        point_4=pickup_point_4, recorder=recorder,
        camera_pose=camera_pose,
        camera_session=camera_session,
        full_multi_box_workflow=full_multi_box_workflow,
        return_pose=True,
    )
    # 兼容旧的测试/调用替身：未返回位姿时仍按原标量结果处理。
    if isinstance(move_result, tuple) and len(move_result) == 2:
        y_distance, loading_end_pose = move_result
    else:
        y_distance, loading_end_pose = move_result, None

    if CONFIG["emergency_stop"] == 1:
        raise RuntimeError("AGV已经紧急停车，等待人工处理。")

    roi_telemetry.phase("unloading")
    _lower_fork_after_unload(ws, task_index)
    roi_telemetry.phase("return")
    actual_point_20, pose_source = _read_pose_after_unload(
        ws, task_index, fallback_pose=loading_end_pose
    )
    if recorder is not None:
        recorder.record_event(
            "unload_completed", box_index=task_index, phase="unload",
            planned=task.point_20, actual=actual_point_20,
            message=f"放货降叉完成；位姿来源={pose_source}",
        )
        _record_fixed_placed_box(recorder, task, task_index, actual_point_20)
        if use_camera_pickup_flow() and camera_session is not None:
            _record_camera_placed_box(
                recorder, task, task_index, actual_point_20,
                camera_session.get(task_index),
                final_return_start_pose=final_return_start_pose,
                full_multi_box_workflow=full_multi_box_workflow,
            )

    _return_box_to_point_4(
        ws, task, timeout, y_distance, point_4=return_point_4,
        box_index=task_index, recorder=recorder,
        final_return_start_pose=final_return_start_pose,
        current_pose=actual_point_20,
    )
    if recorder is not None:
        # 完整六箱流程的计时终点是第六箱最终返回点57停车完成。
        # 此调用位于最终返回路线完成之后、箱级记录写入之前。
        if task_index == 6:
            recorder.finish_total()
        # 箱级耗时在返回取货点停车时结束，不包含随后的人/相机确认等待。
        recorder.finish_box(task_index, actual=actual_point_20)
        if wait_for_next_confirmation:
            # 下一箱计时从车辆已到达下一箱取货点开始，确认等待也计入下一箱。
            recorder.start_box(task_index + 1, message="已到下一箱取货点，等待确认")
    if wait_for_next_confirmation:
        if use_fixed_pickup_flow():
            print(
                f"第{task_index}个箱子已返回定点模式下一箱取货起点，"
                "下一箱将自动执行固定取货路线。"
            )
        elif not use_camera_pickup_flow():
            print(
                f"第{task_index}个箱子已返回下一箱POINT_4，"
                "下一箱将先执行当前点->POINT_4，再等待人工取货确认。"
            )
        else:
            print(f"第{task_index}个箱子已返回本箱入口，下一箱流程将按排发送一次ok。")
    else:
        if use_fixed_pickup_flow():
            print(f"第{task_index}个箱子为末箱，已返回固定4点，流程结束。")
        elif use_camera_pickup_flow() and task_index == 6 and final_return_start_pose is not None:
            print(f"第{task_index}个箱子为末箱，降叉后已直接Final Return至节点57，流程结束。")
        else:
            print(f"第{task_index}个箱子为末箱，已完成相机流程返回。")

    return y_distance, actual_point_20


def run_one_box_cycle(ws, task: BoxTask, timeout=ROUTE_TIMEOUT, recorder=None):
    """兼容入口：旧单箱流程已移除。"""
    raise RuntimeError("旧流程已移除：run_one_box_cycle 仅保留兼容入口，请使用原地掉头六箱流程")
    point_4 = get_point_4_for_box(task.box_index)
    print_point_4_for_box(task.box_index, point_4)
    if recorder is not None:
        recorder.record_box_plan(task.box_index, (task.box_index - 1) // 2 + 1,
                                 point_4, task)
        recorder.start_box(task.box_index)
    y_distance, actual_point_20 = _run_one_box_cycle(
        ws, task, timeout=timeout, task_index=task.box_index,
        pickup_point_4=point_4, return_point_4=point_4,
        wait_for_next_confirmation=False,
        recorder=recorder,
    )
    return y_distance


def _cached_route(box, name):
    return _nodes_from_cache(box.get(name))


def _cached_pose(box, name):
    value = box.get(name)
    if isinstance(value, dict):
        value = value.get("pose")
    if not value or len(value) < 3:
        raise ValueError(f"搬箱缓存缺少{name}")
    return tuple(float(v) for v in value[:3])


def _cached_node(cache, node_id):
    for box in cache.values():
        for name in ("pickup_route", "loading_route1", "loading_route2"):
            for node, pose, route_type in _cached_route(box, name):
                if node == int(node_id):
                    return node, pose, route_type
    raise ValueError(f"搬箱缓存缺少节点{node_id}")


def _relocation_route_from_cached(nodes, first_pose=None):
    nodes = list(nodes)
    if not nodes:
        raise ValueError("搬箱缓存路线为空")
    if first_pose is not None:
        node, _old_pose, route_type = nodes[0]
        nodes[0] = (node, tuple(float(v) for v in first_pose), route_type)
    return build_route(nodes)


def _relocation_transition_nodes(current_box_index, next_box_index, boxes, layout):
    current = boxes[current_box_index]
    next_box = boxes[next_box_index]
    current_pick = _cached_route(current, "pickup_route")
    next_pick = _cached_route(next_box, "pickup_route")
    if not current_pick or not next_pick:
        raise ValueError("搬箱缓存缺少取货路线，无法生成箱间转移")
    current_end = current_pick[-1]
    next_entry = _cached_route(next_box, "loading_route2")[0]
    # 其它箱号使用相邻取货区之间的历史点，保持原路线几何。
    # 通用相邻箱：从固定取货点回到预备点，再到下一箱进库入口。
    middle = current_pick[1] if len(current_pick) > 1 else None
    if middle is not None:
        # 预备点到下一箱入口沿正常进库路线1的最后一段走直线+圆弧。
        middle = (middle[0], middle[1], ROUTE_LINE_CURVE)
    return [current_end] + ([middle] if middle is not None else []) + [next_entry]


def run_box_relocation_workflow(ws, cache, timeout=ROUTE_TIMEOUT,
                                start_box="latest", recorder=None):
    """兼容入口：搬箱流程已移除。"""
    raise RuntimeError("搬箱流程已移除：run_box_relocation_workflow 仅保留兼容入口")
    boxes = {int(k): v for k, v in cache.get("boxes", {}).items()
             if isinstance(v, dict) and v.get("status") == "placed"}
    if not boxes:
        raise ValueError("搬箱缓存没有可搬回的placed箱子")
    if str(start_box).lower() == "latest":
        selected = max(boxes)
    else:
        selected = int(start_box)
        if selected not in boxes:
            raise ValueError(f"指定搬箱起始箱{selected}不在placed缓存中")
    current_pose = _pose_tuple(_read_pose_with_context(ws, "搬箱模式当前扫描点"))
    layout = cache.get("layout") or get_active_box_layout()
    order = list(range(selected, 0, -1))
    for offset, index in enumerate(order):
        box = boxes[index]
        point20 = _cached_pose(box, "actual_point_20")
        if offset == 0:
            set_fixed_approach_parameters(ws)
            route = build_route([(2, current_pose, ROUTE_STRAIGHT),
                                 (20, point20, ROUTE_STRAIGHT)])
            _execute_route(ws, route, timeout, "no_radar", False, False,
                           box_index=index, phase="relocation_approach",
                           route_name=f"当前点->20({index})", recorder=recorder)
        _raise_fork_after_pickup(ws, index)
        set_fixed_return_parameters(ws)
        # 直接使用正常fixed流程缓存的返回路线，避免简单反转loading_route2
        # 后路线类型挂到错误节点（尤其16->入口的直线+圆弧类型）。
        reverse_loading = _cached_route(box, "return_route")
        if not reverse_loading:
            raise ValueError(f"第{index}箱缓存缺少return_route")
        route = _relocation_route_from_cached(reverse_loading, point20)
        _execute_route(ws, route, timeout, "no_radar", False, False,
                       box_index=index, phase="relocation_extract",
                       route_name="->".join(str(x[0]) for x in reverse_loading), recorder=recorder)
        set_fixed_pickup_parameters(ws)
        # 从本箱进库入口驶回原固定取货点；入口采用历史loading_entry，
        # 因为完整流程中取货路线的起点可能是上一箱入口。
        entry = box.get("loading_entry")
        # 返回路线末节点是本箱实际应衔接的入口（可与历史取货路线起点不同）。
        cached_return = _cached_route(box, "return_route")
        if cached_return:
            entry = {"node": cached_return[-1][0], "pose": cached_return[-1][1]}
        if str(box.get("source_mode", "fixed")).lower() == "camera":
            dynamic = box.get("camera_pose") or {}
            prepoint_pose = dynamic.get("prepoint_55")
            pickup_pose = dynamic.get("pickup_point_1")
            if not entry or not prepoint_pose or not pickup_pose:
                raise ValueError(f"第{index}箱相机缓存缺少POINT_55/POINT_1或入口")
            # 相机历史路线的入口按当前 fixed 5/13 规则规范化，避免
            # 历史缓存中的旧节点13坐标再次被发送给控制器。
            if int(entry.get("node")) == 5:
                entry = {"node": 5, "pose": POINT_5}
            elif int(entry.get("node")) == 13:
                entry = {"node": 13, "pose": FIXED_POINT_13}
            cached_pickup = _cached_route(box, "pickup_route")
            if cached_pickup and int(cached_pickup[0][0]) == 4:
                # 新 camera 缓存遵循 v14：pickup_route 从本排 POINT_4
                # 开始。搬箱车辆从回程入口抵达后，先补一段入口->4，
                # 再复用缓存的 4->55->1；旧缓存仍按入口->55->1兼容。
                pickup = [
                    (int(entry["node"]), tuple(entry["pose"]), ROUTE_LINE_CURVE),
                    *cached_pickup,
                ]
            else:
                pickup = [
                    (int(entry["node"]), tuple(entry["pose"]), ROUTE_STRAIGHT),
                    (int(CONFIG["prepoint_5_node_id"]), tuple(prepoint_pose), ROUTE_STRAIGHT),
                    (int(CONFIG["pickup_point_1_node_id"]), tuple(pickup_pose), ROUTE_STRAIGHT),
                ]
        else:
            prepoint = box.get("pickup_prepoint")
            pickup_point = box.get("pickup_point")
            if entry and prepoint and pickup_point:
                pickup = [(int(entry["node"]), tuple(entry["pose"]), ROUTE_LINE_CURVE),
                          (int(prepoint["node"]), tuple(prepoint["pose"]), ROUTE_STRAIGHT),
                          (int(pickup_point["node"]), tuple(pickup_point["pose"]), ROUTE_STRAIGHT)]
            else:
                pickup = _cached_route(box, "pickup_route")
        route = _relocation_route_from_cached(pickup)
        _execute_route(ws, route, timeout, "no_radar", False, False,
                       box_index=index, phase="relocation_pickup_return",
                       route_name="->".join(str(x[0]) for x in pickup), recorder=recorder)
        _lower_fork_after_unload(ws, index)
        if index > 1:
            next_box = boxes[index - 1]
            transition = _relocation_transition_nodes(index, index - 1, boxes, layout)
            route = _relocation_route_from_cached(transition)
            set_fixed_pickup_parameters(ws)
            transition_actual = _execute_route(
                ws, route, timeout, "no_radar", False, False,
                box_index=index - 1, phase="relocation_transition",
                route_name="->".join(str(x[0]) for x in transition), recorder=recorder,
            )
            set_fixed_loading_route2_parameters(ws)
            forward = _cached_route(next_box, "loading_route2")
            # 转移路线结束后，入口节点的缓存yaw可能与车辆实际停车yaw不同。
            # 只替换下一条进库路线的第一个入口节点，16/17/18/20保持历史值。
            if transition_actual is None:
                transition_actual = _pose_tuple(
                    _read_pose_with_context(ws, "搬箱箱间转移完成后")
                )
            route = _relocation_route_from_cached(forward, transition_actual)
            _execute_route(ws, route, timeout, "no_radar", False, False,
                           box_index=index - 1, phase="relocation_loading",
                           route_name="->".join(str(x[0]) for x in forward), recorder=recorder)
    print(f"搬箱模式完成，已按{order}顺序搬回，车辆停在最后固定取货点。")


def run_multi_box_workflow(
    ws, tasks: Iterable[BoxTask], timeout=ROUTE_TIMEOUT, recorder=None,
    start_pose=None,
):
    """兼容入口：旧多箱取放货流程已移除。"""
    raise RuntimeError("旧流程已移除：run_multi_box_workflow 仅保留兼容入口，请使用原地掉头六箱流程")
    get_point_4_confirmation_mode()
    tasks = list(tasks)
    results = []
    previous_planned_point_20 = None
    previous_actual_point_20 = None
    actual_point_20_history = []
    camera_session = CameraRowSession() if use_camera_pickup_flow() else None
    fixed_grid_workflow = (
        use_fixed_pickup_flow()
        and get_active_box_layout() == "three_rows_two_cols"
    )
    camera_grid_workflow = (
        use_camera_pickup_flow()
        and get_active_box_layout() == "three_rows_two_cols"
    )
    anchor_grid_workflow = fixed_grid_workflow or camera_grid_workflow
    fixed_grid_anchor = None
    fixed_grid_axis_yaw = (
        float(tasks[0].point_20[2]) if tasks and anchor_grid_workflow else None
    )
    first_planned_point_20 = None
    first_actual_point_20 = None
    first_adjust_distance = None
    for index, planned_task in enumerate(tasks, start=1):
        pickup_point_4 = get_point_4_for_box(index)
        print_point_4_for_box(index, pickup_point_4)
        has_next_task = index < len(tasks)
        next_box_index = index + 1 if has_next_task else index
        return_point_4 = get_point_4_for_box(next_box_index)
        task = planned_task
        if anchor_grid_workflow and index > 1:
            if fixed_grid_anchor is None:
                raise RuntimeError("缺少第1箱放货后的实际POINT_20，无法生成固定车厢网格")
            if camera_grid_workflow and not bool(
                CONFIG.get("camera_use_fixed_box_correction", True)
            ):
                task = _build_camera_direct_offset_task_from_anchor(
                    planned_task, fixed_grid_anchor, CONFIG["CarriageLength"]
                )
                forward, lateral = get_box_theoretical_offset(index)
                print(
                    f"第{index}箱使用第1箱实际POINT_20直接叠加地图偏移："
                    f"dx={forward:.4f}, dy={lateral:.4f}"
                )
            else:
                task = _build_fixed_grid_task_from_anchor(
                    planned_task,
                    fixed_grid_anchor,
                    fixed_grid_axis_yaw,
                    CONFIG["CarriageLength"],
                )
                print(
                    f"第{index}箱使用第1箱实际POINT_20作为锚点，"
                    "沿固定车厢长度/宽度轴保持配置中心距"
                )
        elif camera_grid_workflow:
            # camera锚点分支统一生成；若为第1箱
            # 则保留原始理论任务，等待其实际POINT_20建立锚点。
            pass
        elif index == 2:
            if previous_planned_point_20 is None or previous_actual_point_20 is None:
                raise RuntimeError("缺少上一箱放下后的实际位姿，无法计算后续箱位")
            task = transform_box_task_by_pose_correction(
                planned_task,
                previous_planned_point_20,
                previous_actual_point_20,
            )
        elif index == 3 and get_active_box_layout() == "three_rows_two_cols":
            if len(actual_point_20_history) < 2:
                raise RuntimeError("缺少第一、第二箱实际POINT_20，无法计算第三箱")
            task = transform_box_task_by_baseline(
                planned_task,
                tasks[0].point_20, tasks[1].point_20,
                actual_point_20_history[0], actual_point_20_history[1],
            )
            print("第三箱使用第一、第二箱实际POINT_20横向基准线修正")
        elif index == 3:
            if len(actual_point_20_history) < 2:
                raise RuntimeError("缺少第一、第二箱实际POINT_20，无法计算第三箱中点")
            first_actual = actual_point_20_history[0]
            second_actual = actual_point_20_history[1]
            midpoint = (
                (first_actual[0] + second_actual[0]) / 2.0,
                (first_actual[1] + second_actual[1]) / 2.0,
                float(CONFIG["CarriageAngle"]),
            )
            print(
                "第三箱使用第一、第二箱实际POINT_20中点: "
                f"x=({first_actual[0]:.4f}+{second_actual[0]:.4f})/2="
                f"{midpoint[0]:.4f}, "
                f"y=({first_actual[1]:.4f}+{second_actual[1]:.4f})/2="
                f"{midpoint[1]:.4f}, yaw_rad={midpoint[2]:.6f}"
            )
            task = build_third_box_task_from_actual_positions(
                first_actual, second_actual, CONFIG["CarriageLength"]
            )
            task = BoxTask(
                point_20=task.point_20, point_18=task.point_18,
                point_17=task.point_17, point_16=task.point_16,
                right_offset=planned_task.right_offset,
                point18_lateral_offset=task.point18_lateral_offset,
                point16_lateral_offset=task.point16_lateral_offset,
                box_index=3, approach_mode=task.approach_mode,
                point16_to_17_route_type=task.point16_to_17_route_type,
                point17_to_18_route_type=task.point17_to_18_route_type,
                wait_mode=task.wait_mode,
                wait_left_flag=task.wait_left_flag,
                wait_right_flag=task.wait_right_flag,
            )
        elif index in (4, 5) and get_active_box_layout() == "three_rows_two_cols":
            if len(actual_point_20_history) < index - 1:
                raise RuntimeError(f"缺少前排实际POINT_20，无法计算第{index}箱")
            baseline_start = index - 3
            task = transform_box_task_by_baseline(
                planned_task,
                tasks[baseline_start].point_20,
                tasks[baseline_start + 1].point_20,
                actual_point_20_history[baseline_start],
                actual_point_20_history[baseline_start + 1],
            )
            print(f"第{index}箱使用上一排实际横向基准线进行横向和纵向修正")
        elif index in (4, 5):
            if first_planned_point_20 is None or first_actual_point_20 is None:
                raise RuntimeError("缺少第一箱实际POINT_20，无法计算第4/5箱")
            task = transform_box_task_by_pose_correction(
                planned_task, first_planned_point_20, first_actual_point_20
            )
            print(
                f"第{index}箱使用第一箱实际POINT_20校正，"
                f"包含车厢方向{CONFIG['stack_box_longitudinal_offset']:.2f}m堆垛偏移。"
            )
        elif index == 6 and get_active_box_layout() == "three_rows_two_cols":
            if len(actual_point_20_history) < 5:
                raise RuntimeError("缺少第4、5箱实际POINT_20，无法计算第6箱")
            task = transform_box_task_by_baseline(
                planned_task,
                tasks[3].point_20, tasks[4].point_20,
                actual_point_20_history[3], actual_point_20_history[4],
            )
            print("第6箱使用第4、5箱实际横向基准线进行横向和纵向修正")
        elif index == 6:
            if len(actual_point_20_history) < 5:
                raise RuntimeError("缺少第4、5箱实际POINT_20，无法计算第6箱中点")
            task = build_third_box_task_from_actual_positions(
                actual_point_20_history[3],
                actual_point_20_history[4],
                CONFIG["CarriageLength"],
            )
            task = BoxTask(
                point_20=task.point_20, point_18=task.point_18,
                point_17=task.point_17, point_16=task.point_16,
                right_offset=planned_task.right_offset,
                point18_lateral_offset=task.point18_lateral_offset,
                point16_lateral_offset=task.point16_lateral_offset,
                box_index=6, approach_mode=task.approach_mode,
                point16_to_17_route_type=task.point16_to_17_route_type,
                point17_to_18_route_type=task.point17_to_18_route_type,
                wait_mode=task.wait_mode,
                wait_left_flag=task.wait_left_flag,
                wait_right_flag=task.wait_right_flag,
            )
        print(f"开始执行第 {index} 个货箱任务")
        print(
            f"第{index}个箱子 POINT_20:"
            f"({task.point_20[0]:.4f},{task.point_20[1]:.4f},"
            f"{task.point_20[2]:.4f})"
        )
        if use_camera_pickup_flow():
            print(f"第{index}箱 POINT_20")
            print(f"  理论值：{_format_pose(planned_task.point_20)}")
            print(f"  规划值：{_format_pose(task.point_20)}")
            correction_mode = (
                "fixed锚点修正"
                if bool(CONFIG.get("camera_use_fixed_box_correction", True))
                else "直接地图X/Y偏移"
            )
            print(f"  修正模式：{correction_mode}")
        else:
            _print_box_task_points(task)
        if recorder is not None:
            recorder.record_box_plan(
                index, (index - 1) // 2 + 1, pickup_point_4, task,
                dynamic=(task is not planned_task),
            )
            # 此处位于上一箱返回并完成确认之后；对第一箱则是即将发送
            # 当前点->4。两种情况都符合现场箱级耗时口径。
            if not recorder.box_started(index):
                recorder.start_box(index)
        if CONFIG["emergency_stop"] == 1:
            raise RuntimeError("AGV已经紧急停车，等待人工处理。")
        y_distance, actual_point_20 = _run_one_box_cycle(
            ws,
            task,
            timeout=timeout,
            task_index=index,
            adjust_distance=first_adjust_distance,
            pickup_point_4=pickup_point_4,
            return_point_4=return_point_4,
            wait_for_next_confirmation=has_next_task,
            recorder=recorder,
            final_return_start_pose=start_pose,
            full_multi_box_workflow=True,
            camera_session=camera_session,
        )
        results.append(y_distance)
        if first_adjust_distance is None:
            first_adjust_distance = y_distance
        if anchor_grid_workflow and index == 1:
            # 后续 fixed 网格只继承第1箱实际x/y；方向和间距仍由首箱/扫描yaw
            # 与配置偏移决定，不使用第1箱实际yaw旋转网格。
            fixed_grid_anchor = (
                float(actual_point_20[0]), float(actual_point_20[1]),
                float(fixed_grid_axis_yaw),
            )
        previous_planned_point_20 = planned_task.point_20
        previous_actual_point_20 = actual_point_20
        if index == 1:
            first_planned_point_20 = planned_task.point_20
            first_actual_point_20 = actual_point_20
        actual_point_20_history.append(actual_point_20)
        print(
            f"第{index}个箱子放下后的精确 POINT_20: "
            f"x={actual_point_20[0]:.4f}, y={actual_point_20[1]:.4f}, "
            f"yaw_rad={actual_point_20[2]:.6f}, "
            f"yaw_deg={math.degrees(actual_point_20[2]):.3f}"
        )
        if use_fixed_pickup_flow() or use_camera_pickup_flow():
            _print_point20_deviation(
                index, planned_task.point_20, actual_point_20,
                planned=task.point_20,
            )
        if use_camera_pickup_flow():
            theoretical = planned_task.point_20
            planned = task.point_20
            print(f"第{index}箱 POINT_20误差")
            print(
                "  相对理论值：dx=%.6f, dy=%.6f, dyaw=%.6f" %
                (actual_point_20[0] - theoretical[0],
                 actual_point_20[1] - theoretical[1],
                 normalize_angle(actual_point_20[2] - theoretical[2]))
            )
            print(
                "  相对规划值：dx=%.6f, dy=%.6f, dyaw=%.6f" %
                (actual_point_20[0] - planned[0],
                 actual_point_20[1] - planned[1],
                 normalize_angle(actual_point_20[2] - planned[2]))
            )
    return results
