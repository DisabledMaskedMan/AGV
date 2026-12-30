"""路线启动、到站等待、遥控和贴墙闭环控制。"""

import json
import math
import re
import time
from functools import wraps

import numpy as np
import websocket

from .config import (
    CONFIG, FORK_HEIGHT, POINT_END, POINT_MIDDLE, POINT_START,
    ROUTE_TIMEOUT, STATUS_INTERVAL, TABLE_TIMEOUT,
)
from .lidar import normalize_angle, point_line_distance
from .safety import calc_LR_Distance
from .table_api import (
    clear_emergency_stop, get_agv_status, read_car_pose_from_ws, read_float_from_table,
    read_table_u8, table_set,
    send_emergency_stop, write_float_to_table, write_table_float, write_table_u8,
    status_has_emergency, wait_for_emergency_release,
)
from .control.route_builder import (
    build_route as _canonical_build_route,
    node_writes as _canonical_node_writes,
)
from .control.motion import apply_motion_profile as _apply_motion_profile


class EstopRouteClearedError(RuntimeError):
    """急停解除后底盘已清空原路线(0x211=0)，由上层从当前位姿自动续发剩余路线。"""


class RouteDeviationError(RuntimeError):
    """TABLE 0x212报告路线脱离时抛出，携带诊断信息。"""

    def __init__(self, value, pose=None, phase="", route="", route_writes=None):
        self.value = value
        self.pose = pose
        self.phase = phase
        self.route = route
        self.route_writes = route_writes
        super().__init__(
            "路线脱离：TABLE 0x212=%s，phase=%s，route=%s"
            % (value, phase or "未指定", route or "未指定")
        )


_ROUTE_DIAGNOSTIC_CONTEXT = {
    "phase": "",
    "route": "",
    "route_writes": None,
    "last_status": None,
    "last_signature": None,
    "last_interrupt_signature": None,
}

# TCP协议-中文.pdf“错误码状态”：10020表示路线脱离。
_ROUTE_ERROR_MESSAGES = {
    10000: "导航防撞",
    10001: "急停按下",
    10002: "防撞条触碰",
    10003: "软急停按下",
    10020: "路线脱离",
    10030: "轮子上锁",
    10040: "里程计丢失",
    10050: "导航激光丢失",
    10060: "路线控制器超时",
    10070: "与底层通信失败(table延迟过大)",
    # 部分控制器会在下一条路线启动前继续保留上一次 clearTask 的状态。
    # 它不是本次路线已经确认失败的充分条件，verify_route_started 会继续观察。
    60001: "路线已被清除（可能是上一次任务残留）",
}


def set_route_diagnostic_context(route_name="", phase="", route_writes=None):
    """设置当前路线诊断上下文，供启动/停车异常输出使用。"""
    _ROUTE_DIAGNOSTIC_CONTEXT.update(
        phase=str(phase or ""),
        route=str(route_name or ""),
        route_writes=route_writes,
        last_status=None,
        last_signature=None,
        last_interrupt_signature=None,
    )


def _status_signature(status):
    """只用路线相关状态判断是否变化，避免里程/频率等字段刷屏。"""
    if isinstance(status, dict):
        status = {
            key: status.get(key)
            for key in (
                "movement", "goalfinish", "currentpathsize", "errorcode",
                "errcode", "emgstop", "emgStop", "wheellock", "wheelLock",
            )
        }
    try:
        return json.dumps(status, ensure_ascii=False, sort_keys=True, default=str)
    except (TypeError, ValueError):
        return repr(status)


# 现场明确忽略的控制器非致命错误码（20202=定位超时，10032=切换手动模式提示）
IGNORED_CHASSIS_ERROR_CODES = frozenset({20202, 10032, 20215})


def _raw_error_codes(errorcode):
    if errorcode in (None, [], {}, "", 0, False):
        return []
    values = errorcode if isinstance(errorcode, (list, tuple, set)) else [errorcode]
    codes = []
    for value in values:
        try:
            codes.append(int(value))
        except (TypeError, ValueError):
            match = re.findall(r"\d+", str(value))
            codes.extend(int(item) for item in match)
    return codes


def _is_only_ignored_error(errorcode):
    raw = _raw_error_codes(errorcode)
    return bool(raw) and set(raw) <= (IGNORED_CHASSIS_ERROR_CODES | {0})


def _status_has_route_error(status):
    """判断状态是否属于控制器路线错误（含未完成标志）。"""
    if not isinstance(status, dict):
        return False
    errorcode = status.get("errorcode")
    if _is_only_ignored_error(errorcode):
        error_present = False
    elif isinstance(errorcode, str):
        error_present = errorcode.strip() not in ("", "[]", "{}", "null", "None")
    else:
        error_present = errorcode not in (None, [], {}, "", 0, False)
    return str(status.get("goalfinish")) == "-2" or error_present


def _status_has_explicit_error(status):
    """只有控制器明确给出errorcode时，才立即中止启动等待。"""
    if not isinstance(status, dict):
        return False
    errorcode = _status_error_value(status)
    if _is_only_ignored_error(errorcode):
        return False
    if isinstance(errorcode, str):
        return errorcode.strip() not in ("", "[]", "{}", "null", "None")
    return errorcode not in (None, [], {}, "", 0, False)


def _status_has_only_stale_clear(status):
    """Return true when 60001 is the sole controller error code."""
    codes = [
        code for code in _error_codes(_status_error_value(status)) if code != 0
    ]
    return bool(codes) and set(codes) == {60001}


def _status_error_value(status):
    """取得协议的错误码；兼容errorcode为空而errcode有值的版本。"""
    if not isinstance(status, dict):
        return None
    errorcode = status.get("errorcode")
    if errorcode in (None, [], {}, "", "[]", "{}", "null", "None", 0, False):
        return status.get("errcode")
    return errorcode


def _error_codes(errorcode):
    """把控制器可能返回的数组、数字或字符串统一为错误码列表（过滤已忽略码）。"""
    return [c for c in _raw_error_codes(errorcode) if c not in IGNORED_CHASSIS_ERROR_CODES]


def _print_route_error_messages(status):
    """打印协议中已知错误码的中文含义。"""
    codes = _error_codes(_status_error_value(status))
    if not codes:
        return
    descriptions = [
        "%s=%s" % (code, _ROUTE_ERROR_MESSAGES.get(code, "未知错误码"))
        for code in codes
    ]
    print("错误码说明：" + "，".join(descriptions))


_ROUTE_DEVIATION_READ_FAILURES = 0
_ROUTE_DEVIATION_WARN_THRESHOLD = 3


def _read_route_deviation(ws):
    """读取 TABLE 0x212；偶发单次超时静默跳过，连续失败达到阈值再告警。"""
    global _ROUTE_DEVIATION_READ_FAILURES

    def _record_failure(exc):
        global _ROUTE_DEVIATION_READ_FAILURES
        _ROUTE_DEVIATION_READ_FAILURES += 1
        if _ROUTE_DEVIATION_READ_FAILURES >= _ROUTE_DEVIATION_WARN_THRESHOLD:
            terminal.warning(
                "读取0x212失败（继续等待，连续%d次）：%s"
                % (_ROUTE_DEVIATION_READ_FAILURES, exc)
            )
        return None

    try:
        value = read_table_u8(ws, "212", timeout=0.8, retries=1)
        _ROUTE_DEVIATION_READ_FAILURES = 0
        return value
    except TypeError as exc:
        # 兼容旧测试替身/现场封装只接受(ws, address)的调用形式。
        if "timeout" not in str(exc) and "retries" not in str(exc):
            return _record_failure(exc)
        try:
            value = read_table_u8(ws, "212")
            _ROUTE_DEVIATION_READ_FAILURES = 0
            return value
        except Exception as fallback_exc:
            return _record_failure(fallback_exc)
    except Exception as exc:
        return _record_failure(exc)


def _raise_route_deviation_if_needed(ws, value):
    if value in (None, 0):
        return
    context = _ROUTE_DIAGNOSTIC_CONTEXT
    print("检测到路线脱离：TABLE 0x212=%s" % value)
    print("当前路线阶段：%s" % (context.get("phase") or "未指定"))
    print("当前路线名称：%s" % (context.get("route") or "未指定"))
    pose = None
    try:
        pose = read_car_pose_from_ws(
            ws, timeout=min(float(TABLE_TIMEOUT), 1.0), retries=0,
            context="TABLE 0x212路线脱离",
        )
        print(
            "当前实际位姿：x=%.4f, y=%.4f, yaw_rad=%.6f"
            % (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
        )
    except Exception as exc:
        print("读取路线脱离时实际位姿失败：%s" % exc)
    raise RouteDeviationError(
        value, pose=pose, phase=context.get("phase", ""),
        route=context.get("route", ""),
        route_writes=context.get("route_writes"),
    )


def _raise_route_deviation_from_status(ws, status):
    """将控制器状态中的10020路线脱离转换为自动续跑异常。

    部分控制器不会把脱离状态写入TABLE 0x212，而只在
    ``getAgvStatus`` 的errorcode/errcode中返回10020。这个状态与0x212
    的语义相同，必须走同一条自动续跑路径；急停、轮锁等其它错误仍由
    原有停车检查逻辑处理。
    """
    if 10020 not in _error_codes(_status_error_value(status)):
        return
    context = _ROUTE_DIAGNOSTIC_CONTEXT
    print("检测到路线脱离：控制器状态错误码=10020（路线脱离）")
    pose = None
    try:
        pose = read_car_pose_from_ws(
            ws, timeout=min(float(TABLE_TIMEOUT), 1.0), retries=0,
            context="控制器10020路线脱离",
        )
        print(
            "当前实际位姿：x=%.4f, y=%.4f, yaw_rad=%.6f"
            % (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
        )
    except Exception as exc:
        print("读取路线脱离时实际位姿失败：%s" % exc)
    raise RouteDeviationError(
        10020, pose=pose, phase=context.get("phase", ""),
        route=context.get("route", ""),
        route_writes=context.get("route_writes"),
    )


def _poll_route_status_for_deviation(ws):
    """在路线运行期间检查状态接口中的10020。

    有些控制器不提供TABLE 0x212，或只在状态接口中上报路线脱离。
    普通状态读取失败不能影响原有路线等待，因此这里只对明确的10020
    抛出自动续跑异常，其它情况交给原有停车检查处理。
    """
    try:
        # 使用短超时轮询，不能让一次状态接口无响应阻塞0x211/0x212监测。
        status = get_agv_status(ws, timeout=0.2)
    except Exception:
        return
    from .core.route_fault_recovery import observe_route_status
    observe_route_status(status)
    _raise_route_deviation_from_status(ws, status)
    return status


def _print_actual_pose_diagnostic(ws, reason):
    """路线错误时尽力读取实际位姿，不能因诊断读取失败影响原错误。"""
    try:
        pose = read_car_pose_from_ws(
            ws, timeout=min(float(TABLE_TIMEOUT), 1.0), retries=0,
            context=reason,
        )
        print(
            "[路线诊断] 当前实际位姿：x=%.4f, y=%.4f, yaw_rad=%.6f"
            % (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
        )
    except Exception as exc:
        print("[路线诊断] 当前实际位姿读取失败：%s" % exc)


def _print_route_diagnostic(status, reason, force=False):
    """按状态变化输出控制器诊断，返回是否输出。"""
    signature = _status_signature(status)
    if not force and signature == _ROUTE_DIAGNOSTIC_CONTEXT["last_signature"]:
        return False
    _ROUTE_DIAGNOSTIC_CONTEXT["last_status"] = status
    _ROUTE_DIAGNOSTIC_CONTEXT["last_signature"] = signature
    debug = str(CONFIG.get("terminal_log_level", "core")).strip().lower() == "debug"
    if (not debug and not force and reason in ("\u8def\u7ebf\u505c\u8f66\u72b6\u6001\u53d8\u5316", "\u8def\u7ebf\u542f\u52a8\u72b6\u6001\u53d8\u5316")
            and isinstance(status, dict) and "movement" in status
            and not status_has_emergency(status)
            and (not _status_has_explicit_error(status) or _status_has_only_stale_clear(status))):
        if str(status.get("goalfinish")) == "-2" and not _status_has_explicit_error(status):
            print("[\u8def\u7ebf\u63d0\u793a] \u63a7\u5236\u5668\u72b6\u6001\u5c1a\u672a\u786e\u8ba4\u9519\u8bef\uff0c\u7ee7\u7eed\u6309\u8def\u7ebf\u5b8c\u6210\u4fe1\u53f7\u5224\u65ad\u3002")
        return False
    print("[路线诊断] %s" % reason)
    print("phase=%s" % _ROUTE_DIAGNOSTIC_CONTEXT["phase"])
    print("route=%s" % (_ROUTE_DIAGNOSTIC_CONTEXT["route"] or "未指定"))
    print(
        "movement=%s, goalfinish=%s, currentpathsize=%s, "
        "errorcode=%s, errcode=%s"
        % (
            status.get("movement") if isinstance(status, dict) else None,
            status.get("goalfinish") if isinstance(status, dict) else None,
            status.get("currentpathsize") if isinstance(status, dict) else None,
            status.get("errorcode") if isinstance(status, dict) else None,
            status.get("errcode") if isinstance(status, dict) else None,
        )
    )
    print(
        "emgstop/emgStop=%s/%s, wheellock/wheelLock=%s/%s"
        % (
            status.get("emgstop") if isinstance(status, dict) else None,
            status.get("emgStop") if isinstance(status, dict) else None,
            status.get("wheellock") if isinstance(status, dict) else None,
            status.get("wheelLock") if isinstance(status, dict) else None,
        )
    )
    if CONFIG.get("route_diagnostic_verbose_status", False):
        print(
            "status=%s"
            % json.dumps(status, ensure_ascii=False, sort_keys=True, default=str)
        )
    _print_route_error_messages(status)
    if _status_has_explicit_error(status) and not _status_has_only_stale_clear(status):
        print("可能是控制器路线错误，暂不自动重发")
    elif _status_has_only_stale_clear(status):
        print("仅检测到残留errorcode=60001，不作为本次路线失败依据")
    elif isinstance(status, dict) and str(status.get("goalfinish")) == "-2":
        print("goalfinish=-2但errorcode为空，暂未确认路线错误，继续等待")
    return True


def diagnose_route_status(ws, reason="路线异常", force=True):
    """读取并打印当前控制器状态；读取失败时只输出诊断失败原因。"""
    try:
        status = get_agv_status(ws)
    except Exception as exc:
        print("[路线诊断] %s；读取控制器状态失败：%s" % (reason, exc))
        return None
    _print_route_diagnostic(status, reason, force=force)
    if 10020 in _error_codes(_status_error_value(status)):
        _print_actual_pose_diagnostic(ws, "10020路线脱离")
    return status


def print_cached_route_diagnostic(reason="路线异常"):
    """打印最近一次已读取的控制器状态，不重新访问WebSocket。"""
    status = _ROUTE_DIAGNOSTIC_CONTEXT.get("last_status")
    if status is None:
        print("[路线诊断] %s；尚未获取到控制器状态" % reason)
        return None
    signature = _status_signature(status)
    if signature == _ROUTE_DIAGNOSTIC_CONTEXT.get("last_interrupt_signature"):
        return status
    _ROUTE_DIAGNOSTIC_CONTEXT["last_interrupt_signature"] = signature
    _print_route_diagnostic(status, reason, force=True)
    return status


def _diagnostic_on_interrupt(function):
    """让等待阶段的Ctrl+C也输出最近一次状态，再保持原中断语义。"""
    @wraps(function)
    def wrapped(*args, **kwargs):
        try:
            return function(*args, **kwargs)
        except KeyboardInterrupt:
            print_cached_route_diagnostic("Ctrl+C中断，最近一次控制器状态")
            raise
    return wrapped


def _check_route_stop_status(ws, *, pause_on_emergency=False):
    """路线完成时检查明确的控制器错误；空errorcode不阻断正常完成。

    当前控制器在路线完成停车后仍可能返回goalfinish=-2，但同时
    movement=1、errorcode=[]。这种组合在现场日志中对应车辆已经到达
    目标点，不能仅凭goalfinish=-2把已完成路线判成失败。
    """
    try:
        status = get_agv_status(ws)
    except Exception as exc:
        print("[路线诊断] 路线停车状态读取失败：%s" % exc)
        return None
    from .core.route_fault_recovery import observe_route_status
    observe_route_status(status)
    diagnostic_printed = _print_route_diagnostic(status, "路线停车状态变化")
    if pause_on_emergency and status_has_emergency(status):
        return status
    _raise_route_deviation_from_status(ws, status)
    only_pause_code = (
        isinstance(status, dict)
        and set(c for c in _error_codes(_status_error_value(status)) if c != 0) <= {10001, 10003, 20215, 60001}
    )
    if _status_has_explicit_error(status) and not _status_has_only_stale_clear(status) and not only_pause_code:
        _print_route_diagnostic(status, "控制器异常停车", force=True)
        if 10020 in _error_codes(_status_error_value(status)):
            _print_actual_pose_diagnostic(ws, "10020路线脱离")
        raise RuntimeError("控制器路线状态异常停车，未自动重发路线")
    if (
        isinstance(status, dict)
        and str(status.get("goalfinish")) == "-2"
        and not _status_has_explicit_error(status)
        and diagnostic_printed
    ):
        print("路线完成提示：goalfinish=-2但errorcode为空，以0x211完成状态为准")
    return status


def node_writes(node_id, pose, route_type, point_type, index, fork_height=FORK_HEIGHT):
    """兼容旧签名，统一委托 canonical 路线编码器。"""
    encoded = _canonical_node_writes(
        (node_id, pose, route_type), index, fork_height=fork_height,
    )
    encoded[3]["data"] = [point_type]
    return encoded


def build_route(nodes, fork_height=FORK_HEIGHT, verbose=True):
    """兼容旧 tuple 接口，委托 canonical 路线构建器。"""
    return _canonical_build_route(
        nodes, fork_height=fork_height, verbose=verbose,
    )


@_diagnostic_on_interrupt
def wait_until_stopped(ws, timeout=ROUTE_TIMEOUT, left_flag=False, right_flag=False,
                       *, on_poll=None, poll_interval=None, route_started=False):
    """等待路线控制器完成，使用TABLE 0x211判断到达终点。"""
    from .table_cache import TableCache

    interval = 0.1 if poll_interval is None else float(poll_interval)
    if isinstance(poll_interval, bool) or not math.isfinite(interval) or interval <= 0:
        raise ValueError("路线轮询间隔必须是有限正数")
    from .core import operator_pause
    from .core.route_fault_recovery import credit_route_pause
    operator = operator_pause.current()

    def route_clock():
        return time.time() - (operator.seconds if operator else 0.)

    deadline = route_clock() + timeout

    # 优化：使用TABLE缓存，减少重复读取
    table_cache = TableCache(ws, default_ttl=0.08)

    while route_clock() < deadline:
        generation = operator.generation if operator else 0
        pause_gate = getattr(on_poll, 'wait_if_paused', None)
        if pause_gate is not None:
            paused_seconds = operator_pause.command_callback(pause_gate, ws)
            if paused_seconds:
                deadline += paused_seconds
                credit_route_pause(paused_seconds)
                continue
        # start_time = time.time()

        try:
            # 优化：使用缓存读取，TTL=0.08秒（比循环间隔稍短）
            motion_state = table_cache.read_u8("211", ttl=0.08)
        except Exception as exc:
            terminal.warning("读取0x211失败：%s" % exc)
            motion_state = None

        _raise_route_deviation_if_needed(ws, _read_route_deviation(ws))
        _poll_route_status_for_deviation(ws)

        if operator is not None and generation != operator.generation:
            continue  # Discard route feedback captured before the operator pause.
        if motion_state not in (None, 0):
            route_started = True

        if on_poll is not None:
            operator_pause.command_callback(on_poll, ws)
            if pause_gate is not None:
                paused_seconds = operator_pause.command_callback(pause_gate, ws)
                if paused_seconds:
                    deadline += paused_seconds
                    credit_route_pause(paused_seconds)
                    continue

        if route_started and motion_state == 0:
            # 0x211 is the route controller's completion signal.  The chassis
            # status field ``movement`` can lag behind it for many seconds, so
            # it must not block the next route action (for example lowering the
            # fork at POINT_20).  Operations that require a physically stopped
            # chassis, such as 1202 rotation, perform their own strict wait.
            _check_route_stop_status(ws)
            terminal.detail("车辆已到达路线终点（0x211=0）。")
            return

        # ====================================================================
        # 已禁用：RANSAC侧向检测（性能优化，避免阻塞）
        # 用户确认不需要实时侧向障碍物检测
        # ====================================================================
        # results = calc_LR_Distance(left_flag, right_flag)
        #
        # if results['right']['exists']:
        #     if results['right']['intersects']:
        #         print("右侧：AGV右边线与激光直线相交，交点: {}".format(results['right']['intersection_point']))
        #         result = send_emergency_stop(ws)
        #         time.sleep(0.1)
        #         write_table_u8(ws, "1f", 1)
        #         time.sleep(0.1)
        #         CONFIG["emergency_stop"] = 1
        #         return
        #     else:
        #         if results['right']['min_distance'] is not None:
        #             print("右侧：AGV右边线与激光直线最小距离: {:.4f} m".format(results['right']['min_distance']))
        #             if results['right']['min_distance'] < CONFIG["dangerous_Distance"]:
        #                 print("右侧：AGV右边线与激光直线靠的很近，最小距离: {:.4f} m".format(results['right']['min_distance']))
        #                 result = send_emergency_stop(ws)
        #                 time.sleep(0.1)
        #                 write_table_u8(ws, "1f", 1)
        #                 time.sleep(0.1)
        #                 CONFIG["emergency_stop"] = 1
        #                 return
        # elif results['left']['exists']:
        #     if results['left']['intersects']:
        #         print("左侧：AGV左边线与激光直线相交，交点: {}".format(results['left']['intersection_point']))
        #         result = send_emergency_stop(ws)
        #         return
        #     else:
        #         if results['left']['min_distance'] is not None:
        #             if results['left']['min_distance'] < CONFIG["dangerous_Distance"]:
        #                 print("左侧：AGV左边线与激光直线靠的很近，最小距离: {:.4f} m".format(results['left']['min_distance']))
        #                 result = send_emergency_stop(ws)
        #                 return
        # ====================================================================
        # end_time = time.time()
        # elapsed_time = end_time - start_time
        # print(f"本次循环耗时: {elapsed_time:.3f} 秒")

        # 优化：固定sleep 0.1秒，避免动态计算开销
        time.sleep(min(interval, max(0.05, deadline - time.time())))
    diagnose_route_status(ws, reason="路线等待停车超时", force=True)
    raise TimeoutError("%.0f秒内未停车。" % (timeout))

@_diagnostic_on_interrupt
def wait_until_stopped2(ws, timeout=ROUTE_TIMEOUT, left_flag=False, right_flag=False,
                        pause_on_emergency=False, route_started=False,
                        *, on_poll=None, poll_interval=None):
    """等待路线控制器完成，使用TABLE 0x211判断到达终点。"""
    interval = STATUS_INTERVAL if poll_interval is None else float(poll_interval)
    if isinstance(poll_interval, bool) or not math.isfinite(interval) or interval <= 0:
        raise ValueError("路线轮询间隔必须是有限正数")
    from .core import operator_pause
    from .core.route_fault_recovery import credit_route_pause
    operator = operator_pause.current()

    def route_clock():
        return time.time() - (operator.seconds if operator else 0.)

    deadline = route_clock() + timeout
    soft_pause_last = None
    while route_clock() < deadline:
        generation = operator.generation if operator else 0
        pause_gate = getattr(on_poll, 'wait_if_paused', None)
        if pause_gate is not None:
            paused_seconds = operator_pause.command_callback(pause_gate, ws)
            if paused_seconds:
                deadline += paused_seconds
                credit_route_pause(paused_seconds)
                continue
        if pause_on_emergency:
            _, paused_seconds = wait_for_emergency_release(
                ws, status_reader=get_agv_status,
            )
            if paused_seconds > 0.0:
                deadline += paused_seconds
                route_started = False
                continue
        # start_time = time.time()
        
        try:
            motion_state = read_table_u8(ws, "211")
        except Exception as exc:
            terminal.warning("读取0x211失败：%s" % exc)
            motion_state = None

        _raise_route_deviation_if_needed(ws, _read_route_deviation(ws))
        polled_status = _poll_route_status_for_deviation(ws)
        is_paused_now = (
            isinstance(polled_status, dict)
            and bool(
                polled_status.get("issoftpause") or polled_status.get("isSoftPause")
                or polled_status.get("emgstop") or polled_status.get("emgStop")
                or polled_status.get("wheellock") or polled_status.get("wheelLock")
            )
        )
        if is_paused_now:
            now_sp = time.monotonic()
            if soft_pause_last is None:
                print("[路线提示] 底盘急停/软停暂停中，程序保持等待，解除后将自动继续当前路线...", flush=True)
            else:
                delta_sp = max(0.0, now_sp - soft_pause_last)
                deadline += delta_sp
                credit_route_pause(delta_sp)
            soft_pause_last = now_sp
            time.sleep(min(interval, 0.1))
            continue
        elif soft_pause_last is not None:
            delta_sp = max(0.0, time.monotonic() - soft_pause_last)
            deadline += delta_sp
            credit_route_pause(delta_sp)
            soft_pause_last = None
            print("[路线提示] 急停/软停已解除，等待底盘状态就绪并继续...", flush=True)
            # 等待底盘把 10001/20215 残留错误码清掉，同时检查 0x211 是否被急停清空
            settle_deadline = time.monotonic() + 3.0
            time.sleep(0.4)
            while time.monotonic() < settle_deadline:
                try:
                    st_clear = get_agv_status(ws, timeout=0.3)
                    rem_codes = set(_error_codes(_status_error_value(st_clear)))
                    if not (rem_codes & {10001, 20215}):
                        break
                except Exception:
                    break
                time.sleep(0.1)
            try:
                motion_state = read_table_u8(ws, "211")
            except Exception:
                motion_state = None
            if motion_state == 0:
                raise EstopRouteClearedError("急停解除后底盘已清空原路线(0x211=0)，准备自动续发剩余路线")

        if operator is not None and generation != operator.generation:
            continue  # Discard route feedback captured before the operator pause.
        if motion_state not in (None, 0):
            route_started = True

        if on_poll is not None:
            operator_pause.command_callback(on_poll, ws)
            if pause_gate is not None:
                paused_seconds = operator_pause.command_callback(pause_gate, ws)
                if paused_seconds:
                    deadline += paused_seconds
                    credit_route_pause(paused_seconds)
                    continue

        if route_started and motion_state == 0:
            if pause_on_emergency:
                status = _check_route_stop_status(ws, pause_on_emergency=True)
                if status_has_emergency(status):
                    _, paused_seconds = wait_for_emergency_release(
                        ws, status, status_reader=get_agv_status,
                    )
                    deadline += paused_seconds
                    route_started = False
                    continue
            else:
                _check_route_stop_status(ws)
            terminal.detail("车辆已到达路线终点（0x211=0）。")
            return

        # end_time = time.time()
        # elapsed_time = end_time - start_time
        # print(f"本次循环耗时: {elapsed_time:.3f} 秒")
        time.sleep(min(interval, max(0.05, deadline - time.time())))
    diagnose_route_status(ws, reason="路线等待停车超时", force=True)
    raise TimeoutError("%.0f秒内未停车。" % (timeout))

# 频率建议为10Hz






def _rotate_in_place_remote_legacy(*args, **kwargs):
    from .diagnostics.legacy_rotation import _rotate_in_place_remote_legacy as run
    return run(*args, _services=_rotation_services(), **kwargs)

# NOTE: The historical implementation above used 6060 ``remoteControl`` for
# motion.  The current AGV firmware/vehicle combination used in this project
# accepts motion on 1202 ``cmd_vel`` instead.  Keep the old code for source
# compatibility, but override the public entry point with the implementation
# below before the remaining legacy helpers are defined.
def _rotate_in_place_1202_legacy(*args, **kwargs):
    from .diagnostics.legacy_rotation import _rotate_in_place_1202_legacy as run
    return run(*args, _services=_rotation_services(), **kwargs)


def _rotation_feedback_pose(ws, source):
    from .control.rotation import read_rotation_feedback_pose
    return read_rotation_feedback_pose(ws, source, _rotation_services())


def _rotate_in_place_1202(*args, **kwargs):
    from .control.rotation import _rotate_in_place_1202 as run
    return run(*args, _services=_rotation_services(), **kwargs)


def rotate_in_place_to_yaw(*args, **kwargs):
    """公共入口：固定使用 1202/cmd_vel 舵轮掉头实现。"""
    return _rotate_in_place_1202(*args, **kwargs)


def stop_rotation(ws, ws2):
        """停止旋转"""
        try:
            send_emergency_stop(ws)
            # 再清除软急停
            time.sleep(0.1)
            clear_emergency_stop(ws)
            time.sleep(0.1)
            # 将速度设为0, 角度回到正常值
            remoteControl(ws2, 0.0, 0.0, 0.3)
            # 短暂延时确保停止
            time.sleep(0.1)  
            # 再发送一次速度为0（确保停止）
            remoteControl(ws2, 0.0, 0.0, 0.3)
            time.sleep(0.1)  
            print("已停止旋转")
        except Exception as exc:
            print(f"停止旋转时出错: {exc}")

def rotate_until_parallel(ws, 
                          timeout=30.0, 
                          speed=0.25,
                          distance_diff_threshold=0.02,
                          max_iterations=100,
                          detection_side='right'):

    ws2 = websocket.create_connection("ws://192.168.31.7:1202", timeout=TABLE_TIMEOUT)
    
    # 1. 首先将舵轮转到最大角度（1.57弧度 ≈ 90度）
    max_steering_angle = 1.57  # 最大舵轮角度（弧度）
    # print(f"将舵轮转到最大角度: {max_steering_angle} rad ({math.degrees(max_steering_angle):.1f}°)")
    
    try:
        # time.sleep(2)
        # 写入舵轮角度
        # remoteControl(ws2, 0.0, max_steering_angle, 0.3)

        # 等待舵轮转动到位
        print("等待舵轮转动到位...")
        while True:
            remoteControl(ws2, 0.0, max_steering_angle, 0.3)
            # 难道这里要等待0.1s左右再读？
            time.sleep(0.1) # 同时0.1s读一次

            current_steering_angle = read_float_from_table(ws, "24")
            if abs(max_steering_angle - current_steering_angle)  < 0.05:
                break
        
        deadline = time.time() + timeout
        best_diff = float('inf')
        current_direction = 1  # 初始方向为正（逆时针）
        detect_direction = False
        curr_time = time.time()
        last_time = None
        while time.time() < deadline:
            # 计算距离
            if detection_side == 'right':
                results = calc_LR_Distance(left_flag=False, right_flag=True)
            else:
                results = calc_LR_Distance(left_flag=True, right_flag=False)
            
            # 获取侧面数据
            side_data = results.get(detection_side, {})
            
            if side_data.get('exists'):
                min_dist = side_data.get('min_distance')
                max_dist = side_data.get('max_distance')
                
                if detect_direction == False:
                    detect_direction = True
                    nearest_corner = side_data.get('nearest_corner')
                    # 根据最近角点判断旋转方向
                    if detection_side == 'right':
                        # 右侧检测
                        if nearest_corner == 'right_front':
                            # 右前角离的近，速度为正（逆时针旋转）
                            current_direction = 1
                            direction_str = "逆时针"
                            reason = "右前角离车厢壁更近"
                        elif nearest_corner == 'right_rear':
                            # 右后角离的近，速度为负（顺时针旋转）
                            current_direction = -1
                            direction_str = "顺时针"
                            reason = "右后角离车厢壁更近"
                        else:
                            direction_str = "未知"
                            reason = "无法判断最近角点"
                    else:
                        # 左侧检测（方向相反）
                        if nearest_corner == 'left_front':
                            # 左前角离的近，速度为负（顺时针旋转）
                            current_direction = -1
                            direction_str = "顺时针"
                            reason = "左前角离车厢壁更近"
                        elif nearest_corner == 'left_rear':
                            # 左后角离的近，速度为正（逆时针旋转）
                            current_direction = 1
                            direction_str = "逆时针"
                            reason = "左后角离车厢壁更近"
                        else:
                            direction_str = "未知"
                            reason = "无法判断最近角点"
                
                if min_dist is not None and max_dist is not None:

                    distance_diff = abs(max_dist - min_dist)

                    # print(distance_diff)
                    
                    # 根据方向设置实际速度
                    actual_speed = speed * current_direction
                    
                    # 检查是否平行（距离差小于阈值）
                    if distance_diff < distance_diff_threshold:

                        remoteControl(ws2, 0.0, max_steering_angle, 0.0)
                        time.sleep(0.1)
                        # 停止旋转
                        stop_rotation(ws, ws2)

                        print(f"\n✅ AGV已与车厢壁平行！")
                        print(f"距离差: {distance_diff:.4f}m")
                        
                        return
                    
                    # 记录最佳结果
                    if distance_diff < best_diff:
                        best_diff = distance_diff
            else:
                actual_speed = speed * current_direction
            
            # print("第一次发送")
            # 持续发送速度（速度需要一直发）
            # lase_time = curr_time
            # curr_time = time.time()
            # print(f"本次发送耗时: {(curr_time-lase_time):.3f} 秒")
            remoteControl(ws2, actual_speed, max_steering_angle, 0) # 循环运行本身需要0.15s左右
        
        # 超时或达到最大迭代次数
        stop_rotation(ws, ws2)
        print(f"\n⚠️ 未能找到完全平行的位置")
        print(f"最佳距离差: {best_diff:.4f}m")
        return 
        
    except Exception as exc:
        print(f"\n❌ 旋转过程出错: {exc}")
        try:
            stop_rotation(ws)
        except:
            pass
        return

def start_route(ws, route_writes, *, pause_on_emergency=False, use_table_state=False, obstacle_wait=None):
    """写入并启动路线。"""
    if pause_on_emergency:
        wait_until_route_idle(ws, pause_on_emergency=True)
        wait_for_emergency_release(ws, status_reader=get_agv_status)
    else:
        wait_until_route_idle(ws)
    # print("\n准备下发路线。")
    # ws = websocket.create_connection("ws://192.168.31.7:6060", timeout=5)
    if obstacle_wait is not None:
        status, _ = obstacle_wait(ws, check_guard=True)
        from .control.fork_motion import check_status
        check_status(status)
    table_set(ws, route_writes)
    if obstacle_wait is not None:
        status, _ = obstacle_wait(ws, check_guard=True)
        check_status(status)
    table_set(
        ws,
        [{"address": "250", "len": 1, "type": "int8", "data": [1]}],
    )
    if obstacle_wait is not None:
        verify_route_started(ws, pause_on_emergency=pause_on_emergency, use_table_state=use_table_state,
                             obstacle_wait=obstacle_wait)
    elif use_table_state:
        verify_route_started(
            ws, pause_on_emergency=pause_on_emergency, use_table_state=True,
        )
    elif pause_on_emergency:
        verify_route_started(ws, pause_on_emergency=True)
    else:
        verify_route_started(ws)
    print("路线已启动。")


def send_backward_navigation(ws, points, *, speed=0.5, turn_around=False,
                             camera=False, timeout=TABLE_TIMEOUT):
    """发送协议 ``backwardNavigation`` 路线并返回控制器原始响应。

    ``points`` 可以是 ``(x, y, yaw)``、包含 ``pose`` 的字典，或已经带有
    ``id``/``speed`` 的协议点。建图批次只使用 A、C 两个点；函数不修改
    TABLE 路线寄存器，调用方应在收到响应后用统一的路线等待器等待完成。
    """
    encoded = []
    for index, value in enumerate(points, start=1):
        if isinstance(value, dict):
            pose = value.get("pose", value)
            node_id = value.get("id", value.get("node_id", index))
            point_speed = value.get("speed", speed)
        else:
            pose = value
            node_id = index
            point_speed = speed
        if isinstance(pose, dict):
            x, y, yaw = pose["x"], pose["y"], pose.get("yaw", pose.get("t"))
        else:
            if len(pose) != 3:
                raise ValueError("backwardNavigation点位必须是(x,y,yaw)")
            x, y, yaw = pose
        encoded.append({
            "id": int(node_id), "x": float(x), "y": float(y),
            "t": float(yaw), "speed": float(point_speed),
        })
    if not encoded:
        raise ValueError("backwardNavigation路线不能为空")
    payload = {
        "cmd": "backwardNavigation",
        "camera": bool(camera),
        "turnAround": bool(turn_around),
        "data": encoded,
    }
    ws.send(json.dumps(payload))
    deadline = time.monotonic() + float(timeout)
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("backwardNavigation响应超时")
        setter = getattr(ws, "settimeout", None)
        if setter is not None:
            setter(max(0.01, remaining))
        response = json.loads(ws.recv())
        if not isinstance(response, dict):
            continue
        command = response.get("cmd", response.get("type"))
        if command not in (
            None, "backwardNavigation", "backwardNavigation_result",
            "backwardNavigationResult", "backward_navigation_result",
        ):
            continue
        code = response.get("code", response.get("status", 0))
        if code not in (None, 0, "0", True, "OK", "ok"):
            raise RuntimeError("backwardNavigation失败: %s" % response)
        return response


# 兼容现场脚本和测试使用的两个常见名称。
backward_navigation = send_backward_navigation
start_backward_navigation = send_backward_navigation


def send_navigation(ws, points, *, speed=0.5, timeout=TABLE_TIMEOUT):
    """发送协议 ``navigation`` 自由导航路线。

    动态建图时用它承载正向 S->A、C->S，避免依赖建图期间的 TABLE 路线
    控制器。响应只确认命令已被控制器接收，完成状态由调用方轮询。
    """
    encoded = []
    for index, value in enumerate(points, start=1):
        if isinstance(value, dict):
            pose = value.get("pose", value)
            node_id = value.get("id", value.get("node_id", index))
            point_speed = value.get("speed", speed)
        else:
            pose = value
            node_id = index
            point_speed = speed
        if isinstance(pose, dict):
            x, y, yaw = pose["x"], pose["y"], pose.get("yaw", pose.get("t"))
        else:
            if len(pose) != 3:
                raise ValueError("navigation点位必须是(x,y,yaw)")
            x, y, yaw = pose
        encoded.append({
            "id": int(node_id), "x": float(x), "y": float(y),
            "t": float(yaw), "speed": float(point_speed),
        })
    if not encoded:
        raise ValueError("navigation路线不能为空")
    ws.send(json.dumps({"cmd": "navigation", "data": encoded}))
    deadline = time.monotonic() + float(timeout)
    while time.monotonic() < deadline:
        ws.settimeout(max(0.01, deadline - time.monotonic()))
        response = json.loads(ws.recv())
        if not isinstance(response, dict):
            continue
        command = response.get("cmd", response.get("type"))
        if command not in (None, "navigation", "navigation_result",
                           "navigationResult"):
            continue
        code = response.get("code", response.get("status", 0))
        # 1001/1000 are documented route progress messages, not failures.
        if code not in (None, 0, "0", True, "OK", "ok", 1000, "1000", 1001, "1001"):
            raise RuntimeError("navigation失败: %s" % response)
        return response
    raise TimeoutError("navigation响应超时")


def wait_for_navigation(ws, target, *, timeout=ROUTE_TIMEOUT, tolerance=0.10):
    """等待自由导航到达目标，并在控制器报错时立即中止。"""
    target = tuple(float(value) for value in target)
    deadline = time.monotonic() + float(timeout)
    last = None
    while time.monotonic() < deadline:
        status = get_agv_status(ws)
        last = status
        errors = _error_codes(_status_error_value(status))
        if errors and set(errors) != {60001}:
            raise RuntimeError("navigation执行失败，控制器状态=%s" % status)
        pose = status.get("pos") if isinstance(status, dict) else None
        if isinstance(pose, dict) and all(k in pose for k in ("x", "y")):
            distance = math.hypot(float(pose["x"]) - target[0],
                                  float(pose["y"]) - target[1])
            if distance <= float(tolerance) and status.get("movement") in (0, False, "0", None):
                return status
        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.monotonic())))
    raise TimeoutError("navigation到达目标超时，最后状态=%s" % last)


def verify_route_started(ws, timeout=TABLE_TIMEOUT, *, pause_on_emergency=False,
                         use_table_state=False, obstacle_wait=None):
    """确认启动位写入后控制器确实接受了路线。"""
    deadline = time.monotonic() + timeout
    last_table_state = None
    try:
        while time.monotonic() < deadline:
            status = get_agv_status(ws)
            if obstacle_wait is not None and status.get('issoftpause') is True:
                if (use_table_state and set(_error_codes(_status_error_value(status))) <= {0, 10003, 60001}
                        and status.get('emgstop') is False and read_table_u8(ws, '211') not in (None, 0)):
                    # Committed once; the retained task is handled by the running-route wait.
                    return status
                status, paused_seconds = obstacle_wait(ws, status)
                deadline += paused_seconds
            if pause_on_emergency:
                status, paused_seconds = wait_for_emergency_release(
                    ws, status, status_reader=get_agv_status,
                )
                deadline += paused_seconds
            _print_route_diagnostic(status, "路线启动状态变化")
            movement = status.get("movement")
            goalfinish = status.get("goalfinish")
            current_path_size = status.get("currentpathsize")
            error_codes = _error_codes(_status_error_value(status))
            # 60001 常作为上一条 clearTask 的历史状态残留。只要没有其它
            # 错误，不能在启动位刚写入后立即判定本次路线失败；控制器仍可能
            # 正在装载新路线。若直到 timeout 仍未出现运行状态，再在函数末尾
            # 报“没有真正启动”。
            only_stale_clear_status = _status_has_only_stale_clear(status)
            if _status_has_explicit_error(status) and not only_stale_clear_status:
                _print_route_diagnostic(status, "路线启动失败：控制器返回错误")
                if 10020 in _error_codes(_status_error_value(status)):
                    _print_actual_pose_diagnostic(ws, "10020路线脱离")
                raise RuntimeError(
                    "路线没有真正启动：控制器拒绝启动路线，未自动重发路线"
                )
            if use_table_state:
                table_state = read_table_u8(ws, "211")
                if table_state != last_table_state:
                    print(f"路线启动确认：TABLE 0x211={table_state}，movement={movement}", flush=True)
                    last_table_state = table_state
                if table_state not in (None, 0):
                    return status
            elif movement not in (0, False, "0") or (
                current_path_size not in (None, 0)
                and str(goalfinish) != "-2"
            ):
                return status
            time.sleep(STATUS_INTERVAL)
    except KeyboardInterrupt:
        print_cached_route_diagnostic("Ctrl+C中断，最近一次控制器状态")
        raise
    except RuntimeError as exc:
        # 本函数已经打印了控制器拒绝启动时的完整状态；交给上层继续记录，
        # 避免同一状态在同一条路线中重复刷屏。
        if str(exc).startswith("路线没有真正启动："):
            raise
        print_cached_route_diagnostic("读取路线启动状态异常：%s" % exc)
        raise
    except Exception as exc:
        print_cached_route_diagnostic("读取路线启动状态异常：%s" % exc)
        raise
    print_cached_route_diagnostic("路线启动失败")
    if use_table_state:
        print(f"路线启动失败：最后TABLE 0x211={last_table_state}，未观察到路线运行状态。", flush=True)
    raise RuntimeError("路线没有真正启动，控制器仍处于空闲或报错状态")


def wait_until_route_idle(ws, timeout=TABLE_TIMEOUT, *, pause_on_emergency=False):
    from .control.route_executor import wait_until_route_idle as wait
    return wait(ws, timeout, pause_on_emergency=pause_on_emergency, _services=(
        read_table_u8, get_agv_status, wait_for_emergency_release, time, STATUS_INTERVAL,
    ))

def go_straight_to_dest(ws, dest_point, current_point):
    """
    将目标点垂直映射到当前点的yaw方向直线上
    
    参数:
        dest_point: 目标点B，格式为 (x, y, yaw) 或 [x, y, yaw]
        current_point: 当前点A，格式为 (x, y, yaw) 或 [x, y, yaw]
    
    返回:
        projected_point: 投影后的目标点，格式为 (x, y, yaw)
                        其中yaw为当前点A的方向
    """

    # 向量 AB = (x1-x, y1-y)，即从当前点指向目标点的向量
    # 方向向量 d = (cos(yaw), sin(yaw))，即当前点的单位方向向量
    # t = AB · d，表示向量AB在方向d上的投影长度

    # 解包坐标和方向
    x, y, yaw = current_point[0], current_point[1], current_point[2]
    x1, y1, yaw1 = dest_point[0], dest_point[1], dest_point[2]
    
    # 计算投影参数t
    # t是目标点在当前点方向上的投影距离
    t = (x1 - x) * math.cos(yaw) + (y1 - y) * math.sin(yaw)
    
    # 计算投影点坐标
    x_proj = x + t * math.cos(yaw)
    y_proj = y + t * math.sin(yaw)
    
    # 投影后的方向设置为当前点的方向
    yaw_proj = yaw
    
    # 返回投影后的点
    point_20 =  (x_proj, y_proj, yaw_proj)
    point_19 = current_point
    nodes = [
        (19, point_19, ROUTE_STRAIGHT),
        (20, point_20, ROUTE_CURVE),
        ]
    # 构建路线
    route_writes = build_route(nodes)
    start_route(ws, route_writes)
    # 等待到达终点
    wait_until_stopped2(ws, 3600, left_flag=False, right_flag=True)

def drive_to_point_with_right_wall(ws, goal_x, target_distance=0.08,
                                   timeout=120.0, x_tolerance=0.1,
                                   distance_tolerance=0.015,
                                   steering_speed=1.0):
    """低速闭环行驶到目标 x，并将 AGV 右侧与墙的距离保持在目标值。"""
    ws2 = websocket.create_connection("ws://192.168.31.7:1202", timeout=TABLE_TIMEOUT)
    deadline = time.monotonic() + timeout
    stable_count = 0

    # 正舵角为逆时针，负舵角为顺时针；右侧距离过大时向右修正。
    steering_gain = 4.0
    max_steering_angle = 0.157
    max_forward_speed = 0.2
    near_goal_speed = 0.08
    near_goal_distance = 0.5
    min_crawl_speed = 0.05
    kp = 0.3
    pass_reached = False
    x_reached = False
    try:
        while time.monotonic() < deadline:
            pose = read_car_pose_from_ws(ws)
            if pose is None:
                continue
            x_error = float(goal_x) - pose["x"]
            # print(x_error)
            results = calc_LR_Distance(left_flag=False, right_flag=True)
            right_data = results["right"]
            measured_distance = right_data.get("min_distance")

            if (abs(x_error) <= x_tolerance):
                x_reached = True
            distance_error = None
            distance_reached = False
            if measured_distance is not None:
                distance_error = float(measured_distance) - target_distance
                distance_reached = abs(distance_error) <= distance_tolerance

            # if x_reached and distance_reached:
            if x_reached or pass_reached:
                # print("pass_reached = True")
                pass_reached = True
                if read_table_u8(ws, "55") == 1:
                    print("已碰到碰撞开关")
                    remoteControl(ws2, 0.0, 0.0, steering_speed)
                    return True
                else:
                    remoteControl(ws2, -near_goal_speed, 0.0, steering_speed)
                    continue
                # stable_count += 1
                # remoteControl(ws2, 0.0, 0.0, steering_speed)
                # if stable_count >= 3:
                #     print("已到达目标 x 位置，且右侧距离墙壁 %.3f m。" % measured_distance)
                #     return True
                # time.sleep(0.05)
                # continue

            if not right_data.get("exists") or measured_distance is None:
                remoteControl(ws2, 0.0, 0.0, steering_speed)
                stable_count = 0
                time.sleep(0.05)
                continue

            stable_count = 0
            # xvel 是车体前进速度，使用当前航向将地图 x 误差投影到车体前向。
            forward_error = x_error * math.cos(pose["yaw"])
            speed_limit = (
                near_goal_speed
                if abs(x_error) <= near_goal_distance
                else max_forward_speed
            )
            forward_speed = max(-speed_limit,
                                min(speed_limit, kp * forward_error))
            if abs(forward_speed) < min_crawl_speed and (not x_reached or not distance_reached):
                crawl_direction = forward_error if abs(forward_error) > 1e-6 else 1.0
                # steering_velocity = math.copysign(steering_speed, crawl_direction)
                forward_speed = math.copysign(min_crawl_speed, crawl_direction)

            if distance_error is None:
                distance_error = 0.0
            elif abs(distance_error) <= distance_tolerance:
                distance_error = 0.0
            elif measured_distance < target_distance:
                distance_span = (
                    right_data.get("max_distance")
                    - right_data.get("min_distance")
                )
                if distance_span < distance_tolerance:
                    distance_error = 0.0
                elif right_data.get("nearest_corner") == "right_front":
                    distance_error = -distance_error

            steering_angle = max(-max_steering_angle,
                                 min(max_steering_angle,
                                     -steering_gain * distance_error))

            remoteControl(ws2, forward_speed, steering_angle, steering_speed)

        raise TimeoutError("闭环行驶在 %.1f 秒内未达到目标。" % timeout)
    finally:
        remoteControl(ws2, 0.0, 0.0, 0.0)
        ws2.close()

def drive_to_point_with_right_wall_return(ws, goal_x, target_distance=0.08,
                                   timeout=120.0, x_tolerance=0.2,
                                   distance_tolerance=0.015,
                                   steering_speed=1.0):
    """低速闭环行驶到目标 x，并将 AGV 右侧与墙的距离保持在目标值。"""
    ws2 = websocket.create_connection("ws://192.168.31.7:1202", timeout=TABLE_TIMEOUT)
    deadline = time.monotonic() + timeout
    stable_count = 0

    # 正舵角为逆时针，负舵角为顺时针；右侧距离过大时向右修正。
    steering_gain = 4.0
    max_steering_angle = 0.157
    max_forward_speed = 0.5
    min_crawl_speed = 0.05
    kp = 0.3

    try:
        while time.monotonic() < deadline:
            pose = read_car_pose_from_ws(ws)
            if pose is None:
                continue
            x_error = float(goal_x) - pose["x"]
            print(x_error)
            results = calc_LR_Distance(left_flag=False, right_flag=True)
            right_data = results["right"]
            measured_distance = right_data.get("min_distance")
            adjust_distance = right_data.get("max_distance")

            if not right_data.get("exists") or measured_distance is None:
                remoteControl(ws2, 0.0, 0.0, steering_speed)
                stable_count = 0
                time.sleep(0.05)
                continue

            distance_error = float(measured_distance) - target_distance
            x_reached = abs(x_error) <= x_tolerance
            distance_reached = abs(distance_error) <= distance_tolerance

            # if x_reached and distance_reached:
            if x_reached:
                stable_count += 1
                remoteControl(ws2, 0.0, 0.0, steering_speed)
                if stable_count >= 3:
                    print("已到达目标 x 位置，且右侧距离墙壁 %.3f m。" % measured_distance)
                    return True
                time.sleep(0.05)
                continue

            stable_count = 0
            # xvel 是车体前进速度，使用当前航向将地图 x 误差投影到车体前向。
            forward_error = x_error * math.cos(pose["yaw"])
            forward_speed = max(-max_forward_speed,
                                min(max_forward_speed, kp * forward_error))
            if abs(forward_speed) < min_crawl_speed and (not x_reached or not distance_reached):
                crawl_direction = forward_error if abs(forward_error) > 1e-6 else 1.0
                # steering_velocity = math.copysign(steering_speed, crawl_direction)
                forward_speed = math.copysign(min_crawl_speed, crawl_direction)
            
            if (abs(adjust_distance) > target_distance):
                if ((right_data.get("max_distance") - right_data.get("min_distance")) < 0.015):
                    distance_error = 0.0
                else:
                    if (right_data.get("nearest_corner") == "right_rear"):
                        distance_error = -distance_error

            steering_angle = max(-max_steering_angle,
                                 min(max_steering_angle,
                                     -steering_gain * distance_error))

            remoteControl(ws2, forward_speed, steering_angle, steering_speed)

        raise TimeoutError("闭环行驶在 %.1f 秒内未达到目标。" % timeout)
    finally:
        remoteControl(ws2, 0.0, 0.0, 0.0)
        ws2.close()

def set_motion_parameters(ws, steering_speed, acceleration, deceleration):
    """只写现场约定的三个运动寄存器，且按224/600/604顺序写入。"""
    for address, value in (
        ("224", steering_speed),
        ("600", acceleration),
        ("604", deceleration),
    ):
        write_table_float(ws, address, value)


def set_point4_to_point5_motion_parameters(ws):
    """写入4->5取货准备路线使用的224/600/604参数。"""
    set_motion_parameters(ws, 1.0, 1.0, 1.0)


def set_loading_motion_parameters(ws):
    """写入5->16->17->18->20进库路线使用的224/600/604参数。"""
    set_motion_parameters(ws, 0.25, 1.0, 0.05)


def set_return_motion_parameters(ws):
    """写入20->18->17->16->5->4返回路线使用的224/600/604参数。"""
    set_motion_parameters(ws, 1.0, 1.0, 1.0)


def set_fixed_loading_motion_parameters(ws):
    """兼容旧入口：写入定点模式进库路线2参数。"""
    _set_fixed_stage_parameters(ws, "loading_route2")


def set_fixed_return_motion_parameters(ws):
    """兼容旧入口：写入定点模式返回参数。"""
    _set_fixed_stage_parameters(ws, "return")


def set_camera_pickup_motion_parameters(ws):
    """写入4->动态预备点->动态取货点的相机取货参数。"""
    for address, value in (
        ("600", 0.3), ("604", 0.05), ("608", 0.3),
        ("60C", 1.8), ("610", 1.8),
    ):
        write_table_float(ws, address, value)


# Camera流程的阶段入口。相机只提供动态点位；运动参数沿用fixed现场
# 参数表，避免两套寄存器配置长期漂移。保留原有camera函数供旧调用兼容。
def set_camera_approach_parameters(ws):
    """相机扫描结束到POINT_4的进场参数。

    v14现场版本在这一步不额外改写控制器运动参数，而是沿用扫描/上
    一阶段已经生效的参数。相机动态取货的参数在到达POINT_4后由
    ``set_camera_pickup_parameters``单独设置，因此这里保持空操作，避免
    在路线启动前写入整套fixed pickup参数导致控制器清线。
    """
    return None


def set_camera_pickup_parameters(ws):
    _set_fixed_stage_parameters(ws, "pickup")


def set_camera_pickup_return_parameters(ws):
    # camera 取货后 1->55->入口属于 fixed loading_route1 阶段；
    # 不能继续使用取货阶段参数，否则相机路线与 fixed 现场参数组不一致。
    _set_fixed_stage_parameters(ws, "loading_route1")


def set_camera_loading_route2_parameters(ws):
    _set_fixed_stage_parameters(ws, "loading_route2")


def set_camera_return_parameters(ws):
    _set_fixed_stage_parameters(ws, "return")


def set_camera_final_return_parameters(ws):
    _set_fixed_stage_parameters(ws, "final_return")


def set_fixed_pickup_motion_parameters(ws):
    """写入定点模式靠近固定货箱时使用的慢速参数。"""
    _set_fixed_stage_parameters(ws, "pickup")


def set_fixed_flow_220(ws):
    """写入定点模式非取货路线使用的0x220参数。"""
    write_table_float(ws, "220", CONFIG["fixed_route_parameters"]["approach"]["最大速度"])


def set_fixed_pickup_flow_220(ws):
    """写入定点模式取货路线使用的0x220参数。"""
    write_table_float(ws, "220", CONFIG["fixed_route_parameters"]["pickup"]["最大速度"])


def set_fixed_loading_flow_220(ws):
    """写入定点模式进库路线使用的0x220参数。"""
    write_table_float(ws, "220", CONFIG["fixed_route_parameters"]["loading_route1"]["最大速度"])


def set_fixed_flow_224(ws):
    """写入定点模式全流程使用的0x224参数。"""
    write_table_float(ws, "224", CONFIG["fixed_route_parameters"]["approach"]["最大转向角时线速度"])


_FIXED_PARAMETER_ADDRESSES = (
    ("220", "最大速度"),
    ("224", "最大转向角时线速度"),
    ("600", "基本加速度"),
    ("604", "基本减速度"),
    ("608", "舵轮加速度"),
    ("60C", "最大减速距离"),
    ("610", "一级减速距离"),
    ("614", "一级减速速度"),
    ("618", "二级减速距离"),
    ("61C", "二级减速速度"),
)


def _set_fixed_stage_parameters(ws, stage):
    """兼容旧入口，统一通过 canonical MotionProfile 写入寄存器。"""
    return _apply_motion_profile(
        ws, stage, config=CONFIG, writer=write_table_float,
    )


def set_fixed_approach_parameters(ws):
    """定点模式第1箱当前实际位置->POINT_4参数。"""
    _set_fixed_stage_parameters(ws, "approach")


def set_dynamic_mapping_parameters(ws, speed=None):
    """初始化动态建图的 TABLE 运动参数。

    建图路线仍使用普通 TABLE 导航，但不能依赖控制器上一次路线留下的
    速度寄存器。其余参数复用已验证的 ``approach`` profile，最大速度和
    大舵角限速由动态批次的 ``mapping_speed_m_s`` 覆盖。
    """
    from .control.motion import MotionProfile

    values = dict(CONFIG["fixed_route_parameters"]["approach"])
    if speed is None:
        speed = (CONFIG.get("dynamic_single_box", {}) or {}).get(
            "mapping_speed_m_s", 0.5,
        )
    speed = float(speed)
    if speed <= 0.0:
        raise ValueError("动态建图速度必须大于0")
    values["最大速度"] = speed
    values["最大转向角时线速度"] = min(
        float(values["最大转向角时线速度"]), speed,
    )
    profile = MotionProfile.from_mapping(values)
    for address, value in profile.as_table_values().items():
        write_table_float(ws, address, value)
    return profile


def set_fixed_pickup_parameters(ws):
    """定点模式固定取货路线参数。"""
    _set_fixed_stage_parameters(ws, "pickup")


def set_fixed_loading_route1_parameters(ws):
    """定点模式进库路线1参数。"""
    _set_fixed_stage_parameters(ws, "loading_route1")


def set_fixed_loading_route2_parameters(ws):
    """定点模式进库路线2参数；首箱PID是否启用由流程配置决定。"""
    _set_fixed_stage_parameters(ws, "loading_route2")


def set_fixed_return_parameters(ws):
    """定点模式放货降叉后返回5点或13点参数。"""
    _set_fixed_stage_parameters(ws, "return")


def set_fixed_finish_parameters(ws):
    """兼容旧入口：定点模式第6箱最终返回参数。"""
    set_fixed_final_return_parameters(ws)


def set_fixed_final_return_parameters(ws):
    """写入定点模式第六箱动态最终返回路线参数。"""
    _set_fixed_stage_parameters(ws, "final_return")


def set_garage_return_parameters(ws):
    """写入启动时回库到56点使用的完整运动参数组。"""
    _set_fixed_stage_parameters(ws, "garage_return")


def set_camera_loading_motion_parameters(ws):
    """写入动态取货点返回并进库的参数。"""
    for address, value in (
        ("224", 0.25), ("600", 1.0), ("604", 0.05),
        ("608", 1.0), ("60C", 1.0), ("610", 1.0),
    ):
        write_table_float(ws, address, value)


def set_AGV_vel(ws, fast_or_slow, basic_deceleration=None):
    """兼容旧名称；仅更新224、600、604，不覆盖其它现场参数。"""
    if fast_or_slow == "fast":
        set_motion_parameters(ws, 0.25, 0.5, 0.2 if basic_deceleration is None else basic_deceleration)
    elif fast_or_slow == "slow":
        set_motion_parameters(ws, 0.25, 3.0, 0.05)
    else:
        raise ValueError("速度档位必须为 fast 或 slow")


# Keep the historical import surface and monkeypatch hooks.
from .transport.drive_client import remoteControl, remote_control_tcp
from .core import terminal


def _rotation_services():
    from .control.rotation import RotationServices
    return RotationServices(
        config=CONFIG, clock=time, connect=websocket.create_connection,
        read_pose=read_car_pose_from_ws, get_status=get_agv_status,
        read_steering=read_float_from_table, send=remoteControl,
        remote_tcp=remote_control_tcp, wait_idle=wait_until_route_idle,
        feedback_pose=_rotation_feedback_pose,
    )
