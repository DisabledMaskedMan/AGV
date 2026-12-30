"""The single field-tested rotation state machine.

The legacy route_control facade supplies explicit services for compatibility.
New callers use the default transport services directly.
"""
import math
import time
from dataclasses import dataclass, field
import websocket
from ..config import CONFIG, TABLE_TIMEOUT
from ..lidar import normalize_angle
from ..transport.status_client import read_car_pose_from_ws, get_agv_status
from ..transport.table_client import read_float_from_table
from ..transport.drive_client import remoteControl, remote_control_tcp
from .route_executor import wait_until_route_idle
from .fork_motion import ObservedSoftStop
from ..core import terminal


@dataclass
class RotationServices:
    config: object = field(default_factory=lambda: CONFIG)
    clock: object = time
    connect: object = websocket.create_connection
    read_pose: object = read_car_pose_from_ws
    get_status: object = get_agv_status
    read_steering: object = read_float_from_table
    send: object = remoteControl
    remote_tcp: object = remote_control_tcp
    wait_idle: object = wait_until_route_idle
    feedback_pose: object = None
    voice_connect: object = websocket.create_connection
    read_laser_mask: object = None
    read_laser_area: object = None
    write_laser_area: object = None


def _default_read_laser_mask(ws):
    from ..transport.table_client import read_table_u8
    return read_table_u8(ws, "162", timeout=0.5, retries=1)


def _default_read_laser_area(ws):
    from ..transport.table_client import TableClient
    result = TableClient(ws, timeout=0.5).read("480", 2, "uint16")
    return result[0] if isinstance(result, (list, tuple)) and len(result) == 1 else result


def _default_write_laser_area(ws, area):
    from ..table_api import table_set
    table_set(ws, [{"address": "480", "len": 2, "type": "uint16", "data": [int(area)]}])


def _switch_rotation_laser_area(ws, target_area, *, read_area, write_area, label):
    target = int(target_area)
    write_area(ws, target)
    actual = read_area(ws)
    if isinstance(actual, (list, tuple)) and len(actual) == 1:
        actual = actual[0]
    if type(actual) is not int or actual != target:
        raise RuntimeError(f"原地调头{label}未确认：0x480 期望 {target}，实际 {actual!r}")


def _announce_rotation(ws, config, connect):
    """在单独连接上请求语音；失败不影响旋转。

    实车默认连接时放后台线程异步发送，避免新建 WebSocket 握手阻塞调头启动；
    单元测试注入自定义 connect 时保持同步执行，便于确定性断言。
    """
    from ..transport.table_client import TableClient
    import threading
    import time as wall_time
    url = getattr(ws, "url", None)
    if not isinstance(url, str) or not url.startswith(("ws://", "wss://")):
        try:
            import ssl
            sock = ws.sock
            host, port = sock.getpeername()[:2]
            host = "[" + host + "]" if ":" in host else host
            scheme = "wss" if isinstance(sock, ssl.SSLSocket) else "ws"
            url = "%s://%s:%s" % (scheme, host, port)
        except Exception:
            url = config.get("rotate_in_place", {}).get("table_url", "ws://192.168.31.7:6060")

    def _send_voice():
        voice_ws = None
        deadline = wall_time.monotonic() + 2.0
        try:
            voice_ws = connect(url, timeout=2.0)
            remaining = deadline - wall_time.monotonic()
            if remaining <= 0:
                raise TimeoutError("语音请求超时")
            response = TableClient(voice_ws, timeout=remaining, retries=0).write([{
                "address": "350", "len": 16, "type": "string",
                "cmd": "write", "data": ["turn.mp3"],
            }])
            if response.get("code") not in (0, "0"):
                raise RuntimeError("语音回复未明确确认成功：%s" % response)
            terminal.detail("[原地掉头] 语音请求已受理，实际播放请现场确认。", flush=True)
        except Exception as exc:
            print("[原地掉头] 语音请求失败或未确认：%s；继续调头。" % exc, flush=True)
        finally:
            if voice_ws is not None:
                try:
                    voice_ws.close()
                except Exception:
                    pass

    if connect is websocket.create_connection:
        threading.Thread(target=_send_voice, name="rotation_voice", daemon=True).start()
        return
    _send_voice()


def _rotation_real_errors(errors):
    """Ignore 0, 60001 and 10060 (stale route timeout) while retaining all other/unknown errors."""
    if errors is None or errors is False:
        return []
    if isinstance(errors, (list, tuple, set)):
        return [value for value in errors if str(value).strip() not in ("0", "60001", "10060", "10032", "20202", "20215")]
    if str(errors).strip() in ("", "0", "[]", "60001", "10060", "10032", "20202", "20215"):
        return []
    return [errors]


def _rotation_pause_reason(status):
    """Return pause reason for recoverable soft-stop/collision pauses, else None.

    Raises RuntimeError immediately on hard faults (emgstop, wheellock, non-10003 errors).
    """
    if not isinstance(status, dict):
        return None
    if status.get("emgstop") or status.get("emgStop"):
        raise RuntimeError("旋转中检测到急停")
    if status.get("wheellock") or status.get("wheelLock"):
        raise RuntimeError("旋转中检测到轮锁")
    real_errors = (
        _rotation_real_errors(status.get("errorcode"))
        + _rotation_real_errors(status.get("errcode"))
    )
    hard_errors = [e for e in real_errors if str(e).strip() != "10003"]
    if hard_errors:
        raise RuntimeError("旋转中底盘报错：%r" % hard_errors)
    has_soft = (
        bool(status.get("issoftpause") or status.get("isSoftPause"))
        or any(str(e).strip() == "10003" for e in real_errors)
    )
    has_collision = bool(status.get("collisionwarning") or status.get("collisionWarning"))
    if has_soft and has_collision:
        return "软急停及底盘防撞触发"
    if has_soft:
        return "软急停（行人检测/避障/外部软停）"
    if has_collision:
        return "底盘防撞触发"
    return None


def _chassis_stopped(status, max_yaw_rate):
    """Require actual speed feedback. Repeated map poses alone do not prove a stop."""
    if not isinstance(status, dict) or status.get("movement") not in (0, "0"):
        return False
    try:
        velocity = status["agvSpeed"]
        vx, omega = float(velocity["x"]), float(velocity["t"])
    except (KeyError, TypeError, ValueError, OverflowError):
        return False
    return (math.isfinite(vx) and math.isfinite(omega) and
            abs(vx) < 0.01 and abs(omega) <= max_yaw_rate)


def read_rotation_feedback_pose(ws, source, services=None):
    """Read TABLE 0x100 pose and check chassis safety for both yaw sources."""
    services = services or RotationServices()
    read_car_pose_from_ws = services.read_pose
    get_agv_status = services.get_status
    pose = read_car_pose_from_ws(ws, timeout=1.0)
    status = get_agv_status(ws, timeout=1.0)
    if not isinstance(status, dict):
        raise RuntimeError("旋转状态反馈格式无效")
    if status.get("emgstop") or status.get("emgStop"):
        raise RuntimeError("旋转中检测到急停")
    if status.get("wheellock") or status.get("wheelLock"):
        raise RuntimeError("旋转中检测到轮锁")
    if status.get("issoftpause") or status.get("isSoftPause"):
        raise ObservedSoftStop("旋转中检测到软暂停", status)
    real_errors = (_rotation_real_errors(status.get("errorcode")) +
                   _rotation_real_errors(status.get("errcode")))
    if real_errors:
        raise RuntimeError("旋转中底盘报错：%r" % real_errors)
    # Reuse the status read paired with this pose, without another 6060 request.
    if "movement" in status or "agvSpeed" in status:
        pose = dict(pose, _rotation_status=status)
    if source == "table":
        if not status:
            raise RuntimeError("旋转状态反馈为空")
        try:
            valid_pose = all(math.isfinite(float(pose[key])) for key in ("x", "y", "yaw"))
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise RuntimeError("旋转 TABLE 0x100 位姿不可用") from exc
        if not valid_pose:
            raise RuntimeError("旋转 TABLE 0x100 位姿包含非有限数值")
        return pose
    try:
        yaw = float(status["pos"]["theta"])
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError("旋转状态航向不可用") from exc
    if not math.isfinite(yaw):
        raise RuntimeError("旋转状态航向不是有限数值")
    return dict(pose, yaw=yaw)

def _fast_turn_stop_deg(v, brake, release_v, *, delay=0.30, tau=1.827, wheelbase=0.935, scale=1.0):
    """Exact stopping angle (deg) for the 20Hz first-order chassis filter + active brake."""
    v = max(0.0, float(v))
    s = v * delay
    if brake > 0.01 and v > release_v:
        t_b = tau * math.log((v + brake) / (release_v + brake))
        s += tau * (v - release_v) - brake * t_b
        v_after = max(0.0, release_v * math.exp(-delay / tau) - brake * (1.0 - math.exp(-delay / tau)))
        s += 0.5 * (release_v + v_after) * delay
        if v_after > 0.047:
            s += tau * (v_after - 0.047) + 0.047 * 0.047 / (2.0 * 0.18)
        else:
            s += v_after * v_after / (2.0 * 0.18)
    else:
        if v > 0.047:
            s += tau * (v - 0.047) + 0.047 * 0.047 / (2.0 * 0.18)
        else:
            s += v * v / (2.0 * 0.18)
    return math.degrees(s / wheelbase) * float(scale)


def _rotate_in_place_1202(
    ws, angle=None, target_yaw=None, speed=None, min_speed=None,
    steering_angle=None, steering_speed=None, steering_tolerance=None,
    steering_timeout=None, drive_url=None, drive_polarity=1,
    slow_down_angle=None, yaw_tolerance=None, timeout=None,
    control_period=None, settle_samples=None, max_position_drift=None,
    min_rotate_speed=None, stop_hold_time=None, max_stop_yaw_rate=None,
    stop_settle_samples=None, stop_hold_timeout=None,
    steer_return_hold_time=None, hold_position=None, position_tolerance=None,
    position_correction_speed=None, position_correction_timeout=None,
    position_correction_max_distance=None, require_route_idle=False,
    allow_high_speed=False, max_angular_speed=None, min_angular_speed=None,
    clockwise_thetavel_sign=None, cascade_control_enabled=None,
    yaw_position_kp=None, max_desired_yaw_rate=None,
    yaw_rate_to_xvel_gain=None, yaw_rate_kp=None, yaw_rate_ki=None,
    yaw_rate_integral_limit=None,
    announce_voice=True, _services=None, *, stop_lead_angle_deg=None,
    verify_stop_speed=False, quick_return=False, fast_turn=None,
    brake_xvel=None, boost_xvel=None, turn_check=None, turn_direction=None,
    restore_laser_area=None,
):
    """1202 单舵轮原地旋转状态机；6060 仅用于反馈。"""
    services = _services or RotationServices()
    CONFIG = services.config
    time = services.clock
    read_car_pose_from_ws = services.read_pose
    get_agv_status = services.get_status
    read_float_from_table = services.read_steering
    remoteControl = services.send
    remote_control_tcp = services.remote_tcp
    wait_until_route_idle = services.wait_idle
    _rotation_feedback_pose = services.feedback_pose or (
        lambda ws, source: read_rotation_feedback_pose(ws, source, services)
    )
    cfg = CONFIG.get("rotate_in_place", {})
    if quick_return and fast_turn is True:
        raise ValueError("quick_return 与 fast_turn 不能同时开启")
    if fast_turn is None:
        fast_turn = bool(cfg.get("fast_turn_enabled", False)) and not quick_return and not bool(cfg.get("cascade_control_enabled", False) if cascade_control_enabled is None else cascade_control_enabled)
    if quick_return and (target_yaw is not None or angle not in (None, 180.0)
            or slow_down_angle is not None or stop_hold_time is not None
            or steering_speed is not None or stop_lead_angle_deg is not None):
        raise ValueError("快速回舵仅支持默认 +180° 参数")
    feedback_yaw_source = cfg.get("feedback_yaw_source", "table")
    if feedback_yaw_source not in ("table", "status"):
        raise ValueError("feedback_yaw_source 必须为 table 或 status")
    default_lead = stop_lead_angle_deg is None
    if default_lead:
        stop_lead_angle_deg = cfg.get("stop_lead_angle_deg", 0.0)
    stop_lead_angle = math.radians(float(stop_lead_angle_deg))
    if not math.isfinite(stop_lead_angle) or stop_lead_angle < 0:
        raise ValueError("stop_lead_angle_deg 必须是非负有限数值")
    if speed is None:
        speed = max_angular_speed
    if min_speed is None:
        min_speed = min_angular_speed
    default_speed = speed is None
    speed = cfg.get("drive_speed_m_s", 0.40) if default_speed else speed
    min_speed = cfg.get("min_drive_speed_m_s", 0.01) if min_speed is None else min_speed
    min_rotate_speed = cfg.get("min_rotate_speed_m_s", min_speed) if min_rotate_speed is None else min_rotate_speed
    steering_angle = cfg.get("steering_angle_rad", 1.57) if steering_angle is None else steering_angle
    steering_speed = cfg.get("steering_speed_rad_s", 0.20) if steering_speed is None else steering_speed
    steering_tolerance = cfg.get("steering_tolerance_rad", 0.06) if steering_tolerance is None else steering_tolerance
    steering_timeout = cfg.get("steering_timeout", 8.0) if steering_timeout is None else steering_timeout
    drive_url = drive_url or cfg.get("drive_url", "ws://192.168.31.7:1202")
    timeout = cfg.get("timeout", 120.0) if timeout is None else timeout
    yaw_tolerance = math.radians(cfg.get("yaw_tolerance_deg", 1.0)) if yaw_tolerance is None else yaw_tolerance
    default_slow_down = slow_down_angle is None
    slow_down_angle = math.radians(cfg.get("slow_down_angle_deg", 60.0)) if default_slow_down else slow_down_angle
    control_period = cfg.get("control_period", 0.01) if control_period is None else control_period
    stop_hold_time = cfg.get("stop_hold_time", 0.5) if stop_hold_time is None else stop_hold_time
    max_stop_yaw_rate = cfg.get("max_stop_yaw_rate", 0.02) if max_stop_yaw_rate is None else max_stop_yaw_rate
    if stop_settle_samples is None:
        stop_settle_samples = (
            int(settle_samples) if settle_samples is not None
            else cfg.get("stop_settle_samples", 5)
        )
    stop_settle_samples = int(stop_settle_samples)
    stop_hold_timeout = cfg.get("stop_hold_timeout", 3.0) if stop_hold_timeout is None else stop_hold_timeout
    steer_return_hold_time = cfg.get("steer_return_hold_time", 0.5) if steer_return_hold_time is None else steer_return_hold_time
    max_position_drift = cfg.get("max_position_drift", 3.0) if max_position_drift is None else max_position_drift
    hold_position = cfg.get("position_hold_enabled", False) if hold_position is None else bool(hold_position)
    position_tolerance = cfg.get("position_tolerance_m", 0.05) if position_tolerance is None else position_tolerance
    position_correction_speed = cfg.get("position_correction_speed_m_s", 0.08) if position_correction_speed is None else position_correction_speed
    position_correction_timeout = cfg.get("position_correction_timeout", 8.0) if position_correction_timeout is None else position_correction_timeout
    position_correction_max_distance = cfg.get("position_correction_max_distance_m", 0.50) if position_correction_max_distance is None else position_correction_max_distance
    cascade_control_enabled = (
        cfg.get("cascade_control_enabled", False)
        if cascade_control_enabled is None else bool(cascade_control_enabled)
    )
    yaw_position_kp = cfg.get("yaw_position_kp", 1.0) if yaw_position_kp is None else yaw_position_kp
    max_desired_yaw_rate = cfg.get("max_desired_yaw_rate", 0.8) if max_desired_yaw_rate is None else max_desired_yaw_rate
    yaw_rate_to_xvel_gain = cfg.get("yaw_rate_to_xvel_gain", 0.5) if yaw_rate_to_xvel_gain is None else yaw_rate_to_xvel_gain
    yaw_rate_kp = cfg.get("yaw_rate_kp", 0.20) if yaw_rate_kp is None else yaw_rate_kp
    yaw_rate_ki = cfg.get("yaw_rate_ki", 0.05) if yaw_rate_ki is None else yaw_rate_ki
    yaw_rate_integral_limit = cfg.get("yaw_rate_integral_limit", 0.5) if yaw_rate_integral_limit is None else yaw_rate_integral_limit

    if clockwise_thetavel_sign not in (None, -1, 1):
        raise ValueError("clockwise_thetavel_sign 只能为 -1 或 1")
    if turn_direction is not None:
        td_norm = str(turn_direction).strip().lower()
        if td_norm in ("cw", "clockwise"):
            turn_direction = "cw"
        elif td_norm in ("ccw", "counterclockwise"):
            turn_direction = "ccw"
        else:
            raise ValueError("turn_direction 只能为 'cw'、'ccw' 或 None")
    if target_yaw is not None and angle is not None:
        raise ValueError("target_yaw 和 angle 不能同时传入")
    if angle is not None and (not math.isfinite(float(angle)) or abs(float(angle)) > 360.0):
        raise ValueError("angle 必须位于 [-360, 360] 度")
    if target_yaw is not None and not math.isfinite(float(target_yaw)):
        raise ValueError("target_yaw 必须是有限数值")
    if (not math.isfinite(float(speed)) or not math.isfinite(float(min_speed)) or
            not math.isfinite(float(min_rotate_speed)) or float(speed) <= 0.0 or
            float(min_speed) <= 0.0 or float(min_rotate_speed) <= 0.0 or
            float(min_speed) > float(speed) or float(min_rotate_speed) > float(speed)):
        raise ValueError("旋转速度参数必须满足 0 < 最低速度 <= 最大速度，单位 m/s")
    max_drive_speed = float(cfg.get("max_drive_speed_m_s", 1.50))
    if float(speed) > max_drive_speed and not allow_high_speed:
        raise ValueError("speed=%.3f m/s 超过当前允许上限 %.3f m/s" % (float(speed), max_drive_speed))
    if (float(steering_speed) <= 0.0 or float(steering_timeout) <= 0.0 or
            float(steering_tolerance) <= 0.0):
        raise ValueError("舵轮参数必须大于0")
    if abs(float(steering_angle)) < 0.5 or abs(float(steering_angle)) > 1.57:
        raise ValueError("steering_angle 绝对值必须在 0.5~1.57 rad")
    if int(drive_polarity) not in (-1, 1):
        raise ValueError("drive_polarity 只能为 -1 或 1")
    if (float(timeout) <= 0.0 or float(yaw_tolerance) <= 0.0 or
            float(slow_down_angle) <= 0.0 or float(stop_hold_time) <= 0.0 or
            float(max_stop_yaw_rate) <= 0.0 or float(stop_hold_timeout) <= 0.0 or
            float(steer_return_hold_time) <= 0.0):
        raise ValueError("掉头时间和阈值参数必须大于0")
    if int(stop_settle_samples) < 1 or float(max_position_drift) < 0.0:
        raise ValueError("stop_settle_samples 必须至少为1，max_position_drift 不能为负")
    cascade_values = (
        yaw_position_kp, max_desired_yaw_rate, yaw_rate_to_xvel_gain,
        yaw_rate_kp, yaw_rate_ki, yaw_rate_integral_limit,
    )
    if any(not math.isfinite(float(value)) for value in cascade_values):
        raise ValueError("级联控制参数必须为有限数值")
    if (float(yaw_position_kp) <= 0.0 or float(max_desired_yaw_rate) <= 0.0 or
            float(yaw_rate_to_xvel_gain) < 0.0 or float(yaw_rate_kp) < 0.0 or
            float(yaw_rate_ki) < 0.0 or float(yaw_rate_integral_limit) < 0.0):
        raise ValueError("级联控制增益必须满足位置环/目标速度大于0，其余增益不小于0")

    def pose_tuple(value):
        if not isinstance(value, dict):
            raise RuntimeError("读取到的位姿格式无效")
        return float(value["x"]), float(value["y"]), float(value["yaw"])

    def send_cmd(command_ws, xvel, wheel, thetavel):
        if turn_check is not None and (xvel or thetavel):
            turn_check()
        remoteControl(command_ws, float(xvel), float(wheel), float(thetavel))

    def repeat_stop(command_ws, wheel):
        for _ in range(3):
            send_cmd(command_ws, 0.0, wheel, 0.0)
            if control_period > 0.0:
                time.sleep(min(0.05, float(control_period)))

    def try_position_correction(command_ws, start, current):
        """可选的 XY 回位，仅在 STEER_RETURN 完成后调用。

        该逻辑沿用旧版的保守策略：所有异常均先停车并返回原因，不会把
        位置修正异常升级为再次运动。STOP_HOLD/STEER_RETURN 本身不会调用
        此函数，因此不会在车辆尚未稳定或回舵过程中引入反向 xvel。
        """
        before = math.hypot(current[0] - start[0], current[1] - start[1])
        if not hold_position:
            return current, before, before, "disabled"
        if before <= float(position_tolerance):
            return current, before, before, "within_tolerance"
        deadline = time.monotonic() + float(position_correction_timeout)
        last = current
        try:
            while time.monotonic() < deadline:
                dx = float(start[0] - last[0])
                dy = float(start[1] - last[1])
                distance = math.hypot(dx, dy)
                if distance <= float(position_tolerance):
                    repeat_stop(command_ws, 0.0)
                    return last, before, distance, "completed"
                if distance > float(position_correction_max_distance):
                    repeat_stop(command_ws, 0.0)
                    return last, before, distance, "max_distance_continue"
                bearing = math.atan2(dy, dx)
                relative = normalize_angle(bearing - last[2])
                drive_sign = 1.0
                if relative > math.pi / 2:
                    relative -= math.pi
                    drive_sign = -1.0
                elif relative < -math.pi / 2:
                    relative += math.pi
                    drive_sign = -1.0
                wheel = max(-1.57, min(1.57, relative))
                send_cmd(command_ws, drive_sign * float(position_correction_speed), wheel, 0.0)
                if control_period > 0.0:
                    time.sleep(max(0.05, float(control_period)))
                try:
                    last = pose_tuple(read_car_pose_from_ws(ws))
                except Exception:
                    repeat_stop(command_ws, 0.0)
                    distance = math.hypot(last[0] - start[0], last[1] - start[1])
                    return last, before, distance, "pose_read_failed_continue"
            repeat_stop(command_ws, 0.0)
            distance = math.hypot(last[0] - start[0], last[1] - start[1])
            return last, before, distance, "timeout_continue"
        except Exception:
            try:
                repeat_stop(command_ws, 0.0)
            except Exception:
                pass
            distance = math.hypot(last[0] - start[0], last[1] - start[1])
            if turn_check is not None:
                raise
            return last, before, distance, "correction_failed_continue"

    pause_on_soft_stop = bool(cfg.get("pause_on_soft_stop_enabled", True)) and turn_check is None
    pause_clear_confirm_s = max(0.0, float(cfg.get("pause_clear_confirm_s", 0.20)))
    rotation_laser_area = int(cfg.get("rotation_laser_area", 3))
    normal_laser_area = int(cfg.get("normal_laser_area", 0))

    def wait_for_pause_clear(initial_reason, *, command_conn=None, hold_wheel=None):
        """Hold zero drive speed & current steer angle while soft-stop/collision is active."""
        pause_started = time.monotonic()
        last_remind = pause_started
        clear_since = None
        area_hint = (
            f"，保持通道 {rotation_laser_area}（0x480={rotation_laser_area}）"
            if command_conn is not None
            else ""
        )
        print(
            f"[原地掉头] 检测到{initial_reason}{area_hint}，原地保舵暂停，等待解除...",
            flush=True,
        )
        poll_dt = min(0.05, max(0.01, float(control_period))) if control_period > 0.0 else 0.02
        while True:
            if command_conn is not None and hold_wheel is not None:
                send_cmd(command_conn, 0.0, hold_wheel, 0.0)
            time.sleep(poll_dt)
            status = get_agv_status(ws, timeout=1.0)
            reason = _rotation_pause_reason(status)
            now_p = time.monotonic()
            if reason is not None:
                clear_since = None
                if now_p - last_remind >= 10.0:
                    last_remind = now_p
                    print(
                        f"[原地掉头] 仍在等待{reason}解除（已暂停 {now_p - pause_started:.1f} 秒{area_hint}）...",
                        flush=True,
                    )
                continue
            if clear_since is None:
                clear_since = now_p
            if now_p - clear_since >= pause_clear_confirm_s:
                paused_dt = now_p - pause_started
                print(
                    f"[原地掉头] {initial_reason}已解除（暂停 {paused_dt:.1f} 秒），自动继续调头",
                    flush=True,
                )
                return paused_dt

    def read_status_safely():
        try:
            wait_deadline = None
            while True:
                status = get_agv_status(ws)
                if pause_on_soft_stop:
                    pause_reason = _rotation_pause_reason(status)
                    if pause_reason is not None:
                        wait_for_pause_clear(pause_reason)
                        wait_deadline = None
                        continue
                hazards = []
                if status.get("emgstop") or status.get("emgStop"):
                    hazards.append("急停")
                if status.get("wheellock") or status.get("wheelLock"):
                    hazards.append("轮锁")
                if status.get("issoftpause") or status.get("isSoftPause"):
                    hazards.append("软暂停")
                real_errors = (_rotation_real_errors(status.get("errorcode")) +
                               _rotation_real_errors(status.get("errcode")))
                if real_errors:
                    hazards.append("errorcode=%r" % real_errors)
                if status.get("issoftpause") or status.get("isSoftPause"):
                    raise ObservedSoftStop("旋转中检测到软暂停", status)
                movement = status.get("movement")
                moving = False
                if movement not in (None, 0, False, "0", ""):
                    try:
                        moving = abs(float(movement)) > 1e-9
                    except (TypeError, ValueError):
                        moving = True
                if moving and not hazards:
                    # getAgvStatus 的 movement 标志存在约 1s 滞后；
                    # 若路线 0x211 已空闲且连续 2 帧 0x20 轮速 < 0.01 m/s，直接确认已停稳不误报中断。
                    from . import fork_motion as _fm
                    route_idle = False
                    try:
                        route_idle = (not hasattr(ws, "send") or not hasattr(ws, "recv")) or (_fm.read_route_state(ws) == 0)
                    except Exception:
                        route_idle = False
                    if route_idle and _fm.wheel_speed_stopped(ws, max_speed=0.01):
                        terminal.detail("[原地旋转] 0x211=0 且 0x20 实测零速，忽略 movement 滞后继续。", flush=True)
                        return status
                    wheel_still = False
                    try:
                        wheel_v = float(read_float_from_table(ws, "20", timeout=0.12))
                        wheel_still = math.isfinite(wheel_v) and abs(wheel_v) < 0.01
                    except Exception:
                        wheel_still = False
                    if wheel_still:
                        if wait_deadline is None:
                            wait_deadline = time.monotonic() + 1.5
                        if time.monotonic() < wait_deadline:
                            time.sleep(0.05)
                            continue
                    hazards.append("movement=%r（车辆未停车）" % movement)
                if hazards:
                    raise RuntimeError("底盘当前不能接受1202命令：%s" % "、".join(hazards))
                return status
        except RuntimeError:
            raise
        except Exception as exc:
            terminal.warning("[原地旋转] 状态读取失败，继续执行诊断：%s" % exc, flush=True)
            return {}

    terminal.detail("[原地掉头] 准备", flush=True)
    read_status_safely()
    start_pose = pose_tuple(_rotation_feedback_pose(ws, feedback_yaw_source))
    try:
        wait_until_route_idle(ws, timeout=TABLE_TIMEOUT if require_route_idle else 1.0)
    except Exception as exc:
        if require_route_idle:
            raise RuntimeError("路线控制器未回到空闲（0x211），已阻止1202命令：%s" % exc) from exc
        print("[原地旋转] 警告：0x211未确认空闲，继续发送：%s" % exc, flush=True)

    relative_turn = target_yaw is None
    if relative_turn:
        relative_target = math.radians(180.0 if angle is None else float(angle))
        target_yaw = normalize_angle(start_pose[2] + relative_target)
        if abs(abs(math.degrees(relative_target)) - 180.0) < 1e-9 and target_yaw < -math.pi + 1e-9:
            target_yaw = math.pi
    else:
        target_yaw = normalize_angle(math.radians(float(target_yaw)))
        relative_target = normalize_angle(target_yaw - start_pose[2])
        if turn_direction is not None and abs(relative_target) > float(yaw_tolerance):
            if turn_direction == "ccw" and relative_target < 0.0:
                relative_target += 2.0 * math.pi
            elif turn_direction == "cw" and relative_target > 0.0:
                relative_target -= 2.0 * math.pi
    direction_sign = 1.0 if relative_target > 0.0 else -1.0
    target_abs = abs(relative_target)
    coast_gain = 0.0
    check_turn_response = False
    # Keep the field profile specific to relative +180 degree turns at 0.60 m/s.
    if (relative_turn and default_slow_down and abs(relative_target - math.pi) < 1e-9
            and float(speed) == 0.60 and not cascade_control_enabled):
        check_turn_response = True
        slow_down_angle = math.radians(float(cfg.get("turn_180_slow_down_deg", math.degrees(slow_down_angle))))
        if default_lead:
            if (drive_polarity == 1 and abs(float(steering_angle) - 1.57) < 1e-6
                    and float(min_rotate_speed) == 0.12 and feedback_yaw_source == "table"):
                coast_gain = float(cfg.get("turn_180_coast_deg_per_mps", 0.0))
                if not (0.0 <= coast_gain <= 120.0):
                    raise ValueError("无效的原地调头滑行角系数")
            stop_lead_angle = math.radians(float(cfg.get("turn_180_stop_lead_deg", math.degrees(stop_lead_angle))))
        verify_stop_speed = True
        if not (0 <= stop_lead_angle < slow_down_angle <= math.pi):
            raise ValueError("Invalid 180 degree braking profile")
    return_speed = steering_speed
    if quick_return:
        if not (check_turn_response and verify_stop_speed and float(steering_speed) == 0.20
                and float(steering_angle) == 1.57 and drive_polarity == 1 and not hold_position):
            raise ValueError("快速回舵仅支持默认空载 +180° 和 0.60 m/s")
        # 只改变零速之后的确认时机和回舵给定，保持转入和旋转段不变。
        stop_hold_time = 1.5
        return_speed = 0.24
    fast_boost_xvel = 0.0
    fast_brake_xvel = 0.0
    fast_brake_release = 0.19
    fast_brake_max_time = 1.8
    fast_stop_scale = 1.0
    fast_stop_confirm_s = 0.06
    fast_stop_confirm_v = 0.015
    if fast_turn:
        check_turn_response = True
        verify_stop_speed = True
        if default_speed:
            speed = float(cfg.get("fast_turn_speed_m_s", 0.85))
        if default_slow_down:
            slow_down_angle = math.radians(float(cfg.get("fast_turn_slow_down_deg", 45.0)))
        fast_boost_xvel = float(cfg.get("fast_turn_startup_boost_m_s", 1.40) if boost_xvel is None else boost_xvel)
        fast_brake_xvel = float(cfg.get("fast_turn_brake_xvel_m_s", 0.80) if brake_xvel is None else brake_xvel)
        if brake_xvel is not None:
            fast_brake_release = max(0.065, round(0.215 * fast_brake_xvel, 3))
        else:
            fast_brake_release = float(cfg.get("fast_turn_brake_release_m_s", 0.19))
        fast_brake_max_time = float(cfg.get("fast_turn_brake_max_time_s", 1.8))
        fast_stop_scale = float(cfg.get("fast_turn_stop_scale", 1.0))
        fast_stop_confirm_s = float(cfg.get("fast_turn_stop_confirm_s", 0.06))
        fast_stop_confirm_v = float(cfg.get("fast_turn_stop_confirm_v_m_s", 0.015))
        if default_lead:
            coast_gain = 1.0
            stop_lead_angle = math.radians(15.0)
        if fast_boost_xvel < 0 or fast_boost_xvel > max_drive_speed:
            raise ValueError("fast_turn_startup_boost_m_s 超出允许范围")
        if fast_brake_xvel < 0 or fast_brake_xvel > 1.00:
            raise ValueError("fast_turn_brake_xvel_m_s 必须在 0~1.00 m/s")
        if fast_brake_release < 0.05:
            raise ValueError("fast_turn_brake_release_m_s 必须 >= 0.05 m/s 防止反转")
        stop_hold_time = 0.06
        stop_settle_samples = 2
        return_speed = max(float(steering_speed), 0.50)
    fixed_lead = min(stop_lead_angle, target_abs * 0.25)
    stop_target_abs = target_abs - fixed_lead
    wheel_samples = []
    coast_speed = None

    if announce_voice:
        _announce_rotation(ws, CONFIG, services.voice_connect)

    laser_switch_enabled = bool(cfg.get("laser_area_switch_enabled", True))
    has_laser_hooks = any(
        fn is not None for fn in (
            services.read_laser_mask,
            services.read_laser_area,
            services.write_laser_area,
        )
    )
    has_live_ws = hasattr(ws, "send") and hasattr(ws, "recv")
    can_switch_laser = laser_switch_enabled and (has_laser_hooks or has_live_ws)
    read_laser_mask = services.read_laser_mask or _default_read_laser_mask
    read_laser_area = services.read_laser_area or _default_read_laser_area
    write_laser_area = services.write_laser_area or _default_write_laser_area
    laser_area_switched = False
    if can_switch_laser:
        try:
            laser_mask = read_laser_mask(ws)
        except Exception as exc:
            raise RuntimeError(f"原地调头读取底盘激光防撞状态 0x162 失败：{exc}") from exc
        if laser_mask == 0:
            terminal.detail(
                f"[原地掉头][激光防撞区域] 防撞已开启（0x162=0），切换为通道 {rotation_laser_area}（0x480={rotation_laser_area}）",
                flush=True,
            )
            _switch_rotation_laser_area(
                ws, rotation_laser_area,
                read_area=read_laser_area,
                write_area=write_laser_area,
                label=f"切换激光防撞通道 {rotation_laser_area}",
            )
            laser_area_switched = True
        elif laser_mask == 1:
            terminal.detail(
                f"[原地掉头][激光防撞区域] 底盘防撞已屏蔽（0x162=1），跳过通道 {rotation_laser_area} 切换",
                flush=True,
            )
        else:
            raise RuntimeError(f"原地调头读取底盘激光防撞状态 0x162 无法识别：{laser_mask!r}")

    rotation_exc = None
    command_ws = None
    safe_wheel = float(steering_angle)
    started = time.monotonic()
    peak_speed = 0.0
    previous_yaw = start_pose[2]
    accumulated = 0.0
    rate_integral = 0.0
    last_desired_yaw_rate = 0.0
    last_signed_yaw_rate = 0.0
    last_rate_error = 0.0
    peak_rate_integral = 0.0
    state = "PREPARE"
    try:
        command_ws = services.connect(drive_url, timeout=TABLE_TIMEOUT)
        state = "STEER_TO_TURN"
        terminal.detail("[原地掉头] 舵轮转到90度", flush=True)
        steering_deadline = time.monotonic() + float(steering_timeout)
        last_steering = None
        while time.monotonic() < steering_deadline:
            if pause_on_soft_stop:
                try:
                    st_steer = get_agv_status(ws, timeout=0.5)
                except Exception:
                    st_steer = None
                steer_pause = _rotation_pause_reason(st_steer)
                if steer_pause is not None:
                    paused_dt = wait_for_pause_clear(steer_pause, command_conn=command_ws, hold_wheel=steering_angle)
                    steering_deadline += paused_dt
                    continue
            send_cmd(command_ws, 0.0, steering_angle, steering_speed)
            time.sleep(min(0.10, max(0.0, float(control_period))))
            last_steering = read_float_from_table(ws, "24", timeout=1.0)
            if abs(float(steering_angle) - float(last_steering)) <= float(steering_tolerance):
                terminal.detail("[原地掉头] 舵轮已到位", flush=True)
                break
        else:
            raise RuntimeError("舵轮 %.1f 秒内未到位（最后 %.3f rad）" % (float(steering_timeout), float(last_steering or 0.0)))

        state = "ROTATE_FAST"
        terminal.detail("[原地掉头] 开始旋转", flush=True)
        deadline = started + float(timeout)
        last_sample_time = time.monotonic()
        last_progress_time = last_sample_time
        drive_started = None
        next_wheel_check = 0.0
        last_progress_yaw = start_pose[2]
        hold_started = None
        quiet_since = last_speed_at = None
        speed_settled = not verify_stop_speed
        hold_previous_yaw = None
        hold_previous_time = None
        hold_stable = 0
        stable_since = None
        stable_yaw = None
        last_fast_speed_t = 0.0
        latest_wheel_speed = 0.0
        peak_wheel_speed = 0.0
        brake_active = False
        brake_ended_at = None
        brake_released_speed = None
        min_hold_wheel_speed = None
        def _handle_loop_pause(pause_reason):
            nonlocal deadline, last_progress_time, drive_started, hold_started
            nonlocal next_wheel_check, last_sample_time, previous_yaw, accumulated
            nonlocal coast_speed, latest_wheel_speed, brake_active, quiet_since
            nonlocal hold_stable, stable_since, stable_yaw, last_speed_at, hold_previous_time, hold_previous_yaw
            paused_dt = wait_for_pause_clear(
                pause_reason, command_conn=command_ws, hold_wheel=steering_angle,
            )
            deadline += paused_dt
            last_progress_time += paused_dt
            if drive_started is not None:
                drive_started += paused_dt
            if hold_started is not None:
                hold_started += paused_dt
            wheel_samples.clear()
            coast_speed = None
            latest_wheel_speed = 0.0
            brake_active = False
            quiet_since = None
            last_speed_at = None
            hold_stable = 0
            stable_since = None
            stable_yaw = None
            now_after = time.monotonic()
            last_sample_time = now_after
            next_wheel_check = now_after + 0.10
            # Re-align steering angle to 90 deg if drifted during pause (in active rotation states)
            if state in ("ROTATE_FAST", "ROTATE_SLOW"):
                realign_deadline = time.monotonic() + float(steering_timeout)
                while time.monotonic() < realign_deadline:
                    try:
                        w_now = float(read_float_from_table(ws, "24", timeout=0.5))
                    except Exception:
                        break
                    if math.isfinite(w_now) and abs(w_now - float(steering_angle)) <= float(steering_tolerance):
                        break
                    send_cmd(command_ws, 0.0, steering_angle, steering_speed)
                    time.sleep(min(0.05, max(0.01, float(control_period))) if control_period > 0.0 else 0.02)
            # Fold any stopping coast into accumulated yaw so target heading remains exact
            resumed_pose = pose_tuple(_rotation_feedback_pose(ws, feedback_yaw_source))
            if state in ("ROTATE_FAST", "ROTATE_SLOW"):
                accumulated += normalize_angle(resumed_pose[2] - previous_yaw)
            previous_yaw = resumed_pose[2]
            if hold_previous_yaw is not None:
                hold_previous_yaw = resumed_pose[2]
                hold_previous_time = time.monotonic()

        while True:
            now = time.monotonic()
            if now >= deadline:
                raise TimeoutError("原地旋转在 %.1f 秒内未达到目标航向" % float(timeout))
            try:
                feedback = _rotation_feedback_pose(ws, feedback_yaw_source)
            except ObservedSoftStop as soft_exc:
                if not pause_on_soft_stop:
                    raise
                pause_reason = _rotation_pause_reason(soft_exc.status) or "软急停（行人检测/避障/外部软停）"
                _handle_loop_pause(pause_reason)
                continue
            if pause_on_soft_stop:
                pause_reason = _rotation_pause_reason(feedback.get("_rotation_status"))
                if pause_reason is not None:
                    _handle_loop_pause(pause_reason)
                    continue
            current = pose_tuple(feedback)
            drift = math.hypot(current[0] - start_pose[0], current[1] - start_pose[1])
            if drift > float(max_position_drift):
                raise RuntimeError("原地旋转位置漂移超过限制：%.3f m" % drift)

            # 旋转阶段使用原有的归一化 yaw 累计算法。进入 STOP_HOLD
            # 后不再把惯性段计入目标进度，而是独立用相邻采样计算 yaw_rate。
            if state in ("ROTATE_FAST", "ROTATE_SLOW"):
                if abs(normalize_angle(current[2] - last_progress_yaw)) >= math.radians(0.2):
                    last_progress_yaw = current[2]
                    last_progress_time = now
                elif target_abs > math.radians(0.2) and now - last_progress_time > 4.0:
                    if pause_on_soft_stop:
                        st_chk = get_agv_status(ws, timeout=0.5)
                        r_chk = _rotation_pause_reason(st_chk)
                        if r_chk is not None:
                            _handle_loop_pause(r_chk)
                            continue
                    raise RuntimeError("旋转航向连续4秒无明显变化，已停止")
                delta_yaw = normalize_angle(current[2] - previous_yaw)
                accumulated += delta_yaw
                previous_yaw = current[2]
                dt = now - last_sample_time
                yaw_rate = delta_yaw / dt if dt > 1e-6 else 0.0
                last_sample_time = now
                progress = direction_sign * accumulated
                if progress < -math.radians(5.0):
                    raise RuntimeError("实际 yaw 朝目标反方向变化 %.1f°；请检查 --drive-polarity" % math.degrees(progress))
                remaining = max(0.0, target_abs - progress)
            else:
                progress = direction_sign * accumulated
                remaining = 0.0

            # 防止舵轮已到位却在驱动中被拉回，以及低速爬行反复重置无进展计时。
            if (check_turn_response and drive_started is not None
                    and state in ("ROTATE_FAST", "ROTATE_SLOW") and progress < stop_target_abs):
                if target_abs >= math.radians(25.0) and now - drive_started >= 3.0 and progress < math.radians(5.0):
                    if pause_on_soft_stop:
                        st_chk = get_agv_status(ws, timeout=0.5)
                        r_chk = _rotation_pause_reason(st_chk)
                        if r_chk is not None:
                            _handle_loop_pause(r_chk)
                            continue
                    raise RuntimeError("原地调头起转异常：3 秒不足 5°，终止驱动")
                if now >= next_wheel_check:
                    try:
                        actual_wheel = float(read_float_from_table(ws, "24", timeout=0.12))
                    except Exception as exc:
                        raise RuntimeError("原地调头中舵角反馈丢失，终止驱动") from exc
                    if not math.isfinite(actual_wheel) or abs(actual_wheel - float(steering_angle)) > 0.12:
                        if pause_on_soft_stop and math.isfinite(actual_wheel):
                            # 软急停(如行人检测)触发时，底盘舵轮先掉角，getAgvStatus.issoftpause 最多滞后 ~1.7s。
                            # 先立即置零轮速并尝试回正舵角，同时观察最多 1.8s：
                            # 若期间确认软停/防撞则转入保舵暂停自动续转；若舵轮自行回正则无感继续；
                            # 若 1.8s 后仍无软停且舵角未回正，再报真舵角异常。
                            grace_start = time.monotonic()
                            grace_deadline = grace_start + 1.8
                            poll_dt = min(0.05, max(0.01, float(control_period))) if control_period > 0.0 else 0.02
                            recovered_or_paused = False
                            last_bad_wheel = actual_wheel
                            while time.monotonic() < grace_deadline:
                                send_cmd(command_ws, 0.0, steering_angle, steering_speed)
                                st_chk = get_agv_status(ws, timeout=0.5)
                                r_chk = _rotation_pause_reason(st_chk)
                                if r_chk is not None:
                                    grace_dt = time.monotonic() - grace_start
                                    deadline += grace_dt
                                    last_progress_time += grace_dt
                                    if drive_started is not None:
                                        drive_started += grace_dt
                                    _handle_loop_pause(r_chk)
                                    recovered_or_paused = True
                                    break
                                time.sleep(poll_dt)
                                try:
                                    w_chk = float(read_float_from_table(ws, "24", timeout=0.12))
                                except Exception:
                                    break
                                last_bad_wheel = w_chk
                                if math.isfinite(w_chk) and abs(w_chk - float(steering_angle)) <= float(steering_tolerance):
                                    grace_dt = time.monotonic() - grace_start
                                    deadline += grace_dt
                                    last_progress_time += grace_dt
                                    if drive_started is not None:
                                        drive_started += grace_dt
                                    wheel_samples.clear()
                                    coast_speed = None
                                    latest_wheel_speed = 0.0
                                    now_rec = time.monotonic()
                                    last_sample_time = now_rec
                                    next_wheel_check = now_rec + 0.10
                                    resumed_p = pose_tuple(_rotation_feedback_pose(ws, feedback_yaw_source))
                                    accumulated += normalize_angle(resumed_p[2] - previous_yaw)
                                    previous_yaw = resumed_p[2]
                                    recovered_or_paused = True
                                    break
                            if recovered_or_paused:
                                continue
                            actual_wheel = last_bad_wheel
                        raise RuntimeError("原地调头中舵角异常 %.2f°，终止驱动" % math.degrees(actual_wheel))
                    next_wheel_check = now + 0.10

            # 只在接近停车点时读取 0x20。取最近三次的中位数，避免单帧噪声。
            # 一旦发出零速便锁定 STOP_HOLD，后续速度下降不能重新触发驱动。
            if (fast_turn and state in ("ROTATE_FAST", "ROTATE_SLOW")
                    and (now - last_fast_speed_t >= 0.035)):
                try:
                    measured_ft = float(read_float_from_table(ws, "20", timeout=0.12))
                except Exception as exc:
                    raise RuntimeError("快速调头无法核实 0x20 轮速，终止调头") from exc
                if not math.isfinite(measured_ft):
                    raise RuntimeError("快速调头 0x20 轮速无效，终止调头")
                sampled_ft = time.monotonic()
                last_fast_speed_t = sampled_ft
                latest_wheel_speed = abs(measured_ft)
                peak_wheel_speed = max(peak_wheel_speed, latest_wheel_speed)
                if coast_gain and remaining <= math.radians(65.0):
                    wheel_samples = [(t, v) for t, v in wheel_samples[-2:] if sampled_ft - t <= 0.20]
                    wheel_samples.append((sampled_ft, abs(measured_ft)))
                    if len(wheel_samples) >= 2:
                        med = sorted(v for _, v in wheel_samples)[len(wheel_samples) // 2]
                        t_first, v_first = wheel_samples[0]
                        t_last, v_last = wheel_samples[-1]
                        dv_dt = max(0.0, min(0.5, (v_last - v_first) / max(0.03, t_last - t_first)))
                        v_pred = med + 0.25 * dv_dt
                        if v_pred >= 0.05:
                            coast_speed = v_pred
                            lead_deg = _fast_turn_stop_deg(
                                v_pred, fast_brake_xvel, fast_brake_release, scale=fast_stop_scale,
                            )
                            max_lead_deg = min(55.0, math.degrees(target_abs) * 0.75)
                            min_lead_deg = min(4.0, math.degrees(target_abs) * 0.25)
                            lead_deg = max(min_lead_deg, min(max_lead_deg, lead_deg))
                            stop_target_abs = target_abs - math.radians(lead_deg)
            elif (coast_gain and state in ("ROTATE_FAST", "ROTATE_SLOW")
                    and math.radians(11.5) < remaining <= math.radians(32.0)
                    and (not wheel_samples or now - wheel_samples[-1][0] >= 0.035)):
                try:
                    measured = float(read_float_from_table(ws, "20", timeout=0.12))
                except Exception as exc:
                    raise RuntimeError("减速时无法核实 0x20 轮速，终止调头") from exc
                if not math.isfinite(measured):
                    raise RuntimeError("减速时 0x20 轮速无效，终止调头")
                sampled = time.monotonic()
                wheel_samples = [(t, v) for t, v in wheel_samples[-2:] if sampled - t <= 0.18]
                wheel_samples.append((sampled, measured))
                coast_speed = None
                lead = fixed_lead
                if len(wheel_samples) == 3:
                    median = sorted(v for _, v in wheel_samples)[1]
                    if median >= 0.08:
                        coast_speed = median
                        lead = math.radians(max(11.5, min(22.0, coast_gain * median)))
                stop_target_abs = target_abs - lead

            if state in ("ROTATE_FAST", "ROTATE_SLOW") and progress >= stop_target_abs:
                state = "STOP_HOLD"
                hold_started = time.monotonic()
                hold_previous_yaw = current[2]
                hold_previous_time = hold_started
                hold_stable = 0
                terminal.detail("[原地掉头] 到达停车点，等待车辆完全停止", flush=True)
                if fast_turn and fast_brake_xvel > 0.0 and latest_wheel_speed > fast_brake_release:
                    brake_active = True
                    send_cmd(command_ws, -direction_sign * fast_brake_xvel * int(drive_polarity), steering_angle, 0.0)
                else:
                    brake_active = False
                    brake_ended_at = hold_started
                    # 进入STOP_HOLD的第一条命令保持90度舵角并立即置零速度。
                    send_cmd(command_ws, 0.0, steering_angle, 0.0)
                if control_period > 0.0:
                    time.sleep(float(control_period))
                continue

            if state == "ROTATE_FAST" and remaining <= float(slow_down_angle):
                state = "ROTATE_SLOW"
                terminal.detail("[原地掉头] 进入减速", flush=True)
            if state == "ROTATE_FAST":
                if fast_turn and fast_boost_xvel > float(speed) and latest_wheel_speed < float(speed) * 0.88:
                    magnitude = float(fast_boost_xvel)
                else:
                    magnitude = float(speed)
            elif state == "ROTATE_SLOW":
                # 小角度微调（全程在减速区内从静止起步）需要略高起步速度克服静摩擦；
                # 大角度掉头（>= slow_down_angle）保持原 0.06 不变。
                if fast_turn and target_abs >= float(slow_down_angle):
                    min_v_slow = 0.06
                elif target_abs < float(slow_down_angle):
                    min_v_slow = max(float(min_rotate_speed), 0.16)
                else:
                    min_v_slow = float(min_rotate_speed)
                magnitude = max(min_v_slow, float(speed) * remaining / float(slow_down_angle))
            else:
                magnitude = 0.0

            if state in ("ROTATE_FAST", "ROTATE_SLOW"):
                phase_speed_limit = magnitude
                if cascade_control_enabled:
                    # 外环：剩余角度 -> 期望 yaw_rate；内环：yaw_rate PI
                    # -> xvel。所有输出先做非负限幅，禁止PI导致反向行驶。
                    yaw_error = max(0.0, remaining)
                    last_desired_yaw_rate = min(
                        float(max_desired_yaw_rate),
                        float(yaw_position_kp) * yaw_error,
                    )
                    last_signed_yaw_rate = direction_sign * yaw_rate
                    last_rate_error = last_desired_yaw_rate - last_signed_yaw_rate
                    integral_dt = max(0.0, float(dt))
                    rate_integral += last_rate_error * integral_dt
                    rate_integral = max(
                        -float(yaw_rate_integral_limit),
                        min(float(yaw_rate_integral_limit), rate_integral),
                    )
                    peak_rate_integral = max(peak_rate_integral, abs(rate_integral))
                    xvel_feedforward = (
                        last_desired_yaw_rate * float(yaw_rate_to_xvel_gain)
                    )
                    xvel_feedback = (
                        float(yaw_rate_kp) * last_rate_error
                        + float(yaw_rate_ki) * rate_integral
                    )
                    magnitude = max(
                        0.0,
                        min(phase_speed_limit, xvel_feedforward + xvel_feedback),
                    )
                xvel = direction_sign * magnitude * int(drive_polarity)
                peak_speed = max(peak_speed, abs(xvel))
                if drive_started is None and xvel:
                    drive_started = time.monotonic()
                    next_wheel_check = drive_started + 0.10
                send_cmd(command_ws, xvel, steering_angle, 0.0)
                if control_period > 0.0:
                    time.sleep(float(control_period))
                continue

            if fast_turn:
                hold_now = time.monotonic()
                hold_dt = hold_now - float(hold_previous_time)
                hold_delta = normalize_angle(current[2] - float(hold_previous_yaw))
                hold_previous_yaw = current[2]
                hold_previous_time = hold_now
                try:
                    feedback_speed = float(read_float_from_table(ws, "20", timeout=0.12))
                except Exception as exc:
                    brake_active = False
                    send_cmd(command_ws, 0.0, steering_angle, 0.0)
                    raise TimeoutError("STOP_HOLD 无法核实 0x20 速度") from exc
                sampled = time.monotonic()
                if not math.isfinite(feedback_speed):
                    brake_active = False
                    send_cmd(command_ws, 0.0, steering_angle, 0.0)
                    raise TimeoutError("STOP_HOLD 速度反馈无效")
                hold_elapsed = sampled - float(hold_started)
                signed_wheel_v = feedback_speed * direction_sign * int(drive_polarity)
                min_hold_wheel_speed = (signed_wheel_v if min_hold_wheel_speed is None
                                        else min(min_hold_wheel_speed, signed_wheel_v))
                if brake_active:
                    # 一旦轮速降到释放阈值、超时或出现反向转动，永久撤掉反推并锁定零速。
                    if (signed_wheel_v <= fast_brake_release
                            or hold_elapsed >= fast_brake_max_time
                            or (signed_wheel_v < 0.08 and direction_sign * hold_delta < -math.radians(0.5))):
                        brake_active = False
                        brake_ended_at = sampled
                        brake_released_speed = signed_wheel_v
                        send_cmd(command_ws, 0.0, steering_angle, 0.0)
                    else:
                        send_cmd(command_ws, -direction_sign * fast_brake_xvel * int(drive_polarity),
                                 steering_angle, 0.0)
                else:
                    send_cmd(command_ws, 0.0, steering_angle, 0.0)
                if last_speed_at is None or sampled - last_speed_at > 0.15:
                    quiet_since = None
                    stable_yaw = None
                    hold_stable = 0
                last_speed_at = sampled
                if (not brake_active and abs(feedback_speed) < fast_stop_confirm_v
                        and (stable_yaw is None or abs(normalize_angle(current[2] - stable_yaw)) <= math.radians(0.12))):
                    if quiet_since is None:
                        quiet_since = sampled
                        stable_yaw = current[2]
                    hold_stable += 1
                else:
                    quiet_since = None
                    stable_yaw = None
                    hold_stable = 0
                    rate_integral = 0.0
                if hold_elapsed >= float(stop_hold_timeout) or hold_started + hold_elapsed >= deadline:
                    print("[原地掉头] 停车等待超时，保持安全停车", flush=True)
                    raise TimeoutError("STOP_HOLD在 %.1f 秒内未达到稳定条件" % float(stop_hold_timeout))
                if (brake_active or quiet_since is None or hold_stable < int(stop_settle_samples)
                        or sampled - quiet_since < fast_stop_confirm_s):
                    if control_period > 0.0:
                        time.sleep(float(control_period))
                    continue
            else:
                # STOP_HOLD只允许xvel=0、wheelTheta=1.57；不回位、不反向。
                send_cmd(command_ws, 0.0, steering_angle, 0.0)
                hold_now = time.monotonic()
                hold_dt = hold_now - float(hold_previous_time)
                hold_delta = normalize_angle(current[2] - float(hold_previous_yaw))
                hold_rate = hold_delta / hold_dt if hold_dt > 1e-6 else 0.0
                hold_previous_yaw = current[2]
                hold_previous_time = hold_now
                hold_elapsed = hold_now - float(hold_started)
                yaw_quiet = abs(hold_rate) <= float(max_stop_yaw_rate)
                if quick_return:
                    # 相邻 10 ms 的地图定位抖动会放大瞬时差分。改为检查整个稳定期
                    # 相对起点的偏移，并保留底盘角速度、线速度、movement 和 0x20 检查。
                    yaw_quiet = (stable_yaw is None or
                                 abs(normalize_angle(current[2] - stable_yaw)) <= math.radians(0.10))
                if (0 < hold_dt <= 0.25 and yaw_quiet
                        and _chassis_stopped(feedback.get("_rotation_status"), float(max_stop_yaw_rate))):
                    if stable_since is None:
                        stable_since = hold_now
                        stable_yaw = current[2]
                    hold_stable += 1
                else:
                    stable_since = None
                    stable_yaw = None
                    hold_stable = 0
                    # 停车阶段不保留上一阶段积分，防止回舵前残余输出影响
                    # 下一次旋转或任何恢复逻辑。
                    rate_integral = 0.0
                # 独立标定额外确认 0x20。读数中断或速度回升时重新计时。
                if verify_stop_speed and hold_elapsed >= float(stop_hold_time) - 0.30:
                    try:
                        feedback_speed = float(read_float_from_table(ws, "20", timeout=0.12))
                    except Exception as exc:
                        raise TimeoutError("STOP_HOLD 无法核实 0x20 速度") from exc
                    sampled = time.monotonic()
                    if not math.isfinite(feedback_speed):
                        raise TimeoutError("STOP_HOLD 速度反馈无效")
                    if last_speed_at is None or sampled - last_speed_at > 0.12:
                        quiet_since = None
                    last_speed_at = sampled
                    if abs(feedback_speed) >= 0.01:
                        quiet_since = None
                    elif quiet_since is None:
                        quiet_since = sampled
                    speed_settled = quiet_since is not None and sampled - quiet_since >= 0.30
                    hold_elapsed = sampled - hold_started
                if hold_elapsed >= float(stop_hold_timeout) or hold_started + hold_elapsed >= deadline:
                    print("[原地掉头] 停车等待超时，保持安全停车", flush=True)
                    raise TimeoutError("STOP_HOLD在 %.1f 秒内未达到稳定条件" % float(stop_hold_timeout))
                if (hold_elapsed < float(stop_hold_time) or hold_stable < int(stop_settle_samples)
                        or not speed_settled or stable_since is None or hold_now - stable_since < 0.35):
                    if control_period > 0.0:
                        time.sleep(float(control_period))
                    continue

            terminal.detail("[原地掉头] 车辆已稳定，开始回舵", flush=True)
            state = "STEER_RETURN"
            safe_wheel = 0.0
            return_started = time.monotonic()
            return_deadline = return_started + float(steering_timeout)
            fallback_deadline = time.monotonic() + float(steer_return_hold_time)
            steering_feedback_failed = False
            final_steering = None
            while time.monotonic() < return_deadline:
                if pause_on_soft_stop:
                    try:
                        st_ret = get_agv_status(ws, timeout=0.5)
                    except Exception:
                        st_ret = None
                    ret_pause = _rotation_pause_reason(st_ret)
                    if ret_pause is not None:
                        paused_dt = wait_for_pause_clear(ret_pause, command_conn=command_ws, hold_wheel=0.0)
                        return_deadline += paused_dt
                        fallback_deadline += paused_dt
                        continue
                send_cmd(command_ws, 0.0, 0.0, return_speed)
                time.sleep(min(0.10, max(0.0, float(control_period))))
                try:
                    final_steering = read_float_from_table(ws, "24", timeout=1.0)
                    if abs(float(final_steering)) <= float(steering_tolerance):
                        break
                except Exception as exc:
                    if quick_return:
                        raise RuntimeError("快速回舵反馈丢失，无法确认回正") from exc
                    steering_feedback_failed = True
                    if time.monotonic() >= fallback_deadline:
                        terminal.warning("[原地掉头] 舵角读取失败，按备用时间完成回舵：%s" % exc, flush=True)
                        break
                if steering_feedback_failed and time.monotonic() >= fallback_deadline:
                    terminal.warning("[原地掉头] 舵角读取失败，按备用时间完成回舵", flush=True)
                    break
            else:
                if not steering_feedback_failed:
                    raise RuntimeError("掉头完成但舵轮 %.1f 秒内未回正（最后 %.3f rad）" % (float(steering_timeout), float(final_steering or 0.0)))
            return_elapsed = time.monotonic() - return_started
            repeat_stop(command_ws, 0.0)

            correction_reason = "disabled"
            while True:
                try:
                    final = pose_tuple(_rotation_feedback_pose(ws, feedback_yaw_source))
                    break
                except ObservedSoftStop as soft_exc:
                    if not pause_on_soft_stop:
                        raise
                    wait_for_pause_clear(_rotation_pause_reason(soft_exc.status) or "软急停（行人检测/避障/外部软停）", command_conn=command_ws, hold_wheel=0.0)
            drift_before = math.hypot(final[0] - start_pose[0], final[1] - start_pose[1])
            drift_after = drift_before
            if hold_position:
                terminal.detail("[原地掉头] 执行位置矫正", flush=True)
                final, drift_before, drift_after, correction_reason = try_position_correction(
                    command_ws, start_pose, final,
                )
                repeat_stop(command_ws, 0.0)
            final_error = normalize_angle(target_yaw - final[2])
            elapsed = time.monotonic() - started
            position_error = math.hypot(
                final[0] - start_pose[0], final[1] - start_pose[1],
            )
            result = {
                "start_pose": start_pose, "target_yaw": target_yaw, "final_pose": final,
                "yaw_error": final_error, "position_drift": position_error,
                "position_error": position_error,
                "position_drift_before_correction": drift_before,
                "position_drift_after_correction": position_error,
                "position_correction_completed": position_error <= float(position_tolerance),
                "position_correction_reason": correction_reason,
                "elapsed": elapsed, "elapsed_time": elapsed,
                "start_yaw_deg": math.degrees(start_pose[2]),
                "target_yaw_deg": math.degrees(target_yaw),
                "final_yaw_deg": math.degrees(final[2]),
                "initial_x": start_pose[0], "initial_y": start_pose[1],
                "initial_yaw": start_pose[2], "final_x": final[0],
                "final_y": final[1], "final_yaw": final[2],
                "yaw_error_deg": math.degrees(final_error),
                "angle_difference_deg": abs(math.degrees(final_error)),
                "slow_down_angle_deg": math.degrees(slow_down_angle),
                "stop_lead_angle_deg": math.degrees(target_abs - stop_target_abs),
                "stop_hold_elapsed_s": return_started - hold_started,
                "steer_return_elapsed_s": return_elapsed,
                "quick_return": bool(quick_return),
                "fast_turn": bool(fast_turn),
                "active_brake_elapsed_s": ((brake_ended_at - hold_started) if brake_ended_at is not None else 0.0),
                "peak_wheel_speed_m_s": peak_wheel_speed,
                "min_hold_wheel_speed_m_s": min_hold_wheel_speed,
                "brake_released_speed_m_s": brake_released_speed,
                "return_speed_command": float(return_speed),
                "steer_home_confirmed": final_steering is not None and abs(float(final_steering)) <= float(steering_tolerance),
                "drive_elapsed_s": hold_started - drive_started if drive_started is not None else 0.0,
                "prepare_elapsed_s": (drive_started if drive_started is not None else hold_started) - started,
                "coast_speed_m_s": coast_speed,
                "remaining_at_zero_deg": math.degrees(target_abs - direction_sign * accumulated),
                "peak_drive_speed_m_s": peak_speed,
                "requested_speed_m_s": float(speed), "effective_speed_m_s": float(speed),
                "control_protocol": "1202/cmd_vel", "drive_url": drive_url,
                "rotation_direction": "counterclockwise" if relative_target > 0.0 else "clockwise",
                "cascade_control_enabled": bool(cascade_control_enabled),
                "cascade_last_desired_yaw_rate": last_desired_yaw_rate,
                "cascade_last_yaw_rate": last_signed_yaw_rate,
                "cascade_rate_integral": rate_integral,
                "cascade_peak_rate_integral": peak_rate_integral,
                "state": "DONE",
            }
            terminal.detail(
                "[原地掉头] 完成：航向误差 %.3f 度，位置误差 %.4f 米"
                % (
                    math.degrees(final_error), position_error,
                ),
                flush=True,
            )
            return result
    except BaseException as exc:
        rotation_exc = exc
        try:
            exc.rotation_target_yaw = target_yaw
            exc.rotation_state = state
        except Exception:
            pass
        if command_ws is not None:
            try:
                repeat_stop(command_ws, safe_wheel)
            except Exception:
                pass
        raise
    finally:
        if command_ws is not None:
            try:
                command_ws.close()
            except Exception:
                pass
        if laser_area_switched:
            exit_laser_area = (
                normal_laser_area
                if (rotation_exc is not None or restore_laser_area is None)
                else int(restore_laser_area)
            )
            restore_err = None
            for attempt in range(2):
                try:
                    _switch_rotation_laser_area(
                        ws, exit_laser_area,
                        read_area=read_laser_area,
                        write_area=write_laser_area,
                        label=f"切换激光防撞通道 {exit_laser_area}",
                    )
                    restore_err = None
                    terminal.detail(
                        f"[原地掉头][激光防撞区域] 调头结束，已切换为通道 {exit_laser_area}（0x480={exit_laser_area}）",
                        flush=True,
                    )
                    break
                except Exception as exc:
                    restore_err = exc
                    if attempt == 0:
                        time.sleep(0.05)
            if restore_err is not None:
                terminal.warning(
                    f"[原地掉头][激光防撞区域] 警告：调头结束后切换通道 {exit_laser_area} 失败：{restore_err}",
                    flush=True,
                )
                if rotation_exc is None:
                    raise restore_err


def rotate_in_place_to_yaw(*args, **kwargs):
    return _rotate_in_place_1202(*args, **kwargs)


def evaluate_2d_lidar_turn_clearance(
    packet,
    *,
    self_exclusion_m=0.5,
    lateral_band_min_m=0.35,
    max_range_m=8.0,
    min_points_per_side=3,
    robust_kth=5,
):
    """基于主2D雷达 scan_link 数据包评估车体左右扫掠半区净空并选择更宽侧旋转方向。

    车体坐标系约定（与 laserOffset 一致）：
      +x_car = 车头/舵轮端，-x_car = 货叉/货箱端，+y_car = 车体左侧，-y_car = 车体右侧。
    180° 原地调头时：
      - 顺时针 ("cw")  -> 货叉端(-x_car)扫过车体左侧 (+y_car 半区)
      - 逆时针 ("ccw") -> 货叉端(-x_car)扫过车体右侧 (-y_car 半区)
    返回 dict: {direction, left_clearance_m, right_clearance_m, left_points, right_points}。
    """
    raw_scan = packet.get("scan") or []
    angle_start = float(packet["angle_start"])
    increment = float(packet["increment"])
    range_min = max(0.05, float(packet.get("range_min", 0.05)))
    range_max = float(packet.get("range_max", 30.0))
    offset = packet.get("laser_offset") or {}
    ox = float(offset.get("x", 0.0))
    oy = float(offset.get("y", 0.0))
    oyaw = float(offset.get("yaw", 0.0))
    cos_o, sin_o = math.cos(oyaw), math.sin(oyaw)

    # 自动识别 mm（底盘 getLaser 原始数组）与 m（测试或归一化输入）
    scale = 1.0
    for sample in raw_scan:
        try:
            fv = float(sample)
        except (TypeError, ValueError):
            continue
        if math.isfinite(fv) and fv > 100.0:
            scale = 0.001
            break

    left_dists = []
    right_dists = []
    max_r = float(max_range_m)
    min_self = float(self_exclusion_m)
    lat_min = float(lateral_band_min_m)

    for idx, sample in enumerate(raw_scan):
        try:
            r = float(sample) * scale
        except (TypeError, ValueError):
            continue
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        theta = angle_start + idx * increment
        xl = r * math.cos(theta)
        yl = r * math.sin(theta)
        xc = ox + cos_o * xl - sin_o * yl
        yc = oy + sin_o * xl + cos_o * yl
        dist = math.hypot(xc, yc)
        if dist <= min_self or dist > max_r:
            continue
        if yc >= lat_min:
            left_dists.append(dist)
        elif yc <= -lat_min:
            right_dists.append(dist)

    def _robust_clearance(dists):
        if len(dists) < int(min_points_per_side):
            return max_r
        dists.sort()
        k = min(max(0, int(robust_kth) - 1), len(dists) - 1)
        return float(dists[k])

    left_clear = _robust_clearance(left_dists)
    right_clear = _robust_clearance(right_dists)
    direction = "cw" if left_clear >= right_clear else "ccw"
    return {
        "direction": direction,
        "left_clearance_m": left_clear,
        "right_clearance_m": right_clear,
        "left_points": len(left_dists),
        "right_points": len(right_dists),
    }


def choose_loaded_turn_direction_from_2d_lidar(ws, *, config=None, timeout=1.0):
    """读取主2D雷达 scan_link 并返回重载调头建议方向与净空诊断；不可用时安全返回 (None, None)。"""
    cfg = (config or {}).get("rotate_in_place", {}) if isinstance(config, dict) else {}
    mode = str(cfg.get("loaded_turn_direction", "auto_2d_lidar")).strip().lower()
    if mode in ("cw", "clockwise"):
        return "cw", {"mode": "fixed", "direction": "cw"}
    if mode in ("ccw", "counterclockwise"):
        return "ccw", {"mode": "fixed", "direction": "ccw"}
    if mode in ("shortest", "none", "auto", ""):
        return None, {"mode": "shortest", "direction": None}
    if mode != "auto_2d_lidar":
        raise ValueError("rotate_in_place.loaded_turn_direction 仅支持 auto_2d_lidar/cw/ccw/shortest")

    if not (hasattr(ws, "send") and hasattr(ws, "recv")):
        return None, {"mode": "auto_2d_lidar", "fallback": "mock_ws"}

    from ..table_api import read_laser_packet_from_ws

    max_range_m = float(cfg.get("loaded_turn_lidar_max_range_m", 8.0))
    old_timeout = None
    try:
        if hasattr(ws, "gettimeout"):
            old_timeout = ws.gettimeout()
        if hasattr(ws, "settimeout"):
            ws.settimeout(float(timeout))
        packet = read_laser_packet_from_ws(ws, timeout=float(timeout))
    except Exception as exc:
        return None, {"mode": "auto_2d_lidar", "fallback": f"read_failed: {exc}"}
    finally:
        if old_timeout is not None and hasattr(ws, "settimeout"):
            try:
                ws.settimeout(old_timeout)
            except Exception:
                pass

    info = evaluate_2d_lidar_turn_clearance(packet, max_range_m=max_range_m)
    info["mode"] = "auto_2d_lidar"
    return info["direction"], info
