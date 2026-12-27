"""WebSocket 雷达、位姿、TABLE、急停和货叉接口。"""

import json
import math
import re
import threading
import time

import numpy as np
import websocket

from .core.geometry import calc_middle_points

from .config import (
    ACTION_NONE, CONFIG, FORK_HEIGHT, FORK_HEIGHT_TOLERANCE,
    POINT_END, POINT_MIDDLE, POINT_START, STATUS_INTERVAL, TABLE_TIMEOUT,
)

# 过滤开机的第一帧
def read_laser_from_ws_filter(ws,
                      timeout=5.0):
    """从 websocket 读取当前激光雷达 scan 数据，命令：{"cmd": "getLaser"}"""
    payload = {"cmd": "getLaser"}
    ws.send(json.dumps(payload))
    raw = ws.recv()

    response = json.loads(raw)

def read_laser_from_ws(ws,
                      timeout=5.0):
    """从 websocket 读取当前激光雷达 scan 数据，命令：{"cmd": "getLaser"}"""

    return _read_main_laser_data(ws, timeout=timeout).get("scan", [])


def _read_main_laser_data(ws, timeout=5.0, frame_id=None):
    """读取主2D雷达并同步扫描参数到 CONFIG。

    固件版本间主雷达 frame 可能是 ``scan_link`` 或 ``/scan4_link``；
    少数版本才使用 ``scan1_link``。
    部分版本一次返回多雷达的 subscriptionLaser_result；只接受这几个
    已知主雷达别名，不会误选 scan2/scan3。
    """

    payload = {"cmd": "getLaser"}
    ws.send(json.dumps(payload))
    raw = ws.recv()

    response = json.loads(raw)

    lasers = response.get("data", [])
    if not isinstance(lasers, list):
        lasers = []
    by_frame = {
        str(item.get("rame_id", "")).lstrip("/"): item
        for item in lasers if isinstance(item, dict)
    }
    # /scan4_link carries the same controller laserOffset (normally x=0.94)
    # as the historical scan_link.  Prefer it over scan1_link, whose zero
    # offset belongs to a different sensor on newer multi-laser firmware.
    if frame_id is not None:
        requested = str(frame_id).lstrip("/")
        laser_data = by_frame.get(requested)
    else:
        # Legacy callers retain the historical compatibility order. Dynamic
        # wall control passes an explicit frame_id and never uses this path.
        laser_data = (
            by_frame.get("scan_link")
            or by_frame.get("scan4_link")
            or by_frame.get("scan1_link")
        )
    if laser_data is not None:
        CONFIG["angle_start"] = laser_data["angle_start"]
        CONFIG["increment"] = laser_data["increment"]
        CONFIG["range_min"] = laser_data["range_min"]
        CONFIG["range_max"] = laser_data["range_max"]
        return laser_data

    frames = [str(item.get("rame_id", "")) for item in lasers if isinstance(item, dict)]
    raise ValueError(
        "getLaser响应没有指定2D雷达(%s)；收到frame=%s" %
        (str(frame_id) if frame_id is not None
         else "scan_link/scan4_link/scan1_link", frames)
    )


def read_laser_packet_from_ws(ws, timeout=5.0, frame_id=None):
    """返回新模型所需的扫描数据、参数和控制器二维雷达外参。"""
    laser_data = _read_main_laser_data(ws, timeout=timeout, frame_id=frame_id)
    offset = laser_data.get("laserOffset")
    if not isinstance(offset, (list, tuple)) or len(offset) < 3:
        raise ValueError("主2D雷达缺少有效laserOffset[x, y, yaw]")
    try:
        offset_values = [float(offset[index]) for index in range(3)]
    except (TypeError, ValueError) as exc:
        raise ValueError("主2D雷达laserOffset必须是数值[x, y, yaw]") from exc
    if not all(math.isfinite(value) for value in offset_values):
        raise ValueError("主2D雷达laserOffset包含非有限值")
    return {
        "raw_laser": laser_data,
        "scan": laser_data.get("scan", []),
        "angle_start": float(laser_data["angle_start"]),
        "increment": float(laser_data["increment"]),
        "range_min": float(laser_data["range_min"]),
        "range_max": float(laser_data["range_max"]),
        "laser_offset": {
            "x": offset_values[0],
            "y": offset_values[1],
            "yaw": offset_values[2],
        },
    }


class RosScanSubscriber:
    """Read a configured 2D scan; latest_only continuously drains the socket.

    The proprietary bridge omits acquisition timestamps. In that format,
    scan_received_at tracks when the scan contents last changed locally; it
    cannot prove freshness upstream of this connection.
    """

    def __init__(self, url, *, topic="/scan", scan_name="scan", timeout=5.0,
                 websocket_module=None, latest_only=False, max_scan_age_s=0.5):
        module = websocket_module or websocket
        self.topic = str(topic)
        self.scan_name = str(scan_name)
        self.timeout = float(timeout)
        # websocket-client's optional pure-Python UTF-8 validation can become
        # slower than this multi-laser stream on the onboard CPU. recv still
        # decodes text with strict UTF-8 before json.loads parses it.
        options = {"skip_utf8_validation": True} if websocket_module is None else {}
        self.ws = module.create_connection(str(url), timeout=self.timeout, **options)
        self.ws.send(json.dumps({
            "channel": "ros", "op": "subscribe_scan", "topic": self.topic,
        }))
        self.latest_only = bool(latest_only)
        self.max_scan_age_s = float(max_scan_age_s)
        self._condition = threading.Condition()
        self._closed = False
        self._latest = None
        self._reader_error = None
        self._scan_signature = None
        self._scan_updated_at = None
        self._reader_thread = None
        if self.latest_only:
            self._reader_thread = threading.Thread(
                target=self._receive_latest, name="latest-ros-scan", daemon=True,
            )
            self._reader_thread.start()

    @staticmethod
    def _scan_item(message, scan_name):
        if isinstance(message, list):
            for item in message:
                if isinstance(item, dict) and str(item.get("name", "")) == scan_name:
                    return item, "mm"
            return None, None
        if isinstance(message, dict):
            frame = message.get("header", {}).get("frame_id", "")
            if "ranges" in message and (not frame or frame.lstrip("/") == "scan_link"):
                return {
                    "name": scan_name,
                    "rame_id": frame or "scan_link",
                    "scan": message.get("ranges", []),
                    "angle_start": message.get("angle_min"),
                    "increment": message.get("angle_increment"),
                    "range_min": message.get("range_min"),
                    "range_max": message.get("range_max"),
                    "header": message.get("header", {}),
                }, "m"
        return None, None

    def read_packet(self):
        if self.latest_only:
            deadline = time.monotonic() + self.timeout
            with self._condition:
                while True:
                    if self._closed:
                        raise RuntimeError("ROS扫描订阅已关闭")
                    if self._reader_error is not None:
                        raise self._reader_error
                    if self._latest is not None:
                        age = time.monotonic() - self._latest["scan_received_at"]
                        if not 0 <= age <= self.max_scan_age_s:
                            raise TimeoutError(
                                "ROS扫描未更新: age=%.3fs limit=%.3fs" %
                                (age, self.max_scan_age_s)
                            )
                        return dict(self._latest, scan_age_s=age)
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("等待最新ROS扫描超时")
                    self._condition.wait(remaining)
        return self._read_stream_packet()

    def _receive_latest(self):
        # Only this thread reads the socket. Fitting/control cannot hold up
        # reception: each packet replaces the previous one, with no FIFO queue.
        while not self._closed:
            try:
                packet = self._read_stream_packet()
            except Exception as exc:
                with self._condition:
                    self._reader_error = exc
                    self._condition.notify_all()
                if isinstance(exc, (TimeoutError, ValueError)):
                    continue
                return
            with self._condition:
                self._latest = packet
                self._reader_error = None
                self._condition.notify_all()

    def _read_stream_packet(self):
        deadline = time.monotonic() + self.timeout
        last_message = None
        while time.monotonic() < deadline:
            self.ws.settimeout(max(0.05, deadline - time.monotonic()))
            try:
                message = self.ws.recv()
                received_at = time.monotonic()
                response = json.loads(message)
                decoded_at = time.monotonic()
            except websocket.WebSocketTimeoutException as exc:
                raise TimeoutError(
                    f"等待ROS {self.topic}扫描超时，目标扫描={self.scan_name}"
                ) from exc
            if not isinstance(response, dict):
                continue
            if response.get("op") != "publish" or response.get("topic") != self.topic:
                continue
            item, unit = self._scan_item(response.get("msg"), self.scan_name)
            if item is None:
                last_message = response
                continue
            try:
                scan = [
                    float(value) * (1000.0 if unit == "m" else 1.0)
                    for value in item["scan"]
                ]
                packet = {
                    "scan": scan,
                    "angle_start": float(item["angle_start"]),
                    "increment": float(item["increment"]),
                    "range_min": float(item["range_min"]),
                    "range_max": float(item["range_max"]),
                    "laser_offset": {"x": 0.0, "y": 0.0, "yaw": 0.0},
                    "source_topic": self.topic,
                    "source_name": self.scan_name,
                    "source_frame": str(item.get("rame_id", "scan_link")),
                    "source_range_unit": unit,
                    "source_header": item.get("header"),
                    "source_timeout_sec": item.get("timeoutSec"),
                }
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(
                    f"ROS {self.topic}中的{self.scan_name}扫描字段无效：{exc}"
                ) from exc
            if not packet["scan"] or packet["increment"] == 0.0:
                raise ValueError(f"ROS {self.topic}中的{self.scan_name}扫描为空或角分辨率无效")
            if float(item.get("timeoutSec", 0)) > 0:
                raise ValueError(
                    "ROS %s[%s]雷达超时: timeoutSec=%s" %
                    (self.topic, self.scan_name, item["timeoutSec"])
                )
            now = received_at
            # This bridge may republish one scan many times and omit header.
            # Repeated data must not renew its freshness indefinitely. A ROS
            # acquisition stamp, when present, distinguishes identical new scans.
            header = item.get("header") or {}
            stamp = header.get("stamp")
            sequence = header.get("seq", item.get("seq"))
            has_stamp = bool(stamp) and (not isinstance(stamp, dict) or any(stamp.values()))
            if has_stamp or sequence is not None:
                signature = (json.dumps(stamp, sort_keys=True), sequence)
                basis = "source_stamp_or_sequence"
            else:
                signature = (packet["angle_start"], packet["increment"], tuple(packet["scan"]))
                basis = "content_change"
            if signature != self._scan_signature:
                self._scan_signature = signature
                self._scan_updated_at = now
            packet["scan_received_at"] = self._scan_updated_at
            packet["message_received_at"] = now
            packet["scan_freshness_basis"] = basis
            packet["decode_duration_s"] = decoded_at - received_at
            return packet
        raise TimeoutError(
            f"ROS {self.topic}没有目标扫描{self.scan_name}；"
            f"最近消息={str(last_message)[:300]}"
        )

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        if self._reader_thread is not None:
            # Interrupt recv before joining; no close handshake on a live
            # reader socket, which would otherwise race its recv call.
            self.ws.shutdown()
            self._reader_thread.join(timeout=max(1.0, self.timeout + 0.1))
        self.ws.close()

def read_laser4_from_ws_filter(timeout=5.0):
    payload = {"channel":"ros","op":"subscribe_scan","topic":"/scan"}

    ws = websocket.create_connection("ws://192.168.31.7:6060", timeout=5)
    try:
        ws.send(json.dumps(payload))
        raw = ws.recv() # 每次开关拿到的第一次数据是{"channel":"ros","level":"info","message":"Connected to ws_ros_bridge","op":"status"}
        raw = ws.recv() # 这次的数据才是正常数据
    finally:
        ws.close()
    # ws.send(json.dumps(payload))
    # raw = ws.recv()
    response = json.loads(raw)

def read_laser4_from_ws(timeout=5.0):
    payload = {"channel":"ros","op":"subscribe_scan","topic":"/scan"}

    ws = websocket.create_connection("ws://192.168.31.7:6060", timeout=5)
    try:
        ws.send(json.dumps(payload))
        raw = ws.recv() # 每次开关拿到的第一次数据是{"channel":"ros","level":"info","message":"Connected to ws_ros_bridge","op":"status"}
        raw = ws.recv() # 这次的数据才是正常数据
    finally:
        ws.close()

    # ws.send(json.dumps(payload))
    # raw = ws.recv()
    # raw = ws.recv()

    response = json.loads(raw)

    for laser_data in response.get("msg", []):
        if laser_data.get("rame_id") == "/scan4_link":
            scan_array = laser_data.get("scan", [])
            if(CONFIG["readed_param"] == False):
                CONFIG["angle_start4"] = laser_data["angle_start"]
                CONFIG["increment4"] = laser_data["increment"]
                CONFIG["range_min4"] = laser_data["range_min"]
                CONFIG["range_max4"] = laser_data["range_max"]
                CONFIG["readed_param"] = True

            return scan_array

    raise ValueError(f"无法解析 getLaser4 返回值：{response}")







def read_wheel_pose_from_ws(ws, timeout=0.5):
    """只读0x60的x/y/yaw（m/m/rad）；received_at是本机单调接收时间。

    不清零里程，不使用0x100或速度积分补值。静止同值是合法读数。
    """
    from .transport.table_client import TableClient

    values = TableClient(ws, timeout=timeout).read("60", 12, "float")
    if not isinstance(values, (list, tuple)) or len(values) != 3:
        raise ValueError("0x60轮式里程计必须返回三个float")
    if any(isinstance(value, bool) for value in values):
        raise ValueError("0x60轮式里程计返回了布尔值")
    x, y, yaw = (float(value) for value in values)
    if not all(math.isfinite(value) for value in (x, y, yaw)):
        raise ValueError("0x60轮式里程计包含非有限值")
    return {"x": x, "y": y, "yaw": yaw, "received_at": time.monotonic()}


def status_has_emergency(status):
    """识别物理/软急停标志和控制器急停错误码。"""
    if not isinstance(status, dict):
        return False
    flags = (status.get("emgstop"), status.get("emgStop"))
    if any(str(flag).strip().lower() in ("true", "1") for flag in flags):
        return True
    codes = set(re.findall(r"\d+", str([
        status.get("errorcode"), status.get("errcode"),
    ])))
    return bool(codes & {"10001", "10003"})


def wait_for_emergency_release(ws, status=None, *, status_reader=None):
    """只等待急停解除，返回最新状态和暂停时长，不写控制命令。"""
    reader = get_agv_status if status_reader is None else status_reader
    if status is None:
        status = reader(ws)
    if not status_has_emergency(status):
        return status, 0.0
    paused_at = time.monotonic()
    print("检测到急停，当前任务暂停，程序保持运行。", flush=True)
    while status_has_emergency(status):
        time.sleep(0.2)
        status = reader(ws)
    print("急停已解除，自动继续等待控制器原任务。", flush=True)
    return status, time.monotonic() - paused_at


def get_control_state(ws, timeout=5.0):
    """读取路线控制器状态，用于区分活动路线和历史错误码。"""
    ws.send(json.dumps({"cmd": "getControlState"}))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.05, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "controlState_result":
            return reply.get("data", {})
    raise TimeoutError("等待 controlState_result 超时")


def control_state_is_idle(state):
    """Return whether the route controller has no active navigation task."""
    if not isinstance(state, dict):
        return False
    if state.get("action_exist") or state.get("c_action_exist"):
        return False
    try:
        if int(state.get("currentpathsize", 0) or 0) > 0:
            return False
    except (TypeError, ValueError):
        return False
    if str(state.get("nav_model", "FREE")).upper() not in ("", "FREE"):
        return False
    result = state.get("result")
    if result not in (None, -2, "-2", 1, "1"):
        return False
    return True


def read_agv_pose_attitude_from_ws(ws, timeout=5.0):
    """从同一条控制器状态消息解析地图位姿和融合 roll/pitch。"""
    return parse_agv_pose_attitude(get_agv_status(ws, timeout=timeout))


def parse_agv_pose_attitude(status):
    """Validate pose and attitude from one controller status response."""
    if not isinstance(status, dict):
        raise ValueError("getAgvStatus的data不是对象")
    position = status.get("pos")
    posture = status.get("posture")
    if not isinstance(position, dict):
        raise ValueError("getAgvStatus缺少data.pos地图位姿")
    if not isinstance(posture, dict):
        raise ValueError("getAgvStatus缺少data.posture融合姿态")
    try:
        pose = {
            "x": float(position["x"]),
            "y": float(position["y"]),
            "yaw": float(position["theta"]),
        }
        attitude = {
            "roll": float(posture["roll"]),
            "pitch": float(posture["pitch"]),
        }
    except KeyError as exc:
        raise ValueError(f"getAgvStatus姿态字段缺失：{exc.args[0]}") from exc
    except (TypeError, ValueError) as exc:
        raise ValueError("getAgvStatus位姿或倾角不是有效数值") from exc
    values = (*pose.values(), *attitude.values())
    if not all(math.isfinite(value) for value in values):
        raise ValueError("getAgvStatus位姿或倾角包含非有限值")
    return {"pose": pose, "attitude": attitude}

def transform_points(points, add_x=0.0, add_y=0.0, origin=(0.0, 0.0), angle=0.0):
    """
    将坐标系1中的点变换到坐标系2中。
    
    参数：
    points : array_like, shape (N, 2)
        原始点坐标
    add_x : float
        x坐标加上的值（默认0.94）
    add_y : float
        y坐标加上的值（默认0.0）
    origin : tuple
        坐标系1原点在坐标系2中的位置 (Ox, Oy)
    angle : float
        坐标系1相对于坐标系2的旋转角（弧度，逆时针为正）
    
    返回：
    transformed : ndarray, shape (N, 2)
        在坐标系2中的点坐标
    """
    # 车厢角点通常已经是 ``(x, y)`` 数组，但部分雷达/拟合返回会保留
    # ``{"x": ..., "y": ...}`` 点记录。统一在这里解包，避免后续
    # ``+= add_x`` 时出现 ``dict + float``，并保持原有数值点调用兼容。
    if isinstance(points, dict):
        points = [points]
    normalized_points = []
    for point in points:
        if isinstance(point, dict):
            if "x" not in point or "y" not in point:
                raise ValueError(f"坐标点字典缺少 x/y：{point}")
            normalized_points.append((point["x"], point["y"]))
        else:
            normalized_points.append(point)
    points = np.asarray(normalized_points, dtype=float)
    if points.ndim != 2 or points.shape[1] < 2:
        raise ValueError(f"坐标点格式不正确，期望(N,2)：{points!r}")
    points = points[:, :2]
    
    # 第一步：x坐标加上 add_x add_y
    shifted = points.copy()
    shifted[:, 0] += add_x
    shifted[:, 1] += add_y
    
    # 第二步：构建旋转矩阵
    cos_a = np.cos(angle)
    sin_a = np.sin(angle)
    R = np.array([
        [cos_a, -sin_a],
        [sin_a,  cos_a]
    ])
    
    # 第三步：变换
    Ox, Oy = origin
    transformed = shifted @ R.T + np.array([Ox, Oy])
    
    return transformed

def clac_Middle_points_with_yaws(
    final_point,
    yaw_offset=0.0,
    y_offset=0.2,
    x_offset=2.0,
    CarriageLen=6.0,
    lateral_reference_point=None,
    point18_lateral_offset=None,
    point17_lateral_offset=None,
    point16_lateral_offset=None,
    point18_to_point20_distance=None,
):
    """兼容旧名称：委托无全局状态的 canonical 几何实现。

    局部坐标约定为：+x沿车厢前进方向，+y沿车体左侧；
    因此这里的正y_offset表示向车体左侧偏移。
    """

    return calc_middle_points(
        final_point, yaw_offset=yaw_offset, y_offset=y_offset,
        x_offset=x_offset, carriage_length=CarriageLen,
        lateral_reference_point=lateral_reference_point,
        point18_lateral_offset=point18_lateral_offset,
        point17_lateral_offset=point17_lateral_offset,
        point16_lateral_offset=point16_lateral_offset,
        point18_to_point20_distance=(
            CONFIG["point18_to_point20_distance"]
            if point18_to_point20_distance is None else point18_to_point20_distance
        ),
    )

def receive_table_write(ws, timeout=TABLE_TIMEOUT):
    """等待TABLE写入结果。"""
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        # print("收到:", json.dumps(reply, ensure_ascii=False))
        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
    raise TimeoutError("等待TABLE写入响应超时")

def table_set(ws, writes):
    """发送一组TABLE写入。"""
    command = {"cmd": "table", "command": "set", "writes": writes}
    # print("发送:", json.dumps(command, ensure_ascii=False))
    ws.send(json.dumps(command))
    receive_table_write(ws)

def set_fork_height(ws, target_height):
    table_set(
        ws,
        [
            {
                "address": "48",
                "len": 4,
                "type": "float",
                "cmd": "write",
                "data": [target_height],
            }
        ],
    )


def read_fork_height(ws, timeout=TABLE_TIMEOUT):
    """读取TABLE地址28中的货叉实际高度（米）。"""
    request = [
        {"address": "28", "len": 4, "type": "float", "cmd": "read"}
    ]
    deadline = time.monotonic() + max(0.0, float(timeout))
    ws.send(json.dumps({"cmd": "table", "command": "get", "reads": request}))

    while time.monotonic() < deadline:
        ws.settimeout(max(0.05, deadline - time.monotonic()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        if reply.get("cmd") != "table_reads_result":
            terminal.detail(
                "收到消息（非table_reads_result）：%s"
                % json.dumps(reply, ensure_ascii=False)
            )
            continue
        if reply.get("code") != 0:
            raise RuntimeError("读取货叉高度失败：%s" % reply)
        item = _table_read_item(reply, "28")
        if item is None:
            continue
        try:
            return float(item["value"][0])
        except (IndexError, KeyError, TypeError, ValueError) as exc:
            raise RuntimeError("货叉高度响应格式错误：%s" % reply) from exc

    raise TimeoutError("读取货叉高度超时")


def wait_for_fork(ws, seconds, target, *, pause_on_emergency=False):
    deadline = time.time() + seconds
    last_remaining = None

    while time.time() < deadline:
        if pause_on_emergency:
            _, paused_seconds = wait_for_emergency_release(ws)
            deadline += paused_seconds
        remaining = max(0, math.ceil(deadline - time.time()))
        if remaining != last_remaining:
            last_remaining = remaining

        # 先检查安全位
        try:
            status = get_agv_status(ws)
            if status.get("emgstop") or status.get("emgStop"):
                raise RuntimeError("检测到急停状态")
            if status.get("wheellock") or status.get("wheelLock"):
                raise RuntimeError("检测到轮锁状态")
        except Exception:
            # 若获取状态失败，继续尝试读取TABLE以免长时间阻塞
            pass

        # 读取货叉实际高度，短超时以快速轮询。
        try:
            val = read_fork_height(
                ws, timeout=min(1.0, max(0.1, deadline - time.time()))
            )
            terminal.detail("当前货叉高度：%.3f m" % val)
            if abs(val - target) <= FORK_HEIGHT_TOLERANCE:
                print("检测到货叉已到位（%.3f m），结束等待。" % val)
                return val
        except Exception as exc:
            terminal.warning("轮询TABLE读取时发生：%s（继续重试直到超时）" % exc)

        # 休眠一小段时间再继续轮询
        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.time())))

    raise TimeoutError(
        "等待货叉到达%.3f m超时（等待%.1f秒）" % (target, seconds)
    )









def write_table_u8(ws, address, value, timeout=1.0):
    request = [{"address": address,"len": 1,"type": "int8","cmd": "write","data": [value]}]
    ws.send(json.dumps({"cmd": "table","command": "set","writes": request}))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.05, deadline - time.time())) # 设置ws读取的超时时间
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
    raise TimeoutError("等待TABLE 0x%s读取结果超时。" % address)

def write_table_float(ws, address, value, timeout=1.0):
    request = [{"address": address,"len": 4,"type": "float","cmd": "write","data": [value]}]
    ws.send(json.dumps({"cmd": "table","command": "set","writes": request}))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.05, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError("TABLE写入失败：%s" % reply)
            return
    raise TimeoutError("等待TABLE 0x%s读取结果超时。" % address)





def write_float_to_table(ws, address, value, timeout=1.0):
    """写入 float 值到 TABLE。"""
    payload = {
        "cmd": "table",
        "command": "set",
        "writes": [{
            "address": address, "len": 12, "type": "float",
            "cmd": "write", "data": value,
        }],
    }
    ws.send(json.dumps(payload))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError(f"TABLE写入失败：{reply}")
            return
        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError(f"TABLE写入失败：{reply}")
            return
    raise TimeoutError(f"等待TABLE 0x{address}写入响应超时")

def send_emergency_stop(ws, timeout=5.0):
    """
    发送软急停命令，使AGV紧急停止。
    
    参数:
    ws_url: websocket地址，默认 ws://192.168.31.7:6060
    timeout: 连接和响应超时时间（秒）
    
    返回:
    dict: {
        "success": bool,
        "message": str,
        "raw_response": dict  # 原始响应
    }
    
    发送的JSON命令:
    {
        "cmd": "softScram",
        "data": true
    }
    """
    
    payload = {
        "cmd": "softScram",
        "data": True
    }
    
    # print("发送急停命令:", json.dumps(payload, ensure_ascii=False))
    
    try:
        # 发送急停命令
        ws.send(json.dumps(payload))
        
        # 等待响应
        deadline = time.time() + timeout
        while time.time() < deadline:
            ws.settimeout(max(0.1, deadline - time.time()))
            try:
                reply = json.loads(ws.recv())
            except websocket.WebSocketTimeoutException:
                continue
            
            # print("收到响应:", json.dumps(reply, ensure_ascii=False))
            
            # 检查软急停响应结果
            if reply.get("cmd") in ("softScram_result"):
                if reply.get("code") == 0:
                    print("✅ 急停命令发送成功，AGV应已紧急停止。")
                    return 
                else:
                    error_msg = f"急停命令发送失败，错误码：{reply.get('code')}"
                    print(f"❌ {error_msg}")
                    return 
        # 超时
        error_msg = "等待急停命令响应超时"
        print(f"❌ {error_msg}")
        return 
    except Exception as exc:
        error_msg = f"发送急停命令异常：{exc}"
        print(f"❌ {error_msg}")
        return 

def clear_emergency_stop(ws, timeout=5.0):
    
    payload = {
        "cmd": "softScram",
        "data": False
    }
    
    try:
        # 发送清除急停命令
        ws.send(json.dumps(payload))
        
        # 等待响应
        deadline = time.time() + timeout
        while time.time() < deadline:
            ws.settimeout(max(0.1, deadline - time.time()))
            try:
                reply = json.loads(ws.recv())
            except websocket.WebSocketTimeoutException:
                continue
            
            # 检查软急停响应结果
            if reply.get("cmd") in ("softScram_result"):
                if reply.get("code") == 0:
                    print("✅ 清除急停命令发送成功。")
                    return
                else:
                    error_msg = f"清除急停命令发送失败，错误码：{reply.get('code')}"
                    print(f"❌ {error_msg}")
                    return
        # 超时
        error_msg = "等待清除急停命令响应超时"
        print(f"❌ {error_msg}")
        return
    except Exception as exc:
        error_msg = f"发送清除急停命令异常：{exc}"
        print(f"❌ {error_msg}")
        return


# Original imports remain supported; implementations live in transport.
from .transport.status_client import read_car_pose_from_ws, get_agv_status
from .transport.table_client import (
    _table_address_key, _table_read_item, read_table_u8, read_float_from_table,
)
from .core import terminal
