"""运行时依赖，由入口初始化，其他模块只读取这里的句柄。"""

import math
import json
import threading
import time

ros_node = None
laser_publisher = None
camera_subscription = None
navigation_status_subscription = None
pickup_peer_state_subscription = None
attitude_subscription = None
websocket_connection = None

# 师弟 nav6 只读状态缓存（/nav6/state JSON）；用于发 ok 前确认对方在线且空闲。
pickup_peer_state = None
pickup_peer_state_lock = threading.Lock()

# Latest fused chassis roll/pitch. Receipt time uses time.monotonic() so age
# checks are independent of ROS/system clock configuration.
latest_attitude = None
attitude_lock = threading.Lock()
carriage_model_diagnostics = None

# c9通过ROS String发送的动态取货坐标。用队列保存，避免回调线程和流程
# 线程之间直接共享一个可被覆盖的字符串。
camera_pose_messages = []
camera_pose_lock = threading.Lock()

# 50 点掉头流程的握手消息。与相机动态坐标队列分开，避免把
# /agv/navigation_status 上的 ``ok`` 当成相机 JSON 解析。
navigation_status_messages = []
navigation_status_lock = threading.Lock()
# Formal global flow accepts only an externally identified ok in this window.
navigation_status_experimental = False
handshake_waiting = False
handshake_started_ns = 0
handshake_acknowledged = False
# ROS 2 normally delivers a node's own publication to its subscriptions.  A
# short-lived budget lets the callback discard that local echo while retaining
# the next ``ok`` from the other controller as the real acknowledgement.
navigation_status_local_echoes = 0
navigation_status_local_echo_deadline = 0.0

# Per-box pickup motion compensation received during the active handshake.
pickup_error_messages = {}
pickup_error_conflicts = set()
pickup_error_expected_cycle = None
pickup_error_lock = threading.Lock()


def store_attitude(roll, pitch, *, source_stamp=None, received_at=None):
    """Store a fused roll/pitch sample and return a detached copy."""
    sample = {
        "roll": float(roll),
        "pitch": float(pitch),
        "source_stamp": source_stamp,
        "received_at": time.monotonic() if received_at is None else float(received_at),
    }
    if not all(math.isfinite(sample[name]) for name in ("roll", "pitch", "received_at")):
        raise ValueError("底盘姿态必须是有限数值")
    global latest_attitude
    with attitude_lock:
        latest_attitude = sample
        return dict(sample)


def clear_attitude():
    global latest_attitude
    with attitude_lock:
        latest_attitude = None


def get_latest_attitude(*, max_age_s=None, now=None):
    """Return the latest attitude, rejecting missing or stale samples."""
    with attitude_lock:
        sample = None if latest_attitude is None else dict(latest_attitude)
    if sample is None:
        raise RuntimeError("尚未收到有效的底盘roll/pitch姿态")
    if max_age_s is not None:
        current = time.monotonic() if now is None else float(now)
        age = current - sample["received_at"]
        if age < -0.1 or age > float(max_age_s):
            raise RuntimeError(
                f"底盘姿态已过期：age={age:.3f}s，限制={float(max_age_s):.3f}s"
            )
        sample["age_s"] = age
    return sample


def publish_pickup_status(value):
    """发布取货请求；正式入口的发布器绑定 /agv/pickup_status。"""
    return _publish_status(value, suppress_local_echo=False)


def publish_navigation_status(value):
    """旧实验入口兼容接口；正式六箱请调用 publish_pickup_status。"""
    return _publish_status(value, suppress_local_echo=True)


def _publish_status(value, *, suppress_local_echo):
    """ROS依赖仅在实际发布时加载，双话题不占用同话题回声预算。"""
    if laser_publisher is None:
        return False
    from std_msgs.msg import String

    message = String()
    message.data = str(value)
    global navigation_status_local_echoes, navigation_status_local_echo_deadline
    if (
        suppress_local_echo
        and navigation_status_subscription is not None
        and message.data.strip().lower() == "ok"
    ):
        with navigation_status_lock:
            navigation_status_local_echoes += 1
            # Do not suppress a delayed external acknowledgement forever if a
            # middleware implementation does not loop the local publication.
            navigation_status_local_echo_deadline = time.monotonic() + 1.0
    laser_publisher.publish(message)
    return True


def spin_once(timeout_sec=None):
    """处理一次 ROS 回调。"""
    import rclpy

    rclpy.spin_once(ros_node, timeout_sec=timeout_sec)


def clear_camera_pose_messages():
    """清理上一箱遗留的相机消息。"""
    with camera_pose_lock:
        camera_pose_messages.clear()


def store_camera_pose_message(value):
    """保存相机原始JSON字符串，返回当前队列长度。"""
    with camera_pose_lock:
        camera_pose_messages.append(str(value))
        return len(camera_pose_messages)


def pop_camera_pose_message():
    """取出最早一条尚未处理的相机消息。"""
    with camera_pose_lock:
        if not camera_pose_messages:
            return None
        return camera_pose_messages.pop(0)


def clear_navigation_status_messages():
    """清理上一阶段遗留的导航状态消息。"""
    global navigation_status_local_echoes, navigation_status_local_echo_deadline
    with navigation_status_lock:
        navigation_status_messages.clear()
        navigation_status_local_echoes = 0
        navigation_status_local_echo_deadline = 0.0


def begin_pickup_error_cycle(cycle):
    """Open a fresh compensation window for exactly one box."""
    cycle = int(cycle)
    if cycle <= 0:
        raise ValueError("箱号必须大于0")
    global pickup_error_expected_cycle
    with pickup_error_lock:
        pickup_error_messages.clear()
        pickup_error_conflicts.clear()
        pickup_error_expected_cycle = cycle


def store_pickup_error_message(value):
    """Validate/cache current-box JSON; reject stale, future and conflicts."""
    text = str(value).strip()
    try:
        payload = json.loads(text)
        cycle = int(payload.get("cycle"))
    except (TypeError, ValueError, AttributeError, json.JSONDecodeError):
        return "invalid"
    if (
        not isinstance(payload, dict)
        or payload.get("protocol") != "RACK_PICKUP_MOTION_ERROR_V1"
    ):
        return "invalid"
    with pickup_error_lock:
        if cycle != pickup_error_expected_cycle:
            return "wrong_cycle"
        if cycle in pickup_error_conflicts:
            return "conflict"
        existing = pickup_error_messages.get(cycle)
        if existing is None:
            pickup_error_messages[cycle] = text
            return "stored"
        try:
            duplicate = json.loads(existing) == payload
        except (TypeError, ValueError, json.JSONDecodeError):
            duplicate = False
        if duplicate:
            return "duplicate"
        pickup_error_messages.pop(cycle, None)
        pickup_error_conflicts.add(cycle)
        return "conflict"


def pop_pickup_error_message(cycle=None):
    """Take the active box's message once; conflicted cycles return no data."""
    with pickup_error_lock:
        if cycle is None:
            if not pickup_error_messages:
                return None
            first_cycle = min(pickup_error_messages)
            return pickup_error_messages.pop(first_cycle)
        cycle = int(cycle)
        if cycle != pickup_error_expected_cycle or cycle in pickup_error_conflicts:
            return None
        return pickup_error_messages.pop(cycle, None)


def pickup_error_cycle_conflicted(cycle):
    with pickup_error_lock:
        return int(cycle) in pickup_error_conflicts


def finish_pickup_error_cycle(cycle):
    """Close the current window so delayed messages cannot reach another box."""
    global pickup_error_expected_cycle
    with pickup_error_lock:
        cycle = int(cycle)
        pickup_error_messages.pop(cycle, None)
        pickup_error_conflicts.discard(cycle)
        if pickup_error_expected_cycle == cycle:
            pickup_error_expected_cycle = None


def clear_pickup_error_messages():
    global pickup_error_expected_cycle
    with pickup_error_lock:
        pickup_error_messages.clear()
        pickup_error_conflicts.clear()
        pickup_error_expected_cycle = None


def navigation_status_message_origin(message_info):
    """按订阅话题的发布端GID识别来源，不依赖发送话题的发现时序。"""
    publisher_gid = getattr(message_info, "publisher_gid", None)
    node = ros_node
    subscription = navigation_status_subscription
    if publisher_gid is None or node is None or subscription is None:
        return "unknown"
    try:
        received_gid = tuple(int(value) for value in publisher_gid)
        topic = getattr(subscription, "topic_name", None) or getattr(subscription, "topic", None)
        if not topic or not received_gid or not any(received_gid):
            return "unknown"
        own_name = node.get_name()
        own_namespace = node.get_namespace()
        for endpoint in node.get_publishers_info_by_topic(topic):
            if tuple(int(value) for value in endpoint.endpoint_gid) != received_gid:
                continue
            if endpoint.node_name == own_name and endpoint.node_namespace == own_namespace:
                return "local"
            return "external"
        return "unknown"
    except (AttributeError, RuntimeError, TypeError, ValueError):
        return "unknown"


def consume_navigation_status_local_echo():
    """Consume one armed echo after ROS metadata identifies a local message."""
    global navigation_status_local_echoes, navigation_status_local_echo_deadline
    with navigation_status_lock:
        if navigation_status_local_echoes > 0:
            navigation_status_local_echoes -= 1
        if navigation_status_local_echoes == 0:
            navigation_status_local_echo_deadline = 0.0


def store_navigation_status_message(value, *, verified_external=False):
    """保存 /agv/navigation_status 原始文本，返回队列长度。"""
    global navigation_status_local_echoes, navigation_status_local_echo_deadline
    text = str(value).strip()
    with navigation_status_lock:
        if (
            text.lower() == "ok"
            and navigation_status_local_echoes > 0
            and not verified_external
        ):
            if time.monotonic() <= navigation_status_local_echo_deadline:
                navigation_status_local_echoes -= 1
                return len(navigation_status_messages)
            navigation_status_local_echoes = 0
            navigation_status_local_echo_deadline = 0.0
        navigation_status_messages.append(text)
        return len(navigation_status_messages)


def pop_navigation_status_message():
    """取出最早一条尚未处理的导航状态消息。"""
    with navigation_status_lock:
        if not navigation_status_messages:
            return None
        return navigation_status_messages.pop(0)


def begin_navigation_handshake():
    global handshake_waiting, handshake_started_ns, handshake_acknowledged
    with navigation_status_lock:
        navigation_status_messages.clear()
        handshake_acknowledged = False
        handshake_started_ns = time.time_ns()
        handshake_waiting = True


def store_navigation_handshake_ok(value, *, verified_external, received_timestamp=0):
    global handshake_waiting, handshake_acknowledged
    with navigation_status_lock:
        if not handshake_waiting or not verified_external or str(value).strip() != "ok":
            return False
        if received_timestamp and int(received_timestamp) < handshake_started_ns:
            return False
        handshake_acknowledged = True
        handshake_waiting = False
        return True


def navigation_handshake_received():
    with navigation_status_lock:
        return handshake_acknowledged


def finish_navigation_handshake():
    global handshake_waiting, handshake_started_ns, handshake_acknowledged
    with navigation_status_lock:
        handshake_waiting = False
        handshake_started_ns = 0
        handshake_acknowledged = False


def store_pickup_peer_state(raw_text, *, received_at=None):
    """缓存师弟 /nav6/state JSON 状态快照。"""
    try:
        payload = json.loads(str(raw_text))
    except (TypeError, ValueError):
        return None
    if not isinstance(payload, dict):
        return None
    stamp = time.monotonic() if received_at is None else float(received_at)
    sample = {"payload": payload, "received_at": stamp}
    global pickup_peer_state
    with pickup_peer_state_lock:
        pickup_peer_state = sample
    return sample


def clear_pickup_peer_state():
    global pickup_peer_state
    with pickup_peer_state_lock:
        pickup_peer_state = None


def get_pickup_peer_state(*, max_age_s=None, now=None):
    with pickup_peer_state_lock:
        sample = pickup_peer_state
    if sample is None:
        return None
    if max_age_s is not None:
        current = time.monotonic() if now is None else float(now)
        if current - sample["received_at"] > float(max_age_s):
            return None
    return sample


def _has_real_pickup_ros_graph():
    return (
        ros_node is not None
        and laser_publisher is not None
        and callable(getattr(laser_publisher, "get_subscription_count", None))
        and callable(getattr(ros_node, "get_publishers_info_by_topic", None))
    )


def check_pickup_peer_ready(*, pickup_topic=None, navigation_topic=None,
                            state_topic=None, state_max_age_s=3.0,
                            require_idle=True, box_index=None, now=None):
    """检查师弟取货节点是否在线且可接收 ok，避免把 ok 发到空气或忙节点。

    返回 (ready: bool, reason: str, warnings: list[str])。
    离线/单元测试若使用桩对象（无真实 rclpy 图查询接口），自动放行不阻断原单测。
    """
    if not _has_real_pickup_ros_graph():
        return True, "mock_runtime", []

    pub_topic = pickup_topic or getattr(laser_publisher, "topic_name", None) or "/agv/pickup_status"
    nav_topic = navigation_topic or getattr(navigation_status_subscription, "topic_name", None) or "/agv/navigation_status"
    st_topic = state_topic or getattr(pickup_peer_state_subscription, "topic_name", None) or "/nav6/state"
    warnings = []

    try:
        sub_count = int(laser_publisher.get_subscription_count())
    except Exception as exc:
        return False, f"查询 {pub_topic} 订阅端失败：{exc}", warnings
    if sub_count <= 0:
        return False, f"未检测到师弟节点订阅 {pub_topic}（请先启动师弟 nav6_node）", warnings

    try:
        own_name = ros_node.get_name()
        own_ns = ros_node.get_namespace()
        nav_pubs = [
            ep for ep in ros_node.get_publishers_info_by_topic(nav_topic)
            if not (getattr(ep, "node_name", None) == own_name
                    and getattr(ep, "node_namespace", None) == own_ns)
        ]
    except Exception as exc:
        return False, f"查询 {nav_topic} 发布端失败：{exc}", warnings
    if not nav_pubs:
        return False, f"未检测到师弟节点发布 {nav_topic}（请先启动师弟 nav6_node）", warnings

    if pickup_peer_state_subscription is not None:
        try:
            state_pubs = ros_node.get_publishers_info_by_topic(st_topic)
        except Exception:
            state_pubs = []
        if state_pubs:
            sample = get_pickup_peer_state(max_age_s=state_max_age_s, now=now)
            if sample is None:
                return False, f"未收到师弟 {st_topic} 实时心跳（可能卡死或刚启动未就绪）", warnings
            payload = sample["payload"]
            task_info = payload.get("task") if isinstance(payload.get("task"), dict) else {}
            scan_info = payload.get("scan") if isinstance(payload.get("scan"), dict) else {}
            if require_idle and task_info.get("busy") is True:
                stage = task_info.get("stage") or "运行中"
                return False, f"师弟 nav6 节点当前正忙（stage={stage}），此时发 ok 会被拒绝", warnings
            if scan_info.get("scan_healthy") is False:
                reason = scan_info.get("last_rejection") or "2D雷达扫描不健康"
                return False, f"师弟 nav6 节点 /scan 异常（{reason}），暂不发 ok", warnings
            mode = task_info.get("mode")
            if mode and str(mode).lower() != "live":
                warnings.append(f"师弟 nav6 当前 mode={mode}（非 live 模式）")
            next_box = task_info.get("next_box_index")
            if box_index is not None and isinstance(next_box, int) and next_box != int(box_index):
                warnings.append(
                    f"师弟 nav6 下箱偏置计数 next_box_index={next_box} 与当前第{box_index}箱不一致（若需对齐请重启 nav6_node）"
                )
    return True, "ok", warnings


def wait_for_pickup_peer_ready(*, timeout_s=2.0, pickup_topic=None,
                               navigation_topic=None, state_topic=None,
                               state_max_age_s=3.0, require_idle=True,
                               box_index=None):
    """在限定时间内轮询 DDS 发现与 /nav6/state，尽快返回就绪结果。"""
    if not _has_real_pickup_ros_graph():
        return True, "mock_runtime", []
    deadline = time.monotonic() + max(0.0, float(timeout_s))
    last = (False, "师弟节点未就绪", [])
    while True:
        spin_once(timeout_sec=0.05)
        for _ in range(16):
            spin_once(timeout_sec=0.0)
        ready, reason, warnings = check_pickup_peer_ready(
            pickup_topic=pickup_topic,
            navigation_topic=navigation_topic,
            state_topic=state_topic,
            state_max_age_s=state_max_age_s,
            require_idle=require_idle,
            box_index=box_index,
        )
        if ready:
            return True, reason, warnings
        last = (ready, reason, warnings)
        if time.monotonic() >= deadline:
            return last
        navigation_status_messages.clear()
