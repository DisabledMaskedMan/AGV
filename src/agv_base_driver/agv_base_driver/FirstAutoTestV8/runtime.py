"""运行时依赖，由入口初始化，其他模块只读取这里的句柄。"""

import math
import json
import threading
import time

ros_node = None
laser_publisher = None
camera_subscription = None
navigation_status_subscription = None
attitude_subscription = None
websocket_connection = None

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
        navigation_status_messages.clear()
