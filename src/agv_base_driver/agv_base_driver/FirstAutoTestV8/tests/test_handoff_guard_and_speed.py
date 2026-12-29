"""Tests for labmate readiness guard and handoff transition speed optimizations."""
import json
import threading
import time
from types import SimpleNamespace

import pytest
import websocket

from FirstAutoTestV8 import main, runtime
from FirstAutoTestV8.config import CONFIG
from FirstAutoTestV8.control import fork_motion, rotation
from FirstAutoTestV8.workflows import turnaround


class FakePublisher:
    def __init__(self, topic_name, sub_count):
        self.topic_name = topic_name
        self._sub_count = sub_count

    def get_subscription_count(self):
        return self._sub_count


class FakeNode:
    def __init__(self, publishers_by_topic, name="navigation_control_node", ns="/"):
        self._pubs = publishers_by_topic
        self._name = name
        self._ns = ns

    def get_name(self):
        return self._name

    def get_namespace(self):
        return self._ns

    def get_publishers_info_by_topic(self, topic):
        return list(self._pubs.get(topic, ()))


def _setup_peer_runtime(monkeypatch, *, pickup_subs=1, nav_pubs=None, state_pubs=None, state_payload=None):
    runtime.clear_pickup_peer_state()
    if nav_pubs is None:
        nav_pubs = [SimpleNamespace(node_name="nav6", node_namespace="/")]
    if state_pubs is None:
        state_pubs = [SimpleNamespace(node_name="nav6", node_namespace="/")]
    pubs = {
        "/agv/navigation_status": nav_pubs,
        "/nav6/state": state_pubs,
    }
    monkeypatch.setattr(runtime, "ros_node", FakeNode(pubs))
    monkeypatch.setattr(runtime, "laser_publisher", FakePublisher("/agv/pickup_status", pickup_subs))
    monkeypatch.setattr(runtime, "navigation_status_subscription", SimpleNamespace(topic_name="/agv/navigation_status"))
    monkeypatch.setattr(runtime, "pickup_peer_state_subscription", SimpleNamespace(topic_name="/nav6/state"))
    monkeypatch.setattr(runtime, "spin_once", lambda **_kw: None)
    if state_payload is not None:
        runtime.store_pickup_peer_state(json.dumps(state_payload))


def test_peer_guard_blocks_when_labmate_not_subscribed(monkeypatch):
    _setup_peer_runtime(monkeypatch, pickup_subs=0)
    ready, reason, _ = runtime.check_pickup_peer_ready()
    assert not ready
    assert "/agv/pickup_status" in reason


def test_peer_guard_blocks_when_nav_status_publisher_missing(monkeypatch):
    _setup_peer_runtime(monkeypatch, pickup_subs=1, nav_pubs=[])
    ready, reason, _ = runtime.check_pickup_peer_ready()
    assert not ready
    assert "/agv/navigation_status" in reason


def test_peer_guard_blocks_when_nav6_busy_or_scan_unhealthy_or_stale(monkeypatch):
    _setup_peer_runtime(monkeypatch, state_payload=None)
    ready, reason, _ = runtime.check_pickup_peer_ready()
    assert not ready and "心跳" in reason

    _setup_peer_runtime(monkeypatch, state_payload={
        "scan": {"scan_healthy": True},
        "task": {"mode": "live", "busy": True, "stage": "TRACK"},
    })
    ready, reason, _ = runtime.check_pickup_peer_ready()
    assert not ready and "正忙" in reason

    _setup_peer_runtime(monkeypatch, state_payload={
        "scan": {"scan_healthy": False, "last_rejection": "scan_timeout"},
        "task": {"mode": "live", "busy": False, "stage": "IDLE"},
    })
    ready, reason, _ = runtime.check_pickup_peer_ready()
    assert not ready and "/scan" in reason


def test_peer_guard_ready_and_warns_on_box_index_or_shadow(monkeypatch):
    _setup_peer_runtime(monkeypatch, state_payload={
        "scan": {"scan_healthy": True},
        "task": {"mode": "shadow", "busy": False, "next_box_index": 5},
    })
    ready, reason, warnings = runtime.check_pickup_peer_ready(box_index=1)
    assert ready and reason == "ok"
    assert any("shadow" in w for w in warnings)
    assert any("next_box_index=5" in w for w in warnings)


def test_wait_handshake_ok_refuses_to_publish_when_peer_not_ready(monkeypatch):
    _setup_peer_runtime(monkeypatch, pickup_subs=0)
    monkeypatch.setitem(CONFIG, "pickup_peer_discovery_timeout_s", 0.0)
    published = []
    monkeypatch.setattr(runtime, "publish_pickup_status", lambda v: published.append(v) or True)
    monkeypatch.setattr("sys.stdin", SimpleNamespace(isatty=lambda: False))
    with pytest.raises(RuntimeError, match="未就绪"):
        turnaround._wait_handshake_ok(1)
    assert published == []
    assert not runtime.handshake_waiting


class DummyRealWs:
    url = "ws://192.168.31.7:6060"
    def send(self, *_a): pass
    def recv(self): return "{}"


def test_wait_external_pickup_breaks_throttle_on_ack_and_uses_wheel_speed(monkeypatch):
    runtime.finish_navigation_handshake()
    runtime.begin_navigation_handshake()
    ws = DummyRealWs()
    now = [100.0]
    polls = []

    monkeypatch.setattr(turnaround.time, "monotonic", lambda: now[0])
    monkeypatch.setattr("sys.stdin", SimpleNamespace(isatty=lambda: False))

    def fake_spin(timeout_sec=0.05):
        now[0] += timeout_sec
        if len(polls) == 1 and not runtime.navigation_handshake_received():
            runtime.store_navigation_handshake_ok("ok", verified_external=True)

    monkeypatch.setattr(runtime, "spin_once", fake_spin)
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "wheel_speed_stopped", lambda _ws: True)
    monkeypatch.setattr(fork_motion, "check_status", lambda st: st)

    def fake_check(*, external_wait=False):
        polls.append(now[0])
        return {
            "statuCode": 6,
            "pos": {"mapname": "global"},
            "movement": 1,  # lagged movement=1, wheel speed 0x20 is 0
            "issoftpause": 0,
            "errorcode": [],
        }

    turnaround._wait_external_pickup(1, ws, None, fake_check)
    # First poll at 100.05; ack arrived at 100.10 -> immediate poll at 100.10 (< 0.5s later!)
    assert len(polls) == 2
    assert polls[1] - polls[0] < 0.15
    runtime.finish_navigation_handshake()


def test_wait_external_pickup_does_not_exit_if_wheel_still_moving(monkeypatch):
    runtime.finish_navigation_handshake()
    runtime.begin_navigation_handshake()
    runtime.store_navigation_handshake_ok("ok", verified_external=True)
    ws = DummyRealWs()
    now = [10.0]
    wheel_calls = [0]

    monkeypatch.setattr(turnaround.time, "monotonic", lambda: now[0])
    monkeypatch.setattr("sys.stdin", SimpleNamespace(isatty=lambda: False))
    monkeypatch.setattr(runtime, "spin_once", lambda timeout_sec=0.05: now.__setitem__(0, now[0] + timeout_sec))
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "check_status", lambda st: st)

    def wheel_stopped(_ws):
        wheel_calls[0] += 1
        return wheel_calls[0] >= 3

    monkeypatch.setattr(fork_motion, "wheel_speed_stopped", wheel_stopped)
    turnaround._wait_external_pickup(
        1, ws, None,
        lambda external_wait=False: {"statuCode": 6, "pos": {"mapname": "g"}, "movement": 1, "issoftpause": 0, "errorcode": []},
    )
    assert wheel_calls[0] == 3
    runtime.finish_navigation_handshake()


def test_wait_for_turnaround_stop_accepts_zero_wheel_speed_when_route_idle(monkeypatch):
    ws = DummyRealWs()
    monkeypatch.setattr(turnaround, "get_agv_status", lambda _ws, timeout=0.05: {"movement": 1, "errorcode": []})
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "wheel_speed_stopped", lambda _ws: True)
    turnaround._wait_for_turnaround_stop(ws, endpoint="test", timeout=1.0)


def test_announce_rotation_is_async_for_default_websocket_connect(monkeypatch):
    started = threading.Event()
    release = threading.Event()

    def slow_connect(url, timeout=2.0):
        started.set()
        release.wait(timeout=1.0)
        raise OSError("simulated slow voice")

    monkeypatch.setattr(websocket, "create_connection", slow_connect)
    t0 = time.monotonic()
    rotation._announce_rotation(DummyRealWs(), {}, websocket.create_connection)
    elapsed = time.monotonic() - t0
    assert elapsed < 0.15
    assert started.wait(timeout=0.5)
    release.set()


def test_confirm_parked_waits_for_movement_zero_before_fork_lower(monkeypatch):
    ws = DummyRealWs()
    seq = iter([
        {"statuCode": 6, "pos": {"mapname": "global"}, "movement": 1, "errorcode": []},
        {"statuCode": 6, "pos": {"mapname": "global"}, "movement": 0, "errorcode": []},
        {"statuCode": 6, "pos": {"mapname": "global"}, "movement": 0, "errorcode": []},
    ])
    monkeypatch.setattr(fork_motion, "read_status", lambda _ws: next(seq))
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "read_height", lambda _ws: 0.03)
    fork_motion.confirm_parked(ws, timeout=1.0)
    h = fork_motion.wait_height_parked(ws, 0.03, lambda *_a, **_kw: None)
    assert h == 0.03


def test_wait_height_parked_still_raises_when_wheel_actually_moving(monkeypatch):
    ws = DummyRealWs()
    status = {"statuCode": 6, "pos": {"mapname": "global"}, "movement": 1, "errorcode": []}
    monkeypatch.setattr(fork_motion, "read_status", lambda _ws: status)
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "wheel_speed_stopped", lambda _ws, **_kw: False)
    with pytest.raises(RuntimeError, match="保持停车"):
        fork_motion.wait_height_parked(ws, 0.0, lambda *_a, **_kw: None)


def test_rotation_startup_accepts_movement_lag_when_route_idle_and_wheel_zero(monkeypatch):
    ws = DummyRealWs()
    events = []
    class Drive:
        def close(self): events.append("close")
    monkeypatch.setattr(fork_motion, "read_route_state", lambda _ws: 0)
    monkeypatch.setattr(fork_motion, "wheel_speed_stopped", lambda _ws, **_kw: True)
    services = rotation.RotationServices(
        config={"rotate_in_place": {}},
        connect=lambda *a, **k: (events.append("drive") or Drive()),
        voice_connect=lambda *a, **k: (_ for _ in ()).throw(OSError("skip")),
        read_pose=lambda *a, **k: {"x": 0.0, "y": 0.0, "yaw": 0.0},
        get_status=lambda *a, **k: {"movement": 1, "errorcode": []},
        read_steering=lambda *a, **k: 0.0,
        send=lambda *a, **k: (_ for _ in ()).throw(RuntimeError("reached-drive")),
        wait_idle=lambda *a, **k: None,
    )
    with pytest.raises(RuntimeError, match="reached-drive"):
        rotation._rotate_in_place_1202(ws, angle=30, announce_voice=False, _services=services)
    assert "drive" in events
