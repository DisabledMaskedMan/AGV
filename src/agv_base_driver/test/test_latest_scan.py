"""Regression checks for delayed scan consumers and repeated bridge frames."""

import json
import queue
import time

import pytest
import websocket

from agv_base_driver.FirstAutoTestV8.table_api import RosScanSubscriber


def message(distance, **extra):
    return json.dumps({
        "op": "publish", "topic": "/scan", "msg": [{
            "name": "scan", "scan": [distance, distance + 1],
            "angle_start": 0, "increment": 0.01,
            "range_min": 0.03, "range_max": 50, **extra,
        }],
    })


class PushSocket:
    def __init__(self):
        self.messages = queue.Queue()

    def send(self, _payload):
        pass

    def settimeout(self, timeout):
        self.timeout = timeout

    def recv(self):
        try:
            item = self.messages.get(timeout=self.timeout)
        except queue.Empty:
            raise websocket.WebSocketTimeoutException()
        if item is None:
            raise websocket.WebSocketConnectionClosedException()
        return item

    def shutdown(self):
        self.messages.put(None)

    def close(self):
        pass

    def create_connection(self, _url, timeout):
        self.timeout = timeout
        return self


def wait_for(subscriber, predicate):
    with subscriber._condition:
        assert subscriber._condition.wait_for(predicate, timeout=2)


def test_slow_consumer_gets_latest_scan_without_draining_old_frames():
    socket = PushSocket()
    subscriber = RosScanSubscriber(
        "ws://test", websocket_module=socket, latest_only=True, timeout=0.1,
    )
    try:
        for distance in range(4000, 4100):
            socket.messages.put(message(distance))
        # The consumer does no reading while 100 incoming scans arrive.
        wait_for(subscriber, lambda: subscriber._latest is not None and
                 subscriber._latest["scan"][0] == 4099)
        assert subscriber.read_packet()["scan"][0] == 4099
    finally:
        subscriber.close()
    assert not subscriber._reader_thread.is_alive()


def test_republishing_identical_scan_does_not_renew_freshness():
    socket = PushSocket()
    subscriber = RosScanSubscriber(
        "ws://test", websocket_module=socket, latest_only=True,
        timeout=1, max_scan_age_s=0.03,
    )
    try:
        socket.messages.put(message(4000))
        original = subscriber.read_packet()["scan_received_at"]
        time.sleep(0.05)
        socket.messages.put(message(4000))
        wait_for(subscriber, lambda: subscriber._latest["message_received_at"] > original)
        with pytest.raises(TimeoutError, match="未更新"):
            subscriber.read_packet()
        socket.messages.put(message(3900))
        wait_for(subscriber, lambda: subscriber._latest["scan"][0] == 3900)
        assert subscriber.read_packet()["scan_received_at"] > original
    finally:
        subscriber.close()


def test_controller_timeout_rejects_scan_and_recovers_on_valid_frame():
    socket = PushSocket()
    socket.messages.put(message(4000, timeoutSec=60))
    subscriber = RosScanSubscriber("ws://test", websocket_module=socket)
    with pytest.raises(ValueError, match="timeoutSec=60"):
        subscriber.read_packet()
    socket.messages.put(message(3900, timeoutSec=0))
    assert subscriber.read_packet()["scan"] == [3900, 3901]
    subscriber.close()


def test_new_acquisition_stamp_distinguishes_identical_ros_scan():
    socket = PushSocket()
    subscriber = RosScanSubscriber("ws://test", websocket_module=socket)
    socket.messages.put(message(4000, header={"stamp": {"secs": 100, "nsecs": 0}}))
    first = subscriber.read_packet()
    socket.messages.put(message(4000, header={"stamp": {"secs": 101, "nsecs": 0}}))
    second = subscriber.read_packet()
    assert second["scan_received_at"] > first["scan_received_at"]
    assert second["source_header"]["stamp"]["secs"] == 101
    subscriber.close()
